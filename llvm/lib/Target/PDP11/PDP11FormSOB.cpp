//===-- PDP11FormSOB.cpp - form "sob" from "dec/tst/bne" --------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Проход после регаллокации, до BranchRelaxation (E3.11, PDP11.md §8.1/§12):
// обратная ветвь цикла сдвига «dec Rc; tst Rc; bne L» (DEC_r + псевдо-
// терминатор BRCC_r — PDP11ISelLowering.cpp, emitShiftLoop) → команда
// «sob Rc,L» (псевдо SOB_cg → канонический SOB в PDP11MCInstLower), когда:
//   * L — начало того же блока (self-loop): смещение SOB считается от начала
//     команды до цели, здесь это просто размер тела до sob; за ветвью может
//     стоять явный BR_cg выхода (выход — не следующий по укладке блок), он
//     остаётся после sob;
//   * Rc в блоке не трогается ничем, кроме самого dec и ветви (никаких
//     копий/перезагрузок счётчика — на -O0 они есть, и слияние запрещено:
//     перезагрузка в начале итерации снова дала бы исходное значение, а
//     запись слота после dec — уносила бы уменьшенное);
//   * между dec и ветвью нет читателей флагов (сравнение ветви — своё «tst»;
//     SOB флагов не ставит: dec просто уходит);
//   * тело (без dec и ветви) умещается в диапазон SOB: 0..63 слова назад
//     от PC+2, т. е. ≤ 124 байт до sob.
// Иначе пара остаётся — форма §12 «dec; bne» (здесь «dec; tst; bne»).
//
// Почему SOB не строится раньше (в emitShiftLoop). Счётчик цикла — vreg с
// PHI в теле, а копии PHIElimination встают ДО первого терминатора: пока
// «dec» и ветвь разделены, между ними могут стоять копии (-O0: MOV, они
// ставят N/Z — «tst» внутри BRCC_r и восстанавливает флаги). После
// регаллокации и планировщика на -O1+ копий между «dec Rc» и «tst Rc; bne»
// уже нет (коалесцер), регистр один — пару можно слить в SOB без риска для
// флагов: SOB их не читает и не ставит, а после цикла флаги считаются
// неизвестными (правило E2.5: сравнение живёт в своём блоке).
//
// Диапазон: BrOffset (как его считает BranchRelaxation: цель − начало
// команды) = −(размер тела до sob) ∈ [−124, +2] — проверяет
// PDP11InstrInfo::isBranchOffsetInRange(SOB_cg). Вне диапазона SOB_cg не
// возникает вовсе: штатный BranchRelaxation не чинит ветвь с необратимым
// условием (его трамплин ставится ВПЕРЁД), поэтому этот проход —
// единственный производитель SOB_cg — идёт до него.
//
// Оба пайплайна: legacy — PDP11PassConfig::addPreEmitPass (до
// BranchRelaxationPassID, PDP11TargetMachine.cpp), новый —
// PDP11CodeGenPassBuilder::addPreEmitPass (до BranchRelaxationPass).
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "PDP11InstrInfo.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachinePassManager.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/InitializePasses.h"
#include "llvm/PassRegistry.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-form-sob"
#define PDP11_FORM_SOB_NAME "PDP-11 form sob from dec/tst/bne"

// Опкоды PDP11 (PDP11::BRCC_r/DEC_r/SOB_cg): enum-секция GenInstrInfo —
// заголовок через PDP11InstrInfo.h несёт только класс; регистры и их
// enum-секции уже приходят через PDP11InstrInfo.h → PDP11RegisterInfo.h.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

namespace {

/// Слить «dec Rc; … ; tst Rc; bne L» блока в «sob Rc,L» (в конце блока).
/// Условия — в комментарии к файлу. false — блок не такого вида.
bool formSOBInBlock(MachineBasicBlock &MBB, const PDP11InstrInfo &TII,
                    const TargetRegisterInfo &TRI) {
  if (MBB.empty())
    return false;
  // Последняя инструкция — псевдо-терминатор «tst Rc; bne L» на СЕБЯ; за
  // ним может стоять явный BR_cg (выход цикла — не следующий по укладке
  // блок: «bne L; br Exit» -> «sob Rc,L; br Exit», ветвь exit остаётся).
  auto It = MBB.end();
  do {
    if (It == MBB.begin())
      return false;
    --It;
  } while (It->isDebugInstr());
  if (It->getOpcode() == PDP11::BR_cg) {
    do {
      if (It == MBB.begin())
        return false;
      --It;
    } while (It->isDebugInstr());
  }
  MachineInstr &BR = *It;
  if (BR.getOpcode() != PDP11::BRCC_r ||
      BR.getOperand(0).getImm() != PDP11::BNE_cg || !BR.getOperand(2).isMBB() ||
      BR.getOperand(2).getMBB() != &MBB)
    return false;
  const Register Rc = BR.getOperand(1).getReg();
  if (!Rc.isPhysical() || !PDP11::GR16AllocRegClass.contains(Rc))
    return false;

  // В блоке ровно одно касание Rc — «dec Rc» (ветвь не в счёт); между dec
  // и ветвью нет читателей флагов.
  MachineInstr *Dec = nullptr;
  uint64_t Body = 0;
  for (MachineInstr &MI : MBB) {
    if (&MI == &BR)
      break;
    if (MI.isDebugInstr())
      continue;
    if (MI.definesRegister(Rc, &TRI) || MI.readsRegister(Rc, &TRI)) {
      if (Dec || MI.getOpcode() != PDP11::DEC_r ||
          !MI.getOperand(0).isReg() || MI.getOperand(0).getReg() != Rc)
        return false;
      Dec = &MI;
      continue;
    }
    if (Dec && MI.readsRegister(PDP11::PSW, &TRI))
      return false;              // читает C/N/Z от dec — dec убирать нельзя
    Body += TII.getInstSizeInBytes(MI);
  }
  if (!Dec)
    return false;
  // Смещение sob от начала команды до цели (начало блока): −Body.
  if (!TII.isBranchOffsetInRange(PDP11::SOB_cg, -static_cast<int64_t>(Body)))
    return false;

  BuildMI(MBB, BR, BR.getDebugLoc(), TII.get(PDP11::SOB_cg))
      .addReg(Rc, RegState::Define)
      .addReg(Rc)
      .addMBB(&MBB);
  Dec->eraseFromParent();
  BR.eraseFromParent();
  return true;
}

/// Слить обратные ветви всех self-loop блоков функции.
bool formSOBs(MachineFunction &MF) {
  const auto *TII =
      static_cast<const PDP11InstrInfo *>(MF.getSubtarget().getInstrInfo());
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF)
    Changed |= formSOBInBlock(MBB, *TII, TRI);
  return Changed;
}

} // end anonymous namespace

//===----------------------------------------------------------------------===//
// Новый CodeGen-пайплайн (llc -enable-new-pm)
//===----------------------------------------------------------------------===//

PreservedAnalyses PDP11FormSOBPass::run(MachineFunction &MF,
                                        MachineFunctionAnalysisManager &MFAM) {
  if (!formSOBs(MF))
    return PreservedAnalyses::all();
  // Блоки и CFG не меняются — только инструкции внутри блоков.
  PreservedAnalyses PA = getMachineFunctionPassPreservedAnalyses();
  PA.preserveSet<CFGAnalyses>();
  return PA;
}

//===----------------------------------------------------------------------===//
// Legacy-пайплайн (обёртка над тем же телом)
//===----------------------------------------------------------------------===//

namespace {

class PDP11FormSOBLegacy : public MachineFunctionPass {
public:
  static char ID;

  PDP11FormSOBLegacy() : MachineFunctionPass(ID) {}

  bool runOnMachineFunction(MachineFunction &MF) override {
    return formSOBs(MF);
  }

  StringRef getPassName() const override { return PDP11_FORM_SOB_NAME; }
};

} // end anonymous namespace

char PDP11FormSOBLegacy::ID = 0;

INITIALIZE_PASS(PDP11FormSOBLegacy, DEBUG_TYPE, PDP11_FORM_SOB_NAME, false,
                false)

FunctionPass *llvm::createPDP11FormSOBPass() {
  return new PDP11FormSOBLegacy();
}
