//===-- PDP11InstrInfo.cpp - инструкции PDP-11 (CodeGen) -------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этап E2.2, PDP11.md §6.2/§12).
//
// ОСОБЕННОСТЬ МОДЕЛИ MC (§6.1): канонические команды НЕ имеют статических
// def-слотов — «общий операнд» (GenOp) это тройка imm/reg/imm, и запись
// регистра приёмника видна только по mode==0. Поэтому:
//   * copyPhysReg НЕ может эмитить канонический MOV (MachineVerifier
//     запрещает isDef вне описанных defs: «Explicit operand marked as
//     def», MachineVerifier.cpp); реальный MOV_rr (CodeGen-only) вводится
//     на E2.3 — до него честный отказ;
//   * спилы регаллокатора требуют MOV_mr/MOV_rm (E2.4) — тоже отказ.
// Ни один из этих путей не достижим до селекции (E2.3): функций в
// MachineFunction нет, критерий E2.2 — llc на модуле без функций.
//
// Ветви анализируются по КАНОНИЧЕСКИМ опкодам BR/Bcc/SOB (§12). Флаги
// isBranch/isTerminator на канонические defs не ставятся — до решения
// E2.3 «канонические vs CodeGen-only ветви» (план E2.5: зафиксировать в
// §20); поэтому распознание — по опкодам, а не по флагам.
//
//===----------------------------------------------------------------------===//

#include "PDP11InstrInfo.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Target/TargetMachine.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-instr-info"

// Коды инструкций (PDP11::BR/BNE/…/SOB/JMP) — сгенерированный enum.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Определение PDP11GenInstrInfo (ctor и сгенерированные методы).
#define GET_INSTRINFO_CTOR_DTOR
#include "PDP11GenInstrInfo.inc"

// Якорь vtable.
void PDP11InstrInfo::anchor() {}

// ADJCALLSTACKDOWN/UP (псевдо по плану E2.3) передадутся в базовый класс
// вместе с их вводом; сейчас — значения по умолчанию (~0u).
PDP11InstrInfo::PDP11InstrInfo(const PDP11Subtarget &STI)
    : PDP11GenInstrInfo(STI, RI), RI() {}

//===----------------------------------------------------------------------===//
// Копирования и спилы — до CodeGen-only форм (E2.3/E2.4)
//===----------------------------------------------------------------------===//

void PDP11InstrInfo::copyPhysReg(MachineBasicBlock &MBB,
                                MachineBasicBlock::iterator MI,
                                const DebugLoc &DL, Register DestReg,
                                Register SrcReg, bool KillSrc,
                                bool RenamableDest, bool RenamableSrc) const {
  // MOV_rr (CodeGen-only, план E2.3) появится вместе с селекцией; см.
  // комментарий к файлу о причинах. Вызов возможен только при наличии
  // функций в MachineFunction — до E2.3 не достижим.
  report_fatal_error("PDP11: copyPhysReg будет реализован на этапе E2.3 "
                     "(MOV_rr, план PDP11-STATE.md §4)");
}

void PDP11InstrInfo::storeRegToStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
    bool isKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg,
    MachineInstr::MIFlag Flags) const {
  // Спилы регаллокатора пойдут через MOV_mr (план E2.4, паттерны
  // load/store i16); CSR-сохранение в прологах использует «MOV Rn,-(SP)»
  // (spillCalleeSavedRegisters, E2.6). До E2.4 спилов не бывает.
  report_fatal_error("PDP11: storeRegToStackSlot будет реализован на этапе "
                     "E2.4 (MOV_mr, план PDP11-STATE.md §4)");
}

void PDP11InstrInfo::loadRegFromStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
    int FrameIdx, const TargetRegisterClass *RC, Register VReg, unsigned SubReg,
    MachineInstr::MIFlag Flags) const {
  // См. storeRegToStackSlot: MOV_rm — этап E2.4.
  report_fatal_error("PDP11: loadRegFromStackSlot будет реализован на этапе "
                     "E2.4 (MOV_rm, план PDP11-STATE.md §4)");
}

//===----------------------------------------------------------------------===//
// Размер инструкции (§6.2)
//===----------------------------------------------------------------------===//

unsigned PDP11InstrInfo::getInstSizeInBytes(const MachineInstr &MI) const {
  // Псевдо — как у MSP430: метки/CFI/DEBUG — 0 байт.
  switch (MI.getOpcode()) {
  case TargetOpcode::CFI_INSTRUCTION:
  case TargetOpcode::EH_LABEL:
  case TargetOpcode::IMPLICIT_DEF:
  case TargetOpcode::KILL:
  case TargetOpcode::DBG_VALUE:
    return 0;
  case TargetOpcode::INLINEASM:
  case TargetOpcode::INLINEASM_BR: {
    const MachineFunction *MF = MI.getParent()->getParent();
    const TargetInstrInfo &TII = *MF->getSubtarget().getInstrInfo();
    return TII.getInlineAsmLength(MI.getOperand(0).getSymbolName(),
                                  MF->getTarget().getMCAsmInfo());
  }
  case TargetOpcode::BUNDLE:
    return getInstBundleSize(MI);
  }

  // PDP-11 (§6.2): размер = 2 + 2 за каждое доп. слово «общего операнда»
  // (режимы 6/7 и PC-формы 2/3). Формат — в TSFlags MCInstrDesc (§6.1).
  // CodeGen-only формы (E2.3) придут со СВОИМИ правилами размера —
  // расширить этот метод там.
  const MCInstrDesc &Desc = MI.getDesc();
  PDP11::GenOpLayout L = PDP11::getGenOpLayout(PDP11::getFormat(Desc));
  auto ExtWordBytes = [&MI](unsigned Idx) -> unsigned {
    // Тройка GenOp: mode (imm), reg (физический R0..R7), ext.
    if (!MI.getOperand(Idx).isImm() || !MI.getOperand(Idx + 1).isReg())
      return 0; // «несложившийся» операнд — без доп. слова
    return PDP11::hasExtWord(MI.getOperand(Idx).getImm(),
                             PDP11::getRegIndex(MI.getOperand(Idx + 1).getReg()))
               ? 2
               : 0;
  };
  unsigned Size = 2;
  if (L.hasSrc())
    Size += ExtWordBytes(L.SrcIdx);
  if (L.hasDst())
    Size += ExtWordBytes(L.DstIdx);
  return Size;
}

//===----------------------------------------------------------------------===//
// Ветви (§12): BR/Bcc/SOB
//===----------------------------------------------------------------------===//

namespace {

/// Все условные переходы Bcc (§1.3). BR — безусловный, отдельно.
bool isBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:
  case PDP11::BEQ:
  case PDP11::BGE:
  case PDP11::BLT:
  case PDP11::BGT:
  case PDP11::BLE:
  case PDP11::BPL:
  case PDP11::BMI:
  case PDP11::BHI:
  case PDP11::BLOS:
  case PDP11::BVC:
  case PDP11::BVS:
  case PDP11::BCC:
  case PDP11::BCS:
    return true;
  default:
    return false;
  }
}

/// Инвертированный Bcc (§12: пары BEQ/BNE, BGE/BLT, BGT/BLE, BHI/BLOS,
/// BCC/BCS, BPL/BMI, BVC/BVS). 0 — не Bcc.
unsigned getOppositeBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:  return PDP11::BEQ;
  case PDP11::BEQ:  return PDP11::BNE;
  case PDP11::BGE:  return PDP11::BLT;
  case PDP11::BLT:  return PDP11::BGE;
  case PDP11::BGT:  return PDP11::BLE;
  case PDP11::BLE:  return PDP11::BGT;
  case PDP11::BPL:  return PDP11::BMI;
  case PDP11::BMI:  return PDP11::BPL;
  case PDP11::BHI:  return PDP11::BLOS;
  case PDP11::BLOS: return PDP11::BHI;
  case PDP11::BVC:  return PDP11::BVS;
  case PDP11::BVS:  return PDP11::BVC;
  case PDP11::BCC:  return PDP11::BCS;
  case PDP11::BCS:  return PDP11::BCC;
  default:          return 0;
  }
}

/// Ветви, участвующие в анализе: BR (безусловная), Bcc и SOB (условные).
bool isPDP11BranchOpcode(unsigned Opc) {
  return Opc == PDP11::BR || Opc == PDP11::SOB || isBccOpcode(Opc);
}

} // end anonymous namespace

bool PDP11InstrInfo::reverseBranchCondition(
    SmallVectorImpl<MachineOperand> &Cond) const {
  assert(!Cond.empty() && Cond[0].isImm() &&
         "Условие PDP-11: imm опкод Bcc/SOB [+ reg для SOB]");

  unsigned Opc = static_cast<unsigned>(Cond[0].getImm());
  if (Opc == PDP11::SOB)
    return true; // SOB необратим (§12) — BranchRelaxation заменит на DEC+BNE

  unsigned Inverse = getOppositeBccOpcode(Opc);
  if (!Inverse)
    return true;
  Cond[0].setImm(Inverse);
  return false;
}

bool PDP11InstrInfo::analyzeBranch(MachineBasicBlock &MBB,
                                  MachineBasicBlock *&TBB,
                                  MachineBasicBlock *&FBB,
                                  SmallVectorImpl<MachineOperand> &Cond,
                                  bool AllowModify) const {
  TBB = FBB = nullptr;

  // Снизу вверх по терминаторам. Канонические ветви PDP-11 не помечены
  // флагами isTerminator/isBranch (см. комментарий к файлу) —
  // распознаём по опкодам.
  MachineBasicBlock::iterator I = MBB.end();
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;

    unsigned Opc = I->getOpcode();

    // Косвенный JMP (GenOp-операнд с любым режимом) не разбираем (§12);
    // в списке ниже его нет — вернуть «не analyzable».
    if (Opc == PDP11::JMP)
      return true;

    if (!isPDP11BranchOpcode(Opc))
      break; // не ветвь — ниже ветвей нет

    // Цель условной ветви: у Bcc — операнд 0, у SOB — операнд 1
    // (SOB Rn, target; операнд 0 — регистр-счётчик).
    const MachineOperand &TargetMO =
        (Opc == PDP11::SOB) ? I->getOperand(1) : I->getOperand(0);

    // Безусловная BR.
    if (Opc == PDP11::BR) {
      if (!AllowModify) {
        TBB = TargetMO.getMBB();
        continue;
      }

      // Удалить всё после BR (мертвый код), сбросить прежний анализ.
      MBB.erase(std::next(I), MBB.end());
      Cond.clear();
      FBB = nullptr;

      // BR на следующий по layout блок — эквивалент fallthrough: убрать.
      if (MBB.isLayoutSuccessor(TargetMO.getMBB())) {
        TBB = nullptr;
        I->eraseFromParent();
        I = MBB.end();
        continue;
      }

      TBB = TargetMO.getMBB();
      continue;
    }

    // Условная (Bcc/SOB). Первая снизу задаёт TBB/Cond; последующие —
    // только те же цель и условие (как у MSP430::analyzeBranch).
    if (Cond.empty()) {
      FBB = TBB;
      TBB = TargetMO.getMBB();
      Cond.push_back(MachineOperand::CreateImm(Opc));
      if (Opc == PDP11::SOB)
        Cond.push_back(I->getOperand(0)); // регистр-счётчик
      continue;
    }

    assert(Cond.size() == (Cond[0].getImm() == PDP11::SOB ? 2 : 1) &&
           "Неверный размер условия");

    // Только совпадающие цель/условие оставляем как есть.
    if (TBB != TargetMO.getMBB() || Cond[0].getImm() != static_cast<int64_t>(Opc) ||
        (Opc == PDP11::SOB && Cond[1].getReg() != I->getOperand(0).getReg()))
      return true;
  }

  return false;
}

unsigned PDP11InstrInfo::removeBranch(MachineBasicBlock &MBB,
                                     int *BytesRemoved) const {
  assert(!BytesRemoved && "code size not handled");

  MachineBasicBlock::iterator I = MBB.end();
  unsigned Count = 0;
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;
    if (!isPDP11BranchOpcode(I->getOpcode()))
      break;
    I->eraseFromParent();
    I = MBB.end();
    ++Count;
  }
  return Count;
}

unsigned PDP11InstrInfo::insertBranch(MachineBasicBlock &MBB,
                                      MachineBasicBlock *TBB,
                                      MachineBasicBlock *FBB,
                                      ArrayRef<MachineOperand> Cond,
                                      const DebugLoc &DL,
                                      int *BytesAdded) const {
  // Безусловная ветвь не «протекает» (fallthrough) — вставлять BR.
  assert(TBB && "insertBranch must not be told to insert a fallthrough");
  assert(!BytesAdded && "code size not handled");

  if (Cond.empty()) {
    assert(!FBB && "Безусловная ветвь с несколькими приёмниками!");
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR)).addMBB(TBB);
    return 1;
  }

  assert(Cond[0].isImm() && "Условие PDP-11: imm опкод [+ reg]");

  // SOB: условие {опкод, регистр-счётчик} (флаги регистра сохраняются
  // копией операнда).
  if (static_cast<unsigned>(Cond[0].getImm()) == PDP11::SOB) {
    assert(Cond.size() == 2 && "SOB: условие = {опкод, регистр}");
    BuildMI(MBB, MBB.end(), DL, get(PDP11::SOB))
        .add(Cond[1])
        .addMBB(TBB);
    return 1;
  }

  // Bcc: условие {опкод}.
  assert(Cond.size() == 1 &&
         isBccOpcode(static_cast<unsigned>(Cond[0].getImm())) &&
         "Условие Bcc = один опкод");
  BuildMI(MBB, MBB.end(), DL,
          get(static_cast<unsigned>(Cond[0].getImm())))
      .addMBB(TBB);
  unsigned Count = 1;

  // Двусторонняя ветвь: за Bcc следует BR на альтернативную цель.
  if (FBB) {
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR)).addMBB(FBB);
    ++Count;
  }
  return Count;
}
