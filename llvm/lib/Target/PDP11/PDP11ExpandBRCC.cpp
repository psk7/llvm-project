//===-- PDP11ExpandBRCC.cpp - expand "compare + branch" -------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Последний проход перед эмитом (фикс дефекта E2.5, PDP11-STATE-EN.md
// sec. 3.11): псевдо-терминаторы «сравнение + ветвь» BRCC_rr/BRCC_ir/
// BRCC_r/BRBIT_rr/BRBIT_ir → «CMP/BIT/TST + Bcc_cg» на их месте
// (PDP11InstrInfo::expandCompareBranch).
//
// Дефект: на PDP-11 MOV ставит N/Z, а PHIElimination вставляет phi-копии
// перед ПЕРВЫМ ТЕРМИНАТОРОМ блока. Пока CMP был обычной инструкцией
// (терминатором была только ветвь), копия (после RA — MOV) попадала между
// сравнением и ветвью, и Bcc читал чужие флаги: молчаливо неверный код
// при любом `br` в блок с PHI (-O0) и в select под давлением (-O1/-O2,
// Early Tail Duplication убирает «свежий» блок copyT). Теперь сравнение —
// внутри терминатора: любая копия встаёт ДО него.
//
// Почему НЕ expandPostRAPseudo: ExpandPostRAPseudos идёт до укладки
// блоков (MachineBlockPlacement, BranchFolder после укладки) и до
// BranchRelaxation. Раскрывая пару ПОСЛЕ них, мы гарантируем, что ни один
// общий проход не встречает «CMP» и «Bcc» по отдельности — в частности,
// слияние общих хвостов не уносит Bcc без своего сравнения в отдельный
// блок, и любой новый проход, вставляющий команду перед терминатором,
// снова не разорвёт пару. Раздельно пара существует только для
// AsmPrinter.
//
// Оба пайплайна: legacy — PDP11PassConfig::addPreEmitPass2
// (PDP11TargetMachine.cpp), новый — PDP11CodeGenPassBuilder::addPreEmitPass2.
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "PDP11InstrInfo.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachinePassManager.h"
#include "llvm/InitializePasses.h"
#include "llvm/PassRegistry.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-expand-brcc"
#define PDP11_EXPAND_BRCC_NAME "PDP-11 expand fused compare-and-branch"

/// Раскрыть все псевдо-терминаторы функции (в каждом блоке на месте).
static bool expandBRCCs(MachineFunction &MF) {
  const auto *TII =
      static_cast<const PDP11InstrInfo *>(MF.getSubtarget().getInstrInfo());
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : make_early_inc_range(MBB))
      Changed |= TII->expandCompareBranch(MI);
  return Changed;
}

//===----------------------------------------------------------------------===//
// Новый CodeGen-пайплайн (llc -enable-new-pm)
//===----------------------------------------------------------------------===//

PreservedAnalyses
PDP11ExpandBRCCPass::run(MachineFunction &MF,
                         MachineFunctionAnalysisManager &MFAM) {
  if (!expandBRCCs(MF))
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

class PDP11ExpandBRCCLegacy : public MachineFunctionPass {
public:
  static char ID;

  PDP11ExpandBRCCLegacy() : MachineFunctionPass(ID) {}

  bool runOnMachineFunction(MachineFunction &MF) override {
    return expandBRCCs(MF);
  }

  StringRef getPassName() const override { return PDP11_EXPAND_BRCC_NAME; }
};

} // end anonymous namespace

char PDP11ExpandBRCCLegacy::ID = 0;

INITIALIZE_PASS(PDP11ExpandBRCCLegacy, DEBUG_TYPE, PDP11_EXPAND_BRCC_NAME,
                false, false)

FunctionPass *llvm::createPDP11ExpandBRCCPass() {
  return new PDP11ExpandBRCCLegacy();
}
