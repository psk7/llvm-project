//===-- PDP11AsmPrinter.cpp - печать ассемблера PDP-11 ---------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Ассемблерный принтер цели PDP-11: переводит MachineInstr в MCInst через
// PDP11MCInstLower (перевод CodeGen-форм в канонические MC — с E2.3) и
// отдаёт результат MC-стримеру. Вся печать (мнемоники, формы операндов
// §1.2, восьмеричные константы) выполняется готовым PDP11InstPrinter из
// MC-слоя E1.
//
// Обёртки нового пайплайна (PDP11AsmPrinter{Begin,End}Pass, заголовок
// PDP11AsmPrinter.h) включены на E2.3 вместе с проходом ISel; llc по
// умолчанию использует legacy-пайплайн (TargetPassConfig) — оба пути
// ведут к одному классу принтера.
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "PDP11.h"
#include "PDP11AsmPrinter.h"
#include "PDP11MCInstLower.h"
#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/CodeGen/AsmPrinter.h"
#include "llvm/CodeGen/AsmPrinterAnalysis.h"
#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachinePassManager.h"
#include "llvm/IR/Analysis.h"
#include "llvm/IR/PassManager.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

#define DEBUG_TYPE "asm-printer"

namespace {

/// Ассемблерный принтер PDP-11 (см. комментарий к файлу).
class PDP11AsmPrinter : public AsmPrinter {
public:
  PDP11AsmPrinter(TargetMachine &TM, std::unique_ptr<MCStreamer> Streamer)
      : AsmPrinter(TM, std::move(Streamer), ID) {}

  StringRef getPassName() const override { return "PDP-11 Assembly Printer"; }

  /// Подготовка MachineFunction и печать тела функции.
  bool runOnMachineFunction(MachineFunction &MF) override;

  /// Перевод одной MachineInstr в MCInst и передача стримеру.
  void emitInstruction(const MachineInstr *MI) override;

  static char ID;
};

} // end anonymous namespace

void PDP11AsmPrinter::emitInstruction(const MachineInstr *MI) {
  // Отладочная проверка: инструкция соответствует feature'ам субтаргета
  // (как MSP430AsmPrinter; PDP11_MC::verifyInstructionPredicates определена
  // в PDP11MCTargetDesc.cpp под ENABLE_INSTR_PREDICATE_VERIFIER).
  PDP11_MC::verifyInstructionPredicates(MI->getOpcode(),
                                        getSubtargetInfo().getFeatureBits());

  PDP11MCInstLower MCInstLowering(OutContext, *this);

  MCInst TmpInst;
  MCInstLowering.Lower(MI, TmpInst);
  EmitToStreamer(*OutStreamer, TmpInst);
}

bool PDP11AsmPrinter::runOnMachineFunction(MachineFunction &MF) {
  SetupMachineFunction(MF);
  emitFunctionBody();
  return false;
}

char PDP11AsmPrinter::ID = 0;

// Метаданные legacy-прохода (initializePDP11AsmPrinterPass объявлена
// в PDP11.h, вызывается из LLVMInitializePDP11Target).
INITIALIZE_PASS(PDP11AsmPrinter, "pdp11-asm-printer",
                "PDP-11 Assembly Printer", false, false)

/// Регистрация принтера для InitializeAllAsmPrinters.
extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void
LLVMInitializePDP11AsmPrinter() {
  RegisterAsmPrinter<PDP11AsmPrinter> X(getThePDP11Target());
}

//===----------------------------------------------------------------------===//
// Новый CodeGen-пайплайн (llc -enable-new-pm): обёртки AsmPrinter
// (образец MSP430AsmPrinter.cpp).
//===----------------------------------------------------------------------===//

PreservedAnalyses PDP11AsmPrinterBeginPass::run(Module &M,
                                                ModuleAnalysisManager &MAM) {
  PDP11AsmPrinter &AsmPrinter = static_cast<PDP11AsmPrinter &>(
      MAM.getResult<AsmPrinterAnalysis>(M).getPrinter());
  setupModuleAsmPrinter(M, MAM, AsmPrinter);
  AsmPrinter.doInitialization(M);
  return PreservedAnalyses::all();
}

PreservedAnalyses
PDP11AsmPrinterPass::run(MachineFunction &MF,
                         MachineFunctionAnalysisManager &MFAM) {
  PDP11AsmPrinter &AsmPrinter = static_cast<PDP11AsmPrinter &>(
      MFAM.getResult<ModuleAnalysisManagerMachineFunctionProxy>(MF)
          .getCachedResult<AsmPrinterAnalysis>(*MF.getFunction().getParent())
          ->getPrinter());
  setupMachineFunctionAsmPrinter(MFAM, MF, AsmPrinter);
  AsmPrinter.runOnMachineFunction(MF);
  return PreservedAnalyses::all();
}

PreservedAnalyses PDP11AsmPrinterEndPass::run(Module &M,
                                              ModuleAnalysisManager &MAM) {
  PDP11AsmPrinter &AsmPrinter = static_cast<PDP11AsmPrinter &>(
      MAM.getResult<AsmPrinterAnalysis>(M).getPrinter());
  setupModuleAsmPrinter(M, MAM, AsmPrinter);
  AsmPrinter.doFinalization(M);
  return PreservedAnalyses::all();
}
