//===-- PDP11AsmPrinter.cpp - печать ассемблера PDP-11 ---------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Ассемблерный принтер цели PDP-11 (этап E2.1, минимальный): переводит
// MachineInstr в MCInst через PDP11MCInstLower и отдаёт результат
// MC-стримеру. Вся печать (мнемоники, формы операндов §1.2, восьмеричные
// константы) выполняется готовым PDP11InstPrinter из MC-слоя E1.
//
// Паттернов селекции на E2.1 нет, поэтому тела функций не содержат
// инструкций; заголовки/секции/глобалы печатает базовый AsmPrinter.
// Инструкции начнут появляться с этапа E2.3 (ret/арифметика).
//
// Новый CodeGen-пайплайн (-enable-new-pm) потребовал бы обёрток
// AsmPrinterBegin/End (образец MSP430AsmPrinter.h) — подключается
// на E2.3 вместе с проходом ISel; llc по умолчанию использует
// legacy-пайплайн (TargetPassConfig), который уже работает.
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "PDP11.h"
#include "PDP11MCInstLower.h"
#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/CodeGen/AsmPrinter.h"
#include "llvm/CodeGen/MachineInstr.h"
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
