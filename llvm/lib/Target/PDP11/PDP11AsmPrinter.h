//===----------------------------------------------------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Обёртки AsmPrinter для нового CodeGen-пайплайна (llc -enable-new-pm),
// этап E2.3 — образец MSP430AsmPrinter.h. Реализации run() — в
// PDP11AsmPrinter.cpp (там виден сам класс принтера).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11ASMPRINTER_H
#define LLVM_LIB_TARGET_PDP11_PDP11ASMPRINTER_H

#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/IR/Analysis.h"
#include "llvm/IR/PassManager.h"

namespace llvm {

class PDP11AsmPrinterBeginPass
    : public RequiredPassInfoMixin<PDP11AsmPrinterBeginPass> {
public:
  PreservedAnalyses run(Module &M, ModuleAnalysisManager &MAM);
};

class PDP11AsmPrinterPass
    : public RequiredPassInfoMixin<PDP11AsmPrinterPass> {
public:
  PreservedAnalyses run(MachineFunction &MF,
                        MachineFunctionAnalysisManager &MFAM);
};

class PDP11AsmPrinterEndPass
    : public RequiredPassInfoMixin<PDP11AsmPrinterEndPass> {
public:
  PreservedAnalyses run(Module &M, ModuleAnalysisManager &MAM);
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11ASMPRINTER_H
