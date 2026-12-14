//===-- PDP11.h - Верхний интерфейс цели PDP-11 ------------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Точки входа глобальных функций бэкенда PDP-11 (структура — по образцу
// MSP430/MSP430.h). Пока объявлена только регистрация метаданных
// legacy-прохода принтера; остальное появится по этапам E2.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11_H
#define LLVM_LIB_TARGET_PDP11_PDP11_H

namespace llvm {

class PassRegistry;

/// Регистрация метаданных legacy-прохода PDP11AsmPrinter: вызывается из
/// LLVMInitializePDP11Target (PDP11TargetMachine.cpp); определение даёт
/// макрос INITIALIZE_PASS в PDP11AsmPrinter.cpp.
void initializePDP11AsmPrinterPass(PassRegistry &);

// По плану этапа E2 (PDP11-STATE.md §4):
//   E2.3 — FunctionPass *createPDP11ISelDag(PDP11TargetMachine &TM,
//                                           CodeGenOptLevel OptLevel)
//          (SelectionDAGISel, PDP11ISelDAGToDAG.cpp);
//   E2.5 — релаксация ветвей подключается ШТАТНЫМ проходом BranchRelaxation
//          (addPreEmitPass, образец RISCVTargetMachine.cpp) — собственной
//          фабрики не требует.

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11_H
