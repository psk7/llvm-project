//===-- PDP11.h - Верхний интерфейс цели PDP-11 ------------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Точки входа глобальных функций бэкенда PDP-11 (структура — по образцу
// MSP430/MSP430.h): метаданные legacy-проходов, фабрики селектора для
// обоих пайплайнов (legacy TargetPassConfig и новый CodeGenPassBuilder).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11_H
#define LLVM_LIB_TARGET_PDP11_PDP11_H

#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/CodeGen/SelectionDAGISel.h"
#include "llvm/IR/Analysis.h"
#include "llvm/IR/PassManager.h"
#include "llvm/Target/TargetMachine.h"

namespace llvm {

class FunctionPass;
class PassRegistry;
class PDP11TargetMachine;

/// Селектор для нового CodeGen-пайплайна (llc -enable-new-pm,
/// PDP11CodeGenPassBuilder.cpp; MSP430-канон SelectionDAGISelPass).
class PDP11ISelDAGToDAGPass : public SelectionDAGISelPass {
public:
  PDP11ISelDAGToDAGPass(PDP11TargetMachine &TM, CodeGenOptLevel OptLevel);
};

/// Фабрика legacy-прохода селектора (PDP11PassConfig::addInstSelector).
FunctionPass *createPDP11ISelDag(PDP11TargetMachine &TM,
                                 CodeGenOptLevel OptLevel);

/// Раскрытие псевдо-терминаторов «сравнение + ветвь» (фикс дефекта E2.5)
/// в CMP/BIT/TST + Bcc — последний проход перед эмитом; новый пайплайн
/// (PDP11CodeGenPassBuilder::addPreEmitPass2, PDP11ExpandBRCC.cpp).
class PDP11ExpandBRCCPass : public PassInfoMixin<PDP11ExpandBRCCPass> {
public:
  PreservedAnalyses run(MachineFunction &MF,
                        MachineFunctionAnalysisManager &MFAM);
};

/// Тот же проход для legacy-пайплайна (PDP11PassConfig::addPreEmitPass2).
FunctionPass *createPDP11ExpandBRCCPass();

/// Регистрация метаданных legacy-прохода PDP11AsmPrinter: вызывается из
/// LLVMInitializePDP11Target (PDP11TargetMachine.cpp); определение даёт
/// макрос INITIALIZE_PASS в PDP11AsmPrinter.cpp.
void initializePDP11AsmPrinterPass(PassRegistry &);

/// Регистрация метаданных legacy-селектора (LLVMInitializePDP11Target).
void initializePDP11DAGToDAGISelLegacyPass(PassRegistry &);

/// Регистрация метаданных legacy-прохода раскрытия «сравнение + ветвь»
/// (LLVMInitializePDP11Target; имя -stop-after: pdp11-expand-brcc).
void initializePDP11ExpandBRCCLegacyPass(PassRegistry &);

// Релаксация ветвей (E2.5) идёт ШТАТНЫМ BranchRelaxation (addPreEmitPass,
// образец RISCVTargetMachine.cpp), вызовы/кадр (E2.6) — хуками
// TargetLowering/TargetFrameLowering. Единственный собственный проход —
// PDP11ExpandBRCC (фикс дефекта E2.5, addPreEmitPass2).

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11_H
