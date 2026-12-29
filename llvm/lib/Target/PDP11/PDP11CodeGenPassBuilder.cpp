//===----------------------------------------------------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Новый CodeGen-пайплайн PDP-11 (llc -enable-new-pm), этап E2.3 — образец
// MSP430CodeGenPassBuilder.cpp. Состав пока минимальный: селектор
// (PDP11ISelDAGToDAGPass) и AsmPrinter; addIRPasses — базовые (atomics —
// по §7.4 этап E4: RMW-паттерны); addPreEmitPass — PDP11FormSOB (E3.11) и
// BranchRelaxation (E2.5, тот же проход, что и в legacy); addPreEmitPass2 —
// PDP11ExpandBRCC (фикс дефекта E2.5).
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "PDP11AsmPrinter.h"
#include "PDP11TargetMachine.h"

#include "llvm/CodeGen/AsmPrinterAnalysis.h"
#include "llvm/CodeGen/BranchRelaxation.h" // BranchRelaxationPass (addPreEmitPass)
#include "llvm/CodeGen/MachineFunctionAnalysisManager.h"
#include "llvm/CodeGen/MachinePassManager.h"
#include "llvm/IR/PassInstrumentation.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/Passes/CodeGenPassBuilder.h"
#include "llvm/Passes/PassBuilder.h"
#include "llvm/Target/CGPassBuilderOption.h"

using namespace llvm;

namespace {

class PDP11CodeGenPassBuilder
    : public CodeGenPassBuilder<PDP11CodeGenPassBuilder, PDP11TargetMachine> {
  using Base =
      CodeGenPassBuilder<PDP11CodeGenPassBuilder, PDP11TargetMachine>;

public:
  explicit PDP11CodeGenPassBuilder(PDP11TargetMachine &TM,
                                   const CGPassBuilderOption &Opts,
                                   PassInstrumentationCallbacks *PIC)
      : CodeGenPassBuilder(TM, Opts, PIC) {}

  Error addInstSelector(PassManagerWrapper &PMW) const;
  void addPreEmitPass(PassManagerWrapper &PMW) const;
  void addPreEmitPass2(PassManagerWrapper &PMW) const;
  void addAsmPrinterBegin(PassManagerWrapper &PMW) const;
  void addAsmPrinter(PassManagerWrapper &PMW) const;
  void addAsmPrinterEnd(PassManagerWrapper &PMW) const;
};

Error PDP11CodeGenPassBuilder::addInstSelector(
    PassManagerWrapper &PMW) const {
  addMachineFunctionPass(PDP11ISelDAGToDAGPass(TM, getOptLevel()), PMW);
  return Error::success();
}

void PDP11CodeGenPassBuilder::addPreEmitPass(
    PassManagerWrapper &PMW) const {
  // Команда SOB из «dec; tst; bne» цикла сдвига (E3.11, §8.1) — до
  // релаксации, как в legacy-пайплайне (PDP11PassConfig::addPreEmitPass).
  addMachineFunctionPass(PDP11FormSOBPass(), PMW);
  // Штатная релаксация ветвей (E2.5, §12) — тот же проход, что и в
  // legacy-пайплайне (PDP11PassConfig::addPreEmitPass); канон —
  // AMDGPUCodeGenPassBuilder (BranchRelaxation.h).
  addMachineFunctionPass(BranchRelaxationPass(), PMW);
}

void PDP11CodeGenPassBuilder::addPreEmitPass2(PassManagerWrapper &PMW) const {
  // Раскрытие «сравнение + ветвь» (фикс дефекта E2.5): после
  // BranchRelaxation и укладки блоков — последним перед AsmPrinter
  // (в legacy — PDP11PassConfig::addPreEmitPass2).
  addMachineFunctionPass(PDP11ExpandBRCCPass(), PMW);
}

void PDP11CodeGenPassBuilder::addAsmPrinterBegin(
    PassManagerWrapper &PMW) const {
  addModulePass(PDP11AsmPrinterBeginPass(), PMW, /*Force=*/true);
}

void PDP11CodeGenPassBuilder::addAsmPrinter(PassManagerWrapper &PMW) const {
  addMachineFunctionPass(PDP11AsmPrinterPass(), PMW);
}

void PDP11CodeGenPassBuilder::addAsmPrinterEnd(PassManagerWrapper &PMW) const {
  addModulePass(PDP11AsmPrinterEndPass(), PMW);
}

} // namespace

void PDP11TargetMachine::registerPassBuilderCallbacks(PassBuilder &PB) {
#define GET_PASS_REGISTRY "PDP11PassRegistry.def"
#include "llvm/Passes/TargetPassRegistry.inc"
}

Error PDP11TargetMachine::buildCodeGenPipeline(
    ModulePassManager &MPM, ModuleAnalysisManager &MAM, raw_pwrite_stream &Out,
    raw_pwrite_stream *DwoOut, CodeGenFileType FileType,
    const CGPassBuilderOption &Opt, MCContext &Ctx,
    PassInstrumentationCallbacks *PIC) {
  auto CGPB = PDP11CodeGenPassBuilder(*this, Opt, PIC);
  return CGPB.buildPipeline(MPM, MAM, Out, DwoOut, FileType, Ctx);
}
