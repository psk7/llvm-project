//===-- PDP11TargetMachine.h - TargetMachine для PDP-11 ----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Объявление целевого TargetMachine PDP-11 (этап E2.1). DataLayout —
// 16-битный, фиксированная строка из PDP11.md §7.1 (не computeDataLayout,
// как у MSP430: строка согласована ТЗ). Модель релокаций по умолчанию —
// статическая; PIC — этап E7 (§14.3).
//
// Пайплайн — legacy TargetPassConfig (путь llc по умолчанию в LLVM 23;
// llc -enable-new-pm использует buildCodeGenPipeline — подключается на
// E2.3 вместе с проходом ISel).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11TARGETMACHINE_H
#define LLVM_LIB_TARGET_PDP11_PDP11TARGETMACHINE_H

#include "PDP11Subtarget.h"
#include "llvm/CodeGen/CodeGenTargetMachineImpl.h"
#include <memory>
#include <optional>

namespace llvm {

class Function;
class StringRef;
class TargetLoweringObjectFile;
class TargetPassConfig;
class TargetSubtargetInfo;
class TargetTransformInfo;

/// TargetMachine цели PDP-11.
class PDP11TargetMachine : public CodeGenTargetMachineImpl {
  /// Снижение объектного файла: базовый TargetLoweringObjectFileELF
  /// (кастомизация секций — по мере необходимости, план E2.1).
  std::unique_ptr<TargetLoweringObjectFile> TLOF;

  /// Единственный субтаргет на TargetMachine: набор features не зависит
  /// от конкретной функции (вся адресация/ABI 16-битные).
  PDP11Subtarget Subtarget;

public:
  PDP11TargetMachine(const Target &T, const Triple &TT, StringRef CPU,
                     StringRef FS, const TargetOptions &Options,
                     std::optional<Reloc::Model> RM,
                     std::optional<CodeModel::Model> CM, CodeGenOptLevel OL,
                     bool JIT);

  ~PDP11TargetMachine() override;

  const PDP11Subtarget *getSubtargetImpl(const Function &F) const override {
    return &Subtarget;
  }

  TargetLoweringObjectFile *getObjFileLowering() const override {
    return TLOF.get();
  }

  /// Конфигурация CodeGen-проходов (PDP11PassConfig в .cpp).
  TargetPassConfig *createPassConfig(PassManagerBase &PM) override;

  /// Функция-специфичная информация PDP-11 (E2.6): PDP11MachineFunctionInfo
  /// — регистр sret, размер CSR-области, vararg-FI (канон MSP430).
  MachineFunctionInfo *
  createMachineFunctionInfo(BumpPtrAllocator &Allocator, const Function &F,
                            const TargetSubtargetInfo *STI) const override;

  /// Новый CodeGen-пайплайн (llc -enable-new-pm): PDP11CodeGenPassBuilder
  /// собирается в PDP11TargetMachine.cpp (MSP430-канон). Включён на E2.3
  /// вместе с проходом ISel.
  void registerPassBuilderCallbacks(PassBuilder &PB) override;

  Error buildCodeGenPipeline(ModulePassManager &MPM, ModuleAnalysisManager &MAM,
                            raw_pwrite_stream &Out, raw_pwrite_stream *DwoOut,
                            CodeGenFileType FileType,
                            const CGPassBuilderOption &Opt, MCContext &Ctx,
                            PassInstrumentationCallbacks *PIC) override;

  /// TTI цели (минимальный PDP11TTIImpl от BasicTTIImpl, E2.1).
  TargetTransformInfo getTargetTransformInfo(const Function &F) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11TARGETMACHINE_H
