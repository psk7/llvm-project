//===-- PDP11TargetMachine.cpp - TargetMachine для PDP-11
//------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetMachine PDP-11 (этап E2.1): регистрация цели
// (LLVMInitializePDP11Target), DataLayout из PDP11.md §7.1, объектный
// файл — базовый ELF, конфигурация CodeGen-проходов (legacy-пайплайн llc;
// PDP11PassConfig: селектор — E2.3, PDP11FormSOB + BranchRelaxation в
// addPreEmitPass — E3.11/E2.5), функция-специфичная информация
// (createMachineFunctionInfo → PDP11MachineFunctionInfo, E2.6). Новый
// CodeGen-пайплайн (-enable-new-pm) — PDP11CodeGenPassBuilder.cpp (E2.3);
// addPreEmitPass2 обоих пайплайнов — раскрытие «сравнение + ветвь» (фикс
// дефекта E2.5, PDP11ExpandBRCC.cpp).
//
//===----------------------------------------------------------------------===//

#include "PDP11TargetMachine.h"
#include "PDP11.h"
#include "PDP11MachineFunctionInfo.h"
#include "PDP11TargetTransformInfo.h"
#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/CodeGen/Passes.h" // BranchRelaxationPassID (addPreEmitPass)
#include "llvm/CodeGen/TargetLoweringObjectFileImpl.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"
#include <optional>

using namespace llvm;

/// Регистрация TargetMachine PDP-11 (вызывается InitializeAllTargets).
/// Здесь же регистрируются метаданные legacy-проходов (селектор, принтер).
extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void LLVMInitializePDP11Target() {
  // Фабрика TargetMachine, привязанная к цели из E1 (getThePDP11Target).
  RegisterTargetMachine<PDP11TargetMachine> X(getThePDP11Target());

  // Метаданные legacy-проходов (INITIALIZE_PASS в их .cpp): селектор
  // (E2.3) и AsmPrinter (E2.1).
  PassRegistry &PR = *PassRegistry::getPassRegistry();
  initializePDP11DAGToDAGISelLegacyPass(PR);
  initializePDP11AsmPrinterPass(PR);
  initializePDP11ExpandBRCCLegacyPass(PR);
  initializePDP11FormSOBLegacyPass(PR);
}

/// Модель релокаций: только статическая; PIC — этап E7 (PDP11.md §14.3).
static Reloc::Model getEffectiveRelocModel(std::optional<Reloc::Model> RM) {
  return RM.value_or(Reloc::Static);
}

PDP11TargetMachine::PDP11TargetMachine(
    const Target &T, const Triple &TT, StringRef CPU, StringRef FS,
    const TargetOptions &Options, std::optional<Reloc::Model> RM,
    std::optional<CodeModel::Model> CM, CodeGenOptLevel OL, bool JIT)
    // DataLayout — фиксированная строка ТЗ §7.1: маленький endian, все
    // указатели/выравнивания 16-бит; i32/i64 хранятся выровненными по слову.
    : CodeGenTargetMachineImpl(
          T,
          "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16",
          TT, CPU, FS, Options, getEffectiveRelocModel(RM),
          getEffectiveCodeModel(CM, CodeModel::Small), OL),
      TLOF(std::make_unique<TargetLoweringObjectFileELF>()),
      Subtarget(TT, std::string(CPU), std::string(FS), *this) {
  // Создать MCAsmInfo/MCSubtargetInfo/… по фабрикам E1.
  initAsmInfo();
}

PDP11TargetMachine::~PDP11TargetMachine() = default;

TargetTransformInfo
PDP11TargetMachine::getTargetTransformInfo(const Function &F) const {
  return TargetTransformInfo(std::make_unique<PDP11TTIImpl>(this, F));
}

namespace {

/// Конфигурация CodeGen-проходов PDP-11 (legacy-пайплайн llc).
class PDP11PassConfig : public TargetPassConfig {
public:
  PDP11PassConfig(PDP11TargetMachine &TM, PassManagerBase &PM)
      : TargetPassConfig(TM, PM) {}

  PDP11TargetMachine &getPDP11TargetMachine() const {
    return getTM<PDP11TargetMachine>();
  }

  /// Установка инструкционного селектора. Селектор появится на E2.3
  /// (createPDP11ISelDag по образцу MSP430PassConfig::addInstSelector);
  /// на E2.1 возвращаем false без добавления проходов — пайплайн полон,
  /// но селекции не происходит (llc обрабатывает только модули без
  /// функций, критерий E2.1 в PDP11-STATE.md §4).
  bool addInstSelector() override;

  /// PDP11FormSOB (E3.11, §8.1) и штатный BranchRelaxation (E2.5, §12):
  /// после RA, перед эмитом — релаксация дальних Bcc/BR (канон RISCV/AVR).
  void addPreEmitPass() override;

  /// Раскрытие псевдо-терминаторов «сравнение + ветвь» (фикс дефекта
  /// E2.5): после BranchRelaxation — последним, перед AsmPrinter.
  void addPreEmitPass2() override;
};

} // end anonymous namespace

bool PDP11PassConfig::addInstSelector() {
  // Селектор PDP-11 (E2.3): PDP11ISelDAGToDAG.cpp, шаблоны —
  // PDP11InstrCodeGen.td (MSP430-канон SelectionDAGISel).
  addPass(createPDP11ISelDag(getPDP11TargetMachine(), getOptLevel()));
  return false;
}

void PDP11PassConfig::addPreEmitPass() {
  // Команда SOB из «dec; tst; bne» цикла сдвига (E3.11, §8.1) — до
  // релаксации: BranchRelaxation ведёт размеры блоков по уже слитой паре.
  addPass(createPDP11FormSOBPass());
  // Штатная релаксация ветвей (E2.5, §12): Bcc/BR ±256 байт от PC+2;
  // дальние условные проход строит через reverseBranchCondition +
  // insertBranch, дальний безусловный — insertIndirectBranch (JMP_cg).
  // Канон RISCV/AVR/LoongArch (BranchRelaxationPassID, Passes.h).
  addPass(&BranchRelaxationPassID);
}

void PDP11PassConfig::addPreEmitPass2() {
  // Пара «CMP/BIT/TST + Bcc» существует раздельно только в самом конце —
  // ни один общий проход не может вставить команду между ними.
  addPass(createPDP11ExpandBRCCPass());
}

TargetPassConfig *
PDP11TargetMachine::createPassConfig(PassManagerBase &PM) {
  return new PDP11PassConfig(*this, PM);
}

// Функция-специфичная информация (E2.6): PDP11MachineFunctionInfo.
MachineFunctionInfo *PDP11TargetMachine::createMachineFunctionInfo(
    BumpPtrAllocator &Allocator, const Function &F,
    const TargetSubtargetInfo *STI) const {
  return PDP11MachineFunctionInfo::create<PDP11MachineFunctionInfo>(Allocator,
                                                                    F, STI);
}

// Новый CodeGen-пайплайн: registerPassBuilderCallbacks и
// buildCodeGenPipeline определены в PDP11CodeGenPassBuilder.cpp, где
// виден класс PDP11CodeGenPassBuilder (MSP430-канон).
