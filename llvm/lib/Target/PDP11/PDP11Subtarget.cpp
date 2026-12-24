//===-- PDP11Subtarget.cpp - субтаргет PDP-11 ------------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация субтаргета PDP-11: разбор -mcpu/-mattr (ParseSubtargetFeatures
// генерируется TableGen), хранение машинного слоя (InstrInfo/RegisterInfo,
// E2.2; FrameLowering — E2.2/E2.4/E2.6), информации SelectionDAG и
// TargetLowering (E2.3–E2.6, см. PDP11ISelLowering.h).
//
//===----------------------------------------------------------------------===//

#include "PDP11Subtarget.h"
#include "PDP11SelectionDAGInfo.h"
#include "llvm/Target/TargetMachine.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-subtarget"

// Коды feature-битов (PDP11::FeatureEIS и т.п.) — нужны определению
// ParseSubtargetFeatures из раздела GET_SUBTARGETINFO_TARGET_DESC.
#define GET_SUBTARGETINFO_ENUM
#include "PDP11GenSubtargetInfo.inc"

// Определение ParseSubtargetFeatures (член PDP11Subtarget) и конструктор
// сгенерированного базового класса.
#define GET_SUBTARGETINFO_TARGET_DESC
#define GET_SUBTARGETINFO_CTOR
#include "PDP11GenSubtargetInfo.inc"

/// Якорь vtable (см. PDP11Subtarget.h).
void PDP11Subtarget::anchor() {}

PDP11Subtarget &PDP11Subtarget::initializeSubtargetDependencies(StringRef CPU,
                                                                StringRef FS) {
  // Процессор по умолчанию — generic: база PDP-11/40 без расширений
  // (PDP11.md §5.1, [СОГЛАСОВАНО]). Прочие модели: vm1a/vm1g/lsi11.
  StringRef CPUName = CPU;
  if (CPUName.empty())
    CPUName = "generic";

  ParseSubtargetFeatures(CPUName, /*TuneCPU*/ CPUName, FS);
  return *this;
}

PDP11Subtarget::PDP11Subtarget(const Triple &TT, const std::string &CPU,
                               const std::string &FS, const TargetMachine &TM)
    : PDP11GenSubtargetInfo(TT, CPU, /*TuneCPU*/ CPU, FS),
      InstrInfo(*this), FrameLowering(*this) {
  // Сначала features (-mcpu/-mattr), затем TargetLowering: его таблица
  // действий легализатора зависит от флагов (E3.7: MUL при +mul; EIS/FIS —
  // E3.9+). InstrInfo и FrameLowering от features не зависят.
  initializeSubtargetDependencies(CPU, FS);
  TLInfo = std::make_unique<PDP11TargetLowering>(TM, *this);
  TSInfo = std::make_unique<PDP11SelectionDAGInfo>();
}

PDP11Subtarget::~PDP11Subtarget() = default;
