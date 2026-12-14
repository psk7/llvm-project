//===-- PDP11Subtarget.h - субтаргет PDP-11 ----------------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Субтаргет PDP-11: набор feature'ов (mul/eis/fis/mxps/vm1/octal-asm) по
// -mcpu/-mattr (PDP11.md §5.1). Feature-флаги и их геттеры генерируются
// TableGen (GET_SUBTARGETINFO_MACRO); выбор процессора по умолчанию —
// generic (база PDP-11/40).
//
// Машинный слой субтаргета (PDP11InstrInfo/FrameLowering/TargetLowering)
// появится на этапах E2.2/E2.4 — до этого getRegisterInfo() возвращает
// nullptr (переопределение чисто виртуального метода). Это безопасно на
// этапе E2.1: CodeGen-пайплайн обращается к машинному слою только при
// обработке функций, а критерий E2.1 — модуль БЕЗ функций (см. план
// PDP11-STATE.md §4, E2.1).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H
#define LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H

#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include <memory>
#include <string>

// Сгенерированный базовый класс PDP11GenSubtargetInfo.
#define GET_SUBTARGETINFO_HEADER
#include "PDP11GenSubtargetInfo.inc"

namespace llvm {

class SelectionDAGTargetInfo;
class TargetMachine;
class Triple;

/// Субтаргет PDP-11 (см. комментарий к файлу).
class PDP11Subtarget : public PDP11GenSubtargetInfo {
  /// Якорь vtable: класс с виртуальными методами описан в заголовке,
  /// реализации — в PDP11Subtarget.cpp.
  virtual void anchor();

  /// Feature-флаги, генерируемые TableGen (HasMUL, HasEIS, HasFIS,
  /// HasMXPS, HasVM1, OctalAsm); заполняются ParseSubtargetFeatures.
#define GET_SUBTARGETINFO_MACRO(ATTRIBUTE, DEFAULT, GETTER) \
  bool ATTRIBUTE = DEFAULT;
#include "PDP11GenSubtargetInfo.inc"

  /// Информация SelectionDAG (PDP11SelectionDAGInfo). Хранится через
  /// unique_ptr как у MSP430: объект небольшой и не требует члена
  /// в заголовке.
  std::unique_ptr<const SelectionDAGTargetInfo> TSInfo;

public:
  /// Конструктор: разбирает строку features и выставляет флаги.
  /// Параметр TM зарезервирован для этапов E2.2+ (TargetLowering,
  /// FrameLowering — как у MSP430Subtarget).
  PDP11Subtarget(const Triple &TT, const std::string &CPU,
                 const std::string &FS, const TargetMachine &TM);

  ~PDP11Subtarget() override;

  /// Выбор имени процессора по умолчанию (generic) и разбор features.
  PDP11Subtarget &initializeSubtargetDependencies(StringRef CPU, StringRef FS);

  /// Разбор строки features (-mcpu/-mattr): выставляет feature-флаги.
  /// Определение генерируется TableGen (GET_SUBTARGETINFO_TARGET_DESC).
  void ParseSubtargetFeatures(StringRef CPU, StringRef TuneCPU, StringRef FS);

  /// Feature-геттеры (hasMUL()/hasEIS()/…): генерируются TableGen,
  /// используются предикатами инструкций в TD (§5.1).
#define GET_SUBTARGETINFO_MACRO(ATTRIBUTE, DEFAULT, GETTER) \
  bool GETTER() const { return ATTRIBUTE; }
#include "PDP11GenSubtargetInfo.inc"

  /// Машинный слой — этап E2.2 (PDP11RegisterInfo/InstrInfo, §5.2);
  /// до него nullptr (см. комментарий к файлу).
  const TargetRegisterInfo *getRegisterInfo() const override {
    return nullptr;
  }

  const SelectionDAGTargetInfo *getSelectionDAGInfo() const override {
    return TSInfo.get();
  }
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H
