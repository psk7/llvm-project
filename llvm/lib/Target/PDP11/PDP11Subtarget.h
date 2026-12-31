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
// Машинный слой (E2.2): владеет PDP11InstrInfo (включая RegisterInfo) и
// оболочкой PDP11FrameLowering. TargetLowering — этап E2.4.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H
#define LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H

#include "PDP11FrameLowering.h"
#include "PDP11InstrInfo.h"
#include "PDP11ISelLowering.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "llvm/IR/DataLayout.h"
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

// Машинный слой (E2.2): инструкции/регистры и кадр (оболочка
// FrameLowering — полный пролог на E2.6; см. PDP11FrameLowering.h).
// По значению, как у MSP430Subtarget.
  PDP11InstrInfo InstrInfo;
  PDP11FrameLowering FrameLowering;

  /// TargetLowering (минимальный, этап E2.3 — раньше плана E2.4:
  /// ExpandIRInstsPass разыменовывает getTargetLowering() до селекции;
  /// см. PDP11ISelLowering.h и журнал PDP11.md §20). Владение — unique_ptr
  /// (канон Mips), создание — в ТЕЛЕ конструктора ПОСЛЕ разбора features
  /// (E3.7): таблица действий легализатора строится по флагам субтаргета
  /// (hasMUL — E3.7, далее hasEIS — E3.9+), а в списке инициализации флаги
  /// ещё не разобраны — там hasXxx() возвращают умолчания (при владении по
  /// значению MUL не выбирался бы ни при каких -mcpu/-mattr).
  std::unique_ptr<const PDP11TargetLowering> TLInfo;

  /// Информация SelectionDAG (PDP11SelectionDAGInfo). Хранится через
  /// unique_ptr как у MSP430: объект небольшой и не требует члена
  /// в заголовке.
  std::unique_ptr<const SelectionDAGTargetInfo> TSInfo;

public:
  /// Конструктор: разбирает строку features и выставляет флаги.
  /// Параметр TM зарезервирован для этапа E2.4 (TargetLowering —
  /// как у MSP430Subtarget).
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

  /// Машинный слой (E2.2): инструкции/регистры/кадр; TargetLowering —
  /// минимальный E2.3 (полный — E2.4).
  const PDP11InstrInfo *getInstrInfo() const override { return &InstrInfo; }
  const PDP11FrameLowering *getFrameLowering() const override {
    return &FrameLowering;
  }
  const PDP11RegisterInfo *getRegisterInfo() const override {
    return &getInstrInfo()->getRegisterInfo();
  }

  const PDP11TargetLowering *getTargetLowering() const override {
    return TLInfo.get();
  }

  /// Цикл SOB или libcall в функции с minsize (E3.11, §8.1 п.1): libcall
  /// выбирается, только если он короче цикла. Оценки в словах без учёта
  /// сохранения счётчика (CSR): libcall — 7 (величина-константа: «tst
  /// -(SP); mov SP,R1; mov n,@R1; jsr; tst (SP)+») / 6 (величина-регистр);
  /// цикл — по shiftLoopWords (PDP11ISelLowering.cpp): инициализация +
  /// проверка нуля + тело + sob; сдвиги i32/i64 (E3.12) — те же правило и
  /// функция (useWideShiftLoop, оценки libcall'а — ниже). При текущем ABI
  /// (второй аргумент libcall'а — стек) libcall не короче цикла никогда;
  /// оценка оставлена по §8.1 — при смене ABI решение перевернётся без
  /// правки lowering.
  static constexpr unsigned ShiftLibcallWordsConst = 7;
  static constexpr unsigned ShiftLibcallWordsReg = 6;
  static bool preferShiftLibcallForSize(unsigned LoopWords,
                                        unsigned LibcallWords) {
    return LibcallWords < LoopWords;
  }

  /// Сдвиги i32/i64 (E3.12, §8.2). Цепочка ×r против цикла SOB — по размеру
  /// (wideShiftChainMax): цепочка занимает r·(M + srl) слов, цикл —
  /// wideShiftLoopWords + ShiftLoopSaveWords (сохранение счётчика в CSR:
  /// типичный случай — слова результата занимают caller-saved R0..R3, и
  /// счётчику достаётся CSR; 0 = счётчик в свободном caller-saved); при
  /// равенстве — цепочка. Итог: i32 — shl/sra r <= 3, srl r <= 2; i64 —
  /// r <= 2 (порог один при любом CPU). i32 при +eis: что не взяла цепочка,
  /// идёт «ashc» над парой (при +1..+3 словах к циклу — быстрее; пара —
  /// CSR R2:R3, +2 слова на сохранение: при r <= 3 цепочка короче — 10 слов
  /// против 12); переменный srl — цикл (две пары дороже вдвое).
  /// Оценки libcall'а i32/i64 (слова, без CSR; «sub #6,SP; mov SP,R0; mov
  /// …,R1; mov R1,…(R0); jsr PC,__ashlsi3; add #6,SP» и длиннее для i64):
  /// 12/16 (константа/регистр), 16/22 — при текущем ABI всегда длиннее
  /// цикла (5..8 + 2).
  static constexpr unsigned ShiftLoopSaveWords = 2;
  static constexpr unsigned ShiftLibcallWords32Const = 12;
  static constexpr unsigned ShiftLibcallWords32Reg = 16;
  static constexpr unsigned ShiftLibcallWords64Const = 16;
  static constexpr unsigned ShiftLibcallWords64Reg = 22;

  const SelectionDAGTargetInfo *getSelectionDAGInfo() const override {
    return TSInfo.get();
  }
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11SUBTARGET_H
