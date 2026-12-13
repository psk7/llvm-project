//===-- PDP11BaseInfo.h - Базовые описания PDP-11 ------------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Общие сведения об архитектуре PDP-11, используемые всеми частями MC-слоя:
// режимы адресации, формат инструкции (TSFlags), размер инструкции.
// Никакой «магии чисел» в остальных файлах быть не должно — все коды
// режимов проходят через enum ниже (требование ТЗ п.40).
//
// Ссылки: PDP11.md §1.2 (режимы), §6.1 (модель GenOp), §6.2 (размеры).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11BASEINFO_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11BASEINFO_H

#include "llvm/ADT/StringRef.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrDesc.h"

namespace llvm {

class MCInstrDesc;

namespace PDP11 {

/// Режимы адресации PDP-11: 6-битное поле команды mode:3|reg:3 (§1.2).
/// Значения 27/37/67/77 — «режимы через PC» с фиксированным reg=7:
/// перечислены отдельно, так как имеют особый синтаксис и семантику
/// (константа, абсолютный адрес, относительный, косвенный относительный).
enum AM : unsigned {
  AM_Rn = 0,    ///< Rn  — регистровый
  AM_IR = 1,    ///< @Rn — косвенный регистровый (синоним (Rn))
  AM_AI = 2,    ///< (Rn)+ — автоинкрементный
  AM_AID = 3,   ///< @(Rn)+ — косвенный автоинкрементный
  AM_AD = 4,    ///< -(Rn) — автодекрементный
  AM_ADD = 5,   ///< @-(Rn) — косвенный автодекрементный
  AM_IX = 6,    ///< X(Rn) — индексный (с доп. словом X)
  AM_IXD = 7,   ///< @X(Rn) — косвенный индексный
  AM_Imm = 027, ///< #n — непосредственный (PC, режим 2)
  AM_Abs = 037, ///< @#A — абсолютный (PC, режим 3)
  AM_Rel = 067, ///< A — относительный (PC, режим 6)
  AM_RelD = 077 ///< @A — косвенный относительный (PC, режим 7)
};

/// Числовой 3-битный код режима для упаковки в биты инструкции (0..7).
/// Для «режимов через PC» (27/37/67/77) код режима — средняя восьмеричная
/// цифра записи: 027->2, 037->3, 067->6, 077->7.
inline unsigned encodeMode(AM M) {
  unsigned V = static_cast<unsigned>(M);
  return V < 8 ? V : (V >> 3);
}

/// Коды условий переходов Bcc/BR — биты 15-8 слова инструкции
/// (§1.3; базовое слово = код << 8 | смещение). Дублирует константы
/// класса FBr в PDP11InstrInfo.td — при изменении сверять обе таблицы!
enum Bcc : unsigned {
  Bcc_BR = 1,   ///< br  — 000400
  Bcc_BNE = 2,  ///< bne — 001000
  Bcc_BEQ = 3,  ///< beq — 001400
  Bcc_BGE = 4,  ///< bge — 002000
  Bcc_BLT = 5,  ///< blt — 002400
  Bcc_BGT = 6,  ///< bgt — 003000
  Bcc_BLE = 7,  ///< ble — 003400
  Bcc_BPL = 128,  ///< bpl — 100000
  Bcc_BMI = 129,  ///< bmi — 100400
  Bcc_BHI = 130,  ///< bhi — 101000
  Bcc_BLOS = 131, ///< blos — 101400
  Bcc_BVC = 132,  ///< bvc — 102000
  Bcc_BVS = 133,  ///< bvs — 102400
  Bcc_BCC = 134,  ///< bcc — 103000
  Bcc_BCS = 135   ///< bcs — 103400
};

/// Номер регистра (0..7) по физическому регистру (R0..R7/SP/PC).
/// Определение — в PDP11MCTargetDesc.cpp (там доступен сгенерированный
/// enum регистров PDP11::R0…R7).
unsigned getRegIndex(MCRegister PhysReg);

/// Индексы SP и PC в нумерации регистров 0..7 (R6 = SP, R7 = PC).
/// Используются вместо «магии чисел» в проверках режимов адресации.
constexpr unsigned SPRegIdx = 6;
constexpr unsigned PCRegIdx = 7;

/// Есть ли у операнда доп. слово (режимы 6, 7, 27, 37, 67, 77)?
/// RegIdx — номер регистра 0..7 (7 = PC).
inline bool hasExtWord(unsigned Mode, unsigned RegIdx) {
  if (RegIdx == PCRegIdx) // PC: #, @#, rel, @rel — все с доп. словом
    return Mode == 2 || Mode == 3 || Mode == 6 || Mode == 7;
  return Mode == 6 || Mode == 7;
}

/// Шаг автоинкремента/автодекремента: для SP/PC — всегда 2 (§1.4 п.2).
/// Байтовые операции дают шаг 1 для остальных регистров; различение
/// словная/байтовая выполняется по опкоду (в CodeGen, этапы E2+).
inline unsigned sideEffectStep(unsigned Mode, unsigned RegIdx, bool IsByte) {
  if (RegIdx == SPRegIdx || RegIdx == PCRegIdx)
    return 2;
  return IsByte ? 1 : 2;
}

/// Формат инструкции — младшие биты поля TSFlags MCInstrDesc.
/// Определяет структуру операндов MCInst: где стоят «общие операнды»
/// (GenOp, три MCOperand: mode, reg, ext), что нужно кодировщику,
/// дизассемблеру и расчёту размера (§6.1).
enum Format : unsigned {
  FmtZero = 0,  ///< без операндов: HALT, RTI, NOP, флаги CLC/SCC, START…
  Fmt1 = 1,     ///< двухоперандные: op(4) | src(6) | dst(6)
  FmtBr = 6,    ///< переходы Bcc/BR: op(8) | off(8); цель — операнд 0
  Fmt2 = 2,     ///< однооперандные: op(10) | dst(6)
  FmtJSR = 3,   ///< JSR:   op(6) | reg(3) | dst(6)
  FmtXOR = 4,   ///< XOR:   op(6) | reg(3) | src(6)
  FmtEIS = 5,   ///< MUL/DIV/ASH/ASHC: op(6) | reg(3) | src(6)
  FmtSOB = 7,   ///< SOB:   op(6) | reg(3) | off(6)
  FmtRTS = 8,   ///< RTS:   op(13) | reg(3)
  FmtFIS = 9,   ///< FADD…FDIV: op(13) | reg(3)
  FmtMARK = 10, ///< MARK:  op(10) | imm(6)
  FmtTrap = 11, ///< EMT/TRAP: op(8) | imm(8)
  FmtMTPS = 12, ///< MTPS:  op(10) | src(6)
  FmtMFPS = 13, ///< MFPS:  op(10) | dst(6)
  FmtRelBr = 14, ///< Псевдо релаксации: B!cc .+6 ; JMP (§6.5)
};

/// Позиции «общих операндов» (GenOp) в MCInst по формату: индекс первого
/// MCOperand тройки; ~0u — операнда этого рода нет. SrcFirst=true —
/// доп. слово источника записывается раньше приёмника (аппаратный
/// порядок слов, §6.1).
struct GenOpLayout {
  unsigned SrcIdx;
  unsigned DstIdx;
  bool SrcFirst;
  bool hasSrc() const { return SrcIdx != ~0u; }
  bool hasDst() const { return DstIdx != ~0u; }
};

inline GenOpLayout getGenOpLayout(Format F) {
  switch (F) {
  case Fmt1:
    return {0, 3, true};
  case Fmt2:
  case FmtMFPS:
    return {~0u, 0, true};
  case FmtJSR:
    return {~0u, 1, true};
  case FmtXOR:
  case FmtEIS:
    return {1, ~0u, true};
  case FmtMTPS:
    // У MTPS единственный GenOp (источник) стоит на позиции 0.
    return {0, ~0u, true};
  default:
    return {~0u, ~0u, true};
  }
}

/// Есть ли у инструкции хотя бы один GenOp (т.е. переменная длина)?
inline bool hasGenOp(Format F) {
  GenOpLayout L = getGenOpLayout(F);
  return L.hasSrc() || L.hasDst();
}

/// Формат инструкции по TSFlags MCInstrDesc: младшие 4 бита TSFlags —
/// enum Format (значения 0..14, см. выше). Единая точка доступа для
/// всех потребителей (PDP11MCChecks, эмиттер, анализ).
inline Format getFormat(const MCInstrDesc &Desc) {
  return static_cast<Format>(Desc.TSFlags & 0xf);
}

/// Размер инструкции в байтах по собранной MCInst: 2 + 2 за каждое доп.
/// слово (§6.2). Определение — в PDP11MCTargetDesc.cpp (нужен доступ
/// к сгенерированному enum регистров).
unsigned getInstSizeInBytes(const MCInst &MI, const MCInstrDesc &Desc);

} // namespace PDP11
} // namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11BASEINFO_H
