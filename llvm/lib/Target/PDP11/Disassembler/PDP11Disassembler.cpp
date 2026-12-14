//===-- PDP11Disassembler.cpp - Дизассемблер PDP-11 --------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Дизассемблер PDP-11 (PDP11.md §6.4; подход TableGen-таблиц + DecoderMethod,
// журнал решений §20):
//
//  * Первое слово (16 бит) декодируется генерированной таблицей по
//    фиксированным битам опкода.
//  * «Общие операнды» (GenOp) декодируются методами DecodeGenOpSrc/Dst:
//    в параметр Field приходит упаковка {mode|reg} из битов инструкции;
//    доп. слово читается из кэшированного буфера дизассемблера.
//  * Размер инструкции переменный (2/4/6 байт): он равен числу слов,
//    фактически потреблённых при декодировании (счётчик CurExtWord).
//  * Цели Bcc/SOB декодируются в MCConstantExpr абсолютного адреса
//    (для печати адреса и MCInstrAnalysis::evaluateBranch).
//  * Инструкции расширений (EIS/FIS/MUL/MXPS/VM1) без нужной feature
//    не совпадают в таблице (предикаты) — слово не декодируется.
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11BaseInfo.h"
#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCDecoder.h"
#include "llvm/MC/MCDecoderOps.h"
#include "llvm/MC/MCDisassembler/MCDisassembler.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"
#include "llvm/Support/Endian.h"
#include "llvm/Support/MathExtras.h"

using namespace llvm;
using namespace llvm::MCD;

#define DEBUG_TYPE "pdp11-disassembler"

#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Feature-константы (FeatureMUL и т.п.) — для предикатов таблиц декодера.
#define GET_SUBTARGETINFO_ENUM
#include "PDP11GenSubtargetInfo.inc"

// Enum регистров PDP11::R0…R7 приходит из PDP11MCTargetDesc.h.

typedef MCDisassembler::DecodeStatus DecodeStatus;

namespace {

/// Дизассемблер PDP-11.
///
/// Доп. слова читаются кастомными методами декодирования из кэша буфера
/// текущей инструкции; они получают указатель на этот объект через
/// параметр Decoder генерированного кода. Поля кэша — mutable:
/// декодирование выполняется в константных методах.
class PDP11Disassembler : public MCDisassembler {
public:
  PDP11Disassembler(const MCSubtargetInfo &STI, MCContext &Ctx)
      : MCDisassembler(STI, Ctx) {}

  DecodeStatus getInstruction(MCInst &Instr, uint64_t &Size,
                              ArrayRef<uint8_t> Bytes, uint64_t Address,
                              raw_ostream &CStream) const override;

  /// PDP-11 — строго слово-выровненный ISA: при неудачном декодировании
  /// потребителю разумно пропускать ЦЕЛОЕ слово (по образцу
  /// ARMDisassembler::suggestBytesToSkip для Arm-состояния); иначе
  /// побайтовый сдвиг разваливает весь последующий поток. Хвост в 1
  /// байт (нечётная длина секции) — пропускаем байт.
  uint64_t suggestBytesToSkip(ArrayRef<uint8_t> Bytes,
                             uint64_t Address) const override {
    return Bytes.size() < 2 ? 1 : 2;
  }

  //--- Кэш буфера (используется методами декодирования GenOp) ---
  // mutable: декодирование выполняется из константных методов.
  mutable ArrayRef<uint8_t> CurBytes;
  mutable uint64_t CurAddress = 0;
  /// Индекс следующего доп. слова (в словах от начала инструкции);
  /// после декодирования равен полному размеру инструкции в словах.
  mutable unsigned CurExtWord = 1;

  /// Чтение доп. слова по индексу WordIdx (1..2) из кэша.
  bool readExtWord(unsigned WordIdx, uint16_t &Word) const {
    unsigned Off = WordIdx * 2;
    if (CurBytes.size() < Off + 2)
      return false;
    Word = support::endian::read16le(CurBytes.data() + Off);
    return true;
  }

  /// Адрес доп. слова (для PC-относительных форм).
  uint64_t extWordAddress(unsigned WordIdx) const {
    return CurAddress + WordIdx * 2;
  }

  /// Зафиксировать буфер перед декодированием инструкции.
  void setBuffer(ArrayRef<uint8_t> Bytes, uint64_t Address) const {
    CurBytes = Bytes;
    CurAddress = Address;
    CurExtWord = 1;
  }
};

//--- Методы декодирования (вызываются из PDP11GenDisassemblerTables.inc) ---

/// Доп. слово GenOp + три MCOperand (mode, reg, ext).
/// Field — упаковка {mode:3|reg:3}.
static DecodeStatus appendGenOp(MCInst &MI, unsigned Field,
                                const PDP11Disassembler *D) {
  unsigned Mode = (Field >> 3) & 07;
  unsigned RegIdx = Field & 07;

  // Доп. слово есть у режимов 6/7 (и всех PC-форм 2/3/6/7).
  bool NeedExt = PDP11::hasExtWord(Mode, RegIdx);
  uint16_t ExtWord = 0;
  if (NeedExt) {
    unsigned WordIdx = D->CurExtWord;
    if (!D->readExtWord(WordIdx, ExtWord))
      return MCDisassembler::Fail;
    D->CurExtWord++;
  }

  MI.addOperand(MCOperand::createImm(Mode));
  MI.addOperand(MCOperand::createReg(PDP11::R0 + RegIdx));

  // Содержимое доп. слова по форме:
  //   PC (reg 7), режимы 2/3 — константа/абсолютный адрес: как есть;
  //   PC, режимы 6/7 — относительный: значение + (адрес слова + 2),
  //                    создаётся выражением абсолютного адреса цели
  //                    (с 16-битным wraparound адресного пространства);
  //   остальные режимы 6/7 — смещение X: как есть.
  if (!NeedExt) {
    MI.addOperand(MCOperand::createImm(0));
  } else if (RegIdx == 7 && (Mode == 2 || Mode == 3)) {
    MI.addOperand(MCOperand::createImm(ExtWord));
  } else if (RegIdx == 7 && (Mode == 6 || Mode == 7)) {
    // Относительная адресация (режимы 67/77): доп. слово — ЗНАКОВОЕ смещение
    // от «PC после слова» = адрес доп. слова + 2; цель заворачивается по
    // модулю 64К, как в реальном процессоре (§0).
    int64_t Target = SignExtend64<16>(ExtWord) +
                     D->extWordAddress(D->CurExtWord - 1) + 2;
    const MCExpr *Expr =
        MCConstantExpr::create(Target & 0xffff, D->getContext());
    MI.addOperand(MCOperand::createExpr(Expr));
  } else {
    MI.addOperand(MCOperand::createImm(ExtWord));
  }
  return MCDisassembler::Success;
}

/// Источник: поле битов 11-6 двухоперандной команды.
static DecodeStatus DecodeGenOpSrc(MCInst &MI, unsigned Field,
                                  uint64_t Address, const void *Decoder) {
  return appendGenOp(MI, Field, static_cast<const PDP11Disassembler *>(Decoder));
}

/// Приёмник: поле битов 5-0 (и позиция 5-0 форматов F2/JSR/EIS/…).
static DecodeStatus DecodeGenOpDst(MCInst &MI, unsigned Field,
                                   uint64_t Address, const void *Decoder) {
  return appendGenOp(MI, Field, static_cast<const PDP11Disassembler *>(Decoder));
}

/// Цель Bcc/BR: Field — смещение в словах от PC+2 (знаковое 8 бит).
static DecodeStatus DecodeBrTarget(MCInst &MI, unsigned Field,
                                    uint64_t Address, const void *Decoder) {
  int64_t Off = SignExtend64<8>(Field);
  const auto *D = static_cast<const PDP11Disassembler *>(Decoder);
  // Адресное пространство PDP-11 — 16 бит: заворачиваем по модулю 64К
  // (переход назад через ноль даёт «отрицательный» беззнаковый адрес).
  const MCExpr *Expr =
      MCConstantExpr::create((Address + 2 + 2 * Off) & 0xffff,
                             D->getContext());
  MI.addOperand(MCOperand::createExpr(Expr));
  return MCDisassembler::Success;
}

/// Цель SOB: Field — количество слов назад (6 бит); цель = PC+2 - 2*NN.
static DecodeStatus DecodeSOBTarget(MCInst &MI, unsigned Field,
                                    uint64_t Address, const void *Decoder) {
  const auto *D = static_cast<const PDP11Disassembler *>(Decoder);
  // Тот же 16-битный wraparound (§0).
  const MCExpr *Expr =
      MCConstantExpr::create((Address + 2 - 2 * Field) & 0xffff,
                             D->getContext());
  MI.addOperand(MCOperand::createExpr(Expr));
  return MCDisassembler::Success;
}

/// Регистр из 3-битного поля (позиции JSR/XOR/EIS/SOB/RTS/FIS).
static DecodeStatus DecodeGR16RegisterClass(MCInst &MI, unsigned RegNo,
                                             uint64_t Address,
                                             const void *Decoder) {
  if (RegNo > 7)
    return MCDisassembler::Fail;
  MI.addOperand(MCOperand::createReg(PDP11::R0 + RegNo));
  return MCDisassembler::Success;
}

} // namespace

// Генерированные таблицы декодирования; декларации методов выше.
#include "PDP11GenDisassemblerTables.inc"

namespace {

DecodeStatus PDP11Disassembler::getInstruction(MCInst &Instr, uint64_t &Size,
                                                ArrayRef<uint8_t> Bytes,
                                                uint64_t Address,
                                                raw_ostream &CStream) const {
  // Нужно минимум слово; собираем LE. На неудаче Size ОБЯЗАН быть 0
  // (канон MSP430): потребитель (llvm-objdump) не инициализирует Size
  // и при протухшем значении срезает байты за концом буфера (assert)
  // либо рассинхронизируется на нераспознанных словах в середине.
  if (Bytes.size() < 2) {
    Size = 0;
    return MCDisassembler::Fail;
  }

  uint16_t Insn = support::endian::read16le(Bytes.data());

  setBuffer(Bytes, Address);

  // Декодирование первого слова по фиксированным битам опкода.
  DecodeStatus Result =
      decodeInstruction(DecoderTable16, Instr, Insn, Address, this, STI);
  if (Result == MCDisassembler::Fail) {
    // Неизвестное/зарезервированное слово: пропускаем ЦЕЛОЕ слово.
    // Ненулевой Size на неудаче — контракт обоих потребителей
    // (llvm-objdump: «if (Size == 0) Size = suggestBytesToSkip(...)»,
    // llvm-mc: «if (Size == 0) Size = 1»), иначе побайтовый сдвиг
    // разваливает выравнивание всего последующего потока.
    Size = 2;
    return Result;
  }

  // Истинный размер: 2 * (число потреблённых слов) — счётчик доп. слов
  // вели кастомные методы декодирования (§6.2).
  Size = CurExtWord * 2;
  return Result;
}

} // namespace

namespace {

/// Фабрика дизассемблера (тип — Target::MCDisassemblerCtorTy).
static MCDisassembler *createPDP11Disassembler(const Target &,
                                               const MCSubtargetInfo &STI,
                                               MCContext &Ctx) {
  return new PDP11Disassembler(STI, Ctx);
}

} // namespace

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void
LLVMInitializePDP11Disassembler() {
  TargetRegistry::RegisterMCDisassembler(getThePDP11Target(),
                                         createPDP11Disassembler);
}
