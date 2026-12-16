//===-- PDP11MCCodeEmitter.cpp - Кодирование команд PDP-11 ------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Кодирование MCInst в машинный код (PDP11.md §6.1):
//
//  1. Первое слово собирает автогенерируемая getBinaryCodeForInstr:
//     фиксированные биты опкода + 6-битные поля упаковки {mode|reg},
//     которые возвращают EncoderMethod'ы getGenOpSrc/DstEncoding.
//
//  2. Доп. слова записываются вручную в АППАРАТНОМ порядке: сначала
//     доп. слово источника, затем приёмника (§6.1). Для выражений
//     создаются фиксации:
//       fixup_pdp11_16   — режимы 27/37 (константа/абсолютный);
//       fixup_pdp11_pc16 — режимы 67/77 (относительный, значение
//                          S+A-(P+2), P — адрес доп. слова);
//       fixup_pdp11_br8  — смещение Bcc/BR (в биты 7-0, значение 0);
//       fixup_pdp11_sob6 — смещение SOB.
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11BaseInfo.h"
#include "MCTargetDesc/PDP11FixupKinds.h"
#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/MC/MCCodeEmitter.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCFixup.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/Support/EndianStream.h"

#include <cstdint>

#define DEBUG_TYPE "mccodeemitter"

using namespace llvm;

// Коды инструкций PDP-11 из TableGen (enum MOV, MOVB, …).
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

namespace {

class PDP11MCCodeEmitter : public MCCodeEmitter {
  const MCInstrInfo &MCII;

  /// Текущее смещение (в байтах) следующего доп. слова относительно
  /// начала инструкции — для позиций фиксаций.
  mutable unsigned ExtOffset = 2;

  /// Автогенерируемая функция: первое слово по битам инструкции.
  uint64_t getBinaryCodeForInstr(const MCInst &MI,
                                  SmallVectorImpl<MCFixup> &Fixups,
                                  const MCSubtargetInfo &STI) const;

public:
  // MCContext эмиттеру не нужен (доп. слова пишутся вручную, выражений нет),
  // потому контекст и не хранится — clang предупреждал о неиспользуемом
  // приватном поле (-Wunused-private-field).
  PDP11MCCodeEmitter(const MCInstrInfo &MCII) : MCII(MCII) {}

  void encodeInstruction(const MCInst &MI, SmallVectorImpl<char> &CB,
                         SmallVectorImpl<MCFixup> &Fixups,
                         const MCSubtargetInfo &STI) const override;

  //--- EncoderMethod'ы (вызываются из PDP11GenMCCodeEmitter.inc) ---

  /// Стандартное кодирование операнда (регистры/константы без
  /// EncoderMethod): для регистра — его индекс 0..7, для imm — значение.
  unsigned getMachineOpValue(const MCInst &MI, const MCOperand &MO,
                             SmallVectorImpl<MCFixup> &Fixups,
                             const MCSubtargetInfo &STI) const {
    if (MO.isReg())
      return PDP11::getRegIndex(MO.getReg());
    return (unsigned)MO.getImm();
  }

  /// Упаковка источника {mode:3|reg:3} в биты 11-6.
  unsigned getGenOpSrcEncoding(const MCInst &MI, unsigned Op,
                               SmallVectorImpl<MCFixup> &Fixups,
                               const MCSubtargetInfo &STI) const {
    unsigned Mode = MI.getOperand(Op).getImm();
    unsigned RegIdx = PDP11::getRegIndex(MI.getOperand(Op + 1).getReg());
    return (Mode << 3) | RegIdx;
  }

  /// Упаковка приёмника {mode:3|reg:3} в биты 5-0.
  unsigned getGenOpDstEncoding(const MCInst &MI, unsigned Op,
                               SmallVectorImpl<MCFixup> &Fixups,
                               const MCSubtargetInfo &STI) const {
    unsigned Mode = MI.getOperand(Op).getImm();
    unsigned RegIdx = PDP11::getRegIndex(MI.getOperand(Op + 1).getReg());
    return (Mode << 3) | RegIdx;
  }

  /// Смещение Bcc/BR: значение кладёт фиксация fixup_pdp11_br8
  /// (выражение цели), в биты — 0.
  unsigned getBrTargetEncoding(const MCInst &MI, unsigned Op,
                               SmallVectorImpl<MCFixup> &Fixups,
                               const MCSubtargetInfo &STI) const {
    const MCOperand &Target = MI.getOperand(Op);
    if (Target.isExpr())
      addFixup(Fixups, /*Offset*/ 0, Target.getExpr(), PDP11::fixup_pdp11_br8,
               /*PCRel*/ true);
    return 0;
  }

  /// Смещение SOB: фиксация fixup_pdp11_sob6, в биты — 0.
  unsigned getSOBTargetEncoding(const MCInst &MI, unsigned Op,
                                SmallVectorImpl<MCFixup> &Fixups,
                                const MCSubtargetInfo &STI) const {
    const MCOperand &Target = MI.getOperand(Op);
    if (Target.isExpr())
      addFixup(Fixups, 0, Target.getExpr(), PDP11::fixup_pdp11_sob6,
               /*PCRel*/ true);
    return 0;
  }

private:
  static void addFixup(SmallVectorImpl<MCFixup> &Fixups, uint32_t Offset,
                       const MCExpr *Value, PDP11::Fixups Kind, bool PCRel) {
    Fixups.push_back(MCFixup::create(Offset, Value,
                                     static_cast<MCFixupKind>(Kind), PCRel));
  }

  /// Запись одного доп. слова (imm — значение; expr — фиксация).
  /// Возвращает false, если доп. слово не требуется.
  bool emitExtWord(const MCOperand &Mode, const MCOperand &Reg,
                   const MCOperand &Ext, SmallVectorImpl<char> &CB,
                   SmallVectorImpl<MCFixup> &Fixups) const;
};

/// Доп. слово одного GenOp: 16 бит LE; для выражений — фиксация.
/// Выбор вида фиксации по (mode, reg):
///   PC (reg=7): режимы 2/3 — абсолютная (fixup_pdp11_16),
///               режимы 6/7 — относительная (fixup_pdp11_pc16);
///   остальные:  режимы 6/7 — абсолютная (смещение X).
bool PDP11MCCodeEmitter::emitExtWord(const MCOperand &Mode,
                                     const MCOperand &Reg,
                                     const MCOperand &Ext,
                                     SmallVectorImpl<char> &CB,
                                     SmallVectorImpl<MCFixup> &Fixups) const {
  unsigned ModeV = Mode.getImm();
  unsigned RegIdx = PDP11::getRegIndex(Reg.getReg());
  if (!PDP11::hasExtWord(ModeV, RegIdx))
    return false;

  uint16_t Word = 0;
  if (Ext.isImm()) {
    // Переполнение доп. слова (§3.4): константы вне 16 бит отклоняет
    // парсер (диагностика с позицией); сюда такая может попасть только
    // из CodeGen (E2+) или ручной сборки MCInst — молчаливое усечение
    // недопустимо, ловим assert'ом.
    assert(Ext.getImm() >= INT16_MIN && Ext.getImm() <= UINT16_MAX &&
           "Константа доп. слова не влезает в 16 бит");
    Word = static_cast<uint16_t>(Ext.getImm());
  } else {
    assert(Ext.isExpr() && "Ожидалось imm или выражение в доп. слове");
    bool IsPCRel =
        RegIdx == 7 && (ModeV == 6 || ModeV == 7); // режимы 67/77
    addFixup(Fixups, ExtOffset, Ext.getExpr(),
             IsPCRel ? PDP11::fixup_pdp11_pc16 : PDP11::fixup_pdp11_16,
             IsPCRel);
  }
  support::endian::write<uint16_t>(CB, Word, llvm::endianness::little);
  ExtOffset += 2;
  return true;
}

void PDP11MCCodeEmitter::encodeInstruction(
    const MCInst &MI, SmallVectorImpl<char> &CB,
    SmallVectorImpl<MCFixup> &Fixups, const MCSubtargetInfo &STI) const {
  const MCInstrDesc &Desc = MCII.get(MI.getOpcode());
  PDP11::Format F = static_cast<PDP11::Format>(Desc.TSFlags & 0xf);
  ExtOffset = 2; // первое доп. слово — сразу за первым словом

  // Псевдо релаксации: «B!cc .+6 ; JMP target» (§6.5).
  // B!cc пропускает 4-байтовый JMP (смещение +2 слова), JMP идёт
  // относительным (режим 67) с фиксацией на цели.
  if (F == PDP11::FmtRelBr) {
    unsigned InvertedOp = MI.getOperand(0).getImm(); // код B!cc (биты 15-8)
    uint16_t SkipJmp = static_cast<uint16_t>((InvertedOp << 8) | 0b10);
    support::endian::write<uint16_t>(CB, SkipJmp, llvm::endianness::little);
    // JMP @rel = 000167: опкод 0o0001 (биты 15-6), режим 6, регистр PC.
    uint16_t JmpWord = static_cast<uint16_t>((1u << 6) | (PDP11::AM_IX << 3) | 7);
    support::endian::write<uint16_t>(CB, JmpWord, llvm::endianness::little);
    // Доп. слово JMP (по смещению 4) — фиксация pc16; значение — фиксатором.
    const MCOperand &Target = MI.getOperand(1);
    if (Target.isExpr())
      addFixup(Fixups, 4, Target.getExpr(), PDP11::fixup_pdp11_pc16,
               /*PCRel*/ true);
    support::endian::write<uint16_t>(CB, 0, llvm::endianness::little);
    return;
  }

  // Первое слово (биты из TableGen + упаковки EncoderMethod'ами).
  uint16_t FirstWord =
      static_cast<uint16_t>(getBinaryCodeForInstr(MI, Fixups, STI));
  support::endian::write<uint16_t>(CB, FirstWord, llvm::endianness::little);

  // Доп. слова — в аппаратном порядке: источник, затем приёмник (§6.1).
  PDP11::GenOpLayout L = PDP11::getGenOpLayout(F);
  if (L.SrcFirst) {
    if (L.hasSrc())
      emitExtWord(MI.getOperand(L.SrcIdx), MI.getOperand(L.SrcIdx + 1),
                  MI.getOperand(L.SrcIdx + 2), CB, Fixups);
    if (L.hasDst())
      emitExtWord(MI.getOperand(L.DstIdx), MI.getOperand(L.DstIdx + 1),
                  MI.getOperand(L.DstIdx + 2), CB, Fixups);
  } else {
    if (L.hasDst())
      emitExtWord(MI.getOperand(L.DstIdx), MI.getOperand(L.DstIdx + 1),
                  MI.getOperand(L.DstIdx + 2), CB, Fixups);
    if (L.hasSrc())
      emitExtWord(MI.getOperand(L.SrcIdx), MI.getOperand(L.SrcIdx + 1),
                  MI.getOperand(L.SrcIdx + 2), CB, Fixups);
  }
}

} // namespace

MCCodeEmitter *llvm::createPDP11MCCodeEmitter(const MCInstrInfo &II,
                                              MCContext &) {
  return new PDP11MCCodeEmitter(II);
}

// Автогенерируемая часть: getBinaryCodeForInstr + вызовы EncoderMethod'ов.
#include "PDP11GenMCCodeEmitter.inc"
