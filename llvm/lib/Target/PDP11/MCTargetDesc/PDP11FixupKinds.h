//===-- PDP11FixupKinds.h - Види фиксаций PDP-11 --------------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Фиксации (fixups) ассемблера PDP-11 (PDP11.md §6.5) и их отображение
// в ELF-релокации (§3.2):
//
//   fixup_pdp11_16    — word16, S+A:        «#sym», «@#sym», «.word sym».
//   fixup_pdp11_pc16  — word16, S+A-(P+2):  PC-относительные режимы 67/77;
//                       P — адрес доп. слова; «PC после слова» = P+2,
//                       что эквивалентно addend -2 в R_PDP11_PC16.
//   fixup_pdp11_br8   — младший байт инструкции перехода: (S+A-(P+2))/2,
//                       диапазон -128..127 слов (P — адрес слова перехода).
//   fixup_pdp11_sob6  — младшие 6 бит SOB: (P+2-S)/2, назад, 0..63 слов.
//   fixup_pdp11_8     — byte, S+A:          «.byte sym».
//   fixup_pdp11_32    — word32 LE, S+A:     «.long».
//   fixup_pdp11_pc32  — word32 LE, S+A-P:   DWARF CFI pc-relative.
//
// Отдельной фиксации для SOB-релокации нет: SOB работает только внутри
// секции, выход за диапазон — ошибка (§3.2).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11FIXUPKINDS_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11FIXUPKINDS_H

#include "llvm/MC/MCFixup.h"
#include <cstdint>

namespace llvm {
namespace PDP11 {

enum Fixups : uint32_t {
  /// 16-битное абсолютное слово (режимы 27/37, .word).
  fixup_pdp11_16 = FirstTargetFixupKind,

  /// 16-битное PC-относительное доп. слово (режимы 67/77): S+A-(P+2).
  fixup_pdp11_pc16,

  /// Смещение Bcc/BR: биты 7-0 инструкции, (S+A-(P+2))/2, знаковое.
  fixup_pdp11_br8,

  /// Смещение SOB: биты 6-0 инструкции... (биты 5-0 + поле 077), (P+2-S)/2.
  fixup_pdp11_sob6,

  /// 8-битный абсолютный байт (.byte).
  fixup_pdp11_8,

  /// 32-битное абсолютное слово LE (.long, DWARF-смещения).
  fixup_pdp11_32,

  /// 32-битное PC-относительное слово LE (DWARF CFI).
  fixup_pdp11_pc32,

  // Маркер.
  LastTargetFixupKind,

  NumTargetFixupKinds = LastTargetFixupKind - FirstTargetFixupKind
};

} // end namespace PDP11
} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11FIXUPKINDS_H
