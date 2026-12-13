//===-- PDP11ELFObjectWriter.cpp - ELF-записыватель PDP-11 ------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Отображение фиксаций (PDP11FixupKinds.h) в ELF-релокации R_PDP11_*
// (PDP11.md §3.2). Нумерация релокаций частная; EM_PDP11 = 65 —
// официальный номер машины.
//
// Для PC-относительных релокаций применяется соглашение «PC после слова»:
// базовое значение фиксации уже содержит вычитание адреса доп. слова;
// остаточная поправка -2 входит в addend релокации (согласовано с
// PDP11AsmBackend::applyFixup и RelocationResolver, §6.5).
//
//===----------------------------------------------------------------------===//

#include "PDP11ELFObjectWriter.h"
#include "PDP11FixupKinds.h"
#include "llvm/BinaryFormat/ELF.h"
#include "llvm/MC/MCValue.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;

unsigned PDP11ELFObjectWriter::getRelocType(const MCFixup &Fixup,
                                            const MCValue &Target,
                                            bool IsPCRel) const {
  switch ((unsigned)Fixup.getKind()) {
  default:
    report_fatal_error("PDP11: неизвестный вид фиксации в ELF-писателе");

  // Generic-фиксации данных (FK_Data_*): приходят из директив значений
  // (.byte/.word/.short) на неразрешимые на этапе ассемблирования
  // выражения. По канону LLVM (как MSP430/X86) релокация на локальный
  // или временный символ записывается НА СЕКЦИЮ с аддендом-смещением
  // (ELFObjectWriter::recordRelocation), поэтому временные символы
  // «.Lpdp11$…» (§18) в таблицу символов не попадают.
  case FK_Data_1:
    return ELF::R_PDP11_8;

  case FK_Data_2:
    return ELF::R_PDP11_16;

  case FK_Data_4:
    return ELF::R_PDP11_32;

  case PDP11::fixup_pdp11_16:
    return ELF::R_PDP11_16;

  case PDP11::fixup_pdp11_pc16:
    // Доп. слово PC-относительных режимов 67/77.
    return ELF::R_PDP11_PC16;

  case PDP11::fixup_pdp11_br8:
    // Обычно разрешается ассемблером внутри секции; для символов другой
    // секции остаётся внешняя релокация.
    return ELF::R_PDP11_BR8;

  case PDP11::fixup_pdp11_sob6:
    // SOB за пределы секции невозможен (§3.2): ассемблер уже сообщил об
    // ошибке в applyFixup; сюда попадаем только с внутрисекционной целью,
    // не разрешённой на этапе записи.
    return ELF::R_PDP11_NONE;

  case PDP11::fixup_pdp11_8:
    return ELF::R_PDP11_8;

  case PDP11::fixup_pdp11_32:
    return ELF::R_PDP11_32;

  case PDP11::fixup_pdp11_pc32:
    return ELF::R_PDP11_PC32;
  }
}

MCObjectTargetWriter *llvm::createPDP11ELFObjectWriter(uint32_t OSABI,
                                                       uint16_t EMachine) {
  return new PDP11ELFObjectWriter(static_cast<uint8_t>(OSABI), EMachine);
}

std::unique_ptr<MCObjectTargetWriter>
llvm::createPDP11ELFObjectWriterPtr(uint32_t OSABI, uint16_t EMachine) {
  return std::unique_ptr<MCObjectTargetWriter>(
      createPDP11ELFObjectWriter(OSABI, EMachine));
}
