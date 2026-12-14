//===-- PDP11MCAsmInfo.cpp - Информация об ассемблере PDP-11 ----------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "PDP11MCAsmInfo.h"
#include "llvm/TargetParser/Triple.h"

using namespace llvm;

/// Основные свойства ассемблера PDP-11 (PDP11.md §6.3, §14.2):
///  - комментарии «;» (MACRO-11); «/» дополнительно распознаётся лексером
///    при включённом MACRO-11-режиме (этап E1.4, §18);
///  - инструкции выравнены на слово: MinInstAlignment = 2;
///  - указатели/слоты — 2 байта;
///  - отладочная информация поддерживается (DWARF), формат CFI/«исключений»
///    — DwarfCFI: E2.1, согласовано с Triple::pdp11 (Triple::getDefaultExceptionHandling
///    для pdp11 возвращает DwarfCFI; assert initAsmInfo в LLVM 23 требует
///    совпадения MCAsmInfo и Triple). Это ЗАЯВКА ФОРМАТА .cfi_-директив
///    (§7.3: .cfi_def_cfa SP,2 — этап E2.6), а НЕ поддержка C++-исключений:
///    личностей EH у цели нет, DwarfEHPrepare без invoke — no-op (как у MSP430).
PDP11MCAsmInfo::PDP11MCAsmInfo(const Triple &TT,
                               const MCTargetOptions &Options)
    : MCAsmInfoELF(Options) {
  CodePointerSize = 2;
  CalleeSaveStackSlotSize = 2;
  MinInstAlignment = 2;

  CommentString = ";";

  SupportsDebugInformation = true;
  ExceptionsType = ExceptionHandling::DwarfCFI;

  // Приватные символы — стандартный префикс «.L» (поведение MCContext
  // по умолчанию, как у MSP430).
}
