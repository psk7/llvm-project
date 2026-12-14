//===-- PDP11MCAsmInfo.h - Информация об ассемблере PDP-11 ---------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCASMINFO_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCASMINFO_H

#include "llvm/MC/MCAsmInfoELF.h"

namespace llvm {

class Triple;

/// Настройки ассемблерного синтаксиса PDP-11 (MACRO-11/GNU as, PDP11.md §6.3,
/// §14.2, §18): комментарии «;», выравнивание 2, поддержка отладочной
/// информации; формат CFI — DwarfCFI (согласован с Triple::pdp11, см.
/// PDP11MCAsmInfo.cpp; заявка ФОРМАТА .cfi_-директив, не C++-исключения).
/// Восьмеричная запись чисел и метки n$ реализуются в
/// PDP11AsmParser/AsmLexer (этапы E1.4/E1.5).
class PDP11MCAsmInfo : public MCAsmInfoELF {
public:
  explicit PDP11MCAsmInfo(const Triple &TT, const MCTargetOptions &Options);
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCASMINFO_H
