//===-- PDP11MCInstLower.h - MachineInstr -> MCInst --------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Перевод MachineInstr в MCInst для цели PDP-11 (этап E2.1 — минимальный
// вариант по образцу MSP430MCInstLower): регистры/константы/метки
// копируются как есть, символьные операнды (глобалы, внешние символы,
// таблицы переходов/констант, BlockAddress) превращаются в MCExpr со
// смещением. Селекции пока не происходит (паттернов нет), так что на
// E2.1 класс фактически не вызывается; на E2.3 он обрастёт переводом
// CodeGen-инструкций в канонические MC (InstrMapping «CodeGenToMC»,
// PDP11.md §6.1 п.3).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11MCINSTLOWER_H
#define LLVM_LIB_TARGET_PDP11_PDP11MCINSTLOWER_H

#include "llvm/Support/Compiler.h"

namespace llvm {

class AsmPrinter;
class MCContext;
class MCExpr;
class MCInst;
class MCOperand;
class MCSymbol;
class MachineInstr;
class MachineOperand;

/// PDP11MCInstLower — снижает MachineInstr в MCInst.
class LLVM_LIBRARY_VISIBILITY PDP11MCInstLower {
  /// Контекст MC (создание символов/выражений).
  MCContext &Ctx;

  /// Принтер (владелец нумерации функций, MANGLER и т.п.).
  AsmPrinter &Printer;

public:
  PDP11MCInstLower(MCContext &Ctx, AsmPrinter &Printer)
      : Ctx(Ctx), Printer(Printer) {}

  /// Снизить MachineInstr в MCInst (копия операндов по типу).
  void Lower(const MachineInstr *MI, MCInst &OutMI) const;

  /// Символьный операнд -> MCExpr (ссылка на символ + константное
  /// смещение MachineOperand::getOffset()).
  MCOperand LowerSymbolOperand(const MachineOperand &MO, MCSymbol *Sym) const;

  /// Символ для GlobalAddress-операнда (манглированное имя глобала).
  MCSymbol *GetGlobalAddressSymbol(const MachineOperand &MO) const;

  /// Символ для ExternalSymbol-операнда (имя из IR).
  MCSymbol *GetExternalSymbolSymbol(const MachineOperand &MO) const;

  /// Символ записи таблицы переходов (.LJTI<функция>_<индекс>).
  MCSymbol *GetJumpTableSymbol(const MachineOperand &MO) const;

  /// Символ записи пула констант (.LCPI<функция>_<индекс>).
  MCSymbol *GetConstantPoolIndexSymbol(const MachineOperand &MO) const;

  /// Символ BlockAddress (метка базового блока IR).
  MCSymbol *GetBlockAddressSymbol(const MachineOperand &MO) const;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11MCINSTLOWER_H
