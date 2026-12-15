//===-- PDP11InstPrinter.h - Печать MCInst PDP-11 -----------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11INSTPRINTER_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11INSTPRINTER_H

#include "llvm/MC/MCInstPrinter.h"

namespace llvm {

class MCExpr;

/// Печать MCInst в синтаксис MACRO-11/GNU as (PDP11.md §6.3/§6.4):
///  - регистры: R0..R5, SP (R6), PC (R7);
///  - все режимы адресации через printGenOp*;
///  - PC-спецформы: «#imm», «@#abs», относительная метка;
///  - целые константы — в восьмеричной записи (по умолчанию, §1.3 ТЗ).
class PDP11InstPrinter : public MCInstPrinter {
public:
  PDP11InstPrinter(const MCAsmInfo &MAI, const MCInstrInfo &MII,
                   const MCRegisterInfo &MRI);

  void printInst(const MCInst *MI, uint64_t Address, StringRef Annot,
                 const MCSubtargetInfo &STI, raw_ostream &O) override;

  // Автогенерируемая часть (PDP11GenAsmWriter.inc): мнемоника и диспетчер
  // печати по AsmString; сигнатуры без MCSubtargetInfo (как у MSP430).
  std::pair<const char *, uint64_t> getMnemonic(const MCInst &MI) const override;
  void printInstruction(const MCInst *MI, uint64_t Address, raw_ostream &O);
  static const char *getRegisterName(MCRegister Reg);

  /// Имя регистра для текстового ассемблера вне инструкции (E2.6): так
  /// MCAsmStreamer печатает регистры в .cfi_*-директивах («.cfi_offset
  /// R1, -2»); наш парсер .cfi_* разбирает регистр по имени (канон
  /// MSP430InstPrinter::printRegName). Без переопределения базовый
  /// printRegName — llvm_unreachable («Target should implement this»).
  void printRegName(raw_ostream &OS, MCRegister Reg) override;

  // Методы печати операндов (вызываются из сгенерированного кода).
  void printGenOpSrc(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  void printGenOpDst(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  void printBrTarget(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  void printSOBTarget(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  /// Простой регистр (JSR/XOR/EIS/SOB/RTS/FIS).
  void printSimpleReg(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  /// Простая константа (MARK/EMT/TRAP) — восьмерично.
  void printPlainImm(const MCInst *MI, unsigned OpNo, raw_ostream &O);
  /// Универсальная печать «простого» операнда: регистр (RTS) — именем
  /// R0..R5/SP/PC; константа — восьмерично. Вызывается сгенерированным
  /// кодом для операндов без явного PrintMethod.
  void printOperand(const MCInst *MI, unsigned OpNo, raw_ostream &O);

private:
  /// Печать одного GenOp по (mode, reg, ext) — общий для источника/приёмника.
  void printGenOp(unsigned Mode, MCRegister Reg, const MCOperand &Ext,
                  raw_ostream &O) const;

  /// Имя регистра по индексу 0..7: R0..R5, SP, PC (§1.1).
  static const char *getRegNameByIdx(unsigned Idx);

  /// Печать целой константы: восьмерично, без префикса (MACRO-11),
  /// отрицательные — со знаком «-».
  void printImm(int64_t V, raw_ostream &O) const;

  /// Печать выражения: константа-выражение (такие создаёт дизассемблер
  /// для вычисленных адресов) — восьмерично; символ — через MAI.printExpr.
  void printConstOrExpr(const MCExpr *Expr, raw_ostream &O) const;

  /// Печать выражения (imm или MCExpr).
  void printExprOrImm(const MCOperand &Ext, raw_ostream &O) const;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11INSTPRINTER_H
