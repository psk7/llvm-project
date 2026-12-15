//===-- PDP11InstPrinter.cpp - Печать MCInst PDP-11 -------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Печать инструкций PDP-11 (PDP11.md §6.3/§6.4, §18).
//
// Каноническая печать:
//   mov  r0, foo        ; mov src, dst — режимы по (mode, reg)
//   movb #177400, @#20  ; PC-спецформы: «#», «@#», относительная метка
//   jsr  pc, func       ; reg печатается именем регистра
//   sob  r5, 1$         ; цель SOB — выражение
//   bic  (r0)+, -(r2)   ; автоинкремент/автодекремент
//
// Все константы печатаются в восьмеричной системе без префикса
// («177400», «-1»), как в MACRO-11 (ТЗ п.47).
//
//===----------------------------------------------------------------------===//

#include "PDP11InstPrinter.h"
#include "PDP11BaseInfo.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/Format.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

// Автогенерируемая часть ассемблерного вывода.
#include "PDP11GenAsmWriter.inc"

PDP11InstPrinter::PDP11InstPrinter(const MCAsmInfo &MAI,
                                   const MCInstrInfo &MII,
                                   const MCRegisterInfo &MRI)
    : MCInstPrinter(MAI, MII, MRI) {}

/// Имена регистров для печати (§1.1): R0..R5, SP, PC.
const char *PDP11InstPrinter::getRegNameByIdx(unsigned Idx) {
  static const char *const Names[8] = {"R0", "R1", "R2", "R3",
                                       "R4", "R5", "SP", "PC"};
  assert(Idx < 8 && "Некорректный номер регистра");
  return Names[Idx];
}

/// Имя регистра в текстовом ассемблере вне инструкции (.cfi_*): те же
/// имена, что в операндах команд (R0..R5, SP, PC), §1.1.
void PDP11InstPrinter::printRegName(raw_ostream &OS, MCRegister Reg) {
  OS << getRegNameByIdx(PDP11::getRegIndex(Reg));
}

/// Восьмеричная печать целого (MACRO-11): без префикса; знак — минусом.
/// Используется для всех констант (ТЗ п.47: по умолчанию восьмеричные).
void PDP11InstPrinter::printImm(int64_t V, raw_ostream &O) const {
  if (V < 0) {
    O << '-';
    V = -V;
  }
  O << format("%o", (uint64_t)V);
}

void PDP11InstPrinter::printConstOrExpr(const MCExpr *Expr,
                                        raw_ostream &O) const {
  // Дизассемблер кладёт в операнды вычисленные адреса как MCConstantExpr
  // (§6.4): такие значения печатаем восьмерично, как обычные константы
  // (ТЗ п.47), а не через printExpr (который печатает десятично).
  if (const auto *CE = dyn_cast<MCConstantExpr>(Expr)) {
    printImm(CE->getValue(), O);
    return;
  }
  MAI.printExpr(O, *Expr);
}

void PDP11InstPrinter::printExprOrImm(const MCOperand &Ext,
                                      raw_ostream &O) const {
  if (Ext.isImm()) {
    printImm(Ext.getImm(), O);
    return;
  }
  assert(Ext.isExpr() && "Ожидалось imm или выражение в доп. слове");
  printConstOrExpr(Ext.getExpr(), O);
}

void PDP11InstPrinter::printInst(const MCInst *MI, uint64_t Address,
                                 StringRef Annot, const MCSubtargetInfo &STI,
                                 raw_ostream &O) {
  // printInstruction — автогенерируемый диспетчер по AsmString.
  printInstruction(MI, Address, O);
  printAnnotation(O, Annot);
}

/// Печать GenOp по тройке (mode, reg, ext) — все 12 синтаксических форм
/// (§1.2). Для reg=PC — спецформы режимов 2/3/6/7.
void PDP11InstPrinter::printGenOp(unsigned Mode, MCRegister Reg,
                                  const MCOperand &Ext, raw_ostream &O) const {
  unsigned RegIdx = PDP11::getRegIndex(Reg);
  const char *RegName = getRegNameByIdx(RegIdx);

  switch (Mode) {
  case PDP11::AM_Rn: // Rn
    O << RegName;
    return;
  case PDP11::AM_IR: // @Rn
    O << '@' << RegName;
    return;
  case PDP11::AM_AI: // (Rn)+ ; для PC — «#imm»
    if (RegIdx == 7) {
      O << '#';
      printExprOrImm(Ext, O);
    } else {
      O << '(' << RegName << ")+";
    }
    return;
  case PDP11::AM_AID: // @(Rn)+ ; для PC — «@#abs»
    if (RegIdx == 7) {
      O << "@#";
      printExprOrImm(Ext, O);
    } else {
      O << "@(" << RegName << ")+";
    }
    return;
  case PDP11::AM_AD: // -(Rn)
    O << "-(" << RegName << ')';
    return;
  case PDP11::AM_ADD: // @-(Rn)
    O << "@-(" << RegName << ')';
    return;
  case PDP11::AM_IX: // X(Rn) ; для PC — относительная метка
    if (RegIdx == 7) {
      printExprOrImm(Ext, O);
    } else {
      printExprOrImm(Ext, O);
      O << '(' << RegName << ')';
    }
    return;
  case PDP11::AM_IXD: // @X(Rn) ; для PC — «@метка»
    if (RegIdx == 7) {
      O << '@';
      printExprOrImm(Ext, O);
    } else {
      O << '@';
      printExprOrImm(Ext, O);
      O << '(' << RegName << ')';
    }
    return;
  }
  llvm_unreachable("Неизвестный режим адресации");
}

void PDP11InstPrinter::printGenOpSrc(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  // Тройка: mode, reg, ext (§6.1).
  printGenOp(MI->getOperand(OpNo).getImm(), MI->getOperand(OpNo + 1).getReg(),
             MI->getOperand(OpNo + 2), O);
}

void PDP11InstPrinter::printGenOpDst(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  printGenOp(MI->getOperand(OpNo).getImm(), MI->getOperand(OpNo + 1).getReg(),
             MI->getOperand(OpNo + 2), O);
}

/// Цель Bcc/BR — операнд хранит выражение адреса цели (при дизассемблировании
/// DecodeBrTarget создаёт MCConstantExpr(адрес цели)).
void PDP11InstPrinter::printBrTarget(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  const MCOperand &Op = MI->getOperand(OpNo);
  assert(Op.isExpr() && "Цель перехода обязана быть выражением");
  printConstOrExpr(Op.getExpr(), O);
}

/// Цель SOB — операнд-выражение (адрес метки назад).
void PDP11InstPrinter::printSOBTarget(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  const MCOperand &Op = MI->getOperand(OpNo);
  assert(Op.isExpr() && "Цель SOB обязана быть выражением");
  printConstOrExpr(Op.getExpr(), O);
}

/// Простой регистр (JSR/XOR/MUL/ASH/ASHC/SOB/RTS/FIS): имя R0..R5/SP/PC.
void PDP11InstPrinter::printSimpleReg(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  O << getRegNameByIdx(PDP11::getRegIndex(MI->getOperand(OpNo).getReg()));
}

/// Простая константа (MARK/EMT/TRAP) — восьмерично.
void PDP11InstPrinter::printPlainImm(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  printImm(MI->getOperand(OpNo).getImm(), O);
}

/// Универсальная печать простого операнда: регистр (RTS) — именем
/// R0..R5/SP/PC; константа — восьмерично. Вызывается сгенерированным
/// кодом для операндов без явного PrintMethod.
void PDP11InstPrinter::printOperand(const MCInst *MI, unsigned OpNo, raw_ostream &O) {
  const MCOperand &Op = MI->getOperand(OpNo);
  if (Op.isReg()) {
    O << getRegNameByIdx(PDP11::getRegIndex(Op.getReg()));
  } else if (Op.isImm()) {
    printImm(Op.getImm(), O);
  } else {
    assert(Op.isExpr() && "Неизвестный вид простого операнда");
    MAI.printExpr(O, *Op.getExpr());
  }
}
