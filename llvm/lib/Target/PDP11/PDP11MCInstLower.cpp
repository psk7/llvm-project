//===-- PDP11MCInstLower.cpp - MachineInstr -> MCInst ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Минимальный перевод MachineInstr в MCInst (этап E2.1, образец
// MSP430MCInstLower.cpp): без изменения формы операндов. На E2.3 здесь
// появится перевод CodeGen-инструкций в канонические MC-мнемоники по
// декларативной таблице InstrMapping «CodeGenToMC» (PDP11.md §6.1 п.3).
//
//===----------------------------------------------------------------------===//

#include "PDP11MCInstLower.h"
#include "llvm/ADT/SmallString.h"
#include "llvm/CodeGen/AsmPrinter.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/IR/Mangler.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"
#include "llvm/Target/TargetMachine.h"

using namespace llvm;

/// Символ GlobalAddress-операнда (с проверкой целевых флагов).
/// Целевые флаги операндов (PDP11MO_*) появятся на E2.4 (обёртки
/// адресов); сейчас допустим только 0.
MCSymbol *PDP11MCInstLower::GetGlobalAddressSymbol(const MachineOperand &MO) const {
  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  return Printer.getSymbol(MO.getGlobal());
}

/// Символ ExternalSymbol-операнда.
MCSymbol *
PDP11MCInstLower::GetExternalSymbolSymbol(const MachineOperand &MO) const {
  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  return Printer.GetExternalSymbolSymbol(MO.getSymbolName());
}

/// Символ записи таблицы переходов: .LJTI<номер функции>_<индекс>.
MCSymbol *PDP11MCInstLower::GetJumpTableSymbol(const MachineOperand &MO) const {
  const DataLayout &DL = Printer.getDataLayout();
  SmallString<256> Name;
  raw_svector_ostream(Name)
      << DL.getInternalSymbolPrefix() << "JTI" << Printer.getFunctionNumber()
      << '_' << MO.getIndex();

  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  return Ctx.getOrCreateSymbol(Name);
}

/// Символ записи пула констант: .LCPI<номер функции>_<индекс>.
MCSymbol *
PDP11MCInstLower::GetConstantPoolIndexSymbol(const MachineOperand &MO) const {
  const DataLayout &DL = Printer.getDataLayout();
  SmallString<256> Name;
  raw_svector_ostream(Name)
      << DL.getInternalSymbolPrefix() << "CPI" << Printer.getFunctionNumber()
      << '_' << MO.getIndex();

  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  return Ctx.getOrCreateSymbol(Name);
}

/// Символ BlockAddress-операнда (метка соответствующего блока IR).
MCSymbol *
PDP11MCInstLower::GetBlockAddressSymbol(const MachineOperand &MO) const {
  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  return Printer.GetBlockAddressSymbol(MO.getBlockAddress());
}

/// Символьный операнд -> MCOperand-выражение (Sym+Offset).
MCOperand
PDP11MCInstLower::LowerSymbolOperand(const MachineOperand &MO,
                                     MCSymbol *Sym) const {
  const MCExpr *Expr = MCSymbolRefExpr::create(Sym, Ctx);

  switch (MO.getTargetFlags()) {
  default:
    llvm_unreachable("Неизвестный целевой флаг у операнда-глобала");
  case 0:
    break;
  }

  // Константное смещение добавляем к ссылке на символ; для записей
  // таблицы переходов смещение не имеет смысла (как у MSP430).
  if (!MO.isJTI() && MO.getOffset())
    Expr = MCBinaryExpr::createAdd(
        Expr, MCConstantExpr::create(MO.getOffset(), Ctx), Ctx);
  return MCOperand::createExpr(Expr);
}

// Коды регистров PDP11 (PDP11::R0 и т.п.) — ниже Lower() по типам
// операндов номера регистров копируются без изменений.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

/// Основной перевод: копия операндов MachineInstr в MCInst по типу.
void PDP11MCInstLower::Lower(const MachineInstr *MI, MCInst &OutMI) const {
  OutMI.setOpcode(MI->getOpcode());

  for (const MachineOperand &MO : MI->operands()) {
    MCOperand MCOp;
    switch (MO.getType()) {
    default:
      MI->print(errs());
      llvm_unreachable("Неизвестный тип операнда");

    case MachineOperand::MO_Register:
      // Неявные (implicit) операнды не попадают в MCInst.
      if (MO.isImplicit())
        continue;
      MCOp = MCOperand::createReg(MO.getReg());
      break;

    case MachineOperand::MO_Immediate:
      MCOp = MCOperand::createImm(MO.getImm());
      break;

    case MachineOperand::MO_MachineBasicBlock:
      // Метка блока -> ссылка на его символ.
      MCOp = MCOperand::createExpr(
          MCSymbolRefExpr::create(MO.getMBB()->getSymbol(), Ctx));
      break;

    case MachineOperand::MO_GlobalAddress:
      MCOp = LowerSymbolOperand(MO, GetGlobalAddressSymbol(MO));
      break;

    case MachineOperand::MO_ExternalSymbol:
      MCOp = LowerSymbolOperand(MO, GetExternalSymbolSymbol(MO));
      break;

    case MachineOperand::MO_JumpTableIndex:
      MCOp = LowerSymbolOperand(MO, GetJumpTableSymbol(MO));
      break;

    case MachineOperand::MO_ConstantPoolIndex:
      MCOp = LowerSymbolOperand(MO, GetConstantPoolIndexSymbol(MO));
      break;

    case MachineOperand::MO_BlockAddress:
      MCOp = LowerSymbolOperand(MO, GetBlockAddressSymbol(MO));
      break;

    case MachineOperand::MO_RegisterMask:
      // Маски регистров — служебная информация, в MCInst не попадают.
      continue;
    }

    OutMI.addOperand(MCOp);
  }
}
