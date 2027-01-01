//===-- PDP11MCInstLower.cpp - MachineInstr -> MCInst ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Перевод CodeGen-инструкций PDP-11 в канонические MC-мнемоники
// (PDP11.md §6.1 п.3; этапы E2.3–E2.6):
//
//   * опкод — по декларативной таблице InstrMapping «CodeGenToMC»
//     (генерируется в PDP11GenInstrInfo.inc, секция GET_INSTRMAP_INFO;
//     строки отношения — класс PDP11MCRel<mc> в TD);
//   * операнды — тройки «общего операнда» GenOp (mode, reg, ext):
//     регистр — режим 0 (Rn); непосредственное #imm/#sym — режим 27
//     (PC, §7.4: non-PIC — «#sym»); метка ветви — выражение-ссылка на
//     символ блока (PDP11BrTarget, br8-фиксап);
//   * порядок операндов — аппаратный: источник, затем приёмник;
//   * кадровые формы (E2.6): CALL → «JSR PC,<приёмник>» (регистр 1 /
//     относительный 67 / абсолютный 37), SP — приёмник/источник MOV и
//     авто±-операнды TST только через неявные def/use SP.
//   * байтовые формы (E3.6): MOVB_rr/rm/mr/im — те же операнды, что у MOV
//     (источник, затем приёмник); меняется только каноническая мнемоника
//     (InstrMapping CodeGenToMC: MOVB).
//   * форма «регистр + общий операнд» (формат F3; E3.7): MUL_rr/MUL_ir →
//     «mul <источник>,Rodd» — ведущий регистр (один MCOperand, биты 8-6)
//     + GenOp источника (биты 5-0); общий хелпер AppendF3 (XOR_rr; сдвиги
//     ASH_ri/ASHC_ri — E3.10; ASH_rr/ASHC_rr/ASHC_PAIR_rr — E3.11;
//     ASHC_PAIR_ri — E3.12);
//   * деление (E3.9): DIV_rr/DIV_ir → «div <источник>,Reven» — как полное
//     произведение (чётный регистр пары-приёмника + GenOp источника);
//     SXT_r → «sxt R» (однооперандная, приёмник — операнд 0). Формы строит
//     только раскрытие псевдо DIVMOD (PDP11InstrInfo::expandPostRAPseudo).
//   * полное произведение (E3.8): MUL_PAIR_rr/MUL_PAIR_ir → «mul <источник>,
//     Reven» — ведущий регистр ЧЁТНЫЙ регистр пары-приёмника (sub_hi пары
//     GR32Pair), остальное — как у MUL_rr/MUL_ir.
//   * ветвь цикла сдвига (E3.11): SOB_cg → канонический SOB «sob Rc,метка» —
//     счётчик (операнд 0, связанный def; после регаллокации это тот же
//     физический регистр, что $src) и символ блока-цели (операнд 2).
//   * косвенные переходы (E3.13): JMP_r → «jmp @Rn» (режим 1 — регистр-
//     указатель; НЕ режим 0, §1.4 п.3); JMP_JT → «jmp @tbl(Ridx)» (режим 7,
//     доп. слово — символ таблицы .LJTI<fn>_<i>, релокация 16 бит — как
//     #sym); форму строит emitJumpTable, таблицу печатает AsmPrinter.
//
// Символьный операнд #sym уходит НЕ-PCRel релокацией (канон E1: fixup
// 16 бит на секцию) — см. журнал §20 о выборе режима 27 против 67.
//
//===----------------------------------------------------------------------===//

#include "PDP11MCInstLower.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "llvm/ADT/SmallString.h"
#include "llvm/CodeGen/AsmPrinter.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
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

// Опкоды PDP11 (PDP11::MOV_rr и т.п.) и регистры (PDP11::R0..R7).
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Декларативная таблица соответствия «CodeGen → каноническая MC»
// (PDP11::CodeGenToMC, int32_t; −1 — вне отношения).
#define GET_INSTRMAP_INFO
#include "PDP11GenInstrInfo.inc"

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

namespace {

/// Все условные переходы CodeGen (Bcc_cg): условие — в опкоде (§12).
bool isPDP11BccCgOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE_cg:
  case PDP11::BEQ_cg:
  case PDP11::BGE_cg:
  case PDP11::BLT_cg:
  case PDP11::BGT_cg:
  case PDP11::BLE_cg:
  case PDP11::BPL_cg:
  case PDP11::BMI_cg:
  case PDP11::BHI_cg:
  case PDP11::BLOS_cg:
  case PDP11::BVC_cg:
  case PDP11::BVS_cg:
  case PDP11::BCC_cg:
  case PDP11::BCS_cg:
    return true;
  default:
    return false;
  }
}

} // end anonymous namespace

void PDP11MCInstLower::Lower(const MachineInstr *MI, MCInst &OutMI) const {
  unsigned MIOpc = MI->getOpcode();

  // Канонический опкод — по таблице (декларативно, §6.1 п.3).
  int32_t MCOpc = PDP11::CodeGenToMC(MIOpc);
  if (MCOpc < 0) {
    // Все MachineInstr после селекции/PEI — CodeGen-формы: канонические
    // не селектируются, ADJCALLSTACK* удаляет PEI. Сюда можно попасть
    // только при ошибке в пайплайне — честный отказ.
    MI->print(errs());
    report_fatal_error("PDP11: MachineInstr без записи CodeGenToMC (ожидалась "
                       "CodeGen-форма, PDP11.md §6.1)");
  }
  OutMI.setOpcode(static_cast<unsigned>(MCOpc));

  // Хелперы сборки «общего операнда» GenOp — тройки MCOperand
  // (mode, reg, ext; ext — 0 без доп. слова, §6.1).
  auto AppendGenOp = [&OutMI](PDP11::AM Mode, MCRegister Reg,
                             MCOperand Ext) {
    OutMI.addOperand(MCOperand::createImm(PDP11::encodeMode(Mode)));
    OutMI.addOperand(MCOperand::createReg(Reg));
    OutMI.addOperand(std::move(Ext));
  };

  // Источник-регистр (режим 0: Rn).
  auto AppendGenOpReg = [&AppendGenOp](const MachineOperand &MO) {
    assert(MO.isReg() && "ожидался регистр");
    AppendGenOp(PDP11::AM_Rn, MO.getReg().asMCReg(), MCOperand::createImm(0));
  };

  // Приёмник/источник через SP с фиксированным режимом (PUSH/POP).
  auto AppendGenOpSP = [&AppendGenOp](PDP11::AM Mode) {
    AppendGenOp(Mode, MCRegister(PDP11::R6), MCOperand::createImm(0));
  };

  // Доп. слово «общего операнда» (§6.1): imm либо символ (Sym+offs;
  // для записей JT/CPI offs не имеет смысла — LowerSymbolOperand).
  auto LowerExt = [this, MI](const MachineOperand &MO) -> MCOperand {
    if (MO.isImm()) {
      // i16 уже гарантирует диапазон; эмиттер возьмёт младшие 16 бит.
      return MCOperand::createImm(MO.getImm());
    }
    switch (MO.getType()) {
    case MachineOperand::MO_GlobalAddress:
      return LowerSymbolOperand(MO, GetGlobalAddressSymbol(MO));
    case MachineOperand::MO_ExternalSymbol:
      return LowerSymbolOperand(MO, GetExternalSymbolSymbol(MO));
    case MachineOperand::MO_JumpTableIndex:
      return LowerSymbolOperand(MO, GetJumpTableSymbol(MO));
    case MachineOperand::MO_ConstantPoolIndex:
      return LowerSymbolOperand(MO, GetConstantPoolIndexSymbol(MO));
    case MachineOperand::MO_BlockAddress:
      return LowerSymbolOperand(MO, GetBlockAddressSymbol(MO));
    default:
      MI->print(errs());
      report_fatal_error("PDP11: неподдерживаемый тип операнда "
                         "(адресация m/pi/pd — этапы E2.4+/E4, §6.1)");
    }
  };

  // Источник-значение: #imm (режим 27, PC) либо #sym (§7.4, non-PIC).
  auto AppendGenOpImmOrSym = [&AppendGenOp, &LowerExt](const MachineOperand &MO) {
    AppendGenOp(PDP11::AM_Imm, MCRegister(PDP11::R7), LowerExt(MO));
  };

  // «Регистр + общий операнд» (формат F3: XOR/JSR/MUL…): ведущий регистр —
  // ОДИН MCOperand (RegOp: биты 8-6 команды, не GenOp), затем GenOp второго
  // операнда (биты 5-0: регистр, #imm или символ). В MCInst регистр — всегда
  // операнд 0, какой смысл он ни имеет: у XOR это ИСТОЧНИК («xor Rsrc,Rdst»),
  // у MUL — ПРИЁМНИК («mul src,Rdst»). E3.7: хелпер введён для форм
  // умножения MUL_rr/MUL_ir (XOR_rr переведён на него); DIV_rr/DIV_ir (E3.9)
// и ASH_ri/ASHC_ri (E3.10), ASH_rr/ASHC_rr/ASHC_PAIR_rr (E3.11),
// ASHC_PAIR_ri (E3.12) идут теми же строками, что MUL_PAIR.
  auto AppendF3 = [&OutMI, &AppendGenOpReg, &AppendGenOpImmOrSym](
                      const MachineOperand &RegMO, bool SrcIsImm,
                      const MachineOperand &SrcMO) {
    assert(RegMO.isReg() && "ожидался регистр");
    OutMI.addOperand(MCOperand::createReg(RegMO.getReg().asMCReg()));
    if (SrcIsImm)
      AppendGenOpImmOrSym(SrcMO);
    else
      AppendGenOpReg(SrcMO);
  };

  // Память CodeGen (E2.4): тройка (mode, base, disp) → GenOp.
  // base — физический регистр ПОСЛЕ eliminateFrameIndex (SP/Rn либо
  // PC — носитель синтетических форм @#A/rel); disp — imm или символ.
  auto AppendGenOpMem = [&AppendGenOp, &LowerExt](const MachineOperand &ModeMO,
                                                  const MachineOperand &BaseMO,
                                                  const MachineOperand &DispMO) {
    assert(ModeMO.isImm() && BaseMO.isReg() &&
           "ожидалась тройка cgmem (imm, reg, imm|sym)");
    AppendGenOp(static_cast<PDP11::AM>(ModeMO.getImm()),
                BaseMO.getReg().asMCReg(), LowerExt(DispMO));
  };

  switch (MIOpc) {
  // Ветви (BR_cg/Bcc_cg): цель — выражение-ссылка на символ блока
  // (канонический операнд PDP11BrTarget, br8-фиксап).
  case PDP11::BR_cg:
    OutMI.addOperand(MCOperand::createExpr(
        MCSymbolRefExpr::create(MI->getOperand(0).getMBB()->getSymbol(),
                               Ctx)));
    return;
  // Дальний безусловный (BranchRelaxation, E2.5): JMP_cg ->
  // канонический JMP с rel-операндом (режим 67, PC; §12 — в PIC тоже
  // PC-relative): тройка GenOp (mode, reg=PC, ext=символ блока).
  case PDP11::JMP_cg:
    AppendGenOp(PDP11::AM_Rel, MCRegister(PDP11::R7),
                MCOperand::createExpr(MCSymbolRefExpr::create(
                    MI->getOperand(0).getMBB()->getSymbol(), Ctx)));
    return;
  // Косвенные переходы (E3.13, §7.4/§12): JMP_r → «jmp @Rn» — регистр-
  // указатель, режим 1 (НЕ режим 0: «jmp Rn» — модель-зависимый пункт (е),
  // §1.4 п.3); JMP_JT → «jmp @tbl(Ridx)» — режим 7, доп. слово — символ
  // таблицы переходов (как #sym: релокация 16 бит, non-PIC).
  case PDP11::JMP_r:
    AppendGenOp(PDP11::AM_IR, MI->getOperand(0).getReg().asMCReg(),
                MCOperand::createImm(0));
    return;
  case PDP11::JMP_JT:
    AppendGenOp(PDP11::AM_IXD, MI->getOperand(0).getReg().asMCReg(),
                LowerExt(MI->getOperand(1)));
    return;
  // Вызов (E2.6): «JSR PC,<приёмник>» — ведущий регистр PC, затем GenOp
  // приёмника: символ — относительный (режим 67, релокация R_PDP11_PC16),
  // константа — абсолютный «@#A» (37), регистр — «(Rn)» (режим 1; НЕ 0 —
  // «JSR R,Rn» относится к модель-зависимому пункту (е), §1.4 п.3).
  case PDP11::CALL: {
    const MachineOperand &Callee = MI->getOperand(0);
    OutMI.addOperand(MCOperand::createReg(PDP11::R7));
    if (Callee.isReg()) {
      AppendGenOp(PDP11::AM_IR, Callee.getReg().asMCReg(),
                  MCOperand::createImm(0));
    } else if (Callee.isImm()) {
      AppendGenOp(PDP11::AM_Abs, MCRegister(PDP11::R7),
                  MCOperand::createImm(Callee.getImm()));
    } else {
      AppendGenOp(PDP11::AM_Rel, MCRegister(PDP11::R7), LowerExt(Callee));
    }
    return;
  }
  // Ветвь цикла SOB_cg (E3.11) -> канонический SOB: счётчик (операнд 0 —
  // связанный def, после регаллокации тот же физический регистр, что $src),
  // затем символ блока-цели (операнд 2).
  case PDP11::SOB_cg:
    OutMI.addOperand(
        MCOperand::createReg(MI->getOperand(0).getReg().asMCReg()));
    OutMI.addOperand(MCOperand::createExpr(MCSymbolRefExpr::create(
        MI->getOperand(2).getMBB()->getSymbol(), Ctx)));
    return;
  default:
    if (isPDP11BccCgOpcode(MIOpc)) {
      OutMI.addOperand(MCOperand::createExpr(
          MCSymbolRefExpr::create(MI->getOperand(0).getMBB()->getSymbol(),
                                  Ctx)));
      return;
    }
    break;
  }

  // CLC_cg (E3.10) — «clc»: безоперандная (опкод уже поставлен таблицей
  // CodeGenToMC; операндов нет).
  if (MIOpc == PDP11::CLC_cg)
    return;

  // Возврат: «RTS PC» — единственный операнд-регистр PC.
  if (MIOpc == PDP11::RET) {
    OutMI.addOperand(MCOperand::createReg(PDP11::R7));
    return;
  }

  // PUSH «MOV R,-(SP)» / POP «MOV (SP)+,R» (прологи/эпилоги, E2.6):
  // источник/приёмник через SP с фиксированными режимами.
  if (MIOpc == PDP11::PUSH_r) {
    AppendGenOpReg(MI->getOperand(0)); // src: Rn
    AppendGenOpSP(PDP11::AM_AD);       // dst: -(SP)
    return;
  }
  if (MIOpc == PDP11::POP_r) {
    AppendGenOpSP(PDP11::AM_AI);       // src: (SP)+
    AppendGenOpReg(MI->getOperand(0)); // dst: Rn
    return;
  }

  // Подстройка SP пролога/эпилога (E2.4, §7.3): «SUB/ADD #amt,SP» —
  // источник #amt (режим 27), приёмник SP (режим 0).
  if (MIOpc == PDP11::SUBSP_i || MIOpc == PDP11::ADDSP_i) {
    AppendGenOpImmOrSym(MI->getOperand(0));
    AppendGenOp(PDP11::AM_Rn, MCRegister(PDP11::R6), MCOperand::createImm(0));
    return;
  }

  // Кадровые формы E2.6: «mov Rn,SP» (SP — приёмник, режим 0);
  // «tst -(SP)» / «tst (SP)+» (выделение/освобождение 2 байт — одиночный
  // операнд TST через SP, режимы 4/2; безопасны: классы (а)/(в) §1.4 п.3
  // требуют второго операнда).
  if (MIOpc == PDP11::MOV_rsp) {
    AppendGenOpReg(MI->getOperand(0));
    AppendGenOp(PDP11::AM_Rn, MCRegister(PDP11::R6), MCOperand::createImm(0));
    return;
  }
  if (MIOpc == PDP11::SUBSP_2) {
    AppendGenOp(PDP11::AM_AD, MCRegister(PDP11::R6), MCOperand::createImm(0));
    return;
  }
  if (MIOpc == PDP11::ADDSP_2) {
    AppendGenOp(PDP11::AM_AI, MCRegister(PDP11::R6), MCOperand::createImm(0));
    return;
  }

  // Однооперандные (CLR/COM/INC/DEC/NEG/SWAB/ADC/SBC/TST): приёмник —
  // операнд 0 (у TST — читаемый источник в той же dst-позиции, §6.1).
  // (у TST — читаемый источник в той же dst-позиции, §6.1).
  switch (MIOpc) {
  case PDP11::CLR_r:
  case PDP11::COM_r:
  case PDP11::INC_r:
  case PDP11::DEC_r:
  case PDP11::NEG_r:
  case PDP11::SWAB_r:
  // ADC/SBC (E3.3, цепочки многословных ADD/SUB): приёмник — операнд 0.
  case PDP11::ADC_r:
  case PDP11::SBC_r:
  case PDP11::TST_r:
  // Сдвиги/вращения (E3.10, §8.1): однооперандные RMW ASL_r/ASR_r/ROL_r/
  // ROR_r/CLRB_r — приёмник — операнд 0 (CLRB чистит младший байт).
  case PDP11::ASL_r:
  case PDP11::ASR_r:
  case PDP11::ROL_r:
  case PDP11::ROR_r:
  case PDP11::CLRB_r:
  // SXT_r — «sxt R» (E3.9): приёмник — операнд 0.
  case PDP11::SXT_r:
    AppendGenOpReg(MI->getOperand(0));
    return;
  default:
    break;
  }

  // Тестовые двухоперандные (CMP/BIT, без def): операнды MI уже в
  // аппаратном порядке «источник, приёмник».
  switch (MIOpc) {
  case PDP11::CMP_rr:
  case PDP11::BIT_rr:
    AppendGenOpReg(MI->getOperand(0));
    AppendGenOpReg(MI->getOperand(1));
    return;
  case PDP11::CMP_ir:
  case PDP11::BIT_ir:
    AppendGenOpImmOrSym(MI->getOperand(0));
    AppendGenOpReg(MI->getOperand(1));
    return;
  default:
    break;
  }

  // RMW/пересылка (ADD/SUB/BIS/BIC/MOV/MOVB/XOR): приёмник — def-операнд 0,
  // источник — ПОСЛЕДНИЙ операнд (связанный $src1 RMW-форм — тот же
  // регистр, что $dst, и в MC не переносится). Тип источника (reg/imm/
  // sym) определяет режим GenOp. MOVB_rr (E3.6) — не RMW: приёмник только
  // пишется (весь регистр — знак байта источника), порядок операндов тот же.
  switch (MIOpc) {
  case PDP11::MOVB_rr:
  case PDP11::MOV_rr:
  case PDP11::ADD_rr:
  case PDP11::SUB_rr:
  case PDP11::BIS_rr:
  case PDP11::BIC_rr:
    AppendGenOpReg(MI->getOperand(MI->getNumExplicitOperands() - 1));
    AppendGenOpReg(MI->getOperand(0));
    return;
  // XOR_rr — «xor Rsrc, Rdst» (074RDD, E3.2): ведущий регистр-ИСТОЧНИК
  // (последний операнд MI), затем приёмник (операнд 0) — AppendF3.
  case PDP11::XOR_rr:
    AppendF3(MI->getOperand(MI->getNumExplicitOperands() - 1),
             /*SrcIsImm=*/false, MI->getOperand(0));
    return;
  // Умножение (E3.7): «mul <источник>,Rodd» — ведущий регистр-ПРИЁМНИК
  // (def-операнд 0; связанный с ним $src1 — тот же регистр, в MC не
  // переносится), источник — ПОСЛЕДНИЙ операнд MI: регистр (MUL_rr) или
  // #imm (MUL_ir).
  case PDP11::MUL_rr:
  case PDP11::MUL_ir:
    AppendF3(MI->getOperand(0),
             /*SrcIsImm=*/MI->getOpcode() == PDP11::MUL_ir,
             MI->getOperand(MI->getNumExplicitOperands() - 1));
    return;
  // Полное произведение (E3.8): «mul <источник>,Reven» — ведущий регистр
  // ЧЁТНЫЙ регистр пары-приёмника (def-операнд 0 — пара GR32Pair; связанный
  // с ним $src1 — та же пара, в MC не переносится), источник — ПОСЛЕДНИЙ
  // операнд MI: регистр (MUL_PAIR_rr) или #imm (MUL_PAIR_ir).
  case PDP11::MUL_PAIR_rr:
  case PDP11::MUL_PAIR_ir:
  // Деление (E3.9): «div <источник>,Reven» — то же, что полное
  // произведение: чётный регистр пары-приёмника + GenOp источника
  // (регистр у DIV_rr, #imm у DIV_ir); формы строит раскрытие DIVMOD.
  // Логический сдвиг вправо на переменную величину (E3.11): «ashc Rc,Reven»
  // — пара (0:x), чётный регистр пары-приёмника + счётчик-регистр; форму
  // строит emitShiftLoop. Сдвиги i32 при +eis (E3.12): «ashc #amt,Reven»
  // над парой (hi:lo) — та же строка со счётчиком #imm (ASHC_PAIR_ri);
  // формы строит emitWideShift.
  case PDP11::ASHC_PAIR_ri:
  case PDP11::DIV_rr:
  case PDP11::DIV_ir:
  case PDP11::ASHC_PAIR_rr: {
    Register PairReg = MI->getOperand(0).getReg();
    const TargetRegisterInfo &TRI =
        *MI->getParent()->getParent()->getSubtarget().getRegisterInfo();
    assert(PairReg.isPhysical() &&
           TRI.getSubReg(PairReg.asMCReg(), PDP11::sub_hi) &&
           "PDP11: MUL_PAIR/DIV/ASHC_PAIR — приёмник уже физическая пара");
    MachineOperand EvenMO = MachineOperand::CreateReg(
        TRI.getSubReg(PairReg.asMCReg(), PDP11::sub_hi), false);
    AppendF3(EvenMO,
             /*SrcIsImm=*/MIOpc == PDP11::MUL_PAIR_ir ||
                 MIOpc == PDP11::DIV_ir || MIOpc == PDP11::ASHC_PAIR_ri,
             MI->getOperand(MI->getNumExplicitOperands() - 1));
    return;
  }
  // Сдвиги EIS (E3.10, §8.1; E3.11 — счётчик-регистр): «ash #amt,R» /
  // «ashc #amt,Rodd» / «ash Rc,R» / «ashc Rc,Rodd» — ведущий
  // регистр-ПРИЁМНИК (def-операнд 0; связанный $src1 — тот же регистр, в
  // MC не переносится), источник #amt / Rc — ПОСЛЕДНИЙ операнд MI.
  case PDP11::ASH_ri:
  case PDP11::ASHC_ri:
  case PDP11::ASH_rr:
  case PDP11::ASHC_rr:
    AppendF3(MI->getOperand(0),
             /*SrcIsImm=*/MIOpc == PDP11::ASH_ri || MIOpc == PDP11::ASHC_ri,
             MI->getOperand(MI->getNumExplicitOperands() - 1));
    return;
  case PDP11::MOV_ir:
  case PDP11::ADD_ir:
  case PDP11::SUB_ir:
  case PDP11::BIS_ir:
  case PDP11::BIC_ir:
    AppendGenOpImmOrSym(MI->getOperand(MI->getNumExplicitOperands() - 1));
    AppendGenOpReg(MI->getOperand(0));
    return;
  default:
    break;
  }

  // Память (E2.4): тройки cgmem — src у MOV_rm/MOVB_rm ([dst, mode,
  // base, disp]), dst у MOV_mr/MOV_im/MOVB_mr/MOVB_im ([mode, base,
  // disp, src]); порядок аппаратный: источник, затем приёмник. Байтовые
  // формы (E3.6) несут те же тройки режимов — разница только в мнемонике.
  switch (MIOpc) {
  case PDP11::MOV_rm:
  case PDP11::MOVB_rm:
    AppendGenOpMem(MI->getOperand(1), MI->getOperand(2), MI->getOperand(3));
    AppendGenOpReg(MI->getOperand(0));
    return;
  case PDP11::MOV_mr:
  case PDP11::MOVB_mr:
    AppendGenOpReg(MI->getOperand(3));
    AppendGenOpMem(MI->getOperand(0), MI->getOperand(1), MI->getOperand(2));
    return;
  case PDP11::MOV_im:
  case PDP11::MOVB_im:
    AppendGenOpImmOrSym(MI->getOperand(3));
    AppendGenOpMem(MI->getOperand(0), MI->getOperand(1), MI->getOperand(2));
    return;
  default:
    break;
  }

  MI->print(errs());
  report_fatal_error("PDP11: неизвестная CodeGen-форма в MCInstLower "
                     "(расширяется по этапам E2.4+, PDP11.md §6.1)");
}
