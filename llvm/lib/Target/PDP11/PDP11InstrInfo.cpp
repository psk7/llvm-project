//===-- PDP11InstrInfo.cpp - инструкции PDP-11 (CodeGen) -------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этапы E2.2–E2.6, PDP11.md
// §6.2/§12).
//
// ОСОБЕННОСТЬ МОДЕЛИ MC (§6.1): канонические команды НЕ имеют статических
// def-слотов — «общий операнд» (GenOp) это тройка imm/reg/imm, и запись
// регистра приёмника видна только по mode==0. Поэтому:
//   * copyPhysReg эмитит MOV_rr — CodeGen-форму (E2.3) с настоящим
//     def-операндом (канонический MOV MachineVerifier не пропускает:
//     «Explicit operand marked as def»);
//   * спилы регаллокатора требуют MOV_mr/MOV_rm (E2.4) — до него
//     честный отказ.
//
// Ветви (§12) анализируются по опкодам. РЕШЕНИЕ E2.3 (зафиксировано в
// PDP11.md §20): машинные ветви — CodeGen-only опкоды (BR_cg/Bcc_cg с
// операндом-меткой MBB; селекция безусловных — с E2.3, условных — E2.5);
// канонические BR/Bcc/SOB также распознаются (MachineInstr-канонических
// ветвей до селекции SOB на E3 не бывает — путь оставлен для будущего).
// Флаги isBranch/isTerminator на канонические defs по-прежнему НЕ
// ставятся: они описывают MC-форму; CodeGen-формы несут флаги сами.
//
// Штатный BranchRelaxation (E2.5, §12): isBranchOffsetInRange
// (Bcc/BR — ±256 байт от PC+2), getBranchDestBlock,
// insertIndirectBranch (JMP_cg). Дальние УСЛОВНЫЕ ветви строит сам
// проход через reverseBranchCondition + insertBranch
// («B!cc → соседний блок; BR» — форма §12); дальние безусловные —
// fixupUnconditionalBranch → insertIndirectBranch (JMP_cg rel 67).
//
//===----------------------------------------------------------------------===//

#include "PDP11InstrInfo.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineMemOperand.h" // MachinePointerInfo
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/MathExtras.h" // isIntN (isBranchOffsetInRange)
#include "llvm/Target/TargetMachine.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-instr-info"

// Регистры PDP11 (PDP11::R6/R7 в расчёте размеров памяти-форм):
// enum-секция (MSVC-урок §5 п.48 STATE).
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Коды инструкций (PDP11::BR/BNE/…/SOB/JMP) — сгенерированный enum.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Определение PDP11GenInstrInfo (ctor и сгенерированные методы).
#define GET_INSTRINFO_CTOR_DTOR
#include "PDP11GenInstrInfo.inc"

// Якорь vtable.
void PDP11InstrInfo::anchor() {}

// ADJCALLSTACKDOWN/UP (E2.3): переданы в базовый PDP11GenInstrInfo — PEI
// распознаёт их по getCallFrameSetupOpcode/getCallFrameDestroyOpcode и
// удаляет при статическом кадре (hasReservedCallFrame), иначе раскрывает
// в реальную подстройку SP (E2.6).
PDP11InstrInfo::PDP11InstrInfo(const PDP11Subtarget &STI)
    : PDP11GenInstrInfo(STI, RI, PDP11::ADJCALLSTACKDOWN,
                        PDP11::ADJCALLSTACKUP),
      RI() {}

//===----------------------------------------------------------------------===//
// Копирования и спилы — до CodeGen-only форм (E2.3/E2.4)
//===----------------------------------------------------------------------===//

void PDP11InstrInfo::copyPhysReg(MachineBasicBlock &MBB,
                                 MachineBasicBlock::iterator MI,
                                 const DebugLoc &DL, Register DestReg,
                                 Register SrcReg, bool KillSrc,
                                 bool RenamableDest, bool RenamableSrc) const {
  // SP (R6) участвует в копиях кадрового уровня (E2.6): «mov SP,Rn» —
  // адрес стека для исходящих аргументов, «mov SP,R5» — пролог с FP,
  // llvm.stacksave; «mov Rn,SP» — эпилог с FP, llvm.stackrestore,
  // DYNAMIC_STACKALLOC. SP — только источник MOV_rr (класс источника с
  // E2.6 — GR16Ptr) и неявный def формы MOV_rsp: резервный регистр нельзя
  // определять явно. Неявный def PSW (N/Z) идёт от описания в TD.
  if (DestReg == PDP11::R6) {
    if (!PDP11::GR16AllocRegClass.contains(SrcReg))
      report_fatal_error("PDP11: copyPhysReg в SP — только из GR16Alloc "
                         "(GR32Pair — этап E3, §5.2)");
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rsp))
        .addReg(SrcReg,
                getKillRegState(KillSrc) | getRenamableRegState(RenamableSrc));
    return;
  }

  // MOV_rr (CodeGen-only, E2.3) — форма копии i16; источник может быть SP
  // (класс GR16Ptr), приёмник — только аллоцируемые R0..R5.
  if (PDP11::GR16AllocRegClass.contains(DestReg) &&
      PDP11::GR16PtrRegClass.contains(SrcReg)) {
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rr), DestReg)
        .addReg(SrcReg,
                getKillRegState(KillSrc) | getRenamableRegState(RenamableSrc));
    return;
  }

  // Пары GR32Pair (MUL/DIV, E3) и смешанные пары — по появлении
  // потребителей; честный отказ вместо молчаливой порчи.
  report_fatal_error("PDP11: copyPhysReg — неподдерживаемая пара регистров "
                     "(GR32Pair — этап E3, §5.2)");
}

void PDP11InstrInfo::storeRegToStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
    bool isKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg,
    MachineInstr::MIFlag Flags) const {
  // Спилы RA/CSR (E2.4): X(SP) — режим 6, база FrameIndex (устранит
  // eliminateFrameIndex §7.3, смещение — соседний disp-слот), стиль
  // MSP430 (MOV16mr + addFrameIndex/addImm). CSR сохраняет PUSH-форма
  // (PDP11FrameLowering::spillCalleeSavedRegisters, E2.6, §7.3) — сюда
  // попадают только спилы регаллокатора.
  // Проверка — по КЛАССУ регистра: сюда регаллокатор передаёт виртуальный
  // регистр и его класс (физические не приходят: CSR — push-форма,
  // PDP11FrameLowering::spillCalleeSavedRegisters), а contains() понимает
  // только физические регистры. Класс обязан быть GR16Alloc или его
  // подклассом — операндный класс MOV_mr.
  if (!PDP11::GR16AllocRegClass.hasSubClassEq(RC))
    report_fatal_error("PDP11: storeRegToStackSlot — только GR16Alloc "
                       "(спилы GR32Pair — этап E3, §5.2)");

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();

  MachineMemOperand *MMO = MF.getMachineMemOperand(
      MachinePointerInfo::getFixedStack(MF, FrameIndex),
      MachineMemOperand::MOStore, MFI.getObjectSize(FrameIndex),
      MFI.getObjectAlign(FrameIndex));

  BuildMI(MBB, MI, DL, get(PDP11::MOV_mr))
      .addImm(PDP11::AM_IX) // режим 6: X(SP)
      .addFrameIndex(FrameIndex)
      .addImm(0)
      .addReg(SrcReg, getKillRegState(isKill))
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

void PDP11InstrInfo::loadRegFromStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
    int FrameIdx, const TargetRegisterClass *RC, Register VReg, unsigned SubReg,
    MachineInstr::MIFlag Flags) const {
  // См. storeRegToStackSlot: MOV_rm, X(SP) через FI-базу; проверка — по
  // классу регистра (GR16Alloc или подкласс — операндный класс MOV_rm).
  if (!PDP11::GR16AllocRegClass.hasSubClassEq(RC))
    report_fatal_error("PDP11: loadRegFromStackSlot — только GR16Alloc "
                       "(спилы GR32Pair — этап E3, §5.2)");
  if (SubReg)
    report_fatal_error("PDP11: loadRegFromStackSlot с SubReg — только "
                       "целые регистры на этапе E2 (§5.2)");

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();

  MachineMemOperand *MMO = MF.getMachineMemOperand(
      MachinePointerInfo::getFixedStack(MF, FrameIdx),
      MachineMemOperand::MOLoad, MFI.getObjectSize(FrameIdx),
      MFI.getObjectAlign(FrameIdx));

  BuildMI(MBB, MI, DL, get(PDP11::MOV_rm), DestReg)
      .addImm(PDP11::AM_IX) // режим 6: X(SP)
      .addFrameIndex(FrameIdx)
      .addImm(0)
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

//===----------------------------------------------------------------------===//
// Размер инструкции (§6.2)
//===----------------------------------------------------------------------===//

unsigned PDP11InstrInfo::getInstSizeInBytes(const MachineInstr &MI) const {
  // Псевдо — как у MSP430: метки/CFI/DEBUG — 0 байт.
  switch (MI.getOpcode()) {
  case TargetOpcode::CFI_INSTRUCTION:
  case TargetOpcode::EH_LABEL:
  case TargetOpcode::IMPLICIT_DEF:
  case TargetOpcode::KILL:
  case TargetOpcode::DBG_VALUE:
    return 0;
  case TargetOpcode::INLINEASM:
  case TargetOpcode::INLINEASM_BR: {
    const MachineFunction *MF = MI.getParent()->getParent();
    const TargetInstrInfo &TII = *MF->getSubtarget().getInstrInfo();
    return TII.getInlineAsmLength(MI.getOperand(0).getSymbolName(),
                                  MF->getTarget().getMCAsmInfo());
  }
  case TargetOpcode::BUNDLE:
    return getInstBundleSize(MI);
  }

  // PDP-11 (§6.2): размер = 2 + 2 за каждое доп. слово «общего операнда»
  // (режимы 6/7 и PC-формы 2/3). Формат — в TSFlags MCInstrDesc (§6.1).
  // CodeGen-формы (E2.3) приходят сюда ПЕРЕД формулой: их размер фиксирован
  // формой операндов и не выводится из TSFlags (§6.1 п.2):
  //   * rr/однооперандные/PUSH/POP/RET(RTS PC)/ветви — слово;
  //   * ir — 2 слова (доп. слово #imm у источника);
  //   * ADJCALLSTACK — псевдо (0; PEI удаляет/раскрывает).
  switch (MI.getOpcode()) {
  case PDP11::ADJCALLSTACKDOWN:
  case PDP11::ADJCALLSTACKUP:
    return 0;

  case PDP11::RET:
  case PDP11::BR_cg:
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
  case PDP11::PUSH_r:
  case PDP11::POP_r:
  // Кадровые формы E2.6: «mov Rn,SP»; «tst -(SP)» / «tst (SP)+».
  case PDP11::MOV_rsp:
  case PDP11::SUBSP_2:
  case PDP11::ADDSP_2:
  case PDP11::CLR_r:
  case PDP11::COM_r:
  case PDP11::INC_r:
  case PDP11::DEC_r:
  case PDP11::NEG_r:
  case PDP11::SWAB_r:
  // ADC/SBC (E3.3): «adc Rn»/«sbc Rn» — слово, без доп. слов.
  case PDP11::ADC_r:
  case PDP11::SBC_r:
  case PDP11::TST_r:
  case PDP11::MOV_rr:
  case PDP11::ADD_rr:
  case PDP11::SUB_rr:
  case PDP11::BIS_rr:
  case PDP11::BIC_rr:
  // XOR_rr — «xor Rsrc, Rdst»: регистр-источник + приёмник-регистр, без
  // доп. слов (E3.2). Псевдо AND_rr/XOR_ir до сюда не доходят — их
  // раскрывает FinalizeISel.
  case PDP11::XOR_rr:
  case PDP11::CMP_rr:
  case PDP11::BIT_rr:
    return 2;

  case PDP11::MOV_ir:
  case PDP11::ADD_ir:
  case PDP11::SUB_ir:
  case PDP11::BIS_ir:
  case PDP11::BIC_ir:
  case PDP11::CMP_ir:
  case PDP11::BIT_ir:
  // Подстройка SP пролога/эпилога (E2.4, §7.3): «SUB/ADD #n,SP» —
  // доп. слово у непосредственного источника.
  case PDP11::SUBSP_i:
  case PDP11::ADDSP_i:
  // Дальний безусловный переход (E2.5, §12): JMP_cg — канонический
  // JMP с rel-операндом (режим 67, PC) — доп. слово смещения.
  case PDP11::JMP_cg:
    return 4;

  // Вызов (E2.6): «JSR PC,приёмник» + доп. слово приёмника. Символ (режим
  // 67) и константа (режим 37) — с доп. словом; регистр (режим 1) — без.
  case PDP11::CALL:
    return MI.getOperand(0).isReg() ? 2 : 4;

  // Память (E2.4): размер по РЕЖИМУ операнда mode — (R) без доп.
  // слова, @#A/X(R) с доп. словом (§6.2, hasExtWord). База-FI —
  // будущий X(SP): режим 6, доп. слово есть всегда, независимо от
  // текущего disp-слота. MOV_im дополнительно несёт доп. слово
  // непосредственного источника (#imm, режим 27): 4/6 байт.
  case PDP11::MOV_rm:
  case PDP11::MOV_mr: {
    unsigned ModeIdx = MI.getOpcode() == PDP11::MOV_rm ? 1 : 0;
    const MachineOperand &ModeMO = MI.getOperand(ModeIdx);
    const MachineOperand &BaseMO = MI.getOperand(ModeIdx + 1);
    assert(ModeMO.isImm() && "ожидание: операнд mode — imm (тройка cgmem)");
    // База PC — только синтетические формы (#/@#/rel): у нас @#A
    // (режим 3); прочее (в т.ч. FI → SP) — обычные режимы.
    unsigned RegIdx = (BaseMO.isReg() && BaseMO.getReg() == PDP11::R7)
                          ? PDP11::PCRegIdx
                          : PDP11::SPRegIdx;
    return 2 + (PDP11::hasExtWord(ModeMO.getImm(), RegIdx) ? 2 : 0);
  }
  case PDP11::MOV_im: {
    // Операнды [mode, base, disp, imm]: источник #imm — всегда доп.
    // слово; приёмник-память — по режиму.
    const MachineOperand &ModeMO = MI.getOperand(0);
    const MachineOperand &BaseMO = MI.getOperand(1);
    assert(ModeMO.isImm() && "ожидание: операнд mode — imm (тройка cgmem)");
    unsigned RegIdx = (BaseMO.isReg() && BaseMO.getReg() == PDP11::R7)
                          ? PDP11::PCRegIdx
                          : PDP11::SPRegIdx;
    return 4 + (PDP11::hasExtWord(ModeMO.getImm(), RegIdx) ? 2 : 0);
  }

  default:
    break;
  }

  const MCInstrDesc &Desc = MI.getDesc();
  PDP11::GenOpLayout L = PDP11::getGenOpLayout(PDP11::getFormat(Desc));
  auto ExtWordBytes = [&MI](unsigned Idx) -> unsigned {
    // Тройка GenOp: mode (imm), reg (физический R0..R7), ext.
    if (!MI.getOperand(Idx).isImm() || !MI.getOperand(Idx + 1).isReg())
      return 0; // «несложившийся» операнд — без доп. слова
    return PDP11::hasExtWord(MI.getOperand(Idx).getImm(),
                             PDP11::getRegIndex(MI.getOperand(Idx + 1).getReg()))
               ? 2
               : 0;
  };
  unsigned Size = 2;
  if (L.hasSrc())
    Size += ExtWordBytes(L.SrcIdx);
  if (L.hasDst())
    Size += ExtWordBytes(L.DstIdx);
  return Size;
}

//===----------------------------------------------------------------------===//
// Ветви (§12): BR/Bcc/SOB
//===----------------------------------------------------------------------===//

namespace {

/// Все условные переходы Bcc (§1.3). BR — безусловный, отдельно.
bool isBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:
  case PDP11::BEQ:
  case PDP11::BGE:
  case PDP11::BLT:
  case PDP11::BGT:
  case PDP11::BLE:
  case PDP11::BPL:
  case PDP11::BMI:
  case PDP11::BHI:
  case PDP11::BLOS:
  case PDP11::BVC:
  case PDP11::BVS:
  case PDP11::BCC:
  case PDP11::BCS:
    return true;
  default:
    return false;
  }
}

/// CodeGen-формы условных переходов (Bcc_cg, E2.3): условие — в опкоде.
bool isBccCgOpcode(unsigned Opc) {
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

/// Инвертированный Bcc (§12: пары BEQ/BNE, BGE/BLT, BGT/BLE, BHI/BLOS,
/// BCC/BCS, BPL/BMI, BVC/BVS). 0 — не Bcc. Канонические опкоды.
unsigned getOppositeBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:  return PDP11::BEQ;
  case PDP11::BEQ:  return PDP11::BNE;
  case PDP11::BGE:  return PDP11::BLT;
  case PDP11::BLT:  return PDP11::BGE;
  case PDP11::BGT:  return PDP11::BLE;
  case PDP11::BLE:  return PDP11::BGT;
  case PDP11::BPL:  return PDP11::BMI;
  case PDP11::BMI:  return PDP11::BPL;
  case PDP11::BHI:  return PDP11::BLOS;
  case PDP11::BLOS: return PDP11::BHI;
  case PDP11::BVC:  return PDP11::BVS;
  case PDP11::BVS:  return PDP11::BVC;
  case PDP11::BCC:  return PDP11::BCS;
  case PDP11::BCS:  return PDP11::BCC;
  default:          return 0;
  }
}

/// Инвертированный Bcc — CodeGen-пространство (те же пары §12).
unsigned getOppositeBccCgOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE_cg:  return PDP11::BEQ_cg;
  case PDP11::BEQ_cg:  return PDP11::BNE_cg;
  case PDP11::BGE_cg:  return PDP11::BLT_cg;
  case PDP11::BLT_cg:  return PDP11::BGE_cg;
  case PDP11::BGT_cg:  return PDP11::BLE_cg;
  case PDP11::BLE_cg:  return PDP11::BGT_cg;
  case PDP11::BPL_cg:  return PDP11::BMI_cg;
  case PDP11::BMI_cg:  return PDP11::BPL_cg;
  case PDP11::BHI_cg:  return PDP11::BLOS_cg;
  case PDP11::BLOS_cg: return PDP11::BHI_cg;
  case PDP11::BVC_cg:  return PDP11::BVS_cg;
  case PDP11::BVS_cg:  return PDP11::BVC_cg;
  case PDP11::BCC_cg:  return PDP11::BCS_cg;
  case PDP11::BCS_cg:  return PDP11::BCC_cg;
  default:             return 0;
  }
}

/// Ветви, участвующие в анализе (§12): CodeGen-формы (селекция E2.3/
/// E2.5, BR_cg/Bcc_cg/JMP_cg) и канонические (путь оставлен для
/// SOB-селекции E3 и MC-потребителей; см. решение E2.3 в журнале §20).
bool isPDP11BranchOpcode(unsigned Opc) {
  return Opc == PDP11::BR_cg || Opc == PDP11::JMP_cg || isBccCgOpcode(Opc) ||
         Opc == PDP11::BR || isBccOpcode(Opc) || Opc == PDP11::SOB;
}

} // end anonymous namespace

bool PDP11InstrInfo::reverseBranchCondition(
    SmallVectorImpl<MachineOperand> &Cond) const {
  assert(!Cond.empty() && Cond[0].isImm() &&
         "Условие PDP-11: imm опкод Bcc/Bcc_cg/SOB [+ reg для SOB]");

  unsigned Opc = static_cast<unsigned>(Cond[0].getImm());
  if (Opc == PDP11::SOB)
    return true; // SOB необратим (§12) — BranchRelaxation заменит на DEC+BNE

  // Инверсия — в ПРОСТРАНСТВЕ опкода условия (§12, решение E2.3):
  // машинные ветви — CodeGen-формы; канонический путь оставлен для
  // MC-потребителей/SOB (журнал §20).
  unsigned Inverse = getOppositeBccCgOpcode(Opc);
  if (!Inverse)
    Inverse = getOppositeBccOpcode(Opc);
  if (!Inverse)
    return true;
  Cond[0].setImm(Inverse);
  return false;
}

bool PDP11InstrInfo::analyzeBranch(MachineBasicBlock &MBB,
                                  MachineBasicBlock *&TBB,
                                  MachineBasicBlock *&FBB,
                                  SmallVectorImpl<MachineOperand> &Cond,
                                  bool AllowModify) const {
  TBB = FBB = nullptr;

  // Снизу вверх по терминаторам. Канонические ветви PDP-11 не помечены
  // флагами isTerminator/isBranch (они описывают MC-форму, см. комментарий
  // к файлу) — распознаём по опкодам; CodeGen-формы несут флаги, но путь
  // единый.
  MachineBasicBlock::iterator I = MBB.end();
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;

    unsigned Opc = I->getOpcode();

    // Косвенный JMP (GenOp-операнд с любым режимом) не разбираем (§12);
    // в списке ниже его нет — вернуть «не analyzable».
    if (Opc == PDP11::JMP)
      return true;

    if (!isPDP11BranchOpcode(Opc)) {
      // Не ветвь: терминатор-не-ветвь (RET, будущие эпилоги) делает блок
      // не analyzable (MSP430-канон: MachineVerifier не требует тогда
      // CFG-консистентности fall-through); обычная инструкция — ветвей
      // ниже нет.
      if (isUnpredicatedTerminator(*I))
        return true;
      break;
    }

    // Цель условной ветви: у Bcc — операнд 0, у SOB — операнд 1
    // (SOB Rn, target; операнд 0 — регистр-счётчик).
    const MachineOperand &TargetMO =
        (Opc == PDP11::SOB) ? I->getOperand(1) : I->getOperand(0);

    // Безусловная BR/JMP (каноническая или CodeGen-форма). JMP_cg —
    // дальняя замена от BranchRelaxation (insertIndirectBranch), цель
    // та же — операнд-метка MBB (§12).
    if (Opc == PDP11::BR || Opc == PDP11::BR_cg || Opc == PDP11::JMP_cg) {
      if (!AllowModify) {
        TBB = TargetMO.getMBB();
        continue;
      }

      // Удалить всё после BR (мертвый код), сбросить прежний анализ.
      MBB.erase(std::next(I), MBB.end());
      Cond.clear();
      FBB = nullptr;

      // BR на следующий по layout блок — эквивалент fallthrough: убрать.
      if (MBB.isLayoutSuccessor(TargetMO.getMBB())) {
        TBB = nullptr;
        I->eraseFromParent();
        I = MBB.end();
        continue;
      }

      TBB = TargetMO.getMBB();
      continue;
    }

    // Условная (Bcc/SOB). Первая снизу задаёт TBB/Cond; последующие —
    // только те же цель и условие (как у MSP430::analyzeBranch).
    if (Cond.empty()) {
      FBB = TBB;
      TBB = TargetMO.getMBB();
      Cond.push_back(MachineOperand::CreateImm(Opc));
      if (Opc == PDP11::SOB)
        Cond.push_back(I->getOperand(0)); // регистр-счётчик
      continue;
    }

    assert(Cond.size() == (Cond[0].getImm() == PDP11::SOB ? 2 : 1) &&
           "Неверный размер условия");

    // Только совпадающие цель/условие оставляем как есть.
    if (TBB != TargetMO.getMBB() || Cond[0].getImm() != static_cast<int64_t>(Opc) ||
        (Opc == PDP11::SOB && Cond[1].getReg() != I->getOperand(0).getReg()))
      return true;
  }

  return false;
}

unsigned PDP11InstrInfo::removeBranch(MachineBasicBlock &MBB,
                                     int *BytesRemoved) const {
  // Удалённые ветви (BranchRelaxation ведёт размеры блоков): Bcc/BR —
  // слово, JMP_cg — 2 слова (rel 67, доп. слово смещения).
  auto BranchSize = [](unsigned Opc) -> unsigned {
    return Opc == PDP11::JMP_cg ? 4 : 2;
  };

  MachineBasicBlock::iterator I = MBB.end();
  unsigned Count = 0;
  unsigned RemovedSize = 0;
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;
    if (!isPDP11BranchOpcode(I->getOpcode()))
      break;
    RemovedSize += BranchSize(I->getOpcode());
    I->eraseFromParent();
    I = MBB.end();
    ++Count;
  }
  if (BytesRemoved)
    *BytesRemoved += RemovedSize;
  return Count;
}

unsigned PDP11InstrInfo::insertBranch(MachineBasicBlock &MBB,
                                      MachineBasicBlock *TBB,
                                      MachineBasicBlock *FBB,
                                      ArrayRef<MachineOperand> Cond,
                                      const DebugLoc &DL,
                                      int *BytesAdded) const {
  // Безусловная ветвь не «протекает» (fallthrough) — вставлять BR.
  // BranchRelaxation ведёт размеры блоков: добавленные байты — в
  // *BytesAdded (Bcc/BR — слово, JMP_cg — 2 слова; SOB — слово).
  assert(TBB && "insertBranch must not be told to insert a fallthrough");

  unsigned AddedSize = 0;

  if (Cond.empty()) {
    assert(!FBB && "Безусловная ветвь с несколькими приёмниками!");
    // Машинные ветви — CodeGen-формы (решение E2.3, журнал §20):
    // BR_cg с операндом-меткой MBB; канонические в MI не эмитятся.
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR_cg)).addMBB(TBB);
    if (BytesAdded)
      *BytesAdded += 2;
    return 1;
  }

  assert(Cond[0].isImm() && "Условие PDP-11: imm опкод [+ reg]");

  // SOB: условие {опкод, регистр-счётчик} (флаги регистра сохраняются
  // копией операнда).
  if (static_cast<unsigned>(Cond[0].getImm()) == PDP11::SOB) {
    assert(Cond.size() == 2 && "SOB: условие = {опкод, регистр}");
    BuildMI(MBB, MBB.end(), DL, get(PDP11::SOB))
        .add(Cond[1])
        .addMBB(TBB);
    if (BytesAdded)
      *BytesAdded += 2;
    return 1;
  }

  // Bcc: условие {опкод} — канонический или CodeGen (обратная инверсия
  // происходит в том же пространстве, см. reverseBranchCondition).
  assert(Cond.size() == 1 &&
         (isBccOpcode(static_cast<unsigned>(Cond[0].getImm())) ||
          isBccCgOpcode(static_cast<unsigned>(Cond[0].getImm()))) &&
         "Условие Bcc = один опкод");
  BuildMI(MBB, MBB.end(), DL,
          get(static_cast<unsigned>(Cond[0].getImm())))
      .addMBB(TBB);
  unsigned Count = 1;
  AddedSize = 2;

  // Двусторонняя ветвь: за Bcc следует BR на альтернативную цель.
  if (FBB) {
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR_cg)).addMBB(FBB);
    ++Count;
    AddedSize += 2;
  }
  if (BytesAdded)
    *BytesAdded += AddedSize;
  return Count;
}

//===----------------------------------------------------------------------===//
// Интерфейс штатного BranchRelaxation (§12, E2.5)
//===----------------------------------------------------------------------===//

bool PDP11InstrInfo::isBranchOffsetInRange(unsigned BranchOpc,
                                           int64_t BrOffset) const {
  // Дальний безусловный (вставка fixupUnconditionalBranch) и будущие
  // канонические потребители: rel 67 — слово со знаком, хватает на
  // любую функцию ≤64К; SOB (E3) — 0..63 слова НАЗАД от PC+2: вне
  // диапазона пусть проход релаксирует (DEC+BNE, §12).
  if (BranchOpc == PDP11::JMP_cg || BranchOpc == PDP11::JMP)
    return true;
  if (BranchOpc == PDP11::SOB)
    return false;

  // BR/Bcc: смещение 8 бит со знаком в СЛОВАХ от PC+2 (§1.3): цель =
  // начало ветви + 2 + 2×offset, offset ∈ [−128, +127] → дистанция
  // (цель − начало ветви, BrOffset от прохода) ∈ [−254, +256] байт.
  // Чётность гарантирована (выравнивание функций 2, размеры §6.2
  // чётные) — деление точное.
  assert((BranchOpc == PDP11::BR_cg || BranchOpc == PDP11::BR ||
          isBccCgOpcode(BranchOpc) || isBccOpcode(BranchOpc)) &&
         "PDP11: isBranchOffsetInRange — неизвестная ветвь");
  return isIntN(8, (BrOffset - 2) / 2);
}

MachineBasicBlock *
PDP11InstrInfo::getBranchDestBlock(const MachineInstr &MI) const {
  // SOB: операнд 1 (операнд 0 — регистр-счётчик); остальные — 0.
  if (MI.getOpcode() == PDP11::SOB)
    return MI.getOperand(1).getMBB();
  return MI.getOperand(0).getMBB();
}

void PDP11InstrInfo::insertIndirectBranch(
    MachineBasicBlock &MBB, MachineBasicBlock &NewDestBB,
    MachineBasicBlock &RestoreBB, const DebugLoc &DL, int64_t BrOffset,
    RegScavenger *RS) const {
  // Вставляется ПРЯМАЯ ветвь, несмотря на имя (BranchRelaxation::
  // fixupUnconditionalBranch; комментарий-канон AVR): JMP_cg на метку
  // NewDestBB — rel 67 (§12; в PIC тоже PC-relative). Регистры не
  // нужны — RestoreBB остаётся пустым и стирается проходом.
  BuildMI(&MBB, DL, get(PDP11::JMP_cg)).addMBB(&NewDestBB);
}
