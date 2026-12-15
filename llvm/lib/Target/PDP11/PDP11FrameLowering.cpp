//===-- PDP11FrameLowering.cpp - кадр стека PDP-11 ------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Кадр стека PDP-11 (§7.3). E2.2 — оболочка (пустой кадр); E2.4 —
// минимальное выделение кадра «SUB/ADD #StackSize,SP» (без него X(SP)-
// смещения указывали бы в кадр вызывающего); E2.6 — ПОЛНЫЙ пролог/эпилог
// (канон MSP430FrameLowering, раскладка та же):
//
//   [адрес возврата]      <- CFA (= SP при входе)
//   [R5, если FP]         <- FP
//   [callee-saved…]       <- PUSH-форма: «mov Rn,-(SP)» (spillCalleeSavedRegisters)
//   [локалы/spill]        <- «sub #n,SP» (n = 2 → «tst -(SP)»)
//   [исходящие аргументы] <- reserved call frame (Фаза 1)
//
//   * CSR: PEI выделяет слоты кадра (участвуют в StackSize и CFI-смещениях),
//     но код их не адресует — PUSH/POP. Поэтому «SUB» выделяет лишь
//     StackSize − CalleeSavedFrameSize [− слот FP].
//   * CFI (§7.3, нужно E7/E8): начальное правило «.cfi_def_cfa SP,2» — в CIE
//     (PDP11MCAsmInfo::InitialFrameState); пролог ведёт .cfi_def_cfa_offset
//     за каждым PUSH/SUB и .cfi_offset сохранённых; с FP — .cfi_def_cfa_register
//     R5. Смещения CFA вычислены по раскладке (см. eliminateFrameIndex):
//     адрес = CFA + 2 + ObjectOffset; PUSH-форма: i-й сохранённый (сверху)
//     лежит в CFA − 2·(i+1) [− 2 при FP].
//   * naked (§7.9): пролог/эпилог пустые.
//   * «TST -(SP)»/«TST (SP)+» (n = 2) короче SUB/ADD на слово; ПАРНЫЕ
//     «CMP -(SP),-(SP)»/«CMP (SP)+,(SP)+» из [ПРЕДЛОЖЕНО] §7.3 не
//     используются — модель-зависимый класс (а) §1.4 п.3 (решение E2.6,
//     журнал §20).
//
//===----------------------------------------------------------------------===//

#include "PDP11FrameLowering.h"
#include "PDP11InstrInfo.h"
#include "PDP11MachineFunctionInfo.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/IR/Function.h"
#include "llvm/MC/MCDwarf.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Target/TargetMachine.h"
#include "llvm/Target/TargetOptions.h"

using namespace llvm;

// Регистры (PDP11::R5/R6) и опкоды пролога (PDP11::PUSH_r/POP_r/MOV_rr/
// MOV_rsp/SUBSP_i/SUBSP_2/ADDSP_i/ADDSP_2): enum-секции (MSVC-урок §5 п.48).
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

PDP11FrameLowering::PDP11FrameLowering(const PDP11Subtarget &STI)
    // §7.3: стек растёт вниз; слот — слово (2 байта, выравнивание 2).
    // LocalAreaOffset = -2 — адрес возврата, положенный JSR PC,f:
    // смещения объектов кадра PEI отсчитывает с учётом этого слова
    // (схема MSP430, MSP430FrameLowering.cpp:27), а
    // eliminateFrameIndex возвращает его обратно слагаемым +2 (§7.3,
    // раскладка кадра).
    : TargetFrameLowering(TargetFrameLowering::StackGrowsDown, Align(2), -2,
                          Align(2)) {
  // TII/TRI берём из MachineFunction (getSubtarget) — член не нужен.
  (void)STI;
}

bool PDP11FrameLowering::hasFPImpl(const MachineFunction &MF) const {
  // §7.3: без динамических объектов кадр адресуется от SP (X(SP));
  // R5=FP — только для VLA/alloca или при запрете устранения FP
  // (frame-pointer), либо если берётся адрес кадра. Канон MSP430.
  return MF.getTarget().Options.DisableFramePointerElim(MF) ||
         MF.getFrameInfo().hasVarSizedObjects() ||
         MF.getFrameInfo().isFrameAddressTaken();
}

bool PDP11FrameLowering::hasReservedCallFrame(const MachineFunction &MF) const {
  // Фаза 1 (§7.3): область исходящих аргументов резервируется в
  // прологе, аргументы пишутся MOV x,N(SP) с фиксированными
  // смещениями; при VLA (смещения от SP неизвестны на компиляции) кадр
  // вызова не резервируется — ADJCALLSTACK* раскрывает
  // eliminateCallFramePseudoInstr (SUB/ADD #n,SP).
  return !MF.getFrameInfo().hasVarSizedObjects();
}

void PDP11FrameLowering::BuildCFI(MachineBasicBlock &MBB,
                                  MachineBasicBlock::iterator MBBI,
                                  const DebugLoc &DL,
                                  const MCCFIInstruction &CFIInst,
                                  MachineInstr::MIFlag Flag) const {
  MachineFunction &MF = *MBB.getParent();
  unsigned CFIIndex = MF.addFrameInst(CFIInst);
  BuildMI(MBB, MBBI, DL,
          MF.getSubtarget().getInstrInfo()->get(TargetOpcode::CFI_INSTRUCTION))
      .addCFIIndex(CFIIndex)
      .setMIFlag(Flag);
}

void PDP11FrameLowering::emitCalleeSavedFrameMoves(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MBBI, const DebugLoc &DL,
    bool IsPrologue) const {
  MachineFunction &MF = *MBB.getParent();
  const PDP11RegisterInfo &TRI = *static_cast<const PDP11RegisterInfo *>(
      MF.getSubtarget().getRegisterInfo());

  const std::vector<CalleeSavedInfo> &CSI =
      MF.getFrameInfo().getCalleeSavedInfo();

  // PUSH-форма: i-й сохранённый регистр — слот CFA − 2·(i+1); с FP все они
  // на слот (слот сохранённого R5) ниже: CFA − 2·(i+2). (Адрес слота по
  // раскладке: CFA + 2 + ObjectOffset(FI), где PEI даёт CSR-слотам смещения
  // −4, −6, … [с FP: −6, −8, …] — та же величина.)
  int64_t Offset = hasFP(MF) ? -4 : -2;

  for (const CalleeSavedInfo &I : CSI) {
    MCRegister Reg = I.getReg();
    unsigned DwarfReg = TRI.getDwarfRegNum(Reg, true);

    if (IsPrologue) {
      BuildCFI(MBB, MBBI, DL,
               MCCFIInstruction::createOffset(nullptr, DwarfReg, Offset));
    } else {
      BuildCFI(MBB, MBBI, DL,
               MCCFIInstruction::createRestore(nullptr, DwarfReg));
    }
    Offset -= 2;
  }
}

void PDP11FrameLowering::emitPrologue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  assert(&MF.front() == &MBB &&
         "Shrink-wrapping не поддерживается (enableShrinkWrapping = false)");
  MachineFrameInfo &MFI = MF.getFrameInfo();
  PDP11MachineFunctionInfo *PDP11FI = MF.getInfo<PDP11MachineFunctionInfo>();
  const PDP11Subtarget &STI = MF.getSubtarget<PDP11Subtarget>();
  const PDP11InstrInfo &TII =
      *static_cast<const PDP11InstrInfo *>(STI.getInstrInfo());
  const PDP11RegisterInfo &TRI =
      *static_cast<const PDP11RegisterInfo *>(STI.getRegisterInfo());

  MachineBasicBlock::iterator MBBI = MBB.begin();
  DebugLoc DL = MBBI != MBB.end() ? MBBI->getDebugLoc() : DebugLoc();

  // naked (§7.9): без пролога и эпилога.
  if (MF.getFunction().hasFnAttribute(Attribute::Naked))
    return;

  // Get the number of bytes to allocate from the FrameInfo.
  uint64_t StackSize = MFI.getStackSize();
  const int64_t stackGrowth = -2;

  uint64_t NumBytes = 0;
  if (hasFP(MF)) {
    // Слот FP (2 байта) кладёт PUSH R5, CSR — свои PUSH; «SUB» выделяет
    // остальное.
    uint64_t FrameSize = StackSize - 2;
    NumBytes = FrameSize - PDP11FI->getCalleeSavedFrameSize();

    // Save FP: «mov R5,-(SP)».
    BuildMI(MBB, MBBI, DL, TII.get(PDP11::PUSH_r))
        .addReg(PDP11::R5)
        .setMIFlag(MachineInstr::FrameSetup);

    // CFA = SP + 4 (адрес возврата — через слот FP).
    BuildCFI(MBB, MBBI, DL,
             MCCFIInstruction::cfiDefCfaOffset(nullptr, -2 * stackGrowth),
             MachineInstr::FrameSetup);

    // Правило для FP — «offset»: сохранён в CFA − 2 (слот сразу под адресом
    // возврата; CSR ложатся ниже).
    unsigned DwarfFramePtr = TRI.getDwarfRegNum(PDP11::R5, true);
    BuildCFI(MBB, MBBI, DL,
             MCCFIInstruction::createOffset(nullptr, DwarfFramePtr, -2),
             MachineInstr::FrameSetup);

    // «mov SP,R5» (источник SP — класс GR16Ptr формы MOV_rr).
    BuildMI(MBB, MBBI, DL, TII.get(PDP11::MOV_rr), PDP11::R5)
        .addReg(PDP11::R6)
        .setMIFlag(MachineInstr::FrameSetup);

    // CFA = R5 + 2.
    BuildCFI(MBB, MBBI, DL,
             MCCFIInstruction::createDefCfaRegister(nullptr, DwarfFramePtr),
             MachineInstr::FrameSetup);

    // R5 — FP во всех блоках, кроме входного (канон MSP430).
    for (MachineBasicBlock &MBBJ : llvm::drop_begin(MF))
      MBBJ.addLiveIn(PDP11::R5);
  } else {
    NumBytes = StackSize - PDP11FI->getCalleeSavedFrameSize();
  }

  // Skip the callee-saved push instructions.
  int StackOffset = 2 * stackGrowth;
  while (MBBI != MBB.end() && MBBI->getFlag(MachineInstr::FrameSetup) &&
         (MBBI->getOpcode() == PDP11::PUSH_r)) {
    ++MBBI;

    if (!hasFP(MF)) {
      // CFA уходит на слово дальше за каждым PUSH.
      assert(StackSize && "Expected stack frame");
      BuildCFI(MBB, MBBI, DL,
               MCCFIInstruction::cfiDefCfaOffset(nullptr, -StackOffset),
               MachineInstr::FrameSetup);
      StackOffset += stackGrowth;
    }
  }

  if (MBBI != MBB.end())
    DL = MBBI->getDebugLoc();

  if (NumBytes) { // adjust stack pointer: SP -= numbytes
    if (NumBytes > 0xFFFF)
      report_fatal_error("PDP11: кадр > 64К не влезает в «SUB #imm,SP» "
                         "(§7.3); см. PDP11-STATE.md §4");

    // n = 2 — «tst -(SP)» (2 байта вместо 4); иначе «sub #n,SP».
    if (NumBytes == 2)
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::SUBSP_2))
          .setMIFlag(MachineInstr::FrameSetup);
    else
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::SUBSP_i))
          .addImm(NumBytes)
          .setMIFlag(MachineInstr::FrameSetup);

    if (!hasFP(MF)) {
      // Adjust the previous CFA value if CFA was not redefined by FP.
      BuildCFI(
          MBB, MBBI, DL,
          MCCFIInstruction::cfiDefCfaOffset(nullptr, StackSize - stackGrowth),
          MachineInstr::FrameSetup);
    }
  }

  emitCalleeSavedFrameMoves(MBB, MBBI, DL, true);
}

void PDP11FrameLowering::emitEpilogue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  // naked (§7.9): без пролога и эпилога.
  if (MF.getFunction().hasFnAttribute(Attribute::Naked))
    return;

  const MachineFrameInfo &MFI = MF.getFrameInfo();
  PDP11MachineFunctionInfo *PDP11FI = MF.getInfo<PDP11MachineFunctionInfo>();
  const PDP11Subtarget &STI = MF.getSubtarget<PDP11Subtarget>();
  const PDP11InstrInfo &TII =
      *static_cast<const PDP11InstrInfo *>(STI.getInstrInfo());
  const PDP11RegisterInfo &TRI =
      *static_cast<const PDP11RegisterInfo *>(STI.getRegisterInfo());

  MachineBasicBlock::iterator RetI = MBB.getFirstTerminator();
  assert(RetI != MBB.end() && RetI->isReturn() &&
         "PDP11: эпилог вставляется только в возвращающие блоки");
  DebugLoc DL = RetI->getDebugLoc();

  // Get the number of bytes to allocate from the FrameInfo
  uint64_t StackSize = MFI.getStackSize();
  unsigned CSSize = PDP11FI->getCalleeSavedFrameSize();
  uint64_t NumBytes = 0;

  // Куда встанут .cfi_restore — сразу за последним восстановлением.
  MachineBasicBlock::iterator AfterPop = RetI;

  if (hasFP(MF)) {
    NumBytes = (StackSize - 2) - CSSize;

    // pop FP: «mov (SP)+,R5» — ПОСЛЕ восстановлений CSR (слот FP — верхний
    // в кадре, под адресом возврата).
    MachineBasicBlock::iterator PopFP =
        BuildMI(MBB, RetI, DL, TII.get(PDP11::POP_r), PDP11::R5)
            .setMIFlag(MachineInstr::FrameDestroy);
    RetI = std::next(PopFP);

    // До pop FP: SP указывает на слот FP → CFA = SP + 4.
    unsigned DwarfStackPtr = TRI.getDwarfRegNum(PDP11::R6, true);
    BuildCFI(MBB, PopFP, DL,
             MCCFIInstruction::cfiDefCfa(nullptr, DwarfStackPtr, 4),
             MachineInstr::FrameDestroy);

    // .cfi_restore — сразу за pop FP; следом (в конце) — CFA = SP + 2.
    AfterPop = std::next(PopFP);
  } else {
    NumBytes = StackSize - CSSize;
  }

  // Skip the callee-saved pop instructions — и CFI-инструкции эпилога
  // (FrameDestroy): с FP между восстановлениями CSR и «pop R5» стоит
  // .cfi_def_cfa SP,4, а подстройка SP обязана идти ДО первого POP
  // (локалы и область исходящих лежат НИЖЕ сохранённых регистров).
  MachineBasicBlock::iterator FirstCSPop = RetI;
  while (RetI != MBB.begin()) {
    MachineBasicBlock::iterator PI = std::prev(RetI);
    unsigned Opc = PI->getOpcode();
    bool IsPop = Opc == PDP11::POP_r;
    bool IsEpilogueCFI = Opc == TargetOpcode::CFI_INSTRUCTION;
    if (!(IsPop || IsEpilogueCFI) || !PI->getFlag(MachineInstr::FrameDestroy))
      break;
    if (IsPop)
      FirstCSPop = PI;
    --RetI;
  }
  MachineBasicBlock::iterator MBBI = FirstCSPop;

  DL = MBBI->getDebugLoc();

  if (MFI.hasVarSizedObjects()) {
    // VLA: SP в теле функции неизвестен — восстановить от FP. FP указывает
    // на слот R5, CSR лежат ниже на CSSize байт: «mov R5,SP»,
    // «sub #CSSize,SP», затем POP_r восстанавливают CSR, POP_r — R5.
    BuildMI(MBB, MBBI, DL, TII.get(PDP11::MOV_rsp))
        .addReg(PDP11::R5)
        .setMIFlag(MachineInstr::FrameDestroy);
    if (CSSize == 2) {
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::SUBSP_2))
          .setMIFlag(MachineInstr::FrameDestroy);
    } else if (CSSize) {
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::SUBSP_i))
          .addImm(CSSize)
          .setMIFlag(MachineInstr::FrameDestroy);
    }
    // CFA остаётся R5 + 2 (SP менялся — правилами CFI не отражается).
  } else {
    // adjust stack pointer back: SP += numbytes (2 → «tst (SP)+»)
    if (NumBytes == 2) {
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::ADDSP_2))
          .setMIFlag(MachineInstr::FrameDestroy);
    } else if (NumBytes) {
      BuildMI(MBB, MBBI, DL, TII.get(PDP11::ADDSP_i))
          .addImm(NumBytes)
          .setMIFlag(MachineInstr::FrameDestroy);
    }

    if (NumBytes && !hasFP(MF)) {
      // SP дошёл до низа CSR-области.
      BuildCFI(MBB, MBBI, DL,
               MCCFIInstruction::cfiDefCfaOffset(nullptr, CSSize + 2),
               MachineInstr::FrameDestroy);
    }
  }

  if (!hasFP(MF)) {
    // CFA за каждым восстановлением приближается на слово.
    MachineBasicBlock::iterator I = FirstCSPop;
    int64_t Offset = -(int64_t)CSSize - 2;
    while (I != MBB.end()) {
      MachineBasicBlock::iterator PI = I;
      ++I;
      if (PI->getOpcode() == PDP11::POP_r) {
        Offset += 2;
        BuildCFI(MBB, I, DL,
                 MCCFIInstruction::cfiDefCfaOffset(nullptr, -Offset),
                 MachineInstr::FrameDestroy);
      }
    }
  }
  emitCalleeSavedFrameMoves(MBB, AfterPop, DL, false);

  if (hasFP(MF)) {
    // После pop FP: SP указывает на адрес возврата → CFA = SP + 2.
    BuildCFI(MBB, AfterPop, DL,
             MCCFIInstruction::cfiDefCfaOffset(nullptr, 2),
             MachineInstr::FrameDestroy);
  }
}

// CSR — PUSH/POP-формой (§7.3): слоты кадра PEI выделяет, но код их не
// адресует. Канон MSP430FrameLowering.
bool PDP11FrameLowering::spillCalleeSavedRegisters(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
    ArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  if (CSI.empty())
    return false;

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();

  MachineFunction &MF = *MBB.getParent();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  PDP11MachineFunctionInfo *MFI = MF.getInfo<PDP11MachineFunctionInfo>();
  MFI->setCalleeSavedFrameSize(CSI.size() * 2);

  for (const CalleeSavedInfo &I : CSI) {
    MCRegister Reg = I.getReg();
    // Add the callee-saved register as live-in. It's killed at the spill.
    MBB.addLiveIn(Reg);
    BuildMI(MBB, MI, DL, TII.get(PDP11::PUSH_r))
        .addReg(Reg, RegState::Kill)
        .setMIFlag(MachineInstr::FrameSetup);
  }
  return true;
}

bool PDP11FrameLowering::restoreCalleeSavedRegisters(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
    MutableArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  if (CSI.empty())
    return false;

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();

  MachineFunction &MF = *MBB.getParent();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();

  for (const CalleeSavedInfo &I : llvm::reverse(CSI))
    BuildMI(MBB, MI, DL, TII.get(PDP11::POP_r), I.getReg())
        .setMIFlag(MachineInstr::FrameDestroy);

  return true;
}

MachineBasicBlock::iterator PDP11FrameLowering::eliminateCallFramePseudoInstr(
    MachineFunction &MF, MachineBasicBlock &MBB,
    MachineBasicBlock::iterator I) const {
  const PDP11InstrInfo &TII =
      *static_cast<const PDP11InstrInfo *>(MF.getSubtarget().getInstrInfo());
  if (!hasReservedCallFrame(MF)) {
    // Кадр вызова не зарезервирован (VLA): DOWN → «sub #amt,SP», UP →
    // «add #amt,SP» (amt = 2 — «tst -(SP)»/«tst (SP)+»). Исходящие
    // аргументы адресуются от SP ПОСЛЕ подстройки (копия SP в LowerCall
    // берётся внутри CALLSEQ), доступ к кадру — от FP.
    MachineInstr &Old = *I;
    uint64_t Amount = TII.getFrameSize(Old);
    if (Amount) {
      // We need to keep the stack aligned properly.  To do this, we round the
      // amount of space needed for the outgoing arguments up to the next
      // alignment boundary.
      Amount = alignTo(Amount, getStackAlign());

      MachineInstr *New = nullptr;
      if (Old.getOpcode() == TII.getCallFrameSetupOpcode()) {
        if (Amount == 2)
          New = BuildMI(MF, Old.getDebugLoc(), TII.get(PDP11::SUBSP_2));
        else
          New = BuildMI(MF, Old.getDebugLoc(), TII.get(PDP11::SUBSP_i))
                    .addImm(Amount);
      } else {
        assert(Old.getOpcode() == TII.getCallFrameDestroyOpcode() &&
               "PDP11: ожидался ADJCALLSTACKUP");
        // Операнд ADJCALLSTACKUP — размер, освобождаемый ВЫЗЫВАЮЩИМ
        // (стек чистит вызывающий, §0 п.12: callee не чистит ничего).
        if (Amount == 2)
          New = BuildMI(MF, Old.getDebugLoc(), TII.get(PDP11::ADDSP_2));
        else
          New = BuildMI(MF, Old.getDebugLoc(), TII.get(PDP11::ADDSP_i))
                    .addImm(Amount);
      }

      // Replace the pseudo instruction with a new instruction...
      MBB.insert(I, New);
    }
  }
  // Кадр вызова зарезервирован (Фаза 1): оба псевдо просто стираются —
  // область исходящих уже выделена прологом (PEI учёл MaxCallFrameSize).

  return MBB.erase(I);
}

void PDP11FrameLowering::processFunctionBeforeFrameFinalized(
    MachineFunction &MF, RegScavenger *) const {
  // Create a frame entry for the FP register that must be saved.
  if (hasFP(MF)) {
    int FrameIdx = MF.getFrameInfo().CreateFixedObject(2, -4, true);
    (void)FrameIdx;
    assert(FrameIdx == MF.getFrameInfo().getObjectIndexBegin() &&
           "Slot for FP register must be last in order to be found!");
  }
}
