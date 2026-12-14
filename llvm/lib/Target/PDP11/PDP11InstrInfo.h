//===-- PDP11InstrInfo.h - инструкции PDP-11 (CodeGen) -----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этапы E2.2–E2.3, PDP11.md
// §6.2/§12): размер инструкции (§6.2 — каноническая формула + CodeGen-
// формы), анализ/вставка/удаление ветвей (BR_cg/Bcc_cg + канонические),
// интерфейс BranchRelaxation (включение — E2.5). copyPhysReg — через
// MOV_rr (E2.3); спилы в стек — честный отказ до MOV_mr/rm (E2.4,
// см. .cpp).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H

#include "PDP11RegisterInfo.h"
#include "llvm/CodeGen/TargetInstrInfo.h"

#define GET_INSTRINFO_HEADER
#include "PDP11GenInstrInfo.inc"

namespace llvm {

class PDP11Subtarget;

class PDP11InstrInfo : public PDP11GenInstrInfo {
  const PDP11RegisterInfo RI;
  virtual void anchor();

public:
  explicit PDP11InstrInfo(const PDP11Subtarget &STI);

  /// TargetInstrInfo — надмножество регистровой информации.
  const PDP11RegisterInfo &getRegisterInfo() const { return RI; }

  void copyPhysReg(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
                   const DebugLoc &DL, Register DestReg, Register SrcReg,
                   bool KillSrc, bool RenamableDest = false,
                   bool RenamableSrc = false) const override;

  void storeRegToStackSlot(
      MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
      bool isKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg,
      MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;
  void loadRegFromStackSlot(
      MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
      int FrameIdx, const TargetRegisterClass *RC, Register VReg,
      unsigned SubReg = 0,
      MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;

  /// §6.2: 2 + 2×(число «общих операндов» с доп. словом).
  unsigned getInstSizeInBytes(const MachineInstr &MI) const override;

  //--- Ветви (§12). Условие Bcc кодируется ОПКОДОМ команды (BEQ/BNE/…),
  // поэтому Cond = {imm опкод}; для SOB — {imm SOB, reg счётчика}.
  bool
  reverseBranchCondition(SmallVectorImpl<MachineOperand> &Cond) const override;
  bool analyzeBranch(MachineBasicBlock &MBB, MachineBasicBlock *&TBB,
                     MachineBasicBlock *&FBB,
                     SmallVectorImpl<MachineOperand> &Cond,
                     bool AllowModify) const override;

  unsigned removeBranch(MachineBasicBlock &MBB,
                        int *BytesRemoved = nullptr) const override;
  unsigned insertBranch(MachineBasicBlock &MBB, MachineBasicBlock *TBB,
                        MachineBasicBlock *FBB, ArrayRef<MachineOperand> Cond,
                        const DebugLoc &DL,
                        int *BytesAdded = nullptr) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H
