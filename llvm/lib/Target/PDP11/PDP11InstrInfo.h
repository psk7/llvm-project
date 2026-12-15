//===-- PDP11InstrInfo.h - инструкции PDP-11 (CodeGen) -----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этапы E2.2–E2.6, PDP11.md
// §6.2/§12): размер инструкции (§6.2 — каноническая формула + CodeGen-
// формы, включая CALL и SP-формы кадра), анализ/вставка/удаление ветвей
// (BR_cg/Bcc_cg + канонические), интерфейс BranchRelaxation (E2.5).
// copyPhysReg — через MOV_rr (E2.3; источник может быть SP — E2.6) и
// MOV_rsp («mov Rn,SP»); спилы в стек — MOV_mr/rm по X(SP) (E2.4).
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

  //--- Интерфейс штатного BranchRelaxation (§12, этап E2.5).
  /// Диапазон ветви (§1.3): Bcc/BR — смещение 8 бит СО ЗНАКОМ в словах
  /// от PC+2: цель = ветвь + 2 + 2×offset, offset ∈ [−128, +127] →
  /// дистанция BrOffset (от НАЧАЛА ветви до цели) ∈ [−254, +256].
  /// JMP — любой (rel 67, слово со знаком); SOB (E3) — назад ≤126,
  /// вне диапазона — релаксация DEC+BNE (§12).
  bool isBranchOffsetInRange(unsigned BranchOpc,
                             int64_t BrOffset) const override;

  /// Цель ветви: операнд 0 (BR_cg/Bcc_cg/JMP_cg, канонические BR/Bcc),
  /// операнд 1 (SOB — регистр-счётчик первый).
  MachineBasicBlock *getBranchDestBlock(const MachineInstr &MI) const override;

  /// Дальняя безусловная ветвь (fixupUnconditionalBranch): JMP_cg на
  /// метку NewDestBB (§12: режим 67 rel; RestoreBB не используется —
  /// регистры не нужны, блок стирается проходом).
  void insertIndirectBranch(MachineBasicBlock &MBB,
                            MachineBasicBlock &NewDestBB,
                            MachineBasicBlock &RestoreBB, const DebugLoc &DL,
                            int64_t BrOffset,
                            RegScavenger *RS) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H
