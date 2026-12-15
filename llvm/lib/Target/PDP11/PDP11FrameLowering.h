//===-- PDP11FrameLowering.h - кадр стека PDP-11 -----------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Кадр стека PDP-11 (PDP11.md §7.3; этап E2.6 — полный пролог/эпилог,
// каркас — E2.2/E2.4). Раскладка (адреса растут вверх):
//
//    ... входные стековые аргументы ...        <- 2(SP при входе)
//    адрес возврата                             <- 0(SP при входе) = CFA
//    [R5 старый, если FP]                       <- FP (R5) указывает сюда
//    сохранённые callee-saved (push «MOV Rn,-(SP)»)
//    локальные переменные / spill
//    область исходящих аргументов (reserved call frame, Фаза 1)
// SP ->
//
//   * FP нет по умолчанию: кадр адресуется X(SP) (eliminateFrameIndex
//     учитывает SPAdj); R5 = FP только при VLA/динамической alloca или
//     frame-pointer=all (hasFPImpl).
//   * callee-saved — PUSH/POP-формой (spill/restoreCalleeSavedRegisters):
//     слоты кадра для них PEI выделяет (они участвуют в StackSize), но
//     код их не адресует.
//   * CFI (§7.3): .cfi_def_cfa SP,2 — начальное правило CIE
//     (PDP11MCAsmInfo); пролог/эпилог ведут .cfi_def_cfa_offset и
//     .cfi_offset/.cfi_restore для сохранённых регистров, с FP —
//     .cfi_def_cfa_register R5.
//   * Исходящие аргументы — Фаза 1: hasReservedCallFrame, область
//     резервируется в прологе, ADJCALLSTACK* стирает PEI. При VLA кадр
//     вызова не резервируется — eliminateCallFramePseudoInstr раскрывает
//     ADJCALLSTACKDOWN/UP в SUB/ADD #n,SP (стек чистит вызывающий, §0 п.12).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H
#define LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H

#include "llvm/CodeGen/TargetFrameLowering.h"

namespace llvm {

class MachineBasicBlock;
class MachineFunction;
class MCCFIInstruction;
class PDP11Subtarget;

class PDP11FrameLowering : public TargetFrameLowering {
protected:
  /// R5 = FP только при динамических объектах кадра (VLA/alloca) или
  /// явном запрете устранения FP (§7.3); как у MSP430.
  bool hasFPImpl(const MachineFunction &MF) const override;

public:
  explicit PDP11FrameLowering(const PDP11Subtarget &STI);

  /// Фаза 1 (§7.3): область исходящих аргументов выделяется в прологе
  /// (фиксированные смещения X(SP)), если нет динамических объектов.
  bool hasReservedCallFrame(const MachineFunction &MF) const override;

  /// Пролог/эпилог (E2.6): PUSH-форма CSR, FP=R5, SUB #n,SP (n=2 —
  /// TST -(SP)), CFI; naked (§7.9) — пустые.
  void emitPrologue(MachineFunction &MF, MachineBasicBlock &MBB) const override;
  void emitEpilogue(MachineFunction &MF, MachineBasicBlock &MBB) const override;

  /// Слот FP в раскладке PEI (fixed object сразу под адресом возврата),
  /// если функция с FP.
  void processFunctionBeforeFrameFinalized(MachineFunction &MF,
                                           RegScavenger *RS = nullptr) const override;

  /// CSR — «MOV Rn,-(SP)» / «MOV (SP)+,Rn» (§7.3), а не слоты кадра.
  bool spillCalleeSavedRegisters(MachineBasicBlock &MBB,
                                 MachineBasicBlock::iterator MI,
                                 ArrayRef<CalleeSavedInfo> CSI,
                                 const TargetRegisterInfo *TRI) const override;
  bool
  restoreCalleeSavedRegisters(MachineBasicBlock &MBB,
                              MachineBasicBlock::iterator MI,
                              MutableArrayRef<CalleeSavedInfo> CSI,
                              const TargetRegisterInfo *TRI) const override;

  /// ADJCALLSTACKDOWN/UP: при reserved call frame стираются; иначе
  /// (VLA) раскрываются в SUB/ADD #amt,SP.
  MachineBasicBlock::iterator
  eliminateCallFramePseudoInstr(MachineFunction &MF, MachineBasicBlock &MBB,
                                MachineBasicBlock::iterator I) const override;

  /// Завести CFI-инструкцию в MachineFunction и вставить MachineInstr
  /// CFI_INSTRUCTION (флаг — FrameSetup/FrameDestroy, чтобы пролог/
  /// эпилог распознавали свои CFI).
  void BuildCFI(MachineBasicBlock &MBB, MachineBasicBlock::iterator MBBI,
                const DebugLoc &DL, const MCCFIInstruction &CFIInst,
                MachineInstr::MIFlag Flag = MachineInstr::NoFlags) const;

  /// .cfi_offset (пролог) / .cfi_restore (эпилог) для callee-saved.
  void emitCalleeSavedFrameMoves(MachineBasicBlock &MBB,
                                 MachineBasicBlock::iterator MBBI,
                                 const DebugLoc &DL, bool IsPrologue) const;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H
