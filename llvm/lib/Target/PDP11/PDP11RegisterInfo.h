//===-- PDP11RegisterInfo.h - регистры PDP-11 (CodeGen) ----------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetRegisterInfo для PDP-11 (этап E2.2, PDP11.md §5.2/§7.2):
// reserved-регистры (SP/PC/PSW, R5 при FP), callee-saved наборы по типу
// результата функции, исключение индексов кадра (SP-относительно, §7.3).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11REGISTERINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11REGISTERINFO_H

#include "llvm/CodeGen/TargetRegisterInfo.h"

#define GET_REGINFO_HEADER
#include "PDP11GenRegisterInfo.inc"

namespace llvm {

class MachineFunction;

class PDP11RegisterInfo : public PDP11GenRegisterInfo {
public:
  PDP11RegisterInfo();

  /// Callee-saved по типу РЕЗУЛЬТАТА функции (§7.2): CSR_PDP11_Ret16/
  /// Ret32/Ret64 из TD; регистры возвращаемого значения caller не
  /// сохраняет. CSR_PDP11_Intr (все R0..R5) — соглашение
  /// CallingConv::PDP11_INTR, этап E5.
  const MCPhysReg *getCalleeSavedRegs(const MachineFunction *MF) const override;

  /// Маска сохраняемых регистров для УЗЛА ВЫЗОВА (§7.2, E2.6): набор CSR
  /// выбирается по числу регистров результата ВЫЗЫВАЕМОЙ функции
  /// (0..1 → Ret16, 2 → Ret32, 3..4 → Ret64) — callee не сохраняет
  /// регистры, занятые её результатом. Дефолтная getCallPreservedMask
  /// смотрит на СВОЮ функцию и для вызовов с другим типом результата
  /// неверна; LowerCall прикрепляет к каждому вызову эту маску.
  const uint32_t *getCallPreservedMaskForRetRegs(unsigned NumRetRegs) const;

  /// Зарезервированы SP/PC/PSW (§5.2); R5 — если он FP (§7.3), вместе с
  /// содержащей его парой R4_R5 (суперрегистр зарезервированного
  /// резервируется тоже — иначе аллокатор GR32Pair мог бы разрушить FP).
  BitVector getReservedRegs(const MachineFunction &MF) const override;

  /// §7.3: кадр от SP (без FP по умолчанию), с учётом SPAdj
  /// (ADJCALLSTACKDOWN/UP между прологом и использованием) и адреса
  /// возврата в 0(SP при входе) (JSR PC,f). Полная проверка — E2.6.
  bool eliminateFrameIndex(MachineBasicBlock::iterator MI, int SPAdj,
                           unsigned FIOperandNum,
                           RegScavenger *RS = nullptr) const override;

  /// Отладочные запросы: R5 (FP) или SP.
  Register getFrameRegister(const MachineFunction &MF) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11REGISTERINFO_H
