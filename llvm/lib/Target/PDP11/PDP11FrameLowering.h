//===-- PDP11FrameLowering.h - кадр стека PDP-11 -----------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Кадр стека PDP-11 (PDP11.md §7.3, этап E2.2 — ОБОЛОЧКА):
//
//   ... входные стековые аргументы ...        <- 2(SP при входе)
//   адрес возврата                             <- 0(SP при входе)
//   [R5 старый, если FP]                       <- FP указывает сюда
//   сохранённые callee-saved (MOV Rn,-(SP))
//   локальные переменные / spill
//   область исходящих аргументов (reserved call frame, Фаза 1)
// SP ->
//
// Оболочка E2.2 существует по требованию сгенерированного кода:
// PDP11GenRegisterInfo.inc (GET_REGINFO_TARGET_DESC) содержит
// static_cast<const PDP11FrameLowering*>(...) — «devirtualized» хелпер
// LLVM 23, требующий ПОЛНЫЙ тип в единственном TU, включающем секцию;
// кроме того, PEI разыменовывает getFrameLowering() на любой функции.
// Здесь: параметры кадра (§7.3), правило hasFP и hasReservedCallFrame
// (Фаза 1). Полный пролог/эпилог (сохранение CSR, SUB #n,SP, CFI) —
// этап E2.6 по плану (PDP11-STATE.md §4); до этого emitPrologue/
// emitEpilogue поддерживают ТОЛЬКО пустой кадр (см. .cpp).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H
#define LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H

#include "llvm/CodeGen/TargetFrameLowering.h"

namespace llvm {

class MachineBasicBlock;
class MachineFunction;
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

  /// Каркас E2.2: пустой кадр (нет CSR,StackSize==0, без FP) проходит
  /// насквозь; всё остальное — честный отказ до этапа E2.6 (см. .cpp).
  void emitPrologue(MachineFunction &MF, MachineBasicBlock &MBB) const override;
  void emitEpilogue(MachineFunction &MF, MachineBasicBlock &MBB) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11FRAMELOWERING_H
