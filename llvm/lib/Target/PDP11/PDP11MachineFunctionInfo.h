//===-- PDP11MachineFunctionInfo.h - PDP-11 machine function info -*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Функция-специфичная информация PDP-11 (канон MSP430MachineFunctionInfo;
// этап E2.6 — вызовы/возвраты/кадр, PDP11.md §7.2/§7.3).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11MACHINEFUNCTIONINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11MACHINEFUNCTIONINFO_H

#include "llvm/CodeGen/MachineFunction.h"

namespace llvm {

/// PDP11MachineFunctionInfo — хранит информацию, которую SelectionDAG
/// (ISelLowering) должна передать машинному уровню (FrameLowering) после
/// регаллокации: адреса FrameIndex известны только после PEI.
class PDP11MachineFunctionInfo : public MachineFunctionInfo {
  virtual void anchor();

  /// Размер области сохранённых callee-saved регистров в кадре (байты):
  /// PUSH-форма сохранения (spillCalleeSavedRegisters, §7.3) не обращается
  /// к слотам кадра, поэтому FrameLowering вычисляет «SUB #n,SP» пролога как
  /// StackSize − CalleeSavedFrameSize.
  unsigned CalleeSavedFrameSize = 0;

  /// Виртуальный регистр указателя sret (возврат структуры через память,
  /// §7.2): первый аргумент приходит в R0; LowerReturn возвращает его
  /// обратно в R0 (канон MSP430).
  Register SRetReturnReg;

  /// FrameIndex начала области vararg-аргументов (va_start). Заполняется в
  /// LowerFormalArguments; потребитель (VASTART) — этап E5 (§7.7).
  int VarArgsFrameIndex = 0;

public:
  PDP11MachineFunctionInfo() = default;

  PDP11MachineFunctionInfo(const Function &F, const TargetSubtargetInfo *STI)
      : CalleeSavedFrameSize(0), SRetReturnReg(), VarArgsFrameIndex(0) {}

  MachineFunctionInfo *
  clone(BumpPtrAllocator &Allocator, MachineFunction &DestMF,
        const DenseMap<MachineBasicBlock *, MachineBasicBlock *> &Src2DstMBB)
      const override;

  unsigned getCalleeSavedFrameSize() const { return CalleeSavedFrameSize; }
  void setCalleeSavedFrameSize(unsigned bytes) { CalleeSavedFrameSize = bytes; }

  Register getSRetReturnReg() const { return SRetReturnReg; }
  void setSRetReturnReg(Register Reg) { SRetReturnReg = Reg; }

  int getVarArgsFrameIndex() const { return VarArgsFrameIndex; }
  void setVarArgsFrameIndex(int Index) { VarArgsFrameIndex = Index; }
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11MACHINEFUNCTIONINFO_H
