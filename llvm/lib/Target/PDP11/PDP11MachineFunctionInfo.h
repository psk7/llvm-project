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

#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/SelectionDAGNodes.h"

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

  /// (E3.9b) Порядок «обращение к SP ↔ libcall чистого узла» ТЕКУЩЕГО
  /// базового блока (PDP11TargetLowering::LowerCall, LowerDYNAMIC_STACKALLOC;
  /// мискомпиляция «VLA + кадры вызовов», -O1+):
  ///   * SPChains — цепочки сниженных обращений к SP (динамическая alloca,
  ///     llvm.stacksave/stackrestore) В ПОРЯДКЕ СНИЖЕНИЯ, т.е. от поздних
  ///     к ранним по IR (легализатор обходит узлы в обратном порядке
  ///     создания);
  ///   * SPCopies — все их узлы CopyToReg/CopyFromReg регистра SP;
  ///   * LibcallEnds — узлы callseq_end libcall'ов чистых узлов блока;
  ///   * LibcallNode — узел, для которого LowerOperation строит libcall
  ///     прямо сейчас (0 — libcall строит общий код).
  /// Узлы живут, пока жив SelectionDAG блока: PDP11DAGToDAGISel::
  /// PreprocessISelDAG всё стирает до построения следующего блока — вне
  /// ISel читать нельзя.
  SmallVector<SDValue, 8> SPChains;
  SmallVector<SDNode *, 8> SPCopies;
  SmallVector<SDNode *, 8> LibcallEnds;
  SDNode *LibcallNode = nullptr;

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

  /// (E3.9b) Состояние порядка «обращение к SP ↔ libcall» текущего блока
  /// (см. поля ниже); reset — в начале выбора следующего блока
  /// (PDP11DAGToDAGISel::PreprocessISelDAG).
  void resetSPChain() {
    SPChains.clear();
    SPCopies.clear();
    LibcallEnds.clear();
    LibcallNode = nullptr;
  }
  /// Запомнить сниженное обращение к SP: Chain — его цепочка (после
  /// записи/чтения SP), CopyA/CopyB — его узлы чтения и записи SP.
  void addSPAccess(SDValue Chain, SDNode *CopyA, SDNode *CopyB = nullptr) {
    SPChains.push_back(Chain);
    SPCopies.push_back(CopyA);
    if (CopyB)
      SPCopies.push_back(CopyB);
  }
  ArrayRef<SDValue> spChains() const { return SPChains; }
  ArrayRef<SDNode *> spCopies() const { return SPCopies; }
  ArrayRef<SDNode *> libcallEnds() const { return LibcallEnds; }
  void addLibcallEnd(SDNode *End) { LibcallEnds.push_back(End); }
  SDNode *getLibcallNode() const { return LibcallNode; }
  void setLibcallNode(SDNode *N) { LibcallNode = N; }
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11MACHINEFUNCTIONINFO_H
