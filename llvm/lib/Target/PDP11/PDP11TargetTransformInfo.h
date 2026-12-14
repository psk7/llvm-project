//===-- PDP11TargetTransformInfo.h - TTI для PDP-11 --------------*- C++ -*-==//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Минимальная реализация TargetTransformInfo цели PDP-11 (этап E2.1):
// без собственных хуков — наследование готового BasicTTIImpl. Целевые
// хуки (getPreferredAddressingMode, стоимости режимов адресации —
// PDP11.md §4) добавляются позже, когда появятся Subtarget-зависимые
// данные (машинный слой E2.2+, TargetLowering E2.4): BasicTTIImplBase
// требует getST()/getTLI(), которые на E2.1 ещё нечем заполнять.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11TARGETTRANSFORMINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11TARGETTRANSFORMINFO_H

#include "llvm/CodeGen/BasicTTIImpl.h"
#include "llvm/IR/Function.h"

namespace llvm {

class TargetMachine;

/// TTI PDP-11: каркас от BasicTTIImpl (см. комментарий к файлу).
class PDP11TTIImpl final : public BasicTTIImpl {
public:
  /// Конструктор вынесен в .cpp: BasicTTIImpl (LLVM_ABI) живёт в LLVM-CodeGen,
  /// PDP11TTIImpl используется только внутри LLVMPDP11CodeGen (создаётся в
  /// PDP11TargetMachine::getTargetTransformInfo).
  explicit PDP11TTIImpl(const TargetMachine *TM, const Function &F);
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11TARGETTRANSFORMINFO_H
