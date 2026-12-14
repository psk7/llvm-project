//===-- PDP11ISelLowering.h - DAG Lowering интерфейс PDP-11 ------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// TargetLowering цели PDP-11 (PDP11.md §7). Этап E2.3 — МИНИМАЛЬНЫЙ
// вариант (создан раньше плана E2.4: ExpandIRInstsPass разыменовывает
// getTargetLowering() ещё ДО селекции на любой функции — без него
// критерий E2.3 «ret → rts PC» недостижим; см. журнал PDP11.md §20):
//   * регистровый класс i16 — GR16Alloc (§7.4);
//   * i1/i8 → Promote к i16 (действие по умолчанию для внеклассовых
//     типов), i32/i64 → Expand (по умолчанию; Custom с диагностикой —
//     E2.4, §7.4);
//   * формальные аргументы/возврат — только минимальные пути §7.2
//     (единственный аргумент i16 в R0; возврат void / одиночного i16
//     в R0), остальное — честный fatal с указанием этапа-владельца;
//   * LowerCall — fatal (вызовы — E2.6).
// Полная легализация (константы, load/store, GlobalAddress→Wrapper) —
// этап E2.4 (PDP11-STATE.md §4).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H
#define LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H

#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/TargetLowering.h"

namespace llvm {

class PDP11Subtarget;

class PDP11TargetLowering : public TargetLowering {
public:
  explicit PDP11TargetLowering(const TargetMachine &TM,
                               const PDP11Subtarget &STI);

  /// Вход в функцию: минимальный путь §7.2 (одиночный i16 в R0);
  /// остальное — fatal (CC-таблицы §7.2 — этап E2.6).
  SDValue
  LowerFormalArguments(SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
                       const SmallVectorImpl<ISD::InputArg> &Ins,
                       const SDLoc &dl, SelectionDAG &DAG,
                       SmallVectorImpl<SDValue> &InVals) const override;

  /// Вызовы — этап E2.6 (JSR, CallingConv.td).
  SDValue LowerCall(TargetLowering::CallLoweringInfo &CLI,
                    SmallVectorImpl<SDValue> &InVals) const override;

  /// Возврат: void — цепочка; одиночный i16 — CopyToReg в R0 (§7.2);
  /// остальное — fatal (RetCC/составные — этап E2.6).
  SDValue
  LowerReturn(SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
              const SmallVectorImpl<ISD::OutputArg> &Outs,
              const SmallVectorImpl<SDValue> &OutVals, const SDLoc &dl,
              SelectionDAG &DAG) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H
