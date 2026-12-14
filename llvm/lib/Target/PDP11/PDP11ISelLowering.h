//===-- PDP11ISelLowering.h - DAG Lowering интерфейс PDP-11 ------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// TargetLowering цели PDP-11 (PDP11.md §7). Каркас создан на E2.3
// (раньше плана: ExpandIRInstsPass разыменовывает getTargetLowering()
// ещё ДО селекции на любой функции), наполнен на E2.4/E2.5:
//   * регистровый класс i16 — GR16Alloc (§7.4);
//   * i1/i8 → Promote к i16 (действие по умолчанию), i32/i64 →
//     Custom-диагностики «до E3» (§7.4: цепочки ADC/пословные CMP);
//   * bool — 0/1 (§7.6, ZeroOrOneBooleanContent);
//   * адреса — PDP11ISD::Wrapper (§7.4, паттерны MOV_ir «#sym» +
//     SelectAddr в режимы 37/6);
//   * load/store i16 — паттерны MOV_rm/mr/im + спилы MOV_mr/rm.
//   * ветвления (E2.5, §12/§7.6): BRCOND → Expand (генерик строит
//     BR_CC из setcc), BR_CC i16 → Custom → EmitCMP (флаги CMP +
//     TargetCC=опкод Bcc_cg) + PDP11ISD::BR_CC; SETCC вне ветвления
//     и SELECT_CC → Custom → PDP11ISD::SELECT_CC → псевдо SELECT_cg
//     (ромб — EmitInstrWithCustomInserter); SELECT i16 → Expand.
//   * формальные аргументы/возврат — только минимальные пути §7.2
//     (единственный аргумент i16 в R0; возврат void / одиночного i16
//     в R0), остальное — честный fatal с указанием этапа-владельца;
//   * LowerCall — fatal (вызовы — E2.6).
// Полные CC-таблицы/вызовы — E2.6 (план PDP11-STATE.md §4).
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

  /// Custom-легализация (§7.4, этапы E2.4/E2.5):
  ///   * GlobalAddress/ExternalSymbol/BlockAddress — продюсеры
  ///     PDP11ISD::Wrapper (материал «#sym» — MOV_ir; сворачивание в
  ///     режимы адресации — SelectAddr);
  ///   * BR_CC/SETCC/SELECT_CC i16 — сравнения (E2.5): EmitCMP →
  ///     PDP11ISD::CMP + TargetCC, ветви/селект — целевые узлы;
  ///   * ADD/SUB/SETCC/BR_CC i32/i64 — фатальная диагностика «до E3»:
  ///     генерик-расщепление даёт нецелевые цепочки (SETCC/zext вместо
  ///     ADC/SBC §7.4; select_cc-деревья вместо пословных CMP).
  /// Незарегистрированные узлы → пустой результат (генерик, канон
  /// MSP430).
  SDValue LowerOperation(SDValue Op, SelectionDAG &DAG) const override;
  void ReplaceNodeResults(SDNode *N, SmallVectorImpl<SDValue> &Results,
                          SelectionDAG &DAG) const override;

  SDValue LowerGlobalAddress(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerExternalSymbol(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerBlockAddress(SDValue Op, SelectionDAG &DAG) const;

  /// Ветвления/сравнения (E2.5, §12/§7.6): EmitCMP ставит флаги
  /// (PDP11ISD::CMP, src−dst) и возвращает TargetCC — опкод Bcc_cg
  /// (конвенция Cond[0]); BR_CC — ветвь, SELECT_CC — материализация
  /// setcc (1/0) и select.
  SDValue LowerBR_CC(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerSETCC(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerSELECT_CC(SDValue Op, SelectionDAG &DAG) const;

  /// SELECT_cg → ромб CFG (MSP430-канон Select16): B<cc> → блок
  /// «истина», fallthrough — «ложь», слияние PHI. Вызывается
  /// FinalizeISel сразу после ISel (до RA — vreg/PHI допустимы).
  MachineBasicBlock *EmitInstrWithCustomInserter(MachineInstr &MI,
                                                 MachineBasicBlock *BB) const override;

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
