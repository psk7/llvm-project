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
// ещё ДО селекции на любой функции), наполнен на E2.4/E2.5/E2.6:
//   * регистровый класс i16 — GR16Alloc (§7.4);
//   * i1/i8 → Promote к i16 (действие по умолчанию), i32/i64 →
//     Custom-диагностики «до E3» (§7.4: цепочки ADC/пословные CMP);
//   * bool — 0/1 (§7.6, ZeroOrOneBooleanContent);
//   * адреса — PDP11ISD::Wrapper (§7.4, паттерны MOV_ir «#sym» +
//     SelectAddr в режимы 37/6);
//   * load/store i16 — паттерны MOV_rm/mr/im + спиллы MOV_mr/rm.
//   * ветвления (E2.5, §12/§7.6): BRCOND → Expand (генерик строит
//     BR_CC из setcc), BR_CC i16 → Custom → EmitCMP (флаги CMP +
//     TargetCC=опкод Bcc_cg) + PDP11ISD::BR_CC; SETCC вне ветвления
//     и SELECT_CC → Custom → PDP11ISD::SELECT_CC → псевдо SELECT_cg
//     (ромб — EmitInstrWithCustomInserter); SELECT i16 → Expand.
//   * вызовы/возвраты/кадр (E2.6, §7.2/§7.3): CC-таблицы
//     PDP11CallingConv.td (CC_PDP11/RetCC_PDP11); LowerFormalArguments —
//     первый i16-аргумент в R0 (не vararg, не split/byval), остальное —
//     стек 2(SP),4(SP)…; LowerCall — CALLSEQ + запись аргументов в область
//     исходящих + PDP11ISD::CALL («JSR PC,f»; маска callee-saved — по типу
//     результата вызываемого); LowerReturn — RetCC → R0..R3, sret-указатель
//     возвращается в R0; хвостовые вызовы/varargs — E5.
//   * FRAMEADDR/RETURNADDR(depth 0)/STACKSAVE/STACKRESTORE/
//     DYNAMIC_STACKALLOC — Custom (§7.3, §7.4): кадр с FP (R5);
//   * libcall'ы функций памяти — memcpy/memmove/memset (RuntimeLibcalls.td,
//     §11); libcall без описанной реализации — честный отказ (E2.7);
//   * сужение загрузки до байта запрещено — shouldReduceLoadWidth (E2.7):
//     байтовых команд нет (E3), стековый i8/i1-аргумент читается словом.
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

  /// Custom-легализация (§7.4, этапы E2.4/E2.5/E2.6):
  ///   * GlobalAddress/ExternalSymbol/BlockAddress — продюсеры
  ///     PDP11ISD::Wrapper (материал «#sym» — MOV_ir; сворачивание в
  ///     режимы адресации — SelectAddr);
  ///   * BR_CC/SETCC/SELECT_CC i16 — сравнения (E2.5): EmitCMP →
  ///     PDP11ISD::CMP + TargetCC, ветви/селект — целевые узлы;
  ///   * ADD/SUB/SETCC/BR_CC i32/i64 — фатальная диагностика «до E3»:
  ///     генерик-расщепление даёт нецелевые цепочки (SETCC/zext вместо
  ///     ADC/SBC §7.4; select_cc-деревья вместо пословных CMP);
  ///   * FRAMEADDR/RETURNADDR/STACKSAVE/STACKRESTORE/DYNAMIC_STACKALLOC
  ///     (E2.6) — кадровые узлы; VASTART — честный отказ (varargs — E5).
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

  /// Кадровые узлы (E2.6, §7.3/§7.4): FRAMEADDR — копия FP/SP;
  /// RETURNADDR — только depth 0 (адрес возврата — слово в кадре);
  /// STACKSAVE/STACKRESTORE — SP; DYNAMIC_STACKALLOC — «SP − size» с
  /// выравниванием (VLA: функция получает FP, hasFP по hasVarSizedObjects).
  SDValue LowerFRAMEADDR(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerRETURNADDR(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerSTACKSAVE(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerSTACKRESTORE(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerDYNAMIC_STACKALLOC(SDValue Op, SelectionDAG &DAG) const;

  /// SELECT_cg → ромб CFG (MSP430-канон Select16): B<cc> → блок
  /// «истина», fallthrough — «ложь», слияние PHI. Вызывается
  /// FinalizeISel сразу после ISel (до RA — vreg/PHI допустимы).
  MachineBasicBlock *EmitInstrWithCustomInserter(MachineInstr &MI,
                                                 MachineBasicBlock *BB) const override;

  /// Вход в функцию (E2.6, §7.2): CC_PDP11 — первый i16-аргумент (ValNo 0,
  /// не vararg, не split, не byval) в R0, остальные — слова стека
  /// 2(SP), 4(SP)…; byval — адрес копии в кадре; sret-указатель — в R0,
  /// копия запоминается для возврата.
  SDValue
  LowerFormalArguments(SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
                       const SmallVectorImpl<ISD::InputArg> &Ins,
                       const SDLoc &dl, SelectionDAG &DAG,
                       SmallVectorImpl<SDValue> &InVals) const override;
  SDValue
  LowerCCCArguments(SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
                    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &dl,
                    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const;

  /// Вызов (E2.6, §7.2/§7.3): CALLSEQ_START/END (Фаза 1 — hasReservedCallFrame:
  /// область исходящих аргументов резервируется в прологе), аргументы —
  /// CopyToReg R0 / store в область исходящих; хвостовые вызовы — E5
  /// (isTailCall сбрасывается); musttail без выполнения — честный отказ
  /// самой цели (общая диагностика в LLVM 23 удалена).
  /// Libcall (внешний символ без имени — реализация не описана в
  /// RuntimeLibcalls.td) — честный отказ вместо разыменования nullptr.
  SDValue LowerCall(TargetLowering::CallLoweringInfo &CLI,
                    SmallVectorImpl<SDValue> &InVals) const override;

  /// Возврат: RetCC_PDP11 (R0..R3 от младшего слова); void — только RTS;
  /// sret-указатель возвращается в R0 (канон MSP430).
  SDValue
  LowerReturn(SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
              const SmallVectorImpl<ISD::OutputArg> &Outs,
              const SmallVectorImpl<SDValue> &OutVals, const SDLoc &dl,
              SelectionDAG &DAG) const override;

  /// Возвратимые только в регистрах (RetCC): всё, что не помещается в
  /// R0..R3, общий код демотирует к sret (§7.2: > 8 байт — через память).
  bool CanLowerReturn(CallingConv::ID CallConv, MachineFunction &MF,
                      bool IsVarArg, const SmallVectorImpl<ISD::OutputArg> &Outs,
                      LLVMContext &Context, const Type *RetTy) const override;

  /// Сужение загрузки до байта (i1/i8) запрещено (E2.7): байтовых
  /// загрузок нет (байтовые операции — этап E3, §7.5), и суженная
  /// «load i8» после легализации остаётся anyext-загрузкой байта →
  /// «Cannot select». Проверка легальности сужения у DAGCombiner
  /// выполняется только после легализации, а до неё «trunc (load i16)»
  /// стекового i8/i1-аргумента (слово локации → усечение) сужается.
  bool shouldReduceLoadWidth(
      SDNode *Load, ISD::LoadExtType ExtTy, EVT NewVT,
      std::optional<unsigned> ByteOffset = std::nullopt) const override;

private:
  /// Результат вызова: RetCC → CopyFromReg R0.. (канон MSP430 LowerCallResult).
  SDValue LowerCallResult(SDValue Chain, SDValue InGlue,
                          CallingConv::ID CallConv, bool isVarArg,
                          const SmallVectorImpl<ISD::InputArg> &Ins,
                          const SDLoc &dl, SelectionDAG &DAG,
                          SmallVectorImpl<SDValue> &InVals) const;

  /// Слот адреса возврата в кадре (RETURNADDR depth 0, §7.4): слово, на
  /// которое указывает SP при входе.
  SDValue getReturnAddressFrameIndex(SelectionDAG &DAG) const;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H
