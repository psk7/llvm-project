//===-- PDP11ISelLowering.cpp - DAG Lowering PDP-11 -----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Минимальный TargetLowering PDP-11 (этап E2.3, PDP11.md §7; см. комментарий
// к PDP11ISelLowering.h о причинах создания раньше плана E2.4). Наборы
// действий легализации (Custom-диагностики i32/i64, load/store, константы,
// GlobalAddress → PDP11ISD::Wrapper) — E2.4; ветвления (BR_CC) — E2.5;
// вызовы и полные CC — E2.6.
//
//===----------------------------------------------------------------------===//

#include "PDP11ISelLowering.h"
#include "PDP11SelectionDAGInfo.h" // GET_SDNODE_ENUM: PDP11ISD::RET_GLUE
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/Support/ErrorHandling.h"

// Регистры PDP11 (PDP11::R0..R7): GET_REGINFO_HEADER (объявления классов)
// приходит через PDP11Subtarget.h → PDP11InstrInfo.h → PDP11RegisterInfo.h;
// здесь нужна только enum-секция.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

using namespace llvm;

#define DEBUG_TYPE "pdp11-lower"

PDP11TargetLowering::PDP11TargetLowering(const TargetMachine &TM,
                                         const PDP11Subtarget &STI)
    : TargetLowering(TM, STI) {
  // Единственный легальный тип — i16 (§7.4), класс аллокации — GR16Alloc
  // (R0..R5; SP/PC/PSW зарезервированы, PDP11RegisterInfo).
  addRegisterClass(MVT::i16, &PDP11::GR16AllocRegClass);

  // Производные свойства по классам (спилы/пересечения).
  computeRegisterProperties(STI.getRegisterInfo());

  // SP (R6): asm-алиас не создаёт C++-имени — только PDP11::R6.
  setStackPointerRegisterToSaveRestore(PDP11::R6);

  // Выравнивание функций: инструкции полуслововыровнены (слова 16 бит).
  setMinFunctionAlignment(Align(2));

  // Действия легализации на E2.3 — ПО УМОЛЧАНИЮ и покрывают рамки §7.4:
  //   i1/i8 вне классов → Promote к i16; i32/i64 → Expand (разбиение на
  //   i16); load/store i16 → Legal. Целевые отклонения:
  //     * ADD/SUB/CMP i32/i64 — Custom с диагностикой «до E3» (E2.4, §7.4);
  //     * and/or/xor — селекция через BIC/BIS/COM (E2.4);
  //     * сдвиги (§8) — E3; BR_CC/SETCC (§12/§7.6) — E2.5;
  //     * атомики (§7.4) — E4.
}

SDValue PDP11TargetLowering::LowerFormalArguments(
    SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &dl,
    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const {
  // Минимальный путь §7.2 (без PDP11CallingConv.td — он этап E2.6):
  // без аргументов — вход готов; единственный i16-аргумент (ValNo 0,
  // не vararg, не split/byval) — в R0. Всё прочее — стек/составные/
  // vararg — требует CC-таблиц и load-селекции (E2.4/E2.6) — честный
  // отказ, чтобы не давать молча пустые тела.
  if (Ins.empty())
    return Chain;

  if (Ins.size() == 1 && !isVarArg && !Ins[0].Flags.isByVal() &&
      Ins[0].VT == MVT::i16 && CallConv == CallingConv::C) {
    // Аргумент уже в R0 на входе (§7.2): объявляем live-in и даём
    // селекции виртуальный регистр (MSP430-канон LowerCCCArguments;
    // иначе MachineVerifier «Using an undefined physical register»).
    MachineFunction &MF = DAG.getMachineFunction();
    MachineRegisterInfo &MRI = MF.getRegInfo();
    Register VReg = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
    MRI.addLiveIn(PDP11::R0, VReg);
    InVals.push_back(DAG.getCopyFromReg(Chain, dl, VReg, MVT::i16));
    return Chain;
  }

  report_fatal_error(
      "PDP11: формальные аргументы сверх минимального §7.2 (одиночный "
      "i16 в R0) будут поддержаны на этапе E2.6 (PDP11CallingConv.td); "
      "см. PDP11-STATE.md §4");
}

SDValue PDP11TargetLowering::LowerCall(TargetLowering::CallLoweringInfo &CLI,
                                        SmallVectorImpl<SDValue> &InVals) const {
  // Вызовы: JSR/эпилоги/CC — этап E2.6 (PDP11.md §7.2/§7.3).
  report_fatal_error("PDP11: вызовы будут реализованы на этапе E2.6 "
                     "(JSR + PDP11CallingConv.td, план PDP11-STATE.md §4)");
}

SDValue PDP11TargetLowering::LowerReturn(
    SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
    const SmallVectorImpl<ISD::OutputArg> &Outs,
    const SmallVectorImpl<SDValue> &OutVals, const SDLoc &dl,
    SelectionDAG &DAG) const {
  // Возврат по §7.2: void — просто цепочка; одиночный i16 — CopyToReg R0
  // (RetCC_PDP11: младшее слово в R0). Составные результаты (i32/i64 —
  // R0..R3, §7.2) и стековые возвраты — E2.6 с CC-таблицами.
  SmallVector<SDValue, 4> RetOps(1, Chain);
  SDValue Glue;

  if (Outs.empty()) {
    return DAG.getNode(PDP11ISD::RET_GLUE, dl, MVT::Other, RetOps);
  }

  if (Outs.size() == 1 && !isVarArg && Outs[0].VT == MVT::i16 &&
      CallConv == CallingConv::C) {
    Chain = DAG.getCopyToReg(Chain, dl, PDP11::R0, OutVals[0], Glue);
    Glue = Chain.getValue(1);
    // Регистр результата — вариадик-операнд узла: на MachineInstr он
    // станет неявным use R0 (MSP430-канон RET_GLUE).
    RetOps.push_back(DAG.getRegister(PDP11::R0, MVT::i16));
    RetOps[0] = Chain;
    RetOps.push_back(Glue);
    return DAG.getNode(PDP11ISD::RET_GLUE, dl, MVT::Other, RetOps);
  }

  report_fatal_error(
      "PDP11: возвраты сверх минимального §7.2 (void / одиночный i16 в R0) "
      "будут поддержаны на этапе E2.6 (RetCC_PDP11, план PDP11-STATE.md §4)");
}
