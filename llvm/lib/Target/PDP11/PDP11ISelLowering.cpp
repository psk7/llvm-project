//===-- PDP11ISelLowering.cpp - DAG Lowering PDP-11 -----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// TargetLowering PDP-11 (PDP11.md §7): каркас E2.3 (см. комментарий в
// PDP11ISelLowering.h о создании раньше плана), наполнение E2.4 —
// действия легализации (bool §7.6, адреса-Wrapper §7.4, честные
// фатальные диагностики i32/i64 «до E3») и продюсеры Wrapper.
// Ветвления (E2.5, §12/§7.6): BR_CC/SETCC/SELECT_CC — EmitCMP +
// целевые узлы BR_CC/SELECT_CC; материализация setcc/select — ромб
// EmitInstrWithCustomInserter (SELECT_cg). Вызовы и полные CC — E2.6.
//
//===----------------------------------------------------------------------===//

#include "PDP11ISelLowering.h"
#include "PDP11SelectionDAGInfo.h" // GET_SDNODE_ENUM: PDP11ISD::* (в т.ч. CMP/BR_CC/SELECT_CC)
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/Support/ErrorHandling.h"

// Регистры PDP11 (PDP11::R0..R7): GET_REGINFO_HEADER (объявления классов)
// приходит через PDP11Subtarget.h → PDP11InstrInfo.h → PDP11RegisterInfo.h;
// здесь нужна только enum-секция.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Опкоды PDP11 (PDP11::BEQ_cg…BCS_cg, SELECT_cg) — для EmitCMP
// (TargetCC — опкод Bcc_cg) и EmitInstrWithCustomInserter.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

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

  // §7.6: bool в регистре — 0/1 (ZeroOrOneBooleanContent): совпадает с
  // семантикой C и zext i1; материализация 0/1 и 0/-1 стоит одинаково.
  setBooleanContents(ZeroOrOneBooleanContent);

  // Материализация адресов (§7.4): GlobalAddress/ExternalSymbol/
  // BlockAddress — Custom; LowerOperation заворачивает адрес в
  // PDP11ISD::Wrapper (канон MSP430). Обёртку снимают паттерны MOV_ir
  // («#sym», non-PIC) и SelectAddr (свёртка в @#A/X(R), §9.1).
  // PIC-варианты (rel 67) — §14.3/E7; ConstantPool/JumpTable — E3+
  // (на i16 пул не возникает; продюсеров нет).
  setOperationAction(ISD::GlobalAddress,  MVT::i16, Custom);
  setOperationAction(ISD::ExternalSymbol, MVT::i16, Custom);
  setOperationAction(ISD::BlockAddress,   MVT::i16, Custom);

  // Ветвления и сравнения i16 (E2.5, §12/§7.6):
  //   * BRCOND → Expand: генерик ExpandBRCOND превращает brcond с
  //     (setcc i16 …) в BR_CC (узел виден ДО Custom-лайнинга SETCC —
  //     обход легализатора идёт от пользователей к операндам);
  //   * BR_CC i16 → Custom (LowerBR_CC → EmitCMP + PDP11ISD::BR_CC);
  //   * SETCC i16 → Custom: материализация 0/1 через SELECT_CC(1,0)
  //     (внутри ветвления setcc не материализуется вовсе — его
  //     поглощает BR_CC; быстрые случаи SXT/ADC — E4, §7.6);
  //   * SELECT i16 → Expand (генерик строит SELECT_CC), SELECT_CC
  //     i16 → Custom: ромб SELECT_cg (EmitInstrWithCustomInserter).
  setOperationAction(ISD::BRCOND,   MVT::Other, Expand);
  setOperationAction(ISD::BR_CC,     MVT::i16,   Custom);
  setOperationAction(ISD::SETCC,    MVT::i16,   Custom);
  setOperationAction(ISD::SELECT,   MVT::i16,   Expand);
  setOperationAction(ISD::SELECT_CC, MVT::i16,  Custom);

  // Рамки §7.4 «до E3» — фатально, НЕ молча: генерик-расщепление i32
  // даёт SETCC/select_cc-цепочки вместо целевых ADC/SBC-цепочек (§7.4)
  // и пословных CMP; молчаливое расщепление противоречит ТЗ.
  //   * ADD/SUB (результат i32/i64 нелегален) перехватываются на
  //     ТИПОВОЙ легализации: ExpandIntegerResult → CustomLowerNode →
  //     ReplaceNodeResults;
  //   * SETCC/BR_CC (сравниваемые i32/i64, результат i16 легален) —
  //     на РАСШИРЕНИИ ОПЕРАНДОВ: ExpandIntegerOperand →
  //     LowerOperationWrapper → LowerOperation.
  for (MVT VT : {MVT::i32, MVT::i64}) {
    setOperationAction(ISD::ADD,   VT, Custom);
    setOperationAction(ISD::SUB,   VT, Custom);
    setOperationAction(ISD::SETCC, VT, Custom);
    setOperationAction(ISD::BR_CC, VT, Custom);
  }

  // Прочие целевые отклонения (владельцы):
  //   * and/xor (§9: BIC-BIC, XOR-EIS) — E3: многоинструкционная
  //     селекция через целевые узлы/псевдо, не single-Pat;
  //   * сдвиги (§8) — E3; атомики (§7.4) — E4.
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

//===----------------------------------------------------------------------===//
// Custom-легализация (§7.4): продюсеры Wrapper + диагностики «до E3»
//===----------------------------------------------------------------------===//

// Материализация адреса (§7.4): TargetGlobalAddress(+offs) → Wrapper.
// Обёртку снимают: паттерн MOV_ir («#sym» — non-PIC, §7.4) и SelectAddr
// (свёртка в @#A / X(R), §9.1). PIC-вариант (rel 67) — §14.3/E7.
SDValue PDP11TargetLowering::LowerGlobalAddress(SDValue Op,
                                                 SelectionDAG &DAG) const {
  const auto *GA = cast<GlobalAddressSDNode>(Op);
  EVT PtrVT = Op.getValueType();

  // TargetGlobalAddress со свёрнутым константным смещением (канон
  // MSP430).
  SDValue Result = DAG.getTargetGlobalAddress(GA->getGlobal(), SDLoc(Op),
                                              PtrVT, GA->getOffset());
  return DAG.getNode(PDP11ISD::Wrapper, SDLoc(Op), PtrVT, Result);
}

// Внешний символ (§7.4): TargetExternalSymbol → Wrapper.
SDValue PDP11TargetLowering::LowerExternalSymbol(SDValue Op,
                                                  SelectionDAG &DAG) const {
  const auto *S = cast<ExternalSymbolSDNode>(Op);
  EVT PtrVT = Op.getValueType();
  SDValue Result = DAG.getTargetExternalSymbol(S->getSymbol(), PtrVT);
  return DAG.getNode(PDP11ISD::Wrapper, SDLoc(Op), PtrVT, Result);
}

// Адрес блока (§7.4): TargetBlockAddress → Wrapper.
SDValue PDP11TargetLowering::LowerBlockAddress(SDValue Op,
                                                SelectionDAG &DAG) const {
  const auto *BA = cast<BlockAddressSDNode>(Op);
  EVT PtrVT = Op.getValueType();
  SDValue Result = DAG.getTargetBlockAddress(BA->getBlockAddress(), PtrVT);
  return DAG.getNode(PDP11ISD::Wrapper, SDLoc(Op), PtrVT, Result);
}

// Точка входа Custom-легализации для узлов с ЛЕГАЛЬНЫМИ типами
// (GlobalAddress/ExternalSymbol/BlockAddress, BR_CC/SETCC/SELECT_CC
// i16 — SelectionDAGLegalize) и узлов с нелегальными ОПЕРАНДАМИ
// (SETCC/BR_CC i32/i64 — типовой легализатор через
// LowerOperationWrapper). Пустой результат — «не хочу
// кастомизировать» → генерик (канон MSP430).
SDValue PDP11TargetLowering::LowerOperation(SDValue Op,
                                            SelectionDAG &DAG) const {
  switch (Op.getOpcode()) {
  default:
    return SDValue();
  case ISD::GlobalAddress:
    return LowerGlobalAddress(Op, DAG);
  case ISD::ExternalSymbol:
    return LowerExternalSymbol(Op, DAG);
  case ISD::BlockAddress:
    return LowerBlockAddress(Op, DAG);
  case ISD::ADD:
  case ISD::SUB:
    report_fatal_error(
        "PDP11: ADD/SUB i32/i64 будут реализованы на этапе E3 (цепочки "
        "ADD/ADC и SUB/SBC, §7.4): генерик-расщепление даёт SETCC/zext-"
        "цепочки вместо ADC и потому запрещено; см. PDP11-STATE.md §4");
  case ISD::BR_CC:
    // i16 — селекция CMP/BIT/TST + Bcc_cg; i32/i64 — честный отказ
    // (генерик select_cc-дерево нецелево, §7.4).
    if (Op.getOperand(2).getValueType() == MVT::i16)
      return LowerBR_CC(Op, DAG);
    report_fatal_error(
        "PDP11: сравнения i32/i64 будут реализованы на этапе E3 "
        "(пословные CMP со знаковыми/беззнаковыми переходами, §7.4): "
        "генерик select_cc-дерево нецелево; см. PDP11-STATE.md §4");
  case ISD::SETCC:
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerSETCC(Op, DAG);
    report_fatal_error(
        "PDP11: сравнения i32/i64 будут реализованы на этапе E3 "
        "(пословные CMP со знаковыми/беззнаковыми переходами, §7.4): "
        "генерик select_cc-дерево нецелево; см. PDP11-STATE.md §4");
  case ISD::SELECT_CC:
    return LowerSELECT_CC(Op, DAG);
  }
}

// Точка входа Custom-легализации для узлов с НЕЛЕГАЛЬНЫМ РЕЗУЛЬТАТОМ
// (ADD/SUB i32/i64 — типовой легализатор ExpandIntegerResult →
// CustomLowerNode(LegalizeResult=true)). Базовая реализация —
// llvm_unreachable, поэтому переопределяем с честными диагностиками.
void PDP11TargetLowering::ReplaceNodeResults(
    SDNode *N, SmallVectorImpl<SDValue> &Results, SelectionDAG &DAG) const {
  switch (N->getOpcode()) {
  case ISD::ADD:
  case ISD::SUB:
    report_fatal_error(
        "PDP11: ADD/SUB i32/i64 — этап E3 (цепочки ADD/ADC и SUB/SBC "
        "§7.4; генерик-расщепление даёт SETCC-цепочки вместо ADC); "
        "см. PDP11-STATE.md §4");
  case ISD::SETCC:
  case ISD::BR_CC:
    report_fatal_error("PDP11: сравнения i32/i64 — этап E3 (пословные "
                       "CMP, §7.4); см. PDP11-STATE.md §4");
  default:
    break;
  }
  // Незарегистрированный Custom-узел с нелегальным результатом — не
  // маскировать (как и в базовом классе).
  llvm_unreachable("PDP11: Custom-легализация незарегистрированного узла");
}

//===----------------------------------------------------------------------===//
// Ветвления и сравнения (E2.5, §12/§7.6)
//===----------------------------------------------------------------------===//

// Сравнение для ветвления/селекта: ставит флаги «LHS − RHS»
// (PDP11ISD::CMP → CMP_rr/CMP_ir/BIT_rr/BIT_ir/TST_r по форме
// операндов, §1.3) и возвращает glue + TargetCC — ОПКОД Bcc_cg для
// PDP11ISD::BR_CC/SELECT_CC (конвенция Cond[0] с E2.3). Соответствие
// условий прямое (флаги от «src − dst», свопы EmitCMP MSP430 не
// нужны); BPL/BMI/BVC/BVS остаются для TST-условий N/V (E3+),
// BR_CC-потребитель их из ISD::CondCode не порождает.
static SDValue EmitCMP(SDValue LHS, SDValue RHS, SDValue &TargetCC,
                       ISD::CondCode CC, const SDLoc &dl, SelectionDAG &DAG) {
  // Свернуть константу в ИСТОЧНИК («cmp #imm», режим 27): если RHS —
  // ненулевая константа, свопаем операнды и инвертируем условие
  // (флаги станут RHS−LHS; канон MSP430 EmitCMP). Нулевые RHS не
  // трогаем — их забирают TST/BIT-паттерны (§7.6/§9.1), своп
  // разрушил бы их поддерево.
  if (isa<ConstantSDNode>(RHS) && !isNullConstant(RHS) &&
      !isa<ConstantSDNode>(LHS)) {
    std::swap(LHS, RHS);
    CC = ISD::getSetCCSwappedOperands(CC);
  }

  unsigned TCC;
  switch (CC) {
  default:
    llvm_unreachable("PDP11: некорректное целочисленное условие");
  case ISD::SETEQ:  TCC = PDP11::BEQ_cg;  break;
  case ISD::SETNE:  TCC = PDP11::BNE_cg;  break;
  case ISD::SETLT:  TCC = PDP11::BLT_cg;  break;
  case ISD::SETGE:  TCC = PDP11::BGE_cg;  break;
  case ISD::SETGT:  TCC = PDP11::BGT_cg;  break;
  case ISD::SETLE:  TCC = PDP11::BLE_cg;  break;
  case ISD::SETULT: TCC = PDP11::BCS_cg;  break; // C = заём src<dst
  case ISD::SETUGE: TCC = PDP11::BCC_cg;  break;
  case ISD::SETUGT: TCC = PDP11::BHI_cg;  break;
  case ISD::SETULE: TCC = PDP11::BLOS_cg; break;
  }

  TargetCC = DAG.getConstant(TCC, dl, MVT::i16);
  return DAG.getNode(PDP11ISD::CMP, dl, MVT::Glue, LHS, RHS);
}

// Условная ветвь (§12): i1 не материализуется (§7.6) — CMP/BIT/TST
// + Bcc напрямую. Операнды: (Chain, CondCode, LHS, RHS, Dest).
SDValue PDP11TargetLowering::LowerBR_CC(SDValue Op, SelectionDAG &DAG) const {
  SDValue Chain = Op.getOperand(0);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(1))->get();
  SDValue LHS = Op.getOperand(2);
  SDValue RHS = Op.getOperand(3);
  SDValue Dest = Op.getOperand(4);
  SDLoc dl(Op);

  SDValue TargetCC;
  SDValue Flag = EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  return DAG.getNode(PDP11ISD::BR_CC, dl, Op.getValueType(),
                     Chain, Dest, TargetCC, Flag);
}

// Материализация setcc (§7.6): bool 0/1 — SELECT_CC(1, 0, cc, glue);
// ромб вставит EmitInstrWithCustomInserter (SELECT_cg). Внутри
// ветвления сюда не попадаем — setcc поглощается BR_CC раньше
// (легализатор обходит пользователей раньше операндов).
SDValue PDP11TargetLowering::LowerSETCC(SDValue Op, SelectionDAG &DAG) const {
  SDValue LHS = Op.getOperand(0);
  SDValue RHS = Op.getOperand(1);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(2))->get();
  SDLoc dl(Op);

  SDValue TargetCC;
  SDValue Flag = EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  EVT VT = Op.getValueType();
  SDValue Ops[] = {DAG.getConstant(1, dl, VT), DAG.getConstant(0, dl, VT),
                   TargetCC, Flag};
  return DAG.getNode(PDP11ISD::SELECT_CC, dl, VT, Ops);
}

// Селект (SELECT → Expand → SELECT_CC): значения произвольные,
// условие — сравнение; ромб SELECT_cg.
SDValue PDP11TargetLowering::LowerSELECT_CC(SDValue Op,
                                             SelectionDAG &DAG) const {
  SDValue LHS = Op.getOperand(0);
  SDValue RHS = Op.getOperand(1);
  SDValue TrueV = Op.getOperand(2);
  SDValue FalseV = Op.getOperand(3);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(4))->get();
  SDLoc dl(Op);

  SDValue TargetCC;
  SDValue Flag = EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  SDValue Ops[] = {TrueV, FalseV, TargetCC, Flag};
  return DAG.getNode(PDP11ISD::SELECT_CC, dl, Op.getValueType(), Ops);
}

// SELECT_cg → ромб CFG с PHI (§7.6, MSP430-канон Select16, но с
// ДВУМЯ промежуточными блоками): прямое прикрепление «истины» к
// thisMBB НЕДОПУСТИМО на PDP-11 — phi-копию RegAllocFast превращает
// в спилл МЕЖДУ CMP и Bcc, а MOV здесь ставит N/Z (в отличие от
// MSP430). Оба phi-предка — свежие безфлаговые блоки: phi-копии
// приземляются в них; live-out веги fastRA спиллит сразу после DEF
// (ДО CMP — проверено на if/else):
//   thisMBB: CMP…;  B<cc> → copyT;  (fallthrough → copyF)
//   copyF:   (phi-копия ложного значения) — сквозной в merge
//   merge:   PHI [src@copyT, src2@copyF]; <хвост текущего блока>
//   copyT:   (phi-копия истинного значения); BR → merge
// Ветвь — ОПКОДОМ из $cc (TargetCC = опкод Bcc_cg, конвенция
// Cond[0]), без инверсии. Вызывается FinalizeISel — до RA.
MachineBasicBlock *PDP11TargetLowering::EmitInstrWithCustomInserter(
    MachineInstr &MI, MachineBasicBlock *BB) const {
  assert(MI.getOpcode() == PDP11::SELECT_cg &&
         "PDP11: неожиданный псевдо для кастом-вставки");

  const TargetInstrInfo &TII = *BB->getParent()->getSubtarget().getInstrInfo();
  const DebugLoc dl = MI.getDebugLoc();

  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator I = ++BB->getIterator();

  MachineFunction *F = BB->getParent();
  MachineBasicBlock *copyTMBB = F->CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *copyFMBB = F->CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *mergeMBB = F->CreateMachineBasicBlock(LLVM_BB);
  // Layout: thisMBB → copyF (сквозной) → merge; copyT — в конце.
  F->insert(I, copyFMBB);
  F->insert(I, mergeMBB);
  F->insert(I, copyTMBB);
  // Хвост текущего блока (после псевдо) уезжает в блок слияния;
  // приёмники переносятся на него, PHI соберёт результат.
  mergeMBB->splice(mergeMBB->begin(), BB,
                   std::next(MachineBasicBlock::iterator(MI)), BB->end());
  mergeMBB->transferSuccessorsAndUpdatePHIs(BB);
  BB->addSuccessor(copyTMBB);
  BB->addSuccessor(copyFMBB);

  // Ветвь «истина» — ОПКОДОМ $cc (без инверсии); fallthrough —
  // «ложь» (copyF — layout-приёмник).
  BuildMI(BB, dl, TII.get(static_cast<unsigned>(MI.getOperand(3).getImm())))
      .addMBB(copyTMBB);

  // copyF: пуст (phi-копию вставит PHIElim) — сквозной в merge.
  copyFMBB->addSuccessor(mergeMBB);

  // merge: PHI результата; хвост уже на месте.
  BuildMI(*mergeMBB, mergeMBB->begin(), dl, TII.get(TargetOpcode::PHI),
          MI.getOperand(0).getReg())
      .addReg(MI.getOperand(1).getReg())
      .addMBB(copyTMBB)
      .addReg(MI.getOperand(2).getReg())
      .addMBB(copyFMBB);

  // copyT: пуст (phi-копия — от PHIElim); явная ветвь на merge.
  copyTMBB->addSuccessor(mergeMBB);
  BuildMI(*copyTMBB, copyTMBB->end(), dl, TII.get(PDP11::BR_cg))
      .addMBB(mergeMBB);

  MI.eraseFromParent();
  return mergeMBB;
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
