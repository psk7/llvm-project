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
// Ветвления (E2.5, §12/§7.6; фикс дефекта E2.5): BR_CC/SETCC/SELECT_CC —
// EmitCMP (константа — в источник, TargetCC) + целевые узлы BR_CC/
// SELECT_CC с операндами сравнения (отдельного узла CMP с glue нет):
// «сравнение + ветвь» селектируется одним псевдо-терминатором BRCC_*,
// материализация setcc/select — ромб EmitInstrWithCustomInserter
// (SELECT_cg_*).
// Вызовы, возвраты и кадровая логика (E2.6, §7.2/§7.3): CC-таблицы
// PDP11CallingConv.td; LowerFormalArguments/LowerCall/LowerReturn по канону
// MSP430 (LowerCCCArguments/LowerCCCCallTo/LowerCallResult), с двумя
// особенностями ABI PDP-11:
//   * callee-saved наборы ЗАВИСЯТ от типа результата вызываемой функции
//     (§7.2): узел вызова несёт маску CSR_PDP11_Ret{16,32,64}, выбранную по
//     числу регистров результата (CC-анализ возвращаемых значений вызова) —
//     единственное место в C++, где ABI зависит от сигнатуры;
//   * стек чистит вызывающий (§0 п.12): CALLSEQ с hasReservedCallFrame
//     (Фаза 1 §7.3 — область исходящих аргументов резервируется в прологе,
//     псевдо ADJCALLSTACK* стирает PEI).
// Финализация E2 (E2.7): libcall'ы функций памяти (memcpy/memmove/memset —
// PDP11SystemLibrary в llvm/include/llvm/IR/RuntimeLibcalls.td, §11) идут
// обычным вызовом внешнего символа; libcall без описанной для цели
// реализации (пустое имя) — честный отказ вместо разыменования nullptr;
// сужение загрузки до байта запрещено (shouldReduceLoadWidth): байтовых
// команд нет (E3), а стековый i8/i1-аргумент обязан читаться словом.
// Операции без инструкций — libcall'ы (E3.1, §11): имена описывает
// PDP11SystemLibrary (llvm/include/llvm/IR/RuntimeLibcalls.td), здесь —
// только действия легализации: mul/div/rem i16 — LibCall (генерик), сдвиги,
// sdivrem и подсчёт битов — Custom → makeLibCall; i32/i64 mul/div/rem и
// soft-float f32/f64 генерик раскрывает в libcall'ы сам.
// Логика i16 (E3.2, §9): and/xor/not/bswap — паттерны (без действий
// легализации); псевдо AND_rr («COPY; COM; BIC») и XOR_ir («MOV #imm;
// XOR») раскрывает EmitInstrWithCustomInserter.
// Многословные ADD/SUB i32/i64 (E3.3, §7.4): типовая легализация строит
// целевые узлы ADD32/SUB32/ADD64/SUB64 (результат — слова lo…hi) → псевдо;
// цепочки ADD/ADC и SUB/SBC собирает EmitInstrWithCustomInserter.
// Ветвление по сравнению i32/i64 (E3.4, §7.4): типовая легализация строит
// целевой узел BR_CC_WIDE2/BR_CC_WIDE4 (слова операндов) → псевдо; цепочку
// блоков «CMP слова; Bcc» собирает EmitInstrWithCustomInserter (сравнение
// как ЗНАЧЕНИЕ — E3.5).
//
//===----------------------------------------------------------------------===//

#include "PDP11ISelLowering.h"
#include "PDP11MachineFunctionInfo.h"
#include "PDP11SelectionDAGInfo.h" // GET_SDNODE_ENUM: PDP11ISD::* (в т.ч. BR_CC/SELECT_CC/CALL)
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/RuntimeLibcallUtil.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/RuntimeLibcalls.h"
#include "llvm/IR/Type.h"
#include "llvm/Support/ErrorHandling.h"

// Регистры PDP11 (PDP11::R0..R7): GET_REGINFO_HEADER (объявления классов)
// приходит через PDP11Subtarget.h → PDP11InstrInfo.h → PDP11RegisterInfo.h;
// здесь нужна только enum-секция.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Опкоды PDP11 (PDP11::BEQ_cg…BCS_cg, BRCC_*, SELECT_cg_*) — для EmitCMP
// (TargetCC — опкод Bcc_cg) и EmitInstrWithCustomInserter.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

using namespace llvm;

#define DEBUG_TYPE "pdp11-lower"

// llvm.{s,u}mul.with.overflow: generic-раскладки для этой цели не работают
// (для i16 они идут по i8-половинам — нелегальный тип; для i32/i64 — через
// ADD/SETCC/UMULO-цепочки). Честный отказ с владельцем: полное произведение
// i16 — E3.8, цепочки переноса и generic-сравнения — E3.3–E3.5/E3.14.
[[noreturn]] static void reportFatalMulOverflow(bool IsSigned, EVT VT) {
  report_fatal_error(
      Twine("PDP11: llvm.") + (IsSigned ? "s" : "u") + "mul.with.overflow.i" +
      Twine(VT.getSizeInBits()) +
      " будет реализован на этапах E3.8/E3.14 (полное произведение и "
      "цепочки переноса); см. PDP11-STATE.md §4");
}

// Сравнение i32/i64 как ЗНАЧЕНИЕ (setcc → zext/sext/select): молчаливое
// генерик-расщепление строит select_cc-дерево вместо пословных CMP —
// честный отказ с владельцем (материализация флага — E3.5). Ставит его
// PDP11DAGToDAGISel::Select — живой маркер CMP_WIDE2/4 (см. lowerWideSetcc).
namespace llvm {
[[noreturn]] void reportFatalWideSetcc() {
  report_fatal_error(
      "PDP11: сравнения i32/i64 как значение (setcc/select) будут "
      "реализованы на этапе E3.5 (пословные CMP и материализация флага, "
      "§7.4/§7.6; ветвление по сравнению — E3.4); см. PDP11-STATE.md §4");
}
} // end namespace llvm

// Ветвление по сравнению i32/i64 и копия SETCC' — определения после
// getWideWords: lowerWideBrCC — целевой узел BR_CC_WIDE2/4, lowerWideBrcond
// — вход через BRCOND с i1-условием (setcc и инверсии setcc),
// lowerWideSetcc — копия SETCC' → маркер CMP_WIDE2/4.
static SDValue lowerWideBrCC(SDValue Chain, ISD::CondCode CC, SDValue LHS,
                             SDValue RHS, SDValue Dest, SelectionDAG &DAG);
static SDValue lowerWideBrcond(SDValue Op, SelectionDAG &DAG,
                               const TargetLowering &TLI);
static SDValue lowerWideSetcc(SDValue Op, SelectionDAG &DAG);

// CC-таблицы PDP11CallingConv.td: CC_PDP11, RetCC_PDP11 (после
// using namespace llvm — .inc использует имена MVT::/ISD:: напрямую,
// канон MSP430ISelLowering.cpp).
#define GET_CALLING_CONV_IMPL
#include "PDP11GenCallingConv.inc"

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

  // Ветвления и сравнения i16 (E2.5, §12/§7.6; фикс дефекта E2.5):
  //   * BRCOND → Expand (генерик ExpandBRCOND превращает brcond с
  //     (setcc i16 …) в BR_CC; узел виден ДО Custom-лайнинга SETCC —
  //     операционная легализация идёт от пользователей к операндам);
  //     BRCOND с i1-условием — Custom (E3.4): результат SETCC в DAG — i1,
  //     и на ТИПОВОЙ легализации продвижение условия (i1 нелегален:
  //     PromoteIntegerOperand → CustomLowerNode) приходит раньше —
  //     lowerWideBrcond забирает «brcond (setcc i32/i64)» и инверсии
  //     построителя DAG (когда истинный адресат — следующий блок: «xor
  //     (setcc), −1», «setcc (setcc), 0/1, eq/ne»). Прочие условия — пустой
  //     результат, генерик: путь E2.5 без изменений;
  //   * BR_CC i16 → Custom (LowerBR_CC → EmitCMP + PDP11ISD::BR_CC с
  //     операндами сравнения → псевдо-терминатор «сравнение + ветвь»
  //     BRCC_*);
  //   * SETCC i16 → Custom: материализация 0/1 через SELECT_CC(1,0)
  //     (внутри ветвления setcc не материализуется вовсе — его
  //     поглощает BR_CC; быстрые случаи SXT/ADC — E4, §7.6);
  //   * SELECT i16 → Expand (генерик строит SELECT_CC), SELECT_CC
  //     i16 → Custom: ромб SELECT_cg_* (EmitInstrWithCustomInserter).
  setOperationAction(ISD::BRCOND,   MVT::Other, Expand);
  setOperationAction(ISD::BRCOND,   MVT::i1,    Custom);
  setOperationAction(ISD::BR_CC,     MVT::i16,   Custom);
  setOperationAction(ISD::SETCC,    MVT::i16,   Custom);
  setOperationAction(ISD::SELECT,   MVT::i16,   Expand);
  setOperationAction(ISD::SELECT_CC, MVT::i16,  Custom);

  // i32/i64 (E3.3, §7.4):
  //   * ADD/SUB (результат i32/i64 нелегален) — Custom на ТИПОВОЙ
  //     легализации: ExpandIntegerResult → CustomLowerNode →
  //     ReplaceNodeResults строит целевой узел ADD32/ADD64/SUB32/SUB64
  //     (слова lo…hi) → псевдо с цепочками ADD/ADC и SUB/SBC
  //     (EmitInstrWithCustomInserter); генерик-расщепление давало бы
  //     SETCC/zext-цепочки вместо ADC;
  //   * BR_CC (сравниваемые i32/i64) — Custom (E3.4): DAGCombiner
  //     сворачивает «brcond (setcc i32/i64)» в BR_CC ДО типовой легализации
  //     (BR_CC Legal/Custom для типа операндов), поэтому перехват — на
  //     РАСШИРЕНИИ ОПЕРАНДОВ BR_CC (ExpandIntegerOperand →
  //     CustomLowerNode → LowerOperation → lowerWideBrCC): целевой узел
  //     BR_CC_WIDE2/BR_CC_WIDE4 → цепочка блоков «CMP слова; Bcc»;
  //   * SETCC (сравниваемые i32/i64) — Custom (E3.4/E3.5): результат SETCC
  //     в DAG — i1, легализатор сначала продвигает его в копию SETCC' и
  //     посещает её (расширение операндов → LowerOperation) независимо от
  //     того, жива ли она. lowerWideSetcc заменяет копию маркером
  //     CMP_WIDE2/CMP_WIDE4 (легальные слова операндов): для условия ветви
  //     копия мертва (сравнение уже забрали BR_CC/BRCOND по исходному узлу),
  //     для значения маркер доживает до ISel — честный отказ до E3.5
  //     (молчаливое генерик-расщепление IntegerExpandSetCCOperands
  //     противоречит ТЗ: строит select_cc-деревья вместо пословных CMP).
  for (MVT VT : {MVT::i32, MVT::i64}) {
    setOperationAction(ISD::ADD,   VT, Custom);
    setOperationAction(ISD::SUB,   VT, Custom);
    setOperationAction(ISD::SETCC, VT, Custom);
    setOperationAction(ISD::BR_CC, VT, Custom);
  }

  // Операции без инструкций — libcall'ы (E3.1, §11; имена —
  // PDP11SystemLibrary в llvm/include/llvm/IR/RuntimeLibcalls.td).
  //   * mul/div/rem i16 — LibCall: генерик сам строит вызовы (__mulhi3,
  //     __divhi3, __modhi3, __udivhi3, __umodhi3). Команды, которые их
  //     заменят: MUL при +mul — E3.7, SDIV/SREM при +eis — E3.9.
  //   * mul/div/rem i32/i64 — без изменений: тип Expand, генерик сам
  //     строит вызовы (__mulsi3, __divdi3…), когда имена описаны.
  setOperationAction(ISD::MUL,  MVT::i16, LibCall);
  setOperationAction(ISD::SDIV, MVT::i16, LibCall);
  setOperationAction(ISD::SREM, MVT::i16, LibCall);
  setOperationAction(ISD::UDIV, MVT::i16, LibCall);
  setOperationAction(ISD::UREM, MVT::i16, LibCall);
  // Полное произведение i16 — Expand, а не Legal (умолчание): иначе
  // generic-раскладка i32-MUL собирает mulhs-узлы вместо __mulsi3, и
  // DAGCombiner строит mulh-цепочки для деления на константу (оба
  // проверяют isOperationLegalOrCustom). Команды MUL парой — E3.8.
  setOperationAction({ISD::MULHS, ISD::MULHU, ISD::SMUL_LOHI, ISD::UMUL_LOHI},
                     MVT::i16, Expand);
  // Сдвиги: у скалярных SHL/SRA/SRL нет generic-libcall'а (действие
  // LibCall оставляет узел нелегальным, Expand — assert), поэтому Custom →
  // makeLibCall: i16 — __ashlhi3…; i32/i64 (ReplaceNodeResults) — один
  // вызов __ashlsi3/__ashldi3… вместо цепочки пословной раскладки.
  // Команды и циклы SOB — E3.10–E3.12.
  setOperationAction({ISD::SHL, ISD::SRA, ISD::SRL}, MVT::i16, Custom);
  setOperationAction({ISD::SHL, ISD::SRA, ISD::SRL}, {MVT::i32, MVT::i64},
                     Custom);
  // Подсчёт битов: имён для i16 и для cttz нет (есть только __clzsi2/
  // __clzdi2 и __popcountsi2/__popcountdi2), а generic-раскладка i32/i64
  // строит ADD/SETCC-цепочки (сравнение i32 как значение — E3.5). Custom:
  // ctpop/ctlz — libcall с результатом int; cttz — ctpop((x − 1) & ~x).
  setOperationAction(
      {ISD::CTPOP, ISD::CTLZ, ISD::CTLZ_ZERO_POISON, ISD::CTTZ,
       ISD::CTTZ_ZERO_POISON},
      MVT::i16, Custom);
  setOperationAction(
      {ISD::CTPOP, ISD::CTLZ, ISD::CTLZ_ZERO_POISON, ISD::CTTZ,
       ISD::CTTZ_ZERO_POISON},
      {MVT::i32, MVT::i64}, Custom);
  // sdivrem/udivrem i16 — Custom → sdiv + srem (два вызова; один DIV при
  // +eis — E3.9): с умолчанием Legal DAGCombiner объединяет sdiv+srem в
  // узел, который нечем раскрыть.
  setOperationAction({ISD::SDIVREM, ISD::UDIVREM}, MVT::i16, Custom);
  // Умножение с переполнением (llvm.{s,u}mul.with.overflow): generic для
  // i16 раскладывает по нелегальным i8-половинам, для i32/i64 — через
  // ADD/SETCC/UMULO-цепочки; честная диагностика вместо этого (полное
  // произведение — E3.8, generic-цепочки — E3.14).
  setOperationAction({ISD::UMULO, ISD::SMULO}, {MVT::i16, MVT::i32, MVT::i64},
                     Custom);

  // Кадровые узлы (E2.6, §7.3/§7.4): FRAMEADDR/RETURNADDR (только depth 0),
  // STACKSAVE/STACKRESTORE, DYNAMIC_STACKALLOC (VLA: функция получает
  // FP — hasFP по hasVarSizedObjects). VASTART — честный отказ: varargs
  // (§7.7) — этап E5.
  setOperationAction(ISD::FRAMEADDR,         MVT::i16,   Custom);
  setOperationAction(ISD::RETURNADDR,        MVT::i16,   Custom);
  setOperationAction(ISD::STACKSAVE,         MVT::Other, Custom);
  setOperationAction(ISD::STACKRESTORE,      MVT::Other, Custom);
  setOperationAction(ISD::DYNAMIC_STACKALLOC, MVT::i16, Custom);
  setOperationAction(ISD::VASTART,           MVT::Other, Custom);

  // Логика i16 (E3.2, §9): and/xor/not/bswap селектируются паттернами
  // PDP11InstrCodeGen.td без целевых действий — BIC_ir (инверсия маски),
  // псевдо AND_rr/XOR_ir (EmitInstrWithCustomInserter), XOR_rr, COM_r,
  // SWAB_r; i32/i64 and/or/xor — генерик-расщепление пословно.
  // Прочие целевые отклонения (владельцы): атомики (§7.4) — E4.
}

//===----------------------------------------------------------------------===//
//                      Calling Convention Implementation
//===----------------------------------------------------------------------===//

SDValue PDP11TargetLowering::LowerFormalArguments(
    SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &dl,
    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const {
  // Поддержаны C и fastcc (одинаково, §7.2); vararg-функции получают
  // ИМЕНОВАННЫЕ аргументы по общим правилам CC_PDP11 (CCIfNotVarArg гонит
  // их все в стек); va_start — этап E5.
  switch (CallConv) {
  default:
    report_fatal_error("PDP11: неподдерживаемое соглашение о вызове "
                       "(поддержаны ccc и fastcc, §7.2)");
  case CallingConv::C:
  case CallingConv::Fast:
    return LowerCCCArguments(Chain, CallConv, isVarArg, Ins, dl, DAG,
                             InVals);
  }
}

SDValue PDP11TargetLowering::LowerCall(TargetLowering::CallLoweringInfo &CLI,
                                       SmallVectorImpl<SDValue> &InVals) const {
  SelectionDAG &DAG                     = CLI.DAG;
  SDLoc &dl                             = CLI.DL;
  SmallVectorImpl<ISD::OutputArg> &Outs = CLI.Outs;
  SmallVectorImpl<SDValue> &OutVals     = CLI.OutVals;
  SmallVectorImpl<ISD::InputArg> &Ins   = CLI.Ins;
  SDValue Chain                         = CLI.Chain;
  SDValue Callee                        = CLI.Callee;
  bool &isTailCall                      = CLI.IsTailCall;
  CallingConv::ID CallConv              = CLI.CallConv;
  bool isVarArg                         = CLI.IsVarArg;

  // Хвостовые вызовы (sibcall, §7.8) — этап E5: пока не поддерживаются.
  // musttail, который нельзя выполнить, общий код (SelectionDAGBuilder)
  // диагностирует сам: «failed to perform tail call elimination on a call
  // site marked musttail».
  // musttail выполнить нельзя (общий код LLVM 23 больше не диагностирует
  // невыполненный musttail сам) — честный отказ по §7.8.
  if (CLI.CB && CLI.CB->isMustTailCall())
    report_fatal_error("PDP11: musttail-вызов не может быть выполнен как "
                       "хвостовой (хвостовые вызовы — этап E5, §7.8); см. "
                       "PDP11-STATE.md §4");
  isTailCall = false;
  switch (CallConv) {
  default:
    report_fatal_error("PDP11: неподдерживаемое соглашение о вызове "
                       "(поддержаны ccc и fastcc, §7.2)");
  case CallingConv::C:
  case CallingConv::Fast:
    break;
  }

  MachineFunction &MF = DAG.getMachineFunction();

  // Анализ аргументов: локации по CC_PDP11 (R0 + стек, 2/2).
  SmallVector<CCValAssign, 16> ArgLocs;
  CCState CCInfo(CallConv, isVarArg, MF, ArgLocs, *DAG.getContext());
  CCInfo.AnalyzeCallOperands(Outs, CC_PDP11);

  // Столько байт занимает область исходящих аргументов на этом месте
  // вызова (Фаза 1 §7.3: hasReservedCallFrame → PEI резервирует
  // MaxCallFrameSize в прологе и стирает ADJCALLSTACK*).
  unsigned NumBytes = CCInfo.getStackSize();
  MVT PtrVT = getPointerTy(DAG.getDataLayout());

  Chain = DAG.getCALLSEQ_START(Chain, NumBytes, 0, dl);

  SmallVector<std::pair<Register, SDValue>, 4> RegsToPass;
  SmallVector<SDValue, 12> MemOpChains;
  SDValue StackPtr;

  // Обход локаций: продвижение по LocInfo, копии в R0 / записи в стек.
  for (unsigned i = 0, e = ArgLocs.size(); i != e; ++i) {
    CCValAssign &VA = ArgLocs[i];

    SDValue Arg = OutVals[i];

    // Promote the value if needed.
    switch (VA.getLocInfo()) {
    default:
      llvm_unreachable("PDP11: неизвестный LocInfo аргумента вызова");
    case CCValAssign::Full:
      break;
    case CCValAssign::SExt:
      Arg = DAG.getNode(ISD::SIGN_EXTEND, dl, VA.getLocVT(), Arg);
      break;
    case CCValAssign::ZExt:
      Arg = DAG.getNode(ISD::ZERO_EXTEND, dl, VA.getLocVT(), Arg);
      break;
    case CCValAssign::AExt:
      Arg = DAG.getNode(ISD::ANY_EXTEND, dl, VA.getLocVT(), Arg);
      break;
    }

    // Arguments that can be passed on register must be kept at RegsToPass
    // vector
    if (VA.isRegLoc()) {
      RegsToPass.push_back(std::make_pair(VA.getLocReg(), Arg));
    } else {
      assert(VA.isMemLoc());

      // Адрес области исходящих — от текущего SP (X(SP) прямо в момент
      // вызова): копия SP в виртуальный регистр + смещение локации.
      // Складывание «add reg, const» в X(R) делает ComplexPattern addr
      // (SelectAddr), так что сама команда — «mov $arg, N(Rv)».
      if (!StackPtr.getNode())
        StackPtr = DAG.getCopyFromReg(Chain, dl, PDP11::R6, PtrVT);

      SDValue PtrOff =
          DAG.getNode(ISD::ADD, dl, PtrVT, StackPtr,
                      DAG.getIntPtrConstant(VA.getLocMemOffset(), dl));

      SDValue MemOp;
      ISD::ArgFlagsTy Flags = Outs[i].Flags;

      if (Flags.isByVal()) {
        SDValue SizeNode = DAG.getConstant(Flags.getByValSize(), dl, MVT::i16);
        Align Alignment = Flags.getNonZeroByValAlign();
        MemOp = DAG.getMemcpy(Chain, dl, PtrOff, Arg, SizeNode, Alignment,
                              Alignment,
                              /*isVolatile*/ false,
                              /*AlwaysInline=*/true,
                              /*CI=*/nullptr, std::nullopt,
                              MachinePointerInfo(), MachinePointerInfo());
      } else {
        MemOp = DAG.getStore(Chain, dl, Arg, PtrOff, MachinePointerInfo());
      }

      MemOpChains.push_back(MemOp);
    }
  }

  // Transform all store nodes into one single node because all store nodes are
  // independent of each other.
  if (!MemOpChains.empty())
    Chain = DAG.getNode(ISD::TokenFactor, dl, MVT::Other, MemOpChains);

  // Build a sequence of copy-to-reg nodes chained together with token chain and
  // flag operands which copy the outgoing args into registers.  The InGlue in
  // necessary since all emitted instructions must be stuck together.
  SDValue InGlue;
  for (const auto &[Reg, N] : RegsToPass) {
    Chain = DAG.getCopyToReg(Chain, dl, Reg, N, InGlue);
    InGlue = Chain.getValue(1);
  }

  // If the callee is a GlobalAddress node (quite common, every direct call is)
  // turn it into a TargetGlobalAddress node so that legalize doesn't hack it.
  // Likewise ExternalSymbol -> TargetExternalSymbol.
  if (GlobalAddressSDNode *G = dyn_cast<GlobalAddressSDNode>(Callee))
    Callee = DAG.getTargetGlobalAddress(G->getGlobal(), dl, MVT::i16);
  else if (ExternalSymbolSDNode *E = dyn_cast<ExternalSymbolSDNode>(Callee)) {
    // Libcall'ы приходят внешним символом, имя которого даёт целевая
    // библиотека (RuntimeLibcalls.td, §11: memcpy/memmove/memset; остальное —
    // этап E3). Для libcall'а без объявленной реализации общий код создаёт
    // символ с ПУСТЫМ именем (Unsupported) — честный отказ вместо
    // разыменования nullptr.
    if (!E->getSymbol())
      report_fatal_error("PDP11: libcall без целевой реализации (не описан в "
                         "RuntimeLibcalls.td, §11); см. PDP11-STATE.md §4");
    Callee = DAG.getTargetExternalSymbol(E->getSymbol(), MVT::i16);
  }

  // Маска сохраняемых регистров УЗЛА вызова — по типу результата
  // ВЫЗЫВАЕМОЙ функции (§7.2: callee не сохраняет регистры, занятые её
  // результатом; для косвенных вызовов сигнатура тоже известна). Число
  // занятых регистров даёт CC-анализ возвращаемых значений вызова:
  //   0..1 (void/i16) → CSR_PDP11_Ret16 (R1..R5), 2 (i32) → Ret32 (R2..R5),
  //   3..4 (i64, агрегаты 5..8 байт) → Ret64 (R4..R5) — те же наборы, что
  // PDP11RegisterInfo::getCalleeSavedRegs выбирает callee по размеру
  // результата. Без явной маски RA считал бы вызов не портящим регистры
  // вовсе (дефолтная getCallPreservedMask смотрит на СВОЮ функцию).
  SmallVector<CCValAssign, 16> RVLocs;
  CCState RVInfo(CallConv, isVarArg, MF, RVLocs, *DAG.getContext());
  RVInfo.AnalyzeCallResult(Ins, RetCC_PDP11);
  unsigned NumRetRegs =
      count_if(RVLocs, [](const CCValAssign &VA) { return VA.isRegLoc(); });
  assert(NumRetRegs <= 4 && "PDP11: RetCC_PDP11 даёт не более R0..R3");
  const uint32_t *CallMask =
      static_cast<const PDP11RegisterInfo *>(
          MF.getSubtarget().getRegisterInfo())
          ->getCallPreservedMaskForRetRegs(NumRetRegs);

  // Returns a chain & a flag for retval copy to use.
  SDVTList NodeTys = DAG.getVTList(MVT::Other, MVT::Glue);
  SmallVector<SDValue, 8> Ops;
  Ops.push_back(Chain);
  Ops.push_back(Callee);

  // Add argument registers to the end of the list so that they are
  // known live into the call.
  for (const auto &[Reg, N] : RegsToPass)
    Ops.push_back(DAG.getRegister(Reg, N.getValueType()));

  // Маска callee-saved вызова (вариадик-операнд → MachineOperand::CreateRegMask).
  Ops.push_back(DAG.getRegisterMask(CallMask));

  if (InGlue.getNode())
    Ops.push_back(InGlue);

  Chain = DAG.getNode(PDP11ISD::CALL, dl, NodeTys, Ops);
  InGlue = Chain.getValue(1);

  // Create the CALLSEQ_END node (вызываемый не чистит стек: второй
  // аргумент 0 — «popped by callee»).
  Chain = DAG.getCALLSEQ_END(Chain, NumBytes, 0, InGlue, dl);
  InGlue = Chain.getValue(1);

  // Handle result values, copying them out of physregs into vregs that we
  // return.
  return LowerCallResult(Chain, InGlue, CallConv, isVarArg, Ins, dl,
                         DAG, InVals);
}

/// LowerCallResult - Lower the result values of a call into the
/// appropriate copies out of appropriate physical registers.
///
SDValue PDP11TargetLowering::LowerCallResult(
    SDValue Chain, SDValue InGlue, CallingConv::ID CallConv, bool isVarArg,
    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &dl,
    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const {

  // Assign locations to each value returned by this call.
  SmallVector<CCValAssign, 16> RVLocs;
  CCState CCInfo(CallConv, isVarArg, DAG.getMachineFunction(), RVLocs,
                 *DAG.getContext());

  CCInfo.AnalyzeCallResult(Ins, RetCC_PDP11);

  // Copy all of the result registers out of their specified physreg.
  for (unsigned i = 0; i != RVLocs.size(); ++i) {
    Chain = DAG.getCopyFromReg(Chain, dl, RVLocs[i].getLocReg(),
                               RVLocs[i].getValVT(), InGlue)
                .getValue(1);
    InGlue = Chain.getValue(2);
    InVals.push_back(Chain.getValue(0));
  }

  return Chain;
}

/// CanLowerReturn - пока результат помещается в R0..R3 (RetCC_PDP11,
/// ≤ 8 байт), возврат идёт в регистрах; иначе общий код демотирует его к
/// sret (скрытый указатель — первый аргумент, попадает в R0).
bool PDP11TargetLowering::CanLowerReturn(
    CallingConv::ID CallConv, MachineFunction &MF, bool IsVarArg,
    const SmallVectorImpl<ISD::OutputArg> &Outs, LLVMContext &Context,
    const Type *RetTy) const {
  SmallVector<CCValAssign, 16> RVLocs;
  CCState CCInfo(CallConv, IsVarArg, MF, RVLocs, Context);
  return CCInfo.CheckReturn(Outs, RetCC_PDP11);
}

SDValue
PDP11TargetLowering::LowerReturn(SDValue Chain, CallingConv::ID CallConv,
                                 bool isVarArg,
                                 const SmallVectorImpl<ISD::OutputArg> &Outs,
                                 const SmallVectorImpl<SDValue> &OutVals,
                                 const SDLoc &dl, SelectionDAG &DAG) const {
  MachineFunction &MF = DAG.getMachineFunction();

  // CCValAssign - represent the assignment of the return value to a location
  SmallVector<CCValAssign, 16> RVLocs;

  // CCState - Info about the registers and stack slot.
  CCState CCInfo(CallConv, isVarArg, DAG.getMachineFunction(), RVLocs,
                 *DAG.getContext());

  // Analyze return values.
  CCInfo.AnalyzeReturn(Outs, RetCC_PDP11);

  SDValue Glue;
  SmallVector<SDValue, 4> RetOps(1, Chain);

  // Copy the result values into the output registers.
  for (unsigned i = 0; i != RVLocs.size(); ++i) {
    CCValAssign &VA = RVLocs[i];
    assert(VA.isRegLoc() && "PDP11: возврат только в регистрах (RetCC)");

    SDValue Val = OutVals[i];

    // i1/i8 продвинуты к i16 (CCPromoteToType): расширение — по атрибуту
    // аргумента (signext/zeroext) либо произвольное (старший байт
    // не специфицирован ABI).
    switch (VA.getLocInfo()) {
    default:
      llvm_unreachable("PDP11: неизвестный LocInfo результата");
    case CCValAssign::Full:
      break;
    case CCValAssign::SExt:
      Val = DAG.getNode(ISD::SIGN_EXTEND, dl, VA.getLocVT(), Val);
      break;
    case CCValAssign::ZExt:
      Val = DAG.getNode(ISD::ZERO_EXTEND, dl, VA.getLocVT(), Val);
      break;
    case CCValAssign::AExt:
      Val = DAG.getNode(ISD::ANY_EXTEND, dl, VA.getLocVT(), Val);
      break;
    }

    Chain = DAG.getCopyToReg(Chain, dl, VA.getLocReg(), Val, Glue);

    // Guarantee that all emitted copies are stuck together,
    // avoiding something bad.
    Glue = Chain.getValue(1);
    RetOps.push_back(DAG.getRegister(VA.getLocReg(), VA.getLocVT()));
  }

  if (MF.getFunction().hasStructRetAttr()) {
    // sret (§7.2 [ПРЕДЛОЖЕНО], канон MSP430): указатель, пришедший первым
    // аргументом в R0, возвращается в R0.
    PDP11MachineFunctionInfo *FuncInfo =
        MF.getInfo<PDP11MachineFunctionInfo>();
    Register Reg = FuncInfo->getSRetReturnReg();

    if (!Reg)
      llvm_unreachable("PDP11: виртуальный регистр sret не создан во входном "
                       "блоке");

    MVT PtrVT = getFrameIndexTy(DAG.getDataLayout());

    SDValue Val = DAG.getCopyFromReg(Chain, dl, Reg, PtrVT);

    Chain = DAG.getCopyToReg(Chain, dl, PDP11::R0, Val, Glue);
    Glue = Chain.getValue(1);
    RetOps.push_back(DAG.getRegister(PDP11::R0, PtrVT));
  }

  // Регистры результата — вариадик-операнды узла: на MachineInstr они
  // станут неявными uses (MSP430-канон RET_GLUE).
  RetOps[0] = Chain; // Update chain.

  // Add the glue if we have it.
  if (Glue.getNode())
    RetOps.push_back(Glue);

  return DAG.getNode(PDP11ISD::RET_GLUE, dl, MVT::Other, RetOps);
}

// Сужение загрузки до байта запрещено (см. объявление в заголовке):
// байтовых команд нет (§7.5 — этап E3), суженная загрузка стала бы
// anyext-загрузкой байта. Прочие сужения — как по умолчанию.
bool PDP11TargetLowering::shouldReduceLoadWidth(
    SDNode *Load, ISD::LoadExtType ExtTy, EVT NewVT,
    std::optional<unsigned> ByteOffset) const {
  if (NewVT.getScalarSizeInBits() < 16)
    return false;
  return TargetLoweringBase::shouldReduceLoadWidth(Load, ExtTy, NewVT,
                                                    ByteOffset);
}

// llvm.ctlz/cttz (см. объявление): целые типы, для которых есть libcall.
bool PDP11TargetLowering::isCheapToSpeculateCttz(Type *Ty) const {
  return Ty->isIntegerTy() && Ty->getIntegerBitWidth() <= 64;
}

bool PDP11TargetLowering::isCheapToSpeculateCtlz(Type *Ty) const {
  return Ty->isIntegerTy() && Ty->getIntegerBitWidth() <= 64;
}

/// LowerCCCArguments - transform physical registers into virtual registers and
/// generate load operations for arguments places on the stack.
SDValue PDP11TargetLowering::LowerCCCArguments(
    SDValue Chain, CallingConv::ID CallConv, bool isVarArg,
    const SmallVectorImpl<ISD::InputArg> &Ins, const SDLoc &dl,
    SelectionDAG &DAG, SmallVectorImpl<SDValue> &InVals) const {
  MachineFunction &MF = DAG.getMachineFunction();
  MachineFrameInfo &MFI = MF.getFrameInfo();
  MachineRegisterInfo &RegInfo = MF.getRegInfo();
  PDP11MachineFunctionInfo *FuncInfo = MF.getInfo<PDP11MachineFunctionInfo>();

  // Assign locations to all of the incoming arguments.
  SmallVector<CCValAssign, 16> ArgLocs;
  CCState CCInfo(CallConv, isVarArg, DAG.getMachineFunction(), ArgLocs,
                 *DAG.getContext());
  CCInfo.AnalyzeFormalArguments(Ins, CC_PDP11);

  for (unsigned i = 0, e = ArgLocs.size(); i != e; ++i) {
    CCValAssign &VA = ArgLocs[i];
    if (VA.isRegLoc()) {
      // Arguments passed in registers
      EVT RegVT = VA.getLocVT();
      switch (RegVT.getSimpleVT().SimpleTy) {
      default:
        report_fatal_error("PDP11: формальный аргумент в регистре типа "
                           "«" + Twine(RegVT.getEVTString()) +
                           "» — не поддерживается (§7.2: только i16)");
      case MVT::i16: {
        // Аргумент уже в R0 на входе: объявляем live-in и даём селекции
        // виртуальный регистр (MachineVerifier иначе видит «undefined
        // physical register»).
        Register VReg = RegInfo.createVirtualRegister(&PDP11::GR16AllocRegClass);
        RegInfo.addLiveIn(VA.getLocReg(), VReg);
        SDValue ArgValue = DAG.getCopyFromReg(Chain, dl, VReg, RegVT);

        // If this is an 8-bit value, it is really passed promoted to 16
        // bits. Insert an assert[sz]ext to capture this, then truncate to the
        // right size.
        if (VA.getLocInfo() == CCValAssign::SExt)
          ArgValue = DAG.getNode(ISD::AssertSext, dl, RegVT, ArgValue,
                                 DAG.getValueType(VA.getValVT()));
        else if (VA.getLocInfo() == CCValAssign::ZExt)
          ArgValue = DAG.getNode(ISD::AssertZext, dl, RegVT, ArgValue,
                                 DAG.getValueType(VA.getValVT()));

        if (VA.getLocInfo() != CCValAssign::Full)
          ArgValue = DAG.getNode(ISD::TRUNCATE, dl, VA.getValVT(), ArgValue);

        InVals.push_back(ArgValue);
        break;
      }
      }
    } else {
      // Only arguments passed on the stack should make it here.
      assert(VA.isMemLoc());

      SDValue InVal;
      ISD::ArgFlagsTy Flags = Ins[i].Flags;

      if (Flags.isByVal()) {
        MVT PtrVT = VA.getLocVT();
        // Адрес копии byval-агрегата во входном кадре (FixedObject,
        // immutable); копирует вызывающий (memcpy в LowerCall).
        int FI = MFI.CreateFixedObject(Flags.getByValSize(),
                                       VA.getLocMemOffset(), true);
        InVal = DAG.getFrameIndex(FI, PtrVT);
      } else {
        // Load the argument to a virtual register
        unsigned ObjSize = VA.getLocVT().getSizeInBits() / 8;
        if (ObjSize > 2)
          report_fatal_error("PDP11: стековый аргумент шире слова — не "
                             "поддерживается (§7.2: части i32/i64 идут "
                             "отдельными словами)");

        // Create the frame index object for this incoming parameter...
        // Смещение 0 → 2(SP) при входе (под адресом возврата), 2 → 4(SP)…
        int FI = MFI.CreateFixedObject(ObjSize, VA.getLocMemOffset(), true);

        // Create the SelectionDAG nodes corresponding to a load
        //from this parameter
        SDValue FIN = DAG.getFrameIndex(FI, MVT::i16);
        InVal = DAG.getLoad(
            VA.getLocVT(), dl, Chain, FIN,
            MachinePointerInfo::getFixedStack(DAG.getMachineFunction(), FI));
      }

      InVals.push_back(InVal);
    }
  }

  // sret: копия указателя в виртуальный регистр входного блока — его
  // вернёт LowerReturn (R0).
  for (unsigned i = 0, e = ArgLocs.size(); i != e; ++i) {
    if (Ins[i].Flags.isSRet()) {
      Register Reg = FuncInfo->getSRetReturnReg();
      if (!Reg) {
        Reg = MF.getRegInfo().createVirtualRegister(getRegClassFor(MVT::i16));
        FuncInfo->setSRetReturnReg(Reg);
      }
      SDValue Copy = DAG.getCopyToReg(DAG.getEntryNode(), dl, Reg, InVals[i]);
      Chain = DAG.getNode(ISD::TokenFactor, dl, MVT::Other, Copy, Chain);
    }
  }

  return Chain;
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
// i16, кадровые узлы — SelectionDAGLegalize) и узлов с нелегальными
// ОПЕРАНДАМИ (BR_CC i32/i64, BRCOND с i1-условием, SETCC i32/i64 —
// типовой легализатор через LowerOperationWrapper: ветвление — E3.4,
// значение — отказ до E3.5). Пустой результат — «не хочу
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
  case ISD::BRCOND:
    // Типовая легализация, продвижение i1-условия: «brcond (setcc i32/i64)»
    // и «brcond (not (setcc i32/i64))» — целевой узел BR_CC_WIDE2/4
    // (E3.4, §7.4). Прочие условия — пустой результат: генерик
    // (ExpandBRCOND → BR_CC i16, путь E2.5).
    return lowerWideBrcond(Op, DAG, *this);
  case ISD::BR_CC:
    // i16 — псевдо-терминатор BRCC_* (CMP/BIT/TST + Bcc_cg); i32/i64 —
    // цепочка блоков пословных CMP (E3.4, §7.4; свёртки против нуля
    // сужают сравнение до i16 — тогда путь тот же).
    if (Op.getOperand(2).getValueType() != MVT::i16)
      return lowerWideBrCC(Op.getOperand(0),
                           cast<CondCodeSDNode>(Op.getOperand(1))->get(),
                           Op.getOperand(2), Op.getOperand(3),
                           Op.getOperand(4), DAG);
    return LowerBR_CC(Op, DAG);
  case ISD::SETCC:
    // i16 — ромб SELECT_cg; i32/i64 — копия SETCC' условия ветви или
    // значения → маркер CMP_WIDE2/4 (lowerWideSetcc): ветвь забирают
    // BRCOND/BR_CC, доживший до ISel маркер — честный отказ до E3.5.
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerSETCC(Op, DAG);
    return lowerWideSetcc(Op, DAG);
  case ISD::SELECT_CC:
    return LowerSELECT_CC(Op, DAG);
  case ISD::SHL:
  case ISD::SRA:
  case ISD::SRL:
    // i16 — libcall __ashlhi3…; сдвиги i32/i64 раскрываются раньше, на
    // типовой легализации (ReplaceNodeResults).
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerShiftLibCall(Op, DAG);
    return SDValue();
  case ISD::SDIVREM:
  case ISD::UDIVREM:
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerDIVREM(Op, DAG);
    return SDValue();
  case ISD::CTPOP:
  case ISD::CTLZ:
  case ISD::CTLZ_ZERO_POISON:
  case ISD::CTTZ:
  case ISD::CTTZ_ZERO_POISON:
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerBitCounting(Op, DAG);
    return SDValue();
  case ISD::UMULO:
  case ISD::SMULO:
    reportFatalMulOverflow(Op.getOpcode() == ISD::SMULO,
                           Op.getOperand(0).getValueType());
  case ISD::FRAMEADDR:
    return LowerFRAMEADDR(Op, DAG);
  case ISD::RETURNADDR:
    return LowerRETURNADDR(Op, DAG);
  case ISD::STACKSAVE:
    return LowerSTACKSAVE(Op, DAG);
  case ISD::STACKRESTORE:
    return LowerSTACKRESTORE(Op, DAG);
  case ISD::DYNAMIC_STACKALLOC:
    return LowerDYNAMIC_STACKALLOC(Op, DAG);
  case ISD::VASTART:
    // varargs (§7.7): va_list, VASTART/VAARG, clang ABI — этап E5.
    report_fatal_error("PDP11: va_start / varargs-функции будут реализованы "
                       "на этапе E5 (§7.7); см. PDP11-STATE.md §4");
  }
}

// Слова широкого целого значения (E3.3; little-endian: индекс 0 — младшее
// слово). Вызывается из типовой легализации (ReplaceNodeResults), поэтому
// строить узлы нелегального типа здесь можно: EXTRACT_ELEMENT для целых —
// это «srl + trunc» (§5 п.85 STATE), а сдвиг на константу, кратную ширине
// слова, раскладывается генериком пересылкой слов (Custom-действие сдвигов
// такие пропускает — case ISD::SHL в ReplaceNodeResults). Для i64 — каскад
// i64 → i32 → i16; константы сворачиваются в слова-константы.
static void getWideWords(SelectionDAG &DAG, SDValue V, unsigned NumWords,
                         SDValue *Words) {
  for (unsigned I = 0; I < NumWords; ++I) {
    SDValue Res = V;
    for (unsigned Half = NumWords / 2; Half > 0; Half /= 2)
      Res = DAG.getNode(
          ISD::EXTRACT_ELEMENT, SDLoc(V),
          EVT::getIntegerVT(*DAG.getContext(), Res.getValueSizeInBits() / 2),
          Res, DAG.getConstant((I / Half) & 1, SDLoc(V), MVT::i16));
    Words[I] = Res;
  }
}

// ADD/SUB i32/i64 (E3.3, §7.4): целевой узел ADD32/ADD64/SUB32/SUB64 —
// результат слова lo…hi, операнды — слова a0…, b0… (цепочки ADD/ADC и
// SUB/SBC строит EmitInstrWithCustomInserter; генерик-расщепление через
// UADDO/SETCC/zext длиннее и нецелево).
//   * вторая операнда — константа → форма …I (слова константы —
//     непосредственные операнды, нулевые слова пропускаются); для ADD
//     константа на первом месте меняется местами (коммутативность);
//   * «0 − x» (neg) и «c − x» — общая форма: нули материализуются «mov #0»
//     (цепочка COM/INC короче — кандидат E4).
static void lowerWideAddSub(SDNode *N, SmallVectorImpl<SDValue> &Results,
                            SelectionDAG &DAG) {
  SDLoc dl(N);
  EVT VT = N->getValueType(0);
  unsigned NumWords = VT.getSizeInBits() / 16;
  bool IsSub = N->getOpcode() == ISD::SUB;
  bool Is64 = NumWords == 4;
  bool Swap = !IsSub && isa<ConstantSDNode>(N->getOperand(0)) &&
              !isa<ConstantSDNode>(N->getOperand(1));
  SDValue A[4], B[4];
  getWideWords(DAG, N->getOperand(Swap ? 1 : 0), NumWords, A);
  getWideWords(DAG, N->getOperand(Swap ? 0 : 1), NumWords, B);
  bool ConstRHS = isa<ConstantSDNode>(N->getOperand(Swap ? 0 : 1));
  assert(
      (!ConstRHS || all_of(ArrayRef(B).take_front(NumWords),
                           [](SDValue W) { return isa<ConstantSDNode>(W); })) &&
      "PDP11: слова константы — константы");

  // Узел один на регистровую и непосредственную формы: слова-константы
  // второй операнды матчатся псевдо …I (i16imm), прочие — ADD32/SUB32/….
  unsigned Opc = IsSub ? (Is64 ? PDP11ISD::SUB64 : PDP11ISD::SUB32)
                       : (Is64 ? PDP11ISD::ADD64 : PDP11ISD::ADD32);

  SmallVector<SDValue, 8> Ops;
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(A[I]);
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(B[I]);
  SDValue Res =
      DAG.getNode(Opc, dl,
                  Is64 ? DAG.getVTList(MVT::i16, MVT::i16, MVT::i16, MVT::i16)
                       : DAG.getVTList(MVT::i16, MVT::i16),
                  Ops);
  // Контракт ReplaceNodeResults — по одному значению на результат исходного
  // узла (LegalizeTypes.cpp, CustomLowerNode: Results.size() ==
  // N->getNumValues()): слова упаковываются в BUILD_PAIR, легализатор
  // расщепляет его на те же слова (канон ARM ExpandREAD_REGISTER, AArch64).
  SDValue Pair;
  if (NumWords == 2) {
    Pair =
        DAG.getNode(ISD::BUILD_PAIR, dl, VT, Res.getValue(0), Res.getValue(1));
  } else {
    SDValue Lo = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Res.getValue(0),
                             Res.getValue(1));
    SDValue Hi = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Res.getValue(2),
                             Res.getValue(3));
    Pair = DAG.getNode(ISD::BUILD_PAIR, dl, VT, Lo, Hi);
  }
  Results.push_back(Pair);
}

// Ветвление по сравнению i32/i64 (E3.4, §7.4: «CMP старшего слова — со
// знаковым переходом; при равенстве — CMP следующего слова с беззнаковым»).
// Перехват на РАСШИРЕНИИ ОПЕРАНДОВ типовой легализации — раньше
// генерик-расщепления SETCC (IntegerExpandSetCCOperands), которое строит
// select_cc-дерево. Два входа (нижний строит узел, верхний — вход через
// BRCOND):
//   * константа на первом месте — поменять операнды местами (своп, не
//     инверсия — как EmitCMP);
//   * свёртки против 0/−1 — те же, что генерик делает для select по icmp
//     i32/i64 (libcalls.ll fcmp32/fcmp64): «slt/ge 0», «gt/le −1» — знак
//     живёт в старшем слове; «eq/ne 0» — OR всех слов. Сравнение сужается
//     до i16: узел BR_CC, дальше путь E2.5 (LowerBR_CC на операционной
//     легализации);
//   * иначе — целевой узел BR_CC_WIDE2/BR_CC_WIDE4 (слова a lo…hi, b
//     lo…hi; вторая операнда целиком константа → её слова imm: псевдо …I);
//     цепочку блоков строит EmitInstrWithCustomInserter.
static SDValue lowerWideBrCC(SDValue Chain, ISD::CondCode CC, SDValue LHS,
                             SDValue RHS, SDValue Dest,
                             SelectionDAG &DAG) {
  SDLoc dl(LHS);
  EVT VT = LHS.getValueType();
  assert((VT == MVT::i32 || VT == MVT::i64) &&
         "PDP11: Custom-действие BR_CC — только i32/i64");
  unsigned NumWords = VT.getSizeInBits() / 16;

  if (isa<ConstantSDNode>(LHS) && !isa<ConstantSDNode>(RHS)) {
    std::swap(LHS, RHS);
    CC = ISD::getSetCCSwappedOperands(CC);
  }

  SDValue A[4], B[4];
  getWideWords(DAG, LHS, NumWords, A);
  getWideWords(DAG, RHS, NumWords, B);
  auto *C = dyn_cast<ConstantSDNode>(RHS);
  assert(!C || all_of(ArrayRef(B).take_front(NumWords),
                      [](SDValue W) { return isa<ConstantSDNode>(W); }) &&
         "PDP11: слова константы — константы");

  SDValue NarrowL, NarrowR;
  if (C) {
    const APInt &V = C->getAPIntValue();
    if (((CC == ISD::SETLT || CC == ISD::SETGE) && V.isZero()) ||
        ((CC == ISD::SETGT || CC == ISD::SETLE) && V.isAllOnes())) {
      NarrowL = A[NumWords - 1];
      NarrowR = B[NumWords - 1];
    } else if ((CC == ISD::SETEQ || CC == ISD::SETNE) && V.isZero()) {
      NarrowL = A[0];
      for (unsigned I = 1; I < NumWords; ++I)
        NarrowL = DAG.getNode(ISD::OR, dl, MVT::i16, NarrowL, A[I]);
      NarrowR = B[0];
    }
  }
  if (NarrowL)
    return DAG.getNode(ISD::BR_CC, dl, MVT::Other, Chain,
                       DAG.getCondCode(CC), NarrowL, NarrowR, Dest);

  SmallVector<SDValue, 12> Ops = {Chain, Dest,
                                  DAG.getConstant(static_cast<int64_t>(CC),
                                                  dl, MVT::i16)};
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(A[I]);
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(B[I]);
  return DAG.getNode(NumWords == 4 ? PDP11ISD::BR_CC_WIDE4
                                   : PDP11ISD::BR_CC_WIDE2,
                     dl, MVT::Other, Ops);
}

// Вход через BRCOND (типовая легализация, продвижение i1-условия): когда
// истинный адресат ветви — следующий блок, построитель DAG инвертирует
// условие сам, и до DAGCombiner'а (который сворачивает в BR_CC только
// «brcond (setcc …)») дело не доходит. Распознаём широкое сравнение с
// инверсиями построителя:
//   (a) setcc a, b, cc                         — как есть;
//   (b) xor (setcc a, b, cc), −1               — NOT для icmp/fcmp;
//   (c) setcc (setcc a, b, cc), C∈{0,1}, eq|ne — «x ≠ 1»/«x = 0» для
//       прочих булевых (бит переполнения llvm.uadd.with.overflow): NOT при
//       (C = 1) ⟺ (ne).
// Итоговое условие снимает инверсию (getSetCCInverse).
//   * операнды i32/i64 — lowerWideBrCC;
//   * операнды f32/f64 («br (fcmp)»): сравнение с широкими операндами
//     появляется только из смягчения копии SETCC' (libcall сравнения +
//     «setcc (результат, 0)») — позже этого хука. Делаем то же смягчение
//     здесь штатным TargetLowering::softenSetCCOperands (генерик для копии
//     построил бы мёртвый дубликат вызова), а цепочку вызова явно встраиваем
//     в цепочку ветви: результат libcall'а — i32 → lowerWideBrCC (свёртки
//     против нуля дают «tst; bcc»); результат «двухвызовового» сравнения —
//     готовый флаг i16 → BR_CC i16;
//   * SETCC i16 и произвольное i1-условие — не наше: пустой результат,
//     генерик PromoteIntOp_BRCOND, путь E2.5 без изменений.
static SDValue lowerWideBrcond(SDValue Op, SelectionDAG &DAG,
                               const TargetLowering &TLI) {
  SDValue Cond = Op.getOperand(1);
  bool Invert = false;
  if (Cond->getOpcode() == ISD::XOR && isBitwiseNot(Cond)) {
    Invert = true;
    Cond = Cond->getOperand(0);
  }
  if (Cond->getOpcode() == ISD::SETCC) {
    SDValue Inner = Cond->getOperand(0);
    auto *C = dyn_cast<ConstantSDNode>(Cond->getOperand(1));
    ISD::CondCode OCC = cast<CondCodeSDNode>(Cond->getOperand(2))->get();
    if (Inner->getOpcode() == ISD::SETCC && C &&
        Inner->getValueType(0) == MVT::i1 && (C->isZero() || C->isOne()) &&
        (OCC == ISD::SETEQ || OCC == ISD::SETNE)) {
      Invert = C->isOne() == (OCC == ISD::SETNE);
      Cond = Inner;
    }
  }
  if (Cond->getOpcode() != ISD::SETCC)
    return SDValue();
  EVT VT = Cond->getOperand(0).getValueType();
  SDValue Chain = Op.getOperand(0);
  SDValue LHS = Cond->getOperand(0), RHS = Cond->getOperand(1);
  ISD::CondCode CC = cast<CondCodeSDNode>(Cond->getOperand(2))->get();
  if (Invert)
    CC = ISD::getSetCCInverse(CC, VT);
  if (VT == MVT::f32 || VT == MVT::f64) {
    TLI.softenSetCCOperands(DAG, VT, LHS, RHS, CC, SDLoc(Op),
                           Cond->getOperand(0), Cond->getOperand(1), Chain);
    if (!RHS.getNode()) {
      RHS = DAG.getConstant(0, SDLoc(Op), LHS.getValueType());
      CC = ISD::SETNE;
    }
    if (LHS.getValueType() != MVT::i32 && LHS.getValueType() != MVT::i64)
      return DAG.getNode(ISD::BR_CC, SDLoc(Op), MVT::Other, Chain,
                         DAG.getCondCode(CC), LHS, RHS, Op.getOperand(2));
    VT = LHS.getValueType();
  }
  if (VT != MVT::i32 && VT != MVT::i64)
    return SDValue();
  return lowerWideBrCC(Chain, CC, LHS, RHS, Op.getOperand(2), DAG);
}

// Копия SETCC' с широкими операндами (сюда LowerOperation(SETCC) для
// i32/i64 попадает только для неё): результат SETCC в DAG — i1 (нелегален),
// и типовая легализация сначала продвигает его в копию SETCC' (i16, те же
// операнды i32/i64), которая попадает в список работы независимо от того,
// жива ли она. Копию заменяем маркером CMP_WIDE2/CMP_WIDE4 — целевой узел с
// легальными словами операндов (CondCode, слова a lo…hi, слова b lo…hi;
// результат i16 фиктивен):
//   * условие ветви: BRCOND/BR_CC уже забраны lowerWideBrcond/lowerWideBrCC
//     по ИСХОДНОМУ узлу (i32-операнды); копия и всё, что генерик успел
//     надстроить над ней (продвижения NOT и т.п.), мертвы — маркер удаляется
//     вместе с ними. Анализировать читателей копии здесь нельзя: часть
//     исходных потребителей ещё не обработана легализатором, и «сейчас без
//     читателей» не значит «мёртвая» — иначе вместо диагностики был бы
//     молчаливый неверный код;
//   * значение (zext/sext/select/…): маркер доживает до ISel и получает
//     честный отказ до E3.5 (PDP11DAGToDAGISel::Select).
static SDValue lowerWideSetcc(SDValue Op, SelectionDAG &DAG) {
  SDNode *N = Op.getNode();
  SDLoc dl(Op);
  EVT VT = N->getOperand(0).getValueType();
  assert((VT == MVT::i32 || VT == MVT::i64) &&
         "PDP11: Custom-действие SETCC — только i32/i64");
  unsigned NumWords = VT.getSizeInBits() / 16;
  SDValue A[4], B[4];
  getWideWords(DAG, N->getOperand(0), NumWords, A);
  getWideWords(DAG, N->getOperand(1), NumWords, B);
  SmallVector<SDValue, 10> Ops = {N->getOperand(2)};
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(A[I]);
  for (unsigned I = 0; I < NumWords; ++I)
    Ops.push_back(B[I]);
  return DAG.getNode(NumWords == 4 ? PDP11ISD::CMP_WIDE4
                                   : PDP11ISD::CMP_WIDE2,
                     dl, Op.getValueType(), Ops);
}

// Точка входа Custom-легализации для узлов с НЕЛЕГАЛЬНЫМ РЕЗУЛЬТАТОМ
// (ADD/SUB, сдвиги и подсчёт битов i32/i64 — типовой легализатор
// ExpandIntegerResult → CustomLowerNode(LegalizeResult=true)). Базовая
// реализация — llvm_unreachable, поэтому переопределяем обязательно.
void PDP11TargetLowering::ReplaceNodeResults(
    SDNode *N, SmallVectorImpl<SDValue> &Results, SelectionDAG &DAG) const {
  EVT VT = N->getValueType(0);
  switch (N->getOpcode()) {
  case ISD::SHL:
  case ISD::SRA:
  case ISD::SRL: {
    // Счётчик — i16 (getShiftAmountTy) = int, как ждёт runtime.
    //
    // Сдвиг на константу, кратную ширине слова, — генерику (пустой
    // результат): ExpandShiftByConstant просто перекладывает слова, а
    // libcall превращал бы бесплатную пересылку в вызов. Именно так
    // SelectionDAG извлекает слова i32/i64 (EXTRACT_ELEMENT → srl+trunc)
    // — например, старшие слова результата libcall'а при возврате.
    // Прочие сдвиги — один вызов __ashlsi3/__ashrdi3… на весь сдвиг:
    // результат приходит словами R0, R1…, легализатор разделит его сам.
    // Цепочка пословной раскладки была бы длиннее (до 3 вызовов для i32,
    // 11 для i64). Команды и циклы SOB — E3.10–E3.12.
    if (auto *Amt = dyn_cast<ConstantSDNode>(N->getOperand(1)))
      if (Amt->getAPIntValue().urem(16) == 0)
        return;
    RTLIB::Libcall LC;
    switch (N->getOpcode()) {
    default:
      llvm_unreachable("PDP11: unexpected shift node");
    case ISD::SHL:
      LC = RTLIB::getSHL(VT);
      break;
    case ISD::SRA:
      LC = RTLIB::getSRA(VT);
      break;
    case ISD::SRL:
      LC = RTLIB::getSRL(VT);
      break;
    }
    SDValue Ops[2] = {N->getOperand(0), N->getOperand(1)};
    Results.push_back(
        makeLibCall(DAG, LC, VT, Ops, MakeLibCallOptions(), SDLoc(N)).first);
    return;
  }
  case ISD::CTPOP:
  case ISD::CTLZ:
  case ISD::CTLZ_ZERO_POISON: {
    // __popcountsi2/__popcountdi2, __clzsi2/__clzdi2: результат int (i16),
    // старшие слова нулевые.
    RTLIB::Libcall LC;
    if (N->getOpcode() == ISD::CTPOP)
      LC = RTLIB::getCTPOP(VT);
    else
      LC = VT == MVT::i64 ? RTLIB::CTLZ_I64 : RTLIB::CTLZ_I32;
    SDValue Ops[1] = {N->getOperand(0)};
    SDValue Res =
        makeLibCall(DAG, LC, MVT::i16, Ops, MakeLibCallOptions(), SDLoc(N))
            .first;
    Results.push_back(DAG.getNode(ISD::ZERO_EXTEND, SDLoc(N), VT, Res));
    return;
  }
  case ISD::CTTZ:
  case ISD::CTTZ_ZERO_POISON:
    Results.push_back(lowerCTTZWide(SDValue(N, 0), DAG));
    return;
  case ISD::UMULO:
  case ISD::SMULO:
    reportFatalMulOverflow(N->getOpcode() == ISD::SMULO, VT);
  case ISD::ADD:
  case ISD::SUB:
    // Действие Custom стоит только для i32/i64: целевой узел — слова
    // lo…hi (E3.3, §7.4).
    assert((VT == MVT::i32 || VT == MVT::i64) &&
           "PDP11: Custom-действие ADD/SUB — только i32/i64");
    lowerWideAddSub(N, Results, DAG);
    return;
  case ISD::SETCC:
    // Защитная ветвь: сюда попал бы только SETCC с нелегальным РЕЗУЛЬТАТОМ
    // (у i1-результата он продвигается генериком, Custom-действия на i1
    // нет). Реальный отказ за значение — PDP11DAGToDAGISel::Select (живой
    // маркер CMP_WIDE). BR_CC сюда попасть не может (результат — цепочка):
    // ветвление по сравнению i32/i64 перехватывает lowerWideBrCC (E3.4).
    reportFatalWideSetcc();
  default:
    break;
  }
  // Незарегистрированный Custom-узел с нелегальным результатом — не
  // маскировать (как и в базовом классе).
  llvm_unreachable("PDP11: Custom-легализация незарегистрированного узла");
}

//===----------------------------------------------------------------------===//
// Кадровые узлы (E2.6, §7.3/§7.4)
//===----------------------------------------------------------------------===//

// Слот адреса возврата: слово, на которое SP указывает при входе
// (JSR PC,f). FixedObject со смещением −2: eliminateFrameIndex даёт
// «StackSize(SP)» без FP (адрес возврата над кадром) и «2(R5)» с FP
// (FP указывает на слот сохранённого R5, адрес возврата — на слово выше).
SDValue
PDP11TargetLowering::getReturnAddressFrameIndex(SelectionDAG &DAG) const {
  MachineFunction &MF = DAG.getMachineFunction();
  int FI = MF.getFrameInfo().CreateFixedObject(2, -2, true);
  return DAG.getFrameIndex(FI, getPointerTy(DAG.getDataLayout()));
}

// Адрес кадра — копия FP (функции с FP) или SP.
SDValue PDP11TargetLowering::LowerFRAMEADDR(SDValue Op,
                                            SelectionDAG &DAG) const {
  MachineFunction &MF = DAG.getMachineFunction();
  MF.getFrameInfo().setFrameAddressIsTaken(true);

  EVT VT = Op.getValueType();
  SDLoc dl(Op);
  unsigned Depth = Op.getConstantOperandVal(0);
  if (Depth != 0)
    report_fatal_error("PDP11: llvm.frameaddress с depth != 0 не "
                       "поддерживается (§7.4)");
  Register FrameReg = MF.getSubtarget().getRegisterInfo()->getFrameRegister(MF);
  return DAG.getCopyFromReg(DAG.getEntryNode(), dl, FrameReg, VT);
}

// Адрес возврата (depth 0): слово над кадром.
SDValue PDP11TargetLowering::LowerRETURNADDR(SDValue Op,
                                             SelectionDAG &DAG) const {
  MachineFunction &MF = DAG.getMachineFunction();
  MF.getFrameInfo().setReturnAddressIsTaken(true);

  EVT VT = Op.getValueType();
  SDLoc dl(Op);
  unsigned Depth = Op.getConstantOperandVal(0);
  if (Depth != 0)
    report_fatal_error("PDP11: llvm.returnaddress с depth != 0 не "
                       "поддерживается (§7.4)");

  SDValue RetAddrFI = getReturnAddressFrameIndex(DAG);
  int FI = cast<FrameIndexSDNode>(RetAddrFI)->getIndex();
  return DAG.getLoad(VT, dl, DAG.getEntryNode(), RetAddrFI,
                     MachinePointerInfo::getFixedStack(MF, FI));
}

SDValue PDP11TargetLowering::LowerSTACKSAVE(SDValue Op,
                                            SelectionDAG &DAG) const {
  EVT PtrVT = getPointerTy(DAG.getDataLayout());
  return DAG.getCopyFromReg(Op.getOperand(0), SDLoc(Op), PDP11::R6, PtrVT);
}

SDValue PDP11TargetLowering::LowerSTACKRESTORE(SDValue Op,
                                               SelectionDAG &DAG) const {
  return DAG.getCopyToReg(Op.getOperand(0), SDLoc(Op), PDP11::R6,
                          Op.getOperand(1));
}

// Динамическая alloca (VLA, §7.3): «SP -= size», выравнивание до слова.
// Возвращается НОВЫЙ SP — адрес выделенного блока (стек растёт вниз).
// Размер обязан быть чётным (слова): если младший бит размера не известен
// как нулевой, размер округляется вверх «(size + 1) & −2» — узел AND с
// константой-маской селектируется в «bic #1,Rn» (E3.2: and с константой —
// BIC_ir с инверсией маски); для типичных VLA из i16-элементов (size =
// n·2) DAGCombiner доказывает чётность и узел AND не возникает.
SDValue PDP11TargetLowering::LowerDYNAMIC_STACKALLOC(SDValue Op,
                                                     SelectionDAG &DAG) const {
  SDLoc dl(Op);

  SDValue Chain = Op.getOperand(0);
  SDValue Size = Op.getOperand(1);
  MaybeAlign Alignment =
      cast<ConstantSDNode>(Op.getOperand(2))->getMaybeAlignValue();
  // Выравнивание больше слова (4, 8, …) — выравнивание SP маской: требует
  // AND (E3).
  if (Alignment && *Alignment > Align(2))
    report_fatal_error("PDP11: динамическая alloca с выравниванием > 2 — "
                       "этап E3 (требуется AND/BIC над SP); см. "
                       "PDP11-STATE.md §4");

  EVT PtrVT = Op.getValueType();

  // Нечётный размер → округление вверх до слова.
  if (!DAG.MaskedValueIsZero(Size, APInt::getLowBitsSet(16, 1))) {
    SDValue AdjSize = DAG.getNode(ISD::ADD, dl, PtrVT, Size,
                                  DAG.getConstant(1, dl, PtrVT));
    Size = DAG.getNode(ISD::AND, dl, PtrVT, AdjSize,
                       DAG.getSignedConstant(-2, dl, PtrVT));
  }

  SDValue SP = DAG.getCopyFromReg(Chain, dl, PDP11::R6, PtrVT);
  Chain = SP.getValue(1);

  SDValue NewSP = DAG.getNode(ISD::SUB, dl, PtrVT, SP, Size);

  Chain = DAG.getCopyToReg(Chain, dl, PDP11::R6, NewSP);
  SDValue Ops[2] = {NewSP, Chain};
  return DAG.getMergeValues(Ops, dl);
}

//===----------------------------------------------------------------------===//
// Ветвления и сравнения (E2.5, §12/§7.6; фикс дефекта E2.5)
//===----------------------------------------------------------------------===//

// ОПКОД Bcc_cg для целочисленного условия (прямое соответствие: флаги
// ставит «CMP src,dst» = src − dst, §1.3). BPL/BMI/BVC/BVS остаются для
// TST-условий N/V (E3+), из ISD::CondCode их никто не порождает.
static unsigned getBccOpcodeForCond(ISD::CondCode CC) {
  switch (CC) {
  default:
    llvm_unreachable("PDP11: некорректное целочисленное условие");
  case ISD::SETEQ:  return PDP11::BEQ_cg;
  case ISD::SETNE:  return PDP11::BNE_cg;
  case ISD::SETLT:  return PDP11::BLT_cg;
  case ISD::SETGE:  return PDP11::BGE_cg;
  case ISD::SETGT:  return PDP11::BGT_cg;
  case ISD::SETLE:  return PDP11::BLE_cg;
  case ISD::SETULT: return PDP11::BCS_cg;  // C = заём src<dst
  case ISD::SETUGE: return PDP11::BCC_cg;
  case ISD::SETUGT: return PDP11::BHI_cg;
  case ISD::SETULE: return PDP11::BLOS_cg;
  }
}

// Сравнение для ветвления/селекта: готовит операнды сравнения и TargetCC —
// ОПКОД Bcc_cg для PDP11ISD::BR_CC/SELECT_CC (конвенция Cond[0] с E2.3).
// Отдельного узла CMP с glue больше нет (фикс дефекта E2.5): копия phi
// или регаллокатора между CMP и Bcc молча подменяет флаги (MOV ставит
// N/Z), поэтому сравниваемые значения — операнды самого потребителя, а
// «сравнение + ветвь» селектируется ОДНИМ псевдо-терминатором
// BRCC_rr/BRCC_ir/BRCC_r/BRBIT_rr/BRBIT_ir (PDP11InstrCodeGen.td).
//   * константа — в ИСТОЧНИК («cmp #imm», режим 27): если RHS — ненулевая
//     константа, меняем операнды местами и инвертируем условие (флаги
//     станут RHS−LHS; канон MSP430 EmitCMP). Нулевые RHS не трогаем — их
//     забирают формы TST/BIT (§7.6/§9.1), своп разрушил бы их поддерево;
//   * соответствие условий прямое (getBccOpcodeForCond).
static void EmitCMP(SDValue &LHS, SDValue &RHS, SDValue &TargetCC,
                    ISD::CondCode CC, const SDLoc &dl, SelectionDAG &DAG) {
  if (isa<ConstantSDNode>(RHS) && !isNullConstant(RHS) &&
      !isa<ConstantSDNode>(LHS)) {
    std::swap(LHS, RHS);
    CC = ISD::getSetCCSwappedOperands(CC);
  }

  TargetCC = DAG.getConstant(getBccOpcodeForCond(CC), dl, MVT::i16);
}

// Условная ветвь (§12): i1 не материализуется (§7.6) — сравнение и Bcc в
// одном псевдо-терминаторе BRCC_*. Операнды: (Chain, CondCode, LHS, RHS,
// Dest) → (Chain, Dest, TargetCC, LHS, RHS).
SDValue PDP11TargetLowering::LowerBR_CC(SDValue Op, SelectionDAG &DAG) const {
  SDValue Chain = Op.getOperand(0);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(1))->get();
  SDValue LHS = Op.getOperand(2);
  SDValue RHS = Op.getOperand(3);
  SDValue Dest = Op.getOperand(4);
  SDLoc dl(Op);

  SDValue TargetCC;
  EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  return DAG.getNode(PDP11ISD::BR_CC, dl, MVT::Other, Chain, Dest, TargetCC,
                     LHS, RHS);
}

// Материализация setcc (§7.6): bool 0/1 — SELECT_CC(1, 0, cc, LHS, RHS);
// ромб вставит EmitInstrWithCustomInserter (SELECT_cg_*). Внутри
// ветвления сюда не попадаем — setcc поглощается BR_CC раньше
// (легализатор обходит пользователей раньше операндов).
SDValue PDP11TargetLowering::LowerSETCC(SDValue Op, SelectionDAG &DAG) const {
  SDValue LHS = Op.getOperand(0);
  SDValue RHS = Op.getOperand(1);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(2))->get();
  SDLoc dl(Op);

  SDValue TargetCC;
  EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  EVT VT = Op.getValueType();
  SDValue Ops[] = {DAG.getConstant(1, dl, VT), DAG.getConstant(0, dl, VT),
                   TargetCC, LHS, RHS};
  return DAG.getNode(PDP11ISD::SELECT_CC, dl, VT, Ops);
}

// Селект (SELECT → Expand → SELECT_CC): значения произвольные, условие —
// сравнение; ромб SELECT_cg_*.
SDValue PDP11TargetLowering::LowerSELECT_CC(SDValue Op,
                                             SelectionDAG &DAG) const {
  SDValue LHS = Op.getOperand(0);
  SDValue RHS = Op.getOperand(1);
  SDValue TrueV = Op.getOperand(2);
  SDValue FalseV = Op.getOperand(3);
  ISD::CondCode CC = cast<CondCodeSDNode>(Op.getOperand(4))->get();
  SDLoc dl(Op);

  SDValue TargetCC;
  EmitCMP(LHS, RHS, TargetCC, CC, dl, DAG);

  SDValue Ops[] = {TrueV, FalseV, TargetCC, LHS, RHS};
  return DAG.getNode(PDP11ISD::SELECT_CC, dl, Op.getValueType(), Ops);
}

// SELECT_cg_* → ромб CFG с PHI (§7.6, MSP430-канон Select16, но с
// ДВУМЯ промежуточными блоками): флаги ставит только терминатор thisMBB
// (фикс дефекта E2.5), phi-предки — отдельные блоки; live-out веги fastRA
// спиллит сразу после DEF (до BRCC — проверено на if/else):
//   thisMBB: BRCC_<cc>(сравнение) → copyT;  (fallthrough → copyF)
//   copyF:   (phi-копия ложного значения) — сквозной в merge
//   merge:   PHI [src@copyT, src2@copyF]; <хвост текущего блока>
//   copyT:   (phi-копия истинного значения); BR → merge
// Ветвь — «сравнение + B<cc>» одним псевдо-терминатором BRCC_* (условие —
// ОПКОД из $cc, TargetCC = опкод Bcc_cg, конвенция Cond[0]; операнды
// сравнения — $lhs/$rhs псевдо), без инверсии. Early Tail Duplication
// может убрать пустой copyT и направить BRCC прямо в merge — копия
// истинного значения тогда встаёт ПЕРЕД BRCC, т.е. до сравнения.
// Вызывается FinalizeISel — до RA.
//
// Двухинструкционные формы логики i16 (E3.2, §9) раскрываются здесь же, на
// месте, без новых блоков. ВАЖНО: функция ещё в SSA (PHIElimination и
// TwoAddressInstructionPass идут позже), поэтому двухадресные формы
// эмитятся с РАЗНЫМИ vreg dst/src — как обычный выход ISel: связка
// «%t = COPY %y; %t = COM_r %t» даёт два определения %t в SSA форме
// (MachineVerifier: «Multiple virtual register defs in SSA form»).
// Копии «t = COPY y», «dst = COPY x» вставит TwoAddressInstructionPass
// после выхода из SSA; убирают их коалесцер (-O2) и RegAllocFast по
// dead-копии (-O0) — в asm получается «com Rn; bic Rn, Rm».

// Многословные ADD/SUB i32/i64 (E3.3, §7.4) — псевдо ADD32/ADD64/SUB32/
// SUB64 и формы …I (вторая операнда — константа). Цепочка ровно по §7.4
// (ADC однооперандная: перенос, родившийся в слове I, вносится во ВСЕ
// старшие слова, и только затем слово I+1 прибавляется само):
//   a[0] += b[0];   для I = 1..n−1:  a[J] += C (J = I..n−1);  a[I] += b[I]
// = «ADD b0,a0; ADC a1; ADC a2; ADC a3; ADD b1,a1; ADC a2; ADC a3;
//    ADD b2,a2; ADC a3; ADD b3,a3». В форме …I нулевое слово константы
// не прибавляется — переноса нет, ADC над старшими словами не нужны.
// Результаты псевдо — итоговые vreg слов (replaceRegWith).
//
// Ветвление по сравнению i32/i64 (E3.4, §7.4) — псевдо BRCCW2/BRCCW2I/
// BRCCW4/BRCCW4I (целевой узел BR_CC_WIDE2/4 от lowerWideBrcond; операнды:
// $cc = ISD::CondCode, n слов a lo…hi, n слов b lo…hi (в …I — константы),
// $target). Псевдо завершает блок ISel парой с хвостовой ветвью
// построителя DAG: [BRCCW… → T; BR_cg → F]. Раскрывается ЦЕПОЧКОЙ блоков
// «CMP слова; Bcc» от старшего слова вниз, ровно ОДИН псевдо-терминатор
// BRCC_* на блок — все блоки анализируемы (BranchRelaxation релаксирует
// только анализируемое условие: fixupConditionalBranch). Для слова i —
// строгие условия Tcc («слово решает истину») и Fcc («решает ложь»):
//   C_i: [CMP a_i,b_i; B<Tcc> → T]   fallthrough — следующее слово
//   F_i: [CMP a_i,b_i; B<Fcc> → F]   fallthrough — следующее слово
// (F_i повторяет CMP: голый Bcc по флагам предшественника — форма дефекта
// E2.5, копии PHIElim встают и перед первым терминатором этого блока;
// слияние одинаковых CMP через fallthrough — кандидат E4). В младшем слове
// ровно одна ветвь: вторая вела бы туда же, куда fallthrough (исход «все
// слова равны»). Примеры (i32): slt — «cmp hi; blt T | cmp hi; bgt F |
// cmp lo; blo T | → F»; sle — «… | cmp lo; bhi F | → T»; eq — «cmp hi;
// bne F | cmp lo; bne F | → T».
//   * младшие слова сравниваются беззнаково (старшее — в исходном
//     условии), поэтому беззнаковые условия слов — только ult/ugt:
//     BCS/BHI (+ BNE для eq/ne);
//   * форма слова: b_i — регистр → BRCC_rr («cmp a,b»); ненулевая
//     константа → BRCC_ir («cmp #b,a», условие свопнуто — как EmitCMP);
//     нулевая → BRCC_r («tst a»); kill-флаги слов не переносятся (слово
//     читают два блока; флаги пересчитает RA);
//   * исход «все слова равны» — fallthrough последнего блока (в T или F);
//     туда же переезжает хвостовая ветвь ISel — последний блок цепочки
//     заканчивается парой [B → Y; BR_cg → X], как блок ISel (лишнюю «br на
//     следующий по layout» снимают проходы раскладки);
//   * PHI в адресатах: вход (Val, thisMBB) → по входу (Val, блок) на
//     каждый блок цепочки, ведущий в адресат; копии PHIElim встанут ПЕРЕД
//     BRCC-псевдо (инвариант E2.5);
//   * возвращает ПОСЛЕДНИЙ блок цепочки: FinalizeISel продолжает скан с
//     возвращённого блока, а хвостовая BR_cg блока MI уже переехала.
//
// Беззнаковая версия условия (для младших слов цепочки).
static ISD::CondCode getUnsignedCond(ISD::CondCode CC) {
  switch (CC) {
  case ISD::SETLT: return ISD::SETULT;
  case ISD::SETLE: return ISD::SETULE;
  case ISD::SETGT: return ISD::SETUGT;
  case ISD::SETGE: return ISD::SETUGE;
  default:        return CC;
  }
}

// Строгие условия слова: Tcc — «слово решает истину», Fcc — «слово решает
// ложь» (ISD::SETCC_INVALID — условия нет); равенство слов — к младшему.
static void getStrictConds(ISD::CondCode CC, ISD::CondCode &Tcc,
                           ISD::CondCode &Fcc) {
  bool U = ISD::isUnsignedIntSetCC(CC);
  ISD::CondCode LT = U ? ISD::SETULT : ISD::SETLT;
  ISD::CondCode GT = U ? ISD::SETUGT : ISD::SETGT;
  Tcc = Fcc = ISD::SETCC_INVALID;
  switch (CC) {
  default:
    llvm_unreachable("PDP11: некорректное целочисленное условие");
  case ISD::SETLT: case ISD::SETULT:
  case ISD::SETLE: case ISD::SETULE:
    Tcc = LT;
    Fcc = GT;
    break;
  case ISD::SETGT: case ISD::SETUGT:
  case ISD::SETGE: case ISD::SETUGE:
    Tcc = GT;
    Fcc = LT;
    break;
  case ISD::SETEQ:
    Fcc = ISD::SETNE;
    break;
  case ISD::SETNE:
    Tcc = ISD::SETNE;
    break;
  }
}

static MachineBasicBlock *emitWideBrccChain(MachineInstr &MI,
                                            MachineBasicBlock *BB,
                                            const TargetInstrInfo &TII) {
  MachineFunction &MF = *BB->getParent();
  const DebugLoc dl = MI.getDebugLoc();
  unsigned Opc = MI.getOpcode();
  bool IsImm = Opc == PDP11::BRCCW2I || Opc == PDP11::BRCCW4I;
  unsigned N = (Opc == PDP11::BRCCW4 || Opc == PDP11::BRCCW4I) ? 4 : 2;
  ISD::CondCode CC = static_cast<ISD::CondCode>(MI.getOperand(0).getImm());
  // Операнды: $cc, n слов a, n слов b, $target.
  MachineBasicBlock *T = MI.getOperand(1 + 2 * N).getMBB();
  assert(BB->succ_size() == 2 &&
         "PDP11: блок широкого сравнения — два преемника");
  MachineBasicBlock *F = *BB->succ_begin() == T ? *std::next(BB->succ_begin())
                                                : *BB->succ_begin();
  assert(T != F && "PDP11: адресаты широкого сравнения совпадают");

  // Хвостовая безусловная ветвь ISel ([BRCCW → T; BR_cg → F]).
  MachineBasicBlock::iterator TrailIt =
      std::next(MachineBasicBlock::iterator(MI));
  MachineInstr *TrailBR = nullptr;
  if (TrailIt != BB->end()) {
    assert(TrailIt->getOpcode() == PDP11::BR_cg &&
           TrailIt->getOperand(0).getMBB() == F &&
           std::next(TrailIt) == BB->end() &&
           "PDP11: за широким сравнением — только BR_cg на ложный путь");
    TrailBR = &*TrailIt;
  }

  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator InsertIt = std::next(BB->getIterator());
  // Размер кадра вызова — как у ромба селекта ниже (дефект (b),
  // PDP11-STATE-EN.md sec. 3.13): блок ветвления не бывает внутри callseq,
  // правило применяется всё равно.
  unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
  auto NewBlock = [&]() {
    MachineBasicBlock *NB = MF.CreateMachineBasicBlock(LLVM_BB);
    NB->setCallFrameSize(CallFrameSize);
    MF.insert(InsertIt, NB);
    return NB;
  };

  // «Все слова равны» — истина для eq/le/ge/ule/uge; исход — fallthrough
  // последнего блока (ложный путь иначе).
  bool EqTrue = CC == ISD::SETEQ || CC == ISD::SETLE || CC == ISD::SETGE ||
                CC == ISD::SETULE || CC == ISD::SETUGE;
  ISD::CondCode LowCC = getUnsignedCond(CC);

  SmallVector<MachineBasicBlock *, 8> Chain;     // блоки цепочки по порядку
  MachineBasicBlock *Outcome = EqTrue ? T : F;
  SmallVector<MachineBasicBlock *, 5> Preds[2];  // новые предки T и F

  for (unsigned I = N; I-- > 0;) {
    ISD::CondCode Tcc, Fcc;
    getStrictConds(I == N - 1 ? CC : LowCC, Tcc, Fcc);
    // В младшем слове ровно одна ветвь: вторая вела бы туда же, куда
    // fallthrough.
    if (I == 0) {
      if (EqTrue)
        Tcc = ISD::SETCC_INVALID;
      else
        Fcc = ISD::SETCC_INVALID;
    }
    const MachineOperand &A = MI.getOperand(1 + I);
    const MachineOperand &B = MI.getOperand(1 + N + I);
    bool BZero = IsImm && B.getImm() == 0;
    for (unsigned K = 0; K != 2; ++K) {
      ISD::CondCode WCC = K == 0 ? Tcc : Fcc;
      if (WCC == ISD::SETCC_INVALID)
        continue;
      MachineBasicBlock *Target = K == 0 ? T : F;
      MachineBasicBlock *NB = NewBlock();
      // Слово: регистр → BRCC_rr («cmp a,b»); нулевая константа → BRCC_r
      // («tst a»); прочая → BRCC_ir («cmp #b,a», условие свопнуто).
      MachineInstrBuilder BR =
          BuildMI(*NB, NB->end(), dl,
                  TII.get(!IsImm   ? PDP11::BRCC_rr
                          : BZero ? PDP11::BRCC_r
                                  : PDP11::BRCC_ir))
              .addImm(getBccOpcodeForCond(
                  !IsImm || BZero ? WCC : ISD::getSetCCSwappedOperands(WCC)));
      if (IsImm && !BZero)
        BR.addImm(B.getImm()); // BRCC_ir: $cc, #imm, $dst (константа — источник)
      BR.addReg(A.getReg());
      if (!IsImm)
        BR.addReg(B.getReg());
      BR.addMBB(Target);
      NB->addSuccessor(Target);
      Preds[K].push_back(NB);
      Chain.push_back(NB);
    }
  }

  // Сквозные переходы между блоками цепочки; последний блок: «все слова
  // равны» — в Outcome, туда же — хвостовая ветвь ISel (цель — Outcome).
  for (unsigned K = 0; K + 1 < Chain.size(); ++K)
    Chain[K]->addSuccessor(Chain[K + 1]);
  MachineBasicBlock *Last = Chain.back();
  if (TrailBR) {
    TrailBR->getOperand(0).setMBB(Outcome);
    Last->splice(Last->end(), BB, TrailIt, std::next(TrailIt));
  } else
    BuildMI(*Last, Last->end(), dl, TII.get(PDP11::BR_cg)).addMBB(Outcome);
  Last->addSuccessor(Outcome);
  Preds[EqTrue ? 0 : 1].push_back(Last);

  // thisMBB: единственный преемник — начало цепочки (сквозной).
  BB->removeSuccessor(T);
  BB->removeSuccessor(F);
  BB->addSuccessor(Chain[0]);

  // PHI в адресатах: вход из thisMBB — по входу (Val, блок) на каждый
  // новый предок адресата (removeSuccessor PHI не трогает).
  for (unsigned K = 0; K != 2; ++K) {
    MachineBasicBlock *X = K == 0 ? T : F;
    ArrayRef<MachineBasicBlock *> NewPreds = Preds[K];
    for (MachineInstr &Phi : X->phis()) {
      unsigned Idx;
      for (Idx = 2; Idx != Phi.getNumOperands() + 1; Idx += 2)
        if (Phi.getOperand(Idx).getMBB() == BB)
          break;
      if (Idx == Phi.getNumOperands() + 1)
        continue;
      Phi.getOperand(Idx).setMBB(NewPreds[0]);
      MachineOperand Val = Phi.getOperand(Idx - 1);
      for (unsigned J = 1, E = NewPreds.size(); J != E; ++J) {
        Phi.addOperand(MF, Val);
        Phi.addOperand(MF, MachineOperand::CreateMBB(NewPreds[J]));
      }
    }
  }

  MI.eraseFromParent();
  return Last;
}

MachineBasicBlock *PDP11TargetLowering::EmitInstrWithCustomInserter(
    MachineInstr &MI, MachineBasicBlock *BB) const {
  const TargetInstrInfo &TII = *BB->getParent()->getSubtarget().getInstrInfo();
  const DebugLoc dl = MI.getDebugLoc();
  MachineRegisterInfo &MRI = BB->getParent()->getRegInfo();

  // Форма BRCC_* для селект-ромба — по форме псевдо SELECT_cg_* (switch).
  unsigned BrccOpc;
  switch (MI.getOpcode()) {
  case PDP11::AND_rr: {
    // %dst = AND_rr %src1, %src2  →  x & y = x & ~(~y):
    //   %t = COM_r %src2 ; %dst = BIC_rr %src1, %t    (dst = x & ~t = x & y)
    Register Tmp = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
    BuildMI(*BB, MI, dl, TII.get(PDP11::COM_r), Tmp)
        .addReg(MI.getOperand(2).getReg());
    BuildMI(*BB, MI, dl, TII.get(PDP11::BIC_rr), MI.getOperand(0).getReg())
        .addReg(MI.getOperand(1).getReg())
        .addReg(Tmp);
    MI.eraseFromParent();
    return BB;
  }
  case PDP11::XOR_ir: {
    // %dst = XOR_ir %src1, imm  →  первый операнд XOR — только регистр:
    //   %t = MOV_ir imm ; %dst = XOR_rr %src1, %t
    Register Tmp = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
    BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_ir), Tmp).add(MI.getOperand(2));
    BuildMI(*BB, MI, dl, TII.get(PDP11::XOR_rr), MI.getOperand(0).getReg())
        .addReg(MI.getOperand(1).getReg())
        .addReg(Tmp);
    MI.eraseFromParent();
    return BB;
  }
  case PDP11::ADD32:
  case PDP11::ADD64:
  case PDP11::SUB32:
  case PDP11::SUB64:
  case PDP11::ADD32I:
  case PDP11::ADD64I: {
    // Операнды псевдо: n результатов lo…hi, n слов a, затем n слов b
    // (регистры; в ADD32I/ADD64I — константы).
    unsigned Opc = MI.getOpcode();
    bool IsSub = Opc == PDP11::SUB32 || Opc == PDP11::SUB64;
    bool IsImm = Opc == PDP11::ADD32I || Opc == PDP11::ADD64I;
    bool Is64 =
        Opc == PDP11::ADD64 || Opc == PDP11::SUB64 || Opc == PDP11::ADD64I;
    unsigned N = Is64 ? 4 : 2;
    unsigned BinOp = IsSub ? PDP11::SUB_rr : PDP11::ADD_rr;
    unsigned BinImm = PDP11::ADD_ir; // формы …I есть только у ADD
    unsigned CarryOp = IsSub ? PDP11::SBC_r : PDP11::ADC_r;

    // Слова с мёртвым результатом (например, от суммы i32 нужна только
    // младшая половина — «trunc i32 … to i16») не вычисляются: команды
    // ставят PSW, и DeadMachineInstructionElim их не удаляет
    // (MachineInstr::isDead: def зарезервированного регистра). Считаем
    // слова до последнего живого включительно: перенос мёртвого слова нужен
    // только старшим.
    unsigned Last = N;
    while (Last > 0 && MRI.use_nodbg_empty(MI.getOperand(Last - 1).getReg()))
      --Last;

    Register A[4];
    for (unsigned I = 0; I < N; ++I)
      A[I] = MI.getOperand(N + I).getReg();

    // Слово I: «a[I] += C» (ADC/SBC) либо «a[I] += b[I]» (ADD/SUB).
    // Двухадресные формы — dst свежий vreg (SSA): копию или переименование
    // выполнит TwoAddressInstructionPass (§3.7 п.2).
    auto AddCarry = [&](unsigned I) {
      Register T = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
      BuildMI(*BB, MI, dl, TII.get(CarryOp), T).addReg(A[I]);
      A[I] = T;
    };
    auto AddWord = [&](unsigned Op, const MachineOperand &Src, unsigned I) {
      Register T = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
      BuildMI(*BB, MI, dl, TII.get(Op), T).addReg(A[I]).add(Src);
      A[I] = T;
    };

    bool Carry = false;
    for (unsigned I = 0; I < Last; ++I) {
      // Перенос из предыдущего слова — во все слова I..Last−1.
      if (Carry) {
        for (unsigned J = I; J < Last; ++J)
          AddCarry(J);
        Carry = false;
      }
      const MachineOperand &Src = MI.getOperand(2 * N + I);
      // Нулевое слово константы: команды нет — переноса тоже.
      if (IsImm && Src.getImm() == 0)
        continue;
      if (IsImm)
        AddWord(BinImm, MachineOperand::CreateImm(Src.getImm()), I);
      else
        AddWord(BinOp, MachineOperand::CreateReg(Src.getReg(), false), I);
      Carry = true;
    }

    // Результаты псевдо — итоговые vreg слов.
    for (unsigned I = 0; I < N; ++I)
      MRI.replaceRegWith(MI.getOperand(I).getReg(), A[I]);
    MI.eraseFromParent();
    return BB;
  }
  case PDP11::BRCCW2:
  case PDP11::BRCCW2I:
  case PDP11::BRCCW4:
  case PDP11::BRCCW4I:
    // Цепочка блоков сравнения i32/i64 (E3.4) — см. emitWideBrccChain:
    // возвращает последний блок цепочки, не thisMBB.
    return emitWideBrccChain(MI, BB, TII);
  // Селект-ромб: форма BRCC повторяет форму сравнения псевдо.
  case PDP11::SELECT_cg_rr:
    BrccOpc = PDP11::BRCC_rr;
    break;
  case PDP11::SELECT_cg_ir:
    BrccOpc = PDP11::BRCC_ir;
    break;
  case PDP11::SELECT_cg_r:
    BrccOpc = PDP11::BRCC_r;
    break;
  case PDP11::SELECT_cg_bit_rr:
    BrccOpc = PDP11::BRBIT_rr;
    break;
  case PDP11::SELECT_cg_bit_ir:
    BrccOpc = PDP11::BRBIT_ir;
    break;
  default:
    llvm_unreachable("PDP11: неожиданный псевдо для кастом-вставки");
  }

  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator I = ++BB->getIterator();

  MachineFunction *F = BB->getParent();
  MachineBasicBlock *copyTMBB = F->CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *copyFMBB = F->CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *mergeMBB = F->CreateMachineBasicBlock(LLVM_BB);
  // Ромб внутри последовательности вызова (селект — аргумент вызова: планировщик
  // -O1+ ставит псевдо между ADJCALLSTACKDOWN и CALL): новые блоки входят с уже
  // выделенным кадром вызова и должны нести его размер (MachineBasicBlock::
  // CallFrameSize), иначе MachineVerifier после ISel (verifyStackFrame;
  // legacy-конвейер) падает: «Call frame size on entry does not match value
  // computed from predecessor» (дефект (b), PDP11-STATE-EN.md sec. 3.13). Канон
  // X86/RISCV/AVR: размер наследуется от точки вставки — обратный поиск
  // ADJCALLSTACKDOWN/UP в текущем блоке, иначе размер на входе текущего блока
  // (так второй ромб в той же последовательности — его голова лежит в блоке
  // слияния первого — тоже получает верное значение). На код не влияет: при
  // зарезервированном кадре PEI стирает псевдо и обнуляет атрибут; без резерва
  // (VLA) SPAdj из него не используется — кадр с FP (§7.3).
  unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
  copyTMBB->setCallFrameSize(CallFrameSize);
  copyFMBB->setCallFrameSize(CallFrameSize);
  mergeMBB->setCallFrameSize(CallFrameSize);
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

  // Ветвь «истина» — псевдо-терминатор «сравнение + B<cc>»: $cc (опкод
  // Bcc_cg, без инверсии) и операнды сравнения ($lhs/$rhs псевдо);
  // fallthrough — «ложь» (copyF — layout-приёмник).
  MachineInstrBuilder BR =
      BuildMI(*BB, BB->end(), dl, TII.get(BrccOpc)).add(MI.getOperand(3));
  for (unsigned I = 4, E = MI.getDesc().getNumOperands(); I != E; ++I)
    BR.add(MI.getOperand(I));
  BR.addMBB(copyTMBB);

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

//===----------------------------------------------------------------------===//
// Libcall'ы для операций без инструкций (E3.1, §11)
//===----------------------------------------------------------------------===//

// Сдвиг i16: один вызов __ashlhi3/__ashrhi3/__lshrhi3 (значение и счётчик —
// слова, результат — R0). Возвращается только значение вызова: цепочка
// начинается от входного узла функции и упорядочивается легализатором
// (как у generic-libcall'ов ExpandLibCall). Команды и циклы SOB — E3.10/11.
SDValue PDP11TargetLowering::LowerShiftLibCall(SDValue Op,
                                                SelectionDAG &DAG) const {
  RTLIB::Libcall LC;
  switch (Op.getOpcode()) {
  default:
    llvm_unreachable("PDP11: unexpected shift node");
  case ISD::SHL:
    LC = RTLIB::getSHL(MVT::i16);
    break;
  case ISD::SRA:
    LC = RTLIB::getSRA(MVT::i16);
    break;
  case ISD::SRL:
    LC = RTLIB::getSRL(MVT::i16);
    break;
  }
  SDValue Ops[2] = {Op.getOperand(0), Op.getOperand(1)};
  return makeLibCall(DAG, LC, MVT::i16, Ops, MakeLibCallOptions(), SDLoc(Op))
      .first;
}

// sdivrem/udivrem i16 — узел с двумя результатами (DAGCombiner объединяет
// sdiv и srem с общими операндами): MERGE_VALUES(sdiv, srem), каждый
// легализуется действием LibCall. Один DIV при +eis — E3.9.
SDValue
PDP11TargetLowering::LowerDIVREM(SDValue Op, SelectionDAG &DAG) const {
  bool IsSigned = Op.getOpcode() == ISD::SDIVREM;
  SDValue Ops[2] = {Op.getOperand(0), Op.getOperand(1)};
  SDValue Div = DAG.getNode(IsSigned ? ISD::SDIV : ISD::UDIV, SDLoc(Op),
                            MVT::i16, Ops);
  SDValue Rem = DAG.getNode(IsSigned ? ISD::SREM : ISD::UREM, SDLoc(Op),
                            MVT::i16, Ops);
  SDLoc dl(Op);
  return DAG.getMergeValues({Div, Rem}, dl);
}

// Подсчёт битов i16: имён для 16-битного типа нет, аргумент libcall'а —
// 32-битный (makeBitCountingLibCall):
//   ctpop16(x) = ctpop32(zext x);
//   ctlz16(x)  = ctlz32(zext x) − 16;
//   cttz16(x)  = ctpop32((x − 1) & ~x) — lowerCTTZ16.
SDValue PDP11TargetLowering::LowerBitCounting(SDValue Op,
                                              SelectionDAG &DAG) const {
  SDLoc dl(Op);
  SDValue X = Op.getOperand(0);
  switch (Op.getOpcode()) {
  default:
    llvm_unreachable("PDP11: unexpected bit-counting node");
  case ISD::CTPOP:
    return makeBitCountingLibCall(RTLIB::CTPOP_I32, X, DAG);
  case ISD::CTLZ:
  case ISD::CTLZ_ZERO_POISON:
    return DAG.getNode(ISD::SUB, dl, MVT::i16,
                       makeBitCountingLibCall(RTLIB::CTLZ_I32, X, DAG),
                       DAG.getConstant(16, dl, MVT::i16));
  case ISD::CTTZ:
  case ISD::CTTZ_ZERO_POISON:
    return lowerCTTZ16(X, DAG);
  }
}

// Расширение нулями i16 → {x, 0}: 32-битный аргумент libcall'а подсчёта
// битов без узла i32 (generic построил бы ZERO_EXTEND i32 — нелегальный
// тип на этапе легализации операций). Хук не получает ExtendKind, поэтому
// годится только для беззнакового расширения; прочие разбиения — generic.
bool PDP11TargetLowering::splitValueIntoRegisterParts(
    SelectionDAG &DAG, const SDLoc &DL, SDValue Val, SDValue *Parts,
    unsigned NumParts, MVT PartVT, std::optional<CallingConv::ID>) const {
  if (Val.getValueType() == MVT::i16 && PartVT == MVT::i16 && NumParts == 2) {
    Parts[0] = Val;
    Parts[1] = DAG.getConstant(0, DL, MVT::i16);
    return true;
  }
  return false;
}

// Вызов __popcountsi2/__clzsi2: единственный аргумент — 32-битный (хук
// splitValueIntoRegisterParts расширяет слово нулями), результат — int.
SDValue PDP11TargetLowering::makeBitCountingLibCall(RTLIB::Libcall LC,
                                                    SDValue X,
                                                    SelectionDAG &DAG) const {
  Type *ArgTys[1] = {Type::getInt32Ty(*DAG.getContext())};
  MakeLibCallOptions Opts;
  Opts.setOpsTypeOverrides(ArgTys);
  SDValue Ops[1] = {X};
  return makeLibCall(DAG, LC, MVT::i16, Ops, Opts, SDLoc(X)).first;
}

// cttz(x) = ctpop((x − 1) & ~x): изолируются биты младшей единицы и ниже.
// «(x − 1) & ~x» — andnot, одна команда BIC (E2.3). Для x = 0 даёт 16 —
// ширина типа, как ждёт llvm.cttz без poison.
SDValue PDP11TargetLowering::lowerCTTZ16(SDValue X, SelectionDAG &DAG) const {
  SDLoc dl(X);
  SDValue Dec = DAG.getNode(ISD::SUB, dl, MVT::i16, X,
                            DAG.getConstant(1, dl, MVT::i16));
  SDValue LowBits = DAG.getNode(ISD::AND, dl, MVT::i16, Dec,
                                DAG.getNOT(dl, X, MVT::i16));
  return makeBitCountingLibCall(RTLIB::CTPOP_I32, LowBits, DAG);
}

// cttz i32/i64 по словам (типовая легализация — здесь можно строить узлы
// нелегального типа):
//   cttz(x) = w0 ≠ 0 ? cttz(w0) : 16 + (w1 ≠ 0 ? cttz(w1) : 16 + (…))
// Для x = 0 получается 16·n — ширина типа. Тождество с одним вызовом
// (ctpop((x − 1) & ~x) целиком) требует вычитания i32/i64 с заёмом — оно
// появилось на E3.3 (SUB32/SUB64), но замена меняет CHECK libcalls.ll:
// кандидат E4.
// Результат — слово в младшей половине, старшие слова нулевые.
SDValue
PDP11TargetLowering::lowerCTTZWide(SDValue Op, SelectionDAG &DAG) const {
  SDLoc dl(Op);
  EVT VT = Op.getValueType();
  SDValue X = Op.getOperand(0);
  unsigned NumWords = VT.getSizeInBits() / 16;

  SDValue W[4];
  getWideWords(DAG, X, NumWords, W);

  SDValue Sixteen = DAG.getConstant(16, dl, MVT::i16);

  // Самое старшее слово: cttz(w[n−1]) (16, если и оно нулевое).
  SDValue Res = lowerCTTZ16(W[NumWords - 1], DAG);
  // Младшие слова: ненулевое слово даёт свой cttz, иначе к старшему
  // результату прибавляется ещё 16.
  for (unsigned I = NumWords - 1; I-- > 0;) {
    SDValue Else = DAG.getNode(ISD::ADD, dl, MVT::i16, Res, Sixteen);
    SDValue NonZero = DAG.getSetCC(
        dl, MVT::i16, W[I], DAG.getConstant(0, dl, MVT::i16), ISD::SETNE);
    Res = DAG.getSelect(dl, MVT::i16, NonZero, lowerCTTZ16(W[I], DAG), Else);
  }
  return DAG.getNode(ISD::ZERO_EXTEND, dl, VT, Res);
}
