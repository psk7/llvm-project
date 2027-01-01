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
// реализации (пустое имя) — честный отказ вместо разыменования nullptr.
// Сужение загрузки: с E3.6 — см. shouldReduceLoadWidth ниже.
// Операции без инструкций — libcall'ы (E3.1, §11): имена описывает
// PDP11SystemLibrary (llvm/include/llvm/IR/RuntimeLibcalls.td), здесь —
// только действия легализации: mul i16 — Custom при +mul (E3.7) или LibCall;
// div/rem i16 — LibCall (генерик), сдвиги,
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
// блоков «CMP слова; Bcc» собирает EmitInstrWithCustomInserter.
// Значение сравнения (E3.5, §7.4/§7.6): zext/sext/select/аргумент-результат
// i1 — узел SELECT_CC_WIDE («select_cc» с пословным сравнением: плечи —
// слова значений, 1/0 или −1/0 для материализации) → псевдо SELCCW*; та же
// цепочка блоков + ромб значений (PHI в merge). Хук known-bits объявляет
// узел значением 0/1 (снимает генерическую маску «and x, 1» промоции).
// Байтовые операции i8/i1 (E3.6, §7.4/§7.5): формы MOVB_rr/rm/mr/im —
// паттерны (sextload/anyext-загрузка байта, truncstore i8, расширение
// знака i8 в регистре); здесь — только действия легализации: zextload i8 →
// Expand («MOVB; BIC #177400»), загрузки i1 → Promote (байтовая загрузка);
// shouldReduceLoadWidth разрешает ТОЧНОЕ сужение слова до байта
// (sextload/zextload), anyext-сужение запрещено (слово читается словом);
// данные не требуют выравнивания (allowsMisalignedMemoryAccesses).
// Умножение i16 (E3.7, §8.3): при +mul (в т.ч. +eis) действие Custom —
// LowerOperation(MUL) строит узел PDP11ISD::MUL → формы MUL_rr/MUL_ir («mul
// src,Rodd», приёмник — нечётный регистр); без +mul — libcall __mulhi3.
// Полное произведение i16 (E3.8, §8.3): узел PDP11ISD::MUL_LOHI — два слова
// произведения со знаком (формы MUL_PAIR_rr/ir — «mul src,Reven», результат —
// пара GR32Pair). Строит его ТОЛЬКО целевой DAGCombine (PerformDAGCombine):
// «mul (sext i16 a), (sext i16 b)» i32/i64 — одна MUL вместо вызова
// __mulsi3 (zext/zext — старшее слово с поправками), и
// llvm.{s,u}mul.with.overflow.i16. Действия легализации не меняются: ISD-узлы
// MULHS/MULHU/*MUL_LOHI остаются Expand — их generic-создатели (BuildSDIV,
// expandMUL, expandMULO) проверяют isOperationLegalOrCustom и открываются
// лишь с Custom-действием, а тогда деление на константу пошло бы через mulh
// и пословные сдвиги (пересмотр — E4: и с командами E3.10 mulh-цепочки
// длиннее вызова).
// Умножение с переполнением i32/i64 (E3.14). i32: ReplaceNodeResults —
// произведение удвоенной ширины libcall'ом __muldi3 (lowerWideMulOverflow32),
// флаг — одно сравнение i32 старшей половины с нулём либо со знаком младшей;
// на любом CPU. i64: Expand — generic-раскладка типовой легализации (и
// знаковое, и беззнаковое: перекрёстные произведения половин суть UMULO i32,
// их принимает та же замена; 3-4 вызова __muldi3), на любом CPU.
// Деление i16 со знаком (E3.9, §8.3): при +eis SDIV/SREM — Custom, узел
// PDP11ISD::DIVREM (частное — sub_hi пары, остаток — sub_lo) → псевдо
// DIVMOD_rr/ir («mov делимое,Rodd; sxt Reven; div src,Reven»); без +eis —
// libcall'ы __divhi3/__modhi3. SDIVREM (DAGCombiner объединяет sdiv+srem с
// общими операндами) при +eis — тот же узел, одна команда. Деление i16
// «дешёвое» на любом CPU (isIntDivCheap): одна команда DIV или один
// libcall вместо генерических сдвиговых / умножательных
// последовательностей — DAGCombiner не строит их для sdiv/srem с
// константой (с E3.10 сдвиги на константу — команды, но DIV/libcall не
// длиннее), объединяет sdiv+srem с константным делителем в SDIVREM и НЕ
// строит проверку делимости «(x % C) == 0» через mul/rotr (до E3.10 та
// последовательность не выбиралась вовсе — «Cannot select: rotr», дефект
// generic-свёртки; теперь дороже libcall'а/DIV).
// udiv/urem — libcall при любом CPU (DIV знаковый); их свёртки
// («urem x, 2^k → and», «(x u% 2^k) == 0») не зависят от флага. Свёртка
// «x % -1» = 0, дававшаяся закрытым теперь генерическим путём, возвращена
// целевым DAGCombine (PerformDAGCombine, SREM).
// Сдвиги и вращения i16 (E3.10, §8.1): SHL/SRA/SRL (Custom с E3.1) и
// ROTL/ROTR (Custom с E3.10 — раньше Legal-по-умолчанию без паттерна: краш
// «Cannot select: i16 = rotl», владелец §4.5) снижает LowerShift —
// константа даёт ОДИН целевой узел SHLI/SRAI/SRLI/ROTLI/ROTRI → псевдо
// SHL16/SRA16/SRL16 (раскрытие ПОСЛЕ регаллокации, как DIVMOD — только там
// неразделима цепочка по N: «tst; sxt») или ROTL16/ROTR16 (custom-вставка:
// нужен временный регистр / нечётный регистр ASHC); переменная величина и
// класс цикла без EIS (E3.11) — узлы SHLV/SRAV/SRLV/ROTLV/ROTRV → псевдо с
// custom-вставкой emitShiftLoop: цикл SOB (без EIS) либо команды ASH/ASHC
// с регистровым счётчиком (+eis); вращение класса цикла без EIS — тот же
// цикл (ROTL16/ROTR16). Режим без циклов (-pdp11-shift-loops=false) —
// libcall / маскированная раскладка.
// Сдвиги i32/i64 (E3.12, §8.2): ReplaceNodeResults строит узлы SHL32/SRA32/
// SRL32, SHL64/SRA64/SRL64 (слова lo…hi; пересылка слов на 16·q — материал
// DAG, M = 1 — таблица i16) → псевдо с custom-вставкой emitWideShift:
// цепочка ×r (пока не длиннее цикла — по размеру), иначе цикл SOB с телом из
// цепочки, при +eis для i32 — «ashc #±r,Reven» над парой (форма
// ASHC_PAIR_ri); libcall — только режим без циклов / minsize (правила §8.1).
// Косвенные переходы (E3.13, §7.4/§12): brind — паттерн ISD формы JMP_r
// («jmp @Rn»); BR_JT/JumpTable — Custom: LowerJumpTable заворачивает
// таблицу в Wrapper, LowerBR_JT строит узел PDP11ISD::BR_JT → псевдо
// BR_JT; custom-вставка emitJumpTable — «asl Rt,Ridx; jmp @tbl(Rt)»
// (индекс ×2: таблица адресуется словами). Таблицу (слова адресов блоков,
// .rodata) печатает AsmPrinter общего кода; порог — умолчания LLVM.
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
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/KnownBits.h"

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

// llvm.{s,u}mul.with.overflow: узел I16 попадает в LowerOperation (а не в
// целевой DAGCombine, E3.8) на CPU без +mul — полного произведения 16×16
// нет (некому построить узел MUL_LOHI). Честный отказ: не хватает команды
// аппаратуры (вариант «полное произведение libcall'ом __mulsi3» — кандидат
// E4; i32/i64 компилируются на любом CPU — libcall __muldi3).
[[noreturn]] static void reportFatalMulOverflow(bool IsSigned) {
  report_fatal_error(
      Twine("PDP11: llvm.") + (IsSigned ? "s" : "u") +
      "mul.with.overflow.i16 требует команду MUL (+mul: -mcpu=vm1g или "
      "-mattr=+eis); см. PDP11-STATE.md §4.5");
}

// llvm.{s,u}mul.fix[.sat] (E3.14): умножение с фиксированной запятой ТЗ не
// описывает. Generic для i16 не умеет расширять i32-операнд масштаба («Do not
// know how to expand this operator's operand!»), для i32 с ненулевым
// масштабом падает assert легализатора («TableId should be non-zero»,
// LegalizeTypes.h:161) — на 32-битных целях масштаб (i32) легален, поэтому
// выше по течению этого не видели. Честный отказ вместо падения; масштаб 0
// без насыщения — это mul (свёртка generic сохранена). i64 оставлен generic:
// «школьное» разложение через __muldi3 компилируется.
[[noreturn]] static void reportFatalMulFix(unsigned Opcode) {
  const char *Name;
  switch (Opcode) {
  case ISD::SMULFIX:    Name = "smul.fix"; break;
  case ISD::UMULFIX:    Name = "umul.fix"; break;
  case ISD::SMULFIXSAT: Name = "smul.fix.sat"; break;
  default:              Name = "umul.fix.sat"; break;
  }
  report_fatal_error(
      Twine("PDP11: llvm.") + Name +
      " — умножение с фиксированной запятой не описано в ТЗ: честный отказ "
      "(i64 — generic через __muldi3); см. PDP11-STATE.md §4.5");
}

// «x * y с масштабом 0 без насыщения» — это просто mul (свёртка generic
// DAGCombiner, до легализации не срабатывает — сохранена в LowerOperation).
static bool isPlainMulFix(SDNode *N) {
  return N->getOpcode() != ISD::SMULFIXSAT &&
         N->getOpcode() != ISD::UMULFIXSAT &&
         N->getConstantOperandVal(2) == 0;
}

// Субтаргет вне конструктора (E3.9): hasEIS() нужен в LowerDIVREM; субтаргет
// один на TM (владелец lowering).
static bool hasEIS(const SelectionDAG &DAG) {
  return static_cast<const PDP11Subtarget &>(
             DAG.getMachineFunction().getSubtarget())
      .hasEIS();
}
static bool hasMUL(const SelectionDAG &DAG) {
  return static_cast<const PDP11Subtarget &>(
             DAG.getMachineFunction().getSubtarget())
      .hasMUL();
}

// Опция -pdp11-shift-loops (E3.11, §8.1): true (по умолчанию) — сдвиги и
// вращения i16 переменной величины и константы класса цикла (4..7, 12..14
// без EIS) — цикл SOB / команды EIS; false — libcall'ы, вращения —
// generic-раскладка or(shl,srl) с масками (EIS-формы опция не трогает).
// С E3.12 то же для сдвигов i32/i64: false — один libcall на весь сдвиг
// (цепочка, EIS-формы и величины с M = 1 остаются).
static cl::opt<bool> ShiftLoops(
    "pdp11-shift-loops",
    cl::desc("PDP-11: SOB loops for the i16/i32/i64 shifts and the i16 "
             "rotations by a variable amount and by the constants of the "
             "loop class"),
    cl::init(true), cl::Hidden);

// Число слов цикла SOB без сохранения счётчика (CSR): инициализация (2 —
// константа «mov #n,Rc»; 1 — регистр: копия, если величина жива после
// цикла; +2 у вращения — «bic #177760,Rc») + проверка нуля (0 / 2: «tst;
// beq») + тело (1: asl/asr; 2: srl/rotl; 3: rotr) + обратная ветвь (1:
// sob; на -O0 без слияния 3: dec; tst; bne).
static unsigned shiftLoopWords(unsigned Opc, bool ConstAmt) {
  const unsigned Body = Opc == ISD::SHL || Opc == ISD::SRA   ? 1
                        : Opc == ISD::SRL || Opc == ISD::ROTL ? 2
                                                              : 3;
  const unsigned Init =
      ConstAmt ? 2 : (Opc == ISD::ROTL || Opc == ISD::ROTR ? 3 : 1);
  return Init + (ConstAmt ? 0 : 2) + Body + 1;
}

// Цикл SOB или libcall: опция -pdp11-shift-loops; в функции с minsize
// libcall выбирается, только если он короче цикла (§8.1 п.1; оценки —
// PDP11Subtarget).
static bool useShiftLoop(const SelectionDAG &DAG, unsigned Opc,
                         bool ConstAmt) {
  if (!ShiftLoops)
    return false;
  const Function &F = DAG.getMachineFunction().getFunction();
  if (!F.hasMinSize())
    return true;
  const PDP11Subtarget &STI =
      DAG.getMachineFunction().getSubtarget<PDP11Subtarget>();
  return !STI.preferShiftLibcallForSize(
      shiftLoopWords(Opc, ConstAmt),
      ConstAmt ? PDP11Subtarget::ShiftLibcallWordsConst
               : PDP11Subtarget::ShiftLibcallWordsReg);
}

// Широкие сдвиги i32/i64 (E3.12, §8.2): числа слов и выбор формы. Величина
// n = 16·q + r: пересылка слов на q — материал DAG (без команд), сдвиг
// оставшихся M = N − q слов на r — таблица i16 (M = 1) либо целевой узел.
// Число слов цикла SOB без сохранения счётчика (CSR): инициализация (2 —
// константа «mov #r,Rc»; 3 — регистр: копия + «tst; beq») + тело (M слов,
// +1 «clc» у srl) + sob (1; на -O0 без слияния 3: dec; tst; bne).
static unsigned wideShiftLoopWords(unsigned Opc, unsigned M, bool ConstAmt) {
  return (ConstAmt ? 2 : 3) + M + (Opc == ISD::SRL ? 1 : 0) + 1;
}

// Цепочка ×r или цикл SOB (константа) — ПО РАЗМЕРУ (условие заказчика:
// цикл при n >= 4 не обязателен, берёт та форма, что короче; при равенстве
// — цепочка: без цикла и переносимых PHI, быстрее). Цепочка занимает
// r·(M + srl) слов (звено — слово, «clc» — слово на шаг у srl), цикл —
// wideShiftLoopWords + сохранение счётчика ShiftLoopSaveWords (типичный
// случай: слова результата — в caller-saved R0..R3, счётчику достаётся
// CSR). Итог: i32 без EIS — shl/sra r <= 3, srl r <= 2; i64 — r <= 2.
static unsigned wideShiftChainMax(unsigned Opc, unsigned M) {
  const unsigned Body = M + (Opc == ISD::SRL ? 1 : 0);
  return (wideShiftLoopWords(Opc, M, true) +
          PDP11Subtarget::ShiftLoopSaveWords) / Body;
}

// Оценка libcall'а i32/i64 (слова, без CSR; константы — PDP11Subtarget).
static unsigned shiftLibcallWords(unsigned NumWords, bool ConstAmt) {
  return NumWords == 4 ? (ConstAmt ? PDP11Subtarget::ShiftLibcallWords64Const
                                    : PDP11Subtarget::ShiftLibcallWords64Reg)
                       : (ConstAmt ? PDP11Subtarget::ShiftLibcallWords32Const
                                   : PDP11Subtarget::ShiftLibcallWords32Reg);
}

// Цикл SOB или libcall для широкого сдвига — те же правила, что useShiftLoop
// (опция -pdp11-shift-loops; minsize — libcall, только если короче цикла).
static bool useWideShiftLoop(const SelectionDAG &DAG, unsigned Opc,
                             bool ConstAmt, unsigned NumWords, unsigned M) {
  if (!ShiftLoops)
    return false;
  const Function &F = DAG.getMachineFunction().getFunction();
  if (!F.hasMinSize())
    return true;
  const PDP11Subtarget &STI =
      DAG.getMachineFunction().getSubtarget<PDP11Subtarget>();
  return !STI.preferShiftLibcallForSize(
      wideShiftLoopWords(Opc, M, ConstAmt),
      shiftLibcallWords(NumWords, ConstAmt));
}

// Сравнение i32/i64 как ЗНАЧЕНИЕ реализовано (E3.5: lowerWideSetcc /
// lowerWideSelectCC / ReplaceNodeResults). Защитная ветвь ReplaceNodeResults
// (SETCC с нелегальным РЕЗУЛЬТАТОМ) недостижима: результат SETCC в DAG — i1,
// его продвигает генерик (PromoteIntRes_SETCC), Custom-действия на i1 нет.
namespace llvm {
[[noreturn]] void reportFatalWideSetcc() {
  report_fatal_error(
      "PDP11: внутренняя ошибка — SETCC i32/i64 с нелегальным результатом "
      "(защитная ветвь ReplaceNodeResults); см. PDP11.md §7.4");
}
} // end namespace llvm

// Ветвление по сравнению i32/i64 и его значение — определения после
// getWideWords и prepareWideCmp: lowerWideBrCC — целевой узел BR_CC_WIDE2/4
// (ветвь), lowerWideBrcond — вход через BRCOND с i1-условием (setcc и
// инверсии setcc), lowerWideSetcc — копия SETCC' → узел материализации 0/1,
// lowerWideSelectCC — SELECT_CC с широкими операндами, lowerWideSelectCond —
// select/sext → i32/i64 (ReplaceNodeResults).
static SDValue lowerWideBrCC(SDValue Chain, ISD::CondCode CC, SDValue LHS,
                             SDValue RHS, SDValue Dest, SelectionDAG &DAG);
static SDValue lowerWideBrcond(SDValue Op, SelectionDAG &DAG,
                               const TargetLowering &TLI);
static SDValue lowerWideSetcc(SDValue Op, SelectionDAG &DAG);
static SDValue lowerWideSelectCC(SDValue Op, SelectionDAG &DAG);
static void lowerWideSelectCond(SDNode *N, SDValue Cond, SDValue TrueV,
                                SDValue FalseV,
                                SmallVectorImpl<SDValue> &Results,
                                SelectionDAG &DAG);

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
  // BlockAddress/JumpTable — Custom; LowerOperation заворачивает адрес в
  // PDP11ISD::Wrapper (канон MSP430). Обёртку снимают паттерны MOV_ir
  // («#sym», non-PIC) и SelectAddr (свёртка в @#A/X(R), §9.1).
  // PIC-варианты (rel 67) — §14.3/E7; ConstantPool — E3+ (на i16 пул не
  // возникает; продюсеров нет). JumpTable (E3.13): потребитель Wrapper'а
  // один — BR_JT (адрес таблицы в регистр не материализуется).
  setOperationAction(ISD::GlobalAddress,  MVT::i16, Custom);
  setOperationAction(ISD::ExternalSymbol, MVT::i16, Custom);
  setOperationAction(ISD::BlockAddress,   MVT::i16, Custom);
  setOperationAction(ISD::JumpTable,      MVT::i16, Custom);

  // Косвенные переходы (E3.13, §7.4/§12): brind — паттерн ISD формы JMP_r
  // («jmp @Rn»; действия не требует); BR_JT — Custom → узел
  // PDP11ISD::BR_JT → псевдо BR_JT (custom-вставка emitJumpTable). Какой
  // switch получает таблицу — умолчания TargetLoweringBase (4 случая,
  // плотность 10 %): целевых переопределений нет.
  setOperationAction(ISD::BR_JT, MVT::Other, Custom);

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
  //     того, жива ли она. lowerWideSetcc заменяет копию узлом
  //     SELECT_CC_WIDE2/4 с плечами 1/0 (легальные слова операндов): для
  //     условия ветви копия мертва (сравнение уже забрали BR_CC/BRCOND по
  //     исходному узлу), как значение узел — материализация 0/1 (цепочка
  //     блоков + ромб значений, E3.5). Генерик-расщепление
  //     IntegerExpandSetCCOperands не используется: строит select_cc-деревья
  //     вместо пословных CMP;
  //   * SELECT_CC {i32,i64} — Custom (E3.5): перехват на РАСШИРЕНИИ ОПЕРАНДОВ
  //     — select по icmp i32/i64 с плечами i16 и sext i1 → i16 приходят из
  //     DAGCombiner как SELECT_CC с широкими операндами и результатом i16 →
  //     lowerWideSelectCC: тот же узел с плечами селекта;
  //   * SELECT {i32,i64} — Custom (E3.5): перехват на РАСШИРЕНИИ РЕЗУЛЬТАТА
  //     (ReplaceNodeResults): select и sext → i32/i64 с условием «сравнение
  //     i32/i64» — ОДНА цепочка и PHI на каждое слово (формы узла M2/M4);
  //     иное условие (сравнение i16, произвольное булево) — пустой результат,
  //     генерик (ромбы по словам на значении 0/1).
  for (MVT VT : {MVT::i32, MVT::i64}) {
    setOperationAction(ISD::ADD,       VT, Custom);
    setOperationAction(ISD::SUB,       VT, Custom);
    setOperationAction(ISD::SETCC,     VT, Custom);
    setOperationAction(ISD::BR_CC,     VT, Custom);
    setOperationAction(ISD::SELECT_CC, VT, Custom);
    setOperationAction(ISD::SELECT,    VT, Custom);
  }

  // Операции без инструкций — libcall'ы (E3.1, §11; имена —
  // PDP11SystemLibrary в llvm/include/llvm/IR/RuntimeLibcalls.td).
  //   * mul i16 — при +mul (в т.ч. +eis; субтаргет известен в конструкторе
  //     — одна субтаргет на TM) команда MUL: действие Custom, LowerOperation
  //     строит узел PDP11ISD::MUL → формы MUL_rr/MUL_ir (E3.7, §8.3; MUL при
  //     +mul есть и без EIS — К1801ВМ1Г); без +mul — LibCall: генерик сам
  //     строит вызов __mulhi3;
  //   * sdiv/srem i16 — при +eis (субтаргет известен в конструкторе — одна
  //     субтаргет на TM) команда DIV: действие Custom, LowerDIVREM строит
  //     узел PDP11ISD::DIVREM → псевдо DIVMOD_rr/ir (E3.9, §8.3); без +eis
  //     — LibCall; udiv/urem i16 — LibCall при любом CPU (DIV знаковый,
  //     §8.3): генерик сам строит вызовы (__divhi3, __modhi3, __udivhi3,
  //     __umodhi3);
  //   * mul/div/rem i32/i64 — без изменений: тип Expand, генерик сам
  //     строит вызовы (__mulsi3, __divdi3…), когда имена описаны (expandMUL
  //     не строит «школьное» умножение из MUL i16: для этого нужны легальные
  //     или Custom MULHS/MULHU/SMUL_LOHI — ниже они Expand); при +mul
  //     «mul (sext i16 a), (sext i16 b)» перехватывает целевой DAGCombine
  //     до легализации (PerformDAGCombine, E3.8: одна MUL вместо __mulsi3).
  setOperationAction(ISD::MUL,  MVT::i16,
                     STI.hasMUL() ? Custom : LibCall);
  setOperationAction(ISD::SDIV, MVT::i16, STI.hasEIS() ? Custom : LibCall);
  setOperationAction(ISD::SREM, MVT::i16, STI.hasEIS() ? Custom : LibCall);
  setOperationAction(ISD::UDIV, MVT::i16, LibCall);
  setOperationAction(ISD::UREM, MVT::i16, LibCall);
  // Полное произведение i16 (E3.8) — ЦЕЛЕВОЙ узел MUL_LOHI, а ISD-узлы
  // MULHS/MULHU/SMUL_LOHI/UMUL_LOHI остаются Expand (не Legal и не Custom):
  // их создатели в generic-коде (BuildSDIV/BuildUDIV — mulh-цепочки деления
  // на константу, expandMUL — «школьное» разложение mul i32/i64, expandMULO)
  // проверяют isOperationLegalOrCustom, т.е. открываются ТОЛЬКО вместе с
  // Custom-действием, — а mulh-цепочки с пословными сдвигами всё равно
  // длиннее вызовов (пересмотр — E4). Узел MUL_LOHI строит сам целевой
  // DAGCombine
  // (setTargetDAGCombine ниже; PerformDAGCombine).
  setOperationAction({ISD::MULHS, ISD::MULHU, ISD::SMUL_LOHI, ISD::UMUL_LOHI},
                     MVT::i16, Expand);
  if (STI.hasMUL())
    setTargetDAGCombine({ISD::MUL, ISD::SMULO, ISD::UMULO});
  // «x % -1» = 0 — целевой DAGCombine (E3.9: генерический путь «x % C → x −
  // (x/C)·C», дававший эту свёртку, закрыт флагом isIntDivCheap ниже).
  setTargetDAGCombine({ISD::SREM});
  // Сдвиги: у скалярных SHL/SRA/SRL нет generic-libcall'а (действие
  // LibCall оставляет узел нелегальным, Expand — assert), поэтому Custom:
  // i16 — LowerShift (E3.10/E3.11, §8.1): константа — команды (узел SHLI/
  // SRAI/SRLI → псевдо SHL16/SRA16/SRL16), переменная величина и класс
  // цикла без EIS — цикл SOB / команды EIS (узлы …V → псевдо с
  // custom-вставкой), без циклов — makeLibCall (__ashlhi3…); i32/i64
  // (ReplaceNodeResults, E3.12) — узлы SHL32/…/SRL64 → псевдо с
  // custom-вставкой (цепочка / цикл SOB / «ashc» над парой при +eis),
  // libcall — только режим без циклов / minsize.
  // Вращения ROTL/ROTR i16 — тоже Custom (E3.10): Legal-по-умолчанию без
  // паттерна давало «Cannot select: i16 = rotl» (владелец §4.5); величина
  // вращения — по модулю 16.
  setOperationAction({ISD::SHL, ISD::SRA, ISD::SRL}, MVT::i16, Custom);
  setOperationAction({ISD::ROTL, ISD::ROTR}, MVT::i16, Custom);
  setOperationAction({ISD::SHL, ISD::SRA, ISD::SRL}, {MVT::i32, MVT::i64},
                     Custom);
  // Подсчёт битов: имён для i16 и для cttz нет (есть только __clzsi2/
  // __clzdi2 и __popcountsi2/__popcountdi2), а generic-раскладка i32/i64
  // строит ADD/SETCC-цепочки (каждое сравнение i32 — цепочка блоков, E3.5:
  // чистый расход команд). Custom:
  // ctpop/ctlz — libcall с результатом int; cttz — ctpop((x − 1) & ~x).
  setOperationAction(
      {ISD::CTPOP, ISD::CTLZ, ISD::CTLZ_ZERO_POISON, ISD::CTTZ,
       ISD::CTTZ_ZERO_POISON},
      MVT::i16, Custom);
  setOperationAction(
      {ISD::CTPOP, ISD::CTLZ, ISD::CTLZ_ZERO_POISON, ISD::CTTZ,
       ISD::CTTZ_ZERO_POISON},
      {MVT::i32, MVT::i64}, Custom);
  // sdivrem/udivrem i16 — Custom (с умолчанием Legal DAGCombiner объединяет
  // sdiv+srem с общим РЕГИСТРОВЫМ делителем в узел, который нечем раскрыть):
  // при +eis sdivrem — узел DIVREM, одна команда DIV (E3.9); иначе
  // (udivrem всегда; sdivrem без +eis) — sdiv + srem / udiv + urem (два
  // вызова), LowerDIVREM.
  setOperationAction({ISD::SDIVREM, ISD::UDIVREM}, MVT::i16, Custom);
  // Умножение с переполнением (llvm.{s,u}mul.with.overflow). i16 — Custom:
  // без +mul generic раскладывает по нелегальным i8-половинам (честный
  // отказ); при +mul узел из IR перехватывает целевой DAGCombine ДО
  // легализации (PerformDAGCombine, E3.8), а любой узел UMULO i16,
  // созданный generic-кодом, принимает LowerOperation — та же связка
  // MUL_LOHI (E3.14). i32 — Custom: произведение удвоенной ширины libcall'ом
  // __muldi3, одно сравнение i32 (lowerWideMulOverflow32, E3.14; generic
  // здесь предполагает легальные половины удвоенного типа — assert на
  // 16-битной цели). i64 — Expand: generic-раскладка (перекрёстные
  // произведения половин — UMULO i32, т.е. та же замена; 3-4 вызова
  // __muldi3), на любом CPU.
  setOperationAction({ISD::UMULO, ISD::SMULO}, MVT::i16, Custom);
  setOperationAction({ISD::UMULO, ISD::SMULO}, MVT::i32, Custom);
  setOperationAction({ISD::UMULO, ISD::SMULO}, MVT::i64, Expand);
  // Умножение с фиксированной запятой llvm.{s,u}mul.fix[.sat] (E3.14): вне
  // рамок ТЗ. Generic для i16 не умеет расширять i32-операнд масштаба («Do
  // not know how to expand this operator's operand!»), для i32 с ненулевым
  // масштабом — assert легализатора (на 16-битных целях не встречалось выше
  // по течению). Честный отказ с владельцем; масштаб 0 без насыщения — это
  // mul (свёртка generic сохранена). i64 оставлен generic: «школьное»
  // разложение через __muldi3 компилируется.
  setOperationAction({ISD::SMULFIX, ISD::UMULFIX, ISD::SMULFIXSAT,
                      ISD::UMULFIXSAT},
                     {MVT::i16, MVT::i32}, Custom);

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

  // Байтовые операции (E3.6, §7.5): MOVB — sextload/anyext-загрузка байта
  // (MOVB_rm), truncstore i8 (MOVB_mr/MOVB_im), расширение знака i8 в
  // регистре (MOVB_rr = sign_extend_inreg i8) — паттерны, без действий.
  // Целевые действия — только там, где одиночной команды нет:
  //   * zextload i8 → Expand: генерик строит «and (extload i8), 255» =
  //     «MOVB_rm; BIC #177400». Альтернатива «CLR R; BISB mem,R» короче на
  //     2 байта, но требует псевдо с инсертером и RMW-форму BISB с
  //     приёмником-регистром (старший байт не пишется, §7.5) — кандидат E4;
  //   * загрузки i1 (anyext/sext/zext) → Promote: генерик заменяет память
  //     i1 байтом (канон MSP430/AVR; значение i1 в памяти хранится байтом
  //     0/1 — записи генерик так и делает: «truncstore i1» → «truncstore
  //     i8 (and x, 1)»): anyext → «extload i8» + AssertZext i1 (одна
  //     MOVB), sext → «sign_extend_inreg (extload i8), i1», zext →
  //     «zextload i8» + AssertZext i1 — последнее попадает под Expand:
  //     «movb; bic #177400» (маска избыточна, но создаётся ПОСЛЕ всех
  //     свёрток, под AssertZext — узел прозрачен для селектора, паттерном
  //     маску не снять; кандидат E4 — класс «маска после булевого значения»).
  // i8↔i16 в регистрах — генерик: zext i8 = «and x, 255» (BIC_ir, E3.2),
  // sext i8 = sign_extend_inreg i8 (MOVB_rr), trunc i16→i8/i1 — тождество.
  setLoadExtAction(ISD::ZEXTLOAD, MVT::i16, MVT::i8, Expand);
  setLoadExtAction({ISD::EXTLOAD, ISD::SEXTLOAD, ISD::ZEXTLOAD}, MVT::i16,
                   MVT::i1, Promote);

  // Логика i16 (E3.2, §9): and/xor/not/bswap селектируются паттернами
  // PDP11InstrCodeGen.td без целевых действий — BIC_ir (инверсия маски),
  // псевдо AND_rr/XOR_ir (EmitInstrWithCustomInserter), XOR_rr, COM_r,
  // SWAB_r; i32/i64 and/or/xor — генерик-расщепление пословно.
  // Прочие целевые отклонения (владельцы): атомики (§7.4) — E4.
}

// Известные биты целевых узлов (E3.5): результат SELECT_CC_WIDE — одно из
// двух значений, бит известен, если он одинаково известен в обоих плечах.
// Для материализации 0/1 (плечи 1 и 0) старшие биты известны нулевыми —
// DAGCombiner убирает генерическую маску «and x, 1», которой типовая
// легализация обрастает промоцию zext i1 (SimplifyDemandedBits: «If the LHS
// already has zeros where RHSC does, this 'and' is dead»).
void PDP11TargetLowering::computeKnownBitsForTargetNode(
    const SDValue Op, KnownBits &Known, const APInt &DemandedElts,
    const SelectionDAG &DAG, unsigned Depth) const {
  Known.resetAll();
  // Индексы SDNode-операндов (результаты не считаются): t0..t{m-1},
  // f0..f{m-1}, $cc, … — для многорезультатных форм слово результата R
  // выбирает t_R и f_R.
  unsigned TIdx, FIdx;
  switch (Op.getOpcode()) {
  case PDP11ISD::SELECT_CC_WIDE2:
  case PDP11ISD::SELECT_CC_WIDE4:
    TIdx = 0;
    FIdx = 1;
    break;
  case PDP11ISD::SELECT_CC_WIDE2_M2:
  case PDP11ISD::SELECT_CC_WIDE4_M2:
    TIdx = Op.getResNo();
    FIdx = 2 + TIdx;
    break;
  case PDP11ISD::SELECT_CC_WIDE2_M4:
  case PDP11ISD::SELECT_CC_WIDE4_M4:
    TIdx = Op.getResNo();
    FIdx = 4 + TIdx;
    break;
  default:
    return;
  }
  KnownBits KT =
      DAG.computeKnownBits(Op.getNode()->getOperand(TIdx), DemandedElts, Depth + 1);
  KnownBits KF =
      DAG.computeKnownBits(Op.getNode()->getOperand(FIdx), DemandedElts, Depth + 1);
  Known.Zero = KT.Zero & KF.Zero;
  Known.One = KT.One & KF.One;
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

  // (E3.9b) Libcall ЧИСТОГО узла (sdiv/srem/mul/сдвиги…; CB == 0, цепочка —
  // входной узел: TargetLowering::makeLibCall «By default, the input chain
  // to this libcall is the entry node of the function») не упорядочен
  // относительно обращений к SP в теле функции — динамической alloca,
  // llvm.stacksave/stackrestore. Планировщик SDAG не учитывает зависимости
  // по физическим регистрам и вносил «SP −= size» (или чтение SP для
  // llvm.stacksave) ВНУТРЬ кадра вызова — между ADJCALLSTACKDOWN и CALL:
  // вызываемый читал стековый аргумент из VLA, а в цикле со
  // stacksave/stackrestore стек «утекал» по слову за итерацию (-O1+;
  // найдено симулятором E3.9). Такой вызов прицепляется после обращений к
  // SP (chainLibCallAfterSP — там же объяснение отсутствия циклов). Обычный
  // вызов IR приходит со своей цепочкой (порядок IR) — его не трогаем. На
  // MIR-уровне ничего не нужно: ADJCALLSTACKDOWN/UP и MOV_rsp объявлены с
  // R6, и планировщики сохраняют порядок обращений к SP относительно скобок.
  const bool IsPureLibCall = !CLI.CB;
  if (IsPureLibCall && Chain.getNode() == DAG.getEntryNode().getNode())
    Chain = chainLibCallAfterSP(DAG, CLI, Chain);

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
  // (E3.9b) конец последовательности — для снижаемых позже обращений к SP.
  if (IsPureLibCall)
    DAG.getMachineFunction()
        .getInfo<PDP11MachineFunctionInfo>()
        ->addLibcallEnd(Chain.getNode());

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

// Сужение загрузки (E2.7 → E3.6): байтовые загрузки есть (MOVB_rm, §7.5),
// поэтому ТОЧНОЕ сужение слова до байта разрешено (little-endian: байт
// лежит по младшему адресу):
//   * SEXTLOAD: «sign_extend_inreg (load i16), i8» → sextload i8 = одна
//     MOVB (иначе «MOV; MOVB_rr»); «sra (load i16), 8» → MOVB со смещением
//     1 (иначе libcall сдвига);
//   * ZEXTLOAD: «and (load i16), 255», «srl (load i16), 8» → байтовая
//     загрузка (действие Expand дорастит маску «and 255»).
// Сужение до ANYEXT-байта (NON_EXTLOAD/EXTLOAD: «trunc (load i16)»)
// остаётся ЗАПРЕЩЁННЫМ — слово читается словом. Причина не только
// традиция «стековый i8/i1-аргумент читается словом»: усечение
// продвинутого значения — тождество, и потребители видят всё слово;
// AssertZext i8 над zeroext-аргументом разрешает генерику сравнивать
// полные регистры без маски, а MOVB расширил бы знак байта ≥ 0200 —
// «icmp eq i8» стал бы неверным. (i1 — не «круглый» тип, DAGCombiner его
// не сужает; EXTLOAD с маской не встречается — проверка точная.)
bool PDP11TargetLowering::shouldReduceLoadWidth(
    SDNode *Load, ISD::LoadExtType ExtTy, EVT NewVT,
    std::optional<unsigned> ByteOffset) const {
  if (NewVT.getScalarSizeInBits() < 16) {
    if (NewVT.getScalarSizeInBits() != 8)
      return false;
    return ExtTy == ISD::SEXTLOAD || ExtTy == ISD::ZEXTLOAD;
  }
  return TargetLoweringBase::shouldReduceLoadWidth(Load, ExtTy, NewVT,
                                                    ByteOffset);
}

// Данные не требуют выравнивания (E3.6): слово читается и пишется с любого
// адреса (нечётность адреса имеет смысл только для выборки команд). Хук
// разрешает генерику доступы i16 с align 1 без раскладки в байты —
// раскладка «extload; zextload; shl 8; or» до E3.10 несёт libcall сдвига;
// memcpy/memset с align 1 идут словами (+ байтовый хвост нечётного
// размера). Скорость — как у выровненного (Fast = 1): и перекрывающиеся
// пары нечётного хвоста разрешены.
bool PDP11TargetLowering::allowsMisalignedMemoryAccesses(
    EVT VT, unsigned AddrSpace, Align Alignment,
    MachineMemOperand::Flags Flags, unsigned *Fast) const {
  if (Fast)
    *Fast = 1;
  return true;
}

// llvm.ctlz/cttz (см. объявление): целые типы, для которых есть libcall.
bool PDP11TargetLowering::isCheapToSpeculateCttz(Type *Ty) const {
  return Ty->isIntegerTy() && Ty->getIntegerBitWidth() <= 64;
}

bool PDP11TargetLowering::isCheapToSpeculateCtlz(Type *Ty) const {
  return Ty->isIntegerTy() && Ty->getIntegerBitWidth() <= 64;
}

// Сдвиги — команды (i16 — E3.10/E3.11, §8.1; i32/i64 — E3.12, §8.2), но
// генерические свёртки «значение сравнения через сдвиг» DAGCombiner'а всё
// равно дороже цепочки CMP/Bcc:
// «(x < 0) ? A : 0 → and (srl x, bw−1), A» (сюда попадает и
// материализация setcc 0/1, и «sext (setcc x, 0, lt)», и select по знаку),
// «x < 0x100000000 → (x >> 32) < 1», «select c, 16, 0 → shl c, 4»,
// smax/smin через sra. Канон MSP430 (там — своя граница по Amount):
// запрещаем все.
bool PDP11TargetLowering::shouldAvoidTransformToShift(EVT VT,
                                                      unsigned Amount) const {
  return true;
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

// Таблица переходов (E3.13, §7.4): TargetJumpTable → Wrapper — как адреса
// выше. Потребитель один — BR_JT (вставка emitJumpTable строит «jmp
// @tbl(R)» с символом таблицы; материализации адреса таблицы в регистр
// нет — резерв для PIC, §14.3/E7).
SDValue PDP11TargetLowering::LowerJumpTable(SDValue Op,
                                            SelectionDAG &DAG) const {
  const auto *JT = cast<JumpTableSDNode>(Op);
  EVT PtrVT = Op.getValueType();
  SDValue Result = DAG.getTargetJumpTable(JT->getIndex(), PtrVT);
  return DAG.getNode(PDP11ISD::Wrapper, SDLoc(Op), PtrVT, Result);
}

// Переход по таблице (E3.13, §7.4/§12): ISD::BR_JT (цепочка, таблица,
// индекс) → узел PDP11ISD::BR_JT (цепочка, индекс i16, Wrapper таблицы)
// → псевдо BR_JT. Индекс построитель DAG (SelectionDAGBuilder::
// visitJumpTableHeader) уже выразил как «значение − нижняя граница» (i16;
// диапазон проверен ветвью на default, либо default недостижим). Таблица
// адресуется СЛОВАМИ, а режим 7 считает X + R в байтах — умножение на 2
// ставит вставка (emitJumpTable, двухадресная форма asl), не DAG.
SDValue PDP11TargetLowering::LowerBR_JT(SDValue Op, SelectionDAG &DAG) const {
  SDValue Chain = Op.getOperand(0);
  SDValue Table = Op.getOperand(1);
  SDValue Index = Op.getOperand(2);
  assert(Index.getValueType() == MVT::i16 && "PDP11: BR_JT — индекс i16");
  // Легализация снижает операнды раньше пользователя — таблица уже
  // Wrapper; защита на случай иного порядка обхода.
  if (Table.getOpcode() == ISD::JumpTable)
    Table = LowerJumpTable(Table, DAG);
  return DAG.getNode(PDP11ISD::BR_JT, SDLoc(Op), MVT::Other, Chain, Index,
                     Table);
}

// Опережающее объявление (определение — после correctUnsignedHigh, ей нужна
// та): llvm.{s,u}mul.with.overflow.i16 при +mul — произведение + флаг.
static void buildMulOverflow16(SDNode *N, SelectionDAG &DAG, SDValue &Lo,
                               SDValue &Ovf);

// Точка входа Custom-легализации для узлов с ЛЕГАЛЬНЫМИ типами
// (GlobalAddress/ExternalSymbol/BlockAddress/JumpTable — адреса и таблица
// переходов, BR_CC/SETCC/SELECT_CC i16, BR_JT, кадровые узлы —
// SelectionDAGLegalize) и узлов с нелегальными
// ОПЕРАНДАМИ (BR_CC i32/i64, BRCOND с i1-условием, SETCC и SELECT_CC с
// операндами i32/i64 — типовой легализатор через LowerOperationWrapper:
// ветвление — E3.4, значение — E3.5). Пустой результат — «не хочу
// кастомизировать» → генерик (канон MSP430).
SDValue PDP11TargetLowering::LowerOperation(SDValue Op,
                                            SelectionDAG &DAG) const {
  // (E3.9b) Узел, для которого прямо здесь может строиться libcall: так
  // chainLibCallAfterSP узнаёт его точно (общему коду узел неизвестен —
  // там поиск по порядку IR). Предыдущее значение возвращается при выходе.
  struct LibcallNodeScope {
    PDP11MachineFunctionInfo *FI;
    SDNode *Prev;
    LibcallNodeScope(PDP11MachineFunctionInfo *F, SDNode *N)
        : FI(F), Prev(F->getLibcallNode()) {
      FI->setLibcallNode(N);
    }
    ~LibcallNodeScope() { FI->setLibcallNode(Prev); }
  };
  LibcallNodeScope Scope(
      DAG.getMachineFunction().getInfo<PDP11MachineFunctionInfo>(),
      Op.getNode());
  switch (Op.getOpcode()) {
  default:
    return SDValue();
  case ISD::GlobalAddress:
    return LowerGlobalAddress(Op, DAG);
  case ISD::ExternalSymbol:
    return LowerExternalSymbol(Op, DAG);
  case ISD::BlockAddress:
    return LowerBlockAddress(Op, DAG);
  case ISD::JumpTable:
    // Таблица переходов (E3.13): TargetJumpTable → Wrapper.
    return LowerJumpTable(Op, DAG);
  case ISD::BR_JT:
    // Переход по таблице (E3.13): узел PDP11ISD::BR_JT → псевдо BR_JT.
    return LowerBR_JT(Op, DAG);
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
    // i16 — ромб SELECT_cg; i32/i64 — копия SETCC' (zext i1 → значение 0/1,
    // i1-аргумент/возврат): lowerWideSetcc — узел «select_cc(1, 0)» с
    // пословным сравнением (E3.5); для условия ветви копия мертва.
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerSETCC(Op, DAG);
    return lowerWideSetcc(Op, DAG);
  case ISD::SELECT_CC:
    // Сравнение i16 — ромб SELECT_cg (E2.5); операнды i32/i64 при результате
    // i16 (select по icmp i32/i64, sext i1 → i16 из DAGCombiner) —
    // lowerWideSelectCC (E3.5): цепочка + ромб значений.
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerSELECT_CC(Op, DAG);
    return lowerWideSelectCC(Op, DAG);
  case ISD::SHL:
  case ISD::SRA:
  case ISD::SRL:
  case ISD::ROTL:
  case ISD::ROTR:
    // i16 — LowerShift (таблица §8.1, E3.10): команды / псевдо / libcall /
    // generic-раскладка; сдвиги i32/i64 раскрываются раньше, на типовой
    // легализации (ReplaceNodeResults, E3.12); вращения i32/i64 — generic
    // (пословная раскладка, узел не Custom).
    if (Op.getOperand(0).getValueType() == MVT::i16)
      return LowerShift(Op, DAG);
    return SDValue();
  case ISD::MUL:
    // i16 при +mul (Custom-действие — только тогда узел сюда попадает):
    // целевой узел PDP11ISD::MUL → формы MUL_rr/MUL_ir («mul src,Rodd»,
    // E3.7, §8.3). Умножение i8 приходит как mul продвинутых слов: младший
    // байт произведения верен при любых старших битах операндов. Полное
    // произведение (i32/i64 из 16-битных операндов) перехватывает
    // PerformDAGCombine до легализации (E3.8) — до действия не доходит.
    assert(Op.getValueType() == MVT::i16 &&
           "PDP11: Custom-действие MUL — только i16");
    return DAG.getNode(PDP11ISD::MUL, SDLoc(Op), Op.getValueType(),
                       Op.getOperand(0), Op.getOperand(1));
  case ISD::SDIV:
  case ISD::SREM:
    // i16 при +eis (Custom-действие — только тогда узел сюда попадает):
    // целевой узел PDP11ISD::DIVREM (E3.9, §8.3), значение 0 — частное,
    // 1 — остаток; второе значение мертво. Генерические свёртки DAGCombiner
    // (x/1, x/x; x/−1 → 0−x; x/MIN → select; известные неотрицательные
    // операнды → udiv) происходят ДО действия; деление на константу — в т.ч.
    // степень двойки — остаётся делением (isIntDivCheap ниже).
    assert(Op.getValueType() == MVT::i16 &&
           "PDP11: Custom-действие SDIV/SREM — только i16");
    return LowerDIVREM(Op, DAG).getValue(Op.getOpcode() == ISD::SREM);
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
    // Только i16 (i32 — ReplaceNodeResults, i64 — Expand). При +mul — та
    // же связка, что в DAGCombine (сюда попадает лишь узел, созданный
    // generic-кодом: из IR узел перехвачен до легализации); результат — узел
    // с теми же значениями (i16, i1): контракт LowerOperation для
    // многорезультатного узла (оп-легализатор заменяет все результаты).
    // Без +mul — честный отказ.
    assert(Op.getOperand(0).getValueType() == MVT::i16 &&
           "PDP11: Custom-действие UMULO/SMULO — только i16");
    if (hasMUL(DAG)) {
      SDValue Lo, Ovf;
      buildMulOverflow16(Op.getNode(), DAG, Lo, Ovf);
      return DAG.getNode(ISD::MERGE_VALUES, SDLoc(Op),
                         DAG.getVTList(MVT::i16, Op.getNode()->getValueType(1)),
                         Lo, Ovf);
    }
    reportFatalMulOverflow(Op.getOpcode() == ISD::SMULO);
  case ISD::SMULFIX:
  case ISD::UMULFIX:
  case ISD::SMULFIXSAT:
  case ISD::UMULFIXSAT:
    // i16 (E3.14): результат легальный, операнд масштаба i32 — нет, и
    // типовая легализация не расширяет его сама (Custom его перехватывает).
    // Масштаб 0 без насыщения — mul; иначе честный отказ (вне рамок ТЗ).
    assert(Op.getValueType() == MVT::i16 &&
           "PDP11: Custom-действие mul.fix в LowerOperation — только i16");
    if (isPlainMulFix(Op.getNode()))
      return DAG.getNode(ISD::MUL, SDLoc(Op), MVT::i16, Op.getOperand(0),
                         Op.getOperand(1));
    reportFatalMulFix(Op.getOpcode());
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

// Слова -> BUILD_PAIR (i32: пара; i64: две пары i32) — из отдельных слов
// (сдвиги i32/i64, E3.12) и из результатов узла (packWideWords).
static SDValue packWordList(SelectionDAG &DAG, const SDLoc &dl, EVT VT,
                            ArrayRef<SDValue> Words) {
  if (Words.size() == 2)
    return DAG.getNode(ISD::BUILD_PAIR, dl, VT, Words[0], Words[1]);
  SDValue Lo = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Words[0], Words[1]);
  SDValue Hi = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Words[2], Words[3]);
  return DAG.getNode(ISD::BUILD_PAIR, dl, VT, Lo, Hi);
}

// Контракт ReplaceNodeResults — по одному значению на результат исходного
// узла (LegalizeTypes.cpp, CustomLowerNode: Results.size() ==
// N->getNumValues()): слова упаковываются в BUILD_PAIR, легализатор
// расщепляет его на те же слова (канон ARM ExpandREAD_REGISTER, AArch64).
static SDValue packWideWords(SelectionDAG &DAG, const SDLoc &dl, EVT VT,
                             SDValue Res, unsigned NumWords) {
  SmallVector<SDValue, 4> Words;
  for (unsigned I = 0; I != NumWords; ++I)
    Words.push_back(Res.getValue(I));
  return packWordList(DAG, dl, VT, Words);
}

// Полное произведение i16 (E3.8, §8.3): операнд «mul i32/i64» как слово i16.
// Распознаётся до типовой легализации (PerformDAGCombine), по узлам:
// SIGN_EXTEND/ZERO_EXTEND (для знакового — и ANY_EXTEND, см. ниже) из
// значения не шире i16 (двойное расширение
// DAGCombiner сворачивает в один узел), загрузка i32/i64 с расширением
// (sextload/zextload i16 — так выглядит «sext (load i16)» после DAGCombine)
// либо константа, укладывающаяся в 16 бит со знаком (Signed) или без знака.
// Word — само слово i16: из расширения — его операнд (i8 достраивается до
// i16 тем же расширением), из загрузки — trunc (DAGCombiner сворачивает его
// обратно в узкую загрузку; на -O0 типовая легализация берёт младшее слово).
// ANY_EXTEND из <= i16 (и anyext-загрузка) считается знаковым операндом:
// DAGCombiner заменяет им sext, когда от произведения нужны только младшие
// 16 бит («trunc (mul (sext a), (sext b))»); младшее слово MUL_LOHI тогда
// точное (умножаются 16-битные регистры), старшее не используется.
static bool getMulOperandWord(SDValue Op, bool Signed, const SDLoc &dl,
                              SelectionDAG &DAG, SDValue &Word) {
  const unsigned Ext = Signed ? ISD::SIGN_EXTEND : ISD::ZERO_EXTEND;
  const bool IsExt =
      Op.getOpcode() == Ext || (Signed && Op.getOpcode() == ISD::ANY_EXTEND);
  if (IsExt && Op.getOperand(0).getValueType().bitsLE(MVT::i16)) {
    Word = Op.getOperand(0);
    if (Word.getValueType() != MVT::i16)
      Word = DAG.getNode(Signed ? ISD::SIGN_EXTEND : ISD::ZERO_EXTEND, dl,
                         MVT::i16, Word);
    return true;
  }
  if (auto *LN = dyn_cast<LoadSDNode>(Op))
    if (LN->getMemoryVT() == MVT::i16 &&
        (LN->getExtensionType() ==
             (Signed ? ISD::SEXTLOAD : ISD::ZEXTLOAD) ||
         (Signed && LN->getExtensionType() == ISD::EXTLOAD))) {
      Word = DAG.getNode(ISD::TRUNCATE, dl, MVT::i16, Op);
      return true;
    }
  auto *C = dyn_cast<ConstantSDNode>(Op);
  if (!C)
    return false;
  const APInt &V = C->getAPIntValue();
  if (!(Signed ? V.isSignedIntN(16) : V.isIntN(16)))
    return false;
  Word = DAG.getConstant(V.trunc(16), dl, MVT::i16);
  return true;
}

// Беззнаковое старшее слово из знакового: a_u·b_u = a_s·b_s + 2^16·(a<0 ? b :
// 0) + 2^16·(b<0 ? a : 0) (mod 2^32) — старшие слова складываются по модулю
// 2^16 (канон GCC umul<mode>3_highpart для процессоров только со знаковым
// умножением). Неотрицательный операнд (бит 15 известен нулевым) поправки не
// требует.
static SDValue correctUnsignedHigh(SelectionDAG &DAG, const SDLoc &dl,
                                   SDValue Hi, SDValue A, SDValue B) {
  SDValue Zero = DAG.getConstant(0, dl, MVT::i16);
  auto IsNeg = [&](SDValue X) {
    return DAG.getSetCC(dl, MVT::i1, X, Zero, ISD::SETLT);
  };
  if (DAG.ComputeMaxSignificantBits(A) > 15)
    Hi = DAG.getNode(ISD::ADD, dl, MVT::i16, Hi,
                     DAG.getSelect(dl, MVT::i16, IsNeg(A), B, Zero));
  if (DAG.ComputeMaxSignificantBits(B) > 15)
    Hi = DAG.getNode(ISD::ADD, dl, MVT::i16, Hi,
                     DAG.getSelect(dl, MVT::i16, IsNeg(B), A, Zero));
  return Hi;
}

// «mul i32/i64» двух 16-битных операндов (E3.8): узел MUL_LOHI — одна
// команда MUL вместо вызова __mulsi3/__muldi3. Результат — BUILD_PAIR из слов
// (i64 — расширение знака 32-битного произведения: SRA hi,15 либо нули;
// типовая легализация расщепит его на те же слова — packWideWords).
// Беззнаковые операнды — то же со старшим словом после поправок. Пустое
// значение — операнды не 16-битные (узел не трогается: libcall, как в
// generic).
static SDValue combineWideMul(SDNode *N, SelectionDAG &DAG) {
  EVT VT = N->getValueType(0);
  if (VT != MVT::i32 && VT != MVT::i64)
    return SDValue();
  SDLoc dl(N);
  SDValue A, B, Mul, Hi;
  bool Signed = true;
  if (getMulOperandWord(N->getOperand(0), true, dl, DAG, A) &&
      getMulOperandWord(N->getOperand(1), true, dl, DAG, B)) {
    Mul = DAG.getNode(PDP11ISD::MUL_LOHI, dl,
                      DAG.getVTList(MVT::i16, MVT::i16), A, B);
    Hi = Mul.getValue(1);
  } else if (getMulOperandWord(N->getOperand(0), false, dl, DAG, A) &&
             getMulOperandWord(N->getOperand(1), false, dl, DAG, B)) {
    Signed = false;
    Mul = DAG.getNode(PDP11ISD::MUL_LOHI, dl,
                      DAG.getVTList(MVT::i16, MVT::i16), A, B);
    Hi = correctUnsignedHigh(DAG, dl, Mul.getValue(1), A, B);
  }
  if (!Mul)
    return SDValue();
  SDValue Pair = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Mul.getValue(0),
                             Hi);
  if (VT == MVT::i32)
    return Pair;
  // i64: старшие слова — расширение знака 32-битного произведения: знак
  // слова hi (SRA hi,15) для знаковых операндов, нули — для беззнаковых
  // (копия слова hi ошибочна: 4 * 32767 = 0x0001FFFC даёт слова 0x0001).
  SDValue Up = Signed ? DAG.getNode(ISD::SRA, dl, MVT::i16, Hi,
                                    DAG.getShiftAmountConstant(15, MVT::i16, dl))
                      : DAG.getConstant(0, dl, MVT::i16);
  SDValue HiPair = DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i32, Up, Up);
  return DAG.getNode(ISD::BUILD_PAIR, dl, MVT::i64, Pair, HiPair);
}

// llvm.{s,u}mul.with.overflow.i16 при +mul (E3.8): произведение — узел
// MUL_LOHI (младшее слово), флаг переполнения — сравнение старшего слова со
// знаком младшего (SRA lo,15 = «tst; sxt») либо, для беззнакового, с нулём
// (старшее слово — с поправками). Флаг не используется — второе значение
// мёртвое (undef), произведение строит обычный mul i16. Два потребителя:
// целевой DAGCombine (узел из IR, до легализации) и LowerOperation (любой
// узел UMULO i16, созданный generic-кодом; сегодня легализатор таких не
// создаёт — половины i64 суть i32, их принимает lowerWideMulOverflow32;
// путь оставлен для целостности).
static void buildMulOverflow16(SDNode *N, SelectionDAG &DAG, SDValue &Lo,
                               SDValue &Ovf) {
  EVT VT = N->getValueType(0);
  EVT BitVT = N->getValueType(1);
  assert(VT == MVT::i16 && "PDP11: mul.with.overflow — только i16");
  SDLoc dl(N);
  bool Signed = N->getOpcode() == ISD::SMULO;
  SDValue A = N->getOperand(0);
  SDValue B = N->getOperand(1);
  if (!N->hasAnyUseOfValue(1)) {
    // Флаг не используется: второе значение (мёртвое) — undef.
    Lo = DAG.getNode(ISD::MUL, dl, VT, A, B);
    Ovf = DAG.getUNDEF(BitVT);
    return;
  }
  SDValue Mul = DAG.getNode(PDP11ISD::MUL_LOHI, dl,
                            DAG.getVTList(MVT::i16, MVT::i16), A, B);
  Lo = Mul.getValue(0);
  SDValue Hi = Mul.getValue(1);
  SDValue Ref;
  if (Signed) {
    Ref = DAG.getNode(ISD::SRA, dl, VT, Lo,
                      DAG.getShiftAmountConstant(15, VT, dl));
  } else {
    Hi = correctUnsignedHigh(DAG, dl, Hi, A, B);
    Ref = DAG.getConstant(0, dl, VT);
  }
  Ovf = DAG.getSetCC(dl, BitVT, Hi, Ref, ISD::SETNE);
}

// llvm.{s,u}mul.with.overflow.i32 (E3.14): произведение удвоенной ширины —
// libcall __muldi3 расширенных операндов (знаково для smul, нулями для umul;
// четыре слова-половины i32 как четыре аргумента i32 — раскладка стека та же,
// что у двух i64: lo, hi, lo, hi), флаг — старшая половина произведения
// против нуля (umul) либо против расширения знака младшей половины (smul:
// «tst; sxt» младшего слова в обоих словах) — одно сравнение i32 (цепочка
// E3.4/E3.5). Generic так умеет только для знакового (forceExpandWideMUL) и
// предполагает легальные половины удвоенного типа (на 16-битной цели —
// assert SplitInteger); беззнаковому нужны полные произведения половин
// (команда MUL). Эту же замену получает каждый узел UMULO i32, созданный
// легализатором в generic-раскладке беззнакового i64 (половины i64 — i32).
// Контракт ReplaceNodeResults: значение 0 — младшая половина
// (i32: BUILD_PAIR слов, расщепит типовая легализация), значение 1 — флаг i1.
static void lowerWideMulOverflow32(SDNode *N,
                                   SmallVectorImpl<SDValue> &Results,
                                   SelectionDAG &DAG,
                                   const TargetLowering &TLI) {
  EVT VT = MVT::i32;
  SDLoc dl(N);
  bool Signed = N->getOpcode() == ISD::SMULO;
  SDValue A = N->getOperand(0);
  SDValue B = N->getOperand(1);
  SDValue Zero = DAG.getConstant(0, dl, VT);
  SDValue Sign = DAG.getShiftAmountConstant(31, VT, dl);
  SDValue AHi = Signed ? DAG.getNode(ISD::SRA, dl, VT, A, Sign) : Zero;
  SDValue BHi = Signed ? DAG.getNode(ISD::SRA, dl, VT, B, Sign) : Zero;
  SDValue Ops[4] = {A, AHi, B, BHi};
  TargetLowering::MakeLibCallOptions CallOptions;
  CallOptions.setIsSigned(Signed);
  CallOptions.setIsPostTypeLegalization(true);
  SDValue Ret =
      TLI.makeLibCall(DAG, RTLIB::MUL_I64, MVT::i64, Ops, CallOptions, dl)
          .first;
  // Результат после типовой легализации — MERGE_VALUES четырёх слов i16
  // (IsPostTypeLegalization): lo…hi.
  assert(Ret->getOpcode() == ISD::MERGE_VALUES && Ret->getNumValues() == 4 &&
         "PDP11: __muldi3 — четыре слова");
  SDValue Lo32 = packWordList(DAG, dl, VT,
                              {Ret.getOperand(0), Ret.getOperand(1)});
  SDValue Hi32 = packWordList(DAG, dl, VT,
                              {Ret.getOperand(2), Ret.getOperand(3)});
  SDValue Ovf;
  if (!N->hasAnyUseOfValue(1)) {
    Ovf = DAG.getUNDEF(N->getValueType(1));
  } else {
    SDValue Ref;
    if (Signed) {
      // Знак младшей половины (бит 31 -- старший бит слова 1), расширенный на
      // оба слова: «tst; sxt» этого слова. (Слово 0 -- ошибка первой сборки,
      // пойманная симулятором: бит 15 -- это не знак i32.)
      SDValue N16 = DAG.getNode(ISD::SRA, dl, MVT::i16, Ret.getOperand(1),
                                DAG.getShiftAmountConstant(15, MVT::i16, dl));
      Ref = packWordList(DAG, dl, VT, {N16, N16});
    } else {
      Ref = Zero;
    }
    Ovf = DAG.getSetCC(dl, N->getValueType(1), Hi32, Ref, ISD::SETNE);
  }
  Results.push_back(Lo32);
  Results.push_back(Ovf);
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
  Results.push_back(packWideWords(DAG, dl, VT, Res, NumWords));
}

// Подготовка широкого сравнения (общее для ветви — E3.4 — и значения — E3.5):
//   * константа на первом месте меняется местами (своп, не инверсия — как
//     EmitCMP; у BR_CC это делает DAGCombiner/построитель);
//   * слова операндов — A/B (индекс 0 — младшее; константы сворачиваются в
//     слова-константы);
//   * свёртки против 0/−1 — те же, что генерик делает для select по icmp
//     i32/i64 (libcalls.ll fcmp32/fcmp64): «slt/ge 0», «gt/le −1» — знак
//     живёт в старшем слове; «eq/ne 0» — OR всех слов. Сравнение сужается
//     до i16: возвращается true, NarrowL/NarrowR — операнды сравнения i16,
//     дальше путь E2.5 (BR_CC/SELECT_CC i16 на операционной легализации),
//     без цепочки.
static bool prepareWideCmp(SelectionDAG &DAG, SDValue &LHS, SDValue &RHS,
                           ISD::CondCode &CC, unsigned NumWords, SDValue *A,
                           SDValue *B, SDValue &NarrowL, SDValue &NarrowR) {
  SDLoc dl(LHS);
  if (isa<ConstantSDNode>(LHS) && !isa<ConstantSDNode>(RHS)) {
    std::swap(LHS, RHS);
    CC = ISD::getSetCCSwappedOperands(CC);
  }

  getWideWords(DAG, LHS, NumWords, A);
  getWideWords(DAG, RHS, NumWords, B);
  auto *C = dyn_cast<ConstantSDNode>(RHS);
  assert(
      (!C || all_of(ArrayRef<SDValue>(B, NumWords),
                    [](SDValue W) { return isa<ConstantSDNode>(W); })) &&
      "PDP11: слова константы — константы");

  NarrowL = NarrowR = SDValue();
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
  return NarrowL.getNode() != nullptr;
}

// Ветвление по сравнению i32/i64 (E3.4, §7.4: «CMP старшего слова — со
// знаковым переходом; при равенстве — CMP следующего слова с беззнаковым»).
// Перехват на РАСШИРЕНИИ ОПЕРАНДОВ типовой легализации — раньше
// генерик-расщепления SETCC (IntegerExpandSetCCOperands), которое строит
// select_cc-дерево. Два входа (нижний строит узел, верхний — вход через
// BRCOND):
//   * подготовка prepareWideCmp (своп константы; свёртки против 0/−1
//     сужают сравнение до i16: узел BR_CC, путь E2.5);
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

  SDValue A[4], B[4], NarrowL, NarrowR;
  if (prepareWideCmp(DAG, LHS, RHS, CC, NumWords, A, B, NarrowL, NarrowR))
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

// Целевой узел «select_cc с пословным сравнением» (E3.5): m результатов
// (слова истинного значения t, слова ложного f — по m), условие всего
// сравнения (i16-константа ISD::CondCode, как у BR_CC_WIDE), слова a lo…hi,
// слова b lo…hi. Профили точные: 2/4 слова × 1/2/4 результата.
static SDValue buildWideSelectNode(SelectionDAG &DAG, const SDLoc &dl,
                                   unsigned NumWords, unsigned NumResults,
                                   ISD::CondCode CC, ArrayRef<SDValue> T,
                                   ArrayRef<SDValue> F, const SDValue *A,
                                   const SDValue *B) {
  static const unsigned Tab[2][3] = {
      {PDP11ISD::SELECT_CC_WIDE2, PDP11ISD::SELECT_CC_WIDE2_M2,
       PDP11ISD::SELECT_CC_WIDE2_M4},
      {PDP11ISD::SELECT_CC_WIDE4, PDP11ISD::SELECT_CC_WIDE4_M2,
       PDP11ISD::SELECT_CC_WIDE4_M4}};
  unsigned Opc =
      Tab[NumWords == 4][NumResults == 4 ? 2 : NumResults == 2 ? 1 : 0];
  SmallVector<SDValue, 24> Ops;
  for (SDValue V : T)
    Ops.push_back(V);
  for (SDValue V : F)
    Ops.push_back(V);
  Ops.push_back(DAG.getConstant(static_cast<int64_t>(CC), dl, MVT::i16));
  for (unsigned I = 0; I != NumWords; ++I)
    Ops.push_back(A[I]);
  for (unsigned I = 0; I != NumWords; ++I)
    Ops.push_back(B[I]);
  EVT VTs[4] = {MVT::i16, MVT::i16, MVT::i16, MVT::i16};
  return DAG.getNode(Opc, dl, DAG.getVTList(ArrayRef(VTs, NumResults)), Ops);
}

// Копия SETCC' с широкими операндами (сюда LowerOperation(SETCC) для i32/i64
// попадает только для неё): результат SETCC в DAG — i1 (нелегален), и
// типовая легализация сначала продвигает его в копию SETCC' (i16, те же
// операнды i32/i64), которая попадает в список работы независимо от того,
// жива ли она. Копия заменяется узлом «select_cc(1, 0)» с пословным
// сравнением (E3.5) — значением сравнения 0/1:
//   * условие ветви: BRCOND/BR_CC уже забраны lowerWideBrcond/lowerWideBrCC
//     по ИСХОДНОМУ узлу; копия и всё, что генерик успел надстроить над ней,
//     мертвы — узел умирает вместе с ними. Анализировать читателей копии
//     здесь нельзя: обход снизу вверх, «сейчас без читателей» ≠ «мёртвая»;
//   * значение (zext, i1-аргумент/возврат, булевы операции): zext i1 → i16
//     генерик обрастает маской «and x, 1» (промоция ZERO_EXTEND) — её
//     снимает DAGCombiner через computeKnownBitsForTargetNode (узел — 0/1);
//     в ISel узел матчится псевдо SELCCW* (цепочка + ромб значений).
static SDValue lowerWideSetcc(SDValue Op, SelectionDAG &DAG) {
  SDNode *N = Op.getNode();
  SDLoc dl(Op);
  EVT VT = N->getOperand(0).getValueType();
  assert((VT == MVT::i32 || VT == MVT::i64) &&
         "PDP11: Custom-действие SETCC — только i32/i64");
  assert(Op.getValueType() == MVT::i16 && "PDP11: копия SETCC — результат i16");
  SDValue LHS = N->getOperand(0), RHS = N->getOperand(1);
  ISD::CondCode CC = cast<CondCodeSDNode>(N->getOperand(2))->get();
  SDValue TrueV = DAG.getConstant(1, dl, MVT::i16);
  SDValue FalseV = DAG.getConstant(0, dl, MVT::i16);
  SDValue A[4], B[4], NarrowL, NarrowR;
  if (prepareWideCmp(DAG, LHS, RHS, CC, VT.getSizeInBits() / 16, A, B,
                     NarrowL, NarrowR))
    // Свёртка против 0/−1: обычная материализация setcc i16 (LowerSETCC
    // примет её на операционной легализации) — та же форма, что у select по
    // fcmp («tst R1; blt»).
    return DAG.getNode(ISD::SELECT_CC, dl, MVT::i16, NarrowL, NarrowR, TrueV,
                       FalseV, DAG.getCondCode(CC));
  return buildWideSelectNode(DAG, dl, VT.getSizeInBits() / 16, 1, CC, TrueV,
                             FalseV, A, B);
}

// SELECT_CC с операндами i32/i64 и результатом i16 (E3.5; перехват на
// расширении операндов). Так приходят select по icmp i32/i64 с плечами i16
// (DAGCombiner сворачивает «select (setcc)» в SELECT_CC до типовой
// легализации) и sext i1 → i16 (DAGCombiner: «sext (setcc)» →
// «select_cc …, −1, 0»). Плечи иного типа, чем i16 (промоция i1) — не наше:
// пустой результат, генерик-дерево IntegerExpandSetCCOperands.
static SDValue lowerWideSelectCC(SDValue Op, SelectionDAG &DAG) {
  SDNode *N = Op.getNode();
  SDLoc dl(Op);
  EVT VT = N->getOperand(0).getValueType();
  assert((VT == MVT::i32 || VT == MVT::i64) &&
         "PDP11: Custom-действие SELECT_CC (операнды) — только i32/i64");
  assert(Op.getValueType() == MVT::i16 && "PDP11: результат SELECT_CC — i16");
  SDValue TrueV = N->getOperand(2), FalseV = N->getOperand(3);
  if (TrueV.getValueType() != MVT::i16)
    return SDValue();
  SDValue LHS = N->getOperand(0), RHS = N->getOperand(1);
  ISD::CondCode CC = cast<CondCodeSDNode>(N->getOperand(4))->get();
  unsigned NumWords = VT.getSizeInBits() / 16;
  SDValue A[4], B[4], NarrowL, NarrowR;
  if (prepareWideCmp(DAG, LHS, RHS, CC, NumWords, A, B, NarrowL, NarrowR))
    return DAG.getNode(ISD::SELECT_CC, dl, MVT::i16, NarrowL, NarrowR, TrueV,
                       FalseV, DAG.getCondCode(CC));
  return buildWideSelectNode(DAG, dl, NumWords, 1, CC, TrueV, FalseV, A, B);
}

// Многорезультатный широкий селект по ГОТОВЫМ словам сравнения (E3.5):
// результат i32/i64 — по слову на результат, ОДНА цепочка и PHI на каждое
// слово (вместо ромба на слово поверх материализации 0/1).
static void buildWideSelectMulti(SDNode *N, ISD::CondCode CC,
                                 unsigned NumWords, const SDValue *A,
                                 const SDValue *B, SDValue TrueV,
                                 SDValue FalseV,
                                 SmallVectorImpl<SDValue> &Results,
                                 SelectionDAG &DAG) {
  SDLoc dl(N);
  EVT VT = N->getValueType(0);
  unsigned NumResults = VT.getSizeInBits() / 16;
  SDValue T[4], F[4];
  getWideWords(DAG, TrueV, NumResults, T);
  getWideWords(DAG, FalseV, NumResults, F);
  SDValue Res = buildWideSelectNode(
      DAG, dl, NumWords, NumResults, CC, ArrayRef(T).take_front(NumResults),
      ArrayRef(F).take_front(NumResults), A, B);
  Results.push_back(packWideWords(DAG, dl, VT, Res, NumResults));
}

// Условие select'а с результатом i32/i64 (E3.5; перехват на расширении
// результата — ReplaceNodeResults(SELECT)): select и sext приходят как
// «select (условие), плечо, плечо», где условие — широкое сравнение в одной
// из трёх форм (порядок обхода легализатора снизу вверх: SETCC посещается
// раньше селекта, поэтому чаще всего условие УЖЕ материализовано):
//   (i) SETCC с операндами i32/i64 (результат i1 или i16 — от foldSextSetcc):
//       подготовка prepareWideCmp (своп константы, свёртки против 0/−1);
//   (ii) узел SELECT_CC_WIDE2/4 с плечами 1/0 — материализация zext,
//       построенная lowerWideSetcc (возможно, под генерической маской «and
//       x, 1», если DAGCombiner её ещё не снял): слова сравнения готовы,
//       узел больше не нужен (материализация 0/1 отбрасывается);
//   (iii) SELECT_CC(x, y, cc, 1, 0) — суженная свёрткой материализация:
//       обычный SELECT_CC с широким результатом (типовая легализация
//       обработает его ещё раз: операнды уже i16 → генерик, по ромбу на слово
//       с одним и тем же условием).
// Прочее условие (сравнение i16, произвольное булево, fcmp) — пустой
// результат: генерик SplitRes_Select (ромбы по словам на значении 0/1).
static void lowerWideSelectCond(SDNode *N, SDValue Cond, SDValue TrueV,
                                SDValue FalseV,
                                SmallVectorImpl<SDValue> &Results,
                                SelectionDAG &DAG) {
  SDLoc dl(N);
  EVT VT = N->getValueType(0);
  unsigned Opc = Cond->getOpcode();
  if (Opc == ISD::AND && isOneConstant(Cond->getOperand(1))) {
    // генерическая маска промоции zext (DAGCombiner обычно снимает её сам)
    Cond = Cond->getOperand(0);
    Opc = Cond->getOpcode();
  }
  if (Opc == PDP11ISD::SELECT_CC_WIDE2 ||
      Opc == PDP11ISD::SELECT_CC_WIDE4) {
    if (!isOneConstant(Cond->getOperand(0)) ||
        !isNullConstant(Cond->getOperand(1)))
      return;
    unsigned NumWords = Opc == PDP11ISD::SELECT_CC_WIDE4 ? 4 : 2;
    ISD::CondCode CC = static_cast<ISD::CondCode>(
        cast<ConstantSDNode>(Cond->getOperand(2))->getSExtValue());
    SDValue A[4], B[4];
    for (unsigned I = 0; I != NumWords; ++I) {
      A[I] = Cond->getOperand(3 + I);
      B[I] = Cond->getOperand(3 + NumWords + I);
    }
    buildWideSelectMulti(N, CC, NumWords, A, B, TrueV, FalseV, Results, DAG);
    return;
  }
  if (Opc == ISD::SELECT_CC) {
    if (!isOneConstant(Cond->getOperand(2)) ||
        !isNullConstant(Cond->getOperand(3)))
      return;
    Results.push_back(DAG.getNode(ISD::SELECT_CC, dl, VT,
                                  Cond->getOperand(0), Cond->getOperand(1),
                                  TrueV, FalseV, Cond->getOperand(4)));
    return;
  }
  if (Opc != ISD::SETCC)
    return;
  SDValue LHS = Cond->getOperand(0), RHS = Cond->getOperand(1);
  EVT CVT = LHS.getValueType();
  if (CVT != MVT::i32 && CVT != MVT::i64)
    return;
  ISD::CondCode CC = cast<CondCodeSDNode>(Cond->getOperand(2))->get();
  unsigned NumWords = CVT.getSizeInBits() / 16;
  SDValue A[4], B[4], NarrowL, NarrowR;
  if (prepareWideCmp(DAG, LHS, RHS, CC, NumWords, A, B, NarrowL, NarrowR)) {
    Results.push_back(DAG.getNode(ISD::SELECT_CC, dl, VT, NarrowL, NarrowR,
                                  TrueV, FalseV, DAG.getCondCode(CC)));
    return;
  }
  buildWideSelectMulti(N, CC, NumWords, A, B, TrueV, FalseV, Results, DAG);
}

// Точка входа Custom-легализации для узлов с НЕЛЕГАЛЬНЫМ РЕЗУЛЬТАТОМ
// (ADD/SUB, сдвиги и подсчёт битов i32/i64, SELECT/SELECT_CC с широким
// результатом — типовой легализатор ExpandIntegerResult →
// CustomLowerNode(LegalizeResult=true)). Базовая реализация —
// llvm_unreachable, поэтому переопределяем обязательно.
void PDP11TargetLowering::ReplaceNodeResults(
    SDNode *N, SmallVectorImpl<SDValue> &Results, SelectionDAG &DAG) const {
  EVT VT = N->getValueType(0);
  switch (N->getOpcode()) {
  case ISD::SHL:
  case ISD::SRA:
  case ISD::SRL: {
    // Сдвиги i32/i64 (E3.12, §8.2). Величина n = 16·q + r.
    // Пересылка слов на q — материал DAG: нули (shl/srl) или знак — одно
    // «tst; sxt» исходного старшего слова (sra); пересылок-команд нет.
    // Сдвиг оставшихся M = N − q слов на r: M = 1 — таблица i16 (LowerShift:
    // команды, цикл SOB, libcall — правила §8.1); M = 2 и 4 — целевой узел
    // той же ширины (SHL32/…/SRL64; для i64 с q = 2 — узел 32) → псевдо с
    // custom-вставкой emitWideShift: цепочка ×r,
    // пока она не длиннее цикла (wideShiftChainMax), иначе цикл SOB с телом
    // из цепочки; при +eis для i32 (кроме переменного srl) — «ashc» над
    // парой вместо цикла;
    // M = 3 (i64, q = 1) — узел 64 с одним мёртвым словом (shl — результат
    // слова 3, sra/srl — слова 0; вход его — копия соседнего слова: не
    // читается). Переменная величина — узел с величиной-регистром (q = 0,
    // все N слов; цикл с проверкой нуля, при +eis для i32 shl/sra — «ashc
    // Rc,Reven»).
    // Величина, кратная 16, — генерику (пустой результат): слово в слово её
    // перекладывает ExpandShiftByConstant — так SelectionDAG извлекает слова
    // i32/i64 (EXTRACT_ELEMENT → srl + trunc), а libcall превратил бы
    // бесплатную пересылку в вызов (до E3.12 прочие величины были одним
    // вызовом __ashlsi3/__ashldi3… — теперь только режим без циклов /
    // minsize; опция отключает лишь ЦИКЛЫ: цепочка, EIS-формы и M = 1
    // остаются).
    SDLoc dl(N);
    EVT VT = N->getValueType(0);
    const unsigned Opc = N->getOpcode();
    const unsigned NumWords = VT.getSizeInBits() / 16;
    assert((NumWords == 2 || NumWords == 4) &&
           "PDP11: Custom-сдвиг с нелегальным результатом — только i32/i64");
    const bool Right = Opc != ISD::SHL;
    const bool EIS = hasEIS(DAG);
    SDValue X = N->getOperand(0), Amt = N->getOperand(1);
    const auto *C = dyn_cast<ConstantSDNode>(Amt);
    uint64_t ShiftN = C ? C->getZExtValue() : 0;
    if (C && ShiftN % 16 == 0)
      return;                         // пересылка слов — генерик (как раньше)
    if (C && ShiftN >= 16 * NumWords)
      ShiftN = 16 * NumWords - 1;     // poison: любой верный код
    const unsigned Q = C ? ShiftN / 16 : 0;     // пересылаемые слова
    const unsigned R = C ? ShiftN % 16 : 0;     // остаток
    const unsigned M = NumWords - Q;            // сдвигаемые слова
    const bool Chain = C && R <= wideShiftChainMax(Opc, M);
    // +eis, i32: то, что не взяла цепочка, идёт «ashc» над парой (при +1..+3
    // словах к циклу — многократно быстрее при больших величинах); except:
    // переменный srl — две пары (hi:lo) и (0:hi) под давлением регистров
    // дороже цикла вдвое (30 слов против 15) — цикл.
    const bool Ashc = EIS && M == 2 && !Chain && !(Opc == ISD::SRL && !C);
    if (M > 1 && !Chain && !Ashc &&
        !useWideShiftLoop(DAG, Opc, C != nullptr, NumWords, M)) {
      // libcall — один вызов на весь сдвиг (как до E3.12)
      RTLIB::Libcall LC;
      switch (Opc) {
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
      SDValue Ops[2] = {X, Amt};
      Results.push_back(
          makeLibCall(DAG, LC, VT, Ops, MakeLibCallOptions(), dl).first);
      return;
    }
    SDValue W[4], Sh[4];
    getWideWords(DAG, X, NumWords, W);
    if (M == 1) {
      // таблица i16 одного слова (E3.10/E3.11): LowerShift читает только
      // опкод и операнды, поэтому узел строится здесь и снижается сразу
      Sh[0] = LowerShift(DAG.getNode(Opc, dl, MVT::i16, W[Right ? Q : 0],
                                     C ? DAG.getConstant(R, dl, MVT::i16)
                                       : Amt),
                         DAG);
    } else {
      // Узел по числу СДВИГАЕМЫХ слов: M = 2 — узел 32 (в т. ч. для i64 с
      // q = 2), M = 3 — узел 64 с мёртвым словом, M = 4 — узел 64.
      const bool Is64 = M >= 3;
      const unsigned Node =
          Opc == ISD::SHL   ? (Is64 ? PDP11ISD::SHL64 : PDP11ISD::SHL32)
          : Opc == ISD::SRA ? (Is64 ? PDP11ISD::SRA64 : PDP11ISD::SRA32)
                            : (Is64 ? PDP11ISD::SRL64 : PDP11ISD::SRL32);
      SmallVector<SDValue, 5> Ops;
      if (M == 3) {
        // одно мёртвое слово: shl — четвёртое (вход — копия третьего),
        // sra/srl — первое (вход — копия четвёртого)
        if (Right)
          Ops = {W[3], W[1], W[2], W[3]};
        else
          Ops = {W[0], W[1], W[2], W[2]};
      } else {
        for (unsigned I = 0; I < M; ++I)
          Ops.push_back(W[Right ? Q + I : I]);
      }
      Ops.push_back(C ? DAG.getConstant(R, dl, MVT::i16) : Amt);
      SDValue Shift = DAG.getNode(
          Node, dl,
          Is64 ? DAG.getVTList(MVT::i16, MVT::i16, MVT::i16, MVT::i16)
               : DAG.getVTList(MVT::i16, MVT::i16),
          Ops);
      const unsigned Base = (M == 3 && Right) ? 1 : 0;   // мёртвое слово
      for (unsigned I = 0; I < M; ++I)
        Sh[I] = Shift.getValue(Base + I);
    }
    // Сборка результата: нули / сдвинутые слова / нули или знак.
    SDValue Res[4], Sign, Zero;
    for (unsigned I = 0; I < NumWords; ++I) {
      if (!Right) {
        if (I >= Q) {
          Res[I] = Sh[I - Q];
          continue;
        }
        if (!Zero)
          Zero = DAG.getConstant(0, dl, MVT::i16);
        Res[I] = Zero;
      } else if (I < M) {
        Res[I] = Sh[I];
      } else if (Opc == ISD::SRL) {
        if (!Zero)
          Zero = DAG.getConstant(0, dl, MVT::i16);
        Res[I] = Zero;
      } else {
        if (!Sign)
          Sign = LowerShift(DAG.getNode(ISD::SRA, dl, MVT::i16,
                                         W[NumWords - 1],
                                         DAG.getConstant(15, dl, MVT::i16)),
                            DAG);
        Res[I] = Sign;               // «tst; sxt» — одно на все q слов
      }
    }
    Results.push_back(packWordList(DAG, dl, VT, ArrayRef(Res, NumWords)));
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
    // i32 (E3.14): произведение удвоенной ширины — libcall __muldi3, одно
    // сравнение i32 (generic предполагает легальные половины удвоенного
    // типа — assert на 16-битной цели). i64 — Expand: его раскладка
    // создаёт UMULO i32, они возвращаются сюда (3 вызова __muldi3).
    assert(VT == MVT::i32 && "PDP11: Custom-действие UMULO/SMULO — только i32");
    lowerWideMulOverflow32(N, Results, DAG, *this);
    return;
  case ISD::SMULFIX:
  case ISD::UMULFIX:
  case ISD::SMULFIXSAT:
  case ISD::UMULFIXSAT:
    // i32 (E3.14): результат нелегальный (расширенный тип). Масштаб 0 без
    // насыщения — mul i32 (типовая легализация раскроет его в libcall);
    // иначе честный отказ (generic здесь падает — assert легализатора).
    assert(VT == MVT::i32 && "PDP11: Custom-действие mul.fix — только i32");
    if (isPlainMulFix(N))
      Results.push_back(DAG.getNode(ISD::MUL, SDLoc(N), VT,
                                    N->getOperand(0), N->getOperand(1)));
    else
      reportFatalMulFix(N->getOpcode());
    return;
  case ISD::ADD:
  case ISD::SUB:
    // Действие Custom стоит только для i32/i64: целевой узел — слова
    // lo…hi (E3.3, §7.4).
    assert((VT == MVT::i32 || VT == MVT::i64) &&
           "PDP11: Custom-действие ADD/SUB — только i32/i64");
    lowerWideAddSub(N, Results, DAG);
    return;
  case ISD::SETCC:
    // Защитная ветвь: SETCC с нелегальным РЕЗУЛЬТАТОМ сюда попасть не может
    // (результат i1 продвигается генериком, Custom-действия на i1 нет).
    // Значение сравнения строит lowerWideSetcc (E3.5) из копии SETCC'.
    reportFatalWideSetcc();
  case ISD::SELECT:
    // Результат i32/i64 (E3.5): условие — широкое сравнение → ОДНА цепочка
    // и PHI на каждое слово; иное условие — пустой результат, генерик
    // SplitRes_Select.
    assert((VT == MVT::i32 || VT == MVT::i64) &&
           "PDP11: Custom-действие SELECT — только i32/i64");
    lowerWideSelectCond(N, N->getOperand(0), N->getOperand(1),
                        N->getOperand(2), Results, DAG);
    return;
  case ISD::SELECT_CC: {
    // Результат i32/i64 (E3.5). Сюда попадает суженный SELECT_CC(x, y, cc,
    // плечи) из lowerWideSelectCond — операнды сравнения уже i16: пустой
    // результат → генерик SplitRes_SELECT_CC (по ромбу на слово с одним и
    // тем же условием). SELECT_CC с широкими ОПЕРАНДАМИ сравнения (если
    // построитель создал его до типовой легализации) — та же одна цепочка:
    // результат расширяется раньше операндов, LowerOperation сюда не доходит.
    assert((VT == MVT::i32 || VT == MVT::i64) &&
           "PDP11: Custom-действие SELECT_CC (результат) — только i32/i64");
    SDValue LHS = N->getOperand(0), RHS = N->getOperand(1);
    EVT CVT = LHS.getValueType();
    if (CVT != MVT::i32 && CVT != MVT::i64)
      return;
    ISD::CondCode CC = cast<CondCodeSDNode>(N->getOperand(4))->get();
    unsigned NumWords = CVT.getSizeInBits() / 16;
    SDValue A[4], B[4], NarrowL, NarrowR;
    if (prepareWideCmp(DAG, LHS, RHS, CC, NumWords, A, B, NarrowL, NarrowR)) {
      Results.push_back(DAG.getNode(ISD::SELECT_CC, SDLoc(N), VT, NarrowL,
                                    NarrowR, N->getOperand(2),
                                    N->getOperand(3), DAG.getCondCode(CC)));
      return;
    }
    buildWideSelectMulti(N, CC, NumWords, A, B, N->getOperand(2),
                         N->getOperand(3), Results, DAG);
    return;
  }
  default:
    break;
  }
  // Незарегистрированный Custom-узел с нелегальным результатом — не
  // маскировать (как и в базовом классе).
  llvm_unreachable("PDP11: Custom-легализация незарегистрированного узла");
}

//===----------------------------------------------------------------------===//
// Целевой DAGCombine (E3.8): полное произведение i16
//===----------------------------------------------------------------------===//

// Вызывается лишь для узлов setTargetDAGCombine (конструктор включает их
// только при +mul): MUL i32/i64 — «mul (sext i16 a), (sext i16 b)» → узел
// MUL_LOHI (combineWideMul); llvm.{s,u}mul.with.overflow.i16 → тот же узел:
// произведение — младшее слово, флаг переполнения — сравнение старшего слова
// со знаком младшего (SRA lo,15 — как в generic expandMULO: с E3.10 —
// «TST; SXT», раньше — libcall __ashrhi3) либо, для беззнакового, старшего
// слова с
// поправками с нулём. Флаг не используется — произведение строит обычный
// mul i16 (формы E3.7). Для i32/i64 узел с переполнением остаётся как есть:
// i32 — ReplaceNodeResults (__muldi3), i64 — Expand (E3.14). Сама связка —
// buildMulOverflow16 (её же принимает LowerOperation для узлов, созданных
// generic-кодом).
SDValue PDP11TargetLowering::PerformDAGCombine(SDNode *N,
                                               DAGCombinerInfo &DCI) const {
  SelectionDAG &DAG = DCI.DAG;
  switch (N->getOpcode()) {
  case ISD::MUL:
    return combineWideMul(N, DAG);
  case ISD::SREM:
    // «x % -1» = 0 (E3.9): генерический путь «x % C → x − (x/C)·C», дававший
    // эту свёртку, закрыт флагом isIntDivCheap (иначе — вызов __modhi3 или
    // команда DIV); «x % 1» = 0 генерик сворачивает и сам.
    if (auto *C = dyn_cast<ConstantSDNode>(N->getOperand(1)))
      if (C->isAllOnes())
        return DAG.getConstant(0, SDLoc(N), N->getValueType(0));
    // Именно return, а не break: после switch идёт хвост SMULO/UMULO
    // (E3.8) — «break» отдал бы ему узел SREM (репетиция E3.9: деления
    // стали умножениями).
    return SDValue();
  case ISD::SMULO:
  case ISD::UMULO:
    break;
  default:
    return SDValue();
  }
  // i32/i64 — не здесь (E3.14: ReplaceNodeResults / Expand): узел не трогаем.
  if (N->getValueType(0) != MVT::i16)
    return SDValue();
  SDValue Lo, Ovf;
  buildMulOverflow16(N, DAG, Lo, Ovf);
  return DCI.CombineTo(N, Lo, Ovf);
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
  SDValue Chain = chainAfterLibCalls(DAG, Op.getNode(), Op.getOperand(0));
  SDValue SP = DAG.getCopyFromReg(Chain, SDLoc(Op), PDP11::R6, PtrVT);
  rememberSPAccess(DAG, SP.getValue(1), SP.getNode());
  return SP;
}

SDValue PDP11TargetLowering::LowerSTACKRESTORE(SDValue Op,
                                               SelectionDAG &DAG) const {
  SDValue Chain = chainAfterLibCalls(DAG, Op.getNode(), Op.getOperand(0));
  Chain = DAG.getCopyToReg(Chain, SDLoc(Op), PDP11::R6, Op.getOperand(1));
  rememberSPAccess(DAG, Chain, nullptr, Chain.getNode());
  return Chain;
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

  // (E3.9b) читает SP — после libcall'ов чистых узлов, не зависящих от неё.
  Chain = chainAfterLibCalls(DAG, Op.getNode(), Chain);
  SDValue SP = DAG.getCopyFromReg(Chain, dl, PDP11::R6, PtrVT);
  Chain = SP.getValue(1);

  SDValue NewSP = DAG.getNode(ISD::SUB, dl, PtrVT, SP, Size);

  Chain = DAG.getCopyToReg(Chain, dl, PDP11::R6, NewSP);
  rememberSPAccess(DAG, Chain, SP.getNode(), Chain.getNode());
  SDValue Ops[2] = {NewSP, Chain};
  return DAG.getMergeValues(Ops, dl);
}

//===----------------------------------------------------------------------===//
// (E3.9b) Порядок «обращение к SP ↔ libcall чистого узла» — фикс
// мискомпиляции «VLA + кадры вызовов» (-O1+, найдена симулятором E3.9).
//===----------------------------------------------------------------------===//

namespace {

// Узел, которому ещё нужна легализация операции (действие не Legal); таким
// является и заменяемый узел, пока для него строится libcall.
bool needsOpLegalization(const TargetLowering &TLI, const SDNode *U) {
  if (U->getOpcode() >= ISD::BUILTIN_OP_END || !U->getNumValues() ||
      !U->getValueType(0).isSimple())
    return false;
  return TLI.getOperationAction(U->getOpcode(), U->getValueType(0)) !=
         TargetLowering::Legal;
}

// Обращение к SP тела функции — ещё не сниженный IR-узел.
bool isSPAccessNode(const SDNode *N) {
  return N->getOpcode() == ISD::DYNAMIC_STACKALLOC ||
         N->getOpcode() == ISD::STACKSAVE ||
         N->getOpcode() == ISD::STACKRESTORE;
}

unsigned chainResNo(const SDNode *N) {
  unsigned R = N->getNumValues();
  assert(R && N->getValueType(R - 1) == MVT::Other &&
         "PDP11: ожидается узел с цепочкой");
  return R - 1;
}

// Имя libcall'а целевой библиотеки для «чистого» целочисленного узла i16,
// который общий код раскрывает сам (действие LibCall: SDIV/SREM/UDIV/UREM/
// MUL/SHL/SRA/SRL); для прочих узлов — пусто (имя не сверяется). Нужно,
// чтобы не путать sdiv и srem одного узла sdivrem (порядок IR у них общий).
StringRef libcallNameOf(const TargetLowering &TLI, const SDNode *U) {
  EVT VT = U->getValueType(0);
  if (VT != MVT::i16)
    return StringRef();
  RTLIB::Libcall LC;
  switch (U->getOpcode()) {
  default:
    return StringRef();
  case ISD::SDIV:
    LC = RTLIB::getSDIV(VT);
    break;
  case ISD::SREM:
    LC = RTLIB::getSREM(VT);
    break;
  case ISD::UDIV:
    LC = RTLIB::getUDIV(VT);
    break;
  case ISD::UREM:
    LC = RTLIB::getUREM(VT);
    break;
  case ISD::MUL:
    LC = RTLIB::MUL_I16;
    break;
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
  return TLI.getLibcallImplName(TLI.getLibcallImpl(LC));
}

// Зависит ли узел (через операнды — значения и цепочки) от одного из
// сниженных обращений к SP: тогда он уже стоит после более позднего (по IR)
// обращения, и более раннее нельзя ставить после него.
bool dependsOnSPCopies(const SDNode *N, ArrayRef<SDNode *> SPCopies) {
  SmallPtrSet<const SDNode *, 8> Copies(SPCopies.begin(), SPCopies.end());
  SmallPtrSet<const SDNode *, 32> Visited;
  SmallVector<const SDNode *, 16> Worklist;
  Worklist.push_back(N);
  while (!Worklist.empty()) {
    const SDNode *U = Worklist.pop_back_val();
    if (Copies.contains(U))
      return true;
    if (!Visited.insert(U).second)
      continue;
    for (const SDValue &Op : U->op_values())
      Worklist.push_back(Op.getNode());
  }
  return false;
}

} // end anonymous namespace

void PDP11TargetLowering::rememberSPAccess(SelectionDAG &DAG,
                                           SDValue Chain, SDNode *CopyA,
                                           SDNode *CopyB) const {
  assert(Chain.getNode() && Chain.getValueType() == MVT::Other &&
         "PDP11: ожидается цепочка после обращения к SP");
  assert((CopyA || CopyB) && "PDP11: ожидается узел обращения к SP");
  DAG.getMachineFunction()
      .getInfo<PDP11MachineFunctionInfo>()
      ->addSPAccess(Chain, CopyA, CopyB);
}

// Обращение к SP снижается. Легализатор (SelectionDAG::Legalize) обходит
// узлы в обратном порядке создания, по одному узлу, поэтому все libcall'ы
// чистых узлов, построенные к этому моменту, созданы РАНЬШЕ обращения и не
// кормят его (иначе были бы его операндами) — обращение можно поставить
// после них, кроме:
//   * зависящих от самого узла (аргумент — указатель VLA либо значение,
//     загруженное после него): они и так после обращения (данные), явная
//     цепочка дала бы цикл;
//   * уже стоящих после сниженного обращения к SP: все они созданы ПОЗЖЕ
//     этого (снижены раньше), а IR-цепочка ставит их после него — иначе
//     кольцо «раннее обращение → libcall → позднее обращение → …».
SDValue PDP11TargetLowering::chainAfterLibCalls(SelectionDAG &DAG,
                                                SDNode *SPNode,
                                                SDValue Chain) const {
  PDP11MachineFunctionInfo *FI =
      DAG.getMachineFunction().getInfo<PDP11MachineFunctionInfo>();
  SmallVector<SDValue, 4> Follow;
  for (SDNode *End : FI->libcallEnds())
    if (!End->hasPredecessor(SPNode) &&
        !dependsOnSPCopies(End, FI->spCopies()))
      Follow.push_back(SDValue(End, 0));
  if (Follow.empty())
    return Chain;
  Follow.push_back(Chain);
  return DAG.getTokenFactor(SDLoc(SPNode), Follow);
}

// Узел с libcall'ом снижается — libcall становится после обращений к SP:
//   (a) сниженных (созданы позже заменяемого узла — снижены раньше него;
//       в SPChains они лежат от поздних к ранним по IR). Якорь — самое
//       позднее по IR из тех, что стоят в IR раньше самого раннего (по IR)
//       обращения, кормящегося от заменяемого узла (размер alloca — сам
//       этот libcall: запись SP и так после вызова — данные, а явная
//       цепочка дала бы цикл); более ранние по IR обращения лежат в
//       IR-цепочке до якоря. Кормящихся нет — якорь самое позднее из всех;
//   (b) ещё не сниженных, от которых заменяемый узел зависит (аргумент —
//       указатель VLA либо значение, загруженное после него): для них
//       цепочка — их собственный результат-цепочка, который при снижении
//       заменится на цепочку записи/чтения SP.
// Циклы невозможны: в (a) у libcall'а нет пользователей результата в
// замыкании кормящегося обращения (проверено), а якорь в IR-цепочке раньше
// него; в (b) зависимость уже есть.
SDValue PDP11TargetLowering::chainLibCallAfterSP(
    SelectionDAG &DAG, const TargetLowering::CallLoweringInfo &CLI,
    SDValue Chain) const {
  MachineFunction &MF = DAG.getMachineFunction();
  PDP11MachineFunctionInfo *FI = MF.getInfo<PDP11MachineFunctionInfo>();
  SDLoc dl = CLI.DL;
  StringRef CalleeName;
  if (auto *ES = dyn_cast<ExternalSymbolSDNode>(CLI.Callee))
    CalleeName = ES->getSymbol();
  SmallVector<SDValue, 4> Order;
  ArrayRef<SDValue> Lowered = FI->spChains();
  if (!Lowered.empty()) {
    unsigned FeedAt = Lowered.size();
    for (unsigned k = Lowered.size(); k-- > 0;)
      if (spAccessDependsOnLibCall(DAG, Lowered[k].getNode(),
                                   FI->getLibcallNode(), CalleeName, dl)) {
        FeedAt = k;
        break;
      }
    if (FeedAt + 1 < Lowered.size())
      Order.push_back(Lowered[FeedAt + 1]);
    else if (FeedAt == Lowered.size())
      Order.push_back(Lowered[0]);
  }
  // Динамическая alloca функции отмечена рамкой ещё при построении DAG
  // (SelectionDAGBuilder); без неё обходить операнды нечего.
  if (MF.getFrameInfo().hasVarSizedObjects()) {
    SmallPtrSet<SDNode *, 32> Visited;
    SmallVector<SDNode *, 16> Worklist;
    for (const SDValue &Arg : CLI.OutVals)
      Worklist.push_back(Arg.getNode());
    while (!Worklist.empty()) {
      SDNode *U = Worklist.pop_back_val();
      if (!Visited.insert(U).second)
        continue;
      if (isSPAccessNode(U)) {
        Order.push_back(SDValue(U, chainResNo(U)));
        continue;
      }
      for (const SDValue &Op : U->op_values())
        Worklist.push_back(Op.getNode());
    }
  }
  if (Order.empty())
    return Chain;
  Order.push_back(Chain);
  return DAG.getTokenFactor(dl, Order);
}

// Зависит ли снижение обращения к SP (узел W — запись/чтение SP) от
// заменяемого узла: его результата (размер alloca) либо пользователя
// результата в своей цепочке (тогда libcall после W несовместим с IR).
// N известен (LowerOperation цели) — точная проверка; иначе (общий код
// строит libcall сам) узел ищется в замыкании W по порядку IR его SDLoc
// среди узлов, ждущих легализации, и по имени libcall'а.
bool PDP11TargetLowering::spAccessDependsOnLibCall(
    SelectionDAG &DAG, SDNode *W, SDNode *N, StringRef CalleeName,
    const SDLoc &dl) const {
  if (N)
    return W->hasPredecessor(N);
  unsigned Order = dl.getIROrder();
  if (!Order)
    return true;
  SmallPtrSet<SDNode *, 32> Visited;
  SmallVector<SDNode *, 16> Worklist;
  Worklist.push_back(W);
  while (!Worklist.empty()) {
    SDNode *U = Worklist.pop_back_val();
    if (!Visited.insert(U).second)
      continue;
    if (U->getIROrder() == Order && needsOpLegalization(*this, U)) {
      StringRef Name = libcallNameOf(*this, U);
      if (Name.empty() || Name == CalleeName)
        return true;
    }
    for (const SDValue &Op : U->op_values())
      Worklist.push_back(Op.getNode());
  }
  return false;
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
// Значение сравнения i32/i64 (E3.5, §7.4/§7.6) — псевдо SELCCW2/4 (1
// результат) и SELCCW{2,4}M{2,4} (2/4 результата), формы …I — вторая
// операнда сравнения константой (целевой узел SELECT_CC_WIDE*; операнды: m
// результатов, m слов истинного значения, m слов ложного, $cc =
// ISD::CondCode, n слов a lo…hi, n слов b lo…hi). Та же цепочка блоков
// «CMP слова; Bcc» (emitWideCmpBlocks), но адресаты ветвей — плечи ромба
// значений (канон SELECT_cg):
//   thisMBB: [SELCCW*]                 (хвост блока уезжает в merge)
//   c_i:    [CMP a_i,b_i; B<Tcc> → T]  fallthrough — следующее слово
//   f_i:    [CMP a_i,b_i; B<Fcc> → F]  fallthrough — следующее слово
//   исход «все слова равны» → merge (fallthrough); другое плечо: копия
//   своего значения + BR_cg merge (см. emitWideSelectChain)
//   merge:  PHI dst_r [t_r @ T, f_r @ F] на каждый результат; хвост thisMBB
// Layout: thisMBB → цепочка → исход → merge → другое плечо. Каждый новый
// блок получает размер кадра вызова точки вставки (правило фикса (b) ниже).
// Возвращает mergeMBB: FinalizeISel продолжает скан с него (хвост с
// остальными псевдо — в нём).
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

// Блоки цепочки сравнения — общее для ветви (emitWideBrccChain, E3.4) и
// селекта (emitWideSelectChain, E3.5). Слова a_i/b_i — операнды MI с
// индексами OpBase + 1 + i и OpBase + 1 + N + i, условие — операнд OpBase
// (ISD::CondCode); T/F — блоки исходов «истина»/«ложь». Блоки создаются и
// вставляются в layout перед InsertIt по порядку; Chain — они же (каждый
// fallthrough — следующий, последний — в блок исхода «все слова равны»: T
// для eq/le/ge/ule/uge, иначе F — его выбирает вызывающий); Preds[0]/
// Preds[1] — новые предки T/F.
static void emitWideCmpBlocks(MachineInstr &MI, const DebugLoc &dl,
                              MachineFunction &MF, unsigned OpBase,
                              unsigned N, bool IsImm, MachineBasicBlock *T,
                              MachineBasicBlock *F,
                              MachineFunction::iterator InsertIt,
                              const BasicBlock *LLVM_BB,
                              unsigned CallFrameSize,
                              const TargetInstrInfo &TII,
                              SmallVectorImpl<MachineBasicBlock *> &Chain,
                              SmallVector<MachineBasicBlock *, 5> (&Preds)[2]) {
  ISD::CondCode CC = static_cast<ISD::CondCode>(MI.getOperand(OpBase).getImm());
  // «Все слова равны» — истина для eq/le/ge/ule/uge.
  bool EqTrue = CC == ISD::SETEQ || CC == ISD::SETLE || CC == ISD::SETGE ||
                CC == ISD::SETULE || CC == ISD::SETUGE;
  ISD::CondCode LowCC = getUnsignedCond(CC);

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
    const MachineOperand &A = MI.getOperand(OpBase + 1 + I);
    const MachineOperand &B = MI.getOperand(OpBase + 1 + N + I);
    bool BZero = IsImm && B.getImm() == 0;
    for (unsigned K = 0; K != 2; ++K) {
      ISD::CondCode WCC = K == 0 ? Tcc : Fcc;
      if (WCC == ISD::SETCC_INVALID)
        continue;
      MachineBasicBlock *Target = K == 0 ? T : F;
      MachineBasicBlock *NB = MF.CreateMachineBasicBlock(LLVM_BB);
      NB->setCallFrameSize(CallFrameSize);
      MF.insert(InsertIt, NB);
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

  // «Все слова равны» — истина для eq/le/ge/ule/uge; исход — fallthrough
  // последнего блока (ложный путь иначе).
  bool EqTrue = CC == ISD::SETEQ || CC == ISD::SETLE || CC == ISD::SETGE ||
                CC == ISD::SETULE || CC == ISD::SETUGE;

  SmallVector<MachineBasicBlock *, 8> Chain;     // блоки цепочки по порядку
  MachineBasicBlock *Outcome = EqTrue ? T : F;
  SmallVector<MachineBasicBlock *, 5> Preds[2];  // новые предки T и F

  // Блоки цепочки (общее с селектом значения — emitWideSelectChain):
  // операнды BRCCW* — $cc, слова a, слова b (OpBase = 0).
  emitWideCmpBlocks(MI, dl, MF, 0, N, IsImm, T, F, InsertIt, LLVM_BB,
                    CallFrameSize, TII, Chain, Preds);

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

// Неявный fall-through хвоста, уехавшего в блок слияния ромба (найдено на
// E3.13 — таблица переходов i32/i64 на -O0; латентный дефект ромбов E2.5/
// E3.5). Хвост исходного блока после псевдо мог рассчитывать на то, что
// следующим по layout стоит его преемник: DAG-строитель НЕ ставит BR на
// «следующий» блок (visitUncondBr на -O1+; голова таблицы переходов — на
// любом уровне, visitJumpTableHeader). После вставки ромба за блоком
// слияния идёт его «другое плечо» (copyT/Other с ветвью назад в merge) —
// fall-through уходил в него: MachineVerifier после ISel на -O1/-O2, на
// -O0 — зацикливание/неверная ветвь. Здесь fall-through преемник блока
// становится явной ветвью BR_cg, если блок на него рассчитывает (нет
// безусловной ветви и возврата) и тот не стоит следом по layout. На -O1+
// BranchFolder прежде чинил это сам (та же ветвь) — итоговый код прежний.
static void makeFallthroughExplicit(MachineBasicBlock *MBB,
                                    const TargetInstrInfo &TII,
                                    const DebugLoc &dl) {
  MachineBasicBlock *TBB = nullptr, *FBB = nullptr;
  SmallVector<MachineOperand, 4> Cond;
  // Не разбирается — барьер (RET, JMP_r/JMP_JT) или неизвестный терминатор:
  // fall-through там нет (либо его не определить).
  if (TII.analyzeBranch(*MBB, TBB, FBB, Cond, false))
    return;
  MachineBasicBlock *Fall = nullptr;
  if (!TBB) {
    // Без ветви: единственный преемник.
    if (MBB->succ_size() == 1)
      Fall = *MBB->succ_begin();
  } else if (!Cond.empty() && !FBB) {
    // Только условная: fall-through — второй преемник.
    if (MBB->succ_size() == 2)
      Fall = MBB->succ_begin()[0] == TBB ? MBB->succ_begin()[1]
                                         : MBB->succ_begin()[0];
  }
  if (!Fall || MBB->isLayoutSuccessor(Fall))
    return;
  BuildMI(*MBB, MBB->end(), dl, TII.get(PDP11::BR_cg)).addMBB(Fall);
}

// Значение сравнения i32/i64 (E3.5, §7.4/§7.6) — псевдо SELCCW2/4,
// SELCCW{2,4}M{2,4} и формы …I (целевой узел SELECT_CC_WIDE*: см.
// комментарий перед getUnsignedCond). Операнды псевдо: m результатов, m
// слов истинного значения, m слов ложного (плечи — всегда регистры:
// константы плеч материализует ISel), $cc (ISD::CondCode), n слов a lo…hi,
// n слов b lo…hi (в …I — константы). Форма псевдо читается из его описания.
// Возвращает mergeMBB (хвост блока с остальными псевдо переехал туда).
static MachineBasicBlock *emitWideSelectChain(MachineInstr &MI,
                                              MachineBasicBlock *BB,
                                              const TargetInstrInfo &TII) {
  MachineFunction &MF = *BB->getParent();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const DebugLoc dl = MI.getDebugLoc();
  unsigned NR = MI.getDesc().getNumDefs();
  unsigned N = (MI.getDesc().getNumOperands() - 1 - 3 * NR) / 2;
  assert((NR == 1 || NR == 2 || NR == 4) && (N == 2 || N == 4) &&
         "PDP11: неожиданная форма псевдо широкого селекта");
  bool IsImm = MI.getOperand(3 * NR + 1 + N).isImm();
  unsigned OpBase = 3 * NR; // $cc

  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator InsertIt = std::next(BB->getIterator());
  // Размер кадра вызова — как у ромба селекта ниже (дефект (b), sec. 3.13):
  // селект-псевдо может стоять внутри callseq (аргумент вызова).
  unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
  auto NewBlock = [&]() {
    MachineBasicBlock *NB = MF.CreateMachineBasicBlock(LLVM_BB);
    NB->setCallFrameSize(CallFrameSize);
    return NB;
  };
  MachineBasicBlock *T = NewBlock();
  MachineBasicBlock *F = NewBlock();
  MachineBasicBlock *mergeMBB = NewBlock();

  // «Все слова равны» — истина для eq/le/ge/ule/uge: исход (Outcome) —
  // fallthrough в merge; другое плечо (Other) — явная ветвь.
  ISD::CondCode CC = static_cast<ISD::CondCode>(MI.getOperand(OpBase).getImm());
  bool EqTrue = CC == ISD::SETEQ || CC == ISD::SETLE || CC == ISD::SETGE ||
                CC == ISD::SETULE || CC == ISD::SETUGE;
  MachineBasicBlock *Outcome = EqTrue ? T : F;
  MachineBasicBlock *Other = EqTrue ? F : T;

  // Layout: thisMBB → цепочка → исход → merge → другое плечо.
  SmallVector<MachineBasicBlock *, 8> Chain;
  SmallVector<MachineBasicBlock *, 5> Preds[2]; // предки T/F: не нужны
  emitWideCmpBlocks(MI, dl, MF, OpBase, N, IsImm, T, F, InsertIt, LLVM_BB,
                    CallFrameSize, TII, Chain, Preds);
  assert(!Chain.empty() && "PDP11: цепочка широкого селекта пуста");
  MF.insert(InsertIt, Outcome);
  MF.insert(InsertIt, mergeMBB);
  MF.insert(InsertIt, Other);

  // Хвост текущего блока (после псевдо) уезжает в merge вместе с преемниками
  // (PHI преемников обновляются) — канон SELECT_cg.
  mergeMBB->splice(mergeMBB->begin(), BB,
                   std::next(MachineBasicBlock::iterator(MI)), BB->end());
  mergeMBB->transferSuccessorsAndUpdatePHIs(BB);
  // За merge стоит «другое плечо»: неявный fall-through хвоста — явная ветвь.
  makeFallthroughExplicit(mergeMBB, TII, dl);

  // CFG: thisMBB → начало цепочки; блок цепочки → (T|F, следующий); последний
  // → (T|F, исход); исход → merge (fallthrough); другое плечо → merge.
  BB->addSuccessor(Chain[0]);
  for (unsigned K = 0; K + 1 < Chain.size(); ++K)
    Chain[K]->addSuccessor(Chain[K + 1]);
  Chain.back()->addSuccessor(Outcome);
  Outcome->addSuccessor(mergeMBB);
  Other->addSuccessor(mergeMBB);

  // Другое плечо вычисляет своё значение явной копией в свежий vreg (то, что
  // PHIElimination вставил бы сам) — и потому не является «голой ветвью»:
  // Early Tail Duplication (-O1+, новый PM) сворачивает блок из одного BR_cg
  // в предков (у плеча их два и больше), блок исчезает до phi-node-elimination,
  // обе ветви цепочки идут прямо в merge, и PHIElimination вынужден расчеплять
  // критические рёбра — а удаление ПОСЛЕДНЕГО по нумерации блока проходит мимо
  // детектирования в unreachable-mbb-elimination, и кэшированные SlotIndexes
  // устаревают («Blocks must be added in order» в insertMBBInMaps). Исход
  // пустой (fallthrough), его копию вставит PHIElimination.
  Register OtherVal[4];
  for (unsigned R = 0; R != NR; ++R) {
    Register Src = MI.getOperand(NR + (Other == T ? 0 : NR) + R).getReg();
    OtherVal[R] = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
    BuildMI(*Other, Other->end(), dl, TII.get(TargetOpcode::COPY), OtherVal[R])
        .addReg(Src);
  }
  BuildMI(*Other, Other->end(), dl, TII.get(PDP11::BR_cg)).addMBB(mergeMBB);

  // merge: PHI на каждый результат (ромб значений), lo…hi; хвост уже на месте.
  for (unsigned R = NR; R-- > 0;)
    BuildMI(*mergeMBB, mergeMBB->begin(), dl, TII.get(TargetOpcode::PHI),
            MI.getOperand(R).getReg())
        .addReg(Other == T ? OtherVal[R] : MI.getOperand(NR + R).getReg())
        .addMBB(T)
        .addReg(Other == F ? OtherVal[R] : MI.getOperand(2 * NR + R).getReg())
        .addMBB(F);

  MI.eraseFromParent();
  return mergeMBB;
}

// Сдвиги i32/i64 (E3.12, §8.2): псевдо SHL32/SRA32/SRL32 (+…V — величина-
// регистр) — два слова, SHL64/SRA64/SRL64 (+…V) — четыре; операнды: N
// результатов d0..dN−1, N слов a0..aN−1 (a0 — младшее), величина (#r или
// регистр). Формы (выбор — ReplaceNodeResults; здесь он повторяется по
// живому окну слов):
//   * цепочка ×r на месте (r <= wideShiftChainMax окна): shl «asl a0; rol
//     a1; …», sra «asr a(N−1); ror …; ror a0», srl «clc; ror a(N−1); …;
//     ror a0» — каждое звено свежий vreg (копии двухадресных форм поставит
//     TwoAddressInstructionPass: MOV не трогает C, цепочка жива);
//   * +eis, N == 2: всё, что не взяла цепочка, кроме переменного srl (он —
//     цикл): пара (hi:lo) = (чётный:нечётный), GR32Pair: shl «ashc #r,Reven»,
//     sra «ashc #-r,Reven», srl «ashc #-r,Reven; bic #<верхние r бит>,Reven»;
//     регистр: «ashc Rc,Reven» / «neg Rc; ashc Rc,Reven»;
//   * иначе цикл SOB (структура emitShiftLoop, E3.11): тело — цепочка,
//     обратная ветвь «dec Rc; tst Rc; bne» (SOB строит PDP11FormSOB).
// Окно вычисляемых слов — по живости результатов: shl — от слова 0 до
// последнего живого (слова выше дают только мёртвые результаты), sra/srl —
// от первого живого до слова N−1; мёртвый def внутри окна остаётся (звено
// ставит C для следующего). При M = 3 (i64, q = 1) мёртв результат слова 3
// (shl) / слова 0 (sra/srl). Мёртвые defs заменяются входным словом (vreg
// без def не остаётся); все результаты мертвы — псевдо стирается.
static MachineBasicBlock *emitWideShift(MachineInstr &MI,
                                        MachineBasicBlock *BB) {
  MachineFunction &MF = *BB->getParent();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const bool EIS = MF.getSubtarget<PDP11Subtarget>().hasEIS();
  const unsigned Opc = MI.getOpcode();
  const bool Is32 = Opc == PDP11::SHL32 || Opc == PDP11::SHL32V ||
                    Opc == PDP11::SRA32 || Opc == PDP11::SRA32V ||
                    Opc == PDP11::SRL32 || Opc == PDP11::SRL32V;
  const unsigned N = Is32 ? 2 : 4;
  const bool IsSHL = Opc == PDP11::SHL32 || Opc == PDP11::SHL32V ||
                     Opc == PDP11::SHL64 || Opc == PDP11::SHL64V;
  const bool IsSRA = Opc == PDP11::SRA32 || Opc == PDP11::SRA32V ||
                     Opc == PDP11::SRA64 || Opc == PDP11::SRA64V;
  const bool IsSRL = !IsSHL && !IsSRA;
  const unsigned ISDOpc = IsSHL ? ISD::SHL : IsSRA ? ISD::SRA : ISD::SRL;
  const MachineOperand &Amt = MI.getOperand(2 * N);
  const bool ConstAmt = Amt.isImm();
  const int AmtImm = ConstAmt ? Amt.getImm() : 0;
  const DebugLoc dl = MI.getDebugLoc();
  Register D[4], A[4];
  bool Live[4];
  for (unsigned I = 0; I < N; ++I) {
    D[I] = MI.getOperand(I).getReg();
    A[I] = MI.getOperand(N + I).getReg();
    Live[I] = !MRI.use_nodbg_empty(D[I]);
  }
  auto V = [&]() {
    return MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
  };
  auto finishDead = [&]() {
    for (unsigned I = 0; I < N; ++I)
      if (!Live[I])
        MRI.replaceRegWith(D[I], A[I]);
  };

  // Окно вычисляемых слов [First, Last).
  unsigned First = 0, Last = N;
  if (IsSHL) {
    Last = 0;
    for (unsigned I = 0; I < N; ++I)
      if (Live[I])
        Last = I + 1;
  } else {
    First = N;
    for (unsigned I = 0; I < N; ++I)
      if (Live[I]) {
        First = I;
        break;
      }
  }
  if (First >= Last) {               // все результаты мертвы
    finishDead();
    MI.eraseFromParent();
    return BB;
  }
  // Порядок цепочки: shl — снизу вверх (asl первым), sra/srl — сверху вниз.
  auto forChain = [&](auto F) {
    if (IsSHL)
      for (unsigned I = First; I < Last; ++I)
        F(I);
    else
      for (unsigned I = Last; I-- > First;)
        F(I);
  };
  // Звено слова I: asl (слово 0) / rol у shl; asr (слово N−1) / ror у sra;
  // ror у srl.
  auto stepOp = [&](unsigned I) -> unsigned {
    if (IsSHL)
      return I == 0 ? PDP11::ASL_r : PDP11::ROL_r;
    if (IsSRA)
      return I == N - 1 ? PDP11::ASR_r : PDP11::ROR_r;
    return PDP11::ROR_r;
  };

  // 1. Цепочка ×r на месте (порог — по живому окну слов).
  const bool ChainCase =
      ConstAmt &&
      (unsigned)AmtImm <= wideShiftChainMax(ISDOpc, Last - First);
  if (ChainCase) {
    Register Cur[4], Tmp[4];
    for (unsigned I = 0; I < N; ++I)
      Cur[I] = A[I];
    for (int S = 0; S < AmtImm; ++S) {
      if (!IsSHL && !IsSRA)
        BuildMI(*BB, MI, dl, TII.get(PDP11::CLC_cg));
      forChain([&](unsigned I) {
        Tmp[I] = V();
        BuildMI(*BB, MI, dl, TII.get(stepOp(I)), Tmp[I]).addReg(Cur[I]);
      });
      for (unsigned I = First; I < Last; ++I)
        Cur[I] = Tmp[I];
    }
    for (unsigned I = 0; I < N; ++I)
      MRI.replaceRegWith(D[I], Live[I] ? Cur[I] : A[I]);
    MI.eraseFromParent();
    return BB;
  }

  // 2. +eis, i32: пара (hi:lo) = (чётный:нечётный). Переменного srl здесь
  // нет (его выбрал цикл — ReplaceNodeResults): константа и регистр.
  if (EIS && N == 2 && !(IsSRL && !ConstAmt)) {
    const Register Lo = A[0], Hi = A[1];
    auto mkPair = [&](Register Even, Register Odd) {
      Register P = MRI.createVirtualRegister(&PDP11::GR32PairRegClass);
      BuildMI(*BB, MI, dl, TII.get(TargetOpcode::REG_SEQUENCE), P)
          .addReg(Even)
          .addImm(PDP11::sub_hi)
          .addReg(Odd)
          .addImm(PDP11::sub_lo);
      return P;
    };
    Register Cnt;
    if (!ConstAmt) {
      Cnt = Amt.getReg();
      if (!IsSHL) {                  // sra/srl — счётчик отрицается
        Register T = V();
        BuildMI(*BB, MI, dl, TII.get(PDP11::NEG_r), T).addReg(Cnt);
        Cnt = T;
      }
    }
    const int Count = IsSHL ? AmtImm : -AmtImm;
    auto ashc = [&](Register P) {
      Register Out = MRI.createVirtualRegister(&PDP11::GR32PairRegClass);
      if (ConstAmt)
        BuildMI(*BB, MI, dl, TII.get(PDP11::ASHC_PAIR_ri), Out)
            .addReg(P)
            .addImm(Count);
      else
        BuildMI(*BB, MI, dl, TII.get(PDP11::ASHC_PAIR_rr), Out)
            .addReg(P)
            .addReg(Cnt);
      return Out;
    };
    // Слово пары — COPY с подрегистром (EXTRACT_SUBREG MachineInstr из
    // вставки не превращается в COPY — урок 256).
    auto word = [&](Register Dst, Register Pair, unsigned Sub) {
      BuildMI(*BB, MI, dl, TII.get(TargetOpcode::COPY), Dst)
          .addReg(Pair, RegState::NoFlags, Sub);
    };
    if (!IsSHL && !IsSRA) {
      // srl, константа: логический сдвиг = арифметический + очистка верхних
      // r бит старшего слова.
      if (Live[0] || Live[1]) {
        Register Out = ashc(mkPair(Hi, Lo));
        if (Live[0])
          word(D[0], Out, PDP11::sub_lo);
        if (Live[1]) {
          Register T = V();
          word(T, Out, PDP11::sub_hi);
          BuildMI(*BB, MI, dl, TII.get(PDP11::BIC_ir), D[1])
              .addReg(T)
              .addImm((((1 << AmtImm) - 1) << (16 - AmtImm)) & 0xFFFF);
        }
      }
    } else {
      // shl / sra: одна пара, оба слова результата.
      Register Out = ashc(mkPair(Hi, Lo));
      if (Live[0])
        word(D[0], Out, PDP11::sub_lo);
      if (Live[1])
        word(D[1], Out, PDP11::sub_hi);
    }
    finishDead();
    MI.eraseFromParent();
    return BB;
  }

  // 3. Цикл SOB: новые блоки loop (тело) и exit (хвост блока после псевдо);
  // оба входят с уже выделенным кадром вызова (как emitShiftLoop).
  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator I = ++BB->getIterator();
  MachineBasicBlock *LoopBB = MF.CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *RemBB = MF.CreateMachineBasicBlock(LLVM_BB);
  const unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
  LoopBB->setCallFrameSize(CallFrameSize);
  RemBB->setCallFrameSize(CallFrameSize);
  MF.insert(I, LoopBB);
  MF.insert(I, RemBB);
  RemBB->splice(RemBB->begin(), BB,
                std::next(MachineBasicBlock::iterator(MI)), BB->end());
  RemBB->transferSuccessorsAndUpdatePHIs(BB);
  BB->addSuccessor(LoopBB);           // fallthrough в тело
  LoopBB->addSuccessor(LoopBB);       // «bne loop» назад
  LoopBB->addSuccessor(RemBB);        // выход — fallthrough
  Register Cnt = V();
  if (ConstAmt) {
    BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_ir), Cnt).addImm(AmtImm);
  } else {
    Cnt = Amt.getReg();               // сама величина (копию поставит RA)
    BB->addSuccessor(RemBB);          // «tst; beq exit»
    BuildMI(*BB, MI, dl, TII.get(PDP11::BRCC_r))
        .addImm(PDP11::BEQ_cg)
        .addReg(Cnt)
        .addMBB(RemBB);
  }

  // PHI — в начале тела (правило MachineVerifier): переносимые слова окна
  // и счётчик; пока по одному входу (из head).
  Register X[4], X2[4], C = V(), C2 = V();
  MachineInstrBuilder Phi[4];
  for (unsigned I = First; I < Last; ++I) {
    X[I] = V();
    Phi[I] = BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(TargetOpcode::PHI),
                     X[I])
                 .addReg(A[I])
                 .addMBB(BB);
  }
  MachineInstrBuilder PhiC =
      BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(TargetOpcode::PHI), C)
          .addReg(Cnt)
          .addMBB(BB);

  // Тело — один шаг цепочки.
  if (!IsSHL && !IsSRA)
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::CLC_cg));
  forChain([&](unsigned I) {
    X2[I] = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(stepOp(I)), X2[I]).addReg(X[I]);
  });

  // Обратная ветвь: «dec Rc; tst Rc; bne loop» (PDP11FormSOB сольёт в SOB).
  BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::DEC_r), C2).addReg(C);
  BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::BRCC_r))
      .addImm(PDP11::BNE_cg)
      .addReg(C2)
      .addMBB(LoopBB);

  // Вторые входы PHI — из тела цикла.
  for (unsigned I = First; I < Last; ++I)
    Phi[I].addReg(X2[I]).addMBB(LoopBB);
  PhiC.addReg(C2).addMBB(LoopBB);

  // Результат: без проверки нуля тело выполняется хотя бы раз — все
  // использования заменяются на x2; с проверкой — PHI в exit (источник
  // из head, когда величина была нулём). Мёртвые defs — входным словом.
  for (unsigned I = 0; I < N; ++I) {
    if (!Live[I]) {
      MRI.replaceRegWith(D[I], A[I]);
      continue;
    }
    if (ConstAmt)
      MRI.replaceRegWith(D[I], X2[I]);
    else
      BuildMI(*RemBB, RemBB->begin(), dl, TII.get(TargetOpcode::PHI), D[I])
          .addReg(A[I])
          .addMBB(BB)
          .addReg(X2[I])
          .addMBB(LoopBB);
  }
  MI.eraseFromParent();
  return RemBB;
}

// Цикл SOB и EIS-формы с регистровым счётчиком (E3.11, §8.1): псевдо
// SHL16L/SRA16L/SRL16L (константа класса цикла без EIS: 4..7, 12..14),
// SHL16V/SRA16V/SRL16V и ROTL16V/ROTR16V (переменная величина), а также
// ROTL16/ROTR16 с константой класса цикла (4..7, 12 без EIS). Функция в
// SSA: каждое звено тела — свежий vreg (копии двухадресных форм поставит
// TwoAddressInstructionPass: MOV не трогает C, цепочки по C живы).
//
//   head:   %cnt = MOV_ir #n              (константа; проверки нуля нет)
//           %cnt = величина — без команды  (переменная величина)
//           [%m = BIC_ir %cnt, #177760 — вращение: величина mod 16]
//           BRCC_r <BEQ_cg>, %cnt, exit   (переменная: SOB с нулём —
//                                          65536 итераций; «tst; beq» одним
//                                          псевдо-терминатором — правило
//                                          E2.5)
//   loop:   %x = PHI %src, head, %x2, loop      (все PHI — в начале блока)
//           [%t = PHI %src, head, %t2, loop]    (вращение вправо: копия t)
//           %c = PHI %cnt, head, %c2, loop      (счётчик — тоже переносимое
//                                              значение: %c2 определено в
//                                              теле, без PHI не SSA)
//           тело: asl / asr / clc; ror / asl; adc / clc; ror t; ror x
//           %x2 = …; [%t2 = …]
//           %c2 = DEC_r %c;  BRCC_r <BNE_cg>, %c2, loop
//   exit:   без проверки нуля: replaceRegWith(dst, x2);
//           с проверкой: %dst = PHI %src, head, %x2, loop
//
// Обратная ветвь — «dec; tst; bne» (DEC_r + псевдо-терминатор BRCC_r), а не
// SOB_cg напрямую. Копии PHIElimination встают ДО первого терминатора, т. е.
// между dec и ветвью; на -O0 нет коалесцера, они остаются командами MOV, а
// MOV ставит N/Z — «tst» внутри BRCC_r восстанавливает флаги. В команду SOB
// пару «dec Rc; tst Rc; bne L» сливает проход PDP11FormSOB ПОСЛЕ
// регаллокации (копий между ними уже нет, регистр один), если тело
// умещается в диапазон SOB; иначе остаётся форма §12. SOB_cg прямо из
// вставки невозможен: значение, определённое ТЕРМИНАТОРОМ и переносимое
// через цикл, PHIElimination копирует до терминатора (использование до
// определения), а быстрый аллокатор -O0 ставит запись слота ПОСЛЕ ветви —
// на пути back edge она мертва: бесконечный цикл.
//
// +eis, переменная величина (без цикла, без маски): shl «ash Rc,R»; sra
// «neg Rc; ash Rc,R»; srl — пара (0:x): «clr Reven; mov Rodd,x; neg Rc;
// ashc Rc,Reven», результат — младшее слово; вращения «mov Rodd,x; [neg
// Rc;] ashc Rc,Rodd; mov Rodd,dst» (счётчик — младшие 6 бит со знаком, для
// нечётного R каждый шаг — 16-битное вращение: итог зависит от n mod 16).
static MachineBasicBlock *emitShiftLoop(MachineInstr &MI,
                                        MachineBasicBlock *BB) {
  MachineFunction &MF = *BB->getParent();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const bool EIS = MF.getSubtarget<PDP11Subtarget>().hasEIS();
  const unsigned Opc = MI.getOpcode();
  bool IsSHL = false, IsSRA = false, IsRot = false, Right = false;
  bool ConstAmt = false;
  switch (Opc) {
  case PDP11::SHL16L: ConstAmt = true; IsSHL = true; break;
  case PDP11::SRA16L: ConstAmt = true; IsSRA = true; break;
  case PDP11::SRL16L: ConstAmt = true; break;
  case PDP11::SHL16V: IsSHL = true; break;
  case PDP11::SRA16V: IsSRA = true; break;
  case PDP11::SRL16V: break;
  case PDP11::ROTL16: ConstAmt = true; IsRot = true; IsSHL = true; break;
  case PDP11::ROTR16: ConstAmt = true; IsRot = true; Right = true; break;
  case PDP11::ROTL16V: IsRot = true; IsSHL = true; break;
  case PDP11::ROTR16V: IsRot = true; Right = true; break;
  default:
    llvm_unreachable("PDP11: emitShiftLoop — неожиданный псевдо");
  }
  const DebugLoc dl = MI.getDebugLoc();
  const Register Dst = MI.getOperand(0).getReg();
  const Register Src = MI.getOperand(1).getReg();
  const MachineOperand &Amt = MI.getOperand(2);
  auto V = [&]() {
    return MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
  };

  // +eis, переменная величина: команды на месте (копии связок «$src1 = $dst»
  // поставит TwoAddressInstructionPass, уберёт коалесцер -O1+).
  if (EIS && !ConstAmt) {
    const Register AmtReg = Amt.getReg();
    if (IsRot) {
      // «ashc Rc,Rodd» — нечётный регистр; rotr — счётчик отрицается.
      Register Cnt = AmtReg;
      if (Right) {
        Cnt = V();
        BuildMI(*BB, MI, dl, TII.get(PDP11::NEG_r), Cnt).addReg(AmtReg);
      }
      Register Odd = MRI.createVirtualRegister(&PDP11::GR16OddRegClass);
      BuildMI(*BB, MI, dl, TII.get(PDP11::ASHC_rr), Odd)
          .addReg(Src)
          .addReg(Cnt);
      BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_rr), Dst).addReg(Odd);
    } else if (IsSHL || IsSRA) {
      // «ash Rc,R»; sra — «neg Rc; ash Rc,R» (счётчик знаковый).
      Register Cnt = AmtReg;
      if (IsSRA) {
        Cnt = V();
        BuildMI(*BB, MI, dl, TII.get(PDP11::NEG_r), Cnt).addReg(AmtReg);
      }
      BuildMI(*BB, MI, dl, TII.get(PDP11::ASH_rr), Dst)
          .addReg(Src)
          .addReg(Cnt);
    } else {
      // srl: пара (0:x), «ashc Rc,Reven» со счётчиком −n; результат —
      // младшее слово пары (sub_lo = нечётный регистр).
      Register Zero = V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::CLR_r), Zero);
      Register Pair = MRI.createVirtualRegister(&PDP11::GR32PairRegClass);
      BuildMI(*BB, MI, dl, TII.get(TargetOpcode::REG_SEQUENCE), Pair)
          .addReg(Zero)
          .addImm(PDP11::sub_hi)
          .addReg(Src)
          .addImm(PDP11::sub_lo);
      Register Cnt = V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::NEG_r), Cnt).addReg(AmtReg);
      Register Out = MRI.createVirtualRegister(&PDP11::GR32PairRegClass);
      BuildMI(*BB, MI, dl, TII.get(PDP11::ASHC_PAIR_rr), Out)
          .addReg(Pair)
          .addReg(Cnt);
      // Результат — младшее слово пары: COPY с подрегистром (EXTRACT_SUBREG
      // MachineInstr остался бы до ExpandPostRAPseudos: его превращает в
      // COPY только InstrEmitter для DAG-узлов).
      BuildMI(*BB, MI, dl, TII.get(TargetOpcode::COPY), Dst)
          .addReg(Out, RegState::NoFlags, PDP11::sub_lo);
    }
    MI.eraseFromParent();
    return BB;
  }

  // Цикл: новые блоки loop (тело) и exit (хвост блока после псевдо). Оба
  // входят с уже выделенным кадром вызова — иначе MachineVerifier после
  // ISel падает на цикле внутри последовательности вызова (дефект (b),
  // PDP11-STATE-EN.md sec. 3.13; канон X86/RISCV/AVR).
  const BasicBlock *LLVM_BB = BB->getBasicBlock();
  MachineFunction::iterator I = ++BB->getIterator();
  MachineBasicBlock *LoopBB = MF.CreateMachineBasicBlock(LLVM_BB);
  MachineBasicBlock *RemBB = MF.CreateMachineBasicBlock(LLVM_BB);
  unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
  LoopBB->setCallFrameSize(CallFrameSize);
  RemBB->setCallFrameSize(CallFrameSize);
  // Layout: head → loop → exit.
  MF.insert(I, LoopBB);
  MF.insert(I, RemBB);
  RemBB->splice(RemBB->begin(), BB,
                std::next(MachineBasicBlock::iterator(MI)), BB->end());
  RemBB->transferSuccessorsAndUpdatePHIs(BB);
  BB->addSuccessor(LoopBB);           // fallthrough в тело
  LoopBB->addSuccessor(LoopBB);       // «bne loop» назад
  LoopBB->addSuccessor(RemBB);        // выход — fallthrough
  if (!ConstAmt)
    BB->addSuccessor(RemBB);          // «tst; beq exit»

  // Счётчик: константа — «mov #n,Rc»; переменная — сама величина (копию
  // поставит PHIElimination/коалесцер: величина может быть жива после
  // цикла, а dec/sob её уничтожает); вращение — «bic #177760,Rc» (mod 16:
  // цикл не длиннее 15 итераций; результат после n итераций тот же).
  Register Cnt = V();
  if (ConstAmt) {
    BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_ir), Cnt).addImm(Amt.getImm());
  } else if (IsRot) {
    BuildMI(*BB, MI, dl, TII.get(PDP11::BIC_ir), Cnt)
        .addReg(Amt.getReg())
        .addImm(0177760);
  } else {
    Cnt = Amt.getReg();
  }
  // Проверка нуля — псевдо-терминатор «tst Rc; beq exit» (правило E2.5).
  if (!ConstAmt)
    BuildMI(*BB, MI, dl, TII.get(PDP11::BRCC_r))
        .addImm(PDP11::BEQ_cg)
        .addReg(Cnt)
        .addMBB(RemBB);

  // PHI — в начале тела (правило MachineVerifier): переносимые значения x,
  // [t], счётчик c; пока по одному входу (из head).
  Register X = V(), X2 = 0, T = 0, T2 = 0, C = V(), C2 = V();
  MachineInstrBuilder PhiX =
      BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(TargetOpcode::PHI), X)
          .addReg(Src)
          .addMBB(BB);
  MachineInstrBuilder PhiT;
  if (Right) {
    T = V();
    PhiT = BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(TargetOpcode::PHI), T)
               .addReg(Src)
               .addMBB(BB);
  }
  MachineInstrBuilder PhiC =
      BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(TargetOpcode::PHI), C)
          .addReg(Cnt)
          .addMBB(BB);

  // Тело — один шаг таблицы E3.10.
  if (IsRot && Right) {
    // «clc; ror t; ror x»: t идёт «впереди» x простым сдвигом, его бит 0
    // через C встаёт в бит 15 x.
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::CLC_cg));
    T2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ROR_r), T2).addReg(T);
    X2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ROR_r), X2).addReg(X);
  } else if (IsRot) {
    // «asl; adc».
    Register A = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ASL_r), A).addReg(X);
    X2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ADC_r), X2).addReg(A);
  } else if (IsSHL) {
    X2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ASL_r), X2).addReg(X);
  } else if (IsSRA) {
    X2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ASR_r), X2).addReg(X);
  } else {
    // «clc; ror».
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::CLC_cg));
    X2 = V();
    BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::ROR_r), X2).addReg(X);
  }

  // Обратная ветвь: «dec Rc; tst Rc; bne loop» (PDP11FormSOB сольёт в SOB).
  BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::DEC_r), C2).addReg(C);
  BuildMI(*LoopBB, LoopBB->end(), dl, TII.get(PDP11::BRCC_r))
      .addImm(PDP11::BNE_cg)
      .addReg(C2)
      .addMBB(LoopBB);

  // Вторые входы PHI — из тела цикла.
  PhiX.addReg(X2).addMBB(LoopBB);
  if (Right)
    PhiT.addReg(T2).addMBB(LoopBB);
  PhiC.addReg(C2).addMBB(LoopBB);

  // Результат: без проверки нуля тело выполняется хотя бы раз — все
  // использования dst заменяются на x2; с проверкой — PHI в exit (источник
  // из head, когда величина была нулём).
  if (ConstAmt)
    MRI.replaceRegWith(Dst, X2);
  else
    BuildMI(*RemBB, RemBB->begin(), dl, TII.get(TargetOpcode::PHI), Dst)
        .addReg(Src)
        .addMBB(BB)
        .addReg(X2)
        .addMBB(LoopBB);
  MI.eraseFromParent();
  return RemBB;
}

// Вращение i16 (E3.10, §8.1): псевдо ROTL16/ROTR16 «dst = rot src, #amt»
// — цепочка шагов (каждый — СВЕЖИЙ vreg: функция в SSA; копии двухадресных
// форм ASL_r/ADC_r/ROL_r/ROR_r поставит TwoAddressInstructionPass — копия
// MOV может встать и между «asl» и «adc»: MOV не трогает C, цепочки по C
// живы). Вправо: ROR — 17-битный сдвиг ЧЕРЕЗ C, перед каждым шагом C =
// текущий бит 0 — его даёт ROR копии t («mov t,x; clc; ror t; ror x»; t
// двигается «впереди», простым сдвигом). При +eis и величине 4..15 — ASHC
// по нечётному регистру (§1.4 п.5: 16-битное вращение одного регистра),
// счётчик −n для rotr; rotr 15 = rotl 1 (2 слова против 3). Класс цикла
// без EIS (4..7, 12) — цикл SOB: emitShiftLoop (E3.11).
static MachineBasicBlock *emitRotate(MachineInstr &MI,
                                     MachineBasicBlock *BB) {
  MachineFunction &MF = *BB->getParent();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const bool EIS = MF.getSubtarget<PDP11Subtarget>().hasEIS();
  const bool Right = MI.getOpcode() == PDP11::ROTR16;
  const unsigned N = MI.getOperand(2).getImm();   // 1..15
  const DebugLoc dl = MI.getDebugLoc();
  const Register Dst = MI.getOperand(0).getReg();
  Register Cur = MI.getOperand(1).getReg();
  auto V = [&]() {
    return MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
  };
  // При +eis величины 4..15 — «ashc #amt,Rodd» (кроме rotr 15: rotl 1
  // короче). Копию значения в нечётный регистр (связь «$src1 = $dst»)
  // ставит TwoAddressInstructionPass (COPY → MOV); C здесь не читается.
  if (EIS && N >= 4 && !(Right && N == 15)) {
    Register Odd = MRI.createVirtualRegister(&PDP11::GR16OddRegClass);
    BuildMI(*BB, MI, dl, TII.get(PDP11::ASHC_ri), Odd)
        .addReg(Cur)
        .addImm(Right ? -int(N) : int(N));
    BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_rr), Dst).addReg(Odd);
    MI.eraseFromParent();
    return BB;
  }
  // Направление и длина: 1..3 — шаги в своём направлении; 8 — только
  // «swab»; 9..11 — «swab» + (n−8) шагов; 13..15 — противоположное на
  // 16−n. Класс цикла 4..7, 12 без EIS — цикл SOB (E3.11); без циклов
  // (опция) те же величины идут шагами — раскладка не строится.
  if (!EIS && ShiftLoops && ((N >= 4 && N <= 7) || N == 12))
    return emitShiftLoop(MI, BB);
  const bool Opposite = N >= 13;
  const bool Swab = N >= 8 && N <= 11;
  const unsigned K = Opposite ? 16 - N : (Swab ? N - 8 : N);
  const bool DoRight = Opposite ? !Right : Right;
  if (Swab) {
    Register S = K == 0 ? Dst : V();
    BuildMI(*BB, MI, dl, TII.get(PDP11::SWAB_r), S).addReg(Cur);
    Cur = S;
  }
  if (!DoRight) {
    // («asl; adc»)×K: ASL ставит бит 15 в C, ADC подбирает его снизу.
    for (unsigned i = 0; i < K; ++i) {
      Register A = V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::ASL_r), A).addReg(Cur);
      Register D = i + 1 == K ? Dst : V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::ADC_r), D).addReg(A);
      Cur = D;
    }
  } else {
    // ОДНА копия t; каждый шаг: «clc; ror t; ror x» — t «впереди» x на
    // один простой сдвиг, его бит 0 = текущий бит 0 вращаемого x.
    Register T = V();
    BuildMI(*BB, MI, dl, TII.get(PDP11::MOV_rr), T).addReg(Cur);
    for (unsigned i = 0; i < K; ++i) {
      BuildMI(*BB, MI, dl, TII.get(PDP11::CLC_cg));
      Register T2 = V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::ROR_r), T2).addReg(T);
      T = T2;
      Register D = i + 1 == K ? Dst : V();
      BuildMI(*BB, MI, dl, TII.get(PDP11::ROR_r), D).addReg(Cur);
      Cur = D;
    }
  }
  MI.eraseFromParent();
  return BB;
}

// Переход по таблице (E3.13, §7.4/§12): псевдо BR_JT (индекс, таблица) →
//   %t = ASL_r %idx ; JMP_JT %t, %jti
// Таблица адресуется СЛОВАМИ, а режим 7 («@tbl(R)») считает X + R в
// байтах — индекс умножается на 2. Форма asl — двухадресная (ASL_r,
// $src = $dst) на свежем vreg: копию («mov Rt,Ridx») ставит
// TwoAddressInstructionPass, только если индекс жив после перехода (иначе
// asl на самом индексе); несвязанный псевдо SHL16 давал бы лишний mov при
// мёртвом индексе. Новых блоков нет — псевдо заменяется на месте.
static MachineBasicBlock *emitJumpTable(MachineInstr &MI,
                                        MachineBasicBlock *BB) {
  MachineFunction &MF = *BB->getParent();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const DebugLoc dl = MI.getDebugLoc();
  Register Tmp = MRI.createVirtualRegister(&PDP11::GR16AllocRegClass);
  BuildMI(*BB, MI, dl, TII.get(PDP11::ASL_r), Tmp)
      .addReg(MI.getOperand(0).getReg());
  BuildMI(*BB, MI, dl, TII.get(PDP11::JMP_JT))
      .addReg(Tmp)
      .add(MI.getOperand(1));
  MI.eraseFromParent();
  return BB;
}

MachineBasicBlock *PDP11TargetLowering::EmitInstrWithCustomInserter(
    MachineInstr &MI, MachineBasicBlock *BB) const {
  const TargetInstrInfo &TII = *BB->getParent()->getSubtarget().getInstrInfo();
  const DebugLoc dl = MI.getDebugLoc();
  MachineRegisterInfo &MRI = BB->getParent()->getRegInfo();

  // Форма BRCC_* для селект-ромба — по форме псевдо SELECT_cg_* (switch).
  unsigned BrccOpc;
  switch (MI.getOpcode()) {
  // Вращения i16 (E3.10, §8.1): цепочка шагов / SWAB / ASHC — emitRotate.
  case PDP11::ROTL16:
  case PDP11::ROTR16:
    return emitRotate(MI, BB);
  // Циклы SOB и EIS-формы с регистровым счётчиком (E3.11): emitShiftLoop
  // (возвращает exit-блок).
  case PDP11::SHL16L:
  case PDP11::SRA16L:
  case PDP11::SRL16L:
  case PDP11::SHL16V:
  case PDP11::SRA16V:
  case PDP11::SRL16V:
  case PDP11::ROTL16V:
  case PDP11::ROTR16V:
    return emitShiftLoop(MI, BB);
  // Сдвиги i32/i64 (E3.12, §8.2): цепочка / EIS-пара / цикл SOB —
  // emitWideShift (возвращает exit-блок для цикла).
  case PDP11::SHL32:
  case PDP11::SHL32V:
  case PDP11::SRA32:
  case PDP11::SRA32V:
  case PDP11::SRL32:
  case PDP11::SRL32V:
  case PDP11::SHL64:
  case PDP11::SHL64V:
  case PDP11::SRA64:
  case PDP11::SRA64V:
  case PDP11::SRL64:
  case PDP11::SRL64V:
    return emitWideShift(MI, BB);
  // Переход по таблице (E3.13, §7.4/§12): «asl; jmp @tbl(R)» —
  // emitJumpTable (на месте, новых блоков нет).
  case PDP11::BR_JT:
    return emitJumpTable(MI, BB);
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
  case PDP11::SELCCW2:
  case PDP11::SELCCW2I:
  case PDP11::SELCCW4:
  case PDP11::SELCCW4I:
  case PDP11::SELCCW2M2:
  case PDP11::SELCCW2M2I:
  case PDP11::SELCCW4M2:
  case PDP11::SELCCW4M2I:
  case PDP11::SELCCW2M4:
  case PDP11::SELCCW2M4I:
  case PDP11::SELCCW4M4:
  case PDP11::SELCCW4M4I:
    // Значение сравнения i32/i64 (E3.5) — см. emitWideSelectChain:
    // возвращает mergeMBB (хвост блока переехал туда), не thisMBB.
    return emitWideSelectChain(MI, BB, TII);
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
  // За merge стоит copyT: неявный fall-through хвоста — явная ветвь (E3.13).
  makeFallthroughExplicit(mergeMBB, TII, dl);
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
// Сдвиги и вращения i16 (E3.10/E3.11, §8.1); сдвиги i32/i64 (E3.12, §8.2)
//===----------------------------------------------------------------------===//

// Вращение — generic-раскладка (режим без циклов -pdp11-shift-loops=false:
// переменная величина и класс цикла 4..7, 12 без EIS): rotl(x,n) =
// or (shl x, n), (srl x, 16−n), rotr — зеркально. Узлы SHL/SRL затем
// легализуются сами (команды E3.10 либо libcall'ы); после легализации
// DAGCombiner НЕ сворачивает «or (shl),(srl)» обратно во вращение: его
// hasOperation — легален-только. Величина вращения — по модулю ширины
// (LangRef: llvm.fshl/fshr; DAGCombiner сворачивает rot x,c → rot x,c%16):
// обе величины маскируются «and 15», иначе при n ≥ 16 оба сдвига — poison
// (дефект E3.10: результат 0). Для n = 0 «x | x» = x — select не нужен.
static SDValue expandRotate(SDValue Op, SDValue X, SDValue Amt,
                            SelectionDAG &DAG) {
  SDLoc dl(Op);
  const bool Left = Op.getOpcode() == ISD::ROTL;
  SDValue A = Amt, Rest;
  if (const auto *C = dyn_cast<ConstantSDNode>(Amt)) {
    Rest = DAG.getConstant((16 - C->getZExtValue() % 16) % 16, dl, MVT::i16);
  } else {
    SDValue Fifteen = DAG.getConstant(15, dl, MVT::i16);
    A = DAG.getNode(ISD::AND, dl, MVT::i16, Amt, Fifteen);
    Rest = DAG.getNode(ISD::AND, dl, MVT::i16,
                       DAG.getNode(ISD::SUB, dl, MVT::i16,
                                   DAG.getConstant(16, dl, MVT::i16), A),
                       Fifteen);
  }
  SDValue L = DAG.getNode(Left ? ISD::SHL : ISD::SRL, dl, MVT::i16, X, A);
  SDValue R = DAG.getNode(Left ? ISD::SRL : ISD::SHL, dl, MVT::i16, X, Rest);
  return DAG.getNode(ISD::OR, dl, MVT::i16, L, R);
}

// Таблица §8.1 (последовательности — PDP11InstrInfo::expandPostRAPseudo и
// EmitInstrWithCustomInserter; каждая из них проверена исполнением на
// симуляторе до включения в компилятор):
//   * сдвиг на константу: 1..3 — «asl»/«asr»×n, srl — «clc; ror»×n; 8 —
//     «swab; clrb» / «swab; movb R,R» / «swab; bic #177400»; 9..11 — то же
//     + (n−8) повторов; 15 — «ror; ror; bic #77777» / «tst; sxt» /
//     «rol; rol; bic #177776»; при +eis 4..7 и 9..14 — «ash #±n» (srl —
//     «ash #-n; bic #<старшие n бит>», маска ПОСЛЕ ash: бит 15 — часть
//     результата); без EIS 4..7, 12..14 — цикл SOB «mov #n,Rc; 1: шаг;
//     dec Rc; tst Rc; bne 1b» (→ sob, PDP11FormSOB; E3.11);
//   * вращение на константу (по модулю 16): влево 1..3 — («asl; adc»)×n,
//     вправо 1..3 — «mov t,x; (clc; ror t; ror x)×n» (ROR — 17-битный сдвиг
//     ЧЕРЕЗ C: перед каждым шагом C = текущий бит 0 — его даёт ROR копии),
//     8 — «swab», 9..11 — «swab» + (n−8) шагов, 13..15 — противоположное
//     направление на 16−n; при +eis 4..15 — «ashc #n,Rodd» (счётчик −n для
//     rotr), кроме rotr 15 = rotl 1 (2 слова против 3).
// Узел — ОДИН на операцию: раскрытия не оставляют копий внутри
// последовательностей. sra #15 — расширение знака: «tst src; sxt dst».
// Сдвиги i32/i64 (E3.12, §8.2) — ReplaceNodeResults + emitWideShift:
// n = 16·q + r — пересылка слов на q (материал DAG) + сдвиг M слов на r:
// M = 1 — эта таблица на одном слове; M > 1 — цепочка ×r («asl lo; rol hi»,
// «asr hi; ror lo», «clc; ror hi; ror lo»; i64 — 4 звена), пока она не
// длиннее цикла (wideShiftChainMax: i32 — shl/sra r <= 3, srl r <= 2; i64 —
// r <= 2), иначе цикл SOB с телом из цепочки; при +eis i32 — вместо цикла
// «ashc #±r,Reven» над парой (hi:lo) = (чётный:нечётный), srl — «ashc #-r;
// bic #<верхние r бит>,Reven»; переменная — «ashc Rc,Reven» / «neg Rc;
// ashc» (shl/sra) либо цикл с проверкой нуля (переменный srl при +eis, i64).
SDValue PDP11TargetLowering::LowerShift(SDValue Op, SelectionDAG &DAG) const {
  const unsigned Opc = Op.getOpcode();
  const bool IsRot = Opc == ISD::ROTL || Opc == ISD::ROTR;
  SDValue X = Op.getOperand(0);
  SDValue Amt = Op.getOperand(1);
  SDLoc dl(Op);
  const auto *C = dyn_cast<ConstantSDNode>(Amt);
  if (!C) {
    // Переменная величина: ОДИН целевой узел → псевдо с custom-вставкой
    // (цикл SOB без EIS / команды при +eis — emitShiftLoop); без циклов —
    // libcall / маскированная раскладка (величина вращения — по модулю 16)
    if (!ShiftLoops)
      return IsRot ? expandRotate(Op, X, Amt, DAG) : LowerShiftLibCall(Op, DAG);
    const unsigned V = IsRot ? (Opc == ISD::ROTL ? PDP11ISD::ROTLV
                                                 : PDP11ISD::ROTRV)
                     : Opc == ISD::SHL   ? PDP11ISD::SHLV
                     : Opc == ISD::SRA   ? PDP11ISD::SRAV
                                         : PDP11ISD::SRLV;
    return DAG.getNode(V, dl, MVT::i16, X, Amt);
  }
  uint64_t N = C->getZExtValue();
  if (IsRot) {
    N %= 16;            // величина вращения — по модулю ширины
    if (N == 0)
      return X;
    // Класс цикла 4..7, 12 без EIS: цикл построит вставка того же псевдо
    // ROTL16/ROTR16 (без циклов — маскированная раскладка).
    if (!hasEIS(DAG) && ((N >= 4 && N <= 7) || N == 12) && !ShiftLoops)
      return expandRotate(Op, X, DAG.getConstant(N, dl, MVT::i16), DAG);
    // Обычная (не целевая) константа: паттерн «(i16 imm:$amt)» матчит
    // ISD::Constant, селектор сам конвертирует её в imm-операнд псевдо
    // (EmitConvertToTarget — как у MUL_ir/DIV_ir).
    return DAG.getNode(Opc == ISD::ROTL ? PDP11ISD::ROTLI
                                        : PDP11ISD::ROTRI,
                       dl, MVT::i16, X, DAG.getConstant(N, dl, MVT::i16));
  }
  if (N == 0)           // генерик сворачивает раньше (IR-билдер); защитно
    return X;
  if (N >= 16)          // poison: любой верный код (раскрытие — «clr»)
    N = 16;
  const bool LoopClass = (N >= 4 && N <= 7) || (N >= 12 && N <= 14);
  if (!hasEIS(DAG) && LoopClass && !useShiftLoop(DAG, Opc, true))
    return LowerShiftLibCall(Op, DAG);   // только -pdp11-shift-loops=false
  // Класс цикла без EIS — узел SHLV/SRAV/SRLV с величиной-константой
  // (паттерн «(i16 imm)» выбирает псевдо SHL16L/…, цикл — emitShiftLoop);
  // иначе — узел SHLI/SRAI/SRLI (псевдо SHL16/…, раскрытие после
  // регаллокации). Обычная константа — как выше: паттерн матчит
  // ISD::Constant.
  const unsigned Node = !hasEIS(DAG) && LoopClass
                            ? (Opc == ISD::SHL   ? PDP11ISD::SHLV
                               : Opc == ISD::SRA ? PDP11ISD::SRAV
                                                 : PDP11ISD::SRLV)
                            : (Opc == ISD::SHL   ? PDP11ISD::SHLI
                               : Opc == ISD::SRA ? PDP11ISD::SRAI
                                                 : PDP11ISD::SRLI);
  return DAG.getNode(Node, dl, MVT::i16, X,
                     DAG.getConstant(N, dl, MVT::i16));
}

//===----------------------------------------------------------------------===//
// Libcall'ы для операций без инструкций (E3.1, §11)
//===----------------------------------------------------------------------===//

// Сдвиг i16 с libcall'ом — режим без циклов (-pdp11-shift-loops=false;
// переменная величина и класс цикла без EIS): один вызов
// __ashlhi3/__ashrhi3/__lshrhi3 (значение и счётчик — слова, результат —
// R0). Возвращается только значение вызова: цепочка начинается от входного
// узла функции и упорядочивается легализатором (как у generic-libcall'ов
// ExpandLibCall).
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

// Деление i16 (E3.1; E3.9 — команда при +eis). Сюда приходят:
//   * sdivrem/udivrem i16 (Custom при любом CPU): DAGCombiner объединяет
//     sdiv и srem с общими операндами в ОДИН узел;
//   * одиночные sdiv/srem i16 при +eis (LowerOperation).
// Знаковое деление при +eis — целевой узел PDP11ISD::DIVREM (§8.3): значение
// 0 — частное (sub_hi пары GR32Pair, чётный регистр), значение 1 — остаток
// (sub_lo, R+1); селектор строит псевдо DIVMOD_rr/ir (одна команда; у
// одиночного узла второе значение мертво — два одинаковых псевдо сливаются
// CSE машинных узлов, поэтому «x/c + x%c» — тоже одна команда и на -O0).
// Иначе (udivrem всегда: DIV знаковый; sdivrem без +eis) — MERGE_VALUES(sdiv,
// srem), каждый легализуется действием LibCall (два вызова).
SDValue
PDP11TargetLowering::LowerDIVREM(SDValue Op, SelectionDAG &DAG) const {
  const unsigned Opc = Op.getOpcode();
  const bool IsSigned = Opc == ISD::SDIVREM || Opc == ISD::SDIV ||
                        Opc == ISD::SREM;
  const bool IsSingle = Opc == ISD::SDIV || Opc == ISD::SREM;
  if (IsSigned && hasEIS(DAG))
    return DAG.getNode(PDP11ISD::DIVREM, SDLoc(Op),
                       DAG.getVTList(MVT::i16, MVT::i16), Op.getOperand(0),
                       Op.getOperand(1));
  // Одиночные sdiv/srem имеют Custom-действие только при +eis (конструктор)
  // — сюда они без +eis не попадают.
  assert(!IsSingle && "PDP11: одиночные sdiv/srem i16 — Custom только при +eis");
  SDValue Ops[2] = {Op.getOperand(0), Op.getOperand(1)};
  SDValue Div = DAG.getNode(IsSigned ? ISD::SDIV : ISD::UDIV, SDLoc(Op),
                            MVT::i16, Ops);
  SDValue Rem = DAG.getNode(IsSigned ? ISD::SREM : ISD::UREM, SDLoc(Op),
                            MVT::i16, Ops);
  SDLoc dl(Op);
  return DAG.getMergeValues({Div, Rem}, dl);
}

// Деление i16 «дешёвое» (E3.9, §8.3) — на любом CPU: одна команда DIV при
// +eis, иначе один libcall __divhi3/__modhi3. Флаг читает только
// DAGCombiner (и TTI-хук preferToKeepConstantsAttached для InstCombine):
// (1) «x / 2^k», «x % 2^k» НЕ заменяются сдвигами (BuildSDIVPow2 /
//     BuildSREMPow2 базового класса возвращают сам узел): DIV / libcall не
//     дороже цепочки сдвигов (без EIS часть величин — libcall и с E3.10);
// (2) sdiv+srem объединяются в SDIVREM и при КОНСТАНТНОМ делителе;
// (3) «x % C → x − (x/C)·C» не строится;
// (4) проверка делимости «(x % C) == 0» НЕ строится через mul/rotr
//     (TargetLowering::SimplifySetCC): до E3.10 та последовательность
//     вообще не выбиралась — «Cannot select: i16 = rotr» при C, не равном
//     степени двойки (дефект generic-свёртки, найден на E3.9: «n % 10 ==
//     0» падало на всех уровнях и обоих CPU; вращения — E3.10); теперь
//     она выбрана бы, но дороже одного libcall'а / DIV.
// Деления i32/i64 с константой — как было (их деления — libcall'ы по
// Expand-типу); меняется только проверка делимости «(x % C) == 0» — через
// тип результата setcc (i1): один вызов остатка вместо 5-6.
// Кандидат E3.10+/E4: «(x % 2^k) == 0» → BIT (сейчас — libcall/DIV).
bool PDP11TargetLowering::isIntDivCheap(EVT VT, AttributeList Attr) const {
  // i1 — тип результата setcc: так SimplifySetCC спрашивает о свёртке
  // «(x % C) == 0» для ОПЕРАНДА ЛЮБОЙ ширины. Для i32/i64 та свёртка
  // работала (ротация раскрывается по словам), но стоила 5-6 libcall'ов;
  // с флагом — один __modsi3/__moddi3 и сравнение. Для i16 она не
  // работала вовсе (см. выше). Деление i32/i64 с константой (DAGCombiner
  // visitSDIVLike) флаг НЕ трогает: там он спрашивается с типом операнда.
  return VT == MVT::i16 || VT == MVT::i1;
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
