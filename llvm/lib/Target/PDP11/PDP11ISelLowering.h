//===-- PDP11ISelLowering.h - DAG Lowering интерфейс PDP-11 ------*- C++
//-*-===//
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
//   * i1/i8 → Promote к i16 (действие по умолчанию), i32/i64 → Expand;
//     ADD/SUB i32/i64 — Custom → целевые узлы ADD32/ADD64/SUB32/SUB64
//     (цепочки ADD/ADC и SUB/SBC, E3.3); сравнение i32/i64 — Custom:
//     условие ветви → BR_CC_WIDE2/BR_CC_WIDE4 (цепочка блоков «CMP слова;
//     Bcc», E3.4), значение → SELECT_CC_WIDE* (та же цепочка + ромб
//     значений, E3.5);
//   * адреса — PDP11ISD::Wrapper (§7.4, паттерны MOV_ir «#sym» +
//     SelectAddr в режимы 37/6);
//   * косвенные переходы (E3.13, §7.4/§12): brind → JMP_r по паттерну ISD
//     (действия легализации не требует); BR_JT и JumpTable i16 — Custom →
//     узел PDP11ISD::BR_JT (индекс + Wrapper над таблицей) → псевдо BR_JT
//     → emitJumpTable («asl; jmp @tbl(R)»); таблицу печатает AsmPrinter.
//   * load/store i16 — паттерны MOV_rm/mr/im + спиллы MOV_mr/rm.
//   * ветвления (E2.5, §12/§7.6; фикс дефекта E2.5): BRCOND → Expand
//     (генерик строит BR_CC из setcc), BR_CC i16 → Custom → EmitCMP
//     (константа — в источник; TargetCC=опкод Bcc_cg) + PDP11ISD::BR_CC
//     с операндами сравнения → псевдо-терминатор «сравнение + ветвь»
//     BRCC_* (узла CMP нет); SETCC вне ветвления и SELECT_CC → Custom →
//     PDP11ISD::SELECT_CC → псевдо SELECT_cg_* (ромб —
//     EmitInstrWithCustomInserter); SELECT i16 → Expand.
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
//   * сужение загрузки (shouldReduceLoadWidth): точное сужение слова до
//     байта разрешено (SEXTLOAD/ZEXTLOAD — E3.6: байтовые загрузки есть),
//     сужение до anyext-байта запрещено — стековый i8/i1-аргумент читается
//     словом (E2.7);
//   * байтовые операции i8/i1 (E3.6, §7.4/§7.5): формы MOVB_rr/rm/mr/im —
//     паттерны; zextload i8 → Expand («MOVB; BIC #177400»), загрузки i1 →
//     Promote; данные без выравнивания (allowsMisalignedMemoryAccesses).
//   * операции без инструкций — libcall'ы (E3.1, §11; имена описывает
//     PDP11SystemLibrary в llvm/include/llvm/IR/RuntimeLibcalls.td):
//     mul i16 — при +mul Custom: узел PDP11ISD::MUL → формы MUL_rr/
//     MUL_ir («mul src,Rodd», E3.7), без +mul — LibCall; sdiv/srem i16 —
//     при +eis Custom: узел PDP11ISD::DIVREM → псевдо DIVMOD_rr/ir («mov;
//     sxt; div src,Reven», E3.9), иначе LibCall; udiv/urem i16 — всегда
//     LibCall (DIV знаковый); i32/i64 div/rem — генерик по Expand-типу;
//     сдвиги/вращения i16 — Custom: константа — команды по таблице §8.1
//     (E3.10; переменная величина и класс цикла без EIS — цикл SOB / команды
//     EIS, E3.11; опция -pdp11-shift-loops=false — libcall),
//     udivrem,
//     подсчёт битов — Custom → makeLibCall; soft-float f32/f64 —
//     генерик (SoftenFloat) без целевого кода; умножение с переполнением:
//     i16 при +mul — узел MUL_LOHI (E3.8), без +mul — честный отказ; i32 —
//     libcall __muldi3 удвоенной ширины + одно сравнение i32 (E3.14);
//     i64 — Expand (generic: 3-4 вызова __muldi3); llvm.{s,u}mul.fix[.sat]
//     i16/i32 — честный
//     отказ (вне рамок ТЗ; масштаб 0 без насыщения — mul; i64 — generic
//     через __muldi3; E3.14);
//   * полное произведение i16 (E3.8, §8.3): узел MUL_LOHI (слова произведения
//     со знаком; формы MUL_PAIR_rr/ir — «mul src,Reven», пара GR32Pair);
//     строит его только целевой DAGCombine при +mul (PerformDAGCombine):
//     «mul (sext i16 a), (sext i16 b)» i32/i64 — одна MUL вместо __mulsi3
//     (zext/zext — старшее слово с поправками), llvm.{s,u}mul.with.overflow
//     i16 — произведение + флаг (узлы UMULO i16, созданные generic-кодом,
//     принимает LowerOperation — та же связка buildMulOverflow16; E3.14).
//     Действия легализации не меняются: ISD-узлы
//     MULHS/MULHU/*MUL_LOHI остаются Expand (их generic-создатели
//     BuildSDIV/expandMUL/expandMULO проверяют isOperationLegalOrCustom, а с
//     Custom-действием деление на константу шло бы через mulh и пословные
//     сдвиги; пересмотр — E4);
//   * логика i16 (E3.2, §9): and/xor/not/bswap селектируются паттернами
//     (BIC_ir с инверсией маски, XOR_rr, COM_r, SWAB_r); двухинструкционные
//     AND_rr («COM; BIC») и XOR_ir («MOV #imm; XOR») — псевдо с
//     EmitInstrWithCustomInserter; действий легализации не требуют.
//   * многословные ADD/SUB i32/i64 (E3.3, §7.4): ReplaceNodeResults строит
//     узлы ADD32/SUB32/ADD64/SUB64 (слова lo…hi) → псевдо; цепочки
//     ADD/ADC и SUB/SBC собирает EmitInstrWithCustomInserter.
//   * сдвиги i32/i64 (E3.12, §8.2): ReplaceNodeResults строит узлы SHL32/
//     SRA32/SRL32, SHL64/SRA64/SRL64 (слова lo…hi; пересылка слов на 16·q —
//     материал DAG, M = 1 — таблица i16) → псевдо SHL32/…/SRL64V; цепочку,
//     цикл SOB или «ashc» над парой собирает emitWideShift.
//   * ветвление по сравнению i32/i64 (E3.4, §7.4): lowerWideBrCC строит
//     узел BR_CC_WIDE2/BR_CC_WIDE4 (слова lo…hi; свёртки против 0/−1
//     сужают сравнение до BR_CC i16) → псевдо BRCCW*; цепочку блоков
//     «CMP слова; Bcc» собирает EmitInstrWithCustomInserter.
//   * значение сравнения i32/i64 (E3.5, §7.4/§7.6): lowerWideSetcc /
//     lowerWideSelectCC / ReplaceNodeResults(SELECT) строят узел
//     SELECT_CC_WIDE* (плечи — слова значений; 1/0 — материализация) →
//     псевдо SELCCW*; та же цепочка блоков + ромб значений (PHI на каждое
//     слово) собирает EmitInstrWithCustomInserter; хук
//     computeKnownBitsForTargetNode снимает генерическую маску «and x, 1».
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H
#define LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H

#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/TargetLowering.h"

namespace llvm {

class PDP11Subtarget;

/// Защитная диагностика ReplaceNodeResults (SETCC с нелегальным
/// результатом — недостижима: результат SETCC в DAG — i1, его продвигает
/// генерик). Значение сравнения i32/i64 реализовано на E3.5 (ветвление —
/// E3.4).
[[noreturn]] void reportFatalWideSetcc();

class PDP11TargetLowering : public TargetLowering {
public:
  explicit PDP11TargetLowering(const TargetMachine &TM,
                               const PDP11Subtarget &STI);

  /// Custom-легализация (§7.4, этапы E2.4/E2.5/E2.6):
  ///   * GlobalAddress/ExternalSymbol/BlockAddress — продюсеры
  ///     PDP11ISD::Wrapper (материал «#sym» — MOV_ir; сворачивание в
  ///     режимы адресации — SelectAddr);
  ///   * JumpTable (E3.13) — тот же Wrapper над таблицей переходов
  ///     (LowerJumpTable; потребитель один — BR_JT); BR_JT — узел
  ///     PDP11ISD::BR_JT → псевдо BR_JT (LowerBR_JT);
  ///   * BR_CC/SETCC/SELECT_CC i16 — сравнения (E2.5): EmitCMP → TargetCC,
  ///     ветви/селект — целевые узлы с операндами сравнения
  ///     (BRCC_*/SELECT_cg_*);
  ///   * MUL i16 (E3.7): при +mul — целевой узел PDP11ISD::MUL → формы
  ///     MUL_rr/MUL_ir (приёмник — нечётный регистр GR16Odd);
  ///   * SDIV/SREM i16 (E3.9): при +eis — целевой узел PDP11ISD::DIVREM
  ///     (значение 0 — частное, 1 — остаток; псевдо DIVMOD_rr/ir — «mov;
  ///     sxt; div src,Reven»), иначе сюда не попадают (действие LibCall);
  ///   * SHL/SRA/SRL и (E3.10) ROTL/ROTR i16 — LowerShift: константа —
  ///     целевой узел SHLI/SRAI/SRLI/ROTLI/ROTRI → псевдо (раскрытия), 0 —
  ///     сам операнд; переменная величина и класс цикла без EIS (E3.11) —
  ///     узел SHLV/SRAV/SRLV/ROTLV/ROTRV → псевдо с custom-вставкой
  ///     (emitShiftLoop: цикл SOB либо команды ASH/ASHC при +eis); без
  ///     циклов (-pdp11-shift-loops=false) — libcall / раскладка
  ///     or(shl,srl) с масками mod 16;
  ///     Сдвиги i32/i64 (E3.12) перехватывает типовая легализация
  ///     (ReplaceNodeResults) — сюда они не попадают;
  ///   * UMULO/SMULO (E3.8/E3.14): i16 при +mul из IR перехватывает
  ///     PerformDAGCombine до легализации; сюда попадает любой узел i16,
  ///     созданный generic-кодом, — при +mul та же связка
  ///     (buildMulOverflow16), без +mul — честный отказ; i32 —
  ///     ReplaceNodeResults (lowerWideMulOverflow32: libcall __muldi3 +
  ///     сравнение i32), i64 — Expand (его раскладка создаёт UMULO i32);
  ///   * llvm.{s,u}mul.fix[.sat] i16 (E3.14): результат легальный, операнд
  ///     масштаба i32 — нет (типовая легализация его не расширяет — сама не
  ///     умеет): масштаб 0 без насыщения — mul, иначе честный отказ (вне
  ///     рамок ТЗ); i32 — ReplaceNodeResults (то же), i64 — generic;
  ///   * BR_CC i32/i64 и BRCOND с i1-условием «setcc i32/i64» (E3.4):
  ///     lowerWideBrCC/lowerWideBrcond — перехват на типовой легализации,
  ///     до генерик-расщепления с его select_cc-деревьями: целевой узел
  ///     BR_CC_WIDE2/4 → цепочка блоков (прочие i1-условия — пустой
  ///     результат, генерик); SETCC i32/i64 (копия SETCC' — zext i1 →
  ///     значение 0/1, i1-аргумент/возврат) и SELECT_CC с операндами i32/i64
  ///     (select по icmp с плечами i16, sext i1 → i16) — lowerWideSetcc /
  ///     lowerWideSelectCC: узел SELECT_CC_WIDE2/4 → та же цепочка + ромб
  ///     значений (E3.5); ADD/SUB i32/i64 — ReplaceNodeResults (E3.3);
  ///   * FRAMEADDR/RETURNADDR/STACKSAVE/STACKRESTORE/DYNAMIC_STACKALLOC
  ///     (E2.6) — кадровые узлы; VASTART — честный отказ (varargs — E5).
  /// Незарегистрированные узлы → пустой результат (генерик, канон
  /// MSP430).
  SDValue LowerOperation(SDValue Op, SelectionDAG &DAG) const override;
  void ReplaceNodeResults(SDNode *N, SmallVectorImpl<SDValue> &Results,
                          SelectionDAG &DAG) const override;

  /// Целевой DAGCombine (E3.8, §8.3), только при +mul: «mul i32/i64» двух
  /// 16-битных операндов и llvm.{s,u}mul.with.overflow.i16 — узел MUL_LOHI
  /// (слова произведения со знаком; у переполнения флаг — сравнение старшего
  /// слова со знаком младшего / с нулём). Вызывается только для узлов из
  /// setTargetDAGCombine (конструктор). С E3.9 — ещё «x % -1» = 0 (на любом
  /// CPU): генерический путь «x % C → x − (x/C)·C», дававший эту свёртку,
  /// закрыт флагом isIntDivCheap.
  SDValue PerformDAGCombine(SDNode *N, DAGCombinerInfo &DCI) const override;

  /// Деление i16 «дешёвое» (E3.9, §8.3) — на ЛЮБОМ CPU: одна команда DIV при
  /// +eis, иначе один libcall __divhi3/__modhi3 — дешевле генерических
  /// последовательностей из сдвигов (до E3.10 сдвиги — libcall'ы). По флагу
  /// DAGCombiner:
  ///   * НЕ превращает «x / 2^k», «x % 2^k» в сдвиги (BuildSDIVPow2 /
  ///     BuildSREMPow2 базового класса возвращают сам узел);
  ///   * объединяет sdiv+srem с общим делителем — и КОНСТАНТНЫМ — в SDIVREM
  ///     (одна команда DIV / одна пара вызовов);
  ///   * НЕ строит «x % C → x − (x/C)·C» и проверку делимости «(x % C) == 0»
  ///     через mul/rotr (TargetLowering::SimplifySetCC): до E3.10 та
  ///     последовательность вообще не выбиралась («Cannot select: i16 =
  ///     rotr» — дефект generic-свёртки при C, не равном степени двойки;
  ///     найден на E3.9; вращения — E3.10), теперь она не дешевле одного
  ///     libcall'а / DIV.
  /// i1 — тип результата setcc: так SimplifySetCC спрашивает о свёртке
  /// «(x % C) == 0» для операнда любой ширины (для i32/i64: один вызов
  /// остатка вместо 5-6). Деления i32/i64 с константой флаг не трогает.
  bool isIntDivCheap(EVT VT, AttributeList Attr) const override;

  SDValue LowerGlobalAddress(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerExternalSymbol(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerBlockAddress(SDValue Op, SelectionDAG &DAG) const;
  /// Таблица переходов и переход по ней (E3.13, §7.4/§12): JumpTable i16 —
  /// TargetJumpTable → Wrapper (как адреса выше); BR_JT — узел
  /// PDP11ISD::BR_JT (цепочка, индекс i16, Wrapper таблицы) → псевдо
  /// BR_JT. Индекс — значение switch минус нижняя граница (диапазон
  /// проверен ветвью на default либо default недостижим); байтовое
  /// смещение (×2) строит вставка emitJumpTable.
  SDValue LowerJumpTable(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerBR_JT(SDValue Op, SelectionDAG &DAG) const;

  /// Ветвления/сравнения (E2.5, §12/§7.6; фикс дефекта E2.5): EmitCMP
  /// сворачивает константу в источник и возвращает TargetCC — опкод Bcc_cg
  /// (конвенция Cond[0]); узлы BR_CC/SELECT_CC несут операнды сравнения
  /// (флаги src−dst поставит раскрытие BRCC_*); BR_CC — ветвь, SELECT_CC
  /// — материализация setcc (1/0) и select.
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

  /// (E3.9b) Порядок «обращение к SP ↔ libcall чистого узла» (фикс
  /// мискомпиляции «VLA + кадры вызовов», -O1+): то из двух снижений,
  /// которое легализатор выполняет вторым, прицепляется после первого в
  /// согласованном с данными направлении (см. определения в .cpp):
  ///   * rememberSPAccess — запомнить снижение обращения к SP (динамическая
  ///     alloca, llvm.stacksave/stackrestore);
  ///   * chainAfterLibCalls — цепочка обращения к SP: после уже построенных
  ///     libcall'ов блока, не зависящих от него и не стоящих уже после
  ///     более позднего (по IR) обращения к SP;
  ///   * chainLibCallAfterSP — цепочка libcall'а чистого узла: после
  ///     сниженных и ещё не сниженных обращений к SP блока;
  ///   * spAccessDependsOnLibCall — зависит ли снижение обращения к SP от
  ///     заменяемого узла (тогда цепочку тянуть нельзя — цикл).
  void rememberSPAccess(SelectionDAG &DAG, SDValue Chain, SDNode *CopyA,
                        SDNode *CopyB = nullptr) const;
  SDValue chainAfterLibCalls(SelectionDAG &DAG, SDNode *SPNode,
                             SDValue Chain) const;
  SDValue chainLibCallAfterSP(SelectionDAG &DAG,
                              const TargetLowering::CallLoweringInfo &CLI,
                              SDValue Chain) const;
  bool spAccessDependsOnLibCall(SelectionDAG &DAG, SDNode *W, SDNode *N,
                                StringRef CalleeName, const SDLoc &dl) const;

  /// Сдвиги и вращения i16 (E3.10/E3.11, §8.1) — вход LowerOperation:
  ///   * константа — целевой узел SHLI/SRAI/SRLI (псевдо SHL16/SRA16/SRL16 —
  ///     раскрытие ПОСЛЕ регаллокации, PDP11InstrInfo::
  ///     expandPostRAPseudo: только там неразделима цепочка по N «tst;
  ///     sxt» — sra #15, расширение знака i16) или ROTLI/ROTRI (псевдо
  ///     ROTL16/ROTR16 — custom-вставка: нужен временный регистр или
  ///     нечётный регистр ASHC);
  ///   * переменная величина и (без EIS) класс цикла 4..7, 12..14 — узел
  ///     SHLV/SRAV/SRLV/ROTLV/ROTRV → псевдо SHL16L/…16V, ROTL16V/ROTR16V
  ///     (custom-вставка emitShiftLoop: цикл SOB без EIS, команды ASH/ASHC
  ///     при +eis); опция -pdp11-shift-loops=false — libcall (сдвиг) /
  ///     generic-раскладка or(shl,srl) с масками mod 16 (вращение); в
  ///     функции с minsize libcall выбирается, только если он короче цикла
  ///     (PDP11Subtarget::preferShiftLibcallForSize).
  ///   * сюда же приходит M = 1 широких сдвигов (E3.12): LowerShift одного
  ///     слова из ReplaceNodeResults — та же таблица и те же правила.
  SDValue LowerShift(SDValue Op, SelectionDAG &DAG) const;

  /// Libcall'ы для операций без инструкций (E3.1, §11).
  ///   * LowerShiftLibCall — сдвиг i16 с libcall'ом (режим без циклов
  ///     -pdp11-shift-loops=false: переменная величина; класс цикла без
  ///     EIS): один вызов __ashlhi3/__ashrhi3/__lshrhi3
  ///     (для i32/i64 тот же вызов строит ReplaceNodeResults — только
  ///     режим без циклов / minsize, E3.12);
  ///   * LowerDIVREM — SDIVREM/UDIVREM i16 (и одиночные SDIV/SREM i16 при
  ///     +eis): знаковое деление при +eis — узел PDP11ISD::DIVREM (одна
  ///     команда, E3.9); иначе — sdiv + srem / udiv + urem (два вызова);
  ///   * LowerBitCounting — CTPOP/CTLZ/CTTZ i16: __popcountsi2/__clzsi2;
  ///     cttz — через тождество cttz(x) = ctpop((x − 1) & ~x).
  SDValue LowerShiftLibCall(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerDIVREM(SDValue Op, SelectionDAG &DAG) const;
  SDValue LowerBitCounting(SDValue Op, SelectionDAG &DAG) const;

  /// Известные биты целевых узлов (E3.5): SELECT_CC_WIDE — одно из двух
  /// значений (бит известен, если одинаково известен в обоих плечах); для
  /// материализации 0/1 старшие биты известны нулевыми — DAGCombiner
  /// снимает генерическую маску «and x, 1» промоции zext i1.
  void computeKnownBitsForTargetNode(const SDValue Op, KnownBits &Known,
                                     const APInt &DemandedElts,
                                     const SelectionDAG &DAG,
                                     unsigned Depth = 0) const override;

  /// Хук getCopyToParts: расширение нулями i16 → {x, 0} для 32-битного
  /// аргумента libcall'а подсчёта битов без узла i32 (на этапе легализации
  /// операций все типы обязаны быть легальными). Прочие разбиения — generic.
  bool splitValueIntoRegisterParts(SelectionDAG &DAG, const SDLoc &DL,
                                   SDValue Val, SDValue *Parts,
                                   unsigned NumParts, MVT PartVT,
                                   std::optional<CallingConv::ID> CC)
      const override;

  /// Кастом-вставка (FinalizeISel сразу после ISel — функция ещё в SSA,
  /// vreg/PHI допустимы; двухадресные формы — с разными vreg dst/src,
  /// копии вставит TwoAddressInstructionPass):
  ///   * AND_rr → «COM; BIC» (x & y = x & ~(~y), E3.2);
  ///   * XOR_ir → «MOV #imm; XOR» (источник XOR — только регистр, E3.2);
  ///   * ADD32/ADD64/SUB32/SUB64 (и формы …I) → цепочки ADD/ADC и SUB/SBC
  ///     (E3.3, §7.4): перенос из младшего слова разносится по всем
  ///     старшим до прибавления следующего слова;
  ///   * BRCCW2/BRCCW2I/BRCCW4/BRCCW4I → цепочка блоков «CMP слова; Bcc»
  ///     (E3.4, §7.4): по одному BRCC_* на блок, старшее слово — в
  ///     исходном условии, младшие — беззнаковые; возвращает последний
  ///     блок цепочки;
  ///   * SELCCW2/SELCCW4/SELCCW{2,4}M{2,4} (+…I) → значение сравнения
  ///     i32/i64 (E3.5, §7.4/§7.6): та же цепочка + ромб значений (PHI в
  ///     merge на каждый результат); возвращает mergeMBB;
  ///   * SELECT_cg_* → ромб CFG (MSP430-канон Select16): BRCC_*
  ///     «сравнение + B<cc>» → блок «истина», fallthrough — «ложь», слияние
  ///     PHI;
  ///   * ROTL16/ROTR16 → вращение i16 (E3.10, §8.1): («asl; adc»)×k, «mov
  ///     t,x; (clc; ror t; ror x)×k» (ROR — 17-битный сдвиг ЧЕРЕЗ C: перед
  ///     каждым шагом C = текущий бит 0 — его даёт ROR копии t), SWAB (8;
  ///     9..11 — с шагами; 13..15 — противоположное направление), при +eis
  ///     4..15 — «ashc #amt,Rodd» (кроме rotr 15 = rotl 1); каждый шаг —
  ///     свежий vreg, копии двухадресных форм ставит TwoAddressInstruction
  ///     Pass (MOV не трогает C — цепочки живы).
  ///   * SHL16L/SRA16L/SRL16L, SHL16V/SRA16V/SRL16V, ROTL16V/ROTR16V и
  ///     ROTL16/ROTR16 константы класса цикла → emitShiftLoop (E3.11, §8.1):
  ///     цикл «mov #amt,Rc / [bic #177760,Rc] / [tst Rc; beq exit]; loop:
  ///     <тело>; dec Rc; tst Rc; bne loop» (PHI x, [t], счётчик; новая пара
  ///     блоков loop/exit, возвращает exit) либо при +eis «ash/ashc Rc,R»;
  ///     в SOB пару «dec; tst; bne» сливает после регаллокации проход
  ///     PDP11FormSOB.
  ///   * SHL32/SRA32/SRL32, SHL32V/SRA32V/SRL32V, SHL64/SRA64/SRL64,
  ///     SHL64V/SRA64V/SRL64V → сдвиги i32/i64 (E3.12, §8.2):
  ///     emitWideShift — цепочка ×r (пока не длиннее цикла), при +eis для
  ///     i32 «ashc #±r,Reven» над парой (REG_SEQUENCE + ASHC_PAIR_ri/rr,
  ///     COPY:sub_lo/sub_hi), иначе цикл SOB с телом из цепочки (та же
  ///     структура, что emitShiftLoop: PHI на каждое переносимое слово и
  ///     счётчик, «dec; tst; bne», возвращает exit).
  ///   * BR_JT → emitJumpTable (E3.13, §7.4/§12): «asl Rt,Ridx; jmp
  ///     @tbl(Rt)» — индекс ×2 двухадресной формой ASL_r на свежем vreg
  ///     (копию ставит TwoAddressInstructionPass, только если индекс жив
  ///     после перехода), затем JMP_JT (режим 7, символ таблицы
  ///     .LJTI<fn>_<i>); новых блоков нет.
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

  /// Сужение загрузки (E2.7 → E3.6): байтовые загрузки есть (MOVB_rm), и
  /// точное сужение слова до байта разрешено — little-endian: «sext_inreg
  /// (load i16), i8» → sextload i8 (одна MOVB), «and/srl (load i16), …» →
  /// байтовая загрузка. Сужение до anyext-байта («trunc (load i16)»)
  /// запрещено: слово читается словом — усечение продвинутого значения
  /// тождество, и AssertZext i8 над zeroext-аргументом не должен стоять
  /// над MOVB (знак байта ≥ 0200; сравнение полных регистров без маски).
  /// Проверка легальности сужения у DAGCombiner выполняется только после
  /// легализации — хук работает на всех уровнях.
  bool shouldReduceLoadWidth(
      SDNode *Load, ISD::LoadExtType ExtTy, EVT NewVT,
      std::optional<unsigned> ByteOffset = std::nullopt) const override;

  /// Данные не требуют выравнивания (E3.6): доступы i16 с align 1 —
  /// обычный MOV, без раскладки в байты (memcpy/memset align 1 — словами).
  bool allowsMisalignedMemoryAccesses(
      EVT VT, unsigned AddrSpace = 0, Align Alignment = Align(1),
      MachineMemOperand::Flags Flags = MachineMemOperand::MONone,
      unsigned *Fast = nullptr) const override;

  /// llvm.ctlz/cttz(x, i1 false) дешевле спекулировать, чем ветвиться:
  /// libcall подсчёта нулей даёт ширину типа для нулевого аргумента, а
  /// CodeGenPrepare (despeculateCountZeros) иначе превращает вызов в
  /// «icmp eq x, 0» + ветвление + phi — сравнение i32/i64 (ветвление по
  /// нему есть с E3.4, но это чистый расход команд). Хуки оставлены;
  /// пересмотр — кандидат E3.14.
  bool isCheapToSpeculateCttz(Type *Ty) const override;
  bool isCheapToSpeculateCtlz(Type *Ty) const override;

  /// Сдвиги — команды (i16 — E3.10/E3.11, §8.1; i32/i64 — E3.12, §8.2), но
  /// генерические свёртки «значение сравнения через сдвиг» («(x < 0) ? A :
  /// 0 → and (srl x, bw−1), A» и родственные) всё равно дороже цепочки
  /// CMP/Bcc — запрещены (канон MSP430).
  bool shouldAvoidTransformToShift(EVT VT, unsigned Amount) const override;

private:
  /// Результат вызова: RetCC → CopyFromReg R0.. (канон MSP430 LowerCallResult).
  SDValue LowerCallResult(SDValue Chain, SDValue InGlue,
                          CallingConv::ID CallConv, bool isVarArg,
                          const SmallVectorImpl<ISD::InputArg> &Ins,
                          const SDLoc &dl, SelectionDAG &DAG,
                          SmallVectorImpl<SDValue> &InVals) const;

  /// Слот адреса возврата в кадре (RETURNADDR depth 0, §7.4): слово, на
  /// которое указывает SP при входе.
  /// Libcall подсчёта битов с одним 32-битным аргументом и результатом int
  /// (__popcountsi2/__clzsi2): слово X расширяется нулями хуком
  /// splitValueIntoRegisterParts.
  SDValue makeBitCountingLibCall(RTLIB::Libcall LC, SDValue X,
                                 SelectionDAG &DAG) const;

  /// cttz слова: ctpop((x − 1) & ~x) — одна команда BIC + libcall; для
  /// x = 0 даёт 16 (корректно и для llvm.cttz без poison).
  SDValue lowerCTTZ16(SDValue X, SelectionDAG &DAG) const;

  /// cttz i32/i64 по словам: cttz(x) = cttz(w0), если w0 ≠ 0, иначе
  /// 16 + cttz старшей части (тождество одним вызовом — ctpop((x − 1) &
  /// ~x) целиком — требует вычитания i32/i64 с заёмом: SUB32 есть с E3.3,
  /// замена — кандидат E4). Результат — младшее слово, старшие нулевые.
  SDValue lowerCTTZWide(SDValue Op, SelectionDAG &DAG) const;

  SDValue getReturnAddressFrameIndex(SelectionDAG &DAG) const;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11ISELLOWERING_H
