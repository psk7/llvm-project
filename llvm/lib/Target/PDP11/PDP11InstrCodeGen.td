//===-- PDP11InstrCodeGen.td - CodeGen-only инструкции PDP-11 ----*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// CodeGen-слой PDP-11 (PDP11.md §6.1 п.2): инструкции isCodeGenOnly=1 с
// обычными операндами (GR16Alloc/imm/метка) и их ISD-паттерны; перевод в
// канонические MC-мнемоники — InstrMapping «CodeGenToMC» (§6.1 п.3),
// подстановку режимов адресации выполняет PDP11MCInstLower (§6.1 п.3).
// Наполнение: E2.3 (ret и арифметика), E2.4 (load/store i16, спиллы,
// пролог SUB/ADD #n,SP), E2.5 (ветвления: BR_CC/SELECT_CC через CMP/
// BIT/TST + Bcc_cg, SELECT_cg, JMP_cg), E2.6 (вызовы: узел CALL/JSR,
// SP-формы MOV_rsp/SUBSP_2/ADDSP_2; PUSH/POP — пролог/эпилог с FP и CFI),
// E3.2 (логика i16: BIC_ir с инверсией маски, псевдо AND_rr/XOR_ir —
// «COM; BIC» и «MOV #imm; XOR», XOR_rr, паттерны COM_r/SWAB_r),
// E3.3 (многословные ADD/SUB i32/i64: узлы ADD32/ADD64/SUB32/SUB64,
// псевдо с цепочками ADD/ADC и SUB/SBC, формы ADC_r/SBC_r),
// E3.4 (ветвление по сравнению i32/i64: узлы BR_CC_WIDE2/BR_CC_WIDE4,
// псевдо BRCCW2/BRCCW2I/BRCCW4/BRCCW4I — цепочка блоков «CMP слова;
// Bcc» от EmitInstrWithCustomInserter),
// E3.5 (значение сравнения i32/i64: узлы SELECT_CC_WIDE*, псевдо
// SELCCW* — та же цепочка + ромб значений).
// E3.6 (байтовые операции i8/i1: формы MOVB_rr/rm/mr/im — sextload/truncstore
// i8, sign_extend_inreg i8; «neg (and x, 1)» для sign_extend_inreg i1).
// E3.7 (умножение i16: узел MUL, формы MUL_rr/MUL_ir — «mul src,Rodd»;
// приёмник — нечётный регистр, класс GR16Odd).
// E3.8 (полное произведение i16: узел MUL_LOHI, формы MUL_PAIR_rr/
// MUL_PAIR_ir — «mul src,Reven», результат — пара GR32Pair).
// E3.9 (деление i16 со знаком при +eis: узел DIVREM, псевдо DIVMOD_rr/
// DIVMOD_ir — «div src,Reven»; формы DIV_rr/DIV_ir и SXT_r).
// E3.10 (сдвиги/вращения i16 на константу, §8.1: узлы SHLI/SRAI/SRLI и
// ROTLI/ROTRI, псевдо SHL16/SRA16/SRL16 — раскрытие после регаллокации —
// и ROTL16/ROTR16 — custom-вставка; формы ASL_r/ASR_r/ROL_r/ROR_r/CLRB_r/
// CLC_cg, ASH_ri/ASHC_ri).
// E3.11 (циклы SOB и переменные величины сдвигов/вращений, §8.1: узлы
// SHLV/SRAV/SRLV/ROTLV/ROTRV, псевдо SHL16L/…16V, ROTL16V/ROTR16V —
// custom-вставка «dec; tst; bne»; форма SOB_cg — проход PDP11FormSOB после
// регаллокации; формы ASH_rr/ASHC_rr/ASHC_PAIR_rr с регистровым счётчиком).
// E3.12 (сдвиги i32/i64, §8.2: узлы SHL32/SRA32/SRL32, SHL64/SRA64/SRL64,
// псевдо SHL32/…32V, SHL64/…64V — custom-вставка emitWideShift: цепочка,
// цикл SOB с телом из цепочки, «ashc» над парой при +eis; форма
// ASHC_PAIR_ri «ashc #amt,Reven»).
// E3.13 (косвенные переходы, §7.4/§12: узел BR_JT, псевдо BR_JT —
// custom-вставка «asl; jmp @tbl(R)», формы JMP_JT/JMP_r; brind).
// Фикс дефекта E2.5: «сравнение + ветвь» — ОДИН псевдо-терминатор
// (BRCC_rr/BRCC_ir/BRCC_r/BRBIT_rr/BRBIT_ir) до последнего прохода перед
// эмитом; операнды сравнения — в узлах BR_CC/SELECT_CC (узла CMP нет).
//
// КАНОНИЧЕСКИЕ def-ы, участвующие в отношении CodeGenToMC, наследуют класс
// PDP11MCRel<...> (PDP11InstrFormats.td) — он и есть декларативная таблица
// соответствия: CodeGen-форма и каноническая инструкция с одинаковым
// MCName образуют строку отношения (CodeGen — ключ, каноническая —
// значение). Сама функция соответствия генерируется в
// PDP11GenInstrInfo.inc (секция GET_INSTRMAP_INFO): PDP11::CodeGenToMC.
//
// ВАЖНО (MSVC): файл обязан содержать хотя бы один SDNode — пустую таблицу
// описаний (PDP11GenSDNodeInfo.inc, массив нулевого размера) MSVC не
// компилирует; узлы объявлены: Wrapper (E2.1), RET_GLUE (E2.3),
// BR_CC/SELECT_CC (E2.5), CALL (E2.6), ADD32/SUB32/ADD64/SUB64 (E3.3),
// BR_CC_WIDE2/BR_CC_WIDE4 (E3.4), SELECT_CC_WIDE* (E3.5), MUL (E3.7),
// MUL_LOHI (E3.8), DIVREM (E3.9), SHLI/SRAI/SRLI/ROTLI/ROTRI (E3.10),
// SHLV/SRAV/SRLV/ROTLV/ROTRV (E3.11), SHL32/SRA32/SRL32/SHL64/SRA64/SRL64
// (E3.12), BR_JT (E3.13).
//
//===----------------------------------------------------------------------===//

//===----------------------------------------------------------------------===//
// Целевые ISD-узлы (namespace llvm::PDP11ISD; enum генерируется TableGen
// в PDP11GenSDNodeInfo.inc — GET_SDNODE_ENUM).
//===----------------------------------------------------------------------===//

// Обёртка адреса (глобал/внешний символ/BlockAddress): результат и
// операнд — один тип (i16-указатель); снимок MSP430Wrapper.
// На E2.4 ISelLowering заворачивает адреса в PDP11ISD::Wrapper; паттерны
// ниже выбирают материал MOV_ir — режим 27 «#sym» (non-PIC, §7.4:
// PC-relative 67 — режим для PIC, §14.3).
def SDT_PDP11Wrapper : SDTypeProfile<1, 1, [SDTCisSameAs<0, 1>]>;
def PDP11Wrapper      : SDNode<"PDP11ISD::Wrapper", SDT_PDP11Wrapper>;

// Возврат: цепочка (+ результаты в регистрах как вариадик-операнды,
// MSP430-канон RET_GLUE). Использует LowerReturn (E2.3, минимальный
// Использует LowerReturn (RetCC_PDP11: R0..R3 — E2.6).
def PDP11retglue : SDNode<"PDP11ISD::RET_GLUE", SDTNone,
                          [SDNPHasChain, SDNPOptInGlue, SDNPVariadic]>;

// Сравнение и потребители флагов (E2.5, §12/§7.6; узел перестроен фиксом
// дефекта E2.5). Отдельного узла CMP с glue НЕТ: на PDP-11 MOV ставит N/Z,
// и копия phi/регаллокатора, попавшая между CMP и Bcc (PHIElimination
// вставляет копии перед ПЕРВЫМ ТЕРМИНАТОРОМ блока, а CMP терминатором не
// был), молча подменяет флаги ветви. Поэтому:
//   * сравниваемые значения — операнды самого потребителя. BR_CC — цепочка
//     + цель (OtherVT) + TargetCC (i16, ОПКОД Bcc_cg — та же конвенция,
//     что Cond[0] analyzeBranch с E2.3) + LHS, RHS в ИСХОДНОМ порядке
//     (для «a op b» LHS=a, RHS=b — соответствие условий прямое, свопы
//     EmitCMP MSP430 не нужны); селектируется ОДНИМ псевдо-терминатором
//     «сравнение + ветвь» BRCC_* (см. «Управление потоком»);
//   * SELECT_CC — истинное/ложное значение + TargetCC + LHS, RHS — псевдо
//     SELECT_cg_* (материализация setcc и select — вставка ромба
//     EmitInstrWithCustomInserter, MSP430-канон Select16; ветвь ромба —
//     тот же BRCC_*).
def SDT_PDP11BrCC     : SDTypeProfile<0, 4, [SDTCisVT<0, OtherVT>,
                                             SDTCisVT<1, i16>,
                                             SDTCisSameAs<2, 3>]>;
def SDT_PDP11SelectCC : SDTypeProfile<1, 5, [SDTCisSameAs<0, 1>,
                                             SDTCisSameAs<1, 2>,
                                             SDTCisVT<3, i16>,
                                             SDTCisSameAs<4, 5>]>;
def PDP11brcc     : SDNode<"PDP11ISD::BR_CC", SDT_PDP11BrCC,
                            [SDNPHasChain]>;
def PDP11selectcc : SDNode<"PDP11ISD::SELECT_CC", SDT_PDP11SelectCC>;

// Сравнение i32/i64 для ВЕТВЛЕНИЯ (E3.4, §7.4): узел BR_CC_WIDE2/BR_CC_WIDE4
// → псевдо BRCCW2/BRCCW4 (и формы …I — вторая операнда константой; см.
// «Управление потоком»). Строит lowerWideBrCC (PDP11ISelLowering.cpp) на
// типовой легализации из BR_CC/BRCOND с широким сравнением. Раскрывает
// EmitInstrWithCustomInserter цепочкой блоков «CMP слова; Bcc» по одному
// анализируемому псевдо-терминатору BRCC_* на блок: старшее слово —
// знаковое условие, при равенстве — следующее слово с беззнаковым; в
// младшем слове ровно одна ветвь, исход «все слова равны» — fallthrough.
// Операнды профиля (цепочка исключена — как у SDT_PDP11BrCC): цель
// (OtherVT), условие $cc, слова a0..a{n-1} первой операнды, слова
// b0..b{n-1} второй. Два точных профиля (2/4 слова), не вариадик — как
// SDT_PDP11BinW2/W4; все слова — i16 (константа и регистр для матчера
// неразличимы).
def SDT_PDP11BrCCW2 : SDTypeProfile<0, 6, [SDTCisVT<0, OtherVT>,
                                           SDTCisVT<1, i16>,
                                           SDTCisVT<2, i16>,
                                           SDTCisVT<3, i16>,
                                           SDTCisVT<4, i16>,
                                           SDTCisVT<5, i16>]>;
def SDT_PDP11BrCCW4 : SDTypeProfile<0, 10, [SDTCisVT<0, OtherVT>,
                                            SDTCisVT<1, i16>,
                                            SDTCisVT<2, i16>,
                                            SDTCisVT<3, i16>,
                                            SDTCisVT<4, i16>,
                                            SDTCisVT<5, i16>,
                                            SDTCisVT<6, i16>,
                                            SDTCisVT<7, i16>,
                                            SDTCisVT<8, i16>,
                                            SDTCisVT<9, i16>]>;
def PDP11brccw2 : SDNode<"PDP11ISD::BR_CC_WIDE2", SDT_PDP11BrCCW2,
                          [SDNPHasChain]>;
def PDP11brccw4 : SDNode<"PDP11ISD::BR_CC_WIDE4", SDT_PDP11BrCCW4,
                          [SDNPHasChain]>;

// Значение сравнения i32/i64 (E3.5, §7.4/§7.6): узел SELECT_CC_WIDE2/
// SELECT_CC_WIDE4 — «select_cc» с пословным сравнением (одно значение i16:
// материализация 0/1, select по icmp i32/i64 с плечами i16, sext i1 → i16);
// формы …_M2/…_M4 — 2/4 результата (слова lo…hi): select с плечами i32/i64 —
// ОДНА цепочка и PHI на каждое слово. Строят lowerWideSetcc /
// lowerWideSelectCC / ReplaceNodeResults(SELECT) на типовой легализации;
// раскрывает EmitInstrWithCustomInserter (emitWideSelectChain): та же
// цепочка блоков «CMP слова; Bcc», что у BR_CC_WIDE, но адресаты ветвей —
// плечи ромба значений (канон SELECT_cg: merge с PHI на каждый результат).
// Операнды профиля: m слов истинного значения t, m слов ложного f, $cc =
// ISD::CondCode всего сравнения (i16-константа, как у BR_CC_WIDE), n слов
// a lo…hi, n слов b lo…hi; все — i16 (константа и регистр для матчера
// неразличимы). Шесть точных профилей (2/4 слова × 1/2/4 результата), не
// вариадик — как SDT_PDP11BinW2/W4.
def SDT_PDP11SelW2 : SDTypeProfile<1, 7,
                      [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                       SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                       SDTCisVT<6, i16>, SDTCisVT<7, i16>]>;

def SDT_PDP11SelW4 : SDTypeProfile<1, 11,
                      [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                       SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                       SDTCisVT<6, i16>, SDTCisVT<7, i16>, SDTCisVT<8, i16>,
                       SDTCisVT<9, i16>, SDTCisVT<10, i16>,
                       SDTCisVT<11, i16>]>;

def SDT_PDP11SelM2W2 : SDTypeProfile<2, 9,
                        [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                         SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                         SDTCisVT<6, i16>, SDTCisVT<7, i16>, SDTCisVT<8, i16>,
                         SDTCisVT<9, i16>, SDTCisVT<10, i16>]>;

def SDT_PDP11SelM2W4 : SDTypeProfile<2, 13,
                        [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                         SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                         SDTCisVT<6, i16>, SDTCisVT<7, i16>, SDTCisVT<8, i16>,
                         SDTCisVT<9, i16>, SDTCisVT<10, i16>,
                         SDTCisVT<11, i16>, SDTCisVT<12, i16>,
                         SDTCisVT<13, i16>, SDTCisVT<14, i16>]>;

def SDT_PDP11SelM4W2 : SDTypeProfile<4, 13,
                        [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                         SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                         SDTCisVT<6, i16>, SDTCisVT<7, i16>, SDTCisVT<8, i16>,
                         SDTCisVT<9, i16>, SDTCisVT<10, i16>,
                         SDTCisVT<11, i16>, SDTCisVT<12, i16>,
                         SDTCisVT<13, i16>, SDTCisVT<14, i16>,
                         SDTCisVT<15, i16>, SDTCisVT<16, i16>]>;

def SDT_PDP11SelM4W4 : SDTypeProfile<4, 17,
                        [SDTCisVT<0, i16>, SDTCisVT<1, i16>, SDTCisVT<2, i16>,
                         SDTCisVT<3, i16>, SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                         SDTCisVT<6, i16>, SDTCisVT<7, i16>, SDTCisVT<8, i16>,
                         SDTCisVT<9, i16>, SDTCisVT<10, i16>,
                         SDTCisVT<11, i16>, SDTCisVT<12, i16>,
                         SDTCisVT<13, i16>, SDTCisVT<14, i16>,
                         SDTCisVT<15, i16>, SDTCisVT<16, i16>,
                         SDTCisVT<17, i16>, SDTCisVT<18, i16>,
                         SDTCisVT<19, i16>, SDTCisVT<20, i16>]>;

def PDP11selw2 : SDNode<"PDP11ISD::SELECT_CC_WIDE2", SDT_PDP11SelW2>;
def PDP11selw4 : SDNode<"PDP11ISD::SELECT_CC_WIDE4", SDT_PDP11SelW4>;
def PDP11selw2m2 : SDNode<"PDP11ISD::SELECT_CC_WIDE2_M2", SDT_PDP11SelM2W2>;
def PDP11selw4m2 : SDNode<"PDP11ISD::SELECT_CC_WIDE4_M2", SDT_PDP11SelM2W4>;
def PDP11selw2m4 : SDNode<"PDP11ISD::SELECT_CC_WIDE2_M4", SDT_PDP11SelM4W2>;
def PDP11selw4m4 : SDNode<"PDP11ISD::SELECT_CC_WIDE4_M4", SDT_PDP11SelM4W4>;

// Вызов (E2.6, §7.2/§7.3; канон MSP430ISD::CALL): цепочка + адрес
// вызываемого (i16: TargetGlobalAddress/TargetExternalSymbol/константа/
// регистр) + вариадик-операнды (регистры аргументов как неявные uses,
// маска сохраняемых регистров — по типу результата вызываемого, §7.2);
// вход/выход glue сшивает CALLSEQ_START/END.
// Результатов-значений нет (только цепочка и glue: SDNPHasChain/SDNPOutGlue
// верификатор DAG добавляет к профилю сам); единственный операнд — адрес
// вызываемого (i16); -1 — вариадик (SDNPVariadic).
def SDT_PDP11Call : SDTypeProfile<0, -1, [SDTCisVT<0, i16>]>;
def PDP11call : SDNode<"PDP11ISD::CALL", SDT_PDP11Call,
                       [SDNPHasChain, SDNPOutGlue, SDNPOptInGlue, SDNPVariadic]>;

// CALLSEQ_START/END — общие ISD-узлы кадра вызова (канон MSP430callseq_*):
// селектируются в псевдо ADJCALLSTACKDOWN/UP (штатная семантика PEI).
def PDP11callseq_start :
                 SDNode<"ISD::CALLSEQ_START", SDCallSeqStart<[SDTCisVT<0, i16>, SDTCisVT<1, i16>]>,
                        [SDNPHasChain, SDNPOutGlue]>;
def PDP11callseq_end :
                 SDNode<"ISD::CALLSEQ_END",   SDCallSeqEnd<[SDTCisVT<0, i16>, SDTCisVT<1, i16>]>,
                        [SDNPHasChain, SDNPOptInGlue, SDNPOutGlue]>;
// and с единственным использованием — вход BIT-паттернов «тест битов»
// (§9.1: CMP(and x,y),0 → BIT — без загрузки в регистр; предикат
// hasOneUse обязателен). Многоразовое and BIT не поглощает: узел
// селектируется сам (псевдо AND_rr, E3.2 — «COM; BIC» — значение
// считается один раз), а CMP читает его результат регистром (TST).
// Без предиката BIT матчит и многоразовое and — тогда флаги ставит BIT,
// а значение всё равно считается заново (com; bic) — верно, но
// «com; bic; tst» короче после optimizeCompareInstr (E4: tst убирается).
def and_su : PatFrag<(ops node:$lhs, node:$rhs),
                     (and node:$lhs, node:$rhs),
                     [{ return N->hasOneUse(); }]>;

//===----------------------------------------------------------------------===//
// Декларативная таблица соответствия «CodeGen → каноническая MC»
// (PDP11.md §6.1 п.3). Строки — по MCName класса PDP11MCRel, колонки —
// по IsCanonicalMC: ключ (KeyCol) — CodeGen-форма, значение — каноническая.
// Генерируется PDP11::CodeGenToMC(uint32_t Opcode) — int32_t, −1 если
// инструкция в отношении не участвует.
//===----------------------------------------------------------------------===//

def CodeGenToMC : InstrMapping {
  let FilterClass = "PDP11MCRel";
  let RowFields = ["MCName"];
  let ColFields = ["IsCanonicalMC"];
  let KeyCol = ["0"];
  let ValueCols = [["1"]];
}

//===----------------------------------------------------------------------===//
// Базовый класс CodeGen-инструкции (§6.1 п.2)
//===----------------------------------------------------------------------===//

// Псевдо для CodeGen: не входит в ассемблер/дизассемблер/кодировщик
// (isCodeGenOnly; поле Inst нужно только для InstBits-таблицы
// MCCodeEmitter — значения все нули, форма никогда не эмитится напрямую).
// Размер (§6.2) задан здесь декларативно через field CGSize? Нет: единая
// точка расчёта — PDP11InstrInfo::getInstSizeInBytes (BranchRelaxation
// E2.5 читает только её; см. комментарий там).
class PDP11CG<dag outs, dag ins, string asm, list<dag> pattern> : Instruction {
  let Namespace = "PDP11";
  field bits<16> Inst;
  let isCodeGenOnly = 1;
  let hasNoSchedulingInfo = 1;
  dag OutOperandList = outs;
  dag InOperandList = ins;
  string AsmString = asm;
  list<dag> Pattern = pattern;
}

// Метка машинного блока — цель ветвей CodeGen (тип OtherVT, как
// jmptarget у MSP430). В PDP11MCInstLower превращается в выражение-
// ссылку на символ блока (канонический операнд PDP11BrTarget).
def cgbrtarget : Operand<OtherVT>;

// Операнд «память» CodeGen (§6.1 п.2, класс «m») — тройка MI-операндов
// (mode, base, disp), производимая ComplexPattern addr (SelectAddr):
//   * mode — код режима (imm): 1 = (R) при Disp==0 (без доп. слова);
//     3 = @#A — абсолютный non-PIC (§7.4; base несёт PC); 6 = X(R);
//     (косвенность @X(R)/@(R)+ и автоинк/автодек pi/pd — §9/E4);
//   * base — базовый регистр класса GR16 (R0..R7: slot принимает
//     SP после eliminateFrameIndex и PC — носитель синтетических
//     форм @#A/rel); ДО eliminateFrameIndex здесь сидит FrameIndex —
//     X(SP) подставит PEI (§7.3), смещение — в disp (соседний слот);
//   * disp — смещение (imm) либо символ (TargetGlobalAddress и др.,
//     Sym+offs): @#sym без базы, X(R) с симв. смещением — с базой.
let MIOperandInfo = (ops i16imm:$mode, GR16:$base, i16imm:$disp) in
def cgmem : Operand<i16>;

// Адресация SelectionDAG (§9.1): SelectAddr возвращает тройку
// (mode, base, disp). Распознаёт (R), X(R) — в т.ч. FrameIndex±const,
// add reg/const — и @#A (константа либо глобальный адрес, non-PIC).
// SelectAddrDeferred (@-косвенность, п.34 ТЗ) — этап E4 (§9.1);
// fi/pd/pi (автоинкремент) — §10, E4.
def addr : ComplexPattern<iPTR, 3, "SelectAddr", [], []>;

//===----------------------------------------------------------------------===//
// Двухоперандные формы (подмножество режимов r/i по плану E2.3;
// m/pi/pd — E2.4+). Операнды машинной формы: приёмник первый (def),
// источник — ПОСЛЕДНИЙ операнд; в канонической MC порядок аппаратный:
// источник, затем приёмник — переставляет PDP11MCInstLower.
//===----------------------------------------------------------------------===//

// «and x, not y» — прямое отображение BIC (dst &= ~src).
def andnot : PatFrag<(ops node:$lhs, node:$rhs),
                     (and node:$lhs, (not node:$rhs))>;

// FrameIndex → TargetFrameIndex для паттернов (канон RISCV/Sparc
// to_tframeindex): СВЕЖИЙ TargetFrameIndex, как в SelectAddr. Дефект
// E2.6..E3.3 (фикс — PDP11-STATE-EN.md sec. 3.12, тест frame-value.ll):
// лист frameindex в паттерне ADDframe клал в MI сам узел FrameIndex; когда
// тот же узел выбирался как ЗНАЧЕНИЕ (PDP11DAGToDAGISel::
// selectFrameIndexValue — морфинг на месте или замена всех использований),
// операнд $fi первого ADDframe становился результатом второго:
// «ADDframe %vreg, imm» без FrameIndex-операнда — PEI его не раскрывает,
// AsmPrinter даёт честный отказ. Затронуто любое «add FI, imm» как
// значение: адрес поля локала в вызов, ptrtoint, byval со смещением (все
// уровни оптимизации, включая -O0); select i32/i64 стековых аргументов
// (-O1+: DAGCombiner вталкивает смещения загрузок в select адресов).
// ПРАВИЛО: паттерн не кладёт в операнд MI невыбранный узел FrameIndex —
// только TargetFrameIndex.
def to_tframeindex : SDNodeXForm<frameindex, [{
  return CurDAG->getTargetFrameIndex(N->getIndex(), N->getValueType(0));
}]>;
def tfi_leaf : PatLeaf<(frameindex), [{ return true; }], to_tframeindex>;

// Байтовая загрузка для MOVB (E3.6): sextload i8 ИЛИ anyext-загрузка i8 —
// для MOVB это одна команда (приёмник-регистр получает расширенный знак
// байта, §1.4 п.1); zextload сюда не входит — действие Expand. Запись
// «два (set $dst …)» в одной инструкции TableGen запрещает («cannot set
// 'dst' multiple times») — поэтому общий PatFrag.
def ldi8sx : PatFrag<(ops node:$ptr), (unindexedload node:$ptr), [{
  auto *LD = cast<LoadSDNode>(N);
  return LD->getMemoryVT() == MVT::i8 &&
         (LD->getExtensionType() == ISD::EXTLOAD ||
          LD->getExtensionType() == ISD::SEXTLOAD);
}]>;

// MOV: пересылка. Паттерн-«копия» (set $dst, $src) НЕ объявляем:
// TableGen не умеет отличать её от «узел сам по себе» (RecordNode) и
// генерирует всесъедающую ветку матчера, перехватывающую ЛЮБЫЕ
// не сматченные ранее i16-узлы (ср. MSP430: их MOV16rr-паттерн
// генератором скипается). Реальные копии идут штатным путём
// COPY → expandPostRAPseudo → copyPhysReg (MOV_rr) — он реализован.
let Defs = [PSW] in {
def MOV_rr : PDP11CG<(outs GR16Alloc:$dst), (ins GR16Ptr:$src), "#MOV_rr",
                     []>,
            PDP11MCRel<"MOV">;
def MOV_ir : PDP11CG<(outs GR16Alloc:$dst), (ins i16imm:$src), "#MOV_ir",
                     [(set GR16Alloc:$dst, imm:$src)]>,
            PDP11MCRel<"MOV">;


// Адрес слота кадра как ЗНАЧЕНИЕ (E2.6; аналог MSP430 ADDframe): «dst =
// FI + disp». На PDP-11 нет LEA — eliminateFrameIndex превращает псевдо в
// «mov SP|FP,dst» (+ «add #off,dst» при ненулевом смещении). Нужен там, где
// адрес кадра уходит в регистр: byval-указатель, копия адреса alloca в
// виртуальный регистр (-O0), адрес для memcpy. Адреса load/store по-прежнему
// сворачивает SelectAddr (ComplexPattern addr) — пользователь-память
// поглощает add(fi,disp) раньше. «Голый» FrameIndex выбирает C++
// (PDP11DAGToDAGISel::selectFrameIndexValue: ADDframe fi, 0); «add FI, disp»
// как значение — паттерн ниже, со свежим TargetFrameIndex (tfi_leaf, см.
// перед блоком let Defs). Флаги — как у результата раскрытия (MOV_rr:
// Defs=[PSW]).
def ADDframe : PDP11CG<(outs GR16Alloc:$dst), (ins GR16:$fi, i16imm:$off),
                       "#ADDframe",
                       [(set GR16Alloc:$dst,
                             (add tfi_leaf:$fi, (i16 imm:$off)))]>;

// Память (E2.4, §6.1 п.2 «m»): load/store i16. Адрес — тройка cgmem
// (SelectAddr): глобал даёт @#sym (режим 3, non-PIC §7.4), локал —
// X(SP) (режим 6, FI-база — устранит eliminateFrameIndex §7.3),
// указатель в регистре — (R)/X(R).
def MOV_rm : PDP11CG<(outs GR16Alloc:$dst), (ins cgmem:$src), "#MOV_rm",
                     [(set GR16Alloc:$dst, (load addr:$src))]>,
            PDP11MCRel<"MOV">;
def MOV_mr : PDP11CG<(outs), (ins cgmem:$dst, GR16Alloc:$src), "#MOV_mr",
                     [(store GR16Alloc:$src, addr:$dst)]>,
            PDP11MCRel<"MOV">;

// Запись КОНСТАНТЫ в память: регистровый слот $src не может захватить
// голый Constant-узел («Cannot select store») — нужна отдельная форма
// «MOV #imm,mem» (канон MSP430: их MOV16mc).
def MOV_im : PDP11CG<(outs), (ins cgmem:$dst, i16imm:$src), "#MOV_im",
                     [(store (i16 imm:$src), addr:$dst)]>,
            PDP11MCRel<"MOV">;

// Байтовые операции (E3.6, §7.5): MOVB — единственная байтовая команда,
// приёмник-РЕГИСТР которой получает все 16 бит: «MOVB src,R» расширяет
// знак байта на весь регистр (§1.4 п.1). Поэтому:
//   * MOVB_rm — sextload i8 и anyext-загрузка i8 (ldi8sx: старшие биты
//     не важны, значение всё равно расширено знаком); результат — весь
//     регистр GR16Alloc, никаких подрегистров. zextload i8 отдельно не
//     селектируется: действие Expand (PDP11ISelLowering.cpp) — генерик
//     строит «and (extload), 255» → «MOVB_rm; BIC_ir #177400»;
//   * MOVB_rr — sign_extend_inreg i8 («movb R,R»): байт значения в
//     регистре со знаком (sext i8 → i16, знаковые сравнения и знаковое
//     деление i8). Приёмник только пишется (не RMW) — без tied-операнда;
//   * MOVB_mr / MOVB_im — truncstore i8: в память пишется ТОЛЬКО
//     адресуемый байт (соседний байт слова не трогается) — store i8
//     (store i1 генерик приводит к байту 0/1, LegalizeDAG).
// Прочие байтовые команды с приёмником-регистром меняют только младший
// байт (CLRB/BISB/INCB…, §7.5) — здесь не используются; RMW байта в
// памяти (CLRB/INCB с приёмником-памятью) — load/op/store до E4.
def MOVB_rr : PDP11CG<(outs GR16Alloc:$dst), (ins GR16Alloc:$src), "#MOVB_rr",
                      [(set GR16Alloc:$dst,
                            (sext_inreg GR16Alloc:$src, i8))]>,
             PDP11MCRel<"MOVB">;
def MOVB_rm : PDP11CG<(outs GR16Alloc:$dst), (ins cgmem:$src), "#MOVB_rm",
                      [(set GR16Alloc:$dst, (ldi8sx addr:$src))]>,
             PDP11MCRel<"MOVB">;
def MOVB_mr : PDP11CG<(outs), (ins cgmem:$dst, GR16Alloc:$src), "#MOVB_mr",
                      [(truncstore GR16Alloc:$src, addr:$dst)]>,
             PDP11MCRel<"MOVB">;
def MOVB_im : PDP11CG<(outs), (ins cgmem:$dst, i16imm:$src), "#MOVB_im",
                      [(truncstore (i16 imm:$src), addr:$dst)]>,
             PDP11MCRel<"MOVB">;
}

// RMW-формы: dst = dst <op> src; приёмник связан с первым входом
// (Constraints — двухадресность PDP-11). ir — непосредственный источник
// (#imm, режим 27). Тип оператора — SDPatternOperator: узел (add/or/…)
// или PatFrag (andnot для BIC).
class PDP11BinRmw<string mc, SDPatternOperator node, bit commutes = false>
  : PDP11CG<(outs GR16Alloc:$dst),
            (ins GR16Alloc:$src1, GR16Alloc:$src2),
            !strconcat("#", mc, "_rr"),
            [(set GR16Alloc:$dst, (node GR16Alloc:$src1, GR16Alloc:$src2))]> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
  let isCommutable = commutes;
}

class PDP11BinRmwImm<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$dst),
            (ins GR16Alloc:$src1, i16imm:$src2),
            !strconcat("#", mc, "_ir"),
            [(set GR16Alloc:$dst, (node GR16Alloc:$src1, imm:$src2))]> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}

def ADD_rr : PDP11BinRmw<"ADD", add, /*commutes*/ true>, PDP11MCRel<"ADD">;
def ADD_ir : PDP11BinRmwImm<"ADD", add>, PDP11MCRel<"ADD">;
def SUB_rr : PDP11BinRmw<"SUB", sub>, PDP11MCRel<"SUB">;
def SUB_ir : PDP11BinRmwImm<"SUB", sub>, PDP11MCRel<"SUB">;
def BIS_rr : PDP11BinRmw<"BIS", or, /*commutes*/ true>, PDP11MCRel<"BIS">;
def BIS_ir : PDP11BinRmwImm<"BIS", or>, PDP11MCRel<"BIS">;
def BIC_rr : PDP11BinRmw<"BIC", andnot>, PDP11MCRel<"BIC">;
def BIC_ir : PDP11BinRmwImm<"BIC", andnot>, PDP11MCRel<"BIC">;

//===----------------------------------------------------------------------===//
// Умножение i16 (E3.7, §8.3): MUL 070RSS — «mul src,Rodd»
//===----------------------------------------------------------------------===//
//
// Команда MUL умножает СОДЕРЖИМОЕ регистра R (биты 8-6, он же приёмник) на
// источник (любой режим адресации) и пишет результат в R. Регистр обязан
// быть НЕЧЕТНЫМ: при нечётном R команда оставляет младшие 16 бит
// произведения (§1.4 п.6), при чётном — 32-битное произведение в паре
// (R:R+1; старшее слово в чётном регистре) — формы MUL_PAIR ниже (E3.8);
// здесь класс приёмника GR16Odd = {R1,R3,R5} (при кадре с FP регистр R5
// зарезервирован
// — остаются R1/R3; R1/R3 callee-saved для функций с результатом ≤ i16,
// §7.2 — функция с умножением сохраняет и восстанавливает R1: цена ABI).
// Доступна при +mul (в т.ч. отдельно от EIS — К1801ВМ1Г) и при +eis. Без
// этих features действие легализатора — LibCall __mulhi3
// (PDP11ISelLowering.cpp): узел PDP11ISD::MUL не возникает.
//
// Двухадресная форма: множимое и произведение — один регистр
// (Constraints = "$src1 = $dst"). Классы связки РАЗНЫЕ: результат — GR16Odd,
// множимое — любой GR16Alloc (как у всех RMW-форм: селектор оставляет
// множимому его класс; TwoAddressInstructionPass вставляет «dst = COPY src1»
// перед MUL — обычный путь двухадресных форм). На -O1+ коалесцер сливает
// эту копию, переводя множимое в общий подкласс GR16Odd (CoalescerPair:
// getCommonSubClass): произведение предыдущего умножения, уже лежащее в
// нечётном регистре, второй MUL читает без пересылки; загрузка множимого
// пишется сразу в нечётный регистр. На -O0 копия остаётся командой MOV.
//
// Формы:   MUL_rr — «mul Rsrc,Rodd» (регистр-источник, 2 байта);
//          MUL_ir — «mul #imm,Rodd» (непосредственный источник, 4 байта).
// Источник-память (mul mem,Rodd) — с формами «память как операнд» (§9, E4).
// MUL_rr коммутативна (isCommutable): двухадресный проход/планировщик могут
// поменять операнды, выбрав tied-операндом тот, что уже в нечётном регистре.
// Флаги: Defs = [PSW] (N/Z по результату; точная таблица — getFlagEffects,
// E4); CodeGen флаги MUL не читает — потребитель всегда ставит их сам
// (TST/CMP внутри BRCC_*).
//
// Каким формам доходит узел: DAGCombiner (visitMUL) сворачивает БЕЗ проверки
// легальности «mul x, 2^k → shl x, k» (сдвиг — libcall до E3.10), «mul x, 1»,
// «mul x, 0», «mul x, -1 → 0-x», константу — в правую операнду; раскладка
// «mul x, (2^k ± 1)» в сдвиги — только с разрешения цели
// (decomposeMulByConstant; здесь не разрешена). До MUL_ir доходят прочие
// константы (3, 5, -7, 30000…); «x * 8» — НЕ MUL (закреплено тестом).
def SDT_PDP11Mul : SDTypeProfile<1, 2, [SDTCisSameAs<0, 1>,
                                        SDTCisSameAs<1, 2>]>;
def PDP11mul : SDNode<"PDP11ISD::MUL", SDT_PDP11Mul>;

def MUL_rr : PDP11CG<(outs GR16Odd:$dst),
                     (ins GR16Alloc:$src1, GR16Alloc:$src2),
                     "#MUL_rr",
                     [(set GR16Odd:$dst,
                           (PDP11mul GR16Alloc:$src1, GR16Alloc:$src2))]>,
            PDP11MCRel<"MUL"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
  let isCommutable = 1;
}
def MUL_ir : PDP11CG<(outs GR16Odd:$dst), (ins GR16Alloc:$src1, i16imm:$src2),
                     "#MUL_ir",
                     [(set GR16Odd:$dst,
                           (PDP11mul GR16Alloc:$src1, imm:$src2))]>,
            PDP11MCRel<"MUL"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}

//===----------------------------------------------------------------------===//
// Полное произведение i16 (E3.8, §8.3): «mul src,Reven» — пара регистров
//===----------------------------------------------------------------------===//
//
// При ЧЁТНОМ регистре-приёмнике R команда MUL оставляет 32-битное
// произведение СО ЗНАКОМ в паре (R:R+1): старшее слово — в чётном регистре
// R (sub_hi пары GR32Pair), младшее — в нечётном R+1 (sub_lo) (§1.4 п.6,
// §1.1). Множимое читается из того же чётного регистра R; содержимое R+1
// командой не читается.
//
// Форма: MUL_PAIR_rr / MUL_PAIR_ir — результат и первый источник — ПАРЫ
// (GR32Pair), связанные двухадресно (Constraints = "$src1 = $dst"): множимое
// обязано лежать в чётном регистре приёмника. Синтаксиса связки «$src1 =
// $dst.sub_hi» в TableGen нет (имена с точкой — только под-операнды), поэтому
// связываются целые пары: входную пару строит селектор (PDP11ISelDAGToDAG::
// selectMulLoHi) как REG_SEQUENCE(undef:sub_lo, множимое:sub_hi) — младшее
// слово входа не читается. Двухадресный проход вставляет «dst = COPY src1»
// (копия пары — copyPhysReg, два MOV), на -O1+ её убирает коалесцер; слова
// результата читают EXTRACT_SUBREG sub_lo / sub_hi (тот же селектор).
//
// Формы:  MUL_PAIR_rr — «mul Rsrc,Reven» (регистр-источник, 2 байта);
//         MUL_PAIR_ir — «mul #imm,Reven» (непосредственный источник, 4 байта).
// Некоммутативна: у источников разные классы (пара / слово), поменять их
// местами двухадресный проход не сможет. Паттерна нет — выбирает C++.
// Флаги: Defs = [PSW] (N/Z по младшему слову результата; CodeGen их не
// читает — потребитель всегда ставит их сам). Доступна при +mul и +eis —
// узел PDP11ISD::MUL_LOHI строится только тогда (PDP11ISelLowering.cpp).
//
// Узел PDP11ISD::MUL_LOHI — два результата i16 (младшее и старшее слово
// произведения СО ЗНАКОМ); строит его ТОЛЬКО целевой DAGCombine при +mul
// (PerformDAGCombine, E3.8): «mul (sext i16 a), (sext i16 b)» i32/i64 —
// одна MUL вместо вызова __mulsi3 (§8.3; zext/zext — старшее слово с
// поправками), и llvm.{s,u}mul.with.overflow.i16. ISD-узлы
// MULHS/MULHU/*MUL_LOHI i16 остаются Expand: их создатели (BuildSDIV/
// expandMUL/expandMULO) проверяют isOperationLegalOrCustom и открываются
// только с Custom-действием — а тогда деление на константу пошло бы через
// mulh + сдвиги-libcall'ы, а mul i32/i64 — «школьным» разложением.
// Пересмотр — E3.10 (сдвиги станут командами).
def SDT_PDP11MulLoHi : SDTypeProfile<2, 2, [SDTCisSameAs<0, 1>,
                                             SDTCisSameAs<1, 2>]>;
def PDP11mullhi : SDNode<"PDP11ISD::MUL_LOHI", SDT_PDP11MulLoHi>;

def MUL_PAIR_rr : PDP11CG<(outs GR32Pair:$dst),
                          (ins GR32Pair:$src1, GR16Alloc:$src2),
                          "#MUL_PAIR_rr",
                          []>,
                 PDP11MCRel<"MUL"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}
def MUL_PAIR_ir : PDP11CG<(outs GR32Pair:$dst),
                          (ins GR32Pair:$src1, i16imm:$src2),
                          "#MUL_PAIR_ir",
                          []>,
                 PDP11MCRel<"MUL"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}

// Спилы и восстановления пар (E3.8): ОДНА псевдоинструкция на обращение к
// объекту 4 байта — так требует регаллокатор (InlineSpiller включает в
// интервалы живости ровно одну вставленную инструкцию; канон RISCV — псевдо
// PseudoRV32ZdinxSD для спила GPRPair). Раскрываются двумя MOV_mr / MOV_rm
// (слова объекта: sub_lo в начале, sub_hi в слове +2) в
// PDP11InstrInfo::expandPostRAPseudo — после регаллокации и PEI (база
// FrameIndex в cgmem уже раскрыта eliminateFrameIndex). Строят их
// storeRegToStackSlot / loadRegFromStackSlot; паттернов нет. isPseudo —
// проход ExpandPostRAPseudos спрашивает цель только о псевдоинструкциях.
def SPILL_PAIR : PDP11CG<(outs), (ins cgmem:$dst, GR32Pair:$src),
                         "#SPILL_PAIR",
                         []> {
  let isPseudo = 1;
  let mayStore = 1;
}
def RELOAD_PAIR : PDP11CG<(outs GR32Pair:$dst), (ins cgmem:$src),
                          "#RELOAD_PAIR",
                          []> {
  let isPseudo = 1;
  let mayLoad = 1;
}

//===----------------------------------------------------------------------===//
// Деление i16 со знаком (E3.9, §8.3): «div src,Reven» — пара регистров
//===----------------------------------------------------------------------===//
//
// Команда DIV делит 32-битное СО ЗНАКОМ делимое пары (R:R+1; старшее слово
// в чётном регистре R, младшее в R+1) на источник: частное → R (sub_hi пары
// GR32Pair), остаток → R+1 (sub_lo), знак остатка — как у делимого (§1.4
// п.7). Делимое шириной 16 бит расширяется знаком: «MOV делимое,R+1; SXT R;
// DIV src,R» — MOV ставит N по делимому, SXT даёт 0177777 при N=1, иначе 0.
//
// Псевдо DIVMOD_rr / DIVMOD_ir: результат — ЦЕЛАЯ пара GR32Pair, операнды —
// делимое (слово) и делитель (регистр / #imm). Входной пары и двухадресной
// связки нет: делимое заносит в нечётный регистр само раскрытие —
// PDP11InstrInfo::expandPostRAPseudo (после регаллокации и PEI): «MOV_rr
// Rodd,делимое; SXT_r Reven; DIV_rr/ir src,Reven». Раскрывать ДО
// регаллокации (custom inserter FinalizeISel) нельзя: спиллы и копии
// регаллокатора — MOV, ставящий N/Z, — попали бы между MOV и SXT, и SXT
// читал бы чужой N; после регаллокации цепочка неразделима для всех общих
// проходов. isPseudo — проход ExpandPostRAPseudos спрашивает цель только о
// псевдоинструкциях. Паттернов нет — строит C++
// (PDP11DAGToDAGISel::selectDivRem), слова результата читают
// EXTRACT_SUBREG sub_hi (частное) / sub_lo (остаток) — только используемые.
//
// earlyclobber у результата DIVMOD_rr: раскрытие пишет нечётный регистр
// пары (MOV делимого) ДО того, как DIV прочтёт делитель-регистр. Для
// настоящей команды все чтения раньше любых записей, и регаллокатор вправе
// посадить делитель в регистр ТОЙ ЖЕ пары; здесь это портило бы делитель
// (найдено симулятором на репетиции E3.9: div_bz, пара R0:R1, делитель в
// R1 — «mov R0,R1» затирал его). Early clobber результата (Constraints
// «@earlyclobber $dst») запрещает делителю накладываться на пару-результат
// (FastRA и Greedy это учитывают). У DIVMOD_ir накладываться на пару может
// только делимое — оно читается первой же командой раскрытия, до любых
// записей; ограничение не нужно.
//
// Формы DIV_rr / DIV_ir — «div src,Reven» / «div #imm,Reven»: результат и
// первый источник — ПАРЫ (GR32Pair), связанные двухадресно (Constraints =
// "$src1 = $dst"): команда читает делимое из пары-приёмника и пишет в неё
// же. В MC уходит ЧЁТНЫЙ регистр пары + GenOp источника (AppendF3,
// PDP11MCInstLower — как MUL_PAIR). Селекция их не строит — только
// раскрытие DIVMOD; поэтому в MIR они существуют лишь после
// регаллокации, с физическими регистрами.
//
// Узел PDP11ISD::DIVREM — два результата i16 (значение 0 — частное, 1 —
// остаток); строит LowerOperation из SDIV/SREM/SDIVREM i16 при +eis
// (действия Custom; без +eis — libcall'ы __divhi3/__modhi3,
// PDP11ISelLowering.cpp). udiv/urem — всегда libcall: DIV знаковый
// (частное > 32767 не представимо, §8.3). Переполнение (V=1: делитель 0;
// INT16_MIN / −1 — регистры не определены, §1.4 п.7) по семантике LLVM —
// UB, дополнительной обработки нет.
def SDT_PDP11DivRem : SDTypeProfile<2, 2, [SDTCisSameAs<0, 1>,
                                           SDTCisSameAs<1, 2>]>;
def PDP11divrem : SDNode<"PDP11ISD::DIVREM", SDT_PDP11DivRem>;

def DIVMOD_rr : PDP11CG<(outs GR32Pair:$dst),
                        (ins GR16Alloc:$dividend, GR16Alloc:$divisor),
                        "#DIVMOD_rr",
                        []> {
  let isPseudo = 1;
  let Constraints = "@earlyclobber $dst";
}
def DIVMOD_ir : PDP11CG<(outs GR32Pair:$dst),
                        (ins GR16Alloc:$dividend, i16imm:$divisor),
                        "#DIVMOD_ir",
                        []> {
  let isPseudo = 1;
}
def DIV_rr : PDP11CG<(outs GR32Pair:$dst),
                     (ins GR32Pair:$src1, GR16Alloc:$src2),
                     "#DIV_rr",
                     []>,
              PDP11MCRel<"DIV"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}
def DIV_ir : PDP11CG<(outs GR32Pair:$dst),
                     (ins GR32Pair:$src1, i16imm:$src2),
                     "#DIV_ir",
                     []>,
              PDP11MCRel<"DIV"> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}



//===----------------------------------------------------------------------===//
// Логика i16 (E3.2, §9): and / xor / not / bswap
//===----------------------------------------------------------------------===//
//
// Команды AND в наборе нет: «x & y» = «x & ~(~y)» — второй операнд
// инвертируется COM, затем BIC (dst &= ~src). Константа инвертируется ещё
// на уровне DAG — отдельная команда не нужна.
//
// «and x, c» = «bic #~c, x»: маску инвертирует преобразование узла
// (ARM-канон so_imm_not: XForm стоит и в левой, и в правой части Pat —
// слева отбирает константу, справа даёт инвертированное слово). Инверсия
// 16-битного значения — беззнаковая (0..177777): диапазон непосредственного
// операнда (−32768..65535, §3.7 п.8) сохраняется, маски печатаются как в
// ТЗ (§7.4: «BIC #177400,R»). Формы BIC_ir выше — «and x, not c» (PatFrag
// andnot), эта — для «голой» константы (DAGCombiner сворачивает not(c)).
//
// Тип константы — i32, а не i16: InstrEmitter берёт у константы
// getSExtValue(), и 16-битное значение 0177400 превратилось бы в −256
// («bic #-400»); в 32 битах оно остаётся беззнаковым («bic #177400» —
// маска читается как в ТЗ). На диапазон операнда (−32768..65535) не влияет.
def inv16imm_XFORM : SDNodeXForm<imm, [{
  return CurDAG->getTargetConstant(~N->getZExtValue() & 0xFFFF, SDLoc(N),
                                   MVT::i32);
}]>;
def inv16imm : PatLeaf<(imm), [{ return true; }], inv16imm_XFORM>;

def : Pat<(and GR16Alloc:$src1, inv16imm:$src2),
          (BIC_ir GR16Alloc:$src1, inv16imm:$src2)>;

// «and x, y» (регистр, регистр) = «COM t; BIC t, x» (t — копия y):
// двухинструкционная селекция — псевдо с usesCustomInserter (раскрытие —
// PDP11TargetLowering::EmitInstrWithCustomInserter, как SELECT_cg).
//   * НЕ выражать обычными узлами «and(a, not(not(b)))» — DAGCombiner
//     свернёт двойной not;
//   * НЕ делать Custom-легализацию AND — она разрушила бы BIT-паттерны
//     «cmp (and x,y), 0» (branches.ll): они матчатся на узле CMP и
//     поглощают одноразовое «and» раньше, чем до него дойдёт селекция
//     (пользователи выбираются раньше операндов).
// Многоразовое «and» (и любое «and» с ещё не материализованными
// операндами) селектируется этим псевдо, а CMP читает его результат
// регистром (TST) — vreg узла создаётся при эмите CMP, узел выбирается
// позже, планировщик ставит его перед CMP.
let usesCustomInserter = 1 in
def AND_rr : PDP11CG<(outs GR16Alloc:$dst),
                     (ins GR16Alloc:$src1, GR16Alloc:$src2),
                     "#AND_rr",
                     [(set GR16Alloc:$dst,
                           (and GR16Alloc:$src1, GR16Alloc:$src2))]> {
  let Defs = [PSW];
  let Constraints = "$src1 = $dst";
}

// XOR 074RDD (база 11/40): «xor Rsrc, Rdst» — Rdst ^= Rsrc. ВНИМАНИЕ: в
// аппаратной форме первый операнд — ТОЛЬКО регистр (формат F3: RegOp +
// GenOp), поэтому двухадресная форма «dst ^= src» — XOR_rr; источник-
// константа требует регистра: псевдо XOR_ir (custom inserter:
// «MOV #imm, t; XOR t, x»). «xor x, −1» — это узел not: паттерн COM_r
// ниже (PatFrag специфичнее общих xor-паттернов). Паттерны INC/DEC/CLR
// (фолды add/sub) НЕ добавлять — E4.
def XOR_rr : PDP11BinRmw<"XOR", xor, /*commutes*/ true>, PDP11MCRel<"XOR">;

let usesCustomInserter = 1 in
def XOR_ir : PDP11BinRmwImm<"XOR", xor>;

// Тестовые формы (приёмник НЕ пишется): CMP/BIT — операнды MI уже в
// аппаратном порядке «источник, приёмник» (флаги src−dst, §1.3). С фикса
// дефекта E2.5 собственных паттернов у форм НЕТ: сравнение существует в
// MIR только внутри псевдо-терминатора «сравнение + ветвь»
// (BRCC_*/SELECT_cg_*), а формы строит их раскрытие (PDP11ExpandBRCC).
// Выбор формы — в паттернах BRCC_*: BIT ловит «cmp(and,0)» (§9.1 — тест
// битов без загрузки в регистр; N/Z/V после BIT достаточны для выживающих
// условий eq/ne/lt/ge/le/gt, V=0; беззнаковые с нулём сворачивает
// DAGCombiner). Defs=[PSW] — для optimizeCompareInstr (E4, §7.6).
class PDP11BinTestRr<string mc, list<dag> pattern>
  : PDP11CG<(outs), (ins GR16Alloc:$src, GR16Alloc:$dst),
            !strconcat("#", mc, "_rr"), pattern> {
  let Defs = [PSW];
}
class PDP11BinTestIr<string mc, list<dag> pattern>
  : PDP11CG<(outs), (ins i16imm:$src, GR16Alloc:$dst),
            !strconcat("#", mc, "_ir"), pattern> {
  let Defs = [PSW];
}

def CMP_rr : PDP11BinTestRr<"CMP", []>, PDP11MCRel<"CMP">;
def CMP_ir : PDP11BinTestIr<"CMP", []>, PDP11MCRel<"CMP">;
def BIT_rr : PDP11BinTestRr<"BIT", []>, PDP11MCRel<"BIT">;
def BIT_ir : PDP11BinTestIr<"BIT", []>, PDP11MCRel<"BIT">;

//===----------------------------------------------------------------------===//
// Однооперандные формы (r): пишут приёмник (кроме TST — только читает).
// Читающие формы (COM/INC/DEC/NEG/SWAB) — двухадресные: tied $src = $dst
// (инвариант §3.7 п.2/п.6) — чтение приёмника должно быть видно аллокатору
// и коалесцеру, иначе «t = COPY y; COM t» выглядело бы как мёртвая копия.
// CLR приёмник не читает — только def. В MC уходит операнд 0 (приёмник).
// Паттерны-фолды (add x,1 → INC и т.п.) — на E4 (optimizeCompareInstr/
// DAGCombine-эпоха), пока селекция идёт через rr/ir.
//===----------------------------------------------------------------------===//

class PDP11OneRmw<string mc, list<dag> pattern>
  : PDP11CG<(outs GR16Alloc:$dst), (ins GR16Alloc:$src),
            !strconcat("#", mc, "_r"), pattern> {
  let Defs = [PSW];
  let Constraints = "$src = $dst";
}

let Defs = [PSW] in
def CLR_r : PDP11CG<(outs GR16Alloc:$dst), (ins), "#CLR_r", []>,
            PDP11MCRel<"CLR">;

// «not x» (= «xor x, −1») → COM_r; «llvm.bswap.i16» → SWAB_r (E3.2, §7.4).
def COM_r  : PDP11OneRmw<"COM",
                         [(set GR16Alloc:$dst, (not GR16Alloc:$src))]>,
            PDP11MCRel<"COM">;
def INC_r  : PDP11OneRmw<"INC",  []>, PDP11MCRel<"INC">;
def DEC_r  : PDP11OneRmw<"DEC",  []>, PDP11MCRel<"DEC">;
def NEG_r  : PDP11OneRmw<"NEG",  []>, PDP11MCRel<"NEG">;
def SWAB_r : PDP11OneRmw<"SWAB",
                         [(set GR16Alloc:$dst, (bswap GR16Alloc:$src))]>,
            PDP11MCRel<"SWAB">;

// Расширение знака i1 → i16 (E3.6, §7.4): «sign_extend_inreg x, i1» —
// знаковое расширение младшего бита (0 → 0, 1 → −1), т.е. «neg (and x, 1)»
// = «BIC #177776; NEG». MOVB_rr здесь не годится (он расширяет бит 7).
// Маска — через XForm (как у BIC_ir): инверсия 1 → 177776, константа i32
// печатается беззнаковой (урок E3.2). NEG_r определён выше.
def : Pat<(i16 (sext_inreg GR16Alloc:$src, i1)),
          (NEG_r (BIC_ir GR16Alloc:$src, (inv16imm_XFORM (i32 1))))>;

// ADC/SBC (E3.3, §7.4): одноместные RMW с чтением переноса («dst += C»,
// «dst −= C») — читают И ставят PSW: Uses = [PSW] обязателен (инвариант
// §3.7 п.5), иначе планировщик разорвал бы цепочку ADD/ADC/SBC флаговой
// командой. Строит только EmitInstrWithCustomInserter (многословные
// ADD/SUB ниже), паттернов нет.
class PDP11OneRmwCarry<string mc> : PDP11OneRmw<mc, []> {
  let Uses = [PSW];
}
def ADC_r : PDP11OneRmwCarry<"ADC">, PDP11MCRel<"ADC">;
def SBC_r : PDP11OneRmwCarry<"SBC">, PDP11MCRel<"SBC">;

// TST читает приёмник и ставит N/Z (приёмник НЕ пишется). Форма — для
// раскрытия BRCC_r/SELECT_cg_r (сравнение с нулём; приоритет паттернов
// «константа 0 раньше регистровых форм» — у BRCC_*). C у TST НЕ ставится
// (всегда 0) — для выживающих с нулём условий (eq/ne/lt/ge/le/gt) это
// безопасно: C читают только беззнаковые Bcc, а сравнение с нулём
// unsigned сворачивается DAGCombiner'ом до константы/eq/ne раньше.
let Defs = [PSW] in
def TST_r : PDP11CG<(outs), (ins GR16Alloc:$dst), "#TST_r", []>,
           PDP11MCRel<"TST">;

// SXT (E3.9): «sxt R» — 0177777 при N=1, иначе 0 (расширение знака флага N
// в слово; N и C не меняет, Z ставит по результату, V очищает). Читает И
// ставит PSW: Uses = [PSW] обязателен (инвариант §3.7 п.5) — иначе
// планировщик разорвал бы цепочку «MOV (N по делимому); SXT; DIV» флаговой
// командой. Строит только expandPostRAPseudo (раскрытия DIVMOD и SRA16
// #15 — расширение знака i16: «TST src; SXT dst»), паттерна нет.
let Uses = [PSW], Defs = [PSW] in
def SXT_r : PDP11CG<(outs GR16Alloc:$dst), (ins), "#SXT_r", []>,
            PDP11MCRel<"SXT">;

//===----------------------------------------------------------------------===//
// Сдвиги и вращения i16 на константу (E3.10, §8.1): узлы SHLI/SRAI/SRLI/ROTLI/
// ROTRI → псевдо SHL16/SRA16/SRL16 и ROTL16/ROTR16; формы ASL_r/ASR_r/ROL_r/
// ROR_r/CLRB_r, CLC, ASH_ri, ASHC_ri.
//===----------------------------------------------------------------------===//
//
// Сдвиги SHL/SRA/SRL и вращения ROTL/ROTR i16 — Custom-действия: LowerShift
// (PDP11ISelLowering.cpp) выбирает по таблице §8.1; переменная величина и
// (без EIS) величины 4..7, 12..14 — цикл SOB (E3.11, блок ниже).
//
// Псевдо SHL16/SRA16/SRL16: «dst = <сдвиг> src, #amt». Раскрываются ПОСЛЕ
// регаллокации (PDP11InstrInfo::expandPostRAPseudo), на месте физического
// регистра-результата (при dst != src раскрытие само ставит «mov dst,src»):
// последовательность целиком, без копий и спиллов внутри — как у DIVMOD
// (E3.9). Причина та же: только там неразделима цепочка по флагу N
// («tst src; sxt dst» — sra на 15 и расширение знака i16 → i32). Цепочки по
// флагу C («clc; ror», «asl; adc») копиями MOV не рвутся (MOV не трогает C).
//
// Псевдо ROTL16/ROTR16 («dst = rot src, #amt»): usesCustomInserter —
// раскрытию нужен временный регистр (копия для вращения вправо: ROR —
// 17-битный сдвиг ЧЕРЕЗ C, перед каждым шагом C = текущий бит 0 даёт ROR
// копии) или нечётный регистр ASHC (+eis) — PDP11TargetLowering::
// EmitInstrWithCustomInserter (FinalizeISel, vreg допустимы). Цепочки там
// только по C.
//
// Формы (строят только раскрытия; паттернов нет):
//   * ASL_r / ASR_r / CLRB_r — одноместные RMW, ставят N Z V C, флагов не
//     читают; CLRB меняет только младший байт приёмника-регистра;
//   * ROL_r / ROR_r — читают C (Uses = [PSW], инвариант §3.7 п.5), ставят
//     N Z V C;
//   * CLC_cg — безоперандная («clc»; суффикс _cg: имя CLC занято канонической
//     инструкцией), Defs = [PSW];
//   * ASH_ri — «ash #amt,R» (EIS): amt > 0 — влево, < 0 — вправо
//     (арифметический), 2 слова; ASHC_ri — «ashc #amt,Rodd» (EIS): при
//     нечётном регистре — 16-битное вращение одного регистра (§1.4 п.5),
//     счётчик > 0 — влево, < 0 — вправо; приёмник — GR16Odd (как MUL_rr).
def SDT_PDP11ShiftImm : SDTypeProfile<1, 2, [SDTCisSameAs<0, 1>]>;
def PDP11shli  : SDNode<"PDP11ISD::SHLI",  SDT_PDP11ShiftImm>;
def PDP11srai  : SDNode<"PDP11ISD::SRAI",  SDT_PDP11ShiftImm>;
def PDP11srli  : SDNode<"PDP11ISD::SRLI",  SDT_PDP11ShiftImm>;
def PDP11rotli : SDNode<"PDP11ISD::ROTLI", SDT_PDP11ShiftImm>;
def PDP11rotri : SDNode<"PDP11ISD::ROTRI", SDT_PDP11ShiftImm>;

class PDP11ShiftPseudo<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$dst), (ins GR16Alloc:$src, i16imm:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$dst,
                  (node GR16Alloc:$src, (i16 imm:$amt)))]> {
  let Defs = [PSW];
}

let isPseudo = 1 in {
def SHL16  : PDP11ShiftPseudo<"SHL16",  PDP11shli>;
def SRA16  : PDP11ShiftPseudo<"SRA16",  PDP11srai>;
def SRL16  : PDP11ShiftPseudo<"SRL16",  PDP11srli>;
}

let usesCustomInserter = 1 in {
def ROTL16 : PDP11ShiftPseudo<"ROTL16", PDP11rotli>;
def ROTR16 : PDP11ShiftPseudo<"ROTR16", PDP11rotri>;
}

def ASL_r  : PDP11OneRmw<"ASL", []>, PDP11MCRel<"ASL">;
def ASR_r  : PDP11OneRmw<"ASR", []>, PDP11MCRel<"ASR">;
def CLRB_r : PDP11OneRmw<"CLRB", []>, PDP11MCRel<"CLRB">;

class PDP11OneRmwRotate<string mc> : PDP11OneRmw<mc, []> {
  let Uses = [PSW];
}
def ROL_r : PDP11OneRmwRotate<"ROL">, PDP11MCRel<"ROL">;
def ROR_r : PDP11OneRmwRotate<"ROR">, PDP11MCRel<"ROR">;

let Defs = [PSW] in
def CLC_cg : PDP11CG<(outs), (ins), "#CLC_cg", []>, PDP11MCRel<"CLC">;

let Predicates = [HasEIS], Defs = [PSW] in {
def ASH_ri : PDP11CG<(outs GR16Alloc:$dst),
                      (ins GR16Alloc:$src1, i16imm:$amt), "#ASH_ri", []>,
             PDP11MCRel<"ASH"> {
  let Constraints = "$src1 = $dst";
}
def ASHC_ri : PDP11CG<(outs GR16Odd:$dst),
                       (ins GR16Alloc:$src1, i16imm:$amt), "#ASHC_ri", []>,
              PDP11MCRel<"ASHC"> {
  let Constraints = "$src1 = $dst";
}
}

//===----------------------------------------------------------------------===//
// Циклы SOB и переменные величины (E3.11, §8.1): узлы SHLV/SRAV/SRLV и
// ROTLV/ROTRV → псевдо SHL16L/…16V, ROTL16V/ROTR16V (custom-вставка);
// форма SOB_cg; формы с регистровым счётчиком ASH_rr, ASHC_rr, ASHC_PAIR_rr.
//===----------------------------------------------------------------------===//
//
// Переменная величина и (без EIS) константы класса цикла 4..7, 12..14 —
// ОДИН узел на операцию (величина — регистр или константа), два псевдо:
//   * SHL16L/SRA16L/SRL16L — «dst = <сдвиг> src, #amt»: константа класса
//     цикла без EIS (amt = 4..7, 12..14), проверки нуля нет;
//   * SHL16V/SRA16V/SRL16V — «dst = <сдвиг> src, amt»: переменная величина;
//   * ROTL16V/ROTR16V — переменное вращение (константа класса цикла идёт
//     через ROTL16/ROTR16 — та же вставка).
// Все раскрывает PDP11TargetLowering::EmitInstrWithCustomInserter
// (emitShiftLoop): без EIS — цикл «mov #amt,Rc / [bic #177760,Rc] / [tst
// Rc; beq 2f]; 1: <тело>; dec Rc; tst Rc; bne 1b; [2:]» (счётчик и
// сдвигаемое значение — vreg с PHI в теле цикла: цикл виден регаллокатору),
// с EIS — «ash Rc,R» / «neg Rc; ash Rc,R» / «ashc Rc,Reven» над парой (0:x),
// вращение — «ashc Rc,Rodd». Цикл требует НОВЫХ блоков, поэтому раскрытие
// до регаллокации (в отличие от SHL16/SRA16/SRL16 — блок выше): цепочки по
// C в теле («clc; ror», «asl; adc») копиями MOV не рвутся; PHI-копии
// PHIElimination ставит в конец предшественника — ДО первого терминатора
// (на -O0 они остаются командами MOV между dec и ветвью: MOV ставит N/Z,
// поэтому ветвь — псевдо-терминатор BRCC_r «tst; bne», правило E2.5).
//
// SOB_cg — «sob Rc,метка» (077RNN): вычитает 1 из счётчика (связка
// «$src = $dst») и переходит назад, если тот не стал нулём; флагов НЕ ставит.
// Условная ветвь (isBranch, isTerminator, без isBarrier). analyzeBranch:
// Cond = {SOB_cg, регистр-счётчик}; reverseBranchCondition → необратим.
// Диапазон — 0..63 слова назад от PC+2. Строит её ТОЛЬКО проход PDP11FormSOB
// (после регаллокации, до BranchRelaxation): «dec Rc; tst Rc; bne L» →
// «sob Rc,L», если L — начало того же блока и тело умещается (≤ 62 слова);
// иначе пара остаётся (форма §12). Вне диапазона SOB_cg не возникает: ветвь
// с необратимым условием штатный BranchRelaxation не чинит (его трамплин
// ставится ВПЕРЁД), поэтому isBranchOffsetInRange(SOB_cg) проверяет диапазон
// точно.
//
// Формы с регистровым счётчиком (EIS; строят только раскрытия):
//   * ASH_rr — «ash Rc,R»: счётчик — регистр (2 слова);
//   * ASHC_rr — «ashc Rc,Rodd»: 16-битное вращение одного регистра;
//   * ASHC_PAIR_rr — «ashc Rc,Reven»: сдвиг пары (Reven:Rodd) — логический
//     сдвиг вправо пары (0:x), младшее слово — результат (E3.11); сдвиги i32
//     над парой (hi:lo) с регистровым счётчиком (E3.12 — блок ниже).
def SDT_PDP11ShiftVar : SDTypeProfile<1, 2, [SDTCisSameAs<0, 1>]>;
def PDP11shlv  : SDNode<"PDP11ISD::SHLV",  SDT_PDP11ShiftVar>;
def PDP11srav  : SDNode<"PDP11ISD::SRAV",  SDT_PDP11ShiftVar>;
def PDP11srlv  : SDNode<"PDP11ISD::SRLV",  SDT_PDP11ShiftVar>;
def PDP11rotlv : SDNode<"PDP11ISD::ROTLV", SDT_PDP11ShiftVar>;
def PDP11rotrv : SDNode<"PDP11ISD::ROTRV", SDT_PDP11ShiftVar>;

// Псевдо с величиной-константой (класс цикла без EIS) и с величиной-регистром
// (переменная); паттерны — по виду второй операнды узла.
class PDP11ShiftLoopImm<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$dst), (ins GR16Alloc:$src, i16imm:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$dst,
                  (node GR16Alloc:$src, (i16 imm:$amt)))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

class PDP11ShiftLoopReg<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$dst),
            (ins GR16Alloc:$src, GR16Alloc:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$dst,
                  (node GR16Alloc:$src, GR16Alloc:$amt))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

def SHL16L : PDP11ShiftLoopImm<"SHL16L", PDP11shlv>;
def SRA16L : PDP11ShiftLoopImm<"SRA16L", PDP11srav>;
def SRL16L : PDP11ShiftLoopImm<"SRL16L", PDP11srlv>;

def SHL16V  : PDP11ShiftLoopReg<"SHL16V",  PDP11shlv>;
def SRA16V  : PDP11ShiftLoopReg<"SRA16V",  PDP11srav>;
def SRL16V  : PDP11ShiftLoopReg<"SRL16V",  PDP11srlv>;
def ROTL16V : PDP11ShiftLoopReg<"ROTL16V", PDP11rotlv>;
def ROTR16V : PDP11ShiftLoopReg<"ROTR16V", PDP11rotrv>;

// Ветвь цикла: «sob Rc,метка» — счётчик убывает на 1, переход при ненулевом
// счётчике (связка «$src = $dst»: счётчик и читается, и пишется).
let isBranch = 1, isTerminator = 1 in
def SOB_cg : PDP11CG<(outs GR16Alloc:$dst),
                      (ins GR16Alloc:$src, cgbrtarget:$target),
                      "#SOB_cg", []>,
             PDP11MCRel<"SOB"> {
  let Constraints = "$src = $dst";
}

let Predicates = [HasEIS], Defs = [PSW] in {
def ASH_rr : PDP11CG<(outs GR16Alloc:$dst),
                      (ins GR16Alloc:$src1, GR16Alloc:$cnt),
                      "#ASH_rr", []>,
             PDP11MCRel<"ASH"> {
  let Constraints = "$src1 = $dst";
}
def ASHC_rr : PDP11CG<(outs GR16Odd:$dst),
                       (ins GR16Alloc:$src1, GR16Alloc:$cnt),
                       "#ASHC_rr", []>,
              PDP11MCRel<"ASHC"> {
  let Constraints = "$src1 = $dst";
}
def ASHC_PAIR_rr : PDP11CG<(outs GR32Pair:$dst),
                            (ins GR32Pair:$src1, GR16Alloc:$cnt),
                            "#ASHC_PAIR_rr", []>,
                   PDP11MCRel<"ASHC"> {
  let Constraints = "$src1 = $dst";
}
}

//===----------------------------------------------------------------------===//
// Сдвиги i32/i64 (E3.12, §8.2): узлы SHL32/SRA32/SRL32 и SHL64/SRA64/SRL64 →
// псевдо SHL32/…32V, SHL64/…64V (custom-вставка); форма ASHC_PAIR_ri.
//===----------------------------------------------------------------------===//
//
// Сдвиги SHL/SRA/SRL i32/i64 — Custom-действия (ReplaceNodeResults,
// PDP11ISelLowering.cpp): величина n = 16·q + r — пересылка слов на q
// (нули/знак — материал DAG: константа или «tst; sxt» одного слова,
// пересылок-команд нет) + сдвиг оставшихся M = N − q слов на r; величина,
// кратная 16 (r = 0), остаётся генерической пересылкой слов. Переменная
// величина — узел с величиной-регистром, q = 0, все N слов.
//   * SHL32/SRA32/SRL32 — «(lo, hi) = <сдвиг> (a0, a1), #amt»: M = 2,
//     amt = r (1..15);
//   * SHL32V/SRA32V/SRL32V — то же с величиной-регистром (переменная);
//   * SHL64/…/SRL64 — четыре слова: M = 4; M = 3 (i64, q = 1) — то же
//     псевдо с ОДНИМ мёртвым словом: не используется результат слова 3
//     (shl) или слова 0 (sra/srl) — вставка его не вычисляет; вход того
//     слова — любое слово (не читается); M = 2 и M = 1 — узлы i32 / таблица
//     i16 (E3.10/E3.11).
// Все раскрывает emitWideShift (EmitInstrWithCustomInserter, FinalizeISel):
// цепочка ×r на свежих vreg («asl lo; rol hi» / «asr hi; ror lo» / «clc;
// ror hi; ror lo»; i64 — 4 звена), пока она не длиннее цикла (по размеру:
// r ≤ 3 для shl/sra i32 без EIS, r ≤ 2 в остальных случаях; равенство —
// цепочка), иначе — цикл SOB с телом из цепочки (как SHL16L: «mov #r,Rc;
// 1: цепочка; dec Rc; tst Rc; bne 1b»), переменная — цикл с проверкой нуля;
// при +eis и M = 2 вместо цикла — «ashc #amt,Reven» над парой (hi:lo) =
// (чётный:нечётный) (srl — «ashc #-amt; bic #маска»; переменный srl — цикл),
// с регистровым счётчиком — ASHC_PAIR_rr (E3.11); i64 с EIS — те же
// цепочки/циклы (парной формы для 3–4 слов нет: §8.2). Слова с мёртвым
// результатом ПОСЛЕ
// последнего живого звена не вычисляются (как ADD32).
//
// ASHC_PAIR_ri — «ashc #amt,Reven» (EIS): amt > 0 — влево, < 0 — вправо
// (арифметический сдвиг 32-битной пары), приёмник — пара GR32Pair, связана
// двухадресно; в MC — ЧЁТНЫЙ регистр пары (PDP11MCInstLower, группа
// MUL_PAIR/DIV/ASHC_PAIR_rr). Опкод намеренно один на i32: немедленная
// форма короче «mov #amt,Rc; ashc Rc,Reven» на слово.
def SDT_PDP11ShiftW2 : SDTypeProfile<2, 3, [SDTCisVT<0, i16>, SDTCisVT<1, i16>,
                                            SDTCisVT<2, i16>, SDTCisVT<3, i16>,
                                            SDTCisVT<4, i16>]>;
def SDT_PDP11ShiftW4 : SDTypeProfile<4, 5, [SDTCisVT<0, i16>, SDTCisVT<1, i16>,
                                            SDTCisVT<2, i16>, SDTCisVT<3, i16>,
                                            SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                                            SDTCisVT<6, i16>, SDTCisVT<7, i16>,
                                            SDTCisVT<8, i16>]>;
def PDP11shl32 : SDNode<"PDP11ISD::SHL32", SDT_PDP11ShiftW2>;
def PDP11sra32 : SDNode<"PDP11ISD::SRA32", SDT_PDP11ShiftW2>;
def PDP11srl32 : SDNode<"PDP11ISD::SRL32", SDT_PDP11ShiftW2>;
def PDP11shl64 : SDNode<"PDP11ISD::SHL64", SDT_PDP11ShiftW4>;
def PDP11sra64 : SDNode<"PDP11ISD::SRA64", SDT_PDP11ShiftW4>;
def PDP11srl64 : SDNode<"PDP11ISD::SRL64", SDT_PDP11ShiftW4>;

// Псевдо с величиной-константой (amt = r) и с величиной-регистром; паттерны
// — по виду третьей операнды узла (как SHL16L/SHL16V): «(i16 imm:$amt)»
// матчит ISD::Constant, селектор сам превращает её в imm-операнд.
class PDP11ShiftW2Imm<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$lo, GR16Alloc:$hi),
            (ins GR16Alloc:$a0, GR16Alloc:$a1, i16imm:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$lo, GR16Alloc:$hi,
                  (node GR16Alloc:$a0, GR16Alloc:$a1, (i16 imm:$amt)))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

class PDP11ShiftW2Reg<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$lo, GR16Alloc:$hi),
            (ins GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$lo, GR16Alloc:$hi,
                  (node GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$amt))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

class PDP11ShiftW4Imm<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$w0, GR16Alloc:$w1, GR16Alloc:$w2, GR16Alloc:$w3),
            (ins GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3,
                 i16imm:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$w0, GR16Alloc:$w1, GR16Alloc:$w2, GR16Alloc:$w3,
                  (node GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2,
                        GR16Alloc:$a3, (i16 imm:$amt)))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

class PDP11ShiftW4Reg<string mc, SDPatternOperator node>
  : PDP11CG<(outs GR16Alloc:$w0, GR16Alloc:$w1, GR16Alloc:$w2, GR16Alloc:$w3),
            (ins GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3,
                 GR16Alloc:$amt),
            !strconcat("#", mc),
            [(set GR16Alloc:$w0, GR16Alloc:$w1, GR16Alloc:$w2, GR16Alloc:$w3,
                  (node GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2,
                        GR16Alloc:$a3, GR16Alloc:$amt))]> {
  let usesCustomInserter = 1;
  let Defs = [PSW];
}

def SHL32  : PDP11ShiftW2Imm<"SHL32",  PDP11shl32>;
def SHL32V : PDP11ShiftW2Reg<"SHL32V", PDP11shl32>;
def SRA32  : PDP11ShiftW2Imm<"SRA32",  PDP11sra32>;
def SRA32V : PDP11ShiftW2Reg<"SRA32V", PDP11sra32>;
def SRL32  : PDP11ShiftW2Imm<"SRL32",  PDP11srl32>;
def SRL32V : PDP11ShiftW2Reg<"SRL32V", PDP11srl32>;

def SHL64  : PDP11ShiftW4Imm<"SHL64",  PDP11shl64>;
def SHL64V : PDP11ShiftW4Reg<"SHL64V", PDP11shl64>;
def SRA64  : PDP11ShiftW4Imm<"SRA64",  PDP11sra64>;
def SRA64V : PDP11ShiftW4Reg<"SRA64V", PDP11sra64>;
def SRL64  : PDP11ShiftW4Imm<"SRL64",  PDP11srl64>;
def SRL64V : PDP11ShiftW4Reg<"SRL64V", PDP11srl64>;

let Predicates = [HasEIS], Defs = [PSW] in
def ASHC_PAIR_ri : PDP11CG<(outs GR32Pair:$dst),
                           (ins GR32Pair:$src1, i16imm:$amt),
                           "#ASHC_PAIR_ri", []>,
                  PDP11MCRel<"ASHC"> {
  let Constraints = "$src1 = $dst";
}

//===----------------------------------------------------------------------===//
// Многословные ADD/SUB i32/i64 (E3.3, §7.4): цепочки ADD/ADC и SUB/SBC
//===----------------------------------------------------------------------===//
//
// ADC однооперандная («dst += C»), поэтому перенос из младшего слова
// разносится по ВСЕМ старшим словам прежде, чем к следующему слову
// прибавляется его слагаемое — иначе терялся бы перенос, рождённый внутри
// самого ADC (слово было 0177777):
//   ADD b0,a0 ; ADC a1 ; ADC a2 ; ADC a3
//   ADD b1,a1 ; ADC a2 ; ADC a3
//   ADD b2,a2 ; ADC a3
//   ADD b3,a3
// Вычитание — SUB/SBC симметрично. Генерик-расщепление (UADDO_CARRY +
// SETCC/zext) даёт другую, более длинную последовательность.
//
// Целевой узел строит ReplaceNodeResults (типовая легализация ADD/SUB
// i32/i64): результаты — слова lo…hi (i16), операнды — слова a0…, b0….
// Раскрывает PDP11TargetLowering::EmitInstrWithCustomInserter (FinalizeISel,
// SSA-фаза): двухадресные формы с РАЗНЫМИ vreg dst/tied-src (инвариант
// §3.7 п.2), копии вставит TwoAddressInstructionPass.
//   * ADD32/ADD64/SUB32/SUB64 — слова обоих операндов в регистрах (общая
//     форма; прочие константы ISel материализует «mov #imm,t»);
//   * ADD32I/ADD64I — вторая операнда целиком КОНСТАНТА (add с константой):
//     её слова — непосредственные операнды ADD_ir, нулевые слова
//     пропускаются вместе с их ADC («add #lo; adc hi; add #hi»; «add #hi»
//     без ADC, если младшее слово константы нулевое). Константа на первом
//     месте меняется местами со второй операндой (коммутативность);
//     «0 − x» (neg) и «c − x» остаются в общей форме, а «x − c» до узла не
//     доходит — DAGCombiner канонизирует вычитание константы в
//     «add x, −c» (поэтому форм SUB…I нет).
// Профиль узла: все результаты и операнды — i16 (константа и значение в
// регистре для матчера неразличимы по типу — один узел покрывает и
// регистровую, и непосредственную формы псевдо).
def SDT_PDP11BinW2 : SDTypeProfile<2, 4, [SDTCisVT<0, i16>, SDTCisVT<1, i16>,
                                           SDTCisVT<2, i16>, SDTCisVT<3, i16>,
                                           SDTCisVT<4, i16>, SDTCisVT<5, i16>]>;
def SDT_PDP11BinW4 : SDTypeProfile<4, 8, [SDTCisVT<0, i16>, SDTCisVT<1, i16>,
                                           SDTCisVT<2, i16>, SDTCisVT<3, i16>,
                                           SDTCisVT<4, i16>, SDTCisVT<5, i16>,
                                           SDTCisVT<6, i16>, SDTCisVT<7, i16>,
                                           SDTCisVT<8, i16>, SDTCisVT<9, i16>,
                                           SDTCisVT<10, i16>, SDTCisVT<11, i16>]>;
def PDP11add32 : SDNode<"PDP11ISD::ADD32", SDT_PDP11BinW2>;
def PDP11sub32 : SDNode<"PDP11ISD::SUB32", SDT_PDP11BinW2>;
def PDP11add64 : SDNode<"PDP11ISD::ADD64", SDT_PDP11BinW4>;
def PDP11sub64 : SDNode<"PDP11ISD::SUB64", SDT_PDP11BinW4>;

// Операнды псевдо: n результатов lo…hi, n слов a, затем n слов b
// (регистры) либо n слов константы c (непосредственные).
let usesCustomInserter = 1 in {
def ADD32  : PDP11CG<(outs GR16Alloc:$lo, GR16Alloc:$hi),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           GR16Alloc:$b0, GR16Alloc:$b1),
                      "#ADD32",
                      [(set GR16Alloc:$lo, GR16Alloc:$hi,
                            (PDP11add32 GR16Alloc:$a0, GR16Alloc:$a1,
                                        GR16Alloc:$b0, GR16Alloc:$b1))]>;
def ADD32I : PDP11CG<(outs GR16Alloc:$lo, GR16Alloc:$hi),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           i16imm:$c0, i16imm:$c1),
                      "#ADD32I",
                      [(set GR16Alloc:$lo, GR16Alloc:$hi,
                            (PDP11add32 GR16Alloc:$a0, GR16Alloc:$a1,
                                        (i16 imm:$c0), (i16 imm:$c1)))]>;
def SUB32  : PDP11CG<(outs GR16Alloc:$lo, GR16Alloc:$hi),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           GR16Alloc:$b0, GR16Alloc:$b1),
                      "#SUB32",
                      [(set GR16Alloc:$lo, GR16Alloc:$hi,
                            (PDP11sub32 GR16Alloc:$a0, GR16Alloc:$a1,
                                        GR16Alloc:$b0, GR16Alloc:$b1))]>;

def ADD64  : PDP11CG<(outs GR16Alloc:$w0, GR16Alloc:$w1,
                           GR16Alloc:$w2, GR16Alloc:$w3),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           GR16Alloc:$a2, GR16Alloc:$a3,
                           GR16Alloc:$b0, GR16Alloc:$b1,
                           GR16Alloc:$b2, GR16Alloc:$b3),
                      "#ADD64",
                      [(set GR16Alloc:$w0, GR16Alloc:$w1,
                             GR16Alloc:$w2, GR16Alloc:$w3,
                            (PDP11add64 GR16Alloc:$a0, GR16Alloc:$a1,
                                        GR16Alloc:$a2, GR16Alloc:$a3,
                                        GR16Alloc:$b0, GR16Alloc:$b1,
                                        GR16Alloc:$b2, GR16Alloc:$b3))]>;
def ADD64I : PDP11CG<(outs GR16Alloc:$w0, GR16Alloc:$w1,
                           GR16Alloc:$w2, GR16Alloc:$w3),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           GR16Alloc:$a2, GR16Alloc:$a3,
                           i16imm:$c0, i16imm:$c1, i16imm:$c2, i16imm:$c3),
                      "#ADD64I",
                      [(set GR16Alloc:$w0, GR16Alloc:$w1,
                             GR16Alloc:$w2, GR16Alloc:$w3,
                            (PDP11add64 GR16Alloc:$a0, GR16Alloc:$a1,
                                        GR16Alloc:$a2, GR16Alloc:$a3,
                                        (i16 imm:$c0), (i16 imm:$c1),
                                        (i16 imm:$c2), (i16 imm:$c3)))]>;
def SUB64  : PDP11CG<(outs GR16Alloc:$w0, GR16Alloc:$w1,
                           GR16Alloc:$w2, GR16Alloc:$w3),
                      (ins GR16Alloc:$a0, GR16Alloc:$a1,
                           GR16Alloc:$a2, GR16Alloc:$a3,
                           GR16Alloc:$b0, GR16Alloc:$b1,
                           GR16Alloc:$b2, GR16Alloc:$b3),
                      "#SUB64",
                      [(set GR16Alloc:$w0, GR16Alloc:$w1,
                             GR16Alloc:$w2, GR16Alloc:$w3,
                            (PDP11sub64 GR16Alloc:$a0, GR16Alloc:$a1,
                                        GR16Alloc:$a2, GR16Alloc:$a3,
                                        GR16Alloc:$b0, GR16Alloc:$b1,
                                        GR16Alloc:$b2, GR16Alloc:$b3))]>;
}

//===----------------------------------------------------------------------===//
// PUSH/POP — формы пролога/эпилога (E2.6, §7.3): сохранение/восстановление
// callee-saved и FP через стек (spill/restoreCalleeSavedRegisters):
//   PUSH_r → «MOV R,-(SP)» (источник Rn, приёмник -(SP), режим 4);
//   POP_r  → «MOV (SP)+,R» (источник (SP)+, режим 2, приёмник Rn).
// Операндная форма имитирует каноническую MOV: PDP11MCInstLower подставит
// режимы через SP (см. комментарий там). Стековая семантика — неявные
// def/use SP; PSW ставится MOV (N/Z по результату).
//===----------------------------------------------------------------------===//

let Defs = [PSW, R6], Uses = [R6] in {
def PUSH_r : PDP11CG<(outs), (ins GR16Alloc:$src), "#PUSH_r", []>,
            PDP11MCRel<"MOV">;
def POP_r : PDP11CG<(outs GR16Alloc:$dst), (ins), "#POP_r", []>,
           PDP11MCRel<"MOV">;
}

//===----------------------------------------------------------------------===//
// Управление потоком
//===----------------------------------------------------------------------===//

// Возврат: раскрывается в «RTS PC» (PDP11MCInstLower; семантика стека
// неявная, PC не моделируется — как RET у MSP430/X86). isBarrier: после
// возврата потока нет.
let isReturn = 1, isTerminator = 1, isBarrier = 1 in
def RET : PDP11CG<(outs), (ins), "#RET", [(PDP11retglue)]>,
         PDP11MCRel<"RTS">;

// Безусловная ветвь (метка MBB). В MC — BR с br8-фиксапом.
let isBranch = 1, isTerminator = 1, isBarrier = 1 in
def BR_cg : PDP11CG<(outs), (ins cgbrtarget:$target), "#BR_cg",
                    [(br bb:$target)]>,
           PDP11MCRel<"BR">;

// Условные ветви: условие живёт В ОПКОДЕ (BEQ/BNE/…, §12) — потому
// отдельные формы, а не cc-операнд. Читают PSW (флаги; сравнение
// выставляет предшествующая команда). С фикса дефекта E2.5 селекция
// порождает не их, а псевдо-терминаторы BRCC_* «сравнение + ветвь»
// (ниже): паттернов у Bcc_cg нет, формы строит их раскрытие
// (PDP11ExpandBRCC). Bcc_cg (и канонические BR/Bcc/SOB) остаются в
// analyzeBranch с Cond = {опкод} — путь для MC-потребителей (решение E2.3
// в журнале §20); SOB_cg (E3.11) — с Cond = {опкод, счётчик}.
class PDP11BccCG<string mc>
  : PDP11CG<(outs), (ins cgbrtarget:$target),
            !strconcat("#", mc, "_cg"), []> {
  let isBranch = 1;
  let isTerminator = 1;
  let Uses = [PSW];
}

def BNE_cg  : PDP11BccCG<"BNE">,  PDP11MCRel<"BNE">;
def BEQ_cg  : PDP11BccCG<"BEQ">,  PDP11MCRel<"BEQ">;
def BGE_cg  : PDP11BccCG<"BGE">,  PDP11MCRel<"BGE">;
def BLT_cg  : PDP11BccCG<"BLT">,  PDP11MCRel<"BLT">;
def BGT_cg  : PDP11BccCG<"BGT">,  PDP11MCRel<"BGT">;
def BLE_cg  : PDP11BccCG<"BLE">,  PDP11MCRel<"BLE">;
def BPL_cg  : PDP11BccCG<"BPL">,  PDP11MCRel<"BPL">;
def BMI_cg  : PDP11BccCG<"BMI">,  PDP11MCRel<"BMI">;
def BHI_cg  : PDP11BccCG<"BHI">,  PDP11MCRel<"BHI">;
def BLOS_cg : PDP11BccCG<"BLOS">, PDP11MCRel<"BLOS">;
def BVC_cg  : PDP11BccCG<"BVC">,  PDP11MCRel<"BVC">;
def BVS_cg  : PDP11BccCG<"BVS">,  PDP11MCRel<"BVS">;
def BCC_cg  : PDP11BccCG<"BCC">,  PDP11MCRel<"BCC">;
def BCS_cg  : PDP11BccCG<"BCS">,  PDP11MCRel<"BCS">;

// «Сравнение + ветвь» — ОДИН псевдо-терминатор (фикс дефекта E2.5, §12).
// На PDP-11 MOV ставит N/Z, а копии phi PHIElimination ставит перед первым
// ТЕРМИНАТОРОМ блока: пока CMP был обычной инструкцией, копия (после RA —
// MOV) попадала между сравнением и ветвью, и Bcc читал чужие флаги
// (молчаливо неверный код). Здесь сравнение — внутри терминатора: все
// копии (PHIElim, TailDuplicator, спиллы RA) попадают только ДО него.
// Раскрытие в «CMP/BIT/TST + Bcc» — последний проход перед эмитом
// (PDP11ExpandBRCC), т.е. пара неразделима для всех общих проходов.
// Операнды: $cc — ОПКОД Bcc_cg (TargetCC из EmitCMP), операнды сравнения
// в аппаратном порядке «источник, приёмник» (флаги src−dst, §1.3),
// $target — метка MBB. Uses/Defs = [PSW]: и ставит, и читает флаги.
// analyzeBranch: Cond = {Bcc, форма сравнения, операнды сравнения}.
// Формы — по операндам узла PDP11brcc; приоритет — как был у отдельных
// паттернов TST/BIT до CMP_rr/CMP_ir (константа и предикат hasOneUse
// специфичнее регистрового класса):
//   * BRCC_rr  — регистр, регистр:     «CMP src,dst;  Bcc target»
//   * BRCC_ir  — #imm, регистр:        «CMP #imm,dst; Bcc target»
//   * BRCC_r   — регистр против нуля:  «TST dst;      Bcc target»
//   * BRBIT_rr — «cmp(and(x,y),0)»:    «BIT x,y;      Bcc target»
//   * BRBIT_ir — «cmp(and(x,#imm),0)»: «BIT #imm,x;   Bcc target»
class PDP11BrccCG<string mc, dag ins, list<dag> pattern>
  : PDP11CG<(outs), ins, !strconcat("#", mc), pattern> {
  let isBranch = 1;
  let isTerminator = 1;
  let Uses = [PSW];
  let Defs = [PSW];
}

def BRCC_rr  : PDP11BrccCG<"BRCC_rr",
                           (ins i16imm:$cc, GR16Alloc:$src, GR16Alloc:$dst,
                                cgbrtarget:$target),
                           [(PDP11brcc bb:$target, imm:$cc, GR16Alloc:$src,
                                       GR16Alloc:$dst)]>;
def BRCC_ir  : PDP11BrccCG<"BRCC_ir",
                           (ins i16imm:$cc, i16imm:$src, GR16Alloc:$dst,
                                cgbrtarget:$target),
                           [(PDP11brcc bb:$target, imm:$cc, imm:$src,
                                       GR16Alloc:$dst)]>;
def BRCC_r   : PDP11BrccCG<"BRCC_r",
                           (ins i16imm:$cc, GR16Alloc:$dst,
                                cgbrtarget:$target),
                           [(PDP11brcc bb:$target, imm:$cc, GR16Alloc:$dst,
                                       (i16 0))]>;
def BRBIT_rr : PDP11BrccCG<"BRBIT_rr",
                           (ins i16imm:$cc, GR16Alloc:$src, GR16Alloc:$dst,
                                cgbrtarget:$target),
                           [(PDP11brcc bb:$target, imm:$cc,
                                       (and_su GR16Alloc:$src, GR16Alloc:$dst),
                                       (i16 0))]>;
def BRBIT_ir : PDP11BrccCG<"BRBIT_ir",
                           (ins i16imm:$cc, i16imm:$src, GR16Alloc:$dst,
                                cgbrtarget:$target),
                           [(PDP11brcc bb:$target, imm:$cc,
                                       (and_su GR16Alloc:$dst, imm:$src),
                                       (i16 0))]>;

// Сравнение i32/i64 + ветвь (E3.4, §7.4): псевдо BRCCW2/BRCCW4 (слова обеих
// операндов в регистрах) и BRCCW2I/BRCCW4I (вторая операнда — константа:
// её слова — непосредственные операнды; нулевое слово станет «TST»).
// ВНИМАНИЕ, отличие от семейства: операнд $cc здесь — ISD::CondCode всего
// сравнения, а НЕ опкод Bcc_cg (у цепочки условий много — по одному на
// слово). Псевдо живёт до FinalizeISel и раскрывается
// EmitInstrWithCustomInserter в ЦЕПОЧКУ блоков «CMP слова; Bcc» — по
// одному анализируемому псевдо-терминатору BRCC_* на блок (анализируемость
// каждого блока обязательна: BranchRelaxation релаксирует только
// анализируемые условия); поэтому сам флагов не ставит и не читает
// (Uses/Defs пусты), isBranch/isTerminator — как у терминатора-ветви.
// Операнды: $cc, n слов a lo…hi, n слов b lo…hi, $target — метка MBB
// (последний операнд, конвенция семейства); ложный путь — второй преемник
// блока ISel.
class PDP11BrccWideCG<string mc, dag ins, list<dag> pattern>
  : PDP11CG<(outs), ins, !strconcat("#", mc), pattern> {
  let isBranch = 1;
  let isTerminator = 1;
  let usesCustomInserter = 1;
}

def BRCCW2  : PDP11BrccWideCG<"BRCCW2",
                              (ins i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                                   GR16Alloc:$b0, GR16Alloc:$b1,
                                   cgbrtarget:$target),
                              [(PDP11brccw2 bb:$target, imm:$cc,
                                            GR16Alloc:$a0, GR16Alloc:$a1,
                                            GR16Alloc:$b0, GR16Alloc:$b1)]>;
def BRCCW2I : PDP11BrccWideCG<"BRCCW2I",
                              (ins i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                                   i16imm:$b0, i16imm:$b1,
                                   cgbrtarget:$target),
                              [(PDP11brccw2 bb:$target, imm:$cc,
                                            GR16Alloc:$a0, GR16Alloc:$a1,
                                            (i16 imm:$b0), (i16 imm:$b1))]>;
def BRCCW4  : PDP11BrccWideCG<"BRCCW4",
                              (ins i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                                   GR16Alloc:$a2, GR16Alloc:$a3,
                                   GR16Alloc:$b0, GR16Alloc:$b1,
                                   GR16Alloc:$b2, GR16Alloc:$b3,
                                   cgbrtarget:$target),
                              [(PDP11brccw4 bb:$target, imm:$cc,
                                            GR16Alloc:$a0, GR16Alloc:$a1,
                                            GR16Alloc:$a2, GR16Alloc:$a3,
                                            GR16Alloc:$b0, GR16Alloc:$b1,
                                            GR16Alloc:$b2, GR16Alloc:$b3)]>;
def BRCCW4I : PDP11BrccWideCG<"BRCCW4I",
                              (ins i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                                   GR16Alloc:$a2, GR16Alloc:$a3,
                                   i16imm:$b0, i16imm:$b1,
                                   i16imm:$b2, i16imm:$b3,
                                   cgbrtarget:$target),
                              [(PDP11brccw4 bb:$target, imm:$cc,
                                            GR16Alloc:$a0, GR16Alloc:$a1,
                                            GR16Alloc:$a2, GR16Alloc:$a3,
                                            (i16 imm:$b0), (i16 imm:$b1),
                                            (i16 imm:$b2), (i16 imm:$b3))]>;

// Значение сравнения i32/i64 (E3.5, §7.4/§7.6): псевдо SELCCW2/SELCCW4 (один
// результат i16) и SELCCW{2,4}M{2,4} (2/4 результата — слова lo…hi), формы
// …I — вторая операнда сравнения константой (её слова — непосредственные
// операнды; нулевое слово станет «TST»). Целевой узел SELECT_CC_WIDE* (от
// lowerWideSetcc/lowerWideSelectCC/ReplaceNodeResults(SELECT)).
// ВНИМАНИЕ, отличие от семейства SELECT_cg: операнд $cc здесь —
// ISD::CondCode всего сравнения, а НЕ опкод Bcc_cg. Операнды: m
// результатов, m слов истинного значения, m слов ложного, $cc, n слов a
// lo…hi, n слов b lo…hi. Псевдо живёт до FinalizeISel и раскрывается
// EmitInstrWithCustomInserter (emitWideSelectChain) цепочкой блоков «CMP
// слова; Bcc» (по одному анализируемому псевдо-терминатору BRCC_* на блок,
// как у BRCCW*) + ромб значений: PHI в блоке слияния на каждый результат.
class PDP11SelWideCG<string mc, dag outs, dag ins, list<dag> pattern>
  : PDP11CG<outs, ins, !strconcat("#", mc), pattern> {
  let usesCustomInserter = 1;
}

def SELCCW2 : PDP11SelWideCG<"SELCCW2",
              (outs GR16Alloc:$d0),
              (ins GR16Alloc:$t0, GR16Alloc:$f0, i16imm:$cc, GR16Alloc:$a0,
                   GR16Alloc:$a1, GR16Alloc:$b0, GR16Alloc:$b1),
              [(set GR16Alloc:$d0,
                    (PDP11selw2 GR16Alloc:$t0, GR16Alloc:$f0, imm:$cc,
                                GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$b0,
                                GR16Alloc:$b1))]>;

def SELCCW2I : PDP11SelWideCG<"SELCCW2I",
               (outs GR16Alloc:$d0),
               (ins GR16Alloc:$t0, GR16Alloc:$f0, i16imm:$cc, GR16Alloc:$a0,
                    GR16Alloc:$a1, i16imm:$b0, i16imm:$b1),
               [(set GR16Alloc:$d0,
                     (PDP11selw2 GR16Alloc:$t0, GR16Alloc:$f0, imm:$cc,
                                 GR16Alloc:$a0, GR16Alloc:$a1, (i16 imm:$b0),
                                 (i16 imm:$b1)))]>;

def SELCCW2M2 : PDP11SelWideCG<"SELCCW2M2",
                (outs GR16Alloc:$d0, GR16Alloc:$d1),
                (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$f0,
                     GR16Alloc:$f1, i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                     GR16Alloc:$b0, GR16Alloc:$b1),
                [(set GR16Alloc:$d0, GR16Alloc:$d1,
                      (PDP11selw2m2 GR16Alloc:$t0, GR16Alloc:$t1,
                                    GR16Alloc:$f0, GR16Alloc:$f1, imm:$cc,
                                    GR16Alloc:$a0, GR16Alloc:$a1,
                                    GR16Alloc:$b0, GR16Alloc:$b1))]>;

def SELCCW2M2I : PDP11SelWideCG<"SELCCW2M2I",
                 (outs GR16Alloc:$d0, GR16Alloc:$d1),
                 (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$f0,
                      GR16Alloc:$f1, i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                      i16imm:$b0, i16imm:$b1),
                 [(set GR16Alloc:$d0, GR16Alloc:$d1,
                       (PDP11selw2m2 GR16Alloc:$t0, GR16Alloc:$t1,
                                     GR16Alloc:$f0, GR16Alloc:$f1, imm:$cc,
                                     GR16Alloc:$a0, GR16Alloc:$a1,
                                     (i16 imm:$b0), (i16 imm:$b1)))]>;

def SELCCW2M4 : PDP11SelWideCG<"SELCCW2M4",
                (outs GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                      GR16Alloc:$d3),
                (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$t2,
                     GR16Alloc:$t3, GR16Alloc:$f0, GR16Alloc:$f1,
                     GR16Alloc:$f2, GR16Alloc:$f3, i16imm:$cc, GR16Alloc:$a0,
                     GR16Alloc:$a1, GR16Alloc:$b0, GR16Alloc:$b1),
                [(set GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                      GR16Alloc:$d3,
                      (PDP11selw2m4 GR16Alloc:$t0, GR16Alloc:$t1,
                                    GR16Alloc:$t2, GR16Alloc:$t3,
                                    GR16Alloc:$f0, GR16Alloc:$f1,
                                    GR16Alloc:$f2, GR16Alloc:$f3, imm:$cc,
                                    GR16Alloc:$a0, GR16Alloc:$a1,
                                    GR16Alloc:$b0, GR16Alloc:$b1))]>;

def SELCCW2M4I : PDP11SelWideCG<"SELCCW2M4I",
                 (outs GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                       GR16Alloc:$d3),
                 (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$t2,
                      GR16Alloc:$t3, GR16Alloc:$f0, GR16Alloc:$f1,
                      GR16Alloc:$f2, GR16Alloc:$f3, i16imm:$cc, GR16Alloc:$a0,
                      GR16Alloc:$a1, i16imm:$b0, i16imm:$b1),
                 [(set GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                       GR16Alloc:$d3,
                       (PDP11selw2m4 GR16Alloc:$t0, GR16Alloc:$t1,
                                     GR16Alloc:$t2, GR16Alloc:$t3,
                                     GR16Alloc:$f0, GR16Alloc:$f1,
                                     GR16Alloc:$f2, GR16Alloc:$f3, imm:$cc,
                                     GR16Alloc:$a0, GR16Alloc:$a1,
                                     (i16 imm:$b0), (i16 imm:$b1)))]>;

def SELCCW4 : PDP11SelWideCG<"SELCCW4",
              (outs GR16Alloc:$d0),
              (ins GR16Alloc:$t0, GR16Alloc:$f0, i16imm:$cc, GR16Alloc:$a0,
                   GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3, GR16Alloc:$b0,
                   GR16Alloc:$b1, GR16Alloc:$b2, GR16Alloc:$b3),
              [(set GR16Alloc:$d0,
                    (PDP11selw4 GR16Alloc:$t0, GR16Alloc:$f0, imm:$cc,
                                GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2,
                                GR16Alloc:$a3, GR16Alloc:$b0, GR16Alloc:$b1,
                                GR16Alloc:$b2, GR16Alloc:$b3))]>;

def SELCCW4I : PDP11SelWideCG<"SELCCW4I",
               (outs GR16Alloc:$d0),
               (ins GR16Alloc:$t0, GR16Alloc:$f0, i16imm:$cc, GR16Alloc:$a0,
                    GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3, i16imm:$b0,
                    i16imm:$b1, i16imm:$b2, i16imm:$b3),
               [(set GR16Alloc:$d0,
                     (PDP11selw4 GR16Alloc:$t0, GR16Alloc:$f0, imm:$cc,
                                 GR16Alloc:$a0, GR16Alloc:$a1, GR16Alloc:$a2,
                                 GR16Alloc:$a3, (i16 imm:$b0), (i16 imm:$b1),
                                 (i16 imm:$b2), (i16 imm:$b3)))]>;

def SELCCW4M2 : PDP11SelWideCG<"SELCCW4M2",
                (outs GR16Alloc:$d0, GR16Alloc:$d1),
                (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$f0,
                     GR16Alloc:$f1, i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                     GR16Alloc:$a2, GR16Alloc:$a3, GR16Alloc:$b0,
                     GR16Alloc:$b1, GR16Alloc:$b2, GR16Alloc:$b3),
                [(set GR16Alloc:$d0, GR16Alloc:$d1,
                      (PDP11selw4m2 GR16Alloc:$t0, GR16Alloc:$t1,
                                    GR16Alloc:$f0, GR16Alloc:$f1, imm:$cc,
                                    GR16Alloc:$a0, GR16Alloc:$a1,
                                    GR16Alloc:$a2, GR16Alloc:$a3,
                                    GR16Alloc:$b0, GR16Alloc:$b1,
                                    GR16Alloc:$b2, GR16Alloc:$b3))]>;

def SELCCW4M2I : PDP11SelWideCG<"SELCCW4M2I",
                 (outs GR16Alloc:$d0, GR16Alloc:$d1),
                 (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$f0,
                      GR16Alloc:$f1, i16imm:$cc, GR16Alloc:$a0, GR16Alloc:$a1,
                      GR16Alloc:$a2, GR16Alloc:$a3, i16imm:$b0, i16imm:$b1,
                      i16imm:$b2, i16imm:$b3),
                 [(set GR16Alloc:$d0, GR16Alloc:$d1,
                       (PDP11selw4m2 GR16Alloc:$t0, GR16Alloc:$t1,
                                     GR16Alloc:$f0, GR16Alloc:$f1, imm:$cc,
                                     GR16Alloc:$a0, GR16Alloc:$a1,
                                     GR16Alloc:$a2, GR16Alloc:$a3,
                                     (i16 imm:$b0), (i16 imm:$b1),
                                     (i16 imm:$b2), (i16 imm:$b3)))]>;

def SELCCW4M4 : PDP11SelWideCG<"SELCCW4M4",
                (outs GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                      GR16Alloc:$d3),
                (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$t2,
                     GR16Alloc:$t3, GR16Alloc:$f0, GR16Alloc:$f1,
                     GR16Alloc:$f2, GR16Alloc:$f3, i16imm:$cc, GR16Alloc:$a0,
                     GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3,
                     GR16Alloc:$b0, GR16Alloc:$b1, GR16Alloc:$b2,
                     GR16Alloc:$b3),
                [(set GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                      GR16Alloc:$d3,
                      (PDP11selw4m4 GR16Alloc:$t0, GR16Alloc:$t1,
                                    GR16Alloc:$t2, GR16Alloc:$t3,
                                    GR16Alloc:$f0, GR16Alloc:$f1,
                                    GR16Alloc:$f2, GR16Alloc:$f3, imm:$cc,
                                    GR16Alloc:$a0, GR16Alloc:$a1,
                                    GR16Alloc:$a2, GR16Alloc:$a3,
                                    GR16Alloc:$b0, GR16Alloc:$b1,
                                    GR16Alloc:$b2, GR16Alloc:$b3))]>;

def SELCCW4M4I : PDP11SelWideCG<"SELCCW4M4I",
                 (outs GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                       GR16Alloc:$d3),
                 (ins GR16Alloc:$t0, GR16Alloc:$t1, GR16Alloc:$t2,
                      GR16Alloc:$t3, GR16Alloc:$f0, GR16Alloc:$f1,
                      GR16Alloc:$f2, GR16Alloc:$f3, i16imm:$cc, GR16Alloc:$a0,
                      GR16Alloc:$a1, GR16Alloc:$a2, GR16Alloc:$a3, i16imm:$b0,
                      i16imm:$b1, i16imm:$b2, i16imm:$b3),
                 [(set GR16Alloc:$d0, GR16Alloc:$d1, GR16Alloc:$d2,
                       GR16Alloc:$d3,
                       (PDP11selw4m4 GR16Alloc:$t0, GR16Alloc:$t1,
                                     GR16Alloc:$t2, GR16Alloc:$t3,
                                     GR16Alloc:$f0, GR16Alloc:$f1,
                                     GR16Alloc:$f2, GR16Alloc:$f3, imm:$cc,
                                     GR16Alloc:$a0, GR16Alloc:$a1,
                                     GR16Alloc:$a2, GR16Alloc:$a3,
                                     (i16 imm:$b0), (i16 imm:$b1),
                                     (i16 imm:$b2), (i16 imm:$b3)))]>;

// Дальний безусловный переход (BranchRelaxation, §12): цель — метка
// MBB; строит insertIndirectBranch при выходе BR_cg за ±256 байт
// (fixupUnconditionalBranch). MC-форма — канонический JMP с rel-
// операндом (режим 67; в PIC тоже PC-relative, §12). Паттерна нет —
// потребитель машинного уровня (brind/BR_JT — E3.13: формы JMP_r/JMP_JT
// ниже).
let isBranch = 1, isTerminator = 1, isBarrier = 1 in
def JMP_cg : PDP11CG<(outs), (ins cgbrtarget:$target), "#JMP_cg", []>,
              PDP11MCRel<"JMP">;

// Косвенные переходы (E3.13, §7.4/§12/§9.3 п.2): brind и таблица переходов.
//   * JMP_r — «jmp @Rn» (режим 1; НЕ режим 0 — пункт (е) модель-зависимых
//     форм, §1.4 п.3): IR indirectbr / brind через регистр-указатель;
//     адрес блока — blockaddress → Wrapper → MOV_ir «#sym» (§7.4).
//   * BR_JT — псевдо таблицы переходов (узел PDP11ISD::BR_JT: индекс i16 +
//     таблица = Wrapper над TargetJumpTable; продюсеры LowerBR_JT /
//     LowerJumpTable) → custom-вставка emitJumpTable (FinalizeISel):
//       %t = ASL_r %idx          ; индекс × 2: таблицу адресуют СЛОВАМИ,
//                                ; режим 7 считает X + R в байтах
//       JMP_JT %t, %jti          ; «jmp @tbl(Rt)»
//     ASL_r — двухадресная форма: копия («mov Rt,Ridx») ставится, только
//     если индекс жив после перехода (TwoAddressInstructionPass).
//     Операнд таблицы в MI — MachineOperand MO_JumpTableIndex (класс
//     i16imm, связка с tjumptable — в паттерне; канон ARM BR_JTr).
//   * JMP_JT — «jmp @tbl(Ridx)»: режим 7, доп. слово — символ .LJTI<fn>_<i>
//     (PDP11MCInstLower; fixup 16 бит → R_PDP11_16, non-PIC; для PIC (E7)
//     форма «mov #tbl,R; add Ridx,R; jmp @R»). Паттерна нет — строит
//     вставка. Саму таблицу (слова адресов блоков, .word) печатает
//     AsmPrinter общего кода (секция .rodata — умолчание ELF).
//   * isIndirectBranch = 1 — для общих проходов это НЕ безусловная ветвь с
//     известной целью: BranchRelaxation не спрашивает getBranchDestBlock,
//     MachineVerifier требует флаг у ветви без операнда-метки,
//     BranchFolding/TailDuplicator не сливают такие блоки; analyzeBranch
//     их не разбирает (блок с косвенным переходом не анализируется).
// Профиль — два ЯВНЫХ операнда (индекс, таблица); цепочка неявная
// (SDNPHasChain, как у PDP11brcc). В MI: %idx, %jump_table.N.
def SDT_PDP11BrJT : SDTypeProfile<0, 2, [SDTCisVT<0, i16>,
                                         SDTCisVT<1, i16>]>;
def PDP11brjt : SDNode<"PDP11ISD::BR_JT", SDT_PDP11BrJT, [SDNPHasChain]>;

let isBranch = 1, isTerminator = 1, isBarrier = 1, isIndirectBranch = 1 in {
def JMP_r : PDP11CG<(outs), (ins GR16Alloc:$dst), "#JMP_r",
                    [(brind GR16Alloc:$dst)]>,
            PDP11MCRel<"JMP">;
def JMP_JT : PDP11CG<(outs), (ins GR16Alloc:$idx, i16imm:$jt), "#JMP_JT",
                     []>,
             PDP11MCRel<"JMP">;
let usesCustomInserter = 1 in
def BR_JT : PDP11CG<(outs), (ins GR16Alloc:$idx, i16imm:$jt), "#BR_JT",
                    [(PDP11brjt GR16Alloc:$idx,
                                (PDP11Wrapper tjumptable:$jt))]>;
}

// Вызов (E2.6, §7.2/§7.3): «JSR PC,<приёмник>» (§1.3: 004RDD — кладёт
// адрес возврата в стек, флагов не ставит). Приёмник (§9.3 п.2: только
// формы без _r/_pi/_pii — пункты (г)/(е) модель-зависимых форм):
//   * символ    — режим 67 (rel; релокация R_PDP11_PC16), 4 байта;
//   * константа — режим 37 («@#A»), 4 байта;
//   * регистр   — режим 1 («(Rn)»; НЕ режим 0: «JSR R,Rn» — пункт (е),
//     аварийное прерывание), 2 байта.
// Регистры аргументов и МАСКА СОХРАНЯЕМЫХ РЕГИСТРОВ (набор CSR по типу
// результата вызываемого — §7.2) приходят вариадик-операндами узла и
// становятся неявными uses/regmask машинной инструкции. PSW — неявный def:
// после вызова флаги не определены (тело вызываемого), хотя сам JSR их
// не ставит. SP в Defs нет: вызванная функция возвращает SP на место
// (стек чистит вызывающий, §0 п.12).
let isCall = 1, Defs = [PSW] in
def CALL : PDP11CG<(outs), (ins i16imm:$dest, variable_ops), "#CALL", []>,
           PDP11MCRel<"JSR">;

def : Pat<(PDP11call tglobaladdr:$dest), (CALL tglobaladdr:$dest)>;
def : Pat<(PDP11call texternalsym:$dest), (CALL texternalsym:$dest)>;
def : Pat<(PDP11call (i16 imm:$dest)), (CALL imm:$dest)>;
def : Pat<(PDP11call GR16Alloc:$dest), (CALL GR16Alloc:$dest)>;

// Селект-псевдо (E2.5, §7.6): материализация setcc как 0/1 и select —
// через вставку ромба EmitInstrWithCustomInserter (TargetLowering;
// MSP430-канон Select16): thisMBB завершается псевдо-терминатором
// «сравнение + ветвь» BRCC_* (B<cc> → блок «истина»), fallthrough —
// «ложь», слияние PHI. Раскрывается сразу после ISel (FinalizeISel), до
// RA — vreg/PHI допустимы; до MCInstLower не доходит (вне отношения
// PDP11MCRel). Операнды: $src — «истинное» значение, $src2 — «ложное»,
// $cc — ОПКОД Bcc_cg (TargetCC), затем операнды сравнения (LHS, RHS
// узла SELECT_CC — в том же порядке, что у BRCC_*). С фикса дефекта E2.5
// сравнение — операнды псевдо, а не предыдущая инструкция CMP: Early
// Tail Duplication убирает «свежий» блок copyT, и phi-копия истинного
// значения обязана встать ДО сравнения. Формы — те же пять. Быстрые
// случаи §7.6 (SXT/CLR;ADC) — E4 (optimizeCompareInstr-эпоха), см. журнал
// §20.
let usesCustomInserter = 1 in {
def SELECT_cg_rr : PDP11CG<(outs GR16Alloc:$dst),
                           (ins GR16Alloc:$src, GR16Alloc:$src2, i16imm:$cc,
                                GR16Alloc:$lhs, GR16Alloc:$rhs),
                           "#SELECT_cg_rr",
                           [(set GR16Alloc:$dst,
                                 (PDP11selectcc GR16Alloc:$src,
                                                GR16Alloc:$src2, imm:$cc,
                                                GR16Alloc:$lhs,
                                                GR16Alloc:$rhs))]>;
def SELECT_cg_ir : PDP11CG<(outs GR16Alloc:$dst),
                           (ins GR16Alloc:$src, GR16Alloc:$src2, i16imm:$cc,
                                i16imm:$lhs, GR16Alloc:$rhs),
                           "#SELECT_cg_ir",
                           [(set GR16Alloc:$dst,
                                 (PDP11selectcc GR16Alloc:$src,
                                                GR16Alloc:$src2, imm:$cc,
                                                imm:$lhs, GR16Alloc:$rhs))]>;
def SELECT_cg_r  : PDP11CG<(outs GR16Alloc:$dst),
                           (ins GR16Alloc:$src, GR16Alloc:$src2, i16imm:$cc,
                                GR16Alloc:$rhs),
                           "#SELECT_cg_r",
                           [(set GR16Alloc:$dst,
                                 (PDP11selectcc GR16Alloc:$src,
                                                GR16Alloc:$src2, imm:$cc,
                                                GR16Alloc:$rhs, (i16 0)))]>;
def SELECT_cg_bit_rr : PDP11CG<(outs GR16Alloc:$dst),
                               (ins GR16Alloc:$src, GR16Alloc:$src2,
                                    i16imm:$cc, GR16Alloc:$lhs,
                                    GR16Alloc:$rhs),
                               "#SELECT_cg_bit_rr",
                               [(set GR16Alloc:$dst,
                                     (PDP11selectcc GR16Alloc:$src,
                                                    GR16Alloc:$src2, imm:$cc,
                                                    (and_su GR16Alloc:$lhs,
                                                            GR16Alloc:$rhs),
                                                    (i16 0)))]>;
def SELECT_cg_bit_ir : PDP11CG<(outs GR16Alloc:$dst),
                               (ins GR16Alloc:$src, GR16Alloc:$src2,
                                    i16imm:$cc, i16imm:$lhs,
                                    GR16Alloc:$rhs),
                               "#SELECT_cg_bit_ir",
                               [(set GR16Alloc:$dst,
                                     (PDP11selectcc GR16Alloc:$src,
                                                    GR16Alloc:$src2, imm:$cc,
                                                    (and_su GR16Alloc:$rhs,
                                                            imm:$lhs),
                                                    (i16 0)))]>;
}

//===----------------------------------------------------------------------===//
// Стек вызовов: псевдо ADJCALLSTACKDOWN/UP (штатная семантика PEI;
// передаются в базовый PDP11GenInstrInfo из PDP11InstrInfo.cpp).
// Pessimistic PSW: реальное раскрытие (динамический кадр) — add/sub по SP,
// которые ставят флаги. Сами псевдо никогда не доходят до MCInstLower.
//===----------------------------------------------------------------------===//

let Defs = [R6, PSW], Uses = [R6] in {
def ADJCALLSTACKDOWN : PDP11CG<(outs), (ins i16imm:$amt1, i16imm:$amt2),
                               "#ADJCALLSTACKDOWN $amt1 $amt2",
                                [(PDP11callseq_start timm:$amt1, timm:$amt2)]>;
def ADJCALLSTACKUP : PDP11CG<(outs), (ins i16imm:$amt1, i16imm:$amt2),
                             "#ADJCALLSTACKUP $amt1 $amt2",
                              [(PDP11callseq_end timm:$amt1, timm:$amt2)]>;
}

//===----------------------------------------------------------------------===//
// Подстройка SP пролога/эпилога (E2.4/E2.6, §7.3): часть кадра ниже
// сохранённых CSR выделяется «SUB #n,SP» — иначе X(SP)-смещения (устраняет
// eliminateFrameIndex: ObjectOffset+2+StackSize) указывали бы в кадр
// вызывающего. n = StackSize − CSR-байты − слот FP (PDP11FrameLowering).
// SP/PSW — только неявные def/use (канон ADJCALLSTACK: MachineVerifier
// допускает резерв и «dead», §5 п.56 STATE) — явного def-слота у форм нет.
//===----------------------------------------------------------------------===//

let Defs = [R6, PSW], Uses = [R6] in {
def SUBSP_i : PDP11CG<(outs), (ins i16imm:$amt), "#SUBSP_i $amt", []>,
             PDP11MCRel<"SUB">;
def ADDSP_i : PDP11CG<(outs), (ins i16imm:$amt), "#ADDSP_i $amt", []>,
             PDP11MCRel<"ADD">;
}

// Выделение ровно 2 байт кадра одной командой без доп. слова:
// «tst -(SP)» (режим 4 через SP: SP -= 2, затем тест слова — приёмник не
// пишется; §7.3). Короче «sub #2,SP» на слово. Помимо PUSH/POP это
// единственные авто±-формы со SP в CodeGen (§9.3: SP в режимах 2/4 — только
// фреймовая логика). ПАРНЫЕ формы из §7.3 — «CMP -(SP),-(SP)» (n=4) и
// «CMP (SP)+,(SP)+» (очистка 4) — НЕ используются: база авто±-операнда
// упомянута в другом операнде той же команды — модель-зависимый класс (а)
// §1.4 п.3, и CodeGen их не порождает (§0 п.28). Для n=4 остаётся
// «SUB/ADD #4,SP» (те же 4 байта, что и пара TST). Одиночные TST безопасны:
// классы (а)/(в) требуют второго операнда (для (в) — SP в роли источника).
// Решение E2.6 — журнал §20.
let Defs = [R6, PSW], Uses = [R6] in
def SUBSP_2 : PDP11CG<(outs), (ins), "#SUBSP_2", []>, PDP11MCRel<"TST">;

// Освобождение ровно 2 байт: «tst (SP)+» (режим 2 через SP: чтение слова,
// затем SP += 2; приёмник не пишется) — эпилог кадра и раскрытие
// ADJCALLSTACKUP (см. SUBSP_2 о модельно-зависимых парных формах).
let Defs = [R6, PSW], Uses = [R6] in
def ADDSP_2 : PDP11CG<(outs), (ins), "#ADDSP_2", []>, PDP11MCRel<"TST">;

// SP как приёмник: «mov Rn, SP» (SP ← Rn) — эпилог кадра с FP («mov R5,SP»),
// stackrestore. SP — только неявный def: резервный регистр нельзя
// определять явно. (Источником SP пользуются обычные MOV_rr — с E2.6 класс
// источника GR16Ptr включает SP: «mov SP,R5» в прологе с FP, адрес стека
// для исходящих аргументов.)
let Defs = [R6, PSW] in
def MOV_rsp : PDP11CG<(outs), (ins GR16Alloc:$src), "#MOV_rsp", []>,
              PDP11MCRel<"MOV">;

//===----------------------------------------------------------------------===//
// Материализация адресов (§7.4): узел Wrapper создаёт ISelLowering
// (LowerGlobalAddress/ExternalSymbol/BlockAddress — E2.4), здесь —
// выбор MOV_ir. Non-PIC — «#sym» (режим 27, §7.4); PIC (E7) — rel 67.
// Из-под load/store Wrapper сворачивается SelectAddr'ом в @#sym (37)
// или X(R) — см. ComplexPattern addr выше.
//===----------------------------------------------------------------------===//

def : Pat<(i16 (PDP11Wrapper tglobaladdr:$src)), (MOV_ir tglobaladdr:$src)>;
def : Pat<(i16 (PDP11Wrapper texternalsym:$src)), (MOV_ir texternalsym:$src)>;
def : Pat<(i16 (PDP11Wrapper tblockaddress:$src)), (MOV_ir tblockaddress:$src)>;

//===----------------------------------------------------------------------===//
// Далее по плану (PDP11-STATE.md §4):
//   E3.8–E3.14 — полное произведение и деление командами (§8.3, E3.8/E3.9;
//          сделано), SOB-циклы сдвигов/вращений (§8.1, E3.11; сделано),
//          сдвиги i32/i64 (§8.2, E3.12; сделано), байтовые RMW-формы
//          в памяти и «CLR R; BISB mem,R» (§7.5 — кандидаты E4),
//          RMW/память как операнд арифметики (§9), фолды (INC/DEC/CLR),
//          быстрые случаи setcc §7.6 (SXT / CLR;CMP;ADC); отрицание i32/i64
//          цепочкой COM/INC и смешанные формы «слово-константа» — общая
//          форма (кандидаты E4);
//   E4+ — SelectAddrDeferred (@-косвенность §9.1), автоинк/автодек (§10),
//          SOB-циклы (§8.1), brind (§7.8 — сделано на E3.13).
//===----------------------------------------------------------------------===//
