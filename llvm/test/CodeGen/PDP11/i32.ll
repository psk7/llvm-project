; ШАГ E3.3 (PDP11-STATE.md §4): МНОГОСЛОВНЫЕ ADD/SUB i32 — ЦЕПОЧКИ ADD/ADC и SUB/SBC.
;
; Механика (журнал §20, PDP11.md §7.4):
;   * ADD/SUB i32 — Custom на типовой легализации: ReplaceNodeResults строит
;     целевой узел ADD32/SUB32 (слова lo…hi) → псевдо ADD32/SUB32 с
;     usesCustomInserter; раскрытие (FinalizeISel, SSA):
;       a[0] += b[0];   для I = 1: { a[1] += C (ADC/SBC);  a[1] += b[1] }
;     = «add b0,a0; adc a1; add b1,a1» — ADC однооперандная, поэтому перенос
;     из младшего слова вносится в старшее ДО прибавления его слагаемого;
;   * add с константой — псевдо ADD32I (слова константы — imm): нулевые слова
;     пропускаются вместе с их ADC: «+1» = «add #1,lo; adc hi»,
;     «+0x10000» = «add #1,hi»; константа на первом месте меняется местами;
;     «x − c» DAGCombiner превращает в «add x, −c»;
;   * neg («0 − x») — общая форма (нулевые слова материализуются «mov #0»;
;     цепочка COM/INC короче — кандидат E4);
;   * слова с мёртвым результатом не вычисляются: «trunc (a+b) to i16» =
;     только «add lo» (команды ставят PSW, DeadMachineInstructionElim их не
;     удаляет — inserter считает до последнего живого слова).
;
; Числа в выводе восьмеричные. Критерий шага — MIR сразу после ISel (RUN с
; -stop-after=finalize-isel, оба пайплайна): add i32 = ровно ADD_rr, ADC_r,
; ADD_rr вплотную, без SETCC/SELECT_cg-цепочек.
;
; ШАГ E3.4 (PDP11-STATE.md §4): ВЕТВЛЕНИЕ ПО СРАВНЕНИЮ i32 — ЦЕПОЧКА «CMP СЛОВА; Bcc».
;
; Механика (журнал §20, PDP11.md §7.4):
;   * BR_CC/BRCOND/SETCC для i32 — Custom на типовой легализации; входа три:
;     прямое «brcond (setcc)» DAGCombiner сворачивает в BR_CC, инверсию
;     построителя («истинный адресат — следующий блок») перехватывает BRCOND,
;     копию SETCC (результат сравнения — i1, типовая легализация продвигает
;     его в копию) заменяет целевой узел значения SELECT_CC_WIDE (E3.5; для
;     ветви копия мертва — сравнение забрано по исходному узлу);
;   * лоуэринг: константа с первого места меняется местами; сравнения с 0/−1
;     сужаются до старшего слова («slt/ge 0», «gt/le −1») или OR слов («eq/ne
;     0») — это обычная ветвь i16 (E2.5); прочее — целевой узел BR_CC_WIDE2 →
;     псевдо BRCCW2 (второй операнд — регистры) / BRCCW2I (константа);
;   * раскрытие (FinalizeISel): цепочка блоков «CMP слова; Bcc» от старшего
;     слова вниз — старшее в знаковом условии, младшее в беззнаковом; в каждом
;     блоке ровно один псевдо-терминатор BRCC_* (анализируем для
;     BranchRelaxation и раскладки), в младшем одна ветвь, fallthrough — исход
;     «все слова равны»; PHI адресатов получает по входу на каждый блок
;     цепочки, ведущий в адресат;
;   * формы слов: регистр — BRCC_rr («cmp a,b»), нулевая константа — BRCC_r
;     («tst a»), прочая — BRCC_ir («cmp #imm,a»; флаги «imm − a», поэтому
;     мнемоника Bcc относится к «imm vs a»).
;
; Критерий шага E3.4 — MIR сразу после ISel (RUN с -stop-after=finalize-isel,
; оба пайплайна): сравнение i32 в условии ветви = раскрывшаяся в блоки цепочка
; BRCC_rr/BRCC_ir/BRCC_r, без BRCCW и select-ромбов; после последнего прохода
; раскрытия (RUN с -stop-after=pdp11-expand-brcc, -O0, оба пайплайна, префикс
; EXP) в каждом блоке пара «CMP/TST + Bcc» вплотную, phi-копии — перед
; сравнением.
;
; ШАГ E3.5 (PDP11-STATE.md §4): СРАВНЕНИЕ i32 КАК ЗНАЧЕНИЕ — ЦЕПОЧКА + РОМБ ЗНАЧЕНИЙ.
;
; Механика (журнал §20, PDP11.md §7.4/§7.6):
;   * SETCC для i32 (копия SETCC', результат i16: zext, i1-аргумент/возврат) и
;     SELECT_CC с операндами i32 (результат i16: select по icmp, sext i1 из
;     DAGCombiner) — Custom на РАСШИРЕНИИ ОПЕРАНДОВ; SELECT с результатом
;     i32/i64 — Custom на РАСШИРЕНИИ РЕЗУЛЬТАТА (ReplaceNodeResults): условие
;     «широкое сравнение» → ОДНА цепочка и PHI на слово (форма узла M2/M4),
;     иное условие — генерик (ромбы по словам на значении 0/1);
;   * лоуэринг: подготовка prepareWideCmp (своп константы; свёртки против
;     0/−1 сужают сравнение до i16 — обычный ромб select, без цепочки) →
;     целевой узел SELECT_CC_WIDE2 → псевдо SELCCW2/2I/2M2/2M2I (…I — вторая
;     операнда константой, …M2/…M4 — 2/4 результата);
;   * раскрытие (FinalizeISel): та же цепочка блоков «CMP слова; Bcc», что у
;     BRCCW2 (инверсии построителя нет: сначала «слово решает истину», затем
;     «решает ложь»), адресаты ветвей — плечи ромба значений: исход «все
;     слова равны» — fallthrough в merge (PHI значения, хвост блока), другое
;     плечо («br merge») переносит своё значение копией в свежий vreg — иначе
;     Early Tail Duplication сворачивает «голую ветвь» в предков (их два и
;     больше) до phi-node-elimination, и PHIElimination расчепляет
;     критические рёбра по устаревшему кэшу SlotIndexes нового PM;
;   * генерическая маска «and x, 1» промоции zext снимается хуком
;     computeKnownBitsForTargetNode (узел — значение 0/1): в MIR нет BIC;
;     свёртки «значение сравнения через сдвиг» («(x < 0) ? A : 0 → and (srl
;     x, bw−1), A» — сдвиг у нас цепочка/цикл, E3.12) запрещены хуком
;     shouldAvoidTransformToShift (канон MSP430).
;
; Критерий шага E3.5 — MIR сразу после ISel (RUN с -stop-after=finalize-isel,
; оба пайплайна): значение сравнения i32 = раскрывшаяся цепочка BRCC_* + PHI
; в merge, без SELCCW, select-ромбов и SETCC; после последнего прохода
; раскрытия (RUN с -stop-after=pdp11-expand-brcc, -O0, оба пайплайна, префикс
; EXP) в каждом блоке цепочки пара «CMP/TST + Bcc» вплотную, сравнение —
; по одному на слово.
;
; ШАГ E3.12 (PDP11-STATE.md §4; PDP11.md §8.2): СДВИГИ i32 — ЦЕПОЧКИ И ЦИКЛЫ.
;
; Механика (журнал §20, PDP11.md §8.2): величина n = 16·q + r — пересылка слов
; на q материалом DAG (нули; знак — «tst; sxt» старшего слова) + сдвиг
; оставшихся M слов на r: M = 1 — таблица i16 (E3.10/E3.11), M = 2 — узел
; SHL32/SRA32/SRL32 → псевдо с custom-вставкой emitWideShift: цепочка ×r
; («asl lo; rol hi» / «asr hi; ror lo» / «clc; ror hi; ror lo»), пока она не
; длиннее цикла (shl/sra r ≤ 3, srl r ≤ 2), иначе цикл SOB с телом из цепочки
; (переменная величина — с проверкой нуля); при +eis — «ashc» над парой
; (shift32-sob.ll). До E3.12 — один libcall на весь сдвиг. Слова с мёртвым
; результатом не вычисляются. Секция «сдвиги i32» — в конце файла; критерий
; шага — точные тела, MIR после ISel и после expand-brcc (те же RUN).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: asm-вывод llc собирается НАШИМ ассемблером.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP

; Кодировки цепочки (objdump): add R3,R0 = c0 60; adc R1 = 41 0b (одно слово,
; без доп. слов); add R2,R1 = 81 60; sub R3,R0 = c0 e0; sbc R1 = 81 0b;
; add #1,R0 = c0 65 01 00 (доп. слово константы).
; OBJ:        <add_rr>:
; OBJ:        c0 60        	add R3, R0
; OBJ-NEXT:   41 0b        	adc R1
; OBJ-NEXT:   81 60        	add R2, R1
; OBJ:        <sub_rr>:
; OBJ:        c0 e0        	sub R3, R0
; OBJ-NEXT:   81 0b        	sbc R1
; OBJ-NEXT:   81 e0        	sub R2, R1
; OBJ:        <add_ri_lo>:
; OBJ:        c0 65 01 00  	add #1, R0
; OBJ-NEXT:   41 0b        	adc R1
; Кодировки цепочки ветвления по cmp i32 (E3.4): cmp R0, R1 = 01 20;
; bgt/blt/bcs/bhi/br = 06/05/01/82/01 + слово смещения от PC+2; cmp #1, R0 =
; c0 25 01 00 (доп. слово константы); cmp #-1, R0 (константа печатается как
; 177777) = c0 25 ff ff. Цели ветвей зависят от адреса функции в секции — regex.
; OBJ:        <cmp_br_slt>:
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   14 06        	bgt {{[0-7]+}} <cmp_br_slt+0x5a>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   07 05        	blt {{[0-7]+}} <cmp_br_slt+0x4c>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   01 87        	bcs {{[0-7]+}} <cmp_br_slt+0x4c>
; OBJ-NEXT:   07 01        	br {{[0-7]+}} <cmp_br_slt+0x5a>
; OBJ:        <cmp_br_imm_sgt>:
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   11 06        	bgt {{[0-7]+}} <cmp_br_imm_sgt+0x40>
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   06 05        	blt {{[0-7]+}} <cmp_br_imm_sgt+0x34>
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   07 82        	bhi {{[0-7]+}} <cmp_br_imm_sgt+0x40>
; OBJ-NEXT:   00 01        	br {{[0-7]+}} <cmp_br_imm_sgt+0x34>
; OBJ:        <cmp_br_vs0_slt>:
; OBJ:        c0 25 ff ff  	cmp #177777, R0
; OBJ-NEXT:   06 05        	blt {{[0-7]+}} <cmp_br_vs0_slt+0x1c>
; OBJ-NEXT:   00 01        	br {{[0-7]+}} <cmp_br_vs0_slt+0x12>
target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i32 0

declare i32 @ext(i32, i32)

; --- add / sub: регистр, регистр → «ADD; ADC; ADD» / «SUB; SBC; SUB»
; Аргументы i32 — словами стека (первое слово пары не попадает в R0, §7.2),
; результат — R0 (младшее), R1 (старшее).

; В MIR сразу после ISel (критерий шага): add i32 = ровно ADD_rr, ADC_r,
; ADD_rr вплотную (ADC читает и ставит PSW), без SETCC/SELECT_cg-цепочек;
; tied-пары двухадресных форм — разные vreg (выравнивает
; TwoAddressInstructionPass). Слова a — fixed-stack.3/.2, слова b — .1/.0.
; MIR-LABEL: name: add_rr
; MIR-DAG:   [[B1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw
; MIR-DAG:   [[B0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw
; MIR-DAG:   [[A1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw
; MIR-DAG:   [[A0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw
; MIR:       [[LO:%[0-9]+]]:gr16alloc = ADD_rr [[A0]], [[B0]], implicit-def $psw
; MIR-NEXT:  [[T:%[0-9]+]]:gr16alloc = ADC_r [[A1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[HI:%[0-9]+]]:gr16alloc = ADD_rr [[T]], [[B1]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[LO]]
; MIR-NEXT:  $r1 = COPY [[HI]]
; MIR-NOT:   SETCC
; MIR-NOT:   SELECT_cg
define i32 @add_rr(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: add_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %s = add i32 %a, %b
  ret i32 %s
}


; MIR-LABEL: name: sub_rr
; MIR-DAG:   [[B1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw
; MIR-DAG:   [[B0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw
; MIR-DAG:   [[A1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw
; MIR-DAG:   [[A0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw
; MIR:       [[LO:%[0-9]+]]:gr16alloc = SUB_rr [[A0]], [[B0]], implicit-def $psw
; MIR-NEXT:  [[T:%[0-9]+]]:gr16alloc = SBC_r [[A1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[HI:%[0-9]+]]:gr16alloc = SUB_rr [[T]], [[B1]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[LO]]
; MIR-NEXT:  $r1 = COPY [[HI]]
; MIR-NOT:   SETCC
define i32 @sub_rr(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: sub_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    sub R3, R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sub_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    sub R3, R0
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %d = sub i32 %a, %b
  ret i32 %d
}

; --- константа: нулевые слова пропускаются вместе с их ADC

; MIR-LABEL: name: add_ri_lo
; MIR:       [[LO:%[0-9]+]]:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NEXT:  [[HI:%[0-9]+]]:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[LO]]
; MIR-NEXT:  $r1 = COPY [[HI]]
define i32 @add_ri_lo(i32 %a) nounwind {
; CHECK-LABEL: add_ri_lo:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_lo:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    rts PC
  %s = add i32 %a, 1
  ret i32 %s
}


; Младшее слово константы нулевое: ADD_ir только над старшим словом.
; MIR-LABEL: name: add_ri_hi
; MIR:       [[HI:%[0-9]+]]:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NOT:   ADC_r
; MIR-NOT:   ADD_rr
; MIR-LABEL: name: add_ri_both
define i32 @add_ri_hi(i32 %a) nounwind {
; CHECK-LABEL: add_ri_hi:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_hi:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    rts PC
  %s = add i32 %a, 65536
  ret i32 %s
}

define i32 @add_ri_both(i32 %a) nounwind {
; CHECK-LABEL: add_ri_both:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_both:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    rts PC
  %s = add i32 %a, 65537
  ret i32 %s
}

; «x − 1»: DAGCombiner канонизирует в «x + (−1)» — та же форма ADD32I.
define i32 @sub_ri(i32 %a) nounwind {
; CHECK-LABEL: sub_ri:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #-1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add #-1, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sub_ri:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #-1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add #-1, R1
; OPT-NEXT:    rts PC
  %s = sub i32 %a, 1
  ret i32 %s
}

; Константа на первом месте — коммутативность ADD.
define i32 @add_commc(i32 %a) nounwind {
; CHECK-LABEL: add_commc:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #5, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_commc:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    rts PC
  %s = add i32 5, %a
  ret i32 %s
}

; --- neg: «0 − x» — общая форма SUB32 (нули материализуются)
define i32 @neg(i32 %a) nounwind {
; CHECK-LABEL: neg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    sub R3, R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: neg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    sub R3, R0
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %s = sub i32 0, %a
  ret i32 %s
}

; --- логика i32 (пословно, E3.2) вместе с арифметикой
define i32 @logic_add(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: logic_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R4
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    xor R0, R1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    xor R4, R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: logic_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    xor R3, R0
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %x = and i32 %a, %b
  %y = or i32 %x, %b
  %z = xor i32 %y, %a
  %s = add i32 %z, %b
  ret i32 %s
}

; --- память: load i32, +1, store i32
define void @inc_g() nounwind {
; CHECK-LABEL: inc_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov @#g+2, R1
; CHECK-NEXT:    mov @#g, R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R1, @#g+2
; CHECK-NEXT:    mov R0, @#g
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: inc_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov @#g+2, R0
; OPT-NEXT:    mov @#g, R1
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R1, @#g
; OPT-NEXT:    mov R0, @#g+2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %v = load i32, ptr @g
  %s = add i32 %v, 1
  store i32 %s, ptr @g
  ret void
}

define i32 @ld_add(i32 %a) nounwind {
; CHECK-LABEL: ld_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov @#g+2, R1
; CHECK-NEXT:    mov @#g, R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mov @#g+2, R1
; OPT-NEXT:    mov @#g, R0
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %v = load i32, ptr @g
  %s = add i32 %v, %a
  ret i32 %s
}

; --- вызов: i32-аргументы словами в область исходящих, результат в R0/R1
define i32 @call_sum(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: call_sum:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R3, @R0
; CHECK-NEXT:    jsr PC, ext
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call_sum:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 24(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    jsr PC, ext
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %x = call i32 @ext(i32 %a, i32 %b)
  %s = add i32 %x, %a
  ret i32 %s
}

; --- цепочка (a + b) + c
define i32 @chain3(i32 %a, i32 %b, i32 %c) nounwind {
; CHECK-LABEL: chain3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov 24(SP), R2
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R4
; CHECK-NEXT:    mov 16(SP), R5
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: chain3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %s = add i32 %a, %b
  %r = add i32 %s, %c
  ret i32 %r
}

; --- a используется дважды: для (a + b) достаточно RMW, для (a − b)
; первого операнда нужна копия (двухадресность SUB)
define i32 @reuse_a(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: reuse_a:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov 20(SP), R4
; CHECK-NEXT:    mov 16(SP), R5
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    sub R5, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    add R5, R3
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    bis R3, R0
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: reuse_a:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    sub R5, R0
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    bis R3, R0
; OPT-NEXT:    bis R4, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %d = sub i32 %a, %b
  %s = add i32 %a, %b
  %r = or i32 %d, %s
  ret i32 %r
}

; --- от суммы нужна только младшая половина: старшая не вычисляется

; Старшая половина суммы не вычисляется вовсе.
; MIR-LABEL: name: lo_only
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NOT:   ADC_r
; MIR-NOT:   SETCC
define i16 @lo_only(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: lo_only:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: lo_only:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = add i32 %a, %b
  %t = trunc i32 %s to i16
  ret i16 %t
}

; --- давление на регистры: четыре цепочки i32 и сравнение i16 рядом
; (ADC читает C — планировщик не должен разрывать цепочки флаговыми командами)
@g2 = global i32 0


; Четыре цепочки (a+b, s+c, t−d, u+s) — каждая вплотную: младшее слово,
; перенос, старшее слово; слова s (результат первой цепочки) — операнды
; второй и четвёртой цепочек.
; MIR-LABEL: name: press
; MIR:       [[S0:%[0-9]+]]:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  [[S1:%[0-9]+]]:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR:       [[T0:%[0-9]+]]:gr16alloc = ADD_rr [[S0]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r [[S1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[T1:%[0-9]+]]:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR:       %{{[0-9]+}}:gr16alloc = SUB_rr [[T0]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r [[T1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, [[S0]], implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, [[S1]], implicit-def $psw
define void @press(i32 %a, i32 %b, i32 %c, i32 %d, i16 %n) nounwind {
; CHECK-LABEL: press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 52(SP), R5
; CHECK-NEXT:    mov 50(SP), R1
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R3
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R2
; CHECK-NEXT:    mov 34(SP), R4
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R4, R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R3
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    sub R1, R3
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R5, R1
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    mov R3, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB15_2
; CHECK-NEXT:    br .LBB15_1
; CHECK-NEXT:  .LBB15_1: ; %t0
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @#g2
; CHECK-NEXT:    mov R0, @#g2+2
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB15_2: ; %t1
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @#g2
; CHECK-NEXT:    mov R0, @#g2+2
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov R4, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    sub R5, R4
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R5
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB15_2
; OPT-NEXT:  ; %bb.1: ; %t1
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, @#g2
; OPT-NEXT:    mov R3, @#g2+2
; OPT-NEXT:    br .LBB15_3
; OPT-NEXT:  .LBB15_2: ; %t0
; OPT-NEXT:    mov R4, @#g2
; OPT-NEXT:    mov R5, @#g2+2
; OPT-NEXT:  .LBB15_3: ; %t0
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = add i32 %a, %b
  %t = add i32 %s, %c
  %u = sub i32 %t, %d
  %v = add i32 %u, %s
  %k = icmp eq i16 %n, 0
  br i1 %k, label %t0, label %t1

t0:
  store i32 %v, ptr @g2
  ret void

t1:
  store i32 %t, ptr @g2
  ret void
}


; --- cmp i32: ветвление (E3.4) ----------------------------------------------
; Сравнение i32 в условии ветви — ЦЕПОЧКА блоков «CMP слова; Bcc» (§7.4):
; старшее слово — знаковое условие, при равенстве — младшее с беззнаковым;
; в младшем слове одна ветвь, fallthrough — исход «все слова равны». Каждый
; блок — ОДИН псевдо-терминатор BRCC_* (анализируем: BranchRelaxation и
; раскладка блоков работают с ним как с обычной ветвью i16). Два входа в
; лоуэринг: «t» — следующий блок (построитель DAG инвертирует условие и
; меняет адресаты местами — вход через BRCOND) и «f» — следующий (условие
; прямое — DAGCombiner сворачивает brcond в BR_CC); код цепочки в обоих
; случаях строится по одним правилам: для слова i сначала ветвь «слово
; решает истину» (Tcc → адресат условия), затем «решает ложь» (Fcc).
; В -O0 хвостовая «br» на следующий блок остаётся, как у ветви i16; в -O2
; раскладка блоков переставляет цепочку и снимает её.
; Числа в asm — восьмеричные. Флаги CMP = «первый операнд − второй» (§1.3):
; в I-форме «cmp #imm, a; Bcc» условие Bcc относится к «imm vs a», т.е.
; свопнуто относительно «a vs imm» («bgt» = «a < imm», «bhi» = «a <u imm»).
@gc = global i16 0

; slt (t следующим: построитель инвертирует условие в ge и меняет адресаты
; местами — адресат ветви f): «cmp hi; bgt f | cmp hi; blt t |
; cmp lo; bcs t | → f».
; В MIR сразу после ISel: псевдо BRCCW2 раскрыт в 3 блока по одному BRCC_rr
; (363 = BGT_cg, 383 = BLT_cg, 357 = BCS_cg), без BRCCW и select-ромбов.
; MIR-LABEL: name: cmp_br_slt
; MIR-DAG:   [[BHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2,
; MIR-DAG:   [[AHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2,
; MIR:       BRCC_rr 378, [[AHI]], [[BHI]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 398, [[AHI]], [[BHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[F]]
; MIR-NOT:   BRCCW
; MIR-NOT:   SETCC
; MIR-NOT:   SELECT_cg
; После последнего прохода раскрытия — в каждом блоке пара «CMP; Bcc»
; вплотную (EXP); после третьей пары сравнений больше нет (ровно 3).
; EXP-LABEL: name: cmp_br_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_slt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_slt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB16_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB16_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_4
; CHECK-NEXT:    br .LBB16_5
; CHECK-NEXT:  .LBB16_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB16_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_slt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    ble .LBB16_2
; OPT-NEXT:  .LBB16_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB16_5
; OPT-NEXT:  .LBB16_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blt .LBB16_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcc .LBB16_1
; OPT-NEXT:  .LBB16_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB16_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i32 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; sgt (f следующим: прямое условие; «истина» — t):
;   «cmp hi; bgt t | cmp hi; blt f | cmp lo; bhi t | → f».
; EXP-LABEL: name: cmp_br_sgt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_sgt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_sgt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB17_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB17_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB17_5
; CHECK-NEXT:    br .LBB17_4
; CHECK-NEXT:  .LBB17_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB17_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_sgt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    ble .LBB17_2
; OPT-NEXT:  .LBB17_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB17_5
; OPT-NEXT:  .LBB17_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blt .LBB17_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bhi .LBB17_1
; OPT-NEXT:  .LBB17_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB17_5: ; %f
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp sgt i32 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; sle: исход «равны» — истина → fallthrough в t.
; EXP-LABEL: name: cmp_br_sle
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_sle(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_sle:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB18_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB18_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB18_4
; CHECK-NEXT:    br .LBB18_5
; CHECK-NEXT:  .LBB18_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB18_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_sle:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bge .LBB18_2
; OPT-NEXT:  .LBB18_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB18_5
; OPT-NEXT:  .LBB18_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bgt .LBB18_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB18_1
; OPT-NEXT:  .LBB18_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB18_5: ; %f
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp sle i32 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; sge (t следующим → инвертировано в lt, адресат ветви f):
;   «cmp hi; blt f | cmp hi; bgt t | cmp lo; bcs f | → t».
; EXP-LABEL: name: cmp_br_sge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_sge(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_sge:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB19_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB19_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_5
; CHECK-NEXT:    br .LBB19_4
; CHECK-NEXT:  .LBB19_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB19_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_sge:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bge .LBB19_2
; OPT-NEXT:  .LBB19_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB19_5
; OPT-NEXT:  .LBB19_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bgt .LBB19_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB19_1
; OPT-NEXT:  .LBB19_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB19_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp sge i32 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Беззнаковые: старшее слово — тоже беззнаковое условие (BCS/BHI).
; ult (t следующим → инвертировано в uge, адресат ветви f):
;   «cmp hi; bhi f | cmp hi; bcs t | cmp lo; bcs t | → f».
; EXP-LABEL: name: cmp_br_ult
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_ult(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_ult:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB20_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB20_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB20_4
; CHECK-NEXT:    br .LBB20_5
; CHECK-NEXT:  .LBB20_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB20_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_ult:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blos .LBB20_2
; OPT-NEXT:  .LBB20_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB20_5
; OPT-NEXT:  .LBB20_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB20_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcc .LBB20_1
; OPT-NEXT:  .LBB20_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB20_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; ugt (f следующим, прямое): «cmp hi; bhi t | cmp hi; bcs f |
; cmp lo; bhi t | → f».
; EXP-LABEL: name: cmp_br_ugt
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_ugt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_ugt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_5
; CHECK-NEXT:    br .LBB21_4
; CHECK-NEXT:  .LBB21_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB21_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_ugt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blos .LBB21_2
; OPT-NEXT:  .LBB21_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB21_5
; OPT-NEXT:  .LBB21_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB21_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bhi .LBB21_1
; OPT-NEXT:  .LBB21_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB21_5: ; %f
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ugt i32 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; ule (f следующим): исход «равны» — истина → fallthrough в t.
; EXP-LABEL: name: cmp_br_ule
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_ule(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_ule:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB22_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB22_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB22_4
; CHECK-NEXT:    br .LBB22_5
; CHECK-NEXT:  .LBB22_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB22_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_ule:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB22_2
; OPT-NEXT:  .LBB22_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB22_5
; OPT-NEXT:  .LBB22_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB22_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB22_1
; OPT-NEXT:  .LBB22_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB22_5: ; %f
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ule i32 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; uge (t следующим → инвертировано в ult, адресат ветви f).
; EXP-LABEL: name: cmp_br_uge
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_uge(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_uge:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB23_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB23_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB23_5
; CHECK-NEXT:    br .LBB23_4
; CHECK-NEXT:  .LBB23_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB23_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_uge:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB23_2
; OPT-NEXT:  .LBB23_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB23_5
; OPT-NEXT:  .LBB23_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB23_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB23_1
; OPT-NEXT:  .LBB23_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB23_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp uge i32 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Равенство: только BNE на каждое слово, исход «равны» — истина (t).
; MIR-LABEL: name: cmp_br_eq
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; EXP-LABEL: name: cmp_br_eq
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_eq(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_eq:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB24_4
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB24_4
; CHECK-NEXT:    br .LBB24_3
; CHECK-NEXT:  .LBB24_3: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB24_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_eq:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bne .LBB24_2
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    beq .LBB24_3
; OPT-NEXT:  .LBB24_2: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB24_4
; OPT-NEXT:  .LBB24_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB24_4: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp eq i32 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; ne (f следующим): «bne t» на каждое слово, исход «равны» — ложь → f.
; EXP-LABEL: name: cmp_br_ne
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_ne(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_ne:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB25_4
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB25_4
; CHECK-NEXT:    br .LBB25_3
; CHECK-NEXT:  .LBB25_3: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB25_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_ne:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bne .LBB25_2
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    beq .LBB25_3
; OPT-NEXT:  .LBB25_2: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB25_4
; OPT-NEXT:  .LBB25_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB25_4: ; %f
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ne i32 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; --- cmp i32 с константой: границы слов ------------------------------------
; Вторая операнда — константа (псевдо BRCCW2I): нулевое слово — «TST»
; (BRCC_r), ненулевое — «cmp #imm» (BRCC_ir, константа — источник).
; Построитель DAG канонизирует «x < C» → «x <= C−1» и «x > C» → «x >= C+1»:
; «sgt 65536» приходит как «sge 65537» (слова 1 и 1), «ult 65535» — как
; «ule 65534» (слова −2 и 0). В I-форме условие Bcc свопнуто (см. шапку
; секции): «cmp #1, hi; bgt» = «hi < 1».
; «sgt 65536», t — следующий → построитель инвертирует: «slt 65537», адресат f:
;   «cmp #1, hi; bgt f | cmp #1, hi; blt t | cmp #1, lo; bhi f | → t».
; MIR-LABEL: name: cmp_br_imm_sgt
; MIR:       BRCC_ir 378, 1, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 398, 1, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 380, 1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[T]]
; EXP-LABEL: name: cmp_br_imm_sgt
; EXP:       CMP_ir 1,
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
define void @cmp_br_imm_sgt(i32 %a) nounwind {
; CHECK-LABEL: cmp_br_imm_sgt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bgt .LBB26_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    blt .LBB26_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bhi .LBB26_5
; CHECK-NEXT:    br .LBB26_4
; CHECK-NEXT:  .LBB26_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB26_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_imm_sgt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    ble .LBB26_2
; OPT-NEXT:  .LBB26_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB26_2: ; %entry
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    blt .LBB26_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bhi .LBB26_1
; OPT-NEXT:  .LBB26_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp sgt i32 %a, 65536
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Нулевое слово — TST: «ult 65535» → «ule 65534» = {−2, 0}.
; MIR-LABEL: name: cmp_br_imm_ule
; MIR:       BRCC_r 380, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 372, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 372, -2, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[T]]
; EXP-LABEL: name: cmp_br_imm_ule
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_ir -2,
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
define void @cmp_br_imm_ule(i32 %a) nounwind {
; CHECK-LABEL: cmp_br_imm_ule:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB27_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB27_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-2, R0
; CHECK-NEXT:    bcs .LBB27_5
; CHECK-NEXT:    br .LBB27_4
; CHECK-NEXT:  .LBB27_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB27_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_imm_ule:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    blos .LBB27_2
; OPT-NEXT:  .LBB27_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB27_2: ; %entry
; OPT-NEXT:    tst R1
; OPT-NEXT:    bcs .LBB27_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp #-2, R0
; OPT-NEXT:    bcs .LBB27_1
; OPT-NEXT:  .LBB27_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ult i32 %a, 65535
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Оба слова ненулевые. DAGCombiner свёл «sle 0x7FFFFFFE» (ложь только при
; x = MAX) к «ne 0x7FFFFFFF» = {−1, 077777}: по «bne t» на каждое слово,
; обе константы — «cmp #imm» (BRCC_ir). («sle 0x7FFFFFFF» он свернул бы
; целиком в константу — поэтому MAX−1.)
; MIR-LABEL: name: cmp_br_imm_sle
; MIR:       BRCC_ir 402, 32767, [[AHI:%[0-9]+]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 402, -1, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC
; EXP-LABEL: name: cmp_br_imm_sle
; EXP-NOT:   TST_r
; EXP-NOT:   CMP_rr
; EXP:       CMP_ir 32767,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_imm_sle(i32 %a) nounwind {
; CHECK-LABEL: cmp_br_imm_sle:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #77777, R0
; CHECK-NEXT:    bne .LBB28_4
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB28_4
; CHECK-NEXT:    br .LBB28_3
; CHECK-NEXT:  .LBB28_3: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB28_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_imm_sle:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #77777, R1
; OPT-NEXT:    bne .LBB28_2
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    beq .LBB28_3
; OPT-NEXT:  .LBB28_2: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB28_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp sle i32 %a, 2147483646
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; 0x80000000 = {0, −32768(10) = −0100000}: младшее слово — TST.
; MIR-LABEL: name: cmp_br_imm_eq
; MIR:       BRCC_ir 402, -32768, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 402, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC
; EXP-LABEL: name: cmp_br_imm_eq
; EXP-NOT:   CMP_rr
; EXP:       CMP_ir -32768,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_imm_eq(i32 %a) nounwind {
; CHECK-LABEL: cmp_br_imm_eq:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-100000, R0
; CHECK-NEXT:    bne .LBB29_4
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB29_4
; CHECK-NEXT:    br .LBB29_3
; CHECK-NEXT:  .LBB29_3: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB29_4: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_imm_eq:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #-100000, R1
; OPT-NEXT:    bne .LBB29_2
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB29_3
; OPT-NEXT:  .LBB29_2: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB29_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp eq i32 %a, -2147483648
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Константа на первом месте: лоуэринг меняет операнды местами
; (getSetCCSwappedOperands) и уходит в I-форму: 0x12345678 = {053171, 011064}
; (восьмеричные слова hi и lo). t — следующий → построитель инвертирует:
; «lt 0x12345679» с адресатом f: «cmp #4660, hi; bgt f | cmp #4660, hi;
; blt t | cmp #22137, lo; bhi f | → t».
; MIR-LABEL: name: cmp_br_imm_swapped
; MIR:       BRCC_ir 378, 4660, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 398, 4660, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 380, 22137, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[T]]
; EXP-LABEL: name: cmp_br_imm_swapped
; EXP-NOT:   TST_r
; EXP-NOT:   CMP_rr
; EXP:       CMP_ir 4660,
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_ir 4660,
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_ir 22137,
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_imm_swapped(i32 %a) nounwind {
; CHECK-LABEL: cmp_br_imm_swapped:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #11064, R0
; CHECK-NEXT:    bgt .LBB30_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #11064, R0
; CHECK-NEXT:    blt .LBB30_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #53171, R0
; CHECK-NEXT:    bhi .LBB30_5
; CHECK-NEXT:    br .LBB30_4
; CHECK-NEXT:  .LBB30_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB30_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_imm_swapped:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #11064, R1
; OPT-NEXT:    ble .LBB30_2
; OPT-NEXT:  .LBB30_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB30_2: ; %entry
; OPT-NEXT:    cmp #11064, R1
; OPT-NEXT:    blt .LBB30_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp #53171, R0
; OPT-NEXT:    bhi .LBB30_1
; OPT-NEXT:  .LBB30_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i32 305419896, %a
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; --- свёртки против нуля: знаковое условие живёт в старшем слове ------------
; Те же формы, что у select по icmp i32 (генерик IntegerExpandSetCCOperands):
; «slt x, 0» построитель подаёт как «le x, −1», инверсия даёт «gt x, −1» →
; «cmp #-1, hi; blt», без цепочки; младшее слово даже не читается.
; MIR-LABEL: name: cmp_br_vs0_slt
; MIR:       MOV_rm 6, %fixed-stack.0, 0,
; MIR-NEXT:  BRCC_ir 398, -1,
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC
; EXP-LABEL: name: cmp_br_vs0_slt
; EXP:       CMP_ir -1,
; EXP-NEXT:  BLT_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP_rr
define void @cmp_br_vs0_slt(i32 %x) nounwind {
; CHECK-LABEL: cmp_br_vs0_slt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB31_2
; CHECK-NEXT:    br .LBB31_1
; CHECK-NEXT:  .LBB31_1: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB31_2: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_vs0_slt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    bge .LBB31_2
; OPT-NEXT:  ; %bb.1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB31_2: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i32 %x, 0
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; «ne x, 0» — OR всех слов против нуля: «bis lo,hi; tst; beq».
; MIR-LABEL: name: cmp_br_vs0_ne
; MIR:       %{{[0-9]+}}:gr16alloc = BIS_rr
; MIR-NEXT:  BRCC_r 374, killed %{{[0-9]+}}, %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC_rr
; EXP-LABEL: name: cmp_br_vs0_ne
; EXP:       BIS_rr
; EXP-NEXT:  TST_r
; EXP-NEXT:  BEQ_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_br_vs0_ne(i32 %x) nounwind {
; CHECK-LABEL: cmp_br_vs0_ne:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB32_2
; CHECK-NEXT:    br .LBB32_1
; CHECK-NEXT:  .LBB32_1: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB32_2: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_vs0_ne:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB32_2
; OPT-NEXT:  ; %bb.1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB32_2: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ne i32 %x, 0
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; --- PHI в адресате: предками становятся блоки цепочки ----------------------
; Машинная PHI в адресате имеет вход из %entry; после вставки вход
; (Val, %entry) заменяется по одному входу (Val, блок) на каждый блок
; ЦЕПОЧКИ, ведущий в адресат (removeSuccessor в этой версии LLVM PHI не
; трогает — входы чинит инсёртер). PHIElimination ставит копии ПЕРЕД
; терминатором предка, т.е. перед сравнением (инвариант фикса E2.5).
;
; PHI на «истинном» ребре (t — не следующий блок, условие прямое «ult»):
;   «cmp hi; bcs t | cmp hi; bhi o | cmp lo; bcs t | → o»;
; в t ведут 1-й и 3-й блоки цепочки: PHI = (10, 1-й), (10, 3-й), (20, o).
; MIR-LABEL: name: cmp_br_phi
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOV_ir 10,
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[O:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[O]]
; MIR:       %{{[0-9]+}}:gr16alloc = PHI [[V]], %bb.3, %{{[0-9]+}}, [[O]], [[V]], %bb.5
; MIR-NEXT:  $r0 = COPY
; EXP-LABEL: name: cmp_br_phi
; EXP:       MOV_ir 10,
; EXP-NEXT:  MOV_mr {{.*}} :: (store (s16) into %stack.{{[0-9]+}})
; EXP:       MOV_mr {{.*}} :: (store (s16) into [[S:%stack.[0-9]+]])
; EXP-NEXT:  CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       MOV_mr {{.*}} :: (store (s16) into [[S]])
; EXP-NEXT:  CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP:       MOV_ir 20,
; EXP-NEXT:  MOV_mr {{.*}} :: (store (s16) into [[S]])
; EXP-NEXT:  BR_cg %bb.
define i16 @cmp_br_phi(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_phi:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #12, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB33_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB33_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB33_5
; CHECK-NEXT:    br .LBB33_4
; CHECK-NEXT:  .LBB33_4: ; %o
; CHECK-NEXT:    mov #24, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB33_5
; CHECK-NEXT:  .LBB33_5: ; %t
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_phi:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov #12, R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB33_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bhi .LBB33_3
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB33_4
; OPT-NEXT:  .LBB33_3: ; %o
; OPT-NEXT:    mov #24, R0
; OPT-NEXT:  .LBB33_4: ; %t
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %t, label %o
o:
  br label %t
t:
  %p = phi i16 [ 10, %entry ], [ 20, %o ]
  ret i16 %p
}

; PHI на «ложном» ребре (истинный адресат o — следующий блок, поэтому
; построитель инвертирует «ult» в «uge» с адресатом f):
;   «cmp hi; bhi f | cmp hi; bcs o | cmp lo; bcs o | → f»;
; в f ведут 1-й и 3-й блоки цепочки: PHI = (20, 1-й), (20, 3-й), (21, o).
; MIR-LABEL: name: cmp_br_phi_fall
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOV_ir 20,
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[O:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[O]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[F]]
; MIR:       %{{[0-9]+}}:gr16alloc = PHI [[V]], %bb.3, %{{[0-9]+}}, [[O]], [[V]], %bb.5
; MIR-NEXT:  $r0 = COPY
; EXP-LABEL: name: cmp_br_phi_fall
; EXP:       MOV_ir 20,
; EXP-NEXT:  MOV_mr {{.*}} :: (store (s16) into %stack.{{[0-9]+}})
; EXP:       MOV_mr {{.*}} :: (store (s16) into [[S:%stack.[0-9]+]])
; EXP-NEXT:  CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       MOV_mr {{.*}} :: (store (s16) into [[S]])
; EXP-NEXT:  CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP:       MOV_ir 21,
; EXP-NEXT:  MOV_mr {{.*}} :: (store (s16) into [[S]])
; EXP-NEXT:  BR_cg %bb.
define i16 @cmp_br_phi_fall(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_phi_fall:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #24, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB34_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB34_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB34_4
; CHECK-NEXT:    br .LBB34_5
; CHECK-NEXT:  .LBB34_4: ; %o
; CHECK-NEXT:    mov #25, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB34_5
; CHECK-NEXT:  .LBB34_5: ; %f
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_phi_fall:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov #24, R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bhi .LBB34_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB34_3
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB34_4
; OPT-NEXT:  .LBB34_3: ; %o
; OPT-NEXT:    mov #25, R0
; OPT-NEXT:  .LBB34_4: ; %f
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %o, label %f
o:
  br label %f
f:
  %q = phi i16 [ 20, %entry ], [ 21, %o ]
  ret i16 %q
}

; --- дальняя ветвь: BranchRelaxation «B!cc; JMP» ----------------------------
; Адресат «истина» за 70 volatile-стиорами (~6 байт каждый) — переход из
; 1-го и 3-го блоков цепочки не влезает в ±256 байт; проход ставит
; инвертированное условие на следующий блок цепочки и «jmp»-заглушку
; (отдельный блок) на дальний адресат. Ближняя «bgt → p» остаётся.
; slt: «cmp hi; blt t» → «bge .next; jmp t» | «cmp hi; bgt p» |
;      «cmp lo; bcs t» → «bcc p; jmp t».
; EXP-LABEL: name: cmp_br_far
; EXP:       CMP_rr
; EXP-NEXT:  BGE_cg %bb.
; EXP:       JMP_cg [[T:%bb.[0-9]+]]
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg [[P:%bb.[0-9]+]]
; EXP:       CMP_rr
; EXP-NEXT:  BCC_cg [[P]]
; EXP:       JMP_cg [[T]]
; EXP-NOT:   B{{[A-Z]+}}_cg [[T]]
define void @cmp_br_far(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_far:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bge .LBB35_2
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    jmp .LBB35_5
; CHECK-NEXT:  .LBB35_2: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB35_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB35_4
; CHECK-NEXT:  ; %bb.8: ; %entry
; CHECK-NEXT:    jmp .LBB35_5
; CHECK-NEXT:  .LBB35_4: ; %p
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB35_5: ; %t
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_far:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bge .LBB35_2
; OPT-NEXT:  .LBB35_1: ; %t
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  ; %bb.6: ; %t
; OPT-NEXT:    jmp .LBB35_5
; OPT-NEXT:  .LBB35_2: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bgt .LBB35_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB35_1
; OPT-NEXT:  .LBB35_4: ; %p
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB35_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i32 %a, %b
  br i1 %c, label %t, label %p
p:
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  store volatile i16 1, ptr @gc
  ret void
t:
  store volatile i16 2, ptr @gc
  ret void
}

; --- бит переполнения llvm.uadd.with.overflow: «(a + b) <u a» ---------------
; Генерик строит флаг как setcc ult i32 (сумма, a) — та же цепочка; условие
; инвертировано построителем через «setcc (флаг), 1, ne»: «uge» с адресатом
; f («cmp hi; bhi f | cmp hi; bcs t | cmp lo; bcs t | → f»). Сумма — цепочка
; ADD/ADC/ADD шага E3.3 (на -O0 fastRA спиллит её промежуточные слова).
; EXP-LABEL: name: br_uaddov
; EXP-COUNT-3: {{ADD_rr|ADC_r}}
; EXP-NOT:   ADD_rr
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
declare { i32, i1 } @llvm.uadd.with.overflow.i32(i32, i32)
define void @br_uaddov(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: br_uaddov:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB36_5
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB36_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB36_4
; CHECK-NEXT:    br .LBB36_5
; CHECK-NEXT:  .LBB36_4: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB36_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: br_uaddov:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blos .LBB36_2
; OPT-NEXT:  .LBB36_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB36_5
; OPT-NEXT:  .LBB36_2: ; %entry
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcs .LBB36_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcc .LBB36_1
; OPT-NEXT:  .LBB36_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB36_5: ; %t
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 1
  br i1 %v, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; --- обратное ребро: адресат «истина» — заголовок цикла ---------------------
; EXP-LABEL: name: cmp_br_loop
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
define void @cmp_br_loop(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_br_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB37_1
; CHECK-NEXT:  .LBB37_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.2: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB37_1 Depth=1
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB37_1
; CHECK-NEXT:  ; %bb.3: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB37_1 Depth=1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB37_1
; CHECK-NEXT:    br .LBB37_4
; CHECK-NEXT:  .LBB37_4: ; %f
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_br_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:  .LBB37_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    mov R3, R4
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    adc R2
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bne .LBB37_1
; OPT-NEXT:  ; %bb.2: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB37_1 Depth=1
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bne .LBB37_1
; OPT-NEXT:  ; %bb.3: ; %f
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop
loop:
  %n = phi i32 [ %a, %entry ], [ %s, %loop ]
  %c = icmp ne i32 %n, %b
  %s = add i32 %n, 1
  br i1 %c, label %loop, label %f
f:
  ret void
}


; --- cmp i32: ЗНАЧЕНИЕ сравнения (E3.5) --------------------------------------
; Значение сравнения i32 (zext/sext, select, i1-аргумент и i1-возврат, бит
; переполнения, булевы операции над сравнениями) — та же ЦЕПОЧКА блоков
; «CMP слова; Bcc», что и для ветвления (E3.4), но адресаты цепочки — плечи
; ромба, как у select i16 (E2.5):
;   thisMBB: [селект-псевдо SELCCW*]  → цепочка → блок исхода «все слова
;   равны» (fallthrough) → merge (PHI значения, хвост блока) → другое плечо
;   («br merge»). Каждый блок цепочки — ОДИН псевдо-терминатор BRCC_*;
; в -O2 раскладка блоков переставляет цепочку; материализация значений —
; генерические проходы (константы «mov #1 / mov #0» стоят перед
; сравнением, в плечо попадает копия «mov R3, R0; br merge»). Инверсии
; построителя DAG здесь нет (ветви нет): для слова i сначала «слово решает
; истину» (Tcc →
; плечо T), затем «решает ложь» (Fcc → плечо F).
; Лоуэринг (узел SELECT_CC_WIDE — «select_cc» с пословным сравнением):
;   * zext i1 → i16: результат SETCC в DAG — i1; типовая легализация продвигает
;     его в копию SETCC' и обрастает генерической маской «and x, 1» (промоция
;     ZERO_EXTEND). Копия заменяется узлом «select_cc(1, 0)», а хук
;     computeKnownBitsForTargetNode объявляет узел значением 0/1 — DAGCombiner
;     снимает маску (в MIR нет BIC);
;   * sext i1 → i16: DAGCombiner сворачивает «sext (setcc)» в
;     «select_cc(−1, 0)» ещё ДО типовой легализации — тот же узел;
;   * select по icmp i32 (плечи i16) — DAGCombiner сворачивает «select
;     (setcc)» в SELECT_CC, перехват на расширении операндов — тот же узел;
;   * результат i32/i64 (select/sext → i32/i64) — ReplaceNodeResults(SELECT):
;     ОДНА цепочка и PHI на каждое слово (формы SELCCW*M2/M4), а не по
;     селект-ромбу на слово;
;   * i1-аргумент вызова и i1-возврат — само значение 0/1 (промоция по
;     соглашению о вызове, без маски); store i1 — байтовая запись (E3.6).
; Сравнения «slt/ge 0» и «gt/le −1» сворачиваются до старшего слова («slt 0»
; → «tst hi; blt»), «eq/ne 0» — OR слов («bis lo, hi; tst; bne»): тогда
; обычный ромб select i16 (E2.5), без цепочки. DAGCombiner канонизует
; условия с константами («ult 65535» → «ule 65534», «0x12345678 < a» →
; беззнаковое «ugt»), а его свёртки «значение сравнения через сдвиг»
; («(x < 0) ? A : 0 → and (srl x, bw−1), A» — у нас libcall сдвига)
; запрещены хуком shouldAvoidTransformToShift (канон MSP430). Числа в
; asm — восьмеричные. Флаги CMP = «первый операнд − второй» (§1.3); в
; I-форме «cmp #imm, a; Bcc» условие относится к «imm vs a».
declare void @sink1(i1)
declare void @sink32(i32)

; zext → i16: 0/1, все десять условий. slt: «cmp hi; blt T | cmp hi; bgt F |
; cmp lo; bcs T | → F». В MIR сразу после ISel: цепочка из трёх BRCC_rr
; (383 = BLT_cg, 363 = BGT_cg, 357 = BCS_cg), в merge — PHI значения, плечи —
; материализованные константы (плечо с явной ветвью переносит своё значение
; копией в свежий vreg — см. emitWideSelectChain); без SELCCW, без
; select-ромбов i16 и без BIC.
; MIR-LABEL: name: cmp_val_z_slt
; MIR-DAG:   [[BHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw
; MIR-DAG:   [[AHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw
; MIR-DAG:   [[ONE:%[0-9]+]]:gr16alloc = MOV_ir 1
; MIR-DAG:   [[ZERO:%[0-9]+]]:gr16alloc = MOV_ir 0
; MIR:       BRCC_rr 398, [[AHI]], [[BHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 378, [[AHI]], [[BHI]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[DST:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], [[ZERO]], [[F]]
; MIR-NEXT:  $r0 = COPY [[DST]]
; MIR-NEXT:  RET
; MIR:       [[TC:%[0-9]+]]:gr16alloc = COPY [[ONE]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELCCW
; MIR-NOT:   SELECT_cg
; После последнего прохода раскрытия — в каждом блоке цепочки пара «CMP; Bcc»
; вплотную (EXP); сравнений ровно три; плечо с явной ветвью («br merge») —
; после merge.
; EXP-LABEL: name: cmp_val_z_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_slt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB38_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB38_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_6
; CHECK-NEXT:  .LBB38_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB38_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB38_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB38_5
;
; OPT-LABEL: cmp_val_z_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bge .LBB38_2
; OPT-NEXT:  .LBB38_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB38_4
; OPT-NEXT:  .LBB38_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bgt .LBB38_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB38_1
; OPT-NEXT:  .LBB38_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sgt: «cmp hi; bgt T | cmp hi; blt F | cmp lo; bhi T | → F».
; EXP-LABEL: name: cmp_val_z_sgt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_sgt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_sgt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB39_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB39_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB39_6
; CHECK-NEXT:  .LBB39_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB39_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB39_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB39_5
;
; OPT-LABEL: cmp_val_z_sgt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    ble .LBB39_2
; OPT-NEXT:  .LBB39_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB39_4
; OPT-NEXT:  .LBB39_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blt .LBB39_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB39_1
; OPT-NEXT:  .LBB39_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp sgt i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sle: «cmp hi; blt T | cmp hi; bgt F | cmp lo; bhi F | → T».
; EXP-LABEL: name: cmp_val_z_sle
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_sle(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_sle:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB40_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB40_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB40_6
; CHECK-NEXT:  .LBB40_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB40_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB40_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB40_5
;
; OPT-LABEL: cmp_val_z_sle:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    blt .LBB40_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB40_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    blos .LBB40_4
; OPT-NEXT:  .LBB40_3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB40_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp sle i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sge: «cmp hi; bgt T | cmp hi; blt F | cmp lo; bcs F | → T».
; EXP-LABEL: name: cmp_val_z_sge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_sge(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_sge:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB41_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB41_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB41_6
; CHECK-NEXT:  .LBB41_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB41_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB41_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB41_5
;
; OPT-LABEL: cmp_val_z_sge:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB41_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    blt .LBB41_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcc .LBB41_4
; OPT-NEXT:  .LBB41_3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB41_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp sge i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ult: «cmp hi; bcs T | cmp hi; bhi F | cmp lo; bcs T | → F».
; EXP-LABEL: name: cmp_val_z_ult
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_ult(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_ult:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB42_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB42_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB42_6
; CHECK-NEXT:  .LBB42_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB42_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB42_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB42_5
;
; OPT-LABEL: cmp_val_z_ult:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcc .LBB42_2
; OPT-NEXT:  .LBB42_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB42_4
; OPT-NEXT:  .LBB42_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bhi .LBB42_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB42_1
; OPT-NEXT:  .LBB42_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ult i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ugt: «cmp hi; bhi T | cmp hi; bcs F | cmp lo; bhi T | → F».
; EXP-LABEL: name: cmp_val_z_ugt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_ugt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_ugt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB43_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB43_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB43_6
; CHECK-NEXT:  .LBB43_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB43_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB43_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB43_5
;
; OPT-LABEL: cmp_val_z_ugt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blos .LBB43_2
; OPT-NEXT:  .LBB43_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB43_4
; OPT-NEXT:  .LBB43_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB43_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB43_1
; OPT-NEXT:  .LBB43_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ugt i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ule: «cmp hi; bcs T | cmp hi; bhi F | cmp lo; bhi F | → T».
; EXP-LABEL: name: cmp_val_z_ule
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_ule(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_ule:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB44_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB44_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB44_6
; CHECK-NEXT:  .LBB44_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB44_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB44_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB44_5
;
; OPT-LABEL: cmp_val_z_ule:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB44_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB44_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    blos .LBB44_4
; OPT-NEXT:  .LBB44_3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB44_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ule i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; uge: «cmp hi; bhi T | cmp hi; bcs F | cmp lo; bcs F | → T».
; EXP-LABEL: name: cmp_val_z_uge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_uge(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_uge:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB45_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB45_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB45_6
; CHECK-NEXT:  .LBB45_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB45_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB45_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB45_5
;
; OPT-LABEL: cmp_val_z_uge:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB45_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB45_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcc .LBB45_4
; OPT-NEXT:  .LBB45_3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB45_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp uge i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; eq: «cmp hi; bne F | cmp lo; bne F | → T».
; EXP-LABEL: name: cmp_val_z_eq
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_eq(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_eq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB46_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB46_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB46_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB46_5:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB46_4
;
; OPT-LABEL: cmp_val_z_eq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bne .LBB46_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bne .LBB46_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:  .LBB46_3:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ne: «cmp hi; bne T | cmp lo; bne T | → F».
; EXP-LABEL: name: cmp_val_z_ne
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_ne(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z_ne:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB47_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB47_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB47_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB47_5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_4
;
; OPT-LABEL: cmp_val_z_ne:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bne .LBB47_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bne .LBB47_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:  .LBB47_3:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sext → i16: −1/0. Та же цепочка, плечи — «mov #-1» и «mov #0».
; MIR-LABEL: name: cmp_val_s_slt
; MIR-DAG:   [[BHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw
; MIR-DAG:   [[AHI:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw
; MIR-DAG:   [[NEG:%[0-9]+]]:gr16alloc = MOV_ir -1
; MIR-DAG:   [[ZERO:%[0-9]+]]:gr16alloc = MOV_ir 0
; MIR:       BRCC_rr 398, [[AHI]], [[BHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 378, [[AHI]], [[BHI]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[DST:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], [[ZERO]], [[F]]
; MIR-NEXT:  $r0 = COPY [[DST]]
; MIR-NEXT:  RET
; MIR:       %{{[0-9]+}}:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp_val_s_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_s_slt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_s_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB48_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB48_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB48_6
; CHECK-NEXT:  .LBB48_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB48_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB48_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB48_5
;
; OPT-LABEL: cmp_val_s_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #-1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bge .LBB48_2
; OPT-NEXT:  .LBB48_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB48_4
; OPT-NEXT:  .LBB48_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bgt .LBB48_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB48_1
; OPT-NEXT:  .LBB48_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %s = sext i1 %c to i16
  ret i16 %s
}

; EXP-LABEL: name: cmp_val_s_uge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_s_uge(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_s_uge:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB49_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB49_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB49_6
; CHECK-NEXT:  .LBB49_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB49_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB49_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB49_5
;
; OPT-LABEL: cmp_val_s_uge:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #-1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB49_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB49_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcc .LBB49_4
; OPT-NEXT:  .LBB49_3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB49_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp uge i32 %a, %b
  %s = sext i1 %c to i16
  ret i16 %s
}

; EXP-LABEL: name: cmp_val_s_ne
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_s_ne(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_s_ne:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB50_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB50_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB50_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB50_5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB50_4
;
; OPT-LABEL: cmp_val_s_ne:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #-1, R0
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bne .LBB50_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bne .LBB50_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:  .LBB50_3:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i32 %a, %b
  %s = sext i1 %c to i16
  ret i16 %s
}

; --- значение шире слова: одна цепочка, слова результата — PHI -----------

; zext → i32: {0/1, 0} — младшее слово даёт ромб, старшее — нуль.
; EXP-LABEL: name: cmp_val_z32_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp_val_z32_slt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z32_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB51_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB51_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB51_6
; CHECK-NEXT:  .LBB51_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB51_5:
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB51_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB51_5
;
; OPT-LABEL: cmp_val_z32_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    blt .LBB51_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB51_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB51_4
; OPT-NEXT:  .LBB51_3:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB51_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %z = zext i1 %c to i32
  ret i32 %z
}

; sext → i32: {−1/0, −1/0} — ОДНА цепочка и два PHI (форма M2: по слову на
; результат), плечи — «mov #-1» ×2 и «mov #0» ×2. ult: «cmp hi; bcs T |
; cmp hi; bhi F | cmp lo; bcs T | → F».
; MIR-LABEL: name: cmp_val_s32_ult
; MIR-DAG:   [[NEG:%[0-9]+]]:gr16alloc = MOV_ir -1
; MIR-DAG:   [[ZERO:%[0-9]+]]:gr16alloc = MOV_ir 0
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[DLO:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], [[ZERO]], [[F]]
; MIR-NEXT:  [[DHI:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], [[ZERO]], [[F]]
; MIR-NEXT:  $r0 = COPY [[DLO]]
; MIR-NEXT:  $r1 = COPY [[DHI]]
; MIR-NEXT:  RET
; MIR:       [[TC:%[0-9]+]]:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp_val_s32_ult
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp_val_s32_ult(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_s32_ult:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB52_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB52_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB52_6
; CHECK-NEXT:  .LBB52_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB52_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB52_6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB52_5
;
; OPT-LABEL: cmp_val_s32_ult:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #-1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcc .LBB52_2
; OPT-NEXT:  .LBB52_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB52_4
; OPT-NEXT:  .LBB52_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bhi .LBB52_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB52_1
; OPT-NEXT:  .LBB52_4:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %c = icmp ult i32 %a, %b
  %s = sext i1 %c to i32
  ret i32 %s
}

; zext → i64: {0/1, 0, 0, 0}.
; EXP-LABEL: name: cmp_val_z64_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i64 @cmp_val_z64_slt(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_z64_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB53_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB53_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB53_6
; CHECK-NEXT:  .LBB53_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB53_5:
; CHECK-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB53_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB53_5
;
; OPT-LABEL: cmp_val_z64_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R5
; OPT-NEXT:    mov 6(SP), R4
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    blt .LBB53_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB53_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB53_4
; OPT-NEXT:  .LBB53_3:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB53_4:
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %z = zext i1 %c to i64
  ret i64 %z
}

; --- с константой: границы слов ---------------------------------------------
; Вторая операнда — константа (псевдо SELCCW2I): нулевое слово — «tst»
; (BRCC_r), ненулевое — «cmp #imm» (BRCC_ir, константа — источник, условие
; свопнуто). «sgt 65536» (слова 0 и 1):
; «cmp #1, hi; blt T | cmp #1, hi; bgt F | tst lo; bhi T | → F».
; EXP-LABEL: name: cmp_val_z_imm_sgt
; EXP-NOT:   CMP_rr
; EXP-NOT:   CMP_ir -1
; EXP:       CMP_ir 1,
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BGT_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_imm_sgt(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_imm_sgt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    blt .LBB54_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bgt .LBB54_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB54_6
; CHECK-NEXT:  .LBB54_4:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB54_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB54_6:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB54_5
;
; OPT-LABEL: cmp_val_z_imm_sgt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    cmp #1, R3
; OPT-NEXT:    bge .LBB54_2
; OPT-NEXT:  .LBB54_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB54_4
; OPT-NEXT:  .LBB54_2:
; OPT-NEXT:    cmp #1, R3
; OPT-NEXT:    bgt .LBB54_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    tst R2
; OPT-NEXT:    bhi .LBB54_1
; OPT-NEXT:  .LBB54_4:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp sgt i32 %a, 65536
  %z = zext i1 %c to i16
  ret i16 %z
}

; «ult 65535» приходит как «ule 65534» (слова −2 и 0); младшее слово —
; «lo <=u −2» = «lo <u −1»: «tst hi; bcs T | tst hi; bhi F | cmp #-1, lo;
; bhi T | → F».
; EXP-LABEL: name: cmp_val_z_imm_ule
; EXP-NOT:   CMP_rr
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_imm_ule(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_imm_ule:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB55_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB55_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bhi .LBB55_6
; CHECK-NEXT:  .LBB55_4:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB55_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB55_6:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB55_5
;
; OPT-LABEL: cmp_val_z_imm_ule:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcc .LBB55_2
; OPT-NEXT:  .LBB55_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB55_4
; OPT-NEXT:  .LBB55_2:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bhi .LBB55_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp #-1, R2
; OPT-NEXT:    bhi .LBB55_1
; OPT-NEXT:  .LBB55_4:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ult i32 %a, 65535
  %z = zext i1 %c to i16
  ret i16 %z
}

; «eq −1» (оба слова ненулевые): «cmp #-1, hi; bne F | cmp #-1, lo; bne F |
; → T».
; EXP-LABEL: name: cmp_val_z_imm_eq
; EXP-NOT:   CMP_rr
; EXP-NOT:   TST_r
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_imm_eq(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_imm_eq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB56_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB56_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB56_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB56_5:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB56_4
;
; OPT-LABEL: cmp_val_z_imm_eq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    cmp #-1, R3
; OPT-NEXT:    bne .LBB56_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp #-1, R1
; OPT-NEXT:    bne .LBB56_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB56_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i32 %a, -1
  %z = zext i1 %c to i16
  ret i16 %z
}

; константа на первом месте: «305419896 < a» = «a > 305419896» приходит как
; беззнаковое «ugt 305419896» (слова 22136 и 4660): «cmp #4660, hi; blt T |
; cmp #4660, hi; bgt F | cmp #22136, lo; bcs T | → F».
; EXP-LABEL: name: cmp_val_z_imm_swapped
; EXP-NOT:   CMP_rr
; EXP-NOT:   TST_r
; EXP:       CMP_ir 4660,
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_ir 4660,
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_ir 22136,
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_imm_swapped(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_imm_swapped:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #11064, R0
; CHECK-NEXT:    blt .LBB57_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #11064, R0
; CHECK-NEXT:    bgt .LBB57_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #53170, R0
; CHECK-NEXT:    bcs .LBB57_6
; CHECK-NEXT:  .LBB57_4:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB57_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB57_6:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB57_5
;
; OPT-LABEL: cmp_val_z_imm_swapped:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    cmp #11064, R3
; OPT-NEXT:    bge .LBB57_2
; OPT-NEXT:  .LBB57_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB57_4
; OPT-NEXT:  .LBB57_2:
; OPT-NEXT:    cmp #11064, R3
; OPT-NEXT:    bgt .LBB57_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp #53170, R2
; OPT-NEXT:    bcs .LBB57_1
; OPT-NEXT:  .LBB57_4:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 305419896, %a
  %z = zext i1 %c to i16
  ret i16 %z
}

; --- свёртки против нуля: обычный ромб select i16, без цепочки ---------------

; --- свёртки против нуля: обычный ромб select i16, без цепочки ---------------
; «slt 0»: знак живёт в старшем слове — свёртка до сравнения i16, обычный
; ромб select i16 (E2.5), без цепочки: «tst hi; blt T | → F». Свёртка
; «значение сравнения через сдвиг» генерического DAGCombiner'а («(x < 0) ?
; A : 0 → and (srl x, bw−1), A» — libcall сдвига) запрещена хуком
; shouldAvoidTransformToShift (канон MSP430).
; MIR-LABEL: name: cmp_val_z_vs0_slt
; MIR:       BRCC_r 398, killed %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR:       BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp_val_z_vs0_slt
; EXP-NOT:   CMP_rr
; EXP-NOT:   CMP_ir
; EXP:       TST_r
; EXP-NEXT:  BLT_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_vs0_slt(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_vs0_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB58_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB58_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB58_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB58_2
;
; OPT-LABEL: cmp_val_z_vs0_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB58_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB58_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; «ne 0»: OR слов — «bis lo, hi; tst; bne T | → F».
; EXP-LABEL: name: cmp_val_z_vs0_ne
; EXP-NOT:   CMP_rr
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       BIS_rr
; EXP:       TST_r
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_z_vs0_ne(i32 %a) nounwind {
; CHECK-LABEL: cmp_val_z_vs0_ne:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB59_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB59_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB59_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB59_2
;
; OPT-LABEL: cmp_val_z_vs0_ne:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB59_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB59_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i32 %a, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; --- select: плечи — регистры и константы ----------------------------------

; select по slt, плечи — аргументы: PHI в merge выбирает x или y.
; EXP-LABEL: name: cmp_val_sel_rr
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_sel_rr(i32 %a, i32 %b, i16 %x, i16 %y) nounwind {
; CHECK-LABEL: cmp_val_sel_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB60_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB60_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB60_6
; CHECK-NEXT:  .LBB60_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB60_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB60_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB60_5
;
; OPT-LABEL: cmp_val_sel_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #26, R0
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    add #24, R5
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bge .LBB60_2
; OPT-NEXT:  .LBB60_1:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    br .LBB60_4
; OPT-NEXT:  .LBB60_2:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bgt .LBB60_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB60_1
; OPT-NEXT:  .LBB60_4:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %r = select i1 %c, i16 %x, i16 %y
  ret i16 %r
}

; EXP-LABEL: name: cmp_val_sel_ne_rr
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_sel_ne_rr(i32 %a, i32 %b, i16 %x, i16 %y) nounwind {
; CHECK-LABEL: cmp_val_sel_ne_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB61_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB61_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB61_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB61_5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB61_4
;
; OPT-LABEL: cmp_val_sel_ne_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    add #26, R5
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #24, R0
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bne .LBB61_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bne .LBB61_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:  .LBB61_3:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i32 %a, %b
  %r = select i1 %c, i16 %x, i16 %y
  ret i16 %r
}

; EXP-LABEL: name: cmp_val_sel_const
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_sel_const(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_sel_const:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB62_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB62_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB62_6
; CHECK-NEXT:  .LBB62_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB62_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB62_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB62_5
;
; OPT-LABEL: cmp_val_sel_const:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    mov #3, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcc .LBB62_2
; OPT-NEXT:  .LBB62_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB62_4
; OPT-NEXT:  .LBB62_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bhi .LBB62_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB62_1
; OPT-NEXT:  .LBB62_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ult i32 %a, %b
  %r = select i1 %c, i16 3, i16 4
  ret i16 %r
}

; --- select с результатом i32/i64: ОДНА цепочка, PHI на каждое слово -------

; --- select с результатом i32/i64: ОДНА цепочка, PHI на каждое слово -------
; «cmp hi; bcs T | cmp hi; bhi F | cmp lo; bcs T | → F», в merge два PHI
; (lo, hi), плечо с явной ветвью переносит оба слова копиями.
; MIR-LABEL: name: cmp_val_sel32
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[DLO:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[DHI:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  $r0 = COPY [[DLO]]
; MIR-NEXT:  $r1 = COPY [[DHI]]
; MIR-NEXT:  RET
; MIR:       %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp_val_sel32
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp_val_sel32(i32 %a, i32 %b, i32 %x, i32 %y) nounwind {
; CHECK-LABEL: cmp_val_sel32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB63_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB63_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB63_6
; CHECK-NEXT:  .LBB63_4:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB63_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB63_6:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB63_5
;
; OPT-LABEL: cmp_val_sel32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 20(SP), R5
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    cmp R5, R4
; OPT-NEXT:    bcc .LBB63_2
; OPT-NEXT:  .LBB63_1:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    br .LBB63_4
; OPT-NEXT:  .LBB63_2:
; OPT-NEXT:    cmp R5, R4
; OPT-NEXT:    bhi .LBB63_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R4
; OPT-NEXT:    bcs .LBB63_1
; OPT-NEXT:  .LBB63_4:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %c = icmp ult i32 %a, %b
  %r = select i1 %c, i32 %x, i32 %y
  ret i32 %r
}

; i64-результат: четыре PHI, цепочка та же (сравнение i32).
; EXP-LABEL: name: cmp_val_sel64
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i64 @cmp_val_sel64(i32 %a, i32 %b, i64 %x, i64 %y) nounwind {
; CHECK-LABEL: cmp_val_sel64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 34(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 36(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 34(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB64_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 34(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB64_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 36(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB64_6
; CHECK-NEXT:  .LBB64_4:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB64_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB64_6:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB64_5
;
; OPT-LABEL: cmp_val_sel64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 50(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R2
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov R4, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R4
; OPT-NEXT:    mov R4, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R4
; OPT-NEXT:    mov R4, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bge .LBB64_2
; OPT-NEXT:  .LBB64_1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB64_5
; OPT-NEXT:  .LBB64_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB64_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov 2(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB64_1
; OPT-NEXT:  .LBB64_4:
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:  .LBB64_5:
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %r = select i1 %c, i64 %x, i64 %y
  ret i64 %r
}

; --- i1-аргумент вызова и i1-возврат: значение 0/1 в R0 ---------------------

; EXP-LABEL: name: cmp_val_arg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CALL @sink1
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_val_arg(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_arg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB65_5
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB65_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB65_4:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    jsr PC, sink1
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB65_5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB65_4
;
; OPT-LABEL: cmp_val_arg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bne .LBB65_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bne .LBB65_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:  .LBB65_3:
; OPT-NEXT:    jsr PC, sink1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i32 %a, %b
  call void @sink1(i1 %c)
  ret void
}

; EXP-LABEL: name: cmp_val_ret
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i1 @cmp_val_ret(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_ret:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB66_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB66_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB66_6
; CHECK-NEXT:  .LBB66_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB66_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB66_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB66_5
;
; OPT-LABEL: cmp_val_ret:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    ble .LBB66_2
; OPT-NEXT:  .LBB66_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB66_4
; OPT-NEXT:  .LBB66_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blt .LBB66_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB66_1
; OPT-NEXT:  .LBB66_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp sgt i32 %a, %b
  ret i1 %c
}

; --- бит переполнения llvm.uadd.with.overflow как ЗНАЧЕНИЕ: «(a + b) <u a» --
; (бывший честный отказ unsupported.ll: uaddov).
; EXP-LABEL: name: cmp_val_uaddov
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_uaddov(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_uaddov:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R3
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB67_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB67_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB67_6
; CHECK-NEXT:  .LBB67_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB67_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB67_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB67_5
;
; OPT-LABEL: cmp_val_uaddov:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcc .LBB67_2
; OPT-NEXT:  .LBB67_1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    br .LBB67_4
; OPT-NEXT:  .LBB67_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB67_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcs .LBB67_1
; OPT-NEXT:  .LBB67_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %v to i16
  ret i16 %z
}

; --- булевы операции над сравнениями: две цепочки, «COM; BIC» --------------

; EXP-LABEL: name: cmp_val_and
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_and(i32 %a, i32 %b, i32 %c, i32 %d) nounwind {
; CHECK-LABEL: cmp_val_and:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #32, SP
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB68_12
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB68_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB68_12
; CHECK-NEXT:  .LBB68_4:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB68_5:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB68_11
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB68_9
; CHECK-NEXT:  ; %bb.8:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB68_11
; CHECK-NEXT:  .LBB68_9:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB68_10:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    add #32, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB68_11:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB68_10
; CHECK-NEXT:  .LBB68_12:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB68_5
;
; OPT-LABEL: cmp_val_and:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov 34(SP), R3
; OPT-NEXT:    mov 32(SP), R2
; OPT-NEXT:    mov 30(SP), R5
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcc .LBB68_2
; OPT-NEXT:  .LBB68_1:
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    br .LBB68_5
; OPT-NEXT:  .LBB68_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB68_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB68_1
; OPT-NEXT:  .LBB68_4:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:  .LBB68_5:
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bge .LBB68_7
; OPT-NEXT:  .LBB68_6:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB68_9
; OPT-NEXT:  .LBB68_7:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bgt .LBB68_9
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 0(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB68_6
; OPT-NEXT:  .LBB68_9:
; OPT-NEXT:    com R2
; OPT-NEXT:    bic R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = icmp slt i32 %a, %b
  %y = icmp ult i32 %c, %d
  %z = and i1 %x, %y
  %r = zext i1 %z to i16
  ret i16 %r
}

; --- значение и дальше по цепочке: store, арифметика ------------------------

; EXP-LABEL: name: cmp_val_store32
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_val_store32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_store32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB69_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB69_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB69_6
; CHECK-NEXT:  .LBB69_4:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB69_5:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, @#g
; CHECK-NEXT:    mov #0, @#g+2
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB69_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB69_5
;
; OPT-LABEL: cmp_val_store32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bge .LBB69_2
; OPT-NEXT:  .LBB69_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB69_4
; OPT-NEXT:  .LBB69_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bgt .LBB69_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB69_1
; OPT-NEXT:  .LBB69_4:
; OPT-NEXT:    mov R0, @#g
; OPT-NEXT:    mov #0, @#g+2
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %z = zext i1 %c to i32
  store volatile i32 %z, ptr @g
  ret void
}

; EXP-LABEL: name: cmp_val_zext_add
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp_val_zext_add(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_zext_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB70_4
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB70_6
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB70_6
; CHECK-NEXT:  .LBB70_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB70_5:
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #5, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB70_6:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB70_5
;
; OPT-LABEL: cmp_val_zext_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    blt .LBB70_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bgt .LBB70_3
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    blos .LBB70_4
; OPT-NEXT:  .LBB70_3:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB70_4:
; OPT-NEXT:    add #5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %c = icmp sle i32 %a, %b
  %z = zext i1 %c to i32
  %r = add i32 %z, 5
  ret i32 %r
}

; --- ветвление И значение одного сравнения (бывший i32-diag.ll: both) -------
; В блоке entry две цепочки: сначала значение (для t), затем ветвь.
; EXP-LABEL: name: cmp_val_both
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_both(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_both:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB71_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB71_4
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB71_9
; CHECK-NEXT:  .LBB71_4: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB71_5: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB71_11
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB71_10
; CHECK-NEXT:  ; %bb.8: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB71_10
; CHECK-NEXT:    br .LBB71_11
; CHECK-NEXT:  .LBB71_9: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB71_5
; CHECK-NEXT:  .LBB71_10: ; %t
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB71_11: ; %f
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_val_both:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov 16(SP), R4
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R5
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bge .LBB71_2
; OPT-NEXT:  .LBB71_1: ; %entry
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    br .LBB71_4
; OPT-NEXT:  .LBB71_2: ; %entry
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bgt .LBB71_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB71_1
; OPT-NEXT:  .LBB71_4: ; %entry
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    ble .LBB71_6
; OPT-NEXT:  .LBB71_5: ; %f
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    br .LBB71_8
; OPT-NEXT:  .LBB71_6: ; %entry
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    blt .LBB71_8
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB71_5
; OPT-NEXT:  .LBB71_8: ; %t
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i32 %a, %b
  br i1 %c, label %t, label %f

t:
  %z = zext i1 %c to i16
  ret i16 %z

f:
  ret i16 0
}

; --- select в последовательности вызова: значение — стековый аргумент ------
; (селект-псевдо внутри callseq: новые блоки несут размер кадра вызова —
; правило фикса дефекта (b)).
; EXP-LABEL: name: cmp_val_sel_call
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CALL @sink32
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp_val_sel_call(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: cmp_val_sel_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB72_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB72_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB72_6
; CHECK-NEXT:  .LBB72_4:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB72_5:
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, sink32
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB72_6:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB72_5
;
; OPT-LABEL: cmp_val_sel_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bge .LBB72_2
; OPT-NEXT:  .LBB72_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    br .LBB72_4
; OPT-NEXT:  .LBB72_2:
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bgt .LBB72_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB72_1
; OPT-NEXT:  .LBB72_4:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, 2(R2)
; OPT-NEXT:    mov R0, @R2
; OPT-NEXT:    jsr PC, sink32
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  %r = select i1 %c, i32 %a, i32 %b
  call void @sink32(i32 %r)
  ret void
}

; --- select в цикле: значение через PHI обратного ребра --------------------
; EXP-LABEL: name: cmp_val_sel_loop
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       BR_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       BR_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp_val_sel_loop(i32 %a, i32 %b, i16 %n) nounwind {
; CHECK-LABEL: cmp_val_sel_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 46(SP), R1
; CHECK-NEXT:    mov R1, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB73_1
; CHECK-NEXT:  .LBB73_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.2: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB73_7
; CHECK-NEXT:  ; %bb.3: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB73_5
; CHECK-NEXT:  ; %bb.4: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB73_7
; CHECK-NEXT:  .LBB73_5: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB73_6: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB73_1
; CHECK-NEXT:    br .LBB73_8
; CHECK-NEXT:  .LBB73_7: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB73_1 Depth=1
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB73_6
; CHECK-NEXT:  .LBB73_8: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp_val_sel_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    br .LBB73_3
; OPT-NEXT:  .LBB73_1: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB73_3 Depth=1
; OPT-NEXT:    mov R5, R4
; OPT-NEXT:  .LBB73_2: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB73_3 Depth=1
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    add #1, R5
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bge .LBB73_7
; OPT-NEXT:  .LBB73_3: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blt .LBB73_1
; OPT-NEXT:  ; %bb.4: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB73_3 Depth=1
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bgt .LBB73_6
; OPT-NEXT:  ; %bb.5: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB73_3 Depth=1
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB73_1
; OPT-NEXT:  .LBB73_6: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB73_3 Depth=1
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    br .LBB73_2
; OPT-NEXT:  .LBB73_7: ; %exit
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %p = icmp slt i32 %a, %b
  %v = select i1 %p, i16 %i, i16 %acc
  %anext = add i16 %acc, %v
  %inext = add i16 %i, 1
  %done = icmp sge i16 %inext, %n
  br i1 %done, label %exit, label %loop

exit:
  ret i16 %anext
}

; --- сдвиги i32 (E3.12, PDP11-STATE.md §4; §8.2): цепочки, пересылки слов ---
; Величина 1..3 — цепочка «asl lo; rol hi» / «asr hi; ror lo» / «clc; ror hi;
; ror lo»; 16 — пересылка слов (материал DAG); 17 — пересылка + таблица i16
; («asl hi» + «clr lo»). sext/zext i32 -> i64, trunc i64 -> i32 — слова
; (знак — «tst; sxt»); bswap i32 — generic: SWAB слов + обмен.

declare i32 @llvm.bswap.i32(i32)

; CHECK-LABEL: shl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: shl_c1
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  $r1 = ROL_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1

define i32 @shl_c1(i32 %x) nounwind {
  %r = shl i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: shl_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c2>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: shl_c2
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  $r1 = ROL_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  $r1 = ROL_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @shl_c2(i32 %x) nounwind {
  %r = shl i32 %x, 2
  ret i32 %r
}
; CHECK-LABEL: sra_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: sra_c1
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = ASR_r $r1, implicit-def $psw
; EXP-NEXT:  $r0 = ROR_r $r0, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @sra_c1(i32 %x) nounwind {
  %r = ashr i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: srl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: srl_c1
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  CLC_cg implicit-def $psw
; EXP-NEXT:  $r1 = ROR_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r0 = ROR_r $r0, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @srl_c1(i32 %x) nounwind {
  %r = lshr i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: shl_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c16
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: shl_c16
; EXP:      dead $r0 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @shl_c16(i32 %x) nounwind {
  %r = shl i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: sra_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c16
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: sra_c16
; EXP:      $r0 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  TST_r $r0, implicit-def $psw
; EXP-NEXT:  $r1 = SXT_r implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @sra_c16(i32 %x) nounwind {
  %r = ashr i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: srl_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c16
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: srl_c16
; EXP:      $r0 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @srl_c16(i32 %x) nounwind {
  %r = lshr i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: shl_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c17>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c17
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: shl_c17
; EXP:      dead $r0 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rr killed $r0, implicit-def $psw
; EXP-NEXT:  $r1 = ASL_r $r1, implicit-def $psw
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @shl_c17(i32 %x) nounwind {
  %r = shl i32 %x, 17
  ret i32 %r
}
; CHECK-LABEL: sext64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext64>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: sext64
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  TST_r $r1, implicit-def $psw
; EXP-NEXT:  $r3 = SXT_r implicit-def $psw, implicit $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @sext64(i32 %x) nounwind {
  %r = sext i32 %x to i64
  ret i64 %r
}
; CHECK-LABEL: zext64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: zext64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <zext64>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: zext64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: zext64
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r3 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @zext64(i32 %x) nounwind {
  %r = zext i32 %x to i64
  ret i64 %r
}
; CHECK-LABEL: trunc64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: trunc64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <trunc64>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: trunc64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: trunc64
; EXP:      dead $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r0 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @trunc64(i64 %x) nounwind {
  %r = trunc i64 %x to i32
  ret i32 %r
}
; CHECK-LABEL: bswap32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: bswap32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    swab R0
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <bswap32>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: bswap32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SWAB_r [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: bswap32
; EXP:      $r0 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r0 = SWAB_r $r0, implicit-def dead $psw
; EXP-NEXT:  $r1 = SWAB_r $r1, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @bswap32(i32 %x) nounwind {
  %r = call i32 @llvm.bswap.i32(i32 %x)
  ret i32 %r
}
