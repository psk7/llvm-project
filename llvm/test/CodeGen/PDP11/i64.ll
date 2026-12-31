; ШАГ E3.3 (PDP11-STATE.md §4): МНОГОСЛОВНЫЕ ADD/SUB i64 — ЦЕПОЧКИ ADD/ADC и SUB/SBC.
;
; Механика — как в i32.ll (целевой узел ADD64/SUB64, псевдо ADD64/SUB64 и
; ADD64I с константой; раскрытие в EmitInstrWithCustomInserter). Перенос из
; младшего слова разносится по ВСЕМ старшим словам до прибавления их
; слагаемых (PDP11.md §7.4):
;   ADD b0,a0 ; ADC a1 ; ADC a2 ; ADC a3
;   ADD b1,a1 ; ADC a2 ; ADC a3
;   ADD b2,a2 ; ADC a3
;   ADD b3,a3
; (вычитание — SUB/SBC симметрично). Наивный порядок «ADD lo; ADD hi; ADC …»
; теряет перенос, рождённый внутри ADC, — случаи и ожидаемые результаты
; см. i64-carry.ll. Слова с мёртвым результатом не вычисляются.
;
; Аргументы i64 — восемь слов стека, результат — R0..R3 (§7.2); восьми
; регистров не хватает — рядом с цепочками оказываются спиллы/перезагрузки
; (MOV флаг C не трогает). Числа в выводе восьмеричные.
;
; ШАГ E3.4 (PDP11-STATE.md §4): ВЕТВЛЕНИЕ ПО СРАВНЕНИЮ i64 — ЦЕПОЧКА «CMP СЛОВА; Bcc».
;
; Механика — как в i32.ll (целевой узел BR_CC_WIDE4, псевдо BRCCW4/BRCCW4I,
; раскрытие в EmitInstrWithCustomInserter; копия SETCC — узел значения
; SELECT_CC_WIDE4, E3.5), слов четыре: цепочка идёт от
; старшего слова w3 (знаковое условие) вниз; при равенстве решает w2, затем
; w1, затем w0 — беззнаковыми переходами (BCS/BHI). Для упорядоченных условий
; — 7 блоков (по «решает истину»/«решает ложь» на каждом из трёх старших слов
; и одна ветвь в младшем), для eq/ne — 4. В I-форме нулевое слово — «tst»
; (tst очищает C: «bcs» после него мёртв, «bhi» = «слово ≠ 0»), прочее —
; «cmp #imm» (мнемоника Bcc относится к «imm vs слово»).
;
; Критерий шага E3.4 — MIR сразу после ISel (RUN с -stop-after=finalize-isel,
; оба пайплайна): цепочка BRCC_rr/BRCC_r/BRCC_ir по одному на блок, без
; BRCCW; после последнего прохода раскрытия (RUN с -stop-after=pdp11-expand-brcc,
; -O0, оба пайплайна, префикс EXP) в каждом блоке пара «CMP/TST + Bcc»
; вплотную, phi-копии — перед сравнением.
;
; ШАГ E3.5 (PDP11-STATE.md §4): СРАВНЕНИЕ i64 КАК ЗНАЧЕНИЕ — ЦЕПОЧКА + РОМБ ЗНАЧЕНИЙ.
;
; Механика (журнал §20, PDP11.md §7.4/§7.6):
;   * SETCC для i64 (копия SETCC', результат i16: zext, i1-аргумент/возврат) и
;     SELECT_CC с операндами i64 (результат i16: select по icmp, sext i1 из
;     DAGCombiner) — Custom на РАСШИРЕНИИ ОПЕРАНДОВ; SELECT с результатом
;     i32/i64 — Custom на РАСШИРЕНИИ РЕЗУЛЬТАТА (ReplaceNodeResults): условие
;     «широкое сравнение» → ОДНА цепочка и PHI на слово (форма узла M2/M4),
;     иное условие — генерик (ромбы по словам на значении 0/1);
;   * лоуэринг: подготовка prepareWideCmp (своп константы; свёртки против
;     0/−1 сужают сравнение до i16 — обычный ромб select, без цепочки) →
;     целевой узел SELECT_CC_WIDE4 → псевдо SELCCW4/4I/4M2/4M2I/4M4/4M4I (…I — вторая
;     операнда константой, …M2/…M4 — 2/4 результата);
;   * раскрытие (FinalizeISel): та же цепочка блоков «CMP слова; Bcc», что у
;     BRCCW4 (инверсии построителя нет: сначала «слово решает истину», затем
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
; оба пайплайна): значение сравнения i64 = раскрывшаяся цепочка BRCC_* + PHI
; в merge, без SELCCW, select-ромбов и SETCC; после последнего прохода
; раскрытия (RUN с -stop-after=pdp11-expand-brcc, -O0, оба пайплайна, префикс
; EXP) в каждом блоке цепочки пара «CMP/TST + Bcc» вплотную, сравнение —
; по одному на слово.
;
; ШАГ E3.12 (PDP11-STATE.md §4; PDP11.md §8.2): СДВИГИ i64 — ЦЕПОЧКИ И ЦИКЛЫ.
;
; Механика — как в i32.ll (узлы SHL64/SRA64/SRL64: четыре слова; M = 3 при
; q = 1 — тот же узел с одним мёртвым словом; M = 2 — узел i32; M = 1 —
; таблица i16; парной EIS-формы для 3–4 слов нет — цепочки/циклы при любом
; CPU; цепочка ×r, пока она не длиннее цикла: r ≤ 2). Секция «сдвиги i64» —
; в конце файла; полный набор — shift64-sob.ll.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP

; Кодировки (objdump): add #1,R0 = c0 65 01 00 (доп. слово константы);
; adc R1/R2/R3 = 41/42/43 0b — одно слово; цепочка SUB/SBC: sub R1,R0 = 40 e0,
; sbc R1/R2/R3 = 81/82/83 0b (в sub_rr между командами цепочки — спиллы и
; перезагрузки MOV, флаг C они не трогают). Блоки — в порядке секции.
; OBJ:        <sub_rr>:
; OBJ:        40 e0        	sub R1, R0
; OBJ:        81 0b        	sbc R1
; OBJ-NEXT:   82 0b        	sbc R2
; OBJ-NEXT:   83 0b        	sbc R3
; OBJ:        <add_ri_w0>:
; OBJ:        c0 65 01 00  	add #1, R0
; OBJ-NEXT:   41 0b        	adc R1
; OBJ-NEXT:   42 0b        	adc R2
; OBJ-NEXT:   43 0b        	adc R3
; Кодировки цепочки ветвления по cmp i64 (E3.4): cmp R0, R1 = 01 20;
; bgt/blt/bhi/bcs/br = 06/05/82/87/01 + слово смещения от PC+2; tst R0 =
; c0 0b; cmp #1, R0 = c0 25 01 00. Цели ветвей зависят от адреса функции в
; секции — regex.
; OBJ:        <cmp64_br_slt>:
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   2c 06        	bgt {{[0-7]+}} <cmp64_br_slt+0xaa>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   1f 05        	blt {{[0-7]+}} <cmp64_br_slt+0x9c>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   20 82        	bhi {{[0-7]+}} <cmp64_br_slt+0xaa>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   13 87        	bcs {{[0-7]+}} <cmp64_br_slt+0x9c>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   14 82        	bhi {{[0-7]+}} <cmp64_br_slt+0xaa>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   07 87        	bcs {{[0-7]+}} <cmp64_br_slt+0x9c>
; OBJ:        01 20        	cmp R0, R1
; OBJ-NEXT:   01 87        	bcs {{[0-7]+}} <cmp64_br_slt+0x9c>
; OBJ-NEXT:   07 01        	br {{[0-7]+}} <cmp64_br_slt+0xaa>
; OBJ:        <cmp64_br_imm_sgt>:
; OBJ:        c0 0b        	tst R0
; OBJ-NEXT:   22 05        	blt {{[0-7]+}} <cmp64_br_imm_sgt+0x70>
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   19 82        	bhi {{[0-7]+}} <cmp64_br_imm_sgt+0x70>
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   0e 87        	bcs {{[0-7]+}} <cmp64_br_imm_sgt+0x64>
; OBJ:        c0 0b        	tst R0
; OBJ-NEXT:   10 87        	bcs {{[0-7]+}} <cmp64_br_imm_sgt+0x70>
; OBJ:        c0 0b        	tst R0
; OBJ-NEXT:   06 82        	bhi {{[0-7]+}} <cmp64_br_imm_sgt+0x64>
; OBJ:        c0 25 01 00  	cmp #1, R0
; OBJ-NEXT:   07 82        	bhi {{[0-7]+}} <cmp64_br_imm_sgt+0x70>
; OBJ-NEXT:   00 01        	br {{[0-7]+}} <cmp64_br_imm_sgt+0x64>
; OBJ:        <cmp64_br_vs0_slt>:
; OBJ:        c0 25 ff ff  	cmp #177777, R0
; OBJ-NEXT:   06 05        	blt {{[0-7]+}} <cmp64_br_vs0_slt+0x24>
target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i64 0

declare i64 @ext(i64)

; --- add / sub: регистр, регистр (по три аргументных слова уходит в спилл)

; В MIR сразу после ISel — ровно цепочка §7.4 (10 команд): перенос из младшего
; слова разносится по всем старшим (ADC ×3) до прибавления слагаемого слова 1,
; затем ADC ×2 до слова 2, ADC до слова 3; tied-пары — разные vreg.
; MIR-LABEL: name: add_rr
; MIR:       [[LO:%[0-9]+]]:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  [[A1:%[0-9]+]]:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  [[A2:%[0-9]+]]:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  [[A3:%[0-9]+]]:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  [[W1:%[0-9]+]]:gr16alloc = ADD_rr [[A1]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  [[B2:%[0-9]+]]:gr16alloc = ADC_r [[A2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[B3:%[0-9]+]]:gr16alloc = ADC_r [[A3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[W2:%[0-9]+]]:gr16alloc = ADD_rr [[B2]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  [[C3:%[0-9]+]]:gr16alloc = ADC_r [[B3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[W3:%[0-9]+]]:gr16alloc = ADD_rr [[C3]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[LO]]
; MIR-NEXT:  $r1 = COPY [[W1]]
; MIR-NEXT:  $r2 = COPY [[W2]]
; MIR-NEXT:  $r3 = COPY [[W3]]
; MIR-NOT:   SETCC
; MIR-LABEL: name: sub_rr
define i64 @add_rr(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: add_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %s = add i64 %a, %b
  ret i64 %s
}

define i64 @sub_rr(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: sub_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R5, R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sub_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    sub R4, R0
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R5, R1
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %d = sub i64 %a, %b
  ret i64 %d
}

; --- константа: нулевые слова пропускаются вместе с их ADC
define i64 @add_ri_w0(i64 %a) nounwind {
; CHECK-LABEL: add_ri_w0:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_w0:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    rts PC
  %s = add i64 %a, 1
  ret i64 %s
}


; Ненулевое только слово 1: «add #1,w1; adc w2; adc w3», слова 0 и 2 не тронуты.
; MIR-LABEL: name: add_ri_w1
; MIR:       [[W1:%[0-9]+]]:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NOT:   ADC_r
; MIR-NOT:   ADD_rr
; MIR-LABEL: name: add_ri_w2
define i64 @add_ri_w1(i64 %a) nounwind {
; CHECK-LABEL: add_ri_w1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_w1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    rts PC
  %s = add i64 %a, 65536
  ret i64 %s
}

define i64 @add_ri_w2(i64 %a) nounwind {
; CHECK-LABEL: add_ri_w2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_w2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    rts PC
  %s = add i64 %a, 4294967296
  ret i64 %s
}

define i64 @add_ri_w3(i64 %a) nounwind {
; CHECK-LABEL: add_ri_w3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #1, R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_ri_w3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    rts PC
  %s = add i64 %a, 281474976710656
  ret i64 %s
}

; «x − 1» → «x + (−1)»: слова константы {−1, 0, 0, 0}.
define i64 @sub_ri(i64 %a) nounwind {
; CHECK-LABEL: sub_ri:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    add #-1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add #-1, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add #-1, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add #-1, R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sub_ri:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #-1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add #-1, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add #-1, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add #-1, R3
; OPT-NEXT:    rts PC
  %s = sub i64 %a, 1
  ret i64 %s
}

; --- neg: «0 − x» — общая форма SUB64 (нулевые слова материализуются)
define i64 @neg(i64 %a) nounwind {
; CHECK-LABEL: neg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 16(SP), R4
; CHECK-NEXT:    mov 14(SP), R5
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R5, R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: neg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R4, R1
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R5, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %s = sub i64 0, %a
  ret i64 %s
}

; --- цепочка (a + b) + c
define i64 @chain3(i64 %a, i64 %b, i64 %c) nounwind {
; CHECK-LABEL: chain3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 56(SP), R4
; CHECK-NEXT:    mov 54(SP), R5
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R1
; CHECK-NEXT:    mov 36(SP), R3
; CHECK-NEXT:    mov 34(SP), R2
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: chain3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %s = add i64 %a, %b
  %r = add i64 %s, %c
  ret i64 %r
}

; --- память: load i64, +1, store i64
define void @inc_g() nounwind {
; CHECK-LABEL: inc_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov @#g+6, R3
; CHECK-NEXT:    mov @#g+4, R2
; CHECK-NEXT:    mov @#g+2, R1
; CHECK-NEXT:    mov @#g, R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, @#g+6
; CHECK-NEXT:    mov R2, @#g+4
; CHECK-NEXT:    mov R1, @#g+2
; CHECK-NEXT:    mov R0, @#g
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: inc_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov @#g+6, R1
; OPT-NEXT:    mov @#g+4, R2
; OPT-NEXT:    mov @#g+2, R0
; OPT-NEXT:    mov @#g, R3
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R2, @#g+4
; OPT-NEXT:    mov R1, @#g+6
; OPT-NEXT:    mov R3, @#g
; OPT-NEXT:    mov R0, @#g+2
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %v = load i64, ptr @g
  %s = add i64 %v, 1
  store i64 %s, ptr @g
  ret void
}

; --- alloca: store/load i64 словами и арифметика
define i64 @alloca_add(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: alloca_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 46(SP), R4
; CHECK-NEXT:    mov 44(SP), R5
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R1
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R3
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 16(SP)
; CHECK-NEXT:    mov R2, 14(SP)
; CHECK-NEXT:    mov R0, 12(SP)
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    mov R3, 20(SP)
; CHECK-NEXT:    mov R2, 16(SP)
; CHECK-NEXT:    mov R1, 14(SP)
; CHECK-NEXT:    mov R0, 12(SP)
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: alloca_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    mov 24(SP), R1
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    mov R3, 12(SP)
; OPT-NEXT:    mov R2, 10(SP)
; OPT-NEXT:    mov R1, 6(SP)
; OPT-NEXT:    mov R0, 4(SP)
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %p = alloca i64
  store i64 %a, ptr %p
  %v = load i64, ptr %p
  %s = add i64 %v, %b
  store i64 %s, ptr %p
  %r = load i64, ptr %p
  ret i64 %r
}

; --- вызов: аргумент и результат i64
define i64 @call_sum(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: call_sum:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 46(SP), R4
; CHECK-NEXT:    mov 44(SP), R5
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R1
; CHECK-NEXT:    mov 34(SP), R3
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, ext
; CHECK-NEXT:    mov R1, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call_sum:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 24(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    jsr PC, ext
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 10(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 12(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %x = call i64 @ext(i64 %a)
  %s = add i64 %x, %b
  ret i64 %s
}

; --- от суммы нужна только младшая половина

; Старшие три слова суммы не вычисляются.
; MIR-LABEL: name: lo_only
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NOT:   ADC_r
define i16 @lo_only(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: lo_only:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: lo_only:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = add i64 %a, %b
  %t = trunc i64 %s to i16
  ret i16 %t
}

; --- давление на регистры: три цепочки i64 и сравнение i16 рядом
; (ADC/SBC читают C — планировщик не должен разрывать цепочки флаговыми
; командами; спиллы/перезагрузки между командами цепочки флаг C не трогают)
@g2 = global i64 0


; Три цепочки (a+b, s−c, t+s) — каждая вплотную (в первой — 10 команд §7.4);
; младшее слово первой цепочки (S0) — первый операнд второй цепочки и третий
; операнд третьей.
; MIR-LABEL: name: press
; MIR:       [[S0:%[0-9]+]]:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR:       %{{[0-9]+}}:gr16alloc = SUB_rr [[S0]], %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, [[S0]], implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
define void @press(i64 %a, i64 %b, i64 %c, i16 %n) nounwind {
; CHECK-LABEL: press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #54, SP
; CHECK-NEXT:    mov 116(SP), R5
; CHECK-NEXT:    mov 114(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R1
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R2
; CHECK-NEXT:    mov 74(SP), R4
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R3
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 44(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 26(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R5, R1
; CHECK-NEXT:    mov 32(SP), R5 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 42(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov 36(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 40(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 44(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 46(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    mov R3, 50(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, 52(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB13_2
; CHECK-NEXT:    br .LBB13_1
; CHECK-NEXT:  .LBB13_1: ; %t0
; CHECK-NEXT:    mov 52(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, @#g2
; CHECK-NEXT:    mov R2, @#g2+2
; CHECK-NEXT:    mov R1, @#g2+4
; CHECK-NEXT:    mov R0, @#g2+6
; CHECK-NEXT:    add #54, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB13_2: ; %t1
; CHECK-NEXT:    mov 42(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, @#g2
; CHECK-NEXT:    mov R2, @#g2+2
; CHECK-NEXT:    mov R1, @#g2+4
; CHECK-NEXT:    mov R0, @#g2+6
; CHECK-NEXT:    add #54, SP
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
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R3
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    mov 56(SP), R1
; OPT-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 50(SP), R5
; OPT-NEXT:    mov R4, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    sub R5, R4
; OPT-NEXT:    mov 10(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    sbc R5
; OPT-NEXT:    sbc R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    sbc R0
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R5
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R0
; OPT-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R2
; OPT-NEXT:    sbc R0
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov R4, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 10(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 6(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov 60(SP), R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB13_2
; OPT-NEXT:  ; %bb.1: ; %t1
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @#g2
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @#g2+2
; OPT-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @#g2+4
; OPT-NEXT:    mov R0, @#g2+6
; OPT-NEXT:    br .LBB13_3
; OPT-NEXT:  .LBB13_2: ; %t0
; OPT-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, @#g2
; OPT-NEXT:    mov R4, @#g2+2
; OPT-NEXT:    mov R2, @#g2+4
; OPT-NEXT:    mov R1, @#g2+6
; OPT-NEXT:  .LBB13_3: ; %t0
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = add i64 %a, %b
  %t = sub i64 %s, %c
  %u = add i64 %t, %s
  %k = icmp eq i16 %n, 0
  br i1 %k, label %t0, label %t1

t0:
  store i64 %u, ptr @g2
  ret void

t1:
  store i64 %t, ptr @g2
  ret void
}


; --- cmp i64: ветвление (E3.4) -----------------------------------------------
; Как для i32 (i32.ll), но слов четыре: цепочка идёт от старшего слова w3
; (знаковое условие) вниз; при равенстве старшего слова решает w2, затем w1,
; затем w0 — уже БЕЗЗНАКОВЫМИ переходами (BCS/BHI). Для строгих условий
; цепочка — 7 блоков (по «решает истину»/«решает ложь» на каждое из трёх
; старших слов + одна ветвь в младшем), для eq/ne — 4. Адресаты — те же
; правила, что в i32.ll: условие после инверсии построителя, первым — блок
; «слово решает истину».
@gc = global i16 0

; slt, «t» следующим (инверсия в ge, адресат ветви f):
;   «cmp w3; bgt f | cmp w3; blt t | cmp w2; bhi f | cmp w2; bcs t |
;    cmp w1; bhi f | cmp w1; bcs t | cmp w0; bcs t | → f».
; MIR-LABEL: name: cmp64_br_slt
; MIR:       BRCC_rr 378, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 398, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[F]]
; MIR-NOT:   BRCCW
; EXP-LABEL: name: cmp64_br_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_slt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_slt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB14_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB14_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_8
; CHECK-NEXT:    br .LBB14_9
; CHECK-NEXT:  .LBB14_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB14_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_slt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB14_2
; OPT-NEXT:  .LBB14_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB14_4
; OPT-NEXT:  .LBB14_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB14_5
; OPT-NEXT:  .LBB14_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB14_4: ; %t
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB14_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB14_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB14_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB14_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB14_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcc .LBB14_1
; OPT-NEXT:    br .LBB14_3
entry:
  %c = icmp slt i64 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; sgt, «f» следующим (прямое условие):
;   «cmp w3; bgt t | cmp w3; blt f | cmp w2; bhi t | cmp w2; bcs f |
;    cmp w1; bhi t | cmp w1; bcs f | cmp w0; bhi t | → f».
; EXP-LABEL: name: cmp64_br_sgt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_sgt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_sgt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB15_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB15_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB15_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB15_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB15_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB15_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB15_9
; CHECK-NEXT:    br .LBB15_8
; CHECK-NEXT:  .LBB15_8: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB15_9: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_sgt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB15_2
; OPT-NEXT:  .LBB15_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB15_4
; OPT-NEXT:  .LBB15_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB15_5
; OPT-NEXT:  .LBB15_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB15_4: ; %f
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB15_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB15_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB15_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB15_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB15_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bhi .LBB15_1
; OPT-NEXT:    br .LBB15_3
entry:
  %c = icmp sgt i64 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; sle (f следующим): исход «все слова равны» — истина → fallthrough в t.
; EXP-LABEL: name: cmp64_br_sle
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_sle(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_sle:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB16_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB16_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB16_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB16_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB16_8
; CHECK-NEXT:    br .LBB16_9
; CHECK-NEXT:  .LBB16_8: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB16_9: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_sle:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB16_2
; OPT-NEXT:  .LBB16_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB16_4
; OPT-NEXT:  .LBB16_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB16_5
; OPT-NEXT:  .LBB16_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB16_4: ; %f
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB16_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB16_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB16_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB16_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB16_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    blos .LBB16_1
; OPT-NEXT:    br .LBB16_3
entry:
  %c = icmp sle i64 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; sge (t следующим → инвертировано в lt, адресат ветви f).
; EXP-LABEL: name: cmp64_br_sge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_sge(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_sge:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB17_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB17_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB17_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB17_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB17_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB17_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB17_9
; CHECK-NEXT:    br .LBB17_8
; CHECK-NEXT:  .LBB17_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB17_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_sge:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB17_2
; OPT-NEXT:  .LBB17_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB17_4
; OPT-NEXT:  .LBB17_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB17_5
; OPT-NEXT:  .LBB17_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB17_4: ; %t
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB17_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB17_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB17_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB17_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB17_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB17_1
; OPT-NEXT:    br .LBB17_3
entry:
  %c = icmp sge i64 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Беззнаковые: и старшее слово — с беззнаковым условием.
; ult (t следующим → инвертировано в uge, адресат ветви f):
;   «cmp w3; bhi f | cmp w3; bcs t | cmp w2; bhi f | cmp w2; bcs t |
;    cmp w1; bhi f | cmp w1; bcs t | cmp w0; bcs t | → f».
; EXP-LABEL: name: cmp64_br_ult
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_ult(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_ult:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB18_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB18_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB18_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_8
; CHECK-NEXT:    br .LBB18_9
; CHECK-NEXT:  .LBB18_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB18_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_ult:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB18_2
; OPT-NEXT:  .LBB18_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB18_4
; OPT-NEXT:  .LBB18_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB18_5
; OPT-NEXT:  .LBB18_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB18_4: ; %t
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB18_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB18_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB18_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB18_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB18_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcc .LBB18_1
; OPT-NEXT:    br .LBB18_3
entry:
  %c = icmp ult i64 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; ugt (f следующим, прямое).
; EXP-LABEL: name: cmp64_br_ugt
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_ugt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_ugt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB19_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB19_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB19_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB19_9
; CHECK-NEXT:    br .LBB19_8
; CHECK-NEXT:  .LBB19_8: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB19_9: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_ugt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB19_2
; OPT-NEXT:  .LBB19_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB19_4
; OPT-NEXT:  .LBB19_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB19_5
; OPT-NEXT:  .LBB19_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB19_4: ; %f
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB19_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB19_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB19_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB19_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB19_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bhi .LBB19_1
; OPT-NEXT:    br .LBB19_3
entry:
  %c = icmp ugt i64 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; ule (f следующим): «равны» — истина → fallthrough в t.
; EXP-LABEL: name: cmp64_br_ule
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_ule(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_ule:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB20_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB20_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB20_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB20_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB20_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB20_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB20_8
; CHECK-NEXT:    br .LBB20_9
; CHECK-NEXT:  .LBB20_8: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB20_9: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_ule:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB20_2
; OPT-NEXT:  .LBB20_1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB20_4
; OPT-NEXT:  .LBB20_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB20_5
; OPT-NEXT:  .LBB20_3: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB20_4: ; %f
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB20_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB20_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB20_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB20_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB20_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    blos .LBB20_1
; OPT-NEXT:    br .LBB20_3
entry:
  %c = icmp ule i64 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; uge (t следующим → инвертировано в ult, адресат ветви f).
; EXP-LABEL: name: cmp64_br_uge
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|NE}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_uge(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_uge:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_9
; CHECK-NEXT:    br .LBB21_8
; CHECK-NEXT:  .LBB21_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB21_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_uge:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov 20(SP), R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB21_2
; OPT-NEXT:  .LBB21_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB21_4
; OPT-NEXT:  .LBB21_2: ; %entry
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB21_5
; OPT-NEXT:  .LBB21_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB21_4: ; %t
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB21_5: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB21_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB21_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB21_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB21_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB21_1
; OPT-NEXT:    br .LBB21_3
entry:
  %c = icmp uge i64 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; Равенство/неравенство: по «bne» на каждое слово (4 блока).
; EXP-LABEL: name: cmp64_br_eq
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_eq(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_eq:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB22_6
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB22_6
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB22_6
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB22_6
; CHECK-NEXT:    br .LBB22_5
; CHECK-NEXT:  .LBB22_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB22_6: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_eq:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bne .LBB22_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bne .LBB22_4
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bne .LBB22_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    beq .LBB22_6
; OPT-NEXT:  .LBB22_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB22_5: ; %t
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB22_6: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB22_5
entry:
  %c = icmp eq i64 %a, %b
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; EXP-LABEL: name: cmp64_br_ne
; EXP-NOT:   B{{LT|GE|GT|LE|LOS|HI|CS}}_cg
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_ne(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_ne:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB23_6
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB23_6
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB23_6
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB23_6
; CHECK-NEXT:    br .LBB23_5
; CHECK-NEXT:  .LBB23_5: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB23_6: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_ne:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bne .LBB23_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bne .LBB23_4
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bne .LBB23_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    beq .LBB23_6
; OPT-NEXT:  .LBB23_4: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB23_5: ; %f
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB23_6: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB23_5
entry:
  %c = icmp ne i64 %a, %b
  br i1 %c, label %t, label %f
f:
  store volatile i16 2, ptr @gc
  ret void
t:
  store volatile i16 1, ptr @gc
  ret void
}

; --- cmp i64 с константой: границы слов -------------------------------------
; Псевдо BRCCW4I: нулевое слово константы — «tst» (BRCC_r: tst очищает C,
; поэтому «bcs» после tst — мёртвая ветвь, а «bhi» = «слово ≠ 0»), ненулевое —
; «cmp #imm» (BRCC_ir; мнемоника Bcc относится к «imm vs слово»).
; «sgt 2^32», t — следующим → построитель инвертирует: «lt 2^32+1» с адресатом
; f, слова lo…hi = {1, 0, 1, 0} (обратной канонизации «x < C» → «x <= C−1»
; для инверсии нет):
;   «tst w3; blt f | tst w3; bgt t | cmp #1,w2; bhi f | cmp #1,w2; bcs t |
;    tst w1; bcs f | tst w1; bhi t | cmp #1,w0; bhi f | → t».
; MIR-LABEL: name: cmp64_br_imm_sgt
; MIR:       BRCC_r 398, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 378, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 380, 1, [[W2:%[0-9]+]], [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 372, 1, [[W2]], [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 372, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 380, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 380, 1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[T]]
; MIR-NOT:   BRCCW
; EXP-LABEL: name: cmp64_br_imm_sgt
; EXP-NOT:   CMP_rr
; EXP:       TST_r
; EXP-NEXT:  BLT_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BHI_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_imm_sgt(i64 %a) nounwind {
; CHECK-LABEL: cmp64_br_imm_sgt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB24_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bgt .LBB24_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bhi .LBB24_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bcs .LBB24_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB24_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB24_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bhi .LBB24_9
; CHECK-NEXT:    br .LBB24_8
; CHECK-NEXT:  .LBB24_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB24_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_imm_sgt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB24_2
; OPT-NEXT:  .LBB24_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB24_4
; OPT-NEXT:  .LBB24_2: ; %entry
; OPT-NEXT:    tst R3
; OPT-NEXT:    ble .LBB24_5
; OPT-NEXT:  .LBB24_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB24_4: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB24_5: ; %entry
; OPT-NEXT:    cmp #1, R2
; OPT-NEXT:    bhi .LBB24_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    cmp #1, R2
; OPT-NEXT:    bcs .LBB24_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    tst R1
; OPT-NEXT:    bcs .LBB24_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    tst R1
; OPT-NEXT:    bhi .LBB24_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bhi .LBB24_1
; OPT-NEXT:    br .LBB24_3
entry:
  %c = icmp sgt i64 %a, 4294967296
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; «ult 2^16» → канонизация «x < C» → «ule 65535» = {−1, 0, 0, 0} (lo…hi), t —
; следующим → инверсия «ugt 65535» с адресатом f: три старших слова — TST,
; младшее — «cmp #-1» (печать 177777):
;   «tst w3; bhi f | tst w3; bcs t | … (то же для w2, w1) … |
;    cmp #-1,w0; bcs f | → t».
; MIR-LABEL: name: cmp64_br_imm_ule
; MIR:       BRCC_r 380, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 372, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 380, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 372, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 380, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 372, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 372, -1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[T]]
; MIR-NOT:   BRCCW
; EXP-LABEL: name: cmp64_br_imm_ule
; EXP-NOT:   CMP_rr
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BCS_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_imm_ule(i64 %a) nounwind {
; CHECK-LABEL: cmp64_br_imm_ule:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB25_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB25_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB25_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB25_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB25_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB25_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bcs .LBB25_9
; CHECK-NEXT:    br .LBB25_8
; CHECK-NEXT:  .LBB25_8: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB25_9: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_imm_ule:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    tst R3
; OPT-NEXT:    blos .LBB25_2
; OPT-NEXT:  .LBB25_1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    br .LBB25_4
; OPT-NEXT:  .LBB25_2: ; %entry
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcc .LBB25_5
; OPT-NEXT:  .LBB25_3: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:  .LBB25_4: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB25_5: ; %entry
; OPT-NEXT:    tst R2
; OPT-NEXT:    bhi .LBB25_1
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    tst R2
; OPT-NEXT:    bcs .LBB25_3
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    tst R1
; OPT-NEXT:    bhi .LBB25_1
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    tst R1
; OPT-NEXT:    bcs .LBB25_3
; OPT-NEXT:  ; %bb.9: ; %entry
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    bcs .LBB25_1
; OPT-NEXT:    br .LBB25_3
entry:
  %c = icmp ult i64 %a, 65536
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; −1 = {−1, −1, −1, −1}: все слова — «cmp #-1», по «bne f» на слово.
; MIR-LABEL: name: cmp64_br_imm_eq
; MIR:       BRCC_ir 402, -1, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 402, -1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 402, -1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 402, -1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCCW
; EXP-LABEL: name: cmp64_br_imm_eq
; EXP-NOT:   CMP_rr
; EXP-NOT:   TST_r
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_imm_eq(i64 %a) nounwind {
; CHECK-LABEL: cmp64_br_imm_eq:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB26_6
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB26_6
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB26_6
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB26_6
; CHECK-NEXT:    br .LBB26_5
; CHECK-NEXT:  .LBB26_5: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB26_6: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_imm_eq:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    cmp #-1, R3
; OPT-NEXT:    bne .LBB26_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp #-1, R2
; OPT-NEXT:    bne .LBB26_4
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    cmp #-1, R1
; OPT-NEXT:    bne .LBB26_4
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    beq .LBB26_6
; OPT-NEXT:  .LBB26_4: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:  .LBB26_5: ; %t
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB26_6: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    br .LBB26_5
entry:
  %c = icmp eq i64 %a, -1
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; --- свёртки против нуля: знак — в старшем слове ----------------------------
; «slt x, 0» → «le x, −1», инверсия → «gt x, −1»: «cmp #-1, w3; blt» (флаги
; «−1 − w3»: blt ⇔ w3 > −1 ⇔ w3 ≥ 0), без цепочки — младшие слова не читаются.
; MIR-LABEL: name: cmp64_br_vs0_slt
; MIR:       BRCC_ir 398, -1,
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC
; EXP-LABEL: name: cmp64_br_vs0_slt
; EXP:       CMP_ir -1,
; EXP-NEXT:  BLT_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP_rr
define void @cmp64_br_vs0_slt(i64 %x) nounwind {
; CHECK-LABEL: cmp64_br_vs0_slt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB27_2
; CHECK-NEXT:    br .LBB27_1
; CHECK-NEXT:  .LBB27_1: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB27_2: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_vs0_slt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    bge .LBB27_2
; OPT-NEXT:  ; %bb.1: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB27_2: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    rts PC
entry:
  %c = icmp slt i64 %x, 0
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; «ne x, 0» — OR всех четырёх слов против нуля: «bis ×3; tst; beq».
; MIR-LABEL: name: cmp64_br_vs0_ne
; MIR:       %{{[0-9]+}}:gr16alloc = BIS_rr
; MIR:       %{{[0-9]+}}:gr16alloc = BIS_rr
; MIR:       [[V:%[0-9]+]]:gr16alloc = BIS_rr
; MIR-NEXT:  BRCC_r 374, killed [[V]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCC_rr
; EXP-LABEL: name: cmp64_br_vs0_ne
; EXP:       BIS_rr
; EXP:       BIS_rr
; EXP:       BIS_rr
; EXP-NEXT:  TST_r
; EXP-NEXT:  BEQ_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP-NOT:   CMP
define void @cmp64_br_vs0_ne(i64 %x) nounwind {
; CHECK-LABEL: cmp64_br_vs0_ne:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB28_2
; CHECK-NEXT:    br .LBB28_1
; CHECK-NEXT:  .LBB28_1: ; %t
; CHECK-NEXT:    mov #1, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB28_2: ; %f
; CHECK-NEXT:    mov #2, @#gc
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_vs0_ne:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB28_2
; OPT-NEXT:  ; %bb.1: ; %t
; OPT-NEXT:    mov #1, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB28_2: ; %f
; OPT-NEXT:    mov #2, @#gc
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp ne i64 %x, 0
  br i1 %c, label %t, label %f
t:
  store volatile i16 1, ptr @gc
  ret void
f:
  store volatile i16 2, ptr @gc
  ret void
}

; --- PHI в адресате: предками становятся блоки цепочки ----------------------
; PHI на «истинном» ребре (t — не следующий блок, условие прямое «ult»; как
; cmp_br_phi в i32.ll): «cmp w3; bcs t | cmp w3; bhi o | cmp w2; bcs t |
; cmp w2; bhi o | cmp w1; bcs t | cmp w1; bhi o | cmp w0; bcs t | → o»;
; в t ведут 1-й, 3-й, 5-й и 7-й блоки цепочки: PHI = (10, 1-й), (10, 3-й),
; (10, 5-й), (10, 7-й), (20, o). Копии PHIElim — перед сравнениями.
; MIR-LABEL: name: cmp64_br_phi
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOV_ir 10,
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[O:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[O]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[O]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg [[O]]
; MIR:       %{{[0-9]+}}:gr16alloc = PHI [[V]], %bb.3, %{{[0-9]+}}, [[O]], [[V]], %bb.5, [[V]], %bb.7, [[V]], %bb.9
; MIR-NEXT:  $r0 = COPY
; EXP-LABEL: name: cmp64_br_phi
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
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       MOV_mr {{.*}} :: (store (s16) into [[S]])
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
define i16 @cmp64_br_phi(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_br_phi:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #12, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB29_9
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB29_8
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB29_9
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB29_8
; CHECK-NEXT:  ; %bb.5: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB29_9
; CHECK-NEXT:  ; %bb.6: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB29_8
; CHECK-NEXT:  ; %bb.7: ; %entry
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB29_9
; CHECK-NEXT:    br .LBB29_8
; CHECK-NEXT:  .LBB29_8: ; %o
; CHECK-NEXT:    mov #24, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB29_9
; CHECK-NEXT:  .LBB29_9: ; %t
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: cmp64_br_phi:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov #12, R0
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R2
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R5
; OPT-NEXT:    mov R5, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov R5, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB29_4
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    blos .LBB29_3
; OPT-NEXT:  .LBB29_2: ; %o
; OPT-NEXT:    mov #24, R0
; OPT-NEXT:    br .LBB29_4
; OPT-NEXT:  .LBB29_3: ; %entry
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bcc .LBB29_5
; OPT-NEXT:  .LBB29_4: ; %t
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB29_5: ; %entry
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bhi .LBB29_2
; OPT-NEXT:  ; %bb.6: ; %entry
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB29_4
; OPT-NEXT:  ; %bb.7: ; %entry
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB29_2
; OPT-NEXT:  ; %bb.8: ; %entry
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcc .LBB29_2
; OPT-NEXT:    br .LBB29_4
entry:
  %c = icmp ult i64 %a, %b
  br i1 %c, label %t, label %o
o:
  br label %t
t:
  %p = phi i16 [ 10, %entry ], [ 20, %o ]
  ret i16 %p
}

; --- ветвление по сравнению i64 с вызовом в адресате ------------------------
; Переехала из i32-diag.ll (там это был честный отказ «до E3.4»): адресат
; «истина» с вызовом — блоки цепочки получают размер кадра вызова
; (setCallFrameSize), вызов — вне цепочки, после «bne e» на каждое слово.
; MIR-LABEL: name: br64
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[E:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[E]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[E]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 402, %{{[0-9]+}}, %{{[0-9]+}}, [[E]], implicit-def $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   BRCCW
; MIR:       CALL @side
; EXP-LABEL: name: br64
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP-NEXT:  BR_cg %bb.
; EXP:       CALL @side
declare void @side()
define void @br64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: br64:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1: ; %entry
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB30_6
; CHECK-NEXT:  ; %bb.2: ; %entry
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB30_6
; CHECK-NEXT:  ; %bb.3: ; %entry
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB30_6
; CHECK-NEXT:  ; %bb.4: ; %entry
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB30_6
; CHECK-NEXT:    br .LBB30_5
; CHECK-NEXT:  .LBB30_5: ; %t
; CHECK-NEXT:    jsr PC, side
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB30_6: ; %e
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: br64:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov 24(SP), R5
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bne .LBB30_5
; OPT-NEXT:  ; %bb.1: ; %entry
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bne .LBB30_5
; OPT-NEXT:  ; %bb.2: ; %entry
; OPT-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bne .LBB30_5
; OPT-NEXT:  ; %bb.3: ; %entry
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bne .LBB30_5
; OPT-NEXT:  ; %bb.4: ; %t
; OPT-NEXT:    jsr PC, side
; OPT-NEXT:  .LBB30_5: ; %e
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %c = icmp eq i64 %a, %b
  br i1 %c, label %t, label %e
t:
  call void @side()
  ret void
e:
  ret void
}


; --- cmp i64: ЗНАЧЕНИЕ сравнения (E3.5) --------------------------------------
; Как для i32 (i32.ll, секция «cmp i32: ЗНАЧЕНИЕ сравнения»), но слов четыре:
; цепочка из 7 блоков (w3 — знаковое условие, w2, w1, w0 — беззнаковые), для
; eq/ne — из 4. Адресаты цепочки — плечи ромба; в merge — PHI значения (для
; результата i32/i64 — по PHI на слово). Инверсии построителя DAG нет: для
; слова i сначала «слово решает истину» (Tcc → T), затем «решает ложь»
; (Fcc → F). Числа в asm — восьмеричные; в I-форме условие относится к
; «imm vs a» (§1.3).
declare { i64, i1 } @llvm.ssub.with.overflow.i64(i64, i64)

; zext → i16: 0/1, все десять условий. slt: «cmp w3; blt T | cmp w3; bgt F |
; cmp w2; bcs T | cmp w2; bhi F | cmp w1; bcs T | cmp w1; bhi F |
; cmp w0; bcs T | → F». В MIR сразу после ISel: 7 блоков по одному BRCC_rr
; (383, 363, 357, 365, 357, 365, 357) и PHI в merge; без SELCCW и SELECT_cg.
; MIR-LABEL: name: cmp64_val_z_slt
; MIR:       BRCC_rr 398, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 378, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[DST:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  $r0 = COPY [[DST]]
; MIR-NEXT:  RET
; MIR:       %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp64_val_z_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_slt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB31_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB31_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB31_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB31_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB31_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB31_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB31_10
; CHECK-NEXT:  .LBB31_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB31_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB31_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB31_9
;
; OPT-LABEL: cmp64_val_z_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB31_2
; OPT-NEXT:  .LBB31_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB31_3
; OPT-NEXT:  .LBB31_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB31_4
; OPT-NEXT:  .LBB31_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB31_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB31_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB31_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB31_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB31_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB31_1
; OPT-NEXT:    br .LBB31_3
  %c = icmp slt i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sgt: «bgt T | blt F | bhi T | bcs F | bhi T | bcs F | bhi T | → F».
; EXP-LABEL: name: cmp64_val_z_sgt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_sgt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_sgt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB32_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB32_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB32_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB32_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB32_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB32_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB32_10
; CHECK-NEXT:  .LBB32_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB32_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB32_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB32_9
;
; OPT-LABEL: cmp64_val_z_sgt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB32_2
; OPT-NEXT:  .LBB32_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB32_3
; OPT-NEXT:  .LBB32_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB32_4
; OPT-NEXT:  .LBB32_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB32_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB32_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB32_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB32_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB32_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB32_1
; OPT-NEXT:    br .LBB32_3
  %c = icmp sgt i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sle: «blt T | bgt F | bhi F | bhi F | bhi F | → T».
; EXP-LABEL: name: cmp64_val_z_sle
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_sle(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_sle:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB33_8
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB33_10
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB33_8
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB33_10
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB33_8
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB33_10
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB33_10
; CHECK-NEXT:  .LBB33_8:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB33_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB33_10:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB33_9
;
; OPT-LABEL: cmp64_val_z_sle:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blt .LBB33_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB33_3
; OPT-NEXT:  .LBB33_2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB33_4
; OPT-NEXT:  .LBB33_3:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcc .LBB33_5
; OPT-NEXT:  .LBB33_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB33_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB33_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB33_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB33_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB33_2
; OPT-NEXT:    br .LBB33_4
  %c = icmp sle i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sge: «bgt T | blt F | bcs F | bcs F | bcs F | → T».
; EXP-LABEL: name: cmp64_val_z_sge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_sge(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_sge:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB34_8
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB34_10
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB34_8
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB34_10
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB34_8
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB34_10
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB34_10
; CHECK-NEXT:  .LBB34_8:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB34_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB34_10:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB34_9
;
; OPT-LABEL: cmp64_val_z_sge:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bgt .LBB34_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB34_3
; OPT-NEXT:  .LBB34_2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB34_4
; OPT-NEXT:  .LBB34_3:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    blos .LBB34_5
; OPT-NEXT:  .LBB34_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB34_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB34_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB34_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB34_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB34_2
; OPT-NEXT:    br .LBB34_4
  %c = icmp sge i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ult: «bcs T | bhi F | bcs T | bhi F | bcs T | bhi F | bcs T | → F».
; EXP-LABEL: name: cmp64_val_z_ult
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_ult(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_ult:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB35_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB35_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB35_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB35_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB35_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB35_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB35_10
; CHECK-NEXT:  .LBB35_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB35_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB35_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB35_9
;
; OPT-LABEL: cmp64_val_z_ult:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB35_2
; OPT-NEXT:  .LBB35_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB35_3
; OPT-NEXT:  .LBB35_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB35_4
; OPT-NEXT:  .LBB35_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB35_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB35_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB35_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB35_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB35_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB35_1
; OPT-NEXT:    br .LBB35_3
  %c = icmp ult i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ugt: «bhi T | bcs F | bhi T | bcs F | bhi T | bcs F | bhi T | → F».
; EXP-LABEL: name: cmp64_val_z_ugt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_ugt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_ugt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB36_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB36_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB36_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB36_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB36_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB36_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB36_10
; CHECK-NEXT:  .LBB36_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB36_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB36_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB36_9
;
; OPT-LABEL: cmp64_val_z_ugt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB36_2
; OPT-NEXT:  .LBB36_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB36_3
; OPT-NEXT:  .LBB36_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB36_4
; OPT-NEXT:  .LBB36_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB36_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB36_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB36_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB36_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB36_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB36_1
; OPT-NEXT:    br .LBB36_3
  %c = icmp ugt i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ule: «bcs T | bhi F | bhi F | bhi F | bhi F | → T».
; EXP-LABEL: name: cmp64_val_z_ule
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_ule(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_ule:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_8
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_10
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_8
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_10
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_8
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_10
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_10
; CHECK-NEXT:  .LBB37_8:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB37_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB37_10:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB37_9
;
; OPT-LABEL: cmp64_val_z_ule:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcs .LBB37_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB37_3
; OPT-NEXT:  .LBB37_2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB37_4
; OPT-NEXT:  .LBB37_3:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcc .LBB37_5
; OPT-NEXT:  .LBB37_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB37_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB37_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB37_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB37_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB37_2
; OPT-NEXT:    br .LBB37_4
  %c = icmp ule i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; uge: «bhi T | bcs F | bcs F | bcs F | bcs F | → T».
; EXP-LABEL: name: cmp64_val_z_uge
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_uge(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_uge:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_8
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_10
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_8
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_10
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_8
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_10
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_10
; CHECK-NEXT:  .LBB38_8:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB38_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB38_10:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB38_9
;
; OPT-LABEL: cmp64_val_z_uge:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bhi .LBB38_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB38_3
; OPT-NEXT:  .LBB38_2:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB38_4
; OPT-NEXT:  .LBB38_3:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    blos .LBB38_5
; OPT-NEXT:  .LBB38_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB38_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB38_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB38_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB38_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB38_2
; OPT-NEXT:    br .LBB38_4
  %c = icmp uge i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; eq: «bne F | bne F | bne F | bne F | → T».
; EXP-LABEL: name: cmp64_val_z_eq
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_eq(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_eq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB39_7
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB39_7
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB39_7
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB39_7
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB39_6:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB39_7:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB39_6
;
; OPT-LABEL: cmp64_val_z_eq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov 44(SP), R4
; OPT-NEXT:    mov 42(SP), R3
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB39_5
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bne .LBB39_5
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov 10(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bne .LBB39_5
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bne .LBB39_5
; OPT-NEXT:  ; %bb.4:
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:  .LBB39_5:
; OPT-NEXT:    add #12, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; ne: «bne T | bne T | bne T | bne T | → F».
; EXP-LABEL: name: cmp64_val_z_ne
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_z_ne(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z_ne:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB40_7
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB40_7
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB40_7
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB40_7
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB40_6:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB40_7:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB40_6
;
; OPT-LABEL: cmp64_val_z_ne:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R4
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R2
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R5
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB40_5
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    bne .LBB40_5
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bne .LBB40_5
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bne .LBB40_5
; OPT-NEXT:  ; %bb.4:
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:  .LBB40_5:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i64 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; sext → i16: −1/0.
; EXP-LABEL: name: cmp64_val_s_ult
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_s_ult(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_s_ult:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB41_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB41_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB41_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB41_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB41_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB41_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB41_10
; CHECK-NEXT:  .LBB41_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB41_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB41_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB41_9
;
; OPT-LABEL: cmp64_val_s_ult:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #-1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB41_2
; OPT-NEXT:  .LBB41_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB41_3
; OPT-NEXT:  .LBB41_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB41_4
; OPT-NEXT:  .LBB41_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB41_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB41_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB41_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB41_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB41_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB41_1
; OPT-NEXT:    br .LBB41_3
  %c = icmp ult i64 %a, %b
  %s = sext i1 %c to i16
  ret i16 %s
}

; --- значение шире слова -----------------------------------------------------

; zext → i64: {0/1, 0, 0, 0}.
; EXP-LABEL: name: cmp64_val_z64_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i64 @cmp64_val_z64_slt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z64_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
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
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB42_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB42_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB42_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB42_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB42_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB42_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB42_10
; CHECK-NEXT:  .LBB42_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB42_9:
; CHECK-NEXT:    mov 22(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB42_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB42_9
;
; OPT-LABEL: cmp64_val_z64_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    blt .LBB42_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    ble .LBB42_3
; OPT-NEXT:  .LBB42_2:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB42_4
; OPT-NEXT:  .LBB42_3:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bcc .LBB42_5
; OPT-NEXT:  .LBB42_4:
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB42_5:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bhi .LBB42_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcs .LBB42_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bhi .LBB42_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcc .LBB42_2
; OPT-NEXT:    br .LBB42_4
  %c = icmp slt i64 %a, %b
  %z = zext i1 %c to i64
  ret i64 %z
}

; sext → i64: ОДНА цепочка и четыре PHI (форма M4: по слову на результат).
; MIR-LABEL: name: cmp64_val_s64_slt
; MIR-DAG:   [[NEG:%[0-9]+]]:gr16alloc = MOV_ir -1
; MIR:       BRCC_rr 398, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 378, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[D0:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D1:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D2:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D3:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  $r0 = COPY [[D0]]
; MIR-NEXT:  $r1 = COPY [[D1]]
; MIR-NEXT:  $r2 = COPY [[D2]]
; MIR-NEXT:  $r3 = COPY [[D3]]
; MIR-NEXT:  RET
; MIR:       [[TC:%[0-9]+]]:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY [[NEG]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp64_val_s64_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i64 @cmp64_val_s64_slt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_s64_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #34, SP
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R0
; CHECK-NEXT:    mov R0, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB43_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB43_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB43_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB43_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB43_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB43_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB43_10
; CHECK-NEXT:  .LBB43_8:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB43_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    add #34, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB43_10:
; CHECK-NEXT:    mov 32(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB43_9
;
; OPT-LABEL: cmp64_val_s64_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R1
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #-1, R3
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bge .LBB43_2
; OPT-NEXT:  .LBB43_1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB43_3
; OPT-NEXT:  .LBB43_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    ble .LBB43_4
; OPT-NEXT:  .LBB43_3:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB43_4:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcs .LBB43_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB43_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB43_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB43_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB43_1
; OPT-NEXT:    br .LBB43_3
  %c = icmp slt i64 %a, %b
  %s = sext i1 %c to i64
  ret i64 %s
}

; zext → i32: {0/1, 0}.
; EXP-LABEL: name: cmp64_val_z32_slt
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp64_val_z32_slt(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_z32_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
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
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB44_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB44_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB44_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB44_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB44_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB44_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB44_10
; CHECK-NEXT:  .LBB44_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB44_9:
; CHECK-NEXT:    mov 22(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB44_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB44_9
;
; OPT-LABEL: cmp64_val_z32_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 40(SP), R5
; OPT-NEXT:    mov 36(SP), R4
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov 26(SP), R3
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    blt .LBB44_4
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    ble .LBB44_3
; OPT-NEXT:  .LBB44_2:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB44_4
; OPT-NEXT:  .LBB44_3:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bcc .LBB44_5
; OPT-NEXT:  .LBB44_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB44_5:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bhi .LBB44_2
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcs .LBB44_4
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bhi .LBB44_2
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcc .LBB44_2
; OPT-NEXT:    br .LBB44_4
  %c = icmp slt i64 %a, %b
  %z = zext i1 %c to i32
  ret i32 %z
}

; --- с константой: границы слов ---------------------------------------------
; «sgt 2^32» (слова 0, 0, 1, 0): «tst w3; bgt T | tst w3; blt F | cmp #1,
; w2; bcs T | cmp #1, w2; bhi F | tst w1; bhi T | tst w1; bcs F | tst w0;
; bhi T | → F» (нулевые слова — «tst», ненулевые — «cmp #imm», условие
; свопнуто: константа — источник). Условия «<u 0» старших блоков — никогда
; не берутся: так строится цепочка для ult-условий с нулевыми словами.
; EXP-LABEL: name: cmp64_val_imm_sgt
; EXP:       TST_r
; EXP-NEXT:  BGT_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_imm_sgt(i64 %a) nounwind {
; CHECK-LABEL: cmp64_val_imm_sgt:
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
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bgt .LBB45_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB45_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bcs .LBB45_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bhi .LBB45_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB45_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT:  .LBB45_8:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB45_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB45_10:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB45_9
;
; OPT-LABEL: cmp64_val_imm_sgt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R5
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    tst R5
; OPT-NEXT:    ble .LBB45_2
; OPT-NEXT:  .LBB45_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB45_3
; OPT-NEXT:  .LBB45_2:
; OPT-NEXT:    tst R5
; OPT-NEXT:    bge .LBB45_4
; OPT-NEXT:  .LBB45_3:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB45_4:
; OPT-NEXT:    cmp #1, R4
; OPT-NEXT:    bcs .LBB45_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp #1, R4
; OPT-NEXT:    bhi .LBB45_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bhi .LBB45_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcs .LBB45_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    tst R2
; OPT-NEXT:    bhi .LBB45_1
; OPT-NEXT:    br .LBB45_3
  %c = icmp sgt i64 %a, 4294967296
  %z = zext i1 %c to i16
  ret i16 %z
}

; «ule 0xFFFFFFFF» приходит как «ult 2^32» (слова 0, 0, 0, 1): «tst w3;
; bcs T | tst w3; bhi F | cmp #1, w2; bhi T | cmp #1, w2; bcs F | tst w1;
; bcs T | tst w1; bhi F | tst w0; bcs T | → F».
; EXP-LABEL: name: cmp64_val_imm_ule
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_ir 1,
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BHI_cg %bb.
; EXP:       TST_r
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_imm_ule(i64 %a) nounwind {
; CHECK-LABEL: cmp64_val_imm_ule:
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
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB46_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bhi .LBB46_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bcs .LBB46_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB46_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB46_10
; CHECK-NEXT:  .LBB46_8:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB46_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB46_10:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB46_9
;
; OPT-LABEL: cmp64_val_imm_ule:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R5
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    tst R5
; OPT-NEXT:    bcc .LBB46_2
; OPT-NEXT:  .LBB46_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB46_3
; OPT-NEXT:  .LBB46_2:
; OPT-NEXT:    tst R5
; OPT-NEXT:    blos .LBB46_4
; OPT-NEXT:  .LBB46_3:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB46_4:
; OPT-NEXT:    cmp #1, R4
; OPT-NEXT:    bhi .LBB46_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp #1, R4
; OPT-NEXT:    bcs .LBB46_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcs .LBB46_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bhi .LBB46_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    tst R2
; OPT-NEXT:    bcs .LBB46_1
; OPT-NEXT:    br .LBB46_3
  %c = icmp ule i64 %a, 4294967295
  %z = zext i1 %c to i16
  ret i16 %z
}

; «eq −1»: все четыре слова — «cmp #-1; bne F», исход «все равны» — T.
; EXP-LABEL: name: cmp64_val_imm_eq
; EXP-NOT:   TST_r
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       CMP_ir -1,
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_imm_eq(i64 %a) nounwind {
; CHECK-LABEL: cmp64_val_imm_eq:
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
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB47_6:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB47_7:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_6
;
; OPT-LABEL: cmp64_val_imm_eq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R5
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    cmp #-1, R5
; OPT-NEXT:    bne .LBB47_5
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    cmp #-1, R4
; OPT-NEXT:    bne .LBB47_5
; OPT-NEXT:  ; %bb.2:
; OPT-NEXT:    cmp #-1, R3
; OPT-NEXT:    bne .LBB47_5
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    cmp #-1, R1
; OPT-NEXT:    bne .LBB47_5
; OPT-NEXT:  ; %bb.4:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:  .LBB47_5:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i64 %a, -1
  %z = zext i1 %c to i16
  ret i16 %z
}

; --- свёртки против нуля: обычный ромб select i16 ----------------------------

; «slt 0»: знак живёт в старшем слове — свёртка до сравнения i16, обычный
; ромб select i16 (E2.5), без цепочки: «tst w3; blt T | → F» (как i32.ll).
; MIR-LABEL: name: cmp64_val_vs0_slt
; MIR:       BRCC_r 398, killed %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR:       BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp64_val_vs0_slt
; EXP-NOT:   CMP_ir
; EXP:       TST_r
; EXP-NEXT:  BLT_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_vs0_slt(i64 %a) nounwind {
; CHECK-LABEL: cmp64_val_vs0_slt:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB48_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB48_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB48_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB48_2
;
; OPT-LABEL: cmp64_val_vs0_slt:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB48_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB48_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %c = icmp slt i64 %a, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; «ne 0»: OR четырёх слов — «bis w0,w1; bis w1,w2; bis w2,w3; tst; bne T».
; EXP-LABEL: name: cmp64_val_vs0_ne
; EXP-NOT:   CMP_ir
; EXP:       TST_r
; EXP-NEXT:  BNE_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_vs0_ne(i64 %a) nounwind {
; CHECK-LABEL: cmp64_val_vs0_ne:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB49_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB49_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB49_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB49_2
;
; OPT-LABEL: cmp64_val_vs0_ne:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB49_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB49_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ne i64 %a, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; --- select: плечи i16 (один PHI) и i64 (четыре PHI) ------------------------

; EXP-LABEL: name: cmp64_val_sel16
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_sel16(i64 %a, i64 %b, i16 %x, i16 %y) nounwind {
; CHECK-LABEL: cmp64_val_sel16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB50_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB50_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB50_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB50_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB50_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB50_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB50_10
; CHECK-NEXT:  .LBB50_8:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB50_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB50_10:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB50_9
;
; OPT-LABEL: cmp64_val_sel16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R4
; OPT-NEXT:    mov 40(SP), R2
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    add #46, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #44, R0
; OPT-NEXT:    cmp R5, R4
; OPT-NEXT:    bge .LBB50_2
; OPT-NEXT:  .LBB50_1:
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    br .LBB50_3
; OPT-NEXT:  .LBB50_2:
; OPT-NEXT:    cmp R5, R4
; OPT-NEXT:    ble .LBB50_4
; OPT-NEXT:  .LBB50_3:
; OPT-NEXT:    mov @R3, R0
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB50_4:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcs .LBB50_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bhi .LBB50_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB50_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB50_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB50_1
; OPT-NEXT:    br .LBB50_3
  %c = icmp slt i64 %a, %b
  %r = select i1 %c, i16 %x, i16 %y
  ret i16 %r
}

; MIR-LABEL: name: cmp64_val_sel64
; MIR:       BRCC_rr 398, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 378, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 380, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 372, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       [[D0:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D1:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D2:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  [[D3:%[0-9]+]]:gr16alloc = PHI %{{[0-9]+}}, [[T]], %{{[0-9]+}}, [[F]]
; MIR-NEXT:  $r0 = COPY [[D0]]
; MIR-NEXT:  $r1 = COPY [[D1]]
; MIR-NEXT:  $r2 = COPY [[D2]]
; MIR-NEXT:  $r3 = COPY [[D3]]
; MIR-NEXT:  RET
; MIR:       %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = COPY %{{[0-9]+}}
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR-NOT:   SELECT_cg
; MIR-NOT:   SELCCW
; EXP-LABEL: name: cmp64_val_sel64
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i64 @cmp64_val_sel64(i64 %a, i64 %b, i64 %x, i64 %y) nounwind {
; CHECK-LABEL: cmp64_val_sel64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #50, SP
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0
; CHECK-NEXT:    mov R0, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 34(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 36(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 40(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0
; CHECK-NEXT:    mov R0, 42(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 44(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 46(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 40(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB51_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 40(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB51_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 42(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB51_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 42(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB51_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 44(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB51_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 44(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB51_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 46(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB51_10
; CHECK-NEXT:  .LBB51_8:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB51_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    add #50, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB51_10:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB51_9
;
; OPT-LABEL: cmp64_val_sel64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #24, SP
; OPT-NEXT:    mov 50(SP), R3
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 70(SP), R0
; OPT-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 66(SP), R2
; OPT-NEXT:    mov 64(SP), R1
; OPT-NEXT:    mov 62(SP), R0
; OPT-NEXT:    mov 60(SP), R5
; OPT-NEXT:    mov R5, 22(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R5
; OPT-NEXT:    mov R5, 16(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R5
; OPT-NEXT:    mov R5, 20(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R5
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bge .LBB51_2
; OPT-NEXT:  .LBB51_1:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 16(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    mov 22(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB51_4
; OPT-NEXT:  .LBB51_2:
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    ble .LBB51_5
; OPT-NEXT:  .LBB51_3:
; OPT-NEXT:    mov 10(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:  .LBB51_4:
; OPT-NEXT:    add #24, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB51_5:
; OPT-NEXT:    mov 14(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bcs .LBB51_1
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 14(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bhi .LBB51_3
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bcs .LBB51_1
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R3
; OPT-NEXT:    bhi .LBB51_3
; OPT-NEXT:  ; %bb.9:
; OPT-NEXT:    mov 2(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bcs .LBB51_1
; OPT-NEXT:    br .LBB51_3
  %c = icmp slt i64 %a, %b
  %r = select i1 %c, i64 %x, i64 %y
  ret i64 %r
}

; i32-результат при сравнении i64 (форма M2W4): два PHI.
; EXP-LABEL: name: cmp64_val_sel32
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       CMP_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BGT_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BHI_cg %bb.
; EXP:       CMP_rr
; EXP-NEXT:  BCS_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i32 @cmp64_val_sel32(i64 %a, i64 %b, i32 %x, i32 %y) nounwind {
; CHECK-LABEL: cmp64_val_sel32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #34, SP
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB52_10
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB52_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB52_10
; CHECK-NEXT:  ; %bb.4:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB52_8
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB52_10
; CHECK-NEXT:  ; %bb.6:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB52_8
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 32(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB52_10
; CHECK-NEXT:  .LBB52_8:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB52_9:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #34, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB52_10:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB52_9
;
; OPT-LABEL: cmp64_val_sel32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 44(SP), R3
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov 52(SP), R0
; OPT-NEXT:    mov 50(SP), R4
; OPT-NEXT:    mov 46(SP), R2
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bge .LBB52_2
; OPT-NEXT:  .LBB52_1:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    br .LBB52_3
; OPT-NEXT:  .LBB52_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    ble .LBB52_4
; OPT-NEXT:  .LBB52_3:
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB52_4:
; OPT-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB52_1
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB52_3
; OPT-NEXT:  ; %bb.6:
; OPT-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB52_1
; OPT-NEXT:  ; %bb.7:
; OPT-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB52_3
; OPT-NEXT:  ; %bb.8:
; OPT-NEXT:    mov 2(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcs .LBB52_1
; OPT-NEXT:    br .LBB52_3
  %c = icmp slt i64 %a, %b
  %r = select i1 %c, i32 %x, i32 %y
  ret i32 %r
}

; --- бит переполнения llvm.ssub.with.overflow.i64 как ЗНАЧЕНИЕ --------------
; «((a ^ b) & (a ^ r)) < 0» — вычитание цепочкой SUB/SBC, операнды
; сравнения вычисляются (XOR по словам), свёртка «< 0» оставляет старшее
; слово, а «(x & y) < 0» — тест знака BIT (E2.5): «bit a^b, a^r; blt T | → F».
; EXP-LABEL: name: cmp64_val_ssubov
; EXP-NOT:   CMP_ir
; EXP-NOT:   TST_r
; EXP:       BIT_rr
; EXP-NEXT:  BLT_cg %bb.
; EXP:       BR_cg %bb.
; EXP-NOT:   CMP
define i16 @cmp64_val_ssubov(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: cmp64_val_ssubov:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 44(SP), R2
; CHECK-NEXT:    mov 42(SP), R4
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    sub R0, R3
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R5
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R5
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB53_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB53_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB53_3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB53_2
;
; OPT-LABEL: cmp64_val_ssubov:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R5
; OPT-NEXT:    sub R4, R5
; OPT-NEXT:    sbc R0
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 0(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R0
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sub R2, R4
; OPT-NEXT:    xor R1, R4
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    bit R1, R4
; OPT-NEXT:    bge .LBB53_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB53_3
; OPT-NEXT:  .LBB53_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB53_3:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = call { i64, i1 } @llvm.ssub.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %v to i16
  ret i16 %z
}

; --- сдвиги i64 (E3.12, PDP11-STATE.md §4; §8.2): цепочки из 4 звеньев ----
; Величина 1 — цепочка; 16/32/48 — пересылка слов (sra — знак «tst; sxt» в
; q старших слов); 33 — пересылка + псевдо i32. sext/zext i32 -> i64, trunc
; i64 -> i32, bswap i64 (generic: SWAB слов + обмен).

declare i64 @llvm.bswap.i64(i64)

; CHECK-LABEL: shl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V5]]
; MIR-NEXT:  $r2 = COPY [[V6]]
; MIR-NEXT:  $r3 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: shl_c1
; EXP:      $r3 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  $r1 = ROL_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r2 = ROL_r $r2, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r3 = ROL_r $r3, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3

define i64 @shl_c1(i64 %x) nounwind {
  %r = shl i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: sra_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 0c        asr R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: sra_c1
; EXP:      $r3 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r3 = ASR_r $r3, implicit-def $psw
; EXP-NEXT:  $r2 = ROR_r $r2, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r1 = ROR_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r0 = ROR_r $r0, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @sra_c1(i64 %x) nounwind {
  %r = ashr i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: srl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: srl_c1
; EXP:      $r3 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  CLC_cg implicit-def $psw
; EXP-NEXT:  $r3 = ROR_r $r3, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r2 = ROR_r $r2, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r1 = ROR_r $r1, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r0 = ROR_r $r0, implicit-def $psw, implicit $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @srl_c1(i64 %x) nounwind {
  %r = lshr i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: shl_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c16>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c16
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: shl_c16
; EXP:      dead $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r3 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @shl_c16(i64 %x) nounwind {
  %r = shl i64 %x, 16
  ret i64 %r
}
; CHECK-LABEL: sra_c32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c32>:
; OBJ: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: sra_c32
; EXP:      $r1 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  dead $r2 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  dead $r2 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  TST_r $r1, implicit-def $psw
; EXP-NEXT:  $r3 = SXT_r implicit-def $psw, implicit $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @sra_c32(i64 %x) nounwind {
  %r = ashr i64 %x, 32
  ret i64 %r
}
; CHECK-LABEL: srl_c48:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c48:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c48>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c48
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: srl_c48
; EXP:      $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r1 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  dead $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  dead $r1 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r3 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  $r1 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @srl_c48(i64 %x) nounwind {
  %r = lshr i64 %x, 48
  ret i64 %r
}
; CHECK-LABEL: shl_c33:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R3
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c33:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R3
; OPT-NEXT:    mov 2(SP), R2
; OPT-NEXT:    asl R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c33>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c33
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: shl_c33
; EXP:      dead $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r0 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r3 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r2 = ASL_r $r2, implicit-def $psw
; EXP-NEXT:  $r3 = ROL_r $r3, implicit-def $psw, implicit $psw
; EXP-NEXT:  $r1 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  $r0 = MOV_rr $r1, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @shl_c33(i64 %x) nounwind {
  %r = shl i64 %x, 33
  ret i64 %r
}
; CHECK-LABEL: sext32_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext32_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext32_64>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext32_64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: sext32_64
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  TST_r $r1, implicit-def $psw
; EXP-NEXT:  $r3 = SXT_r implicit-def $psw, implicit $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @sext32_64(i32 %x) nounwind {
  %r = sext i32 %x to i64
  ret i64 %r
}
; CHECK-LABEL: zext32_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: zext32_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <zext32_64>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: zext32_64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: zext32_64
; EXP:      $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r3 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  $r2 = MOV_rr $r3, implicit-def $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @zext32_64(i32 %x) nounwind {
  %r = zext i32 %x to i64
  ret i64 %r
}
; CHECK-LABEL: trunc64_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: trunc64_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <trunc64_32>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: trunc64_32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; EXP-LABEL: name: trunc64_32
; EXP:      dead $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  dead $r0 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1


define i32 @trunc64_32(i64 %x) nounwind {
  %r = trunc i64 %x to i32
  ret i32 %r
}
; CHECK-LABEL: bswap64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    swab R2
; CHECK-NEXT:    swab R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: bswap64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    swab R0
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    swab R2
; OPT-NEXT:    mov 2(SP), R3
; OPT-NEXT:    swab R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <bswap64>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: c2 00        swab R2
; OBJ-NEXT: c3 00        swab R3
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: bswap64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SWAB_r [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SWAB_r [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = SWAB_r [[V6]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; EXP-LABEL: name: bswap64
; EXP:      $r0 = MOV_rm 6, $r6, 8, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  $r1 = MOV_rm 6, $r6, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  $r2 = MOV_rm 6, $r6, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; EXP-NEXT:  $r3 = MOV_rm 6, $r6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; EXP-NEXT:  $r0 = SWAB_r $r0, implicit-def dead $psw
; EXP-NEXT:  $r1 = SWAB_r $r1, implicit-def dead $psw
; EXP-NEXT:  $r2 = SWAB_r $r2, implicit-def dead $psw
; EXP-NEXT:  $r3 = SWAB_r $r3, implicit-def dead $psw
; EXP-NEXT:  RET implicit killed $r0, implicit killed $r1, implicit killed $r2, implicit killed $r3


define i64 @bswap64(i64 %x) nounwind {
  %r = call i64 @llvm.bswap.i64(i64 %x)
  ret i64 %r
}
