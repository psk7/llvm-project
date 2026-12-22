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
;     его в копию) заменяет маркер — значение сравнения до E3.5 честно
;     отклоняется, а для ветви копия мертва;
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
; MIR:       BRCC_rr 363, [[AHI]], [[BHI]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 383, [[AHI]], [[BHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 357, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_rr 387, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 387, %{{[0-9]+}}, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_ir 363, 1, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 383, 1, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 365, 1, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_r 365, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 357, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 357, -2, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_ir 387, 32767, [[AHI:%[0-9]+]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 387, -1, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_ir 387, -32768, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_r 387, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_ir 363, 4660, [[AHI:%[0-9]+]], [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 383, 4660, [[AHI]], [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_ir 365, 22137, %{{[0-9]+}}, [[F]], implicit-def $psw, implicit $psw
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
; MIR-NEXT:  BRCC_ir 383, -1,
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
; MIR-NEXT:  BRCC_r 359, killed %{{[0-9]+}}, %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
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
; MIR:       BRCC_rr 357, %{{[0-9]+}}, %{{[0-9]+}}, [[T:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 365, %{{[0-9]+}}, %{{[0-9]+}}, [[O:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 357, %{{[0-9]+}}, %{{[0-9]+}}, [[T]], implicit-def $psw, implicit $psw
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
; MIR:       BRCC_rr 365, %{{[0-9]+}}, %{{[0-9]+}}, [[F:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 357, %{{[0-9]+}}, %{{[0-9]+}}, [[O:%bb.[0-9]+]], implicit-def $psw, implicit $psw
; MIR-NOT:   BRCC
; MIR:       BRCC_rr 357, %{{[0-9]+}}, %{{[0-9]+}}, [[O]], implicit-def $psw, implicit $psw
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
