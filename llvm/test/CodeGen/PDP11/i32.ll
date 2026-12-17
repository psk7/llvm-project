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
