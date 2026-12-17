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
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

; Кодировки (objdump): add #1,R0 = c0 65 01 00 (доп. слово константы);
; adc R1/R2/R3 = 41/42/43 0b — одно слово; цепочка SUB/SBC: sub R1,R0 = 40 e0,
; sbc R1/R2/R3 = 81/82/83 0b (в sub_rr между командами цепочки — спиллы и
; перезагрузки MOV, флаг C они не трогают).
; OBJ:        <add_ri_w0>:
; OBJ:        c0 65 01 00  	add #1, R0
; OBJ-NEXT:   41 0b        	adc R1
; OBJ-NEXT:   42 0b        	adc R2
; OBJ-NEXT:   43 0b        	adc R3
; OBJ:        <sub_rr>:
; OBJ:        40 e0        	sub R1, R0
; OBJ:        81 0b        	sbc R1
; OBJ-NEXT:   82 0b        	sbc R2
; OBJ-NEXT:   83 0b        	sbc R3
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
