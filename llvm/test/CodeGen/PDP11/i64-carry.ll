; ШАГ E3.3 (PDP11-STATE.md §4): ПЕРЕНОС, РОЖДЁННЫЙ ВНУТРИ ADC (заём — внутри SBC).
;
; ADC однооперандная («dst += C»). Если перенос из младшего слова вносить в
; старшие слова ПОСЛЕ прибавления их собственных слагаемых, он теряется:
;   0x0000FFFFFFFFFFFF + 1:  наивно «add lo; add hi; adc w2; adc w3» даёт
;   0x00010000FFFF0000 (перенос из w1 потерян), верно — 0x0001000000000000.
; Поэтому цепочка §7.4 сначала разносит перенос по всем старшим словам и
; только затем прибавляет слагаемое очередного слова (i64.ll). Здесь данные
; подобраны так, чтобы перенос/заём рождался внутри самих ADC/SBC:
;   * 0xFFFF в слове, куда приходит перенос:  ADC даёт 0 и новый перенос;
;   * 0x7FFF + 0x8001 (граница знака слова):  ADD даёт 0x8000 и перенос.
;
; Ожидаемые результаты (слова перечислены от младшего w0 к старшему w3;
; значения вычислены моделью цепочки — R:\etc\temp\opencode\e33-sim.py):
;   add_k1:    0x0000FFFFFFFFFFFF + 1        = 0x0001000000000000
;              (перенос рождается в ADC w1 и ADC w2)
;   add_k11:   0x0000FFFFFFFFFFFF + 0x10001  = 0x0001000000010000
;              (в ADC w1 и w2 — затем «add #1, w1» без нового переноса)
;   sub_k1:    0x0001000000000000 − 1        = 0x0000FFFFFFFFFFFF
;              (заём рождается в SBC w1 и SBC w2)
;   add_rr_w12: a = w[7FFF,7FFF,FFFF,7FFF], b = w[8001,8001,8001,8001]
;              = 0x0001800100010000 (перенос в ADD w0, затем в ADC w2)
;   add_rr_w23: a = w[8000,7FFF,FFFF,7FFF], b = w[8001,8001,8001,8001]
;              = 0x0001800100010001
;   add_rr_all: 0xFFFFFFFFFFFFFFFF + 2       = 0x0000000000000001
;   sub_rr_w12: 0x0000000100000001 − 0x0000000200000002 = 0xFFFFFFFEFFFFFFFF
;   sub_rr_all: 1 − 0xFFFFFFFFFFFFFFFF       = 0x0000000000000002
; Данные приходят загрузками из глобалов (компилятору значения не известны);
; тест проверяет ПОСЛЕДОВАТЕЛЬНОСТЬ команд для этих случаев — на -O0, -O2 и
; в MIR сразу после ISel (полная цепочка из 10 команд для регистровой формы).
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
target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@a_k1    = global i64 281474976710655        ; 0x0000FFFFFFFFFFFF
@a_s1    = global i64 281474976710656        ; 0x0001000000000000
@a_r12   = global i64 9223372034707259391    ; 0x7FFFFFFF7FFF7FFF
@a_r23   = global i64 9223372034707259392    ; 0x7FFFFFFF7FFF8000
@b_r     = global i64 9223794255762391041    ; 0x8001800180018001
@a_rall  = global i64 -1                     ; 0xFFFFFFFFFFFFFFFF
@b_all   = global i64 2
@a_s12   = global i64 4294967297             ; 0x0000000100000001
@b_s12   = global i64 8589934594             ; 0x0000000200000002
@a_sall  = global i64 1
@b_sall  = global i64 -1

; +1: «add #1,w0; adc w1; adc w2; adc w3» — в ADC w1 и ADC w2 перенос
; рождается (0xFFFF + C → 0, C = 1).

; «add #1,w0; adc w1; adc w2; adc w3» — перенос рождается в ADC w1 и ADC w2.
; MIR-LABEL: name: add_k1
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
define i64 @add_k1() nounwind {
; CHECK-LABEL: add_k1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @#a_k1+6, R3
; CHECK-NEXT:    mov @#a_k1+4, R2
; CHECK-NEXT:    mov @#a_k1+2, R1
; CHECK-NEXT:    mov @#a_k1, R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_k1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @#a_k1+6, R3
; OPT-NEXT:    mov @#a_k1+4, R2
; OPT-NEXT:    mov @#a_k1+2, R1
; OPT-NEXT:    mov @#a_k1, R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    rts PC
  %a = load i64, ptr @a_k1
  %r = add i64 %a, 1
  ret i64 %r
}

; +0x10001: «add #1,w0; adc w1; adc w2; adc w3; add #1,w1; adc w2; adc w3».

; «add #1,w0; adc w1; adc w2; adc w3; add #1,w1; adc w2; adc w3».
; MIR-LABEL: name: add_k11
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_ir %{{[0-9]+}}, 1, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
define i64 @add_k11() nounwind {
; CHECK-LABEL: add_k11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @#a_k1+6, R3
; CHECK-NEXT:    mov @#a_k1+4, R2
; CHECK-NEXT:    mov @#a_k1+2, R1
; CHECK-NEXT:    mov @#a_k1, R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: add_k11:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @#a_k1+6, R3
; OPT-NEXT:    mov @#a_k1+4, R2
; OPT-NEXT:    mov @#a_k1+2, R1
; OPT-NEXT:    mov @#a_k1, R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    rts PC
  %a = load i64, ptr @a_k1
  %r = add i64 %a, 65537
  ret i64 %r
}

; −1 → «add #-1,w0; adc w1; adc w2; adc w3»: 0 − 1 = 0xFFFF даёт перенос,
; в ADC w1 и ADC w2 он рождается снова (0xFFFF + 1 → 0).

; «x − 1» приходит как ADD64I {−1,0,0,0}: add #-1,w0 (0xFFFF + 1 даёт перенос),
; adc w1, adc w2 — перенос рождается внутри ADC (для вычитания это заём).
; MIR-LABEL: name: sub_k1
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_ir %{{[0-9]+}}, -1, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
define i64 @sub_k1() nounwind {
; CHECK-LABEL: sub_k1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @#a_s1+6, R3
; CHECK-NEXT:    mov @#a_s1+4, R2
; CHECK-NEXT:    mov @#a_s1+2, R1
; CHECK-NEXT:    mov @#a_s1, R0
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
; OPT-LABEL: sub_k1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @#a_s1+6, R3
; OPT-NEXT:    mov @#a_s1+4, R2
; OPT-NEXT:    mov @#a_s1+2, R1
; OPT-NEXT:    mov @#a_s1, R0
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
  %a = load i64, ptr @a_s1
  %r = sub i64 %a, 1
  ret i64 %r
}

; Регистровая форма: «add b0,a0; adc a1; adc a2; adc a3; add b1,a1; adc a2;
; adc a3; add b2,a2; adc a3; add b3,a3».

; Полная цепочка из 10 команд — порядок §7.4: перенос разносится по всем
; старшим словам, затем прибавляется слагаемое слова 1 и т.д.
; MIR-LABEL: name: add_rr_w12
; MIR:       %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = ADD_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NOT:   SETCC
define i64 @add_rr_w12() nounwind {
; CHECK-LABEL: add_rr_w12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#a_r12+6, R3
; CHECK-NEXT:    mov @#a_r12+4, R2
; CHECK-NEXT:    mov @#a_r12+2, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#a_r12, R0
; CHECK-NEXT:    mov @#b_r+6, R4
; CHECK-NEXT:    mov @#b_r+4, R5
; CHECK-NEXT:    mov @#b_r+2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#b_r, R1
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
; OPT-LABEL: add_rr_w12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov @#b_r+6, R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_r+4, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_r+2, R5
; OPT-NEXT:    mov @#b_r, R4
; OPT-NEXT:    mov @#a_r12+6, R3
; OPT-NEXT:    mov @#a_r12+4, R2
; OPT-NEXT:    mov @#a_r12+2, R1
; OPT-NEXT:    mov @#a_r12, R0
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
  %a = load i64, ptr @a_r12
  %b = load i64, ptr @b_r
  %r = add i64 %a, %b
  ret i64 %r
}

define i64 @add_rr_w23() nounwind {
; CHECK-LABEL: add_rr_w23:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#a_r23+6, R3
; CHECK-NEXT:    mov @#a_r23+4, R2
; CHECK-NEXT:    mov @#a_r23+2, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#a_r23, R0
; CHECK-NEXT:    mov @#b_r+6, R4
; CHECK-NEXT:    mov @#b_r+4, R5
; CHECK-NEXT:    mov @#b_r+2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#b_r, R1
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
; OPT-LABEL: add_rr_w23:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov @#b_r+6, R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_r+4, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_r+2, R5
; OPT-NEXT:    mov @#b_r, R4
; OPT-NEXT:    mov @#a_r23+6, R3
; OPT-NEXT:    mov @#a_r23+4, R2
; OPT-NEXT:    mov @#a_r23+2, R1
; OPT-NEXT:    mov @#a_r23, R0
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
  %a = load i64, ptr @a_r23
  %b = load i64, ptr @b_r
  %r = add i64 %a, %b
  ret i64 %r
}

define i64 @add_rr_all() nounwind {
; CHECK-LABEL: add_rr_all:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#a_rall+6, R3
; CHECK-NEXT:    mov @#a_rall+4, R2
; CHECK-NEXT:    mov @#a_rall+2, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#a_rall, R0
; CHECK-NEXT:    mov @#b_all+6, R4
; CHECK-NEXT:    mov @#b_all+4, R5
; CHECK-NEXT:    mov @#b_all+2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#b_all, R1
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
; OPT-LABEL: add_rr_all:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov @#b_all+6, R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_all+4, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_all+2, R5
; OPT-NEXT:    mov @#b_all, R4
; OPT-NEXT:    mov @#a_rall+6, R3
; OPT-NEXT:    mov @#a_rall+4, R2
; OPT-NEXT:    mov @#a_rall+2, R1
; OPT-NEXT:    mov @#a_rall, R0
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
  %a = load i64, ptr @a_rall
  %b = load i64, ptr @b_all
  %r = add i64 %a, %b
  ret i64 %r
}

; «sub b0,a0; sbc a1; sbc a2; sbc a3; sub b1,a1; …» — заём внутри SBC.

; «sub b0,a0; sbc a1; sbc a2; sbc a3; sub b1,a1; sbc a2; sbc a3; sub b2,a2;
; sbc a3; sub b3,a3» — заём рождается внутри SBC.
; MIR-LABEL: name: sub_rr_w12
; MIR:       %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SBC_r %{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-NEXT:  %{{[0-9]+}}:gr16alloc = SUB_rr %{{[0-9]+}}, %{{[0-9]+}}, implicit-def $psw
define i64 @sub_rr_w12() nounwind {
; CHECK-LABEL: sub_rr_w12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#a_s12+6, R3
; CHECK-NEXT:    mov @#a_s12+4, R2
; CHECK-NEXT:    mov @#a_s12+2, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#a_s12, R0
; CHECK-NEXT:    mov @#b_s12+6, R4
; CHECK-NEXT:    mov @#b_s12+4, R5
; CHECK-NEXT:    mov @#b_s12+2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#b_s12, R1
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
; OPT-LABEL: sub_rr_w12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov @#b_s12+6, R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_s12+4, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_s12+2, R5
; OPT-NEXT:    mov @#b_s12, R4
; OPT-NEXT:    mov @#a_s12+6, R3
; OPT-NEXT:    mov @#a_s12+4, R2
; OPT-NEXT:    mov @#a_s12+2, R1
; OPT-NEXT:    mov @#a_s12, R0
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
  %a = load i64, ptr @a_s12
  %b = load i64, ptr @b_s12
  %r = sub i64 %a, %b
  ret i64 %r
}

define i64 @sub_rr_all() nounwind {
; CHECK-LABEL: sub_rr_all:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#a_sall+6, R3
; CHECK-NEXT:    mov @#a_sall+4, R2
; CHECK-NEXT:    mov @#a_sall+2, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#a_sall, R0
; CHECK-NEXT:    mov @#b_sall+6, R4
; CHECK-NEXT:    mov @#b_sall+4, R5
; CHECK-NEXT:    mov @#b_sall+2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#b_sall, R1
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
; OPT-LABEL: sub_rr_all:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov @#b_sall+6, R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_sall+4, R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @#b_sall+2, R5
; OPT-NEXT:    mov @#b_sall, R4
; OPT-NEXT:    mov @#a_sall+6, R3
; OPT-NEXT:    mov @#a_sall+4, R2
; OPT-NEXT:    mov @#a_sall+2, R1
; OPT-NEXT:    mov @#a_sall, R0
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
  %a = load i64, ptr @a_sall
  %b = load i64, ptr @b_sall
  %r = sub i64 %a, %b
  ret i64 %r
}
