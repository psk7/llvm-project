; Беззнаковое деление и остаток i16 — всегда libcall __udivhi3/__umodhi3
; (PDP11.md §8.3): команда DIV ЗНАКОВАЯ (частное > 32767 не представимо,
; делимое пары не расширено знаком), поэтому udiv/urem при +eis остаются
; вызовами — код с +eis побайтово равен коду процессора по умолчанию
; (проверяется diff'ом ассемблерного вывода), команды div нет вовсе.
;
; Что остаётся генерическим (DAGCombiner, не зависит от цели):
;   * «x u% 2^k» → «x & (2^k − 1)» (BIC_irmask) на -O2, на -O0 — вызов;
;   * «(x u% 2^k) == 0» → та же маска, без вызова (только на -O2);
;   * «x u/ 2^k» остаётся вызовом (сдвиг вправо — libcall __lshrhi3 до
;     E3.10, генерик его не строит: BuildUDIV закрыт — mulh нет).
; Знаковое деление — div-eis.ll.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером, листинг objdump побайтово равен листингу объекта,
; полученного напрямую.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Эквивалентность по feature: с +eis код побайтово равен коду CPU по
; умолчанию (у команды DIV нет беззнаковой формы — udiv/urem всегда
; libcall'ы); проверено на -O0 и -O2 в обоих пайплайнах.
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O0 -verify-machineinstrs -filetype=asm -o %t.def0.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis0.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -filetype=asm -o %t.def.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -enable-new-pm -filetype=asm -o %t.def2.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -filetype=asm -o %t.eis2.s %s
; RUN: diff --strip-trailing-cr %t.def0.s %t.eis0.s
; RUN: diff --strip-trailing-cr %t.def.s %t.eis.s
; RUN: diff --strip-trailing-cr %t.def2.s %t.eis2.s
; NOW (+eis): команды div нет ни в одной функции — беззнаковое деление
; всегда libcall (на -O2 «x u% 8» и «(x u% 8) == 0» — маска, без вызова).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 7
@out = global i16 0

declare i16 @ext(i16)

define i16 @udiv_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: udiv_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udiv_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = udiv i16 %a, %b
  ret i16 %q
}

define i16 @urem_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: urem_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: urem_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = urem i16 %a, %b
  ret i16 %r
}

; Частное и остаток от одной пары операндов: DAGCombiner объединяет их в
; udivrem (узел с двумя результатами), узел раскрывается в те же два вызова.
define i16 @udivrem_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: udivrem_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udivrem_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = udiv i16 %a, %b
  %r = urem i16 %a, %b
  %s = add i16 %q, %r
  ret i16 %s
}

define i16 @udiv_c3(i16 %a) nounwind {
; CHECK-LABEL: udiv_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udiv_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = udiv i16 %a, 3
  ret i16 %q
}

define i16 @urem_c10(i16 %a) nounwind {
; CHECK-LABEL: urem_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #12, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: urem_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #12, @R1
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = urem i16 %a, 10
  ret i16 %r
}

define i16 @udivrem_c10(i16 %a) nounwind {
; CHECK-LABEL: udivrem_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #12, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #12, @R2
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udivrem_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #12, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #12, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = udiv i16 %a, 10
  %r = urem i16 %a, 10
  %s = add i16 %q, %r
  ret i16 %s
}

; Степень двойки: «x u% 8» = «x & 7» (BIC #177770) на -O2; на -O0 — вызов.
define i16 @urem_c8(i16 %a) nounwind {
; CHECK-LABEL: urem_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177770, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: urem_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177770, R0
; OPT-NEXT:    rts PC
  %r = urem i16 %a, 8
  ret i16 %r
}

define i16 @urem_eq8(i16 %a) nounwind {
; CHECK-LABEL: urem_eq8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    bit #7, R0
; CHECK-NEXT:    beq .LBB7_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB7_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_2
;
; OPT-LABEL: urem_eq8:
; OPT:       ; %bb.0:
; OPT-NEXT:    bit #7, R0
; OPT-NEXT:    bne .LBB7_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB7_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %r = urem i16 %a, 8
  %c = icmp eq i16 %r, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; Не степень двойки: проверка делимости — вызов __umodhi3 и сравнение.
define i16 @urem_eq10(i16 %a) nounwind {
; CHECK-LABEL: urem_eq10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #12, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB8_3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_2
;
; OPT-LABEL: urem_eq10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #12, @R1
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB8_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB8_3
; OPT-NEXT:  .LBB8_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB8_3:
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = urem i16 %a, 10
  %c = icmp eq i16 %r, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

define signext i8 @udiv_i8(i8 %a, i8 %b) nounwind {
; CHECK-LABEL: udiv_i8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    bic #177400, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udiv_i8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    movb 10(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = zext i8 %a to i16
  %y = zext i8 %b to i16
  %q = udiv i16 %x, %y
  %t = trunc i16 %q to i8
  ret i8 %t
}

define i16 @udiv_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: udiv_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udiv_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = load i16, ptr %p, align 1
  %q = udiv i16 %x, %b
  ret i16 %q
}

define i16 @udiv_press(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
; CHECK-LABEL: udiv_press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: udiv_press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = udiv i16 %a, %b
  %r = urem i16 %c, %d
  %s = add i16 %q, %r
  ret i16 %s
}

; NOW — в каждой функции ни одной команды div.
; NOW-LABEL: udiv_rr:
; NOW-NOT:   div{{ }}
; NOW-LABEL: urem_rr:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udivrem_rr:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udiv_c3:
; NOW-NOT:   div{{ }}
; NOW-LABEL: urem_c10:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udivrem_c10:
; NOW-NOT:   div{{ }}
; NOW-LABEL: urem_c8:
; NOW-NOT:   div{{ }}
; NOW-LABEL: urem_eq8:
; NOW-NOT:   div{{ }}
; NOW-LABEL: urem_eq10:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udiv_i8:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udiv_mem:
; NOW-NOT:   div{{ }}
; NOW-LABEL: udiv_press:
; NOW-NOT:   div{{ }}

; Кодировки вызовов беззнакового деления: «jsr PC, __udivhi3» / «jsr PC,
; __umodhi3» (относительная релокация R_PDP11_PC16 на символ).
; OBJ: <udiv_rr>:
; OBJ: 89 10   mov R2, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ: <urem_rr>:
; OBJ: 89 10   mov R2, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __umodhi3
; OBJ: <udivrem_rr>:
; OBJ: c9 10   mov R3, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __umodhi3
