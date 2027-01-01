; СЛОЖЕНИЕ/ВЫЧИТАНИЕ С ПЕРЕПОЛНЕНИЕМ i16/i32/i64 (llvm.{s,u}{add,sub}.with.
; overflow; шаг E3.14 -- финализация E3: «всё, что остаётся generic-раскладкой
; -- корректность, не качество»; оптимизация -- E4). Generic-раскладки LLVM
; над целевыми формами:
;   * значение -- ADD и ADC, SUB и SBC (i32/i64 -- цепочки E3.3, §7.4;
;     «adc» -- однословная, поэтому перенос младших слов проводится через
;     все старшие до сложения следующего слова);
;   * флаг -- unsigned: перенос старшего слова (setcc ult -- цепочка E3.4 или
;     ромб E3.5), signed: знак («(a ^ r) & (b ^ r) < 0», «(a ^ b) & (r ^ a)
;     < 0» -- те же сравнения i16);
;   * использование флага: значение (zext i1 -> i16) и ветвление; второй
;     операнд -- константа 7.
;
; Что закреплено (CHECK -O0 / OPT -O2, оба пайплайна): тело каждой функции;
; OBJ -- объект -O0; двойная проверка синтаксиса. Код от features не зависит
; (сдвигов нет). Частично те же формы закреплены i32.ll (br_uaddov,
; cmp_val_uaddov) и i64.ll (cmp64_val_ssubov).

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым
; объектом.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

; --- i16: sadd / uadd / ssub / usub -- значение, флаг, ветвь, константа ---------

declare { i16, i1 } @llvm.sadd.with.overflow.i16(i16, i16)

; CHECK-LABEL: sadd16_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sadd16_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd16_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @sadd16_v(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.sadd.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

; CHECK-LABEL: sadd16_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB1_6
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_2:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB1_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_4:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_4
; CHECK-NEXT: .LBB1_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_2

; OPT-LABEL: sadd16_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    blt .LBB1_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R4, R3
; OPT-NEXT: .LBB1_2:
; OPT-NEXT:    tst R2
; OPT-NEXT:    blt .LBB1_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT: .LBB1_4:
; OPT-NEXT:    xor R3, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd16_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 23 05        blt {{[0-7]+}} <sadd16_f+0x6e>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <sadd16_f+0x64>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <sadd16_f+0x50>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: dc 01        br {{[0-7]+}} <sadd16_f+0x30>
define i16 @sadd16_f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.sadd.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: sadd16_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB2_6
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_2:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB2_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_4:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB2_8
; CHECK-NEXT:    br .LBB2_7
; CHECK-NEXT: .LBB2_5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_4
; CHECK-NEXT: .LBB2_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_2
; CHECK-NEXT: .LBB2_7:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_8:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sadd16_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov R0, R5
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bge .LBB2_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    tst R2
; OPT-NEXT:    bge .LBB2_5
; OPT-NEXT: .LBB2_2:
; OPT-NEXT:    xor R3, R1
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    bne .LBB2_6
; OPT-NEXT: .LBB2_3:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB2_7
; OPT-NEXT: .LBB2_4:
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    tst R2
; OPT-NEXT:    blt .LBB2_2
; OPT-NEXT: .LBB2_5:
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    xor R3, R1
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    beq .LBB2_3
; OPT-NEXT: .LBB2_6:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB2_7:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd16_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 22 05        blt {{[0-7]+}} <sadd16_b+0x6c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0d 05        blt {{[0-7]+}} <sadd16_b+0x62>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 12 02        bne {{[0-7]+}} <sadd16_b+0x84>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <sadd16_b+0x76>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f2 01        br {{[0-7]+}} <sadd16_b+0x50>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: dd 01        br {{[0-7]+}} <sadd16_b+0x30>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @sadd16_b(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.sadd.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: sadd16_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB3_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB3_2

; OPT-LABEL: sadd16_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    add #7, R1
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bge .LBB3_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd16_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0b 05        blt {{[0-7]+}} <sadd16_c+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <sadd16_c+0x2c>
define i16 @sadd16_c(i16 %a) nounwind {
  %r = call { i16, i1 } @llvm.sadd.with.overflow.i16(i16 %a, i16 7)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i16, i1 } @llvm.uadd.with.overflow.i16(i16, i16)

; CHECK-LABEL: uadd16_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: uadd16_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd16_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @uadd16_v(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.uadd.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

; CHECK-LABEL: uadd16_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB5_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB5_2

; OPT-LABEL: uadd16_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcc .LBB5_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd16_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0b 87        bcs {{[0-7]+}} <uadd16_f+0x3c>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <uadd16_f+0x2e>
define i16 @uadd16_f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.uadd.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: uadd16_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB6_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB6_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB6_5
; CHECK-NEXT:    br .LBB6_4
; CHECK-NEXT: .LBB6_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_2
; CHECK-NEXT: .LBB6_4:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_5:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: uadd16_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcc .LBB6_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bne .LBB6_4
; OPT-NEXT: .LBB6_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_3:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    beq .LBB6_2
; OPT-NEXT: .LBB6_4:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd16_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0a 87        bcs {{[0-7]+}} <uadd16_b+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 0d 02        bne {{[0-7]+}} <uadd16_b+0x52>
; OBJ-NEXT: 05 01        br {{[0-7]+}} <uadd16_b+0x44>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f5 01        br {{[0-7]+}} <uadd16_b+0x2e>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @uadd16_b(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.uadd.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: uadd16_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB7_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_2

; OPT-LABEL: uadd16_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    add #7, R1
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcc .LBB7_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd16_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0b 87        bcs {{[0-7]+}} <uadd16_c+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <uadd16_c+0x2c>
define i16 @uadd16_c(i16 %a) nounwind {
  %r = call { i16, i1 } @llvm.uadd.with.overflow.i16(i16 %a, i16 7)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i16, i1 } @llvm.ssub.with.overflow.i16(i16, i16)

; CHECK-LABEL: ssub16_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ssub16_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub16_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ssub16_v(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.ssub.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

; CHECK-LABEL: ssub16_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB9_6
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_2:
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB9_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_4:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB9_4
; CHECK-NEXT: .LBB9_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB9_2

; OPT-LABEL: ssub16_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    cmp R1, R4
; OPT-NEXT:    blt .LBB9_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT: .LBB9_2:
; OPT-NEXT:    sub R4, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    blt .LBB9_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov R3, R2
; OPT-NEXT: .LBB9_4:
; OPT-NEXT:    xor R2, R0
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub16_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 22 05        blt {{[0-7]+}} <ssub16_f+0x6c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <ssub16_f+0x62>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <ssub16_f+0x4e>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: dd 01        br {{[0-7]+}} <ssub16_f+0x30>
define i16 @ssub16_f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.ssub.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: ssub16_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB10_6
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_2:
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB10_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_4:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB10_8
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_4
; CHECK-NEXT: .LBB10_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_2
; CHECK-NEXT: .LBB10_7:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB10_8:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ssub16_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    cmp R0, R4
; OPT-NEXT:    bge .LBB10_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    sub R4, R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB10_5
; OPT-NEXT: .LBB10_2:
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    bne .LBB10_6
; OPT-NEXT: .LBB10_3:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB10_7
; OPT-NEXT: .LBB10_4:
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    sub R4, R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    blt .LBB10_2
; OPT-NEXT: .LBB10_5:
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    cmp #1, R1
; OPT-NEXT:    beq .LBB10_3
; OPT-NEXT: .LBB10_6:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB10_7:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub16_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 21 05        blt {{[0-7]+}} <ssub16_b+0x6a>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 05        blt {{[0-7]+}} <ssub16_b+0x60>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 12 02        bne {{[0-7]+}} <ssub16_b+0x82>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <ssub16_b+0x74>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f2 01        br {{[0-7]+}} <ssub16_b+0x4e>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: de 01        br {{[0-7]+}} <ssub16_b+0x30>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ssub16_b(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.ssub.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: ssub16_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add #-7, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB11_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB11_2

; OPT-LABEL: ssub16_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    add #-7, R3
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blt .LBB11_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB11_2:
; OPT-NEXT:    xor R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub16_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 65 f9 ff  add #177771, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <ssub16_c+0x40>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <ssub16_c+0x2c>
define i16 @ssub16_c(i16 %a) nounwind {
  %r = call { i16, i1 } @llvm.ssub.with.overflow.i16(i16 %a, i16 7)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i16, i1 } @llvm.usub.with.overflow.i16(i16, i16)

; CHECK-LABEL: usub16_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: usub16_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub16_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @usub16_v(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.usub.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

; CHECK-LABEL: usub16_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_2

; OPT-LABEL: usub16_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    sub R1, R2
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB13_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB13_3
; OPT-NEXT: .LBB13_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB13_3:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub16_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0b 82        bhi {{[0-7]+}} <usub16_f+0x3c>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <usub16_f+0x2e>
define i16 @usub16_f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.usub.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: usub16_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB14_5
; CHECK-NEXT:    br .LBB14_4
; CHECK-NEXT: .LBB14_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_2
; CHECK-NEXT: .LBB14_4:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB14_5:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: usub16_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    sub R1, R2
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB14_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bne .LBB14_4
; OPT-NEXT: .LBB14_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB14_5
; OPT-NEXT: .LBB14_3:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    beq .LBB14_2
; OPT-NEXT: .LBB14_4:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB14_5:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub16_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0a 82        bhi {{[0-7]+}} <usub16_b+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 0d 02        bne {{[0-7]+}} <usub16_b+0x52>
; OBJ-NEXT: 05 01        br {{[0-7]+}} <usub16_b+0x44>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f5 01        br {{[0-7]+}} <usub16_b+0x2e>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @usub16_b(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.usub.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: usub16_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add #-7, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB15_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_2

; OPT-LABEL: usub16_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    add #-7, R1
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    blos .LBB15_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB15_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub16_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 65 f9 ff  add #177771, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0b 82        bhi {{[0-7]+}} <usub16_c+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <usub16_c+0x2c>
define i16 @usub16_c(i16 %a) nounwind {
  %r = call { i16, i1 } @llvm.usub.with.overflow.i16(i16 %a, i16 7)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; --- i32 ----------------------------------------------------------------------------

declare { i32, i1 } @llvm.sadd.with.overflow.i32(i32, i32)

; CHECK-LABEL: sadd32_v:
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

; OPT-LABEL: sadd32_v:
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

; OBJ-LABEL: {{[0-9a-f]+}} <sadd32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @sadd32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.sadd.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: sadd32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 24(SP), R2
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    com R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB17_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB17_2

; OPT-LABEL: sadd32_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    com R0
; OPT-NEXT:    bit R0, R2
; OPT-NEXT:    bge .LBB17_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB17_3
; OPT-NEXT: .LBB17_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB17_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: c1 60        add R3, R1
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0c 05        blt {{[0-7]+}} <sadd32_f+0x56>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <sadd32_f+0x46>
define i16 @sadd32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.sadd.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: sadd32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB18_2
; CHECK-NEXT:    br .LBB18_1
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB18_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sadd32_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    bic R1, R2
; OPT-NEXT:    cmp #-1, R2
; OPT-NEXT:    blt .LBB18_2
; OPT-NEXT:       ; %bb.1:                                ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB18_3
; OPT-NEXT: .LBB18_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB18_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: c0 25 ff ff  cmp #177777, R0
; OBJ-NEXT: 07 05        blt {{[0-7]+}} <sadd32_b+0x3a>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sadd32_b+0x2e>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @sadd32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.sadd.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: sadd32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    add #7, R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    com R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB19_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB19_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB19_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_2

; OPT-LABEL: sadd32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add #7, R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    com R0
; OPT-NEXT:    bit R0, R1
; OPT-NEXT:    bge .LBB19_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB19_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: c1 65 07 00  add #7, R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0b 05        blt {{[0-7]+}} <sadd32_c+0x48>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <sadd32_c+0x3a>
define i16 @sadd32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.sadd.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i32, i1 } @llvm.uadd.with.overflow.i32(i32, i32)

; CHECK-LABEL: uadd32_v:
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

; OPT-LABEL: uadd32_v:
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

; OBJ-LABEL: {{[0-9a-f]+}} <uadd32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @uadd32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: uadd32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R3
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_6
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB21_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB21_6
; CHECK-NEXT: .LBB21_4:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB21_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB21_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB21_5

; OPT-LABEL: uadd32_f:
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
; OPT-NEXT:    bcc .LBB21_2
; OPT-NEXT: .LBB21_1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    br .LBB21_4
; OPT-NEXT: .LBB21_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB21_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcs .LBB21_1
; OPT-NEXT: .LBB21_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 87        bcs {{[0-7]+}} <uadd32_f+0x7c>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <uadd32_f+0x64>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 87        bcs {{[0-7]+}} <uadd32_f+0x7c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <uadd32_f+0x6c>
define i16 @uadd32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: uadd32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB22_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB22_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB22_4
; CHECK-NEXT:    br .LBB22_5
; CHECK-NEXT: .LBB22_4:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB22_5:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: uadd32_b:
; OPT:       ; %bb.0:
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
; OPT-NEXT:    blos .LBB22_2
; OPT-NEXT: .LBB22_1:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB22_5
; OPT-NEXT: .LBB22_2:
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcs .LBB22_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcc .LBB22_1
; OPT-NEXT: .LBB22_4:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT: .LBB22_5:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 15 82        bhi {{[0-7]+}} <uadd32_b+0x66>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 87        bcs {{[0-7]+}} <uadd32_b+0x56>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 87        bcs {{[0-7]+}} <uadd32_b+0x56>
; OBJ-NEXT: 08 01        br {{[0-7]+}} <uadd32_b+0x66>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @uadd32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: uadd32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #7, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB23_6
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB23_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB23_6
; CHECK-NEXT: .LBB23_4:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB23_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB23_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB23_5

; OPT-LABEL: uadd32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    add #7, R4
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    adc R5
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bcc .LBB23_2
; OPT-NEXT: .LBB23_1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB23_4
; OPT-NEXT: .LBB23_2:
; OPT-NEXT:    cmp R5, R3
; OPT-NEXT:    bhi .LBB23_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB23_1
; OPT-NEXT: .LBB23_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c1 65 07 00  add #7, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 16 87        bcs {{[0-7]+}} <uadd32_c+0x6c>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <uadd32_c+0x58>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0a 87        bcs {{[0-7]+}} <uadd32_c+0x6c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f5 01        br {{[0-7]+}} <uadd32_c+0x60>
define i16 @uadd32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i32, i1 } @llvm.ssub.with.overflow.i32(i32, i32)

; CHECK-LABEL: ssub32_v:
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

; OPT-LABEL: ssub32_v:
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

; OBJ-LABEL: {{[0-9a-f]+}} <ssub32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 e0        sub R3, R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @ssub32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.ssub.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: ssub32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 24(SP), R2
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB25_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB25_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB25_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB25_2

; OPT-LABEL: ssub32_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    bit R2, R1
; OPT-NEXT:    bge .LBB25_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB25_3
; OPT-NEXT: .LBB25_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB25_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: c1 e0        sub R3, R1
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 83 e0        sub R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0c 05        blt {{[0-7]+}} <ssub32_f+0x54>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <ssub32_f+0x44>
define i16 @ssub32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.ssub.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: ssub32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB26_2
; CHECK-NEXT:    br .LBB26_1
; CHECK-NEXT: .LBB26_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB26_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ssub32_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    sub R2, R3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sub R1, R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    com R2
; OPT-NEXT:    bic R2, R0
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    blt .LBB26_2
; OPT-NEXT:       ; %bb.1:                                ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB26_3
; OPT-NEXT: .LBB26_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB26_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c1 e0        sub R3, R1
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 83 e0        sub R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: c0 25 ff ff  cmp #177777, R0
; OBJ-NEXT: 07 05        blt {{[0-7]+}} <ssub32_b+0x3c>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ssub32_b+0x30>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ssub32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.ssub.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: ssub32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    add #-7, R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add #-1, R2
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB27_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB27_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB27_2

; OPT-LABEL: ssub32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add #-7, R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    add #-1, R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    bit R0, R1
; OPT-NEXT:    bge .LBB27_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB27_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: c1 65 f9 ff  add #177771, R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: c2 65 ff ff  add #177777, R2
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0b 05        blt {{[0-7]+}} <ssub32_c+0x4a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f4 01        br {{[0-7]+}} <ssub32_c+0x3c>
define i16 @ssub32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.ssub.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i32, i1 } @llvm.usub.with.overflow.i32(i32, i32)

; CHECK-LABEL: usub32_v:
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

; OPT-LABEL: usub32_v:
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

; OBJ-LABEL: {{[0-9a-f]+}} <usub32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 e0        sub R3, R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @usub32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.usub.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: usub32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R3
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB29_6
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB29_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB29_6
; CHECK-NEXT: .LBB29_4:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB29_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB29_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB29_5

; OPT-LABEL: usub32_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    sbc R5
; OPT-NEXT:    sub R0, R5
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blos .LBB29_2
; OPT-NEXT: .LBB29_1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    br .LBB29_4
; OPT-NEXT: .LBB29_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB29_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB29_1
; OPT-NEXT: .LBB29_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 82        bhi {{[0-7]+}} <usub32_f+0x7c>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 87        bcs {{[0-7]+}} <usub32_f+0x64>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 82        bhi {{[0-7]+}} <usub32_f+0x7c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <usub32_f+0x6c>
define i16 @usub32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.usub.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: usub32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB30_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB30_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB30_4
; CHECK-NEXT:    br .LBB30_5
; CHECK-NEXT: .LBB30_4:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB30_5:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: usub32_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    sub R3, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB30_2
; OPT-NEXT: .LBB30_1:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB30_5
; OPT-NEXT: .LBB30_2:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB30_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB30_1
; OPT-NEXT: .LBB30_4:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT: .LBB30_5:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 15 87        bcs {{[0-7]+}} <usub32_b+0x66>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 82        bhi {{[0-7]+}} <usub32_b+0x56>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 82        bhi {{[0-7]+}} <usub32_b+0x56>
; OBJ-NEXT: 08 01        br {{[0-7]+}} <usub32_b+0x66>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @usub32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.usub.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: usub32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #7, R3
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB31_6
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB31_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB31_6
; CHECK-NEXT: .LBB31_4:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB31_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB31_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB31_5

; OPT-LABEL: usub32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #7, R4
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    sbc R5
; OPT-NEXT:    sub R0, R5
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blos .LBB31_2
; OPT-NEXT: .LBB31_1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    br .LBB31_4
; OPT-NEXT: .LBB31_2:
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB31_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB31_1
; OPT-NEXT: .LBB31_4:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c3 15 07 00  mov #7, R3
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 82        bhi {{[0-7]+}} <usub32_c+0x78>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 87        bcs {{[0-7]+}} <usub32_c+0x60>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 82        bhi {{[0-7]+}} <usub32_c+0x78>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <usub32_c+0x68>
define i16 @usub32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.usub.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; --- i64 ----------------------------------------------------------------------------

declare { i64, i1 } @llvm.sadd.with.overflow.i64(i64, i64)

; CHECK-LABEL: sadd64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sadd64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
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
; OPT-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @sadd64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.sadd.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: sadd64_f:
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
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    com R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB33_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB33_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB33_3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB33_2

; OPT-LABEL: sadd64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R5
; OPT-NEXT:    add R3, R5
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    xor R1, R3
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    com R1
; OPT-NEXT:    bit R1, R3
; OPT-NEXT:    bge .LBB33_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB33_3
; OPT-NEXT: .LBB33_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB33_3:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 61        add R4, R1
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <sadd64_f+0x8e>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <sadd64_f+0x7a>
define i16 @sadd64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.sadd.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: sadd64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 40(SP), R2
; CHECK-NEXT:    mov 36(SP), R4
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    mov 24(SP), R5
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB34_2
; CHECK-NEXT:    br .LBB34_1
; CHECK-NEXT: .LBB34_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB34_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sadd64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov 20(SP), R5
; OPT-NEXT:    add R3, R5
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    xor R1, R3
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    bic R1, R3
; OPT-NEXT:    cmp #-1, R3
; OPT-NEXT:    blt .LBB34_2
; OPT-NEXT:       ; %bb.1:                                ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB34_3
; OPT-NEXT: .LBB34_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB34_3:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 85 1d 14 00  mov 24(SP), R5
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: c0 25 ff ff  cmp #177777, R0
; OBJ-NEXT: 0b 05        blt {{[0-7]+}} <sadd64_b+0x80>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sadd64_b+0x6c>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @sadd64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.sadd.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: sadd64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    add #7, R3
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    com R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB35_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB35_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB35_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB35_2

; OPT-LABEL: sadd64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    add #7, R3
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    com R0
; OPT-NEXT:    bit R0, R1
; OPT-NEXT:    bge .LBB35_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB35_3
; OPT-NEXT: .LBB35_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB35_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sadd64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: c3 65 07 00  add #7, R3
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0c 05        blt {{[0-7]+}} <sadd64_c+0x58>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <sadd64_c+0x48>
define i16 @sadd64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.sadd.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i64, i1 } @llvm.uadd.with.overflow.i64(i64, i64)

; CHECK-LABEL: uadd64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: uadd64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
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
; OPT-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <uadd64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @uadd64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.uadd.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: uadd64_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 60(SP), R1
; CHECK-NEXT:    mov 56(SP), R3
; CHECK-NEXT:    mov 54(SP), R5
; CHECK-NEXT:    mov 52(SP), R2
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R4
; CHECK-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB37_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB37_10
; CHECK-NEXT: .LBB37_8:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB37_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB37_10:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB37_9

; OPT-LABEL: uadd64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov 36(SP), R3
; OPT-NEXT:    mov 34(SP), R4
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R2
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    bcc .LBB37_2
; OPT-NEXT: .LBB37_1:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB37_3
; OPT-NEXT: .LBB37_2:
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    blos .LBB37_4
; OPT-NEXT: .LBB37_3:
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB37_4:
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB37_1
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bhi .LBB37_3
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB37_1
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bhi .LBB37_3
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcs .LBB37_1
; OPT-NEXT:    br .LBB37_3

; OBJ-LABEL: {{[0-9a-f]+}} <uadd64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 85 1d 2c 00  mov 54(SP), R5
; OBJ-NEXT: 82 1d 2a 00  mov 52(SP), R2
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 84 1d 24 00  mov 44(SP), R4
; OBJ-NEXT: 36 11 02 00  mov R4, 2(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 0c 00  mov R4, 14(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 32 87        bcs {{[0-7]+}} <uadd64_f+0xea>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <uadd64_f+0xce>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 26 87        bcs {{[0-7]+}} <uadd64_f+0xea>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <uadd64_f+0xce>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1a 87        bcs {{[0-7]+}} <uadd64_f+0xea>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <uadd64_f+0xce>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 87        bcs {{[0-7]+}} <uadd64_f+0xea>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <uadd64_f+0xd6>
define i16 @uadd64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.uadd.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: uadd64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    mov 50(SP), R3
; CHECK-NEXT:    mov 46(SP), R5
; CHECK-NEXT:    mov 44(SP), R2
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R4
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_9
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_9
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB38_9
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB38_8
; CHECK-NEXT:    br .LBB38_9
; CHECK-NEXT: .LBB38_8:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB38_9:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: uadd64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R2
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R3
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov R5, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    blos .LBB38_2
; OPT-NEXT: .LBB38_1:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB38_4
; OPT-NEXT: .LBB38_2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bcc .LBB38_5
; OPT-NEXT: .LBB38_3:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT: .LBB38_4:
; OPT-NEXT:    add #12, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB38_5:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB38_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB38_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB38_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB38_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcc .LBB38_1
; OPT-NEXT:    br .LBB38_3

; OBJ-LABEL: {{[0-9a-f]+}} <uadd64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 83 1d 28 00  mov 50(SP), R3
; OBJ-NEXT: 85 1d 26 00  mov 46(SP), R5
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2f 82        bhi {{[0-7]+}} <uadd64_b+0xd4>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1f 87        bcs {{[0-7]+}} <uadd64_b+0xc0>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 23 82        bhi {{[0-7]+}} <uadd64_b+0xd4>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 13 87        bcs {{[0-7]+}} <uadd64_b+0xc0>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 17 82        bhi {{[0-7]+}} <uadd64_b+0xd4>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 87        bcs {{[0-7]+}} <uadd64_b+0xc0>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 87        bcs {{[0-7]+}} <uadd64_b+0xc0>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <uadd64_b+0xd4>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @uadd64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.uadd.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: uadd64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R3
; CHECK-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add #7, R3
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB39_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB39_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB39_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB39_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB39_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB39_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB39_10
; CHECK-NEXT: .LBB39_8:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB39_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB39_10:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB39_9

; OPT-LABEL: uadd64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R3
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add #7, R4
; OPT-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcc .LBB39_2
; OPT-NEXT: .LBB39_1:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB39_4
; OPT-NEXT: .LBB39_2:
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB39_5
; OPT-NEXT: .LBB39_3:
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT: .LBB39_4:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB39_5:
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bcs .LBB39_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bhi .LBB39_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB39_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bhi .LBB39_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB39_1
; OPT-NEXT:    br .LBB39_3

; OBJ-LABEL: {{[0-9a-f]+}} <uadd64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 83 1d 1e 00  mov 36(SP), R3
; OBJ-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJ-NEXT: c3 65 07 00  add #7, R3
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 30 87        bcs {{[0-7]+}} <uadd64_c+0xc0>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <uadd64_c+0xa8>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 24 87        bcs {{[0-7]+}} <uadd64_c+0xc0>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <uadd64_c+0xa8>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 87        bcs {{[0-7]+}} <uadd64_c+0xc0>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <uadd64_c+0xa8>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 87        bcs {{[0-7]+}} <uadd64_c+0xc0>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <uadd64_c+0xb0>
define i16 @uadd64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.uadd.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i64, i1 } @llvm.ssub.with.overflow.i64(i64, i64)

; CHECK-LABEL: ssub64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R5, R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: ssub64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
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
; OPT-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 01 e0        sub R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 42 e1        sub R5, R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 03 e1        sub R4, R3
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @ssub64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.ssub.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: ssub64_f:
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
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    sub R0, R3
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R5
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R5
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB41_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB41_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB41_3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB41_2

; OPT-LABEL: ssub64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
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
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R0
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sub R2, R4
; OPT-NEXT:    xor R1, R4
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    bit R1, R4
; OPT-NEXT:    bge .LBB41_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB41_3
; OPT-NEXT: .LBB41_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB41_3:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 03 e0        sub R0, R3
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 85 0b        sbc R5
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 05 e0        sub R0, R5
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 01 e1        sub R4, R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 83 e0        sub R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <ssub64_f+0x8c>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <ssub64_f+0x78>
define i16 @ssub64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.ssub.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: ssub64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 36(SP), R2
; CHECK-NEXT:    mov 34(SP), R4
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R5
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    sub R0, R3
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R5
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R5
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    cmp #-1, R0
; CHECK-NEXT:    blt .LBB42_2
; CHECK-NEXT:    br .LBB42_1
; CHECK-NEXT: .LBB42_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB42_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ssub64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R5
; OPT-NEXT:    sub R3, R5
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R1
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R4
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R2, R3
; OPT-NEXT:    xor R0, R3
; OPT-NEXT:    xor R2, R0
; OPT-NEXT:    com R3
; OPT-NEXT:    bic R3, R0
; OPT-NEXT:    cmp #-1, R0
; OPT-NEXT:    blt .LBB42_2
; OPT-NEXT:       ; %bb.1:                                ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB42_3
; OPT-NEXT: .LBB42_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB42_3:
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 84 1d 1c 00  mov 34(SP), R4
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 85 1d 12 00  mov 22(SP), R5
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 03 e0        sub R0, R3
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 85 0b        sbc R5
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 05 e0        sub R0, R5
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 01 e1        sub R4, R1
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 83 e0        sub R2, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: c0 25 ff ff  cmp #177777, R0
; OBJ-NEXT: 0b 05        blt {{[0-7]+}} <ssub64_b+0x7c>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ssub64_b+0x68>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ssub64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.ssub.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: ssub64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    add #-7, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add #-1, R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add #-1, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add #-1, R2
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB43_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB43_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB43_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB43_2

; OPT-LABEL: ssub64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    add #-7, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    add #-1, R3
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    add #-1, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    add #-1, R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    bit R0, R2
; OPT-NEXT:    bge .LBB43_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB43_3
; OPT-NEXT: .LBB43_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB43_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ssub64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c2 65 f9 ff  add #177771, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: c3 65 ff ff  add #177777, R3
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: c1 65 ff ff  add #177777, R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: c2 65 ff ff  add #177777, R2
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0c 05        blt {{[0-7]+}} <ssub64_c+0x68>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <ssub64_c+0x58>
define i16 @ssub64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.ssub.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i64, i1 } @llvm.usub.with.overflow.i64(i64, i64)

; CHECK-LABEL: usub64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R5
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R5, R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R4, R3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: usub64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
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
; OPT-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R4, R3
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <usub64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 18 00  mov 30(SP), R5
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 01 e0        sub R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 42 e1        sub R5, R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 03 e1        sub R4, R3
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @usub64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.usub.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: usub64_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 60(SP), R1
; CHECK-NEXT:    mov 56(SP), R3
; CHECK-NEXT:    mov 54(SP), R5
; CHECK-NEXT:    mov 52(SP), R2
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R4
; CHECK-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R5, R4
; CHECK-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB45_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB45_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB45_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB45_10
; CHECK-NEXT: .LBB45_8:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB45_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB45_10:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB45_9

; OPT-LABEL: usub64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R4
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    mov R3, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sub R0, R5
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    blos .LBB45_2
; OPT-NEXT: .LBB45_1:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB45_3
; OPT-NEXT: .LBB45_2:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcc .LBB45_4
; OPT-NEXT: .LBB45_3:
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB45_4:
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB45_1
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB45_3
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bhi .LBB45_1
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bcs .LBB45_3
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB45_1
; OPT-NEXT:    br .LBB45_3

; OBJ-LABEL: {{[0-9a-f]+}} <usub64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 85 1d 2c 00  mov 54(SP), R5
; OBJ-NEXT: 82 1d 2a 00  mov 52(SP), R2
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 84 1d 24 00  mov 44(SP), R4
; OBJ-NEXT: 36 11 02 00  mov R4, 2(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 44 e1        sub R5, R4
; OBJ-NEXT: 36 11 0c 00  mov R4, 14(SP)
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 32 82        bhi {{[0-7]+}} <usub64_f+0xea>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 87        bcs {{[0-7]+}} <usub64_f+0xce>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 26 82        bhi {{[0-7]+}} <usub64_f+0xea>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 87        bcs {{[0-7]+}} <usub64_f+0xce>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1a 82        bhi {{[0-7]+}} <usub64_f+0xea>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 87        bcs {{[0-7]+}} <usub64_f+0xce>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 82        bhi {{[0-7]+}} <usub64_f+0xea>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <usub64_f+0xd6>
define i16 @usub64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.usub.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: usub64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    mov 50(SP), R3
; CHECK-NEXT:    mov 46(SP), R5
; CHECK-NEXT:    mov 44(SP), R2
; CHECK-NEXT:    mov 42(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R4
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R5, R4
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB46_9
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB46_9
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB46_9
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB46_8
; CHECK-NEXT:    br .LBB46_9
; CHECK-NEXT: .LBB46_8:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB46_9:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: usub64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov 34(SP), R5
; OPT-NEXT:    mov 32(SP), R3
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    sbc R0
; OPT-NEXT:    sub R1, R4
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R0
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    sbc R0
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    bcc .LBB46_2
; OPT-NEXT: .LBB46_1:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB46_4
; OPT-NEXT: .LBB46_2:
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    blos .LBB46_5
; OPT-NEXT: .LBB46_3:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT: .LBB46_4:
; OPT-NEXT:    add #12, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB46_5:
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB46_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bhi .LBB46_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bcs .LBB46_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bhi .LBB46_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    blos .LBB46_1
; OPT-NEXT:    br .LBB46_3

; OBJ-LABEL: {{[0-9a-f]+}} <usub64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 83 1d 28 00  mov 50(SP), R3
; OBJ-NEXT: 85 1d 26 00  mov 46(SP), R5
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 44 e1        sub R5, R4
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2f 87        bcs {{[0-7]+}} <usub64_b+0xd4>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1f 82        bhi {{[0-7]+}} <usub64_b+0xc0>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 23 87        bcs {{[0-7]+}} <usub64_b+0xd4>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 13 82        bhi {{[0-7]+}} <usub64_b+0xc0>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 17 87        bcs {{[0-7]+}} <usub64_b+0xd4>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 82        bhi {{[0-7]+}} <usub64_b+0xc0>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 82        bhi {{[0-7]+}} <usub64_b+0xc0>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <usub64_b+0xd4>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @usub64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.usub.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: usub64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R3
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R4
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #7, R5
; CHECK-NEXT:    sub R5, R4
; CHECK-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R3
; CHECK-NEXT:    mov R3, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R2
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB47_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB47_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB47_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB47_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB47_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB47_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB47_10
; CHECK-NEXT: .LBB47_8:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB47_10:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_9

; OPT-LABEL: usub64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #7, R2
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov 30(SP), R5
; OPT-NEXT:    mov 26(SP), R3
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sub R2, R4
; OPT-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov R5, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    sbc R5
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sub R0, R5
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    blos .LBB47_2
; OPT-NEXT: .LBB47_1:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB47_3
; OPT-NEXT: .LBB47_2:
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcc .LBB47_4
; OPT-NEXT: .LBB47_3:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB47_4:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bhi .LBB47_1
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bcs .LBB47_3
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB47_1
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB47_3
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB47_1
; OPT-NEXT:    br .LBB47_3

; OBJ-LABEL: {{[0-9a-f]+}} <usub64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c5 15 07 00  mov #7, R5
; OBJ-NEXT: 44 e1        sub R5, R4
; OBJ-NEXT: 36 11 0c 00  mov R4, 14(SP)
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 43 e0        sub R1, R3
; OBJ-NEXT: f6 10 0e 00  mov R3, 16(SP)
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 42 e0        sub R1, R2
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 32 82        bhi {{[0-7]+}} <usub64_c+0xd6>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 87        bcs {{[0-7]+}} <usub64_c+0xba>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 26 82        bhi {{[0-7]+}} <usub64_c+0xd6>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 87        bcs {{[0-7]+}} <usub64_c+0xba>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1a 82        bhi {{[0-7]+}} <usub64_c+0xd6>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 87        bcs {{[0-7]+}} <usub64_c+0xba>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 82        bhi {{[0-7]+}} <usub64_c+0xd6>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <usub64_c+0xc2>
define i16 @usub64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.usub.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}
