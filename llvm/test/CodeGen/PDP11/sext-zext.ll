; ЭТАП E3.6 (PDP11-STATE-EN.md §4; PDP11.md §17 «types: sext-zext.ll»):
; ПРЕОБРАЗОВАНИЯ sext/zext/trunc между i1/i8 и i16 (в регистрах и из памяти),
; и — как регрессия — генерические sext/zext i16 → i32/i64.
;
; Механика (журнал §20, решения E3.6):
;   * trunc i16 → i8/i1 — тождество (промоция: значим младший байт/бит,
;     ни маски, ни расширения);
;   * zext i8 → i16 = «and x, 255» → «bic #177400, R»; zext i1 → i16 =
;     «and x, 1» → «bic #177776, R» (генерик промоции, BIC_ir с инверсией
;     маски — E3.2);
;   * sext i8 → i16 = sign_extend_inreg i8 → MOVB_rr («movb R,R», E3.6);
;     sext i1 → i16 = sign_extend_inreg i1 → «neg (and x, 1)» =
;     «bic #177776, R; neg R» (0 → 0, 1 → −1);
;   * слово из памяти: ТОЧНОЕ сужение загрузки разрешено (shouldReduceLoadWidth,
;     E3.6): «sext (trunc (load i16))» = sextload i8 = одна MOVB; «and
;     (load i16), 255» и «lshr (load i16), 8» = байтовая загрузка (+ маска);
;     «ashr (load i16), 8» = sextload i8 со смещением 1. Сужение до anyext-
;     байта («trunc (load i16)») ЗАПРЕЩЕНО — слово читается словом (стековый
;     i8/i1-аргумент читается словом, E2.7): так усечение продвинутого
;     значения остаётся тождеством, а AssertZext i8 над zeroext-аргументом
;     не встаёт над MOVB (иначе «icmp eq i8» сравнивал бы полные регистры с
;     расширением знака ≥ 0200);
;   * sext/zext i16 → i32/i64 — генерик-расщепление: младшее слово — само
;     значение, старшее — «sra x, 15» (libcall сдвига до E3.10) или нуль.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Явные отрицания (NOT между двумя метками покрывает весь блок функции):
; старший байт слова — байтовая загрузка, а не libcall сдвига; «trunc
; (load i16)» читается словом — во всём блоке нет movb (anyext-сужение
; запрещено, shouldReduceLoadWidth).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NW
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NW

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g8 = global i8 -7
@w = global i16 1234

declare void @sink8(i8)

; --- i8 <-> i16 в регистрах -------------------------------------------------

; «movb R0, R0».
define i16 @sx8(i16 %x) nounwind {
; CHECK-LABEL: sx8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx8:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i16
  ret i16 %s
}

; После арифметики: «add 4(SP), R0; movb R0, R0».
define i16 @sx8_arith(i16 %x, i16 %y) nounwind {
; CHECK-LABEL: sx8_arith:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx8_arith:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    movb R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = add i16 %x, %y
  %t = trunc i16 %a to i8
  %s = sext i8 %t to i16
  ret i16 %s
}

; «bic #177400, R0».
define i16 @zx8(i16 %x) nounwind {
; CHECK-LABEL: zx8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx8:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = zext i8 %t to i16
  ret i16 %s
}

; Одно усечение — ничего (младший байт R0 и есть значение i8).
define i8 @tr8(i16 %x) nounwind {
; CHECK-LABEL: tr8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: tr8:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  ret i8 %t
}

; --- i1 <-> i16 --------------------------------------------------------------

; «bic #177776, R0; neg R0».
define i16 @sx1(i1 zeroext %b) nounwind {
; CHECK-LABEL: sx1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i16
  ret i16 %s
}

define i16 @sx1_plain(i1 %b) nounwind {
; CHECK-LABEL: sx1_plain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_plain:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i16
  ret i16 %s
}

define i16 @sx1_tr(i16 %x) nounwind {
; CHECK-LABEL: sx1_tr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_tr:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  %s = sext i1 %t to i16
  ret i16 %s
}

; «bic #177776, R0» (без атрибута / после усечения); с zeroext — ничего.
define i16 @zx1(i1 zeroext %b) nounwind {
; CHECK-LABEL: zx1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  %s = zext i1 %b to i16
  ret i16 %s
}

define i16 @zx1_plain(i1 %b) nounwind {
; CHECK-LABEL: zx1_plain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_plain:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    rts PC
  %s = zext i1 %b to i16
  ret i16 %s
}

define i16 @zx1_tr(i16 %x) nounwind {
; CHECK-LABEL: zx1_tr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_tr:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  %s = zext i1 %t to i16
  ret i16 %s
}

define i1 @tr1(i16 %x) nounwind {
; CHECK-LABEL: tr1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: tr1:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  ret i1 %t
}

; --- до i32/i64 (генерик-расщепление; зафиксировано как есть) ---------------
; sx8_32: «movb R0, R0» + старшее слово «sra …, 15» (libcall до E3.10);
; zx8_32: «bic #177400, R0; mov #0, R1»;
; sx1_32: «bic #177776, R0; neg R0; mov R0, R1»; zx1_32: «bic; mov #0, R1».

define i32 @sx8_32(i16 %x) nounwind {
; CHECK-LABEL: sx8_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx8_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #17, @R1
; OPT-NEXT:    movb R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i32
  ret i32 %s
}

define i32 @zx8_32(i16 %x) nounwind {
; CHECK-LABEL: zx8_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx8_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = zext i8 %t to i32
  ret i32 %s
}

define i64 @sx8_64(i16 %x) nounwind {
; CHECK-LABEL: sx8_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    movb R0, R2
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, @R0
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov #37, 4(R0)
; CHECK-NEXT:    jsr PC, __ashrsi3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx8_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #17, @R1
; OPT-NEXT:    movb R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov R3, 2(R0)
; OPT-NEXT:    mov #37, 4(R0)
; OPT-NEXT:    jsr PC, __ashrsi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i64
  ret i64 %s
}

define i64 @zx8_64(i16 %x) nounwind {
; CHECK-LABEL: zx8_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx8_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = zext i8 %t to i64
  ret i64 %s
}

define i32 @sx1_32(i1 zeroext %b) nounwind {
; CHECK-LABEL: sx1_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    bic #177776, R1
; CHECK-NEXT:    neg R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i32
  ret i32 %s
}

define i32 @zx1_32(i1 %b) nounwind {
; CHECK-LABEL: zx1_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC
  %s = zext i1 %b to i32
  ret i32 %s
}

; i16 → i32/i64 (регрессия: старшее слово — сдвиг/нуль).
define i32 @sx16_32(i16 %x) nounwind {
; CHECK-LABEL: sx16_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx16_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %s = sext i16 %x to i32
  ret i32 %s
}

define i32 @zx16_32(i16 %x) nounwind {
; CHECK-LABEL: zx16_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx16_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC
  %s = zext i16 %x to i32
  ret i32 %s
}

define i64 @sx16_64(i16 %x) nounwind {
; CHECK-LABEL: sx16_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov #17, @R0
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, @R0
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov #37, 4(R0)
; CHECK-NEXT:    jsr PC, __ashrsi3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx16_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov R3, 2(R0)
; OPT-NEXT:    mov #37, 4(R0)
; OPT-NEXT:    jsr PC, __ashrsi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %s = sext i16 %x to i64
  ret i64 %s
}

define i64 @zx16_64(i16 %x) nounwind {
; CHECK-LABEL: zx16_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx16_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC
  %s = zext i16 %x to i64
  ret i64 %s
}

; --- слово из памяти и его байт: точное сужение разрешено -------------------

; sextload i8: «movb @R0, R0».
define i16 @sext_w(ptr %p) nounwind {
; CHECK-LABEL: sext_w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sext_w:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %t = trunc i16 %w to i8
  %s = sext i8 %t to i16
  ret i16 %s
}

; zextload i8: «movb @R0, R0; bic #177400, R0».
define i16 @zext_w(ptr %p) nounwind {
; CHECK-LABEL: zext_w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zext_w:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %t = trunc i16 %w to i8
  %s = zext i8 %t to i16
  ret i16 %s
}

; Младший байт маской: «movb @R0, R0; bic #177400, R0».
define i16 @lo_byte(ptr %p) nounwind {
; CHECK-LABEL: lo_byte:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: lo_byte:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %r = and i16 %w, 255
  ret i16 %r
}

; Старший байт: «movb 1(R0), R0; bic #177400, R0» (раньше — libcall
; __lshrhi3).
define i16 @hi_byte(ptr %p) nounwind {
; CHECK-LABEL: hi_byte:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb 1(R0), R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: hi_byte:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb 1(R0), R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
; NW-LABEL: hi_byte:
; NW-NOT:   jsr PC, __lshrhi3
; NW-LABEL: hi_sbyte:
; NW-NOT:   jsr PC, __ashrhi3
; NW-LABEL: hi_tbyte:
; NW-NOT:   jsr PC, __lshrhi3
; NW-LABEL: hi_g:
; NW-NOT:   jsr PC, __lshrhi3
; NW-LABEL: trunc_w:
; NW-NOT:   movb
; NW-LABEL: trunc_w1:
; NW-NOT:   movb
; NW-LABEL: st_sx:
  %w = load i16, ptr %p
  %r = lshr i16 %w, 8
  ret i16 %r
}

; Старший байт со знаком: «movb 1(R0), R0» (раньше — libcall __ashrhi3).
define i16 @hi_sbyte(ptr %p) nounwind {
; CHECK-LABEL: hi_sbyte:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb 1(R0), R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: hi_sbyte:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb 1(R0), R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %r = ashr i16 %w, 8
  ret i16 %r
}

; Старший байт как i8: «movb 1(R0), R0» (+ «bic #177400, R0» — маска
; zextload, избыточная: старшие биты возвращаемого значения i8 не
; специфицированы; генерик ставит её после всех свёрток, но однажды на -O2
; она была снята — воспроизвести не удалось, поэтому тест допускает обе
; формы; существенно одно: libcall сдвига исчез).
define i8 @hi_tbyte(ptr %p) nounwind {
; CHECK-LABEL: hi_tbyte:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb 1(R0), R0
; CHECK-NOT:     jsr PC, __{{lshr|ashr}}hi3
; CHECK:         rts PC
;
; OPT-LABEL: hi_tbyte:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb 1(R0), R0
; OPT-NOT:     jsr PC, __{{lshr|ashr}}hi3
; OPT:         rts PC
  %w = load i16, ptr %p
  %r = lshr i16 %w, 8
  %t = trunc i16 %r to i8
  ret i8 %t
}

; Из глобала: «movb @#w+1, R0; bic #177400, R0».
define i16 @hi_g() nounwind {
; CHECK-LABEL: hi_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#w+1, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: hi_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#w+1, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr @w
  %r = lshr i16 %w, 8
  ret i16 %r
}

; --- а anyext-сужение запрещено: «trunc (load i16)» = «mov @R0, R0» --------

define i8 @trunc_w(ptr %p) nounwind {
; CHECK-LABEL: trunc_w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: trunc_w:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %t = trunc i16 %w to i8
  ret i8 %t
}

define i1 @trunc_w1(ptr %p) nounwind {
; CHECK-LABEL: trunc_w1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: trunc_w1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %t = trunc i16 %w to i1
  ret i1 %t
}

; --- стековый i8-аргумент ----------------------------------------------------
; Без атрибута + явный sext: на -O2 слот читается БАЙТОМ (загрузка из
; %fixed-stack в входном блоке сужается до sextload — D4): «movb 4(SP),
; R1; add R1, R0»; на -O0 аргумент — CopyFromReg (узла загрузки нет,
; сужаться нечему): «mov 4(SP), R0; movb R0, R0; add R1, R0».
define i16 @st_sx(i16 %a, i8 %b) nounwind {
; CHECK-LABEL: st_sx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_sx:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = sext i8 %b to i16
  %r = add i16 %s, %a
  ret i16 %r
}

; zeroext-аргумент + явный sext: над загрузкой стоит AssertZext i8, точное
; сужение не применяется — слот читается СЛОВОМ, знак расширяет MOVB_rr:
; «mov 4(SP), R1; movb R1, R1».
define i16 @st_zxs(i16 %a, i8 zeroext %b) nounwind {
; CHECK-LABEL: st_zxs:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_zxs:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    movb R1, R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = sext i8 %b to i16
  %r = add i16 %s, %a
  ret i16 %r
}

; zeroext-аргумент + zext: само слово («mov 4(SP), R1»), без маски.
define i16 @st_zx(i16 %a, i8 zeroext %b) nounwind {
; CHECK-LABEL: st_zx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_zx:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = zext i8 %b to i16
  %r = add i16 %s, %a
  ret i16 %r
}

; --- доступ к слову без выравнивания (align 1) — обычный MOV ---------------
; (allowsMisalignedMemoryAccesses, E3.6: данные не требуют выравнивания).

define i16 @unal_ld(ptr align 1 %p) nounwind {
; CHECK-LABEL: unal_ld:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: unal_ld:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
  %v = load i16, ptr %p, align 1
  ret i16 %v
}

define void @unal_st(ptr align 1 %p, i16 %v) nounwind {
; CHECK-LABEL: unal_st:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: unal_st:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  store i16 %v, ptr %p, align 1
  ret void
}

; --- усечение перед вызовом: аргумент i8 передаётся как есть ----------------

define void @tr_call(i16 %x) nounwind {
; CHECK-LABEL: tr_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    jsr PC, sink8
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: tr_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    jsr PC, sink8
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  call void @sink8(i8 %t)
  ret void
}

; Байты (round-trip; из реального objdump): sext i8 в регистре —
; «movb R0, R0» = 00 90; sext i1 — «bic #177776, R0; neg R0» =
; c0 45 fe ff / 00 0b; слово из памяти читается словом (MOV — 01SSDD:
; 00 12) или байтом по точному сужению (MOVB — 11SSDD: 00 92, со
; смещением 1 — 00 9c 01 00).
; OBJ: <sx8>:
; OBJ: 00 90         movb R0, R0
; OBJ: <sx1>:
; OBJ: c0 45 fe ff   bic #177776, R0
; OBJ-NEXT: 00 0b         neg R0
; OBJ: <sext_w>:
; OBJ: 00 92         movb @R0, R0
; OBJ: <hi_byte>:
; OBJ: 00 9c 01 00   movb 1(R0), R0
; OBJ-NEXT: c0 45 00 ff   bic #177400, R0
; OBJ: <hi_sbyte>:
; OBJ: 00 9c 01 00   movb 1(R0), R0
; OBJ: <trunc_w>:
; OBJ: 00 12         mov @R0, R0
; OBJ: <unal_ld>:
; OBJ: 00 12         mov @R0, R0
