; Полное произведение i16: «mul src,Reven» — пара регистров (PDP11.md §1.4
; п.6, §8.3). При ЧЁТНОМ регистре-приёмнике R команда MUL оставляет 32-битное
; произведение СО ЗНАКОМ в паре (R:R+1): старшее слово — в чётном регистре R,
; младшее — в нечётном R+1. Множимое читается из того же чётного регистра R.
; Команда доступна при +mul (К1801ВМ1Г) и при +eis (+eis подразумевает +mul).
;
; Отсюда в IR попадают (PDP11ISD::MUL_LOHI — целевой узел с двумя словами
; произведения; строит его ТОЛЬКО целевой DAGCombine, PDP11ISelLowering.cpp):
;   * «(long)a * (long)b) >> 16» — старшее слово (DAGCombiner сворачивает
;     сдвиг произведения в mulhs, узел строится по знаковому расширению
;     операндов);
;   * «(long)a * (long)b» целиком — оба слова;
;   * беззнаковые операнды (zext) — старшее слово с поправками:
;     hi = hi_s + (a < 0 ? b : 0) + (b < 0 ? a : 0) (mod 2^16);
;   * умножение i64 двух 16-битных операндов — старшие слова равны знаку
;     слова hi.
;
; ВАЖНО: деление на константу и прочие generic-раскрытия через mulh-узлы
; НЕ включаются — ISD-узлы MULHS/MULHU/SMUL_LOHI/UMUL_LOHI остаются Expand
; (их создатели в generic-коде проверяют isOperationLegalOrCustom и открылись бы
; лишь с Custom-действием — а тогда деление шло бы через mulh и сдвиги-
; libcall'ы; пересмотр — E3.10).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o > %t.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером (с той же feature), листинг objdump побайтово равен листингу
; объекта, полученного напрямую.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.o %t.s
; MIR сразу после ISel (-O2, оба пайплайна): входная пара REG_SEQUENCE
; (множимое — sub_hi, младшее слово — IMPLICIT_DEF), форма MUL_PAIR, слова
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; Эквивалентность по feature: +mul и vm1g дают тот же код, что и +eis.
; «+mul» без EIS (К1801ВМ1Г) и -mcpu=vm1g — та же команда, тот же код:
; ассемблерный вывод сравнивается побайтово с выводом +eis.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+mul -O2 -verify-machineinstrs -filetype=asm -o %t.mul.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.vm1g.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -enable-new-pm -filetype=asm -o %t.vm1g2.s %s
; RUN: diff --strip-trailing-cr %t.eis.s %t.mul.s
; RUN: diff --strip-trailing-cr %t.eis.s %t.vm1g.s
; RUN: diff --strip-trailing-cr %t.vm1g.s %t.vm1g2.s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis0.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O0 -verify-machineinstrs -filetype=asm -o %t.vm1g0.s %s
; RUN: diff --strip-trailing-cr %t.eis0.s %t.vm1g0.s
; DEF (без feature, процессор по умолчанию): команды mul нет вовсе —
; только libcall'ы умножения (__mulhi3 / __mulsi3).
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=DEF
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=DEF
; NOW (+eis): у функций полного произведения mul всегда пишет в ЧЁТНЫЙ
; регистр пары (нечётный — форма E3.7 для младших 16 бит), и нет
; libcall'ов умножения; «x * 2^k >> 16» (pair_pow2) — не MUL.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; результата — EXTRACT_SUBREG.

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 7
@out = global i16 0

declare i16 @ext(i16)

; --- старшее слово, знаковое: «(long)a * (long)b) >> 16» ----------------------
; На -O2 множимое уже в R0 (чётный регистр): «mul R2,R0» — две команды.
define i16 @pair_hi(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_hi:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Константа-множитель: «mul #imm,Reven» (300 = 0454).
define i16 @pair_hi_c(i16 %a) nounwind {
; CHECK-LABEL: pair_hi_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mul #454, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mul #454, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, 300
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Отрицательная константа (-300): доп. слово — 16-битный код
; −300 = 0177324 (принтер показывает его беззнаковым окталом).
define i16 @pair_hi_cn(i16 %a) nounwind {
; CHECK-LABEL: pair_hi_cn:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mul #-454, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_cn:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mul #-454, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, -300
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Квадрат: множитель и множимое — один регистр, «mul R0,R0».
define i16 @pair_hi_sq(i16 %a) nounwind {
; CHECK-LABEL: pair_hi_sq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_sq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mul R0, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, %sa
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Множитель из памяти (DAGCombiner сворачивает «sext (load i16)» в sextload).
define i16 @pair_hi_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: pair_hi_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov @R0, R3
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i16, ptr %p
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Множимое живо и после команды: регистр чётной пары занят произведением,
; множимое читается из копии.
define i16 @pair_hi_live(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: pair_hi_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mul R0, R4
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mul R3, R0
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %t = trunc i32 %h to i16
  %u = add i16 %a, %c
  %r = add i16 %t, %u
  ret i16 %r
}

; Порядок операндов в IR для результата значения не имеет (коммутативность).
define i16 @pair_hi_comm(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_hi_comm:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_comm:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sb, %sa
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Логический сдвиг произведения на 16 — то же старшее слово (без знака
; расширять не нужно: усечение до i16).
define i16 @pair_hi_lshr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_hi_lshr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_lshr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = lshr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Результат i32: старшее слово и его знак (знаковое расширение слова —
; libcall __ashrhi3, пока сдвиги не стали командами; E3.10).
define i32 @pair_hi_wide(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_hi_wide:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 12(SP), R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_hi_wide:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  ret i32 %h
}

; --- произведение целиком: «(long)a * (long)b» — оба слова ------------------
; Возврат i32: младшее слово в R0, старшее в R1 (§7.2); на -O2 «mov R3,R0;
; mov R2,R1» переносит слова пары R2:R3 в возвращаемые регистры.
define i32 @pair_lo(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_lo:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_lo:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  ret i32 %m
}

define i32 @pair_lo_sq(i16 %a) nounwind {
; CHECK-LABEL: pair_lo_sq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_lo_sq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mul R2, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, %sa
  ret i32 %m
}

define i32 @pair_lo_c(i16 %a) nounwind {
; CHECK-LABEL: pair_lo_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mul #454, R2
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_lo_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mul #454, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, 300
  ret i32 %m
}

; Произведение в память (i32, два слова).
define void @pair_lo_store(ptr %p, i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_lo_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R4
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R4, R2
; CHECK-NEXT:    mul R1, R2
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    ; kill: def $r2 killed $r2 killed $r2_r3
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_lo_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mul R1, R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  store i32 %m, ptr %p
  ret void
}

; --- старшее слово, беззнаковое: поправки к знаковому старшему слову ---------
; hi_u = hi_s + (a < 0 ? b : 0) + (b < 0 ? a : 0) — два ромба select.
define i16 @pair_uhi(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_uhi:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB13_6
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB13_2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB13_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB13_4:
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r4
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    mul R0, R4
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB13_5:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_4
; CHECK-NEXT:  .LBB13_6:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_2
;
; OPT-LABEL: pair_uhi:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB13_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:  .LBB13_2:
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    tst R0
; OPT-NEXT:    blt .LBB13_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R4, R5
; OPT-NEXT:  .LBB13_4:
; OPT-NEXT:    mul R3, R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %za = zext i16 %a to i32
  %zb = zext i16 %b to i32
  %m = mul i32 %za, %zb
  %h = lshr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

define i16 @pair_uhi_c(i16 %a) nounwind {
; CHECK-LABEL: pair_uhi_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1750, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB14_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB14_2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mul #1750, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB14_3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_2
;
; OPT-LABEL: pair_uhi_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB14_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1750, R2
; OPT-NEXT:    br .LBB14_3
; OPT-NEXT:  .LBB14_2:
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:  .LBB14_3:
; OPT-NEXT:    mul #1750, R0
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %za = zext i16 %a to i32
  %m = mul i32 %za, 1000
  %h = lshr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Первый операнд заведомо неотрицателен (известен бит 15): поправка одна.
define i16 @pair_uhi_pos(i16 %a) nounwind {
; CHECK-LABEL: pair_uhi_pos:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    bic #100000, R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-61700, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB15_2:
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mul #-61700, R4
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB15_3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_2
;
; OPT-LABEL: pair_uhi_pos:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    bic #100000, R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB15_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #-61700, R4
; OPT-NEXT:    br .LBB15_3
; OPT-NEXT:  .LBB15_2:
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:  .LBB15_3:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    mul #-61700, R2
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = and i16 %a, 32767
  %za = zext i16 %p to i32
  %m = mul i32 %za, 40000
  %h = lshr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Беззнаковое произведение целиком.
define i32 @pair_uz(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_uz:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB16_6
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB16_2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB16_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB16_4:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R5 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R4 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    mul R1, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB16_5:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_4
; CHECK-NEXT:  .LBB16_6:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_2
;
; OPT-LABEL: pair_uz:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R4
; OPT-NEXT:    blt .LBB16_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:  .LBB16_2:
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    tst R0
; OPT-NEXT:    blt .LBB16_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R5, R2
; OPT-NEXT:  .LBB16_4:
; OPT-NEXT:    mul R4, R0
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %za = zext i16 %a to i32
  %zb = zext i16 %b to i32
  %m = mul i32 %za, %zb
  ret i32 %m
}

; --- произведение i64 двух 16-битных операндов ------------------------------
; Старшие три слова — знак слова hi.
define i64 @pair_w64(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_w64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov #17, @R0
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_w64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i64
  %sb = sext i16 %b to i64
  %m = mul i64 %sa, %sb
  ret i64 %m
}

; Беззнаковое произведение i64: старшие слова нулевые.
define i64 @pair_uz64(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_uz64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB18_6
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB18_2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB18_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB18_4:
; CHECK-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r4
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mul R1, R4
; CHECK-NEXT:    mov R4, R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB18_5:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_4
; CHECK-NEXT:  .LBB18_6:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_2
;
; OPT-LABEL: pair_uz64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R5
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    tst R5
; OPT-NEXT:    blt .LBB18_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:  .LBB18_2:
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    tst R0
; OPT-NEXT:    blt .LBB18_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:  .LBB18_4:
; OPT-NEXT:    mul R5, R0
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
  %za = zext i16 %a to i64
  %zb = zext i16 %b to i64
  %m = mul i64 %za, %zb
  ret i64 %m
}

; --- инфраструктура пар: копия через вызов, давление, FP, цикл, глобалы -----
; Пара живёт через вызов: R0:R1 не сохраняются callee — регаллокатор
; выбирает сохраняемую пару R2:R3 / R4:R5 либо спилит.
define i16 @pair_call(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mul R1, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, ext
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    mul R4, R2
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    jsr PC, ext
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %t = trunc i32 %h to i16
  %c = call i16 @ext(i16 %a)
  %r = add i16 %t, %c
  ret i16 %r
}

; Давление: три произведения, одновременно живы старшие и младшие слова.
define i16 @pair_press(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e, i16 %f) nounwind {
; CHECK-LABEL: pair_press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 34(SP), R3
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R4
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R5
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mul R5, R0
; CHECK-NEXT:    mov R1, R5
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mul R4, R0
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mul R3, R0
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 16(SP), R4
; OPT-NEXT:    mul R4, R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mul R4, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mul R4, R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %sc = sext i16 %c to i32
  %sd = sext i16 %d to i32
  %se = sext i16 %e to i32
  %sf = sext i16 %f to i32
  %m1 = mul i32 %sa, %sb
  %m2 = mul i32 %sc, %sd
  %m3 = mul i32 %se, %sf
  %h1 = ashr i32 %m1, 16
  %h2 = ashr i32 %m2, 16
  %h3 = ashr i32 %m3, 16
  %t1 = trunc i32 %h1 to i16
  %t2 = trunc i32 %h2 to i16
  %t3 = trunc i32 %h3 to i16
  %l1 = trunc i32 %m1 to i16
  %l2 = trunc i32 %m2 to i16
  %l3 = trunc i32 %m3 to i16
  %u1 = add i16 %t1, %l1
  %u2 = add i16 %t2, %l2
  %u3 = add i16 %t3, %l3
  %v1 = add i16 %u1, %u2
  %r = add i16 %v1, %u3
  ret i16 %r
}

; Кадр с FP (VLA): R5 и пара R4_R5 зарезервированы — остаются R0:R1 и R2:R3.
define i16 @pair_vla(i16 %a, i16 %b, i16 %n) nounwind {
; CHECK-LABEL: pair_vla:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 6(R5), R0
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    ; implicit-def: $r3
; CHECK-NEXT:    ; implicit-def: $r2
; CHECK-NEXT:    ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R4, R2
; CHECK-NEXT:    mul R1, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov R1, -12(R5) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #1, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov -12(R5), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    mov @R1, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_vla:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #1, @R0
; OPT-NEXT:    mov 6(R5), R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    mov 4(R5), R0
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    mov R1, SP
; OPT-NEXT:    mov R3, @R1
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %t = trunc i32 %h to i16
  %l = trunc i32 %m to i16
  %v = alloca i16, i16 %n
  store i16 %l, ptr %v
  %q = load i16, ptr %v
  %r = add i16 %t, %q
  ret i16 %r
}

; Цикл: произведение в теле, аккумулятор через PHI.
define i16 @pair_loop(i16 %a, i16 %b, i16 %n) nounwind {
; CHECK-LABEL: pair_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB22_1
; CHECK-NEXT:  .LBB22_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r4
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mul R1, R4
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    ; kill: def $r4 killed $r4 killed $r4_r5
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB22_1
; CHECK-NEXT:    br .LBB22_2
; CHECK-NEXT:  .LBB22_2: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov 24(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:  .LBB22_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    mul R0, R2
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    add #1, R4
; OPT-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    blt .LBB22_1
; OPT-NEXT:  ; %bb.2: ; %exit
; OPT-NEXT:    mov R1, R0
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
  %si = sext i16 %i to i32
  %sa = sext i16 %a to i32
  %m = mul i32 %si, %sa
  %h = ashr i32 %m, 16
  %t = trunc i32 %h to i16
  %u = add i16 %acc, %t
  %anext = add i16 %u, %b
  %inext = add i16 %i, 1
  %c = icmp slt i16 %inext, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %anext
}

; Пара и глобалы: произведение и загрузка из глобала.
define i16 @pair_glob(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_glob:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov @#g, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, @#out
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_glob:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    mov @#g, R2
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, @#out
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %h = ashr i32 %m, 16
  %t = trunc i32 %h to i16
  %g = load i16, ptr @g
  %r = add i16 %t, %g
  store i16 %r, ptr @out
  ret i16 %r
}

; --- что НЕ пара --------------------------------------------------------------
; «x * 2^k >> 16» — DAGCombiner сворачивает в сдвиг (libcall __ashrhi3, пока
; сдвиги не стали командами): команды mul нет.
define i16 @pair_pow2(i16 %a) nounwind {
; CHECK-LABEL: pair_pow2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov #17, @R0
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, @R0
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov #1, 4(R0)
; CHECK-NEXT:    jsr PC, __lshrsi3
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_pow2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    mov R0, 2(R2)
; OPT-NEXT:    mov #1, 4(R2)
; OPT-NEXT:    jsr PC, __lshrsi3
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %m = mul i32 %sa, 32768
  %h = ashr i32 %m, 16
  %r = trunc i32 %h to i16
  ret i16 %r
}

; Нужно только младшее слово произведения: «trunc (mul (sext a), (sext b))».
; DAGCombiner заменяет здесь sext на any_extend (старшие биты операндов на
; результат не влияют); целевой DAGCombine принимает и такие узлы: одна MUL
; парой, используется только младшее слово (нечётный регистр пары). До
; E3.8 эта форма шла через вызов __mulsi3.
define i16 @pair_trunc(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: pair_trunc:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    ; implicit-def: $r1
; CHECK-NEXT:    ; implicit-def: $r0
; CHECK-NEXT:    ; kill: def $r1 killed $r1 def $r0_r1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mul R2, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: pair_trunc:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %sa = sext i16 %a to i32
  %sb = sext i16 %b to i32
  %m = mul i32 %sa, %sb
  %r = trunc i32 %m to i16
  ret i16 %r
}

; DEF — в каждой функции ни одной команды mul.
; DEF-LABEL: pair_hi:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_c:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_cn:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_sq:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_mem:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_live:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_comm:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_lshr:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_hi_wide:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_lo:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_lo_sq:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_lo_c:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_lo_store:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_uhi:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_uhi_c:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_uhi_pos:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_uz:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_w64:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_uz64:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_call:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_press:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_vla:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_loop:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_glob:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_pow2:
; DEF-NOT:   mul{{ }}
; DEF-LABEL: pair_trunc:
; DEF-NOT:   mul{{ }}

; NOW — нечётного регистра-приёмника и libcall'ов умножения нет.
; NOW-LABEL: pair_hi:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_c:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_cn:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_sq:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_mem:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_live:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_comm:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_lshr:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_hi_wide:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_lo:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_lo_sq:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_lo_c:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_lo_store:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_uhi:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_uhi_c:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_uhi_pos:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_uz:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_w64:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_uz64:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_call:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_press:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_vla:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_loop:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_glob:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_pow2:
; NOW-NOT:   mul{{ }}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: pair_trunc:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3

; MIR — входная пара REG_SEQUENCE (младшее слово — IMPLICIT_DEF,
; множимое — sub_hi), форма MUL_PAIR, слова результата — EXTRACT_SUBREG.
; MIR-LABEL: name: pair_hi
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V1:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V2]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V1]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: pair_lo
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V1:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V2]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V1]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1
; MIR-LABEL: name: pair_uhi
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 387, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR-LABEL: name: pair_call
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V1:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V2]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V1]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIR-NEXT:  ADJCALLSTACKDOWN 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL @ext, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V6]], [[V7]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: pair_press
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V3]], %subreg.sub_lo, killed [[V1]], %subreg.sub_hi
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V6:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V2]], killed [[V5]], implicit-def dead $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V6]].sub_lo
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY [[V6]].sub_hi
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V8]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V10:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V11]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  [[V14:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V10]], killed [[V13]], implicit-def dead $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = COPY [[V14]].sub_lo
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = COPY [[V14]].sub_hi
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADD_rr [[V16]], killed [[V15]], implicit-def dead $psw
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V17]], killed [[V9]], implicit-def dead $psw
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V21:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V22:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V20:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V21]], %subreg.sub_lo, killed [[V19]], %subreg.sub_hi
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V24:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V20]], killed [[V23]], implicit-def dead $psw
; MIR-NEXT:  [[V25:%[0-9]+]]:gr16alloc = COPY [[V24]].sub_lo
; MIR-NEXT:  [[V26:%[0-9]+]]:gr16alloc = COPY [[V24]].sub_hi
; MIR-NEXT:  [[V27:%[0-9]+]]:gr16alloc = ADD_rr [[V26]], killed [[V25]], implicit-def dead $psw
; MIR-NEXT:  [[V28:%[0-9]+]]:gr16alloc = ADD_rr [[V18]], killed [[V27]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V28]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: pair_vla
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 1, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V6:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V7]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V10:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V6]], killed [[V9]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V5]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = COPY [[V10]].sub_lo
; MIR-NEXT:  MOV_mr 1, [[V5]], 0, [[V11]], implicit-def dead $psw :: (store (s16) into %ir.v)
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = COPY [[V10]].sub_hi
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = ADD_rr [[V12]], [[V11]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: pair_trunc
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V1:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V2]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V1]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0

; Кодировки «mul src,Reven»: регистр-источник + чётный регистр пары;
; OBJ: <pair_hi>:
; OBJ: c0 10   mov R3, R0
; OBJ-NEXT: 02 70   mul R2, R0
; OBJ: <pair_hi_c>:
; OBJ: 17 70 2c 01   mul #454, R0
; OBJ: <pair_hi_cn>:
; OBJ: 17 70 d4 fe   mul #177324, R0
; OBJ: <pair_uhi_c>:
; OBJ: 97 70 e8 03   mul #1750, R2
; OBJ: <pair_press>:
; OBJ: 82 1d 00 00   mov 0(SP), R2
; OBJ-NEXT: 05 70   mul R5, R0
