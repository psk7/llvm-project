; Умножение i16 с переполнением: llvm.{s,u}mul.with.overflow.i16 при +mul —
; полное произведение одной командой MUL (PDP11.md §8.3): целевой DAGCombine
; (PDP11ISelLowering.cpp) строит узел PDP11ISD::MUL_LOHI; произведение —
; младшее слово пары, флаг переполнения — сравнение старшего слова:
;   * знаковое: hi != (lo >>a 15) (как в generic expandMULO; сдвиг — libcall
;     __ashrhi3, пока сдвиги не стали командами: E3.10);
;   * беззнаковое: старшее слово с поправками (hi_s + (a<0 ? b : 0) +
;     (b<0 ? a : 0)) != 0.
; Флаг не используется — произведение строит обычный mul i16 (формы E3.7,
; нечётный регистр). Без +mul — честный отказ (unsupported.ll: mulo16s.ll);
; i32/i64 — сделано на E3.14 (mul-overflow-wide.ll: libcall __muldi3
; удвоенной ширины / generic-раскладка).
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
; NOW (+eis): произведение и флаг — одна команда mul в ЧЁТНЫЙ регистр
; пары (кроме ovf_s_val: флаг не используется — форма E3.7, нечётный),
; libcall'ов умножения нет.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; MIR сразу после ISel (-O2, оба пайплайна): пара и слова произведения.

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 7

declare { i16, i1 } @llvm.smul.with.overflow.i16(i16, i16)
declare { i16, i1 } @llvm.umul.with.overflow.i16(i16, i16)

; --- знаковое: произведение и флаг --------------------------------------------
; Оба результата: произведение + нулевое расширение флага.
define i16 @ovf_s(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_s:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:       ; implicit-def: $r3
; CHECK-NEXT:       ; implicit-def: $r2
; CHECK-NEXT:       ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB0_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB0_2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB0_3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB0_2
;
; OPT-LABEL: ovf_s:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    beq .LBB0_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    br .LBB0_3
; OPT-NEXT: .LBB0_2:
; OPT-NEXT:    mov #0, R2
; OPT-NEXT: .LBB0_3:
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %x = extractvalue { i16, i1 } %s, 0
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  %r = add i16 %x, %oz
  ret i16 %r
}

; Только флаг: младшее слово пары не используется.
define i16 @ovf_s_ov(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_s_ov:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:       ; implicit-def: $r3
; CHECK-NEXT:       ; implicit-def: $r2
; CHECK-NEXT:       ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB1_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_2
;
; OPT-LABEL: ovf_s_ov:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    beq .LBB1_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB1_3
; OPT-NEXT: .LBB1_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB1_3:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  ret i16 %oz
}

; Флаг не используется: обычный mul i16 (форма E3.7, нечётный регистр).
define i16 @ovf_s_val(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_s_val:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ovf_s_val:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %x = extractvalue { i16, i1 } %s, 0
  ret i16 %x
}

; Ветвление по флагу.
define i16 @ovf_s_br(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_s_br:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:       ; implicit-def: $r3
; CHECK-NEXT:       ; implicit-def: $r2
; CHECK-NEXT:       ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB3_2
; CHECK-NEXT:    br .LBB3_1
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ovf_s_br:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    beq .LBB3_2
; OPT-NEXT:       ; %bb.1:                                ; %yes
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB3_3
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB3_3:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %o = extractvalue { i16, i1 } %s, 1
  br i1 %o, label %yes, label %no
yes:
  ret i16 1
no:
  ret i16 0
}

; Константа-множитель: «mul #imm,Reven» и флаг.
define i16 @ovf_s_c(i16 %a) nounwind {
; CHECK-LABEL: ovf_s_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:       ; implicit-def: $r3
; CHECK-NEXT:       ; implicit-def: $r1
; CHECK-NEXT:       ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mul #454, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB4_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB4_2
;
; OPT-LABEL: ovf_s_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mul #454, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    beq .LBB4_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    br .LBB4_3
; OPT-NEXT: .LBB4_2:
; OPT-NEXT:    mov #0, R2
; OPT-NEXT: .LBB4_3:
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 300)
  %x = extractvalue { i16, i1 } %s, 0
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  %r = add i16 %x, %oz
  ret i16 %r
}

; Множитель из памяти.
define i16 @ovf_s_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: ovf_s_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov @R1, R1
; CHECK-NEXT:       ; implicit-def: $r3
; CHECK-NEXT:       ; implicit-def: $r2
; CHECK-NEXT:       ; kill: def $r3 killed $r3 def $r2_r3
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mul R0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB5_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_3:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB5_2
;
; OPT-LABEL: ovf_s_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mul R2, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    beq .LBB5_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    br .LBB5_3
; OPT-NEXT: .LBB5_2:
; OPT-NEXT:    mov #0, R2
; OPT-NEXT: .LBB5_3:
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i16, ptr %p
  %s = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %x = extractvalue { i16, i1 } %s, 0
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  %r = add i16 %x, %oz
  ret i16 %r
}

; --- беззнаковое: флаг — поправленное старшее слово отлично от нуля ----------
define i16 @ovf_u(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_u:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov R0, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB6_9
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB6_2:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB6_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB6_4:
; CHECK-NEXT:    mov 16(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r4
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    mul R0, R4
; CHECK-NEXT:    mov R5, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB6_7
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB6_6:
; CHECK-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB6_7:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_6
; CHECK-NEXT:  .LBB6_8:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_4
; CHECK-NEXT:  .LBB6_9:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_2
;
; OPT-LABEL: ovf_u:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    ; kill: def $r0 killed $r0 def $r0_r1
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R4
; OPT-NEXT:    blt .LBB6_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:  .LBB6_2:
; OPT-NEXT:    mov R4, R5
; OPT-NEXT:    tst R0
; OPT-NEXT:    blt .LBB6_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:  .LBB6_4:
; OPT-NEXT:    mul R4, R0
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    add R3, R5
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB6_6
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:  .LBB6_6:
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.umul.with.overflow.i16(i16 %a, i16 %b)
  %x = extractvalue { i16, i1 } %s, 0
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  %r = add i16 %x, %oz
  ret i16 %r
}

define i16 @ovf_u_ov(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: ovf_u_ov:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB7_9
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_2:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB7_8
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_4:
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    ; implicit-def: $r5
; CHECK-NEXT:    ; implicit-def: $r4
; CHECK-NEXT:    ; kill: def $r5 killed $r5 def $r4_r5
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    mul R0, R4
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_7
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_6:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB7_7:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_6
; CHECK-NEXT:  .LBB7_8:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_4
; CHECK-NEXT:  .LBB7_9:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_2
;
; OPT-LABEL: ovf_u_ov:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    tst R4
; OPT-NEXT:    blt .LBB7_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:  .LBB7_2:
; OPT-NEXT:    mov R4, R5
; OPT-NEXT:    tst R2
; OPT-NEXT:    blt .LBB7_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R0, R5
; OPT-NEXT:  .LBB7_4:
; OPT-NEXT:    mul R4, R2
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB7_6
; OPT-NEXT:  ; %bb.5:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:  .LBB7_6:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %s = call { i16, i1 } @llvm.umul.with.overflow.i16(i16 %a, i16 %b)
  %o = extractvalue { i16, i1 } %s, 1
  %oz = zext i1 %o to i16
  ret i16 %oz
}

; NOW — пара (чётный регистр) и ни одного libcall'а умножения;
; ovf_s_val — наоборот, нечётный регистр (E3.7).
; NOW-LABEL: ovf_s:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_s_ov:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_s_val:
; NOW-NOT:   mul {{.*}}, R{{[024]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_s_br:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_s_c:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_s_mem:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_u:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3
; NOW-LABEL: ovf_u_ov:
; NOW-NOT:   mul {{.*}}, R{{[135]}}
; NOW-NOT:   jsr PC, __mul{{(hi|si)}}3

; MIR — узел пары сразу после ISel (произведение, флаг — сравнение
; старшего слова).
; MIR-LABEL: name: ovf_s
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V1]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V3]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = SRA16 [[V7]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 402, killed [[V6]], killed [[V8]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V9]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADD_rr [[V7]], killed [[V11]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR-LABEL: name: ovf_s_ov
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE killed [[V1]], %subreg.sub_lo, [[V0]], %subreg.sub_hi
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr32pair = MUL_PAIR_rr [[V3]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = SRA16 killed [[V7]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 402, killed [[V6]], killed [[V8]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V9]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR-LABEL: name: ovf_u
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 398, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw

; Кодировки: mul парой, затем сравнение старшего слова (флаг переполнения).
; OBJ: <ovf_s>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: 80 70        mul R0, R2
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0f 02        bne 122 <ovf_s+0x52>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f0 01        br 74 <ovf_s+0x3c>
; OBJ: <ovf_s_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 97 70 2c 01  mul #454, R2
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c2 15 01 00  mov #1, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0f 02        bne 502 <ovf_s_c+0x4e>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f0 01        br 454 <ovf_s_c+0x38>
; OBJ: <ovf_u>:
; OBJ: c4 10   mov R3, R4
; OBJ-NEXT: 00 71   mul R0, R4
