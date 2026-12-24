; ЭТАП E3.7 (PDP11.md §8.3, §17 «muldiv: mul-noeis.ll …»): УМНОЖЕНИЕ i16 БЕЗ
; КОМАНДЫ MUL — libcall __mulhi3.
;
; Процессоры без +mul: generic (база PDP-11/40, CPU по умолчанию), vm1a
; (К1801ВМ1А), lsi11 (LSI-11). Действие легализатора — LibCall
; (PDP11ISelLowering.cpp): генерик сам строит вызов __mulhi3 (первый аргумент
; в R0, остальные — в стеке, §7.2; результат в R0; стек чистит вызывающий).
; Шаблонные RUN — generic (CPU по умолчанию); матрица «-mcpu» (§17 «cpu») —
; два дополнительных RUN (префиксы VM1A/LSI11): vm1a и lsi11 дают тот же
; libcall и ни одной команды mul. MUL командой — только на vm1g
; (cpu-vm1g-mul.ll) и при +eis (mul-eis.ll). Простое умножение регистров —
; libcalls.ll: mul16.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Матрица «-mcpu» (§17 «cpu»): без +mul команда MUL не выбирается: на vm1a и
; lsi11 код побайтово совпадает с generic (тот же libcall);
; явное отрицание (префикс только из NOT, обе ступени):
; от метки noeis_rr до конца файла ни одной команды mul.
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -filetype=asm -o %t.gen.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1a -O2 -verify-machineinstrs -filetype=asm -o %t.vm1a.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=lsi11 -O2 -verify-machineinstrs -filetype=asm -o %t.lsi11.s %s
; RUN: diff --strip-trailing-cr %t.gen.s %t.vm1a.s
; RUN: diff --strip-trailing-cr %t.gen.s %t.lsi11.s
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NONE
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NONE

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 1234

; Регистр × регистр: один вызов __mulhi3, результат в R0.
define i16 @noeis_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: noeis_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; NONE-LABEL: noeis_rr:
; NONE-NOT:   mul{{ }}
  %p = mul i16 %a, %b
  ret i16 %p
}

; Регистр × константа: константа — второй аргумент libcall'а (в стеке).
define i16 @noeis_ir(i16 %a) nounwind {
; CHECK-LABEL: noeis_ir:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_ir:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 %a, 3
  ret i16 %p
}

; Множитель из памяти.
define i16 @noeis_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: noeis_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i16, ptr %p
  %r = mul i16 %a, %b
  ret i16 %r
}

; Произведение в память.
define void @noeis_store(ptr %p, i16 %a, i16 %b) nounwind {
; CHECK-LABEL: noeis_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    mov R0, @R1
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  store i16 %t, ptr %p
  ret void
}

; Произведение элементов массива (цикл с постусловием): вызов в теле цикла.
define i16 @noeis_loop(ptr %p, i16 %n) nounwind {
; CHECK-LABEL: noeis_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov R3, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB4_1
; CHECK-NEXT:  .LBB4_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov @R2, R4
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov R4, @R3
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #2, R2
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov R4, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB4_1
; CHECK-NEXT:    br .LBB4_2
; CHECK-NEXT:  .LBB4_2: ; %exit
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:  .LBB4_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; Порядок двух независимых загрузок и пара регистров зависят от
; планировщика сборки (класс farloop в call.ll): контроль (MSVC
; Release) грузит адрес приёма в R4, множимое в R5; Debug (clang64)
; наоборот. Допускаем оба порядка; семантика -- исполняемая проверка.
; OPT-NEXT:    mov {{(SP|@R1), R[45]}}
; OPT-NEXT:    mov {{(SP|@R1), R[45]}}
; OPT-NEXT:    mov R{{[45]}}, @R{{[45]}}
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    add #2, R1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    blt .LBB4_1
; OPT-NEXT:  ; %bb.2: ; %exit
; OPT-NEXT:    tst (SP)+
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
  %acc = phi i16 [ 1, %entry ], [ %accnext, %loop ]
  %q = phi ptr [ %p, %entry ], [ %qnext, %loop ]
  %v = load i16, ptr %q
  %accnext = mul i16 %acc, %v
  %qnext = getelementptr i16, ptr %q, i16 1
  %inext = add i16 %i, 1
  %c = icmp slt i16 %inext, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %accnext
}

; Продвинутый i8: умножение слов (старшие байты операндов не значимы).
define i8 @noeis_i8(i8 %a, i8 %b) nounwind {
; CHECK-LABEL: noeis_i8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: noeis_i8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i8 %a, %b
  ret i8 %p
}

; Байты (round-trip; из реального objdump): libcall умножения — «jsr PC,
; __mulhi3» с релокацией R_PDP11_PC16; аргументы libcall'а — в стеке.
; OBJ: <noeis_rr>:
; OBJ: e6 0b   tst -(SP)
; OBJ-NEXT: 82 1d 08 00   mov 10(SP), R2
; OBJ-NEXT: 81 11   mov SP, R1
; OBJ-NEXT: 89 10   mov R2, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __mulhi3
