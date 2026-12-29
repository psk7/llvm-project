; Сдвиги i16: функция с minsize и режим без циклов (PDP11.md §8.1; шаг E3.11).
;
; Правило §8.1: цикл через SOB невозможен -> libcall, в частности (1) в
; функции с атрибутом minsize (-Oz), ЕСЛИ вызов короче цикла (решает
; стоимостная функция PDP11Subtarget::preferShiftLibcallForSize); (2) в режиме
; -pdp11-shift-loops=false (библиотечные процедуры остаются нужны для
; будущих моделей без SOB и для этого режима).
;
; Что закреплено:
;   * minsize НЕ меняет выбор: цикл короче вызова при текущем ABI (второй
;     аргумент libcall'а идёт через стек: «tst -(SP); mov SP,R1; mov n,@R1;
;     jsr PC,__ashlhi3; tst (SP)+» — 6-7 слов против 4-6 у цикла) — блоки
;     CHECK и OPT закрепляют циклы, ни одного jsr;
;   * -pdp11-shift-loops=false: NOLOOP (-O2, оба пайплайна) — libcall'ы
;     __ashlhi3/__ashrhi3/__lshrhi3; для вращений libcall'а нет — та же
;     generic-раскладка «or (shl),(srl)» из ДВУХ libcall'ов, что до E3.10/E3.11;
;   * при +eis переменная величина — команда, а не цикл: опция её НЕ трогает
;     (EIS и NOLOOPE одинаковы);
;   * константа класса цикла без EIS при отключённых циклах — libcall.
; Симулятор: e311-sim.py (и с --feat "-mattr=+eis").
; На инструментах E3.10 блоки CHECK/OPT/EIS красны (там libcall'ы).

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; Режим без циклов (-pdp11-shift-loops=false): libcall'ы; для
; вращений — generic-раскладка из двух libcall'ов.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NOLOOP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NOLOOP
; EIS (+eis): переменная величина — команда; опция её не трогает.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NOLOOPE
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NOLOOPE
; Двойная проверка синтаксиса (без EIS и с +eis).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.eis.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o > %t.eis.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.eis.o %t.eis.s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o | diff --strip-trailing-cr - %t.eis.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @llvm.fshl.i16(i16, i16, i16)
declare i16 @llvm.fshr.i16(i16, i16, i16)

; --- minsize, константа класса цикла ------------------------------------------
define i16 @m_shl5(i16 %x) minsize nounwind {
  %r = shl i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: m_shl5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB0_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB0_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_shl5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB0_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB0_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_shl5:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov #5, @R1
; NOLOOP-NEXT:    jsr PC, __ashlhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_shl5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #5, R0
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_shl5:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    ash #5, R0
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_shl5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <m_shl5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_sra5(i16 %x) minsize nounwind {
  %r = ashr i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: m_sra5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB1_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_sra5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB1_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB1_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_sra5:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov #5, @R1
; NOLOOP-NEXT:    jsr PC, __ashrhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_sra5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_sra5:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    ash #-5, R0
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_sra5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <m_sra5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_srl5(i16 %x) minsize nounwind {
  %r = lshr i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: m_srl5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB2_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_srl5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB2_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB2_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_srl5:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov #5, @R1
; NOLOOP-NEXT:    jsr PC, __lshrhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_srl5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_srl5:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    ash #-5, R0
; NOLOOPE-NEXT:    bic #174000, R0
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_srl5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <m_srl5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


; --- minsize, переменная величина ---------------------------------------------
define i16 @m_shl(i16 %x, i16 %n) minsize nounwind {
  %r = shl i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: m_shl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB3_2
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_shl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB3_2
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB3_1
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_shl:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    mov R2, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov 10(SP), R2
; NOLOOP-NEXT:    mov R2, @R1
; NOLOOP-NEXT:    jsr PC, __ashlhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R2
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_shl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_shl:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R2, -(SP)
; NOLOOPE-NEXT:    tst -(SP)
; NOLOOPE-NEXT:    mov SP, R1
; NOLOOPE-NEXT:    mov 10(SP), R2
; NOLOOPE-NEXT:    mov R2, @R1
; NOLOOPE-NEXT:    jsr PC, __ashlhi3
; NOLOOPE-NEXT:    tst (SP)+
; NOLOOPE-NEXT:    mov (SP)+, R2
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_shl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <m_shl+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <m_shl+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_sra(i16 %x, i16 %n) minsize nounwind {
  %r = ashr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: m_sra:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB4_2
; CHECK-NEXT: .LBB4_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB4_1
; CHECK-NEXT: .LBB4_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_sra:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB4_2
; OPT-NEXT: .LBB4_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB4_1
; OPT-NEXT: .LBB4_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_sra:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    mov R2, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov 10(SP), R2
; NOLOOP-NEXT:    mov R2, @R1
; NOLOOP-NEXT:    jsr PC, __ashrhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R2
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_sra:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    neg R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_sra:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R2, -(SP)
; NOLOOPE-NEXT:    tst -(SP)
; NOLOOPE-NEXT:    mov SP, R1
; NOLOOPE-NEXT:    mov 10(SP), R2
; NOLOOPE-NEXT:    mov R2, @R1
; NOLOOPE-NEXT:    jsr PC, __ashrhi3
; NOLOOPE-NEXT:    tst (SP)+
; NOLOOPE-NEXT:    mov (SP)+, R2
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_sra>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <m_sra+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <m_sra+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_srl(i16 %x, i16 %n) minsize nounwind {
  %r = lshr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: m_srl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB5_2
; CHECK-NEXT: .LBB5_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB5_1
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_srl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB5_2
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB5_1
; OPT-NEXT: .LBB5_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_srl:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    mov R2, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov 10(SP), R2
; NOLOOP-NEXT:    mov R2, @R1
; NOLOOP-NEXT:    jsr PC, __lshrhi3
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R2
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_srl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    clr R0
; EIS-NEXT:    neg R2
; EIS-NEXT:    ashc R2, R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_srl:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R2, -(SP)
; NOLOOPE-NEXT:    tst -(SP)
; NOLOOPE-NEXT:    mov SP, R1
; NOLOOPE-NEXT:    mov 10(SP), R2
; NOLOOPE-NEXT:    mov R2, @R1
; NOLOOPE-NEXT:    jsr PC, __lshrhi3
; NOLOOPE-NEXT:    tst (SP)+
; NOLOOPE-NEXT:    mov (SP)+, R2
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_srl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <m_srl+0x36>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <m_srl+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


; --- minsize, вращения --------------------------------------------------------
define i16 @m_rotl5(i16 %x) minsize nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 5)
  ret i16 %r
}
; CHECK-LABEL: m_rotl5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB6_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB6_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_rotl5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB6_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB6_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_rotl5:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov SP, R1
; NOLOOP-NEXT:    mov #5, @R1
; NOLOOP-NEXT:    mov R0, R1
; NOLOOP-NEXT:    swab R1
; NOLOOP-NEXT:    bic #177400, R1
; NOLOOP-NEXT:    clc
; NOLOOP-NEXT:    ror R1
; NOLOOP-NEXT:    clc
; NOLOOP-NEXT:    ror R1
; NOLOOP-NEXT:    clc
; NOLOOP-NEXT:    ror R1
; NOLOOP-NEXT:    jsr PC, __ashlhi3
; NOLOOP-NEXT:    bis R1, R0
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_rotl5:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #5, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_rotl5:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R0, R1
; NOLOOPE-NEXT:    ashc #5, R1
; NOLOOPE-NEXT:    mov R1, R0
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_rotl5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <m_rotl5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_rotl(i16 %x, i16 %n) minsize nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: m_rotl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    bic #177760, R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB7_2
; CHECK-NEXT: .LBB7_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_1
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_rotl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bic #177760, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB7_2
; OPT-NEXT: .LBB7_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB7_1
; OPT-NEXT: .LBB7_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_rotl:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    mov R2, -(SP)
; NOLOOP-NEXT:    mov R3, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov R0, R1
; NOLOOP-NEXT:    mov 12(SP), R3
; NOLOOP-NEXT:    mov #20, R0
; NOLOOP-NEXT:    sub R3, R0
; NOLOOP-NEXT:    bic #177760, R0
; NOLOOP-NEXT:    mov SP, R2
; NOLOOP-NEXT:    mov R0, @R2
; NOLOOP-NEXT:    mov R1, R0
; NOLOOP-NEXT:    jsr PC, __lshrhi3
; NOLOOP-NEXT:    mov R0, R2
; NOLOOP-NEXT:    bic #177760, R3
; NOLOOP-NEXT:    mov SP, R0
; NOLOOP-NEXT:    mov R3, @R0
; NOLOOP-NEXT:    mov R1, R0
; NOLOOP-NEXT:    jsr PC, __ashlhi3
; NOLOOP-NEXT:    bis R2, R0
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R3
; NOLOOP-NEXT:    mov (SP)+, R2
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_rotl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    ashc R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_rotl:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R2, -(SP)
; NOLOOPE-NEXT:    mov R3, -(SP)
; NOLOOPE-NEXT:    tst -(SP)
; NOLOOPE-NEXT:    mov R0, R1
; NOLOOPE-NEXT:    mov 12(SP), R3
; NOLOOPE-NEXT:    mov #20, R0
; NOLOOPE-NEXT:    sub R3, R0
; NOLOOPE-NEXT:    bic #177760, R0
; NOLOOPE-NEXT:    mov SP, R2
; NOLOOPE-NEXT:    mov R0, @R2
; NOLOOPE-NEXT:    mov R1, R0
; NOLOOPE-NEXT:    jsr PC, __lshrhi3
; NOLOOPE-NEXT:    mov R0, R2
; NOLOOPE-NEXT:    bic #177760, R3
; NOLOOPE-NEXT:    mov SP, R0
; NOLOOPE-NEXT:    mov R3, @R0
; NOLOOPE-NEXT:    mov R1, R0
; NOLOOPE-NEXT:    jsr PC, __ashlhi3
; NOLOOPE-NEXT:    bis R2, R0
; NOLOOPE-NEXT:    tst (SP)+
; NOLOOPE-NEXT:    mov (SP)+, R3
; NOLOOPE-NEXT:    mov (SP)+, R2
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_rotl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <m_rotl+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <m_rotl+0x1e>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC


define i16 @m_rotr(i16 %x, i16 %n) minsize nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: m_rotr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    bic #177760, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_2
; CHECK-NEXT: .LBB8_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB8_1
; CHECK-NEXT: .LBB8_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: m_rotr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    bic #177760, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB8_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB8_2:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB8_2
; OPT-NEXT: .LBB8_3:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; NOLOOP-LABEL: m_rotr:
; NOLOOP:       ; %bb.0:
; NOLOOP-NEXT:    mov R1, -(SP)
; NOLOOP-NEXT:    mov R2, -(SP)
; NOLOOP-NEXT:    mov R3, -(SP)
; NOLOOP-NEXT:    tst -(SP)
; NOLOOP-NEXT:    mov R0, R1
; NOLOOP-NEXT:    mov 12(SP), R3
; NOLOOP-NEXT:    mov #20, R0
; NOLOOP-NEXT:    sub R3, R0
; NOLOOP-NEXT:    bic #177760, R0
; NOLOOP-NEXT:    mov SP, R2
; NOLOOP-NEXT:    mov R0, @R2
; NOLOOP-NEXT:    mov R1, R0
; NOLOOP-NEXT:    jsr PC, __ashlhi3
; NOLOOP-NEXT:    mov R0, R2
; NOLOOP-NEXT:    bic #177760, R3
; NOLOOP-NEXT:    mov SP, R0
; NOLOOP-NEXT:    mov R3, @R0
; NOLOOP-NEXT:    mov R1, R0
; NOLOOP-NEXT:    jsr PC, __lshrhi3
; NOLOOP-NEXT:    bis R2, R0
; NOLOOP-NEXT:    tst (SP)+
; NOLOOP-NEXT:    mov (SP)+, R3
; NOLOOP-NEXT:    mov (SP)+, R2
; NOLOOP-NEXT:    mov (SP)+, R1
; NOLOOP-NEXT:    rts PC

; EIS-LABEL: m_rotr:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    neg R0
; EIS-NEXT:    ashc R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; NOLOOPE-LABEL: m_rotr:
; NOLOOPE:       ; %bb.0:
; NOLOOPE-NEXT:    mov R1, -(SP)
; NOLOOPE-NEXT:    mov R2, -(SP)
; NOLOOPE-NEXT:    mov R3, -(SP)
; NOLOOPE-NEXT:    tst -(SP)
; NOLOOPE-NEXT:    mov R0, R1
; NOLOOPE-NEXT:    mov 12(SP), R3
; NOLOOPE-NEXT:    mov #20, R0
; NOLOOPE-NEXT:    sub R3, R0
; NOLOOPE-NEXT:    bic #177760, R0
; NOLOOPE-NEXT:    mov SP, R2
; NOLOOPE-NEXT:    mov R0, @R2
; NOLOOPE-NEXT:    mov R1, R0
; NOLOOPE-NEXT:    jsr PC, __ashlhi3
; NOLOOPE-NEXT:    mov R0, R2
; NOLOOPE-NEXT:    bic #177760, R3
; NOLOOPE-NEXT:    mov SP, R0
; NOLOOPE-NEXT:    mov R3, @R0
; NOLOOPE-NEXT:    mov R1, R0
; NOLOOPE-NEXT:    jsr PC, __lshrhi3
; NOLOOPE-NEXT:    bis R2, R0
; NOLOOPE-NEXT:    tst (SP)+
; NOLOOPE-NEXT:    mov (SP)+, R3
; NOLOOPE-NEXT:    mov (SP)+, R2
; NOLOOPE-NEXT:    mov (SP)+, R1
; NOLOOPE-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <m_rotr>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 13 03        beq {{[0-7]+}} <m_rotr+0x4c>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ed 02        bne {{[0-7]+}} <m_rotr+0x26>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

