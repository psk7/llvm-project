; ТИП i128 -- generic-раскладка (шаг E3.14 -- финализация E3: «i128 -- если
; компилируется, закрепить; иначе честный отказ с владельцем»). Компилирует:
; тип Expand (2 x i64 -> 4 x i32 -> 8 слов): арифметика, логика, умножение
; (школьное разложение из шести __muldi3), сдвиги на константу (слова
; двигает сам DAG, остаток -- формы E3.12: цепочка, при +eis -- «ashc»),
; сравнения (цепочки E3.4/E3.5), select, load/store, trunc/zext/sext, вызов,
; флаг переполнения llvm.{s,u}add.with.overflow.i128. Результат i128 -- через
; sret (указатель в R0), аргументы i128 -- в стеке (по 8 слов). НЕ
; компилирует: деление (sdiv/udiv/srem/urem i128) -- имена __divti3 и др.
; исключены из таблицы libcall'ов на E3.1 (в runtime их нет): «LLVM ERROR:
; unsupported library call operation» (unsupported.ll). Качество -- не цель
; (E4+: сложение i128 -- 124 слова на -O2).
;
; Что закреплено (CHECK -O0 / OPT -O2, оба пайплайна): тело каждой функции
; (эквивалентность по CPU здесь НЕ проверяется: сдвиги при +eis короче);
; OBJ -- объект -O0 (вызов ext128 и libcall'ы -- как релокации); двойная
; проверка синтаксиса.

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

@g128 = global i128 81985529216486895

; --- арифметика ------------------------------------------------------------------------

; CHECK-LABEL: add128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #72, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R4
; CHECK-NEXT:    mov 134(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 132(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R1
; CHECK-NEXT:    mov 126(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 124(SP), R3
; CHECK-NEXT:    mov 122(SP), R5
; CHECK-NEXT:    mov 120(SP), R2
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    mov 44(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 52(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB0_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB0_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB0_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB0_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB0_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB0_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB0_10
; CHECK-NEXT: .LBB0_8:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB0_9:
; CHECK-NEXT:    mov 64(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 16(R0)
; CHECK-NEXT:    mov 62(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 14(R0)
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #72, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB0_10:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB0_9

; OPT-LABEL: add128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #26, SP
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 72(SP), R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 70(SP), R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 66(SP), R5
; OPT-NEXT:    mov 64(SP), R1
; OPT-NEXT:    mov 52(SP), R4
; OPT-NEXT:    mov 50(SP), R3
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov 44(SP), R2
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov 62(SP), R0
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 60(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov 42(SP), R3
; OPT-NEXT:    mov 40(SP), R5
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcc .LBB0_2
; OPT-NEXT: .LBB0_1:
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB0_4
; OPT-NEXT: .LBB0_2:
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    blos .LBB0_5
; OPT-NEXT: .LBB0_3:
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, R1
; OPT-NEXT: .LBB0_4:
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov R3, 6(R0)
; OPT-NEXT:    mov R5, 4(R0)
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    add #26, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB0_5:
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB0_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bhi .LBB0_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB0_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bhi .LBB0_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB0_1
; OPT-NEXT:    br .LBB0_3

; OBJ-LABEL: {{[0-9a-f]+}} <add128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 3a 00  sub #72, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 84 1d 5e 00  mov 136(SP), R4
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 81 1d 58 00  mov 130(SP), R1
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 83 1d 54 00  mov 124(SP), R3
; OBJ-NEXT: 85 1d 52 00  mov 122(SP), R5
; OBJ-NEXT: 82 1d 50 00  mov 120(SP), R2
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 84 1d 24 00  mov 44(SP), R4
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 2a 00  mov 52(SP), R2
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 30 00  mov R4, 60(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 32 00  mov R2, 62(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 5c 87        bcs {{[0-7]+}} <add128+0x1f0>
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <add128+0x180>
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 50 87        bcs {{[0-7]+}} <add128+0x1f0>
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <add128+0x180>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 44 87        bcs {{[0-7]+}} <add128+0x1f0>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <add128+0x180>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 38 87        bcs {{[0-7]+}} <add128+0x1f0>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 84 1d 34 00  mov 64(SP), R4
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 85 1d 0a 00  mov 12(SP), R5
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: f0 10 0e 00  mov R3, 16(R0)
; OBJ-NEXT: 83 1d 32 00  mov 62(SP), R3
; OBJ-NEXT: b0 10 0c 00  mov R2, 14(R0)
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 3a 00  add #72, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: c7 01        br {{[0-7]+}} <add128+0x188>
define i128 @add128(i128 %a, i128 %b) nounwind {
  %r = add i128 %a, %b
  ret i128 %r
}

; CHECK-LABEL: add128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    mov 42(SP), R2
; CHECK-NEXT:    mov 40(SP), R3
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R3, R0
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB1_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_2:
; CHECK-NEXT:    mov 22(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 6(R0)
; CHECK-NEXT:    mov 20(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 4(R0)
; CHECK-NEXT:    mov 16(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 2(R0)
; CHECK-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, @R0
; CHECK-NEXT:    mov R4, 16(R0)
; CHECK-NEXT:    mov R3, 14(R0)
; CHECK-NEXT:    mov R2, 12(R0)
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_3:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_2

; OPT-LABEL: add128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    bis R2, R5
; OPT-NEXT:    bis R3, R5
; OPT-NEXT:    bis R4, R5
; OPT-NEXT:    mov R4, 6(R0)
; OPT-NEXT:    mov R3, 4(R0)
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R5
; OPT-NEXT:    bne .LBB1_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R1
; OPT-NEXT: .LBB1_2:
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R5
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    mov R5, 16(R0)
; OPT-NEXT:    mov R4, 14(R0)
; OPT-NEXT:    mov R3, 12(R0)
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <add128c>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 18 00  sub #30, SP
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJ-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: f6 10 0e 00  mov R3, 16(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 50        bis R3, R0
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 38 03        beq {{[0-7]+}} <add128c+0xe2>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 85 1d 12 00  mov 22(SP), R5
; OBJ-NEXT: 84 1d 02 00  mov 2(SP), R4
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 04 60        add R0, R4
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 70 11 06 00  mov R5, 6(R0)
; OBJ-NEXT: 85 1d 10 00  mov 20(SP), R5
; OBJ-NEXT: 70 11 04 00  mov R5, 4(R0)
; OBJ-NEXT: 85 1d 0e 00  mov 16(SP), R5
; OBJ-NEXT: 70 11 02 00  mov R5, 2(R0)
; OBJ-NEXT: 85 1d 0c 00  mov 14(SP), R5
; OBJ-NEXT: 48 11        mov R5, @R0
; OBJ-NEXT: 30 11 0e 00  mov R4, 16(R0)
; OBJ-NEXT: f0 10 0c 00  mov R3, 14(R0)
; OBJ-NEXT: b0 10 0a 00  mov R2, 12(R0)
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: c6 65 18 00  add #30, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: c7 01        br {{[0-7]+}} <add128c+0x7a>
define i128 @add128c(i128 %a) nounwind {
  %r = add i128 %a, 1
  ret i128 %r
}

; CHECK-LABEL: sub128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #56, SP
; CHECK-NEXT:    mov 122(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R1
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R1
; CHECK-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R1
; CHECK-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R1
; CHECK-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R1
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 64(SP), R1
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB2_2
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    jmp .LBB2_10
; CHECK-NEXT: .LBB2_2:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB2_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB2_4
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    jmp .LBB2_10
; CHECK-NEXT: .LBB2_4:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB2_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB2_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB2_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB2_10
; CHECK-NEXT: .LBB2_8:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_9:
; CHECK-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    sub R0, R5
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R2
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R0
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    mov 40(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sub R3, R5
; CHECK-NEXT:    mov 52(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov 42(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R2
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R3
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R4
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #56, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_10:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_9

; OPT-LABEL: sub128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #26, SP
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 72(SP), R0
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 70(SP), R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 66(SP), R5
; OPT-NEXT:    mov 64(SP), R1
; OPT-NEXT:    mov 52(SP), R4
; OPT-NEXT:    mov 50(SP), R3
; OPT-NEXT:    mov 46(SP), R2
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sub R5, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R4
; OPT-NEXT:    mov 62(SP), R1
; OPT-NEXT:    mov 60(SP), R0
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bcc .LBB2_2
; OPT-NEXT: .LBB2_1:
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB2_4
; OPT-NEXT: .LBB2_2:
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    blos .LBB2_5
; OPT-NEXT: .LBB2_3:
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB2_4:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sub R0, R4
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 16(R0)
; OPT-NEXT:    mov R3, 14(R0)
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R2, R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    sbc R5
; OPT-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R2, R5
; OPT-NEXT:    mov R5, 6(R0)
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    add #26, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_5:
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcs .LBB2_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bhi .LBB2_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcs .LBB2_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bhi .LBB2_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcs .LBB2_1
; OPT-NEXT:    br .LBB2_3

; OBJ-LABEL: {{[0-9a-f]+}} <sub128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 2e 00  sub #56, SP
; OBJ-NEXT: 81 1d 52 00  mov 122(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 81 1d 50 00  mov 120(SP), R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: 81 1d 40 00  mov 100(SP), R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJ-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 76 10 20 00  mov R1, 40(SP)
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 76 10 22 00  mov R1, 42(SP)
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <sub128+0xac>
; OBJ-NEXT: 77 00 24 01  jmp {{[0-7]+}} <sub128+0x1d0>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 20 82        bhi {{[0-7]+}} <sub128+0xf8>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <sub128+0xc8>
; OBJ-NEXT: 77 00 08 01  jmp {{[0-7]+}} <sub128+0x1d0>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <sub128+0xf8>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 78 87        bcs {{[0-7]+}} <sub128+0x1d0>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <sub128+0xf8>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 6c 87        bcs {{[0-7]+}} <sub128+0x1d0>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 84 1d 0c 00  mov 14(SP), R4
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 85 1d 1e 00  mov 36(SP), R5
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 05 e0        sub R0, R5
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 02 e1        sub R4, R2
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 00 e1        sub R4, R0
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 01 e1        sub R4, R1
; OBJ-NEXT: 84 1d 20 00  mov 40(SP), R4
; OBJ-NEXT: c5 e0        sub R3, R5
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: 83 1d 22 00  mov 42(SP), R3
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 82 1d 2a 00  mov 52(SP), R2
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 01 e0        sub R0, R1
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 02 e0        sub R0, R2
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 03 e0        sub R0, R3
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 04 e0        sub R0, R4
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 2e 00  add #56, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 93 01        br {{[0-7]+}} <sub128+0x100>
define i128 @sub128(i128 %a, i128 %b) nounwind {
  %r = sub i128 %a, %b
  ret i128 %r
}

; CHECK-LABEL: neg128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #36, SP
; CHECK-NEXT:    mov 62(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB3_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB3_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB3_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB3_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB3_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB3_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB3_10
; CHECK-NEXT: .LBB3_8:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_9:
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R5
; CHECK-NEXT:    sub R0, R5
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R0
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R2
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    mov 32(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    sub R3, R5
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R0
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R1
; CHECK-NEXT:    sub R4, R1
; CHECK-NEXT:    mov R4, R2
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, R2
; CHECK-NEXT:    sbc R2
; CHECK-NEXT:    mov R4, R3
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R2
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R3
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sbc R4
; CHECK-NEXT:    sub R0, R4
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #36, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_10:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB3_9

; OPT-LABEL: neg128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R3
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R5
; OPT-NEXT:    mov R5, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R2
; OPT-NEXT:    blos .LBB3_2
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB3_4
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    tst R2
; OPT-NEXT:    bcc .LBB3_5
; OPT-NEXT: .LBB3_3:
; OPT-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB3_4:
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R5
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    sub R2, R0
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    sbc R4
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    sbc R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R5, R4
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 2(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R3
; OPT-NEXT:    mov 16(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R0
; OPT-NEXT:    mov R0, R5
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R1, R4
; OPT-NEXT:    sbc R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R1, R2
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    sub R3, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sbc R3
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R3
; OPT-NEXT:    sbc R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R4
; OPT-NEXT:    sbc R1
; OPT-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    sub R5, R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov R4, 4(R0)
; OPT-NEXT:    mov R3, 2(R0)
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_5:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bhi .LBB3_1
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcs .LBB3_3
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    tst R4
; OPT-NEXT:    bhi .LBB3_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    tst R4
; OPT-NEXT:    bcs .LBB3_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    tst R0
; OPT-NEXT:    bhi .LBB3_1
; OPT-NEXT:    br .LBB3_3

; OBJ-LABEL: {{[0-9a-f]+}} <neg128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 1e 00  sub #36, SP
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 78 82        bhi {{[0-7]+}} <neg128+0x154>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 14 87        bcs {{[0-7]+}} <neg128+0x94>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 70 82        bhi {{[0-7]+}} <neg128+0x154>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0c 87        bcs {{[0-7]+}} <neg128+0x94>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 68 82        bhi {{[0-7]+}} <neg128+0x154>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 04 87        bcs {{[0-7]+}} <neg128+0x94>
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 60 82        bhi {{[0-7]+}} <neg128+0x154>
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 84 1d 0c 00  mov 14(SP), R4
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 45 10        mov R1, R5
; OBJ-NEXT: 05 e0        sub R0, R5
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 00 e1        sub R4, R0
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 02 e1        sub R4, R2
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 01 e1        sub R4, R1
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: c5 e0        sub R3, R5
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 80 0b        sbc R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 00 e1        sub R4, R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 02 e1        sub R4, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 81 0b        sbc R1
; OBJ-NEXT: 01 e1        sub R4, R1
; OBJ-NEXT: 02 11        mov R4, R2
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 02 11        mov R4, R2
; OBJ-NEXT: 82 0b        sbc R2
; OBJ-NEXT: 03 11        mov R4, R3
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 02 e0        sub R0, R2
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 03 e0        sub R0, R3
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 84 0b        sbc R4
; OBJ-NEXT: 04 e0        sub R0, R4
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 1e 00  add #36, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 9f 01        br {{[0-7]+}} <neg128+0x9c>
define i128 @neg128(i128 %a) nounwind {
  %r = sub i128 0, %a
  ret i128 %r
}

; --- логика ---------------------------------------------------------------------------

; CHECK-LABEL: and128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R1
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R5
; CHECK-NEXT:    mov 54(SP), R4
; CHECK-NEXT:    mov 52(SP), R3
; CHECK-NEXT:    mov 50(SP), R2
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R2
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R3
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R4
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R5
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R1
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: and128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R2
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    com R2
; OPT-NEXT:    bic R2, R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    com R3
; OPT-NEXT:    bic R3, R2
; OPT-NEXT:    mov 42(SP), R4
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    com R4
; OPT-NEXT:    bic R4, R3
; OPT-NEXT:    mov 44(SP), R5
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    com R5
; OPT-NEXT:    bic R5, R4
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov 26(SP), R5
; OPT-NEXT:    com R0
; OPT-NEXT:    bic R0, R5
; OPT-NEXT:    mov 50(SP), R0
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    com R0
; OPT-NEXT:    bic R0, R1
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov R5, 14(R0)
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R3, 10(R0)
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    com R0
; OPT-NEXT:    bic R0, R1
; OPT-NEXT:    mov R1, 2(R2)
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    com R0
; OPT-NEXT:    bic R0, R1
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <and128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 20 00  sub #40, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 85 1d 2e 00  mov 56(SP), R5
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 02 40        bic R0, R2
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 03 40        bic R0, R3
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 04 40        bic R0, R4
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 05 40        bic R0, R5
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 01 40        bic R0, R1
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 20 00  add #40, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @and128(i128 %a, i128 %b) nounwind {
  %r = and i128 %a, %b
  ret i128 %r
}

; CHECK-LABEL: or128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R1
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R5
; CHECK-NEXT:    mov 54(SP), R4
; CHECK-NEXT:    mov 52(SP), R3
; CHECK-NEXT:    mov 50(SP), R2
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R2
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R3
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R4
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R5
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R1
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: or128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 40(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R3
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R4
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    bis R4, R3
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    bis R1, R4
; OPT-NEXT:    mov 50(SP), R5
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    bis R5, R1
; OPT-NEXT:    mov 52(SP), R2
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R2, R5
; OPT-NEXT:    mov R5, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R3, 10(R0)
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    bis R1, R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    bis R1, R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <or128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 20 00  sub #40, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 85 1d 2e 00  mov 56(SP), R5
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 02 50        bis R0, R2
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 03 50        bis R0, R3
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 04 50        bis R0, R4
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 05 50        bis R0, R5
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 01 50        bis R0, R1
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 20 00  add #40, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @or128(i128 %a, i128 %b) nounwind {
  %r = or i128 %a, %b
  ret i128 %r
}

; CHECK-LABEL: xor128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R1
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R5
; CHECK-NEXT:    mov 54(SP), R4
; CHECK-NEXT:    mov 52(SP), R3
; CHECK-NEXT:    mov 50(SP), R2
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R2
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R3
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R4
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R5
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R1
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: xor128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 40(SP), R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R3
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    xor R3, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R4
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    xor R4, R3
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    xor R1, R4
; OPT-NEXT:    mov 50(SP), R5
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    xor R5, R1
; OPT-NEXT:    mov 52(SP), R2
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    xor R2, R5
; OPT-NEXT:    mov R5, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R3, 10(R0)
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <xor128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 20 00  sub #40, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 85 1d 2e 00  mov 56(SP), R5
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 02 78        xor R0, R2
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 03 78        xor R0, R3
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 04 78        xor R0, R4
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 05 78        xor R0, R5
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 01 78        xor R0, R1
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 20 00  add #40, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @xor128(i128 %a, i128 %b) nounwind {
  %r = xor i128 %a, %b
  ret i128 %r
}

; --- умножение и сдвиги ----------------------------------------------------------------

; CHECK-LABEL: mul128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #230, SP
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 274(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 272(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 270(SP), R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 266(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 264(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 262(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 260(SP), R5
; CHECK-NEXT:    mov 256(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 254(SP), R4
; CHECK-NEXT:    mov 252(SP), R2
; CHECK-NEXT:    mov 250(SP), R1
; CHECK-NEXT:    mov 246(SP), R3
; CHECK-NEXT:    mov 244(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 242(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 240(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 236(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 220(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 16(R0)
; CHECK-NEXT:    mov 22(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 14(R0)
; CHECK-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R2, 4(R0)
; CHECK-NEXT:    mov R5, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 136(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 140(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 144(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 146(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 126(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 130(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, R5
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 200(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 170(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 56(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    mov 64(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 204(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 106(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 216(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 112(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 114(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov 170(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 124(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 132(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 124(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 134(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 130(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 166(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 132(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 160(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, 164(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R1, 142(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 140(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 150(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 142(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 152(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    mov R3, 154(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 146(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 150(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 172(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 152(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 156(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 154(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 162(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 156(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 160(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 174(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 162(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    mov 164(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 176(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 166(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 170(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 226(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 172(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov 174(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 176(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 200(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R5
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 202(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 206(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 210(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 202(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 204(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 224(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 206(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 212(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 210(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 214(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 212(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 214(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 222(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 216(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 220(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov 222(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 224(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 226(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, @R0
; CHECK-NEXT:    mov R4, 16(R0)
; CHECK-NEXT:    mov R3, 14(R0)
; CHECK-NEXT:    mov R2, 12(R0)
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    add #230, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #62, SP
; OPT-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 112(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R5, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 110(SP), R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 74(SP), R1
; OPT-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    mov R3, 60(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R5, 12(R0)
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 72(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R5, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 70(SP), R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 116(SP), R1
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 114(SP), R1
; OPT-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov R5, 2(R0)
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov 32(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R5, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R5, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, R5
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R5, 2(R0)
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 106(SP), R1
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov 104(SP), R1
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 102(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 36(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 6(R0)
; OPT-NEXT:    mov 34(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 126(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 124(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 122(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 120(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov 22(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 24(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 40(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 60(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 60(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 52(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R3, R5
; OPT-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, 16(R1)
; OPT-NEXT:    mov R4, 14(R1)
; OPT-NEXT:    mov R0, 12(R1)
; OPT-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 10(R1)
; OPT-NEXT:    add #62, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 98 00  sub #230, SP
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d bc 00  mov 274(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d ba 00  mov 272(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d b8 00  mov 270(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d b6 00  mov 266(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d b4 00  mov 264(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d b2 00  mov 262(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 85 1d b0 00  mov 260(SP), R5
; OBJ-NEXT: 80 1d ae 00  mov 256(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 84 1d ac 00  mov 254(SP), R4
; OBJ-NEXT: 82 1d aa 00  mov 252(SP), R2
; OBJ-NEXT: 81 1d a8 00  mov 250(SP), R1
; OBJ-NEXT: 83 1d a6 00  mov 246(SP), R3
; OBJ-NEXT: 80 1d a4 00  mov 244(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d a2 00  mov 242(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d a0 00  mov 240(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 9e 00  mov 236(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 90 00  mov R0, 220(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 30 11 0e 00  mov R4, 16(R0)
; OBJ-NEXT: 84 1d 12 00  mov 22(SP), R4
; OBJ-NEXT: b0 10 0c 00  mov R2, 14(R0)
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: b0 10 04 00  mov R2, 4(R0)
; OBJ-NEXT: 70 11 02 00  mov R5, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 5e 00  mov R0, 136(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 36 10 60 00  mov R0, 140(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 36 10 64 00  mov R0, 144(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 36 10 66 00  mov R0, 146(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 56 00  mov R0, 126(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 36 10 58 00  mov R0, 130(SP)
; OBJ-NEXT: c4 10        mov R3, R4
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 05 10        mov R0, R5
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 36 10 80 00  mov R0, 200(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 78 00  mov R0, 170(SP)
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 2e 00  mov 56(SP), R2
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: f6 10 36 00  mov R3, 66(SP)
; OBJ-NEXT: 83 1d 32 00  mov 62(SP), R3
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 83 1d 34 00  mov 64(SP), R3
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 1d 78 00  mov 170(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 76 10 42 00  mov R1, 102(SP)
; OBJ-NEXT: 81 1d 78 00  mov 170(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 36 10 84 00  mov R0, 204(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 46 00  mov R2, 106(SP)
; OBJ-NEXT: 82 1d 42 00  mov 102(SP), R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: f6 10 48 00  mov R3, 110(SP)
; OBJ-NEXT: 83 1d 44 00  mov 104(SP), R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 36 10 8e 00  mov R0, 216(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 4a 00  mov R0, 112(SP)
; OBJ-NEXT: 80 1d 78 00  mov 170(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 76 10 4e 00  mov R1, 116(SP)
; OBJ-NEXT: 81 1d 78 00  mov 170(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 36 10 50 00  mov R0, 120(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: 80 1d 78 00  mov 170(SP), R0
; OBJ-NEXT: b6 10 54 00  mov R2, 124(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 52 00  mov R0, 122(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 76 10 5a 00  mov R1, 132(SP)
; OBJ-NEXT: 81 1d 78 00  mov 170(SP), R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 60        add R1, R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 54 00  mov 124(SP), R1
; OBJ-NEXT: 36 10 5c 00  mov R0, 134(SP)
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 58 00  mov 130(SP), R1
; OBJ-NEXT: 36 10 76 00  mov R0, 166(SP)
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: f6 10 70 00  mov R3, 160(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 76 10 74 00  mov R1, 164(SP)
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 04 60        add R0, R4
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 76 10 62 00  mov R1, 142(SP)
; OBJ-NEXT: 81 1d 5e 00  mov 136(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 36 10 68 00  mov R0, 150(SP)
; OBJ-NEXT: 80 1d 62 00  mov 142(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 6a 00  mov R2, 152(SP)
; OBJ-NEXT: 82 1d 64 00  mov 144(SP), R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: f6 10 6c 00  mov R3, 154(SP)
; OBJ-NEXT: 83 1d 66 00  mov 146(SP), R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 68 00  mov 150(SP), R1
; OBJ-NEXT: 36 10 7a 00  mov R0, 172(SP)
; OBJ-NEXT: 80 1d 6a 00  mov 152(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 6e 00  mov R0, 156(SP)
; OBJ-NEXT: 80 1d 6c 00  mov 154(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 72 00  mov R0, 162(SP)
; OBJ-NEXT: 80 1d 6e 00  mov 156(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 70 00  mov 160(SP), R2
; OBJ-NEXT: 36 10 7c 00  mov R0, 174(SP)
; OBJ-NEXT: 80 1d 72 00  mov 162(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 83 1d 74 00  mov 164(SP), R3
; OBJ-NEXT: 36 10 7e 00  mov R0, 176(SP)
; OBJ-NEXT: 80 1d 76 00  mov 166(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 78 00  mov 170(SP), R1
; OBJ-NEXT: 36 10 96 00  mov R0, 226(SP)
; OBJ-NEXT: 80 1d 7a 00  mov 172(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: 80 1d 7c 00  mov 174(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 80 1d 7e 00  mov 176(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 04 60        add R0, R4
; OBJ-NEXT: 80 1d 80 00  mov 200(SP), R0
; OBJ-NEXT: 45 60        add R1, R5
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 82 00  mov R0, 202(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 86 00  mov R0, 206(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 88 00  mov R0, 210(SP)
; OBJ-NEXT: 80 1d 82 00  mov 202(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 84 00  mov 204(SP), R1
; OBJ-NEXT: 36 10 94 00  mov R0, 224(SP)
; OBJ-NEXT: 80 1d 86 00  mov 206(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 8a 00  mov R0, 212(SP)
; OBJ-NEXT: 80 1d 88 00  mov 210(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 8c 00  mov R0, 214(SP)
; OBJ-NEXT: 80 1d 8a 00  mov 212(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 8c 00  mov 214(SP), R1
; OBJ-NEXT: 36 10 92 00  mov R0, 222(SP)
; OBJ-NEXT: 80 1d 8e 00  mov 216(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 90 00  mov 220(SP), R0
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 81 1d 92 00  mov 222(SP), R1
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 94 00  mov 224(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 96 00  mov 226(SP), R1
; OBJ-NEXT: 48 11        mov R5, @R0
; OBJ-NEXT: 30 11 0e 00  mov R4, 16(R0)
; OBJ-NEXT: f0 10 0c 00  mov R3, 14(R0)
; OBJ-NEXT: b0 10 0a 00  mov R2, 12(R0)
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: c6 65 98 00  add #230, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @mul128(i128 %a, i128 %b) nounwind {
  %r = mul i128 %a, %b
  ret i128 %r
}

; CHECK-LABEL: mul128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #104, SP
; CHECK-NEXT:    mov 130(SP), R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 126(SP), R1
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 124(SP), R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R2
; CHECK-NEXT:    mov 116(SP), R1
; CHECK-NEXT:    mov 114(SP), R3
; CHECK-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R3
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #3, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R4
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #3, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, R5
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #3, 10(R0)
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R4
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    mov R4, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 50(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R3, R4
; CHECK-NEXT:    mov 54(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R5
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 60(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 70(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 100(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 102(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, @R0
; CHECK-NEXT:    mov R4, 16(R0)
; CHECK-NEXT:    mov R3, 14(R0)
; CHECK-NEXT:    mov R2, 12(R0)
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    add #104, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #32, SP
; OPT-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #3, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    mov R3, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #3, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 24(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 20(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R5, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 56(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 50(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #3, 10(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R5, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R3, R5
; OPT-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, 16(R1)
; OPT-NEXT:    mov R4, 14(R1)
; OPT-NEXT:    mov R0, 12(R1)
; OPT-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 10(R1)
; OPT-NEXT:    add #32, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul128c>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 44 00  sub #104, SP
; OBJ-NEXT: 81 1d 58 00  mov 130(SP), R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: 81 1d 56 00  mov 126(SP), R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 81 1d 54 00  mov 124(SP), R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: 81 1d 52 00  mov 122(SP), R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: 82 1d 50 00  mov 120(SP), R2
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 83 1d 4c 00  mov 114(SP), R3
; OBJ-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJ-NEXT: 83 1d 4a 00  mov 112(SP), R3
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 03 00 08 00 mov #3, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 84 10        mov R2, R4
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: f6 10 1e 00  mov R3, 36(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 03 00 08 00 mov #3, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 05 10        mov R0, R5
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 03 00 08 00 mov #3, 10(R0)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 3a 00  mov R2, 72(SP)
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 60        add R1, R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 04 60        add R0, R4
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 11 42 00  mov R4, 102(SP)
; OBJ-NEXT: 84 1d 24 00  mov 44(SP), R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 36 11 26 00  mov R4, 46(SP)
; OBJ-NEXT: 84 1d 24 00  mov 44(SP), R4
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: c4 60        add R3, R4
; OBJ-NEXT: 83 1d 2c 00  mov 54(SP), R3
; OBJ-NEXT: 45 60        add R1, R5
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 40 00  mov 100(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 48 11        mov R5, @R0
; OBJ-NEXT: 30 11 0e 00  mov R4, 16(R0)
; OBJ-NEXT: f0 10 0c 00  mov R3, 14(R0)
; OBJ-NEXT: b0 10 0a 00  mov R2, 12(R0)
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: c6 65 44 00  add #104, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @mul128c(i128 %a) nounwind {
  %r = mul i128 %a, 3
  ret i128 %r
}

; CHECK-LABEL: shl128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #66, SP
; CHECK-NEXT:    mov 112(SP), R1
; CHECK-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1
; CHECK-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R1
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R1
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R1
; CHECK-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R2
; CHECK-NEXT:    mov 76(SP), R3
; CHECK-NEXT:    mov 74(SP), R4
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_1:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_3:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_5:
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
; CHECK-NEXT:    bne .LBB9_5
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 32(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R5                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R5
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #66, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov 26(SP), R3
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov 22(SP), R0
; OPT-NEXT:    mov #3, R5
; OPT-NEXT: .LBB9_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    rol R4
; OPT-NEXT:    sob R5, .LBB9_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 16(R0)
; OPT-NEXT:    mov R3, 14(R0)
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov #3, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB9_3:
; OPT-NEXT:    asl R3
; OPT-NEXT:    rol R4
; OPT-NEXT:    rol R5
; OPT-NEXT:    rol R2
; OPT-NEXT:    sob R1, .LBB9_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 6(R1)
; OPT-NEXT:    mov R5, 4(R1)
; OPT-NEXT:    mov R4, 2(R1)
; OPT-NEXT:    mov R3, @R1
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB9_5:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB9_5
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl128c>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 36 00  sub #66, SP
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 76 10 20 00  mov R1, 40(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 22 00  mov R1, 42(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 76 10 28 00  mov R1, 50(SP)
; OBJ-NEXT: 82 1d 40 00  mov 100(SP), R2
; OBJ-NEXT: 83 1d 3e 00  mov 76(SP), R3
; OBJ-NEXT: 84 1d 3c 00  mov 74(SP), R4
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 18 00  mov R4, 30(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 1a 00  mov R3, 32(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 34 00  mov R1, 64(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl128c+0x58>
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 84 1d 26 00  mov 46(SP), R4
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 0e 00  mov R4, 16(SP)
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 0e 00  mov R4, 16(SP)
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl128c+0xc8>
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <shl128c+0x120>
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 85 1d 06 00  mov 6(SP), R5
; OBJ-NEXT: 05 50        bis R0, R5
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 36 00  add #66, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @shl128c(i128 %a) nounwind {
  %r = shl i128 %a, 3
  ret i128 %r
}

; CHECK-LABEL: sra128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #66, SP
; CHECK-NEXT:    mov 112(SP), R1
; CHECK-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R1
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R1
; CHECK-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R1
; CHECK-NEXT:    mov 100(SP), R2
; CHECK-NEXT:    mov 76(SP), R3
; CHECK-NEXT:    mov 74(SP), R4
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_1:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_3:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_5:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_5
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R5                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #66, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov #3, R1
; OPT-NEXT:    mov R0, R5
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    asr R4
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R5
; OPT-NEXT:    sob R1, .LBB10_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 16(R1)
; OPT-NEXT:    mov R3, 14(R1)
; OPT-NEXT:    mov R2, 12(R1)
; OPT-NEXT:    mov R5, 10(R1)
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov #3, R1
; OPT-NEXT: .LBB10_3:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R5
; OPT-NEXT:    ror R4
; OPT-NEXT:    ror R3
; OPT-NEXT:    sob R1, .LBB10_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, 4(R1)
; OPT-NEXT:    mov R4, 2(R1)
; OPT-NEXT:    mov R3, @R1
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB10_5:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB10_5
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    bis R0, R2
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra128c>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 36 00  sub #66, SP
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 76 10 22 00  mov R1, 42(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 76 10 28 00  mov R1, 50(SP)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 82 1d 40 00  mov 100(SP), R2
; OBJ-NEXT: 83 1d 3e 00  mov 76(SP), R3
; OBJ-NEXT: 84 1d 3c 00  mov 74(SP), R4
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 1e 00  mov R3, 36(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 20 00  mov R4, 40(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 34 00  mov R1, 64(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: db 02        bne {{[0-7]+}} <sra128c+0x54>
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra128c+0xae>
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJ-NEXT: 85 1d 14 00  mov 24(SP), R5
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 40 51        bis R5, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <sra128c+0x102>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 85 1d 06 00  mov 6(SP), R5
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 36 00  add #66, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @sra128c(i128 %a) nounwind {
  %r = ashr i128 %a, 3
  ret i128 %r
}

; CHECK-LABEL: srl128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #66, SP
; CHECK-NEXT:    mov 112(SP), R1
; CHECK-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R1
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R1
; CHECK-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R1
; CHECK-NEXT:    mov 100(SP), R2
; CHECK-NEXT:    mov 76(SP), R3
; CHECK-NEXT:    mov 74(SP), R4
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_1:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB11_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_3:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB11_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_5:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB11_5
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R5                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #66, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov #3, R1
; OPT-NEXT:    mov R0, R5
; OPT-NEXT: .LBB11_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R4
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R5
; OPT-NEXT:    sob R1, .LBB11_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, 16(R1)
; OPT-NEXT:    mov R3, 14(R1)
; OPT-NEXT:    mov R2, 12(R1)
; OPT-NEXT:    mov R5, 10(R1)
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R5
; OPT-NEXT:    mov 12(SP), R4
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov #3, R1
; OPT-NEXT: .LBB11_3:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R5
; OPT-NEXT:    ror R4
; OPT-NEXT:    ror R3
; OPT-NEXT:    sob R1, .LBB11_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, 4(R1)
; OPT-NEXT:    mov R4, 2(R1)
; OPT-NEXT:    mov R3, @R1
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB11_5:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB11_5
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    bis R0, R2
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl128c>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 36 00  sub #66, SP
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 76 10 22 00  mov R1, 42(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 76 10 28 00  mov R1, 50(SP)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 82 1d 40 00  mov 100(SP), R2
; OBJ-NEXT: 83 1d 3e 00  mov 76(SP), R3
; OBJ-NEXT: 84 1d 3c 00  mov 74(SP), R4
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 84 1d 2c 00  mov 54(SP), R4
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 1e 00  mov R3, 36(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 20 00  mov R4, 40(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 2c 00  mov R4, 54(SP)
; OBJ-NEXT: f6 10 2e 00  mov R3, 56(SP)
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 34 00  mov R1, 64(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: db 02        bne {{[0-7]+}} <srl128c+0x54>
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <srl128c+0xae>
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJ-NEXT: 85 1d 14 00  mov 24(SP), R5
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 40 51        bis R5, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: db 02        bne {{[0-7]+}} <srl128c+0x102>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 85 1d 06 00  mov 6(SP), R5
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 36 00  add #66, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @srl128c(i128 %a) nounwind {
  %r = lshr i128 %a, 3
  ret i128 %r
}

; --- сравнения и select ----------------------------------------------------------------

; CHECK-LABEL: eq128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #46, SP
; CHECK-NEXT:    mov 120(SP), R4
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R1
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R3
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R2
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R5
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R5
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R5
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R0
; CHECK-NEXT:    xor R4, R2
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB12_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB12_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #46, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_3:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB12_2

; OPT-LABEL: eq128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    xor R3, R0
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    mov 34(SP), R3
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    xor R3, R1
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    xor R0, R3
; OPT-NEXT:    bis R2, R3
; OPT-NEXT:    bis R1, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    bne .LBB12_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB12_3
; OPT-NEXT: .LBB12_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB12_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <eq128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 26 00  sub #46, SP
; OBJ-NEXT: 84 1d 50 00  mov 120(SP), R4
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 83 1d 48 00  mov 110(SP), R3
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 82 1d 40 00  mov 100(SP), R2
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 85 1d 36 00  mov 66(SP), R5
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 05 78        xor R0, R5
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 05 50        bis R0, R5
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 40 51        bis R5, R0
; OBJ-NEXT: 02 79        xor R4, R2
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 81 50        bis R2, R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 22 00  mov R1, 42(SP)
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <eq128+0x11c>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 26 00  add #46, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <eq128+0x108>
define i16 @eq128(i128 %a, i128 %b) nounwind {
  %c = icmp eq i128 %a, %b
  %r = zext i1 %c to i16
  ret i16 %r
}

; CHECK-LABEL: ult128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #62, SP
; CHECK-NEXT:    mov 124(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB13_2
; CHECK-NEXT:       ; %bb.35:
; CHECK-NEXT:    jmp .LBB13_30
; CHECK-NEXT: .LBB13_2:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB13_3
; CHECK-NEXT:       ; %bb.37:
; CHECK-NEXT:    jmp .LBB13_30
; CHECK-NEXT: .LBB13_3:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB13_4
; CHECK-NEXT:       ; %bb.39:
; CHECK-NEXT:    jmp .LBB13_30
; CHECK-NEXT: .LBB13_4:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB13_5
; CHECK-NEXT:       ; %bb.41:
; CHECK-NEXT:    jmp .LBB13_30
; CHECK-NEXT: .LBB13_5:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_14
; CHECK-NEXT:       ; %bb.8:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_29
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_14
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_29
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_14
; CHECK-NEXT:       ; %bb.12:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_29
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_29
; CHECK-NEXT: .LBB13_14:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_15:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.16:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_23
; CHECK-NEXT:       ; %bb.17:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_28
; CHECK-NEXT:       ; %bb.18:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_23
; CHECK-NEXT:       ; %bb.19:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_28
; CHECK-NEXT:       ; %bb.20:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB13_23
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_28
; CHECK-NEXT:       ; %bb.22:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB13_28
; CHECK-NEXT: .LBB13_23:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_24:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB13_27
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_26:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bit #1, R0
; CHECK-NEXT:    bne .LBB13_32
; CHECK-NEXT:    br .LBB13_31
; CHECK-NEXT: .LBB13_27:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_26
; CHECK-NEXT: .LBB13_28:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_24
; CHECK-NEXT: .LBB13_29:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB13_15
; CHECK-NEXT: .LBB13_30:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.33:
; CHECK-NEXT:    jmp .LBB13_6
; CHECK-NEXT: .LBB13_31:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #62, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_32:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #62, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ult128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #16, SP
; OPT-NEXT:    mov 70(SP), R4
; OPT-NEXT:    mov 66(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 64(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 62(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 50(SP), R2
; OPT-NEXT:    mov 46(SP), R3
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R1
; OPT-NEXT:    beq .LBB13_27
; OPT-NEXT: .LBB13_4:
; OPT-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bhi .LBB13_8
; OPT-NEXT: .LBB13_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bcc .LBB13_7
; OPT-NEXT: .LBB13_6:
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB13_9
; OPT-NEXT: .LBB13_7:
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    blos .LBB13_19
; OPT-NEXT: .LBB13_8:
; OPT-NEXT:    mov R0, R3
; OPT-NEXT: .LBB13_9:
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 60(SP), R2
; OPT-NEXT:    mov 56(SP), R5
; OPT-NEXT:    mov 54(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R0
; OPT-NEXT:    mov 36(SP), R4
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bhi .LBB13_13
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcc .LBB13_12
; OPT-NEXT: .LBB13_11:
; OPT-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB13_13
; OPT-NEXT: .LBB13_12:
; OPT-NEXT:    cmp R4, R5
; OPT-NEXT:    blos .LBB13_23
; OPT-NEXT: .LBB13_13:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB13_16
; OPT-NEXT:       ; %bb.14:
; OPT-NEXT:    bit #1, R3
; OPT-NEXT:    bne .LBB13_17
; OPT-NEXT: .LBB13_15:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB13_18
; OPT-NEXT: .LBB13_16:
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    bit #1, R0
; OPT-NEXT:    beq .LBB13_15
; OPT-NEXT: .LBB13_17:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB13_18:
; OPT-NEXT:    add #16, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB13_19:
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcs .LBB13_6
; OPT-NEXT:       ; %bb.20:
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB13_8
; OPT-NEXT:       ; %bb.21:
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB13_6
; OPT-NEXT:       ; %bb.22:
; OPT-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB13_6
; OPT-NEXT:    br .LBB13_8
; OPT-NEXT: .LBB13_23:
; OPT-NEXT:    cmp R4, R5
; OPT-NEXT:    bcs .LBB13_11
; OPT-NEXT:       ; %bb.24:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bhi .LBB13_13
; OPT-NEXT:       ; %bb.25:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcs .LBB13_11
; OPT-NEXT:       ; %bb.26:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcs .LBB13_11
; OPT-NEXT:    br .LBB13_13
; OPT-NEXT: .LBB13_27:
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    blos .LBB13_5
; OPT-NEXT:    br .LBB13_8

; OBJ-LABEL: {{[0-9a-f]+}} <ult128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 32 00  sub #62, SP
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <ult128+0xa6>
; OBJ-NEXT: 77 00 42 01  jmp {{[0-7]+}} <ult128+0x1e8>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <ult128+0xb6>
; OBJ-NEXT: 77 00 32 01  jmp {{[0-7]+}} <ult128+0x1e8>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <ult128+0xc6>
; OBJ-NEXT: 77 00 22 01  jmp {{[0-7]+}} <ult128+0x1e8>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <ult128+0xd6>
; OBJ-NEXT: 77 00 12 01  jmp {{[0-7]+}} <ult128+0x1e8>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 24 82        bhi {{[0-7]+}} <ult128+0x13a>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 70 87        bcs {{[0-7]+}} <ult128+0x1de>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 82        bhi {{[0-7]+}} <ult128+0x13a>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 64 87        bcs {{[0-7]+}} <ult128+0x1de>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 82        bhi {{[0-7]+}} <ult128+0x13a>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 58 87        bcs {{[0-7]+}} <ult128+0x1de>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 52 87        bcs {{[0-7]+}} <ult128+0x1de>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 24 82        bhi {{[0-7]+}} <ult128+0x19e>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 39 87        bcs {{[0-7]+}} <ult128+0x1d4>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 18 82        bhi {{[0-7]+}} <ult128+0x19e>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2d 87        bcs {{[0-7]+}} <ult128+0x1d4>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 82        bhi {{[0-7]+}} <ult128+0x19e>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 21 87        bcs {{[0-7]+}} <ult128+0x1d4>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1b 87        bcs {{[0-7]+}} <ult128+0x1d4>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0a 02        bne {{[0-7]+}} <ult128+0x1ca>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 35 01 00  bit #1, R0
; OBJ-NEXT: 1c 02        bne {{[0-7]+}} <ult128+0x200>
; OBJ-NEXT: 15 01        br {{[0-7]+}} <ult128+0x1f4>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f5 01        br {{[0-7]+}} <ult128+0x1be>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: e4 01        br {{[0-7]+}} <ult128+0x1a6>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: ad 01        br {{[0-7]+}} <ult128+0x142>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 77 00 ea fe  jmp {{[0-7]+}} <ult128+0xde>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 32 00  add #62, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 32 00  add #62, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ult128(i128 %a, i128 %b) nounwind {
  %c = icmp ult i128 %a, %b
  br i1 %c, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: slt128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #62, SP
; CHECK-NEXT:    mov 124(SP), R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB14_2
; CHECK-NEXT:       ; %bb.33:
; CHECK-NEXT:    jmp .LBB14_30
; CHECK-NEXT: .LBB14_2:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB14_3
; CHECK-NEXT:       ; %bb.35:
; CHECK-NEXT:    jmp .LBB14_30
; CHECK-NEXT: .LBB14_3:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB14_4
; CHECK-NEXT:       ; %bb.37:
; CHECK-NEXT:    jmp .LBB14_30
; CHECK-NEXT: .LBB14_4:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB14_5
; CHECK-NEXT:       ; %bb.39:
; CHECK-NEXT:    jmp .LBB14_30
; CHECK-NEXT: .LBB14_5:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_6:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB14_29
; CHECK-NEXT:       ; %bb.8:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB14_14
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_29
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_14
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_29
; CHECK-NEXT:       ; %bb.12:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_14
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_29
; CHECK-NEXT: .LBB14_14:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_15:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.16:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_28
; CHECK-NEXT:       ; %bb.17:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_23
; CHECK-NEXT:       ; %bb.18:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_28
; CHECK-NEXT:       ; %bb.19:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_23
; CHECK-NEXT:       ; %bb.20:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_28
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB14_23
; CHECK-NEXT:       ; %bb.22:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB14_28
; CHECK-NEXT: .LBB14_23:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_24:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB14_27
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_26:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #62, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB14_27:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_26
; CHECK-NEXT: .LBB14_28:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_24
; CHECK-NEXT: .LBB14_29:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_15
; CHECK-NEXT: .LBB14_30:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.31:
; CHECK-NEXT:    jmp .LBB14_6

; OPT-LABEL: slt128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov 72(SP), R4
; OPT-NEXT:    mov 70(SP), R0
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 66(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 64(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R2
; OPT-NEXT:    mov 50(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB14_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R5
; OPT-NEXT:    bne .LBB14_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 6(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R5
; OPT-NEXT:    bne .LBB14_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov 2(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R5
; OPT-NEXT:    beq .LBB14_24
; OPT-NEXT: .LBB14_4:
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    blt .LBB14_8
; OPT-NEXT: .LBB14_5:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    ble .LBB14_7
; OPT-NEXT: .LBB14_6:
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    br .LBB14_9
; OPT-NEXT: .LBB14_7:
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcc .LBB14_20
; OPT-NEXT: .LBB14_8:
; OPT-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB14_9:
; OPT-NEXT:    mov 62(SP), R2
; OPT-NEXT:    mov 60(SP), R5
; OPT-NEXT:    mov 56(SP), R1
; OPT-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov 36(SP), R3
; OPT-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R3
; OPT-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    bcc .LBB14_11
; OPT-NEXT: .LBB14_10:
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB14_12
; OPT-NEXT: .LBB14_11:
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    blos .LBB14_15
; OPT-NEXT: .LBB14_12:
; OPT-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB14_14
; OPT-NEXT:       ; %bb.13:
; OPT-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB14_14:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB14_15:
; OPT-NEXT:    cmp R4, R5
; OPT-NEXT:    bcs .LBB14_10
; OPT-NEXT:       ; %bb.16:
; OPT-NEXT:    cmp R4, R5
; OPT-NEXT:    bhi .LBB14_12
; OPT-NEXT:       ; %bb.17:
; OPT-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB14_10
; OPT-NEXT:       ; %bb.18:
; OPT-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bhi .LBB14_12
; OPT-NEXT:       ; %bb.19:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB14_10
; OPT-NEXT:    br .LBB14_12
; OPT-NEXT: .LBB14_20:
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bhi .LBB14_6
; OPT-NEXT:       ; %bb.21:
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcs .LBB14_8
; OPT-NEXT:       ; %bb.22:
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bhi .LBB14_6
; OPT-NEXT:       ; %bb.23:
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bcc .LBB14_6
; OPT-NEXT:    br .LBB14_8
; OPT-NEXT: .LBB14_24:
; OPT-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bge .LBB14_5
; OPT-NEXT:    br .LBB14_8

; OBJ-LABEL: {{[0-9a-f]+}} <slt128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 32 00  sub #62, SP
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <slt128+0xa6>
; OBJ-NEXT: 77 00 42 01  jmp {{[0-7]+}} <slt128+0x1e8>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <slt128+0xb6>
; OBJ-NEXT: 77 00 32 01  jmp {{[0-7]+}} <slt128+0x1e8>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <slt128+0xc6>
; OBJ-NEXT: 77 00 22 01  jmp {{[0-7]+}} <slt128+0x1e8>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <slt128+0xd6>
; OBJ-NEXT: 77 00 12 01  jmp {{[0-7]+}} <slt128+0x1e8>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 76 05        blt {{[0-7]+}} <slt128+0x1de>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 06        bgt {{[0-7]+}} <slt128+0x13a>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 6a 87        bcs {{[0-7]+}} <slt128+0x1de>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <slt128+0x13a>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 5e 87        bcs {{[0-7]+}} <slt128+0x1de>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <slt128+0x13a>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 52 87        bcs {{[0-7]+}} <slt128+0x1de>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 3f 87        bcs {{[0-7]+}} <slt128+0x1d4>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <slt128+0x19e>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 33 87        bcs {{[0-7]+}} <slt128+0x1d4>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <slt128+0x19e>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 27 87        bcs {{[0-7]+}} <slt128+0x1d4>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <slt128+0x19e>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1b 87        bcs {{[0-7]+}} <slt128+0x1d4>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0a 02        bne {{[0-7]+}} <slt128+0x1ca>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 32 00  add #62, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f5 01        br {{[0-7]+}} <slt128+0x1be>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: e4 01        br {{[0-7]+}} <slt128+0x1a6>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: ad 01        br {{[0-7]+}} <slt128+0x142>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 77 00 ea fe  jmp {{[0-7]+}} <slt128+0xde>
define i16 @slt128(i128 %a, i128 %b) nounwind {
  %c = icmp slt i128 %a, %b
  %r = zext i1 %c to i16
  ret i16 %r
}

; CHECK-LABEL: sel128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #102, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 146(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 142(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 134(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 132(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 126(SP), R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 124(SP), R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 150(SP), R0
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bge .LBB15_1
; CHECK-NEXT:       ; %bb.29:
; CHECK-NEXT:    jmp .LBB15_24
; CHECK-NEXT: .LBB15_1:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_2:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bge .LBB15_3
; CHECK-NEXT:       ; %bb.31:
; CHECK-NEXT:    jmp .LBB15_23
; CHECK-NEXT: .LBB15_3:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_4:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_22
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_6:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_21
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_8:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_20
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_10:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_19
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_12:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_18
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_14:
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB15_17
; CHECK-NEXT:       ; %bb.15:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_16:
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #102, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_17:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_16
; CHECK-NEXT: .LBB15_18:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_14
; CHECK-NEXT: .LBB15_19:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_12
; CHECK-NEXT: .LBB15_20:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_10
; CHECK-NEXT: .LBB15_21:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_8
; CHECK-NEXT: .LBB15_22:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_6
; CHECK-NEXT: .LBB15_23:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    jmp .LBB15_4
; CHECK-NEXT: .LBB15_24:
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.27:
; CHECK-NEXT:    jmp .LBB15_2

; OPT-LABEL: sel128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov 54(SP), R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_9
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #30, R1
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_10
; OPT-NEXT: .LBB15_2:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #34, R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_11
; OPT-NEXT: .LBB15_3:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #36, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_12
; OPT-NEXT: .LBB15_4:
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    add #40, R5
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_13
; OPT-NEXT: .LBB15_5:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #42, R1
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_14
; OPT-NEXT: .LBB15_6:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    add #44, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_15
; OPT-NEXT: .LBB15_7:
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    add #46, R4
; OPT-NEXT:    tst R3
; OPT-NEXT:    blt .LBB15_16
; OPT-NEXT: .LBB15_8:
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    add #52, R3
; OPT-NEXT:    br .LBB15_17
; OPT-NEXT: .LBB15_9:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #50, R1
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_2
; OPT-NEXT: .LBB15_10:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #14, R1
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_3
; OPT-NEXT: .LBB15_11:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #16, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_4
; OPT-NEXT: .LBB15_12:
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    add #20, R5
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_5
; OPT-NEXT: .LBB15_13:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #22, R1
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_6
; OPT-NEXT: .LBB15_14:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    add #24, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_7
; OPT-NEXT: .LBB15_15:
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    add #26, R4
; OPT-NEXT:    tst R3
; OPT-NEXT:    bge .LBB15_8
; OPT-NEXT: .LBB15_16:
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    add #32, R3
; OPT-NEXT: .LBB15_17:
; OPT-NEXT:    mov @R3, R3
; OPT-NEXT:    mov R3, 16(R0)
; OPT-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    mov @R3, R3
; OPT-NEXT:    mov R3, 14(R0)
; OPT-NEXT:    mov @R4, R3
; OPT-NEXT:    mov R3, 12(R0)
; OPT-NEXT:    mov @R2, R2
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov @R5, R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sel128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 42 00  sub #102, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 66 00  mov 146(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 64 00  mov 144(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 62 00  mov 142(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 80 1d 68 00  mov 150(SP), R0
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 76 10 40 00  mov R1, 100(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 04        bge {{[0-7]+}} <sel128+0x9e>
; OBJ-NEXT: 77 00 48 01  jmp {{[0-7]+}} <sel128+0x1e6>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 04        bge {{[0-7]+}} <sel128+0xba>
; OBJ-NEXT: 77 00 20 01  jmp {{[0-7]+}} <sel128+0x1da>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 7f 05        blt {{[0-7]+}} <sel128+0x1d0>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 6e 05        blt {{[0-7]+}} <sel128+0x1c6>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 5d 05        blt {{[0-7]+}} <sel128+0x1bc>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 4c 05        blt {{[0-7]+}} <sel128+0x1b2>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 3b 05        blt {{[0-7]+}} <sel128+0x1a8>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 2a 05        blt {{[0-7]+}} <sel128+0x19e>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: 85 1d 0a 00  mov 12(SP), R5
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 42 00  add #102, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: d5 01        br {{[0-7]+}} <sel128+0x152>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c4 01        br {{[0-7]+}} <sel128+0x13a>
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: b3 01        br {{[0-7]+}} <sel128+0x122>
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: a2 01        br {{[0-7]+}} <sel128+0x10a>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 91 01        br {{[0-7]+}} <sel128+0xf2>
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 01        br {{[0-7]+}} <sel128+0xda>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 77 00 dc fe  jmp {{[0-7]+}} <sel128+0xc2>
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 77 00 b4 fe  jmp {{[0-7]+}} <sel128+0xa6>
define i128 @sel128(i128 %a, i128 %b, i16 %x) nounwind {
  %c = icmp slt i16 %x, 0
  %r = select i1 %c, i128 %a, i128 %b
  ret i128 %r
}

; --- память ----------------------------------------------------------------------------

; CHECK-LABEL: ld128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov @R1, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 2(R1), R2
; CHECK-NEXT:    mov 4(R1), R3
; CHECK-NEXT:    mov 6(R1), R4
; CHECK-NEXT:    mov 10(R1), R5
; CHECK-NEXT:    mov 12(R1), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(R1), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(R1), R1
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: ld128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov 16(R1), R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov 14(R1), R2
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov 12(R1), R2
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 10(R1), R2
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov 6(R1), R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov 4(R1), R2
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov 2(R1), R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ld128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 40 12        mov @R1, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 42 1c 02 00  mov 2(R1), R2
; OBJ-NEXT: 43 1c 04 00  mov 4(R1), R3
; OBJ-NEXT: 44 1c 06 00  mov 6(R1), R4
; OBJ-NEXT: 45 1c 08 00  mov 10(R1), R5
; OBJ-NEXT: 40 1c 0a 00  mov 12(R1), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 40 1c 0c 00  mov 14(R1), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 41 1c 0e 00  mov 16(R1), R1
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @ld128(ptr %p) nounwind {
  %r = load i128, ptr %p, align 2
  ret i128 %r
}

; CHECK-LABEL: st128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R1
; CHECK-NEXT:    mov 40(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R5
; CHECK-NEXT:    mov 32(SP), R4
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: st128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <st128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 85 1d 1c 00  mov 34(SP), R5
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define void @st128(ptr %p, i128 %v) nounwind {
  store i128 %v, ptr %p, align 2
  ret void
}

; CHECK-LABEL: st128c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #0, 10(R0)
; CHECK-NEXT:    mov #443, 6(R0)
; CHECK-NEXT:    mov #42547, 4(R0)
; CHECK-NEXT:    mov #-73125, 2(R0)
; CHECK-NEXT:    mov #-31021, @R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: st128c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #0, 10(R0)
; OPT-NEXT:    mov #443, 6(R0)
; OPT-NEXT:    mov #42547, 4(R0)
; OPT-NEXT:    mov #-73125, 2(R0)
; OPT-NEXT:    mov #-31021, @R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <st128c>:
; OBJ: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 00 00 08 00 mov #0, 10(R0)
; OBJ-NEXT: f0 15 23 01 06 00 mov #443, 6(R0)
; OBJ-NEXT: f0 15 67 45 04 00 mov #42547, 4(R0)
; OBJ-NEXT: f0 15 ab 89 02 00 mov #104653, 2(R0)
; OBJ-NEXT: c8 15 ef cd  mov #146757, @R0
; OBJ-NEXT: 87 00        rts PC
define void @st128c(ptr %p) nounwind {
  store i128 81985529216486895, ptr %p, align 2
  ret void
}

; CHECK-LABEL: gl128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov @#g128, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#g128+2, R2
; CHECK-NEXT:    mov @#g128+4, R3
; CHECK-NEXT:    mov @#g128+6, R4
; CHECK-NEXT:    mov @#g128+10, R5
; CHECK-NEXT:    mov @#g128+12, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#g128+14, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov @#g128+16, R1
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: gl128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @#g128+16, R1
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov @#g128+14, R1
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov @#g128+12, R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov @#g128+10, R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov @#g128+6, R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov @#g128+4, R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov @#g128+2, R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov @#g128, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <gl128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: c1 17 00 00  mov @#0, R1
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c2 17 00 00  mov @#0, R2
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0x2
; OBJ-NEXT: c3 17 00 00  mov @#0, R3
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0x4
; OBJ-NEXT: c4 17 00 00  mov @#0, R4
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0x6
; OBJ-NEXT: c5 17 00 00  mov @#0, R5
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0x8
; OBJ-NEXT: c1 17 00 00  mov @#0, R1
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0xa
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c1 17 00 00  mov @#0, R1
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0xc
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c1 17 00 00  mov @#0, R1
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g128+0xe
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @gl128() nounwind {
  %r = load i128, ptr @g128, align 2
  ret i128 %r
}

; --- преобразования --------------------------------------------------------------------

; CHECK-LABEL: trunc128_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: trunc128_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <trunc128_64>:
; OBJ: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 87 00        rts PC
define i64 @trunc128_64(i128 %a) nounwind {
  %r = trunc i128 %a to i64
  ret i64 %r
}

; CHECK-LABEL: trunc128_16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: trunc128_16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <trunc128_16>:
; OBJ: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 87 00        rts PC
define i16 @trunc128_16(i128 %a) nounwind {
  %r = trunc i128 %a to i16
  ret i16 %r
}

; CHECK-LABEL: zext64_128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov 12(SP), R4
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #0, 10(R0)
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: zext64_128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #0, 10(R0)
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <zext64_128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 00 00 08 00 mov #0, 10(R0)
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @zext64_128(i64 %a) nounwind {
  %r = zext i64 %a to i128
  ret i128 %r
}

; CHECK-LABEL: sext64_128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov 14(SP), R4
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    tst R4
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    mov R5, 16(R0)
; CHECK-NEXT:    mov R5, 14(R0)
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext64_128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext64_128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 84 1d 0c 00  mov 14(SP), R4
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: c4 0b        tst R4
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 70 11 0e 00  mov R5, 16(R0)
; OBJ-NEXT: 70 11 0c 00  mov R5, 14(R0)
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @sext64_128(i64 %a) nounwind {
  %r = sext i64 %a to i128
  ret i128 %r
}

; CHECK-LABEL: zext16_128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #0, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    mov #0, 2(R0)
; CHECK-NEXT:    rts PC

; OPT-LABEL: zext16_128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #0, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, 2(R0)
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <zext16_128>:
; OBJ: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 00 00 08 00 mov #0, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f0 15 00 00 02 00 mov #0, 2(R0)
; OBJ-NEXT: 87 00        rts PC
define i128 @zext16_128(i16 %a) nounwind {
  %r = zext i16 %a to i128
  ret i128 %r
}

; --- константа, вызов, флаг переполнения, указатель (симулятор: кроме call128/ptr128) --

; CHECK-LABEL: const128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #0, 10(R0)
; CHECK-NEXT:    mov #443, 6(R0)
; CHECK-NEXT:    mov #42547, 4(R0)
; CHECK-NEXT:    mov #-73125, 2(R0)
; CHECK-NEXT:    mov #-31021, @R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: const128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #0, 10(R0)
; OPT-NEXT:    mov #443, 6(R0)
; OPT-NEXT:    mov #42547, 4(R0)
; OPT-NEXT:    mov #-73125, 2(R0)
; OPT-NEXT:    mov #-31021, @R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <const128>:
; OBJ: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 00 00 08 00 mov #0, 10(R0)
; OBJ-NEXT: f0 15 23 01 06 00 mov #443, 6(R0)
; OBJ-NEXT: f0 15 67 45 04 00 mov #42547, 4(R0)
; OBJ-NEXT: f0 15 ab 89 02 00 mov #104653, 2(R0)
; OBJ-NEXT: c8 15 ef cd  mov #146757, @R0
; OBJ-NEXT: 87 00        rts PC
define i128 @const128() nounwind {
  ret i128 81985529216486895
}

declare i128 @ext128(i128, i128)

; CHECK-LABEL: call128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #76, SP
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R1
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R5
; CHECK-NEXT:    mov 112(SP), R4
; CHECK-NEXT:    mov 110(SP), R3
; CHECK-NEXT:    mov 106(SP), R2
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 36(R0)
; CHECK-NEXT:    mov #0, 34(R0)
; CHECK-NEXT:    mov #0, 32(R0)
; CHECK-NEXT:    mov #0, 30(R0)
; CHECK-NEXT:    mov #443, 26(R0)
; CHECK-NEXT:    mov #42547, 24(R0)
; CHECK-NEXT:    mov #-73125, 22(R0)
; CHECK-NEXT:    mov #-31021, 20(R0)
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    add #56, R0
; CHECK-NEXT:    jsr PC, ext128
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1
; CHECK-NEXT:    mov R1, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R2
; CHECK-NEXT:    mov 62(SP), R3
; CHECK-NEXT:    mov 64(SP), R4
; CHECK-NEXT:    mov 66(SP), R5
; CHECK-NEXT:    mov 70(SP), R1
; CHECK-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R1
; CHECK-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R1
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #76, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: call128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #66, SP
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 112(SP), R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov 110(SP), R2
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov 106(SP), R2
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 104(SP), R2
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov 102(SP), R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov 100(SP), R2
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov 76(SP), R2
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 74(SP), R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov #0, 36(R0)
; OPT-NEXT:    mov #0, 34(R0)
; OPT-NEXT:    mov #0, 32(R0)
; OPT-NEXT:    mov #0, 30(R0)
; OPT-NEXT:    mov #443, 26(R0)
; OPT-NEXT:    mov #42547, 24(R0)
; OPT-NEXT:    mov #-73125, 22(R0)
; OPT-NEXT:    mov #-31021, 20(R0)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #46, R0
; OPT-NEXT:    jsr PC, ext128
; OPT-NEXT:    mov 50(SP), R0
; OPT-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R0
; OPT-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R0
; OPT-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R4
; OPT-NEXT:    mov 60(SP), R5
; OPT-NEXT:    mov 56(SP), R2
; OPT-NEXT:    mov 64(SP), R0
; OPT-NEXT:    mov 62(SP), R3
; OPT-NEXT:    mov R3, 14(R1)
; OPT-NEXT:    mov R0, 16(R1)
; OPT-NEXT:    mov R2, 10(R1)
; OPT-NEXT:    mov R5, 12(R1)
; OPT-NEXT:    mov R4, 4(R1)
; OPT-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 6(R1)
; OPT-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, @R1
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 2(R1)
; OPT-NEXT:    add #66, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <call128>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 3e 00  sub #76, SP
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 81 1d 52 00  mov 122(SP), R1
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 85 1d 4c 00  mov 114(SP), R5
; OBJ-NEXT: 84 1d 4a 00  mov 112(SP), R4
; OBJ-NEXT: 83 1d 48 00  mov 110(SP), R3
; OBJ-NEXT: 82 1d 46 00  mov 106(SP), R2
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 1e 00 mov #0, 36(R0)
; OBJ-NEXT: f0 15 00 00 1c 00 mov #0, 34(R0)
; OBJ-NEXT: f0 15 00 00 1a 00 mov #0, 32(R0)
; OBJ-NEXT: f0 15 00 00 18 00 mov #0, 30(R0)
; OBJ-NEXT: f0 15 23 01 16 00 mov #443, 26(R0)
; OBJ-NEXT: f0 15 67 45 14 00 mov #42547, 24(R0)
; OBJ-NEXT: f0 15 ab 89 12 00 mov #104653, 22(R0)
; OBJ-NEXT: f0 15 ef cd 10 00 mov #146757, 20(R0)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: c0 65 2e 00  add #56, R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 ext128
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 76 10 2c 00  mov R1, 54(SP)
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 83 1d 32 00  mov 62(SP), R3
; OBJ-NEXT: 84 1d 34 00  mov 64(SP), R4
; OBJ-NEXT: 85 1d 36 00  mov 66(SP), R5
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 76 10 28 00  mov R1, 50(SP)
; OBJ-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: c6 65 3e 00  add #76, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i128 @call128(i128 %a) nounwind {
  %r = call i128 @ext128(i128 %a, i128 81985529216486895)
  ret i128 %r
}

declare { i128, i1 } @llvm.sadd.with.overflow.i128(i128, i128)

; CHECK-LABEL: saddov128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #64, SP
; CHECK-NEXT:    mov 136(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 134(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 132(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R1
; CHECK-NEXT:    mov 126(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 124(SP), R3
; CHECK-NEXT:    mov 122(SP), R5
; CHECK-NEXT:    mov 120(SP), R2
; CHECK-NEXT:    mov 116(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R4
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R4
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    mov 36(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB27_13
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB27_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB27_13
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB27_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB27_13
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB27_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB27_13
; CHECK-NEXT: .LBB27_8:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_9:
; CHECK-NEXT:    mov 34(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 60(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R5
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R4
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    xor R3, R1
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bit R0, R1
; CHECK-NEXT:    blt .LBB27_12
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_11:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #64, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB27_12:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB27_11
; CHECK-NEXT: .LBB27_13:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB27_9

; OPT-LABEL: saddov128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 56(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov 50(SP), R2
; OPT-NEXT:    mov 36(SP), R4
; OPT-NEXT:    mov 34(SP), R3
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R5, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R3
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bcc .LBB27_2
; OPT-NEXT: .LBB27_1:
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB27_4
; OPT-NEXT: .LBB27_2:
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    blos .LBB27_7
; OPT-NEXT: .LBB27_3:
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT: .LBB27_4:
; OPT-NEXT:    mov 66(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 64(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 62(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 60(SP), R4
; OPT-NEXT:    mov 46(SP), R3
; OPT-NEXT:    mov 44(SP), R5
; OPT-NEXT:    mov 42(SP), R0
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R3, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    xor R3, R4
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    xor R0, R3
; OPT-NEXT:    com R3
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    bit R3, R4
; OPT-NEXT:    blt .LBB27_6
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT: .LBB27_6:
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB27_7:
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R3
; OPT-NEXT:    bcs .LBB27_1
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R3
; OPT-NEXT:    bhi .LBB27_3
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bcs .LBB27_1
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bhi .LBB27_3
; OPT-NEXT:       ; %bb.11:
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB27_1
; OPT-NEXT:    br .LBB27_3

; OBJ-LABEL: {{[0-9a-f]+}} <saddov128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 34 00  sub #64, SP
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 81 1d 58 00  mov 130(SP), R1
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 83 1d 54 00  mov 124(SP), R3
; OBJ-NEXT: 85 1d 52 00  mov 122(SP), R5
; OBJ-NEXT: 82 1d 50 00  mov 120(SP), R2
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 84 1d 4c 00  mov 114(SP), R4
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 04 60        add R0, R4
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 11 1a 00  mov R4, 32(SP)
; OBJ-NEXT: 84 1d 1c 00  mov 34(SP), R4
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 2a 00  mov R4, 52(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 2c 00  mov R2, 54(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 5b 87        bcs {{[0-7]+}} <saddov128+0x1d8>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <saddov128+0x16a>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 4f 87        bcs {{[0-7]+}} <saddov128+0x1d8>
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <saddov128+0x16a>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 43 87        bcs {{[0-7]+}} <saddov128+0x1d8>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <saddov128+0x16a>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 37 87        bcs {{[0-7]+}} <saddov128+0x1d8>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJ-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 12 00  mov 22(SP), R5
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 45 60        add R1, R5
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 44 60        add R1, R4
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 43 60        add R1, R3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 78        xor R3, R1
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 01 30        bit R0, R1
; OBJ-NEXT: 0e 05        blt {{[0-7]+}} <saddov128+0x1ce>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 34 00  add #64, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <saddov128+0x1ba>
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c8 01        br {{[0-7]+}} <saddov128+0x172>
define i16 @saddov128(i128 %a, i128 %b) nounwind {
  %r = call { i128, i1 } @llvm.sadd.with.overflow.i128(i128 %a, i128 %b)
  %f = extractvalue { i128, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

declare { i128, i1 } @llvm.uadd.with.overflow.i128(i128, i128)

; CHECK-LABEL: uaddov128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #112, SP
; CHECK-NEXT:    mov 164(SP), R4
; CHECK-NEXT:    mov 162(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 160(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 156(SP), R1
; CHECK-NEXT:    mov 154(SP), R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 152(SP), R3
; CHECK-NEXT:    mov 150(SP), R5
; CHECK-NEXT:    mov 146(SP), R2
; CHECK-NEXT:    mov 144(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 142(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 134(SP), R0
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 132(SP), R0
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 126(SP), R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    mov 64(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 72(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 104(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB28_2
; CHECK-NEXT:       ; %bb.33:
; CHECK-NEXT:    jmp .LBB28_30
; CHECK-NEXT: .LBB28_2:
; CHECK-NEXT:    mov 104(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB28_4
; CHECK-NEXT:       ; %bb.35:
; CHECK-NEXT:    jmp .LBB28_30
; CHECK-NEXT: .LBB28_4:
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB28_6
; CHECK-NEXT:       ; %bb.37:
; CHECK-NEXT:    jmp .LBB28_30
; CHECK-NEXT: .LBB28_6:
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 70(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB28_8
; CHECK-NEXT:       ; %bb.39:
; CHECK-NEXT:    jmp .LBB28_30
; CHECK-NEXT: .LBB28_8:
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB28_9:
; CHECK-NEXT:    mov 106(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R3
; CHECK-NEXT:    mov R3, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R2
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB28_29
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB28_29
; CHECK-NEXT:       ; %bb.12:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB28_29
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB28_29
; CHECK-NEXT:       ; %bb.14:
; CHECK-NEXT:    mov 110(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB28_15:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.16:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB28_28
; CHECK-NEXT:       ; %bb.17:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_23
; CHECK-NEXT:       ; %bb.18:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB28_28
; CHECK-NEXT:       ; %bb.19:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_23
; CHECK-NEXT:       ; %bb.20:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB28_28
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB28_23
; CHECK-NEXT:       ; %bb.22:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB28_28
; CHECK-NEXT: .LBB28_23:
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB28_24:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB28_27
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB28_26:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #112, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB28_27:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB28_26
; CHECK-NEXT: .LBB28_28:
; CHECK-NEXT:    mov 110(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB28_24
; CHECK-NEXT: .LBB28_29:
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB28_15
; CHECK-NEXT: .LBB28_30:
; CHECK-NEXT:    mov 110(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.31:
; CHECK-NEXT:    jmp .LBB28_9

; OPT-LABEL: uaddov128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #24, SP
; OPT-NEXT:    mov 66(SP), R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 64(SP), R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 62(SP), R1
; OPT-NEXT:    mov 60(SP), R2
; OPT-NEXT:    mov 46(SP), R3
; OPT-NEXT:    mov 44(SP), R0
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R5, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    bcc .LBB28_2
; OPT-NEXT: .LBB28_1:
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    br .LBB28_4
; OPT-NEXT: .LBB28_2:
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    blos .LBB28_15
; OPT-NEXT: .LBB28_3:
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB28_4:
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 76(SP), R0
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 74(SP), R0
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 72(SP), R0
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 70(SP), R3
; OPT-NEXT:    mov 56(SP), R4
; OPT-NEXT:    mov 54(SP), R2
; OPT-NEXT:    mov 52(SP), R5
; OPT-NEXT:    mov 50(SP), R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    mov R5, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R4, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R1, R4
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bne .LBB28_8
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bne .LBB28_8
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bne .LBB28_8
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    beq .LBB28_24
; OPT-NEXT: .LBB28_8:
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcs .LBB28_11
; OPT-NEXT: .LBB28_9:
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bhi .LBB28_12
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcc .LBB28_20
; OPT-NEXT: .LBB28_11:
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB28_12:
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB28_14
; OPT-NEXT:       ; %bb.13:
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB28_14:
; OPT-NEXT:    add #24, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB28_15:
; OPT-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB28_1
; OPT-NEXT:       ; %bb.16:
; OPT-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bhi .LBB28_3
; OPT-NEXT:       ; %bb.17:
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcc .LBB28_18
; OPT-NEXT:       ; %bb.27:
; OPT-NEXT:    jmp .LBB28_1
; OPT-NEXT: .LBB28_18:
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    blos .LBB28_19
; OPT-NEXT:       ; %bb.29:
; OPT-NEXT:    jmp .LBB28_3
; OPT-NEXT: .LBB28_19:
; OPT-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    bcc .LBB28_25
; OPT-NEXT:       ; %bb.31:
; OPT-NEXT:    jmp .LBB28_1
; OPT-NEXT: .LBB28_25:
; OPT-NEXT:    jmp .LBB28_3
; OPT-NEXT: .LBB28_20:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bhi .LBB28_12
; OPT-NEXT:       ; %bb.21:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bcs .LBB28_11
; OPT-NEXT:       ; %bb.22:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R0
; OPT-NEXT:    bhi .LBB28_12
; OPT-NEXT:       ; %bb.23:
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcs .LBB28_11
; OPT-NEXT:    br .LBB28_12
; OPT-NEXT: .LBB28_24:
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    cmp R4, R1
; OPT-NEXT:    bcc .LBB28_9
; OPT-NEXT:    br .LBB28_11

; OBJ-LABEL: {{[0-9a-f]+}} <uaddov128>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 4a 00  sub #112, SP
; OBJ-NEXT: 84 1d 74 00  mov 164(SP), R4
; OBJ-NEXT: 80 1d 72 00  mov 162(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 80 1d 70 00  mov 160(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 81 1d 6e 00  mov 156(SP), R1
; OBJ-NEXT: 80 1d 6c 00  mov 154(SP), R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 83 1d 6a 00  mov 152(SP), R3
; OBJ-NEXT: 85 1d 68 00  mov 150(SP), R5
; OBJ-NEXT: 82 1d 66 00  mov 146(SP), R2
; OBJ-NEXT: 80 1d 64 00  mov 144(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 62 00  mov 142(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 84 1d 34 00  mov 64(SP), R4
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 3a 00  mov 72(SP), R2
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 40 00  mov R4, 100(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 42 00  mov R2, 102(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <uaddov128+0x136>
; OBJ-NEXT: 77 00 82 01  jmp {{[0-7]+}} <uaddov128+0x2b8>
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 24 82        bhi {{[0-7]+}} <uaddov128+0x18a>
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <uaddov128+0x152>
; OBJ-NEXT: 77 00 66 01  jmp {{[0-7]+}} <uaddov128+0x2b8>
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 16 82        bhi {{[0-7]+}} <uaddov128+0x18a>
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <uaddov128+0x16e>
; OBJ-NEXT: 77 00 4a 01  jmp {{[0-7]+}} <uaddov128+0x2b8>
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 08 82        bhi {{[0-7]+}} <uaddov128+0x18a>
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <uaddov128+0x18a>
; OBJ-NEXT: 77 00 2e 01  jmp {{[0-7]+}} <uaddov128+0x2b8>
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJ-NEXT: 85 1d 14 00  mov 24(SP), R5
; OBJ-NEXT: 76 11 0a 00  mov R5, 12(SP)
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 0c 00  mov R4, 14(SP)
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 43 60        add R1, R3
; OBJ-NEXT: f6 10 0e 00  mov R3, 16(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 60        add R1, R2
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 68 02        bne {{[0-7]+}} <uaddov128+0x2ae>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 62 02        bne {{[0-7]+}} <uaddov128+0x2ae>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 5c 02        bne {{[0-7]+}} <uaddov128+0x2ae>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 56 02        bne {{[0-7]+}} <uaddov128+0x2ae>
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 43 87        bcs {{[0-7]+}} <uaddov128+0x2a4>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1e 82        bhi {{[0-7]+}} <uaddov128+0x266>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 37 87        bcs {{[0-7]+}} <uaddov128+0x2a4>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <uaddov128+0x266>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2b 87        bcs {{[0-7]+}} <uaddov128+0x2a4>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <uaddov128+0x266>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1f 87        bcs {{[0-7]+}} <uaddov128+0x2a4>
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 02        bne {{[0-7]+}} <uaddov128+0x29a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 4a 00  add #112, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <uaddov128+0x286>
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: e0 01        br {{[0-7]+}} <uaddov128+0x26e>
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: a9 01        br {{[0-7]+}} <uaddov128+0x20a>
; OBJ-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 77 00 ce fe  jmp {{[0-7]+}} <uaddov128+0x192>
define i16 @uaddov128(i128 %a, i128 %b) nounwind {
  %r = call { i128, i1 } @llvm.uadd.with.overflow.i128(i128 %a, i128 %b)
  %f = extractvalue { i128, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: ptr128:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #0, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    mov #0, 2(R0)
; CHECK-NEXT:    rts PC

; OPT-LABEL: ptr128:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #0, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, 2(R0)
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ptr128>:
; OBJ: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 00 00 08 00 mov #0, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f0 15 00 00 02 00 mov #0, 2(R0)
; OBJ-NEXT: 87 00        rts PC
define i128 @ptr128(ptr %p) nounwind {
  %q = ptrtoint ptr %p to i128
  ret i128 %q
}
