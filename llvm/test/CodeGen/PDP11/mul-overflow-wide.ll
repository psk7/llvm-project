; УМНОЖЕНИЕ С ПЕРЕПОЛНЕНИЕМ i32/i64 (llvm.{s,u}mul.with.overflow; шаг E3.14,
; финализация E3). До E3.14 -- честный отказ «будет реализован на этапе
; E3.14» (unsupported.ll). Теперь, на любом CPU:
;   * i32 -- произведение удвоенной ширины libcall'ом __muldi3 расширенных
;     операндов (знаково для smul -- «tst; sxt» старших слов, нулями для
;     umul), результат R0..R3; флаг переполнения -- старшая половина против
;     нуля (umul) либо против расширения знака младшей половины (smul:
;     «tst; sxt» слова lo; одно сравнение i32 -- цепочка E3.4/E3.5).
;     Generic-раскладка знакового (forceExpandWideMUL) делает то же, но
;     предполагает легальные половины удвоенного типа (на 16-битной цели --
;     assert легализатора);
;   * i64 -- generic-раскладка типовой легализации: знаковое -- «школьное»
;     разложение из вызовов __muldi3, беззнаковое -- перекрёстные
;     произведения половин (UMULO i32 -- та же замена): по три вызова.
;
; Что закреплено (CHECK -O0 / OPT -O2, оба пайплайна): тело каждой функции;
; OBJ -- объект -O0 (байты, имена libcall'ов как релокации); эквивалентность
; по CPU: asm +eis и vm1g совпадает с asm CPU по умолчанию (код от features
; не зависит -- ни одной команды mul); двойная проверка синтаксиса: asm llc
; собирается нашим ассемблером, дизассемблер совпадает с прямым объектом.
; i16 при +mul -- mul-overflow.ll; i16 без +mul -- честный отказ (нет
; полного произведения 16x16 -- unsupported.ll).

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
; Эквивалентность по CPU: код от features не зависит (ни одной команды mul) --
; asm с +eis (-O0 и -O2) и с vm1g (-O2) совпадает с asm CPU по умолчанию.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.def0.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis0.s %s
; RUN: diff --strip-trailing-cr %t.def0.s %t.eis0.s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=asm -o %t.def2.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -filetype=asm -o %t.eis2.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.vm1g.s %s
; RUN: diff --strip-trailing-cr %t.def2.s %t.eis2.s
; RUN: diff --strip-trailing-cr %t.def2.s %t.vm1g.s

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

; --- i32, знаковое: значение / флаг / оба / ветвь / константа ---------------
; (произведение удвоенной ширины -- libcall __muldi3 расширенных операндов,
; флаг -- одно сравнение i32 старшей половины со знаком младшей).

declare { i32, i1 } @llvm.smul.with.overflow.i32(i32, i32)

; CHECK-LABEL: smul32_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 40(SP), R4
; CHECK-NEXT:    mov 36(SP), R3
; CHECK-NEXT:    mov 34(SP), R2
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    tst R4
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R5, 16(R0)
; CHECK-NEXT:    mov R5, 14(R0)
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: smul32_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 84 1d 20 00  mov 40(SP), R4
; OBJ-NEXT: 83 1d 1e 00  mov 36(SP), R3
; OBJ-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: c4 0b        tst R4
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 70 11 0e 00  mov R5, 16(R0)
; OBJ-NEXT: 70 11 0c 00  mov R5, 14(R0)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @smul32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.smul.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: smul32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #36, SP
; CHECK-NEXT:    mov 60(SP), R4
; CHECK-NEXT:    mov 56(SP), R3
; CHECK-NEXT:    mov 54(SP), R2
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    tst R4
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R5, 16(R0)
; CHECK-NEXT:    mov R5, 14(R0)
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB1_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB1_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_4:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #36, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_5:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_4

; OPT-LABEL: smul32_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R4
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bne .LBB1_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB1_3
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT: .LBB1_3:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 1e 00  sub #36, SP
; OBJ-NEXT: 84 1d 30 00  mov 60(SP), R4
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 82 1d 2c 00  mov 54(SP), R2
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: c4 0b        tst R4
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 70 11 0e 00  mov R5, 16(R0)
; OBJ-NEXT: 70 11 0c 00  mov R5, 14(R0)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: f6 10 16 00  mov R3, 26(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 14 02        bne {{[0-7]+}} <smul32_f+0xa2>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 02        bne {{[0-7]+}} <smul32_f+0xa2>
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 1e 00  add #36, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <smul32_f+0x8e>
define i16 @smul32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.smul.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: smul32_vf:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #42, SP
; CHECK-NEXT:    mov 62(SP), R4
; CHECK-NEXT:    mov 60(SP), R3
; CHECK-NEXT:    mov 56(SP), R2
; CHECK-NEXT:    mov 54(SP), R1
; CHECK-NEXT:    tst R4
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R5, 16(R0)
; CHECK-NEXT:    mov R5, 14(R0)
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB2_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB2_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_4:
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #42, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_5:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_4

; OPT-LABEL: smul32_vf:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #22, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R4
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R5
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bne .LBB2_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bne .LBB2_3
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R2, R5
; OPT-NEXT: .LBB2_3:
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #22, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul32_vf>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 22 00  sub #42, SP
; OBJ-NEXT: 84 1d 32 00  mov 62(SP), R4
; OBJ-NEXT: 83 1d 30 00  mov 60(SP), R3
; OBJ-NEXT: 82 1d 2e 00  mov 56(SP), R2
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: c4 0b        tst R4
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 70 11 0e 00  mov R5, 16(R0)
; OBJ-NEXT: 70 11 0c 00  mov R5, 14(R0)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: f6 10 1a 00  mov R3, 32(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1c 02        bne {{[0-7]+}} <smul32_vf+0xb8>
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 16 02        bne {{[0-7]+}} <smul32_vf+0xb8>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c6 65 22 00  add #42, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: e9 01        br {{[0-7]+}} <smul32_vf+0x94>
define i32 @smul32_vf(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.smul.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i32
  %s = add i32 %v, %z
  ret i32 %s
}

; CHECK-LABEL: smul32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov 52(SP), R4
; CHECK-NEXT:    mov 50(SP), R3
; CHECK-NEXT:    mov 46(SP), R2
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    tst R4
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R5, 16(R0)
; CHECK-NEXT:    mov R5, 14(R0)
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB3_3
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB3_3
; CHECK-NEXT:    br .LBB3_4
; CHECK-NEXT: .LBB3_3:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_4:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: smul32_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bne .LBB3_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    beq .LBB3_3
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB3_4
; OPT-NEXT: .LBB3_3:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB3_4:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 18 00  sub #30, SP
; OBJ-NEXT: 84 1d 2a 00  mov 52(SP), R4
; OBJ-NEXT: 83 1d 28 00  mov 50(SP), R3
; OBJ-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: c4 0b        tst R4
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 70 11 0e 00  mov R5, 16(R0)
; OBJ-NEXT: 70 11 0c 00  mov R5, 14(R0)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: f6 10 14 00  mov R3, 24(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 02        bne {{[0-7]+}} <smul32_b+0x78>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 02        bne {{[0-7]+}} <smul32_b+0x78>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <smul32_b+0x8c>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 18 00  add #30, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 18 00  add #30, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @smul32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.smul.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: smul32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #36, SP
; CHECK-NEXT:    mov 50(SP), R2
; CHECK-NEXT:    mov 46(SP), R1
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #7, 10(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB4_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB4_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_4:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #36, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_5:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB4_4

; OPT-LABEL: smul32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R4
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bne .LBB4_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB4_3
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT: .LBB4_3:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 1e 00  sub #36, SP
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 07 00 08 00 mov #7, 10(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: f6 10 16 00  mov R3, 26(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 12 02        bne {{[0-7]+}} <smul32_c+0x96>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0c 02        bne {{[0-7]+}} <smul32_c+0x96>
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 1e 00  add #36, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <smul32_c+0x86>
define i16 @smul32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.smul.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; --- i32, беззнаковое: та же связка, старшая половина против нуля --------------

declare { i32, i1 } @llvm.umul.with.overflow.i32(i32, i32)

; CHECK-LABEL: umul32_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 36(SP), R4
; CHECK-NEXT:    mov 34(SP), R3
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R1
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
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: umul32_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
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
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
define i32 @umul32_v(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

; CHECK-LABEL: umul32_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov 50(SP), R4
; CHECK-NEXT:    mov 46(SP), R3
; CHECK-NEXT:    mov 44(SP), R2
; CHECK-NEXT:    mov 42(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    bne .LBB6_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB6_2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_3:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_2

; OPT-LABEL: umul32_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    bis R2, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB6_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB6_3
; OPT-NEXT: .LBB6_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB6_3:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul32_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 18 00  sub #30, SP
; OBJ-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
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
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 0d 02        bne {{[0-7]+}} <umul32_f+0x7c>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 18 00  add #30, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f2 01        br {{[0-7]+}} <umul32_f+0x6a>
define i16 @umul32_f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: umul32_vf:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #34, SP
; CHECK-NEXT:    mov 52(SP), R4
; CHECK-NEXT:    mov 50(SP), R3
; CHECK-NEXT:    mov 46(SP), R2
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    bne .LBB7_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #34, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_3:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_2

; OPT-LABEL: umul32_vf:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 26(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    bis R2, R3
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB7_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    br .LBB7_3
; OPT-NEXT: .LBB7_2:
; OPT-NEXT:    mov R2, R3
; OPT-NEXT: .LBB7_3:
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul32_vf>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 1c 00  sub #34, SP
; OBJ-NEXT: 84 1d 2a 00  mov 52(SP), R4
; OBJ-NEXT: 83 1d 28 00  mov 50(SP), R3
; OBJ-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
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
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 15 02        bne {{[0-7]+}} <umul32_vf+0x92>
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c6 65 1c 00  add #34, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: ea 01        br {{[0-7]+}} <umul32_vf+0x70>
define i32 @umul32_vf(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i32
  %s = add i32 %v, %z
  ret i32 %s
}

; CHECK-LABEL: umul32_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 42(SP), R4
; CHECK-NEXT:    mov 40(SP), R3
; CHECK-NEXT:    mov 36(SP), R2
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    beq .LBB8_2
; CHECK-NEXT:    br .LBB8_1
; CHECK-NEXT: .LBB8_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: umul32_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 36(SP), R1
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    bis R2, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB8_2
; OPT-NEXT:       ; %bb.1:                                ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB8_3
; OPT-NEXT: .LBB8_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB8_3:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul32_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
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
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 0a 03        beq {{[0-7]+}} <umul32_b+0x66>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <umul32_b+0x54>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @umul32_b(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 %b)
  %f = extractvalue { i32, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: umul32_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov 42(SP), R2
; CHECK-NEXT:    mov 40(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #7, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    bne .LBB9_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_2:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_3:
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB9_2

; OPT-LABEL: umul32_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 32(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    bis R2, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB9_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB9_3
; OPT-NEXT: .LBB9_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB9_3:
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul32_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 18 00  sub #30, SP
; OBJ-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 07 00 08 00 mov #7, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 0c 02        bne {{[0-7]+}} <umul32_c+0x74>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 18 00  add #30, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <umul32_c+0x64>
define i16 @umul32_c(i32 %a) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 7)
  %f = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; --- i64, знаковое: generic-раскладка (школьное разложение из __muldi3) --------

declare { i64, i1 } @llvm.smul.with.overflow.i64(i64, i64)

; CHECK-LABEL: smul64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #52, SP
; CHECK-NEXT:    mov 76(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R4
; CHECK-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 70(SP), R3
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 66(SP), R2
; CHECK-NEXT:    mov 64(SP), R1
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R3, 12(R0)
; CHECK-NEXT:    mov R2, 10(R0)
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov R5, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov R0, 16(R4)
; CHECK-NEXT:    mov R0, 14(R4)
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(R4)
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(R4)
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(R4)
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, @R4
; CHECK-NEXT:    mov #0, 6(R4)
; CHECK-NEXT:    mov #0, 4(R4)
; CHECK-NEXT:    mov #0, R4
; CHECK-NEXT:    mov R4, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, R5
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R3, R4
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov R2, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #52, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: smul64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #32, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 52(SP), R4
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov 50(SP), R5
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 40(SP), R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 56(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 30(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #32, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 2a 00  sub #52, SP
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 84 1d 3a 00  mov 72(SP), R4
; OBJ-NEXT: 36 11 12 00  mov R4, 22(SP)
; OBJ-NEXT: 83 1d 38 00  mov 70(SP), R3
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: 82 1d 36 00  mov 66(SP), R2
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 85 1d 30 00  mov 60(SP), R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: f0 10 0a 00  mov R3, 12(R0)
; OBJ-NEXT: b0 10 08 00  mov R2, 10(R0)
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 48 11        mov R5, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 11 22 00  mov R4, 42(SP)
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 11 20 00  mov R4, 40(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 84 11        mov SP, R4
; OBJ-NEXT: 34 10 0e 00  mov R0, 16(R4)
; OBJ-NEXT: 34 10 0c 00  mov R0, 14(R4)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 34 10 0a 00  mov R0, 12(R4)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 34 10 08 00  mov R0, 10(R4)
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 34 10 02 00  mov R0, 2(R4)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 4c 11        mov R5, @R4
; OBJ-NEXT: f4 15 00 00 06 00 mov #0, 6(R4)
; OBJ-NEXT: f4 15 00 00 04 00 mov #0, 4(R4)
; OBJ-NEXT: c4 15 00 00  mov #0, R4
; OBJ-NEXT: 36 11 26 00  mov R4, 46(SP)
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 05 10        mov R0, R5
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: c4 60        add R3, R4
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: b6 10 28 00  mov R2, 50(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 2a 00  add #52, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @smul64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.smul.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: smul64_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #150, SP
; CHECK-NEXT:    mov 202(SP), R5
; CHECK-NEXT:    mov R5, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 200(SP), R3
; CHECK-NEXT:    mov R3, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 176(SP), R4
; CHECK-NEXT:    mov 174(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 172(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 166(SP), R2
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 164(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 50(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R5
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 136(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 140(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov 64(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 66(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 132(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 102(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R1, 124(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R1, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 114(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 130(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 124(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 126(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 132(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 134(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    mov 140(SP), R5                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 142(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 144(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 146(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 142(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 144(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB11_7
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 144(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB11_7
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 144(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB11_7
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 144(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB11_7
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_6:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #150, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_7:
; CHECK-NEXT:    mov 146(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB11_6

; OPT-LABEL: smul64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #56, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 104(SP), R4
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov 102(SP), R5
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 74(SP), R4
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov 72(SP), R5
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov 110(SP), R1
; OPT-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 106(SP), R1
; OPT-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    mov 50(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 52(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov R5, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov R5, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov 50(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 54(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 46(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 52(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    tst R4
; OPT-NEXT:    sxt R5
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R3, R5
; OPT-NEXT:    bne .LBB11_5
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    bne .LBB11_5
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bne .LBB11_5
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    bne .LBB11_5
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    mov 26(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB11_5:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    add #56, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 68 00  sub #150, SP
; OBJ-NEXT: 85 1d 82 00  mov 202(SP), R5
; OBJ-NEXT: 76 11 22 00  mov R5, 42(SP)
; OBJ-NEXT: 83 1d 80 00  mov 200(SP), R3
; OBJ-NEXT: f6 10 24 00  mov R3, 44(SP)
; OBJ-NEXT: 84 1d 7e 00  mov 176(SP), R4
; OBJ-NEXT: 80 1d 7c 00  mov 174(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 7a 00  mov 172(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 78 00  mov 170(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 82 1d 76 00  mov 166(SP), R2
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: 80 1d 74 00  mov 164(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f6 10 26 00  mov R3, 46(SP)
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: c5 10        mov R3, R5
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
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
; OBJ-NEXT: 36 10 5e 00  mov R0, 136(SP)
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 60 00  mov R0, 140(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c1 60        add R3, R1
; OBJ-NEXT: 83 1d 34 00  mov 64(SP), R3
; OBJ-NEXT: 76 10 3c 00  mov R1, 74(SP)
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 76 11 3e 00  mov R5, 76(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 36 10 4a 00  mov R0, 112(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 40 00  mov R2, 100(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 76 10 5a 00  mov R1, 132(SP)
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 76 10 48 00  mov R1, 110(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 41 11        mov R5, R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 4c 00  mov R2, 114(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 76 10 54 00  mov R1, 124(SP)
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 76 10 50 00  mov R1, 120(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: f6 10 52 00  mov R3, 122(SP)
; OBJ-NEXT: 83 1d 4a 00  mov 112(SP), R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 58 00  mov R2, 130(SP)
; OBJ-NEXT: 82 1d 52 00  mov 122(SP), R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 54 00  mov 124(SP), R1
; OBJ-NEXT: 36 10 56 00  mov R0, 126(SP)
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 5a 00  mov 132(SP), R1
; OBJ-NEXT: 36 10 5c 00  mov R0, 134(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 85 1d 60 00  mov 140(SP), R5
; OBJ-NEXT: b6 10 62 00  mov R2, 142(SP)
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 11        mov R5, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 11        mov R5, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 64 00  mov R0, 144(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 66 00  mov R0, 146(SP)
; OBJ-NEXT: 80 1d 62 00  mov 142(SP), R0
; OBJ-NEXT: 81 1d 64 00  mov 144(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 20 02        bne {{[0-7]+}} <smul64_f+0x2fe>
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 81 1d 64 00  mov 144(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1a 02        bne {{[0-7]+}} <smul64_f+0x2fe>
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 81 1d 64 00  mov 144(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 14 02        bne {{[0-7]+}} <smul64_f+0x2fe>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 81 1d 64 00  mov 144(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 02        bne {{[0-7]+}} <smul64_f+0x2fe>
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 68 00  add #150, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 66 00  mov 146(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <smul64_f+0x2ea>
define i16 @smul64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.smul.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: smul64_vf:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #160, SP
; CHECK-NEXT:    mov 204(SP), R5
; CHECK-NEXT:    mov R5, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 202(SP), R3
; CHECK-NEXT:    mov R3, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 200(SP), R4
; CHECK-NEXT:    mov 176(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 174(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 172(SP), R0
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 170(SP), R2
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 166(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 50(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R5
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 136(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 140(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 60(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov 64(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 66(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 132(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 102(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R1, 124(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R1, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 114(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 130(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 122(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 124(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 126(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 130(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 132(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 134(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    mov 140(SP), R5                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 142(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    mov R0, 144(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    mov R4, 146(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 150(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 152(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 154(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 156(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 142(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 154(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB12_7
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 154(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB12_7
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 154(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB12_7
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 154(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB12_7
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB12_6:
; CHECK-NEXT:    mov 140(SP), R4                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 152(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 150(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 146(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 144(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #160, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_7:
; CHECK-NEXT:    mov 156(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB12_6

; OPT-LABEL: smul64_vf:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #54, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 74(SP), R4
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov 72(SP), R5
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 70(SP), R1
; OPT-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 66(SP), R1
; OPT-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 64(SP), R4
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov 62(SP), R5
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov R4, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    add R4, R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R0
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    mov 52(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, R4
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R4
; OPT-NEXT:    mov 34(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R5, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 44(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 40(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R5
; OPT-NEXT:    cmp R4, R5
; OPT-NEXT:    bne .LBB12_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    bne .LBB12_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    bne .LBB12_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R5
; OPT-NEXT:    beq .LBB12_6
; OPT-NEXT: .LBB12_4:
; OPT-NEXT:    mov 34(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB12_5:
; OPT-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #54, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_6:
; OPT-NEXT:    mov 34(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    br .LBB12_5

; OBJ-LABEL: {{[0-9a-f]+}} <smul64_vf>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 70 00  sub #160, SP
; OBJ-NEXT: 85 1d 84 00  mov 204(SP), R5
; OBJ-NEXT: 76 11 22 00  mov R5, 42(SP)
; OBJ-NEXT: 83 1d 82 00  mov 202(SP), R3
; OBJ-NEXT: f6 10 24 00  mov R3, 44(SP)
; OBJ-NEXT: 84 1d 80 00  mov 200(SP), R4
; OBJ-NEXT: 80 1d 7e 00  mov 176(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 7c 00  mov 174(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 7a 00  mov 172(SP), R0
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 82 1d 78 00  mov 170(SP), R2
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: 80 1d 76 00  mov 166(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f6 10 26 00  mov R3, 46(SP)
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: c5 10        mov R3, R5
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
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
; OBJ-NEXT: 36 10 5e 00  mov R0, 136(SP)
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 60 00  mov R0, 140(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 30 00  mov 60(SP), R2
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c1 60        add R3, R1
; OBJ-NEXT: 83 1d 34 00  mov 64(SP), R3
; OBJ-NEXT: 76 10 3c 00  mov R1, 74(SP)
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 76 11 3e 00  mov R5, 76(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 36 10 4a 00  mov R0, 112(SP)
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 40 00  mov R2, 100(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 76 10 5a 00  mov R1, 132(SP)
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 76 10 48 00  mov R1, 110(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 41 11        mov R5, R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 4c 00  mov R2, 114(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 76 10 54 00  mov R1, 124(SP)
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 76 10 50 00  mov R1, 120(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: f6 10 52 00  mov R3, 122(SP)
; OBJ-NEXT: 83 1d 4a 00  mov 112(SP), R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 58 00  mov R2, 130(SP)
; OBJ-NEXT: 82 1d 52 00  mov 122(SP), R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 54 00  mov 124(SP), R1
; OBJ-NEXT: 36 10 56 00  mov R0, 126(SP)
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 5a 00  mov 132(SP), R1
; OBJ-NEXT: 36 10 5c 00  mov R0, 134(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 85 1d 60 00  mov 140(SP), R5
; OBJ-NEXT: b6 10 62 00  mov R2, 142(SP)
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 36 10 64 00  mov R0, 144(SP)
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 11        mov R5, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 11        mov R5, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 36 11 66 00  mov R4, 146(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 68 00  mov R2, 150(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 6a 00  mov R0, 152(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 6c 00  mov R0, 154(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 6e 00  mov R0, 156(SP)
; OBJ-NEXT: 80 1d 62 00  mov 142(SP), R0
; OBJ-NEXT: 81 1d 6c 00  mov 154(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 31 02        bne {{[0-7]+}} <smul64_vf+0x32a>
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 81 1d 6c 00  mov 154(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2b 02        bne {{[0-7]+}} <smul64_vf+0x32a>
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 81 1d 6c 00  mov 154(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 25 02        bne {{[0-7]+}} <smul64_vf+0x32a>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 81 1d 6c 00  mov 154(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1f 02        bne {{[0-7]+}} <smul64_vf+0x32a>
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 84 1d 60 00  mov 140(SP), R4
; OBJ-NEXT: 83 1d 6a 00  mov 152(SP), R3
; OBJ-NEXT: 82 1d 68 00  mov 150(SP), R2
; OBJ-NEXT: 81 1d 66 00  mov 146(SP), R1
; OBJ-NEXT: 80 1d 64 00  mov 144(SP), R0
; OBJ-NEXT: 85 1d 10 00  mov 20(SP), R5
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 61        add R4, R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 02 61        add R4, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 70 00  add #160, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 6e 00  mov 156(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: e0 01        br {{[0-7]+}} <smul64_vf+0x2f4>
define i64 @smul64_vf(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.smul.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i64
  %s = add i64 %v, %z
  ret i64 %s
}

; CHECK-LABEL: smul64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #144, SP
; CHECK-NEXT:    mov 176(SP), R5
; CHECK-NEXT:    mov R5, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 174(SP), R3
; CHECK-NEXT:    mov R3, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 172(SP), R4
; CHECK-NEXT:    mov 170(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 166(SP), R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 164(SP), R0
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 162(SP), R2
; CHECK-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 160(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 46(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 30(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R5
; CHECK-NEXT:    mov 30(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 134(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(R0)
; CHECK-NEXT:    mov R1, 14(R0)
; CHECK-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 10(R0)
; CHECK-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(R0)
; CHECK-NEXT:    mov R1, 4(R0)
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R0)
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov 52(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 136(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov 56(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov 62(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 64(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R5
; CHECK-NEXT:    sxt R5
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 70(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 74(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 76(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 130(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 100(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 104(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R1, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R1, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 106(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 112(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R2, 126(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 120(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 122(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 124(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 130(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 132(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    mov 136(SP), R5                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 140(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 142(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 140(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 142(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB13_5
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 132(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 142(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB13_5
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 124(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 142(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB13_5
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 142(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB13_5
; CHECK-NEXT:    br .LBB13_6
; CHECK-NEXT: .LBB13_5:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #144, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_6:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #144, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: smul64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #56, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 104(SP), R4
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov 102(SP), R5
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 12(R0)
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov 74(SP), R4
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov 72(SP), R5
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov 110(SP), R1
; OPT-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 16(R0)
; OPT-NEXT:    mov R2, 14(R0)
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 106(SP), R1
; OPT-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov 22(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov 46(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov R5, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 52(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 52(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    adc R2
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 16(R0)
; OPT-NEXT:    mov R1, 14(R0)
; OPT-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 54(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 50(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 52(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    tst R4
; OPT-NEXT:    sxt R4
; OPT-NEXT:    cmp R3, R4
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R2, R4
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    cmp R1, R4
; OPT-NEXT:    bne .LBB13_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R0, R4
; OPT-NEXT:    beq .LBB13_6
; OPT-NEXT: .LBB13_4:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT: .LBB13_5:
; OPT-NEXT:    add #56, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB13_6:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB13_5

; OBJ-LABEL: {{[0-9a-f]+}} <smul64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 64 00  sub #144, SP
; OBJ-NEXT: 85 1d 7e 00  mov 176(SP), R5
; OBJ-NEXT: 76 11 20 00  mov R5, 40(SP)
; OBJ-NEXT: 83 1d 7c 00  mov 174(SP), R3
; OBJ-NEXT: f6 10 22 00  mov R3, 42(SP)
; OBJ-NEXT: 84 1d 7a 00  mov 172(SP), R4
; OBJ-NEXT: 80 1d 78 00  mov 170(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 76 00  mov 166(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 74 00  mov 164(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 82 1d 72 00  mov 162(SP), R2
; OBJ-NEXT: b6 10 16 00  mov R2, 26(SP)
; OBJ-NEXT: 80 1d 70 00  mov 160(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 70 11 0a 00  mov R5, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 30 11 0a 00  mov R4, 12(R0)
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: f6 10 24 00  mov R3, 44(SP)
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: c5 10        mov R3, R5
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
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
; OBJ-NEXT: 36 10 5c 00  mov R0, 134(SP)
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 70 10 0e 00  mov R1, 16(R0)
; OBJ-NEXT: 70 10 0c 00  mov R1, 14(R0)
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 70 10 08 00  mov R1, 10(R0)
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 70 10 06 00  mov R1, 6(R0)
; OBJ-NEXT: 70 10 04 00  mov R1, 4(R0)
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 70 10 02 00  mov R1, 2(R0)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 5e 00  mov R0, 136(SP)
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 82 1d 2e 00  mov 56(SP), R2
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c1 60        add R3, R1
; OBJ-NEXT: 83 1d 32 00  mov 62(SP), R3
; OBJ-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJ-NEXT: 81 1d 5e 00  mov 136(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 76 11 3c 00  mov R5, 74(SP)
; OBJ-NEXT: c5 0b        tst R5
; OBJ-NEXT: c5 0d        sxt R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 3e 00  mov R2, 76(SP)
; OBJ-NEXT: 82 1d 3c 00  mov 74(SP), R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 3e 00  mov 76(SP), R0
; OBJ-NEXT: 76 10 58 00  mov R1, 130(SP)
; OBJ-NEXT: 81 1d 5e 00  mov 136(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 40 00  mov 100(SP), R1
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 76 10 46 00  mov R1, 106(SP)
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 41 11        mov R5, R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 4a 00  mov R2, 112(SP)
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 76 10 52 00  mov R1, 122(SP)
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 76 10 4e 00  mov R1, 116(SP)
; OBJ-NEXT: 81 1d 46 00  mov 106(SP), R1
; OBJ-NEXT: f6 10 50 00  mov R3, 120(SP)
; OBJ-NEXT: 83 1d 48 00  mov 110(SP), R3
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: b6 10 56 00  mov R2, 126(SP)
; OBJ-NEXT: 82 1d 50 00  mov 120(SP), R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 52 00  mov 122(SP), R1
; OBJ-NEXT: 36 10 54 00  mov R0, 124(SP)
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 58 00  mov 130(SP), R1
; OBJ-NEXT: 36 10 5a 00  mov R0, 132(SP)
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 85 1d 5e 00  mov 136(SP), R5
; OBJ-NEXT: b6 10 60 00  mov R2, 140(SP)
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 11        mov R5, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 11        mov R5, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 62 00  mov R0, 142(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 13 02        bne {{[0-7]+}} <smul64_b+0x2dc>
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0d 02        bne {{[0-7]+}} <smul64_b+0x2dc>
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 07 02        bne {{[0-7]+}} <smul64_b+0x2dc>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 01 02        bne {{[0-7]+}} <smul64_b+0x2dc>
; OBJ-NEXT: 0a 01        br {{[0-7]+}} <smul64_b+0x2f0>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 64 00  add #144, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 64 00  add #144, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @smul64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.smul.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: smul64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #60, SP
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 76(SP), R2
; CHECK-NEXT:    mov 74(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #7, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #7, 10(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R5
; CHECK-NEXT:    mov 32(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 34(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R5
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    mov R2, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    mov R2, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R5, R4
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB14_7
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB14_7
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB14_7
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB14_7
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 46(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_6:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #60, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB14_7:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_6

; OPT-LABEL: smul64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #30, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 50(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov 20(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R5
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R4, R5
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R0
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R5
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bne .LBB14_5
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp R1, R5
; OPT-NEXT:    bne .LBB14_5
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    cmp R3, R5
; OPT-NEXT:    bne .LBB14_5
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R2, R5
; OPT-NEXT:    bne .LBB14_5
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT: .LBB14_5:
; OPT-NEXT:    add #30, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <smul64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 30 00  sub #60, SP
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 07 00 08 00 mov #7, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: f6 10 1e 00  mov R3, 36(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: f0 10 06 00  mov R3, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 07 00 08 00 mov #7, 10(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 85 10        mov R2, R5
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 45 0b        adc R5
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 76 11 24 00  mov R5, 44(SP)
; OBJ-NEXT: 85 1d 26 00  mov 46(SP), R5
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: b6 10 28 00  mov R2, 50(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c2 0d        sxt R2
; OBJ-NEXT: b6 10 2a 00  mov R2, 52(SP)
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 42 11        mov R5, R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 11        mov R5, R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 44 61        add R5, R4
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 20 02        bne {{[0-7]+}} <smul64_c+0x16e>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1a 02        bne {{[0-7]+}} <smul64_c+0x16e>
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 14 02        bne {{[0-7]+}} <smul64_c+0x16e>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0e 02        bne {{[0-7]+}} <smul64_c+0x16e>
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c6 65 30 00  add #60, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f1 01        br {{[0-7]+}} <smul64_c+0x15a>
define i16 @smul64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.smul.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; --- i64, беззнаковое: generic-раскладка (перекрёстные произведения -- UMULO i32,
; т.е. три вызова __muldi3).

declare { i64, i1 } @llvm.umul.with.overflow.i64(i64, i64)

; CHECK-LABEL: umul64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #36, SP
; CHECK-NEXT:    mov 62(SP), R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R4
; CHECK-NEXT:    mov R4, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R3
; CHECK-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R2
; CHECK-NEXT:    mov 50(SP), R1
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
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
; CHECK-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R5
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R3, 12(R0)
; CHECK-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R0, 12(R2)
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(R2)
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(R2)
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    mov #0, 16(R2)
; CHECK-NEXT:    mov #0, 14(R2)
; CHECK-NEXT:    mov #0, 6(R2)
; CHECK-NEXT:    mov #0, 4(R2)
; CHECK-NEXT:    add R0, R5
; CHECK-NEXT:    adc R4
; CHECK-NEXT:    add R1, R4
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    add R5, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #36, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: umul64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #30, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 44(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 42(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 50(SP), R1
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 46(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 36(SP), R5
; OPT-NEXT:    mov R5, 10(R0)
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 12(R2)
; OPT-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 10(R2)
; OPT-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, 2(R2)
; OPT-NEXT:    mov R5, @R2
; OPT-NEXT:    mov #0, 16(R2)
; OPT-NEXT:    mov #0, 14(R2)
; OPT-NEXT:    mov #0, 6(R2)
; OPT-NEXT:    mov #0, 4(R2)
; OPT-NEXT:    mov 26(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    adc R4
; OPT-NEXT:    add R1, R4
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #30, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 1e 00  sub #36, SP
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 84 1d 2e 00  mov 56(SP), R4
; OBJ-NEXT: 36 11 16 00  mov R4, 26(SP)
; OBJ-NEXT: 83 1d 2c 00  mov 54(SP), R3
; OBJ-NEXT: f6 10 18 00  mov R3, 30(SP)
; OBJ-NEXT: 82 1d 2a 00  mov 52(SP), R2
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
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
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 05 10        mov R0, R5
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: f0 10 0a 00  mov R3, 12(R0)
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: f0 10 08 00  mov R3, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: 32 10 0a 00  mov R0, 12(R2)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 32 10 08 00  mov R0, 10(R2)
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 32 10 02 00  mov R0, 2(R2)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f2 15 00 00 0e 00 mov #0, 16(R2)
; OBJ-NEXT: f2 15 00 00 0c 00 mov #0, 14(R2)
; OBJ-NEXT: f2 15 00 00 06 00 mov #0, 6(R2)
; OBJ-NEXT: f2 15 00 00 04 00 mov #0, 4(R2)
; OBJ-NEXT: 05 60        add R0, R5
; OBJ-NEXT: 44 0b        adc R4
; OBJ-NEXT: 44 60        add R1, R4
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 42 61        add R5, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 1e 00  add #36, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
define i64 @umul64_v(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.umul.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  ret i64 %v
}

; CHECK-LABEL: umul64_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #120, SP
; CHECK-NEXT:    mov 142(SP), R1
; CHECK-NEXT:    mov R1, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 152(SP), R2
; CHECK-NEXT:    mov 150(SP), R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 146(SP), R0
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R5
; CHECK-NEXT:    mov 136(SP), R4
; CHECK-NEXT:    mov 134(SP), R3
; CHECK-NEXT:    mov R3, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 66(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 72(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 104(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(R0)
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 104(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 112(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    beq .LBB16_1
; CHECK-NEXT:       ; %bb.23:
; CHECK-NEXT:    jmp .LBB16_18
; CHECK-NEXT: .LBB16_1:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_2:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB16_3
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    jmp .LBB16_17
; CHECK-NEXT: .LBB16_3:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_4:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB16_16
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_6:
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R4
; CHECK-NEXT:    bic R4, R2
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB16_15
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_8:
; CHECK-NEXT:    mov 70(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 102(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R4
; CHECK-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 30(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_14
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB16_12
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_14
; CHECK-NEXT: .LBB16_12:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_13:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #120, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_14:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_13
; CHECK-NEXT: .LBB16_15:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_8
; CHECK-NEXT: .LBB16_16:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_6
; CHECK-NEXT: .LBB16_17:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.19:
; CHECK-NEXT:    jmp .LBB16_4
; CHECK-NEXT: .LBB16_18:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    jmp .LBB16_2

; OPT-LABEL: umul64_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #52, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 74(SP), R1
; OPT-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 72(SP), R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 70(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 66(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 104(SP), R1
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 102(SP), R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 32(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    bcc .LBB16_2
; OPT-NEXT: .LBB16_1:
; OPT-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    br .LBB16_5
; OPT-NEXT: .LBB16_2:
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    bhi .LBB16_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB16_1
; OPT-NEXT: .LBB16_4:
; OPT-NEXT:    mov R5, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB16_5:
; OPT-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB16_7
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov R5, R2
; OPT-NEXT: .LBB16_7:
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 36(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 40(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB16_9
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov R5, R3
; OPT-NEXT: .LBB16_9:
; OPT-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R1, R4
; OPT-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB16_11
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    mov R5, R4
; OPT-NEXT: .LBB16_11:
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB16_13
; OPT-NEXT:       ; %bb.12:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT: .LBB16_13:
; OPT-NEXT:    com R4
; OPT-NEXT:    bic R4, R0
; OPT-NEXT:    bis R3, R0
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    add #52, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul64_f>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 50 00  sub #120, SP
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 82 1d 6a 00  mov 152(SP), R2
; OBJ-NEXT: 81 1d 68 00  mov 150(SP), R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 66 00  mov 146(SP), R0
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 85 1d 64 00  mov 144(SP), R5
; OBJ-NEXT: 84 1d 5e 00  mov 136(SP), R4
; OBJ-NEXT: 83 1d 5c 00  mov 134(SP), R3
; OBJ-NEXT: f6 10 4a 00  mov R3, 112(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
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
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 3a 00  mov 72(SP), R2
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 44 00  mov 104(SP), R3
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: f0 10 0a 00  mov R3, 12(R0)
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 02 00  mov R4, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_f+0x126>
; OBJ-NEXT: 77 00 28 01  jmp {{[0-7]+}} <umul64_f+0x24e>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_f+0x142>
; OBJ-NEXT: 77 00 00 01  jmp {{[0-7]+}} <umul64_f+0x242>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 6f 02        bne {{[0-7]+}} <umul64_f+0x238>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 84 1d 26 00  mov 46(SP), R4
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 44 0a        com R4
; OBJ-NEXT: 02 41        bic R4, R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 22 00  mov R2, 42(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 54 02        bne {{[0-7]+}} <umul64_f+0x22e>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 83 1d 34 00  mov 64(SP), R3
; OBJ-NEXT: 82 1d 42 00  mov 102(SP), R2
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 85 1d 20 00  mov 40(SP), R5
; OBJ-NEXT: 44 51        bis R5, R4
; OBJ-NEXT: 36 11 12 00  mov R4, 22(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: b6 10 16 00  mov R2, 26(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 1d 87        bcs {{[0-7]+}} <umul64_f+0x224>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <umul64_f+0x202>
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 11 87        bcs {{[0-7]+}} <umul64_f+0x224>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 50 00  add #120, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: ee 01        br {{[0-7]+}} <umul64_f+0x20a>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: ab 01        br {{[0-7]+}} <umul64_f+0x18e>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 90 01        br {{[0-7]+}} <umul64_f+0x162>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 77 00 fc fe  jmp {{[0-7]+}} <umul64_f+0x14a>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 77 00 d4 fe  jmp {{[0-7]+}} <umul64_f+0x12e>
define i16 @umul64_f(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.umul.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

; CHECK-LABEL: umul64_vf:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #124, SP
; CHECK-NEXT:    mov 140(SP), R1
; CHECK-NEXT:    mov R1, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 136(SP), R0
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 150(SP), R2
; CHECK-NEXT:    mov 146(SP), R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R0
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 142(SP), R5
; CHECK-NEXT:    mov 134(SP), R4
; CHECK-NEXT:    mov 132(SP), R3
; CHECK-NEXT:    mov R3, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 72(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 110(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(R0)
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 110(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 116(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    beq .LBB17_1
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    jmp .LBB17_18
; CHECK-NEXT: .LBB17_1:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_2:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB17_3
; CHECK-NEXT:       ; %bb.27:
; CHECK-NEXT:    jmp .LBB17_17
; CHECK-NEXT: .LBB17_3:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_4:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB17_5
; CHECK-NEXT:       ; %bb.29:
; CHECK-NEXT:    jmp .LBB17_16
; CHECK-NEXT: .LBB17_5:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_6:
; CHECK-NEXT:    mov 102(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R4
; CHECK-NEXT:    bic R4, R2
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB17_15
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_8:
; CHECK-NEXT:    mov 74(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 112(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 70(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 106(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R4
; CHECK-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 34(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB17_14
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB17_12
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB17_14
; CHECK-NEXT: .LBB17_12:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_13:
; CHECK-NEXT:    mov 120(SP), R4                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R0, R5
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R5, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    add #124, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_14:
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB17_13
; CHECK-NEXT: .LBB17_15:
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB17_8
; CHECK-NEXT: .LBB17_16:
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.19:
; CHECK-NEXT:    jmp .LBB17_6
; CHECK-NEXT: .LBB17_17:
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    jmp .LBB17_4
; CHECK-NEXT: .LBB17_18:
; CHECK-NEXT:    mov 122(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.23:
; CHECK-NEXT:    jmp .LBB17_2

; OPT-LABEL: umul64_vf:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #44, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 70(SP), R1
; OPT-NEXT:    mov R1, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 66(SP), R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 64(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 62(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 60(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 56(SP), R5
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    bis R1, R5
; OPT-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R4
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 40(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    tst R4
; OPT-NEXT:    bne .LBB17_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT: .LBB17_2:
; OPT-NEXT:    mov 40(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R5
; OPT-NEXT:    bne .LBB17_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov R1, R4
; OPT-NEXT: .LBB17_4:
; OPT-NEXT:    com R0
; OPT-NEXT:    bic R0, R4
; OPT-NEXT:    bis R3, R2
; OPT-NEXT:    mov 40(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    bne .LBB17_6
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT: .LBB17_6:
; OPT-NEXT:    bis R0, R4
; OPT-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    bne .LBB17_8
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT: .LBB17_8:
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    bis R0, R4
; OPT-NEXT:    mov R4, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R5
; OPT-NEXT:    mov 30(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R4
; OPT-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    add R2, R5
; OPT-NEXT:    mov R5, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bcc .LBB17_10
; OPT-NEXT: .LBB17_9:
; OPT-NEXT:    mov 36(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    br .LBB17_13
; OPT-NEXT: .LBB17_10:
; OPT-NEXT:    cmp R3, R0
; OPT-NEXT:    bhi .LBB17_12
; OPT-NEXT:       ; %bb.11:
; OPT-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    cmp R0, R2
; OPT-NEXT:    bcs .LBB17_9
; OPT-NEXT: .LBB17_12:
; OPT-NEXT:    mov 36(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, R2
; OPT-NEXT: .LBB17_13:
; OPT-NEXT:    mov 26(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R2, R4
; OPT-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 42(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    add #44, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul64_vf>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 54 00  sub #124, SP
; OBJ-NEXT: 81 1d 60 00  mov 140(SP), R1
; OBJ-NEXT: 76 10 3e 00  mov R1, 76(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 82 1d 68 00  mov 150(SP), R2
; OBJ-NEXT: 81 1d 66 00  mov 146(SP), R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 80 1d 64 00  mov 144(SP), R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 85 1d 62 00  mov 142(SP), R5
; OBJ-NEXT: 84 1d 5c 00  mov 134(SP), R4
; OBJ-NEXT: 83 1d 5a 00  mov 132(SP), R3
; OBJ-NEXT: f6 10 4e 00  mov R3, 116(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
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
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 3a 00  mov 72(SP), R1
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 48 00  mov 110(SP), R3
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: f0 10 0a 00  mov R3, 12(R0)
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 36 10 4a 00  mov R0, 112(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 02 00  mov R4, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 50 00  mov R0, 120(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 52 00  mov R0, 122(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_vf+0x120>
; OBJ-NEXT: 77 00 5a 01  jmp {{[0-7]+}} <umul64_vf+0x27a>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_vf+0x13c>
; OBJ-NEXT: 77 00 32 01  jmp {{[0-7]+}} <umul64_vf+0x26e>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_vf+0x158>
; OBJ-NEXT: 77 00 0a 01  jmp {{[0-7]+}} <umul64_vf+0x262>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJ-NEXT: 84 1d 2a 00  mov 52(SP), R4
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 44 0a        com R4
; OBJ-NEXT: 02 41        bic R4, R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 26 00  mov R2, 46(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 6a 02        bne {{[0-7]+}} <umul64_vf+0x258>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 83 1d 38 00  mov 70(SP), R3
; OBJ-NEXT: 82 1d 46 00  mov 106(SP), R2
; OBJ-NEXT: 84 1d 26 00  mov 46(SP), R4
; OBJ-NEXT: 85 1d 24 00  mov 44(SP), R5
; OBJ-NEXT: 44 51        bis R5, R4
; OBJ-NEXT: 36 11 12 00  mov R4, 22(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: b6 10 1a 00  mov R2, 32(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 20 00  mov R2, 40(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2e 87        bcs {{[0-7]+}} <umul64_vf+0x24e>
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <umul64_vf+0x20a>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 22 87        bcs {{[0-7]+}} <umul64_vf+0x24e>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 84 1d 50 00  mov 120(SP), R4
; OBJ-NEXT: 83 1d 22 00  mov 42(SP), R3
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 85 1d 12 00  mov 22(SP), R5
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 05 50        bis R0, R5
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 40 61        add R5, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 61        add R4, R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 02 61        add R4, R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 61        add R4, R3
; OBJ-NEXT: c6 65 54 00  add #124, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: dd 01        br {{[0-7]+}} <umul64_vf+0x212>
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 95 01        br {{[0-7]+}} <umul64_vf+0x18c>
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 77 00 f2 fe  jmp {{[0-7]+}} <umul64_vf+0x160>
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 77 00 ca fe  jmp {{[0-7]+}} <umul64_vf+0x144>
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 77 00 a2 fe  jmp {{[0-7]+}} <umul64_vf+0x128>
define i64 @umul64_vf(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.umul.with.overflow.i64(i64 %a, i64 %b)
  %v = extractvalue { i64, i1 } %r, 0
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i64
  %s = add i64 %v, %z
  ret i64 %s
}

; CHECK-LABEL: umul64_b:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #120, SP
; CHECK-NEXT:    mov 142(SP), R1
; CHECK-NEXT:    mov R1, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 140(SP), R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 152(SP), R2
; CHECK-NEXT:    mov 150(SP), R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 146(SP), R0
; CHECK-NEXT:    mov R0, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R5
; CHECK-NEXT:    mov 136(SP), R4
; CHECK-NEXT:    mov 134(SP), R3
; CHECK-NEXT:    mov R3, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(R0)
; CHECK-NEXT:    mov R3, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 66(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov 72(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 104(SP), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(R0)
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 104(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov 112(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov R4, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    beq .LBB18_1
; CHECK-NEXT:       ; %bb.23:
; CHECK-NEXT:    jmp .LBB18_18
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_2:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_17
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_4:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_16
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_6:
; CHECK-NEXT:    mov 76(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    com R4
; CHECK-NEXT:    bic R4, R2
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_15
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_8:
; CHECK-NEXT:    mov 70(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 102(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 40(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R4
; CHECK-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 30(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.9:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_14
; CHECK-NEXT:       ; %bb.10:
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB18_12
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_14
; CHECK-NEXT: .LBB18_12:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_13:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB18_20
; CHECK-NEXT:    br .LBB18_19
; CHECK-NEXT: .LBB18_14:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_13
; CHECK-NEXT: .LBB18_15:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_8
; CHECK-NEXT: .LBB18_16:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_6
; CHECK-NEXT: .LBB18_17:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_4
; CHECK-NEXT: .LBB18_18:
; CHECK-NEXT:    mov 116(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.21:
; CHECK-NEXT:    jmp .LBB18_2
; CHECK-NEXT: .LBB18_19:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #120, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB18_20:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #120, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: umul64_b:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #52, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 100(SP), R1
; OPT-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 76(SP), R1
; OPT-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 74(SP), R1
; OPT-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 72(SP), R1
; OPT-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, 42(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 40(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 70(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 66(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov 104(SP), R1
; OPT-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 102(SP), R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 32(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 12(R0)
; OPT-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 10(R0)
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    bcc .LBB18_2
; OPT-NEXT: .LBB18_1:
; OPT-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    br .LBB18_5
; OPT-NEXT: .LBB18_2:
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    bhi .LBB18_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB18_1
; OPT-NEXT: .LBB18_4:
; OPT-NEXT:    mov R5, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB18_5:
; OPT-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 30(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB18_7
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov R5, R2
; OPT-NEXT: .LBB18_7:
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 36(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 40(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB18_9
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    mov R5, R3
; OPT-NEXT: .LBB18_9:
; OPT-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 44(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R1, R4
; OPT-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB18_11
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    mov R5, R4
; OPT-NEXT: .LBB18_11:
; OPT-NEXT:    mov 50(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB18_13
; OPT-NEXT:       ; %bb.12:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT: .LBB18_13:
; OPT-NEXT:    com R4
; OPT-NEXT:    bic R4, R0
; OPT-NEXT:    bis R3, R0
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    mov 32(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bne .LBB18_15
; OPT-NEXT:       ; %bb.14:                               ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB18_16
; OPT-NEXT: .LBB18_15:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT: .LBB18_16:
; OPT-NEXT:    add #52, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul64_b>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 50 00  sub #120, SP
; OBJ-NEXT: 81 1d 62 00  mov 142(SP), R1
; OBJ-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJ-NEXT: 80 1d 60 00  mov 140(SP), R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 82 1d 6a 00  mov 152(SP), R2
; OBJ-NEXT: 81 1d 68 00  mov 150(SP), R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 80 1d 66 00  mov 146(SP), R0
; OBJ-NEXT: 36 10 44 00  mov R0, 104(SP)
; OBJ-NEXT: 85 1d 64 00  mov 144(SP), R5
; OBJ-NEXT: 84 1d 5e 00  mov 136(SP), R4
; OBJ-NEXT: 83 1d 5c 00  mov 134(SP), R3
; OBJ-NEXT: f6 10 4a 00  mov R3, 112(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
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
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 36 00  mov 66(SP), R1
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 82 1d 3a 00  mov 72(SP), R2
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 44 00  mov 104(SP), R3
; OBJ-NEXT: 36 10 3e 00  mov R0, 76(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: f0 10 0a 00  mov R3, 12(R0)
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 36 10 46 00  mov R0, 106(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: 30 11 02 00  mov R4, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: 02 03        beq {{[0-7]+}} <umul64_b+0x126>
; OBJ-NEXT: 77 00 1a 01  jmp {{[0-7]+}} <umul64_b+0x240>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 7c 02        bne {{[0-7]+}} <umul64_b+0x236>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 6b 02        bne {{[0-7]+}} <umul64_b+0x22c>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 84 1d 26 00  mov 46(SP), R4
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 44 0a        com R4
; OBJ-NEXT: 02 41        bic R4, R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 22 00  mov R2, 42(SP)
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 50 02        bne {{[0-7]+}} <umul64_b+0x222>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 81 1d 38 00  mov 70(SP), R1
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 83 1d 34 00  mov 64(SP), R3
; OBJ-NEXT: 82 1d 42 00  mov 102(SP), R2
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 85 1d 20 00  mov 40(SP), R5
; OBJ-NEXT: 44 51        bis R5, R4
; OBJ-NEXT: 36 11 12 00  mov R4, 22(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: b6 10 16 00  mov R2, 26(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 19 87        bcs {{[0-7]+}} <umul64_b+0x218>
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <umul64_b+0x1fe>
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0d 87        bcs {{[0-7]+}} <umul64_b+0x218>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 25 02        bne {{[0-7]+}} <umul64_b+0x260>
; OBJ-NEXT: 1a 01        br {{[0-7]+}} <umul64_b+0x24c>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: f2 01        br {{[0-7]+}} <umul64_b+0x206>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: af 01        br {{[0-7]+}} <umul64_b+0x18a>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 94 01        br {{[0-7]+}} <umul64_b+0x15e>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 83 01        br {{[0-7]+}} <umul64_b+0x146>
; OBJ-NEXT: 80 1d 4e 00  mov 116(SP), R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: 77 00 e2 fe  jmp {{[0-7]+}} <umul64_b+0x12e>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 50 00  add #120, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 50 00  add #120, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @umul64_b(i64 %a, i64 %b) nounwind {
  %r = call { i64, i1 } @llvm.umul.with.overflow.i64(i64 %a, i64 %b)
  %f = extractvalue { i64, i1 } %r, 1
  br i1 %f, label %t, label %q
t:
  ret i16 1
q:
  ret i16 2
}

; CHECK-LABEL: umul64_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #74, SP
; CHECK-NEXT:    mov 116(SP), R2
; CHECK-NEXT:    mov 114(SP), R1
; CHECK-NEXT:    mov 112(SP), R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R5
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 12(R0)
; CHECK-NEXT:    mov #7, 10(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(R0)
; CHECK-NEXT:    mov R5, 10(R0)
; CHECK-NEXT:    mov #0, 16(R0)
; CHECK-NEXT:    mov #0, 14(R0)
; CHECK-NEXT:    mov #0, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    mov #0, 2(R0)
; CHECK-NEXT:    mov #0, @R0
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R4
; CHECK-NEXT:    mov 40(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(R4)
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, @R4
; CHECK-NEXT:    mov #0, 16(R4)
; CHECK-NEXT:    mov #0, 14(R4)
; CHECK-NEXT:    mov #0, 12(R4)
; CHECK-NEXT:    mov #7, 10(R4)
; CHECK-NEXT:    mov #0, 6(R4)
; CHECK-NEXT:    mov #0, 4(R4)
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __muldi3
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov 60(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_9
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bhi .LBB19_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB19_9
; CHECK-NEXT: .LBB19_4:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB19_5:
; CHECK-NEXT:    mov 32(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bis R3, R1
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB19_8
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB19_7:
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #74, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB19_8:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_7
; CHECK-NEXT: .LBB19_9:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_5

; OPT-LABEL: umul64_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #36, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 60(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 56(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 12(R0)
; OPT-NEXT:    mov 52(SP), R1
; OPT-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, 10(R0)
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov #0, 2(R0)
; OPT-NEXT:    mov #0, @R0
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R2, 30(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R3, 26(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov #0, 16(R0)
; OPT-NEXT:    mov #0, 14(R0)
; OPT-NEXT:    mov #0, 12(R0)
; OPT-NEXT:    mov #7, 10(R0)
; OPT-NEXT:    mov #0, 6(R0)
; OPT-NEXT:    mov #0, 4(R0)
; OPT-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    adc R5
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    jsr PC, __muldi3
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    add R2, R4
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov #0, R5
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB19_2
; OPT-NEXT: .LBB19_1:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    br .LBB19_5
; OPT-NEXT: .LBB19_2:
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bhi .LBB19_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bcs .LBB19_1
; OPT-NEXT: .LBB19_4:
; OPT-NEXT:    mov R5, R2
; OPT-NEXT: .LBB19_5:
; OPT-NEXT:    mov 30(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R1, R4
; OPT-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    bis R4, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB19_7
; OPT-NEXT:       ; %bb.6:
; OPT-NEXT:    mov R5, R0
; OPT-NEXT: .LBB19_7:
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    add #36, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <umul64_c>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 3c 00  sub #74, SP
; OBJ-NEXT: 82 1d 4e 00  mov 116(SP), R2
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 85 1d 48 00  mov 110(SP), R5
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 0a 00 mov #0, 12(R0)
; OBJ-NEXT: f0 15 07 00 08 00 mov #7, 10(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJ-NEXT: b6 10 18 00  mov R2, 30(SP)
; OBJ-NEXT: f6 10 1a 00  mov R3, 32(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 70 10 0a 00  mov R1, 12(R0)
; OBJ-NEXT: 70 11 08 00  mov R5, 10(R0)
; OBJ-NEXT: f0 15 00 00 0e 00 mov #0, 16(R0)
; OBJ-NEXT: f0 15 00 00 0c 00 mov #0, 14(R0)
; OBJ-NEXT: f0 15 00 00 06 00 mov #0, 6(R0)
; OBJ-NEXT: f0 15 00 00 04 00 mov #0, 4(R0)
; OBJ-NEXT: f0 15 00 00 02 00 mov #0, 2(R0)
; OBJ-NEXT: c8 15 00 00  mov #0, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 11 24 00  mov R4, 44(SP)
; OBJ-NEXT: 84 10        mov R2, R4
; OBJ-NEXT: 82 1d 20 00  mov 40(SP), R2
; OBJ-NEXT: 36 11 22 00  mov R4, 42(SP)
; OBJ-NEXT: c4 10        mov R3, R4
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 36 11 26 00  mov R4, 46(SP)
; OBJ-NEXT: 84 11        mov SP, R4
; OBJ-NEXT: 36 11 28 00  mov R4, 50(SP)
; OBJ-NEXT: 34 10 02 00  mov R0, 2(R4)
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 4c 11        mov R5, @R4
; OBJ-NEXT: f4 15 00 00 0e 00 mov #0, 16(R4)
; OBJ-NEXT: f4 15 00 00 0c 00 mov #0, 14(R4)
; OBJ-NEXT: f4 15 00 00 0a 00 mov #0, 12(R4)
; OBJ-NEXT: f4 15 07 00 08 00 mov #7, 10(R4)
; OBJ-NEXT: f4 15 00 00 06 00 mov #0, 6(R4)
; OBJ-NEXT: f4 15 00 00 04 00 mov #0, 4(R4)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 30 00  mov R2, 60(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __muldi3
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: b6 10 2e 00  mov R2, 56(SP)
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: 83 1d 30 00  mov 60(SP), R3
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: c2 60        add R3, R2
; OBJ-NEXT: b6 10 34 00  mov R2, 64(SP)
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 36 00  mov R0, 66(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 3a 00  mov R0, 72(SP)
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 37 87        bcs {{[0-7]+}} <umul64_c+0x1ae>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 06 82        bhi {{[0-7]+}} <umul64_c+0x158>
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 2b 87        bcs {{[0-7]+}} <umul64_c+0x1ae>
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 84 1d 14 00  mov 24(SP), R4
; OBJ-NEXT: 36 11 12 00  mov R4, 22(SP)
; OBJ-NEXT: c1 50        bis R3, R1
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 11 02        bne {{[0-7]+}} <umul64_c+0x1a4>
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 3c 00  add #74, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: ee 01        br {{[0-7]+}} <umul64_c+0x18a>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: d4 01        br {{[0-7]+}} <umul64_c+0x160>
define i16 @umul64_c(i64 %a) nounwind {
  %r = call { i64, i1 } @llvm.umul.with.overflow.i64(i64 %a, i64 7)
  %f = extractvalue { i64, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}
