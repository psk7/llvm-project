; ЭТАП E3.7 (PDP11.md §17 «cpu: … cpu-vm1g-mul.ll»): К1801ВМ1Г (-mcpu=vm1g):
; MUL ЕСТЬ, остальной EIS НЕТ.
;
; vm1g = vm1a + feature +mul (§5.1): умножение i16 — команда «mul src,Rodd»
; (E3.7), а деление и сдвиги — по-прежнему libcalls (DIV/ASH/ASHC требуют
; +eis — E3.9/E3.10). e_flags объекта — MUL без EIS (0x1C: MUL|MXPS|VM1 —
; префикс FLAGS; то же — cpu-flags.ll). Для сравнения — generic (префикс
; GENERIC, только отрицания): умножение — libcall __mulhi3, команд mul и
; div/ash нет; на vm1g (префикс NEG, обе ступени) — ни __mulhi3, ни команд
; div/ash/ashc.
; objdump/llvm-mc нужна та же feature («--mcpu=vm1g»): без неё дизассемблер
; печатает <unknown> (норма декодера: он следует features).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=VM1G
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=VM1G
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=VM1G0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=VM1G0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --mcpu=vm1g %t.o > %t.dis
; RUN: llvm-objdump -d -r --mcpu=vm1g %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llvm-readobj -h %t.o | FileCheck %s --check-prefix=FLAGS
; Двойная проверка синтаксиса (уровень оптимизации — как у объектных
; проверках выше: -O2).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mcpu=vm1g -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r --mcpu=vm1g %t.o | diff --strip-trailing-cr - %t.dis
; Для сравнения — generic (без +mul) и явные отрицания для
; vm1g (префиксы только из NOT/COUNT между своими метками и до
; конца файла).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=generic -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=GENERIC
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NEG
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NEG

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

; Умножение регистров — команда (на generic здесь был бы вызов __mulhi3).
define i16 @vm1g_mul(i16 %a, i16 %b) nounwind {
; VM1G-LABEL: vm1g_mul:
; VM1G:       ; %bb.0:
; VM1G-NEXT:    mov R1, -(SP)
; VM1G-NEXT:    mov R0, R1
; VM1G-NEXT:    mov 4(SP), R0
; VM1G-NEXT:    mul R0, R1
; VM1G-NEXT:    mov R1, R0
; VM1G-NEXT:    mov (SP)+, R1
; VM1G-NEXT:    rts PC
;
; VM1G0-LABEL: vm1g_mul:
; VM1G0:       ; %bb.0:
; VM1G0-NEXT:    mov R1, -(SP)
; VM1G0-NEXT:    mov R0, R1
; VM1G0-NEXT:    mov 4(SP), R0
; VM1G0-NEXT:    mul R0, R1
; VM1G0-NEXT:    mov R1, R0
; VM1G0-NEXT:    mov (SP)+, R1
; VM1G0-NEXT:    rts PC
  %p = mul i16 %a, %b
  ret i16 %p
}

; Умножение на константу — команда с непосредственным источником.
define i16 @vm1g_mulc(i16 %a) nounwind {
; VM1G-LABEL: vm1g_mulc:
; VM1G:       ; %bb.0:
; VM1G-NEXT:    mov R1, -(SP)
; VM1G-NEXT:    mov R0, R1
; VM1G-NEXT:    mul #3, R1
; VM1G-NEXT:    mov R1, R0
; VM1G-NEXT:    mov (SP)+, R1
; VM1G-NEXT:    rts PC
;
; VM1G0-LABEL: vm1g_mulc:
; VM1G0:       ; %bb.0:
; VM1G0-NEXT:    mov R1, -(SP)
; VM1G0-NEXT:    mov R0, R1
; VM1G0-NEXT:    mul #3, R1
; VM1G0-NEXT:    mov R1, R0
; VM1G0-NEXT:    mov (SP)+, R1
; VM1G0-NEXT:    rts PC
  %p = mul i16 %a, 3
  ret i16 %p
}

; Деление: DIV требует +eis — на vm1g libcall __divhi3.
define i16 @vm1g_div(i16 %a, i16 %b) nounwind {
; VM1G-LABEL: vm1g_div:
; VM1G:       ; %bb.0:
; VM1G-NEXT:    mov R1, -(SP)
; VM1G-NEXT:    mov R2, -(SP)
; VM1G-NEXT:    tst -(SP)
; VM1G-NEXT:    mov SP, R1
; VM1G-NEXT:    mov 10(SP), R2
; VM1G-NEXT:    mov R2, @R1
; VM1G-NEXT:    jsr PC, __divhi3
; VM1G-NEXT:    tst (SP)+
; VM1G-NEXT:    mov (SP)+, R2
; VM1G-NEXT:    mov (SP)+, R1
; VM1G-NEXT:    rts PC
;
; VM1G0-LABEL: vm1g_div:
; VM1G0:       ; %bb.0:
; VM1G0-NEXT:    mov R1, -(SP)
; VM1G0-NEXT:    mov R2, -(SP)
; VM1G0-NEXT:    tst -(SP)
; VM1G0-NEXT:    mov 10(SP), R2
; VM1G0-NEXT:    mov SP, R1
; VM1G0-NEXT:    mov R2, @R1
; VM1G0-NEXT:    jsr PC, __divhi3
; VM1G0-NEXT:    tst (SP)+
; VM1G0-NEXT:    mov (SP)+, R2
; VM1G0-NEXT:    mov (SP)+, R1
; VM1G0-NEXT:    rts PC
  %p = sdiv i16 %a, %b
  ret i16 %p
}

; Остаток: libcall __modhi3.
define i16 @vm1g_rem(i16 %a, i16 %b) nounwind {
; VM1G-LABEL: vm1g_rem:
; VM1G:       ; %bb.0:
; VM1G-NEXT:    mov R1, -(SP)
; VM1G-NEXT:    mov R2, -(SP)
; VM1G-NEXT:    tst -(SP)
; VM1G-NEXT:    mov SP, R1
; VM1G-NEXT:    mov 10(SP), R2
; VM1G-NEXT:    mov R2, @R1
; VM1G-NEXT:    jsr PC, __modhi3
; VM1G-NEXT:    tst (SP)+
; VM1G-NEXT:    mov (SP)+, R2
; VM1G-NEXT:    mov (SP)+, R1
; VM1G-NEXT:    rts PC
;
; VM1G0-LABEL: vm1g_rem:
; VM1G0:       ; %bb.0:
; VM1G0-NEXT:    mov R1, -(SP)
; VM1G0-NEXT:    mov R2, -(SP)
; VM1G0-NEXT:    tst -(SP)
; VM1G0-NEXT:    mov 10(SP), R2
; VM1G0-NEXT:    mov SP, R1
; VM1G0-NEXT:    mov R2, @R1
; VM1G0-NEXT:    jsr PC, __modhi3
; VM1G0-NEXT:    tst (SP)+
; VM1G0-NEXT:    mov (SP)+, R2
; VM1G0-NEXT:    mov (SP)+, R1
; VM1G0-NEXT:    rts PC
  %p = srem i16 %a, %b
  ret i16 %p
}

; Сдвиг: ASH требует +eis — на vm1g libcall __ashlhi3.
define i16 @vm1g_shl(i16 %a, i16 %n) nounwind {
; VM1G-LABEL: vm1g_shl:
; VM1G:       ; %bb.0:
; VM1G-NEXT:    mov R1, -(SP)
; VM1G-NEXT:    mov 4(SP), R1
; VM1G-NEXT:    tst R1
; VM1G-NEXT:    beq .LBB4_2
; VM1G-NEXT: .LBB4_1:
; VM1G-NEXT:    asl R0
; VM1G-NEXT:    sob R1, .LBB4_1
; VM1G-NEXT: .LBB4_2:
; VM1G-NEXT:    mov (SP)+, R1
; VM1G-NEXT:    rts PC
;
; VM1G0-LABEL: vm1g_shl:
; VM1G0:       ; %bb.0:
; VM1G0-NEXT:    mov R1, -(SP)
; VM1G0-NEXT:    sub #4, SP
; VM1G0-NEXT:    mov R0, R1
; VM1G0-NEXT:    mov 10(SP), R0
; VM1G0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; VM1G0-NEXT:    mov R0, R1
; VM1G0-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; VM1G0-NEXT:    tst R0
; VM1G0-NEXT:    beq .LBB4_2
; VM1G0-NEXT: .LBB4_1:
; VM1G0-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; VM1G0-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; VM1G0-NEXT:    asl R1
; VM1G0-NEXT:    dec R0
; VM1G0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; VM1G0-NEXT:    mov R0, R1
; VM1G0-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; VM1G0-NEXT:    tst R0
; VM1G0-NEXT:    bne .LBB4_1
; VM1G0-NEXT: .LBB4_2:
; VM1G0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; VM1G0-NEXT:    add #4, SP
; VM1G0-NEXT:    mov (SP)+, R1
; VM1G0-NEXT:    rts PC
  %p = shl i16 %a, %n
  ret i16 %p
}

; На generic: в обоих функциях с умножением — по вызову __mulhi3 (COUNT-N —
; «не менее N», поэтому NOT после него — точное число), ни одной
; команды mul и div/ash/ashc (деление и сдвиг — libcalls).
; GENERIC-LABEL: vm1g_mul:
; GENERIC-COUNT-2: jsr PC, __mulhi3
; GENERIC-NOT:    jsr PC, __mulhi3
; GENERIC-NOT:    mul{{ }}
; GENERIC-NOT:    {{^[[:space:]]+(div|ash|ashc)[[:space:]]}}
; GENERIC-LABEL: vm1g_shl:
; GENERIC-NOT:    mul{{ }}
; На vm1g (обе ступени): ни __mulhi3, ни команд div/ash/ashc.
; NEG-LABEL: vm1g_mul:
; NEG-NOT:   jsr PC, __mulhi3
; NEG-NOT:   {{^[[:space:]]+(div|ash|ashc)[[:space:]]}}
; NEG-LABEL: vm1g_shl:
; NEG-NOT:   jsr PC, __mulhi3
; NEG-NOT:   {{^[[:space:]]+(div|ash|ashc)[[:space:]]}}

; Байты (round-trip; из реального objdump с --mcpu=vm1g): на vm1g команда MUL
; есть (код операции 070RSS), деление — libcall.
; OBJ: <vm1g_mul>:
; OBJ: 80 1d 04 00   mov 4(SP), R0
; OBJ-NEXT: 40 70   mul R0, R1
; OBJ: <vm1g_mulc>:
; OBJ: 57 70 03 00   mul #3, R1
; OBJ: <vm1g_div>:
; OBJ: 81 11   mov SP, R1
; OBJ-NEXT: 82 1d 08 00   mov 10(SP), R2
; OBJ-NEXT: 89 10   mov R2, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3

; e_flags: MUL без EIS (то же — cpu-flags.ll): три строки флагов
; сразу после «Flags [» (NEXT), за ними — ни одного флага EF_PDP11_*
; (ни EIS, ни FIS, ни чего ещё).
; FLAGS: Flags [ (0x1C)
; FLAGS-NEXT: EF_PDP11_MUL (0x8)
; FLAGS-NEXT: EF_PDP11_MXPS (0x4)
; FLAGS-NEXT: EF_PDP11_VM1 (0x10)
; FLAGS-NOT: EF_PDP11_
