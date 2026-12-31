; Вращения i16 (PDP11.md §7.4, §8.1; шаг E3.10, дополнен E3.11). До E3.10
; узлы ROTL/ROTR i16 оставались «легальными» без паттерна: «Cannot select:
; i16 = rotl» для llvm.fshl.i16(x, x, n) и идиомы «or (shl x,1), (lshr
; x,15)» (дефект, найденный на E3.9, sec. 4.5). Теперь ROTL/ROTR — Custom.
;
; Что закреплено (обоими процессорами — префиксы CHECK/OPT и EIS):
;   * ROTL: n = 1..3 — «(asl R; adc R) x n» (ASL выносит бит 15 в C, ADC
;     вносит его в бит 0); n = 8 — «swab R»; n = 9..11 — «swab R» + (n - 8)
;     шагов; n = 13..15 — противоположное направление на 16 - n;
;   * ROTR: n = 1..3 — «mov R,t; (clc; ror t; ror R) x n» (ROR — 17-битный
;     сдвиг ЧЕРЕЗ C: перед каждым шагом C = текущий бит 0, его даёт ROR копии;
;     цепочка из n ROR — НЕ вращение на n); n = 8, 9..11, 13..15 — аналогично;
;   * n = 4..7, 12 без EIS — цикл SOB (E3.11): «mov #n,Rc; [mov R,t;]
;     1: <тело>; sob Rc,1b», тело — шаг E3.10 («asl; adc» / «clc; ror t;
;     ror R»; копия t для вращения вправо — та же, что в шаге на 1..3);
;   * n = 4..15 при +eis — «mov R,Rodd; ashc #n,Rodd; mov Rodd,R» (ASHC с
;     нечётным регистром — 16-битное вращение одного регистра, §1.4 п.5;
;     счётчик ROTR = -n), кроме rotr 15 = rotl 1 (2 слова против 3);
;   * идиомы «or (shl x,c1), (lshr x,c2)», c1 + c2 = 16 — DAGCombiner
;     сворачивает в ROTL/ROTR до легализации;
;   * переменная величина (E3.11): без EIS — «mov Rc,n; bic #177760,Rc;
;     [mov R,t;] tst Rc; beq 2f; 1: <тело>; sob Rc,1b; 2:» (величина по
;     модулю 16, проверка нуля); при +eis — «mov R,Rodd; [neg Rc;]
;     ashc Rc,Rodd; mov Rodd,R» (без маски: счётчик — младшие 6 бит со
;     знаком, для нечётного R каждый шаг — вращение, итог зависит от n
;     mod 16);
;   * настоящий funnel shift с разными операндами — generic-раскладка
;     (FSHL/FSHR — Expand: два сдвига i16, с E3.11 — циклы/ash),
;     i8/i32/i64 — generic (тип нелегален);
;   * величина 16 — по модулю ширины: тождество.
; Симулятор: e311-sim.py (и с --feat "-mattr=+eis").

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; EIS (+eis): вращения 4..15 — «mov R,Rodd; ashc #n,Rodd»; переменные —
; «mov R,Rodd; ashc Rc,Rodd» (rotr — с «neg Rc»).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; Двойная проверка синтаксиса: ОБА CPU (вращения командами базового набора
; собираются и без EIS; ASHC — только с +eis).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.eis.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o > %t.eis.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o | FileCheck %s --check-prefix=OBJE
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.eis.o %t.eis.s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o | diff --strip-trailing-cr - %t.eis.dis
; MIR после ISel (-O2, оба пайплайна): инструкции (циклы раскрыты).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @llvm.fshl.i16(i16, i16, i16)
declare i16 @llvm.fshr.i16(i16, i16, i16)
declare i8 @llvm.fshl.i8(i8, i8, i8)
declare i32 @llvm.fshl.i32(i32, i32, i32)
declare i64 @llvm.fshr.i64(i64, i64, i64)

define i16 @rotl_c1(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 1)
  ret i16 %r
}
; CHECK-LABEL: rotl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c1>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c1>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c2(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 2)
  ret i16 %r
}
; CHECK-LABEL: rotl_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c2>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c2>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c3(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 3)
  ret i16 %r
}
; CHECK-LABEL: rotl_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c3>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c3>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADC_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c4(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 4)
  ret i16 %r
}
; CHECK-LABEL: rotl_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_1:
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
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB3_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #4, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl_c4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c4>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 04 00  ashc #4, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c5(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 5)
  ret i16 %r
}
; CHECK-LABEL: rotl_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_1:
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
; CHECK-NEXT:    bne .LBB4_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB4_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB4_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #5, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c5>:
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl_c5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c5>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 05 00  ashc #5, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c6(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 6)
  ret i16 %r
}
; CHECK-LABEL: rotl_c6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB5_1:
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
; CHECK-NEXT:    bne .LBB5_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #6, R1
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB5_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c6:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #6, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c6>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl_c6+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c6>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 06 00  ashc #6, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c6
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c7(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 7)
  ret i16 %r
}
; CHECK-LABEL: rotl_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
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

; OPT-LABEL: rotl_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB6_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB6_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c7:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #7, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl_c7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c7>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 07 00  ashc #7, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c8(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 8)
  ret i16 %r
}
; CHECK-LABEL: rotl_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    swab R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c8>:
; OBJE: c0 00        swab R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c9(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 9)
  ret i16 %r
}
; CHECK-LABEL: rotl_c9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c9:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c9:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #11, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c9>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c9>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 09 00  ashc #11, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADC_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c10(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 10)
  ret i16 %r
}
; CHECK-LABEL: rotl_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c10:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #12, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c10>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c10>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0a 00  ashc #12, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADC_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADC_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c11(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 11)
  ret i16 %r
}
; CHECK-LABEL: rotl_c11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c11:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c11:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #13, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c11>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c11>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0b 00  ashc #13, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADC_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADC_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c12(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 12)
  ret i16 %r
}
; CHECK-LABEL: rotl_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_1:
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
; CHECK-NEXT:    bne .LBB11_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB11_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB11_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #14, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl_c12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c12>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0c 00  ashc #14, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c13(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 13)
  ret i16 %r
}
; CHECK-LABEL: rotl_c13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c13:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c13:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #15, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c13>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0d 00  ashc #15, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c14(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 14)
  ret i16 %r
}
; CHECK-LABEL: rotl_c14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c14:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #16, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c14>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0e 00  ashc #16, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c15(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 15)
  ret i16 %r
}
; CHECK-LABEL: rotl_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #17, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_c15>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_c15>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0f 00  ashc #17, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c1(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 1)
  ret i16 %r
}
; CHECK-LABEL: rotr_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c1>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c1>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c2(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 2)
  ret i16 %r
}
; CHECK-LABEL: rotr_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c2>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c2>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c3(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 3)
  ret i16 %r
}
; CHECK-LABEL: rotr_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c3>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c3>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c4(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 4)
  ret i16 %r
}
; CHECK-LABEL: rotr_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB18_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB18_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-4, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: eb 02        bne {{[0-7]+}} <rotr_c4+0x1c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c4>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 fc ff  ashc #177774, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c5(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 5)
  ret i16 %r
}
; CHECK-LABEL: rotr_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB19_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB19_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB19_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB19_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-5, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: eb 02        bne {{[0-7]+}} <rotr_c5+0x1c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c5>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 fb ff  ashc #177773, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c6(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 6)
  ret i16 %r
}
; CHECK-LABEL: rotr_c6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB20_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB20_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #6, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB20_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB20_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c6:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-6, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c6>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: eb 02        bne {{[0-7]+}} <rotr_c6+0x1c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c6>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 fa ff  ashc #177772, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c6
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c7(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 7)
  ret i16 %r
}
; CHECK-LABEL: rotr_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB21_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB21_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB21_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB21_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c7:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-7, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: eb 02        bne {{[0-7]+}} <rotr_c7+0x1c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c7>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f9 ff  ashc #177771, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c8(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 8)
  ret i16 %r
}
; CHECK-LABEL: rotr_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    swab R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c8>:
; OBJE: c0 00        swab R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c9(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 9)
  ret i16 %r
}
; CHECK-LABEL: rotr_c9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c9:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    swab R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c9:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-11, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c9>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c9>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f7 ff  ashc #177767, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rr [[V1]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c10(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 10)
  ret i16 %r
}
; CHECK-LABEL: rotr_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    swab R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c10:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-12, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c10>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c10>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f6 ff  ashc #177766, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rr [[V1]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c11(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 11)
  ret i16 %r
}
; CHECK-LABEL: rotr_c11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c11:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    swab R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c11:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-13, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c11>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c11>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f5 ff  ashc #177765, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rr [[V1]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c12(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 12)
  ret i16 %r
}
; CHECK-LABEL: rotr_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB26_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB26_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB26_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB26_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-14, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: eb 02        bne {{[0-7]+}} <rotr_c12+0x1c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c12>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f4 ff  ashc #177764, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c13(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 13)
  ret i16 %r
}
; CHECK-LABEL: rotr_c13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c13:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c13:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-15, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c13>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c13>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f3 ff  ashc #177763, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADC_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c14(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 14)
  ret i16 %r
}
; CHECK-LABEL: rotr_c14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c14:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c14:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #-16, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c14>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c14>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 f2 ff  ashc #177762, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c15(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 15)
  ret i16 %r
}
; CHECK-LABEL: rotr_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c15>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c15>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


; --- идиомы «or (shl x,c1), (lshr x,c2)» --------------------------------------
define i16 @rotl_idiom_1(i16 %x) nounwind {
  %a = shl i16 %x, 1
  %b = lshr i16 %x, 15
  %r = or i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: rotl_idiom_1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_idiom_1:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_idiom_1:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_idiom_1>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_idiom_1>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_idiom_1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_idiom_4(i16 %x) nounwind {
  %a = lshr i16 %x, 4
  %b = shl i16 %x, 12
  %r = or i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: rotr_idiom_4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB31_1:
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
; CHECK-NEXT:    bne .LBB31_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_idiom_4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB31_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB31_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_idiom_4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #14, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_idiom_4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotr_idiom_4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_idiom_4>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 0c 00  ashc #14, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_idiom_4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_idiom_9(i16 %x) nounwind {
  %a = shl i16 %x, 9
  %b = lshr i16 %x, 7
  %r = or i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: rotl_idiom_9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_idiom_9:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_idiom_9:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ashc #11, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_idiom_9>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_idiom_9>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 57 76 09 00  ashc #11, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_idiom_9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SWAB_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADC_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_idiom_13(i16 %x) nounwind {
  %a = lshr i16 %x, 13
  %b = shl i16 %x, 3
  %r = or i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: rotr_idiom_13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_idiom_13:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_idiom_13:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_idiom_13>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_idiom_13>:
; OBJE: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_idiom_13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADC_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


; --- настоящие funnel shift с разными операндами: generic-раскладка -----------
define i16 @fshl_two_c4(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %y, i16 4)
  ret i16 %r
}
; CHECK-LABEL: fshl_two_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB34_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB34_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB34_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB34_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshl_two_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov #14, R2
; OPT-NEXT: .LBB34_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R2, .LBB34_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #4, R2
; OPT-NEXT: .LBB34_3:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R2, .LBB34_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: fshl_two_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash #-14, R1
; EIS-NEXT:    bic #177760, R1
; EIS-NEXT:    ash #4, R0
; EIS-NEXT:    bis R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <fshl_two_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <fshl_two_c4+0x1a>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <fshl_two_c4+0x4a>
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <fshl_two_c4>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 57 74 f4 ff  ash #177764, R1
; OBJE-NEXT: c1 45 f0 ff  bic #177760, R1
; OBJE-NEXT: 17 74 04 00  ash #4, R0
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: fshl_two_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V6]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V7:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V7]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V9]]:gr16alloc = ASL_r [[V8]], implicit-def $psw
; MIR-NEXT:  [[V11]]:gr16alloc = DEC_r [[V10]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V11]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V12:%[0-9]+]]:gr16alloc = BIS_rr [[V9]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0


define i16 @fshr_two_c12(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %y, i16 12)
  ret i16 %r
}
; CHECK-LABEL: fshr_two_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB35_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB35_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB35_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB35_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshr_two_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov #14, R2
; OPT-NEXT: .LBB35_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R2, .LBB35_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #4, R2
; OPT-NEXT: .LBB35_3:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R2, .LBB35_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: fshr_two_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash #-14, R1
; EIS-NEXT:    bic #177760, R1
; EIS-NEXT:    ash #4, R0
; EIS-NEXT:    bis R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <fshr_two_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <fshr_two_c12+0x1a>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <fshr_two_c12+0x4a>
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <fshr_two_c12>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 57 74 f4 ff  ash #177764, R1
; OBJE-NEXT: c1 45 f0 ff  bic #177760, R1
; OBJE-NEXT: 17 74 04 00  ash #4, R0
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: fshr_two_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V6]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V7:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V7]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V9]]:gr16alloc = ASL_r [[V8]], implicit-def $psw
; MIR-NEXT:  [[V11]]:gr16alloc = DEC_r [[V10]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V11]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V12:%[0-9]+]]:gr16alloc = BIS_rr [[V9]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0


define i16 @fshl_two_c1(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %y, i16 1)
  ret i16 %r
}
; CHECK-LABEL: fshl_two_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    bic #177776, R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshl_two_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R1
; OPT-NEXT:    bic #177776, R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: fshl_two_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R1
; EIS-NEXT:    bic #177776, R1
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <fshl_two_c1>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c1 45 fe ff  bic #177776, R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <fshl_two_c1>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: c1 45 fe ff  bic #177776, R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: fshl_two_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRL16 killed [[V1]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- переменная величина: цикл SOB / ashc по нечётному регистру (E3.11) -------
define i16 @rotl_v(i16 %x, i16 %n) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: rotl_v:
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
; CHECK-NEXT:    beq .LBB37_2
; CHECK-NEXT: .LBB37_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB37_1
; CHECK-NEXT: .LBB37_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bic #177760, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB37_2
; OPT-NEXT: .LBB37_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    sob R1, .LBB37_1
; OPT-NEXT: .LBB37_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    ashc R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <rotl_v+0x3a>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <rotl_v+0x1e>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 40 76        ashc R0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65520, implicit-def $psw
; MIR-NEXT:  BRCC_r 374, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ADC_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V6]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_v(i16 %x, i16 %n) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: rotr_v:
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
; CHECK-NEXT:    beq .LBB38_2
; CHECK-NEXT: .LBB38_1:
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
; CHECK-NEXT:    bne .LBB38_1
; CHECK-NEXT: .LBB38_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    bic #177760, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB38_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB38_2:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB38_2
; OPT-NEXT: .LBB38_3:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    neg R0
; EIS-NEXT:    ashc R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_v>:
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
; OBJ-NEXT: 13 03        beq {{[0-7]+}} <rotr_v+0x4c>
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
; OBJ-NEXT: ed 02        bne {{[0-7]+}} <rotr_v+0x26>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 00 0b        neg R0
; OBJE-NEXT: 40 76        ashc R0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65520, implicit-def $psw
; MIR-NEXT:  BRCC_r 374, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8]]:gr16alloc = DEC_r [[V7]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V8]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


define i16 @fshl_two_v(i16 %x, i16 %y, i16 %n) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %y, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: fshl_two_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    bic R2, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB39_2
; CHECK-NEXT: .LBB39_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB39_1
; CHECK-NEXT: .LBB39_2:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177760, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB39_4
; CHECK-NEXT: .LBB39_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB39_3
; CHECK-NEXT: .LBB39_4:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshl_two_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov #17, R3
; OPT-NEXT:    bic R2, R3
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB39_2
; OPT-NEXT: .LBB39_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R3, .LBB39_1
; OPT-NEXT: .LBB39_2:
; OPT-NEXT:    bic #177760, R2
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB39_4
; OPT-NEXT: .LBB39_3:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R2, .LBB39_3
; OPT-NEXT: .LBB39_4:
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: fshl_two_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R1
; EIS-NEXT:    mov #17, R4
; EIS-NEXT:    bic R1, R4
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    clr R2
; EIS-NEXT:    neg R4
; EIS-NEXT:    ashc R4, R2
; EIS-NEXT:    bic #177760, R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    bis R3, R0
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <fshl_two_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: 80 40        bic R2, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <fshl_two_v+0x4c>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <fshl_two_v+0x30>
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <fshl_two_v+0x88>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <fshl_two_v+0x6e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <fshl_two_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: c1 15 0f 00  mov #17, R1
; OBJE-NEXT: 81 40        bic R2, R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 04 0a        clr R4
; OBJE-NEXT: c5 10        mov R3, R5
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 01 77        ashc R1, R4
; OBJE-NEXT: 41 11        mov R5, R1
; OBJE-NEXT: c2 45 f0 ff  bic #177760, R2
; OBJE-NEXT: 02 74        ash R2, R0
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: fshl_two_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = BIC_rr [[V2]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SRL16 killed [[V4]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V10:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V7]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65520, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V11]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V11]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V13]]:gr16alloc = ASL_r [[V12]], implicit-def $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V16:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = BIS_rr [[V16]], killed [[V10]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V17]]
; MIR-NEXT:  RET implicit $r0


; --- величина по модулю ширины: тождество -------------------------------------
define i16 @rot_c16(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 16)
  ret i16 %r
}
; CHECK-LABEL: rot_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC

; OPT-LABEL: rot_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC

; EIS-LABEL: rot_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rot_c16>:
; OBJ: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rot_c16>:
; OBJE: 87 00        rts PC

; MIR-LABEL: name: rot_c16
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c0(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 0)
  ret i16 %r
}
; CHECK-LABEL: rotr_c0:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c0:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_c0:
; EIS:       ; %bb.0:
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_c0>:
; OBJ: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_c0>:
; OBJE: 87 00        rts PC

; MIR-LABEL: name: rotr_c0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  RET implicit $r0


; --- исходник жив дальше: результат в другом регистре -------------------------
define i16 @rotl_live(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 3)
  %s = xor i16 %x, %y
  %t = add i16 %r, %s
  ret i16 %t
}
; CHECK-LABEL: rotl_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    xor R0, R1
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    adc R0
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 81 78        xor R2, R1
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = XOR_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADC_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADC_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V8]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_live(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 2)
  %s = sub i16 %x, %y
  %t = or i16 %r, %s
  ret i16 %t
}
; CHECK-LABEL: rotr_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    sub R2, R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R0
; EIS-NEXT:    bis R1, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 43 10        mov R1, R3
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 e0        sub R2, R1
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SUB_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rr [[V0]], implicit-def $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V7]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0


; --- в цикле ------------------------------------------------------------------
; Вращение в цикле (E3.10): вращаемая величина ВЫЧИСЛЕНА в блоке (%t =
; %i + %x), а не пришла извне. У внешнего значения (аргумент/phi) builder
; строит СВОЙ CopyFromReg на каждое чтение (getValue не кэширует vreg-копии
; между чтениями), два узла не сводятся в один, и свёртка «fshl(x,x,c) ->
; rotl» (N0 == N1) зависит от того, схлопнул ли их CSE конкретной сборки:
; MSVC-контроль сворачивает в (asl; adc), clang64-Debug оставляет
; generic-раскладку (обе верны; найдено стендом E3.10). Вычисленная в
; блоке величина лежит в NodeMap одним узлом — свёртка стабильна.
define i16 @rot_loop(i16 %x, i16 %n) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %t = add i16 %i, %x
  %s = call i16 @llvm.fshl.i16(i16 %t, i16 %t, i16 1)
  %anext = xor i16 %s, %acc
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, %n
  br i1 %cc, label %loop, label %exit
exit:
  ret i16 %anext
}
; CHECK-LABEL: rot_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB44_1
; CHECK-NEXT: .LBB44_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB44_1
; CHECK-NEXT:    br .LBB44_2
; CHECK-NEXT: .LBB44_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rot_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT: .LBB44_1:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    add R3, R4
; OPT-NEXT:    asl R4
; OPT-NEXT:    adc R4
; OPT-NEXT:    xor R4, R0
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blt .LBB44_1
; OPT-NEXT:       ; %bb.2:                                ; %exit
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rot_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov R0, R3
; EIS-NEXT: .LBB44_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    mov R1, R4
; EIS-NEXT:    add R3, R4
; EIS-NEXT:    asl R4
; EIS-NEXT:    adc R4
; EIS-NEXT:    xor R4, R0
; EIS-NEXT:    add #1, R3
; EIS-NEXT:    cmp R3, R2
; EIS-NEXT:    blt .LBB44_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rot_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <rot_loop+0x28>
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 84 1d 02 00  mov 2(SP), R4
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 02 61        add R4, R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: e8 05        blt {{[0-7]+}} <rot_loop+0x28>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <rot_loop+0x5a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rot_loop>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJE-NEXT: 00 01        br {{[0-7]+}} <rot_loop+0x28>
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 84 1d 02 00  mov 2(SP), R4
; OBJE-NEXT: 02 10        mov R0, R2
; OBJE-NEXT: 02 61        add R4, R2
; OBJE-NEXT: c2 0c        asl R2
; OBJE-NEXT: 42 0b        adc R2
; OBJE-NEXT: c2 78        xor R3, R2
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: c0 65 01 00  add #1, R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 01 20        cmp R0, R1
; OBJE-NEXT: e8 05        blt {{[0-7]+}} <rot_loop+0x28>
; OBJE-NEXT: 00 01        br {{[0-7]+}} <rot_loop+0x5a>
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rot_loop
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ASL_r [[V7]], implicit-def $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADC_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = XOR_rr [[V9]], [[V5]], implicit-def dead $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ADD_ir [[V3]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 398, [[V4]], [[V2]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


; --- другие типы: generic (тип нелегален) — как до E3.10 ----------------------
define i8 @rotl8_c3(i8 %x) nounwind {
  %r = call i8 @llvm.fshl.i8(i8 %x, i8 %x, i8 3)
  ret i8 %r
}
; CHECK-LABEL: rotl8_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    bic #177437, R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB45_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB45_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl8_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    bic #177437, R1
; OPT-NEXT:    mov #5, R2
; OPT-NEXT: .LBB45_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R2, .LBB45_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl8_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    bic #177437, R0
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    bis R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl8_c3>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 45 1f ff  bic #177437, R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <rotl8_c3+0x22>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl8_c3>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: c1 45 1f ff  bic #177437, R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 57 74 fb ff  ash #177773, R1
; OBJE-NEXT: c1 45 00 f8  bic #174000, R1
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl8_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65311, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V1]], killed [[V5]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0


define i32 @rotl32_c5(i32 %x) nounwind {
  %r = call i32 @llvm.fshl.i32(i32 %x, i32 %x, i32 5)
  ret i32 %r
}
; CHECK-LABEL: rotl32_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB46_1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB46_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB46_3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB46_3
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl32_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    swab R2
; OPT-NEXT:    bic #177400, R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov #5, R4
; OPT-NEXT:    mov R3, R0
; OPT-NEXT: .LBB46_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R4, .LBB46_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    swab R2
; OPT-NEXT:    bic #177400, R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    mov #5, R3
; OPT-NEXT: .LBB46_3:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R3, .LBB46_3
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl32_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    ash #-13, R2
; EIS-NEXT:    bic #177740, R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    ash #5, R0
; EIS-NEXT:    bis R2, R0
; EIS-NEXT:    mov R3, R2
; EIS-NEXT:    ash #-13, R2
; EIS-NEXT:    bic #177740, R2
; EIS-NEXT:    ash #5, R1
; EIS-NEXT:    bis R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl32_c5>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <rotl32_c5+0x3a>
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <rotl32_c5+0x90>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 81 50        bis R2, R1
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl32_c5>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 43 10        mov R1, R3
; OBJE-NEXT: d7 74 f5 ff  ash #177765, R3
; OBJE-NEXT: c3 45 e0 ff  bic #177740, R3
; OBJE-NEXT: 80 10        mov R2, R0
; OBJE-NEXT: 17 74 05 00  ash #5, R0
; OBJE-NEXT: c0 50        bis R3, R0
; OBJE-NEXT: 97 74 f5 ff  ash #177765, R2
; OBJE-NEXT: c2 45 e0 ff  bic #177740, R2
; OBJE-NEXT: 57 74 05 00  ash #5, R1
; OBJE-NEXT: 81 50        bis R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl32_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V7]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V5]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = SRL16 [[V2]], 11, implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V12]]:gr16alloc = ASL_r [[V11]], implicit-def $psw
; MIR-NEXT:  [[V14]]:gr16alloc = DEC_r [[V13]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V14]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V15:%[0-9]+]]:gr16alloc = BIS_rr [[V12]], killed [[V9]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  $r1 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


define i64 @rotr64_v(i64 %x, i64 %n) nounwind {
  %r = call i64 @llvm.fshr.i64(i64 %x, i64 %x, i64 %n)
  ret i64 %r
}
; CHECK-LABEL: rotr64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #140, SP
; CHECK-NEXT:    mov 162(SP), R0
; CHECK-NEXT:    mov 160(SP), R0
; CHECK-NEXT:    mov 156(SP), R0
; CHECK-NEXT:    mov 154(SP), R0
; CHECK-NEXT:    mov R0, 124(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 152(SP), R1
; CHECK-NEXT:    mov R1, 126(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 150(SP), R1
; CHECK-NEXT:    mov R1, 130(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 146(SP), R1
; CHECK-NEXT:    mov R1, 132(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 144(SP), R1
; CHECK-NEXT:    mov R1, 134(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177737, R0
; CHECK-NEXT:    mov R0, 136(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_1
; CHECK-NEXT:       ; %bb.55:
; CHECK-NEXT:    jmp .LBB47_40
; CHECK-NEXT: .LBB47_1:
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_2:
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 122(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 120(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_3
; CHECK-NEXT:       ; %bb.57:
; CHECK-NEXT:    jmp .LBB47_39
; CHECK-NEXT: .LBB47_3:
; CHECK-NEXT:    mov 130(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_4:
; CHECK-NEXT:    mov 124(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 116(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 112(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177757, R0
; CHECK-NEXT:    mov R0, 114(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_5
; CHECK-NEXT:       ; %bb.59:
; CHECK-NEXT:    jmp .LBB47_38
; CHECK-NEXT: .LBB47_5:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_6:
; CHECK-NEXT:    mov 124(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 110(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177760, R0
; CHECK-NEXT:    mov R0, 102(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_8
; CHECK-NEXT: .LBB47_7:
; CHECK-NEXT:    mov 106(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 104(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 104(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 106(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT: .LBB47_8:
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 104(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_9
; CHECK-NEXT:       ; %bb.61:
; CHECK-NEXT:    jmp .LBB47_37
; CHECK-NEXT: .LBB47_9:
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_10:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 74(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_11
; CHECK-NEXT:       ; %bb.63:
; CHECK-NEXT:    jmp .LBB47_36
; CHECK-NEXT: .LBB47_11:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_12:
; CHECK-NEXT:    mov 124(SP), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    bic R2, R0
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_14
; CHECK-NEXT: .LBB47_13:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_13
; CHECK-NEXT: .LBB47_14:
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 60(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 76(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_16
; CHECK-NEXT: .LBB47_15:
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_15
; CHECK-NEXT: .LBB47_16:
; CHECK-NEXT:    mov 136(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_17
; CHECK-NEXT:       ; %bb.65:
; CHECK-NEXT:    jmp .LBB47_35
; CHECK-NEXT: .LBB47_17:
; CHECK-NEXT:    mov 132(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_18:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_19
; CHECK-NEXT:       ; %bb.67:
; CHECK-NEXT:    jmp .LBB47_34
; CHECK-NEXT: .LBB47_19:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_20:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 42(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_22
; CHECK-NEXT: .LBB47_21:
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_21
; CHECK-NEXT: .LBB47_22:
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_24
; CHECK-NEXT: .LBB47_23:
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_23
; CHECK-NEXT: .LBB47_24:
; CHECK-NEXT:    mov 114(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_33
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    mov 112(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_26:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_28
; CHECK-NEXT: .LBB47_27:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_27
; CHECK-NEXT: .LBB47_28:
; CHECK-NEXT:    mov 102(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_30
; CHECK-NEXT: .LBB47_29:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_29
; CHECK-NEXT: .LBB47_30:
; CHECK-NEXT:    mov 62(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 100(SP), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_32
; CHECK-NEXT: .LBB47_31:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_31
; CHECK-NEXT: .LBB47_32:
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R4, R3
; CHECK-NEXT:    add #140, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB47_33:
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_26
; CHECK-NEXT: .LBB47_34:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.41:
; CHECK-NEXT:    jmp .LBB47_20
; CHECK-NEXT: .LBB47_35:
; CHECK-NEXT:    mov 126(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.43:
; CHECK-NEXT:    jmp .LBB47_18
; CHECK-NEXT: .LBB47_36:
; CHECK-NEXT:    mov 120(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.45:
; CHECK-NEXT:    jmp .LBB47_12
; CHECK-NEXT: .LBB47_37:
; CHECK-NEXT:    mov 130(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.47:
; CHECK-NEXT:    jmp .LBB47_10
; CHECK-NEXT: .LBB47_38:
; CHECK-NEXT:    mov 112(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 110(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.49:
; CHECK-NEXT:    jmp .LBB47_6
; CHECK-NEXT: .LBB47_39:
; CHECK-NEXT:    mov 134(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 116(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.51:
; CHECK-NEXT:    jmp .LBB47_4
; CHECK-NEXT: .LBB47_40:
; CHECK-NEXT:    mov 132(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 122(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.53:
; CHECK-NEXT:    jmp .LBB47_2

; OPT-LABEL: rotr64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov 30(SP), R4
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    bic #177737, R1
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT: .LBB47_2:
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov R2, R0
; OPT-NEXT: .LBB47_4:
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    mov 22(SP), R3
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_6
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov R2, R5
; OPT-NEXT: .LBB47_6:
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_8
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov R3, R2
; OPT-NEXT: .LBB47_8:
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    bic #177757, R1
; OPT-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_10
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB47_10:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB47_35
; OPT-NEXT:       ; %bb.11:
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB47_36
; OPT-NEXT: .LBB47_12:
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_14
; OPT-NEXT: .LBB47_13:
; OPT-NEXT:    mov R0, R5
; OPT-NEXT: .LBB47_14:
; OPT-NEXT:    mov #17, R0
; OPT-NEXT:    bic R4, R0
; OPT-NEXT:    mov R5, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB47_17
; OPT-NEXT:       ; %bb.15:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB47_16:
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    asl R2
; OPT-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sob R1, .LBB47_16
; OPT-NEXT: .LBB47_17:
; OPT-NEXT:    bic #177760, R4
; OPT-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_20
; OPT-NEXT:       ; %bb.18:
; OPT-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R1
; OPT-NEXT: .LBB47_19:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    sob R1, .LBB47_19
; OPT-NEXT: .LBB47_20:
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_23
; OPT-NEXT:       ; %bb.21:
; OPT-NEXT:    mov R4, R1
; OPT-NEXT: .LBB47_22:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R5
; OPT-NEXT:    sob R1, .LBB47_22
; OPT-NEXT: .LBB47_23:
; OPT-NEXT:    mov R5, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 4(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB47_26
; OPT-NEXT:       ; %bb.24:
; OPT-NEXT:    mov R0, R2
; OPT-NEXT: .LBB47_25:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R2, .LBB47_25
; OPT-NEXT: .LBB47_26:
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_29
; OPT-NEXT:       ; %bb.27:
; OPT-NEXT:    mov R4, R2
; OPT-NEXT: .LBB47_28:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R5
; OPT-NEXT:    sob R2, .LBB47_28
; OPT-NEXT: .LBB47_29:
; OPT-NEXT:    mov R5, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    asl R2
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB47_32
; OPT-NEXT:       ; %bb.30:
; OPT-NEXT:    mov R0, R5
; OPT-NEXT: .LBB47_31:
; OPT-NEXT:    asl R2
; OPT-NEXT:    sob R5, .LBB47_31
; OPT-NEXT: .LBB47_32:
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_37
; OPT-NEXT:       ; %bb.33:
; OPT-NEXT:    mov 6(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_34:
; OPT-NEXT:    clc
; OPT-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    ror R5
; OPT-NEXT:    mov R5, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    sob R4, .LBB47_34
; OPT-NEXT:    br .LBB47_38
; OPT-NEXT: .LBB47_35:
; OPT-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB47_12
; OPT-NEXT: .LBB47_36:
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB47_13
; OPT-NEXT:    br .LBB47_14
; OPT-NEXT: .LBB47_37:
; OPT-NEXT:    mov 6(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_38:
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R4
; OPT-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R1
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R3, R2
; OPT-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    asl R3
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB47_40
; OPT-NEXT: .LBB47_39:
; OPT-NEXT:    asl R3
; OPT-NEXT:    sob R0, .LBB47_39
; OPT-NEXT: .LBB47_40:
; OPT-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R3
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    add #12, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr64_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #32, SP
; EIS-NEXT:    mov 50(SP), R4
; EIS-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    bic #177737, R4
; EIS-NEXT:    mov 40(SP), R3
; EIS-NEXT:    mov R3, 24(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 44(SP), R1
; EIS-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_2
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov 24(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 26(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R3, R2
; EIS-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_2:
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_4
; EIS-NEXT:       ; %bb.3:
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    mov R3, 24(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_4:
; EIS-NEXT:    mov 46(SP), R5
; EIS-NEXT:    mov 42(SP), R1
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_6
; EIS-NEXT:       ; %bb.5:
; EIS-NEXT:    mov R5, R3
; EIS-NEXT: .LBB47_6:
; EIS-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_8
; EIS-NEXT:       ; %bb.7:
; EIS-NEXT:    mov R1, R5
; EIS-NEXT: .LBB47_8:
; EIS-NEXT:    mov 22(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    bic #177757, R4
; EIS-NEXT:    mov R5, R1
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_10
; EIS-NEXT:       ; %bb.9:
; EIS-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:       ; kill: def $r1 killed $r1 killed $r0_r1 def $r0_r1
; EIS-NEXT: .LBB47_10:
; EIS-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_12
; EIS-NEXT:       ; %bb.11:
; EIS-NEXT:    mov R5, R3
; EIS-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_12:
; EIS-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_14
; EIS-NEXT:       ; %bb.13:
; EIS-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:       ; kill: def $r3 killed $r3 killed $r2_r3 def $r2_r3
; EIS-NEXT:    mov R3, 24(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 26(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_14:
; EIS-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_16
; EIS-NEXT:       ; %bb.15:
; EIS-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, R3
; EIS-NEXT: .LBB47_16:
; EIS-NEXT:    mov #17, R4
; EIS-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    bic R0, R4
; EIS-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R3, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    ash R4, R1
; EIS-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R0, R4
; EIS-NEXT:    bic #177760, R4
; EIS-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    clr R0
; EIS-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R4, R5
; EIS-NEXT:    mov R4, 22(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    neg R5
; EIS-NEXT:    mov 24(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 26(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    ashc R5, R0
; EIS-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    bis R5, R1
; EIS-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    clr R2
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    neg R1
; EIS-NEXT:    ashc R1, R2
; EIS-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    bis R3, R0
; EIS-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    clr R4
; EIS-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    neg R2
; EIS-NEXT:    ashc R2, R4
; EIS-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    asl R2
; EIS-NEXT:    mov 20(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    ash R3, R2
; EIS-NEXT:    bis R5, R2
; EIS-NEXT:    clr R0
; EIS-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    neg R3
; EIS-NEXT:    ashc R3, R0
; EIS-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 26(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R5, R3
; EIS-NEXT:    asl R3
; EIS-NEXT:    mov 20(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    ash R4, R3
; EIS-NEXT:    bis R1, R3
; EIS-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS-NEXT:    add #32, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 60 00  sub #140, SP
; OBJ-NEXT: 80 1d 72 00  mov 162(SP), R0
; OBJ-NEXT: 80 1d 70 00  mov 160(SP), R0
; OBJ-NEXT: 80 1d 6e 00  mov 156(SP), R0
; OBJ-NEXT: 80 1d 6c 00  mov 154(SP), R0
; OBJ-NEXT: 36 10 54 00  mov R0, 124(SP)
; OBJ-NEXT: 81 1d 6a 00  mov 152(SP), R1
; OBJ-NEXT: 76 10 56 00  mov R1, 126(SP)
; OBJ-NEXT: 81 1d 68 00  mov 150(SP), R1
; OBJ-NEXT: 76 10 58 00  mov R1, 130(SP)
; OBJ-NEXT: 81 1d 66 00  mov 146(SP), R1
; OBJ-NEXT: 76 10 5a 00  mov R1, 132(SP)
; OBJ-NEXT: 81 1d 64 00  mov 144(SP), R1
; OBJ-NEXT: 76 10 5c 00  mov R1, 134(SP)
; OBJ-NEXT: c0 45 df ff  bic #177737, R0
; OBJ-NEXT: 36 10 5e 00  mov R0, 136(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x4a>
; OBJ-NEXT: 77 00 26 03  jmp {{[0-7]+}} <rotr64_v+0x370>
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 52 00  mov R0, 122(SP)
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 81 1d 52 00  mov 122(SP), R1
; OBJ-NEXT: 76 10 50 00  mov R1, 120(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x66>
; OBJ-NEXT: 77 00 fe 02  jmp {{[0-7]+}} <rotr64_v+0x364>
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 76 10 4a 00  mov R1, 112(SP)
; OBJ-NEXT: c0 45 ef ff  bic #177757, R0
; OBJ-NEXT: 36 10 4c 00  mov R0, 114(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x8a>
; OBJ-NEXT: 77 00 ce 02  jmp {{[0-7]+}} <rotr64_v+0x358>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 40 00  mov R1, 100(SP)
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 36 10 42 00  mov R0, 102(SP)
; OBJ-NEXT: 76 10 44 00  mov R1, 104(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 46 00  mov R1, 106(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <rotr64_v+0xd0>
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 44 00  mov R1, 104(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 46 00  mov R1, 106(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <rotr64_v+0xb4>
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 81 1d 44 00  mov 104(SP), R1
; OBJ-NEXT: 76 10 3e 00  mov R1, 76(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0xe4>
; OBJ-NEXT: 77 00 68 02  jmp {{[0-7]+}} <rotr64_v+0x34c>
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJ-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x100>
; OBJ-NEXT: 77 00 40 02  jmp {{[0-7]+}} <rotr64_v+0x340>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 82 1d 54 00  mov 124(SP), R2
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 30 00  mov R0, 60(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: 80 40        bic R2, R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 76 10 34 00  mov R1, 64(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 36 00  mov R1, 66(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <rotr64_v+0x14a>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 34 00  mov R1, 64(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 36 00  mov R1, 66(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <rotr64_v+0x130>
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 81 1d 30 00  mov 60(SP), R1
; OBJ-NEXT: 83 1d 3e 00  mov 76(SP), R3
; OBJ-NEXT: 82 1d 34 00  mov 64(SP), R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 2a 00  mov R2, 52(SP)
; OBJ-NEXT: 76 10 2c 00  mov R1, 54(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <rotr64_v+0x18a>
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 2c 00  mov R1, 54(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <rotr64_v+0x16e>
; OBJ-NEXT: 80 1d 5e 00  mov 136(SP), R0
; OBJ-NEXT: 81 1d 2c 00  mov 54(SP), R1
; OBJ-NEXT: 76 10 28 00  mov R1, 50(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x19e>
; OBJ-NEXT: 77 00 96 01  jmp {{[0-7]+}} <rotr64_v+0x334>
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 76 10 24 00  mov R1, 44(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x1ba>
; OBJ-NEXT: 77 00 6e 01  jmp {{[0-7]+}} <rotr64_v+0x328>
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJ-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 20 00  mov R1, 40(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <rotr64_v+0x1f8>
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 20 00  mov R1, 40(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <rotr64_v+0x1de>
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 83 1d 28 00  mov 50(SP), R3
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 16 00  mov R2, 26(SP)
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <rotr64_v+0x238>
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <rotr64_v+0x21c>
; OBJ-NEXT: 80 1d 4c 00  mov 114(SP), R0
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 6b 03        beq {{[0-7]+}} <rotr64_v+0x31e>
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <rotr64_v+0x286>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <rotr64_v+0x26c>
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <rotr64_v+0x2c6>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <rotr64_v+0x2aa>
; OBJ-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJ-NEXT: 81 1d 40 00  mov 100(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <rotr64_v+0x300>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <rotr64_v+0x2e6>
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 03 51        bis R4, R3
; OBJ-NEXT: c6 65 60 00  add #140, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 94 01        br {{[0-7]+}} <rotr64_v+0x250>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 77 00 8e fe  jmp {{[0-7]+}} <rotr64_v+0x1c2>
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 36 10 26 00  mov R0, 46(SP)
; OBJ-NEXT: 77 00 66 fe  jmp {{[0-7]+}} <rotr64_v+0x1a6>
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 38 00  mov R0, 70(SP)
; OBJ-NEXT: 77 00 bc fd  jmp {{[0-7]+}} <rotr64_v+0x108>
; OBJ-NEXT: 80 1d 58 00  mov 130(SP), R0
; OBJ-NEXT: 36 10 3c 00  mov R0, 74(SP)
; OBJ-NEXT: 77 00 94 fd  jmp {{[0-7]+}} <rotr64_v+0xec>
; OBJ-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJ-NEXT: 36 10 48 00  mov R0, 110(SP)
; OBJ-NEXT: 77 00 2e fd  jmp {{[0-7]+}} <rotr64_v+0x92>
; OBJ-NEXT: 80 1d 5c 00  mov 134(SP), R0
; OBJ-NEXT: 36 10 4e 00  mov R0, 116(SP)
; OBJ-NEXT: 77 00 fe fc  jmp {{[0-7]+}} <rotr64_v+0x6e>
; OBJ-NEXT: 80 1d 5a 00  mov 132(SP), R0
; OBJ-NEXT: 36 10 52 00  mov R0, 122(SP)
; OBJ-NEXT: 77 00 d6 fc  jmp {{[0-7]+}} <rotr64_v+0x52>

; OBJE-LABEL: {{[0-9a-f]+}} <rotr64_v>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 36 00  sub #66, SP
; OBJE-NEXT: 80 1d 4a 00  mov 112(SP), R0
; OBJE-NEXT: 80 1d 48 00  mov 110(SP), R0
; OBJE-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJE-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJE-NEXT: 36 10 2a 00  mov R0, 52(SP)
; OBJE-NEXT: 81 1d 42 00  mov 102(SP), R1
; OBJE-NEXT: 76 10 2c 00  mov R1, 54(SP)
; OBJE-NEXT: 81 1d 40 00  mov 100(SP), R1
; OBJE-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJE-NEXT: 81 1d 3e 00  mov 76(SP), R1
; OBJE-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJE-NEXT: 81 1d 3c 00  mov 74(SP), R1
; OBJE-NEXT: 76 10 32 00  mov R1, 62(SP)
; OBJE-NEXT: c0 45 df ff  bic #177737, R0
; OBJE-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x4c>
; OBJE-NEXT: 77 00 b6 01  jmp {{[0-7]+}} <rotr64_v+0x202>
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJE-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJE-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJE-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x68>
; OBJE-NEXT: 77 00 8e 01  jmp {{[0-7]+}} <rotr64_v+0x1f6>
; OBJE-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJE-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJE-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJE-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJE-NEXT: 76 10 20 00  mov R1, 40(SP)
; OBJE-NEXT: c0 45 ef ff  bic #177757, R0
; OBJE-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0x8c>
; OBJE-NEXT: 77 00 5e 01  jmp {{[0-7]+}} <rotr64_v+0x1ea>
; OBJE-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJE-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJE-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJE-NEXT: 36 11 18 00  mov R4, 30(SP)
; OBJE-NEXT: c1 45 f0 ff  bic #177760, R1
; OBJE-NEXT: 76 10 1a 00  mov R1, 32(SP)
; OBJE-NEXT: 02 0a        clr R2
; OBJE-NEXT: 03 11        mov R4, R3
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 81 76        ashc R1, R2
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne {{[0-7]+}} <rotr64_v+0xc2>
; OBJE-NEXT: 77 00 1c 01  jmp {{[0-7]+}} <rotr64_v+0x1de>
; OBJE-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJE-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJE-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJE-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJE-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 7d 03        beq {{[0-7]+}} <rotr64_v+0x1d4>
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJE-NEXT: 83 1d 1c 00  mov 34(SP), R3
; OBJE-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJE-NEXT: 84 1d 12 00  mov 22(SP), R4
; OBJE-NEXT: 02 11        mov R4, R2
; OBJE-NEXT: c2 0c        asl R2
; OBJE-NEXT: c5 15 0f 00  mov #17, R5
; OBJE-NEXT: 05 40        bic R0, R5
; OBJE-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJE-NEXT: 76 11 0c 00  mov R5, 14(SP)
; OBJE-NEXT: 85 74        ash R5, R2
; OBJE-NEXT: c2 50        bis R3, R2
; OBJE-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJE-NEXT: 02 0a        clr R2
; OBJE-NEXT: 03 11        mov R4, R3
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 81 76        ashc R1, R2
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 56 03        beq {{[0-7]+}} <rotr64_v+0x1ca>
; OBJE-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJE-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJE-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 45 03        beq {{[0-7]+}} <rotr64_v+0x1c0>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJE-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJE-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJE-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJE-NEXT: 85 1d 0c 00  mov 14(SP), R5
; OBJE-NEXT: 84 1d 06 00  mov 6(SP), R4
; OBJE-NEXT: 02 11        mov R4, R2
; OBJE-NEXT: c2 0c        asl R2
; OBJE-NEXT: 85 74        ash R5, R2
; OBJE-NEXT: c2 50        bis R3, R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 02 0a        clr R2
; OBJE-NEXT: 03 11        mov R4, R3
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 81 76        ashc R1, R2
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 23 03        beq {{[0-7]+}} <rotr64_v+0x1b6>
; OBJE-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJE-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJE-NEXT: 85 1d 0c 00  mov 14(SP), R5
; OBJE-NEXT: 84 1d 1a 00  mov 32(SP), R4
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: c2 0c        asl R2
; OBJE-NEXT: 85 74        ash R5, R2
; OBJE-NEXT: 02 50        bis R0, R2
; OBJE-NEXT: 00 0a        clr R0
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 04 0b        neg R4
; OBJE-NEXT: 04 76        ashc R4, R0
; OBJE-NEXT: 44 10        mov R1, R4
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: c3 0c        asl R3
; OBJE-NEXT: c5 74        ash R5, R3
; OBJE-NEXT: 03 51        bis R4, R3
; OBJE-NEXT: c6 65 36 00  add #66, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJE-NEXT: dc 01        br {{[0-7]+}} <rotr64_v+0x178>
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJE-NEXT: ba 01        br {{[0-7]+}} <rotr64_v+0x13e>
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJE-NEXT: a9 01        br {{[0-7]+}} <rotr64_v+0x126>
; OBJE-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 82 01        br {{[0-7]+}} <rotr64_v+0xe2>
; OBJE-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJE-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJE-NEXT: 77 00 e0 fe  jmp {{[0-7]+}} <rotr64_v+0xca>
; OBJE-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 77 00 9e fe  jmp {{[0-7]+}} <rotr64_v+0x94>
; OBJE-NEXT: 80 1d 32 00  mov 62(SP), R0
; OBJE-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJE-NEXT: 77 00 6e fe  jmp {{[0-7]+}} <rotr64_v+0x70>
; OBJE-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJE-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJE-NEXT: 77 00 46 fe  jmp {{[0-7]+}} <rotr64_v+0x54>

; MIR-LABEL: name: rotr64_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65503, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.7)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 4)
; MIR-NEXT:  BRCC_r 374, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V2]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V3]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 6)
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 2)
; MIR-NEXT:  BRCC_r 374, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V8:%[0-9]+]]:gr16alloc = PHI [[V7]], %bb.{{[0-9]+}}, [[V6]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V7]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65519, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V5]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V12:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V9]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V13:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V8]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V14:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def dead $psw
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = BIC_rr [[V15]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = SHL16 [[V14]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V16]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V18:%[0-9]+]]:gr16alloc = PHI [[V17]], %bb.{{[0-9]+}}, [[V19:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V20:%[0-9]+]]:gr16alloc = PHI [[V16]], %bb.{{[0-9]+}}, [[V21:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V19]]:gr16alloc = ASL_r [[V18]], implicit-def $psw
; MIR-NEXT:  [[V21]]:gr16alloc = DEC_r [[V20]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V21]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V22:%[0-9]+]]:gr16alloc = PHI [[V17]], %bb.{{[0-9]+}}, [[V19]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65520, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V23]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V24:%[0-9]+]]:gr16alloc = PHI [[V13]], %bb.{{[0-9]+}}, [[V25:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V26:%[0-9]+]]:gr16alloc = PHI [[V23]], %bb.{{[0-9]+}}, [[V27:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V25]]:gr16alloc = ROR_r [[V24]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V27]]:gr16alloc = DEC_r [[V26]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V27]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V28:%[0-9]+]]:gr16alloc = PHI [[V13]], %bb.{{[0-9]+}}, [[V25]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V29:%[0-9]+]]:gr16alloc = BIS_rr [[V22]], killed [[V28]], implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V23]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V30:%[0-9]+]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V31:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V32:%[0-9]+]]:gr16alloc = PHI [[V23]], %bb.{{[0-9]+}}, [[V33:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V31]]:gr16alloc = ROR_r [[V30]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V33]]:gr16alloc = DEC_r [[V32]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V33]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V34:%[0-9]+]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V31]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V35:%[0-9]+]]:gr16alloc = SHL16 [[V12]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V16]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V36:%[0-9]+]]:gr16alloc = PHI [[V35]], %bb.{{[0-9]+}}, [[V37:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V38:%[0-9]+]]:gr16alloc = PHI [[V16]], %bb.{{[0-9]+}}, [[V39:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V37]]:gr16alloc = ASL_r [[V36]], implicit-def $psw
; MIR-NEXT:  [[V39]]:gr16alloc = DEC_r [[V38]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V39]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V40:%[0-9]+]]:gr16alloc = PHI [[V35]], %bb.{{[0-9]+}}, [[V37]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V41:%[0-9]+]]:gr16alloc = BIS_rr [[V40]], killed [[V34]], implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V23]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V42:%[0-9]+]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V43:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V44:%[0-9]+]]:gr16alloc = PHI [[V23]], %bb.{{[0-9]+}}, [[V45:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V43]]:gr16alloc = ROR_r [[V42]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V45]]:gr16alloc = DEC_r [[V44]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V45]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V46:%[0-9]+]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V43]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V47:%[0-9]+]]:gr16alloc = SHL16 [[V11]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V16]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V48:%[0-9]+]]:gr16alloc = PHI [[V47]], %bb.{{[0-9]+}}, [[V49:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V50:%[0-9]+]]:gr16alloc = PHI [[V16]], %bb.{{[0-9]+}}, [[V51:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V49]]:gr16alloc = ASL_r [[V48]], implicit-def $psw
; MIR-NEXT:  [[V51]]:gr16alloc = DEC_r [[V50]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V51]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V52:%[0-9]+]]:gr16alloc = PHI [[V47]], %bb.{{[0-9]+}}, [[V49]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V53:%[0-9]+]]:gr16alloc = BIS_rr [[V52]], killed [[V46]], implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V23]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V54:%[0-9]+]]:gr16alloc = PHI [[V11]], %bb.{{[0-9]+}}, [[V55:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V56:%[0-9]+]]:gr16alloc = PHI [[V23]], %bb.{{[0-9]+}}, [[V57:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V55]]:gr16alloc = ROR_r [[V54]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V57]]:gr16alloc = DEC_r [[V56]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V57]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V58:%[0-9]+]]:gr16alloc = PHI [[V11]], %bb.{{[0-9]+}}, [[V55]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V59:%[0-9]+]]:gr16alloc = SHL16 [[V13]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 374, [[V16]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V60:%[0-9]+]]:gr16alloc = PHI [[V59]], %bb.{{[0-9]+}}, [[V61:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V62:%[0-9]+]]:gr16alloc = PHI [[V16]], %bb.{{[0-9]+}}, [[V63:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V61]]:gr16alloc = ASL_r [[V60]], implicit-def $psw
; MIR-NEXT:  [[V63]]:gr16alloc = DEC_r [[V62]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V63]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V64:%[0-9]+]]:gr16alloc = PHI [[V59]], %bb.{{[0-9]+}}, [[V61]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V65:%[0-9]+]]:gr16alloc = BIS_rr [[V64]], killed [[V58]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V29]]
; MIR-NEXT:  $r1 = COPY [[V41]]
; MIR-NEXT:  $r2 = COPY [[V53]]
; MIR-NEXT:  $r3 = COPY [[V65]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}

