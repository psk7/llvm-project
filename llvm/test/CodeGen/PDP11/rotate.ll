; Вращения i16 (PDP11.md §7.4, §8.1; шаг E3.10). До E3.10 узлы ROTL/ROTR i16
; оставались «легальными» без паттерна: «Cannot select: i16 = rotl» для
; llvm.fshl.i16(x, x, n) и идиомы «or (shl x,1), (lshr x,15)» (дефект,
; найденный на E3.9, sec. 4.5). Теперь ROTL/ROTR i16 — Custom.
;
; Что закреплено (обоими процессорами — префиксы CHECK/OPT и EIS):
;   * ROTL: n = 1..3 — «(asl R; adc R) x n» (ASL выносит бит 15 в C, ADC
;     вносит его в бит 0); n = 8 — «swab R»; n = 9..11 — «swab R» + (n - 8)
;     шагов; n = 13..15 — противоположное направление на 16 - n;
;   * ROTR: n = 1..3 — «mov R,t; (clc; ror t; ror R) x n» (ROR — 17-битный
;     сдвиг ЧЕРЕЗ C: перед каждым шагом C = текущий бит 0, его даёт ROR копии;
;     цепочка из n ROR — НЕ вращение на n); n = 8, 9..11, 13..15 — аналогично;
;   * n = 4..7, 12 без EIS — класс цикла SOB (E3.11): пока generic-раскладка
;     «or (shl x,n), (srl x,16-n)» = два libcall'а сдвига (ЭТИ СЕКЦИИ
;     ЗАМЕНЯЕТ E3.11);
;   * n = 4..15 при +eis — «mov R,Rodd; ashc #n,Rodd; mov Rodd,R» (ASHC с
;     нечётным регистром — 16-битное вращение одного регистра, §1.4 п.5;
;     счётчик ROTR = -n), кроме rotr 15 = rotl 1 (2 слова против 3);
;   * идиомы «or (shl x,c1), (lshr x,c2)», c1 + c2 = 16 — DAGCombiner
;     сворачивает в ROTL/ROTR до легализации;
;   * настоящий funnel shift с разными операндами и переменная величина —
;     generic-раскладка (FSHL/FSHR — Expand), i8/i32/i64 — generic (тип
;     нелегален): как до E3.10;
;   * величина 16 — по модулю ширины: тождество.
; Симулятор: e310-sim.py (и с --feat "-mattr=+eis").

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; EIS (+eis): вращения 4..15 — «mov R,Rodd; ashc #n,Rodd» (кроме rotr 15).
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
; MIR сразу после ISel (-O2, оба пайплайна): псевдо ROTL16/ROTR16 до
; custom-вставки (FinalizeISel их раскрывает).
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
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #14, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #4, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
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
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 0c 00  mov #14, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 04 00  mov #4, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c5(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 5)
  ret i16 %r
}
; CHECK-LABEL: rotl_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #5, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #5, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 05 00  mov #5, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: c1 45 00 ff  bic #177400, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 5, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c6(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 6)
  ret i16 %r
}
; CHECK-LABEL: rotl_c6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #6, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #6, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 06 00  mov #6, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: c1 45 00 ff  bic #177400, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 6, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotl_c7(i16 %x) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 7)
  ret i16 %r
}
; CHECK-LABEL: rotl_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #7, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #7, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 07 00  mov #7, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: c1 45 00 ff  bic #177400, R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 7, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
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
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #4, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #14, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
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
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 04 00  mov #4, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 0c 00  mov #14, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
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
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #14, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #4, @R2
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 0c 00  mov #14, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 04 00  mov #4, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c5(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 5)
  ret i16 %r
}
; CHECK-LABEL: rotr_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #5, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    clrb R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #5, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    clrb R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 05 00  mov #5, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: 01 8a        clrb R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 5, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c6(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 6)
  ret i16 %r
}
; CHECK-LABEL: rotr_c6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #6, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    clrb R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #6, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    clrb R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 06 00  mov #6, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: 01 8a        clrb R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 6, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @rotr_c7(i16 %x) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %x, i16 7)
  ret i16 %r
}
; CHECK-LABEL: rotr_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #7, @R1
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    swab R1
; CHECK-NEXT:    clrb R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #7, @R1
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    clrb R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 07 00  mov #7, @R1
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 00        swab R1
; OBJ-NEXT: 01 8a        clrb R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 7, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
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
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #4, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #14, @R2
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 04 00  mov #4, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 0c 00  mov #14, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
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
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #4, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #14, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_idiom_4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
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
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 04 00  mov #4, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 0c 00  mov #14, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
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
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #14, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #4, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshl_two_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 0c 00  mov #14, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 04 00  mov #4, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V4]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIS_rr [[V5]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @fshr_two_c12(i16 %x, i16 %y) nounwind {
  %r = call i16 @llvm.fshr.i16(i16 %x, i16 %y, i16 12)
  ret i16 %r
}
; CHECK-LABEL: fshr_two_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #14, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov #4, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshr_two_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #14, @R0
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 0c 00  mov #14, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 15 04 00  mov #4, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 12, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V4]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIS_rr [[V5]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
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


; --- переменная величина: generic-раскладка (E3.11) ---------------------------
define i16 @rotl_v(i16 %x, i16 %n) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %x, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: rotl_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov #20, R2
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov #20, R0
; OPT-NEXT:    sub R3, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R0, @R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotl_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov #20, R0
; EIS-NEXT:    sub R3, R0
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    mov R0, @R2
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    bis R2, R0
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: c2 15 10 00  mov #20, R2
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotl_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: c6 e5 04 00  sub #4, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: c2 15 10 00  mov #20, R2
; OBJE-NEXT: c2 e0        sub R3, R2
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 82 11        mov SP, R2
; OBJE-NEXT: ca 10        mov R3, @R2
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: c6 65 04 00  add #4, SP
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 16, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SUB_rr [[V2]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V4]], 0, killed [[V3]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V6]], 0, [[V1]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V7]], [[V5]], implicit-def dead $psw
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
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov #20, R2
; CHECK-NEXT:    sub R3, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotr_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov #20, R0
; OPT-NEXT:    sub R3, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R0, @R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov #20, R0
; EIS-NEXT:    sub R3, R0
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    mov R0, @R2
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    bis R2, R0
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: c2 15 10 00  mov #20, R2
; OBJ-NEXT: c2 e0        sub R3, R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <rotr_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: c6 e5 04 00  sub #4, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: c2 15 10 00  mov #20, R2
; OBJE-NEXT: c2 e0        sub R3, R2
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 82 11        mov SP, R2
; OBJE-NEXT: ca 10        mov R3, @R2
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: c6 65 04 00  add #4, SP
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: rotr_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 16, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SUB_rr [[V2]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V4]], 0, killed [[V3]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V6]], 0, [[V1]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V7]], [[V5]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0


define i16 @fshl_two_v(i16 %x, i16 %y, i16 %n) nounwind {
  %r = call i16 @llvm.fshl.i16(i16 %x, i16 %y, i16 %n)
  ret i16 %r
}
; CHECK-LABEL: fshl_two_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov #17, R2
; CHECK-NEXT:    bic R3, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bic #177760, R3
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: fshl_two_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov #17, R0
; OPT-NEXT:    bic R3, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R0, @R2
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    bic #177760, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: fshl_two_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 14(SP), R3
; EIS-NEXT:    mov #17, R0
; EIS-NEXT:    bic R3, R0
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    mov R0, @R2
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    bic #177760, R3
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    bis R2, R0
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <fshl_two_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: c2 15 0f 00  mov #17, R2
; OBJ-NEXT: c2 40        bic R3, R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c3 45 f0 ff  bic #177760, R3
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <fshl_two_v>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: c6 e5 04 00  sub #4, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJE-NEXT: c2 15 0f 00  mov #17, R2
; OBJE-NEXT: c2 40        bic R3, R2
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c3 45 f0 ff  bic #177760, R3
; OBJE-NEXT: 82 11        mov SP, R2
; OBJE-NEXT: ca 10        mov R3, @R2
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: c6 65 04 00  add #4, SP
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: fshl_two_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = BIC_rr [[V2]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V4]], 0, killed [[V3]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SRL16 killed [[V5]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65520, implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V9]], 0, killed [[V8]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = BIS_rr [[V10]], [[V7]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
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
; OBJ-NEXT: 00 01        br 2302 <rot_loop+0x28>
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
; OBJ-NEXT: e8 05        blt 2302 <rot_loop+0x28>
; OBJ-NEXT: 00 01        br 2364 <rot_loop+0x5a>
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
; OBJE-NEXT: 00 01        br 1472 <rot_loop+0x28>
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
; OBJE-NEXT: e8 05        blt 1472 <rot_loop+0x28>
; OBJE-NEXT: 00 01        br 1554 <rot_loop+0x5a>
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
; MIR-NEXT:  BRCC_rr 394, [[V4]], [[V2]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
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
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bic #177437, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #5, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl8_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #5, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    bic #177437, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 45 1f ff  bic #177437, R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 05 00  mov #5, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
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
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 5, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65311, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


define i32 @rotl32_c5(i32 %x) nounwind {
  %r = call i32 @llvm.fshl.i32(i32 %x, i32 %x, i32 5)
  ret i32 %r
}
; CHECK-LABEL: rotl32_c5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov #5, @R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov #5, @R3
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    swab R3
; CHECK-NEXT:    bic #177400, R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    swab R2
; CHECK-NEXT:    bic #177400, R2
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: rotl32_c5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #5, @R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #5, @R0
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    bis R1, R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    swab R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    tst (SP)+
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
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: c8 15 05 00  mov #5, @R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: cb 15 05 00  mov #5, @R3
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: c3 00        swab R3
; OBJ-NEXT: c3 45 00 ff  bic #177400, R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: c2 00        swab R2
; OBJ-NEXT: c2 45 00 ff  bic #177400, R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 50        bis R2, R1
; OBJ-NEXT: c6 65 06 00  add #6, SP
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
; MIR:      ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V0]], 0, 5, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V3]], 0, 5, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SRL16 [[V4]], 11, implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIS_rr [[V2]], killed [[V5]], implicit-def dead $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = SRL16 [[V1]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = BIS_rr [[V8]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


define i64 @rotr64_v(i64 %x, i64 %n) nounwind {
  %r = call i64 @llvm.fshr.i64(i64 %x, i64 %x, i64 %n)
  ret i64 %r
}
; CHECK-LABEL: rotr64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #102, SP
; CHECK-NEXT:    mov 126(SP), R0
; CHECK-NEXT:    mov 124(SP), R0
; CHECK-NEXT:    mov 122(SP), R0
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 64(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 116(SP), R1
; CHECK-NEXT:    mov R1, 66(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 114(SP), R1
; CHECK-NEXT:    mov R1, 70(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 112(SP), R1
; CHECK-NEXT:    mov R1, 72(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 110(SP), R1
; CHECK-NEXT:    mov R1, 74(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    bic #177760, R2
; CHECK-NEXT:    mov R2, 76(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    bic #177737, R0
; CHECK-NEXT:    mov R0, 100(SP)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_1
; CHECK-NEXT:       ; %bb.35:
; CHECK-NEXT:    jmp .LBB47_24
; CHECK-NEXT: .LBB47_1:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_2:
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov 62(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_3
; CHECK-NEXT:       ; %bb.37:
; CHECK-NEXT:    jmp .LBB47_23
; CHECK-NEXT: .LBB47_3:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_4:
; CHECK-NEXT:    mov 64(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177757, R0
; CHECK-NEXT:    mov R0, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_5
; CHECK-NEXT:       ; %bb.39:
; CHECK-NEXT:    jmp .LBB47_22
; CHECK-NEXT: .LBB47_5:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_6:
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 64(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #17, R3
; CHECK-NEXT:    bic R1, R3
; CHECK-NEXT:    mov R3, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_7
; CHECK-NEXT:       ; %bb.41:
; CHECK-NEXT:    jmp .LBB47_21
; CHECK-NEXT: .LBB47_7:
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_8:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_9
; CHECK-NEXT:       ; %bb.43:
; CHECK-NEXT:    jmp .LBB47_20
; CHECK-NEXT: .LBB47_9:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_10:
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 100(SP), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_19
; CHECK-NEXT:       ; %bb.11:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_12:
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_18
; CHECK-NEXT:       ; %bb.13:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_14:
; CHECK-NEXT:    mov 76(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_17
; CHECK-NEXT:       ; %bb.15:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB47_16:
; CHECK-NEXT:    mov 42(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 44(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    mov 46(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R5, R1
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R4, R3
; CHECK-NEXT:    add #102, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB47_17:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_16
; CHECK-NEXT: .LBB47_18:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_14
; CHECK-NEXT: .LBB47_19:
; CHECK-NEXT:    mov 72(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_12
; CHECK-NEXT: .LBB47_20:
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.25:
; CHECK-NEXT:    jmp .LBB47_10
; CHECK-NEXT: .LBB47_21:
; CHECK-NEXT:    mov 70(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.27:
; CHECK-NEXT:    jmp .LBB47_8
; CHECK-NEXT: .LBB47_22:
; CHECK-NEXT:    mov 52(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.29:
; CHECK-NEXT:    jmp .LBB47_6
; CHECK-NEXT: .LBB47_23:
; CHECK-NEXT:    mov 66(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.31:
; CHECK-NEXT:    jmp .LBB47_4
; CHECK-NEXT: .LBB47_24:
; CHECK-NEXT:    mov 74(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 62(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.33:
; CHECK-NEXT:    jmp .LBB47_2

; OPT-LABEL: rotr64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #24, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 42(SP), R2
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    bic #177760, R1
; OPT-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    bic #177737, R4
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 32(SP), R0
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_2:
; OPT-NEXT:    mov 34(SP), R1
; OPT-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_4:
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    bic #177757, R5
; OPT-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB47_6
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB47_6:
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov #17, R3
; OPT-NEXT:    bic R2, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_8
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB47_8:
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB47_10
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_10:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_12
; OPT-NEXT:       ; %bb.11:
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB47_12:
; OPT-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB47_14
; OPT-NEXT:       ; %bb.13:
; OPT-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB47_14:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB47_16
; OPT-NEXT:       ; %bb.15:
; OPT-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT: .LBB47_16:
; OPT-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    mov R0, R5
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    bis R1, R5
; OPT-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R1
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R2
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    bis R0, R3
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    add #24, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; EIS-LABEL: rotr64_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #24, SP
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov 42(SP), R2
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    bic #177760, R1
; EIS-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R1, @R0
; EIS-NEXT:    mov R2, R4
; EIS-NEXT:    bic #177737, R4
; EIS-NEXT:    mov 36(SP), R0
; EIS-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 32(SP), R0
; EIS-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_2
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT: .LBB47_2:
; EIS-NEXT:    mov 34(SP), R1
; EIS-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 40(SP), R1
; EIS-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_4
; EIS-NEXT:       ; %bb.3:
; EIS-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT: .LBB47_4:
; EIS-NEXT:    mov R2, R5
; EIS-NEXT:    bic #177757, R5
; EIS-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    tst R5
; EIS-NEXT:    beq .LBB47_6
; EIS-NEXT:       ; %bb.5:
; EIS-NEXT:    mov R0, R1
; EIS-NEXT: .LBB47_6:
; EIS-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov #17, R3
; EIS-NEXT:    bic R2, R3
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R2, @R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_8
; EIS-NEXT:       ; %bb.7:
; EIS-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_8:
; EIS-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    tst R5
; EIS-NEXT:    beq .LBB47_10
; EIS-NEXT:       ; %bb.9:
; EIS-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS-NEXT: .LBB47_10:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R2, @R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_12
; EIS-NEXT:       ; %bb.11:
; EIS-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_12:
; EIS-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    tst R5
; EIS-NEXT:    beq .LBB47_14
; EIS-NEXT:       ; %bb.13:
; EIS-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT: .LBB47_14:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R2, @R0
; EIS-NEXT:    tst R5
; EIS-NEXT:    beq .LBB47_16
; EIS-NEXT:       ; %bb.15:
; EIS-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT: .LBB47_16:
; EIS-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov R4, R0
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    mov R0, R5
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    bis R1, R5
; EIS-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT:    bis R0, R1
; EIS-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    bis R0, R2
; EIS-NEXT:    mov R4, R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    bis R0, R3
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    add #24, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <rotr64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 42 00  sub #102, SP
; OBJ-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJ-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJ-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 76 10 36 00  mov R1, 66(SP)
; OBJ-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJ-NEXT: 76 10 38 00  mov R1, 70(SP)
; OBJ-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJ-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJ-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJ-NEXT: 76 10 3c 00  mov R1, 74(SP)
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: c2 45 f0 ff  bic #177760, R2
; OBJ-NEXT: b6 10 3e 00  mov R2, 76(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: c0 45 df ff  bic #177737, R0
; OBJ-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne 3002 <rotr64_v+0x5a>
; OBJ-NEXT: 77 00 f2 01  jmp 3764 <rotr64_v+0x24c>
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJ-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne 3036 <rotr64_v+0x76>
; OBJ-NEXT: 77 00 ca 01  jmp 3750 <rotr64_v+0x240>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJ-NEXT: c0 45 ef ff  bic #177757, R0
; OBJ-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne 3102 <rotr64_v+0x9a>
; OBJ-NEXT: 77 00 9a 01  jmp 3734 <rotr64_v+0x234>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJ-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: f6 10 22 00  mov R3, 42(SP)
; OBJ-NEXT: c3 15 0f 00  mov #17, R3
; OBJ-NEXT: 43 40        bic R1, R3
; OBJ-NEXT: f6 10 24 00  mov R3, 44(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne 3222 <rotr64_v+0xea>
; OBJ-NEXT: 77 00 3e 01  jmp 3720 <rotr64_v+0x228>
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 02 02        bne 3256 <rotr64_v+0x106>
; OBJ-NEXT: 77 00 16 01  jmp 3704 <rotr64_v+0x21c>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 65 03        beq 3672 <rotr64_v+0x212>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 54 03        beq 3660 <rotr64_v+0x208>
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 2e 03        beq 3646 <rotr64_v+0x1fe>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJ-NEXT: 85 1d 0a 00  mov 12(SP), R5
; OBJ-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 81 50        bis R2, R1
; OBJ-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 41 51        bis R5, R1
; OBJ-NEXT: c2 50        bis R3, R2
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 03 51        bis R4, R3
; OBJ-NEXT: c6 65 42 00  add #102, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: d1 01        br 3522 <rotr64_v+0x1aa>
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: ab 01        br 3420 <rotr64_v+0x168>
; OBJ-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 9a 01        br 3370 <rotr64_v+0x150>
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 77 00 e6 fe  jmp 3266 <rotr64_v+0x10e>
; OBJ-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 77 00 be fe  jmp 3232 <rotr64_v+0xf2>
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJ-NEXT: 77 00 62 fe  jmp 3112 <rotr64_v+0xa2>
; OBJ-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJ-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJ-NEXT: 77 00 32 fe  jmp 3046 <rotr64_v+0x7e>
; OBJ-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJ-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJ-NEXT: 77 00 0a fe  jmp 3012 <rotr64_v+0x62>

; OBJE-LABEL: {{[0-9a-f]+}} <rotr64_v>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 42 00  sub #102, SP
; OBJE-NEXT: 80 1d 56 00  mov 126(SP), R0
; OBJE-NEXT: 80 1d 54 00  mov 124(SP), R0
; OBJE-NEXT: 80 1d 52 00  mov 122(SP), R0
; OBJE-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJE-NEXT: 36 10 34 00  mov R0, 64(SP)
; OBJE-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJE-NEXT: 76 10 36 00  mov R1, 66(SP)
; OBJE-NEXT: 81 1d 4c 00  mov 114(SP), R1
; OBJE-NEXT: 76 10 38 00  mov R1, 70(SP)
; OBJE-NEXT: 81 1d 4a 00  mov 112(SP), R1
; OBJE-NEXT: 76 10 3a 00  mov R1, 72(SP)
; OBJE-NEXT: 81 1d 48 00  mov 110(SP), R1
; OBJE-NEXT: 76 10 3c 00  mov R1, 74(SP)
; OBJE-NEXT: 02 10        mov R0, R2
; OBJE-NEXT: c2 45 f0 ff  bic #177760, R2
; OBJE-NEXT: b6 10 3e 00  mov R2, 76(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: c0 45 df ff  bic #177737, R0
; OBJE-NEXT: 36 10 40 00  mov R0, 100(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne 2046 <rotr64_v+0x5a>
; OBJE-NEXT: 77 00 f2 01  jmp 3030 <rotr64_v+0x24c>
; OBJE-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJE-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJE-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJE-NEXT: 81 1d 32 00  mov 62(SP), R1
; OBJE-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne 2102 <rotr64_v+0x76>
; OBJE-NEXT: 77 00 ca 01  jmp 3014 <rotr64_v+0x240>
; OBJE-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJE-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJE-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJE-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJE-NEXT: 76 10 2a 00  mov R1, 52(SP)
; OBJE-NEXT: c0 45 ef ff  bic #177757, R0
; OBJE-NEXT: 36 10 2c 00  mov R0, 54(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne 2146 <rotr64_v+0x9a>
; OBJE-NEXT: 77 00 9a 01  jmp 3000 <rotr64_v+0x234>
; OBJE-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJE-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJE-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJE-NEXT: 81 1d 34 00  mov 64(SP), R1
; OBJE-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJE-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJE-NEXT: f6 10 22 00  mov R3, 42(SP)
; OBJE-NEXT: c3 15 0f 00  mov #17, R3
; OBJE-NEXT: 43 40        bic R1, R3
; OBJE-NEXT: f6 10 24 00  mov R3, 44(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: c9 10        mov R3, @R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJE-NEXT: 76 10 26 00  mov R1, 46(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne 2266 <rotr64_v+0xea>
; OBJE-NEXT: 77 00 3e 01  jmp 2764 <rotr64_v+0x228>
; OBJE-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJE-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 02 02        bne 2322 <rotr64_v+0x106>
; OBJE-NEXT: 77 00 16 01  jmp 2750 <rotr64_v+0x21c>
; OBJE-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJE-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJE-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJE-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJE-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJE-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: c9 10        mov R3, @R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 40 00  mov 100(SP), R0
; OBJE-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 65 03        beq 2736 <rotr64_v+0x212>
; OBJE-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 54 03        beq 2724 <rotr64_v+0x208>
; OBJE-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJE-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJE-NEXT: 82 1d 3e 00  mov 76(SP), R2
; OBJE-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: c9 10        mov R3, @R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 2e 03        beq 2712 <rotr64_v+0x1fe>
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJE-NEXT: 84 1d 22 00  mov 42(SP), R4
; OBJE-NEXT: 85 1d 0a 00  mov 12(SP), R5
; OBJE-NEXT: 83 1d 24 00  mov 44(SP), R3
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJE-NEXT: 02 10        mov R0, R2
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: c9 10        mov R3, @R1
; OBJE-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJE-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJE-NEXT: 81 50        bis R2, R1
; OBJE-NEXT: 82 1d 26 00  mov 46(SP), R2
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJE-NEXT: 41 51        bis R5, R1
; OBJE-NEXT: c2 50        bis R3, R2
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 03 51        bis R4, R3
; OBJE-NEXT: c6 65 42 00  add #102, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC
; OBJE-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJE-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJE-NEXT: d1 01        br 2566 <rotr64_v+0x1aa>
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJE-NEXT: ab 01        br 2464 <rotr64_v+0x168>
; OBJE-NEXT: 80 1d 3a 00  mov 72(SP), R0
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 9a 01        br 2434 <rotr64_v+0x150>
; OBJE-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJE-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJE-NEXT: 77 00 e6 fe  jmp 2332 <rotr64_v+0x10e>
; OBJE-NEXT: 80 1d 38 00  mov 70(SP), R0
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 77 00 be fe  jmp 2276 <rotr64_v+0xf2>
; OBJE-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJE-NEXT: 36 10 28 00  mov R0, 50(SP)
; OBJE-NEXT: 77 00 62 fe  jmp 2156 <rotr64_v+0xa2>
; OBJE-NEXT: 80 1d 36 00  mov 66(SP), R0
; OBJE-NEXT: 36 10 2e 00  mov R0, 56(SP)
; OBJE-NEXT: 77 00 32 fe  jmp 2112 <rotr64_v+0x7e>
; OBJE-NEXT: 80 1d 3c 00  mov 74(SP), R0
; OBJE-NEXT: 36 10 32 00  mov R0, 62(SP)
; OBJE-NEXT: 77 00 0a fe  jmp 2056 <rotr64_v+0x62>

; MIR-LABEL: name: rotr64_v
; MIR:      ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65520, implicit-def dead $psw
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65503, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 4)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.7)
; MIR-NEXT:  BRCC_r 370, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 2)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.7, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.7 + 6)
; MIR-NEXT:  BRCC_r 370, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V7]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65519, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 370, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V6]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def dead $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = BIC_rr [[V13]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V15]], 0, [[V14]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = SHL16 [[V11]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V18]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  BRCC_r 370, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V5]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 370, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V20:%[0-9]+]]:gr16alloc = PHI [[V19]], %bb.{{[0-9]+}}, [[V9]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V20]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V21:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V22:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V22]], 0, [[V14]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = SHL16 [[V20]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V23]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V24:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V25:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V25]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  BRCC_r 370, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V26:%[0-9]+]]:gr16alloc = PHI [[V7]], %bb.{{[0-9]+}}, [[V8]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 370, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V27:%[0-9]+]]:gr16alloc = PHI [[V26]], %bb.{{[0-9]+}}, [[V19]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V27]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V28:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V29:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V29]], 0, [[V14]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V30:%[0-9]+]]:gr16alloc = SHL16 [[V27]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V30]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V31:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V32:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V32]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  BRCC_r 370, [[V10]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V33:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V26]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V33]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V34:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V35:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V35]], 0, [[V14]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V36:%[0-9]+]]:gr16alloc = BIS_rr [[V31]], [[V34]], implicit-def dead $psw
; MIR-NEXT:  [[V37:%[0-9]+]]:gr16alloc = BIS_rr [[V24]], [[V28]], implicit-def dead $psw
; MIR-NEXT:  [[V38:%[0-9]+]]:gr16alloc = BIS_rr [[V17]], [[V21]], implicit-def dead $psw
; MIR-NEXT:  [[V39:%[0-9]+]]:gr16alloc = SHL16 [[V33]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V39]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V40:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V41:%[0-9]+]]:gr16alloc = BIS_rr [[V40]], [[V12]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V36]]
; MIR-NEXT:  $r1 = COPY [[V37]]
; MIR-NEXT:  $r2 = COPY [[V38]]
; MIR-NEXT:  $r3 = COPY [[V41]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      BR_cg %bb.{{[0-9]+}}

