; Сдвиги i16 на переменную величину (PDP11.md §8.1; шаг E3.11).
; Без EIS — цикл через SOB с проверкой нуля:
;     mov Rc,n
;     tst Rc               ; сравнение и ветвь — ОДИН псевдо-терминатор BRCC_r
;     beq 2f               ; копия между ними подменила бы Z (правило E2.5)
;     1: <тело>            ; asl / asr / (clc; ror)
;     dec Rc; tst Rc; bne 1b   ; до регаллокации (PDP11FormSOB сливает
;     2:                        ;  пару в «sob Rc,1b»)
; На -O0 слияния нет (быстрый аллокатор без коалесцера, копии между dec и
; ветвью) — остаётся «dec; копии; tst; bne»: tst внутри BRCC_r восстанавливает
; флаги после копий.
; Проверка нуля обязательна: SOB с нулевым счётчиком выполняет 65536 итераций.
; Счётчик не маскируется: n >= 16 — poison (любой верный код).
; С +eis — команды: «ash Rn,R»; «neg Rc; ash Rc,R»; для srl — «ashc Rc,Reven»
; над парой (0:x) (младшее слово = x >> n; пара — GR32Pair из E3.8).
; Все формы строит одна custom-вставка emitShiftLoop (псевдо SHL16V/SRA16V/
; SRL16V): циклу нужны новые блоки, EIS-формам — копии/пара (vreg).
;
; Что закреплено:
;   * циклы без EIS (CHECK -O0, OPT -O2) и команды при +eis (EIS -O2, EIS0
;     -O0) — точные формы;
;   * величина жива после сдвига (счётчик — копия, а не сам регистр);
;     исходник жив дальше (dst != src);
;   * MIR после ISel (-O2, оба пайплайна, оба CPU): блоки и PHI цикла,
;     DEC_r + BRCC_r (в SOB — после регаллокации, PDP11FormSOB); при +eis —
;     ASH_rr / NEG_r / REG_SEQUENCE + ASHC_PAIR_rr + COPY:sub_lo;
;   * внутри последовательности вызова — размер кадра вызова новых блоков
;     (дефект (b) E2.5); запись в память; два сдвига с одной величиной;
;   * внутри цикла IR — вложенный SOB-цикл; давление регистров; i8.
; Симулятор: e311-sim.py (и с --feat "-mattr=+eis").
; На инструментах E3.10 все эти функции — libcall'ы (тест красен на них).

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; Двойная проверка синтаксиса (оба CPU).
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
; EIS (+eis): «ash Rn,R» / «neg Rc; ash Rc,R» / «ashc Rc,Reven» над парой.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS0
; MIR после ISel (-O2, оба пайплайна): цикл (без EIS) и EIS-формы (MIRE).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIRE
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIRE

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @sink(i16, i16)

; --- три сдвига на переменную величину ----------------------------------------
define i16 @v_shl(i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: v_shl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB0_2
; CHECK-NEXT: .LBB0_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB0_1
; CHECK-NEXT: .LBB0_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_shl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB0_2
; OPT-NEXT: .LBB0_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB0_1
; OPT-NEXT: .LBB0_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_shl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_shl+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_shl+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_shl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_shl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    ash R1, R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_shl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 01 74        ash R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_shl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_shl
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V1]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_sra(i16 %x, i16 %n) nounwind {
  %r = ashr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: v_sra:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB1_2
; CHECK-NEXT: .LBB1_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB1_1
; CHECK-NEXT: .LBB1_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_sra:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB1_2
; OPT-NEXT: .LBB1_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB1_1
; OPT-NEXT: .LBB1_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_sra>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_sra+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_sra+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_sra:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    neg R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_sra:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    neg R1
; EIS0-NEXT:    ash R1, R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_sra>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 01 74        ash R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_sra
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_sra
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V2]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_srl(i16 %x, i16 %n) nounwind {
  %r = lshr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: v_srl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB2_2
; CHECK-NEXT: .LBB2_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB2_1
; CHECK-NEXT: .LBB2_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_srl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB2_2
; OPT-NEXT: .LBB2_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB2_1
; OPT-NEXT: .LBB2_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_srl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <v_srl+0x36>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <v_srl+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_srl:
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

; EIS0-LABEL: v_srl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    clr R0
; EIS0-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    neg R2
; EIS0-NEXT:    ashc R2, R0
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_srl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 00 0a        clr R0
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 02 0b        neg R2
; OBJE-NEXT: 02 76        ashc R2, R0
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_srl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_srl
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = CLR_r implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V2]], %subreg.sub_hi, [[V0]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V3]], [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0


; --- величина жива после сдвига; исходник жив дальше --------------------------
define i16 @v_shl_live(i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  %s = add i16 %r, %n
  ret i16 %s
}
; CHECK-LABEL: v_shl_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB3_2
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_shl_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB3_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R1, R2
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R2, .LBB3_2
; OPT-NEXT: .LBB3_3:
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_shl_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_shl_live+0x38>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_shl_live+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_shl_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_shl_live:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    ash R1, R0
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_shl_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 01 74        ash R1, R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_shl_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V7]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_shl_live
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADD_rr [[V2]], [[V1]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_sra_keep(i16 %x, i16 %n) nounwind {
  %r = ashr i16 %x, %n
  %s = xor i16 %r, %x
  ret i16 %s
}
; CHECK-LABEL: v_sra_keep:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB4_2
; CHECK-NEXT: .LBB4_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB4_1
; CHECK-NEXT: .LBB4_2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_sra_keep:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB4_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB4_2:
; OPT-NEXT:    asr R1
; OPT-NEXT:    sob R2, .LBB4_2
; OPT-NEXT: .LBB4_3:
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_sra_keep>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_sra_keep+0x38>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_sra_keep+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_sra_keep:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    neg R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    ash R1, R2
; EIS-NEXT:    xor R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_sra_keep:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    neg R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash R2, R0
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_sra_keep>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 02 0b        neg R2
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 02 74        ash R2, R0
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_sra_keep
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_sra_keep
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = XOR_rr [[V3]], [[V0]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_srl_both(i16 %x, i16 %n) nounwind {
  %r = lshr i16 %x, %n
  %s = add i16 %r, %n
  %t = xor i16 %s, %x
  ret i16 %t
}
; CHECK-LABEL: v_srl_both:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB5_2
; CHECK-NEXT: .LBB5_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB5_1
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_srl_both:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB5_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R2, R3
; OPT-NEXT: .LBB5_2:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R3, .LBB5_2
; OPT-NEXT: .LBB5_3:
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_srl_both>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <v_srl_both+0x40>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <v_srl_both+0x24>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_srl_both:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 14(SP), R2
; EIS-NEXT:    clr R0
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    neg R3
; EIS-NEXT:    mov R0, R4
; EIS-NEXT:    mov R1, R5
; EIS-NEXT:    ashc R3, R4
; EIS-NEXT:    add R2, R5
; EIS-NEXT:    xor R5, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_srl_both:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 12(SP), R2
; EIS0-NEXT:    clr R4
; EIS0-NEXT:       ; kill: def $r4 killed $r4 def $r4_r5
; EIS0-NEXT:    mov R1, R5
; EIS0-NEXT:    mov R2, R0
; EIS0-NEXT:    neg R0
; EIS0-NEXT:    ashc R0, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    add R2, R0
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_srl_both>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJE-NEXT: 04 0a        clr R4
; OBJE-NEXT: 45 10        mov R1, R5
; OBJE-NEXT: 80 10        mov R2, R0
; OBJE-NEXT: 00 0b        neg R0
; OBJE-NEXT: 00 77        ashc R0, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 80 60        add R2, R0
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_srl_both
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V7]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = XOR_rr [[V8]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_srl_both
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = CLR_r implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V2]], %subreg.sub_hi, [[V0]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V3]], [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ADD_rr [[V6]], [[V1]], implicit-def dead $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V0]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0


; --- два сдвига с одной величиной ---------------------------------------------
define i16 @v_shl_srl(i16 %x, i16 %n) nounwind {
  %a = shl i16 %x, %n
  %b = lshr i16 %x, %n
  %r = or i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: v_shl_srl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB6_2
; CHECK-NEXT: .LBB6_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB6_1
; CHECK-NEXT: .LBB6_2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB6_4
; CHECK-NEXT: .LBB6_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB6_3
; CHECK-NEXT: .LBB6_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_shl_srl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB6_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R2, R3
; OPT-NEXT: .LBB6_2:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R3, .LBB6_2
; OPT-NEXT: .LBB6_3:
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB6_5
; OPT-NEXT: .LBB6_4:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R2, .LBB6_4
; OPT-NEXT: .LBB6_5:
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_shl_srl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_shl_srl+0x3e>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_shl_srl+0x24>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <v_shl_srl+0x78>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <v_shl_srl+0x5c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_shl_srl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov 14(SP), R2
; EIS-NEXT:    clr R0
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    neg R3
; EIS-NEXT:    mov R0, R4
; EIS-NEXT:    mov R1, R5
; EIS-NEXT:    ashc R3, R4
; EIS-NEXT:    ash R2, R1
; EIS-NEXT:    bis R5, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_shl_srl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R0, R4
; EIS0-NEXT:    mov 12(SP), R1
; EIS0-NEXT:    mov R4, R0
; EIS0-NEXT:    ash R1, R0
; EIS0-NEXT:    clr R2
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R4, R3
; EIS0-NEXT:    neg R1
; EIS0-NEXT:    ashc R1, R2
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    bis R1, R0
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_shl_srl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 04 10        mov R0, R4
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 00 11        mov R4, R0
; OBJE-NEXT: 01 74        ash R1, R0
; OBJE-NEXT: 02 0a        clr R2
; OBJE-NEXT: 03 11        mov R4, R3
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 81 76        ashc R1, R2
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 40 50        bis R1, R0
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_shl_srl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP1:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP1]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V10]]:gr16alloc = ASL_r [[V9]], implicit-def $psw
; MIR-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V12]], %bb.[[LOOP1]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = BIS_rr [[V13]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_shl_srl
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = CLR_r implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V2]], %subreg.sub_hi, [[V0]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V3]], [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V7]], killed [[V6]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_sra_shl(i16 %x, i16 %n) nounwind {
  %a = ashr i16 %x, %n
  %b = shl i16 %x, %n
  %r = xor i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: v_sra_shl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB7_2
; CHECK-NEXT: .LBB7_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_1
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB7_4
; CHECK-NEXT: .LBB7_3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_3
; CHECK-NEXT: .LBB7_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_sra_shl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB7_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R2, R3
; OPT-NEXT: .LBB7_2:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R3, .LBB7_2
; OPT-NEXT: .LBB7_3:
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB7_5
; OPT-NEXT: .LBB7_4:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R2, .LBB7_4
; OPT-NEXT: .LBB7_5:
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_sra_shl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_sra_shl+0x3e>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_sra_shl+0x24>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_sra_shl+0x76>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_sra_shl+0x5c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_sra_shl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    ash R1, R2
; EIS-NEXT:    neg R1
; EIS-NEXT:    ash R1, R0
; EIS-NEXT:    xor R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_sra_shl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov R2, R3
; EIS0-NEXT:    neg R3
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash R3, R0
; EIS0-NEXT:    ash R2, R1
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_sra_shl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 83 10        mov R2, R3
; OBJE-NEXT: 03 0b        neg R3
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 03 74        ash R3, R0
; OBJE-NEXT: 42 74        ash R2, R1
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_sra_shl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4]], %bb.[[LOOP]]
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP1:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP1]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V10]]:gr16alloc = ASR_r [[V9]], implicit-def $psw
; MIR-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V12]], %bb.[[LOOP1]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = XOR_rr [[V13]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_sra_shl
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = NEG_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = XOR_rr [[V4]], killed [[V2]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0


; --- в памяти -----------------------------------------------------------------
define i16 @v_store_shl(ptr %p, i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  store i16 %r, ptr %p
  ret i16 %r
}
; CHECK-LABEL: v_store_shl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_2
; CHECK-NEXT: .LBB8_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB8_1
; CHECK-NEXT: .LBB8_2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, @R1
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_store_shl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB8_2
; OPT-NEXT: .LBB8_1:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R2, .LBB8_1
; OPT-NEXT: .LBB8_2:
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_store_shl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_store_shl+0x3a>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_store_shl+0x20>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 09 10        mov R0, @R1
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_store_shl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    ash R2, R1
; EIS-NEXT:    mov R1, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_store_shl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    ash R2, R0
; EIS0-NEXT:    mov R0, @R1
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_store_shl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 02 74        ash R2, R0
; OBJE-NEXT: 09 10        mov R0, @R1
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_store_shl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V8]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_store_shl
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASH_rr [[V2]], [[V1]], implicit-def $psw
; MIRE-NEXT:  MOV_mr 1, [[V0]], 0, [[V3]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0


; --- внутри последовательности вызова -----------------------------------------
; Планировщик -O1+ может втащить сдвиг между ADJCALLSTACKDOWN и CALL: новые
; блоки цикла обязаны нести размер кадра вызова (дефект (b) E2.5).
define i16 @v_shl_call(i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  %s = call i16 @sink(i16 %r, i16 %n)
  ret i16 %s
}
; CHECK-LABEL: v_shl_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB9_2
; CHECK-NEXT: .LBB9_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_1
; CHECK-NEXT: .LBB9_2:
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, sink
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_shl_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB9_2
; OPT-NEXT: .LBB9_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB9_1
; OPT-NEXT: .LBB9_2:
; OPT-NEXT:    jsr PC, sink
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_shl_call>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_shl_call+0x3a>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_shl_call+0x20>
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_shl_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    ash R2, R0
; EIS-NEXT:    jsr PC, sink
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_shl_call:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    tst -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    ash R2, R0
; EIS0-NEXT:    mov SP, R1
; EIS0-NEXT:    mov R2, @R1
; EIS0-NEXT:    jsr PC, sink
; EIS0-NEXT:    tst (SP)+
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_shl_call>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 0b        tst -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 02 74        ash R2, R0
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJE-NEXT: d6 0b        tst (SP)+
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_shl_call
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  BRCC_r 373, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  CALL @sink, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_shl_call
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  MOV_mr 1, [[V1]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASH_rr [[V0]], [[V2]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  CALL @sink, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIRE-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0


define i16 @v_srl_call(i16 %x, i16 %n, i16 %y) nounwind {
  %r = lshr i16 %x, %n
  %s = call i16 @sink(i16 %r, i16 %n)
  %t = add i16 %s, %y
  ret i16 %t
}
; CHECK-LABEL: v_srl_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB10_2
; CHECK-NEXT: .LBB10_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT: .LBB10_2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, sink
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_srl_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB10_2
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB10_1
; OPT-NEXT: .LBB10_2:
; OPT-NEXT:    jsr PC, sink
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_srl_call>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <v_srl_call+0x46>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <v_srl_call+0x2a>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_srl_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov R3, @R2
; EIS-NEXT:    clr R0
; EIS-NEXT:    neg R3
; EIS-NEXT:    ashc R3, R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, sink
; EIS-NEXT:    mov 14(SP), R1
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_srl_call:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    tst -(SP)
; EIS0-NEXT:    mov 20(SP), R1
; EIS0-NEXT:    mov 16(SP), R3
; EIS0-NEXT:    clr R4
; EIS0-NEXT:       ; kill: def $r4 killed $r4 def $r4_r5
; EIS0-NEXT:    mov R0, R5
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    neg R0
; EIS0-NEXT:    ashc R0, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    mov SP, R2
; EIS0-NEXT:    mov R3, @R2
; EIS0-NEXT:    jsr PC, sink
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    tst (SP)+
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_srl_call>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: e6 0b        tst -(SP)
; OBJE-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: 04 0a        clr R4
; OBJE-NEXT: 05 10        mov R0, R5
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 00 0b        neg R0
; OBJE-NEXT: 00 77        ashc R0, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 82 11        mov SP, R2
; OBJE-NEXT: ca 10        mov R3, @R2
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: d6 0b        tst (SP)+
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_srl_call
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  BRCC_r 373, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  CALL @sink, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V9]], killed [[V10]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_srl_call
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  MOV_mr 1, [[V1]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = CLR_r implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V3]], %subreg.sub_hi, [[V0]], %subreg.sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = NEG_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V4]], [[V5]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V6]].sub_lo
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  CALL @sink, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIRE-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_rr [[V8]], killed [[V9]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V10]]
; MIRE-NEXT:  RET implicit $r0


; --- внутри цикла IR: вложенный SOB-цикл --------------------------------------
define i16 @v_shl_in_loop(i16 %x, i16 %n, i16 %m) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %t = add i16 %i, %x
  %s = shl i16 %t, %n
  %anext = xor i16 %acc, %s
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, %m
  br i1 %cc, label %loop, label %exit
exit:
  ret i16 %anext
}
; CHECK-LABEL: v_shl_in_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 36(SP), R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB11_1
; CHECK-NEXT: .LBB11_1:
; CHECK-NEXT:       ; =>This Loop Header: Depth=1
; CHECK-NEXT:       ;     Child Loop BB11_2 Depth 2
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB11_3
; CHECK-NEXT: .LBB11_2:
; CHECK-NEXT:       ;   Parent Loop BB11_1 Depth=1
; CHECK-NEXT:       ; =>  This Inner Loop Header: Depth=2
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB11_2
; CHECK-NEXT: .LBB11_3:
; CHECK-NEXT:       ;   in Loop: Header=BB11_1 Depth=1
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB11_1
; CHECK-NEXT:    br .LBB11_4
; CHECK-NEXT: .LBB11_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_shl_in_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    br .LBB11_2
; OPT-NEXT: .LBB11_1:
; OPT-NEXT:       ;   in Loop: Header=BB11_2 Depth=1
; OPT-NEXT:    xor R5, R0
; OPT-NEXT:    add #1, R4
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    bge .LBB11_4
; OPT-NEXT: .LBB11_2:
; OPT-NEXT:       ; =>This Loop Header: Depth=1
; OPT-NEXT:       ;     Child Loop BB11_3 Depth 2
; OPT-NEXT:    mov 0(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    add R4, R5
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB11_1
; OPT-NEXT: .LBB11_3:
; OPT-NEXT:       ;   Parent Loop BB11_2 Depth=1
; OPT-NEXT:       ; =>  This Inner Loop Header: Depth=2
; OPT-NEXT:    asl R5
; OPT-NEXT:    sob R3, .LBB11_3
; OPT-NEXT:    br .LBB11_1
; OPT-NEXT: .LBB11_4:
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_shl_in_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 14 00  sub #24, SP
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <v_shl_in_loop+0x2e>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_shl_in_loop+0x70>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_shl_in_loop+0x56>
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: cb 05        blt {{[0-7]+}} <v_shl_in_loop+0x2e>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <v_shl_in_loop+0x9a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 14 00  add #24, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_shl_in_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 16(SP), R2
; EIS-NEXT:    mov 14(SP), R3
; EIS-NEXT:    mov R0, R4
; EIS-NEXT: .LBB11_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    mov R1, R5
; EIS-NEXT:    add R4, R5
; EIS-NEXT:    ash R3, R5
; EIS-NEXT:    xor R5, R0
; EIS-NEXT:    add #1, R4
; EIS-NEXT:    cmp R4, R2
; EIS-NEXT:    blt .LBB11_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_shl_in_loop:
; EIS0:       ; %bb.0:                                ; %entry
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    sub #14, SP
; EIS0-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    mov 32(SP), R1
; EIS0-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 30(SP), R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    br .LBB11_1
; EIS0-NEXT: .LBB11_1:
; EIS0-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R4                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R5                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    add R5, R3
; EIS0-NEXT:    ash R4, R3
; EIS0-NEXT:    xor R3, R2
; EIS0-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    add #1, R0
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    cmp R0, R1
; EIS0-NEXT:    blt .LBB11_1
; EIS0-NEXT:    br .LBB11_2
; EIS0-NEXT: .LBB11_2:
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #14, SP
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_shl_in_loop>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 0c 00  sub #14, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJE-NEXT: 00 01        br {{[0-7]+}} <v_shl_in_loop+0x32>
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 84 1d 06 00  mov 6(SP), R4
; OBJE-NEXT: 85 1d 02 00  mov 2(SP), R5
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 43 61        add R5, R3
; OBJE-NEXT: c4 74        ash R4, R3
; OBJE-NEXT: c2 78        xor R3, R2
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: c0 65 01 00  add #1, R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJE-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJE-NEXT: 01 20        cmp R0, R1
; OBJE-NEXT: e7 05        blt {{[0-7]+}} <v_shl_in_loop+0x32>
; OBJE-NEXT: 00 01        br {{[0-7]+}} <v_shl_in_loop+0x66>
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0c 00  add #14, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_shl_in_loop
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V4]], implicit-def dead $psw
; MIR-NEXT:  BRCC_r 373, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V10:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11]]:gr16alloc = ASL_r [[V10]], implicit-def $psw
; MIR-NEXT:  [[V13]]:gr16alloc = DEC_r [[V12]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V13]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V14:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = XOR_rr [[V6]], killed [[V14]], implicit-def dead $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ADD_ir [[V4]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 397, [[V5]], [[V2]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_shl_in_loop
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V5]], implicit-def dead $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ASH_rr [[V9]], [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V8]]:gr16alloc = XOR_rr [[V7]], killed [[V10]], implicit-def dead $psw
; MIRE-NEXT:  [[V6]]:gr16alloc = ADD_ir [[V5]], 1, implicit-def dead $psw
; MIRE-NEXT:  BRCC_rr 397, [[V6]], [[V2]], %bb.[[LOOP]], implicit-def dead $psw, implicit $psw
; MIRE-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0


; --- давление регистров -------------------------------------------------------
define i16 @v_pressure(i16 %a, i16 %b, i16 %c, i16 %d, i16 %n) nounwind {
  %p = add i16 %a, %b
  %q = xor i16 %b, %c
  %r = sub i16 %c, %d
  %s = shl i16 %d, %n
  %t = add i16 %p, %q
  %u = xor i16 %r, %s
  %v = add i16 %t, %u
  %w = add i16 %v, %n
  ret i16 %w
}
; CHECK-LABEL: v_pressure:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov 30(SP), R2
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    add R3, R4
; CHECK-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    xor R2, R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R1, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB12_2
; CHECK-NEXT: .LBB12_1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB12_1
; CHECK-NEXT: .LBB12_2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_pressure:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB12_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    mov R1, R4
; OPT-NEXT: .LBB12_2:
; OPT-NEXT:    asl R3
; OPT-NEXT:    sob R4, .LBB12_2
; OPT-NEXT: .LBB12_3:
; OPT-NEXT:    mov 16(SP), R4
; OPT-NEXT:    mov R4, R5
; OPT-NEXT:    sub R2, R5
; OPT-NEXT:    xor R3, R5
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    xor R2, R4
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_pressure>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0c 00  sub #14, SP
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: c4 60        add R3, R4
; OBJ-NEXT: 36 11 02 00  mov R4, 2(SP)
; OBJ-NEXT: 83 78        xor R2, R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 42 e0        sub R1, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <v_pressure+0x5c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <v_pressure+0x42>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 84 1d 04 00  mov 4(SP), R4
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_pressure:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 22(SP), R1
; EIS-NEXT:    mov 20(SP), R2
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    ash R1, R3
; EIS-NEXT:    mov 16(SP), R4
; EIS-NEXT:    mov R4, R5
; EIS-NEXT:    sub R2, R5
; EIS-NEXT:    xor R3, R5
; EIS-NEXT:    mov 14(SP), R2
; EIS-NEXT:    xor R2, R4
; EIS-NEXT:    add R2, R0
; EIS-NEXT:    add R4, R0
; EIS-NEXT:    add R5, R0
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_pressure:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov 20(SP), R1
; EIS0-NEXT:    mov 16(SP), R3
; EIS0-NEXT:    mov 14(SP), R2
; EIS0-NEXT:    mov 12(SP), R4
; EIS0-NEXT:    add R4, R0
; EIS0-NEXT:    xor R2, R4
; EIS0-NEXT:    sub R3, R2
; EIS0-NEXT:    ash R1, R3
; EIS0-NEXT:    add R4, R0
; EIS0-NEXT:    xor R3, R2
; EIS0-NEXT:    add R2, R0
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_pressure>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: 00 61        add R4, R0
; OBJE-NEXT: 84 78        xor R2, R4
; OBJE-NEXT: c2 e0        sub R3, R2
; OBJE-NEXT: c1 74        ash R1, R3
; OBJE-NEXT: 00 61        add R4, R0
; OBJE-NEXT: c2 78        xor R3, R2
; OBJE-NEXT: 80 60        add R2, R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_pressure
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = SUB_rr [[V9]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = XOR_rr [[V10]], killed [[V8]], implicit-def dead $psw
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = XOR_rr [[V12]], [[V9]], implicit-def dead $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V12]], implicit-def dead $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = ADD_rr [[V14]], killed [[V13]], implicit-def dead $psw
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = ADD_rr [[V15]], killed [[V11]], implicit-def dead $psw
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADD_rr [[V16]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V17]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_pressure
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASH_rr [[V2]], [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], [[V2]], implicit-def dead $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = XOR_rr [[V5]], killed [[V3]], implicit-def dead $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V4]], implicit-def dead $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V7]], implicit-def dead $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_rr [[V9]], killed [[V8]], implicit-def dead $psw
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V10]], killed [[V6]], implicit-def dead $psw
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADD_rr [[V11]], [[V1]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V12]]
; MIRE-NEXT:  RET implicit $r0


; --- i8: promoted-значение, младший байт результата ---------------------------
define i8 @v_lshr8(i8 %x, i8 %n) nounwind {
  %r = lshr i8 %x, %n
  ret i8 %r
}
; CHECK-LABEL: v_lshr8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB13_2
; CHECK-NEXT: .LBB13_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB13_1
; CHECK-NEXT: .LBB13_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: v_lshr8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB13_2
; OPT-NEXT: .LBB13_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB13_1
; OPT-NEXT: .LBB13_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <v_lshr8>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 81 10        mov R2, R1
; OBJ-NEXT: c1 45 00 ff  bic #177400, R1
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <v_lshr8+0x42>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <v_lshr8+0x26>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: v_lshr8:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    movb 6(SP), R2
; EIS-NEXT:    bic #177400, R2
; EIS-NEXT:    bic #177400, R1
; EIS-NEXT:    clr R0
; EIS-NEXT:    neg R2
; EIS-NEXT:    ashc R2, R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: v_lshr8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    bic #177400, R3
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    bic #177400, R2
; EIS0-NEXT:    clr R0
; EIS0-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    neg R2
; EIS0-NEXT:    ashc R2, R0
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <v_lshr8>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: c3 45 00 ff  bic #177400, R3
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: c2 45 00 ff  bic #177400, R2
; OBJE-NEXT: 00 0a        clr R0
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 02 0b        neg R2
; OBJE-NEXT: 02 76        ashc R2, R0
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: v_lshr8
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOVB_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s8) from %fixed-stack.0, align 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65280, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65280, implicit-def dead $psw
; MIR-NEXT:  BRCC_r 373, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8]]:gr16alloc = DEC_r [[V7]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V8]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V6]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: v_lshr8
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOVB_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s8) from %fixed-stack.0, align 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIC_ir [[V1]], 65280, implicit-def dead $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65280, implicit-def dead $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = CLR_r implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V4]], %subreg.sub_hi, [[V3]], %subreg.sub_lo
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = NEG_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V5]], [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY [[V7]].sub_lo
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0

