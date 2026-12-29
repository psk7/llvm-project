; Сдвиги i16 на константу (PDP11.md §8.1; шаги E3.10/E3.11). Процессор
; по умолчанию
; (generic = база PDP-11/40 без EIS).
;
; Что закреплено (таблица §8.1, столбец «Без EIS»):
;   * n = 1..3 — повторения: «asl R» / «asr R» / «(clc; ror R) x n»;
;   * n = 8 — «swab R; clrb R» / «swab R; movb R,R» / «swab R; bic #177400,R»;
;   * n = 9..11 — последовательность n = 8 + (n - 8) повторений;
;   * n = 15 — «ror R; ror R; bic #77777,R» / «tst R; sxt R» / «rol R; rol R;
;     bic #177776,R» (CLR между сдвигами через C запрещён — он сбрасывает C);
;   * n = 4..7 и 12..14 — цикл SOB «mov #n,Rc; 1: шаг; sob Rc,1b» (E3.11;
;     до регаллокации обратная ветвь — «dec Rc; tst Rc; bne 1b», проход
;     PDP11FormSOB сливает её в sob; на -O0 копий между dec и ветвью нет
;     только у коалесцера — CHECK показывает неслитую форму);
;   * переменная величина — цикл SOB с проверкой нуля «mov Rc,n; tst Rc;
;     beq 2f; 1: шаг; sob Rc,1b; 2:» (E3.11).
; Псевдо SHL16/SRA16/SRL16 раскрываются ПОСЛЕ регаллокации (на месте), поэтому
; цепочка «tst; sxt» (sra 15, расширение знака i16 -> i32) неразделима для всех
; общих проходов — в том числе под давлением регистров (sext_pressure).
; Свёртки DAGCombiner, приходящие в LowerShift как сдвиги: «x * 2^k»,
; «x u/ 2^k», «x u% 2^k» (and); знаковое «x / 2^k» остаётся делением
; (isIntDivCheap, E3.9).
; Блоки CHECK/OPT — тела функций; MIR — после ISel (-O2, оба конвейера):
; псевдо SHL16/…, цикл — уже раскрытая пара блоков (PHI, DEC_r, BRCC_r).
; Симулятор: e311-sim.py.

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером, листинги objdump побайтово равны.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; MIR сразу после ISel (-O2, оба пайплайна): псевдо SHL16/SRA16/SRL16
; «dst = <сдвиг> src, #amt» (раскрытие — после регаллокации); класс цикла —
; уже раскрытая пара блоков (PHI, DEC_r + BRCC_r).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @callee(i16)

; --- shl: вся таблица ---------------------------------------------------------
define i16 @shl_c1(i16 %x) nounwind {
  %r = shl i16 %x, 1
  ret i16 %r
}
; CHECK-LABEL: shl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c1>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c2(i16 %x) nounwind {
  %r = shl i16 %x, 2
  ret i16 %r
}
; CHECK-LABEL: shl_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c2>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c3(i16 %x) nounwind {
  %r = shl i16 %x, 3
  ret i16 %r
}
; CHECK-LABEL: shl_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c3>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c4(i16 %x) nounwind {
  %r = shl i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: shl_c4:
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

; OPT-LABEL: shl_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB3_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <shl_c4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c7(i16 %x) nounwind {
  %r = shl i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: shl_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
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

; OPT-LABEL: shl_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB4_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB4_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <shl_c7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c8(i16 %x) nounwind {
  %r = shl i16 %x, 8
  ret i16 %r
}
; CHECK-LABEL: shl_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    clrb R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    clrb R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c9(i16 %x) nounwind {
  %r = shl i16 %x, 9
  ret i16 %r
}
; CHECK-LABEL: shl_c9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    clrb R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c9:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    clrb R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c9>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c10(i16 %x) nounwind {
  %r = shl i16 %x, 10
  ret i16 %r
}
; CHECK-LABEL: shl_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    clrb R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    clrb R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c10>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c11(i16 %x) nounwind {
  %r = shl i16 %x, 11
  ret i16 %r
}
; CHECK-LABEL: shl_c11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    clrb R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c11:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    clrb R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c11>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c12(i16 %x) nounwind {
  %r = shl i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: shl_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB9_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB9_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <shl_c12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c14(i16 %x) nounwind {
  %r = shl i16 %x, 14
  ret i16 %r
}
; CHECK-LABEL: shl_c14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #16, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #16, R1
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB10_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0e 00  mov #16, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <shl_c14+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 14, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c15(i16 %x) nounwind {
  %r = shl i16 %x, 15
  ret i16 %r
}
; CHECK-LABEL: shl_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    bic #77777, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    ror R0
; OPT-NEXT:    ror R0
; OPT-NEXT:    bic #77777, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c15>:
; OBJ: 00 0c        ror R0
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c0 45 ff 7f  bic #77777, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- sra: вся таблица ---------------------------------------------------------
define i16 @sra_c1(i16 %x) nounwind {
  %r = ashr i16 %x, 1
  ret i16 %r
}
; CHECK-LABEL: sra_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c1>:
; OBJ: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c2(i16 %x) nounwind {
  %r = ashr i16 %x, 2
  ret i16 %r
}
; CHECK-LABEL: sra_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c2>:
; OBJ: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c3(i16 %x) nounwind {
  %r = ashr i16 %x, 3
  ret i16 %r
}
; CHECK-LABEL: sra_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c3>:
; OBJ: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c4(i16 %x) nounwind {
  %r = ashr i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: sra_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB15_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB15_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB15_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra_c4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c7(i16 %x) nounwind {
  %r = ashr i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: sra_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB16_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB16_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB16_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra_c7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c8(i16 %x) nounwind {
  %r = ashr i16 %x, 8
  ret i16 %r
}
; CHECK-LABEL: sra_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 90        movb R0, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c9(i16 %x) nounwind {
  %r = ashr i16 %x, 9
  ret i16 %r
}
; CHECK-LABEL: sra_c9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c9:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c9>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 90        movb R0, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c11(i16 %x) nounwind {
  %r = ashr i16 %x, 11
  ret i16 %r
}
; CHECK-LABEL: sra_c11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c11:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c11>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 90        movb R0, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c12(i16 %x) nounwind {
  %r = ashr i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: sra_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB20_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB20_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB20_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB20_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra_c12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c14(i16 %x) nounwind {
  %r = ashr i16 %x, 14
  ret i16 %r
}
; CHECK-LABEL: sra_c14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #16, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB21_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB21_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #16, R1
; OPT-NEXT: .LBB21_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB21_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0e 00  mov #16, R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra_c14+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 14, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c15(i16 %x) nounwind {
  %r = ashr i16 %x, 15
  ret i16 %r
}
; CHECK-LABEL: sra_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c15>:
; OBJ: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- srl: вся таблица ---------------------------------------------------------
define i16 @srl_c1(i16 %x) nounwind {
  %r = lshr i16 %x, 1
  ret i16 %r
}
; CHECK-LABEL: srl_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c1>:
; OBJ: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c2(i16 %x) nounwind {
  %r = lshr i16 %x, 2
  ret i16 %r
}
; CHECK-LABEL: srl_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c2>:
; OBJ: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c3(i16 %x) nounwind {
  %r = lshr i16 %x, 3
  ret i16 %r
}
; CHECK-LABEL: srl_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c3>:
; OBJ: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c4(i16 %x) nounwind {
  %r = lshr i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: srl_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB26_1:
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
; CHECK-NEXT:    bne .LBB26_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB26_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB26_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <srl_c4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c7(i16 %x) nounwind {
  %r = lshr i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: srl_c7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_1:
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
; CHECK-NEXT:    bne .LBB27_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB27_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB27_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <srl_c7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c8(i16 %x) nounwind {
  %r = lshr i16 %x, 8
  ret i16 %r
}
; CHECK-LABEL: srl_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c9(i16 %x) nounwind {
  %r = lshr i16 %x, 9
  ret i16 %r
}
; CHECK-LABEL: srl_c9:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c9:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c9>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c10(i16 %x) nounwind {
  %r = lshr i16 %x, 10
  ret i16 %r
}
; CHECK-LABEL: srl_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c10>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c11(i16 %x) nounwind {
  %r = lshr i16 %x, 11
  ret i16 %r
}
; CHECK-LABEL: srl_c11:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c11:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c11>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c12(i16 %x) nounwind {
  %r = lshr i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: srl_c12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB32_1:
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
; CHECK-NEXT:    bne .LBB32_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB32_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB32_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <srl_c12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c13(i16 %x) nounwind {
  %r = lshr i16 %x, 13
  ret i16 %r
}
; CHECK-LABEL: srl_c13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB33_1:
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
; CHECK-NEXT:    bne .LBB33_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c13:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB33_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB33_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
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
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <srl_c13+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 13, implicit-def $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c15(i16 %x) nounwind {
  %r = lshr i16 %x, 15
  ret i16 %r
}
; CHECK-LABEL: srl_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    rol R0
; OPT-NEXT:    rol R0
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c15>:
; OBJ: 40 0c        rol R0
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: c0 45 fe ff  bic #177776, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- переменная величина: libcall (до E3.11) ----------------------------------
define i16 @shl_v(i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: shl_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB35_2
; CHECK-NEXT: .LBB35_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB35_1
; CHECK-NEXT: .LBB35_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB35_2
; OPT-NEXT: .LBB35_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB35_1
; OPT-NEXT: .LBB35_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <shl_v+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <shl_v+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_v(i16 %x, i16 %n) nounwind {
  %r = ashr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: sra_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB36_2
; CHECK-NEXT: .LBB36_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB36_1
; CHECK-NEXT: .LBB36_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB36_2
; OPT-NEXT: .LBB36_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB36_1
; OPT-NEXT: .LBB36_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <sra_v+0x34>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f3 02        bne {{[0-7]+}} <sra_v+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V3]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_v(i16 %x, i16 %n) nounwind {
  %r = lshr i16 %x, %n
  ret i16 %r
}
; CHECK-LABEL: srl_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB37_2
; CHECK-NEXT: .LBB37_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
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

; OPT-LABEL: srl_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB37_2
; OPT-NEXT: .LBB37_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB37_1
; OPT-NEXT: .LBB37_2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0e 03        beq {{[0-7]+}} <srl_v+0x36>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f2 02        bne {{[0-7]+}} <srl_v+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 373, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V2:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = DEC_r [[V4]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V3]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


; --- исходник жив дальше: результат в другом регистре -------------------------
define i16 @shl_live(i16 %x, i16 %y) nounwind {
  %r = shl i16 %x, 2
  %s = xor i16 %x, %y
  %t = or i16 %r, %s
  ret i16 %t
}
; CHECK-LABEL: shl_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = XOR_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_live(i16 %x, i16 %y) nounwind {
  %r = ashr i16 %x, 15
  %s = xor i16 %x, %y
  %t = add i16 %r, %s
  ret i16 %t
}
; CHECK-LABEL: sra_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = XOR_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADD_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_live(i16 %x, i16 %y) nounwind {
  %r = lshr i16 %x, 8
  %s = sub i16 %x, %y
  %t = or i16 %r, %s
  ret i16 %t
}
; CHECK-LABEL: srl_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    swab R2
; OPT-NEXT:    bic #177400, R2
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    bis R2, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SUB_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- свёртки DAGCombiner: умножение и беззнаковое деление на степень двойки -------
define i16 @mul_2(i16 %x) nounwind {
  %r = mul i16 %x, 2
  ret i16 %r
}
; CHECK-LABEL: mul_2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul_2:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul_2>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: mul_2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @mul_8(i16 %x) nounwind {
  %r = mul i16 %x, 8
  ret i16 %r
}
; CHECK-LABEL: mul_8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul_8:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul_8>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: mul_8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @mul_256(i16 %x) nounwind {
  %r = mul i16 %x, 256
  ret i16 %r
}
; CHECK-LABEL: mul_256:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    clrb R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul_256:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    clrb R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul_256>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: mul_256
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @mul_32768(i16 %x) nounwind {
  %r = mul i16 %x, -32768
  ret i16 %r
}
; CHECK-LABEL: mul_32768:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    bic #77777, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: mul_32768:
; OPT:       ; %bb.0:
; OPT-NEXT:    ror R0
; OPT-NEXT:    ror R0
; OPT-NEXT:    bic #77777, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul_32768>:
; OBJ: 00 0c        ror R0
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c0 45 ff 7f  bic #77777, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: mul_32768
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @udiv_2(i16 %x) nounwind {
  %r = udiv i16 %x, 2
  ret i16 %r
}
; CHECK-LABEL: udiv_2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: udiv_2:
; OPT:       ; %bb.0:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <udiv_2>:
; OBJ: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: udiv_2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @udiv_256(i16 %x) nounwind {
  %r = udiv i16 %x, 256
  ret i16 %r
}
; CHECK-LABEL: udiv_256:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    swab R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: udiv_256:
; OPT:       ; %bb.0:
; OPT-NEXT:    swab R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <udiv_256>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: udiv_256
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @urem_8(i16 %x) nounwind {
  %r = urem i16 %x, 8
  ret i16 %r
}
; CHECK-LABEL: urem_8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177770, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: urem_8:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177770, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <urem_8>:
; OBJ: c0 45 f8 ff  bic #177770, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: urem_8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65528, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; знаковое деление на степень двойки остаётся делением (E3.9): libcall __divhi3
define i16 @sdiv_4(i16 %x) nounwind {
  %r = sdiv i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: sdiv_4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #4, @R1
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sdiv_4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #4, @R1
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sdiv_4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 04 00  mov #4, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sdiv_4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 4, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__divhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


; --- расширение знака i16 -> i32 / i64: старшее слово = «sra lo,15» = «tst; sxt» --
define i32 @sext_32(i16 %x) nounwind {
  %r = sext i16 %x to i32
  ret i32 %r
}
; CHECK-LABEL: sext_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_32>:
; OBJ: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


; x жив и после расширения: старшее слово считается в другом регистре
define i32 @sext_32_live(i16 %x) nounwind {
  %r = sext i16 %x to i32
  %s = add i16 %x, 3
  %t = zext i16 %s to i32
  %u = add i32 %r, %t
  ret i32 %u
}
; CHECK-LABEL: sext_32_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    add #3, R3
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext_32_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    add #3, R2
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_32_live>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: c3 65 03 00  add #3, R3
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_32_live
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V1]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADC_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], [[V3]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


define i64 @sext_64(i16 %x) nounwind {
  %r = sext i16 %x to i64
  ret i64 %r
}
; CHECK-LABEL: sext_64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov #37, 4(R0)
; CHECK-NEXT:    jsr PC, __ashrsi3
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext_64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    sxt R3
; OPT-NEXT:    mov R3, 2(R0)
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov #37, 4(R0)
; OPT-NEXT:    jsr PC, __ashrsi3
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R1, R5
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    mov R4, R2
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_64>:
; OBJ: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c2 0d        sxt R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f0 15 1f 00 04 00 mov #37, 4(R0)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashrsi3
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 6, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  MOV_mr 6, [[V1]], 2, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, [[V0]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_im 6, [[V1]], 4, 31, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  CALL &__ashrsi3, csr_pdp11_ret32, implicit-def dead $psw, implicit-def $r6, implicit-def $r0, implicit-def $r1
; MIR-NEXT:  ADJCALLSTACKUP 6, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r1
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V3]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


; знак числа как число: (x < 0) ? -1 : 0 через ashr 15
define i16 @sign_of(i16 %x) nounwind {
  %r = ashr i16 %x, 15
  ret i16 %r
}
; CHECK-LABEL: sign_of:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sign_of:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sign_of>:
; OBJ: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sign_of
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- давление регистров вокруг «tst; sxt» (-O0 и -O2): спиллы не рвут
; цепочку — раскрытие после регаллокации ---------------------------------------
define i32 @sext_pressure(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
  %p = add i16 %a, %b
  %q = xor i16 %b, %c
  %s = mul i16 %c, %d
  %t = sub i16 %d, %a
  %e = sext i16 %p to i32
  %u = or i16 %q, %s
  %v = and i16 %t, %p
  %w = add i16 %u, %v
  %z = zext i16 %w to i32
  %y = add i32 %e, %z
  ret i32 %y
}
; CHECK-LABEL: sext_pressure:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov R1, R4
; CHECK-NEXT:    add R3, R4
; CHECK-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    xor R0, R3
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov R2, @R4
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sub R1, R2
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    bis R4, R3
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    com R4
; CHECK-NEXT:    bic R4, R2
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext_pressure:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    xor R0, R4
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    bis R4, R0
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    sub R1, R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    com R1
; OPT-NEXT:    bic R1, R3
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_pressure>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 44 10        mov R1, R4
; OBJ-NEXT: c4 60        add R3, R4
; OBJ-NEXT: 36 11 02 00  mov R4, 2(SP)
; OBJ-NEXT: 03 78        xor R0, R3
; OBJ-NEXT: 84 11        mov SP, R4
; OBJ-NEXT: 8c 10        mov R2, @R4
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __mulhi3
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 42 e0        sub R1, R2
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 03 51        bis R4, R3
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 44 0a        com R4
; OBJ-NEXT: 02 41        bic R4, R2
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_pressure
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = XOR_rr [[V4]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  CALL &__mulhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = BIS_rr [[V5]], [[V6]], implicit-def dead $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = SUB_rr [[V2]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = COM_r [[V8]], implicit-def $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = BIC_rr [[V9]], [[V10]], implicit-def $psw
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADD_rr [[V7]], killed [[V11]], implicit-def dead $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = SRA16 [[V8]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = ADD_rr [[V8]], [[V12]], implicit-def $psw
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = ADC_r [[V13]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADD_rr [[V16]], [[V14]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V15]]
; MIR-NEXT:  $r1 = COPY [[V17]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


define i32 @sext_pressure2(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) nounwind {
  %p = add i16 %a, %b
  %q = sub i16 %b, %c
  %s = xor i16 %c, %d
  %t = and i16 %d, %e
  %u = or i16 %e, %a
  %x = sext i16 %q to i32
  %v = add i16 %p, %s
  %w = add i16 %t, %u
  %y = add i16 %v, %w
  %z = sext i16 %y to i32
  %r = add i32 %x, %z
  ret i32 %r
}
; CHECK-LABEL: sext_pressure2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 22(SP), R4
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R5
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    sub R5, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    xor R2, R5
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    com R0
; CHECK-NEXT:    bic R0, R2
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R4
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    add R5, R3
; CHECK-NEXT:    add R4, R2
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sext_pressure2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov R3, R4
; OPT-NEXT:    bis R0, R4
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    com R3
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    bic R3, R2
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    xor R3, R1
; OPT-NEXT:    mov 10(SP), R4
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    sub R3, R4
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R2
; OPT-NEXT:    tst R4
; OPT-NEXT:    sxt R1
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_pressure2>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 84 1d 12 00  mov 22(SP), R4
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 85 1d 0e 00  mov 16(SP), R5
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 40 e1        sub R5, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 85 78        xor R2, R5
; OBJ-NEXT: 00 11        mov R4, R0
; OBJ-NEXT: 40 0a        com R0
; OBJ-NEXT: 02 40        bic R0, R2
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 44 50        bis R1, R4
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 43 61        add R5, R3
; OBJ-NEXT: 02 61        add R4, R2
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c2 0d        sxt R2
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_pressure2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = BIS_rr [[V1]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COM_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIC_rr [[V3]], [[V4]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V9]], implicit-def dead $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V10]], killed [[V8]], implicit-def dead $psw
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADD_rr [[V11]], killed [[V6]], implicit-def dead $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = SUB_rr [[V9]], [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = SRA16 [[V12]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = SRA16 [[V13]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = ADD_rr [[V13]], [[V12]], implicit-def $psw
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADC_r [[V15]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V17]], [[V14]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  $r1 = COPY [[V18]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


; --- i8: продвинутый тип (сдвиг i16, младший байт результата) -----------------
define i8 @shl8_c3(i8 %x) nounwind {
  %r = shl i8 %x, 3
  ret i8 %r
}
; CHECK-LABEL: shl8_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl8_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl8_c3>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl8_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i8 @lshr8_c1(i8 %x) nounwind {
  %r = lshr i8 %x, 1
  ret i8 %r
}
; CHECK-LABEL: lshr8_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bic #177401, R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: lshr8_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177401, R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <lshr8_c1>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c0 45 01 ff  bic #177401, R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: lshr8_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65281, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRL16 killed [[V1]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


define i8 @ashr8_c2(i8 %x) nounwind {
  %r = ashr i8 %x, 2
  ret i8 %r
}
; CHECK-LABEL: ashr8_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    movb R1, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ashr8_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ashr8_c2>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 90        movb R1, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: ashr8_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOVB_rr [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 killed [[V1]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0


define i32 @ashr8_32(i8 %x) nounwind {
  %y = sext i8 %x to i16
  %r = ashr i16 %y, 1
  %z = sext i16 %r to i32
  ret i32 %z
}
; CHECK-LABEL: ashr8_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ashr8_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ashr8_32>:
; OBJ: 01 90        movb R0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: ashr8_32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOVB_rr [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V1]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRA16 [[V1]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1


; --- в цикле и как аргумент вызова --------------------------------------------
define i16 @shl_loop(i16 %x, i16 %n) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %s = shl i16 %acc, 1
  %anext = xor i16 %s, %x
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, %n
  br i1 %cc, label %loop, label %exit
exit:
  ret i16 %anext
}
; CHECK-LABEL: shl_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB59_1
; CHECK-NEXT: .LBB59_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB59_1
; CHECK-NEXT:    br .LBB59_2
; CHECK-NEXT: .LBB59_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT: .LBB59_1:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    asl R0
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blt .LBB59_1
; OPT-NEXT:       ; %bb.2:                                ; %exit
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <shl_loop+0x26>
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: eb 05        blt {{[0-7]+}} <shl_loop+0x26>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <shl_loop+0x52>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_loop
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = SHL16 [[V5]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V6]]:gr16alloc = XOR_rr [[V7]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ADD_ir [[V3]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 397, [[V4]], [[V2]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_call(i16 %x) nounwind {
  %r = shl i16 %x, 2
  %s = call i16 @callee(i16 %r)
  %t = ashr i16 %s, 15
  ret i16 %t
}
; CHECK-LABEL: shl_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jsr PC, callee
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    jsr PC, callee
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_call>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 callee
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_call
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  CALL @callee, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0

