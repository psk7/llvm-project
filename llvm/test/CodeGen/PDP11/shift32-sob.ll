; СДВИГИ i32 (PDP11.md §8.2; шаг E3.12): величина n = 16·q + r.
; До E3.12 — один вызов __ashlsi3/__ashrsi3/__lshrsi3 на весь сдвиг (кроме
; величин, кратных 16, — их раскладывал генерик пересылкой слов).
; Теперь (EmitInstrWithCustomInserter, emitWideShift):
;   * пересылка слов на q — материал DAG: нули (shl/srl) или знак «tst; sxt»
;     одного слова (sra), пересылок-команд нет;
;   * сдвиг оставшихся M слов на r: M = 1 — таблица i16 (E3.10/E3.11);
;     M = 2 — псевдо SHL32/SRA32/SRL32 (величина-константа) или SHL32V/…
;     (величина-регистр): цепочка ×r «asl lo; rol hi» / «asr hi; ror lo» /
;     «clc; ror hi; ror lo», пока она не длиннее цикла (по размеру: r <= 3
;     у shl/sra, r <= 2 у srl; равенство — цепочка), иначе цикл SOB с телом
;     из цепочки («mov #r,Rc; 1: …; dec Rc; tst Rc; bne 1b» -> sob проходом
;     PDP11FormSOB), переменная — цикл с проверкой нуля (псевдо-терминатор
;     BRCC_r «tst; beq», правило E2.5; n >= 32 — poison);
;   * +eis (M = 2): что не взяла цепочка (r >= 4 у shl/sra, r >= 3 у srl) и
;     переменные shl/sra — «ashc #±r,Reven» над парой (hi:lo) =
;     (чётный:нечётный), srl — «ashc #-r; bic #<верхние r бит>»; переменная —
;     «ashc Rc,Reven» / «neg Rc; ashc Rc,Reven» (быстрее цикла при +1..+3
;     словах); переменный srl — цикл (две пары (hi:lo) и (0:hi) дороже
;     вдвое); формы ASHC_PAIR_ri/ASHC_PAIR_rr.
; Слова с мёртвым результатом после последнего живого звена не вычисляются.
;
; Что закреплено:
;   * циклы (CHECK -O0, OPT -O2) и цепочки — точные тела;
;   * OBJ — аннотации <функция+смещ.> закрепляют цель каждого sob;
;   * EIS/EIS0 (+eis, -O2/-O0), OBJE;
;   * MIR после ISel (-O2): цепочки (ASL_r/ROL_r…), цикл — заголовки блоков,
;     PHI, DEC_r + BRCC_r; MIRE (+eis) — REG_SEQUENCE + ASHC_PAIR_ri,
;     COPY:sub_lo/sub_hi, BIC_ir.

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
; EIS (+eis): M = 2 -- что не взяла цепочка -- «ashc #±r,Reven» (+ «bic» для
; srl); переменные shl/sra -- «ashc Rc,Reven»; переменный srl и i64 -- как без EIS.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS0
; MIR после ISel (-O2, оба пайплайна): цепочки, цикл (заголовки блоков, PHI,
; DEC_r + BRCC_r), EIS-формы (MIRE).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIRE
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIRE

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i32 @f32(i32, i32)

define i32 @shl32_c1(i32 %x) nounwind {
  %r = shl i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: shl32_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c1>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c2(i32 %x) nounwind {
  %r = shl i32 %x, 2
  ret i32 %r
}
; CHECK-LABEL: shl32_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c2>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c2>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c3(i32 %x) nounwind {
  %r = shl i32 %x, 3
  ret i32 %r
}
; CHECK-LABEL: shl32_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c3>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c3>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V7]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c4(i32 %x) nounwind {
  %r = shl i32 %x, 4
  ret i32 %r
}
; CHECK-LABEL: shl32_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R2
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R2, .LBB3_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c4>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl32_c4+0x1e>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #4, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #4, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c4>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 04 00  ashc #4, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], 4, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c8(i32 %x) nounwind {
  %r = shl i32 %x, 8
  ret i32 %r
}
; CHECK-LABEL: shl32_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB4_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #10, R2
; OPT-NEXT: .LBB4_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R2, .LBB4_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c8>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl32_c8+0x1e>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #10, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #10, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c8>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 08 00  ashc #10, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c8
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c8
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], 8, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c15(i32 %x) nounwind {
  %r = shl i32 %x, 15
  ret i32 %r
}
; CHECK-LABEL: shl32_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB5_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB5_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #17, R2
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R2, .LBB5_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c15>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl32_c15+0x1e>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #17, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #17, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c15>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 0f 00  ashc #17, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c15
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c15
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], 15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c16(i32 %x) nounwind {
  %r = shl i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: shl32_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c16>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c17(i32 %x) nounwind {
  %r = shl i32 %x, 17
  ret i32 %r
}
; CHECK-LABEL: shl32_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c17>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c17>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c18(i32 %x) nounwind {
  %r = shl i32 %x, 18
  ret i32 %r
}
; CHECK-LABEL: shl32_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c18>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c18>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 2, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_c31(i32 %x) nounwind {
  %r = shl i32 %x, 31
  ret i32 %r
}
; CHECK-LABEL: shl32_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    bic #77777, R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R1
; OPT-NEXT:    bic #77777, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_c31>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: c1 45 ff 7f  bic #77777, R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R1
; EIS-NEXT:    bic #77777, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    bic #77777, R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_c31>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: c1 45 ff 7f  bic #77777, R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_v(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = shl i32 %x, %a
  ret i32 %r
}
; CHECK-LABEL: shl32_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB10_2
; CHECK-NEXT: .LBB10_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT: .LBB10_2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB10_2
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R2, .LBB10_1
; OPT-NEXT: .LBB10_2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <shl32_v+0x48>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <shl32_v+0x24>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc R0, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 12(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R1, R3
; EIS0-NEXT:    ashc R0, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_v>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 43 10        mov R1, R3
; OBJE-NEXT: 80 76        ashc R0, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V3]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_lo
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c1(i32 %x) nounwind {
  %r = ashr i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: sra32_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c1>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c2(i32 %x) nounwind {
  %r = ashr i32 %x, 2
  ret i32 %r
}
; CHECK-LABEL: sra32_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c2>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c2>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c3(i32 %x) nounwind {
  %r = ashr i32 %x, 3
  ret i32 %r
}
; CHECK-LABEL: sra32_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c3>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c3>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASR_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASR_r [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c4(i32 %x) nounwind {
  %r = ashr i32 %x, 4
  ret i32 %r
}
; CHECK-LABEL: sra32_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB14_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R2
; OPT-NEXT: .LBB14_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB14_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c4>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <sra32_c4+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-4, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-4, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c4>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 fc ff  ashc #177774, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASR_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -4, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c8(i32 %x) nounwind {
  %r = ashr i32 %x, 8
  ret i32 %r
}
; CHECK-LABEL: sra32_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB15_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #10, R2
; OPT-NEXT: .LBB15_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB15_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c8>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <sra32_c8+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-10, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-10, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c8>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f8 ff  ashc #177770, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c8
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASR_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c8
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -8, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c15(i32 %x) nounwind {
  %r = ashr i32 %x, 15
  ret i32 %r
}
; CHECK-LABEL: sra32_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB16_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #17, R2
; OPT-NEXT: .LBB16_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB16_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c15>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <sra32_c15+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-17, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-17, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c15>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f1 ff  ashc #177761, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c15
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASR_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c15
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c16(i32 %x) nounwind {
  %r = ashr i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: sra32_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c16>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: c1 0d        sxt R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c17(i32 %x) nounwind {
  %r = ashr i32 %x, 17
  ret i32 %r
}
; CHECK-LABEL: sra32_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c17>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    tst R1
; EIS-NEXT:    sxt R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    tst R1
; EIS0-NEXT:    sxt R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c17>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 80 0c        asr R0
; OBJE-NEXT: c1 0b        tst R1
; OBJE-NEXT: c1 0d        sxt R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c18(i32 %x) nounwind {
  %r = ashr i32 %x, 18
  ret i32 %r
}
; CHECK-LABEL: sra32_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c18>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    tst R1
; EIS-NEXT:    sxt R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    tst R1
; EIS0-NEXT:    sxt R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c18>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 80 0c        asr R0
; OBJE-NEXT: 80 0c        asr R0
; OBJE-NEXT: c1 0b        tst R1
; OBJE-NEXT: c1 0d        sxt R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 2, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_c31(i32 %x) nounwind {
  %r = ashr i32 %x, 31
  ret i32 %r
}
; CHECK-LABEL: sra32_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c31>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R1
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c31>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: c1 0d        sxt R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_v(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = ashr i32 %x, %a
  ret i32 %r
}
; CHECK-LABEL: sra32_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB21_2
; CHECK-NEXT: .LBB21_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB21_1
; CHECK-NEXT: .LBB21_2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB21_2
; OPT-NEXT: .LBB21_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB21_1
; OPT-NEXT: .LBB21_2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <sra32_v+0x48>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <sra32_v+0x24>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    neg R0
; EIS-NEXT:    ashc R0, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 12(SP), R0
; EIS0-NEXT:    neg R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R1, R3
; EIS0-NEXT:    ashc R0, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_v>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 00 0b        neg R0
; OBJE-NEXT: 43 10        mov R1, R3
; OBJE-NEXT: 80 76        ashc R0, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASR_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = NEG_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V4]], [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V7]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c1(i32 %x) nounwind {
  %r = lshr i32 %x, 1
  ret i32 %r
}
; CHECK-LABEL: srl32_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c1>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c1>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c2(i32 %x) nounwind {
  %r = lshr i32 %x, 2
  ret i32 %r
}
; CHECK-LABEL: srl32_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c2>:
; OBJ: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c2>:
; OBJE: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c3(i32 %x) nounwind {
  %r = lshr i32 %x, 3
  ret i32 %r
}
; CHECK-LABEL: srl32_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB24_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB24_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #3, R2
; OPT-NEXT: .LBB24_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB24_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c3>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl32_c3+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-3, R2
; EIS-NEXT:    bic #160000, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-3, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #160000, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c3>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 fd ff  ashc #177775, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 00 e0  bic #160000, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -3, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIC_ir [[V5]], 57344, implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c4(i32 %x) nounwind {
  %r = lshr i32 %x, 4
  ret i32 %r
}
; CHECK-LABEL: srl32_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB25_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB25_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R2
; OPT-NEXT: .LBB25_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB25_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c4>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl32_c4+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-4, R2
; EIS-NEXT:    bic #170000, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-4, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #170000, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c4>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 fc ff  ashc #177774, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 00 f0  bic #170000, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -4, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIC_ir [[V5]], 61440, implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c8(i32 %x) nounwind {
  %r = lshr i32 %x, 8
  ret i32 %r
}
; CHECK-LABEL: srl32_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB26_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB26_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #10, R2
; OPT-NEXT: .LBB26_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB26_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c8>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl32_c8+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-10, R2
; EIS-NEXT:    bic #177400, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-10, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #177400, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c8>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f8 ff  ashc #177770, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 00 ff  bic #177400, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c8
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c8
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -8, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIC_ir [[V5]], 65280, implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c15(i32 %x) nounwind {
  %r = lshr i32 %x, 15
  ret i32 %r
}
; CHECK-LABEL: srl32_c15:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB27_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c15:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #17, R2
; OPT-NEXT: .LBB27_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB27_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c15>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl32_c15+0x1e>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #-17, R2
; EIS-NEXT:    bic #177776, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-17, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #177776, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c15>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f1 ff  ashc #177761, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 fe ff  bic #177776, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c15
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c15
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIC_ir [[V5]], 65534, implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c16(i32 %x) nounwind {
  %r = lshr i32 %x, 16
  ret i32 %r
}
; CHECK-LABEL: srl32_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c16>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c16>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c17(i32 %x) nounwind {
  %r = lshr i32 %x, 17
  ret i32 %r
}
; CHECK-LABEL: srl32_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c17>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c17>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c18(i32 %x) nounwind {
  %r = lshr i32 %x, 18
  ret i32 %r
}
; CHECK-LABEL: srl32_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c18>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c18>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 2, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_c31(i32 %x) nounwind {
  %r = lshr i32 %x, 31
  ret i32 %r
}
; CHECK-LABEL: srl32_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    rol R0
; OPT-NEXT:    rol R0
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c31>:
; OBJ: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: c0 45 fe ff  bic #177776, R0
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    rol R0
; EIS-NEXT:    rol R0
; EIS-NEXT:    bic #177776, R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    bic #177776, R0
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c31>:
; OBJE: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 40 0c        rol R0
; OBJE-NEXT: 40 0c        rol R0
; OBJE-NEXT: c0 45 fe ff  bic #177776, R0
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_v(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = lshr i32 %x, %a
  ret i32 %r
}
; CHECK-LABEL: srl32_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB32_2
; CHECK-NEXT: .LBB32_1:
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
; CHECK-NEXT:    bne .LBB32_1
; CHECK-NEXT: .LBB32_2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB32_2
; OPT-NEXT: .LBB32_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB32_1
; OPT-NEXT: .LBB32_2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_v>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 13 03        beq {{[0-7]+}} <srl32_v+0x4a>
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
; OBJ-NEXT: ed 02        bne {{[0-7]+}} <srl32_v+0x24>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R2
; EIS-NEXT:    beq .LBB32_2
; EIS-NEXT: .LBB32_1:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R2, .LBB32_1
; EIS-NEXT: .LBB32_2:
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    sub #6, SP
; EIS0-NEXT:    mov 14(SP), R1
; EIS0-NEXT:    mov 12(SP), R2
; EIS0-NEXT:    mov 16(SP), R0
; EIS0-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB32_2
; EIS0-NEXT: .LBB32_1:
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB32_1
; EIS0-NEXT: .LBB32_2:
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #6, SP
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_v>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: c6 e5 06 00  sub #6, SP
; OBJE-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJE-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 13 03        beq {{[0-7]+}} <srl32_v+0x4a>
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: ed 02        bne {{[0-7]+}} <srl32_v+0x24>
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 06 00  add #6, SP
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIRE-NEXT:  $r0 = COPY [[V11]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_v_live(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = shl i32 %x, %a
  %t = add i32 %r, %a
  ret i32 %t
}
; CHECK-LABEL: shl32_v_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB33_2
; CHECK-NEXT: .LBB33_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB33_1
; CHECK-NEXT: .LBB33_2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_v_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB33_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R2, R3
; OPT-NEXT: .LBB33_2:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R3, .LBB33_2
; OPT-NEXT: .LBB33_3:
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_v_live>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <shl32_v_live+0x4e>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <shl32_v_live+0x2a>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_v_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc R0, R2
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    add R3, R0
; EIS-NEXT:    adc R2
; EIS-NEXT:    add R1, R2
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_v_live:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    mov 14(SP), R4
; EIS0-NEXT:    mov 12(SP), R0
; EIS0-NEXT:    mov 16(SP), R3
; EIS0-NEXT:       ; kill: def $r4 killed $r4 def $r4_r5
; EIS0-NEXT:    mov R0, R5
; EIS0-NEXT:    ashc R3, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    mov R4, R1
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    add R3, R0
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    add R2, R1
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_v_live>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 84 1d 0c 00  mov 14(SP), R4
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: 05 10        mov R0, R5
; OBJE-NEXT: 03 77        ashc R3, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 01 11        mov R4, R1
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: c0 60        add R3, R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 81 60        add R2, R1
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_v_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = ADD_rr [[V11]], [[V0]], implicit-def $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = ADC_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = ADD_rr [[V14]], [[V12]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V13]]
; MIR-NEXT:  $r1 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_v_live
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V3]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_lo
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_hi
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADC_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_rr [[V9]], [[V7]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_v_keep(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = ashr i32 %x, %a
  %t = xor i32 %r, %x
  ret i32 %t
}
; CHECK-LABEL: sra32_v_keep:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB34_2
; CHECK-NEXT: .LBB34_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB34_1
; CHECK-NEXT: .LBB34_2:
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    xor R2, R1
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_v_keep:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB34_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT: .LBB34_2:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB34_2
; OPT-NEXT: .LBB34_3:
; OPT-NEXT:    xor R3, R0
; OPT-NEXT:    xor R2, R1
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_v_keep>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <sra32_v_keep+0x52>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <sra32_v_keep+0x2e>
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_v_keep:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    neg R4
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    ashc R4, R2
; EIS-NEXT:    xor R3, R1
; EIS-NEXT:    xor R0, R2
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_v_keep:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    mov 14(SP), R2
; EIS0-NEXT:    mov 12(SP), R3
; EIS0-NEXT:    mov 16(SP), R0
; EIS0-NEXT:    neg R0
; EIS0-NEXT:    mov R2, R4
; EIS0-NEXT:    mov R3, R5
; EIS0-NEXT:    ashc R0, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    mov R4, R1
; EIS0-NEXT:    xor R3, R0
; EIS0-NEXT:    xor R2, R1
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_v_keep>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: 00 0b        neg R0
; OBJE-NEXT: 84 10        mov R2, R4
; OBJE-NEXT: c5 10        mov R3, R5
; OBJE-NEXT: 00 77        ashc R0, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 01 11        mov R4, R1
; OBJE-NEXT: c0 78        xor R3, R0
; OBJE-NEXT: 81 78        xor R2, R1
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_v_keep
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASR_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = XOR_rr [[V11]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = XOR_rr [[V10]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  $r1 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_v_keep
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = NEG_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V4]], [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_lo
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V5]].sub_hi
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V6]], [[V2]], implicit-def dead $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V1]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl32_v_both(i32 %x, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %r = lshr i32 %x, %a
  %t = or i32 %r, %x
  ret i32 %t
}
; CHECK-LABEL: srl32_v_both:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB35_2
; CHECK-NEXT: .LBB35_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB35_1
; CHECK-NEXT: .LBB35_2:
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R0
; CHECK-NEXT:    bis R2, R1
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_v_both:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB35_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT: .LBB35_2:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB35_2
; OPT-NEXT: .LBB35_3:
; OPT-NEXT:    bis R3, R0
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_v_both>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 13 03        beq {{[0-7]+}} <srl32_v_both+0x54>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ed 02        bne {{[0-7]+}} <srl32_v_both+0x2e>
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 50        bis R3, R0
; OBJ-NEXT: 81 50        bis R2, R1
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_v_both:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB35_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT: .LBB35_2:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB35_2
; EIS-NEXT: .LBB35_3:
; EIS-NEXT:    bis R3, R0
; EIS-NEXT:    bis R2, R1
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_v_both:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    sub #12, SP
; EIS0-NEXT:    mov 22(SP), R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 20(SP), R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 24(SP), R0
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB35_2
; EIS0-NEXT: .LBB35_1:
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB35_1
; EIS0-NEXT: .LBB35_2:
; EIS0-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    bis R3, R0
; EIS0-NEXT:    bis R2, R1
; EIS0-NEXT:    add #12, SP
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_v_both>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 13 03        beq {{[0-7]+}} <srl32_v_both+0x54>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: ed 02        bne {{[0-7]+}} <srl32_v_both+0x2e>
; OBJE-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: c0 50        bis R3, R0
; OBJE-NEXT: 81 50        bis R2, R1
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_v_both
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = BIS_rr [[V11]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = BIS_rr [[V10]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  $r1 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: srl32_v_both
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = DEC_r [[V8]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V9]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = BIS_rr [[V11]], [[V2]], implicit-def dead $psw
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = BIS_rr [[V10]], [[V1]], implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V12]]
; MIRE-NEXT:  $r1 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_store(ptr %p, i32 %x) nounwind {
  %r = shl i32 %x, 6
  store i32 %r, ptr %p
  ret i32 %r
}
; CHECK-LABEL: shl32_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB36_1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB36_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(R2)
; CHECK-NEXT:    mov R0, @R2
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov #6, R3
; OPT-NEXT: .LBB36_1:
; OPT-NEXT:    asl R2
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R3, .LBB36_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_store>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0c 00  sub #14, SP
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl32_store+0x22>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 72 10 02 00  mov R1, 2(R2)
; OBJ-NEXT: 0a 10        mov R0, @R2
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_store:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    ashc #6, R2
; EIS-NEXT:    mov R2, 2(R0)
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_store:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    mov R0, R2
; EIS0-NEXT:    mov 12(SP), R4
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:       ; kill: def $r4 killed $r4 def $r4_r5
; EIS0-NEXT:    mov R0, R5
; EIS0-NEXT:    ashc #6, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    mov R4, R1
; EIS0-NEXT:    mov R1, 2(R2)
; EIS0-NEXT:    mov R0, @R2
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_store>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 02 10        mov R0, R2
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 05 10        mov R0, R5
; OBJE-NEXT: 17 77 06 00  ashc #6, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 01 11        mov R4, R1
; OBJE-NEXT: 72 10 02 00  mov R1, 2(R2)
; OBJE-NEXT: 0a 10        mov R0, @R2
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_store
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10]]:gr16alloc = DEC_r [[V9]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V10]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  MOV_mr 6, [[V0]], 2, [[V8]], implicit-def dead $psw :: (store (s16) into %ir.p + 2)
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V6]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_store
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V3]], 6, implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_lo
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_hi
; MIRE-NEXT:  MOV_mr 6, [[V0]], 2, [[V6]], implicit-def dead $psw :: (store (s16) into %ir.p + 2)
; MIRE-NEXT:  MOV_mr 1, [[V0]], 0, [[V5]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_call(i32 %x) nounwind {
  %r = shl i32 %x, 5
  %t = call i32 @f32(i32 %r, i32 %x)
  ret i32 %r
}
; CHECK-LABEL: shl32_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #26, SP
; CHECK-NEXT:    mov 40(SP), R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R2
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB37_1:
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB37_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, f32
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #26, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov R2, 6(R0)
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov R3, 4(R0)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB37_1:
; OPT-NEXT:    asl R3
; OPT-NEXT:    rol R2
; OPT-NEXT:    sob R1, .LBB37_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R2, 2(R0)
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    jsr PC, f32
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_call>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 16 00  sub #26, SP
; OBJ-NEXT: 81 1d 20 00  mov 40(SP), R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 82 1d 1e 00  mov 36(SP), R2
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 14 00  mov R1, 24(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl32_call+0x2a>
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: 84 1d 0c 00  mov 14(SP), R4
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 f32
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: c6 65 16 00  add #26, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov 20(SP), R2
; EIS-NEXT:    mov R2, 6(R0)
; EIS-NEXT:    mov 16(SP), R3
; EIS-NEXT:    mov R3, 4(R0)
; EIS-NEXT:    ashc #5, R2
; EIS-NEXT:    mov R2, 2(R0)
; EIS-NEXT:    mov R3, @R0
; EIS-NEXT:    jsr PC, f32
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    add #10, SP
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_call:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #14, SP
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov 24(SP), R3
; EIS0-NEXT:    mov R4, R0
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    ashc #5, R0
; EIS0-NEXT:    mov R1, R2
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R2
; EIS0-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov SP, R0
; EIS0-NEXT:    mov R4, 6(R0)
; EIS0-NEXT:    mov R3, 4(R0)
; EIS0-NEXT:    mov R2, 2(R0)
; EIS0-NEXT:    mov R1, @R0
; EIS0-NEXT:    jsr PC, f32
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    add #14, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_call>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0c 00  sub #14, SP
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJE-NEXT: 00 11        mov R4, R0
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: 17 76 05 00  ashc #5, R0
; OBJE-NEXT: 42 10        mov R1, R2
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 02 10        mov R0, R2
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJE-NEXT: 80 11        mov SP, R0
; OBJE-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJE-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJE-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJE-NEXT: 48 10        mov R1, @R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 f32
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: c6 65 0c 00  add #14, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_call
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 6, [[V0]], 6, [[V1]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  MOV_mr 6, [[V0]], 4, [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10]]:gr16alloc = DEC_r [[V9]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V10]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  MOV_mr 6, [[V0]], 2, [[V8]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V6]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  CALL @f32, csr_pdp11_ret32, implicit-def dead $psw, implicit-def $r6, implicit-def $r0, implicit-def $r1
; MIR-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = COPY $r1
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_call
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = COPY $r6
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  MOV_mr 6, [[V0]], 6, [[V1]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  MOV_mr 6, [[V0]], 4, [[V2]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V3]], 5, implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_lo
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V4]].sub_hi
; MIRE-NEXT:  MOV_mr 6, [[V0]], 2, [[V6]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  MOV_mr 1, [[V0]], 0, [[V5]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  CALL @f32, csr_pdp11_ret32, implicit-def dead $psw, implicit-def $r6, implicit-def $r0, implicit-def $r1
; MIRE-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY $r1
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @sra32_in_loop(i32 %x, i16 %n) nounwind {
  br label %loop
loop:
    %i = phi i16 [ 0, %0 ], [ %inext, %loop ]
    %acc = phi i32 [ %x, %0 ], [ %anext, %loop ]
    %a = zext i16 %n to i32
    %anext = ashr i32 %acc, %a
    %inext = add i16 %i, 1
    %c = icmp slt i16 %inext, 3
    br i1 %c, label %loop, label %exit
exit:
    ret i32 %anext
}
; CHECK-LABEL: sra32_in_loop:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov 34(SP), R0
; CHECK-NEXT:    mov 32(SP), R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov 36(SP), R3
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB38_1
; CHECK-NEXT: .LBB38_1:
; CHECK-NEXT:       ; =>This Loop Header: Depth=1
; CHECK-NEXT:       ;     Child Loop BB38_2 Depth 2
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB38_3
; CHECK-NEXT: .LBB38_2:
; CHECK-NEXT:       ;   Parent Loop BB38_1 Depth=1
; CHECK-NEXT:       ; =>  This Inner Loop Header: Depth=2
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB38_2
; CHECK-NEXT: .LBB38_3:
; CHECK-NEXT:       ;   in Loop: Header=BB38_1 Depth=1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    bgt .LBB38_1
; CHECK-NEXT:    br .LBB38_4
; CHECK-NEXT: .LBB38_4:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_in_loop:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    br .LBB38_2
; OPT-NEXT: .LBB38_1:
; OPT-NEXT:       ;   in Loop: Header=BB38_2 Depth=1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    cmp #3, R2
; OPT-NEXT:    ble .LBB38_4
; OPT-NEXT: .LBB38_2:
; OPT-NEXT:       ; =>This Loop Header: Depth=1
; OPT-NEXT:       ;     Child Loop BB38_3 Depth 2
; OPT-NEXT:    mov R3, R4
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB38_1
; OPT-NEXT: .LBB38_3:
; OPT-NEXT:       ;   Parent Loop BB38_2 Depth=1
; OPT-NEXT:       ; =>  This Inner Loop Header: Depth=2
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB38_3
; OPT-NEXT:    br .LBB38_1
; OPT-NEXT: .LBB38_4:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_in_loop>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 14 00  sub #24, SP
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 81 1d 1a 00  mov 32(SP), R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: 83 1d 1e 00  mov 36(SP), R3
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sra32_in_loop+0x2a>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <sra32_in_loop+0x74>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <sra32_in_loop+0x50>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 0e 00  mov R3, 16(SP)
; OBJ-NEXT: b6 10 10 00  mov R2, 20(SP)
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 25 03 00  cmp #3, R0
; OBJ-NEXT: c5 06        bgt {{[0-7]+}} <sra32_in_loop+0x2a>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sra32_in_loop+0xa2>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 14 00  add #24, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_in_loop:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 14(SP), R1
; EIS-NEXT: .LBB38_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    mov R1, R4
; EIS-NEXT:    neg R4
; EIS-NEXT:    ashc R4, R2
; EIS-NEXT:    add #1, R0
; EIS-NEXT:    cmp #3, R0
; EIS-NEXT:    bgt .LBB38_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_in_loop:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    sub #14, SP
; EIS0-NEXT:    mov 30(SP), R0
; EIS0-NEXT:    mov 26(SP), R1
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    mov 32(SP), R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    br .LBB38_1
; EIS0-NEXT: .LBB38_1:
; EIS0-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS0-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    neg R1
; EIS0-NEXT:       ; kill: def $r4 killed $r4 def $r4_r5
; EIS0-NEXT:    mov R2, R5
; EIS0-NEXT:    ashc R1, R4
; EIS0-NEXT:    mov R5, R2
; EIS0-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R4, R1
; EIS0-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    add #1, R0
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    cmp #3, R0
; EIS0-NEXT:    bgt .LBB38_1
; EIS0-NEXT:    br .LBB38_2
; EIS0-NEXT: .LBB38_2:
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #14, SP
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_in_loop>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 0c 00  sub #14, SP
; OBJE-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJE-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJE-NEXT: 00 01        br {{[0-7]+}} <sra32_in_loop+0x2e>
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 01 0b        neg R1
; OBJE-NEXT: 85 10        mov R2, R5
; OBJE-NEXT: 01 77        ashc R1, R4
; OBJE-NEXT: 42 11        mov R5, R2
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: 01 11        mov R4, R1
; OBJE-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJE-NEXT: c0 65 01 00  add #1, R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: c0 25 03 00  cmp #3, R0
; OBJE-NEXT: e3 06        bgt {{[0-7]+}} <sra32_in_loop+0x2e>
; OBJE-NEXT: 00 01        br {{[0-7]+}} <sra32_in_loop+0x6a>
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0c 00  add #14, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_in_loop
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V11:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V16:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14]]:gr16alloc = ASR_r [[V13]], implicit-def $psw
; MIR-NEXT:  [[V12]]:gr16alloc = ROR_r [[V11]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V16]]:gr16alloc = DEC_r [[V15]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V16]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V9]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V14]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V12]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ADD_ir [[V4]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 378, 3, [[V5]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: sra32_in_loop
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = NEG_r [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V9]], %subreg.sub_hi, [[V7]], %subreg.sub_lo
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V12]], [[V11]], implicit-def $psw
; MIRE-NEXT:  [[V8]]:gr16alloc = COPY [[V13]].sub_lo
; MIRE-NEXT:  [[V10]]:gr16alloc = COPY [[V13]].sub_hi
; MIRE-NEXT:  [[V6]]:gr16alloc = ADD_ir [[V5]], 1, implicit-def dead $psw
; MIRE-NEXT:  BRCC_ir 378, 3, [[V6]], %bb.[[LOOP]], implicit-def dead $psw, implicit $psw
; MIRE-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @shl32_pressure(i32 %x, i32 %y, i32 %z, i32 %w, i16 %n) nounwind {
  %a = zext i16 %n to i32
  %p = add i32 %y, %z
  %q = xor i32 %z, %w
  %r = sub i32 %w, %x
  %s = shl i32 %x, %a
  %t = add i32 %p, %q
  %u = xor i32 %r, %s
  %v = add i32 %t, %u
  %b = zext i16 %n to i32
  %y2 = add i32 %v, %b
  ret i32 %y2
}
; CHECK-LABEL: shl32_pressure:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #32, SP
; CHECK-NEXT:    mov 62(SP), R3
; CHECK-NEXT:    mov 60(SP), R4
; CHECK-NEXT:    mov 56(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R5
; CHECK-NEXT:    mov 52(SP), R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R1
; CHECK-NEXT:    mov 46(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R2
; CHECK-NEXT:    mov 64(SP), R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R5, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R4, R5
; CHECK-NEXT:    mov R5, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sub R2, R4
; CHECK-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    sbc R3
; CHECK-NEXT:    sub R1, R3
; CHECK-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB39_2
; CHECK-NEXT: .LBB39_1:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB39_1
; CHECK-NEXT: .LBB39_2:
; CHECK-NEXT:    mov 20(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R5, R4
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add #32, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl32_pressure:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov 42(SP), R5
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 40(SP), R3
; OPT-NEXT:    mov 36(SP), R0
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    sub R1, R4
; OPT-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    sbc R3
; OPT-NEXT:    sub R2, R3
; OPT-NEXT:    mov R5, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R5
; OPT-NEXT:    beq .LBB39_2
; OPT-NEXT: .LBB39_1:
; OPT-NEXT:    asl R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    sob R5, .LBB39_1
; OPT-NEXT: .LBB39_2:
; OPT-NEXT:    xor R2, R3
; OPT-NEXT:    mov R3, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    xor R1, R4
; OPT-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R2
; OPT-NEXT:    mov 32(SP), R5
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R4
; OPT-NEXT:    add R5, R4
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    xor R2, R3
; OPT-NEXT:    xor R5, R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl32_pressure>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 1a 00  sub #32, SP
; OBJ-NEXT: 83 1d 32 00  mov 62(SP), R3
; OBJ-NEXT: 84 1d 30 00  mov 60(SP), R4
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 85 1d 2c 00  mov 54(SP), R5
; OBJ-NEXT: 80 1d 2a 00  mov 52(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 81 1d 28 00  mov 50(SP), R1
; OBJ-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 82 1d 24 00  mov 44(SP), R2
; OBJ-NEXT: 80 1d 34 00  mov 64(SP), R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 41 61        add R5, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 05 79        xor R4, R5
; OBJ-NEXT: 76 11 0e 00  mov R5, 16(SP)
; OBJ-NEXT: 84 e0        sub R2, R4
; OBJ-NEXT: 36 11 10 00  mov R4, 20(SP)
; OBJ-NEXT: 83 0b        sbc R3
; OBJ-NEXT: 43 e0        sub R1, R3
; OBJ-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 03        beq {{[0-7]+}} <shl32_pressure+0xb2>
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ee 02        bne {{[0-7]+}} <shl32_pressure+0x8e>
; OBJ-NEXT: 84 1d 10 00  mov 20(SP), R4
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 85 1d 14 00  mov 24(SP), R5
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 44 79        xor R5, R4
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: c6 65 1a 00  add #32, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl32_pressure:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov 42(SP), R2
; EIS-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov 24(SP), R4
; EIS-NEXT:    mov 22(SP), R5
; EIS-NEXT:    mov 40(SP), R1
; EIS-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov 36(SP), R0
; EIS-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    sub R5, R0
; EIS-NEXT:    sbc R1
; EIS-NEXT:    sub R4, R1
; EIS-NEXT:    ashc R2, R4
; EIS-NEXT:    xor R1, R4
; EIS-NEXT:    xor R0, R5
; EIS-NEXT:    mov 34(SP), R3
; EIS-NEXT:    mov 32(SP), R0
; EIS-NEXT:    mov 30(SP), R1
; EIS-NEXT:    mov 26(SP), R2
; EIS-NEXT:    add R0, R2
; EIS-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    adc R1
; EIS-NEXT:    mov R3, R2
; EIS-NEXT:    add R2, R1
; EIS-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS-NEXT:    xor R3, R2
; EIS-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; EIS-NEXT:    xor R3, R0
; EIS-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; EIS-NEXT:    add R3, R0
; EIS-NEXT:    adc R1
; EIS-NEXT:    add R2, R1
; EIS-NEXT:    add R5, R0
; EIS-NEXT:    adc R1
; EIS-NEXT:    add R4, R1
; EIS-NEXT:    mov #0, R2
; EIS-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS-NEXT:    add R3, R0
; EIS-NEXT:    adc R1
; EIS-NEXT:    add R2, R1
; EIS-NEXT:    add #10, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl32_pressure:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    sub #24, SP
; EIS0-NEXT:    mov 54(SP), R2
; EIS0-NEXT:    mov 52(SP), R4
; EIS0-NEXT:    mov 50(SP), R0
; EIS0-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 46(SP), R0
; EIS0-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 44(SP), R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 42(SP), R1
; EIS0-NEXT:    mov 40(SP), R3
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 36(SP), R5
; EIS0-NEXT:    mov 56(SP), R3
; EIS0-NEXT:    add R0, R1
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    xor R2, R0
; EIS0-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    xor R4, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    sub R5, R4
; EIS0-NEXT:    sbc R2
; EIS0-NEXT:    sub R0, R2
; EIS0-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; EIS0-NEXT:    mov R5, R1
; EIS0-NEXT:    ashc R3, R0
; EIS0-NEXT:    mov R1, R5
; EIS0-NEXT:       ; kill: def $r0 killed $r0 killed $r0_r1
; EIS0-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    add R0, R1
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R0, R2
; EIS0-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R5, R4
; EIS0-NEXT:    add R4, R0
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    add R2, R1
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    add R3, R0
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    add R2, R1
; EIS0-NEXT:    add #24, SP
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl32_pressure>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 14 00  sub #24, SP
; OBJE-NEXT: 82 1d 2c 00  mov 54(SP), R2
; OBJE-NEXT: 84 1d 2a 00  mov 52(SP), R4
; OBJE-NEXT: 80 1d 28 00  mov 50(SP), R0
; OBJE-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJE-NEXT: 80 1d 26 00  mov 46(SP), R0
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 81 1d 22 00  mov 42(SP), R1
; OBJE-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: 85 1d 1e 00  mov 36(SP), R5
; OBJE-NEXT: 83 1d 2e 00  mov 56(SP), R3
; OBJE-NEXT: 01 60        add R0, R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 78        xor R2, R0
; OBJE-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 01 79        xor R4, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: 44 e1        sub R5, R4
; OBJE-NEXT: 82 0b        sbc R2
; OBJE-NEXT: 02 e0        sub R0, R2
; OBJE-NEXT: 41 11        mov R5, R1
; OBJE-NEXT: 03 76        ashc R3, R0
; OBJE-NEXT: 45 10        mov R1, R5
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 01 60        add R0, R1
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 02 78        xor R0, R2
; OBJE-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJE-NEXT: 44 79        xor R5, R4
; OBJE-NEXT: 00 61        add R4, R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 81 60        add R2, R1
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: c0 60        add R3, R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 81 60        add R2, R1
; OBJE-NEXT: c6 65 14 00  add #24, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl32_pressure
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.8)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], [[V2]], implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SBC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = SUB_rr [[V6]], [[V1]], implicit-def $psw
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10]]:gr16alloc = ASL_r [[V9]], implicit-def $psw
; MIR-NEXT:  [[V12]]:gr16alloc = ROL_r [[V11]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V14]]:gr16alloc = DEC_r [[V13]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V14]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V12]], %bb.[[LOOP]]
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10]], %bb.[[LOOP]]
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], killed [[V15]], implicit-def dead $psw
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = XOR_rr [[V5]], killed [[V16]], implicit-def dead $psw
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIR-NEXT:  [[V20:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  [[V21:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.6 + 2)
; MIR-NEXT:  [[V22:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.6, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.6)
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = ADD_rr [[V22]], [[V20]], implicit-def $psw
; MIR-NEXT:  [[V24:%[0-9]+]]:gr16alloc = ADC_r [[V21]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V25:%[0-9]+]]:gr16alloc = ADD_rr [[V24]], [[V19]], implicit-def $psw
; MIR-NEXT:  [[V26:%[0-9]+]]:gr16alloc = XOR_rr [[V19]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V27:%[0-9]+]]:gr16alloc = XOR_rr [[V20]], [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V28:%[0-9]+]]:gr16alloc = ADD_rr [[V23]], [[V27]], implicit-def $psw
; MIR-NEXT:  [[V29:%[0-9]+]]:gr16alloc = ADC_r [[V25]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V30:%[0-9]+]]:gr16alloc = ADD_rr [[V29]], [[V26]], implicit-def $psw
; MIR-NEXT:  [[V31:%[0-9]+]]:gr16alloc = ADD_rr [[V28]], [[V18]], implicit-def $psw
; MIR-NEXT:  [[V32:%[0-9]+]]:gr16alloc = ADC_r [[V30]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V33:%[0-9]+]]:gr16alloc = ADD_rr [[V32]], [[V17]], implicit-def $psw
; MIR-NEXT:  [[V34:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V35:%[0-9]+]]:gr16alloc = ADD_rr [[V31]], [[V0]], implicit-def $psw
; MIR-NEXT:  [[V36:%[0-9]+]]:gr16alloc = ADC_r [[V33]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V37:%[0-9]+]]:gr16alloc = ADD_rr [[V36]], [[V34]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V35]]
; MIR-NEXT:  $r1 = COPY [[V37]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl32_pressure
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.8)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.2 + 2)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SBC_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = SUB_rr [[V6]], [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V1]], %subreg.sub_hi, [[V2]], %subreg.sub_lo
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr32pair = ASHC_PAIR_rr [[V8]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = COPY [[V9]].sub_lo
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = COPY [[V9]].sub_hi
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], killed [[V11]], implicit-def dead $psw
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = XOR_rr [[V5]], killed [[V10]], implicit-def dead $psw
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIRE-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.6, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.6 + 2)
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.6, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.6)
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V17]], [[V15]], implicit-def $psw
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = ADC_r [[V16]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V20:%[0-9]+]]:gr16alloc = ADD_rr [[V19]], [[V14]], implicit-def $psw
; MIRE-NEXT:  [[V21:%[0-9]+]]:gr16alloc = XOR_rr [[V14]], [[V3]], implicit-def dead $psw
; MIRE-NEXT:  [[V22:%[0-9]+]]:gr16alloc = XOR_rr [[V15]], [[V4]], implicit-def dead $psw
; MIRE-NEXT:  [[V23:%[0-9]+]]:gr16alloc = ADD_rr [[V18]], [[V22]], implicit-def $psw
; MIRE-NEXT:  [[V24:%[0-9]+]]:gr16alloc = ADC_r [[V20]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V25:%[0-9]+]]:gr16alloc = ADD_rr [[V24]], [[V21]], implicit-def $psw
; MIRE-NEXT:  [[V26:%[0-9]+]]:gr16alloc = ADD_rr [[V23]], [[V13]], implicit-def $psw
; MIRE-NEXT:  [[V27:%[0-9]+]]:gr16alloc = ADC_r [[V25]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V28:%[0-9]+]]:gr16alloc = ADD_rr [[V27]], [[V12]], implicit-def $psw
; MIRE-NEXT:  [[V29:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V30:%[0-9]+]]:gr16alloc = ADD_rr [[V26]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V31:%[0-9]+]]:gr16alloc = ADC_r [[V28]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V32:%[0-9]+]]:gr16alloc = ADD_rr [[V31]], [[V29]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V30]]
; MIRE-NEXT:  $r1 = COPY [[V32]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i16 @sra32_c20_trunc(i32 %x) nounwind {
  %s = ashr i32 %x, 20
  %r = trunc i32 %s to i16
  ret i16 %r
}
; CHECK-LABEL: sra32_c20_trunc:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB40_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB40_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra32_c20_trunc:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB40_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB40_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra32_c20_trunc>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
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
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sra32_c20_trunc+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra32_c20_trunc:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    ash #-4, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra32_c20_trunc:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    ash #-4, R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra32_c20_trunc>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 17 74 fc ff  ash #177774, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra32_c20_trunc
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: sra32_c20_trunc
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 killed [[V0]], 4, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0


define i16 @srl32_c17_trunc(i32 %x) nounwind {
  %s = lshr i32 %x, 17
  %r = trunc i32 %s to i16
  ret i16 %r
}
; CHECK-LABEL: srl32_c17_trunc:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl32_c17_trunc:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl32_c17_trunc>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl32_c17_trunc:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl32_c17_trunc:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl32_c17_trunc>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl32_c17_trunc
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0

; MIRE-LABEL: name: srl32_c17_trunc
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0

