; СДВИГИ i64 (PDP11.md §8.2; шаг E3.12): величина n = 16·q + r.
; До E3.12 — один вызов __ashldi3/__ashrdi3/__lshrdi3 на весь сдвиг (кроме
; величин, кратных 16).
; Теперь: пересылка слов на q (материал DAG) + сдвиг оставшихся M = 4 − q
; слов на r: M = 4 — псевдо SHL64/SRA64/SRL64 (+…V) — цепочка из 4 звеньев
; («asl w0; rol w1; rol w2; rol w3» / «asr w3; ror w2; ror w1; ror w0» /
; «clc; ror w3; …; ror w0»); M = 3 — то же псевдо с ОДНИМ мёртвым словом
; (результат слова 3 у shl / слова 0 у sra/srl не используется — вставка его
; не вычисляет); M = 2 — псевдо i32 (с +eis — «ashc» над парой); M = 1 —
; таблица i16. Цепочка ×r, пока она не длиннее цикла (по размеру: r <= 2;
; равенство — цепочка), иначе — цикл SOB; переменная величина — цикл SOB по
; битам с проверкой нуля (тело — 4 или 5 команд; n >= 64 — poison). С EIS
; для 3–4 слов парной формы нет (§8.2): цепочки/циклы.
;;
; Что закреплено: циклы и цепочки (CHECK/OPT), OBJ (цели sob), EIS/EIS0/OBJE
; (с +eis меняются только случаи M = 2 и M = 1), MIR (структура после ISel).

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

declare i64 @f64(i64)

define i64 @shl64_c1(i64 %x) nounwind {
  %r = shl i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: shl64_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c1>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V5]]
; MIR-NEXT:  $r2 = COPY [[V6]]
; MIR-NEXT:  $r3 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  $r2 = COPY [[V6]]
; MIRE-NEXT:  $r3 = COPY [[V7]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c2(i64 %x) nounwind {
  %r = shl i64 %x, 2
  ret i64 %r
}
; CHECK-LABEL: shl64_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c2>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c2>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: c0 0c        asl R0
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V10]]
; MIR-NEXT:  $r3 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROL_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V10]]
; MIRE-NEXT:  $r3 = COPY [[V11]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c3(i64 %x) nounwind {
  %r = shl i64 %x, 3
  ret i64 %r
}
; CHECK-LABEL: shl64_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB2_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #3, R4
; OPT-NEXT: .LBB2_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R4, .LBB2_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c3>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl64_c3+0x2e>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #3, R4
; EIS-NEXT: .LBB2_1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    sob R4, .LBB2_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #3, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB2_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asl R4
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB2_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c3>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 03 00  mov #3, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: c4 0c        asl R4
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <shl64_c3+0x2e>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c4(i64 %x) nounwind {
  %r = shl i64 %x, 4
  ret i64 %r
}
; CHECK-LABEL: shl64_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R4
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R4, .LBB3_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c4>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl64_c4+0x2e>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #4, R4
; EIS-NEXT: .LBB3_1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    sob R4, .LBB3_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #4, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB3_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asl R4
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB3_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c4>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 04 00  mov #4, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: c4 0c        asl R4
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <shl64_c4+0x2e>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c16(i64 %x) nounwind {
  %r = shl i64 %x, 16
  ret i64 %r
}
; CHECK-LABEL: shl64_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c16>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    mov 4(SP), R2
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R3
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c16>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c17(i64 %x) nounwind {
  %r = shl i64 %x, 17
  ret i64 %r
}
; CHECK-LABEL: shl64_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c17>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    mov 4(SP), R2
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R3
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c17>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  $r2 = COPY [[V4]]
; MIR-NEXT:  $r3 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V3]]
; MIRE-NEXT:  $r2 = COPY [[V4]]
; MIRE-NEXT:  $r3 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c18(i64 %x) nounwind {
  %r = shl i64 %x, 18
  ret i64 %r
}
; CHECK-LABEL: shl64_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R3
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    asl R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c18>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    mov 4(SP), R2
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    asl R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R3
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c18>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V7]]
; MIR-NEXT:  $r3 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROL_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROL_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROL_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V9]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V7]]
; MIRE-NEXT:  $r3 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c31(i64 %x) nounwind {
  %r = shl i64 %x, 31
  ret i64 %r
}
; CHECK-LABEL: shl64_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB7_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    mov R3, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mov 4(SP), R2
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    mov #17, R0
; OPT-NEXT: .LBB7_1:
; OPT-NEXT:    asl R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R0, .LBB7_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c31>:
; OBJ: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: f6 10 00 00  mov R3, 0(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e3 02        bne {{[0-7]+}} <shl64_c31+0x28>
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R3
; EIS-NEXT:    mov 4(SP), R2
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    mov #17, R0
; EIS-NEXT: .LBB7_1:
; EIS-NEXT:    asl R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    sob R0, .LBB7_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    sub #16, SP
; EIS0-NEXT:    mov 26(SP), R0
; EIS0-NEXT:    mov 24(SP), R1
; EIS0-NEXT:    mov 22(SP), R2
; EIS0-NEXT:    mov 20(SP), R3
; EIS0-NEXT:    mov #17, R0
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB7_1:
; EIS0-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    asl R3
; EIS0-NEXT:    mov R3, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB7_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 4(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    add #16, SP
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c31>:
; OBJE: c6 e5 0e 00  sub #16, SP
; OBJE-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJE-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJE-NEXT: c0 15 0f 00  mov #17, R0
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJE-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: c3 0c        asl R3
; OBJE-NEXT: f6 10 00 00  mov R3, 0(SP)
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e3 02        bne {{[0-7]+}} <shl64_c31+0x28>
; OBJE-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: c6 65 0e 00  add #16, SP
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10]]:gr16alloc = ROL_r [[V9]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V13]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V8]]
; MIR-NEXT:  $r3 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIRE-NEXT:  [[V8]]:gr16alloc = ROL_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V10]]:gr16alloc = ROL_r [[V9]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V13]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V8]]
; MIRE-NEXT:  $r3 = COPY [[V10]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c32(i64 %x) nounwind {
  %r = shl i64 %x, 32
  ret i64 %r
}
; CHECK-LABEL: shl64_c32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R3
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R2
; OPT-NEXT:    mov 4(SP), R3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c32>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 2(SP), R2
; EIS-NEXT:    mov 4(SP), R3
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R3
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c32>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c32
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c32
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V0]]
; MIRE-NEXT:  $r2 = COPY [[V1]]
; MIRE-NEXT:  $r3 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c33(i64 %x) nounwind {
  %r = shl i64 %x, 33
  ret i64 %r
}
; CHECK-LABEL: shl64_c33:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R3
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c33:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R3
; OPT-NEXT:    mov 2(SP), R2
; OPT-NEXT:    asl R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c33>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c33:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R3
; EIS-NEXT:    mov 2(SP), R2
; EIS-NEXT:    asl R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c33:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R3
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    asl R2
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c33>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 83 1d 04 00  mov 4(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c2 0c        asl R2
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c33
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c33
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROL_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c47(i64 %x) nounwind {
  %r = shl i64 %x, 47
  ret i64 %r
}
; CHECK-LABEL: shl64_c47:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_1:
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
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c47:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R3
; OPT-NEXT:    mov 2(SP), R2
; OPT-NEXT:    mov #17, R0
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    asl R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R0, .LBB10_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c47>:
; OBJ: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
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
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <shl64_c47+0x24>
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c47:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 10(SP), R4
; EIS-NEXT:    mov 6(SP), R5
; EIS-NEXT:    ashc #17, R4
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov R5, R2
; EIS-NEXT:    mov R4, R3
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c47:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:       ; kill: def $r0 killed $r0 def $r0_r1
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    ashc #17, R0
; EIS0-NEXT:    mov R1, R2
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    mov #0, R1
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c47>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 17 76 0f 00  ashc #17, R0
; OBJE-NEXT: 42 10        mov R1, R2
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: c1 15 00 00  mov #0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c47
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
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
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c47
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], 15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V4]]
; MIRE-NEXT:  $r3 = COPY [[V5]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c48(i64 %x) nounwind {
  %r = shl i64 %x, 48
  ret i64 %r
}
; CHECK-LABEL: shl64_c48:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c48:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 2(SP), R3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c48>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 81 10        mov R2, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c48:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 2(SP), R3
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c48:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R3
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    mov R2, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c48>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: 80 10        mov R2, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c48
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V0]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c48
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V0]]
; MIRE-NEXT:  $r2 = COPY [[V0]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c49(i64 %x) nounwind {
  %r = shl i64 %x, 49
  ret i64 %r
}
; CHECK-LABEL: shl64_c49:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c49:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    asl R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c49>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 81 10        mov R2, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c49:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    asl R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c49:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    asl R3
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    mov R2, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c49>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: c3 0c        asl R3
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: 80 10        mov R2, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c49
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c49
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_c63(i64 %x) nounwind {
  %r = shl i64 %x, 63
  ret i64 %r
}
; CHECK-LABEL: shl64_c63:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    bic #77777, R3
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c63:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R3
; OPT-NEXT:    bic #77777, R3
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c63>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: c3 45 ff 7f  bic #77777, R3
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: 80 10        mov R2, R0
; OBJ-NEXT: 81 10        mov R2, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c63:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R3
; EIS-NEXT:    bic #77777, R3
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c63:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    bic #77777, R3
; EIS0-NEXT:    mov #0, R2
; EIS0-NEXT:    mov R2, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c63>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: c3 45 ff 7f  bic #77777, R3
; OBJE-NEXT: c2 15 00 00  mov #0, R2
; OBJE-NEXT: 80 10        mov R2, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c63
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_c63
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_v(i64 %x, i16 %n) nounwind {
  %a = zext i16 %n to i64
  %r = shl i64 %x, %a
  ret i64 %r
}
; CHECK-LABEL: shl64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov 16(SP), R4
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB14_2
; CHECK-NEXT: .LBB14_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB14_1
; CHECK-NEXT: .LBB14_2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB14_2
; OPT-NEXT: .LBB14_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R4, .LBB14_1
; OPT-NEXT: .LBB14_2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1c 03        beq {{[0-7]+}} <shl64_v+0x6c>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e4 02        bne {{[0-7]+}} <shl64_v+0x34>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB14_2
; EIS-NEXT: .LBB14_1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    sob R4, .LBB14_1
; EIS-NEXT: .LBB14_2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #12, SP
; EIS0-NEXT:    mov 24(SP), R1
; EIS0-NEXT:    mov 22(SP), R2
; EIS0-NEXT:    mov 20(SP), R3
; EIS0-NEXT:    mov 16(SP), R4
; EIS0-NEXT:    mov 26(SP), R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB14_2
; EIS0-NEXT: .LBB14_1:
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; EIS0-NEXT:    asl R4
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB14_1
; EIS0-NEXT: .LBB14_2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #12, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_v>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJE-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJE-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJE-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 1c 03        beq {{[0-7]+}} <shl64_v+0x6c>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJE-NEXT: c4 0c        asl R4
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e4 02        bne {{[0-7]+}} <shl64_v+0x34>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V19]]
; MIR-NEXT:  $r1 = COPY [[V18]]
; MIR-NEXT:  $r2 = COPY [[V17]]
; MIR-NEXT:  $r3 = COPY [[V16]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIRE-NEXT:  $r0 = COPY [[V19]]
; MIRE-NEXT:  $r1 = COPY [[V18]]
; MIRE-NEXT:  $r2 = COPY [[V17]]
; MIRE-NEXT:  $r3 = COPY [[V16]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c1(i64 %x) nounwind {
  %r = ashr i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: sra64_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 0c        asr R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asr R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c1>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 83 0c        asr R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V5]]
; MIRE-NEXT:  $r3 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c2(i64 %x) nounwind {
  %r = ashr i64 %x, 2
  ret i64 %r
}
; CHECK-LABEL: sra64_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    asr R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    asr R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c2>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 83 0c        asr R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 83 0c        asr R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    asr R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    asr R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c2>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 83 0c        asr R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 83 0c        asr R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ASR_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  $r2 = COPY [[V9]]
; MIR-NEXT:  $r3 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ASR_r [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V11]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  $r2 = COPY [[V9]]
; MIRE-NEXT:  $r3 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c3(i64 %x) nounwind {
  %r = ashr i64 %x, 3
  ret i64 %r
}
; CHECK-LABEL: sra64_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB17_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #3, R4
; OPT-NEXT: .LBB17_1:
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB17_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c3>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <sra64_c3+0x2e>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #3, R4
; EIS-NEXT: .LBB17_1:
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB17_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #3, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB17_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB17_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c3>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 03 00  mov #3, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <sra64_c3+0x2e>
; OBJE-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c4(i64 %x) nounwind {
  %r = ashr i64 %x, 4
  ret i64 %r
}
; CHECK-LABEL: sra64_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R4
; OPT-NEXT: .LBB18_1:
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB18_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c4>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <sra64_c4+0x2e>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #4, R4
; EIS-NEXT: .LBB18_1:
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB18_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #4, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB18_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB18_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c4>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 04 00  mov #4, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <sra64_c4+0x2e>
; OBJE-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c16(i64 %x) nounwind {
  %r = ashr i64 %x, 16
  ret i64 %r
}
; CHECK-LABEL: sra64_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    tst R2
; OPT-NEXT:    sxt R3
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c16>:
; OBJ: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    tst R2
; EIS-NEXT:    sxt R3
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R3
; EIS0-NEXT:    tst R2
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c16>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: c2 0b        tst R2
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V3]]
; MIR-NEXT:  $r2 = COPY [[V0]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V3]]
; MIRE-NEXT:  $r2 = COPY [[V0]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c17(i64 %x) nounwind {
  %r = ashr i64 %x, 17
  ret i64 %r
}
; CHECK-LABEL: sra64_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    asr R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    asr R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c17>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 82 0c        asr R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov R3, R2
; EIS-NEXT:    asr R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    tst R3
; EIS-NEXT:    sxt R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    asr R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    tst R3
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c17>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 82 0c        asr R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 0b        tst R3
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  $r2 = COPY [[V3]]
; MIR-NEXT:  $r3 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  $r2 = COPY [[V3]]
; MIRE-NEXT:  $r3 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c18(i64 %x) nounwind {
  %r = ashr i64 %x, 18
  ret i64 %r
}
; CHECK-LABEL: sra64_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    asr R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    asr R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov R3, R2
; OPT-NEXT:    asr R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    asr R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c18>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 82 0c        asr R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 82 0c        asr R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov R3, R2
; EIS-NEXT:    asr R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    asr R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    tst R3
; EIS-NEXT:    sxt R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    asr R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    asr R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    tst R3
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c18>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 82 0c        asr R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 82 0c        asr R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 0b        tst R3
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  $r2 = COPY [[V6]]
; MIR-NEXT:  $r3 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ASR_r [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V7]]
; MIRE-NEXT:  $r2 = COPY [[V6]]
; MIRE-NEXT:  $r3 = COPY [[V9]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c31(i64 %x) nounwind {
  %r = ashr i64 %x, 31
  ret i64 %r
}
; CHECK-LABEL: sra64_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R2
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB22_1:
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB22_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R3
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov #17, R4
; OPT-NEXT:    mov R3, R2
; OPT-NEXT: .LBB22_1:
; OPT-NEXT:    asr R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB22_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    tst R3
; OPT-NEXT:    sxt R3
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c31>:
; OBJ: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJ-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJ-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJ-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e3 02        bne {{[0-7]+}} <sra64_c31+0x2c>
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: c3 0b        tst R3
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov 6(SP), R0
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov #17, R4
; EIS-NEXT:    mov R3, R2
; EIS-NEXT: .LBB22_1:
; EIS-NEXT:    asr R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB22_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    tst R3
; EIS-NEXT:    sxt R3
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    sub #20, SP
; EIS0-NEXT:    mov 30(SP), R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 26(SP), R2
; EIS0-NEXT:    mov 24(SP), R3
; EIS0-NEXT:    mov 22(SP), R0
; EIS0-NEXT:    mov #17, R0
; EIS0-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB22_1:
; EIS0-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R3, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB22_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    tst R3
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    add #20, SP
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c31>:
; OBJE: c6 e5 10 00  sub #20, SP
; OBJE-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 82 1d 16 00  mov 26(SP), R2
; OBJE-NEXT: 83 1d 14 00  mov 24(SP), R3
; OBJE-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJE-NEXT: c0 15 0f 00  mov #17, R0
; OBJE-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJE-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJE-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJE-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJE-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJE-NEXT: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: f6 10 08 00  mov R3, 10(SP)
; OBJE-NEXT: b6 10 0a 00  mov R2, 12(SP)
; OBJE-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e3 02        bne {{[0-7]+}} <sra64_c31+0x2c>
; OBJE-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: c3 0b        tst R3
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c6 65 10 00  add #20, SP
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10]]:gr16alloc = ASR_r [[V9]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V8]]
; MIR-NEXT:  $r2 = COPY [[V10]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10]]:gr16alloc = ASR_r [[V9]], implicit-def $psw
; MIRE-NEXT:  [[V8]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = SRA16 [[V2]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V8]]
; MIRE-NEXT:  $r2 = COPY [[V10]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c32(i64 %x) nounwind {
  %r = ashr i64 %x, 32
  ret i64 %r
}
; CHECK-LABEL: sra64_c32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c32>:
; OBJ: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    tst R1
; EIS-NEXT:    sxt R2
; EIS-NEXT:    mov 6(SP), R0
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    tst R1
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c32>:
; OBJE: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c1 0b        tst R1
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c32
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  $r1 = COPY [[V0]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c32
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  $r0 = COPY [[V2]]
; MIRE-NEXT:  $r1 = COPY [[V0]]
; MIRE-NEXT:  $r2 = COPY [[V1]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c33(i64 %x) nounwind {
  %r = ashr i64 %x, 33
  ret i64 %r
}
; CHECK-LABEL: sra64_c33:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c33:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c33>:
; OBJ: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 10        mov R2, R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c33:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    asr R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    tst R2
; EIS-NEXT:    sxt R2
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c33:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    tst R2
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c33>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c2 0b        tst R2
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c33
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V4]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c33
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ASR_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V4]]
; MIRE-NEXT:  $r3 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c47(i64 %x) nounwind {
  %r = ashr i64 %x, 47
  ret i64 %r
}
; CHECK-LABEL: sra64_c47:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB25_1:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB25_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R2
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c47:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov #17, R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT: .LBB25_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R3, .LBB25_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    tst R2
; OPT-NEXT:    sxt R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c47>:
; OBJ: c6 e5 0c 00  sub #14, SP
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: ea 02        bne {{[0-7]+}} <sra64_c47+0x28>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: c2 0b        tst R2
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c47:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 14(SP), R0
; EIS-NEXT:    mov 12(SP), R1
; EIS-NEXT:    mov R0, R4
; EIS-NEXT:    mov R1, R5
; EIS-NEXT:    ashc #-17, R4
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R2
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c47:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    mov 14(SP), R2
; EIS0-NEXT:    mov 12(SP), R0
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov R2, R4
; EIS0-NEXT:    mov R0, R5
; EIS0-NEXT:    ashc #-17, R4
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    mov R4, R1
; EIS0-NEXT:    tst R2
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c47>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 84 10        mov R2, R4
; OBJE-NEXT: 05 10        mov R0, R5
; OBJE-NEXT: 17 77 f1 ff  ashc #177761, R4
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 01 11        mov R4, R1
; OBJE-NEXT: c2 0b        tst R2
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c47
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
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  $r2 = COPY [[V10]]
; MIR-NEXT:  $r3 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c47
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V5]]
; MIRE-NEXT:  $r2 = COPY [[V6]]
; MIRE-NEXT:  $r3 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c48(i64 %x) nounwind {
  %r = ashr i64 %x, 48
  ret i64 %r
}
; CHECK-LABEL: sra64_c48:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c48:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c48>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c48:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c48:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c48>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c48
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c48
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V1]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c49(i64 %x) nounwind {
  %r = ashr i64 %x, 49
  ret i64 %r
}
; CHECK-LABEL: sra64_c49:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    asr R0
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c49:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    asr R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    sxt R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c49>:
; OBJ: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: c1 0b        tst R1
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c49:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    tst R1
; EIS-NEXT:    sxt R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c49:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    tst R1
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c49>:
; OBJE: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 80 0c        asr R0
; OBJE-NEXT: c1 0b        tst R1
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c49
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c49
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_c63(i64 %x) nounwind {
  %r = ashr i64 %x, 63
  ret i64 %r
}
; CHECK-LABEL: sra64_c63:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    sxt R3
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_c63:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    tst R0
; OPT-NEXT:    sxt R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_c63>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: c3 0d        sxt R3
; OBJ-NEXT: c0 10        mov R3, R0
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_c63:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R0
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_c63:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R3
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_c63>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: c3 0d        sxt R3
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_c63
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_c63
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V1]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_v(i64 %x, i16 %n) nounwind {
  %a = zext i16 %n to i64
  %r = ashr i64 %x, %a
  ret i64 %r
}
; CHECK-LABEL: sra64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov 16(SP), R4
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB29_2
; CHECK-NEXT: .LBB29_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB29_1
; CHECK-NEXT: .LBB29_2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB29_2
; OPT-NEXT: .LBB29_1:
; OPT-NEXT:    asr R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB29_1
; OPT-NEXT: .LBB29_2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1c 03        beq {{[0-7]+}} <sra64_v+0x6c>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e4 02        bne {{[0-7]+}} <sra64_v+0x34>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB29_2
; EIS-NEXT: .LBB29_1:
; EIS-NEXT:    asr R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB29_1
; EIS-NEXT: .LBB29_2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #12, SP
; EIS0-NEXT:    mov 24(SP), R1
; EIS0-NEXT:    mov 22(SP), R2
; EIS0-NEXT:    mov 20(SP), R3
; EIS0-NEXT:    mov 16(SP), R4
; EIS0-NEXT:    mov 26(SP), R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB29_2
; EIS0-NEXT: .LBB29_1:
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB29_1
; EIS0-NEXT: .LBB29_2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #12, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_v>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJE-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJE-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJE-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 1c 03        beq {{[0-7]+}} <sra64_v+0x6c>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e4 02        bne {{[0-7]+}} <sra64_v+0x34>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V19]]
; MIR-NEXT:  $r1 = COPY [[V18]]
; MIR-NEXT:  $r2 = COPY [[V17]]
; MIR-NEXT:  $r3 = COPY [[V16]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V13]]:gr16alloc = ASR_r [[V12]], implicit-def $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIRE-NEXT:  $r0 = COPY [[V19]]
; MIRE-NEXT:  $r1 = COPY [[V18]]
; MIRE-NEXT:  $r2 = COPY [[V17]]
; MIRE-NEXT:  $r3 = COPY [[V16]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c1(i64 %x) nounwind {
  %r = lshr i64 %x, 1
  ret i64 %r
}
; CHECK-LABEL: srl64_c1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c1>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c1>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c1
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V6]]
; MIR-NEXT:  $r2 = COPY [[V5]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c1
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V5]]
; MIRE-NEXT:  $r3 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c2(i64 %x) nounwind {
  %r = lshr i64 %x, 2
  ret i64 %r
}
; CHECK-LABEL: srl64_c2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c2>:
; OBJ: 83 1d 08 00  mov 10(SP), R3
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R3
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R3
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c2>:
; OBJE: 83 1d 08 00  mov 10(SP), R3
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c2
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  $r2 = COPY [[V9]]
; MIR-NEXT:  $r3 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c2
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  $r0 = COPY [[V11]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  $r2 = COPY [[V9]]
; MIRE-NEXT:  $r3 = COPY [[V8]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c3(i64 %x) nounwind {
  %r = lshr i64 %x, 3
  ret i64 %r
}
; CHECK-LABEL: srl64_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB32_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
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
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB32_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #3, R4
; OPT-NEXT: .LBB32_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB32_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c3>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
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
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: db 02        bne {{[0-7]+}} <srl64_c3+0x2e>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #3, R4
; EIS-NEXT: .LBB32_1:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB32_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #3, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB32_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB32_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c3>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 03 00  mov #3, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: db 02        bne {{[0-7]+}} <srl64_c3+0x2e>
; OBJE-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c3
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c3
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c4(i64 %x) nounwind {
  %r = lshr i64 %x, 4
  ret i64 %r
}
; CHECK-LABEL: srl64_c4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R3
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB33_1:
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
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
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB33_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov #4, R4
; OPT-NEXT: .LBB33_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB33_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c4>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJ-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJ-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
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
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: db 02        bne {{[0-7]+}} <srl64_c4+0x2e>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c6 65 12 00  add #22, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov #4, R4
; EIS-NEXT: .LBB33_1:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB33_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #22, SP
; EIS0-NEXT:    mov 34(SP), R1
; EIS0-NEXT:    mov 32(SP), R2
; EIS0-NEXT:    mov 30(SP), R3
; EIS0-NEXT:    mov 26(SP), R4
; EIS0-NEXT:    mov #4, R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB33_1:
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB33_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #22, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c4>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 12 00  sub #22, SP
; OBJE-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJE-NEXT: 82 1d 1a 00  mov 32(SP), R2
; OBJE-NEXT: 83 1d 18 00  mov 30(SP), R3
; OBJE-NEXT: 84 1d 16 00  mov 26(SP), R4
; OBJE-NEXT: c0 15 04 00  mov #4, R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0a 00  mov 12(SP), R3
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: 36 11 06 00  mov R4, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: db 02        bne {{[0-7]+}} <srl64_c4+0x2e>
; OBJE-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: c6 65 12 00  add #22, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c4
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c16(i64 %x) nounwind {
  %r = lshr i64 %x, 16
  ret i64 %r
}
; CHECK-LABEL: srl64_c16:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c16:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c16>:
; OBJ: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c16:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c16:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R3
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c16>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c16
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V3]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c17(i64 %x) nounwind {
  %r = lshr i64 %x, 17
  ret i64 %r
}
; CHECK-LABEL: srl64_c17:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c17:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c17>:
; OBJ: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c17:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c17:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R3
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c17>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c17
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  $r2 = COPY [[V3]]
; MIR-NEXT:  $r3 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c17
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  $r2 = COPY [[V3]]
; MIRE-NEXT:  $r3 = COPY [[V6]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c18(i64 %x) nounwind {
  %r = lshr i64 %x, 18
  ret i64 %r
}
; CHECK-LABEL: srl64_c18:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R3
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c18:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c18>:
; OBJ: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c18:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c18:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R3
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c18>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c18
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  $r2 = COPY [[V6]]
; MIR-NEXT:  $r3 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c18
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V2]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V7]]
; MIRE-NEXT:  $r2 = COPY [[V6]]
; MIRE-NEXT:  $r3 = COPY [[V9]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c31(i64 %x) nounwind {
  %r = lshr i64 %x, 31
  ret i64 %r
}
; CHECK-LABEL: srl64_c31:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov 24(SP), R2
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB37_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB37_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c31:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #17, R3
; OPT-NEXT: .LBB37_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R3, .LBB37_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c31>:
; OBJ: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: c0 15 0f 00  mov #17, R0
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e2 02        bne {{[0-7]+}} <srl64_c31+0x28>
; OBJ-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c31:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov #17, R3
; EIS-NEXT: .LBB37_1:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R3, .LBB37_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c31:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    sub #16, SP
; EIS0-NEXT:    mov 26(SP), R1
; EIS0-NEXT:    mov 24(SP), R2
; EIS0-NEXT:    mov 22(SP), R3
; EIS0-NEXT:    mov 20(SP), R0
; EIS0-NEXT:    mov #17, R0
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB37_1:
; EIS0-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    mov R2, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB37_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 0(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    add #16, SP
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c31>:
; OBJE: c6 e5 0e 00  sub #16, SP
; OBJE-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJE-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJE-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: c0 15 0f 00  mov #17, R0
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJE-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: b6 10 02 00  mov R2, 2(SP)
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e2 02        bne {{[0-7]+}} <srl64_c31+0x28>
; OBJE-NEXT: 82 1d 00 00  mov 0(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c6 65 0e 00  add #16, SP
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c31
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V10]]:gr16alloc = ROR_r [[V9]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V8]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  $r1 = COPY [[V8]]
; MIR-NEXT:  $r2 = COPY [[V10]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c31
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 15, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V10]]:gr16alloc = ROR_r [[V9]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V8]]:gr16alloc = ROR_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V6]]:gr16alloc = ROR_r [[V5]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V12]]:gr16alloc = DEC_r [[V11]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V12]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V6]]
; MIRE-NEXT:  $r1 = COPY [[V8]]
; MIRE-NEXT:  $r2 = COPY [[V10]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c32(i64 %x) nounwind {
  %r = lshr i64 %x, 32
  ret i64 %r
}
; CHECK-LABEL: srl64_c32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c32>:
; OBJ: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 6(SP), R0
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov #0, R2
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c32>:
; OBJE: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c32
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c32
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c33(i64 %x) nounwind {
  %r = lshr i64 %x, 33
  ret i64 %r
}
; CHECK-LABEL: srl64_c33:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R2
; CHECK-NEXT:    mov 2(SP), R2
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c33:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c33>:
; OBJ: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c33:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov 6(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R2
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c33:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R2
; EIS0-NEXT:    mov 2(SP), R2
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c33>:
; OBJE: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c33
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V4]]
; MIR-NEXT:  $r3 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c33
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ROR_r [[V0]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ROR_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V3]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V4]]
; MIRE-NEXT:  $r3 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c47(i64 %x) nounwind {
  %r = lshr i64 %x, 47
  ret i64 %r
}
; CHECK-LABEL: srl64_c47:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov #17, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB40_1:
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
; CHECK-NEXT:    bne .LBB40_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c47:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mov #17, R2
; OPT-NEXT: .LBB40_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB40_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov R2, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c47>:
; OBJ: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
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
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl64_c47+0x24>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c47:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R5
; EIS-NEXT:    ashc #-17, R4
; EIS-NEXT:    bic #177776, R4
; EIS-NEXT:    mov #0, R2
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    mov R2, R3
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c47:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-17, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #177776, R1
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c47>:
; OBJE: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f1 ff  ashc #177761, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 fe ff  bic #177776, R1
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c47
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
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V7]]
; MIR-NEXT:  $r2 = COPY [[V10]]
; MIR-NEXT:  $r3 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c47
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.1 + 2)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr32pair = REG_SEQUENCE [[V0]], %subreg.sub_hi, [[V1]], %subreg.sub_lo
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr32pair = ASHC_PAIR_ri [[V2]], -15, implicit-def $psw
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_hi
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = BIC_ir [[V5]], 65534, implicit-def $psw
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V4]]
; MIRE-NEXT:  $r1 = COPY [[V6]]
; MIRE-NEXT:  $r2 = COPY [[V7]]
; MIRE-NEXT:  $r3 = COPY [[V7]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c48(i64 %x) nounwind {
  %r = lshr i64 %x, 48
  ret i64 %r
}
; CHECK-LABEL: srl64_c48:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c48:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c48>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c48:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c48:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c48>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c48
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  $r2 = COPY [[V1]]
; MIR-NEXT:  $r3 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c48
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V0]]
; MIRE-NEXT:  $r1 = COPY [[V1]]
; MIRE-NEXT:  $r2 = COPY [[V1]]
; MIRE-NEXT:  $r3 = COPY [[V1]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c49(i64 %x) nounwind {
  %r = lshr i64 %x, 49
  ret i64 %r
}
; CHECK-LABEL: srl64_c49:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c49:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c49>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c49:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c49:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c49>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 00 0c        ror R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c49
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c49
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 1, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_c63(i64 %x) nounwind {
  %r = lshr i64 %x, 63
  ret i64 %r
}
; CHECK-LABEL: srl64_c63:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    rol R0
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    mov #0, R3
; CHECK-NEXT:    mov R3, R1
; CHECK-NEXT:    mov R3, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c63:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    rol R0
; OPT-NEXT:    rol R0
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c63>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: c0 45 fe ff  bic #177776, R0
; OBJ-NEXT: c3 15 00 00  mov #0, R3
; OBJ-NEXT: c1 10        mov R3, R1
; OBJ-NEXT: c2 10        mov R3, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c63:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    rol R0
; EIS-NEXT:    rol R0
; EIS-NEXT:    bic #177776, R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    mov R1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c63:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:    mov 4(SP), R1
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    bic #177776, R0
; EIS0-NEXT:    mov #0, R3
; EIS0-NEXT:    mov R3, R1
; EIS0-NEXT:    mov R3, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c63>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 40 0c        rol R0
; OBJE-NEXT: 40 0c        rol R0
; OBJE-NEXT: c0 45 fe ff  bic #177776, R0
; OBJE-NEXT: c3 15 00 00  mov #0, R3
; OBJE-NEXT: c1 10        mov R3, R1
; OBJE-NEXT: c2 10        mov R3, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c63
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  $r1 = COPY [[V2]]
; MIR-NEXT:  $r2 = COPY [[V2]]
; MIR-NEXT:  $r3 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_c63
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 killed [[V0]], 15, implicit-def dead $psw
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V1]]
; MIRE-NEXT:  $r1 = COPY [[V2]]
; MIRE-NEXT:  $r2 = COPY [[V2]]
; MIRE-NEXT:  $r3 = COPY [[V2]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_v(i64 %x, i16 %n) nounwind {
  %a = zext i16 %n to i64
  %r = lshr i64 %x, %a
  ret i64 %r
}
; CHECK-LABEL: srl64_v:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov 16(SP), R4
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB44_2
; CHECK-NEXT: .LBB44_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB44_1
; CHECK-NEXT: .LBB44_2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_v:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB44_2
; OPT-NEXT: .LBB44_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R3
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R4, .LBB44_1
; OPT-NEXT: .LBB44_2:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_v>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1d 03        beq {{[0-7]+}} <srl64_v+0x6e>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e3 02        bne {{[0-7]+}} <srl64_v+0x34>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov 14(SP), R4
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov 4(SP), R0
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB44_2
; EIS-NEXT: .LBB44_1:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R3
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R4, .LBB44_1
; EIS-NEXT: .LBB44_2:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #12, SP
; EIS0-NEXT:    mov 24(SP), R1
; EIS0-NEXT:    mov 22(SP), R2
; EIS0-NEXT:    mov 20(SP), R3
; EIS0-NEXT:    mov 16(SP), R4
; EIS0-NEXT:    mov 26(SP), R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB44_2
; EIS0-NEXT: .LBB44_1:
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB44_1
; EIS0-NEXT: .LBB44_2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #12, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_v>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJE-NEXT: 83 1d 10 00  mov 20(SP), R3
; OBJE-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJE-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 1d 03        beq {{[0-7]+}} <srl64_v+0x6e>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJE-NEXT: 84 1d 00 00  mov 0(SP), R4
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e3 02        bne {{[0-7]+}} <srl64_v+0x34>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_v
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIR-NEXT:  $r0 = COPY [[V19]]
; MIR-NEXT:  $r1 = COPY [[V18]]
; MIR-NEXT:  $r2 = COPY [[V17]]
; MIR-NEXT:  $r3 = COPY [[V16]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_v
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  BRCC_r 374, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROR_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROR_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROR_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V7]]:gr16alloc = ROR_r [[V6]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7]], %bb.[[LOOP]]
; MIRE-NEXT:  $r0 = COPY [[V19]]
; MIRE-NEXT:  $r1 = COPY [[V18]]
; MIRE-NEXT:  $r2 = COPY [[V17]]
; MIRE-NEXT:  $r3 = COPY [[V16]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_store(ptr %p, i64 %x) nounwind {
  %r = shl i64 %x, 6
  store i64 %r, ptr %p
  ret i64 %r
}
; CHECK-LABEL: shl64_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R1
; CHECK-NEXT:    mov 34(SP), R2
; CHECK-NEXT:    mov 32(SP), R3
; CHECK-NEXT:    mov 30(SP), R4
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB45_1:
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB45_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, 6(R4)
; CHECK-NEXT:    mov R2, 4(R4)
; CHECK-NEXT:    mov R1, 2(R4)
; CHECK-NEXT:    mov R0, @R4
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R4
; OPT-NEXT:    mov #6, R5
; OPT-NEXT: .LBB45_1:
; OPT-NEXT:    asl R4
; OPT-NEXT:    rol R1
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R3
; OPT-NEXT:    sob R5, .LBB45_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R3, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_store>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 14 00  sub #24, SP
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 84 1d 18 00  mov 30(SP), R4
; OBJ-NEXT: c0 15 06 00  mov #6, R0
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
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl64_store+0x32>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJ-NEXT: f4 10 06 00  mov R3, 6(R4)
; OBJ-NEXT: b4 10 04 00  mov R2, 4(R4)
; OBJ-NEXT: 74 10 02 00  mov R1, 2(R4)
; OBJ-NEXT: 0c 10        mov R0, @R4
; OBJ-NEXT: c6 65 14 00  add #24, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_store:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 14(SP), R3
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov 6(SP), R4
; EIS-NEXT:    mov #6, R5
; EIS-NEXT: .LBB45_1:
; EIS-NEXT:    asl R4
; EIS-NEXT:    rol R1
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R3
; EIS-NEXT:    sob R5, .LBB45_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov R3, 6(R0)
; EIS-NEXT:    mov R2, 4(R0)
; EIS-NEXT:    mov R1, 2(R0)
; EIS-NEXT:    mov R4, @R0
; EIS-NEXT:    mov R4, R0
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_store:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #24, SP
; EIS0-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 36(SP), R1
; EIS0-NEXT:    mov 34(SP), R2
; EIS0-NEXT:    mov 32(SP), R3
; EIS0-NEXT:    mov 30(SP), R4
; EIS0-NEXT:    mov #6, R0
; EIS0-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB45_1:
; EIS0-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asl R4
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB45_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R3, 6(R4)
; EIS0-NEXT:    mov R2, 4(R4)
; EIS0-NEXT:    mov R1, 2(R4)
; EIS0-NEXT:    mov R0, @R4
; EIS0-NEXT:    add #24, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_store>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 14 00  sub #24, SP
; OBJE-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJE-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJE-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJE-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJE-NEXT: 84 1d 18 00  mov 30(SP), R4
; OBJE-NEXT: c0 15 06 00  mov #6, R0
; OBJE-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJE-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJE-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJE-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJE-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: c4 0c        asl R4
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJE-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJE-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <shl64_store+0x32>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: 84 1d 08 00  mov 10(SP), R4
; OBJE-NEXT: f4 10 06 00  mov R3, 6(R4)
; OBJE-NEXT: b4 10 04 00  mov R2, 4(R4)
; OBJE-NEXT: 74 10 02 00  mov R1, 2(R4)
; OBJE-NEXT: 0c 10        mov R0, @R4
; OBJE-NEXT: c6 65 14 00  add #24, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_store
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V7:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V16:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8]]:gr16alloc = ASL_r [[V7]], implicit-def $psw
; MIR-NEXT:  [[V10]]:gr16alloc = ROL_r [[V9]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V12]]:gr16alloc = ROL_r [[V11]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V14]]:gr16alloc = ROL_r [[V13]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V16]]:gr16alloc = DEC_r [[V15]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V16]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  MOV_mr 6, [[V0]], 6, [[V14]], implicit-def dead $psw :: (store (s16) into %ir.p + 6)
; MIR-NEXT:  MOV_mr 6, [[V0]], 4, [[V12]], implicit-def dead $psw :: (store (s16) into %ir.p + 4)
; MIR-NEXT:  MOV_mr 6, [[V0]], 2, [[V10]], implicit-def dead $psw :: (store (s16) into %ir.p + 2)
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V8]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  $r1 = COPY [[V10]]
; MIR-NEXT:  $r2 = COPY [[V12]]
; MIR-NEXT:  $r3 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_store
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE-NEXT:  liveins: $r0
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V7:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V10:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V12:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V15:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V16:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8]]:gr16alloc = ASL_r [[V7]], implicit-def $psw
; MIRE-NEXT:  [[V10]]:gr16alloc = ROL_r [[V9]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V12]]:gr16alloc = ROL_r [[V11]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V14]]:gr16alloc = ROL_r [[V13]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V16]]:gr16alloc = DEC_r [[V15]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V16]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  MOV_mr 6, [[V0]], 6, [[V14]], implicit-def dead $psw :: (store (s16) into %ir.p + 6)
; MIRE-NEXT:  MOV_mr 6, [[V0]], 4, [[V12]], implicit-def dead $psw :: (store (s16) into %ir.p + 4)
; MIRE-NEXT:  MOV_mr 6, [[V0]], 2, [[V10]], implicit-def dead $psw :: (store (s16) into %ir.p + 2)
; MIRE-NEXT:  MOV_mr 1, [[V0]], 0, [[V8]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIRE-NEXT:  $r0 = COPY [[V8]]
; MIRE-NEXT:  $r1 = COPY [[V10]]
; MIRE-NEXT:  $r2 = COPY [[V12]]
; MIRE-NEXT:  $r3 = COPY [[V14]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @shl64_call(i64 %x) nounwind {
  %r = shl i64 %x, 5
  %t = call i64 @f64(i64 %r)
  ret i64 %r
}
; CHECK-LABEL: shl64_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #32, SP
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    mov 42(SP), R2
; CHECK-NEXT:    mov 40(SP), R3
; CHECK-NEXT:    mov 36(SP), R4
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB46_1:
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R3
; CHECK-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R2
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    rol R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB46_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, f64
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #32, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov 30(SP), R1
; OPT-NEXT:    mov 26(SP), R2
; OPT-NEXT:    mov 24(SP), R4
; OPT-NEXT:    mov 22(SP), R5
; OPT-NEXT:    mov #5, R0
; OPT-NEXT: .LBB46_1:
; OPT-NEXT:    asl R5
; OPT-NEXT:    rol R4
; OPT-NEXT:    rol R2
; OPT-NEXT:    rol R1
; OPT-NEXT:    sob R0, .LBB46_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov R2, 4(R0)
; OPT-NEXT:    mov R4, 2(R0)
; OPT-NEXT:    mov R5, @R0
; OPT-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    jsr PC, f64
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_call>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 1a 00  sub #32, SP
; OBJ-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJ-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJ-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJ-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 36 11 10 00  mov R4, 20(SP)
; OBJ-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJ-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJ-NEXT: 84 1d 10 00  mov 20(SP), R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJ-NEXT: 43 0c        rol R3
; OBJ-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJ-NEXT: 42 0c        rol R2
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 41 0c        rol R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 10 00  mov R4, 20(SP)
; OBJ-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJ-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJ-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: dc 02        bne {{[0-7]+}} <shl64_call+0x2e>
; OBJ-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJ-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJ-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 f64
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: c6 65 1a 00  add #32, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #14, SP
; EIS-NEXT:    mov 30(SP), R1
; EIS-NEXT:    mov 26(SP), R2
; EIS-NEXT:    mov 24(SP), R4
; EIS-NEXT:    mov 22(SP), R5
; EIS-NEXT:    mov #5, R0
; EIS-NEXT: .LBB46_1:
; EIS-NEXT:    asl R5
; EIS-NEXT:    rol R4
; EIS-NEXT:    rol R2
; EIS-NEXT:    rol R1
; EIS-NEXT:    sob R0, .LBB46_1
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R1, 6(R0)
; EIS-NEXT:    mov R2, 4(R0)
; EIS-NEXT:    mov R4, 2(R0)
; EIS-NEXT:    mov R5, @R0
; EIS-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    jsr PC, f64
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 12(SP), R3                          ; 2-byte Folded Reload
; EIS-NEXT:    add #14, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_call:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #32, SP
; EIS0-NEXT:    mov 44(SP), R1
; EIS0-NEXT:    mov 42(SP), R2
; EIS0-NEXT:    mov 40(SP), R3
; EIS0-NEXT:    mov 36(SP), R4
; EIS0-NEXT:    mov #5, R0
; EIS0-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT: .LBB46_1:
; EIS0-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 26(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 24(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 22(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 20(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asl R4
; EIS0-NEXT:    mov R4, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    rol R3
; EIS0-NEXT:    mov R3, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    rol R2
; EIS0-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    rol R1
; EIS0-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 24(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 26(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 30(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB46_1
; EIS0-NEXT:       ; %bb.2:
; EIS0-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov SP, R0
; EIS0-NEXT:    mov R4, 6(R0)
; EIS0-NEXT:    mov R3, 4(R0)
; EIS0-NEXT:    mov R2, 2(R0)
; EIS0-NEXT:    mov R1, @R0
; EIS0-NEXT:    jsr PC, f64
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    add #32, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_call>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 1a 00  sub #32, SP
; OBJE-NEXT: 81 1d 24 00  mov 44(SP), R1
; OBJE-NEXT: 82 1d 22 00  mov 42(SP), R2
; OBJE-NEXT: 83 1d 20 00  mov 40(SP), R3
; OBJE-NEXT: 84 1d 1e 00  mov 36(SP), R4
; OBJE-NEXT: c0 15 05 00  mov #5, R0
; OBJE-NEXT: 36 11 10 00  mov R4, 20(SP)
; OBJE-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJE-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJE-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJE-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJE-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJE-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJE-NEXT: 82 1d 14 00  mov 24(SP), R2
; OBJE-NEXT: 83 1d 12 00  mov 22(SP), R3
; OBJE-NEXT: 84 1d 10 00  mov 20(SP), R4
; OBJE-NEXT: c4 0c        asl R4
; OBJE-NEXT: 36 11 08 00  mov R4, 10(SP)
; OBJE-NEXT: 43 0c        rol R3
; OBJE-NEXT: f6 10 0a 00  mov R3, 12(SP)
; OBJE-NEXT: 42 0c        rol R2
; OBJE-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJE-NEXT: 41 0c        rol R1
; OBJE-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 10 00  mov R4, 20(SP)
; OBJE-NEXT: f6 10 12 00  mov R3, 22(SP)
; OBJE-NEXT: b6 10 14 00  mov R2, 24(SP)
; OBJE-NEXT: 76 10 16 00  mov R1, 26(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 18 00  mov R1, 30(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: dc 02        bne {{[0-7]+}} <shl64_call+0x2e>
; OBJE-NEXT: 84 1d 0e 00  mov 16(SP), R4
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: 82 1d 0a 00  mov 12(SP), R2
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 80 11        mov SP, R0
; OBJE-NEXT: 30 11 06 00  mov R4, 6(R0)
; OBJE-NEXT: f0 10 04 00  mov R3, 4(R0)
; OBJE-NEXT: b0 10 02 00  mov R2, 2(R0)
; OBJE-NEXT: 48 10        mov R1, @R0
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 f64
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: c6 65 1a 00  add #32, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_call
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIR-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 6, [[V16]], 6, [[V13]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 6, [[V16]], 4, [[V11]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 6, [[V16]], 2, [[V9]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V16]], 0, [[V7]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  CALL @f64, csr_pdp11_ret64, implicit-def dead $psw, implicit-def $r6, implicit-def $r0, implicit-def $r1, implicit-def $r2, implicit-def $r3
; MIR-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = COPY $r1
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = COPY $r2
; MIR-NEXT:  [[V20:%[0-9]+]]:gr16alloc = COPY $r3
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  $r1 = COPY [[V9]]
; MIR-NEXT:  $r2 = COPY [[V11]]
; MIR-NEXT:  $r3 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: shl64_call
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 6)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.3 + 2)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7]]:gr16alloc = ASL_r [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V9]]:gr16alloc = ROL_r [[V8]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V11]]:gr16alloc = ROL_r [[V10]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V13]]:gr16alloc = ROL_r [[V12]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15]]:gr16alloc = DEC_r [[V14]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V15]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = COPY $r6
; MIRE-NEXT:  MOV_mr 6, [[V16]], 6, [[V13]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  MOV_mr 6, [[V16]], 4, [[V11]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  MOV_mr 6, [[V16]], 2, [[V9]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  MOV_mr 1, [[V16]], 0, [[V7]], implicit-def dead $psw :: (store (s16))
; MIRE-NEXT:  CALL @f64, csr_pdp11_ret64, implicit-def dead $psw, implicit-def $r6, implicit-def $r0, implicit-def $r1, implicit-def $r2, implicit-def $r3
; MIRE-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = COPY $r0
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = COPY $r1
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = COPY $r2
; MIRE-NEXT:  [[V20:%[0-9]+]]:gr16alloc = COPY $r3
; MIRE-NEXT:  $r0 = COPY [[V7]]
; MIRE-NEXT:  $r1 = COPY [[V9]]
; MIRE-NEXT:  $r2 = COPY [[V11]]
; MIRE-NEXT:  $r3 = COPY [[V13]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @srl64_in_loop(i64 %x, i16 %n) nounwind {
  br label %loop
loop:
    %i = phi i16 [ 0, %0 ], [ %inext, %loop ]
    %acc = phi i64 [ %x, %0 ], [ %anext, %loop ]
    %a = zext i16 %n to i64
    %anext = lshr i64 %acc, %a
    %inext = add i16 %i, 1
    %c = icmp slt i16 %inext, 3
    br i1 %c, label %loop, label %exit
exit:
    ret i64 %anext
}
; CHECK-LABEL: srl64_in_loop:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov 54(SP), R0
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    mov 50(SP), R2
; CHECK-NEXT:    mov 46(SP), R3
; CHECK-NEXT:    mov #0, R4
; CHECK-NEXT:    mov 56(SP), R5
; CHECK-NEXT:    mov R5, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB47_1
; CHECK-NEXT: .LBB47_1:
; CHECK-NEXT:       ; =>This Loop Header: Depth=1
; CHECK-NEXT:       ;     Child Loop BB47_2 Depth 2
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 26(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 30(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 34(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB47_3
; CHECK-NEXT: .LBB47_2:
; CHECK-NEXT:       ;   Parent Loop BB47_1 Depth=1
; CHECK-NEXT:       ; =>  This Inner Loop Header: Depth=2
; CHECK-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB47_2
; CHECK-NEXT: .LBB47_3:
; CHECK-NEXT:       ;   in Loop: Header=BB47_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R5
; CHECK-NEXT:    mov R5, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    bgt .LBB47_1
; CHECK-NEXT:    br .LBB47_4
; CHECK-NEXT: .LBB47_4:
; CHECK-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_in_loop:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov #0, R3
; OPT-NEXT:    mov 22(SP), R4
; OPT-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    br .LBB47_2
; OPT-NEXT: .LBB47_1:
; OPT-NEXT:       ;   in Loop: Header=BB47_2 Depth=1
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp #3, R3
; OPT-NEXT:    ble .LBB47_4
; OPT-NEXT: .LBB47_2:
; OPT-NEXT:       ; =>This Loop Header: Depth=1
; OPT-NEXT:       ;     Child Loop BB47_3 Depth 2
; OPT-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R5
; OPT-NEXT:    tst R4
; OPT-NEXT:    beq .LBB47_1
; OPT-NEXT: .LBB47_3:
; OPT-NEXT:       ;   Parent Loop BB47_2 Depth=1
; OPT-NEXT:       ; =>  This Inner Loop Header: Depth=2
; OPT-NEXT:    clc
; OPT-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; OPT-NEXT:    ror R4
; OPT-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    ror R2
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R5, .LBB47_3
; OPT-NEXT:    br .LBB47_1
; OPT-NEXT: .LBB47_4:
; OPT-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_in_loop>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 20 00  sub #40, SP
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJ-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJ-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJ-NEXT: c4 15 00 00  mov #0, R4
; OBJ-NEXT: 85 1d 2e 00  mov 56(SP), R5
; OBJ-NEXT: 76 11 14 00  mov R5, 24(SP)
; OBJ-NEXT: 36 11 16 00  mov R4, 26(SP)
; OBJ-NEXT: f6 10 18 00  mov R3, 30(SP)
; OBJ-NEXT: b6 10 1a 00  mov R2, 32(SP)
; OBJ-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <srl64_in_loop+0x3a>
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 85 1d 16 00  mov 26(SP), R5
; OBJ-NEXT: 84 1d 18 00  mov 30(SP), R4
; OBJ-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJ-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJ-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJ-NEXT: 76 11 08 00  mov R5, 10(SP)
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1d 03        beq {{[0-7]+}} <srl64_in_loop+0xaa>
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJ-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJ-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e3 02        bne {{[0-7]+}} <srl64_in_loop+0x70>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJ-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJ-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJ-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 05 10        mov R0, R5
; OBJ-NEXT: 76 11 16 00  mov R5, 26(SP)
; OBJ-NEXT: 36 11 18 00  mov R4, 30(SP)
; OBJ-NEXT: f6 10 1a 00  mov R3, 32(SP)
; OBJ-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJ-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJ-NEXT: c0 25 03 00  cmp #3, R0
; OBJ-NEXT: a6 06        bgt {{[0-7]+}} <srl64_in_loop+0x3a>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <srl64_in_loop+0xf0>
; OBJ-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 20 00  add #40, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_in_loop:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #4, SP
; EIS-NEXT:    mov 20(SP), R0
; EIS-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov 16(SP), R2
; EIS-NEXT:    mov 14(SP), R1
; EIS-NEXT:    mov 12(SP), R0
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    mov 22(SP), R4
; EIS-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    br .LBB47_2
; EIS-NEXT: .LBB47_1:
; EIS-NEXT:       ;   in Loop: Header=BB47_2 Depth=1
; EIS-NEXT:    add #1, R3
; EIS-NEXT:    cmp #3, R3
; EIS-NEXT:    ble .LBB47_4
; EIS-NEXT: .LBB47_2:
; EIS-NEXT:       ; =>This Loop Header: Depth=1
; EIS-NEXT:       ;     Child Loop BB47_3 Depth 2
; EIS-NEXT:    mov 0(SP), R4                           ; 2-byte Folded Reload
; EIS-NEXT:    mov R4, R5
; EIS-NEXT:    tst R4
; EIS-NEXT:    beq .LBB47_1
; EIS-NEXT: .LBB47_3:
; EIS-NEXT:       ;   Parent Loop BB47_2 Depth=1
; EIS-NEXT:       ; =>  This Inner Loop Header: Depth=2
; EIS-NEXT:    clc
; EIS-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; EIS-NEXT:    ror R4
; EIS-NEXT:    mov R4, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    ror R2
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R0
; EIS-NEXT:    sob R5, .LBB47_3
; EIS-NEXT:    br .LBB47_1
; EIS-NEXT: .LBB47_4:
; EIS-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; EIS-NEXT:    add #4, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_in_loop:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    sub #40, SP
; EIS0-NEXT:    mov 54(SP), R0
; EIS0-NEXT:    mov 52(SP), R1
; EIS0-NEXT:    mov 50(SP), R2
; EIS0-NEXT:    mov 46(SP), R3
; EIS0-NEXT:    mov #0, R4
; EIS0-NEXT:    mov 56(SP), R5
; EIS0-NEXT:    mov R5, 24(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R4, 26(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 30(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 32(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 34(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    br .LBB47_1
; EIS0-NEXT: .LBB47_1:
; EIS0-NEXT:       ; =>This Loop Header: Depth=1
; EIS0-NEXT:       ;     Child Loop BB47_2 Depth 2
; EIS0-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 26(SP), R5                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 30(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 32(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 34(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 36(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R5, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB47_3
; EIS0-NEXT: .LBB47_2:
; EIS0-NEXT:       ;   Parent Loop BB47_1 Depth=1
; EIS0-NEXT:       ; =>  This Inner Loop Header: Depth=2
; EIS0-NEXT:    mov 22(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB47_2
; EIS0-NEXT: .LBB47_3:
; EIS0-NEXT:       ;   in Loop: Header=BB47_1 Depth=1
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 14(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 12(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R4, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    add #1, R0
; EIS0-NEXT:    mov R0, R5
; EIS0-NEXT:    mov R5, 26(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R4, 30(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 32(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 34(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 36(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    cmp #3, R0
; EIS0-NEXT:    bgt .LBB47_1
; EIS0-NEXT:    br .LBB47_4
; EIS0-NEXT: .LBB47_4:
; EIS0-NEXT:    mov 6(SP), R3                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #40, SP
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_in_loop>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 20 00  sub #40, SP
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 81 1d 2a 00  mov 52(SP), R1
; OBJE-NEXT: 82 1d 28 00  mov 50(SP), R2
; OBJE-NEXT: 83 1d 26 00  mov 46(SP), R3
; OBJE-NEXT: c4 15 00 00  mov #0, R4
; OBJE-NEXT: 85 1d 2e 00  mov 56(SP), R5
; OBJE-NEXT: 76 11 14 00  mov R5, 24(SP)
; OBJE-NEXT: 36 11 16 00  mov R4, 26(SP)
; OBJE-NEXT: f6 10 18 00  mov R3, 30(SP)
; OBJE-NEXT: b6 10 1a 00  mov R2, 32(SP)
; OBJE-NEXT: 76 10 1c 00  mov R1, 34(SP)
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 00 01        br {{[0-7]+}} <srl64_in_loop+0x3a>
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: 85 1d 16 00  mov 26(SP), R5
; OBJE-NEXT: 84 1d 18 00  mov 30(SP), R4
; OBJE-NEXT: 83 1d 1a 00  mov 32(SP), R3
; OBJE-NEXT: 82 1d 1c 00  mov 34(SP), R2
; OBJE-NEXT: 81 1d 1e 00  mov 36(SP), R1
; OBJE-NEXT: 76 11 08 00  mov R5, 10(SP)
; OBJE-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJE-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJE-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 1d 03        beq {{[0-7]+}} <srl64_in_loop+0xaa>
; OBJE-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJE-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJE-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: a1 00        clc
; OBJE-NEXT: 01 0c        ror R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 0a 00  mov R4, 12(SP)
; OBJE-NEXT: f6 10 0c 00  mov R3, 14(SP)
; OBJE-NEXT: b6 10 0e 00  mov R2, 16(SP)
; OBJE-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 12 00  mov R1, 22(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e3 02        bne {{[0-7]+}} <srl64_in_loop+0x70>
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJE-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJE-NEXT: 83 1d 0c 00  mov 14(SP), R3
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: 36 11 00 00  mov R4, 0(SP)
; OBJE-NEXT: f6 10 02 00  mov R3, 2(SP)
; OBJE-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: c0 65 01 00  add #1, R0
; OBJE-NEXT: 05 10        mov R0, R5
; OBJE-NEXT: 76 11 16 00  mov R5, 26(SP)
; OBJE-NEXT: 36 11 18 00  mov R4, 30(SP)
; OBJE-NEXT: f6 10 1a 00  mov R3, 32(SP)
; OBJE-NEXT: b6 10 1c 00  mov R2, 34(SP)
; OBJE-NEXT: 76 10 1e 00  mov R1, 36(SP)
; OBJE-NEXT: c0 25 03 00  cmp #3, R0
; OBJE-NEXT: a6 06        bgt {{[0-7]+}} <srl64_in_loop+0x3a>
; OBJE-NEXT: 00 01        br {{[0-7]+}} <srl64_in_loop+0xf0>
; OBJE-NEXT: 83 1d 06 00  mov 6(SP), R3
; OBJE-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 20 00  add #40, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_in_loop
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.{{[0-9]+}}
; MIR-NEXT:  BRCC_r 374, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V17:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V18:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V20:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V21:%[0-9]+]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V22:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V24:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V25:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V26:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V24]]:gr16alloc = ROR_r [[V23]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V22]]:gr16alloc = ROR_r [[V21]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V20]]:gr16alloc = ROR_r [[V19]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V18]]:gr16alloc = ROR_r [[V17]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V26]]:gr16alloc = DEC_r [[V25]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V26]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V15]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V24]], %bb.[[LOOP]]
; MIR-NEXT:  [[V13]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V22]], %bb.[[LOOP]]
; MIR-NEXT:  [[V11]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V20]], %bb.[[LOOP]]
; MIR-NEXT:  [[V9]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V18]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7]]:gr16alloc = ADD_ir [[V6]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 378, 3, [[V7]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  $r1 = COPY [[V11]]
; MIR-NEXT:  $r2 = COPY [[V13]]
; MIR-NEXT:  $r3 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: srl64_in_loop
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V4]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.{{[0-9]+}}
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V9:%[0-9]+]], %bb.{{[0-9]+}}
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.{{[0-9]+}}
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.{{[0-9]+}}
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.{{[0-9]+}}
; MIRE-NEXT:  BRCC_r 374, [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V17:%[0-9]+]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V18:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V20:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V21:%[0-9]+]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V22:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V23:%[0-9]+]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V24:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V25:%[0-9]+]]:gr16alloc = PHI [[V5]], %bb.{{[0-9]+}}, [[V26:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  CLC_cg implicit-def $psw
; MIRE-NEXT:  [[V24]]:gr16alloc = ROR_r [[V23]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V22]]:gr16alloc = ROR_r [[V21]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V20]]:gr16alloc = ROR_r [[V19]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V18]]:gr16alloc = ROR_r [[V17]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V26]]:gr16alloc = DEC_r [[V25]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V26]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V15]]:gr16alloc = PHI [[V14]], %bb.{{[0-9]+}}, [[V24]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V13]]:gr16alloc = PHI [[V12]], %bb.{{[0-9]+}}, [[V22]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V11]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V20]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V9]]:gr16alloc = PHI [[V8]], %bb.{{[0-9]+}}, [[V18]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V7]]:gr16alloc = ADD_ir [[V6]], 1, implicit-def dead $psw
; MIRE-NEXT:  BRCC_ir 378, 3, [[V7]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIRE-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  $r0 = COPY [[V9]]
; MIRE-NEXT:  $r1 = COPY [[V11]]
; MIRE-NEXT:  $r2 = COPY [[V13]]
; MIRE-NEXT:  $r3 = COPY [[V15]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i64 @sra64_pressure(i64 %x, i64 %y, i64 %z, i16 %n) nounwind {
  %a = zext i16 %n to i64
  %p = add i64 %y, %z
  %q = xor i64 %y, %z
  %s = ashr i64 %z, %a
  %t = add i64 %p, %q
  %u = xor i64 %t, %s
  %b = zext i16 %n to i64
  %v = add i64 %u, %b
  ret i64 %v
}
; CHECK-LABEL: sra64_pressure:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #62, SP
; CHECK-NEXT:    mov 116(SP), R1
; CHECK-NEXT:    mov 114(SP), R2
; CHECK-NEXT:    mov 112(SP), R3
; CHECK-NEXT:    mov 110(SP), R4
; CHECK-NEXT:    mov 106(SP), R0
; CHECK-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 104(SP), R0
; CHECK-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 102(SP), R0
; CHECK-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 100(SP), R5
; CHECK-NEXT:    mov 120(SP), R0
; CHECK-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    add R4, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R2, R0
; CHECK-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R4, R5
; CHECK-NEXT:    mov R5, 46(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB48_2
; CHECK-NEXT: .LBB48_1:
; CHECK-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    ror R2
; CHECK-NEXT:    ror R3
; CHECK-NEXT:    ror R4
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 52(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 54(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB48_1
; CHECK-NEXT: .LBB48_2:
; CHECK-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 52(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R2
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    adc R3
; CHECK-NEXT:    add R0, R3
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R3
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R0, R2
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R5, R1
; CHECK-NEXT:    mov 44(SP), R5                          ; 2-byte Folded Reload
; CHECK-NEXT:    xor R4, R0
; CHECK-NEXT:    mov #0, R4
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
; CHECK-NEXT:    add #62, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    rts PC

; OPT-LABEL: sra64_pressure:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #20, SP
; OPT-NEXT:    mov 52(SP), R4
; OPT-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 42(SP), R2
; OPT-NEXT:    mov 54(SP), R1
; OPT-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 44(SP), R3
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    xor R4, R0
; OPT-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 50(SP), R4
; OPT-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 40(SP), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    xor R4, R0
; OPT-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    mov 46(SP), R5
; OPT-NEXT:    mov R5, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 36(SP), R4
; OPT-NEXT:    mov R4, R0
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R3
; OPT-NEXT:    mov 16(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    xor R5, R4
; OPT-NEXT:    add R0, R4
; OPT-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    add R0, R3
; OPT-NEXT:    mov 56(SP), R0
; OPT-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB48_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB48_2:
; OPT-NEXT:    asr R5
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R4
; OPT-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    ror R4
; OPT-NEXT:    mov R4, 16(SP)                          ; 2-byte Folded Spill
; OPT-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    sob R0, .LBB48_2
; OPT-NEXT:    br .LBB48_4
; OPT-NEXT: .LBB48_3:
; OPT-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; OPT-NEXT: .LBB48_4:
; OPT-NEXT:    xor R5, R3
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; OPT-NEXT:    xor R4, R1
; OPT-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; OPT-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; OPT-NEXT:    xor R4, R0
; OPT-NEXT:    mov #0, R4
; OPT-NEXT:    mov 4(SP), R5                           ; 2-byte Folded Reload
; OPT-NEXT:    add R5, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    adc R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R2
; OPT-NEXT:    adc R3
; OPT-NEXT:    add R4, R3
; OPT-NEXT:    add #20, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra64_pressure>:
; OBJ: 26 11        mov R4, -(SP)
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: c6 e5 32 00  sub #62, SP
; OBJ-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJ-NEXT: 82 1d 4c 00  mov 114(SP), R2
; OBJ-NEXT: 83 1d 4a 00  mov 112(SP), R3
; OBJ-NEXT: 84 1d 48 00  mov 110(SP), R4
; OBJ-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJ-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJ-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJ-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJ-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJ-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJ-NEXT: 85 1d 40 00  mov 100(SP), R5
; OBJ-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJ-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJ-NEXT: 40 11        mov R5, R0
; OBJ-NEXT: 00 61        add R4, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 60        add R3, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 40 0b        adc R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJ-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJ-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJ-NEXT: 80 78        xor R2, R0
; OBJ-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJ-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJ-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJ-NEXT: 05 79        xor R4, R5
; OBJ-NEXT: 76 11 26 00  mov R5, 46(SP)
; OBJ-NEXT: 36 11 28 00  mov R4, 50(SP)
; OBJ-NEXT: f6 10 2a 00  mov R3, 52(SP)
; OBJ-NEXT: b6 10 2c 00  mov R2, 54(SP)
; OBJ-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1c 03        beq {{[0-7]+}} <sra64_pressure+0x110>
; OBJ-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJ-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJ-NEXT: 82 1d 2c 00  mov 54(SP), R2
; OBJ-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJ-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 02 0c        ror R2
; OBJ-NEXT: 03 0c        ror R3
; OBJ-NEXT: 04 0c        ror R4
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 36 11 28 00  mov R4, 50(SP)
; OBJ-NEXT: f6 10 2a 00  mov R3, 52(SP)
; OBJ-NEXT: b6 10 2c 00  mov R2, 54(SP)
; OBJ-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: e4 02        bne {{[0-7]+}} <sra64_pressure+0xd8>
; OBJ-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJ-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJ-NEXT: 85 1d 2a 00  mov 52(SP), R5
; OBJ-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJ-NEXT: 41 0b        adc R1
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 42 0b        adc R2
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 02 60        add R0, R2
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 43 0b        adc R3
; OBJ-NEXT: 03 60        add R0, R3
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 03 78        xor R0, R3
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 02 78        xor R0, R2
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 41 79        xor R5, R1
; OBJ-NEXT: 85 1d 24 00  mov 44(SP), R5
; OBJ-NEXT: 00 79        xor R4, R0
; OBJ-NEXT: c4 15 00 00  mov #0, R4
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
; OBJ-NEXT: c6 65 32 00  add #62, SP
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sra64_pressure:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    sub #20, SP
; EIS-NEXT:    mov 52(SP), R4
; EIS-NEXT:    mov R4, 12(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 42(SP), R2
; EIS-NEXT:    mov 54(SP), R1
; EIS-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 44(SP), R3
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    xor R1, R0
; EIS-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, R0
; EIS-NEXT:    xor R4, R0
; EIS-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov 50(SP), R4
; EIS-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 40(SP), R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    xor R4, R0
; EIS-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    mov 46(SP), R5
; EIS-NEXT:    mov R5, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 36(SP), R4
; EIS-NEXT:    mov R4, R0
; EIS-NEXT:    add R5, R0
; EIS-NEXT:    adc R1
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 14(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    add R5, R1
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 12(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    add R5, R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    add R5, R3
; EIS-NEXT:    mov 16(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    xor R5, R4
; EIS-NEXT:    add R0, R4
; EIS-NEXT:    mov R4, 6(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    adc R1
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    add R0, R1
; EIS-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    add R0, R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    add R0, R3
; EIS-NEXT:    mov 56(SP), R0
; EIS-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS-NEXT:    tst R0
; EIS-NEXT:    beq .LBB48_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT: .LBB48_2:
; EIS-NEXT:    asr R5
; EIS-NEXT:    ror R1
; EIS-NEXT:    ror R4
; EIS-NEXT:    mov R4, 14(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    ror R4
; EIS-NEXT:    mov R4, 16(SP)                          ; 2-byte Folded Spill
; EIS-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    sob R0, .LBB48_2
; EIS-NEXT:    br .LBB48_4
; EIS-NEXT: .LBB48_3:
; EIS-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 10(SP), R5                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 14(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; EIS-NEXT: .LBB48_4:
; EIS-NEXT:    xor R5, R3
; EIS-NEXT:    xor R1, R2
; EIS-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; EIS-NEXT:    xor R4, R1
; EIS-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS-NEXT:    mov 16(SP), R4                          ; 2-byte Folded Reload
; EIS-NEXT:    xor R4, R0
; EIS-NEXT:    mov #0, R4
; EIS-NEXT:    mov 4(SP), R5                           ; 2-byte Folded Reload
; EIS-NEXT:    add R5, R0
; EIS-NEXT:    adc R1
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    add R4, R1
; EIS-NEXT:    adc R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    add R4, R2
; EIS-NEXT:    adc R3
; EIS-NEXT:    add R4, R3
; EIS-NEXT:    add #20, SP
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra64_pressure:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R5, -(SP)
; EIS0-NEXT:    sub #62, SP
; EIS0-NEXT:    mov 116(SP), R1
; EIS0-NEXT:    mov 114(SP), R2
; EIS0-NEXT:    mov 112(SP), R3
; EIS0-NEXT:    mov 110(SP), R4
; EIS0-NEXT:    mov 106(SP), R0
; EIS0-NEXT:    mov R0, 30(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 104(SP), R0
; EIS0-NEXT:    mov R0, 34(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 102(SP), R0
; EIS0-NEXT:    mov R0, 40(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 100(SP), R5
; EIS0-NEXT:    mov 120(SP), R0
; EIS0-NEXT:    mov R0, 44(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R5, R0
; EIS0-NEXT:    add R4, R0
; EIS0-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    add R3, R0
; EIS0-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    mov R0, 20(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    mov R0, 24(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 20(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    add R2, R0
; EIS0-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 24(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R0
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov R0, 26(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 30(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov R0, 32(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 34(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R2, R0
; EIS0-NEXT:    mov R0, 36(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 40(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R3, R0
; EIS0-NEXT:    mov R0, 42(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov 44(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R4, R5
; EIS0-NEXT:    mov R5, 46(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 52(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 54(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    beq .LBB48_2
; EIS0-NEXT: .LBB48_1:
; EIS0-NEXT:    mov 60(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 56(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 54(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 52(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    asr R1
; EIS0-NEXT:    ror R2
; EIS0-NEXT:    ror R3
; EIS0-NEXT:    ror R4
; EIS0-NEXT:    dec R0
; EIS0-NEXT:    mov R4, 50(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R3, 52(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 54(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R1, 56(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 60(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    bne .LBB48_1
; EIS0-NEXT: .LBB48_2:
; EIS0-NEXT:    mov 26(SP), R3                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 46(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 54(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 52(SP), R5                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 50(SP), R4                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 56(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov 42(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    adc R2
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R0, R1
; EIS0-NEXT:    mov 36(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R2
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R0, R2
; EIS0-NEXT:    mov 32(SP), R0                          ; 2-byte Folded Reload
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R0, R3
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    xor R0, R3
; EIS0-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    xor R0, R2
; EIS0-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    xor R5, R1
; EIS0-NEXT:    mov 44(SP), R5                          ; 2-byte Folded Reload
; EIS0-NEXT:    xor R4, R0
; EIS0-NEXT:    mov #0, R4
; EIS0-NEXT:    add R5, R0
; EIS0-NEXT:    adc R1
; EIS0-NEXT:    adc R2
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R4, R1
; EIS0-NEXT:    adc R2
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R4, R2
; EIS0-NEXT:    adc R3
; EIS0-NEXT:    add R4, R3
; EIS0-NEXT:    add #62, SP
; EIS0-NEXT:    mov (SP)+, R5
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sra64_pressure>:
; OBJE: 26 11        mov R4, -(SP)
; OBJE-NEXT: 66 11        mov R5, -(SP)
; OBJE-NEXT: c6 e5 32 00  sub #62, SP
; OBJE-NEXT: 81 1d 4e 00  mov 116(SP), R1
; OBJE-NEXT: 82 1d 4c 00  mov 114(SP), R2
; OBJE-NEXT: 83 1d 4a 00  mov 112(SP), R3
; OBJE-NEXT: 84 1d 48 00  mov 110(SP), R4
; OBJE-NEXT: 80 1d 46 00  mov 106(SP), R0
; OBJE-NEXT: 36 10 18 00  mov R0, 30(SP)
; OBJE-NEXT: 80 1d 44 00  mov 104(SP), R0
; OBJE-NEXT: 36 10 1c 00  mov R0, 34(SP)
; OBJE-NEXT: 80 1d 42 00  mov 102(SP), R0
; OBJE-NEXT: 36 10 20 00  mov R0, 40(SP)
; OBJE-NEXT: 85 1d 40 00  mov 100(SP), R5
; OBJE-NEXT: 80 1d 50 00  mov 120(SP), R0
; OBJE-NEXT: 36 10 24 00  mov R0, 44(SP)
; OBJE-NEXT: 40 11        mov R5, R0
; OBJE-NEXT: 00 61        add R4, R0
; OBJE-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJE-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJE-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJE-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJE-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: c0 60        add R3, R0
; OBJE-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJE-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 36 10 10 00  mov R0, 20(SP)
; OBJE-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 36 10 14 00  mov R0, 24(SP)
; OBJE-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJE-NEXT: 80 60        add R2, R0
; OBJE-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJE-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJE-NEXT: 40 0b        adc R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 36 10 16 00  mov R0, 26(SP)
; OBJE-NEXT: 80 1d 18 00  mov 30(SP), R0
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 36 10 1a 00  mov R0, 32(SP)
; OBJE-NEXT: 80 1d 1c 00  mov 34(SP), R0
; OBJE-NEXT: 80 78        xor R2, R0
; OBJE-NEXT: 36 10 1e 00  mov R0, 36(SP)
; OBJE-NEXT: 80 1d 20 00  mov 40(SP), R0
; OBJE-NEXT: c0 78        xor R3, R0
; OBJE-NEXT: 36 10 22 00  mov R0, 42(SP)
; OBJE-NEXT: 80 1d 24 00  mov 44(SP), R0
; OBJE-NEXT: 05 79        xor R4, R5
; OBJE-NEXT: 76 11 26 00  mov R5, 46(SP)
; OBJE-NEXT: 36 11 28 00  mov R4, 50(SP)
; OBJE-NEXT: f6 10 2a 00  mov R3, 52(SP)
; OBJE-NEXT: b6 10 2c 00  mov R2, 54(SP)
; OBJE-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: 1c 03        beq {{[0-7]+}} <sra64_pressure+0x110>
; OBJE-NEXT: 80 1d 30 00  mov 60(SP), R0
; OBJE-NEXT: 81 1d 2e 00  mov 56(SP), R1
; OBJE-NEXT: 82 1d 2c 00  mov 54(SP), R2
; OBJE-NEXT: 83 1d 2a 00  mov 52(SP), R3
; OBJE-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJE-NEXT: 81 0c        asr R1
; OBJE-NEXT: 02 0c        ror R2
; OBJE-NEXT: 03 0c        ror R3
; OBJE-NEXT: 04 0c        ror R4
; OBJE-NEXT: c0 0a        dec R0
; OBJE-NEXT: 36 11 28 00  mov R4, 50(SP)
; OBJE-NEXT: f6 10 2a 00  mov R3, 52(SP)
; OBJE-NEXT: b6 10 2c 00  mov R2, 54(SP)
; OBJE-NEXT: 76 10 2e 00  mov R1, 56(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 30 00  mov R1, 60(SP)
; OBJE-NEXT: c0 0b        tst R0
; OBJE-NEXT: e4 02        bne {{[0-7]+}} <sra64_pressure+0xd8>
; OBJE-NEXT: 83 1d 16 00  mov 26(SP), R3
; OBJE-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJE-NEXT: 81 1d 26 00  mov 46(SP), R1
; OBJE-NEXT: 80 1d 2c 00  mov 54(SP), R0
; OBJE-NEXT: 85 1d 2a 00  mov 52(SP), R5
; OBJE-NEXT: 84 1d 28 00  mov 50(SP), R4
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: 80 1d 2e 00  mov 56(SP), R0
; OBJE-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJE-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJE-NEXT: 80 1d 22 00  mov 42(SP), R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 42 0b        adc R2
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 01 60        add R0, R1
; OBJE-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJE-NEXT: 42 0b        adc R2
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 02 60        add R0, R2
; OBJE-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 03 60        add R0, R3
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: 03 78        xor R0, R3
; OBJE-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJE-NEXT: 02 78        xor R0, R2
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 41 79        xor R5, R1
; OBJE-NEXT: 85 1d 24 00  mov 44(SP), R5
; OBJE-NEXT: 00 79        xor R4, R0
; OBJE-NEXT: c4 15 00 00  mov #0, R4
; OBJE-NEXT: 40 61        add R5, R0
; OBJE-NEXT: 41 0b        adc R1
; OBJE-NEXT: 42 0b        adc R2
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 01 61        add R4, R1
; OBJE-NEXT: 42 0b        adc R2
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 02 61        add R4, R2
; OBJE-NEXT: 43 0b        adc R3
; OBJE-NEXT: 03 61        add R4, R3
; OBJE-NEXT: c6 65 32 00  add #62, SP
; OBJE-NEXT: 85 15        mov (SP)+, R5
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra64_pressure
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 4)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 6)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = XOR_rr [[V3]], [[V2]], implicit-def dead $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = XOR_rr [[V1]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 2)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V6]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.8)
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V10]], [[V9]], implicit-def $psw
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADC_r [[V7]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = ADD_rr [[V12]], [[V6]], implicit-def $psw
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = ADC_r [[V13]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADC_r [[V14]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V16]], [[V0]], implicit-def $psw
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = ADC_r [[V17]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V20:%[0-9]+]]:gr16alloc = ADD_rr [[V19]], [[V2]], implicit-def $psw
; MIR-NEXT:  [[V21:%[0-9]+]]:gr16alloc = XOR_rr [[V10]], [[V9]], implicit-def dead $psw
; MIR-NEXT:  [[V22:%[0-9]+]]:gr16alloc = ADD_rr [[V11]], [[V21]], implicit-def $psw
; MIR-NEXT:  [[V23:%[0-9]+]]:gr16alloc = ADC_r [[V15]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V24:%[0-9]+]]:gr16alloc = ADC_r [[V18]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V25:%[0-9]+]]:gr16alloc = ADC_r [[V20]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V26:%[0-9]+]]:gr16alloc = ADD_rr [[V23]], [[V8]], implicit-def $psw
; MIR-NEXT:  [[V27:%[0-9]+]]:gr16alloc = ADC_r [[V24]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V28:%[0-9]+]]:gr16alloc = ADC_r [[V25]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V29:%[0-9]+]]:gr16alloc = ADD_rr [[V27]], [[V5]], implicit-def $psw
; MIR-NEXT:  [[V30:%[0-9]+]]:gr16alloc = ADC_r [[V28]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V31:%[0-9]+]]:gr16alloc = ADD_rr [[V30]], [[V4]], implicit-def $psw
; MIR-NEXT:  [[V32:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  BRCC_r 374, [[V32]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V34:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V35:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V36:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V37:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V38:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V39:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V40:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V41:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V42:%[0-9]+]]:gr16alloc = PHI [[V32]], %bb.{{[0-9]+}}, [[V43:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V41]]:gr16alloc = ASR_r [[V40]], implicit-def $psw
; MIR-NEXT:  [[V39]]:gr16alloc = ROR_r [[V38]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V37]]:gr16alloc = ROR_r [[V36]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V35]]:gr16alloc = ROR_r [[V34]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V43]]:gr16alloc = DEC_r [[V42]], implicit-def $psw
; MIR-NEXT:  BRCC_r 402, [[V43]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V44:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V41]], %bb.[[LOOP]]
; MIR-NEXT:  [[V45:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V39]], %bb.[[LOOP]]
; MIR-NEXT:  [[V46:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V37]], %bb.[[LOOP]]
; MIR-NEXT:  [[V47:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V35]], %bb.[[LOOP]]
; MIR-NEXT:  [[V48:%[0-9]+]]:gr16alloc = XOR_rr [[V31]], killed [[V44]], implicit-def dead $psw
; MIR-NEXT:  [[V49:%[0-9]+]]:gr16alloc = XOR_rr [[V29]], killed [[V45]], implicit-def dead $psw
; MIR-NEXT:  [[V50:%[0-9]+]]:gr16alloc = XOR_rr [[V26]], killed [[V46]], implicit-def dead $psw
; MIR-NEXT:  [[V51:%[0-9]+]]:gr16alloc = XOR_rr [[V22]], killed [[V47]], implicit-def dead $psw
; MIR-NEXT:  [[V52:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V53:%[0-9]+]]:gr16alloc = ADD_rr [[V51]], [[V32]], implicit-def $psw
; MIR-NEXT:  [[V54:%[0-9]+]]:gr16alloc = ADC_r [[V50]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V55:%[0-9]+]]:gr16alloc = ADC_r [[V49]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V56:%[0-9]+]]:gr16alloc = ADC_r [[V48]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V57:%[0-9]+]]:gr16alloc = ADD_rr [[V54]], [[V52]], implicit-def $psw
; MIR-NEXT:  [[V58:%[0-9]+]]:gr16alloc = ADC_r [[V55]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V59:%[0-9]+]]:gr16alloc = ADC_r [[V56]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V60:%[0-9]+]]:gr16alloc = ADD_rr [[V58]], [[V52]], implicit-def $psw
; MIR-NEXT:  [[V61:%[0-9]+]]:gr16alloc = ADC_r [[V59]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V62:%[0-9]+]]:gr16alloc = ADD_rr [[V61]], [[V52]], implicit-def $psw
; MIR-NEXT:  $r0 = COPY [[V53]]
; MIR-NEXT:  $r1 = COPY [[V57]]
; MIR-NEXT:  $r2 = COPY [[V60]]
; MIR-NEXT:  $r3 = COPY [[V62]]
; MIR-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3

; MIRE-LABEL: name: sra64_pressure
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  successors:{{.*}}
; MIRE:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 4)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 4, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 4)
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 6)
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 6, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 6)
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = XOR_rr [[V3]], [[V2]], implicit-def dead $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = XOR_rr [[V1]], [[V0]], implicit-def dead $psw
; MIRE-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.4 + 2)
; MIRE-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 2, implicit-def dead $psw :: (load (s16) from %fixed-stack.8 + 2)
; MIRE-NEXT:  [[V8:%[0-9]+]]:gr16alloc = XOR_rr [[V7]], [[V6]], implicit-def dead $psw
; MIRE-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIRE-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.8, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.8)
; MIRE-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V10]], [[V9]], implicit-def $psw
; MIRE-NEXT:  [[V12:%[0-9]+]]:gr16alloc = ADC_r [[V7]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V13:%[0-9]+]]:gr16alloc = ADC_r [[V1]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V14:%[0-9]+]]:gr16alloc = ADC_r [[V3]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V15:%[0-9]+]]:gr16alloc = ADD_rr [[V12]], [[V6]], implicit-def $psw
; MIRE-NEXT:  [[V16:%[0-9]+]]:gr16alloc = ADC_r [[V13]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V17:%[0-9]+]]:gr16alloc = ADC_r [[V14]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V16]], [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V19:%[0-9]+]]:gr16alloc = ADC_r [[V17]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V20:%[0-9]+]]:gr16alloc = ADD_rr [[V19]], [[V2]], implicit-def $psw
; MIRE-NEXT:  [[V21:%[0-9]+]]:gr16alloc = XOR_rr [[V10]], [[V9]], implicit-def dead $psw
; MIRE-NEXT:  [[V22:%[0-9]+]]:gr16alloc = ADD_rr [[V11]], [[V21]], implicit-def $psw
; MIRE-NEXT:  [[V23:%[0-9]+]]:gr16alloc = ADC_r [[V15]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V24:%[0-9]+]]:gr16alloc = ADC_r [[V18]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V25:%[0-9]+]]:gr16alloc = ADC_r [[V20]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V26:%[0-9]+]]:gr16alloc = ADD_rr [[V23]], [[V8]], implicit-def $psw
; MIRE-NEXT:  [[V27:%[0-9]+]]:gr16alloc = ADC_r [[V24]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V28:%[0-9]+]]:gr16alloc = ADC_r [[V25]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V29:%[0-9]+]]:gr16alloc = ADD_rr [[V27]], [[V5]], implicit-def $psw
; MIRE-NEXT:  [[V30:%[0-9]+]]:gr16alloc = ADC_r [[V28]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V31:%[0-9]+]]:gr16alloc = ADD_rr [[V30]], [[V4]], implicit-def $psw
; MIRE-NEXT:  [[V32:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIRE-NEXT:  BRCC_r 374, [[V32]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIRE:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIRE-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIRE:      [[V34:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V35:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V36:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V37:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V38:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V39:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V40:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V41:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V42:%[0-9]+]]:gr16alloc = PHI [[V32]], %bb.{{[0-9]+}}, [[V43:%[0-9]+]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V41]]:gr16alloc = ASR_r [[V40]], implicit-def $psw
; MIRE-NEXT:  [[V39]]:gr16alloc = ROR_r [[V38]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V37]]:gr16alloc = ROR_r [[V36]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V35]]:gr16alloc = ROR_r [[V34]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V43]]:gr16alloc = DEC_r [[V42]], implicit-def $psw
; MIRE-NEXT:  BRCC_r 402, [[V43]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V44:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V41]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V45:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V39]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V46:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V37]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V47:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V35]], %bb.[[LOOP]]
; MIRE-NEXT:  [[V48:%[0-9]+]]:gr16alloc = XOR_rr [[V31]], killed [[V44]], implicit-def dead $psw
; MIRE-NEXT:  [[V49:%[0-9]+]]:gr16alloc = XOR_rr [[V29]], killed [[V45]], implicit-def dead $psw
; MIRE-NEXT:  [[V50:%[0-9]+]]:gr16alloc = XOR_rr [[V26]], killed [[V46]], implicit-def dead $psw
; MIRE-NEXT:  [[V51:%[0-9]+]]:gr16alloc = XOR_rr [[V22]], killed [[V47]], implicit-def dead $psw
; MIRE-NEXT:  [[V52:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  [[V53:%[0-9]+]]:gr16alloc = ADD_rr [[V51]], [[V32]], implicit-def $psw
; MIRE-NEXT:  [[V54:%[0-9]+]]:gr16alloc = ADC_r [[V50]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V55:%[0-9]+]]:gr16alloc = ADC_r [[V49]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V56:%[0-9]+]]:gr16alloc = ADC_r [[V48]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V57:%[0-9]+]]:gr16alloc = ADD_rr [[V54]], [[V52]], implicit-def $psw
; MIRE-NEXT:  [[V58:%[0-9]+]]:gr16alloc = ADC_r [[V55]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V59:%[0-9]+]]:gr16alloc = ADC_r [[V56]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V60:%[0-9]+]]:gr16alloc = ADD_rr [[V58]], [[V52]], implicit-def $psw
; MIRE-NEXT:  [[V61:%[0-9]+]]:gr16alloc = ADC_r [[V59]], implicit-def $psw, implicit $psw
; MIRE-NEXT:  [[V62:%[0-9]+]]:gr16alloc = ADD_rr [[V61]], [[V52]], implicit-def $psw
; MIRE-NEXT:  $r0 = COPY [[V53]]
; MIRE-NEXT:  $r1 = COPY [[V57]]
; MIRE-NEXT:  $r2 = COPY [[V60]]
; MIRE-NEXT:  $r3 = COPY [[V62]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1, implicit $r2, implicit $r3


define i32 @shl64_c17_trunc32(i64 %x) nounwind {
  %s = shl i64 %x, 17
  %r = trunc i64 %s to i32
  ret i32 %r
}
; CHECK-LABEL: shl64_c17_trunc32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov 2(SP), R1
; CHECK-NEXT:       ; implicit-def: $r0
; CHECK-NEXT:       ; implicit-def: $r0
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: shl64_c17_trunc32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov 2(SP), R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl64_c17_trunc32>:
; OBJ: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: shl64_c17_trunc32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov 2(SP), R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl64_c17_trunc32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov 10(SP), R0
; EIS0-NEXT:    mov 6(SP), R0
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    mov 2(SP), R1
; EIS0-NEXT:       ; implicit-def: $r0
; EIS0-NEXT:       ; implicit-def: $r0
; EIS0-NEXT:    asl R1
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <shl64_c17_trunc32>:
; OBJE: 80 1d 08 00  mov 10(SP), R0
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJE-NEXT: c1 0c        asl R1
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl64_c17_trunc32
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  $r1 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

; MIRE-LABEL: name: shl64_c17_trunc32
; MIRE:      bb.{{[0-9]+}}{{.*}}:
; MIRE-NEXT:  [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIRE-NEXT:  [[V1:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIRE-NEXT:  [[V2:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIRE-NEXT:  [[V3:%[0-9]+]]:gr16alloc = IMPLICIT_DEF
; MIRE-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ASL_r [[V0]], implicit-def $psw
; MIRE-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIRE-NEXT:  $r0 = COPY [[V5]]
; MIRE-NEXT:  $r1 = COPY [[V4]]
; MIRE-NEXT:  RET implicit $r0, implicit $r1


define i32 @srl64_c40_trunc32(i64 %x) nounwind {
  %s = lshr i64 %x, 40
  %r = trunc i64 %s to i32
  ret i32 %r
}
; CHECK-LABEL: srl64_c40_trunc32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB50_1:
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
; CHECK-NEXT:    bne .LBB50_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC

; OPT-LABEL: srl64_c40_trunc32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mov #10, R2
; OPT-NEXT: .LBB50_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R2, .LBB50_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl64_c40_trunc32>:
; OBJ: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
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
; OBJ-NEXT: e9 02        bne {{[0-7]+}} <srl64_c40_trunc32+0x26>
; OBJ-NEXT: 81 1d 00 00  mov 0(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: srl64_c40_trunc32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 14(SP), R2
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    ashc #-10, R2
; EIS-NEXT:    bic #177400, R2
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl64_c40_trunc32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov 14(SP), R2
; EIS0-NEXT:    mov 12(SP), R0
; EIS0-NEXT:    mov 10(SP), R1
; EIS0-NEXT:    mov 6(SP), R1
; EIS0-NEXT:       ; kill: def $r2 killed $r2 def $r2_r3
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    ashc #-10, R2
; EIS0-NEXT:    mov R3, R0
; EIS0-NEXT:    mov R2, R1
; EIS0-NEXT:    bic #177400, R1
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <srl64_c40_trunc32>:
; OBJE: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 82 1d 0c 00  mov 14(SP), R2
; OBJE-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJE-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJE-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 97 76 f8 ff  ashc #177770, R2
; OBJE-NEXT: c0 10        mov R3, R0
; OBJE-NEXT: 81 10        mov R2, R1
; OBJE-NEXT: c1 45 00 ff  bic #177400, R1
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl64_c40_trunc32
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

; MIRE-LABEL: name: srl64_c40_trunc32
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

