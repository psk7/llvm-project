; ЭТАП E2.7/E3.6 (PDP11-STATE.md §4; PDP11.md §11): LIBCALL'ы ФУНКЦИЙ ПАМЯТИ.
;
; Копия/заполнение больше порога инлайна — вызов memcpy/memmove/memset
; (PDP11SystemLibrary в llvm/include/llvm/IR/RuntimeLibcalls.td; ТЗ §11:
; «обязана иметь libcall», никаких report_fatal_error). План E2 считал,
; что libcalls на E2 нет — это не так: без целевой записи реализации
; общий код получал «реализацию без имени» и падал в LowerCall (E2.7:
; записаны memcpy/memmove/memset; целочисленные, сдвиговые и soft-float
; имена описаны на E3.1 — libcalls.ll).
;
; Соглашение — общее C (§7.2): dst → R0, src → 0(SP), n → 2(SP) у
; вызываемого (записи через копию SP), стек чистит вызывающий («add #4,
; SP»). Порог инлайна — 8 загрузок-слов (16 байт): меньше — пары mov,
; llvm.memcpy.inline — всегда встраивается. Непостоянный размер — тоже
; libcall (без записи в RuntimeLibcalls.td общий код разворачивал бы
; байтовый цикл — байтовые операции E3.6).
;
; Выравнивание 1 (E3.6): данные не требуют выравнивания
; (allowsMisalignedMemoryAccesses) — доступы i16 с align 1 идут словами:
; копия/заполнение с align 1 — те же пары слов, байтовая пара — только
; для нечётного хвоста; порог инлайна тот же (8 записей).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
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

declare void @llvm.memcpy.p0.p0.i16(ptr, ptr, i16, i1)
declare void @llvm.memmove.p0.p0.i16(ptr, ptr, i16, i1)
declare void @llvm.memset.p0.i16(ptr, i8, i16, i1)
declare void @llvm.memcpy.inline.p0.p0.i16(ptr, ptr, i16, i1)

; memcpy(dst, src, 64): dst уже в R0; копия SP в R1, src → @R1 = 0(SP),
; 64 = 100₈ → 2(R1); вызывающий снимает 4 байта аргументов.
; (Порядок «mov SP,R1»/«mov 12(SP),R2» зависит от оптимизации — DAG.)
; CHECK-LABEL: cpy:
; CHECK-DAG:  mov 12(SP), R2
; CHECK-DAG:  mov SP, R1
; CHECK:      mov R2, @R1
; CHECK-NEXT: mov #100, 2(R1)
; CHECK-NEXT: jsr PC, memcpy
; CHECK-NEXT: add #4, SP
define void @cpy(ptr align 2 %d, ptr align 2 %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 64, i1 false)
  ret void
}

; memset(dst, 5, 64): значение — второй аргумент (0(SP)), размер — 2(SP).
; CHECK-LABEL: set:
; CHECK:      mov #100, 2(R1)
; CHECK-NEXT: mov #5, @R1
; CHECK-NEXT: jsr PC, memset
; CHECK-NEXT: add #4, SP
define void @set(ptr align 2 %d) nounwind {
  call void @llvm.memset.p0.i16(ptr align 2 %d, i8 5, i16 64, i1 false)
  ret void
}

; Обнуление — тот же memset (bzero в целевой библиотеке не описан).
; CHECK-LABEL: zero:
; CHECK:      mov #100, 2(R1)
; CHECK-NEXT: mov #0, @R1
; CHECK-NEXT: jsr PC, memset
; CHECK-NEXT: add #4, SP
define void @zero(ptr align 2 %d) nounwind {
  call void @llvm.memset.p0.i16(ptr align 2 %d, i8 0, i16 64, i1 false)
  ret void
}

; CHECK-LABEL: mov:
; CHECK:      mov #100, 2(R1)
; CHECK-NEXT: jsr PC, memmove
; CHECK-NEXT: add #4, SP
define void @mov(ptr align 2 %d, ptr align 2 %s) nounwind {
  call void @llvm.memmove.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 64, i1 false)
  ret void
}

; Непостоянный размер: libcall, а не байтовый цикл (n — 2(R1)).
; CHECK-LABEL: cpyv:
; CHECK:      jsr PC, memcpy
; CHECK-NEXT: add #4, SP
define void @cpyv(ptr align 2 %d, ptr align 2 %s, i16 %n) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 %n, i1 false)
  ret void
}

; CHECK-LABEL: setv:
; CHECK:      jsr PC, memset
; CHECK-NEXT: add #4, SP
define void @setv(ptr align 2 %d, i8 %v, i16 %n) nounwind {
  call void @llvm.memset.p0.i16(ptr align 2 %d, i8 %v, i16 %n, i1 false)
  ret void
}

; Ниже порога — пары «mov N(R1),R2; mov R2,N(R0)» без вызова.
; CHECK-LABEL: small:
; CHECK:      mov @R1, R1
; CHECK-NEXT: mov R1, @R0
; CHECK-NOT:  jsr PC, {{mem|cpy|set}}
define void @small(ptr align 2 %d, ptr align 2 %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 8, i1 false)
  ret void
}

; llvm.memcpy.inline (32 байта) — всегда встраивается: 16 пар mov (последняя
; пара — через R1: «mov @R1,R1; mov R1,@R0»).
; CHECK-LABEL: forced:
; CHECK-COUNT-30: {{[0-7]+\([R][01]\)}}
; CHECK:      mov @R1, R1
; CHECK-NEXT: mov R1, @R0
; CHECK-NOT:  jsr PC, {{mem|cpy|set}}
define void @forced(ptr align 2 %d, ptr align 2 %s) nounwind {
  call void @llvm.memcpy.inline.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 32, i1 false)
  ret void
}

; Большой постоянный размер 1000 = 1750₈ — тоже libcall (в IR не разворачивается
; в цикл: реализация memcpy для цели описана).
; CHECK-LABEL: big:
; CHECK:      mov #1750, 2(R1)
; CHECK-NEXT: jsr PC, memcpy
define void @big(ptr align 2 %d, ptr align 2 %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 2 %d, ptr align 2 %s, i16 1000, i1 false)
  ret void
}

; Выравнивание 1 (E3.6): данные не требуют выравнивания
; (allowsMisalignedMemoryAccesses) — те же слова-пары, байтовая пара —
; только для нечётного хвоста; порог инлайна тот же (8 записей).
; CHECK-LABEL: cpy1:
; CHECK:      mov 2(R1), R2
; CHECK-NEXT: mov R2, 2(R0)
; CHECK-NEXT: mov @R1, R1
; CHECK-NEXT: mov R1, @R0
; CHECK-NOT:  jsr PC, {{mem|cpy|set}}
define void @cpy1(ptr align 1 %d, ptr align 1 %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %d, ptr align 1 %s, i16 4, i1 false)
  ret void
}

; 5 байт = 2 слова + 1 байт (пары идут с конца).
; CHECK-LABEL: cpy1o:
; CHECK:      movb 4(R1), R2
; CHECK-NEXT: movb R2, 4(R0)
; CHECK-NEXT: mov 2(R1), R2
; CHECK-NEXT: mov R2, 2(R0)
; CHECK-NEXT: mov @R1, R1
; CHECK-NEXT: mov R1, @R0
; CHECK-NOT:  jsr PC, {{mem|cpy|set}}
define void @cpy1o(ptr align 1 %d, ptr align 1 %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %d, ptr align 1 %s, i16 5, i1 false)
  ret void
}

; 3 байта = слово + байт.
; CHECK-LABEL: set1:
; CHECK:      movb #0, 2(R0)
; CHECK-NEXT: mov #0, @R0
; CHECK-NOT:  jsr PC, {{mem|cpy|set}}
define void @set1(ptr align 1 %d) nounwind {
  call void @llvm.memset.p0.i16(ptr align 1 %d, i8 0, i16 3, i1 false)
  ret void
}

; Байты (round-trip): «jsr PC, memcpy/memset/memmove» = f7 09 00 00
; (режим 67) с релокацией R_PDP11_PC16 на символ библиотеки.
; OBJ: <cpy>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 memcpy
; OBJ: <set>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 memset
; OBJ: <mov>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 memmove
; Байтовый хвост нечётного размера (E3.6): «movb 4(R1), R2» = 42 9c 04 00,
; «movb R2, 4(R0)» = b0 90 04 00; «movb #0, 2(R0)» = f0 95 00 00 02 00.
; OBJ: <cpy1o>:
; OBJ: 42 9c 04 00   movb 4(R1), R2
; OBJ-NEXT: b0 90 04 00   movb R2, 4(R0)
; OBJ: <set1>:
; OBJ: f0 95 00 00 02 00     movb #0, 2(R0)
; OBJ-NEXT: c8 15 00 00   mov #0, @R0
