; ЭТАП E2.6 (PDP11-STATE.md §4): СТЕКОВЫЕ АРГУМЕНТЫ И ВОЗВРАТЫ — всё,
; что не первый аргумент-слово, идёт в стек словами по 2 байта от младшего
; адреса к старшему (порядок C, §0 п.12): на входе 2(SP), 4(SP), 6(SP)…
; (под адресом возврата, положенным JSR PC,f). Вызывающий: область
; исходящих аргументов резервируется в прологе (Фаза 1 §7.3,
; hasReservedCallFrame), записи «MOV x,N(SP)»; стек чистит ВЫЗЫВАЮЩИЙ
; («sub #n,SP» в прологе, «add #n,SP» в эпилоге; n = 2 — «tst -(SP)» /
; «tst (SP)+»). Расщеплённые i32/i64 — little-endian (§0 п.3): младшее
; слово по младшему адресу.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым
; объектом (одно имя файла — одинаковые заголовки objdump).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

%struct.S = type { i16, i16 }
@g = global i16 0
@h = global i16 0

; Четыре аргумента: a → R0, b/c/d → входные 2/4/6(SP). При -O0 fastRA
; держит b,c,d в callee-saved R1..R3 (три PUSH, StackSize = 6), смещения
; от ТЕКУЩЕГО SP — 6 + 2 + {2,4,6} = {14,12,10}₈. Регистры раздаются в
; обратном порядке (R1 ← d), сумма — от старшего.
; CHECK-LABEL: many:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov R3, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: .cfi_offset R3, -6
; CHECK-NEXT: mov 14(SP), R1
; CHECK-NEXT: mov 12(SP), R2
; CHECK-NEXT: mov 10(SP), R3
; CHECK-NEXT: add R3, R0
; CHECK-NEXT: add R2, R0
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov (SP)+, R3
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: .cfi_restore R3
; CHECK-NEXT: rts PC
define i16 @many(i16 %a, i16 %b, i16 %c, i16 %d) {
  %s1 = add i16 %a, %b
  %s2 = add i16 %s1, %c
  %s3 = add i16 %s2, %d
  ret i16 %s3
}

; То же с FP (frame-pointer=all, §7.3): входные аргументы адресуются от R5 —
; FP указывает на слот сохранённого R5, адрес возврата — 2(R5), первый
; стековый аргумент — 4(R5).
; CHECK-LABEL: many_fp:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R5, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: .cfi_offset R5, -2
; CHECK-NEXT: mov SP, R5
; CHECK-NEXT: .cfi_def_cfa_register R5
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_offset R1, -4
; CHECK-NEXT: .cfi_offset R2, -6
; CHECK-NEXT: mov 6(R5), R1
; CHECK-NEXT: mov 4(R5), R2
; CHECK-NEXT: add R2, R0
; CHECK-NEXT: add R1, R0
define i16 @many_fp(i16 %a, i16 %b, i16 %c) "frame-pointer"="all" {
  %s1 = add i16 %a, %b
  %s2 = add i16 %s1, %c
  ret i16 %s2
}

; Вызов с тремя стековыми аргументами: в прологе «sub #6,SP» (область
; исходящих), записи «mov #imm,N(R)» (R — копия SP), константа в регистр
; R0 — последней (перед jsr). Стек чистит вызывающий: «add #6,SP».
; CHECK-LABEL: call_many:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: sub #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov #4, 4(R0)
; CHECK-NEXT: mov #3, 2(R0)
; CHECK-NEXT: mov #2, @R0
; CHECK-NEXT: mov #1, R0
; CHECK-NEXT: jsr PC, many
; CHECK-NEXT: add #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
define i16 @call_many() {
  %r = call i16 @many(i16 1, i16 2, i16 3, i16 4)
  ret i16 %r
}

; Один стековый аргумент: выделение/освобождение 2 байт — короткими
; «tst -(SP)» / «tst (SP)+» (2 байта вместо 4 у sub/add #2).
; CHECK-LABEL: call_two:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov #11, @R0
; CHECK-NEXT: mov #5, R0
; CHECK-NEXT: jsr PC, two
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
declare i16 @two(i16, i16)
define i16 @call_two() {
  %r = call i16 @two(i16 5, i16 9)
  ret i16 %r
}

; vararg: ВСЕ аргументы, включая первый, — в стеке (CCIfNotVarArg, §7.7).
; CHECK-LABEL: va:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov 2(SP), R0
; CHECK-NEXT: rts PC
define i16 @va(i16 %n, ...) {
  ret i16 %n
}
; CHECK-LABEL: call_va:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: sub #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov #7, 4(R0)
; CHECK-NEXT: mov #6, 2(R0)
; CHECK-NEXT: mov #5, @R0
; CHECK-NEXT: jsr PC, va
; CHECK-NEXT: add #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
define i16 @call_va() {
  %r = call i16 (i16, ...) @va(i16 5, i16 6, i16 7)
  ret i16 %r
}

; Вызов с расщеплённым i32: два слова в стек (младшее — по младшему адресу),
; регистр R0 не занимается; результат — R0 (мл.), R1 (ст.).
; CHECK-LABEL: call_id32:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: sub #4, SP
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov #0, 2(R0)
; CHECK-NEXT: mov #11, @R0
; CHECK-NEXT: jsr PC, id32
; CHECK-NEXT: add #4, SP
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
declare i32 @id32(i32)
define i32 @call_id32() {
  %r = call i32 @id32(i32 9)
  ret i32 %r
}

; byval (§7.2 CCPassByVal<2,2>): вызывающий копирует агрегат в область
; исходящих (слово за словом), вызываемый видит адрес копии в своём кадре
; (входные 4(SP), 6(SP) при сохранённом R1).
; CHECK-LABEL: byval:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov 4(SP), R0
; CHECK-NEXT: mov 6(SP), R1
; CHECK-NEXT: add R1, R0
define i16 @byval(ptr byval(%struct.S) %p) {
  %q = getelementptr inbounds %struct.S, ptr %p, i16 0, i32 1
  %x = load i16, ptr %p
  %y = load i16, ptr %q
  %s = add i16 %x, %y
  ret i16 %s
}
; CHECK-LABEL: call_byval:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: sub #10, SP
; CHECK-NEXT: .cfi_def_cfa_offset 14
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov #13, 4(SP)
; CHECK-NEXT: mov #26, 6(SP)
; CHECK-NEXT: mov 6(SP), R1
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov R1, 2(R0)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: mov R1, @R0
; CHECK-NEXT: jsr PC, byval
; CHECK-NEXT: add #10, SP
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define i16 @call_byval() {
  %s = alloca %struct.S
  store i16 11, ptr %s
  %t = getelementptr inbounds %struct.S, ptr %s, i16 0, i32 1
  store i16 22, ptr %t
  %r = call i16 @byval(ptr byval(%struct.S) %s)
  ret i16 %r
}

; sret: скрытый указатель — первый аргумент (R0), вызываемый пишет через
; него и возвращает указатель в R0 (канон MSP430).
; CHECK-LABEL: sret:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: mov R0, R1
; CHECK-NEXT: mov R1, R0
; CHECK-NEXT: mov 6(SP), R2
; CHECK-NEXT: mov R2, @R1
; CHECK-NEXT: mov #143, 2(R1)
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: rts PC
define void @sret(ptr sret(%struct.S) %p, i16 %v) {
  %q = getelementptr inbounds %struct.S, ptr %p, i16 0, i32 1
  store i16 %v, ptr %p
  store i16 99, ptr %q
  ret void
}
; CHECK-LABEL: call_sret:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #7, @R1
; CHECK-NEXT: jsr PC, sret
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define void @call_sret(ptr %q) {
  call void @sret(ptr sret(%struct.S) %q, i16 7)
  ret void
}

; Байты (round-trip, §1.3/§6.2): mov R1,-(SP) = 66 10 (PUSH: MOV, режим 40);
; mov (SP)+,R1 = 81 15; mov 14(SP),R1 = 81 1d 0c 00 (режим 6: доп. слово —
; ДВОИЧНОЕ смещение 12, печать — восьмеричная 14); jsr PC,f = 00 47 6d 00
; (режим 67: доп. слово — смещение от PC+2, релокация R_PDP11_PC16);
; tst -(SP) = e6 0b; tst (SP)+ = d6 0b; цели objdump — восьмеричные адреса.
; OBJ: <many>:
; OBJ: 66 10         mov R1, -(SP)
; OBJ: 81 1d 0c 00   mov 14(SP), R1
; OBJ: 82 1d 0a 00   mov 12(SP), R2
; OBJ: 83 1d 08 00   mov 10(SP), R3
; OBJ: 83 15         mov (SP)+, R3
; OBJ: 87 00         rts PC
; OBJ: <many_fp>:
; OBJ: 66 11         mov R5, -(SP)
; OBJ: 85 11         mov SP, R5
; OBJ: 41 1d 06 00   mov 6(R5), R1
; OBJ: 85 15         mov (SP)+, R5
; OBJ: <call_many>:
; OBJ: c6 e5 06 00   sub #6, SP
; OBJ: f0 15 04 00 04 00   mov #4, 4(R0)
; OBJ: f7 09 00 00   jsr PC, 132
; OBJ-NEXT: R_PDP11_PC16 many
; OBJ: c6 65 06 00   add #6, SP
; OBJ: <call_two>:
; OBJ: e6 0b         tst -(SP)
; OBJ: c8 15 09 00   mov #11, @R0
; OBJ: R_PDP11_PC16 two
; OBJ: d6 0b         tst (SP)+
; OBJ: <call_id32>:
; OBJ: f0 15 00 00 02 00   mov #0, 2(R0)
; OBJ: R_PDP11_PC16 id32
; OBJ: <call_byval>:
; OBJ: f6 15 0b 00 04 00   mov #13, 4(SP)
; OBJ: 70 10 02 00   mov R1, 2(R0)
; OBJ: R_PDP11_PC16 byval
; OBJ: <sret>:
; OBJ: f1 15 63 00 02 00   mov #143, 2(R1)
; OBJ: <call_sret>:
; OBJ: c9 15 07 00   mov #7, @R1
; OBJ: R_PDP11_PC16 sret
