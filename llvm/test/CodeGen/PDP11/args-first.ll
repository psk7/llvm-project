; ЭТАП E2.6 (PDP11-STATE.md §4): вызовы, возвраты, кадр —
; PDP11CallingConv.td (§7.2 БУКВАЛЬНО) + LowerFormalArguments/LowerCall/
; LowerReturn. Данный файл — ПЕРВЫЙ АРГУМЕНТ: «ValNo == 0 && !isSplit() &&
; !isByVal()» и не vararg → R0 (§0 п.11), иначе стек. Аргумент уже в R0 на
; входе (live-in + виртуальный регистр, MSP430-канон): тело читает его
; прямо из R0 — ни копий, ни кадра.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6): вывод llc -filetype=asm
; собирается НАШИМ ассемблером (диалект MACRO-11: числа восьмеричные, метки
; .L…, .cfi_*), дизассемблер полученного объекта — байты, цели, релокации —
; совпадает с прямым объектом llc (одно имя файла — одинаковые заголовки).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0

; i16: тело работает с R0 напрямую, кадра нет (только rts).
; CHECK-LABEL: use1:
; CHECK:      add #1, R0
; CHECK-NEXT: rts PC
define i16 @use1(i16 %a) {
  %r = add i16 %a, 1
  ret i16 %r
}

; i8 signext: продвигается к i16 (CCPromoteToType) — знак уже расширен
; по ABI, в теле ничего не стоит (AssertSext + promote к i16).
; CHECK-LABEL: use8:
; CHECK:      mov R0, @#g
; CHECK-NEXT: rts PC
define void @use8(i8 signext %c) {
  %x = sext i8 %c to i16
  store i16 %x, ptr @g
  ret void
}

; i8 zeroext: то же для нулевого расширения (0/1/… в младшем байте).
; CHECK-LABEL: use8z:
; CHECK:      rts PC
define i16 @use8z(i8 zeroext %c) {
  %x = zext i8 %c to i16
  ret i16 %x
}

; указатель — тот же i16 (§7.1: p:16).
; CHECK-LABEL: usep:
; CHECK:      mov @R0, R0
; CHECK-NEXT: rts PC
define i16 @usep(ptr %p) {
  %v = load i16, ptr %p
  ret i16 %v
}

; i1: в регистре 0/1 (§7.6), тест бита без материализации.
; CHECK-LABEL: useb:
; CHECK:      bit #1, R0
; CHECK-NEXT: beq .LBB
; CHECK:      br .LBB
; CHECK:      mov #3, R0
; CHECK:      rts PC
; CHECK:      mov #4, R0
; CHECK:      rts PC
define i16 @useb(i1 %b) {
entry:
  br i1 %b, label %t, label %f
t:
  ret i16 3
f:
  ret i16 4
}

; vararg: первый аргумент — ТОЖЕ в стеке (CCIfNotVarArg, §7.7): 2(SP).
; CHECK-LABEL: usev:
; CHECK:      mov 2(SP), R0
; CHECK-NEXT: add #1, R0
; CHECK-NEXT: rts PC
define i16 @usev(i16 %a, ...) {
  %r = add i16 %a, 1
  ret i16 %r
}

; i32 (расщеплённый, ValNo == 0 + isSplit): ни одна часть не попадает в
; R0 — оба слова из стека (младшее по младшему адресу, §7.2); возврат —
; R0 (мл.), R1 (ст.). Сквозная передача i32 НЕ требует арифметики i32
; (E3): только слова.
; CHECK-LABEL: id32:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: mov 2(SP), R0
; CHECK-NEXT: rts PC
define i32 @id32(i32 %x) {
  ret i32 %x
}

; i64: четыре слова стека → R0..R3 (§0 п.13).
; CHECK-LABEL: id64:
; CHECK:      mov 10(SP), R3
; CHECK-NEXT: mov 6(SP), R2
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: mov 2(SP), R0
; CHECK-NEXT: rts PC
define i64 @id64(i64 %x) {
  ret i64 %x
}

; Восьмеричные смещения (§6.4): 10₈ = 8 байт. Байты: mov 4(SP),R1 =
; 81 1d 04 00 (режим 6, база SP, доп. слово 4); цели/релокации objdump —
; восьмеричные адреса.
; OBJ: <use1>:
; OBJ: c0 65 01 00   add #1, R0
; OBJ: <id32>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ: 80 1d 02 00   mov 2(SP), R0
; OBJ: <id64>:
; OBJ: 83 1d 08 00   mov 10(SP), R3
; OBJ: 82 1d 06 00   mov 6(SP), R2
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ: 80 1d 02 00   mov 2(SP), R0
