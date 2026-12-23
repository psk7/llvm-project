; ЭТАП E2.7 (PDP11.md §17 «types: i1.ll, i8.ll» в рамках E2): ПРОМОЦИЯ
; i1/i8 → i16 (рамки E2: «дёшево, включить сразу»).
;
; Значения i1/i8 живут в регистрах как i16; арифметика и сравнения
; выполняются над i16 (для аргументов с signext/zeroext старший байт
; специфицирован атрибутом). Явные преобразования trunc/zext/sext между
; i1/i8 и i16, байтовые load/store, операции and/xor — сделаны на
; E3.2/E3.6 (and-or-xor.ll, sext-zext.ll, byte-ops.ll, i8.ll, i1.ll);
; расширение i1/i8-аргумента БЕЗ атрибута до i16 — тоже (требует and:
; zext = «bic»). Вывод этого теста от этого не изменился.
;
; Стековый i8/i1-аргумент загружается СЛОВОМ из своей локации (слот 2
; байта). DAGCombiner до легализации сужал бы «trunc (load i16)» такого
; аргумента до байтовой загрузки — anyext-сужение запрещено целевым хуком
; PDP11TargetLowering::shouldReduceLoadWidth (E2.7: раньше «Cannot select:
; load (s8)» уже на i8-аргументе, переданном вторым; E3.6 разрешил хуком
; только ТОЧНОЕ сужение — sextload/zextload, sext-zext.ll).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=O0
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=O0
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare void @sink(i8)

; Арифметика i8 — команды i16: второй аргумент (стековый, слово 4(SP)
; до сохранения R1) читается словом.
; CHECK-LABEL: i8add:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; CHECK-LABEL: i8sub:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: sub R1, R0
; CHECK-LABEL: i8or:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: bis R1, R0
define i8 @i8add(i8 %x, i8 %y) nounwind {
  %r = add i8 %x, %y
  ret i8 %r
}

define i8 @i8sub(i8 %x, i8 %y) nounwind {
  %r = sub i8 %x, %y
  ret i8 %r
}

define i8 @i8or(i8 %x, i8 %y) nounwind {
  %a = or i8 %x, %y
  ret i8 %a
}

; Сравнение i8 signext-аргументов — обычное cmp (знаковое условие).
; CHECK-LABEL: i8cmp:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: cmp R0, R1
; CHECK-NEXT: bge .LBB
; CHECK:      mov #1, R0
; CHECK:      mov #0, R0
define i16 @i8cmp(i8 signext %x, i8 signext %y) nounwind {
  %c = icmp slt i8 %x, %y
  %z = zext i1 %c to i16
  ret i16 %z
}

; CHECK-LABEL: i8br:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: cmp R0, R1
; CHECK-NEXT: bne .LBB
define i16 @i8br(i8 zeroext %x, i8 zeroext %y) nounwind {
  %c = icmp eq i8 %x, %y
  br i1 %c, label %t, label %e

t:
  ret i16 1

e:
  ret i16 0
}

; i1: select(c, true, b) = b | (c ? 1 : 0) — ромб с BIS в слиянии.
; CHECK-LABEL: i1sel:
; CHECK:      tst R0
; CHECK-NEXT: bne .LBB
; CHECK:      mov #1, R1
; CHECK:      mov #0, R1
; CHECK:      mov 4(SP), R0
; CHECK-NEXT: bis R1, R0
define i1 @i1sel(i16 %x, i1 zeroext %b) nounwind {
  %c = icmp eq i16 %x, 0
  %r = select i1 %c, i1 true, i1 %b
  ret i1 %r
}

; zext i1-аргумента (zeroext) — само значение.
; CHECK-LABEL: i1z:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: add R1, R0
define i16 @i1z(i1 zeroext %a, i1 zeroext %b) nounwind {
  %z = zext i1 %a to i16
  %q = zext i1 %b to i16
  %s = add i16 %z, %q
  ret i16 %s
}

; CHECK-LABEL: i1br:
; CHECK:      tst R0
; CHECK-NEXT: beq .LBB
; CHECK:      mov 2(SP), R0
define i1 @i1br(i1 zeroext %a, i1 zeroext %b) nounwind {
  br i1 %a, label %t, label %e

t:
  ret i1 %b

e:
  ret i1 false
}

; Усечённый до i8 аргумент вызова передаётся как i16 без усечения.
; CHECK-LABEL: i8arg:
; CHECK:      jsr PC, sink
; CHECK-NEXT: rts PC
define void @i8arg(i16 %x) nounwind {
  %t = trunc i16 %x to i8
  call void @sink(i8 %t)
  ret void
}

; На -O0 то же самое (аргументы читаются там же — это входные слоты кадра).
; O0-LABEL: i8add:
; O0:      mov 4(SP), R1
; O0-NEXT: add R1, R0
; O0-NEXT: mov (SP)+, R1
; O0-NEXT: rts PC
; O0-LABEL: i8cmp:
; O0:      cmp R0, R1
; O0-NEXT: blt .LBB
; O0-LABEL: i8arg:
; O0:      jsr PC, sink
; O0-NEXT: rts PC

; Байты (round-trip): «mov 4(SP),R1» (слово — стековый i8-аргумент) =
; 81 1d 04 00; «add R1,R0» = 40 60.
; OBJ: <i8add>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ: 40 60         add R1, R0
; OBJ: <i8arg>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 sink
