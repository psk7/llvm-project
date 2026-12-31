; Шаг E3.1 (PDP11-STATE.md §4; PDP11.md §11): LIBCALL'ы ДЛЯ ОПЕРАЦИЙ БЕЗ
; ИНСТРУКЦИЙ — имена описывает PDP11SystemLibrary
; (llvm/include/llvm/IR/RuntimeLibcalls.td: libgcc-имена i16/i32/i64,
; soft-float f32/f64, память), здесь — все ISD-операции на всех типах.
; Шаг E3.4 (тот же §4): ветвление по сравнению float — fcmpbr32/fcmpbr64.
; Шаг E3.5 (тот же §4): ЗНАЧЕНИЕ сравнения float (zext fcmp) — fcmpval32/
; fcmpval64: та же свёртка «результат libcall'а vs 0», ромб значений.
; Шаг E3.12 (тот же §4; PDP11.md §8.2): сдвиги i32/i64 — команды (циклы SOB
; с телом из цепочки слов); имена их libcalls — в режиме без циклов.
;
; Механика (журнал §20):
;   * mul i16 — действие LibCall без +mul (при +mul — команда MUL, E3.7);
;     div/rem i16 — действие LibCall (генерик сам строит вызовы; sdiv/srem
;     при +eis — команда DIV, E3.9: div-eis.ll; здесь — CPU по умолчанию);
;     i32/i64 mul/div/rem — генерик по Expand-типу;
;   * сдвиги — команды (Custom): i16 — E3.10/E3.11 (константа — таблица §8.1,
;     переменная величина и класс цикла — цикл SOB / команды EIS); i32/i64 —
;     E3.12 (пересылка слов материалом DAG + цепочка, цикл SOB с телом из
;     цепочки, при +eis для i32 — «ashc» над парой), кроме сдвига на
;     константу, кратную ширине слова — тот генерик раскладывает пересылками
;     слов (так SelectionDAG извлекает слова i32/i64); сдвиг переменной
;     величины — цикл SOB (проверка нуля + sob; без слияния на -O0 — «dec;
;     tst; bne»), поэтому имена __ashlhi3/__ashrhi3/__lshrhi3 (i16) и
;     __ashlsi3/__ashrsi3/__lshrsi3, __ashldi3/__ashrdi3/__lshrdi3 (i32/i64,
;     с E3.12) закреплены здесь в режиме без циклов (опция
;     -pdp11-shift-loops=false, префиксы NOLOOP/NLOOPOPT), а CHECK/OPT —
;     цикл без вызова;
;   * подсчёт битов: ctpop/ctlz — __popcountsi2/__popcountdi2, __clzsi2/
;     __clzdi2 (результат int, старшие слова нулевые); cttz — по словам
;     через ctpop((x − 1) & ~x): «add #-1; bic» + __popcountsi2;
;   * sdivrem/udivrem i16 — sdiv + srem (два вызова);
;   * soft-float — генерик (SoftenFloat): арифметика, сравнения, load/
;     store, аргументы и результаты — словами, без целевого кода; исключение
;     добавлено на E3.4 — ВЕТВЛЕНИЕ по fcmp (fcmpbr32/fcmpbr64): смягчение
;     сравнения встроено в цепочку ветви целевым лоуэрингом BRCOND (вызов
;     libcall'а один), условие — свёртка «результат vs 0» шага E3.4.
;     E3.5 — ЗНАЧЕНИЕ fcmp (zext → 0/1): материализация 0/1 через ту же свёртку
;     против нуля (fcmpval32/fcmpval64), ромб select i16.
;
; ABI libcalls — общий C (§7.2): первый аргумент ≤ i16 → R0, расщеплённые
; аргументы — стек от младшего слова, снимает вызывающий («add #N, SP»;
; N и все числа ниже — ВОСЬМЕРИЧНЫЕ). Результат — R0 (старшие слова R1…).
; Владельцы имён в runtime — §15.2; команды, которые заменят вызовы:
; MUL i16 — E3.7 (команда «mul src,Rodd» при +mul/+eis: mul-eis.ll,
; cpu-vm1g-mul.ll; здесь — CPU по умолчанию, libcall), SDIV/SREM i16 — E3.9
; (команда «div src,Reven» при +eis: div-eis.ll; udiv/urem — всегда libcall:
; udiv.ll; здесь — CPU по умолчанию, libcall), сдвиги — E3.10–E3.12 (сделано).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: asm-вывод llc собирается НАШИМ ассемблером.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Режим без циклов (E3.11/E3.12): имена сдвиговых libcall'ов i16 (shl16/sra16/
; srl16) и i32/i64 (shl32/sra32/srl32/shl64/sra64/srl64).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NLOOPOPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -pdp11-shift-loops=false -enable-new-pm -o - %s | FileCheck %s --check-prefix=NLOOPOPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -pdp11-shift-loops=false -o - %s | FileCheck %s --check-prefix=NOLOOP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -pdp11-shift-loops=false -enable-new-pm -o - %s | FileCheck %s --check-prefix=NOLOOP

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @llvm.ctpop.i16(i16)
declare i16 @llvm.ctlz.i16(i16, i1 immarg)
declare i16 @llvm.cttz.i16(i16, i1 immarg)
declare i32 @llvm.ctpop.i32(i32)
declare i32 @llvm.ctlz.i32(i32, i1 immarg)
declare i32 @llvm.cttz.i32(i32, i1 immarg)
declare i64 @llvm.ctpop.i64(i64)
declare i64 @llvm.ctlz.i64(i64, i1 immarg)
declare i64 @llvm.cttz.i64(i64, i1 immarg)

@gf = global float 1.500000e+00
@gd = global double 3.000000e+00

; --- mul/div/rem i16: второй аргумент — 0(SP), снимающий tst (SP)+ ---
define i16 @mul16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul16:
; CHECK:      jsr PC, __mulhi3
; CHECK-NEXT: tst (SP)+
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  mul16:
; OPT:        jsr PC, __mulhi3
; OPT-NEXT:   tst (SP)+
; OPT-NOT:    jsr PC,
  %r = mul i16 %a, %b
  ret i16 %r
}
define i16 @sdiv16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: sdiv16:
; CHECK-COUNT-1: jsr PC, __divhi3
; OPT-LABEL:  sdiv16:
; OPT-COUNT-1: jsr PC, __divhi3
  %r = sdiv i16 %a, %b
  ret i16 %r
}
define i16 @srem16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: srem16:
; CHECK-COUNT-1: jsr PC, __modhi3
; OPT-LABEL:  srem16:
; OPT-COUNT-1: jsr PC, __modhi3
  %r = srem i16 %a, %b
  ret i16 %r
}
define i16 @udiv16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: udiv16:
; CHECK-COUNT-1: jsr PC, __udivhi3
; OPT-LABEL:  udiv16:
; OPT-COUNT-1: jsr PC, __udivhi3
  %r = udiv i16 %a, %b
  ret i16 %r
}
define i16 @urem16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: urem16:
; CHECK-COUNT-1: jsr PC, __umodhi3
; OPT-LABEL:  urem16:
; OPT-COUNT-1: jsr PC, __umodhi3
  %r = urem i16 %a, %b
  ret i16 %r
}

; div и rem от одной пары операндов: DAGCombiner объединяет их в sdivrem
; (udivrem) — узел раскрывается в те же два вызова.
define i16 @sdivrem16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: sdivrem16:
; CHECK:      jsr PC, __modhi3
; CHECK:      jsr PC, __divhi3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  sdivrem16:
; OPT:        jsr PC, __modhi3
; OPT:        jsr PC, __divhi3
; OPT-NOT:    jsr PC,
  %q = sdiv i16 %a, %b
  %r = srem i16 %a, %b
  %s = add i16 %q, %r
  ret i16 %s
}
define i16 @udivrem16(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: udivrem16:
; CHECK:      jsr PC, __umodhi3
; CHECK:      jsr PC, __udivhi3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  udivrem16:
; OPT:        jsr PC, __umodhi3
; OPT:        jsr PC, __udivhi3
; OPT-NOT:    jsr PC,
  %q = udiv i16 %a, %b
  %r = urem i16 %a, %b
  %s = add i16 %q, %r
  ret i16 %s
}

; --- mul/div/rem i32: аргументы — четыре слова, снимает add #10 ---
define i32 @mul32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: mul32:
; CHECK-COUNT-1: jsr PC, __mulsi3
; CHECK:      add #10, SP
; OPT-LABEL:  mul32:
; OPT-COUNT-1: jsr PC, __mulsi3
; OPT:        add #10, SP
  %r = mul i32 %a, %b
  ret i32 %r
}
define i32 @sdiv32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: sdiv32:
; CHECK-COUNT-1: jsr PC, __divsi3
; OPT-LABEL:  sdiv32:
; OPT-COUNT-1: jsr PC, __divsi3
  %r = sdiv i32 %a, %b
  ret i32 %r
}
define i32 @srem32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: srem32:
; CHECK-COUNT-1: jsr PC, __modsi3
; OPT-LABEL:  srem32:
; OPT-COUNT-1: jsr PC, __modsi3
  %r = srem i32 %a, %b
  ret i32 %r
}
define i32 @udiv32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: udiv32:
; CHECK-COUNT-1: jsr PC, __udivsi3
; OPT-LABEL:  udiv32:
; OPT-COUNT-1: jsr PC, __udivsi3
  %r = udiv i32 %a, %b
  ret i32 %r
}
define i32 @urem32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: urem32:
; CHECK-COUNT-1: jsr PC, __umodsi3
; OPT-LABEL:  urem32:
; OPT-COUNT-1: jsr PC, __umodsi3
  %r = urem i32 %a, %b
  ret i32 %r
}

; --- mul/div/rem i64 ---
define i64 @mul64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: mul64:
; CHECK-COUNT-1: jsr PC, __muldi3
; OPT-LABEL:  mul64:
; OPT-COUNT-1: jsr PC, __muldi3
  %r = mul i64 %a, %b
  ret i64 %r
}
define i64 @sdiv64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: sdiv64:
; CHECK-COUNT-1: jsr PC, __divdi3
; OPT-LABEL:  sdiv64:
; OPT-COUNT-1: jsr PC, __divdi3
  %r = sdiv i64 %a, %b
  ret i64 %r
}
define i64 @srem64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: srem64:
; CHECK-COUNT-1: jsr PC, __moddi3
; OPT-LABEL:  srem64:
; OPT-COUNT-1: jsr PC, __moddi3
  %r = srem i64 %a, %b
  ret i64 %r
}
define i64 @udiv64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: udiv64:
; CHECK-COUNT-1: jsr PC, __udivdi3
; OPT-LABEL:  udiv64:
; OPT-COUNT-1: jsr PC, __udivdi3
  %r = udiv i64 %a, %b
  ret i64 %r
}
define i64 @urem64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: urem64:
; CHECK-COUNT-1: jsr PC, __umoddi3
; OPT-LABEL:  urem64:
; OPT-COUNT-1: jsr PC, __umoddi3
  %r = urem i64 %a, %b
  ret i64 %r
}

; --- сдвиги i16: переменный счётчик ---
; С E3.11 (§8.1) — цикл SOB: без вызова (CHECK/OPT); сами имена закреплены в
; режиме без циклов (NOLOOP -O2, NLOOPOPT -O0; опция llc
; -pdp11-shift-loops=false). На -O0 слияния «dec; tst; bne» в sob нет
; (быстрый аллокатор без
; коалесцера), поэтому CHECK ищет dec/bne, OPT — sob.
define i16 @shl16(i16 %a, i16 %n) nounwind {
; CHECK-LABEL: shl16:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  shl16:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asl R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: shl16:
; NLOOPOPT-COUNT-1: jsr PC, __ashlhi3
; NOLOOP-LABEL:  shl16:
; NOLOOP-COUNT-1: jsr PC, __ashlhi3
  %r = shl i16 %a, %n
  ret i16 %r
}
define i16 @sra16(i16 %a, i16 %n) nounwind {
; CHECK-LABEL: sra16:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  sra16:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asr R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: sra16:
; NLOOPOPT-COUNT-1: jsr PC, __ashrhi3
; NOLOOP-LABEL:  sra16:
; NOLOOP-COUNT-1: jsr PC, __ashrhi3
  %r = ashr i16 %a, %n
  ret i16 %r
}
define i16 @srl16(i16 %a, i16 %n) nounwind {
; CHECK-LABEL: srl16:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  srl16:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        clc
; OPT-NEXT:   ror R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: srl16:
; NLOOPOPT-COUNT-1: jsr PC, __lshrhi3
; NOLOOP-LABEL:  srl16:
; NOLOOP-COUNT-1: jsr PC, __lshrhi3
  %r = lshr i16 %a, %n
  ret i16 %r
}

; --- сдвиги i32/i64 (E3.12, §8.2): переменная величина — цикл SOB с телом из
; цепочки слов (проверка нуля + sob; на -O0 без слияния «dec; tst; bne» и
; копии аллокатора внутри тела); имена __ashlsi3/__ashrsi3/__lshrsi3,
; __ashldi3/__ashrdi3/__lshrdi3 закреплены в режиме без циклов (опция
; -pdp11-shift-loops=false, префиксы NOLOOP/NLOOPOPT), CHECK/OPT — цикл без
; вызова. Точные тела всех форм — shift32-sob.ll / shift64-sob.ll.
define i32 @shl32(i32 %a, i16 %n) nounwind {
; CHECK-LABEL: shl32:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  shl32:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asl R
; OPT-NEXT:   rol R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: shl32:
; NLOOPOPT-COUNT-1: jsr PC, __ashlsi3
; NOLOOP-LABEL:  shl32:
; NOLOOP-COUNT-1: jsr PC, __ashlsi3
  %x = zext i16 %n to i32
  %r = shl i32 %a, %x
  ret i32 %r
}
define i32 @sra32(i32 %a, i16 %n) nounwind {
; CHECK-LABEL: sra32:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  sra32:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asr R
; OPT-NEXT:   ror R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: sra32:
; NLOOPOPT-COUNT-1: jsr PC, __ashrsi3
; NOLOOP-LABEL:  sra32:
; NOLOOP-COUNT-1: jsr PC, __ashrsi3
  %x = zext i16 %n to i32
  %r = ashr i32 %a, %x
  ret i32 %r
}
define i32 @srl32(i32 %a, i16 %n) nounwind {
; CHECK-LABEL: srl32:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  srl32:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        clc
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: srl32:
; NLOOPOPT-COUNT-1: jsr PC, __lshrsi3
; NOLOOP-LABEL:  srl32:
; NOLOOP-COUNT-1: jsr PC, __lshrsi3
  %x = zext i16 %n to i32
  %r = lshr i32 %a, %x
  ret i32 %r
}

; --- сдвиги i64: то же, тело из четырёх звеньев ---
define i64 @shl64(i64 %a, i16 %n) nounwind {
; CHECK-LABEL: shl64:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  shl64:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asl R
; OPT-NEXT:   rol R
; OPT-NEXT:   rol R
; OPT-NEXT:   rol R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: shl64:
; NLOOPOPT-COUNT-1: jsr PC, __ashldi3
; NOLOOP-LABEL:  shl64:
; NOLOOP-COUNT-1: jsr PC, __ashldi3
  %x = zext i16 %n to i64
  %r = shl i64 %a, %x
  ret i64 %r
}
define i64 @sra64(i64 %a, i16 %n) nounwind {
; CHECK-LABEL: sra64:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  sra64:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        asr R
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: sra64:
; NLOOPOPT-COUNT-1: jsr PC, __ashrdi3
; NOLOOP-LABEL:  sra64:
; NOLOOP-COUNT-1: jsr PC, __ashrdi3
  %x = zext i16 %n to i64
  %r = ashr i64 %a, %x
  ret i64 %r
}
define i64 @srl64(i64 %a, i16 %n) nounwind {
; CHECK-LABEL: srl64:
; CHECK-NOT:  jsr PC,
; CHECK:      dec R
; CHECK:      tst R
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  srl64:
; OPT-NOT:    jsr PC,
; OPT:        tst R
; OPT-NEXT:   beq .LBB
; OPT:        clc
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   ror R
; OPT-NEXT:   sob R{{[0-5]}}, .LBB
; OPT-NOT:    jsr PC,
; NLOOPOPT-LABEL: srl64:
; NLOOPOPT-COUNT-1: jsr PC, __lshrdi3
; NOLOOP-LABEL:  srl64:
; NOLOOP-COUNT-1: jsr PC, __lshrdi3
  %x = zext i16 %n to i64
  %r = lshr i64 %a, %x
  ret i64 %r
}

; --- подсчёт битов i16: аргумент libcall'а 32-битный — {x, 0} ---
define i16 @ctpop16(i16 %a) nounwind {
; CHECK-LABEL: ctpop16:
; CHECK:      mov #0, 2(R{{[0-7]}})
; CHECK-NEXT: jsr PC, __popcountsi2
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctpop16:
; OPT:        mov #0, 2(R{{[0-7]}})
; OPT-NEXT:   jsr PC, __popcountsi2
; OPT-NOT:    jsr PC,
  %r = call i16 @llvm.ctpop.i16(i16 %a)
  ret i16 %r
}

; ctlz16(x) = ctlz32(zext x) − 16 (20 в восьмеричном).
define i16 @ctlz16(i16 %a) nounwind {
; CHECK-LABEL: ctlz16:
; CHECK:      jsr PC, __clzsi2
; CHECK-NEXT: add #-20, R0
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctlz16:
; OPT:        jsr PC, __clzsi2
; OPT-NEXT:   add #-20, R0
; OPT-NOT:    jsr PC,
  %r = call i16 @llvm.ctlz.i16(i16 %a, i1 false)
  ret i16 %r
}

; cttz16(x) = ctpop((x − 1) & ~x): BIC (andnot) + __popcountsi2.
define i16 @cttz16(i16 %a) nounwind {
; CHECK-LABEL: cttz16:
; CHECK:      add #-1, R{{[0-7]}}
; CHECK-NEXT: bic R{{[0-7]}}, R{{[0-7]}}
; CHECK:      jsr PC, __popcountsi2
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  cttz16:
; OPT:        add #-1, R{{[0-7]}}
; OPT-NEXT:   bic R{{[0-7]}}, R{{[0-7]}}
; OPT:        jsr PC, __popcountsi2
; OPT-NOT:    jsr PC,
  %r = call i16 @llvm.cttz.i16(i16 %a, i1 false)
  ret i16 %r
}

; --- подсчёт битов i32: результат int (i16) в R0, старшее слово — 0 ---
define i32 @ctpop32(i32 %a) nounwind {
; CHECK-LABEL: ctpop32:
; CHECK:      jsr PC, __popcountsi2
; CHECK-NEXT: mov #0, R1
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctpop32:
; OPT:        jsr PC, __popcountsi2
; OPT-NEXT:   mov #0, R1
; OPT-NOT:    jsr PC,
  %r = call i32 @llvm.ctpop.i32(i32 %a)
  ret i32 %r
}
define i32 @ctlz32(i32 %a) nounwind {
; CHECK-LABEL: ctlz32:
; CHECK:      jsr PC, __clzsi2
; CHECK-NEXT: mov #0, R1
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctlz32:
; OPT:        jsr PC, __clzsi2
; OPT-NEXT:   mov #0, R1
; OPT-NOT:    jsr PC,
  %r = call i32 @llvm.ctlz.i32(i32 %a, i1 false)
  ret i32 %r
}

; cttz i32 по словам: cttz(w0), если w0 ≠ 0, иначе cttz(w1) + 16 (20).
define i32 @cttz32(i32 %a) nounwind {
; CHECK-LABEL: cttz32:
; CHECK-COUNT-2: jsr PC, __popcountsi2
; CHECK-COUNT-1: add #20, R{{[0-7]}}
; OPT-LABEL:  cttz32:
; OPT-COUNT-2: jsr PC, __popcountsi2
; OPT-COUNT-1: add #20, R{{[0-7]}}
  %r = call i32 @llvm.cttz.i32(i32 %a, i1 false)
  ret i32 %r
}

; --- подсчёт битов i64 ---
define i64 @ctpop64(i64 %a) nounwind {
; CHECK-LABEL: ctpop64:
; CHECK:      jsr PC, __popcountdi2
; CHECK-NEXT: mov #0, R3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctpop64:
; OPT:        jsr PC, __popcountdi2
; OPT-NEXT:   mov #0, R1
; OPT-NOT:    jsr PC,
  %r = call i64 @llvm.ctpop.i64(i64 %a)
  ret i64 %r
}
define i64 @ctlz64(i64 %a) nounwind {
; CHECK-LABEL: ctlz64:
; CHECK:      jsr PC, __clzdi2
; CHECK-NEXT: mov #0, R3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  ctlz64:
; OPT:        jsr PC, __clzdi2
; OPT-NEXT:   mov #0, R1
; OPT-NOT:    jsr PC,
  %r = call i64 @llvm.ctlz.i64(i64 %a, i1 false)
  ret i64 %r
}

; cttz i64: четыре слова, накопление +16 на уровень (для x = 0 — 64).
define i64 @cttz64(i64 %a) nounwind {
; CHECK-LABEL: cttz64:
; CHECK-COUNT-4: jsr PC, __popcountsi2
; CHECK:      add #20, R{{[0-7]}}
; CHECK-NOT:  jsr PC, __{{mul|div|mod|ash|lshr|clz}}
; OPT-LABEL:  cttz64:
; OPT-COUNT-4: jsr PC, __popcountsi2
; OPT:        add #20, R{{[0-7]}}
; OPT-NOT:    jsr PC, __{{mul|div|mod|ash|lshr|clz}}
  %r = call i64 @llvm.cttz.i64(i64 %a, i1 false)
  ret i64 %r
}

; --- soft-float: арифметика f32 (аргументы — четыре слова: add #10) ---
define float @fadd32(float %a, float %b) nounwind {
; CHECK-LABEL: fadd32:
; CHECK:      jsr PC, __addsf3
; CHECK-NEXT: add #10, SP
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fadd32:
; OPT:        jsr PC, __addsf3
; OPT-NEXT:   add #10, SP
; OPT-NOT:    jsr PC,
  %r = fadd float %a, %b
  ret float %r
}
define float @fsub32(float %a, float %b) nounwind {
; CHECK-LABEL: fsub32:
; CHECK-COUNT-1: jsr PC, __subsf3
; OPT-LABEL:  fsub32:
; OPT-COUNT-1: jsr PC, __subsf3
  %r = fsub float %a, %b
  ret float %r
}
define float @fmul32(float %a, float %b) nounwind {
; CHECK-LABEL: fmul32:
; CHECK-COUNT-1: jsr PC, __mulsf3
; OPT-LABEL:  fmul32:
; OPT-COUNT-1: jsr PC, __mulsf3
  %r = fmul float %a, %b
  ret float %r
}
define float @fdiv32(float %a, float %b) nounwind {
; CHECK-LABEL: fdiv32:
; CHECK-COUNT-1: jsr PC, __divsf3
; OPT-LABEL:  fdiv32:
; OPT-COUNT-1: jsr PC, __divsf3
  %r = fdiv float %a, %b
  ret float %r
}

; --- soft-float: арифметика f64 (восемь слов аргументов; здесь кадр
; функции = область аргументов + слот: add #26, SP = 22 байта) ---
define double @fadd64(double %a, double %b) nounwind {
; CHECK-LABEL: fadd64:
; CHECK-COUNT-1: jsr PC, __adddf3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fadd64:
; OPT-COUNT-1: jsr PC, __adddf3
; OPT-NOT:    jsr PC,
  %r = fadd double %a, %b
  ret double %r
}
define double @fsub64(double %a, double %b) nounwind {
; CHECK-LABEL: fsub64:
; CHECK-COUNT-1: jsr PC, __subdf3
; OPT-LABEL:  fsub64:
; OPT-COUNT-1: jsr PC, __subdf3
  %r = fsub double %a, %b
  ret double %r
}
define double @fmul64(double %a, double %b) nounwind {
; CHECK-LABEL: fmul64:
; CHECK-COUNT-1: jsr PC, __muldf3
; OPT-LABEL:  fmul64:
; OPT-COUNT-1: jsr PC, __muldf3
  %r = fmul double %a, %b
  ret double %r
}
define double @fdiv64(double %a, double %b) nounwind {
; CHECK-LABEL: fdiv64:
; CHECK-COUNT-1: jsr PC, __divdf3
; OPT-LABEL:  fdiv64:
; OPT-COUNT-1: jsr PC, __divdf3
  %r = fdiv double %a, %b
  ret double %r
}

; --- soft-float: сравнения как значение (lt: __ltsf2 < 0; une: __nedf2 ≠ 0) ---
define i16 @fcmp32(float %a, float %b) nounwind {
; CHECK-LABEL: fcmp32:
; CHECK:      jsr PC, __ltsf2
; CHECK:      tst R1
; CHECK-NEXT: blt .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fcmp32:
; OPT:        jsr PC, __ltsf2
; OPT-NEXT:   tst R1
; OPT-NEXT:   bge .LBB
; OPT-NOT:    jsr PC,
  %c = fcmp olt float %a, %b
  %r = select i1 %c, i16 3, i16 4
  ret i16 %r
}
define i16 @fcmp64(double %a, double %b) nounwind {
; CHECK-LABEL: fcmp64:
; CHECK:      jsr PC, __nedf2
; CHECK:      bis R1, R0
; CHECK:      tst R0
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fcmp64:
; OPT:        jsr PC, __nedf2
; OPT-NEXT:   bis R0, R1
; OPT-NEXT:   tst R1
; OPT-NEXT:   beq .LBB
; OPT-NOT:    jsr PC,
  %c = fcmp une double %a, %b
  %r = select i1 %c, i16 5, i16 6
  ret i16 %r
}

; --- soft-float: ВЕТВЛЕНИЕ по сравнению (E3.4) — тот же libcall сравнения,
; а условие ветви — «сравнение i32 результата с нулём» (смягчение softenSet-
; CCOperands встроено в цепочку ветви; вызов один): olt → __ltsf2, результат
; < 0; une → __eqdf2, OR слов результата ≠ 0. Инверсия построителя (t —
; следующий блок) и свёртки против нуля дают «cmp #-1, R1; blt» без цепочки.
define i16 @fcmpbr32(float %a, float %b) nounwind {
; CHECK-LABEL: fcmpbr32:
; CHECK:      jsr PC, __ltsf2
; CHECK-NEXT: cmp #-1, R1
; CHECK-NEXT: blt .LBB
; CHECK-NEXT: br .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fcmpbr32:
; OPT:        jsr PC, __ltsf2
; OPT-NEXT:   cmp #-1, R1
; OPT-NEXT:   blt .LBB
; OPT-NOT:    jsr PC,
  %c = fcmp olt float %a, %b
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}
define i16 @fcmpbr64(double %a, double %b) nounwind {
; CHECK-LABEL: fcmpbr64:
; CHECK:      jsr PC, __eqdf2
; CHECK-NEXT: bis R1, R0
; CHECK-NEXT: tst R0
; CHECK-NEXT: beq .LBB
; CHECK-NEXT: br .LBB
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fcmpbr64:
; OPT:        jsr PC, __eqdf2
; OPT-NEXT:   bis R0, R1
; OPT-NEXT:   tst R1
; OPT-NEXT:   beq .LBB
; OPT-NOT:    jsr PC,
  %c = fcmp une double %a, %b
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; --- soft-float: сравнение как ЗНАЧЕНИЕ 0/1 (E3.5): zext (fcmp) ---
; Тот же libcall сравнения, а материализация — свёртка против нуля (как у
; select выше): olt → __ltsf2, результат < 0 («tst R1; blt»); une → __nedf2,
; OR слов результата ≠ 0 («bis R1, R0; tst R0; bne»). Вызов один. Плечи
; ромба — «mov #1» и «mov #0»: в -O0 константа 1 уезжает в стек перед
; сравнением, в -O2 материализация — в плечах (канон select i16, E2.5).
define i16 @fcmpval32(float %a, float %b) nounwind {
; CHECK-LABEL: fcmpval32:
; CHECK:      jsr PC, __ltsf2
; CHECK:      mov #1, R0
; CHECK-NEXT: mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK:      tst R1
; CHECK-NEXT: blt .LBB
; CHECK-NOT:  jsr PC,
; CHECK:      mov 14(SP), R0 ; 2-byte Folded Reload
; OPT-LABEL:  fcmpval32:
; OPT:        jsr PC, __ltsf2
; OPT-NEXT:   tst R1
; OPT-NEXT:   bge .LBB
; OPT-NOT:    jsr PC,
; OPT:        mov #1, R0
; OPT-NEXT:   br .LBB
; OPT:        mov #0, R0
  %c = fcmp olt float %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}
define i16 @fcmpval64(double %a, double %b) nounwind {
; CHECK-LABEL: fcmpval64:
; CHECK:      jsr PC, __nedf2
; CHECK-NEXT: bis R1, R0
; CHECK:      mov #1, R1
; CHECK-NEXT: mov R1, 34(SP) ; 2-byte Folded Spill
; CHECK:      tst R0
; CHECK-NEXT: bne .LBB
; CHECK-NOT:  jsr PC,
; CHECK:      mov 34(SP), R0 ; 2-byte Folded Reload
; OPT-LABEL:  fcmpval64:
; OPT:        jsr PC, __nedf2
; OPT-NEXT:   bis R0, R1
; OPT-NEXT:   tst R1
; OPT-NEXT:   beq .LBB
; OPT-NOT:    jsr PC,
; OPT:        mov #1, R0
; OPT-NEXT:   br .LBB
; OPT:        mov #0, R0
  %c = fcmp une double %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

; --- soft-float: преобразования float ↔ int ---
define i32 @fptosi32(float %a) nounwind {
; CHECK-LABEL: fptosi32:
; CHECK-COUNT-1: jsr PC, __fixsfsi
; OPT-LABEL:  fptosi32:
; OPT-COUNT-1: jsr PC, __fixsfsi
  %r = fptosi float %a to i32
  ret i32 %r
}
define i32 @fptoui32(float %a) nounwind {
; CHECK-LABEL: fptoui32:
; CHECK-COUNT-1: jsr PC, __fixunssfsi
; OPT-LABEL:  fptoui32:
; OPT-COUNT-1: jsr PC, __fixunssfsi
  %r = fptoui float %a to i32
  ret i32 %r
}
define i64 @fptosi64(double %a) nounwind {
; CHECK-LABEL: fptosi64:
; CHECK-COUNT-1: jsr PC, __fixdfdi
; OPT-LABEL:  fptosi64:
; OPT-COUNT-1: jsr PC, __fixdfdi
  %r = fptosi double %a to i64
  ret i64 %r
}
define i64 @fptoui64(double %a) nounwind {
; CHECK-LABEL: fptoui64:
; CHECK-COUNT-1: jsr PC, __fixunsdfdi
; OPT-LABEL:  fptoui64:
; OPT-COUNT-1: jsr PC, __fixunsdfdi
  %r = fptoui double %a to i64
  ret i64 %r
}
define float @sitofp32(i32 %a) nounwind {
; CHECK-LABEL: sitofp32:
; CHECK-COUNT-1: jsr PC, __floatsisf
; OPT-LABEL:  sitofp32:
; OPT-COUNT-1: jsr PC, __floatsisf
  %r = sitofp i32 %a to float
  ret float %r
}
define float @uitofp32(i32 %a) nounwind {
; CHECK-LABEL: uitofp32:
; CHECK-COUNT-1: jsr PC, __floatunsisf
; OPT-LABEL:  uitofp32:
; OPT-COUNT-1: jsr PC, __floatunsisf
  %r = uitofp i32 %a to float
  ret float %r
}
define double @sitofp64(i64 %a) nounwind {
; CHECK-LABEL: sitofp64:
; CHECK-COUNT-1: jsr PC, __floatdidf
; OPT-LABEL:  sitofp64:
; OPT-COUNT-1: jsr PC, __floatdidf
  %r = sitofp i64 %a to double
  ret double %r
}
define double @uitofp64(i64 %a) nounwind {
; CHECK-LABEL: uitofp64:
; CHECK-COUNT-1: jsr PC, __floatundidf
; OPT-LABEL:  uitofp64:
; OPT-COUNT-1: jsr PC, __floatundidf
  %r = uitofp i64 %a to double
  ret double %r
}

; --- soft-float: float ↔ double ---
define float @fptrunc32(double %a) nounwind {
; CHECK-LABEL: fptrunc32:
; CHECK-COUNT-1: jsr PC, __truncdfsf2
; OPT-LABEL:  fptrunc32:
; OPT-COUNT-1: jsr PC, __truncdfsf2
  %r = fptrunc double %a to float
  ret float %r
}
define double @fpext64(float %a) nounwind {
; CHECK-LABEL: fpext64:
; CHECK-COUNT-1: jsr PC, __extendsfdf2
; OPT-LABEL:  fpext64:
; OPT-COUNT-1: jsr PC, __extendsfdf2
  %r = fpext float %a to double
  ret double %r
}

; --- soft-float: память (float — два слова, double — четыре) ---
define float @fload(ptr %p) nounwind {
; CHECK-LABEL: fload:
; CHECK-DAG:  mov @#gf, R{{[0-7]}}
; CHECK-DAG:  mov @#gf+2, R{{[0-7]}}
; CHECK:      jsr PC, __addsf3
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  fload:
; OPT-DAG:    mov @#gf, R{{[0-7]}}
; OPT-DAG:    mov @#gf+2, R{{[0-7]}}
; OPT:        jsr PC, __addsf3
; OPT-NOT:    jsr PC,
  %v = load float, ptr %p
  %w = load float, ptr @gf
  %r = fadd float %v, %w
  store float %r, ptr %p
  ret float %r
}
define double @dload(ptr %p) nounwind {
; CHECK-LABEL: dload:
; CHECK:      jsr PC, __adddf3
; CHECK:      mov R3, 6(R{{[0-7]}})
; CHECK-NEXT: mov R2, 4(R{{[0-7]}})
; CHECK-NEXT: mov R1, 2(R{{[0-7]}})
; CHECK-NEXT: mov R0, @R{{[0-7]}}
; CHECK-NOT:  jsr PC,
; OPT-LABEL:  dload:
; OPT-COUNT-1: jsr PC, __adddf3
  %v = load double, ptr %p
  %w = load double, ptr @gd
  %r = fadd double %v, %w
  store double %r, ptr %p
  ret double %r
}

; --- soft-float: аргументы и возврат (float/double/i16 через одну функцию);
; sext i16 → i32 для sitofp — sra 15, т.е. __ashrhi3 (команда — E3.10) ---
define float @fargs(float %a, double %b, i16 %n) nounwind {
; CHECK-LABEL: fargs:
; CHECK:      jsr PC, __truncdfsf2
; CHECK-NOT:  jsr PC, __ashrhi3
; CHECK:      jsr PC, __floatsisf
; CHECK-COUNT-2: jsr PC, __addsf3
; OPT-LABEL:  fargs:
; OPT-NOT:    jsr PC, __ashrhi3
; OPT:        jsr PC, __truncdfsf2
; OPT:        jsr PC, __floatsisf
; OPT-COUNT-2: jsr PC, __addsf3
  %c = fptrunc double %b to float
  %x = sitofp i16 %n to float
  %r = fadd float %a, %c
  %s = fadd float %r, %x
  ret float %s
}

; Константы float/double — битовое представление IEEE (шестнадцатеричное:
; это печать MCAsmStreamer, а не целые числа диалекта).
; CHECK: .long 0x3fc00000
; CHECK: .quad 0x4008000000000000
; OPT:   .long 0x3fc00000
; OPT:   .quad 0x4008000000000000

; Байты (round-trip): «jsr PC, __f» = f7 09 00 00 с релокацией R_PDP11_PC16.
; OBJ:      <mul16>:
; OBJ:      f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 __mulhi3
; OBJ:      <fadd64>:
; OBJ:      f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 __adddf3
