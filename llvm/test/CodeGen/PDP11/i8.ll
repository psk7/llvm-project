; ЭТАП E3.6 (PDP11-STATE-EN.md §4; PDP11.md §17 «types: i8.ll»): ТИП i8 —
; арифметика, аргументы, возврат.
;
; Механика (журнал §20, решения E3.6): i8 в регистрах нелегален (Promote
; к i16, §7.4) — арифметика i8 идёт командами i16 над продвинутыми
; значениями (значим младший байт; старший — «мусор» продвинутого значения):
;   * add/sub/mul/and/or/xor/not — те же команды, что для i16 (промоция не
;     вставляет ни масок, ни расширений: результат — младший байт);
;   * там, где генерику нужен ЗНАК (знаковое сравнение, sdiv/srem, ashr,
;     sitofp) — SExtPromotedInteger: «sign_extend_inreg x, i8» = MOVB_rr
;     («movb R,R», E3.6); где нужны НУЛИ старших бит (беззнаковое
;     сравнение, udiv/urem, shl/lshr, uitofp) — ZExtPromotedInteger: «and
;     x, 255» = BIC_ir («bic #177400», E3.2); если значение уже известно
;     расширенным (атрибуты signext/zeroext — AssertSext/AssertZext,
;     результат sextload) — подготовки нет;
;   * деление — libcall'ы __divhi3/__modhi3/__udivhi3/__umodhi3 от
;     подготовленных i16-операндов; сдвиги — libcall'ы (до E3.10);
;   * аргументы i8 — продвинутые слова в R0/на стеке (§7.2): без атрибута
;     старший байт не специфицирован (передаётся как есть), zeroext —
;     «bic #177400» у вызывающего, signext — «movb R,R»; возврат i8 — R0.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Явные отрицания (NOT между двумя метками покрывает весь блок): там, где
; генерику нужен ЗНАК (sdiv/srem, ashr, знаковое сравнение), — нет маски
; нулей «bic #177400»; где нужны НУЛИ старших бит (udiv/urem, беззнаковое
; и equality-сравнение), — нет расширения знака «movb R,R».
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=PREP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=PREP

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@arr8 = global [4 x i8] [i8 -1, i8 2, i8 127, i8 -128]

declare i8 @callee8(i8)
declare void @sink8z(i8 zeroext)
declare void @sink8s(i8 signext)

; --- арифметика i8: команды i16 (второй аргумент — стек, слово 4(SP)) -----

define i8 @a8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: a8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: a8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = add i8 %x, %y
  ret i8 %r
}

define i8 @s8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: s8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: s8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = sub i8 %x, %y
  ret i8 %r
}

; «jsr PC, __mulhi3» — младшие 16 бит произведения содержат младший байт.
define i8 @m8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: m8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: m8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = mul i8 %x, %y
  ret i8 %r
}

define i8 @and8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: and8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: and8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    com R1
; OPT-NEXT:    bic R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = and i8 %x, %y
  ret i8 %r
}

define i8 @or8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: or8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: or8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = or i8 %x, %y
  ret i8 %r
}

define i8 @xor8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: xor8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: xor8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = xor i8 %x, %y
  ret i8 %r
}

define i8 @not8(i8 %x) nounwind {
; CHECK-LABEL: not8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    com R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: not8:
; OPT:       ; %bb.0:
; OPT-NEXT:    com R0
; OPT-NEXT:    rts PC
  %r = xor i8 %x, -1
  ret i8 %r
}

; «0 − x» — общая форма SUB (folds NEG — E4), как для i16.
define i8 @neg8(i8 %x) nounwind {
; CHECK-LABEL: neg8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: neg8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = sub i8 0, %x
  ret i8 %r
}

; --- деление: знаковое — расширение знака операндов («movb R,R»), ----------
; --- беззнаковое — маска («bic #177400») -----------------------------------
; sd8: «mov R0, R1; movb R1, R0; mov 10(SP), R2; movb R2, R2; … jsr PC,
; __divhi3» (на -O2 стековый операнд читается байтом — sextload по точному
; сужению: «movb 10(SP), R2; mov R2, @R1; movb R0, R0; jsr PC, __divhi3»)

define i8 @sd8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: sd8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    movb R1, R0
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    movb R2, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sd8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    movb 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; PREP-LABEL: sd8:
; PREP-NOT:   bic #177400
; PREP-LABEL: ud8:
; PREP-NOT:   movb R{{[0-7]}}, R{{[0-7]}}
; PREP-LABEL: ashr8c:
; PREP-NOT:   bic #177400
; PREP-LABEL: cmp8s:
; PREP-NOT:   bic #177400
; PREP-LABEL: cmp8u:
; PREP-NOT:   movb R{{[0-7]}}, R{{[0-7]}}
; PREP-LABEL: cmp8sx:
; PREP-NOT:   bic #177400
; PREP-LABEL: cmp8zx:
; PREP-NOT:   movb R{{[0-7]}}, R{{[0-7]}}
; PREP-LABEL: cmp8c:
; PREP-NOT:   bic #177400
; PREP-LABEL: cmp8e:
; PREP-NOT:   movb R{{[0-7]}}, R{{[0-7]}}
; PREP-LABEL: sel8:
  %r = sdiv i8 %x, %y
  ret i8 %r
}

define i8 @sr8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: sr8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    movb R1, R0
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    movb R2, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sr8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    movb 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i8 %x, %y
  ret i8 %r
}

define i8 @ud8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: ud8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    bic #177400, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ud8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    movb 10(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = udiv i8 %x, %y
  ret i8 %r
}

define i8 @ur8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: ur8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    bic #177400, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __umodhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ur8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    movb 10(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    jsr PC, __umodhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = urem i8 %x, %y
  ret i8 %r
}

; --- сдвиги — libcall'ы (команды — E3.10): подготовка значения как для
;     деления (shl — без маски: младший байт результата не зависит от
;     старших бит; lshr — маска сведена к значимым битам «bic #177437»;
;     ashr — знак)

define i8 @shl8c(i8 %x) nounwind {
; CHECK-LABEL: shl8c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: shl8c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = shl i8 %x, 3
  ret i8 %r
}

define i8 @lshr8c(i8 %x) nounwind {
; CHECK-LABEL: lshr8c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    bic #177437, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #5, @R1
; CHECK-NEXT:    jsr PC, __lshrhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: lshr8c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #5, @R1
; OPT-NEXT:    bic #177437, R0
; OPT-NEXT:    jsr PC, __lshrhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = lshr i8 %x, 5
  ret i8 %r
}

define i8 @ashr8c(i8 %x) nounwind {
; CHECK-LABEL: ashr8c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    movb R1, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #2, @R1
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ashr8c:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #2, @R1
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = ashr i8 %x, 2
  ret i8 %r
}

; --- сравнения ---------------------------------------------------------------
; cmp8s: знаковое — расширение знака обоих операндов: «movb R0, R0;
;         movb 4(SP), R1; cmp R0, R1; bge …» (на -O0: «mov 14(SP), R0;
;         movb R0, R1; movb R2, R0; cmp R0, R1; blt …»)
; cmp8u: беззнаковое — маски: «bic #177400, R1; bic #177400, R0; cmp; bcs»
; cmp8sx/cmp8zx: с атрибутами подготовки нет: «cmp R0, R1; blt/bcs»
; cmp8c: константа — «movb R0, R0; cmp #-5, R0; blt»

define i1 @cmp8s(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: cmp8s:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    movb R0, R1
; CHECK-NEXT:    movb R2, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB15_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB15_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB15_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_2
;
; OPT-LABEL: cmp8s:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bge .LBB15_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB15_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i8 %x, %y
  ret i1 %c
}

define i1 @cmp8u(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: cmp8u:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB16_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB16_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB16_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB16_2
;
; OPT-LABEL: cmp8u:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcc .LBB16_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB16_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ult i8 %x, %y
  ret i1 %c
}

define i1 @cmp8sx(i8 signext %x, i8 signext %y) nounwind {
; CHECK-LABEL: cmp8sx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB17_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB17_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB17_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB17_2
;
; OPT-LABEL: cmp8sx:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bge .LBB17_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB17_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i8 %x, %y
  ret i1 %c
}

define i1 @cmp8zx(i8 zeroext %x, i8 zeroext %y) nounwind {
; CHECK-LABEL: cmp8zx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB18_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB18_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB18_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB18_2
;
; OPT-LABEL: cmp8zx:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bcc .LBB18_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB18_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp ult i8 %x, %y
  ret i1 %c
}

define i1 @cmp8c(i8 %x) nounwind {
; CHECK-LABEL: cmp8c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    movb R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #-5, R0
; CHECK-NEXT:    bgt .LBB19_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB19_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB19_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_2
;
; OPT-LABEL: cmp8c:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    cmp #-5, R0
; OPT-NEXT:    ble .LBB19_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB19_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %c = icmp slt i8 %x, -5
  ret i1 %c
}

define i1 @cmp8e(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: cmp8e:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB20_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB20_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB20_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB20_2
;
; OPT-LABEL: cmp8e:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bne .LBB20_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB20_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i8 %x, %y
  ret i1 %c
}

; --- select и ветвление по сравнению i8 -------------------------------------

define i8 @sel8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: sel8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB21_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB21_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB21_3:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB21_2
;
; OPT-LABEL: sel8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R1, R2
; OPT-NEXT:    bic #177400, R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    bic #177400, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    beq .LBB21_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB21_2:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i8 %x, %y
  %r = select i1 %c, i8 %x, i8 %y
  ret i8 %r
}

define i16 @sel8w(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: sel8w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #2, R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    beq .LBB22_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB22_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB22_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB22_2
;
; OPT-LABEL: sel8w:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bne .LBB22_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB22_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i8 %x, %y
  %r = select i1 %c, i16 1, i16 2
  ret i16 %r
}

define i16 @br8(i8 %x, i8 %y) nounwind {
; CHECK-LABEL: br8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R2, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bne .LBB23_2
; CHECK-NEXT:    br .LBB23_1
; CHECK-NEXT:  .LBB23_1: ; %t
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB23_2: ; %f
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: br8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb 4(SP), R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bne .LBB23_2
; OPT-NEXT:  ; %bb.1: ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB23_2: ; %f
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i8 %x, %y
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; --- вызовы: аргумент и возврат i8 ------------------------------------------
; call8:  «jsr PC, callee8; movb R0, R0»
; call8z: «bic #177400, R0; jsr PC, sink8z»
; call8s: «movb R0, R0; jsr PC, sink8s»

define i16 @call8(i16 %x) nounwind {
; CHECK-LABEL: call8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    jsr PC, callee8
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call8:
; OPT:       ; %bb.0:
; OPT-NEXT:    jsr PC, callee8
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %r = call i8 @callee8(i8 %t)
  %s = sext i8 %r to i16
  ret i16 %s
}

define void @call8z(i16 %x) nounwind {
; CHECK-LABEL: call8z:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    jsr PC, sink8z
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call8z:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    jsr PC, sink8z
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  call void @sink8z(i8 zeroext %t)
  ret void
}

define void @call8s(i16 %x) nounwind {
; CHECK-LABEL: call8s:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    jsr PC, sink8s
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call8s:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb R0, R0
; OPT-NEXT:    jsr PC, sink8s
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  call void @sink8s(i8 signext %t)
  ret void
}

define i8 @ret8(i8 %x) nounwind {
; CHECK-LABEL: ret8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ret8:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  ret i8 %x
}

define i8 @ret8sx(i8 signext %x) nounwind {
; CHECK-LABEL: ret8sx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ret8sx:
; OPT:       ; %bb.0:
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    rts PC
  %r = add i8 %x, 1
  ret i8 %r
}

; --- глобальный массив: байты по нечётным адресам --------------------------

define i16 @arr_ld() nounwind {
; CHECK-LABEL: arr_ld:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#arr8+3, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: arr_ld:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#arr8+3, R0
; OPT-NEXT:    rts PC
  %v = load i8, ptr getelementptr ([4 x i8], ptr @arr8, i16 0, i16 3)
  %s = sext i8 %v to i16
  ret i16 %s
}

; --- в цикле: сумма signed char --------------------------------------------

define i16 @sum8(ptr %p, i16 %n) nounwind {
; CHECK-LABEL: sum8:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB30_1
; CHECK-NEXT:  .LBB30_1: ; %cond
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bge .LBB30_3
; CHECK-NEXT:    br .LBB30_2
; CHECK-NEXT:  .LBB30_2: ; %body
; CHECK-NEXT:    ; in Loop: Header=BB30_1 Depth=1
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R2
; CHECK-NEXT:    movb @R2, R2
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB30_1
; CHECK-NEXT:  .LBB30_3: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sum8:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    bge .LBB30_2
; OPT-NEXT:  .LBB30_1: ; %body
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    add R3, R4
; OPT-NEXT:    movb @R4, R4
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blt .LBB30_1
; OPT-NEXT:  .LBB30_2: ; %exit
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %cond
cond:
  %i = phi i16 [ 0, %entry ], [ %inext, %body ]
  %s = phi i16 [ 0, %entry ], [ %snext, %body ]
  %c = icmp slt i16 %i, %n
  br i1 %c, label %body, label %exit
body:
  %q = getelementptr i8, ptr %p, i16 %i
  %v = load i8, ptr %q
  %sx = sext i8 %v to i16
  %snext = add i16 %s, %sx
  %inext = add i16 %i, 1
  br label %cond
exit:
  ret i16 %s
}

; --- расширение до i32 (генерик: слово-результат + расширение старшего
;     слова сдвигом — libcall до E3.10; зафиксировано как есть) ------------
; sx8_32: «movb R0, R0; … sra …, 15 → jsr PC, __ashrhi3» (R0 — младшее слово)
; zx8_32: «bic #177400, R0; mov #0, R1»

define i32 @sx8_32(i16 %x) nounwind {
; CHECK-LABEL: sx8_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx8_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #17, @R1
; OPT-NEXT:    movb R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i32
  ret i32 %s
}

define i32 @zx8_32(i16 %x) nounwind {
; CHECK-LABEL: zx8_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx8_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  %s = zext i8 %t to i32
  ret i32 %s
}

; Байты (round-trip; из реального objdump): подготовка операндов — знак
; «movb R1, R0» = 40 90, «movb R2, R2» = 82 90; маска «bic #177400, R2» =
; c2 45 00 ff (суженная маска lshr: c0 45 1f ff = bic #177437).
; OBJ: <sd8>:
; OBJ: 40 90         movb R1, R0
; OBJ-NEXT: 82 1d 08 00   mov 10(SP), R2
; OBJ-NEXT: 82 90         movb R2, R2
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 __divhi3
; OBJ: <ud8>:
; OBJ: c0 45 00 ff   bic #177400, R0
; OBJ: c2 45 00 ff   bic #177400, R2
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 __udivhi3
; OBJ: <lshr8c>:
; OBJ: c0 45 1f ff   bic #177437, R0
; OBJ: <call8>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 callee8
; OBJ-NEXT: 00 90         movb R0, R0
; OBJ: <call8z>:
; OBJ: c0 45 00 ff   bic #177400, R0
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 sink8z
