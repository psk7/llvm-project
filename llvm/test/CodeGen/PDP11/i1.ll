; ЭТАП E3.6 (PDP11-STATE-EN.md §4; PDP11.md §17 «types: i1.ll»): ТИП i1 —
; логика, преобразования, память, вызовы. (Регистровая промоция i1 → i16 и
; стековые i1-аргументы — promote-i8-i1.ll, E2.7.)
;
; Механика (журнал §20, решения E3.6):
;   * i1 в регистре — продвинутое слово, значим младший бит: and/or/xor —
;     команды i16 над словами (для zeroext-аргументов старшие биты нули);
;     «xor i1 %a, true» = «xor x, 1» (не NOT — старшие биты не
;     инвертируются);
;   * zext i1 → i16 = «and x, 1» → «bic #177776, R» (или ничего, если
;     значение уже известно нуль-расширенным); sext i1 → i16 = «neg (and
;     x, 1)» → «bic #177776, R; neg R» (E3.6); sext i1 от сравнения — ромб
;     SELECT_cg с плечами −1/0 (E2.5);
;   * store i1: генерик приводит память i1 к байту 0/1 — «truncstore i8
;     (and x, 1)» → «bic #177776, R; movb R, mem» (константа — без маски;
;     сравнение i32 — то же с цепочкой E3.5) — значение i1 в памяти хранится
;     байтом 0/1;
;   * load i1 (Promote): байтовая загрузка — «movb mem, R» (anyext); zext —
;     «movb; bic #177400»: генерик сохраняет zextload при Promote и раскрывает
;     его маской уже ПОСЛЕ всех свёрток — для байта 0/1 маска избыточна
;     (кандидат E4, класс «маска после булевого значения»); sext — «movb;
;     bic #177776; neg».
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

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g1 = global i1 true

declare void @sink1(i1)
declare i1 @source1(i1)

; --- логика над продвинутыми значениями -------------------------------------
; and1: «com R1; bic R1, R0»; or1: «bis R1, R0»; xor1: «xor R1, R0»;
; not1: «mov #1, R1; xor R1, R0».

define i1 @and1(i1 zeroext %a, i1 zeroext %b) nounwind {
; CHECK-LABEL: and1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: and1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    com R1
; OPT-NEXT:    bic R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = and i1 %a, %b
  ret i1 %r
}

define i1 @or1(i1 zeroext %a, i1 zeroext %b) nounwind {
; CHECK-LABEL: or1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: or1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bis R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = or i1 %a, %b
  ret i1 %r
}

define i1 @xor1(i1 zeroext %a, i1 zeroext %b) nounwind {
; CHECK-LABEL: xor1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: xor1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = xor i1 %a, %b
  ret i1 %r
}

define i1 @not1(i1 zeroext %a) nounwind {
; CHECK-LABEL: not1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: not1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = xor i1 %a, true
  ret i1 %r
}

; --- преобразования ----------------------------------------------------------
; zx1 (zeroext): ничего (само значение); zx1_plain/zx1_tr: «bic #177776, R0»;
; sx1/sx1_plain/sx1_tr: «bic #177776, R0; neg R0»; tr1: ничего.

define i16 @zx1(i1 zeroext %a) nounwind {
; CHECK-LABEL: zx1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  %s = zext i1 %a to i16
  ret i16 %s
}

define i16 @zx1_plain(i1 %a) nounwind {
; CHECK-LABEL: zx1_plain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_plain:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    rts PC
  %s = zext i1 %a to i16
  ret i16 %s
}

define i16 @zx1_tr(i16 %x) nounwind {
; CHECK-LABEL: zx1_tr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_tr:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  %s = zext i1 %t to i16
  ret i16 %s
}

define i16 @sx1(i1 zeroext %b) nounwind {
; CHECK-LABEL: sx1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i16
  ret i16 %s
}

define i16 @sx1_plain(i1 %b) nounwind {
; CHECK-LABEL: sx1_plain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_plain:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i16
  ret i16 %s
}

define i16 @sx1_tr(i16 %x) nounwind {
; CHECK-LABEL: sx1_tr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_tr:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  %s = sext i1 %t to i16
  ret i16 %s
}

define i1 @tr1(i16 %x) nounwind {
; CHECK-LABEL: tr1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: tr1:
; OPT:       ; %bb.0:
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i1
  ret i1 %t
}

; sext от сравнения — ромб E2.5 («mov #-1/0; tst; blt»), не «bic; neg».

define i16 @sx1_cmp(i16 %x) nounwind {
; CHECK-LABEL: sx1_cmp:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #-1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB11_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB11_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB11_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB11_2
;
; OPT-LABEL: sx1_cmp:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB11_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #-1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB11_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %c = icmp eq i16 %x, 0
  %s = sext i1 %c to i16
  ret i16 %s
}

; До i32 (генерик): zx1_32: «bic #177776, R0; mov #0, R1»;
; sx1_32: «bic #177776, R0; neg R0; mov R0, R1».

define i32 @zx1_32(i1 %b) nounwind {
; CHECK-LABEL: zx1_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: zx1_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    rts PC
  %s = zext i1 %b to i32
  ret i32 %s
}

define i32 @sx1_32(i1 zeroext %b) nounwind {
; CHECK-LABEL: sx1_32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    bic #177776, R1
; CHECK-NEXT:    neg R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sx1_32:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    rts PC
  %s = sext i1 %b to i32
  ret i32 %s
}

; --- select и ветвление -------------------------------------------------------

define i1 @sel1(i1 zeroext %c, i1 zeroext %a, i1 zeroext %b) nounwind {
; CHECK-LABEL: sel1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB14_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB14_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB14_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_2
;
; OPT-LABEL: sel1:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB14_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB14_2:
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    rts PC
  %r = select i1 %c, i1 %a, i1 %b
  ret i1 %r
}

define i16 @br1(i1 zeroext %a) nounwind {
; CHECK-LABEL: br1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB15_2
; CHECK-NEXT:    br .LBB15_1
; CHECK-NEXT:  .LBB15_1: ; %t
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB15_2: ; %f
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: br1:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB15_2
; OPT-NEXT:  ; %bb.1: ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB15_2: ; %f
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  br i1 %a, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; --- вызовы: i1-аргумент и i1-возврат -----------------------------------------

define i1 @call1(i1 zeroext %a) nounwind {
; CHECK-LABEL: call1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    jsr PC, source1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: call1:
; OPT:       ; %bb.0:
; OPT-NEXT:    jsr PC, source1
; OPT-NEXT:    rts PC
  %r = call i1 @source1(i1 %a)
  ret i1 %r
}

define void @arg1(i16 %x, i1 zeroext %b) nounwind {
; CHECK-LABEL: arg1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    blt .LBB17_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB17_2:
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    jsr PC, sink1
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB17_3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB17_2
;
; OPT-LABEL: arg1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst R0
; OPT-NEXT:    bge .LBB17_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB17_3
; OPT-NEXT:  .LBB17_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB17_3:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    com R1
; OPT-NEXT:    bic R1, R0
; OPT-NEXT:    jsr PC, sink1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i16 %x, 0
  %d = and i1 %c, %b
  call void @sink1(i1 %d)
  ret void
}

; --- память: store i1 -----------------------------------------------------------
; st1_c: «movb #1, @R0»; st1_f: «movb #0, @R0»; st1_g: «movb #0, @#g1»;
; st1_r (без атрибута): «mov 4(SP), R1; bic #177776, R1; movb R1, @R0»;
; st1_zx (zeroext): без маски: «movb 4(SP), R1; movb R1, @R0».

define void @st1_c(ptr %p) nounwind {
; CHECK-LABEL: st1_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #1, @R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st1_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #1, @R0
; OPT-NEXT:    rts PC
  store i1 true, ptr %p
  ret void
}

define void @st1_f(ptr %p) nounwind {
; CHECK-LABEL: st1_f:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #0, @R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st1_f:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #0, @R0
; OPT-NEXT:    rts PC
  store i1 false, ptr %p
  ret void
}

define void @st1_g() nounwind {
; CHECK-LABEL: st1_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #0, @#g1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st1_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #0, @#g1
; OPT-NEXT:    rts PC
  store i1 false, ptr @g1
  ret void
}

define void @st1_r(ptr %p, i1 %b) nounwind {
; CHECK-LABEL: st1_r:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    bic #177776, R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st1_r:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    bic #177776, R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  store i1 %b, ptr %p
  ret void
}

define void @st1_zx(ptr %p, i1 zeroext %b) nounwind {
; CHECK-LABEL: st1_zx:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st1_zx:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  store i1 %b, ptr %p
  ret void
}

; Сравнение i16: ромб 0/1, затем «bic #177776, R; movb R, @R0» — маска
; остаётся на ОБОИХ уровнях: генерик создаёт её при легализации записи
; («truncstore i1» → «truncstore i8 (and x, 1)») уже после последнего
; свёрточного прохода (кандидат E4 — класс «маска после булева значения»).

define void @st1_cmp(ptr %p, i16 %x) nounwind {
; CHECK-LABEL: st1_cmp:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB23_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB23_2:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    bic #177776, R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB23_3:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB23_2
;
; OPT-LABEL: st1_cmp:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB23_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    br .LBB23_3
; OPT-NEXT:  .LBB23_2:
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:  .LBB23_3:
; OPT-NEXT:    bic #177776, R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp eq i16 %x, 0
  store i1 %c, ptr %p
  ret void
}

; Сравнение i32 (цепочка E3.5) значением → байт памяти.

define void @st1_w32(ptr %p, i32 %a, i32 %b) nounwind {
; CHECK-LABEL: st1_w32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB24_6
; CHECK-NEXT:  ; %bb.2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bgt .LBB24_4
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB24_6
; CHECK-NEXT:  .LBB24_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB24_5:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB24_6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB24_5
;
; OPT-LABEL: st1_w32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov 24(SP), R3
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 20(SP), R2
; OPT-NEXT:    mov 16(SP), R5
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R4
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    bge .LBB24_2
; OPT-NEXT:  .LBB24_1:
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    br .LBB24_4
; OPT-NEXT:  .LBB24_2:
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    bgt .LBB24_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R5, R2
; OPT-NEXT:    bcs .LBB24_1
; OPT-NEXT:  .LBB24_4:
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %c = icmp slt i32 %a, %b
  store i1 %c, ptr %p
  ret void
}

; --- память: load i1 (байтовая загрузка, значение 0/1) ---------------------------
; ld1: «movb @R0, R0; bic #177400, R0»; ld1_s: «movb @R0, R0; bic #177776,
; R0; neg R0»; ld1_t: «movb @R0, R0»; ld1_br: «movb @R0, R0; bic #177400,
; R0; cmp #1, R0; bne …»; ld1_g: «movb @#g1, R0; bic #177400, R0».

define i16 @ld1(ptr %p) nounwind {
; CHECK-LABEL: ld1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %v = load i1, ptr %p
  %s = zext i1 %v to i16
  ret i16 %s
}

define i16 @ld1_s(ptr %p) nounwind {
; CHECK-LABEL: ld1_s:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    neg R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1_s:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177776, R0
; OPT-NEXT:    neg R0
; OPT-NEXT:    rts PC
  %v = load i1, ptr %p
  %s = sext i1 %v to i16
  ret i16 %s
}

define i1 @ld1_t(ptr %p) nounwind {
; CHECK-LABEL: ld1_t:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1_t:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    rts PC
  %v = load i1, ptr %p
  ret i1 %v
}

define i16 @ld1_br(ptr %p) nounwind {
; CHECK-LABEL: ld1_br:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB28_2
; CHECK-NEXT:    br .LBB28_1
; CHECK-NEXT:  .LBB28_1: ; %t
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB28_2: ; %f
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1_br:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bne .LBB28_2
; OPT-NEXT:  ; %bb.1: ; %t
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB28_2: ; %f
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
  %v = load i1, ptr %p
  br i1 %v, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

define i16 @ld1_g() nounwind {
; CHECK-LABEL: ld1_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#g1, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#g1, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %v = load i1, ptr @g1
  %s = zext i1 %v to i16
  ret i16 %s
}

; Round-trip через alloca на -O0: «movb #1, 1(SP); movb 1(SP), R0; bic
; #177400, R0» (слот байтовый, кадр выровнен); на -O2 загрузка заменяется
; записанным значением: «movb #1, 1(SP); mov #1, R0».

define i16 @ld1_alloca() nounwind {
; CHECK-LABEL: ld1_alloca:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    movb #1, 1(SP)
; CHECK-NEXT:    movb 1(SP), R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld1_alloca:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    movb #1, 1(SP)
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    rts PC
  %a = alloca i1
  store i1 true, ptr %a
  %v = load i1, ptr %a
  %s = zext i1 %v to i16
  ret i16 %s
}

; --- цикл: флаг в цикле (phi i1) --------------------------------------------------

define i16 @loop1(i16 %n) nounwind {
; CHECK-LABEL: loop1:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB31_1
; CHECK-NEXT:  .LBB31_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    beq .LBB31_4
; CHECK-NEXT:  ; %bb.2: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB31_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB31_3: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB31_1 Depth=1
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    bis R3, R2
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB31_1
; CHECK-NEXT:    br .LBB31_5
; CHECK-NEXT:  .LBB31_4: ; %loop
; CHECK-NEXT:    ; in Loop: Header=BB31_1 Depth=1
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB31_3
; CHECK-NEXT:  .LBB31_5: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    bic #177776, R0
; CHECK-NEXT:    add #22, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: loop1:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov #1, R3
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    br .LBB31_2
; OPT-NEXT:  .LBB31_1: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB31_2 Depth=1
; OPT-NEXT:    bis R5, R1
; OPT-NEXT:    add #1, R4
; OPT-NEXT:    cmp R4, R0
; OPT-NEXT:    bge .LBB31_4
; OPT-NEXT:  .LBB31_2: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R3, R5
; OPT-NEXT:    cmp #3, R4
; OPT-NEXT:    beq .LBB31_1
; OPT-NEXT:  ; %bb.3: ; %loop
; OPT-NEXT:    ; in Loop: Header=BB31_2 Depth=1
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    br .LBB31_1
; OPT-NEXT:  .LBB31_4: ; %exit
; OPT-NEXT:    bic #177776, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %f = phi i1 [ false, %entry ], [ %fo, %loop ]
  %c = icmp eq i16 %i, 3
  %fo = or i1 %f, %c
  %inext = add i16 %i, 1
  %k = icmp slt i16 %inext, %n
  br i1 %k, label %loop, label %exit
exit:
  %z = zext i1 %fo to i16
  ret i16 %z
}

; Байты (round-trip; из реального objdump): значение i1 в памяти — байт
; 0/1: «movb #1, @R0» = c8 95 01 00; запись регистра — «bic #177776, R1;
; movb R1, @R0» = c1 45 fe ff / 48 90; чтение — «movb @R0, R0» = 00 92.
; OBJ: <st1_c>:
; OBJ: c8 95 01 00   movb #1, @R0
; OBJ: <st1_r>:
; OBJ: c1 45 fe ff   bic #177776, R1
; OBJ-NEXT: 48 90         movb R1, @R0
; OBJ: <st1_zx>:
; OBJ: 48 90         movb R1, @R0
; OBJ: <ld1>:
; OBJ: 00 92         movb @R0, R0
; OBJ-NEXT: c0 45 00 ff   bic #177400, R0
; OBJ: <ld1_s>:
; OBJ: c0 45 fe ff   bic #177776, R0
; OBJ-NEXT: 00 0b         neg R0
