; ЭТАП E3.6 (PDP11-STATE-EN.md §4; PDP11.md §7.5, §17 «types: byte-ops.ll»):
; БАЙТОВЫЕ ОПЕРАЦИИ В ПАМЯТИ — MOVB (CodeGen-формы MOVB_rm/mr/im,
; PDP11InstrCodeGen.td) и преобразования байта в регистре.
;
; Механика (журнал §20, решения E3.6):
;   * i8 в регистрах нелегален (Promote к i16, §7.5): байтовые команды
;     используются, только если семантика всего регистра известна;
;   * «MOVB mem,R» = sextload i8: команда определяет ВЕСЬ регистр
;     (знак байта расширяется на 16 бит, §1.4 п.1) — поэтому sextload и
;     anyext-загрузка байта суть одна форма MOVB_rm;
;   * zextload i8 — одиночной команды нет: действие Expand, генерик строит
;     «and (extload), 255» → «MOVB_rm; BIC #177400» (альтернатива
;     «CLR R; BISB mem,R» короче на 2 байта, но требует RMW-форму BISB —
;     кандидат E4);
;   * «MOVB R,mem» / «MOVB #imm,mem» = truncstore i8: в память пишется
;     ТОЛЬКО адресуемый байт (соседний байт не трогается);
;   * «MOVB R,R» = sign_extend_inreg i8 (sext i8 → i16 в регистре);
;   * слово из памяти НЕ сужается до anyext-байта: «trunc (load i16)»
;     остаётся чтением слова (shouldReduceLoadWidth: стековый i8/i1-аргумент
;     читается словом, E2.7), точное сужение разрешено — «sext (trunc
;     (load i16))» = одна MOVB (sext-zext.ll);
;   * RMW байта в памяти (CLRB/INCB… с приёмником-памятью) и CMPB/TSTB/
;     BITB — НЕ здесь (E4, §9): «*p += 1» = load/op/store;
;   * данные не требуют выравнивания (allowsMisalignedMemoryAccesses):
;     доступы i16 с align 1 — обычный MOV (memcpy/memset с align 1 идут
;     СЛОВАМИ + байтовый хвост нечётного размера — libcalls-mem.ll).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: asm-вывод llc собирается НАШИМ ассемблером
; (критерий шага: байтовые команды в тексте собираются, objdump печатает
; «movb»).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Критерий шага — MIR сразу после ISel: байтовые доступы суть формы MOVB_*
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; Явные отрицания (префикс только из NOT между двумя метками — такая
; область покрывает весь блок функции; NOT сразу после CHECK-LABEL не
; покрывает тело): во всём файле, на обеих ступенях, нет других байтовых
; команд — ни RMW байта в памяти (CLRB/INCB/DECB/COMB/NEGB с
; приёмником-памятью), ни CMPB/TSTB/BITB, ни BISB/BICB («CLR R; BISB mem,R»
; для zextload) — кандидаты E4 (§9); «trunc (load i16)» — слово, не movb.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW --implicit-check-not="{{(incb|decb|clrb|comb|negb|bisb|bicb|tstb|cmpb|bitb|adcb|sbcb)( |$)}}"
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW --implicit-check-not="{{(incb|decb|clrb|comb|negb|bisb|bicb|tstb|cmpb|bitb|adcb|sbcb)( |$)}}"
; (никаких псевдо, никакого MOV_rm над (s8)).

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g8 = global i8 -5
@arr8 = global [4 x i8] [i8 -1, i8 2, i8 127, i8 -128]
; Структура-«запись» без выравнивания (align 1: данные не требуют
; выравнивания, E3.6) — поле i16 читается невыровненным доступом.
; (С выравниванием 2 по умолчанию Debug-сборка LLVM 23 — clang, assertions —
; падает на ОБЩЕМ assert'е DAGCombiner.cpp:21835 уже при -O2: уточнение
; выравнивания «load i8» не находит узел в CSE-карте; то же на x86-64. В
; Release-сборке с assertions не воспроизводится — дефект не этого бэкенда.)
@pair = global { i8, i8, i16 } { i8 1, i8 2, i16 3 }, align 1


; --- sextload: load i8 + sext → «MOVB_rm» (весь регистр) -----------------

; Из глобала: «movb @#g8, R0».
define i16 @ldsx_g() nounwind {
; CHECK-LABEL: ldsx_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#g8, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldsx_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#g8, R0
; OPT-NEXT:    rts PC
; В MIR после ISel (критерий шага): формы MOVB_* — никаких псевдо.
; Глобал — абсолютный режим (режим 27, база R7).
; MIR-LABEL: name: ldsx_g
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOVB_rm 3, $r7, @g8, implicit-def dead $psw :: (dereferenceable load (s8) from @g8)
; MIR-NEXT:  $r0 = COPY [[V]]
  %v = load i8, ptr @g8
  %s = sext i8 %v to i16
  ret i16 %s
}

; Через указатель: «movb @R0, R0».
define i16 @ldsx_p(ptr %p) nounwind {
; CHECK-LABEL: ldsx_p:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldsx_p:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    rts PC
; В MIR регистр-косвенный (режим 10): «movb @R0, R0».
; MIR-LABEL: name: ldsx_p
; MIR:       %0:gr16alloc = COPY $r0
; MIR-NEXT:  [[V:%[0-9]+]]:gr16alloc = MOVB_rm 1, %0, 0, implicit-def dead $psw :: (load (s8) from %ir.p)
; MIR-NEXT:  $r0 = COPY [[V]]
  %v = load i8, ptr %p
  %s = sext i8 %v to i16
  ret i16 %s
}

; Со смещением: «movb 3(R0), R0».
define i16 @ldsx_off(ptr %p) nounwind {
; CHECK-LABEL: ldsx_off:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb 3(R0), R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldsx_off:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb 3(R0), R0
; OPT-NEXT:    rts PC
  %q = getelementptr i8, ptr %p, i16 3
  %v = load i8, ptr %q
  %s = sext i8 %v to i16
  ret i16 %s
}

; Нечётный адрес в глобальном массиве: «movb @#arr8+3, R0».
define i16 @ldsx_arr() nounwind {
; CHECK-LABEL: ldsx_arr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#arr8+3, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldsx_arr:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#arr8+3, R0
; OPT-NEXT:    rts PC
  %v = load i8, ptr getelementptr ([4 x i8], ptr @arr8, i16 0, i16 3)
  %s = sext i8 %v to i16
  ret i16 %s
}

; --- zextload: load i8 + zext → «MOVB_rm; BIC #177400» --------------------

define i16 @ldzx_g() nounwind {
; CHECK-LABEL: ldzx_g:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#g8, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldzx_g:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#g8, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
; В MIR zextload = MOVB + BIC (константа — десятичная: 65280 = 177400).
; MIR-LABEL: name: ldzx_g
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOVB_rm 3, $r7, @g8,
; MIR-NEXT:  [[D:%[0-9]+]]:gr16alloc = BIC_ir [[V]], 65280, implicit-def dead $psw
  %v = load i8, ptr @g8
  %s = zext i8 %v to i16
  ret i16 %s
}

define i16 @ldzx_p(ptr %p) nounwind {
; CHECK-LABEL: ldzx_p:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ldzx_p:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    rts PC
  %v = load i8, ptr %p
  %s = zext i8 %v to i16
  ret i16 %s
}

; --- anyext: значение i8 возвращается как есть → «movb @#g8, R0» ----------

define i8 @ld_any() nounwind {
; CHECK-LABEL: ld_any:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @#g8, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld_any:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @#g8, R0
; OPT-NEXT:    rts PC
  %v = load i8, ptr @g8
  ret i8 %v
}

; --- поля структуры {i8, i8, i16}: «movb @#pair, R; movb @#pair+1, R; add;
;     mov @#pair+2, R; add» (регистры и порядок на -O0/-O2 разные)

define i16 @ld_fld() nounwind {
; CHECK-LABEL: ld_fld:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    movb @#pair, R0
; CHECK-NEXT:    movb @#pair+1, R2
; CHECK-NEXT:    mov @#pair+2, R1
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: ld_fld:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb @#pair+1, R0
; OPT-NEXT:    movb @#pair, R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov @#pair+2, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i8, ptr getelementptr ({ i8, i8, i16 }, ptr @pair, i16 0, i32 0)
  %b = load i8, ptr getelementptr ({ i8, i8, i16 }, ptr @pair, i16 0, i32 1)
  %w = load i16, ptr getelementptr ({ i8, i8, i16 }, ptr @pair, i16 0, i32 2)
  %sa = sext i8 %a to i16
  %sb = sext i8 %b to i16
  %t = add i16 %sa, %sb
  %r = add i16 %t, %w
  ret i16 %r
}

; --- сравнение байта из памяти: sextload уже расширен знаком — второй
;     команды расширения нет: «movb @R0, R0; cmp #12, R0; blt …»

define i16 @ld_cmp(ptr %p) nounwind {
; CHECK-LABEL: ld_cmp:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    mov #2, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #12, R0
; CHECK-NEXT:    bgt .LBB8_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB8_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_2
;
; OPT-LABEL: ld_cmp:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    cmp #12, R0
; OPT-NEXT:    ble .LBB8_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB8_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
  %v = load i8, ptr %p
  %c = icmp slt i8 %v, 10
  %r = select i1 %c, i16 1, i16 2
  ret i16 %r
}

; --- цикл по байтам (сумма signed char): sextload в теле цикла ------------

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
; CHECK-NEXT:    br .LBB9_1
; CHECK-NEXT:  .LBB9_1: ; %cond
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bge .LBB9_3
; CHECK-NEXT:    br .LBB9_2
; CHECK-NEXT:  .LBB9_2: ; %body
; CHECK-NEXT:    ; in Loop: Header=BB9_1 Depth=1
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R2
; CHECK-NEXT:    movb @R2, R2
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB9_1
; CHECK-NEXT:  .LBB9_3: ; %exit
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
; OPT-NEXT:    bge .LBB9_2
; OPT-NEXT:  .LBB9_1: ; %body
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    add R3, R4
; OPT-NEXT:    movb @R4, R4
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blt .LBB9_1
; OPT-NEXT:  .LBB9_2: ; %exit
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

; --- записи i8: «MOVB_im» (константа), «MOVB_mr» (регистр) ----------------

; Положительная константа: «movb #7, @#g8».
define void @st_g_c() nounwind {
; CHECK-LABEL: st_g_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #7, @#g8
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_g_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #7, @#g8
; OPT-NEXT:    rts PC
  store i8 7, ptr @g8
  ret void
}

; Отрицательная: «movb #377, @#g8» (константа печатается беззнаковой —
; младший байт слова).
define void @st_g_cm() nounwind {
; CHECK-LABEL: st_g_cm:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #377, @#g8
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_g_cm:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #377, @#g8
; OPT-NEXT:    rts PC
  store i8 -1, ptr @g8
  ret void
}

; Больше 127 (восьмеричный вывод: 200 = #310): «movb #310, @#g8».
define void @st_g_cb() nounwind {
; CHECK-LABEL: st_g_cb:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #310, @#g8
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_g_cb:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #310, @#g8
; OPT-NEXT:    rts PC
  store i8 200, ptr @g8
  ret void
}

define void @st_p_c(ptr %p) nounwind {
; CHECK-LABEL: st_p_c:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #7, @R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_p_c:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #7, @R0
; OPT-NEXT:    rts PC
; В MIR запись константы — MOVB_im (память, затем источник; режим 10).
; MIR-LABEL: name: st_p_c
; MIR:       %0:gr16alloc = COPY $r0
; MIR-NEXT:  MOVB_im 1, %0, 0, 7, implicit-def dead $psw :: (store (s8) into %ir.p)
; MIR-NEXT:  RET
  store i8 7, ptr %p
  ret void
}

; Значение-аргумент: «movb 4(SP), R1; movb R1, @R0».
define void @st_p_r(ptr %p, i8 %v) nounwind {
; CHECK-LABEL: st_p_r:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_p_r:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR запись регистра — MOVB_mr; стековый аргумент i8 читается СЛОВОМ
; (усечение продвинутого значения — тождество, anyext-сужения нет):
; MIR-LABEL: name: st_p_r
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOVB_mr 1, %0, 0, killed [[V]], implicit-def dead $psw :: (store (s8) into %ir.p)
  store i8 %v, ptr %p
  ret void
}

; Усечение слова: усечение продвинутого значения — тождество, пишется
; младший байт: «movb 4(SP), R1; movb R1, @R0».
define void @st_p_t(ptr %p, i16 %x) nounwind {
; CHECK-LABEL: st_p_t:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_p_t:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = trunc i16 %x to i8
  store i8 %t, ptr %p
  ret void
}

define void @st_p_off(ptr %p, i8 %v) nounwind {
; CHECK-LABEL: st_p_off:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    movb R1, 1(R0)
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_p_off:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    movb R1, 1(R0)
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = getelementptr i8, ptr %p, i16 1
  store i8 %v, ptr %q
  ret void
}

; Нечётный адрес: «movb #11, @#arr8+2».
define void @st_arr() nounwind {
; CHECK-LABEL: st_arr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb #11, @#arr8+2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: st_arr:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb #11, @#arr8+2
; OPT-NEXT:    rts PC
  store i8 9, ptr getelementptr ([4 x i8], ptr @arr8, i16 0, i16 2)
  ret void
}

; --- RMW байта в памяти — load/op/store (CLRB/INCB — E4) ------------------

; «movb @R0, R1; add #1, R1; movb R1, @R0».
define void @rmw_inc(ptr %p) nounwind {
; CHECK-LABEL: rmw_inc:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    movb @R0, R1
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rmw_inc:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    movb @R0, R1
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR RMW байта в памяти = load/op/store, без псевдо (CLRB/INCB — E4):
; MIR-LABEL: name: rmw_inc
; MIR:       [[V:%[0-9]+]]:gr16alloc = MOVB_rm 1, %0, 0,
; MIR-NEXT:  [[R:%[0-9]+]]:gr16alloc = ADD_ir [[V]], 1, implicit-def dead $psw
; MIR-NEXT:  MOVB_mr 1, %0, 0, killed [[R]],
  %v = load i8, ptr %p
  %r = add i8 %v, 1
  store i8 %r, ptr %p
  ret void
}

define void @rmw_add(ptr %p, i8 %d) nounwind {
; CHECK-LABEL: rmw_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    movb @R0, R1
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    movb R1, @R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rmw_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    movb @R0, R1
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    movb R1, @R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %v = load i8, ptr %p
  %r = sub i8 %v, %d
  store i8 %r, ptr %p
  ret void
}

; --- char после арифметики: старший байт НЕ переиспользуется --------------
; «add R1, R0; add #1, R0; movb R0, R0» — знак расширяет MOVB_rr после
; сложения, а не что-либо до него (на -O2: «add R0, R1; add #1, R1;
; movb R1, R0»).

define i16 @char_arith(i16 %x, i16 %y) nounwind {
; CHECK-LABEL: char_arith:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: char_arith:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    add #1, R1
; OPT-NEXT:    movb R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR MOVB_rr — приёмник только пишется (не tied, не RMW): знак
; расширяет команда ПОСЛЕ сложения:
; MIR-LABEL: name: char_arith
; MIR:       [[X:%[0-9]+]]:gr16alloc = ADD_rr %0, killed [[Y:%[0-9]+]], implicit-def dead $psw
; MIR-NEXT:  [[A:%[0-9]+]]:gr16alloc = ADD_ir [[X]], 1, implicit-def dead $psw
; MIR-NEXT:  [[S:%[0-9]+]]:gr16alloc = MOVB_rr killed [[A]], implicit-def dead $psw
  %a = add i16 %x, %y
  %t = trunc i16 %a to i8
  %r = add i8 %t, 1
  %s = sext i8 %r to i16
  ret i16 %s
}

; --- слово из памяти и его байт --------------------------------------------
; «trunc (load i16)» — слово читается СЛОВОМ («mov @R0, R0», НЕ movb):
; усечение продвинутого значения тождество, anyext-сужение запрещено.

define i8 @trunc_w(ptr %p) nounwind {
; CHECK-LABEL: trunc_w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: trunc_w:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
; В MIR слово из памяти: anyext-сужение запрещено — во всей функции
; trunc_w нет MOVB (слово читается MOV_rm; NOT между двумя метками
; покрывает весь блок); точное сужение sextload разрешено — sext_w:
; В MIR байт, MOVB_rm (s8).
; MIR-LABEL: name: trunc_w
; MIR-NOT:   MOVB
; MIR-LABEL: name: sext_w
; MIR:       %0:gr16alloc = COPY $r0
; MIR-NEXT:  [[B:%[0-9]+]]:gr16alloc = MOVB_rm 1, %0, 0, implicit-def dead $psw :: (load (s8) from %ir.p, align 2)
; MIR-NEXT:  $r0 = COPY [[B]]
; В asm то же: «trunc (load i16)» — слово, во всём блоке нет movb.
; NOW-LABEL: trunc_w:
; NOW-NOT:   movb
; NOW-LABEL: sext_w:
  %w = load i16, ptr %p
  %t = trunc i16 %w to i8
  ret i8 %t
}

; А точное сужение со знаком — одна MOVB: «movb @R0, R0».

define i16 @sext_w(ptr %p) nounwind {
; CHECK-LABEL: sext_w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    movb @R0, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sext_w:
; OPT:       ; %bb.0:
; OPT-NEXT:    movb @R0, R0
; OPT-NEXT:    rts PC
  %w = load i16, ptr %p
  %t = trunc i16 %w to i8
  %s = sext i8 %t to i16
  ret i16 %s
}

; --- alloca i8 на -O0: запись и чтение байта кадра ------------------------
; «movb 4(SP), R1; movb R1, -2(SP); movb -2(SP), R0; add #1, R0;
;  movb R0, -2(SP); movb -2(SP), R0» (слот байтовый, кадр выровнен — SP
; остаётся чётным).

define i8 @alloca8(i8 %x) nounwind {
; CHECK-LABEL: alloca8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    movb R0, 1(SP)
; CHECK-NEXT:    movb 1(SP), R0
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    movb R0, 1(SP)
; CHECK-NEXT:    movb 1(SP), R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: alloca8:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    movb R0, 1(SP)
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    rts PC
; В MIR слот alloca — объект кадра, пишется байтом MOVB_mr (режим 60):
; MIR-LABEL: name: alloca8
; MIR:       [[I:%[0-9]+]]:gr16alloc = ADD_ir %0, 1, implicit-def dead $psw
; MIR-NEXT:  MOVB_mr 6, %stack.0.a, 0, [[I]], implicit-def dead $psw :: (store (s8) into %ir.a)
  %a = alloca i8
  store i8 %x, ptr %a
  %v = load i8, ptr %a
  %r = add i8 %v, 1
  store i8 %r, ptr %a
  %w = load i8, ptr %a
  ret i8 %w
}

; Байты (round-trip; из реального objdump): MOVB — код операции 11SSDD,
; слово MOV — 01SSDD: «mov @R0, R0» = 00 12, «movb @R0, R0» = 00 92.
; OBJ: <ldsx_g>:
; OBJ: c0 97 00 00   movb @{{#?}}0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g8
; OBJ: <ldsx_p>:
; OBJ: 00 92         movb @R0, R0
; OBJ: <ldsx_off>:
; OBJ: 00 9c 03 00   movb 3(R0), R0
; OBJ: <ldzx_p>:
; OBJ: 00 92         movb @R0, R0
; OBJ-NEXT: c0 45 00 ff   bic #177400, R0
; OBJ: <st_g_cb>:
; OBJ: df 95 c8 00 00 00     movb #310, @{{#?}}0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g8
; OBJ: <st_p_c>:
; OBJ: c8 95 07 00   movb #7, @R0
; OBJ: <st_p_r>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ-NEXT: 48 90         movb R1, @R0
; OBJ: <st_arr>:
; OBJ: df 95 09 00 00 00     movb #11, @{{#?}}0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 arr8+0x2
; OBJ: <rmw_inc>:
; OBJ: 01 92         movb @R0, R1
; OBJ-NEXT: c1 65 01 00   add #1, R1
; OBJ-NEXT: 48 90         movb R1, @R0
; OBJ: <trunc_w>:
; OBJ: 00 12         mov @R0, R0
; OBJ: <sext_w>:
; OBJ: 00 92         movb @R0, R0
