; ШАГ E3.2 (PDP11-STATE.md §4): ЛОГИКА i16 — and, xor, not, bswap.
;
; Механика (журнал §20):
;   * команды AND в наборе нет: «x & y» = «x & ~(~y)» — «COM t; BIC t, x»
;     (t — копия y). Двухинструкционная селекция — псевдо AND_rr с
;     usesCustomInserter (EmitInstrWithCustomInserter, как SELECT_cg);
;     копии вставляет TwoAddressInstructionPass, убирает коалесцер (-O2)
;     и RegAllocFast по dead-копии (-O0) — «com; bic» вплотную;
;   * «and x, c» = «bic #~c, x»: маску инвертирует SDNodeXForm (канон ARM
;     so_imm_not). Маска печатается БЕЗЗНАКОВО (0..177777), как в ТЗ
;     (§7.4: «BIC #177400,R»): 255 → #177400, 1 → #177776, 32767 → #100000;
;   * «xor x, y» = «xor Rsrc, Rdst» (двухадресная форма XOR_rr); источник-
;     константа требует регистра (формат F3: RegOp + GenOp) — псевдо XOR_ir
;     с кастом-вставкой «MOV #imm, t; XOR t, x»; «xor x, −1» — узел not →
;     COM_r (PatFrag специфичнее общих xor-паттернов);
;   * llvm.bswap.i16 → SWAB_r;
;   * i32/i64 and/or/xor — генерик-расщепление пословно (по слову на
;     операцию), константы инвертируются в каждом слове отдельно;
;   * BIT-паттерны «cmp (and x,y), 0» не изменились: одноразовое and
;     поглощается узлом CMP (bit), многоразовое считается один раз
;     («com; bic»), а флаги ставит TST (предикат hasOneUse у and_su).
;
; Побочно начинают работать (ранее — «Cannot select: and/xor/bswap»):
;   * zext i8→i16 от усечённого значения (DAGCombiner: and x, 255);
;   * маски i1 (and над zeroext-аргументами);
;   * fneg/fabs soft-float — xor/and со знаковым битом СТАРШЕГО слова;
;   * VLA нечётного размера: «(size + 1) & −2» → «add #1; bic #1».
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
; Критерий шага — MIR сразу после ISel: and reg,reg = ровно «COM; BIC»,
; копий-циклов нет (PDP11-STATE.md §5 п.54); tied-операнды двухадресных
; форм здесь ещё разные vreg (выравнивает TwoAddressInstructionPass).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @llvm.bswap.i16(i16)
declare float @llvm.fabs.f32(float)

; --- and: регистр, регистр → «COM t; BIC t, x»
define i16 @and_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: and_rr:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: com R1
; CHECK-NEXT: bic R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: and_rr:
; OPT:       mov R1, -(SP)
; OPT-NEXT:  mov 4(SP), R1
; OPT-NEXT:  com R1
; OPT-NEXT:  bic R1, R0
; OPT-NEXT:  mov (SP)+, R1
; OPT-NEXT:  rts PC
;
; В MIR после ISel: COM сразу за ним BIC (MIR-NEXT), приёмник BIC — копия x,
; источник — COM от y (y — второй аргумент, слово стека; -O2).
; MIR-LABEL: name: and_rr
; MIR:           %0:gr16alloc = COPY $r0
; MIR:           [[Y:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0,
; MIR-NEXT:      [[T:%[0-9]+]]:gr16alloc = COM_r [[Y]], implicit-def $psw
; MIR-NEXT:      [[D:%[0-9]+]]:gr16alloc = BIC_rr %0, [[T]], implicit-def $psw
; MIR-NEXT:      $r0 = COPY [[D]]
; MIR-NEXT:      RET implicit $r0
; Копий-циклов (замкнутое «X = COPY/MOV_rr X», §5 п.54) нет.
; MIR-NOT:       [[X:%[0-9]+]]:gr16alloc = COPY [[X]]
; MIR-NOT:       [[X:%[0-9]+]]:gr16alloc = MOV_rr [[X]]
  %r = and i16 %a, %b
  ret i16 %r
}

; --- and: регистр, константа → «bic #~c» (маска беззнаковая)
define i16 @and_ri_255(i16 %a) nounwind {
; CHECK-LABEL: and_ri_255:
; CHECK:      bic #177400, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: and_ri_255:
; OPT:        bic #177400, R0
; OPT-NEXT:   rts PC
  %r = and i16 %a, 255
  ret i16 %r
}
define i16 @and_ri_1(i16 %a) nounwind {
; CHECK-LABEL: and_ri_1:
; CHECK:      bic #177776, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: and_ri_1:
; OPT:        bic #177776, R0
; OPT-NEXT:   rts PC
  %r = and i16 %a, 1
  ret i16 %r
}
define i16 @and_ri_7fff(i16 %a) nounwind {
; 32767 = 0x7FFF → инверсия 0x8000 = #100000.
; CHECK-LABEL: and_ri_7fff:
; CHECK:      bic #100000, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: and_ri_7fff:
; OPT:        bic #100000, R0
; OPT-NEXT:   rts PC
  %r = and i16 %a, 32767
  ret i16 %r
}
define i16 @and_ri_ff00(i16 %a) nounwind {
; 0xFF00 (в IR — −256) → инверсия 0x00FF = #377.
; CHECK-LABEL: and_ri_ff00:
; CHECK:      bic #377, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: and_ri_ff00:
; OPT:        bic #377, R0
; OPT-NEXT:   rts PC
  %r = and i16 %a, -256
  ret i16 %r
}

; --- and с уже инвертированным операндом (форма E2.3): «x & ~y» = BIC без COM
define i16 @and_not_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: and_not_rr:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: bic R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: and_not_rr:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   bic R1, R0
; OPT-NEXT:   mov (SP)+, R1
; OPT-NEXT:   rts PC
  %n = xor i16 %b, -1
  %r = and i16 %a, %n
  ret i16 %r
}

; --- or (формы E2.3) — для полноты and-or-xor
define i16 @or_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: or_rr:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: bis R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: or_rr:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   bis R1, R0
; OPT-NEXT:   mov (SP)+, R1
; OPT-NEXT:   rts PC
  %r = or i16 %a, %b
  ret i16 %r
}
define i16 @or_ri(i16 %a) nounwind {
; 510 = 0o776.
; CHECK-LABEL: or_ri:
; CHECK:      bis #776, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: or_ri:
; OPT:        bis #776, R0
; OPT-NEXT:   rts PC
  %r = or i16 %a, 510
  ret i16 %r
}

; --- xor: регистр, регистр → «xor Rsrc, Rdst»
define i16 @xor_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: xor_rr:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: xor R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: xor_rr:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   xor R1, R0
; OPT-NEXT:   mov (SP)+, R1
; OPT-NEXT:   rts PC
  %r = xor i16 %a, %b
  ret i16 %r
}

; --- xor: регистр, константа → «MOV #imm, t; XOR t, x» (источник XOR —
; только регистр). 100 = 0o144.
define i16 @xor_ri(i16 %a) nounwind {
; CHECK-LABEL: xor_ri:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov #144, R1
; CHECK-NEXT: xor R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: xor_ri:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov #144, R1
; OPT-NEXT:   xor R1, R0
; OPT-NEXT:   mov (SP)+, R1
; OPT-NEXT:   rts PC
;
; В MIR после ISel: XOR_ir раскрыт в MOV_ir + XOR_rr (dst и tied-src —
; разные vreg: SSA-фаза, выравнивает TwoAddressInstructionPass).
; MIR-LABEL: name: xor_ri
; MIR:           %0:gr16alloc = COPY $r0
; MIR-NEXT:      [[T:%[0-9]+]]:gr16alloc = MOV_ir 100, implicit-def $psw
; MIR-NEXT:      [[D:%[0-9]+]]:gr16alloc = XOR_rr %0, [[T]], implicit-def $psw
; MIR-NEXT:      $r0 = COPY [[D]]
  %r = xor i16 %a, 100
  ret i16 %r
}

; --- not («xor x, −1») → COM
define i16 @not_r(i16 %a) nounwind {
; CHECK-LABEL: not_r:
; CHECK:      com R0
; CHECK-NEXT: rts PC
; OPT-LABEL: not_r:
; OPT:        com R0
; OPT-NEXT:   rts PC
  %r = xor i16 %a, -1
  ret i16 %r
}

; --- bswap i16 → SWAB
define i16 @bswap16(i16 %a) nounwind {
; CHECK-LABEL: bswap16:
; CHECK:      swab R0
; CHECK-NEXT: rts PC
; OPT-LABEL: bswap16:
; OPT:        swab R0
; OPT-NEXT:   rts PC
  %r = call i16 @llvm.bswap.i16(i16 %a)
  ret i16 %r
}

; --- побочно: zext i8 → and x, 255
define i16 @zext_i8(i16 %x) nounwind {
; CHECK-LABEL: zext_i8:
; CHECK:      bic #177400, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: zext_i8:
; OPT:        bic #177400, R0
; OPT-NEXT:   rts PC
  %t = trunc i16 %x to i8
  %z = zext i8 %t to i16
  ret i16 %z
}

; --- побочно: маска i1 (аргументы zeroext — старшие биты специфицированы)
define i1 @and_i1(i1 zeroext %a, i1 zeroext %b) nounwind {
; CHECK-LABEL: and_i1:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: com R1
; CHECK-NEXT: bic R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: and_i1:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   com R1
; OPT-NEXT:   bic R1, R0
; OPT-NEXT:   mov (SP)+, R1
; OPT-NEXT:   rts PC
  %r = and i1 %a, %b
  ret i1 %r
}

; --- cmp (and x,y), 0: одноразовое and поглощается узлом CMP → BIT
define i16 @br_bit_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: br_bit_rr:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: bit R0, R1
; CHECK-NEXT: beq .LBB
; CHECK:      mov #1, R0
; CHECK:      mov #0, R0
; OPT-LABEL: br_bit_rr:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   bit R0, R1
; OPT-NEXT:   beq .LBB
; OPT:        mov #1, R0
; OPT:        mov #0, R0
entry:
  %m = and i16 %a, %b
  %c = icmp ne i16 %m, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}
define i16 @br_bit_ri(i16 %a) nounwind {
; CHECK-LABEL: br_bit_ri:
; CHECK:      bit #377, R0
; CHECK-NEXT: beq .LBB
; OPT-LABEL: br_bit_ri:
; OPT:        bit #377, R0
; OPT-NEXT:   beq .LBB
entry:
  %m = and i16 %a, 255
  %c = icmp ne i16 %m, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; --- многоразовое and в cmp: значение считается один раз («com; bic»),
; флаги ставит TST (без hasOneUse у and_su BIT поглотил бы узел, а значение
; всё равно считалось бы заново)
define i16 @br_and_multi(i16 %a, i16 %b) nounwind {
; -O0: %m живо через ветвь — кадр 2 байта («tst -(SP)»), аргумент в 6(SP),
; spill/reload значения; укладка блоков инвертирует ветвь (beq на ложную).
; CHECK-LABEL: br_and_multi:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: mov 6(SP), R1
; CHECK-NEXT: com R1
; CHECK-NEXT: bic R1, R0
; CHECK-NEXT: mov R0, 0(SP)
; CHECK-NEXT: tst R0
; CHECK-NEXT: beq .LBB
; CHECK:      br .LBB
; CHECK:      mov 0(SP), R0
; CHECK:      rts PC
; CHECK:      mov #0, R0
; CHECK:      rts PC
; OPT-LABEL: br_and_multi:
; OPT:        mov R1, -(SP)
; OPT-NEXT:   mov 4(SP), R1
; OPT-NEXT:   com R1
; OPT-NEXT:   bic R1, R0
; OPT-NEXT:   tst R0
; OPT-NEXT:   beq .LBB
; OPT:        mov #0, R0
entry:
  %m = and i16 %a, %b
  %c = icmp ne i16 %m, 0
  br i1 %c, label %t, label %f
t:
  ret i16 %m
f:
  ret i16 0
}

; --- i32/i64: генерик-расщепление пословно
define i32 @and_i32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: and_i32:
; CHECK:      com R
; CHECK-NEXT: bic R{{[0-5]}}, R
; CHECK:      com R
; CHECK-NEXT: bic R{{[0-5]}}, R
; CHECK-NOT:  jsr PC,
; OPT-LABEL: and_i32:
; OPT:        mov R2, -(SP)
; OPT-NEXT:   mov 10(SP), R1
; OPT-NEXT:   mov 4(SP), R0
; OPT-NEXT:   com R1
; OPT-NEXT:   bic R1, R0
; OPT-NEXT:   mov 12(SP), R2
; OPT-NEXT:   mov 6(SP), R1
; OPT-NEXT:   com R2
; OPT-NEXT:   bic R2, R1
; OPT-NEXT:   mov (SP)+, R2
; OPT-NEXT:   rts PC
  %r = and i32 %a, %b
  ret i32 %r
}
define i32 @or_i32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: or_i32:
; CHECK-COUNT-2: bis R{{[0-5]}}, R
; CHECK-NOT:  jsr PC,
; OPT-LABEL: or_i32:
; OPT-COUNT-2: bis R{{[0-5]}}, R
; OPT-NOT:    jsr PC,
  %r = or i32 %a, %b
  ret i32 %r
}
define i32 @xor_i32(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: xor_i32:
; CHECK-COUNT-2: xor R{{[0-5]}}, R
; CHECK-NOT:  jsr PC,
; OPT-LABEL: xor_i32:
; OPT-COUNT-2: xor R{{[0-5]}}, R
; OPT-NOT:    jsr PC,
  %r = xor i32 %a, %b
  ret i32 %r
}
define i32 @and_i32_ri(i32 %a) nounwind {
; 0x00FF00FF = 16711935: в каждом слове — «and 255» → «bic #177400»
; (константу расщепляет generic-легализатор: lo = and 255, hi = and 255).
; На -O2 слово стекового аргумента сужается до байтовой загрузки (E3.6:
; shouldReduceLoadWidth разрешает точное сужение «and (load i16), 255» →
; zextload i8, действие Expand дорастит маску): «movb 2(SP), R0» вместо
; «mov» — цена та же (2 команды, 6 байт), семантика та же.
; CHECK-LABEL: and_i32_ri:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: mov 2(SP), R0
; CHECK-NEXT: bic #177400, R0
; CHECK-NEXT: bic #177400, R1
; CHECK-NOT:  jsr PC,
; OPT-LABEL: and_i32_ri:
; OPT:        movb 2(SP), R0
; OPT-NEXT:   bic #177400, R0
; OPT-NEXT:   movb 4(SP), R1
; OPT-NEXT:   bic #177400, R1
; OPT-NEXT:   rts PC
  %r = and i32 %a, 16711935
  ret i32 %r
}
define i32 @not_i32(i32 %a) nounwind {
; CHECK-LABEL: not_i32:
; CHECK-COUNT-2: com R
; OPT-LABEL: not_i32:
; OPT-COUNT-2: com R
  %r = xor i32 %a, -1
  ret i32 %r
}
define i64 @and_i64(i64 %a, i64 %b) nounwind {
; Пары «com; bic» чередуются с пересылками слов — счётчики по DAG
; (CHECK-COUNT ищет от предыдущего совпадения: за четвёртым com следует
; только один bic — §5 п.88).
; CHECK-LABEL: and_i64:
; CHECK-DAG-COUNT-4: com R{{[0-5]}}$
; CHECK-DAG-COUNT-4: bic R{{[0-5]}}, R{{[0-5]}}$
; CHECK-NOT:  jsr PC,
; OPT-LABEL: and_i64:
; OPT-DAG-COUNT-4: com R{{[0-5]}}$
; OPT-DAG-COUNT-4: bic R{{[0-5]}}, R{{[0-5]}}$
; OPT-NOT:    jsr PC,
  %r = and i64 %a, %b
  ret i64 %r
}
define i64 @xor_i64(i64 %a, i64 %b) nounwind {
; CHECK-LABEL: xor_i64:
; CHECK-COUNT-4: xor R{{[0-5]}}, R
; CHECK-NOT:  jsr PC,
; OPT-LABEL: xor_i64:
; OPT-COUNT-4: xor R{{[0-5]}}, R
; OPT-NOT:    jsr PC,
  %r = xor i64 %a, %b
  ret i64 %r
}

; --- побочно: soft-float fneg/fabs — знак в СТАРШЕМ слове (R1 для f32):
; fneg = «xor #100000» (источник XOR — регистр: mov #-100000, t; xor t, hi),
; fabs = «and #77777» = «bic #100000, hi»
define float @fneg_f32(float %a) nounwind {
; CHECK-LABEL: fneg_f32:
; CHECK:      mov #-100000, R{{[0-5]}}
; CHECK-NEXT: xor R{{[0-5]}}, R{{[0-5]}}
; CHECK-NOT:  jsr PC,
; OPT-LABEL: fneg_f32:
; OPT:        mov #-100000, R{{[0-5]}}
; OPT-NEXT:   xor R{{[0-5]}}, R{{[0-5]}}
; OPT-NOT:    jsr PC,
  %r = fneg float %a
  ret float %r
}
define float @fabs_f32(float %a) nounwind {
; CHECK-LABEL: fabs_f32:
; CHECK:      bic #100000, R1
; CHECK-NOT:  jsr PC,
; OPT-LABEL: fabs_f32:
; OPT:        bic #100000, R1
; OPT-NOT:    jsr PC,
  %r = call float @llvm.fabs.f32(float %a)
  ret float %r
}

; --- побочно: VLA нечётного размера — «(size + 1) & −2» → «add #1; bic #1»
; (до E3.2 — «Cannot select: and»)
define i16 @vla_odd(i16 %n) nounwind {
; CHECK-LABEL: vla_odd:
; CHECK:      add #1, R2
; CHECK-NEXT: bic #1, R2
; CHECK:      sub R2, R1
; OPT-LABEL: vla_odd:
; OPT:        add #1, R1
; OPT-NEXT:   bic #1, R1
; OPT-NEXT:   mov SP, R2
; OPT-NEXT:   sub R1, R2
  %p = alloca i8, i16 %n, align 2
  ret i16 %n
}

; Round-trip (§6.2): кодирование форм, вышедших из CodeGen (строки —
; в порядке объектного файла). SS=27 — режим 2 (автоинкремент) по R7=PC:
; поле 010111, 04SSDD → 0o045700 = c0 45, затем доп. слово маски.
;   com R1 = 0051DD → 0o005101;  bic R1,R0 = 0o041000 → 40 40;
;   bic #177400,R0 → c0 45 00 ff;  #177776 → fe ff;  #100000 → 00 80;
;   #377 → ff 00;  xor R1,R0 = 074RDD → 0o074100 → 40 78;
;   com R0 → 40 0a;  swab R0 = 0003DD → 0o000300 → c0 00.
; OBJ: 41 0a         com R1
; OBJ: 40 40         bic R1, R0
; OBJ: c0 45 00 ff   bic #177400, R0
; OBJ: c0 45 fe ff   bic #177776, R0
; OBJ: c0 45 00 80   bic #100000, R0
; OBJ: c0 45 ff 00   bic #377, R0
; OBJ: 40 78         xor R1, R0
; OBJ: 40 0a         com R0
; OBJ: c0 00         swab R0
