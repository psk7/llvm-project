; Шаг E2.5 (PDP11-STATE.md §4): условные ветви и сравнения —
; BR_CC-селекция (PDP11ISD::CMP/BR_CC/SELECT_CC, LowerBR_CC/LowerSET_CC/
; LowerSELECT_CC + EmitCMP): CMP/BIT/TST ставят флаги, Bcc_cg ветвит,
; i1 не материализуется (§7.6). setcc-значение и select — ромб
; SELECT_cg (EmitInstrWithCustomInserter). Аргументы — одиночные i16
; (минимальный путь §7.2, полные CC — E2.6), сравнение двух значений
; — через глобал (R0 vs R1 после mov @#g).
;
; Механика (см. журнал §20): ExpandBRCOND видит «сырой» SETCC
; (легализатор обходит пользователей раньше операндов) → BR_CC →
; EmitCMP; константа сворачивается в ИСТОЧНИК «cmp #imm» свопом с
; getSetCCSwappedOperands (нулевые RHS не свопаются — их забирают
; TST/BIT); TargetCC — ОПКОД Bcc_cg (конвенция Cond[0] с E2.3).
; Сравнения с константой каноникализируются DAGCombiner'ом
; (ult(a,5)→ule(a,4), slt(a,100)→sgt(99,a) и т.п.) — immediates
; ниже ВОСЬМЕРИЧНЫЕ (§6.4): 4, 6, 143=99, 377=255, 13=11.
;
; Оба пайплайна llc; MachineVerifier — в каждом RUN; round-trip —
; llvm-objdump.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

@g = global i16 4

; if: знаковое slt с глобалом → CMP_rr; укладка блоков инвертирует
; в BGE на ложную ветвь + BR (канон if/else, §12).
define i16 @if_slt(i16 %a) {
; CHECK-LABEL: if_slt:
; CHECK: mov @#g, R1
; CHECK: cmp R0, R1
; CHECK-NEXT: bge .LBB
; CHECK: br .LBB
entry:
  %gv = load i16, ptr @g
  %c = icmp slt i16 %a, %gv
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; if: беззнаковое ult с константой (комбинер: ult(a,5)→ule(a,4),
; своп → uge(4,a)) → CMP_ir + BCS (заём) на ложную ветвь.
define i16 @if_ult_c(i16 %a) {
; CHECK-LABEL: if_ult_c:
; CHECK: cmp #4, R0
; CHECK-NEXT: bcs .LBB
; CHECK: br .LBB
entry:
  %c = icmp ult i16 %a, 5
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; if: беззнаковое ugt (комбинер → uge(a,6) → своп ule(6,a)) → BHI.
define i16 @if_ugt_c(i16 %a) {
; CHECK-LABEL: if_ugt_c:
; CHECK: cmp #6, R0
; CHECK-NEXT: bhi .LBB
; CHECK: br .LBB
entry:
  %c = icmp ugt i16 %a, 5
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; eq с нулём → TST + BNE на ложную ветвь (§7.6 «CMP/TST + Bcc»).
define i16 @if_eq0(i16 %a) {
; CHECK-LABEL: if_eq0:
; CHECK: tst R0
; CHECK-NEXT: bne .LBB
; CHECK: br .LBB
entry:
  %c = icmp eq i16 %a, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; ne с нулём → TST + BEQ.
define i16 @if_ne0(i16 %a) {
; CHECK-LABEL: if_ne0:
; CHECK: tst R0
; CHECK-NEXT: beq .LBB
; CHECK: br .LBB
entry:
  %c = icmp ne i16 %a, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; Тест битов: «icmp ne (and x,M),0» → BIT_ir без загрузки в регистр
; (§9.1; 255 печатается восьмеричным 377).
define i16 @if_bit(i16 %a) {
; CHECK-LABEL: if_bit:
; CHECK: bit #377, R0
; CHECK-NEXT: beq .LBB
; CHECK: br .LBB
entry:
  %m = and i16 %a, 255
  %c = icmp ne i16 %m, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; Тест битов регистрами: BIT_rr.
define i16 @if_bit_rr(i16 %a) {
; CHECK-LABEL: if_bit_rr:
; CHECK: mov @#g, R1
; CHECK: bit R0, R1
; CHECK-NEXT: bne .LBB
; CHECK: br .LBB
entry:
  %gv = load i16, ptr @g
  %m = and i16 %a, %gv
  %c = icmp eq i16 %m, 0
  br i1 %c, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; &&: короткое замыкание — две условные ветви подряд (комбинер:
; sgt(a,3)→sge(a,4)→своп sle(4,a)→BGT на ложную; slt(a,100)→
; sgt(99,a)→с инверсией BLT).
define i16 @and2(i16 %a) {
; CHECK-LABEL: and2:
; CHECK: cmp #4, R0
; CHECK-NEXT: bgt .LBB
; CHECK: br .LBB
; CHECK: cmp #143, R0
; CHECK-NEXT: blt .LBB
; CHECK: br .LBB
entry:
  %c1 = icmp sgt i16 %a, 3
  br i1 %c1, label %rhs, label %f
rhs:
  %c2 = icmp slt i16 %a, 100
  br i1 %c2, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; ||: короткое замыкание.
define i16 @or2(i16 %a) {
; CHECK-LABEL: or2:
; CHECK: cmp #3, R0
; CHECK-NEXT: blt .LBB
; CHECK: br .LBB
; CHECK: cmp #143, R0
; CHECK-NEXT: blt .LBB
; CHECK: br .LBB
entry:
  %c1 = icmp sgt i16 %a, 3
  br i1 %c1, label %t, label %rhs
rhs:
  %c2 = icmp slt i16 %a, 100
  br i1 %c2, label %t, label %f
t:
  ret i16 1
f:
  ret i16 0
}

; while: обратная грань — BR_cg (§12); sgt(v,0)→свинут sge→BGT.
define i16 @while(i16 %a) {
; CHECK-LABEL: while:
; CHECK: br .LBB
; CHECK: mov @#g, R0
; CHECK: cmp #1, R0
; CHECK-NEXT: bgt .LBB
; CHECK: br .LBB
; CHECK: br .LBB
entry:
  br label %w
w:
  %v = load volatile i16, ptr @g
  %c = icmp sgt i16 %v, 0
  br i1 %c, label %b, label %e
b:
  store volatile i16 %a, ptr @g
  br label %w
e:
  ret i16 0
}

; setcc как значение (§7.6): ромб SELECT_cg — CMP + Bcs (ult по
; заёму; константа уже в источнике — своп не нужен), значения 1/0
; доставляются phi-копиями в БЕЗФЛАГОВЫХ блоках (см. комментарий в
; EmitInstrWithCustomInserter: phi-предок с CMP недопустим — MOV
; ставит N/Z и спилл RegAllocFast стёр бы флаги).
define i16 @scc_ult(i16 %a) {
; CHECK-LABEL: scc_ult:
; CHECK: mov #0
; CHECK: mov #1
; CHECK: cmp #5, R0
; CHECK-NEXT: bcs .LBB
entry:
  %c = icmp ult i16 5, %a
  %z = zext i1 %c to i16
  ret i16 %z
}

; select: ромб SELECT_cg с произвольными значениями (11 = 13₈).
define i16 @select_i16(i16 %a) {
; CHECK-LABEL: select_i16:
; CHECK: mov #13
; CHECK: cmp #7, R0
; CHECK-NEXT: beq .LBB
entry:
  %c = icmp eq i16 %a, 7
  %s = select i1 %c, i16 11, i16 %a
  ret i16 %s
}

; Round-trip (§6.2): TST (0057DD, DD=00), BNE (001000+off), CMP_ir
; (02SSDD, SS=27) — кодирование ветвей и флаговых команд E1.
; OBJ: cmp #4, R0
; OBJ: tst R0
; OBJ: bne
; OBJ: cmp #5, R0
