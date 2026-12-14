; Шаг E2.5 (PDP11-STATE.md §4): штатный BranchRelaxation (§12) —
; включён в addPreEmitPass (legacy) и addPreEmitPass нового
; пайплайна. Диапазон Bcc/BR: смещение 8 бит со знаком в словах от
; PC+2 (§1.3) — дальняя условная ветвь разворачивается проходом в
; «B!cc → сосед; BR/JMP», дальняя безусловная — JMP_cg (insertIndirect-
; Branch, rel 67).
;
; Критерий: дальний Bcc расширен, код собрался, objdump корректен.
; Блок «big» — 70×«mov #1,@#g1» (по 6 байт, §6.2) ≈ 420 байт — за
; пределами ±256. Цели в objdump печатаются ВОСЬМЕРИЧНО (§6.4).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

@g1 = global i16 0
@g2 = global i16 0

; Дальняя УСЛОВНАЯ ветвь: проход инвертирует условие
; (reverseBranchCondition, §12) и ставит «B!cc .+близко; JMP дальний»
; — BR внутри также вне ±256, поэтому безусловная часть — JMP_cg.
; (slt(a,5): EmitCMP свопнул константу в источник → sgt(5,a)→BGT;
; инверсия укладки → BLE на ложный блок: 5≤a ⇔ a≥5.)
define i16 @farbcc(i16 %a) {
; CHECK-LABEL: farbcc:
; CHECK: cmp #5, R0
; CHECK-NEXT: ble .LBB0_1
; CHECK: jmp .LBB0_2
entry:
  %c = icmp slt i16 %a, 5
  br i1 %c, label %t, label %big
big:
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  store volatile i16 1, ptr @g1
  br label %t
t:
  ret i16 7
}

; Дальняя БЕЗУСЛОВНАЯ ветвь: задняя грань цикла через 420-байтное
; тело — BR_cg вне диапазона → JMP_cg (rel 67; байты ниже — слово
; 000167 + доп. слово со знаком).
define i16 @farbr(i16 %a) {
; CHECK-LABEL: farbr:
; CHECK: br .LBB1_1
; CHECK: br .LBB1_2
; CHECK: jmp .LBB1_1
entry:
  br label %w
w:
  %v = load volatile i16, ptr @g2
  br label %body
body:
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  store volatile i16 2, ptr @g2
  br label %w
}

; Round-trip: дальняя условная пара «ble .LBB0_1; jmp .LBB0_2»
; (003400+off и 000167+слово) и задняя грань «jmp» (отрицательное
; доп. слово). Цели — восьмеричные метки блоков.
; OBJ: cmp
; OBJ: ble {{[0-9]+}} <farbcc
; OBJ: jmp {{[0-9]+}} <farbcc
; OBJ: jmp {{[0-9]+}} <farbr
