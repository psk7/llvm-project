; Шаг E2.4 (PDP11-STATE.md §4): load/store i16 через CodeGen-формы
; MOV_rm/MOV_mr/MOV_im (PDP11InstrCodeGen.td) и ComplexPattern addr
; (SelectAddr): локалы — X(SP) (режим 6, база FrameIndex — устраняет
; eliminateFrameIndex §7.3), указатель в регистре — (R) (режим 1 при
; Disp==0). Пролог выделяет кадр «SUB #n,SP» (минимум E2.4, §7.3) —
; без него X(SP)-смещения указывали бы в кадр вызывающего.
;
; RUN на -O0: хранит alloca-объекты и спилы честным путём (на -O2
; DAGCombiner сворачивает пары store/load).
;
; Замечания о выводе:
;  * константы восьмеричные (InstPrinter E1, §6.4): 7 = #7;
;  * «@R0» = «(R0)» — режим 1 (синонимы §1.2);
;  * смещение слота после SUB #2: alloca в -4, +2 (адрес возврата)
;    +2 (StackSize) → 0(SP).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

; Константа → локал: MOV_im («MOV #imm,X(SP)»), затем MOV_rm.
define i16 @l0() {
  %p = alloca i16
  store i16 7, ptr %p
  %v = load i16, ptr %p
  ret i16 %v
}

; Аргумент → локал → арифметика: MOV_mr + MOV_rm + ADD_ir.
define i16 @l1(i16 %x) {
  %p = alloca i16
  store i16 %x, ptr %p
  %v = load i16, ptr %p
  %s = add i16 %v, 3
  ret i16 %s
}

; Загрузка через указатель-аргумент: режим 1 «(R)» без доп. слова.
define i16 @pl(i16 %p) {
  %q = inttoptr i16 %p to ptr
  %v = load i16, ptr %q
  ret i16 %v
}

; Запись константы через указатель: «MOV #imm,(R)».
define void @ps(i16 %p) {
  %q = inttoptr i16 %p to ptr
  store i16 7, ptr %q
  ret void
}

; Кадр ровно в 2 байта (E2.6): «tst -(SP)» / «tst (SP)+» (§7.3) — короче
; «sub/add #2,SP»; CFI: CFA уходит на слово и возвращается.
; CHECK: l0:
; CHECK: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK: mov #7, 0(SP)
; CHECK: mov 0(SP), R0
; CHECK: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK: rts PC

; CHECK: l1:
; CHECK: tst -(SP)
; CHECK: mov R0, 0(SP)
; CHECK: mov 0(SP), R0
; CHECK: add #3, R0
; CHECK: tst (SP)+
; CHECK: rts PC

; CHECK: pl:
; CHECK: mov @R0, R0
; CHECK: rts PC

; CHECK: ps:
; CHECK: mov #7, @R0
; CHECK: rts PC

; Объектный round-trip (§1.3): sub #2,SP = 0o166505 → c6 e5 02 00;
;   mov #7,0(SP) = 01SSDD, SS=27,DD=66 → 0o125766: f6 15 07 00 00 00
;   (доп. слова: #7 затем 0); mov 0(SP),R0 = 0o015660 → 80 1d 00 00;
;   mov R0,0(SP) = 0o010066 → 36 10 00 00;  add #3,R0 = c0 65 03 00;
;   add #2,SP = c6 65 02 00;  mov @R0,R0 = 00 12;  mov #7,@R0 → c8 15 07 00;
;   rts PC = 87 00.
; OBJ: e6 0b
; OBJ: f6 15 07 00 00 00
; OBJ: 80 1d 00 00
; OBJ: d6 0b
; OBJ: 87 00
; OBJ: e6 0b
; OBJ: 36 10 00 00
; OBJ: 80 1d 00 00
; OBJ: c0 65 03 00
; OBJ: d6 0b
; OBJ: 87 00
; OBJ: 00 12
; OBJ: 87 00
; OBJ: c8 15 07 00
; OBJ: 87 00
