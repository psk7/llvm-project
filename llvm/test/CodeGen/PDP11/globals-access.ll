; Шаг E2.4 (PDP11-STATE.md §4): доступ к глобальным i16. LowerGlobal-
; Address заворачивает адрес в PDP11ISD::Wrapper (§7.4); под load/store
; SelectAddr сворачивает его в АБСОЮТНЫЙ режим @#A (режим 3 через PC,
; non-PIC; PIC-относительный «A» режимом 67 — §14.3/E7),.materializa-
; ция адреса как значения — «#sym» (режим 27, тест E2.3 globals.ll).
; Здесь: MOV_rm/MOV_mr/MOV_im с глобальным приёмником/источником.
;
; two — ДВА одновременно живых значения: R1 (callee-saved, CSR-набор
; §7.2) spillsся дефолтным механизмом PEI (слот кадра + MOV_mr/MOV_rm)
; — ограничение E2.3 «≥2 живых → fatal» снято; пролог выделяет кадр
; «SUB #2,SP» (минимум E2.4, §7.3; PUSH-форма CSR — E2.6).
;
; Замечания о выводе:
;  * 42₁₀ = 52₈, 512₁₀ = 1000₈ (восьмеричная печать §6.4);
;  * в obj-дампе релокации показаны нулями (без линковки).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

@g = global i16 5

define i16 @gload() {
  %v = load i16, ptr @g
  ret i16 %v
}

define void @gstore(i16 %x) {
  store i16 %x, ptr @g
  ret void
}

define void @gconst() {
  store i16 42, ptr @g
  ret void
}

; Голая КОНСТАНТА как адрес (§9.1: «@#A — константа или глобальный
; адрес в non-PIC»).
define i16 @pk() {
  %q = inttoptr i16 512 to ptr
  %v = load i16, ptr %q
  ret i16 %v
}

define i16 @two(i16 %x) {
  %v = load i16, ptr @g
  %a = add i16 %v, %x
  %b = add i16 %a, %v
  ret i16 %b
}

; CHECK: gload:
; CHECK: mov @#g, R0
; CHECK: rts PC

; CHECK: gstore:
; CHECK: mov R0, @#g
; CHECK: rts PC

; CHECK: gconst:
; CHECK: mov #52, @#g
; CHECK: rts PC

; CHECK: pk:
; CHECK: mov @#1000, R0
; CHECK: rts PC

; callee-saved R1 — PUSH/POP-формой (E2.6, §7.3): «mov R1,-(SP)» /
; «mov (SP)+,R1»; CFI: .cfi_def_cfa_offset за каждым изменением SP,
; .cfi_offset R1, -2 (слот сразу под адресом возврата), .cfi_restore.
; CHECK: two:
; CHECK: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK: mov @#g, R1
; CHECK: add R1, R1
; CHECK: add R1, R0
; CHECK: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK: rts PC

; Объектный round-trip (§1.3): mov @#g,R0 = 01SSDD, SS=37 → 0o017400:
;   c0 17 00 00;  mov R0,@#g = 0o010037 → 1f 10 00 00;
;   mov #52,@#g = SS=27,DD=37 → 0o125737: df 15 2a 00 00 00 (6 байт:
;   доп. слова #52 затем @#);  mov @#1000,R0 = c0 17 00 02;
;   spill: mov R1,0(SP) = 76 10 00 00;  add R1,R1 = 41 60;
;   add R1,R0 = 40 60;  reload: mov 0(SP),R1 = 81 1d 00 00.
; OBJ: c0 17 00 00
; OBJ: 87 00
; OBJ: 1f 10 00 00
; OBJ: 87 00
; OBJ: df 15 2a 00 00 00
; OBJ: 87 00
; OBJ: c0 17 00 02
; OBJ: 87 00
; OBJ: 66 10
; OBJ: c1 17 00 00
; OBJ: 41 60
; OBJ: 40 60
; OBJ: 81 15
; OBJ: 87 00
