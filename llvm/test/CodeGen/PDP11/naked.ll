; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

; CHECK-LABEL: nk:
; CHECK:      ; %bb.0:
; CHECK-NEXT: ;APP
; CHECK-NEXT: nop
; CHECK-NEXT: ;NO_APP
; CHECK-NEXT: rts PC
;
; naked (§7.9): пролог/эпилог пустые — ни сохранений CSR, ни CFI-смещений.
; CHECK-NOT:  -(SP)
; CHECK-NOT:  .cfi_offset
define void @nk() naked {
  call void asm sideeffect "nop", ""()
  ret void
}

; CHECK-LABEL: nkc:
; CHECK:      ;APP
; CHECK-NEXT: jsr PC, ext
; CHECK-NEXT: ;NO_APP
; CHECK-NEXT: rts PC
declare void @ext()
define void @nkc() naked {
  call void asm sideeffect "jsr PC, ext", ""()
  ret void
}

; OBJ: <nk>:
; OBJ: a0 00         nop
; OBJ: 87 00         rts PC
; OBJ: <nkc>:
; OBJ: 87 00         rts PC
