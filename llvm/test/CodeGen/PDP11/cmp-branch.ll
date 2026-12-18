; The fix of the E2.5 defect: "compare + branch" is ONE pseudo-terminator until the last
; pass before emission (BRCC_rr / BRCC_ir / BRCC_r / BRBIT_rr / BRBIT_ir), so a phi copy
; (PHIElimination inserts them before the FIRST TERMINATOR of the block), a spill of the
; register allocator or a duplicated tail can never land between the compare and its Bcc.
; Before the fix a MOV (it sets N/Z on the PDP-11) got between CMP and Bcc and the branch
; read foreign flags: silently wrong code for any `br` into a block with a PHI (-O0) and
; for select under register pressure (-O1/-O2: Early Tail Duplication removes the "fresh"
; copyT block of the select diamond).
;
; Pinned: the compare and its branch are adjacent (CHECK-NEXT) in every function, and
; every phi copy / spill stands BEFORE the compare; in MIR right after ISel there is no
; separate compare and no separate Bcc (MIR); after the last pass the pair "CMP/BIT/TST +
; Bcc" is back together (EXP). Forms: TST (compare with zero), CMP rr, CMP ir, BIT ir.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Double syntax check: the asm output of llc is assembled by OUR assembler.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; MIR right after ISel: "compare + branch" is a single pseudo-terminator -- no separate
; CMP/TST/BIT, no Bcc_cg. The pass name is the same in both pipelines.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; MIR after the last pass (pdp11-expand-brcc): the pair "compare + Bcc" is back, adjacent.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP

; Encodings (the compare immediately followed by its branch): tst R0 = c0 0b;
; bit #10, R0 = c0 35 08 00; cmp #5, R0 = c0 25 05 00; cmp R0, R1 = 01 20;
; beq/bne/blt/bcs = 09/0a/05/87 followed by the word offset from PC+2
; (octal in the disassembly).
; OBJ: <phi_taken>:
; OBJ: c0 0b         tst R0
; OBJ-NEXT: 09 03         beq 60 <phi_taken+0x30>
; OBJ: <phi_fall>:
; OBJ: c0 0b         tst R0
; OBJ-NEXT: 09 02         bne 154 <phi_fall+0x30>
; OBJ: <phi_slt>:
; OBJ: 01 20         cmp R0, R1
; OBJ-NEXT: 09 05         blt 254 <phi_slt+0x34>
; OBJ: <phi_ult>:
; OBJ: 01 20         cmp R0, R1
; OBJ-NEXT: 09 87         bcs 356 <phi_ult+0x34>
; OBJ: <phi_imm>:
; OBJ: c0 25 05 00   cmp #5, R0
; OBJ-NEXT: 09 03         beq 456 <phi_imm+0x32>
; OBJ: <phi_bits>:
; OBJ: c0 35 08 00   bit #10, R0
; OBJ-NEXT: 09 02         bne 554 <phi_bits+0x32>
; OBJ: <loop_phi>:
; OBJ: 01 20         cmp R0, R1
; OBJ-NEXT: ee 87         bcs 1000 <loop_phi+0x20>
; OBJ: <sel_bits>:
; OBJ: c0 35 08 00   bit #10, R0
; OBJ-NEXT: 0a 02         bne 1350 <sel_bits+0x30>
; OBJ: <sel_imm>:
; OBJ: c0 25 05 00   cmp #5, R0
; OBJ-NEXT: 0a 03         beq 1442 <sel_imm+0x30>
target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0

; a phi on the taken edge of a conditional branch -- the -O0 reproducer of the defect
; (before the fix: "tst R0; mov R0, 4(SP); beq" -- beq read the Z of the mov)

; MIR-LABEL: name: phi_taken
; MIR:       successors: %bb.2(0x40000000), %bb.1(0x40000000)
; MIR-NEXT:  liveins: $r0
; MIR:       %2:gr16alloc = COPY $r0
; MIR-NEXT:  %4:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw
; MIR-NEXT:  %3:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw
; MIR-NEXT:  BRCC_r {{[0-9]+}}, %2, %bb.2, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.1
; In the whole module after ISel there is no separate compare and no separate Bcc:
; every "compare + branch" is a single pseudo-terminator.
; MIR-NOT:   {{^[ \t]+(CMP_rr|CMP_ir|TST_r|BIT_rr|BIT_ir|B(EQ|NE|LT|GE|GT|LE|PL|MI|HI|LOS|VC|VS|CC|CS)_cg)[ \t]}}
; The pair exists again only after the last pass before emission:
; EXP-LABEL: name: phi_taken
; EXP:       TST_r killed $r0, implicit-def $psw
; EXP-NEXT:  BEQ_cg %bb.2, implicit $psw
; EXP-NEXT:  BR_cg %bb.1
define i16 @phi_taken(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_taken:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB0_2
; CHECK-NEXT:    br .LBB0_1
; CHECK-NEXT:  .LBB0_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB0_2
; CHECK-NEXT:  .LBB0_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_taken:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB0_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:  .LBB0_2: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %k = icmp eq i16 %a, 0
  br i1 %k, label %merge, label %other
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; a phi on the fallthrough edge of a conditional branch
define i16 @phi_fall(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_fall:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB1_2
; CHECK-NEXT:    br .LBB1_1
; CHECK-NEXT:  .LBB1_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_2
; CHECK-NEXT:  .LBB1_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_fall:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB1_2
; OPT-NEXT:  ; %bb.1: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB1_2: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %k = icmp eq i16 %a, 0
  br i1 %k, label %other, label %merge
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; signed compare of two registers: two phi copies must precede "cmp; blt"
define i16 @phi_slt(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_slt:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB2_2
; CHECK-NEXT:    br .LBB2_1
; CHECK-NEXT:  .LBB2_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_2
; CHECK-NEXT:  .LBB2_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_slt:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    blt .LBB2_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:  .LBB2_2: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %k = icmp slt i16 %a, %b
  br i1 %k, label %merge, label %other
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; unsigned compare: BCS reads only C (MOV does not touch it -- it was correct before
; the fix as well), but the pair must be adjacent all the same
define i16 @phi_ult(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_ult:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB3_2
; CHECK-NEXT:    br .LBB3_1
; CHECK-NEXT:  .LBB3_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB3_2
; CHECK-NEXT:  .LBB3_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_ult:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp R1, R0
; OPT-NEXT:    bcs .LBB3_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:  .LBB3_2: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %k = icmp ult i16 %a, %b
  br i1 %k, label %merge, label %other
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; compare with a nonzero constant: "cmp #imm, R" (the constant goes to the source)
define i16 @phi_imm(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_imm:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #5, R0
; CHECK-NEXT:    beq .LBB4_2
; CHECK-NEXT:    br .LBB4_1
; CHECK-NEXT:  .LBB4_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB4_2
; CHECK-NEXT:  .LBB4_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_imm:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    cmp #5, R1
; OPT-NEXT:    beq .LBB4_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:  .LBB4_2: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %k = icmp eq i16 %a, 5
  br i1 %k, label %merge, label %other
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; bit test: "bit #imm, R" (8 = 10 octal in the asm)

; The bit-test form: "bit #imm, R" + Bcc as one pseudo-terminator.
; MIR-LABEL: name: phi_bits
; MIR:       BRBIT_ir {{[0-9]+}}, 8, %2, %bb.2, implicit-def dead $psw, implicit $psw
; EXP-LABEL: name: phi_bits
; EXP:       BIT_ir 8, killed $r0, implicit-def $psw
; EXP-NEXT:  BNE_cg %bb.2, implicit $psw
define i16 @phi_bits(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: phi_bits:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    bit #10, R0
; CHECK-NEXT:    bne .LBB5_2
; CHECK-NEXT:    br .LBB5_1
; CHECK-NEXT:  .LBB5_1: ; %other
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB5_2
; CHECK-NEXT:  .LBB5_2: ; %merge
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_bits:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    bit #10, R1
; OPT-NEXT:    bne .LBB5_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:  .LBB5_2: ; %merge
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  %m = and i16 %a, 8
  %k = icmp ne i16 %m, 0
  br i1 %k, label %merge, label %other
other:
  %y = add i16 %b, %c
  br label %merge
merge:
  %r = phi i16 [ %b, %entry ], [ %y, %other ]
  ret i16 %r
}

; an i32 phi is two phi copies: both precede the compare
define i32 @phi_i32(i16 %a, i32 %b, i32 %c) nounwind {
; CHECK-LABEL: phi_i32:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB6_2
; CHECK-NEXT:    br .LBB6_1
; CHECK-NEXT:  .LBB6_1: ; %other
; CHECK-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    adc R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB6_2
; CHECK-NEXT:  .LBB6_2: ; %merge
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: phi_i32:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB6_2
; OPT-NEXT:  ; %bb.1: ; %other
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    adc R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:  .LBB6_2: ; %merge
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
entry:
  %k = icmp eq i16 %a, 0
  br i1 %k, label %merge, label %other
other:
  %y = add i32 %b, %c
  br label %merge
merge:
  %r = phi i32 [ %b, %entry ], [ %y, %other ]
  ret i32 %r
}

; a loop with phis at the header and a compare-driven back edge
define i16 @loop_phi(i16 %n, i16 %b) nounwind {
; CHECK-LABEL: loop_phi:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_1
; CHECK-NEXT:  .LBB7_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R0, R2
; CHECK-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB7_1
; CHECK-NEXT:    br .LBB7_2
; CHECK-NEXT:  .LBB7_2: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: loop_phi:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:  .LBB7_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    cmp R2, R0
; OPT-NEXT:    bcs .LBB7_1
; OPT-NEXT:  ; %bb.2: ; %exit
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %s = phi i16 [ %b, %entry ], [ %t, %loop ]
  %t = add i16 %s, %i
  %inc = add i16 %i, 1
  %k = icmp ult i16 %inc, %n
  br i1 %k, label %loop, label %exit
exit:
  ret i16 %t
}

; select under register pressure (the -O1/-O2 reproducer: Early Tail Duplication folds
; the empty copyT block and the copy of the true value lands in the compare block)
define i16 @sel_press(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) nounwind {
; CHECK-LABEL: sel_press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 32(SP), R2
; CHECK-NEXT:    mov 30(SP), R0
; CHECK-NEXT:    mov 26(SP), R3
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_2:
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB8_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_2
;
; OPT-LABEL: sel_press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    tst R2
; OPT-NEXT:    beq .LBB8_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:  .LBB8_2:
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %k = icmp eq i16 %a, 0
  %x = add i16 %b, %c
  %y = mul i16 %d, %e
  %z = sub i16 %x, %c
  %r = select i1 %k, i16 %z, i16 %y
  %s = add i16 %r, %x
  ret i16 %s
}

; select of loaded values (reloads/copies on both edges of the diamond)
define i16 @sel_load(i16 %a, i16 %n) nounwind {
; CHECK-LABEL: sel_load:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #1, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov g(R0), R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: sel_load:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #1, @R0
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    mov g(R0), R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    rts PC
  %k = icmp eq i16 %a, 0
  %p = getelementptr i16, ptr @g, i16 %n
  %q = getelementptr i16, ptr @g, i16 %n
  %v = load i16, ptr %p
  %w = load i16, ptr %q
  %r = select i1 %k, i16 %v, i16 %w
  ret i16 %r
}

; select on a bit test: the diamond branch is BRBIT_ir -> "bit #10, R0; bne"

; The branch of the select diamond is the same pseudo-terminator (the phi
; copies of the diamond are inserted by PHIElimination into the other blocks).
; MIR-LABEL: name: sel_bits
; MIR:       %0:gr16alloc = COPY $r0
; MIR-NEXT:  %2:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw
; MIR-NEXT:  %1:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw
; MIR-NEXT:  BRBIT_ir {{[0-9]+}}, 8, %0, %bb.3, implicit-def $psw, implicit $psw
; MIR:       bb.3 (%ir-block.0):
; MIR-NEXT:  successors: %bb.2(0x80000000)
; MIR:       BR_cg %bb.2
define i16 @sel_bits(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: sel_bits:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    bit #10, R0
; CHECK-NEXT:    bne .LBB10_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB10_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB10_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_2
;
; OPT-LABEL: sel_bits:
; OPT:       ; %bb.0:
; OPT-NEXT:    bit #10, R0
; OPT-NEXT:    beq .LBB10_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB10_2:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
  %m = and i16 %a, 8
  %k = icmp ne i16 %m, 0
  %r = select i1 %k, i16 %b, i16 %c
  ret i16 %r
}

; select on a compare with a constant
define i16 @sel_imm(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: sel_imm:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #5, R0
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
; OPT-LABEL: sel_imm:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #5, R0
; OPT-NEXT:    bne .LBB11_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB11_2:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    rts PC
  %k = icmp eq i16 %a, 5
  %r = select i1 %k, i16 %b, i16 %c
  ret i16 %r
}

; select of an i32 whose operands are stack-passed arguments used to crash at -O1+ at the
; time of the E2.5 fix (DAGCombiner pushes the select through the two loads, and the
; "add FrameIndex, 2" addresses made the ADDframe pattern take the raw FrameIndex node as
; an operand): that was the general ADDframe defect, fixed in the next step -- the
; regression test is frame-value.ll (PDP11-STATE-EN sec. 3.12). What is pinned here is
; the diamond of this select.
