; The address of a frame slot WITH AN OFFSET as a value -- the regression test of the
; ADDframe pattern defect (in the code since E2.6; found while fixing E2.5; fixed after the
; E2.5 fix -- PDP11-STATE-EN.md sec. 3.12).
;
; The pattern of ADDframe, "(add frameindex, imm)", used to put the RAW FrameIndex node
; into the machine instruction. The same node is then selected as a value
; (PDP11DAGToDAGISel::selectFrameIndexValue morphs it in place or replaces all its uses
; with "ADDframe fi, 0"), and the $fi operand of the first ADDframe became the result of
; the second: "ADDframe %vreg, imm" WITHOUT a frame index -- PEI does not expand it and
; the AsmPrinter stopped with an honest fatal (not wrong code). Every "add FI, imm" that
; survives in the DAG as a value was affected, at EVERY opt level including -O0: the
; address of a field of a local returned or passed to a call, ptrtoint of it, a byval
; argument with an offset. At -O1+ also select of i32/i64 stack-passed arguments: there
; DAGCombiner folds the load offsets into the select of the addresses, and the halves are
; "select c, FI_b, FI_c" and "select c, add nuw FI_b, 2, add nuw FI_c, 2".
;
; The fix: the pattern takes a FRESH TargetFrameIndex (the XForm to_tframeindex), so the
; raw node is only ever replaced in its VALUE users.
;
; Pinned: "mov SP|FP, Rx" immediately followed by "add #off, Rx" (CHECK-NEXT / OPT-NEXT;
; that is what eliminateFrameIndex expands ADDframe into), no "add" for a zero offset;
; in MIR right after ISel (both pipelines, -O0 and -O2) every ADDframe has a frame-index
; operand and there is no "ADDframe %vreg, imm" in the whole dump (MIR / MIROPT); the
; encodings of the pair (OBJ).

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Double syntax check: the asm output of llc is assembled by OUR assembler.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; MIR right after ISel: every ADDframe carries a frame index (a YAML machine function is
; written to -o). The pass name is the same in both pipelines.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT

; Encodings of the pair (the address of the slot, then the offset): mov SP, R0 = 80 11
; (0110600); add #2, R0 = c0 65 02 00 (062700 000002); mov R5, R0 = 40 11 (0115000); the
; immediate word of "add #-2, R0" is the 16-bit two's complement (fe ff, printed as 177776
; by the disassembler).
; OBJ: <addr_ret>:
; OBJ: 80 11         mov SP, R0
; OBJ-NEXT: c0 65 02 00   add #2, R0
; OBJ: <addr_byval>:
; OBJ: 80 11         mov SP, R0
; OBJ-NEXT: c0 65 04 00   add #4, R0
; OBJ: <addr_both>:
; OBJ: 81 11         mov SP, R1
; OBJ-NEXT: 48 10         mov R1, @R0
; OBJ-NEXT: 81 11         mov SP, R1
; OBJ-NEXT: c1 65 04 00   add #4, R1
; OBJ: <addr_fp>:
; OBJ: 40 11         mov R5, R0
; OBJ-NEXT: c0 65 fe ff   add #177776, R0

; In the whole dump no ADDframe has a virtual register as its base (before the fix:
; "ADDframe %0, 4" right after ISel) -- both at the top and after the last check below.
; MIR-NOT:   ADDframe %{{[0-9]+}}
; MIROPT-NOT: ADDframe %{{[0-9]+}}
; MIR-LABEL: name: addr_ret
; MIR:       %0:gr16alloc = ADDframe %stack.0.q, 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY %0
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: addr_call
; MIR:       %0:gr16alloc = ADDframe %stack.0.q, 2, implicit-def dead $psw
; MIR-NEXT:  ADJCALLSTACKDOWN 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  $r0 = COPY %0
; MIR-NEXT:  CALL @g, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-LABEL: name: addr_store
; MIR:       %1:gr16alloc = ADDframe %stack.0.q, 2, implicit-def dead $psw
; MIR-LABEL: name: addr_byval
; MIR:       %0:gr16alloc = ADDframe %fixed-stack.0, 0, implicit-def dead $psw
; MIR-NEXT:  %1:gr16alloc = ADDframe %fixed-stack.0, 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY %1
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: addr_both
; MIR:       %1:gr16alloc = ADDframe %stack.0.q, 4, implicit-def dead $psw
; MIR-NEXT:  %2:gr16alloc = ADDframe %stack.0.q, 0, implicit-def dead $psw
; MIR-LABEL: name: addr_zero
; MIR:       %1:gr16alloc = ADDframe %stack.0.q, 0, implicit-def dead $psw
; MIR-NEXT:  %2:gr16alloc = ADD_rr %1, killed %0, implicit-def dead $psw
; MIR-LABEL: name: addr_fp
; MIR:       %0:gr16alloc = ADDframe %stack.0.q, 2, implicit-def dead $psw
; MIR-NOT:   ADDframe %{{[0-9]+}}
; At -O2 the selects of the addresses: the operands of the two ADDframes of every word
; are the two stack slots; the half with offset 2 and the one with offset 0 are separate
; pseudos with their own frame index.
; MIROPT-LABEL: name: sel_i32
; MIROPT:      %1:gr16alloc = nuw ADDframe %fixed-stack.1, 2, implicit-def dead $psw
; MIROPT-NEXT: %2:gr16alloc = nuw ADDframe %fixed-stack.3, 2, implicit-def dead $psw
; MIROPT-NEXT: BRCC_r {{[0-9]+}}, %0, %bb.3, implicit-def $psw, implicit $psw
; MIROPT:      %3:gr16alloc = PHI %2, %bb.3, %1, %bb.1
; MIROPT-NEXT: %4:gr16alloc = ADDframe %fixed-stack.1, 0, implicit-def dead $psw
; MIROPT-NEXT: %5:gr16alloc = ADDframe %fixed-stack.3, 0, implicit-def dead $psw
; MIROPT-NEXT: BRCC_r {{[0-9]+}}, %0, %bb.6, implicit-def $psw, implicit $psw
; MIROPT:      %6:gr16alloc = PHI %5, %bb.6, %4, %bb.4
; MIROPT-LABEL: name: sel_i64
; MIROPT:      %1:gr16alloc = nuw ADDframe %fixed-stack.3, 6, implicit-def dead $psw
; MIROPT-NEXT: %2:gr16alloc = nuw ADDframe %fixed-stack.7, 6, implicit-def dead $psw
; MIROPT:      %10:gr16alloc = ADDframe %fixed-stack.3, 0, implicit-def dead $psw
; MIROPT-NEXT: %11:gr16alloc = ADDframe %fixed-stack.7, 0, implicit-def dead $psw
; MIROPT-NOT:  ADDframe %{{[0-9]+}}

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare ptr @g(ptr)

%pair = type { i16, i16 }

; A single use: the address of the second field of a local, returned as an integer.
; Before the fix: ADDframe %0, 4 (a crash at -O0 and at -O2).
define i16 @addr_ret() nounwind {
; CHECK-LABEL: addr_ret:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    add #2, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_ret:
; OPT:       ; %bb.0:
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    rts PC
  %q = alloca %pair
  %r = getelementptr %pair, ptr %q, i16 0, i32 1
  %i = ptrtoint ptr %r to i16
  ret i16 %i
}

; The address of a local's field as a call argument.
define ptr @addr_call() nounwind {
; CHECK-LABEL: addr_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    add #2, R0
; CHECK-NEXT:    jsr PC, g
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    jsr PC, g
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    rts PC
  %q = alloca %pair
  %r = getelementptr %pair, ptr %q, i16 0, i32 1
  %x = call ptr @g(ptr %r)
  ret ptr %x
}

; Through a volatile store (a use that is not the return register).
define void @addr_store(ptr nocapture %p) nounwind {
; CHECK-LABEL: addr_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov #1, 0(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    add #2, R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov #1, 0(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #2, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = alloca %pair
  store i16 1, ptr %q
  %r = getelementptr %pair, ptr %q, i16 0, i32 1
  %i = ptrtoint ptr %r to i16
  store volatile i16 %i, ptr %p
  ret void
}

; A byval argument is a fixed-stack object: the address of its second field (above the
; return address). The dead copy of the byval pointer itself (-O0) is removed by PEI.
define i16 @addr_byval(ptr byval(%pair) %p) nounwind {
; CHECK-LABEL: addr_byval:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    add #4, R0
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_byval:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    rts PC
  %r = getelementptr %pair, ptr %p, i16 0, i32 1
  %i = ptrtoint ptr %r to i16
  ret i16 %i
}

; Both forms in one function: the object itself ("add FI, 0", no "add") and its third
; element as values.
define void @addr_both(ptr nocapture %p) nounwind {
; CHECK-LABEL: addr_both:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov #3, 0(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    add #4, R1
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R2, @R0
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_both:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov #3, 0(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #4, R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = alloca [3 x i16]
  store i16 3, ptr %q
  %r = getelementptr [3 x i16], ptr %q, i16 0, i16 2
  %i = ptrtoint ptr %q to i16
  %j = ptrtoint ptr %r to i16
  store volatile i16 %i, ptr %p
  store volatile i16 %j, ptr %p
  ret void
}

; The offset folded away by DAGCombiner: (FI + 4) - 4 is the object's own address.
define i16 @addr_zero() nounwind {
; CHECK-LABEL: addr_zero:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov #3, 0(SP)
; CHECK-NEXT:    mov 0(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_zero:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov #3, 0(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 0(SP), R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = alloca [3 x i16]
  store i16 3, ptr %q
  %r = getelementptr [3 x i16], ptr %q, i16 0, i16 2
  %i = ptrtoint ptr %r to i16
  %j = sub i16 %i, 4
  %v = load volatile i16, ptr %q
  %s = add i16 %j, %v
  ret i16 %s
}

; A frame with FP (R5): the same, relative to the frame pointer.
define i16 @addr_fp() nounwind "frame-pointer"="all" {
; CHECK-LABEL: addr_fp:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov #5, -4(R5)
; CHECK-NEXT:    mov R5, R0
; CHECK-NEXT:    add #-2, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: addr_fp:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov #5, -4(R5)
; OPT-NEXT:    mov R5, R0
; OPT-NEXT:    add #-2, R0
; OPT-NEXT:    add #4, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC
  %q = alloca %pair
  store i16 5, ptr %q
  %r = getelementptr %pair, ptr %q, i16 0, i32 1
  %i = ptrtoint ptr %r to i16
  ret i16 %i
}

; select of two stack-passed i32 arguments: at -O1+ the halves are selects of the
; ADDRESSES ("FI" and "add nuw FI, 2"); before the fix "ADDframe %vreg, 2".
define i32 @sel_i32(i16 %a, i32 %b, i32 %c) nounwind {
; CHECK-LABEL: sel_i32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB7_6
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_2:
; CHECK-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB7_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB7_4:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB7_5:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_4
; CHECK-NEXT:  .LBB7_6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_2
;
; OPT-LABEL: sel_i32:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB7_3
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #4, R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB7_4
; OPT-NEXT:  .LBB7_2:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #6, R0
; OPT-NEXT:    br .LBB7_5
; OPT-NEXT:  .LBB7_3:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #10, R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB7_2
; OPT-NEXT:  .LBB7_4:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:  .LBB7_5:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    rts PC
  %k = icmp eq i16 %a, 0
  %r = select i1 %k, i32 %b, i32 %c
  ret i32 %r
}

; The same for i64: three selects of addresses.
define i64 @sel_i64(i16 %a, i64 %b, i64 %c) nounwind {
; CHECK-LABEL: sel_i64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #40, SP
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 60(SP), R1
; CHECK-NEXT:    mov R1, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 56(SP), R1
; CHECK-NEXT:    mov R1, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 54(SP), R1
; CHECK-NEXT:    mov R1, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 52(SP), R1
; CHECK-NEXT:    mov R1, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 50(SP), R1
; CHECK-NEXT:    mov R1, 30(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 46(SP), R1
; CHECK-NEXT:    mov R1, 32(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 44(SP), R1
; CHECK-NEXT:    mov R1, 34(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R1
; CHECK-NEXT:    mov R1, 36(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_12
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_2:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_11
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_4:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_10
; CHECK-NEXT:  ; %bb.5:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_6:
; CHECK-NEXT:    mov 16(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB8_9
; CHECK-NEXT:  ; %bb.7:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB8_8:
; CHECK-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    add #40, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB8_9:
; CHECK-NEXT:    mov 30(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_8
; CHECK-NEXT:  .LBB8_10:
; CHECK-NEXT:    mov 32(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_6
; CHECK-NEXT:  .LBB8_11:
; CHECK-NEXT:    mov 34(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_4
; CHECK-NEXT:  .LBB8_12:
; CHECK-NEXT:    mov 36(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_2
;
; OPT-LABEL: sel_i64:
; OPT:       ; %bb.0:
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB8_5
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    add #10, R3
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB8_6
; OPT-NEXT:  .LBB8_2:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    add #16, R2
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB8_7
; OPT-NEXT:  .LBB8_3:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #14, R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB8_8
; OPT-NEXT:  .LBB8_4:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #12, R0
; OPT-NEXT:    br .LBB8_9
; OPT-NEXT:  .LBB8_5:
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    add #20, R3
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB8_2
; OPT-NEXT:  .LBB8_6:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    add #6, R2
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB8_3
; OPT-NEXT:  .LBB8_7:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    add #4, R1
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB8_4
; OPT-NEXT:  .LBB8_8:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:  .LBB8_9:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov @R1, R1
; OPT-NEXT:    mov @R2, R2
; OPT-NEXT:    mov @R3, R3
; OPT-NEXT:    rts PC
  %k = icmp eq i16 %a, 0
  %r = select i1 %k, i64 %b, i64 %c
  ret i64 %r
}
