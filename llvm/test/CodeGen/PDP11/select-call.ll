; A select diamond INSIDE A CALL SEQUENCE -- the regression test of defect (b) (in the code
; since E2.5; found while fixing E2.5; fixed after the fix of defect (a) -- PDP11-STATE-EN.md
; sec. 3.13).
;
; At -O1+ the scheduler places the SELECT pseudo between ADJCALLSTACKDOWN and CALL when its
; value is an argument of the call. The custom inserter (PDP11TargetLowering::
; EmitInstrWithCustomInserter) splits the block there: its three new blocks are ENTERED with the
; call frame already set up, but MachineBasicBlock::CallFrameSize of a fresh block is 0. The
; MachineVerifier (verifyStackFrame) requires the attribute to equal the frame size computed
; along the DFS path on entry: "Call frame size on entry does not match value computed from
; predecessor" -- a crash after ISel, where the legacy pipeline runs the verifier. The final
; code was correct (with a reserved call frame PEI removes both pseudos and zeroes the
; attribute), so this is a verifier failure, not wrong code. -O0 is not affected (no scheduler:
; the SELECT precedes the call sequence), the new PM is not affected either (no verifier after
; ISel there).
;
; The fix (the canon of X86/RISCV/AVR): the new blocks inherit the call frame size at the point
; of insertion -- TargetInstrInfo::getCallFrameSizeAt (a backward search for ADJCALLSTACKDOWN/UP
; in the current block, otherwise the size at the entry of the current block -- so the second
; diamond of the same sequence, whose head is the first merge block, gets the right value too).
;
; Pinned: the RUN lines with -verify-machineinstrs at -O2 (the crash before the fix); in MIR
; right after ISel at -O2 the three blocks of a diamond inside a call sequence carry
; "call-frame-size N" and the other blocks do not (MIROPT), at -O0 no block does (MIR); in the
; asm the order "compare + branch, an arm, the call" (OPT), with a dynamic frame (a VLA -- the
; call frame is NOT reserved there) SP is lowered before the branch and raised after the call
; (OPT); the encodings (OBJ).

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
; MIR right after ISel (a YAML machine function is written to -o): the block attribute
; "call-frame-size N" is printed by the MIR printer when it is nonzero. The pass name is the
; same in both pipelines.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT

; Encodings of the diamond inside the call sequence (the immediates are printed in octal by
; the disassembler: #10 = 8): cmp R0, R1 = 01 20; blt = 01 05 (the word offset from PC+2);
; mov R1, R0 = 40 10; jsr PC = f7 09 (+ the word with the relocation); add #10, SP =
; c6 65 08 00. In sel_vla the frame is dynamic: "sub #10, SP" (c6 e5 08 00) precedes the
; compare, "add #10, SP" follows the call.
; OBJ: <sel_arg>:
; OBJ:      c6 e5 08 00   sub #10, SP
; OBJ:      81 1d 0c 00   mov 14(SP), R1
; OBJ-NEXT:   01 20         cmp R0, R1
; OBJ-NEXT:   01 05         blt 50 <sel_arg+0x28>
; OBJ-NEXT:   40 10         mov R1, R0
; OBJ-NEXT:   f7 09 00 00   jsr PC, 54
; OBJ:      c6 65 08 00   add #10, SP
; OBJ: <sel_vla>:
; OBJ:      c6 e5 08 00   sub #10, SP
; OBJ:      43 20         cmp R1, R3
; OBJ-NEXT:   01 05         blt 444 <sel_vla+0x70>
; OBJ:      f7 09 00 00   jsr PC, 450
; OBJ:      c6 65 08 00   add #10, SP

; At -O0 there is no scheduler: every SELECT pseudo precedes its call sequence, and no block
; of any diamond is entered with a call frame set up -- in the whole dump no block carries
; "call-frame-size". The head block ends with BRCC; the PHI of the merge block is followed by
; ADJCALLSTACKDOWN.
; MIR-NOT:   call-frame-size
; MIR-LABEL: name: sel_arg
; MIR:       BRCC_rr 398, %0, %1, %bb.3, implicit-def $psw, implicit $psw
; MIR:       %2:gr16alloc = PHI %0, %bb.3, %1, %bb.1
; MIR-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-LABEL: name: sel_two
; MIR:       %4:gr16alloc = PHI %0, %bb.3, %1, %bb.1
; MIR-NEXT:  BRCC_rr 398, %2, %3, %bb.6, implicit-def $psw, implicit $psw
; MIR:       %5:gr16alloc = PHI %2, %bb.6, %3, %bb.4
; MIR-NEXT:  ADJCALLSTACKDOWN 10, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-LABEL: name: sel_after
; MIR:       ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  %4:gr16alloc = COPY $r0
; MIR-NEXT:  BRCC_rr 398, %4, %1, %bb.3, implicit-def $psw, implicit $psw
; MIR-NOT:   call-frame-size
; MIR-LABEL: name: sel_vla
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V6]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = SHL16 [[V7]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = BIS_ir [[V9]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = SUB_rr [[V11]], killed [[V10]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V12]]
; MIR-NEXT:  MOV_mr 1, [[V12]], 0, [[V4]], implicit-def dead $psw :: (volatile store (s16) into %ir.v)
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_rm 1, [[V3]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.p)
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_rm 1, [[V2]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.q)
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_rm 1, [[V1]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.r)
; MIR-NEXT:  BRCC_rr 398, [[V0]], [[V5]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      [[V16:%[0-9]+]]:gr16alloc = PHI [[V13]], %bb.{{[0-9]+}}, [[V14]], %bb.{{[0-9]+}}
; MIR-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 6, [[V17]], 6, killed [[V15]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_im 6, [[V17]], 4, 0, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_im 6, [[V17]], 2, 0, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_im 1, [[V17]], 0, 0, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  CALL @g5, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V19:%[0-9]+]]:gr16alloc = ADD_rr [[V18]], [[V13]], implicit-def dead $psw
; MIR-NEXT:  [[V20:%[0-9]+]]:gr16alloc = ADD_rr [[V19]], [[V14]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V8]]
; MIR-NEXT:  $r0 = COPY [[V20]]
; MIR-NEXT:  RET implicit $r0
; MIR:      BR_cg %bb.{{[0-9]+}}

; At -O2 the diamonds of sel_arg, of the SECOND select of sel_two and of sel_vla lie inside
; call sequences: ADJCALLSTACKDOWN stays in the head block, the three new blocks are entered
; with the frame set up and carry its size -- the attribute the fix sets. The first diamond of
; sel_two and the diamond of sel_after are outside any call sequence -- no attribute.
; (Outside {{ }} FileCheck matches the text literally -- the parentheses are not a regex.)
; MIROPT-LABEL: name: sel_arg
; MIROPT:       ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT:       BRCC_rr 398, %0, %2, %bb.3, implicit-def $psw, implicit $psw
; MIROPT:       bb.1 (%ir-block.0, call-frame-size 8):
; MIROPT-NEXT:   successors: %bb.2(0x80000000)
; MIROPT:       bb.2 (%ir-block.0, call-frame-size 8):
; MIROPT:         %3:gr16alloc = PHI %0, %bb.3, %2, %bb.1
; MIROPT-NEXT:    $r0 = COPY %3
; MIROPT-NEXT:    CALL @g5, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIROPT-NEXT:    ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT:       bb.3 (%ir-block.0, call-frame-size 8):
; MIROPT-LABEL: name: sel_two
; MIROPT:       bb.1 (%ir-block.0):
; MIROPT:       bb.2 (%ir-block.0):
; MIROPT:         %3:gr16alloc = PHI %2, %bb.3, %1, %bb.1
; MIROPT-NEXT:    ADJCALLSTACKDOWN 10, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT:       BRCC_rr 398, %0, %5, %bb.6, implicit-def $psw, implicit $psw
; MIROPT:       bb.4 (%ir-block.0, call-frame-size 10):
; MIROPT:       bb.5 (%ir-block.0, call-frame-size 10):
; MIROPT:         %6:gr16alloc = PHI %0, %bb.6, %5, %bb.4
; MIROPT-NEXT:    $r0 = COPY %6
; MIROPT-NEXT:    CALL @g6, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIROPT-NEXT:    ADJCALLSTACKUP 10, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT:       bb.6 (%ir-block.0, call-frame-size 10):
; MIROPT:       bb.3 (%ir-block.0):
; MIROPT-LABEL: name: sel_after
; MIROPT:       ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT-NEXT:  %3:gr16alloc = COPY $r0
; MIROPT:       BRCC_rr 398, %3, %4, %bb.3, implicit-def $psw, implicit $psw
; MIROPT-NOT:   call-frame-size
; MIROPT-LABEL: name: sel_vla
; MIROPT:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIROPT-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIROPT-NEXT:  MOV_im 1, [[V1]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIROPT-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIROPT-NEXT:  $r0 = COPY [[V2]]
; MIROPT-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIROPT-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIROPT-NEXT:  [[V4:%[0-9]+]]:gr16alloc = SHL16 [[V3]], 1, implicit-def dead $psw
; MIROPT-NEXT:  [[V5:%[0-9]+]]:gr16alloc = BIS_ir [[V4]], 2, implicit-def dead $psw
; MIROPT-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY $r6
; MIROPT-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY $r6
; MIROPT-NEXT:  [[V8:%[0-9]+]]:gr16alloc = SUB_rr [[V7]], killed [[V5]], implicit-def dead $psw
; MIROPT-NEXT:  $r6 = COPY [[V8]]
; MIROPT-NEXT:  MOV_mr 1, [[V8]], 0, [[V2]], implicit-def dead $psw :: (volatile store (s16) into %ir.v)
; MIROPT-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIROPT-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_rm 1, killed [[V9]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.p)
; MIROPT-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIROPT-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_rm 1, killed [[V11]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.q)
; MIROPT-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIROPT-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_rm 1, killed [[V13]], 0, implicit-def dead $psw :: (volatile load (s16) from %ir.r)
; MIROPT-NEXT:  ADJCALLSTACKDOWN 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT-NEXT:  [[V15:%[0-9]+]]:gr16alloc = COPY $r6
; MIROPT-NEXT:  MOV_mr 6, [[V15]], 6, killed [[V14]], implicit-def dead $psw :: (store (s16))
; MIROPT-NEXT:  MOV_im 6, [[V15]], 4, 0, implicit-def dead $psw :: (store (s16))
; MIROPT-NEXT:  MOV_im 6, [[V15]], 2, 0, implicit-def dead $psw :: (store (s16))
; MIROPT-NEXT:  MOV_im 1, [[V15]], 0, 0, implicit-def dead $psw :: (store (s16))
; MIROPT-NEXT:  [[V16:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIROPT-NEXT:  BRCC_rr 398, [[V0]], killed [[V16]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIROPT:      [[V17:%[0-9]+]]:gr16alloc = PHI [[V10]], %bb.{{[0-9]+}}, [[V12]], %bb.{{[0-9]+}}
; MIROPT-NEXT:  $r0 = COPY [[V17]]
; MIROPT-NEXT:  CALL @g5, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIROPT-NEXT:  ADJCALLSTACKUP 8, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIROPT-NEXT:  [[V18:%[0-9]+]]:gr16alloc = COPY $r0
; MIROPT-NEXT:  [[V19:%[0-9]+]]:gr16alloc = ADD_rr [[V18]], [[V10]], implicit-def dead $psw
; MIROPT-NEXT:  [[V20:%[0-9]+]]:gr16alloc = ADD_rr [[V19]], [[V12]], implicit-def dead $psw
; MIROPT-NEXT:  $r6 = COPY [[V6]]
; MIROPT-NEXT:  $r0 = COPY [[V20]]
; MIROPT-NEXT:  RET implicit $r0
; MIROPT:      BR_cg %bb.{{[0-9]+}}

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @g5(i16, i16, i16, i16, i16)
declare i16 @g6(i16, i16, i16, i16, i16, i16)
declare ptr @llvm.stacksave()
declare void @llvm.stackrestore(ptr)

; The selected value is an argument (R0) of the call; the call has stack arguments (the frame
; size is 8). Before the fix: the MachineVerifier failure at -O2.
define i16 @sel_arg(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: sel_arg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB0_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB0_2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #7, 6(R1)
; CHECK-NEXT:    mov #0, 4(R1)
; CHECK-NEXT:    mov #0, 2(R1)
; CHECK-NEXT:    mov #0, @R1
; CHECK-NEXT:    jsr PC, g5
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB0_3:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB0_2
;
; OPT-LABEL: sel_arg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #7, 6(R1)
; OPT-NEXT:    mov #0, 4(R1)
; OPT-NEXT:    mov #0, 2(R1)
; OPT-NEXT:    mov #0, @R1
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    blt .LBB0_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB0_2:
; OPT-NEXT:    jsr PC, g5
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %cc = icmp slt i16 %a, %b
  %s = select i1 %cc, i16 %a, i16 %b
  %r = call i16 @g5(i16 %s, i16 0, i16 0, i16 0, i16 7)
  ret i16 %r
}

; Two selects -- two arguments of one call (a register one and a stack one; the frame size is
; 10). Only the second diamond lies inside the call sequence: its head is the merge block of
; the first one, and the size comes from the entry of that block.
define i16 @sel_two(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
; CHECK-LABEL: sel_two:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #30, SP
; CHECK-NEXT:    mov R0, 20(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 42(SP), R1
; CHECK-NEXT:    mov R1, 22(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 40(SP), R1
; CHECK-NEXT:    mov R1, 24(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 36(SP), R1
; CHECK-NEXT:    mov R1, 26(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB1_6
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 26(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB1_2:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB1_5
; CHECK-NEXT:  ; %bb.3:
; CHECK-NEXT:    mov 22(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB1_4:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, 6(R1)
; CHECK-NEXT:    mov #5, 10(R1)
; CHECK-NEXT:    mov #0, 4(R1)
; CHECK-NEXT:    mov #0, 2(R1)
; CHECK-NEXT:    mov #0, @R1
; CHECK-NEXT:    jsr PC, g6
; CHECK-NEXT:    add #30, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB1_5:
; CHECK-NEXT:    mov 24(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_4
; CHECK-NEXT:  .LBB1_6:
; CHECK-NEXT:    mov 20(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB1_2
;
; OPT-LABEL: sel_two:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    cmp R1, R2
; OPT-NEXT:    blt .LBB1_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:  .LBB1_2:
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, 6(R2)
; OPT-NEXT:    mov #5, 10(R2)
; OPT-NEXT:    mov #0, 4(R2)
; OPT-NEXT:    mov #0, 2(R2)
; OPT-NEXT:    mov #0, @R2
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    blt .LBB1_4
; OPT-NEXT:  ; %bb.3:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB1_4:
; OPT-NEXT:    jsr PC, g6
; OPT-NEXT:    add #12, SP
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %cc = icmp slt i16 %a, %b
  %s = select i1 %cc, i16 %a, i16 %b
  %cc2 = icmp slt i16 %c, %d
  %t = select i1 %cc2, i16 %c, i16 %d
  %r = call i16 @g6(i16 %s, i16 0, i16 0, i16 0, i16 %t, i16 5)
  ret i16 %r
}

; The select is fed by the call result: the diamond follows the call sequence -- no block of
; it carries a call frame size.
define i16 @sel_after(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: sel_after:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R2, 6(R0)
; CHECK-NEXT:    mov #0, 4(R0)
; CHECK-NEXT:    mov #0, 2(R0)
; CHECK-NEXT:    mov #0, @R0
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    jsr PC, g5
; CHECK-NEXT:    mov R0, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB2_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 12(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB2_2:
; CHECK-NEXT:    mov 10(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB2_3:
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB2_2
;
; OPT-LABEL: sel_after:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov R0, 6(R1)
; OPT-NEXT:    mov #0, 4(R1)
; OPT-NEXT:    mov #0, 2(R1)
; OPT-NEXT:    mov #0, @R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    jsr PC, g5
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    blt .LBB2_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:  .LBB2_2:
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = call i16 @g5(i16 0, i16 0, i16 0, i16 0, i16 %a)
  %cc = icmp slt i16 %x, %b
  %s = select i1 %cc, i16 %x, i16 %b
  ret i16 %s
}

; A dynamic frame (a VLA): the call frame is NOT reserved -- ADJCALLSTACKDOWN/UP become
; "sub/add #amt, SP". The diamond lies inside the call sequence: SP is lowered before the
; compare and raised after the call, on both paths of the diamond; the frame is accessed
; through FP (R5), so the SP adjustment does not touch the spill slots.
; Since E3.9b (the fix of the VLA + call frames miscompile: every SP access of
; the body is chain-ordered against the libcalls of the block) the copy of SP
; for llvm.stacksave is taken AFTER the frame of the size libcall (__ashlhi3);
; before the fix it came first. The saved value is the same (the frame is
; balanced) -- only the order of four instructions at -O0 changed; at -O2 the
; code is byte-identical.
define i16 @sel_vla(i16 %a, i16 %b, i16 %n, ptr %p, ptr %q, ptr %r) nounwind {
; CHECK-LABEL: sel_vla:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, -20(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(R5), R2
; CHECK-NEXT:    mov 12(R5), R3
; CHECK-NEXT:    mov 10(R5), R4
; CHECK-NEXT:    mov 6(R5), R0
; CHECK-NEXT:    mov R0, -24(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -22(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R1, -26(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    bis #2, R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov -24(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, SP
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov -22(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov @R4, R4
; CHECK-NEXT:    mov R4, -16(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov @R3, R3
; CHECK-NEXT:    mov R3, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov @R2, R2
; CHECK-NEXT:    mov R2, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB3_3
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, -30(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov -14(R5), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -16(R5), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -12(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -30(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov R1, 6(R4)
; CHECK-NEXT:    mov -26(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov #0, 4(R4)
; CHECK-NEXT:    mov #0, 2(R4)
; CHECK-NEXT:    mov #0, @R4
; CHECK-NEXT:    jsr PC, g5
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_3:
; CHECK-NEXT:    mov -16(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, -30(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB3_2
;
; OPT-LABEL: sel_vla:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #3, @R0
; OPT-NEXT:    mov 6(R5), R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    mov R3, -12(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    sub R0, R4
; OPT-NEXT:    mov R4, SP
; OPT-NEXT:    mov R2, @R4
; OPT-NEXT:    mov 10(R5), R0
; OPT-NEXT:    mov @R0, R2
; OPT-NEXT:    mov 12(R5), R0
; OPT-NEXT:    mov @R0, R4
; OPT-NEXT:    mov 14(R5), R0
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    mov R0, 6(R3)
; OPT-NEXT:    mov #0, 4(R3)
; OPT-NEXT:    mov #0, 2(R3)
; OPT-NEXT:    mov #0, @R3
; OPT-NEXT:    mov 4(R5), R3
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    cmp R1, R3
; OPT-NEXT:    blt .LBB3_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R4, R0
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    jsr PC, g5
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    add R4, R0
; OPT-NEXT:    mov -12(R5), R1                         ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, SP
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC
  %sp = call ptr @llvm.stacksave()
  ; E3.10/D6: счётчик VLA — «(n udiv 3) | 1» (udiv — libcall на ЛЮБОМ CPU):
  ; размер alloca снова зависит от libcall'а («n << 1» стал командой asl);
  ; результат от счётчика не зависит.
  %d3 = udiv i16 %n, 3
  %m = or i16 %d3, 1
  %v = alloca i16, i16 %m
  store volatile i16 %n, ptr %v
  %x = load volatile i16, ptr %p
  %y = load volatile i16, ptr %q
  %z = load volatile i16, ptr %r
  %cc = icmp slt i16 %a, %b
  %s = select i1 %cc, i16 %x, i16 %y
  %t = call i16 @g5(i16 %s, i16 0, i16 0, i16 0, i16 %z)
  %u = add i16 %t, %x
  %w = add i16 %u, %y
  call void @llvm.stackrestore(ptr %sp)
  ret i16 %w
}
