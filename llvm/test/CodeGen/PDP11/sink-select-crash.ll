; A select diamond whose sinking makes machine-sink split a critical edge -- the
; regression test of defect (c) (PDP11-STATE-EN.md sec. 3.13/3.14). In the code since
; the E2.5 fix; found while fixing defect (b); fixed by the backport of the upstream
; llvm-project PR #238888 (2026-11-05).
;
; The defect: in the new pass manager machine-sink consumed the SlotIndexes cached by
; stack-coloring; MachineSinking::PerformTrivialForwardCoalescing erased the COPY of a
; stack-passed argument without removing it from the maps; the deferred critical edge
; split of the same run then indexed a new branch instruction allocated at the recycled
; address -- the assertion "Instr already indexed" (SlotIndexes.h,
; insertMachineInstrInMaps) at -O1..-O3, an assertions-build crash. The legacy pipeline
; and -O0 held no SlotIndexes there -- clean; without assertions the stale entry was
; overwritten -- the generated code was always correct. Upstream found the same defect
; independently (their reproducer -- llvm/test/CodeGen/X86/setuge.ll, i686) and fixed
; it by not passing SlotIndexes/LiveIntervals to the split at all -- the backport does
; the same in our tree.
;
; Pinned: the new-PM -O2 OPT line (the only RUN line that failed before the fix; the
; MIR lines stop before machine-sink, -O0 has no scheduler). The function body is
; VERBATIM fixb-probe2.ll: r4_i16_plain (the minimal reproducer, renamed sel_crash):
; the fifth argument is stack-passed, so its vreg is a COPY of a load; after the custom
; inserter the edge head->merge of the diamond is critical (early-tailduplication runs
; before), so the pass splits it.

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
; MIR right after ISel: the diamond built by the custom inserter (the same in both
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIROPT
; pipelines at -O0; at -O2 the scheduler may reorder, the shape stays).

define i16 @sel_crash(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) {
; CHECK-LABEL: sel_crash:
; CHECK:         .cfi_startproc
; CHECK-NEXT:  ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    .cfi_def_cfa_offset 4
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    .cfi_def_cfa_offset 6
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    .cfi_def_cfa_offset 14
; CHECK-NEXT:    .cfi_offset R1, -2
; CHECK-NEXT:    .cfi_offset R2, -4
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB0_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB0_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    .cfi_def_cfa_offset 6
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    .cfi_def_cfa_offset 4
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    .cfi_def_cfa_offset 2
; CHECK-NEXT:    .cfi_restore R1
; CHECK-NEXT:    .cfi_restore R2
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB0_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB0_2
;
; OPT-LABEL: sel_crash:
; OPT:         .cfi_startproc
; OPT-NEXT:  ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    .cfi_def_cfa_offset 4
; OPT-NEXT:    .cfi_offset R1, -2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    cmp R0, R1
; OPT-NEXT:    bge .LBB0_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #6, R0
; OPT-NEXT:    br .LBB0_3
; OPT-NEXT:  .LBB0_2:
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    add #10, R0
; OPT-NEXT:  .LBB0_3:
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    .cfi_def_cfa_offset 2
; OPT-NEXT:    .cfi_restore R1
; OPT-NEXT:    rts PC
  %cc = icmp slt i16 %a, %e
  %s = select i1 %cc, i16 %c, i16 %d
  ret i16 %s
}

; Encodings (the immediates in the dump are octal: add #6 = SP+6, add #10 = SP+8): the
; load of the selected value is sunk into the merge ("mov @R0, R0") -- the sinking that
; used to make machine-sink split the critical edge.
; OBJ: <sel_crash>:
; OBJ:      66 10   mov R1, -(SP)
; OBJ-NEXT: 81 1d 0a 00   mov 12(SP), R1
; OBJ-NEXT: 01 20   cmp R0, R1
; OBJ-NEXT: 04 04   bge 22 <sel_crash+0x12>
; OBJ-NEXT: 80 11   mov SP, R0
; OBJ-NEXT: c0 65 06 00   add #6, R0
; OBJ-NEXT: 03 01   br 30 <sel_crash+0x18>
; OBJ-NEXT: 80 11   mov SP, R0
; OBJ-NEXT: c0 65 08 00   add #10, R0
; OBJ-NEXT: 00 12   mov @R0, R0
; OBJ-NEXT: 81 15   mov (SP)+, R1
; OBJ-NEXT: 87 00   rts PC

; MIR right after ISel at -O0: the select diamond built by the custom inserter -- both
; arms are loaded in the head block, the PHI in the merge block selects the value (the
; two MIR RUN lines share these bodies: the pipelines agree at -O0).
; MIR: bb.0 (%ir-block.0):
; MIR:   successors: %bb.3(0x40000000), %bb.1(0x40000000)
; MIR:   liveins: $r0
; MIR:   %0:gr16alloc = COPY $r0
; MIR:   %3:gr16alloc = MOV_rm 6, %fixed-stack.0
; MIR:   %2:gr16alloc = MOV_rm 6, %fixed-stack.1
; MIR:   %1:gr16alloc = MOV_rm 6, %fixed-stack.2
; MIR:   BRCC_rr 385, %0, %3, %bb.3
; MIR: bb.1 (%ir-block.0):
; MIR: bb.2 (%ir-block.0):
; MIR:   %4:gr16alloc = PHI %1, %bb.3, %2, %bb.1
; MIR:   $r0 = COPY %4
; MIR: bb.3 (%ir-block.0):
; MIR:   BR_cg %bb.2

; MIROPT right after ISel at -O2: SelectionDAG folded the select of the two loads into
; the addresses of %c and %d plus one load in the merge; "%2 = COPY killed %1" is the
; copy that PerformTrivialForwardCoalescing erases in machine-sink -- the seed of the
; defect (the erased COPY left a stale entry in the cached SlotIndexes, the split of the
; critical edge then indexed a new branch at the recycled address).
; MIROPT: bb.0 (%ir-block.0):
; MIROPT:   successors: %bb.3(0x40000000), %bb.1(0x40000000)
; MIROPT:   liveins: $r0
; MIROPT:   %0:gr16alloc = COPY $r0
; MIROPT:   %1:gr16alloc = MOV_rm 6, %fixed-stack.0
; MIROPT:   %2:gr16alloc = COPY killed %1
; MIROPT:   %3:gr16alloc = ADDframe %fixed-stack.1
; MIROPT:   %4:gr16alloc = ADDframe %fixed-stack.2
; MIROPT:   BRCC_rr 385, %0, killed %2, %bb.3
; MIROPT: bb.1 (%ir-block.0):
; MIROPT: bb.2 (%ir-block.0):
; MIROPT:   %5:gr16alloc = PHI %4, %bb.3, %3, %bb.1
; MIROPT:   %6:gr16alloc = MOV_rm 1, killed %5
; MIROPT:   $r0 = COPY %6
; MIROPT: bb.3 (%ir-block.0):
; MIROPT:   BR_cg %bb.2
