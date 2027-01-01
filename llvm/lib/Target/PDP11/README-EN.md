# PDP-11 backend for LLVM

Experimental backend for the PDP-11 architecture (primarily for the
K1801VM1A/K1801VM1G microprocessors and the DEC LSI-11/PDP-11/40).

This is the English working copy of the target README. The Russian original
`README.md` is frozen as of 2026-12-17 (state after step E3.3) and is no
longer updated; this file is maintained instead.

- **Full spec**: `PDP11.md` in the root of the tree -- the single source of
  truth for all decisions (ABI, instruction set, stages E0-E8) and the
  decision log (sec. 20).
- **Operational status and work plan**: `PDP11-STATE-EN.md` in
  the root of the tree (mandatory reading before continuing the work). The
  Russian original `PDP11-STATE.md` is frozen as of 2026-12-17 and is kept
  only as a reference.
- **API lessons** (TableGen / LLVM 23): `PDP11-LESSONS-EN.md` in the root of
  the tree (moved there from the state file on 2026-12-23).
- **Target triple**: `pdp11-unknown-none-elf`.
- **Enabling in the build**: `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`.

## Current state (2026-12-26)

Stages E0 (architecture registration), E1 (MC layer) and E2 (minimal
CodeGen) are complete; stage E3 (types i1/i8/i32/i64, shifts,
multiplication/division, multiword comparisons) has started: steps E3.1
(libcall names and fallback paths through libcalls), E3.2 (i16 logic:
and/xor/not/bswap), E3.3 (multiword ADD/SUB i32/i64), E3.4 (branching
on comparisons i32/i64 -- word-wise CMP + Bcc chains; branching on fcmp
and on the overflow bit included), E3.5 (the VALUE of comparisons
i32/i64 -- the same chains with a value diamond; a select with i32/i64
arms is one chain with a PHI per word), E3.6 (byte operations i8/i1:
the loads and stores of bytes with MOVB, the conversions between i1/i8
and i16; the exact narrowing of a word load to a byte; unaligned data)
and E3.7 (the multiplication i16: with +mul/+eis the instruction MUL
into an odd register -- the low 16 bits of the product; together with
it the assembler's EIS textual order is fixed to MACRO-11 «mul src,R»
with a bare-register check), E3.8 (the register pairs GR32Pair +
the full product of i16: with +mul/+eis «mul src,Reven» -- the high
half, the whole i32/i64 product of two 16-bit operands and
llvm.{s,u}mul.with.overflow.i16; the pairs' infrastructure: copies,
one-pseudo spills) and E3.9 (the division i16 signed: with +eis
«mov a,Rodd; sxt Reven; div src,Reven» -- the quotient in the even
register, the remainder in the odd one; udiv/urem -- always
libcalls; the lever isIntDivCheap(i16, i1) + the target SREM
combine), E3.9b (the fix of the VLA + call frames miscompile: a libcall
of a pure node and every SP access of the body are chain-ordered at the
SDAG level), E3.10 (the shifts and the rotations i16 by a constant:
the table of `PDP11.md` sec. 8.1 -- one pseudo per operation, the shifts
expanded after regalloc, the rotations by a custom inserter; the
rotation crash "Cannot select: i16 = rotl" fixed) and E3.11 (the SOB
loops: the shifts/rotations i16 by a variable amount and by the
constants of the loop class -- a custom inserter builds the loop with
the fused "tst; beq" zero check and the "dec; tst; bne" back edge,
the own pass PDP11FormSOB forms the SOB command after regalloc; with
+eis the variable amounts are ASH/ASHC with a register count; the
option -pdp11-shift-loops=false; the E3.10 miscompile of the variable
rotation by n >= 16 fixed) and E3.12 (the shifts i32/i64: the word
moves as the DAG's, the chains x r while not longer than the loop --
by size, the SOB loops with a multiword body, at +eis for i32 "ashc"
over the pair; the libcall only for -pdp11-shift-loops=false /
minsize) and E3.13 (the indirect jumps: indirectbr «jmp @Rn»; the
jump table of a dense switch «asl; jmp @.LJTI<fn>_<i>(R)» in .rodata,
the LLVM thresholds; the latent fall-through defect of the select
diamonds found and fixed) are done, the
critical defect E2.5 (a phi copy between the compare and the conditional
branch), the defect of the `ADDframe` pattern (the address of a frame
slot with an offset as a value -- it crashed at every opt level), the
defect of a select diamond inside a call sequence (a MachineVerifier
failure at -O1+) and the assertion crash in the common pass `machine-sink`
(the new pass manager; fixed by the backport of the upstream fix) are
fixed;
the next steps follow the plan in `PDP11-STATE-EN.md` sec. 4.

`llc` works in both pipelines (legacy and `-enable-new-pm`) at -O0..-O2:

- i16 arithmetic and logic (add/sub/or/bic/and/xor/not/bswap), i16
  load/store, globals and pointers; i32/i64 and/or/xor -- word-wise; i32/i64
  add/sub -- ADD/ADC and SUB/SBC chains (`PDP11.md` sec. 7.4), constant
  forms;
- branching on comparisons i32/i64 (`PDP11.md` sec. 7.4) -- a chain of
  "CMP word; Bcc" blocks: the high word in a signed condition, the next
  ones in unsigned, one analyzable pseudo-terminator per block (so the
  stock BranchRelaxation and the block placement work with the chain);
  comparisons against 0/-1 fold into one compare; branching on fcmp and
  on the overflow bit of `llvm.{u,s}add/sub.with.overflow` go through the
  same chains;
- the VALUE of a comparison i32/i64 (`PDP11.md` sec. 7.4/7.6): zext/sext
  of an icmp (0/1, -1/0), select over an icmp with i16, i32 or i64 arms --
  the same compare chains with a value diamond (a PHI in the merge
  block); a select with i32/i64 arms is ONE chain with a PHI per word;
  the overflow bit of `llvm.{u,s}add/sub.with.overflow` as a value and
  the value of an fcmp (one libcall) included; comparisons against 0/-1
  fold into one compare and the narrow select; the generic mask of the
  zext promotion is removed by known bits; the generic folds "a
  comparison through a shift" are switched off (`shouldAvoidTransformToShift`
  -- our shifts are libcalls);
- byte operations, the types i8/i1 (`PDP11.md` sec. 7.5): the loads and
  stores of bytes -- MOVB (a sextload or anyext load of a byte defines the
  WHOLE register, a store writes one byte only); the conversions between
  i1/i8 and i16 in registers ("movb R,R" for sext i8, "bic #177400" for
  zext i8, "neg (and x, 1)" for sext i1); i8/i1 arithmetic and comparisons
  over the promoted words -- the sign extension or the zero mask only
  where the generic code needs it; `load i1`/`store i1` as the byte 0/1;
  the EXACT narrowing of a word load to a byte (`lshr/ashr (load i16), 8`
  = a byte load at +1, `sext (trunc (load i16))` = one movb), the anyext
  one stays forbidden; unaligned data: `i16` with align 1 is a plain MOV,
  memcpy/memset with align 1 go in words;
- the multiplication i16 (`PDP11.md` sec. 8.3): with +mul/+eis the
  instruction «MUL src,Rodd» (the low 16 bits of the product, the
  destination an odd register R1/R3/R5, callee-saved and
  saved/restored around it), the immediate and register forms, the
  register-register form commutable; `mul i32/i64` of WIDER operands
  and `x * 2^k` stay libcalls (`__mulsi3`/`__muldi3`, the shift
  family -- until E3.10); without the feature the libcall `__mulhi3`
  as before; the assembler's EIS textual order is MACRO-11 «mul
  src,R» (the register operand second, a bare register -- also
  checked for jsr/xor; the E1 defect of the reversed order and the
  missing check is closed);
- the register pairs GR32Pair + the full product of i16 (`PDP11.md`
  sec. 8.3): with +mul/+eis «mul src,Reven» -- a 32-bit product in
  the pair (the even register the high word, R+1 the low one): the
  high half (signed, and unsigned with the correction), the whole
  i32/i64 product of two 16-bit operands (the i64 upper words = the
  sign extension of the high word), `trunc ((long)a * (long)b)` =
  one MUL, and `llvm.{s,u}mul.with.overflow.i16` (the flag a setcc;
  without +mul an honest fatal naming the missing instruction); the
  pairs: allocation (R0_R1/R2_R3/R4_R5), copies by words, ONE
  spill/reload pseudo per access; the way to the instruction is a
  TARGET DAGCombine -- no legalization-action changes (Custom for
  the ISD mulh nodes would have opened their generic creators);
- branching, comparisons, select, switch (as a chain of compares), the
  stock BranchRelaxation; "compare + branch" is selected as ONE
  pseudo-terminator (`BRCC_*`) that is expanded into CMP/BIT/TST + Bcc by
  the last pass before emission (`PDP11ExpandBRCC`) -- a phi copy or a
  spill can never get between the compare and its branch; the select diamond
  may lie inside a call sequence (its blocks carry the call frame size);
- calls and returns per the ABI (`PDP11.md` sec. 7.2) with result-dependent
  callee-saved registers, full prologue/epilogue (FP = R5, CFI, naked,
  dynamic alloca);
- the address of a frame slot as a value (`ADDframe` -- "mov SP|FP, Rx; add
  #off, Rx"), including the fields of locals and of byval arguments and
  select over stack-passed i32/i64 arguments;
- pass-through of i32/i64 by words;
- libcalls for operations without instructions (`PDP11.md` sec. 11,
  `libcalls.ll`): memcpy/memmove/memset, mul/div/rem i16/i32/i64, shifts,
  bit counting, soft-float f32/f64 (arithmetic, comparisons as a value,
  conversions, arguments and returns);
- octal asm output in the MACRO-11 dialect -- assembled by our own
  assembler, objects byte-for-byte.

MC layer: the complete instruction set of the 11/40 base + EIS/FIS/K1801VM1
-- a hand-written assembler with octal lexing and local labels `n$`,
assembler output, disassembler, ELF objects with `R_PDP11_*` relocations.

The criterion of stage E2 -- `llvm/test/CodeGen/PDP11/*.ll` (54 .ll tests
and one .mir test of the own pass, the
MachineVerifier in every RUN); the regression over the adjacent sets
(`MC/PDP11`, `MC/Disassembler/PDP11`, tools, MC X86/MSP430) is green.

**Known limits** -- all of them are honest diagnostics (the executable list
is `llvm/test/CodeGen/PDP11/unsupported.ll`): atomics,
multiplication with overflow; musttail, va_start, invoke/landingpad
(exceptions are outside the spec's scope), frame > 64K -- fatal.

**No open defects.** (The three defects found at/after the E2.5 fix are
closed. The two target ones: the crash on "the address of a frame slot
with an offset as a value" -- `PDP11-STATE-EN.md` sec. 3.12, the test
`frame-value.ll`; the MachineVerifier failure of a select diamond inside a
call sequence -- sec. 3.13, the test `select-call.ll`. The common one,
defect (c): an assertion crash "Instr already indexed" in the pass
`machine-sink` at -O1..-O3 in the new pass manager, an assertions build
only -- `MachineSinking::PerformTrivialForwardCoalescing` erased a copy
without updating the cached SlotIndexes, then a critical edge split of the
same pass indexed a new instruction at the recycled address; not wrong
code. The upstream had found and fixed the same defect independently
(PR #238888, merged 2026-11-05); our fix is the backport: machine-sink
passes no SlotIndexes/LiveIntervals to the split, one common file
`llvm/lib/CodeGen/MachineSink.cpp`, provably behavior-neutral -- the asm
of every test is byte-identical. The tests: the target's
`sink-select-crash.ll` + the upstream reproducer line in
`X86/setuge.ll` -- sec. 3.15.)

## Stage history

- E0 -- registration: Triple, ELF (`EM_PDP11`, e_flags, relocations),
  TargetInfo; the LLVM tools read PDP-11 ELF.
- E1.1-E1.7 (2026-12-14) -- MC layer: instruction TD, hand-written
  AsmParser, InstPrinter, CodeEmitter, AsmBackend (fixups, relaxation),
  ELFObjectWriter, Disassembler.
- E2.1-E2.5 (2026-12-14) -- CodeGen: skeleton -> machine layer -> first
  instructions (ret, i16 arithmetic) -> legalization and memory -> branching
  and comparisons.
- E2.6 (2026-12-15) -- calls, returns, frame; octal asm output (the
  `MCAsmInfo::printInt` hook in the common MC code).
- E2.7 (2026-12-15) -- finalization: test coverage, fix of a common
  `UnreachableBlockElim` bug (an upstream candidate), the target's libcall
  record (`PDP11SystemLibrary`), full regression.
- E3.1 (2026-12-16) -- libcall names and fallback paths: `PDP11SystemLibrary`
  describes 196 names (integers i16/i32/i64, soft-float f32/f64, libm,
  memory); mul/div/rem, shifts, bit counting, sdivrem and soft-float go
  through libcalls instead of "Cannot select"; the register class check in
  spills was fixed.
- E3.2 (2026-12-16) -- i16 logic: and ("COM; BIC", "BIC #~mask"), xor, not,
  bswap; target support in `update_llc_test_checks.py`.
- E3.3 (2026-12-17) -- multiword ADD/SUB i32/i64: target nodes
  ADD32/ADD64/SUB32/SUB64 -> ADD/ADC and SUB/SBC chains (forms ADC_r/SBC_r),
  constant forms; the E2.5 defect (phi copies between CMP and Bcc) was found
  along the way.
- The E2.5 fix (2026-12-17) -- "compare + branch" as one pseudo-terminator
  `BRCC_*` / `BRBIT_*` (the select diamond included) expanded by the last
  pass before emission; the test `cmp-branch.ll`; two older defects of
  select were found and recorded.
- The fix of defect (a) (2026-12-18) -- the pattern of `ADDframe` takes a
  fresh TargetFrameIndex (the XForm `to_tframeindex`) instead of the raw
  FrameIndex node; the defect covered any "add FI, imm" that stays a value
  (the address of a local's field in a call, ptrtoint, byval), at every
  opt level including -O0 -- an honest fatal; the test `frame-value.ll`.
- The fix of defect (b) (2026-12-18) -- the blocks of the select diamond
  inherit the call frame size at the point of insertion (the canon of
  X86/RISCV/AVR: `setCallFrameSize(TII.getCallFrameSizeAt(MI))`); the
  defect fired for any select diamond the scheduler placed inside the call
  sequence of a call with two or more arguments (the legacy pipeline at
  -O1+ with `-verify-machineinstrs`); not wrong code; the test
  `select-call.ll`. On the way: an assertion crash in the common pass
  `machine-sink` (the new PM, -O1+) was found and recorded as an open
  defect (c).
- The fix of defect (c) (2026-12-21) -- a BACKPORT of the upstream fix (the
  upstream had found the same defect independently: llvm-project PR #238888,
  merged 2026-11-05): machine-sink passes no SlotIndexes/LiveIntervals to
  the split at all; one common file `llvm/lib/CodeGen/MachineSink.cpp`
  (+9/-20), provably behavior-neutral (the asm of every test is
  byte-identical); the test `sink-select-crash.ll` (the minimal
  reproducer) + the upstream reproducer line in `X86/setuge.ll`. No open
  defects remain.
- E3.4 (2026-12-22) -- branching on comparisons i32/i64: target nodes
  BR_CC_WIDE2/WIDE4 -> pseudos BRCCW* expanded by a custom inserter into
  chains of compare blocks (one BRCC per block); three Custom actions
  because the SETCC result is i1 in this LLVM (BR_CC, BRCOND -- it also
  takes `br (fcmp)` -- and a marker for the value of a comparison, an
  honest fatal until E3.5). Along the way: the OBJ block of `i64.ll`
  turned out to be dead since E3.3 (no RUN line) -- restored; the new
  functions are verified not only by lit but by EXECUTING their object
  code against the IR semantics (1.5 million cases).
- E3.5 (2026-12-22) -- the VALUE of comparisons i32/i64: the node family
  SELECT_CC_WIDE{2,4} (+ the multi-result forms M2/M4) -> pseudos
  SELCCW* expanded by a custom inserter into the same compare chains
  with a value diamond (a PHI per result); three Custom hooks (the SETCC
  copy, SELECT_CC with wide compare operands on the operand path, SELECT
  with a wide result on the result path); the generic "and x, 1" mask is
  removed by a known-bits hook. Along the way: the hook
  `shouldAvoidTransformToShift` (the generic "comparison through a shift"
  folds produced a shift libcall instead of "tst; blt" -- there since
  E2.5 for i16 too); a residual common-code bug (a stale SlotIndexes
  cache after Early Tail Duplication + RenumberBlocks, an assert in the
  new PM at -O1+) is avoided in the target and recorded as an upstream
  candidate; `i32-diag.ll` -> `i32-pass.ll` (no target fatal "until E3"
  remains); 361 628 executed cases of the new functions, 0 mismatches.
- E3.6 (2026-12-23) -- byte operations i8/i1: the CodeGen forms
  MOVB_rr/rm/mr/im mapped to the canonical MOVB (sextload/anyext-load,
  truncstore, the sign extension of i8 in a register) + one Pat
  ("neg (and x, 1)" for sext i1); two legalizer actions only (zextload i8
  = Expand, the loads of i1 = Promote); `shouldReduceLoadWidth` allows the
  exact narrowing of a word load to a byte and keeps the anyext one
  forbidden (AssertZext over a sign-extending byte load would compare full
  registers wrongly); `allowsMisalignedMemoryAccesses` = true. No "Cannot
  select" remains on i8/i1. Along the way: a GENERIC assert of the clang
  Debug build (DAGCombiner.cpp:21835, reproduced for x86_64; not in the
  Release + assertions build) -- recorded as an upstream candidate and
  avoided in the test; 686 486 executed cases of the new functions, 0
  mismatches.
- E3.7 (2026-12-24) -- the multiplication i16: with +mul/+eis the node
  `PDP11ISD::MUL` and the forms `MUL_rr`/`MUL_ir` (out `GR16Odd`, the
  sources `GR16Alloc`, tied, commutable) select «MUL src,Rodd» -- the
  low 16 bits of the product; the action is Custom/LibCall by
  `STI.hasMUL()`; MULHS/SMUL_LOHI stay Expand, so `mul i32/i64` stay
  libcalls and `x * 2^k` stays a shift libcall until E3.10; no memory
  form (E4). The subtarget now creates its TargetLowering AFTER the
  feature parsing (the Mips canon; before, `hasMUL()` in the
  TargetLowering constructor was always false -- the MUL would never
  have been selected). TOGETHER: the assembler's EIS textual order is
  fixed to MACRO-11 «mul src,R» (binutils REG_OP_REV) with a
  bare-register check (the EIS four and jsr/xor; the E1 defect: «mul
  #3,r1» used to assemble silently into «mul PC,R1»; the MCInst
  layout is unchanged; 4 MC tests rewritten, `eis-syntax-invalid.s`
  added). Tests: `mul-eis.ll` (25 functions + MIR + the diff-based
  equivalence +mul/vm1g/new-PM vs +eis), `mul-noeis.ll` (the libcall,
  vm1a/lsi11 == generic, no mul at all), `cpu-vm1g-mul.ll` (vm1g: mul
  but no div/ash -> the libcalls; the EF flags 0x1C); 410 RUN lines in
  40 tests; the regression 1153 = 1097 + 55 + 1 over the 9 paths (the
  PASS names 1093 -> 1097, exactly the four new tests), the extended
  run 5652 unchanged; 206 060 executed cases, 0 mismatches (also on
  the user's Debug build for the scheduler-sensitive loop). Found on
  the way: a pre-existing generic crash `llvm.smul.fix.i16` (an
  E3.14 candidate, no owner yet); the control build's ninja deps log
  records almost nothing -- after a header change the PDP11 objects
  are force-rebuilt (lesson 193).
- E3.8 (2026-12-25) -- the register pairs GR32Pair + the full product
  of i16: the node `PDP11ISD::MUL_LOHI` (two i16 results lo/hi)
  reached by a TARGET DAGCombine (ISD::MUL/SMULO/UMULO; NO
  legalization-action changes -- Custom for the ISD mulh nodes would
  have opened their generic creators: the mulh division chains, the
  schoolbook mul i32/i64); the pair is built by the C++ selector as
  MACHINE nodes (REG_SEQUENCE with the register-class index,
  IMPLICIT_DEF for the unread lane, EXTRACT_SUBREG for the used
  words, the value type i16 for the scheduler) -> `MUL_PAIR_rr/ir`
  (GR32Pair, tied) -> the canonical «mul src,Reven»; both operands
  unsigned -> `correctUnsignedHigh`; the i64 upper words = the sign
  extension of hi (a real codegen bug found by the simulator in the
  rehearsal, fixed before the tree was touched);
  `llvm.{s,u}mul.with.overflow.i16` -> the node + setcc (the flag
  unused -> the plain mul of E3.7; without +mul an honest fatal with
  the new message; i32/i64 -> E3.14); the pairs' infrastructure:
  copyPhysReg by words, ONE spill/reload pseudo per access
  (SPILL_PAIR/RELOAD_PAIR -> expandPostRAPseudo). Tests:
  `mul-pair.ll` (26 functions), `mul-overflow.ll` (8); 457 RUN lines
  in 42 tests; the regression 1155 = 1099 + 55 + 1 (the PASS names
  1097 -> 1099, exactly the two new tests), the extended run 5652
  unchanged; 206 098 executed cases, 0 mismatches (also on the
  user's Debug build, with +eis and on the default CPU alike). The
  opcode enum: the two new pseudos sort before every non-pseudo ->
  the MIR-pinned Bcc_cg opcodes of five old tests renumbered +2
  (109 pins, the driver e38-renum.py). Found on the way: the second
  pre-existing generic crash (`llvm.smul.fix.i32`, scale != 0, an
  assert in the type legalizer -- an E3.14 candidate).
- E3.9 (2026-12-25) -- the division i16 signed: SDIV/SREM i16 ->
  Custom at +eis (otherwise a libcall), LowerDIVREM -> the node
  `PDP11ISD::DIVREM` -> the pseudo `DIVMOD_rr/ir` (early clobber) ->
  «mov dividend,Rodd; sxt Reven; div src,Reven» after regalloc; the
  lever `isIntDivCheap(i16, i1)` on every CPU (the deviation P1/T:
  the default CPU keeps one libcall per operation, the «(x % C) ==
  0» crash of E3.8 is gone, the lost «x % -1 = 0» is returned by a
  target DAGCombine). Tests: `div-eis.ll` (33 functions), `udiv.ll`
  (12) -- llvm.sdivrem is not an IR intrinsic, two tests, not three;
  502 RUN lines in 44 tests; the regression 1157 = 1101 + 55 + 1
  (the PASS names 1099 -> 1101, exactly the two new tests), the
  extended run 5652 unchanged; 532 056 executed cases, 0 mismatches
  (also on the user's Debug build, with +eis and on the default CPU
  alike). The opcode enum: the two new pseudos sort before every
  non-pseudo -> the MIR-pinned Bcc_cg opcodes of seven old tests
  renumbered +2 (113 pins, the driver e39-renum.py). Found on the
  way (all pre-existing): the VLA + call-frames miscompile at -O1+
  (the owner: the proposed E3.9b), the rotations i16 crash (E3.10),
  and the known upstream candidate No. 7 re-surfaced through the
  draft (avoided: the natural alignment on loads from globals).
- E3.9b (2026-12-25) -- the fix of the VLA + call frames miscompile
  (found by the E3.9 simulator; pre-existing since E2.6, -O1+ in both
  pipelines): a libcall of a pure node is chained from the ENTRY node,
  the SP accesses of the body (a dynamic alloca, llvm.stacksave/
  stackrestore) hang on the IR chain, and the SD schedulers ignore the
  physical-register dependencies -- the SP write (or the copy of SP for
  stacksave) landed inside a call frame. The fix (target code only: 4
  files +354/-3): every SP access of a block and every pure-node libcall
  of the block get a chain dependence -- of the two lowerings the one
  done second (SelectionDAG::Legalize visits the nodes in the reverse
  order of creation) is chained after the first, in the direction
  consistent with the data; the MIR level needs nothing. Tests: the new
  `vla-call.ll` (10 functions, 14 RUN lines), `select-call.ll` (sel_vla
  at -O0: the stacksave copy after the size libcall's frame); the new
  criterion of every step -- the call-sequence scan over every positive
  test x {default, +eis} x -O0/-O1/-O2 x both pipelines (0; the E3.9
  tools: 12 and 4); the regression 1158 = 1102 + 55 + 1 (the PASS names
  1101 -> 1102), the extended run 5652 unchanged; 244 528 executed
  cases, 0 mismatches (the control and the user's Debug builds x {the
  default CPU, +eis}); with the E3.9 tools 7131 mismatches of 31132 at
  -O2. The design took three attempts (two left the DAG cyclic or
  unordered -- lessons 229-232).
- E3.10 (2026-12-26) -- the shifts and the rotations i16 by a constant
  (the table of `PDP11.md` sec. 8.1) + the owner of the rotation crash
  (found at E3.9, pre-existing: "Cannot select: i16 = rotl" -- ROTL/ROTR
  i16 were Legal by default without a pattern). SHL/SRA/SRL i16 (Custom
  since E3.1) and the new Custom ROTL/ROTR i16 are lowered by one entry,
  LowerShift: a constant amount gives ONE target node -> ONE pseudo --
  SHL16/SRA16/SRL16, expanded IN PLACE after regalloc (like the E3.9
  DIVMOD: only there the N-chain "tst; sxt" of sra #15 is unbreakable),
  or ROTL16/ROTR16, a custom inserter (the right rotation needs a temp
  copy: ROR is a 17-bit shift through C; with +eis 4..15 -- ASHC by an
  odd register). The variable amounts and the loop class 4..7/12..14
  without EIS stay libcalls (E3.11). On the way: "x * 2^k" -> asl/ash,
  sext i16 -> i32/i64 -> "tst; sxt". Tests: the new
  `shift-const-noeis.ll`, `shift-const-eis.ll`, `rotate.ll` (155
  functions); the old tests updated for the 33 functions whose code
  changes (each had a shift libcall before); 110 MIR pins renumbered +7
  (every Bcc_cg opcode). The
  regression 1161 = 1105 + 55 + 1 (the PASS names 1102 -> 1105, exactly
  the three new tests), the extended run 5652 unchanged; 1 240 240
  executed cases, 0 mismatches; the hazard scan 0 with the new rules;
  litfail 24/24; the user's Debug build: 563/563 RUN lines, the known 6
  byte diffs. Found on the way: the per-use CopyFromReg instability
  between builds (lesson 246 -- a test rotates a value computed in the
  same block).
- E3.11 (2026-12-29) -- the SOB loops: the shifts and the rotations
  i16 by a VARIABLE amount and by the constants of the loop class
  (4..7, 12..14 without EIS; `PDP11.md` sec. 8.1) + the EIS forms with
  a register count (ASH_rr/ASHC_rr/ASHC_PAIR_rr) + the owner of an
  E3.10 miscompile (found at the preparation: llvm.fshl/fshr.i16(x, x,
  n) with n >= 16 gave 0 -- the rotation amount is mod 16, the
  decomposition did not mask it). The variable amounts and the loop
  class: one target node per operation (SHLV/SRAV/SRLV/ROTLV/ROTRV) ->
  the pseudos SHL16L/...16V, ROTL16V/ROTR16V, a custom inserter
  (emitShiftLoop): the loop with the fused BRCC_r zero check, the
  loop-carried value and the counter as PHIs, the back edge "dec Rc;
  tst Rc; bne L" (NOT SOB_cg from the inserter -- a terminator that
  defines a loop-carried value cannot be looped back at -O0: PHIElim
  copies before the first terminator, the fast allocator stores after
  the def); the command SOB is formed after regalloc by the new own
  pass PDP11FormSOB (addPreEmitPass, before BranchRelaxation; in range
  only -- the body <= 62 words; otherwise the pair stays, the sec. 12
  form). SOB_cg is a CodeGen branch now (analyzeBranch, irreversible,
  the exact range; the canonical SOB got its CodeGenToMC row). The
  option -pdp11-shift-loops=false: libcalls / the masked decomposition;
  minsize never picks the libcall under this ABI (the cost function
  exists). Tests: the new `shift-sob-loop.ll`, `shift-var.ll`,
  `shift-minsize-libcall.ll`, `shift-sob-form.mir` (the first .mir
  test: the pass on post-RA MIR); `rotate.ll` and the two
  `shift-const-*.ll` regenerated; the old tests updated for the 65
  functions whose code changes (each had a shift libcall before;
  libcalls.ll pins the three libcall names by the no-loop RUN lines);
  `pointers.ll` += gepvar; 114 MIR pins renumbered +3 (every Bcc_cg
  opcode). The regression 1165 = 1109 + 55 + 1 (the PASS names
  1105 -> 1109, exactly the four new tests), the extended run 5652
  unchanged; 1 946 480 executed cases + 28 464 in the no-loop mode,
  0 mismatches; the E3.10 miscompile reproduced on the preserved
  E3.10 tools and gone; the hazard scan 0 with the SOB-loop
  structure rules (fused and unfused); litfail 35/35; the user's
  Debug build: 634/634 RUN lines, the known 6 byte diffs. Found on
  the way: the design correction above (lessons 254-255), the
  REG_SEQUENCE/EXTRACT_SUBREG rules of BuildMI (256), "llc has no
  -mllvm" (257), the silent --old override of the simulator (262).
- E3.12 (2026-12-31) -- the shifts i32/i64 (`PDP11.md` sec. 8.2) by
  the customer's clause "the loop at n >= 4 is an optional
  requirement -- where possible do it more efficiently": n = 16q + r
  -- the word moves for q are the DAG's (zeros; the sign -- one "tst;
  sxt"), the remaining M words shift by r through the i16 table
  (M = 1) or ONE target node per width (PDP11ISD::SHL32/.../SRL64 ->
  the pseudos SHL32/...64V; M = 3 -- the 64 node with one dead word)
  and the custom inserter emitWideShift: the chain x r while it is not
  longer than the loop -- BY SIZE (i32 shl/sra r <= 3, srl r <= 2, i64
  r <= 2; a tie -> the chain), otherwise the SOB loop with the
  multiword body (the E3.11 structure: the PHIs, "dec; tst; bne" ->
  sob by PDP11FormSOB); at +eis for i32 "ashc" over the pair (hi in
  the EVEN register): the NEW form ASHC_PAIR_ri "ashc #r,Reven" (srl
  -- + "bic #<the top r bits>"), the register ASHC_PAIR_rr; the
  variable srl stays the loop (two pairs are wrong for n > 16 and
  twice the size); i64 has no EIS form. The libcall -- only
  -pdp11-shift-loops=false / minsize. Every Bcc_cg +1 -- 267 pins
  renumbered (incl. the MIR INPUT of shift-sob-form.mir). Tests: the
  new `shift32-sob.ll` (42 functions) and `shift64-sob.ll` (51) from
  one table (the IR and the simulator SPEC); the sections of `i32.ll`
  (12 functions) and `i64.ll` (11): the shifts, sext/zext/trunc i32
  <-> i64, bswap; the old tests updated for the 12 functions whose
  code changes (each had an i32/i64 shift libcall before;
  libcalls.ll pins the six libcall names by the no-loop RUN lines).
  The regression 1167 = 1111 + 55 + 1 (the PASS names 1109 -> 1111,
  exactly the two new tests), the extended run 5652 unchanged;
  4 145 568 executed cases (the control and the Debug build), 0
  mismatches; the hazard scan 0 (the rule (6) extended with the
  multiword chains); litfail 42/42; the user's Debug build: 682/682
  RUN lines, the known 6 byte diffs. Found on the way (before or at
  the first probes): the node chosen by the width instead of M; the
  EIS estimate without the pair's CSR; the EIS variable-srl draft
  wrong for n > 16 -- its self-test pool was 0..8 (lesson 271); a
  wrong SPEC never executed before (273); the poison amounts in a
  pool (272).
- E3.13 (2027-01-01) -- the indirect jumps (`PDP11.md` sec. 7.4/12): a
  dense switch (the LLVM thresholds: >= 4 cases, density 10 %) is a
  table of block addresses in .rodata (printed by the common AsmPrinter)
  and the jump through it in the spec's form «asl Rt,Ridx; jmp
  @.LJTI<fn>_<i>(Rt)» (mode 7, the displacement = the table symbol): the
  pseudo BR_JT with the custom inserter emitJumpTable -- the index x2 as
  the tied ASL_r on a fresh vreg (a copy only when the index lives
  after the jump); the forms JMP_r «jmp @Rn» (indirectbr by the ISD
  pattern) and JMP_JT, all three isIndirectBranch and unanalyzable for
  analyzeBranch; the SDNode PDP11ISD::BR_JT; JumpTable/BR_JT Custom
  (LowerJumpTable = the Wrapper, LowerBR_JT). The table address is not
  materialized (the PIC form -- E7); "X(R) with a symbolic offset" is not
  needed (the MC layer has it since E1); the opcode pins of the MIR
  tests do not move. FOUND AND FIXED: the block tail moved into the
  merge block of a select diamond (E2.5/E3.5) could rely on an implicit
  fall-through into the next block (the jump-table header emits no BR;
  visitUncondBr at -O1+) and fell into the other arm -- a wrong code at
  -O0 with a table i32/i64, the MachineVerifier after ISel at -O1+ on
  HEAD; makeFallthroughExplicit (a BR_cg after analyzeBranch of the
  moved tail) in both diamond inserters. Tests: the new `jumptable.ll`
  (25 functions from one table: the tables of every shape, indirectbr,
  the regression of the fix; CHECK/OPT/EIS/OBJ/RELOC/MIR/MIR0/EXP), the
  header of `switch.ll`, the JT/BRIND items of `unsupported.ll` removed.
  The regression 1168 = 1112 + 55 + 1 (the PASS names 1111 -> 1112,
  exactly the new test), the extended run 5652 unchanged; the simulator
  446 276 executed cases (the self-test on the E3.12 tools, the control
  and the Debug build), 0 mismatches; the old tests against the E3.12
  replay stand 188 of 188 identical; the hazard scan 0; litfail 19/19 +
  every selected RUN line red on the E3.12 tools; the user's Debug
  build: 700/700 RUN lines, the known 6 byte diffs. Found on the way
  (at the first probes): the diamond fall-through (283), tjumptable as
  an operand class (282), CMP = src - dst when reading the range check
  (284), `git checkout` under autocrlf (285), a constant chain folds at
  -O0 (286), the SPEC feeding UB (287).

Details and decisions -- `PDP11.md` sec. 20.

Directory layout -- after the fashion of `llvm/lib/Target/MSP430` (see
section 4 of the document `PDP11.md`).
