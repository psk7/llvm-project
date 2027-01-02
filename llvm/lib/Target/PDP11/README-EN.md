# PDP-11 backend for LLVM

Experimental backend for the PDP-11 architecture (primarily for the
K1801VM1A/K1801VM1G microprocessors and the DEC LSI-11/PDP-11/40).

This is the English working copy of the target README. The Russian original
`README.md` is frozen as of 2026-12-17 (state after step E3.3) and is no
longer updated; this file is maintained instead. The file was compacted at
E3.14 (2027-01-01): the per-step changelog is one line per step -- the
details are in `PDP11.md` sec. 20 (the decision log) and in git.

- **Full spec**: `PDP11.md` in the root of the tree -- the single source of
  truth for all decisions (ABI, instruction set, stages E0-E8) and the
  decision log (sec. 20).
- **Operational status**: `PDP11-STATE-EN.md` in the root of the tree
  (mandatory reading before continuing the work: the environment and the
  recipe, what is built and how it is arranged, the invariants, the E4
  plan and its input, the tools). The Russian original `PDP11-STATE.md` is
  frozen as of 2026-12-17 and is kept only as a reference.
- **API lessons** (TableGen / LLVM 23): `PDP11-LESSONS-EN.md` in the root of
  the tree (numbered; an index by step at the top).
- **Target triple**: `pdp11-unknown-none-elf`.
- **Enabling in the build**: `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`.

## Current state (2027-01-02): the stages E0, E1, E2 and E3 are complete

E0 (the architecture registration), E1 (the MC layer), E2 (the minimal
CodeGen) and E3 (the types i1/i8/i32/i64: the logic, the multiword ADD/SUB,
the comparisons -- branching and value --, the byte operations, the
multiplication and division at +mul/+eis, the shifts and rotations with the
SOB loops, the indirect jumps and the jump table, the libcalls, i128 and the
overflow intrinsics) are done; stage E3 was closed by its finalization
E3.14. The next stage -- E4 (the full addressing modes in CodeGen, RMW,
auto-increment/decrement, the removal of the comparisons, atomics; `PDP11.md`
sec. 2/9/10) is planned and approved by the user (2027-01-02:
`PDP11-STATE-EN.md` sec. 4.6 -- 14 steps in 6 blocks + the reserve, the
decisions in sec. 4.6.4; the execution is not started).

`llc` works in both pipelines (legacy and `-enable-new-pm`) at -O0..-O2:

- i16 arithmetic and logic (add/sub/or/bic/and/xor/not/bswap), i16
  load/store, globals and pointers (the modes `(R)`, `@R`, `X(R)`, `#imm`,
  `@#A`); i32/i64 (and i128) by words: and/or/xor, ADD/ADC and SUB/SBC chains
  (`PDP11.md` sec. 7.4), the comparisons, select, the shifts, bswap,
  sext/zext/trunc, the overflow intrinsics
  llvm.{s,u}{add,sub,mul}.with.overflow of every width;
- branching on comparisons: i16 -- "compare + branch" as ONE
  pseudo-terminator (`BRCC_*`) expanded into CMP/BIT/TST + Bcc by the last
  pass before emission (`PDP11ExpandBRCC`) -- a phi copy or a spill can never
  get between the compare and its branch; i32/i64 -- a chain of "CMP word;
  Bcc" blocks (one analyzable pseudo-terminator per block); comparisons
  against 0/-1 fold into one compare; branching on fcmp and on the overflow
  bit go through the same chains; switch -- a chain of CMP or a jump table
  «asl Rt,Ridx; jmp @.LJTI<fn>_<i>(Rt)» (the LLVM thresholds); indirectbr --
  «jmp @Rn»; the stock BranchRelaxation;
- the VALUE of a comparison (i16, i32, i64): zext/sext of an icmp, select --
  the compare chain with a value diamond (a PHI in the merge block); a
  select with i32/i64 arms is ONE chain with a PHI per word; the select
  diamond may lie inside a call sequence (its blocks carry the call frame
  size);
- byte operations, the types i8/i1 (`PDP11.md` sec. 7.5): the loads and
  stores of bytes -- MOVB (a sextload or anyext load of a byte defines the
  WHOLE register, a store writes one byte only); the conversions between
  i1/i8 and i16 in registers; the EXACT narrowing of a word load to a byte
  (the anyext one stays forbidden); unaligned data;
- the multiplication i16 (`PDP11.md` sec. 8.3): with +mul/+eis «MUL src,Rodd»
  (the low 16 bits, an odd destination register), the immediate and register
  forms; the full product of two 16-bit operands -- one MUL into a register
  pair (even = the high word, odd = the low one); `mul i32/i64` of wider
  operands -- libcalls; without the feature `__mulhi3`; the signed division
  i16: with +eis «mov a,Rodd; sxt Reven; div src,Reven» (the quotient in the
  even register, the remainder in the odd one); udiv/urem and the wider
  divisions -- libcalls; the rotations i16;
- the shifts (`PDP11.md` sec. 8.1/8.2): i16 by a constant -- the instruction
  sequences of the table (one pseudo per operation, expanded after regalloc
  or by a custom inserter); the variable amounts and the loop class -- SOB
  loops (the custom inserter builds the loop, the own pass `PDP11FormSOB`
  forms the SOB command after regalloc; at +eis the variable amounts are
  ASH/ASHC); i32/i64 -- the word moves as the DAG's, the chains x r while not
  longer than the loop (by size), the SOB loops with a multiword body, at
  +eis for i32 «ashc» over the pair; the option `-pdp11-shift-loops=false`;
- calls and returns per the ABI (`PDP11.md` sec. 7.2) with result-dependent
  callee-saved registers, the full prologue/epilogue (FP = R5, CFI, naked,
  dynamic alloca); every SP access of the body and every pure-node libcall
  of the block are chain-ordered (the fix of the VLA + call frames
  miscompile);
- the address of a frame slot as a value (`ADDframe` -- "mov SP|FP, Rx; add
  #off, Rx"), including the fields of locals and of byval arguments;
- libcalls for the operations without instructions (`PDP11.md` sec. 11,
  `libcalls.ll`): 196 names -- memcpy/memmove/memset, mul/div/rem i16/i32/
  i64, shifts, bit counting, soft-float f32/f64 (arithmetic, comparisons as
  a value, conversions, arguments and returns);
- octal asm output in the MACRO-11 dialect -- assembled by our own
  assembler, objects byte-for-byte.

MC layer: the complete instruction set of the 11/40 base + EIS/FIS/K1801VM1
-- a hand-written assembler with octal lexing and local labels `n$`, the
octal output, the disassembler, ELF objects with `R_PDP11_*` relocations.

The tests: `llvm/test/CodeGen/PDP11/` -- 57 .ll tests and one .mir test
(741 RUN lines, the MachineVerifier in every RUN); the regression over the
adjacent sets (`MC/PDP11`, `MC/Disassembler/PDP11`, the tools, MC X86/
MSP430) is green.

**Known limits** -- all of them are honest diagnostics (the executable list
is `llvm/test/CodeGen/PDP11/unsupported.ll`): atomics (E4); inline asm with
register constraints (E6; without operands it works); multiplication with
overflow of i16 without +mul (there is no full 16x16 product; i32/i64
compile on every CPU); llvm.{s,u}mul.fix[.sat] i16/i32 (outside the spec);
the division i128 (the libcall names are opted out); musttail, va_start,
invoke/landingpad (the exceptions are outside the spec's scope), a frame >
64K -- fatal.

**No open defects.** The defects found and fixed along the way (the tests):
a phi copy between the compare and the conditional branch (cmp-branch.ll);
the crash on "the address of a frame slot with an offset as a value"
(frame-value.ll); the MachineVerifier failure of a select diamond inside a
call sequence (select-call.ll); the assertion crash "Instr already indexed"
in the common pass `machine-sink` (the backport of the upstream fix;
sink-select-crash.ll); the VLA + call frames miscompile (vla-call.ll); the
miscompile of the variable rotation by n >= 16 (rotate.ll); the implicit
fall-through of a block tail moved into a select diamond's merge block
(jumptable.ll). Details -- `PDP11-STATE-EN.md` sec. 3.2, `PDP11.md` sec. 20.

## Stage history (one line per step; the details -- `PDP11.md` sec. 20, git)

- E0 (2026-12-13) -- the registration: Triple, ELF (`EM_PDP11`, e_flags,
  relocations); the LLVM tools read PDP-11 ELF.
- E1.1-E1.7 (2026-12-14) -- the MC layer: the instruction TD, the
  hand-written AsmParser, the InstPrinter, the CodeEmitter, the AsmBackend
  (fixups, relaxation), the ELFObjectWriter, the Disassembler.
- E2.1-E2.7 (2026-12-14/15) -- the minimal CodeGen: the skeleton, the machine
  layer, the first instructions, the legalization and memory, branching and
  comparisons, calls/frame + the octal output, the finalization (a fix of a
  common `UnreachableBlockElim` bug, the libcall record
  `PDP11SystemLibrary`).
- The E2.5 fix and the fixes of defects (a), (b), (c) (2026-12-17/21) -- the
  fused "compare + branch"; the fresh TargetFrameIndex in the ADDframe
  pattern; the call frame size of the select diamond's blocks; the backport
  of the upstream fix of `machine-sink`.
- E3.1 (2026-12-16) -- the libcall names and the fallback paths (196 names).
- E3.2 (2026-12-16) -- i16 logic: and ("COM; BIC"), xor, not, bswap; the
  PDP11 support in `update_llc_test_checks.py`.
- E3.3 (2026-12-17) -- the multiword ADD/SUB i32/i64 (ADD/ADC, SUB/SBC).
- E3.4, E3.5 (2026-12-22) -- the comparisons i32/i64: the branching (the
  chains of compare blocks) and the value (the chains + the value diamonds).
- E3.6 (2026-12-23) -- the byte operations i8/i1: MOVB, the conversions, the
  exact narrowing of a load, unaligned data.
- E3.7 (2026-12-24) -- the multiplication i16: «mul src,Rodd» at +mul; the
  assembler's EIS textual order fixed to MACRO-11.
- E3.8 (2026-12-25) -- the register pairs GR32Pair + the full product of i16
  («mul src,Reven»), mul.with.overflow i16.
- E3.9, E3.9b (2026-12-25) -- the division i16 signed (DIV, SDIVREM at +eis);
  the fix of the VLA + call frames miscompile (the chain order at the SDAG
  level; the call-sequence scan).
- E3.10, E3.11, E3.12 (2026-12-26..31) -- the shifts and rotations i16 by a
  constant (the table of sec. 8.1); the SOB loops for the variable amounts
  (the pass PDP11FormSOB; the option -pdp11-shift-loops); the shifts i32/i64
  (the chains / the loops / «ashc»).
- E3.13 (2027-01-01) -- the indirect jumps: indirectbr «jmp @Rn»; the jump
  table «asl; jmp @tbl(R)» in .rodata; the latent fall-through defect of the
  select diamonds found and fixed.
- E3.14 (2027-01-01) -- the finalization: the review of the spec sec. 17
  coverage; i128 (the generic expansion) and the overflow intrinsics of
  every width fixated by tests and executed by the simulator;
  mul.with.overflow i32/i64 (one libcall `__muldi3` of the double width /
  the generic expansion) on every CPU; mul.fix = an honest fatal (the
  pre-existing generic crashes); the state documents compacted.

Directory layout -- after the fashion of `llvm/lib/Target/MSP430` (see
section 4 of the document `PDP11.md`).
