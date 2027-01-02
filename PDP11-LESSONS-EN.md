## 5. Lessons about the TableGen / LLVM 23 API (so as not to step on the same rakes again)

**Index by step** (added at E3.14; the numbers are referenced from the
sources, the tests and `PDP11.md` sec. 20 -- they never change, new lessons
are only appended):

| Items | The step / the topics |
|---|---|
| 1-45 | E1: the TD bits and the MC classes (1-20), the hand-written assembler, the directives, the local labels `n$`, the fixups, the relaxation, the disassembler's Size contract, the tools' printing (21-45) |
| 46-72 | E2: the skeleton and the TD/MSVC pitfalls (46-49), the machine layer, ISel, the legalization order, the branches (50-60, 62-63), the directives/printInt/the E2.7 defects/the frame offsets/EH (61, 64-69), FileCheck/lit, PowerShell/Cyrillic, -O2 in both pipelines (70-72) |
| 73-79, 82-90 | E3.1: the LibCall action's limits, the expanded types' dispatcher, isOperationLegalOrCustom, the composition of DefaultRuntimeLibcallImpls, the libcall names, LegalizeOp's asserts, the spill class check, EXTRACT_ELEMENT, despeculateCountZeros, the wide node creators, CHECK-COUNT, the octal asm / the decimal MIR |
| 80-81 | The environment: the F: crash (a DirIOError = STOP), the control configuration |
| 91-99 | E3.2: the custom inserter in SSA, a new CodeGen form vs the canonical, AddOperand's getSExtValue, the single-use PatFrag, the stale read tool, the numbers cross-checked with a tool, update_llc_test_checks.py |
| 100-110 | E3.3: ReplaceNodeResults' contract, isDead and PSW, "x - c" -> "add x, -c", the DEFECT E2.5 found, the flag chains and the scheduler |
| 111-120 | The E2.5 fix: the fused pseudo-terminator, the pass order, a pass for both pipelines, insertBranch from Cond, the MIR YAML, "ours or pre-existing?" |
| 121-128 | The fix of (a): the raw FrameIndex in a pattern, a defect by its MECHANISM, SDNodeXForm without Defs, the OBJ block's opt level, the edit tool and Cyrillic |
| 129-138 | The fix of (b): the call frame size of the inserter's blocks, where the MachineVerifier runs, -run-pass in the new PM, defect (c), FileCheck literals, a failing probe is a new defect until proven otherwise, the fixb-* tools |
| 139-141 | The fix of (c): the upstream first, fixa-probe.py and the globals, a common-code step and the shared-lib build |
| 142-150 | E3.4: the world of i1, the builder's inversions, how to read our CMP, FinalizeISel's scan, the FileCheck conventions, the regeneration cycle, the EXP blocks, the replay stand and the Debug build |
| 151-159 | E3.5: the value forms, where a Custom hook fires, the visit order, the known bits, shouldAvoidTransformToShift, the bare-branch arm, the name-sorted opcode enum, a multi-result profile |
| 160-176 | E3.6: the promotion of i8/i1, the anyext trap, load i1, the TableGen drafts before the tree, allowsMisalignedMemoryAccesses, shouldReduceLoadWidth, the negative control, the simulator, the Debug build's generic assert, Storage Sense |
| 177-194 | E3.7: the features in the TargetLowering constructor, the private build, the EIS textual order, the name-sorted enum, visitMUL, the tied pair with different classes, the simulator's first argument, the unreliable incremental build, the session discipline |
| 195-214 | E3.8: an illegal node before selection, REG_SEQUENCE, the ILP scheduler's VT, the mulh creators, the i64 upper words, llvm.mulhs does not exist, RegState, the pure libcalls, the pseudos first in the enum, a post-RA pseudo's later writes |
| 215-228 | E3.9: RegState::Implicit on an explicit operand, the entry-chain libcalls, the «(x % C) == 0» crash, llvm.sdivrem does not exist, NOT-only prefixes, DIV's V, the whole-suite rehearsal, PerformDAGCombine's tail, a tool's «old» side |
| 229-238 | E3.9b: the reverse visit order of Legalize, a cycle in the DAG, the working ordering rule, a post-ISel fixup is incomplete, a zero-size VLA, git checkout and CRLF, the %t files |
| 239-252 | E3.10: the imm pattern matches Constant only, the BEFORE-scanner's regex, any comment text as a directive, the per-use CopyFromReg instability, a SPEC executed end-to-end, the absolute addresses in OBJ chunks |
| 253-268 | E3.11: the rotation amount mod 16, a defining terminator cannot be looped back, BuildMI of REG_SEQUENCE, no -mllvm, the CFG MIR form rehearsed, a pass defect found by the scanner, the simulator's --old, the first probe covers every shape |
| 269-281 | E3.12: a cost model's overheads, a self-test's domain, poison is not a reference, the renum of a MIR INPUT, "M" with an empty diff, the vreg captures, an inline python -c, a section's check blocks before the IR |
| 282-289 | E3.13: tjumptable, the fall-through of a moved tail, CMP = src - dst, a chain of adds at -O0, the SPEC and UB, inline asm in a .ll, the tools tested on the old side |
| 290-301 | E3.14: the generic expansions and the legal halves, the Custom action by the operand type, LowerOperation's multi-result contract, the sign word of an i32, the octal offsets, the simulator's sret harness, the self-contained probe sections, FileCheck's regex classes, the probe matrix of the finalization, the compaction of a state document |
| 302 | The E4 planning (E4.0): one feature per step, the BEFORE list, the metric tool first, the safety net before the producers, the reserve |
| 303 | E4.0 (the decisions): the resolved entries in the plan, a delegated choice with the return condition, the mandatory re-asks bound to the records, one row in the spec's log, the two stock libcall families of the atomics, the encoding by the bytes, the output re-checked before the commit |

1. `RegisterClass<..., [i16], ...>` -- the types as a LIST (`[i16]`, not `i16`).
2. TableGen has NO octal literals `0o...` -- only dec/hex/0b (we write dec + a
   comment).
3. `let Inst{15-9} = op` -- a 7-bit field; the class F3 must accept `bits<7>`
   (JSR=0b0000100, XOR=0b0111100, MUL=0b0111000, DIV/ASH/ASHC=0b0111001..0111011).
4. The branch codes are bits 15-8 of the word; the base word = the octal PREFIX
   from the spec (0004, 0010, ..., 1034) x 64. ATTENTION: the prefix occupies bits
   15-6, the condition code = prefix/8: **BR=1 (000400_8), BNE=2, BEQ=3, BGE=4,
   BLT=5, BGT=6, BLE=7** (CORRECTED on 2026-12-13 -- before, it said
   4/8/12/16/20/24/28 = the prefixes x 4, an error of interpreting the octal
   notation; the upper branches BPL..BCS = 128..135 (100000_8...103400_8) were
   correct from the start). The C++ duplicate is the enum PDP11::Bcc in
   PDP11BaseInfo.h (keep it in sync with FBr in the TD!).
   EMT (bits 15-8) = 0o104 = 136; TRAP (bits 15-6) = 0o1044 = 548;
   MARK (bits 15-6) = 0o64 = 52 (0064NN in the spec -- NOT 066, that is MTPI!);
   SXT (bits 15-6) = 0o67 = 55 (0067DD -- NOT 056, that is SBC!);
   MFPS = 0o1067 = 567; MTPS = 0o1064 = 564.
5. SOB: `Inst{15}=0; Inst{14-9}=0b111111; Inst{8-6}=reg; Inst{5-0}=offs` (offs
   is exactly 6 bits).
6. MARK (bits 15-6) = 52; SXT = 55; MFPS = 567; MTPS = 564; FIS =
   0b0111101000000..11.
7. The AsmWriter generator calls the print methods in the 3-argument form `(MI,
   OpNo, O)` WITHOUT the STI (PassSubtarget has no effect on this); `getMnemonic`
   is generated; for a RegisterOperand without an applied PrintMethod the common
   `printOperand` is called -- it has to be defined.
8. `MCFixupKindInfo::Flags` -- WITHOUT `FKF_IsPCRel` (flags=0; PCRel is given by
   the 4th argument `MCFixup::create(Offset, Value, Kind, PCRel)`).
9. Relaxation -- the modern API: `mayNeedRelaxation(unsigned Opcode,
   ArrayRef<MCOperand>, STI)`, `fixupNeedsRelaxationAdvanced(F, Fixup, Target,
   UnsignedValue, Resolved)`, `relaxInstruction(MCInst&, STI)` (the model is
   M68kAsmBackend.cpp).
10. The ELF writer: inherit from `MCELFObjectTargetWriter` (`ELFObjectWriter`
    itself is final), the ctor `(Is64Bit=false, OSABI,
    EMachine=ELF::EM_PDP11, HasRelocationAddend=true)`, `getRelocType(Fixup,
    Target, IsPCRel)`; return it from AsmBackend via
    `std::unique_ptr<MCObjectTargetWriter>`.
11. `MCAsmInfo` -- inherit `MCAsmInfoELF(Options)`; the field
    `PrivateGlobalPrefix` no longer exists (the standard ".L" is the default).
12. **The assembler lexer: `getLexer().getTok()` is the CURRENT token;
    `peekTok()` is the NEXT one.** (A mistake with peekTok broke the parsing of
    all the operands.)
13. `MCExpr::print` is private -- print through `MAI.printExpr(O, *Expr)`.
14. `OperandVector` stores `unique_ptr<MCParsedAsmOperand>` -- do not call
    `.release()` on push_back.
15. The pure virtual methods of `MCParsedAsmOperand`:
    isToken/isImm/isReg/getReg/isMem/getStartLoc/getEndLoc/`print(raw_ostream&,
    const MCAsmInfo&)` (exactly with MAI!). `MCTargetAsmParser` must override
    `convertToMapAndConstraints` (ours is empty).
16. The MCDisassembler factory: `(const Target&, const MCSubtargetInfo&,
    MCContext&)`; the disassembler library needs the LINK_COMPONENTS
    `MCDisassembler`.
17. Before `#include "PDP11GenInstrInfo.inc"` (ENABLE_INSTR_PREDICATE_VERIFIER),
    and everywhere the feature constants are needed, include
    `GET_SUBTARGETINFO_ENUM` from `PDP11GenSubtargetInfo.inc`.
18. `emitInstToData`: the streamer encodes into a LOCAL buffer and ITSELF adds
    `CodeOffset` to the fixup offsets -- the instructions give the offsets FROM
    THEIR OWN START (this is correct). The branches go by a separate path,
    `emitInstToFragment` (MCRelaxableFragment) -- see bug No. 1.
19. `encodeMode` for the "modes via PC" (27/37/67/77): the mode code is the
    MIDDLE octal digit (`V >> 3`), and NOT `V & 7` (that is the register
    number!). The base 0-7 is itself.
20. `getGenOpLayout`: `FmtMTPS` has a single GenOp -- at position 0 (not 1!).
21. (Historical -- E0/E1: `llc` without `LLVMInitializePDP11Target` crashed;
    since E2.1 it is built and rebuilt at every step.)
22. **LLVM 23: `applyFixup(F, Fixup, Target, Data, Value, IsResolved)` receives
    `Data` that ALREADY points to the place of the fixup** --
    `Contents.data()+Offset` (the fixed part of the fragment) or
    `VarContents.data()+(Offset-FixedSize)` (the variable part, the relaxable
    instructions). Write `Data[i]`, NOT `Data[Fixup.getOffset()+i]` (bug No. 1;
    the reference is MSP430AsmBackend).
23. **LLVM 23: the fragments have been reworked** -- `MCFragment` without heir
    classes: Kind (FT_Data/FT_Relaxable/...), a fixed part + a variable ("var")
    part with the relaxable instruction. `emitInstToFragment` CONVERTS the
    current data fragment: the old instructions become the fixed part, the
    branch -- the variable one; `setVarFixups` recomputes the fixup offsets
    from the beginning of the fragment ("source -- from the beginning of the
    var part, stored -- from the beginning of the fixed one"). The branches are
    FT_Relaxable; the other instructions are glued into one common data
    fragment.
24. **The RELA semantics of the fixups**: `maybeAddReloc` ->
    `recordRelocation` REPLACES Value with FixedValue = 0 (RELA) or with the
    Addend (REL) -- after it the target transformation (`adjustFixupValue`)
    must NOT be applied; the correct thing is an early return on `!IsResolved`
    (otherwise the garbage of "adjust(0)" gets into the field).
25. **A PCRel to a NON-local symbol (`.global`) is NOT resolved by the
    assembler**: `ELFObjectWriter::isSymbolRefDifferenceFullyResolvedImpl`
    requires STB_LOCAL for IsPCRel -> the fixup goes into a relocation;
    `fixupNeedsRelaxationAdvanced` with `!Resolved` conservatively returns true
    (like M68k) -- a branch to a global symbol relaxes into JMP + a relocation.
    This is the norm, NOT a bug.
26. Value in `fixupNeedsRelaxationAdvanced`/`adjustFixupValue` = S+A-P WITHOUT
    the target transformations; P = the address of the place of the fixup
    (getFragmentOffset+Offset), "the PC after the word" (+2) and the division
    by 2 are entirely our own concern (confirmed by tracing on t3/t4/t5 and on
    the boundary of +/-127/128).
27. A mnemonic encoded in the TD via isPseudo (BRCC_FAR) has to be told apart
    in the C++ maps from the TableGen enum ordinals: the operand of BRCC_FAR
    stores the ENCODING CODE of the inverse branch (the enum PDP11::Bcc), and
    NOT the ordinal PDP11::BEQ (a bug: the garbage `02 57` was assembled
    instead of `02 03` = BEQ 001400_8|+2).
28. **The name of a directive in `MCTargetAsmParser::parseDirective` arrives
    WITH THE LEADING DOT** (".blkw" entirely; the reference is MSP430:
    `IDVal.lower() == ".long"`). A comparison without the dot never matches --
    the path quietly fails into "unknown directive" (a bug of the E1.4 fix).
29. **`.word`/`.short` are NOT generic LLVM directives** (the generic code
    knows `.byte`, `.2byte` and the like): `.word` must be parsed by the target
    (the MSP430 pattern `ParseLiteralValues` -> `parseMany` + `emitValue`).
30. **llvm-mc does NOT have the `-mllvm` option**: the global `cl::opt`s of
    the target libraries are accepted by llvm-mc directly
    ("-pdp11-asm-octal=false"); `-mllvm -...` is the llc/clang syntax (for
    them it is unavailable until E2 -- llc is not built). The direct name was
    tested.
31. `add_llvm_tool_symlink(llvm-ml64 llvm-ml)` -- on Windows the symlink target
    is built SEPARATELY (`cmake --build --target llvm-ml64`), otherwise the
    llvm-ml lit tests fail with "command not found".
32. The argument of a radix-switching directive must be read by the TEXT of
    the token (not by the value): otherwise ".radix 10" in the octal mode
    would mean 8, and it would be impossible to turn on the decimal mode
    (bootstrap). In the same way, remember for E1.5: the number `n$` of a
    label is always decimal, regardless of the radix.
33. The echo of the streamer in `-show-encoding` prints the data values in
    DECIMAL (`.word 10` -> ".short 8"; `.blkw 2` -> ".zero 4") -- this is the
    debug output of MCObjectStreamer, not the printing of the assembler; write
    the CHECK lines from the actual output. "4." in an instruction is printed
    as the value 4 (the dot is only an input notation).
34. **"n$" must not be given to the common label mechanism**: the hook
    `MCTargetAsmParser::isLabel()` -> false, otherwise `parseSymbol("10$")`
    would create a NON-private symbol (it would go into the ELF symtab). The
    definition then falls into parseInstruction (a marker operand) +
    matchAndEmit (emitLabel). `MCSymbol::rename()` has been REMOVED in LLVM 23
    -- a created symbol cannot be renamed; one has to not let it be created.
35. **`createTok(X.lower(), ...)` is a DANGLING reference**: the StringRef
    member of the operand points into a temporary std::string; the clang build
    "works" (UB), MSVC gives garbage ("unknown mnemonic"). StringRef operands
    must point into a stable buffer (the lexer token / the IDVal of the
    caller); the conversion to lower case is inside the matcher.
36. **A non-PCRel symbolic fixup is NOT resolved by the assembler**
    (MCAssembler::evaluateFixup: `IsResolved = Target.isAbsolute()`):
    ".word symbol" / "#symbol" ALWAYS goes as a relocation -- and that is the
    canon (verified on MSP430: the relocation is written TO A SECTION, the
    addend = the offset). Consequences: (a) the ELFObjectTargetWriter must map
    the generic FK_Data_1/2/4; (b) temp symbols (".L...") do NOT get into the
    symtab even with a relocation; (c) the field in the object is 00 00
    (RELA).
37. The common parseExpression does not call the `parsePrimaryExpr` hook of
    the target for the LEADING expression (only for the RHS of binary ones) --
    the interception of the "n$" references is done in the target's
    parseGenOp/directives BEFORE parseExpression.
38. PowerShell wrappers corrupt the checks: the `2>` redirect writes UTF-16
    with a BOM, a pipe into FileCheck transcodes Cyrillic; manual FileCheck
    runs -- only through `cmd /c ... 2> file` (the raw bytes) or through lit.
    In addition, `Select-Object -First N` truncates stdout -- compare the
    output by the full log file (not by the truncated console).
39. **The modes 6/7 of "X(Rn)" and of "A" (the same with @) are encoded
    IDENTICALLY** (AM_IX=AM_Rel=6, AM_IXD=AM_RelD=7) -- the "index" one and
    the "relative" one differ ONLY by the register (PC=R7). Any check "is the
    operand a bare expression?" must look at BOTH the mode AND the base (the
    E1.6 bug: `br 10(R0)` passed the check by the mode). In the same way,
    "#" / "(PC)+" and "@#" / "@(PC)+" are distinguished.
40. The forms "#" / "@#" (the modes 2/3 with PC) are NOT a "real" auto+/-:
    in sec. 1.4 item 3 of the spec their exclusion is formulated in (e), and
    the same logic must be applied in (a)/(b)/(d) (otherwise "MOV PC,@#A" from
    the example (c) falsely falls into (a) as well).
41. `MCAsmParser::Warning(SMLoc, Twine, SMRange={})` -- it exists and works
    (llvm-mc prints "warning:", the exit code does NOT change); the target
    options in llvm-mc are passed directly
    (`-pdp11-warn-model-dependent=false`), like `-pdp11-asm-octal`. In lit a
    "clean output" is checked by a leading + a trailing `CHECK-NOT` around the
    positive line.
42. **Constant PCRel fixups**: the parser must NOT fold MCConstantExpr into
    an imm for the modes 67/77 (the extra word depends on the address of the
    instruction!); the stock MCAssembler::evaluateFixup resolves ONLY fixups
    with an Add-symbol for PCRel (a constant would go into a relocation to a
    section with a broken addend). The solution is the hook
    `MCAsmBackend::evaluateFixup` (modeled after ARM): with
    Target.isAbsolute() compute C-(FragOffset+FixupOffset) yourself and
    return true. It covers pc16/br8/sob6 at once.
43. **The contract of getInstruction on failure**: Size must be set explicitly
    on EVERY Fail path. llvm-objdump does NOT initialize Size (a stale value ->
    a slice beyond the end of the buffer -> an assert, or a silent
    desynchronization); llvm-mc with Size==0 skips 1 byte. For a word-aligned
    ISA: Fail with >= 2 bytes -> Size=2 (both consumers use a non-zero Size as
    the skip), a tail of < 2 bytes -> Size=0; suggestBytesToSkip -> 2.
44. **llvm-mc -disassemble: `[bytes]` = an atomic block** -- a decoding
    failure inside the block gives a NON-zero rc; bare bytes give rc=0 even
    with warnings. A consequence for lit: `not X 2>&1 | Y` -- the pipe_err
    pipeline collects ANY failed stage (not only the last one!), so "not"
    with rc=0 breaks the RUN. Negative disassembler tests -- every word in
    brackets (the model is MSP430/unknown.txt).
45. **The printing of the tools**: readobj -r/-h -- hex in UPPER case
    ("0x1A"); `.rept N` with octal lexing reads N as octal (".rept 127" =
    87_10) -- write the counters in tests as "127."; tell the unary minus in
    operands apart with peekTok ("-(" = auto-decrement, otherwise an
    expression).
46. **LLVM 23: `CodeGenTargetMachineImpl::initAsmInfo` asserts the agreement
    of `MCAsmInfo::ExceptionsType` with
    `Triple::getDefaultExceptionHandling()`**. For the pdp11 Triple (the
    registration of E0) it returns **DwarfCFI** -- the target header MUST set
    `ExceptionsType = ExceptionHandling::DwarfCFI` (the None of E1 -- an
    assert crash of llc on any run). This is a declaration of the FORMAT of
    the .cfi_ directives (DWARF/CFI, sec. 7.3), and NOT support for C++
    exceptions: there are no EH personalities, DwarfEHPrepare on functions
    without invoke is a no-op (the MSP430 canon: ExceptionsType = DwarfCFI).
47. **`-gen-sd-node-info` with ZERO SDNode definitions generates an EMPTY
    array `SDNodeDescs[]` -- MSVC rejects it (C2466: an array of zero
    size)**; the target must have >= 1 target ISD node by the first
    inclusion of GET_SDNODE_DESC. Therefore PDP11InstrCodeGen.td at E2.1
    contains the first node PDP11ISD::Wrapper (sec. 7.4; it is needed from
    E2.3).
48. **MSVC requires a PRIOR declaration for a qualified definition**, the one
    that unfolds `INITIALIZE_PASS` (`void
    llvm::initializePDP11AsmPrinterPass(...)`): without the include of
    `PDP11.h` (the place of the declaration) -- C2039 "is not a member of
    llvm". MSP430 gets it through `#include "MSP430.h"` in AsmPrinter.cpp --
    our code repeats this pattern.
49. **The .inc sections are NOT idempotent under a repeated `#define`**:
    moving `GET_INSTRINFO_ENUM`/`GET_SUBTARGETINFO_ENUM` into a common header
    (PDP11MCTargetDesc.h) gives a DOUBLE enum in every TU that had included
    them directly (C2365: a redefinition of an enumerator). Move only NEW
    sections into the common header (for example,
    GET_INSTRINFO_MC_HELPER_DECLS); do not touch the direct inclusions of the
    E1 files.
50. **LLVM 23: `ExpandIRInstsPass::run` (added by the pipeline BEFORE ISel
    unconditionally) dereferences `STI->getTargetLowering()`** --
    ExpandIRInsts.cpp:1454. A subtarget without a TargetLowering (E2.1/E2.2)
    gives an access violation on ANY function of the module. Conclusion: the
    minimal skeleton must document explicitly that "functions are not
    supported until TargetLowering", and must not create an empty
    TargetLowering just to avoid the crash (an empty TL would give silently
    empty function bodies -- worse than an honest crash). The full
    PDP11ISelLowering is E2.4.
51. **The order of the register enum is the "natural" sorting of the NAMES of
    the records (`LessRecordRegister`, Record.h: digits numerically, letters
    lexicographically), and NOT the order of the definitions in the .td.**
    An explicit pair `RegisterWithSubRegs<"R0_R1">` would end up BETWEEN `R0`
    and `R1` (R0 < R0_R1 < R1), breaking the continuum that the disassembler
    (`PDP11::R0 + idx`, PDP11Disassembler.cpp:135) and `PDP11::getRegIndex`
    (an assert + arithmetic) rely on. The solution: **pairs ONLY via
    `RegisterTuples`**: the synthesized registers are numbered AFTER all the
    explicit ones (CodeGenRegBank: the explicit ones -> sorting ->
    numbering, then the tuples -> numbering); the names are synthesized by
    concatenating the names of the halves through "_" (the ARM pattern
    Tuples2Rnosp/GPRPair). Verified by a preflight: PSW=1, R0..R7=2..9,
    R0_R1/R2_R3/R4_R5=10..12. On the way: the asm aliases of the registers
    (the AltNames "sp"/"pc") do NOT create C++ names -- in the code there are
    only PDP11::R6/R7.
52. **The generated GET_REGINFO_TARGET_DESC (LLVM 23) contains the devirt
    helper `PDP11GenRegisterInfo::getFrameLowering(MF)` with a
    `static_cast<const PDP11FrameLowering*>` -- the FrameLowering class must
    exist as a COMPLETE type in the single TU of the section** (ours is
    PDP11RegisterInfo.cpp, the MSP430 canon). In addition, PEI dereferences
    `getSubtarget().getFrameLowering()` on any function
    (PrologEpilogInserter.cpp:861). Hence the PDP11FrameLowering shell at
    E2.2 (instead of E2.6 as planned): the frame parameters + hasFP + an
    empty prologue; the full one is E2.6. See also a lesson-48-style point:
    MSVC does not pull in transitively complete types (TargetMachine.h/
    MCAsmInfo.h go into our TUs by explicit includes), and the opcodes in the
    InstrInfo code require GET_INSTRINFO_ENUM (the section is not part of
    GET_INSTRINFO_HEADER/CTOR_DTOR).
53. **A reserved register is reserved TOGETHER with the pairs (super-registers)
    that contain it**: with FP we reserve R5 both as R5 and as R4_R5 -- the
    register units are shared, and the GR32Pair allocator (when it appears in
    E3) could pick the pair, corrupting FP with the "high half"
    (TargetRegisterInfo.h: "reserve the super registers of a reserved
    register as well"). Similarly, the canonical MC instructions have NO def
    slots (the GenOp triple): the MachineVerifier says "Explicit operand
    marked as def" (MachineVerifier.cpp:2631) -- copyPhysReg/spills require
    CodeGen-only forms (MOV_rr -- E2.3, MOV_mr/rm -- E2.4).
  54. **The "copy" pattern `(set RC:$dst, RC:$src)` is FORBIDDEN: TableGen
      generates an ALL-DEVOURING matcher branch for it** (`OPC_RecordNode;
      OPC_CheckType iVT; MorphNodeTo(copy)` -- WITHOUT a check of the opcode
      and the number of inputs), which stands in the table EARLIER than the
      simple rr patterns: it catches ANY node of this type that was not
      matched before -- in our target `or` was morphed into a closed
      `MOV_rr t5(t5)` (the node is its own operand; LiveIntervals: "Use not
      jointly dominated by defs"; the trace with `-debug-only=isel`: "Morphed
      node: t5: i16 = MOV_rr t5"). The MSP430 canon: their MOV16rr pattern is
      SKIPPED by the generator (it is absent from MSP430GenDAGISel.inc) --
      the copies go the standard way COPY -> expandPostRAPseudo ->
      copyPhysReg. DIAGNOSTICS: a closed `X = MOV_rr X` in the MIR after ISel
      is exactly this branch.
  55. **Formal arguments: CopyFromReg -- from a VIRTUAL register +
      `MRI.addLiveIn(PhysReg, VReg)`** (the MSP430 canon, LowerCCCArguments):
      CopyFromReg(physreg) at the emission gives "%vreg = COPY $phys", and
      the MachineVerifier requires the physreg in the liveins of the block
      ("Using an undefined physical register"); CopyFromReg(vreg) WITHOUT
      addLiveIn -- the vreg has no def, and EmitLiveInCopies DROPS the livein
      with an "unused" vreg ("no non-dbg uses", MachineRegisterInfo.cpp:492)
      -> closed definitions; InstrEmitter.cpp:91: "SrcReg.isVirtual() -- Just
      use the input register directly".
  56. **analyzeBranch: a terminator that is not a branch (RET/the epilogue)
      must give "return true" (not analyzable)** -- the MSP430 canon
      `isUnpredicatedTerminator(*I)`: ordinary instructions -> break (there
      are no branches below), a terminator that is not a branch -> return
      true. Otherwise the MachineVerifier decides that the block
      fall-throughs and sees a barrier at the end ("MBB exits via
      unconditional fall-through but ends with a barrier instruction!",
      MachineVerifier.cpp:806). On the side: the implicit use/def of
      RESERVED registers do not bother the verifier ("Reserved registers may
      be used even when 'dead'", MachineVerifier.cpp:3123) -- PSW/R6 are
      declaratively allowed on the CodeGen forms; and with >= 2
      simultaneously live values at -O0 -> the fast RA assigns
      callee-saved ones -> PEI calls storeRegToStackSlot (CSR) -- the
      selection tests have to keep one live intermediate value until
      E2.4/E2.6.
  57. **A Custom legalization on an ILLEGAL type is split into TWO hooks**
      (LegalizeTypes.cpp:47/2134/3220/5800 -- all four entries call
      CustomLowerNode first): a node with an illegal RESULT (ADD/SUB i32) ->
      `ReplaceNodeResults` (ExpandIntegerResult ->
      CustomLowerNode(LegalizeResult=true); the BASE is llvm_unreachable
      "not implemented for this target" -- overriding it is mandatory); a
      node with illegal OPERANDS and a legal result (SETCC/BR_CC i32 -- by
      default the result is getSetCCResultType = getPointerTy = i16) ->
      `LowerOperation` through LowerOperationWrapper (ExpandIntegerOperand
      -> CustomLowerNode(false); the base LowerOperation simply aborts). The
      E2.4 diagnostic device: both hooks give the fatal messages "until E3"
      BEFORE the generic splitting (the generic code builds SETCC/zext
      chains instead of ADC for ADD i32 -- semantically correct, but not
      target-like, and it dies later with "Cannot select"). An unregistered
      node -> return an EMPTY result -> the generic code (the MSP430 canon,
      the LowerOperation default: return SDValue()).
  58. **The size of an instruction with an IMMEDIATE source + a memory
      destination: "2 + 2 x (the extra words of EACH operand)"** --
      getInstSizeInBytes must count BOTH: MOV_im "MOV #imm,mem" = 2 + 2
      (#imm, mode 27) + 2 x (memory: mode 1 -- 0, @#A/X(R) -- 2) -> 4/6
      bytes. Caught by objdump (f6 15 07 00 00 00); before that the table was
      short by a word (the BranchRelaxation of E2.5 would have counted
      wrongly). Plus the lessons of the E2.4 spills: (a) the default CSR path
      of PEI (TargetFrameLoweringImpl.cpp:199) passes
      `TRI->getMinimalPhysRegClass(Reg)` = the CANONICAL class (ours is
      GR16, all 8) into storeRegToStackSlot, while RA uses the allocation
      class (GR16Alloc): the check "if (RC == &...AllocRegClass)" is
      guaranteed to crash the CSR -- check `RegClass.contains(Reg)` BY THE
      REGISTER; (b) MIOperandInfo in LLVM 23 is ONLY the dag form
      `(ops ...)`, the string form "(ops ...)" is rejected ("Field
      'MIOperandInfo' of type 'dag' is incompatible"); (c) MachinePointerInfo
      lives in MachineMemOperand.h (there is NO separate
      MachinePointerInfo.h -- C1083); (d) the explicit use of a RESERVED
      register (PC in the base slot of cgmem for @#A) is allowed by the
      verifier: liveness is checked only for the non-reserved ones
      (MachineVerifier.cpp:3077 "Reg.isPhysical() && !isReserved(Reg)"), and
      the operand class must contain R7 -- the base slot of cgmem is typed
      with the canonical GR16 (R0..R7).
  59. **The order of legalization: the USERS before the operands + the
      fallthrough Custom -> Expand.** SelectionDAGLegalize::Run
      (LegalizeDAG.cpp:6346) goes over allnodes FROM THE END of the list (the
      newest first) -- brcond is expanded by ExpandBRCOND BEFORE the Custom
      lowering of its SETCC operand: the condition arrives "raw" (otherwise
      SETCC -> SELECT_CC would have eaten it) -- the MSP430 empirics
      `cmp/jge` and our form coincide. A Custom node with an EMPTY
      LowerOperation falls into Expand (lines 1361-1395) -- that is not a
      "refusal", it is a way to refer to the generic splitting. The TD for
      E2.5: (a) the pattern of a void node (SDT<0,...> + SDNPHasChain) --
      ONLY INSIDE a def (an external Pat<> -> "Cannot have void nodes inside
      of patterns!"); (b) a constant predicate -- `ImmLeaf<i16, [{ ... Imm ==
      PDP11::...; }]>`; "PatLeaf<(i16),...>" -- "Type cast only takes one
      operand!", and (i16 imm) in the PatLeaf profiles is "the type + the
      matcher"; (c) the class parameter for a node/leaf is SDPatternOperator
      (the strict typing of the TD templates: ImmLeaf is NOT a PatLeaf
      parameter); (d) i16imm (Operand) on the INPUT side of a pattern --
      "Unknown leaf kind" (only the generic imm); (e) the BaseInfo inherited
      from the target is allowed in a pattern predicate (the enum is visible
      in the matcher -- GET_INSTRINFO_ENUM is included in
      PDP11ISelDAGToDAG.cpp since E2.3).
  60. **The spills of RegAllocFast are ANCHORED to instructions with vreg
      operands; a phi predecessor with CMP is FORBIDDEN (PDP-11: MOV sets
      N/Z).** fastRA: (a) a live-out vreg -- the spill RIGHT AFTER THE DEF
      (including before CMP -- that is safe); (b) a phi copy (PHIElim, the
      end of the predecessor block) is folded into a spill BEFORE the
      terminator of the predecessor -- if the predecessor contains CMP+Bcc,
      the spill gets BETWEEN them and the branch reads the flags of the
      `mov` (in MSP430 their MOV does NOT set flags -- their Select16 diamond
      lives with the direct successor of thisMBB; our MOV_mr has
      Defs=[PSW]). THE SOLUTION (EmitInstrWithCustomInserter): both phi
      predecessors of the SELECT_cg diamond are FRESH FLAG-FREE blocks (copyF
      is the layout successor for the fallthrough, copyT has BR_cg to
      merge). Verified on if/else: the phi copies of ordinary merges live in
      the t/f blocks of the IR CFG -- there are no flags there, and CMP/Bcc
      remain adjacent under any load (the e25-press test: 6 live-volatile --
      the spills are before cmp).
  61. **Target directives of AsmParser: Failure <=> a pending error (an
      assert in parseStatement).** A token-error of the lexer (AsmToken::Error
      -- in our case the digits 8/9 in the octal mode) is NOT a pending
      error: AsmParser::parsePrimaryExpr simply returns true on it ("If we
      have an error assume that we've already handled it"), and the token is
      pushed to the parser by AsmParser::Lex() (`Error(getErrLoc(),
      getErr())`) -- but only when it is called by the COMMON code. A target
      directive (PDP11AsmParser::parseDirective) that returned Failure with
      such a token crashes the assert "Should only return Failure iff there
      was an error" (AsmParser.cpp:1942; llvm-mc on ".word 8"). The remedy:
      directiveFailure() -> `getParser().addErrorSuffix("")` (the stock
      "propagate lexer error": Lex() + the suffix), otherwise TokError(Msg).
      Instructions (parseInstruction -> bool) are not subject to this
      assert.
  62. **setOperationAction for the "typeless" nodes -- by the TYPE OF THE
      VALUE.** LegalizeDAG looks up the action by
      `Node->getSimpleValueType(0)`: DYNAMIC_STACKALLOC -> MVT::i16 (the
      result is a pointer; with MVT::Other there would be "Cannot select"
      already after the legalization), STACKSAVE/STACKRESTORE/VASTART ->
      MVT::Other (there are no values / they are ignored -- the MSP430 canon:
      STACKSAVE under Other). FRAMEADDR/RETURNADDR -- by the pointer type.
      "Custom is registered, but LowerOperation is not called" is almost
      always a wrong type key.
  63. **The CALLSEQ pseudos are selected by patterns.** ADJCALLSTACKDOWN/UP
      without `[(callseq_start timm:$amt1, timm:$amt2)]` /
      `[(callseq_end ...)]` (SDNode<ISD::CALLSEQ_*> with
      SDCallSeqStart/End<[SDTCisVT<0,i16>,...]> -- BOTH operands are typed,
      otherwise "Could not infer all types") give "Cannot select:
      callseq_end". The profile of the call node: SDTypeProfile<0, -1,
      [SDTCisVT<0, iPTR>]> + SDNPVariadic -- NumResults does NOT include the
      chain/glue (with <1,...> the DAG verifier says "expected 3, got 2"; the
      MSP430 profile SDT_MSP430Call<1,1> "works" only because their tests are
      not run with -verify-machineinstrs); glue is SDNPOptInGlue (a mandatory
      InGlue crashes on a call WITHOUT register arguments: "operand #N
      expected glue, got Untyped").
  64. **The radix of the textual asm is a property of the dialect
      (MCAsmInfo::printInt).** The data, .zero/.comm/.p2align/.file/.loc/ULEB
      and the .cfi_* are printed by MCAsmStreamer BYPASSING InstPrinter; for
      the asm output of a target with a non-decimal dialect to be assembled
      by its own assembler, a hook in the COMMON code is needed
      (MCExpr::print for the constants in expressions + the integer printing
      points in MCAsmStreamer); the default is decimal (the other targets do
      not change). A target subclass of MCAsmStreamer (~20 copied methods)
      or a "hybrid" radix in the parser is worse. On the side, llvm-mc's own
      asm output and the fixup comments change (--show-fixups: "value:
      170000" instead of "61440") -- update the MC tests. And check
      `printRegName`: the asm streamer calls it for the .cfi_*, the base one
      is llvm_unreachable.
   65. **RTLIB::Libcall -> LibcallImpl, and "an implementation without a
       name" (a common applicability bug).** In LLVM 23 the name of a
       libcall is given by the target's `SystemRuntimeLibrary` in
       llvm/include/llvm/IR/RuntimeLibcalls.td (the generation is
       include/llvm/IR/CMakeLists.txt, -gen-runtime-libcalls; the .inc is
       included into IR/RuntimeLibcalls.h -> a change of the file rebuilds
       almost everything). For a target without a record, `getLibcallImpl(MEMCPY)` gives NOT Unsupported, but an
       impl with an empty name:
       `SelectionDAG::getExternalSymbol(LibcallImpl)` ->
       `ExternalSymbolSDNode::getSymbol() == nullptr`, while LowerCall built
       a std::string from it (an AV, "PLEASE submit a bug report"). Only
       memcpy/memset/memmove (impl_memcpy...) crashed; memcmp/strlen have
       static names. The workarounds without changing the common td are
       `Subtarget::initLibcallLoweringInfo` (ARM/MSP430/Mips/Sparc) or
       `TargetLowering::setLibcallImpl`; the td was chosen -- it is
       prescribed by the spec, sec. 11. In LowerCall check `E->getSymbol()`
       for nullptr. The inline threshold of memcpy in DAG is 8 word-loads; a
       non-constant size without a libcall is unfolded by
       PreISelIntrinsicLowering into a byte loop.
  66. **UnreachableBlockElim renumbers the blocks ALWAYS, but reports
      "changed" only when blocks are deleted (a common LLVM bug).** In the
      new PM this preserves a stale SlotIndexes (the MBBRanges are indexed
      by the block NUMBER), if the analysis was built before the pass
      (detect-dead-lanes) and ISel had created the blocks out of numerical
      order (switch -> the layout 0,5,6,1,2,3,4; the SELECT_cg diamond):
      LiveIntervals crashes with "Cannot create empty or backwards segment"
      (LiveInterval.h:181; UseMBB receives a foreign range: Start >= End).
      The symptom is only -O1/-O2 and only with -enable-new-pm; at -O0
      SlotIndexes is built after the renumbering already; legacy is not
      affected (a different order of the analysis requests). It reproduces
      on MSP430 with the same IR. The fix is to report a change when the
      numbers change (UnreachableBlockElim.cpp). Diagnostics: a temporary
      errs() in LiveRangeCalc::findReachingDefs (Start/End + the ranges and
      the first instructions of all the blocks) and LLDB on the user's Debug
      build: `lldb --batch -s <cmdfile> -- llc ...` (`frame select N`,
      `frame variable`; `expression ...` crashes because of DEP -- print the
      values through frame variable). All the tests of E2.3-E2.6 ran at -O0,
      or at -O2 in legacy only -- see item 72.
  67. **DAGCombiner narrows a load BEFORE the legalization.** "trunc (load
      i16)" of a stack promoted argument (i1/i8) is narrowed into "load i8"
      (reduceLoadWidth) without a legality check (isLegalNarrowLdSt checks
      it only with LegalOperations); the legalizer turns the result into an
      anyext load of a byte -> "Cannot select: load (s8)". For targets
      without byte loads -- `shouldReduceLoadWidth` -> false for a NewVT of
      16 bits already (an empty Undefs/the default -- the rest).
  68. **The offset X(R) is modulo 2^16.** eliminateFrameIndex must bring the
      offset into the range of the emitter AND of the assembler
      (-32768..65535): for an FP frame > 32K the offset is < -32768; "mov
      -102324(R5)" is printed, the object emitter lets it through, the
      assembler rejects it -- it is caught only by the double syntax check
      (asm -> llvm-mc). Wrap around only the NEGATIVE ones (an FP frame): a
      positive offset > 65535 is not an address (a stack argument with a
      frame of almost 64K); wrapping would give a silently wrong address ->
      an honest fatal. objdump prints the offset as an UNSIGNED octal (-6 ->
      177772(R5), -2000 -> 174060(R5)).
  69. **EH without EH registers is garbage, not a refusal.** Without
      setExceptionPointerRegister/SelectorRegister SelectionDAGBuilder builds
      a CopyFromReg of "register 0" for landingpad: with
      -verify-machineinstrs -- a verifier error, without it -- silently
      wrong code. An honest refusal belongs in ISel, by the presence of EH
      instructions (invoke/landingpad/catchswitch/funclet), NOT by
      hasPersonalityFn (a "personality" without EH instructions is
      harmless). An unused landingpad is thrown out by the common
      DwarfEHPrepare before ISel at -O2 -- in a test the result of landingpad
      must be used.
  70. **FileCheck/lit pitfalls.** A prefix is recognized ANYWHERE in the
      line after a comment ("; With FP: buf" -- that is an FP: directive) --
      do not write "PREFIX:" in the explanations; split-file names the files
      like the section (";--- x.ll" -- with the extension, otherwise the file
      is "%t/x"); after a block label comes "; %bb.N:" (and after a branch
      -- "; %bb.M:") -- CHECK-NEXT after a LABEL/a branch is no good; the
      objdump header contains the file name -- "tail -n +3" before diff; "not
      --crash" -- only for report_fatal_error (an AV/abort); for "llc:
      error:" (inline asm) -- the plain "not"; llc does not accept "-Os";
      write the FileCheck COUNTs one operand at a time ("mov R2, N(R)" does
      not match the load "mov N(R), R2").
  71. **PowerShell/Cyrillic/tools (E2.7).** Cyrillic in INLINE commands is
      unreliable (the replacements "are not found", the lines get distorted)
      -- write texts with Cyrillic into a file with the write tool and feed
      it to the scripts (e26-patch.ps1 -- the spec "@@@ path / old / === /
      new"); make point edits by ASCII fragments (a regex over the
      numbers/bytes) or `[char]0x04XX`; the edit tool stumbles even on
      SINGLE ASCII lines next to Cyrillic. "$m:" is an error ("${m}" is
      needed); "@(@('a'))" unfolds; a variable assigned in a command with
      "cd" can turn out empty -- check it before indexing (once it truncated
      a file: $end = -1 -> "$L[$end..]"); here-strings do not work in
      one-line commands -- a file through write.
  72. **-O2 in the tests is mandatory, in both pipelines.** Tests only at -O0
      (or -O2 in legacy only) hid the generic crash of the new PM (item 66).
      Since E2.7 new tests contain -O2 RUN lines in both pipelines; before
      the fixation of a step -- a pass over all of CodeGen/PDP11 with -O1/-O2
      in both pipelines (rc + the verifier) and a run of the "double check"
      at -O2.

73. **The `LibCall` action works only for the operations listed in
     `ConvertNodeToLibCall`** (LegalizeDAG.cpp:4757-5480: MUL, SDIV/UDIV/SREM/
     UREM, SDIVREM/UDIVREM, CTPOP, CTLZ_ZERO_POISON, the FP set). For other
     operations on a LEGAL type "LibCall" = the node remains illegal ("Cannot
     select"). The order for a simple node (:1357-1406): Custom ->
     `LowerOperation`; nothing -> `ExpandNode`; nothing ->
     `ConvertNodeToLibcall`. Scalar SHL/SRA/SRL: neither libcall (no case)
     nor Expand (assert "Unable to legalize non-vector shift", :4610) --
     Custom only.
74. **For Expand types the `ExpandIntegerResult` dispatcher goes by opcode,
     not by action** (LegalizeIntegerTypes.cpp:3232-3381): libcalls are used
     only by `ExpandIntRes_MUL` (after `expandMUL`; with an Unsupported name
     -- `forceExpandMultiply`), `_CTPOP` (action LibCall), `_SDIV/_SREM/_UDIV/
     _UREM` (directly; UDIV/UREM first try `expandDIVREMByConstant` -- a
     legal MULHU/UMUL_LOHI in the narrow type is needed); CTLZ/CTTZ/shifts --
     word-wise expansions without libcall. Hence the endless recursion
     "word-wise expansion of the wide one <-> Custom promotion of the narrow
     one": take the wide node to Custom before the expansion produces the
     narrow ones.
75. **`isOperationLegalOrCustom(Op, VT)` = `isTypeLegal(VT) && (Legal ||
     Custom)`** (TargetLowering.h:1381-1389): the Legal/Custom action on a
     LEGAL type controls the generic expansions of WIDE types (`expandMUL`
     -> SMUL_LOHI/MULHS; `expandDIVREMByConstant` -> MULHU/UMUL_LOHI,
     TargetLowering.cpp:8604; DAGCombiner visitSDIV/UDIV). By default, MULHS/
     MULHU/SMUL_LOHI/UMUL_LOHI, CTPOP/CTLZ/CTTZ and shifts remain Legal
     (TargetLoweringBase.cpp:1063-1334: Expand by default -- for
     CTLZ/CTTZ_ZERO_POISON, overflow-/carry-operations, FLOG/FEXP/...).
76. **The composition of `DefaultRuntimeLibcallImpls` != "without i128/f128"**
     (RuntimeLibcalls.td:915-1275, 1800-1826): BaseList subtracts only
     Int128RTLibcalls {`ashlti3`, `lshrti3`, `ashrti3`, `multi3`}, f80 and
     ppcf128; what remains is `__divti3/__udivti3/__modti3/__umodti3/__clzti2/
     __popcountti2`, all `*tf3` and libm `*_l_f128`, i8 `*qi3`, `__mulosi4`,
     f16/bf16, `*_chk`, atomics, libm f32/f64, fenv. The full composition (459
     names) is decoded from the bits of any target block of the .inc
     (`e31-decode-bitset.ps1`, `e31-default-table.ps1`; the table is
     `e31-default-table-a.txt` in the backup copy of sec. 1); subtracting a
     ready-made filter is the PPC pattern
     (`(sub DefaultRuntimeLibcallImpls, memcpy, DefaultRuntimeLibcallImpls_f128)`,
     :3068).
77. **`TargetLibraryInfoImpl(Triple)`: `setIntSize(isArch16Bit ? 16 : 32)`**
     (TargetLibraryInfo.cpp:123) -- "int" libcalls for pdp11 = i16 (the shift
     count, the int results of `__popcount*`/`__clz*`:
     LegalizeIntegerTypes.cpp :4426, :5316).
78. **`makeLibCall(DAG, RTLIB::Libcall, ...)` with an Unsupported name --
     `reportFatalInternalError("unsupported library call operation")`**
     (TargetLowering.cpp:155-160); the overload with `LibcallImpl` gives an
     ExternalSymbol (an empty name -- lesson 65). The enum
     `RTLIB::LibcallImpl` (`impl_<td record name>`, e.g. `impl___mulhi3`)
     always exists; availability is the bitmask `SystemAvailableImpls` by
     triple.
79. **CTTZ without `and`**: `cttz(x) = ctpop((x-1) & ~x)`, and `(x-1) & ~x`
     is a single `BIC` instruction (andnot); for x = 0 it gives the type
     width. There are no `__ctz*` names in libgcc/compiler-rt, `CTTZ_I*` is
     absent from RuntimeLibcalls.td -- a libcall for cttz is impossible in
     principle.
80. **Environment: an I/O error when listing a directory (DirIOError) means
     STOP, do not write to that directory.** At E3.1 the first symptom (13:19,
     `Get-ChildItem F:\etc\temp\opencode`) was ignored, after which another
     ~20 small files (`e31-*`) were written to the damaged volume. The state
     of the volume is checked by reading: `Get-Volume <letter>` (HealthStatus
     / OperationalStatus), the System log (Ntfs 55/98). A ninja error
     "corrupted and unreadable" is not a reason to reconfigure the build.
81. **Environment: the control configuration is explicit, the regression
     baseline line is named.** The former control build (E0-E2.7) was
     "Release" in name only: in its cache all `CMAKE_*_FLAGS*` were empty (a
     broken initialization at the first configuration), i.e. WITHOUT `/O2`
     and WITHOUT `/DNDEBUG` -- effectively /Od with asserts enabled, and the
     PDP11 tests implicitly rely on this (`unsupported.ll`: node names `tNN`
     are printed only by code under `#ifndef NDEBUG`; without asserts, 2 more
     tests of the 9 suites go to Unsupported). Recovery after the crash -- a
     fresh configure with `-DLLVM_ENABLE_ASSERTIONS=ON` (+ `/O2`,
     `LLVM_BUILD_TESTS=ON`): the line matched exactly (1136), a full
     rebuild -- 2199 steps in ~4 min. Rules: keep the configure command line
     in a file (`cfg-check.cmd` -- the old one was lost with the volume); the
     reference log of the 9 suites -- with `--show-unsupported`
     (`e31-reg-base.log`); unexplained differences of the line -- stop.
82. **`SelectionDAGLegalize::LegalizeOp` asserts the legality of all types of
     the node and its operands** ("Unexpected illegal type!"). In
     `LowerOperation` (OPERATION legalization -- the types are already legal)
     one must not build i32/i64 nodes -- only legal nodes and ready-made
     calls; in `ReplaceNodeResults` (TYPE legalization) one may (including
     returning a value of an illegal type: `makeLibCall().first`,
     `ZERO_EXTEND` -- the legalizer will split it itself). Promoting an
     operation to i32 via `setOperationPromotedToType` only works if the
     promoted type is legal (X86, Hexagon), otherwise an assert.
83. **A 32-bit libcall argument from a word without an i32 node** -- the hook
     `TargetLowering::splitValueIntoRegisterParts` (the first line of
     `getCopyToParts`) + `MakeLibCallOptions::setOpsTypeOverrides({i32})`:
     `{x, 0}` for the IR type i32 from an i16 node (generic would build a
     ZERO_EXTEND to i32). The hook does not receive ExtendKind -- only for
     unsigned extension and with an exact condition (VT, PartVT, NumParts),
     otherwise false (generic). This is how ARM, RISCV, SystemZ, PPC do it.
84. **`MCRegisterClass::contains()` does not understand virtual registers**
     ("This does not include virtual registers"): the check
     `GR16AllocRegClass.contains(SrcReg)` in `storeRegToStackSlot`/
     `loadRegFromStackSlot` is always false for an RA spill. RegAllocFast
     folds spills into memory operands and does not call these hooks -- the
     defect lived from E2.4 until the first explicit Greedy spill (-O2).
     Check by class: `GR16AllocRegClass.hasSubClassEq(RC)`.
85. **`SelectionDAG::getNode(EXTRACT_ELEMENT)` for integers = `srl` + `trunc`**
     (extracting a word of i32/i64 -- a shift by 16/32/48). The Custom action
     for i32/i64 shifts must pass constants that are multiples of the word
     width to generic (`ExpandShiftByConstant`: word moves, 0 calls) --
     otherwise EVERY word extraction (the upper words of a libcall result
     when returning i32/i64) became a call to `__lshrsi3/__lshrdi3` (up to 3
     extra calls per function). Quality diagnostic: the table "function ->
     list of jsr" built from the asm.
86. **`CodeGenPrepare::despeculateCountZeros`** (-O1+): `llvm.ctlz/cttz(x, i1
     false)` -> `freeze` + `icmp eq x, 0` + branching + phi (`cttz(x, true)`
     in the branch), if `TLI.isCheapToSpeculateCttz/Ctlz(Ty)` = false. For
     targets where the comparison of the wide type is not implemented and
     the libcall is correct for zero -- return true (`BasicTTIImpl` sees it
     the same way).
87. **The creators of "wide" nodes:** DAGCombiner merges `sdiv`+`srem` with
     common operands into `SDIVREM` (the action is Legal by default for ALL
     types; for i16 an explicit Custom/LibCall path is needed, an i32 node
     simply does not arise -- the type is illegal). `EXTRACT_ELEMENT` selects
     only one half: for i64 -- a cascade (otherwise the assert "Bad
     EXTRACT_ELEMENT!"). `TargetLowering::expandMUL_LOHI` with
     `OnlyLegalOrCustom` returns false if the half type has no Legal/Custom
     mulh -> libcall `MUL_I32`; and `Expand` for `SMUL_LOHI` i16 asserts
     `isTypeLegal(i8)` -- the creators of such nodes check only
     `isOperationLegalOrCustom`; with Expand such nodes do not arise.
88. **FileCheck: `CHECK-COUNT-N` searches from the previous match to the next
     `CHECK-LABEL`** -- the order of the COUNTs in a block matters (cttz64:
     three "add #20" before the fourth call -- `COUNT-4 jsr` and then
     `COUNT-3 add` will not be found); regular expressions -- only inside
     `{{ }}` (`R[0-7]` is a literal); -O0/-O2 and legacy/new-PM differ in
     layout (`blt`/`bge`) and registers -- define CHECK and OPT from the
     actual output of both runs. `COUNT-1: jsr PC, __X` catches extra calls
     (lesson 85).
89. **Reading the asm is mandatory for formulas:** rc=0 and the verifier do
     not see wrong arithmetic -- the cttz i32 bug ("+32" instead of "+16"
     when the low word is zero; accidentally correct for x = 0) was found
     only by reading the asm. For each new formula -- a run with specific
     words and a manual check of which branch adds what.
90. **The target files are not clang-format clean** (clang-format 20/23
     with the LLVM `.clang-format` gives ~150-1200 edits per file -- the
     manual alignments of E2): do not apply it to whole files, new fragments
     -- in the style of the surrounding code. Check of the new lines:
     `R:\etc\temp\opencode\e32-fmt-added.ps1` -- every line added in the
     diff must survive clang-format verbatim (at E3.2: 83 lines, 0 edits).
91. **The custom inserter (`EmitInstrWithCustomInserter`, FinalizeISel) works
     in the SSA phase** -- PHIElimination and TwoAddressInstructionPass run
     later. Emit the two-address form in it with DIFFERENT vreg dst/tied-src
     (as in the ISel output `%5 = ADD_rr %3, %4`), the copy will be inserted
     by TwoAddressInstructionPass. The combination "%t = COPY %y; %t = COM_r
     %t" gives "Multiple virtual register defs in SSA form" (MachineVerifier).
     The verifier checks that the tied operands are identical only after
     TwoAddressInstructionPass (`TiedOpsRewritten`: "Two-address instruction
     operands must be identical"; there is no "tied operands are not
     identical" message in LLVM 23). The invariant of sec. 3.7 item 2 has
     been corrected.
92. **A new CodeGen form -> compare the MIOperandInfo of the operands of the
     canonical instruction** (the invariant of sec. 3.7 item 7): in `XOR`
     (F3) the leading operand is `PDP11RegOp` = ONE MCOperand register, then
     GenOp (a triple). Adding `XOR_rr` to the common list "GenOp, GenOp"
     gave an assert `isReg()` in MCInst.h (the first operand is a mode imm).
     The canonical `XOR` got `PDP11MCRel<"XOR", 1>`.
93. **`InstrEmitter::AddOperand` takes `getSExtValue()` of a constant**: an
     i16 constant 0177400 from XForm would become imm -256 ("bic #-400").
     For unsigned masks XForm returns `getTargetConstant(..., MVT::i32)` (the
     ARM canon `t2_so_imm_not_XFORM`): "bic #177400", "bic #177776",
     "bic #100000" -- as in the spec. For `mov`/`xor` with a negative i16
     constant from the IR the signed printing remains ("mov #-100000" in
     fneg) -- this is the general rule for printing i16.
94. **A "single use" PatFrag must carry the predicate.** `and_su` was
     declared without `[{ return N->hasOneUse(); }]` -- the BIT pattern also
     matched a multi-use `and` (the flags were set by `bit`, the value was
     recomputed with `com; bic`). SelectionDAG mechanics: a "register
     class" leaf in a pattern matches ANY node of that type, including one
     not yet selected (`cmp (add x,y), 0` -> `tst` with the vreg of the
     `add` node created when emitting cmp; the node is selected later, the
     scheduler places it before cmp) -- the "materialization" of the cmp
     operand happens by itself.
95. **The agent's file reading tool may return STALE content**
     (PDP11ISelLowering.cpp showed the former line layout at the start of
     the E3.2 session): the exact text for patches -- from disk
     (`[IO.File]::ReadAllLines`, the patcher `e26-patch.ps1` reads the
     disk); anchors in specs -- ASCII strings, without "counting spaces by
     hand" (an extra space in an anchor -- MISMATCH; continuations in TD --
     21 spaces under `PatFrag<(`); `; PREFIX: text` in a test comment is a
     FileCheck directive (in the MIR-check block write "In MIR ...", not
     "MIR: ...").
96. **Numbers are cross-checked only with a tool.** 16776960 is 0x00FFFF00,
     not 0x00FF00FF (16711935): the "distorted masks" of the legalizer
     turned out to be a translation error; the suspicion of a common LLVM
     bug (x86-64 i128, MSP430 i32) cost ~1.5 hours -- instrumenting
     `ExpandIntRes_Constant` (with a revert via `git checkout`) showed the
     correct values. Same place: Windows PowerShell 5.1 `'{0:x}' -f [bigint]`
     prints a WRONG hex for values longer than 64 bits (the parsing is
     correct) -- cross-check big numbers in Python
     (`E:\etc\miniconda3\envs\llvm-pdp11\python.exe`). Rule: before looking
     for a bug upstream -- recompute the expectation with a second tool and
     check it on a second target/build.
97. **`update_llc_test_checks.py` + PDP11:** `ASM_FUNCTION_PDP11_RE`
     (`^_?(?P<func>[^:\n]+):[ \t]*;+[ \t]*@"?(?P=func)"?\n(?P<body>.*?)\n\.Lfunc_end[0-9]+:\n`),
     `scrub_asm_pdp11` and entries in `get_run_handler` are sufficient. On
     Windows: files with Cyrillic -- only with `PYTHONUTF8=1` (`common.py`
     opens in the locale encoding, cp1251); the suite
     `llvm\test\tools\UpdateTestChecks` is entirely Unsupported on the host
     (`lit.local.cfg` looks for `llc` without `.exe`) -- check by running
     directly: a copy without MIR lines -> the tool -> the RUN lines of the
     generated file (`e32-utc-cross2.ps1`; at E3.2: 27 functions, 448 CHECK
     lines, 4/4 RUN). The tool preserves foreign CHECK lines with regular
     expressions -- for full generation feed it IR without them.
98. **A separate `Pat` for a two-address instruction lists only the `ins`
     operands** (the ARM canon `t2BICri`):
     `(BIC_ir GR16Alloc:$src1, inv16imm:$src2)`; XForms (`SDNodeXForm` + a
     `PatLeaf` with it) are written both in the left and in the right part.
     `SDNodeXForm<imm, ...>` returns an SDValue
     (`CurDAG->getTargetConstant`).
99. **FileCheck: `-stop-after=finalize-isel` works in both llc pipelines
     with an IR input** (the MIR output is identical) -- criteria of the
     form "in MIR exactly X; Y" are checked in the test itself (RUN lines
     with the MIR prefix; vregs -- with regular expressions). For
     interleaved pairs ("com; bic" between moves) -- `CHECK-DAG-COUNT-N`
     (COUNT-N searches from the previous match, item 88). The "0 warnings"
     criterion -- for both compilers: a TU recompiled because of the
     regenerated `.inc` shows the old warnings (clang
     `-Wunused-private-field`: the unused field `Ctx` in PDP11MCCodeEmitter
     since E1 -- eliminated in E3.2).

100. **The contract of `ReplaceNodeResults` -- one value per node result**
     (`DAGTypeLegalizer::CustomLowerNode`: `Results.size() ==
     N->getNumValues()`, each `Results[i]` replaces `SDValue(N, i)`); the type
     of a value may be illegal. Returning the "words" directly (one push_back
     per word) is not allowed -- the assert "Custom lowering returned the
     wrong number of results!". A target node with 2/4 i16 results is packed
     into `BUILD_PAIR` (i64 -- `BUILD_PAIR(BUILD_PAIR(w0,w1),
     BUILD_PAIR(w2,w3))`), `ExpandRes_BUILD_PAIR` splits it back into the same
     words. The canon: ARM `ExpandREAD_REGISTER`, AArch64 (i128).
101. **`MachineInstr::isDead` does not delete instructions with a def of a
     reserved register** ("Don't delete ... any reserved register defs") -- on
     PDP-11 an instruction with `Defs = [PSW]` is never dead for
     DeadMachineInstructionElim, even with the dead flag. For multi-result
     forms (ADD32) the words with a dead result have to be skipped at
     expansion: `MRI.use_nodbg_empty` on the def operands of the pseudo in
     the custom inserter (FinalizeISel -- all users already exist; ISel
     substitutes IMPLICIT_DEF for dead words). A side consequence of the same
     rule: "dead" loads are not deleted at -O0 (lo_only in i32.ll: two
     superfluous "mov X(SP), R0").
102. **DAGCombiner canonicalizes "x - c" into "add x, -c"** (at -O0 as well):
     the SUB...I (immediate) forms are unreachable -- take this into account
     when designing subtraction forms with a constant; SUB32/SUB64 are general
     (the constant comes in a register).
103. **The asm output is octal, the MIR is decimal.** "mov 14(SP), R2" in the
     asm = offset 12 in the MIR; when comparing argument offsets, do not mix
     them (a false alarm about "going beyond the arguments" cost ~20 minutes).
104. **PowerShell: variable names are NOT case-sensitive** -- `$l` and `$L`,
     `$out` and `$Out` (a parameter), `$exe` and `$Exe` are one and the same
     variable: the loop `$l = $L[$i]` clobbers the array, the assignment
     `$exe = ...` corrupts the parameter. Three times in one step. Rule: names
     that do not differ only by case; inline commands with `\(`, `| $_ ...`
     inside parentheses, here-strings are unreliable -- everything goes into
     script files (item 71); `Try` is a keyword (it cannot be a function
     name); `-print-after=X` silently does not work -- only
     `-print-after-all`.
105. **FileCheck in MIR blocks:** (a) the capture `[[X:%[0-9]+]]` includes
     the `%` (`%0:gr16alloc`) -- it is written WITHOUT a leading `%`,
     otherwise the regex requires "%%"; the uses of `[[X]]` are also without
     `%`; `%{{[0-9]+}}` -- without a capture; (b) a `CHECK-LABEL` of one and
     the same line cannot match twice: the "boundary" of a block and the
     "start" of the next block with the same name -- leave one of them; (c) a
     `CHECK-NOT` without a following MATCH pattern stretches to the end of
     the file -- close every NOT block with a LABEL; (d) the typo `]]`
     instead of `}}` -- "found start of regex string with no end".
106. **Formatting of the added lines only:** `clang-format-diff.py -p1
     [-i]` (over `git diff -U0`) or `e33-fmt.py --check` (clang-format with
     `-lines=<added ranges>`, comparison via difflib -- the index shift
     caused by other lines does not interfere; at E3.3: 220 lines, 0
     changes). Checking the whole file (`e32-fmt-added.ps1`) gives false
     alarms: OLD lines of a paragraph get re-flowed together with the new
     ones (comment headers are not folded "greedily"; line 1 of
     `PDP11ISelLowering.h` -- 81 columns, since E2). clang-format here counts
     columns in code points (Cyrillic -- 1). After `clang-format-diff -i` the
     file gets MIXED line endings (LF fragments in a CRLF file) -- normalize
     (`e33-eol.ps1 -Path <file> -Eol crlf|lf`), check with `git ls-files
     --eol`.
107. **DEFECT E2.5 (found in E3.3, FIXED -- sec. 3.11, lessons 111-120): a
     phi copy between the compare and the branch.** `llvm::findPHICopyInsertPoint` (PHIEliminationUtils.cpp)
     returns `MBB->getFirstTerminator()` -- the copy is placed before the
     first terminator of the predecessor; in our target CMP is not a
     terminator, while Bcc is -> `CMP; COPY...; Bcc`; after RA COPY =
     MOV_rr/MOV_rm (N/Z!), RegAllocFast folds it into a spill store. At
     -O1/-O2 `TailDuplicator::duplicateSimpleBB` removes the empty copyT (it
     contains only BR) and redirects Bcc to merge -- the "fresh blocks" of
     E2.5 do not protect. DIAG: `report_fatal_error` is not an option (the
     code is silently wrong); the detector is `e33-scan-hazard.ps1` (a
     flag-setting instruction between tst/cmp/bit and Bcc in the asm; all
     positive tests x -O0/-O1/-O2 x both pipelines): in the suite the only
     hit is `call.ll: farloop` -O0 (pinned by CHECK lines since E2.6: `cmp
     R1, R2; mov R1, 10(SP); mov R0, 12(SP); bge`). Reproducers: `e33-phi.ll`
     (O0: phi_edge/phi_fall/loop_phi), `e33-sel.ll` (O2: sel_press), the
     user's E3.2 build -- the same. PARTIAL measures are no good: explicit
     copies in copyT/copyF (the MSP430 Select16 canon) fix only select;
     "sinking CMP towards the branch" post-RA breaks on `tst R2; mov R0, R2;
     bcc` (the copy corrupts an operand of the compare). The proposal is in
     sec. 3.10 (CMP+Bcc as one pseudo until post-RA, or isTerminator on the
     compare form used for branches + analyzeBranch via Cond with the compare
     operands). FIXED -- sec. 3.11: the compare operands travel in the
     consumer nodes, and "compare + branch" is one pseudo-terminator until
     the last pass before emission.
108. **Flag chains and the scheduler:** the pair "def PSW -> use PSW" cannot
     be broken by a flag-setting instruction: for a later (in program order)
     instruction X with a def PSW there is an anti-dependence on the use in
     Bcc/ADC (X will not be raised above the use), for an earlier one -- an
     output dependence with CMP/ADD (it will not sink below it). Therefore in
     ADD/ADC chains `Uses = [PSW]` on the reading forms is sufficient, and
     PHIElim/RA copies between the instructions of a chain are safe for C
     (MOV sets only N/Z). Only copies BETWEEN the compare and its branch are
     dangerous (item 107).
109. **`update_llc_test_checks.py` on a test with an OBJ prefix:** the copy
     made for the tool must also lose the RUN line "llvm-objdump ...
     FileCheck --check-prefix=OBJ" (otherwise the tool crashes, rc=1, 0 CHECK
     lines -- a dummy "PASS": FileCheck without any checks).
     `e33-utc-check.ps1`: comparison of the multiset of the test's CHECK/OPT
     lines with the regenerated ones + a run of the regenerated RUN lines (at
     E3.3: 490/846/388 -- equal).
110. **TableGen/patcher:** an unclosed `>` of template arguments (`F2<...,
     "adc $dst",` + a line break) -- "expected comma before next argument" on
     the next argument; in the regex patcher an empty replacement in mode R
     now deletes lines (before, it left an empty line -- the "SUB...I" would
     have remained as holes in `let`); anchors in specs are short ASCII
     substrings (`E3\.2: 1138`), not "word for word" ones with Cyrillic;
     there is no `\K` in .NET regexes.
111. **The E2.5 fix -- a flag consumer is fused with its producer as ONE
    pseudo-terminator** (`BRCC_*`, sec. 3.11). What the generic passes
    expect of such an instruction (checked in the LLVM 23 code): it must
    have `isBranch` + `isTerminator` and NOT `isBarrier` (then
    `isConditionalBranch()` works for BranchRelaxation, TailDuplicator
    and BranchFolder); `analyzeBranch` may return a Cond of any length
    with register operands (TailDuplicator::duplicateSimpleBB, BranchFolder
    and MachineBasicBlock::updateTerminator pass it opaquely to
    `insertBranch`); tail merging compares instructions with
    `isIdenticalTo` -- a fused BRCC is compared as a whole; PHI copies
    (`findPHICopyInsertPoint`) and `TailDuplicator::appendCopies` go
    before `getFirstTerminator()`. A new pseudo that reaches the
    AsmPrinter is caught by MCInstLower with the honest "without a
    CodeGenToMC entry".
112. **The pass order decides WHERE a pseudo may be expanded.** LLVM 23:
    RA -> PEI -> MachineLateOptimization (BranchFolder, TailDuplicate,
    MachineCopyPropagation) -> ExpandPostRAPseudos -> PostRAScheduler ->
    BlockPlacement (+ BranchFolder after the placement) -> the target's
    `addPreEmitPass` (BranchRelaxation) -> ... -> `addPreEmitPass2` ->
    AsmPrinter. `expandPostRAPseudo` expands BEFORE the layout passes;
    what must stay one instruction for them (our CMP+Bcc) is expanded in
    `addPreEmitPass2` (both pipelines: `PDP11PassConfig::addPreEmitPass2`,
    `PDP11CodeGenPassBuilder::addPreEmitPass2`). In the legacy pipeline
    the MachineVerifier runs after every pass (including after
    `addPreEmitPass`); in the new PM -- once at the very end.
113. **A pass of the target for BOTH pipelines** (the canon -- the
    wrappers of the AsmPrinter): the class `PassInfoMixin<XPass>` with
    `PreservedAnalyses run(MachineFunction &, MachineFunctionAnalysisManager
    &)` is declared in `PDP11.h`; the legacy part is an anonymous
    `MachineFunctionPass` with `INITIALIZE_PASS(XLegacy, "x-name", ...)` +
    `createXPass()` + `initializeXLegacyPass(PR)` in
    `LLVMInitializePDP11Target`; for the new PM a row
    `MACHINE_FUNCTION_PASS("x-name", XPass())` in `PDP11PassRegistry.def`.
    Then `-stop-after=x-name` works in BOTH pipelines (in the legacy one
    only if the initializer was called). The header is `llvm/PassRegistry.h`
    (NOT `llvm/Pass/PassRegistry.h`); `INITIALIZE_PASS` lives in
    `llvm/InitializePasses.h`. `PassInfoMixin::name()` is derived from the
    class name (`getTypeName`) -- no `name()` of its own is needed.
114. **`MachineOperand` has no `operator==`** (only `isIdenticalTo`, which
    ignores kill/renamable) -- `SmallVector<MachineOperand>` cannot be
    compared with `==` (C3889 in `std::equal`); a loop over
    `isIdenticalTo` is needed (`isSameBranchCond`).
115. **insertBranch builds the instruction from Cond: what is NOT an
    operand of the instruction must not get into it.** With Cond =
    {Bcc, the compare form, the operands} the first version added ALL of
    Cond to the BRCC -- after Early Tail Duplication (`duplicateSimpleBB`
    = removeBranch + insertBranch) the MIR showed
    `BRCC_r 359, 491, %0, %bb.2` (the form 491 = TST_r became an operand)
    and MachineSinking died on the assert `isMBB()`. Rule: after changing
    the representation of branches, look at the MIR after EVERY pass that
    re-creates them (`-print-after-all`: Early Tail Duplication,
    BranchFolder, BlockPlacement), not only after ISel.
116. **The MIR of `-stop-after=<pass>` is a YAML dump** (`name: fn`,
    `bb.N (...)`, every line is indented by two spaces), not the
    `# Machine code for function` of `-print-after-all`; a blank line
    inside a body consists of two spaces -- FileCheck's `-EMPTY` does not
    accept it (it matched only a really empty line far away), so after a
    blank line use `CHECK:`, not `CHECK-NEXT:` (stepped on it again in the
    fix of defect (a): `MIROPT-NEXT` on the PHI of the block after a BRCC;
    the YAML goes to `-o` -- item 124).
117. **PowerShell `>` of the stdout of a native tool RE-ENCODES the text**
    (UTF-16/cp866): `clang-format.exe f > out.cpp` + Copy-Item over the
    source produced a "binary" file (noticed by a byte count and
    `git ls-files --eol`). Never redirect the output of tools over
    sources: use subprocess (bytes: `e25fix-fmtfile.py`) or `cmd /c "a >
    b"`. Related: `git stash push/pop` with `core.autocrlf=true` rewrites
    the working copies with CRLF -- after a stash cycle normalize the EOLs
    again (`e33-eol.ps1`) and check `git ls-files --eol`.
118. **How to classify a newly found failure: ours or pre-existing?**
    `git stash push --include-untracked` -> rebuild the control build
    (1.5 min) -> run the probes -> `git stash pop` -> rebuild. That is how
    both defects of sec. 3.11 (now closed -- sec. 3.12, sec. 3.13) were
    shown to exist on the E3.3 code
    (the crash on select of stack-passed i32, the verifier failure of a
    select inside a call sequence), and the debug-info probe was shown to
    classify identically before and after the fix.
119. **The codegen consequences of fusing CMP+Bcc are visible in three
    places** (sec. 3.11): -O0 -- the phi copy now stands BEFORE the
    compare, and RegAllocFast can no longer let the copy reuse the
    register of the compare operand (`farloop`: +12 bytes); -O2 -- a block
    "mov; cmp; bcc" becomes "mov; BRCC" (one instruction shorter) and
    falls under the tail-duplication threshold (TailDupSize = 2): the loop
    header is duplicated into the predecessors (`branches.ll: while`);
    -O2 in pressure tests the greedy allocator may swap registers (the
    compare no longer occupies a slot of its own: `i64.ll: press`). All
    three are correct; re-pin such tests from the tool.
120. **Checked false alarms of this step (do not repeat):** `BranchFolder::
    HoistCommonCode` is NOT a hazard for "cmp; bcc": Bcc has an implicit
    REGISTER use of PSW, so `findHoistingInsertPosAndDeps` sees the
    flag-setting instruction before a conditional branch and does not
    separate them (the probe `e25fix-hoist.ll`). `MachineSinking` cannot
    sink a terminator. The DAG scheduler cannot CREATE a hazard either:
    the anti/output dependences on PSW keep a flag-setting instruction
    out of the span between a CMP and its Bcc (item 108); only passes
    that INSERT copies at fixed points can (PHIElimination, RA,
    TailDuplicator).
121. **A leaf `frameindex` in a pattern puts the RAW FrameIndex node into
    the machine node** (the fix of defect (a), sec. 3.12). The matcher
    copies a leaf operand as is (`OPC_RecordChild0` ->
    `OPC_MorphNodeTo1<ADDframe>`); later `selectFrameIndexValue` selects
    the same node as a VALUE (morphing in place or `ReplaceNode`) and that
    operand becomes the result of `ADDframe fi, 0` -> "ADDframe %vreg,
    imm" without a frame index (PEI skips it; the AsmPrinter -- an honest
    fatal). It does not even take several uses: the user holding the node
    is the matched instruction itself. Rule: a pattern takes only a
    TargetFrameIndex -- the XForm `to_tframeindex` (the canon of
    RISCV/Sparc); in an instruction pattern with an implicit result --
    through a PatLeaf in the SOURCE (`tfi_leaf:$fi`, like `inv16imm`); in
    `def : Pat` the XForm stands in the result dag. The same class of
    trouble: any leaf that C++ selection morphs or replaces (Register
    nodes are safe -- CopyFromReg is matched as a whole).
122. **Describe a defect by its MECHANISM, not by the first reproducer.**
    Sec. 3.11 recorded defect (a) as "select of i32/i64 stack arguments at
    -O1+; -O0 is not affected" -- from the reproducer at hand. A
    five-line probe built from the mechanism (one use of "add FI, imm" as
    a value) crashed at -O0..-O3. Before fixing: enumerate the shapes the
    mechanism predicts (a single use / several uses / the addresses
    absorbed by SelectAddr / what DAGCombiner reassociates) and run them
    at ALL levels in both pipelines with the verifier; the "compiles"
    shapes also explain why the suite did not catch the defect (E2.6
    tested the offset 0 only).
123. **TableGen: `SDNodeXForm` / `PatLeaf` records have no `Defs`** --
    inside `let Defs = [PSW] in { ... }` they give "Value 'Defs' unknown!"
    (one error per use); such helper records go before the block, the
    instruction stays inside. The XForm code sees `<opc.SDClass>* N`
    (here `FrameIndexSDNode *N`) and `CurDAG`: `N->getIndex(),
    N->getValueType(0)`.
124. **`-stop-after=<pass>` writes the YAML machine function to `-o`**: `-o
    NUL` -- nothing is printed (the first `fixa-dump.py` printed nothing),
    `-o -` -- to stdout (the RUN lines of the tests). The layout: the IR
    is embedded at the top (`--- |`), then per function `---`, `name:` at
    column 0 and padded (`name:            fn`), `body: |`, block lines
    with two spaces, instructions with four (`    %0:gr16alloc = ADDframe
    %stack.0.q, 2, implicit-def dead $psw`); the operands are printed
    WITHOUT register classes there.
125. **The OBJ block and the double syntax check of a test must be at the
    same opt level.** Two valid variants of the template: all -O0
    (`cmp-branch.ll`) or all -O2 (`pointers.ll`, `frame-value.ll`); a mix
    (an -O2 object for OBJ, an -O0 asm for the check) "fails" with a diff
    of two different objects -- the first lit run of `frame-value.ll`.
126. **`update_llc_test_checks.py` and `-stop-after` RUN lines**: hide
    them from the tool (a copy without these lines -- it is meant for asm
    output) and put them back by index (`fixa-gen.py`); once a comment
    wrapped in two lines got between the restored RUN lines -- splice
    back whole comment blocks and look at the result.
127. **The `edit` tool and Cyrillic (re-checked 2026-12-18 after the
    OpenCode update -- at the user's request).** A controlled experiment
    (`fixa-edittest-setup.py`, `expected.json`, `-verify.py`: a synthetic
    file with Russian lines, em dashes, angle quotes, the letter yo and
    the numero sign, in LF and CRLF variants; 14 cases x 2): pure ASCII,
    mixed, Cyrillic-only, multi-line, `replaceAll`, a substring of a
    Russian word, new Russian text -- 26 of 26 byte-exact against the
    expected result computed in Python (the original with the
    replacement, the EOL of the file); the failure cases (not found / old
    == new / two matches without replaceAll) leave the file intact; the
    "\n" of newString becomes CRLF in a CRLF file, no CR appears in an LF
    file. Real files: the td, the cpp, `unsupported.ll` (-21 lines),
    `PDP11.md` (a row appended to a 206 KB file) -- `fixa-check.py`
    (strict UTF-8, BOM/NUL/U+FFFD, the EOL style, every line outside the
    hunks byte-identical to HEAD): clean. CONCLUSION: the UTF-8 patchers
    (`e26-patch.ps1`, `e33-patch2.ps1`, `e25fix-patch.py`) are no longer
    needed for Cyrillic edits -- use `edit`. What remains: (1) the tool
    has a "fuzzy retry" -- if oldString is not found exactly, it silently
    matches a span that differs in typographic dashes, quotes or spaces
    (an em dash vs a hyphen) -- copy oldString from `read` exactly and
    look at `git diff` afterwards; (2) several `edit` calls on ONE file
    in one parallel block are a race (read-modify-write): they happened
    to land twice in this step, but send them one at a time and verify;
    (3) what is NOT about `edit` and still holds: inline Cyrillic in
    PowerShell commands, the `>` redirect of a native tool's stdout, the
    CRLF after `git stash pop` (items 71, 117). The old failure ("the
    edit tool stumbles even on single ASCII lines next to Cyrillic",
    E2.7) is not reproducible with the current version.
128. **A "no matches" of the `grep` tool on `PDP11-STATE-EN.md` was
    wrong** (a three-way alternation, all three fragments present --
    Select-String found them): with a complex regex confirm a negative
    through another tool before concluding.
129. **A custom inserter that creates blocks sets their call frame size**
    (the fix of defect (b), sec. 3.13). `MachineBasicBlock::CallFrameSize`
    is the size of the call frame at the ENTRY of the block (0 by default);
    `MachineVerifier::verifyStackFrame` carries the frame state along a DFS
    path and reports "Call frame size on entry does not match value
    computed from predecessor" on a mismatch; a fresh block of an inserter
    has 0 while it is entered with the frame set up. The canon of
    X86/RISCV/AVR: `unsigned CallFrameSize = TII.getCallFrameSizeAt(MI);
    NewMBB->setCallFrameSize(CallFrameSize);` on every new block (the
    backward search finds ADJCALLSTACKDOWN/UP in the block, otherwise the
    entry size of the block -- a second diamond of the same sequence gets
    the right value). On the PDP-11 any call with two or more arguments has
    a nonzero frame (only R0 carries an argument).
130. **Where the MachineVerifier runs.** The legacy pipeline: after ISel
    (`TargetPassConfig::printAndVerify("After Instruction Selection")`)
    and at the end (`addMachinePostPasses`). The new PM: only at the end --
    in `CodeGenPassBuilder::addCoreISelPasses` the line
    `// printAndVerify("After Instruction Selection");` is commented out;
    the final `MachineVerifierPass` is added unless `-disable-verify`.
    So a defect of the state right after ISel is invisible in the new PM's
    normal run (PEI has repaired the state by then): pin it in MIR
    (`-stop-after=finalize-isel`, both pipelines), do not rely on the RUN
    lines alone. `MIRParser` always verifies the parsed machine function
    (`MF.verify(nullptr, nullptr, &errs())`) -- a MIR dump of a defective
    state fails on input, in both pipelines, before any pass runs.
131. **The new PM of `llc` ignores `-run-pass`**: only the legacy flow of
    `llc.cpp` reads it (`getRunPassNames`); with `-enable-new-pm` the WHOLE
    pipeline runs -- every "single pass" experiment on a MIR file is a full
    compile from the parsed body (the pipeline listing in a crash dump
    shows it). A chosen list of machine passes -- `-p
    "machine-function(a,b)"` with MIR input (`-passes`/`-p` is "for .mir
    file only"); `-stop-after=<pass>` from IR works in both pipelines. The
    pass names differ: `prologue-epilog` (legacy) / `prolog-epilog` (new);
    `-print-pipeline-passes` prints the list only in the new PM (the legacy
    output is empty). A bisection by `-stop-after` over the pipeline order
    -- `fixb-bisect.ps1 -In <ll> -Passes "a,b,..."` (the first FAIL is the
    pass; the truncated pipeline has no final verifier).
132. **Defect (c) (open, common code): a pass that erases instructions AND
    uses a cached SlotIndexes.** `MachineSinkingPass::run` (new PM) takes
    `SlotIndexesAnalysis`/`LiveIntervalsAnalysis` from the MFAM cache (the
    legacy pass: `getAnalysisIfAvailable`, null before RA);
    `PerformTrivialForwardCoalescing` erases a copy with a plain
    `eraseFromParent()` -- no delegate is registered, the erased address
    stays in `mi2iMap`; then `SplitCriticalEdge` (BreakPHIEdge after the
    MIR `early-tailduplication`) indexes the new branches, the allocator
    recycles the erased address -> `assert(!mi2iMap.contains(&MI) && "Instr
    already indexed.")`. The pass does not preserve the analysis, so
    without assertions nothing happens. Diagnosis without symbols: a
    temporary `errs()` in common code (sec. 5 item 133). The reproducer and
    the proposals -- sec. 3.13.
133. **A crash stack without symbols.** The control build has no PDB for
    `llc.exe` (`llvm-symbolizer` answers `??`; PDBs exist per library only,
    `-Fdlib\CodeGen\...\LLVMCodeGen.pdb`); there is no gdb/lldb for the
    Release build. The way out: temporary `errs()` prints in the common
    sources (`MachineFunction::deleteMachineInstr`: the pointer, the
    delegate, the MI; `~SlotIndexUpdateDelegate`: the insertions;
    `MachineSinkingPass::run`: the cached analysis pointers), `fbuild.cmd
    llc` (3 TUs + the link, ~2 min), then `git checkout -- <files>` and a
    rebuild to return to the clean baseline (verified: `git status` is
    empty, the prints are gone). The first edit failed on a line with 9
    leading spaces, not 10 -- copy oldString from `read`.
134. **FileCheck: outside `{{ }}` the check text is LITERAL** --
    parentheses, `+`, `.`, `@` are not metacharacters; a backslash is a
    literal character too: `bb.1 \(%ir-block.0, call-frame-size 8\):`
    never matches, `bb.1 (%ir-block.0, call-frame-size 8):` does (as does
    `blt 50 <sel_arg+0x28>` of `cmp-branch.ll`). Only `{{...}}` and
    `[[...]]` are regexes. (`fixb-fctest.py` -- the probes.)
135. **Immediates in the asm are OCTAL** (the project's hook
    `MCAsmInfo::printInt`, upstream candidate No. 3): `sub #10, SP` is 8
    (`ADJCALLSTACKDOWN 8`), `#177776` is -2. A false alarm of this step:
    "the asm prints 10 where the MIR says 8" -- compare an asm immediate
    with MIR through the octal, or look at the encoded word in the objdump
    (`c6 e5 08 00`).
136. **A defect by its mechanism -- and a failing probe is a NEW defect
    until proven otherwise** (lesson 122, once more). (b) was recorded as
    "a select as an argument of a call"; the probe by mechanism showed that
    on the PDP-11 the frame of ANY call with two or more arguments is
    nonzero -- every select diamond the scheduler puts inside such a
    sequence. Two probe functions (`p10_i32`, `p11_loads`) failed for
    another reason (their diamonds stood BEFORE the call sequence) -- that
    was defect (c). And: take the functions of a test VERBATIM from the
    probe where the position of the diamond was verified in MIR -- the same
    select with other arms (`%b, %c` instead of `%a, %b`) made the
    scheduler put it before the call sequence, and the attribute did not
    appear.
137. **PowerShell, once more (items 71, 117).** `--args "-debug-only=x"`:
    argparse takes the value for an option of its own -- write
    `--args="-x"`; `$t.log` is a property access (empty + ".log") --
    `${t}.log`; `& $x = '...'` is a syntax error; a Python `-c "...$..."`
    or with nested quotes inside a PowerShell string is mangled -- write a
    script file with the `write` tool instead; `$_.Line` on strings prints
    nothing; `Select-Object -First/-Last` hides the head/tail of an output
    -- in a failure read the log file.
138. **`fixb-run.py`, `fixb-mir.py`, `fixb-err.py`, `fixb-fixb.py`** (a
    run of llc with the captured output; the MIR after a pass, per block
    with the attributes; the whole stderr; only the instrumentation lines)
    -- the tools of this step for "where exactly does it fail"; an explicit
    `--ver` is needed for `-verify-machineinstrs` (without it a probe is
    silent about the verifier defects -- the first run of the step).
139. **Check the upstream BEFORE preparing a common-code fix** (the
    preparation of the fix of defect (c), 2026-12-21). The same defect may
    already be fixed there. The way: the raw file of the current main --
    `curl.exe -L -s -o <file> https://raw.githubusercontent.com/llvm/
    llvm-project/main/<path>`; the recent commits of the file --
    `https://api.github.com/repos/llvm/llvm-project/commits?path=<path>
    &per_page=20` (JSON; the titles of the last months); the files and the
    hunks of a PR -- `.../pulls/<N>/files`. That is how PR #238888 turned
    out to be our defect (c), found upstream independently a month and a
    half earlier ("the SI became corrupted in
    PerformTrivialForwardCoalescing which destroys MI without updating
    SI") -- the prepared own fix (guard the erase sites, sec. 3.13
    proposal A) was superseded by a backport of an upstream-reviewed
    change. The upstream reproducer may already sit in the tree: our
    `llvm/test/CodeGen/X86/setuge.ll` crashes on i686 in the new PM -- a
    ready negative control.
140. **`fixa-probe.py` does not carry global definitions** (the fix of
    defect (c)). The splitter keeps only the header up to the first
    `define` -- a probe function using a global (`fixb-probe2.ll:
    r6_i32_glob`) "fails" in EVERY run with "use of undefined value" at
    all opt levels in both pipelines; that is the probe's artifact, not a
    defect: compile the whole file with `fixb-run.py` to check such a
    function.
141. **A common-code step and the user's shared-lib build** (the fix of
    defect (c)). `e32-user-build.cmd` is target-only -- for a common
    CodeGen change take `fixc-user-build.cmd` (the same + LLVMCodeGen).
    The build relinks `libLLVMCodeGen.dll` but NOT `llc.exe`: the import
    library does not change (the fix exports nothing new), and ninja's
    restat turns the remaining targets into no-ops ("no work to do" on
    the re-run; the log shows only the TU + the DLL link). That the fix
    is live is verified by PROBING the build's llc, not by exe timestamps
    (llc.exe still carries the old date -- it loads the new DLL).
142. **The world of i1 (E3.4): the result of SETCC in the DAG is i1, not
    i16** (a comment of the old code and the preparation of the step said
    i16). Consequences, all verified with `-debug-only=isel,legalize-types`
    on the Debug build: the type legalizer walks bottom-up and visits
    SETCC BEFORE its consumer BRCOND, promotes its i1 result into a COPY
    SETCC' (the same wide operands) and puts the copy into the worklist
    AT ONCE -- whatever its liveness; `LowerOperation(SETCC)` therefore
    fires on the TYPE legalization, for the copy only. The generic
    `ExpandBRCOND -> BR_CC` of the old path is never reached for a wide
    setcc. Three entry points are needed: BR_CC Custom (a direct setcc:
    DAGCombiner folds `brcond(setcc)` before the type legalization when
    BR_CC is legal/custom for the operand type), BRCOND i1 Custom (the
    inversions of the DAG builder: `xor (setcc), -1` for icmp/fcmp,
    `setcc (setcc), 1, ne` for other booleans such as the overflow bit;
    and `br (fcmp)`), SETCC Custom (the copy -> a legal marker). To
    decide the liveness of the copy by its readers is WRONG: part of the
    consumers is not processed yet (bottom-up), "no readers now" is not
    "dead" -- a silent wrong code instead of a diagnostic (checked).
143. **The DAG builder inverts a branch when the true successor is the
    next block** (so the fallthrough is the true path); on -O2 and when
    the successor is not the next one the condition stays direct. Both
    shapes MUST be in the tests ("t" next and "f" next). The DAGCombiner
    canonicalizes against the constant: `x < C` -> `x <= C-1`, `x > C` ->
    `x >= C+1` (a constant shifted by one arrives), an inversion made by
    the builder is NOT re-canonicalized ("lt C+1" arrives as is);
    "sle 0x7FFFFFFE" is reduced to "ne 0x7FFFFFFF", "sle 0x7FFFFFFF" --
    to a constant ("mov #1; tst; bne"): a test with a trivially true or
    false comparison tests nothing. The promoted copy of a float setcc
    softens: `br (fcmp)` reaches the BRCOND hook as a float setcc -- call
    `TargetLowering::softenSetCCOperands` (public in TargetLowering.h)
    with the chain in/out and splice the libcall chain into the branch
    chain; the generic duplicate of the call (built for the copy) dies by
    itself. `select` with i16 arms over an icmp i32 never sees the hook
    nor the marker: DAGCombiner folds `select (setcc)` into SELECT_CC
    first -- the generic select_cc tree (correct, long; checked by
    execution; since E3.5 -- the target chain, sec. 3.17).
144. **How to read our CMP**: the flags are "src - dst" -- the FIRST
    operand minus the second (spec sec. 1.3; the mnemonic of a Bcc relates
    to "the first operand vs the second"). In the I-form "cmp #imm, a;
    Bcc" the constant is the source, so the mnemonic relates to "imm vs
    a" ("bgt" = a < imm, "bhi" = a <u imm) -- read "naturally" (as
    "dst - src") the chains of E3.4 look inverted. `tst` clears C: "bcs"
    after it is dead, "bhi" = "the operand is nonzero" -- the zero word of
    the constant needs no swap in the inserter. The tool to settle such
    doubts is an EXECUTABLE check: `e34-sim.py` runs the object code of
    the new functions in a small simulator against the IR semantics (the
    text checks of lit prove the shape, not the semantics). The reference
    table of the simulator must mirror the test's calling convention
    EXACTLY (an i32 argument -- a lo/hi pair with a step of 4 bytes; i16
    arguments after i32 ones -- on the stack with an alignment gap; a
    wrong table gives a flood of false mismatches -- check the prologue
    of the function in the listing first).
145. **FinalizeISel continues scanning from the block a custom inserter
    returns** (FinalizeISel.cpp:67): an inserter that creates a chain of
    blocks and moves the trailing branch away must return the LAST block
    (returning thisMBB leaves a dangling iterator -- a crash or a skipped
    instruction). `MachineBasicBlock::removeSuccessor` in this LLVM does
    NOT update the PHIs of the successor: an inserter that redirects edges
    fixes the PHI entries itself (one entry per new predecessor). In the
    .td of such pseudos `$cc` is an ISD::CondCode when the pseudo is
    expanded by the inserter (NOT a Bcc opcode as with BRCC_*) -- say so in
    a loud comment; the numeric Bcc opcodes in a MIR check are stable
    (new pseudos are appended after the old ones).
146. **The FileCheck conventions of the suite (rakes of the hand-written
    lines of E3.4)**: a virtual register is captured WITHOUT the percent
    sign before the brackets -- `[[X:%[0-9]+]]:gr16alloc` (the regex
    itself starts with `%`); `%[[X:...]]` requires a doubled percent sign
    and never matches; a stack slot -- `[[S:%stack.[0-9]+]]`. Loads that
    come in an unknown order -- MIR-DAG (a plain `MIR:` that does not
    match in ITS function silently matches later in the file and shifts
    every following check). `MIR-NOT:` is a RANGE: from the previous check
    to the NEXT check of the same prefix -- at the end of a function it
    covers the next function too unless that one has a `-LABEL` of the
    same prefix. `CHECK-COUNT-N:` finds N occurrences by itself (a
    `CHECK:` after it looks for the N+1-th). After the register allocator
    the lines of the MIR dump start with `$rN = `, not with the opcode.
    The branch order of a hand-written block is cross-checked against the
    dump by a script (`e34-verify.py`), never by eye.
147. **A hand-written check that no RUN line executes is dead** (found in
    E3.4): the OBJ block of `i64.ll` (E3.3) had OBJ lines but the RUN line
    with `--check-prefix=OBJ` was missing, and the blocks went not in the
    order of the section. After writing a check block -- make lit FAIL
    once by breaking it (or run FileCheck with that prefix by hand) before
    trusting it. The other tests were checked: only `i64.ll` had OBJ lines
    without a RUN line.
148. **The regeneration cycle of a test with hand-written lines**:
    `e34-cycle.ps1 -Test <t> -Add <add-file> -ExpRun` = the HEAD bytes of
    the test (through `cmd /c "git show ... > file"` -- a PowerShell
    pipeline recodes Cyrillic and splits CRLF wrongly) + the add-file (the
    source of truth of the new sections: IR, comments, MIR/EXP lines) +
    `e34-gen.py`; the diff must be ONE purely additive hunk (the existing
    CHECK/OPT regenerate byte-for-byte -- an extra "no regression"
    control). The header edits (a paragraph, OBJ lines, extra RUN lines)
    are made in the tree by hand and are LOST by the next cycle: redo them
    after it. `update_llc_test_checks.py` reorders the RUN lines and
    may drop the ones of unused prefixes -- `e34-gen.py` restores the
    layout. `Set-Content -Encoding UTF8` in Windows PowerShell writes a
    BOM (llc then says nothing useful) -- write probes with
    `[IO.File]::WriteAllText(..., UTF8Encoding($false))`.
149. **EXP checks at -O0** (as in `cmp-branch.ll`): at -O2 the block
    placement rebuilds the chain (the conditions are inverted, the trailing
    branches vanish), so the pairs "compare + Bcc" in the order of the
    chain and the phi copies before the compare are pinned at -O0; MIR
    right after ISel -- at -O2 (as the ADD chains of E3.3). A phi needs at
    least two predecessors in the IR to become a machine PHI at all
    (`br i1 %c, label %t, label %o; o: br label %t`), and a PHI entry
    needs a real edge (`[10, %entry]` into a block that is not a successor
    of entry -- the verifier refuses the module).
150. **The replay stand and the Debug build**: `e27-user-replay.ps1 -Bin
    D:\dev\llvm\llvm-aipdp11-debug\bin -Tag e34` needs
    `E:\etc\msys2\clang64\bin` on PATH (the Debug llc loads the clang64
    runtime DLLs); `e32-user-build.cmd` (target-only, 33 steps at E3.4) is
    enough for a step without common code. That the new code is really in
    the build is verified by compiling one of the new tests with that llc
    before the stand runs.
151. **The value forms of the world of i1 (E3.5)** -- what a consumer of
     a comparison looks like in the legalized DAG (verified with
     `-debug-only=isel` on the Debug build): zext -> `and (copy), 1` (the
     promotion of ZERO_EXTEND adds the generic mask); sext -> DAGCombiner
     `foldSextSetcc` turns it into `select_cc ..., -1, 0` BEFORE the type
     legalization when the result type is legal (i16), and into
     `select (setcc), -1, 0` when it is not (i32/i64); `select (setcc)`
     with i16 arms -> SELECT_CC (`visitSELECT` needs
     `isOperationLegalOrCustom(SELECT_CC, VT)`, which REQUIRES a legal
     type -- a select with i32/i64 arms NEVER becomes SELECT_CC); an i1
     argument/return -> `CopyToReg $r0, (copy)` without a mask.
152. **Where a Custom hook fires**: `ExpandIntegerOperand(N, OpNo)` calls
     `CustomLowerNode(N, operand VT, false)` FIRST -> `LowerOperation`
     with the operands still illegal (the action is keyed by the OPERAND
     type: SETCC/BR_CC/SELECT_CC Custom for i32/i64);
     `ExpandIntegerResult(N, ResNo)` calls `CustomLowerNode(N, result VT,
     true)` FIRST -> `ReplaceNodeResults` (keyed by the RESULT type:
     SELECT/SELECT_CC/ADD/SUB). The results of a node are scanned BEFORE
     its operands: `ReplaceNodeResults` sees the raw operands. An EMPTY
     `Results` means "not mine" -> the generic expansion
     (`CustomLowerNode`: `if (Results.empty()) return false`).
153. **The visit order decides the shape of a condition**: for `select`
     with an i32 result the legalizer has (as a rule) already visited the
     SETCC, so the condition is our materialization node; to say "not
     mine" by the shape is safe only when EVERY own shape is enumerated
     (a raw SETCC with wide operands; our node with the arms 1/0 -- also
     under a surviving `and x, 1`; the narrowed `SELECT_CC(x, y, cc, 1,
     0)`); anything else returns an empty result -> the generic route
     (correct by construction).
154. **Known bits remove generic masks**: `PromoteIntOp_ZERO_EXTEND` adds
     `and x, 1`; `TargetLowering::SimplifyDemandedBits` (ISD::AND) drops
     it when the upper bits of x are known zero; for a target node that
     needs `computeKnownBitsForTargetNode` (the signature: `(const SDValue
     Op, KnownBits &Known, const APInt &DemandedElts, const SelectionDAG
     &DAG, unsigned Depth = 0) const`; for a select-like node a bit is
     known iff known the same way in both arms: Zero = Zt & Zf, One = Ot &
     Of). The hook is the tool; no .td Pat for the mask was needed.
155. **`shouldAvoidTransformToShift`: our shifts are libcalls.** Without
     the hook `zext (icmp slt x, 0)` became `trunc (srl x, bw-1)` = a
     libcall instead of "tst; blt" (`foldSelectCCToShiftAnd`: "(X < 0) ? A
     : 0 -> and (srl X, ...), A"; the same for sext and for select by the
     sign). It had been there for i16 since E2.5/E3.1 -- unnoticed because
     no test had the shape. MSP430 overrides the hook too (with its own
     Amount threshold); we return true for everything until E3.10-E3.12.
     A test "a comparison against zero as a value" is mandatory on a
     target without shift instructions.
156. **A custom inserter must not leave a "bare branch" block with two or
     more predecessors** (found on the first build of E3.5: the assertion
     "Blocks must be added in order" of `SlotIndexes::insertMBBInMaps`,
     -O2 in the new PM only). The chain: Early Tail Duplication
     (`TailDuplicator::duplicateSimpleBB`) folds a block that consists of
     ONE unconditional branch into its predecessors (redirecting them to
     its successor) BEFORE phi-node-elimination; then PHIElimination has
     to split the critical edges (the arm value is live-out through the
     PHI of both predecessors) and calls `insertMBBInMaps` on the CACHED
     SlotIndexes (computed by `stack-coloring`); meanwhile
     `unreachable-mbb-elimination` called `RenumberBlocks()`: the removed
     block was the LAST numbered one -> no surviving number changed -> the
     `Renumbered` check (the fix of E2.7, upstream candidate No. 1) does
     not fire -> the analyses are preserved stale -> the number of the new
     block != `MBBRanges.size()`. In the legacy PM PHIElimination has no
     SlotIndexes (`getAnalysisIfAvailable` -> null) -- no assert. The
     SELECT_cg diamond is folded too, but its arm block has ONE
     predecessor and no edge split follows (lesson 111-120: the copy lands
     in the compare block). Fix in the target: the arm block with the
     explicit branch carries a COPY of its value into a fresh vreg (what
     PHIElimination would insert anyway) -- not a "simple BB", not
     completely duplicable (the predecessors have two successors) -> the
     block survives; the outcome block stays empty (it can fall through --
     ETM does not touch it). The residual common bug -- upstream candidate
     No. 6 (sec. 6); a release build would NOT assert but work with a
     stale block range.
157. **The opcode enum of TableGen is sorted by NAME, not by the order of
     the definitions**: `SELCCW*` = 471..482 landed between `JMP_cg` (437)
     and `SELECT_cg_*` (483+), shifting the latter by 12. Lesson 145 said
     "new pseudos are appended after the old ones" -- true only for names
     that sort after all the existing ones. The Bcc opcodes (355..397)
     sort before everything added so far -> stable; the MIR checks pin
     only them.
158. **A multi-result SDTypeProfile**: `SDTypeProfile<NumResults,
     NumOperands, [SDTCisVT<0, i16>, ...]>` -- the constraints are indexed
     results first, then operands (m + m + 1 + 2n entries for our nodes); a
     missing entry fails TableGen ("expected ']' at end of list value").
     The profiles and the 12 pseudos are GENERATED (`e35-mktd2.py`: the
     counts cannot be mistyped, the style of the file -- 79 columns). The
     Read tool renders the `>` of a `)]>;` sequence unreliably in .td
     files (it showed `)])];`) -- check bytes with python `ascii()` or
     `fixa-check.py`, never by eye; the `edit` tool then fails to find
     such lines -- patch with a script.
159. **The EXP blocks are generated and then cross-checked**: the chain of
     every function (compares, branches, calls in the order of the dump)
     is written by `e35-expblocks.py <add> <test> --regen` from the real
     -O0 dump after the last pass; `MIR-NOT`/`EXP-NOT` is a RANGE until
     the next label of the same prefix (lesson 146) -- every function
     with a compare needs its own block, or the NOT of the previous block
     covers it and fails. A compare folded into a BIT test is a compare
     too (`BIT_rr` is in the KIND list of the checker). The simulator
     spec of a function with mixed argument types: i32 -- a lo/hi pair,
     i64 -- a quad, i16 -- one word, all consecutive from 2(SP); an
     absolute operand with a relocation prints as `@#0` for EVERY field
     of the global (the relocation line after the instruction names the
     symbol) -- the listing parser maps `g`/`g+0x2` to artificial
     addresses; the iteration count of a loop test stays small (the
     simulator is slow: 0x7FFF iterations x 25 instructions x 3000 cases).
160. **The promotion of i8/i1 (the type legalizer, E3.6)**: `trunc i16 ->
     i8/i1` is the IDENTITY (the value is the word, the low byte/bit is
     significant, the upper bits are whatever they were); `zext` is "and x,
     255" / "and x, 1" (BIC_ir); `sext` is `sign_extend_inreg x, VT` -- a
     node with an i16 RESULT that reaches ISel and MUST have a pattern
     (`sext_inreg` in TableGen, the VT operand a bare `i8`/`i1` leaf); a
     truncstore STAYS a truncstore (the default of TruncStoreActions and
     LoadExtActions is Legal -- `memset(..., 0, ...)`); a plain `load i8`
     becomes an ANYEXT load (`load<..., anyext from i8>`, result i16). A
     SIGNED icmp sign-extends both operands (two sext_inreg); an unsigned
     or equality one adds "and x, 255" only when the operand is not known
     to fit (AssertSext/AssertZext arguments, sextload results).
161. **The anyext trap (why `shouldReduceLoadWidth` must keep the anyext
     narrowing of a word load forbidden)**: a stack-passed zeroext argument
     is read as a word and wears `AssertZext i8`; the generic code then
     compares FULL registers without masks. If the combiner narrowed that
     load to an anyext byte load, our MOVB would sign-extend bytes >= 0200
     (0x0080 -> 0xFF80) under the AssertZext -- `icmp eq i8` of a register
     argument and a stack argument would be silently wrong. Besides, the
     trunc of a promoted value is the identity, so the consumers see the
     whole word. Only the EXACT narrowings are safe: sextload (the
     extension is defined) and zextload (Expand adds "and 255").
162. **`load i1` = Promote (the MSP430/AVR canon) -- and the mask under
     AssertZext**: the op legalizer promotes the memory of an i1 to a byte
     (`extload i8` + `AssertZext i1`; sext -> `sign_extend_inreg (extload
     i8), i1`); the DAG combiner folds "zext (load i1)" into a zextload
     BEFORE the legalization without a legality check (`tryToFoldExtOfLoad`),
     and the Promote KEEPS the ZEXTLOAD type (`LegalizeDAG.cpp`: "NewExtType
     = ExtType == ISD::ZEXTLOAD ? ISD::ZEXTLOAD : ISD::EXTLOAD") -> with
     "ZEXTLOAD i8 = Expand" the generic code builds "and (extload i8), 255"
     UNDER the AssertZext, AFTER the last DAGCombine: "movb; bic #177400"
     where one movb would do (an i1 in memory is the byte 0/1: `store i1`
     is legalized into "truncstore i8 (and x, 1)"). AND: `AssertSext` /
     `AssertZext` / `AssertAlign` are TRANSPARENT for the DAG ISel --
     `SelectionDAGISel::SelectCodeCommon` replaces them with their operand
     BEFORE any pattern match (the ISEL trace shows no "Starting pattern
     match" for the node); a Pat rooted at an AssertZext is DEAD CODE (one
     was written, generated by all the nine generators, and proven dead:
     484 asm files identical with and without it; the `assertzext` PatFrag
     of LoongArch/Mips/AArch64 work only as INNER nodes of a pattern, with
     the VT read by `cast<VTSDNode>(N->getOperand(1))->getVT()` -- in this
     LLVM the TableGen profile `SDT_assert` has ONE operand). Such a late
     mask can only be removed by a pre-ISel hook
     (`SelectionDAGISel::PreprocessISelDAG`) or a Custom action -- an E4
     candidate, the user's decision.
163. **TableGen, once more (E3.6)**: two "(set $dst ...)" alternatives in
     the Pattern list of ONE instruction -- "cannot set 'dst' multiple
     times" -> one PatFrag (`ldi8sx` = sextload i8 OR anyext i8, the
     predicate on the LoadSDNode); a typed literal in the RESULT of a Pat is
     unified with the operand class and fails ("Type set is empty") -> an
     SDNodeXForm (`(inv16imm_XFORM (i32 1))` for the mask of BIC_ir); a Pat
     may use an instruction only AFTER its definition (`NEG_r` is defined
     in the one-operand block); the operator is `sext_inreg`, not
     `sign_extend_inreg`; MayLoad/MayStore are inferred through the
     PatFrag (the descriptor of MOVB_rm carries MayLoad).
164. **A TableGen/C++ draft is checked BEFORE the tree is touched**: the six
     edited files are applied to COPIES (`e36-apply.py --dir <copies>`),
     the nine generators of `build.ninja` run on the copies (`llvm-tblgen
     -gen-... -I <copy first>`, `e36-tdgen.py`), the generated matcher is
     read (SwitchOpcode / CheckPredicate / MorphNodeTo -- it showed both
     draft defects at once), and a syntax-only compile (/Zs) of all the TUs
     of the target from the copies with the build's DEFINES/FLAGS/INCLUDES
     and its PCH (`e36-syntax2.py --pch`) gives 0 errors / 0 warnings
     before any edit. The anchors are asserted to match exactly once; the
     file keeps ITS EOL (CRLF for PDP11ISelLowering.cpp); the script stays
     the source of truth (`e36-sync.py`: the tree = HEAD + the script).
165. **The opcode enum is sorted by NAME (lesson 157 again)**: `MOVB`,
     `MOVB_im/mr/rm/rr` = 442..446 sort BEFORE `MOV_im` (447..) -- every
     former opcode from MOV_im on shifted by 5; only the Bcc numbers
     (355..397) are pinned by the MIR tests.
166. **`allowsMisalignedMemoryAccesses`**: return true and set `*Fast =
     1` -- Fast must be non-zero for the overlapping word pairs of an odd
     tail (`SelectionDAG::getMemcpy`/`getMemSet`); the width of an inline
     copy/fill follows the alignment (`findOptimalMemOpLowering`: "the
     largest integer type whose alignment constraints are satisfied") --
     with the hook an align-1 memcpy/memset goes in WORDS plus a byte pair
     for the odd tail, not in byte pairs. Before the hook `load i16, align
     1` was an UNLISTED refusal (the expansion into bytes did not even
     select).
167. **`shouldReduceLoadWidth` in LLVM 23**: the hook is consulted by
     `isLegalNarrowLdSt` AFTER the types are legal (before the
     legalization the combiner narrows without a legality check -- lesson
     67); the ExtTy depends on the call site: NON_EXTLOAD for "trunc
     (load)", SEXTLOAD for `sext_inreg`/`sra`, ZEXTLOAD for `srl`/`and`
     /"trunc (srl (load), c)"; i1 is NOT a "round" type -- a load is never
     narrowed to i1; `InferPtrAlign` refines the alignment of a load in
     place (`getExtLoad` returns the same node).
168. **-O0 vs -O2 for a stack-passed argument of the ENTRY block**: at -O2
     `SelectionDAGISel::LowerArguments` turns it into a LOAD from
     `%fixed-stack.N` (so "sext (trunc (load i16))" is ONE movb); at -O0
     it is a CopyFromReg (no load node to narrow: "mov 4(SP),R0; movb
     R0,R0"). Read both levels before writing the expected shape into a
     comment.
169. **Constants of truncstores** are canonicalized zero-extended to the
     memory width: `store i8 200` -> `Constant:i16<200>`, `store i8 -1` ->
     0xFFFF (MOVB writes the low byte); the printer prints the unsigned
     OCTAL (#310, #377). For `lshr i8 %x, 5` the generic "and x, 255" is
     narrowed to the bits that matter: "bic #177437" (= and x, 0360).
170. **objdump** prints negative displacements as unsigned octal
     (177774(R1) = -2), an absolute operand with a relocation as `@#0`
     plus a relocation line (`R_PDP11_16 g8`, `arr8+0x2`), and the
     jsr target as a number; FileCheck collapses whitespace, so OBJ lines
     are "bytes   mnemonic"; the encodings are taken ONLY from the real
     objdump (MOVB = 11SSDD, MOV = 01SSDD: 00 12 vs 00 92).
171. **FileCheck (E3.6)**: (a) a `CHECK-NOT:` placed right after a
     function's `CHECK-LABEL:` is USELESS -- its region ends at the next
     directive's match, the "; %bb.0:" line, so the body is never checked
     (a broken such NOT did not fail lit); a whole-BLOCK negative needs a
     NOT-only prefix with the NOT BETWEEN two LABELs; a whole-FILE one
     needs `--implicit-check-not` in a run that also has a positive check
     (otherwise "no check strings found"); (b) FileCheck sees a directive
     ANYWHERE in a line -- a comment "; В MIR: ..." was taken for a MIR
     directive: never write "PREFIX:" in a comment; (c) in the MIR output
     the label line has no trailing colon (`name: trunc_w`); (d) OBJ
     blocks list the functions in ADDRESS order (FileCheck searches
     forward) and `OBJ-NEXT` counts a relocation line as a line; (e) an
     optional line: "CHECK-NOT: forbidden" then a plain "CHECK: next"
     (a NEXT with an alternation plus a later CHECK of the same text fails
     on the shorter form).
172. **Lesson 147 again -- the negative control of the DELIBERATE lines**
     (`e36-litfail.py`): break one deliberate line at a time, run lit, it
     must FAIL BY ITS OWN directive (compare the error's directive with
     the broken one), restore byte-identically; tolerant lines are run by
     FileCheck against synthetic inputs (both accepted forms and the
     wrong ones). It found: the useless NOTs, a mistyped MIR label (a
     trailing colon), and a tolerant line that rejected one of its forms.
173. **The simulator (E3.6)**: (a) functions WITHOUT arguments were run
     ZERO times -- the driver built only per-argument cases ("cases 0"
     lines, 14 functions: the global loads/stores); now one case each and
     "NO CASES" for a function in the listing is an ERROR; (b) a mismatch
     is a SPEC error OR an IR error: the draft's sum8 was a DO-WHILE loop
     returning the phi (the sum WITHOUT the last byte; one iteration for
     n <= 0) while its reference summed n bytes (2371 mismatches) -> the
     IR became a while-loop with a guard; the codegen was right; (c) byte
     memory: a word is two bytes at any address, MOVB extends the sign of
     the byte into the whole destination REGISTER and writes one byte to
     memory; a byte store is compared as a WHOLE block.
174. **The user's Debug build (clang64, -O0) fires a GENERIC LLVM
     assertion**: `DAGCombiner.cpp:21835 NewLoad.getNode() == N` in
     `visitLOAD` at -O2 for ANY i8 load whose IR alignment is 1 while the
     address is inferred as 2-aligned (the first field of an align-2
     struct global; a plain load, a sext- or a zext-load) -- the
     refinement `getExtLoad(..., align 2)` does not find the node in the
     CSE map and creates a duplicate; reproduced for x86_64 in the same
     build; NOT in the Release + assertions build (MSVC). Not this
     backend's (upstream candidate No. 7); lesson 150 (compile the new
     tests with the Debug llc BEFORE the stand) caught it; the test avoids
     the shape (`align 1` on the global). In kind the same
     build-sensitivity of a CSE lookup explains a ONE-OFF difference in
     the Release build (a probe once came out without a redundant mask;
     not reproducible in 20+ runs) -- pin only what is deterministic.
175. **Windows Storage Sense**: the scheduled task
     `\Microsoft\Windows\DiskCleanup\SilentCleanup` deletes under the
     user's TEMP (`R:\etc\temp\opencode` -- the working directory AND the
     control build) every file that has not been ACCESSED for 7 days: the
     generated headers and `lib\LLVMTableGen.lib` of the control build
     vanished (2124 steps to rebuild, 0 warnings), `e25fix-fndiff.py` is
     lost. Run `fbuild.cmd` once at the start of every session and check
     that the tools and the baselines exist; "touch" does not help (the
     rule is the access time).
176. **Tool discipline of the session**: `str.count(sub, start)` counts to
     the END of the string (not "the first occurrence") -- a wrong anchor
     check; every `edit` tool call needs its `path` key (five calls in a
     row failed without it); `findstr` quotes inside `cmd /c` break a
     pipeline and a python script may die on the closed stdout AFTER it
     has written some of its files -- drive a multi-step generation from
     ONE python driver (`e36-mktests.py`) with logs per step, never
     through PowerShell pipes.
177. **Features are NOT visible in the TargetLowering constructor** when
     the subtarget owns it BY VALUE and parses the feature string in its
     constructor body: every `hasXxx()` there returns the default, so a
     feature-dependent `setOperationAction` silently gets the default
     (E3.7: with +mul/+eis the MUL would have stayed a libcall forever).
     Fix (the Mips canon): `std::unique_ptr<const TargetLowering>`
     created in the constructor body AFTER `ParseSubtargetFeatures`.
     Found only by a build; the sketch's wording was silently false.
178. **A private build of the target from copies** (`e37-mkpriv.py`):
     cl.exe on the 24 TUs with the DEFINES/FLAGS/INCLUDES of
     build.ninja, lib.exe x 5, link.exe x 4 with the link lines of the
     build, the PDP11 libraries replaced; ~18 s; the whole step
     (the code, the tests, the simulator, the negative controls) is
     rehearsed BEFORE the tree is touched.
179. FileCheck: text outside `{{ }}` is LITERAL -- `R[024]` is not a
     character class, a NOT with it never fires. (Bit me again in the
     same step: `mov R[45], @R[45]` outside `{{}}` is literal text; the
     class must be `R{{[45]}}`.)
180. FileCheck: a NOT placed BEFORE a positive directive (a COUNT) is
     checked only AFTER that directive's match -- "LABEL, NOT, COUNT,
     LABEL" is as useless as "LABEL, NOT". NOT-only and COUNT-only
     prefixes between their own labels.
181. FileCheck: CHECK-COUNT-N means "AT LEAST N" -- the exact number is
     COUNT-N + NOT after it; in error messages a COUNT-1 is named "CNT:"
     and a COUNT-26 "CNT-COUNT:".
182. FileCheck: a NOT after the last generated chain of a function
     covers only the file tail; `--implicit-check-not` does not see a
     line that is itself the next positive match. Tail NOTs are
     controlled with synthetic inputs; the explicit NOTs of a NOT-only
     prefix are the reliable form.
183. **The EIS textual order is «mul src,R»** (MACRO-11 / GNU as; binutils
     PDP11_OPCODE_REG_OP_REV): the register operand goes SECOND and must
     be a BARE register -- E1 took «mul R,src» and did not check, so the
     standard text `mul #3,r1` assembled silently into `mul PC,R1`.
     jsr/xor stay «jsr R,dst». The MCInst layout did not change.
184. objdump/llvm-mc need `--mattr=+eis` / `--mcpu=vm1g` for the gated
     instructions (otherwise `<unknown>` and a desynchronized extra
     word); the e_flags: +eis -> 0x9, vm1g -> 0x1C.
185. The opcode enum is name-sorted: MUL=454, MUL_ir=455, MUL_rr=456;
     everything after shifts by +3 (BRCC_r=399). The Bcc codes (354..397)
     do not move -- they are the only numbers pinned in MIR checks.
186. DAGCombiner::visitMUL folds WITHOUT a legality check: `x*2^k` ->
     shl (a libcall until E3.10 -- NOT a MUL), x*0/1/-1, the constant to
     the right; `(2^k +- 1)` only with decomposeMulByConstant (false
     here). expandMUL_LOHI needs a Legal/Custom MULHS/MULHU/SMUL_LOHI/
     UMUL_LOHI -> mul i32/i64 stay libcalls with +mul.
187. **The tied pair with different classes** (def GR16Odd, use
     GR16Alloc): the matcher does NOT insert a copy (InstrEmitter
     constrains within MinRCSize=4 > |GR16Odd|=3) -- the ISel output has
     different vregs; TwoAddressInstructionPass prepends the COPY; the
     coalescer joins it through getCommonSubClass; isCommutable lets the
     two-address pass swap the operands (mul_comm).
188. The simulator: an i32 FIRST argument goes to the stack ENTIRELY
     (not R0+stack); the wide libcalls (__mulsi3/__muldi3) read all
     their words from the stack; a loop with a post-condition runs once
     for n <= 0 (check the reference, not the intuition).
189. The test generator: update_llc_test_checks.py reorders RUN lines
     (the diff line goes back before the first -stop-after); a MIR-line
     generator must skip liveins:/successors:/«...»; an explanatory
     comment must not contain "PREFIX:".
190. The objdump listing names the object file in a header line -- strip
     it before comparing two listings; the replay stand's files are CRLF.
191. **A check that cannot fail**: the "PASS name lists" comparison of
     the regression always said "base=0 now=0 differences=0" -- the lit
     logs were taken with -sv, and in this lit version -s is
     --succinct: NO per-test lines for passing tests. Take the log with
     -v (e37-regv.ps1), keep a named base (e37v-base.log), and PROVE
     the comparison fails on a synthetic base (3 removed + 2 foreign +
     1 unsupported removed -> exactly 3+2+1 differences, rc 1).
192. e37-sync.py: a tree file is overwritten only in a state the script
     knows (HEAD / its own previous output / the new output); run `--go`
     right after the first `e37-apply.py --go` so that apply-head\ records
     the applied state. `git show HEAD:<path>` gives LF
     (core.autocrlf=true): convert to the EOL of the working copy before
     comparing (two files are CRLF in the working copy).
193. **The incremental build of the R: control build is UNRELIABLE after
     a header or .inc change**: its ninja deps log holds #deps 0 for many
     TUs (PDP11ISelDAGToDAG, PDP11TargetMachine, PDP11AsmPrinter,
     PDP11FrameLowering, ...) and partial lists (4-18 of hundreds) for
     the rest -- the MSVC /showIncludes chain records almost nothing, so
     a changed header does NOT rebuild the TUs that include it. E3.7
     linked the NEW libraries against the STALE matcher object: every
     select failed ("Cannot select: PDP11ISD::RET_GLUE") while the
     generated tables were correct. RULE: after ANY target header or
     generated .inc change, delete `lib\Target\PDP11\**\*.obj` in the
     build dir and rebuild (38 steps, ~2 min). The USER's Debug build
     (msys2 clang64, gccdepfile) is healthy: ~1000 deps per TU -- an
     incremental `e32-user-build.cmd` is enough there. The first probe
     matrix after a build IS the detector: "Cannot select" on every
     function = a stale link, not a codegen bug.
194. **Session discipline, E3.7 edition**: (a) a regeneration into a dir
     that already holds the tests must ALSO start from the drafts -- a
     "copy only if absent" guard fed the DECORATED files to the
     generator (the utc tool saw the NOW/CNT/diff RUN lines and polluted
     the file, RUN=34 instead of 23); (b) e37-sim.py shares its temp
     object names (`e37-sim-O0/-O2.o`) -- run the three test files
     SEQUENTIALLY, a parallel start collides; (c) the replay stand's
     PHASE2 compiles every test with the DEFAULT CPU (no +eis) -- the
     mul tests legitimately contain `jsr PC, __mulhi3` there; (d) a
     scheduler-order region in a fully-generated test must be relaxed
     like call.ll's farloop (two loads + a store before `jsr PC,
     __mulhi3` differ between Debug/clang64 and Release/MSVC: the same
     set of lines, both correct -- the simulator on each build's own
     objects proves it; the relaxed lines get their own negative-control
     cases).
195. **The Read tool is not byte-exact** (E3.8's preparation found it
     twice more): it dropped a fragment of a long Cyrillic comment line and
     showed wrapped ASCII lines with a DIFFERENT break point than the file
     (the state doc's sec. 1 edit failed on that). Take every anchor with
     python repr() (e38-dump.py <file> <lines>); the patcher prints the real
     lines when an anchor fails.
196. **A node with an illegal type cannot exist in the SelectionDAG before
     selection**: LegalizeOp asserts legal value and operand types (in the
     !NDEBUG build), so a Custom lowering cannot leave an i32 node. A
     register pair is built in the DAG-to-DAG SELECTOR as machine nodes of
     a LEGAL value type (the RISCV GPRPair canon): REG_SEQUENCE /
     EXTRACT_SUBREG, the words read by subregister indices; the target node
     itself carries two LEGAL i16 results (lo/hi).
197. **The REG_SEQUENCE machine node: operand 0 is the DESTINATION REGISTER
     CLASS INDEX constant** (InstrEmitter reads getConstantOperandVal(0)),
     then the pairs value/subreg-index. An ISD::UNDEF operand of a
     hand-built machine node is NEVER selected ("This target-independent
     node should have been selected!") and breaks the scheduler's SUnit
     maps: the unread lane is an IMPLICIT_DEF MACHINE node.
198. **On a target without a scheduling model the ILP SDag scheduler runs at
     -O1+ and reads the VALUE TYPE of every used def**
     (getRepRegClassFor -> getRepRegClass): an illegal VT (i32 on this
     target) dereferences a null class, MVT::Untyped (the AArch64 XSeqPair
     canon) is null too. A LEGAL VT (i16 for the pair nodes) is a
     scheduler-only annotation: the vreg class comes from the instruction
     descriptor / the REG_SEQUENCE operand 0.
199. **A value created by the selector as an ISD node is selected only if
     the selection loop reaches it; an unused one is never selected.**
     Create machine nodes, and only for the USED values (the result words
     of the pair are EXTRACT_SUBREG machine nodes built for the used
     results only).
200. **A physical register operand never carries a subregister index**
     (the MachineVerifier rejects it after RA); the register allocator
     needs EXACTLY ONE instruction per spill/reload (the InlineSpiller
     adds one instruction to its live intervals -- two MOVs straight from
     storeRegToStackSlot corrupt the intervals at -O2: ONE pseudo per
     access, the RISCV canon); ExpandPostRAPseudos asks ONLY about isPseudo
     instructions, runs AFTER PEI (the FrameIndex is already eliminated)
     and does NOT erase the expanded one -- the target erases it.
201. **The ISD mulh nodes (MULHS/MULHU/SMUL_LOHI/UMUL_LOHI) are created by
     generic code ONLY behind isOperationLegalOrCustom gates**
     (BuildSDIV/BuildUDIV: the division by a constant as mulh + shift
     chains; expandMUL: the schoolbook mul i32/i64; expandMULO). Custom
     actions would open them ALL -- a REGRESSION while shifts are
     libcalls; a TARGET DAGCombine intercepts the shapes before
     legalization and gets the instruction without opening anything.
202. **i64 of a 32-bit product: the upper words are the SIGN EXTENSION of
     the product (SRA hi,15 / zeros), NOT a copy of the word hi.** The
     simulator caught the bug in the rehearsal (4 * 32767 = 0x0001FFFC
     gave the words 0x0001, 0x0001); the fix went into the spec before
     the tree was touched, and every earlier result was re-run.
203. **«trunc (mul (sext a), (sext b))»: DAGCombiner replaces the sexts by
     any_extend when only the low bits are demanded** (SimplifyDemandedBits)
     -- a target recognizer of the wide mul must accept ANY_EXTEND as the
     signed word (the high word is dead), or the shape stays a __mulsi3
     call. The same step: sext (load i16) folds into a sextload, mulhs
     x,2^k into a shift.
204. **llvm.mulhs/llvm.mulhu DO NOT EXIST as IR intrinsics** (no
     int_mulhs in Intrinsics.td): a `declare i16 @llvm.mulhs.i16` is a
     plain CALL of an external symbol. The IR entry points of the high
     half are the shift of the product and llvm.{s,u}mul.with.overflow.
205. **FileCheck: CHECK-COUNT-N is "at least N" and its matches are NOT
     bounded by the function** (COUNT-4 passed over 3 muls of one function
     plus the next one's) -- no COUNT prefix; a backslash OUTSIDE {{ }} is
     not a regex escape («{{.*}}\+mul» never matched "--mul" -- put the
     plus into the regex); a comment «; PREFIX: ...» IS a directive (a
     decorator must reject a Cyrillic text after a prefix colon).
206. **The simulator layers keep THEIR OWN default tool directory** (the
     e37 layer defaults to the E3.7 private build): a run with the
     WRONG llc "passes" with 0 mismatches on the libcall code. Name the
     tools explicitly for the step (--ctl / --bin), and read the log's
     compiled-function counts, not only the mismatch count.
207. **LLVM 23 API: RegState is a scoped enum (MachineInstrBuilder::addReg
     takes RegState::Define etc.)**; ReplaceUses is a member of
     SelectionDAGISel (not of SelectionDAG); APInt has no truncOrSelf
     (trunc); getConstant takes the APInt (a negative getSExtValue() in an
     int64_t picks the `unsigned` overload and asserts); setMIFlag takes
     the MIFlag enum (MachineInstr::setFlags copies the bits).
208. **A simulator spec bug looks like a codegen bug**: s16() of the e36
     base takes a RAW 16-bit word (s16(-300) is wrong), and the globals of
     the step's tests must be set in the layer (@g = 7 here, 1234 at
     E3.7). Check the reference before the code: both "mismatches" of the
     first run were spec errors, the third was real.
209. **The replay stand compiles every CodeGen test with the DEFAULT CPU
     only**: the identity of the old tests under their own +eis/-mcpu RUN
     lines needs a separate tool (e38-oldcmp.py) -- and THAT tool skips
     the -stop-after (MIR) RUN lines: the FULL lit run is the only
     complete check of a test suite (see item 214).
210. **A derivation script (a tool derived from the previous step's one by
     replacements) must be re-runnable and deterministic**: the re-run must
     reproduce the tools byte-identically. A blind replacement can hit the
     OLD anchor of the derivation itself; a removed line can leave the
     next one dangling (both found by the re-run check of e38-mkreg.py).
211. **The numbers of a plan are verified against the tools and the logs,
     not from memory**: three stale numbers of the first draft (27 -> 28
     changed probes, 228 -> 224 files, 5 -> 7 RUN lines) were caught by a
     deliberate verification pass after the plan was written. The
     implementation found two more (the sweep's "failures=0" and the
     PHASE2 "both refuse 4" -- mul-overflow.ll is +eis-only).
212. **A one-line change to a spec invalidates every earlier result:
     re-run the whole chain** (the BEFORE and AFTER matrices, the tests,
     litfail, the sweep, the simulator) -- the i64 sign-extension fix of
     the rehearsal was followed by exactly that.
213. **The opcode enum of LLVM 23 TableGen sorts ALL isPseudo instructions
     BEFORE the non-pseudo ones** (CodeGenTarget.cpp: the sort key is the
     tuple (!isPseudo, name)): ONE new pseudo shifts EVERY non-pseudo
     opcode, while a new non-pseudo shifts only the names after it --
     E3.7's MUL/MUL_ir/MUL_rr (454..456) did not touch the Bcc codes,
     E3.8's two spill/reload pseudos moved them all +2 (354..397 ->
     356..399). The Bcc_cg opcodes are pinned as NUMBERS in the MIR lines
     of the old tests ($cc = the opcode from EmitCMP) -- renumber them
     when instructions are added (e38-renum.py: one regex pass,
     per-file count anchors); and verify a generated enum by DIFFING it,
     never by pattern-matching the previous step's experience (the
     plan's F25 "the Bcc codes are unchanged" was exactly that mistake).
214. **A comparison tool must SAY what it skips**: e38-oldcmp.py skips the
     -stop-after (MIR) RUN lines and the `not` lines, so the rehearsal's
     claim "every old test is byte-identical in every variant of its own
     RUN lines" was over-broad -- the +2 opcode shift of E3.8 reached the
     control lit (V4) undetected by every specialized tool. The FULL lit
     run is the only complete check of the suite; every "X verified by
     tool Y" statement must name the tool's blind spots.
215. **A pseudo expanded AFTER RA whose expansion WRITES a register that a
     LATER instruction of the same expansion still READS needs an EARLY
     CLOBBER def (`Constraints = "@earlyclobber $dst"`)**: for the real
     instruction all reads precede all writes, so the RA may allocate an
     operand into the def register; here the expansion wrote the odd lane
     before the DIV read the divisor (the simulator found it: div_bz, the
     pair R0:R1, the divisor in R1). LLVM 23 TableGen has no `earlyclobber`
     dag keyword. And a scan rule: "the register divisor must not lie in
     the def pair" (the hazard scanner of e33-scan-hazard-all.ps1).
216. **RegState::Implicit on an EXPLICIT operand moves it behind the
     implicit operands**: PDP11MCInstLower addresses the source by the
     DESCRIPTOR's operand number (getNumExplicitOperands - 1) and took
     $psw. A tied use post-RA is a plain explicit operand
     (addReg(..., getUndefRegState(false))); the tie flags are set from
     the descriptor, not by the builder.
217. **Libcalls for PURE nodes hang off the ENTRY node (ExpandLibCall),
     not the current chain; the SDag scheduler orders them by data/chain
     deps only (no physical-register deps for cheap copies)**. With a
     dynamic alloca the call frame may be set up before the SP update and
     the call after it: the callee reads its stack arguments from the
     VLA. -O0 (SourceOrder) is right; the E3.8 simulator passed pair_vla
     by the scheduler's choice. A REAL MISCOMPILE at -O1+, pre-existing;
     owner: a dedicated small step (E3.9b, "the VLA and the call frames");
     the evidence: e39-probe-vla.ll (vla_call..vla_call4).
218. **The «(x % C) == 0» crash: prepareSREMEqFold builds a rotate BEFORE
     ops legalization, and ROTL/ROTR i16 have no lowering; SimplifySetCC
     asks isIntDivCheap with the TYPE OF THE SETCC RESULT (i1), not the
     operand type** -- a target lever on "x % C" shapes must answer for
     i1 (and then holds for every width: the i32/i64 «(x % C) == 0»
     chains lost 7/7/10 libcalls). isIntDivCheap also closes the generic
     «x % C -> x - (x/C)*C» -- with it the fold «x % -1 = 0» is lost and
     must be returned by a TARGET combine (PerformDAGCombine), whose case
     MUST end with `return SDValue();` -- «break;» falls into the
     SMULO/UMULO tail of this target's PerformDAGCombine and turned every
     remainder into a multiplication (152 failed runs in the rehearsal).
219. **llvm.sdivrem is NOT an IR intrinsic (the class of lesson 204)**:
     the ISD::SDIVREM node arises from DAGCombiner::useDivRem only; a
     test for "one DIV for quotient + remainder" uses plain sdiv + srem
     (+ a MIR block) -- and two identical machine pseudos are CSE'd by
     the DAG even at -O0 (the "both halves in one function" shape).
220. **FileCheck NOT-only prefixes: a function name ENDING with the
     excluded text plus a space (div_cdiv -> «.globl div_cdiv ;» =
     «cdiv ») satisfies a preceding «NOT: div{{ }}»** -- the function is
     named div_c100. MIR-LABEL blocks must follow the FUNCTION ORDER of
     the file (FileCheck matches sequentially); a NOT case must name the
     libcall that is REALLY emitted (the udiv strength reduction emits
     __udivhi3, not __divhi3).
221. **The basic DAGCombiner folds of the division (x/1, x/x, x/-1,
     x/MIN, known-non-negative -> udiv) and useDivRem run at -O0 too**:
     "at -O0 there is no combiner" is false for these shapes. The
     simulator's reference must mask negative constants before s16()
     (lesson 208 again) and its generators must never produce a zero
     divisor (the argument types "16nz"/"8nz"/"8snz"; the driver's base
     case asks 0 for every argument: map a divisor 0 to 1).
222. **DIV on the PDP-11 (SIMH, the J11/11-70 model): V is set only for a
     zero divisor, -2^31/-1 and a quotient outside 16 bits -- there is NO
     conservative check of the high word**; «mov a,Rodd; sxt Reven; div
     b,Reven» is valid for every divisor but 0 and INT16_MIN/-1 (both UB
     in LLVM). A zero divisor = Unsupported in the simulator, not a
     mismatch; the flags after DIV are "unknown" (a branch reading them is
     Unsupported -- the contract "CodeGen never reads the flags of DIV"
     is checked, not assumed).
223. **The rehearsal of a step must run the WHOLE suite on a COPY with
     the renumbered pins (e39-runall.py: every RUN line of every test,
     the MIR lines included)** -- oldcmp skips the -stop-after lines
     (lesson 214); the un-renumbered copy is the negative control
     (exactly the pinned tests fail). A per-test %t is needed even in a
     private runner: split-file makes a directory, llc -o %t a file
     (the shared %t of the first runner version made the control counts
     32/12 instead of 35/9).
224. **The «rehearsal lit» tool needs the test suite's own conventions
     (substitutions, per-test temp names, tools by name); llvm-lit cannot
     run a directory outside the tree (no lit.cfg.py)** -- a private
     runner reproducing the RUN lines is the practical equivalent. Its
     directory argument comes FIRST («e39-runall.py <dir> --ctl»).
225. **PerformDAGCombine of this target = a switch + the SMULO/UMULO
     tail: a new case that does not fold must «return SDValue();», not
     «break;»** -- «break» hands the node to the tail (the SREM case
     became a multiplication). The whole-suite rehearsal on a COPY plus
     oldcmp caught it in one run: 152 failed runs, 3 old tests changed.
     A combine added to a target is tested not only by its own probe
     (r_cm1: «mov #0, R0») but by EVERYTHING that used to work.
226. **A tool whose «old» side is the control build is valid only BEFORE
     that build is rebuilt with the new code**: preserve the old tools
     (e39\ctl38\bin) and give the tool an --old (e39-oldcmp.py) --
     otherwise the post-build comparison is the new code against itself
     (a vacuous IDENTICAL). Read the defaults of every comparison tool
     before writing its line into a recipe.
227. **A new test that deliberately includes a shape crashing the OLD
     code fails in EVERY RUN line of its file on the old build
     («FileCheck error: '<stdin>' is empty» = llc aborted)**: the correct
     signature of the negative control, not a test defect -- but such a
     file cannot run on the old build at all.
228. **A NEW test can re-trigger a KNOWN upstream candidate of the
     user's build: when writing test IR with explicit alignments,
     re-read the recorded candidates first (STATE sec. 3.18/4.5)**. The
     E3.9 draft gave `align 1` to the loads from globals; at -O2 the
     DAGCombiner refines that alignment and hits the E3.6-era CSE
     assert `NewLoad.getNode() == N` (DAGCombiner.cpp:21835, upstream
     candidate No. 7: the refinement does not find the node in the CSE
     map and creates a duplicate load; reproduces for x86_64 in the same
     Debug build, NOT in the Release+asserts one) -- the very shape
     `byte-ops.ll` had carefully avoided. The remedy is the same
     avoidance: an explicit NATURAL alignment on loads/stores from
     INFERABLE pointers (globals); loads via unknown pointer arguments
     keep align 1 (nothing can be inferred, no refinement runs). Lesson
     150's rule (compile every new test with the user's Debug llc + the
     verifier BEFORE the stand) is what catches this class; the control
     build alone cannot see it.
229. **SelectionDAG::Legalize() visits ALL nodes in the REVERSE order of
     their creation (users before operands), ONE node per LegalizeOp
     call, without recursing into the operands** (LegalizeDAG.cpp:
     `SelectionDAG::Legalize`). The model of the first E3.9b design --
     "the chain tree is legalized first, in chain order" -- was wrong.
     For a Custom node LowerOperation runs BEFORE the operands of its
     result are legalized: the SP write of a dynamic alloca is already
     built when the libcall feeding its size is created. Any ordering
     between the lowerings of two nodes must be derived from THIS
     traversal: a node is lowered before everything created earlier.
230. **Libcalls of pure nodes are chained from the ENTRY node
     (TargetLowering::makeLibCall; LegalizeDAG's ExpandLibCall says so
     in a comment), and the SD schedulers IGNORE physical-register
     dependencies (ScheduleDAGSDNodes.cpp: `if (Cost >= 0 &&
     !StressSched) PhysReg = MCRegister();`)**: two parallel chains may
     interleave at ISel (-O1+ ILP; the -O0 source order happens to be
     right). At the MIR level nothing creates and nothing repairs it:
     the brackets (ADJCALLSTACKDOWN/UP: Uses/Defs of SP) and MOV_rsp
     give RAW/WAR/WAW edges on SP, so the machine schedulers PRESERVE
     the input order of the SP accesses w.r.t. the brackets -- a
     correct ISel order is enough, a wrong one is final. Hence the MSP430
     canon (no dynamic allocas) and X86 (a zero-size CALLSEQ wrapper
     around the alloca; no stack arguments of libcalls on x86-64) never
     saw the class; on PDP11 every 2-argument libcall has one.
231. **A cycle in the SelectionDAG is reported by llc as «Overran sorted
     position» + «Detected cycle in SelectionDAG» (an abort, in every
     build)**: the first E3.9b design (the libcall chained after the
     last lowered SP access) made one for «the size of the alloca is
     itself a libcall». An edge "L after X" needs an EXACT «does X
     depend on L's node» test: the node is known inside the target's
     LowerOperation (a scope storing it in MachineFunctionInfo); for the
     libcalls the generic code builds (the LibCall action: SDIV/SREM/MUL
     i16) it is identified in the closure of X by the IR order of the
     SDLoc plus the libcall name (the sdiv and the srem of one sdivrem
     share the IR order). The X86 wrapper is NOT a guarantee: its nodes
     are separate SUnits on a chain that stays parallel.
232. **The working ordering rule (E3.9b): of the two lowerings -- an SP
     access of the body and a libcall of a pure node -- the one done
     SECOND is chained after the first, in the direction consistent
     with the data.** Two traps: (a) the «mirror» (an SP access after
     the already built libcalls) must skip the libcalls that already
     stand after a LATER SP access (all of them are IR-later; the IR
     chain would close «early SP -> libcall -> late SP -> early SP");
     (b) «after the last lowered SP access» is not enough: the last
     lowered is the IR-EARLIEST one; the anchor is the IR-LATEST
     lowered SP access that precedes (in IR) the earliest SP access FED
     by the node. Probes with one shape per case (e39b\probe5.ll, 24
     functions) + the scanner are what prove the rule, not the reasoning.
233. **A post-ISel MIR fixup cannot be complete**: the shape «alloca a;
     alloca b; q = (ptrtoint b) / x» needs the call frame after BOTH SP
     writes, but the frame's argument store needs b's pointer computed
     after the write of a -- nothing local in MIR repairs it; the order
     belongs to the DAG.
234. **A zero-size VLA (an alloca with the count 0) gets the address
     SP = the BOTTOM WORD OF THE FRAME: a store into it is UB in the IR
     itself.** The first draft of vla-call.ll stored one word into a
     VLA of a possibly zero size (the simulator's type «n» includes
     0): 293 «mismatches» on the FIXED tools, all with n = 0 (a spilled
     word overwritten; «pc outside the function»). A test with stores
     into a VLA keeps its size nonzero («n | 1», a product of odd
     numbers); and the FIRST mismatch's arguments are to be looked at
     before blaming codegen.
235. **`git checkout -- <file>` makes the working copy CRLF
     (core.autocrlf=true)**: the E3.9b patcher, re-run from a "clean"
     base, saw CRLF in the files that are LF in the working tree
     (PDP11ISelLowering.cpp alone is CRLF there). Restore the EOL style
     first (e39b-eolfix.py: LF for the three, CRLF for the one);
     `git diff --quiet` = 0 is the truth about the content, `git status`
     may keep a phantom « M» (the stat cache) afterwards. Lesson 193's
     .obj deletion is still due after a header change.
236. **FileCheck: a pattern WITHOUT `{{ }}` and `[[ ]]` is a FIXED
     string** -- «mov R5, -(SP)» and «mov #1, @R1» check the
     parentheses and the immediate literally; with a capture the rest
     is regex-escaped (a litfail case that breaks the immediate proves
     it). The MIR blocks of the tests start at the FIRST INSTRUCTION
     (no «bb.N», no «liveins», no -EMPTY lines -- the canon of
     frame-value.ll); a capture is written once (`[[V0:%0]]`) and used
     as `[[V0]]`.
237. **The %t files of one run must not serve the next one -- in BOTH
     places**: (a) a litfail case (the «listing line» case: a broken
     `%t.dis` name) stayed green because the previous case's diff had
     left its own `%t.dis` in the work dir (e39b-litfail.py:
     clean_tmp()); (b) lit itself does NOT clean its
     `Output\<test>.tmp*` between runs -- in the tree mode the same
     case stayed green on the stale `.dis` of the last successful lit
     run (e39b-litfail.py: clean_lit_tmp() before every lit run). A
     negative control that can pass on a leftover file is no control.
238. **The regression of a fix can change an OLD test legitimately:
     read old vs new before touching its CHECK lines.** select-call.ll
     sel_vla (a VLA + llvm.stacksave): at -O0 the copy of SP for
     stacksave moved after the frame of the size libcall (the saved
     value is the same; -O2 byte-identical); the CHECK lines were
     updated and the updated test was proved red on the E3.9 tools.
     The asm comparison of the whole suite against the previous replay
     (e39-asmcmp.py --old <dir>) names every such function -- run it
     BEFORE lit, it is the cheapest old-vs-new audit of a fix.
239. **The classic DAG-isel pattern `(i16 imm:$amt)` matches ISD::Constant
     ONLY.** A `TargetConstantSDNode` operand makes the node unselectable
     ("LLVM ERROR: Cannot select"): the generated matcher checks
     `OPC_CheckOpcode, ISD::Constant` and converts at emit time
     (`OPC_EmitConvertToTarget`). For a pseudo's immediate operand use
     `DAG.getConstant` and let the selector convert it -- the convention
     of MUL_ir/DIV_ir; `getTargetConstant` is for operands consumed by
     custom C++ selection or matched by `timm`. Found by the first E3.10
     build: the whole shift table was unselectable until the two call
     sites switched to getConstant (the private TableGen run of the
     preparation could not see it -- it checks that the matcher is
     GENERATED, not what it matches).
240. **A classification split across two places must carry the same
     parameters.** `getShiftSeqKind(N)` without the EIS flag sent the
     amounts 9..11 down the swab path even with +eis, while the agreed
     table (PDP11.md sec. 8.1) makes the EIS ash class 4..7 AND 9..14:
     the DAG lowering decides "libcall or node", the expansion decides
     "ash or swab" -- both must see the same feature. Caught by the probe
     matrix (shl_c9 at +eis produced swab;clrb instead of ash): compare
     the cells of the matrix against the reference table, not only
     against "it compiles".
241. **The BEFORE-scanner's regex `__ash[lr]hi3` does NOT match
     `__lshrhi3`.** The three shift libcalls need a full alternation: a
     function whose ONLY shift libcall was `__lshrhi3` (i8.ll lshr8c, 8
     variants) was silently absent from the "may change" list of the
     rehearsal and surfaced as a false regression. Test the scanner
     itself on a known positive of EVERY class before trusting its list.
242. **Read the RUN line that BUILDS the section before editing any of
     its check blocks.** The OBJ section of select-call.ll is built from
     the -O2 object (its `llc -filetype=obj` RUN carries -O2), while
     cmp-branch/mul-* build it at -O0: a chunk edited from the wrong
     dump either does not match the real bytes or pins stale ones. The
     same for the opt level of the double syntax check (lesson 125).
243. **A scanner rule for an operand-less instruction must not require a
     trailing space.** `clc` ends the line, so the producer pattern
     `'^\s*(clc|ror) '` never matched it (the rule was written in the
     preparation, when no `clc` existed in any dump) -- 162 false
     hazards on the first E3.10 scan. Separate the patterns:
     `'^\s*clc\s*$'` or `'^\s*ror '` (a register follows). A rule that
     was never exercised on real output is a hypothesis, not a check.
244. **FileCheck treats ANY comment text `PREFIX: ...` as a directive of
     that prefix.** The header comment "EIS: ASH 072RSS" of the new
     shift-const-eis.ll became a check at line 2 and failed the whole
     run. Before committing a test, scan its comments for every
     prefix-colon occurrence of the prefixes its RUN lines use.
245. **The MIR blocks of multi-block functions: the dump's block headers
     (bb.N, successors:, liveins:) stand between the instructions, so a
     plain -NEXT chain across a block boundary cannot match.**
     Regenerate with the plain prefix after every boundary; mask `%bb.N`
     as `%bb.{{[0-9]+}}` and capture vregs as `[[Vn:%[0-9]+]]` (the
     convention of the mul-* files -- robust across builds). A
     regeneration that keeps the headers breaks with "MIR-NEXT: is not
     on the line after the previous match". The MIR label of the old
     tests has no trailing colon (`; MIR-LABEL: name: fn`), unlike the
     asm labels.
246. **THE PER-USE CopyFromReg INSTABILITY (found by the user-build
     stand of E3.10).** `SelectionDAGBuilder::getValue` for a value that
     lives in a vreg (a loop phi, or an argument used in another block)
     does NOT cache the CopyFromReg in the NodeMap -- every read creates
     its own node; the folds comparing NODE IDENTITY ("fshl(x,x,c) ->
     rotl": `N0 == N1`; `MatchRotate`: `LHSShiftArg == RHSShiftArg`)
     then do not fire, and whether the identical copies collapse into
     one node depends on the BUILD: the MSVC control folds them (rotl
     -> (asl; adc)), the clang64 Debug keeps both (the generic
     decomposition or(shl,srl); both correct -- the simulator confirms
     both). A test must not pin such a shape: have the rotated value
     COMPUTED in the same block (in-block values are NodeMap-cached as
     one node); rotate.ll rot_loop rotates `%t = add i16 %i, %x` for
     exactly this reason. The minimal reproducers: `e310\_mini\`.
247. **A SPEC is trusted only after it has been executed end-to-end.**
     The E3.10 simulator SPEC had four reference bugs that the
     preparation never caught (its runs crashed at the rotation
     functions before reaching them): the references lacked the leading
     `ms` argument (the convention is `ref(ms, *args)`); the IR loops
     are do-while (`max(1, n)` iterations, not `n`); a copy-paste gave
     srl_live the reference of srl_live13 (`x >> 13` instead of
     `x >> 8`); an intermediate add was not masked to 16 bits. The
     compiler was RIGHT every time (the true IR answer vs the buggy
     reference): a mismatch report is read from the IR side before the
     code is touched.
248. **PowerShell variables are case-insensitive: `$T` and `$t` are the
     same variable.** A path built as `"$T\$t.ll"` became
     "name\name.ll" and the tool silently got a nonexistent input; give
     distinct things distinct names ($dir/$name).
249. **A litfail case must remain self-consistent after the break.** A
     DIFF-case selector must match the BROKEN line's text (renaming
     %t.vm1g.s -> %t.vm1g2.s makes a selector looking for "vm1g.s"
     miss the renamed line -- select on "vm1g"); a prefix selector
     needs a boundary (EIS must not select EIS0:
     `--check-prefix=EIS(?![A-Za-z0-9])`). A case that selects ZERO
     or the WRONG RUN lines is not a control.
250. **A hand-curated block that pins a sequence of calls must also pin
     the ABSENCE of the removed call.** libcalls.ll fargs after E3.10
     drops `__ashrhi3` from its jsr sequence; without a CHECK-NOT the
     old dump (which still contains the jsr) satisfies the weakened
     checks and the test is not red on the old tools. The NOT goes
     between the two surviving checks whose span covers the removed
     call's old position (and right after the label for the -O2 order).
251. **Pinned absolute addresses in OBJ chunks move when an EARLIER
     function changes size.** cmp-branch.ll: sel_load (not pinned in
     OBJ) shrank by 16 bytes -- the chunks of sel_bits/sel_imm, two
     functions later, pin their branch targets as raw octal addresses
     ("bne 1350 <sel_bits+0x30>") and went stale. A change to one
     function obliges a run of every OBJ/MIR RUN line of its FILE, and
     the rehearsal's function list must be read as "whose code
     changes", not "which checks change".
252. **A source comment must not point at a tool that exists only in
     the session directory.** Two E3.10 comments referred to
     "e310-sim.py" (the reference table of the sequences): a reader of
     the LLVM tree has no such file, and no other source of the target
     does this -- say WHAT was verified in generic words ("each sequence
     was verified by execution on a simulator before it was included in
     the compiler") and keep the tool names in the state documents.
     Found by the final review: a grep of the target for
     `e3[0-9]+-[a-z]+\.(py|ps1)` must return nothing. Such a fix goes
     into the tree AND into the patcher (otherwise the sync check
     reports a difference) and is followed by a full re-verification
     cycle -- comment-only changes still rebuild both builds and re-run
     the battery, so that every recorded number refers to the final
     tree. The same review: the hand-written header of a new test is
     not covered by the generator's style gate -- its prose lines and
     section separators must be <= 80 columns as in the old tests
     (78-80); check them before the first lit run.
253. **The E3.10 miscompile: the amount of a rotation is modulo the width.
     Never an unmasked variable shift inside a rotation expansion.** Found
     at the E3.11 preparation by running the simulator SPEC of the NEW
     tests on the OLD tools with the widened amount pool ("r": any 16-bit
     value): llvm.fshl/fshr.i16(x, x, n) with n >= 16 gave 0 (rotl(1, 17)
     -> 0, expected 2). The law: LangRef -- "the shift argument is treated
     as an unsigned amount modulo the element size"; DAGCombiner folds
     "fshl x, x, n -> rotl x, n" and "rot x, c -> rot x, c % 16" WITHOUT a
     mask. The E3.10 expandRotate built "or (shl x, n), (srl x, 16-n)" --
     both shifts are poison for n >= 16 (the libcalls return 0); the
     amounts 0..15 were right, n = 16 right by accident (16 - 16 = 0), so
     the E3.10 SPEC with its pool 0..8 saw nothing. Two rules: (1) the
     SPEC of the step is run on the old tools not only to prove the
     references but with the FULL argument domain of the new tests; (2) a
     "Cannot select" crash turned into a value (E3.10) must be re-checked
     over the whole domain, not only where the crash used to be. The
     verification of the fix: the same probe on the preserved old tools
     (1413 + 1430 mismatches of 2026) and on the new ones (0).
254. **A terminator that DEFINES a loop-carried value cannot be looped
     back through the generic passes at -O0.** The preparation planned
     SOB_cg emitted by the custom inserter with the counter as a PHI
     ("c = PHI [cnt, head], [c2, loop]; c2 = SOB_cg c"). Reading the
     generic code BEFORE the first edit: PHIElimination inserts the PHI
     copy BEFORE the first terminator of the predecessor
     (`findPHICopyInsertPoint` = `getFirstTerminator`, PHIEliminationUtils
     .cpp:52) -> the copy "c = c2" lands before the SOB -- a use before
     its def (at -O0, without the coalescer, it stays; the fast allocator
     reloads garbage). `TII->isUnspillableTerminator` (the ARM
     t2LoopEndDec trick) only RENAMES the def; the fast allocator then
     stores a def AFTER the defining instruction (RegAllocFast.cpp:1124)
     -- for a branch that is the fallthrough path only; the slot is never
     updated on the back edge: an infinite loop. ARM forms such loops only
     at -O1+ (ARMTargetMachine.cpp:422: `getOptLevel() != None`). The
     "dec; bne" pair alone is no better (see 255). THE FIX: the back edge
     is "dec Rc; tst Rc; bne L" (DEC_r + the fused pseudo-terminator
     BRCC_r) at every opt level, and the SOB command is formed after
     regalloc by an own pass (PDP11FormSOB). The MIR experiment of the
     preparation used DEC + BNE as a stand-in -- "the experiment's shape
     must be the EXACT shape of the plan": a stand-in that is not a
     terminator hides exactly the terminator-specific behaviour.
255. **At -O0 the PHI copies land between DEC and BNE, and MOV sets N/Z.**
     The -O0 output of the "dec; bne" experiment was correct only by the
     coincidence of the copy order (the counter's copy happened to be the
     last one before the branch, and it moved the counter itself). Any
     loop whose latch reads flags after a DEC needs the compare fused
     into the branch (the E2.5 rule again): BRCC_r "tst; bne" restores
     the flags after any copies. A hazard scanner rule for the UNFUSED
     form ("dec Rc; ...; tst Rc; bne L") is needed in addition to the
     fused SOB rule -- and its own negative control (5 deliberate breaks
     x 6 variants).
256. **BuildMI of REG_SEQUENCE / EXTRACT_SUBREG: addReg(reg) + addImm
     (subreg index); never a subreg on the register operand.** (a) A
     subreg on the register operand of a REG_SEQUENCE ("addReg(r, 0,
     sub_hi)") makes the PeepholeOptimizer's RegSequenceRewriter read a
     REGISTER as the index -- the assert "isImm() && Wrong MachineOperand
     accessor" (the verifier is not run at -O2 without the flag). (b) An
     EXTRACT_SUBREG MachineInstr built by a custom inserter is NEVER
     converted to COPY by the generic passes (only InstrEmitter.cpp:521
     does it for DAG nodes): it survives to ExpandPostRAPseudos ->
     "UNREACHABLE: Sub-register pseudos should have been eliminated". Use
     "%dst = COPY %pair:sub_lo" (a COPY with a subreg source) and
     REG_SEQUENCE with explicit imm indices. Also: `addReg(r, 0, sub)` does
     not compile in LLVM 23 (the flags parameter is the enum class
     RegState: RegState::NoFlags). Both found by the first build + probes
     of the EIS srl form.
257. **llc of LLVM 23 has no -mllvm: a hidden cl::opt is passed to llc
     DIRECTLY.** "-mllvm -pdp11-shift-loops=false" -> "Unknown command
     line argument '-mllvm'"; the canon is MSP430's
     shift-amount-threshold-b.ll: "-msp430-no-legal-immediate=true". Every
     RUN line and every comment of the step had to drop "-mllvm" (the
     AsmParser's old comment still says "-mllvm" -- not this step's).
     Check `llc --help-hidden | grep <option>` before writing the RUN
     lines of an option test.
258. **The CFG MIR form of a test generator must be rehearsed on tools
     that produce the shape.** The E3.11 generator's CFG form (the block
     headers, the successors, the PHIs) was rehearsed on the E3.10 tools
     -- which produced NO loops; the real loops then broke four
     assumptions: (1) the head of a loop with the zero check HAS a
     "successors:" line (mask it {{.*}}); (2) the MIR printer separates
     the block header (successors/liveins) from the instructions by a
     WHITESPACE line -- not an empty one: CHECK-EMPTY does not match it,
     the first instruction after it must take the plain prefix; (3) the
     probabilities "(0x40000000)" of a loop header's successors must be
     masked, not stripped; (4) a block boundary after an instruction also
     breaks the -NEXT chain. A rehearsal is a rehearsal only of what the
     old tools can produce.
259. **FileCheck trivia that cost a retry each.** A prose "CHECK/OPT:" in
     a test header IS an empty directive ("found empty check string with
     prefix 'OPT:'") -- write "the blocks CHECK and OPT". A failing
     COUNT directive is reported as the plain prefix ("NOLOOP: expected
     string not found"), so the litfail case must want "NOLOOP", not
     "NOLOOP-COUNT-1". "R[0-5]" outside {{...}} is a literal string: use
     "R{{[0-5]}}". The first .mir test of a directory: the comments
     OUTSIDE the YAML documents are '#' (a ';' line there is "Unexpected
     token in Key Value"), the IR block's comment is ';'; the MIR parser
     runs the MachineVerifier on the input (every block needs its
     liveins; a BRCC_r to a block that is not a successor fails).
260. **The hazard scanner on real asm: the printer appends a comment to a
     label line.** ".LBB1_1:   ; =>This Inner Loop Header: Depth=1" --
     an exact "$t -eq ($tgt + ':')" never matches; the fused SOB rule had
     been exercised only on hand-written asm with plain labels (the
     negative control) and reported 464 false hazards on the real tests.
     A label match is a prefix regex. And in the unfused rule (7b) the
     counter's `dec` must be located BEFORE the structure checks:
     otherwise the breaks found before the dec were suppressed by the
     "no dec -> not our loop" guard (the control caught 1 of 5 breaks).
261. **A pass defect found by the scanner, not by the tests: an explicit
     BR_cg after the pair.** When the exit of the loop is not the layout
     successor, the block ends "bne L; br Exit" (v_shl_in_loop, an inner
     loop inside an IR loop) -- the pass required the BRCC_r to be the
     LAST instruction and left the pair unfused (correct code, two words
     longer). The pass now accepts a trailing BR_cg (it stays after the
     sob); the MIR test gained the case "exit_br". Lesson: a scanner rule
     that reports "unfused where fused was expected" is a code-size
     detector -- read every hit before silencing it.
262. **The simulator's --old was silently overridden.** e311-sim.py
     translated --old into --bin for the e310 -> e39b -> ... -> e37 chain;
     e37-sim.py consumed --bin from sys.argv (and re-exported the
     stripped argv); the e39b layer then looked for --bin in the already
     stripped sys.argv, found nothing and set E37.BIN = the control build.
     During the preparation the control build WAS the E3.10 code, so
     every "--old" run was right by accident; after the first build of
     E3.11 the same command ran the NEW tools (the F9 check suddenly
     showed "0 mismatches on the E3.10 tools"). Rule: apply the tool
     choice AFTER the chain is loaded, and PROVE which tools ran by
     disassembling the object the simulator used (the "old" object showed
     "bic; sob" -- the new code).
263. **The simulator's argument pools are per test, and the artifacts
     must be reproduced on the old tools before they are believed.** The
     "n" pool widened to 0..15 for the new tests overruns the 8-byte
     blocks of the E3.6 SPECs (i8.ll sum8 with n = 9: IndexError counted
     as a mismatch); at +eis the division files' first pool value 0 is a
     division by zero ("Unsupported", counted) -- the E3.10 tools show
     the same 20 "mismatches": a tool artifact, not a regression. A
     simulator "mismatch" count is a regression only if the OLD tools show
     0 for the same command.
264. **The asm printer prints immediates in OCTAL.** "mov #20, R0" in the
     no-loop rotation is 16 decimal -- the "and 15" of (16 - n) is right;
     a miscompile was suspected from the listing and disproved by the
     simulator in 28 464 cases. Read the octal before suspecting the
     compiler (the octal convention is as old as the target: "Octal
     immediates exactly as the assembler/printer spells them").
265. **`git archive` on Windows converts LF to CRLF (autocrlf).** The
     sync check "the patcher on a fresh HEAD copy == the tree" compared
     bytes and reported 20 of 21 files different; EOL-insensitively all 21
     are identical. The tree keeps ITS OWN EOL per file (CRLF for
     PDP11ISelLowering.cpp, LF for the rest); a fresh copy made by git is
     not EOL-faithful -- compare the normalized text, or check out with
     `-c core.autocrlf=false`.
266. **The rehearsal's "regressions" list must be read, not counted.**
     e311-after.py reported 40 "regressions" after V5: gepvar (a NEW
     function of pointers.ll, 8 variants), viaptr (the same body -- only
     .LBB4 -> .LBB5, because gepvar precedes it: the body comparison is
     textual and the labels carry the function number), and the three new
     tests "missing" from the BEFORE stand (24). Every entry had a
     reason; the count alone would have stopped the step for nothing.
267. **The --old half of litfail: a new test's blocks that pin the
     PREVIOUS step's forms are green on the old tools by design.** The
     EIS/EIS0/OBJE blocks of shift-sob-loop.ll pin "ash #4" (E3.10) --
     they cannot be red on the E3.10 tools; only the blocks whose code
     the step changes are in the "must be red" list (39 prefix checks of
     9 files). pointers.ll gepvar is the E3.10 "asl" -- not in the list
     at all.
268. **The Debug build orders two independent moves differently at -O0
     +eis (libcalls.ll sdivrem16: "mov R3,R1; mov R2,R0" against "mov
     R2,R0; mov R3,R1").** The same class as the known 6 diffs of PHASE2
     (a build-dependent ordering of independent copies); no RUN line of
     the file runs at +eis, PHASE1 is 634/634, and the direct compiles
     are 156 of 160 identical. Record it; do not pin the order of
     independent moves in a test that is run at +eis on another build
     (CHECK-DAG where it matters).
269. **The first probe must cover every shape the design distinguishes.**
     The sketch chose the target node by the WIDTH (NumWords == 4 ? SHL64 :
     SHL32); for i64 with q = 2 (M = 2) that builds SRA64 with 3 operands
     -- "invalid node: invalid number of operands; expected 5, got 3". The
     private TableGen run, the MIR experiment and the self-test of the
     preparation were all green: none of them produces a DAG node from
     ReplaceNodeResults. The first compile of a probe that enumerates the
     CASES OF THE DESIGN (here: every M for every width) found it in a
     minute; the node is chosen by M now.
270. **A cost model must count the same overheads on both sides -- then
     MEASURE in the test shape.** The preparation's F3 compared the chain
     with "ashc" without the CSR save of the pair (R2:R3 are callee-saved
     in an i32-returning function: +2 words push/pop) while it DID count
     the counter's CSR for the loop. Measured: shl/sra r = 3 -- the chain
     10 words / 8 instructions against "ashc" 12 / 9. The constant
     ShiftAshcMin = 3 of the plan is gone; the chain threshold by size
     (the customer's clause: "the loop at n >= 4 is optional -- take what
     is more efficient") decides for both. Rule: every "X words" of a
     plan is re-measured from the -O2 listing of the test shape before a
     threshold is frozen; the -O0 listing tells the -O0 story separately.
271. **A self-test is a proof only over its DOMAIN; a type name reused
     from an old simulator layer is a trap.** e312-seq.py named the
     amount type of the EIS self-test "n" -- e36-sim.py already had "n"
     = "a small count" with the pool 0..8. The two-pair EIS variable srl
     of the preparation was WRONG for n > 16 (ASHC fills with the SIGN
     BIT of the pair: the top n-16 bits of lo' are copies of bit 15 of hi,
     x = 0xFFFFFFFF, n = 18 -> lo' 0xFFFF instead of 0x3FFF) and its
     "0 mismatches in 30 204 cases" covered only n <= 8. Found when the
     implementation widened the pool (the loop form was dropped for size
     reasons the same hour -- otherwise a miscompile). Rules: (1) the
     amount pool of a shift self-test is the FULL non-poison domain of
     the width (0..31 for i32, 0..63 for i64); (2) a type name of a new
     layer must be looked up in the layers below before it is used
     (grep the chain: enc/pool/gen); (3) a "logical 32-bit shift by a
     VARIABLE amount" cannot be made of ASHC pairs without a branch --
     for a CONSTANT r < 16 the arithmetic pair shift is exact in the low
     word and the high word is corrected by "bic #<the top r bits>".
272. **Poison is not a reference: the i32 variable shifts have n < 32.**
     The pool "N" = 0..63 (the i64 range) on the i32 variable tests
     gave 2115 "mismatches" at +eis only: for n >= 32 the loops returned
     0 / the sign by accident (the reference's choice for poison), the
     EIS forms return anything (the count is the low 6 bits signed). The
     simulator must never compare poison cases: a pool per width ("n"
     0..31 for i32, "N" 0..63 for i64). The E3.11 lesson 263 said the
     same about artifacts -- a pool is part of the SPEC.
273. **A reference that was never executed is unverified.** The SPEC of
     sra64_pressure said "p + (q ^ s)" where the IR computes "(p + q) ^
     s"; i64 was not simulable on the E3.11 tools (the libcalls are not
     emulated), so the preparation's "0 mismatches" never ran it. The
     simulator on the NEW tools: 1365 mismatches, the CODE was right (3
     against 1). Rule: what cannot be executed before the change must be
     executed FIRST after it, and every mismatch is read -- a wrong SPEC
     and a wrong compiler look the same from the count.
274. **The renum of a MIR INPUT test.** shift-sob-form.mir pins the
     Bcc_cg numbers as OPERANDS of its input ("BRCC_r 401, $r1, %bb.1"):
     after +1 a stale number selects ANOTHER Bcc -- the test would run a
     different branch and pass or fail for the wrong reason. The MIR
     input is in the renum list like a check line (19 pins); the rule of
     lesson 213 (the enum is "pseudos first, then by name") applies to
     every use of an opcode number, not only to checks.
275. **git status shows "M" with an EMPTY diff after "git checkout --" +
     an LF normalization under autocrlf.** The seven LF target files
     were "clean" at the session start only by the stat cache; after the
     revert-and-normalize cycle (the P-b pitfall) git reports them
     modified although `git diff` is empty (the content normalizes to the
     index). Harmless for the commit; a "git status entries" count is
     not a cleanliness PROOF -- compare the content (fixa-check.py,
     e312-sync.py). Also: the recorded "635 RUN lines" of E3.11 was 634
     -- a number in a state document is re-measured when it is used as a
     base (git show HEAD:<file> | count).
276. **The asm printer aligns the spill comments per line.** "mov R1,
     2(SP)" + 27 spaces + "; 2-byte Folded Spill" but "mov R2, 4(SP)" +
     26 spaces: a litfail case composed as text + a fixed-width suffix
     matches nothing (count 0 -> the tool stops). Take the lines
     verbatim from the file (`grab(file, first_line, n)`) or use a
     regex; the E3.11 engine's "+ SP" constant was right only for its
     own lines.
277. **The vreg captures of a generated MIR block: the FIRST occurrence
     is "[[Vn:%[0-9]+]]", the later ones "[[Vn]]".** A litfail case that
     spells "[[V2]]" for the first occurrence matches nothing. And: a
     dump printed through PowerShell's pipeline (Out-File / Select-
     String) may lose the "%[0-9]+" fragment -- read the file with the
     read tool or Python before a fragment is copied into a tool.
278. **An inline `python -c` inside a PowerShell here-string corrupts
     the generated file: `$psw`, `\n` and `\(` are interpolated or
     split.** The litfail tool was written twice with eaten "$psw" and
     literal "
" + newline; Python accepted some of it (SyntaxWarning
     "invalid escape sequence") and failed later with count 0. The rule
     of the preparation stands: a .py file is written with the write
     tool; a generated text with "$" or backslashes NEVER goes through a
     PowerShell string.
279. **The -O0 CHECK lines of a multi-link body must not pin the
     adjacency inside the body.** At -O0 the fast allocator puts spills
     and reloads between the links of a chain ("clc; ror R1; mov R1,
     0(SP); ror R2"): the -O0 block of a generated test is the exact
     listing (it is), but a hand-written loose check (libcalls.ll) pins
     "dec R / tst R / bne .LBB" at -O0 and the exact body only at -O2
     (lesson 255's "the copies land between dec and bne" -- here they
     land between the links as well).
280. **A section appended to an old test file: the generator writes the
     check blocks BEFORE the IR (the convention of i32.ll / i64.ll), the
     declare travels with the section, and the `"ШАГ E3.xx"` paragraph goes
     before the RUN lines.** The sections reuse the files' RUN lines
     (CHECK/OPT/OBJ/MIR/EXP) -- the prefixes of the generator's CONFIG
     must match them exactly; the OBJ label of those files is "OBJ-LABEL:
     {{[0-9a-f]+}} <fn>:" (the mktest form) while the E3.11 updold
     engine produced "OBJ: <fn>:" -- the regenerated block must keep the
     file's own form (shift-const-noeis.ll).
281. **The rehearsal list read, not counted (lesson 266 again).** After
     V5 e312-after.py reports 200 "regressions": 184 ONLY-AFTER (the 23
     section functions x 8 variants) + 16 MISSING (the two new test
     files x 8 -- absent from the BEFORE stand by definition); the
     changed bodies are exactly the 84 allowed. The asmcmp of the
     regression script expects "16" changed (test, variant) pairs -- the
     E3.11 number; with the sections in i32.ll/i64.ll it is 24 (the 4
     old tests + 2 section files, x 4 variants), the changed functions
     44 = the BEFORE list + pair_w64 (a neighbour's renumbered label).
     Update the expectation of the script with the step, or read its
     verdict lines.
 282. **`tjumptable` is an SDNode leaf, not an operand class; the type
      profile of a chain node counts only the EXPLICIT operands.** The
      table entry of a jump-table MI cannot be `(ins tjumptable:$jt)` --
      TableGen refuses it (an SDNode is not an Operand). The ARM canon:
      the operand is `i16imm:$jt`, the pattern binds it to
      `(PDP11Wrapper tjumptable:$jt)`; the operand of the MI is the
      MachineOperand MO_JumpTableIndex. And `SDTypeProfile<0, 2, ...>`
      for (idx, table) -- the chain is implicit (SDNPHasChain), counting
      it gives "invalid number of operands". Both were found by the
      private TableGen run of the preparation -- the run pays for itself
      before the first real build.
 283. **A custom inserter that moves the block tail into a block which is
      NOT the last inserted one must make an implicit fall-through
      explicit.** The select diamonds (E2.5 SELECT_cg: thisMBB -> copyF ->
      merge -> copyT; E3.5 SELCCW: thisMBB -> chain -> Outcome -> merge ->
      Other) splice the tail of the original block into the merge block
      and return it as the "current" block. The tail may rely on the
      fall-through into the next block of the OLD layout: the DAG builder
      emits no BR into the jump-table block (visitJumpTableHeader: "Avoid
      emitting unnecessary branches to the next block") and at -O1+ no BR
      for an unconditional br to the next block (visitUncondBr). The
      merge block fell into copyT/Other («br merge»): a wrong code at -O0
      (the table i32/i64: every in-range value -> the default), the
      MachineVerifier "MBB has unexpected successors" after ISel at
      -O1+ (latent on HEAD for two weeks; BranchFolder repaired the final
      code there). Rule: after the splice, `analyzeBranch` the merge
      block -- no branch -> BR_cg to the single successor; only a
      conditional -> BR_cg to the OTHER successor (`makeFallthroughExplicit`);
      the other inserters (emitShiftLoop, emitWideShift, emitWideBrccChain)
      are safe by construction (their tail block IS the last inserted, or
      the trail BR is moved explicitly). A related rule: the verifier in
      every RUN line and a V2 probe over every shape of the design -- the
      i32 switch at -O0 found it before any test existed.
 284. **CMP on the PDP-11 computes src - dst.** The range check of the
      table «cmp #(N-1), Rx; bcs default» reads INVERTED to somebody used
      to x86/MSP430 (dst - src): C = the borrow of (src - dst) = "x >
      N-1" -- exactly the default case. The spec's decision log (sec. 20,
      E2.5: "confirmed by external sources") and the simulator's model
      (`r = src - d`, `C = src < d`) agree with each other and with
      EmitCMP's swap. Rule: before "fixing" an inverted-looking condition,
      read the simulator's model of the instruction and the decision log
      -- the simulator executes the object code; the reading habit does
      not.
 285. **`git checkout -- <file>` under core.autocrlf=true re-creates the
      working copy with CRLF.** The project's working copies are LF
      everywhere except PDP11ISelLowering.cpp / the two state documents
      (lesson 275 saw the other half: an empty diff with "M"). A revert-
      and-reapply cycle therefore hands the patcher CRLF inputs; the
      patcher must write the DECLARED EOL per file (`CRLF_FILES`), not
      "the style it read" -- the E3.12 patcher preserved what it read and
      would have left six LF files as CRLF.
 286. **A chain of constant adds folds in the SelectionDAG even at -O0.**
      The probe "a big block between the switch and the default" was 61
      x `%v = add i16 %v, k` -- the DAG printed ONE «add #1891, R0»: the
      block was 2 words, not 400. For a block that must be big at every
      level use stores/loads/calls (not foldable): jt_far has 48 stores to
      a global. Also: at -O0 an IR chain of constants is NOT "-O0 code".
 287. **The SPEC must not feed values the IR declares unreachable, and a
      reference is code too.** (1) `default: unreachable` -- the simulator
      ran off the function for x = 8 before any compare ("pc outside the
      function"): a "do not compare" result is not enough, the POOL must
      be restricted (the type "r" = 0..7). (2) jt_loop / ibr_loop were
      do-while loops -- the body runs max(n, 1) times, not n; the default
      block forgot to increment the counter (an infinite loop in MY IR,
      caught by the step limit). Lesson 273 again: every mismatch is read;
      four "mismatches" of the first run were four defects of the table,
      none of the compiler.
 288. **Inline asm in a .ll: a double quote is `\22`; the assembler's
      numbers are OCTAL.** The self-test generator emits the directives of
      the llc output verbatim (`.section .rodata,"a",@progbits`) -- inside
      the IR string literal the quotes are `\22`; `mov #8, R0` is
      rejected ("invalid octal number '8'") -- `mov #10, R0`. A naked
      function may switch the section in its asm and come back (`.text`)
      -- the table lands in .rodata with the relocations .rela.rodata ->
      .text+addr, exactly as the compiler's.
 289. **The tools of the step are tested on the OLD side too.** The probe
      script passed an empty string for the "legacy pipeline" variant --
      llc read "" as a file name and every first-column entry was "RC1";
      the mktest template was a Python %-string holding `%s`/`%t` of lit
      ("unsupported format character 't'") and a PowerShell `.Replace`
      hit the `.replace("@F@")` call as well as the placeholders; the
      runrun runner needs lit's internal `diff` emulated. Rules: filter
      empty arguments before a tool call; a template with lit's `%`
      placeholders is NOT a %-format string (use `.replace` on a distinct
      marker, and never edit a Python file through a PowerShell string --
      lesson 278); the litfail `--old` half and the self-test on the
      preserved tools are what make "0 mismatches" a statement about the
      compiler rather than about the harness.

290. **The generic expansions assume the LEGAL halves of the double-width
     type.** On a 16-bit target `forceExpandWideMUL` builds SMULO i32 as a
     libcall of four i32 halves and then `SplitInteger(MulLo)` asserts
     ("Lo.getValueType() == TLI.getTypeToTransformTo"): the halves of i64
     are i32 -- still illegal here; the unsigned expansion
     (`ExpandIntRes_XMULO`) needs UMULO of the half type, i.e. a full
     product of the halves. A target lowering through the next-width
     libcall: `makeLibCall(DAG, RTLIB::MUL_I64, MVT::i64, {A, AHi, B,
     BHi}, Opts.setIsSigned(S).setIsPostTypeLegalization(true))` -- four
     i32 halves as four i32 arguments have the stack layout of two i64;
     the result is MERGE_VALUES of the four register words (`Ret.
     getOperand(0..3)`). The same replacement catches every UMULO i32 the
     legalizer creates inside the i64 expansion: umulo i64 = 3 x __muldi3
     on every CPU.
291. **The Custom action keyed by the type of the OPERAND fires BEFORE the
     type legalizer expands the operand.** `ExpandIntegerOperand` /
     `PromoteIntegerOperand` first try `CustomLowerNode(N, operandVT,
     false)` -> LowerOperationWrapper -> LowerOperation: for `SMULFIX i16`
     with the i32 scale operand `setOperationAction(SMULFIX, i32, Custom)`
     serves BOTH the i32-result nodes (ReplaceNodeResults) and the
     i16-result nodes (LowerOperation; the raw i32 operand arrives
     unexpanded -- `getConstantOperandVal(2)` reads it). Without it: "Do
     not know how to expand this operator's operand!" (the ExpandIntOp
     dispatcher has no case for the scale); a 32-bit target never sees it
     -- the scale is legal there.
292. **LowerOperation of a MULTI-result node returns a node with the SAME
     results.** The op legalizer ("the handling for custom lowering with
     multiple results is a complete mess", LegalizeDAG.cpp) asserts
     `Res->getValueType(i) == Node->getValueType(i)` for every i and
     replaces the node with `Res.getValue(i)`; the type legalizer's
     LowerOperationWrapper asserts the same count. Return `MERGE_VALUES(i16
     lo, i1 ovf)`. The RISCV/Mips canon "replace value 1 yourself and
     return value 0" works only where the caller tolerates one result.
293. **The sign bit of a 32-bit value is the top bit of WORD 1.** The
     first lowerWideMulOverflow32 took the sign of the low half from
     `Ret.getOperand(0)` (bit 15 of word 0): smul32_f 39 mismatches of 174
     at `-Rand 150` on the first run; `Ret.getOperand(1)` is right (bit
     31). A quick simulator run right after the first build is the cheapest
     probe of a new lowering -- it beat every text check here.
294. **The numbers in the asm listing are OCTAL, the memory offsets
     included.** Reading «mov 40(SP), R1» as decimal gave a wrong frame
     layout twice (40 octal = 32 decimal: a.lo/a.hi/b.lo/b.hi at 26..32).
     Convert before reasoning about a listing by hand; the simulator's
     disassembly prints the addresses in hex.
295. **The simulator's harness for a value returned through sret.** An
     i128 result goes through sret (the pointer in R0 = the FIRST
     argument): the spec type "p" as the first argument puts the block
     address into R0; the result kind "qmem<k>" compares the 16 bytes of
     block k; a multi-word FIRST argument (i128 = 8 words, i64 = 4) goes
     to the stack entirely (run37); a pointer argument whose memory must
     be 16 bytes long needs its own type ("P": the base "p" randomizes and
     compares 8 bytes). The base driver loop's kind dispatch is a closed
     if-chain (`mem<k>` = 8 bytes): a new kind = a copy of the loop
     (main314). The HARNESS control: the tests that compiled BEFORE the
     step run on the OLD tools with 0 mismatches (addsub-overflow.ll +
     i128.ll: 50 004 cases) -- that is what makes "0 mismatches on the new
     tools" a statement about the compiler.
296. **A probe file split by ";---" markers: every section must be
     SELF-CONTAINED.** A `declare` written BEFORE the marker lands in the
     PREVIOUS section ("invalid redefinition" / "use of undefined value").
     The generator writes the declare INSIDE each section (and
     deduplicates only when a whole-file stage source is assembled).
     Python: f-strings for the IR templates (a %-format string holding
     `%f`/`%s` of the IR text: "must be real number, not str"); a line
     that was NOT %-formatted keeps its `%%` -- repair with a final
     `.replace("%%", "%")` on the assembled text.
297. **FileCheck: a regex class must be inside `{{ }}`.** `llvm.[su]mul`
     is a LITERAL "[su]"; after a regex the literal ")" must be inside the
     regex too when the text continues («... или -mattr=+eis)»). And
     `llvm.umul.fix.i16` is not accepted by the IR parser ("invalid
     redefinition of function 'llvm.smul.fix.i16'"): the unsigned
     fixed-point multiply starts at i32.
298. **PowerShell, once more (289 again).** An EMPTY string argument
     (`$pm = ''` passed with `& tool $pm`) becomes an empty argument:
     every "legacy pipeline" entry of the probe "Could not open input
     file"; `"... $n:"` is a parse error ("$n:" is parsed as a scoped
     variable) -> `"${n}:"`; `$t.Contains($o)` is the way to check a
     multi-line here-string anchor before `.Replace` (a silent no-op
     otherwise).
299. **"Everything that remains a generic expansion" is found by a PROBE
     MATRIX, not by reading the plan.** e314-probe.py: every ";--- name"
     section x -O0/-O2 x both pipelines x {default, +eis} with the
     verifier; the verdict OK + the words + the libcalls / F: the fatal /
     X: a crash; the summary line "runs 800: F 40, OK 680" is read
     against the design (F 40 = exactly the i16 mulo on the default
     CPU). At the START of the finalization it found: i128 compiles
     except the division, add/sub with overflow of every width compile,
     mul.with.overflow i32/i64 = the fatal, mul.fix i16/i32 = three kinds
     of generic crashes. The plan's letter ("SETCC chains; the
     optimization is E4") was wrong about the mechanism.
300. **The finalization of a stage is itself a step with its own
     defects.** The honest refusals get owners (unsupported.ll is the
     executable list: "ONLY the items with E4/E6 owners remain" really
     means "every remaining line names its owner -- a stage, the
     hardware, or the spec's scope"); the spec's test list is reviewed
     against the files and the deviations are recorded in sec. 20
     (sdivrem.ll impossible; cpu-vm1a/cpu-lsi11-mxps are not separate
     files; shift-sob-var = shift-var.ll).
301. **The compaction of a state document (E3.14).** (1) The section
     numbers that the sources' diagnostics point at are part of the ABI:
     "§4.5" stays the not-done list (the frozen Russian file and the new
     English one agree). (2) The lessons are referenced by NUMBER from
     the sources, the tests and `PDP11.md` -- never renumber; an index by
     step goes at the top. (3) Before deleting anything: write the
     pointer to the history (`git show <commit>:PDP11-STATE-EN.md`, the
     per-step record directories). (4) The facts of the new "what is
     built" section are EXTRACTED from the sources (the constructor's
     setOperationAction lines, the SDNodes, the inserter switch, the
     passes) -- not retold from memory. (5) The numbers come from the
     logs of the step; the commit table from `git log --format='%h %ad
     %s'` (lesson 211 again).
302. **The plan of an optimization stage (the E4 planning; the user's
     instruction: not too large a step, not too many steps).** (1) ONE
     feature per step, S or M; the larger entries carry a marked SPLIT
     POINT (a)/(b) and a decision point to drop the second half. (2) The
     output of the old tests WILL change -- the BEFORE list (which
     functions and why) is predicted before the comparison; the simulator
     executes the old tests on their new code. (3) The metric tool comes
     FIRST (the bytes of the code of every test, before -> after -- the
     numbers from a tool, lesson 211). (4) The safety net (the predicate,
     the verifier, the assert) is a step of its own BEFORE the first
     producer of the dangerous forms. (5) A level of a proposed scheme
     that another level covers (the DAG indexed loads against the MIR
     pass) is a RESERVE item with the probe that triggers it -- not a
     step. (6) The candidates are a numbered reserve: each "becomes a
     step only by the user's decision". (7) The plan is checked against
     the tree BEFORE it is written: three references of the spec were
     outdated in LLVM 23.1.7 -- isLegalToFold/isProfitableToFold are not
     target hooks any more (SelectionDAGISel.cpp:2418-2433: nothing folds
     a load at -O0), the atomics go through AtomicExpand with the
     `__atomic_*_N` libcalls (not `__sync_*`; the `order` argument is an
     i32 -- a TODO for 16-bit int targets, AtomicExpandPass.cpp:2084),
     LSR asks isIndexedLoadLegal itself (LoopStrengthReduce.cpp:1461).
303. **The resolution of the decision points of a plan (E4.0, the
     continuation of 2027-01-02).** (1) The user's decisions are written
     INTO the plan as resolved entries: who decided (the user / the agent
     by the delegation), the date, what changes in the step entries; the
     entry itself is rewritten -- the plan stays the single source for
     the next sessions. (2) A delegated decision is recorded as the
     agent's choice WITH the reasons and the return condition (DP2: R1
     returns if the probes of E4.10 require it). (3) The user's "re-ask
     before it is needed" (DP5, DP9) becomes a MANDATORY re-ask bound to
     the concrete preparation record (E4.1: the -O0 folding; E4.9: the
     level of the MIR passes; E4.13: the pushed arguments) -- a new
     session cannot forget it. (4) A decision that deviates from the
     spec goes to `PDP11.md` sec. 20 as ONE row (in Russian); the
     sections of the spec are not rewritten. (5) The atomics -- TWO
     stock mechanisms in LLVM 23: the IR pass AtomicExpand emits
     `__atomic_*_N` with an i32 `order` (AtomicExpandPass.cpp:2084; only
     when getMaxAtomicSizeInBitsSupported is below the size of the
     operation, :267-273); the legalizer's Expand emits `__sync_*_N`
     without any order (LegalizeDAG.cpp:4788-4825, RTLIB::getSYNC --
     TargetLoweringBase.cpp:853-889; i32/i64: LegalizeIntegerTypes.cpp:
     3448-3472). For a uniprocessor with a 16-bit int the second family
     fits; load/store/fence have no stock function without the order ->
     the own definitions (the contract for E7). (6) The encoding of a
     file is determined by its BYTES (the UTF-8 lead pairs D0/D1, a
     strict decode) or by the read tool -- never by what the console
     shows: a UTF-8 file read with GetEncoding(866) and printed in a
     CP866 console shows correct Russian (the bytes make a round trip);
     `PDP11.md` is UTF-8/LF/no BOM like the other documents. (7) The
     output of a patcher is checked line by line BEFORE the commit: the
     commit E4.0 carried a duplicated first line of lesson 302 (found at
     the next fixation; the check "the lesson N exactly once" must cover
     the NEW lessons too).
