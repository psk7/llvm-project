# PDP11-STATE-EN.md -- working status of the PDP-11 backend (checkpoint)

> This file is the **operational status** for continuing the work after a
> context compaction or in a new chat. The spec and the design decisions are
> in `PDP11.md` (the single source of truth; the decision log sec. 20, one row
> per step, in Russian). The original task statement is `PDPTASK.md`.
>
> **Working documents (English; ASCII except verbatim fragments of the
> target's Russian diagnostics, always in backticks -- never use such lines as
> regex anchors):** this file, `PDP11-LESSONS-EN.md` (the API lessons,
> NUMBERED -- the numbers are referenced from the sources, the tests and
> `PDP11.md`; never renumber, only append) and the target's
> `llvm/lib/Target/PDP11/README-EN.md` (a brief state). The Russian originals
> `PDP11-STATE.md` and the target `README.md` are FROZEN as of 2026-12-17:
> read-only references for resolving ambiguities. `PDP11.md` is not frozen:
> one row per step is appended to its sec. 20 in Russian with the `edit` tool
> (byte-exact on Cyrillic; a byte check after it -- `fixa-check.py`).
>
> **This file was COMPACTED at E3.14 (2027-01-01, the user's instruction):
> 5158 lines -> 1417 (plus the E4 plan).** Removed: the narratives of sec. 3
> (the results of E3.1-E3.13), the step sketches of the E3 plan with their
> status records, the per-step history of the numbers and of the user's build,
> the listings of the per-step tools. Kept: what is built AS OF E3.14 and how
> it is arranged (sec. 2), the not-done list -- the input for E4 (sec. 4.5),
> the environment and the recipe (sec. 1, sec. 5), the invariants (sec. 2.7).
> The full history is in git: every step's commit carries this file of that
> moment (`git show <commit>:PDP11-STATE-EN.md`, the hashes in sec. 0); the
> decisions -- `PDP11.md` sec. 20; the per-step records (plan, journal, the
> patcher = the source of truth of the edits, the generators) -- the
> directories `R:\etc\temp\opencode\e3N\` (sec. 5.2).
>
> Checkpoint updated: **2027-01-02 -- STAGE E3 IS COMMITTED AND CLOSED
> (E3.14 = 187dd60fe433 "PDP11 E3.14"; the compact state = 64ff1726a748
> "PDP11 E3 State"). STAGE E4 IS PLANNED AND APPROVED BY THE USER -- the
> plan is sec. 4.6 (14 steps in 6 blocks + the reserve; the plan commit
> ace4c2aba793 "PDP11 E4.0"; the decision points DP1-DP9 -- resolved or
> delegated, sec. 4.6.4); the execution is NOT started.** The baselines
> of E4 (the numbers of E3.14):
> the regression over the 9 paths: 1171 tests = 1115 PASS + 55 Unsupported
> + 1 XFAIL; the extended run: 5652 (5634 + 3 + 15); the user's Debug
> build: the replay stand 740/740 RUN lines, 204 variants byte-for-byte
> except the known 6; the simulator 778 984 cases, 0 mismatches; the asm
> stand `e27-replay-e314\`; CodeGen/PDP11 58 tests, 741 RUN lines.
> **The next step -- only on the user's explicit instruction: E4.1 (its
> preparation session first; the record MUST contain the mandatory re-ask
> of DP9(1): sec. 4.6.4).**
>
> **Working rule: one step per session -- implementation -> control lit
> tests -> regression -> fixation (this file, the target's `README-EN.md`,
> `PDP11.md` sec. 20) -> stop; the next step/stage -- only on the user's
> explicit instruction.** Commits and staging are the user's.

---

## 0. The stages at a glance

| Stage | Steps (the date, the commit) | What it is | Where the details are |
|---|---|---|---|
| E0 | 2026-12-13: 8ecca1f9b8bd (with E1.1-E1.3), 7ff18d995ca6, ab4937f9a2f1, 558038307c35, c2e910206868 (E1.4-E1.7) | the registration: the Triple `pdp11`, ELF `EM_PDP11` / `EF_PDP11_*` / `R_PDP11_*` (RELA), the tools read the objects (10 lit tests, TripleTest 29/29) | git; `PDP11.md` sec. 3 |
| E1 | 2026-12-14: 27b1479eca6e | the MC layer: the TD of the base set + EIS/FIS/VM1, the hand-written assembler (the octal lexing, the local labels `n$`, .blkw/.blkb/.even/.word..., the feature gating, the model-dependent checks), the emitter, the fixups and the relaxation, the relocations, the disassembler, the octal output | sec. 2.1; the tests `MC/PDP11` (30 files), `MC/Disassembler/PDP11` (4) |
| E2 | 2026-12-14/15: 16722db8a3da, 6c3f989a6ee5, 2f7fca3c9c0f, 37e9bde6a965, c05d87cd85e0, 94ac446a078a, 88a2c92d6110 (E2.7); the E2.5 fix f30341c73e44; the fixes (a) 866fd3555b69, (b) 1b3dae203931, (c) 06b5bde4ca40 (a BACKPORT of the upstream PR #238888); the English documents 04572b6c8ae2 | the minimal CodeGen: i16, calls, the frame, load/store, branching -- both pipelines, -O0..-O2; the octal asm output (the common hook `MCAsmInfo::printInt`); four defects of E2.7 and the family (a)/(b)/(c) closed | sec. 2.2, 2.3, 2.7; the step-by-step history: `git show 88a2c92d6110:PDP11-STATE.md`; `PDP11.md` sec. 20 |
| E3 | E3.1 47bbdb45fbf2, E3.2 a32153213dd8 (2026-12-16), E3.3 0fb9d1062821 (12-17), E3.4 48d3b309756b, E3.5 7978390b8b70 (12-22), E3.6 48fa4cf5fed0 (12-23), E3.7 354110a69028 (12-24), E3.8 0323c0d10f9f, E3.9 fb953625a051, E3.9b d0f7f6b3cf6d (12-25), E3.10 1a26c6aab4e2 (12-26), E3.11 6f915af6733e (12-29), E3.12 25218a34acad (12-31), E3.13 abf0592cdbfc, E3.14 187dd60fe433 (2027-01-01), the compact state 64ff1726a748 (2027-01-02); the E3 plan 3fe6ad857b4a | the types i1/i8/i32/i64 and their operations: the logic (E3.2), the multiword ADD/SUB (E3.3), the comparisons -- branching and value (E3.4, E3.5), the bytes (E3.6), the multiplication and division at +mul/+eis (E3.7-E3.9), the shifts and rotations -- the tables of sec. 8.1/8.2 and the SOB loops (E3.10-E3.12), the indirect jumps and the jump table (E3.13), the libcalls (E3.1), i128 and the overflow intrinsics (E3.14); the fix of the VLA + call frames miscompile (E3.9b) | sec. 2.4-2.6 (the consolidated table), sec. 3.1 (the step list with the deviations); `PDP11.md` sec. 20, rows E3.1-E3.14; the lessons 81-301 |
| E4 | 2027-01-02: PLANNED (ace4c2aba793 "PDP11 E4.0") and APPROVED by the user (the decisions: sec. 4.6.4); not started | the memory operands and the full addressing modes, RMW, the comparisons (the memory forms, the removal of the redundant compares, the fast cases of setcc), the atomics, the auto-increment/decrement (the MIR pass + the LSR hints), the deferred indirection, the spill folding, the call frame | the plan: sec. 4.6; the input: sec. 4.2-4.5 |
| E5-E8 | -- | NOT PLANNED yet (`PDP11.md` sec. 2: E5 -- varargs, tail calls, alloca/FP, naked, interrupt, BranchRelaxation; E6 -- Clang; E7 -- PIC, lld, compiler-rt, DWARF; E8 -- LLDB) | the input for the E5 planning: sec. 4.5 after E4 |

---

## 1. Build and verification environment (exact commands)

**Working tree:** `D:\dev\llvm\llvm-aipdp-11` (LLVM 23.1.7, monorepo, git;
`core.autocrlf=true`: the index is LF, see the EOL rule of sec. 5.1).
Commits are made by the user, with messages of the form `PDP11 E4.N`.

> The working directory and the control build live on **R:**
> (`R:\etc\temp\opencode`) since the crash of volume F: (2026-12-16, NTFS
> directory indexes; `F:\etc\temp\opencode` is kept as a read-only archive).
> The Windows task `SilentCleanup` (Storage Sense) deletes the files of
> `R:\etc\temp` not accessed for 7 days -- it took the generated headers of
> the control build once (2026-12-23); the user has disabled it. Rule: at the
> start of every session run `fbuild.cmd` once and check that the tools and
> the baselines exist.

**Main build (the user's, CLion):** `D:\dev\llvm\llvm-aipdp11-debug`
- msys2 clang64 toolchain (`E:\etc\msys2\clang64\bin\c++.exe`),
  `BUILD_SHARED_LIBS=ON`, Debug + assertions; tests are OFF.
- targets: `AVR;Sparc;XCore;X86;Mips;SystemZ` + the experimental `PDP11`;
  projects `llvm;clang;lld`; python:
  `E:\etc\miniconda3\envs\llvm-pdp11\python.exe`.
- building the targets (PATH is mandatory, otherwise DLL errors
  `0xC0000135`); two ready commands: `R:\etc\temp\opencode\e32-user-build.cmd`
  (a target-only step: the PDP11 libraries + llc + the tools of the replay
  stand) and `e31-user-build.cmd` (a stage finalization / a common-code
  change: + all the tools and instruments):
```powershell
$env:PATH = "E:\etc\msys2\clang64\bin;D:\dev\llvm\llvm-aipdp11-debug\bin;$env:PATH"
& "C:\Users\psk\AppData\Local\Programs\CLion\plugins\cmake\bin\cmake\win\x64\bin\cmake.exe" `
  --build D:\dev\llvm\llvm-aipdp11-debug --target LLVMPDP11CodeGen ... -j 26
```
  (the exact target lists -- inside the two .cmd files).
- run the tools ONLY by full paths from `D:\dev\llvm\llvm-aipdp11-debug\bin`
  (msys2's OWN llvm-mc/llvm-readobj are in PATH and will shadow ours).

**Control build for lit/unit tests:**
`R:\etc\temp\opencode\pdp11-cmake-check` (rebuilt from scratch 2026-12-16)
- MSVC + Ninja, Release **with assertions** (`LLVM_ENABLE_ASSERTIONS=ON`),
  tests ON; python = the miniconda env `llvm-pdp11`; `LLVM_TARGETS_TO_BUILD=
  X86;MSP430` + `LLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`,
  `LLVM_ENABLE_PROJECTS=lld` (not built), `LLVM_LIT_ARGS=-sv`.
- configuration -- `R:\etc\temp\opencode\cfg-check.cmd` (the command line
  restored from CMakeCache.txt; after `vcvars64.bat`); reconfiguration --
  the same file.
- IMPORTANT (lesson 81): the control build really is Release + assertions;
  the PDP11 tests implicitly rely on the assertions (`unsupported.ll`: the
  node names `tNN` are printed by assert code only).
- build: `cmd /c "R:\etc\temp\opencode\fbuild.cmd <targets>"` (no arguments
  -- the standard target set; for target edits -- `LLVMPDP11CodeGen llc`;
  after a common td -- a full rebuild, ~2200 steps).
- BUILD DEFECT (lesson 193): the ninja deps log of THIS build dir records
  almost nothing for the cl.exe compiles -- after ANY target header/.inc
  change delete the .obj files of the PDP11 libraries FIRST
  (`Get-ChildItem R:\etc\temp\opencode\pdp11-cmake-check\lib\Target\PDP11
  -Recurse -Filter *.obj | Remove-Item -Force`), then `fbuild.cmd`. The
  user's Debug build (clang64) is NOT affected.
- lit: `R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <paths>`.
- **The tools of the previous step are PRESERVED before the first rebuild of
  a step** (`e3N\ctl<N-1>\bin`: llc, llvm-mc, llvm-objdump, llvm-readobj,
  FileCheck): the `--old` side of the negative controls (litfail) and of the
  simulator's self-test.

**The mandatory regression of every step (the CURRENT numbers -- at E3.14):**
- the 9 standard paths:
  1171 tests = 1115 PASS + 55 Unsupported + 1 XFAIL (CodeGen/PDP11 adds 3 FILEs
  +40 RUN lines: 701 -> 741; the Unsupported/XFAIL are
  target-independent, the pre-existing ones). The command: `powershell -File
  R:\etc\temp\opencode\e32-reg9.ps1 -Tag <log name> -Base <baseline>`; the
  baseline now: `R:\etc\temp\opencode\e314.log`; the paths:
```powershell
$t = "D:\dev\llvm\llvm-aipdp-11\llvm\test"
$paths = @("$t\CodeGen\PDP11", "$t\MC\PDP11", "$t\MC\Disassembler\PDP11", "$t\MC\AsmParser",
           "$t\MC\X86", "$t\MC\MSP430", "$t\MC\Disassembler\MSP430", "$t\tools\llvm-readobj\ELF", "$t\tools\llvm-ml")
cmd /c "R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv $($paths | ForEach-Object { '"' + $_ + '"' }) > <log> 2>&1"
```
- the NAMES of the passing tests (a second run with lit -v -- the -sv logs
  carry no per-test lines, lesson 191): `powershell -File
  R:\etc\temp\opencode\e39\e39-regv.ps1 -Tag <name>v -Base <the previous -v
  log>`; the baseline now `e314v.log` (1115 names); the built-in
  name comparison of `e32-reg9.ps1` does not work -- use only its summary
  and its Unsupported-name comparison.
- the extended run (a stage finalization and every step with common code):
  `fixa-ext.ps1 -Tag <name>` (the paths: `e31-ext-paths.txt`: + the PDP11
  tests of the tools, `CodeGen\MSP430`, `CodeGen\X86`; ~160 s):
  5652 tests = 5634 PASS + 3 Unsupported + 15 XFAIL, 0 failures.
  Together with the 9 paths at E3.14: 1171 + 5652 = 6823.
  When editing `RuntimeLibcalls.td` -- also
  `llvm\test\TableGen\RuntimeLibcallEmitter*.td` (5/5). When editing the
  `llvm/utils/UpdateTestChecks` scripts -- the `tools\UpdateTestChecks` set is
  entirely Unsupported on a Windows host; check the tool directly.
  With 24 workers, `tools/llvm-readobj/ELF/file-header-machine-types.test` is
  unstable -- run it separately. `TargetParserTests` -- only when the Triple is
  edited.
- **The sweep** (`powershell -File R:\etc\temp\opencode\e31-sweep.ps1`): every
  positive test x {-O0,-O1,-O2} x both pipelines with the verifier + the
  "double syntax check" at -O2 --
  312/312 runs, 104/104 round-trips, 0 failures
  (52 positive .ll tests x 6). (the diagnostic tests
  unsupported/i32-diag/eh-diag/musttail/frame-large/mul-overflow are in the
  script's `-Skip` list; a new test that is a fatal on the default CPU joins
  the list).
- **The hazard scan** (`e312\e312-scan-hazard-all.ps1`): a flag-setting
  instruction between a compare and a Bcc in the asm of every positive test x
  -O0/-O1/-O2 x both pipelines; the rules: (1) CMP/BIT/TST vs its Bcc, (2)-(3)
  the SOB-loop structure (fused and unfused), (4) SXT right after its N
  producer, (5) ADC after add/sub/adc/sbc/asl, (6) ROL/ROR after clc, ror,
  rol, asl, asr (the multiword chains), (7)/(7b) the loop structure; the
  negative controls `e311\probe\hazardctl{,2}`, `e312\probe\hazardctl3`
  catch exactly the 5 + 5 + 5 deliberate breaks --
  312/312 runs, 0 hazards, 0 rc-failures.
- **The call-sequence scan** (the criterion of E3.9b;
  `e39b\e39b-scanall.ps1 [-Old]`): every positive test x {default, +eis} x
  -O0/-O1/-O2 x both pipelines -- the final asm (`e39b-scanasm.py`: W = a
  write of SP inside a call frame, C = the alloca's copy of SP inside a
  frame, S = another read of SP inside a frame, N = a frame opened before the
  outer frame's own copy) and the MIR after ISel --
  0/0 (624 llc runs, 12 636 functions,
  268 frames, 2148 sequences).
- **The simulator** (sec. 5.5): the OBJECT code of the new/changed tests is
  executed against the IR semantics at -O0/-O2 x {default, +eis} -- every
  step (E3.14: 778 984 cases
  on the control build AND on the user's Debug build, 0 mismatches; the
  harness control on the previous step's tools: 50 004 cases, 0).
- **The asm of the old tests against the previous replay stand**
  (`e39-asmcmp.py --old e27-replay-<prev> --diffs 0`): the old tests must be
  byte-identical except the deliberately changed functions (the list is
  written down BEFORE the comparison) -- 192 of 192 variants identical at E3.14
  (no old test changed its code).
- **litfail** (the negative control, lesson 147): every deliberate line must
  be able to FAIL by its own directive; the new test must be RED on the tools
  without the step (`e3N-litfail.py --old`) -- 18 cases at E3.14, every
  broken fragment fails by its own directive; mul-overflow-wide.ll is red
  on the E3.13 tools in every selected RUN line (5/5).
- The history of every number of every step: the commit of that step (sec.
  0). The baselines of the previous step: `e313.log`, `e313v.log`,
  `e313ext.log`, the stand `e27-replay-e313\`.

**RUN-line template for a CodeGen test** (mandatory since E2.7: both
pipelines x -O0/-O2, MachineVerifier, double syntax check; for EIS paths --
additional RUN lines with `"-mattr=+eis"` / `-mcpu=vm1g` and their own
prefix; since E3.7 also the diff-based equivalence of the CPUs where the code
does not depend on the features):
```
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
```
MIR criteria in a test: the same RUN lines with `-stop-after=finalize-isel`
(right after ISel) and/or `-stop-after=pdp11-expand-brcc` / `-stop-after=
pdp11-form-sob` (after the last pass; the names are the same in both
pipelines), the prefixes `MIR`/`MIROPT`/`EXP`, `--check-prefix=MIR`; the dump
is a YAML machine function (`name: fn`, `bb.N (...)`, two leading spaces; the
block attribute `call-frame-size N` appears in the header when nonzero; the
vregs are captured `[[V0:%[0-9]+]]`; lesson 116). The opt level of the OBJ
block and of the double syntax check must be THE SAME (both -O0 or both -O2;
lesson 125). A test with branching on a compare pins the adjacency of the
compare and its branch with CHECK-NEXT. The `.LtmpN` block-address labels
depend on the whole file -- captured `[[T0:\.Ltmp[0-9]+]]`. The numbers of
the asm listing are OCTAL (the offsets too). The deliberate lines: NOT-only
prefixes BETWEEN two labels, never "CHECK-NOT after a label" (its region ends
at the next directive).
Since E3.5 most tests are GENERATED from a table (the IR + the simulator SPEC
in one Python file; the checks from the real dumps by a mktest script; the
stage copy must be byte-identical to the tree copy).

**PITFALLS:**
1. After editing `PDP11BaseInfo.h` ninja does NOT rebuild the dependent TUs
   (broken depfiles after sed edits) -- forcibly update the mtime of all
   .cpp files that include the header: `(Get-Item <file>).LastWriteTime =
   Get-Date`.
2. In PowerShell, `-replace` with `` `n `` inside SINGLE quotes inserts the
   literal "`n" -- use double quotes only; `$m:` -> `${m}`; here-strings only
   in files; Cyrillic in INLINE commands -- only via the write tool +
   scripts. Editing FILES with Cyrillic -- the `edit`/`write` tools (byte-
   exact); after such edits a byte check is due (`fixa-check.py`). Python
   files -- never edit through a PowerShell string (lesson 278).
3. Russian comments in the sources are mojibake in some utilities (UTF-8
   without BOM) -- normal; the console prints Cyrillic in cp866 -- read files
   with the read tool, not through the console.
4. In PowerShell, quote llc arguments that contain ``+`` (e.g.
   `-mattr=+eis`); never pass an EMPTY string argument to a tool (it becomes
   an empty argument: "Could not open input file", lesson 289);
   `"... $n:"` is a parse error -- `"${n}:"`.
5. After editing COMMON code (MC, IR tables, CodeGen), finish the user's
   build TOGETHER with the tools (`e31-user-build.cmd`): a partial build
   leaves the other tools with OLD exe files while the DLLs are rebuilt.
   Editing `llvm/include/llvm/IR/RuntimeLibcalls.td` rebuilds almost
   everything -- that is why all libcall names were registered in one go
   (E3.1).
6. File style: `PDP11-STATE-EN.md` and `PDP11-LESSONS-EN.md` -- CRLF without
   BOM; the target's `PDP11.md`, `README-EN.md`, the other sources and tests
   -- LF without BOM except `PDP11ISelLowering.cpp`, `AsmParser/
   PDP11AsmParser.cpp`, `MCTargetDesc/PDP11InstPrinter.cpp` (CRLF in the
   working copy; `MCTargetDesc/PDP11AsmBackend.cpp` is mixed); do not change
   (sec. 5.1). No clang-format by the agent -- the user formats.

---

## 2. WHAT HAS BEEN BUILT (as of E3.14) -- how it is arranged

Everything is in `llvm/lib/Target/PDP11/` unless a path is given. This
section is the consolidated description: WHAT exists and HOW it works. How it
was built step by step -- sec. 0 (git), `PDP11.md` sec. 20, the lessons.

### 2.1 The MC layer (E1; the tests `MC/PDP11`, `MC/Disassembler/PDP11`)

- `PDP11.td` -- the features mul/eis (implies mul)/fis/mxps/vm1/octal-asm;
  the CPUs generic/vm1a/vm1g/lsi11 (generic by default; the object e_flags:
  generic 0, vm1a MXPS|VM1, vm1g MUL|MXPS|VM1, lsi11 MXPS); the predicates
  HasMUL/HasEIS/HasFIS/HasMXPS/HasVM1; `RemapAllTargetPseudoPointerOperands
  <GR16>` (mandatory in LLVM 23). `PDP11InstrInfo.td` -- the whole base set of
  the 11/40 ("one MC instruction per mnemonic"; the bits verified against the
  octal tables), MFPS/MTPS under HasMXPS; `PDP11InstrEIS.td` (MUL under
  HasMUL; DIV/ASH/ASHC under HasEIS), `PDP11InstrFIS.td`, `PDP11InstrVM1.td`
  (START/STEP; a TODO for the remaining codes 000010-000017). The EIS textual
  order is MACRO-11 «mul src,R» (the register operand second and bare; the
  E1 defect fixed at E3.7; the same check for jsr/xor).
- `MCTargetDesc/`: `PDP11BaseInfo.h` (the addressing modes AM, the formats,
  encodeMode, getInstSizeInBytes), `PDP11MCChecks.h` (the model-dependent
  forms of sec. 1.4 item 3), `PDP11FixupKinds.h` (7 fixups), `PDP11MCAsmInfo`
  (MCAsmInfoELF; DwarfCFI; the printInt hook = the octal text of everything),
  `PDP11InstPrinter` (all 12 operand forms, the octal imm), the
  `PDP11MCCodeEmitter` (the extra words by hand in the hardware order;
  BRCC_FAR = "B!cc .+6; JMP"; an assert on the extra-word range), the
  `PDP11AsmBackend` (the fixups, the relaxation via
  fixupNeedsRelaxationAdvanced, the evaluateFixup hook: the constant
  PC-relative forms of modes 67/77), the `PDP11ELFObjectWriter` (RELA,
  R_PDP11_*), the `PDP11ELFStreamer` (e_flags by features), the
  `PDP11MCTargetDesc` (the registration, MCInstrAnalysis).
- `AsmParser/PDP11AsmParser.cpp` -- a completely hand-written parser (there
  is NO asm-matcher): all 12 forms incl. the unary minus, the feature gating
  "instruction requires: <feature>", .blkw/.blkb/.even/.word/.short/.byte/
  .radix, the local labels `n$` and the blocks (.enabl/.dsabl lsb), the octal
  lexing by default (`-pdp11-asm-octal=false`), the model-dependent
  warnings/errors (`-pdp11-warn-model-dependent=false`), a range check of the
  constant extra words, the targets of Bcc/SOB only in mode 67.
- `Disassembler/PDP11Disassembler.cpp` -- the TableGen tables + the decoders
  of the GenOp operands; the Size contract on failure (Size=2 on an
  unrecognized word / 0 on a tail of < 2 bytes).
- FPP/CIS/MMU are neither assembled nor decoded (the decision of sec. 20).
- The CodeGen <-> MC relation: the InstrMapping "CodeGenToMC" (the marker
  `PDP11MCRel<mc, canonical>` on both sides). A new CodeGen form = a row of
  the mapping + a case in `PDP11MCInstLower.cpp` + its size in
  getInstSizeInBytes.

### 2.2 The CodeGen files (E2 + the E3 additions)

| File | Responsibility |
|---|---|
| `PDP11TargetMachine.{h,cpp}` | the DataLayout (a fixed string, sec. 7.1), Reloc::Static (PIC -- E7), CodeModel::Small, TLOF = TargetLoweringObjectFileELF, one subtarget per TM; the legacy `PDP11PassConfig` and the new-PM `PDP11CodeGenPassBuilder.cpp` (+ `PDP11PassRegistry.def`); the pipeline: ISel -> [addPreEmitPass2] `pdp11-expand-brcc` -> [addPreEmitPass] `pdp11-form-sob` -> BranchRelaxation -> AsmPrinter (identical in both pipelines) |
| `PDP11Subtarget.{h,cpp}` | the features and the CPU from TableGen; owns InstrInfo (with RegisterInfo) and FrameLowering; the TargetLowering is `unique_ptr`, created in the constructor BODY after `initializeSubtargetDependencies()` (the Mips canon; before E3.7 `hasMUL()` was always false inside the TargetLowering constructor); TTI = BasicTTIImpl without hooks; the libcall word estimates and `preferShiftLibcallForSize` (E3.11/E3.12: the libcall is never shorter under this ABI) |
| `PDP11RegisterInfo.td` | R0..R7 (SP = R6, PC = R7 as AltNames), PSW; GR16 (MC: all 8), GR16Alloc {R0..R5} (R5 last -- the FP candidate), GR16Ptr (+SP), **GR32Pair** {R0_R1, R2_R3, R4_R5} (RegisterTuples: sub_hi = the EVEN register = the HIGH word, sub_lo = the odd one = the low word; the enum of the pairs goes after the explicit registers), **GR16Odd** {R1, R3, R5}; CSR_PDP11_Ret16 (R1..R5) / Ret32 (R2..R5) / Ret64 (R4, R5), Intr (E5) |
| `PDP11RegisterInfo.{h,cpp}` | the RA base R7; getReservedRegs (SP, PC, PSW; with FP also R5 and R4_R5); the CSR by the result size (`getCallPreservedMaskForRetRegs`, the mask on the call node); eliminateFrameIndex (ObjectOffset + 2 [the return address] + (FP ? 2 : StackSize) + SPAdj + imm; < -32768 modulo 2^16, > 65535 -- fatal); ADDframe -> "mov SP\|R5,dst" (+ "add #off,dst"; removed when dead) |
| `PDP11FrameLowering.{h,cpp}` | StackGrowsDown, the slot 2, hasFP = DisableFramePointerElim \|\| VLA \|\| FrameAddressTaken, hasReservedCallFrame = !VLA; the prologue PUSH-CSR -> "sub #n,SP" (n = 2 -> "tst -(SP)"; > 0xFFFF -- fatal) -> FP: "mov R5,-(SP); mov SP,R5"; the symmetric epilogue; the CFI; naked; eliminateCallFramePseudoInstr (VLA: ADJCALLSTACK -> SUB/ADD SP) |
| `PDP11CallingConv.td`, the call lowering | CC_PDP11/RetCC_PDP11 per sec. 7.2: i1/i8 -> promote i16; the first argument <= 16 bits (not vararg/split/byval) -> R0, the rest -- the stack 2/2; the return in R0..R3 from the low word; a large return (i128 included) -> sret, the pointer in R0; an i128 argument = 8 words on the stack; the libcalls use the common ccc. LowerCall: CALLSEQ (ADJCALLSTACKDOWN/UP), the outgoing arguments through a copy of SP, the mask `csr_pdp11_ret16/32/64` by the CALLEE's result type; an external symbol with an empty name / a libcall without a name -- fatal; musttail -- fatal ("E5") |
| `PDP11InstrInfo.{h,cpp}` | copyPhysReg (MOV_rr; a GR16Ptr source -> MOV_rsp; a pair = two MOV_rr); the spills/reloads MOV_mr/rm (the class check via `hasSubClassEq`, never `contains` of a vreg); a pair = SPILL_PAIR/RELOAD_PAIR -> expandPostRAPseudo (two MOV_mr/rm, the MMO split); analyzeBranch / reverseBranchCondition / insertBranch / removeBranch (BR_cg, the fused BRCC_*, SOB_cg: Cond = {SOB_cg, reg}, irreversible); the BranchRelaxation interface (Bcc/BR: an int8 offset in words from PC+2; JMP: any; SOB/SOB_cg: exact, [-124, +2] bytes); getInstSizeInBytes; **expandPostRAPseudo**: SHL16/SRA16/SRL16 (emitShiftSeq), DIVMOD_rr/ir («mov; sxt; div»), SPILL_PAIR/RELOAD_PAIR; `expandCompareBranch` (the body of the pass PDP11ExpandBRCC); isPDP11BranchOpcode (the indirect JMP_r/JMP_JT are NOT in it: unanalyzable) |
| `PDP11ISelLowering.{h,cpp}` (4375 lines) | the legalization (sec. 2.4), the lowerings (sec. 2.5), the target DAGCombines (sec. 2.6), the custom inserters (sec. 2.5), the frame nodes, the SP-access / libcall chain order (E3.9b), the option `-pdp11-shift-loops` |
| `PDP11ISelDAGToDAG.cpp` | SelectionDAGISel (a legacy wrapper + a new-PM pass); `SelectAddr` (a port of MSP430MatchAddress): a symbol without a base -> `@#A` (mode 27), with a base -> X(R), FI -> X(SP)/X(R5), a register -> `(R)` when Disp == 0 else X(R), "X\|C" when the bits are zeroable; a symbol or a FrameIndex as a VALUE -> the Wrapper / ADDframe; `selectMulLoHi` / `selectDivRem` build the pairs as MACHINE nodes (REG_SEQUENCE with the register-class index, IMPLICIT_DEF for the unread lane, EXTRACT_SUBREG for the used words, the value type i16 for the ILP scheduler); PreprocessISelDAG erases the SP-chain state of the previous block (E3.9b); a refusal for functions with EH instructions |
| `PDP11InstrCodeGen.td` | the CodeGen-only forms (the `PDP11CG` class: isCodeGenOnly, `Inst = 0`, hasNoSchedulingInfo), the SDNodes and their profiles (sec. 2.5), the patterns; the EIS CodeGen forms carry `Predicates = [HasEIS]`; `cgmem` = the triple (mode, base, disp) of a memory operand; the operand `cgbrtarget` |
| `PDP11ExpandBRCC.cpp` | the pass `pdp11-expand-brcc` (addPreEmitPass2): BRCC_*/BRBIT_* -> "CMP/BIT/TST + Bcc_cg" in place -- the LAST pass that touches instructions (BlockPlacement, BranchFolder and BranchRelaxation still see the fused form) |
| `PDP11FormSOB.cpp` | the pass `pdp11-form-sob` (addPreEmitPass, BEFORE BranchRelaxation): "dec Rc; tst Rc; bne L" whose target is the block itself -> "sob Rc,L" when Rc is touched by nothing but the pair, nothing between them reads PSW, the body <= 62 words; otherwise the pair stays |
| `PDP11AsmPrinter.{h,cpp}`, `PDP11MCInstLower.cpp` | the opcode via CodeGenToMC (-1 -> fatal); the GenOp triples: reg -> (0, Rn, 0), imm/symbol -> (27, PC, imm\|expr), memory -- the cgmem triple; branches -> MCSymbolRefExpr; RET -> RTS PC; PUSH/POP -> `-(SP)`/`(SP)+`; CALL -> JSR PC + mode 1/67/37; the F3 family via AppendF3 (XOR_rr, MUL_rr/ir, MUL_PAIR, DIV, ASH, ASHC, the pair forms: the EVEN register of the pair + the GenOp); SOB_cg -> SOB; JMP_cg / JMP_r (mode 1) / JMP_JT (mode 7, the displacement = the table symbol). The jump tables are printed by the common AsmPrinter (`.rodata` after `.size`; the label `.LJTI<fn>_<i>`) |
| `PDP11MachineFunctionInfo.{h,cpp}` | the CSR bytes, the sret register, the vararg FI; the SP-chain state of the current block (E3.9b) |
| `CMakeLists.txt`, `PDP11.h`, `PDP11PassRegistry.def` | the registration; the TableGen sets: AsmWriter (PassSubtarget), Disassembler, InstrInfo, MCCodeEmitter, RegisterInfo, Subtarget, DAGISel, CallingConv, SDNodeInfo (NO asm-matcher); the pass names `pdp11-isel`, `pdp11-expand-brcc`, `pdp11-form-sob` |

### 2.3 What llc does (the user's view)

Both pipelines (legacy and `-enable-new-pm`), -O0..-O2, the triple
`pdp11-unknown-none-elf`, the CPUs generic/vm1a/vm1g/lsi11 and the features
`+mul/+eis/+fis/+mxps/+vm1`:
- i16 arithmetic and logic (add/sub/or/bic/and/xor/not/bswap), load/store,
  globals and pointers (the modes 0/1/6/27/37: `(R)`, `@R`, `X(R)`, `#imm`,
  `@#A`); i32/i64 (and i128) by words: and/or/xor, ADD/ADC and SUB/SBC chains,
  the comparisons (branching and value), select, sext/zext/trunc, load/store,
  the shifts (the chains / the SOB loops / «ashc»), bswap, the overflow
  intrinsics;
- the types i8/i1: the bytes in memory (MOVB), the conversions, unaligned
  data;
- the multiplication i16 («mul src,Rodd» at +mul; `__mulhi3` without), the
  full product of two 16-bit operands (one MUL at +mul), the signed division
  (DIV at +eis; udiv/urem and everything wider -- libcalls);
- the rotations i16; the branches (the fused compare + branch, the relaxation);
  switch: a chain of CMP or a jump table («asl; jmp @tbl(R)»); indirectbr
  («jmp @Rn»); calls/returns per the ABI with the result-dependent CSR; the
  full frame (FP, CFI, naked, VLA, stacksave/stackrestore); the octal asm
  output assembled by our own assembler;
- the libcalls (E3.1, 196 names in `PDP11SystemLibrary`): the integers
  i16/i32/i64, soft-float f32/f64, libm f32/f64, the memory functions.
The honest refusals: sec. 2.8.

### 2.4 The legalization actions and the lowerings (the consolidated table)

The types: only i16 is legal (GR16Alloc); i1/i8 -- Promote; i32/i64 -- Expand
(the lo/hi words as separate vregs); f32/f64 -- soft (the generic code, no
target code); i128 -- the generic expansion (E3.14).

| Operation (the type) | The action | Where | What is built |
|---|---|---|---|
| GlobalAddress / ExternalSymbol / BlockAddress / JumpTable (i16) | Custom | LowerOperation -> the Wrapper | `#sym` (MOV_ir) or folded by SelectAddr into `@#A` / X(R); the JumpTable's consumer is BR_JT only |
| BRCOND (Other) | Expand | | the E2.5 path (the generic promotion of the i1) |
| BRCOND (i1) | Custom | `lowerWideBrcond` | the INVERSIONS of the DAG builder (`xor (setcc), 1`, `setcc (setcc), 0/1`: the overflow bit), `br (fcmp)` (softenSetCCOperands, ONE call); anything else -> an empty result (generic) |
| BR_CC / SETCC / SELECT_CC (i16) | Custom | EmitCMP -> the TargetCC = the Bcc_cg opcode (a constant swapped into the source; the 0 -> TST/BIT before the register forms; `and_su` has hasOneUse) | BRCC_rr/ir/r, BRBIT_rr/ir (the fused pseudo-terminators); SELECT_cg_rr/ir/r/bit_rr/bit_ir (the i16 diamond) |
| SELECT (i16) | Expand | | generic |
| BR_CC / SETCC / SELECT_CC / SELECT ({i32,i64}) | Custom | `lowerWideBrCC` / `lowerWideSetcc` / `lowerWideSelectCC` (the OPERAND path) / `lowerWideSelectCond` (ReplaceNodeResults, the RESULT path) | BR_CC_WIDE2/4 -> BRCCW*; SELECT_CC_WIDE2/4 (+ the multi-result ...M2/M4) -> SELCCW*; the folds against 0/-1 -> the narrow i16 forms; a select with i32/i64 arms = ONE chain with a PHI per word |
| ADD / SUB ({i32,i64}) | Custom | ReplaceNodeResults -> `lowerWideAddSub` | ADD32/ADD64/SUB32/SUB64 (+ ...I for a constant) -> the chains of sec. 7.4 |
| MUL (i16) | hasMUL ? Custom : LibCall | LowerOperation -> PDP11ISD::MUL | MUL_rr/ir into an odd register; `__mulhi3` |
| MUL ({i32,i64}) | (the Expand type: generic) | the DAGCombine `combineWideMul` at +mul | `__mulsi3` / `__muldi3`; two operands that fit in i16 -> one MUL (MUL_LOHI) |
| MULHS/MULHU/SMUL_LOHI/UMUL_LOHI (i16) | Expand (deliberately NOT Custom: their generic creators check isOperationLegalOrCustom) | | the mulh division chains stay libcalls (a candidate E4) |
| SDIV / SREM (i16) | hasEIS ? Custom : LibCall | `LowerDIVREM` -> PDP11ISD::DIVREM | DIVMOD_rr/ir -> «mov; sxt; div»; `__divhi3` / `__modhi3` |
| UDIV / UREM (i16) | LibCall | | `__udivhi3` / `__umodhi3` (DIV is signed) |
| SDIVREM / UDIVREM (i16) | Custom | `LowerDIVREM` | +eis: one DIV; otherwise two calls |
| div/rem ({i32,i64}) | (generic) | | `__divsi3` ... |
| the levers | `isIntDivCheap(i16, i1)` = true (one DIV / one libcall per operation on every CPU); the DAGCombine «x % -1 = 0» (the generic fold is closed by the lever) | | |
| SHL/SRA/SRL (i16), ROTL/ROTR (i16) | Custom | `LowerShift` | the table of sec. 8.1 (below) |
| SHL/SRA/SRL ({i32,i64}) | Custom | ReplaceNodeResults | the nodes SHL32..SRL64 -> the pseudos -> `emitWideShift` (below) |
| the rotations {i32,i64}, the two-operand funnel shifts | (generic) | | a candidate E4 |
| CTPOP/CTLZ/CTTZ(+_ZERO_POISON) (i16, {i32,i64}) | Custom | `LowerBitCounting`, `lowerCTTZ16`, `lowerCTTZWide` (+ splitValueIntoRegisterParts) | `__popcountsi2/di2`, `__clzsi2/di2`; cttz = ctpop((x - 1) & ~x) wordwise |
| UMULO / SMULO (i16) | Custom | the DAGCombine before the legalization at +mul (`buildMulOverflow16`); LowerOperation (a node created by generic code; the honest fatal without +mul) | MUL_LOHI + setcc (the flag a setcc) |
| UMULO / SMULO (i32) | Custom (E3.14) | ReplaceNodeResults -> `lowerWideMulOverflow32` | ONE `__muldi3` of the extended operands + ONE i32 comparison (the high half against 0 / the sign of the low half) |
| UMULO / SMULO (i64) | Expand (E3.14) | generic (through the UMULO i32 replacement) | 3-4 `__muldi3` |
| SADDO/UADDO/SSUBO/USUBO (i16/i32/i64) | (generic) | | the value via ADD/SUB, the flag via setcc (addsub-overflow.ll) |
| SMULFIX/UMULFIX/+SAT (i16, i32) | Custom (E3.14) | the scale 0 without saturation -> MUL; otherwise the honest fatal | outside the spec |
| mul.fix (i64) | (generic) | | 4 `__muldi3` |
| AND/OR/XOR/NOT/BSWAP (i16); i32/i64 by words | no actions -- the patterns | `PDP11InstrCodeGen.td` | `BIC_ir` with the inverted mask (inv16imm, printed unsigned); the pseudo AND_rr («com; bic», the inserter); XOR_rr; the pseudo XOR_ir («mov #imm; xor»); `xor x,-1` = COM_r; SWAB_r |
| the bytes (i8/i1) | the patterns + setLoadExtAction | | MOVB_rr (the sign extension into the WHOLE register), MOVB_rm (sextload/anyext), MOVB_mr/im (truncstore); `(sext_inreg x, i1)` -> «bic #177776; neg»; zextload i8 = Expand («movb; bic #177400»); the i1 loads = Promote (the byte 0/1); shouldReduceLoadWidth: the EXACT narrowing of a word load to a byte for SEXTLOAD/ZEXTLOAD, the anyext one forbidden (AssertZext) |
| FRAMEADDR / RETURNADDR (i16) | Custom | LowerFRAMEADDR / LowerRETURNADDR | depth 0 only |
| STACKSAVE / STACKRESTORE / DYNAMIC_STACKALLOC | Custom | LowerSTACKSAVE / ... / LowerDYNAMIC_STACKALLOC | a dynamic alloca -> FP, «sub #size,SP»; the alignment > 2 -- fatal (a candidate E4); the SP accesses are chain-ordered with the libcalls (E3.9b) |
| VASTART | Custom | the fatal "E5" | |
| ATOMIC_* | (default) | "Cannot select" | E4 |
| the EH instructions | | report_fatal_error in ISel | outside the spec |
| the other hooks | setBooleanContents(ZeroOrOneBooleanContent); `allowsMisalignedMemoryAccesses` = true (*Fast = 1); `shouldAvoidTransformToShift` = true (the generic "a comparison through a shift" folds gave shift libcalls); `isCheapToSpeculateCttz/Ctlz` = true; `computeKnownBitsForTargetNode` (the SELECT_CC_WIDE nodes: a bit is known iff it is known the same way in both arms -- removes the generic «and x, 1»); `shouldReduceLoadWidth` (above) | | |

**The table of sec. 8.1 (the shifts i16; the reference and the self-test:
`e310\e310-seq.py`, `e311\e311-seq.py`).** The constant amounts: n 1..3 --
repetitions (asl/asr; srl -- clc;ror x n); n 8 -- swab + the tail (clrb /
movb R,R / bic #177400); n 9..11 -- the same + (n-8) repetitions, WITH EIS
one «ash #+-n» (srl -- + a bic of the top n bits); n 15 -- ror;ror;bic #77777
/ tst;sxt / rol;rol;bic #177776; at +eis the amounts 4..15 are one ash (the
rotations 4..15 -- «mov R,Rodd; ashc #n,Rodd», except rotr 15 = rotl 1).
Without EIS the loop class (4..7, 12..14) and the variable amounts are the SOB
loops (E3.11). The mechanism: ONE target node per operation -> ONE pseudo,
so that no copy or spill can get inside a sequence: SHL16/SRA16/SRL16 expand
IN PLACE after regalloc (only there the N-chain «tst; sxt» of sra #15 is
unbreakable), ROTL16/ROTR16 by the inserter `emitRotate` (the right rotation
needs a temp copy: ROR is a 17-bit shift through C), the loops by
`emitShiftLoop`. The loops: the counter «mov #n,Rc» (or the amount itself),
the zero check = the fused BRCC_r «tst Rc; beq exit» (a variable amount), the
loop-carried value / the temp copy / the counter are PHIs, the body = ONE step
of the table, the back edge «dec Rc; tst Rc; bne L» -> sob by PDP11FormSOB
(the unfused form at -O0: the fast allocator's copies; a SOB needs the counter
in one register); the rotations take the amount mod 16 («bic #177760»), the
shifts do not (n >= 16 is poison). At +eis the variable amounts are
«ash Rc,R» / «neg Rc; ash Rc,R» (sra) / the pair «clr Reven; mov Rodd,x; neg
Rc; ashc Rc,Reven» (srl) / «mov Rodd,x; [neg Rc;] ashc Rc,Rodd» (the
rotations). The option `-pdp11-shift-loops=false`: the variable shifts and
the loop class = the libcalls again, the rotations = the generic decomposition
with the masks «and 15». minsize: `preferShiftLibcallForSize` -- the libcall
is NEVER shorter under this ABI (the loops stay).

**The shifts i32/i64 (sec. 8.2, E3.12).** n = 16q + r: the word moves for q
are the DAG's (zeros, or ONE «tst; sxt» of the top word for all q sign words
of sra); the remaining M = N - q words shift by r: M = 1 -- the i16 table
(LowerShift on the single word); M = 2 / 4 -- ONE target node per width
(SHL32/SRA32/SRL32 with 2 results, SHL64/SRA64/SRL64 with 4) -> the pseudos
SHL32/...32V, SHL64/...64V -> `emitWideShift`; M = 3 -- the 64 node with ONE
dead word. The chain/loop threshold BY SIZE (`wideShiftChainMax`, the knob
`ShiftLoopSaveWords` = 2 for the counter's CSR): i32 shl/sra r <= 3, srl r <=
2; i64 r <= 2 -- a tie -> the chain; the same at any CPU. At +eis for i32 (M =
2) everything the chain does not take is «ashc» over the pair (hi:lo) =
(even:odd): the constant «ashc #r,Reven» / «ashc #-r» (sra) / «ashc #-r; bic
#<the top r bits>» (srl) = ASHC_PAIR_ri; the register ASHC_PAIR_rr («neg Rc»
for sra) -- EXCEPT the variable srl: the loop (two pairs are wrong for n > 16:
ASHC fills with the SIGN bit; and twice the size under pressure). i64 has no
EIS form (the spec's: two overlapping pairs lose the carries). The chain x r:
shl «asl a0; rol a1; [rol a2; rol a3]», sra «asr a(N-1); ror ...; ror a0»,
srl «clc; ror a(N-1); ...; ror a0» (the copies of the two-address forms are
inserted by TwoAddressInstructionPass; MOV does not touch C). The multiples of
16 stay the early return of ReplaceNodeResults (the generic word moves); the
amount >= the width is clamped. The no-loop mode: ONE libcall per shift again.

**The multiplication and division (sec. 8.3).** The node PDP11ISD::MUL ->
MUL_rr/MUL_ir (outs GR16Odd, the sources GR16Alloc, tied, commutable; the
immediate form 4 bytes). The node MUL_LOHI (two i16 results lo/hi, the SIGNED
product of two 16-bit operands) is built ONLY by the target DAGCombine
(`combineWideMul`: SIGN/ZERO/ANY_EXTEND from <= i16, sextload/zextload/
anyextload, a constant; both unsigned -> `correctUnsignedHigh`: hi_u = hi_s +
(a<0 ? b : 0) + (b<0 ? a : 0); an i64 result: the upper words = the sign
extension of hi) -> MUL_PAIR_rr/ir (GR32Pair, tied "$src1 = $dst", not
commutable) -> the canonical «mul src,Reven» (hi = the even register, lo =
R+1); `trunc ((long)a * (long)b)` = one MUL. The division: the node DIVREM
(value 0 = the quotient -> sub_hi = the even register, 1 = the remainder ->
sub_lo) -> DIVMOD_rr/ir (`@earlyclobber $dst`: without it the RA may put the
DIVISOR into the def pair) -> expandPostRAPseudo AFTER RA and PEI: «mov
dividend,Rodd» (sets N) -> «sxt Reven» (Uses = [PSW]) -> «div src,Reven» (the
tied use of DIV is a PLAIN explicit operand -- RegState::Implicit would move
it behind $psw). INT16_MIN / -1 and a zero divisor are UB in LLVM: no
handling (V=1 on the hardware). The libcalls of the multiplications wider
than 16 bits and of the unsigned divisions are the names of E3.1.

**The overflow intrinsics (E3.8 / E3.14).** i16 at +mul: MUL_LOHI; the flag =
the high word against SRA(lo, 15) («tst; sxt») [signed] or, with the
corrections, against 0 [unsigned]; the flag unused -> the plain mul i16. i16
without +mul: the honest fatal
«`требует команду MUL (+mul: -mcpu=vm1g или -mattr=+eis)`» -- there is no
full 16x16 product. i32 (every CPU): the libcall
__muldi3 of the extended operands (four i32 halves as four i32 arguments =
the stack layout of two i64; `setIsPostTypeLegalization` -- the result is
MERGE_VALUES of the four words), the flag = the high half against 0 [umul] or
against the sign extension of the LOW half's word 1 [smul: «tst; sxt» of that
word in both words] -- one i32 comparison. i64: the generic expansion (the
halves of i64 are i32: every cross product is a UMULO i32 -> the same
replacement). The add/sub with overflow of every width: generic (the value
via ADD/SUB, the flag via setcc).

**The comparisons i32/i64 (E3.4 / E3.5).** The result of SETCC in the DAG is
i1, NOT i16 -- hence three entry points: BR_CC (a DIRECT setcc: DAGCombiner
folds brcond(setcc) into BR_CC before the type legalization), BRCOND with an
i1 (the builder's inversions, br (fcmp), the overflow bit), the promoted copy
SETCC' (the type legalizer ALWAYS visits it -- hence the copy is replaced
UNCONDITIONALLY; to decide its liveness by its readers is forbidden: the
legalizer walks bottom-up). `prepareWideCmp`: a constant on the left is
swapped; the folds against 0/-1 ({slt,ge}, {gt,le} x 0/-1 -> the high word
only; {eq,ne} x 0 -> the OR of the words) -> the narrow i16 forms. The chains
(`emitWideCmpBlocks`): from the high word down, for every word the block "the
word decides TRUE" (Tcc -> T) then "decides FALSE" (Fcc -> F), each with ONE
pseudo-terminator BRCC_*; the high word in the original condition, the rest
unsigned (BCS/BHI); the low word has exactly one branch; the fall-through =
"all words equal" (true for eq/le/ge/ule/uge). The word forms: a register ->
BRCC_rr «cmp a,b»; a zero word of the constant -> BRCC_r «tst a»; a nonzero
one -> BRCC_ir «cmp #imm,a» (the condition swapped). The kill flags are not
carried (a word is read by two blocks). The branch chain (`emitWideBrccChain`)
returns the LAST block (FinalizeISel continues the scan from it); the PHI
predecessors of the successors are fixed by the inserter. The value chain
(`emitWideSelectChain`): the layout thisMBB -> chain -> Outcome -> merge (a
PHI per result word, then the tail of thisMBB) -> Other (the second arm: a
COPY of its value words + BR_cg merge); returns merge; the arm block carries a
COPY (a "bare br" arm is folded by Early Tail Duplication -- the assert
"Blocks must be added in order"); `makeFallthroughExplicit(mergeMBB)` after
the tail moved in (E3.13). What stays generic on purpose (candidates E4):
boolean expressions as the condition of a wide select, fcmp as the condition,
a narrow-condition wide select, the constants of the arms before the compare.

**The indirect jumps (E3.13).** A switch with a dense cluster (the LLVM
thresholds: >= 4 cases, the density 10 % -- no target override) = a table of
the block addresses in .rodata (the common AsmPrinter) + the jump «cmp
#(N-1),Rx; bcs default; asl Rt,Ridx; jmp @.LJTI<fn>_<i>(Rt)» (CMP computes
src - dst on the PDP-11, so bcs = "x > N-1"; the index x2 because the table is
addressed by WORDS and mode 7 counts bytes; the displacement = the table
symbol, R_PDP11_16, non-PIC). The forms: JMP_r «jmp @Rn» (brind by the ISD
pattern -- no target node, no Custom action; the MSP430 canon), JMP_JT (no
pattern; built by the inserter `emitJumpTable`: the tied ASL_r on a FRESH
vreg -- a copy only when the index lives after the jump), the pseudo BR_JT
(the SDNode = chain + idx i16 + the Wrapper over TargetJumpTable); all three
isBranch/isTerminator/isBarrier/isIndirectBranch (MANDATORY: BranchRelaxation
asks getBranchDestBlock only of conditional/unconditional branches; the
MachineVerifier wants the flag on a branch without an MBB operand;
BranchFolding/TailDuplicator skip such blocks) and are NOT in
isPDP11BranchOpcode (unanalyzable). The table address is never materialized
(the PIC form «mov #tbl,R; add Ridx,R; jmp @R» -- E7, with the Wrapper
consumers for a table). indirectbr: blockaddress -> the Wrapper -> MOV_ir
«#.LtmpN»; at -O1+ a constant block address is folded into a direct br.

**The SP accesses and the libcalls (E3.9b -- the fix of a miscompile).** A
libcall of a PURE node is chained from the ENTRY node, the SP accesses of the
body (a dynamic alloca, llvm.stacksave/stackrestore) hang on the IR chain;
the SD schedulers IGNORE the physical-register dependencies -> ISel itself
could emit «mov Rn, SP» INSIDE a call frame (between ADJCALLSTACKDOWN and
CALL): the callee read its stack argument from the VLA; in a loop with
stacksave the stack leaked a word per iteration (pre-existing since E2.6,
-O1+). The fix (target code only): `chainAfterLibCalls` + `rememberSPAccess`
in the producers (LowerDYNAMIC_STACKALLOC/STACKSAVE/STACKRESTORE), the
consumer `chainLibCallAfterSP` in LowerCall for `!CLI.CB && chain == the
entry node` (the exact feeding test `W->hasPredecessor(N)`, else the IR order
of the SDLoc + the libcall name); of the two lowerings the one done SECOND is
chained after the first (SelectionDAG::Legalize visits the nodes in the
REVERSE order of creation), in the direction consistent with the data; the
state in PDP11MachineFunctionInfo, erased in PreprocessISelDAG; a function
without SP accesses in the body gets NO new nodes (every other test is
byte-identical). The criterion: the call-sequence scan (sec. 1). The
residual: the N-class (a frame of one libcall opened inside another's before
its own copy of SP) is possible in principle, not reproduced -- guarded by
the scan's N rule only. REJECTED designs: the X86 zero-size CALLSEQ wrapper,
a post-ISel MIR fixup (incomplete), the outgoing arguments as PUSHes glued to
the CALL, «a saved SP restored around the frames».

### 2.5 The target nodes, the pseudos and their expansions

| The node / the pseudo | Built by | Expanded by | The code |
|---|---|---|---|
| Wrapper | LowerGlobalAddress / ... / LowerJumpTable | the patterns MOV_ir, SelectAddr, MCInstLower | `#sym`, `@#A`, X(R) |
| BR_CC / SELECT_CC | EmitCMP (LowerBR_CC / LowerSETCC / LowerSELECT_CC) | BRCC_rr/ir/r, BRBIT_rr/ir: the pass PDP11ExpandBRCC; SELECT_cg_*: the i16 diamond (thisMBB -> copyF -> merge -> copyT; the call frame size on every block; makeFallthroughExplicit) | CMP/BIT/TST + Bcc; «mov #1 / clr» or the arm values + a PHI |
| BR_CC_WIDE2/4 | lowerWideBrCC | BRCCW2/2I/4/4I -> emitWideBrccChain | the chain of the compare blocks |
| SELECT_CC_WIDE2/4 (+M2/M4) | lowerWideSetcc / lowerWideSelectCC / lowerWideSelectCond | SELCCW2/2I/4/4I, SELCCW2M2/2M2I/4M2/4M2I/2M4/... -> emitWideSelectChain | the chain + the value diamond |
| ADD32/ADD64/SUB32/SUB64 | lowerWideAddSub | ADD32/64, SUB32/64, ADD32I/64I -> the inserter (one loop) | «ADD b0,a0; ADC a1; ADC a2; ADC a3; ADD b1,a1; ADC a2; ADC a3; ...»; SUB/SBC symmetrically; the I forms skip the zero words of the constant («+1» = «add #1,lo; adc hi»); the words with a dead result are not computed |
| MUL | LowerOperation | MUL_rr/ir | «mul src,Rodd» |
| MUL_LOHI | combineWideMul / buildMulOverflow16 | MUL_PAIR_rr/ir (built as machine nodes by the selector) | «mul src,Reven» |
| DIVREM | LowerDIVREM | DIVMOD_rr/ir -> expandPostRAPseudo | «mov; sxt; div» |
| SHLI/SRAI/SRLI | LowerShift | SHL16/SRA16/SRL16 -> expandPostRAPseudo | the table of sec. 8.1 |
| ROTLI/ROTRI | LowerShift | ROTL16/ROTR16 -> emitRotate | the table (the temp copy for ror) |
| SHLV/SRAV/SRLV/ROTLV/ROTRV | LowerShift | SHL16L/SRA16L/SRL16L (the loop class), SHL16V/.../ROTR16V -> emitShiftLoop | the SOB loop / the EIS forms |
| SHL32/SRA32/SRL32, SHL64/SRA64/SRL64 | ReplaceNodeResults | SHL32/...32V, SHL64/...64V -> emitWideShift | the chain / the loop / «ashc» (ASHC_PAIR_ri, ASHC_PAIR_rr) |
| BR_JT | LowerBR_JT | the pseudo BR_JT -> emitJumpTable | «asl Rt,Ridx; jmp @tbl(Rt)» |
| CALL | LowerCall | CALL (+ ADJCALLSTACKDOWN/UP) | JSR PC + mode 1/67/37 |
| brind (the ISD node) | the pattern of JMP_r | JMP_r | «jmp @Rn» |
| the pseudos AND_rr / XOR_ir | the patterns | the inserter | «com; bic» / «mov #imm; xor» |
| ADC_r / SBC_r / ASL_r / ASR_r / ROL_r / ROR_r / SXT_r / CLC / TST_r / CMP_*/BIT_* | only the expansions (no patterns) | | the flag chains |

The new CodeGen forms since E2: ADC_r/SBC_r (E3.3), ASL/ASR/ROL/ROR/SXT/CLC
(E3.10), ASH_ri/ASH_rr/ASHC_rr/ASHC_PAIR_rr/SOB_cg (E3.11), ASHC_PAIR_ri
(E3.12), JMP_r/JMP_JT (E3.13); the pseudos: SPILL_PAIR/RELOAD_PAIR (E3.8).

### 2.6 The target DAGCombines

- `setTargetDAGCombine({MUL, SMULO, UMULO})` at +mul: `combineWideMul` (the
  16-bit operands -> MUL_LOHI) and `buildMulOverflow16` (the IR-level mulo
  i16); anything else -> SDValue() (the generic libcall).
- `setTargetDAGCombine({SREM})`: «x % -1» = 0.
- EVERY case of PerformDAGCombine ends with `return SDValue();` -- a `break`
  falls into the SMULO/UMULO tail (the E3.9 rehearsal: every remainder became
  a multiplication).
- The DAGCombine runs BEFORE the type legalization for the IR-level nodes;
  the nodes created by the legalizer go to LowerOperation / ReplaceNodeResults.

### 2.7 The invariants -- the rules confirmed by practice (mandatory in E4+)

1. **No "copy" pattern** `(set RC:$dst, RC:$src)`: TableGen generates a
   catch-all matcher without an opcode check (`or` morphed into
   `MOV_rr t5(t5)`). Copies only via COPY -> expandPostRAPseudo ->
   copyPhysReg.
2. **Two-address forms in a custom inserter (the SSA phase): dst and the tied
   src are DIFFERENT vregs**; an explicit chain "%t = COPY %y; %t = COM_r %t"
   gives two definitions of %t in SSA form (the verifier rejects it). The
   copies are inserted by TwoAddressInstructionPass after PHIElim.
3. **CopyFromReg of an argument -- from the VIRTUAL register +
   `MRI.addLiveIn`.**
4. **analyzeBranch: a terminator that is not a branch (RET) -> "not
   analyzable".**
5. **The flags.** Every producer: `Defs = [PSW]`; every consumer: `Uses =
   [PSW]`. The COPY pseudo does not declare PSW -- only real forms inside a
   flag chain. "Compare + branch" exists in MIR only as ONE pseudo-terminator
   BRCC_* until the last pass before emission: never select CMP/TST/BIT and
   Bcc separately -- PHIElimination places the copies BEFORE the first
   terminator of the predecessor, and a flag-setting copy between a separate
   CMP and a Bcc is a silently wrong code (MOV sets N/Z). The hazard scan
   (sec. 1) must stay at 0. MOV does not touch C, but sets N/Z -- for the
   chains by N (SXT) and by C (ADC/ROL/ROR) a test with register pressure at
   -O0 and -O2 is mandatory.
6. Two-address RMW forms: `Constraints = "$src1 = $dst"`.
7. A new CodeGen form = an InstrMapping row + a MCInstLower case + the size
   in getInstSizeInBytes (if the form survives ISel).
8. imm only in -32768..65535 (an emitter assert; an assembler diagnostic).
9. Every new test -- per the RUN template of sec. 1; BOTH pipelines (the
   tests at -O0 only hid a common crash).
10. The frame offsets: negative modulo 2^16; > 65535 -- fatal; a frame > 64K
    -- fatal.
11. The common LLVM code -- only when necessary; every file in sec. 5.6.
12. **The rules of a custom inserter that creates blocks:** EVERY new block
    gets `setCallFrameSize(TII.getCallFrameSizeAt(MI))` (otherwise the
    MachineVerifier after ISel in the legacy pipeline stops with "Call frame
    size on entry does not match value computed from predecessor" as soon as
    the scheduler puts the pseudo inside the call sequence of a call with two
    or more arguments; the new PM does not run the verifier after ISel -- a
    MIR check of the attribute in a test covers both); the inserter returns
    the block FinalizeISel must continue from (the LAST inserted, or the merge
    block for the diamonds -- returning thisMBB leaves a dangling iterator);
    the successors' PHIs are fixed by the inserter (`removeSuccessor` does
    not touch PHIs); a "bare br" arm block is folded by Early Tail
    Duplication (an assert in the new PM at -O1+) -- a COPY in the arm keeps
    it; after a block tail is moved into a block that is NOT the last
    inserted one -- `makeFallthroughExplicit` (the tail may rely on an
    implicit fall-through: the jump-table header, visitUncondBr at -O1+).
    The two-address forms in the inserter: rule 2.
13. **A pattern never puts the raw FrameIndex node into an MI operand** --
    only a fresh TargetFrameIndex (the XForm `to_tframeindex` + the PatLeaf
    `tfi_leaf`, as SelectAddr does): the FrameIndex node is selected as a
    VALUE (morphing in place / a replacement of ALL uses) -- a raw operand
    would turn into that value (the AsmPrinter fatal "without a CodeGenToMC
    entry", at every opt level incl. -O0).
14. **The legalizer:** a Custom action on an ILLEGAL RESULT type ->
    ReplaceNodeResults (one value per result: BUILD_PAIR/MERGE_VALUES of the
    words -- the legalizer splits it into the same words); a Custom action
    keyed by the OPERAND type catches a node with a LEGAL result and an
    illegal operand BEFORE the type legalizer expands the operand itself
    (`CustomLowerNode(N, operand VT, false)` -> LowerOperation -- the operand
    arrives raw); LowerOperation of a MULTI-result node returns a node with
    the SAME number of results (MERGE_VALUES) -- both the op legalizer and
    the type legalizer's wrapper assert it; the type legalizer ALWAYS visits
    the promoted copy of SETCC (the result of a SETCC in the DAG is i1); never
    decide the liveness of a node by its readers during the legalization (the
    legalizer walks bottom-up: "no readers now" is not "dead" -- a silent
    wrong code instead of a diagnostic); the generic expansions assume the
    LEGAL halves of the double-width type (`forceExpandWideMUL` -> the assert
    of SplitInteger for SMULO i32 on a 16-bit target) and the legal scale
    operand (`SMULFIX` with an i32 scale: "Do not know how to expand this
    operator's operand!").
15. **The small classes GR16Odd / GR32Pair:** pressure; a tied pair with
    different classes -- the matcher inserts a copy; the pairs are built as
    MACHINE nodes by the selector (REG_SEQUENCE with the register-class
    index, IMPLICIT_DEF for the unread lane, EXTRACT_SUBREG for the used
    words, the value type i16 -- the ILP scheduler reads the VT of every used
    def; i32 or Untyped crashes it); a pair spill/reload = ONE pseudo per
    access (the allocator counts instructions; a physical register operand
    never carries a subregister index); with FP R5 and R4_R5 are reserved;
    `@earlyclobber $dst` is mandatory when the expansion reads an operand
    that may be allocated into the def pair (DIVMOD).
16. **The opcode enum:** a new pseudo sorts BEFORE every non-pseudo opcode
    (CodeGenTarget.cpp: isPseudo first, then by name) -> EVERY MIR-pinned
    opcode number after it shifts (+1..+7 per step: the Bcc_cg pins of the
    old tests, the MIR INPUT of shift-sob-form.mir). The renumbering driver
    of the previous step (`e3N-renum.py`: a one-pass regex with per-file count
    anchors) is the template; the numbers come from the build's
    GenInstrInfo.inc (`e3N-enum.py`). The -stop-after RUN lines are invisible
    to asmcmp -- the control lit is the only complete check.
17. **DAGCombiner:** folds not(not x); mul by 2^k -> shl; sdiv by a constant
    -> the shift/mulh chains (closed by isIntDivCheap); canonicalizes the
    comparisons with constants (the constants in the tests are octal!);
    `simplifySelectOps` pushes a select through two loads (the ADDRESSES in
    registers instead of the loads in the arms -- frame-value.ll); Early Tail
    Duplication folds the "simple" blocks (TailDupSize = 2: branches.ll while
    at -O2 got shorter); a shift by n >= the width is poison; the rotation
    amount is mod 16 (LangRef: the funnel shifts too); a chain of constant
    adds folds even at -O0 (a "big block" probe must use stores); a
    per-use CopyFromReg may differ between two builds (lesson 246: a test
    must not rotate a value computed in the same block if the two builds are
    compared byte-for-byte).
18. **The action tables by features:** `STI.hasMUL()` / `hasEIS()` in the
    TargetLowering constructor (one subtarget per TM; the subtarget creates
    the TargetLowering AFTER the feature parsing); the canonical EIS
    instructions carry Predicates -- the AsmPrinter checks the feature via
    the STI (consistent with the selection).
19. **SOB:** only backwards and <= 63 words; SOB_cg is produced ONLY by
    PDP11FormSOB and ONLY in range (the body <= 62 words; outside the range
    the pair «dec; tst; bne» stays); `isBranchOffsetInRange(SOB_cg)` is
    exact; `reverseBranchCondition` -- "irreversible": the generic
    BranchRelaxation cannot repair it (its trampoline for an irreversible
    branch goes FORWARD) -- hence the pass BEFORE BranchRelaxation. A
    terminator that DEFINES a loop-carried value cannot be looped back at -O0
    (PHIElim copies before the first terminator = a use before the def;
    RegAllocFast stores after the def = an infinite loop) -- the back edge is
    «dec; tst; bne» at every level (the tst inside BRCC_r restores the flags
    after any copies) and SOB is formed after regalloc. ARM forms such loops
    only at -O1+.
20. **RuntimeLibcalls.td:** a change rebuilds almost everything; "an
    implementation without a name" gives nullptr, not Unsupported -- every
    new name only through the target record (`PDP11SystemLibrary`: 196 names
    -- the integers i16/i32/i64, the soft-float f32/f64, libm f32/f64, the
    memory functions, fenv; the opt-out: i8, i128, f16/bf16/f128, `_chk`, the
    atomics, `__mulosi4`/`__neg*2`, the EH names; `__muldi3` etc. come from
    DefaultRuntimeLibcallImpls).
21. **New-PM -O2 / the Debug build:** both pipelines in every new test; the
    user's Debug build may assert where the Release + assertions build does
    not (sec. 5.6, the candidates 6 and 7); the tests avoid those shapes (a
    natural alignment on the loads from globals; no bare-`br` arm without a
    COPY).
22. **FileCheck / lit:** a prefix is recognized anywhere in the line after a
    comment; split-file -- ";--- x.ll" with an extension, every section
    SELF-CONTAINED (its own declare); after labels/branches "; %bb.N:"; `not
    --crash` -- only for report_fatal_error (the "Cannot select" and the
    LLVM-internal fatals too; the AsmPrinter's errors -- `not` without
    --crash); a regex class must be inside {{...}}; the numbers in the asm
    listing are OCTAL (the offsets too); `.LtmpN` depends on the whole file.
23. **The tooling of a step (lesson 252):** the patcher (`e3N-apply.py`) is
    the source of truth of the edits (anchor-exact, every anchor once, the
    DECLARED EOL per file, `--dir <copy>` for a dry run); every fix goes into
    BOTH the patcher and the tree, then re-verify; the tests are generated
    from a table (the IR + the simulator SPEC in one file), the checks from
    the real dumps; the rehearsal copy must be byte-identical to the tree
    copy; the whole step is rehearsed on a private build / a copy before the
    tree is touched when the step is big.
24. **The simulator is the arbiter of correctness** (the text checks pin a
    shape, the simulator executes the object code): every mismatch is READ
    (a defect of the test's own IR/SPEC, of the harness, or of the compiler);
    "NO CASES" is an error; a quick `-Rand 150` run catches a systematic
    error at once (E3.14: the sign word of the i32 mulo).

### 2.8 The honest refusals (as of E3.14)

The executable list: `llvm/test/CodeGen/PDP11/unsupported.ll` (9 RUN lines):
atomics (E4); inline asm with register constraints (E6; without operands --
naked.ll); llvm.{s,u}mul.with.overflow.i16 without +mul (the hardware: no
full 16x16 product; a libcall-based variant -- a candidate E4);
llvm.{s,u}mul.fix[.sat] i16/i32 (outside the spec; the scale 0 = mul; i64 --
generic); the division i128 («LLVM ERROR: unsupported library call
operation» -- the names __divti3 etc. are opted out at E3.1; the rest of i128
compiles, i128.ll). Other honest diagnostics in their own tests: musttail
(musttail.ll), va_start ("E5"), invoke/landingpad (eh-diag.ll), a frame > 64K
(frame-large.ll), the calling conventions other than ccc/fastcc, a libcall
without a described implementation. NO "Cannot select" remains in the E3
scope; no open defects.

### 2.9 The defects found and fixed on the way

The one-line list with the commits -- sec. 3.2; the mechanisms and the
tests -- the step's commit and `PDP11.md` sec. 20. No open defects.

### 2.10 The test coverage (the review of the spec sec. 17 at E3.14)

`llvm/test/CodeGen/PDP11/`: 58 files (57 .ll + 1 .mir), 741 RUN lines
(740 in the .ll tests + 1 in the .mir test). The MachineVerifier in
every CodeGen RUN.

**The spec's names of the E3 scope -> the files.** add/sub -> arith-i16.ll;
and-or-xor.ll; setcc/select -> branches.ll (i16: the E2.5 sections) and
i32.ll / i64.ll (the sections cmp_val_* / the selects of E3.5 -- NOT the
separate setcc.ll/select.ll); br -> branches.ll; switch -> switch.ll (the
chain = the threshold control) + jumptable.ll (the table, indirectbr); the
types i1.ll, i8.ll, byte-ops.ll, i32.ll, i64.ll, i64-carry.ll, sext-zext.ll;
the shifts shift-const-noeis.ll, shift-const-eis.ll, shift-var.ll (= the
spec's shift-var AND shift-sob-var: the variable amounts ARE the SOB loops,
the decision D7 of E3.11), rotate.ll, shift-sob-loop.ll, shift32-sob.ll,
shift64-sob.ll, shift-minsize-libcall.ll (+ the pass test shift-sob-form.mir);
muldiv: mul-noeis.ll, mul-eis.ll, div-eis.ll, udiv.ll; sdivrem.ll is
IMPOSSIBLE as written (llvm.sdivrem is NOT an IR intrinsic -- lesson 204; the
intent "both halves by one DIV" = div-eis.ll divrem_rr + its MIR block);
libcalls.ll (+ libcalls-mem.ll); the cpu matrix: cpu-flags.ll is the RUN
matrix over the four CPUs (generic/vm1a/vm1g/lsi11 + the full -mattr: the
e_flags) with the code identity by diff, cpu-vm1g-mul.ll -- vm1g: mul but no
div/ash; the separate cpu-vm1a.ll / cpu-lsi11-mxps.ll were NOT made: the
CodeGen equivalence vm1a/lsi11 == generic is pinned by diff inside
mul-noeis.ll, div-eis.ll, udiv.ll, cpu-vm1g-mul.ll (and +mul in mul-eis/
mul-pair/mul-overflow), MFPS/MTPS have no CodeGen use (E4/E6) -- a deviation
from the letter of sec. 17, recorded in `PDP11.md` sec. 20 (E3.14).
The spec's names of the later stages (not yet): memory (addr-modes,
addr-deferred, rmw, rmw-i8, cmp-mem, autoinc, autodec, autoinc-negative),
abi (varargs, sret, byval, cc-return-*), frame (spill-fold, call-frame-push),
misc (tailcall, interrupt, fis-intrinsics, atomics), safety, pic, debug,
clang, lld.

**The files** (the functions; what it pins):

| File | fns | What |
|---|---|---|
| arith-i16.ll | 3 | add/sub/or i16 -- the E2 base |
| and-or-xor.ll | 27 | and/xor/not/bswap i16 (E3.2), zext i8, the i1 masks, BIT, i32/i64 by words, fneg/fabs |
| args-first.ll, args-stack.ll | 8, 11 | the first argument in R0; the stack arguments, byval/sret |
| branch-relax.ll | 2 | the stock BranchRelaxation («B!cc .+6; JMP») |
| branches.ll | 12 | if/while/&&/\|\|, the i16 setcc/select, BIT/TST |
| byte-ops.ll | 24 | the bytes in memory, the exact narrowing of a load, unaligned data (E3.6) |
| call.ll | 12 | the ABI, the CSR mask, an indirect call |
| cc-csr-by-ret.ll | 3 | the CSR by the result size |
| cmp-branch.ll | 12 | the fused compare + branch (the E2.5 fix) |
| consts.ll | 6 | the constants |
| cpu-flags.ll | 1 | the CPU matrix (the e_flags) |
| cpu-vm1g-mul.ll | 5 | vm1g: mul but no div/ash |
| div-eis.ll | 33 | the division i16 at +eis; the both-halves DIV; vm1g == generic by diff |
| eh-diag.ll | 2 | invoke/landingpad -> the fatal |
| frame-large.ll | 4 | a frame > 32K / 64K (a diagnostic) |
| frame-value.ll | 9 | the address of a frame slot as a value (the fix (a)) |
| frame.ll | 8 | SP-only / FP / VLA / stacksave |
| globals-access.ll, globals.ll | 5, 0 | the globals (a module without functions) |
| i1.ll | 32 | the type i1 |
| i32-pass.ll | 4 | the pass-through of i32 by words |
| i32.ll | 86 | i32: ADD/SUB (E3.3), the branching (E3.4), the value (E3.5), the shifts, bswap (E3.12) |
| i64-carry.ll | 8 | the carry born inside ADC/SBC |
| i64.ll | 65 | i64: the same |
| i8.ll | 33 | the type i8 |
| jumptable.ll | 25 | the jump table, indirectbr, the regression of the diamond fix (E3.13) |
| libcalls-mem.ll | 12 | memcpy/memmove/memset (incl. align 1) |
| libcalls.ll | 62 | one libcall per operation (E3.1); the fcmp; the shift libcalls of the no-loop mode |
| load-store.ll | 4 | the i16 memory |
| mul-eis.ll | 25 | «mul src,Rodd» (E3.7); +mul/vm1g == +eis by diff |
| mul-noeis.ll | 6 | `__mulhi3`; vm1a/lsi11 == generic by diff |
| mul-overflow.ll | 8 | mul.with.overflow i16 at +mul (E3.8) |
| mul-pair.ll | 26 | the pairs, the full product (E3.8) |
| musttail.ll | 1 | the fatal |
| naked.ll | 2 | the naked functions |
| pointers.ll | 8 | the pointers; gepvar (the "asl; add" of E3.10) |
| promote-i8-i1.ll | 9 | the promotion of i8/i1 |
| ret.ll | 1 | ret |
| rotate.ll | 48 | the rotations i16 (E3.10/E3.11) |
| select-call.ll | 4 | a diamond inside a call sequence (the fix (b)) |
| sext-zext.ll | 36 | the conversions |
| shift-const-eis.ll | 46 | the constant shifts at +eis |
| shift-const-noeis.ll | 61 | the constant shifts without EIS |
| shift-minsize-libcall.ll | 9 | minsize / the no-loop option |
| shift-sob-form.mir | -- | the pass PDP11FormSOB on post-RA MIR |
| shift-sob-loop.ll | 29 | the SOB loops (E3.11) |
| shift-var.ll | 14 | the variable amounts (E3.11) |
| shift32-sob.ll | 42 | the shifts i32 (E3.12) |
| shift64-sob.ll | 51 | the shifts i64 (E3.12) |
| sink-select-crash.ll | 1 | the reproducer of (c) |
| switch.ll | 3 | the chain of CMP (the threshold control) |
| udiv.ll | 12 | the unsigned division; +eis == the default by diff |
| unsupported.ll | 5 | the honest refusals (the executable list) |
| vla-call.ll | 10 | the SP / libcall chain order (E3.9b) |
| **addsub-overflow.ll** (E3.14) | 48 | llvm.{s,u}{add,sub}.with.overflow i16/i32/i64: the value, the flag, a branch, a constant |
| **mul-overflow-wide.ll** (E3.14) | 20 | llvm.{s,u}mul.with.overflow i32/i64: one `__muldi3` / the generic; the CPU equivalence by diff |
| **i128.ll** (E3.14) | 30 | i128: the arithmetic, the logic, mul, the shifts, icmp/select, memory, the conversions, a call, the overflow flag |

The other sets: `MC/PDP11` (30: octal, radix, the local labels, the
model-dependent forms, the imm ranges, the branch targets, the instructions
by groups, the addressing modes, EIS/FIS/VM1, the feature gates, the
relaxation, the relocations), `MC/Disassembler/PDP11` (4), the tools'
`*pdp11*` tests (10), `TripleTest` (29/29).

---

## 3. THE E3 STAGE AS EXECUTED (the history, compact)

### 3.1 The steps

| Step (the date) | The commit | The result; the main deviations from the plan |
|---|---|---|
| E3.1 (12-16) | 47bbdb45fbf2 | `PDP11SystemLibrary` (196 names: the integers i16/i32/i64, the soft-float and libm f32/f64, the memory functions, fenv). The libcalls for mul/div/rem; the scalar shifts and the bit counting -- Custom -> a libcall (the LibCall action is not implemented for them by the generic code); cttz = ctpop((x-1) & ~x); MULHS/SMUL_LOHI i16 -- Expand (their generic creators are gated); isCheapToSpeculateCttz/Ctlz; the soft-float without target code |
| E3.2 (12-16) | a32153213dd8 | and/xor/not/bswap i16 by patterns (BIC_ir with the inverted mask, the pseudos AND_rr/XOR_ir); the support of PDP11 in `update_llc_test_checks.py` (a common tool) |
| E3.3 (12-17) | 0fb9d1062821 | ADD32/64, SUB32/64 (+ the I forms), ADC_r/SBC_r; the E2.5 defect found on the way |
| the E2.5 fix (12-17) | f30341c73e44 | the fused compare + branch (BRCC_*); the pass PDP11ExpandBRCC in addPreEmitPass2 (NOT expandPostRAPseudo: the layout passes must still see the pair) |
| the fix (a) (12-18) | 866fd3555b69 | the ADDframe pattern takes a fresh TargetFrameIndex (the real scope: ANY "add FI, imm" as a value, at every level incl. -O0) |
| the fix (b) (12-18) | 1b3dae203931 | the diamond's blocks carry the call frame size (NOT the duplication of the call sequence head) |
| the fix (c) (12-21) | 06b5bde4ca40 | the backport of the upstream PR #238888 (the common MachineSink.cpp +9/-20); the test sink-select-crash.ll + the upstream reproducer in `X86/setuge.ll` |
| E3.4 (12-22) | 48d3b309756b | the branching on the wide comparisons: THREE entry points (the SETCC result is i1 in the DAG), the folds against 0/-1; the i64.ll OBJ block restored (dead since E3.3) |
| E3.5 (12-22) | 7978390b8b70 | the VALUE of the wide comparisons: SELECT_CC_WIDE{2,4} (+M2/M4) instead of the sketch's "mov #1 / clr"; a select with wide arms = ONE chain; computeKnownBitsForTargetNode; shouldAvoidTransformToShift; the COPY in the arm; `i32-diag.ll` -> `i32-pass.ll` |
| E3.6 (12-23) | 48fa4cf5fed0 | MOVB_rr/rm/mr/im + one Pat; two load-ext actions only; shouldReduceLoadWidth: the exact narrowing allowed, the anyext forbidden; allowsMisalignedMemoryAccesses = true (memcpy align 1 in words + a byte tail) |
| E3.7 (12-24) | 354110a69028 | MUL_rr/ir; the subtarget correction (the TargetLowering after the feature parsing); TOGETHER: the assembler's EIS textual order -> MACRO-11 «mul src,R» (the MC tests rewritten, `eis-syntax-invalid.s`); three test files with the diff-based CPU matrix |
| E3.8 (12-25) | 0323c0d10f9f | the pairs: MUL_PAIR via a TARGET DAGCombine (NOT Custom for the ISD mulh nodes); the pairs as machine nodes; SPILL/RELOAD_PAIR; the mulo i16; the opcode renumbering (the pseudos sort first) |
| E3.9 (12-25) | fb953625a051 | DIVMOD_rr/ir (post-RA, early clobber -- a real codegen bug of the rehearsal caught by the simulator); the lever isIntDivCheap(i16, i1) on every CPU; the SREM combine |
| E3.9b (12-25) | d0f7f6b3cf6d | the fix of the VLA + call frames miscompile (found by the E3.9 simulator): the SDAG chain order; the new criterion -- the call-sequence scan |
| E3.10 (12-26) | 1a26c6aab4e2 | the i16 shifts/rotations by a constant: ONE pseudo per operation, the post-RA / inserter expansions (NOT "forms with patterns"); the owner of the rotation crash |
| E3.11 (12-29) | 6f915af6733e | the SOB loops: «dec; tst; bne» + the pass PDP11FormSOB after RA (NOT SOB from the inserter: a defining terminator cannot be looped back at -O0); the rotations mod 16; the E3.10 miscompile fixed; `-pdp11-shift-loops` |
| E3.12 (12-31) | 25218a34acad | the shifts i32/i64: the chain/loop threshold BY SIZE (the customer's clause "the loop at n >= 4 is optional"), «ashc» for i32 (ASHC_PAIR_ri), the variable srl = the loop, M = 3 = the 64 node with a dead word |
| E3.13 (01-01) | abf0592cdbfc | the indirect jumps: the table in the spec's form «asl; jmp @tbl(R)» (the address NOT materialized), brind by the ISD pattern; the latent diamond fall-through defect fixed |
| E3.14 (01-01) | 187dd60fe433 | i128 (the generic expansion, a test), the overflow intrinsics of every width (tests + the simulator), llvm.{s,u}mul.with.overflow i32/i64 (i32: one `__muldi3`; i64: generic), llvm.{s,u}mul.fix i16/i32 = the honest fatal; the review of the spec sec. 17; the compaction of this file |

The per-step records (the preparation with the facts/decisions/recipe, the
journal, the patcher, the generators, the simulator layer, the tools):
`R:\etc\temp\opencode\e3N\` (sec. 5.2). The decisions: `PDP11.md` sec. 20.

### 3.2 The defects found and fixed on the way (one line each)

- E2.5: a phi copy between CMP and Bcc (a silently wrong code, `call.ll:
  farloop`) -> the fused BRCC (f30341c73e44).
- (a) The ADDframe pattern with the raw FrameIndex (a fatal at every level
  incl. -O0) -> to_tframeindex (866fd3555b69).
- (b) A select diamond inside a call sequence without the call frame size (a
  verifier failure at -O1+, the legacy pipeline) -> setCallFrameSize
  (1b3dae203931).
- (c) The common machine-sink assert "Instr already indexed" (the new PM,
  -O1+) -> the BACKPORT of the upstream PR #238888 (06b5bde4ca40).
- E2.7 (before): the libcalls of the memory functions crashed (a nullptr
  name); the new-PM -O1+ crash of UnreachableBlockElim (a common fix); a
  stack i8 argument read as a byte (shouldReduceLoadWidth -> false); an FP
  frame > 32K non-assemblable (the offset normalization, the fatals).
- E3.7: the subtarget's TargetLowering was created before the feature parsing
  (hasMUL() always false) -> created in the constructor body; the EIS textual
  order of the assembler (an E1 defect) -> MACRO-11 «mul src,R».
- E3.8: the i64 upper words of the full product were a copy of hi instead of
  the sign extension (caught by the simulator in the rehearsal).
- E3.9: without `@earlyclobber` the RA put the DIVISOR into the def pair
  (caught by the simulator in the rehearsal).
- E3.9b: the VLA + call frames miscompile (a wrong code at -O1+ since E2.6)
  -> the SDAG chain order (d0f7f6b3cf6d).
- E3.10/E3.11: the rotations crash (ROTL/ROTR Legal without a pattern) ->
  Custom; the rotation miscompile for n >= 16 (the unmasked decomposition) ->
  the loop / the masked decomposition.
- E3.13: the implicit fall-through of a block tail moved into a diamond's
  merge block (a wrong code at -O0 with a table i32/i64; the verifier after
  ISel at -O1+, LATENT on HEAD for two weeks) -> makeFallthroughExplicit.
- E3.14: two generic crashes (mul.fix i16/i32; found at E3.7/E3.8) -> the
  honest fatal; the sign word of the i32 mulo (my own first build, caught by
  the simulator at once) -> fixed before any test existed.

No open defects. The residual: the N-class of the SP/libcall ordering (sec.
2.4), guarded by the scan only.

### 3.3 The rules and boundaries that were applied in E3 (as executed)

- One step per session: implementation -> the control lit tests -> the
  regression -> the fixation -> stop; the next step only on the user's
  instruction. One step = one piece of follow-up work; if the scope turns out
  twice the expected one -- stop at a correct intermediate state and offer to
  split (E3.6 and E3.12 were NOT split in the end).
- "No Cannot select in the E3 scope": an operation is either selected, or
  goes through a libcall (the name registered), or produces an honest target
  fatal with an owner (a line in unsupported.ll). Implementing an item =
  removing its line + adding a positive test.
- The types: only i16 is legal; i32/i64 = the lo/hi words as separate vregs;
  the REGISTER PAIRS are needed only by the EIS instructions (MUL_PAIR, DIV,
  ASHC). The EIS instructions by features: `STI.hasEIS() ? Custom : LibCall`;
  the canonical forms carry Predicates.
- The libcalls = the libgcc names of `DefaultRuntimeLibcallImpls`, the ABI =
  the common ccc (no special CC).
- The flags: `Uses = [PSW]` on the reading forms; a test with register
  pressure at -O0 and -O2 for each chain.
- The SOB loops: only backwards; the counter a GR16Alloc vreg; a libcall
  instead of a loop only by the rules of sec. 8.1 (minsize, the option).
- The test names -- per the spec sec. 17 where a file is made; the existing
  tests are part of the regression (the output changes only deliberately: no
  INC/DEC/CLR patterns until E4); the common LLVM code -- only when
  necessary.

### 3.4 E1 and E2 (closed)

E1.1-E1.7 (2026-12-14, 27b1479eca6e): the MC layer (sec. 2.1). E2.1 16722db8a3da
(the skeleton), E2.2 6c3f989a6ee5 (the machine layer: RegisterInfo/InstrInfo,
the classes, the CSR sets), E2.3 2f7fca3c9c0f (the CodeGen instructions +
MCInstLower + ISel, both pipelines), E2.4 37e9bde6a965 (the legalization and
memory: Wrapper, cgmem/SelectAddr, the spills, a minimal prologue), E2.5
c05d87cd85e0 (branching: the SELECT_cg diamond, BranchRelaxation), E2.6
94ac446a078a (calls, returns, the frame, the octal output), E2.7 88a2c92d6110
(the finalization: +10 tests, four defects, the common UnreachableBlockElim
fix, PDP11SystemLibrary). The step-by-step history of E2:
`git show 88a2c92d6110:PDP11-STATE.md`.

---

## 4. STAGE E4 -- THE INPUT FOR THE PLANNING (4.1-4.5) AND THE PLAN (4.6)

### 4.1 The working rules for the next steps

The same as in E3 (sec. 3.3) + the preparation format that proved itself
since E3.5: a step starts with a PREPARATION record (`e4N-plan.md`: the facts
F with the anchors in the LLVM/PDP11 code and the probes, the decisions D,
the edits by file, the tests, the recipe V1..Vn, the fixation checklist, the
decision points for the user) in a separate session; the implementation
session follows the record and keeps the journal (`e4N-progress.md`; where
the two differ, the progress wins). The tree is touched only after the
rehearsal (the patcher on a copy, the private TableGen/build when needed).
The first task of the E4 planning session: read `PDP11.md` sec. 2, 7.4-7.6,
9, 10, 12, 17 and this sec. 4; write the E4 plan into this file (a new sec.
4.6 or a separate plan) for the user's approval -- DONE 2027-01-02: the
plan is sec. 4.6 (approved by the user the same day; the plan commit
ace4c2aba793 "PDP11 E4.0"; the decisions: sec. 4.6.4).

### 4.2 What the spec says about E4 (`PDP11.md`)

- sec. 2: "E4 -- the full addressing modes in CodeGen, RMW, auto-increment/
  decrement (DAG + a MIR pass), the removal of the comparisons; the criterion
  -- the tests addressing/RMW/autoinc".
- sec. 9 (the addressing modes and RMW): `SelectAddr` / `SelectAddrDeferred`
  (`load(load(addr))` -> `@X(R)`, `@(R)+`, `@-(R)`, `@A`; the indirection is
  folded when the loaded pointer is used only as an address); the two-operand
  forms for every pair (src r/i/m/pi/pd/pii/pdi x dst r/m/pi/pd/pii/pdi)
  generated by `foreach` in the TD; the RMW patterns
  `(store (op (load addr:$dst), src), addr:$dst)` -> `OP_xm` (for i8 via
  truncstore/zextload), the one-operand INC_m/CLR_m/COM_m/NEG_m/ASL_m; the
  comparisons with memory (CMP m,m; TST m; BIT #mask,m) without a load into
  a register; IsLegalToFold/IsProfitableToFold as in MSP430. Three levels:
  (1) the Selection (the bulk), (2) the MIR pass `PDP11MemFold` (pre-RA,
  SSA) -- the cases split across the DAG nodes or created by the legalization
  (i32 by words), (3) `foldMemoryOperandImpl` (the spill slots as operands:
  `ADD 4(SP),R1`). The correctness limits (the model-dependent combinations
  of sec. 1.4 item 3 (a)-(e)) are excluded at FOUR levels [`СОГЛАСОВАНО`
  = agreed]: the
  TD (`Constraints = "$base = $base_wb, @earlyclobber $base_wb"`, the base
  class without PC, SP only in the push/pop variants), the selection (JMP/JSR
  only `(R)`, `X(R)`, `@X(R)`, the absolute and the relative; `MOV PC,...`
  only into a register), the verifier (`PDP11InstrInfo::isModelDependent` from
  `verifyInstruction` -- in every CodeGen test -- and, in a debug build, from
  `emitInstruction`), the MIR passes (`PDP11MemFold`, `PDP11AutoIncDec`,
  `PDP11CallFrameOpt`, `foldMemoryOperandImpl` ask the same predicate before
  every fold). The tests: `model-dependent-negative.ll`,
  `MC/PDP11/model-dependent-warn.s`. PC as a base -- only #, @#, rel, @rel;
  SP in the modes 2/4 -- only push/pop and the arguments.
- sec. 10 (the auto-increment/decrement): the LLVM 23 mechanisms (the
  indexed loads/stores ISD::PRE_INC/PRE_DEC/POST_INC/POST_DEC with the hooks
  getPreIndexedAddressParts/getPostIndexedAddressParts + the combiner
  CombineToPreIndexedLoadStore/CombineToPostIndexedLoadStore only after the
  legalization and inside one block; LSR via TTI getPreferredAddressingMode /
  isIndexedLoadLegal/isIndexedStoreLegal; NO common machine pass -- ARM/
  AArch64/RISCV LoadStoreOptimizer are the models; MSP430 has only POST_INC
  load i8/i16). The limits for the PDP-11: the DAG mechanism covers only
  LOAD/STORE while on the PDP-11 the auto-increment applies to ANY operand of
  ANY instruction; one block only; i32/i64 are split by words at the
  legalization. The proposed three-level scheme [`ПРЕДЛОЖЕНО` =
  proposed]: (1) TTI: AMK_
  PostIndexed for the loops; isIndexed*Legal true for POST_INC/PRE_DEC i8/
  i16; (2) the DAG: getPostIndexedAddressParts (+1/+2, loads and stores incl.
  extload/truncstore i8) and getPreIndexedAddressParts (-1/-2), a manual
  Select of the indexed load, the patterns post_store/pre_store («*p++ = x»,
  «x = *--p», the copy «MOV (R1)+,(R2)+»); (3) the MIR pass
  `PDP11AutoIncDec` (pre-RA, SSA, after ISel and PDP11MemFold; + a light
  post-RA version for the frame-lowering code): inside a BB folds `use (Rb)`
  ... `Rb' = ADD Rb,#size` into `(Rb)+` for ANY instruction, the chains
  `(Rb), 2(Rb)` + `ADD #4,Rb` into `(Rb)+,(Rb)+`; the checks: the access
  size = the step, no other uses of Rb between, no violation of sec. 1.4 item
  3, not SP/PC, the flags not live after the ADD; the models: ARMLoadStore
  Optimizer::MergeBaseUpdateLoadStore, AArch64LoadStoreOptimizer. (4) push/
  pop directly in FrameLowering / the argument passing.
- sec. 7.6 (the bool): the pass `optimizeCompareInstr` (`PDP11InstrInfo`)
  removes the TST when the flags are already set by the previous instruction
  (with the table of the flag effects of sec. 1.4 item 4); the fast cases of
  setcc: x<0 -> «MOV x,R; SXT R; NEG R», the unsigned < by C -> «CLR R; ADC
  R» (the decision on the representation: 0/1, SXT/COM cost the same).
- sec. 7.4: the atomics (a single-processor machine): ATOMIC_LOAD/STORE i16
  -> MOV; the RMW atomics i16 -> single RMW instructions where they exist
  (ADD, BIS, BIC, INC, DEC); the rest -- `__sync_*`; setMaxAtomicSizeInBits
  Supported(16).
- sec. 12: the branches; the SOB -> DEC+BNE replacement via BranchRelaxation
  (a future work; E3.11 chose the pass PDP11FormSOB after regalloc -- the
  relation to sec. 12 is recorded in `PDP11.md` sec. 20, E3.11).
- sec. 17: the tests of E4 (the names): memory: addr-modes, addr-deferred,
  rmw, rmw-i8, cmp-mem, autoinc, autodec, autoinc-negative; abi: cc-first-
  arg (= args-first), cc-stack-args (= args-stack), cc-return-i32/i64 (=
  cc-csr-by-ret/call), varargs (E5), sret, byval (= args-stack); frame:
  frame-sp-only/alloca-dynamic-fp/frame-pointer-all (= frame), spill-fold,
  call-frame-push; misc: atomics; safety: model-dependent-negative.
  The step list and the sizes: sec. 4.6 (the plan of E4); the candidates
  that are not steps: sec. 4.6.3.

### 4.3 What the E3 experience adds to the E4 plan (the pitfalls to expect)

- The fused BRCC_* exists until PDP11ExpandBRCC: the compare with memory
  (CMP m,r; TST m; BIT #mask,m) and the TST removal (optimizeCompareInstr)
  must be designed THROUGH the fused pseudo-terminator (the operands of
  BRCC_* are the compare's operands): a memory operand in BRCC_* means the
  fused form gets a `cgmem` operand (its size accounting in getInstSizeInBytes
  and in the byte counters of insertBranch/analyzeBranch, the relaxation's
  isBranchOffsetInRange -- all count the compare today); the TST removal is
  then "the compare form is dropped from the pseudo when the previous
  instruction sets the flags" -- inside the same pass or a pass before it,
  never as two separate instructions (sec. 2.7 rule 5).
- The RMW/fold passes are the first PDP11 MIR passes that run BEFORE regalloc
  (PDP11MemFold: pre-RA, SSA): they must respect the two-address rules (rule
  2), the PSW dependence (a load folded into a flag-chain instruction must
  not separate a producer from its consumer: MOV sets N/Z, a load MOV_rm
  too), the SP/libcall chain order (E3.9b: a load folded into an argument
  store inside a call frame...), the call frame size of the blocks (rule 12)
  and the model-dependent predicate (sec. 9.3). The hazard scanner needs new
  rules for the memory forms (the compare with memory: a load between...).
- The auto-increment forms define the base register: the `@earlyclobber`
  constraint (sec. 9.3) interacts with the register pairs/odd classes and
  with RegAllocFast at -O0 (the copies): a test with pressure at -O0/-O2 per
  form; the simulator needs the modes 2/4/3/5 (the e36-sim locate() knows the
  modes; the auto-increment/decrement semantics and the deferred modes must be
  modelled and self-tested on naked functions BEFORE the compiler change --
  the E3.10/E3.13 pattern).
- The MIR-pinned opcodes will shift again (rule 16): every new non-pseudo
  form after the pseudos... (the forms sort by name; the pseudos first).
- The -O2 output of the old tests WILL change (that is the point of E4): the
  asmcmp baselines are then "the changed functions = the BEFORE list" (the
  E3.10/E3.11 rehearsal tools: e3N-before.py / after.py); the tests whose
  deliberate lines pin "no memory operand" (byte-ops.ll's NOT-only "no other
  byte instruction", and-or-xor.ll, the E3.6 note "the E4 forms") will be
  edited deliberately.
- The Debug build of the user asserts where the Release + assertions build
  does not (the candidates 6, 7): every new shape is probed on both (the
  replay stand PHASE1; e3N-userdirect.py).

### 4.4 The user's open decisions (recorded, non-blocking)

1. The jump-table thresholds: the LLVM defaults (>= 4 cases, the density
   10 %); a target override is one `setMinimumJumpTableEntries` away.
2. The i16 loop class of sec. 8.1 (4..7, 12..14 -> the SOB loop): measured at
   E3.12, a chain would be shorter in a leaf function (shl #4: 9 words of the
   loop against 4 of a chain; the chain wins through n = 6 shl/sra, n = 5
   srl); the table of sec. 8.1 carries the customer's `"СОГЛАСОВАНО"` -- the
   user's decision (a small follow-up step if yes).
3. minsize never picks the libcall under this ABI (the cost function exists,
   shift-minsize-libcall.ll pins the loops) -- accepted or to be changed?
4. The libcall-based full product for mul.with.overflow.i16 without +mul (the
   honest fatal today) -- a candidate E4.
5. mul.fix (a fixed-point multiply): outside the spec -- to stay an honest
   fatal, or to be specified?
6. The i128 libcall names (the division): opted out at E3.1; a question for
   E7 (the runtime).
7. The libm f32/f64 and fenv names are in DefaultRuntimeLibcallImpls although
   sec. 15 does not describe them -- a question for E7.
8. The residual N-class of the SP/libcall ordering (not reproduced, guarded
   by the scan only) -- accept, or investigate?
9. The general HardwareLoops-like formation of SOB for the ordinary counted
   loops (sec. 12) -- not in E3; a candidate for a later stage.
10. The CPU tests cpu-vm1a.ll / cpu-lsi11-mxps.ll of sec. 17 are NOT separate
    files (sec. 2.10) -- accepted?
11. The Debug-vs-Release differences of the scheduler (the known 6): the
    tests tolerate both orders (the regions are not pinned or relaxed).

### 4.5 Knowingly not done after E3 -- the input for the next stages

| What | The state after E3.14 | The owner | Where described |
|---|---|---|---|
| **The comparisons / setcc / select:** the fast cases of setcc (x<0 -> SXT/NEG; the unsigned < by C -> CLR;ADC); optimizeCompareInstr (the TST removal) with getFlagEffects (the table of sec. 1.4 item 4); the constants of the arms rematerialized in the arm («mov #1 / clr» instead of "mov R3,R0; br"); the CSE of the compares (a comparison used as a value AND as a branch = two chains, cmp_val_both); the boolean expressions / fcmp as the condition of an i32/i64 select (diamonds per word on the 0/1 value); the narrow-condition wide select; the mask after a live-out copy of a boolean (one BIC); the i32/i64 switch at -O0 through the value diamond (the chain of E3.4 would be shorter: the builder's setcc is consumed by the i1 promotion before lowerWideBrcond); bit-test lowering of sparse switches (BTST) | the SELECT_cg diamonds / the chains; branching | E4 | sec. 7.6, sec. 1.4 item 4, the E3.5/E3.13 notes |
| **Memory operands and the addressing modes:** the RMW memory as an operand (ADD_rm..., the load/op/store today); the byte RMW in memory (CLRB/INCB/DECB/COMB/NEGB with a memory destination); CMPB/TSTB/BITB (a byte load goes to a register first); «CLR R; BISB mem,R» for zextload (2 bytes shorter; needs a pseudo with an inserter and a tied RMW form of BISB); the class "a mask after a boolean value" created by the op legalizer AFTER the last DAGCombine (the «and x, 1» of `store i1` of a comparison; the «and 255» of `zext (load i1)` under AssertZext): AssertZext is transparent for the DAG ISel -- a pre-ISel hook (PreprocessISelDAG) or a Custom action for the loads of i1 (the user's decision on the mechanism); the register patterns INC/DEC/CLR (deliberately not added in E2/E3); the full modes: X(R) with a symbolic offset, the deferred indirection @(R)+/@X(R), the auto-increment/decrement (the MIR passes PDP11MemFold / PDP11AutoIncDec / PDP11CallFrameOpt of sec. 9/10); folding a spill into an operand (foldMemoryOperandImpl); folding the copy of SP before the outgoing arguments (call-frame-push) | the register forms; the modes 0/1/6/27/37 | E4 | sec. 9, sec. 10, the E3.6/E3.2 notes |
| **The arithmetic -- the candidates:** the untied SHL16 pseudo costs an extra mov + a CSR where the source is dead (5 words against 3 of `add R,R`; the table jump avoids it by its own tied ASL_r); neg i32/i64 with a COM/INC chain ("0 - x" = the general SUB form with two «mov #0» and a copy); cttz i32/i64 with a single libcall (now ctpop((x-1) & ~x) wordwise with selects); the "word-constant" forms for mixed operands (`add i32 %a, (or (zext i16 %x), 0x10000)` = the general form with «mov #1»); dead loads at -O0; select over memory (the i32/i64 stack-passed arguments: the loads in the arms of the diamond instead of the addresses in registers -- DAGCombiner's simplifySelectOps folds the offsets into the select of the addresses: shouldSinkOperands or a target combine); the i16 loop class of sec. 8.1 vs a chain in a leaf function (sec. 4.4 item 2); the rotations i32/i64 and the two-operand funnel shifts (at -O2 the combiner turns rotl64(x, 3) into per-word i16 rotations; the variable rotl32 = two i32 shifts + or -> two loops / two «ashc»); the mulh division chains (MULHS/MULHU stay Expand: revisit the DAGCombine decision D1 of E3.8 with the instructions of E3.10); the memory form of MUL_PAIR and of DIV; the flag effects of MUL/DIV (getFlagEffects); the known-non-negative sdiv -> a `__udivhi3` libcall even at +eis (a target DAGCombine for UDIV/UREM/UDIVREM with SignBitIsZero operands -> DIVREM); «(x % 2^k) == 0» -> BIT instead of the division; the self-move «mov R1,R1» when the dividend is already in the odd lane (a peephole); the `mul (zext lo), (zext lo)` i32 created by the legalizer (not caught by combineWideMul -> `__mulsi3`); a target lowering of mul.fix (outside the spec); the quality of i128 (add128 = 124 words at -O2: "correctness, not quality") | generic / the current forms | E4 (candidates) | the step notes in git |
| **Atomics** (AtomicLoad/AtomicStore i16 -> MOV; the RMW atomics i16; `__sync_*`; setMaxAtomicSizeInBitsSupported(16)) | "Cannot select" | E4 | sec. 7.4 |
| **The jump table:** the PIC form (the table address materialized into a register «mov #tbl,R; add Ridx,R; jmp @R» + the Wrapper consumers for a table); the thresholds / minsize / optsize density (sec. 4.4 item 1) | the non-PIC form of the spec; the LLVM defaults | E7 (PIC); the user (the thresholds) | the E3.13 note |
| **The VLA with an alignment > 2** (a form "SP &= ~mask" is needed; now an honest fatal in LowerDYNAMIC_STACKALLOC) | a fatal | E4 (a candidate) / E5 | sec. 7.3 |
| **The SP/libcall ordering: the residual N-class** (a frame of one libcall opened inside another's before its own copy of SP) | not reproduced (7 shapes, 27 sequences); guarded by the N rule of the scan only | -- (sec. 4.4 item 8) | the E3.9b note |
| varargs (va_start/va_arg), tail calls, interrupt, SOB -> DEC+BNE via BranchRelaxation, the general HardwareLoops-like SOB formation | fatal / a normal call / the shift loops only | E5 / a later stage | sec. 7.7-7.9, sec. 12 |
| the calling conventions other than ccc/fastcc; inline asm with constraints; the FIS builtins (llvm.pdp11.fadd...) | fatal / an AsmPrinter error | E6 | sec. 13, sec. 11 |
| PIC/PIE (mode 67), lld, compiler-rt (the runtime for ALL the registered libcall names of sec. 15.2; for f64 only single is mentioned in sec. 15.1 -- a question for E7), DWARF | -- | E7 | sec. 14, sec. 15 |
| LLDB | -- | E8 | sec. 16 |
| C++ exceptions (invoke/landingpad/resume) | OUTSIDE THE SPEC'S SCOPE -- an honest fatal | -- (the customer's decision) | sec. 14.2 |
| **The permanent honest limits:** a frame > 64K (a hardware limit); mul.with.overflow.i16 without +mul (no full 16x16 product -- sec. 4.4 item 4); the division i128 (the names opted out); FPP/CIS/MMU (neither assembled nor decoded) | an honest fatal | -- | sec. 2.8 |

### 4.6 THE PLAN OF STAGE E4 (2027-01-02; APPROVED; not started)

> The frame of the stage (`PDP11.md` sec. 2): "the full addressing modes in
> CodeGen, RMW, the auto-increment/decrement (DAG + a MIR pass), the removal
> of the comparisons; the criterion -- the tests addressing/RMW/autoinc".
> The spec sections: 7.3, 7.5, 7.6, 9, 10, 12, 17 (the digest: sec. 4.2;
> the pitfalls: sec. 4.3). **The plan is written and APPROVED by the user
> (2027-01-02); the steps are NOT started; E4.1 begins only on the user's
> explicit instruction (the decisions: sec. 4.6.4).** The sizes follow the
> user's instruction of 2027-01-02: not too large a step (ONE feature per
> step -- the context of the implementation session must not swell), not
> too many steps.

#### 4.6.1 The rules of the stage (in addition to sec. 4.1 and sec. 2.7)

- **The size of a step: ONE feature, S or M** (S = about 150 lines of the
  target code at most, M = about 400; no L). A step that threatens to grow
  to twice its estimate stops at a correct intermediate state (a working
  feature or an honest diagnostic) and offers the SPLIT POINT marked in
  its entry (sec. 3.3). A step = the preparation session (the record
  `e4N-plan.md`: the facts with the anchors, the probes, the decisions,
  the recipe; about 500 lines at most) + the implementation session (the
  journal `e4N-progress.md`).
- **At -O0 nothing folds** (a fact of LLVM 23.1.7): a pattern that folds
  an interior chain-bearing node (a load) into the instruction it feeds
  goes through `OPC_CheckFoldableChainNode` ->
  `SelectionDAGISel::IsProfitableToFold` / `IsLegalToFold`
  (SelectionDAGISel.cpp:2418-2433); both return false at
  `CodeGenOptLevel::None`; at -O1+ a load folds into the root of its
  pattern when it has one use and no cycle results (the chains are
  validated by the common code). The "IsLegalToFold/IsProfitableToFold
  as in MSP430" of the spec sec. 9.1 are not target hooks any more
  (MSP430 does not override them). Consequences: the memory-operand forms
  of E4.1-E4.4 and E4.11 appear at -O1+ only; the register patterns of
  E4.1 and the patterns without an interior node (`(store 0, a)`) apply
  at every opt level; the -O0 CHECK blocks of the old tests stay
  unchanged by the folding steps; the new tests pin "-O0: the plain
  form" explicitly; the MIR-level steps state their own -O0 behaviour
  (DP9: the provisional choice and the mandatory re-asks -- sec. 4.6.4).
- **The output of the old tests changes ON PURPOSE** -- that is the point
  of the stage. The BEFORE list (WHICH functions are expected to change
  and WHY) is written down BEFORE the comparison; the BEFORE/AFTER stands
  are taken with the tools of E3.10/E3.11 (`e4N-before.py` /
  `-after.py`; the asm baseline `e27-replay-e314\`); every difference is
  READ; a function that became LONGER without a written reason is a
  defect.
- **The metric of the stage** (built at E4.1): `e4-size.py` -- the bytes
  of the code (the st_size of the function symbols of the assembled
  objects) of every positive test x {-O0,-O2} x both pipelines; the
  stage base on the E3.14 tools: `e4-size-base.txt`. Every step reports
  "before -> after" (the total and the per-file); an optimization step
  whose total did not get smaller is a question to the user.
- **The simulator executes ALL the test files on every step** (the old
  tests on their new code): the text checks pin a shape, the execution
  proves the folded forms. A new machine shape (a memory operand inside
  a flag chain, a base register updated by an instruction, a folded
  reload) gets a test with register pressure at -O0 and -O2 in both
  pipelines (the rules 5, 19, 21). The models of the new modes and
  instructions are self-tested on naked functions on the OLD tools
  BEFORE the compiler change (the E3.10/E3.13 pattern).
- **The scanners grow with the stage** (a rule that cannot fail by its
  own negative control is not a rule): the hazard scan -- the memory
  forms of the compares (E4.4), the Bcc after a non-compare producer
  (E4.5), the new chains (E4.6), the folded reloads (E4.12); the
  call-sequence scan -- revised at E4.13.
- **The volatile and atomic accesses are never folded** into an RMW or a
  memory-operand form (the number of the accesses is the semantics);
  each folding step has a counter-example section.
- **The model-dependent forms** (sec. 1.4 item 3): until E4.8 nothing can
  produce them (the modes 2-5 are not selected today); from E4.8 on the
  predicate + the verifier (every RUN line) + the AsmPrinter assert
  exist BEFORE the first producer (E4.9); every producer (the Selection,
  PDP11AutoIncDec, PDP11MemFold, PDP11CallFrameOpt,
  foldMemoryOperandImpl) asks the same predicate before every fold.
- **The common code**: ONE entry of `RuntimeLibcalls.td` in the stage --
  the atomic libcall names (E4.7: `LibCalls__sync` leaves
  `PDP11AtomicOptOut`, 3016-3021);
  nothing else is planned. A common-code step = the full rebuild, the
  extended run, the user's build with the tools (rule 20).
- **The directories**: `R:\etc\temp\opencode\e4N\` = E4.N (`e41\` ...
  `e414\`); this planning session: `e40\`. The tooling template of a
  step: `e314\` (sec. 5.2). The preserved tools of the previous step:
  `e4N\ctl<N-1>\bin\` (E4.1 keeps the tools of HEAD 64ff1726a748 as
  `e41\ctl314\bin\`).
- **Commits**: "PDP11 E4.N" by the user after every step; the plan commit
  ace4c2aba793 "PDP11 E4.0" (this file, README-EN.md, the lessons); the
  decisions of 2027-01-02 -- sec. 4.6.4.
- **The exit criterion of the stage**: the names of the spec sec. 17 for
  E4 exist as files and pass (E4.14; except call-frame-push.ll while DP5
  says no); `unsupported.ll` has no E4 owner left; the metric reported;
  the regression, the extended run, the user's build and the simulator
  as after E3.14.

#### 4.6.2 The steps (14; the dependencies; the sizes)

The blocks: **A. The memory operands** E4.1-E4.4 -> **B. The
comparisons** E4.5-E4.6 -> **C. The atomics** E4.7 -> **D. The
auto-increment/decrement** E4.8-E4.11 -> **E. The frame** E4.12-E4.13 ->
**F. The finalization** E4.14. The dependencies: E4.1 -> E4.2 -> E4.3,
E4.4, E4.7, E4.12; E4.4 -> E4.5 -> E4.6 (the flag table is shared);
E4.8 -> E4.9 -> E4.10, E4.11; E4.12 -> E4.13; all -> E4.14. The blocks B
and C do not depend on D and E (the user may reorder them). Common to
every step: the control build `LLVMPDP11CodeGen llc`, 0 warnings; the
opcode renumbering of the MIR pins (rule 16); the regression; the
fixation.

**E4.1 -- The one-operand instructions: INC/DEC/CLR in registers and the
one-operand RMW in memory [M]**
- The feature: (1) the register patterns `(add x, 1)` -> INC_r, `(sub x,
  1)` -> DEC_r, `(sub 0, x)` -> NEG_r, the zero value -> CLR_r (the list
  and the canonicalization of DAGCombiner -- by the probes; `~x` is COM_r
  since E3.2); (2) the memory RMW of sec. 9.1 at -O1+: `(store (add
  (load a:$dst), 1), a:$dst)` -> INC_m, `... (sub ... 1)` -> DEC_m,
  `(store 0, a)` -> CLR_m (a plain store -- every opt level), `(store
  (xor (load a:$dst), -1), a:$dst)` -> COM_m, `(store (sub 0, (load
  a:$dst)), a:$dst)` -> NEG_m; the candidates by the probes: ASL_m,
  ASR_m, SWAB_m. The forms INC_r/DEC_r/NEG_r and CLR_r exist without
  patterns (PDP11InstrCodeGen.td:811-813, 803-805); the loaded value
  must have the single use at -O1+ (the common rule above).
- The code: the class of the memory RMW form (no outs; ins cgmem:$dst;
  mayLoad + mayStore; Defs = [PSW]), the CodeGenToMC rows, the sizes --
  the helper `getMemOpBytes(MI, OpIdx)` (2 + 2 per extra word of the
  triple) for ALL the memory forms of the stage.
- The old tests: every `x + 1`, `x - 1`, `-x`, `x = 0` in a register at
  EVERY opt level (arith-i16, branches, pointers, i1/i8/i32/i64, the
  loops' counters «add #1,Rx» -> «inc Rx»); `(store 0, a)` -> CLR_m at
  every opt level; the memory RMW of the alloca/spilled variables at
  -O2; PDP11FormSOB already consumes DEC_r. The deliberate lines pinning
  «add #1» are edited (the list in the record BEFORE the edit).
- The tests: `rmw.ll` (NEW, generated; the one-operand section; the word
  counts in the header -- the load/op/store of 4-6 words against 1-2);
  the volatile counter-example; the pressure at -O0/-O2. The simulator:
  the memory RMW of INC/DEC/CLR/COM/NEG with the modes (R)/X(R)/@#A.
- The metric: `e4-size.py` + `e4-size-base.txt` (the E3.14 tools).

**E4.2 -- The two-operand instructions with a memory operand: the source
forms `_rm` and the RMW destination forms `_mr`/`_im` [M; the split
point: (a) the source forms | (b) the RMW destination]**
- The feature (the multiclass; the canon MSP430InstrInfo.td:489-497 --
  the same `addr:$dst` in the load and in the store): for ADD/SUB/BIS/
  BIC/XOR/AND/MOV: `_rm` = `(set GR16:$dst, (op (load addr:$src), x))`
  (the loaded operand is the tied one or the free one -- both orders for
  SUB/BIC); `_mr`/`_im` = `(store (op (load addr:$dst), x|imm),
  addr:$dst)`; the priority: a step of +-1 is INC_m/DEC_m (E4.1) over
  ADD_im; AND: `mem &= imm` -> BIC_im with the inverted mask
  (inv16imm_XFORM), `mem &= x` -> the pseudo AND_mr («com t,x; bic
  t,mem» by the inserter); XOR: «xor x,mem» is natural, `xor mem, imm` ->
  the pseudo (the inserter: «mov #imm,t; xor t,mem»); MOV_mm («mov
  (a),(b)», a word copy) -- by the probes. Only the plain i16 loads fold
  (never the extending, volatile or atomic ones).
- The code: the patterns, the CodeGenToMC rows, the sizes
  (getMemOpBytes); the probes: a may-alias store between the load and
  its use must stop the fold (the common legality -- the rule of sec.
  4.6.1).
- The old tests: at -O2 the loads fold into the arithmetic/logic
  everywhere; the "no memory operand" pins (byte-ops.ll,
  and-or-xor.ll -- the E3.6/E3.2 notes) are edited deliberately; at -O0
  nothing changes.
- The tests: `addr-modes.ll` (NEW: the matrix "every two-operand
  instruction x {r, i, m} x {r, m}" + the symbolic X(R); grows in E4.8,
  E4.9, E4.11), `rmw.ll` (+ the two-operand section: `+= -= |= &= ^=` by
  a register and by a constant, the pointer/global/alloca destinations,
  the volatile counter-example, the pressure). The simulator: ADD/SUB/
  BIS/BIC/XOR with a memory operand.

**E4.3 -- The byte RMW in memory (rmw-i8) [M]**
- The feature: `(truncstore (op (extload i8 a:$dst), x), a:$dst)` (the
  i8 values are promoted -- sext/zext/anyext loads) -> INCB_m/DECB_m/
  CLRB_m/COMB_m/NEGB_m/BISB (or) /BICB (and-not: a constant mask
  directly, a register through its inverted copy); the candidates ASLB_m,
  ASRB_m, RORB_m, ROLB_m; `c += x` (there is no ADDB) stays
  load/op/store -- the NOT lines.
- The second half (the split point): «CLR R; BISB mem,R» for zextload
  i8 (sec. 7.5; 1 word shorter than «movb; bic #177400») -- the tied
  RMW form of BISB with a register destination (`Constraints = "$dst =
  $src"`: the upper byte is preserved -- the "read-modify-write of the
  whole register" of sec. 7.5) or a pseudo with an inserter.
- The old tests: byte-ops.ll, i8.ll, i1.ll (the char arithmetic on
  memory at -O2); the zextload pins if the second half is done.
- The tests: `rmw-i8.ll` (NEW: the signed and the unsigned char, the odd
  addresses, the volatile counter-example, the pressure). The simulator:
  the byte RMW forms.

**E4.4 -- The comparisons with a memory operand (cmp-mem) [M; the split
point: (a) the word forms | (b) the byte forms]**
- The feature: the fused pseudo-terminators get the memory forms (the
  compare's operands are the operands of BRCC_*, sec. 4.3): BRCC_mr/rm
  («cmp mem,R» / «cmp R,mem»), BRCC_im («cmp #c,mem»), BRCC_m («tst
  mem»), BRBIT_im/rm («bit #mask,mem» / «bit R,mem»); the same compare
  operands inside SELECT_cg_* (the inserter passes them through); the
  forms CMP_mr/.../TST_m/BIT_im with Defs = [PSW] and no patterns.
- The sizes: the compare part of a BRCC_* = getMemOpBytes -- in
  getInstSizeInBytes, the byte counters of insertBranch/analyzeBranch/
  removeBranch, isBranchOffsetInRange, PDP11FormSOB's "body <= 62 words"
  (ONE helper everywhere).
- (b) The byte compares TSTB_m/CMPB_im/BITB_im for `(ldi8sx addr)`
  operands: eq/ne/lt/ge/le/gt are valid after a byte compare of
  sign-extended bytes; the unsigned ones only when both operands are
  known to be bytes (the known bits) -- the table in the record. The
  i32/i64 chains are not touched (their words are compared from
  registers by the inserter).
- The old tests (at -O2): branches.ll, cmp-branch.ll, i32.ll/i64.ll,
  pointers.ll.
- The tests: `cmp-mem.ll` (NEW: the word + the byte sections; the branch
  AND the value forms; the volatile counter-example; a compare with
  memory inside a call sequence -- rule 12; the pressure).

**E4.5 -- The removal of the redundant compares (sec. 7.6) [M]**
- The table `PDP11InstrInfo::getFlagEffects` (sec. 1.4 item 4): per
  opcode which of N/Z/V/C are set + the bits "the N/Z are those of
  TST(result)" (MOV, ADD, SUB, BIS, BIC, XOR, INC, DEC, COM, NEG, ASL,
  ASR, ROL, ROR, SWAB, ADC, SBC, TST, CMP, BIT) and "V is cleared" (MOV,
  CLR, COM, SWAB, BIC, BIS, BIT, TST, XOR). The authority: `PDP11.md`
  sec. 1.4 item 4 and the simulator's model (DP6: confirmed by the user).
- The removal in PDP11ExpandBRCC (the LAST pass; the physical registers;
  the compare stays the operands of the pseudo until then -- never two
  separate instructions, rule 5): BRCC_r «tst X» is dropped when the
  previous instruction of the same block defines exactly X, its flags
  are TST-like, and the Bcc does not read V (eq/ne by Z, mi/pl by N) or
  the producer clears V (lt/ge/le/gt). The generic hook
  `optimizeCompareInstr` (TargetInstrInfo.h:1841) serves the standalone
  compares -- none exist before the last pass; the choice is in the
  record.
- The consequences (every opt level): SOB is unaffected (PDP11FormSOB
  runs before and sees the fused form); «dec Rc; tst Rc; bne L» not
  formed into SOB becomes «dec Rc; bne L» (correct: DEC sets N/Z). The
  spill/reload copies (MOV) and the reloads (MOV_rm) are TST-like
  producers too -- the removal works at -O0.
- The scanners: the hazard rule (1) learns the Bcc after a non-compare
  producer; a MIR-level check (after `pdp11-expand-brcc`) proves "the
  producer defines the compared register" (`e45-scanbcc.py` + its
  control).
- The old tests: every «tst Rx» right after a MOV/ADD/SUB/INC/DEC/...
  (branches, cmp-branch, call, i32/i64, the SOB loops) -- at -O0 too.
- The tests: `cmp-remove.ll` (NEW name -- DP3; per producer class x
  {eq, ne, mi, pl, lt, ge, le, gt}; the negatives: MUL/DIV (CodeGen
  never reads their flags), a different register, a PSW-writing
  instruction in between; the pressure at -O0/-O2).

**E4.6 -- The fast cases of setcc: the value of a comparison without the
diamond (sec. 7.6) [M]**
- (a) The feature: the fast paths in LowerSETCC before the SELECT_cg
  diamond, ONE pseudo per sequence expanded in place after regalloc
  (the E3.10 pattern -- no copy or spill can get inside): `x < 0` ->
  «mov x,R; sxt R; neg R», `x >= 0` -> «mov x,R; sxt R; inc R», the
  unsigned `<`/`>=` by C -> «clr R; cmp a,b; adc R» / «mov #1,R; cmp
  a,b; sbc R» (CLR clears C -- it goes BEFORE the compare), `!= 0` ->
  «clr R; neg x; adc R» (when x is dead); the table "the case | the
  words | the diamond's words" in the record decides the final list.
- (b) The constants of the arms (the split point): a general select with
  constant arms materializes them IN the arms («mov #2» / «mov #3»),
  not before the compare («mov R3,R0; br»).
- The old tests (every opt level): branches.ll (the setcc/select
  sections), i1.ll, sext-zext.ll, i32.ll/i64.ll (the narrow folds
  against 0/-1).
- The tests: `setcc-fast.ll` (NEW name -- DP3): every fast case x {the
  value, a store, a call argument} x the pressure; the SPEC = the IR
  semantics.

**E4.7 -- The atomics: everything through libcalls (sec. 7.4; DP4) [M; the
split point: (a) the RMW family | (b) load/store/fence + i32/i64]**
- The decision (the user, 2027-01-02; DP4): the PDP-11 has no hardware
  means for the atomics -> EVERY atomic IR instruction is a call to the
  runtime (the implementation of the runtime -- E7); the backend emits no
  atomic code of its own; the stock libcalls where they fit, the own
  definitions where they do not. This replaces the proposal of the spec
  sec. 7.4 ("ATOMIC_LOAD/STORE i16 -> MOV; the RMW of i16 -- the single
  RMW instructions").
- The family (the agent's choice under DP4; the facts of the tree of LLVM
  23.1.7):
  (1) RMW/xchg/cmpxchg -- the stock family of libgcc `__sync_*_N`
  (`__sync_fetch_add_N`, `_sub_`, `_and_`, `_or_`, `_xor_`, `_nand_`,
  `_max_`, `_min_`, `_umax_`, `_umin_`, `__sync_lock_test_and_set_N`,
  `__sync_val_compare_and_swap_N`; N = 1, 2, 4, 8; the records
  RTLIB::SYNC_*, RuntimeLibcalls.td:422-437). It is emitted by the
  legalizer of LLVM itself when the action is Expand -- LegalizeDAG.cpp:
  4788-4825 for the legal types through RTLIB::getSYNC
  (TargetLoweringBase.cpp:853-889), LegalizeIntegerTypes.cpp:3448-3472
  (ExpandAtomic) for i32/i64 -- NO target code for the calls. No `order`
  argument: on a uniprocessor the ordering is a property of the compiler
  (the MMO), the runtime gains nothing from the argument, and every call
  saves a word against the family `__atomic_*_N` of the IR pass
  AtomicExpand, whose `order` is created as i32 (AtomicExpandPass.cpp:
  2084-2093; an upstream TODO for the targets with a 16-bit int) = two
  words per argument.
  (2) Load/store/fence -- the OWN definitions (no stock function exists
  without the order): `__pdp11_atomic_load_N(ptr)`,
  `__pdp11_atomic_store_N(ptr, val)`, `__pdp11_atomic_thread_fence()`;
  N = 1, 2, 4, 8. The names and the C prototypes are the contract for E7
  (fixed in the record of E4.7; the implementation is later).
- The mechanism: `setMaxAtomicSizeInBitsSupported(64)` (the IR pass leaves
  the sizes <= 64 to SelectionDAG: atomicSizeSupported,
  AtomicExpandPass.cpp:267-273); `setOperationAction(Expand)` for
  ATOMIC_SWAP / ATOMIC_LOAD_* / ATOMIC_CMP_SWAP at i8/i16 (and i32/i64);
  `Custom` for ATOMIC_LOAD / ATOMIC_STORE / ATOMIC_FENCE -> the own
  functions (LowerOperation / ReplaceNodeResults as the type legalizer
  asks -- the fact of the record; LowerCallTo with an ExternalSymbol --
  no RTLIB record); the success flag of cmpxchg -- the stock Expand of
  ATOMIC_CMP_SWAP_WITH_SUCCESS (TargetLoweringBase.cpp:1129); the RMW ops
  without a SYNC record (uincwrap, udecwrap, usubcond, usubsat) --
  `shouldExpandAtomicRMWInIR` -> CmpXChg (the stock IR loop, then (1)).
- ONE change of the common `RuntimeLibcalls.td`: `LibCalls__sync` leaves
  `PDP11AtomicOptOut` (3016-3021) -> the full rebuild, the extended run,
  the user's build with the tools (pitfall 5 of sec. 1).
- The honest fatal (the mechanism of the record): the unaligned atomics
  (the alignment < the size), i128, the floating-point RMW/cmpxchg --
  today they die as "Cannot select" (the IR pass leaves them silently:
  the `__atomic_*` libcalls are opted out).
- i8: the `_1` records (the user: all the sizes through libcall); the
  return of 4 words for i64 by the C ABI -- a probe; if it fails: the
  honest fatal for i64 and max = 32.
- `unsupported.ll`: the two ATOMIC sections removed; "no Cannot select"
  in the whole target after the step (sec. 2.8 is updated).
- The old tests: none by design (the atomic nodes are today's "Cannot
  select"); the renumbering only.
- The tests: `atomics.ll` (NEW: load/store/rmw (every IR op)/cmpxchg/
  fence x {monotonic, acquire, seq_cst, volatile} x {the result used,
  unused} x {i8, i16, i32}); the negative cases in `unsupported.ll`; the
  simulator: the libcalls emulated as the non-atomic operations.


**E4.8 -- The model-dependent safety net + the forms of the
auto-increment/decrement [M]**
- The predicate `PDP11InstrInfo::isModelDependent(const MachineInstr&)`
  (sec. 1.4 item 3 (a)-(e); before RA "the same vreg or its copy", after
  RA the physical registers; from the cgmem triples and the register
  operands) -- called from `verifyInstruction` (the MachineVerifier =
  every RUN line of every CodeGen test) and from
  `PDP11AsmPrinter::emitInstruction` (an assert on the lowered MCInst
  through the existing `PDP11MCChecks::findModelDependent` -- the last
  line of defence of the user's Debug build).
- The TD: the operands `cgmem_pi/_pd/_pii/_pdi` (the modes 2/4/3/5); the
  base register + the tied def `Constraints = "$base = $base_wb,
  @earlyclobber $base_wb"` (the ARM canon); the base class without PC
  and SP (SP only in the push/pop variants whose other operand class
  has no SP); a multiclass generates the forms ONLY for the (src, dst)
  classes the producers create in E4.9/E4.11/E4.13: the loads/stores
  MOV/MOVB (incl. the copy «mov (R1)+,(R2)+»), ONE auto operand of "any
  instruction" for the pass (ADD/SUB/BIS/BIC/XOR, the compare of
  BRCC_*, INC/DEC/...); the names follow the matrix notation of sec. 9.1
  (r/i/m/pi/pd/pii/pdi).
- The sizes (getMemOpBytes), the MCInstLower (the def `$base_wb` is not
  encoded: the mode carries it), the renumbering.
- NOTHING produces the forms yet: the regression is byte-identical.
- The tests: `model-dependent-negative.ll` (NEW: the MIR bodies with the
  offending forms (a)-(e) -- the verifier's diagnostics; the valid forms
  pass; the IR scenario `*p++ = p` stays plain today), a positive
  section of `addr-modes.ll` (MIR-level).

**E4.9 -- The MIR pass PDP11AutoIncDec: any instruction, one block [M;
the split point: (a) the loads/stores | (b) any instruction + the word
chains]**
- The feature (sec. 10.4 level 3): pre-RA, in SSA, right after ISel
  (the legacy hook addMachineSSAOptimization/addPreRegAlloc,
  TargetPassConfig.h:369/383; the new PM -- the corresponding hook; the
  choice in the record): inside one block a use of the base `Rb` in a
  memory operand `(Rb)` + `Rb' = ADD Rb,#size` (ADD_ir/INC_r/DEC_r) ->
  the form `_pi` (the instruction defines Rb', the ADD is erased); the
  symmetric `Rb' = SUB Rb,#size` ... a use of `(Rb')` -> `-(Rb)` (`_pd`);
  (b) the chains `(Rb), 2(Rb)` + `ADD #4,Rb` -> `(Rb)+,(Rb)+` (the i32
  words) and the copy `MOV (R1)+,(R2)+`.
- The opt level (DP9): the provisional choice -- the pass runs at -O1+
  (the precedent of the ARM/AArch64 load-store optimizers); MANDATORY: the
  re-ask with the detailed description in the preparation record of E4.9
  (sec. 4.6.4).
- The checks: the access size = the step (a byte instruction: 1, a word:
  2); the base has no other use after the instruction; no PSW reader
  between the ADD and the next PSW producer (the chains ADC/SBC/ROL/ROR/
  SXT read the flags of an ADD -- rule 5); not SP/PC; the
  model-dependent predicate (the base in another operand of the same
  instruction -- case (a)); the two-address rules 2/6 (the def is a NEW
  vreg).
- The models: ARMLoadStoreOptimizer::MergeBaseUpdateLoadStore,
  AArch64LoadStoreOptimizer::findMatchingUpdateInsnForward/Backward
  (the anchors in the record). The shapes without LSR: the straight-line
  `*p++`/`*--p`, the do-while bodies (the access and the increment in
  one block), the field walks; the `for`/`while` loops with the
  increment in the latch -- E4.10.
- The tests: `autoinc.ll`, `autodec.ll` (NEW), `autoinc-negative.ll`
  (NEW: the base in both operands (`*p++ = p`), the flags of the
  increment used by a compare, the other uses of the base, the byte/word
  size mismatch, SP as the base), the pass test `autoinc-pass.mir` (NEW;
  the input/output MIR; DP3); the pressure at -O0/-O2 (the copies of
  RegAllocFast). The simulator: the modes 2/4 for ANY operand (the base
  updated by the instruction; the byte step 1; SP/PC always 2) -- the
  self-test on naked functions on the OLD tools BEFORE the compiler
  change.
- The old tests: the pointer walks in one block (pointers.ll,
  args-stack.ll, byval, frame-value.ll) -- the BEFORE list by the probes.

**E4.10 -- The LSR hints (TTI): the auto-increment in loops [M; the split
point: (a) AMK_PostIndexed | (b) AMK_PreIndexed (the descending loops)]**
- The feature (sec. 10.4 level 1): `PDP11TTIImpl`:
  getPreferredAddressingMode -> AMK_PostIndexed (AMK_PreIndexed for the
  descending loops -- by the facts of LSR: LoopStrengthReduce.cpp:
  1445-1471, 3779, 3969); isIndexedLoadLegal/isIndexedStoreLegal = true
  for POST_INC/PRE_DEC i8/i16 (TargetTransformInfo.h:1893-1896 -- LSR
  asks them itself: LoopStrengthReduce.cpp:1461, 3969); the cost hooks
  LSR asks (the facts); the consumer is the pass of E4.9.
- The probes FIRST (a private build; the record holds the IR dumps): how
  LSR makes a use post-inc and whether the shape "the increment right
  after the access, in the same block" appears WITHOUT the DAG indexed
  mechanism. If it does not -- the reserve R1 becomes a step (DP2).
- The old tests: EVERY loop with an array access or a pointer arithmetic
  at -O2 (branches, call, pointers, i32/i64, the shift loops) -- the
  largest BEFORE list of the stage; every difference is READ; the total
  bytes (the metric) must not grow.
- The tests: `autoinc.ll`/`autodec.ll` (+ the loops: the sum of an array
  i8/i16/i32, the strcpy/memcpy/strlen shapes, the reverse traversal);
  the CPU equivalence by diff.

**E4.11 -- The deferred indirection (addr-deferred): @X(R), @A, @(R)+,
@-(R) [M]**
- The feature (sec. 9.1): `SelectAddrDeferred` -- the ComplexPattern for
  the loads/stores whose address is a LOAD of a pointer with the single
  use as that address: `(load (load X(R)))` -> the mode 7, `(load (load
  @#A))` -> the mode 77 (`@A`); both the loads and the stores (the
  operand is the triple (7|77, base, disp)); the volatile/atomic inner
  loads are never folded; with the auto-increment: `@(R)+` (the mode 3)
  / `@-(R)` (the mode 5) -- a walk over a table of pointers (the manual
  Select of `load (load R)` + the increment, or the pass's deferred
  pattern -- the facts); the predicate of E4.8.
- The pitfall: the folded instruction reads TWO locations but carries
  ONE MMO -> a conservative MMO (it may alias everything), otherwise the
  scheduler at -O2 may move a store to the pointer slot across it; the
  test "an access through a pointer in memory, then a store to that
  slot".
- The simulator: the double indirection of the modes 7/77/3/5 (a pointer
  in memory, the .rodata and the globals as the pointer tables) -- the
  self-test on the OLD tools.
- The tests: `addr-deferred.ll` (NEW: the pointer loads/stores, the
  table of pointers, the globals, the volatile and the multi-use
  counter-examples, the scheduler pitfall); `addr-modes.ll` (the static
  matrix complete: 0/1/6/7/27/37/77).
- The old tests: at -O2 the loads through a pointer in memory
  (args-stack.ll, pointers.ll, globals-access.ll, frame-value.ll).

**E4.12 -- The folding beyond the Selection: the spill slots as operands
(spill-fold) + PDP11MemFold [M]**
- (a) The certain part (sec. 9.2 level 3): the standard RA interface
  `foldMemoryOperand` / `foldMemoryOperandImpl` (TargetInstrInfo.h:1269,
  1457-1470): a reload of a spilled vreg folds into the source memory
  operand of any instruction with a `_rm` form; a reload + a store of
  the same slot around a two-address instruction -> the RMW form on the
  slot («ADD 4(SP),R1»); the restrictions: ONE memory operand per
  instruction, the model-dependent predicate, the BRCC_* compare
  operands (expanded after RA) are not folded, the reloads that feed the
  inserter chains are not folded (rule 5) -- the facts in the record.
- (b) `PDP11MemFold` (pre-RA, in SSA; sec. 9.2 level 2) -- NOT written by
  default (DP7, sec. 4.6.4): ONLY what the probes prove is left after
  the Selection: the word-wise RMW of i32/i64 in memory («inc (R); adc
  2(R)», «add #imm,(R); adc 2(R)», the neg chain -- the one-operand
  memory forms ADC_m/SBC_m), a single-use load that the Selection did
  not fold; the pass is written only for the shapes found.
- The tests: `spill-fold.ll` (NEW: the pressure at -O0/-O2 around every
  foldable instruction; the MIR after the RA; the two-address RMW on a
  slot), i32.ll/i64.ll (+ the memory RMW sections if (b)).
- The old tests: the functions with spills at -O0/-O2 -- a large BEFORE
  list; the hazard scan: the folded reload is still a MOV (it sets N/Z
  and not C) -- a test with pressure for the chains by N.

**E4.13 -- The call frame: the copy of SP folded (call-frame) [S]**
- (a) The certain part (every opt level): the copy of SP before the
  outgoing arguments («mov SP,Rt; mov x,N(Rt)», LowerCall,
  PDP11ISelLowering.cpp:754-763) folds into «mov x,N(SP)» -- the
  physical SP as the base inside the frame (the chain keeps the stores
  inside CALLSEQ); in a function with a VLA the copy stays (the frame is
  not reserved there); -1 word per call site with stack arguments. The
  call-sequence scan is revised: an SP-relative argument store inside
  the frame is legal by design; the E3.9b rule (a copy of SP taken
  INSIDE a frame) stays forbidden.
- (b) The push/pop form (sec. 7.3 phase 2 -- a PROPOSAL of the spec) --
  NOT DONE for now (the user's decision of 2027-01-02, DP5). MANDATORY
  before the step: the agent re-asks with a detailed description of what
  and why (sec. 4.6.4). If the user declines again: the step is (a)
  only, the name call-frame-push.ll (sec. 17) is not created. If not:
  the step grows to M -- the pass PDP11CallFrameOpt (the model: the X86
  pass of the same purpose): the stores of the outgoing arguments ->
  «mov x,-(SP)» in the argument order; the cleanup «tst (SP)+» (2 bytes)
  / «cmp (SP)+,(SP)+» (4) / «add #n,SP»; the FrameIndex offsets after
  the pushes inside the frame; implemented ONLY for the argument counts
  where it is shorter than (a) by the measured words (the table in the
  record); the prologue n=4 «cmp -(SP),-(SP)» (the proposal of sec.
  7.3) -- by the sizes.
- The tests: call.ll, args-stack.ll, select-call.ll, vla-call.ll (the VLA
  functions keep the copy), cc-csr-by-ret.ll; `call-frame-push.ll` (NEW)
  only if (b) is re-opened.
- The old tests: EVERY function with a call -- together with E4.10 the
  largest BEFORE list; the simulator on everything (the calls are the
  heart of the ABI).

**E4.14 -- The finalization of E4 [M]**
- The review of the spec sec. 17 names against the files (the table
  "the name -> the file", incl. the abi/frame names already covered:
  cc-first-arg = args-first.ll, cc-stack-args/byval = args-stack.ll,
  cc-return-i32/i64 = cc-csr-by-ret.ll/call.ll, frame-sp-only/
  alloca-dynamic-fp/frame-pointer-all = frame.ll) -- as E3.14 did for
  E3; the matrix of `addr-modes.ll` complete; `unsupported.ll` without
  an E4 owner; the stage metric (before -> after); the extended run; the
  user's build replay; the simulator on all; the residue -> sec. 4.5 for
  E5+; this file: sec. 2 "what is built" for E4, sec. 3 for E4.

#### 4.6.3 The reserve (the candidates -- NOT steps; by the user's decision)

Each item becomes a step only by the user's decision, inserted before
E4.14:

- R1. The DAG indexed loads/stores (sec. 10.4 level 2:
  getPostIndexedAddressParts/getPreIndexedAddressParts,
  TargetLowering.h:4128-4138; the manual Select; the TD
  post_store/pre_store, TargetSelectionDAG.td:1613-1665) -- the spec's
  proposal; skipped in favour of the MIR pass (DP2) unless the E4.10
  probes show LSR does not form the shapes without it.
- R2. «CLR R; BISB mem,R» (zextload i8) and the class "a mask after a
  boolean value" created by the op legalizer (the «and x, 1» of `store
  i1` of a comparison, the «and 255» of `zext (load i1)`): a pre-ISel
  hook (PreprocessISelDAG) or a Custom action for the i1 loads -- if
  not done inside E4.3.
- R3. The value of a comparison, part 2: the CSE of a compare used as a
  value AND as a branch (cmp_val_both); the boolean/fcmp/narrow
  condition of an i32/i64 select; the i32/i64 switch at -O0 through the
  value diamond; the bit test (BTST) of sparse switches.
- R4. The EIS memory forms: MUL_PAIR and DIV with a memory source.
- R5. The small arithmetic forms: neg i32/i64 (by the sizes), the
  untied SHL16 pseudo (a mov + a CSR where the source is dead), the
  "word-constant" forms of mixed operands, «(x % 2^k) == 0» -> BIT,
  the known-non-negative sdiv -> `__udivhi3` at +eis, the self-move
  «mov R1,R1» of DIV, `mul (zext lo), (zext lo)` i32 -> combineWideMul,
  cttz i32/i64 by a single libcall, dead loads at -O0, select over
  memory (shouldSinkOperands).
- R6. The rotations i32/i64 and the two-operand funnel shifts.
- R7. The mulh division chains (MULHS/MULHU at +mul; the decision D1 of
  E3.8 revisited).
- R8. The libcall-based full product for mul.with.overflow.i16 without
  +mul (`__mulsi3`): closes one of the "permanent honest limits" (sec.
  4.4 item 4).
- R9. The VLA with an alignment > 2 (the honest fatal today) -- E4 or
  E5 (DP8).
- R10. The general HardwareLoops-like SOB formation and SOB -> DEC+BNE
  via BranchRelaxation (sec. 12) -- a later stage (sec. 4.4 item 9).
- R11. The RMW/memory-operand forms at -O0 by a manual Select (the
  target's `Select()` for ISD::STORE against the common -O0 rule of sec.
  4.6.1).
- Not a candidate: mul.fix (outside the spec, sec. 4.4 item 5), the
  exceptions, the i128 division names (E7).

#### 4.6.4 The decision points -- RESOLVED 2027-01-02

The user's answers of 2027-01-02: DP1, DP4, DP5, DP6 -- the user's
decisions; DP2, DP3, DP7, DP9 -- delegated to the agent; DP8 -- not
answered. The same decisions, in Russian -- `PDP11.md` sec. 20 (the row
of 2027-01-02).

- DP1. **The plan is APPROVED by the user** as written (no merges, no
  drops, no reorder); the plan commit: ace4c2aba793 "PDP11 E4.0".
- DP2. **The agent's choice (by the user's delegation): the DAG indexed
  level is skipped** -- R1 stays in the reserve. The reasons: the MIR
  pass of E4.9 forms the same shapes for ANY instruction without the TD
  forms, the indexed actions of the legalizer and the growth of
  SelectAddr (about three times less code); the spec itself marks the
  three-level scheme as a proposal. The return condition: the probes of
  E4.10 show that LSR does not create "the increment right after the
  access, in the same block" -> R1 becomes a step by the user's decision.
- DP3. **The agent's choice: the three names are accepted as proposed**
  -- cmp-remove.ll, setcc-fast.ll, autoinc-pass.mir: the style of sec. 17
  (the lower case, a hyphen, the feature; `.mir` for a MIR pass as the
  existing shift-sob-form.mir); no collision with the names of sec. 17
  and the 58 files. The name call-frame-push.ll (sec. 17) is not used
  while E4.13(b) is dropped (DP5).
- DP4. **The user's decision: ALL the atomics through libcalls** (the
  PDP-11 has no hardware means for them); the stock libcalls where they
  fit, the own definitions where they do not; the implementation of the
  runtime -- later (E7). The design -- the entry of E4.7 (the family
  `__sync_*_N` + the own load/store/fence).
- DP5. **The user's decision: the push/pop form of the arguments
  (E4.13(b)) is NOT done for now**; E4.13 = part (a) only (the copy of SP
  folded). MANDATORY before E4.13: the agent re-asks with a detailed
  description of what and why (the words saved per the number of the
  arguments; the risks: the frame offsets after the pushes, the
  call-sequence scan).
- DP6. **The user's statement: COM sets N by bit 15 of the result (bit 7
  for COMB), Z by zero, V = 0 always, C = 1 always -- exactly what the
  spec sec. 1.4 item 4 says and the simulator models; no error to fix.**
  The "C <- 0" of the DEC handbook does not describe this machine. The
  table of E4.5 (getFlagEffects) takes exactly these values; the TST
  removal reads N/Z/V only.
- DP7. **The agent's choice: PDP11MemFold is NOT written unless the probes
  of E4.12 prove a residue**: after E4.12(a) the corpus of the regression
  and the tests of the spec is scanned for the shapes of E4.12(b); the
  pass is written only for the shapes found (at least one site in the
  tests of the target, or a measurable share of the instructions of the
  corpus); otherwise the probe is recorded and (b) is skipped.
- DP8. NOT DECIDED (the user did not answer; non-blocking): the items of
  the reserve remain the candidates; the owner of R9 (E4 or E5) is open
  until the user's decision.
- DP9. **The user's instruction: to re-ask before it is needed, with a
  detailed description of what and why.** The provisional choice of the
  agent (to be confirmed at the re-asks): (1) to accept the rule of LLVM
  23 -- at -O0 nothing folds; no R11; (2) the MIR passes (E4.9, E4.12)
  at -O1+ (the precedent of the ARM/AArch64 load-store optimizers). The
  re-asks are MANDATORY: part (1) -- in the preparation record of E4.1
  (the first step where the -O0 behaviour is visible: the memory RMW
  forms do not appear at -O0); part (2) -- in the preparation record of
  E4.9.


#### 4.6.5 The status table (updated by the fixation of every step)

| The step | The status | The commit | The deviations from the plan |
|---|---|---|---|
| E4.1 | not started | -- | -- |
| E4.2 | not started | -- | -- |
| E4.3 | not started | -- | -- |
| E4.4 | not started | -- | -- |
| E4.5 | not started | -- | -- |
| E4.6 | not started | -- | -- |
| E4.7 | not started | -- | the design by DP4 (sec. 4.6.4) |
| E4.8 | not started | -- | -- |
| E4.9 | not started | -- | -- |
| E4.10 | not started | -- | -- |
| E4.11 | not started | -- | -- |
| E4.12 | not started | -- | (b) only by the probes (DP7) |
| E4.13 | not started | -- | (b) dropped for now (DP5) |
| E4.14 | not started | -- | -- |

---

## 5. SESSION CONTROL

### 5.1 The working documents, the EOL and the file style

- The files to read and to update: this one (the status),
  `llvm/lib/Target/PDP11/README-EN.md` (a brief state and the pointers) and
  `PDP11-LESSONS-EN.md` (the lessons; NEW lessons are APPENDED -- the numbers
  are referenced from everywhere). They are ASCII; the only non-ASCII
  characters are verbatim Russian fragments of the target's diagnostics,
  always inside backticks. The Russian originals `PDP11-STATE.md` and the
  target `README.md` are frozen (the state of 2026-12-17, E3.3 done):
  read-only, for resolving ambiguities only. `PDP11.md` (the spec) stays
  Russian: a sec. 20 row per step is appended in Russian with the `edit`
  tool (byte-exact on Cyrillic; the UTF-8 patchers `e26-patch.ps1` /
  `e33-patch2.ps1` remain as a fallback).
- The EOL of the working copies: `PDP11-STATE-EN.md` and `PDP11-LESSONS-EN.md`
  -- CRLF; `README-EN.md` and `PDP11.md` -- LF; in the target sources
  `PDP11ISelLowering.cpp`, `AsmParser/PDP11AsmParser.cpp` and
  `MCTargetDesc/PDP11InstPrinter.cpp` are CRLF, the rest are LF
  (`MCTargetDesc/PDP11AsmBackend.cpp` is mixed); git has
  `core.autocrlf=true` (LF in the index), so `git checkout -- <file>` and
  `git stash pop` re-create the working copies with CRLF: check `git ls-files
  --eol` before editing and run `fixa-check.py <files>` after (it knows the
  CRLF list; a false "PROBLEMS FOUND" for an unlisted CRLF file means the
  list, not the file). The patchers write the DECLARED EOL per file.
- The new lines of the sources and the tests: <= 80 columns (the generated
  CHECK/RUN lines may exceed), no tabs, no trailing spaces, the comments in
  Russian (the target sources and the tests) or English (this file, the
  lessons, README-EN.md). No clang-format by the agent -- the user formats.

### 5.2 The tools (`R:\etc\temp\opencode\`)

The root scripts in use (the older ones of the root -- e25..e36, fixa/fixb/
fixc -- are historical):
- `fbuild.cmd <targets>` -- the control build (vcvars64 + cmake);
  `cfg-check.cmd` -- the reconfiguration; `pdp11-cmake-check\bin\llvm-lit.cmd`
  -- lit; `e31-user-build.cmd` / `e32-user-build.cmd` -- the user's build.
- `e27-user-replay.ps1 -Bin <bin> -Tag <name>` -- the replay stand: PHASE1 --
  every RUN line of CodeGen/PDP11 with the binaries of the build under test
  (FileCheck/not/split-file/count/diff -- the control infrastructure);
  PHASE2 -- byte-for-byte against the control build (-O0/-O2 x both
  pipelines, the asm and the object via llvm-mc); rc = 1 on any difference;
  the outputs `e27-replay-<tag>\*.ctl.s` = the asm baseline for the next
  step. `e27-user-replay-dir.ps1 -Bin -Dir -Tag` -- any lit directory.
- `e32-reg9.ps1 -Tag <log> -Base <base>` -- the 9 paths (use its summary and
  its Unsupported-name comparison only); `e33-regcmp.ps1 -Base -Now` (the
  Unsupported lists); `e39-regv.ps1 -Tag <name>v -Base <base>` -- the PASS
  names (a second run with lit -v); `fixa-ext.ps1 -Tag` -- the extended run
  (the paths `e31-ext-paths.txt`).
- `e31-sweep.ps1 [-Dir] [-Skip]` -- the sweep;
  `e312\e312-scan-hazard-all.ps1` -- the hazard scanner (the controls
  `e311\probe\hazardctl`, `hazardctl2`, `e312\probe\hazardctl3`);
  `e39b\e39b-scanall.ps1 [-Old]` -- the call-sequence scan
  (`e39b-scanasm.py`, `e39b-scanseq.py` in the same directory).
- `e39-asmcmp.py --old <replay dir> [--diffs N]` -- the asm of every test
  against the stand's outputs, per function (the per-function diff of two
  asm files: `fixa-fndiff.py`; one function against its pinned lines:
  `e25fix-fncmp.py`; ONE function re-pinned by the autogenerator:
  `e25fix-repin.py --test --fn --prefix`).
- `fixa-check.py <files>` -- the byte check after edits (the strict UTF-8,
  BOM/NUL/U+FFFD, the EOL style, every line outside the hunks byte-identical
  to HEAD); `e3N-fixacheck.cmd` -- the file list of the step.
- The CHECK/OPT autogeneration by `update_llc_test_checks.py`:
  `fixa-gen.py --test` (the `-stop-after` RUN lines hidden and restored),
  `e33-gen.ps1 -Draft -Out`, `e33-assemble.ps1` (a test from the draft, the
  autogeneration and the MIR/OBJ snippets); `e33-utc-check.ps1 -Test`.
- The probes and the dumps: `e314-probe.py --file <probe> --tag <t> [--bin
  <dir>] [--only <substr>] [--nosave]` -- the probe matrix (every ";--- name"
  section of `e314\probe\<file>.ll` x -O0/-O2 x both pipelines x {default,
  +eis} with the verifier: OK + the words and the libcalls / F: the fatal /
  X: a crash); `fixa-probe.py --in <probe.ll> [--levels O0,O1,O2,O3] [--asm]`
  (the same idea of the E2.5-fix time); `fixb-run.py` (llc with the captured
  output: rc + the kinds of diagnostics); `fixb-mir.py --in <file>
  [--stop-after <pass> | --run-pass a,b] [--grep <regex>]` -- the MIR after
  a pass (the block headers WITH their attributes + the instructions);
  `fixb-bisect.ps1 -In -Passes` (a bisection by -stop-after); `e32-show.ps1
  -Opt O0|O2 [-NewPm] [-Only <function>]` -- a test's asm without the
  directives; `e35-dag.py` / `e36-dag.py` -- the DAG
  sections (`-debug-only=isel`) of a build per function; `e33-mir.ps1` /
  `e33-dumps.ps1` (`-print-after-all`); `e33-fc.ps1 -Test` -- the FileCheck
  diagnostics of one RUN line; `fixa-lit.ps1 -Test [-V]` / `e33-lit1.ps1` --
  one lit test; `e314-runrun.py <test.ll> [--bin] [--only] [-q]` -- the RUN
  lines of a test outside lit (`diff` emulated); `en-check.ps1 -Check -InFile`
  -- the ASCII/line statistics of a text file; `headings.ps1 -Path <md>` --
  the numbered headings of an md file (the console mangles Cyrillic: for
  orientation only; read the text with the read tool).
- The simulator: sec. 5.5.

The per-step directories `e3N\` (the template for a new step = the previous
one; the E3.14 set -- `e314\`):
- `<step>-plan.md` -- the preparation record (the facts F with the anchors in
  the code and the probes, the decisions D, the edits by file, the tests, the
  recipe V1..Vn, the fixation checklist, the decision points); `<step>-
  progress.md` -- the journal of the implementation session (where the two
  differ, the progress wins).
- `<step>-table.py` -- THE TABLE of the test functions (the IR + the
  simulator SPEC + the reference semantics in one file) -> `<step>-mkstage.py`
  (the stage source with the Russian header, `stage\<test>.src.ll`) ->
  `<step>-mktest.py [--bin] [--out] [--tree]` (the test from the REAL dumps
  of the new build: the RUN lines, CHECK/OPT/OBJ/MIR blocks; the scratch copy
  in `stage\rehearsal\` must be byte-identical to the tree copy).
- `<step>-apply.py --go [--diff <f>]` -- THE SOURCE OF TRUTH of the source
  edits (anchor-exact, every anchor once, the declared EOL per file, `--dir
  <copy>` = a dry run) + `<step>-reapply.ps1` (git checkout of the edited
  files + the patcher + the .obj delete + the build -- after every fix of the
  patcher or of the sources) + `<step>-sync.py [--go]` (the patcher on a
  fresh HEAD copy == the tree).
- `<step>-sim.py` -- the simulator layer of the step (+ `<step>-seq.py` = the
  table of the instruction sequences, `<step>-mkselftest.py` = the self-test
  on naked functions on the OLD tools, `<step>-simall.py <log> <files...>
  [--bin] [--old]` = N files x 4 configurations).
- `<step>-regall.ps1` -- the regression recipe in one run (the log
  `<step>-regall.log`); `<step>-litfail.py [--old]` -- the negative control;
  `<step>-userdirect.py [--bin]` -- the direct compiles on the user's build
  (the asm and the MIR after ISel, -O0/-O1/-O2 x both pipelines x {default,
  +eis} == the control build).
- `<step>-renum.py` (+ `<step>-enum.py` / `-enumcmp.py`: the opcode enum from
  the build's GenInstrInfo.inc) -- the MIR pins of the old tests; `<step>-
  before.py` / `<step>-after.py` -- the BEFORE/AFTER stands of the old tests
  (the changed functions = the BEFORE list); `<step>-updold.py` -- the blocks
  of the changed functions of the old tests regenerated from the dumps.
- `<step>-tdcheck.py` -- the private TableGen run of the preparation;
  `<step>-mkpriv.py` + `priv\bin\` -- the private build from COPIES (E3.7-E3.9:
  the whole step rehearsed before the tree was touched).
- `<step>-fixstate.py --go` -- the fixation of the state documents (the
  anchor-exact edits of the 4 documents; `--go` applies) + `<step>-refix.ps1`
  (the same from the HEAD copies after a checkout) + `<step>-fixacheck.cmd`
  (the byte check of all the edited files); `<step>-append-row.py` -- the
  PDP11.md sec. 20 row.
- `ctl<N-1>\bin\` -- THE PRESERVED TOOLS OF THE PREVIOUS STEP (the `--old`
  side).
- No backups to `C:\Users\...` any more (the user's instruction of E3.14);
  the old backup directories there are historical.

### 5.3 The user's build (Debug + assertions, clang64, shared libraries)

The stand of sec. 5.2 after `e31-user-build.cmd` / `e32-user-build.cmd`;
then `<step>-userdirect.py` (the direct compiles of the new/changed tests)
and the simulator `--bin D:\dev\llvm\llvm-aipdp11-debug\bin`. At E3.14:
the build (e31-user-build.cmd): 17 steps, 0 warnings, 0 errors. The stand:
PHASE1 740/740 RUN lines in 57 tests; PHASE2 204 variants = 190 identical +
8 "both refuse" (the diagnostic files on the default CPU) + 6 differences =
the known 6 -- the three new tests byte-identical. The direct compiles
(e314-userdirect.py): 84/84. The simulator (--bin): 778 984 cases, 0
mismatches. The asm baseline for the next step: `e27-replay-e314\`.
Byte-for-byte agreement with the control build can be promised only for the
code without the scheduler's freedom: the KNOWN differences are the ORDER of
independent instructions at -O2 (the common scheduler gives a different order
in Debug/clang64 and Release/MSVC; within each build it is deterministic and
both orders are correct -- the simulator proves it on EACH build's own
objects; the pinned lines of the tests tolerate both orders or the region is
not pinned): at E3.14: `call.ll` -O2 farloop (the legacy
and the new PM: 2 variants), the `__mulhi3` loops of mul-eis.ll (2) and
mul-noeis.ll (2) at -O2; the same class appeared once at -O0 +eis as the
ORDER of two independent moves (libcalls.ll sdivrem16 -- outside every RUN
line; lessons 225, 268); each new class is characterized (the simulator on
the Debug build's own objects) and either tolerated by the tests or the
region is not pinned. An assert of the user's build fired twice so far --
both GENERIC, not this backend's (sec. 5.6, the candidates 6 and 7); the
tests avoid those shapes.

### 5.4 Git

One commit per step, made by the user: "PDP11 E3.N" in E3, "PDP11 E4.N" in
E4 -- the target files, the tests, `PDP11-STATE-EN.md`, `PDP11-LESSONS-EN.md`,
`README-EN.md`, `PDP11.md` (sec. 20); for a common-code step also the common
files (the commit of the fix (c) -- by the user's decision, as a backport).
The agent stages nothing. E3.14 was committed as TWO commits: 187dd60fe433
"PDP11 E3.14" (the code, the tests, README-EN.md, PDP11.md, the lessons) and
64ff1726a748 "PDP11 E3 State" (this file). The plan of E4:
ace4c2aba793 "PDP11 E4.0" (this file, README-EN.md, the lessons); its decisions
(2027-01-02) -- the next fixation of the same three files + `PDP11.md` sec. 20.

### 5.5 The simulator (the arbiter of correctness)

A chain of Python layers, each importing the previous one and patching its
module attributes (enc/pool/gen/mask/run/Sim/disassemble) and adding the SPEC
of its tests (`B.add(name, types, kind, ref)`): `e36\e36-sim.py` -- the base
(the machine: the instructions of the base set, the flags per sec. 1.3 [CMP =
src - dst, C = the borrow], the byte memory, MOVB, the i16 libcalls
emulated, the external calls as no-op sinks, the driver loop: the boundary
cases of the pools + the random ones; the argument types "16/8/8z/8s/1/1z/
32/p"; the result kinds "8/16/1/32/64/mem<k>/gmem:<sym>/call8/16/1"; the
globals GMEM/GADDR; BLOCK 0x4000, SP 0x8000, STOP 0xFFFE) -> `e37` (MUL, the
wide libcalls `__mulsi3`/`__muldi3`, the feature options `--feat`, run37: a
multi-word FIRST argument goes to the stack entirely -- the ABI) -> `e38`
(the 32-bit MUL over a pair) -> `e39` (DIV/SXT by the SIMH semantics) ->
`e39b` -> `e310` (the shift sequences) -> `e311` (SOB, the pair ASHC) ->
`e312` (the types "64"/"N"/"n") -> `e313` (the jump tables: the .rodata image
at 0x6000, the relocations resolved into the listing, jmp @Rn / @d(Rn)) ->
`e314` (the types "128" -- eight words on the stack, "P" -- a pointer to a
16-byte pattern block; the kind "qmem<k>" -- the 16 bytes of block k after
the run: an i128 result goes through sret, the pointer = the first argument
"p" in R0; its own driver loop `main314()` -- the base loop knows "mem<k>" of
8 bytes only). Usage: `python e314-sim.py <test.ll> [-O 0|2] [-Rand N]
[--feat "-mattr=+eis"] [--old | --bin <dir>] [function ...]` (the default:
2000 random cases per function and opt level; a quick `-Rand 150` catches a
systematic error at once); `python e314-simall.py <log> <file.ll> ... [--bin
<dir>]` = every file x {-O0,-O2} x {default, +eis}. The rules: run the test
files SEQUENTIALLY (the shared temp object names); the tool choice (`--bin`)
is applied AFTER the chain is loaded (lesson 262); every mismatch is READ (a
defect of the test's own IR/SPEC, of the harness, or of the compiler); the
SPEC must not feed the values the IR declares unreachable (the pools "r",
"16nz"); a reference is code too (a do-while loop runs max(n,1) times);
"NO CASES" is an error; the models of NEW instructions are self-tested on
naked functions on the OLD tools BEFORE the compiler change; the flags after
MUL/DIV are not modelled on purpose (a Bcc reading them = "Unsupported": the
contract "CodeGen never reads the flags of MUL" is checked, not assumed).

### 5.6 The common LLVM code touched (the upstream candidates)

1. `llvm/lib/CodeGen/UnreachableBlockElim.cpp` -- RenumberBlocks without
   invalidating SlotIndexes (reproduces on MSP430) -- **candidate No. 1**.
   The RESIDUAL case (**No. 6**, found at E3.5, NOT fixed): when the block
   removed before `unreachable-mbb-elimination` was the LAST numbered one,
   the numbering compacts without changing any surviving number, the
   `Renumbered` check does not fire, the cached SlotIndexes stay stale -> the
   assert "Blocks must be added in order" (SlotIndexes::insertMBBInMaps) at
   the critical-edge split of PHIElimination -- the new PM, -O1+, an
   assertions build; avoided in the target (the COPY in the arm block). A
   possible fix: report a modification also when RenumberBlocks shrank
   MBBNumbering.
2. `llvm/include/llvm/IR/RuntimeLibcalls.td` -- the `PDP11SystemLibrary`
   record (**No. 2**: a libcall implementation without a name gives nullptr,
   not Unsupported; the protection is in LowerCall).
3. `llvm/include/llvm/MC/MCAsmInfo.h`, `llvm/lib/MC/MCAsmInfo.cpp`,
   `MCExpr.cpp`, `MCAsmStreamer.cpp` -- the hook `MCAsmInfo::printInt`
   (**No. 3**).
4. `llvm/utils/UpdateTestChecks/asm.py` + its test (**No. 4**, with the
   target).
5. `llvm/lib/CodeGen/MachineSink.cpp` -- the backport of the upstream PR
   #238888 (**No. 5 -- CLOSED**: fixed upstream, backported).
6. NOT touched: the Debug-build assert `DAGCombiner.cpp:21835
   NewLoad.getNode() == N` (visitLOAD) at -O2 for ANY i8 load whose IR
   alignment is 1 while the address is inferred 2-aligned (reproduces for
   x86_64 in the same build; not in the Release + assertions build); the
   reproducer `e36\e36-assert\v.ll` (**No. 7**: to be understood first).
7. NOT touched (found at E3.7/E3.8, closed in the TARGET at E3.14): the
   generic legalizer on a 16-bit target -- SMULFIX with an i32 scale operand
   ("Do not know how to expand this operator's operand!"), the assert "TableId
   should be non-zero" for SMULFIX i32 with a nonzero scale, the SplitInteger
   assert of forceExpandWideMUL for SMULO i32 (**No. 8**: MSP430/AVR would hit
   them too; candidates for an upstream report).

### 5.7 The fixation checklist of a step

1. This file: the checkpoint (the head), sec. 0 (the commit AFTER the user
   commits: "E3.N COMMITTED <hash>"), sec. 1 (the numbers, the baselines),
   sec. 2 (the consolidated tables -- what the step added), sec. 3.1/3.2 (the
   step, the defects), sec. 4.4/4.5 (the new decisions/candidates), sec. 5.3
   (the user's build).
2. `README-EN.md`: "Current state" + one changelog bullet.
3. `PDP11.md` sec. 20: one row in Russian (the decisions and the deviations).
4. `PDP11-LESSONS-EN.md`: the new items appended; the index at the top.
5. `fixa-check.py` on all the edited files (`e3N-fixacheck.cmd`).
6. The final lit on the final tree; `git status`: nothing staged.
