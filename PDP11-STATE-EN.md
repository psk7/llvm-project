# PDP11-STATE-EN.md -- working status of the PDP-11 backend (checkpoint)

> This file is the **operational status** for continuing the work after a
> context compaction or in a new chat. The spec and the design decisions are
> in `PDP11.md` (the single source of truth, decision log sec. 20). The
> original task statement is `PDPTASK.md`.
>
> **Working documents since 2026-12-17 (English):** this file,
> `PDP11-STATE-EN.md`, and the target's `llvm/lib/Target/PDP11/README-EN.md`.
> They are pure ASCII except for verbatim fragments of the target's Russian
> diagnostics, which are kept in backticks (they have to stay greppable).
> Edit them with the standard tools (the `edit` tool, `grep`, ASCII anchors in
> regex patcher specs). The Russian originals `PDP11-STATE.md` and
> `llvm/lib/Target/PDP11/README.md` are FROZEN as of 2026-12-17 (state: E3.3
> done): a read-only reference for resolving ambiguities; never modify or
> update them again. `PDP11.md` (the spec, Russian) is not frozen: as before,
> one row per step is appended to its sec. 20, in Russian (since 2026-12-18
> with the `edit` tool -- byte-exact on Cyrillic, sec. 5 item 127; the UTF-8
> patcher `e26-patch.ps1` remains as a fallback). Wherever the older text below
> names `PDP11-STATE.md` or the target `README.md` as the file to update, the
> `-EN` file is meant.
>
> Checkpoint updated: **2027-01-01 -- E3.13 DONE: THE INDIRECT JUMPS --
> indirectbr and the jump table (`PDP11.md` sec. 7.4/12). The table jump =
> the spec's form «asl Rt,Ridx; jmp @.LJTI<fn>_<i>(Rt)» (mode 7, the
> displacement is the table symbol, the fixup 16 bits -> R_PDP11_16): the
> index x2 (the table is addressed by WORDS, mode 7 counts bytes) is put
> by the custom inserter of the pseudo BR_JT as the tied form ASL_r on a
> fresh vreg (a copy only when the index lives after the jump; the untied
> SHL16 would cost an extra mov + a CSR at -O2 when the source is dead);
> the table itself (the words of block addresses in .rodata) is printed by
> the common AsmPrinter (no PDP11AsmPrinter change; the MC layer knew
> «jmp @tbl(R)» since E1 -- the general "X(R) with a symbolic offset" of
> sec. 9 is NOT needed). The forms: JMP_r «jmp @Rn» (brind by the ISD
> pattern, the MSP430 canon), JMP_JT «jmp @tbl(Ridx)», the pseudo BR_JT
> (usesCustomInserter); all three isBranch/isTerminator/isBarrier/
> isIndirectBranch (BranchRelaxation / the verifier / BranchFolding) and
> NOT in isPDP11BranchOpcode (analyzeBranch -> unanalyzable). The SDNode
> PDP11ISD::BR_JT (chain + idx i16 + table i16); JumpTable i16 and BR_JT
> are Custom -> LowerJumpTable (the Wrapper over TargetJumpTable) /
> LowerBR_JT. The thresholds = the LLVM defaults (4 entries, density 10 %;
> no target override): 3 cases and sparse sets stay the chain. The
> opcodes BR_JT=416, JMP_JT=457, JMP_r=459 (every Bcc_cg pin unchanged).
> THE DEFECT FOUND at the first probe (a switch i32 at -O0) and FIXED in
> the same step: the tail of a block moved into the merge block of a
> select diamond (E2.5 SELECT_cg, E3.5 SELCCW) could rely on an IMPLICIT
> fall-through into the next block (the jump-table header: the DAG builder
> emits no BR into the table block; `visitUncondBr` at -O1+), but the
> diamond's layout is "thisMBB -> ... -> merge -> the other arm": the
> merge fell into the arm -> the MachineVerifier after ISel at -O1/-O2
> (LATENT ON HEAD, reproduced with the E3.12 tools), at -O0 with a table
> i32/i64 WRONG CODE (every in-range value -> the default). The fix:
> makeFallthroughExplicit (a BR_cg to the fall-through successor after
> analyzeBranch of the moved tail) in both diamond inserters; the -O0 old
> tests unchanged, at -O1+ the same branch BranchFolder inserted before
> (the latent shape is even 2 words shorter now). Tests: NEW jumptable.ll
> (25 functions from one table e313-table.py: the chain as the threshold
> control, the tables 0..3 / 0..7 / base 10 / a hole / the default
> unreachable / the index live / i8 / i32 / i64 / two tables / a case
> range / the default = a case / 8 identical blocks / inside a loop /
> under pressure / a far default (the relaxed range check) / minsize;
> indirectbr: a constant, a phi of addresses, through a global, a 3-state
> threaded block, a computed-goto loop; the regression of the diamond fix
> sel_fall16/sel_fall32; CHECK/OPT/EIS/OBJ for all, RELOC (the tables as
> .rela.rodata), MIR, MIR0 (jt_i32 at -O0: the explicit BR_cg), EXP; RUN
> 20); switch.ll -- the header; unsupported.ll -- the JT/BRIND items
> removed (-2 RUN lines). The regression: 1168 = 1112 PASS + 55
> Unsupported + 1 XFAIL (the PASS names 1111 -> 1112, exactly the new
> test), the extended run 5652 unchanged; the simulator: the self-test (6
> naked functions: the hand-written sequence + a .word table in .rodata)
> on the E3.12 tools 12 138 x {-O0,-O2}, 0 mismatches; the test 46 681
> cases x {-O0,-O2} x {default,+eis} = 186 724, 0 mismatches (the first
> run: 4 defects of the test's OWN IR/SPEC -- a hole numbered by order,
> an unreachable default fed out of the range, a do-while reference, a
> missing counter increment -- none of the compiler); the sweep 294/294
> runs, 98/98 round-trips; the hazard scan 294/294 runs, 0 hazards (the
> controls 30 + 30 + 30); the call-sequence scan 0/0 (588 runs, 11 460
> functions, 1732 sequences); the asm of the old tests against the E3.12
> replay stand: 188 of 188 identical; litfail 19 cases + every selected
> RUN line red on the E3.12 tools (14/14); the user's Debug build: PHASE1
> 700/700 RUN lines, PHASE2 186 of 192 + the KNOWN 6, the direct compiles
> 32 of 32, the build 40 steps / 0 warnings; the simulator on it 186 724
> cases, 0 mismatches. FOUND ON THE WAY (all at the first probes;
> the compiler never shipped them): the diamond fall-through (above);
> tjumptable is an SDNode leaf, not an operand class (the MI operand is
> i16imm:$jt bound to tjumptable:$jt in the pattern -- the ARM canon); a
> chain of constant adds folds in the DAG even at -O0 (a "big block" probe
> must use stores); `git checkout -- <file>` under core.autocrlf=true
> re-creates the LF working copies with CRLF -> the patcher writes the
> DECLARED EOL; the "682 = 681 + 1 RUN lines" of the E3.12 record was a
> miscount (683 by git show; lesson 275 again). The code and the tests
> are in the working tree, awaiting the user's commit "PDP11 E3.13" (the
> base is 25218a34acad "PDP11 E3.12").
> Done before: E3.12 COMMITTED 25218a34acad ("PDP11 E3.12", 2026-12-31;
> results -- sec. 3.25),
> E3.11 COMMITTED 6f915af6733e ("PDP11 E3.11", 2026-12-29;
> results -- sec. 3.24),
> E3.9b COMMITTED d0f7f6b3cf6d ("PDP11 E3.9b", 2026-12-25;
> results -- sec. 3.22), E3.9 COMMITTED fb953625a051 ("PDP11 E3.9", 2026-12-25;
> results -- sec. 3.21), E3.8 COMMITTED 0323c0d10f9f ("PDP11 E3.8", 2026-12-25;
> results -- sec. 3.20), E3.7 COMMITTED 354110a69028 ("PDP11 E3.7", 2026-12-24;
> results -- sec. 3.19), E3.6 COMMITTED 48fa4cf5fed0 ("PDP11 E3.6", 2026-12-23;
> results -- sec. 3.18), E3.5 COMMITTED 7978390b8b70 ("PDP11 E3.5", 2026-12-22;
> results -- sec. 3.17), E3.4 COMMITTED 48d3b309756b ("PDP11 E3.4", 2026-12-22;
> results -- sec. 3.16), the fix of defect (c) COMMITTED 06b5bde4ca40
> ("PDP11 E2.5c fix", 2026-12-21; results -- sec. 3.15), the fix of defect
> (b) COMMITTED 1b3dae203931 ("PDP11 E2.5b fix", 2026-12-18), the fix of
> defect (a) COMMITTED 866fd3555b69 ("PDP11 E2.5a fix"), the E2.5 fix --
> f30341c73e44 ("PDP11 E2.5 fix"), E3.3 --
> 0fb9d1062821 (multiword ADD/SUB i32/i64: ADD/ADC and SUB/SBC chains),
> E3.2 -- a32153213dd8, E3.1 -- 47bbdb45fbf2, STAGE E2 -- 88a2c92d6110, the
> English working documents -- 04572b6c8ae2; the next step -- only on the
> user's explicit instruction (the plan: E3.13, the indirect jumps:
> the plan: E3.14, the finalization of E3).**
>
> State: closed are E0 (architecture registration), E1 (MC layer) and E2
> (minimal CodeGen: i16, calls, frame, load/store, branching -- both llc
> pipelines, -O0..-O2); E3.1 -- libcalls for operations without instructions
> (mul/div/rem i16/i32/i64, shifts, bit counting, soft-float f32/f64); E3.2
> -- i16 logic (and/xor/not/bswap); E3.3 -- multiword ADD/SUB i32/i64
> (ADD/ADC and SUB/SBC chains, constant forms); the E2.5 fix -- "compare +
> branch" as one pseudo-terminator; the fix of defect (a) -- sec. 3.12; the
> fix of defect (b) -- sec. 3.13; the preparation of the fix of defect (c)
> -- sec. 3.14, the fix itself -- sec. 3.15; E3.4 -- branching on
> comparisons i32/i64 (chains of compare blocks; branching on fcmp and on
> the overflow bit included); E3.5 -- the VALUE of a comparison i32/i64
> (the same chains + value diamonds; a select with i32/i64 arms is one
> chain with a PHI per word; zext/sext/select of an icmp, of the overflow
> bit and of an fcmp); E3.6 -- byte operations i8/i1 (MOVB_rr/rm/mr/im:
> sextload and anyext-load of a byte, truncstore, the sign extension of i8
> in a register; "neg (and x, 1)" for sext i1; the EXACT narrowing of a word
> load to a byte allowed, the anyext one forbidden; unaligned data);
> E3.7 -- the multiplication i16 (with +mul/+eis: MUL into an odd
> register, the divisibility folds of DAGCombiner included; without the
> feature the libcall __mulhi3; the EIS textual order of the assembler
> is MACRO-11 «mul src,R» with the bare-register check);
> E3.8 -- the register pairs GR32Pair + the full product of i16 (with
> +mul/+eis: «mul src,Reven» -- the high half, the whole i32/i64
> product of two 16-bit operands and
> llvm.{s,u}mul.with.overflow.i16; the pairs: allocation, copies,
> one-pseudo spills/reloads; without the feature an honest fatal with
> the new message; mul i32/i64 of WIDER operands stay libcalls);
> E3.9 -- the signed division i16: with +eis «mov a,Rodd; sxt Reven;
> div src,Reven» (the quotient in the even register, the remainder
> in the odd one; the pseudo expanded after regalloc, early clobber);
> udiv/urem -- always libcalls; the lever isIntDivCheap(i16, i1) +
> the target SREM combine;
> E3.9b -- the fix of the VLA + call frames miscompile (-O1+): every SP
> access of the body and every pure-node libcall of the block are
> chain-ordered at the SDAG level, in the direction consistent with the
> data;
> E3.10 -- the shifts and the rotations i16 by a constant (the table of
> sec. 8.1): the pseudos SHL16/SRA16/SRL16 expanded after regalloc, the
> rotations by a custom inserter (ASL;ADC chains, a temp copy for the
> right rotation, ASHC by an odd register at +eis); the variable amounts
> and the loop class -- E3.11; "tst; sxt" for sra #15 (the
> N-chain, like the E3.9 division); the rotation crash of sec. 4.5 fixed;
> E3.11 -- the SOB loops (the variable amounts and the loop class without
> EIS: the custom inserter emitShiftLoop builds the loop with the fused
> BRCC_r zero check and the "dec; tst; bne" back edge, the own pass
> PDP11FormSOB forms the SOB command after regalloc; with +eis the
> variable amounts are ASH/ASHC with a register count; the option
> -pdp11-shift-loops=false; the E3.10 miscompile of the variable rotation
> by n >= 16 fixed -- the rotation amount is mod 16);
> E3.12 -- the shifts i32/i64 (sec. 8.2: the word moves as the DAG's,
> the chains x r while not longer than the loop -- by size, the SOB
> loops with a multiword body through the E3.11 inserter structure, at
> +eis for i32 "ashc" over the pair (hi in the EVEN register); the
> libcall only for -pdp11-shift-loops=false / minsize; the nodes
> SHL32/.../SRL64 -> 12 pseudos, the form ASHC_PAIR_ri; every Bcc_cg
> +1 -- 267 pins renumbered);
> E3.13 -- the indirect jumps (indirectbr: «jmp @Rn»; the jump table of
> the dense switch: «asl; jmp @.LJTI<fn>_<i>(R)» in .rodata, the table
> printed by the common AsmPrinter; the LLVM thresholds; the latent
> fall-through defect of the select diamonds found and fixed);
> CodeGen/PDP11 -- 55 tests (54 .ll + 1 .mir), 701 RUN lines;
> regression over the 9 standard paths -- 1168 tests, 0 failures; the
> extended run -- 5652, 0 failures. What has been built and how it is
> arranged -- sec. 3 (E3.1 -- sec. 3.8, E3.2 -- sec. 3.9, E3.3 -- sec. 3.10,
> the E2.5 fix -- sec. 3.11, the fix of defect (a) -- sec. 3.12, the fix of
> defect (b) -- sec. 3.13, the fix of defect (c) -- sec. 3.15, E3.4 -- sec.
> 3.16, E3.5 -- sec. 3.17, E3.6 -- sec. 3.18, E3.7 -- sec. 3.19, E3.8 -- sec.
> 3.20, E3.9b -- sec. 3.22, E3.10 -- sec. 3.23, E3.11 -- sec. 3.24,
> E3.12 -- sec. 3.25, E3.13 -- sec. 3.26);
> the E3 plan with steps and pitfalls -- sec. 4 (status and deviations -- at
> the beginning of the corresponding step); API lessons -- since 2026-12-23
> in the SEPARATE file `PDP11-LESSONS-EN.md` (the former sec. 5; items
> 81-90 -- E3.1, 91-99 -- E3.2, 100-110 -- E3.3, 111-120 -- the E2.5 fix,
> 121-128 -- the fix of defect (a), 129-138 -- the fix of defect (b), 139-141
> -- the preparation and the fix of defect (c), 142-150 -- E3.4, 151-159 -- E3.5,
> 160-176 -- E3.6, 177-194 -- E3.7, 195-214 -- E3.8, 215-228 -- E3.9,
> 229-238 -- E3.9b, 239-252 -- E3.10, 253-268 -- E3.11, 269-281 --
> E3.12, 282-289 -- E3.13);
> environment and scripts --
> sec. 1 and sec. 6 (the control build was rebuilt on R: after the F:
> crash, and repaired on 2026-12-23 after the TEMP cleanup of Windows). The
> step-by-step E2 history is condensed in sec. 3.5-3.7 and
> sec. 4.6 (the full one -- `git show 88a2c92d6110:PDP11-STATE.md`; decisions
> -- `PDP11.md` sec. 20, rows E3.1-E3.6, the E2.5 fix and the fixes of
> defects (a) and (b)).
>
> **Working rule: one step per session -- implementation -> control lit
> tests -> regression -> fixation (this file, the target's `README-EN.md`,
> PDP11.md sec. 20) -> stop; the next step/stage -- only on the user's
> explicit instruction.**

---

## 1. Build and verification environment (exact commands)

**Working tree:** `D:\dev\llvm\llvm-aipdp-11` (LLVM 23.1.7, monorepo, git;
commits are made by the user, with messages of the form `PDP11 E2.7`).

> **Crash of 2026-12-16 (CLOSED): volume F: got corrupted (NTFS -- directory
> indexes), repaired by the user the same day.** The working directory and the
> control build have been moved to **R:** (`R:\etc\temp\opencode`); the
> session's TEMP/TMP are there as well. The old control build at
> `F:\etc\temp\opencode\pdp11-cmake-check` sustained real damage (`build.ninja`,
> `CMakeFiles\rules.ninja`, `.ninja_deps`, `bin\llvm-readelf.exe` -- 0 bytes;
> `not.cmd`/`count.cmd` are missing; `cfg-check.cmd` -- foreign data) -- do NOT
> use it. `F:\etc\temp\opencode` is kept as an archive after the repair
> (listing works, files are readable by name; read-only). A backup copy of the
> small files (the script reference, sec. 6 + the E3.1 files `e31-*`) is at
> `C:\Users\psk\AppData\Local\Temp\opencode\e31-backup-20261216\`.
> The cause of the crash has not been established; an observation for the user:
> F: ("NRAID") is a partition of physical disk 4 (WDC WD40EFRX), which is also
> visible as a member of "Intel Raid 1 Volume" (R:, disk 3). Lessons -- sec. 5
> items 80, 81.

**Main build (the user's, CLion):** `D:\dev\llvm\llvm-aipdp11-debug`
- msys2 clang64 toolchain (`E:\etc\msys2\clang64\bin\c++.exe`), `BUILD_SHARED_LIBS=ON`,
  Debug + assertions; tests are OFF (`LLVM_INCLUDE_TESTS=OFF`, `LLVM_BUILD_TESTS=OFF`)
- targets: `AVR;Sparc;XCore;X86;Mips;SystemZ` + the experimental `PDP11`;
  projects `llvm;clang;lld`; python:
  `E:\etc\miniconda3\envs\llvm-pdp11\python.exe`
- building the targets (PATH is mandatory, otherwise DLL errors `0xC0000135`):
```powershell
$env:PATH = "E:\etc\msys2\clang64\bin;D:\dev\llvm\llvm-aipdp11-debug\bin;$env:PATH"
& "C:\Users\psk\AppData\Local\Programs\CLion\plugins\cmake\bin\cmake\win\x64\bin\cmake.exe" `
  --build D:\dev\llvm\llvm-aipdp11-debug --target LLVMPDP11CodeGen LLVMPDP11Desc LLVMPDP11AsmParser LLVMPDP11Disassembler llvm-mc llvm-objdump llc -j 26
```
- after editing COMMON code, add the tools to the targets (pitfall 5 below)
- run the tools ONLY by full paths from `D:\dev\llvm\llvm-aipdp11-debug\bin`
  (msys2's OWN llvm-mc/llvm-readobj are in PATH and will shadow ours)

**Control build for lit/unit tests:**
`R:\etc\temp\opencode\pdp11-cmake-check` (rebuilt from scratch on 2026-12-16
after the F: crash)
- MSVC+Ninja, Release **with assertions** (`LLVM_ENABLE_ASSERTIONS=ON`), tests ON,
  python = miniconda env `llvm-pdp11` (CLion-lldb's python is NO good for lit);
  `LLVM_TARGETS_TO_BUILD=X86;MSP430` + `LLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`,
  `LLVM_ENABLE_PROJECTS=lld` (lld targets are not built), `LLVM_LIT_ARGS=-sv`
- configuration -- the command line in `R:\etc\temp\opencode\cfg-check.cmd` (the
  old file was lost in the crash; restored from `CMakeCache.txt`): `cmake -G Ninja -S
  <llvm> -B <build> -DCMAKE_BUILD_TYPE=Release -DLLVM_ENABLE_ASSERTIONS=ON
  "-DLLVM_TARGETS_TO_BUILD=X86;MSP430" -DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11
  -DLLVM_ENABLE_PROJECTS=lld -DLLVM_BUILD_TESTS=ON -DLLVM_LIT_ARGS=-sv
  -DCMAKE_MAKE_PROGRAM=<ninja CLion> -DPython3_EXECUTABLE=E:/etc/miniconda3/envs/
  llvm-pdp11/python.exe` (after `vcvars64.bat`; cmake -- `E:\etc\cmake\4.4.3`)
- IMPORTANT (lesson sec. 5 item 81): the previous control build (E0-E2.7) was
  "Release" in name only -- because of the empty `CMAKE_*_FLAGS*` in the old
  cache it was built WITHOUT `/O2` and WITHOUT `/DNDEBUG`, i.e. with asserts
  enabled; the PDP11 tests implicitly rely on this (`unsupported.ll`: node
  names `tNN` are printed only by assert code). The new control build gives
  the same regression baseline line (1136 -> 1137 after E3.1), but builds and
  runs faster
- build: `cmd /c "R:\etc\temp\opencode\fbuild.cmd <targets>"` (vcvars64 + cmake;
  no arguments -- the standard target set; for target edits -- `LLVMPDP11CodeGen
  llc` (~1.5 min); a full rebuild after a common td -- 2199 steps, ~4-5 min);
  reconfiguration -- `cfg-check.cmd`
- BUILD DEFECT (found 2026-12-24 at E3.7, lesson 193): the ninja deps
  log of THIS build dir records almost nothing for the cl.exe compiles
  (`ninja -t deps` shows #deps 0 for many TUs, partial lists of 4-18
  for the rest) -- a changed header or generated .inc does NOT trigger
  the TUs that include them; the first E3.7 build linked the new
  libraries against the stale matcher object ("Cannot select:
  PDP11ISD::RET_GLUE" on every function). After ANY target header/.inc
  change: delete the .obj files of the PDP11 libs first
  (`Get-ChildItem R:\etc\temp\opencode\pdp11-cmake-check\lib\Target\PDP11
  -Recurse -Filter *.obj | Remove-Item -Force`), then `fbuild.cmd`
  (38 steps). The user's Debug build (clang64, gccdepfile) is NOT
  affected (~1000 deps per TU).
- ENVIRONMENT (found 2026-12-23 18:11): the Windows scheduled task
  `\Microsoft\Windows\DiskCleanup\SilentCleanup` (Storage Sense) DELETES
  under `R:\etc\temp` (= the user's TEMP, where this working directory and
  the control build live) every file that has not been ACCESSED for 7 days.
  It took the generated headers of the control build (`GenVT.inc`,
  `IntrinsicEnums.inc`, `RuntimeLibcalls.inc`, ...) and
  `lib\LLVMTableGen.lib`; repaired the same day before the E3.6 build (2124
  steps, 0 warnings); `e25fix-fndiff.py` is lost. The user has DISABLED the
  task until the end of the development. Rule: at the start of every session
  run `fbuild.cmd` once and check that the tools and the baselines exist.
- lit: `R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <paths>`
- available in bin: llc, opt, llvm-dis, llvm-profdata, llvm-ml/llvm-ml64, llvm-mc,
  FileCheck/not/split-file/count, llvm-{readobj,readelf,objdump,nm,size,objcopy,
  strip,ar,dwarfdump,symbolizer}, obj2yaml/yaml2obj

**Mandatory regression for every step -- 9 standard paths** (at E3.13:
1168 tests = 1112 PASS + 55 Unsupported + 1 XFAIL (E3.13 adds one
CodeGen FILE +20 RUN lines and removes two from `unsupported.ll` --
683 -> 701 RUN lines of CodeGen/PDP11: 700 in the 54 .ll tests + 1 in
the .mir test; the "682 = 681 + 1" of the E3.12 entry was a miscount by
one -- 683 by `git show`); at E3.12:
1167 tests = 1111 PASS + 55 Unsupported + 1 XFAIL (E3.12 adds two
CodeGen FILES +48 RUN lines -- 634 -> 682 RUN lines of CodeGen/PDP11:
681 in the 53 .ll tests + 1 in the .mir test; the "635" of the E3.11
entry was a miscount -- 634 by `git show`); at E3.11:
1165 tests = 1109 PASS + 55 Unsupported + 1 XFAIL (E3.11 adds four
CodeGen FILES +72 RUN lines -- 563 -> 634 RUN lines of CodeGen/PDP11:
633 in the 51 .ll tests + 1 in the first .mir test); at E3.10:
1161 tests = 1105 PASS + 55 Unsupported + 1 XFAIL (E3.10 adds three
CodeGen FILES +47 RUN lines -- 516 -> 563 RUN lines of CodeGen/PDP11);
at E3.9b: 1158 tests = 1102 PASS + 55 Unsupported + 1 XFAIL (E3.9b adds
one CodeGen FILE +14 RUN lines -- 502 -> 516 RUN lines of
CodeGen/PDP11); at E3.9:
1157 tests = 1101 PASS + 55 Unsupported + 1 XFAIL (E3.9 adds two CodeGen
FILES +47 RUN lines -- 410 -> 457 RUN lines of CodeGen/PDP11; MC/PDP11
and MC/Disassembler unchanged); at E3.7:
1153 tests = 1097 PASS + 55 Unsupported + 1 XFAIL (E3.7 adds three
CodeGen FILES +54 RUN lines and one MC file -- 356 -> 410 RUN lines of
CodeGen/PDP11, MC/PDP11 29 -> 30); at E3.6: 1149
tests = 1093 PASS + 55 Unsupported + 1 XFAIL (E3.6 adds four test FILES and
removes four RUN lines from `unsupported.ll` -- 312 -> 356 RUN lines of
CodeGen/PDP11); at E3.5, E3.4
and at the fix of defect (c): 1145 tests = 1089 PASS + 55 Unsupported + 1
XFAIL (E3.4 adds no test FILES -- 316 -> 323 RUN lines of CodeGen/PDP11;
E3.5 renames one file -- 323 -> 312 RUN lines); at the
fix of defect (b): 1144 tests = 1088 PASS + 55 Unsupported + 1 XFAIL; at the fix of
defect (a): 1143 = 1087 + 55 + 1; at the E2.5
fix: 1142 = 1086 + 55 + 1; at E3.3 it was 1141 =
1085 + 55 + 1, at E3.2 -- 1138 = 1082 + 55 + 1, at E3.1 -- 1137 = 1081 + 55 +
1, at E2.7 -- 1136 = 1080 + 55 + 1 --
`libcalls.ll`, `and-or-xor.ll`, `i32.ll`/`i64.ll`/`i64-carry.ll`,
`cmp-branch.ll`, `frame-value.ll`, `select-call.ll`,
`byte-ops.ll`/`i8.ll`/`sext-zext.ll`/`i1.ll` were added along the
way; Unsupported/XFAIL
are target-independent, the pre-existing ones;
the list of Unsupported by name is in the log with `--show-unsupported`, the
baseline is `R:\etc\temp\opencode\e313.log` (the previous one -- `e312.log`;
name comparison --
`e33-regcmp.ps1 -Base <baseline> -Now <log>` -- its "unsupported names"
line works, its "pass lines" part is a no-op that ends with a harmless
`Compare-Object` error on the empty lists; the built-in name comparison in
`e32-reg9.ps1` does not work either -- it prints base=0/now=0, use only its
summary; THE NAMES of the PASSING tests -- since E3.9b:
`powershell -File R:\etc\temp\opencode\e39\e39-regv.ps1 -Tag <t> -Base
<the -v base log of the previous step>` (a second run of the 9 paths with
lit -v; the -sv logs carry no per-test lines -- lesson 191; the E3.13
base is `R:\etc\temp\opencode\e312v.log`, 1111 names): PASS names
1111 -> 1112, differences = exactly the one new test, "REGV: OK");
the extended run -- `fixa-ext.ps1 -Tag <t>` (the paths:
`e31-ext-paths.txt`; at E3.13, at E3.12, at E3.11, at E3.10, at E3.9b and
at E3.9: 5652 = 5634 + 3 + 15, UNCHANGED);
the 9-path run itself -- `powershell -File R:\etc\temp\opencode\e32-reg9.ps1 -Tag
<log name> -Base <baseline>`):
```powershell
$t = "D:\dev\llvm\llvm-aipdp-11\llvm\test"
$paths = @("$t\CodeGen\PDP11", "$t\MC\PDP11", "$t\MC\Disassembler\PDP11", "$t\MC\AsmParser",
           "$t\MC\X86", "$t\MC\MSP430", "$t\MC\Disassembler\MSP430", "$t\tools\llvm-readobj\ELF", "$t\tools\llvm-ml")
cmd /c "R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv $($paths | ForEach-Object { '"' + $_ + '"' }) > <log> 2>&1"
```
The extended run (stage finalization and steps with common code; at E3.3 it was
run as a check -- the common code did not change): + the PDP11 tests of the
tools (`llvm\test\tools\...\*pdp11*` -- 10 files), `CodeGen\MSP430`,
`CodeGen\X86` (the list of paths is `R:\etc\temp\opencode\e31-ext-paths.txt`,
`-j 20`): at E3.6, E3.2, E3.3, E3.4, E3.5, the E2.5 fix and the fixes of defects
(a), (b) --
the same 5652 tests = 5634 PASS + 3 Unsupported + 15 XFAIL, 0 failures
(~160 s; `fixa-ext.ps1 -Tag <log>`); together with the 9 paths --
at E3.6 6801 = 6727 + 58 + 16, at the fix of defect (b) 6796 = 6722 + 58 + 16 (at the fix of defect (a)
6795 = 6721 + 58 + 16; the E2.5 fix: 6794 = 6720 +
58 + 16; E3.3: 6793 = 6719 + 58 + 16; E3.2: 6790 = 6716 + 58 + 16; E3.1:
6789; E2.7: 6788). When editing
`RuntimeLibcalls.td` -- also `llvm\test\TableGen\RuntimeLibcallEmitter*.td`
(5/5). When editing the `llvm/utils/UpdateTestChecks` scripts -- the
`llvm\test\tools\UpdateTestChecks` set is entirely Unsupported on a Windows host
(114/114: `lit.local.cfg` looks for `llc` without `.exe`) -- check the tool by
running it directly (sec. 5 item 97, sec. 6). With 24 workers,
`tools/llvm-readobj/ELF/file-header-machine-types.test` is
unstable -- run it separately. `TargetParserTests` (TripleTest 29/29) -- only
when Triple is edited. Before fixating a step -- a sweep of all positive
CodeGen/PDP11 tests with the verifier at -O0/-O1/-O2 x both pipelines + the
"double syntax check" at -O2:
`powershell -File R:\etc\temp\opencode\e31-sweep.ps1` (at E3.13:
294/294 runs, 98/98 round-trips; at E3.12:
288/288 runs, 96/96 round-trips; at E3.11:
276/276 runs, 92/92 round-trips; at E3.10:
258/258 runs, 86/86 round-trips; at E3.9b: 240/240 runs, 80/80 round-trips; at E3.9: 234/234 runs, 78/78 round-trips; at E3.7: 216/216
runs, 72/72 round-trips; at E3.6: 198/198
runs, 66/66 round-trips; at E3.5: 174/174 runs, 58/58 round-trips; at E3.4: 168/168
runs, 56/56 round-trips; at the fix of defect
(b): 162/162 runs, 54/54 round-trip; at the fix of defect (a): 156/156 runs,
52/52 round-trip; at the E2.5 fix:
150/150 runs, 50/50 round-trip; at E3.3 -- 144/144 and 48/48), and the hazard
scan (a flag-setting instruction between a compare and a Bcc in the asm of
every positive test x -O0/-O1/-O2 x both pipelines; since the E2.5 fix it
must stay at 0; since E3.12 the scanner is
`R:\etc\temp\opencode\e312\e312-scan-hazard-all.ps1` -- the same rules
plus (4) every SXT right after its N producer (a mov into the odd register
or a tst), (5) an ADC after add/sub/adc/sbc/asl skipping the C-neutral
reloads, (6) a ROR after clc or another ror, a ROL after another rol
and -- the E3.12 extension -- a ROL after an ASL and a ROR after an ASR
(the multiword shift chains "asl lo; rol hi" / "asr hi; ror lo"; the
first ror/rol of the two special #15 sequences reads a garbage C and
is recognised by the pair), (7) the STRUCTURE of a fused SOB loop "sob
Rc,L" (the label above, no label/branch/call inside the body, only the
body instructions and mov, the counter written only by a reload) and
(7b) the same for the UNFUSED -O0 form "dec Rc; ...; tst Rc; bne L" (the
counter written only by a reload and the single dec; a backward bne
without a dec of the tested register is an ordinary IR loop; the
negative controls `e311\probe\hazardctl`, `hazardctl2` and
`e312\probe\hazardctl3` catch exactly the 5 + 5 + 5 deliberate breaks):
at E3.13 -- 294/294 runs, 0 hazards;
at E3.12 -- 288/288 runs, 0 hazards; at E3.11 -- 276/276 runs, 0
hazards; at E3.10 -- 258/258 runs, 0 hazards; the base
scanner `e33-scan-hazard-all.ps1`: at E3.7, E3.6 and E3.5 -- 216/216,
198/198 and 174/174
runs, 0 hazards; at E3.4 and at the fix of defect (b) -- 168/168 and 162/162 runs, 0 hazards; at the fix of defect (a) -- 156/156
runs, 0 hazards; before
it -- 150/150). **THE CRITERION OF E3.9b -- the call-sequence scan**
(`powershell -File R:\etc\temp\opencode\e39b\e39b-scanall.ps1
[-Old]`): every positive CodeGen/PDP11 test x {the default CPU, +eis} x
-O0/-O1/-O2 x both pipelines -- the final asm (`e39b-scanasm.py`: W = a
write of SP inside a call frame, C = the alloca's copy of SP inside a
frame, S = another read of SP (llvm.stacksave) inside a frame, N = a
frame opened before the outer frame's own copy) and the MIR after ISel
(`e39b-scanseq.py`); since E3.9b it must stay at 0 (at E3.9b: 480 llc
runs, 7272 functions, 280 frames, 2056 sequences, 0/0; at E3.10: 516 llc
runs, 9132 functions, 268 frames, 2200 sequences, 0/0; at E3.11: 552 llc
runs, 9768 functions, 268 frames, 1800 sequences, 0/0 (fewer call
sequences: the shift libcalls became loops); at E3.12: 576 llc runs,
11160 functions, 268 frames, 1728 sequences, 0/0 (the i32/i64 shift
libcalls became code);
at E3.13: 588 llc runs, 11460 functions, 268 frames, 1732 sequences, 0/0;
the E3.9 tools:
12 and 4 -- mul-eis.ll mul_vla, mul-pair.ll pair_vla).

**RUN-line template for a CodeGen test** (mandatory since E2.7: both pipelines
x -O0/-O2, MachineVerifier, double syntax check; for EIS paths -- additional
RUN lines with `"-mattr=+eis"` / `-mcpu=vm1g` and their own prefix):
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
MIR criteria in a test (since the E2.5 fix, `cmp-branch.ll`): the same RUN
lines with `-stop-after=finalize-isel` (right after ISel) and
`-stop-after=pdp11-expand-brcc` (after the last pass; the name is the same
in both pipelines) and `--check-prefix=MIR`/`EXP`; the dump is a YAML
machine function (`name: fn`, `bb.N (...)`, two leading spaces; sec. 5 item
116). A test with branching on a compare pins the adjacency of the compare
and its branch with CHECK-NEXT and must keep the hazard scan at 0.
`frame-value.ll` (the fix of defect (a)): `-stop-after=finalize-isel` at -O0
(MIR) and at -O2 (MIROPT), also in both pipelines; the YAML goes to `-o`
(`-o -` -- to stdout, `-o NUL` -- nowhere). The opt level of the OBJ block
and of the double syntax check must be THE SAME: both -O0 (the template
above, `cmp-branch.ll`) or both -O2 (`pointers.ll`, `frame-value.ll`,
`select-call.ll`) -- a
mix compares two different objects (sec. 5 item 125). `select-call.ll` (the
fix of defect (b)) follows `frame-value.ll` (MIR at -O0, MIROPT at -O2); a
block created inside a call sequence is recognized in the MIR dump by the
attribute in its header -- `bb.1 (%ir-block.0, call-frame-size 8):` (the
printer emits it only when nonzero). DEFECT (c) IS FIXED (sec. 3.15): a new
test MAY hit its shape in the new PM at -O2 (`sink-select-crash.ll` pins
it); the shapes -- sec. 3.13, the probe -- `fixb-probe2.ll`. The compare
CHAINS of E3.4 (`i32.ll`, `i64.ll`): MIR right after ISel at -O2 (the
pseudos BRCCW* are already expanded -- one BRCC_* per block) and EXP at
-O0 (at -O2 the block placement rebuilds the chain: the conditions are
inverted, the trailing branches vanish -- sec. 5 item 149).

**PITFALLS:**
1. After editing `PDP11BaseInfo.h` ninja does NOT rebuild the dependent TUs
   (broken depfiles after sed edits) -- forcibly update the mtime of all .cpp
   files that include the header: `(Get-Item <file>).LastWriteTime = Get-Date`.
2. In PowerShell, `-replace` with `` `n `` inside SINGLE quotes inserts the
   literal "`n" -- use double quotes only; `$m:` -> `${m}`; here-strings only in
   files; Cyrillic in INLINE commands -- only via the write tool + scripts
   (sec. 5 item 71). Editing FILES with Cyrillic -- the `edit` tool
   (re-checked 2026-12-18 after the OpenCode update: byte-exact; sec. 5 item
   127); after such edits a byte check is still due (`fixa-check.py`).
3. Russian comments in the sources are displayed as mojibake when viewed with
   some utilities (UTF-8 without BOM) -- this is normal, the files are valid;
   the PowerShell console prints Cyrillic in cp866 -- read files with the tool,
   not through the console.
4. In PowerShell, quote llc arguments that contain `+` (e.g. `-mattr=+eis`),
   otherwise the PS command-line parser breaks the string.
5. After editing COMMON code (MC, IR tables, CodeGen), finish the user's build
   TOGETHER with the tools: `llvm-readobj llvm-readelf llvm-nm llvm-size
   llvm-objcopy llvm-strip llvm-ar llvm-dwarfdump llvm-symbolizer obj2yaml yaml2obj opt
   FileCheck not count split-file` -- a partial build leaves the other tools
   with OLD exe files while the DLLs are rebuilt (llvm-dwarfdump crashed with
   0xC0000139, ENTRYPOINT_NOT_FOUND). Editing
   `llvm/include/llvm/IR/RuntimeLibcalls.td` rebuilds almost everything (~575
   steps) -- that is why all libcall names are registered in one go (E3.1).
6. File style: `PDP11-STATE-EN.md` -- CRLF without BOM (like the frozen
   `PDP11-STATE.md`); the target's `PDP11.md` and `README-EN.md` -- LF
   without BOM (everything is LF in the git index,
   `core.autocrlf=true`) -- do not change; after `git stash pop` the
   working copies become CRLF -- normalize again (sec. 5 item 117).

---

## 2. E0 -- COMPLETED (all criteria met)

- `llc -version` -> `pdp11 - PDP-11 [experimental]`; the Triple `pdp11`; ELF:
  `EM_PDP11 = 65`, e_flags `EF_PDP11_*`, relocations `R_PDP11_*` (private
  numbering, RELA).
- The tools (readobj/readelf/objdump/nm/size/objcopy/strip/ar/dwarfdump/
  symbolizer/obj2yaml) work with PDP-11 ELF -- 10 lit tests
  `llvm/test/tools/*/...pdp11*`; the Triple unit tests 29/29.
- The temporary mechanisms of E0 (the umbrella library `LLVMPDP11`, the
  anchor `PDP11.cpp`, `include_directories(BEFORE...)`) were removed in
  E2.1 -- the umbrella was replaced by `LLVMPDP11CodeGen`.

---

## 3. WHAT HAS BEEN BUILT -- the results of E1 (sec. 3.1-3.4) and E2 (sec. 3.5-3.7)

### 3.1 Created files (all in `llvm/lib/Target/PDP11/`)

TD (the full canonical set, PDP11.md sec. 6.1 -- "one MC instruction per
mnemonic"):
- `PDP11.td` -- features: mul/eis(implies mul)/fis/mxps/vm1/octal-asm; CPUs:
  generic/vm1a/vm1g/lsi11; the predicates `HasMUL/HasEIS/HasFIS/HasMXPS/HasVM1`
  with `AssemblerPredicate`; `RemapAllTargetPseudoPointerOperands<GR16>`
  (mandatory in LLVM 23).
- `PDP11RegisterInfo.td` -- R0..R7 (the aliases SP/PC), PSW (Dwarf 8), GR16 =
  `RegisterClass<"PDP11", [i16], 16, ...>`.
- `PDP11InstrFormats.td` -- the GenOp operands: `PDP11OpSrc`/`PDP11OpDst`
  (`MIOperandInfo=(ops u3imm,GR16,i16imm)`,
  PrintMethod/EncoderMethod/DecoderMethod), `PDP11BrTarget`,
  `PDP11SOBTarget`, `PDP11RegOp` (RegisterOperand), u3/u4/u6/u8imm; the
  formats F1/F2/F3/FBr/FSOB/FReg/FMARK/FEMT/FZ + the pseudo `BRCC_FAR`
  (isPseudo, relaxation); since E2.3 -- the marker `PDP11MCRel` (the
  InstrMapping "CodeGenToMC").
- `PDP11InstrInfo.td` -- the whole base set of the 11/40; the bits were
  verified by a comparison with the octal tables (see the lessons in
  sec. 5). MFPS/MTPS under `Predicates=[HasMXPS]`.
- `PDP11InstrEIS.td` (MUL under HasMUL; DIV/ASH/ASHC under HasEIS),
  `PDP11InstrFIS.td`, `PDP11InstrVM1.td` (START=10, STEP=14; a TODO for the
  remaining codes 000010-000017 -- verification against the journal
  "Mikroprotsessornye sredstva i sistemy" (Microprocessor Tools and Systems)
  1984 No. 4; the decision is in sec. 20).

MCTargetDesc/: `PDP11BaseInfo.h` (the enum AM, Format 0-14, GenOpLayout,
encodeMode, getRegIndex/getInstSizeInBytes/getFormat -- the implementation
is in PDP11MCTargetDesc.cpp, SPRegIdx/PCRegIdx), `PDP11MCChecks.h` (the
predicate of the model-dependent forms, sec. 1.4 item 3 -- the
implementation is in PDP11MCTargetDesc.cpp, E1.6), `PDP11FixupKinds.h` (7
fixups), `PDP11MCAsmInfo.{h,cpp}` (an heir of MCAsmInfoELF; ExceptionsType
= DwarfCFI -- sec. 5 item 46; since E2.6 -- the printInt hook: octal text),
`PDP11InstPrinter.{h,cpp}` (all 12 operand forms, the PC special forms, the
octal printing of imm), `PDP11MCCodeEmitter.cpp` (+ the hand-written
emission of the extra words in hardware order, BRCC_FAR -> "B!cc .+6; JMP",
getMachineOpValue, an assert on the extra word range),
`PDP11AsmBackend.cpp` (fixups, relaxation through
fixupNeedsRelaxationAdvanced, the evaluateFixup hook -- the constant PCRel
fixups are resolved in place, E1.7), `PDP11ELFObjectWriter.{h,cpp}`
(MCELFObjectTargetWriter -> R_PDP11_*), `PDP11ELFStreamer.cpp` (e_flags by
features), `PDP11MCTargetDesc.{h,cpp}` (registration + MCInstrAnalysis).

AsmParser/: `PDP11AsmParser.cpp` -- a completely hand-written parser, all 12
forms of sec. 1.2 (including the unary minus: "-2(SP)", "@-2(R0)", "jmp
-8."), feature gating with the message "instruction requires: <feature>",
the directives .blkw/.blkb/.even/.word/.short/.byte/.radix, the local labels
"n$" (sec. 18): an isLabel interception, the chains "n$: n$: nop", blocks
(onLabelParsed/sections/.enabl/.dsabl lsb/onEndOfFile), private symbols
`.Lpdp11$<block>$<n>`; the octal lexing of MACRO-11 is enabled by default
and is disabled with `-pdp11-asm-octal=false`; the model-dependent forms
give warnings (a)-(e)/an error (f) through PDP11MCChecks, disabled with
`-pdp11-warn-model-dependent=false`; a range check of the constant extra
words; the targets of Bcc/SOB -- only mode 67; the constants of modes 67/77
go as an EXPRESSION fixup (not an imm). Disassembler/:
`PDP11Disassembler.cpp` -- the TableGen tables + DecodeGenOpSrc/Dst,
DecodeBrTarget/SOBTarget (they create an MCConstantExpr of the absolute
address), DecodeGR16RegisterClass; the size = 2 x (the counter of consumed
words); the Size contract on failure (Size=2 on an unrecognized word / 0 on
a tail of < 2 bytes, suggestBytesToSkip=2 -- aligning the stream, E1.7).

CMakeLists: the root one (tablegen: AsmWriter/Disassembler/InstrInfo/
MCCodeEmitter/RegisterInfo/Subtarget + DAGISel/CallingConv/SDNodeInfo --
since E2.1; there is NO asm-matcher), MCTargetDesc (BinaryFormat, MC,
Support), AsmParser (CodeGenTypes, MC, MCParser, ...), Disassembler (**the
component MCDisassembler is mandatory**).

The tests of the stage: `llvm/test/MC/PDP11/` -- 29 files (28 -- E1,
octal-output.s -- E2.6); `llvm/test/MC/Disassembler/PDP11/` -- 4. All of
them are listed in sec. 3.4; the canonical checks live only there (the repro
files in F:\tmp are historically octal-dependent).

### 3.2 Verified and working (with the full paths from the user's build)

- All 12 operand forms of sec. 1.2: `mov #1,r0 / @#1700,r6 / _start,r7 /
  100(r1),r0 / @r4 / (r5)+ / -(r3) / @(r5)+ / @100(r1) / @-(r2)` -- the
  bytes were verified against the spec, sec. 1.
- The whole base set + EIS/FIS/VM1:
  `jmp/jsr/xor/bne/br/sob/rts/mark/emt/trap/mfps/mtps/mul/halt/nop/clc/scc/start`
  -- the encodings correspond to the spec (mark=0640NN, trap=1044NN_8,
  scc=000277_8, start=000012_8 and so on).
- **The branch codes were CORRECTED on 2026-12-13**: BR/BNE/BEQ/BGE/BLT/
  BGT/BLE in bits 15-8 = 1..7 (the base word 000400_8/001000_8/.../003400_8);
  the upper BPL..BCS = 128..135 (100000_8...103400_8) were correct. The
  cause of the error -- see the lessons, sec. 5 item 4.
- Feature gating: `-mcpu=vm1g` rejects `div/ash/ashc` ("instruction
  requires: eis") and `fadd` ("fis"), and accepts `mul`; `start` requires
  vm1 (the default is generic -- an error). `llvm-objdump` requires
  `--mcpu=vm1g` for gated instructions (otherwise `<unknown>` -- that is
  the norm: the decoder follows the features).
- The GNU labels `2f/2b` work through the common mechanism.
- `-filetype=obj` + `llvm-objdump -d` -- the round trip works for the full
  set.
- **Fixups (bug No. 1 is closed)**: br8/sob6/pc16/16 are applied in
  multi-instruction sections (including br as the second instruction --
  t4.s: `fe 01` = BR -2 words); the constant extra words are not corrupted
  (xor: `64 00` is intact).
- **Relaxation verified**: forward/backward, the boundary is exactly +127
  words (`br +7f` does not relax) / +128 (relaxes into a 4-byte JMP); Bcc ->
  BRCC_FAR = `B!cc .+6; JMP` (6 bytes: e.g. `02 03` = BEQ 001400_8|+2 ->
  `77 00` JMP -> ext); BR -> JMP (`77 00` + ext). A 16-bit wraparound -- the
  disassembler prints the target modulo 64K ("jmp 0" when the target is
  below zero).
- **Relocations (RELA)**: PCRel references to a global symbol (`.global
  _start`) -> R_PDP11_PC16 in `-r`, the field stays `00 00` (the addend is
  in the relocation) -- the LLVM ELF standard; local symbols are resolved
  and applied in place. A branch to a global symbol conservatively relaxes
  into JMP (like M68k).
- Errors: SOB farther than 63 words back -- a diagnostic; a jump target at
  an odd byte -- a diagnostic.
- Printing: the imm constants and the addresses computed by the
  disassembler are octal ("bne 54", "sub 24, PC", "mark 62"); symbols are
  printed as is.

### 3.3 Closed bugs of the stage (briefly; the full analyses and the history of the sub-steps are in PDP11.md sec. 20)

- **E1.3, fixups**: `applyFixup` wrote to `Data[Fixup.getOffset()+i]`
  instead of `Data[i]` (LLVM 23 passes Data that already points to the
  place of the fixup); after `maybeAddReloc` one must not apply
  adjustFixupValue (RELA zeroes Value) -- an early return on `!IsResolved`.
  The non-bugs explained on the way: a branch to a `.global` relaxes
  conservatively (the M68k canon); pc16 to a global -> a relocation with
  the field 00 00 (a correct RELA).
- **E1.4 (hidden, found on the way)**: directive names were compared
  without the leading dot (".blkw" did not work); `.word`/`.short` are NOT
  generic LLVM directives; the target parses them (the MSP430 pattern).
- **E1.5 (on the way)**: UB -- `createTok(X.lower())` stored a StringRef in
  a temporary std::string (clang "worked", MSVC -- garbage); a writer
  oversight: the generic fixups FK_Data_1/2/4 -> R_PDP11_8/16/32 (the
  non-PCRel symbolic ones -- a relocation TO A SECTION, the LLVM canon).
- **E1.6 (on the way)**: the targets of Bcc/SOB were accepted in any GenOp
  form with a SILENT loss of the modifier ("br 10(R0)" assembled as a jump
  to the address 10_8) -- now only mode 67 (a check of BOTH the mode AND
  the base PC).
- **E1.7, three bugs**: (1) constants in the PC-relative forms (67/77) were
  written RAW, without -(PC after the word) -- the parser folded
  MCConstantExpr into an imm at the operand stage already; the fix: a
  constant of modes 67/77 goes as an EXPRESSION fixup + the hook
  `MCAsmBackend::evaluateFixup` (modeled after ARM; the stock PCRel
  evaluator resolves only together with an Add-symbol) -- it covers
  pc16/br8/sob6; negative targets give wraparound words; (2) the Size
  contract of the disassembler on Fail: a stale value -> an ASSERT crash of
  objdump on an odd tail of a section + a silent desynchronization on
  `<unknown>` in the middle -- Size=2 on an unrecognized word / 0 on a tail
  of < 2 bytes, `suggestBytesToSkip`=2; (3) the unary minus of operands
  ("-2(SP)", "@-2(R0)", "jmp -8.") -- "-" + peekTok "(" = auto-decrement,
  otherwise an expression.
- **A deviation from sec. 0 item 9** (recorded in sec. 20): FPP/CIS/MMU --
  the disassembler REFUSES to decode them (llvm-objdump prints
  `<unknown>`), rather than printing ".word"; the assembler does not accept
  them either. The requirement "they are recognized by neither the assembler
  nor the disassembler" is met; the printing of ".word" from the spec is a
  descriptive intention.

### 3.4 Test coverage (the final state at E2.7; all PASS)

- `llvm/test/CodeGen/PDP11/` -- 24 files (the MachineVerifier in every
  CodeGen RUN; since E2.7 new tests contain -O2 in both pipelines): globals
  (a module without functions), ret, arith-i16 (add/sub/or), consts,
  load-store, globals-access, pointers, branches (if/while/&&/||,
  setcc/select, BIT/TST), branch-relax, switch (a chain of CMP), call (the
  ABI, the CSR mask, an indirect call), args-first, args-stack
  (byval/sret), cc-csr-by-ret, frame (SP-only/FP/VLA/stacksave),
  frame-large (a frame > 32K, the limit of 64K, an offset > 65535), naked,
  musttail, promote-i8-i1, i32-diag (the fatal "until E3" + the
  pass-through of words), libcalls-mem, eh-diag, cpu-flags, unsupported
  (the executable list of honest refusals with owners -- the stages remove
  their lines from it).
- `llvm/test/MC/PDP11/` -- 29: octal, radix, octal-invalid, octal-disabled,
  octal-output (the octal asm output), local-labels{,-invalid,-octal-off,
  -relax}, model-dependent-warn, model-dependent-invalid,
  imm-range{,-invalid}, branch-target-invalid, ins-two-operand,
  ins-one-operand, ins-control, ins-zero-operand, ins-branches, addr-modes,
  ins-eis, ins-fis, ins-vm1, ins-mul, feature-gate-invalid,
  relax-boundaries, relax-invalid, rel-const, elf-relocs.
- `llvm/test/MC/Disassembler/PDP11/` -- 4: pdp11, pdp11-branches,
  pdp11-features, pdp11-unknown.

### 3.5 STAGE E2 SUMMARY -- minimal CodeGen: how it is arranged (completed 2026-12-15)

A condensed replacement of the former step-by-step sec. 3.5-3.10 (step history --
sec. 4.6, decisions and deviations -- PDP11.md sec. 20, E2.1-E2.7 records).

**Working (both llc pipelines, -O0...-O2):** i16 arithmetic (add/sub/or/bic),
load/store i16, globals and pointers (modes 0/1/6/27/37: `(R)`, `@R`, `X(R)`,
`#imm`, `@#A`), branches/comparisons/select + the stock BranchRelaxation, switch as a
CMP chain, calls/returns per the ABI of sec. 7.2 with result-dependent callee-saved
registers, the full frame (FP=R5, CFI, naked, VLA,
frameaddress/stacksave/stackrestore), pass-through of i32/i64 in words, libcalls of
the memory functions, octal asm output (assembled by our own assembler).

**E2 limits -- all honest diagnostics:** target fatal for i32/i64 arithmetic and
comparisons (`до E3` ("until E3")), musttail, va_start, invoke/landingpad
(exceptions are out of the spec's scope, sec. 14.2), libcall without a described
implementation, frame > 64K, calling conventions other than ccc/fastcc;
"LLVM ERROR: Cannot select" for and/xor/mul/shl/div, byte operations, jump tables,
indirectbr, atomics, gep with a variable index, float (the list --
`unsupported.ll`, `i32-diag.ll`, `eh-diag.ll`). All of this is the E3 plan (sec. 4).

**Files (everything in `llvm/lib/Target/PDP11/`):**
- `PDP11TargetMachine.{h,cpp}` -- DataLayout sec. 7.1 (fixed string), Reloc::Static
  (PIC -- E7), CodeModel::Small, TLOF = `TargetLoweringObjectFileELF`, a single
  subtarget per TM; `PDP11PassConfig` (legacy: ISel, BranchRelaxation in
  addPreEmitPass, AsmPrinter); `LLVMInitializePDP11Target` + AsmPrinter registration
  (MSP430 canon). New-PM: `PDP11CodeGenPassBuilder.cpp` (buildCodeGenPipeline,
  BranchRelaxationPass) + `PDP11PassRegistry.def` ("pdp11-isel") +
  `PDP11AsmPrinter.h`.
- `PDP11Subtarget.{h,cpp}` -- features from TableGen (HasMUL/HasEIS/HasFIS/HasMXPS/
  HasVM1/OctalAsm; CPU generic|vm1a|vm1g|lsi11; generic by default); owns InstrInfo
  (with RegisterInfo), FrameLowering and TLInfo by value (MSP430 canon);
  `PDP11TargetTransformInfo` (BasicTTIImpl, no target hooks),
  `PDP11SelectionDAGInfo`.
- `PDP11RegisterInfo.td` -- R0..R7 (SP/PC -- AltNames), PSW; classes: GR16 (MC: all
  8), GR16Alloc (R0,R1,R2,R3,R4,R5 -- R5 last, FP candidate), GR16Ptr (+SP),
  **GR32Pair** {R0_R1, R2_R3, R4_R5} via `RegisterTuples` (sub_hi = the EVEN
  register, sub_lo = the odd one; the enum of the pairs goes AFTER the explicit
  registers, sec. 5 item 51; NOT used on E2 -- the first consumer is E3.8),
  **GR16Odd** {R1,R3,R5} (for MUL -- E3.7); CSR_PDP11_Ret16 (R1..R5, void/i16),
  Ret32 (R2..R5), Ret64 (R4,R5), Intr (E5).
- `PDP11CallingConv.td` -- CC_PDP11/RetCC_PDP11 literally per sec. 7.2: i1/i8 ->
  promote i16; the first argument <= 16 bits and not vararg/split/byval -> R0, the
  rest -- stack 2/2; return in R0..R3 starting from the low word; a large return is
  demoted by the common code to sret (the pointer in R0).
- `PDP11InstrCodeGen.td` (+ the `PDP11MCRel<mc, canonical>` marker in
  `PDP11InstrFormats.td`) -- target nodes PDP11ISD::{Wrapper, RET_GLUE, CMP, BR_CC,
  SELECT_CC, CALL}; CodeGen-only forms (the `PDP11CG` class: isCodeGenOnly,
  `field bits<16> Inst` = 0 -- not emitted directly, hasNoSchedulingInfo):
  MOV_rr/ir/rm/mr/im/rsp, ADD/SUB/BIS/BIC _rr/_ir (two-address `$src1 = $dst`;
  isCommutable -- ADD/BIS), CMP/BIT _rr/_ir (test), CLR/COM/INC/DEC/NEG/SWAB _r
  (RMW, no patterns) + TST_r, PUSH_r/POP_r, RET, BR_cg/Bcc_cg x14 (the
  `cgbrtarget` operand; TargetCC = the Bcc_cg opcode), JMP_cg, SELECT_cg
  (usesCustomInserter), CALL (+ 4 Pat; callseq_start/end -> ADJCALLSTACKDOWN/UP),
  ADDframe, SUBSP_i/ADDSP_i, SUBSP_2/ADDSP_2; `cgmem` = the triple (mode i16imm,
  base GR16 [including R7 for `@#A` and FrameIndex], disp i16imm|symbol);
  ComplexPattern `addr` -> SelectAddr (3 outputs). InstrMapping "CodeGenToMC" (the
  marker on both sides; `PDP11::CodeGenToMC`, binary search, -1 outside the
  relation).
- `PDP11ISelLowering.{h,cpp}` (~1000 lines) -- legalization actions:
  setBooleanContents (ZeroOrOneBooleanContent); i16 -> GR16Alloc; SP = R6;
  GA/ES/BA i16 -> Custom -> Wrapper (the producer; non-PIC "#sym", mode 27);
  BRCOND -> Expand; BR_CC/SETCC/SELECT_CC i16 -> Custom (EmitCMP: TargetCC =
  the Bcc_cg opcode, swapping a non-zero constant into the source via
  getSetCCSwappedOperands); SELECT -> Expand;
  **ADD/SUB/SETCC/BR_CC i32/i64 -> Custom -> fatal `до E3` ("until E3")**
  (ReplaceNodeResults -- an illegal result; LowerOperation -- illegal operands;
  sec. 5 item 57; E3.3-E3.5 will replace them); FRAMEADDR/RETURNADDR/STACKSAVE/
  STACKRESTORE/DYNAMIC_STACKALLOC -> Custom, VASTART -> fatal "E5"; calls (the
  MSP430 canon LowerCCCArguments/LowerCCCCallTo/LowerCallResult):
  LowerFormalArguments (R0 live-in + vreg; the stack -- FixedObject -> load;
  byval/sret), LowerCall (CALLSEQ, outgoing arguments via a copy of SP, the CALL
  node with the mask `csr_pdp11_ret16/32/64` by the CALLEE's result type, an empty
  external symbol name -> fatal), LowerCallResult, LowerReturn/CanLowerReturn,
  musttail -> fatal; **shouldReduceLoadWidth -> false** (narrowing a load to
  < 16 bits is forbidden -- E3.6 revisits this).
- `PDP11ISelDAGToDAG.cpp` -- SelectionDAGISel (a legacy wrapper + a new-PM pass);
  `SelectAddr` -- a port of MSP430MatchAddress (RegBase | FrameIndex, Disp,
  GV/ES/BlockAddr; no CP/JT): a symbol without a base -> `@#A`, with a base -> X(R),
  FI -> X(SP)/X(R5), a register -> `(R)` when Disp == 0, otherwise X(R), "X|C" when
  the bits are zeroable; FrameIndex as a value -> ADDframe; a refusal for functions
  with EH instructions (runOnMachineFunction).
- `PDP11InstrInfo.{h,cpp}` -- copyPhysReg (MOV_rr; a GR16Ptr source -> MOV_rsp);
  spills MOV_mr/rm (checked by REGISTER via `GR16AllocRegClass.contains`, NOT by the
  RC -- the PEI CSR path passes the canonical class); getInstSizeInBytes (2 + 2 x
  extra words by the modes; MOV_im 4/6); analyzeBranch / reverseBranchCondition /
  insertBranch / removeBranch (BR_cg/Bcc_cg and the canonical BR/Bcc; SOB: Cond =
  {SOB, reg}, the target is operand 1, not invertible; RET -> "not analyzable";
  byte accounting); the BranchRelaxation interface (Bcc/BR: an int8 offset in words
  from PC+2; JMP -- any; SOB -> false); insertIndirectBranch -> JMP_cg.
- `PDP11RegisterInfo.{h,cpp}` -- the only TU with GET_REGINFO_TARGET_DESC (the full
  PDP11FrameLowering type is needed before the section, sec. 5 item 52); the RA base
  is R7; getReservedRegs (SP, PC, PSW; with hasFP -- R5 and R4_R5); the CSR by the
  result size; the mask on the call node (getCallPreservedMaskForRetRegs);
  eliminateFrameIndex (ObjectOffset + 2 [return address] + (FP ? 2 : StackSize) +
  SPAdj + imm; negative values < -32768 are brought into range modulo 2^16, > 65535
  -- fatal, sec. 5 item 68); ADDframe -> "mov SP|R5,dst" (+ "add #off,dst"; remove
  when dead).
- `PDP11FrameLowering.{h,cpp}` -- StackGrowsDown, slot 2, LocalAreaOffset -2,
  hasFP = DisableFramePointerElim || VLA || FrameAddressTaken, hasReservedCallFrame =
  !VLA; prologue: PUSH-CSR (spillCalleeSavedRegisters, "mov Rn,-(SP)") -> "sub #n,SP"
  (n = 2 -> "tst -(SP)"; > 0xFFFF -- fatal) -> FP: "mov R5,-(SP); mov SP,R5"; the
  epilogue is symmetric ("add #n,SP" after the CSR restore, CFI lines are skipped);
  CFI (.cfi_def_cfa_offset/.cfi_offset/.cfi_restore/.cfi_def_cfa_register R5); naked;
  eliminateCallFramePseudoInstr (VLA: ADJCALLSTACK -> SUB/ADD SP).
- `PDP11MachineFunctionInfo.{h,cpp}` -- CSR bytes, the sret register, vararg FI;
  `createMachineFunctionInfo`.
- `PDP11AsmPrinter.{h,cpp}`, `PDP11MCInstLower.{h,cpp}` -- the opcode via
  CodeGenToMC (-1 -> fatal `не CodeGen-форма` ("not a CodeGen form")); GenOp triples:
  reg -> (0, Rn, 0), imm/symbol -> (27, PC, imm|expression); memory -- the cgmem
  triple; branches -> MCSymbolRefExpr; RET -> RTS PC; PUSH/POP -> `-(SP)`/`(SP)+`;
  CALL -> JSR PC + mode 1/67/37; the src, dst order is the hardware one; the RMW
  duplicate `$src1` is not carried over.
- `PDP11.td` -- TD includes; `RemapAllTargetPseudoPointerOperands<GR16>` (mandatory
  in LLVM 23); AsmWriter with PassSubtarget; NO asm-matcher (the parser is
  hand-written).

**Assembler output:** a single OCTAL text via the new hook `MCAsmInfo::printInt`
(COMMON MC code: MCAsmInfo.h/.cpp, MCExpr.cpp, MCAsmStreamer.cpp; the default is
decimal, the other targets are unchanged) -- data, .zero/.comm/.p2align/.file/.loc/
ULEB/.cfi_*. The criterion "the asm output of llc is assembled by our own assembler,
the objects byte-for-byte identical" -- the double syntax check in the RUN lines
(sec. 1).

**Deviations from the E2 plan (all fixated in PDP11.md sec. 20):** the minimal
ISelLowering appeared on E2.3 instead of E2.4 (ExpandIRInstsPass dereferences
getTargetLowering() before ISel, sec. 5 item 50); the minimal SUB/ADD SP prologue --
on E2.4 instead of E2.6 (without a frame allocation the X(SP) offsets point into the
caller's frame); the MOV_im form (otherwise "MOV #imm,mem" is not selected); machine
branches -- CodeGen-only BR_cg/Bcc_cg; symbols -- mode 27 "#sym" (not 67: 67/PC-rel
is the PIC mode, E7); the paired auto+/- "CMP -(SP),-(SP)" is not used
(model-dependent class (a) of sec. 1.4 item 3; the single "tst -(SP)"/"tst (SP)+"
are implemented); musttail is diagnosed by the target itself (LLVM 23 has no common
diagnostic); libcalls of the memory functions are already described on E2.7 (the
plan assumed that "there are no libcalls on E2"); the fast setcc cases of sec. 7.6
(SXT/CLR;ADC) are postponed until E4.

### 3.6 Defects found by the E2.7 finalization (a condensed replacement of the former sec. 3.11)

A follow-up review of the spec sec. 17 coverage (+10 tests) found four defects -- not
an honest refusal, but a crash, junk code or non-assemblable text; all are fixed in
E2.7:
1. **libcalls of the memory functions crashed with an access violation**
   (`llvm.memcpy` > 16 bytes, memset/memmove): without a target entry in
   `RuntimeLibcalls.td` the libcall implementation arrives with an EMPTY name ->
   LowerCall built a std::string from nullptr. Fix: `PDP11SystemLibrary`
   (memcpy/memmove/memset) + a guard in LowerCall (sec. 5 item 65).
2. **The new llc pipeline crashed at -O1/-O2** (the LiveIntervals assert "Cannot
   create empty or backwards segment") when ISel created blocks out of number order
   (switch, the select diamond) -- a COMMON LLVM bug: `UnreachableBlockElim`
   renumbers the blocks but reports "unchanged" -> a stale SlotIndexes; reproduces on
   MSP430. Fixed in `llvm/lib/CodeGen/UnreachableBlockElim.cpp` (sec. 5 item 66).
3. **A stack i8/i1 argument was read as a byte** ("Cannot select: load (s8)"):
   DAGCombiner narrowed "trunc (load i16)" before legalization. Fix:
   shouldReduceLoadWidth -> false (sec. 5 item 67).
4. **An FP frame > 32K produced non-assemblable asm** ("-102324(R5)"):
   eliminateFrameIndex normalizes negative offsets modulo 2^16; positive > 65535 --
   fatal (a stack argument with a frame of almost 64K: wrapping would give a silently
   wrong address -- found during review); frame > 64K -- a prologue fatal
   (sec. 5 item 68).
Plus honest diagnostics instead of junk: invoke/landingpad/catchswitch/funclet --
report_fatal_error in ISel on the actual presence of EH instructions, NOT on
hasPersonalityFn (sec. 5 item 69); a libcall without a described implementation --
fatal in LowerCall.

Verified on E2.7: CodeGen/PDP11 24/24; the 9 standard paths -- 1136 (1080 PASS +
55 Unsupported + 1 XFAIL); the extended run -- 6789 (6715 + 58 + 16), 0 failures;
TargetParserTests 29/29; the control build -- 0 MSVC warnings; the user's build --
sec. 6. Three X86 tests `fsafdo_*` require llvm-profdata (built in the control
build).

### 3.7 E2 invariants -- rules confirmed by practice (mandatory in E3+ as well)

1. **Do NOT declare a "copy" pattern `(set RC:$dst, RC:$src)`** -- TableGen generates
   a catch-all matcher branch without an opcode check (our `or` morphed into a
   self-referential `MOV_rr t5(t5)`). Copies -- only COPY -> expandPostRAPseudo ->
   copyPhysReg (sec. 5 item 54).
2. **Two-address forms in a custom inserter (SSA phase, sec. 5 item 91): dst and the
   tied src are DIFFERENT vregs**, as in the ISel output; the "dst = COPY src" copies
   will be inserted by TwoAddressInstructionPass after PHIElim (exiting SSA). An
   explicit chain "%t = COPY %y; %t = COM_r %t" in the inserter gives two
   definitions of %t in SSA form (MachineVerifier: "Multiple virtual register defs
   in SSA form"). The check that the tied operands are identical ("Two-address
   instruction operands must be identical") is enabled only after
   TwoAddressInstructionPass. (E3.2 correction: the former wording "via COPY in the
   inserter" relied on a non-existent verifier message and in practice violated SSA.)
3. **CopyFromReg of an argument -- from the VIRTUAL register + `MRI.addLiveIn`**
   (sec. 5 item 55).
4. **analyzeBranch: a terminator that is not a branch (RET) -> "not analyzable"**
   (sec. 5 item 56).
5. **Flags:** every form that sets flags -- `Defs = [PSW]`; the one reading flags --
   `Uses = [PSW]` (Bcc; in E3 -- ADC/SBC/ROL/ROR/SXT, sec. 4). "Compare +
   branch" exists in MIR only as ONE pseudo-terminator BRCC_* until the last
   pass before emission (the E2.5 fix, sec. 3.11): never select CMP/TST/BIT
   and Bcc as two separate instructions -- a phi copy or a spill would get
   between them (MOV sets N/Z). A phi predecessor MAY contain a BRCC (the
   copies are inserted before the pseudo; the history of the select diamond
   and the RegAllocFast spills -- sec. 5 item 60); a new diamond (select,
   a multiword compare) MAY be created inside a call sequence: the inserter
   sets the call frame size of EVERY new block (the fix of defect (b), sec.
   3.13 -- a rule for the inserters of E3.4/E3.5 as well). The COPY pseudo
   does not declare PSW -- use real
   forms (MOV_rr) inside a flag chain.
6. Two-address RMW forms: `Constraints = "$src1 = $dst"`.
7. A new CodeGen form = an InstrMapping row (PDP11MCRel) + a case in MCInstLower +
   the size in getInstSizeInBytes (if the form survives ISel).
8. imm only in -32768..65535 (an emitter assert; an assembler diagnostic).
9. Every new test -- per the RUN template of sec. 1 (both pipelines, -O2, the
   verifier, the double syntax check); tests at -O0 only were hiding the new-PM
   crash (sec. 5 items 66, 72).
10. Frame offsets: negative ones are normalized modulo 2^16; > 65535 -- fatal; a
    frame > 64K -- fatal (sec. 5 item 68).
11. Common LLVM code is modified only when necessary; every file is listed in sec. 6
    with a justification and the "upstream candidate" mark.

### 3.8 Results of E3.1 -- libcall names and fallback paths (what has been built)

- **Common code (one go):** `PDP11SystemLibrary` in
  `llvm/include/llvm/IR/RuntimeLibcalls.td` --
  `(add (sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut,
  PDP11DefaultOptOutInt128, PDP11AtomicOptOut,
  DefaultRuntimeLibcallImpls_f128))`: **196 names** (verified by decoding
  `SystemAvailableImpls` of the pdp11 block in `RuntimeLibcalls.inc`:
  `e31-decode-bitset.ps1 -Arch pdp11 -Names`, the reference
  `e31-pdp11-set.txt`): integers i16/i32/i64 -- 28
  (`__{mul,div,mod,udiv,umod}{hi,si,di}3`, `__{ashl,ashr,lshr}{hi,si,di}3`,
  `__clz{si,di}2`, `__popcount{si,di}2`); soft-float f32/f64 -- 42
  (`__{add,sub,mul,div}{sf,df}3`, `__{eq,ne,ge,lt,le,gt,unord}{sf,df}2`,
  `__powi{sf,df}2`, `__extendsfdf2`, `__truncdfsf2`,
  `__fix{,uns}{sf,df}{si,di}`, `__float{,un}{si,di}{sf,df}`); libm f32/f64
  -- 114; memcpy/memmove/memset; malloc/calloc/free; fenv (4);
  `__clear_cache`, `__llvm_deoptimize`. Opt-out: i8 (5), i128 (22 -- a filter
  by `Provides`), `__mulosi4`/`__negsi2`/`__negdi2`, f16/bf16 without f128
  (17), f128 (81 -- the ready-made filter `_F128`), `_chk` (3), atomics (129
  -- `!foreach` over `LibCalls__sync`/`LibCalls__atomic`/the sizes 1..16),
  EH `_Unwind_Resume`/`__cxa_end_cleanup`.
- **`PDP11TargetLowering` (the actions are grouped and commented):**
  mul/div/rem i16 -- LibCall (the generic code builds the calls itself); the
  shifts i16/i32/i64 -- Custom (`LowerShiftLibCall`; for i32/i64 -- one call
  in `ReplaceNodeResults`, except a shift by a constant that is a multiple
  of 16 -- that one the generic code decomposes into word moves);
  CTPOP/CTLZ/CTTZ i16/i32/i64 -- Custom (`LowerBitCounting`, `lowerCTTZ16`,
  `lowerCTTZWide`, `makeBitCountingLibCall` + the hook
  `splitValueIntoRegisterParts`); SDIVREM/UDIVREM i16 -- Custom -> sdiv +
  srem (`LowerDIVREM`); MULHS/MULHU/SMUL_LOHI/UMUL_LOHI i16 -- Expand;
  UMULO/SMULO i16/i32/i64 -- Custom -> an honest diagnostic
  `reportFatalMulOverflow` (E3.8/E3.14); `isCheapToSpeculateCttz/Ctlz` ->
  true. Soft-float f32/f64 -- without target code (the generic code,
  SofterFloat; the CC tables did not change).
- **The E2.4 defect is fixed**
  (`PDP11InstrInfo::storeRegToStackSlot`/`loadRegFromStackSlot`): the check
  went through `GR16AllocRegClass.contains(Reg)`, and `contains` does not
  understand virtual registers -- an explicit spill at -O2 (Greedy) would
  have been fatal (it was hidden by the folded spills of RegAllocFast); now
  the check goes by the class (`GR16AllocRegClass.hasSubClassEq(RC)`).
- Tests: `libcalls.ll` (new: mul/div/rem i16/i32/i64, sdivrem/udivrem,
  shifts, bit counting, soft-float -- arithmetic, comparisons as a value,
  conversions, memory, arguments/returns; CHECKs for exactly one call per
  operation), `unsupported.ll` (reworked), `libcalls-mem.ll` (the header).
  Verification: CodeGen/PDP11 25/25; 9 sets -- 1137; extended -- 5652;
  TableGen 5/5; sweep 120/120 + 40 round-trips; the user's build and the
  replay stand -- sec. 6.

### 3.9 Results of E3.2 -- i16 logic: and / xor / not / bswap (what has been built)

- **Target code only** (`llvm/lib/Target/PDP11/`), no legalization actions
  -- everything with the patterns of `PDP11InstrCodeGen.td`:
  - `and x, c` -> `bic #~c, x`: a Pat on `BIC_ir` with the `SDNodeXForm
    inv16imm` (the inversion of the mask; the type of the constant is i32, so
    that `InstrEmitter` does not sign-extend it to a negative value: the
    masks are printed unsigned -- `#177400`, `#177776`, `#100000` -- as in
    the spec, sec. 7.4);
  - `and x, y` -> `com t; bic t, x`: the pseudo `AND_rr` (usesCustomInserter,
    the expansion in `EmitInstrWithCustomInserter`: `%t = COM_r %src2;
    %dst = BIC_rr %src1, %t`, the tied pair has different vregs -- sec. 3.7
    item 2);
  - `xor x, y` -> `xor Rsrc, Rdst`: `XOR_rr` (the RMW class; the canonical
    `XOR` got `PDP11MCRel<"XOR", 1>`; in MCInstLower the leading register is
    ONE MCOperand, not GenOp); `xor x, c` -> the pseudo `XOR_ir` (the
    inserter: `%t = MOV_ir c; %dst = XOR_rr %src1, %t`); `xor x, -1` ->
    `COM_r` (the `not` pattern, more specific than the general xor patterns);
  - `llvm.bswap.i16` -> `SWAB_r`;
  - the reading one-operand forms (`COM/INC/DEC/NEG/SWAB_r`) became
    two-address (`$src = $dst`, the input `$src`), `CLR_r` -- without an
    input;
  - `and_su` (the input of the BIT patterns) got the predicate `hasOneUse`
    -- before E3.2 it was missing, and BIT absorbed a multiply used `and`.
- **Started working on the way** (there was "Cannot select"): `zext i8 ->
  i16` of a truncated value, i1 masks, `fneg`/`fabs` of soft-float (the sign
  in the high word: `xor` / `bic #100000`), a VLA of an odd size ("add #1;
  bic #1"), i32/i64 and/xor (word-wise).
- **A tool (common code):** PDP11 support in
  `llvm/utils/UpdateTestChecks/asm.py` (`ASM_FUNCTION_PDP11_RE`,
  `scrub_asm_pdp11`, the handler `pdp11`) + the test
  `llvm/test/tools/UpdateTestChecks/update_llc_test_checks/pdp11-function-name.test`
  (`Inputs/pdp11_function_name.ll{,.expected}`):
  `update_llc_test_checks.py` generates CHECK lines for PDP11.
- **On the way:** the clang warning `-Wunused-private-field` in
  `MCTargetDesc/PDP11MCCodeEmitter.cpp` (the unused field `Ctx` since E1)
  -- eliminated.
- Tests: `and-or-xor.ll` (new: and/xor/or x {reg,reg}/{reg,imm}, not, bswap,
  `and x, ~y`, zext i8, an i1 mask, BIT patterns, a multiply used `and` in
  cmp, i32/i64, fneg/fabs, VLA; a MIR check of the step's criterion:
  `COM_r` -> `BIC_rr` back to back, without copy cycles -- the RUN lines
  `-stop-after=finalize-isel` in both pipelines), `unsupported.ll` (and,
  xor, bswap, zext, fneg, fabs are removed). The existing tests did not
  change: the asm/objects of all the former positive tests are byte-for-byte
  equal to E3.1 (the replay stand, phase 2, except the known `call.ll` -O2).
  Verification: CodeGen/PDP11 26/26; 9 sets -- 1138; extended -- 5652; sweep
  126/126 + 42 round-trips; the user's build and the replay stand -- sec. 6.

### 3.10 Results of E3.3 -- multiword ADD/SUB i32/i64 (what has been built)

- **Target code only**, no new legalization actions:
  - `ReplaceNodeResults(ADD/SUB i32/i64)` (the Custom action since E2.4)
    builds the target node `PDP11ISD::ADD32/ADD64/SUB32/SUB64` (the result
    is 2/4 i16 words lo...hi, the operands are the words a0..., b0...; the
    words are an `EXTRACT_ELEMENT` cascade, the common helper
    `getWideWords`, which is also used by cttz i32/i64) and returns its
    words packed into `BUILD_PAIR` -- the contract of `CustomLowerNode`: one
    value per node result (the ARM canon `ExpandREAD_REGISTER`);
  - the node is matched by the pseudos `ADD32/ADD64/SUB32/SUB64`
    (usesCustomInserter, without tied operands); a constant as the second
    operand -> the pseudos `ADD32I/ADD64I` (the words of the constant are
    `i16imm`; "x - c" does not reach the node: DAGCombiner canonicalizes it
    into "add x, -c", that is why there are no SUB...I forms);
  - the expansion in `EmitInstrWithCustomInserter` (FinalizeISel, SSA) -- a
    single loop: `a[0] += b[0]`; for I = 1..n-1: { a[J] += C for J = I..n-1;
    a[I] += b[I] } -- exactly the sequence of sec. 7.4 ("ADD b0,a0; ADC a1;
    ADC a2; ADC a3; ADD b1,a1; ADC a2; ADC a3; ADD b2,a2; ADC a3; ADD
    b3,a3"; subtraction -- SUB/SBC symmetrically); in the ...I form the zero
    words of the constant are skipped together with their ADC ("+1" = "add
    #1,lo; adc hi", "+0x10000" = "add #1,hi"); the words with a dead result
    are not computed (the inserter counts up to the last live word --
    DeadMachineInstructionElim does not delete instructions with a def PSW);
    the results of the pseudo are replaced with the final vregs
    (`replaceRegWith`);
  - new forms: `ADC_r`/`SBC_r` (unary RMW, tied, **Uses = [PSW]**, Defs =
    [PSW]) -> CodeGenToMC `ADC`/`SBC`; size 2; MCInstLower -- a one-operand
    list;
  - NEG i32/i64 and "c - x" -- the general form (the zeros are materialized
    by "mov #0").
- **Verified with a model:** `e33-sim.py` -- a simulation of the generated
  chain (words + the flag C) against Python big integers: 809 604 cases (i32
  exhaustively over the boundary words x 4 forms, random and boundary cases
  for i64), 0 mismatches; the negative control `e33-sim-naive.py`: the naive
  order "add lo; add hi; adc ..." is wrong exactly on the case of sec. 7.4
  (0x0000FFFFFFFFFFFF + 1 -> 0x00010000FFFF0000 instead of
  0x0001000000000000).
- **Started compiling on the way** (there was the fatal
  `ADD/SUB i32/i64 —  этап E3` ("stage E3")): `llvm.{u,s}add/sub.with.overflow i32/i64` -- the
  value (the generic code folds UADDO into ADD32); `mul i32 %x, 3` after the
  replacement by shl+add (shl is a libcall); an i128 add reaches the honest
  `сравнения i32/i64` ("i32/i64 comparisons"). The overflow bit, a GEP with
  an i32 index and the like are still an honest fatal (the comparisons are
  E3.4/E3.5).
- Tests: `i32.ll` (16 functions), `i64.ll` (15), `i64-carry.ll` (8) -- new;
  the CHECK/OPT lines were generated by `update_llc_test_checks.py` (the
  support is from E3.2); by hand -- the MIR checks of the criterion (RUN
  `-stop-after=finalize-isel`, both pipelines: `ADD_rr`/`ADC_r`/`SUB_rr`/
  `SBC_r` back to back, for i64 all 10 instructions of sec. 7.4 in order,
  without SETCC/SELECT_cg) and the OBJ ones (the encodings: `adc R1` =
  41 0b, `sbc R1` = 81 0b); `i32-diag.ll` -- the fatal sections of ADD/SUB
  are removed (the comparisons remain); `unsupported.ll` -- the `uaddov`
  section (the overflow bit -> the fatal about the comparisons). The
  existing tests did not change (the replay stand: byte-for-byte against
  E3.2, except the known `call.ll` -O2). Verification: CodeGen/PDP11
  29/29; 9 sets -- 1141; extended -- 5652; sweep 144/144 + 48 round-trips;
  the user's build and the replay stand -- sec. 6.
- **THE E2.5 DEFECT FOUND IN E3.3 (FIXED in the next step -- sec. 3.11; the
  text below is the record of how it was found; CRITICAL: silently wrong
  code): phi copies between the compare and the conditional branch.** `llvm::findPHICopyInsertPoint`
  (PHIEliminationUtils.cpp) places the copy of the PHI source before the
  first TERMINATOR of the predecessor block; in our target CMP/TST/BIT are
  not terminators -> the copy ends up between the compare and the `Bcc`, and
  after RA (or after RegAllocFast folds it into a spill) it is a `MOV` that
  sets N/Z -- the branch reads foreign flags. At -O1/-O2 the E2.5 protection
  (the "fresh" blocks copyT/copyF of the SELECT_cg diamond) is removed by
  Early Tail Duplication: copyT contains only `BR`,
  `TailDuplicator::duplicateSimpleBB` folds it and redirects the `Bcc`
  straight into merge -- the copy of the true value gets into the compare
  block. It shows up when the phi copy is not folded into a register
  (pressure, spills):
  - **-O0:** `br i1 %c, label %merge, label %other`, where merge starts
    with a PHI (including loops with a phi on the back edge) -- the
    reproducer `R:\etc\temp\opencode\e33-phi.ll` (`phi_edge`, `phi_fall`,
    `loop_phi`: `tst R1; mov R0, 4(SP); beq` -- `beq` reads the Z of the
    `mov`, not of the `tst`);
  - **-O1/-O2:** a select under pressure -- `e33-sel.ll` (`sel_press`:
    `tst R2; mov R0, R2; beq`); the same on the user's build with the E3.2
    code (checked on 2026-12-17) -- the defect dates back to E2.5 and has
    nothing to do with E3.3;
  - **one wrong code is pinned in the suite:** `call.ll: farloop` at -O0
    (both pipelines): `cmp R1, R2; mov R1, 10(SP); mov R0, 12(SP); bge` --
    the CHECK lines from E2.6 fix the erroneous sequence. A scan of all the
    positive tests at `-O0/-O1/-O2` x both pipelines
    (`e33-scan-hazard.ps1`): the only hit; the new E3.3 tests are clean. The
    branches only by C (`bcs/bcc`) are correct in this situation -- MOV does
    not touch the flag C; eq/ne/signed/`bhi/blos` are wrong.
  The ADD/ADC/SBC chains are not affected by the defect: they are inside a
  block, and PHIElim inserts copies only before a terminator.
  **Fix proposal (suggestion: a separate step BEFORE E3.4/E3.5, which build
  new CMP+Bcc pairs):** make the "compare + branch" pair inseparable for all
  the generic passes -- (a) a single pseudo-terminator `BRCC` with the
  operands of the compare (without PSW operands), expanded into CMP+Bcc
  after RA (`expandPostRAPseudo` or pre-emit); `analyzeBranch` returns Cond
  = [the compare opcode, the operands..., the Bcc opcode];
  `insertBranch`/`reverseBranchCondition`/BranchRelaxation work through
  Cond; the SELECT_cg insertion merges the preceding CMP into the branch; or
  (b) `isTerminator` on the compare form chosen ONLY by the branch patterns
  (+ the same analyzeBranch). Partial measures are no good: explicit copies
  in copyT/copyF (the MSP430 Select16 canon) fix only select (a PHI in a
  general CFG remains); "sinking CMP towards the branch" post-RA breaks when
  the copy corrupts a register operand of the compare (`tst R2; mov R0, R2;
  bcc`). -- Implemented in the next step (sec. 3.11; three deliberate
  deviations from this sketch).

### 3.11 Results of the E2.5 fix -- "compare + branch" as one pseudo-terminator (what has been built)

- **Target code only, no new legalization actions, no common LLVM code.**
  The cause (sec. 3.10): `findPHICopyInsertPoint` returns the FIRST
  TERMINATOR of the predecessor block, CMP/TST/BIT were not terminators ->
  `CMP; COPY; Bcc`, and after RA the copy is a MOV that sets N/Z. The fix
  makes the pair inseparable by construction: in MIR there is no separate
  compare instruction until the last pass before emission.
  - **The ISD nodes** (`PDP11InstrCodeGen.td`): the node `PDP11ISD::CMP`
    with glue is GONE. The compared values are operands of the consumer:
    `BR_CC` = (Chain, Dest, TargetCC, LHS, RHS), `SELECT_CC` = (TrueV,
    FalseV, TargetCC, LHS, RHS); `EmitCMP` (LowerBR_CC/LowerSETCC/
    LowerSELECT_CC) only swaps a constant into the source and returns the
    TargetCC -- the opcode of Bcc_cg. The priority of the forms is the old
    one (the constant 0 -> TST/BIT before the register forms; `and_su` --
    the predicate hasOneUse).
  - **Selection**: `BRCC_rr`, `BRCC_ir`, `BRCC_r` (TST), `BRBIT_rr`,
    `BRBIT_ir` -- isBranch + isTerminator, Uses = Defs = [PSW]; operands:
    $cc (the opcode of Bcc_cg), the compare operands in the hardware order
    "source, destination", the MBB label. Any copy (PHIElimination,
    `TailDuplicator::appendCopies`, the spills of the register allocator)
    is inserted BEFORE the first terminator, i.e. before the compare.
  - **select**: five pseudos `SELECT_cg_rr`, `SELECT_cg_ir`, `SELECT_cg_r`,
    `SELECT_cg_bit_rr`, `SELECT_cg_bit_ir` (the same operands plus the two
    values); the custom inserter builds the same diamond, but its branch
    is the same `BRCC_*`. When Early Tail Duplication removes the empty
    copyT block, the phi copy of the true value lands before the BRCC --
    before the compare.
  - **The forms `CMP_rr`, `CMP_ir`, `TST_r`, `BIT_rr`, `BIT_ir` and all
    `Bcc_cg` have no patterns any more**: only the expansion produces them
    (they keep `PDP11MCRel`, the sizes and the MC lowering).
  - **The branch interface** (`PDP11InstrInfo`): `analyzeBranch` returns
    Cond = {Bcc, the compare form, the operands of the compare} (Cond[0] is
    still the Bcc opcode -- the convention of E2.3; `reverseBranchCondition`
    changes only it); `insertBranch`/`removeBranch` build/remove the
    terminator AS A WHOLE (the compare stays with its branch; the registers
    of the operands are still live there); the size of the pseudo is 4
    bytes (6 for the forms with an immediate) -- in `getInstSizeInBytes`
    and in the byte counters of both functions; `isBranchOffsetInRange`
    subtracts the compare (the pass measures BrOffset from the START of the
    instruction, and Bcc is at its end); `getBranchDestBlock` -- the last
    explicit operand. The path "bare Bcc/Bcc_cg, Cond = {opcode}" is kept
    (MC consumers, the future selection of SOB).
  - **The expansion** -- the pass `PDP11ExpandBRCC` (`PDP11ExpandBRCC.cpp`,
    the name `pdp11-expand-brcc` in both pipelines: legacy --
    `PDP11PassConfig::addPreEmitPass2`; new --
    `PDP11CodeGenPassBuilder::addPreEmitPass2` + a row in
    `PDP11PassRegistry.def`; the body --
    `PDP11InstrInfo::expandCompareBranch`): BRCC_* -> "CMP/BIT/TST +
    Bcc_cg" in place. It is the LAST pass that touches instructions:
    BlockPlacement, BranchFolder (tail merging after the placement) and
    BranchRelaxation still see the fused form.
- **Deviations from the sketch of sec. 3.10** (all three are deliberate):
  1. not a pseudo "with the operands of the compare" selected next to a
     separate CMP node, but the compare operands travelling in the consumer
     nodes -- no dependence on the adjacency of two instructions, no glue;
  2. Cond = {Bcc, the compare form, the operands}, not "the compare opcode
     first": Cond[0] stays the Bcc (the asserts and the E2.3 convention);
  3. the expansion is in `addPreEmitPass2`, NOT in `expandPostRAPseudo`:
     in LLVM 23 ExpandPostRAPseudos runs BEFORE the second scheduler,
     BlockPlacement (+ BranchFolder after the placement) and the target
     BranchRelaxation (sec. 5 item 112). With the early expansion the pair
     would again exist separately for the layout passes (tail merging would
     carry a Bcc away without its compare into a separate block -- valid,
     but again two instructions that a new pass could separate).
- **Why it is enough** (what else could set flags between the pair): the
  schedulers cannot -- the pair is one instruction; the register allocator
  inserts reloads at the use, i.e. before the pseudo; `BranchFolder::
  HoistCommonCode` was checked separately (the probe `e25fix-hoist.ll`) --
  it is NOT a source of the defect: Bcc has an IMPLICIT REGISTER use of
  PSW, so `findHoistingInsertPosAndDeps` recognizes the flag-setting
  instruction before a conditional branch and does not separate them (a
  false alarm that was checked before being written down). The branch
  itself (BR/JMP) does not touch flags.
- **Tests** (the RUN-line template):
  - `cmp-branch.ll` (new, 13 functions, 14 RUN lines): a phi on the
    taken/fallthrough edge, signed/unsigned compares, a compare with a
    constant, a bit test, an i32 phi (two copies), a loop with phis, select
    under pressure, a select of loaded values, a select on a bit test and
    on a constant -- in every function the compare and its branch are
    adjacent (CHECK-NEXT/OPT-NEXT), every phi copy/spill stands before the
    compare. MIR (`-stop-after=finalize-isel`, both pipelines): BRCC_r /
    BRBIT_ir with their operands; in the whole module after ISel there is
    not a single CMP/TST/BIT nor Bcc_cg (MIR-NOT with a regex over the
    whole dump). EXP (`-stop-after=pdp11-expand-brcc`): the pair is back,
    adjacent. OBJ: the encodings of the four forms and of Bcc.
    **Negative control**: on the user's build with the E3.3 code 9 of the
    14 RUN lines fail (the adjacency at -O0/-O2, OBJ, MIR, EXP); the
    service ones (asm/obj/mc/diff) pass.
  - `call.ll: farloop` (-O0) -- the pinned wrong sequence is replaced: the
    phi copies of the loop counters (`mov R0, R3` and two spills) stand
    BEFORE `cmp R0, R1; bge`; the OBJ offsets changed (the function grew by
    12 bytes -- the price of the correct order at -O0: the phi copy of the
    counter now precedes the compare, so RegAllocFast can no longer let the
    copy reuse the register of the compare operand).
  - `i64.ll: press` (-O2) -- R2 and R5 swapped and one spill moved (the
    greedy allocator: the compare no longer occupies a slot of its own, so
    the weights of the live ranges changed); re-pinned from the tool
    (`e25fix-repin.py`).
  - `branches.ll: while` (-O2, not pinned in the test): the loop header
    became one instruction shorter (`mov; BRCC_ir` instead of `mov; cmp;
    bcc`), fell under the tail-duplication threshold (TailDupSize = 2) and
    is duplicated into both predecessors: a guard at the entry and an
    inverted `ble` on the back edge instead of `br` -- one branch less per
    iteration. The -O0 output of the test did not change.
- **Verification**: the reproducers `e33-phi.ll` (-O0) and `e33-sel.ll`
  (-O2) -- `tst; beq` / `cmp; bcs` / `tst; beq` adjacent in both pipelines;
  the hazard scan over all the positive tests -- 150/150 runs, 0 hazards
  (before the fix: `call.ll: farloop` -O0). A comparison of the asm of all
  the tests with the outputs of the E3.3 control build saved by the replay
  stand (`e25fix-asmcmp.py`, 96 variants): 90 are identical, in 6 only
  three functions differ (`farloop` -O0, `press` -O2, `while` -O2 -- both
  pipelines; legacy and the new PM give the same result). CodeGen/PDP11
  30/30; 9 sets -- 1142 = 1086 + 55 + 1; extended -- 5652; sweep 150/150 +
  50 round-trips; the user's build -- sec. 6. An extra probe outside the
  regression -- 44 files with debug info of `llvm/test/DebugInfo/X86/dbg*`
  x -O0/-O2 x both pipelines (176 runs, `e25fix-extra.ps1`): 127 are
  compiled, 36 are honest refusals, 13 are not ours (byte loads -- E3.6;
  the module verifier of three of those files; one verifier failure --
  defect (b) -- fixed later, sec. 3.13); the classification is THE SAME before and after the
  fix (checked on the E3.3 build).
- **Open defects found on the way (both existed BEFORE the fix -- checked
  on the E3.3 build; NOT fixed here -- outside the step; a separate step
  is recommended BEFORE E3.4/E3.5, which will build new diamonds).**
  STATUS 2026-12-18: (a) is FIXED -- sec. 3.12 (its real scope turned out
  wider than written here: ANY "add FI, imm" as a value, at every opt level
  including -O0); (b) is FIXED too -- sec. 3.13 (at -O1..-O3, any call with
  at least two arguments: the attribute of the block, not the structure of
  the sequence).
  - **(a) A crash (an honest fatal) on select of i32/i64 stack-passed
    arguments at -O1/-O2/-O3** (both pipelines; -O0 is not affected -- as
    it looked from these reproducers; FIXED -- sec. 3.12).
    Reproducers: `e25fix-sel32.ll`, `e25fix-sel32a.ll`, `e25fix-sel64a.ll`.
    Mechanism: DAGCombiner pushes the select through the two loads
    (`load(select c, @b, @c)`); the addresses are FrameIndex and
    `add nuw FrameIndex, 2`; the pattern of ADDframe
    `(add frameindex:$fi, imm)` takes the FrameIndex NODE directly as an MI
    operand, and then `selectFrameIndexValue` (the same FrameIndex is also
    needed as a VALUE by the select) morphs that node into
    `ADDframe fi, 0` -- the first instruction turns into
    `ADDframe %vreg, 2` WITHOUT a FrameIndex operand: PEI does not
    eliminate it, in the AsmPrinter -- "MachineInstr without a CodeGenToMC
    entry". Pinned in `unsupported.ll` (SEL32ARG). Variants with globals,
    allocas and pointers are compiled normally. Fix proposal: in the
    pattern of ADDframe take a FRESH target frame index (an `SDNodeXForm`
    like `inv16imm_XFORM`: `CurDAG->getTargetFrameIndex(...)`, as SelectAddr
    does) or select `add fi, imm` in C++; alternatively teach the expansion
    of ADDframe the form with a register base ("MOV_rr; ADD_ir").
  - **(b) A MachineVerifier failure when a select diamond sits inside a
    call sequence**: `-O2 -verify-machineinstrs` on
    `llvm/test/DebugInfo/X86/dbg-value-no-crash.ll` (legacy; in the new PM
    the verifier runs only at the end, after PEI removed the pseudos):
    "Call frame size on entry does not match value computed from
    predecessor" x 60. Mechanism: the scheduler places the SELECT between
    CALLSEQ_START and the CALL (its value is an argument of the call), the
    custom inserter splits the block there -- ADJCALLSTACKDOWN remains in
    the first block, ADJCALLSTACKUP is in the merge block, which has one
    more predecessor; with a reserved call frame the final code is correct
    (PEI removes both pseudos), i.e. this is a verifier failure, not wrong
    code. Fix proposal: in the inserter of the select diamond, when the
    pseudo lies inside a call sequence, duplicate the head of the sequence
    (from ADJCALLSTACKDOWN up to the pseudo) into both arms of the diamond;
    (2026-12-18: (a) was fixed in its own step at the user's instruction,
    sec. 3.12; (b) -- in the next one, sec. 3.13: this proposal was NOT
    used -- the upstream canon (the block attribute `CallFrameSize`) is
    enough and does not duplicate instructions).

### 3.12 Results of the fix of open defect (a) -- the ADDframe pattern takes a fresh TargetFrameIndex (what has been built)

- **Target code only, two files; no common LLVM code, no new actions.**
  `PDP11InstrCodeGen.td`: the XForm `to_tframeindex` (the canon of RISCV and
  Sparc) + the PatLeaf `tfi_leaf`; the pattern of ADDframe is now
  `(add tfi_leaf:$fi, (i16 imm:$off))`. `PDP11ISelDAGToDAG.cpp`: only the
  comment of `selectFrameIndexValue` (the C++ is unchanged).
- **The real scope of the defect -- MUCH wider than sec. 3.11 described
  it.** Sec. 3.11 said "select of i32/i64 stack-passed arguments at -O1+;
  -O0 is not affected". The probes of this step (`fixa-probe1.ll`,
  `fixa-probe2.ll`: -O0..-O3 x both pipelines, the verifier on) showed on
  the E2.5-fix build:
  - CRASHES AT EVERY LEVEL INCLUDING -O0: any "add FI, imm" that survives
    in the DAG as a VALUE -- the address of a field of a local returned
    (`ret i16 (ptrtoint (gep %local, 1))`), passed to a call (`call @g(ptr
    %local.field)`), stored (volatile), the field of a byval argument;
    i.e. the everyday `&local.field`. A reproducer of five lines: `%q =
    alloca i32; %r = getelementptr i32, ptr %q, i32 1; ret i16 (ptrtoint
    ptr %r to i16)`.
  - Crashes at -O1/-O2/-O3 only: select of i32/i64 stack-passed arguments
    (the form recorded in sec. 3.11; at -O0 the loads stay in the arms of
    the diamonds).
  - Compiles: the forms where the constant does not sit directly on the FI
    when selection sees it -- DAGCombiner reassociates `add (add FI, c), x`
    into `add (add FI, x), c`, a load/store absorbs `add FI, c` through
    SelectAddr, the offset folds away (`add FI, 0` -> FI). That is why the
    30 tests of the suite never hit it: the E2.6 shapes were "the alloca's
    own address" (offset 0 -- selected by C++) and loads/stores.
  - In every case it was an honest fatal (the AsmPrinter: "MachineInstr
    without a CodeGenToMC entry"), never wrong code: ADDframe has no MC
    form, and PEI skips it (there is no frame-index operand to eliminate).
- **The mechanism** (the ISel dump `-debug-only=isel`, `fixa-dag-single.txt`):
  the leaf `frameindex:$fi` of a pattern gets into the machine node AS IS
  (the matcher: `OPC_RecordChild0` + `OPC_MorphNodeTo1<ADDframe>` with two
  operands -- the raw FrameIndex node and the target constant):
  ```
    t3: i16 = ADDframe FrameIndex:i16<0>, TargetConstant:i16<4>      <- matched
    t1: i16 = ADDframe TargetFrameIndex:i16<0>, TargetConstant:i16<0> <- the node
    t3: i16 = ADDframe t1, TargetConstant:i16<4>                      <- broken
  ```
  The FrameIndex node still has a user (the first ADDframe itself), so
  `DoInstructionSelection` does not skip it as dead; `selectFrameIndexValue`
  selects it as a VALUE (one use -> `SelectNodeTo`, a morphing IN PLACE;
  several uses -> `ReplaceNode`, a replacement of ALL uses) -- and the `$fi`
  operand of the first ADDframe turns into the result of the second. The
  multi-use case of sec. 3.11 is the same thing: the select holds the
  FrameIndex as a value.
- **The fix**: a pattern must never put the raw FrameIndex node into an MI
  operand -- only a TargetFrameIndex, a fresh target leaf
  (`CurDAG->getTargetFrameIndex`, as SelectAddr has always done). Target
  leaves are appended to the DAG after the linearized order and are never
  visited by Select; the morphing/replacement of the FrameIndex node then
  touches only its VALUE users (CopyToReg, ADD_rr, ...), which is what
  `selectFrameIndexValue` is for. The generated matcher: `OPC_CheckOpcode
  FrameIndex`, `OPC_CheckPredicate`, `OPC_EmitNodeXForm, 1, 0`,
  `OPC_MorphNodeTo1 <ADDframe>` (two operands: the XForm result and the
  target constant).
- **Why a PatLeaf**: an instruction pattern with an implicit result (`[(set
  $dst, ...)]`) has no result dag where an XForm could stand; a PatLeaf with
  the XForm in the SOURCE carries it into the implicit result (the same form
  as `inv16imm` of E3.2). In a `def : Pat` the XForm stands in the result
  (RISCV: `(ADDI (iPTR (to_tframeindex $fi)), 0)`).
- **After the fix** (both pipelines give the same code):
  - ISel: `addr_ret` -- `%0 = ADDframe %stack.0, 2`, the FI node is dead;
    `addr_byval` (-O0) -- `%0 = ADDframe %fixed-stack.0, 0` (the dead copy
    of the byval pointer, removed by PEI -- the E2.6 code) and `%1 =
    ADDframe %fixed-stack.0, 2`; `sel_i32` (-O2) -- four pseudos with their
    own frame index: `nuw ADDframe %fixed-stack.1, 2`, `nuw ADDframe
    %fixed-stack.3, 2` (the high halves), `ADDframe %fixed-stack.1, 0`,
    `ADDframe %fixed-stack.3, 0` (the low halves), two diamonds with BRCC_r.
  - Final code: `mov SP, Rx; add #off, Rx` (with FP: `mov R5, Rx; add #-2,
    Rx`). `sel_i32` (-O2): `tst R0; bne`; `mov SP, R1; add #4, R1`; `tst R0;
    beq`; `mov SP, R0; add #6, R0; br`; ...; `mov @R0, R0; mov @R1, R1; rts
    PC`. Correct but long: the addresses of the halves are computed in
    registers (2 diamonds for i32, 4 for i64) instead of loading in the arms
    (`mov 4(SP), R1` / `mov 10(SP), R1`) -- DAGCombiner's
    `simplifySelectOps` folds the offsets of the two loads into the select
    of the addresses. A candidate for E4 (sec. 4.5): to keep the loads in
    the arms of the diamond (the target hook `shouldSinkOperands` or a
    target combine) -- not before E3.4/E3.5.
- **Tests**:
  - `frame-value.ll` (new, 9 functions, 14 RUN lines): the address of a
    field of a local returned / passed to a call / stored volatile, a field
    of a byval argument, both forms in one function (offset 0 -- no "add";
    offset 4), the offset folded away, a frame with FP, select of i32/i64
    stack-passed arguments. Pinned: `mov SP, Rx` + `add #off, Rx` adjacent
    (CHECK-NEXT/OPT-NEXT), no "add" for the offset 0; MIR after ISel at -O0
    (MIR) and at -O2 (MIROPT), both pipelines: in the whole dump no
    `ADDframe %vreg` (`MIR-NOT`/`MIROPT-NOT` at the top and after the last
    check), the pseudos with their frame indexes; OBJ: the encodings of the
    pair (`mov SP, R0` = 80 11, `add #2, R0` = c0 65 02 00, `mov R5, R0` =
    40 11, `add #-2, R0` = c0 65 fe ff). The OBJ block and the double syntax
    check are at -O2 (the variant of `pointers.ll`).
  - `unsupported.ll`: the block SEL32ARG is removed (2 RUN lines, 2 checks,
    the reproducer) -- the item is implemented, the positive test is
    `frame-value.ll`.
  - `cmp-branch.ll`: the comment of `sel_i32` (the defect is fixed).
  - **Negative control**: on the user's build with the E2.5-fix code
    (before its rebuild) 13 of the 14 RUN lines of `frame-value.ll` fail --
    the CHECK lines at -O0 among them (`e25fix-negctl.ps1 -Bin ... -Test`).
- **Verification**: the reproducers of sec. 3.11 (`e25fix-sel32*.ll`) and
  the probes `fixa-probe1.ll` (9 functions), `fixa-probe2.ll` (7), -O0..-O3
  x both pipelines with `-verify-machineinstrs` -- everything compiles (the
  only failures are two invalid probe functions -- an IR verifier error);
  every ADDframe after ISel has a frame-index operand (`fixa-show.py`). The
  asm of the 30 old tests against the outputs of the E2.5-fix control build
  (`fixa-asmcmp.py` vs `e27-replay-e25fix\*.ctl.s`): 100 of 100 variants
  identical -- with the old pattern every affected function crashed, so no
  code that worked could change. CodeGen/PDP11 -- 31/31; the 9 paths --
  1143 = 1087 + 55 + 1 (the Unsupported list by name is the same, 55/55);
  extended -- 5652 = 5634 + 3 + 15; sweep 156/156 + 52 round-trips; the
  hazard scan 156/156 runs, 0 hazards; the user's build -- sec. 6. The
  debug-info probe outside the regression (`e25fix-extra.ps1`: 44 files x
  -O0/-O2 x both pipelines) -- 127 compiled / 36 refusals / 13 not ours,
  the same as at the E2.5 fix (none of the 176 runs changed its class).
- **Open** at the time of that step: defect (b) of sec. 3.11 (a select
  diamond inside a call sequence -- a MachineVerifier failure at -O2 in the
  legacy pipeline with `-verify-machineinstrs`; the final code is correct)
  -- NOT touched there; fixed in the next step -- sec. 3.13.

### 3.13 Results of the fix of open defect (b) -- the select diamond inside a call sequence carries the call frame size (what has been built)

- **Target code only, no common LLVM code, no new legalization actions:
  three lines + a comment in `PDP11TargetLowering::EmitInstrWithCustomInserter`
  (`PDP11ISelLowering.cpp`).** The three blocks the inserter creates for a
  `SELECT_cg_*` pseudo (copyT, copyF, merge) get
  `setCallFrameSize(TII.getCallFrameSizeAt(MI))` -- the canon of X86, RISCV,
  LoongArch, ARM, AVR, M68k and PPC (their select inserters do exactly this).
- **The mechanism (sec. 3.11 had only the reproducer).**
  `MachineBasicBlock::CallFrameSize` is the call frame size at the ENTRY of
  a block: 0 by default; PEI zeroes it after replacing the pseudos;
  `MachineBasicBlock::SplitCriticalEdge` copies it from the successor; the
  MIR printer emits `call-frame-size N` when it is nonzero.
  `MachineVerifier::verifyStackFrame` walks the function in DFS order,
  carries the frame state along the path and reports "Call frame size on
  entry does not match value computed from predecessor" when
  `(int)MBB->getCallFrameSize() != -BBState.EntryValue`. A block created by
  a custom inserter is fresh -- 0. At -O1+ the scheduler puts the SELECT
  pseudo between ADJCALLSTACKDOWN and CALL when its value is an argument of
  the call; the inserter splits the block at the pseudo:
  ADJCALLSTACKDOWN stays in the head block, CALL + ADJCALLSTACKUP go to the
  merge block, which is entered with the frame already set up -- three
  blocks with 0 where N is required.
  WHERE the verifier runs: the legacy pipeline -- right after ISel
  (`TargetPassConfig::printAndVerify("After Instruction Selection")`) and
  at the end; the new PM -- only at the end (in
  `CodeGenPassBuilder::addCoreISelPasses` the line
  `printAndVerify("After Instruction Selection")` is commented out), when
  PEI has already zeroed the attribute. Hence: the legacy pipeline at
  -O1/-O2/-O3 with `-verify-machineinstrs` crashes; the new PM does not, and
  -O0 does not (no scheduler there -- the SELECT precedes the call
  sequence).
- **The real scope (wider than "a select as an argument"):** on the PDP-11
  the first argument goes in R0, the others to the stack, and the call
  lowering reserves the stack slots -- the frame size is 2 bytes per slot,
  nonzero for any call with two or more arguments. So it fired for EVERY
  select/setcc whose diamond the scheduler placed inside the call sequence
  of such a call: the selected value as the register argument or as a stack
  one, two selects in one sequence (the head of the second diamond is the
  merge block of the first), a select used both by the call and after it, a
  select that is an argument of the second call of a block. With ONE
  argument (the frame size 0) the diamond inside the sequence is legal as
  it is (0 == 0). The probe by the mechanism -- `fixb-probe1.ll` (12
  functions, -O0..-O3 x both pipelines x the verifier): before the fix 21
  failures of 96 = 15 of (b) (legacy -O1/-O2/-O3: p1, p3, p5, p6, p12) + 6
  of defect (c) (below); after the fix -- 6, all of them (c). The first
  reproducer (`llvm/test/DebugInfo/X86/dbg-value-no-crash.ll`) reported
  "x 60" in one function set.
- **Not wrong code, in either frame kind.** The attribute is consumed by
  the verifier and by PEI only: `PEIImpl::replaceFrameIndices` passes
  `SPAdj = align(MBB.getCallFrameSize())` to `eliminateFrameIndex` when the
  call frame is NOT reserved -- and the PDP-11 ignores SPAdj there (a
  dynamic frame always has FP; the slots are addressed from R5). Probed
  (`fixb-probe3.ll`, `fixb-probe6.ll`: VLA functions with the diamond
  inside the call sequence, -O0..-O3, both pipelines): "sub #amt, SP"
  before the compare, "add #amt, SP" after the call -- the frame is
  allocated once and released once; the reloads in the arms are FP-based.
- **The proposal of sec. 3.11 (duplicate the head of the call sequence into
  both arms) was NOT used**: it would duplicate instructions for nothing.
  `TargetInstrInfo::getCallFrameSizeAt(MI)` searches BACKWARDS in the block
  of the pseudo for ADJCALLSTACKDOWN (its total size) or ADJCALLSTACKUP
  (0); if neither is found -- the size at the entry of the block, i.e. of a
  merge block of an earlier diamond of the same sequence.
- **Tests**: `select-call.ll` (new, 4 functions, 14 RUN lines; the template
  of `frame-value.ll`: CHECK at -O0, OPT/OBJ/double syntax check at -O2,
  MIR at -O0 and MIROPT at -O2, both pipelines): `sel_arg` (the value is
  the R0 argument of a call with stack arguments; the frame size 8),
  `sel_two` (two selects -- only the second diamond lies inside the
  sequence; the frame size 10, taken from the entry of the first merge
  block), `sel_after` (a select of the call result -- the diamond follows
  the sequence; no block carries the size), `sel_vla` (a dynamic frame:
  "sub #10, SP" -- octal, i.e. 8 -- before the compare, "add #10, SP" after
  the call; the diamond inside the sequence). Pinned: the RUN lines with
  `-verify-machineinstrs` at -O2; in MIR right after ISel at -O2 the
  headers `bb.1 (%ir-block.0, call-frame-size 8):` of the three blocks of
  an inside diamond and NO attribute on the blocks of an outside one; at
  -O0 -- `MIR-NOT: call-frame-size`; the order "compare + branch, an arm,
  the call" (OPT); the encodings (OBJ). **Negative control**: on the user's
  build with the code of the fix of defect (a) 8 of the 14 RUN lines fail
  (the legacy -O2 ones: "Found 3 machine code errors"; the service lines
  after them; MIROPT of the new PM: no attribute) -- and what passes there
  is exactly what must pass: -O0 and OPT of the new PM (no verifier after
  ISel there, the final code was correct).
- **Verification**: CodeGen/PDP11 -- 32/32; the 9 paths -- 1144 = 1088 + 55
  + 1 (the Unsupported list by name is the same, 55/55); the extended run
  -- 5652 = 5634 + 3 + 15; the asm of the tests against the outputs of the
  fix-of-(a) control build (`fixb-asmcmp.py` vs `e27-replay-fixa\*.ctl.s`):
  104 of 104 variants identical -- the fix changes no code; sweep 162/162 +
  54 round-trips; the hazard scan 162/162 runs, 0 hazards; the debug-info
  probe (`e25fix-extra.ps1`, classified by `fixb-extra.py`: 44 files x
  -O0/-O2 x both pipelines) -- 128 compiled / 36 honest refusals / 12 not
  ours (the former "one verifier failure" is gone; no run hits defect (c));
  the user's build -- sec. 6.
- **FOUND ON THE WAY: open defect (c) -- an assertion crash in
  `machine-sink`, COMMON LLVM code (the new PM, -O1/-O2/-O3).** Not fixed
  here (a change of common code is the user's decision); a separate step is
  recommended BEFORE E3.4/E3.5: their new diamonds go through the same
  passes, and the test template requires -O2 in the new PM.
  - *What:* `llc -O2 -enable-new-pm` on
    ```
    define i16 @r4(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) {
      %cc = icmp slt i16 %a, %e
      %s = select i1 %cc, i16 %c, i16 %d
      ret i16 %s
    }
    ```
    (`fixb-probe2.ll: r4_i16_plain`; also r5 -- an i32 select of two
    stack-passed arguments, r7, r8 -- a select of two loads; r1-r3 with a
    similar shape do NOT fail) ends with
    `Assertion failed: !mi2iMap.contains(&MI) && "Instr already indexed."`
    (`SlotIndexes.h`, `insertMachineInstrInMaps`). The first failing pass
    (a `-stop-after` bisection): `machine-sink`.
  - *The mechanism (established with a temporary instrumentation of
    `MachineSink.cpp` / `MachineBasicBlock.cpp` / `MachineFunction.cpp`,
    reverted with `git checkout`; the diff -- `fixb-instrument.diff`):* in
    the new PM `MachineSinkingPass::run` takes the CACHED analyses
    `SlotIndexesAnalysis` / `LiveIntervalsAnalysis` from the MFAM
    (`getCachedResult`; after `stack-coloring` the indexes are cached; the
    legacy pass has `getAnalysisIfAvailable` -- null before RA). Inside the
    same run (1) `MachineSinking::PerformTrivialForwardCoalescing` erases a
    copy "%d = COPY %s" (the source is defined by a non-copy and has no
    other non-debug use -- here the vreg of the argument is a copy of its
    load) with a plain `MI.eraseFromParent()` and no delegate registered --
    the erased instruction stays in `mi2iMap`; (2) then the pass splits a
    critical edge (after the MIR `early-tailduplication` the edge
    head -> merge of the diamond is critical; an instruction of the head
    used only by the merge PHI -- BreakPHIEdge) WITH this SlotIndexes:
    `SplitCriticalEdge` indexes the new branch instructions through
    `SlotIndexUpdateDelegate`; the old BRCC is erased properly (a delegate
    is registered by then), its address is reused by the new BRCC, and the
    new BR_cg gets the address of the COPY erased in (1) -- "Instr already
    indexed". Three ingredients: the cached SlotIndexes at machine-sink, a
    coalesced copy in the same run, a split in the same run.
    `early-tailduplication,stack-coloring,machine-sink` on the MIR after
    ISel fails too (the indexes are not stale: the pass itself makes them
    so); without `stack-coloring` everything passes.
  - *Effect:* an assertion crash in an assertions build (the user's Debug
    one, the control build). Without assertions the stale entry is
    overwritten and the analysis is invalidated right after the pass
    (`MachineSinkingPass` does not preserve `SlotIndexesAnalysis`) -- no
    wrong code.
  - *Not reproduced beyond the PDP-11:* the analogous shapes on MSP430
    (`fixb-probe-msp430*.ll`, the build has the target): either the pass has
    no cached SlotIndexes (an earlier pass erased the copy, which invalidated
    the index) or there is no critical edge to split -- no crash; not searched
    further. A quick search found no upstream report
    (2026-12-18). A precedent in this project: `UnreachableBlockElim.cpp`
    (upstream candidate No. 1, sec. 6) -- the same family: a common pass and
    SlotIndexes that it did not maintain.
  - *Fix proposals:* (A, the right one -- common code
    `llvm/lib/CodeGen/MachineSink.cpp`) to keep the cached indexes valid at
    the erase sites of the pass (`PerformTrivialForwardCoalescing` and the
    other `eraseFromParent` calls): `if (SI) SI->removeMachineInstrFromMaps(MI);`
    -- what `SlotIndexUpdateDelegate::MF_HandleRemoval` does; or not to
    hand the cached SlotIndexes/LiveIntervals to this pass at all (it does
    not preserve them); (B, a target-only workaround, NOT recommended) a
    tiny PDP-11 machine pass before machine-sink that invalidates the cached
    analyses. In both cases -- then check that the split indexes the new
    instructions correctly next to the spliced (sunk) ones.
- **Rules for the next inserters (E3.4/E3.5):** EVERY block a custom
  inserter creates gets `setCallFrameSize(TII.getCallFrameSizeAt(MI))` --
  a select diamond inside a call sequence is legal now and must stay legal;
  a test for an inserter has a function where the diamond lands inside a
  call sequence (a call with two or more arguments) and the MIR check of
  the attribute (`select-call.ll`).

### 3.14 Preparation of the fix of open defect (c) (2026-12-21; NO edits made -- stopped before them at the user's instruction)

- **The headline: the upstream has fixed defect (c) INDEPENDENTLY.**
  llvm-project PR #238888 "[MachineSink] Don't pass LiveIntervals and
  SlotIndexes to SplitCriticalEdge" (mikolaj-pirog, merged 2026-11-05,
  commit 328395d9756d; +9/-19 in `llvm/lib/CodeGen/MachineSink.cpp`, +1 RUN
  line in `llvm/test/CodeGen/X86/setuge.ll`). Their bug report is our
  defect word for word: "...SlotIndexes were passed to SplitCriticalEdge,
  which was attempting to update it, but the SI became corrupted in
  PerformTrivialForwardCoalescing which destroys MI without updating SI"
  (the new PM; an X86 reproducer). So the fix of (c) is a BACKPORT of an
  upstream-reviewed change, not an own design and not an upstream
  submission: upstream candidate No. 5 is reclassified as a backport.
- **Verified on the control build (post "PDP11 E2.5b fix"):** the
  reproducer still fires (`fixc-probe.ll` = `fixb-probe2.ll:
  r4_i16_plain` verbatim: new PM -O1/-O2/-O3 the assert; -O0 and the whole
  legacy pipeline clean); OUR `llvm/test/CodeGen/X86/setuge.ll` crashes on
  i686 in the new PM at -O1..-O3 -- the upstream reproducer works verbatim
  and is a ready negative control (x86_64 clean there); the hand-made
  i386/x86_64/msp430 shapes (`fixc-probe-i386/-x8664/-msp430.ll`) do NOT
  fire -- the defect needs the exact ISel shape, so the regression test is
  PDP11-hosted.
- **Why the backport is complete (the code study).** A machine pass that
  changed something returns `getMachineFunctionPassPreservedAnalyses()`
  (`MachinePassManager.cpp:162`) which preserves ONLY the IR analyses --
  the first mutating pass after `stack-coloring` (the pass that computes
  and caches SlotIndexes, `StackColoring.cpp:1200`; it maintains the maps
  itself, `:521`, and returns `all()` when it changed nothing) invalidates
  the whole MF analysis cache. Hence machine-sink can hold the cached
  SlotIndexes ONLY when every pass in between changed nothing -- and then
  the only source of a stale entry is machine-sink's OWN erase; the
  erasing neighbors (dead-mi-elimination, machine-cse) cannot poison it
  (any change of theirs drops the cache first). The pass never READS
  SI/LIS for a decision (they were only forwarded to
  `MBB::SplitCriticalEdge`'s index bookkeeping) and does not preserve them
  -- the bookkeeping was discarded right after the pass; removing SI/LIS
  closes the whole class and cannot change the asm. The post-RA instance
  (`PostRAMachineSinking`, `tryToSinkCopy`) never had them;
  `MachineBasicBlock.h`'s `SplitCriticalEdgeAnalyses {LIS, SI, LV, MLI}`
  and its other callers are untouched. The family precedent: issue #95865
  (RISC-V, the greedy RA / InlineSpiller instance) was fixed the same way
  in 2024 (PR #97011).
- **The prepared patch (a draft, NOT applied):
  `R:\etc\temp\opencode\fixc\fixc-patch.diff`** -- the backport adapted to
  our tree (we KEEP LiveVariables and the LiveInSets parameter; upstream
  removed those in later PRs -- not ported): 7 regions of MachineSink.cpp
  (the two includes, the members, the ctor, both wrappers, the split call
  `{LIS, SI, LV, MLI}` -> `{/*LIS=*/nullptr, /*SI=*/nullptr, LV, MLI}`),
  ~17 deleted + 2 rewritten lines, ONE file; optionally the setuge.ll +1
  RUN line (add only if it passes post-fix). The superseded minimal
  alternative (the sec. 3.13 proposal A: guard the 5 erase sites -- :395
  the reproducer's, :607/:631/:638 behind `-enable-sink-fold`,
  :1838 behind the hidden `sink-insts-to-avoid-spills`, where the local
  `auto SI = SunkInstrs.find(...)` at :1793 SHADOWS the member and a
  rename would be needed first -- with the PHIElimination canon
  `if (SI) SI->removeMachineInstrFromMaps(MI);`, `PHIElimination.cpp:
  293-295`; the API is null-map-safe, `SlotIndexes.cpp:130-131`) is kept in
  the draft for the record.
- **The prepared test (a draft): `fixc-test.ll`** -- the PDP11 regression
  test (`sink-select-crash.ll`), the body VERBATIM from the probe (renamed
  `sel_crash`; the rename must be re-verified to crash pre-fix -- the
  negative control), 14 RUN lines of the suite template; the CHECK bodies
  are generated AFTER the fix (before it the new-PM -O2 OPT line crashes;
  the MIROPT `-stop-after` lines stop before machine-sink). Pre-fix
  exactly one RUN line of the 14 fails.
- **The fix session plan (the application -- only on the user's go):
  `fixc-notes.md`.** In short: the pre-fix negative controls (the renamed
  test function, `fixc-probe.ll`, setuge.ll i686 new PM, `fixb-probe1.ll`
  with its 6 (c)-failures) -> apply the draft region by region -> rebuild
  (LLVMCodeGen + llc) -> everything clean, `fixb-probe1.ll` 96/96 ->
  generate the CHECK bodies, place the test, decide the setuge.ll line ->
  lit: CodeGen/PDP11 (33 with the new test), the 4 X86 machine-sink tests
  (`fixc-sink-pre.log`, 4/4), setuge.ll -> the full recipe: e32-reg9 +
  e33-regcmp vs `fixb-reg9.log`, `fixa-ext.ps1` (covers CodeGen/X86 +
  MSP430), `e31-sweep.ps1`, `e33-scan-hazard-all.ps1` (0 hazards),
  `fixb-asmcmp.py` vs `e27-replay-fixb` (104/104 byte-identical -- the fix
  must not change any asm) -> the user's Debug build (`e32-user-build.cmd`
  + `e27-user-replay.ps1`) -> the fixation (this section gets the
  results; README-EN closes the defect; `PDP11.md` sec. 20 gets its
  Russian row).
- **Weight: LIGHT** -- one common file, ~19 changed lines,
  upstream-reviewed, provably behavior-neutral. If the user decides to
  leave the defect as is, the documents stay consistent: this section
  records the upstream fix and the draft's location, and E3.4/E3.5 keep
  the known new-PM -O2 crash shape excluded from their tests (the rule of
  sec. 4.3).

### 3.15 Results of the fix of open defect (c) -- the backport of the upstream PR #238888 (what has been built)

- **Common LLVM code, ONE file: `llvm/lib/CodeGen/MachineSink.cpp`
  (+9/-20)** -- the backport applied as drafted (sec. 3.14): the pass no
  longer takes or forwards SlotIndexes/LiveIntervals at all; the deferred
  splits call `SplitCriticalEdge(Pair.second, {/*LIS=*/nullptr,
  /*SI=*/nullptr, LV, MLI}, nullptr, &MDTU)`; both wrapper entry points and
  the ctor lost the parameters; the two includes removed. Our adaptation
  keeps LiveVariables and the LiveInSets parameter (upstream removed them
  in later PRs -- not ported). The pass never read the analyses for a
  decision and did not preserve them -- behavior-neutral by construction;
  the regression proves it (the asm of every test is byte-identical).
- **Tests**: `llvm/test/CodeGen/PDP11/sink-select-crash.ll` (new: one
  function `sel_crash`, the body VERBATIM `fixb-probe2.ll:
  r4_i16_plain`, 14 RUN lines of the suite template; CHECK/OPT generated
  with fixa-gen.py, OBJ/MIR/MIROPT written from the real dumps; the MIROPT
  bodies pin the seed of the defect itself -- `%2:gr16alloc = COPY
  killed %1`, the copy that PerformTrivialForwardCoalescing used to erase;
  in the OPT asm the load of the selected value is sunk into the merge
  ("mov @R0, R0") -- the sinking that used to make the pass split the
  critical edge). `llvm/test/CodeGen/X86/setuge.ll` (+1 RUN line, the
  mirror of the upstream commit): `llc -enable-new-pm < %s
  -mtriple=i686-- | FileCheck %s` -- the upstream reproducer: it crashes
  on our tree pre-fix and passes with the SAME checks post-fix.
- **Negative controls (pre-fix, the control build)**: the renamed test
  function -- new PM -O1/-O2/-O3 the assert, the legacy pipeline clean;
  OUR `X86/setuge.ll` i686 -- new PM -O1..-O3 the assert;
  `fixb-probe1.ll` -- 96 runs, 6 failures (all (c)); the USER'S Debug
  build (still pre-fix): the test function and setuge -- the assert in
  every new-PM run.
- **Post-fix (the control build)**: `fixc-probe.ll` 8/8 clean (-O0..-O3 x
  both pipelines); the test function 3/3; setuge i686 new PM 3/3;
  `fixb-probe1.ll` 96/96; `fixb-probe2.ll` as a whole file 6/6 clean (the
  8 "failures" via fixa-probe.py are the splitter's artifact:
  r6_i32_glob uses a global the per-function split does not carry -- "use
  of undefined value"; lesson 140).
- **Regression**: CodeGen/PDP11 -- 33/33 (32 + the new test); the X86
  subset (4 machine-sink tests + setuge with the new line) -- 5/5; the 9
  paths -- 1145 = 1089 PASS + 55 Unsupported + 1 XFAIL, 0 failures, the
  Unsupported names 55/55 the same (e33-regcmp: differences=0); the
  extended run -- 5652 = 5634 + 3 + 15, 0 failures (the paths do not
  include CodeGen/PDP11 -- the count is unchanged); the asm of all the
  tests against the replay of the fix-(b) build (`fixb-asmcmp.py`,
  old_dir -> e27-replay-fixb): **108 of 108 variants identical -- the fix
  changes no code**; the sweep -- 168 runs (162 + 6 of the new test) + 56
  round-trips, 0 failures; the hazard scanner -- 168 runs, 0 hazards; the
  control build -- 2 steps (the TU + the link), 0 warnings, 0 errors.
- **The user's Debug build**: rebuilt with LLVMCodeGen
  (`fixc-user-build.cmd` = e32-user-build.cmd + the common library;
  MachineSink.cpp + libLLVMCodeGen.dll; llc.exe is NOT relinked -- the
  import library of the DLL did not change, the fix exports nothing new;
  ninja's restat turns the rest into no-ops; verified by probing, not by
  timestamps -- lesson 141): 2 steps, 0 warnings, 0 errors; the same
  probes all clean; the replay stand -- 316 RUN lines in 33 tests, 0
  failed; the byte comparison with the control build: 112 variants, 4
  honest refusals (expected), 2 differences -- the known `call.ll -O2
  farloop` (leg+npm), the same as before the fix.
- **The state of the E2.5 defect family: all three closed** -- (a)
  sec. 3.12, (b) sec. 3.13, (c) this section. The rule of sec. 4.3 is
  lifted: a new test MAY hit the (c) shape in the new PM at -O2. Upstream
  candidate No. 5 is closed as "fixed upstream, backported" (sec. 6).

### 3.16 Results of E3.4 -- branching on comparisons i32/i64 (what has been built)

- **Target code only, 4 files** (`PDP11InstrCodeGen.td` +128/-3,
  `PDP11ISelLowering.cpp` +494/-45, `PDP11ISelLowering.h` +26/-6,
  `PDP11ISelDAGToDAG.cpp` +13/-0); no common LLVM code. THREE Custom
  actions + a marker, because **the result of SETCC in the DAG is i1, NOT
  i16** (the preparation of the step assumed i16; verified with the Debug
  build, `-debug-only=isel,legalize-types`):
  - `BR_CC {i32,i64} = Custom` -- `LowerOperation(BR_CC)` ->
    `lowerWideBrCC`: the entry for a DIRECT `setcc` (DAGCombiner.cpp:20916
    folds `brcond(setcc)` into `BR_CC` BEFORE the type legalization when
    BR_CC is legal/custom for the operand type).
  - `BRCOND i1 = Custom` -- `lowerWideBrcond`: the entry for the
    INVERSIONS of the DAG builder (it inverts the condition when the true
    successor is the next block): `xor (setcc), -1`, `setcc (setcc), C in
    {0,1}, eq|ne` (the overflow bit of `llvm.uadd.with.overflow`); the
    inversion is undone with `getSetCCInverse` (it takes an EVT here, not
    a bool). The SAME hook takes **`br (fcmp)`**: a wide comparison of
    floats appears only from the softening of the promoted copy, so the
    hook calls the stock `TargetLowering::softenSetCCOperands` itself and
    splices the libcall chain into the branch chain (ONE call; the
    generic duplicate built for the copy dies in RemoveDeadNodes); the
    i32 result goes through `lowerWideBrCC` (the folds against zero give
    "cmp #-1, R1; blt"), the i16 flag of a two-call comparison --
    straight to BR_CC i16. Anything else (setcc i16, an arbitrary i1)
    returns an empty result: the generic `PromoteIntOp_BRCOND`, the path
    of E2.5, unchanged.
  - `SETCC {i32,i64} = Custom` -- `lowerWideSetcc`: the type legalizer
    ALWAYS visits the promoted copy SETCC' (PromoteIntRes_SETCC puts it
    into the worklist whatever its liveness), so the copy is
    unconditionally replaced by the legal marker node
    `PDP11ISD::CMP_WIDE2/CMP_WIDE4` (the CondCode + the words of the
    operands, a dummy i16 result, no patterns). For a branch the marker
    dies together with the generic tree above the copy; as a VALUE it
    survives to ISel -- `PDP11DAGToDAGISel::Select` reports the honest
    fatal until E3.5 (the shared `llvm::reportFatalWideSetcc`, also
    called from `ReplaceNodeResults(SETCC)`): `PDP11: ... E3.5 ...`. To
    decide the liveness of the copy by its readers here is FORBIDDEN:
    the legalizer walks bottom-up and part of the original consumers is
    not processed yet -- "no readers now" is not "dead" (checked: the
    generic code builds an "and (x,1) -> setcc ...,ne" tree above the
    copy and uses it LATER); the result would be a silent wrong code
    instead of a diagnostic.
- **The lowering** (`lowerWideBrCC`): a constant on the left is swapped
  (`getSetCCSwappedOperands`); the folds against 0/-1 are the same the
  generic `IntegerExpandSetCCOperands` makes for select ({slt,ge} x 0 and
  {gt,le} x -1 -> the high word only; {eq,ne} x 0 -> the OR of the words)
  -> an ISD::BR_CC i16, the path of E2.5; otherwise the target node
  `BR_CC_WIDE2/WIDE4` (Chain, Dest, CondCode, the words a lo..hi, the
  words b lo..hi) -> the pseudos `BRCCW2/BRCCW2I/BRCCW4/BRCCW4I` (the
  class `PDP11BrccWideCG`: isBranch, isTerminator, usesCustomInserter,
  WITHOUT PSW -- the pseudo dies in FinalizeISel; `$cc` of the wide
  pseudo is the ISD::CondCode, NOT a Bcc opcode -- a loud comment in
  the .td).
- **The inserter `emitWideBrccChain`** (FinalizeISel, SSA): a chain of
  blocks from the high word down; for every word i the block "the word
  decides TRUE" (Tcc -> T) and then "decides FALSE" (Fcc -> F), each
  with ONE pseudo-terminator BRCC_* (all analyzable for
  BranchRelaxation and the block placement); the high word -- in the
  original condition, the rest -- unsigned (`getUnsignedCond`:
  BCS/BHI); in the low word exactly one branch (the second would go
  where the fallthrough goes), the fallthrough -- the outcome "all words
  equal" (true for eq/le/ge/ule/uge). Word forms: a register -> BRCC_rr
  ("cmp a,b"); a zero word of the constant -> BRCC_r ("tst a"); a
  nonzero one -> BRCC_ir ("cmp #imm,a", the operands `($cc, #imm, $dst)`,
  the condition swapped -- as EmitCMP; tst clears C, so "bcs" after it
  is a dead branch and "bhi" = "the word is nonzero"). Kill flags are
  not carried over (a word is read by two blocks). Every new block gets
  `setCallFrameSize(TII.getCallFrameSizeAt(MI))` (the rule of sec.
  3.13). The trailing BR_cg of the ISel block moves to the end of the
  last block (its target is the outcome) -- **the inserter returns the
  LAST block**: FinalizeISel (FinalizeISel.cpp:67) continues scanning
  from the returned block, and returning thisMBB would leave a dangling
  iterator. `$target` is the operand 2N+1. PHIs of the successors: the
  entry (Val, thisMBB) -> one entry (Val, block) per chain block leading
  to the successor (`removeSuccessor` in this LLVM does NOT touch PHIs
  -- the inserter fixes them itself).
- **Tests** (the RUN-line template; MIR at -O2 after ISel, EXP at -O0
  after the last pass -- both in both pipelines):
  - `i32.ll` +22 functions, 14 RUN lines (12 + 2 EXP): the 10 conditions
    reg/reg, 5 with a constant (the word boundaries 0x00010000,
    0x0000FFFF, 0x7FFFFFFF, 0x80000000, 0x12345678 on the left; "sle
    0x7FFFFFFE" -- the DAGCombiner reduces it to "ne 0x7FFFFFFF", and
    "sle 0x7FFFFFFF" would be folded to a constant entirely), 2 folds
    against zero, the PHI on the true and on the false edge (the chain
    blocks become the PHI predecessors; the copies of PHIElim stand
    BEFORE the compare), the far branch (BranchRelaxation "B!cc; JMP"
    inside the chain), the back edge, `br_uaddov` (the overflow bit of
    `llvm.uadd.with.overflow` -- the full chain).
  - `i64.ll` +17 functions, 14 RUN lines (11 + the restored OBJ + 2
    EXP): the 10 conditions (a 7-block chain), 3 with a constant, 2
    folds against zero ("bis x3; tst; beq"), the PHI, `br64` with a call
    in the successor (moved from `i32-diag.ll`).
  - `libcalls.ll` +2, 10 RUN lines: `fcmpbr32` ("jsr PC, __ltsf2; cmp
    #-1, R1; blt"), `fcmpbr64` ("jsr PC, __eqdf2; bis R1, R0; tst R0;
    beq") -- ONE call each (`CHECK-NOT: jsr PC,`).
  - `unsupported.ll`: the section fcmpbr and its 2 RUN lines removed
    (17 -> 15), the prefix FCMPBR -> UADDOV (the overflow bit as a VALUE
    -- the fatal until E3.5; the regex names "as a value ... E3.5"
    explicitly), the header (a duplicated sentence removed).
  - `i32-diag.ll`: br64 removed (-2 RUN lines), +cmp64 (a sext of an
    icmp i64) and +both (a branch AND a value of the same comparison:
    the branch alone would compile, the value still refuses honestly):
    13 -> 17 RUN lines.
  - The directory: 33 tests, 316 -> 323 RUN lines.
- **Found along the way and fixed -- the OBJ block of `i64.ll` was DEAD
  since E3.3**: the file had OBJ lines but NO RUN line with
  `--check-prefix=OBJ`, and the blocks went not in the order of the
  section (`<sub_rr>` after `<add_ri_w0>`) -- the checks had never run.
  The RUN line is restored, the blocks reordered (the bytes themselves
  were correct). `i64-carry.ll` has no OBJ lines -- nothing to restore;
  the other tests were checked: `i64.ll` was the only one.
- **An executable check of the semantics** (`e34-sim.py`: the OBJECT
  code of the new functions, disassembled with llvm-objdump, is
  executed by a small simulator instruction by instruction; the flags
  follow the spec sec. 1.3 -- CMP computes "src - dst", C = the borrow;
  the reference is the IR semantics; all boundary pairs + random
  values): `i32.ll` -- 22 functions, 846510 cases at -O0/-O2, 0
  mismatches; `i64.ll` -- 17 functions, 687106 cases, 0 mismatches (the
  `br64` case: `side()` is called exactly when the operands are equal).
  The tool settled a false alarm: read "naturally" (as "dst - src") the
  I-form chains look inverted; with the spec's "src - dst" they are
  correct. The hand-written MIR/EXP lines are cross-checked against the
  real dumps for the ORDER of the branches (`e34-verify.py`): 0
  mismatches.
- **Regression**: CodeGen/PDP11 -- 33/33; the 9 paths -- 1145 = 1089
  PASS + 55 Unsupported + 1 XFAIL, 0 failures, the Unsupported names
  55/55 the same; the extended run -- 5652 = 5634 + 3 + 15, 0 failures
  (the paths do not include CodeGen/PDP11 -- the count is unchanged);
  the asm of all the tests against the replay of the fix-(c) build
  (`e34-asmcmp.py`, old_dir -> e27-replay-fixc): 112 variants, 100
  byte-identical, the 12 changed ones differ ONLY by the new functions
  (i32: 22, i64: 17, libcalls: 2 -- x 4 variants), no existing function
  changed or gone; the sweep -- 168 runs + 56 round-trips, 0 failures;
  the hazard scanner -- 168 runs, 0 hazards; the control build -- 0
  warnings, 0 errors (18 builds of the step).
- **The user's Debug build**: rebuilt with `e32-user-build.cmd`
  (target-only): 33 steps, 0 warnings, 0 errors; the E3.4 code is in
  the build (its llc compiles the new tests); the replay stand -- 323
  RUN lines in 33 tests, 0 failed (no assert of the build fired); the
  byte comparison with the control build: 112 variants, 4 honest
  refusals (expected), 2 differences -- the known `call.ll -O2 farloop`
  (leg+npm: 16 lines, the same set of instructions), the same as at
  every step since E2.7.

### 3.17 Results of E3.5 -- the value of comparisons i32/i64 (what has been built)

- **Target code only, 4 files** (`PDP11InstrCodeGen.td` +253/-35,
  `PDP11ISelLowering.cpp` +598/-155, `PDP11ISelLowering.h` +34/-7,
  `PDP11ISelDAGToDAG.cpp` +3/-14); no common LLVM code. The marker
  `CMP_WIDE2/4` and its fatal in `PDP11DAGToDAGISel::Select` are GONE (the
  include of `PDP11ISelLowering.h` in the DAG-to-DAG file was E3.4's -- it
  goes with them); `reportFatalWideSetcc` stays only as the defensive
  branch of `ReplaceNodeResults(SETCC)` -- unreachable (the result of a
  SETCC in the DAG is i1, the generic code promotes it).
- **ONE node family**: `PDP11ISD::SELECT_CC_WIDE2/SELECT_CC_WIDE4` (one
  i16 result) and `..._M2/..._M4` (2/4 results). The operands: the words
  of the true value, the words of the false value, `$cc` = the
  ISD::CondCode of the whole comparison (as with BR_CC_WIDE), the words a
  lo..hi, the words b lo..hi; six EXACT profiles (2/4 words x 1/2/4
  results, not variadic) -> the pseudos `SELCCW2/SELCCW4`,
  `SELCCW{2,4}M{2,4}` and the `...I` forms (the class `PDP11SelWideCG`:
  usesCustomInserter, no flags; `$cc` is the CondCode, NOT a Bcc opcode --
  a loud comment in the .td). A select with i32/i64 arms is ONE node: one
  chain, a PHI per result word.
- **THREE entry points** (one `setOperationAction` line each: SETCC,
  SELECT_CC, SELECT for {i32,i64} = Custom; the action is keyed by the
  COMPARE-OPERAND type on the operand path and by the RESULT type on the
  result path -- one line serves both paths of SELECT_CC):
  - `LowerOperation(SETCC)` -- `lowerWideSetcc` (the type legalizer ALWAYS
    visits the promoted copy SETCC', lesson 142): the copy -> the node
    with the arms 1/0 (the zext path; an i1 argument of a call; an i1
    return). For a branch the copy dies (BR_CC/BRCOND took the original
    node). The folds against 0/-1 -> a plain `SELECT_CC` i16 (the path of
    E2.5: "tst hi; blt", "bis lo, hi; tst; bne").
  - `LowerOperation(SELECT_CC)` -- `lowerWideSelectCC` (the hook fires on
    the OPERAND expansion): select over an icmp i32/i64 with i16 arms and
    `sext i1 -> i16` (DAGCombiner `foldSextSetcc` turns it into
    `select_cc ..., -1, 0` BEFORE the type legalization) -> the node with
    the arms of the select.
  - `ReplaceNodeResults(SELECT)` -- `lowerWideSelectCond` (the hook fires
    on the RESULT expansion; the results of a node are scanned BEFORE its
    operands): `select`/`sext -> i32/i64` -> the multi-result node (the
    sketch expected the generic route with a duplicated compare). The
    condition is recognized in three shapes: (i) a raw SETCC with wide
    operands; (ii) our node with the arms 1/0 -- the real case (the SETCC
    was visited first), also under a surviving `and x, 1`; (iii) the
    narrowed materialization `SELECT_CC(x, y, cc, 1, 0)` -> a plain
    SELECT_CC with the wide result (re-legalized: the generic split, one
    narrow compare per word-diamond). Anything else (a comparison i16, an
    arbitrary boolean, fcmp) -> an EMPTY result -> the generic route
    (`SplitRes_Select`: diamonds per word on the 0/1 value -- correct).
    `ReplaceNodeResults(SELECT_CC)` answers the narrowed node with an
    empty result (generic) and a wide-operand SELECT_CC with the same one
    chain (unreached in the tests -- completeness).
  - The shared `prepareWideCmp` (the constant swap and the folds against
    0/-1 of E3.4's `lowerWideBrCC`) serves the branch, the zext path and
    both select hooks; `packWideWords` (the BUILD_PAIR packing of E3.3) --
    ADD/SUB and the multi-result select.
- **Known bits** (`computeKnownBitsForTargetNode`): a bit of the node is
  known iff it is known the same way in both arms (Zero = Zt & Zf, One =
  Ot & Of); for the arms 1/0 the upper 15 bits are known zero -> the
  DAGCombiner removes the generic mask `and x, 1` that
  `PromoteIntOp_ZERO_EXTEND` adds (`SimplifyDemandedBits`: "If the LHS
  already has zeros where RHSC does, this 'and' is dead"). Verified in
  the type-legalized DAG of the Debug build: no `and` over the node, no
  BIC in the code. The 4 safety-net Pats of the preparation were not
  needed.
- **`shouldAvoidTransformToShift` = true** (the MSP430 canon; until the
  shift instructions E3.10-E3.12): without it `zext (icmp slt x, 0)` became
  `trunc (srl x, bw-1)` -- a libcall `__lshrsi3`/`__lshrhi3` instead of
  "tst; blt" (`SimplifySelectCC -> foldSelectCCToShiftAnd`: "(X < 0) ? A :
  0 -> and (srl X, ...), A"); likewise `sext` (`__ashrsi3`) and
  `select (icmp slt x, 0), 7, 0`. It had been there since E2.5/E3.1 for
  i16 too -- no test covered the shape (found by the new
  `cmp_val_z_vs0_slt`).
- **The inserter `emitWideSelectChain`** (FinalizeISel, SSA): the chain
  blocks are built by `emitWideCmpBlocks` (the loop of `emitWideBrccChain`
  extracted; the E3.4 output is unchanged -- its chains are
  byte-identical), the targets T/F are fresh arm blocks; the layout
  thisMBB -> chain -> Outcome (the arm "all words equal": T for
  eq/le/ge/ule/uge, else F; falls through into merge) -> merge (a PHI per
  result lo..hi, then the tail of thisMBB; the successors of thisMBB move
  with their PHIs -- the canon SELECT_cg) -> Other (the second arm: a
  COPY of its value words into fresh vregs + `BR_cg merge`). Returns
  mergeMBB (FinalizeISel continues the scan there). Every block gets
  `setCallFrameSize(TII.getCallFrameSizeAt(MI))`. There is NO inversion
  of the DAG builder (no branch): for a word i first "the word decides
  TRUE" (Tcc -> T), then "decides FALSE" (Fcc -> F). i32: slt =
  [blt T][bgt F][bcs T] -> F; sgt = [bgt T][blt F][bhi T] -> F; sle =
  [blt T][bgt F][bhi F] -> T; sge = [bgt T][blt F][bcs F] -> T; eq =
  [bne F][bne F] -> T; ne = [bne T][bne T] -> F.
- **Found on the first build: a "bare branch" arm block is folded by Early
  Tail Duplication** (an assertion "Blocks must be added in order" in
  `SlotIndexes::insertMBBInMaps`, -O2 in the new PM only; lesson 156). The
  fix in the target: the COPY in the arm block (above) -- the block is
  neither "simple" nor completely duplicable and survives. The residual
  common bug -- upstream candidate No. 6 (sec. 6); NOT fixed in E3.5 (no
  common code).
- **What stays generic on purpose** (documented, not defects; E4
  candidates): boolean expressions as the condition of an i32/i64 select
  (diamonds per word on the 0/1 value); fcmp as the condition of an
  i32/i64 select (the 0/1 materialization via the fold + N diamonds); the
  mask after a live-out copy of a boolean (`cmp_val_both`: one BIC); a
  narrow-condition wide select (N diamonds with one compare); the
  constants of the arms stand before the compare at -O0 and the arm gets
  a COPY (`mov R3, R0; br`) at -O2 -- the sketch's literal "mov #1, R /
  clr" is NOT built (a rematerialization in the arm is the E4 candidate);
  a comparison used both as a value and as a branch costs two chains
  (`cmp_val_both`; CSE of the compares -- E4); `store i1` is the byte
  store (E3.6).
- **Tests** (the RUN-line template; MIR at -O2 after ISel, EXP at -O0
  after the last pass -- both in both pipelines):
  - `i32.ll` +36 functions `cmp_val_*` (14 RUN lines unchanged): the 10
    conditions as a value (zext -> i16; MIR + EXP for all of them), sext
    -> i16/i32/i64, zext -> i32/i64, 4 with a constant (the word
    boundaries; a constant on the left), 2 folds against zero (the narrow
    diamond: "tst hi; blt", "bis lo, hi; tst; bne"), select with i16 arms
    (registers, a `ne` chain, constants), select with i32/i64 arms (ONE
    chain, a PHI per word: MIR), an i1 argument of a call, an i1 return,
    the overflow bit of `llvm.uadd.with.overflow`, `and` of two
    comparisons, a store of the value, the value in arithmetic, a
    comparison used as a value AND as a branch, a select inside a call
    sequence (a stack argument), a select in a loop.
  - `i64.ll` +23 functions `cmp64_val_*`: the 10 conditions (a 7-block
    chain), sext -> i16/i64 (4 PHIs: MIR), zext -> i32/i64, 3 with a
    constant, 2 against zero ("bis x3; tst; bne"), select with i16/i32/
    i64 arms (MIR), the overflow bit of `llvm.ssub.with.overflow.i64`
    ("bit a^b, a^r; blt").
  - `libcalls.ll` +2: `fcmpval32` ("jsr PC, __ltsf2; tst R1; blt"),
    `fcmpval64` ("jsr PC, __nedf2; bis R1, R0; tst R0; bne") -- ONE call
    each: the value of an fcmp goes through the same fold against zero
    as select over fcmp (`fcmp32`/`fcmp64` are byte-identical).
  - `unsupported.ll`: the uaddov section and its 2 RUN lines removed
    (15 -> 13), the header updated.
  - `i32-diag.ll` -> `i32-pass.ll` (the pass-through checks only; 8 RUN
    lines; the negative control of lesson 147 done -- a broken LEGAL line
    fails the test).
  - The directory: 33 tests, 323 -> 312 RUN lines.
- **An executable check of the semantics** (`e35-sim.py` -- the E3.4 tool
  with a spec per function: the argument types, the result kind (R0 /
  R0-R1 / R0-R3 / the argument captured at an external call / the
  memory), the reference): `i32.ll` -- 36 functions, 220512 cases at
  -O0/-O2, 0 mismatches; `i64.ll` -- 23 functions, 141116 cases, 0
  mismatches. The order of the branches of the hand-written MIR lines is
  cross-checked against the dumps (`e35-verify.py`: 5 MIR blocks, 0
  mismatches); the EXP blocks of all the 59 functions are GENERATED from
  the dumps (`e35-expblocks.py --regen`) and then cross-checked (36 + 23
  blocks, 0 mismatches).
- **Regression**: CodeGen/PDP11 -- 33/33; the 9 paths -- 1145 = 1089
  PASS + 55 Unsupported + 1 XFAIL, 0 failures, the Unsupported names
  55/55 the same; the extended run -- 5652 = 5634 + 3 + 15, 0 failures
  (the paths do not include CodeGen/PDP11); the asm of all the tests
  against the replay of the E3.4 build (`e35-asmcmp.py --old
  e27-replay-e34`): 112 variants, 100 byte-identical, the 12 changed ones
  differ ONLY by the new functions (i32: 36, i64: 23, libcalls: 2 -- x 4
  variants = 244 new functions), no existing function changed or gone
  (`fcmp32`/`fcmp64`, all the E3.4 chains, the narrow selects --
  byte-identical); the sweep -- 174 runs + 58 round-trips, 0 failures
  (`i32-pass.ll` is swept); the hazard scanner -- 174 runs, 0 hazards;
  the probes (`e35-rcmatrix.py`: every consumer shape of a comparison
  value, 236 runs): before the step 164 failures (the fatal of E3.4) ->
  4 (only `store i1` -- "Cannot select: store (s8)", E3.6), in the
  control AND the Debug build; the control build -- 0 warnings, 0 errors.
- **The user's Debug build**: rebuilt with `e32-user-build.cmd`
  (target-only): 40 steps, 0 warnings, 0 errors; the type profiles of the
  new nodes pass the DAG verifier of the Debug build; the replay stand --
  312 RUN lines in 33 tests, 0 failed (no assert of the build fired); the
  byte comparison with the control build: 112 variants, 4 where both
  builds refuse (the diagnostic tests -- expected), 2 differences -- the
  known `call.ll -O2 farloop` (leg+npm), the same as at every step since
  E2.7. The outputs `R:\etc\temp\opencode\e27-replay-e35\` = the asm
  baseline for the next step.

### 3.18 Results of E3.6 -- byte operations i8/i1 (what has been built)

Step E3.6 (2026-12-23; NOT COMMITTED -- awaiting the user's commit "PDP11
E3.6"; the base is 7978390b8b70 "PDP11 E3.5"; target code only -- 6 files;
lessons -- `PDP11-LESSONS-EN.md` items 160-176; the journal -- `PDP11.md`
sec. 20, row E3.6). Scope (spec sec. 7.4, sec. 7.5): the types i8/i1 in
full -- the loads and stores of bytes (MOVB) and the conversions between
i1/i8 and i16 in registers. Not a single "Cannot select" remains on i8/i1.

- **The forms** (`PDP11InstrCodeGen.td`; all mapped to the canonical MOVB by
  the row `PDP11MCRel<"MOVB", 1>` on `def MOVB`):
  - `MOVB_rr` (dst, src) = `(sext_inreg GR16:$src, i8)` -- "movb Rsrc,Rdst";
    NOT tied: the destination is only written, the WHOLE register (MOVB into
    a register extends the sign of the byte to all 16 bits, sec. 1.4 item 1);
  - `MOVB_rm` (dst, mode, base, disp) = `(ldi8sx addr:$src)` -- the PatFrag
    `ldi8sx` = sextload i8 OR anyext i8 (two "(set $dst ...)" alternatives
    in ONE instruction are rejected by TableGen -- "cannot set 'dst'
    multiple times"); zextload i8 is not selected by a pattern at all (see
    the actions below);
  - `MOVB_mr` = truncstore i8 (only the addressed byte is written);
    `MOVB_im` = a truncstore of a constant;
  - one Pat: `(sext_inreg GR16:$src, i1)` -> `NEG_r (BIC_ir $src, ~1)` =
    "bic #177776, R; neg R" (0 -> 0, 1 -> -1);
  - the rest is generic: zext i8 = "and x, 255" (BIC_ir, E3.2), zext i1 =
    "and x, 1", trunc i16 -> i8/i1 = the identity.
  `PDP11MCInstLower.cpp` (the byte forms join the MOV groups) and
  `getInstSizeInBytes` (the same sizes as MOV); the AsmPrinter/MC layer are
  untouched (MOVB exists since E1).
- **The legalizer actions** (the constructor of `PDP11TargetLowering`), two
  lines only: `setLoadExtAction(ISD::ZEXTLOAD, MVT::i16, MVT::i8, Expand)`
  -- the generic "and (extload i8), 255" -> "MOVB_rm; BIC #177400";
  `setLoadExtAction({EXTLOAD, SEXTLOAD, ZEXTLOAD}, MVT::i16, MVT::i1,
  Promote)` -- the MSP430/AVR canon: the memory of an i1 becomes a byte (an
  i1 in memory IS the byte 0/1: `store i1` is legalized into "truncstore i8
  (and x, 1)"). No Custom lowering, no new node, no inserter.
- **`shouldReduceLoadWidth` (the RECONSIDER item of the sketch; decision in
  `PDP11.md` sec. 20):** the EXACT narrowing of a word load to a byte is
  ALLOWED for SEXTLOAD and ZEXTLOAD (little-endian: the byte is at the lower
  address); NON_EXTLOAD/EXTLOAD (anyext) stays FORBIDDEN -- "trunc (load
  i16)" is still a word load, `promote-i8-i1.ll` did not change. What it
  buys: "sext (trunc (load i16))" = ONE MOVB; "sra (load i16), 8" = MOVB at
  +1 (a shift libcall before); "srl (load i16), 8" / "and (load i16), 255" =
  a byte load + the mask of Expand. Why anyext must stay forbidden: a
  stack-passed zeroext argument wears `AssertZext i8`, which lets the
  generic code compare FULL registers without masks -- a byte load there
  would sign-extend bytes >= 0200 and `icmp eq i8` would be silently wrong
  (besides, the trunc of a promoted value is the identity). i1 is never a
  "round" type, so a load is never narrowed to i1. At -O2 a stack argument
  of the entry block is a load from `%fixed-stack.N` (the narrowing
  applies); at -O0 it is a CopyFromReg ("mov; movb R,R" -- no load node).
  Effects on the existing tests: ONE function (`and-or-xor.ll:
  and_i32_ri` at -O2 -- "and (load), 255" of an i32 stack argument: mov ->
  movb, the same mask, the same price).
- **`allowsMisalignedMemoryAccesses` = true, `*Fast = 1`:** data do not need
  alignment on the PDP-11. `load/store i16, align 1` = a plain MOV (before:
  an UNLISTED "Cannot select"); memcpy/memset with align 1 go in WORDS + a
  byte pair for the odd tail (the sketch said "byte pairs" -- amended). Fast
  must be non-zero: the overlapping pairs of an odd tail.
- **Knowingly not here -- E4 candidates:** (a) the byte RMW in MEMORY
  (CLRB/INCB...: today load/op/store), CMPB/TSTB/BITB (a byte load goes to
  a register first), "CLR R; BISB mem,R" for zextload (2 bytes shorter; it
  needs a pseudo with a custom inserter and a tied RMW form of BISB);
  (b) the class "a mask after a boolean value" that the op legalizer creates
  AFTER the last DAGCombine: the "and x, 1" of `store i1` of a comparison
  (one BIC at -O0 and -O2 alike) and the "and 255" of `zext (load i1)` --
  the generic Promote keeps ZEXTLOAD (LegalizeDAG.cpp: "NewExtType = ExtType
  == ZEXTLOAD ? ZEXTLOAD : EXTLOAD"), the Expand puts "and (extload i8),
  255" UNDER `AssertZext i1`: "movb; bic #177400" instead of one movb (for
  the byte 0/1 the mask is redundant). AssertSext/AssertZext are TRANSPARENT
  for the DAG ISel (SelectionDAGISel.cpp `SelectCodeCommon`: replaced by
  the operand BEFORE any pattern match) -- a Pat rooted at the AssertZext
  was tried in the session and is dead code (484 asm files identical with
  and without it). Removing these masks needs a pre-ISel hook
  (`SelectionDAGISel::PreprocessISelDAG`, ~16 lines) or a Custom action for
  the loads of i1 -- a design decision for the user; (c) "sext i16 -> i32"
  via tst/sxt (the high word is "sra 15" = a libcall; E3.10+), the i8
  shifts by instructions.
- **Tests:** four NEW files -- `byte-ops.ll` (24 functions; 14 RUN lines:
  the template + 2 MIR + 2 NOT-only), `i8.ll` (33; 12), `sext-zext.ll` (36;
  12), `i1.ll` (32; 10); `libcalls-mem.ll` +3 functions (cpy1/cpy1o/set1 --
  align 1); `unsupported.ll` 13 -> 9 RUN lines (sext, i8load, i8store,
  memcpy1 removed); `promote-i8-i1.ll` -- comments only (its asm is
  byte-identical); `and-or-xor.ll` -- one OPT line. The deliberate lines
  are NOT "CHECK-NOT after a label" (useless: its region ends at the next
  directive) but NOT-only prefixes where a NOT BETWEEN two LABELS covers the
  whole block (NOW in byte-ops, NW in sext-zext, PREP in i8) and
  `--implicit-check-not` for the whole file ("no other byte instruction
  anywhere -- the E4 forms"); `hi_tbyte` is pinned tolerantly (the upper
  bits of the returned i8 are unspecified: the redundant mask may come and
  go). The negative control (lesson 147): 13 deliberately broken lines --
  every one fails lit BY ITS OWN directive.
- **Regression:** CodeGen/PDP11 -- 37/37 (356 RUN lines); the 9 paths --
  1149 = 1093 PASS + 55 Unsupported + 1 XFAIL, 0 failures, the Unsupported
  names 55/55 the same; the extended run -- 5652 = 5634 + 3 + 15, 0
  failures; the asm of all the tests against the replay of the E3.5 build
  (`e36-asmcmp.py --old e27-replay-e35`): 112 variants, 106 byte-identical,
  the 6 changed = `and_i32_ri` x2 (above) + libcalls-mem x4 (the 3 new
  functions), nothing gone; the sweep -- 198 runs + 66 round-trips, 0
  failures; the hazard scanner -- 198 runs, 0 hazards; the probes
  (`e36-rcmatrix.py`: 121 functions x {O0,O2} x {leg,npm} = 484 runs):
  before the step 264 failures -> 0; the E3.5 probes -- 236/236 (the former
  `w_store` "Cannot select: store (s8)" is green); the control build -- 0
  warnings, 0 errors.
- **An executable check of the semantics** (`e36-sim.py`: byte memory, MOVB
  per the spec sec. 1.4 item 1, the libcalls emulated; a spec per function):
  byte-ops -- 45094 cases, i8 -- 96694, sext-zext -- 105295, i1 -- 87160,
  libcalls-mem -- 9000, at -O0 AND at -O2: 686486 cases, 0 mismatches; a
  byte store is compared as a WHOLE block (only the addressed byte changes);
  0x7F/0x80/0xFF are in the pools. Found on the way (both in the tests, not
  in the codegen): the draft's sum8 was a DO-WHILE loop returning the
  previous partial sum (2371 mismatches -> the IR is a while-loop now); the
  driver had run functions WITHOUT arguments zero times (14 of the new
  functions -- the global loads/stores; now one case each and "NO CASES" is
  an error).
- **The user's Debug build:** rebuilt with `e32-user-build.cmd` (target-only:
  149 + 30 steps, 0 warnings, 0 errors); the replay stand -- 356 RUN lines in
  37 tests, 0 failed; the byte comparison with the control build: 128
  variants, 4 where both builds refuse (expected), 122 identical, 2
  differences -- the known `call.ll -O2 farloop`. BUT the first assert of
  the user's build fired at E3.6 -- NOT this backend's: at -O2 ANY i8 load
  whose IR alignment is 1 while the address is inferred as 2-aligned (the
  first field of an align-2 struct global; a plain load, a sext- or a
  zext-load alike) hits `Assertion failed: NewLoad.getNode() == N`
  (`DAGCombiner.cpp:21835`, `visitLOAD`: the refinement of the alignment
  does not find the node in the CSE map and creates a duplicate load);
  reproduced for x86_64 in the same Debug build; NOT reproducible in the
  Release + assertions build. Upstream candidate No. 7 (sec. 6); the
  reproducer -- `R:\etc\temp\opencode\e36\e36-assert\v.ll`. `byte-ops.ll`
  avoids it honestly (`@pair` is declared `align 1` -- a packed record whose
  i16 field is read unaligned). In kind this also explains a one-off
  difference in the Release build (a probe once came out without a redundant
  mask and never again).
- The outputs `R:\etc\temp\opencode\e27-replay-e36\` = the asm baseline for
  the next step (E3.7).

### 3.19 Results of E3.7 -- the multiplication i16: MUL into an odd
register (what has been built)

Done 2026-12-24 (the preparation record
`R:\etc\temp\opencode\e37\e37-plan.md`, the operational one
`e37-progress.md`; the source of truth of the 17 file edits
`e37-apply.py`; the code is in the tree, awaiting the user's commit
"PDP11 E3.7").

- **The forms.** `mul i16` with +mul/+eis -> the node `PDP11ISD::MUL`
  (`SDT_PDP11Mul`) -> `MUL_rr` / `MUL_ir` (outs `GR16Odd:$dst`, ins
  `GR16Alloc:$src1` (tied) + `GR16Alloc:$src2` / `i16imm:$src2`),
  `Defs = [PSW]`, `isCommutable`; the canonical `MUL` (F3, 070RSS);
  the immediate form is 4 bytes; `AppendF3` in PDP11MCInstLower -- the
  common helper for the F3 family (XOR_rr switched to it; DIV/ASH/ASHC
  add their cases in E3.9-E3.12); `getInstSizeInBytes` knows both
  forms. No memory form (E4): «mul mem,Rodd» is MOV + MUL today. The
  action: `setOperationAction(ISD::MUL, i16, STI.hasMUL() ? Custom :
  LibCall)` + `case ISD::MUL` in `LowerOperation` -> the node;
  MULHS/MULHU/SMUL_LOHI/UMUL_LOHI stay Expand -> `mul i32/i64` stay
  `__mulsi3`/`__muldi3`; `x * 2^k` stays a shift libcall until E3.10
  (visitMUL folds it to shl WITHOUT a legality check); the
  divisibility folds «urem x,3 == 0» now emit the MUL instruction (an
  intended effect, pinned by the tests).
- **T9, THE SUBTARGET CORRECTION (the sketch's assumption was false).**
  The E3.6 `PDP11Subtarget` built `TLInfo` BY VALUE in the member-init
  list and parsed the features in the constructor BODY -- inside the
  TargetLowering constructor every `hasXxx()` returned the default
  (false): a feature-dependent setOperationAction silently got the
  wrong action, and the MUL would never have been selected (proven on
  the first private build). Fix (the Mips canon):
  `std::unique_ptr<const PDP11TargetLowering> TLInfo` created in the
  constructor body AFTER `initializeSubtargetDependencies()`;
  `getTargetLowering()` returns `TLInfo.get()`. The sec. 4.2 sentence
  ("the action tables by features ... in the TargetLowering
  constructor") becomes true only WITH this fix.
- **The EIS textual order (an E1 defect, fixed together -- P1 = YES).**
  In MACRO-11 and GNU as the EIS four are «mul src,R» (binutils
  PDP11_OPCODE_REG_OP_REV): the register operand goes SECOND and must
  be a BARE register; our E1 assembler took «mul R,src» and did not
  check the first operand («mul #3,r1» assembled SILENTLY into «mul
  PC,R1» [c1 71], `mul (r1)+,r0` lost the modifier). Fixed: the
  AsStrings «mul $opnd, $opnd_reg» (the MCInst layout, the decoder and
  the emitter are UNCHANGED), the parser group GR_GenOp_Reg (source
  first, register second, the bare-register error «ожидается регистр
  (Rn) без модификаторов адресации»), the same check for JSR/XOR
  (P2 = YES), the ordinals of the model-dependent diagnostics for
  FmtEIS (the GenOp is the FIRST textual operand). The four MC tests
  rewritten with the operands swapped (the encodings unchanged), the
  new negative `eis-syntax-invalid.s` (7 wrong forms). CONSEQUENCE:
  EIS text written in the OLD order with both operands registers now
  means the OPPOSITE («mul r0,r1»: old = R0*R1 -> R1, new = R1*R0 ->
  R0); the decision goes into PDP11.md sec. 20 (the spec's sec. 1.4
  notation «MUL R,src» is the user's to amend; sec. 8.3 «MUL
  src,Rodd» is what we follow, as sec. 0 item 4 says).
- **The real shapes** (the probes, 58 functions x 4): -O0 and -O2 of
  the simplest mul are identical: «mov R1,-(SP); mov R0,R1; mov
  4(SP),R0; mul R0,R1; mov R1,R0; mov (SP)+,R1; rts PC»; the
  two-address pass COMMUTES MUL_rr when it saves a copy (mul_comm);
  the destinations R1/R3/R5 (R1/R3 under pressure); R1/R3 are
  callee-saved -> saved/restored around the muls; with +eis 180 MUL /
  0 `__mulhi3` (before the step: 0/180); with the default CPU every
  probe and every old test is byte-identical to E3.6 (228/228 and
  128/128).
- **The tests** (54 RUN lines in 3 new files; the deliberate lines are
  NOT-only/COUNT-only prefixes between their own labels, each proven
  able to fail: 35 broken-line cases + 4 synthetic FLAGS inputs):
  `mul-eis.ll` (25 functions: every mul shape; the negatives -- no
  mul into an even register, no old-order text, no `__mulhi3`; the
  diff-based equivalence +mul/vm1g/vm1g-new-PM vs +eis; MIR after
  ISel at -O2 in both pipelines), `mul-noeis.ll` (6 functions: the
  libcall; vm1a/lsi11 == generic by diff; no mul at all),
  `cpu-vm1g-mul.ll` (5 functions: vm1g emits mul but not div/ash ->
  the libcalls; the EF_PDP11 flags 0x1C). The scheduler-order region
  of the __mulhi3 loop is RELAXED in `mul-noeis.ll` (the call.ll
  farloop class: Debug/clang64 and Release/MSVC emit the two setup
  loads in the opposite order, both correct -- the simulator proves
  it on each build's own objects; the relaxed lines have their own
  negative-control cases). Comments only in `cpu-flags.ll` and
  `libcalls.ll` (their asm is byte-identical). The opcode enum
  shifted: MUL=454, MUL_ir=455, MUL_rr=456, everything after +3; the
  Bcc codes (the only numbers pinned in MIR checks) did not move.
- **The verification.** The private build of the preparation and the
  control build agree everywhere (the staged tests are regenerated
  byte-identically by both, 3/3; the probe asm 228/228 twice). lit:
  CodeGen/PDP11 40/40 (410 RUN lines), MC/PDP11 30/30,
  MC/Disassembler/PDP11 4/4. The regression: the 9 paths 1153 = 1097
  PASS + 55 Unsupported + 1 XFAIL (the PASS names 1093 -> 1097,
  exactly the four new tests -- `e37-regv.ps1`); the extended run
  5652 unchanged; asmcmp against the E3.6 replay 128/128; the sweep
  216 runs / 72 round-trips; the hazard scan 216/0. The executable
  check: 206 060 cases (139 506 + 36 252 + 30 302) at -O0 AND at -O2,
  0 mismatches. The user's Debug build: 46 steps, 0 warnings;
  PHASE1 410/410; PHASE2 140 variants, 4 honest refusals, 130
  identical, 6 diffs -- the known call.ll -O2 farloop + the same
  scheduler class in the mul loops of the new tests (characterized
  and benign).
- **Found on the way (not E3.7's):** `llvm.smul.fix.i16(i16 %a, i16
  %b, i32 0)` -> "LLVM ERROR: Do not know how to expand this
  operator's operand!" (both feature sets, BEFORE and AFTER; the
  generic promotion of the i32 scale operand; no owner line in
  `unsupported.ll`) -- a candidate for E3.14. And the CONTROL-BUILD
  DEPS DEFECT (lesson 193): the first incremental build after the
  header change linked stale objects (every select failed) -- a
  build-dir repair, not code; the PDP11 .obj files are force-rebuilt
  after every target header/.inc change from now on.
- The outputs `R:\etc\temp\opencode\e27-replay-e37\` = the asm
  baseline for the next step (E3.8); `R:\etc\temp\opencode\e37.log`,
  `e37-ext.log` and `e37v.log` (the PASS names) = the regression
  baselines; the tools -- sec. 6, the `e37-*` block.

### 3.20 Results of E3.8 -- the register pairs GR32Pair: the
infrastructure + the full product of i16 (what has been built)

Done 2026-12-25 (the preparation record
`R:\etc\temp\opencode\e38\e38-plan.md`, the operational one
`e38-progress.md`; THE SOURCE OF TRUTH of the edits: the driver
`e38-apply.py` + the spec modules `e38-x-*.py` (9 files, +567/-56) and
the SECOND driver `e38-renum.py` (five old tests, the MIR-pinned Bcc
opcodes +2); the code is in the tree, awaiting the user's commit
"PDP11 E3.8").

- **The way to the instruction (D1, the sketch's Custom actions
  rejected).** NO legalization-action changes: MULHS/MULHU/
  SMUL_LOHI/UMUL_LOHI i16 stay Expand -- their generic creators are
  gated by isOperationLegalOrCustom, and Custom would open them ALL
  (BuildSDIV/BuildUDIV: the division by a constant as mulh + shift
  chains with libcalls; expandMUL: the schoolbook mul i32/i64) -- a
  regression against E3.7. The full product is reached by a TARGET
  DAGCombine only: `setTargetDAGCombine({ISD::MUL, ISD::SMULO,
  ISD::UMULO})` when hasMUL(); `PerformDAGCombine` (it runs BEFORE
  legalization): `mul i32/i64` of two 16-bit operands (SIGN_EXTEND /
  ANY_EXTEND / ZERO_EXTEND from <= i16, sextload/zextload/anyext-load,
  a constant) -> the node `PDP11ISD::MUL_LOHI` (two i16 results lo/hi,
  the SIGNED product) packed into BUILD_PAIRs; both unsigned ->
  `correctUnsignedHigh` (hi_u = hi_s + (a<0 ? b : 0) + (b<0 ? a : 0);
  an operand with bit 15 known zero needs no correction); an i64
  result: the upper words are the SIGN EXTENSION of hi (SRA hi,15) or
  zeros -- a real codegen bug of the first rehearsal (the simulator:
  4 * 32767 gave the words 0x0001, 0x0001), fixed before the tree was
  touched; SMULO/UMULO i16 -> the node + setcc (signed: hi != SRA
  lo,15 -- a `__ashrhi3` call until E3.10, as in the generic
  expandMULO; unsigned: the corrected hi != 0); the flag unused ->
  the plain mul i16 of E3.7; anything else -> SDValue() (the generic
  libcall, as on E3.7); i32/i64 mulo -> the honest fatal (E3.14). A
  small gain beyond the sketch: `trunc ((long)a * (long)b)` is one MUL
  (was a `__mulsi3` call; DAGCombiner hides the sexts in any_extend).
- **The selection (C++, the ARM/RISCV canon).** A node with an
  illegal type cannot exist before selection (LegalizeOp asserts), so
  the pair is built in `PDP11DAGToDAGISel::selectMulLoHi` as MACHINE
  nodes: REG_SEQUENCE (operand 0 = the register-class index
  GR32PairRegClassID; the unread lane an IMPLICIT_DEF -- ISD::UNDEF is
  never selected), the multiplicand in the EVEN register (sub_hi),
  MUL_PAIR_rr / MUL_PAIR_ir (tied "$src1 = $dst", NOT commutable, no
  pattern), the used result words as EXTRACT_SUBREG machine nodes;
  the value type of the pair nodes = MVT::i16 (the ILP scheduler reads
  the VT of every used def; i32 would crash it, MVT::Untyped too).
- **The infrastructure (PDP11InstrInfo).** copyPhysReg of a pair =
  two MOV_rr by words; a spill/reload = ONE pseudo per access
  (SPILL_PAIR/RELOAD_PAIR -- the allocator counts instructions), both
  expanded in expandPostRAPseudo into two MOV_mr/MOV_rm (the MMO
  split into two 2-byte ones; the target erases the pseudo; a
  physical register operand never carries a subregister index);
  loadRegFromStackSlot with a SubReg reads one word at the subreg
  offset; mixed combos = honest fatals. getInstSizeInBytes 2/4;
  MCInstLower: the canonical MUL with the EVEN register of the pair.
- **The honest diagnostic.** llvm.{s,u}mul.with.overflow.i16 without
  +mul -> the new message naming the missing instruction
  («требует команду MUL (+mul: -mcpu=vm1g или -mattr=+eis)»); i32/i64
  -> «будет реализован на этапе E3.14 (цепочки переноса)»
  (unsupported.ll updated).
- **The tests.** Two NEW files (not a section of mul-eis.ll, so that
  its deliberate lines stay): `mul-pair.ll` (26 functions, 26 RUN
  lines; DEF = NOT-only on the default CPU, NOW = NOT-only, MIR after
  ISel in both pipelines, OBJ bytes, the diff-based equivalence
  +mul/vm1g/new-PM == +eis) and `mul-overflow.ll` (8 functions, 21
  RUN lines; no DEF lines -- without +mul every function is an honest
  fatal, unsupported.ll owns that case; the file joined the
  diagnostic -Skip lists of the shared sweep/hazard tools for the
  same reason). The negative control of the deliberate lines: 17
  broken-line cases, all fail by their own directive
  (e38-litfail.py --tree). THE MIR-PINNED Bcc OPCODES of five OLD
  tests renumbered +2 by e38-renum.py (i32.ll 39, i64.ll 60,
  mul-eis.ll 1, select-call.ll 7, sink-select-crash.ll 2): the two
  new pseudos sort in the opcode enum BEFORE every non-pseudo
  instruction (CodeGenTarget.cpp: isPseudo first, then by name), so
  EVERY non-pseudo opcode shifts +2 (Bcc_cg 354..397 -> 356..399;
  the E3.7 experience did NOT generalize -- its shift was purely
  alphabetical and below the Bcc region). The rehearsal's blind spot:
  e38-oldcmp.py skips the -stop-after RUN lines; the control lit
  (V4) was the first to see it -- 5 old tests failed on their MIR
  lines, 109 pins renumbered, lit 42/42 again.
- **The verification.** The control build = the private rehearsal
  build everywhere (the two tests regenerated in the tree
  byte-identically, 2/2; the probe asm 224/224 under +eis, 184/184 by
  default -- the default CPU is byte-identical to E3.7; 28 probes
  change, 18 must-not-change shapes do not, 10 shapes that were an
  honest fatal now compile; -O1/-O3: 236 runs, 8 failed = the 2
  generic crashes, 57/57 round-trips, 0 hazards). lit: CodeGen/PDP11
  42/42 (457 RUN lines), MC/PDP11 30/30, MC/Disassembler/PDP11 4/4.
  The regression: the 9 paths 1155 = 1099 PASS + 55 Unsupported + 1
  XFAIL (the PASS names 1097 -> 1099, exactly the two new tests); the
  extended run 5652 unchanged; every old test byte-identical in
  every variant of its own RUN lines (113 variants incl. +eis/vm1g;
  the MIR lines are verified by lit itself); the sweep 222 runs / 74
  round-trips; the hazard scan 222/0. The executable check
  (e38-sim.py on the control build): 206 098 cases (157 630 + 48 468)
  at -O0 AND at -O2, 0 mismatches. The user's Debug build: 33 steps,
  0 warnings; PHASE1 457/457; PHASE2 144 variants compared (the
  split-file tests aside), both refuse 8 (musttail x4 -- the known;
  mul-overflow x4 -- the new honest default-CPU fatal), 136
  byte-identical + 8 diffs: the 6 known (call.ll -O2 farloop x2, the
  E3.7 mul loops x4) + mul-pair x2 -- the DEFAULT-CPU -O2 store order
  around the __mulsi3 call (the scheduler class again; the region is
  NOT pinned by the tests, PHASE1 passes; the simulator on the Debug
  build's OWN objects: 157 630 cases, 0 mismatches, with +eis and on
  the default CPU alike).
- **Found on the way (not E3.8's):** the SECOND pre-existing generic
  crash: `llvm.smul.fix.i32(a, b, scale != 0)` asserts in the type
  legalizer ("TableId should be non-zero", LegalizeTypes.h:161; both
  CPUs, BEFORE = AFTER) -- an E3.14 candidate, no owner in
  unsupported.ll yet.
- The outputs `R:\etc\temp\opencode\e27-replay-e38\` = the asm
  baseline for the next step (E3.9); `R:\etc\temp\opencode\e38.log`,
  `e38-ext.log` and `e38v.log` (the PASS names) = the regression
  baselines; the tools -- sec. 6, the `e38-*` block.

### 3.21 Results of E3.9 -- the division i16: DIV and SDIVREM at +eis
(what has been built)

Done 2026-12-25 (the preparation record
`R:\etc\temp\opencode\e39\e39-plan.md`, the operational one
`e39-progress.md`; THE SOURCE OF TRUTH of the edits: the driver
`e39-apply.py` + the spec modules `e39-x-*.py` (10 target files,
+409/-38; the eleventh file is `libcalls.ll` -- HEADER COMMENTS only)
and the SECOND driver `e39-renum.py` (seven old tests, the MIR-pinned
Bcc_cg opcodes +2, 113 pins); the code is in the tree, awaiting the
user's commit "PDP11 E3.9").

- **The actions and the node.** SDIV/SREM i16 -> STI.hasEIS() ?
  Custom : LibCall; SDIVREM/UDIVREM i16 stay Custom (E3.1).
  LowerDIVREM (the signed cases): with +eis -> the node
  `PDP11ISD::DIVREM` (two i16 results: value 0 = the quotient ->
  sub_hi, the EVEN register; value 1 = the remainder -> sub_lo, R+1);
  SDIVREM without +eis -> MERGE_VALUES(sdiv, srem) = two libcalls, as
  before; UDIVREM always (DIV is signed). LowerOperation: the new
  cases ISD::SDIV / ISD::SREM -> LowerDIVREM(Op).getValue(0|1).
  INT16_MIN / -1 and a zero divisor are UB in LLVM (V=1 on the
  hardware): no handling; the simulator models V honestly and its
  generators never produce them (the types "16nz"/"8nz"/"8snz").
- **The lever (P1, a deviation from the sketch's letter).**
  `isIntDivCheap(VT)` = VT == i16 || VT == i1 on EVERY CPU (the i1 is
  MANDATORY: SimplifySetCC passes the SETCC RESULT type, and with it
  the fold «(x % C) == 0» is closed for every operand width). Effects:
  at +eis EVERY signed division/remainder is the DIV (DAGCombiner
  keeps «x / 2^k» a division instead of building the shift chain
  before legalization; both halves with a constant divisor are one
  DIV); on the default CPU ONE libcall per operation instead of the
  2-7-libcall chains (a change of the E3.8 default-CPU code -- the
  point of "otherwise a libcall", no old test divides by a constant);
  the PRE-EXISTING E3.8 crash on «(x % C) == 0» («Cannot select: i16
  = rotr», both CPUs, ALL levels -- prepareSREMEqFold builds a rotate
  before ops legalization and ROTL/ROTR i16 have no lowering) is GONE,
  and the i32/i64 «(x % C) == 0» chains lost 7/7/10 libcalls. The
  price: the generic folds «x % -1 = 0» and «x % C -> x - (x/C)*C»
  are closed -- the first is returned by the TARGET DAGCombine
  (`setTargetDAGCombine({ISD::SREM})`; the case MUST end with
  `return SDValue();` -- a `break;` falls into the SMULO/UMULO tail of
  PerformDAGCombine and had turned every remainder into a
  multiplication in the rehearsal: 152 failed runs, three old tests
  changed -- caught by the whole-suite rehearsal on a COPY);
  udiv/urem and the i32/i64 divisions are untouched.
- **The selection and the expansion.** `selectDivRem`: the machine
  pseudo DIVMOD_rr / DIVMOD_ir (the immediate = the i16 APInt; the
  dividend may stay a Constant -- the selection loop materializes
  it), the pair built as MACHINE nodes (REG_SEQUENCE; EXTRACT_SUBREG
  of sub_hi/sub_lo only for the used words; the value type MVT::i16
  -- the ILP scheduler, the E3.8 canon), no pattern. DIVMOD_rr
  carries `Constraints = "@earlyclobber $dst"` -- a REAL codegen bug
  of the first rehearsal, found by the simulator: without it the RA
  may allocate the DIVISOR into the def pair, and the expansion's
  first instruction (the MOV into the odd lane) destroys it (div_bz:
  the pair R0:R1, the divisor in R1; the hazard scanner got the rule
  "the register divisor must not lie in the pair"). The expansion is
  in expandPostRAPseudo -- AFTER RA, not the sketch's FinalizeISel
  custom inserter: only there is the chain «MOV -> SXT by the flag N»
  unbreakable (no RA spills/copies can get between them):
  «mov dividend,Rodd» -> «sxt Reven» (Uses = [PSW]) -> «div
  divisor,Reven» / «div #imm,Reven» (the real forms DIV_rr/DIV_ir;
  the tied use of DIV is a PLAIN explicit operand -- RegState::
  Implicit would move it behind $psw and break MCInstLower's operand
  numbering). Sizes: DIVMOD_rr/ir 6/8, DIV_rr/ir 2/4, SXT_r 2. The
  canonical DIV/SXT got their CodeGenToMC rows (PDP11MCRel); the
  simulator models SXT by N and DIV per the SIMH J11/11-70 semantics
  (V only for a zero divisor, -2^31/-1 and a 16-bit-overflowing
  quotient -- no conservative high-word check: «mov; sxt; div» is
  valid for every divisor but 0 and INT16_MIN/-1).
- **The pre-existing defects found (all with evidence on the control
  build; none is E3.9's doing).** (a) the VLA + call frames
  MISCOMPILE at -O1+ (found by the simulator: div_vla, a = 0x7c6b, b
  = 0x8000 -> got 0, want 31851): libcalls for PURE nodes chain from
  the ENTRY node; with a dynamic alloca the scheduler may set up the
  call frame BEFORE the SP update and put the CALL after it -- the
  callee reads its stack arguments from the VLA (the evidence:
  e39-probe-vla.ll; -O0 SourceOrder is right; the OWNER: the proposed
  E3.9b, sec. 4.5 -- the user's decision P2); (b) the rotations i16
  crash («Cannot select: i16 = rotl»; llvm.fshl.i16 and the idiom
  «or (shl x,1), (lshr x,15)»; the owner E3.10); (c) the known
  upstream candidate No. 7 (the alignment-refinement CSE assert,
  sec. 3.18) re-surfaced through the first draft of div-eis.ll (the
  loads from globals carried an explicit align 1) -- the loads now
  carry the natural alignment, as `byte-ops.ll` avoids the shape;
  the trigger needs no division at all (one load + ret).
- **The tests.** Two NEW files: `div-eis.ll` (33 functions, 24 RUN
  lines: both pipelines x -O0/-O2 with -verify-machineinstrs, the
  double syntax check, MIR after ISel in both pipelines -- the
  pseudo prints «early-clobber %N:gr32pair», OBJ bytes + the
  relocation names, the diff-based equivalence -mcpu=vm1g == the
  default CPU (vm1g has no DIV), the DEF/NOW NOT-only prefixes) and
  `udiv.ll` (12 functions, 21 RUN lines: the same template + the
  equivalence +eis == the default CPU). The two independent result
  moves after the DIV (divrem_rr / divrem_c3 / div_fp, both halves
  live) are pinned ORDER-AGNOSTICALLY (CHECK-DAG: the user's Debug
  and the control builds order them differently at -O0, the class of
  the E3.7 D-9 / E3.8 R2 scheduler remedies; -O2 is byte-identical);
  the OBJ chunk of divrem_rr stops at the DIV. NO sdivrem.ll:
  llvm.sdivrem is NOT an IR intrinsic (the class of lesson 204) --
  «both halves in one function» is the divrem_rr function + the MIR
  block; two identical machine pseudos are CSE'd by the DAG even at
  -O0. `libcalls.ll` got the header comments only. The opcode enum:
  the two new pseudos sort before every non-pseudo (DIVMOD_ir = 332,
  DIVMOD_rr = 333) -> the MIR-pinned Bcc_cg opcodes of SEVEN old
  tests renumbered +2 (113 pins: i32.ll 39, i64.ll 60, mul-eis.ll 1,
  mul-overflow.ll 3, mul-pair.ll 1, select-call.ll 7,
  sink-select-crash.ll 2).
- **Verification.** The control build: 47 steps, 0 warnings. The
  matrices (158 probes x {O0,O2} x {leg,npm}): 632 runs, 56 failed on
  the default CPU / 16 at +eis -- exactly the rehearsal's (the 40
  honest mul-overflow fatals + the 8 known generic smul-fix crashes +
  the 8 rotations; the 12 «(x % C) == 0» crash runs of BEFORE are
  GONE); every unchanged probe byte-identical (576/576, 616/616); the
  old tests IDENTICAL against the preserved E3.8 tools (123 variants,
  117 identical, 6 both-fail; e39\ctl38\bin -- lesson 226); -O1/-O3:
  660 runs, 24 failed (the 6 known probes), 159 round-trips (0 bad),
  hazards 0. lit: CodeGen/PDP11 44/44 (502 RUN lines), MC/PDP11
  30/30, MC/Disassembler/PDP11 4/4; the 9 paths 1157 = 1101 PASS + 55
  Unsupported + 1 XFAIL, the PASS names 1099 -> 1101 (exactly
  div-eis.ll, udiv.ll); the extended run 5652 = 5634 + 3 + 15
  unchanged; the asm of every old test byte-identical per function
  (144 variants); the sweep 234 runs / 78 round-trips, 0 failures;
  the hazard scan 234/0 (the scanner got the two division rules:
  the chain mov->sxt->div adjacent, one pair; the register divisor
  outside the pair). The negative control of the deliberate lines:
  25 cases, ALL OK (the files restored byte-identically). The
  simulator (e39-sim.py): 532 056 executed cases (193 504 x 2 +
  72 524 x 2, +eis and the default CPU alike), 0 mismatches. The
  user's Debug build: 40 steps, 0 warnings; the direct compiles of
  the two files x {O0,O2} x both pipelines x both CPUs with the
  verifier: 16/16 green (with the first draft's align-1 loads
  div-eis.ll -O2 had hit the upstream candidate No. 7 -- the fix is
  the natural alignment, the generated code is UNCHANGED);
  PHASE2 of the stand: 160 variants = 40 non-split-file tests x 4, both refuse 8
  (musttail x4 + mul-overflow x4), 152 compared = 144 byte-identical
  (136 old + the 8 new variants of div-eis.ll/udiv.ll) + 8 known
  diffs..
- The outputs `R:\etc\temp\opencode\e27-replay-e39\` = the asm
  baseline for the next step; `e39.log`, `e39-ext.log` and
  `e39v.log` (the PASS names) = the regression baselines; the tools
  -- sec. 6, the `e39-*` block.

### 3.22 Results of E3.9b -- the fix of the VLA + call frames miscompile

- **The defect** (found by the E3.9 simulator; PRE-EXISTING since E2.6;
  -O1/-O2, both pipelines; -O0 was right by the source order). A libcall
  of a PURE node (sdiv/srem/mul/shifts...) is chained from the ENTRY node
  (`TargetLowering::makeLibCall`: «By default, the input chain to this
  libcall is the entry node of the function»), while the SP accesses of
  the body -- a dynamic alloca («SP -= size»), llvm.stacksave (a read),
  llvm.stackrestore (a write) -- hang on the IR chain. The two chains are
  parallel; the SD schedulers IGNORE physical-register dependencies
  (ScheduleDAGSDNodes.cpp: `if (Cost >= 0 && !StressSched) PhysReg =
  MCRegister();`), so ISel itself could emit «mov Rn, SP» (or the copy of
  SP for stacksave) INSIDE a call frame -- between ADJCALLSTACKDOWN and
  CALL:
  ```
    tst -(SP)         ; the frame of __modhi3
    mov SP, R4        ; the address of the slot
    mov R3, @R4       ; the stack argument
    mov R3, SP        ; <-- WRONG: SP = slot - size
    jsr PC, __modhi3  ; the callee reads its argument from the VLA
  ```
  Effects: the callee reads its stack argument from the VLA; a VLA whose
  copy of SP was taken inside a frame is computed relative to the slot;
  in a loop with stacksave/stackrestore the stack leaks a word per
  iteration (the saved SP comes from inside a frame). The MIR level
  neither creates nor repairs it: ADJCALLSTACKDOWN/UP (Uses/Defs of R6)
  and MOV_rsp give RAW/WAR/WAW edges, so the machine schedulers PRESERVE
  the order of the SP accesses w.r.t. the brackets. MSP430/AVR have no
  dynamic allocas (Expand); X86 wraps its alloca in a zero-size CALLSEQ
  and passes no libcall arguments on the stack on x86-64 -- the class was
  never seen upstream; on PDP11 every 2-argument libcall has a stack
  argument.
- **The scale** (the E3.9 tools, `e39b\ctl39\bin`): the scan over the
  positive tests -- 12 asm hazards (mul-eis.ll mul_vla: the copy AND the
  write of SP inside a frame, 8 variants; mul-pair.ll pair_vla: the copy,
  4 variants; the DEFAULT CPU only -- their RUN lines carry +eis); the
  probes (probe2, probe3, probe5 -- 36 functions): 228 in the final asm
  at -O1/-O2 (4 + 15 + 38 per variant, both pipelines), 0 at -O0; the
  simulator on the old
  tools: 7131 mismatches of 31132 cases at -O2 in 9 of the 10 functions
  of vla-call.ll (0 at -O0; 0 at +eis).
- **The design history** (three attempts; lessons 229-232): (1) «the
  libcall after the last lowered SP access» -- a CYCLE («Overran sorted
  position ... Detected cycle in SelectionDAG»): the size of the alloca
  is itself a libcall, and `SelectionDAG::Legalize` visits the nodes in
  the REVERSE order of creation, calling LowerOperation of a Custom node
  BEFORE the operands of its result; (2) «+ the mirror (an SP access
  after the already built libcalls)» -- two flaws: the mirror must skip
  the libcalls already standing after a LATER SP access; the anchor is the
  IR-LATEST lowered SP access before the IR-earliest one FED by the node;
  (3) the final rule: of the two lowerings the one done SECOND is chained
  after the first, in the direction consistent with the data. REJECTED:
  the X86 zero-size CALLSEQ wrapper (its nodes are separate SUnits on a
  chain that stays parallel to the libcall's -- no guarantee at the SD
  level; at the MIR level the brackets' R6 operands already give
  everything); a post-ISel MIR fixup (incomplete: «alloca a; alloca b; q =
  (ptrtoint b) / x» needs the frame after both SP writes while its
  argument store needs b's pointer computed after the write of a --
  lesson 233); the outgoing arguments as PUSHes glued to the CALL (a
  redesign of every call for what is an ordering of the DAG); «a saved SP
  restored around the frames» (does not remove the interleaving).
- **The implementation** (target code only; 4 files +354/-3 by
  `e39b-apply.py`, the source of truth): the state of the current block
  in `PDP11MachineFunctionInfo` (SPChains -- the lowered SP accesses in
  the order of lowering, i.e. from IR-late to IR-early; SPCopies -- their
  CopyToReg/CopyFromReg nodes; LibcallEnds -- the callseq_end nodes of the
  pure libcalls; LibcallNode -- the node whose libcall LowerOperation is
  building), erased in `PDP11DAGToDAGISel::PreprocessISelDAG` (the start
  of every block); the producers -- `chainAfterLibCalls` +
  `rememberSPAccess` in LowerDYNAMIC_STACKALLOC / LowerSTACKSAVE /
  LowerSTACKRESTORE; the consumer -- `chainLibCallAfterSP` in LowerCall
  for `!CLI.CB && chain == the entry node` (the exact feeding test
  `W->hasPredecessor(N)` when the node is known -- a scope in
  LowerOperation; else by the IR order of the SDLoc + the libcall name:
  sdiv and srem of one sdivrem share the IR order); the end of every pure
  libcall sequence is recorded. A function without SP accesses in the
  body gets NO new nodes: the code of every other test is byte-identical.
- **The tests.** NEW `vla-call.ll` (10 functions, 14 RUN lines: both
  pipelines x -O0/-O2 with -verify-machineinstrs, the object at -O0, the
  double syntax check, the MIR after ISel at -O2 in both pipelines (4
  functions), +eis at -O2 in both pipelines): vla_call (the evidence
  shape), vla_two (two allocas), vla_ptr / vla_load (the VLA pointer / a
  value loaded from the VLA as a libcall argument), vla_size (the size is
  a libcall / MUL), vla_loop, vla_ss, vla_ss_loop (the difference of two
  stacksave = 0), vla_real (a real call first in a block), two_libcalls
  (no VLA). The VLA counts are «n | 1» / «h | 2» / a product of odd
  numbers (a store into a zero-size VLA is UB -- lesson 234). litfail:
  25 cases ALL OK; the unbroken test on the E3.9 tools is RED in every
  prefix. CHANGED `select-call.ll` (+8/-2): sel_vla at -O0 -- the copy of
  SP for stacksave is now taken after the frame of the size libcall (the
  saved value is the same; -O2 byte-identical); the updated CHECK lines
  are red on the E3.9 tools. mul-eis.ll mul_vla and mul-pair.ll pair_vla
  changed under the DEFAULT CPU only (their RUN lines carry +eis).
- **The numbers.** The 9 paths 1158 = 1102 PASS + 55 Unsupported + 1
  XFAIL, 0 failures; the PASS names 1101 -> 1102 (exactly vla-call.ll);
  the extended run 5652 unchanged; the asm of the old tests vs the E3.9
  replay: 152 variants = 146 identical + 6 changed (mul_vla x2, pair_vla
  x2, sel_vla x2 -- the three VLA functions of the suite); the sweep
  240/240 runs, 80/80 round-trips; the hazards 240/0; the call-sequence
  scan 0/0; the simulator 244 528 cases, 0 mismatches (the control build
  and the user's Debug build x {the default CPU, +eis}); the user's Debug
  build: 17 steps (+2 after a comment-only fix), 0 warnings; the stand:
  PHASE1 516/516 RUN lines (45 tests), PHASE2 156 variants = 148
  byte-identical + the same known 8 as at E3.9.
- **The residual.** The N-class (a frame of one libcall opened inside
  another one's before its own copy of SP) is possible in the DAG in
  principle; not reproduced (7 shapes, 27 sequences; adjacent frames are
  usually merged by PEI) -- it is guarded by the N rule of the scan only.


---

### 3.23 Results of E3.10 -- the shifts and the rotations i16 by a constant

- **What is built.** The whole table of `PDP11.md` sec. 8.1 for the
  constant amounts; ONE target node per operation
  (`PDP11ISD::SHLI/SRAI/SRLI/ROTLI/ROTRI`) selected by patterns into ONE
  pseudo, so that the expansions leave no copies or spills inside any
  sequence:
  - SHL16/SRA16/SRL16 -- expanded IN PLACE after regalloc
    (`expandPostRAPseudo`, like the E3.9 DIVMOD): only there the N-chain
    "tst src; sxt dst" (sra #15 -- the sign extension i16 -> i32) is
    unbreakable; at dst != src the expansion itself emits "mov dst,src";
  - ROTL16/ROTR16 -- a custom inserter (the right rotation needs a temp
    copy: ROR is a 17-bit shift through C, so before every step C = the
    current bit 0, produced by a ROR of the copy; at +eis the amounts
    4..15 are "mov R,Rodd; ashc #n,Rodd", except rotr 15 = rotl 1 (2
    words against 3)); the C-chains survive the TwoAddressInstructionPass
    copies (MOV does not touch C).
  - The table (the reference and the self-test: `e310\e310-seq.py`,
    105 sequences on naked functions -- 210 945 cases before the
    compiler change, 421 890 after, at -O0 and -O2; it caught three
    errors of the first table BEFORE any compiler change): n 1..3 --
    repetitions (asl/asr, srl -- clc;ror x n); n 8 -- swab + the tail
    (clrb / movb R,R / bic #177400); n 9..11 -- the same + (n-8)
    repetitions, but WITH EIS one "ash #+-n" (srl -- + a bic of the top
    n bits AFTER the arithmetic shift); n 15 -- ror;ror;bic #77777 /
    tst;sxt / rol;rol;bic #177776; the loop class (4..7, 12..14 without
    EIS) and the variable amounts stay libcalls until E3.11; the
    rotations of the loop class -- the generic decomposition
    or(shl,srl), stable against the combiner (after legalization its
    hasOperation is legal-only).
- **The actions.** {SHL,SRA,SRL} i16 Custom (since E3.1) + NEW
  {ROTL,ROTR} i16 Custom (their Legal-by-default with no pattern was the
  crash of sec. 4.5); the amount of a rotation is taken mod 16; the
  immediate operand of the pseudo is a PLAIN constant (lesson 239). The
  code: 9 source files by `e310-apply.py` (+655/-71).
- **The deviations from the sketch (sec. 4.3).** (D2) The mechanism:
  the pseudos + the post-RA/custom-inserter expansion instead of "forms
  with patterns"; (D3) the table followed literally where a shorter code
  exists (ash #15 against the 3-word special case; rotl 9 = swab + 1
  step = ashc); (D6) the VLA tests: the count of every test VLA became
  "(n udiv 3)|1" -- the size of the alloca is a libcall on every CPU
  again ("n << 1" became asl); mul_vla/pair_vla/sel_vla edited,
  vla-call.ll regenerated (e39b-mktest.py).
- **The tests.** NEW: shift-const-noeis.ll (61 functions: the whole
  table + the live variants + the folds "x * 2^k"/"x u/ 2^k" +
  sext_pressure -- the N-chain under pressure), shift-const-eis.ll (46:
  ash + the masks + the vm1g equivalence by diff), rotate.ll (48:
  rotl/rotr 1..15, the idioms, the two-operand funnel shifts, the
  variable amounts, a rotation in a loop; rot_loop rotates a value
  COMPUTED IN THE BLOCK -- lesson 246); the RUN lines: the template +
  EIS/EIS0 + OBJ (rotate: both CPUs) + MIR after ISel (the pseudos
  SHL16/SRA16/SRL16 are pinned before the expansion). The OLD tests:
  33 functions whose code changes (each had a shift libcall before; the
  rehearsal: `e310-after.py`, the AFTER stand vs the BEFORE stand, every
  change examined -- it also exposed that the preparation's "may change"
  list of 52 lacked i8.ll lshr8c and libcalls.ll srl16, lesson 241; the
  regenerated blocks by `e310-updold.py` from the real dumps); the MIR-pinned Bcc opcodes of seven old tests renumbered +7
  (110 pins, `e310-renum.py`); libcalls.ll fargs pins the ABSENCE of
  __ashrhi3 (lesson 250).
- **The numbers.** The regression 1161 = 1105 + 55 + 1 (the names +3);
  the extended run 5652 unchanged; the simulator on the three new tests:
  310 060 cases (122 870 + 92 518 + 94 672) in each of the four
  configurations, 0 mismatches; litfail: 24 cases, every deliberate
  fragment fails by its own directive and the tests are red on the E3.9b
  tools; the sweep 258/86/0; the hazards 0 (the E3.10 edition of the
  scanner); the call-sequence scan 0; the user's Debug build: PHASE1
  563/563, PHASE2 154 of 160 + the known 6 (call x2, mul-eis x2,
  mul-noeis x2 at -O2; the two VLA diffs of E3.9b are gone with the D6
  count) -- the three new tests are byte-identical between the builds.
- **The residual (recorded, not implemented).** With EIS "ash #15" is 2
  words against the 3-word special sequence of shl/sra 15; the variable
  amounts and the loop class 4..7/12..14 -- E3.11 (SOB loops); the
  i32/i64 shifts -- E3.12 (DONE -- sec. 3.25); the mulh chains
  (MULHS/MULHU stay Expand) -- the revisit moved to E4.

### 3.24 Results of E3.11 -- the SOB loops: the shifts and the rotations i16 by a variable amount and by the constants of the loop class

- **What is built.** The column "variable n" and the loop class of the
  table of `PDP11.md` sec. 8.1: ONE target node per operation
  (`PDP11ISD::SHLV/SRAV/SRLV/ROTLV/ROTRV`; the amount is a register or a
  constant) selected into the pseudos SHL16L/SRA16L/SRL16L (a constant of
  the loop class, 4..7 and 12..14 -- no zero check), SHL16V/SRA16V/
  SRL16V and ROTL16V/ROTR16V (a variable amount), all with a custom
  inserter -- `emitShiftLoop` (`PDP11ISelLowering.cpp`); the constant
  loop class of the ROTATIONS goes through the E3.10 ROTL16/ROTR16 into
  the same inserter.
  - The loop without EIS: the counter "mov #n,Rc" (a constant) or the
    amount itself (a variable: a copy only if the amount lives on; the
    rotations take it mod 16 by "bic #177760,Rc" -- a bounded loop); the
    zero check is the fused pseudo-terminator BRCC_r "tst Rc; beq exit"
    (the E2.5 rule: a copy between a separate TST and BEQ would change
    Z); the loop body = ONE step of the E3.10 table (asl / asr / clc;ror
    / asl;adc / clc;ror t;ror x with the temp copy t -- NOT the spec's
    "BCC 3f; BIS" form: a branch inside the body would split the block
    and the pair ROR -> BCC is the E2.5 hazard class); the loop-carried
    value x, the copy t and the counter c are PHIs at the top of the
    body (the function is in SSA: a vreg with two defs is rejected by the
    verifier); the back edge is "dec Rc; tst Rc; bne L" (DEC_r + the
    pseudo-terminator BRCC_r), the result -- replaceRegWith(dst, x2) for
    a constant (the body runs at least once) or a two-incoming PHI in
    the exit block for a variable amount; the new blocks get the call
    frame size of the insertion point (the rule of the fix of defect
    (b)).
  - **THE DESIGN CORRECTION (the preparation's D2/D6 assumed SOB_cg from
    the inserter -- found by reading the generic code BEFORE the first
    edit):** a terminator that DEFINES a loop-carried value cannot be
    looped back through the generic passes: PHIElimination inserts the
    PHI copy BEFORE the first terminator of the predecessor
    (`findPHICopyInsertPoint` = `getFirstTerminator`, PHIEliminationUtils
    .cpp:52) -- for "c = PHI [cnt, head], [c2, loop]; c2 = SOB_cg c" the
    copy lands before the SOB, a use before its def; `isUnspillable
    Terminator` (ARM t2LoopEndDec) only renames the def, and the fast
    allocator then stores a def AFTER the defining instruction
    (RegAllocFast.cpp:1124) -- for a branch that is the fallthrough
    path only, the slot is never updated on the back edge: an infinite
    loop. ARM forms such loops only at -O1+ (ARMTargetMachine.cpp:422).
    The "dec; bne" pair alone is no better: the PHI copies land between
    DEC and BNE and MOV sets N/Z (the E3.5 class; the preparation's MIR
    experiment used DEC + BNE and was correct at -O0 only because the
    counter's copy happened to be the last one). Hence: the back edge is
    "dec; tst; bne" at every level -- the tst inside BRCC_r restores the
    flags after any copies -- and the SOB command is formed after
    regalloc.
  - **The pass PDP11FormSOB** (NEW `PDP11FormSOB.cpp`; "pdp11-form-sob";
    legacy `createPDP11FormSOBPass`, new PM `PDP11FormSOBPass`;
    addPreEmitPass BEFORE BranchRelaxation in both pipelines): in every
    block the pair "dec Rc; tst Rc; bne L" (DEC_r + BRCC_r BNE_cg) whose
    target L is the block ITSELF -> "sob Rc,L" (the pseudo SOB_cg -> the
    canonical SOB in `PDP11MCInstLower`), when (1) Rc is touched in the
    block by nothing but the dec and the branch (no copies/reloads of the
    counter -- on -O0 there are some, and the fusion is forbidden: a
    reload at the top of the iteration would give the initial value
    again), (2) nothing between the dec and the branch reads PSW (the
    branch's own tst is its compare; SOB sets no flags), (3) the body
    without the dec and the branch is <= 62 words (the SOB range: 0..63
    words back from PC+2 = the offset from the START of the command >=
    -124 bytes; computed like BranchRelaxation does); an explicit BR_cg
    of the exit after the pair (the exit is not the layout successor)
    is accepted and stays after the sob. Otherwise the pair stays -- the
    sec. 12 form (on -O0 always: the fast allocator's copies). SOB_cg is
    produced ONLY here and only in range; `isBranchOffsetInRange(SOB_cg)`
    is exact and `reverseBranchCondition` is "irreversible" -- the
    generic BranchRelaxation cannot repair it (its trampoline for an
    irreversible branch goes FORWARD, BranchRelaxation.cpp:535-573; with
    an inexact "always true" it would not converge), so the pass runs
    before it and BranchRelaxation only ever sees in-range SOBs.
  - With +eis (no loop, no mask): shl "ash Rc,R"; sra "neg Rc; ash
    Rc,R"; srl -- the pair (0:x) "clr Reven; mov Rodd,x; neg Rc; ashc
    Rc,Reven", the result is the low word (REG_SEQUENCE + ASHC_PAIR_rr +
    a COPY of sub_lo); the rotations "mov Rodd,x; [neg Rc;] ashc Rc,Rodd;
    mov Rodd,dst" -- the count is the low 6 bits signed and for an odd
    register every step is a 16-bit rotate, so the result depends on n
    mod 16 whatever the sign (self-tested with the amounts 16..65535).
  - The option `-pdp11-shift-loops` (`cl::opt`, default true; llc of
    LLVM 23 takes the hidden options DIRECTLY -- there is no -mllvm):
    false -- the variable shifts are libcalls again (the E3.1 names),
    the constants of the loop class -- libcalls, the rotations -- the
    generic decomposition "or (shl x, n), (srl x, 16-n)" WITH THE MASKS
    "and 15" (the EIS forms stay). minsize: `PDP11Subtarget::
    preferShiftLibcallForSize(LoopWords, LibcallWords)` = "the libcall is
    shorter" (the estimates: the libcall 7 words for a constant amount /
    6 for a register, the loop = init + zero check + body + sob by
    `shiftLoopWords`) -- implemented per the spec, but under the current
    ABI (the second libcall argument goes through the stack) the libcall
    is NEVER shorter: the loops stay under minsize; recorded, the user
    may veto (the alternative "minsize -> the libcall for the variable
    amounts" is a larger code).
  - **THE E3.10 MISCOMPILE (found at the preparation by running the
    SPEC of the new tests on the E3.10 tools with the widened amount
    pool; pre-existing since E3.10):** llvm.fshl/fshr.i16(x, x, n) with
    n >= 16 gave 0 instead of the rotation (rotl(1, 17) -> 0, expected
    2): LangRef -- the shift amount of a funnel shift is modulo the
    element size, DAGCombiner folds "fshl x, x, n -> rotl x, n" and
    "rot x, c -> rot x, c % 16" without a mask, and the E3.10
    `expandRotate` built "or (shl x, n), (srl x, 16-n)" UNMASKED -- both
    shifts are poison for n >= 16 (the libcalls return 0); the amounts
    0..15 were right (n = 16 right by accident), 1413..1907 of ~2026
    cases wrong for 16..65535. Before E3.10 the same code crashed
    ("Cannot select: i16 = rotl"). FIXED by E3.11: the variable rotation
    is the loop (mod 16 by the bic) or the EIS form; in the no-loop mode
    the decomposition masks both amounts (for n = 0 "x | x" = x needs no
    select). The i8/i32/i64 rotations and the two-operand funnel shifts
    are not affected (the generic expandFunnelShift masks).
- **The actions.** The TD: 12 new opcodes (ASH_rr/ASHC_rr/ASHC_PAIR_rr,
  the five SDNodes, the eight pseudos, SOB_cg); every Bcc_cg opcode
  shifted +3 (BNE_cg 398 -> 401, BEQ_cg 370 -> 373, ...). The code: 14
  source files by `e311-apply.py` (+687/-105) + the new
  `PDP11FormSOB.cpp` (197 lines): `PDP11InstrInfo` -- SOB_cg as a
  CodeGen branch (analyzeBranch: Cond = {SOB_cg, counter}, the target is
  operand 2; insertBranch; reverseBranchCondition "irreversible";
  isBranchOffsetInRange exact [-124, +2] for SOB and SOB_cg; the sizes
  of the EIS forms and SOB_cg); `PDP11MCInstLower` -- SOB_cg -> the
  canonical SOB, ASH_rr/ASHC_rr join the ASH_ri/ASHC_ri case, the pair
  ASHC joins the MUL_PAIR/DIV group; the canonical SOB in
  `PDP11InstrInfo.td` got `PDP11MCRel<"SOB", 1>` and lost the erroneous
  "Defs = [PSW]" (a leftover of E1); `PDP11Subtarget` -- the libcall
  word estimates + the cost function; `emitRotate` sends the loop class
  (4..7, 12 without EIS) to the loop; the loop class in
  `emitShiftSeq` is `llvm_unreachable` now.
- **The deviations from the sketch (sec. 4.3).** (D1) "dec; tst; bne" +
  the post-RA pass instead of SOB_cg from the inserter (THE DESIGN
  CORRECTION above); (D2) the right rotation in the loop via the temp
  copy t (the E3.10 step), not the spec's "BCC 3f; BIS #100000,R"; (D3)
  the zero check is the fused BRCC_r (the spec's "MOV sets Z, no separate
  TST" would be the E2.5 hazard as soon as a copy lands in between);
  (D4) the rotations take the amount mod 16 (a bounded loop), the shifts
  do not (n >= 16 is poison); (D5) the loops at -O0 too (the unfused
  form -- bloated by the copies and spills of the fast allocator, 16
  instructions for shl #4, correct); (D6) minsize never picks the
  libcall under this ABI (the cost function exists, the test
  shift-minsize-libcall.ll pins the loops; the libcall path through the
  option); (D7) the test names: shift-var.ll (the spec's
  shift-sob-var.ll), the pass test shift-sob-form.mir (the preparation
  planned shift-sob-relax.mir for a relaxation pass).
- **The tests.** NEW: shift-sob-loop.ll (29 functions: shl/sra/srl x
  {4,5,6,7,12,13,14}, the live variants, a store, a call sequence, a
  loop inside an IR loop, pressure, i8; CHECK/OPT -- the exact -O0/-O2
  bodies, OBJ (the <fn+off> annotation pins the target of every sob),
  the double syntax check, EIS/EIS0/OBJE, MIR in the CFG form), shift-var
  .ll (14: the variable shifts, the amount/source live after, two shifts
  with one amount, a store, call sequences, inside an IR loop, pressure,
  i8; + EIS forms, MIR/MIRE), shift-minsize-libcall.ll (9 minsize
  functions: CHECK/OPT -- the loops, NOLOOP/NOLOOPE -- the option: the
  libcalls and the masked decomposition, EIS), shift-sob-form.mir (the
  pass on post-RA MIR: 62 words fused / 63 not; the dec before the body
  fused; the exit BR_cg; the refusals -- another register, the counter
  read between dec and the branch, two defs of the counter, a flag
  reader, a non-self target, BEQ, no dec). REGENERATED: rotate.ll (48;
  the loop class and the variable amounts are loops now, the amounts
  >= 16 in the simulator SPEC), shift-const-noeis.ll / shift-const-eis.ll
  (the libcall amounts and the variable amounts). The OLD tests: 65
  functions whose code changes (each had a shift libcall before; the
  rehearsal `e311-after.py`: 312 changed triples = exactly the BEFORE
  list) -- libcalls.ll shl16/sra16/srl16 BY HAND (CHECK/OPT pin the loop
  -- "dec R", "tst R", "bne .LBB" at -O0, "sob R{{[0-5]}}, .LBB" at -O2;
  FOUR new RUN lines with -pdp11-shift-loops=false, the prefixes
  NLOOPOPT/NOLOOP pin the three libcall names -- the purpose of the test
  survives through the option), i8.ll lshr8c and cpu-vm1g-mul.ll
  vm1g_shl (e311-updold.py), pointers.ll += gepvar (the E3.10 "asl; add"
  -- a positive scenario; the simulator SPEC "16,16"); the MIR pins of
  seven old tests +3 (114 pins, e311-renum.py).
- **The numbers.** The regression 1165 = 1109 + 55 + 1 (the names +4);
  the extended run 5652 unchanged; the simulator: 1 946 480 cases (10
  tests x -O0/-O2 x default/+eis: shift-sob-loop 58 490 x4, shift-var
  28 802 x4, shift-minsize-libcall 18 282 x4, rotate 94 732 x4,
  shift-const-noeis 122 934 x4, shift-const-eis 92 550 x4, pointers 2 036
  x4, i8 62 695 x2, cpu-vm1g-mul 10 167 x2) + the no-loop mode 28 464 --
  0 mismatches (the 20 the tool counts are artifacts identical on the
  E3.10 tools: sum8 of i8.ll with n = 9 -- the widened "n" pool overruns
  the 8-byte block; the +eis runs of the division files -- the first
  pool value 0 is a division by zero); THE F9 CHECK: the E3.10 miscompile
  reproduced on the preserved E3.10 tools (rotl_v/rotr_v with the
  amounts 16,17,18,32: 1413 + 1430 mismatches of 2026) and gone on the
  new ones (0 at -O0/-O2 x default/+eis); the self-test of the sequences
  (48: 74 534 + 22 300 cases x -O0/-O2) 0 on the new tools; litfail: 35
  cases, every deliberate fragment fails by its own directive; on the
  E3.10 tools every selected RUN line is red (39 prefix checks; the
  EIS/EIS0/OBJE of shift-sob-loop.ll are green there by design -- they
  pin the E3.10 forms); the sweep 276/92/0; the hazards 276/0/0 (the
  E3.11 scanner, the rules (1)..(7b); the negative controls 30 + 30);
  the call-sequence scan 0/0 (552 llc runs, 9768 functions); the
  user's Debug build: PHASE1 634/634, PHASE2 174 of 180 + the known 6
  (call x2, mul-eis x2, mul-noeis x2 at -O2); the direct compiles of the
  changed tests 156 of 160 identical -- the 4 others are the ORDER of
  two independent moves at -O0 +eis (libcalls.ll sdivrem16, the E3.9
  pair copies; no RUN line covers it, PHASE1 is green).
- **The residual (recorded, not implemented).** On -O0 the loop stays
  "dec; tst; bne" with the allocator's copies (16 instructions for shl
  #4 -- the fast allocator without the coalescer; a SOB needs the
  counter in one register); a rotation by a variable amount without EIS
  costs two registers (the copy t) plus the counter; the shifts i32/i64
  -- DONE by E3.12 (sec. 3.25: the loop bodies of 2..4 words, the same
  pass forms their SOB);
  the general HardwareLoops-like formation of SOB for ordinary counted
  loops -- E9 (sec. 12); the minsize decision (D6) is the user's to
  revisit.

---

### 3.25 Results of E3.12 -- the shifts i32/i64: the chains, the SOB loops with a multiword body, the EIS pair form with a constant

- **What is built.** `PDP11.md` sec. 8.2 with the customer's clause of the
  session ("the loop at n >= 4 is an optional requirement -- where possible
  do it more efficiently"): the amount n = 16q + r; the word moves for q
  are the DAG's -- zeros (shl/srl) or ONE "tst; sxt" of the original top
  word for all q sign words (sra); no move instructions. The shift of the
  remaining M = N - q words by r: M = 1 -- the i16 table (`LowerShift` on
  the single word, with the rules of sec. 8.1); M = 2 / 4 -- ONE target
  node per width (`PDP11ISD::SHL32/SRA32/SRL32` with 2 results,
  `SHL64/SRA64/SRL64` with 4; the amount is a plain i16 constant r or a
  register) -> the pseudos SHL32/...32V, SHL64/...64V, all with the custom
  inserter `emitWideShift`; M = 3 (i64, q = 1) -- the 64 node with ONE
  DEAD WORD (shl uses the results 0..2, sra/srl 1..3; the dead word's
  input is a copy of its neighbour and is never read) -- no 48-word
  pseudos. The node is chosen by M, not by the width: i64 with q = 2 uses
  the 32 node (the sketch's bug, found by the first probe).
  - **The threshold chain/loop BY SIZE** (`wideShiftChainMax(Opc, M)` in
    `PDP11ISelLowering.cpp`): the chain takes r x (M + srl) words (a link is
    a word, "clc" a word per step of srl), the loop --
    `wideShiftLoopWords` (the init 2 words for a constant + the body +
    sob 1) + `PDP11Subtarget::ShiftLoopSaveWords` = 2 (the counter's CSR:
    in a typical function the result words occupy the caller-saved
    R0..R3 and the counter gets a CSR); a tie -> the chain (no loop, no
    PHIs, faster). The result: i32 shl/sra r <= 3, srl r <= 2; i64 r <= 2
    -- the same at any CPU (the knob is `ShiftLoopSaveWords`: 0 -> r <= 2
    everywhere). The letter of sec. 8.2 ("n < 4 -- repetitions") holds
    for shl/sra i32 by the numbers; the plan's literal ShiftChainMax = 3
    for every width is gone (the user's clause).
  - **The forms** (`emitWideShift`, a separate function before
    `emitShiftLoop` -- the E3.11 code and its MIR tests are untouched):
    the chain x r on fresh vregs -- shl "asl a0; rol a1; [rol a2; rol
    a3]", sra "asr a(N-1); ror ...; ror a0", srl "clc; ror a(N-1); ...;
    ror a0" (the copies of the two-address forms are inserted by
    TwoAddressInstructionPass; MOV does not touch C); the loop = the E3.11
    structure (a PHI on every carried word of the window and on the
    counter, the body = one step of the chain, "dec Rc; tst Rc; bne L" ->
    sob by PDP11FormSOB; a variable amount -- the fused BRCC_r "tst; beq"
    and the exit PHIs); at +eis for i32 (M = 2) everything the chain does
    not take is "ashc" over the pair (hi:lo) = (even:odd) = (sub_hi:
    sub_lo): the constant -- "ashc #r,Reven" (shl), "ashc #-r,Reven"
    (sra), "ashc #-r,Reven; bic #<the top r bits>,Reven" (srl: the
    arithmetic shift fills the top r bits of the high word with the sign
    -- cleared after; the LOW word is pure data for r < 16); the register
    -- "ashc Rc,Reven" / "neg Rc; ashc Rc,Reven" (shl/sra); built as
    REG_SEQUENCE + ASHC_PAIR_ri (NEW, "ashc #amt,Reven", 4 bytes) /
    ASHC_PAIR_rr (E3.11) + COPY:sub_lo / :sub_hi (lesson 256).
  - **THE VARIABLE srl AT +eis IS THE LOOP** (a deviation from the
    preparation's D5): the two-pair draft (hi:lo) -> lo', (0:hi) -> hi'
    is WRONG for n > 16 -- ASHC fills with the SIGN BIT of the pair, so
    the top n-16 bits of lo' come out as copies of bit 15 of hi instead
    of zeros (x = 0xFFFFFFFF, n = 18: lo' = 0xFFFF instead of 0x3FFF); a
    correct form needs a branch on n > 16, and even the draft cost 30
    words under register pressure (5 CSR pushes + spills) against the
    loop's 15..18. The constant form is exact (r < 16).
  - **The EIS estimate corrected** (a deviation from the preparation's
    D5 "ashc from r = 3"): the F3 numbers counted the loop's counter CSR
    but not the pair's (R2:R3 are CSRs in an i32-returning function: +2
    words push/pop). Measured at -O2 in the test shape (words / executed
    instructions): shl/sra r = 3 -- the chain 10 / 8 against "ashc" 12 /
    9 -> the chain; r = 4 -- the loop 11 / (6 + 2r) against "ashc" 12 /
    9 -> ashc (the speed for +1 word); srl r = 3 -- the loop 12 / 16
    against 14 / 10 -> ashc; the variable shl/sra -- the loop 14..15
    against 12..14 -> ashc. Hence ONE chain threshold for any CPU and
    "ashc" for the rest; `ShiftAshcMin` does not exist.
  - The multiples of 16 stay the early `return` of ReplaceNodeResults
    (the generic word moves: ExpandShiftByConstant -- the way
    SelectionDAG extracts the words, EXTRACT_ELEMENT -> srl + trunc; a
    libcall would turn a free move into a call). The amount >= the width
    is clamped to width-1 (poison; DAGCombiner folds it earlier anyway).
    The no-loop mode (`-pdp11-shift-loops=false`): the loop class is ONE
    libcall `__ashlsi3/__ashrsi3/__lshrsi3` / `__ashldi3/__ashrdi3/
    __lshrdi3` again (the E3.1 names; the chains, the EIS forms and M = 1
    stay -- the option disables the loops only); minsize --
    `preferShiftLibcallForSize(wideShiftLoopWords, ShiftLibcallWords
    {32,64}{Const,Reg})`: the libcall (12/16, 16/22 words) is never
    shorter than the loop (5..8 + 2) -- the loops stay (as E3.11).
- **The actions.** The TD (`PDP11InstrCodeGen.td`, +130/-3): the block
  after the E3.11 let-group -- 6 SDNodes (SDT_PDP11ShiftW2/W4), the
  classes PDP11ShiftW2Imm/W2Reg/W4Imm/W4Reg, 12 pseudos with
  `usesCustomInserter` + `Defs = [PSW]`, the form ASHC_PAIR_ri
  (`Predicates = [HasEIS]`, tied, `PDP11MCRel<"ASHC">`); the private
  TableGen check of the preparation: ASHC_PAIR_ri = 357, SHL32 = 526 ...
  SRL64V = 543, every Bcc_cg +1. The code by `e312-apply.py` (8 files,
  +707/-64): `PDP11ISelLowering.cpp` (+515/-48, CRLF) -- the helpers
  `wideShiftLoopWords` / `wideShiftChainMax` / `shiftLibcallWords` /
  `useWideShiftLoop`, `packWordList` (+ `packWideWords` delegating to
  it), the SHL/SRA/SRL case of ReplaceNodeResults rewritten, the new
  static `emitWideShift` + the 12 cases of
  `EmitInstrWithCustomInserter`; `PDP11Subtarget.h` --
  `ShiftLoopSaveWords = 2` + the libcall word estimates
  `ShiftLibcallWords{32,64}{Const,Reg}` = 12/16/16/22; `PDP11InstrInfo
  .cpp` -- the size of ASHC_PAIR_ri (4 bytes); `PDP11MCInstLower.cpp` --
  ASHC_PAIR_ri joins the MUL_PAIR/DIV/ASHC_PAIR_rr group (the even
  register of the pair + the GenOp of the count, SrcIsImm for the
  immediate form); the comments of `PDP11ISelLowering.h`,
  `PDP11ISelDAGToDAG.cpp`, `PDP11RegisterInfo.td`.
- **The deviations from the sketch (sec. 4.3).** (D1) the chain/loop
  threshold by size, one for any CPU (the user's clause; above); (D2) the
  variable srl at +eis is the loop, not a pair form; (D3) "ashc" from the
  chain's threshold (r >= 4 shl/sra, r >= 3 srl), not from r = 3; (D4)
  i64 has no EIS form (the spec's "ASHC over the pair" is i32-only: for
  3-4 words two overlapping pairs lose the carries between them); (D5)
  M = 3 is the 64 node with one dead word (no 48-word pseudos); (D6) the
  loops at -O0 too (the unfused form with the allocator's copies); (D7)
  minsize never picks the libcall under this ABI.
- **The tests.** NEW: shift32-sob.ll (42 functions: shl/sra/srl x
  {1,2,3,4,8,15,16,17,18,31}, the variable x3 with the amount/x live
  after, a store, a call sequence, a shift inside an IR loop, register
  pressure, a dead result word; CHECK/OPT -- the exact -O0/-O2 bodies,
  OBJ with the <fn+off> annotation, the double syntax check,
  EIS/EIS0/OBJE (+eis), MIR/MIRE in the CFG form; RUN 24) and
  shift64-sob.ll (51: the constants {1,2,3,4,16,17,18,31,32,33,47,48,
  49,63}, the variable x3, a store, a call, srl inside an IR loop,
  pressure, two dead-result cases; RUN 24) -- both from ONE table
  (`e312-table.py`: the IR by `e312-mkstage.py`, the simulator SPEC by
  `e312-sim.py`, the checks from the real dumps by `e312-mktest.py
  --tree`); the SECTIONS of i32.ll (12 functions: shl_c1/c2, sra_c1,
  srl_c1, shl/sra/srl_c16, shl_c17, sext64, zext64, trunc64, bswap32) and
  i64.ll (11: shl/sra/srl_c1, shl_c16, sra_c32, srl_c48, shl_c33,
  sext32_64, zext32_64, trunc64_32, bswap64) appended by
  `e312-mksection.py` (the files' own RUN lines: CHECK/OPT/OBJ/MIR/EXP)
  + a `"ШАГ E3.12"` paragraph in their headers. The OLD tests: 12
  functions whose code changes, each had an i32/i64 shift libcall before
  (the rehearsal `e312-after.py`: 84 changed triples = exactly the
  BEFORE list, 4 files) -- libcalls.ll shl32/sra32/srl32/shl64/sra64/
  srl64 BY HAND (CHECK/OPT pin the loop -- "dec R", "tst R", "bne
  .LBB" at -O0, the exact body + "sob R{{[0-5]}}, .LBB" at -O2; the six
  libcall names pinned by the no-loop RUN lines NLOOPOPT/NOLOOP -- the
  purpose of the test survives through the option; the OBJ <shl64> entry
  removed), sext-zext.ll sx8_64/sx16_64, shift-const-noeis.ll sext_64,
  mul-pair.ll pair_pow2 (`e312-updold.py`; the "sext i16 -> i64" of the
  generic code is "ashr (sext x), 31" -> M = 1 -> "tst; sxt" of the high
  word); the MIR pins of 11 old tests + the MIR INPUT of
  shift-sob-form.mir +1 (267 pins, `e312-renum.py`).
- **The numbers.** The regression 1167 = 1111 + 55 + 1 (the names +2);
  the extended run 5652 unchanged; the simulator: the stage sources
  933 904 cases (shift32 84 528 x4, shift64 102 770 x4, the sections
  24 076 + 22 102 x4) + the tree tests 1 967 096 (the same two,
  i32.ll, i64.ll, libcalls 12 270, sext-zext 70 295, shift-const-noeis
  122 902, mul-pair 52 831 -- each x -O0/-O2 x default/+eis) + the
  self-test of the 65 sequences (102 648 + 28 144, x -O0/-O2) + the
  user's Debug build 982 984 (5 files x 4) = 4 145 568, 0 mismatches;
  litfail: 42 cases, every deliberate fragment fails by its own
  directive; on the E3.11 tools every selected RUN line is red (36
  prefix checks of 8 files); the sweep 288/96/0; the hazards 288/0/0
  (the E3.12 scanner: the rules (1)..(7b), the rule (6) extended with
  "rol" after "asl" and "ror" after "asr"; the negative controls
  30 + 30 + 30); the call-sequence scan 0/0 (576 llc runs, 11160
  functions, 1728 sequences); the asm of the old tests against the E3.11
  replay stand: 180 variants = 156 identical + 24 changed (the 4 old
  tests + i32.ll/i64.ll with the new sections, x 4), 44 changed
  functions = the BEFORE list (10 functions x 4 variants) + pair_w64
  (4; a neighbour's renumbered label), 92 new functions (the sections
  x 4); the user's Debug build: PHASE1 682/682 (53 .ll tests), PHASE2
  182 of 188 + the known 6 (call x2, mul-eis x2, mul-noeis x2 at -O2);
  the direct compiles of the new/changed tests 124 of 128 identical --
  the 4 others are the ORDER of two independent moves at -O0 +eis
  (libcalls.ll sdivrem16, the E3.9 pair copies; no RUN line covers it,
  PHASE1 is green -- the class of lesson 268). RUN lines of
  CodeGen/PDP11: 682 (634 at HEAD -- the "635" of the E3.11 record was
  a miscount, recounted by git show) + 48.
- **The residual (recorded, not implemented).** The i16 loop class of
  sec. 8.1 (4..7, 12..14 -> the SOB loop; E3.11) is kept as committed:
  measured now, "shl #4" i16 costs 9 words in a leaf function (the CSR
  push/pop of the counter) against 4 words of a chain -- by the clause
  of E3.12 the chain would win through n = 6 for shl/sra and n = 5 for
  srl; a candidate for a small follow-up step (the table of sec. 8.1 is
  `"СОГЛАСОВАНО"` -- the user's decision). On -O0 the multiword loop
  carries the allocator's copies between the links (correct, the
  unfused "dec; tst; bne"); the variable srl i32 at +eis has no compact
  EIS form (a branch on n > 16 would be needed -- the loop is used); the
  i64 shifts have no EIS form (the spec has none: two overlapping pairs
  lose the carries); the rotations i32/i64 and the two-operand funnel
  shifts stay generic (at -O2 the combiner turns rotl64(x, 3) into
  per-word i16 rotations = the E3.10 forms; the variable rotl32 = two
  i32 shifts + or -> two loops / two "ashc") -- a candidate E4; the
  general HardwareLoops-like formation of SOB for ordinary counted
  loops -- E9 (sec. 12).

### 3.26 Results of E3.13 -- the indirect jumps: indirectbr and the jump table (the table form of the spec, the diamond fall-through fix)

- **What is built.** `PDP11.md` sec. 7.4/12: a `switch` with a dense
  cluster (the LLVM defaults: >= 4 cases, density 10 % -- no target
  override; 3 cases and sparse sets stay the chain of CMP/Bcc, as
  `switch.ll` pins) is a TABLE of block addresses (`.rodata`, words,
  printed by the common `AsmPrinter::emitJumpTableInfo` after `.size`; the
  label `.LJTI<fn>_<i>`, built identically by `MachineFunction::getJTISymbol`
  and `PDP11MCInstLower::GetJumpTableSymbol`) and the jump through it in the
  spec's form: «cmp #(N-1), Rx; bcs default; asl Rt,Rx; jmp @.LJTI<fn>_<i>
  (Rt)» -- the range check is the usual fused BRCC_ir (CMP computes src -
  dst on the PDP-11, so `bcs` = "x > N-1"; no check when the default is
  unreachable; the base b != 0 gives «sub #b» first), the index x2 because
  the table is addressed by WORDS and mode 7 counts bytes, the displacement
  = the table symbol (the fixup 16 bits -> `R_PDP11_16`, non-PIC). The
  table address is NOT materialized into a register (3 words against 4 of
  «mov #tbl,R; add Ridx,R; jmp @R» -- that form is the PIC fallback, E7);
  the general "X(R) with a symbolic offset" of sec. 9 is not needed: the MC
  layer could do «jmp @tbl(R)» since E1 -- only the CodeGen form JMP_JT is
  new. `indirectbr`: the address of a block is `blockaddress` -> Wrapper ->
  MOV_ir «#sym» (E2.4), the jump «jmp @Rn» (mode 1; NOT mode 0 -- sec. 1.4
  item 3); at -O1+ a constant block address is folded by the DAG builder
  into a direct br (ibr_const).
  - **The forms.** `JMP_r` «jmp @Rn» (the ISD pattern `[(brind GR16Alloc:
    $dst)]` -- no target node, no Custom action: the MSP430 canon),
    `JMP_JT` «jmp @tbl(Ridx)» (no pattern; built by the inserter), the
    pseudo `BR_JT` (usesCustomInserter; the pattern of the new SDNode
    `PDP11ISD::BR_JT` = chain + idx i16 + Wrapper(TargetJumpTable) i16).
    All three: isBranch/isTerminator/isBarrier/isIndirectBranch --
    MANDATORY: `isUnconditionalBranch()` = branch && barrier &&
    !indirect, BranchRelaxation asks `getBranchDestBlock` only of
    conditional/unconditional branches, the MachineVerifier wants the flag
    on a branch without an MBB operand, BranchFolding/TailDuplicator skip
    such blocks; they are NOT in `isPDP11BranchOpcode`: analyzeBranch
    answers "unanalyzable" through `isUnpredicatedTerminator`.
  - **The index x2 by the inserter, not by the DAG (D2).** `emitJumpTable`:
    `%t = ASL_r %idx; JMP_JT %t, %jump-table.N` -- the tied two-address
    form on a FRESH vreg: TwoAddressInstructionPass puts the copy
    («mov Rt,Ridx») only when the index lives after the jump (jt_live),
    otherwise «asl Rx» on the index itself. The untied pseudo SHL16 would
    give an extra mov + a CSR push at -O2 where the source is dead (the
    preparation's probe `scale.ll`: 5 words against 3) -- a quality note
    for sec. 4.5 (a candidate E4: the untied SHL16 in general).
  - **The actions.** JumpTable i16 = Custom -> `LowerJumpTable` = Wrapper
    over TargetJumpTable (the letter of sec. 7.4 and the MSP430 canon);
    BR_JT Other = Custom -> `LowerBR_JT` -> the node PDP11ISD::BR_JT ->
    the pseudo. The Wrapper consumers for a table (the pattern
    `MOV_ir tjumptable`, the JT case of MatchWrapper/SelectAddr) are NOT
    added: unreachable while the table address is not materialized (they
    come with the PIC form, E7).
  - **Sizes / lowering.** `getInstSizeInBytes`: JMP_r 2, JMP_JT 4 (the
    displacement word); BR_JT never reaches the size queries (expanded at
    FinalizeISel). `PDP11MCInstLower`: JMP_r -> AM_IR (mode 1) with the
    ext word 0; JMP_JT -> AM_IXD (mode 7) with LowerExt of the JTI
    operand (the existing `GetJumpTableSymbol`).
- **THE DEFECT FOUND AND FIXED (the first probe: a switch i32 at -O0).**
  The range check of an i32/i64 switch at -O0 is the VALUE diamond of
  E3.5 (the setcc materialized 0/1, then BRCC_r on it); the tail of the
  header block -- the BRCC and the fall-through INTO THE TABLE BLOCK --
  moved into the merge block of the diamond, whose layout is "thisMBB ->
  chain -> Outcome -> merge -> Other" (and for the i16 SELECT_cg diamond
  "thisMBB -> copyF -> merge -> copyT"): the merge block fell into
  Other/copyT («br merge» -- a loop back, the default taken for every
  in-range value). The root: `SelectionDAGBuilder::visitJumpTableHeader`
  emits NO branch into the table block when it is the next block in the
  layout (`JT.MBB == NextBlock(SwitchBB)`) -- the header relies on an
  implicit fall-through; `visitUncondBr` does the same at -O1+ for a `br`
  to the next block. LATENT ON HEAD (reproduced with the preserved E3.12
  tools): any select/setcc VALUE in a block ending with an unconditional
  br to the next block -> the MachineVerifier "MBB has unexpected
  successors" after ISel at -O1/-O2 (BranchFolder repaired the final
  code); at -O0 the IR always carries an explicit BR, so only the table
  header was exposed -- there it was WRONG CODE. The fix (target code
  only): the static `makeFallthroughExplicit(MBB, TII, dl)` -- after the
  tail moved to the merge block, `analyzeBranch`: no branch -> BR_cg to
    the single successor; only a conditional -> BR_cg to the OTHER
    successor; skipped when the fall-through block is already the layout
    successor; called from `emitWideSelectChain` (E3.5) and the i16
    SELECT_cg diamond (E2.5). The effect: the -O0 old tests byte-identical
    (the IR tails carry an explicit BR there); at -O1+ the explicit BR
    appears at FinalizeISel instead of BranchFolder's repair -- every old
    test identical against the E3.12 replay stand; the latent shape is 2
    words SHORTER now (15 against 17: the store is not duplicated by tail
    merging). Also the duplicated doc comment of `emitWideSelectChain`
  collapsed.
- **The deviations from the sketch (sec. 4.3).** (D1) the table form of
  the spec, no materialization of the table address (the sketch's OR);
  (D2) the index x2 by the inserter through the tied ASL_r, not by
  shl/add in the DAG; (D3) brind by the ISD pattern of JMP_r, no Custom
  action (the sketch's "BRIND -> Custom" is unnecessary); (D4) JumpTable
  -> Wrapper (the letter of sec. 7.4) but WITHOUT the Wrapper consumers
  of the sketch -- unreachable under D1; (D5) the table is printed by the
  common AsmPrinter -- no PDP11AsmPrinter / getJumpTableSize (the sketch
  cited the MSP430 canon); (D6) the thresholds = the LLVM defaults (the
  sketch was silent); (D7) the general "X(R) with a symbolic offset" is
  not needed (the MC layer has it since E1); (D8) the opcode pins of the
  MIR tests do not move (BR_JT=416 before BR_cg, JMP_JT=457, JMP_r=459)
  -- no renumbering.
- **The tests.** NEW `jumptable.ll` (25 functions from ONE table
  `e313-table.py`: the IR by `e313-mkstage.py`, the simulator SPEC by
  `e313-sim.py`, the checks from the real dumps by `e313-mktest.py
  --tree`): jt3_chain (the threshold control: a chain), jt4 (the minimum
  table), jt8, jt_base10 («add #-12»), jt_hole (the default block is an
  entry), jt_unreach (no range check), jt_live (the copy before asl),
  jt_i8 / jt_i32 / jt_i64 (the index = the low word; the range check =
  the wide chain of E3.4 at -O2, the value diamond at -O0 -- the shape
  that found the defect), jt_two (.LJTI<n>_0/_1), jt_range (a case range
  [4..7] -> one block), jt_defcase, jt_sameblk (8 DISTINCT blocks with
  identical bodies -- a shared block would collapse at -O1+),
  jt_loop (inside a counted loop), jt_press (4 arguments live across),
  jt_far (48 stores between: the range check is RELAXED at -O0
  «bcc .LBB; jmp .LBB» -- BranchRelaxation with an indirect branch in the
  function), jt_minsize; indirectbr: ibr_const (folded at -O2), ibr_sel
  (a phi of two addresses), ibr_glob (through a global), ibr_state (a
  3-state threaded block), ibr_loop (a computed-goto loop); the
  regression of the diamond fix: sel_fall16 / sel_fall32 (a select/setcc
  VALUE + an unconditional br to the next block: green at -O0/-O2 with
  the verifier in every RUN). CHECK/OPT/EIS (+eis = the same form) /
  OBJ (the bytes, «jmp @0(R0)» + `R_PDP11_16 .rodata`) for all; RELOC =
  one block for the whole file (llvm-readobj: .rela.rodata -> .text +
  addend, 133 entries); MIR (-O2, the CFG form: ASL_r + JMP_JT
  %jump-table.N, the block's successors) for 12 functions; MIR0 (-O0,
  jt_i32: the explicit BR_cg after the BRCC in the merge block); EXP
  (after pdp11-expand-brcc: CMP_ir + BCS_cg, JMP_JT alive) for jt4 /
  jt_i32; the double syntax check + RELOC again on the assembled object;
  RUN 20. The block-address labels .LtmpN are CAPTURED ([[T0:.Ltmp[0-9]+]]
  -- their numbers depend on the whole file). The OLD tests: switch.ll --
  the header only; unsupported.ll -- the JT/BRIND RUN lines, CHECK lines
  and both sections removed (the header item: made at E3.13). No MIR
  renumbering.
- **The numbers.** The regression 1168 = 1112 + 55 + 1 (the names +1);
  the extended run 5652 unchanged; the simulator: the self-test (6 naked
  functions: «asl; jmp @tbl(R)» + a .word table in .rodata, a table at a
  non-zero .rodata offset, a copy of the index, jmp @Rn, a hole) 12 138
  cases x {-O0,-O2} on the E3.12 tools AND on the new ones, 0
  mismatches; the test 46 681 cases x 4 = 186 724, 0 mismatches; the
  user's Debug build 186 724, 0 mismatches; litfail: 19 cases, every
  deliberate fragment fails by its own directive; on the E3.12 tools
  every selected RUN line is red (14 prefix checks); the sweep 294/294
  runs, 98/98 round-trips; the hazards 294/294 runs, 0 (the E3.12
  scanner, no new rule; the negative controls 30 + 30 + 30); the
  call-sequence scan 0/0 (588 llc runs, 11 460 functions, 268 frames,
  1732 sequences); the asm of the old tests against the E3.12 replay
  stand: 188 of 188 variants identical; the user's Debug build: PHASE1
  700/700 RUN lines (54 .ll tests), PHASE2 186 of 192 + the known 6 (call
  x2, mul-eis x2, mul-noeis x2 at -O2; the new test byte-identical), the
  direct compiles of the new test 32 of 32 identical, the build 40 steps,
  0 warnings. RUN lines of
  CodeGen/PDP11: 701 = 700 in the 54 .ll tests + 1 in the .mir test (at
  HEAD 683 by git show -- the "682 = 681 + 1" of the E3.12 record was a
  miscount by one; + 20 - 2).
- **The residual (recorded, not implemented).** The table address is
  never materialized (the PIC form «mov #tbl,R; add Ridx,R; jmp @R» --
  E7, with the Wrapper consumers for a table); the thresholds are the
  LLVM defaults (a target override is one `setMinimumJumpTableEntries`
  away if the user wants another policy); the i32/i64 switch at -O0 goes
  through the value diamond of E3.5 (correct; the chain of E3.4 would be
  shorter -- the -O0 shape of `lowerWideBrcond` does not catch the
  range check because the builder's setcc is consumed by the i1
  promotion first -- a candidate E4); the untied SHL16 pseudo can cost
  an extra mov + a CSR where the source is dead (a candidate E4, the
  preparation's probe `scale.ll`); jump tables for `minsize`/`optsize`
  follow the LLVM defaults (the density is not raised -- a question for
  the user); bit-test lowering of sparse switches (BTST) -- E4 (sec. 9).

---

## 4. E3 STAGE PLAN

---

## 4. E3 STAGE PLAN - types i1/i8/i32/i64, shifts, multiplication/division, multiword comparisons

> Stage frame (PDP11.md sec. 2): "types i1/i8/i32/i64, shifts,
> multiplication/division (EIS/libcall), comparisons of multiword values";
> the readiness criterion -- **tests by type** (the spec sec. 17). Spec
> landmarks: sec. 7.4 (legalization of types and operations), sec. 7.5 (byte
> operations), sec. 8 (shifts, multiplication/division), sec. 11 (libcalls,
> EIS/FIS control), sec. 12 (branches, SOB), sec. 1.4 (flags,
> model-dependent forms). **Execution: E3.1-E3.2 completed 2026-12-16
> (results -- sec. 3.8, sec. 3.9), E3.3 -- 2026-12-17 (results -- sec. 3.10;
> status and deviations -- at the beginning of each step), the E2.5 fix --
> 2026-12-17 (results -- sec. 3.11), the fix of defect (a) -- 2026-12-18
> (results -- sec. 3.12), the fix of defect (b) -- 2026-12-18 (results --
> sec. 3.13), the fix of defect (c) -- 2026-12-21 (results -- sec. 3.15),
> E3.4 -- 2026-12-22 (results -- sec. 3.16; COMMITTED 48d3b309756b), E3.5
> -- 2026-12-22 (results -- sec. 3.17; COMMITTED 7978390b8b70), E3.6
> -- 2026-12-23 (results -- sec. 3.18; not committed yet); the next step --
> only on the user's explicit instruction; proposal: E3.7 (the
> multiplication i16: MUL into an odd register, the sketch below).**

### 4.1 Rules for executing the stage

- **One step per session:** implementation -> verification lit tests (new +
  affected) -> regression over 9 paths (sec. 1) -> fixation (this file:
  sec. 3 -- what is built, sec. 4 -- the note about the step and the
  deviations; the target's README; PDP11.md sec. 20 -- the step line with
  decisions) -> stop. The next step -- only on the user's explicit
  instruction.
- **One step = one piece of follow-up work.** If in the course of the work it
  turns out that the scope is twice the expected one -- stop at a correct
  intermediate state (working code or an honest diagnostic), fixate it, and
  offer the user to split the remainder (the split points are marked in E3.1,
  E3.6 and E3.12).
- **No "Cannot select" in the E3 scope:** an operation is either selected, or
  goes through a libcall (the name is registered), or produces an honest
  target fatal with an owner (a line in `unsupported.ll`). When implementing
  an item -- remove its line and RUN line from `unsupported.ll` and add a
  positive test.
- A new test -- following the RUN template of sec. 1; test names -- following
  the spec sec. 17 (the existing `arith-i16.ll` = add/sub, `branches.ll` = br).
  Generate CHECK lines with `update_llc_test_checks.py` where possible
  (target support -- E3.2).
- Existing tests are part of the regression: the output changes only
  deliberately (for example, do not add INC/DEC/CLR patterns -- E4).
- Common LLVM code -- only when necessary (in E3 this is primarily
  `RuntimeLibcalls.td` -- one pass in E3.1); after editing common code -- the
  user's build with tools (sec. 1 pitfall 5) and an extended run.
- The step's decisions and deviations -- in PDP11.md sec. 20 at the end of
  the step (one "E3.N" line).

### 4.2 Boundaries and decisions, so as not to sprawl

- **Types:** only i16 is legal (GR16Alloc); i1/i8 -- Promote; i32/i64 -- Expand
  (pairs of lo/hi words; the values are separate vregs, the GR32Pair REGISTER
  PAIRS are needed only by the EIS instructions: MUL/DIV/ASHC).
- **i32/i64 operations:** ADD/SUB (E3.3), shifts (E3.12 -- sec. 3.25),
  comparisons
  (E3.4-E3.5) -- Custom; and/or/xor, select, sext/zext/trunc, load/store,
  constants, NEG, bswap -- generic (to be checked by tests); mul/div/rem --
  libcall (except i16: mul with +mul, sdiv/srem with +eis).
- **EIS instructions by features:** `setOperationAction(..., HasEIS ? Custom :
  LibCall)` in the TargetLowering constructor (the spec sec. 11); group the
  action tables and comment them. `+eis` implies `+mul`; vm1g -- `+mul`
  without EIS; generic/vm1a/lsi11 -- without EIS. Canonical MUL/DIV/ASH/ASHC
  carry Predicates -- AsmPrinter will check the feature via the STI
  (consistent with the selection).
- **Libcalls:** libgcc names from `DefaultRuntimeLibcallImpls` (the spec
  sec. 8.3, sec. 11, sec. 15.2); the libcalls ABI -- the common ccc of
  sec. 7.2 (the spec sec. 15.2: no special CC, unlike MSP430_BUILTIN).
- **Flags:** chains through the PSW (ADD/ADC, SUB/SBC, ASL/ROL, CLC/ROR,
  TST/SXT, MOV/SXT) -- the reading forms get `Uses = [PSW]` (the invariant of
  sec. 3.7 item 5); a test with register pressure at -O0 and -O2 for each
  chain.
- **Pairs and odd registers:** i16 MUL -> GR16Odd; the full product, DIV,
  ASHC -> GR32Pair (the even one is the high word). E3.8: the full
  product and the pairs' infrastructure are DONE (sec. 3.20); DIV
  (E3.9) and ASHC (E3.11 -- srl i16; E3.12 -- the shifts i32) reuse the
  pairs.
- **SOB loops:** only BACKWARD (0..63 words); the counter is a GR16Alloc vreg,
  a PHI in the loop body; a libcall instead of a loop -- only by the rules of
  the spec sec. 8.1 (minsize, `-pdp11-shift-loops=false`).
- **Owners outside E3** -- the table in sec. 4.5 (the fast setcc cases, RMW
  memory, atomics, varargs/tailcall/interrupt, Clang, PIC, runtime --
  E4...E7).

### 4.3 E3 steps (14; in brackets is the expected size: S <= ~100 target lines, M, L)

Common for every step: the control build `LLVMPDP11CodeGen llc`, 0 MSVC
warnings; regression over 9 paths; fixation. "Remove from unsupported.ll" =
delete the section, RUN lines and the CHECK prefix. Dependencies: E3.1 -> all
steps with libcalls; E3.2 -> E3.3, E3.5, E3.6; E3.3 -> E3.4 -> E3.5; E3.6 ->
E3.10 (the MOVB_rr form is needed -- it exists since E3.6: sec. 3.18); E3.7 -> E3.8 -> E3.9, E3.12 (ASHC);
E3.10 -> E3.11 -> E3.12; E3.10 -> E3.13 (index x2). The files `i32.ll`,
`i64.ll` grow from step to step.

#### E3.1 - Libcall names and fallback paths through libcalls [M]
**Follow-up work:** `PDP11SystemLibrary`
(`llvm/include/llvm/IR/RuntimeLibcalls.td`, COMMON code) gets ALL the names
the target needs (the spec sec. 11, sec. 15.2) -- one pass into the file (the
edit rebuilds almost everything, sec. 1 pitfall 5); everything that has no
instructions goes through a libcall instead of
"Cannot select" / "unsupported library call operation".
- Names: mul/div/rem i16/i32/i64 (`__mulhi3`, `__divhi3`, `__udivhi3`,
  `__modhi3`, `__umodhi3`, `__mulsi3`...), shifts i16/i32/i64 (`__ashlhi3`,
  `__ashrhi3`, `__lshrhi3`, `__ashlsi3`...), soft-float f32/f64 (arithmetic,
  comparisons, conversions -- `__addsf3`, `__extendsfdf2`, `__fixsfsi`,
  `__floatsisf`...), bit counting i32/i64 (`__clzsi2`, `__clzdi2`,
  `__popcountsi2`, `__popcountdi2`), memory (since E2.7).
  The method is the MSP430 pattern
  `(sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut)`: the opt-out
  contains everything that will NOT be in the runtime (sec. 15): integers
  i8/i128, f16/bf16/f80/f128/ppcf128, `_chk`, new/delete, vecfuncs,
  `__sync_*` (until the E4 atomics step), `__stack_chk_*`. The exact opt-out
  list is fixated in sec. 20. The "explicit add list" variant is longer and
  more dangerous in terms of omissions -- do not choose it.
- `PDP11TargetLowering` (constructor): for i16
  `setOperationAction({MUL, SDIV, SREM, UDIV, UREM, SHL, SRA, SRL}, MVT::i16,
  LibCall)` -- the fallback that E3.7, E3.9, E3.10, E3.11, E3.12 replaced
  with instructions and loops; i32/i64 -- unchanged (the Expand type: generic
  code itself expands mul/div/rem into a libcall when the name exists; the
  reconnaissance done at planning time: MSP430 with the same position of
  types -- no legal i32 and no FP registers -- gives `call #__mspabi_divli`
  and soft-float libcalls without target code,
  `F:\etc\temp\opencode\e3-probe\msp-float.ll`).
- Bit counting (CTPOP/CTLZ/CTTZ): there are no `hi` and `ctz` names in the
  table (there are only `__clzsi2/di2`, `__popcountsi2/di2`; generic code
  expands cttz through ctpop), and for a LEGAL type generic ExpandNode does
  not build a libcall (LegalizeDAG.cpp:3260). Therefore: i32/i64 --
  `setOperationAction({CTPOP, CTLZ, CTLZ_ZERO_POISON}, {i32, i64}, LibCall)`
  (ExpandIntRes_* builds the libcall itself --
  LegalizeIntegerTypes.cpp:4419; CTTZ i32/i64 -- generic through CTPOP);
  i16 -- Custom: `LowerOperation` widens the operand to i32 following the
  model of the generic promotion (LegalizeDAG.cpp:5536: zext; for CTTZ set
  bit 16; for CTLZ subtract 16; the result is a trunc) and leaves the i32
  node to the generic code. Do NOT leave i32 CTPOP/CTLZ with the Expand
  action while i16 is Custom: generic code would split the i32 node back
  into two i16 nodes (LegalizeIntegerTypes.cpp:4437) -- endless legalization.
- Reconnaissance BEFORE our own edits: what generic code does with f32/f64
  under our CC (constants, arguments/results -- words on the stack / in R0..,
  comparisons, conversions). If something fails with "Cannot select" (there
  is no legal f32 representation for CopyToReg) -- move soft-float into a
  separate step E3.1b, and register the names anyway.
- The ABI of libcalls -- the common ccc (the first argument <= i16 -> R0, the
  rest on the stack, popped by the caller); the runtime (E7) must conform.
- Tests: `libcalls.ll` (the spec sec. 11: "iterating over all ISD operations
  on all types"): mul/sdiv/srem/udiv/urem i16/i32/i64, shl/sra/srl i16,
  ctpop/ctlz/cttz i16/i32, fadd/fsub/fmul/fdiv/fcmp x f32/f64,
  fptosi/sitofp/fptrunc/fpext, load/store/float arguments/return -- CHECK
  `jsr PC, __mulhi3` and the like, the popping of the arguments after the
  call. Update libcalls-mem.ll (the header), call.ll/frame.ll/pointers.ll if
  the output changed (gep with a variable index and VLA with i16 elements
  now go through `__ashlhi3`).
- unsupported.ll: remove mul, div, shl, gepvar, ctpop, float.
- Criterion: libcalls.ll PASS with the RUN template; not a single
  "Cannot select"/"unsupported library call" on the listed operations; the
  regression is green; the user's build is rebuilt with tools (common td)
  and checked by the replay stand (sec. 6).

   **STATUS (2026-12-16): DONE, COMMITTED 47bbdb45fbf2 ("PDP11 E3.1").
   The step criteria are met:**
   `libcalls.ll` PASS with the RUN template (both pipelines x -O0/-O2, the
   verifier, obj/objdump, the double syntax check); not a single
   "Cannot select"/"unsupported library call" on the listed operations (79
   probe files, -O0/-O2, both pipelines); the regression is green (9 standard
   sets -- 1137, the extended run -- 5652, TableGen -- 5/5, sweep -- 120/120);
   the user's build is rebuilt with tools (632 steps, 0 warnings) and checked
   by the replay stand (224/224 RUN lines; byte-for-byte 78 of 80 -- the only
   discrepancies are the previous ones, `call.ll` -O2 farloop). What is
   built -- sec. 3.8; decisions -- PDP11.md sec. 20 (line E3.1); lessons --
   sec. 5 items 81-90.
   **Deviations from the letter of the step plan above** (based on
   reconnaissance confirmed by runs): (1) shifts and bit counting --
   Custom -> libcall rather than the LibCall action (for the scalar shift and
   for CTLZ/CTTZ generic code does not implement it; for i32/i64 CTPOP
   LibCall would work, but would build SETCC/SRL glue); an i32/i64 shift by a
   constant that is a multiple of 16 -- to generic code (word moves); (2)
   cttz: a word -- ctpop((x-1) & ~x) (BIC + `__popcountsi2`), i32/i64 -- word
   by word with select (for 0 -- the type width); the whole identity --
   after E3.3; (3) i16 MULHS/MULHU/SMUL_LOHI/UMUL_LOHI -- Expand (the mulh
   nodes thereby become unreachable: their creators check
   isOperationLegalOrCustom), i16 SDIVREM/UDIVREM -- Custom -> sdiv + srem;
   (4) `isCheapToSpeculateCttz/Ctlz` = true -- otherwise at -O1+
   CodeGenPrepare turns `llvm.ctlz/cttz(x, i1 false)` into "icmp eq" +
   branching (an i32/i64 comparison); (5)
   `llvm.{s,u}mul.with.overflow` i16/i32/i64 -- an honest diagnostic
   (E3.8/E3.14), branching on fcmp -- the owner is E3.4 (the int result of
   the comparison libcall), fneg/fabs -- E3.2 (and/xor); (6) libm f32/f64
   and fenv are left in Default (not described in sec. 15 -- a question for
   E7: there is no libm in the runtime -> add it to the opt-out). **The
   `setLibcallImpl` trick turned out to be unnecessary:** after the control
   build was restored, a full rebuild takes ~5 minutes, the td was edited
   right away, the KEEP verification -- before the lowering edit.
   **Remaining for the owners:** E3.2 -- fneg/fabs; E3.4/E3.5 -- branching
   on fcmp; E3.8/E3.14 -- multiplication with overflow; E3.10 --
   `sext i16 -> i32` (currently `__ashrhi3(x, 15)`); E3.10-E3.12 -- shifts
   with instructions/loops -- DONE (the CHECK lines of `libcalls.ll` are
   updated); E4 -- candidates: fpext/fptrunc (a generic expansion with
   shifts inside the softened type), cttz i32/i64 (2/4 calls).
   Below is the reconnaissance of the step, kept as the justification of the
   decisions; everything marked [reading] has been confirmed by the E3.1
   runs; items (a), (b), (e), (f) are implemented; (c) -- word by word (see
   above); (d) -- Expand + a diagnostic for the overflow intrinsics.
   - **Composition of `DefaultRuntimeLibcallImpls` -- 459 names** (decoded
     from the Lanai bits of the control build's `RuntimeLibcalls.inc`; Lanai =
     Default + `__stack_chk_{fail,guard}`; lesson sec. 5 item 76). For PDP-11
     **what remains (KEEP, 196):** integers i16/i32/i64 -- 28:
     `__{mul,div,mod,udiv,umod}{hi,si,di}3`, `__{ashl,ashr,lshr}{hi,si,di}3`,
     `__clz{si,di}2`, `__popcount{si,di}2`; soft-float f32/f64 -- 42:
     `__{add,sub,mul,div}{sf,df}3`, `__{eq,ne,ge,lt,le,gt,unord}{sf,df}2`,
     `__powi{sf,df}2`, `__extendsfdf2`, `__truncdfsf2`,
     `__fix{,uns}{sf,df}{si,di}`, `__float{,un}{si,di}{sf,df}`;
     libm f32/f64 -- 114 (51 functions x {f32, f64} + 12 `__*_finite`);
     the rest -- `memcpy/memmove/memset`, `malloc/calloc/free`,
     `fegetenv/fesetenv/fegetmode/fesetmode`, `__clear_cache`,
     `__llvm_deoptimize`. **What goes away (opt-out, 263):** i8 -- 5:
     `__{mul,div,mod,udiv,umod}qi3`; i128 -- 22: `__{div,mod,udiv,umod}ti3`,
     `__clzti2`, `__popcountti2`, `__fix{,uns}{sf,df,hf}ti`,
     `__fix{,uns}tfti`, `__floatti{sf,df,hf,tf}`, `__floatunti{sf,df,hf,tf}`;
     `__mulosi4`, `__negsi2`, `__negdi2` -- 3; f16/bf16 -- 20:
     `__extendbfsf2`, `__truncsfbf2`, `__truncdfbf2`, `__float{,un}dibf`
     (bf16, 5); `__extendhf{sf,df,tf}2`, `__trunc{sf,df}hf2`,
     `__trunctf{hf,bf}2`, `__fix{,uns}hf{si,di}`, `__float{,un}{si,di}hf`
     (f16 without i128, 15); f128 -- 81 (everything with `F128` in
     `Provides`: `*tf3`, libm `*_l_f128`, `__powitf2`, conversions) -- by
     means of the ready-made filter `DefaultRuntimeLibcallImpls_f128` (the
     PPC pattern -- RuntimeLibcalls.td:3068);
     `__memcpy_chk/__memmove_chk/__memset_chk` -- 3; atomics -- 129
     (`__sync_*` 60, `__atomic_*` 54,
     `__llvm_*_element_unordered_atomic_{1,2,4,8,16}` 15) -- until E4; in
     the td -- not by enumeration, but with `!foreach` over
     `LibCalls__sync`/`LibCalls__atomic`
     (`"__" # !tolower(!cast<string>(lc))`) and over `[1, 2, 4, 8, 16]`.
     The formula: `(sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut,
     DefaultRuntimeLibcallImpls_f128)`; there are 44 explicit names in
     `PDP11DefaultOptOut` (i8, i128 without F128/F16, `__mulosi4`/`__neg*2`,
     f16/bf16 without i128/F128, `_chk`, plus the EH names
     `_Unwind_Resume/__cxa_end_cleanup`). Deviations from the letter of the
     plan above: libm f32/f64 and fenv remain from Default (not described in
     sec. 15 -- a question for E7: there is no libm in the runtime -> add it
     to the opt-out); `__mulosi4` and `__negsi2/__negdi2` -- in the opt-out
     (not in sec. 15, generic CodeGen does not use the NEG names); the EH
     names -- in the opt-out (exceptions are out of scope, sec. 14.2).
   - **Clarifications to the step wording [reading]:**
     (a) scalar SHL/SRA/SRL: the `LibCall` action is NOT implemented by
     generic code -- `ConvertNodeToLibCall` (LegalizeDAG.cpp:4757-5480) has
     no case for shifts (nor for MULHS/SMUL_LOHI): the node remains
     illegal -> "Cannot select"; `Expand` for a scalar shift is an assert
     (:4610). The i16 shifts -- **Custom -> `makeLibCall`**
     (`__ashlhi3`/`__ashrhi3`/`__lshrhi3`; in E3.10/E3.11 the same hook will
     handle the constants); the i32/i64 shifts -- **Custom ->
     `ReplaceNodeResults` -> a single `__ashlsi3`/`__ashldi3`...** instead
     of a generic chain of i16 libcalls (`ExpandShiftByConstant`,
     LegalizeIntegerTypes.cpp:3476-3582: 3 calls per i32 shift, up to ~11
     per i64; E3.12 replaced them with chains and loops -- sec. 3.25) --
     the decision was made in the step;
     (b) `ExpandIntRes_CTLZ/CTTZ` (:4363, :4445) do not build a libcall --
     `LibCall` looks only at `_CTPOP` (:4419); with a Custom promotion of
     i16 (as proposed above for cttz) this is infinite recursion (i32 ->
     an i16 node -> Custom -> i32). The i32/i64 `CTLZ/CTLZ_ZERO_POISON` --
     **Custom -> `__clzsi2/__clzdi2`** (int -> i16 -> zext -> splitting);
     `CTPOP` i32/i64 -- LibCall (generic); i16
     `CTPOP/CTLZ/CTTZ(_ZERO_POISON)` -- Custom promotion to i32 (zext; for
     CTLZ -16; for CTTZ -- bit 16);
     (c) cttz: the identity `cttz(x) = ctpop((x-1) & ~x)` -- `(x-1) & ~x`
     is `BIC_rr` (andnot has been selected since E2.3), word by word with a
     borrow (`select(w == 0, borrow, 0)` -> SELECT_cg), the result is
     `__popcountsi2/__popcountdi2`; for x = 0 it gives the type width
     (correct for the non-poison case as well). Or an honest fatal with an
     owner -- the decision is to be made in the step;
     (d) i16 `MULHS/MULHU/SMUL_LOHI/UMUL_LOHI` (Legal by default) ->
     **Expand** (the MSP430 canon, MSP430ISelLowering.cpp:126-129):
     otherwise `isOperationLegalOrCustom` is true for i16, `expandMUL`
     builds an i32 MUL from i16 nodes instead of `__mulsi3`, DAGCombiner
     turns division by a constant into mulh chains; the reachability of
     Expand for i16 `SMUL_LOHI` (there is an `isTypeLegal(i8)` assert
     there) is to be closed by the test
     `llvm.{s,u}mul.with.overflow.i16/i32`;
     (e) the int parts of libcalls (the shift count, the results of
     `__popcount*`/`__clz*`) -- i16: `getIntSize()` = 16 on a 16-bit
     triple; the runtime ABI must conform (E7);
     (f) float: f32/f64 arguments are cut into i16 words (`getCopyToParts`,
     Split -> the stack, outside R0), the result is assembled from R0..
     (`getCopyFromParts`, SelectionDAGBuilder.cpp:11673-11729,
     11803-11813): f32 -> R0:R1, f64 -> R0..R3 from the low word -- the CC
     tables do not need to be changed; in case of a "Cannot select" on
     float -- move soft-float into E3.1b (as allowed above).

#### E3.2 - i16 logic: and, xor, bswap [M]

   **STATUS (2026-12-16): DONE, COMMITTED a32153213dd8 ("PDP11 E3.2").
   The step's criteria are met:** `and-or-xor.ll` PASS
   with the RUN template (both pipelines x -O0/-O2, the verifier, obj/objdump,
   the double syntax check) + a MIR check of the criterion (RUN
   `-stop-after=finalize-isel`, both pipelines: `COM_r` immediately followed
   by `BIC_rr`, MIR-NOT on the closed `X = COPY/MOV_rr X`); in the asm
   `and reg,reg` = exactly "com; bic" at -O0 and at -O2 (the copies are
   gone); `branches.ll` is unchanged (byte-for-byte against E3.1 -- the
   replay stand, phase 2); not a single "Cannot select" on and/xor/bswap
   (removed from `unsupported.ll`); the regression is green (9 sets -- 1138,
   extended -- 5652, sweep -- 126/126); the user's build has been rebuilt (0
   warnings) and checked by the replay stand (229/229 RUN lines;
   byte-for-byte 82 of 84 -- the differences are the old ones, `call.ll`
   -O2). What has been built -- sec. 3.9; decisions -- PDP11.md sec. 20 (row
   E3.2); lessons -- sec. 5 items 91-99.
   **Deviations from and clarifications of the letter of the step plan:**
   (1) **two-address forms in the custom inserter -- with DIFFERENT vregs**
   (not "through COPY"): the inserter works in the SSA phase; an explicit
   "COPY + tied" bundle gives two definitions -- the invariant of sec. 3.7
   item 2 has been rewritten (sec. 5 item 91);
   (2) BIC masks are printed unsigned (`#177400`): the XForm returns a
   constant of type i32 -- `InstrEmitter` takes `getSExtValue()` (sec. 5 item
   93);
   (3) `and_su` got the predicate `hasOneUse`: it was missing, and BIT
   absorbed a multiply used `and` as well (the value was recomputed) -- now
   a multiply used `and` is computed once, and the flags are set by `tst`
   (after the optimizeCompareInstr of E4 `tst` is removed) (sec. 5 item 94);
   (4) the reading one-operand forms (`COM/INC/DEC/NEG/SWAB_r`) became
   two-address (`$src = $dst`) -- otherwise the read of the destination is
   not visible to RA;
   (5) in `MCInstLower` the leading register of XOR is a single MCOperand
   (RegOp), not GenOp -- the first version gave the assert `isReg()` (sec. 5
   item 92);
   (6) `call.ll`/`promote-i8-i1.ll`/`branches.ll` did not change (the output
   of the same functions did not change); the CHECK lines of the new test
   are hand-written (deliberate checks); the tool `update_llc_test_checks.py`
   is supported (asm.py + a test) and was used for cross-checking: the
   generated full CHECK lines of the new test pass (4/4 RUN); on the Windows
   host the `UpdateTestChecks` set is Unsupported, and the tool was verified
   by a direct run (sec. 5 item 97, sec. 6);
   (7) on the way: `fneg`/`fabs` started to work (removed from
   `unsupported.ll` -- the E3.2 owner is closed); the clang warning in
   `PDP11MCCodeEmitter.cpp` was eliminated.
   **Left to the owners:** E3.4/E3.5 -- branching on fcmp (an i32/i64
   compare); E3.6 -- `sext i8 -> i16` (sign_extend_inreg), byte load/store;
   E3.8/E3.14 -- multiplication with overflow; E3.10-E3.12 -- shifts with
   instructions -- DONE (the CHECK lines of `libcalls.ll` updated); E4 --
   `optimizeCompareInstr` ("com; bic; tst" -> remove `tst`: BIC already sets
   N/Z), a shorter `xor x, imm` ("mov #imm" + xor = 6 bytes; the
   decomposition via bis/bic -- by cost); E3.14 -- a candidate: VLA with
   alignment > 2 (a form "SP &= ~mask" is needed; for now it is an honest
   fatal in LowerDYNAMIC_STACKALLOC).
   Below is the step plan as it was formulated.
**Follow-up work:** `and`, `xor`, `bswap` of i16 are selected; i32/i64 and/or/xor
arrive through the generic word-wise splitting.
- and x, imm -> `BIC #~imm, x`: the pattern `(and GR16:$dst, <inverted imm>)` via
  `SDNodeXForm` (the inversion `~c & 0xFFFF` preserves the range -32768..65535).
- and x, y -> `COM t; BIC t, x` (t is a copy of y): a pattern on the PSEUDO `AND_rr`
  with usesCustomInserter (like SELECT_cg). Do NOT express it with ordinary nodes
  `and(a, not(not(b)))` -- DAGCombiner would fold the double not. Do NOT make a
  Custom legalization of AND: it would destroy the `BIT` patterns (`cmp (and x,y), 0`
  -- branching on a bit without a load, branches.ll): the BIT pattern matches on the
  CMP NODE and absorbs the single use of `and`.
- xor x, y -> `XOR x, y` (the form `XOR_rr`; ATTENTION: in `XOR Rsrc,dst` the first
  operand is ONLY a register (format F3: RegOp + GenOp); two-address "dst ^= src");
  xor x, imm -> the pseudo `XOR_ir` (custom inserter: `MOV #imm, t; XOR t, x`);
  xor x, -1 -> `COM_r` (add a `(not x)` pattern; do NOT add INC/DEC/CLR patterns
  -- E4).
- bswap i16 -> `SWAB_r` (a pattern). andnot (BIC_rr/ir) exists since E2.3.
- Start working on the way: `and x,1` / `and x,255` (i1 masks, zeroext i8 -- a call
  argument).
- MCInstLower: XOR_rr -> the canonical XOR (PDP11MCRel); check that the one-operand
  forms with the new patterns (COM_r/SWAB_r) pass MCInstLower.
- Tests: `and-or-xor.ll` (and/xor/or x {reg,reg}, {reg,imm}, not, bswap; i32/i64
  sections; `cmp (and x,y), 0` is still `bit`); update call.ll (zeroext i8),
  promote-i8-i1.ll, branches.ll if anything changes.
- On the way (a tool, spec sec. 17): PDP11 support in
  `llvm/utils/UpdateTestChecks/asm.py` (ASM_FUNCTION_PDP11_RE, scrub_asm_pdp11 --
  the comment `;`, the lines "; %bb.N:"), so that CHECKs can be generated with
  `update_llc_test_checks.py`. It did not work in one go -- do not hold up the step
  (manual CHECKs); fixate it.
- unsupported.ll: remove and, xor, bswap, zext.
- Criterion: and-or-xor.ll PASS; in the MIR and reg-reg = exactly `COM; BIC` without
  copy cycles (sec. 5 item 54); branches.ll unchanged.

#### E3.3 - Multiword ADD/SUB i32/i64 [M]

   **STATUS (2026-12-17): DONE, COMMITTED 0fb9d1062821 ("PDP11 E3.3").
   The step's criteria are met:**
   `i32.ll`, `i64.ll`, `i64-carry.ll` PASS with the RUN template (both
   pipelines x -O0/-O2, the verifier, obj/objdump, the double syntax check)
   + a MIR check of the criterion (RUN `-stop-after=finalize-isel`, both
   pipelines: for add i32 exactly `ADD_rr`, `ADC_r`, `ADD_rr` back to back,
   without SETCC/SELECT_cg; for i64 -- all 10 instructions of sec. 7.4 in
   order); not a single "Cannot select" on ADD/SUB i32/i64 (the fatal
   sections were removed from `i32-diag.ll`); the regression is green (9
   sets -- 1141, extended -- 5652, sweep -- 144/144); the user's build has
   been rebuilt (0 warnings) and checked by the replay stand (260/260 RUN
   lines; byte-for-byte 94 of 96 -- the difference is the old one, `call.ll`
   -O2 farloop). What has been built -- sec. 3.10; decisions -- PDP11.md
   sec. 20 (row E3.3); lessons -- sec. 5 items 100-110.
   **Deviations from and clarifications of the letter of the step plan:**
   (1) **the `_ri` forms were made in the step** (`ADD32I`/`ADD64I` -- "the
   step is not overloaded"); for SUB they are unreachable -- DAGCombiner
   turns "x - c" into "add x, -c";
   (2) the plan said "tied operands -- through COPY (the invariant of sec.
   3.7 item 2)": by the invariant as corrected in E3.2, two-address forms
   are emitted with DIFFERENT vregs dst/tied-src (copies/renaming --
   TwoAddressInstructionPass);
   (3) the inserter does not compute the words with a dead result (this was
   not in the plan: DeadMachineInstructionElim does not delete instructions
   with a def PSW);
   (4) the pressure tests (`press`) -- arithmetic and a compare next to the
   chains, WITHOUT select: a test with select at -O2 would pin the E2.5
   defect (sec. 3.10);
   (5) the CHECK/OPT lines of the new tests were generated by the tool (the
   plan said "if possible"); the hand-written ones are MIR and OBJ.
   **FOUND (critical, outside the step):** the E2.5 defect -- a phi copy
   between CMP and Bcc; wrong code is pinned in the suite, `call.ll: farloop`
   -O0; reproducers and the fix proposal -- sec. 3.10, sec. 5 item 107. The
   new tests of the step do not contain the defect. (FIXED in the next
   step -- sec. 3.11; the "without select" limitation of the pressure tests
   is no longer needed.)
   **Left to the owners:** E3.4/E3.5 -- i32/i64 comparisons (branching on
   fcmp; the overflow bit of `llvm.{u,s}add/sub.with.overflow` i32/i64 --
   the value already compiles); E3.6 -- `sext i8 -> i16`, byte load/store;
   E4 (candidates) -- neg i32/i64 with a COM/INC chain ("0 - x" is now the
   general form: two "mov #0" + a copy), cttz i32/i64 with a single libcall
   (SUB32/SUB64 exist now: "ctpop((x - 1) & ~x)" entirely; the CHECKs of
   `libcalls.ll` change), "word-constant" forms for mixed operands (`add i32
   %a, (or (zext i16 %x), 0x10000)` -- now the general form with "mov #1"),
   dead loads at -O0.
   Below is the step plan as it was formulated.

**Follow-up work:** instead of the target fatal "until E3" -- ADD/ADC and SUB/SBC
chains (spec sec. 7.4).
- `ReplaceNodeResults(ADD/SUB i32/i64)` builds the target nodes
  `PDP11ISD::ADD32/ADD64/SUB32/SUB64` (the result is the words lo...hi, the
  operands are the words via GetExpandedInteger); the nodes are matched by
  patterns on the pseudos `ADD32`, `ADD64`, `SUB32`, `SUB64` (the operands are
  4/8 GR16Alloc words, usesCustomInserter).
- Expansion (custom inserter) -- EXACTLY as in sec. 7.4: `ADD b0,a0; ADC a1;
  [ADC a2; ADC a3;] ADD b1,a1; [ADC a2; ADC a3;] ADD b2,a2; [ADC a3;] ADD
  b3,a3` -- first the carry out of the low word is propagated to ALL the higher
  words, then the next word is added (otherwise the carry is lost: ADC is
  one-operand); subtraction -- SUB/SBC symmetrically. Tied operands -- through
  COPY (the invariant of sec. 3.7 item 2).
- New forms: `ADC_r`, `SBC_r` (unary RMW, tied `$dst`, **Uses = [PSW]**,
  Defs = [PSW]) -> CodeGenToMC ADC/SBC; size 2.
- Constant operand: the general form first (constants are materialized by
  `mov #lo/#hi`); the `_ri` forms (`add #lo; adc hi; add #hi` with `#0` skipped)
  -- if the step is not overloaded, otherwise E4 (a candidate).
- NEG i32/i64 -- generic (sub 0,x -> SUB32). Remove the ADD/SUB branches from
  LowerOperation and the fatal messages of ReplaceNodeResults (SETCC/BR_CC --
  until E3.4/E3.5).
- Tests: `i32.ll`, `i64.ll` (add/sub/neg/and/or/xor, load/store,
  arguments/returns, constants), `i64-carry.ll` (0xFFFF, 0x0000/0x0001,
  0x7FFF/0x8000 in the SECOND and third words -- the carry is born inside
  ADC). i32-diag.ll: remove the fatal sections of ADD/SUB (their scenarios are
  in i32.ll).
- Risk: no flag-setting instructions must end up between ADD and ADC.
  Spills/reloads (MOV) do not touch C -- they are allowed; the -O2 scheduler
  sees the PSW dependence -- CHECK it with a test that has pressure (>= 6 live
  values, independent add/cmp next to the chain).
- Criterion: i32.ll/i64.ll/i64-carry.ll PASS; in the MIR
  (`-stop-after=finalize-isel`) there are no SETCC/zext chains for add i32.

#### E3.4 - Comparisons i32/i64: branching (BR_CC) [L]
> **STATUS (2026-12-22): DONE, NOT COMMITTED (awaiting the user's commit
> "PDP11 E3.4"; the base is 06b5bde4ca40 "PDP11 E2.5c fix"). Results and
> the deviations from the sketch below -- sec. 3.16; lessons -- sec. 5
> items 142-150; the journal -- `PDP11.md` sec. 20 (row E3.4). The main
> deviation: the SETCC result is i1 in this LLVM, so there are THREE
> entry points (BR_CC, BRCOND -- it also takes `br (fcmp)` -- and a marker
> for the SETCC value), not LowerBR_CC alone; the folds against zero are
> IN; the fatal of SETCC stays until E3.5. The criterion is met: in the
> MIR of `i32.ll`/`i64.ll` a comparison in a branch is the expanded
> chain of BRCC_* blocks, without BRCCW and select diamonds.**

**Follow-up work:** `br_cc`/`icmp` with wide operands -> word-wise CMP + Bcc (spec
sec. 7.4).
- LowerBR_CC (the operands are illegal -> LowerOperation) -> the target node
  `PDP11ISD::BR_CC_WIDE` (the lhs words, the rhs words, the condition) -> a pseudo
  with a custom inserter that creates new MBBs: the high word `CMP hi` + a SIGNED
  Bcc; on equality -- the next word `CMP` + an UNSIGNED Bcc; i64 -- 4 words (the
  high one is signed, the others are unsigned). The table (the condition for the
  high word, the condition for the others) for the 14 ISD conditions: eq/ne -- as
  is; lt/le/gt/ge for the lower words -- ult/ule/ugt/uge. Do not confuse
  getSetCCInverse and getSetCCSwappedOperands (sec. 5 item 59).
- A constant in the RHS -> `CMP_ir` word-wise (`cmp #hi; bne Lfalse; cmp #lo;
  ...`).
- Expansion (updated by the E2.5 fix, sec. 3.11): the intermediate blocks
  after thisMBB (the SELECT_cg canon -- the layout successor, correct
  successor lists, the terminators BR_cg/... ); EVERY compare block ends with
  a pseudo-terminator BRCC_*: the words are compared from the high one down,
  each block is "BRCC_<cc> a_i, b_i, <the next compare block or the target>"
  (the forms: the high word -- a signed Bcc, the others -- unsigned, sec.
  7.4); a phi predecessor may contain a BRCC (the copies are inserted before
  the pseudo) -- the "compare blocks without PHI" requirement is no longer
  needed. The custom inserter runs in FinalizeISel (SSA): new blocks go
  after thisMBB, the two-address forms -- with different dst/src vregs
  (sec. 3.7 item 2); a diamond inside a call sequence is LEGAL since the
  fix of defect (b) (sec. 3.13): EVERY block the inserter creates gets
  `setCallFrameSize(TII.getCallFrameSizeAt(MI))`, as the select inserter
  does; and this step's tests run in the new PM at -O2 -- open defect (c)
  (sec. 3.13, `machine-sink`) is to be fixed before it.
- Remove the fatal from LowerOperation(BR_CC) and ReplaceNodeResults(BR_CC)
  (SETCC -- E3.5).
- Tests: sections of `i32.ll`/`i64.ll`: 10 conditions x {reg,reg}, {reg,imm} x
  the boundaries (0x0000FFFF/0x00010000, 0x7FFFFFFF/0x80000000, 0xFFFFFFFF, -1/0)
  -- CHECKs of the CMP/Bcc sequences; at -O2 -- long branches (BranchRelaxation
  "B!cc; JMP").
- Criterion: the tests PASS; in the MIR there are no select_cc trees for icmp
  i32 (only compare blocks).

#### E3.5 - Comparisons i32/i64: materialization (SETCC / SELECT_CC) [M]
> **STATUS (2026-12-22): DONE, NOT COMMITTED (awaiting the user's commit
> "PDP11 E3.5"; the base is 48d3b309756b "PDP11 E3.4"). Results and the
> deviations from the sketch below -- sec. 3.17; lessons -- sec. 5 items
> 151-159; the journal -- `PDP11.md` sec. 20 (row E3.5). The main
> deviations: the marker of the note below is REPLACED by the node family
> `SELECT_CC_WIDE{2,4}` (+ the multi-result forms M2/M4) with the pseudos
> `SELCCW*` -- the diamond "mov #1 / clr" of the sketch became the PHI
> diamond of the canon SELECT_cg (the constants stand before the compare,
> a rematerialization in the arm is an E4 candidate); a select with
> i32/i64 arms is ONE chain with a PHI per word (the sketch expected a
> duplicated compare); the tests live as sections of `i32.ll`/`i64.ll`
> (not `setcc.ll`/`select.ll`); two additions found on the way: the hook
> `shouldAvoidTransformToShift` and the COPY in the arm block (sec. 3.17).
> The criterion is met: no target fatal "until E3" remains,
> `i32-diag.ll` is renamed to `i32-pass.ll`. The note below is history
> (the view of E3.4).**
> **NOTE after E3.4 (read first): the entry for a comparison as a VALUE
> is the MARKER `PDP11ISD::CMP_WIDE2/CMP_WIDE4` (sec. 3.16, lesson 142):
> `lowerWideSetcc` replaces the promoted copy SETCC' (the i16 result, the
> wide operands) by the marker unconditionally, and
> `PDP11DAGToDAGISel::Select` reports `reportFatalWideSetcc` for it. The
> step replaces that report by the real selection (the same compare chain
> + a diamond "mov #1 / clr", or a lowering of the marker into a node with
> legal words). The sketch below ("LowerSETCC -> the node SETCC_WIDE") is
> to be read through this: the direct SETCC node is never seen by the
> operation legalizer for wide operands -- only the copy is. A select with
> i16 arms over an icmp i32 goes through the GENERIC select_cc tree
> (DAGCombiner folds `select (setcc)` into SELECT_CC before the type
> legalization; correct, long; checked by execution in E3.4 -- 32646
> cases, 0 mismatches) and does NOT pass through the marker; what refuses
> honestly today (the fatal `PDP11: ... E3.5 ...`, 4 configs): zext/sext of
> an icmp i32/i64, a select with i32 arms, an i1 argument of a call, an
> i1 return. `i32-diag.ll` keeps the value fatals (cmp32, cmp64, both)
> until the step.**

**Follow-up work:** icmp/select_cc with wide operands as VALUES.
- LowerSETCC (wide operands) -> the node `SETCC_WIDE` + a custom inserter: the
  same compare sequence, and at the end a diamond: "true" -> `mov #1, R`,
  "false" -> `clr R`, merged in merge. The branch of the diamond is the same
  BRCC_* (the E2.5 fix, sec. 3.11): the phi copies land before the pseudo,
  extra "fresh" blocks are not needed (the former requirement -- sec. 5 item
  60); a diamond inside a call sequence is legal since the fix of defect
  (b) (sec. 3.13) -- the inserter sets the call frame size of its blocks.
- LowerSELECT_CC with a wide condition (the result is i16 or i32/i64) ->
  `SELECT_CC_WIDE`: the compare + a diamond of values (words / pairs of words).
- SELECT i32/i64: generic Expand -> two SELECT_CC i16 with the SAME condition
  -- correct; the compare is duplicated (the optimization is E4); fixate it.
- The fast cases (x < 0 -> SXT; ult by C -> CLR;ADC) -- NOT here (E4).
- Tests: `setcc.ll` (i16 -- a regression of the diamond; i32/i64 -- all the
  conditions as values, zext/sext of the result, storing to memory),
  `select.ll` (i16/i32: select of icmp i32).
- After the step no target fatal "until E3" remains: i32-diag.ll contains only
  the positive checks of the pass-through -- rename it to `i32-pass.ll` (or
  merge it with i32.ll); update the mentions of "until E3" in this file and in
  the README.

#### E3.6 - Byte operations i8/i1: memory and conversions [L]
> **STATUS (2026-12-23): DONE, NOT COMMITTED (awaiting the user's commit
> "PDP11 E3.6"; the base is 7978390b8b70 "PDP11 E3.5"). Results and the
> deviations from the sketch below -- sec. 3.18; lessons --
> `PDP11-LESSONS-EN.md` items 160-176; the journal -- `PDP11.md` sec. 20
> (row E3.6). The main deviations from the sketch: (1) the load-ext
> actions are TWO -- zextload i8 = Expand, the loads of i1 = Promote (the
> sextload and the anyext i8 need no action: they are patterns);
> (2) `shouldReduceLoadWidth` -- the EXACT narrowing (sextload/zextload) is
> allowed, the anyext one stays forbidden (the AssertZext trap, sec. 3.18);
> (3) "CLR R; BISB mem,R" for zextload is deferred to E4 (a pseudo with an
> inserter + a tied RMW form); (4) `allowsMisalignedMemoryAccesses` = true:
> an align-1 memcpy goes in WORDS + a byte tail (the sketch said "byte
> pairs"); (5) the step was NOT split into E3.6a/E3.6b; (6) one existing
> function changed its code (`and-or-xor.ll: and_i32_ri` at -O2, the same
> price). The sketch itself follows.
**Follow-up work:** the types i8/i1 in full (spec sec. 7.4, sec. 7.5): loading
and storing bytes (MOVB) and conversions between i1/i8 and i16 in registers. If
the step turns out overloaded -- it is split into E3.6a (memory) / E3.6b
(registers) by a decision made at the step.
- Memory: `setLoadExtAction({SEXTLOAD, ZEXTLOAD, EXTLOAD}, i16, i8, ...)`;
  the forms `MOVB_rm` (sextload i8 -- `MOVB mem,R` defines the WHOLE register,
  sec. 1.4 item 1), `MOVB_mr` (truncstore i8 -- only the addressed byte is
  written to MEMORY), `MOVB_im` (`MOVB #imm,mem`); zextload -> `and (sextload),
  255` -> `MOVB; BIC #177400` (or `CLR R; BISB mem,R` -- by cost; the choice is
  made at the step); extload (anyext) -> MOVB; CodeGenToMC -> MOVB;
  MCInstLower -- the byte cases.
- Registers: `SIGN_EXTEND_INREG i8` -> `MOVB R,R` (the form `MOVB_rr`: MOVB
  into a register sign-extends to all 16 bits -- sec. 1.4 item 1; the other
  byte instructions with a register destination change only the low byte and
  are not used in CodeGen -- sec. 7.5); `SIGN_EXTEND_INREG i1` -> `NEG (and
  x,1)`; `ZERO_EXTEND i8` -> `BIC #177400`; trunc i16 -> i8/i1 -- a mask via
  `and` (or nothing -- a promoted type).
- `shouldReduceLoadWidth` (E2.7 -> false for narrowing to < 16 bits):
  RECONSIDER -- narrowing "trunc (load i16)" to a load i8 is now correct
  (little-endian: the byte is at the lower address); the alternative is to keep
  the prohibition (i8 stack slots are read as a word). The decision goes into
  sec. 20; promote-i8-i1.ll stays green.
- Byte RMW in MEMORY (CLRB/INCB/... with a memory destination; rmw-i8.ll) and
  CMPB/TSTB/BITB -- NOT here: E4 (sec. 9).
- Tests: `byte-ops.ll` (spec sec. 7.5: sext/zext i8 from memory, i8 stores, a
  `char` after arithmetic, the absence of a false reuse of the high byte; memcpy
  align 1 -- byte pairs), `i8.ll` (i8 arithmetic, arguments, return),
  `sext-zext.ll`, `i1.ll`.
- unsupported.ll: remove sext, i8load, i8store, memcpy1; libcalls-mem.ll --
  memcpy align 1 is now done with byte pairs (update).
- Criterion: four tests PASS; the double syntax check (byte instructions in
  the asm text assemble; objdump prints `movb`).

#### E3.7 - Multiplication i16: MUL into an odd register [M]
**STATUS: DONE 2026-12-24 (sec. 3.19); the code awaits the user's commit
"PDP11 E3.7".** The deviations from the sketch below: (1) T9 -- the
subtarget correction was MANDATORY (the TargetLowering is created AFTER
the feature parsing; before it `hasMUL()` in its constructor was always
false and the MUL would never have been selected); (2) the MC-layer fix
of the EIS textual order went TOGETHER with this step (the first CodeGen
use of EIS settles the assembler syntax: MACRO-11 «mul src,R» + the
bare-register check; 4 MC tests rewritten, 1 added); (3) the source
operands are GR16Alloc, not GR16 (SP/PC can never be a multiplicand);
(4) the tests are three files with the diff-based equivalence matrix
(+mul/vm1g/vm1g-new-PM vs +eis; vm1a/lsi11 vs generic), not a "-mcpu
matrix inside one file".
**Follow-up work:** `mul i16` with +mul/+eis -> `MUL src,Rodd` (the low 16
bits), otherwise the libcall `__mulhi3` (spec sec. 8.3).
- `setOperationAction(ISD::MUL, MVT::i16, Subtarget.hasMUL() ? Custom :
  LibCall)`; LowerMUL -> the node `PDP11ISD::MUL` -> the forms `MUL_rr` (outs
  GR16Odd:$dst; ins GR16:$src1 (tied), GR16:$src) and `MUL_ir` (`mul #k, Rodd`
  -- the F3 source is anything).
- MCInstLower: a common helper for the F3 family (RegOp + GenOp: register ->
  (0, Rn, 0), imm -> (27, PC, imm)) -- now MUL; DIV/ASH/ASHC were added with
  lines in E3.9-E3.12.
- Pitfalls: a tied pair with different classes (def GR16Odd <- use GR16): the
  matcher itself inserts a copy into a new vreg -- check the MIR; GR16Odd =
  {R1, R3, R5}, with FP R5 is reserved -> {R1, R3}; R1 is callee-saved for
  Ret16 (the norm). At -O2 DAGCombiner turns mul by a constant into shl/add
  (it gets shorter after E3.10).
- Tests: `mul-noeis.ll` (generic, vm1a, lsi11: `jsr PC, __mulhi3`),
  `mul-eis.ll` (`-mattr=+eis`: `mul R0, R1`, `mul #3, R1`, no calls),
  `cpu-vm1g-mul.ll` (`-mcpu=vm1g`: mul exists, div does not -> `__divhi3`).
  The RUN matrix over -mcpu inside mul-*.ll or separate files (spec sec. 17
  "cpu: cpu-vm1a.ll cpu-vm1g-mul.ll cpu-lsi11-mxps.ll") -- the step's choice;
  cpu-flags.ll is to be extended.

#### E3.8 - Register pairs GR32Pair: infrastructure + the full product [L]
> **STATUS (2026-12-25): DONE, NOT COMMITTED (awaiting the user's commit
> "PDP11 E3.8"; the results -- sec. 3.20).** The deviations from this
> sketch: (1) the way to the instruction -- NOT Custom actions of
> SMUL_LOHI/MULHS/MULHU (they stay Expand: their generic creators are
> gated by isOperationLegalOrCustom and Custom would have opened the
> mulh division chains and the schoolbook mul i32/i64) -- a TARGET
> DAGCombine only (D1 of the preparation); (2) the sketch's tie
> "$src1 = $dst.sub_hi" is not expressible: the pair tie is WHOLE
> (the two-address pass), the multiplicand is put into the even
> register by a REG_SEQUENCE machine node the selector builds;
> (3) the tests are TWO NEW FILES (mul-pair.ll, mul-overflow.ll),
> not a section of mul-eis.ll (so that its deliberate lines stay);
> (4) llvm.{s,u}mul.with.overflow.i16 implemented together with the
> i16 forms (the E3.1 status named E3.8 the owner); (5) the spill of
> a pair = ONE pseudo per access (the allocator counts instructions),
> expanded by expandPostRAPseudo; (6) the MIR-pinned Bcc_cg opcodes of
> five old tests renumbered +2 (the new pseudos sort before every
> non-pseudo opcode). Variant B (the fixed physical pair R0:R1) was
> not needed.
**Follow-up work:** the even+odd pairs (R0_R1, R2_R3, R4_R5 -- declared since
E2.2, not used) become working: allocation, copies, spills; the first consumer
is `MUL src,Reven` (a 32-bit product: R is the high word, R+1 the low one,
sec. 1.4 item 6): SMUL_LOHI/MULHS/MULHU i16.
- Infrastructure: copyPhysReg for pairs (two MOVs over sub_hi/sub_lo; the
  order for overlapping pairs), store/loadRegToStackSlot for pairs (a 4-byte
  object: the words FI and FI+2), the MachineVerifier on
  REG_SEQUENCE/INSERT_SUBREG/EXTRACT_SUBREG and partial definitions; CSR:
  pairs do not take part in the sets (words do); R4_R5 is reserved with FP
  (already).
- The pseudo `MUL_PAIR` (outs GR32Pair:$dst, ins GR16:$src1 -- the multiplicand
  has to end up in an EVEN register: tied to `$dst.sub_hi` or an explicit
  REG_SEQUENCE in the pattern, GR16:$src2); the result: sub_hi = the high 16,
  sub_lo = the low ones; SMUL_LOHI with an i32 result -- a pair of words via
  EXTRACT_SUBREG; MULHS/MULHU -- the high word.
- Variant B (a spare one): the fixed physical pair R0:R1 via CopyToReg/
  CopyFromReg in the DAG (the X86 canon for 8-bit DIV) -- if the tuples run
  into TableGen/RA; the choice goes into sec. 20.
- Tests: a section of mul-eis.ll -- `smul_lohi`, `mulhs`, `mulhu` i16 (+EIS);
  an i32 value assembled into a pair from the arguments R0:R1 (a regression of
  the copies); spilling of a pair under pressure (-O0 and -O2, >= 7 live
  values).

#### E3.9 - Division i16: DIV and SDIVREM (+eis) [M]
**Follow-up work:** sdiv/srem i16 with +eis -> `MOV a,Rodd; SXT Even; DIV
b,Even` (the quotient is in the even register, the remainder in the odd one,
spec sec. 8.3); otherwise, and udiv/urem -- a libcall.

**STATUS (2026-12-25): DONE -- sec. 3.21.** The deviations from this
letter: (1) the lever is `isIntDivCheap(i16, i1)` on EVERY CPU, not
the hooks BuildSDIVPow2/BuildSREMPow2 gated at +eis (the decision P1,
variant T: the default CPU keeps ONE libcall per operation, the
«(x % C) == 0» crash is gone on all CPUs; at +eis the same DIV in both
variants); (2) TWO tests, not three: llvm.sdivrem is NOT an IR
intrinsic -- the sketch's sdivrem.ll is impossible as written, the
"one DIV for both halves" intent is covered by divrem_rr + the MIR
block; (3) the custom inserter of the sketch runs AFTER regalloc
(expandPostRAPseudo), not in FinalizeISel: only there is the MOV ->
SXT chain unbreakable.
- `SDIV/SREM/SDIVREM i16`: HasEIS ? Custom : LibCall (UDIV/UREM -- always
  LibCall: DIV is signed). LowerXDivRem -> the node `PDP11ISD::DIVREM` -> the
  pseudo `DIVMOD` (outs GR32Pair:$dst: sub_hi = the quotient, sub_lo = the
  remainder; ins the dividend, the divisor) + a custom inserter: `mov
  dividend,dst:sub_lo` (MOV_rr -- sets N), `sxt dst:sub_hi` (**Uses = [PSW]**),
  `div divisor,dst:sub_hi` (DIV_rr/ir). Separate sdiv/srem -- the same node
  with an unused half; INT16_MIN/-1 -- UB by LLVM (V=1); do not handle it.
- The chain MOV -> SXT by the flag N: do not leave COPY pseudos or anything
  flag-setting in the chain; a test with pressure at -O0/-O2.
- Tests: `div-eis.ll` (sdiv/srem: operand signs, both halves in one function
  -> one DIV; generic/vm1g -> `__divhi3`/`__modhi3`), `udiv.ll`
  (`__udivhi3`/`__umodhi3` with any CPU), `sdivrem.ll` (llvm.sdivrem.i16 ->
  exactly one DIV).

#### E3.10 - Shifts of i16 by a constant, and rotations [M]
**DONE (2026-12-26, sec. 3.23).** The deviations from the sketch: the
pseudos SHL16/SRA16/SRL16 (expanded after regalloc) + ROTL16/ROTR16 (a
custom inserter) instead of "forms with patterns"; the EIS ash class is
4..7 AND 9..14 (one ash); the VLA test counts became "(n udiv 3)|1" (the
size of the alloca is a libcall on every CPU again). The sketch as it
was:
**Follow-up work:** shl/sra/srl i16 by a constant without loops + rotl/rotr --
according to the table of sec. 8.1.
- SHL/SRA/SRL i16 -> Custom; `LowerShifts`: n = 1..3 -- repetitions (`ASL`,
  `ASR`, `CLC` + `ROR`); n = 8 -- SWAB sequences (shl: `SWAB; CLRB`; srl:
  `SWAB; BIC #177400`; sra: `SWAB; MOVB R,R` -- the MOVB_rr form from E3.6);
  n = 9..11 -- n = 8 + repetitions (without EIS) / `ASH #+/-n` (EIS); n = 15 --
  special cases (shl: `ROR; ROR; BIC #77777`; sra: `TST; SXT`; srl: `ROL; ROL;
  BIC #177776`; CLR between shifts through C is not allowed -- it resets C);
  the other n >= 4 -- EIS: `ASH #+/-n,R` (srl -- `ASH` + `BIC` with a mask, or
  `CLR Rhi; ASHC #-n,(Rhi:R)`), without EIS -- UNTIL E3.11 it remains a libcall
  (`__ashlhi3`... via makeLibCall); n >= 16 -- poison: any cheap correct code
  (`clr`).
- New forms: `ASL_r`, `ASR_r`, `ROL_r`, `ROR_r` (unary RMW; ROL/ROR read C --
  **Uses = [PSW]**; all Defs = [PSW]), `SXT_r` (**Uses = [PSW]**), `CLC` (and
  `SEC` if needed -- zero-operand, Defs = [PSW]), `ASH_ri`.
- ROTL/ROTR i16: n = 1..3 -- `ROL/ROR` with preparing C (sec. 7.4: `ASL` +
  `ADC` or `CLC/SEC`); n = 8 -- `SWAB`; n = 9..15 -- with EIS `ASHC #n,Rodd`
  (sec. 1.4 item 5: a cyclic shift of one register), without EIS -- 16-n in the
  opposite direction; n = 4..7 without EIS -- a loop (E3.11; until then the
  generic decomposition via shifts).
- On the way (generic): sext i16 -> i32/i64 = `sra x,15` -> `TST lo; SXT hi`.
- Tests: `shift-const-noeis.ll`, `shift-const-eis.ll`, `rotate.ll` (the
  loop-free cases; the "loop" sections are marked -- they get filled in
  E3.11); i32.ll: sext/zext/trunc i16 <-> i32. libcalls.ll: i16 shifts by
  n <= 3/8/15 are now instructions (update).
- Criterion: the tests PASS; between `TST` and `SXT` (sra 15) nothing
  flag-setting (a test with pressure).

#### E3.11 - SOB loops: shifts/rotations by n >= 4 and variable ones [L]
**DONE 2026-12-29 (sec. 3.24; the base 1a26c6aab4e2). The deviations from
the sketch: the back edge is built as "dec Rc; tst Rc; bne L" (DEC_r +
the pseudo-terminator BRCC_r) and the SOB command is formed AFTER
regalloc by the own pass PDP11FormSOB -- NOT SOB_cg from the inserter (a
terminator that defines a loop-carried value cannot be looped back at
-O0: PHIElimination copies before the first terminator, the fast allocator
stores after the def -- sec. 3.24); the right rotation in the loop via the
temp copy (not "BCC 3f; BIS"); the zero check is the fused BRCC_r; the
rotations take the amount mod 16; the loops at -O0 too (unfused); minsize
never picks the libcall under this ABI (the cost function exists). The
E3.10 miscompile of the variable rotation by n >= 16 is fixed on the
way. The pass test: shift-sob-form.mir.**
**Follow-up work (the original sketch):** shifts without EIS that are not covered by repetitions, and
the variable shift -- an `SOB` loop (spec sec. 8.1): the pseudos
`Shl16/Sra16/Srl16` (+ `Rotl16/Rotr16`) with usesCustomInserter, the expansion
`EmitShiftInstr` (an analogue of MSP430TargetLowering::EmitShiftInstr; instead
of `DEC`+`JNE` -- `SOB`).
- A constant n >= 4: `mov #n,Rc; L: <body>; sob Rc,L` (the body: `ASL` / `ASR`
  / `CLC` + `ROR`; rotations -- according to sec. 8.1: `ASL; ADC` / `CLC; ROR;
  BCC 3f; BIS #100000,R; 3:`). The counter is a GR16Alloc vreg, a PHI in the
  loop body (the loop is visible to the allocator).
- A variable n: `mov n,Rc; beq 2f; L: body; sob Rc,L; 2:` -- the zero check is
  mandatory (SOB with zero gives 65536 iterations); `MOV` sets Z -- a separate
  `tst` is not needed, but nothing flag-setting between MOV and BEQ. With EIS:
  `ash Rc,R` (for sra/srl -- the negation of the counter `neg Rc`; srl --
  `ASHC` over the pair (0:x) from E3.8 or `ASH` + a mask).
- `SOB`: `isBranchOffsetInRange` -- an exact check (the target is 0..63 words
  BACK from PC+2; forward is out of range); the loop body is statically <= 5
  words => it is always in range. The "out of range" branch of SOB is
  unreachable by construction -- a generic transformation
  BranchRelaxation for irreversible branches places SOB FORWARD
  (BranchRelaxation.cpp:535 and on), so the replacement of "DEC Rc; BNE 1b"
  (spec sec. 12) is done by the emitter itself from a calculation of the body
  size, should that ever exceed the range. `reverseBranchCondition(SOB)` --
  still "irreversible".
- Verified by reading the LLVM 23 code (not a guarantee -- with tests at -O2
  in both pipelines): PHIElim does not split the self-loop edge
  (PHIElimination.cpp:822), TailDuplicator does not duplicate a self-loop
  (TailDuplicator.cpp:574). NOT verified, and mandatory with tests:
  BranchFolder/TailMerging does not merge blocks ending in SOB;
  MachineBlockPlacement does not insert code between the label and SOB; the
  phi copies of PHIElim get placed before SOB (inside the body: MOV sets N/Z
  and does not touch C -- for `ASL; ADC` that is allowed only AFTER ADC).
- A libcall instead of the loop (spec sec. 8.1): `minsize`/`-Oz`, if the call
  is shorter than the loop (the cost function in PDP11Subtarget), and
  `-pdp11-shift-loops=false` -- the names are from E3.1.
- Tests: `shift-sob-loop.ll` (n = 4..7, 9..14 without EIS; with EIS -- `ash`),
  `shift-var.ll` (a variable n: all three shifts, n = 0; with EIS -- `ash`),
  `shift-minsize-libcall.ll`; `rotate.ll` -- fill in the loop sections; gep
  with a variable index -- a positive scenario in pointers.ll (for now --
  `__ashlhi3` since E3.1).
- Criterion: the MIR of the loop is exactly `mov #n,Rc; L: ...; sob Rc,L`; the
  verifier is clean; the double syntax check (SOB in the asm text assembles;
  the disassembler prints the target in octal).

#### E3.12 - Shifts i32/i64 [L]
**DONE 2026-12-31 (sec. 3.25; the base 6f915af6733e). The deviations from
the sketch: by the customer's clause of the session ("the loop at n >= 4
is an optional requirement -- where possible do it more efficiently")
the chain/loop threshold is BY SIZE -- i32 shl/sra r <= 3, srl r <= 2,
i64 r <= 2, one threshold for any CPU (the chain takes r x (M + srl)
words against the loop with its counter's CSR; a tie -> the chain);
with +eis for i32 everything the chain does not take is "ashc" over
the pair (the constant form ASHC_PAIR_ri; r >= 4 shl/sra, r >= 3 srl --
the pair's CSR save makes "ashc" longer than the chain at r = 3), EXCEPT
the variable srl -- the loop (two pairs are wrong for n > 16: ASHC
fills with the sign bit; and twice the size under pressure); i64 has no
EIS form (as the spec says); M = 3 -- the 64 node with one dead word;
the loops at -O0 too (unfused); minsize never picks the libcall under
this ABI.**
**Follow-up work (the original sketch):** shl/sra/srl of i32 and i64
(spec sec. 8.2). If the step is
overloaded -- i64 is moved into a separate step E3.12b (the decision is made
at the step, the fixation in sec. 20).
- i32 by 1: `ASL lo; ROL hi` / `ASR hi; ROR lo` / `CLC; ROR hi; ROR lo`; n < 4
  -- repetitions of the pair; n = 16 -- moving the words + `CLR`/`SXT`; n =
  17..19 -- a move and repetitions over one word; the rest, and a variable n --
  an SOB loop with a body of a pair of instructions (`Shl32/Sra32/Srl32`, the
  same EmitShiftInstr); with EIS -- `ASHC` over the pair (hi in an EVEN
  register; the pair is from E3.8).
- i64: chains of 4 instructions, moves by 16/32/48, a move by 16*floor(n/16)
  + a loop for the remainder, a variable n -- a loop over the bits
  (`Shl64/Sra64/Srl64`); the libcall `__ashldi3`... -- according to the rules
  of sec. 8.1.
- Tests: `shift32-sob.ll`, `shift64-sob.ll`; sections of `i32.ll`/`i64.ll`:
  shifts, sext/zext/trunc i32 <-> i64, bswap i32/i64 (generic: SWAB +
  swapping the words).
- Criterion: the tests PASS; the libcall for i32/i64 shifts remains only
  according to the rules of sec. 8.1.

#### E3.13 - Indirect jumps: indirectbr and the jump table [M]
**DONE 2027-01-01 (sec. 3.26; the base 25218a34acad). The deviations from
the sketch: the table jump is the spec's form «asl; jmp @tbl(R)» -- the
table address is NOT materialized (the PIC fallback -- E7); the index x2
is put by the custom inserter of the pseudo BR_JT (the tied ASL_r on a
fresh vreg), not by shl/add of the DAG; brind is the ISD pattern of JMP_r
(no Custom action); JumpTable -> Wrapper without the Wrapper consumers of
a table (unreachable while the address is not materialized); the table is
printed by the common AsmPrinter (no PDP11AsmPrinter / getJumpTableSize);
the thresholds = the LLVM defaults; the general "X(R) with a symbolic
offset" is NOT needed (the MC layer has it since E1); the opcode pins of
the MIR tests do not move. FOUND AND FIXED in the step: the implicit
fall-through of the block tail moved into the merge block of a select
diamond (E2.5/E3.5) -- a wrong code at -O0 with a table i32/i64, the
MachineVerifier after ISel at -O1+ on HEAD (sec. 3.26; lesson 283).**
**Follow-up work:** `brind` -> `JMP (R)`; `switch` -> a table of address words
+ `JMP @tbl(R)` (spec sec. 7.4: BR_JT; sec. 12). By the user's decision the
step can be moved to the beginning of E4 -- the E3 criterion ("tests by
types") does not depend on it.
- BRIND -> Custom -> the form `JMP_r` (GR16Ptr; isBranch/isTerminator/isBarrier)
  -> the canonical JMP (mode 1); BlockAddress -> Wrapper(BA) -> MOV_ir (a
  symbol); MachineBlockAddressTaken -- FunctionLoweringInfo (generic), the
  block labels are printed.
- BR_JT -> Custom (LowerBR_JT -> a target node) + a `JumpTable` producer in
  Wrapper/SelectAddr (the MSP430 canon), the JT symbol in MCInstLower, the
  `.word` table in AsmPrinter (the MSP430AsmPrinter canon,
  emitJumpTableInfo/getJumpTableSize); index x 2 -- shl/add (E3.10). Non-PIC:
  mode 7 "@tbl(Rn)" with a symbolic offset requires "X(R) with a symbolic
  offset" (postponed until E4): implement it minimally for the JT symbol OR
  materialize the table address into a register (`mov #tbl,R; add Ridx,R; jmp
  @R`) -- the decision goes into sec. 20 (the form of the spec is shorter).
- Tests: `jumptable.ll` (the table in the asm text, the objdump target
  annotations, the double check); switch.ll -- update it (SelectionDAGBuilder
  chooses the table or a chain of CMPs by the number of cases: small switches
  remain a chain); indirectbr -- positive.
- unsupported.ll: remove jumptable, indirectbr. BranchRelaxation with a large
  switch stays green.

#### E3.14 - Finalization of E3: coverage of sec. 17, regression, the user's build, fixation [M]
- A review of sec. 17 within E3: mandatory are add/sub (arith-i16.ll),
  and-or-xor, setcc, select, i1, i8, byte-ops, i32, i64, i64-carry,
  sext-zext, shift-const-noeis, shift-const-eis, shift-var, rotate,
  shift-sob-loop, shift-sob-var, shift32-sob, shift64-sob,
  shift-minsize-libcall, mul-noeis, mul-eis, div-eis, udiv, sdivrem,
  libcalls, jumptable; cpu-vm1a / cpu-vm1g-mul / cpu-lsi11-mxps -- a RUN
  matrix.
- A run of "everything that remains a generic expansion" (correctness, not
  quality): llvm.{s,u}{add,sub,mul}.with.overflow i16/i32 (SETCC chains; the
  optimization is E4), select i32/i64, bswap i32/i64, i128 (if it compiles --
  fixate it; otherwise an honest fatal with an owner).
- unsupported.ll: ONLY the items with E4/E6 owners remain (atomics, inline
  asm with constraints...); update the header. i32-diag.ll was renamed to
  i32-pass.ll (E3.5).
- Regression: 9 paths + the extended run (the PDP11 tools, CodeGen/MSP430,
  CodeGen/X86) -- 0 failures; TargetParserTests if the Triple is changed.
- The user's build: the targets of sec. 1 + the tools; the replay stand
  (sec. 6): all the RUN lines of CodeGen/PDP11 and byte-for-byte against the
  control build.
- Fixations: this file (stage E3 is closed: extend sec. 3.5 with the E3
  results, sec. 4 -- history), the target README, PDP11.md sec. 20 (row
  E3.14).

### 4.4 Expected pitfalls of E3 (from the lessons of sec. 5 and the LLVM 23 code; extend on the way)

- **Flag chains** (ADD/ADC, SUB/SBC, ASL/ROL, CLC/ROR, TST/SXT, MOV/SXT,
  CMP/Bcc): the reading forms must have `Uses = [PSW]`, otherwise the -O2
  scheduler and RA do not see the dependences; the COPY pseudo does not
  declare PSW -- only real forms in the chains. MOV (spills/reloads) does not
  touch C, but sets N/Z -- for the chains by N (SXT) a test with pressure is
  mandatory.
- **Two-addressness + custom inserter:** tied operands -- DIFFERENT vregs
  dst/src (sec. 3.7 item 2, sec. 5 item 91); a closed `X = OP X` in the MIR
  is a sign of a copy pattern (sec. 5 item 54).
- **A flag consumer must stay fused with its producer (the E2.5 defect is
  FIXED, sec. 3.11 -- the rule remains):** "compare + branch" is ONE
  pseudo-terminator BRCC_* until the last pass; never select CMP/TST/BIT and
  Bcc separately (PHIElimination places the copies before the FIRST
  TERMINATOR, and any flag-setting copy between a separate CMP and a Bcc is
  silently wrong code on the PDP-11 -- MOV sets N/Z). In a new test with
  branching on a compare pin the adjacency with CHECK-NEXT and run
  `e33-scan-hazard-all.ps1` (it must stay at 0 hazards). The same class of
  hazard for the FUTURE flag chains (the diamonds of E3.4/E3.5, SXT after
  TST, the E4 optimizations): a flag-producing instruction and its consumer
  must be either one pseudo until the last pass, or a pair of "fresh" blocks
  that no generic pass touches -- "two instructions in one block" is NOT
  enough. A select diamond inside a call sequence is legal since the fix of
  defect (b) (the next bullet).
- **A custom inserter that creates blocks sets their call frame size** (the
  fix of defect (b), sec. 3.13): `setCallFrameSize(TII.getCallFrameSizeAt(MI))`
  on EVERY new block (the canon of X86/RISCV/AVR) -- otherwise the
  MachineVerifier after ISel (the legacy pipeline, `-verify-machineinstrs`)
  stops with "Call frame size on entry does not match value computed from
  predecessor" as soon as the scheduler puts the pseudo inside the call
  sequence of a call with two or more arguments. In MIR such blocks are
  recognized by `call-frame-size N` in the header; the new PM does not run
  the verifier after ISel -- a MIR check of the attribute in a test covers
  both pipelines (sec. 5 items 129, 130).
- **Open defect (c): `machine-sink` in the new PM at -O1+ (sec. 3.13).**
  Until it is fixed, a test whose function has a select and hits the shape
  (a copy the pass coalesces + a critical edge split in the same run) crashes
  in the new PM at -O2 with "Instr already indexed" -- the RUN lines with
  `-enable-new-pm` at -O2 show it at once; check a new test's functions with
  `fixa-probe.py` (-O0..-O3 x both pipelines) before writing checks.
- **A pattern never puts the raw FrameIndex node into an MI operand** (the
   fix of defect (a), sec. 3.12): only a fresh TargetFrameIndex (the XForm
   `to_tframeindex`, as SelectAddr and the ADDframe pattern do). The
   FrameIndex node is selected as a VALUE (`selectFrameIndexValue`:
   morphing in place / a replacement of all uses) -- a raw operand of
   another machine node would turn into that value. Every new pattern with
   a frame index goes through `tfi_leaf`; a new shape is probed at -O0 as
   well (`fixa-probe*.ll`), not only at -O1+ where the first reproducer
   was found.
- **The classes GR16Odd/GR32Pair:** small classes -> pressure; tied with
  different classes -- the matcher inserts a copy; pairs require
  copyPhysReg/spills and verifier checks; with FP, R5 and R4_R5 are
  reserved.
- **DAGCombiner:** folds not(not x), turns mul by 2^k into shl, sdiv by a
  constant -- into shifts, canonicalizes comparisons with constants (the imm
  in the tests is octal); a shift by n >= the width -- poison.
- **Action tables by features:** `hasMUL()`/`hasEIS()` in the TargetLowering
  constructor (one subtarget per TM); the canonical EIS instructions carry
  Predicates -- AsmPrinter will check the feature by the STI.
- **SOB:** only backwards and <= 63 words; BranchRelaxation for irreversible
  branches places the branch FORWARD -- do not let SOB get "out of range"
  (E3.11). RESOLVED by E3.11 (sec. 3.24): SOB_cg is produced only by
  PDP11FormSOB and only in range (the body <= 62 words); outside the range
  the "dec; tst; bne" pair stays; `isBranchOffsetInRange(SOB_cg)` is exact.
  A new finding: the defining-terminator problem of a loop-carried counter
  at -O0 (lesson 254).
- **RuntimeLibcalls.td:** a change rebuilds almost everything; after it -- a
  full build of the user's build with the tools; "an implementation without a
  name" gives nullptr, not Unsupported (sec. 5 item 65) -- every new name only
  through the target record.
- **New-PM -O2:** tests only at -O0 hid a common crash (sec. 5 items 66, 72)
  -- both pipelines in every new test.
- **FileCheck/lit:** a prefix is recognized anywhere in the line after a
  comment; split-file -- ";--- x.ll" with an extension; after
  labels/branches "; %bb.N:"; `not --crash` -- only for report_fatal_error
  (sec. 5 item 70).

### 4.5 Knowingly not done after E3 -- so that the next stages do not have to "discover" it again

| What | State after E3 | Owning stage | Decision |
|---|---|---|---|
| the fast cases of setcc (x<0 -> SXT/NEG; ult by C -> CLR;ADC), removal of compares (optimizeCompareInstr, getFlagEffects) | the SELECT_cg diamond / branching | E4 | sec. 7.6, sec. 1.4 item 4 |
| RMW memory as an operand (ADD_rm...), CMP/TST/BIT over memory, byte RMW in memory (rmw-i8.ll), the register patterns INC/DEC/CLR | register forms | E4 | sec. 9 |
| **From E3.6 (sec. 3.18):** the byte RMW in memory (CLRB/INCB/DECB/COMB/NEGB with a memory destination -- today load/op/store), CMPB/TSTB/BITB (a byte load goes to a register first), "CLR R; BISB mem,R" for zextload (2 bytes shorter than "MOVB; BIC #177400"; needs a pseudo with a custom inserter and a tied RMW form of BISB -- the other byte instructions change only the low byte of a register); the class "a mask after a boolean value" created by the op legalizer AFTER the last DAGCombine -- the "and x, 1" of `store i1` of a comparison (one BIC at -O0 and -O2 alike) and the "and 255" of `zext (load i1)` under AssertZext ("movb; bic #177400" instead of one movb): AssertZext is transparent for the DAG ISel, a pattern cannot remove these -- a pre-ISel hook (`PreprocessISelDAG`) or a Custom action for the loads of i1 | load/op/store; MOVB + BIC; the masks | E4 (candidates; the user's decision on the mechanism) | sec. 3.18, sec. 9, sec. 7.5 |
| atomics (AtomicLoad/Store i16 -> MOV; RMW atomics; `__sync_*`; setMaxAtomicSizeInBitsSupported(16)) | "Cannot select" | E4 | sec. 7.4 |
| neg i32/i64 with a COM/INC chain (for now "0 - x" is the general SUB form with two "mov #0" and a copy); cttz i32/i64 with a single libcall; select and the overflow intrinsics of i32/i64 -- a target optimization; dead loads at -O0; select over memory (the i32/i64 stack arguments): the loads in the arms of the diamond instead of the addresses in registers (`frame-value.ll: sel_i32/sel_i64`; DAGCombiner's `simplifySelectOps` folds the load offsets into the select of the addresses, sec. 3.12) | generic chains (correct, long); the ADD forms with a constant (`ADD32I`/`ADD64I`) were made in E3.3 | E4 (candidates) | -- |
| **CLOSED 2026-12-21: defect (c), found while fixing (b): an assertion crash "Instr already indexed" in the pass `machine-sink`** (the new PM, -O1/-O2/-O3; COMMON LLVM code: `MachineSinking::PerformTrivialForwardCoalescing` erased a copy without updating the cached SlotIndexesAnalysis, then `SplitCriticalEdge` of the same pass indexed a new instruction at the recycled address); not wrong code; an assertions build only | `fixb-probe2.ll: r4_i16_plain` (5 lines: a select whose condition compares with a stack-passed argument) | FIXED 2026-12-21 (sec. 3.15): the upstream had fixed it INDEPENDENTLY (PR #238888, merged 2026-11-05 -- the same defect, word for word); the fix = a BACKPORT, one common file `MachineSink.cpp` +9/-20, provably behavior-neutral (108/108 asm variants identical); the test `sink-select-crash.ll` + the upstream reproducer line in `X86/setuge.ll`. All three defects of the E2.5 family are closed: (a) sec. 3.12, (b) sec. 3.13, (c) sec. 3.15 | sec. 3.15 |
| the full addressing modes (X(R) with a symbolic offset, deferred indirection, @(R)+), auto-increment/decrement, folding a spill into an operand, folding a copy of SP before the outgoing arguments | modes 0/1/6/27/37 | E4 | sec. 9, sec. 10 |
| varargs (va_start/va_arg), tail calls, interrupt, replacing SOB -> DEC+BNE via BranchRelaxation | fatal / a normal call | E5 | sec. 7.7-7.9, sec. 12 |
| calling conventions other than ccc/fastcc; inline asm with constraints; FIS builtins (llvm.pdp11.fadd...) | fatal / an AsmPrinter error | E6 | sec. 13, sec. 11 |
| PIC/PIE (mode 67), lld, compiler-rt (the runtime for ALL the registered libcall names, sec. 15.2; for f64 only single is mentioned in sec. 15.1 -- a question for E7), DWARF | -- | E7 | sec. 14, sec. 15 |
| LLDB | -- | E8 | sec. 16 |
| C++ exceptions (invoke/landingpad/resume) | OUTSIDE THE SPEC'S SCOPE (sec. 14.2) -- an honest fatal | -- (the customer's decision) | sec. 14.2 |
| a frame > 64K | an honest fatal (a hardware limit) | -- | sec. 7.3 |
| **From E3.8 (sec. 3.20):** the sign of the low word of a signed overflow («SRA lo,15») and the i32 result of the high half (pair_hi_wide) are `__ashrhi3` calls (as in the generic expandMULO); the Custom actions of the ISD mulh nodes + the mulh division chains (revisit the DAGCombine decision D1 when shifts are instructions); the memory form of MUL_PAIR; the flag effects of MUL (getFlagEffects) | the target DAGCombine of E3.8 + libcalls | **the first two DONE by E3.10 (2026-12-26, sec. 3.23: "tst; sxt")**; E4 (the forms; the mulh chains -- the revisit moved to E4) | sec. 8.3, sec. 3.20 |
| **The pre-existing generic crashes (found at E3.7/E3.8; both CPUs, before = after):** `llvm.smul.fix.i16` -> "Do not know how to expand this operator's operand!"; `llvm.smul.fix.i32` with scale != 0 -> the assert "TableId should be non-zero" (LegalizeTypes.h:161); no owner line in `unsupported.ll` yet | fatal / assert | E3.14 | sec. 3.19, sec. 3.20 |
| **From E3.9 (sec. 3.21), the candidates:** the known-non-negative sdiv -> a `__udivhi3` libcall even at +eis (div_pos; a target DAGCombine for UDIV/UREM/UDIVREM with SignBitIsZero operands -> DIVREM); «(x % 2^k) == 0» -> BIT instead of the division (a target DAGCombine for SETCC); the self-move «mov R1,R1» when the dividend is already in the odd lane (an E4 peephole); the memory form of DIV; the flag effects of DIV (getFlagEffects) | the lever isIntDivCheap + the libcalls | E4 (candidates) | sec. 3.21 |
| **THE VLA + CALL FRAMES MISCOMPILE (found by the E3.9 simulator, PRE-EXISTING at -O1+):** with a dynamic alloca the SP write (or the copy of SP for llvm.stacksave) landed INSIDE a call frame (libcalls of pure nodes chain from the ENTRY node; the SD schedulers ignore the physical-register dependencies); -O0 was right; the evidence: `e39\e39-probe-vla.ll`, `e39b\probe5.ll` | was a MISCOMPILE at -O1+ (any 2-argument libcall near a VLA) | **FIXED by E3.9b (2026-12-25, sec. 3.22):** the SDAG-level chain order «an SP access of the body <-> a libcall of a pure node» (`PDP11ISelLowering.cpp`, `PDP11MachineFunctionInfo.h`, `PDP11ISelDAGToDAG.cpp`); the test `vla-call.ll`; the simulator; the criterion -- the call-sequence scan (sec. 1). The residual: the N-class (one libcall's frame opened inside another's) is not reproduced, guarded by the scan only | sec. 3.22 | with a dynamic alloca the call frame may be set up before the SP update -- the callee reads its stack arguments from the VLA (libcalls for pure nodes chain from the ENTRY node; the scheduler has no physical-register dependence between the frame and the SP update); -O0 is right; the evidence: `e39\e39-probe-vla.ll` (vla_call..vla_call4) | a MISCOMPILE at -O1+ (any 2-argument libcall after a VLA included) | **E3.9b (the proposed small step right after E3.9 -- the user's decision P2):** a test vla-call.ll + the simulator + one of the three fix directions (the outgoing arguments as PUSHES glued to the CALL / a target SDag-level dependence of every CALL on the last SP update / a saved SP restored around the frames) | sec. 3.21 |
| **The rotations i16 crash (found at E3.9, pre-existing):** `llvm.fshl.i16` and the idiom «or (shl x,1), (lshr x,15)» -> «Cannot select: i16 = rotl», both CPUs, all levels | crash | **FIXED by E3.10 (2026-12-26, sec. 3.23):**
ROTL/ROTR i16 are Custom and lowered by the table of sec. 8.1; the test
`rotate.ll` (48 functions; rot_loop rotates an in-block value -- lesson
246) | sec. 3.21 |
| **From E3.12 (sec. 3.25):** the i16 loop class of sec. 8.1 (4..7,
 12..14 -> the SOB loop, E3.11) costs MORE than a chain in a leaf
 function: the counter is a CSR there (9 words for shl #4 against 4);
 by the clause of E3.12 ("the loop at n >= 4 is optional -- take what
 is more efficient") the chain would win through n = 6 (shl/sra) /
 n = 5 (srl); the variable srl i32 at +eis has no compact EIS form
 (a branch on n > 16 is needed -- the loop is used); the rotations
 i32/i64 and the two-operand funnel shifts stay generic | the loops /
 the generic decomposition | a small follow-up step (the table of sec.
 8.1 carries the customer's `"СОГЛАСОВАНО"` -- the user's decision); E4 (the
 rotations) | sec. 3.25 |
| **From E3.13 (sec. 3.26):** the table address is never materialized (the PIC form «mov #tbl,R; add Ridx,R; jmp @R» + the Wrapper consumers for a table -- E7); the jump-table thresholds are the LLVM defaults (4 entries, density 10 %; a target override is one call away -- the user's decision); the untied SHL16 pseudo can cost an extra mov + a CSR at -O2 where the source is dead (the preparation's probe `scale.ll`: 5 words against 3 for `add R,R`) -- the table jump avoids it by its own tied ASL_r; the i32/i64 switch at -O0 goes through the value diamond of E3.5 (correct, longer than the E3.4 chain: the builder's setcc is consumed by the i1 promotion before `lowerWideBrcond` can take it); bit-test lowering of sparse switches (BTST) | the table form of the spec / the LLVM defaults / the diamond at -O0 | E4 (candidates; the thresholds -- the user's decision); E7 (PIC) | sec. 3.26, sec. 7.4, sec. 9 |

### 4.6 History of the E1 and E2 plans (closed; details -- PDP11.md sec. 20 and git)

E1.1-E1.7 (2026-12-14, commit 27b1479eca6e): the MC layer -- the TD of the
base set + EIS/FIS/VM1, the hand-written assembler, the emitter, the
disassembler, fixups/relaxation/relocations, octal lexing, the local labels
`n$`, model-dependent forms; the results -- sec. 3.1-3.4.

E2 (2026-12-14..15; all the "expected pitfalls" were confirmed and are taken
into account in sec. 3.7 and sec. 5):
- **E2.1** 16722db8a3da -- the skeleton: TargetMachine/Subtarget/TTI/
  SelectionDAGInfo/AsmPrinter/MCInstLower, the library `LLVMPDP11CodeGen`;
  the test globals.ll.
- **E2.2** 6c3f989a6ee5 -- the machine layer: RegisterInfo/InstrInfo, the
  FrameLowering shell, the classes GR16*, pairs via RegisterTuples, the CSR
  sets of sec. 7.2.
- **E2.3** 2f7fca3c9c0f -- the CodeGen instructions + MCInstLower + ISel (ret,
  i16 arithmetic), the InstrMapping "CodeGenToMC", both pipelines; the tests
  ret, arith-i16.
- **E2.4** 37e9bde6a965 -- legalization and memory: Wrapper, cgmem/SelectAddr,
  MOV_rm/mr/im, spills, a minimal prologue; the tests load-store, consts,
  globals-access.
- **E2.5** c05d87cd85e0 -- branching: CMP/BIT/TST + Bcc, the SELECT_cg
  diamond, the stock BranchRelaxation; the tests branches, branch-relax.
- **E2.6** 94ac446a078a -- calls, returns, frame: CallingConv, LowerCall/...,
  the full prologue/epilogue (FP, CFI, naked, VLA), the octal asm output
  (printInt); the tests call, args-first, args-stack, frame, naked, musttail
  + the MC octal-output.s.
- **E2.7** 88a2c92d6110 -- finalization: +10 tests, 4 defects (sec. 3.6), the
  common UnreachableBlockElim bug, PDP11SystemLibrary, regression 1136/6789,
  the user's build.

---

## 6. Session control

- **Working documents (rule since 2026-12-17):** the files to read and to
  update are this one, `PDP11-STATE-EN.md`, and
  `llvm/lib/Target/PDP11/README-EN.md`; since 2026-12-23 also
  `PDP11-LESSONS-EN.md` (the lessons, moved out of this file by the user:
  new lessons are appended there, items 160+ -- E3.6). They are ASCII; the only non-ASCII
  characters are verbatim Russian fragments of the target's diagnostics,
  always inside backticks -- never use such lines as regex anchors. The
  Russian originals `PDP11-STATE.md` and `llvm/lib/Target/PDP11/README.md`
  are frozen (state of 2026-12-17, E3.3 done): read-only, for resolving
  ambiguities only; they are not updated and not patched. `PDP11.md` (the
  spec) stays Russian: a sec. 20 row per step is appended in Russian as
  before -- since 2026-12-18 with the `edit` tool (byte-exact on Cyrillic,
  sec. 5 item 127; the UTF-8 patchers `e26-patch.ps1` / `e33-patch2.ps1`
  remain as a fallback). Line endings as written: `PDP11-STATE-EN.md` --
  CRLF, `PDP11-LESSONS-EN.md` -- CRLF, `README-EN.md` -- LF, `PDP11.md` -- LF; in the target sources
  `PDP11ISelLowering.cpp`, `AsmParser/PDP11AsmParser.cpp` and
  `MCTargetDesc/PDP11InstPrinter.cpp` are CRLF in the working copy, the
  rest are LF (`MCTargetDesc/PDP11AsmBackend.cpp` is mixed); git has
  `core.autocrlf=true` (LF in the index), so check `git ls-files --eol`
  before editing and run `fixa-check.py <files>` after (it knows the CRLF
  list; a false "PROBLEMS FOUND" for an unlisted CRLF file means the list,
  not the file).
- **Script reference** (`R:\etc\temp\opencode\` -- keep; backup copies in
  `C:\Users\psk\AppData\Local\Temp\opencode\e31-backup-20261216\` (E3.1),
  `...\e32-backup-20261216\` (E3.2), `...\e33-backup-20261217\` (E3.3) and
  `...\e34-backup-20261222\` (E3.4) and
  `...\e35-backup-20261222\` (E3.5) and
  `...\e36-backup-20261223\` (E3.6);
  the steps' repro files `e26-*`, `e27-*`, `e31-*`, `e32-*`, `e33-*`,
  `e34-*`, `e35-*`, `e36-*` are
  temporary and can be cleaned up; `F:\etc\temp\opencode` -- the archive
  after the crash, read only):
  - `fbuild.cmd <targets>` -- control build (vcvars64 + cmake);
    `cfg-check.cmd` -- reconfiguration; `pdp11-cmake-check\bin\llvm-lit.cmd`
    -- lit.
  - `e27-llc.ps1` (Show-Asm/Show-Err -- llc on IR text, a dot-source
    function), `e27-lit.ps1 -Test <file>` (a single lit run with context).
  - `e26-patch.ps1 -Spec <file>` -- UTF-8 patcher: "@@@ path / old / === /
    new" (edits that contain Cyrillic -- a FALLBACK since 2026-12-18: the
    `edit` tool works on them, sec. 5 item 127).
  - `e27-user-replay.ps1 -Bin <bin> -Tag <name>` -- replay stand: phase 1
    -- all RUN lines of `CodeGen/PDP11` with the binaries of the build under
    test (FileCheck/not/split-file/diff -- the control infrastructure);
    phase 2 -- byte-for-byte against the control build (-O0/-O2 x both
    pipelines, asm and object via llvm-mc); rc = 1 on any difference.
    `e27-user-replay-dir.ps1 -Bin <bin> -Dir <dir|file> -Tag <name>` -- any
    lit directory. The stand scans RUN lines dynamically -- new tests are
    picked up automatically.
  - `headings.ps1 -Path <md>` -- numbered headings of an md file (the
    console mangles Cyrillic -- this script is for orientation only; read the
    text with the read tool).
  - `e31-sweep.ps1 [-Dir <dir>] [-Skip a.ll,b.ll]` -- all positive tests of
    a directory x {-O0,-O1,-O2} x {legacy,new-PM} with the verifier + the
    "double syntax check" at -O2 (asm -> llvm-mc -> object; the
    disassembler's output against the direct object). `e31-user-build.cmd`
    -- the user's build with the full set of targets and tools after a
    common-code change (632 steps at E3.1).
  - E3.2: `e32-user-build.cmd` -- the user's build for a "target code only"
    step (PDP11 libraries + llc + the stand's tools; ~34 steps);
    `e32-reg9.ps1 -Tag <log> [-Base <reference>]` -- the 9 paths with
    `--show-unsupported` and a comparison of the Unsupported list against
    the reference (its own name comparison prints base=0/now=0 and must not
    be trusted; use `e33-regcmp.ps1`); `e32-show.ps1 -Opt O0|O2 [-NewPm]
    [-Only <function>]` -- a test's asm without directives (for reading
    CHECK lines against it); `e32-dagdump.ps1` -- DAG sections
    (`-debug-only=isel`) into a file; `e32-utc-cross2.ps1` -- CHECK
    autogeneration with the tool plus a run (`PYTHONUTF8=1` is needed);
    `e32-fmt-added.ps1` -- clang-format stability of the added lines (it
    gives false alarms on whole files; use `e33-fmt.py`); probes
    `e32-probe*.ps1`.
  - E3.3: `e33-patch2.ps1 -Spec` -- regex patcher (ASCII anchors, modes
    A/B/R, an empty replacement = deletion; Cyrillic only in UTF-8 specs);
    `e33-gen.ps1 -Draft -Out` -- CHECK/OPT autogeneration with the tool plus
    a run; `e33-assemble.ps1 -Draft -Gen -Mir [-Obj] -Out` -- assembling a
    test from the draft, the autogeneration and MIR/OBJ snippets (`@@@
    function`); `e33-mktests.ps1` -- build and run i32/i64/i64-carry;
    `e33-lit1.ps1 -Test`, `e33-summary.ps1 -Log`, `e33-regcmp.ps1 -Base
    -Now` (Unsupported lists); `e33-mir1.ps1 -Test -Fns -Opt [-NewPm]` --
    MIR after ISel for the selected functions;
    `e33-mir.ps1`/`e33-dumps.ps1`/`e33-fn.ps1`/`e33-raw.ps1` -- dumps after
    every pass (-print-after-all) and a per-function breakdown;
    `e33-fc.ps1 -Test` -- FileCheck diagnostics of a single RUN line;
    `e33-scan-hazard.ps1 [-Opts]` -- scan for a "flag-setting instruction
    between the compare and the branch"; `e33-sim.py`/`e33-sim-naive.py`/
    `e33-carry-vec.py` -- the chain model; `e33-fmt.py --check|--apply`,
    `e33-cfdiff.cmd`, `e33-eol.ps1`; `e33-utc-check.ps1 -Test`; `runps.cmd`,
    `e33-lit.cmd` -- noise-free output; `e33-fndiff.ps1` -- asm comparison
    per function; reproducers of the E2.5 defect -- `e33-phi.ll`,
    `e33-sel.ll`, `e33-phi.ps1`; `en-check.ps1 -Check -InFile <file>` --
    ASCII/line statistics of a text file; `en-parity.ps1 -Ru <ru.md> -En <en.md>`
    -- a structural comparison with the Russian original (headings, code spans,
    numbers, lists); `en-heads.ps1`, `en-odd.ps1`. The `en-*` scripts serve the
    English documents.
  - The E2.5 fix (2026-12-17; backup -- `...\e25fix-backup-20261217\`):
    `e25fix-asmcmp.py` -- the asm of every test against the outputs of the
    previous control build saved by the replay stand
    (`e27-replay-<tag>\*.ctl.s`), per function (96 variants: 90 identical,
    3 functions differ); `e25fix-fncmp.py --test --prefix --fn` -- one
    function of a test against its pinned CHECK/OPT lines (a unified diff);
    `e25fix-repin.py --test --fn --prefix [--dry]` -- re-pin ONE function of
    a test from `update_llc_test_checks.py` (the rest of the file, incl.
    the MIR/OBJ lines, is not touched; the regenerated RUN lines are run
    first); `e25fix-negctl.ps1 -Bin` -- a negative control: the RUN lines
    of `cmp-branch.ll` on ANOTHER build (the E3.3 one fails 9 of 14);
    `e25fix-mir.ps1 -In -Stop -Fns` -- the MIR after a pass for the selected
    functions (a YAML dump); `e25fix-extra.ps1 [-Dir] [-Pattern]` -- the
    debug-info probe (44 files of `DebugInfo/X86/dbg*` x -O0/-O2 x both
    pipelines: 127 compiled / 36 honest refusals / 13 not ours, the same
    before and after); `e25fix-show.ps1` -- the asm of selected functions
    of an .ll; probes `e25fix-hoist.ll` (the false alarm of HoistCommonCode),
    `e25fix-sel32*.ll` (defect (a) -- fixed later, sec. 3.12); `e25fix-fmtfile.py --file
    [--apply]` -- a whole-file clang-format, byte-exact; `e25fix-patch.py`
    -- an exact-text UTF-8 patcher with the spec format of `e26-patch.ps1`
    (in Python; convenient for ASCII anchors taken from `read`, keeps the
    EOL); `e25fix-cyrcheck.py` -- a sanity check of the sources after
    patching/formatting (the lines with Cyrillic against HEAD,
    U+FFFD/NUL/BOM); `e25fix-ins2.py` (insert a block after an anchor-regex
    line) and `e25fix-replines.py` (replace a run of lines) -- for these
    documents.
  - The fix of defect (a) (2026-12-18; backup --
    `...\fixa-backup-20261218\`): `fixa-probe.py --in <probe.ll>
    [--levels O0,O1,O2,O3] [--asm] [--out]` -- a probe .ll split per
    function, each compiled at several levels x both pipelines (rc + the
    collapsed error); `fixa-probe1.ll` / `fixa-probe2.ll` -- the shapes of
    "add FI, imm" as a value (a negative: on the E2.5-fix code the single-
    use shapes crash at -O0..-O3); `fixa-show.py --in --fn a,b --levels
    --pms --stages isel,peilist,asm` -- the MIR after ISel / after PEI /
    the asm of the selected functions (counts the ADDframes without a
    frame index); `fixa-dump.py --in --what isel,asm,obj` -- per-function
    MIR after ISel, the asm and the objdump of a whole test (for writing
    checks); `fixa-gen.py --test` -- the CHECK/OPT lines by
    `update_llc_test_checks.py`, the `-stop-after` RUN lines hidden and
    restored; `fixa-lit.ps1 -Test [-V]` -- one lit test (the log is
    `fixa-lit.log`); `fixa-ext.ps1 -Tag` -- the extended run;
    `fixa-reg9.log` / `fixa-reg-base.log` -- the 9 paths (the baseline of
    that step; the current one is `fixb-reg9.log`); `fixa-asmcmp.py` -- the asm of all the tests against the
    outputs of the E2.5-fix control build (`e27-replay-e25fix\*.ctl.s`);
    `fixa-fndiff.py <a.s> <b.s> ...` -- a per-function diff of asm files;
    the negative control -- `e25fix-negctl.ps1 -Bin ... -Test ...`;
    `fixa-edittest-setup.py` / `fixa-edittest-verify.py` + the folder
    `fixa-edittest\` -- the experiment on the `edit` tool;
    `fixa-check.py <files>` -- the byte check after edits (strict UTF-8,
    BOM/NUL/U+FFFD, the EOL style, every line outside the hunks
    byte-identical to HEAD); `fixa-user-build.log` and `e27-replay-fixa\` --
    the user's build and its replay outputs (the asm baseline for the next
    step).
  - The fix of defect (b) (2026-12-18; backup --
    `...\fixb-backup-20261218\`): `fixb-run.py [--triple T] [--levels]
    O0,O1,O2,O3] [--pms default,legacy,new] [--ver] [--args "-x"] [--out
    <prefix>] [--kinds] <file.ll>` -- llc with the captured output, rc +
    the kinds of diagnostics; `fixb-mir.py --in <file> [--levels] [--pms]
    [--stop-after <pass> | --run-pass a,b] [--out <prefix>] [--grep
    <regex>]` -- the MIR after a pass: every block header WITH its
    attributes and every instruction; `fixb-err.py`, `fixb-stack.py`,
    `fixb-fixb.py`, `fixb-outgrep.py` -- the whole stderr / only the "Stack
    dump" section / only the instrumentation lines / the stdout lines by a
    regex; `fixb-bisect.ps1 -In <ll> -Passes "a,b,..." [-Ver]` -- a
    bisection by `-stop-after`; `fixb-passes.py --mir <mir> --sets "a,b|c"`
    -- `-p "machine-function(...)"` on MIR (new PM); `fixb-fc.py`,
    `fixb-fctest.py` -- FileCheck diagnostics / the semantics of its
    patterns; `fixb-asmcmp.py` -- the asm of all the tests against
    `e27-replay-fixa\*.ctl.s`; `fixb-extra.py` -- the debug-info probe with
    a classification of the failures; `fixb-instrument.diff` -- the
    temporary instrumentation of the common code (reverted); probes
    `fixb-probe1.ll` (the shapes of (b)), `fixb-probe2.ll` (the reach of
    (c): `r4_i16_plain` is the minimal reproducer), `fixb-probe3.ll` /
    `fixb-probe6.ll` (VLA), `fixb-probe4.ll` (the octal false alarm),
    `fixb-probe-msp430*.ll`; logs `fixb-reg9.log` (the new baseline),
    `fixb-ext.log`, `fixb-lit-cg.log`, `fixb-user-build.log`;
    `e27-replay-fixb\` -- the replay outputs (the asm baseline for the next
    step).
  - The preparation and the fix of defect (c) (2026-12-21; the directory
    `R:\etc\temp\opencode\fixc\`): `fixc-notes.md` -- the record of the
    preparation and the plan of the fix session; `fixc-patch.diff` -- the
    APPLIED patch (the backport of the upstream PR #238888: 7 regions of
    `MachineSink.cpp`, +9/-20; the superseded erase-site alternative kept
    in it for the record); `fixc-user-build.cmd` -- the user's build WITH
    LLVMCodeGen (= e32-user-build.cmd + the common library; for a
    common-code step); probes `fixc-probe.ll` (the minimal reproducer),
    `fixc-probe-i386.ll` / `-x8664.ll` / `-msp430.ll` (the same shape on
    the other targets of the build -- do not fire);
    `fixc-sink-pre.log` (the pre-fix baseline of the 4 X86 machine-sink
    tests, 4/4); `fixc-build.log` / `fixc-user-build.log` (0 warnings, 0
    errors each); `fixc-lit-cg.log` (33/33), `fixc-lit-x86.log` (5/5); the
    regression logs -- `R:\etc\temp\opencode\fixc-reg9.log` (the new
    baseline for the 9 paths), `fixc-ext.log`; `e27-replay-fixc\` -- the
    replay outputs (the asm baseline for the next step); the upstream
    snapshots (`upstream-MachineSink.cpp`, `upstream-setuge.ll`,
    `upstream-commits.json`, `upstream-pr238888-files.json`) -- lesson 139.
  - E3.1 probes (2026-12-16; they live in `R:\etc\temp\opencode` and in the
    backup copy, sec. 1): `e31-classify.ps1 [-Mode classify|cpp|verify
    -SetFile <f>]` -- classification of `DefaultRuntimeLibcallImpls` into
    KEEP/opt-out by the E3.1 rules (input -- `e31-default-table-a.txt`);
    `e31-default-table.ps1` -- the table "td record / function name /
    RTLIB::Libcall" from the control build's `RuntimeLibcalls.inc` (Lanai =
    Default); `e31-decode-bitset.ps1 -Arch <arch> [-Names]` -- decoding of
    the `SystemAvailableImpls` target block of the .inc (a check of the td
    change: `-Arch pdp11` after generation); `e31-gen.ps1 -Spec <spec>
    -OutDir <dir>` -- one .ll per `;;; name` section of the spec;
    `e31-run.ps1 -Dir <dir> [-Opt O2] [-NewPm] [-Asm] [-Only <part of the
    name>]` -- a run of the control build's llc over a directory (rc + the
    collapsed error / the asm body).
  - E3.4 (2026-12-22; the directory `R:\etc\temp\opencode\e34\`):
    `e34-cycle.ps1 -Test <t> -Add <add-file> [-ExpRun]` -- the regeneration
    cycle of a test with hand-written lines (HEAD bytes + the add-file +
    `e34-gen.py` = `fixa-gen.py` + the layout cleanup; prints the number
    of hunks/removed lines -- must be additive only); the add-files
    `e34-i32-add.ll`, `e34-i64-add.ll` -- the source of truth of the new
    sections (IR, comments, MIR/EXP lines); `e34-chains.py <t> <0|2>
    <pass> <fn...>` -- a compact dump of the compare chains with the IR
    names of the branch targets; `e34-verify.py <t> <add-file> <0|2> <pass>
    <prefix>` -- a cross-check of the branch ORDER of the hand-written MIR/
    EXP blocks against the real dump; `e34-sim.py <t> [-O 0|2] [-Rand N]
    [fn...]` -- EXECUTION of the object code of the new functions (the
    listing of llvm-objdump is run by a small simulator; the flags follow
    the spec sec. 1.3; the reference table = the IR semantics; REF for i32,
    REF64 for i64; `jsr` to an outside symbol = an external call with a
    counter); `e34-asmcmp.py [--old <replay dir>]` -- the asm of every test
    against the saved replay outputs with a classification of the
    differing functions (new / gone / changed in both); `e34-dump.ps1` --
    the MIR of one function; `e34-progress.md` -- the operational record of
    the step (the final design; the sections "THE DESIGN" of
    `e34-notes.md` are superseded by it); probes `e34-probe1..6.ll` (the
    last one: select over an icmp i32 -- the generic tree).
   - E3.5 (2026-12-22; the directory `R:\etc\temp\opencode\e35\`):
    `e35-plan.md` -- the preparation record (the facts F1-F7 with the
    DAG anchors, the final design D1-D6, the edits by file, the tests,
    the verification recipe V1-V12, the fixation checklist; read FIRST);
    `e35-draft-lowering.cpp` / `e35-td-draft.td` (+ `e35-mktd2.py`, the
    generator of the profiles and the 12 pseudos) -- the drafts;
    `e35-apply-td.py`, `e35-apply-k11.py` (+ the text pieces
    `e35-k11a..d.txt`), `e35-fixi32.py`, `e35-fixi64.py`,
    `e35-expblocks.py <add> <test> [--regen]`, `e35-headers.py` -- the
    scripts that applied the drafts and fixed the hand-written lines to
    the real output; `e35-cycle.ps1` / `e35-gen.py` (the E3.4 cycle with
    the e35 paths; the EXP RUN lines already exist in the tests); the
    add-files `e35-i32-add.ll`, `e35-i64-add.ll`,
    `e35-libcalls-add.ll`, the new file `e35-i32-pass.ll`;
    `e35-verify.py` (as `e34-verify.py`; BIT tests are compares);
    `e35-sim.py <t> [-O 0|2] [-Rand N] [fn...]` -- the execution with a
    spec per function (argument types, result kind, reference); probes
    `e35-probe1/2.ll` + `e35-rcmatrix.py [--ctl] [--out f]` -- the rc
    matrix of every consumer shape (236 runs; BEFORE: 164 failures --
    the negative control; AFTER: 4, only `store i1`); `e35-dag.py` (the
    DAG stages of the Debug build per function); `e35-shiftprobe.ll` --
    the shapes that the hook `shouldAvoidTransformToShift` protects;
    `e35-regall.ps1` -- the regression recipe V4-V8 in one run (the log
    `e35-regall.log`); `e35-asmcmp.py --old e27-replay-e34`;
    `e35-progress.md` -- the operational record of the step.
    - E3.6 (2026-12-23; the directory `R:\etc\temp\opencode\e36\`):
     `e36-plan.md` -- the preparation record (the facts F1-F18, the design
     D1-D8, the edits by file, the tests, the recipe V1-V9, the fixation
     checklist, the decision points; read FIRST) and `e36-progress.md` --
     the OPERATIONAL record of the implementation (the journal J1-J13, the
     deviations D-1..D-8; where they differ, the progress wins);
     `e36-apply.py` -- THE SOURCE OF TRUTH of the six code edits (the tree
     = HEAD + this script; `e36-sync.py [--go]` rebuilds the six files from
     HEAD with it and overwrites only files that are its own output);
     `e36-fixcomments.py`, `e36-gen.py`, `e36-decorate.py` -- the chain
     that builds the four new tests from the drafts `e36-{byte-ops,i8,
     sext-zext,i1}.ll` (ONE driver: `e36-mktests.py`); `e36-litfail.py` --
     the negative control of lesson 147 (a deliberately broken line per
     deliberate block must fail lit BY ITS OWN directive; the tolerant lines
     of hi_tbyte against synthetic inputs); `e36-asmall.py` -- the compact
     asm of every function of a test at -O0/-O2 for reading;
     `e36-sim.py <t> [-O 0|2] [-Rand N] [fn...]` -- the execution with byte
     memory and MOVB (`e36-sim-movb-test.py` -- its MOVB self-test);
     `e36-probe1.ll` + `e36-rcmatrix.py [--ctl] [--out f] [--asm dir]` -- the
     rc matrix of every i8/i1 shape (121 functions, 484 runs; BEFORE: 264
     failures -- the negative control `e36-rc-BEFORE.txt`; AFTER: 0);
     `e36-dag.py` (the DAG stages of the Debug build per function; the
     summaries `e36-dag-BEFORE.txt`, `e36-dag-AFTER\summary.txt`);
     `e36-tdtest2.py` / `e36-tdgen.py` / `e36-syntax2.py` -- a TableGen
     draft and a /Zs compile on COPIES before the tree is touched;
     `e36-regall.ps1` (the log `e36-regall.log`);
     `e36-asmcmp.py --old e27-replay-e35`; `e36-backup.ps1`;
     `e36-edit-libcalls.py`, `e36-edit-tests.py`, `e36-edit-aox.py` -- the
     edits of the existing tests; `e36-assert.py` / `e36-assert2.py` +
     `e36-assert\v.ll` -- the reproducer of the GENERIC assert of the Debug
     build (sec. 3.18, upstream candidate No. 7).
   - E3.7 (2026-12-24; the directory `R:\etc\temp\opencode\e37\`):
     `e37-plan.md` -- the preparation record (the facts F1-F24, the design
     D1-D8, the edits T1-T9/X1-X7, the recipe V0-V10, the fixation
     checklist, the decision points P1-P7; read FIRST) and
     `e37-progress.md` -- the operational record of BOTH sessions (the
     journal, the deviations; where the two differ, the progress wins);
     `e37-apply.py` -- THE SOURCE OF TRUTH of the 17 file edits (10
     target files, 6 existing tests, 1 new MC test; the anchor check
     writes nothing without --go) + `e37-sync.py [--go]` (rebuilds the
     17 files from HEAD and overwrites only its own outputs; apply-head\
     = the recorded applied state) + the diffs `e37-apply.diff` /
     `e37-apply-tree.diff`; `e37-mkpriv.py` + `priv\bin\` + `priv-root\`
     -- the PRIVATE build from copies (24 TUs, ~18 s; the whole step
     rehearsed before the tree was touched); `e37-probe1.ll` +
     `e37-rcmatrix.py [--ctl] [--feat] [--out] [--asm]` +
     `e37-scanmul.py` + `e37-defaultcmp.py` -- the probe matrix (58
     functions x 4 runs; BEFORE/AFTER/CTL dirs) + `e37-asmall.py` (the
     compact asm of one function); `e37-order-probe.s` -- the proof of
     the E1 EIS-order defect; the drafts `e37-{mul-eis,mul-noeis,
     cpu-vm1g-mul}.ll` + `e37-mktests.py` (the driver: the drafts ->
     `e37-gen.py` -> `e37-decorate.py`; a regeneration ALWAYS starts
     from the drafts) + `e37-stage\` (the staged copies) +
     `e37-stagecmp.py` (the regeneration must be byte-identical, 3/3) +
     `e37-litfail.py --tree` (the negative control of the deliberate
     lines: 35 broken-line cases + 4 synthetic FLAGS inputs) +
     `e37-sim.py` (the executable check: a layer over e36-sim.py -- MUL,
     the wide libcalls, run(); 206 060 cases, 0 mismatches; run
     SEQUENTIALLY, it shares its temp object names) + `e37-sweep.py`;
     `e37-regall.ps1` (V5a-g in one run) + `e37-regv.ps1` (the PASS
     names with lit -v; the base `R:\etc\temp\opencode\e37v-base.log`,
     taken on the E3.6 code) + `e37-asmcmp.py` + `e37-fixacheck.cmd` +
     `e37-backup.ps1` + `e37-append-row.py` (the PDP11.md sec. 20 row);
     the logs `e37-regall.log`, `e37-user-replay.log`, `e37-sim-*.log`.
    - E3.8 (2026-12-24/25; the directory `R:\etc\temp\opencode\e38\`):
      `e38-plan.md` (the preparation record: the facts F1-F26, the
      design D1-D8, the recipe V0-V10, the decision points P1-P7;
      read FIRST) and `e38-progress.md` (the operational record of
      BOTH sessions; where the two differ, the progress wins);
      `e38-apply.py` + the spec modules
      `e38-x-{regtd,td,lowerh,lower,isel,instr,mc,unsup}.py` -- THE
      SOURCE OF TRUTH of the 9 file edits (+567/-56; the anchor check
      writes nothing without --go) + THE SECOND DRIVER `e38-renum.py`
      (the MIR-pinned Bcc_cg opcodes of five old tests, +2, one-pass
      regex with per-file count anchors) + `e38-sync.py [--go]` (14
      files: the tree = HEAD + both drivers; apply-head\ = the
      recorded applied state) + the diffs `e38-apply.diff` /
      `e38-renum-tree.diff`; `e38-mkpriv.py` + `priv\bin\` (the
      private rehearsal build, 24 TUs, 0 warnings -- the whole step
      rehearsed before the tree was touched); `e38-probe1.ll` (58
      functions) + `e38-rcmatrix.py` + `e38-defaultcmp.py` +
      `e38-changed.py` + `e38-oldcmp.py` (the asm identity of the
      old tests in every variant of their own RUN lines; NOTE: it
      SKIPS the -stop-after MIR lines -- the control lit is the only
      complete check, lesson 214) + `e38-o13.py` (-O1/-O3); the
      drafts `e38-{mul-pair,mul-overflow}.ll` + `e38-mktests.py` (the
      generator chain e38-gen.py + e38-decorate.py; a regeneration
      ALWAYS starts from the drafts) + `e38-stage\` +
      `e38-stagecmp.py` (2/2 byte-identical) + `e38-litfail.py
      --tree` (17 broken-line cases) + `e38-sweep.py`; `e38-sim.py`
      (the executable check: the 32-bit MUL over a pair added to the
      machine layer; 206 098 cases, 0 mismatches; run SEQUENTIALLY --
      the shared temp objects; --ctl/--bin name the tools
      explicitly); `e38-regall.ps1` (V5a-g; the sweep/hazard
      expectations updated: mul-overflow.ll joined their diagnostic
      skip lists -- the file is +eis-only) + `e38-regv.ps1` (the PASS
      names; the base `e38v-base.log`, 1097 names) + `e38-asmcmp.py`
      (140/140) + `e38-fixacheck.cmd` (the 14 edited files) +
      `e38-backup.ps1` + `e38-append-row.py` (the PDP11.md sec. 20
      row) + `e38-mkreg.py` (the derivation of the regression tools
      from the E3.7 ones, re-runnable and deterministic); the logs
      `e38-regall.log`, `e38-user-replay.log`, `e38-sim-*.log`.
    - E3.9 (2026-12-25; the directory `R:\etc\temp\opencode\e39\`):
      `e39-plan.md` (the preparation record: the facts F1-F18, the
      decision points P1-P7, the design D1-D10, the recipe V0-V10 --
      read FIRST; its AMENDMENTS A1-A7 = the late corrections of the
      preparation + the one deviation of the implementation session)
      and `e39-progress.md` (the operational record); `e39-apply.py`
      + the spec modules `e39-x-{regtd,itd,eistd,td,lowerh,lower,
      isel,instr,mc,libcalls}.py` -- THE SOURCE OF TRUTH of the 10
      file edits (+409/-38; --variant T|S, the anchors write nothing
      without --go) + THE SECOND DRIVER `e39-renum.py` (seven old
      tests, the Bcc_cg pins +2, 113 pins) + `e39-sync.py [--go]` (18
      files; it never writes the two new tests) + the diffs
      `e39-apply-tree.diff` / `e39-renum-tree.diff`;
      `e39\ctl38\bin\` -- THE PRESERVED E3.8 TOOLS (llc,
      llvm-mc, llvm-objdump): the --old side of `e39-oldcmp.py`
      after the control build has been rebuilt (lesson 226);
      `e39-mkpriv.py` (+ `--variant`): the private rehearsal build
      (24 TUs, 0 warnings); `e39-probe1.ll` (158 probes, generated by
      `e39-mkprobe.py`) + `e39-probe-vla.ll` (the VLA miscompile
      evidence) + `e39-rcmatrix.py` / `e39-defaultcmp.py` /
      `e39-changed.py` / `e39-oldcmp.py` / `e39-o13.py` /
      `e39-asmshow.py`; the BEFORE/AFTER asm dirs `e39-asm-before-*`
      / `e39-asm-T-*` and the expectation lists
      `e39-changed-T-*.txt` (NOTE: the two rehearsal captures are
      TRUNCATED by one line -- the PowerShell `>` of that session; the
      missing line is the expected «only after: ... d_rembrc
      d_remeqc ureqc»); the drafts `e39-{div-eis,udiv}.ll` (the
      loads from globals carry the NATURAL alignment -- the upstream
      candidate No. 7 is avoided, sec. 3.18) + `e39-mktests.py` ->
      `e39-gen.py` -> `e39-decorate.py` + `e39-stage\` +
      `e39-stagecmp.py` (2/2 byte-identical; div-eis.ll 58546 bytes,
      OBJ=15 -- the relaxed-order lines, see the header comment of the
      file) + `e39-litfail.py --tree` (25 cases) + `e39-sim.py` (the DIV /
      SXT model; run SEQUENTIALLY) + `e39-sweep.py` +
      `e39-runall.py` (the rehearsal lit: every RUN line of every
      test on a COPY, MIR lines included) + `rehearsal\` (the
      renumbered copy); `e39-regall.ps1` (V5a-g; its log
      e39-regall.log) + `e39-regv.ps1` (the PASS names; the base
      `e39v-base.log` = the E3.8 names) + `e39-asmcmp.py` (144/144)
      + `e39-fixacheck.cmd` / `e39-fixacheck-renum.cmd` +
      `e39-eolcheck.py` + `e39-backup.ps1` + `e39-append-row.py` (the
      PDP11.md sec. 20 row; the row text -- `e39-pdp11md-row.txt`).
    - E3.9b (2026-12-25; the directory `R:\etc\temp\opencode\e39b\`):
      `e39b-plan.md` (the preparation record: the facts F, the decisions
      D, the recipe V -- read FIRST) and `e39b-progress.md` (the
      operational record: the design history in three attempts, V1b-V10);
      `e39b-apply.py` -- THE SOURCE OF TRUTH of the 4 file edits (+354/-3;
      the anchors write nothing without --go) + `e39b-sync.py` (the dry
      run of the patcher against the tree: "ALL SAME") +
      `e39b-eolfix.py` (after `git checkout --`: the EOL style of the
      working copies, lesson 235) + `e39b-dump.py` / `e39b-dumpstate*.py`
      (the repr() anchors); THE SCANNERS: `e39b-scanseq.py` (the MIR
      after ISel) + `e39b-scanasm.py` (the final asm) +
      `e39b-scanall.ps1 [-Old]` (the criterion of the step, sec. 1) +
      `e39b-v2.ps1 [-Old]` (the probes 2/3/4/5 x -O0/-O1/-O2 x both
      pipelines) + `e39b-trace.py` (the per-pass MIR body of one
      function); the probes `probe2.ll` (the evidence shape),
      `probe3.ll`, `probe4.ll` (the N-class), `probe5.ll` (24 shapes, one
      per case of the rule), `probe-i386*.ll` (the upstream: 5/5 right);
      THE TEST: `e39b-stage\vla-call.src.ll` (the header, the RUN lines,
      the IR) -> `e39b-mktest.py` -> `e39b-stage\vla-call.ll` (92955
      bytes; CHECK=534 OPT=474 EIS=442 OBJ=551 MIR=157; both pipelines
      byte-identical) + `e39b-show.py` (the check blocks of one function)
      + `e39b-litfail.py [--tree] [--old]` (25 cases; --old: the unbroken
      test on the E3.9 tools must be red); THE SIMULATOR: `e39b-sim.py`
      (a layer over e39-sim.py; --old / --bin; run SEQUENTIALLY); THE
      REGRESSION: `e39b-regall.ps1` (V5a-h; its log `e39b-regall.log`);
      `e39b\ctl39\bin\` -- THE PRESERVED E3.9 TOOLS (llc, llvm-mc,
      llvm-objdump): the --old side of the step; `e39b-fixacheck.cmd` (the
      4 edited files) + `e39b-backup.ps1` + `e39b-append-row.py` (the
      PDP11.md sec. 20 row; the row text -- `e39b-pdp11md-row.txt`).
    - E3.10 (2026-12-26; the directory `R:\etc\temp\opencode\e310\`):
      `e310-plan.md` (the preparation record: the facts F, the decisions
      D, the design per file, the code sketches, the recipe V -- read
      FIRST) and `e310-progress.md` (the operational journal);
      `e310-apply.py` -- THE SOURCE OF TRUTH of the 9 source-file edits
      (+655/-71; the anchors write nothing without --go);
      `e310-seq.py` -- THE TABLE of the sequences (the C++ mirrors it)
      + `e310-mkselftest.py` (the self-test on naked functions);
      `e310-sim.py` (a layer over e39b-sim.py: the sequences + the SPEC
      of the three new tests; --old / --bin / --feat; run SEQUENTIALLY);
      `e310-before.py` / `e310-after.py` (the BEFORE/AFTER stands
      `e310\before\`, `e310\after\` and the function-by-function
      comparison: `e310-after-diff.txt`); `e310-updold.py` (the blocks
      of the changed functions of the old tests, regenerated from the
      real dumps) + `e310-mktest.py` (the three new tests from
      `stage\*.src.ll`) + `e310-renum.py` (the Bcc_cg pins +7: 110
      pins); `e310-scan-hazard-all.ps1` (the E3.10 edition of the hazard
      scanner) + `e310-regall.ps1` (V8a-h; its log `e310-regall.log`) +
      `e310-litfail.py [--old]` (24 cases); `e310\ctl39b\bin\` -- THE
      PRESERVED E3.9b TOOLS (llc, llvm-mc, llvm-objdump): the --old side;
      `e310-fixstate.py` (the fixation of the state documents) +
      `e310-lessons.txt` / `e310-pdp11md-row.txt` (their texts) +
      `e310-fixacheck.cmd` + `e310-backup.ps1`.
    - E3.11 (2026-12-28/29; the directory `R:\etc\temp\opencode\e311\`):
      `e311-plan.md` (the preparation record: the facts F1-F15, the
      decisions D1-D13, the design per file, the code sketches, the
      recipe V0-V11, the pitfalls, the questions for the user) and
      `e311-progress.md` (the operational journal: THE DESIGN CORRECTION
      and the results V0-V11 are there); `e311-apply.py` -- THE SOURCE OF
      TRUTH of the 14 source-file edits (+687/-105; the edits by LINE
      NUMBERS of HEAD with ASCII signatures; the anchors write nothing
      without --go) + the new file `PDP11FormSOB.cpp` written directly;
      `e311-seq.py` -- THE TABLE of the sequences (the C++ mirrors it)
      + `e311-mkselftest.py` (48 sequences on naked functions);
      `e311-sim.py` (a layer over e310-sim.py: SOB, the pair ASHC, the
      pools "n" 0..15 / "r"; the SPEC of the tests; --old / --bin /
      --feat; the tool choice is applied AFTER the chain is loaded --
      the e39b layer silently overrode it before, lesson 262) +
      `e311-sim-noloop.py` (the option -pdp11-shift-loops=false goes to
      llc only) + `e311-sim-pr.py` (the probe driver) + `e311-v6sim.py`
      (the simulator on all the changed tests, both CPUs x -O0/-O2 ->
      `e311-v6-sim.log`); `e311-matrix.py` (the per-function signature
      matrix of `probe\probe1.ll`; `probe1-AFTER*.txt`); `e311-before.py`
      / `e311-after.py` (the BEFORE/AFTER stands `e311\before\`,
      `e311\after\`: 312 changed triples = exactly the BEFORE list; the
      "regressions" it reports for E3.11 are the expected artifacts --
      gepvar new, viaptr renumbered .LBB4 -> .LBB5, the new tests absent
      from the BEFORE stand); `e311-mktest.py` (the three new tests +
      rotate.ll + the two shift-const-* from `stage\*.src.ll`; the CFG
      MIR form) + `e311-mkstage2.py` (the stage copies of the shift-const
      tests) + `e311-updold.py` (i8.ll, cpu-vm1g-mul.ll) + `e311-mkmir.py`
      (shift-sob-form.mir) + `e311-renum.py` (the Bcc_cg pins +3: 114
      pins) + `e311-blocks.py` (prints check blocks: the helper for the
      litfail cases); `e311-scan-hazard-all.ps1` (the E3.11 edition: the
      rules (1)..(7b); -Dir for the controls `probe\hazardctl`,
      `probe\hazardctl2`) + `e311-regall.ps1` (V8a-h; its log
      `e311-regall.log`) + `e311-litfail.py [--old]` (35 cases) +
      `e311-userdirect.py` (the direct compiles on the user's build);
      `e311\ctl310\bin\` -- THE PRESERVED E3.10 TOOLS (llc, llvm-mc,
      llvm-objdump): the --old side; `e311-fixstate.py` (the fixation)
      + `e311-fixacheck.cmd` + `e311-backup.ps1`. LESSONS of the step:
      253-268.
    - E3.12 (2026-12-30/31; the directory `R:\etc\temp\opencode\e312\`):
      `e312-plan.md` (the preparation record: the facts F1-F14, the
      decisions D1-D13, the design per file, the code sketches, the
      recipe V0-V11, the pitfalls, the questions for the user) and
      `e312-progress.md` (the operational journal: the customer's clause
      D4' and the findings (a)..(f) of the implementation, the results
      V0-V11 are there); `e312-apply.py` -- THE SOURCE OF TRUTH of the 8
      source-file edits (+707/-64; ANCHOR-EXACT texts, every anchor once;
      `--dir <copy>` for a dry run) + `e312-eol.py` (the EOL styles after
      "git checkout --") + `e312-reapply.ps1` (revert + eol + apply +
      rebuild -- after every fix of the patcher) + `e312-sync.py` /
      `e312-sync2.py` (the patcher on a fresh HEAD copy == the tree; the
      new tests == a fresh generation; the sections == the stage texts);
      `e312-table.py` -- THE TABLE of the test functions (the IR + the
      simulator SPEC; the amount type "n" 0..31 for i32, "N" 0..63 for
      i64) + `e312-mkstage.py` (the stage sources with the Russian
      headers) + `e312-mktest.py --tree` (the two new tests from the
      real dumps; the stage section texts; writes into the tree ONLY with
      --tree) + `e312-mksection.py` (the sections -> i32.ll / i64.ll) +
      `e312-updold.py` (the blocks of sext-zext.ll, shift-const-noeis.ll,
      mul-pair.ll) + `e312-renum.py` (the Bcc_cg pins +1: 267 pins in 12
      files incl. the MIR INPUT of shift-sob-form.mir) + `e312-tdcheck.py`
      (the private TableGen run of the preparation: 13 opcodes);
      `e312-seq.py` (the table of the 65 sequences; the EIS variable srl
      draft is documented as WRONG for n > 16 and refused) +
      `e312-mkselftest.py` (51 + 14 naked functions) + `e312-sim.py` (a
      layer over e311-sim.py: the types "64"/"N"/"n", the SPEC from the
      table + libcalls.ll; --old / --bin / --feat) + `e312-simall.py` (the
      simulator on N files x 4 configurations -> a log) + `e312-probe.py`
      (the probes probe1..probe3 x 4 configurations, the bodies with the
      word counts); `e312-before.py` / `e312-after.py` (the BEFORE/AFTER
      stands `e312\before\`, `e312\after\`: 84 changed triples = exactly
      the BEFORE list; its "regressions" after V5 are the expected
      artifacts -- the 184 section functions x 8 ONLY-AFTER and the 16
      MISSING variants of the two new tests); `e312-scan-hazard-all.ps1`
      (the E3.12 edition: the rule (6) extended; -Dir for the controls
      `e311\probe\hazardctl`, `hazardctl2`, `e312\probe\hazardctl3`) +
      `e312-regall.ps1` (V8a-h; its log `e312-regall.log`; NOTE its
      asmcmp expectation "16" is the E3.11 number -- with the sections it
      is 24 changed (test, variant) pairs) + `e312-litfail.py [--old]`
      (42 cases; `grab()` takes the spill-comment lines verbatim) +
      `e312-userdirect.py` (the direct compiles on the user's build);
      `e312\ctl311\bin\` -- THE PRESERVED E3.11 TOOLS (llc, llvm-mc,
      llvm-objdump): the --old side; `e312-fixstate.py` (the fixation)
      + `e312-fixacheck.cmd` + `e312-backup.ps1`. LESSONS of the step:
      269-281.
     - E3.13 (2026-12-31/01-01; the directory `R:\etc\temp\opencode\e313\`):
       `e313-plan.md` (the preparation record: the facts P1-P8, the design
       D1-D8, the exact edits, the tests, the simulator, V0-V8, the risks
       R1-R8) and `e313-progress.md` (the operational journal: V0-V7 of the
       implementation, the defect of the diamond fall-through and its fix);
       `e313-apply.py` -- THE SOURCE OF TRUTH of the 9 file edits (7
       sources + switch.ll + unsupported.ll, +237/-70; ANCHOR-EXACT texts,
       every anchor once; the DECLARED EOL per file -- CRLF_FILES;
       `--dir <copy>` for a dry run) + `e313-reapply.ps1` (git checkout of
       the 9 files + the patcher + the build -- after every fix of the
       patcher); `e313-enum.py` / `e313-enumcmp.py` (the opcode enum from
       the build's GenInstrInfo.inc: BR_JT=416, JMP_JT=457, JMP_r=459);
       `e313-probe.py` (the V2 probes: the P2 shapes + `probe\risk\*`
       x -O0/-O2 x both pipelines with the verifier -> `probe\probe-v2.txt`)
       + `e313-probe-jt.py` / `e313-probe-ms.py` (the preparation's P2);
       `e313-tdcheck.py` (the private TableGen run of the preparation);
       `e313-table.py` -- THE TABLE of the 25 test functions (the IR + the
       simulator SPEC; the index type "i", the restricted "r" 0..7 for
       the unreachable default) + `e313-mkstage.py` (the stage source with
       the Russian header) + `e313-mktest.py --tree` (the new test from the
       real dumps: CHECK/OPT/EIS/OBJ/RELOC/MIR/MIR0/EXP, the .LtmpN
       captures; writes into the tree ONLY with --tree) +
       `e313-runrun.py` (the RUN lines of a rehearsal file outside lit;
       the diff emulated) + `e313-mkselftest.py` (6 naked functions with
       a .word table in .rodata) + `e313-sim.py` (a layer over e312-sim.py:
       the relocations of the new forms resolved into the listing, the
       .rodata image + .rela.rodata at ROBASE 0x6000, jmp @Rn / jmp @d(Rn)
       = the effective address, the mode 7 in locate; --old / --bin /
       --feat) + `e313-simall.py` (N files x 4 configurations -> a log) +
       `e313-litfail.py [--old]` (19 cases; the E3.12 tools: 14/14 red) +
       `e313-regall.ps1` (V5d-h; its log `e313-regall.log`) +
       `e313-userdirect.py` (the direct compiles on the user's build) +
       `e313-fixacheck.cmd`; `e313\ctl312\bin\` -- THE PRESERVED E3.12
       TOOLS (llc, llvm-mc, llvm-objdump, llvm-readobj, FileCheck): the
       --old side; `e313-fixstate.py` (the fixation) + `e313-backup.ps1`.
       LESSONS of the step: 282-289.
- **Verification of the user's build** (Debug + assertions, clang64, shared
  libraries): `llc -version` -> pdp11; replay of the RUN lines with its
  binaries by the stand above; byte-for-byte agreement with the control
  build can only be promised for -O0: at E2.7 74 of 76 asm/objects matched,
  at E3.1 -- 78 of 80 (RUN lines -- 224/224), at E3.2 -- 82 of 84 (RUN lines
  -- 229/229), at E3.3 -- 94 of 96 (RUN lines -- 260/260, 29 tests), at
  the E2.5 fix -- 98 of 100 (RUN lines -- 276/276, 30 tests; the build:
  40 steps, 0 warnings), at the fix of defect (a) -- 102 of 104 (RUN lines
  -- 288/288, 31 tests; the build: 1513 steps, 0 warnings, 0 errors), at
  the fix of defect (b) -- 106 of 108 (RUN lines -- 302/302, 32 tests; the
  build: 18 steps, 0 warnings, 0 errors), at the fix of defect (c) -- 110
  of 112 (RUN lines -- 316/316, 33 tests; the build: 2 steps, 0 warnings,
  0 errors), at E3.4 -- 110 of 112 (RUN lines -- 323/323, 33 tests; the
  build: 33 steps, 0 warnings, 0 errors), at E3.5 -- 110 of 112 (RUN
  lines -- 312/312, 33 tests; the build: 40 steps, 0 warnings, 0
  errors), at E3.6 -- 122 of 124 (RUN lines -- 356/356, 37 tests; the
  build: 149 + 30 steps, 0 warnings, 0
  errors), at E3.7 -- 130 of 136 (RUN lines -- 410/410, 40 tests; the
  build: 46 steps, 0 warnings, 0 errors), at E3.8 -- 136 of 144
  (RUN lines -- 457/457, 42 tests; the build: 33 steps, 0 warnings,
  0 errors; "both refuse" 8: musttail x4 -- the known -- and
  mul-overflow x4 -- the new honest default-CPU fatal, the file is
  +eis-only), at E3.9b -- 148 of 156 (RUN lines -- 516/516, 45 tests;
  the build: 17 steps + 2 after a comment-only fix, 0 warnings, 0
  errors; "both refuse" 8, the same known 8 of E3.9 -- call x2, mul-eis
  x2, mul-noeis x2, mul-pair x2 at -O2; vla-call.ll (4 variants) and the
  changed sel_vla are byte-identical between the builds), at E3.13 --
  186 of 192 (RUN lines -- 700/700, 54 .ll tests; the build: 40 steps,
  0 warnings, 0 errors -- after deleting the 25 Target\PDP11 .obj,
  lesson 193; "both refuse" 8; the differences 6 -- the known 6; the
  new test byte-identical; the direct compiles of the new test 32 of 32
  identical; the simulator on this build 186 724 cases, 0 mismatches),
  at E3.12 --
  182 of 188 (RUN lines -- 682/682, 53 .ll tests; the build: 53 steps,
  0 warnings, 0 errors -- after deleting the 25 Target\PDP11 .obj,
  lesson 193; "both refuse" 8; the differences 6 -- the known 6; the
  two new tests byte-identical; the direct compiles of the new/changed
  tests 124 of 128 identical, the 4 others = the same order class at
  -O0 +eis in libcalls.ll sdivrem16; the simulator on this build 982
  984 cases, 0 mismatches), at E3.11 --
  174 of 180 (RUN lines -- 634/634, 51 .ll tests; the build: 42 steps,
  0 warnings, 0 errors -- after deleting the 24 Target\PDP11 .obj,
  lesson 193; "both refuse" 8; the differences 6 -- the known 6; the
  four new tests byte-identical; the direct compiles of the changed
  tests 156 of 160 identical, the 4 others = the order of two
  independent moves at -O0 +eis in libcalls.ll sdivrem16, outside
  every RUN line), at E3.10 --
  160 of 168 (RUN lines -- 563/563, 48 tests; the build: 39 steps, 0
  warnings, 0 errors -- after deleting the 25 Target\PDP11 .obj,
  lesson 193; "both refuse" 8; the differences 6 -- call x2, mul-eis x2,
  mul-noeis x2 at -O2, the mul-pair x2 of E3.9b are gone with the D6
  count; the three new tests are byte-identical. THE FIRST RUN FAILED
  10 RUN lines of rotate.ll: rot_loop gave (asl; adc) on the control and
  the generic decomposition on the Debug build -- the per-use CopyFromReg
  instability, lesson 246; fixed in the TEST, the build untouched); at
  E3.9 --
  144 of 152 (RUN lines -- 502/502, 44 tests;
  the build: 40 steps, 0 warnings, 0 errors; "both refuse" 8, the
  same files): the
  differences are the known eight (call.ll -O2 farloop x2, the
  E3.7 mul loops x4, the mul-pair store order x2) -- the
  new division functions are byte-identical in both builds.

  differences are the call.ll -O2 farloop (2; a chain of independent
  "add" -- the same set of lines), since E3.7 the same scheduler
  class in the `__mulhi3` loops of mul-eis/mul-noeis (4; two
  independent setup loads + the store before the libcall, the opposite
  order and register pair), and since E3.8 (until E3.10: gone with the
  D6 count of the VLA tests) the same class in the
  default-CPU -O2 store order around the `__mulsi3` call of
  mul-pair (2; the region is NOT pinned by the tests, PHASE1 passes;
  the simulator on the Debug build's own objects: 157 630 cases,
  0 mismatches, with +eis and on the default CPU alike); the common
  scheduler gives a different
  order in Debug/clang64 and Release/MSVC; within each build it is
  deterministic, and both orders are correct (E3.7/E3.8: the simulator
  proves it on EACH build's own objects; the pinned lines of the tests
  tolerate both orders). An assert of the user's build
  fired for the first time at E3.6 (lesson 150 caught it before the stand):
  a GENERIC one, not this backend's -- `DAGCombiner.cpp:21835
  NewLoad.getNode() == N` for any i8 load of IR alignment 1 from an address
  inferred as 2-aligned, at -O2; it reproduces for x86_64 in the same build
  and does not in the Release + assertions build (sec. 3.18, upstream
  candidate No. 7; `byte-ops.ll` avoids the shape).
- **Debugging:** the user's Debug build + CLion LLDB: `lldb --batch -s
  <cmds> -- llc ...`, `frame select N`, `frame variable` (`expression`
  crashes because of DEP); temporary instrumentation of common code -- only
  with a revert through `git checkout`.
- **Git.** Commits: E0 -- 8ecca1f9b8bd, 7ff18d995ca6, ab4937f9a2f1,
  558038307c35, c2e910206868; E1 -- 27b1479eca6e; E2.1-E2.7 -- sec. 4.6;
  E3 -- planning 3fe6ad857b4a; E3.1 -- 47bbdb45fbf2; E3.2 -- a32153213dd8.
  The commit "PDP11 E3.3" (0fb9d1062821, 2026-12-17): `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td, PDP11InstrInfo.td,
  PDP11ISelLowering.h, PDP11ISelLowering.cpp, PDP11InstrInfo.cpp,
  PDP11MCInstLower.cpp, README.md}`;
  `llvm/test/CodeGen/PDP11/{i32.ll, i64.ll, i64-carry.ll}` (new),
  `{i32-diag.ll, unsupported.ll}`; `PDP11-STATE.md`; `PDP11.md` (sec. 20).
  No common LLVM code was touched in E3.3. The English working documents
  are committed: 04572b6c8ae2 ("PDP11 English states"). The commit
  "PDP11 E2.5 fix" (f30341c73e44, 2026-12-17):
  `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td, PDP11ISelLowering.h,
  PDP11ISelLowering.cpp, PDP11InstrInfo.h, PDP11InstrInfo.cpp, PDP11.h,
  PDP11TargetMachine.cpp, PDP11CodeGenPassBuilder.cpp,
  PDP11PassRegistry.def, CMakeLists.txt}`, `PDP11ExpandBRCC.cpp` (new);
  `llvm/test/CodeGen/PDP11/cmp-branch.ll` (new), `{call.ll, i64.ll,
  unsupported.ll}`; `PDP11-STATE-EN.md`, `llvm/lib/Target/PDP11/README-EN.md`,
  `PDP11.md` (sec. 20). No common LLVM code was touched there either. The
  commit "PDP11 E2.5a fix" (866fd3555b69, 2026-12-18 -- the fix of defect
  (a)): `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td,
  PDP11ISelDAGToDAG.cpp}`; `llvm/test/CodeGen/PDP11/frame-value.ll` (new),
  `{unsupported.ll, cmp-branch.ll}`; `PDP11-STATE-EN.md`,
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common LLVM
  code was touched there either. The commit "PDP11 E2.5b fix"
  (1b3dae203931, 2026-12-18 -- the fix of defect (b)):
  `llvm/lib/Target/PDP11/PDP11ISelLowering.cpp` (+16 lines);
  `llvm/test/CodeGen/PDP11/select-call.ll` (new); `PDP11-STATE-EN.md`,
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common
  LLVM code was touched there either. The commit "PDP11 E2.5c fix"
  (06b5bde4ca40, 2026-12-21 -- the fix of defect (c), the last committed
  step): `llvm/lib/CodeGen/MachineSink.cpp` (+9/-20 -- the backport of the
  upstream PR #238888, sec. 3.15); `llvm/test/CodeGen/X86/setuge.ll` (+1
  RUN line -- the upstream reproducer);
  `llvm/test/CodeGen/PDP11/sink-select-crash.ll` (new);
  `PDP11-STATE-EN.md`, `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md`
  (sec. 20). Common LLVM code IS touched there -- by the user's decision,
  as a backport of an upstream-reviewed fix.
  The commit "PDP11 E3.4" (48d3b309756b, 2026-12-22):
  `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td, PDP11ISelLowering.h,
  PDP11ISelLowering.cpp, PDP11ISelDAGToDAG.cpp}`;
  `llvm/test/CodeGen/PDP11/{i32.ll, i64.ll, libcalls.ll, unsupported.ll,
  i32-diag.ll}`; `PDP11-STATE-EN.md`, `llvm/lib/Target/PDP11/README-EN.md`,
  `PDP11.md` (sec. 20). No common LLVM code is touched in E3.4.
  The commit "PDP11 E3.5" (7978390b8b70, 2026-12-22):
  `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td, PDP11ISelLowering.h,
  PDP11ISelLowering.cpp, PDP11ISelDAGToDAG.cpp}`;
  `llvm/test/CodeGen/PDP11/{i32.ll, i64.ll, libcalls.ll, unsupported.ll}`;
  `llvm/test/CodeGen/PDP11/i32-pass.ll` (the former `i32-diag.ll`
  without its fatal sections: a delete + a new file, git shows the
  rename); `PDP11-STATE-EN.md`, `llvm/lib/Target/PDP11/README-EN.md`,
  `PDP11.md` (sec. 20). No common LLVM code is touched in E3.5.
  The commit "PDP11 E3.6" (48fa4cf5fed0, 2026-12-23):
  `llvm/lib/Target/PDP11/{PDP11InstrInfo.td, PDP11InstrCodeGen.td,
  PDP11MCInstLower.cpp, PDP11InstrInfo.cpp, PDP11ISelLowering.cpp,
  PDP11ISelLowering.h}`;
  `llvm/test/CodeGen/PDP11/{unsupported.ll, libcalls-mem.ll,
  promote-i8-i1.ll, and-or-xor.ll}`;
  `llvm/test/CodeGen/PDP11/{byte-ops.ll, i8.ll, sext-zext.ll, i1.ll}` (NEW);
  `PDP11-STATE-EN.md`, `PDP11-LESSONS-EN.md`,
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common
  LLVM code is touched in E3.6. NOTE: the split of the lessons into the
  separate file `PDP11-LESSONS-EN.md` (the former sec. 5 of this file) is
  the USER's work committed together with E3.6; the E3.6 lessons (items
  160-176) are APPENDED there, and this file only points to it.
  The commit "PDP11 E3.7" (354110a69028, 2026-12-24):
  `llvm/lib/Target/PDP11/{PDP11InstrEIS.td, PDP11InstrCodeGen.td,
  PDP11MCInstLower.cpp, PDP11InstrInfo.cpp, PDP11ISelLowering.cpp,
  PDP11ISelLowering.h, PDP11Subtarget.h, PDP11Subtarget.cpp,
  AsmParser/PDP11AsmParser.cpp, MCTargetDesc/PDP11MCTargetDesc.cpp}`
  (the last two are CRLF in the working copy);
  `llvm/test/MC/PDP11/{ins-eis.s, ins-mul.s, model-dependent-warn.s}`,
  `llvm/test/MC/Disassembler/PDP11/pdp11-features.txt`,
  `llvm/test/CodeGen/PDP11/{cpu-flags.ll, libcalls.ll}`;
  `llvm/test/CodeGen/PDP11/{mul-eis.ll, mul-noeis.ll, cpu-vm1g-mul.ll}`
  and `llvm/test/MC/PDP11/eis-syntax-invalid.s` (NEW);
  `PDP11-STATE-EN.md`, `PDP11-LESSONS-EN.md` (items 177-194),
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common
  LLVM code is touched in E3.7.
  **Uncommitted as of 2026-12-25 -- E3.8** (awaiting the user's commit
  "PDP11 E3.8"; the base is 354110a69028 "PDP11 E3.7"):
  `llvm/lib/Target/PDP11/{PDP11RegisterInfo.td, PDP11InstrCodeGen.td,
  PDP11ISelLowering.h, PDP11ISelLowering.cpp, PDP11ISelDAGToDAG.cpp,
  PDP11InstrInfo.cpp, PDP11InstrInfo.h, PDP11MCInstLower.cpp}`;
  `llvm/test/CodeGen/PDP11/{unsupported.ll, i32.ll, i64.ll,
  mul-eis.ll, select-call.ll, sink-select-crash.ll}` (the last five
  are the MIR-pinned Bcc_cg opcodes renumbered +2 -- the new pair
  spill/reload pseudos shift every non-pseudo opcode);
  `llvm/test/CodeGen/PDP11/{mul-pair.ll, mul-overflow.ll}` (NEW);
  `PDP11-STATE-EN.md`, `PDP11-LESSONS-EN.md` (items 195-214),
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common
  LLVM code is touched in E3.8.
- **Common LLVM code touched in E2 and E3 (take it into account when
  updating the baseline, and as upstream candidates):**
  - `llvm/lib/CodeGen/UnreachableBlockElim.cpp` -- a fix of a common bug
    (RenumberBlocks without invalidating SlotIndexes; reproduces on MSP430)
    -- **upstream candidate No. 1**;
  - `llvm/include/llvm/IR/RuntimeLibcalls.td` -- the `PDP11SystemLibrary`
    record (the table itself is part of the target; found on the way: a
    libcall implementation without a name gives nullptr, not Unsupported --
    **upstream candidate No. 2**; the protection is entirely in LowerCall;
    E3.1: the full composition of `PDP11SystemLibrary` -- 196 names,
    sec. 3.8);
  - `llvm/include/llvm/MC/MCAsmInfo.h`, `llvm/lib/MC/MCAsmInfo.cpp`,
    `llvm/lib/MC/MCExpr.cpp`, `llvm/lib/MC/MCAsmStreamer.cpp` -- the new
    hook `MCAsmInfo::printInt` (the radix of textual asm is a property of
    the dialect; the default is decimal, other targets did not change) --
    **upstream candidate No. 3**;
  - `llvm/utils/UpdateTestChecks/asm.py` +
    `llvm/test/tools/UpdateTestChecks/update_llc_test_checks/pdp11-*` (E3.2:
    target support in `update_llc_test_checks.py`, +19 lines) -- **upstream
    candidate No. 4** (together with the target).
  - `llvm/lib/CodeGen/UnreachableBlockElim.cpp` (+ `TailDuplicator.cpp`,
    `PHIElimination.cpp` -- NOT touched; found in E3.5, sec. 3.17, lesson
    156): a RESIDUAL case of the fix of E2.7 (candidate No. 1) -- when the
    block removed before `unreachable-mbb-elimination` was the LAST
    numbered one, `RenumberBlocks` compacts the numbering without
    changing any surviving number, the `Renumbered` check does not fire,
    the cached SlotIndexes stay stale (`MBBRanges.size()` is the old ID
    count) and the critical-edge split of PHIElimination asserts "Blocks
    must be added in order" (`SlotIndexes::insertMBBInMaps`) -- the new
    PM, -O1+, assertions (a release build works with a stale block
    range). Reproducer: a value diamond whose arm block is a bare `br`
    with two predecessors (the first build of E3.5; e.g. a select i16 by
    an icmp i32 followed by a phi that keeps the arm value live through
    both predecessors). Not fixed (no common code in E3.5); avoided in
    the target (the arm block carries a COPY). A possible fix: report a
    modification also when `RenumberBlocks` shrank `MBBNumbering` --
    **upstream candidate No. 6**.
  - NOT touched -- found at E3.6 in the USER's Debug build (clang64, -O0,
    assertions), `llvm/lib/CodeGen/SelectionDAG/DAGCombiner.cpp:21835`:
    `assert(NewLoad.getNode() == N)` in `visitLOAD` fires at -O2 for ANY
    i8 load whose IR alignment is 1 while `InferPtrAlign` infers 2 (the
    first field of an align-2 struct global; a plain load, a sext- or a
    zext-load alike): the refinement `getExtLoad(..., align 2)` does not
    find the node in the CSE map and creates a duplicate load. Reproduced
    for x86_64 in the same build; the Release + assertions build (MSVC)
    does not reproduce it -- a build/compiler-sensitive behavior of the
    generic CSE lookup (in kind it also explains a one-off code difference
    of the Release build at E3.6, sec. 3.18). Not fixed (no common code in
    E3.6); `byte-ops.ll` avoids the shape (`align 1` on the global); the
    reproducer `R:\etc\temp\opencode\e36\e36-assert\v.ll` (+ the probes
    `e36-assert.py` / `e36-assert2.py`) -- **upstream candidate No. 7**
    (to be understood first: Debug vs Release).
  - CLOSED 2026-12-21 (defect (c), sec. 3.13/3.14/3.15): the upstream had
    fixed it INDEPENDENTLY -- PR #238888 (merged 2026-11-05) removes
    SlotIndexes/LiveIntervals from `MachineSink.cpp` altogether ("...the
    SI became corrupted in PerformTrivialForwardCoalescing which destroys
    MI without updating SI"). **Upstream candidate No. 5 is CLOSED as
    "fixed upstream, backported"** (applied 2026-12-21, sec. 3.15: one
    common file +9/-20 + the PDP11 test + the upstream reproducer line in
    `X86/setuge.ll`). The family precedent: issue #95865 (RISC-V, the
    greedy RA / InlineSpiller instance) was fixed in 2024 at its own
    erase site (PR #97011).
- **Documents:** the working ones to update are this file
  (status/plan) and `llvm/lib/Target/PDP11/README-EN.md` (brief
  state and pointers); the lessons -- `PDP11-LESSONS-EN.md` (since the
  user's split of 2026-12-23: NEW lessons are appended there, this file
  is not patched for them); `PDP11.md` sec. 20 is the log (rows E1.4-E1.7,
  E2.1-E2.7, E3.1-E3.6, the E2.5 fix, the fixes of defects (a) and (b);
  further on --
  one row per step). The
  frozen Russian
  originals are `PDP11-STATE.md` and `llvm/lib/Target/PDP11/README.md`
  (state of 2026-12-17).
