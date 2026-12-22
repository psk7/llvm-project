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
> Checkpoint updated: **2026-12-22 -- E3.5 DONE: THE VALUE OF
> COMPARISONS i32/i64 (target code only, 4 files; the node family
> SELECT_CC_WIDE* with the pseudos SELCCW* -- the same chains of "CMP word;
> Bcc" blocks with a value diamond (a PHI in the merge block); a select with
> i32/i64 arms is ONE chain with a PHI per word; the generic "and x, 1" mask
> of the zext promotion is removed by the known-bits hook; along the way: the
> target hook `shouldAvoidTransformToShift` -- shifts are libcalls, the
> generic "comparison through a shift" folds produced a libcall instead of
> "tst; blt", there since E2.5 for i16 too -- and a new common-code finding
> (a residual case of upstream candidate No. 1, avoided in the target --
> sec. 3.17). No target fatal "until E3" remains; `i32-diag.ll` is renamed
> to `i32-pass.ll`. The code and the tests are in the working tree, awaiting
> the user's commit "PDP11 E3.5" (the base is 48d3b309756b "PDP11 E3.4").
> Done before: E3.4 COMMITTED 48d3b309756b ("PDP11 E3.4", 2026-12-22;
> results -- sec. 3.16), the fix of defect (c) COMMITTED 06b5bde4ca40
> ("PDP11 E2.5c fix", 2026-12-21; results -- sec. 3.15), the fix of defect
> (b) COMMITTED 1b3dae203931 ("PDP11 E2.5b fix", 2026-12-18), the fix of
> defect (a) COMMITTED 866fd3555b69 ("PDP11 E2.5a fix"), the E2.5 fix --
> f30341c73e44 ("PDP11 E2.5 fix"), E3.3 --
> 0fb9d1062821 (multiword ADD/SUB i32/i64: ADD/ADC and SUB/SBC chains),
> E3.2 -- a32153213dd8, E3.1 -- 47bbdb45fbf2, STAGE E2 -- 88a2c92d6110, the
> English working documents -- 04572b6c8ae2; the next step -- only on the
> user's explicit instruction (the plan: E3.6, byte operations i8/i1).**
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
> bit and of an fcmp).
> CodeGen/PDP11 -- 33 tests, 312 RUN lines;
> regression over the 9 standard paths -- 1145 tests, 0 failures; the
> extended run -- 5652, 0 failures. What has been built and how it is
> arranged -- sec. 3 (E3.1 -- sec. 3.8, E3.2 -- sec. 3.9, E3.3 -- sec. 3.10,
> the E2.5 fix -- sec. 3.11, the fix of defect (a) -- sec. 3.12, the fix of
> defect (b) -- sec. 3.13, the fix of defect (c) -- sec. 3.15, E3.4 -- sec.
> 3.16, E3.5 -- sec. 3.17);
> the E3 plan with steps and pitfalls -- sec. 4 (status and deviations -- at
> the beginning of the corresponding step); API lessons -- sec. 5 (items
> 81-90 -- E3.1, 91-99 -- E3.2, 100-110 -- E3.3, 111-120 -- the E2.5 fix,
> 121-128 -- the fix of defect (a), 129-138 -- the fix of defect (b), 139-141
> -- the preparation and the fix of defect (c), 142-150 -- E3.4, 151-159 -- E3.5);
> environment and scripts --
> sec. 1 and sec. 6 (the control build was rebuilt on R: after the F:
> crash). The step-by-step E2 history is condensed in sec. 3.5-3.7 and
> sec. 4.6 (the full one -- `git show 88a2c92d6110:PDP11-STATE.md`; decisions
> -- `PDP11.md` sec. 20, rows E3.1-E3.5, the E2.5 fix and the fixes of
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
- lit: `R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <paths>`
- available in bin: llc, opt, llvm-dis, llvm-profdata, llvm-ml/llvm-ml64, llvm-mc,
  FileCheck/not/split-file/count, llvm-{readobj,readelf,objdump,nm,size,objcopy,
  strip,ar,dwarfdump,symbolizer}, obj2yaml/yaml2obj

**Mandatory regression for every step -- 9 standard paths** (at E3.5, E3.4
and at the fix of defect (c): 1145 tests = 1089 PASS + 55 Unsupported + 1
XFAIL (E3.4 adds no test FILES -- 316 -> 323 RUN lines of CodeGen/PDP11;
E3.5 renames one file -- 323 -> 312 RUN lines); at the
fix of defect (b): 1144 tests = 1088 PASS + 55 Unsupported + 1 XFAIL; at the fix of
defect (a): 1143 = 1087 + 55 + 1; at the E2.5
fix: 1142 = 1086 + 55 + 1; at E3.3 it was 1141 =
1085 + 55 + 1, at E3.2 -- 1138 = 1082 + 55 + 1, at E3.1 -- 1137 = 1081 + 55 +
1, at E2.7 -- 1136 = 1080 + 55 + 1 --
`libcalls.ll`, `and-or-xor.ll`, `i32.ll`/`i64.ll`/`i64-carry.ll`,
`cmp-branch.ll`, `frame-value.ll`, `select-call.ll` were added along the
way; Unsupported/XFAIL
are target-independent, the pre-existing ones;
the list of Unsupported by name is in the log with `--show-unsupported`, the
baseline is `R:\etc\temp\opencode\e35-reg9.log` (the previous one --
`e34-reg9.log`; name comparison --
`e33-regcmp.ps1 -Base <baseline> -Now <log>`; the built-in name comparison in
`e32-reg9.ps1` does not work -- it prints base=0/now=0, use only its summary);
run -- `powershell -File R:\etc\temp\opencode\e32-reg9.ps1 -Tag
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
`-j 20`): at E3.2, E3.3, E3.4, E3.5, the E2.5 fix and the fixes of defects
(a), (b) --
the same 5652 tests = 5634 PASS + 3 Unsupported + 15 XFAIL, 0 failures
(~160 s; `fixa-ext.ps1 -Tag <log>`); together with the 9 paths --
at the fix of defect (b) 6796 = 6722 + 58 + 16 (at the fix of defect (a)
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
`powershell -File R:\etc\temp\opencode\e31-sweep.ps1` (at E3.4: 168/168
runs, 56/56 round-trips; at the fix of defect
(b): 162/162 runs, 54/54 round-trip; at the fix of defect (a): 156/156 runs,
52/52 round-trip; at the E2.5 fix:
150/150 runs, 50/50 round-trip; at E3.3 -- 144/144 and 48/48), and the hazard
scan `e33-scan-hazard-all.ps1` (a flag-setting instruction between a compare
and a Bcc in the asm of every positive test x -O0/-O1/-O2 x both pipelines;
since the E2.5 fix it must stay at 0: at E3.4 and at the fix of defect (b) --
168/168 and 162/162 runs, 0 hazards; at the fix of defect (a) -- 156/156
runs, 0 hazards; before
it -- 150/150).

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
> -- 2026-12-22 (results -- sec. 3.17; not committed yet); the next step --
> only on the user's explicit instruction; proposal: E3.6 (byte operations
> i8/i1, the sketch below).**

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
- **i32/i64 operations:** ADD/SUB (E3.3), shifts (E3.12), comparisons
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
  ASHC -> GR32Pair (the even one is the high word).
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
E3.10 (the MOVB_rr form is needed); E3.7 -> E3.8 -> E3.9, E3.12 (ASHC);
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
  LibCall)` -- the fallback that E3.7, E3.9, E3.10, E3.11, E3.12 will replace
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
   with instructions/loops (the CHECK lines of `libcalls.ll` are to be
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
     per i64; E3.12 will replace them with loops) -- the decision is to be
     made in the step;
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
   instructions (update the CHECK lines of `libcalls.ll`); E4 --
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
**Follow-up work:** `mul i16` with +mul/+eis -> `MUL src,Rodd` (the low 16
bits), otherwise the libcall `__mulhi3` (spec sec. 8.3).
- `setOperationAction(ISD::MUL, MVT::i16, Subtarget.hasMUL() ? Custom :
  LibCall)`; LowerMUL -> the node `PDP11ISD::MUL` -> the forms `MUL_rr` (outs
  GR16Odd:$dst; ins GR16:$src1 (tied), GR16:$src) and `MUL_ir` (`mul #k, Rodd`
  -- the F3 source is anything).
- MCInstLower: a common helper for the F3 family (RegOp + GenOp: register ->
  (0, Rn, 0), imm -> (27, PC, imm)) -- now MUL; DIV/ASH/ASHC are added with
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
**Follow-up work:** shifts without EIS that are not covered by repetitions, and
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
**Follow-up work:** shl/sra/srl of i32 and i64 (spec sec. 8.2). If the step is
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
  (E3.11).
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

## 5. Lessons about the TableGen / LLVM 23 API (so as not to step on the same rakes again)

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

---

## 6. Session control

- **Working documents (rule since 2026-12-17):** the files to read and to
  update are this one, `PDP11-STATE-EN.md`, and
  `llvm/lib/Target/PDP11/README-EN.md`. They are ASCII; the only non-ASCII
  characters are verbatim Russian fragments of the target's diagnostics,
  always inside backticks -- never use such lines as regex anchors. The
  Russian originals `PDP11-STATE.md` and `llvm/lib/Target/PDP11/README.md`
  are frozen (state of 2026-12-17, E3.3 done): read-only, for resolving
  ambiguities only; they are not updated and not patched. `PDP11.md` (the
  spec) stays Russian: a sec. 20 row per step is appended in Russian as
  before -- since 2026-12-18 with the `edit` tool (byte-exact on Cyrillic,
  sec. 5 item 127; the UTF-8 patchers `e26-patch.ps1` / `e33-patch2.ps1`
  remain as a fallback). Line endings as written: `PDP11-STATE-EN.md` --
  CRLF, `README-EN.md` -- LF, `PDP11.md` -- LF; in the target sources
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
  `...\e35-backup-20261222\` (E3.5);
  the steps' repro files `e26-*`, `e27-*`, `e31-*`, `e32-*`, `e33-*`,
  `e34-*`, `e35-*` are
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
  errors): the
  only difference is in call.ll at -O2 (farloop: a chain of independent
  "add" -- the same set of lines), the common scheduler gives a different
  order in Debug/clang64 and Release/MSVC; within each build it is
  deterministic, and both orders are correct. Not a single assert of the
  user's build has fired in the E2 runs.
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
  **Uncommitted as of 2026-12-22 -- E3.5** (awaiting the user's commit
  "PDP11 E3.5"): `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td,
  PDP11ISelLowering.h, PDP11ISelLowering.cpp, PDP11ISelDAGToDAG.cpp}`;
  `llvm/test/CodeGen/PDP11/{i32.ll, i64.ll, libcalls.ll, unsupported.ll}`;
  `llvm/test/CodeGen/PDP11/i32-pass.ll` (NEW -- the former `i32-diag.ll`
  without its fatal sections: a delete + a new file in the working tree,
  git shows the rename); `PDP11-STATE-EN.md`,
  `llvm/lib/Target/PDP11/README-EN.md`, `PDP11.md` (sec. 20). No common
  LLVM code is touched in E3.5.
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
  (status/plan/lessons) and `llvm/lib/Target/PDP11/README-EN.md` (brief
  state and pointers); `PDP11.md` sec. 20 is the log (rows E1.4-E1.7,
  E2.1-E2.7, E3.1-E3.5, the E2.5 fix, the fixes of defects (a) and (b);
  further on --
  one row per step). The
  frozen Russian
  originals are `PDP11-STATE.md` and `llvm/lib/Target/PDP11/README.md`
  (state of 2026-12-17).
