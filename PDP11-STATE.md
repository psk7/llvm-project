# PDP11-STATE.md — рабочий статус бэкенда PDP-11 (контрольная точка)

> Этот файл — **операционный статус** для продолжения работы после сжатия контекста
> или в новом чате. ТЗ и проектные решения — в `PDP11.md` (единый источник истины,
> журнал решений §20). Исходная постановка — `PDPTASK.md`.
>
> Контрольная точка обновлена: **2026-12-17 — ШАГ E3.3 ВЫПОЛНЕН (многословные
> ADD/SUB i32/i64: цепочки ADD/ADC и SUB/SBC; код и тесты в рабочем дереве, ждут
> коммита пользователя «PDP11 E3.3»). E3.2 ЗАКОММИЧЕН (a32153213dd8), E3.1 —
> 47bbdb45fbf2, ЭТАП E2 — 88a2c92d6110; следующий шаг — только по явному указанию
> пользователя. НАЙДЕН КРИТИЧНЫЙ ДЕФЕКТ E2.5 (не исправлен): phi-копия между
> сравнением и условной ветвью — молчаливо неверный код, в наборе закреплён в
> call.ll (farloop, -O0); воспроизводители и проект исправления — §3.10, §5 п.107.**
>
> Состояние: закрыты E0 (регистрация архитектуры), E1 (MC-слой) и E2 (минимальный
> CodeGen: i16, вызовы, кадр, load/store, ветвления — оба пайплайна llc, -O0…-O2);
> E3.1 — libcall'ы для операций без инструкций (mul/div/rem i16/i32/i64, сдвиги,
> подсчёт битов, soft-float f32/f64); E3.2 — логика i16 (and/xor/not/bswap);
> E3.3 — многословные ADD/SUB i32/i64 (цепочки ADD/ADC и SUB/SBC, формы с
> константой). CodeGen/PDP11 — 29 тестов; регрессия 9 стандартных путей — 1141
> тестов, 0 провалов; расширенный прогон — 5652, 0 провалов. Что построено и как
> устроено — §3 (E3.1 — §3.8, E3.2 — §3.9, E3.3 — §3.10); план E3 с шагами и
> граблями — §4 (статус и отступления — в начале соответствующего шага); уроки API
> — §5 (п.81–90 — E3.1, п.91–99 — E3.2, п.100–110 — E3.3); среда и скрипты — §1 и
> §6 (контроль пересобран на R: после аварии F:). Пошаговая история E2 сжата в
> §3.5–§3.7 и §4.6 (полная — `git show 88a2c92d6110:PDP11-STATE.md`, решения —
> PDP11.md §20, строки E3.1–E3.3).
>
> **Рабочее правило: один шаг за сессию — реализация → контрольные lit → регрессия →
> фиксация (этот файл, README таргета, PDP11.md §20) → остановка; следующий шаг/этап —
> только по явному указанию пользователя.**

---

## 1. Среда сборки и проверки (точные команды)

**Рабочее дерево:** `D:\dev\llvm\llvm-aipdp-11` (LLVM 23.1.7, монорепо, git; коммиты
делает пользователь, сообщения вида `PDP11 E2.7`).

> **Авария 2026-12-16 (ЗАКРЫТА): том F: повреждён (NTFS — индексы каталогов),
> отремонтирован пользователем в тот же день.** Рабочий каталог и контроль
> перенесены на **R:** (`R:\etc\temp\opencode`); TEMP/TMP сессии — там же.
> Старая контрольная сборка на `F:\etc\temp\opencode\pdp11-cmake-check`
> получила реальные повреждения (`build.ninja`, `CMakeFiles\rules.ninja`,
> `.ninja_deps`, `bin\llvm-readelf.exe` — 0 байт; `not.cmd`/`count.cmd`
> отсутствуют; `cfg-check.cmd` — чужие данные) — НЕ использовать.
> `F:\etc\temp\opencode` оставлен как архив после ремонта (листинг работает,
> файлы читаются по имени; только чтение). Страховочная копия небольших
> файлов (справочник скриптов §6 + файлы E3.1 `e31-*`) —
> `C:\Users\psk\AppData\Local\Temp\opencode\e31-backup-20261216\`.
> Причина аварии не установлена; наблюдение для пользователя: F: («NRAID») —
> раздел физического диска 4 (WDC WD40EFRX), который виден и как член «Intel
> Raid 1 Volume» (R:, диск 3). Уроки — §5 п.80, 81.

**Основная сборка (пользователя, CLion):** `D:\dev\llvm\llvm-aipdp11-debug`
- тулчейн msys2 clang64 (`E:\etc\msys2\clang64\bin\c++.exe`), `BUILD_SHARED_LIBS=ON`,
  Debug + assertions; тесты ВЫКЛЮЧЕНЫ (`LLVM_INCLUDE_TESTS=OFF`, `LLVM_BUILD_TESTS=OFF`)
- цели: `AVR;Sparc;XCore;X86;Mips;SystemZ` + экспериментальная `PDP11`; проекты
  `llvm;clang;lld`; python: `E:\etc\miniconda3\envs\llvm-pdp11\python.exe`
- сборка целей (обязательно с PATH, иначе DLL-ошибки `0xC0000135`):
```powershell
$env:PATH = "E:\etc\msys2\clang64\bin;D:\dev\llvm\llvm-aipdp11-debug\bin;$env:PATH"
& "C:\Users\psk\AppData\Local\Programs\CLion\plugins\cmake\bin\cmake\win\x64\bin\cmake.exe" `
  --build D:\dev\llvm\llvm-aipdp11-debug --target LLVMPDP11CodeGen LLVMPDP11Desc LLVMPDP11AsmParser LLVMPDP11Disassembler llvm-mc llvm-objdump llc -j 26
```
- после правки ОБЩЕГО кода к целям добавлять инструменты (грабля 5 ниже)
- запуск инструментов — ТОЛЬКО полными путями из `D:\dev\llvm\llvm-aipdp11-debug\bin`
  (в PATH msys2 есть СВОИ llvm-mc/llvm-readobj — задавят наши)

**Контрольная сборка для lit/юнит-тестов:** `R:\etc\temp\opencode\pdp11-cmake-check`
(пересобрана с нуля 2026-12-16 после аварии F:)
- MSVC+Ninja, Release **с assertions** (`LLVM_ENABLE_ASSERTIONS=ON`), тесты ВКЛ,
  python = miniconda env `llvm-pdp11` (питон CLion-lldb НЕ годится для lit);
  `LLVM_TARGETS_TO_BUILD=X86;MSP430` + `LLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`,
  `LLVM_ENABLE_PROJECTS=lld` (цели lld не собираются), `LLVM_LIT_ARGS=-sv`
- конфигурация — командная строка в `R:\etc\temp\opencode\cfg-check.cmd` (старый
  файл потерян в аварии; восстановлен по `CMakeCache.txt`): `cmake -G Ninja -S
  <llvm> -B <build> -DCMAKE_BUILD_TYPE=Release -DLLVM_ENABLE_ASSERTIONS=ON
  "-DLLVM_TARGETS_TO_BUILD=X86;MSP430" -DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11
  -DLLVM_ENABLE_PROJECTS=lld -DLLVM_BUILD_TESTS=ON -DLLVM_LIT_ARGS=-sv
  -DCMAKE_MAKE_PROGRAM=<ninja CLion> -DPython3_EXECUTABLE=E:/etc/miniconda3/envs/
  llvm-pdp11/python.exe` (после `vcvars64.bat`; cmake — `E:\etc\cmake\4.4.3`)
- ВАЖНО (урок §5 п.81): прежний контроль (E0–E2.7) был «Release» только по имени —
  из-за пустых `CMAKE_*_FLAGS*` в старом кэше он собирался БЕЗ `/O2` и БЕЗ
  `/DNDEBUG`, т.е. с включёнными assert'ами; тесты PDP11 неявно на это опираются
  (`unsupported.ll`: имена узлов `tNN` печатает только assert-код). Новый контроль
  даёт ту же линию регрессии (1136 → 1137 после E3.1), но собирает и гоняет быстрее
- сборка: `cmd /c "R:\etc\temp\opencode\fbuild.cmd <цели>"` (vcvars64 + cmake;
  без аргументов — стандартный набор целей; для правок цели — `LLVMPDP11CodeGen
  llc` (~1.5 мин); полная пересборка после общего td — 2199 шагов, ~4–5 мин);
  переконфигурация — `cfg-check.cmd`
- lit: `R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <пути>`
- в bin есть: llc, opt, llvm-dis, llvm-profdata, llvm-ml/llvm-ml64, llvm-mc,
  FileCheck/not/split-file/count, llvm-{readobj,readelf,objdump,nm,size,objcopy,
  strip,ar,dwarfdump,symbolizer}, obj2yaml/yaml2obj

**Обязательная регрессия каждого шага — 9 стандартных путей** (на E3.3: 1141 тестов =
1085 PASS + 55 Unsupported + 1 XFAIL; на E3.2 было 1138 = 1082 + 55 + 1, на E3.1 —
1137 = 1081 + 55 + 1, на E2.7 — 1136 = 1080 + 55 + 1 — прибавлялись `libcalls.ll`,
`and-or-xor.ll`, `i32.ll`/`i64.ll`/`i64-carry.ll`; Unsupported/XFAIL —
таргет-независимые, прежние; поимённый список Unsupported — в логе с
`--show-unsupported`, эталон `R:\etc\temp\opencode\e33-reg-base.log` (сверка
имён — `e33-regcmp.ps1 -Base <эталон> -Now <лог>`; собственная сверка имён в
`e32-reg9.ps1` не работает — печатает base=0/now=0, пользоваться только её
сводкой); запуск — `powershell -File R:\etc\temp\opencode\e32-reg9.ps1 -Tag
<имя лога> -Base <эталон>`):
```powershell
$t = "D:\dev\llvm\llvm-aipdp-11\llvm\test"
$paths = @("$t\CodeGen\PDP11", "$t\MC\PDP11", "$t\MC\Disassembler\PDP11", "$t\MC\AsmParser",
           "$t\MC\X86", "$t\MC\MSP430", "$t\MC\Disassembler\MSP430", "$t\tools\llvm-readobj\ELF", "$t\tools\llvm-ml")
cmd /c "R:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv $($paths | ForEach-Object { '"' + $_ + '"' }) > <лог> 2>&1"
```
Расширенный прогон (финализация этапа и шаги с общим кодом; на E3.3 прогонялся
для контроля — общий код не менялся): + PDP11-тесты инструментов
(`llvm\test\tools\...\*pdp11*` — 10 файлов), `CodeGen\MSP430`, `CodeGen\X86`
(список путей — `R:\etc\temp\opencode\e31-ext-paths.txt`, `-j 20`): на E3.2 и
E3.3 — те же 5652 тестов = 5634 PASS + 3 Unsupported + 15 XFAIL, 0 провалов
(~160 с); вместе с 9 путями — на E3.3 6793 = 6719 + 58 + 16 (E3.2: 6790 =
6716 + 58 + 16; E3.1: 6789; E2.7: 6788). При
правке `RuntimeLibcalls.td` — также
`llvm\test\TableGen\RuntimeLibcallEmitter*.td` (5/5). При правке скриптов
`llvm/utils/UpdateTestChecks` — набор `llvm\test\tools\UpdateTestChecks` на
Windows-хосте целиком Unsupported (114/114: `lit.local.cfg` ищет `llc` без
`.exe`) — инструмент проверять прямым запуском (§5 п.97, §6). При 24 воркерах
нестабилен `tools/llvm-readobj/ELF/file-header-machine-types.test` — гонять
отдельно. `TargetParserTests` (TripleTest 29/29) — только при правке Triple.
Перед фиксацией шага — sweep всех позитивных тестов CodeGen/PDP11 с верификатором
на -O0/-O1/-O2 × оба пайплайна + «двойная проверка синтаксиса» на -O2:
powershell -File R:\etc\temp\opencode\e31-sweep.ps1` (на E3.3: 144/144 прогонов,
48/48 round-trip; на E3.2 — 126/126 и 42/42).

**Шаблон RUN-строк CodeGen-теста** (обязателен с E2.7: оба пайплайна × -O0/-O2,
MachineVerifier, двойная проверка синтаксиса; для EIS-путей — дополнительные RUN-строки
с `"-mattr=+eis"` / `-mcpu=vm1g` и своим префиксом):
```
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: asm-вывод llc собирается НАШИМ ассемблером.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
```

**ГРАБЛИ:**
1. После правки `PDP11BaseInfo.h` ninja НЕ пересобирает зависимые TU (кривые depfiles
   после sed-правок) — принудительно обновляй mtime всех .cpp, включающих заголовок:
   `(Get-Item <файл>).LastWriteTime = Get-Date`.
2. В PowerShell `-replace` с `` `n `` внутри ОДИНАРНЫХ кавычек вставляет литерал «`n» —
   только двойные кавычки; `$m:` → `${m}`; here-strings только в файлах; кириллица —
   только через write-инструмент + скрипты (§5 п.71).
3. Русские комментарии в исходниках при просмотре некоторыми утилитами отображаются
   кракозябрами (UTF-8 без BOM) — норма, файлы валидны; консоль PowerShell печатает
   кириллицу в cp866 — файлы читать инструментом, а не через консоль.
4. В PowerShell аргументы llc с `+` (напр. `-mattr=+eis`) брать в кавычки, иначе парсер
   командной строки PS рвёт строку.
5. После правки ОБЩЕГО кода (MC, IR-таблицы, CodeGen) пользовательскую сборку
   достраивать ВМЕСТЕ с инструментами: `llvm-readobj llvm-readelf llvm-nm llvm-size
   llvm-objcopy llvm-strip llvm-ar llvm-dwarfdump llvm-symbolizer obj2yaml yaml2obj opt
   FileCheck not count split-file` — частичная сборка оставляет прочие инструменты со
   СТАРЫМИ exe при пересобранных DLL (llvm-dwarfdump падал 0xC0000139,
   ENTRYPOINT_NOT_FOUND). Правка `llvm/include/llvm/IR/RuntimeLibcalls.td`
   перестраивает почти всё (~575 шагов) — поэтому все имена libcall'ов регистрируются
   одним заходом (E3.1).
6. Стиль файлов: `PDP11-STATE.md` — CRLF без BOM; `PDP11.md` и `README.md` таргета —
   LF без BOM (в индексе git всё LF, `core.autocrlf=true`) — не менять.

---

## 2. E0 — ЗАВЕРШЁН (все критерии выполнены)

- `llc -version` → `pdp11 - PDP-11 [experimental]`; Triple `pdp11`; ELF: `EM_PDP11 = 65`,
  e_flags `EF_PDP11_*`, релокации `R_PDP11_*` (частная нумерация, RELA).
- Инструменты (readobj/readelf/objdump/nm/size/objcopy/strip/ar/dwarfdump/symbolizer/
  obj2yaml) работают с ELF PDP-11 — 10 lit-тестов `llvm/test/tools/*/…pdp11*`;
  юнит-тесты Triple 29/29.
- Временные механизмы E0 (зонтичная библиотека `LLVMPDP11`, якорь `PDP11.cpp`,
  `include_directories(BEFORE…)`) удалены на E2.1 — вместо зонта `LLVMPDP11CodeGen`.

---

## 3. ЧТО ПОСТРОЕНО — итоги E1 (§3.1–§3.4) и E2 (§3.5–§3.7)

### 3.1 Созданные файлы (всё в `llvm/lib/Target/PDP11/`)

TD (полный канонический набор, PDP11.md §6.1 — «одна MC-инструкция на мнемонику»):
- `PDP11.td` — features: mul/eis(implies mul)/fis/mxps/vm1/octal-asm; CPU:
  generic/vm1a/vm1g/lsi11; предикаты `HasMUL/HasEIS/HasFIS/HasMXPS/HasVM1` c
  `AssemblerPredicate`; `RemapAllTargetPseudoPointerOperands<GR16>` (обязателен в LLVM 23).
- `PDP11RegisterInfo.td` — R0..R7 (SP/PC алиасы), PSW (Dwarf 8), GR16 = `RegisterClass<"PDP11", [i16], 16, …>`.
- `PDP11InstrFormats.td` — операнды GenOp: `PDP11OpSrc`/`PDP11OpDst`
  (`MIOperandInfo=(ops u3imm,GR16,i16imm)`, PrintMethod/EncoderMethod/DecoderMethod),
  `PDP11BrTarget`, `PDP11SOBTarget`, `PDP11RegOp` (RegisterOperand), u3/u4/u6/u8imm;
  форматы F1/F2/F3/FBr/FSOB/FReg/FMARK/FEMT/FZ + псевдо `BRCC_FAR` (isPseudo,
  релаксация); с E2.3 — маркер `PDP11MCRel` (InstrMapping «CodeGenToMC»).
- `PDP11InstrInfo.td` — весь базовый набор 11/40; биты проверены сверкой с octal-таблицами
  (см. §5 уроки). MFPS/MTPS под `Predicates=[HasMXPS]`.
- `PDP11InstrEIS.td` (MUL под HasMUL; DIV/ASH/ASHC под HasEIS), `PDP11InstrFIS.td`,
  `PDP11InstrVM1.td` (START=10, STEP=14; TODO по остальным кодам 000010–000017 —
  сверка с журналом «Микропроцессорные средства и системы» 1984 №4, решение в §20).

MCTargetDesc/: `PDP11BaseInfo.h` (enum AM, Format 0–14, GenOpLayout, encodeMode,
getRegIndex/getInstSizeInBytes/getFormat — реализация в PDP11MCTargetDesc.cpp,
SPRegIdx/PCRegIdx), `PDP11MCChecks.h` (предикат модель-зависимых форм §1.4 п.3 —
реализация в PDP11MCTargetDesc.cpp, E1.6), `PDP11FixupKinds.h`
(7 fixups), `PDP11MCAsmInfo.{h,cpp}` (наследник MCAsmInfoELF; ExceptionsType =
DwarfCFI — §5 п.46; с E2.6 — хук printInt: восьмеричный текст), `PDP11InstPrinter.{h,cpp}`
(все 12 форм операнда, PC-спецформы, восьмеричная печать imm), `PDP11MCCodeEmitter.cpp`
(+ручная запись доп. слов в аппаратном порядке, BRCC_FAR→«B!cc .+6; JMP», getMachineOpValue,
assert диапазона доп. слова), `PDP11AsmBackend.cpp` (fixups, релаксация через
fixupNeedsRelaxationAdvanced, хук evaluateFixup — резолв константных PCRel-фиксаций
на месте, E1.7), `PDP11ELFObjectWriter.{h,cpp}` (MCELFObjectTargetWriter→R_PDP11_*),
`PDP11ELFStreamer.cpp` (e_flags по features), `PDP11MCTargetDesc.{h,cpp}`
(регистрация + MCInstrAnalysis).

AsmParser/: `PDP11AsmParser.cpp` — полностью ручной парсер, все 12 форм §1.2
(в т.ч. унарный минус: «-2(SP)», «@-2(R0)», «jmp -8.»), feature-гейтинг
с сообщением «instruction requires: <feature>», директивы
.blkw/.blkb/.even/.word/.short/.byte/.radix, локальные метки «n$»
(§18): isLabel-перехват, цепочки «n$: n$: nop», блоки
(onLabelParsed/секции/.enabl/.dsabl lsb/onEndOfFile), приватные символы
`.Lpdp11$<блок>$<n>`; восьмеричный лексинг MACRO-11 включён по умолчанию,
выключение `-pdp11-asm-octal=false`; модель-зависимые формы —
предупреждения (а)–(д)/ошибка (е) через PDP11MCChecks, отключение
`-pdp11-warn-model-dependent=false`, проверка диапазона константных доп. слов,
цели Bcc/SOB — только режим 67; константы режимов 67/77 идут
ВЫРАЖЕНИЕМ-фиксацией (не imm). Disassembler/: `PDP11Disassembler.cpp` — таблицы TableGen + DecodeGenOpSrc/Dst,
DecodeBrTarget/SOBTarget (создают MCConstantExpr абсолютного адреса), DecodeGR16RegisterClass;
размер = 2×(счётчик потреблённых слов); контракт Size на неудаче
(Size=2 на нераспознанном слове / 0 на хвосте <2 байт,
suggestBytesToSkip=2 — выравнивание потока, E1.7).

CMakeLists: корневой (tablegen: AsmWriter/Disassembler/InstrInfo/MCCodeEmitter/
RegisterInfo/Subtarget + DAGISel/CallingConv/SDNodeInfo — с E2.1;
asm-matcher НЕТ), MCTargetDesc (BinaryFormat, MC, Support),
AsmParser (CodeGenTypes, MC, MCParser, …), Disassembler (**обязателен компонент MCDisassembler**).

Тесты этапа: `llvm/test/MC/PDP11/` — 29 файлов (28 — E1, octal-output.s — E2.6);
`llvm/test/MC/Disassembler/PDP11/` —
4. Все перечислены в §3.4; канонические проверки — только там (репро-файлы в F:\tmp
исторически восьмерично-зависимые).

### 3.2 Проверено и работает (полными путями из сборки пользователя)

- Все 12 форм операнда §1.2: `mov #1,r0 / @#1700,r6 / _start,r7 / 100(r1),r0 /
  @r4 / (r5)+ / -(r3) / @(r5)+ / @100(r1) / @-(r2)` — байты сверены с ТЗ §1.
- Весь базовый набор + EIS/FIS/VM1: `jmp/jsr/xor/bne/br/sob/rts/mark/emt/trap/
  mfps/mtps/mul/halt/nop/clc/scc/start` — кодировки соответствуют ТЗ
  (mark=0640NN, trap=1044NN₈, scc=000277₈, start=000012₈ и т.д.).
- **Коды веток ИСПРАВЛЕНЫ 2026-12-13**: BR/BNE/BEQ/BGE/BLT/BGT/BLE в битах 15-8 =
  1..7 (базовое слово 000400₈/001000₈/…/003400₈); старшие BPL..BCS = 128..135
  (100000₈…103400₈) были верны. Причина ошибки — см. уроки §5 п.4.
- Feature-гейтинг: `-mcpu=vm1g` отклоняет `div/ash/ashc` («instruction requires: eis»)
  и `fadd` («fis»), принимает `mul`; `start` требует vm1 (по умолчанию generic — ошибка).
  `llvm-objdump` для гейтированных команд требует `--mcpu=vm1g` (иначе `<unknown>` —
  норма: декодер следует features).
- GNU-метки `2f/2b` работают через общий механизм.
- `-filetype=obj` + `llvm-objdump -d` — круглый цикл для полного набора работает.
- **Fixup'ы (баг №1 закрыт)**: br8/sob6/pc16/16 применяются в многоинструкционных
  секциях (в т.ч. br второй инструкцией — t4.s: `fe 01` = BR -2 слова);
  константные доп. слова не портятся (xor: `64 00` цел).
- **Релаксация проверена**: вперёд/назад, граница точно +127 слов (`br +7f` не
  релаксирует) / +128 (релаксирует в JMP 4 байта); Bcc → BRCC_FAR =
  `B!cc .+6; JMP` (6 байт: напр. `02 03` = BEQ 001400₈|+2 → `77 00` JMP → ext);
  BR → JMP (`77 00` + ext). Wraparound 16 бит — дизассемблер печатает цель по
  модулю 64К («jmp 0» при цели ниже нуля).
- **Релокации (RELA)**: ссылки PCRel на глобальный символ (`.global _start`) →
  R_PDP11_PC16 в `-r`, поле остаётся `00 00` (адденд в релокации) — стандарт
  LLVM ELF; локальные символы разрешаются и применяются на месте. Ветвь на
  глобальный символ консервативно релаксирует в JMP (как M68k).
- Ошибки: SOB дальше 63 слов назад — диагностика; цель перехода на нечётный байт —
  диагностика.
- Печать: константы imm и вычисленные дизассемблером адреса — восьмерично
  («bne 54», «sub 24, PC», «mark 62»); символы — как есть.

### 3.3 Закрытые баги этапа (кратко; полные разборы и история подшагов — PDP11.md §20)

- **E1.3, fixup'ы**: `applyFixup` писал в `Data[Fixup.getOffset()+i]` вместо
  `Data[i]` (LLVM 23 передаёт Data, уже указывающий на место фиксации);
  после `maybeAddReloc` нельзя применять adjustFixupValue (RELA обнуляет
  Value) — ранний возврат при `!IsResolved`. Попутно объяснённые не-баги:
  ветвь на `.global` релаксирует консервативно (канон M68k);
  pc16 на глобал → релокация с полем 00 00 (корректный RELA).
- **E1.4 (скрытые, попутно)**: имена директив сравнивались без ведущей
  точки («.blkw» не срабатывал); `.word`/`.short` — НЕ generic-директивы
  LLVM, их разбирает таргет (паттерн MSP430).
- **E1.5 (попутно)**: UB — `createTok(X.lower())` хранил StringRef во
  временном std::string (clang «работал», MSVC — мусор); пробел писателя:
  generic-фиксации FK_Data_1/2/4 → R_PDP11_8/16/32 (не-PCRel символьные —
  релокация НА СЕКЦИЮ, канон LLVM).
- **E1.6 (попутно)**: цели Bcc/SOB принимались любой формой GenOp с
  МОЛЧАЛИВОЙ потерей модификатора («br 10(R0)» собирался как переход на
  адрес 10₈) — теперь только режим 67 (проверка И режима, И базы PC).
- **E1.7, три бага**: (1) константы в PC-относительных формах (67/77)
  писались СЫРЫМИ, без −(PC после слова) — парсер сворачивал
  MCConstantExpr в imm ещё на операнде; фикс: константа режимов 67/77
  уходит ВЫРАЖЕНИЕМ-фиксацией + хук `MCAsmBackend::evaluateFixup`
  (образец ARM; штатный вычислитель PCRel резолвит только с Add-символом)
  — покрывает pc16/br8/sob6, отрицательные цели дают wraparound-слова;
  (2) контракт Size дизассемблера на Fail: протухшее значение → ASSERT-краш
  objdump на нечётном хвосте секции + молчаливый рассинхрон на
  `<unknown>` в середине — Size=2 на нераспознанном слове / 0 на хвосте
  <2 байт, `suggestBytesToSkip`=2; (3) унарный минус операндов
  («-2(SP)», «@-2(R0)», «jmp -8.») — «-»+peekTok «(» = автодекремент,
  иначе выражение.
- **Отступление от §0 п.9** (зафиксировано в §20): FPP/CIS/MMU —
  дизассемблер ОТКАЗЫВАЕТСЯ декодировать (llvm-objdump печатает
  `<unknown>`), а не «.word»; ассемблер их также не принимает.
  Требование «не распознаются ни ассемблером, ни дизассемблером»
  выполнено; печать «.word» из ТЗ — описательное намерение.

### 3.4 Тестовое покрытие (конечное состояние на E2.7; все PASS)

- `llvm/test/CodeGen/PDP11/` — 24 файла (MachineVerifier в каждом CodeGen-RUN; с E2.7
  новые тесты содержат -O2 в обоих пайплайнах): globals (модуль без функций), ret,
  arith-i16 (add/sub/or), consts, load-store, globals-access, pointers, branches
  (if/while/&&/||, setcc/select, BIT/TST), branch-relax, switch (цепочка CMP), call
  (ABI, маска CSR, косвенный вызов), args-first, args-stack (byval/sret),
  cc-csr-by-ret, frame (SP-only/FP/VLA/stacksave), frame-large (кадр > 32К, предел
  64К, смещение > 65535), naked, musttail, promote-i8-i1, i32-diag (fatal «до E3» +
  сквозная передача слов), libcalls-mem, eh-diag, cpu-flags, unsupported (исполняемый
  перечень честных отказов с владельцами — этапы убирают из него строки).
- `llvm/test/MC/PDP11/` — 29: octal, radix, octal-invalid, octal-disabled,
  octal-output (восьмеричный asm-вывод), local-labels{,-invalid,-octal-off,-relax},
  model-dependent-warn, model-dependent-invalid, imm-range{,-invalid},
  branch-target-invalid, ins-two-operand, ins-one-operand, ins-control,
  ins-zero-operand, ins-branches, addr-modes, ins-eis, ins-fis, ins-vm1, ins-mul,
  feature-gate-invalid, relax-boundaries, relax-invalid, rel-const, elf-relocs.
- `llvm/test/MC/Disassembler/PDP11/` — 4: pdp11, pdp11-branches, pdp11-features,
  pdp11-unknown.

### 3.5 ИТОГ ЭТАПА E2 — CodeGen минимальный: как устроено (завершён 2026-12-15)

Сжатая замена прежних пошаговых §3.5–§3.10 (история шагов — §4.6, решения и
отступления — PDP11.md §20, записи E2.1–E2.7).

**Работает (оба пайплайна llc, -O0…-O2):** арифметика i16 (add/sub/or/bic),
load/store i16, глобалы и указатели (режимы 0/1/6/27/37: `(R)`, `@R`, `X(R)`, `#imm`,
`@#A`), ветвления/сравнения/select + штатный BranchRelaxation, switch цепочкой CMP,
вызовы/возвраты по ABI §7.2 с результатозависимым callee-saved, полный кадр (FP=R5,
CFI, naked, VLA, frameaddress/stacksave/stackrestore), сквозная передача i32/i64
словами, libcall'ы функций памяти, восьмеричный asm-вывод (собирается нашим же
ассемблером).

**Границы E2 — все честные диагностики:** целевой fatal для i32/i64-арифметики и
сравнений («до E3»), musttail, va_start, invoke/landingpad (исключения вне объёма
ТЗ §14.2), libcall без описанной реализации, кадр > 64К, соглашения кроме ccc/fastcc;
«LLVM ERROR: Cannot select» для and/xor/mul/shl/div, байтовых операций, таблицы
переходов, indirectbr, атомик, gep с переменным индексом, float (перечень —
`unsupported.ll`, `i32-diag.ll`, `eh-diag.ll`). Всё это — план E3 (§4).

**Файлы (всё в `llvm/lib/Target/PDP11/`):**
- `PDP11TargetMachine.{h,cpp}` — DataLayout §7.1 (фиксированная строка), Reloc::Static
  (PIC — E7), CodeModel::Small, TLOF = `TargetLoweringObjectFileELF`, один субтаргет
  на TM; `PDP11PassConfig` (legacy: ISel, BranchRelaxation в addPreEmitPass,
  AsmPrinter); `LLVMInitializePDP11Target` + AsmPrinter-регистрация (канон MSP430).
  New-PM: `PDP11CodeGenPassBuilder.cpp` (buildCodeGenPipeline, BranchRelaxationPass) +
  `PDP11PassRegistry.def` («pdp11-isel») + `PDP11AsmPrinter.h`.
- `PDP11Subtarget.{h,cpp}` — features из TableGen (HasMUL/HasEIS/HasFIS/HasMXPS/
  HasVM1/OctalAsm; CPU generic|vm1a|vm1g|lsi11; по умолчанию generic); владеет
  InstrInfo (с RegisterInfo), FrameLowering и TLInfo по значению (канон MSP430);
  `PDP11TargetTransformInfo` (BasicTTIImpl, целевых хуков нет), `PDP11SelectionDAGInfo`.
- `PDP11RegisterInfo.td` — R0..R7 (SP/PC — AltNames), PSW; классы: GR16 (MC: все 8),
  GR16Alloc (R0,R1,R2,R3,R4,R5 — R5 последним, FP-кандидат), GR16Ptr (+SP),
  **GR32Pair** {R0_R1, R2_R3, R4_R5} через `RegisterTuples` (sub_hi = ЧЁТНЫЙ регистр,
  sub_lo = нечётный; enum пар — ПОСЛЕ явных регистров, §5 п.51; на E2 НЕ
  использовались — первый потребитель E3.8), **GR16Odd** {R1,R3,R5} (для MUL — E3.7);
  CSR_PDP11_Ret16 (R1..R5, void/i16), Ret32 (R2..R5), Ret64 (R4,R5), Intr (E5).
- `PDP11CallingConv.td` — CC_PDP11/RetCC_PDP11 буквально по §7.2: i1/i8 → promote i16;
  первый аргумент ≤ 16 бит и не vararg/split/byval → R0, остальное — стек 2/2; возврат
  R0..R3 от младшего слова; большой возврат общий код демотирует к sret (указатель
  в R0).
- `PDP11InstrCodeGen.td` (+ маркер `PDP11MCRel<mc, canonical>` в
  `PDP11InstrFormats.td`) — целевые узлы PDP11ISD::{Wrapper, RET_GLUE, CMP, BR_CC,
  SELECT_CC, CALL}; CodeGen-only формы (класс `PDP11CG`: isCodeGenOnly, `field
  bits<16> Inst` = 0 — напрямую не эмитятся, hasNoSchedulingInfo): MOV_rr/ir/rm/mr/im/
  rsp, ADD/SUB/BIS/BIC _rr/_ir (двухадресные `$src1 = $dst`; isCommutable — ADD/BIS),
  CMP/BIT _rr/_ir (тестовые), CLR/COM/INC/DEC/NEG/SWAB _r (RMW, паттернов нет) + TST_r,
  PUSH_r/POP_r, RET, BR_cg/Bcc_cg×14 (операнд `cgbrtarget`; TargetCC = опкод Bcc_cg),
  JMP_cg, SELECT_cg (usesCustomInserter), CALL (+ 4 Pat; callseq_start/end →
  ADJCALLSTACKDOWN/UP), ADDframe, SUBSP_i/ADDSP_i, SUBSP_2/ADDSP_2; `cgmem` = тройка
  (mode i16imm, base GR16 [в т.ч. R7 для `@#A` и FrameIndex], disp i16imm|символ);
  ComplexPattern `addr` → SelectAddr (3 выхода). InstrMapping «CodeGenToMC»
  (маркер на обеих сторонах; `PDP11::CodeGenToMC`, бинарный поиск, −1 вне отношения).
- `PDP11ISelLowering.{h,cpp}` (~1000 строк) — действия легализации: setBooleanContents
  (ZeroOrOneBooleanContent); i16 → GR16Alloc; SP = R6; GA/ES/BA i16 → Custom → Wrapper
  (продюсер; non-PIC «#sym», режим 27); BRCOND → Expand; BR_CC/SETCC/SELECT_CC i16 →
  Custom (EmitCMP: TargetCC = опкод Bcc_cg, своп ненулевой константы в источник через
  getSetCCSwappedOperands); SELECT → Expand; **ADD/SUB/SETCC/BR_CC i32/i64 → Custom →
  fatal «до E3»** (ReplaceNodeResults — нелегальный результат; LowerOperation —
  нелегальные операнды; §5 п.57; E3.3–E3.5 заменят); FRAMEADDR/RETURNADDR/STACKSAVE/
  STACKRESTORE/DYNAMIC_STACKALLOC → Custom, VASTART → fatal «E5»; вызовы (канон
  MSP430 LowerCCCArguments/LowerCCCCallTo/LowerCallResult): LowerFormalArguments (R0
  live-in + vreg; стек — FixedObject → load; byval/sret), LowerCall (CALLSEQ,
  исходящие аргументы через копию SP, узел CALL с маской `csr_pdp11_ret16/32/64` по
  типу результата ВЫЗЫВАЕМОГО, пустое имя внешнего символа → fatal), LowerCallResult,
  LowerReturn/CanLowerReturn, musttail → fatal; **shouldReduceLoadWidth → false**
  (сужение загрузки до < 16 бит запрещено — E3.6 пересматривает).
- `PDP11ISelDAGToDAG.cpp` — SelectionDAGISel (legacy-обёртка + new-PM проход);
  `SelectAddr` — порт MSP430MatchAddress (RegBase | FrameIndex, Disp, GV/ES/BlockAddr;
  без CP/JT): символ без базы → `@#A`, с базой → X(R), FI → X(SP)/X(R5), регистр →
  `(R)` при Disp == 0 иначе X(R), «X|C» при обнуляемых битах; FrameIndex как значение
  → ADDframe; отказ для функций с EH-инструкциями (runOnMachineFunction).
- `PDP11InstrInfo.{h,cpp}` — copyPhysReg (MOV_rr; источник GR16Ptr → MOV_rsp);
  спиллы MOV_mr/rm (проверка по РЕГИСТРУ `GR16AllocRegClass.contains`, НЕ по RC —
  CSR-путь PEI передаёт канонический класс); getInstSizeInBytes (2 + 2×доп. слова по
  режимам; MOV_im 4/6); analyzeBranch / reverseBranchCondition / insertBranch /
  removeBranch (BR_cg/Bcc_cg и канонические BR/Bcc; SOB: Cond = {SOB, reg}, цель —
  операнд 1, необратим; RET → «не analyzable»; учёт байтов); интерфейс
  BranchRelaxation (Bcc/BR: смещение int8 слов от PC+2; JMP — любой; SOB → false);
  insertIndirectBranch → JMP_cg.
- `PDP11RegisterInfo.{h,cpp}` — единственный TU с GET_REGINFO_TARGET_DESC (полный
  тип PDP11FrameLowering нужен до секции, §5 п.52); RA-база R7; getReservedRegs (SP,
  PC, PSW; при hasFP — R5 и R4_R5); CSR по размеру результата; маска на узле вызова
  (getCallPreservedMaskForRetRegs); eliminateFrameIndex (ObjectOffset + 2 [адрес
  возврата] + (FP ? 2 : StackSize) + SPAdj + imm; отрицательные < −32768 приводятся
  к диапазону по модулю 2^16, > 65535 — fatal, §5 п.68); ADDframe → «mov SP|R5,dst»
  (+ «add #off,dst»; мёртвый — удалять).
- `PDP11FrameLowering.{h,cpp}` — StackGrowsDown, слот 2, LocalAreaOffset −2, hasFP =
  DisableFramePointerElim ∨ VLA ∨ FrameAddressTaken, hasReservedCallFrame = !VLA;
  пролог: PUSH-CSR (spillCalleeSavedRegisters, «mov Rn,-(SP)») → «sub #n,SP» (n = 2 →
  «tst -(SP)»; > 0xFFFF — fatal) → FP: «mov R5,-(SP); mov SP,R5»; эпилог симметрично
  («add #n,SP» после восстановления CSR, CFI-строки пропускаются); CFI
  (.cfi_def_cfa_offset/.cfi_offset/.cfi_restore/.cfi_def_cfa_register R5); naked;
  eliminateCallFramePseudoInstr (VLA: ADJCALLSTACK → SUB/ADD SP).
- `PDP11MachineFunctionInfo.{h,cpp}` — CSR-байты, sret-регистр, vararg-FI;
  `createMachineFunctionInfo`.
- `PDP11AsmPrinter.{h,cpp}`, `PDP11MCInstLower.{h,cpp}` — опкод по CodeGenToMC (−1 →
  fatal «не CodeGen-форма»); GenOp-тройки: reg → (0, Rn, 0), imm/символ → (27, PC,
  imm|выражение); память — тройка cgmem; ветви → MCSymbolRefExpr; RET → RTS PC;
  PUSH/POP → `-(SP)`/`(SP)+`; CALL → JSR PC + режим 1/67/37; порядок src, dst
  аппаратный; RMW-дубль `$src1` не переносится.
- `PDP11.td` — includes TD; `RemapAllTargetPseudoPointerOperands<GR16>` (обязателен в
  LLVM 23); AsmWriter с PassSubtarget; asm-matcher НЕТ (парсер ручной).

**Ассемблерный вывод:** единый ВОСЬМЕРИЧНЫЙ текст через новый хук
`MCAsmInfo::printInt` (ОБЩИЙ код MC: MCAsmInfo.h/.cpp, MCExpr.cpp, MCAsmStreamer.cpp;
дефолт — десятичный, прочие таргеты не изменились) — данные, .zero/.comm/.p2align/
.file/.loc/ULEB/.cfi_*. Критерий «asm-вывод llc собирается нашим же ассемблером,
объекты байт-в-байт» — двойная проверка синтаксиса в RUN-строках (§1).

**Отступления от плана E2 (все зафиксированы в PDP11.md §20):** минимальный
ISelLowering появился на E2.3 вместо E2.4 (ExpandIRInstsPass разыменовывает
getTargetLowering() до ISel, §5 п.50); минимальный SUB/ADD SP-пролог — на E2.4 вместо
E2.6 (без выделения кадра X(SP)-смещения указывают в кадр вызывающего); форма MOV_im
(иначе «MOV #imm,mem» не селектируется); машинные ветви — CodeGen-only BR_cg/Bcc_cg;
символы — режим 27 «#sym» (не 67: 67/PC-rel — режим PIC, E7); парные авто± «CMP
-(SP),-(SP)» не используются (модель-зависимый класс (а) §1.4 п.3; одиночные «tst
-(SP)»/«tst (SP)+» реализованы); musttail диагностируется самой целью (в LLVM 23
общей диагностики нет); libcall'ы функций памяти описаны уже на E2.7 (план считал,
что «на E2 libcalls нет»); быстрые случаи setcc §7.6 (SXT/CLR;ADC) отложены на E4.

### 3.6 Дефекты, найденные финализацией E2.7 (сжатая замена прежнего §3.11)

Досмотр покрытия ТЗ §17 (+10 тестов) нашёл четыре дефекта — не честный отказ, а краш,
мусорный код или несобираемый текст; все исправлены в E2.7:
1. **libcall'ы функций памяти падали access violation** (`llvm.memcpy` > 16 байт,
   memset/memmove): без целевой записи в `RuntimeLibcalls.td` реализация libcall'а
   приходит с ПУСТЫМ именем → LowerCall строил std::string из nullptr. Исправление:
   `PDP11SystemLibrary` (memcpy/memmove/memset) + защита в LowerCall (§5 п.65).
2. **Новый пайплайн llc падал на -O1/-O2** (assert LiveIntervals «Cannot create empty
   or backwards segment»), если ISel создал блоки не по порядку номеров (switch, ромб
   select) — ОБЩИЙ баг LLVM: `UnreachableBlockElim` перенумеровывает блоки, но сообщает
   «не изменено» → устаревший SlotIndexes; воспроизводится на MSP430. Исправлен в
   `llvm/lib/CodeGen/UnreachableBlockElim.cpp` (§5 п.66).
3. **Стековый i8/i1-аргумент читался байтом** («Cannot select: load (s8)»): DAGCombiner
   сужал «trunc (load i16)» до легализации. Исправление: shouldReduceLoadWidth → false
   (§5 п.67).
4. **FP-кадр > 32К давал несобираемый asm** («-102324(R5)»): eliminateFrameIndex
   нормализует отрицательные смещения по модулю 2^16; положительные > 65535 — fatal
   (стековый аргумент при кадре почти 64К: заворачивание дало бы тихо неверный адрес —
   найдено при ревизии); кадр > 64К — fatal пролога (§5 п.68).
Плюс честные диагностики вместо мусора: invoke/landingpad/catchswitch/funclet —
report_fatal_error в ISel по факту EH-инструкций, НЕ по hasPersonalityFn (§5 п.69);
libcall без описанной реализации — fatal в LowerCall.

Проверено на E2.7: CodeGen/PDP11 24/24; стандартные 9 путей — 1136 (1080 PASS +
55 Unsupported + 1 XFAIL); расширенный прогон — 6789 (6715 + 58 + 16), 0 провалов;
TargetParserTests 29/29; сборка контроля — 0 предупреждений MSVC; сборка
пользователя — §6. Три X86-теста `fsafdo_*` требуют llvm-profdata (собран в контроле).

### 3.7 Инварианты E2 — правила, подтверждённые практикой (обязательны и в E3+)

1. **Паттерн-«копия» `(set RC:$dst, RC:$src)` НЕ объявлять** — TableGen генерирует
   всесъедающую ветку матчера без проверки opcode (наш `or` сморфился в замкнутый
   `MOV_rr t5(t5)`). Копии — только COPY → expandPostRAPseudo → copyPhysReg (§5 п.54).
2. **Двухадресные формы в custom inserter (SSA-фаза, §5 п.91): dst и tied-src —
   РАЗНЫЕ vreg**, как в выходе ISel; копии «dst = COPY src» вставит
   TwoAddressInstructionPass после PHIElim (выход из SSA). Явная связка
   «%t = COPY %y; %t = COM_r %t» в inserter даёт два определения %t в SSA-форме
   (MachineVerifier: «Multiple virtual register defs in SSA form»). Проверка
   совпадения tied-операндов («Two-address instruction operands must be
   identical») включается только после TwoAddressInstructionPass. (Правка E3.2:
   прежняя формулировка «через COPY в inserter» опиралась на несуществующее
   сообщение верификатора и на практике нарушала SSA.)
3. **CopyFromReg аргумента — от VIRTUAL регистра + `MRI.addLiveIn`** (§5 п.55).
4. **analyzeBranch: терминатор-не-ветвь (RET) → «не analyzable»** (§5 п.56).
5. **Флаги:** каждая форма, ставящая флаги, — `Defs = [PSW]`; читающая флаги —
   `Uses = [PSW]` (Bcc; в E3 — ADC/SBC/ROL/ROR/SXT, §4). CMP и Bcc в одном блоке,
   между ними ничего флагового; ромб SELECT_cg — оба phi-предка СВЕЖИЕ безфлаговые
   блоки (спиллы RegAllocFast `MOV_mr` ставят N/Z и могут встать между CMP и Bcc,
   §5 п.60). COPY-псевдо PSW не декларирует — внутри флаговой цепочки использовать
   реальные формы (MOV_rr).
6. Двухадресные RMW-формы: `Constraints = "$src1 = $dst"`.
7. Новая CodeGen-форма = строка InstrMapping (PDP11MCRel) + случай в MCInstLower +
   размер в getInstSizeInBytes (если форма переживает ISel).
8. imm только в −32768..65535 (assert эмиттера; диагностика ассемблера).
9. Каждый новый тест — по шаблону RUN §1 (оба пайплайна, -O2, верификатор, двойная
   проверка синтаксиса); тесты только на -O0 скрывали краш new-PM (§5 п.66, 72).
10. Смещения кадра: нормализация отрицательных по модулю 2^16; > 65535 — fatal; кадр
    > 64К — fatal (§5 п.68).
11. Общий код LLVM правится только при необходимости; каждый файл — в §6 с
    обоснованием и пометкой «кандидат в upstream».

### 3.8 Итоги E3.1 — имена libcall'ов и fallback-пути (что построено)

- **Общий код (один заход):** `PDP11SystemLibrary` в
  `llvm/include/llvm/IR/RuntimeLibcalls.td` —
  `(add (sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut,
  PDP11DefaultOptOutInt128, PDP11AtomicOptOut,
  DefaultRuntimeLibcallImpls_f128))`: **196 имён** (сверено декодированием
  `SystemAvailableImpls` блока pdp11 в `RuntimeLibcalls.inc`:
  `e31-decode-bitset.ps1 -Arch pdp11 -Names`, эталон `e31-pdp11-set.txt`):
  целые i16/i32/i64 — 28 (`__{mul,div,mod,udiv,umod}{hi,si,di}3`,
  `__{ashl,ashr,lshr}{hi,si,di}3`, `__clz{si,di}2`, `__popcount{si,di}2`);
  soft-float f32/f64 — 42 (`__{add,sub,mul,div}{sf,df}3`,
  `__{eq,ne,ge,lt,le,gt,unord}{sf,df}2`, `__powi{sf,df}2`, `__extendsfdf2`,
  `__truncdfsf2`, `__fix{,uns}{sf,df}{si,di}`, `__float{,un}{si,di}{sf,df}`);
  libm f32/f64 — 114; memcpy/memmove/memset; malloc/calloc/free; fenv (4);
  `__clear_cache`, `__llvm_deoptimize`. Opt-out: i8 (5), i128 (22 — фильтр по
  `Provides`), `__mulosi4`/`__negsi2`/`__negdi2`, f16/bf16 без f128 (17), f128
  (81 — готовый фильтр `_F128`), `_chk` (3), атомики (129 — `!foreach` по
  `LibCalls__sync`/`LibCalls__atomic`/размерам 1..16), EH `_Unwind_Resume`/
  `__cxa_end_cleanup`.
- **`PDP11TargetLowering` (действия сгруппированы и прокомментированы):**
  mul/div/rem i16 — LibCall (генерик сам строит вызовы); сдвиги i16/i32/i64 —
  Custom (`LowerShiftLibCall`; i32/i64 — в `ReplaceNodeResults` один вызов,
  кроме сдвига на константу, кратную 16, — тот генерик раскладывает
  пересылками слов); CTPOP/CTLZ/CTTZ i16/i32/i64 — Custom (`LowerBitCounting`,
  `lowerCTTZ16`, `lowerCTTZWide`, `makeBitCountingLibCall` + хук
  `splitValueIntoRegisterParts`); SDIVREM/UDIVREM i16 — Custom → sdiv + srem
  (`LowerDIVREM`); MULHS/MULHU/SMUL_LOHI/UMUL_LOHI i16 — Expand; UMULO/SMULO
  i16/i32/i64 — Custom → честная диагностика `reportFatalMulOverflow`
  (E3.8/E3.14); `isCheapToSpeculateCttz/Ctlz` → true. Soft-float f32/f64 —
  без целевого кода (генерик, SofterFloat; CC-таблицы не менялись).
- **Исправлен дефект E2.4** (`PDP11InstrInfo::storeRegToStackSlot`/
  `loadRegFromStackSlot`): проверка шла по `GR16AllocRegClass.contains(Reg)`,
  а `contains` не понимает виртуальные регистры — явный спилл на -O2 (Greedy)
  был бы фатальным (скрывалось свёрнутыми спиллами RegAllocFast); теперь по
  классу (`GR16AllocRegClass.hasSubClassEq(RC)`).
- Тесты: `libcalls.ll` (новый: mul/div/rem i16/i32/i64, sdivrem/udivrem,
  сдвиги, подсчёт битов, soft-float — арифметика, сравнения как значение,
  преобразования, память, аргументы/возврат; CHECK на ровно один вызов на
  операцию), `unsupported.ll` (переработан), `libcalls-mem.ll` (шапка).
  Проверка: CodeGen/PDP11 25/25; 9 наборов — 1137; расширенный — 5652;
  TableGen 5/5; sweep 120/120 + 40 round-trip; сборка пользователя и стенд
  повтора — §6.

### 3.9 Итоги E3.2 — логика i16: and / xor / not / bswap (что построено)

- **Только код цели** (`llvm/lib/Target/PDP11/`), действий легализации нет —
  всё паттернами `PDP11InstrCodeGen.td`:
  - `and x, c` → `bic #~c, x`: Pat на `BIC_ir` с `SDNodeXForm inv16imm`
    (инверсия маски; тип константы i32, чтобы `InstrEmitter` не расширил её
    знаком до отрицательной: маски печатаются беззнаково — `#177400`,
    `#177776`, `#100000` — как в ТЗ §7.4);
  - `and x, y` → `com t; bic t, x`: псевдо `AND_rr` (usesCustomInserter,
    раскрытие в `EmitInstrWithCustomInserter`: `%t = COM_r %src2;
    %dst = BIC_rr %src1, %t`, у tied-пар разные vreg — §3.7 п.2);
  - `xor x, y` → `xor Rsrc, Rdst`: `XOR_rr` (RMW-класс; канонический `XOR`
    получил `PDP11MCRel<"XOR", 1>`; в MCInstLower ведущий регистр — ОДИН
    MCOperand, не GenOp); `xor x, c` → псевдо `XOR_ir` (inserter:
    `%t = MOV_ir c; %dst = XOR_rr %src1, %t`); `xor x, −1` → `COM_r`
    (паттерн `not`, специфичнее общих xor-паттернов);
  - `llvm.bswap.i16` → `SWAB_r`;
  - читающие однооперандные формы (`COM/INC/DEC/NEG/SWAB_r`) стали
    двухадресными (`$src = $dst`, вход `$src`), `CLR_r` — без входа;
  - `and_su` (вход BIT-паттернов) получил предикат `hasOneUse` — до E3.2
    его не было, BIT поглощал и многоразовое `and`.
- **Побочно заработали** (были «Cannot select»): `zext i8 → i16` от усечённого
  значения, маски i1, `fneg`/`fabs` soft-float (знак в старшем слове:
  `xor` / `bic #100000`), VLA нечётного размера («add #1; bic #1»), i32/i64
  and/xor (пословно).
- **Инструмент (общий код):** поддержка PDP11 в
  `llvm/utils/UpdateTestChecks/asm.py` (`ASM_FUNCTION_PDP11_RE`,
  `scrub_asm_pdp11`, обработчик `pdp11`) + тест
  `llvm/test/tools/UpdateTestChecks/update_llc_test_checks/pdp11-function-name.test`
  (`Inputs/pdp11_function_name.ll{,.expected}`): `update_llc_test_checks.py`
  генерирует CHECK-строки для PDP11.
- **Попутно:** предупреждение clang `-Wunused-private-field` в
  `MCTargetDesc/PDP11MCCodeEmitter.cpp` (неиспользуемое поле `Ctx` с E1) —
  устранено.
- Тесты: `and-or-xor.ll` (новый: and/xor/or × {reg,reg}/{reg,imm}, not, bswap,
  `and x, ~y`, zext i8, маска i1, BIT-паттерны, многоразовое `and` в cmp,
  i32/i64, fneg/fabs, VLA; MIR-проверка критерия шага: `COM_r` → `BIC_rr`
  вплотную, без копий-циклов — RUN-строки `-stop-after=finalize-isel` в обоих
  пайплайнах), `unsupported.ll` (убраны and, xor, bswap, zext, fneg, fabs).
  Существующие тесты не менялись: asm/объекты всех прежних позитивных тестов
  байт-в-байт равны E3.1 (стенд повтора, фаза 2, кроме известного `call.ll`
  -O2). Проверка: CodeGen/PDP11 26/26; 9 наборов — 1138; расширенный — 5652;
  sweep 126/126 + 42 round-trip; сборка пользователя и стенд повтора — §6.

### 3.10 Итоги E3.3 — многословные ADD/SUB i32/i64 (что построено)

- **Только код цели**, новых действий легализации нет:
  - `ReplaceNodeResults(ADD/SUB i32/i64)` (действие Custom с E2.4) строит
    целевой узел `PDP11ISD::ADD32/ADD64/SUB32/SUB64` (результат — 2/4 слова
    i16 lo…hi, операнды — слова a0…, b0…; слова — `EXTRACT_ELEMENT`-каскад,
    общий хелпер `getWideWords`, им же пользуется cttz i32/i64) и возвращает
    его слова, упакованные в `BUILD_PAIR` — контракт `CustomLowerNode`: по
    одному значению на результат узла (канон ARM `ExpandREAD_REGISTER`);
  - узел матчатся псевдо `ADD32/ADD64/SUB32/SUB64` (usesCustomInserter, без
    tied-операндов); вторая операнда — константа → псевдо `ADD32I/ADD64I`
    (слова константы — `i16imm`; «x − c» до узла не доходит: DAGCombiner
    канонизирует в «add x, −c», поэтому форм SUB…I нет);
  - раскрытие `EmitInstrWithCustomInserter` (FinalizeISel, SSA) — единый цикл:
    `a[0] += b[0]`; для I = 1..n−1: { a[J] += C для J = I..n−1; a[I] += b[I] } —
    ровно последовательность §7.4 («ADD b0,a0; ADC a1; ADC a2; ADC a3;
    ADD b1,a1; ADC a2; ADC a3; ADD b2,a2; ADC a3; ADD b3,a3»; вычитание —
    SUB/SBC симметрично); в форме …I нулевые слова константы пропускаются
    вместе с их ADC («+1» = «add #1,lo; adc hi», «+0x10000» = «add #1,hi»);
    слова с мёртвым результатом не вычисляются (inserter считает до последнего
    живого слова — DeadMachineInstructionElim не удаляет команды с def PSW);
    результаты псевдо заменяются итоговыми vreg (`replaceRegWith`);
  - новые формы: `ADC_r`/`SBC_r` (одноместные RMW, tied, **Uses = [PSW]**,
    Defs = [PSW]) → CodeGenToMC `ADC`/`SBC`; размер 2; MCInstLower —
    однооперандный список;
  - NEG i32/i64 и «c − x» — общая форма (нули материализуются «mov #0»).
- **Проверено моделью:** `e33-sim.py` — симуляция порождаемой цепочки (слова +
  флаг C) против больших чисел Python: 809 604 случая (i32 исчерпывающе по
  граничным словам × 4 формы, случайные и граничные для i64), 0 расхождений;
  отрицательный контроль `e33-sim-naive.py`: наивный порядок «add lo; add hi;
  adc …» неверен ровно на случае §7.4 (0x0000FFFFFFFFFFFF + 1 →
  0x00010000FFFF0000 вместо 0x0001000000000000).
- **Побочно начали компилироваться** (был fatal «ADD/SUB i32/i64 — этап E3»):
  `llvm.{u,s}add/sub.with.overflow i32/i64` — значение (генерик сворачивает
  UADDO в ADD32); `mul i32 %x, 3` после замены на shl+add (shl — libcall);
  i128 add доходит до честного «сравнения i32/i64». Бит переполнения, GEP с
  i32-индексом и т.п. — по-прежнему честный fatal (сравнения — E3.4/E3.5).
- Тесты: `i32.ll` (16 функций), `i64.ll` (15), `i64-carry.ll` (8) — новые;
  CHECK/OPT-строки сгенерированы `update_llc_test_checks.py` (поддержка —
  E3.2), вручную — MIR-проверки критерия (RUN `-stop-after=finalize-isel`,
  оба пайплайна: `ADD_rr`/`ADC_r`/`SUB_rr`/`SBC_r` вплотную, для i64 — все 10
  команд §7.4 по порядку, без SETCC/SELECT_cg) и OBJ (кодировки: `adc R1` =
  41 0b, `sbc R1` = 81 0b); `i32-diag.ll` — фатальные секции ADD/SUB убраны
  (остались сравнения); `unsupported.ll` — секция `uaddov` (бит переполнения
  → fatal сравнений). Существующие тесты не менялись (стенд повтора: байт-в-
  байт с E3.2, кроме известного `call.ll` -O2). Проверка: CodeGen/PDP11
  29/29; 9 наборов — 1141; расширенный — 5652; sweep 144/144 + 48 round-trip;
  сборка пользователя и стенд повтора — §6.
- **ДЕФЕКТ E2.5, НАЙДЕННЫЙ НА E3.3 (не исправлен — вне шага; КРИТИЧНО:
  молчаливый неверный код): phi-копии между сравнением и условной ветвью.**
  `llvm::findPHICopyInsertPoint` (PHIEliminationUtils.cpp) ставит копию
  источника PHI перед первым ТЕРМИНАТОРОМ блока-предка; CMP/TST/BIT у нас
  терминаторами не являются → копия оказывается между сравнением и `Bcc`, а
  после RA (или свёрткой RegAllocFast в спилл) это `MOV`, который ставит N/Z —
  ветвь читает чужие флаги. На -O1/-O2 защиту E2.5 («свежие» блоки copyT/copyF
  ромба SELECT_cg) снимает Early Tail Duplication: copyT содержит только `BR`,
  `TailDuplicator::duplicateSimpleBB` сворачивает его и переправляет `Bcc`
  сразу в merge — копия истинного значения попадает в блок сравнения.
  Проявляется, когда phi-копия не свернулась в регистр (давление, спиллы):
  - **-O0:** `br i1 %c, label %merge, label %other`, где merge начинается с
    PHI (в т.ч. циклы с phi на обратном ребре) — воспроизводитель
    `R:\etc\temp\opencode\e33-phi.ll` (`phi_edge`, `phi_fall`, `loop_phi`:
    `tst R1; mov R0, 4(SP); beq` — `beq` читает Z от `mov`, а не от `tst`);
  - **-O1/-O2:** select под давлением — `e33-sel.ll` (`sel_press`: `tst R2;
    mov R0, R2; beq`); то же на сборке пользователя с кодом E3.2 (проверено
    2026-12-17) — дефект с E2.5, к E3.3 отношения не имеет;
  - **в наборе закреплён один неверный код:** `call.ll: farloop` на -O0 (оба
    пайплайна): `cmp R1, R2; mov R1, 10(SP); mov R0, 12(SP); bge` — CHECK-строки
    с E2.6 фиксируют ошибочную последовательность. Скан всех позитивных
    тестов `-O0/-O1/-O2` × оба пайплайна (`e33-scan-hazard.ps1`): единственное
    срабатывание; новые тесты E3.3 чисты. Ветви только по C (`bcs/bcc`) при
    этом верны — MOV флаг C не трогает; неверны eq/ne/знаковые/`bhi/blos`.
  Цепочки ADD/ADC/SBC дефекта не касаются: они внутри блока, а копии PHIElim
  вставляет только перед терминатором.
  **Проект исправления (предложение: отдельный шаг ДО E3.4/E3.5, которые
  строят новые CMP+Bcc):** сделать пару «сравнение + ветвь» неразрывной для
  всех generic-проходов — (а) одно псевдо-терминатор `BRCC` с операндами
  сравнения (без PSW-операндов), раскрываемое в CMP+Bcc после RA
  (`expandPostRAPseudo` или pre-emit); `analyzeBranch` возвращает Cond =
  [опкод сравнения, операнды…, опкод Bcc], `insertBranch`/`reverseBranchCondition`/
  BranchRelaxation работают по Cond; вставка SELECT_cg сливает предыдущий CMP
  в ветвь; или (б) `isTerminator` на форме сравнения, выбираемой ТОЛЬКО
  паттернами ветвей (+ тот же analyzeBranch). Частичные меры не годятся:
  явные копии в copyT/copyF (канон MSP430 Select16) чинят только select (PHI
  в общем CFG остаётся); «утопить CMP к ветви» post-RA ломается, когда копия
  портит регистр-операнд сравнения (`tst R2; mov R0, R2; bcc`).

---

## 4. ПЛАН ЭТАПА E3 — типы i1/i8/i32/i64, сдвиги, умножение/деление, многословные сравнения

> Рамка этапа (PDP11.md §2): «типы i1/i8/i32/i64, сдвиги, умножение/деление
> (EIS/libcall), сравнения многословных значений»; критерий готовности — **тесты по
> типам** (ТЗ §17). Ориентиры ТЗ: §7.4 (легализация типов и операций), §7.5 (байтовые
> операции), §8 (сдвиги, умножение/деление), §11 (libcall'ы, EIS/FIS-контроль), §12
> (переходы, SOB), §1.4 (флаги, модель-зависимые формы). **Выполнение: E3.1–E3.2
> завершены 2026-12-16 (итоги — §3.8, §3.9), E3.3 — 2026-12-17 (итоги — §3.10;
> статус и отступления — в начале каждого шага); следующий шаг — только по явному
> указанию пользователя; предложение: сначала отдельный шаг-исправление дефекта
> E2.5 «phi-копии между CMP и Bcc» (§3.10) — на нём строятся E3.4/E3.5.**

### 4.1 Правила выполнения этапа

- **Один шаг за сессию:** реализация → контрольные lit (новые + затронутые) →
  регрессия 9 путей (§1) → фиксация (этот файл: §3 — что построено, §4 — отметка о
  шаге и отклонения; README таргета; PDP11.md §20 — строка шага с решениями) →
  остановка. Следующий шаг — только по явному указанию пользователя.
- **Один шаг = одна доработка.** Если по ходу выяснилось, что объём вдвое больше
  ожидаемого — остановиться на корректном промежуточном состоянии (рабочий код или
  честная диагностика), зафиксировать и предложить пользователю разделить остаток
  (точки деления отмечены в E3.1, E3.6 и E3.12).
- **Никаких «Cannot select» в объёме E3:** операция либо селектируется, либо идёт
  libcall'ом (имя зарегистрировано), либо даёт честный целевой fatal с владельцем
  (строка в `unsupported.ll`). Реализуя пункт — убрать его строку и RUN-строку из
  `unsupported.ll` и добавить позитивный тест.
- Новый тест — по шаблону RUN §1; имена тестов — по ТЗ §17 (существующие
  `arith-i16.ll` = add/sub, `branches.ll` = br). CHECK-строки по возможности
  генерировать `update_llc_test_checks.py` (поддержка цели — E3.2).
- Существующие тесты — часть регрессии: вывод меняется только осознанно (например,
  паттерны INC/DEC/CLR не добавлять — E4).
- Общий код LLVM — только при необходимости (в E3 это прежде всего
  `RuntimeLibcalls.td` — один заход в E3.1); после правки общего кода —
  пользовательская сборка с инструментами (§1 грабля 5) и расширенный прогон.
- Решения и отступления шага — в PDP11.md §20 в конце шага (одна строка «E3.N»).

### 4.2 Рамки и решения, чтобы не расползаться

- **Типы:** легален только i16 (GR16Alloc); i1/i8 — Promote; i32/i64 — Expand (пары
  слов lo/hi; значения — отдельные vreg, РЕГИСТРОВЫЕ ПАРЫ GR32Pair нужны только
  командам EIS: MUL/DIV/ASHC).
- **Операции i32/i64:** ADD/SUB (E3.3), сдвиги (E3.12), сравнения (E3.4–E3.5) — Custom;
  and/or/xor, select, sext/zext/trunc, load/store, константы, NEG, bswap — generic
  (проверять тестами); mul/div/rem — libcall (кроме i16: mul при +mul, sdiv/srem при
  +eis).
- **Инструкции EIS по features:** `setOperationAction(…, HasEIS ? Custom : LibCall)`
  в конструкторе TargetLowering (ТЗ §11); таблицы действий сгруппировать и
  прокомментировать. `+eis` подразумевает `+mul`; vm1g — `+mul` без EIS; generic/vm1a/
  lsi11 — без EIS. Канонические MUL/DIV/ASH/ASHC несут Predicates — AsmPrinter
  проверит feature по STI (согласовано с селекцией).
- **Libcall'ы:** libgcc-имена из `DefaultRuntimeLibcallImpls` (ТЗ §8.3, §11, §15.2);
  ABI libcalls — общий ccc §7.2 (ТЗ §15.2: без спец-CC, в отличие от MSP430_BUILTIN).
- **Флаги:** цепочки через PSW (ADD/ADC, SUB/SBC, ASL/ROL, CLC/ROR, TST/SXT,
  MOV/SXT) — у читающих форм `Uses = [PSW]` (инвариант §3.7 п.5); тест с давлением на
  регистры на -O0 и -O2 для каждой цепочки.
- **Пары и нечётные регистры:** MUL i16 → GR16Odd; полное произведение, DIV, ASHC →
  GR32Pair (чётный — старшее слово).
- **Циклы SOB:** только НАЗАД (0..63 слова); счётчик — vreg GR16Alloc, PHI в теле
  цикла; libcall вместо цикла — только по правилам ТЗ §8.1 (minsize,
  `-pdp11-shift-loops=false`).
- **Владельцы вне E3** — таблица §4.5 (быстрые случаи setcc, RMW-память, атомики,
  varargs/tailcall/interrupt, Clang, PIC, runtime — E4…E7).

### 4.3 Шаги E3 (14; в скобках — ожидаемый размер: S ≤ ~100 строк цели, M, L)

Общее для каждого шага: контрольная сборка `LLVMPDP11CodeGen llc`, 0 предупреждений
MSVC; регрессия 9 путей; фиксация. «Убрать из unsupported.ll» = удалить секцию,
RUN-строки и CHECK-префикс. Зависимости: E3.1 → все шаги с libcall'ами; E3.2 → E3.3,
E3.5, E3.6; E3.3 → E3.4 → E3.5; E3.6 → E3.10 (нужна форма MOVB_rr); E3.7 → E3.8 →
E3.9, E3.12 (ASHC); E3.10 → E3.11 → E3.12; E3.10 → E3.13 (индекс×2). Файлы `i32.ll`,
`i64.ll` растут по шагам.

#### E3.1 — Имена libcall'ов и fallback-пути через libcall [M]
**Доработка:** `PDP11SystemLibrary` (`llvm/include/llvm/IR/RuntimeLibcalls.td`, ОБЩИЙ
код) получает ВСЕ имена, нужные цели (ТЗ §11, §15.2) — один заход в файл (правка
перестраивает почти всё, §1 грабля 5); всё, что без инструкций, идёт libcall'ом вместо
«Cannot select» / «unsupported library call operation».
- Имена: mul/div/rem i16/i32/i64 (`__mulhi3`, `__divhi3`, `__udivhi3`, `__modhi3`,
  `__umodhi3`, `__mulsi3`…), сдвиги i16/i32/i64 (`__ashlhi3`, `__ashrhi3`,
  `__lshrhi3`, `__ashlsi3`…), soft-float f32/f64 (арифметика, сравнения,
  преобразования — `__addsf3`, `__extendsfdf2`, `__fixsfsi`, `__floatsisf`…),
  clz/popcount i32/i64 (`__clzsi2`, `__clzdi2`, `__popcountsi2`,
  `__popcountdi2`), память (с E2.7).
  Способ — MSP430-паттерн `(sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut)`:
  в opt-out — всё, чего НЕ будет в runtime (§15): целые i8/i128, f16/bf16/f80/f128/
  ppcf128, `_chk`, new/delete, vecfuncs, `__sync_*` (до шага атомик E4),
  `__stack_chk_*`. Точный перечень opt-out — фиксация в §20. Вариант «явный список
  add» длиннее и опаснее пропуска — не выбирать.
- `PDP11TargetLowering` (конструктор): для i16 `setOperationAction({MUL, SDIV, SREM,
  UDIV, UREM, SHL, SRA, SRL}, MVT::i16, LibCall)` — fallback, который E3.7, E3.9,
  E3.10, E3.11, E3.12 заменят командами и циклами; i32/i64 — без изменений (тип
  Expand: генерик сам разворачивает mul/div/rem в libcall, когда имя есть; разведка
  при планировании: MSP430 с тем же положением типов — нет легального i32 и
  FP-регистров — даёт `call #__mspabi_divli` и soft-float libcall'ы без целевого кода,
  `F:\etc\temp\opencode\e3-probe\msp-float.ll`).
- Подсчёт битов (CTPOP/CTLZ/CTTZ): имён `hi` и `ctz` в таблице нет (есть только
  `__clzsi2/di2`, `__popcountsi2/di2`; cttz generic раскладывает через ctpop), а для
  ЛЕГАЛЬНОГО типа generic ExpandNode libcall не строит (LegalizeDAG.cpp:3260).
  Поэтому: i32/i64 — `setOperationAction({CTPOP, CTLZ, CTLZ_ZERO_POISON}, {i32, i64},
  LibCall)` (ExpandIntRes_* сам строит libcall — LegalizeIntegerTypes.cpp:4419; CTTZ
  i32/i64 — generic через CTPOP); i16 — Custom: `LowerOperation` расширяет операнд
  до i32 по образцу generic-промоции (LegalizeDAG.cpp:5536: zext; для CTTZ установить
  бит 16; для CTLZ вычесть 16; результат — trunc) и оставляет узел i32 генерику.
  НЕ оставлять CTPOP/CTLZ i32 с действием Expand при Custom для i16: генерик
  разложит узел i32 обратно в два узла i16 (LegalizeIntegerTypes.cpp:4437) —
  бесконечная легализация.
- Разведка ДО правок у нас: что генерик делает с f32/f64 на нашей CC (константы,
  аргументы/результаты — слова на стеке / в R0.., сравнения, преобразования). Если
  что-то падает «Cannot select» (нет легального представления f32 для CopyToReg) —
  soft-float вынести в отдельный шаг E3.1b, имена всё равно зарегистрировать.
- ABI libcalls — общий ccc (первый аргумент ≤ i16 → R0, остальные — стек, снимает
  вызывающий); runtime (E7) обязан соответствовать.
- Тесты: `libcalls.ll` (ТЗ §11: «перебирающий все ISD-операции на всех типах»):
  mul/sdiv/srem/udiv/urem i16/i32/i64, shl/sra/srl i16, ctpop/ctlz/cttz i16/i32,
  fadd/fsub/fmul/fdiv/fcmp × f32/f64, fptosi/sitofp/fptrunc/fpext, load/store/
  аргументы/возврат float — CHECK `jsr PC, __mulhi3` и т.п., снятие аргументов после
  вызова. Обновить libcalls-mem.ll (шапку), call.ll/frame.ll/pointers.ll, если вывод
  изменился (gep с переменным индексом и VLA с i16-элементами теперь идут через
  `__ashlhi3`).
- unsupported.ll: убрать mul, div, shl, gepvar, ctpop, float.
- Критерий: libcalls.ll PASS по шаблону RUN; ни одного «Cannot select»/«unsupported
  library call» на перечисленных операциях; регрессия зелёная; сборка пользователя
  пересобрана с инструментами (общий td) и проверена стендом повтора (§6).

   **СТАТУС (2026-12-16): ВЫПОЛНЕН; код и тесты в рабочем дереве, ждут коммита
   пользователя («PDP11 E3.1»). Критерии шага выполнены:** `libcalls.ll` PASS
   по шаблону RUN (оба пайплайна × -O0/-O2, верификатор, obj/objdump, двойная
   проверка синтаксиса); ни одного «Cannot select»/«unsupported library call»
   на перечисленных операциях (79 проб-файлов, -O0/-O2, оба пайплайна);
   регрессия зелёная (9 наборов — 1137, расширенный — 5652, TableGen — 5/5,
   sweep — 120/120); сборка пользователя пересобрана с инструментами (632
   шага, 0 предупреждений) и проверена стендом повтора (224/224 RUN-строк;
   байт-в-байт 78 из 80 — расхождения только прежние, `call.ll` -O2 farloop).
   Что построено — §3.8; решения — PDP11.md §20 (строка E3.1); уроки — §5
   п.81–90.
   **Отступления от буквы плана шага выше** (по разведке, подтверждённой
   прогонами): (1) сдвиги и подсчёт битов — Custom → libcall, а не действие
   LibCall (для скалярного сдвига и для CTLZ/CTTZ генерик его не реализует; для
   CTPOP i32/i64 LibCall работал бы, но строил бы SETCC/SRL-обвязку); сдвиг
   i32/i64 на константу, кратную 16, — генерику (пересылка слов); (2) cttz:
   слово — ctpop((x−1) & ~x) (BIC + `__popcountsi2`), i32/i64 — по словам с
   select (для 0 — ширина типа); тождество целиком — после E3.3; (3) i16
   MULHS/MULHU/SMUL_LOHI/UMUL_LOHI — Expand (узлы mulh при этом недостижимы:
   создатели проверяют isOperationLegalOrCustom), SDIVREM/UDIVREM i16 —
   Custom → sdiv + srem; (4) `isCheapToSpeculateCttz/Ctlz` = true — иначе на
   -O1+ CodeGenPrepare превращает `llvm.ctlz/cttz(x, i1 false)` в «icmp eq» +
   ветвление (сравнение i32/i64); (5) `llvm.{s,u}mul.with.overflow` i16/i32/
   i64 — честная диагностика (E3.8/E3.14), ветвление по fcmp — владелец E3.4
   (int-результат libcall'а сравнения), fneg/fabs — E3.2 (and/xor); (6) libm
   f32/f64 и fenv оставлены в Default (в §15 не описаны — вопрос к E7: нет
   libm в runtime → добавить в opt-out). **Приём с `setLibcallImpl` не
   понадобился:** после восстановления контроля полная пересборка занимает
   ~5 минут, td правился сразу, сверка KEEP — до правки lowering.
   **Осталось владельцам:** E3.2 — fneg/fabs; E3.4/E3.5 — ветвление по fcmp;
   E3.8/E3.14 — умножение с переполнением; E3.10 — `sext i16 → i32` (сейчас
   `__ashrhi3(x, 15)`); E3.10–E3.12 — сдвиги командами/циклами (CHECK-строки
   `libcalls.ll` обновить); E4 — кандидаты: fpext/fptrunc (generic-раскладка
   со сдвигами внутри softened-типа), cttz i32/i64 (2/4 вызова).
   Ниже — разведка шага, сохранённая как обоснование решений; всё, помеченное
   [чтение], подтверждено прогонами E3.1; реализованы пункты (а), (б), (д),
   (е); (в) — по словам (см. выше); (г) — Expand + диагностика overflow-
   интринсиков.
   - **Состав `DefaultRuntimeLibcallImpls` — 459 имён** (декодировано из битов
     Lanai контрольного `RuntimeLibcalls.inc`; Lanai = Default +
     `__stack_chk_{fail,guard}`; урок §5 п.76). Для PDP-11 **остаётся (KEEP,
     196):** целые i16/i32/i64 — 28: `__{mul,div,mod,udiv,umod}{hi,si,di}3`,
     `__{ashl,ashr,lshr}{hi,si,di}3`, `__clz{si,di}2`, `__popcount{si,di}2`;
     soft-float f32/f64 — 42: `__{add,sub,mul,div}{sf,df}3`,
     `__{eq,ne,ge,lt,le,gt,unord}{sf,df}2`, `__powi{sf,df}2`, `__extendsfdf2`,
     `__truncdfsf2`, `__fix{,uns}{sf,df}{si,di}`, `__float{,un}{si,di}{sf,df}`;
     libm f32/f64 — 114 (51 функция × {f32, f64} + 12 `__*_finite`); прочее —
     `memcpy/memmove/memset`, `malloc/calloc/free`,
     `fegetenv/fesetenv/fegetmode/fesetmode`, `__clear_cache`,
     `__llvm_deoptimize`. **Уходит (opt-out, 263):** i8 — 5:
     `__{mul,div,mod,udiv,umod}qi3`; i128 — 22: `__{div,mod,udiv,umod}ti3`,
     `__clzti2`, `__popcountti2`, `__fix{,uns}{sf,df,hf}ti`, `__fix{,uns}tfti`,
     `__floatti{sf,df,hf,tf}`, `__floatunti{sf,df,hf,tf}`; `__mulosi4`,
     `__negsi2`, `__negdi2` — 3;
     f16/bf16 — 20: `__extendbfsf2`, `__truncsfbf2`, `__truncdfbf2`,
     `__float{,un}dibf` (bf16, 5); `__extendhf{sf,df,tf}2`, `__trunc{sf,df}hf2`,
     `__trunctf{hf,bf}2`, `__fix{,uns}hf{si,di}`, `__float{,un}{si,di}hf` (f16
     без i128, 15);
     f128 — 81 (всё с `F128` в `Provides`: `*tf3`, libm `*_l_f128`, `__powitf2`,
     преобразования) — готовым фильтром `DefaultRuntimeLibcallImpls_f128`
     (паттерн PPC — RuntimeLibcalls.td:3068); `__memcpy_chk/__memmove_chk/
     __memset_chk` — 3; атомики — 129 (`__sync_*` 60, `__atomic_*` 54,
     `__llvm_*_element_unordered_atomic_{1,2,4,8,16}` 15) — до E4; в td — не
     перечислением, а `!foreach` по `LibCalls__sync`/`LibCalls__atomic`
     (`"__" # !tolower(!cast<string>(lc))`) и по `[1, 2, 4, 8, 16]`.
     Формула: `(sub DefaultRuntimeLibcallImpls, PDP11DefaultOptOut,
     DefaultRuntimeLibcallImpls_f128)`; явных имён в `PDP11DefaultOptOut` — 44
     (i8, i128 без F128/F16, `__mulosi4`/`__neg*2`, f16/bf16 без i128/F128,
     `_chk`, плюс EH `_Unwind_Resume/__cxa_end_cleanup`). Отступления от буквы
     плана выше: libm f32/f64 и fenv остаются из Default (в §15 не описаны —
     вопрос к E7: нет libm в runtime → добавить в opt-out); `__mulosi4` и
     `__negsi2/__negdi2` — в opt-out (в §15 нет, generic CodeGen NEG-имена не
     использует); EH-имена — в opt-out (исключения вне объёма, §14.2).
   - **Уточнения к формулировке шага [чтение]:**
     (а) скалярные SHL/SRA/SRL: действие `LibCall` генериком НЕ реализовано —
     `ConvertNodeToLibCall` (LegalizeDAG.cpp:4757–5480) не имеет case для
     сдвигов (и для MULHS/SMUL_LOHI): узел остаётся нелегальным → «Cannot
     select»; `Expand` для скалярного сдвига — assert (:4610). i16-сдвиги —
     **Custom → `makeLibCall`** (`__ashlhi3`/`__ashrhi3`/`__lshrhi3`; в
     E3.10/E3.11 тот же хук разберёт константы); i32/i64-сдвиги — **Custom →
     `ReplaceNodeResults` → один `__ashlsi3`/`__ashldi3`…** вместо
     generic-цепочки i16-libcall'ов (`ExpandShiftByConstant`,
     LegalizeIntegerTypes.cpp:3476–3582: 3 вызова на i32-сдвиг, до ~11 на i64;
     E3.12 заменит циклами) — решение на шаге;
     (б) `ExpandIntRes_CTLZ/CTTZ` (:4363, :4445) libcall не строят — `LibCall`
     смотрит только `_CTPOP` (:4419); с Custom-промоцией i16 (как предложено
     выше для cttz) это бесконечная рекурсия (i32 → i16-узел → Custom → i32).
     i32/i64 `CTLZ/CTLZ_ZERO_POISON` — **Custom → `__clzsi2/__clzdi2`** (int →
     i16 → zext → расщепление); `CTPOP` i32/i64 — LibCall (генерик); i16
     `CTPOP/CTLZ/CTTZ(_ZERO_POISON)` — Custom-промоция к i32 (zext; для CTLZ
     −16; для CTTZ — бит 16);
     (в) cttz: тождество `cttz(x) = ctpop((x−1) & ~x)` — `(x−1) & ~x` это
     `BIC_rr` (andnot селектируется с E2.3), пословно с заёмом (`select(w == 0,
     borrow, 0)` → SELECT_cg), результат — `__popcountsi2/__popcountdi2`; для
     x = 0 даёт ширину типа (корректно и для не-poison). Либо честный fatal с
     владельцем — решение на шаге;
     (г) i16 `MULHS/MULHU/SMUL_LOHI/UMUL_LOHI` (по умолчанию Legal) → **Expand**
     (канон MSP430, MSP430ISelLowering.cpp:126–129): иначе
     `isOperationLegalOrCustom` истинен для i16, `expandMUL` строит i32-MUL из
     i16-узлов вместо `__mulsi3`, DAGCombiner превращает деление на константу в
     mulh-цепочки; достижимость Expand для i16 `SMUL_LOHI` (там assert
     `isTypeLegal(i8)`) закрыть тестом `llvm.{s,u}mul.with.overflow.i16/i32`;
     (д) int-части libcalls (счётчик сдвига, результаты `__popcount*`/`__clz*`)
     — i16: `getIntSize()` = 16 на 16-битном triple; ABI runtime обязан
     соответствовать (E7);
     (е) float: аргументы f32/f64 режутся на слова i16 (`getCopyToParts`, Split
     → стек, вне R0), результат собирается из R0.. (`getCopyFromParts`,
     SelectionDAGBuilder.cpp:11673–11729, 11803–11813): f32 → R0:R1, f64 →
     R0..R3 от младшего слова — CC-таблицы менять не нужно; при «Cannot select»
     на float — вынести soft-float в E3.1b (как разрешено выше).

#### E3.2 — Логика i16: and, xor, bswap [M]

   **СТАТУС (2026-12-16): ВЫПОЛНЕН, ЗАКОММИЧЕН a32153213dd8 («PDP11 E3.2»).
   Критерии шага выполнены:** `and-or-xor.ll` PASS
   по шаблону RUN (оба пайплайна × -O0/-O2, верификатор, obj/objdump, двойная
   проверка синтаксиса) + MIR-проверка критерия (RUN `-stop-after=finalize-isel`,
   оба пайплайна: `COM_r` сразу за ним `BIC_rr`, MIR-NOT на замкнутые
   `X = COPY/MOV_rr X`); в asm `and reg,reg` = ровно «com; bic» на -O0 и -O2
   (копии убраны); `branches.ll` без изменений (байт-в-байт с E3.1 — стенд
   повтора, фаза 2); ни одного «Cannot select» на and/xor/bswap (убраны из
   `unsupported.ll`); регрессия зелёная (9 наборов — 1138, расширенный — 5652,
   sweep — 126/126); сборка пользователя пересобрана (0 предупреждений) и
   проверена стендом повтора (229/229 RUN-строк; байт-в-байт 82 из 84 —
   расхождения прежние, `call.ll` -O2). Что построено — §3.9; решения —
   PDP11.md §20 (строка E3.2); уроки — §5 п.91–99.
   **Отступления и уточнения к букве плана шага:**
   (1) **двухадресные формы в custom inserter — с РАЗНЫМИ vreg** (не «через
   COPY»): inserter работает в SSA-фазе, явная связка «COPY + tied» даёт два
   определения — инвариант §3.7 п.2 переписан (§5 п.91);
   (2) маски BIC печатаются беззнаково (`#177400`): XForm возвращает константу
   типа i32 — `InstrEmitter` берёт `getSExtValue()` (§5 п.93);
   (3) `and_su` получил предикат `hasOneUse`: его не было, BIT поглощал и
   многоразовое `and` (значение считалось заново) — теперь многоразовое `and`
   считается один раз, флаги ставит `tst` (после optimizeCompareInstr E4
   `tst` убирается) (§5 п.94);
   (4) читающие однооперандные формы (`COM/INC/DEC/NEG/SWAB_r`) стали
   двухадресными (`$src = $dst`) — иначе чтение приёмника не видно RA;
   (5) в `MCInstLower` ведущий регистр XOR — один MCOperand (RegOp), не GenOp
   — первая версия дала assert `isReg()` (§5 п.92);
   (6) `call.ll`/`promote-i8-i1.ll`/`branches.ll` не менялись (вывод тех же
   функций не изменился); CHECK-строки нового теста ручные (намеренные
   проверки), инструмент `update_llc_test_checks.py` поддержан (asm.py + тест)
   и использован для сверки: сгенерированные полные CHECK-строки нового теста
   проходят (4/4 RUN); на Windows-хосте набор `UpdateTestChecks` Unsupported,
   инструмент проверен прямым запуском (§5 п.97, §6);
   (7) попутно: `fneg`/`fabs` заработали (убраны из `unsupported.ll` —
   владелец E3.2 закрыт), предупреждение clang в `PDP11MCCodeEmitter.cpp`
   устранено.
   **Осталось владельцам:** E3.4/E3.5 — ветвление по fcmp (сравнение i32/i64);
   E3.6 — `sext i8 → i16` (sign_extend_inreg), байтовые load/store; E3.8/
   E3.14 — умножение с переполнением; E3.10–E3.12 — сдвиги командами
   (CHECK-строки `libcalls.ll` обновить); E4 — `optimizeCompareInstr`
   («com; bic; tst» → снять `tst`: BIC уже ставит N/Z), `xor x, imm` короче
   («mov #imm» + xor = 6 байт; декомпозиция через bis/bic — по стоимости);
   E3.14 — кандидат: VLA с выравниванием > 2 (нужна форма «SP &= ~mask»;
   сейчас честный fatal в LowerDYNAMIC_STACKALLOC).
   Ниже — план шага, как он был сформулирован.
**Доработка:** `and`, `xor`, `bswap` i16 селектируются; i32/i64 and/or/xor приходят
генерик-расщеплением пословно.
- and x, imm → `BIC #~imm, x`: паттерн `(and GR16:$dst, <инверсный imm>)` через
  `SDNodeXForm` (инверсия `~c & 0xFFFF` сохраняет диапазон −32768..65535).
- and x, y → `COM t; BIC t, x` (t — копия y): паттерн на ПСЕВДО `AND_rr` с
  usesCustomInserter (как SELECT_cg). НЕ выражать обычными узлами `and(a,
  not(not(b)))` — DAGCombiner свернёт двойной not. НЕ делать Custom-легализку AND:
  она разрушила бы паттерны `BIT` (`cmp (and x,y), 0` — ветвление по биту без
  загрузки, branches.ll): паттерн BIT матчится на УЗЕЛ CMP и поглощает единственное
  использование `and`.
- xor x, y → `XOR x, y` (форма `XOR_rr`; ВНИМАНИЕ: в `XOR Rsrc,dst` первый операнд —
  ТОЛЬКО регистр (формат F3: RegOp + GenOp); two-address «dst ^= src»); xor x, imm →
  псевдо `XOR_ir` (custom inserter: `MOV #imm, t; XOR t, x`); xor x, −1 → `COM_r`
  (добавить паттерн `(not x)`; паттерны INC/DEC/CLR НЕ добавлять — E4).
- bswap i16 → `SWAB_r` (паттерн). andnot (BIC_rr/ir) есть с E2.3.
- Побочно начинают работать: `and x,1` / `and x,255` (маски i1, zeroext i8 — аргумент
  вызова).
- MCInstLower: XOR_rr → канонический XOR (PDP11MCRel); проверить, что однооперандные
  формы с новыми паттернами (COM_r/SWAB_r) проходят MCInstLower.
- Тесты: `and-or-xor.ll` (and/xor/or × {reg,reg}, {reg,imm}, not, bswap; секции i32/
  i64; `cmp (and x,y), 0` по-прежнему `bit`); обновить call.ll (zeroext i8),
  promote-i8-i1.ll, branches.ll при изменениях.
- Попутно (инструмент, ТЗ §17): поддержка PDP11 в
  `llvm/utils/UpdateTestChecks/asm.py` (ASM_FUNCTION_PDP11_RE, scrub_asm_pdp11 —
  комментарий `;`, строки «; %bb.N:»), чтобы генерировать CHECK
  `update_llc_test_checks.py`. Не получилось за один заход — не задерживать шаг
  (ручные CHECK), зафиксировать.
- unsupported.ll: убрать and, xor, bswap, zext.
- Критерий: and-or-xor.ll PASS; в MIR and reg-reg = ровно `COM; BIC` без копий-циклов
  (§5 п.54); branches.ll без изменений.

#### E3.3 — Многословные ADD/SUB i32/i64 [M]

   **СТАТУС (2026-12-17): ВЫПОЛНЕН; код и тесты в рабочем дереве, ждут коммита
   пользователя («PDP11 E3.3»). Критерии шага выполнены:** `i32.ll`, `i64.ll`,
   `i64-carry.ll` PASS по шаблону RUN (оба пайплайна × -O0/-O2, верификатор,
   obj/objdump, двойная проверка синтаксиса) + MIR-проверка критерия (RUN
   `-stop-after=finalize-isel`, оба пайплайна: для add i32 ровно `ADD_rr`,
   `ADC_r`, `ADD_rr` вплотную, без SETCC/SELECT_cg; для i64 — все 10 команд
   §7.4 по порядку); ни одного «Cannot select» на ADD/SUB i32/i64 (фатальные
   секции убраны из `i32-diag.ll`); регрессия зелёная (9 наборов — 1141,
   расширенный — 5652, sweep — 144/144); сборка пользователя пересобрана
   (0 предупреждений) и проверена стендом повтора (260/260 RUN-строк;
   байт-в-байт 94 из 96 — расхождение прежнее, `call.ll` -O2 farloop).
   Что построено — §3.10; решения — PDP11.md §20 (строка E3.3); уроки —
   §5 п.100–110.
   **Отступления и уточнения к букве плана шага:**
   (1) **формы `_ri` сделаны в шаге** (`ADD32I`/`ADD64I` — «шаг не перегружен»);
   для SUB они недостижимы — DAGCombiner превращает «x − c» в «add x, −c»;
   (2) в плане стояло «tied-операнды — через COPY (инвариант §3.7 п.2)»: по
   исправленному на E3.2 инварианту двухадресные формы эмитятся с РАЗНЫМИ
   vreg dst/tied-src (копии/переименование — TwoAddressInstructionPass);
   (3) слова с мёртвым результатом inserter не вычисляет (в плане не было:
   DeadMachineInstructionElim команды с def PSW не удаляет);
   (4) тесты давления (`press`) — арифметика и сравнение рядом с цепочками,
   БЕЗ select: тест с select на -O2 фиксирует дефект E2.5 (§3.10);
   (5) CHECK/OPT-строки новых тестов сгенерированы инструментом (в плане —
   «по возможности»), ручные — MIR и OBJ.
   **НАЙДЕНО (критично, вне шага):** дефект E2.5 — phi-копия между CMP и Bcc;
   в наборе закреплён неверный код `call.ll: farloop` -O0; воспроизводители и
   проект исправления — §3.10, §5 п.107. Новые тесты шага дефекта не содержат.
   **Осталось владельцам:** E3.4/E3.5 — сравнения i32/i64 (ветвление по fcmp;
   бит переполнения `llvm.{u,s}add/sub.with.overflow` i32/i64 — значение уже
   компилируется); E3.6 — `sext i8 → i16`, байтовые load/store; E4 (кандидаты)
   — neg i32/i64 цепочкой COM/INC («0 − x» сейчас общая форма: два «mov #0» +
   копия), cttz i32/i64 одним libcall'ом (теперь есть SUB32/SUB64:
   «ctpop((x − 1) & ~x)» целиком; меняются CHECK `libcalls.ll`), формы
   «слово-константа» для смешанных операндов (`add i32 %a, (or (zext i16 %x),
   0x10000)` — общая форма с «mov #1»), мёртвые загрузки на -O0.
   Ниже — план шага, как он был сформулирован.

**Доработка:** вместо целевого fatal «до E3» — цепочки ADD/ADC и SUB/SBC (ТЗ §7.4).
- `ReplaceNodeResults(ADD/SUB i32/i64)` строит целевые узлы `PDP11ISD::ADD32/ADD64/
  SUB32/SUB64` (результат — слова lo…hi, операнды — слова через GetExpandedInteger);
  узлы матчатся паттернами на псевдо `ADD32`, `ADD64`, `SUB32`, `SUB64` (операнды 4/8
  слов GR16Alloc, usesCustomInserter).
- Раскрытие (custom inserter) — ТОЧНО по §7.4: `ADD b0,a0; ADC a1; [ADC a2; ADC a3;]
  ADD b1,a1; [ADC a2; ADC a3;] ADD b2,a2; [ADC a3;] ADD b3,a3` — сначала перенос из
  младшего слова разносится во ВСЕ старшие, затем прибавляется следующее слово (иначе
  перенос теряется: ADC однооперандная); вычитание — SUB/SBC симметрично. Tied-операнды
  — через COPY (инвариант §3.7 п.2).
- Новые формы: `ADC_r`, `SBC_r` (одноместные RMW, tied `$dst`, **Uses = [PSW]**,
  Defs = [PSW]) → CodeGenToMC ADC/SBC; размер 2.
- Константный операнд: сначала общая форма (константы материализуются `mov #lo/#hi`);
  формы `_ri` (`add #lo; adc hi; add #hi` с пропуском `#0`) — если шаг не перегружен,
  иначе E4 (кандидат).
- NEG i32/i64 — generic (sub 0,x → SUB32). Удалить ветки ADD/SUB из LowerOperation и
  фатальные сообщения ReplaceNodeResults (SETCC/BR_CC — до E3.4/E3.5).
- Тесты: `i32.ll`, `i64.ll` (add/sub/neg/and/or/xor, load/store, аргументы/возврат,
  константы), `i64-carry.ll` (0xFFFF, 0x0000/0x0001, 0x7FFF/0x8000 во ВТОРОМ и
  третьем словах — перенос рождается внутри ADC). i32-diag.ll: fatal-секции ADD/SUB
  удалить (их сценарии — в i32.ll).
- Риск: между ADD и ADC не должно оказаться флаговых команд. Спиллы/перезагрузки (MOV)
  C не трогают — допустимы; планировщик -O2 видит зависимость по PSW — ПРОВЕРИТЬ
  тестом с давлением (≥ 6 живых значений, независимые add/cmp рядом с цепочкой).
- Критерий: i32.ll/i64.ll/i64-carry.ll PASS; в MIR (`-stop-after=finalize-isel`) нет
  SETCC/zext-цепочек для add i32.

#### E3.4 — Сравнения i32/i64: ветвления (BR_CC) [L]
**Доработка:** `br_cc`/`icmp` с широкими операндами → пословные CMP + Bcc (ТЗ §7.4).
- LowerBR_CC (операнды нелегальны → LowerOperation) → целевой узел
  `PDP11ISD::BR_CC_WIDE` (слова lhs, rhs, условие) → псевдо с custom inserter,
  создающим новые MBB: старшее слово `CMP hi` + ЗНАКОВЫЙ Bcc; при равенстве —
  следующее слово `CMP` + БЕЗЗНАКОВЫЙ Bcc; i64 — 4 слова (старшее — знаковое,
  остальные — беззнаковые). Таблица (условие для старшего слова, условие для
  остальных) для 14 ISD-условий: eq/ne — как есть; lt/le/gt/ge для младших слов —
  ult/ule/ugt/uge. Не путать getSetCCInverse и getSetCCSwappedOperands (§5 п.59).
- Константа в RHS → `CMP_ir` по словам (`cmp #hi; bne Lfalse; cmp #lo; …`).
- Раскрытие: промежуточные блоки после thisMBB (канон SELECT_cg — layout-приёмник,
  корректные successor-списки, терминаторы BR_cg/Bcc_cg); блоки сравнения — без PHI
  (инвариант §3.7 п.5): phi-предок не должен содержать CMP+Bcc.
- Убрать fatal из LowerOperation(BR_CC) и ReplaceNodeResults(BR_CC) (SETCC — E3.5).
- Тесты: секции `i32.ll`/`i64.ll`: 10 условий × {reg,reg}, {reg,imm} × границы
  (0x0000FFFF/0x00010000, 0x7FFFFFFF/0x80000000, 0xFFFFFFFF, −1/0) — CHECK
  последовательностей CMP/Bcc; на -O2 — дальние переходы (BranchRelaxation
  «B!cc; JMP»).
- Критерий: тесты PASS; в MIR нет select_cc-деревьев для icmp i32 (только блоки
  сравнения).

#### E3.5 — Сравнения i32/i64: материализация (SETCC / SELECT_CC) [M]
**Доработка:** icmp/select_cc с широкими операндами как ЗНАЧЕНИЯ.
- LowerSETCC (широкие операнды) → узел `SETCC_WIDE` + custom inserter: та же
  последовательность сравнения, в конце ромб: «истина» → `mov #1, R`, «ложь» →
  `clr R`, слияние в merge; ОБА phi-предка — СВЕЖИЕ безфлаговые блоки (§5 п.60).
- LowerSELECT_CC с широким условием (результат i16 или i32/i64) → `SELECT_CC_WIDE`:
  сравнение + ромб значений (слова / пары слов).
- SELECT i32/i64: generic Expand → два SELECT_CC i16 с ОДИНАКОВЫМ условием —
  корректно, сравнение дублируется (оптимизация — E4); зафиксировать.
- Быстрые случаи (x < 0 → SXT; ult по C → CLR;ADC) — НЕ здесь (E4).
- Тесты: `setcc.ll` (i16 — регрессия ромба; i32/i64 — все условия как значения,
  zext/sext результата, хранение в память), `select.ll` (i16/i32: select от icmp i32).
- После шага целевых fatal «до E3» не остаётся: i32-diag.ll содержит только
  позитивные проверки сквозной передачи — переименовать в `i32-pass.ll` (или слить
  с i32.ll); обновить упоминания «до E3» в этом файле и README.

#### E3.6 — Байтовые операции i8/i1: память и преобразования [L]
**Доработка:** типы i8/i1 полностью (ТЗ §7.4, §7.5): загрузка/запись байт (MOVB) и
преобразования между i1/i8 и i16 в регистрах. Если шаг перегружен — делится на E3.6a
(память) / E3.6b (регистры) по решению на шаге.
- Память: `setLoadExtAction({SEXTLOAD, ZEXTLOAD, EXTLOAD}, i16, i8, …)`; формы
  `MOVB_rm` (sextload i8 — `MOVB mem,R` определяет ВЕСЬ регистр, §1.4 п.1),
  `MOVB_mr` (truncstore i8 — в ПАМЯТЬ пишется только адресуемый байт), `MOVB_im`
  (`MOVB #imm,mem`); zextload → `and (sextload), 255` → `MOVB; BIC #177400` (или
  `CLR R; BISB mem,R` — по стоимости, выбор в шаге); extload (anyext) → MOVB;
  CodeGenToMC → MOVB; MCInstLower — байтовые случаи.
- Регистры: `SIGN_EXTEND_INREG i8` → `MOVB R,R` (форма `MOVB_rr`: MOVB в регистр
  расширяет знак на все 16 бит — §1.4 п.1; остальные байтовые команды с регистром-
  приёмником меняют только младший байт и в CodeGen не применяются — §7.5);
  `SIGN_EXTEND_INREG i1` → `NEG (and x,1)`; `ZERO_EXTEND i8` → `BIC #177400`; trunc
  i16 → i8/i1 — маска через `and` (или ничего — promoted-тип).
- `shouldReduceLoadWidth` (E2.7 → false для сужения до < 16 бит): ПЕРЕСМОТРЕТЬ —
  сужение «trunc (load i16)» до load i8 теперь корректно (little-endian: байт по
  младшему адресу); альтернатива — оставить запрет (стековые слоты i8 читаются
  словом). Решение — в §20; promote-i8-i1.ll остаётся зелёным.
- Байтовые RMW в ПАМЯТИ (CLRB/INCB/… с приёмником-памятью; rmw-i8.ll) и CMPB/TSTB/
  BITB — НЕ здесь: E4 (§9).
- Тесты: `byte-ops.ll` (ТЗ §7.5: sext/zext i8 из памяти, записи i8, `char` после
  арифметики, отсутствие ложного переиспользования старшего байта; memcpy align 1 —
  байтовые пары), `i8.ll` (арифметика i8, аргументы, возврат), `sext-zext.ll`, `i1.ll`.
- unsupported.ll: убрать sext, i8load, i8store, memcpy1; libcalls-mem.ll — memcpy
  align 1 теперь байтовыми парами (обновить).
- Критерий: четыре теста PASS; двойная проверка синтаксиса (байтовые команды в
  asm-тексте собираются; objdump печатает `movb`).

#### E3.7 — Умножение i16: MUL в нечётный регистр [M]
**Доработка:** `mul i16` при +mul/+eis → `MUL src,Rodd` (младшие 16 бит), иначе
libcall `__mulhi3` (ТЗ §8.3).
- `setOperationAction(ISD::MUL, MVT::i16, Subtarget.hasMUL() ? Custom : LibCall)`;
  LowerMUL → узел `PDP11ISD::MUL` → формы `MUL_rr` (outs GR16Odd:$dst; ins
  GR16:$src1 (tied), GR16:$src) и `MUL_ir` (`mul #k, Rodd` — источник F3 любой).
- MCInstLower: общий хелпер для F3-семейства (RegOp + GenOp: регистр → (0, Rn, 0),
  imm → (27, PC, imm)) — сейчас MUL; DIV/ASH/ASHC добавляются строками в E3.9–E3.12.
- Грабли: tied-пара с разными классами (def GR16Odd ← use GR16): матчер сам вставляет
  копию в новый vreg — проверить MIR; GR16Odd = {R1, R3, R5}, при FP R5 резерв →
  {R1, R3}; R1 — callee-saved для Ret16 (норма). На -O2 DAGCombiner превращает
  mul×константа в shl/add (станет короче после E3.10).
- Тесты: `mul-noeis.ll` (generic, vm1a, lsi11: `jsr PC, __mulhi3`), `mul-eis.ll`
  (`-mattr=+eis`: `mul R0, R1`, `mul #3, R1`, нет вызовов), `cpu-vm1g-mul.ll`
  (`-mcpu=vm1g`: mul есть, div нет → `__divhi3`). RUN-матрица по -mcpu внутри
  mul-*.ll или отдельные файлы (ТЗ §17 «cpu: cpu-vm1a.ll cpu-vm1g-mul.ll
  cpu-lsi11-mxps.ll») — на выбор шага; cpu-flags.ll дополнить.

#### E3.8 — Регистровые пары GR32Pair: инфраструктура + полное произведение [L]
**Доработка:** пары чёт+нечёт (R0_R1, R2_R3, R4_R5 — объявлены с E2.2, не
использовались) становятся рабочими: аллокация, копии, спиллы; первый потребитель —
`MUL src,Reven` (32-битное произведение: R — старшее, R+1 — младшее, §1.4 п.6):
SMUL_LOHI/MULHS/MULHU i16.
- Инфраструктура: copyPhysReg для пар (два MOV по sub_hi/sub_lo; порядок при
  пересекающихся парах), store/loadRegToStackSlot для пар (объект 4 байта: слова FI и
  FI+2), MachineVerifier на REG_SEQUENCE/INSERT_SUBREG/EXTRACT_SUBREG и частичных
  определениях; CSR: пары в наборах не участвуют (слова — участвуют); R4_R5
  резервируется при FP (уже).
- Псевдо `MUL_PAIR` (outs GR32Pair:$dst, ins GR16:$src1 — множимое должно оказаться в
  ЧЁТНОМ регистре: tied к `$dst.sub_hi` либо явный REG_SEQUENCE в паттерне, GR16:$src2);
  результат: sub_hi = старшие 16, sub_lo = младшие; SMUL_LOHI с результатом i32 —
  пара слов через EXTRACT_SUBREG; MULHS/MULHU — старшее слово.
- Вариант Б (запасной): фиксированная физическая пара R0:R1 через CopyToReg/
  CopyFromReg в DAG (X86-канон для 8-битного DIV) — если кортежи упрутся в TableGen/
  RA; выбор — в §20.
- Тесты: секция mul-eis.ll — `smul_lohi`, `mulhs`, `mulhu` i16 (+EIS); i32-значение,
  собранное в пару из аргументов R0:R1 (регрессия копий); спилл пары под давлением
  (-O0 и -O2, ≥ 7 живых значений).

#### E3.9 — Деление i16: DIV и SDIVREM (+eis) [M]
**Доработка:** sdiv/srem i16 при +eis → `MOV a,Rodd; SXT Even; DIV b,Even` (частное —
чётный, остаток — нечётный, ТЗ §8.3); иначе и udiv/urem — libcall.
- `SDIV/SREM/SDIVREM i16`: HasEIS ? Custom : LibCall (UDIV/UREM — всегда LibCall: DIV
  знаковый). LowerXDivRem → узел `PDP11ISD::DIVREM` → псевдо `DIVMOD` (outs
  GR32Pair:$dst: sub_hi = частное, sub_lo = остаток; ins делимое, делитель) + custom
  inserter: `mov делимое,dst:sub_lo` (MOV_rr — ставит N), `sxt dst:sub_hi` (**Uses =
  [PSW]**), `div делитель,dst:sub_hi` (DIV_rr/ir). Отдельные sdiv/srem — тот же узел
  с неиспользуемой половиной; INT16_MIN/−1 — UB по LLVM (V=1), не обрабатывать.
- Цепочка MOV → SXT по флагу N: в цепочке не оставлять COPY-псевдо и ничего
  флагового; тест с давлением на -O0/-O2.
- Тесты: `div-eis.ll` (sdiv/srem: знаки операндов, обе половины в одной функции → один
  DIV; generic/vm1g → `__divhi3`/`__modhi3`), `udiv.ll` (`__udivhi3`/`__umodhi3` при
  любом CPU), `sdivrem.ll` (llvm.sdivrem.i16 → ровно один DIV).

#### E3.10 — Сдвиги i16 на константу и ротации [M]
**Доработка:** shl/sra/srl i16 на константу без циклов + rotl/rotr — по таблице §8.1.
- SHL/SRA/SRL i16 → Custom; `LowerShifts`: n = 1..3 — повторы (`ASL`, `ASR`,
  `CLC` + `ROR`); n = 8 — SWAB-последовательности (shl: `SWAB; CLRB`; srl: `SWAB; BIC
  #177400`; sra: `SWAB; MOVB R,R` — форма MOVB_rr из E3.6); n = 9..11 — n = 8 +
  повторы (без EIS) / `ASH #±n` (EIS); n = 15 — спецслучаи (shl: `ROR; ROR; BIC
  #77777`; sra: `TST; SXT`; srl: `ROL; ROL; BIC #177776`; CLR между сдвигами через C
  нельзя — сбрасывает C); прочие n ≥ 4 — EIS: `ASH #±n,R` (srl — `ASH` + `BIC` маской
  или `CLR Rhi; ASHC #-n,(Rhi:R)`), без EIS — ДО E3.11 остаётся libcall
  (`__ashlhi3`… через makeLibCall); n ≥ 16 — poison: любой дешёвый корректный код
  (`clr`).
- Новые формы: `ASL_r`, `ASR_r`, `ROL_r`, `ROR_r` (одноместные RMW; ROL/ROR читают C —
  **Uses = [PSW]**; все Defs = [PSW]), `SXT_r` (**Uses = [PSW]**), `CLC` (и `SEC` при
  необходимости — нульоперандные, Defs = [PSW]), `ASH_ri`.
- ROTL/ROTR i16: n = 1..3 — `ROL/ROR` с подготовкой C (§7.4: `ASL` + `ADC` или
  `CLC/SEC`); n = 8 — `SWAB`; n = 9..15 — с EIS `ASHC #n,Rodd` (§1.4 п.5: циклический
  сдвиг одного регистра), без EIS — 16−n в противоположную сторону; n = 4..7 без EIS —
  цикл (E3.11; до него generic-разложение через сдвиги).
- Побочно (generic): sext i16 → i32/i64 = `sra x,15` → `TST lo; SXT hi`.
- Тесты: `shift-const-noeis.ll`, `shift-const-eis.ll`, `rotate.ll` (безцикловые
  случаи; секции «цикл» помечены — заполняются в E3.11); i32.ll: sext/zext/trunc
  i16 ↔ i32. libcalls.ll: сдвиги i16 на n ≤ 3/8/15 — теперь команды (обновить).
- Критерий: тесты PASS; между `TST` и `SXT` (sra 15) ничего флагового (тест с
  давлением).

#### E3.11 — Циклы SOB: сдвиги/ротации на n ≥ 4 и переменные [L]
**Доработка:** сдвиги без EIS, не покрываемые повторами, и переменный сдвиг — цикл
`SOB` (ТЗ §8.1): псевдо `Shl16/Sra16/Srl16` (+ `Rotl16/Rotr16`) с usesCustomInserter,
раскрытие `EmitShiftInstr` (аналог MSP430TargetLowering::EmitShiftInstr; вместо
`DEC`+`JNE` — `SOB`).
- Константа n ≥ 4: `mov #n,Rc; L: <тело>; sob Rc,L` (тело: `ASL` / `ASR` / `CLC` +
  `ROR`; ротации — по §8.1: `ASL; ADC` / `CLC; ROR; BCC 3f; BIS #100000,R; 3:`).
  Счётчик — vreg GR16Alloc, PHI в теле цикла (цикл виден аллокатору).
- Переменный n: `mov n,Rc; beq 2f; L: тело; sob Rc,L; 2:` — проверка нуля обязательна
  (SOB с нулём даст 65536 итераций); `MOV` ставит Z — отдельный `tst` не нужен, но
  между MOV и BEQ ничего флагового. С EIS: `ash Rc,R` (для sra/srl — отрицание
  счётчика `neg Rc`; srl — `ASHC` над парой (0:x) из E3.8 или `ASH` + маска).
- `SOB`: `isBranchOffsetInRange` — точная проверка (цель на 0..63 слова НАЗАД от
  PC+2; вперёд — вне диапазона); тело цикла статично ≤ 5 слов ⇒ всегда в диапазоне.
  Ветка «вне диапазона» у SOB недостижима по построению — generic-преобразование
  BranchRelaxation для необратимых ветвей ставит SOB ВПЕРЁД (BranchRelaxation.cpp:535
  и далее), поэтому замену «DEC Rc; BNE 1b» (ТЗ §12) делает сам эмиттер по расчёту
  размера тела, если тот когда-либо превысит диапазон. `reverseBranchCondition(SOB)` —
  по-прежнему «необратим».
- Проверено чтением кода LLVM 23 (не гарантия — тестами на -O2 в обоих пайплайнах):
  PHIElim не режет грань self-loop (PHIElimination.cpp:822), TailDuplicator не
  дублирует self-loop (TailDuplicator.cpp:574). НЕ проверено и обязательно тестами:
  BranchFolder/TailMerging не сливает блоки, кончающиеся SOB; MachineBlockPlacement не
  вставляет код между меткой и SOB; phi-копии PHIElim встают перед SOB (внутри тела:
  MOV ставит N/Z, C не трогает — для `ASL; ADC` допустимо только ПОСЛЕ ADC).
- Libcall вместо цикла (ТЗ §8.1): `minsize`/`-Oz`, если вызов короче цикла
  (стоимостная функция в PDP11Subtarget), и `-pdp11-shift-loops=false` — имена с E3.1.
- Тесты: `shift-sob-loop.ll` (n = 4..7, 9..14 без EIS; с EIS — `ash`),
  `shift-var.ll` (переменный n: все три сдвига, n = 0; с EIS — `ash`),
  `shift-minsize-libcall.ll`; `rotate.ll` — заполнить секции циклов; gep с переменным
  индексом — позитивный сценарий в pointers.ll (сейчас — `__ashlhi3` с E3.1).
- Критерий: MIR цикла ровно `mov #n,Rc; L: …; sob Rc,L`; верификатор чист; двойная
  проверка синтаксиса (SOB в asm-тексте собирается; дизассемблер печатает цель
  восьмерично).

#### E3.12 — Сдвиги i32/i64 [L]
**Доработка:** shl/sra/srl i32 и i64 (ТЗ §8.2). Если шаг перегружен — i64 вынести в
отдельный шаг E3.12b (решение на шаге, фиксация в §20).
- i32 на 1: `ASL lo; ROL hi` / `ASR hi; ROR lo` / `CLC; ROR hi; ROR lo`; n < 4 —
  повторы пары; n = 16 — пересылка слов + `CLR`/`SXT`; n = 17..19 — пересылка и
  повторы над одним словом; остальное и переменный n — цикл SOB с телом из пары
  команд (`Shl32/Sra32/Srl32`, тот же EmitShiftInstr); с EIS — `ASHC` над парой (hi в
  ЧЁТНОМ регистре; пара из E3.8).
- i64: цепочки из 4 команд, пересылки на 16/32/48, пересылка на 16·⌊n/16⌋ + цикл на
  остаток, переменный n — цикл по битам (`Shl64/Sra64/Srl64`); libcall
  `__ashldi3`… — по правилам §8.1.
- Тесты: `shift32-sob.ll`, `shift64-sob.ll`; секции `i32.ll`/`i64.ll`: сдвиги,
  sext/zext/trunc i32 ↔ i64, bswap i32/i64 (generic: SWAB + обмен слов).
- Критерий: тесты PASS; libcall для i32/i64-сдвигов остаётся только по правилам §8.1.

#### E3.13 — Косвенные переходы: indirectbr и таблица переходов [M]
**Доработка:** `brind` → `JMP (R)`; `switch` → таблица слов адресов + `JMP @tbl(R)`
(ТЗ §7.4: BR_JT; §12). По решению пользователя шаг можно перенести в начало E4 —
критерий E3 («тесты по типам») от него не зависит.
- BRIND → Custom → форма `JMP_r` (GR16Ptr; isBranch/isTerminator/isBarrier) →
  канонический JMP (режим 1); BlockAddress → Wrapper(BA) → MOV_ir (символ);
  MachineBlockAddressTaken — FunctionLoweringInfo (generic), метки блоков печатаются.
- BR_JT → Custom (LowerBR_JT → целевой узел) + продюсер `JumpTable` в Wrapper/
  SelectAddr (MSP430-канон), символ JT в MCInstLower, таблица `.word` в AsmPrinter
  (MSP430AsmPrinter-канон, emitJumpTableInfo/getJumpTableSize); индекс×2 — shl/add
  (E3.10). Non-PIC: режим 7 «@tbl(Rn)» с символьным смещением требует «X(R) с симв.
  смещением» (отложено на E4): реализовать минимально для JT-символа ЛИБО
  материализовать адрес таблицы в регистр (`mov #tbl,R; add Ridx,R; jmp @R`) —
  решение в §20 (форма ТЗ короче).
- Тесты: `jumptable.ll` (таблица в asm-тексте, аннотации целей objdump, двойная
  проверка); switch.ll — обновить (SelectionDAGBuilder выбирает таблицу или цепочку
  CMP по числу случаев: маленькие switch остаются цепочкой); indirectbr — позитив.
- unsupported.ll: убрать jumptable, indirectbr. BranchRelaxation с крупным switch
  остаётся зелёным.

#### E3.14 — Финализация E3: покрытие §17, регрессия, сборка пользователя, фиксация [M]
- Досмотр §17 в рамках E3: обязательны add/sub (arith-i16.ll), and-or-xor, setcc,
  select, i1, i8, byte-ops, i32, i64, i64-carry, sext-zext, shift-const-noeis,
  shift-const-eis, shift-var, rotate, shift-sob-loop, shift-sob-var, shift32-sob,
  shift64-sob, shift-minsize-libcall, mul-noeis, mul-eis, div-eis, udiv, sdivrem,
  libcalls, jumptable; cpu-vm1a / cpu-vm1g-mul / cpu-lsi11-mxps — RUN-матрица.
- Прогон «всё, что осталось generic-расширением» (корректность, не качество):
  llvm.{s,u}{add,sub,mul}.with.overflow i16/i32 (SETCC-цепочки; оптимизация — E4),
  select i32/i64, bswap i32/i64, i128 (если компилируется —
  зафиксировать; иначе честный fatal с владельцем).
- unsupported.ll: остаются ТОЛЬКО пункты с владельцами E4/E6 (атомики, inline asm с
  ограничениями…); заголовок обновить. i32-diag.ll переименован (E3.5).
- Регрессия: 9 путей + расширенный прогон (PDP11-инструменты, CodeGen/MSP430,
  CodeGen/X86) — 0 провалов; TargetParserTests при правке Triple.
- Сборка пользователя: цели §1 + инструменты; стенд повтора (§6): все RUN-строки
  CodeGen/PDP11 и байт-в-байт с контролем.
- Фиксации: этот файл (этап E3 закрыт: §3.5 расширить итогами E3, §4 — история),
  README таргета, PDP11.md §20 (строка E3.14).

### 4.4 Ожидаемые грабли E3 (по урокам §5 и коду LLVM 23; пополнять по ходу)

- **Флаговые цепочки** (ADD/ADC, SUB/SBC, ASL/ROL, CLC/ROR, TST/SXT, MOV/SXT, CMP/Bcc):
  читающие формы обязаны иметь `Uses = [PSW]`, иначе планировщик -O2 и RA не видят
  зависимости; COPY-псевдо PSW не декларирует — в цепочках только реальные формы.
  MOV (спиллы/перезагрузки) C не трогает, но ставит N/Z — для цепочек по N (SXT)
  тест с давлением обязателен.
- **Двухадресность + custom inserter:** tied-операнды — РАЗНЫЕ vreg dst/src
  (§3.7 п.2, §5 п.91); замкнутый `X = OP X` в MIR — признак паттерна-копии
  (§5 п.54).
- **PHI-копии и CMP+Bcc (дефект E2.5, §3.10):** PHIElimination ставит копию
  перед ПЕРВЫМ ТЕРМИНАТОРОМ предка; CMP/TST/BIT — не терминаторы → копия
  попадает между сравнением и ветвью, после RA это MOV (ставит N/Z). Early
  Tail Duplication на -O1/-O2 убирает «свежий» блок copyT ромба SELECT_cg.
  Каждый новый тест с ветвлением по сравнению прогонять через
  `e33-scan-hazard.ps1` (флаговая команда между tst/cmp/bit и Bcc); до
  исправления (отдельный шаг) НЕ закреплять CHECK-строками такую
  последовательность (так попал в набор `call.ll: farloop`).
- **Классы GR16Odd/GR32Pair:** маленькие классы → давление; tied с разными классами —
  матчер вставляет копию; пары требуют copyPhysReg/спиллов и проверки верификатора;
  при FP R5 и R4_R5 зарезервированы.
- **DAGCombiner:** сворачивает not(not x), превращает mul×2^k в shl, sdiv на
  константу — в сдвиги, каноникализирует сравнения с константами (imm в тестах
  восьмеричные); сдвиг на n ≥ разрядности — poison.
- **Таблицы действий по features:** `hasMUL()`/`hasEIS()` в конструкторе
  TargetLowering (субтаргет один на TM); канонические EIS-команды несут Predicates —
  AsmPrinter проверит feature по STI.
- **SOB:** только назад и ≤ 63 слова; BranchRelaxation для необратимых ветвей ставит
  ветвь ВПЕРЁД — не давать SOB попасть в «вне диапазона» (E3.11).
- **RuntimeLibcalls.td:** правка перестраивает почти всё; после неё — полная сборка
  пользователя с инструментами; «реализация без имени» даёт nullptr, а не Unsupported
  (§5 п.65) — каждое новое имя только через целевую запись.
- **New-PM -O2:** тесты только на -O0 скрывали общий краш (§5 п.66, 72) — оба
  пайплайна в каждом новом тесте.
- **FileCheck/lit:** префикс распознаётся в любом месте строки после комментария;
  split-file — «;--- x.ll» с расширением; после меток/ветвей «; %bb.N:»; `not --crash`
  — только для report_fatal_error (§5 п.70).

### 4.5 Knowingly-несделанное после E3 — чтобы следующие этапы не «открывали» заново

| Что | Состояние после E3 | Этап-владелец | Решение |
|---|---|---|---|
| быстрые случаи setcc (x<0 → SXT/NEG; ult по C → CLR;ADC), удаление сравнений (optimizeCompareInstr, getFlagEffects) | ромб SELECT_cg / ветвления | E4 | §7.6, §1.4 п.4 |
| RMW-память как операнд (ADD_rm…), CMP/TST/BIT над памятью, байтовые RMW в памяти (rmw-i8.ll), регистровые паттерны INC/DEC/CLR | регистровые формы | E4 | §9 |
| атомики (AtomicLoad/Store i16 → MOV; RMW-атомики; `__sync_*`; setMaxAtomicSizeInBitsSupported(16)) | «Cannot select» | E4 | §7.4 |
| neg i32/i64 цепочкой COM/INC (сейчас «0 − x» — общая форма SUB с двумя «mov #0» и копией); cttz i32/i64 одним libcall'ом; select и overflow-интринсики i32/i64 — целевая оптимизация; мёртвые загрузки на -O0 | generic-цепочки (корректно, длинно); формы ADD с константой (`ADD32I`/`ADD64I`) сделаны на E3.3 | E4 (кандидаты) | — |
| **ДЕФЕКТ (не «несделано»): phi-копия между CMP и Bcc — молчаливый неверный код** (`br` в merge с PHI на -O0, select под давлением на -O1/-O2; в наборе закреплён `call.ll: farloop` -O0) | воспроизводители `e33-phi.ll`, `e33-sel.ll`; детектор `e33-scan-hazard.ps1` | исправление — отдельный шаг ДО E3.4 (проект — §3.10) | §3.7 п.5 |
| полные режимы адресации (X(R) с симв. смещением, отложенная косвенность, @(R)+), автоинкремент/декремент, свёртка спилла в операнд, свёртка копии SP перед исходящими аргументами | режимы 0/1/6/27/37 | E4 | §9, §10 |
| varargs (va_start/va_arg), хвостовые вызовы, interrupt, замена SOB → DEC+BNE через BranchRelaxation | fatal / обычный вызов | E5 | §7.7–§7.9, §12 |
| соглашения о вызове кроме ccc/fastcc; inline asm с ограничениями; builtins FIS (llvm.pdp11.fadd…) | fatal / ошибка AsmPrinter | E6 | §13, §11 |
| PIC/PIE (режим 67), lld, compiler-rt (runtime для ВСЕХ зарегистрированных имён libcalls, §15.2; для f64 в §15.1 упомянут только single — вопрос к E7), DWARF | — | E7 | §14, §15 |
| LLDB | — | E8 | §16 |
| исключения C++ (invoke/landingpad/resume) | ВНЕ ОБЪЁМА ТЗ (§14.2) — честный fatal | — (решение заказчика) | §14.2 |
| кадр > 64К | честный fatal (аппаратный предел) | — | §7.3 |
| **ДЕФЕКТ (не «несделано»): phi-копия между CMP и Bcc — молчаливый неверный код** (`br` в merge с PHI на -O0, select под давлением на -O1/-O2; в наборе закреплён `call.ll: farloop` -O0) | воспроизводители `e33-phi.ll`, `e33-sel.ll`; детектор `e33-scan-hazard.ps1` | исправление — отдельный шаг ДО E3.4 (проект — §3.10) | §3.7 п.5 |

### 4.6 История планов E1 и E2 (закрыты; детали — PDP11.md §20 и git)

E1.1–E1.7 (2026-12-14, коммит 27b1479eca6e): MC-слой — TD базового набора + EIS/FIS/
VM1, ручной ассемблер, эмиттер, дизассемблер, fixup'ы/релаксация/релокации,
восьмеричный лексинг, локальные метки `n$`, модель-зависимые формы; итоги — §3.1–3.4.

E2 (2026-12-14…15; все «ожидаемые грабли» подтверждены и учтены в §3.7 и §5):
- **E2.1** 16722db8a3da — каркас: TargetMachine/Subtarget/TTI/SelectionDAGInfo/
  AsmPrinter/MCInstLower, библиотека `LLVMPDP11CodeGen`; тест globals.ll.
- **E2.2** 6c3f989a6ee5 — машинный слой: RegisterInfo/InstrInfo, оболочка
  FrameLowering, классы GR16*, пары через RegisterTuples, CSR-наборы §7.2.
- **E2.3** 2f7fca3c9c0f — CodeGen-инструкции + MCInstLower + ISel (ret, арифметика
  i16), InstrMapping «CodeGenToMC», оба пайплайна; тесты ret, arith-i16.
- **E2.4** 37e9bde6a965 — легализация и память: Wrapper, cgmem/SelectAddr, MOV_rm/
  mr/im, спиллы, минимальный пролог; тесты load-store, consts, globals-access.
- **E2.5** c05d87cd85e0 — ветвления: CMP/BIT/TST + Bcc, ромб SELECT_cg, штатный
  BranchRelaxation; тесты branches, branch-relax.
- **E2.6** 94ac446a078a — вызовы, возвраты, кадр: CallingConv, LowerCall/…, полный
  пролог/эпилог (FP, CFI, naked, VLA), восьмеричный asm-вывод (printInt); тесты call,
  args-first, args-stack, frame, naked, musttail + MC octal-output.s.
- **E2.7** 88a2c92d6110 — финализация: +10 тестов, 4 дефекта (§3.6), общий баг
  UnreachableBlockElim, PDP11SystemLibrary, регрессия 1136/6789, сборка пользователя.

---

## 5. Уроки TableGen/API LLVM 23 (чтобы не наступить повторно)

1. `RegisterClass<…, [i16], …>` — ТИПЫ СПИСКОМ (`[i16]`, не `i16`).
2. В TableGen НЕТ восьмеричных литералов `0o…` — только dec/hex/0b (пишем dec + комментарий).
3. `let Inst{15-9} = op` — поле 7 бит; класс F3 должен принимать `bits<7>`
   (JSR=0b0000100, XOR=0b0111100, MUL=0b0111000, DIV/ASH/ASHC=0b0111001..0111011).
4. Коды переходов — биты 15-8 слова; базовое слово = восьмеричный ПРЕФИКС из ТЗ
   (0004, 0010, …, 1034) × 64. ВНИМАНИЕ: префикс занимает биты 15-6, код условия =
   префикс/8: **BR=1 (000400₈), BNE=2, BEQ=3, BGE=4, BLT=5, BGT=6, BLE=7**
   (2026-12-13 ИСПРАВЛЕНО — раньше стояли 4/8/12/16/20/24/28 = префиксы ×4,
   ошибка интерпретации восьмеричной записи; старшие ветки BPL..BCS = 128..135
   (100000₈…103400₈) были верны сразу). C++-дубликат — enum PDP11::Bcc в
   PDP11BaseInfo.h (синхронизировать с FBr в TD!).
   EMT (биты 15-8) = 0o104 = 136; TRAP (биты 15-6) = 0o1044 = 548;
   MARK (биты 15-6) = 0o64 = 52 (0064NN по ТЗ — НЕ 066, это MTPI!);
   SXT (биты 15-6) = 0o67 = 55 (0067DD — НЕ 056, это SBC!);
   MFPS = 0o1067 = 567; MTPS = 0o1064 = 564.
5. SOB: `Inst{15}=0; Inst{14-9}=0b111111; Inst{8-6}=reg; Inst{5-0}=offs` (offs ровно 6 бит).
6. MARK (биты 15–6) = 52; SXT = 55; MFPS = 567; MTPS = 564; FIS = 0b0111101000000..11.
7. Генератор AsmWriter вызывает методы печати в 3-аргументной форме
   `(MI, OpNo, O)` БЕЗ STI (PassSubtarget на это не влияет); `getMnemonic` генерируется;
   для RegisterOperand без применённого PrintMethod вызывается общий `printOperand` —
   его нужно определить.
8. `MCFixupKindInfo::Flags` — БЕЗ `FKF_IsPCRel` (флаги=0; PCRel задаётся 4-м аргументом
   `MCFixup::create(Offset, Value, Kind, PCRel)`).
9. Релаксация — современный API: `mayNeedRelaxation(unsigned Opcode, ArrayRef<MCOperand>,
   STI)`, `fixupNeedsRelaxationAdvanced(F, Fixup, Target, UnsignedValue, Resolved)`,
   `relaxInstruction(MCInst&, STI)` (образец — M68kAsmBackend.cpp).
10. Писатель ELF: наследовать `MCELFObjectTargetWriter` (сам `ELFObjectWriter` — final),
    ctor `(Is64Bit=false, OSABI, EMachine=ELF::EM_PDP11, HasRelocationAddend=true)`,
    `getRelocType(Fixup, Target, IsPCRel)`; из AsmBackend возвращать через
    `std::unique_ptr<MCObjectTargetWriter>`.
11. `MCAsmInfo` — наследовать `MCAsmInfoELF(Options)`; поля `PrivateGlobalPrefix` больше
    нет (стандартный «.L» — по умолчанию).
12. **Ассемблерный лексер: `getLexer().getTok()` — ТЕКУЩИЙ токен; `peekTok()` — СЛЕДУЮЩИЙ.**
    (Ошибка с peekTok ломала разбор всех операндов.)
13. `MCExpr::print` приватный — печатать через `MAI.printExpr(O, *Expr)`.
14. `OperandVector` хранит `unique_ptr<MCParsedAsmOperand>` — при push_back НЕ вызывать
    `.release()`.
15. Чистые виртуальные `MCParsedAsmOperand`: isToken/isImm/isReg/getReg/isMem/
    getStartLoc/getEndLoc/`print(raw_ostream&, const MCAsmInfo&)` (именно с MAI!).
    У `MCTargetAsmParser` обязательно переопределить `convertToMapAndConstraints` (у нас пусто).
16. Фабрика MCDisassembler: `(const Target&, const MCSubtargetInfo&, MCContext&)`;
    библиотеке дизассемблера нужен LINK_COMPONENTS `MCDisassembler`.
17. Перед `#include "PDP11GenInstrInfo.inc"` (ENABLE_INSTR_PREDICATE_VERIFIER) и везде,
    где нужны feature-константы, включать `GET_SUBTARGETINFO_ENUM` из
    `PDP11GenSubtargetInfo.inc`.
18. `emitInstToData`: стример кодирует в ЛОКАЛЬНЫЙ буфер и САМ добавляет `CodeOffset`
    к смещениям фиксаций — инструкции дают смещения ОТ СВОЕГО НАЧАЛА (это корректно).
    Ветки идут отдельным путём `emitInstToFragment` (MCRelaxableFragment) — см. баг №1.
19. `encodeMode` для «режимов через PC» (27/37/67/77): код режима = СРЕДНЯЯ восьмеричная
    цифра (`V >> 3`), а НЕ `V & 7` (это номер регистра!). База 0–7 — сама.
20. `getGenOpLayout`: у `FmtMTPS` единственный GenOp — на позиции 0 (не 1!).
21. (Исторично — E0/E1: `llc` без `LLVMInitializePDP11Target` падал; с E2.1
    собирается и пересобирается на каждом шаге.)
22. **LLVM 23: `applyFixup(F, Fixup, Target, Data, Value, IsResolved)` получает
    `Data`, УЖЕ указывающий на место фиксации** — `Contents.data()+Offset` (фикс.
    часть фрагмента) или `VarContents.data()+(Offset-FixedSize)` (переменная часть,
    релаксируемые инструкции). Писать `Data[i]`, НЕ `Data[Fixup.getOffset()+i]`
    (баг №1; эталон — MSP430AsmBackend).
23. **LLVM 23: фрагменты переработаны** — `MCFragment` без классов-наследников:
    Kind (FT_Data/FT_Relaxable/…), фиксированная часть + переменная («var») часть
    с релаксируемой инструкцией. `emitInstToFragment` КОНВЕРТИРУЕТ текущий data-
    фрагмент: старые инструкции становятся фиксированной частью, ветвь — переменной;
    `setVarFixups` пересчитывает смещения фиксаций от начала фрагмента
    («source — от начала var-части, stored — от начала fixed»). Ветки =
    FT_Relaxable, остальные инструкции склеиваются в общий data-фрагмент.
24. **RELA-семантика фиксаций**: `maybeAddReloc` → `recordRelocation` ЗАМЕНЯЕТ
    Value на FixedValue = 0 (RELA) или Addend (REL) — после него целевую
    трансформацию (`adjustFixupValue`) применять НЕЛЬЗЯ; правильный ранний
    возврат при `!IsResolved` (иначе мусор от «adjust(0)» попадает в поле).
25. **PCRel на НЕлокальный символ (`.global`) НЕ разрешается ассемблером**:
    `ELFObjectWriter::isSymbolRefDifferenceFullyResolvedImpl` для IsPCRel требует
    STB_LOCAL → фиксация уходит в релокацию; `fixupNeedsRelaxationAdvanced`
    при `!Resolved` консервативно возвращает true (как M68k) — ветвь на глобальный
    символ релаксирует в JMP+релокацию. Это норма, НЕ баг.
26. Value в `fixupNeedsRelaxationAdvanced`/`adjustFixupValue` = S+A-P БЕЗ
    целевых трансформаций; P = адрес места фиксации (getFragmentOffset+Offset),
    «PC после слова» (+2) и деление на 2 — целиком наша забота (подтверждено
    трассировкой на t3/t4/t5 и границе ±127/128).
27. Мнемонику, закодированную в TD через isPseudo (BRCC_FAR), в C++-картах
    надо отличать от enum-ординалов TableGen: операнд BRCC_FAR хранит КОД
    КОДИРОВКИ обратной ветки (enum PDP11::Bcc), а НЕ PDP11::BEQ-ординал
    (баг: собирался мусор `02 57` вместо `02 03` = BEQ 001400₈|+2).
28. **Имя директивы в `MCTargetAsmParser::parseDirective` приходит С ВЕДОЩЕЙ
    ТОЧКОЙ** («.blkw» целиком; эталон — MSP430: `IDVal.lower() == ".long"`).
    Сравнение без точки никогда не совпадает — путь тихо проваливается
    в «unknown directive» (баг E1.4-фикса).
29. **`.word`/`.short` — НЕ generic-директивы LLVM** (generic знает `.byte`,
    `.2byte` и т.п.): `.word` обязан разбирать таргет (паттерн MSP430
    `ParseLiteralValues` → `parseMany` + `emitValue`).
30. **llvm-mc НЕ имеет опции `-mllvm`**: глобальные `cl::opt` из библиотек
    таргетов llvm-mc принимает напрямую («-pdp11-asm-octal=false»);
    `-mllvm -…` — синтаксис llc/clang (для них недоступно до E2 — llc не
    собирается). Протестировано прямое имя.
31. `add_llvm_tool_symlink(llvm-ml64 llvm-ml)` — на Windows цель-ссылка
    собирается ОТДЕЛЬНО (`cmake --build --target llvm-ml64`), иначе
    lit-тесты llvm-ml падают «command not found».
32. Аргумент директивы, переключающей radix, обязан читаться по ТЕКСТУ
    токена (не по значению): иначе «.radix 10» при восьмеричном режиме
    означало бы 8, и включить десятичный режим было бы невозможно
    (bootstrap). Аналогично помнить для E1.5: число `n$` метки всегда
    десятичное, независимо от radix.
33. Эхо стримера в `-show-encoding` печатает значения данных ДЕСЯТИЧНО
    (`.word 10` → «.short 8»; `.blkw 2` → «.zero 4») — это отладочный
    вывод MCObjectStreamer, а не печать ассемблера; CHECK-строки писать
    по фактическому выводу. «4.» в инструкции печатается как значение 4
    (точка — только входная запись).
34. **«n$» нельзя отдавать общему механизму меток**: хук
    `MCTargetAsmParser::isLabel()` → false, иначе `parseSymbol("10$")`
    создаст НЕприватный символ (уйдёт в ELF symtab). Определение тогда
    попадает в parseInstruction (маркер-операнд) + matchAndEmit
    (emitLabel). `MCSymbol::rename()` в LLVM 23 УДАЛЁН — переименовать
    созданный символ нельзя, надо не давать его создавать.
35. **`createTok(X.lower(), …)` — ДАНГЛИНГ**: StringRef-член операнда
    указывает во временный std::string; clang-сборка «работает» (UB),
    MSVC даёт мусор («неизвестная мнемоника»). StringRef-операнды
    обязаны указывать в стабильный буфер (токен лексера / IDVal
    вызывающего); приведение к нижнему регистру — внутри матчера.
36. **Не-PCRel символьная фиксация НЕ резолвится ассемблером**
    (MCAssembler::evaluateFixup: `IsResolved = Target.isAbsolute()`):
    «.word символ» / «#символ» ВСЕГДА уходит релокацией — и это канон
    (проверено на MSP430: релокация пишется НА СЕКЦИЮ, addend =
    смещение). Следствия: (а) ELFObjectTargetWriter обязан мапить
    generic FK_Data_1/2/4; (б) temp-символы («.L…») в symtab НЕ
    попадают даже при релокации; (в) поле в объекте — 00 00 (RELA).
37. Общий parseExpression НЕ вызывает хук `parsePrimaryExpr` таргета
    для ВЕДУЩЕГО выражения (только для RHS бинарных) — перехват ссылок
    «n$» делается в целевом parseGenOp/директивах ДО parseExpression.
38. PowerShell-обёртки портят проверки: `2>`-редирект пишет UTF-16 c
    BOM, пайп в FileCheck транскодит кириллицу; ручные прогоны
    FileCheck — только через `cmd /c … 2> файл` (сырые байты) или через
    lit. Плюс `Select-Object -First N` обрезает stdout — сверять
    вывод по полному лог-файлу (не по усечённой консоли).
39. **Режимы 6/7 у «X(Rn)» и «A» (то же с @) кодируются ОДИНАКОВО**
    (AM_IX=AM_Rel=6, AM_IXD=AM_RelD=7) — «индексный» и
    «относительный» различаются ТОЛЬКО регистром (PC=R7). Любая
    проверка «операнд — голое выражение?» обязана смотреть И режим,
    И базу (баг E1.6: `br 10(R0)` проходил проверку по режиму).
    Аналогично различаются «#»/«(PC)+» и «@#»/«@(PC)+».
40. Формы «#»/«@#» (режимы 2/3 с PC) — НЕ «настоящий» авто±: в
    §1.4 п.3 их исключение сформулировано в (д), и та же логика
    обязана применяться в (а)/(б)/(г) (иначе «MOV PC,@#A» из
    примера (в) ложно попадает и в (а)).
41. `MCAsmParser::Warning(SMLoc, Twine, SMRange={})` — есть и
    работает (llvm-mc печатает «warning:», exit code НЕ меняет);
    опции таргета в llvm-mc — напрямую (`-pdp11-warn-model-
    dependent=false`), как у `-pdp11-asm-octal`. В lit «чистый
    вывод» проверяется ведущим+хвостовым `CHECK-NOT` вокруг
    положительной строки.
42. **Константные PCRel-фиксации**: парсер НЕ должен сворачивать
    MCConstantExpr в imm для режимов 67/77 (доп. слово зависит от
    адреса инструкции!); штатный MCAssembler::evaluateFixup для
    PCRel резолвит ТОЛЬКО фиксации с Add-символом (константа
    ушла бы в релокацию на секцию с битым аддендом). Решение —
    хук `MCAsmBackend::evaluateFixup` (образец ARM): при
    Target.isAbsolute() вычислить C−(FragOffset+FixupOffset)
    самому и вернуть true. Покрывает pc16/br8/sob6 разом.
43. **Контракт getInstruction на неудаче**: Size обязан быть
    задан явно на КАЖДОМ пути Fail. llvm-objdump НЕ инициализирует
    Size (протухшее значение → slice за концом буфера → assert,
    либо молчаливый рассинхрон); llvm-mc при Size==0 скипает 1
    байт. Для слово-выровненного ISA: Fail при ≥2 байтах →
    Size=2 (оба потребителя используют ненулевой Size как
    скип), хвост <2 байт → Size=0; suggestBytesToSkip → 2.
44. **llvm-mc -disassemble: `[байты]` = atomic block** — неудача
    декодирования внутри блока даёт НЕнулевой rc; bare-байты дают
    rc=0 даже с warning'ами. Следствие для lit: `not X 2>&1 | Y`
    — конвейер pipe_err собирает ЛЮБОЙ упавший stage (не только
    последний!), поэтому «not» при rc=0 ломает RUN. Отрицательные
    дизассемблерные тесты — каждое слово в скобках (образец —
    MSP430/unknown.txt).
45. **Печать инструментов**: readobj -r/-h — hex ВЕРХНИМ регистром
    («0x1A»); `.rept N` при восьмеричном лексинге читает N как
    восьмеричное («.rept 127» = 87₁₀) — счётчики в тестах писать
    «127.»; унарный минус в операндах различать peekTok'ом («-(» =
    автодекремент, иначе выражение).
46. **LLVM 23: `CodeGenTargetMachineImpl::initAsmInfo` ассертит
    согласие `MCAsmInfo::ExceptionsType` ↔ `Triple::
    getDefaultExceptionHandling()`**. Для pdp11 Triple (регистрация E0)
    возвращает **DwarfCFI** — заголовок таргета ОБЯЗАН ставить
    `ExceptionsType = ExceptionHandling::DwarfCFI` (E1-шный None —
    assert-падение llc на любом запуске). Это заявка ФОРМАТА .cfi_-
    директив (DWARF/CFI, §7.3), а НЕ поддержка C++-исключений:
    личностей EH нет, DwarfEHPrepare на функциях без invoke — no-op
    (канон MSP430: ExceptionsType = DwarfCFI).
47. **`-gen-sd-node-info` при НУЛЕ SDNode-определений генерирует
    ПУСТОЙ массив `SDNodeDescs[]` — MSVC отклоняет его (C2466: массив
    нулевого размера)**; цель обязана иметь ≥1 целевого ISD-узла уже к
    первому включению GET_SDNODE_DESC. Поэтому PDP11InstrCodeGen.td на
    E2.1 содержит первый узел PDP11ISD::Wrapper (§7.4, нужен с E2.3).
48. **MSVC требует ПРЕДВАРИТЕЛЬНОГО объявления для qualified-определения**,
    которое разворачивает `INITIALIZE_PASS` (`void llvm::
    initializePDP11AsmPrinterPass(...)`): без include `PDP11.h`
    (место объявления) — C2039 «не является членом llvm». MSP430 получает
    его через `#include "MSP430.h"` в AsmPrinter.cpp — наш код повторяет
    этот паттерн.
49. **Секции .inc НЕ идемпотентны при повторном `#define`**: перенос
    `GET_INSTRINFO_ENUM`/`GET_SUBTARGETINFO_ENUM` в общий заголовок
    (PDP11MCTargetDesc.h) даёт ДУБЛИ enum в каждом TU, который подключал
    их напрямую (C2365: переопределение перечислителя). В общий заголовок
    переносить только НОВЫЕ секции (например, GET_INSTRINFO_MC_HELPER_
    DECLS), прямые включения E1-файлов не трогать.
50. **LLVM 23: `ExpandIRInstsPass::run` (добавляется пайплайном ДО ISel
    безусловно) разыменовывает `STI->getTargetLowering()`** —
    ExpandIRInsts.cpp:1454. Субтаргет без TargetLowering (E2.1/E2.2)
    даёт access violation на ЛЮБОЙ функции модуля. Вывод: минимальный
    каркас обязан явно документировать «функции не поддерживаются до
    TargetLowering», а не создавать пустой TargetLowering ради
    избежания крэша (пустой TL дал бы молча пустые тела функций — хуже
    честного падения). Полноценный PDP11ISelLowering — E2.4.
51. **Порядок enum регистров — «натуральная» сортировка ИМЁН записей
    (`LessRecordRegister`, Record.h: цифры — численно, буквы —
    лексикографически), а НЕ порядок определения в .td.** Явная пара
    `RegisterWithSubRegs<"R0_R1">` встала бы МЕЖДУ `R0` и `R1`
    (R0 < R0_R1 < R1), разорвав континуум, на который опираются
    дизассемблер (`PDP11::R0 + idx`, PDP11Disassembler.cpp:135) и
    `PDP11::getRegIndex` (assert+арифметика). Решение: **пары — ТОЛЬКО
    через `RegisterTuples`**: синтезированные регистры нумеруются ПОСЛЕ
    всех явных (CodeGenRegBank: явные → сортировка → нумерация, затем
    tuples → нумерация), имена синтезируются конкатенацией имён
    половин через «_» (ARM-паттерн Tuples2Rnosp/GPRPair). Проверено
    префлайтом: PSW=1, R0..R7=2..9, R0_R1/R2_R3/R4_R5=10..12.
    Побочно: asm-алиасы регистров (AltNames «sp»/«pc») НЕ создают
    C++-имён — в коде только PDP11::R6/R7.
52. **Сгенерированный GET_REGINFO_TARGET_DESC (LLVM 23) содержит
    devirt-хелпер `PDP11GenRegisterInfo::getFrameLowering(MF)` с
    `static_cast<const PDP11FrameLowering*>` — класс FrameLowering
    обязан существовать ПОЛНЫМ типом в единственном TU секции** (у нас —
    PDP11RegisterInfo.cpp, канон MSP430). Плюс PEI разыменовывает
    `getSubtarget().getFrameLowering()` на любой функции
    (PrologEpilogInserter.cpp:861). Отсюда оболочка PDP11FrameLowering
    на E2.2 (вместо E2.6 по плану): параметры кадра + hasFP + пустой
    пролог; полный — E2.6. См. также урок 48-стиля: MSVC не тянет
    транзитивно полные типы (TargetMachine.h/MCAsmInfo.h в наших TU —
    явными include), а опкоды в InstrInfo-коде требуют GET_INSTRINFO_ENUM
    (секция НЕ входит в GET_INSTRINFO_HEADER/CTOR_DTOR).
53. **Reserved-регистр резервируется ВМЕСТЕ с парами (суперрегистрами),
    его содержащими**: R5 при FP резервируем и как R5, и как R4_R5 —
    регистровые юниты делятся, и аллокатор GR32Pair (когда появится
    на E3) мог бы выбрать пару, испортив FP «старшей половиной»
    (TargetRegisterInfo.h: «reserve the super registers of a reserved
    register as well»). Аналогично канонические MC-команды НЕ имеют
    def-слотов (GenOp-тройка): MachineVerifier «Explicit operand
    marked as def» (MachineVerifier.cpp:2631) — copyPhysReg/спилы
    требуют CodeGen-only форм (MOV_rr — E2.3, MOV_mr/rm — E2.4).
 54. **Паттерн-«копия» `(set RC:$dst, RC:$src)` — ЗАПРЕЩЁН: TableGen
     генерирует для него ВСЕСЪЕДАЮЩУЮ ветку матчера**
     (`OPC_RecordNode; OPC_CheckType iVT; MorphNodeTo(копия)` — БЕЗ
     проверки opcode и числа входов), стоящую в таблице РАНЬШЕ
     простых rr-паттернов: она ловит ЛЮБОЙ не сматченный ранее узел
     этого типа — у нас `or` сморфился в замкнутый `MOV_rr t5(t5)`
     (узел — свой собственный операнд; LiveIntervals «Use not
     jointly dominated by defs»; трейс `-debug-only=isel`:
     «Morphed node: t5: i16 = MOV_rr t5»). MSP430-канон: их
     MOV16rr-паттерн генератором СКИПАЕТСЯ (в MSP430GenDAGISel.inc
     отсутствует) — копии идут штатным путём COPY →
     expandPostRAPseudo → copyPhysReg. ДИАГНОСТИКА: замкнутый
     `X = MOV_rr X` в MIR после ISel = именно эта ветка.
 55. **Формальные аргументы: CopyFromReg — от VIRTUAL регистра +
     `MRI.addLiveIn(PhysReg, VReg)`** (канон MSP430
     LowerCCCArguments): CopyFromReg(физрег) в эмите даёт
     «%vreg = COPY $phys», и MachineVerifier требует physreg в
     liveins блока («Using an undefined physical register»);
     CopyFromReg(vreg) БЕЗ addLiveIn — vreg не имеет def, а
     EmitLiveInCopies ДРОПАЕТ livein с «неиспользуемым» vreg
     («no non-dbg uses», MachineRegisterInfo.cpp:492) → замкнутые
     определения; InstrEmitter.cpp:91: «SrcReg.isVirtual() — Just
     use the input register directly».
 56. **analyzeBranch: терминатор-не-ветвь (RET/эпилог) обязан давать
     «return true» (не analyzable)** — MSP430-канон
     `isUnpredicatedTerminator(*I)`: обычные инструкции → break
     (ниже ветвей нет), терминатор-не-ветвь → return true. Иначе
     MachineVerifier решает «блок fall-through», видит barrier в
     конце («MBB exits via unconditional fall-through but ends with
     a barrier instruction!», MachineVerifier.cpp:806). Побочно:
     implicit use/def ЗАРЕЗЕРВИРОВАННЫХ регистров верификатору
     не мешают («Reserved registers may be used even when 'dead'»,
     MachineVerifier.cpp:3123) — PSW/R6 на CodeGen-формах
     декларативно допустимы; и ≥2 одновременно живых значений при
     -O0 → fast RA назначает callee-saved → PEI зовёт
     storeRegToStackSlot (CSR) — тесты селекции обязаны держать
     одно живое промежуточное значение до E2.4/E2.6.
 57. **Custom-легализация на НЕЛЕГАЛЬНОМ типе расщепляется на ДВА
     хука** (LegalizeTypes.cpp:47/2134/3220/5800 — все четыре входа
     сначала зовут CustomLowerNode): узел с нелегальным РЕЗУЛЬТАТОМ
     (ADD/SUB i32) → `ReplaceNodeResults` (ExpandIntegerResult →
     CustomLowerNode(LegalizeResult=true); БАЗА — llvm_unreachable
     «not implemented for this target» — переопределять обязательно);
     узел с нелегальными ОПЕРАНДАМИ и легальным результатом (SETCC/
     BR_CC i32 — результат по умолчанию getSetCCResultType =
     getPointerTy = i16) → `LowerOperation` через LowerOperationWrapper
     (ExpandIntegerOperand → CustomLowerNode(false); база LowerOperation
     просто abort'ит). Диагностический приём E2.4: оба хука дают
     фатальные сообщения «до E3» ДО генерик-расщепления (генерик для
     ADD i32 строит SETCC/zext-цепочки вместо ADC — семантически
     верно, но нецелево и умирает позже «Cannot select»).
     Незарегистрированный узел → вернуть ПУСТОЙ результат → генерик
     (канон MSP430 LowerOperation default: return SDValue()).
 58. **Размер инструкции с НЕПОСРЕДСТВЕННЫМ ИСТОЧНИКОМ + памятью
     приёмника: «2 + 2×(доп. слова КАЖДОГО операнда)»** —
     getInstSizeInBytes обязан считать ОБА: MOV_im «MOV #imm,mem» =
     2 + 2 (#imm, режим 27) + 2×(память: mode 1 — 0, @#A/X(R) — 2) →
     4/6 байт. Поймано objdump'ом (f6 15 07 00 00 00), до — таблица
     занижала на слово (BranchRelaxation E2.5 считал бы неверно).
     Плюс уроки E2.4-спилов: (а) дефолтный CSR-путь PEI
     (TargetFrameLoweringImpl.cpp:199) передаёт в storeRegToStackSlot
     `TRI->getMinimalPhysRegClass(Reg)` = КАНОНИЧЕСКИЙ класс (у нас
     GR16, все 8), а RA — класс аллокации (GR16Alloc): проверка «if
     (RC == &…AllocRegClass)» ЗАВЕДОМО роняет CSR — проверять
     `RegClass.contains(Reg)` ПО РЕГИСТРУ; (б) MIOperandInfo в LLVM 23
     — ТОЛЬКО dag-форма `(ops …)`, строкочная «(ops …)» отклоняется
     («Field 'MIOperandInfo' of type 'dag' is incompatible»); (в)
     MachinePointerInfo живёт в MachineMemOperand.h (отдельного
     MachinePointerInfo.h НЕТ — C1083); (г) явное использование
     ЗАРЕЗЕРВИРОВАННОГО регистра (PC в base-слоте cgmem для @#A)
     верификатору допустимо: liveness проверяется только для
     не-резерва (MachineVerifier.cpp:3077 «Reg.isPhysical() &&
     !isReserved(Reg)»), а класс операнда обязан содержать R7 —
     базовый слот cgmem типируется каноническим GR16 (R0..R7).
 59. **Порядок легализации: ПОЛЬЗОВАТЕЛИ раньше операндов + fallthrough
     Custom→Expand.** SelectionDAGLegalize::Run (LegalizeDAG.cpp:6346)
     идёт по allnodes С КОНЦА списка (новейшие первыми) — brcond
     расширяется ExpandBRCOND ДО Custom-лайнинга его SETCC-операнда:
     условие доходит «сырым» (иначе SETCC→SELECT_CC съел бы его) —
     эмпирика MSP430 `cmp/jge` и наша форма совпадают. Custom-узел
     с ПУСТЫМ LowerOperation падает в Expand (стр. 1361-1395) —
     не «отказ», а способ сослаться на генерик-расщепление. TD для
     E2.5: (а) паттерн void-узла (SDT<0,…> + SDNPHasChain) — ТОЛЬКО
     ВНУТРИ def (внешний Pat<> → «Cannot have void nodes inside of
     patterns!»); (б) предикат константы — `ImmLeaf<i16, [{ … Imm ==
     PDP11::…; }]>`; «PatLeaf<(i16),…>» — «Type cast only takes one
     operand!», а (i16 imm) в PatLeaf-профилях — это «тип + матчер»;
     (в) класс-параметр для узла/листа — SDPatternOperator (строгая
     типизация шаблонов TD: ImmLeaf НЕ PatLeaf-параметр);
     (г) i16imm (Operand) во ВХОДНОЙ стороне паттерна — «Unknown
     leaf kind» (только генерик imm); (д) унаследованный от цели
     BaseInfo в паттерне-предикате допустим (enum виден в матчете —
     GET_INSTRINFO_ENUM подключён в PDP11ISelDAGToDAG.cpp с E2.3).
 60. **Спиллы RegAllocFast ЯКОРЯТСЯ на инструкции с vreg-операндами;
     phi-предок с CMP — ЗАПРЕЩЁН (PDP-11: MOV ставит N/Z).**
     fastRA: (а) live-out vreg — спилл СРАЗУ ПОСЛЕ DEF (в т.ч. до
     CMP — безопасно); (б) phi-копия (PHIElim, конец блока-предка)
     сворачивается в спилл ПЕРЕД терминатором предка — если предок
     содержит CMP+Bcc, спилл встаёт МЕЖДУ ними и ветвь читает флаги
     от `mov` (у MSP430 их MOV флагов НЕ ставит — их Select16-ромб
     живёт с прямым потомком thisMBB; наш MOV_mr имеет Defs=[PSW]).
     РЕШЕНИЕ (EmitInstrWithCustomInserter): оба phi-предка ромба
     SELECT_cg — СВЕЖИЕ БЕЗФЛАГОВЫЕ блоки (copyF — layout-приёмник
     fallthrough, copyT — с BR_cg на merge). Проверено на if/else:
     phi-копии обычных слияний живут в t/f-блоках IR-CFG — там
     флагов нет, CMP/Bcc остаются адъяцентными при любой нагрузке
     (тест e25-press: 6 live-volatile — спиллы до cmp).
 61. **Целевые директивы AsmParser: Failure ⇔ pending error (assert в
     parseStatement).** Токен-ошибка лексера (AsmToken::Error — у нас
     цифры 8/9 в восьмеричном режиме) НЕ является pending error:
     AsmParser::parsePrimaryExpr на ней просто возвращает true («If we
     have an error assume that we've already handled it»), а токен
     доталкивает до парсера AsmParser::Lex() (`Error(getErrLoc(),
     getErr())`) — но только когда его вызывает ОБЩИЙ код. Целевая
     директива (PDP11AsmParser::parseDirective), вернувшая Failure с
     таким токеном, роняет assert «Should only return Failure iff
     there was an error» (AsmParser.cpp:1942; llvm-mc на «.word 8»).
     Лекарство: directiveFailure() → `getParser().addErrorSuffix("")`
     (штатный «propagate lexer error»: Lex() + суффикс), иначе
     TokError(Msg). Инструкции (parseInstruction → bool) этому assert'у
     не подчиняются.
 62. **setOperationAction для «бестиповых» узлов — по ТИПУ ЗНАЧЕНИЯ.**
     LegalizeDAG смотрит действие по `Node->getSimpleValueType(0)`:
     DYNAMIC_STACKALLOC → MVT::i16 (результат-указатель; с MVT::Other
     останется «Cannot select» уже после легализации), STACKSAVE/
     STACKRESTORE/VASTART → MVT::Other (значений нет/игнорируются —
     канон MSP430: STACKSAVE под Other). FRAMEADDR/RETURNADDR — по
     типу указателя. «Custom зарегистрирован, но LowerOperation не
     вызывается» — почти всегда неверный ключ типа.
 63. **CALLSEQ-псевдо селятся паттернами.** ADJCALLSTACKDOWN/UP без
     `[(callseq_start timm:$amt1, timm:$amt2)]` / `[(callseq_end …)]`
     (SDNode<ISD::CALLSEQ_*> с SDCallSeqStart/End<[SDTCisVT<0,i16>,…]>
     — ОБА операнда типизированы, иначе «Could not infer all types»)
     дают «Cannot select: callseq_end». Профиль узла вызова:
     SDTypeProfile<0, -1, [SDTCisVT<0, iPTR>]> + SDNPVariadic —
     NumResults НЕ включает цепочку/glue (с <1,…> верификатор DAG:
     «expected 3, got 2»; профиль MSP430 SDT_MSP430Call<1,1> потому
     и «работает», что их тесты не запускают -verify-machineinstrs);
     glue — SDNPOptInGlue (обязательный InGlue падает на вызове БЕЗ
     регистровых аргументов: «operand #N expected glue, got Untyped»).
 64. **Радикс текстового asm — свойство диалекта (MCAsmInfo::printInt).**
     Данные, .zero/.comm/.p2align/.file/.loc/ULEB и .cfi_* печатаются
     MCAsmStreamer'ом МИМО InstPrinter; чтобы asm-вывод цели с
     не-десятичным диалектом собирался её же ассемблером, нужен хук в
     ОБЩЕМ коде (MCExpr::print для констант в выражениях + точки
     печати целых в MCAsmStreamer), дефолт — десятичный (остальные
     таргеты не меняются). Целевой подкласс MCAsmStreamer (~20
     методов-копий) или «гибридный» радикс в парсере — хуже.
     Побочно меняются собственный asm-вывод llvm-mc и комментарии
     fixup (--show-fixups: «value: 170000» вместо «61440») — обновить
     MC-тесты. И проверять `printRegName`: asm-стример зовёт его для
     .cfi_*, базовый — llvm_unreachable.
  65. **RTLIB::Libcall → LibcallImpl и «реализация без имени» (общий баг
      применимости).** В LLVM 23 имя libcall'а даёт целевая
      `SystemRuntimeLibrary` в llvm/include/llvm/IR/RuntimeLibcalls.td
      (генерация — include/llvm/IR/CMakeLists.txt, -gen-runtime-libcalls;
      .inc включён в IR/RuntimeLibcalls.h → правка файла перестраивает
      почти всё). Для таргета без записи `getLibcallImpl(MEMCPY)` даёт НЕ
      Unsupported, а impl с пустым именем:
      `SelectionDAG::getExternalSymbol(LibcallImpl)` →
      `ExternalSymbolSDNode::getSymbol() == nullptr`, а LowerCall строил
      std::string из него (AV, «PLEASE submit a bug report»). Падали только
      memcpy/memset/memmove (impl_memcpy…), memcmp/strlen имеют статичные
      имена. Обходные пути без правки общего td —
      `Subtarget::initLibcallLoweringInfo` (ARM/MSP430/Mips/Sparc) или
      `TargetLowering::setLibcallImpl`; выбран td — предписан ТЗ §11. В
      LowerCall проверять `E->getSymbol()` на nullptr. Порог инлайна
      memcpy в DAG — 8 загрузок-слов; непостоянный размер без libcall'а
      PreISelIntrinsicLowering разворачивает байтовым циклом.
  66. **UnreachableBlockElim перенумеровывает блоки ВСЕГДА, а «изменено»
      сообщает только при удалении блоков (общий баг LLVM).** В new-PM это
      сохраняет устаревший SlotIndexes (MBBRanges индексируются НОМЕРОМ
      блока), если анализ построен до прохода (detect-dead-lanes) и ISel
      создал блоки не по порядку номеров (switch → layout 0,5,6,1,2,3,4;
      ромб SELECT_cg): LiveIntervals падает «Cannot create empty or
      backwards segment» (LiveInterval.h:181; UseMBB получает чужой
      диапазон: Start ≥ End). Симптом — только -O1/-O2 и только
      -enable-new-pm; на -O0 SlotIndexes строится уже после
      перенумерации; legacy не затронут (другой порядок запросов
      анализов). Воспроизводится на MSP430 тем же IR. Исправление —
      сообщать об изменении при смене номеров (UnreachableBlockElim.cpp).
      Диагностика: временный errs() в LiveRangeCalc::findReachingDefs
      (Start/End + диапазоны и первые инструкции всех блоков) и LLDB
      Debug-сборки пользователя: `lldb --batch -s <cmdfile> -- llc …`
      (`frame select N`, `frame variable`; `expression …` падает по DEP —
      значения выводить через frame variable). Все тесты E2.3–E2.6 шли на
      -O0 либо -O2 только в legacy — см. п.72.
  67. **DAGCombiner сужает загрузку ДО легализации.** «trunc (load i16)»
      стекового promoted-аргумента (i1/i8) сжимается в «load i8»
      (reduceLoadWidth) без проверки легальности (isLegalNarrowLdSt
      проверяет её лишь при LegalOperations), легализатор превращает
      результат в anyext-загрузку байта → «Cannot select: load (s8)».
      Целям без байтовых загрузок — `shouldReduceLoadWidth` → false для
      NewVT уже 16 бит (пустой Undefs/дефолт — остальное).
  68. **Смещение X(R) — по модулю 2^16.** eliminateFrameIndex обязан
      приводить смещение к диапазону эмиттера И ассемблера
      (−32768..65535): для FP-кадра > 32К смещение < −32768; «mov
      -102324(R5)» печатается, эмиттер объекта пропускает, ассемблер
      отвергает — ловится только двойной проверкой синтаксиса (asm →
      llvm-mc). Заворачивать только ОТРИЦАТЕЛЬНЫЕ (FP-кадр): положительное
      смещение > 65535 — не адрес (стековый аргумент при кадре почти 64К),
      заворачивание даёт тихо неверный адрес → честный fatal. objdump
      печатает смещение БЕЗЗНАКОВЫМ восьмеричным
      (−6 → 177772(R5), −2000 → 174060(R5)).
  69. **EH без EH-регистров — мусор, а не отказ.** Без
      setExceptionPointerRegister/SelectorRegister SelectionDAGBuilder
      для landingpad строит CopyFromReg «регистра 0»: с
      -verify-machineinstrs — ошибка верификатора, без него — молча
      неверный код. Честный отказ — в ISel по факту EH-инструкций
      (invoke/landingpad/catchswitch/funclet), НЕ по hasPersonalityFn
      («личность» без EH-инструкций безвредна). Unused landingpad общий
      DwarfEHPrepare выкидывает до ISel на -O2 — в тесте результат
      landingpad должен использоваться.
  70. **FileCheck/lit-грабли.** Префикс распознаётся в ЛЮБОМ месте строки
      после комментария («; С FP: buf» — это директива FP:) — не писать
      «ПРЕФИКС:» в пояснениях; split-file называет файлы как секция
      («;--- x.ll» — с расширением, иначе файл «%t/x»); после метки блока
      идёт «; %bb.N:» (и после ветви — «; %bb.M:») — CHECK-NEXT после
      LABEL/ветви не годится; заголовок objdump содержит имя файла —
      «tail -n +3» перед diff; «not --crash» — только для report_fatal_error
      (AV/abort), для «llc: error:» (inline asm) — обычный «not»; llc не
      принимает «-Os»; FileCheck-COUNT-ы писать по одному операнду
      («mov R2, N(R)» не матчит загрузку «mov N(R), R2»).
  71. **PowerShell/кириллица/инструменты (E2.7).** Кириллица в INLINE-
      командах ненадёжна (замены «не находятся», строки искажаются) —
      тексты с кириллицей писать write-инструментом в файл и подавать
      скриптам (e26-patch.ps1 — спек «@@@ путь / old / === / new»),
      точечные правки — по ASCII-фрагментам (regex на цифры/байты) или
      [char]0x04XX; edit-инструмент спотыкается и на ОДИНОЧНЫХ ASCII-
      строках рядом с кириллицей. «$m:» — ошибка (нужно «${m}»);
      «@(@('a'))» разворачивается; переменная, присвоенная в команде с
      «cd», может оказаться пустой — проверять перед индексированием
      (один раз обрезал файл: $end = −1 → «$L[$end..]»); here-strings в
      однострочных командах не работают — файл через write.
  72. **-O2 в тестах обязателен, оба пайплайна.** Тесты только на -O0 (или
      -O2 в legacy) скрывали generic-краш new-PM (п.66). С E2.7 новые
      тесты содержат RUN-строки -O2 в обоих пайплайнах; перед фиксацией
      шага — проход по всем CodeGen/PDP11 с -O1/-O2 в обоих пайплайнах
      (rc + верификатор) и прогон «двойной проверки» на -O2.

73. **Действие `LibCall` работает только для операций, перечисленных в
     `ConvertNodeToLibCall`** (LegalizeDAG.cpp:4757–5480: MUL, SDIV/UDIV/SREM/
     UREM, SDIVREM/UDIVREM, CTPOP, CTLZ_ZERO_POISON, FP-набор). Для прочих
     операций на ЛЕГАЛЬНОМ типе «LibCall» = узел остаётся нелегальным («Cannot
     select»). Порядок для простого узла (:1357–1406): Custom →
     `LowerOperation`; пусто → `ExpandNode`; пусто → `ConvertNodeToLibcall`.
     Скалярные SHL/SRA/SRL: ни libcall (нет case), ни Expand (assert «Unable to
     legalize non-vector shift», :4610) — только Custom.
74. **Для Expand-типов диспетчер `ExpandIntegerResult` идёт по опкоду, а не по
     действию** (LegalizeIntegerTypes.cpp:3232–3381): libcall смотрят только
     `ExpandIntRes_MUL` (после `expandMUL`; при Unsupported-имени —
     `forceExpandMultiply`), `_CTPOP` (действие LibCall), `_SDIV/_SREM/_UDIV/
     _UREM` (напрямую; UDIV/UREM сначала пытаются `expandDIVREMByConstant` —
     нужен легальный MULHU/UMUL_LOHI в узком типе); CTLZ/CTTZ/сдвиги —
     пословные раскладки без libcall. Отсюда бесконечная рекурсия «пословная
     раскладка широкого ↔ Custom-промоция узкого»: широкий узел брать в Custom
     раньше, чем раскладка породит узкие.
75. **`isOperationLegalOrCustom(Op, VT)` = `isTypeLegal(VT) && (Legal ∨
     Custom)`** (TargetLowering.h:1381–1389): действие Legal/Custom на
     ЛЕГАЛЬНОМ типе управляет generic-раскладками ШИРОКИХ типов (`expandMUL`
     → SMUL_LOHI/MULHS; `expandDIVREMByConstant` → MULHU/UMUL_LOHI,
     TargetLowering.cpp:8604; DAGCombiner visitSDIV/UDIV). По умолчанию
     Legal остаются MULHS/MULHU/SMUL_LOHI/UMUL_LOHI, CTPOP/CTLZ/CTTZ, сдвиги
     (TargetLoweringBase.cpp:1063–1334: Expand по умолчанию — у
     CTLZ/CTTZ_ZERO_POISON, overflow-/carry-операций, FLOG/FEXP/…).
76. **Состав `DefaultRuntimeLibcallImpls` ≠ «без i128/f128»**
     (RuntimeLibcalls.td:915–1275, 1800–1826): BaseList вычитает только
     Int128RTLibcalls {`ashlti3`, `lshrti3`, `ashrti3`, `multi3`}, f80 и
     ppcf128; остаются `__divti3/__udivti3/__modti3/__umodti3/__clzti2/
     __popcountti2`, все `*tf3` и libm `*_l_f128`, i8 `*qi3`, `__mulosi4`,
     f16/bf16, `*_chk`, атомики, libm f32/f64, fenv. Полный состав (459 имён)
     декодируется из битов любого target-блока .inc (`e31-decode-bitset.ps1`,
     `e31-default-table.ps1`; таблица — `e31-default-table-a.txt` в
     страховочной копии §1); вычитание готового фильтра — паттерн PPC
     (`(sub DefaultRuntimeLibcallImpls, memcpy, DefaultRuntimeLibcallImpls_f128)`,
     :3068).
77. **`TargetLibraryInfoImpl(Triple)`: `setIntSize(isArch16Bit ? 16 : 32)`**
     (TargetLibraryInfo.cpp:123) — «int» libcalls для pdp11 = i16 (счётчик
     сдвига, int-результаты `__popcount*`/`__clz*`: LegalizeIntegerTypes.cpp
     :4426, :5316).
78. **`makeLibCall(DAG, RTLIB::Libcall, …)` при Unsupported-имени —
     `reportFatalInternalError("unsupported library call operation")`**
     (TargetLowering.cpp:155–160); перегрузка с `LibcallImpl` даёт
     ExternalSymbol (пустое имя — урок п.65). Enum `RTLIB::LibcallImpl`
     (`impl_<имя записи td>`, напр. `impl___mulhi3`) существует всегда;
     доступность — битовая маска `SystemAvailableImpls` по тройке.
79. **CTTZ без `and`**: `cttz(x) = ctpop((x−1) & ~x)`, причём `(x−1) & ~x` —
     одна команда `BIC` (andnot); для x = 0 даёт ширину типа. Имён `__ctz*` в
     libgcc/compiler-rt нет, `CTTZ_I*` в RuntimeLibcalls.td отсутствует —
     libcall для cttz невозможен в принципе.
80. **Среда: ошибка ввода-вывода при листинге каталога (DirIOError) — СТОП, в
     этот каталог не писать.** На E3.1 первый симптом (13:19,
     `Get-ChildItem F:\etc\temp\opencode`) был проигран, после чего на
     повреждённый том записано ещё ~20 небольших файлов (`e31-*`). Состояние
     тома проверяется чтением: `Get-Volume <буква>` (HealthStatus /
     OperationalStatus), журнал System (Ntfs 55/98). Ошибка ninja «corrupted
     and unreadable» — не повод переконфигурировать сборку.
81. **Среда: конфигурация контроля — явная, линия регрессии — поимённая.**
     Прежний контроль (E0–E2.7) был «Release» только по имени: в его кэше все
     `CMAKE_*_FLAGS*` были пустыми (сломанная инициализация при первой
     конфигурации), т.е. БЕЗ `/O2` и БЕЗ `/DNDEBUG` — фактически /Od с
     включёнными assert'ами, и тесты PDP11 неявно на это опираются
     (`unsupported.ll`: имена узлов `tNN` печатает только код под
     `#ifndef NDEBUG`; ещё 2 теста 9 наборов без assert'ов уходят в
     Unsupported). Восстановление после аварии — fresh configure с
     `-DLLVM_ENABLE_ASSERTIONS=ON` (+ `/O2`, `LLVM_BUILD_TESTS=ON`): линия
     совпала точно (1136), полная пересборка — 2199 шагов за ~4 мин. Правила:
     командную строку конфигурации хранить в файле (`cfg-check.cmd` — старый
     потерян вместе с томом), эталонный лог 9 наборов — с `--show-unsupported`
     (`e31-reg-base.log`); отличия линии без объяснения — стоп.
82. **`SelectionDAGLegalize::LegalizeOp` assert'ит легальность всех типов узла
     и операндов** («Unexpected illegal type!»). В `LowerOperation` (легализация
     ОПЕРАЦИЙ — типы уже легальны) нельзя строить узлы i32/i64 — только
     легальные узлы и готовые вызовы; в `ReplaceNodeResults` (ТИПОВАЯ
     легализация) — можно (в т.ч. вернуть значение нелегального типа:
     `makeLibCall().first`, `ZERO_EXTEND` — легализатор разделит сам).
     Промоция операции к i32 через `setOperationPromotedToType` годится только
     если промотированный тип легален (X86, Hexagon), иначе assert.
83. **32-битный аргумент libcall'а из слова без узла i32** — хук
     `TargetLowering::splitValueIntoRegisterParts` (первая строка
     `getCopyToParts`) + `MakeLibCallOptions::setOpsTypeOverrides({i32})`:
     `{x, 0}` для типа IR i32 от узла i16 (генерик построил бы ZERO_EXTEND i32).
     Хук не получает ExtendKind — только для беззнакового расширения и с точным
     условием (VT, PartVT, NumParts), иначе false (generic). Так делают ARM,
     RISCV, SystemZ, PPC.
84. **`MCRegisterClass::contains()` не понимает виртуальные регистры**
     («This does not include virtual registers»): проверка
     `GR16AllocRegClass.contains(SrcReg)` в `storeRegToStackSlot`/
     `loadRegFromStackSlot` всегда ложна для спилла RA. RegAllocFast
     сворачивает спиллы в memory-операнды и этих хуков не вызывает — дефект
     жил с E2.4 до первого явного спилла Greedy (-O2). Проверять по классу:
     `GR16AllocRegClass.hasSubClassEq(RC)`.
85. **`SelectionDAG::getNode(EXTRACT_ELEMENT)` для целых = `srl` + `trunc`**
     (извлечение слова i32/i64 — сдвиг на 16/32/48). Custom-действие для
     сдвигов i32/i64 обязано пропускать константы, кратные ширине слова,
     генерику (`ExpandShiftByConstant`: пересылка слов, 0 вызовов) — иначе
     КАЖДОЕ извлечение слова (старшие слова результата libcall'а при возврате
     i32/i64) становилось вызовом `__lshrsi3/__lshrdi3` (до 3 лишних вызовов
     на функцию). Диагностика качества: таблица «функция → список jsr» по asm.
86. **`CodeGenPrepare::despeculateCountZeros`** (-O1+): `llvm.ctlz/cttz(x, i1
     false)` → `freeze` + `icmp eq x, 0` + ветвление + phi (`cttz(x, true)` в
     ветви), если `TLI.isCheapToSpeculateCttz/Ctlz(Ty)` = false. Для целей, где
     сравнение широкого типа не реализовано, а libcall корректен для нуля —
     возвращать true (так же это видит `BasicTTIImpl`).
87. **Создатели «широких» узлов:** `sdiv`+`srem` с общими операндами DAGCombiner
     объединяет в `SDIVREM` (действие Legal по умолчанию для ВСЕХ типов; для
     i16 нужен явный Custom/LibCall-путь, узел i32 просто не возникает — тип
     нелегален). `EXTRACT_ELEMENT` выбирает только половину: для i64 — каскад
     (иначе assert «Bad EXTRACT_ELEMENT!»). `TargetLowering::expandMUL_LOHI` с
     `OnlyLegalOrCustom` вернёт false, если у типа-половины нет Legal/Custom
     mulh → libcall `MUL_I32`; а `Expand` для `SMUL_LOHI` i16 assertит
     `isTypeLegal(i8)` — создатели таких узлов проверяют только
     `isOperationLegalOrCustom`, при Expand узлы не возникают.
88. **FileCheck: `CHECK-COUNT-N` ищет от предыдущего совпадения до следующего
     `CHECK-LABEL`** — порядок COUNT-ов в блоке важен (cttz64: три «add #20»
     до четвёртого вызова — `COUNT-4 jsr` и затем `COUNT-3 add` не найдёт);
     регулярные выражения — только внутри `{{ }}` (`R[0-7]` — литерал);
     -O0/-O2 и legacy/new-PM различаются layout'ом (`blt`/`bge`) и регистрами
     — CHECK и OPT задавать по факту обоих прогонов. `COUNT-1: jsr PC, __X`
     ловит лишние вызовы (урок 85).
89. **asm-вычитка обязательна для формул:** rc=0 и верификатор не видят
     неверной арифметики — ошибка cttz i32 («+32» вместо «+16» при нулевом
     младшем слове; для x = 0 случайно верно) найдена только чтением asm.
     Для каждой новой формулы — прогон с конкретными словами и ручная сверка,
     какая ветвь что прибавляет.
90. **Файлы цели не clang-format-чистые** (clang-format 20/23 с `.clang-format`
     LLVM даёт ~150–1200 правок на файл — ручные выравнивания E2): не
     применять целиком, новые фрагменты — в стиле окружающего кода. Проверка
     новых строк: `R:\etc\temp\opencode\e32-fmt-added.ps1` — каждая добавленная
     в diff строка должна пережить clang-format дословно (на E3.2: 83 строки,
     0 правок).
91. **Кастом-вставка (`EmitInstrWithCustomInserter`, FinalizeISel) работает в
     SSA-фазе** — PHIElimination и TwoAddressInstructionPass идут позже.
     Двухадресную форму в ней эмитить с РАЗНЫМИ vreg dst/tied-src (как выход
     ISel `%5 = ADD_rr %3, %4`), копию вставит TwoAddressInstructionPass.
     Связка «%t = COPY %y; %t = COM_r %t» даёт «Multiple virtual register defs
     in SSA form» (MachineVerifier). Совпадение tied-операндов верификатор
     проверяет только после TwoAddressInstructionPass (`TiedOpsRewritten`:
     «Two-address instruction operands must be identical»; сообщения «tied
     operands are not identical» в LLVM 23 нет). Инвариант §3.7 п.2 исправлен.
92. **Новая CodeGen-форма → сверить MIOperandInfo операндов канонической
     инструкции** (инвариант §3.7 п.7): у `XOR` (F3) ведущий операнд —
     `PDP11RegOp` = ОДИН MCOperand-регистр, затем GenOp (тройка). Добавление
     `XOR_rr` в общий список «GenOp, GenOp» дало assert `isReg()` в MCInst.h
     (первый операнд — imm режима). Канонический `XOR` получил
     `PDP11MCRel<"XOR", 1>`.
93. **`InstrEmitter::AddOperand` берёт у константы `getSExtValue()`**: i16-константа
     0177400 из XForm стала бы imm −256 («bic #-400»). Для беззнаковых масок
     XForm возвращает `getTargetConstant(..., MVT::i32)` (канон ARM
     `t2_so_imm_not_XFORM`): «bic #177400», «bic #177776», «bic #100000» — как
     в ТЗ. Для `mov`/`xor` с отрицательной i16-константой из IR остаётся
     знаковая печать («mov #-100000» у fneg) — это общее правило печати i16.
94. **PatFrag «single use» обязан нести предикат.** `and_su` был объявлен без
     `[{ return N->hasOneUse(); }]` — BIT-паттерн матчил и многоразовое `and`
     (флаги ставил `bit`, значение считалось заново `com; bic`). Механика
     SelectionDAG: лист «класс регистра» в паттерне матчит ЛЮБОЙ узел этого
     типа, в т.ч. ещё не выбранный (`cmp (add x,y), 0` → `tst` с vreg узла
     `add`, созданным при эмите cmp; узел выбирается позже, планировщик
     ставит его перед cmp) — «материализация» операнда cmp получается сама.
95. **Инструмент чтения файлов агента может отдавать УСТАРЕВШЕЕ содержимое**
     (PDP11ISelLowering.cpp в начале сессии E3.2 показал прежнюю раскладку
     строк): точный текст для патчей — с диска (`[IO.File]::ReadAllLines`,
     патчер `e26-patch.ps1` читает диск); якоря в спеках — ASCII-строки, без
     «подсчёта пробелов от руки» (лишний пробел в якоре — MISMATCH;
     продолжения в TD — 21 пробел под `PatFrag<(`); `; PREFIX: текст` в
     комментарии теста — это директива FileCheck (в блоке MIR-проверок
     писать «В MIR …», а не «MIR: …»).
96. **Сверка чисел — только инструментом.** 16776960 — это 0x00FFFF00, а не
     0x00FF00FF (16711935): «искажённые маски» легализатора оказались ошибкой
     перевода; подозрение на общую ошибку LLVM (x86-64 i128, MSP430 i32) стоило
     ~1,5 часа — инструментирование `ExpandIntRes_Constant` (с возвратом через
     `git checkout`) показало верные значения. Там же: Windows PowerShell 5.1
     `'{0:x}' -f [bigint]` печатает НЕВЕРНЫЙ hex для значений длиннее 64 бит
     (парсинг верный) — большие числа сверять в Python
     (`E:\etc\miniconda3\envs\llvm-pdp11\python.exe`). Правило: прежде чем
     искать баг в upstream — пересчитать ожидание вторым инструментом и
     проверить на второй цели/сборке.
97. **`update_llc_test_checks.py` + PDP11:** достаточно `ASM_FUNCTION_PDP11_RE`
     (`^_?(?P<func>[^:\n]+):[ \t]*;+[ \t]*@"?(?P=func)"?\n(?P<body>.*?)\n\.Lfunc_end[0-9]+:\n`),
     `scrub_asm_pdp11` и записи в `get_run_handler`. На Windows: файлы с
     кириллицей — только с `PYTHONUTF8=1` (`common.py` открывает в кодировке
     локали, cp1251); набор `llvm\test\tools\UpdateTestChecks` на хосте
     целиком Unsupported (`lit.local.cfg` ищет `llc` без `.exe`) — проверять
     прямым запуском: копия без MIR-строк → инструмент → RUN-строки
     сгенерированного файла (`e32-utc-cross2.ps1`; на E3.2: 27 функций,
     448 CHECK-строк, 4/4 RUN). Инструмент сохраняет чужие CHECK-строки с
     регулярными выражениями — для полной генерации подавать IR без них.
98. **Отдельный `Pat` для двухадресной инструкции перечисляет только `ins`-
     операнды** (канон ARM `t2BICri`): `(BIC_ir GR16Alloc:$src1, inv16imm:$src2)`;
     XForm (`SDNodeXForm` + `PatLeaf` с ним) пишут и в левой, и в правой части.
     `SDNodeXForm<imm, …>` возвращает SDValue (`CurDAG->getTargetConstant`).
99. **FileCheck: `-stop-after=finalize-isel` работает в обоих пайплайнах llc
     на IR-входе** (вывод MIR одинаков) — критерии вида «в MIR ровно X; Y»
     проверяются в самом тесте (RUN-строки с префиксом MIR; vreg — регулярными
     выражениями). Для чередующихся пар («com; bic» между пересылками) —
     `CHECK-DAG-COUNT-N` (COUNT-N ищет от предыдущего совпадения, п.88).
     Критерий «0 предупреждений» — для обоих компиляторов: TU,
     перекомпилированный из-за перегенерированных `.inc`, показывает старые
     предупреждения (clang `-Wunused-private-field`: неиспользуемое поле
     `Ctx` в PDP11MCCodeEmitter с E1 — устранено в E3.2).

100. **Контракт `ReplaceNodeResults` — по одному значению на результат узла**
     (`DAGTypeLegalizer::CustomLowerNode`: `Results.size() ==
     N->getNumValues()`, каждое `Results[i]` заменяет `SDValue(N, i)`); тип
     значения может быть нелегальным. Вернуть «слова» напрямую (по push_back на
     слово) нельзя — assert «Custom lowering returned the wrong number of
     results!». Целевой узел с 2/4 результатами i16 упаковывается в
     `BUILD_PAIR` (i64 — `BUILD_PAIR(BUILD_PAIR(w0,w1), BUILD_PAIR(w2,w3))`),
     `ExpandRes_BUILD_PAIR` расщепляет его в те же слова. Канон: ARM
     `ExpandREAD_REGISTER`, AArch64 (i128).
101. **`MachineInstr::isDead` не удаляет команды с def зарезервированного
     регистра** («Don't delete … any reserved register defs») — на PDP-11 любая
     команда с `Defs = [PSW]` для DeadMachineInstructionElim никогда не мертва,
     даже с флагом dead. Для многорезультатных форм (ADD32) слова с мёртвым
     результатом надо пропускать при раскрытии: `MRI.use_nodbg_empty` на
     def-операндах псевдо в кастом-вставке (FinalizeISel — все пользователи уже
     есть; ISel подставляет под мёртвые слова IMPLICIT_DEF). Побочное следствие
     того же правила: «мёртвые» загрузки на -O0 не удаляются (lo_only в i32.ll:
     две лишних «mov X(SP), R0»).
102. **DAGCombiner канонизирует «x − c» в «add x, −c»** (и на -O0): формы
     SUB…I (immediate) недостижимы — при проектировании форм вычитания с
     константой это учитывать; SUB32/SUB64 общие (константа — регистром).
103. **Вывод asm восьмеричный, MIR — десятичный.** «mov 14(SP), R2» в asm =
     смещение 12 в MIR; сверяя смещения аргументов, не смешивать (ложная
     тревога «выход за пределы аргументов» стоила ~20 минут).
104. **PowerShell: имена переменных НЕчувствительны к регистру** — `$l` и `$L`,
     `$out` и `$Out` (параметр), `$exe` и `$Exe` — одна переменная: цикл
     `$l = $L[$i]` затирает массив, присвоение `$exe = …` портит параметр.
     Три раза за шаг. Правило: имена, не отличающиеся только регистром;
     инлайн-команды с `\(`, `| $_ …` в скобках, here-строками ненадёжны — всё в
     файлы скриптов (п.71); `Try` — ключевое слово (нельзя именем функции);
     `-print-after=X` молча не работает — только `-print-after-all`.
105. **FileCheck в MIR-блоках:** (а) захват `[[X:%[0-9]+]]` включает `%`
     (`%0:gr16alloc`) — пишется БЕЗ ведущего `%`, иначе регэксп требует
     «%%»; использования `[[X]]` — тоже без `%`; `%{{[0-9]+}}` — без захвата;
     (б) `CHECK-LABEL` одной и той же строки не может сработать дважды:
     «граница» блока и «начало» следующего блока с тем же именем — оставить
     одну; (в) `CHECK-NOT` без следующего MATCH-паттерна тянется до конца
     файла — каждый NOT-блок закрывать LABEL'ом; (г) опечатка `]]` вместо
     `}}` — «found start of regex string with no end».
106. **Форматирование только добавленных строк:** `clang-format-diff.py -p1
     [-i]` (по `git diff -U0`) или `e33-fmt.py --check` (clang-format с
     `-lines=<добавленные диапазоны>`, сверка через difflib — сдвиг индексов
     от чужих строк не мешает; на E3.3: 220 строк, 0 правок). Проверка целым
     файлом (`e32-fmt-added.ps1`) даёт ложные тревоги: перелив СТАРЫХ строк
     абзаца вместе с новыми (заголовки комментариев не «жадно» свёрнуты;
     строка 1 `PDP11ISelLowering.h` — 81 колонка, с E2). clang-format здесь
     считает колонки по кодовым точкам (кириллица — 1). После
     `clang-format-diff -i` файл получает СМЕШАННЫЕ концы строк (фрагменты
     с LF в CRLF-файле) — нормализовать (`e33-eol.ps1 -Path <файл> -Eol
     crlf|lf`), проверять `git ls-files --eol`.
107. **ДЕФЕКТ E2.5 (найден на E3.3): phi-копия между сравнением и ветвью.**
     `llvm::findPHICopyInsertPoint` (PHIEliminationUtils.cpp) возвращает
     `MBB->getFirstTerminator()` — копия встаёт перед первым терминатором
     предка; CMP у нас не терминатор, Bcc — да → `CMP; COPY…; Bcc`; после RA
     COPY = MOV_rr/MOV_rm (N/Z!), RegAllocFast сворачивает в спилл-стор. На
     -O1/-O2 `TailDuplicator::duplicateSimpleBB` убирает пустой copyT (в нём
     только BR) и переправляет Bcc в merge — «свежие блоки» E2.5 не
     защищают. DIAG: `report_fatal_error` не вариант (код молча неверный);
     детектор — `e33-scan-hazard.ps1` (флаговая команда между tst/cmp/bit и
     Bcc в asm; все позитивные тесты × -O0/-O1/-O2 × оба пайплайна): в наборе
     единственное срабатывание — `call.ll: farloop` -O0 (закреплён
     CHECK-строками с E2.6: `cmp R1, R2; mov R1, 10(SP); mov R0, 12(SP);
     bge`). Воспроизводители: `e33-phi.ll` (O0: phi_edge/phi_fall/loop_phi),
     `e33-sel.ll` (O2: sel_press), сборка пользователя E3.2 — то же.
     ЧАСТИЧНЫЕ меры не годятся: явные копии в copyT/copyF (канон MSP430
     Select16) чинят только select; «утопить CMP к ветви» post-RA ломается
     на `tst R2; mov R0, R2; bcc` (копия портит операнд сравнения). Проект —
     §3.10 (CMP+Bcc одним псевдо до post-RA, либо isTerminator на форме
     сравнения для ветвей + analyzeBranch по Cond с операндами сравнения).
108. **Флаговые цепочки и планировщик:** пару «def PSW → use PSW» нельзя
     разорвать флаговой командой: у более поздней (по программе) команды X с
     def PSW есть anti-зависимость от use в Bcc/ADC (X не поднимется выше
     use), у более ранней — output-зависимость с CMP/ADD (не опустится ниже).
     Поэтому в цепочках ADD/ADC достаточно `Uses = [PSW]` у читающих форм, а
     PHIElim/RA-копии между командами цепочки безопасны для C (MOV ставит
     только N/Z). Опасны только копии МЕЖДУ сравнением и его ветвью (п.107).
109. **`update_llc_test_checks.py` на тесте с OBJ-префиксом:** копия для
     инструмента должна терять и RUN-строку «llvm-objdump … FileCheck
     --check-prefix=OBJ» (иначе инструмент падает, rc=1, CHECK-строк 0 —
     «PASS» фиктивный: FileCheck без проверок). `e33-utc-check.ps1`: сверка
     мультимножества CHECK/OPT-строк теста с регенерированными + прогон
     регенерированных RUN-строк (на E3.3: 490/846/388 — равны).
110. **TableGen/патчер:** незакрытый `>` у шаблонных аргументов (`F2<…, "adc
     $dst",` + перенос строки) — «expected comma before next argument» на
     следующем аргументе; в regex-патчере пустая замена в режиме R теперь
     удаляет строки (прежде оставляла пустую строку — «SUB…I» остались бы
     дырами в `let`); якоря в спеках — короткие ASCII-подстроки (`E3\.2: 1138`),
     а не «слово в слово» с кириллицей; `\K` в .NET-регэкспах нет.

---

## 6. Управление сессии

- **Справочник скриптов** (`R:\etc\temp\opencode\` — сохранять; страховочные
  копии — `C:\Users\psk\AppData\Local\Temp\opencode\e31-backup-20261216\`
  (E3.1), `…\e32-backup-20261216\` (E3.2) и `…\e33-backup-20261217\` (E3.3);
  репро-файлы шагов `e26-*`, `e27-*`, `e31-*`, `e32-*`, `e33-*` — временные,
  `F:\etc\temp\opencode` — архив после аварии, только чтение):
  - `fbuild.cmd <цели>` — сборка контроля (vcvars64 + cmake); `cfg-check.cmd` —
    переконфигурация; `pdp11-cmake-check\bin\llvm-lit.cmd` — lit.
  - `e27-llc.ps1` (Show-Asm/Show-Err — llc на IR-тексте, функция dot-source),
    `e27-lit.ps1 -Test <файл>` (одиночный lit с контекстом).
  - `e26-patch.ps1 -Spec <файл>` — UTF-8-патчер: «@@@ путь / old / === / new»
    (правки с кириллицей, когда edit-инструмент спотыкается).
  - `e27-user-replay.ps1 -Bin <bin> -Tag <имя>` — стенд повтора: фаза 1 — все
    RUN-строки `CodeGen/PDP11` бинарниками проверяемой сборки (FileCheck/not/
    split-file/diff — инфраструктура контроля); фаза 2 — байт-в-байт с контролем
    (-O0/-O2 × оба пайплайна, asm и объект через llvm-mc); rc = 1 при расхождениях.
    `e27-user-replay-dir.ps1 -Bin <bin> -Dir <каталог|файл> -Tag <имя>` — любой
    lit-каталог. Стенд сканирует RUN-строки динамически — новые тесты подхватывает.
  - `headings.ps1 -Path <md>` — нумерованные заголовки md-файла (консоль портит
    кириллицу — этот скрипт для ориентации, текст читать инструментом).
  - `e31-sweep.ps1 [-Dir <dir>] [-Skip a.ll,b.ll]` — все позитивные тесты
    каталога × {-O0,-O1,-O2} × {legacy,new-PM} с верификатором + «двойная
    проверка синтаксиса» на -O2 (asm → llvm-mc → объект; дизассемблер против
    прямого объекта). `e31-user-build.cmd` — сборка пользователя с полным
    набором целей и инструментов после правки общего кода (632 шага на E3.1).
  - E3.2: `e32-user-build.cmd` — сборка пользователя для шага «только код
    цели» (библиотеки PDP11 + llc + инструменты стенда; ~34 шага);
    `e32-reg9.ps1 -Tag <лог> [-Base <эталон>]` — 9 путей с
    `--show-unsupported` и сверкой списка Unsupported с эталоном;
    `e32-show.ps1 -Opt O0|O2 [-NewPm] [-Only <функция>]` — asm теста без
    директив (для вычитки CHECK); `e32-dagdump.ps1` — секции DAG
    (`-debug-only=isel`) в файл; `e32-utc-cross2.ps1` — автогенерация CHECK
    инструментом и прогон (нужен `PYTHONUTF8=1`); `e32-fmt-added.ps1` —
    clang-format-стабильность добавленных строк; разведки `e32-probe*.ps1`.
  - E3.3: `e33-patch2.ps1 -Spec` — regex-патчер (ASCII-якоря, режимы A/B/R,
    пустая замена = удаление; кириллица — только в UTF-8-спеках);
    `e33-gen.ps1 -Draft -Out` — автогенерация CHECK/OPT инструментом и прогон;
    `e33-assemble.ps1 -Draft -Gen -Mir [-Obj] -Out` — сборка теста из
    черновика, автогенерации и MIR/OBJ-сниппетов (`@@@ функция`);
    `e33-mktests.ps1` — собрать и прогнать i32/i64/i64-carry; `e33-lit1.ps1
    -Test`, `e33-summary.ps1 -Log`, `e33-regcmp.ps1 -Base -Now` (списки
    Unsupported); `e33-mir1.ps1 -Test -Fns -Opt [-NewPm]` — MIR после ISel
    выбранных функций; `e33-mir.ps1`/`e33-dumps.ps1`/`e33-fn.ps1`/`e33-raw.ps1`
    — дампы после каждого прохода (-print-after-all) и разбор по функциям;
    `e33-fc.ps1 -Test` — диагностика FileCheck одной RUN-строки;
    `e33-scan-hazard.ps1 [-Opts]` — скан «флаговая команда между сравнением и
    ветвью»; `e33-sim.py`/`e33-sim-naive.py`/`e33-carry-vec.py` — модель
    цепочек; `e33-fmt.py --check|--apply`, `e33-cfdiff.cmd`, `e33-eol.ps1`;
    `e33-utc-check.ps1 -Test`; `runps.cmd`, `e33-lit.cmd` — вывод без шума;
    `e33-fndiff.ps1` — сравнение asm по функциям; воспроизводители дефекта
    E2.5 — `e33-phi.ll`, `e33-sel.ll`, `e33-phi.ps1`.
  - Разведка E3.1 (2026-12-16; живут в `R:\etc\temp\opencode` и в страховочной
    копии §1): `e31-classify.ps1 [-Mode classify|cpp|verify -SetFile <f>]` —
    классификация `DefaultRuntimeLibcallImpls` в KEEP/opt-out по правилам E3.1
    (вход — `e31-default-table-a.txt`); `e31-default-table.ps1` — таблица
    «запись td / имя функции / RTLIB::Libcall» из контрольного
    `RuntimeLibcalls.inc` (Lanai = Default); `e31-decode-bitset.ps1 -Arch <arch>
    [-Names]` — декодирование `SystemAvailableImpls` target-блока .inc (проверка
    td-правки: `-Arch pdp11` после генерации); `e31-gen.ps1 -Spec <спек>
    -OutDir <каталог>` — на секцию `;;; имя` спека один .ll; `e31-run.ps1 -Dir
    <каталог> [-Opt O2] [-NewPm] [-Asm] [-Only <часть имени>]` — прогон llc
    контроля по каталогу (rc + свёрнутая ошибка / тело asm).
- **Проверка пользовательской сборки** (Debug + assertions, clang64, общие
  библиотеки): `llc -version` → pdp11; повтор RUN-строк её бинарниками стендом выше;
  байт-в-байт с контролем обещать только для -O0: на E2.7 совпали 74 из 76 asm/объектов,
   на E3.1 — 78 из 80 (RUN-строки — 224/224), на E3.2 — 82 из 84 (RUN-строки —
   229/229), на E3.3 — 94 из 96 (RUN-строки — 260/260, 29 тестов):
   расхождение лишь в call.ll на -O2
  (farloop: цепочка независимых «add» — тот же набор строк), общий
  планировщик даёт разный порядок в Debug/clang64 и Release/MSVC; внутри каждой сборки
  детерминировано, оба порядка корректны. Ни один assert пользовательской сборки в
  прогонах E2 не сработал.
- **Отладка:** пользовательская Debug-сборка + CLion LLDB: `lldb --batch -s <cmds>
  -- llc …`, `frame select N`, `frame variable` (`expression` падает по DEP);
  временная инструментация общего кода — только с возвратом через `git checkout`.
- **Git.** Коммиты: E0 — 8ecca1f9b8bd, 7ff18d995ca6, ab4937f9a2f1, 558038307c35,
  c2e910206868; E1 — 27b1479eca6e; E2.1–E2.7 — §4.6; E3 — планирование
  3fe6ad857b4a; E3.1 — 47bbdb45fbf2; E3.2 — a32153213dd8. Рабочее дерево после
  E3.3 (2026-12-17, ждёт коммита «PDP11 E3.3»):
  `llvm/lib/Target/PDP11/{PDP11InstrCodeGen.td, PDP11InstrInfo.td,
  PDP11ISelLowering.h, PDP11ISelLowering.cpp, PDP11InstrInfo.cpp,
  PDP11MCInstLower.cpp, README.md}`;
  `llvm/test/CodeGen/PDP11/{i32.ll, i64.ll, i64-carry.ll}` (новые),
  `{i32-diag.ll, unsupported.ll}`; `PDP11-STATE.md`; `PDP11.md` (§20). Общего
  кода LLVM на E3.3 не тронуто.
- **Общий код LLVM, затронутый на E2 и E3 (учитывать при обновлении baseline
  и как кандидатов в upstream):**
  - `llvm/lib/CodeGen/UnreachableBlockElim.cpp` — исправление общего бага
    (RenumberBlocks без инвалидации SlotIndexes; воспроизводится на MSP430) —
    **кандидат в upstream №1**;
  - `llvm/include/llvm/IR/RuntimeLibcalls.td` — запись `PDP11SystemLibrary` (сама
    таблица — часть таргета; попутно выявлено: реализация libcall'а без имени даёт
    nullptr, а не Unsupported — **кандидат в upstream №2**, защита целиком в LowerCall;
  E3.1: полный состав `PDP11SystemLibrary` — 196 имён, §3.8);
  - `llvm/include/llvm/MC/MCAsmInfo.h`, `llvm/lib/MC/MCAsmInfo.cpp`,
    `llvm/lib/MC/MCExpr.cpp`, `llvm/lib/MC/MCAsmStreamer.cpp` — новый хук
    `MCAsmInfo::printInt` (радикс текстового asm — свойство диалекта; дефолт
    десятичный, прочие таргеты не изменились) — **кандидат в upstream №3**;
  - `llvm/utils/UpdateTestChecks/asm.py` +
    `llvm/test/tools/UpdateTestChecks/update_llc_test_checks/pdp11-*` (E3.2:
    поддержка цели в `update_llc_test_checks.py`, +19 строк) — **кандидат в
    upstream №4** (вместе с целью).
- **Документы:** этот файл (статус/план/уроки), `llvm/lib/Target/PDP11/README.md`
  (краткое состояние и указатели), `PDP11.md` §20 (журнал: строки E1.4–E1.7, E2.1–E2.7,
  E3.1–E3.3; далее — по строке на шаг).
