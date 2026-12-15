# PDP11-STATE.md — рабочий статус бэкенда PDP-11 (контрольная точка)

> Этот файл — **операционный статус** для продолжения работы после сжатия контекста
> или в новом чате. ТЗ и проектные решения — в `PDP11.md` (единый источник истины,
> журнал решений §20). Исходная постановка — `PDPTASK.md`.
>
> Контрольная точка обновлена: **2026-12-15 — ЭТАП E2 ЗАВЕРШЁН
> (финализация E2.7; шаги E2.1–E2.7 — §3.5–§3.11). CodeGen минимальный
> (ТЗ §2: i16, вызовы, кадр, загрузка/запись, ветвления) работает в ОБЕИХ
> пайплайнах llc (legacy и -enable-new-pm) на -O0…-O2; критерий этапа —
> `test/CodeGen/PDP11/*.ll` (24 теста, все с MachineVerifier). E2.7 —
> досмотр покрытия §17 (+10 тестов: i32-diag, libcalls-mem, eh-diag,
> switch, cc-csr-by-ret, cpu-flags, frame-large, unsupported,
> promote-i8-i1, pointers) и четыре найденных им дефекта: (1) libcall'ы
> функций памяти (memcpy/memset/memmove больше 16 байт) ПАДАЛИ — план
> считал, что «на E2 libcalls нет»; записана PDP11SystemLibrary
> (llvm/include/llvm/IR/RuntimeLibcalls.td — общий код; ТЗ §11); (2) новый
> пайплайн llc на -O1/-O2 ПАДАЛ по assert'у LiveIntervals на любой
> функции, где ISel создал блоки «не по порядку» (switch, ромб select) —
> ОБЩИЙ баг LLVM: UnreachableBlockElim перенумеровывает блоки, но сообщает
> «не изменено» → устаревший SlotIndexes (тот же краш у MSP430);
> исправлен (llvm/lib/CodeGen/UnreachableBlockElim.cpp); (3) стековый
> i8/i1-аргумент читался БАЙТОМ («Cannot select: load (s8)») — DAGCombiner
> сужал «trunc (load i16)» до легализации; запрещено хуком
> shouldReduceLoadWidth; (4) FP-кадр больше 32К печатал смещение вне
> диапазона доп. слова («-102324(R5)» — наш ассемблер отвергал) —
> eliminateFrameIndex приводит отрицательные смещения к диапазону по
> модулю 2^16 (положительные сверх 65535 — fatal: не адрес).
> Плюс честные диагностики: invoke/landingpad (исключения вне объёма,
> §14.2) и libcall без реализации. Регрессия — расширенный прогон 6789
> тестов — 0 провалов (6715 PASS + 58 Unsupported + 16 XFAIL; стандартные
> 9 путей — 1136: 1080 PASS + 55 Unsupported + 1 XFAIL, +10 тестов к E2.6);
> логи pdp11-e27-regression{,-9}.log, подробности — §3.11.** Итог — §3.11,
> перечень knowingly-несделанного с этапами-владельцами — §4 (в записи
> E2.7 плана), решения — журнал PDP11.md §20 (запись E2.7).
> **Дальше — этап E3 (типы i1/i8/i32/i64, сдвиги, умножение/деление,
> многословные сравнения; PDP11.md §2, §7.4, §8, §11); план шагов E3 — по
> запросу пользователя. Работать по одному шагу за сессию, с фиксацией и
> остановкой; в новых тестах — ОБА пайплайна llc и уровень -O2.**

---

## 1. Среда сборки и проверки (точные команды)

**Рабочее дерево:** `D:\dev\llvm\llvm-aipdp-11` (LLVM 23.1.7, монорепо, git).

**Основная сборка (пользователя, CLion):** `D:\dev\llvm\llvm-aipdp11-debug`
- тулчейн: msys2 clang64 (`E:\etc\msys2\clang64\bin\c++.exe`), `BUILD_SHARED_LIBS=ON`
- тесты ВЫКЛЮЧЕНЫ (`LLVM_INCLUDE_TESTS=OFF`, `LLVM_BUILD_TESTS=OFF`)
- цели: `AVR;Sparc;XCore;X86;Mips;SystemZ` + экспериментальная `PDP11`
- проекты: `llvm;clang;lld`
- python: `E:\etc\miniconda3\envs\llvm-pdp11\python.exe`
- с E2.1 в дереве есть `LLVMPDP11CodeGen` (CMake сам перегенерирует при
  следующей сборке; зонтичная LLVMPDP11 удалена — целевые списки
  пользовательской сборки не затронуты; llc/llvm-mc/llvm-objdump
  пользовательской сборки проверены на E2.7 — повтор RUN-строк её
  бинарниками 213/213, побайтное сравнение с контролем — §6)

Сборка целей (обязательно с PATH, иначе DLL-ошибки `0xC0000135`):
```powershell
$env:PATH = "E:\etc\msys2\clang64\bin;D:\dev\llvm\llvm-aipdp11-debug\bin;$env:PATH"
& "C:\Users\psk\AppData\Local\Programs\CLion\plugins\cmake\bin\cmake\win\x64\bin\cmake.exe" `
  --build D:\dev\llvm\llvm-aipdp11-debug --target LLVMPDP11CodeGen LLVMPDP11Desc LLVMPDP11AsmParser LLVMPDP11Disassembler llvm-mc llvm-objdump llc -j 26
```
**Запуск инструментов — ТОЛЬКО полными путями** из `D:\dev\llvm\llvm-aipdp11-debug\bin`
(в PATH msys2 есть СВОИ llvm-mc/llvm-readobj — задавят наши!).

**Контрольная сборка для lit/юнит-тестов:** `F:\etc\temp\opencode\pdp11-cmake-check`
- MSVC+Ninja, тесты ВКЛ, python = miniconda env `llvm-pdp11` (CLion-lldb-питон НЕ годится для lit)
- скрипты: `F:\etc\temp\opencode\fbuild.cmd [цели...]` (vcvars64 + cmake), `cfg-check.cmd`
- прогон тестов: `F:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <пути к .test/.ll>`
- с E2.1 в bin также: `llc`, `opt`, `llvm-dis` (добавлены для CodeGen-тестов
  и полного зелёного прогона MC/X86)

**ГРАБЛИ:**
1. После правки `PDP11BaseInfo.h` ninja НЕ пересобирает зависимые TU (кривые depfiles
   после моих sed-правок) — принудительно обновляй mtime всех .cpp, включающих заголовок:
   `(Get-Item <файл>).LastWriteTime = Get-Date`.
2. В PowerShell `-replace` с `` `n `` внутри ОДИНАРНЫХ кавычек вставляет литерал «`n» —
   использовать только edit-tool или двойные кавычки.
3. Русские комментарии в исходниках при просмотре через некоторые утилиты отображаются
   кракозябрами (кодировка UTF-8 без BOM) — это норма, файлы валидны.
4. В PowerShell аргументы llc с `+` (напр. `-mattr=+eis`) брать в кавычки,
5. Частичная сборка пользователя (только цели llc/llvm-mc/llvm-objdump + PDP11)
   после правки общих заголовков оставляет прочие инструменты со СТАРЫМИ exe при
   пересобранных DLL: llvm-dwarfdump падал 0xC0000139 (ENTRYPOINT_NOT_FOUND).
   После изменения общего кода достраивать и инструменты: `llvm-readobj
   llvm-readelf llvm-nm llvm-size llvm-objcopy llvm-strip llvm-ar
   llvm-dwarfdump llvm-symbolizer obj2yaml yaml2obj opt FileCheck not count
   split-file` (E2.7 — §6).
   иначе парсер командной строки PS рвёт строку.

---

## 2. E0 — ЗАВЕРШЁН (все критерии выполнены)

- `llc -version` → `pdp11 - PDP-11 [experimental]`; юнит-тесты Triple 29/29;
  10 lit-тестов инструментов (readobj×2, objdump, nm, size, objcopy+strip, ar,
  dwarfdump, symbolizer, obj2yaml) — все PASS в контрольной сборке.
- Временные механизмы E0 (зонтичная библиотека `LLVMPDP11`, якорь
  `PDP11.cpp`, `include_directories(BEFORE…)`) — **УДАЛЕНЫ на E2.1**
  (см. §3.5); вместо зонта — полноценная `LLVMPDP11CodeGen`.
- **Итоговое состояние после E2 (до E2.7 здесь было «переходное после
  E2.3»):** llc работает на функциях в рамках этапа — арифметика i16
  (add/sub/or; and/xor — E3), load/store i16 (локалы, глобалы, указатели),
  ветвления и сравнения, switch без таблицы переходов, вызовы/возвраты по
  ABI §7.2, кадр (FP при frame-pointer=all/frameaddress/VLA), libcall'ы
  функций памяти; оба пайплайна llc (legacy и -enable-new-pm), -O0…-O2.
  Границы этапа — ВСЕ честные диагностики (не крэши): целевые fatal для
  i32/i64-арифметики и сравнений («до E3»), musttail, va_start,
  invoke/landingpad, libcall без реализации, кадр > 64К, соглашения кроме
  ccc/fastcc; «LLVM ERROR: Cannot select» для and/xor/mul/shl/div, байтовых
  операций, таблицы переходов, indirectbr, атомик, gep с переменным
  индексом (исполняемый перечень — unsupported.ll).

---

## 3. ИТОГ ЭТАПА E1 — MC-СЛОЙ ГОТОВ (E1.1–E1.7, 2026-12-14)

### 3.1 Созданные файлы (всё в `llvm/lib/Target/PDP11/`)

TD (полный канонический набор, PDP11.md §6.1 — «одна MC-инструкция на мнемонику»):
- `PDP11.td` — features: mul/eis(implies mul)/fis/mxps/vm1/octal-asm; CPU:
  generic/vm1a/vm1g/lsi11; предикаты `HasMUL/HasEIS/HasFIS/HasMXPS/HasVM1` c
  `AssemblerPredicate`; `RemapAllTargetPseudoPointerOperands<GR16>` (обязателен в LLVM 23).
- `PDP11RegisterInfo.td` — R0..R7 (SP/PC алиасы), PSW (Dwarf 8), GR16 = `RegisterClass<"PDP11", [i16], 16, …>`.
- `PDP11InstrFormats.td` — операнды GenOp: `PDP11OpSrc`/`PDP11OpDst`
  (`MIOperandInfo=(ops u3imm,GR16,i16imm)`, PrintMethod/EncoderMethod/DecoderMethod),
  `PDP11BrTarget`, `PDP11SOBTarget`, `PDP11RegOp` (RegisterOperand), u3/u4/u6/u8imm;
  форматы F1/F2/F3/FBr/FSOB/FReg/FMARK/FEMT/FZ + псевдо `BRCC_FAR` (isPseudo, релаксация).
- `PDP11InstrInfo.td` — весь базовый набор 11/40; биты проверены сверкой с octal-таблицами
  (см. §5 уроки). MFPS/MTPS под `Predicates=[HasMXPS]`.
- `PDP11InstrEIS.td` (MUL под HasMUL; DIV/ASH/ASHC под HasEIS), `PDP11InstrFIS.td`,
  `PDP11InstrVM1.td` (START=10, STEP=14; TODO по остальным кодам 000010–000017 —
  сверка с журналом «Микропроцессорные средства и системы» 1984 №4, решение в §20).

MCTargetDesc/: `PDP11BaseInfo.h` (enum AM, Format 0–14, GenOpLayout, encodeMode,
getRegIndex/getInstSizeInBytes/getFormat — реализация в PDP11MCTargetDesc.cpp,
SPRegIdx/PCRegIdx), `PDP11MCChecks.h` (предикат модель-зависимых форм §1.4 п.3 —
реализация в PDP11MCTargetDesc.cpp, E1.6), `PDP11FixupKinds.h`
(7 fixups), `PDP11MCAsmInfo.{h,cpp}` (наследник MCAsmInfoELF), `PDP11InstPrinter.{h,cpp}`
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
RegisterInfo/Subtarget — БЕЗ asm-matcher и dag-isel; для E2 добавятся
dag-isel/callingconv/sd-node-info, см. §4), MCTargetDesc (BinaryFormat, MC, Support),
AsmParser (CodeGenTypes, MC, MCParser, …), Disassembler (**обязателен компонент MCDisassembler**).

Тесты этапа: `llvm/test/MC/PDP11/` — 28 файлов; `llvm/test/MC/Disassembler/PDP11/` —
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

### 3.4 Тестовое покрытие этапа (33 файла, все PASS)

`llvm/test/MC/PDP11/` (28): octal, radix, octal-invalid, octal-disabled;
local-labels{,-invalid,-octal-off,-relax}; model-dependent-warn,
model-dependent-invalid; imm-range{,-invalid}; branch-target-invalid;
ins-two-operand, ins-one-operand, ins-control, ins-zero-operand,
ins-branches, addr-modes, ins-eis, ins-fis, ins-vm1, ins-mul,
feature-gate-invalid, relax-boundaries, relax-invalid, rel-const,
elf-relocs.
`llvm/test/MC/Disassembler/PDP11/` (4): pdp11 (весь базовый набор + все
формы), pdp11-branches (смещения/wraparound/релаксированный BRCC_FAR),
pdp11-features (FEAT/BARE-прогоны), pdp11-unknown (зарезервированные коды;
слова в «[]» — atomic block, урок §5 п.44).
`llvm/test/CodeGen/PDP11/` (1, E2.1): globals.ll — llc на модуле без
функций → elf32-pdp11 (заголовок, e_flags 0/0xF по -mattr, .data `2a 00`,
символ g) + asm-форма.
Регрессия E1 упразднена списком llc-падений: см. §3.5.

### 3.5 ИТОГ ШАГА E2.1 — КАРКАС CODEGEN (2026-12-14)

**Создано (всё в `llvm/lib/Target/PDP11/`):**
- `PDP11TargetMachine.{h,cpp}`: наследник CodeGenTargetMachineImpl;
  DataLayout — фиксированная строка ТЗ §7.1
  (`e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16`);
  Reloc::Static (PIC — E7), CodeModel::Small;
  TLOF = базовый TargetLoweringObjectFileELF; один субтаргет на TM;
  `LLVMInitializePDP11Target` — RegisterTargetMachine +
  initializePDP11AsmPrinterPass (канон MSP430: в TargetMachine.cpp,
  НЕ в TargetInfo — отступление от буквы плана в §4, зафиксировано §20);
  `PDP11PassConfig` (legacy-пайплайн llc): addInstSelector — заглушка
  false (селектор — E2.3), addPreEmitPass (BranchRelaxation) — E2.5;
  новый пайплайн (`-enable-new-pm`) — отложен до E2.3 (нужен класс
  ISel-прохода; сейчас внятная ошибка «buildCodeGenPipeline is not
  overridden»).
- `PDP11Subtarget.{h,cpp}`: флаги/features из TableGen
  (GET_SUBTARGETINFO_MACRO), CPU по умолчанию `generic`,
  ParseSubtargetFeatures; `getRegisterInfo()` → nullptr (машинный слой —
  E2.2; для модулей без функций достаточно); SelectionDAGInfo в
  unique_ptr, как у MSP430.
- `PDP11SelectionDAGInfo.{h,cpp}`: SelectionDAGGenTargetInfo на
  сгенерированной таблице (в таблице 1 узел — см. PDP11InstrCodeGen.td).
- `PDP11TargetTransformInfo.{h,cpp}`: PDP11TTIImpl — наследование
  готового BasicTTIImpl (целевые хуки — после E2.4, когда появятся
  Subtarget/TargetLowering-данные для CRTP-базы).
- `PDP11AsmPrinter.cpp` (+ AsmPrinter-регистрация
  LLVMInitializePDP11AsmPrinter), `PDP11MCInstLower.{h,cpp}`:
  минимальный перевод операндов по образцу MSP430 (перевод
  CodeGenToMC — E2.3); печать — готовый InstPrinter E1.
- `PDP11.h` (initializePDP11AsmPrinterPass), `PDP11InstrCodeGen.td`
  (подключён в PDP11.td; сейчас — первый ISD-узел `PDP11ISD::Wrapper`
  §7.4: пустую таблицу SDNodeDescs MSVC не компилирует, см. §5 п.47).
- CMake: `add_llvm_target(PDP11CodeGen …)` (LINK_COMPONENTS — по образцу
  MSP430); E0-времянки удалены (`PDP11.cpp`, зонтичная LLVMPDP11,
  include_directories — их работу делает add_llvm_target); tablegen
  +DAGISel/CallingConv/SDNodeInfo (AsmMatcher — по-прежнему НЕТ);
  `PDP11MCTargetDesc.h` += GET_INSTRINFO_MC_HELPER_DECLS (декларация
  PDP11_MC::verifyInstructionPredicates для AsmPrinter).
- E1-фикс попутно: `PDP11MCAsmInfo` — ExceptionsType None→**DwarfCFI**
  (assert initAsmInfo требует согласия с Triple::pdp11; формат .cfi_
  для E2.6, НЕ заявка на C++-исключения; DwarfEHPrepare без invoke —
  no-op; канон MSP430; см. §5 п.46).

**Проверено (контрольная сборка, полные пути):**
- `LLVMPDP11CodeGen` + `llc` собираются; `llc -version` → `pdp11 - PDP-11
  [experimental]`.
- `@g = global i16 42` (модуль без функций): `-filetype=obj` →
  readobj -h: elf32-pdp11, EM_PDP11 (0x41), e_flags 0 (generic);
  `-mattr=+eis,+fis,+mxps` → 0xF (EIS|FIS|MUL|MXPS именованными);
  objdump -s: `.data` = `2a 00`; symbols: g, Global, Object, Section
  .data, Size 2; `-o -` (asm): `.globl g / g: / .short 42`.
- Тест `CodeGen/PDP11/globals.ll` PASS (hdr/syms/dump/flags/asm).
- Регрессия 1112 тестов (CodeGen/PDP11 1 + MC/PDP11 28 +
  Disassembler/PDP11 4 + MC/AsmParser + MC/X86 + MC/MSP430 +
  Disassembler/MSP430 + llvm-ml + readobj/ELF): **0 провалов**
  (55 Unsupported и 1 XFAIL — таргет-независимые, прежние);
  **16 известных llc-падений E1 сняты** (для полного зелёного в bin
  добавлены opt/llvm-dis — единственный прочий провал был «opt not
  found», X86-тест без PDP11).
- Юнит-тесты Triple не гонялись повторно (TargetParser не менялся).

**Осознанно отложено (владельцы по плану §4):** ISel-проход и
CodeGen-инструкции/InstrMapping — E2.3; TargetLowering и
снятие крэша llc-на-функциях — E2.4; BranchRelaxation — E2.5;
вызов/кадр/CC — E2.6; формат чисел asm-вывода (round-trip «.short 42»
наш лексер читает восьмерично → 0x22≠0x2a; известная грабля плана) —
E2.6; новый CodeGen-пайплайн — E2.3.

### 3.6 ИТОГ ШАГА E2.2 — МАШИННЫЙ СЛОЙ (2026-12-14)

**TD (`PDP11RegisterInfo.td`):**
- `GR16Alloc` (R0,R1,R2,R3,R4,R5 — R5 последним, FP-кандидат §5.2),
  `GR16Ptr` (GR16Alloc+SP — базы режимов 1–7), `GR16Odd` (R1,R3,R5).
- Пары чёт+нечёт: `sub_hi` (биты 31..16, ЧЁТНЫЙ регистр)/`sub_lo`
  (биты 15..0, нечётный) + **`RegisterTuples`** → синтез `R0_R1`,
  `R2_R3`, `R4_R5` (имена — ровно §5.2); `GR32Pair` [i32] Size=32.
  **КЛЮЧЕВОЕ (префлайтом проверено):** синтезированные пары получают
  enum-значения ПОСЛЕ всех явных регистров (PSW=1, R0..R7=2..9,
  R0_R1/R2_R3/R4_R5=10..12) — континуум R0..R7 НЕ тронут, дизассемблер
  (`PDP11::R0+idx`) и `PDP11::getRegIndex` работают как раньше. Явные
  `RegisterWithSubRegs` рвали бы enum (LessRecordRegister сортирует
  «натурально» по ИМЕНИ: R0_R1 встал бы МЕЖДУ R0 и R1) — НЕ ИСПОЛЬЗОВАТЬ.
- CSR-наборы §7.2: `CSR_PDP11_Ret16` (R1..R5, void/i16), `Ret32`
  (R2..R5), `Ret64` (R4,R5), `Intr` (R0..R5, этап E5).

**C++ (новое):**
- `PDP11FrameLowering.{h,cpp}` — ОБОЛОЧКА (вынуждена сгенерированным
  контрактом, см. §5 п.52): StackGrowsDown/слот 2/**LocalAreaOffset
  -2** (адрес возврата JSR — схема MSP430; eliminateFrameIndex
  возвращает его слагаемым +2); `hasFPImpl` = DisableFramePointerElim
  ∨ VLA ∨ FrameAddressTaken; `hasReservedCallFrame` = !VLA (Фаза 1);
  emitPrologue/emitEpilogue: пустой кадр (без FP, CSI пуст,
  StackSize 0) проходит, иначе честный fatal «E2.6». Полный пролог —
  E2.6.
- `PDP11RegisterInfo.{h,cpp}`: ЕДИНСТВЕННЫЙ TU с GET_REGINFO_TARGET_DESC
  (vtable/маски/devirt-хелпер сгенерированного класса; требует полного
  PDP11FrameLowering — include до секции!). RA базового класса =
  `PDP11::R7` (PC). `getCalleeSavedRegs` — по РАЗМЕРУ результата
  (void/≤2→Ret16, ≤4→Ret32, иначе Ret64; f32/f64 по размеру; Intr —
  E5, TODO в коде). `getReservedRegs`: R6(SP)/R7(PC)/PSW всегда,
  R5+**R4_R5** (суперрегистр пары!) при FP. `eliminateFrameIndex` §7.3:
  BasePtr = R5/SP; ObjectOffset +2 (адрес возврата) + (FP? +2 слота
  R5 : StackSize) + SPAdj + imm; полная проверка — E2.6.
  `getFrameRegister` = R5/SP.
- `PDP11InstrInfo.{h,cpp}`: getInstSizeInBytes — псевдо-свитч MSP430
  + §6.2 (2 + 2×GenOp-доп.слова по формату TSFlags; CodeGen-only
  формы добавят свои правила на E2.3); ветви §12 — по каноническим
  опкодам BR/Bcc/SOB (isBranch-флаги на канонические defs НЕ ставлены
  до решения E2.3 «канонические vs CodeGen-only», фиксация — E2.5):
  Cond={imm опкод} (условие В ОПКОДЕ; reverseBranchCondition — пары
  BEQ/BNE, BGE/BLT, BGT/BLE, BHI/BLOS, BCC/BCS, BPL/BMI, BVC/BVS;
  SOB — Cond={SOB,reg}, необратим); цель: Bcc=операнд 0, SOB=операнд 1;
  JMP — «не разбираем» (косвенный); insertBranch: Cond.empty→BR,
  SOB→SOB(+копия reg-операнда с флагами), Bcc→опкод+MBB, FBB→+BR;
  removeBranch: хвост BR/Bcc/SOB. **copyPhysReg/
  storeRegToStackSlot/loadRegFromStackSlot — честные fatal** до
  MOV_rr (E2.3)/MOV_mr/rm (E2.4): канонические MC не имеют def-слотов
  (MachineVerifier «Explicit operand marked as def» — §5 п.51);
  до селекции пути недостижимы. ADJCALLSTACKDOWN/UP в базовый класс
  передадутся на E2.3 (сейчас дефолты ~0u).
- `PDP11Subtarget.{h,cpp}`: владеет InstrInfo (включая RegisterInfo)
  и FrameLowering ПО ЗНАЧЕНИЮ (MSP430-паттерн); getInstrInfo()/
  getFrameLowering()/getRegisterInfo() — реальные; covariant
  `const PDP11InstrInfo *getInstrInfo()`.

**Проверено (контрольная сборка, полные пути):**
- Префлайт PDP11CommonTableGen: enum/классы/сабреги/CSR-таблицы —
  layout ровно расчётный (см. выше).
- `LLVMPDP11CodeGen` + `llc` зелёные, 0 предупреждений MSVC в новых TU;
  `llc -version` → `pdp11`.
- Тест `CodeGen/PDP11/globals.ll` PASS (поведение E2.1 сохранено).
- Регрессия 1112 тестов — **0 провалов** (55 Unsupported + 1 XFAIL —
  прежние таргет-независимые).
- llc на модуле С функцией — прежний крэш ExpandIRInsts (тот же адрес
  кадра 0x25647a): машинный слой его не меняет, причина —
  TargetLowering (E2.4).

**Осознанно отложено (владельцы по плану §4):** реальный copyPhysReg —
E2.3 (MOV_rr); спилы — E2.4 (MOV_mr/rm); полный пролог/эпилог — E2.6;
isBranch-флаги/решение по ветвям — E2.3 (фиксация §20 — E2.5);
eliminateFrameIndex полноценно проверяется — E2.6.

### 3.7 ИТОГ ШАГА E2.3 — СЕЛЕКЦИЯ: ПЕРВЫЙ МАШИННЫЙ КОД (2026-12-14)

**TD (`PDP11InstrCodeGen.td` наполнен; `PDP11InstrFormats.td` +=
маркер `PDP11MCRel`; `PDP11InstrInfo.td` — маркеры на 30 канонических
def-ах):**
- ISD-узлы: `PDP11ISD::RET_GLUE` (MSP430-канон
  [SDNPHasChain,SDNPOptInGlue,SDNPVariadic]); Wrapper — с E2.1.
- **InstrMapping «CodeGenToMC»** (§6.1 п.3): маркер `PDP11MCRel<mc,
  canonical>` на обеих сторонах (MCName — строка отношения,
  IsCanonicalMC — колонка); генерирует `int32_t
  llvm::PDP11::CodeGenToMC(uint32_t)` (секция GET_INSTRMAP_INFO в
  PDP11GenInstrInfo.inc; бинарный поиск; −1 — вне отношения).
  39 строк: MOV_rr/ir→MOV; ADD/SUB/BIS/BIC(rr,ir); CMP/BIT(rr,ir);
  CLR/COM/INC/DEC/NEG/SWAB/TST(_r); PUSH_r/POP_r→MOV; RET→RTS;
  BR_cg→BR; Bcc_cg×14; ADJCALLSTACK — ВНЕ отношения (PEI удаляет).
- Формы (базовый класс `PDP11CG`: isCodeGenOnly=1,
  `field bits<16> Inst` — обязательное поле InstBits-таблицы
  CodeEmitterGen, значения 0 — формы не эмитятся напрямую;
  hasNoSchedulingInfo): двухоперандные с def (Constraints
  «$src1 = $dst», isCommutable ADD/BIS): ADD/SUB/BIS/BIC rr+ir
  (паттерны add/sub/or/andnot), MOV_rr (БЕЗ паттерна-копии — см.
  ниже «грабли»), MOV_ir (imm); тестовые CMP/BIT rr+ir (без
  паттернов — потребители BR_CC E2.5); однооперандные CLR/COM/INC/
  DEC/NEG/SWAB (_r, пишут $dst) + TST_r (только читает) — паттерны
  не нужны (фолды — E4); PUSH_r/POP_r (Defs/Uses=[R6]);
  RET (isReturn/isTerminator/isBarrier; паттерн `[(PDP11retglue)]`);
  ADJCALLSTACKDOWN/UP (Defs=[R6,PSW], Uses=[R6]);
  ветви `BR_cg` (паттерн `(br bb:$target)`) + `Bcc_cg`×14
  (Uses=[PSW], БЕЗ паттернов — селекция с BR_CC на E2.5);
  операнд-метка `cgbrtarget : Operand<OtherVT>`.
- Wrapper-паттерны MOV_ir(tglobaladdr/texternalsym/tblockaddress) —
  продюсер LowerGlobalAddress на E2.4.

**C++ (новое):**
- `PDP11ISelLowering.{h,cpp}` — МИНИМАЛЬНЫЙ TargetLowering
  (отступление: план — E2.4; причина — ExpandIRInstsPass:1454
  разыменовывает getTargetLowering() ДО ISel). addRegisterClass
  (i16→GR16Alloc), computeRegisterProperties, SP=R6,
  MinFunctionAlignment=2; действия легализации ПО УМОЛЧАНИЮ
  (i1/i8→Promote к i16; i32/i64→Expand — рамки §7.4 достигаются
  дефолтами; Custom-диагностики — E2.4);
  LowerFormalArguments: Ins пуст → вход готов; одиночный i16 (CC=C,
  не vararg/byval) → vreg + `MRI.addLiveIn(R0,VReg)` + CopyFromReg
  (канон MSP430 LowerCCCArguments: addLiveIn обязательна — иначе
  MachineVerifier «Using an undefined physical register», а
  CopyFromReg от vreg — «just use the input register directly»,
  InstrEmitter.cpp:91); прочее — fatal «E2.6 (PDP11CallingConv.td)».
  LowerReturn: void → RET_GLUE(цепочка); одиночный i16 →
  CopyToReg(R0)+RET_GLUE(glue+рег-вариадик → implicit use R0 на RET);
  прочее — fatal «E2.6». LowerCall — fatal «E2.6».
- `PDP11ISelDAGToDAG.cpp` — SelectionDAGISel (Select→SelectCode),
  legacy-обёртка (INITIALIZE_PASS + регистрация в
  LLVMInitializePDP11Target) и new-PM `PDP11ISelDAGToDAGPass`.
- `PDP11MCInstLower.cpp` — РЕАЛЬНЫЙ перевод: опкод по
  PDP11::CodeGenToMC (−1 → честный fatal «не CodeGen-форма»);
  GenOp-тройки: reg→(0,Rn,0), imm/символ→(27,PC,imm|expr) —
  non-PIC «#sym» по §7.4 (НЕ 67 — см. §20), ветви →
  MCSymbolRefExpr блока, RET→RTS(R7), PUSH→dst GenOp(40,R6),
  POP→src GenOp(20,R6); порядок src,dst аппаратный; CMP/BIT — MI
  уже src,dst; RMW $src1 (дубль $dst) не переносится.
- `PDP11InstrInfo.cpp`: copyPhysReg — MOV_rr по
  GR16AllocRegClass.contains (Kill/Renamable — RISCV-канон);
  getInstSizeInBytes += CodeGen-формы (слово/2 слова/0 — §6.2);
  ctor передаёт ADJCALLSTACKDOWN/UP в PDP11GenInstrInfo (PEI
  распознаёт через getCallFrameSetup/DestroyOpcode).
- Subtarget: член `PDP11TargetLowering TLInfo` по значению (канон
  MSP430Subtarget) + getTargetLowering().
- New-PM: `PDP11CodeGenPassBuilder.cpp` + `PDP11PassRegistry.def`
  («pdp11-isel») + registerPassBuilderCallbacks/buildCodeGenPipeline
  + `PDP11AsmPrinter.h` (Begin/Pass/End RequiredPassInfoMixin) —
  образец MSP430 дословно.

**Решения/отступления — ПОДРОБНО в PDP11.md §20 (запись E2.3).**
Ключевое: (1) минимальный ISelLowering раньше плана (E2.4);
(2) минимальные R0-пути аргументов/возврата без PDP11CallingConv.td
(E2.6) — иначе критерий «селект арифметики» недостижим (все входы —
константы); (3) машинные ветви — CodeGen-only опкоды (BR_cg/Bcc_cg),
analyzeBranch — оба пространства, Cond[0]=опкод своего пространства
(фиксация раньше запланированной E2.5 — потребовала селекция);
analyzeBranch по MSP430-канону isUnpredicatedTerminator (RET →
«не analyzable», иначе MachineVerifier «fall-through but ends with
barrier»); (4) **паттерн-копия MOV_rr УБРАН** — TableGen генерирует
для `(set $dst,$src)` всесъедающую RecordNode-ветку матчера БЕЗ
проверки opcode — она перехватила `or` ДО его BIS_rr-ветки
(`Morphed node: t5: i16 = MOV_rr t5` — замкнутый узел, «Use not
jointly dominated by defs»); MSP430 живёт без этого паттерна (их
MOV16rr в GenDAGISel.inc ОТСУТСТВУЕТ — генератор скипает); копии
идут штатно COPY→expandPostRAPseudo→copyPhysReg(MOV_rr);
(5) символы — режим 27 «#sym» по §7.4 (формулировка плана «67
PC-rel» в STATE §4 была неточна — PDP11.md источник истины);
(6) MachineVerifier допускает implicit use/def ЗАРЕЗЕРВИРОВАННЫХ
(«Reserved registers may be used even when 'dead'») — PSW/R6
на CodeGen-формах верификатору не мешают.

**Проверено (контрольная сборка, полные пути):**
- Префлайт PDP11CommonTableGen: CodeGenToMC-таблица (39 строк),
  паттерны в GenDAGISel.inc (ADD/SUB/BIS/BIC rr+ir, MOV_ir, RET,
  BR_cg), SDNode-enum RET_GLUE.
- LLVMPDP11CodeGen + llc зелёные, 0 предупреждений MSVC;
  `llc -version` → `pdp11`.
- `define void @f() { ret void }` → `rts PC` — ОБА пайплайна
  (legacy + -enable-new-pm).
- Арифметика: `addi: add #7, R0; rts PC`; `(sub x,3)` канонизируется
  в `add #-3, R0`; `orsi: bis #12, R0` (10₁₀=12₈ — восьмеричная
  печать §6.4); MIR-трейс `orself`: `ADD_ir %0,5 + BIS_rr %1,%0`
  (двухадресность, implicit-def dead $psw).
- Round-trip: llc -filetype=obj → objdump -d — байты сверены
  (`c0 65 07 00`=ADD #7,R0; `87 00`=RTS PC; `c0 65 fd ff`=ADD #-3;
  `c0 55 0a 00`=BIS #12).
- Тесты `CodeGen/PDP11/{ret,arith-i16}.ll` PASS (+globals.ll c
  -verify-machineinstrs); MachineVerifier — в КАЖДОМ CodeGen-RUN.
- Регрессия 1114 — **0 провалов** (55 Unsupported + 1 XFAIL прежние).

**Известные границы шага (все — честные «Cannot select»/fatal,
не крэши):** br_cc/SETCC — E2.5; GlobalAddress/адреса в теле —
E2.4; load/store i16 — E2.4; ≥2 одновременно живых значений →
callee-saved → PEI storeRegToStackSlot fatal (спилы E2.4, прологи
E2.6); аргументы/результаты сверх одиночного i16 — E2.6;
`.cfi_startproc` без пролога — согласование E2.6.

**Осознанно отложено (владельцы по плану §4):** CMP/BIT/Bcc
паттерны (BR_CC) — E2.5; MOV_mr/rm (спилы+load/store) — E2.4;
полные CC — E2.6; CFI-прологи — E2.6; фолды INC/DEC/CLR — E4.

### 3.8 ИТОГ ШАГА E2.4 — ЛЕГАЛИЗАЦИЯ И ПАМЯТЬ (2026-12-14)

**TD (`PDP11InstrCodeGen.td`):**
- **ComplexPattern `addr`** (§9.1) — 3 выхода SelectAddr;
  операнд-класс **`cgmem`** = тройка MI-операндов
  `(i16imm mode, GR16 base, i16imm disp)` (MIOperandInfo — DAG-форма,
  строкочная в LLVM 23 отклонена): mode 1=(R)/3=@#A/6=X(R); base —
  регистр GR16 (включая PC для абсолютных) ЛИБО FrameIndex (X(SP)
  подставит eliminateFrameIndex — disp-слот СЛЕДУЮЩИЙ за base, что и
  требует готовый с E2.2 eliminateFrameIndex); disp — imm или
  символ (TargetGA/ES/BA).
- Формы: **MOV_rm** (load i16), **MOV_mr** (store i16), **MOV_im**
  («MOV #imm,mem» — запись константы: регистровый слот $src НЕ
  МОЖЕТ захватить голый Constant — без формы селектор даёт
  «Cannot select store»; канон MSP430 MOV16mc), **SUBSP_i/ADDSP_i**
  (пролог «SUB/ADD #n,SP»; SP/PSW — неявные Defs/Uses, канон
  ADJCALLSTACK — верификатор допускает резерв §5 п.56). MCRel-строки
  отношения: MOV_rm/mr/im→MOV, SUBSP_i→SUB, ADDSP_i→ADD (44 строки).
- Wrapper-паттерны MOV_ir (E2.3) — продюсеры теперь есть (ниже).

**C++:**
- `PDP11ISelLowering`: `setBooleanContents(ZeroOrOneBooleanContent)`
  (§7.6); GlobalAddress/ExternalSymbol/BlockAddress i16 → Custom с
  продюсерами **Wrapper** (LowerGlobalAddress: TargetGA(+offs)→
  Wrapper — канон MSP430); **ADD/SUB/SETCC/BR_CC i32/i64 → Custom с
  фатальной диагностикой «до E3»**: ADD/SUB перехватывает
  `ReplaceNodeResults` (типовой легализатор ExpandIntegerResult →
  CustomLowerNode(LegalizeResult=true); база — llvm_unreachable),
  SETCC/BR_CC — `LowerOperation` через LowerOperationWrapper
  (расширение операндов); подтверждено разведкой: генерик иначе даёт
  SETCC/select_cc-цепочки (не ADC §7.4) и уходит в «Cannot select
  store» глубже. Незарегистрированное → пустой результат (генерик).
- `PDP11ISelDAGToDAG`: **SelectAddr** — порт MSP430MatchAddress/
  Wrapper/AddressBase (структура AM: RegBase|FrameIndexBase, int16
  Disp, GV/ES/BlockAddr; без CP/JT — продюсеров на E2.4 нет);
  итог: символ без базы → @#A (mode 3, base-PC), с базой → X(R);
  FI → mode 6/FI/disp; голая константа → @#A; регистр → (R) при
  Disp==0 (короче на слово), иначе X(R); «X|C» при обнуляемых битах.
- `PDP11InstrInfo`: **спилы реальны** — store/loadRegFromStackSlot →
  MOV_mr/MOV_rm (mode 6 + FI + disp 0 + MMO; проверка ПО РЕГИСТРУ
  `GR16AllocRegClass.contains`, НЕ по RC: дефолтный CSR-путь PEI
  передаёт getMinimalPhysRegClass=GR16, RA — GR16Alloc);
  getInstSizeInBytes: память — по режиму (mode 1 без доп. слова,
  3/6/7 с), MOV_im = 4/6 (доп. слово #imm ВСЕГДА — грабля размера,
  см. §5 п.58), SUBSP/ADDSP_i = 4.
- `PDP11MCInstLower`: хелпер LowerExt (imm|символ → доп. слово),
  AppendGenOpMem (тройка → GenOp), случаи MOV_rm/mr/im (порядок
  аппаратный src,dst), SUBSP/ADDSP_i (src #amt режим 27, dst SP
  режим 0).
- `PDP11FrameLowering`: **минимальный пролог/эпилог** — `SUB
  #StackSize,SP` (вставка от MBB.begin(), ДО CSR-сохранений: те
  кладут значения X(SP)-слотам) / `ADD #StackSize,SP` (перед RET,
  ПОСЛЕ CSR-восстановлений — читают низкий кадр); hasFP и кадр
  >0xFFFF — честные fatal; пустой кадр — по-прежнему пустой пролог.
  ПОЛНЫЙ пролог §7.3 (PUSH-CSR через spillCalleeSavedRegisters,
  TST -(SP), CFI, FP=R5) — E2.6: CSR сейчас сохраняет ДЕФОЛТНЫЙ
  механизм PEI (слоты + MOV_mr/rm).

**Решения/отступления — ПОДРОБНО в PDP11.md §20 (запись E2.4).**
Ключевое: (1) **минимальный SUB/ADD SP-пролог на E2.4, а не E2.6** —
критерий «локальные i16 дают осмысленный код» недостижим без
выделения кадра (X(SP)-смещения eliminateFrameIndex включают
StackSize — без SUB они указывают в кадр вызывающего); (2) **MOV_im**
— не названная планом форма, без неё store const не селектируется;
(3) PC в base-слоте cgmem (абсолютный @#A) — класс GR16 содержит
R7, явное использование резерва верификатором exempt
(MachineVerifier.cpp:3077, liveness — только для не-резерва);
(4) комментарий E2.3 «and/or/xor — E2.4» исправлен: владелец E3
(§9: BIC-BIC-последовательности и XOR-EIS — многоинструкционная
селекция, не single-Pat).

**Проверено (контрольная сборка, полные пути):**
- Префлайт PDP11CommonTableGen: cgmem/SelectAddr-клей в
  GenDAGISel.inc (3 выхода), MCID MOV_rm MayLoad / MOV_mr,im
  MayStore, 44 строки CodeGenToMC.
- Локалы (-O0, честный FI-путь): `sub #2,SP; mov R0,0(SP);
  mov 0(SP),R0; add #3,R0; add #2,SP; rts PC`; глобалы:
  `mov @#g,R0` / `mov R0,@#g` / `mov #52,@#g` (42₁₀=52₈) /
  `mov @#1000,R0` (512=1000₈, голая константа §9.1); указатель:
  `mov @R0,R0`, `mov #7,@R0` (режим 1); Wrapper-материализация:
  `mov #g16,R0` (ptrtoint).
- **CSR-спил (≥2 живых)**: `sub #2,SP; mov R1,0(SP) [Folded Spill];
  mov @#g,R1; add R1,R1; add R1,R0; mov 0(SP),R1 [Reload];
  add #2,SP; rts PC` — ограничение E2.3 СНЯТО, verify чист.
- Диагностики i32/i64: ADD → «этап E3 (цепочки ADD/ADC...)»,
  сравнение → «этап E3 (пословные CMP...)» — ДО генерика.
- Round-trip байты сверены (§1.3): `c6 e5 02 00`=SUB #2,SP;
  `f6 15 07 00 00 00`=MOV #7,0(SP) (6 байт!); `80 1d 00 00`;
  `c0 17 00 00`=MOV @#,R0; `df 15 2a 00 00 00`=MOV #52,@#;
  `00 12`=MOV @R0,R0; `c8 15 07 00`; `c0 15 ff ff`=MOV #-1.
- Тесты `CodeGen/PDP11/{load-store,globals-access,consts}.ll` PASS;
  MachineVerifier в КАЖДОМ RUN; new-PM путь тоже зелёный.
- Регрессия 1117 — **0 провалов** (55 Unsupported + 1 XFAIL прежние);
  сборка 0 предупреждений MSVC.

**Известные границы шага (все — честные «Cannot select»/fatal,
не крэши):** br_cc/SETCC i8/i16 — E2.5; and/xor — E3 (§9);
сдвиги/MUL — E3; байтовые load/store (MOVB, §7.5) — E3: разведкой
подтверждено — генерик НЕ превращает их молча в i16-слово (zextload/
truncstore i8 остаются честным «Cannot select»); аргументы/результаты
сверх одиночного i16 — E2.6; вызовы — E2.6; `.cfi_startproc` без
CFI-строк (def_cfa/offset) — E2.6; X(R) с симв. смещением и @-косв.
(§9.1 deferred) — E4; SelectAddr не сворачивает reg+reg (нет режима)
— честный отказ селекции.

**Осознанно отложено (владельцы по плану §4):** BR_CC → CMP/BIT +
Bcc_cg — E2.5; PUSH-форма CSR/TST -(SP)/CFI/FP — E2.6; полные CC —
E2.6; RMW-память как операнд арифметики (ADD_rm…) — E3 (§9);
фолды INC/DEC/CLR — E4.

### 3.9 ИТОГ ШАГА E2.5 — ВЕТВЛЕНИЯ И СРАВНЕНИЯ (2026-12-14)

**Критерии выполнены:** if/while/&&/|| дают CMP/BIT/TST + Bcc (i1
внутри ветвлений НЕ материализуется, §7.6); релаксация: дальняя
условная — «BLE близкий; JMP дальний» (двухуровневая: fixupConditional-
Branch → B!cc+BR, затем BR вне ±256 → fixupUnconditionalBranch →
JMP_cg), дальняя безусловная (задняя грань цикла через 420 байт) —
JMP_cg; round-trip сверен (цели objdump ВОСЬМЕРИЧНО: `jmp 644₈`
= .LBB0_2; отрицательное доп. слово `52 fe`=−426 ✓; задняя грань
`jmp 654₈ <farbr+0x2>` ✓; evaluateBranch расширен на JMP —
аннотации целей objdump'ом). Тесты
`CodeGen/PDP11/{branches,branch-relax}.ll` PASS (оба пайплайна llc +
verify + obj round-trip в RUN). Регрессия **1119 — 0 провалов**
(1063 PASS + 55 Unsupported + 1 XFAIL прежние), 0 предупреждений
MSVC, -O2 sanity чист.

**Реализовано:** BRCOND Other→Expand (генерик ExpandBRCOND строит
BR_CC из setcc — легализатор обходит ПОЛЬЗОВАТЕЛЕЙ раньше операндов,
setcc-условие доходит «сырым», эмпирика MSP430 `cmp/jge` ✓);
BR_CC/SETCC/SELECT_CC i16 → Custom (LowerBR_CC/LowerSET_CC/
LowerSELECT_CC → EmitCMP); SELECT i16 → Expand (генерик → SELECT_CC).
EmitCMP: флаги «src−dst» (семантика CMP §1.3, подтверждена внешними
источниками), TargetCC = ОПКОД Bcc_cg (конвенция Cond[0]), прямое
соответствие условий (SETULT→BCS заём …, свопы MSP430 не нужны),
своп ненулевой константы в ИСТОЧНИК («cmp #imm») с
getSetCCSwappedOperands (нулевые RHS не свопаются — их забирают
TST/BIT); CMP_rr/ir + BIT_rr/ir (`cmp(and,0)` — §9.1, тест битов
без загрузки) + TST_r (`cmp(x,0)`). TD: PDP11ISD::CMP/BR_CC/
SELECT_CC (glue); паттерны Bcc — ВНУТРИ def по ImmLeaf-значению
TargetCC (внешний Pat<> отвергается «void nodes»; PatLeaf<(i16)>
— неверный синтаксис, нужен ImmLeaf); SELECT_cg (usesCustomInserter)
→ ромб с PHI; JMP_cg (insertIndirectBranch; канонический JMP
получил PDP11MCRel<"JMP",1>). BranchRelaxation: legacy
addPass(&BranchRelaxationPassID) (RISCV/AVR-канон) + new-PM
addMachineFunctionPass(BranchRelaxationPass()) (AMDGPU-канон);
isBranchOffsetInRange (Bcc/BR: дистанция от начала ветви
∈[−254,+256] ⇔ слово-смещение int8 от PC+2; JMP — любой; SOB —
false → будущая релаксация DEC+BNE), getBranchDestBlock (Bcc/BR/
JMP — операнд 0, SOB — 1), insert/removeBranch — учёт байтов
(*BytesAdded/Removed; assert'ы E2.2 сняты — проход ВЕДЁТ размеры
блоков). LOWERING-порядок подтверждён: «cmp R0,R1; bge» после
укладки — инверсия принадлежит BlockPlacement/ISel-FinishBasicBlock,
не легализации.

**КРИТИЧНАЯ грабля, поймана и закрыта (урок §5 п.60):** спиллы
RegAllocFast (MOV_mr — ставит N/Z!) могут встать МЕЖДУ CMP и Bcc.
Механика: phi-КОПИИ (PHIElim ставит их в конце блока-предка)
fastRA сворачивает в спиллы; в Select16-ромбе MSP430 «истина» —
прямой потомок thisMBB (блока с CMP) → спилл между CMP/Bcc →
`beq` после `mov` читает ЧУЖИЕ флаги (MSP430 спасает нейтральность
их MOV — у нас MOV ставит флаги!). ПРОВЕРЕНО: обычный if/else
безопасен (phi-копии уезжают в t/f-блоки IR-CFG; live-out спиллы
fastRA якорит сразу после DEF — до CMP), т.е. грабля
SELECT-специфична. РЕШЕНИЕ: ромб SELECT_cg с ДВУМЯ промежуточными
безфлаговыми блоками-предками PHI (copyF — layout-приёмник,
copyT — с BR на merge); phi-копии приземляются в них, между CMP и
Bcc якорей нет. Без-PHI-вариант невозможен: SSA запрещает два def
результата.

**Известные границы шага (все — честные «Cannot select»/fatal,
не крэши):** switch (BR_JT) — E3; and/xor вне BIT-контекста — E3
(§9: cmp(and,0) с MULTI-use and не селектируется —BIT-паттерн
одноразовый and_su); быстрые случаи setcc §7.6 (SXT/CLR;CMP;ADC)
— E4 (фолд-эпоха; решение «иначе ветвлением» реализовано ромбом
SELECT_cg); BPL/BMI/BVC/BVS как TargetCC не порождаются (ISD
CondCode их не даёт после каноникализации) — формы нужны для
TST-условий E4+; brind — E3/E4; сравнения i32/i64 — прежний
фатальный отказ (E3).

### 3.10 ИТОГ ШАГА E2.6 — ВЫЗОВЫ, ВОЗВРАТЫ, КАДР (2026-12-15)

**Критерии выполнены:** полный ABI-цикл (аргументы/вызовы/локалы; вызов
из вызова `nested`, вызовы в обеих ветвях CFG, вызов в цикле с дальней
задней гранью — BranchRelaxation учитывает 4 байта CALL: «bge выход;
jmp .LBB0_1»); MachineVerifier в каждом RUN; objdump round-trip с
релокациями; ДВОЙНАЯ ПРОВЕРКА СИНТАКСИСА: `-filetype=asm` → `llvm-mc`
→ объект, `llvm-objdump -d -r` совпадает с прямым объектом через
`diff --strip-trailing-cr` (lit-шелл: файл пересобирается под тем же
именем `%t.o` — заголовки objdump одинаковы; для frame.ll сверена и
секция `.eh_frame` — CFI после повторной сборки идентичны); вручную
проверены ВСЕ 13 модулей CodeGen/PDP11 на -O0 и -O2: объекты
байт-в-байт. Тесты `CodeGen/PDP11/{call,args-first,args-stack,frame,
naked,musttail}.ll` + `MC/PDP11/octal-output.s` (+ обновлены ожидания
в load-store/globals-access/globals.ll и 4 MC-тестах — вывод llvm-mc
стал восьмеричным). Оба пайплайна llc зелёные (asm-текст идентичен).
Регрессия **1126 — 0 провалов** (1070 PASS + 55 Unsupported + 1 XFAIL
прежние), 0 предупреждений MSVC, -O2 sanity чист.

**Реализовано (C++):** `PDP11CallingConv.td` — CC_PDP11/RetCC_PDP11
буквально по §7.2 (TD-условия `ValNo == 0 && !isSplit() && !isByVal()`
хватило: расщеплённый первый аргумент i32/i64 уходит в стек целиком,
CCCustom не понадобился); `PDP11MachineFunctionInfo` (CSR-байты, sret-
регистр, vararg-FI; `createMachineFunctionInfo`); `PDP11ISelLowering`:
LowerFormalArguments (R0 live-in + vreg; стек — FixedObject → load;
byval — адрес копии; sret-копия), LowerCall (CALLSEQ, RegsToPass/
store в область исходящих через копию SP, Callee → TargetGlobalAddress/
TargetExternalSymbol, узел PDP11ISD::CALL, LowerCallResult), CanLowerReturn
(RetCC), LowerReturn (RetCC → R0..R3 + sret-указатель в R0), кадровое:
FRAMEADDR/RETURNADDR(0)/STACKSAVE/STACKRESTORE/DYNAMIC_STACKALLOC (VLA),
musttail → честный fatal, VASTART → честный fatal «E5»; `PDP11FrameLowering`:
полный пролог/эпилог — spill/restoreCalleeSavedRegisters (PUSH/POP-форма),
SUB #n (n=2 → SUBSP_2 «tst -(SP)»), FP=R5 (+ processFunctionBeforeFrameFinalized:
слот FP), eliminateCallFramePseudoInstr (VLA: ADJCALLSTACK* → SUB/ADD),
BuildCFI/emitCalleeSavedFrameMoves; `PDP11RegisterInfo`:
getCallPreservedMaskForRetRegs (маска узла вызова по числу регистров
результата), eliminateFrameIndex (FP: SPAdj не нужен) + раскрытие
ADDframe; `PDP11InstrInfo`: copyPhysReg с SP (MOV_rr источник GR16Ptr,
MOV_rsp), размеры CALL/новых форм; `PDP11ISelDAGToDAG`: Select
FrameIndex-как-значение → ADDframe (канон MSP430); `PDP11MCInstLower`:
CALL → JSR (PC + режим 1/67/37), MOV_rsp, SUBSP_2/ADDSP_2; TD: узел
CALL (SDNPVariadic, OptInGlue), CALL + 4 Pat, callseq_start/end →
ADJCALLSTACKDOWN/UP, MOV_rr(src GR16Ptr), ADDframe, MOV_rsp, SUBSP_2,
ADDSP_2, JSR → PDP11MCRel<"JSR",1>.

**РЕЗУЛЬТОЗАВИСИМЫЙ ABI (§7.2 п.14) — смоделирован и проверен:** узел
CALL несёт RegisterMask `csr_pdp11_ret16/32/64` по числу регистров
результата ВЫЗЫВАЕМОГО функции (дефолтная getCallPreservedMask смотрит
на СВОЮ функцию и неверна для вызовов с другим типом результата).
MIR (call.ll, -stop-after=finalize-isel): `CALL @callee32, $r0,
csr_pdp11_ret32` / `CALL @callee16, $r0, csr_pdp11_ret16`; код
(liveacross): %x жив через оба вызова — через Ret32 уходит в слот
кадра (R1 callee не сохраняет), через Ret16 живёт в R1; callee с
результатом i32 использует R1 и НЕ сохраняет его (csr_pdp11_ret32).
Неявные `implicit-def $r0[,$r1]` и `$r6` на CALL добавляет общий
MachineInstr::setPhysRegsDeadExcept («call with a register mask: add
defs for the non-dead defines»): $r6 — из Uses=[R6] у ADJCALLSTACK*
в glue-цепочке (SP нет в масках CSR) — безвредно (SP резервный).

**Решение по ЧИСЛАМ ВЫВОДА (критерий «llc -filetype=asm обязан
собираться нашим же ассемблером»):** ассемблер читает голые числа
восьмерично (E1.4), а MCAsmStreamer/MCExpr печатали десятичные
(`.short 16` → читалось как 14; `.cfi_offset 6, -8` → КРАШ ассемблера).
Выбран единый ВОСЬМЕРИЧНЫЙ текстовый вывод: новый виртуальный хук
`MCAsmInfo::printInt` (ОБЩИЙ код MC: MCAsmInfo.h/.cpp, MCExpr.cpp —
константы в выражениях, MCAsmStreamer.cpp — данные/.zero/.comm/
.p2align/.file/.loc/ULEB/.cfi_*; дефолт = десятичный ⇒ остальные
таргеты не изменились — регрессия MC/X86, MSP430, AsmParser зелёная);
PDP11MCAsmInfo::printInt → восьмерично (та же запись, что
InstPrinter::printImm). Отклонённые альтернативы: (а) целевой
подкласс MCAsmStreamer (~20 продублированных методов) — хук в общем
коде проще и покрывает всё, включая .file/.loc/ULEB; (б) гибридный
радикс в парсере (десятичные аргументы «общих» директив) — ломает
согласованный диалект «всё восьмеричное» (§0 п.5). Побочные эффекты
(ожидаемые, тесты обновлены): собственный asm-вывод llvm-mc
(`.byte 10` вместо `.byte 8`), комментарии fixup (`value: 170000`
вместо `61440`) — текст MC-слоя цели стал целиком MACRO-11.

**Краши MC-слоя, пойманы двойной проверкой (исправлены):** (1) ассемблер
падал по assert'у (`AsmParser.cpp:1942` «Failure iff there was an
error») на «.word 8»/.short 9/.blkw 8 — целевая директива возвращала
Failure с токен-ошибкой лексера, не создав pending error (контракт
parseStatement); исправление — `PDP11AsmParser::directiveFailure`
(addErrorSuffix → pending; иначе TokError); (2) `printRegName` не был
реализован («Target should implement this», MCInstPrinter.cpp:42) —
asm-стример зовёт его для регистров в `.cfi_*` → теперь R0..R5/SP/PC.

**Отступления от плана (журнал §20):** парные авто±-формы «CMP
-(SP),-(SP)» (n=4) и «CMP (SP)+,(SP)+» из [ПРЕДЛОЖЕНО] §7.3 НЕ
используются — модель-зависимый класс (а) §1.4 п.3 (база авто±-
операнда упомянута в другом операнде), §0 п.28 запрещает CodeGen их
порождать (наш ассемблер выдал бы предупреждение); одиночные «tst
-(SP)»/«tst (SP)+» безопасны (классы (а)/(в) требуют второго
операнда/SP-источника) — реализаны (SUBSP_2/ADDSP_2), n=4 — «SUB/ADD
#4,SP» (те же 4 байта, что пара TST); TailCall: в LLVM 23 НЕТ ни
isEligibleForTailCallOptimization, ни диагностики невыполненного
musttail — LowerCall сбрасывает isTailCall и сам диагностирует musttail
(тест musttail.ll); getFramePoppedByCallee удалён из LLVM 23 —
ADJCALLSTACKUP несёт размер, освобождаемый вызывающим.

**Известные границы шага (все — честные «Cannot select»/fatal,
не крэши):** хвостовые вызовы/varargs (va_start) — E5 (tail call
компилируется обычным; vararg-функции получают именованные аргументы
в стеке и работают); VLA: снижение DYNAMIC_STACKALLOC и кадр с FP
работают, но размер «n×2» для i16-элементов — это SHL (E3): «Cannot
select: shl» (проверено на alloca i8 с заведомо чётным размером —
frame.ll); передача zeroext i8 как аргумента вызова требует
`and x,255` — «Cannot select: and» (E3; приём zeroext i8 работает);
i32/i64 — только сквозная передача слов (арифметика/сравнения — E3);
соглашения кроме ccc/fastcc (coldcc и др.) — честный fatal; CFI
эмитится, но DWARF-отладка (.loc/.file через clang) — этап отладки;
SP-копия перед исходящими аргументами («mov SP,R1» на каждую точку
вызова) — кандидат на свёртку в SelectAddr (E4).

### 3.11 Итог шага E2.7 — финализация E2 (2026-12-15)

**Состав по плану:** досмотр покрытия §17 в рамках E2 (+10 тестов);
полная регрессия контрольной сборки (стандартные 9 путей + PDP11-тесты
инструментов + юнит-тесты Triple + CodeGen/MSP430 и CodeGen/X86 как
проверка общего фикса на других таргетах); сборка пользователя
(llc/llvm-mc/llvm-objdump — §6); фиксации (этот файл, README таргета,
§20).

**Покрытие §17 в рамках E2 — что и чем проверено:**
- basic: add/sub/or → arith-i16.ll (and/xor — E3); setcc/select/br →
  branches.ll; switch → switch.ll (цепочка CMP/Bcc; таблица переходов —
  честное «Cannot select: br_jt», E3+ — unsupported.ll).
- types: промоция i1/i8 → promote-i8-i1.ll, args-first.ll; явные
  trunc/zext/sext i1/i8, байтовые load/store → unsupported.ll (E3);
  i32/i64 → i32-diag.ll (fatal «до E3» + ЛЕГАЛЬНЫЕ генерик-сплит
  load/store и сквозная передача слов).
- abi: cc-first-arg → args-first.ll; cc-stack-args → args-stack.ll;
  cc-return-i32/i64 → args-first.ll (id32/id64); cc-csr-by-ret →
  cc-csr-by-ret.ll (сторона callee) + call.ll:liveacross (сторона
  caller); sret/byval → args-stack.ll; varargs → E5.
- frame: frame-sp-only / frame-pointer-all / alloca-dynamic-fp →
  frame.ll; frame-large.ll (кадр > 32К, предел 64К); spill-fold
  (сворачивание спилла в операнд — foldMemoryOperand) → E4;
  call-frame-push → call.ll (nested, branchy).
- misc: musttail.ll, naked.ll, branch-relax.ll; tail call → call.ll:tailc
  (обычный вызов до E5); interrupt → E5; eh-diag.ll (исключения вне
  объёма, §14.2).
- cpu: cpu-flags.ll — e_flags по -mcpu/-mattr через llc (generic 0,
  vm1a MXPS|VM1, vm1g MUL|MXPS|VM1, lsi11 MXPS), код для всех CPU
  одинаков (EIS-селекции ещё нет — содержательная проверка на E3).
- debug: CFI → frame.ll; DWARF (.loc/.file из clang) — этап отладки.
- libcalls: libcalls-mem.ll (memcpy/memmove/memset: константный размер
  больше порога инлайна 16 байт и непостоянный размер; ниже порога и
  llvm.memcpy.inline — пары mov); целочисленные/сдвиговые/soft-float —
  E3.
- inline asm без операндов — проходит (naked.ll); с ограничениями —
  общая диагностика AsmPrinter «could not allocate output register for
  constraint 'r'» (E6, unsupported.ll).

**Найдено досмотром и исправлено (все четыре — НЕ честный отказ, а краш,
мусорный код или несобираемый текст):**
1. **libcall'ы функций памяти падали access violation.** `llvm.memcpy`
   размером > 16 байт (порог инлайна — 8 загрузок-слов), memset/memmove —
   то же; с непостоянным размером общий код разворачивал байтовый цикл
   («Cannot select: store (s8)»). Причина: в LLVM 23 `RTLIB::Libcall`
   (MEMCPY) → `LibcallImpl` (impl_memcpy) выбирается из целевой
   `SystemRuntimeLibrary` в llvm/include/llvm/IR/RuntimeLibcalls.td; для
   PDP-11 записи не было → реализация `Unsupported` с ПУСТЫМ именем →
   `SelectionDAG::getExternalSymbol` создаёт узел с Symbol == nullptr →
   `getTargetExternalSymbol(E->getSymbol())` в LowerCall строил
   std::string из nullptr. План E2 исходил из «на E2 libcalls нет» —
   ошибочно. Исправление: `PDP11SystemLibrary` (memcpy, memmove, memset;
   ТЗ §11: «обязана иметь libcall») + защита в LowerCall (пустое имя →
   report_fatal_error). Итог — `jsr PC, memcpy` и т.п., вызывающий снимает
   4 байта аргументов (libcalls-mem.ll).
2. **Новый пайплайн llc падал на -O1/-O2 по assert'у**
   «S < E && "Cannot create empty or backwards segment»
   (LiveInterval.h:181, register-coalescer), если ISel создал блоки не в
   порядке номеров (switch → layout 0,5,6,1,2,3,4). Причина — ОБЩИЙ баг
   LLVM: `UnreachableBlockElim::run` всегда вызывает `F.RenumberBlocks()`,
   но возвращает «не изменено», если мёртвых блоков нет; new-PM сохраняет
   закэшированный `SlotIndexes` (построен detect-dead-lanes ДО
   перенумерации; его MBBRanges индексируются НОМЕРОМ блока) →
   рассинхронизация (диагностика временной инструментацией: bb.1 —
   диапазон 208B..272B, первая инструкция 96B). Тот же краш даёт MSP430 на
   этом IR (X86 — нет, другая форма блоков). На -O0 не проявлялось:
   SlotIndexes впервые строится уже после перенумерации. Исправление
   (llvm/lib/CodeGen/UnreachableBlockElim.cpp): сообщать «изменено», если
   перенумерация сменила номера. Все прежние тесты гонялись только на -O0
   (или -O2 в legacy) — с E2.7 в тестах есть RUN-строки -O2 +
   -enable-new-pm (switch, cc-csr-by-ret, frame-large, libcalls-mem,
   cpu-flags, promote-i8-i1, pointers, i32-diag, eh-diag).
3. **Стековый i8/i1-аргумент читался байтом** («Cannot select: load
   (s8), anyext»): слово локации загружалось как i16, общий код добавлял
   усечение до ValVT, а DAGCombiner ДО легализации сужал «trunc (load
   i16)» до load i8 (проверка легальности сужения есть только после
   легализации) → PromoteRes_LOAD делал anyext-загрузку байта.
   Исправление: `PDP11TargetLowering::shouldReduceLoadWidth` — false для
   сужения уже 16 бит (байтовых загрузок нет, §7.5 — E3). Первый аргумент
   (R0) не затрагивался — путь CopyFromReg + AssertSext/Zext.
4. **FP-кадр больше 32К давал несобираемый asm-текст**: смещение локала
   от R5 < −32768 печаталось как есть («mov -102324(R5)» = −34004) —
   эмиттер объекта это пропускал, а наш ассемблер такой текст отвергал
   («значение -34004 не влезает в 16-битное доп. слово»), т.е. критерий
   «asm-вывод llc собирается нашим ассемблером» был нарушен (поймано
   двойной проверкой; грабля плана «X(SP) большие смещения» закрыта не
   до конца в E2.6). Исправление: eliminateFrameIndex приводит смещение к
   −32768..65535 по модулю 2^16 (EA = R + X mod 2^16) — от SP смещения и
   так положительные («102320(SP)» = 34000), от R5 печатаются
   эквивалентом («75454(R5)» = 31532 ≡ −34004); положительные смещения
   больше 65535 адресом не являются — честный fatal (стековый аргумент при
   кадре почти 64К; при ревизии найдено, что заворачивание «в обе стороны»
   давало бы тихо неверный адрес — исправлено до фиксации). Кадр > 64К
   по-прежнему отвергается прологом. Нюанс: смещение GEP — i16-арифметика
   со знаком,
   элементы дальше +32767 байт от начала объекта невыразимы (poison).

**Честные диагностики, добавленные вместо мусора:**
- invoke/landingpad/resume: цель не объявляет EH-регистры, и общий
  SelectionDAGBuilder строил для landingpad «копию из регистра 0» —
  неопределённый vreg и мусорный MIR (в Release без верификатора —
  молча!). Теперь `PDP11DAGToDAGISel::runOnMachineFunction` даёт
  report_fatal_error для функций с EH-инструкциями (функция с
  «личностью», но без EH-инструкций, компилируется как обычная); ТЗ §14.2
  «исключения C++ вне объёма» (eh-diag.ll).
- libcall без описанной реализации (пустое имя внешнего символа) —
  report_fatal_error в LowerCall (защита от п.1 в общем виде).

**Отступления от плана (журнал §20):** RuntimeLibcalls.td — частично уже
на E2.7 (функции памяти), остальное (целочисленные, сдвиговые, soft-float
имена) — E3; общий код LLVM затронут повторно — 2 файла
(RuntimeLibcalls.td: целевая запись; UnreachableBlockElim.cpp: исправление
общего бага — стоит предложить upstream).

**Проверено:** CodeGen/PDP11 — 24/24 (10 новых); полная регрессия —
расширенный прогон 6789 тестов — 0 провалов (6715 PASS + 58 Unsupported + 16 XFAIL: стандартные 9 путей + PDP11-тесты инструментов + CodeGen/MSP430 + CodeGen/X86; лог pdp11-e27-regression.log), стандартные 9 путей — 1136: 1080 PASS + 55 Unsupported + 1 XFAIL (было 1126; +10 тестов; pdp11-e27-regression-9.log); три X86-теста fsafdo требуют llvm-profdata — собран в контроле; первый прогон дал 4 «провала» среды (llvm-profdata, нестабильный file-header-machine-types при 24 воркерах — отдельно и повторно PASS); TargetParserTests — TripleTest 29/29 (все 668 + 4 skipped —
хостовые macOS/AIX); сборка контроля — 0 предупреждений MSVC; сборка
пользователя (CLion, Debug+assertions) — см. §6.

**Известные границы E2 после финализации** (исполняемый перечень —
unsupported.ll): and/xor, mul/div/rem, сдвиги, trunc/zext/sext i1/i8,
байтовые load/store (в т.ч. memcpy с выравниванием 1 → байтовые пары),
gep с переменным индексом (сдвиг), таблица переходов, indirectbr,
атомики, float (soft-float libcall без реализации), inline asm с
ограничениями — E3/E3+/E4/E6 по владельцам (перечень — §4, запись E2.7).
Кандидаты E4: свёртка копии SP перед исходящими аргументами, свёртка
спилла в операнд. CFI эмитится, DWARF — этап отладки.


---

## 4. ПЛАН ЭТАПА E2 — CodeGen минимальный (выполняется по шагам)

> Порядок работы как в E1: **шаг → контрольные lit → фиксация
> (STATE/README/§20) → остановка**; следующий шаг — только по явному
> указанию пользователя. Рамки этапа (PDP11.md §2): i16, вызовы, кадр,
> загрузка/запись, ветвления; критерий — базовые
> `test/CodeGen/PDP11/*.ll` через llc.
> Ориентиры ТЗ: §4 (структура файлов), §7 (ABI/Lowering), §6.1 п.2–3
> (CodeGen-only инструкции + MCInstLower), §12 (ветвления), §17–§18
> (тесты/печать). Образец по структуре — MSP430.

**Рамки и решения, чтобы не расползаться (отклонения — фиксировать в §20):**
- Типы: легален ТОЛЬКО i16 (§7.4). i1/i8 — Promote к i16 (дёшево, включить
  сразу). i32/i64 — тип Expand (генерик-сплит): load/store работает
  генерик, но ADD/SUB/CMP i32/i64 сплитом БЕЗ переноса НЕКОРРЕКТЕН —
  на E2 объявить их Custom с понятной диагностикой «до E3» (фатально,
  НЕ молча; полная реализация — E3, §7.4).
- Адресация: режимы 0 (reg), 27 (#imm), 67 (PC-rel) + X(SP) для кадра.
  Полные режимы/RMW/авто±/ComplexPattern — E4 (§9, §10).
- varargs/tailcall/interrupt — E5 (§7.7–7.9); FIS/builtins — E6;
  PIC — E7 (§14.3); RuntimeLibcalls.td `PDP11SystemLibrary` (§11) — E3,
  когда появятся сдвиги/умножения (на E2 libcalls нет).
- Ветвления — ШТАТНЫЙ BranchRelaxation (§12, НЕ свой BranchSelector):
  подключение — `PassConfig::addPreEmitPass` →
  `addPass(&BranchRelaxationPassID)` (образец RISCVTargetMachine.cpp:591);
  интерфейс: TII::isBranchOffsetInRange (Bcc/BR: −256..+254 байт от
  PC+2), InstrInfo::analyzeBranch/reverseBranchCondition/insertBranch/
  removeBranch, getInstSizeInBytes (есть в BaseInfo, §6.2).
- Инструкции CodeGen — CodeGen-only (`isCodeGenOnly=1`) в новом
  `PDP11InstrCodeGen.td` с обычными операндами (GR16/imm/wrapper),
  селекция — DAG-паттернами; перевод в канонические MC —
  `PDP11MCInstLower` через TableGen `InstrMapping` «CodeGenToMC»
  (§6.1 п.3, декларативно, НЕ ручной switch). MC-слой E1 переиспользуется
  как есть (InstPrinter/CodeEmitter/AsmBackend уже готовы).
- Каждая функция — с русскими doxygen-комментариями; ABI — декларативно
  в TD (PDP11CallingConv.td, §7.2); «никакой магии чисел» — режимы
  через enum (PDP11BaseInfo.h).

### E2.1 — Каркас: llc собирается, DataLayout, объект без функций — ✅ ВЫПОЛНЕН 2026-12-14 (итог §3.5, решения §20)
- Убрать E0-времянки (описано в README таргета): зонтичная библиотека
  `LLVMPDP11` (якорь `PDP11.cpp`) и `include_directories(BEFORE…)` в
  корне CMakeLists — разнести по стандартным библиотекам; новая
  `LLVMPDP11CodeGen` (компоненты — по образцу MSP430/CMakeLists).
- Файлы: `PDP11TargetMachine.{h,cpp}` (DataLayout §7.1; TargetPassConfig
  с addInstSelector/addAsmPrinter; Reloc::Static по умолчанию, PIC — E7;
  опции -O0..-O3), `PDP11Subtarget.{h,cpp}` (features из TableGen,
  ParseSubtargetFeatures, выбор по -mcpu/-mattr), `PDP11.h`,
  `PDP11TargetTransformInfo.{h,cpp}` (минимум от BasicTTIImpl),
  `PDP11SelectionDAGInfo.{h,cpp}` (минимум), TargetLoweringObjectFile —
  базовый `TargetLoweringObjectFileELF` (кастомизация — по мере
  необходимости), реальный `LLVMInitializePDP11Target` в
  TargetInfo/PDP11TargetInfo.cpp (заглушка удалена на E1; СЕЙЧАС llc НЕ
  собирается — это норма до E2.1).
- CMake/tablegen: добавить `PDP11GenDAGISel.inc` (-gen-dag-isel),
  `PDP11GenCallingConv.inc` (-gen-callingconv), `PDP11GenSDNodeInfo.inc`
  (-gen-sd-node-info); asm-matcher НЕ добавлять (парсер ручной).
- AsmPrinter + `PDP11MCInstLower` минимальный (регистры, imm, метки) —
  паттернов ещё нет, селекции не происходит.
- КРИТЕРИЙ: контрольная сборка: `LLVMPDP11CodeGen llc` зелёные;
  `llc -version` показывает pdp11; llc на модуле БЕЗ функций
  (`@g = global i16 42`) → `-filetype=obj` → readobj -h (elf32-pdp11,
  e_flags) + objdump -s. ПЕРЕсборка llc снимает 16 известных llc-падений
  (6 MC/AsmParser + 10 MC/X86) — повторить регрессию, УБРАТЬ пункт
  «llc не собирается» из §2 STATE.
- Тесты: `CodeGen/PDP11/globals.ll`.

### E2.2 — Машинный слой: RegisterInfo/InstrInfo (§5.2, §12) — ✅ ВЫПОЛНЕН 2026-12-14 (итог §3.6, решения/отступления — §20; оболочка FrameLowering — вынужденная, §5 п.52)
- `PDP11RegisterInfo.td`: классы GR16Alloc (порядок аллокации
  R0,R1,R2,R3,R4,R5 — сначала scratch, R5 последним), GR16Ptr,
  GR32Pair (sub_hi/sub_lo, чётный+нечётный), GR16Odd — §5.2
  (пары/odd — под E3/E4, объявить сейчас, использовать позже).
- `PDP11RegisterInfo.{h,cpp}`: getReservedRegs (SP/PC/PSW; R5 при
  hasFP), getCalleeSavedRegs(MF) — выбор CSR_PDP11_Ret16/Ret32/Ret64/Intr
  (TD, §7.2) по типу результата функции; eliminateFrameIndex
  (SP-относительно, с SPAdj — полноценно проверится в E2.6).
- `PDP11InstrInfo.{h,cpp}`: getInstSizeInBytes (обёртка BaseInfo §6.2,
  включая CodeGen-only: 2 + 2×число доп. слов по операндам), copyPhysReg
  (MOV), analyzeBranch/reverseBranchCondition/insertBranch/removeBranch
  (BR/Bcc; распознавание SOB — по §12, генерация SOB — E3),
  BranchRelaxation-интерфейс (isBranchOffsetInRange — появится с
  ISelLowering в E2.4/E2.5).
- КРИТЕРИЙ: сборка зелёная; llc на globals.ll как в E2.1; со следующего
  шага MachineVerifier в каждом CodeGen-тесте
  (`-verify-machineinstrs` в RUN).

### E2.3 — CodeGen-инструкции (минимум) + MCInstLower: ret и арифметика — ✅ ВЫПОЛНЕН 2026-12-14 (итог §3.7, решения/отступления — §20; минимальный ISelLowering — вынужденно раньше плана; new-PM подключён; решение по ветвям зафиксировано)
- `PDP11InstrCodeGen.td` (§6.1 п.2, подмножество — режимы r/i):
  rr/ir для MOV/ADD/SUB/CMP/BIS/BIC/BIT; однооперандные
  CLR/INC/DEC/COM/NEG/TST/SWAB (r); PUSH/POP («MOV R,-(SP)» /
  «MOV (SP)+,R» — для прологов E2.6); RET (псевдо → «RTS PC»);
  ADJCALLSTACKDOWN/UP (псевдо; передать их опкоды в базовый
  PDP11GenInstrInfo — сейчас дефолты ~0u); BR/Bcc с операндом-меткой
  MBB; `PDP11ISD::Wrapper` (GlobalAddress/ExternalSymbol/BlockAddress,
  §7.4). Всё isCodeGenOnly=1; PSW-семантика как у канонических
  (Defs=[PSW] — для optimizeCompareInstr на E4).
- **Попутно (появились на E2.2 как fatal-заглушки):** реальный
  copyPhysReg через MOV_rr (MachineVerifier с E2.3 в каждом тесте —
  канонический MOV с isDef вне defs НЕ проходит); расширить
  getInstSizeInBytes и analyzeBranch/insert/remove/reverse на
  CodeGen-only ветви + решить «канонические vs CodeGen-only»
  (isBranch-флаги на канонические defs — фиксация §20 по плану E2.5);
  расширить InstrInfo-размеры для CodeGen-only форм.
- `InstrMapping` «CodeGenToMC» (§6.1 п.3): соответствие
  CodeGen-мнемоника → каноническая MC + подстановка режимов
  (0 reg, 27 imm, 67 symbol) — декларативно.
- `PDP11MCInstLower.{h,cpp}` + AsmPrinter: LowerOperand
  (reg/imm/MCSymbolRefExpr; глобал — режим 67 PC-rel на E2, non-PIC),
  emitFunctionHeader/секции/.globl; печать — готовый InstPrinter E1.
- КРИТЕРИЙ: `define void @f() { ret }` → «rts PC»; селект арифметики
  i16 → ADD/…; round-trip: llc → objdump -d; verify чист.
- Тесты: `CodeGen/PDP11/{ret,arith-i16}.ll`.

### E2.4 — ISelLowering: легализация, константы, load/store i16 —
✅ ВЫПОЛНЕН 2026-12-14 (итог §3.8; решения/отступления — §20: минимальный
SUB/ADD SP-пролог раньше E2.6, форма MOV_im, SUBSP_i/ADDSP_i, PC в
base-слоте cgmem для @#A). Состав по плану: Custom-диагностики
i32/i64 ADD/SUB/CMP «до E3» (ReplaceNodeResults/LowerOperation —
фатально до генерик-расщепления); setBooleanContents §7.6;
GA/ES/BA → Wrapper (продюсеры; SelectAddr сворачивает в @#A/X(R));
load/store i16 → MOV_rm/mr/im через ComplexPattern addr (тройка
cgmem mode,base,disp); спилы MOV_mr/rm (ограничение «≥2 живых»
снято); тесты {load-store,consts,globals-access}.ll — 1117, 0 провалов.

### E2.5 — Ветвления: BR/Bcc + штатный BranchRelaxation —
✅ ВЫПОЛНЕН 2026-12-14 (итог §3.9; решения/отступления — §20:
EmitCMP-своп константы с getSetCCSwappedOperands; ромб SELECT_cg с
безфлаговыми phi-предками — Select16-канон MSP430 НЕПРИГОДЕН
напрямую из-за спиллов fastRA между CMP и Bcc; быстрые случаи
setcc §7.6 отложены на E4; BranchRelaxation БЕЗ relaxInstruction —
условные строит сам проход через reverseBranchCondition +
insertBranch, понадобился учёт байтов в insert/removeBranch).
Состав по плану: BRCOND Expand + BR_CC/SETCC/SELECT_CC Custom →
EmitCMP (TargetCC = опкод Bcc_cg); CMP_rr/ir + BIT_rr/ir
(«cmp(and,0)») + TST_r («cmp(x,0)») паттерны; 14 Bcc-паттернов
ВНУТРИ def (void-узел + ImmLeaf по значению TargetCC); SELECT_cg
(usesCustomInserter); JMP_cg (insertIndirectBranch; канонический
JMP → PDP11MCRel<"JMP",1>; evaluateBranch расширен на JMP —
objdump аннотирует цели); BranchRelaxation в addPreEmitPass ОБЕИХ
пайплайнов (legacy BranchRelaxationPassID — RISCV-канон; new-PM
BranchRelaxationPass() — AMDGPU-канон); isBranchOffsetInRange/
getBranchDestBlock/insertIndirectBranch. Тесты
{branches,branch-relax}.ll — 1119, 0 провалов.

### E2.6 — Вызовы, возвраты, кадр: CallingConv + FrameLowering —
✅ ВЫПОЛНЕН 2026-12-15 (итог §3.10; решения/отступления — §20: парные
«CMP -(SP),-(SP)»/«CMP (SP)+,(SP)+» НЕ используются — модель-зависимый
класс (а) §1.4 п.3 (одиночные TST -(SP)/(SP)+ реализованы); ЕДИНЫЙ
ВОСЬМЕРИЧНЫЙ asm-вывод через новый хук MCAsmInfo::printInt в общем коде
MC (дефолт — десятичный); маска callee-saved на узле вызова по типу
результата вызываемого; musttail диагностируется самой целью — в LLVM 23
общая диагностика удалена; ADDframe (LEA-псевдо) для адреса кадра как
значения). Состав по плану: PDP11CallingConv.td (CC_PDP11/RetCC_PDP11 —
буквально §7.2), LowerFormalArguments/LowerCall/LowerReturn/LowerCallResult/
CanLowerReturn, PDP11MachineFunctionInfo, CALL → JSR (rel 67 / abs 37 /
(Rn)), CALLSEQ (Фаза 1), полный пролог/эпилог (PUSH/POP-CSR, SUB #n с
n=2 → TST -(SP), FP=R5, CFI, naked, eliminateCallFramePseudoInstr,
FRAMEADDR/RETURNADDR/STACKSAVE/STACKRESTORE/DYNAMIC_STACKALLOC). Тесты
{call,args-first,args-stack,frame,naked,musttail}.ll + MC octal-output.s
(+ обновлены ожидания load-store/globals-access/globals.ll и 4 MC-тестов
к восьмеричному выводу); регрессия 1126 — 0 провалов.

### E2.7 — Финализация E2: полный набор тестов + регрессия + фиксация —
✅ ВЫПОЛНЕН 2026-12-15 (итог §3.11; решения/отступления — §20: libcall'ы
функций памяти описаны уже на E2.7 — план считал, что «на E2 libcalls нет»;
исправлен ОБЩИЙ баг LLVM UnreachableBlockElim (перенумерация блоков без
инвалидации SlotIndexes — краш new-PM на -O1/-O2, воспроизводится и на
MSP430); shouldReduceLoadWidth (стековые i8/i1-аргументы читаются словом);
нормализация смещения кадра к диапазону доп. слова; честные отказы для EH и
libcall без реализации). Состав по плану: +10 тестов {i32-diag,
libcalls-mem, eh-diag, switch, cc-csr-by-ret, cpu-flags, frame-large,
unsupported, promote-i8-i1, pointers}; регрессия (9 стандартных путей +
PDP11-тесты инструментов + Triple-юниты + CodeGen MSP430/X86 как проверка
общего фикса) — 0 провалов; сборка пользователя (llc/llvm-mc/llvm-objdump).

**KNOWINGLY-НЕСДЕЛАНО на E2 — чтобы следующие этапы не «открывали» это
заново** (исполняемый перечень честных отказов —
`CodeGen/PDP11/unsupported.ll`; частные границы шагов — §3.7–§3.10):

| Что | Состояние на E2 | Этап-владелец | Решение |
|---|---|---|---|
| i32/i64: ADD/SUB, сравнения (цепочки ADD/ADC, SUB/SBC, пословные CMP) | целевой fatal «до E3»; load/store и передача слов — ЛЕГАЛЬНЫ | E3 | §7.4 |
| and/xor i16 (BIC-BIC, XOR-EIS), mul/div/rem, shl/srl/sra, быстрые случаи setcc/SXT | «Cannot select» | E3 | §8, §9, §7.6 |
| типы i1/i8: trunc/zext/sext, байтовые load/store, memcpy с выравниванием 1 (байтовые пары) | «Cannot select» (промоция, стековые аргументы, signext/zeroext работают) | E3 | §7.4, §7.5 |
| gep с переменным индексом, VLA с i16-элементами, zeroext i8 — аргумент вызова | «Cannot select» (нужны shl/and) | E3 | — |
| RuntimeLibcalls.td: целочисленные, сдвиговые, soft-float имена; libcalls.ll | описаны только memcpy/memmove/memset (E2.7) | E3 | §11 |
| float/double (soft-float) | «unsupported library call operation» | E3; FIS-интринсики — E6 | §11 |
| таблица переходов (br_jt), indirectbr (brind), BlockAddress | «Cannot select» | E3+ (продюсеры JumpTable/ConstantPool), E4 | §12, §9 |
| RMW, автоинкремент/декремент, полные режимы, отложенная косвенность, удаление сравнений, свёртка спилла в операнд, свёртка копии SP перед исходящими аргументами | не реализовано (режимы 0/1/6/27/37/67) | E4 | §9, §10 |
| varargs (va_start/va_arg), хвостовые вызовы, interrupt, релаксация SOB | fatal / обычный вызов | E5 | §7.7–7.9, §12 |
| соглашения о вызове кроме ccc/fastcc | fatal | E6 (по необходимости clang) | §7.2 |
| inline asm с ограничениями (регистры, память), builtins | ошибка AsmParser/AsmPrinter (без операндов — работает) | E6 | §13 |
| Clang: TargetInfo, драйвер, атрибуты | — | E6 | §13 |
| PIC/PIE (относительный 67 для глобал), PIE-данные | только non-PIC (@#A) | E7 | §14.3 |
| lld, compiler-rt (в т.ч. memcpy/memset/memmove — libcall'ы E2.7 рассчитывают на runtime), DWARF-отладка (.loc/.file) | — | E7 | §14, §15 |
| LLDB | — | E8 | §16 |
| исключения C++ (invoke/landingpad/resume) | ВНЕ ОБЪЁМА ТЗ (§14.2) — честный fatal с E2.7; ни на одном этапе не запланировано | — (решение заказчика) | §14.2 |
| кадр > 64К | честный fatal (аппаратный предел) | — | §7.3 |


### Ожидаемые грабли E2 (по урокам §5 и опыту E1; пополнять по ходу)

- llc требует полноценный RETURN-паттерн даже для пустой функции —
  поэтому первый функциональный критерий только в E2.3 (E2.1/E2.2
  проверяются модулем без функций). **ПОДТВЕРЖДЕНО E2.1 в более жёсткой
  форме:** llc на модуле с функциями падает access violation'ом ещё ДО
  ISel — LLVM 23 разыменовывает `STI->getTargetLowering()` в
  ExpandIRInstsPass (§5 п.50); исчезнет с PDP11ISelLowering (E2.4).
- CodeGen обязан слать imm только в −32768..65535 (assert эмиттера
  E1.6 + диагностика парсера): у X(SP) большие смещения кадра дадут
  переполнение — eliminateFrameIndex обязан диагностировать
(report_fatal_error с внятным текстом), как MSP430.
  **ЗАКРЫТО E2.7 (§3.11):** вместо диагностики — приведение смещения к
  диапазону по модулю 2^16 (EA = R + X): от SP смещения и так
  положительные, а для FP-кадра > 32К смещение < −32768 печаталось
  «-102324(R5)» — эмиттер объекта это пропускал, наш ассемблер отвергал
  (поймано только двойной проверкой синтаксиса). Положительные смещения
  больше 65535 — fatal, а не заворачивание (тихо неверный адрес). Кадр >
  64К — fatal пролога.
- BranchRelaxation работает с машинными (CodeGen-only) опкодами ДО
  MCInstLower — relaxInstruction/analyzeBranch обязаны их понимать;
  либо селектировать канонические Bcc сразу — решение зафиксировать.
- SelectionDAG: расщепление i32 генериком без переноса — не дать
  пройти молча (Custom-заглушки E2.4).
- llc `-filetype=asm` обязан собираться нашим же ассемблером (диалект
  MACRO-11: метки/директивы/числа) — **первое несоответствие поймано на
  E2.1: `.short 42` наш лексер читает восьмерично (0x22≠0x2a)**;
  решение формата чисел вывода (восьмеричные данные с диалекта MACRO-11
  или «N.») — E2.6, прогон обязателен; несоответствия — либо в
  AsmPrinter, либо это баг MC-слоя. **ЗАКРЫТО E2.6 (§3.10):** выбран
  единый восьмеричный текст через хук MCAsmInfo::printInt (общий код
  MC); несоответствий в AsmPrinter не оказалось, зато вскрылись ДВА
  краша MC-слоя (assert на «.word 8»; printRegName для .cfi_*).
- CSR-наборы зависят от типа результата: PEI/RegAlloc взаимодействие
  проверить тестами void/i16/i32/i64-результатов уже в E2.6 (i32/i64 —
  RETURN-путь без селекции тела — только return). **ПОДТВЕРЖДЕНО
  E2.6:** сквозная передача i32/i64 (args/return словами R0..R3)
  работает; Маска на узле вызова — getCallPreservedMaskForRetRegs
  (call.ll: MIR + код); CSR callee по размеру результата —
  PDP11RegisterInfo::getCalleeSavedRegs (большой возврат демотируется
  общим кодом к sret — скрытый указатель в R0).
- **ПОДТВЕРЖДЕНО E2.2:** канонические MC-команды НЕ пригодны как цель
  copyPhysReg/спилов — GenOp-приёмник это тройка imm/reg/imm без
  def-слота; MachineVerifier «ругается» на isDef вне defs (MachineVerifier.cpp
  visitMachineOperand). Отсюда fatal-заглушки E2.2: MOV_rr — E2.3,
  MOV_mr/rm — E2.4. Аналогично ВЕТВЯМ: если E2.3 решит селектировать
  канонические Bcc с MBB-операндом — понадобятся isBranch/isTerminator
  на канонических defs (сейчас их нет, analyzeBranch распознаёт по
  опкодам).
- **ПОДТВЕРЖДЕНО E2.2:** сгенерированный GET_REGINFO_TARGET_DESC
  (LLVM 23) содержит devirt-хелпер `static_cast<const
  PDP11FrameLowering*>` — класс FrameLowering обязан существовать
  ПОЛНЫМ типом к первому включению секции; PEI разыменовывает
  getFrameLowering() на любой функции. Оболочка — §5 п.52.
- Reserved-регистр резервируется ВМЕСТЕ с содержащими его парами
  (суперрегистрами): R5 при FP → резервируем и R4_R5, иначе GR32Pair-
  аллокация (E3+) может разрушить FP через «старшую половину» (§5 п.53).
- **ПОДТВЕРЖДЕНО E2.3 (КРИТИЧНО, §5 п.54):** паттерн-«копия»
  `(set RC:$dst, RC:$src)` НЕ ОБЪЯВЛЯТЬ: TableGen генерирует для него
  ветку матчера `OPC_RecordNode; OPC_CheckType; MorphNodeTo` БЕЗ
  проверки opcode/входов — она ловит ЛЮБОЙ не сматченный ранее узел
  (наш `or` сморфился в замкнутый `MOV_rr t5(t5)` до своей BIS_rr-
  ветки; LiveIntervals «Use not jointly dominated by defs»). Копии —
  ТОЛЬКО штатным путём COPY → expandPostRAPseudo → copyPhysReg.
- **ПОДТВЕРЖДЕНО E2.3:** CopyFromReg формального аргумента — от
  VIRTUAL регистра + `MRI.addLiveIn(PhysReg, VReg)` (канон MSP430
  LowerCCCArguments): CopyFromReg(физрег) в эмите даёт «%vreg = COPY
  $phys» (MachineVerifier требует live-in), а CopyFromReg(vreg)
  без addLiveIn — vreg без def и livein дропается EmitLiveInCopies
  («no non-dbg uses») → замкнутые определения. InstrEmitter.cpp:91:
  «Just use the input register directly».
- **ПОДТВЕРЖДЕНО E2.3:** analyzeBranch обязан возвращать «не
  analyzable» на терминатор-не-ветвь (RET): MSP430-канон
  `isUnpredicatedTerminator(*I) → return true`; иначе MachineVerifier
  «MBB exits via unconditional fall-through but ends with a barrier
  instruction» (MachineVerifier.cpp:806) на блоке с RET.
- **ПОДТВЕРЖДЕНО E2.3:** MachineVerifier допускает implicit use/def
  ЗАРЕЗЕРВИРОВАННЫХ регистров («Reserved registers may be used even
  when 'dead'», MachineVerifier.cpp:3123) — Uses=[PSW] на Bcc_cg,
  Defs=[PSW] на арифметике, Defs/Uses=[R6] на ADJCALLSTACK проходят
  без моделирования live-диапазонов флагов.
- **ПОДТВЕРЖДЕНО E2.3:** ≥2 одновременно живых значений при -O0
  (fast RA) → второе назначается в callee-saved (R1..) → PEI вызывает
  storeRegToStackSlot для CSR → честный fatal до E2.4/E2.6: lit-тесты
  селекции обязаны держать ОДНО живое промежуточное значение (rr-
  формы подтверждать MIR-трейсом до появления спилов/прологов).
  **СНЯТО на E2.4:** спилы MOV_mr/rm + минимальный SUB/ADD #n,SP-пролог
  работают (тест globals-access.ll @two); «≥2 живых» больше не
  ограничение тестов.
- **ПОДТВЕРЖДЕНО E2.4 (грабля плана):** критерий «локальные i16 дают
  осмысленный код» НЕДОСТИЖИМ без выделения кадра: eliminateFrameIndex
  считает адрес слота как ObjectOffset+2+StackSize (от ВХОДНОГО SP) —
  без «SUB #n,SP» в прологе все X(SP)-обращения указывают в кадр
  ВЫЗЫВАЮЩЕГО (порча аргументов/данных). Минимальный пролог перенесён
  с E2.6 на E2.4 (SUBSP_i/ADDSP_i); полный §7.3 — по плану на E2.6.
- **ПОДТВЕРЖДЕНО E2.4:** запись КОНСТАНТЫ в память требует отдельной
  формы «MOV #imm,mem» (MOV_im): регистровый слот $src паттерна
  `(store GR16:$src, addr)` НЕ захватывает голый Constant-узел →
  «Cannot select store» (канон MSP430: их MOV16mc). Материализация
  MOV_ir под store НЕ происходит автоматически — у константы нет
  определяющего паттерна. Отдельно: размер MOV_im — 4/6 байт (доп.
  слово #imm у ИСТОЧНИКА + память приёмника) — не забыть в
  getInstSizeInBytes (грабля §5 п.58).
- **ПОДТВЕРЖДЕНО E2.5 (КРИТИЧНО, §5 п.60):** спиллы RegAllocFast
  (MOV_mr — ставит N/Z!) МОГУТ встать МЕЖДУ CMP и Bcc: phi-копии
  (PHIElim → конец блока-предка) fastRA сворачивает в спиллы;
  если phi-предок — блок с CMP (Select16-ромб MSP430: «истина» —
  прямой потомок thisMBB), спилл попадает между CMP/Bcc → ветвь
  читает ЧУЖИЕ флаги (MSP430 спасает флаго-нейтральный MOV — у нас
  MOV ставит флаги!). Обычный if/else безопасен (phi-копии — в
  t/f-блоки IR-CFG; live-out спиллы fastRA якорит после DEF, до
  CMP). РЕШЕНИЕ: оба phi-предка SELECT-ромба — СВЕЖИЕ БЕЗФЛАГОВЫЕ
  блоки. Без-PHI-ромб невозможен: SSA запрещает два def.
- **ПОДТВЕРЖДЕНО E2.5:** штатный BranchRelaxation НЕ вызывает
  relaxInstruction (формулировка плана была эскизом): дальние
  условные строит fixupConditionalBranch через analyzeBranch +
  reverseBranchCondition + insertBranch (наша форма §12 получается
  автоматически), дальние безусловные — fixupUnconditionalBranch →
  insertIndirectBranch (JMP_cg). ЗАТО insertBranch/removeBranch
  ОБЯЗАНЫ вести учёт байтов (*BytesAdded/*BytesRemoved) — assert'ы
  E2.2 «code size not handled» сняты.
- **ПОДТВЕРЖДЕНО E2.5:** своп операндов сравнения при переносе
  константы в ИСТОЧНИК («cmp #imm») — getSetCCSwappedOperands,
  НЕ getSetCCInverse (первая ФЛИПАЕТ аргументы условия, вторая
  НЕГИРУЕТ); нулевые RHS не свопаются — cmp(x,0) забирают
  TST/BIT-паттерны (своп разрушил бы их поддерево). Константа
  каноникализируется DAGCombiner'ом (ult(a,5)→ule(a,4) и т.п.) —
  imm в тестах восьмеричные.
- **ПОДТВЕРЖДЕНО E2.5 (TD-синтаксис, §5 п.59):** паттерн
  void-результата (SDTypeProfile<0,…> + SDNPHasChain) в ВНЕШНЕМ
  Pat<> отвергается «Cannot have void nodes inside of patterns!» —
  только ВНУТРИ def инструкции (как BR_cg с E2.3); фильтр-предикат
  константы — `ImmLeaf<i16, [{ return Imm == PDP11::…; }]>` (не
  «PatLeaf<(i16), …>» — это «type cast», и не imm:$x в pat-параметре
  класса: тип параметра — SDPatternOperator, TableGen строг к
  подклассам).
- **ПОДТВЕРЖДЕНО E2.6 (контракт целевых директив, §5 п.61):** токен-
  ошибка ЛЕКСЕРА (например «8» в восьмеричном режиме) не создаёт
  pending error сама по себе — parsePrimaryExpr просто возвращает true,
  рассчитывая, что токен дойдёт до главного цикла; для целевой директивы
  (PDP11AsmParser::parseDirective) это нарушало assert AsmParser.cpp
  «Failure ⇔ hasPendingError» → краш llvm-mc на «.word 8»/«.blkw 8».
  Правильно: directiveFailure (MCAsmParser::addErrorSuffix("") —
  превращает лексическую ошибку в pending).
- **ПОДТВЕРЖДЕНО E2.6:** MCAsmStreamer::EmitRegisterName зовёт
  InstPrinter::printRegName для регистров в .cfi_* — у цели метод
  ОБЯЗАН быть реализован (базовый — llvm_unreachable «Target should
  implement this»); с ним asm-вывод .cfi_offset идёт именами R0..R5/
  SP/PC (наш парсер .cfi_* принимает имена и DWARF-номера).
- **ПОДТВЕРЖДЕНО E2.6 (§5 п.62):** действие Custom для узлов
  регистрируется ПО ТИПУ ЗНАЧЕНИЯ узла: DYNAMIC_STACKALLOC — MVT::i16
  (результат-указатель), STACKSAVE/STACKRESTORE/VASTART — MVT::Other;
  «не работает» проявляетсяится как «Cannot select» уже ПОСЛЕ легализации.
- **ПОДТВЕРЖДЕНО E2.6:** без паттернов `[(callseq_start timm:$amt1,
  timm:$amt2)]` / `[(callseq_end …)]` на ADJCALLSTACKDOWN/UP селекция
  падает «Cannot select: callseq_end» — псевдо кадра вызова селятся
  как обычные инструкции (узлы SDNode<ISD::CALLSEQ_*>, канон MSP430).
- **ПОДТВЕРЖДЕНО E2.6:** адрес кадра как ЗНАЧЕНИЕ (byval-указатель,
  копия адреса alloca в vreg при -O0, адрес для memcpy) требует
  LEA-псевдо ADDframe (FI, off): eliminateFrameIndex превращает его в
  «mov SP|FP,dst» (+«add #off,dst»); мёртвый ADDframe (адрес сложился
  в load/store через SelectAddr, а копия в регистр не нужна) —
  УДАЛЯТЬ, иначе дописанный «add» оживляет dead-def («Using an
  undefined physical register»). Альтернатива «Custom FrameIndex →
  add(fi,0)» (X86/ARM) не годится: DAGCombiner после легализации
  сворачивает add(fi,0) обратно в fi.
- **ПОДТВЕРЖДЕНО E2.6 (API LLVM 23):** НЕТ isEligibleForTailCallOptimization
  (isTailCall сбрасывает сама цель), НЕТ getFramePoppedByCallee (объем
  ADJCALLSTACKUP — то, что освобождает вызывающий), НЕТ getPointerRegClass,
  невыполненный musttail общий код НЕ диагностирует — иначе он молча
  компилируется обычным вызовом (наша проверка в LowerCall, тест
  musttail.ll); forward-объявления `struct MachineFunctionInfo;` /
  `class BumpPtrAllocator` (typedef!) в заголовке цели ломают override —
  типы уже объявлены через TargetMachine.h, свои не добавлять.
- **ПОДТВЕРЖДЕНО E2.6 (эпилог с FP):** между восстановлениями CSR
  («mov (SP)+,Rn») и «mov (SP)+,R5» стоит .cfi_def_cfa SP,4 — поиск
  первого POP для вставки «add #n,SP» обязан пропускать и CFI-инструкции
  эпилога, иначе освобождение локалов вставляется ПОСЛЕ восстановления
  CSR (стек разрушен: локалы и область исходящих лежат НИЖЕ CSR).
- **ПОДТВЕРЖДЕНО E2.6 (двойная проверка в lit):** встроенный `diff`
  читает файлы в двоичном режиме и принимает `-` (stdin); заголовки
  objdump содержат имя файла — объект пересобирается под ТЕМ ЖЕ именем
  (`llvm-mc -o %t.o %t.s`) и сравнивается `llvm-objdump -d -r` через
  `diff --strip-trailing-cr - %t.dis`; `llvm-readobj -x .eh_frame` —
  для сверки CFI. Инструменты — только llc/llvm-mc/llvm-objdump (+readobj
  в одном тесте): в сборке пользователя может не быть objcopy.
- **ПОДТВЕРЖДЕНО E2.7 (КРИТИЧНО, §5 п.65):** libcall'ы возникают уже на
  минимальном CodeGen (копия агрегата больше 16 байт — порог инлайна);
  без целевой записи в RuntimeLibcalls.td реализация libcall'а приходит с
  ПУСТЫМ именем (nullptr), а не как Unsupported с диагностикой → AV в
  LowerCall. Любой этап, добавляющий libcall (E3: сдвиги/деление; E6:
  FIS), начинается с записи в PDP11SystemLibrary.
- **ПОДТВЕРЖДЕНО E2.7 (общий баг LLVM, §5 п.66):** тесты только на -O0
  (или -O2 в legacy) скрывали краш new-PM на -O1/-O2
  (UnreachableBlockElim: RenumberBlocks без инвалидации SlotIndexes).
  Каждый новый CodeGen-тест — с RUN-строками -O2 в ОБОИХ пайплайнах.
- **ПОДТВЕРЖДЕНО E2.7 (§5 п.67):** «Cannot select: load (s8)» на
  СТЕКОВОМ i8/i1-аргументе — не байтовая операция в IR, а сужение «trunc
  (load i16)» DAGCombiner'ом до легализации; цели без байтовых загрузок
  обязаны переопределить shouldReduceLoadWidth.
- **ПОДТВЕРЖДЕНО E2.7 (§5 п.69):** EH-инструкции при отсутствии
  EH-регистров дают мусорный MIR МОЛЧА (в Release без верификатора) —
  честный отказ в runOnMachineFunction ISel по наличию
  invoke/landingpad/catchswitch/funclet.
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
21. Сборка `llc` сейчас УПАДЁТ (нет `LLVMInitializePDP11Target`) — до E2 не пересобирать.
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
---

## 6. Управление сессии

- Файлы-репро и скрипты: `F:\etc\temp\opencode\` (pdp11-e1*.s/.o, t3–t5.s/.o,
  far-fwd-br/far-fwd-bcc/far-bwd/bnd127/bnd128/sob-fwd/odd.s+o, oct-smoke/
  radix-smoke/invalid-smoke/hexdot/dat/w.s+o, lsb1/lsb2/lsb5/lsb-e1..e7/
  lsb-min/w2/w3/tchk/ch1/ch2/nrm/nrm2/cb-chk/msp-l/x-smoke/msp-smoke.s+o,
  inv-*.txt/lit-*.log, md-warn*/md-err*/md-ok/immr/mdw/md-multi.s+o+txt,
  fbuild.cmd, cfg-check.cmd; E1.7: `e17\` — ins-*.s, addr-modes.s,
  disbase/disbr/disfeat.s+o, rel-const*/neg/brglob/relocs/relax*.s+o+txt,
  dis-* / featbare / unk*.txt, pdp11*.txt(.raw), gen-логи). Временные —
  можно чистить, кроме скриптов.
- **Репро-файлы E1.1–E1.3 писались ДО восьмеричного лексера**: числа в них
  теперь читаются восьмерично (значения изменились — это норма диалекта,
  не баг). Канонические проверки E1.4–E1.7 — в lit-тестах.
- Контрольная сборка переконфигурирована (cfg-check.cmd): цели
  X86;MSP430 + PDP11 (для обязательной регрессии ТЗ). В bin добавлены
  llvm-ml64 (symlink-цель), пересобранные llvm-mc + LLVMMCParser, а на
  E2.1 — llc, opt, llvm-dis (последние два — для llc-зависимых
  CodeGen-тестов X86 и будущих тестов E2).
- `PDP11.md` §20 — записи об E1.4–E1.7, E2.1, E2.2 и E2.3; README
  таргета — «E2.3 завершён» (раздел «Временные механизмы E0» удалён
  вместе с самими механизмами).
- **Репро E2.1**: `F:\etc\temp\opencode\pdp11-e21-globals.{ll,o,s}`,
  pdp11-e21-globals-feat.o (e_flags 0xF), pdp11-e21-rt.o (round-trip
  через llvm-mc — ловит восьмеричное чтение «.short 42», см. §4
  грабли), pdp11-e21-func.ll (llc на функции — крэш ExpandIRInsts,
  см. §5 п.50), pdp11-e21-{hdr,syms}.txt,
  pdp11-e21-regression{,2}.log (1112 тестов), префлайт-генерации
  pdp11-e21-preflight-*.inc.
- **Репро E2.2**: `F:\etc\temp\opencode\pdp11-e22-build{,2}.log`
  (сборка; в первом — итерации фиксов C2027/C2039 enum+полных типов),
  pdp11-e22-func.ll (llc на функции — прежний крэш ExpandIRInsts,
  тот же адрес кадра: машинный слой его не меняет),
  pdp11-e22-regression.log (1112 тестов, 0 провалов); префлайт enum —
  читать `pdp11-cmake-check\lib\Target\PDP11\
  PDP11GenRegisterInfoEnums.inc` (PSW=1, R0..R7=2..9,
  R0_R1/R2_R3/R4_R5=10..12) и CSR-строки в
  PDP11GenRegisterInfoTargetDesc.inc (350–360).
- **Репро E2.3**: `F:\etc\temp\opencode\pdp11-e23-{ret,arith,arith1,
  addi,orself,limits}.ll` (эволюция критериев; arith1 — финальные
  одно-живое-значение функции для теста; orself — MIR-трейс
  ADD_ir+BIS_rr и ГРАБЛЯ всесъедающего паттерна-копии до её удаления,
  limits — честные «Cannot select» br_cc/GlobalAddress),
  pdp11-e23-arith1.o (obj round-trip), pdp11-e23-preflight.log +
  инспекция PDP11GenInstrInfo.inc:2250-2310 (CodeGenToMC, 39 строк) и
  PDP11GenDAGISel.inc (паттерны/ветки матчера), pdp11-e23-build{,2,3,
  4}.log (сборка; итерации: лямбда-capture C3493, enum-секции
  C2039/C2065 в новых TU), pdp11-e23-lit-new.log (3 теста),
  pdp11-e23-regression.log (1114, 0 провалов). Трейс матча:
  `llc -debug-only=isel -stop-after=finalize-isel`.
- **Репро E2.4**: `F:\etc\temp\opencode\e24-survey.ll` (разведка ДО
  правок — базовые линии честных отказов E2.3) и e24-{load-g16,
  load-local,load-g8,store-g8,ga-addr,add-i32,add-i32b,add-i32v,
  cmp-i32,cmp-i32v}.{ll,s} (эволюция: i8-память остаётся честным
  «Cannot select» — НЕ превращается в слово; i32/64 — диагностики
  «до E3»), e24-local-o0.ll (локалы -O0 — полный FI-путь), e24-csr.ll
  (два живых → CSR-спил; первая итерация поймала граблю RC=GR16 от
  CSR-пути — §5 п.58а), e24-edges.ll (MOV_im/@R0/@#1000/ptr-аргумент),
  e24-consts.ll (граничные imm), e24-load-store.ll/.s/.o и
  e24-globals-access.ll/.s/.o (черновики-источники тестов + байты),
  e24-load-g16.{s,o,mir} (MIR-тройка MOV_rm 3,$r7,@g16),
  pdp11-e24-regression.log (1117, 0 провалов).
- **Репро E2.5**: `F:\etc\temp\opencode\` — e25-brcond.ll (MSP430
  `cmp/jge` — эмпирика порядка легализации: пользователи раньше
  операндов), e25-brcond-pdp.ll/.s (первая условная ветвь PDP-11),
  e25-smoke.ll/.s/.s2 (setcc-ромб/select/BIT/TST/while — эволюция),
  e25-andor.ll/.s (&&/||, TST-случай), e25-eqz.ll/.s (`tst R0;
  bne/beq` — паттерн TST работает), e25-const.ll/.s/.mir (грабля
  свопа: ult(a,5)→ule(a,4), сначала getSetCCInverse — НЕВЕРНО,
  правильно getSetCCSwappedOperands), e25-relax.ll/.s/.mir/.o
  (дальняя условная «ble+jmp» + задняя грань JMP_cg; MIR после
  branch-relaxation: JMP_cg %bb.2 / JMP_cg %bb.1), e25-jmpmin.s/.o
  (минимальный jmp: цель печать ВОСЬМЕРИЧНО — «jmp 30₈»=0x18, ловушка
  диагностики), e25-press.ll/.s (6 live-volatile через ветвь —
  спиллы ДО cmp: обычный if/else безопасен), e25-phisel.ll/.s
  (phi-слияние: копии в t/f-блоках, не в CMP-блоке), e25-lifethru.ll
  (спилл live-out сразу после DEF), e25-mspsel.ll (SPILL у самого
  MSP430 между cmp/jeq — доказательство, что их спасает только
  флаго-нейтральный MOV), e25-postfastra.mir (спилл с
  implicit-def $psw МЕЖДУ CMP_ir и BEQ_cg — улика грабли §5 п.60),
  e25-branches2.s (сравнение до/после перестройки ромба),
  e25-relax2.o (round-trip с аннотациями после расширения
  evaluateBranch), pdp11-e25-regression.log (1119, 0 провалов),
  pdp11-e25-build{,2}.log (0 предупреждений MSVC).
- **Репро E2.6**: `F:\etc\temp\opencode\` — e26-call1.ll/.s (первый
  рабочий вызов: caller/callee/v/cext/cind — эволюция), e26-data.ll/.s
  (грабля чисел: данные `.short 8/9/16` НЕ собирались — исходная
  улика; e26-data-{llc,mc}.o — побайтное совпадение после хука),
  e26-jsr.s/.o (формы JSR + краш printRegName в .cfi_*),
  e26-out{,2}.{s,o} (восьмеричный asm-вывод llvm-mc и его повторная
  сборка: 508 = 508 байт, CIE с def_cfa r6,2), e26-lex.s/e26-lex.s
  (краш «.short 8» — assert AsmParser.cpp:1942; после фикса —
  диагностики), e26-survey1.ll (разведка ABI: many/va/byval/sret/
  id32/id64/sum32), e26-call-ir.ll/.s (call.ll до оформления),
  e26-frame-ir.ll/.s (frame.ll до оформления), e26-mask.ll (MIR масок
  csr_pdp11_ret32/ret16: `-stop-after=finalize-isel`), e26-fl.ll/.o
  (дальняя задняя грань с вызовом: 60 add — blt, 125 — jmp),
  e26-t.ps1/e26-b-*.txt (построчный прогон одиночных функций: fp/
  fp2/vla/vla2/ssave/naked/multiret/earlyret/nested/tail/sext8/
  zext8/faddr/bigret/ret2/constcallee/indarg/fastcc),
  e26-rt\ (двойная проверка всех 13 модулей на -O0/-O2: объекты
  байт-в-байт), e26-lit*.log, e26-build{,1..12,final}.log (0
  предупреждений MSVC), pdp11-e26-regression.log (1126, 0 провалов);
  скрипты правок: repl.ps1/range-repl.ps1/replines.ps1/e26-patch.ps1
  (UTF-8-безопасная замена по якорю — edit-инструмент спотыкается на
  многострочных кириллических фрагментах), e26-lit.ps1/e26-t.ps1.
- **Репро E2.7**: `F:\etc\temp\opencode\` — e27-probes\ (p01–p21, a01–a49,
  b01–b15, c01–c07, d01–d05: разведка покрытия §17; исходные краши
  memcpy/invoke/байтового аргумента), e27-probes\show\ (sw3.ll —
  исходник краха new-PM -O2; sw3-*-all.txt — дампы -print-after-all по
  проходам; sw3-*.mir — -stop-after=<проход>; lldb*.txt/.out — сессии
  LLDB; frhi*/csr*/mem*/pr*/pt* — черновики тестов), e27-llc.ps1
  (Show-Asm/Show-Err — llc на IR-тексте), e27-lit.ps1 (одиночный lit),
  e27-spec-*.txt, e27-st-*.txt и e27-state-assemble.ps1 (блоки и сборка
  фиксаций STATE), e27-readme.md (+ e27-readme-fix.ps1),
  e27-journal-row.txt, e27-user-replay.ps1 (повтор RUN-строк
  CodeGen/PDP11 + побайтное сравнение с контролем) и
  e27-user-replay-dir.ps1 (любой lit-каталог/файл) — стенд проверки
  чужой сборки, e27-build-{1,2,3,4,final,profdata,5}.log (0
  предупреждений MSVC; e27-build-dbg.log — с временной инструментацией
  LiveRangeCalc.cpp, откаченной `git checkout`), e27-user-build{,-2,-3,-4}.log
  (сборка пользователя: 575 + 3 + 33 + 4 шага, 0 ошибок; единственное
  предупреждение clang — неиспользуемый захват `this` в
  PDP11MCInstLower.cpp — исправлен), e27-codegen.log (24/24),
  pdp11-e27-regression.log (расширенный прогон, 6789) и
  pdp11-e27-regression-9.log (стандартные 9 путей, 1136).
- **Проверка сборки пользователя (CLion: Debug + assertions, clang64,
  общие библиотеки; критерий E2.7):** `llc -version` → pdp11; повтор всех
  RUN-строк бинарниками пользователя (стенд выше; FileCheck/not/
  split-file/diff — инфраструктура контроля): CodeGen/PDP11 213/213,
  MC/PDP11 50/50, MC/Disassembler/PDP11 5/5, PDP11-тесты инструментов
  11/11 (objdump; readobj — заголовок/e_flags, релокации,
  file-header-machine-types; dwarfdump; symbolizer; ar; nm; objcopy;
  size; obj2yaml); двойная проверка синтаксиса внутри сборки — 92/92
  варианта байт-в-байт; с контрольной сборкой побайтно совпадают 74 из 76
  asm/объектов — расхождение только в call.ll на -O2 (farloop: цепочка из
  125 независимых «add R2,R0»): общий планировщик ставит «mov SP,R4; mov
  #3,@R4» на 2-ю позицию цепочки в Release/MSVC и на 10-ю в Debug/clang64;
  внутри каждой сборки детерминировано (6 запусков, оба пайплайна
  одинаково), оба порядка корректны, тест проходит в обеих — «байт-в-байт»
  между РАЗНЫМИ по конфигурации сборками для -O2 не обещать (для -O0 —
  выполняется). Ни один assert сборки пользователя во всех прогонах не
  сработал.
- **Git**: этапы E0–E1.7 и E2.1–E2.6 закоммичены пользователем поэтапно
  (E0: 8ecca1f9b8bd, 7ff18d995ca6, ab4937f9a2f1, 558038307c35,
  c2e910206868; E2.1 16722db8a3da, E2.2 6c3f989a6ee5, E2.3
  2f7fca3c9c0f, E2.4 37e9bde6a965, E2.5 c05d87cd85e0, E2.6
  94ac446a078a). **E2.7 ожидает коммита пользователем.** ОБЩИЙ код LLVM —
  2 файла: llvm/include/llvm/IR/RuntimeLibcalls.td (запись
  PDP11SystemLibrary — memcpy/memmove/memset) и
  llvm/lib/CodeGen/UnreachableBlockElim.cpp (исправление общего бага
  перенумерации блоков — кандидат в upstream). Цель — правки:
  PDP11ISelLowering{.h,.cpp} (защита libcall, shouldReduceLoadWidth),
  PDP11ISelDAGToDAG.cpp (отказ для EH), PDP11RegisterInfo.cpp
  (нормализация смещения кадра), PDP11MCInstLower.cpp (неиспользуемый
  захват лямбды — предупреждение clang). Тесты — новые:
  CodeGen/PDP11/{i32-diag,libcalls-mem,eh-diag,switch,cc-csr-by-ret,
  cpu-flags,frame-large,unsupported,promote-i8-i1,pointers}.ll;
  существующие не менялись. Фиксации — PDP11-STATE.md, PDP11.md §20, README
  таргета. Пользовательская сборка (CLion): из-за RuntimeLibcalls.td
  пересобирается почти всё (575 шагов); цели из §1 строить ВМЕСТЕ с
  инструментами (llvm-readobj llvm-readelf llvm-nm llvm-size llvm-objcopy
  llvm-strip llvm-ar llvm-dwarfdump llvm-symbolizer obj2yaml yaml2obj opt
  FileCheck not count split-file) — частичная сборка оставляет старые exe с
  пересобранными DLL (llvm-dwarfdump падал 0xC0000139, пока его не
  пересцепили).
