# PDP11-STATE.md — рабочий статус бэкенда PDP-11 (контрольная точка)

> Этот файл — **операционный статус** для продолжения работы после сжатия контекста
> или в новом чате. ТЗ и проектные решения — в `PDP11.md` (единый источник истины,
> журнал решений §20). Исходная постановка — `PDPTASK.md`.
>
> Контрольная точка обновлена: **2026-12-14 — E1.7 завершён, ЭТАП E1
> ЗАВЕРШЁН ПОЛНОСТЬЮ** (полный lit-набор MC/PDP11 28 тестов +
> Disassembler/PDP11 4; попутно закрыты 3 реальных бага: сырые
> константы в PC-относительных формах, контракт Size дизассемблера
> (краш objdump/рассинх), унарный минус в операндах).
> Следующий шаг — E2 (CodeGen минимальный: TargetMachine, llc).

---

## 1. Среда сборки и проверки (точные команды)

**Рабочее дерево:** `D:\dev\llvm\llvm-aipdp-11` (LLVM 23.1.7, монорепо, git).

**Основная сборка (пользователя, CLion):** `D:\dev\llvm\llvm-aipdp11-debug`
- тулчейн: msys2 clang64 (`E:\etc\msys2\clang64\bin\c++.exe`), `BUILD_SHARED_LIBS=ON`
- тесты ВЫКЛЮЧЕНЫ (`LLVM_INCLUDE_TESTS=OFF`, `LLVM_BUILD_TESTS=OFF`)
- цели: `AVR;Sparc;XCore;X86;Mips;SystemZ` + экспериментальная `PDP11`
- проекты: `llvm;clang;lld`
- python: `E:\etc\miniconda3\envs\llvm-pdp11\python.exe`

Сборка целей (обязательно с PATH, иначе DLL-ошибки `0xC0000135`):
```powershell
$env:PATH = "E:\etc\msys2\clang64\bin;D:\dev\llvm\llvm-aipdp11-debug\bin;$env:PATH"
& "C:\Users\psk\AppData\Local\Programs\CLion\plugins\cmake\bin\cmake\win\x64\bin\cmake.exe" `
  --build D:\dev\llvm\llvm-aipdp11-debug --target LLVMPDP11Desc LLVMPDP11AsmParser LLVMPDP11Disassembler llvm-mc llvm-objdump -j 26
```
**Запуск инструментов — ТОЛЬКО полными путями** из `D:\dev\llvm\llvm-aipdp11-debug\bin`
(в PATH msys2 есть СВОИ llvm-mc/llvm-readobj — задавят наши!).

**Контрольная сборка для lit/юнит-тестов:** `F:\etc\temp\opencode\pdp11-cmake-check`
- MSVC+Ninja, тесты ВКЛ, python = miniconda env `llvm-pdp11` (CLion-lldb-питон НЕ годится для lit)
- скрипты: `F:\etc\temp\opencode\fbuild.cmd [цели...]` (vcvars64 + cmake), `cfg-check.cmd`
- прогон тестов: `F:\etc\temp\opencode\pdp11-cmake-check\bin\llvm-lit.cmd -sv <пути к .test>`

**ГРАБЛИ:**
1. После правки `PDP11BaseInfo.h` ninja НЕ пересобирает зависимые TU (кривые depfiles
   после моих sed-правок) — принудительно обновляй mtime всех .cpp, включающих заголовок:
   `(Get-Item <файл>).LastWriteTime = Get-Date`.
2. В PowerShell `-replace` с `` `n `` внутри ОДИНАРНЫХ кавычек вставляет литерал «`n» —
   использовать только edit-tool или двойные кавычки.
3. Русские комментарии в исходниках при просмотре через некоторые утилиты отображаются
   кракозябрами (кодировка UTF-8 без BOM) — это норма, файлы валидны.

---

## 2. E0 — ЗАВЕРШЁН (все критерии выполнены)

- `llc -version` → `pdp11 - PDP-11 [experimental]`; юнит-тесты Triple 29/29;
  10 lit-тестов инструментов (readobj×2, objdump, nm, size, objcopy+strip, ar,
  dwarfdump, symbolizer, obj2yaml) — все PASS в контрольной сборке.
- Временные механизмы E0: зонтичная библиотека `LLVMPDP11` (якорь `PDP11.cpp`) и
  `include_directories(BEFORE…)` в корне цели — удалить на E2 (описано в README.md
  таргета и журнале §20).
- **ВАЖНО (переходное состояние E1):** заглушка `LLVMInitializePDP11Target` (TargetMachine)
  УДАЛЕНА из `TargetInfo/PDP11TargetInfo.cpp` при переходе на E1; реальная появится только
  в E2 (`PDP11TargetMachine.cpp`). **Пересборка `llc` СЕЙЧАС УПАДЁТ на отсутствующем
  символе** — это ожидаемо; `llvm-mc`/`llvm-objdump` собираются и работают.

---

## 3. E1 — ТЕКУЩИЙ СТАТУС (E1.1–E1.7 ЗАВЕРШЕНЫ: ЭТАП E1 ГОТОВ, 2026-12-14)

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
assert диапазона доп. слова), `PDP11AsmBackend.cpp` (fixups, релаксация через fixupNeedsRelaxationAdvanced),
`PDP11ELFObjectWriter.{h,cpp}` (MCELFObjectTargetWriter→R_PDP11_*), `PDP11ELFStreamer.cpp`
(e_flags по features), `PDP11MCTargetDesc.{h,cpp}` (регистрация + MCInstrAnalysis).

AsmParser/: `PDP11AsmParser.cpp` — полностью ручной парсер, все 12 форм §1.2,
feature-гейтинг с сообщением «instruction requires: <feature>», директивы
.blkw/.blkb/.even/.word/.short/.byte/.radix (E1.4), локальные метки «n$»
(§18, E1.5): isLabel-перехват, цепочки «n$: n$: nop», блоки
(onLabelParsed/секции/.enabl/.dsabl lsb/onEndOfFile), приватные символы
`.Lpdp11$<блок>$<n>`; восьмеричный лексинг MACRO-11 включён по умолчанию,
выключение `-pdp11-asm-octal=false` (E1.4); модель-зависимые формы —
предупреждения (а)–(д)/ошибка (е) через PDP11MCChecks, отключение
`-pdp11-warn-model-dependent=false`, проверка диапазона константных доп. слов,
цели Bcc/SOB — только режим 67 (E1.6). Disassembler/: `PDP11Disassembler.cpp` — таблицы TableGen + DecodeGenOpSrc/Dst,
DecodeBrTarget/SOBTarget (создают MCConstantExpr абсолютного адреса), DecodeGR16RegisterClass;
размер = 2×(счётчик потреблённых слов).

CMakeLists: корневой (tablegen: AsmWriter/Disassembler/InstrInfo/MCCodeEmitter/
RegisterInfo/Subtarget — БЕЗ asm-matcher и dag-isel), MCTargetDesc (BinaryFormat, MC, Support),
AsmParser (CodeGenTypes, MC, MCParser, …), Disassembler (**обязателен компонент MCDisassembler**).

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

### 3.3 Баг №1 — ЗАКРЫТ (2026-12-13), корневые причины

1. **`applyFixup` писал в `Data[Fixup.getOffset()+i]`** — а в LLVM 23 вызывающий
   (`MCAssembler::evaluateFixup`, строки 763-785 MCAssembler.cpp) передаёт `Data`,
   УЖЕ указывающий на место фиксации: `Contents.data()+Offset` для фиксированной
   части фрагмента и `VarContents.data()+(Offset-FixedSize)` для переменной
   (релаксируемые инструкции). Правильно — `Data[i]` (как MSP430). Двойное
   смещение писало мимо (t4: br не применился; порча xor-слова: чужая pc16-запись
   по удвоенному смещению).
2. **После `maybeAddReloc` (неразрешённая фиксация) НЕЛЬЗЯ применять
   `adjustFixupValue`**: `recordRelocation` выставляет Value=FixedValue
   (для RELA — 0, ELFObjectWriter.cpp:1380), адденд уходит в релокацию. Я делал
   adjust по обнулённому значению → мусор `fe ff` в полях. Правильно: ранний
   возврат при `!IsResolved`.
3. Не-баги, объяснённые попутно: ветвь на `.global`-символ релаксирует
   (`isSymbolRefDifferenceFullyResolvedImpl` для PCRel требует STB_LOCAL —
   консервативность как у M68k); pc16 на глобальный символ → релокация вместо
   записи (поле 00 00) — корректный RELA.

### 3.4 Прочие хвосты

- ~~Печать целей десятично~~ — **исправлено**: `printConstOrExpr` печатает
  MCConstantExpr восьмерично (InstPrinter).
- ~~`mfps @#170000` молча усекается~~ — **закрыто в E1.4**: с восьмеричным
  лексером число = 0o170000 = 61440, влезает в слово (проверено: `00 f0`).
  Диагностику переполнения imm всё равно добавить в E1.6 (emitExtWord).

### 3.5 E1.4 — восьмеричный лексер MACRO-11 (ЗАВЕРШЁН 2026-12-13)

Реализация (PDP11.md §6.3, §0 п.5):
- `AsmLexer`: флаг `LexMacro11Integers` + `Macro11Radix` (8/10). В `LexDigit`
  новая первая ветка: «голые» цифры — по текущему radix (8 по умолчанию);
  «N.» — всегда десятичное (точка потребляется в токен, цифра после точки —
  ошибка); `0x`/`0X` — hex (без дробной части; точка после hex-цифр —
  ошибка с понятной диагностикой); 8/9 при восьмеричном radix — ошибка
  с подсказкой «добавьте точку». Остальные таргеты ветку не проходят
  (флаг не выставлен) — их пути в LexDigit не изменены.
- Включение: `PDP11AsmParser` в конструкторе; выключение глобальной опцией
  `cl::opt` `-pdp11-asm-octal=false` (llvm-mc принимает её НАПРЯМУЮ — `-mllvm`
  у llvm-mc нет; для llc/clang будет через `-mllvm`).
- `.radix 8|10` — в целевом `parseDirective` (НЕ в общем парсере — см. §20):
  аргумент всегда читается ДЕСЯТИЧНЫМ текстом токена (иначе «.radix 10»
  при восьмеричном режиме означало бы 8); допустимы только 8 и 10;
  при выключенном `-pdp11-asm-octal=false` — ошибка.
- Попутно закрыты два скрытых бага E1.1:
  1) имена директив в `parseDirective` сравнивались БЕЗ ведущей точки
     («blkw»), а токен приходит «.blkw» — `.blkw/.blkb/.even` никогда
     не совпадали (сравнение теперь «.blkw», как у MSP430 «.long»);
  2) `.word`/`.short` — НЕ generic-директивы LLVM (их разбирает таргет,
     как в MSP430; `.byte` — generic) — добавлены списки значений через
     `parseMany`+`emitValue`.
- Тесты: `MC/PDP11/octal.s`, `radix.s`, `octal-invalid.s`,
  `octal-disabled.s` — 4/4 PASS (контрольная сборка).
- Регрессия (контрольная сборка, ПОСЛЕ добавления MSP430 в конфиг):
  MC/X86 687/697 (10 падений — все «llc: command not found», окружение),
  tools/llvm-ml (MasmParser) 21/21, MC/MSP430 — все, MC/AsmParser — все
  кроме 6 llc-зависимых. Ручные smoke: x86 ATT (10/010/0x10/0b101) и
  llvm-ml (0ABCh/777o/576t) — значения точные.
- Известные падения контрольной сборки, НЕ связанные с PDP11 (llc не
  собирается до E2 — отсутствует LLVMInitializePDP11Target): 6 шт в
  MC/AsmParser, 10 шт в MC/X86; после E2 пересобрать llc и убрать этот
  пункт.

### 3.6 E1.5 — локальные метки MACRO-11 «n$» (ЗАВЕРШЁН 2026-12-13)

Реализация (PDP11.md §18):
- Лексер (`AsmLexer.cpp`, ВЕТКА ТОЛЬКО при LexMacro11Integers): `[0-9]+$`
  → Identifier «N$» (проверка ПОСЛЕ чтения цифр, ДО маркера точки «.»);
  слипшийся «10$x» — ошибка лексера с полной цепочкой в тексте.
  Номер — всегда ДЕСЯТИЧНЫЙ текст (§18, урок §5.32), диапазон 1..65535
  проверяет парсер. «n$» — часть диалекта: при
  `-pdp11-asm-octal=false` не лексируется (цифры → число, «$» → мусор).
- Определение «n$:»: хук `isLabel()` возвращает false для «n$» — иначе
  общий parseSymbol создал бы НЕприватный символ «10$» (попал бы в
  ELF symtab; переименовать нельзя — MCSymbol::rename в LLVM 23 НЕТ).
  parseInstruction разбирает цепочку «10$: 20$: nop» (метки + мнемоника
  на одной строке) и передаёт маркеры k_LocalLabel;
  matchAndEmitInstruction эмитит `emitLabel(.Lpdp11$<блок>$<n>)` со
  сдвигом базы операндов. Директива после метки на той же строке —
  диагностика «перенесите на новую строку» (зафиксировано в §20).
- Ссылки («BNE 10$», «MOV #10$,R0», «.word 10$», цели Bcc/SOB/JMP):
  перехват `parseLSBAwareExpression` в parseGenOp (все 5 точек),
  parseExprOperand и .word/.short/.byte — до общего parseExpression
  (общий код создал бы неприватный «10$»; хук parsePrimaryExpr LLVM
  для ведущего операнда НЕ вызывает).
- Блоки (§18): обычная метка рвёт — хук onLabelParsed (имена с «.» и
  temporary/directional «1:» — НЕ рвут); смена секции — parseDirective
  (.text/.data/.section/.bss/.pushsection/.popsection → closeLSBBlock()
  + NoMatch); `.enabl lsb`/`.dsabl lsb` — обе закрывают блок,
  .enabl lsb до .dsabl — метки не рвут (направление — ПО БУКВЕ §18,
  исторический MACRO-11 инвертирует пару — см. §20); конец файла —
  onEndOfFile. Незакрытые ссылки при закрытии — ошибка с позицией
  первой; повторное определение в блоке — ошибка.
- **Попутно закрыт пробел E1.1 писателя**: `.word 10$` рождает
  generic-фиксацию FK_Data_2 (не-PCRel символьные фиксации LLVM НЕ
  резолвит на месте — только absolute) → писатель падал «неизвестный
  вид». Канон LLVM (проверен на MSP430): релокация пишется НА СЕКЦИЮ
  (addend = смещение), temp-символы в symtab НЕ попадают. Добавлены:
  FK_Data_1→R_PDP11_8, FK_Data_2→R_PDP11_16, FK_Data_4→R_PDP11_32
  (PDP11ELFObjectWriter) + страховочные кейсы в adjustFixupValue.
  ВАЖНО СЛЕДСТВИЕ: «.word 10$»/«#10$» всегда дают релокацию на секцию
  (поле 00 00, адденд в .rela) — как у MSP430/X86, так и должно быть.
- **Найден и закрыт UB-баг**: createTok(InstrName.lower(), …) хранил
  StringRef во временном std::string (clang-сборка «работала», MSVC
  давал «неизвестная мнемоника») — теперь передаётся StringRef из
  буфера лексера (lowercase делает matchMnemonicOpcode).
- Тесты: `MC/PDP11/{local-labels,local-labels-invalid,
  local-labels-octal-off,local-labels-relax}.s` — MC/PDP11 8/8 PASS.
- Регрессия: MC/X86 687/697, MC/MSP430 — все, tools/llvm-ml 21/21,
  MC/AsmParser — все кроме 6 llc-зависимых; ручные smoke x86
  ($10/$10$+2/0x10) и msp430 — без изменений. Ручные прогоны n$:
  блоки/секции/.enabl/.dsabl/010$-нормализация/самоссылка/цепочка
  «10$: 20$: nop»/релаксация BRCC_FAR через границу — все верны.
- Отложено (зафиксировано в §20): «каждая вставка inline asm —
  отдельный блок» — реализуемо только на AsmPrinter-уровне (E3+),
  на MC-уровне вставок нет; макросы (.macro) с «n$» в теле при
  множественных вызовах дают повторное определение (MACRO-11
  перенумеровывает; при необходимости — счётчик блоков на
  инстанциацию).

### 3.7 E1.6 — модель-зависимые формы + диагностика imm (ЗАВЕРШЁН 2026-12-13)

Реализация (PDP11.md §1.4 п.3, §9.3 п.3; §3.4):
- **Единый предикат** `PDP11MCChecks::findModelDependent(MCInst,
  MCInstrDesc, Finds)` — новый заголовок
  `MCTargetDesc/PDP11MCChecks.h`, определение в
  PDP11MCTargetDesc.cpp (добавлен GET_INSTRINFO_ENUM). Возвращает
  маску MD_* ((а)–(е)) + по элементу на форму: «виновный» регистр
  и ПОРЯДКОВЫЙ НОМЕР операнда (для позиции диагностики). Удобная
  форма `isModelDependent(MI, Desc)` — для будущих проверок CodeGen
  и тестов (§9.3 п.3). Дизассемблер формы печатает как есть —
  проверено (objdump без замечаний).
- **(а)–(д) — предупреждения** в позиции соответствующего операнда
  (`getParser().Warning`), отключение глобальной опцией
  `-pdp11-warn-model-dependent=false` (llvm-mc — напрямую;
  для llc/clang — через -mllvm, доступно после E2). Не более одного
  предупреждения на форму; одна инструкция может дать несколько
  (проверено: «mov pc,-(pc)» → (д)+(а)+(в)).
- **(е) JMP Rn / JSR R,Rn — жёсткая ошибка** (аварийное
  прерывание), опцией НЕ отключается (тест OPTOFF).
- **Интерпретация** (зафиксирована в §20): формы «#»/«@#»
  (режимы 2/3 с PC) НЕ считаются «настоящим» авто± и в (а)/(б)/(г) —
  исключение уже сформулировано в (д); иначе «MOV PC,@#A»
  (пример из (в)) ложно попадал бы и в (а). Пары MUL/DIV/ASHC —
  R:R+1 при ЧЁТНОМ ведущем (ASH — одиночный).
- **Переполнение imm (хвост §3.4)**: константные доп. слова вне
  −32768..65535 — ошибка парсера `checkExtWordRange` (все 5 форм
  операнда: #, @#, X(Rn), @A/@X(Rn), A); ранее усекались молча.
  Плюс страховочный assert в emitExtWord (CodeGen-путь, E2+).
- **Попутно закрыт баг парсера**: цели Bcc/SOB разбирались любой
  формой GenOp с МОЛЧАЛИВОЙ потерей модификатора («br 10(R0)»
  собирался как переход на адрес 10₈!). Теперь — только голое
  выражение (режим 67; проверка И режима, И базы: режимы 6/7 у
  X(Rn) и A кодируются ОДИНАКОВО — различие только в регистре PC,
  см. урок §5.39). (б)-SOB тем самым вакуумен: цель смещения базы
  не имеет.
- `getFormat(Desc)` в PDP11BaseInfo.h — определён (был мёртвой
  декларацией); добавлены именованные `SPRegIdx`/`PCRegIdx`
  (используются вместо «магии» 6/7).
- Тесты: `MC/PDP11/{model-dependent-warn,
  model-dependent-invalid,imm-range,imm-range-invalid,
  branch-target-invalid}.s` — **MC/PDP11 13/13 PASS**.
- Регрессия: MC/X86 687/697, MC/MSP430 — все, tools/llvm-ml 21/21,
  MC/AsmParser — все кроме 6 llc-зависимых (списки идентичны
  известным); objdump EIS-форм требует `--mattr=+eis` (норма
  декодера, задокументировано ранее для vm1).

### 3.8 E1.7 — полный lit-набор + 3 закрытых бага (ЗАВЕРШЁН 2026-12-14)

Тестовый набор (28 MC/PDP11 + 4 Disassembler/PDP11, все PASS):
- Кодировки по группам: `ins-two-operand.s` (12 двухоперандных),
  `ins-one-operand.s` (24+SWAB/SXT/JMP), `ins-control.s`
  (JSR/XOR/RTS/MARK/EMT/TRAP/SOB), `ins-zero-operand.s`
  (HALT..RTT/NOP/флаги), `ins-branches.s` (15 ветвей: [A,0xNN]
  + fixup br8), `addr-modes.s` (все 12 форм ×источник/приёмник
  + PC-спецформы + отрицательный индекс «-2(SP)»).
- Расширения: `ins-eis.s` (+eis), `ins-fis.s` (+fis),
  `ins-vm1.s` (-mcpu=vm1a: START/STEP/MFPS/MTPS), `ins-mul.s`
  (vm1g: только MUL).
- Матрица фич: `feature-gate-invalid.s` — 3 RUN (generic/vm1g/vm1a),
  сообщения «instruction requires: mul|eis|fis|vm1|mxps», VM1G/VM1A
  NOT-проверки, что vm1/mxps НЕ ругаются.
- Релаксация: `relax-boundaries.s` — точные границы +127 (BR
  остаётся) / +128 (BR→JMP) слов, дальний BNE → BRCC_FAR
  («beq-скип + jmp»), дальний назад → JMP; `relax-invalid.s` —
  SOB вне 0..63 слов, цель на нечётный байт.
- Константные PCRel-цели: `rel-const.s` — фиксации pc16/br8/sob6 с
  константами (в т.ч. отрицательными), резолв на месте, wraparound
  (дизассемблер печатает 177770/177600).
- ELF: `elf-relocs.s` — readobj -r (R_PDP11_16/PC16/8, адденды,
  ветвь на глобальный → JMP+PC16) + e_flags 0xF при
  -mattr=+eis,+fis,+mxps (именованные EF_PDP11_*).
- Дизассемблер: `MC/Disassembler/PDP11/{pdp11,pdp11-branches,
  pdp11-features,pdp11-unknown}.txt` — полный базовый набор,
  ветви/wraparound/BRCC_FAR, фичи (FEAT/BARE прогоны),
  зарезервированные коды (SPL/MMU/FPP/CIS/дыры) — по одному
  warning на слово.

**Баг №1 (закрыт): сырые константы в PC-относительных формах.**
`mov 170000,r5` кодировал в доп. слово СЫРУЮ константу вместо
A−(PC после слова): парсер сворачивал MCConstantExpr в imm ещё на
этапе операнда, эмиттер писал его без фиксации. Метки работали
(символ → фиксация pc16), константы — нет. Фикс двухчастный:
1) `addGenOpOperands`: для режимов 6/7 с базой PC константа
   НЕ сворачивается — уходит выражением → fixup_pdp11_pc16;
2) хук `MCAsmBackend::evaluateFixup` (по образцу ARM):
   штатный MCAssembler::evaluateFixup для PCRel резолвит ТОЛЬКО
   при наличии Add-символа (константа → IsResolved=false →
   релокация на секцию с бессмысленным аддендом); хук для
   pc16/br8/sob6 с Target.isAbsolute() вычисляет
   C−(FragOffset+FixupOffset) сам и возвращает true — резолв
   на месте, релокации нет. Работает и для `br 1000`, `sob r1,2.`,
   `jmp -8.` (wraparound-цели собираются из отрицательных
   констант).

**Баг №2 (закрыт): контракт Size дизассемблера на неудаче.**
llvm-objdump НЕ инициализирует Size (локальная переменная цикла):
наш Fail оставлял протухшее значение от предыдущей инструкции →
`Bytes.slice(Index, staleSize)` за концом буфера → ASSERT-краш
objdump на нечётном хвосте секции (`.byte` в конце), а на
нераспознанных словах в середине — молчаливый рассинхрон по
протухшему размеру. Фикс: на ВСЕХ путях Fail Size задаётся явно
(0 для хвоста <2 байт — потребители скипают байт; 2 для
нераспознанного слова — оба потребителя, objdump и llvm-mc,
используют ненулевой Size как величину скипа). Плюс
`suggestBytesToSkip` → 2 (слово) для слово-выровненного ISA
(образец — ARMDisassembler). Проверено: смесь известных и
EIS-неизвестных слов остаётся выровненной; нечётный хвост
печатается `<unknown>` без краша.

**Баг №3 (закрыт): унарный минус в операндах.**
`mov -2(sp),r0` (классический доступ к аргументам вызывающего!)
и `jmp -8.` отвергались: ведущий «-» трактовался только как
автодекремент «-(Rn)». Фикс: peekTok — «-»+«(» → автодекремент,
иначе выражение (общий parseExpression знает унарный минус) —
для путей «-N(Rn)», «@-N(Rn)», голых отрицательных констант.

Грабли lit/инструментов (уроки §5 п.42–45): `[байты]` =
atomic block (даёт ненулевой rc при неудаче — без скобок
`not X 2>&1 | Y` ломается), readobj печатает hex ВЕРХНИМ
регистром, `.rept N` при восьмеричном лексинге — N восьмеричное
(границы релаксации считать с «N.»).

- Тесты: **MC/PDP11 28/28 + Disassembler/PDP11 4/4 PASS**
  (контрольная сборка).
- Регрессия: 1083 теста (MC/X86, MC/AsmParser, MC/MSP430,
  Disassembler/MSP430, tools/llvm-ml, tools/llvm-readobj/ELF,
  +новые) — 16 падений = ТОЧНО известный список llc-зависимых;
  smoke objdump: нечётный хвост, смесь unknown — чисто.

---

## 4. Что осталось (по порядку)

1. **E1 ЗАВЕРШЁН ПОЛНОСТЬЮ** (E1.1–E1.7, 2026-12-14): MC-слой готов,
   32 lit-теста зелёные, регрессия чистая.
2. E2 (по явному указанию пользователя): CodeGen минимальный —
   `PDP11TargetMachine`, `LLVMInitializePDP11Target` (заглушка удалена
   на E1!), ISelLowering/FrameLowering/InstrInfo i16, вызовы, кадр,
   загрузка/запись, ветвления; `llc` на простых функциях;
   `test/CodeGen/PDP11/*.ll`. СЮДА ЖЕ: пересборка llc уберёт 16
   известных llc-падений контрольной сборки; убрать зонтичную
   библиотеку `LLVMPDP11` и `include_directories(BEFORE…)` (E0-времянка,
   описано в README таргета).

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
  llvm-ml64 (symlink-цель) и пересобранные llvm-mc + LLVMMCParser.
- `PDP11.md` §20 — записи об E1.4–E1.7; README таргета — «E1 завершён».
- **Git**: E0–E1.6 закоммичены пользователем поэтапно (8ecca1f9b8bd,
  7ff18d995ca6, ab4937f9a2f1, 558038307c35). Изменения E1.7 НЕ
  закоммичены (рабочее дерево: AsmParser.cpp — унарный минус +
  константы 67/77; AsmBackend.cpp — хук evaluateFixup (+include
  MCValue.h); PDP11Disassembler.cpp — контракт Size +
  suggestBytesToSkip; 15 тестов MC/PDP11 + 4 Disassembler/PDP11 +
  README/STATE/PDP11.md §20) — коммитит пользователь.
