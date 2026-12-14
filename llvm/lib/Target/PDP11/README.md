# PDP-11 backend для LLVM

Экспериментальный бэкенд архитектуры PDP-11 (в первую очередь для
микропроцессоров К1801ВМ1А/К1801ВМ1Г и DEC LSI-11/PDP-11/40).

- **Полное техническое задание**: `PDP11.md` в корне дерева — единственный
  источник истины по всем решениям (ABI, набор команд, этапы E0–E8).
- **Целевой triple**: `pdp11-unknown-none-elf`.
- **Включение в сборку**:
  `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`
- **Текущее состояние**: этап E2 (CodeGen минимальный) — **E2.3 ЗАВЕРШЁН
  (2026-12-14) — первый машинный код функций**: селекция через
  шаблоны `PDP11InstrCodeGen.td` (CodeGen-формы isCodeGenOnly:
  MOV/ADD/SUB/BIS/BIC rr+ir, CMP/BIT, однооперандные, PUSH/POP, RET,
  ADJCALLSTACKDOWN/UP, BR_cg/Bcc_cg), минимальный
  `PDP11ISelLowering.{h,cpp}` (GR16Alloc, дефолтная легализация §7.4,
  аргумент/возврат — R0-пути §7.2), селектор
  `PDP11ISelDAGToDAG.cpp`, перевод CodeGen→канонические MC по
  декларативной таблице `InstrMapping «CodeGenToMC»` (маркер-класс
  `PDP11MCRel` в TD) в `PDP11MCInstLower.cpp`, реальный copyPhysReg
  (MOV_rr), опкоды ADJCALLSTACK в базовом классе; ОБА пайплайна llc
  (legacy + `-enable-new-pm`: `PDP11CodeGenPassBuilder.cpp` +
  `PDP11PassRegistry.def` + new-PM-обёртки AsmPrinter).
  `define void @f() { ret void }` → `rts PC`; арифметика i16 →
  `add #7, R0` и т.п.; round-trip llc→objdump верифицирован;
  MachineVerifier (`-verify-machineinstrs`) — в каждом CodeGen-тесте;
  тесты `CodeGen/PDP11/{ret,arith-i16}.ll`. Известные границы шага:
  ветвления/GlobalAddress/load-store — «Cannot select» (E2.4/E2.5);
  ≥2 одновременно живых значений — требует callee-saved-пролога
  (спилы — E2.4, прологи — E2.6).
  Предыдущие шаги: E2.2 (2026-12-14) — машинный слой
  `PDP11RegisterInfo/InstrInfo` + оболочка `PDP11FrameLowering`,
  CSR-наборы §7.2, пары через RegisterTuples; E2.1 (2026-12-14) —
  каркас `PDP11TargetMachine/Subtarget/TTI/SelectionDAGInfo/
  AsmPrinter/MCInstLower`, библиотека `LLVMPDP11CodeGen`;
  `llc` собирается, `-version` показывает `pdp11`, модули без функций
  → корректный `elf32-pdp11` (тест `CodeGen/PDP11/globals.ll`).
  Этап E1 (MC-слой) — **ЗАВЕРШЁН ПОЛНОСТЬЮ
  (E1.1–E1.7, 2026-12-14)**
  (TD базового набора + EIS/FIS/VM1, ручной ассемблер, эмиттер, дизассемблер,
  fixup'ы/релаксация/релокации; восьмеричный лексинг MACRO-11: «голые» числа —
  восьмеричные, «N.» — десятичные, `0x` — hex; директивы `.radix 8|10`,
  `.word`/`.short`/`.byte`; **локальные метки MACRO-11 `n$`**: блоки по §18
  (обычная метка/смена секции/`.enabl|.dsabl lsb`/EOF рвут, `.L` и directional —
  нет), привatisation в невидимые `.Lpdp11$<блок>$<n>`, ссылки вперёд/назад,
  `.word 10$`/`#10$`; релокации данных — на секцию, канон LLVM;
  **модель-зависимые формы §1.4 п.3**: единый предикат `PDP11MCChecks`
  (MCTargetDesc), (а)–(д) — предупреждения с отключением
  `-pdp11-warn-model-dependent=false`, (е) `JMP Rn`/`JSR R,Rn` — ошибка;
  диагностика переполнения константных доп. слов (−32768..65535);
  цели Bcc/SOB — только метка/адрес; **унарный минус в операндах**
  («-2(SP)», «jmp -8.»); **константные PC-относительные цели**
  резолвятся на месте (хук evaluateFixup, wraparound 16 бит);
  дизассемблер: неизвестное слово скипается целиком (выравнивание
  сохраняется). Покрытие — 28 lit-тестов `MC/PDP11` + 4
  `MC/Disassembler/PDP11` + 1 `CodeGen/PDP11` (кодировки всех команд ×
  режимы, матрица features generic/vm1a/vm1g, границы релаксации
  ±127/128, BRCC_FAR, ELF-релокации + e_flags, octal, wraparound);
  регрессия X86/Masm/MSP430/AsmParser/readobj зелёная, 16 llc-падений
  E1 сняты пересборкой llc).
  **Операционный статус, уроки API и следующие шаги —
  `PDP11-STATE.md` в корне дерева (обязателен к прочтению перед продолжением).**
  Этап E0 (регистрация архитектуры) — **завершён**:
  Triple `pdp11`, ELF-релокации `R_PDP11_*` (частная нумерация),
  `EM_PDP11 = 65`, e_flags `EF_PDP11_*`, скелет таргета с TargetInfo.
  `llc -version` показывает `pdp11`; инструменты (readobj/readelf/objdump/
  nm/size/objcopy/strip/ar/dwarfdump/symbolizer) работают с ELF PDP-11,
  покрытие — `llvm/test/tools/*/pdp11*.test` + юнит-тесты Triple.

Структура каталога — по образцу `llvm/lib/Target/MSP430`
(см. раздел 4 документа `PDP11.md`).
