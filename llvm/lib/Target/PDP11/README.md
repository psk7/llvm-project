# PDP-11 backend для LLVM

Экспериментальный бэкенд архитектуры PDP-11 (в первую очередь для
микропроцессоров К1801ВМ1А/К1801ВМ1Г и DEC LSI-11/PDP-11/40).

- **Полное техническое задание**: `PDP11.md` в корне дерева — единственный
  источник истины по всем решениям (ABI, набор команд, этапы E0–E8).
- **Целевой triple**: `pdp11-unknown-none-elf`.
- **Включение в сборку**:
  `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`
- **Текущее состояние**: этап E2 (CodeGen минимальный) — **E2.2 ЗАВЕРШЁН
  (2026-12-14)** — машинный слой: `PDP11RegisterInfo.{h,cpp}`
  (reserved SP/PC/PSW+R5 при FP; CSR-наборы §7.2 по типу результата
  Ret16/Ret32/Ret64; eliminateFrameIndex SP-относительно с SPAdj),
  `PDP11InstrInfo.{h,cpp}` (getInstSizeInBytes §6.2;
  analyzeBranch/reverse/insert/remove для канонических BR/Bcc/SOB §12;
  copyPhysReg/спилы — честный fatal до CodeGen-only MOV_rr/MOV_mr/rm
  E2.3/E2.4 — канонические MC-команды не имеют def-слотов),
  оболочка `PDP11FrameLowering.{h,cpp}` (параметры кадра §7.3,
  hasFP, hasReservedCallFrame; полный пролог — E2.6); TD:
  GR16Alloc/GR16Ptr/GR16Odd/GR32Pair (пары — RegisterTuples:
  enum R0..R7 не тронут) + CSR_PDP11_*.
  Предыдущий шаг E2.1 (2026-12-14) — каркас:
  `PDP11TargetMachine/Subtarget/TTI/SelectionDAGInfo/AsmPrinter/
  MCInstLower`, библиотека `LLVMPDP11CodeGen`, E0-времянки удалены;
  `llc` собирается, `-version` показывает `pdp11`, модули БЕЗ функций
  → корректный `elf32-pdp11` (readobj/objdump; тест
  `CodeGen/PDP11/globals.ll`). Функции в llc поддерживаются с E2.3
  (селекция), TargetLowering — E2.4; llc на модуле С функциями до E2.4
  падает (LLVM 23 разыменовывает getTargetLowering() до ISel — известное
  промежуточное состояние). Этап E1 (MC-слой) — **ЗАВЕРШЁН ПОЛНОСТЬЮ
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
