# PDP-11 backend для LLVM

Экспериментальный бэкенд архитектуры PDP-11 (в первую очередь для
микропроцессоров К1801ВМ1А/К1801ВМ1Г и DEC LSI-11/PDP-11/40).

- **Полное техническое задание**: `PDP11.md` в корне дерева — единственный
  источник истины по всем решениям (ABI, набор команд, этапы E0–E8).
- **Целевой triple**: `pdp11-unknown-none-elf`.
- **Включение в сборку**:
  `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`
- **Текущее состояние**: этап E2 (CodeGen минимальный) — **E2.6 ЗАВЕРШЁН
  (2026-12-15) — вызовы, возвраты, кадр**: `PDP11CallingConv.td` (§7.2
  буквально: первый аргумент ≤16 бит и не vararg → R0, остальное — стек
  2/2, порядок C; возврат R0..R3 от младшего слова); `LowerFormalArguments`
  (R0 live-in, стек 2(SP)/4(SP)…, byval, sret), `LowerCall` — CALLSEQ
  (Фаза 1 §7.3: hasReservedCallFrame, область исходящих в прологе) +
  `PDP11ISD::CALL` → «JSR PC,f» (относительный 67 / абсолютный 37 /
  «(Rn)» — регистр, режим 1), **стек чистит вызывающий** (n = 2 —
  «tst -(SP)»/«tst (SP)+»); **маска callee-saved на узле вызова по типу
  результата ВЫЗЫВАЕМОГО** (`csr_pdp11_ret16/32/64` — результатозависимый
  ABI §7.2; дефолтная getCallPreservedMask для этого неверна); `LowerReturn`
  (RetCC → R0..R3, sret-указатель в R0), i32/i64 — сквозная передача
  словами; полный пролог/эпилог: CSR через «mov Rn,-(SP)»/«mov (SP)+,Rn»,
  локалы «sub #n,SP», FP = R5 (frame-pointer=all / frameaddress / VLA:
  «mov R5,-(SP); mov SP,R5» … «mov (SP)+,R5»), CFI (`.cfi_def_cfa SP,2` в
  CIE, `.cfi_def_cfa_offset`/`.cfi_offset`/`.cfi_restore`,
  `.cfi_def_cfa_register R5`), naked — без пролога/эпилога,
  `llvm.frameaddress/returnaddress/stacksave/stackrestore`,
  динамическая alloca (SP − size); адрес кадра как значение — LEA-псевдо
  `ADDframe`. Примеры: `mov R1,-(SP); tst -(SP); mov SP,R1; mov #5,@R1;
  mov #1,R0; jsr PC, callee; tst (SP)+; mov (SP)+,R1; rts PC`;
  `jsr PC, @R1` (косвенный), `jsr PC, @#1750` (по адресу); `mov 4(SP),R1;
  mov 2(SP),R0` (сквозной i32). **Восьмеричный asm-вывод целиком**: новый
  хук `MCAsmInfo::printInt` в общем коде MC (дефолт — десятичный) — данные,
  `.zero/.comm/.p2align/.cfi_*` печатаются восьмерично, как операнды
  команд; вывод `llc -filetype=asm` собирается НАШИМ ассемблером, объекты
  байт-в-байт (двойная проверка — в RUN-строках тестов: `llvm-mc` +
  `diff` дизассемблера); попутно закрыты два краша MC-слоя (assert на
  «.word 8» — контракт целевых директив; `printRegName` для `.cfi_*`).
  MachineVerifier — в каждом CodeGen-тесте; тесты `CodeGen/PDP11/{call,
  args-first,args-stack,frame,naked,musttail}.ll`, `MC/PDP11/octal-output.s`.
  Известные границы шага (честные «Cannot select»/fatal): хвостовые вызовы,
  varargs (va_start) — E5 (musttail — диагностика); i32/i64 — только
  сквозная передача слов, арифметика/сравнения — E3; VLA с i16-элементами
  (размер n×2 = SHL) и передача zeroext i8 аргументом (`and x,255`) — E3;
  соглашения кроме ccc/fastcc — fatal. Предыдущие шаги: E2.5
  (2026-12-14) — ветвления и сравнения: `BR_CC/SETCC/SELECT_CC i16 →
  EmitCMP` (TargetCC = опкод Bcc_cg), CMP/BIT/TST + Bcc, ромб SELECT_cg
  (безфлаговые phi-предки), штатный BranchRelaxation в обоих пайплайнах
  («B!cc; JMP_cg»), тесты {branches,branch-relax}.ll;
  E2.4 (2026-12-14) — легализация и память:
  ComplexPattern `addr` → тройка `cgmem` (mode, base, disp);
  `MOV_rm/MOV_mr/MOV_im` + `SUBSP_i/ADDSP_i`; продюсеры
  `PDP11ISD::Wrapper`; SelectAddr (порт MSP430MatchAddress):
  FI±const → X(SP), глобал → `@#A`, регистр → (R)/X(R); спиллы
  MOV_mr/rm; минимальный пролог/эпилог `SUB/ADD #n,SP` (раньше
  E2.6 — иначе X(SP) указывал бы в кадр вызывающего); локалы:
  `sub #2,SP; mov R0,0(SP); mov 0(SP),R0; add #3,R0; add #2,SP;
  rts PC`; глобалы: `mov @#g,R0` / `mov #52,@#g`; тесты
  {load-store,globals-access,consts}.ll; E2.3 (2026-12-14) — первый
  машинный код функций: селекция через шаблоны
  `PDP11InstrCodeGen.td` (MOV/ADD/SUB/BIS/BIC rr+ir, CMP/BIT,
  однооперандные, PUSH/POP, RET, ADJCALLSTACKDOWN/UP, BR_cg/Bcc_cg),
  перевод CodeGen→MC по `InstrMapping «CodeGenToMC»`
  (`PDP11MCRel`), реальный copyPhysReg, ОБА пайплайна llc;
  `define void @f() { ret void }` → `rts PC`; арифметика i16 →
  `add #7, R0`; E2.2 (2026-12-14) — машинный слой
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
  нет), приватизация в невидимые `.Lpdp11$<блок>$<n>`, ссылки вперёд/назад,
  `.word 10$`/`#10$`; релокации данных — на секцию, канон LLVM;
  **модель-зависимые формы §1.4 п.3**: единый предикат `PDP11MCChecks`
  (MCTargetDesc), (а)–(д) — предупреждения с отключением
  `-pdp11-warn-model-dependent=false`, (е) `JMP Rn`/`JSR R,Rn` — ошибка;
  диагностика переполнения константных доп. слов (−32768..65535);
  цели Bcc/SOB — только метка/адрес; **унарный минус в операндах**
  («-2(SP)», «jmp -8.»); **константные PC-относительные цели**
  резолвятся на месте (хук evaluateFixup, wraparound 16 бит);
  дизассемблер: неизвестное слово скипается целиком (выравнивание
  сохраняется). Покрытие — 29 lit-тестов `MC/PDP11` + 4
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
