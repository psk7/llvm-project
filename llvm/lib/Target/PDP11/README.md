# PDP-11 backend для LLVM

Экспериментальный бэкенд архитектуры PDP-11 (в первую очередь для
микропроцессоров К1801ВМ1А/К1801ВМ1Г и DEC LSI-11/PDP-11/40).

- **Полное техническое задание**: `PDP11.md` в корне дерева — единственный
  источник истины по всем решениям (ABI, набор команд, этапы E0–E8).
- **Целевой triple**: `pdp11-unknown-none-elf`.
- **Включение в сборку**:
  `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`
- **Текущее состояние**: этап E2 (CodeGen минимальный) — **ЗАВЕРШЁН
  (E2.1–E2.7, 2026-12-15)**. `llc` работает в обоих пайплайнах (legacy и
  `-enable-new-pm`) на -O0…-O2; критерий этапа — `test/CodeGen/PDP11/*.ll`
  (24 теста, MachineVerifier в каждом). Следующий этап — E3 (типы
  i1/i8/i32/i64, сдвиги, умножение/деление, многословные сравнения).
  Состав этапа: арифметика i16, load/store и глобалы, ветвления/сравнения/
  select + BranchRelaxation, вызовы и возвраты по ABI §7.2 с
  результатозависимым callee-saved, полный пролог/эпилог (FP=R5, CFI,
  naked, VLA), libcall'ы функций памяти, восьмеричный asm-вывод
  (собирается нашим же ассемблером). Примеры: `mov R1,-(SP); tst -(SP);
  mov SP,R1; mov #5,@R1; mov #1,R0; jsr PC, callee; tst (SP)+; mov
  (SP)+,R1; rts PC`; `jsr PC, @R1` (косвенный), `jsr PC, @#1750` (по
  адресу); `mov 4(SP),R1; mov 2(SP),R0` (сквозной i32); `mov #1, @#g`
  (запись константы в глобал — режим 37, релокация R_PDP11_16); `bne .LBB0_2`.
  **E2.7 — финализация (2026-12-15):** досмотр покрытия §17 (+10 тестов:
  `i32-diag`, `libcalls-mem`, `eh-diag`, `switch`, `cc-csr-by-ret`,
  `cpu-flags`, `frame-large`, `unsupported`, `promote-i8-i1`, `pointers`)
  и четыре найденных им дефекта, исправленных здесь же: (1)
  `llvm.memcpy/memset/memmove` размером больше 16 байт ПАДАЛИ — целевой
  записи libcall'ов не было; добавлена `PDP11SystemLibrary` (общий файл
  `llvm/include/llvm/IR/RuntimeLibcalls.td`: memcpy/memmove/memset; ТЗ
  §11) → «jsr PC, memcpy», стек аргументов снимает вызывающий; (2) новый
  пайплайн llc падал на -O1/-O2, если ISel создал блоки не по порядку
  номеров (switch, ромб select) — ОБЩИЙ баг LLVM (`UnreachableBlockElim`
  перенумеровывает блоки, не инвалидируя `SlotIndexes`; воспроизводится и
  на MSP430), исправлен в `llvm/lib/CodeGen/UnreachableBlockElim.cpp`;
  (3) стековый i8/i1-аргумент читался байтом («Cannot select: load (s8)»)
  — DAGCombiner сужал «trunc (load i16)» до легализации; запрещено хуком
  `PDP11TargetLowering::shouldReduceLoadWidth`; (4) FP-кадр больше 32К
  печатал смещение вне диапазона доп. слова («-102324(R5)» — наш
  ассемблер отвергал) — `eliminateFrameIndex` приводит отрицательные
  смещения к диапазону по модулю 2^16 (положительные сверх 65535 — fatal). Честные диагностики вместо мусора/краха:
  `invoke`/`landingpad` (исключения вне объёма, §14.2 — отказ в ISel) и
  libcall без описанной реализации (отказ в LowerCall). Известные границы
  этапа — все честные «Cannot select»/fatal (исполняемый перечень —
  `unsupported.ll`): i32/i64-арифметика и сравнения (fatal «до E3»),
  and/xor, mul/div/rem, сдвиги, явные преобразования i1/i8, байтовые
  операции, gep с переменным индексом, таблица переходов, indirectbr,
  атомики, float, inline asm с ограничениями — E3/E3+/E4/E6; хвостые
  вызовы и varargs — E5; musttail, va_start, кадр > 64К, соглашения кроме
  ccc/fastcc — fatal.
  Шаги: E2.6 (2026-12-15) — вызовы, возвраты, кадр:
  `PDP11CallingConv.td` (§7.2 буквально: первый аргумент ≤16 бит и не
  vararg → R0, остальное — стек 2/2, порядок C; возврат R0..R3 от младшего
  слова); `LowerFormalArguments` (R0 live-in, стек 2(SP)/4(SP)…, byval,
  sret), `LowerCall` — CALLSEQ (Фаза 1 §7.3: hasReservedCallFrame, область
  исходящих в прологе) + `PDP11ISD::CALL` → «JSR PC,f» (относительный 67 /
  абсолютный 37 / «(Rn)» — регистр, режим 1), **стек чистит вызывающий**
  (n = 2 — «tst -(SP)»/«tst (SP)+»); **маска callee-saved на узле вызова
  по типу результата ВЫЗЫВАЕМОГО** (`csr_pdp11_ret16/32/64` —
  результатозависимый ABI §7.2; дефолтная getCallPreservedMask для этого
  неверна); `LowerReturn` (RetCC → R0..R3, sret-указатель в R0), i32/i64 —
  сквозная передача словами; полный пролог/эпилог: CSR через «mov
  Rn,-(SP)»/«mov (SP)+,Rn», локалы «sub #n,SP», FP = R5
  (frame-pointer=all / frameaddress / VLA: «mov R5,-(SP); mov SP,R5» …
  «mov (SP)+,R5»), CFI (`.cfi_def_cfa SP,2` в CIE,
  `.cfi_def_cfa_offset`/`.cfi_offset`/`.cfi_restore`,
  `.cfi_def_cfa_register R5`), naked — без пролога/эпилога,
  `llvm.frameaddress/returnaddress/stacksave/stackrestore`,
  динамическая alloca (SP − size); адрес кадра как значение — LEA-псевдо
  `ADDframe`; **восьмеричный asm-вывод целиком** — новый хук
  `MCAsmInfo::printInt` в общем коде MC (дефолт — десятичный): данные,
  `.zero/.comm/.p2align/.cfi_*` печатаются восьмерично, как операнды
  команд; вывод `llc -filetype=asm` собирается НАШИМ ассемблером, объекты
  байт-в-байт (двойная проверка — в RUN-строках тестов: `llvm-mc` +
  `diff` дизассемблера); попутно закрыты два краша MC-слоя (assert на
  «.word 8» — контракт целевых директив; `printRegName` для `.cfi_*`);
  тесты `CodeGen/PDP11/{call,args-first,args-stack,frame,naked,
  musttail}.ll`, `MC/PDP11/octal-output.s`.
  E2.5 (2026-12-14) — ветвления и сравнения: `BR_CC/SETCC/SELECT_CC i16 →
  EmitCMP` (TargetCC = опкод Bcc_cg), CMP/BIT/TST + Bcc, ромб SELECT_cg
  (безфлаговые phi-предки), штатный BranchRelaxation в обоих пайплайнах
  («B!cc; JMP_cg»), тесты {branches,branch-relax}.ll;
  E2.4 (2026-12-14) — легализация и память:
  ComplexPattern `addr` → тройка `cgmem` (mode, base, disp);
  `MOV_rm/MOV_mr/MOV_im` + `SUBSP_i/ADDSP_i`; продюсеры
  `PDP11ISD::Wrapper`; SelectAddr (порт MSP430MatchAddress):
  FI±const → X(SP), глобал → `@#A`, регистр → (R)/X(R); спиллы
  MOV_mr/rm; Custom-диагностики i32/i64 «до E3»; тесты
  {load-store,globals-access,consts}.ll; E2.3 (2026-12-14) — первый
  машинный код функций: селекция через шаблоны
  `PDP11InstrCodeGen.td` (MOV/ADD/SUB/BIS/BIC/BIT rr+ir, CMP/BIT,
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
  `MC/Disassembler/PDP11` (кодировки всех команд ×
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
