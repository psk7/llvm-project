# PDP-11 backend для LLVM

Экспериментальный бэкенд архитектуры PDP-11 (в первую очередь для
микропроцессоров К1801ВМ1А/К1801ВМ1Г и DEC LSI-11/PDP-11/40).

- **Полное техническое задание**: `PDP11.md` в корне дерева — единственный
  источник истины по всем решениям (ABI, набор команд, этапы E0–E8).
- **Целевой triple**: `pdp11-unknown-none-elf`.
- **Включение в сборку**:
  `-DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11`
- **Текущее состояние**: этап E2 (CodeGen минимальный) — **E2.5 ЗАВЕРШЁН
  (2026-12-14) — ветвления и сравнения**: `BRCOND → Expand` (генерик
  строит BR_CC из setcc — легализатор обходит пользователей раньше
  операндов), `BR_CC/SETCC/SELECT_CC i16 → Custom` → `EmitCMP`
  (флаги «src−dst», TargetCC = **опкод Bcc_cg** — конвенция Cond[0];
  своп ненулевой константы в источник «cmp #imm» c
  getSetCCSwappedOperands, нулевые RHS — без свопа, их забирают
  TST/BIT); паттерны `CMP_rr/ir`, `BIT_rr/ir` («cmp(and,0)» — тест
  битов без загрузки, §9.1), `TST_r` («cmp(x,0)»), 14 Bcc-паттернов
  ВНУТРИ def (ImmLeaf по значению TargetCC); **setcc-значение и
  select — ромб SELECT_cg** (usesCustomInserter, PHI; оба
  phi-предка — СВЕЖИЕ безфлаговые блоки: спиллы fastRA между CMP и
  Bcc иначе стирают N/Z — MOV ставит флаги, в отличие от MSP430);
  **штатный BranchRelaxation в обоих пайплайнах** (legacy
  `BranchRelaxationPassID` + new-PM `BranchRelaxationPass()`):
  дальняя условная → «B!cc близко; JMP далеко» (reverseBranchCondition
  + insertBranch), дальняя безусловная → `JMP_cg`
  (insertIndirectBranch, rel 67; канонический JMP получил
  `PDP11MCRel<"JMP",1>`; `evaluateBranch` расширен на JMP — objdump
  аннотирует цели); `insertBranch/removeBranch` ведут учёт байтов.
  Примеры: if — `cmp R0,R1; bge …; br …`; ноль — `tst R0; bne`;
  биты — `bit #377,R0; beq`; setcc — `cmp #5,R0; bcs …` (ромб);
  релаксация — `cmp #5,R0; ble .LBB0_1; jmp .LBB0_2`; round-trip
  сверены (цели objdump восьмеричные); MachineVerifier — в каждом
  CodeGen-тесте; тесты `CodeGen/PDP11/{branches,branch-relax}.ll`.
  Известные границы шага: switch (BR_JT), and/xor вне BIT, сдвиги —
  E3; быстрые случаи setcc §7.6 (SXT/CLR;CMP;ADC) — E4; brind —
  E3/E4; вызовы/полные CC — E2.6.
  Предыдущие шаги: E2.4 (2026-12-14) — легализация и память:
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
