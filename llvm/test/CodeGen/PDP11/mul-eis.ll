; ЭТАП E3.7 (PDP11.md §8.3, §17 «muldiv: mul-noeis.ll mul-eis.ll …»):
; УМНОЖЕНИЕ i16 КОМАНДОЙ MUL — «mul src,Rodd».
;
; Команда MUL 070RSS умножает регистр R (биты 8-6) на источник (биты 5-0,
; любой режим адресации) и пишет результат в R. Регистр обязан быть НЕЧЁТНЫМ
; (§1.4 п.6): при нечётном R команда оставляет младшие 16 бит произведения,
; при чётном — 32-битное произведение в паре (это E3.8). Отсюда:
;   * приёмник — класс GR16Odd = {R1,R3,R5} (с FP регистр R5 занят — R1/R3);
;   * форма двухадресная: множимое попадает в нечётный регистр
;     («mov Rsrc,Rodd» или загрузка сразу в Rodd);
;   * R1/R3 — callee-saved (набор Ret16, §7.2): функция с умножением
;     сохраняет и восстанавливает R1 («mov R1,-(SP)» / «mov (SP)+,R1») —
;     цена ABI, а не кодогена;
;   * текст — в порядке MACRO-11 / GNU as (§0 п.4): источник ПЕРВЫЙ
;     («mul R2, R1», «mul #3, R1»). До E3.7 наш ассемблер понимал наоборот
;     («mul R,src») и не проверял первый операнд — исправлено в E3.7
;     (MC/PDP11/ins-eis.s, eis-syntax-invalid.s).
; Команда доступна при +mul (К1801ВМ1Г) и при +eis (+eis подразумевает +mul):
; все RUN — с «-mattr=+eis»; отдельные RUN — «-mattr=+mul» (префикс MUL) и
; «-mcpu=vm1g» (VM1G): та же команда без остальной EIS. Без этих features —
; libcall __mulhi3 (mul-noeis.ll, libcalls.ll).
;
; Что НЕ команда MUL (закреплено префиксом NOW): «x * 2^k» — DAGCombiner
; превращает в сдвиг (до E3.10 сдвиг — libcall __ashlhi3); mul i32 — libcall
; __mulsi3 (§8.3: «compiler-rt может внутри использовать MUL»); деление на
; константу — libcall (для магических чисел нужен MULHS — E3.8).
; Читателя флагов MUL нет: ветвь по произведению — «tst; bcc» (mul_brz).
; MIR (посри ISel, -O2): формы MUL_rr/MUL_ir с приёмником gr16odd.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o > %t.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером (для llvm-mc тоже нужна feature — иначе «instruction requires:
; mul»); дизассемблер без «--mattr=+eis» печатает <unknown> (норма декодера).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | diff --strip-trailing-cr - %t.dis
; MIR сразу после ISel (-O2, оба пайплайна): приёмник — класс gr16odd.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; «+mul» без EIS (К1801ВМ1Г) и -mcpu=vm1g — та же команда, тот же код:
; ассемблерный вывод сравнивается побайтово с выводом +eis (оба
; пайплайна для vm1g).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+mul -O2 -verify-machineinstrs -filetype=asm -o %t.mul.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.vm1g.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -enable-new-pm -filetype=asm -o %t.vm1g2.s %s
; RUN: diff --strip-trailing-cr %t.eis.s %t.mul.s
; RUN: diff --strip-trailing-cr %t.eis.s %t.vm1g.s
; RUN: diff --strip-trailing-cr %t.vm1g.s %t.vm1g2.s
; Явные отрицания (префикс только из NOT; NOT между двумя метками или до
; конца файла покрывает весь блок; обе ступени): ни одного вызова
; __mulhi3, приёмник MUL — только нечётный регистр, ни текста старого
; порядка «mul R,src»; «x * 2^k» и mul i32 — НЕ команда MUL (сдвиг/
; libcall); ветвь по произведению — свой TST между MUL и ветвью (первая
; строка тела — не NEXT от метки: на -O0 между ними стоит «; %bb.0:»).
; Счётчики (префикс тольо из COUNT между метками): от mul_rr до
; mul_pow2 — все функции с умножением i16 — 26 команд mul (rr, comm, ir3,
; irneg, irbig, irfwd, sq — по 1; chain, chain_r, two — по 2; add, mem, store,
; glob, globst, loop,
; arg, i8, i8w, vla — по 1; press — 3) на обеих ступенях; в mul_pow2 и mul_wide
; — по одному
; libcall'у.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CNT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CNT

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

; Глобалы: множители и приёмник произведения.
@gc = global i16 300
@g = global i16 1234
@out = global i16 0

declare i16 @ext(i16)

; --- регистр × регистр --------------------------------------------------------
; «mov R1,-(SP); mov R0,R1; mov 4(SP),R0; mul R0,R1; mov R1,R0;
; mov (SP)+,R1; rts PC» — копия множимого в нечётный регистр, сохранение R1
; (R1 callee-saved, §7.2); код на -O0 и -O2 одинаков.
define i16 @mul_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; MIR сразу после ISel (критерий шага; -O2, оба пайплайна): форма MUL_rr,
; приёмник — класс gr16odd; tied-пара ($src1 = $dst) с РАЗНЫМИ vreg —
; как у всех двухадресных форм (копию вставит TwoAddressInstructionPass);
; ни вызова, ни селекта/ромба (тело закреплено строка за строкой).
; MIR-LABEL: name: mul_rr
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16odd = MUL_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0
; Явные отрицания (обе ступени): все функции с умножением i16 (от mul_rr
; до mul_pow2): ни одной команды mul в чётный регистр (приёмник —
; второй операнд), ни текста старого порядка «mul R,src», ни вызова
; __mulhi3 (mul_vla вызывает тольо сдвиг для размера VLA).
; NOW-LABEL: mul_rr:
; NOW-NOT:   mul {{.*}}, R{{[024]}}
; NOW-NOT:   mul R{{[024]}}{{ }}
; NOW-NOT:   jsr PC, __mulhi3
  %p = mul i16 %a, %b
  ret i16 %p
}

; Порядок операндов в IR для результата значения не имеет (коммутативность).
; На -O0 двухадресный проход коммутирует форму (isCommutable): tied-операндом
; становится вторая операнда — множимое %b грузится сразу в R1, без
; промежуточной пересылки («mov 4(SP),R1; mul R0,R1»).
define i16 @mul_comm(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul_comm:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov 4(SP), R1
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_comm:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 %b, %a
  ret i16 %p
}

; --- регистр × константа: «mul #imm,Rodd» (4 байта: доп. слово) ---------------
; Константа 3: DAGCombiner её не сворачивает (не 0/1/-1, не степень двойки,
; не 2^k ± 1 — раскладку разрешает только цель).
define i16 @mul_ir3(i16 %a) nounwind {
; CHECK-LABEL: mul_ir3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mul #3, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_ir3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mul #3, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR непосредственная форма MUL_ir (константа — десятичная).
; MIR-LABEL: name: mul_ir3
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16odd = MUL_ir [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0
  %p = mul i16 %a, 3
  ret i16 %p
}

; Отрицательная константа: доп. слово — #-7.
define i16 @mul_irneg(i16 %a) nounwind {
; CHECK-LABEL: mul_irneg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mul #-7, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_irneg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mul #-7, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 %a, -7
  ret i16 %p
}

; Большая константа (диапазон непосредственного операнда: −32768..65535).
define i16 @mul_irbig(i16 %a) nounwind {
; CHECK-LABEL: mul_irbig:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mul #72460, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_irbig:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mul #72460, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 %a, 30000
  ret i16 %p
}

; Константа слева: DAGCombiner переносит её в правую операнду — та же форма.
define i16 @mul_irfwd(i16 %a) nounwind {
; CHECK-LABEL: mul_irfwd:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mul #5, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_irfwd:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mul #5, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 5, %a
  ret i16 %p
}

; Квадрат: обе операнды — один регистр («mov R0,R1; mul R1,R1»).
define i16 @mul_sq(i16 %a) nounwind {
; CHECK-LABEL: mul_sq:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mul R1, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_sq:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mul R1, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i16 %a, %a
  ret i16 %p
}

; --- цепочка: произведение предыдущего MUL уже в нечётном регистре ------------
; Оба умножения — в одном нечётном регистре, без пересылки между ними.
define i16 @mul_chain(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: mul_chain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mul R2, R1
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_chain:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  %p = mul i16 %t, %c
  ret i16 %p
}

; То же с переставленными операндами второго умножения: на -O0
; двухадресный проход коммутирует вторую форму и берёт второй нечётный
; регистр (R3), на -O2 код совпадает с mul_chain.
define i16 @mul_chain_r(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: mul_chain_r:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov 6(SP), R0
; CHECK-NEXT:    mul R0, R3
; CHECK-NEXT:    mul R3, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_chain_r:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  %p = mul i16 %c, %t
  ret i16 %p
}

; Произведение — операнд сложения.
define i16 @mul_add(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: mul_add:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 10(SP), R0
; CHECK-NEXT:    mov 6(SP), R2
; CHECK-NEXT:    mul R2, R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_add:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  %p = add i16 %t, %c
  ret i16 %p
}

; Два независимых произведения, оба живы одновременно: два нечётных регистра
; (R1 и R3) — сохраняются оба.
define i16 @mul_two(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
; CHECK-LABEL: mul_two:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mul R2, R1
; CHECK-NEXT:    mul R0, R3
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_two:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mul R0, R3
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR два произведения — два vreg класса gr16odd (оба живы до сложения).
; MIR-LABEL: name: mul_two
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16odd = MUL_rr [[V2]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16odd = MUL_rr [[V0]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], killed [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
  %t = mul i16 %a, %b
  %u = mul i16 %c, %d
  %p = add i16 %t, %u
  ret i16 %p
}

; --- память
; ---------------------------------------------------------------------
; Множимое из памяти: на -O0 указатель копируется в R1, и загрузка пишется
; сразу в нечётный регистр («mov R0,R1; …; mov @R1,R1; mul R0,R1»); на -O2
; множителем-приёмником становится второй аргумент («mov 4(SP),R1»).
define i16 @mul_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: mul_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mov @R1, R1
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov @R0, R0
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR загрузка множимого — MOV_rm, затем MUL_rr (формы «память как
; операнд» у MUL нет до E4).
; MIR-LABEL: name: mul_mem
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 1, [[V0]], 0, implicit-def dead $psw :: (load (s16) from %ir.p)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16odd = MUL_rr [[V1]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
  %a = load i16, ptr %p
  %r = mul i16 %a, %b
  ret i16 %r
}

; Произведение в память.
define void @mul_store(ptr %p, i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    mov 6(SP), R1
; CHECK-NEXT:    mul R2, R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov 6(SP), R3
; OPT-NEXT:    mul R1, R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  store i16 %t, ptr %p
  ret void
}

; Глобалы-множители (источник-память в MUL — формы «память как операнд», E4:
; пока «mov @#gc,Rodd; mov @#g,Rt; mul Rt,Rodd»).
define i16 @mul_glob() nounwind {
; CHECK-LABEL: mul_glob:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov @#gc, R1
; CHECK-NEXT:    mov @#g, R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_glob:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov @#g, R0
; OPT-NEXT:    mov @#gc, R1
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i16, ptr @gc
  %b = load i16, ptr @g
  %r = mul i16 %a, %b
  ret i16 %r
}

; Произведение глобала на константу — в глобал (функция без аргументов).
define void @mul_globst() nounwind {
; CHECK-LABEL: mul_globst:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov @#gc, R1
; CHECK-NEXT:    mul #15, R1
; CHECK-NEXT:    mov R1, @#out
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_globst:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov @#gc, R1
; OPT-NEXT:    mul #15, R1
; OPT-NEXT:    mov R1, @#out
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %a = load i16, ptr @gc
  %r = mul i16 %a, 13
  store i16 %r, ptr @out
  ret void
}

; --- цикл: аккумулятор-произведение живёт через PHI в нечётном регистре
; --------
; Цикл с постусловием: ровно одна итерация при n <= 0.
define i16 @mul_loop(ptr %p, i16 %n) nounwind {
; CHECK-LABEL: mul_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov #0, R2
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov R3, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB15_1
; CHECK-NEXT:  .LBB15_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov @R2, R4
; CHECK-NEXT:    mul R4, R3
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #2, R2
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov R4, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB15_1
; CHECK-NEXT:    br .LBB15_2
; CHECK-NEXT:  .LBB15_2: ; %exit
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov #1, R1
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:  .LBB15_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov @R0, R4
; OPT-NEXT:    mul R4, R1
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    cmp R2, R3
; OPT-NEXT:    blt .LBB15_1
; OPT-NEXT:  ; %bb.2: ; %exit
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 1, %entry ], [ %accnext, %loop ]
  %q = phi ptr [ %p, %entry ], [ %qnext, %loop ]
  %v = load i16, ptr %q
  %accnext = mul i16 %acc, %v
  %qnext = getelementptr i16, ptr %q, i16 1
  %inext = add i16 %i, 1
  %c = icmp slt i16 %inext, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %accnext
}

; Произведение — аргумент вызова (результат MUL уходит в R0 перед jsr).
define i16 @mul_arg(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul_arg:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    jsr PC, ext
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_arg:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, ext
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %t = mul i16 %a, %b
  %r = call i16 @ext(i16 %t)
  ret i16 %r
}

; --- promoted i8: умножение продвинутых слов, значим младший байт
; --------------
; Старшие биты операндов не определены — младший байт произведения от них
; не зависит (переносы идут только в старшие разряды): та же команда MUL_rr.
define i8 @mul_i8(i8 %a, i8 %b) nounwind {
; CHECK-LABEL: mul_i8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_i8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i8 %a, %b
  ret i8 %p
}

; zext результата i8: после MUL — маска «bic #177400» (генерик).
define i16 @mul_i8w(i8 %a, i8 %b) nounwind {
; CHECK-LABEL: mul_i8w:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    bic #177400, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_i8w:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 4(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %p = mul i8 %a, %b
  %z = zext i8 %p to i16
  ret i16 %z
}

; --- давление: три произведения, шесть живых значений
; --------------------------
; На -O0 заняты все три нечётных регистра (R1, R5, R3 — все сохраняются),
; на -O2 — R1 и R3: третье произведение считается, когда первые два уже
; сложены.
define i16 @mul_press(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e, i16 %f) nounwind {
; CHECK-LABEL: mul_press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov 22(SP), R3
; CHECK-NEXT:    mov 20(SP), R2
; CHECK-NEXT:    mov 16(SP), R5
; CHECK-NEXT:    mov 14(SP), R4
; CHECK-NEXT:    mul R4, R1
; CHECK-NEXT:    mul R2, R5
; CHECK-NEXT:    mul #13, R3
; CHECK-NEXT:    add R5, R1
; CHECK-NEXT:    add R3, R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mul R0, R3
; OPT-NEXT:    mov 6(SP), R0
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    mul #13, R3
; OPT-NEXT:    add R3, R1
; OPT-NEXT:    mov 16(SP), R0
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR три произведения (два MUL_rr и MUL_ir 11) — три vreg gr16odd.
; MIR-LABEL: name: mul_press
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16odd = MUL_rr [[V2]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16odd = MUL_rr [[V0]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], killed [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16odd = MUL_ir [[V7]], 11, implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V6]], killed [[V8]], implicit-def dead $psw
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = ADD_rr [[V9]], killed [[V10]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
  %t = mul i16 %a, %b
  %u = mul i16 %c, %d
  %v = mul i16 %e, 11
  %s1 = add i16 %t, %u
  %s2 = add i16 %s1, %v
  %s3 = add i16 %s2, %f
  ret i16 %s3
}

; --- кадр с FP (VLA): R5 занят указателем кадра — нечётные только R1/R3
; --------
; Умножение — в R1; R5 (FP) приёмником MUL не становится.
define i16 @mul_vla(ptr %p, i16 %n, i16 %b) nounwind {
; CHECK-LABEL: mul_vla:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 6(R5), R2
; CHECK-NEXT:    mov 4(R5), R0
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov #1, @R3
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    sub R3, R0
; CHECK-NEXT:    mov R0, SP
; CHECK-NEXT:    mov @R1, R1
; CHECK-NEXT:    mul R2, R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_vla:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #1, @R0
; OPT-NEXT:    mov 4(R5), R0
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    mov R2, SP
; OPT-NEXT:    mov @R1, R0
; OPT-NEXT:    mov 6(R5), R1
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #4, SP
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC
; В MIR кадра с FP приёмник MUL — gr16odd (при резервировании R5 в классе
; остаются R1/R3); адрес VLA — регистр, запись произведения — MOV_mr.
; MIR-LABEL: name: mul_vla
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 1, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V5]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 1, [[V0]], 0, implicit-def dead $psw :: (load (s16) from %ir.p)
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16odd = MUL_rr [[V6]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  MOV_mr 1, [[V5]], 0, [[V8]], implicit-def dead $psw :: (store (s16) into %ir.q)
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
  %q = alloca i16, i16 %n
  %v = load i16, ptr %p
  %r = mul i16 %v, %b
  store i16 %r, ptr %q
  ret i16 %r
}

; --- что НЕ команда MUL
; ----------------------------------------------------------
; x * 2^k: DAGCombiner сворачивает в сдвиг на константу (без проверки
; легальности); сдвиг до E3.10 — libcall. Одного вызова __ashlhi3 достаточно.
define i16 @mul_pow2(i16 %a) nounwind {
; CHECK-LABEL: mul_pow2:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_pow2:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __ashlhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; Явные отрицания (обе ступени): «x * 8» — сдвиг (libcall до E3.10),
; в блоке нет команды mul.
; NOW-LABEL: mul_pow2:
; NOW-NOT:   mul{{ }}
  %p = mul i16 %a, 8
  ret i16 %p
}

; mul i32: libcall __mulsi3 — «школьное» умножение из MUL i16 генерик не
; строит (нужны легальные MULHS/SMUL_LOHI — E3.8).
define i32 @mul_wide(i32 %a, i32 %b) nounwind {
; CHECK-LABEL: mul_wide:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov 26(SP), R4
; CHECK-NEXT:    mov 24(SP), R3
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, 6(R0)
; CHECK-NEXT:    mov R3, 4(R0)
; CHECK-NEXT:    mov R2, 2(R0)
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    jsr PC, __mulsi3
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_wide:
; OPT:       ; %bb.0:
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 20(SP), R1
; OPT-NEXT:    mov R1, 6(R0)
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    mov R1, 4(R0)
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov R1, 2(R0)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    jsr PC, __mulsi3
; OPT-NEXT:    add #10, SP
; OPT-NEXT:    rts PC
; mul i32 — libcall __mulsi3, тоже без команды mul.
; NOW-LABEL: mul_wide:
; NOW-NOT:   mul{{ }}
  %p = mul i32 %a, %b
  ret i32 %p
}

; --- флаги
; ----------------------------------------------------------------------
; Ветвь по произведению: между MUL и ветвью — свой ставящий флаги TST.
define i16 @mul_brz(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: mul_brz:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0
; CHECK-NEXT:    mul R0, R1
; CHECK-NEXT:    tst R1
; CHECK-NEXT:    beq .LBB23_2
; CHECK-NEXT:    br .LBB23_1
; CHECK-NEXT:  .LBB23_1: ; %nz
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB23_2: ; %z
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_brz:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mul R0, R1
; OPT-NEXT:    tst R1
; OPT-NEXT:    beq .LBB23_2
; OPT-NEXT:  ; %bb.1: ; %nz
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB23_2: ; %z
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; В MIR ветвь по произведению — псевдо-терминатор «сравнение + ветвьь
; BRCC_r (TST ставит флаги сам: флаги MUL никто не читает; 359 —
; код BEQ_cg, единственные числовые коды в MIR-проверках набора; тело bb.0).
; MIR-LABEL: name: mul_brz
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16odd = MUL_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  BRCC_r 363, killed [[V2]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; Ветвь по произведению — свой TST между MUL и ветвьью (первая
; строка тела не NEXT от метки: на -O0 между ними стоит «; %bb.0:»).
; NOW-LABEL: mul_brz:
; NOW:       mul R0, R1
; NOW-NEXT:  tst R1
  %t = mul i16 %a, %b
  %c = icmp ne i16 %t, 0
  br i1 %c, label %nz, label %z
nz:
  ret i16 1
z:
  ret i16 2
}

; Знаковое расширение произведения до i32: старшее слово — «sra 15», до
; E3.10 libcall __ashrhi3.
define i32 @mul_ret32(i16 %a, i16 %b, i32 %c) nounwind {
; CHECK-LABEL: mul_ret32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mul R0, R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov #17, @R0
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    adc R1
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov R3, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: mul_ret32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #17, @R0
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mul R0, R3
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    adc R0
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
; Явные отрицания (обе ступени): в mul_ret32 — один MUL в нечётный
; регистр (от метки mul_brz до конца файла).
; NOW-NOT:   mul {{.*}}, R{{[024]}}
; NOW-NOT:   mul R{{[024]}}{{ }}
; Счётчики: FileCheck «COUNT-N» означает «не менее N» между
; соседними положительными проверками; точное число — COUNT-N + NOT
; после него (область NOT — от N-го совпадения до следующей метки).
; CNT-LABEL: mul_rr:
; CNT-COUNT-26: mul{{ }}
; CNT-NOT:    mul{{ }}
; CNT-LABEL: mul_pow2:
; CNT-COUNT-1: jsr PC, __ashlhi3
; CNT-NOT:    jsr PC, __ashlhi3
; CNT-LABEL: mul_wide:
; CNT-COUNT-1: jsr PC, __mulsi3
; CNT-NOT:    jsr PC, __mulsi3
; CNT-LABEL: mul_brz:
  %t = mul i16 %a, %b
  %x = sext i16 %t to i32
  %r = add i32 %x, %c
  ret i32 %r
}

; Байты (round-trip; из реального objdump с --mattr=+eis): MUL — код операции
; 070RSS; с непосредственным источником — доп. слово.
; OBJ: <mul_rr>:
; OBJ: 80 1d 04 00   mov 4(SP), R0
; OBJ-NEXT: 40 70   mul R0, R1
; OBJ: <mul_comm>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ-NEXT: 40 70   mul R0, R1
; OBJ: <mul_ir3>:
; OBJ: 57 70 03 00   mul #3, R1
; OBJ: <mul_irneg>:
; OBJ: 57 70 f9 ff   mul #177771, R1
; OBJ: <mul_sq>:
; OBJ: 01 10   mov R0, R1
; OBJ-NEXT: 41 70   mul R1, R1
; OBJ: <mul_globst>:
; OBJ: 57 70 0d 00   mul #15, R1
; OBJ-NEXT: 5f 10 00 00   mov R1, @#0
; OBJ: <mul_pow2>:
; OBJ: c9 15 03 00   mov #3, @R1
; OBJ-NEXT: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
