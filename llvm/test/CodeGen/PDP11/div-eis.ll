; Деление i16 СО ЗНАКОМ при +eis: команда «div src,Reven» (PDP11.md §1.4 п.7,
; §8.3). Команда делит 32-битное делимое пары (R:R+1; старшее слово — в чётном
; регистре R, младшее — в R+1) на источник: частное → R, остаток → R+1 (знак
; остатка — как у делимого). Делимое шириной 16 бит расширяется знаком:
; «mov делимое,R+1; sxt R; div src,R» — MOV ставит N по делимому, SXT даёт
; 0177777 при N=1, иначе 0.
;
; В IR сюда попадают (узел PDP11ISD::DIVREM строит LowerDIVREM — два
; результата: частное и остаток; селектор строит псевдо DIVMOD_rr/ir,
; раскрываемое после регаллокации):
;   * «a / b», «a % b» — делитель-регистр: одна команда;
;   * «a / c», «a % c» — делитель-константа: «div #imm,Reven», в т.ч. степень
;     двойки: деление i16 объявлено «дешёвым» (isIntDivCheap), и генерик НЕ
;     заменяет его сдвиговой последовательностью — иначе он строил бы её до
;     легализации, не спрашивая легальность сдвигов (до E3.10 это три
;     libcall'а вместо одной команды);
;   * «a / b» и «a % b» в одной функции — ОДНА команда на всех уровнях
;     (DAGCombiner объединяет sdiv+srem в SDIVREM; на -O0 два одинаковых
;     псевдо DIVMOD сливаются CSE машинных узлов);
;   * «(x % c) == 0» — то же деление и сравнение остатка (rem_eq10, rem_eq8):
;     генерическая проверка делимости через mul/rotr для этой цели не строится
;     (тот же флаг) — до E3.9 при c, не равном степени двойки, она давала
;     «Cannot select: i16 = rotr» (падение на всех уровнях, оба CPU).
;
; Чего здесь НЕТ (по построению): «x / 1», «x / x» свёртывает DAGCombiner;
; «x / -1» на -O2 — отрицание (0 − x), на -O0 — команда; «x / -32768» — select;
; операнды, о которых известно, что они неотрицательны, генерик превращает в
; БЕЗЗНАКОВОЕ деление (udiv — libcall __udivhi3 при любом CPU: DIV знаковый);
; udiv/urem — всегда libcall (udiv.ll).
; Переполнение (делитель 0; INT16_MIN / -1: V=1, регистры не определены) по
; семантике LLVM — UB, дополнительной обработки нет.
; Выравнивания: нагрузки из глобалов — с явным align 2 (естественным): глобал
; со ЯВНЫМ align 1 на -O2 провоцирует уточнение выравнивания в DAGCombiner
; (InferPtrAlign -> getExtLoad), и этот путь рушит отладочную сборку
; пользователя по ассерту CSE «NewLoad.getNode() == N» (DAGCombiner.cpp:21835)
; — ИЗВЕСТНЫЙ кандидат № 7, найденный ещё на E3.6 (уточнение не находит узел
; в CSE-карте; воспроизводится и на x86_64, контрольную сборку не рушит);
; «byte-ops.ll» тогда обошёл форму — здесь так же. Нагрузки/магазины по
; указателю-аргументу (div_mem, div_store) остаются с align 1: у неизвестного
; указателя уточнения нет.
; Порядок двух пересылок результатов DIV (частное и остаток) в divrem_rr,
; divrem_c3 и div_fp НЕ закреплён: пересылки независимы, и сборка
; пользователя (clang64) с контрольной (MSVC) на -O0 дают их в разном
; порядке (класс планировщика из E3.7/E3.8) — эти строки CHECK-DAG допускают
; оба порядка; на -O2 код обеих сборок побайтово одинаков.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o > %t.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером (с той же feature), листинг objdump побайтово равен листингу
; объекта, полученного напрямую.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.o %t.s
; MIR сразу после ISel (-O2, оба пайплайна): псевдо DIVMOD с результатом-парой
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; Эквивалентность по feature: у К1801ВМ1Г есть MUL, но нет DIV — деление
; осталось libcall'ами; код с -mcpu=vm1g побайтово равен коду CPU по
; умолчанию (в этом файле нет умножений — единственного отличия vm1g).
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -filetype=asm -o %t.def.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.vm1g.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -enable-new-pm -filetype=asm -o %t.vm1g2.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O0 -verify-machineinstrs -filetype=asm -o %t.def0.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O0 -verify-machineinstrs -filetype=asm -o %t.vm1g0.s %s
; RUN: diff --strip-trailing-cr %t.def.s %t.vm1g.s
; RUN: diff --strip-trailing-cr %t.vm1g.s %t.vm1g2.s
; RUN: diff --strip-trailing-cr %t.def0.s %t.vm1g0.s
; DEF (без feature, процессор по умолчанию): команды div нет ни в одной
; функции — только libcall'ы деления (__divhi3 / __modhi3).
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=DEF
; RUN: llc -mtriple=pdp11-unknown-none-elf  -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=DEF
; NOW (+eis): ни одного libcall'а деления ни в одной функции. Исключение —
; div_pos: операнды известны неотрицательными, DAGCombiner заменяет
; знаковое деление беззнаковым (libcall __udivhi3) — команды div там нет.
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=NOW
; GR32Pair, слова результата — EXTRACT_SUBREG.

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 7
@gc = global i16 300
@out = global i16 0

declare i16 @ext(i16)
declare ptr @llvm.frameaddress.p0(i32)

; --- делитель-регистр
; ------------------------------------------------------------
define i16 @div_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  ret i16 %q
}

define i16 @rem_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: rem_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rem_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, %b
  ret i16 %r
}

; Частное и остаток в одной функции: на -O2 одна команда (DAGCombiner
; объединяет sdiv+srem с общим регистровым делителем в SDIVREM), на -O0 —
; две (комбайнер -O0 не объединяет).
define i16 @divrem_rr(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: divrem_rr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    div R1, R2
; CHECK-DAG:      mov R3, R1
; CHECK-DAG:      mov R2, R0
; CHECK:          add R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: divrem_rr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %r = srem i16 %a, %b
  %s = add i16 %q, %r
  ret i16 %s
}

define i16 @div_chain(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: div_chain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 14(SP), R3
; CHECK-NEXT:    mov 12(SP), R4
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R4, R0
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_chain:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov 14(SP), R4
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R4, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %t = sdiv i16 %q, %c
  ret i16 %t
}

define i16 @div_live(i16 %a, i16 %b, i16 %c) nounwind {
; CHECK-LABEL: div_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 14(SP), R2
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R1, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R0, R4
; CHECK-NEXT:    mov R4, R0
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov 12(SP), R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %s = add i16 %q, %c
  %t = add i16 %s, %a
  ret i16 %t
}

; --- делитель-константа
; ------------------------------------------------------------
define i16 @div_c3(i16 %a) nounwind {
; CHECK-LABEL: div_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #3, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, 3
  ret i16 %q
}

define i16 @div_c10(i16 %a) nounwind {
; CHECK-LABEL: div_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #12, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #12, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, 10
  ret i16 %q
}

define i16 @div_cn7(i16 %a) nounwind {
; CHECK-LABEL: div_cn7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #-7, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_cn7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #-7, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, -7
  ret i16 %q
}

define i16 @div_cbig(i16 %a) nounwind {
; CHECK-LABEL: div_cbig:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #72460, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_cbig:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #72460, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, 30000
  ret i16 %q
}

; Степень двойки: тоже команда (не сдвиговая последовательность).
define i16 @div_c8(i16 %a) nounwind {
; CHECK-LABEL: div_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #10, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #10, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, 8
  ret i16 %q
}

; «x / -1»: DAGCombiner заменяет отрицанием (0 − x) на всех уровнях —
; команды div здесь нет.
define i16 @div_cm1(i16 %a) nounwind {
; CHECK-LABEL: div_cm1:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_cm1:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, -1
  ret i16 %q
}

define i16 @rem_c3(i16 %a) nounwind {
; CHECK-LABEL: rem_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #3, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rem_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #3, R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, 3
  ret i16 %r
}

define i16 @rem_c10(i16 %a) nounwind {
; CHECK-LABEL: rem_c10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #12, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rem_c10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #12, R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, 10
  ret i16 %r
}

define i16 @rem_c8(i16 %a) nounwind {
; CHECK-LABEL: rem_c8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #10, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rem_c8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #10, R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, 8
  ret i16 %r
}

; Обе половины с делителем-константой: DAGCombiner объединяет sdiv+srem в
; SDIVREM только при РЕГИСТРОВОМ делителе — две команды.
define i16 @divrem_c3(i16 %a) nounwind {
; CHECK-LABEL: divrem_c3:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    div #3, R2
; CHECK-DAG:      mov R3, R1
; CHECK-DAG:      mov R2, R0
; CHECK:          add R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: divrem_c3:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #3, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, 3
  %r = srem i16 %a, 3
  %s = add i16 %q, %r
  ret i16 %s
}

; --- память, глобалы, вызовы, давление
; -----------------------------------------------
define i16 @div_mem(ptr %p, i16 %b) nounwind {
; CHECK-LABEL: div_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov @R0, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_mem:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov @R0, R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R3, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = load i16, ptr %p, align 1
  %q = sdiv i16 %x, %b
  ret i16 %q
}

define i16 @div_glob() nounwind {
; CHECK-LABEL: div_glob:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov @#g, R2
; CHECK-NEXT:    mov @#gc, R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_glob:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov @#gc, R2
; OPT-NEXT:    mov @#g, R3
; OPT-NEXT:    mov R3, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R2, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = load i16, ptr @g, align 2
  %y = load i16, ptr @gc, align 2
  %q = sdiv i16 %x, %y
  ret i16 %q
}

define i16 @div_globd(i16 %a) nounwind {
; CHECK-LABEL: div_globd:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov @#gc, R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_globd:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov @#gc, R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %y = load i16, ptr @gc, align 2
  %q = sdiv i16 %a, %y
  ret i16 %q
}

define i16 @rem_globn(i16 %b) nounwind {
; CHECK-LABEL: rem_globn:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov @#g, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: rem_globn:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov @#g, R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R0, R2
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = load i16, ptr @g, align 2
  %r = srem i16 %x, %b
  ret i16 %r
}

define void @div_store(ptr %p, i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_store:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov 14(SP), R4
; CHECK-NEXT:    mov 12(SP), R1
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    div R4, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_store:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    sxt R4
; OPT-NEXT:    div R1, R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  store i16 %q, ptr %p, align 1
  ret void
}

define i16 @div_call(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 12(SP), R0
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    div R0, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    mov R1, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, ext
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, ext
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %c = call i16 @ext(i16 %b)
  %s = add i16 %q, %c
  ret i16 %s
}

; Давление: четыре деления, пары живут одновременно (спилы пар — E3.8).
define i16 @div_press(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
; CHECK-LABEL: div_press:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R3
; CHECK-NEXT:    mov R3, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R3, R4
; CHECK-NEXT:    mov R4, R3
; CHECK-NEXT:    mov R3, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R0, R4
; CHECK-NEXT:    mov R4, R3
; CHECK-NEXT:    mov R1, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R0, R4
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, R1
; CHECK-NEXT:    mov R2, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R0, R4
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, R2
; CHECK-NEXT:    add R3, R0
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_press:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #14, SP
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 30(SP), R3
; OPT-NEXT:    mov 32(SP), R4
; OPT-NEXT:    mov R4, 12(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R4, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R3, R0
; OPT-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 34(SP), R0
; OPT-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R5
; OPT-NEXT:    sxt R4
; OPT-NEXT:    div R0, R4
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R0 ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R5
; OPT-NEXT:    mov R5, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R4, 6(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R3, R0
; OPT-NEXT:    mov 12(SP), R4 ; 2-byte Folded Reload
; OPT-NEXT:    mov 2(SP), R5 ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R5, R2
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; OPT-NEXT:    mov 6(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    add R3, R0
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    add #14, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q1 = sdiv i16 %a, %b
  %q2 = sdiv i16 %c, %d
  %r1 = srem i16 %a, %d
  %r2 = srem i16 %c, %b
  %s1 = add i16 %q1, %q2
  %s2 = add i16 %r1, %r2
  %s = add i16 %s1, %s2
  ret i16 %s
}

define i16 @div_loop(ptr %p, i16 %n, i16 %b) nounwind {
; CHECK-LABEL: div_loop:
; CHECK:       ; %bb.0: ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, 6(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 36(SP), R1
; CHECK-NEXT:    mov R1, 10(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 12(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB22_1
; CHECK-NEXT:  .LBB22_1: ; %loop
; CHECK-NEXT:    ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 16(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov #1, @R4
; CHECK-NEXT:    jsr PC, __ashlhi3
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add R4, R3
; CHECK-NEXT:    mov @R3, R3
; CHECK-NEXT:    mov R3, R5
; CHECK-NEXT:    sxt R4
; CHECK-NEXT:    div R1, R4
; CHECK-NEXT:    mov 12(SP), R1 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, R3
; CHECK-NEXT:    add R3, R2
; CHECK-NEXT:    mov R2, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 14(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 16(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB22_1
; CHECK-NEXT:    br .LBB22_2
; CHECK-NEXT:  .LBB22_2: ; %exit
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_loop:
; OPT:       ; %bb.0: ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov 24(SP), R2
; OPT-NEXT:    mov R2, 2(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov 22(SP), R2
; OPT-NEXT:    mov R2, 0(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:  .LBB22_1: ; %loop
; OPT-NEXT:    ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; OPT-NEXT:    mov @R0, R5
; OPT-NEXT:    mov 2(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    mov R5, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov 4(SP), R1 ; 2-byte Folded Reload
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    add #1, R4
; OPT-NEXT:    mov 0(SP), R2 ; 2-byte Folded Reload
; OPT-NEXT:    cmp R4, R2
; OPT-NEXT:    blt .LBB22_1
; OPT-NEXT:  ; %bb.2: ; %exit
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #6, SP
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %gep = getelementptr i16, ptr %p, i16 %i
  %x = load i16, ptr %gep, align 1
  %q = sdiv i16 %x, %b
  %anext = add i16 %acc, %q
  %inext = add i16 %i, 1
  %c = icmp slt i16 %inext, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %anext
}

; Кадр с указателем кадра (llvm.frameaddress): аргументы отсчитываются
; от FP (R5), деление то же.
define i16 @div_fp(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_fp:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    sxt R2
; CHECK-NEXT:    div R1, R2
; CHECK-DAG:      mov R3, R1
; CHECK-DAG:      mov R2, R0
; CHECK:          add R1, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_fp:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    add R3, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %fp = call ptr @llvm.frameaddress.p0(i32 0)
  %q = sdiv i16 %a, %b
  %r = srem i16 %a, %b
  %s = add i16 %q, %r
  ret i16 %s
}

; --- управление потоком
; ---------------------------------------------------------------
; Флаги DIV код не читает: перед ветвью стоит своё сравнение.
define i16 @div_br(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_br:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB24_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB24_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB24_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB24_2
;
; OPT-LABEL: div_br:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    tst R2
; OPT-NEXT:    bne .LBB24_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB24_3
; OPT-NEXT:  .LBB24_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB24_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %c = icmp eq i16 %q, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

define i16 @rem_br(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: rem_br:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB25_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB25_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB25_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB25_2
;
; OPT-LABEL: rem_br:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB25_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB25_3
; OPT-NEXT:  .LBB25_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB25_3:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, %b
  %c = icmp ne i16 %r, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; Проверка делимости константой: деление осталось делением (isIntDivCheap) —
; «div #imm,Reven; tst остатка; bcc».
define i16 @rem_eq10(i16 %a) nounwind {
; CHECK-LABEL: rem_eq10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #12, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB26_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB26_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB26_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB26_2
;
; OPT-LABEL: rem_eq10:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #12, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB26_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB26_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, 10
  %c = icmp eq i16 %r, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

define i16 @rem_eq8(i16 %a) nounwind {
; CHECK-LABEL: rem_eq8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div #10, R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB27_3
; CHECK-NEXT:  ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:  .LBB27_2:
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT:  .LBB27_3:
; CHECK-NEXT:    mov 4(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB27_2
;
; OPT-LABEL: rem_eq8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div #10, R0
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB27_2
; OPT-NEXT:  ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT:  .LBB27_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %r = srem i16 %a, 8
  %c = icmp eq i16 %r, 0
  %z = zext i1 %c to i16
  ret i16 %z
}

; Деление под защитой от нулевого делителя (делитель может быть нулём).
define i16 @div_bz(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_bz:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 4(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB28_2
; CHECK-NEXT:    br .LBB28_1
; CHECK-NEXT:  .LBB28_1: ; %div
; CHECK-NEXT:    mov 2(SP), R2 ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R3 ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB28_3
; CHECK-NEXT:  .LBB28_2: ; %zero
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 0(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB28_3
; CHECK-NEXT:  .LBB28_3: ; %merge
; CHECK-NEXT:    mov 0(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_bz:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 10(SP), R3
; OPT-NEXT:    tst R3
; OPT-NEXT:    beq .LBB28_2
; OPT-NEXT:  ; %bb.1: ; %div
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    sxt R0
; OPT-NEXT:    div R3, R0
; OPT-NEXT:    br .LBB28_3
; OPT-NEXT:  .LBB28_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:  .LBB28_3: ; %merge
; OPT-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %z = icmp eq i16 %b, 0
  br i1 %z, label %zero, label %div
div:
  %q = sdiv i16 %a, %b
  br label %merge
zero:
  br label %merge
merge:
  %r = phi i16 [ %q, %div ], [ 0, %zero ]
  ret i16 %r
}

; --- ширина операндов
; --------------------------------------------------------------------
define signext i8 @div_i8(i8 signext %a, i8 signext %b) nounwind {
; CHECK-LABEL: div_i8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 10(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    movb R0, R0
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_i8:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    movb R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = sext i8 %a to i16
  %y = sext i8 %b to i16
  %q = sdiv i16 %x, %y
  %t = trunc i16 %q to i8
  ret i8 %t
}

define i32 @div_sext(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_sext:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov 12(SP), R3
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov R0, 2(SP) ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #17, @R1
; CHECK-NEXT:    jsr PC, __ashrhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0 ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_sext:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #17, @R1
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __ashrhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    rts PC
  %q = sdiv i16 %a, %b
  %s = sext i16 %q to i32
  ret i32 %s
}

; Делимое-константа, делитель-регистр: константу материализует MOV_ir.
define i16 @div_c100(i16 %x) nounwind {
; CHECK-LABEL: div_c100:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov #144, R2
; CHECK-NEXT:    mov R2, R1
; CHECK-NEXT:    sxt R0
; CHECK-NEXT:    div R3, R0
; CHECK-NEXT:    ; kill: def $r0 killed $r0 killed $r0_r1
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_c100:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov #144, R1
; OPT-NEXT:    mov R1, R3
; OPT-NEXT:    sxt R2
; OPT-NEXT:    div R0, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %q = sdiv i16 100, %x
  ret i16 %q
}

; Операнды известны неотрицательными: DAGCombiner превращает знаковое деление
; в беззнаковое (udiv) — на всех уровнях это libcall __udivhi3 даже при +eis
; (DIV знаковый; кандидат E3.14/E4 — узнавать эту форму и делить командой).
; Делитель — нечётное число 1..255 (младший бит установлен: заведомо
; ненулевой) — тоже известен неотрицательным.
define i16 @div_pos(i16 %a, i16 %b) nounwind {
; CHECK-LABEL: div_pos:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 10(SP), R2
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    bis #1, R2
; CHECK-NEXT:    bic #177400, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
;
; OPT-LABEL: div_pos:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    bis #1, R1
; OPT-NEXT:    bic #177400, R1
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
  %x = and i16 %a, 255
  %t = and i16 %b, 255
  %y = or i16 %t, 1
  %q = sdiv i16 %x, %y
  ret i16 %q
}

; DEF — в каждой функции ни одной команды div.
; DEF-LABEL: div_rr:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_rr:
; DEF-NOT:   div{{ }}
; DEF-LABEL: divrem_rr:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_chain:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_live:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_c3:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_c10:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_cn7:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_cbig:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_c8:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_cm1:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_c3:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_c10:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_c8:
; DEF-NOT:   div{{ }}
; DEF-LABEL: divrem_c3:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_mem:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_glob:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_globd:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_globn:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_store:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_call:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_press:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_loop:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_fp:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_br:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_br:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_eq10:
; DEF-NOT:   div{{ }}
; DEF-LABEL: rem_eq8:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_bz:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_i8:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_sext:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_c100:
; DEF-NOT:   div{{ }}
; DEF-LABEL: div_pos:
; DEF-NOT:   div{{ }}

; NOW — ни одного libcall'а деления; div_pos — наоборот: не DIV,
; а libcall __udivhi3.
; NOW-LABEL: div_rr:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_rr:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: divrem_rr:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_chain:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_live:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_c3:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_c10:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_cn7:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_cbig:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_c8:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_cm1:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_c3:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_c10:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_c8:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: divrem_c3:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_mem:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_glob:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_globd:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_globn:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_store:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_call:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_press:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_loop:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_fp:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_br:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_br:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_eq10:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: rem_eq8:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_bz:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_i8:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_sext:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_c100:
; NOW-NOT:   jsr PC, __{{u?div|u?mod}}hi3
; NOW-LABEL: div_pos:
; NOW-NOT:   div{{ }}

; MIR — псевдо DIVMOD (результат — пара gr32pair; операнды — делимое
; и делитель-регистр / непосредственный), слова результата — EXTRACT_SUBREG
; (частное — sub_hi, остаток — sub_lo).
; MIR-LABEL: name: div_rr
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V2:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], killed [[V1]]
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_hi
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: rem_rr
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V2:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], killed [[V1]]
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_lo
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: divrem_rr
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V2:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], killed [[V1]]
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_lo
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_hi
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_rr [[V4]], killed [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: div_c10
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr32pair = DIVMOD_ir [[V0]], 10
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY [[V1]].sub_hi
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: div_call
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V2:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], [[V1]]
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_hi
; MIR-NEXT:  ADJCALLSTACKDOWN 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  CALL @ext, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 0, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_rr [[V3]], [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: div_press
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  early-clobber [[V3:%[0-9]+]]:gr32pair = DIVMOD_rr [[V2]], [[V1]]
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V3]].sub_lo
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V6:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], [[V5]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = COPY [[V6]].sub_lo
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V7]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  early-clobber [[V9:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], [[V1]]
; MIR-NEXT:  early-clobber [[V10:%[0-9]+]]:gr32pair = DIVMOD_rr [[V2]], [[V5]]
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = COPY [[V10]].sub_hi
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = COPY [[V9]].sub_hi
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = ADD_rr [[V12]], killed [[V11]], implicit-def dead $psw
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = ADD_rr [[V13]], killed [[V8]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0
; MIR-LABEL: name: div_fp
; MIR:       [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  early-clobber [[V2:%[0-9]+]]:gr32pair = DIVMOD_rr [[V0]], killed [[V1]]
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_lo
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = COPY [[V2]].sub_hi
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_rr [[V4]], killed [[V3]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0

; Кодировки «mov делимое,Rodd; sxt Reven; div src,Reven» (частное — чётный
; регистр пары; доп. слово — 16-битный код делителя, принтер показывает
; его беззнаковым окталом: -7 = 177771).
; OBJ: <div_rr>:
; OBJ: 81 10   mov R2, R1
; OBJ-NEXT: c0 0d   sxt R0
; OBJ-NEXT: 03 72   div R3, R0
; OBJ-NEXT: 83 15   mov (SP)+, R3
; OBJ: <divrem_rr>:
; OBJ: 03 10   mov R0, R3
; OBJ-NEXT: c2 0d   sxt R2
; OBJ-NEXT: 81 72   div R1, R2
; OBJ: <div_c10>:
; OBJ: 17 72 0a 00   div #12, R0
; OBJ: <div_cn7>:
; OBJ: 17 72 f9 ff   div #177771, R0
; OBJ: <div_cbig>:
; OBJ: 17 72 30 75   div #72460, R0
