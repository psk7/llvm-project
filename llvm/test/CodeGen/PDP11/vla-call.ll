; Динамическая alloca (VLA) и кадры вызова (PDP11.md §7.3): мискомпиляция
; «VLA + кадры вызовов» на -O1+, найденная симулятором E3.9 (шаг E3.9b).
;
; Дефект. Libcall чистого узла (sdiv/srem/mul/сдвиги…) общий код цепляет от
; ВХОДНОГО узла (TargetLowering::makeLibCall: «By default, the input chain to
; this libcall is the entry node of the function»), а обращение к SP в теле
; функции — динамическая alloca («SP -= size»), llvm.stacksave (чтение),
; llvm.stackrestore (запись) — лежит на IR-цепочке. Эти две цепочки
; параллельны; планировщик SDAG не учитывает зависимости по физическим
; регистрам (ScheduleDAGSDNodes.cpp: «if (Cost >= 0 && !StressSched)
; PhysReg = MCRegister()») и вносил «mov Rn, SP» (или копию SP для
; llvm.stacksave) ВНУТРЬ кадра вызова — между ADJCALLSTACKDOWN и CALL:
;   tst -(SP)        ; кадр вызова __modhi3
;   mov SP, R4       ; адрес слота
;   mov R3, @R4      ; стековый аргумент
;   mov R3, SP       ; <-- ОШИБКА: SP = slot - size
;   jsr PC, __modhi3 ; вызываемый читает аргумент из VLA (2(SP))
; Вызываемый читал стековый аргумент из VLA, а в цикле со
; stacksave/stackrestore стек «утекал» по слову за итерацию. На MIR-уровне
; всё в порядке: скобки кадра и MOV_rsp объявлены с R6, планировщики
; сохраняют порядок обращений к SP (зависимости RAW/WAR/WAW) — достаточно,
; чтобы ISel выдал обращения к SP вне скобок.
;
; Фикс (PDP11ISelLowering.cpp, «Порядок „обращение к SP ↔ libcall чистого
; узла“»): каждое обращение к SP блока и каждый libcall чистого узла блока
; получают ЦЕПОЧЕЧНУЮ зависимость; легализатор обходит узлы в обратном
; порядке создания, и то из двух снижений, которое выполнено вторым,
; прицепляется после первого в согласованном с данными направлении.
;
; Что закреплено (счётчик каждой VLA — «(n/3)|1», «(h/3)|2» или произведение
; нечётных, затем «(s/3)|1»: размер не ноль — запись в VLA нулевого размера
; была бы UB; udiv — libcall на ЛЮБОМ CPU, поэтому размер alloca зависит от
; libcall'а; E3.10/D6: до E3.10 это был libcall сдвига «n << 1», с E3.10
; «n << 1» — команда asl, и счётчик получили деление):
;   * vla_call — форма-доказательство (e39-probe-vla.ll): alloca, два
;     libcall'а деления (кадры по слову) и запись в VLA;
;   * vla_two — два libcall'а и ДВЕ alloca между ними: обе записи SP вне
;     обоих кадров, порядок «alloca1 → alloca2» сохранён;
;   * vla_ptr — аргумент libcall'а — УКАЗАТЕЛЬ VLA (ptrtoint): кадры после
;     обеих... после записи SP (зависимость по значению);
;   * vla_load — аргумент libcall'а — значение, прочитанное из VLA
;     (зависимость по цепочке);
;   * vla_size — РАЗМЕР alloca — произведение (libcall __mulhi3 / команда
;     MUL): запись SP и так после него — данные; остальные libcall'и после;
;   * vla_loop — alloca и libcall'ы в цикле;
;   * vla_ss — llvm.stacksave/llvm.stackrestore вокруг VLA, libcall после
;     восстановления; чтение SP (stacksave) — вне кадров;
;   * vla_ss_loop — то же в цикле: разность двух stacksave (до цикла и
;     после) равна 0 — до фикса на -O1+ стек утекал по слову за итерацию;
;   * vla_real — настоящий вызов первым оператором блока (его цепочка —
;     тоже входной узел: он НЕ libcall и не переупорядочивается);
;   * two_libcalls — без VLA: два libcall'а, кадры не вложены друг в друга.
; В команде DIV при +eis (EIS) кадров деления нет; остаётся кадр libcall'а
; ДЕЛЕНИЯ — счётчика alloca («n udiv 3»); сам размер «n << 1» с E3.10 —
; команда asl (до E3.10 — libcall __ashlhi3).
; Блоки CHECK/OPT/EIS — тела функций целиком (порядок команд закреплён);
; OBJ — объект -O0 (байты и имена релокаций); MIR — после ISel на -O2:
; записи/чтения SP стоят вне скобок ADJCALLSTACKDOWN/UP.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером, листинг objdump побайтово равен листингу объекта,
; полученного напрямую.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; MIR сразу после ISel (-O2, оба пайплайна): порядок задаёт ещё SDAG, до
; всяких планировщиков.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; EIS (+eis): деление — команда, умножение — команда; кадры — только у
; libcall'а сдвига (размер alloca).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

declare void @use(i16)
declare ptr @llvm.stacksave.p0()
declare void @llvm.stackrestore.p0(ptr)

; Форма-доказательство (E3.9): остаток возвращается, частное пишется в VLA.
define i16 @vla_call(i16 %n, i16 %a, i16 %b) nounwind {
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %q = sdiv i16 %a, %b
  store i16 %q, ptr %p, align 1
  %r = srem i16 %a, %b
  ret i16 %r
}
; CHECK-LABEL: vla_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 6(R5), R2
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -10(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    bis #2, R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov R2, @R3
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov -10(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    mov R2, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 6(R5), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov 4(R5), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    mov R3, @R4
; OPT-NEXT:    mov R0, @R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov #3, @R1
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    sub R0, R2
; EIS-NEXT:    mov 6(R5), R3
; EIS-NEXT:    mov 4(R5), R4
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R3, R0
; EIS-NEXT:    mov R2, SP
; EIS-NEXT:    mov R0, @R2
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_call>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 42 1d 06 00  mov 6(R5), R2
; OBJ-NEXT: 41 1d 04 00  mov 4(R5), R1
; OBJ-NEXT: 75 10 f8 ff  mov R1, 177770(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f8 ff  mov 177770(R5), R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: c3 55 02 00  bis #2, R3
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c1 e0        sub R3, R1
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 8b 10        mov R2, @R3
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 40 1d f8 ff  mov 177770(R5), R0
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: vla_call
; MIR:      [[V0:%0]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%1]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%2]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V3:%3]]:gr16alloc = SHL16 [[V2]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V4:%4]]:gr16alloc = BIS_ir [[V3]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V5:%5]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V6:%6]]:gr16alloc = SUB_rr [[V5]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V6]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%7]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V8:%8]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V7]], 0, [[V8]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V9:%9]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  CALL &__divhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V10:%10]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V11:%11]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V11]], 0, [[V8]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V6]], 0, [[V10]], implicit-def dead $psw :: (store (s16) into %ir.p, align 1)
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  CALL &__modhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V12:%12]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0

; Две alloca и два libcall'а между ними. Счётчики VLA нечётны и не равны нулю
; (запись в VLA нулевого размера — UB; размер p < размера q).
define i16 @vla_two(i16 %n, i16 %h, i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
  %cn = udiv i16 %n, 3
  %m = or i16 %cn, 1
  %p = alloca i16, i16 %m, align 1
  %x = sdiv i16 %a, %b
  %ch = udiv i16 %h, 3
  %k = or i16 %ch, 2
  %q = alloca i16, i16 %k, align 1
  %y = srem i16 %c, %d
  store i16 %x, ptr %p, align 1
  store i16 %y, ptr %q, align 1
  %z = add i16 %x, %y
  ret i16 %z
}
; CHECK-LABEL: vla_two:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 14(R5), R4
; CHECK-NEXT:    mov 12(R5), R1
; CHECK-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 10(R5), R1
; CHECK-NEXT:    mov R1, -20(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(R5), R1
; CHECK-NEXT:    mov R1, -16(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -22(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -22(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    bis #2, R1
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    sub R1, R3
; CHECK-NEXT:    mov R3, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    bis #4, R1
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    sub R1, R2
; CHECK-NEXT:    mov R2, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R0, @R1
; CHECK-NEXT:    mov -16(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R4, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, @R3
; CHECK-NEXT:    mov R1, @R2
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_two:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    mov R2, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #3, @R0
; OPT-NEXT:    mov 4(R5), R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #4, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    mov R3, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 10(R5), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 6(R5), R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 14(R5), R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    mov 12(R5), R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, @R3
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_two:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov #3, @R1
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    sub R0, R1
; EIS-NEXT:    mov R1, -16(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov 14(R5), R3
; EIS-NEXT:    mov 12(R5), R2
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R3, R0
; EIS-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R0, -12(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov 10(R5), R0
; EIS-NEXT:    mov 6(R5), R4
; EIS-NEXT:    mov R4, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R0, R2
; EIS-NEXT:    mov -16(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, SP
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov #3, @R0
; EIS-NEXT:    mov 4(R5), R0
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #4, R0
; EIS-NEXT:    mov SP, R4
; EIS-NEXT:    sub R0, R4
; EIS-NEXT:    mov R4, SP
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    mov -14(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, @R4
; EIS-NEXT:    add R1, R2
; EIS-NEXT:    mov R2, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_two>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 44 1d 0c 00  mov 14(R5), R4
; OBJ-NEXT: 41 1d 0a 00  mov 12(R5), R1
; OBJ-NEXT: 75 10 f4 ff  mov R1, 177764(R5)
; OBJ-NEXT: 41 1d 08 00  mov 10(R5), R1
; OBJ-NEXT: 75 10 f0 ff  mov R1, 177760(R5)
; OBJ-NEXT: 41 1d 06 00  mov 6(R5), R1
; OBJ-NEXT: 75 10 f2 ff  mov R1, 177762(R5)
; OBJ-NEXT: 41 1d 04 00  mov 4(R5), R1
; OBJ-NEXT: 75 10 ee ff  mov R1, 177756(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d ee ff  mov 177756(R5), R0
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 55 02 00  bis #2, R1
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 43 e0        sub R1, R3
; OBJ-NEXT: c6 10        mov R3, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f0 ff  mov 177760(R5), R0
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: c1 55 04 00  bis #4, R1
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: 42 e0        sub R1, R2
; OBJ-NEXT: 86 10        mov R2, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 09 10        mov R0, @R1
; OBJ-NEXT: 40 1d f2 ff  mov 177762(R5), R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f4 ff  mov 177764(R5), R0
; OBJ-NEXT: 75 10 f6 ff  mov R1, 177766(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 09 11        mov R4, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: 0b 10        mov R0, @R3
; OBJ-NEXT: 4a 10        mov R1, @R2
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: vla_two
; MIR:      [[V0:%0]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%1]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%2]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V3:%3]]:gr16alloc = SHL16 [[V2]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V4:%4]]:gr16alloc = BIS_ir [[V3]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V5:%5]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V6:%6]]:gr16alloc = SUB_rr [[V5]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V6]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%7]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V7]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V8:%8]]:gr16alloc = MOV_rm 6, %fixed-stack.4, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.4)
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V9:%9]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V10:%10]]:gr16alloc = SHL16 [[V9]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V11:%11]]:gr16alloc = BIS_ir [[V10]], 4, implicit-def dead $psw
; MIR-NEXT:  [[V12:%12]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V13:%13]]:gr16alloc = SUB_rr [[V12]], killed [[V11]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V13]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V14:%14]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V15:%15]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  MOV_mr 1, [[V14]], 0, killed [[V15]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V16:%16]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  CALL &__divhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V17:%17]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V18:%18]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V19:%19]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V18]], 0, killed [[V19]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V6]], 0, [[V17]], implicit-def dead $psw :: (store (s16) into %ir.p, align 1)
; MIR-NEXT:  [[V20:%20]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V20]]
; MIR-NEXT:  CALL &__modhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V21:%21]]:gr16alloc = COPY $r0
; MIR-NEXT:  MOV_mr 1, [[V13]], 0, [[V21]], implicit-def dead $psw :: (store (s16) into %ir.q, align 1)
; MIR-NEXT:  [[V22:%22]]:gr16alloc = ADD_rr [[V17]], [[V21]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V22]]
; MIR-NEXT:  RET implicit $r0

; Аргументы libcall'ов — адрес VLA; результат тождественен константе
; (d·x + e = i для частного d и остатка e), т.е. не зависит от адреса.
define i16 @vla_ptr(i16 %n, i16 %x) nounwind {
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %i = ptrtoint ptr %p to i16
  %d = sdiv i16 %i, %x
  %e = srem i16 %i, %x
  %t = mul i16 %d, %x
  %u = add i16 %t, %e
  %v = sub i16 %u, %i
  %r = add i16 %v, 7
  ret i16 %r
}
; CHECK-LABEL: vla_ptr:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    mov 4(R5), R4
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    bis #2, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R0, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, @R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    mov R4, @R0
; CHECK-NEXT:    mov R1, R0
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov R4, @R3
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_ptr:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    sub R0, R1
; OPT-NEXT:    mov R1, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 4(R5), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    mov R3, @R4
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    sub R1, R0
; OPT-NEXT:    add #7, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_ptr:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov #3, @R1
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    bis #2, R1
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    sub R1, R0
; EIS-NEXT:    mov 4(R5), R1
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R1, R2
; EIS-NEXT:    mul R2, R1
; EIS-NEXT:    add R1, R3
; EIS-NEXT:    sub R0, R3
; EIS-NEXT:    mov R0, SP
; EIS-NEXT:    add #7, R3
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #6, SP
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_ptr>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: 44 1d 04 00  mov 4(R5), R4
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: c0 55 02 00  bis #2, R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 01 e0        sub R0, R1
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 08 11        mov R4, @R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 08 11        mov R4, @R0
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 0b 11        mov R4, @R3
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __mulhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; Аргумент libcall'а — значение, записанное в VLA и прочитанное из неё.
define i16 @vla_load(i16 %n, i16 %a, i16 %b) nounwind {
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  store i16 %a, ptr %p, align 1
  %v = load i16, ptr %p, align 1
  %q = sdiv i16 %v, %b
  %w = or i16 %q, 1
  %r = srem i16 %a, %w
  ret i16 %r
}
; CHECK-LABEL: vla_load:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov 6(R5), R2
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov #3, @R3
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    bis #2, R3
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    sub R3, R0
; CHECK-NEXT:    mov R0, SP
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    mov @R0, R0
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov -10(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    bis #1, R2
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_load:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    sub R0, R2
; OPT-NEXT:    mov R2, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 6(R5), R1
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov 4(R5), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    bis #1, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    mov R0, @R3
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #6, SP
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_load:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov #3, @R1
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    sub R0, R1
; EIS-NEXT:    mov R1, SP
; EIS-NEXT:    mov 4(R5), R4
; EIS-NEXT:    mov R4, @R1
; EIS-NEXT:    mov 6(R5), R1
; EIS-NEXT:    mov R4, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R1, R2
; EIS-NEXT:    bis #1, R2
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R2, R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_load>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 42 1d 06 00  mov 6(R5), R2
; OBJ-NEXT: 41 1d 04 00  mov 4(R5), R1
; OBJ-NEXT: 75 10 f8 ff  mov R1, 177770(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: cb 15 03 00  mov #3, @R3
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: c3 55 02 00  bis #2, R3
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: c0 e0        sub R3, R0
; OBJ-NEXT: 06 10        mov R0, SP
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 00 12        mov @R0, R0
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 40 1d f8 ff  mov 177770(R5), R0
; OBJ-NEXT: c2 55 01 00  bis #1, R2
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; Размер alloca — произведение двух нечётных, затем «(s/3)|1» (udiv —
; libcall на ЛЮБОМ CPU; запись в VLA — размер не ноль).
define i16 @vla_size(i16 %n, i16 %k, i16 %a, i16 %b) nounwind {
  %u = or i16 %n, 1
  %w = or i16 %k, 1
  %s = mul i16 %u, %w
  %cs = udiv i16 %s, 3
  %t = or i16 %cs, 1
  %p = alloca i16, i16 %t, align 1
  %r = sdiv i16 %a, %b
  store i16 %r, ptr %p, align 1
  %e = srem i16 %a, %b
  %z = add i16 %r, %e
  ret i16 %z
}
; CHECK-LABEL: vla_size:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(R5), R2
; CHECK-NEXT:    mov 6(R5), R1
; CHECK-NEXT:    mov R1, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(R5), R3
; CHECK-NEXT:    bis #1, R0
; CHECK-NEXT:    bis #1, R3
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    bis #2, R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov R2, @R3
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -10(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_size:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov 4(R5), R1
; OPT-NEXT:    bis #1, R1
; OPT-NEXT:    mov SP, R2
; OPT-NEXT:    mov R1, @R2
; OPT-NEXT:    bis #1, R0
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    mov R3, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 10(R5), R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov 6(R5), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R2, @R3
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_size:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov #3, @R0
; EIS-NEXT:    mov 4(R5), R0
; EIS-NEXT:    bis #1, R0
; EIS-NEXT:    bis #1, R1
; EIS-NEXT:    mul R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    sub R0, R2
; EIS-NEXT:    mov 10(R5), R3
; EIS-NEXT:    mov 6(R5), R4
; EIS-NEXT:    mov R4, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R3, R0
; EIS-NEXT:    mov R2, SP
; EIS-NEXT:    mov R0, @R2
; EIS-NEXT:    add R0, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_size>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 42 1d 08 00  mov 10(R5), R2
; OBJ-NEXT: 41 1d 06 00  mov 6(R5), R1
; OBJ-NEXT: 75 10 f6 ff  mov R1, 177766(R5)
; OBJ-NEXT: 43 1d 04 00  mov 4(R5), R3
; OBJ-NEXT: c0 55 01 00  bis #1, R0
; OBJ-NEXT: c3 55 01 00  bis #1, R3
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __mulhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: c3 55 02 00  bis #2, R3
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c1 e0        sub R3, R1
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 8b 10        mov R2, @R3
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: f5 10 f8 ff  mov R3, 177770(R5)
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f8 ff  mov 177770(R5), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: vla_size
; MIR:      [[V0:%0]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%1]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V2:%2]]:gr16alloc = BIS_ir [[V1]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V3:%3]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V3]], 0, killed [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V4:%4]]:gr16alloc = BIS_ir [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  CALL &__mulhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V5:%5]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V6:%6]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V6]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V7:%7]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V8:%8]]:gr16alloc = SHL16 [[V7]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V9:%9]]:gr16alloc = BIS_ir [[V8]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V10:%10]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V11:%11]]:gr16alloc = SUB_rr [[V10]], killed [[V9]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V11]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V12:%12]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V13:%13]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V12]], 0, [[V13]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V14:%14]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  CALL &__divhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V15:%15]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V16:%16]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V16]], 0, [[V13]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  MOV_mr 1, [[V11]], 0, [[V15]], implicit-def dead $psw :: (store (s16) into %ir.p, align 1)
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  CALL &__modhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V17:%17]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V18:%18]]:gr16alloc = ADD_rr [[V15]], [[V17]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V18]]
; MIR-NEXT:  RET implicit $r0

; Alloca и libcall'и в цикле (десять итераций).
define i16 @vla_loop(i16 %n, i16 %a, i16 %b) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %x = sdiv i16 %a, %b
  store i16 %x, ptr %p, align 1
  %w = or i16 %x, 1
  %y = srem i16 %acc, %w
  %anext = add i16 %y, %x
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, 10
  br i1 %cc, label %loop, label %exit
exit:
  ret i16 %anext
}
; CHECK-LABEL: vla_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, -20(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 6(R5), R1
; CHECK-NEXT:    mov R1, -16(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB5_1
; CHECK-NEXT: .LBB5_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov -10(R5), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -12(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -16(R5), R3                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, -26(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, -24(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R2
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    bis #2, R2
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R2, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R3, @R2
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov -26(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    mov R2, R3
; CHECK-NEXT:    bis #1, R3
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -24(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, -22(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #12, R0
; CHECK-NEXT:    bgt .LBB5_1
; CHECK-NEXT:    br .LBB5_2
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov -22(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov R0, -14(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R2
; OPT-NEXT:    mov 6(R5), R0
; OPT-NEXT:    mov R0, -16(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov 4(R5), R0
; OPT-NEXT:    mov R0, -20(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov R2, R0
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    mov R0, -12(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #3, @R0
; OPT-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    mov R3, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov -16(R5), R1                         ; 2-byte Folded Reload
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R1, R4
; OPT-NEXT:    bis #1, R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R1, @R3
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    cmp #12, R0
; OPT-NEXT:    bgt .LBB5_1
; OPT-NEXT:       ; %bb.2:                                ; %exit
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    sub #20, SP
; EIS-NEXT:    mov R0, -26(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov #0, R4
; EIS-NEXT:    mov 6(R5), R0
; EIS-NEXT:    mov R0, -22(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov 4(R5), R0
; EIS-NEXT:    mov R0, -24(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R4, -16(R5)                         ; 2-byte Folded Spill
; EIS-NEXT: .LBB5_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    mov R4, -20(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov #3, @R0
; EIS-NEXT:    mov -26(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R4
; EIS-NEXT:    sub R0, R4
; EIS-NEXT:    mov -22(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -24(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R0, R2
; EIS-NEXT:    mov R3, -14(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, -12(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R4, SP
; EIS-NEXT:    mov -14(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, @R4
; EIS-NEXT:    mov -14(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:       ; kill: def $r0 killed $r0 killed $r0_r1
; EIS-NEXT:    bis #1, R0
; EIS-NEXT:    mov -16(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R0, R2
; EIS-NEXT:    mov -14(R5), R1                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    add R0, R3
; EIS-NEXT:    mov -20(R5), R4                         ; 2-byte Folded Reload
; EIS-NEXT:    add #1, R4
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R0, -16(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    cmp #12, R4
; EIS-NEXT:    bgt .LBB5_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_loop>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 35 10 f0 ff  mov R0, 177760(R5)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 41 1d 06 00  mov 6(R5), R1
; OBJ-NEXT: 75 10 f2 ff  mov R1, 177762(R5)
; OBJ-NEXT: 41 1d 04 00  mov 4(R5), R1
; OBJ-NEXT: 75 10 f4 ff  mov R1, 177764(R5)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 75 10 f6 ff  mov R1, 177766(R5)
; OBJ-NEXT: 35 10 f8 ff  mov R0, 177770(R5)
; OBJ-NEXT: 00 01        br 1274 <vla_loop+0x32>
; OBJ-NEXT: 42 1d f8 ff  mov 177770(R5), R2
; OBJ-NEXT: 41 1d f6 ff  mov 177766(R5), R1
; OBJ-NEXT: 43 1d f2 ff  mov 177762(R5), R3
; OBJ-NEXT: 40 1d f0 ff  mov 177760(R5), R0
; OBJ-NEXT: b5 10 ea ff  mov R2, 177752(R5)
; OBJ-NEXT: 75 10 ec ff  mov R1, 177754(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f4 ff  mov 177764(R5), R0
; OBJ-NEXT: 42 10        mov R1, R2
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: c2 55 02 00  bis #2, R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: ca 10        mov R3, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 40 1d ea ff  mov 177752(R5), R0
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: 83 10        mov R2, R3
; OBJ-NEXT: c3 55 01 00  bis #1, R3
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d ec ff  mov 177754(R5), R0
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 75 10 ee ff  mov R1, 177756(R5)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: b5 10 f6 ff  mov R2, 177766(R5)
; OBJ-NEXT: 75 10 f8 ff  mov R1, 177770(R5)
; OBJ-NEXT: c0 25 0a 00  cmp #12, R0
; OBJ-NEXT: c0 06        bgt 1274 <vla_loop+0x32>
; OBJ-NEXT: 00 01        br 1476 <vla_loop+0xb4>
; OBJ-NEXT: 40 1d ee ff  mov 177756(R5), R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; stacksave/stackrestore вокруг VLA; libcall после восстановления.
define i16 @vla_ss(i16 %n, i16 %a, i16 %b) nounwind {
  %sp = call ptr @llvm.stacksave.p0()
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %x = sdiv i16 %a, %b
  store i16 %x, ptr %p, align 1
  call void @llvm.stackrestore.p0(ptr %sp)
  %y = srem i16 %a, %b
  %z = add i16 %x, %y
  ret i16 %z
}
; CHECK-LABEL: vla_ss:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 6(R5), R2
; CHECK-NEXT:    mov 4(R5), R1
; CHECK-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, R4
; CHECK-NEXT:    asl R4
; CHECK-NEXT:    bis #2, R4
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    sub R4, R3
; CHECK-NEXT:    mov R3, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R4
; CHECK-NEXT:    mov R2, @R4
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R4
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R4, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R4, @R3
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_ss:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov #3, @R1
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov R1, -12(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R4
; OPT-NEXT:    sub R0, R4
; OPT-NEXT:    mov R4, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 6(R5), R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov 4(R5), R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov R1, @R4
; OPT-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_ss:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov #3, @R1
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    bis #2, R1
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R0, -12(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R4
; EIS-NEXT:    sub R1, R4
; EIS-NEXT:    mov 6(R5), R1
; EIS-NEXT:    mov 4(R5), R0
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R1, R2
; EIS-NEXT:    mov R4, SP
; EIS-NEXT:    mov R2, @R4
; EIS-NEXT:    add R2, R3
; EIS-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R0, SP
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_ss>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 42 1d 06 00  mov 6(R5), R2
; OBJ-NEXT: 41 1d 04 00  mov 4(R5), R1
; OBJ-NEXT: 75 10 f4 ff  mov R1, 177764(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 40 1d f4 ff  mov 177764(R5), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c4 10        mov R3, R4
; OBJ-NEXT: c4 0c        asl R4
; OBJ-NEXT: c4 55 02 00  bis #2, R4
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 03 e1        sub R4, R3
; OBJ-NEXT: c6 10        mov R3, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 84 11        mov SP, R4
; OBJ-NEXT: 8c 10        mov R2, @R4
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 04 10        mov R0, R4
; OBJ-NEXT: 40 1d f4 ff  mov 177764(R5), R0
; OBJ-NEXT: 35 11 f6 ff  mov R4, 177766(R5)
; OBJ-NEXT: 0b 11        mov R4, @R3
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: vla_ss
; MIR:      [[V0:%0]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%1]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_im 1, [[V1]], 0, 3, implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__udivhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V2:%2]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V3:%3]]:gr16alloc = SHL16 [[V2]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V4:%4]]:gr16alloc = BIS_ir [[V3]], 2, implicit-def dead $psw
; MIR-NEXT:  [[V5:%5]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V6:%6]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V7:%7]]:gr16alloc = SUB_rr [[V6]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  $r6 = COPY [[V7]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V8:%8]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V9:%9]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V8]], 0, [[V9]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V10:%10]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  CALL &__divhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V11:%11]]:gr16alloc = COPY $r0
; MIR-NEXT:  MOV_mr 1, [[V7]], 0, [[V11]], implicit-def dead $psw :: (store (s16) into %ir.p, align 1)
; MIR-NEXT:  $r6 = COPY [[V5]]
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V12:%12]]:gr16alloc = COPY $r6
; MIR-NEXT:  MOV_mr 1, [[V12]], 0, [[V9]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  CALL &__modhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V13:%13]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V14:%14]]:gr16alloc = ADD_rr [[V11]], [[V13]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0

; То же в цикле: SP до цикла и после равны — разность stacksave равна 0
; (до фикса на -O1+ чтение stacksave попадало в кадр и стек утекал).
define i16 @vla_ss_loop(i16 %n, i16 %a, i16 %b) nounwind {
entry:
  %sp0 = call ptr @llvm.stacksave.p0()
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %sp = call ptr @llvm.stacksave.p0()
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %x = sdiv i16 %a, %b
  store i16 %x, ptr %p, align 1
  call void @llvm.stackrestore.p0(ptr %sp)
  %w = or i16 %x, 1
  %y = srem i16 %acc, %w
  %anext = add i16 %y, %x
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, 10
  br i1 %cc, label %loop, label %exit
exit:
  %sp1 = call ptr @llvm.stacksave.p0()
  %i0 = ptrtoint ptr %sp0 to i16
  %i1 = ptrtoint ptr %sp1 to i16
  %d = sub i16 %i1, %i0
  %r = add i16 %d, %anext
  ret i16 %r
}
; CHECK-LABEL: vla_ss_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #22, SP
; CHECK-NEXT:    mov R0, -24(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(R5), R0
; CHECK-NEXT:    mov R0, -22(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 4(R5), R0
; CHECK-NEXT:    mov R0, -20(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R1, -16(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB7_1
; CHECK-NEXT: .LBB7_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov -12(R5), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -14(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -22(R5), R4                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -24(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, -32(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, -30(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    asl R2
; CHECK-NEXT:    bis #2, R2
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    sub R2, R3
; CHECK-NEXT:    mov R3, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R2
; CHECK-NEXT:    mov R4, @R2
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov -32(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, @R3
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    mov R2, R3
; CHECK-NEXT:    bis #1, R3
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -30(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    mov R1, -26(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R2
; CHECK-NEXT:    mov R2, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #12, R0
; CHECK-NEXT:    bgt .LBB7_1
; CHECK-NEXT:    br .LBB7_2
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov -26(R5), R1                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov -16(R5), R2                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R0
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_ss_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    sub #12, SP
; OPT-NEXT:    mov R0, -14(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R0, -22(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov 6(R5), R0
; OPT-NEXT:    mov R0, -16(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov 4(R5), R0
; OPT-NEXT:    mov R0, -20(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov R1, R2
; OPT-NEXT: .LBB7_1:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #3, @R0
; OPT-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    mov R3, -12(R5)                         ; 2-byte Folded Spill
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    mov R3, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov -16(R5), R4                         ; 2-byte Folded Reload
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov -20(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    mov R4, @R3
; OPT-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; OPT-NEXT:    mov R0, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, R3
; OPT-NEXT:    bis #1, R3
; OPT-NEXT:    mov R3, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    add R4, R1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    cmp #12, R2
; OPT-NEXT:    bgt .LBB7_1
; OPT-NEXT:       ; %bb.2:                                ; %exit
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov -22(R5), R2                         ; 2-byte Folded Reload
; OPT-NEXT:    sub R2, R0
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_ss_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    sub #24, SP
; EIS-NEXT:    mov R0, -26(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov #0, R3
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov R0, -34(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov 6(R5), R0
; EIS-NEXT:    mov R0, -30(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov 4(R5), R0
; EIS-NEXT:    mov R0, -32(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R3, R2
; EIS-NEXT: .LBB7_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    mov R3, -16(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, -12(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov #3, @R0
; EIS-NEXT:    mov -26(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov R1, -14(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    sub R0, R1
; EIS-NEXT:    mov -30(R5), R0                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -32(R5), R4                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R4, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R0, R2
; EIS-NEXT:    mov R3, -24(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R2, -22(R5)                         ; 2-byte Folded Spill
; EIS-NEXT:    mov R1, SP
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    mov R2, R4
; EIS-NEXT:    bis #1, R4
; EIS-NEXT:    mov -16(R5), R2                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R4, R0
; EIS-NEXT:    mov -24(R5), R3                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -22(R5), R2                         ; 2-byte Folded Reload
; EIS-NEXT:    add R2, R1
; EIS-NEXT:    mov -12(R5), R2                         ; 2-byte Folded Reload
; EIS-NEXT:    mov -14(R5), R3                         ; 2-byte Folded Reload
; EIS-NEXT:    mov R3, SP
; EIS-NEXT:    add #1, R2
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    cmp #12, R2
; EIS-NEXT:    bgt .LBB7_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov SP, R2
; EIS-NEXT:    mov -34(R5), R3                         ; 2-byte Folded Reload
; EIS-NEXT:    sub R3, R2
; EIS-NEXT:    add R2, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_ss_loop>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 12 00  sub #22, SP
; OBJ-NEXT: 35 10 ec ff  mov R0, 177754(R5)
; OBJ-NEXT: 40 1d 06 00  mov 6(R5), R0
; OBJ-NEXT: 35 10 ee ff  mov R0, 177756(R5)
; OBJ-NEXT: 40 1d 04 00  mov 4(R5), R0
; OBJ-NEXT: 35 10 f0 ff  mov R0, 177760(R5)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 75 10 f2 ff  mov R1, 177762(R5)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 75 10 f4 ff  mov R1, 177764(R5)
; OBJ-NEXT: 35 10 f6 ff  mov R0, 177766(R5)
; OBJ-NEXT: 00 01        br 2014 <vla_ss_loop+0x3a>
; OBJ-NEXT: 42 1d f6 ff  mov 177766(R5), R2
; OBJ-NEXT: 41 1d f4 ff  mov 177764(R5), R1
; OBJ-NEXT: 44 1d ee ff  mov 177756(R5), R4
; OBJ-NEXT: 40 1d ec ff  mov 177754(R5), R0
; OBJ-NEXT: b5 10 e6 ff  mov R2, 177746(R5)
; OBJ-NEXT: 75 10 e8 ff  mov R1, 177750(R5)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 40 1d f0 ff  mov 177760(R5), R0
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c2 0c        asl R2
; OBJ-NEXT: c2 55 02 00  bis #2, R2
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 83 e0        sub R2, R3
; OBJ-NEXT: c6 10        mov R3, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 82 11        mov SP, R2
; OBJ-NEXT: 0a 11        mov R4, @R2
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: 40 1d e6 ff  mov 177746(R5), R0
; OBJ-NEXT: 8b 10        mov R2, @R3
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: 83 10        mov R2, R3
; OBJ-NEXT: c3 55 01 00  bis #1, R3
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d e8 ff  mov 177750(R5), R0
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 75 10 ea ff  mov R1, 177752(R5)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 02 10        mov R0, R2
; OBJ-NEXT: b5 10 f4 ff  mov R2, 177764(R5)
; OBJ-NEXT: 75 10 f6 ff  mov R1, 177766(R5)
; OBJ-NEXT: c0 25 0a 00  cmp #12, R0
; OBJ-NEXT: bf 06        bgt 2014 <vla_ss_loop+0x3a>
; OBJ-NEXT: 00 01        br 2220 <vla_ss_loop+0xbe>
; OBJ-NEXT: 41 1d ea ff  mov 177752(R5), R1
; OBJ-NEXT: 42 1d f2 ff  mov 177762(R5), R2
; OBJ-NEXT: 80 11        mov SP, R0
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; Настоящий вызов — первый оператор блока (цепочка — входной узел).
define i16 @vla_real(i16 %n, i16 %a, i16 %b) nounwind {
  call void @use(i16 %a)
  %c = udiv i16 %n, 3
  %m = or i16 %c, 1
  %p = alloca i16, i16 %m, align 1
  %q = sdiv i16 %a, %b
  store i16 %q, ptr %p, align 1
  %r = srem i16 %a, %b
  %z = add i16 %q, %r
  ret i16 %z
}
; CHECK-LABEL: vla_real:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R5, -(SP)
; CHECK-NEXT:    mov SP, R5
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, -14(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov 6(R5), R2
; CHECK-NEXT:    mov 4(R5), R0
; CHECK-NEXT:    mov R0, -12(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    jsr PC, use
; CHECK-NEXT:    mov -14(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov #3, @R1
; CHECK-NEXT:    jsr PC, __udivhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, R3
; CHECK-NEXT:    asl R3
; CHECK-NEXT:    bis #2, R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    sub R3, R1
; CHECK-NEXT:    mov R1, SP
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R3
; CHECK-NEXT:    mov R2, @R3
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov -12(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    mov R3, -10(R5)                         ; 2-byte Folded Spill
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov -10(R5), R0                         ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    mov R5, SP
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    mov (SP)+, R5
; CHECK-NEXT:    rts PC

; OPT-LABEL: vla_real:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov SP, R5
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    mov 4(R5), R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, use
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov #3, @R0
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __udivhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    asl R0
; OPT-NEXT:    bis #2, R0
; OPT-NEXT:    mov SP, R3
; OPT-NEXT:    sub R0, R3
; OPT-NEXT:    mov R3, SP
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 6(R5), R4
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov R0, R2
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov R4, @R0
; OPT-NEXT:    mov R2, @R3
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    add R2, R0
; OPT-NEXT:    mov R5, SP
; OPT-NEXT:    sub #10, SP
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    rts PC

; EIS-LABEL: vla_real:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov SP, R5
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov 4(R5), R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    jsr PC, use
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R0
; EIS-NEXT:    mov #3, @R0
; EIS-NEXT:    mov R2, R0
; EIS-NEXT:    jsr PC, __udivhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    asl R0
; EIS-NEXT:    bis #2, R0
; EIS-NEXT:    mov SP, R4
; EIS-NEXT:    sub R0, R4
; EIS-NEXT:    mov 6(R5), R0
; EIS-NEXT:    mov R1, R3
; EIS-NEXT:    sxt R2
; EIS-NEXT:    div R0, R2
; EIS-NEXT:    mov R4, SP
; EIS-NEXT:    mov R2, @R4
; EIS-NEXT:    add R2, R3
; EIS-NEXT:    mov R3, R0
; EIS-NEXT:    mov R5, SP
; EIS-NEXT:    sub #10, SP
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <vla_real>:
; OBJ-NEXT: 66 11        mov R5, -(SP)
; OBJ-NEXT: 85 11        mov SP, R5
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 35 10 f4 ff  mov R0, 177764(R5)
; OBJ-NEXT: 42 1d 06 00  mov 6(R5), R2
; OBJ-NEXT: 40 1d 04 00  mov 4(R5), R0
; OBJ-NEXT: 35 10 f6 ff  mov R0, 177766(R5)
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 use
; OBJ-NEXT: 40 1d f4 ff  mov 177764(R5), R0
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 15 03 00  mov #3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __udivhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: 43 10        mov R1, R3
; OBJ-NEXT: c3 0c        asl R3
; OBJ-NEXT: c3 55 02 00  bis #2, R3
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c1 e0        sub R3, R1
; OBJ-NEXT: 46 10        mov R1, SP
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 83 11        mov SP, R3
; OBJ-NEXT: 8b 10        mov R2, @R3
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 40 1d f6 ff  mov 177766(R5), R0
; OBJ-NEXT: f5 10 f8 ff  mov R3, 177770(R5)
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 40 1d f8 ff  mov 177770(R5), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 46 11        mov R5, SP
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 85 15        mov (SP)+, R5
; OBJ-NEXT: 87 00        rts PC

; Без VLA: два libcall'а — кадры не вложены друг в друга.
define i16 @two_libcalls(i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
  %x = sdiv i16 %a, %b
  %y = srem i16 %c, %d
  %z = add i16 %x, %y
  ret i16 %z
}
; CHECK-LABEL: two_libcalls:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov 22(SP), R2
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 16(SP), R3
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R3, @R1
; CHECK-NEXT:    jsr PC, __divhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __modhi3
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: two_libcalls:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    jsr PC, __divhi3
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov SP, R0
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    mov R2, @R0
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    jsr PC, __modhi3
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: two_libcalls:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    mov 14(SP), R3
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    sxt R0
; EIS-NEXT:    div R3, R0
; EIS-NEXT:    mov 20(SP), R2
; EIS-NEXT:    mov 16(SP), R3
; EIS-NEXT:    mov R3, R5
; EIS-NEXT:    sxt R4
; EIS-NEXT:    div R2, R4
; EIS-NEXT:    add R5, R0
; EIS-NEXT:       ; kill: def $r0 killed $r0 killed $r0_r1
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <two_libcalls>:
; OBJ-NEXT: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: c9 10        mov R3, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __divhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __modhi3
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
