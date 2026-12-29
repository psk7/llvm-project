; Сдвиги i16 на константу класса цикла (PDP11.md §8.1; шаг E3.11): без EIS
; величины 4..7 и 12..14 — цикл через SOB:
;     mov #n,Rc
;     1: <тело>
;     sob Rc,1b
; тело — один шаг таблицы E3.10: «asl R» / «asr R» / «clc; ror R». Проверки
; нуля нет (n >= 4). Счётчик и сдвигаемое значение — vreg с PHI в теле цикла
; (цикл полностью виден регаллокатору). Раскрытие — custom-вставка
; emitShiftLoop (циклу нужны новые блоки), поэтому MIR после ISel показывает
; УЖЕ раскрытый цикл: блоки, PHI, обратная ветвь DEC_r + BRCC_r (в команду
; SOB её сливает проход PDP11FormSOB после регаллокации; на -O0 копий между
; dec и ветвью нет только у коалесцера — там остаётся «dec; tst; bne»).
;
; Что закреплено:
;   * сами циклы — OPT -O2: «mov #n,Rc; метка; тело; sob»; CHECK -O0: та же
;     структура без слияния («dec; копии; tst; bne» — быстрый аллокатор);
;   * при +eis те же величины — «ash #±n» (+ «bic» для srl): EIS/EIS0 —
;     перекрёстная проверка, что EIS-путь не зависит от класса цикла;
;   * исходник жив дальше (результат в другом регистре);
;   * MIR после ISel (-O2, оба пайплайна): заголовки блоков, преемники
;     (self-loop), PHI в теле, DEC_r + BRCC_r;
;   * внутри цикла IR — вложенный SOB-цикл; внутри последовательности
;     вызова — размер кадра вызова новых блоков (дефект (b) E2.5);
;   * запись в память; давление регистров вокруг цикла; i8 (lshr на 5).
; Симулятор: e311-sim.py (и с --feat "-mattr=+eis").
; На инструментах E3.10 все эти функции — libcall'ы (тест красен на них).

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; Двойная проверка синтаксиса: ассемблерный вывод llc собирается НАШИМ
; ассемблером, листинги objdump побайтово равны (SOB в тексте собирается,
; дизассемблер печатает цель восьмеричным адресом; аннотация <функция+смещ.>
; закрепляет цель каждого sob — заголовок цикла).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; EIS (+eis): те же величины — «ash #±n» (+ «bic» для srl).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.eis.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o > %t.eis.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o | FileCheck %s --check-prefix=OBJE
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.eis.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.eis.o %t.eis.s
; RUN: llvm-objdump -d -r --mattr=+eis %t.eis.o | diff --strip-trailing-cr - %t.eis.dis
; MIR после ISel (-O2, оба пайплайна): УЖЕ раскрытый цикл — заголовки
; блоков, self-loop в преемниках, PHI в теле, обратная ветвь DEC_r + BRCC_r
; (в SOB её сливает проход PDP11FormSOB после регаллокации).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @sink(i16, i16)

; --- shl: вся таблица класса цикла --------------------------------------------
define i16 @sob_shl4(i16 %x) nounwind {
  %r = shl i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: sob_shl4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB0_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB0_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB0_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB0_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #4, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #4, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl4>:
; OBJE: 17 74 04 00  ash #4, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl5(i16 %x) nounwind {
  %r = shl i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: sob_shl5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB1_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB1_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB1_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB1_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #5, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #5, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl5>:
; OBJE: 17 74 05 00  ash #5, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl5
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl6(i16 %x) nounwind {
  %r = shl i16 %x, 6
  ret i16 %r
}
; CHECK-LABEL: sob_shl6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB2_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB2_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #6, R1
; OPT-NEXT: .LBB2_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB2_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl6>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl6+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #6, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #6, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl6>:
; OBJE: 17 74 06 00  ash #6, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl6
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl7(i16 %x) nounwind {
  %r = shl i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: sob_shl7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB3_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB3_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB3_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #7, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #7, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl7>:
; OBJE: 17 74 07 00  ash #7, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl7
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl12(i16 %x) nounwind {
  %r = shl i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: sob_shl12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB4_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB4_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB4_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB4_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #14, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #14, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl12>:
; OBJE: 17 74 0c 00  ash #14, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl12
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl13(i16 %x) nounwind {
  %r = shl i16 %x, 13
  ret i16 %r
}
; CHECK-LABEL: sob_shl13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB5_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB5_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl13:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB5_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl13+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #15, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #15, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl13>:
; OBJE: 17 74 0d 00  ash #15, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl13
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 13, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_shl14(i16 %x) nounwind {
  %r = shl i16 %x, 14
  ret i16 %r
}
; CHECK-LABEL: sob_shl14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #16, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB6_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB6_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #16, R1
; OPT-NEXT: .LBB6_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB6_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0e 00  mov #16, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl14+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #16, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #16, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl14>:
; OBJE: 17 74 0e 00  ash #16, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl14
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 14, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- sra ----------------------------------------------------------------------
define i16 @sob_sra4(i16 %x) nounwind {
  %r = ashr i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: sob_sra4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB7_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB7_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB7_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB7_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-4, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-4, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra4>:
; OBJE: 17 74 fc ff  ash #177774, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra5(i16 %x) nounwind {
  %r = ashr i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: sob_sra5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB8_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB8_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB8_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB8_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra5>:
; OBJE: 17 74 fb ff  ash #177773, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra5
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra6(i16 %x) nounwind {
  %r = ashr i16 %x, 6
  ret i16 %r
}
; CHECK-LABEL: sob_sra6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #6, R1
; OPT-NEXT: .LBB9_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB9_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra6>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra6+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-6, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-6, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra6>:
; OBJE: 17 74 fa ff  ash #177772, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra6
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra7(i16 %x) nounwind {
  %r = ashr i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: sob_sra7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB10_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB10_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB10_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB10_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-7, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-7, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra7>:
; OBJE: 17 74 f9 ff  ash #177771, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra7
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra12(i16 %x) nounwind {
  %r = ashr i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: sob_sra12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB11_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB11_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB11_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB11_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-14, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-14, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra12>:
; OBJE: 17 74 f4 ff  ash #177764, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra12
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra13(i16 %x) nounwind {
  %r = ashr i16 %x, 13
  ret i16 %r
}
; CHECK-LABEL: sob_sra13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB12_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB12_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra13:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB12_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB12_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra13+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-15, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-15, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra13>:
; OBJE: 17 74 f3 ff  ash #177763, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra13
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 13, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra14(i16 %x) nounwind {
  %r = ashr i16 %x, 14
  ret i16 %r
}
; CHECK-LABEL: sob_sra14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #16, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB13_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB13_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #16, R1
; OPT-NEXT: .LBB13_1:
; OPT-NEXT:    asr R0
; OPT-NEXT:    sob R1, .LBB13_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0e 00  mov #16, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra14+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-16, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-16, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra14>:
; OBJE: 17 74 f2 ff  ash #177762, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra14
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 14, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- srl ----------------------------------------------------------------------
define i16 @sob_srl4(i16 %x) nounwind {
  %r = lshr i16 %x, 4
  ret i16 %r
}
; CHECK-LABEL: sob_srl4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB14_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB14_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl4:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #4, R1
; OPT-NEXT: .LBB14_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB14_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl4+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-4, R0
; EIS-NEXT:    bic #170000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-4, R0
; EIS0-NEXT:    bic #170000, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl4>:
; OBJE: 17 74 fc ff  ash #177774, R0
; OBJE-NEXT: c0 45 00 f0  bic #170000, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl5(i16 %x) nounwind {
  %r = lshr i16 %x, 5
  ret i16 %r
}
; CHECK-LABEL: sob_srl5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB15_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB15_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB15_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB15_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl5+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    bic #174000, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl5>:
; OBJE: 17 74 fb ff  ash #177773, R0
; OBJE-NEXT: c0 45 00 f8  bic #174000, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl5
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl6(i16 %x) nounwind {
  %r = lshr i16 %x, 6
  ret i16 %r
}
; CHECK-LABEL: sob_srl6:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB16_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB16_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl6:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #6, R1
; OPT-NEXT: .LBB16_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB16_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl6>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl6+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-6, R0
; EIS-NEXT:    bic #176000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-6, R0
; EIS0-NEXT:    bic #176000, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl6>:
; OBJE: 17 74 fa ff  ash #177772, R0
; OBJE-NEXT: c0 45 00 fc  bic #176000, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl6
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl7(i16 %x) nounwind {
  %r = lshr i16 %x, 7
  ret i16 %r
}
; CHECK-LABEL: sob_srl7:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB17_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB17_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl7:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #7, R1
; OPT-NEXT: .LBB17_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB17_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl7>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl7+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-7, R0
; EIS-NEXT:    bic #177000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-7, R0
; EIS0-NEXT:    bic #177000, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl7>:
; OBJE: 17 74 f9 ff  ash #177771, R0
; OBJE-NEXT: c0 45 00 fe  bic #177000, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl7
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl12(i16 %x) nounwind {
  %r = lshr i16 %x, 12
  ret i16 %r
}
; CHECK-LABEL: sob_srl12:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #14, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB18_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl12:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #14, R1
; OPT-NEXT: .LBB18_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB18_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl12>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0c 00  mov #14, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl12+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-14, R0
; EIS-NEXT:    bic #177760, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-14, R0
; EIS0-NEXT:    bic #177760, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl12>:
; OBJE: 17 74 f4 ff  ash #177764, R0
; OBJE-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl12
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 12, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl13(i16 %x) nounwind {
  %r = lshr i16 %x, 13
  ret i16 %r
}
; CHECK-LABEL: sob_srl13:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #15, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB19_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB19_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl13:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #15, R1
; OPT-NEXT: .LBB19_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB19_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0d 00  mov #15, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl13+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-15, R0
; EIS-NEXT:    bic #177770, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-15, R0
; EIS0-NEXT:    bic #177770, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl13>:
; OBJE: 17 74 f3 ff  ash #177763, R0
; OBJE-NEXT: c0 45 f8 ff  bic #177770, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl13
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 13, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl14(i16 %x) nounwind {
  %r = lshr i16 %x, 14
  ret i16 %r
}
; CHECK-LABEL: sob_srl14:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov #16, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB20_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB20_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl14:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov #16, R1
; OPT-NEXT: .LBB20_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB20_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl14>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c0 15 0e 00  mov #16, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl14+0x14>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-16, R0
; EIS-NEXT:    bic #177774, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-16, R0
; EIS0-NEXT:    bic #177774, R0
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl14>:
; OBJE: 17 74 f2 ff  ash #177762, R0
; OBJE-NEXT: c0 45 fc ff  bic #177774, R0
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl14
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 14, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- исходник жив дальше: результат в другом регистре -------------------------
define i16 @sob_shl5_live(i16 %x, i16 %y) nounwind {
  %r = shl i16 %x, 5
  %s = or i16 %r, %y
  %t = xor i16 %s, %x
  ret i16 %t
}
; CHECK-LABEL: sob_shl5_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB21_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB21_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis R2, R0
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl5_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #5, R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB21_1:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R2, .LBB21_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    bis R2, R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl5_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl5_live+0x22>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 80 50        bis R2, R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl5_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ash #5, R1
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    bis R1, R2
; EIS-NEXT:    xor R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl5_live:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash #5, R0
; EIS0-NEXT:    bis R2, R0
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl5_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 17 74 05 00  ash #5, R0
; OBJE-NEXT: 80 50        bis R2, R0
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl5_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = BIS_rr [[V4]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = XOR_rr [[V8]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_sra6_live(i16 %x, i16 %y) nounwind {
  %r = ashr i16 %x, 6
  %s = sub i16 %r, %y
  %t = add i16 %s, %x
  ret i16 %t
}
; CHECK-LABEL: sob_sra6_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB22_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asr R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB22_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    sub R2, R0
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_sra6_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #6, R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB22_1:
; OPT-NEXT:    asr R1
; OPT-NEXT:    sob R2, .LBB22_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    sub R2, R1
; OPT-NEXT:    add R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_sra6_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 81 0c        asr R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_sra6_live+0x22>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 80 e0        sub R2, R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_sra6_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ash #-6, R1
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    sub R2, R1
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_sra6_live:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash #-6, R0
; EIS0-NEXT:    sub R2, R0
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_sra6_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 17 74 fa ff  ash #177772, R0
; OBJE-NEXT: 80 e0        sub R2, R0
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_sra6_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V4]]:gr16alloc = ASR_r [[V3]], implicit-def $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = SUB_rr [[V4]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_rr [[V8]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


define i16 @sob_srl7_live(i16 %x, i16 %y) nounwind {
  %r = lshr i16 %x, 7
  %s = add i16 %r, %y
  %t = xor i16 %s, %x
  ret i16 %t
}
; CHECK-LABEL: sob_srl7_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB23_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB23_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add R2, R0
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_srl7_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov #7, R2
; OPT-NEXT:    mov R0, R1
; OPT-NEXT: .LBB23_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R1
; OPT-NEXT:    sob R2, .LBB23_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov 6(SP), R2
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    xor R0, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_srl7_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_srl7_live+0x22>
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 80 60        add R2, R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_srl7_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    ash #-7, R1
; EIS-NEXT:    bic #177000, R1
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    add R1, R2
; EIS-NEXT:    xor R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_srl7_live:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash #-7, R0
; EIS0-NEXT:    bic #177000, R0
; EIS0-NEXT:    add R2, R0
; EIS0-NEXT:    xor R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_srl7_live>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: 17 74 f9 ff  ash #177771, R0
; OBJE-NEXT: c0 45 00 fe  bic #177000, R0
; OBJE-NEXT: 80 60        add R2, R0
; OBJE-NEXT: 40 78        xor R1, R0
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_srl7_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V4:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V4]]:gr16alloc = ROR_r [[V3]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V6]]:gr16alloc = DEC_r [[V5]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V6]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V4]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = XOR_rr [[V8]], [[V0]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


; --- в памяти -----------------------------------------------------------------
define i16 @sob_store_shl(ptr %p, i16 %x) nounwind {
  %r = shl i16 %x, 6
  store i16 %r, ptr %p
  ret i16 %r
}
; CHECK-LABEL: sob_store_shl:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #10, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R1
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB24_1:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB24_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, @R1
; CHECK-NEXT:    add #10, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_store_shl:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov 6(SP), R1
; OPT-NEXT:    mov #6, R2
; OPT-NEXT: .LBB24_1:
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R2, .LBB24_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov R1, @R0
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_store_shl>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 08 00  sub #10, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_store_shl+0x1a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 09 10        mov R0, @R1
; OBJ-NEXT: c6 65 08 00  add #10, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_store_shl:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    ash #6, R1
; EIS-NEXT:    mov R1, @R0
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_store_shl:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 4(SP), R0
; EIS0-NEXT:    ash #6, R0
; EIS0-NEXT:    mov R0, @R1
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_store_shl>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJE-NEXT: 17 74 06 00  ash #6, R0
; OBJE-NEXT: 09 10        mov R0, @R1
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_store_shl
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V5]]:gr16alloc = ASL_r [[V4]], implicit-def $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  MOV_mr 1, [[V0]], 0, [[V5]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0


; --- внутри последовательности вызова -----------------------------------------
; Планировщик -O1+ может втащить сдвиг между ADJCALLSTACKDOWN и CALL: новые
; блоки цикла обязаны нести размер кадра вызова (дефект (b) E2.5).
define i16 @sob_shl_call(i16 %x, i16 %y) nounwind {
  %r = shl i16 %x, 5
  %s = call i16 @sink(i16 %r, i16 %y)
  ret i16 %s
}
; CHECK-LABEL: sob_shl_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB25_1:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB25_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, sink
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl_call:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov R2, @R1
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB25_1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    sob R1, .LBB25_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    jsr PC, sink
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl_call>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl_call+0x1e>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl_call:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    ash #5, R0
; EIS-NEXT:    jsr PC, sink
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl_call:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    tst -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    ash #5, R0
; EIS0-NEXT:    mov SP, R1
; EIS0-NEXT:    mov R2, @R1
; EIS0-NEXT:    jsr PC, sink
; EIS0-NEXT:    tst (SP)+
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl_call>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 0b        tst -(SP)
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 17 74 05 00  ash #5, R0
; OBJE-NEXT: 81 11        mov SP, R1
; OBJE-NEXT: 89 10        mov R2, @R1
; OBJE-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJE-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 sink
; OBJE-NEXT: d6 0b        tst (SP)+
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl_call
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, killed [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = DEC_r [[V7]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V8]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  CALL @sink, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0


; --- внутри цикла IR: вложенный SOB-цикл --------------------------------------
define i16 @sob_shl_in_loop(i16 %x, i16 %n) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %t = add i16 %i, %x
  %s = shl i16 %t, 5
  %anext = xor i16 %acc, %s
  %inext = add i16 %i, 1
  %cc = icmp slt i16 %inext, %n
  br i1 %cc, label %loop, label %exit
exit:
  ret i16 %anext
}
; CHECK-LABEL: sob_shl_in_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB26_1
; CHECK-NEXT: .LBB26_1:
; CHECK-NEXT:       ; =>This Loop Header: Depth=1
; CHECK-NEXT:       ;     Child Loop BB26_2 Depth 2
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add R0, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB26_2:
; CHECK-NEXT:       ;   Parent Loop BB26_1 Depth=1
; CHECK-NEXT:       ; =>  This Inner Loop Header: Depth=2
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB26_2
; CHECK-NEXT:       ; %bb.3:                                ; %loop
; CHECK-NEXT:       ;   in Loop: Header=BB26_1 Depth=1
; CHECK-NEXT:    mov 16(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R3, R2
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    blt .LBB26_1
; CHECK-NEXT:    br .LBB26_4
; CHECK-NEXT: .LBB26_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_shl_in_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    mov #5, R3
; OPT-NEXT: .LBB26_1:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    asl R1
; OPT-NEXT:    sob R3, .LBB26_1
; OPT-NEXT:       ; %bb.2:                                ; %entry
; OPT-NEXT:    mov R0, R3
; OPT-NEXT: .LBB26_3:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    xor R1, R0
; OPT-NEXT:    add #40, R1
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R2
; OPT-NEXT:    blt .LBB26_3
; OPT-NEXT:       ; %bb.4:                                ; %exit
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_shl_in_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 14 00  sub #24, SP
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sob_shl_in_loop+0x26>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 01 60        add R0, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_shl_in_loop+0x48>
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 83 1d 02 00  mov 2(SP), R3
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: c2 78        xor R3, R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: cc 05        blt {{[0-7]+}} <sob_shl_in_loop+0x26>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <sob_shl_in_loop+0x90>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 14 00  add #24, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_shl_in_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    ash #5, R1
; EIS-NEXT:    mov R0, R3
; EIS-NEXT: .LBB26_1:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    xor R1, R0
; EIS-NEXT:    add #40, R1
; EIS-NEXT:    add #1, R3
; EIS-NEXT:    cmp R3, R2
; EIS-NEXT:    blt .LBB26_1
; EIS-NEXT:       ; %bb.2:                                ; %exit
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_shl_in_loop:
; EIS0:       ; %bb.0:                                ; %entry
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    sub #12, SP
; EIS0-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov #0, R0
; EIS0-NEXT:    mov 24(SP), R1
; EIS0-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    br .LBB26_1
; EIS0-NEXT: .LBB26_1:
; EIS0-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS0-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 10(SP), R2                          ; 2-byte Folded Reload
; EIS0-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov 2(SP), R4                           ; 2-byte Folded Reload
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    add R4, R3
; EIS0-NEXT:    ash #5, R3
; EIS0-NEXT:    xor R3, R2
; EIS0-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    add #1, R0
; EIS0-NEXT:    mov R0, R3
; EIS0-NEXT:    mov R3, 6(SP)                           ; 2-byte Folded Spill
; EIS0-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; EIS0-NEXT:    cmp R0, R1
; EIS0-NEXT:    blt .LBB26_1
; EIS0-NEXT:    br .LBB26_2
; EIS0-NEXT: .LBB26_2:
; EIS0-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; EIS0-NEXT:    add #12, SP
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_shl_in_loop>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: c6 e5 0a 00  sub #12, SP
; OBJE-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJE-NEXT: c0 15 00 00  mov #0, R0
; OBJE-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJE-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJE-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJE-NEXT: 00 01        br {{[0-7]+}} <sob_shl_in_loop+0x28>
; OBJE-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJE-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJE-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJE-NEXT: 84 1d 02 00  mov 2(SP), R4
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: 03 61        add R4, R3
; OBJE-NEXT: d7 74 05 00  ash #5, R3
; OBJE-NEXT: c2 78        xor R3, R2
; OBJE-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJE-NEXT: c0 65 01 00  add #1, R0
; OBJE-NEXT: 03 10        mov R0, R3
; OBJE-NEXT: f6 10 06 00  mov R3, 6(SP)
; OBJE-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJE-NEXT: 01 20        cmp R0, R1
; OBJE-NEXT: e8 05        blt {{[0-7]+}} <sob_shl_in_loop+0x28>
; OBJE-NEXT: 00 01        br {{[0-7]+}} <sob_shl_in_loop+0x5a>
; OBJE-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJE-NEXT: c6 65 0a 00  add #12, SP
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_shl_in_loop
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V0]], %bb.{{[0-9]+}}, [[V6:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = PHI [[V3]], %bb.{{[0-9]+}}, [[V8:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6]]:gr16alloc = ASL_r [[V5]], implicit-def $psw
; MIR-NEXT:  [[V8]]:gr16alloc = DEC_r [[V7]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V8]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      bb.[[LOOP1:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP1]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V10:%[0-9]+]]:gr16alloc = PHI [[V6]], %bb.{{[0-9]+}}, [[V11:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V13:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V15:%[0-9]+]], %bb.[[LOOP1]]
; MIR-NEXT:  [[V15]]:gr16alloc = XOR_rr [[V14]], [[V10]], implicit-def dead $psw
; MIR-NEXT:  [[V11]]:gr16alloc = ADD_ir [[V10]], 32, implicit-def dead $psw
; MIR-NEXT:  [[V13]]:gr16alloc = ADD_ir [[V12]], 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_rr 397, [[V13]], [[V2]], %bb.[[LOOP1]], implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0


; --- давление регистров вокруг цикла ------------------------------------------
define i16 @sob_pressure(i16 %a, i16 %b, i16 %c, i16 %d, i16 %e) nounwind {
  %p = add i16 %a, %b
  %q = xor i16 %b, %c
  %r = sub i16 %c, %d
  %s = shl i16 %d, 6
  %t = or i16 %e, 1
  %u = add i16 %p, %q
  %v = xor i16 %r, %s
  %w = add i16 %u, %t
  %z = add i16 %v, %w
  ret i16 %z
}
; CHECK-LABEL: sob_pressure:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    mov R4, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov 36(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov 32(SP), R0
; CHECK-NEXT:    mov 30(SP), R2
; CHECK-NEXT:    add R2, R3
; CHECK-NEXT:    mov R3, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    xor R0, R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT: .LBB27_1:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB27_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R3                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R4                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    bis #1, R2
; CHECK-NEXT:    add R4, R1
; CHECK-NEXT:    xor R3, R0
; CHECK-NEXT:    add R2, R1
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R4
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_pressure:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov 10(SP), R2
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov 12(SP), R0
; OPT-NEXT:    xor R0, R2
; OPT-NEXT:    add R1, R2
; OPT-NEXT:    mov 16(SP), R1
; OPT-NEXT:    bis #1, R1
; OPT-NEXT:    add R2, R1
; OPT-NEXT:    mov 14(SP), R2
; OPT-NEXT:    sub R2, R0
; OPT-NEXT:    mov #6, R3
; OPT-NEXT: .LBB27_1:
; OPT-NEXT:    asl R2
; OPT-NEXT:    sob R3, .LBB27_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    xor R2, R0
; OPT-NEXT:    add R1, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_pressure>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: 26 11        mov R4, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: 80 1d 1e 00  mov 36(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 80 1d 1a 00  mov 32(SP), R0
; OBJ-NEXT: 82 1d 18 00  mov 30(SP), R2
; OBJ-NEXT: 83 60        add R2, R3
; OBJ-NEXT: f6 10 04 00  mov R3, 4(SP)
; OBJ-NEXT: 02 78        xor R0, R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: c1 0c        asl R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f1 02        bne {{[0-7]+}} <sob_pressure+0x40>
; OBJ-NEXT: 83 1d 00 00  mov 0(SP), R3
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 84 1d 06 00  mov 6(SP), R4
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: c2 55 01 00  bis #1, R2
; OBJ-NEXT: 01 61        add R4, R1
; OBJ-NEXT: c0 78        xor R3, R0
; OBJ-NEXT: 81 60        add R2, R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 84 15        mov (SP)+, R4
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_pressure:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 6(SP), R2
; EIS-NEXT:    add R2, R0
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    xor R1, R2
; EIS-NEXT:    add R2, R0
; EIS-NEXT:    mov 14(SP), R2
; EIS-NEXT:    bis #1, R2
; EIS-NEXT:    add R2, R0
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    sub R2, R1
; EIS-NEXT:    ash #6, R2
; EIS-NEXT:    xor R1, R2
; EIS-NEXT:    add R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_pressure:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R3, -(SP)
; EIS0-NEXT:    mov R4, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 20(SP), R2
; EIS0-NEXT:    mov 16(SP), R3
; EIS0-NEXT:    mov 14(SP), R0
; EIS0-NEXT:    mov 12(SP), R4
; EIS0-NEXT:    add R4, R1
; EIS0-NEXT:    xor R0, R4
; EIS0-NEXT:    sub R3, R0
; EIS0-NEXT:    ash #6, R3
; EIS0-NEXT:    bis #1, R2
; EIS0-NEXT:    add R4, R1
; EIS0-NEXT:    xor R3, R0
; EIS0-NEXT:    add R2, R1
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov (SP)+, R4
; EIS0-NEXT:    mov (SP)+, R3
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_pressure>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: a6 10        mov R2, -(SP)
; OBJE-NEXT: e6 10        mov R3, -(SP)
; OBJE-NEXT: 26 11        mov R4, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 82 1d 10 00  mov 20(SP), R2
; OBJE-NEXT: 83 1d 0e 00  mov 16(SP), R3
; OBJE-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJE-NEXT: 84 1d 0a 00  mov 12(SP), R4
; OBJE-NEXT: 01 61        add R4, R1
; OBJE-NEXT: 04 78        xor R0, R4
; OBJE-NEXT: c0 e0        sub R3, R0
; OBJE-NEXT: d7 74 06 00  ash #6, R3
; OBJE-NEXT: c2 55 01 00  bis #1, R2
; OBJE-NEXT: 01 61        add R4, R1
; OBJE-NEXT: c0 78        xor R3, R0
; OBJE-NEXT: 81 60        add R2, R1
; OBJE-NEXT: 40 60        add R1, R0
; OBJE-NEXT: 84 15        mov (SP)+, R4
; OBJE-NEXT: 83 15        mov (SP)+, R3
; OBJE-NEXT: 82 15        mov (SP)+, R2
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_pressure
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = ADD_rr [[V0]], [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = XOR_rr [[V1]], [[V3]], implicit-def dead $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_rr [[V2]], killed [[V4]], implicit-def dead $psw
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = BIS_ir [[V6]], 1, implicit-def dead $psw
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_rr [[V5]], killed [[V7]], implicit-def dead $psw
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = SUB_rr [[V3]], [[V9]], implicit-def dead $psw
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V13:%[0-9]+]]:gr16alloc = PHI [[V9]], %bb.{{[0-9]+}}, [[V14:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = PHI [[V11]], %bb.{{[0-9]+}}, [[V16:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V14]]:gr16alloc = ASL_r [[V13]], implicit-def $psw
; MIR-NEXT:  [[V16]]:gr16alloc = DEC_r [[V15]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V16]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = XOR_rr [[V10]], killed [[V14]], implicit-def dead $psw
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = ADD_rr [[V17]], killed [[V8]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V18]]
; MIR-NEXT:  RET implicit $r0


; --- i8: сдвиг.promoted-значения, младший байт результата ---------------------
define i8 @sob_lshr8_5(i8 %x) nounwind {
  %r = lshr i8 %x, 5
  ret i8 %r
}
; CHECK-LABEL: sob_lshr8_5:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #6, SP
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    bic #177437, R1
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB28_1:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    clc
; CHECK-NEXT:    ror R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    dec R0
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB28_1
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sob_lshr8_5:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    bic #177437, R0
; OPT-NEXT:    mov #5, R1
; OPT-NEXT: .LBB28_1:
; OPT-NEXT:    clc
; OPT-NEXT:    ror R0
; OPT-NEXT:    sob R1, .LBB28_1
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sob_lshr8_5>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 06 00  sub #6, SP
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: c1 45 1f ff  bic #177437, R1
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 01 0c        ror R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 0a        dec R0
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: f0 02        bne {{[0-7]+}} <sob_lshr8_5+0x18>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 06 00  add #6, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; EIS-LABEL: sob_lshr8_5:
; EIS:       ; %bb.0:
; EIS-NEXT:    bic #177437, R0
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sob_lshr8_5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    bic #177437, R0
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    bic #174000, R0
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJE-LABEL: {{[0-9a-f]+}} <sob_lshr8_5>:
; OBJE: 66 10        mov R1, -(SP)
; OBJE-NEXT: 01 10        mov R0, R1
; OBJE-NEXT: 40 10        mov R1, R0
; OBJE-NEXT: c0 45 1f ff  bic #177437, R0
; OBJE-NEXT: 17 74 fb ff  ash #177773, R0
; OBJE-NEXT: c0 45 00 f8  bic #174000, R0
; OBJE-NEXT: 81 15        mov (SP)+, R1
; OBJE-NEXT: 87 00        rts PC

; MIR-LABEL: name: sob_lshr8_5
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65311, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def $psw
; MIR:      bb.[[LOOP:[0-9]+]]{{.*}}:
; MIR-NEXT:  successors: %bb.[[LOOP]]{{\([^)]*\)}}, %bb.{{[0-9]+}}{{\([^)]*\)}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V5:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V7:%[0-9]+]], %bb.[[LOOP]]
; MIR-NEXT:  CLC_cg implicit-def $psw
; MIR-NEXT:  [[V5]]:gr16alloc = ROR_r [[V4]], implicit-def $psw, implicit $psw
; MIR-NEXT:  [[V7]]:gr16alloc = DEC_r [[V6]], implicit-def $psw
; MIR-NEXT:  BRCC_r 401, [[V7]], %bb.[[LOOP]], implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0

