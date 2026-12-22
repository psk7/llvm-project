; ЭТАПЫ E2.7/E3.3/E3.5 (PDP11-STATE.md §4): СКВОЗНАЯ ПЕРЕДАЧА i32/i64 —
; ПОЗИТИВНЫЙ КОНТРОЛЬ (бывший i32-diag.ll).
;
; Когда-то здесь были честные диагностики «до E3» для нелегального i32/i64
; (легален только i16, §7.4); они сняты по шагам: ADD/SUB — E3.3 (цепочки
; ADD/ADC и SUB/SBC, позитивные тесты i32.ll, i64.ll, i64-carry.ll), ветвление
; по сравнению — E3.4 (i32.ll, i64.ll: цепочки «CMP слова; Bcc»), значение
; сравнения (setcc/select/zext/sext, i1-аргумент и i1-возврат, бит
; переполнения) — E3.5 (i32.ll, i64.ll: та же цепочка + ромб значений). После
; E3.5 целевых отказов «до E3» не осталось; тест переименован и содержит
; только положительный контроль сквозной передачи.
;
; Что остаётся ЛЕГАЛЬНЫМ без целевого кода (генерик-сплит): load/store i32/i64
; и сквозная передача аргументов и результатов словами LE (аргументы — с
; конца: старшее слово по бóльшему адресу кадра). Числа в выводе восьмеричные.
;
; RUN: split-file %s %t
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %t/legal.ll | FileCheck %s --check-prefix=LEGAL
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %t/legal.ll | FileCheck %s --check-prefix=LEGAL
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %t/legal.ll
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %t/legal.ll
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ

; Сквозная передача: %x словами 2(SP)/4(SP) → R0/R1, без пролога.
; LEGAL-LABEL: passthrough:
; LEGAL:      mov 4(SP), R1
; LEGAL-NEXT: mov 2(SP), R0
; LEGAL-NEXT: rts PC
;
; load/store i32 — генерик-сплит на два слова (младшее — по младшему
; адресу, little-endian): одна бесполезная пара «mov R1,@#g+2; mov R0,@#g;
; mov @#g,R0» остаётся от store+load на -O0.
; LEGAL-LABEL: ldst:
; LEGAL:      mov R1, @#g+2
; LEGAL-NEXT: mov R0, @#g
; LEGAL-NEXT: mov @#g, R0
; LEGAL-NEXT: mov @#g+2, R1
; LEGAL-NEXT: rts PC
;
; i64: alloca на 10₈ = 8 байт, слова LE: R0..R3 → 0..6(SP) и обратно.
; LEGAL-LABEL: ldst64:
; LEGAL:      mov 20(SP), R3
; LEGAL:      mov 12(SP), R0
; LEGAL-NEXT: mov R3, 6(SP)
; LEGAL-NEXT: mov R2, 4(SP)
; LEGAL-NEXT: mov R1, 2(SP)
; LEGAL-NEXT: mov R0, 0(SP)
; LEGAL-NEXT: mov 0(SP), R0
; LEGAL-NEXT: mov 2(SP), R1
; LEGAL-NEXT: mov 4(SP), R2
; LEGAL-NEXT: mov 6(SP), R3
;
; zext i16 → i32: младшее слово = %a, старшее = 0 (это НЕ ADD/SUB — легально).
; LEGAL-LABEL: splitadd:
; LEGAL:      mov R0, @#g
; LEGAL-NEXT: mov #0, @#g+2
; LEGAL-NEXT: rts PC
;
; Байты (round-trip, objdump с релокациями): mov R1,@#g+2 = 5f 10 00 00
; + R_PDP11_16 g+0x2 (режим 37, доп. слово — релокация); mov R0,@#g = 1f 10;
; mov #0,@#g+2 = df 15 00 00 00 00 (режим 27 + 37).
; OBJ: <ldst>:
; OBJ: 5f 10 00 00   mov R1, @#0
; OBJ-NEXT: R_PDP11_16 g+0x2
; OBJ: 1f 10 00 00   mov R0, @#0
; OBJ-NEXT: R_PDP11_16 g
; OBJ: <splitadd>:
; OBJ: 1f 10 00 00   mov R0, @#0
; OBJ-NEXT: R_PDP11_16 g
; OBJ: df 15 00 00 00 00   mov #0, @#0
; OBJ-NEXT: R_PDP11_16 g+0x2

;--- legal.ll
@g = global i32 0

define i32 @passthrough(i32 %x) nounwind {
  ret i32 %x
}

define i32 @ldst(i32 %v) nounwind {
  store i32 %v, ptr @g
  %w = load i32, ptr @g
  ret i32 %w
}

define i64 @ldst64(i64 %v) nounwind {
  %p = alloca i64
  store i64 %v, ptr %p
  %w = load i64, ptr %p
  ret i64 %w
}

define void @splitadd(i16 %a) nounwind {
  %e = zext i16 %a to i32
  store i32 %e, ptr @g
  ret void
}
