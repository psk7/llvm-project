; ЭТАП E2.7 (PDP11-STATE.md §4): ЧЕСТНЫЕ ДИАГНОСТИКИ «ДО E3» ДЛЯ i32/i64
; (рамки E2: легален только i16, §7.4; критерий плана E2.7 — «проверка
; фатальной диагностики i32-add → до E3»).
;
; Арифметика ADD/SUB перехватывается на типовой легализации
; (PDP11TargetLowering::ReplaceNodeResults — результат i32/i64 нелегален),
; сравнения SETCC/BR_CC — на расширении операндов (LowerOperation):
; ДО генерик-расщепления, которое дало бы SETCC/zext-цепочки вместо
; ADC/SBC и нецелевые select_cc-деревья вместо пословных CMP. Полная
; реализация — этап E3.
;
; Что остаётся ЛЕГАЛЬНЫМ на E2 (положительный контроль, секция legal):
; генерик-сплит load/store i32/i64 и сквозная передача аргументов и
; результатов словами LE (аргументы — с конца: старшее слово по бóльшему
; адресу кадра). Числа в выводе восьмеричные.
;
; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/add32.ll 2>&1 | FileCheck %s --check-prefix=ARITH
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/add32.ll 2>&1 | FileCheck %s --check-prefix=ARITH
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -enable-new-pm -o - %t/add32.ll 2>&1 | FileCheck %s --check-prefix=ARITH
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/sub64.ll 2>&1 | FileCheck %s --check-prefix=ARITH
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/sub64.ll 2>&1 | FileCheck %s --check-prefix=ARITH
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/cmp32.ll 2>&1 | FileCheck %s --check-prefix=CMP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/cmp32.ll 2>&1 | FileCheck %s --check-prefix=CMP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -enable-new-pm -o - %t/cmp32.ll 2>&1 | FileCheck %s --check-prefix=CMP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/br64.ll 2>&1 | FileCheck %s --check-prefix=CMP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/br64.ll 2>&1 | FileCheck %s --check-prefix=CMP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %t/legal.ll | FileCheck %s --check-prefix=LEGAL
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %t/legal.ll | FileCheck %s --check-prefix=LEGAL
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %t/legal.ll
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %t/legal.ll
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ

; ARITH: LLVM ERROR: PDP11: ADD/SUB i32/i64 {{.*}}E3
; CMP: LLVM ERROR: PDP11: сравнения i32/i64 {{.*}}E3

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

;--- add32.ll
define i32 @f(i32 %a, i32 %b) nounwind {
  %s = add i32 %a, %b
  ret i32 %s
}

;--- sub64.ll
define i64 @f(i64 %a, i64 %b) nounwind {
  %d = sub i64 %a, %b
  ret i64 %d
}

;--- cmp32.ll
define i16 @f(i32 %a, i32 %b) nounwind {
  %c = icmp slt i32 %a, %b
  %z = zext i1 %c to i16
  ret i16 %z
}

;--- br64.ll
define void @f(i64 %a, i64 %b) nounwind {
  %c = icmp eq i64 %a, %b
  br i1 %c, label %t, label %e

t:
  call void @side()
  ret void

e:
  ret void
}

declare void @side()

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
