; ЭТАП E2.7 (PDP11.md §17 «abi: cc-csr-by-ret.ll», §7.2): CALLEE-SAVED НАБОР
; ФУНКЦИИ ЗАВИСИТ ОТ ТИПА ЕЁ РЕЗУЛЬТАТА — СТОРОНА CALLEE.
;
; PDP11RegisterInfo::getCalleeSavedRegs выбирает CSR_PDP11_Ret16/Ret32/Ret64
; по размеру результата: регистры R0..R3, занятые результатом, вызываемый НЕ
; сохраняет. Значение, живое через вызов:
;   * в функции с результатом i16 живёт в R1 — R1 входит в набор Ret16
;     (R1..R5), пролог его сохраняет;
;   * в функции с результатом i32/i64 — не может: R1 (и R2, R3) заняты
;     результатом, набор Ret32 (R2..R5) / Ret64 (R4..R5), пролог R1 не
;     трогает, на -O0 значение уходит в слот кадра, на -O2 перечитывается
;     из входного кадра после вызова.
; Сторона CALLER (маска callee-saved НА УЗЛЕ вызова по типу результата
; вызываемого) — call.ll:liveacross.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @r16(i16)
declare i32 @r32(i16)
declare i64 @r64(i16)

; Результат i16 → Ret16: R1 сохраняется, %b живёт в R1 через вызов.
; CHECK-LABEL: f16:
; CHECK:      mov R1, -(SP)
; CHECK-NOT:  Folded Spill
; CHECK:      jsr PC, r16
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: rts PC
; OPT-LABEL: f16:
; OPT:      mov R1, -(SP)
; OPT:      jsr PC, r16
; OPT-NEXT: mov 4(SP), R1
; OPT-NEXT: add R1, R0
; OPT-NEXT: mov (SP)+, R1
; OPT-NEXT: rts PC
define i16 @f16(i16 %a, i16 %b) nounwind {
  %c = call i16 @r16(i16 %a)
  %s = add i16 %c, %b
  ret i16 %s
}

; Результат i32 → Ret32: R1 не сохраняется, %b — в слот кадра (0(SP) после
; «tst -(SP)»). Возврат: младшее слово R0, старшее R1 = 0 (zext).
; CHECK-LABEL: f32:
; CHECK-NOT:  mov R1, -(SP)
; CHECK:      mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK:      jsr PC, r32
; CHECK-NEXT: mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov #0, R1
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: rts PC
; OPT-LABEL: f32:
; OPT-NOT:  -(SP)
; OPT:      jsr PC, r32
; OPT-NEXT: mov 2(SP), R1
; OPT-NEXT: add R1, R0
; OPT-NEXT: mov #0, R1
; OPT-NEXT: rts PC
define i32 @f32(i16 %a, i16 %b) nounwind {
  %c = call i32 @r32(i16 %a)
  %lo = trunc i32 %c to i16
  %s = add i16 %lo, %b
  %e = zext i16 %s to i32
  ret i32 %e
}

; Результат i64 → Ret64: то же для R1..R3; слова результата R0 = %s,
; R1..R3 = 0.
; CHECK-LABEL: f64:
; CHECK-NOT:  mov R1, -(SP)
; CHECK:      mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK:      jsr PC, r64
; CHECK-NEXT: mov 0(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT: add R1, R0
; CHECK:      mov R3, R2
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: rts PC
; OPT-LABEL: f64:
; OPT-NOT:  -(SP)
; OPT:      jsr PC, r64
; OPT-NEXT: mov 2(SP), R1
; OPT-NEXT: add R1, R0
; OPT-NEXT: mov #0, R1
; OPT-NEXT: mov R1, R2
; OPT-NEXT: mov R1, R3
; OPT-NEXT: rts PC
define i64 @f64(i16 %a, i16 %b) nounwind {
  %c = call i64 @r64(i16 %a)
  %lo = trunc i64 %c to i16
  %s = add i16 %lo, %b
  %e = zext i16 %s to i64
  ret i64 %e
}

; Байты (round-trip, objdump с релокациями): f16 сохраняет R1
; («mov R1,-(SP)» = 66 10), f32 — нет: сразу spill и вызов.
; OBJ: <f16>:
; OBJ: 66 10         mov R1, -(SP)
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 r16
; OBJ: <f32>:
; OBJ-NEXT: e6 0b         tst -(SP)
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 r32
; OBJ: <f64>:
; OBJ: f7 09 00 00   jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: R_PDP11_PC16 r64
