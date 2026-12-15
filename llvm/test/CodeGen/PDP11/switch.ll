; ЭТАП E2.7 (PDP11-STATE.md §4; PDP11.md §17 «basic: switch.ll»): РАЗВИЛКА
; switch в рамках E2 — небольшое число константных случаев опускается общим
; кодом в цепочку сравнений: BR_CC i16 → CMP/TST + Bcc (E2.5), значения
; case и default — восьмеричные константы в выводе.
 
; Таблица переходов (br_jt; плотная развилка из многих случаев) требует
; продюсеров JumpTable/ConstantPool — честное «Cannot select» до E3+
; (negative-проверка — unsupported.ll).
 
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым
; объектом.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0

; Три случая + default: каждая ветвь — «cmp #k, R0; beq .LBB; br .LBB»
; (на -O0 входное значение один раз сливается в слот кадра). 10 = 12₈,
; 20 = 24₈, 30 = 36₈.
; CHECK-LABEL: sw3:
; CHECK:      cmp #1, R0
; CHECK-NEXT: beq .LBB
; CHECK-NEXT: br .LBB
; CHECK:      cmp #2, R0
; CHECK-NEXT: beq .LBB
; CHECK-NEXT: br .LBB
; CHECK:      cmp #3, R0
; CHECK-NEXT: beq .LBB
; CHECK-NEXT: br .LBB
; CHECK:      mov #12, R0
; CHECK:      mov #24, R0
; CHECK:      mov #36, R0
; CHECK:      mov #0, R0
; На -O2 случаи упорядочены, переход на default инвертирован (bne),
; без промежуточных br.
; OPT-LABEL: sw3:
; OPT:      cmp #3, R0
; OPT-NEXT: beq .LBB
; OPT:      cmp #2, R0
; OPT-NEXT: beq .LBB
; OPT:      cmp #1, R0
; OPT-NEXT: bne .LBB
; OPT:      mov #12, R0
; OPT-NEXT: rts PC
; OPT:      mov #24, R0
; OPT:      mov #36, R0
; OPT:      mov #0, R0
define i16 @sw3(i16 %x) nounwind {
entry:
  switch i16 %x, label %def [
    i16 1, label %a
    i16 2, label %b
    i16 3, label %c
  ]

a:
  ret i16 10

b:
  ret i16 20

c:
  ret i16 30

def:
  ret i16 0
}

; Случай 0 — «tst R0» (сравнение с нулём без константы); случай 7 ведёт
; туда же, куда default.
; CHECK-LABEL: swz:
; CHECK:      tst R0
; CHECK-NEXT: beq .LBB
; CHECK:      cmp #7, R0
; CHECK-NEXT: beq .LBB
; CHECK-NEXT: br .LBB
; CHECK:      mov #1, R0
; CHECK:      mov #2, R0
; OPT-LABEL: swz:
; OPT:      tst R0
; OPT-NEXT: beq .LBB
; OPT:      mov #2, R0
; OPT-NEXT: rts PC
; OPT:      mov #1, R0
define i16 @swz(i16 %x) nounwind {
entry:
  switch i16 %x, label %def [
    i16 0, label %z
    i16 7, label %def
  ]

z:
  ret i16 1

def:
  ret i16 2
}

; Случаи с побочным эффектом и слиянием в общий блок (PHI нет — блок один,
; возврат входного значения).
; CHECK-LABEL: swside:
; CHECK:      cmp #5, R0
; CHECK-NEXT: beq .LBB
; CHECK:      cmp #11, R0
; CHECK-NEXT: beq .LBB
; CHECK:      mov #1, @#g
; CHECK-NEXT: br .LBB
; CHECK:      mov #2, @#g
; CHECK-NEXT: br .LBB
; CHECK:      mov #3, @#g
; CHECK-NEXT: br .LBB
; OPT-LABEL: swside:
; OPT:      cmp #11, R0
; OPT-NEXT: beq .LBB
; OPT:      cmp #5, R0
; OPT-NEXT: bne .LBB
; OPT:      mov #1, @#g
; OPT-NEXT: rts PC
; OPT:      mov #2, @#g
; OPT:      mov #3, @#g
define i16 @swside(i16 %x) nounwind {
entry:
  switch i16 %x, label %def [
    i16 5, label %a
    i16 9, label %b
  ]

a:
  store i16 1, ptr @g
  br label %join

b:
  store i16 2, ptr @g
  br label %join

def:
  store i16 3, ptr @g
  br label %join

join:
  ret i16 %x
}

; Байты (round-trip): cmp #1,R0 = c0 25 01 00 (режим 27 + доп. слово 1); beq/br —
; байтовые смещения слов от PC+2 (00 01 = следующий блок); mov #12,R0 = c0 15 0a 00.
; OBJ: <sw3>:
; OBJ: c0 25 01 00   cmp #1, R0
; OBJ: 0d 03         beq
; OBJ: 00 01         br
; OBJ: c0 25 02 00   cmp #2, R0
; OBJ: c0 25 03 00   cmp #3, R0
; OBJ: c0 15 0a 00   mov #12, R0
; OBJ: c0 15 14 00   mov #24, R0
; OBJ: c0 15 1e 00   mov #36, R0
; OBJ: c0 15 00 00   mov #0, R0
; OBJ: <swz>:
; OBJ: c0 0b         tst R0
; OBJ: c0 25 07 00   cmp #7, R0
