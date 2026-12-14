; Шаг E2.3 (PDP11-STATE.md §4): селекция арифметики i16 по шаблонам
; PDP11InstrCodeGen.td в CodeGen-формы (isCodeGenOnly): ir-формы —
; непосредственный источник (#imm, режим 27). Формальные аргументы и
; результат — минимальные пути §7.2 (одиночный i16 в R0): без
; одновременно живых промежуточных значений, чтобы не затрагивать
; сохранение callee-saved (прологи — E2.6) и спилы (MOV_mr/rm — E2.4).
;
; Замечания о выводе:
;  * константы печатаются восьмерично (InstPrinter E1, §6.4): 10 = #12;
;  * DAGCombiner канонизирует (sub x, 3) в (add x, -3) — честный вывод
;    «add #-3», а не «sub #3»;
;  * флаги (implicit-def PSW) в asm не видны — def-слотов нет (§6.1).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

define i16 @addi(i16 %a) {
  %r = add i16 %a, 7
  ret i16 %r
}

define i16 @subi(i16 %a) {
  %r = sub i16 %a, 3
  ret i16 %r
}

define i16 @orsi(i16 %a) {
  %r = or i16 %a, 10
  ret i16 %r
}

; 07 = 7 десятичное (восьмеричная запись совпадает).
; CHECK: addi:
; CHECK: add #7, R0
; CHECK: rts PC

; (sub x, 3) канонизируется в (add x, -3): -3 = 177775 дополнительный код.
; CHECK: subi:
; CHECK: add #-3, R0
; CHECK: rts PC

; 10 десятичное = 12 восьмеричное (§6.4).
; CHECK: orsi:
; CHECK: bis #12, R0
; CHECK: rts PC

; Объектный round-trip (критерий E2.3): первое слово + доп. слово.
;   add #7,R0  = 06SSDD, SS=27,8-я: 065SSDD→0o065700: c0 65 07 00;
;   add #-3,R0 = c0 65 fd ff;   bis #12,R0 = 055SSDD → 0o055700: c0 55 0a 00;
;   rts PC     = 87 00.
; OBJ: c0 65 07 00
; OBJ: 87 00
; OBJ: c0 65 fd ff
; OBJ: 87 00
; OBJ: c0 55 0a 00
; OBJ: 87 00
