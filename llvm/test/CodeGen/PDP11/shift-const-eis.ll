; Сдвиги i16 на константу при +eis (PDP11.md §8.1, столбец «С EIS»; шаг
; E3.10). ASH 072RSS (EIS) — арифметический сдвиг регистра на ±(младшие 6 бит
; источника), 2 слова с непосредственным счётчиком.
;
; Что закреплено:
;   * n = 4..7 и 9..14 — «ash #n,R» / «ash #-n,R» (srl: «ash #-n,R; bic #<маска
;     старших n бит>,R» — маска ПОСЛЕ арифметического сдвига: до него она
;     теряла бы бит 15, который при n < 16 входит в результат);
;   * n = 1..3, 8, 15 — те же последовательности, что без EIS (короче или
;     равны по размеру: §8.1 «по размеру выгоднее, чем ASH»);
;   * переменная величина — libcall до E3.11.
; Эквивалентность: -mcpu=vm1g (MUL без EIS) == процессор по умолчанию —
; сумма кода побайтно (RUN-строки с diff). Симулятор: e310-sim.py --feat
; "-mattr=+eis".

; EIS (+eis, ASH): величины 4..7 и 9..14 — «ash #±n»; 1..3, 8, 15 — как без
; EIS (§8.1: единый порядок, без частных более коротких случаев).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS0
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS0
; Двойная проверка синтаксиса (EIS-команды — с --mattr).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o > %t.dis
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r --mattr=+eis %t.o | diff --strip-trailing-cr - %t.dis
; Эквивалентность «-mcpu=vm1g == CPU по умолчанию» (VM1G: MUL без EIS —
; пути без ASH не зависят от CPU; сравнение по diff).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=asm -o %t.def.s %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=asm -o %t.vm1g.s %s
; RUN: diff --strip-trailing-cr %t.def.s %t.vm1g.s
; MIR сразу после ISel (+eis, -O2, оба пайплайна).
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16:i64:16-f32:16-f64:16-a:8-n16-S16"

define i16 @shl_c4(i16 %x) nounwind {
  %r = shl i16 %x, 4
  ret i16 %r
}
; EIS-LABEL: shl_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #4, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #4, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c4>:
; OBJ: 17 74 04 00  ash #4, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c5(i16 %x) nounwind {
  %r = shl i16 %x, 5
  ret i16 %r
}
; EIS-LABEL: shl_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #5, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #5, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c5>:
; OBJ: 17 74 05 00  ash #5, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c6(i16 %x) nounwind {
  %r = shl i16 %x, 6
  ret i16 %r
}
; EIS-LABEL: shl_c6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #6, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #6, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c6>:
; OBJ: 17 74 06 00  ash #6, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c6
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c7(i16 %x) nounwind {
  %r = shl i16 %x, 7
  ret i16 %r
}
; EIS-LABEL: shl_c7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #7, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #7, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c7>:
; OBJ: 17 74 07 00  ash #7, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c8(i16 %x) nounwind {
  %r = shl i16 %x, 8
  ret i16 %r
}
; EIS-LABEL: shl_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    swab R0
; EIS-NEXT:    clrb R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    swab R0
; EIS0-NEXT:    clrb R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 8a        clrb R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c9(i16 %x) nounwind {
  %r = shl i16 %x, 9
  ret i16 %r
}
; EIS-LABEL: shl_c9:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #11, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c9:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #11, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c9>:
; OBJ: 17 74 09 00  ash #11, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c10(i16 %x) nounwind {
  %r = shl i16 %x, 10
  ret i16 %r
}
; EIS-LABEL: shl_c10:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #12, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c10:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #12, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c10>:
; OBJ: 17 74 0a 00  ash #12, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c11(i16 %x) nounwind {
  %r = shl i16 %x, 11
  ret i16 %r
}
; EIS-LABEL: shl_c11:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #13, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c11:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #13, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c11>:
; OBJ: 17 74 0b 00  ash #13, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c12(i16 %x) nounwind {
  %r = shl i16 %x, 12
  ret i16 %r
}
; EIS-LABEL: shl_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #14, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #14, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c12>:
; OBJ: 17 74 0c 00  ash #14, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 12, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c13(i16 %x) nounwind {
  %r = shl i16 %x, 13
  ret i16 %r
}
; EIS-LABEL: shl_c13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #15, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #15, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c13>:
; OBJ: 17 74 0d 00  ash #15, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 13, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c14(i16 %x) nounwind {
  %r = shl i16 %x, 14
  ret i16 %r
}
; EIS-LABEL: shl_c14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #16, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #16, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c14>:
; OBJ: 17 74 0e 00  ash #16, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 14, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @shl_c15(i16 %x) nounwind {
  %r = shl i16 %x, 15
  ret i16 %r
}
; EIS-LABEL: shl_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    ror R0
; EIS-NEXT:    ror R0
; EIS-NEXT:    bic #77777, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    bic #77777, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c15>:
; OBJ: 00 0c        ror R0
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: c0 45 ff 7f  bic #77777, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c4(i16 %x) nounwind {
  %r = ashr i16 %x, 4
  ret i16 %r
}
; EIS-LABEL: sra_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-4, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-4, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c4>:
; OBJ: 17 74 fc ff  ash #177774, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c5(i16 %x) nounwind {
  %r = ashr i16 %x, 5
  ret i16 %r
}
; EIS-LABEL: sra_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c5>:
; OBJ: 17 74 fb ff  ash #177773, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c6(i16 %x) nounwind {
  %r = ashr i16 %x, 6
  ret i16 %r
}
; EIS-LABEL: sra_c6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-6, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-6, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c6>:
; OBJ: 17 74 fa ff  ash #177772, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c6
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c7(i16 %x) nounwind {
  %r = ashr i16 %x, 7
  ret i16 %r
}
; EIS-LABEL: sra_c7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-7, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-7, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c7>:
; OBJ: 17 74 f9 ff  ash #177771, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c8(i16 %x) nounwind {
  %r = ashr i16 %x, 8
  ret i16 %r
}
; EIS-LABEL: sra_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    swab R0
; EIS-NEXT:    movb R0, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    swab R0
; EIS0-NEXT:    movb R0, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: 00 90        movb R0, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c9(i16 %x) nounwind {
  %r = ashr i16 %x, 9
  ret i16 %r
}
; EIS-LABEL: sra_c9:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-11, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c9:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-11, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c9>:
; OBJ: 17 74 f7 ff  ash #177767, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c10(i16 %x) nounwind {
  %r = ashr i16 %x, 10
  ret i16 %r
}
; EIS-LABEL: sra_c10:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-12, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c10:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-12, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c10>:
; OBJ: 17 74 f6 ff  ash #177766, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c11(i16 %x) nounwind {
  %r = ashr i16 %x, 11
  ret i16 %r
}
; EIS-LABEL: sra_c11:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-13, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c11:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-13, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c11>:
; OBJ: 17 74 f5 ff  ash #177765, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c12(i16 %x) nounwind {
  %r = ashr i16 %x, 12
  ret i16 %r
}
; EIS-LABEL: sra_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-14, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-14, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c12>:
; OBJ: 17 74 f4 ff  ash #177764, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 12, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c13(i16 %x) nounwind {
  %r = ashr i16 %x, 13
  ret i16 %r
}
; EIS-LABEL: sra_c13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-15, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-15, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c13>:
; OBJ: 17 74 f3 ff  ash #177763, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 13, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c14(i16 %x) nounwind {
  %r = ashr i16 %x, 14
  ret i16 %r
}
; EIS-LABEL: sra_c14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-16, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-16, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c14>:
; OBJ: 17 74 f2 ff  ash #177762, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 14, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c15(i16 %x) nounwind {
  %r = ashr i16 %x, 15
  ret i16 %r
}
; EIS-LABEL: sra_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c15>:
; OBJ: c0 0b        tst R0
; OBJ-NEXT: c0 0d        sxt R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c4(i16 %x) nounwind {
  %r = lshr i16 %x, 4
  ret i16 %r
}
; EIS-LABEL: srl_c4:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-4, R0
; EIS-NEXT:    bic #170000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c4:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-4, R0
; EIS0-NEXT:    bic #170000, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c4>:
; OBJ: 17 74 fc ff  ash #177774, R0
; OBJ-NEXT: c0 45 00 f0  bic #170000, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c4
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c5(i16 %x) nounwind {
  %r = lshr i16 %x, 5
  ret i16 %r
}
; EIS-LABEL: srl_c5:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c5:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    bic #174000, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c5>:
; OBJ: 17 74 fb ff  ash #177773, R0
; OBJ-NEXT: c0 45 00 f8  bic #174000, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c5
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c6(i16 %x) nounwind {
  %r = lshr i16 %x, 6
  ret i16 %r
}
; EIS-LABEL: srl_c6:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-6, R0
; EIS-NEXT:    bic #176000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c6:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-6, R0
; EIS0-NEXT:    bic #176000, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c6>:
; OBJ: 17 74 fa ff  ash #177772, R0
; OBJ-NEXT: c0 45 00 fc  bic #176000, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c6
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c7(i16 %x) nounwind {
  %r = lshr i16 %x, 7
  ret i16 %r
}
; EIS-LABEL: srl_c7:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-7, R0
; EIS-NEXT:    bic #177000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c7:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-7, R0
; EIS0-NEXT:    bic #177000, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c7>:
; OBJ: 17 74 f9 ff  ash #177771, R0
; OBJ-NEXT: c0 45 00 fe  bic #177000, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c7
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c8(i16 %x) nounwind {
  %r = lshr i16 %x, 8
  ret i16 %r
}
; EIS-LABEL: srl_c8:
; EIS:       ; %bb.0:
; EIS-NEXT:    swab R0
; EIS-NEXT:    bic #177400, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c8:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    swab R0
; EIS0-NEXT:    bic #177400, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c8>:
; OBJ: c0 00        swab R0
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c8
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c9(i16 %x) nounwind {
  %r = lshr i16 %x, 9
  ret i16 %r
}
; EIS-LABEL: srl_c9:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-11, R0
; EIS-NEXT:    bic #177600, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c9:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-11, R0
; EIS0-NEXT:    bic #177600, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c9>:
; OBJ: 17 74 f7 ff  ash #177767, R0
; OBJ-NEXT: c0 45 80 ff  bic #177600, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c10(i16 %x) nounwind {
  %r = lshr i16 %x, 10
  ret i16 %r
}
; EIS-LABEL: srl_c10:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-12, R0
; EIS-NEXT:    bic #177700, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c10:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-12, R0
; EIS0-NEXT:    bic #177700, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c10>:
; OBJ: 17 74 f6 ff  ash #177766, R0
; OBJ-NEXT: c0 45 c0 ff  bic #177700, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c10
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c11(i16 %x) nounwind {
  %r = lshr i16 %x, 11
  ret i16 %r
}
; EIS-LABEL: srl_c11:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-13, R0
; EIS-NEXT:    bic #177740, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c11:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-13, R0
; EIS0-NEXT:    bic #177740, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c11>:
; OBJ: 17 74 f5 ff  ash #177765, R0
; OBJ-NEXT: c0 45 e0 ff  bic #177740, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c11
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 11, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c12(i16 %x) nounwind {
  %r = lshr i16 %x, 12
  ret i16 %r
}
; EIS-LABEL: srl_c12:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-14, R0
; EIS-NEXT:    bic #177760, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c12:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-14, R0
; EIS0-NEXT:    bic #177760, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c12>:
; OBJ: 17 74 f4 ff  ash #177764, R0
; OBJ-NEXT: c0 45 f0 ff  bic #177760, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c12
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 12, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c13(i16 %x) nounwind {
  %r = lshr i16 %x, 13
  ret i16 %r
}
; EIS-LABEL: srl_c13:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-15, R0
; EIS-NEXT:    bic #177770, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-15, R0
; EIS0-NEXT:    bic #177770, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c13>:
; OBJ: 17 74 f3 ff  ash #177763, R0
; OBJ-NEXT: c0 45 f8 ff  bic #177770, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 13, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c14(i16 %x) nounwind {
  %r = lshr i16 %x, 14
  ret i16 %r
}
; EIS-LABEL: srl_c14:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-16, R0
; EIS-NEXT:    bic #177774, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c14:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-16, R0
; EIS0-NEXT:    bic #177774, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c14>:
; OBJ: 17 74 f2 ff  ash #177762, R0
; OBJ-NEXT: c0 45 fc ff  bic #177774, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c14
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 14, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c15(i16 %x) nounwind {
  %r = lshr i16 %x, 15
  ret i16 %r
}
; EIS-LABEL: srl_c15:
; EIS:       ; %bb.0:
; EIS-NEXT:    rol R0
; EIS-NEXT:    rol R0
; EIS-NEXT:    bic #177776, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c15:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    rol R0
; EIS0-NEXT:    bic #177776, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c15>:
; OBJ: 40 0c        rol R0
; OBJ-NEXT: 40 0c        rol R0
; OBJ-NEXT: c0 45 fe ff  bic #177776, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c15
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- n = 1..3: повторы короче ASH (2 слова) — как без EIS ---------------------
define i16 @shl_c1(i16 %x) nounwind {
  %r = shl i16 %x, 1
  ret i16 %r
}
; EIS-LABEL: shl_c1:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_c1:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    asl R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_c1>:
; OBJ: c0 0c        asl R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_c1
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @sra_c3(i16 %x) nounwind {
  %r = ashr i16 %x, 3
  ret i16 %r
}
; EIS-LABEL: sra_c3:
; EIS:       ; %bb.0:
; EIS-NEXT:    asr R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    asr R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_c3:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    asr R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_c3>:
; OBJ: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 80 0c        asr R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_c3
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_c2(i16 %x) nounwind {
  %r = lshr i16 %x, 2
  ret i16 %r
}
; EIS-LABEL: srl_c2:
; EIS:       ; %bb.0:
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    clc
; EIS-NEXT:    ror R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_c2:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    clc
; EIS0-NEXT:    ror R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_c2>:
; OBJ: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: a1 00        clc
; OBJ-NEXT: 00 0c        ror R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_c2
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- исходник жив дальше ------------------------------------------------------
define i16 @sra_live9(i16 %x, i16 %y) nounwind {
  %r = ashr i16 %x, 9
  %s = xor i16 %x, %y
  %t = add i16 %r, %s
  ret i16 %t
}
; EIS-LABEL: sra_live9:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    xor R0, R1
; EIS-NEXT:    ash #-11, R0
; EIS-NEXT:    add R1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sra_live9:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash #-11, R0
; EIS0-NEXT:    xor R2, R1
; EIS0-NEXT:    add R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sra_live9>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 17 74 f7 ff  ash #177767, R0
; OBJ-NEXT: 81 78        xor R2, R1
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sra_live9
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = XOR_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 9, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADD_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_live13(i16 %x, i16 %y) nounwind {
  %r = lshr i16 %x, 13
  %s = sub i16 %x, %y
  %t = or i16 %r, %s
  ret i16 %t
}
; EIS-LABEL: srl_live13:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov 6(SP), R1
; EIS-NEXT:    mov R0, R2
; EIS-NEXT:    ash #-15, R2
; EIS-NEXT:    bic #177770, R2
; EIS-NEXT:    sub R1, R0
; EIS-NEXT:    bis R2, R0
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_live13:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    mov R0, R1
; EIS0-NEXT:    mov 6(SP), R2
; EIS0-NEXT:    mov R1, R0
; EIS0-NEXT:    ash #-15, R0
; EIS0-NEXT:    bic #177770, R0
; EIS0-NEXT:    sub R2, R1
; EIS0-NEXT:    bis R1, R0
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_live13>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 82 1d 06 00  mov 6(SP), R2
; OBJ-NEXT: 40 10        mov R1, R0
; OBJ-NEXT: 17 74 f3 ff  ash #177763, R0
; OBJ-NEXT: c0 45 f8 ff  bic #177770, R0
; OBJ-NEXT: 81 e0        sub R2, R1
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_live13
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = SUB_rr [[V0]], killed [[V1]], implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 13, implicit-def dead $psw
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = BIS_rr [[V3]], killed [[V2]], implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0


; --- свёртки ------------------------------------------------------------------
define i16 @mul_64(i16 %x) nounwind {
  %r = mul i16 %x, 64
  ret i16 %r
}
; EIS-LABEL: mul_64:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #6, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: mul_64:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #6, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <mul_64>:
; OBJ: 17 74 06 00  ash #6, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: mul_64
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SHL16 [[V0]], 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


define i16 @udiv_32(i16 %x) nounwind {
  %r = udiv i16 %x, 32
  ret i16 %r
}
; EIS-LABEL: udiv_32:
; EIS:       ; %bb.0:
; EIS-NEXT:    ash #-5, R0
; EIS-NEXT:    bic #174000, R0
; EIS-NEXT:    rts PC

; EIS0-LABEL: udiv_32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    ash #-5, R0
; EIS0-NEXT:    bic #174000, R0
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <udiv_32>:
; OBJ: 17 74 fb ff  ash #177773, R0
; OBJ-NEXT: c0 45 00 f8  bic #174000, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: udiv_32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRL16 [[V0]], 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0


; --- переменная величина: libcall до E3.11 ------------------------------------
define i16 @shl_v(i16 %x, i16 %n) nounwind {
  %r = shl i16 %x, %n
  ret i16 %r
}
; EIS-LABEL: shl_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    jsr PC, __ashlhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: shl_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    tst -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov SP, R1
; EIS0-NEXT:    mov R2, @R1
; EIS0-NEXT:    jsr PC, __ashlhi3
; EIS0-NEXT:    tst (SP)+
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <shl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __ashlhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: shl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, killed [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__ashlhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


define i16 @srl_v(i16 %x, i16 %n) nounwind {
  %r = lshr i16 %x, %n
  ret i16 %r
}
; EIS-LABEL: srl_v:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    tst -(SP)
; EIS-NEXT:    mov SP, R1
; EIS-NEXT:    mov 10(SP), R2
; EIS-NEXT:    mov R2, @R1
; EIS-NEXT:    jsr PC, __lshrhi3
; EIS-NEXT:    tst (SP)+
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: srl_v:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    mov R1, -(SP)
; EIS0-NEXT:    mov R2, -(SP)
; EIS0-NEXT:    tst -(SP)
; EIS0-NEXT:    mov 10(SP), R2
; EIS0-NEXT:    mov SP, R1
; EIS0-NEXT:    mov R2, @R1
; EIS0-NEXT:    jsr PC, __lshrhi3
; EIS0-NEXT:    tst (SP)+
; EIS0-NEXT:    mov (SP)+, R2
; EIS0-NEXT:    mov (SP)+, R1
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <srl_v>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 82 1d 08 00  mov 10(SP), R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-9a-f]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __lshrhi3
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: srl_v
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  ADJCALLSTACKDOWN 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY $r6
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, [[V1]], 0, killed [[V2]], implicit-def dead $psw :: (store (s16))
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  CALL &__lshrhi3, $r0, csr_pdp11_ret16, implicit-def dead $psw, implicit-def $r6, implicit-def $r0
; MIR-NEXT:  ADJCALLSTACKUP 2, 0, implicit-def dead $r6, implicit-def dead $psw, implicit $r6
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0


; --- расширение знака: «tst; sxt» и при +eis (та же длина, что ASH #-15) ---------
define i32 @sext_32(i16 %x) nounwind {
  %r = sext i16 %x to i32
  ret i32 %r
}
; EIS-LABEL: sext_32:
; EIS:       ; %bb.0:
; EIS-NEXT:    tst R0
; EIS-NEXT:    sxt R1
; EIS-NEXT:    rts PC

; EIS0-LABEL: sext_32:
; EIS0:       ; %bb.0:
; EIS0-NEXT:    tst R0
; EIS0-NEXT:    sxt R1
; EIS0-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sext_32>:
; OBJ: c0 0b        tst R0
; OBJ-NEXT: c1 0d        sxt R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sext_32
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = SRA16 [[V0]], 15, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V0]]
; MIR-NEXT:  $r1 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0, implicit $r1

