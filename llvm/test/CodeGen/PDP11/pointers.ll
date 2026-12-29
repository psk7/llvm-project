; ЭТАП E2.7 (PDP11.md §7.4, §17): УКАЗАТЕЛИ КАК i16-ЗНАЧЕНИЯ — сравнения
; указателей, адресная арифметика, указатели в глобалах.
;
; Указатель — то же i16 (DataLayout §7.1): icmp над ptr опускается в те же
; CMP/TST + Bcc (E2.5), константное смещение GEP сворачивается SelectAddr в
; X(R) («mov 2(R0),R0»), ptrtoint/inttoptr — копии без инструкций,
; указатель в глобале — обычное слово с релокацией R_PDP11_16.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@p = global ptr null
@g = global i16 5

; «x == null» — «tst R0» (сравнение с нулём без константы), затем ромб 1/0.
; CHECK-LABEL: cmpnull:
; CHECK:      tst R0
; CHECK-NEXT: beq .LBB
; OPT-LABEL: cmpnull:
; OPT:      tst R0
; OPT-NEXT: bne .LBB
; OPT:      mov #1, R0
; OPT-NEXT: rts PC
; OPT:      mov #0, R0
define i16 @cmpnull(ptr %x) nounwind {
  %c = icmp eq ptr %x, null
  %z = zext i1 %c to i16
  ret i16 %z
}

; «x <u y»: «cmp R0, R1» (R0 − R1); беззнаковое «меньше» — BCS (заём), на
; -O2 условие инвертировано (BCC) с переходом на ветвь 0.
; CHECK-LABEL: cmpult:
; CHECK:      mov 14(SP), R1
; CHECK:      cmp R0, R1
; CHECK-NEXT: bcs .LBB
; OPT-LABEL: cmpult:
; OPT:      mov 4(SP), R1
; OPT-NEXT: cmp R0, R1
; OPT-NEXT: bcc .LBB
; OPT:      mov #1, R0
define i16 @cmpult(ptr %x, ptr %y) nounwind {
  %c = icmp ult ptr %x, %y
  %z = zext i1 %c to i16
  ret i16 %z
}

; GEP с константным индексом: «add #6, R0» (3 × 2 байта).
; CHECK-LABEL: gepconst:
; CHECK:      add #6, R0
; CHECK-NEXT: rts PC
; OPT-LABEL: gepconst:
; OPT:      add #6, R0
define ptr @gepconst(ptr %x) nounwind {
  %q = getelementptr inbounds i16, ptr %x, i16 3
  ret ptr %q
}

; GEP с переменным индексом (E3.11, §4.3): «i << 1» — сдвиг на КОНСТАНТУ 1,
; с E3.10 это команда «asl» (переменный сдвиг — с E3.11 цикл SOB, сюда не
; относится; до E3.10 был libcall __ashlhi3), затем «add»; индекс — второй
; аргумент (стек).
; CHECK-LABEL: gepvar:
; CHECK:      mov 4(SP), R1
; CHECK-NEXT: asl R1
; CHECK-NEXT: add R1, R0
; OPT-LABEL: gepvar:
; OPT:      mov 4(SP), R1
; OPT-NEXT: asl R1
; OPT-NEXT: add R1, R0
define ptr @gepvar(ptr %x, i16 %i) nounwind {
  %q = getelementptr inbounds i16, ptr %x, i16 %i
  ret ptr %q
}

; Адрес глобала — «mov #g, R0» с релокацией.
; CHECK-LABEL: retglobal:
; CHECK:      mov #g, R0
; OPT-LABEL: retglobal:
; OPT:      mov #g, R0
define ptr @retglobal() nounwind {
  ret ptr @g
}

; Указатель, загруженный из глобала.
; CHECK-LABEL: viaptr:
; CHECK:      mov @#p, R0
; CHECK-NEXT: cmp R0, R1
; CHECK-NEXT: bne .LBB
; OPT-LABEL: viaptr:
; OPT:      mov @#p, R1
; OPT-NEXT: cmp R1, R0
; OPT-NEXT: beq .LBB
; OPT:      mov #0, R0
define i16 @viaptr(ptr %x) nounwind {
  %q = load ptr, ptr @p
  %c = icmp eq ptr %q, %x
  br i1 %c, label %t, label %e

t:
  ret i16 1

e:
  ret i16 0
}

; ptrtoint → add → inttoptr: смещение сворачивается в режим X(R).
; CHECK-LABEL: roundtrip:
; CHECK:      mov 2(R0), R0
; CHECK-NEXT: rts PC
; CHECK-LABEL: neg:
; CHECK:      mov -4(R0), R0
; CHECK-NEXT: rts PC
; OPT-LABEL: roundtrip:
; OPT:      mov 2(R0), R0
; OPT-NEXT: rts PC
; OPT-LABEL: neg:
; OPT:      mov -4(R0), R0
; OPT-NEXT: rts PC
define i16 @roundtrip(ptr %x) nounwind {
  %i = ptrtoint ptr %x to i16
  %n = add i16 %i, 2
  %q = inttoptr i16 %n to ptr
  %v = load i16, ptr %q
  ret i16 %v
}

define i16 @neg(ptr %x) nounwind {
  %q = getelementptr inbounds i16, ptr %x, i16 -2
  %v = load i16, ptr %q
  ret i16 %v
}

; Байты (round-trip): mov #g,R0 = c0 15 00 00 + R_PDP11_16 g; mov @#p,R1 =
; c1 17 00 00 + R_PDP11_16 p; mov 2(R0),R0 = 00 1c 02 00; mov -4(R0),R0 =
; 00 1c fc ff (objdump: 177774(R0)).
; OBJ: <gepconst>:
; OBJ: c0 65 06 00   add #6, R0
; OBJ: <gepvar>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ-NEXT: c1 0c         asl R1
; OBJ-NEXT: 40 60         add R1, R0
; OBJ: <retglobal>:
; OBJ: c0 15 00 00   mov #0, R0
; OBJ-NEXT: R_PDP11_16 g
; OBJ: <viaptr>:
; OBJ: c1 17 00 00   mov @#0, R1
; OBJ-NEXT: R_PDP11_16 p
; OBJ: <roundtrip>:
; OBJ: 00 1c 02 00   mov 2(R0), R0
; OBJ: <neg>:
; OBJ: 00 1c fc ff   mov 177774(R0), R0
