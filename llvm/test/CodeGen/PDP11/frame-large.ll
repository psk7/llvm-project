; ЭТАП E2.7 (PDP11-STATE.md §4; PDP11.md §7.3): БОЛЬШИЕ КАДРЫ — грабля
; плана E2 «X(SP) с большими смещениями кадра даст переполнение доп. слова
; (assert эмиттера −32768..65535)».
;
; Смещение режимов X(R) — 16 бит, эффективный адрес вычисляется по модулю
; 2^16 (EA = R + X), поэтому PDP11RegisterInfo::eliminateFrameIndex приводит
; смещение вне диапазона к нему (±65536):
;   * от SP смещения локалов положительны (0..StackSize) и печатаются как
;     беззнаковые — «102320(SP)» = 34000 > 32767;
;   * от FP (R5) смещения отрицательны; для кадра больше 32К они меньше
;     −32768 и печатаются эквивалентом по модулю 2^16: «75454(R5)» = 31532 ≡
;     −34004 (до E2.7 печаталось «-102324(R5)» — наш ассемблер такой текст
;     отвергал, т.е. asm-вывод llc не собирался собственным ассемблером;
;     поймано двойной проверкой синтаксиса).
; Кадр больше 64К отвергается прологом (секция huge).
;
; NOTE: смещение GEP — i16-арифметика со знаком: элементы массива дальше
; +32767 байт от его начала невыразимы в GEP (poison по LangRef); поэтому
; «середина» массива проверяется на смещении 32000 (76400₈).
;
; RUN: split-file %s %t
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %t/frames.ll | FileCheck %s --check-prefix=SP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %t/frames.ll | FileCheck %s --check-prefix=SP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %t/frames.ll | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %t/frames.ll | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -frame-pointer=all -verify-machineinstrs -o - %t/frames.ll | FileCheck %s --check-prefix=FP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -frame-pointer=all -verify-machineinstrs -enable-new-pm -o - %t/frames.ll | FileCheck %s --check-prefix=FP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.sp.o %t/frames.ll
; RUN: llvm-objdump -d %t.sp.o > %t.sp.dis
; RUN: llvm-objdump -d %t.sp.o | FileCheck %s --check-prefix=OBJSP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -frame-pointer=all -verify-machineinstrs -filetype=obj -o %t.fp.o %t/frames.ll
; RUN: llvm-objdump -d %t.fp.o > %t.fp.dis
; RUN: llvm-objdump -d %t.fp.o | FileCheck %s --check-prefix=OBJFP
; Двойная проверка синтаксиса (критерий E2.6) — для обоих вариантов кадра:
; asm-вывод llc собран нашим ассемблером, дизассемблер совпадает с прямым
; объектом.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.sp.s %t/frames.ll
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.sp.o %t.sp.s
; RUN: llvm-objdump -d %t.sp.o | diff --strip-trailing-cr - %t.sp.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -frame-pointer=all -verify-machineinstrs -filetype=asm -o %t.fp.s %t/frames.ll
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.fp.o %t.fp.s
; RUN: llvm-objdump -d %t.fp.o | diff --strip-trailing-cr - %t.fp.dis
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/huge.ll 2>&1 | FileCheck %s --check-prefix=HUGE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/huge.ll 2>&1 | FileCheck %s --check-prefix=HUGE

; HUGE: LLVM ERROR: PDP11: кадр > 64К не влезает в «SUB #imm,SP»

; Смещение БОЛЬШЕ 65535 адресом не является (заворачивание давало бы тихо
; неверный адрес): стековый аргумент функции, чей кадр почти 64К (NumBytes =
; 65534 = 177776₈ проходит предел пролога), лежит на 2 + 65536 = 65538
; байта от SP — честный отказ в eliminateFrameIndex (секция edge). На -O0 у
; той же функции локальные слоты выходят за предел пролога — срабатывает
; более ранний предел кадра.
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/edge.ll 2>&1 | FileCheck %s --check-prefix=EDGE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/edge.ll 2>&1 | FileCheck %s --check-prefix=EDGE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/edge.ll 2>&1 | FileCheck %s --check-prefix=HUGE
;
; EDGE: LLVM ERROR: PDP11: смещение кадра 65538 не влезает в 16-битное доп. слово

; hi: кадр 34002 байта (102322₈); q — над buf, на 34000(SP) = 102320(SP);
; buf — с 0(SP).
; SP-LABEL: hi:
; SP:      sub #102322, SP
; SP-NEXT: mov R0, 102320(SP)
; SP-NEXT: mov 102320(SP), R0
; SP-NEXT: mov 0(SP), R1
; SP-NEXT: add R1, R0
; SP-NEXT: add #102322, SP
; OPT-LABEL: hi:
; OPT:      sub #102322, SP
; OPT-NEXT: mov R0, 102320(SP)
; OPT-NEXT: mov 0(SP), R1
; OPT-NEXT: add R1, R0
; OPT-NEXT: add #102322, SP
; С указателем кадра: buf — с R5 − 34004 = 75454(R5) (по модулю 2^16), q — на −4(R5).
; FP-LABEL: hi:
; FP:      mov R5, -(SP)
; FP:      mov R0, -4(R5)
; FP-NEXT: mov -4(R5), R0
; FP-NEXT: mov 75454(R5), R1
; FP-NEXT: add R1, R0
;
; mid: элемент 16000 — смещение 32000 внутри buf: 76400(SP) = 32000,
; от R5 — 34000 − 32000 = 2000 = 3720₈ назад.
; SP-LABEL: mid:
; SP:      sub #102320, SP
; SP-NEXT: mov R0, 76400(SP)
; SP-NEXT: mov 76400(SP), R0
; SP-NEXT: add #102320, SP
; FP-LABEL: mid:
; FP:      mov R0, -3720(R5)
; FP-NEXT: mov -3720(R5), R0
;
; Байты (round-trip; objdump печатает смещение беззнаковым восьмеричным):
; mov R0,102320(SP) = 36 10 d0 84 (34000 = 0x84d0: d0 84 little-endian);
; mov R0,76400(SP) = 36 10 00 7d; sub #102322,SP = c6 e5 d2 84.
; OBJSP: <hi>:
; OBJSP: c6 e5 d2 84   sub #102322, SP
; OBJSP: 36 10 d0 84   mov R0, 102320(SP)
; OBJSP: <mid>:
; OBJSP-NEXT: c6 e5 d0 84   sub #102320, SP
; OBJSP: 36 10 00 7d   mov R0, 76400(SP)
;
; mov R0,-4(R5) = 35 10 fc ff (177774(R5) в objdump); mov 75454(R5),R1 =
; 41 1d 2c 7b (31532 = 7b2c); mov R0,-3720(R5) = 35 10 30 f8 (−2000).
; OBJFP: <hi>:
; OBJFP: 35 10 fc ff   mov R0, 177774(R5)
; OBJFP: 41 1d 2c 7b   mov 75454(R5), R1
; OBJFP: <mid>:
; OBJFP: 35 10 30 f8   mov R0, 174060(R5)

;--- frames.ll
declare void @llvm.lifetime.start.p0(i64, ptr)
declare void @llvm.lifetime.end.p0(i64, ptr)

define i16 @hi(i16 %x) nounwind {
  %q = alloca i16
  %buf = alloca [17000 x i16], align 2
  store i16 %x, ptr %q
  call void @llvm.lifetime.start.p0(i64 34000, ptr %buf)
  %v = load i16, ptr %q
  %w = load i16, ptr %buf
  call void @llvm.lifetime.end.p0(i64 34000, ptr %buf)
  %s = add i16 %v, %w
  ret i16 %s
}

define i16 @mid(i16 %x) nounwind {
  %buf = alloca [17000 x i16], align 2
  %p = getelementptr inbounds [17000 x i16], ptr %buf, i16 0, i16 16000
  call void @llvm.lifetime.start.p0(i64 34000, ptr %buf)
  store i16 %x, ptr %p
  %v = load i16, ptr %p
  call void @llvm.lifetime.end.p0(i64 34000, ptr %buf)
  ret i16 %v
}

;--- huge.ll
declare void @llvm.lifetime.start.p0(i64, ptr)
declare void @llvm.lifetime.end.p0(i64, ptr)

define i16 @huge(i16 %x) nounwind {
  %buf = alloca [35000 x i16], align 2
  %p = getelementptr inbounds [35000 x i16], ptr %buf, i16 0, i16 0
  call void @llvm.lifetime.start.p0(i64 70000, ptr %buf)
  store i16 %x, ptr %p
  %v = load i16, ptr %p
  call void @llvm.lifetime.end.p0(i64 70000, ptr %buf)
  ret i16 %v
}

;--- edge.ll
declare void @llvm.lifetime.start.p0(i64, ptr)
declare void @llvm.lifetime.end.p0(i64, ptr)
declare void @use(ptr)

define i16 @edge(i16 %a, i16 %b) nounwind {
  %buf = alloca [32767 x i16], align 2
  call void @llvm.lifetime.start.p0(i64 65534, ptr %buf)
  call void @use(ptr %buf)
  call void @llvm.lifetime.end.p0(i64 65534, ptr %buf)
  %s = add i16 %a, %b
  ret i16 %s
}
