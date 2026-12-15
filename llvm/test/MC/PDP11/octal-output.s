# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=asm %s | FileCheck %s --check-prefix=ASM
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.dir.o %s
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=asm -o %t.s %s
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.dir.o %t.s
# RUN: llvm-readobj -x .text -x .data -x .eh_frame %t.dir.o > %t.hex
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.dir.o %s
# RUN: llvm-readobj -x .text -x .data -x .eh_frame %t.dir.o | diff --strip-trailing-cr - %t.hex

# Восьмеричный ВЫВОД (PDP11.md §0 п.5, этап E2.6): наш ассемблер читает
# «голые» числа восьмерично (LexMacro11Integers), поэтому llvm-mc в режиме
# -filetype=asm печатает целые литералы текста — данные (.short/.byte),
# .zero, .comm, .p2align, .cfi_* — тоже восьмерично (MCAsmInfo::printInt),
# а операнды команд — InstPrinter'ом (printImm). Вывод собирается нашим же
# ассемблером: объекты совпадают побайтно (двойная проверка синтаксиса).
# Десятичные значения в исходнике записаны с точкой («N.»); в выводе они
# напечатаны как восьмеричные: 8.→10, 9.→11, 16.→20, 255.→377, 1000.→1750,
# −8.→−10, 16 байт .zero → .zero 20, .comm на 16 байт → .comm c,20.

# ASM: .short	10
# ASM: .short	11
# ASM: .short	20
# ASM: .short	377
# ASM: .short	1750
# ASM: .short	177777
# ASM: .short	-1
# ASM: .byte	10
# ASM: .byte	11
# ASM: .byte	20
# ASM: .byte	310
# ASM: .long	20
# ASM: .comm	c,20,1
# ASM: .zero	20
# ASM: .p2align	3
# ASM: .cfi_offset R1, -2
# ASM: .cfi_offset R2, -10
# ASM: .cfi_offset SP, -12
# ASM: .cfi_def_cfa_offset 12
# ASM: .cfi_def_cfa R5, 4
# ASM: .cfi_adjust_cfa_offset 10
# ASM: .cfi_restore R1
# Регистры в .cfi_* — именами (InstPrinter::printRegName), не DWARF-номерами:
# ASM-NOT: .cfi_offset 1,
# ASM-NOT: .cfi_offset 2,

n:
  .short 8., 9., 16., 255., 1000., 65535., -1
  .byte 8., 9., 16., 200.
  .long 16.
  .comm c, 16., 1
  .zero 16.
  .p2align 3
  .cfi_startproc
  .cfi_offset R1, -2
  .cfi_offset 2, -8.
  .cfi_offset SP, -10.
  .cfi_def_cfa_offset 10.
  .cfi_def_cfa R5, 4.
  .cfi_adjust_cfa_offset 8.
  .cfi_endproc
  .cfi_startproc
  .cfi_offset R1, -2
  .cfi_restore R1
  .cfi_endproc

m:
  mov #16., r0
  jsr pc, (r1)
  rts pc
