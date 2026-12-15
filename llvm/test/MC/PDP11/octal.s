# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Числовые константы MACRO-11 (PDP11.md §6.3): «голое» число — восьмеричное,
# с завершающей точкой — десятичное, «0x»/«0X» — шестнадцатеричное.
# Печать констант — восьмеричная (десятичное 10 печатается как 12).

_start:
  mov #10, r0
  mov #10., r0
  mov #0x10, r0
  mov #0X1f, r0
  movb r0, 100.(r1)
  mov 100(r2), r0
  emt 12
  emt 12.
  mark 4
  mark 4.

# Директивы выравнивания/резервирования (числа — тоже восьмеричные).
  .even
  .blkw 2

# Данные: .word/.byte — списки выражений (эхо стримера печатает значения
# ДЕСЯТИЧНО — это отладочный вывод, не печать ассемблера).
  .byte 10
  .word 177776, 65535.
  .word 10, 20., 0x10

# Однозначные GNU-локальные метки работают и в восьмеричном режиме.
1:
  inc r0
  jmp 1b

# CHECK: mov #10, R0
# CHECK: encoding: [0xc0,0x15,0x08,0x00]
# CHECK: mov #12, R0
# CHECK: encoding: [0xc0,0x15,0x0a,0x00]
# CHECK: mov #20, R0
# CHECK: encoding: [0xc0,0x15,0x10,0x00]
# CHECK: mov #37, R0
# CHECK: encoding: [0xc0,0x15,0x1f,0x00]
# CHECK: movb R0, 144(R1)
# CHECK: encoding: [0x31,0x90,0x64,0x00]
# CHECK: mov 100(R2), R0
# CHECK: encoding: [0x80,0x1c,0x40,0x00]
# CHECK: emt 12
# CHECK: encoding: [0x0a,0x88]
# CHECK: emt 14
# CHECK: encoding: [0x0c,0x88]
# CHECK: mark 4
# CHECK: encoding: [0x04,0x0d]
# «4.» печатается как значение: обе строки вывода идентичны.
# CHECK: mark 4
# CHECK: encoding: [0x04,0x0d]
# CHECK: .p2align{{[ \t]+}}1, 0x0
# CHECK: .zero{{[ \t]+}}4
# CHECK: .byte{{[ \t]+}}10
# CHECK: .short{{[ \t]+}}177776
# CHECK: .short{{[ \t]+}}177777
# CHECK: .short{{[ \t]+}}10
# CHECK: .short{{[ \t]+}}24
# CHECK: .short{{[ \t]+}}20
# CHECK: jmp .Ltmp0
