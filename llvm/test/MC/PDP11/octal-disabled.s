# RUN: llvm-mc -triple=pdp11-unknown-none-elf -pdp11-asm-octal=false -show-encoding %s | FileCheck %s

# Выключенный режим MACRO-11 (-pdp11-asm-octal=false): «голые» числа
# читаются стандартно (десятично), как в GNU-стиле.

_start:
  mov #10, r0
  mov #99, r0

# CHECK: mov #12, R0
# CHECK: encoding: [0xc0,0x15,0x0a,0x00]
# CHECK: mov #143, R0
# CHECK: encoding: [0xc0,0x15,0x63,0x00]
