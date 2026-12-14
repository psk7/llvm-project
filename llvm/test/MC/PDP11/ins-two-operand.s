# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Все двухоперандные команды базового набора (PDP11.md §1.3):
# MOV/MOVB/CMP/CMPB/BIT/BITB/BIC/BICB/BIS/BISB/ADD/SUB — коды
# 01/11, 02/12, 03/13, 04/14, 05/15, 06, 16. Формы операндов —
# различные режимы адресации; канонические кодировки сверены с ТЗ §1.

_start:
  mov r1, r2
  movb (r0)+, -(r3)
  cmp @r4, 100(r5)
  cmpb #177400, @#20
  bit r0, r0
  bitb @-(r1), (r2)+
  bic 4(r3), r4
  bicb @#100, r5
  bis r1, @r2
  bisb 20(r0), 30(r1)
  add #1, sp
  sub r5, r4

# CHECK: mov R1, R2
# CHECK: encoding: [0x42,0x10]
# CHECK: movb (R0)+, -(R3)
# CHECK: encoding: [0x23,0x94]
# CHECK: cmp @R4, 100(R5)
# CHECK: encoding: [0x35,0x23,0x40,0x00]
# CHECK: cmpb #177400, @#20
# CHECK: encoding: [0xdf,0xa5,0x00,0xff,0x10,0x00]
# CHECK: bit R0, R0
# CHECK: encoding: [0x00,0x30]
# CHECK: bitb @-(R1), (R2)+
# CHECK: encoding: [0x52,0xba]
# CHECK: bic 4(R3), R4
# CHECK: encoding: [0xc4,0x4c,0x04,0x00]
# CHECK: bicb @#100, R5
# CHECK: encoding: [0xc5,0xc7,0x40,0x00]
# CHECK: bis R1, @R2
# CHECK: encoding: [0x4a,0x50]
# CHECK: bisb 20(R0), 30(R1)
# CHECK: encoding: [0x31,0xdc,0x10,0x00,0x18,0x00]
# CHECK: add #1, SP
# CHECK: encoding: [0xc6,0x65,0x01,0x00]
# CHECK: sub R5, R4
# CHECK: encoding: [0x44,0xe1]
