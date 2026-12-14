# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Управляющие команды базового набора (PDP11.md §1.3): JSR 004RDD,
# XOR 074RDD, RTS 00020R, MARK 0064NN, EMT 104000-104377,
# TRAP 104400-104777, SOB 077RNN (цель назад — фиксация sob6).
# «(R0)» и «@R0» — один режим 1; каноническая печать — «@R0».

_start:
  jsr r5, (r0)
  jsr pc, 2(sp)
  xor r2, -(r1)
  rts r5
  rts pc
  mark 6.
  emt 342
  emt 0
  trap 12
  trap 72
1:
  sob r2, 1b
  sob r5, 1b

# CHECK: jsr R5, @R0
# CHECK: encoding: [0x48,0x09]
# CHECK: jsr PC, 2(SP)
# CHECK: encoding: [0xf6,0x09,0x02,0x00]
# CHECK: xor R2, -(R1)
# CHECK: encoding: [0xa1,0x78]
# CHECK: rts R5
# CHECK: encoding: [0x85,0x00]
# CHECK: rts PC
# CHECK: encoding: [0x87,0x00]
# CHECK: mark 6
# CHECK: encoding: [0x06,0x0d]
# CHECK: emt 342
# CHECK: encoding: [0xe2,0x88]
# CHECK: emt 0
# CHECK: encoding: [0x00,0x88]
# CHECK: trap 12
# CHECK: encoding: [0x0a,0x89]
# CHECK: trap 72
# CHECK: encoding: [0x3a,0x89]
# CHECK: sob R2, .Ltmp0
# CHECK: encoding: [0b10AAAAAA,0x7e]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_sob6
# CHECK: sob R5, .Ltmp0
# CHECK: encoding: [0b01AAAAAA,0x7f]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_sob6
