# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -show-encoding %s | FileCheck %s

# EIS (PDP11.md §1.3, §5.1): MUL 070RSS (feature +mul), DIV 071RSS,
# ASH 072RSS, ASHC 073RSS (feature +eis; +eis подразумевает +mul).
# Регистр команды — просто GR16; пары R:R+1 выбираются на уровне
# семантики (§1.4). Формы с доп. словом — как у базовых команд.
# Отдельная проверка «+mul без +eis» — ins-mul.s; ошибки фич —
# feature-gate-invalid.s.

_start:
  mul r0, r1
  mul r2, (r5)+
  div r0, @r2
  div r2, -(r1)
  ash r3, r4
  ash r5, (r1)
  ashc r2, 4(r5)
  ashc r4, @#100

# CHECK: mul R0, R1
# CHECK: encoding: [0x01,0x70]
# CHECK: mul R2, (R5)+
# CHECK: encoding: [0x95,0x70]
# CHECK: div R0, @R2
# CHECK: encoding: [0x0a,0x72]
# CHECK: div R2, -(R1)
# CHECK: encoding: [0xa1,0x72]
# CHECK: ash R3, R4
# CHECK: encoding: [0xc4,0x74]
# CHECK: ash R5, @R1
# CHECK: encoding: [0x49,0x75]
# CHECK: ashc R2, 4(R5)
# CHECK: encoding: [0xb5,0x76,0x04,0x00]
# CHECK: ashc R4, @#100
# CHECK: encoding: [0x1f,0x77,0x40,0x00]
