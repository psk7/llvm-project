# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis -show-encoding %s | FileCheck %s

# EIS (PDP11.md §1.3, §5.1): MUL 070RSS (feature +mul), DIV 071RSS,
# ASH 072RSS, ASHC 073RSS (feature +eis; +eis подразумевает +mul).
# Порядок операндов — MACRO-11 / GNU as (§0 п.4): «mul src,R» — источник
# ПЕРВЫЙ, регистр ВТОРОЙ (до E3.7 было наоборот; с E3.7 CodeGen
# порождает EIS-команды — mul-eis.ll в CodeGen/PDP11).
# Регистр команды — просто GR16; пары R:R+1 выбираются на уровне
# семантики (§1.4). Формы с доп. словом — как у базовых команд.
# Отдельная проверка «+mul без +eis» — ins-mul.s; ошибки фич —
# feature-gate-invalid.s.

_start:
  mul r1, r0
  mul (r5)+, r2
  div @r2, r0
  div -(r1), r2
  ash r4, r3
  ash (r1), r5
  ashc 4(r5), r2
  ashc @#100, r4

# CHECK: mul R1, R0
# CHECK: encoding: [0x01,0x70]
# CHECK: mul (R5)+, R2
# CHECK: encoding: [0x95,0x70]
# CHECK: div @R2, R0
# CHECK: encoding: [0x0a,0x72]
# CHECK: div -(R1), R2
# CHECK: encoding: [0xa1,0x72]
# CHECK: ash R4, R3
# CHECK: encoding: [0xc4,0x74]
# CHECK: ash @R1, R5
# CHECK: encoding: [0x49,0x75]
# CHECK: ashc 4(R5), R2
# CHECK: encoding: [0xb5,0x76,0x04,0x00]
# CHECK: ashc @#100, R4
# CHECK: encoding: [0x1f,0x77,0x40,0x00]
