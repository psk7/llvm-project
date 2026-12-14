# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+fis -show-encoding %s | FileCheck %s

# FIS (PDP11.md §1.3, §5.1): FADD 07500R, FSUB 07501R, FMUL 07502R,
# FDIV 07503R — операнды на «стеке», на который указывает регистр R.
# В CodeGen FIS доступна только через intrinsics/builtins (§0 п.8);
# здесь — MC-слой: ассемблирование/дизассемблирование полного набора.

_start:
  fadd r0
  fsub r1
  fmul r2
  fdiv r3
  fadd sp

# CHECK: fadd R0
# CHECK: encoding: [0x00,0x7a]
# CHECK: fsub R1
# CHECK: encoding: [0x09,0x7a]
# CHECK: fmul R2
# CHECK: encoding: [0x12,0x7a]
# CHECK: fdiv R3
# CHECK: encoding: [0x1b,0x7a]
# CHECK: fadd SP
# CHECK: encoding: [0x06,0x7a]
