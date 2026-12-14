# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mcpu=vm1a -show-encoding %s | FileCheck %s

# Собственные команды К1801ВМ1А (PDP11.md §1.3.1): START 000012,
# STEP 000016 (feature +vm1) и MFPS 1067DD / MTPS 1064SS
# (feature +mxps; обе включены в vm1a). CodeGen их не порождает.

_start:
  start
  step
  mfps r0
  mfps 4(r1)
  mtps @#100
  mtps (r2)+

# CHECK: start
# CHECK: encoding: [0x0a,0x00]
# CHECK: step
# CHECK: encoding: [0x0e,0x00]
# CHECK: mfps R0
# CHECK: encoding: [0xc0,0x8d]
# CHECK: mfps 4(R1)
# CHECK: encoding: [0xf1,0x8d,0x04,0x00]
# CHECK: mtps @#100
# CHECK: encoding: [0x1f,0x8d,0x40,0x00]
# CHECK: mtps (R2)+
# CHECK: encoding: [0x12,0x8d]
