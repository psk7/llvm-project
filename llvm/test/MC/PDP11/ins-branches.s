# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Все условные переходы (PDP11.md §1.3): коды условий — биты 15-8
# слова: BR..BLE = 1..7 (000400-003400₈), BPL..BCS = 128..135
# (100000-103400₈). Смещение — младший байт, фиксация br8.

_start:
  br 1f
  bne 1f
  beq 1f
  bge 1f
  blt 1f
  bgt 1f
  ble 1f
  bpl 1f
  bmi 1f
  bhi 1f
  blos 1f
  bvc 1f
  bvs 1f
  bcc 1f
  bcs 1f
1: nop

# CHECK: br .Ltmp0
# CHECK: encoding: [A,0x01]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bne .Ltmp0
# CHECK: encoding: [A,0x02]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: beq .Ltmp0
# CHECK: encoding: [A,0x03]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bge .Ltmp0
# CHECK: encoding: [A,0x04]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: blt .Ltmp0
# CHECK: encoding: [A,0x05]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bgt .Ltmp0
# CHECK: encoding: [A,0x06]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: ble .Ltmp0
# CHECK: encoding: [A,0x07]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bpl .Ltmp0
# CHECK: encoding: [A,0x80]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bmi .Ltmp0
# CHECK: encoding: [A,0x81]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bhi .Ltmp0
# CHECK: encoding: [A,0x82]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: blos .Ltmp0
# CHECK: encoding: [A,0x83]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bvc .Ltmp0
# CHECK: encoding: [A,0x84]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bvs .Ltmp0
# CHECK: encoding: [A,0x85]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bcc .Ltmp0
# CHECK: encoding: [A,0x86]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
# CHECK: bcs .Ltmp0
# CHECK: encoding: [A,0x87]
# CHECK: fixup A - offset: 0, value: .Ltmp0, kind: fixup_pdp11_br8
