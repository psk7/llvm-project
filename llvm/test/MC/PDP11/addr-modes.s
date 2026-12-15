# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Полное покрытие режимов адресации (PDP11.md §1.2): все 12 форм
# операнда как источник и как приёмник, включая PC-спецформы
# «#n» (27), «@#A» (37), относительную «A» (67) и косвенную
# относительную «@A» (77), байтовый автоинкремент, индекс со
# ЗНАКОМ («-2(SP)» — классический доступ к аргументам вызывающего,
# унарный минус поддержан с E1.7).
# Константа 170000 в относительных режимах — ВЫРАЖЕНИЕ-фиксация
# pc16 (доп. слово = A-(PC после слова), зависит от адреса):
# сворачивание в imm писало бы сырую константу (баг, закрытый E1.7).

sym = 170000
_start:
  mov r0, r1
  mov @r1, r2
  mov (r2)+, r3
  mov @(r3)+, r4
  mov -(r4), r5
  mov @-(r5), r0
  mov 6(r0), r1
  mov @6(r1), r2
  mov #100, r3
  mov @#200, r4
  mov sym, r5
  mov @sym, r0
  mov r0, @r1
  mov r1, (r2)+
  mov r2, -(r3)
  mov r3, @-(r4)
  mov r4, 6(r5)
  mov r5, @6(r0)
  mov r0, sym
  mov r1, @sym
  movb (r6)+, r0
  movb #177400, @#170
  mov -2(sp), r0
  movb -4.(r1), r2
  mov @-2(r3), r4

# CHECK: mov R0, R1
# CHECK: encoding: [0x01,0x10]
# CHECK: mov @R1, R2
# CHECK: encoding: [0x42,0x12]
# CHECK: mov (R2)+, R3
# CHECK: encoding: [0x83,0x14]
# CHECK: mov @(R3)+, R4
# CHECK: encoding: [0xc4,0x16]
# CHECK: mov -(R4), R5
# CHECK: encoding: [0x05,0x19]
# CHECK: mov @-(R5), R0
# CHECK: encoding: [0x40,0x1b]
# CHECK: mov 6(R0), R1
# CHECK: encoding: [0x01,0x1c,0x06,0x00]
# CHECK: mov @6(R1), R2
# CHECK: encoding: [0x42,0x1e,0x06,0x00]
# CHECK: mov #100, R3
# CHECK: encoding: [0xc3,0x15,0x40,0x00]
# CHECK: mov @#200, R4
# CHECK: encoding: [0xc4,0x17,0x80,0x00]
# CHECK: mov 170000, R5
# CHECK: encoding: [0xc5,0x1d,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: mov @170000, R0
# CHECK: encoding: [0xc0,0x1f,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: mov R0, @R1
# CHECK: encoding: [0x09,0x10]
# CHECK: mov R1, (R2)+
# CHECK: encoding: [0x52,0x10]
# CHECK: mov R2, -(R3)
# CHECK: encoding: [0xa3,0x10]
# CHECK: mov R3, @-(R4)
# CHECK: encoding: [0xec,0x10]
# CHECK: mov R4, 6(R5)
# CHECK: encoding: [0x35,0x11,0x06,0x00]
# CHECK: mov R5, @6(R0)
# CHECK: encoding: [0x78,0x11,0x06,0x00]
# CHECK: mov R0, 170000
# CHECK: encoding: [0x37,0x10,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: mov R1, @170000
# CHECK: encoding: [0x7f,0x10,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: movb (SP)+, R0
# CHECK: encoding: [0x80,0x95]
# CHECK: movb #177400, @#170
# CHECK: encoding: [0xdf,0x95,0x00,0xff,0x78,0x00]
# CHECK: mov -2(SP), R0
# CHECK: encoding: [0x80,0x1d,0xfe,0xff]
# CHECK: movb -4(R1), R2
# CHECK: encoding: [0x42,0x9c,0xfc,0xff]
# CHECK: mov @-2(R3), R4
# CHECK: encoding: [0xc4,0x1e,0xfe,0xff]
