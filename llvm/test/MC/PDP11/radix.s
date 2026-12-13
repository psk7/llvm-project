# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# .radix 10 — «голые» числа читаются десятично; .radix 8 возвращает
# восьмеричный режим MACRO-11. Аргумент .radix всегда читается ДЕСЯТИЧНО
# (иначе «.radix 10» при восьмеричном режиме означало бы 8 и переключиться
# на десятичный было бы невозможно); запись «10.» также допустима.
# Шестнадцатеричные 0x не зависят от radix. Точка — по-прежнему маркер
# десятичной записи (в десятичном режиме избыточна, но допустима).

_start:
  mov #11, r0
  .radix 10
  mov #11, r0
  mov #11., r0
  mov #0x11, r0
  .radix 10.
  mov #20, r0
  .radix 8
  mov #11, r0

# CHECK: mov #11, R0
# CHECK: encoding: [0xc0,0x15,0x09,0x00]
# CHECK: mov #13, R0
# CHECK: encoding: [0xc0,0x15,0x0b,0x00]
# CHECK: mov #13, R0
# CHECK: encoding: [0xc0,0x15,0x0b,0x00]
# CHECK: mov #21, R0
# CHECK: encoding: [0xc0,0x15,0x11,0x00]
# CHECK: mov #24, R0
# CHECK: encoding: [0xc0,0x15,0x14,0x00]
# CHECK: mov #11, R0
# CHECK: encoding: [0xc0,0x15,0x09,0x00]
