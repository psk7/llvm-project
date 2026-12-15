# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t %s
# RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

# Константные цели PC-относительных форм (E1.7): «mov 170000,r5»,
# «jmp -8.», «br -128.» — доп. слово/смещение зависят от адреса
# инструкции, поэтому чистая константа идёт ВЫРАЖЕНИЕМ-фиксацией
# (fixup_pdp11_pc16 / br8) и резолвится ассемблером на месте через
# хук evaluateFixup бэкенда. До E1.7 константа писалась в код сырым
# значением (без вычитания PC) — код был неверен.
# Отрицательные цели проверяют wraparound адресного пространства
# 16 бит: дизассемблер печатает их по модулю 64К (§0 п.3).

_start:
  mov 170000, r5
  mov @170000, r0
  jmp -8.
  br -128.
  sob r1, 2.

# CHECK: mov 170000, R5
# CHECK: encoding: [0xc5,0x1d,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: mov @170000, R0
# CHECK: encoding: [0xc0,0x1f,A,A]
# CHECK: fixup A - offset: 2, value: 170000, kind: fixup_pdp11_pc16
# CHECK: jmp -10
# CHECK: encoding: [0x77,0x00,A,A]
# CHECK: fixup A - offset: 2, value: -10, kind: fixup_pdp11_pc16
# CHECK: br -200
# CHECK: encoding: [A,0x01]
# CHECK: fixup A - offset: 0, value: -200, kind: fixup_pdp11_br8
# CHECK: sob R1, 2
# CHECK: encoding: [0b01AAAAAA,0x7e]
# CHECK: fixup A - offset: 0, value: 2, kind: fixup_pdp11_sob6

# Круг: цели вычислены и записаны; отрицательные завёрнуты по 64К.
# OBJ: mov 170000, R5
# OBJ: mov @170000, R0
# OBJ: jmp 177770
# OBJ: br 177600
# OBJ: sob R1, 2
