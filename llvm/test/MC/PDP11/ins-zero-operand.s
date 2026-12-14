# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Безоперандные команды (PDP11.md §1.3): HALT 0, WAIT 1, RTI 2,
# BPT 3, IOT 4, RESET 5, RTT 6, NOP 000240 и команды флагов
# CLC 000241 … SCC 000277 (базовое слово + биты флагов N/Z/V/C).

  halt
  wait
  rti
  bpt
  iot
  reset
  rtt
  nop
  clc
  clv
  clz
  cln
  ccc
  sec
  sev
  sez
  sen
  scc

# CHECK: halt
# CHECK: encoding: [0x00,0x00]
# CHECK: wait
# CHECK: encoding: [0x01,0x00]
# CHECK: rti
# CHECK: encoding: [0x02,0x00]
# CHECK: bpt
# CHECK: encoding: [0x03,0x00]
# CHECK: iot
# CHECK: encoding: [0x04,0x00]
# CHECK: reset
# CHECK: encoding: [0x05,0x00]
# CHECK: rtt
# CHECK: encoding: [0x06,0x00]
# CHECK: nop
# CHECK: encoding: [0xa0,0x00]
# CHECK: clc
# CHECK: encoding: [0xa1,0x00]
# CHECK: clv
# CHECK: encoding: [0xa2,0x00]
# CHECK: clz
# CHECK: encoding: [0xa4,0x00]
# CHECK: cln
# CHECK: encoding: [0xa8,0x00]
# CHECK: ccc
# CHECK: encoding: [0xaf,0x00]
# CHECK: sec
# CHECK: encoding: [0xb1,0x00]
# CHECK: sev
# CHECK: encoding: [0xb2,0x00]
# CHECK: sez
# CHECK: encoding: [0xb4,0x00]
# CHECK: sen
# CHECK: encoding: [0xb8,0x00]
# CHECK: scc
# CHECK: encoding: [0xbf,0x00]
