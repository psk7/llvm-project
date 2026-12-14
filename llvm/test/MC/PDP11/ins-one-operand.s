# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s

# Все однооперандные команды базового набора (PDP11.md §1.3):
# CLR 0050DD … ASL 0063DD (+байтовые 1050-1063), SWAB 0003DD,
# SXT 0067DD, JMP 0001DD. Кодировки сверены с ТЗ §1; доп. слова
# режимов 27/37/6/7 — за первым словом в аппаратном порядке.

_start:
  clr r0
  clrb (r1)
  com @r2
  comb (r3)+
  inc -(r4)
  incb @-(r5)
  dec 100(r0)
  decb @#170
  neg r1
  negb (r2)+
  adc @r3
  adcb -(r4)
  sbc 20(r5)
  sbcb r0
  tst @r1
  tstb (r2)
  ror r3
  rorb -(r3)
  rol 4(r4)
  rolb @r4
  asr @#1000
  asrb r5
  asl (r5)+
  aslb @-(r5)
  swab r0
  sxt r1
  jmp @r3

# CHECK: clr R0
# CHECK: encoding: [0x00,0x0a]
# CHECK: clrb @R1
# CHECK: encoding: [0x09,0x8a]
# CHECK: com @R2
# CHECK: encoding: [0x4a,0x0a]
# CHECK: comb (R3)+
# CHECK: encoding: [0x53,0x8a]
# CHECK: inc -(R4)
# CHECK: encoding: [0xa4,0x0a]
# CHECK: incb @-(R5)
# CHECK: encoding: [0xad,0x8a]
# CHECK: dec 100(R0)
# CHECK: encoding: [0xf0,0x0a,0x40,0x00]
# CHECK: decb @#170
# CHECK: encoding: [0xdf,0x8a,0x78,0x00]
# CHECK: neg R1
# CHECK: encoding: [0x01,0x0b]
# CHECK: negb (R2)+
# CHECK: encoding: [0x12,0x8b]
# CHECK: adc @R3
# CHECK: encoding: [0x4b,0x0b]
# CHECK: adcb -(R4)
# CHECK: encoding: [0x64,0x8b]
# CHECK: sbc 20(R5)
# CHECK: encoding: [0xb5,0x0b,0x10,0x00]
# CHECK: sbcb R0
# CHECK: encoding: [0x80,0x8b]
# CHECK: tst @R1
# CHECK: encoding: [0xc9,0x0b]
# CHECK: tstb @R2
# CHECK: encoding: [0xca,0x8b]
# CHECK: ror R3
# CHECK: encoding: [0x03,0x0c]
# CHECK: rorb -(R3)
# CHECK: encoding: [0x23,0x8c]
# CHECK: rol 4(R4)
# CHECK: encoding: [0x74,0x0c,0x04,0x00]
# CHECK: rolb @R4
# CHECK: encoding: [0x4c,0x8c]
# CHECK: asr @#1000
# CHECK: encoding: [0x9f,0x0c,0x00,0x02]
# CHECK: asrb R5
# CHECK: encoding: [0x85,0x8c]
# CHECK: asl (R5)+
# CHECK: encoding: [0xd5,0x0c]
# CHECK: aslb @-(R5)
# CHECK: encoding: [0xed,0x8c]
# CHECK: swab R0
# CHECK: encoding: [0xc0,0x00]
# CHECK: sxt R1
# CHECK: encoding: [0xc1,0x0d]
# CHECK: jmp @R3
# CHECK: encoding: [0x4b,0x00]
