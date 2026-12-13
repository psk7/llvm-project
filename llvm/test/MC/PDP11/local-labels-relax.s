# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t %s
# RUN: llvm-objdump -d %t | FileCheck %s

# Дальняя ссылка на локальную метку MACRO-11 через границу релаксации
# (§6.5, E1.5): bne релаксирует в «B!cc .+6; JMP» (BRCC_FAR), цель —
# приватный символ .Lpdp11$1$10. «.rept 200» — 128 слов (200₈).
_start:
  bne 10$
  .rept 200
  nop
  .endr
10$:
  nop
# CHECK: beq 6 <_start+0x6>
# CHECK: jmp 406
