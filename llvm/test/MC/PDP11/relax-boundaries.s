# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t %s
# RUN: llvm-objdump -d %t | FileCheck %s

# Границы релаксации переходов (PDP11.md §6.5, E1.1): смещение Bcc —
# знаковое 8-битное в СЛОВАХ от PC+2, диапазон -128..127.
#   br на +127 слов  — НЕ релаксирует (остаётся 2-байтовым);
#   br на +128 слов  — релаксирует в 4-байтовый JMP;
#   bne далеко вперёд — BRCC_FAR: «B!cc .+6; JMP» (6 байт);
#   br далеко назад   — релаксирует в JMP.
# Счётчики .rept — ДЕСЯТИЧНЫЕ (с точкой): «127.» = 127 nop'ов.
# (Восьмеричная запись без точки дала бы 127₈=87 и сдвинула границы.)

_start:
  br 1f
  .rept 127.
  nop
  .endr
1:
  br 2f
  .rept 128.
  nop
  .endr
2:
  bne 3f
  .rept 200.
  nop
  .endr
3:
4:
  .rept 130.
  nop
  .endr
  br 4b

# +127 слов: остался BR (смещение 0x7f), метка 1 на 0x100.
# CHECK: 0: 7f 01
# CHECK: br 400 <_start+0x100>
# +128 слов: BR -> JMP (4 байта), цель .Ltmp2 на 0x202.
# CHECK: 100: 77 00 00 01
# CHECK: jmp 1004
# дальний BNE: BRCC_FAR — инвертированное BEQ пропускает JMP
# (цель скипа 0x20a), JMP уходит на метку 3/4 (0x39a).
# CHECK: 204: 02 03
# CHECK: beq 1012 <_start+0x20a>
# CHECK: 206: 77 00 90 01
# CHECK: jmp 1632
# дальний назад: br 4b (метка 4 на 0x39a, br на 0x49e) -> JMP.
# CHECK: 49e: 77 00 f8 fe
# CHECK: jmp 1632
