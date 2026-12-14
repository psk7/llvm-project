# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t %s
# RUN: llvm-readobj -r %t | FileCheck --check-prefix=RELOC %s
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mattr=+eis,+fis,+mxps -filetype=obj -o %t2 %s
# RUN: llvm-readobj -h %t2 | FileCheck --check-prefix=FLAGS %s

# ELF-релокации PDP-11 (PDP11.md §3.2, RELA — адденд в релокации,
# поле в объекте нулевое) и e_flags по features (§3.2):
#   «#sym» / «@#sym» / «.word sym»  -> R_PDP11_16  (S+A);
#   «sym» / «@sym» / «jmp sym»      -> R_PDP11_PC16 (S+A-P);
#   «.byte sym»                     -> R_PDP11_8;
#   ветвь на глобальный символ консервативно релаксирует в JMP
#   (как M68k: fixupNeedsRelaxation при !Resolved) — релокация PC16
#   у доп. слова JMP.
# Матрица приём/отказ по фичам — feature-gate-invalid.s; набор
# e_flags проверяется вторым прогоном с -mattr (EIS|FIS|MXPS|MUL
# = 0xF: +eis подразумевает +mul).

  .text
  .globl extsym
  .globl brtgt
_start:
  br brtgt
  mov #extsym, r0
  mov @#extsym, r1
  mov extsym, r2
  mov @extsym, r3
  jmp extsym
  .word extsym
  .word extsym+2
  .byte extsym

# RELOC: Relocations [
# RELOC: 0x2 R_PDP11_PC16 brtgt 0x0
# RELOC: 0x6 R_PDP11_16 extsym 0x0
# RELOC: 0xA R_PDP11_16 extsym 0x0
# RELOC: 0xE R_PDP11_PC16 extsym 0x0
# RELOC: 0x12 R_PDP11_PC16 extsym 0x0
# RELOC: 0x16 R_PDP11_PC16 extsym 0x0
# RELOC: 0x18 R_PDP11_16 extsym 0x0
# RELOC: 0x1A R_PDP11_16 extsym 0x2
# RELOC: 0x1C R_PDP11_8 extsym 0x0
# RELOC: ]

# FLAGS: Flags [ (0xF)
# FLAGS: EF_PDP11_EIS (0x1)
# FLAGS: EF_PDP11_FIS (0x2)
# FLAGS: EF_PDP11_MUL (0x8)
# FLAGS: EF_PDP11_MXPS (0x4)
