# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o /dev/null %s 2>&1 | FileCheck --check-prefix=GEN %s
# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -mcpu=vm1g -filetype=obj -o /dev/null %s 2>&1 | FileCheck --check-prefix=VM1G %s
# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -mcpu=vm1a -filetype=obj -o /dev/null %s 2>&1 | FileCheck --check-prefix=VM1A %s

# Матрица feature-гейтинга (PDP11.md §5.1, §6.3): сообщение вида
# «instruction requires: <feature>» на каждой команде расширения.
#   generic — база 11/40: не проходит ни одна;
#   vm1g   — ВМ1Г = ВМ1А + mul: ошибки EIS (div/ash/ashc) и FIS,
#            mul/vm1/mxps ПРОХОДЯТ;
#   vm1a   — ВМ1А: дополнительно ошибка mul (vm1/mxps проходят).
# Позитивные прогоны: ins-eis.s, ins-mul.s, ins-fis.s, ins-vm1.s.

_start:
  mul r0, r1
# GEN: instruction requires: mul
# VM1A: instruction requires: mul
  div r0, r1
# GEN: instruction requires: eis
# VM1G: instruction requires: eis
# VM1A: instruction requires: eis
  ash r0, r1
# GEN: instruction requires: eis
# VM1G: instruction requires: eis
# VM1A: instruction requires: eis
  ashc r0, r1
# GEN: instruction requires: eis
# VM1G: instruction requires: eis
# VM1A: instruction requires: eis
  fadd r0
# GEN: instruction requires: fis
# VM1G: instruction requires: fis
# VM1A: instruction requires: fis
  fsub r0
# GEN: instruction requires: fis
# VM1G: instruction requires: fis
# VM1A: instruction requires: fis
  fmul r0
# GEN: instruction requires: fis
# VM1G: instruction requires: fis
# VM1A: instruction requires: fis
  fdiv r0
# GEN: instruction requires: fis
# VM1G: instruction requires: fis
# VM1A: instruction requires: fis
  start
# GEN: instruction requires: vm1
# GEN: instruction requires: vm1
  step
# VM1A-NOT: instruction requires: vm1
  mfps r0
# GEN: instruction requires: mxps
# GEN: instruction requires: mxps
  mtps r0
# VM1G-NOT: instruction requires: mul
# VM1A-NOT: instruction requires: vm1
# VM1G-NOT: instruction requires: vm1
# VM1G-NOT: instruction requires: mxps
# VM1A-NOT: instruction requires: mxps
