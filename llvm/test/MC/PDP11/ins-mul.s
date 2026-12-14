# RUN: llvm-mc -triple=pdp11-unknown-none-elf -mcpu=vm1g -show-encoding %s | FileCheck %s

# К1801ВМ1Г = ВМ1А + MUL (PDP11.md §0 п.7, §5.1): feature +mul БЕЗ
# остальной EIS — на vm1g доступна ТОЛЬКО MUL (DIV/ASH/ASHC — нет,
# см. feature-gate-invalid.s). Позитивная часть матрицы фич.

_start:
  mul r2, (r5)+
  mul r4, @#100

# CHECK: mul R2, (R5)+
# CHECK: encoding: [0x95,0x70]
# CHECK: mul R4, @#100
# CHECK: encoding: [0x1f,0x71,0x40,0x00]
