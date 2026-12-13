# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -pdp11-asm-octal=false -filetype=obj -o /dev/null %s 2>&1 | FileCheck %s

# Локальные метки «n$» — часть диалекта MACRO-11 (§18) и лексируются
# тем же флагом, что восьмеричные числа: при -pdp11-asm-octal=false
# «10$» — не идентификатор (цифры — десятичное число, «$» — мусор).

_start:
  bne 10$
# CHECK: error: ожидается «,» или конец инструкции
