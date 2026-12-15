# RUN: not llvm-mc -triple=pdp11-unknown-none-elf %s 2>&1 | FileCheck %s

# Ошибочные числовые формы MACRO-11 (PDP11.md §6.3): цифры 8/9 без точки —
# не восьмеричные (подсказка добавить точку); цифра после десятичной точки —
# дробных литералов нет; точка после hex-цифр; недопустимые аргументы .radix.

_start:
  mov #19, r0
# CHECK: error: invalid octal number '19': digits 8 and 9 require a decimal point for decimal, e.g. '19.'
  mov #1.5, r0
# CHECK: error: invalid decimal number: unexpected digit after decimal point (MACRO-11 decimal is written as 'N.')
  mov #0x1f., r0
# CHECK: error: invalid hexadecimal number: unexpected period (the decimal marker '.' is only valid after decimal digits, e.g. '17.')
  .radix 12
# CHECK: error: «.radix» поддерживает только 8 или 10, получено «12»
  .radix 9
# CHECK: error: «.radix» ожидает число 8 или 10

# Лексическая ошибка (цифры 8/9) в ЦЕЛЕВОЙ директиве — диагностика, а не
# краш: контракт AsmParser (parseStatement) требует, чтобы целевая директива
# возвращала Failure только при наличии pending error; токен-ошибка лексера
# сам по себе pending error не создаёт (PDP11AsmParser::directiveFailure,
# поймано на E2.6 двойной проверкой синтаксиса вывода llc).
  .word 19
# CHECK: error: invalid octal number '19': digits 8 and 9 require a decimal point for decimal, e.g. '19.'
  .byte 9
# CHECK: error: invalid octal number '9': digits 8 and 9 require a decimal point for decimal, e.g. '9.'
  .blkw 8
# CHECK: error: invalid octal number '8': digits 8 and 9 require a decimal point for decimal, e.g. '8.'
  .short 8, 1
# CHECK: error: invalid octal number '8': digits 8 and 9 require a decimal point for decimal, e.g. '8.'
