# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o /dev/null %s 2>&1 | FileCheck %s

# Диапазонные ошибки переходов (PDP11.md §6.5): SOB — ровно 0..63
# слов назад (6-битное смещение); цель любого перехода обязана быть
# выровнена на слово. Обе диагностики — на этапе применения фиксаций
# (layout), текст — как в PDP11AsmBackend::adjustFixupValue.

_start:
5:
  nop
  .rept 64.
  nop
  .endr
  sob r0, 5b
# CHECK: error: SOB: цель вне диапазона (допустимо 0..63 слов назад)

6:
  br 6b
  .byte 1
7:
  .even
  br 7b
# CHECK: error: цель перехода не выровнена на слово (нечётный байт)
