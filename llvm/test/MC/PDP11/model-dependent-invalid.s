# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o /dev/null %s 2>&1 | FileCheck %s
# RUN: not llvm-mc -triple=pdp11-unknown-none-elf -pdp11-warn-model-dependent=false -filetype=obj -o /dev/null %s 2>&1 | FileCheck --check-prefix=OPTOFF %s

# Форма (е) модель-зависимых комбинаций (PDP11.md §1.4 п.3): переход
# по регистру (режим 0) — «JMP Rn» / «JSR R,Rn» — вызывает аварийное
# прерывание (trap 4/10 в зависимости от модели). ЖЁСТКАЯ ошибка
# ассемблера; в отличие от форм (а)–(д) (см. model-dependent-warn.s)
# опцией -pdp11-warn-model-dependent=false НЕ отключается — второй
# RUN проверяет это явно.

_start:
  jmp r3
# CHECK: error: «JMP Rn» (режим 0) вызывает аварийное прерывание
# OPTOFF: error: «JMP Rn» (режим 0) вызывает аварийное прерывание
  jsr r5, r0
# CHECK: error: «JSR R,Rn» (режим 0) вызывает аварийное прерывание
# OPTOFF: error: «JSR R,Rn» (режим 0) вызывает аварийное прерывание
