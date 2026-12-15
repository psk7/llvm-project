# RUN: llvm-mc -triple=pdp11-unknown-none-elf -show-encoding %s | FileCheck %s --check-prefix=ASM
# RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t %s
# RUN: llvm-objdump -t %t | FileCheck %s --check-prefix=SYMS
# RUN: llvm-objdump -d %t | FileCheck %s --check-prefix=DIS

# Локальные метки MACRO-11 «n$» (PDP11.md §18, E1.5): определение
# «10$:», ссылки вперёд/назад в пределах блока, формы «#10$»,
# «.word 10$», цепочка «30$: 40$: nop», блоки (обычная метка рвёт,
# «.L» — нет, смена секции рвёт, «.enabl/.dsabl lsb»), совместимость
# с GNU-метками 1:/1b/1f. Символы переименовываются в приватные
# «.Lpdp11$<блок>$<n>» и в таблицу символов ELF не попадают (SYMS-NOT).
# Комментарий ассемблера — «;» (MACRO-11): «#» допустим только
# в начале строки (lit-строки) и как префикс иммедиата.
# Блоки: 1=_start, 2=mid, 3=.data, 4=.text (пустой), 5=.enabl lsb,
# 6=.dsabl lsb (продолжается до конца файла).

_start:
  br 10$              ; ссылка вперёд
10$:
  nop
  bne 10$             ; ссылка назад
  jmp 10$
  mov #10$, r0
  .word 10$, 20$
20$:
  nop
30$: 40$: nop         ; цепочка определений + инструкция на строке
.Lcomp:               ; метка компилятора: блок НЕ рвёт
  bne 10$             ; всё ещё блок 1
# ASM: br .Lpdp11$1$10
# ASM: .Lpdp11$1$10:
# ASM: nop
# ASM: bne .Lpdp11$1$10
# ASM: jmp .Lpdp11$1$10
# ASM: mov #.Lpdp11$1$10, R0
# ASM: .short{{[ \t]+}}.Lpdp11$1$10
# ASM: .short{{[ \t]+}}.Lpdp11$1$20
# ASM: .Lpdp11$1$20:
# ASM: nop
# ASM: .Lpdp11$1$30:
# ASM: .Lpdp11$1$40:
# ASM: nop
# ASM: .Lcomp:
# ASM: bne .Lpdp11$1$10

mid:                  ; обычная метка: блок рвётся
  br 10$              ; блок 2: определение ниже
10$:
  nop
# ASM: mid:
# ASM: br .Lpdp11$2$10
# ASM: .Lpdp11$2$10:
# ASM: nop

  .data               ; смена секции: блок 3
  .word 10$           ; ссылка на определение ниже
10$:
  .word 177           ; восьмеричное 177 = 127
  .text               ; смена секции: блок 4 (пустой)
# ASM: .short{{[ \t]+}}.Lpdp11$3$10
# ASM: .Lpdp11$3$10:
# ASM: .short{{[ \t]+}}177

  .enabl lsb          ; закрывает блок 4 -> блок 5
  br 10$
10$:
  nop
inside:               ; не рвёт: действует «.enabl lsb»
  bne 10$             ; тот же блок 5
  .dsabl lsb          ; закрывает блок 5 -> блок 6
  br 10$
10$:
  nop
# ASM: br .Lpdp11$5$10
# ASM: .Lpdp11$5$10:
# ASM: nop
# ASM: inside:
# ASM: bne .Lpdp11$5$10
# ASM: br .Lpdp11$6$10
# ASM: .Lpdp11$6$10:
# ASM: nop

1:                    ; GNU-directional: временный символ, блок не рвёт
  bne 10$             ; блок 6: ссылка назад
  nop
  jmp 1b
  jmp 1f
1:
  br 10$              ; ссылка назад в том же блоке 6
  nop
# ASM: bne .Lpdp11$6$10
# ASM: jmp .Ltmp0
# ASM: jmp .Ltmp1
# ASM: br .Lpdp11$6$10

# Таблица символов: только осмысленные имена; никаких «n$»
# и «.Lpdp11$…» (приватные/temp-символы не эмитятся).
# SYMS: SYMBOL TABLE
# SYMS: _start
# SYMS-NOT: Lpdp11
# SYMS: mid
# SYMS-NOT: Lpdp11
# SYMS: inside
# SYMS-NOT: Lpdp11

# Дизассембл: абсолютные цели печатаются восьмерично; локальные
# ветвления разрешены на месте (поле заполнено), imm-слова «#10$»
# и «.word 10$» — релокации R_PDP11_16 на секцию (канон LLVM),
# поля нулевые.
# DIS: br 2 <_start+0x2>
# DIS: bne 2 <_start+0x2>
# DIS: jmp 2
# DIS: mov #0, R0
# DIS: bne 2 <_start+0x2>
# DIS: br 32 <mid+0x2>
# DIS: br 36 <mid+0x6>
# DIS: bne 36 <mid+0x6>
# DIS: br 44 <inside+0x4>
# DIS: bne 44 <inside+0x4>
# DIS: jmp 46
# DIS: jmp 62
# DIS: br 44 <inside+0x4>
