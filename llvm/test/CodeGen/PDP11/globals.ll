; Каркас CodeGen E2.1 (PDP11-STATE.md §4): llc собирает модуль БЕЗ функций
; в объектный файл elf32-pdp11: заголовок (EM_PDP11, e_flags по feature'ам),
; секция .data с содержимым глобала, символ глобала; альтернативно —
; ассемблерный текст. MachineVerifier включён с E2.3 (в каждом
; CodeGen-тесте), хотя тел функций здесь нет.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-readobj -h %t | FileCheck --check-prefix=HDR %s
; RUN: llvm-readobj --symbols %t | FileCheck --check-prefix=SYMS %s
; RUN: llvm-objdump -s %t | FileCheck --check-prefix=DUMP %s
; RUN: llc -mtriple=pdp11-unknown-none-elf "-mattr=+eis,+fis,+mxps" -verify-machineinstrs -filetype=obj -o %t2 %s
; RUN: llvm-readobj -h %t2 | FileCheck --check-prefix=FLAGS %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck --check-prefix=ASM %s

@g = global i16 42

; HDR: Format: elf32-pdp11
; HDR: Class: 32-bit
; HDR: DataEncoding: LittleEndian
; HDR: Type: Relocatable
; HDR: Machine: EM_PDP11 (0x41)
; generic (база 11/40): e_flags = 0.
; HDR: Flags [ (0x0)
; HDR: ]

; SYMS: Name: g
; SYMS: Value: 0x0
; SYMS: Size: 2
; SYMS: Binding: Global
; SYMS: Type: Object
; SYMS: Section: .data

; 42 (0x2a) little-endian словом в .data.
; DUMP: Contents of section .data:
; DUMP-NEXT: 0000 2a00

; -mattr=+eis,+fis,+mxps (+eis подразумевает +mul, §5.1) -> e_flags = 0xF
; (матрица битов — §3.2; тот же набор, что в MC/PDP11/elf-relocs.s).
; FLAGS: Flags [ (0xF)
; FLAGS: EF_PDP11_EIS (0x1)
; FLAGS: EF_PDP11_FIS (0x2)
; FLAGS: EF_PDP11_MUL (0x8)
; FLAGS: EF_PDP11_MXPS (0x4)
; FLAGS: ]

; Текстовая форма (DataLayout §7.1: выравнивание i16 — слово).
; Примечание E2.6: вывод пока НЕ round-trip — «.short 42» наш лексер
; читает восьмерично (0o42); диалект вывода чисел будет согласован на E2.6.
; ASM: .globl g
; ASM: g:
; ASM: .short 42
