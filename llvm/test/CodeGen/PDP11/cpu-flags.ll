; ЭТАП E2.7 (PDP11.md §17 «cpu: cpu-vm1a.ll, cpu-vm1g-mul.ll,
; cpu-lsi11-mxps.ll» в рамках E2): ЦЕЛЕВОЙ CPU В CODEGEN.
;
; На E2 ни одна инструкция не зависит от features (EIS/FIS/MUL — этапы
; E3/E6): код для всех CPU одинаков. Что -mcpu меняет уже сейчас — e_flags
; объекта (PDP11ELFStreamer: EF_PDP11_* по features субтаргета, §3.2):
;   generic (11/40) — 0; vm1a — MXPS|VM1; vm1g — MUL|MXPS|VM1; lsi11 — MXPS.
; «Нет EIS-команд на vm1*» здесь подтверждается только тождеством кода
; всем остальным CPU; содержательная проверка — с появлением EIS-селекции
; (E3).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=generic -O2 -verify-machineinstrs -filetype=obj -o %t.generic.o %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1a -O2 -verify-machineinstrs -filetype=obj -o %t.vm1a.o %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -filetype=obj -o %t.vm1g.o %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=lsi11 -O2 -verify-machineinstrs -filetype=obj -o %t.lsi11.o %s
; RUN: llvm-readobj -h %t.generic.o | FileCheck %s --check-prefix=GENERIC
; RUN: llvm-readobj -h %t.vm1a.o | FileCheck %s --check-prefix=VM1A
; RUN: llvm-readobj -h %t.vm1g.o | FileCheck %s --check-prefix=VM1G
; RUN: llvm-readobj -h %t.lsi11.o | FileCheck %s --check-prefix=LSI11
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis,+fis,+mxps,+vm1 -O2 -verify-machineinstrs -filetype=obj -o %t.attr.o %s
; RUN: llvm-readobj -h %t.attr.o | FileCheck %s --check-prefix=ATTR
; Код одинаков для всех CPU: дизассемблер объектов совпадает (e_flags — только
; в заголовке). CPU по умолчанию — generic; новый пайплайн даёт тот же объект.
; RUN: llvm-objdump -d %t.generic.o | tail -n +3 > %t.generic.dis
; RUN: llvm-objdump -d %t.vm1a.o | tail -n +3 | diff --strip-trailing-cr - %t.generic.dis
; RUN: llvm-objdump -d %t.vm1g.o | tail -n +3 | diff --strip-trailing-cr - %t.generic.dis
; RUN: llvm-objdump -d %t.lsi11.o | tail -n +3 | diff --strip-trailing-cr - %t.generic.dis
; RUN: llvm-objdump -d %t.attr.o | tail -n +3 | diff --strip-trailing-cr - %t.generic.dis
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -filetype=obj -o %t.def.o %s
; RUN: llvm-readobj -h %t.def.o | FileCheck %s --check-prefix=GENERIC
; RUN: llc -mtriple=pdp11-unknown-none-elf -mcpu=vm1g -O2 -verify-machineinstrs -enable-new-pm -filetype=obj -o %t.vm1g2.o %s
; RUN: llvm-readobj -h %t.vm1g2.o | FileCheck %s --check-prefix=VM1G
; RUN: llvm-objdump -d %t.vm1g2.o | tail -n +3 | diff --strip-trailing-cr - %t.generic.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0

declare i16 @callee(i16)

define i16 @k(i16 %x) nounwind {
  %a = add i16 %x, 1
  %b = call i16 @callee(i16 %a)
  store i16 %b, ptr @g
  ret i16 %b
}

; GENERIC: Format: elf32-pdp11
; GENERIC: Machine: EM_PDP11 (0x41)
; GENERIC: Flags [ (0x0)
; GENERIC-NOT: EF_PDP11
; VM1A: Flags [ (0x14)
; VM1A-NEXT: EF_PDP11_MXPS (0x4)
; VM1A-NEXT: EF_PDP11_VM1 (0x10)
; VM1A-NOT: EF_PDP11_{{EIS|FIS|MUL}}
; VM1G: Flags [ (0x1C)
; VM1G-NEXT: EF_PDP11_MUL (0x8)
; VM1G-NEXT: EF_PDP11_MXPS (0x4)
; VM1G-NEXT: EF_PDP11_VM1 (0x10)
; VM1G-NOT: EF_PDP11_{{EIS|FIS}}
; LSI11: Flags [ (0x4)
; LSI11-NEXT: EF_PDP11_MXPS (0x4)
; LSI11-NOT: EF_PDP11_{{EIS|FIS|MUL|VM1}}
; ATTR: Flags [ (0x1F)
; ATTR-NEXT: EF_PDP11_EIS (0x1)
; ATTR-NEXT: EF_PDP11_FIS (0x2)
; ATTR-NEXT: EF_PDP11_MUL (0x8)
; ATTR-NEXT: EF_PDP11_MXPS (0x4)
; ATTR-NEXT: EF_PDP11_VM1 (0x10)
