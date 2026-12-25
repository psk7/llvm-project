; ЭТАПЫ E2.7/E3.1/E3.2/E3.3/E3.4/E3.5/E3.6 (PDP11-STATE.md §4): ИЗВЕСТНО НЕСДЕЛАННОЕ —
; честные отказы.
;
; Всё, что выходит за рамки сделанного (E2: i16, вызовы, кадр, load/store,
; ветвления — §2 ТЗ; E3.1: mul/div/rem, сдвиги, подсчёт битов и soft-float —
; libcall'ы, libcalls.ll; E3.2: and/xor/not/bswap — and-or-xor.ll; E3.3:
; ADD/SUB i32/i64 — i32.ll, i64.ll; E3.4: ветвление по сравнению i32/i64 и
; по fcmp — i32.ll, i64.ll, libcalls.ll; E3.5: значение сравнения i32/i64 и
; fcmp — i32.ll, i64.ll, libcalls.ll; E3.6: типы i8/i1 — байтовые load/store,
; преобразования sext/zext/trunc — byte-ops.ll, i8.ll, sext-zext.ll, i1.ll),
; обязано заканчиваться диагностикой,
; а НЕ молчаливым неверным кодом. Здесь — операции, у которых пока нет
; селекции: общий код LLVM останавливается с «LLVM ERROR: Cannot select: …»
; (для EH — eh-diag.ll).
;
; Исполняемый перечень для следующих этапов — реализуя пункт, этап убирает
; его строку отсюда и добавляет позитивный тест:
;   * E3 — типы i1/i8/i32/i64 (ТЗ §2): llvm.{s,u}mul.with.overflow i32/i64 —
;     цепочки переноса (E3.14); i16 при +mul сделано на E3.8 (mul-pair.ll),
;     без +mul — честный отказ (smulo.ll ниже: нет команды MUL);
;     llvm.{s,u}add/sub.with.overflow i32/i64 — значение компилируется
;     (E3.3), бит переполнения как ЗНАЧЕНИЕ — сделано на E3.5 (i32.ll
;     cmp_val_uaddov, i64.ll cmp64_val_ssubov); ветвление по fcmp и по биту
;     переполнения — E3.4 (libcalls.ll fcmpbr32/fcmpbr64, i32.ll br_uaddov);
;   * E3+ — таблица переходов (br_jt: нужны продюсеры JumpTable/
;     ConstantPool), indirectbr (brind);
;   * E4 — атомики (AtomicLoad/AtomicStore, §7.4);
;   * E6 — inline asm с регистровыми ограничениями (общая диагностика
;     AsmPrinter — не падение); inline asm без операндов работает
;     (naked.ll).
;
; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/jumptable.ll 2>&1 | FileCheck %s --check-prefix=JT
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/indirectbr.ll 2>&1 | FileCheck %s --check-prefix=BRIND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicload.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicstore.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/smulo.ll 2>&1 | FileCheck %s --check-prefix=SMULO
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/smulo.ll 2>&1 | FileCheck %s --check-prefix=SMULO
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/umulo32.ll 2>&1 | FileCheck %s --check-prefix=UMULO32
; RUN: not llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/asmreg.ll 2>&1 | FileCheck %s --check-prefix=ASMREG

; JT: LLVM ERROR: Cannot select: {{t[0-9]+: ch = br_jt}}
; BRIND: LLVM ERROR: Cannot select: {{t[0-9]+: ch = brind}}
; ATOMIC: LLVM ERROR: Cannot select: {{t[0-9]+: .*(AtomicLoad|AtomicStore)}}
; SMULO: LLVM ERROR: PDP11: llvm.smul.with.overflow.i16 {{.*\+mul: -mcpu=vm1g}}
; UMULO32: LLVM ERROR: PDP11: llvm.umul.with.overflow.i32 {{.*}}E3.14
; ASMREG: could not allocate output register for constraint 'r'

;--- jumptable.ll
define i16 @f(i16 %x) nounwind {
entry:
  switch i16 %x, label %def [
    i16 0, label %a
    i16 1, label %b
    i16 2, label %c
    i16 3, label %d
    i16 4, label %e
    i16 5, label %g
    i16 6, label %h
    i16 7, label %i
  ]
a:
  ret i16 1
b:
  ret i16 2
c:
  ret i16 3
d:
  ret i16 4
e:
  ret i16 5
g:
  ret i16 6
h:
  ret i16 7
i:
  ret i16 8
def:
  ret i16 0
}

;--- indirectbr.ll
define i16 @f(i16 %x, ptr %t) nounwind {
  indirectbr ptr %t, [label %a, label %b]
a:
  ret i16 1
b:
  ret i16 2
}

;--- atomicload.ll
define i16 @f(ptr %p) nounwind {
  %v = load atomic i16, ptr %p acquire, align 2
  ret i16 %v
}

;--- atomicstore.ll
define void @f(ptr %p, i16 %v) nounwind {
  store atomic i16 %v, ptr %p release, align 2
  ret void
}

; Ветвление по fcmp — сделано на E3.4 (libcalls.ll: fcmpbr32/fcmpbr64);
; бит переполнения llvm.uadd.with.overflow i32 как ЗНАЧЕНИЕ — на E3.5
; (i32.ll: cmp_val_uaddov).

;--- smulo.ll
declare { i16, i1 } @llvm.smul.with.overflow.i16(i16, i16)
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

;--- umulo32.ll
declare { i32, i1 } @llvm.umul.with.overflow.i32(i32, i32)
define i32 @f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.umul.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 0
  ret i32 %v
}

;--- asmreg.ll
define i16 @f(i16 %x) nounwind {
  %r = call i16 asm "add #1, $0", "=r,0"(i16 %x) nounwind
  ret i16 %r
}
