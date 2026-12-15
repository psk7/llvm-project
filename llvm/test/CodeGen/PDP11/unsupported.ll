; ЭТАП E2.7 (PDP11-STATE.md §4): ИЗВЕСТНО НЕСДЕЛАННОЕ НА E2 — честные отказы.
;
; Всё, что выходит за рамки E2 (i16, вызовы, кадр, load/store, ветвления;
; §2 ТЗ), обязано заканчиваться диагностикой, а НЕ молчаливым неверным
; кодом. Здесь — операции, у которых пока нет селекции: общий код LLVM
; останавливается с «LLVM ERROR: Cannot select: …» (для i32/i64 вместо
; этого — целевые диагностики, i32-diag.ll; для EH — eh-diag.ll).
;
; Исполняемый перечень для следующих этапов — реализуя пункт, этап убирает
; его строку отсюда и добавляет позитивный тест:
;   * E3 — типы i1/i8/i32/i64, сдвиги, умножение/деление, многословные
;     сравнения (ТЗ §2): and (BIC-BIC, §9), xor (XOR-EIS, §9), mul/div/rem,
;     shl/srl/sra (§8), trunc/zext/sext между i1/i8 и i16, байтовые
;     load/store (§7.5), gep с переменным индексом (сдвиг на 1);
;   * E3+ — таблица переходов (br_jt: нужны продюсеры JumpTable/
;     ConstantPool), indirectbr (brind);
;   * E4 — атомики (AtomicLoad/AtomicStore, §7.4);
;   * E6 — inline asm с регистровыми ограничениями (общая диагностика
;     AsmPrinter — не падение); inline asm без операндов работает
;     (naked.ll).
;
; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/and.ll 2>&1 | FileCheck %s --check-prefix=AND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/and.ll 2>&1 | FileCheck %s --check-prefix=AND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/xor.ll 2>&1 | FileCheck %s --check-prefix=XOR
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/mul.ll 2>&1 | FileCheck %s --check-prefix=MUL
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/div.ll 2>&1 | FileCheck %s --check-prefix=DIV
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/shl.ll 2>&1 | FileCheck %s --check-prefix=SHL
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/gepvar.ll 2>&1 | FileCheck %s --check-prefix=SHL
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/bswap.ll 2>&1 | FileCheck %s --check-prefix=BSWAP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/ctpop.ll 2>&1 | FileCheck %s --check-prefix=CTPOP
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/sext.ll 2>&1 | FileCheck %s --check-prefix=SEXT
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/zext.ll 2>&1 | FileCheck %s --check-prefix=AND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/i8load.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/i8store.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/memcpy1.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/jumptable.ll 2>&1 | FileCheck %s --check-prefix=JT
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/indirectbr.ll 2>&1 | FileCheck %s --check-prefix=BRIND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicload.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicstore.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/float.ll 2>&1 | FileCheck %s --check-prefix=FLOAT
; RUN: not llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/asmreg.ll 2>&1 | FileCheck %s --check-prefix=ASMREG

; AND: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = and}}
; XOR: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = xor}}
; MUL: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = mul}}
; DIV: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = sra}}
; SHL: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = shl}}
; BSWAP: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = bswap}}
; CTPOP: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = ctpop}}
; SEXT: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = sign_extend_inreg}}
; BYTE: LLVM ERROR: Cannot select: {{t[0-9]+: .*(load|store).*\(s8\)}}
; JT: LLVM ERROR: Cannot select: {{t[0-9]+: ch = br_jt}}
; BRIND: LLVM ERROR: Cannot select: {{t[0-9]+: ch = brind}}
; ATOMIC: LLVM ERROR: Cannot select: {{t[0-9]+: .*Atomic(Load|Store)}}
; FLOAT: LLVM ERROR: unsupported library call operation
; (вещественная арифметика: общий код опускает её в soft-float libcall, а
; реализация для цели ещё не описана — имена вместе с FIS, этапы E3/E6,
; PDP11.md §11; это диагностическое сообщение makeLibCall, не падение)
; ASMREG: could not allocate output register for constraint 'r'

;--- and.ll
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = and i16 %a, %b
  ret i16 %r
}

;--- xor.ll
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = xor i16 %a, %b
  ret i16 %r
}

;--- mul.ll
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = mul i16 %a, %b
  ret i16 %r
}

;--- div.ll
define i16 @f(i16 %a) nounwind {
  %r = sdiv i16 %a, 2
  ret i16 %r
}

;--- shl.ll
define i16 @f(i16 %a) nounwind {
  %r = shl i16 %a, 2
  ret i16 %r
}

; gep с переменным индексом: масштаб элемента 2 — это shl.
;--- gepvar.ll
@g = global [16 x i16] zeroinitializer
define i16 @f(i16 %i) nounwind {
  %p = getelementptr inbounds [16 x i16], ptr @g, i16 0, i16 %i
  %v = load i16, ptr %p
  ret i16 %v
}

;--- bswap.ll
declare i16 @llvm.bswap.i16(i16)
define i16 @f(i16 %a) nounwind {
  %r = call i16 @llvm.bswap.i16(i16 %a)
  ret i16 %r
}

;--- ctpop.ll
declare i16 @llvm.ctpop.i16(i16)
define i16 @f(i16 %a) nounwind {
  %r = call i16 @llvm.ctpop.i16(i16 %a)
  ret i16 %r
}

;--- sext.ll
define i16 @f(i16 %x) nounwind {
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i16
  ret i16 %s
}

;--- zext.ll
define i16 @f(i16 %x) nounwind {
  %t = trunc i16 %x to i8
  %z = zext i8 %t to i16
  ret i16 %z
}

;--- i8load.ll
%s = type { i16, i16, [4 x i8] }
@g = global %s zeroinitializer
define i16 @f() nounwind {
  %p = getelementptr inbounds %s, ptr @g, i16 0, i32 2, i16 0
  %v = load i8, ptr %p
  %z = zext i8 %v to i16
  ret i16 %z
}

;--- i8store.ll
define void @f(ptr %p) nounwind {
  store i8 7, ptr %p
  ret void
}

; memcpy с выравниванием 1: общий код разворачивает его в байтовые
; пары load/store (восьмеричный вывод тут ни при чём — байтовых команд нет).
;--- memcpy1.ll
define void @f(ptr %d, ptr %s) nounwind {
  call void @llvm.memcpy.p0.p0.i16(ptr %d, ptr %s, i16 8, i1 false)
  ret void
}
declare void @llvm.memcpy.p0.p0.i16(ptr, ptr, i16, i1)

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

;--- float.ll
define float @f(float %a, float %b) nounwind {
  %r = fadd float %a, %b
  ret float %r
}

;--- asmreg.ll
define i16 @f(i16 %x) nounwind {
  %r = call i16 asm "add #1, $0", "=r,0"(i16 %x) nounwind
  ret i16 %r
}
