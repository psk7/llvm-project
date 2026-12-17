; ЭТАПЫ E2.7/E3.1/E3.2/E3.3 (PDP11-STATE.md §4): ИЗВЕСТНО НЕСДЕЛАННОЕ —
; честные отказы.
;
; Всё, что выходит за рамки сделанного (E2: i16, вызовы, кадр, load/store,
; ветвления — §2 ТЗ; E3.1: mul/div/rem, сдвиги, подсчёт битов и soft-float —
; libcall'ы, libcalls.ll; E3.2: and/xor/not/bswap — and-or-xor.ll; E3.3:
; ADD/SUB i32/i64 — i32.ll, i64.ll), обязано заканчиваться диагностикой, а НЕ
; молчаливым неверным кодом. Здесь — операции, у которых пока нет селекции:
; общий код LLVM останавливается с «LLVM ERROR: Cannot select: …» (для
; сравнений i32/i64 — целевая диагностика, i32-diag.ll; для EH — eh-diag.ll).
; «LLVM ERROR: Cannot select: …» (для i32/i64 ADD/SUB и сравнений — целевые
; диагностики, i32-diag.ll; для EH — eh-diag.ll).
;
; Исполняемый перечень для следующих этапов — реализуя пункт, этап убирает
; его строку отсюда и добавляет позитивный тест:
;   * E3 — типы i1/i8/i32/i64 (ТЗ §2): sext i8 → i16 (sign_extend_inreg),
;     байтовые load/store — zextload/truncstore i8 (§7.5);
;     ветвление по fcmp — это сравнение int-результата libcall'а сравнения,
;     т.е. сравнение i32/i64 (E3.4/E3.5); llvm.{s,u}mul.with.overflow —
;     полное произведение и цепочки переноса (E3.8, E3.14);
;     llvm.{s,u}add/sub.with.overflow i32/i64 — значение компилируется
;     (E3.3), бит переполнения — сравнение i32/i64 (E3.4/E3.5);
;   * E3+ — таблица переходов (br_jt: нужны продюсеры JumpTable/
;     ConstantPool), indirectbr (brind);
;   * E4 — атомики (AtomicLoad/AtomicStore, §7.4);
;   * E6 — inline asm с регистровыми ограничениями (общая диагностика
;     AsmPrinter — не падение); inline asm без операндов работает
;     (naked.ll).
;
; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/sext.ll 2>&1 | FileCheck %s --check-prefix=SEXT
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/i8load.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/i8store.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/memcpy1.ll 2>&1 | FileCheck %s --check-prefix=BYTE
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/jumptable.ll 2>&1 | FileCheck %s --check-prefix=JT
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/indirectbr.ll 2>&1 | FileCheck %s --check-prefix=BRIND
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicload.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicstore.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/fcmpbr.ll 2>&1 | FileCheck %s --check-prefix=FCMPBR
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/fcmpbr.ll 2>&1 | FileCheck %s --check-prefix=FCMPBR
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/uaddov.ll 2>&1 | FileCheck %s --check-prefix=FCMPBR
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/uaddov.ll 2>&1 | FileCheck %s --check-prefix=FCMPBR
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/smulo.ll 2>&1 | FileCheck %s --check-prefix=SMULO
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/smulo.ll 2>&1 | FileCheck %s --check-prefix=SMULO
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/umulo32.ll 2>&1 | FileCheck %s --check-prefix=UMULO32
; RUN: not llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/asmreg.ll 2>&1 | FileCheck %s --check-prefix=ASMREG
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/sel32arg.ll 2>&1 | FileCheck %s --check-prefix=SEL32ARG
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/sel32arg.ll 2>&1 | FileCheck %s --check-prefix=SEL32ARG

; SEXT: LLVM ERROR: Cannot select: {{t[0-9]+: i16 = sign_extend_inreg}}
; BYTE: LLVM ERROR: Cannot select: {{t[0-9]+: .*(load|store).*\(s8\)}}
; JT: LLVM ERROR: Cannot select: {{t[0-9]+: ch = br_jt}}
; BRIND: LLVM ERROR: Cannot select: {{t[0-9]+: ch = brind}}
; ATOMIC: LLVM ERROR: Cannot select: {{t[0-9]+: .*(AtomicLoad|AtomicStore)}}
; FCMPBR: LLVM ERROR: PDP11: {{сравнения i32/i64}} {{.*}}E3
; SMULO: LLVM ERROR: PDP11: llvm.smul.with.overflow.i16 {{.*}}E3.8/E3.14
; UMULO32: LLVM ERROR: PDP11: llvm.umul.with.overflow.i32 {{.*}}E3.8/E3.14
; ASMREG: could not allocate output register for constraint 'r'
; SEL32ARG: {{ADDframe .*}}, 2, implicit-def
; SEL32ARG: LLVM ERROR: PDP11: MachineInstr {{.*}}CodeGenToMC

;--- sext.ll
define i16 @f(i16 %x) nounwind {
  %t = trunc i16 %x to i8
  %s = sext i8 %t to i16
  ret i16 %s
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

; Ветвление по fcmp: libcall сравнения (__ltsf2) возвращает int расширенного
; (softened) типа, и условие ветви — сравнение i32/i64 (E3.4/E3.5). Значение
; fcmp (select) и float-арифметика — libcalls.ll.
;--- fcmpbr.ll
define i16 @f(float %a, float %b) nounwind {
  %c = fcmp olt float %a, %b
  br i1 %c, label %t, label %e
t:
  ret i16 1
e:
  ret i16 0
}

; Бит переполнения llvm.uadd.with.overflow i32: само значение компилируется
; (E3.3), флаг переполнения — unsigned-сравнение i32/i64 (E3.4/E3.5).
;--- uaddov.ll
declare { i32, i1 } @llvm.uadd.with.overflow.i32(i32, i32)
define i16 @f(i32 %a, i32 %b) nounwind {
  %r = call { i32, i1 } @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %v = extractvalue { i32, i1 } %r, 1
  %z = zext i1 %v to i16
  ret i16 %z
}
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

; ДЕФЕКТ (найден при фиксе E2.5, PDP11-STATE-EN.md sec. 3.11; отдельный шаг):
; select i32/i64, оба операнда которого пришли в стеке, на -O1/-O2/-O3.
; DAGCombiner проталкивает select через две загрузки («load(select a, b)»):
; адреса — FrameIndex и «add nuw FrameIndex, 2». Паттерн ADDframe
; «(add frameindex:$fi, imm)» берёт узел FrameIndex напрямую операндом MI, а
; selectFrameIndexValue затем превращает тот же узел в значение (ADDframe
; fi, 0) — получается «ADDframe %vreg, 2» без FrameIndex-операнда:
; eliminateFrameIndex его не раскрывает, AsmPrinter даёт честный отказ (не
; неверный код). -O0 не затронуто. Воспроизводители: e25fix-sel32.ll,
; e25fix-sel64a.ll (R:\etc\temp\opencode).
;--- sel32arg.ll
define i32 @f(i16 %a, i32 %b, i32 %c) nounwind {
  %k = icmp eq i16 %a, 0
  %r = select i1 %k, i32 %b, i32 %c
  ret i32 %r
}
