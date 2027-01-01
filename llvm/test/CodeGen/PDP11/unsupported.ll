; ЧЕСТНЫЕ ОТКАЗЫ ПОСЛЕ ЗАКРЫТИЯ СТАДИИ E3 (шаг E3.14 — финализация; ТЗ §2,
; §17; владельцы — PDP11-STATE-EN.md §4.5). Всё, что выходит за рамки
; сделанного (E2: i16, вызовы, кадр, load/store, ветвления; E3: типы i1/i8/
; i32/i64, логика, ADD/SUB, сравнения и select, умножение и деление, сдвиги
; и вращения, косвенные переходы и таблица переходов, libcall'ы), обязано
; заканчиваться диагностикой, а НЕ молчаливым неверным кодом или падением.
;
; Исполняемый перечень для следующих этапов — реализуя пункт, этап убирает
; его строку отсюда и добавляет позитивный тест:
;   * E4 — атомики (AtomicLoad/AtomicStore, RMW; §7.4);
;   * E6 — inline asm с регистровыми ограничениями (общая диагностика
;     AsmPrinter — не падение); inline asm без операндов работает (naked.ll);
;   * аппаратура: llvm.{s,u}mul.with.overflow.i16 без +mul — нет полного
;     произведения 16x16 (при +mul сделано на E3.8: mul-overflow.ll; i32/i64
;     — на любом CPU через libcall __muldi3: mul-overflow-wide.ll, E3.14;
;     вариант «полное произведение i16 libcall'ом __mulsi3» — кандидат E4);
;   * вне рамок ТЗ: llvm.{s,u}mul.fix[.sat] i16/i32 — умножение с
;     фиксированной запятой (масштаб 0 без насыщения — это mul; i64 —
;     generic через __muldi3). До E3.14 здесь падал сам generic («Do not
;     know how to expand this operator's operand!» / assert легализатора);
;   * деление i128 (sdiv/udiv/srem/urem): имена __divti3 и др. исключены из
;     таблицы libcall'ов на E3.1 (в runtime их нет); остальное для i128
;     компилирует generic-раскладка (i128.ll, E3.14).
;
; Для EH — eh-diag.ll; кадр > 64K, musttail, va_start, вызовы не ccc/fastcc,
; libcall без описанной реализации — свои честные отказы (свои тесты).

; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicload.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/atomicstore.ll 2>&1 | FileCheck %s --check-prefix=ATOMIC
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/mulo16s.ll 2>&1 | FileCheck %s --check-prefix=MULO16
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/mulo16u.ll 2>&1 | FileCheck %s --check-prefix=MULO16
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/smulfix16.ll 2>&1 | FileCheck %s --check-prefix=MULFIX16
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/umulfix32.ll 2>&1 | FileCheck %s --check-prefix=MULFIX32
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/div128.ll 2>&1 | FileCheck %s --check-prefix=I128DIV
; RUN: not llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/asmreg.ll 2>&1 | FileCheck %s --check-prefix=ASMREG

; ATOMIC: LLVM ERROR: Cannot select: {{t[0-9]+: .*(AtomicLoad|AtomicStore)}}
; MULO16: LLVM ERROR: PDP11: llvm.{{[su]}}mul.with.overflow.i16 требует команду MUL ({{.*-mcpu=vm1g.*}})
; MULFIX16: LLVM ERROR: PDP11: llvm.smul.fix {{.*не описано в ТЗ}}
; MULFIX32: LLVM ERROR: PDP11: llvm.umul.fix {{.*не описано в ТЗ}}
; I128DIV: LLVM ERROR: unsupported library call operation
; ASMREG: could not allocate output register for constraint 'r'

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

;--- mulo16s.ll
; Без +mul полного произведения 16x16 нет (i32/i64 при этом компилируются —
; их произведение удвоенной ширины считает libcall __muldi3).
declare { i16, i1 } @llvm.smul.with.overflow.i16(i16, i16)
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.smul.with.overflow.i16(i16 %a, i16 %b)
  %v = extractvalue { i16, i1 } %r, 0
  ret i16 %v
}

;--- mulo16u.ll
declare { i16, i1 } @llvm.umul.with.overflow.i16(i16, i16)
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = call { i16, i1 } @llvm.umul.with.overflow.i16(i16 %a, i16 %b)
  %f = extractvalue { i16, i1 } %r, 1
  %z = zext i1 %f to i16
  ret i16 %z
}

;--- smulfix16.ll
; Масштаб 1: generic не умеет расширять i32-операнд масштаба на 16-битной
; цели (до E3.14 — «Do not know how to expand this operator's operand!»).
declare i16 @llvm.smul.fix.i16(i16, i16, i32)
define i16 @f(i16 %a, i16 %b) nounwind {
  %r = call i16 @llvm.smul.fix.i16(i16 %a, i16 %b, i32 1)
  ret i16 %r
}

;--- umulfix32.ll
; Масштаб 1: generic-раскладка i32 с ненулевым масштабом падает assert'ом
; легализатора (до E3.14).
declare i32 @llvm.umul.fix.i32(i32, i32, i32)
define i32 @f(i32 %a, i32 %b) nounwind {
  %r = call i32 @llvm.umul.fix.i32(i32 %a, i32 %b, i32 1)
  ret i32 %r
}

;--- div128.ll
; Деление i128: имена __divti3 и др. исключены из таблицы libcall'ов (E3.1).
define i128 @f(i128 %a, i128 %b) nounwind {
  %r = sdiv i128 %a, %b
  ret i128 %r
}

;--- asmreg.ll
define i16 @f(i16 %x) nounwind {
  %r = call i16 asm "add #1, $0", "=r,0"(i16 %x) nounwind
  ret i16 %r
}
