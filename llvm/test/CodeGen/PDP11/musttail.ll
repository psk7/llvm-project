; ЭТАП E2.6: musttail нельзя выполнить как хвостовой вызов (хвостовые
; вызовы — этап E5, §7.8) — честный report_fatal_error вместо молчаливой
; компиляции обычным вызовом (общий код LLVM 23 невыполненный musttail сам
; не диагностирует — проверка в PDP11TargetLowering::LowerCall).
;
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -o - %s 2>&1 | FileCheck %s

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

declare i16 @callee(i16, i16)

; CHECK: LLVM ERROR: PDP11: musttail-вызов не может быть выполнен как хвостовой
define i16 @mt(i16 %a, i16 %b) {
  %r = musttail call i16 @callee(i16 %a, i16 %b)
  ret i16 %r
}
