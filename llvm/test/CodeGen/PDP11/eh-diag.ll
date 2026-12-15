; ЭТАП E2.7 (PDP11-STATE.md §4): ОБРАБОТКА ИСКЛЮЧЕНИЙ — ВНЕ ОБЪЁМА
; (PDP11.md §14.2: исключения C++ не поддерживаются; DwarfCFI в MCAsmInfo —
; только формат .cfi_-директив, STATE §5 п.46).
;
; Цель не объявляет EH-регистры, и общий SelectionDAGBuilder для landingpad
; строил бы копию из «регистра 0»: неопределённый vreg и мусорный код (в
; Release без верификатора — молча; с -verify-machineinstrs — ошибка
; верификатора «Reading virtual register without a def»). Функции с
; EH-инструкциями (invoke/landingpad/funclet'ы) получают честный отказ до
; построения DAG — PDP11DAGToDAGISel::runOnMachineFunction. Функция с
; «личностью», но без EH-инструкций, компилируется как обычная.
;
; RUN: split-file %s %t
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -o - %t/invoke.ll 2>&1 | FileCheck %s --check-prefix=DIAG
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %t/invoke.ll 2>&1 | FileCheck %s --check-prefix=DIAG
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -o - %t/invoke.ll 2>&1 | FileCheck %s --check-prefix=DIAG
; RUN: not --crash llc -mtriple=pdp11-unknown-none-elf -O2 -enable-new-pm -o - %t/invoke.ll 2>&1 | FileCheck %s --check-prefix=DIAG
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %t/personality.ll | FileCheck %s --check-prefix=OK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %t/personality.ll | FileCheck %s --check-prefix=OK

; DIAG: LLVM ERROR: PDP11: обработка исключений (invoke/landingpad/resume) вне объёма

; OK-LABEL: personality_only:
; OK:      add #1, R0
; OK-NEXT: mov R0, @#g
; OK-NEXT: rts PC

; Результат landingpad используется (запись в @g) — общие проходы не могут
; выкинуть его до ISel: отказ при любом уровне оптимизации.
;--- invoke.ll
declare void @may_throw()
declare i32 @__gxx_personality_v0(...)
@g = global ptr null

define void @f() nounwind personality ptr @__gxx_personality_v0 {
entry:
  invoke void @may_throw() to label %cont unwind label %lpad

cont:
  ret void

lpad:
  %l = landingpad { ptr, i32 } catch ptr null
  %exn = extractvalue { ptr, i32 } %l, 0
  store ptr %exn, ptr @g
  br label %cont
}

;--- personality.ll
declare i32 @__gxx_personality_v0(...)
@g = global i16 0

define i16 @personality_only(i16 %x) nounwind personality ptr @__gxx_personality_v0 {
  %r = add i16 %x, 1
  store i16 %r, ptr @g
  ret i16 %r
}
