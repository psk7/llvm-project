; Шаг E2.3 (PDP11-STATE.md §4): первый функциональный критерий CodeGen —
; тело функции. «ret void» должен селектироваться в «rts PC» (возврат:
; адрес возврата снимается со стека PC). Проверяются ОБА пайплайна llc:
; legacy (TargetPassConfig, путь по умолчанию) и новый (-enable-new-pm,
; PDP11CodeGenPassBuilder). MachineVerifier включён в каждый RUN
; (решение E2.3: со селекцией — в каждом CodeGen-тесте).
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s

define void @f() {
  ret void
}

; Метка функции и единственная инструкция тела.
; CHECK: f:
; CHECK: rts PC
