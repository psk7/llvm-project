//===-- PDP11FrameLowering.cpp - кадр стека PDP-11 ------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация оболочки кадра PDP-11 (этап E2.2; см. комментарий в
// PDP11FrameLowering.h). Полный пролог/эпилог §7.3 — этап E2.6.
//
//===----------------------------------------------------------------------===//

#include "PDP11FrameLowering.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Target/TargetMachine.h"
#include "llvm/Target/TargetOptions.h"

using namespace llvm;

PDP11FrameLowering::PDP11FrameLowering(const PDP11Subtarget &STI)
    // §7.3: стек растёт вниз; слот — слово (2 байта, выравнивание 2).
    // LocalAreaOffset = -2 — адрес возврата, положенный JSR PC,f: смещения
    // объектов кадра PEI отсчитывает с учётом этого слова (схема MSP430,
    // MSP430FrameLowering.cpp:27), а eliminateFrameIndex возвращает его
    // обратно слагаемым +2 (§7.3, раскладка кадра).
    : TargetFrameLowering(TargetFrameLowering::StackGrowsDown, Align(2), -2,
                          Align(2)) {
  // Потребность в STI (TII/TRI для прологов) появится на E2.6.
  (void)STI;
}

bool PDP11FrameLowering::hasFPImpl(const MachineFunction &MF) const {
  // §7.3: без динамических объектов кадр адресуется от SP (X(SP));
  // R5=FP — только для VLA/alloca или при запрете устранения FP
  // (frame-pointer), либо если берётся адрес кадра. Канон MSP430.
  return MF.getTarget().Options.DisableFramePointerElim(MF) ||
         MF.getFrameInfo().hasVarSizedObjects() ||
         MF.getFrameInfo().isFrameAddressTaken();
}

bool PDP11FrameLowering::hasReservedCallFrame(const MachineFunction &MF) const {
  // Фаза 1 (§7.3): область исходящих аргументов резервируется в прологе,
  // аргументы пишутся MOV x,N(SP) с фиксированными смещениями; при VLA
  // (смещения от SP неизвестны на компиляции) — Фаза 2/E2.6.
  return !MF.getFrameInfo().hasVarSizedObjects();
}

void PDP11FrameLowering::emitPrologue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  assert(&MF.front() == &MBB && "Shrink-wrapping не поддерживается (E2.6)");

  // Каркас E2.2: поддержан только ПУСТОЙ кадр — нет сохраняемых
  // регистров, стек пуст, FP нет. Его пролог физически пуст, что
  // достаточно для критерия E2.3 (ret без локалов). Всё остальное
  // (сохранение CSR через MOV Rn,-(SP), SUB #n,SP, CFI §7.3) — этап E2.6.
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  if (!hasFP(MF) && MFI.getCalleeSavedInfo().empty() && MFI.getStackSize() == 0)
    return;

  report_fatal_error("PDP11: пролог непустого кадра (PDP11.md §7.3) "
                     "появится на этапе E2.6 (план PDP11-STATE.md §4)");
}

void PDP11FrameLowering::emitEpilogue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  // Каркас E2.2: пустому кадру эпилог не нужен (возврат — RTS PC,
  // селектируется уже на E2.3). Эпилог §7.3 (восстановление CSR,
  // ADD #n,SP, восстановление FP) — этап E2.6.
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  if (!hasFP(MF) && MFI.getCalleeSavedInfo().empty() && MFI.getStackSize() == 0)
    return;

  report_fatal_error("PDP11: эпилог непустого кадра (PDP11.md §7.3) "
                     "появится на этапе E2.6 (план PDP11-STATE.md §4)");
}
