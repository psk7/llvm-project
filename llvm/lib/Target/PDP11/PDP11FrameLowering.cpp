//===-- PDP11FrameLowering.cpp - кадр стека PDP-11 ------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Кадр стека PDP-11 (§7.3). E2.2 — оболочка (пустой кадр); E2.4 —
// МИНИМАЛЬНОЕ выделение кадра: «SUB #StackSize,SP» в прологе и
// «ADD #StackSize,SP» в эпилоге. БЕЗ него X(SP)-смещения
// (eliminateFrameIndex: ObjectOffset+2+StackSize) указали бы в кадр
// ВЫЗЫВАЮЩЕГО — критерий E2.4 «локальные i16» недостижим.
// CSR пока сохраняет ДЕФОЛТНЫЙ механизм PEI (слоты кадра +
// MOV_mr/MOV_rm — spillCalleeSavedRegister); полный пролог/эпилог
// §7.3 (PUSH-форма «MOV Rn,-(SP)», TST -(SP) для n=2, CFI
// .cfi_def_cfa/.cfi_offset, FP=R5 для VLA/alloca) — этап E2.6.
//
//===----------------------------------------------------------------------===//

#include "PDP11FrameLowering.h"
#include "PDP11InstrInfo.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Target/TargetMachine.h"
#include "llvm/Target/TargetOptions.h"

using namespace llvm;

// Опкоды пролога (PDP11::SUBSP_i/ADDSP_i): секция INSTRINFO_ENUM не
// входит в HEADER/CTOR_DTOR (MSVC-урок §5 п.48 STATE).
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

PDP11FrameLowering::PDP11FrameLowering(const PDP11Subtarget &STI)
    // §7.3: стек растёт вниз; слот — слово (2 байта, выравнивание 2).
    // LocalAreaOffset = -2 — адрес возврата, положенный JSR PC,f:
    // смещения объектов кадра PEI отсчитывает с учётом этого слова
    // (схема MSP430, MSP430FrameLowering.cpp:27), а
    // eliminateFrameIndex возвращает его обратно слагаемым +2 (§7.3,
    // раскладка кадра).
    : TargetFrameLowering(TargetFrameLowering::StackGrowsDown, Align(2), -2,
                          Align(2)) {
  // TII/TRI берём из MachineFunction (getSubtarget) — член не нужен.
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
  // Фаза 1 (§7.3): область исходящих аргументов резервируется в
  // прологе, аргументы пишутся MOV x,N(SP) с фиксированными
  // смещениями; при VLA (смещения от SP неизвестны на компиляции) —
  // Фаза 2/E2.6.
  return !MF.getFrameInfo().hasVarSizedObjects();
}

void PDP11FrameLowering::emitPrologue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  assert(&MF.front() == &MBB && "Shrink-wrapping не поддерживается (E2.6)");

  // FP-кадр (VLA/alloca/frame-pointer=ALL/isFrameAddressTaken):
  // раскладка §7.3 «R5 = FP» — этап E2.6.
  if (hasFP(MF))
    report_fatal_error("PDP11: пролог с FP (VLA/alloca/явный "
                       "frame-pointer, §7.3) — этап E2.6; см. "
                       "PDP11-STATE.md §4");

  const MachineFrameInfo &MFI = MF.getFrameInfo();
  uint64_t StackSize = MFI.getStackSize();

  // Пустой кадр (нет локалов/спилов/исходящих) — пролог физически
  // пуст (достаточно для ret без локалов, E2.2/E2.3).
  if (StackSize == 0)
    return;

  // Выделение кадра одной командой (E2.4): «SUB #n,SP». Вставка в
  // НАЧАЛО блока — ДО CSR-сохранений (дефолтный механизм PEI кладёт
  // их X(SP)-слотам, а X(SP)-смещения верны только при опущенном SP;
  // PEI вставляет сохранения раньше emitPrologue, поэтому SUB обязан
  // встать ПЕРЕД ними — MSP430-канон вставки от MBB.begin()).
  if (StackSize > 0xFFFFu)
    report_fatal_error("PDP11: кадр > 64К не влезает в «SUB #imm,SP» "
                       "(§7.3; диагностика как у MSP430 "
                       "eliminateFrameIndex); см. PDP11-STATE.md §4");

  const PDP11InstrInfo &TII = *MF.getSubtarget<PDP11Subtarget>().getInstrInfo();
  MachineBasicBlock::iterator MBBI = MBB.begin();
  DebugLoc DL = MBBI != MBB.end() ? MBBI->getDebugLoc() : DebugLoc();

  BuildMI(MBB, MBBI, DL, TII.get(PDP11::SUBSP_i))
      .addImm(StackSize)
      .setMIFlag(MachineInstr::FrameSetup);
}

void PDP11FrameLowering::emitEpilogue(MachineFunction &MF,
                                      MachineBasicBlock &MBB) const {
  if (hasFP(MF))
    report_fatal_error("PDP11: эпилог с FP — этап E2.6 (§7.3); см. "
                       "PDP11-STATE.md §4");

  const MachineFrameInfo &MFI = MF.getFrameInfo();
  uint64_t StackSize = MFI.getStackSize();
  if (StackSize == 0)
    return; // пустому кадру эпилог не нужен (возврат — RTS PC)

  // Освобождение кадра «ADD #n,SP» — ДО восстановлений CSR (те читают
  // X(SP)-слоты низкого кадра). Вставка: откатываемся от терминатора
  // назад через FrameDestroy-восстановления (дефолтный механизм PEI)
  // и встаём ПЕРЕД первым из них.
  const PDP11InstrInfo &TII = *MF.getSubtarget<PDP11Subtarget>().getInstrInfo();
  MachineBasicBlock::iterator MBBI = MBB.getFirstTerminator();
  while (MBBI != MBB.begin()) {
    MachineBasicBlock::iterator PI = std::prev(MBBI);
    if (!PI->getFlag(MachineInstr::FrameDestroy) && !PI->isTerminator())
      break;
    MBBI = PI;
  }

  BuildMI(MBB, MBBI, DebugLoc(), TII.get(PDP11::ADDSP_i))
      .addImm(StackSize)
      .setMIFlag(MachineInstr::FrameDestroy);
}
