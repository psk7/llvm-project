//===-- PDP11RegisterInfo.cpp - регистры PDP-11 (CodeGen) ------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetRegisterInfo для PDP-11 (этап E2.2, PDP11.md §5.2/§7.2).
//
// Этот файл — ЕДИНСТВЕННЫЙ TU с секцией GET_REGINFO_TARGET_DESC
// (канон MSP430RegisterInfo.cpp): здесь определяются методы и vtable
// сгенерированного PDP11GenRegisterInfo и таблицы CSR_*_SaveList /
// CSR_*_RegMask. Секция содержит static_cast<const PDP11FrameLowering*>
// («devirtualized» хелпер LLVM 23) — поэтому включается только после
// PDP11FrameLowering.h (полный тип).
//
//===----------------------------------------------------------------------===//

#include "PDP11FrameLowering.h"
#include "PDP11RegisterInfo.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Type.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-reg-info"

// Коды PDP11::R0..R7 для конструктора базового класса.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Определение PDP11GenRegisterInfo (ctor, маски, devirt-хелперы) и
// таблицы CalleeSavedRegs (§7.2). См. комментарий к файлу.
#define GET_REGINFO_TARGET_DESC
#include "PDP11GenRegisterInfo.inc"

// RA-регистр для TargetRegisterInfo — PC (R7): JSR PC,f кладёт адрес
// возврата в стек (аналог MSP430, где CALL пишет PC).
PDP11RegisterInfo::PDP11RegisterInfo() : PDP11GenRegisterInfo(PDP11::R7) {}

const MCPhysReg *
PDP11RegisterInfo::getCalleeSavedRegs(const MachineFunction *MF) const {
  // §7.2: набор callee-saved зависит от типа РЕЗУЛЬТАТА функции —
  // регистры, занятые возвращаемым значением (RetCC: R0, затем R1..R3),
  // caller вправе портить, и callee их не сохраняет. Выбор — по размеру
  // результата: void/скаляры <=2 байт (i1/i8 продвигаются к i16) — Ret16;
  // 4 байта (i32) — Ret32; 8 байт (i64, агрегаты 5..8) — Ret64.
  // f32/f64 (soft-float, §11) попадают по размеру: 4/8 байт — их
  // возвращаемые слова также идут от младшего к R0.
  // TODO(E5): CallingConv::PDP11_INTR -> CSR_PDP11_Intr_SaveList
  // (соглашение вводится на этапе E5, сейчас константы нет).
  const Function &F = MF->getFunction();
  Type *RT = F.getReturnType();
  if (RT->isVoidTy())
    return CSR_PDP11_Ret16_SaveList;

  uint64_t Size = MF->getDataLayout().getTypeStoreSize(RT);
  if (Size <= 2)
    return CSR_PDP11_Ret16_SaveList;
  if (Size <= 4)
    return CSR_PDP11_Ret32_SaveList;
  // 5..8 байт (i64/агрегаты) — Ret64. Большие возвраты идут через sret
  // (тип результата функции тогда void — Ret16); raw-IR с возвратом
  // агрегата >8 байт до E3 не селектируется вовсе — консервативно Ret64.
  return CSR_PDP11_Ret64_SaveList;
}

BitVector PDP11RegisterInfo::getReservedRegs(const MachineFunction &MF) const {
  BitVector Reserved(getNumRegs());

  // §5.2: SP (R6), PC (R7) и PSW не аллоцируются никогда.
  Reserved.set(PDP11::R6); // SP
  Reserved.set(PDP11::R7); // PC
  Reserved.set(PDP11::PSW);

  // §7.3: R5 — FP при динамических объектах кадра/запрете устранения FP.
  // Вместе с ним резервируется пара R4_R5 (E2.2): чёт-нечёт пары делят
  // регистровые юниты, и аллокатор GR32Pair мог бы выбрать R4_R5,
  // испортив FP через «старшую половину».
  if (getFrameLowering(MF)->hasFP(MF)) {
    Reserved.set(PDP11::R5);
    Reserved.set(PDP11::R4_R5);
  }

  return Reserved;
}

bool PDP11RegisterInfo::eliminateFrameIndex(MachineBasicBlock::iterator MI,
                                           int SPAdj, unsigned FIOperandNum,
                                           RegScavenger *RS) const {
  // §7.3: кадр адресуется от SP (по умолчанию FP нет). Адрес возврата —
  // в 0(SP при входе) (JSR PC,f кладёт PC) — отсюда +2; при FP смещения
  // отсчитываются от R5, указывающего на слот сохранённого R5 (+2 за
  // слот,StackSize не добавляется — схема MSP430FrameLowering).
  // SPAdj — смещение SP от пролога (ADJCALLSTACKDOWN/UP, Фаза 1/E2.6);
  // при reserved call frame (§7.3) он нулевой везде.
  MachineInstr &MIR = *MI;
  MachineBasicBlock &MBB = *MIR.getParent();
  MachineFunction &MF = *MBB.getParent();
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const PDP11FrameLowering *TFI = getFrameLowering(MF);
  int FrameIndex = MIR.getOperand(FIOperandNum).getIndex();

  bool HasFP = TFI->hasFP(MF);
  Register BasePtr = HasFP ? PDP11::R5 : PDP11::R6; // R5=FP, R6=SP

  int64_t Offset = MFI.getObjectOffset(FrameIndex);
  Offset += 2; // адрес возврата в 0(SP при входе)
  if (HasFP)
    Offset += 2; // пропустить слот сохранённого R5 (FP указывает на него)
  else
    Offset += MFI.getStackSize();
  Offset += SPAdj;
  Offset += MIR.getOperand(FIOperandNum + 1).getImm();

  MIR.getOperand(FIOperandNum).ChangeToRegister(BasePtr, false);
  MIR.getOperand(FIOperandNum + 1).ChangeToImmediate(Offset);
  return false;
}

Register PDP11RegisterInfo::getFrameRegister(const MachineFunction &MF) const {
  return getFrameLowering(MF)->hasFP(MF) ? PDP11::R5 : PDP11::R6; // FP / SP
}
