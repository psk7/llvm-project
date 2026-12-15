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
#include "PDP11InstrInfo.h"
#include "PDP11RegisterInfo.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/Twine.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Type.h"
#include "llvm/Support/ErrorHandling.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-reg-info"

// Коды PDP11::R0..R7 для конструктора базового класса.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Опкод PDP11::ADDframe (адрес слота как значение — eliminateFrameIndex).
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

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

const uint32_t *
PDP11RegisterInfo::getCallPreservedMaskForRetRegs(unsigned NumRetRegs) const {
  // Таблицы — в TD (PDP11RegisterInfo.td); статические массивы определены в
  // этом TU (GET_REGINFO_TARGET_DESC).
  switch (NumRetRegs) {
  case 0:
  case 1:
    return CSR_PDP11_Ret16_RegMask;
  case 2:
    return CSR_PDP11_Ret32_RegMask;
  case 3:
  case 4:
    return CSR_PDP11_Ret64_RegMask;
  default:
    report_fatal_error("PDP11: результат вызова шире R0..R3 (RetCC_PDP11)");
  }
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
  // отсчитываются от R5, указывающего на слот сохранённого R5: адрес =
  // FP + ObjectOffset + 4; с FP кадр неподвижен, SPAdj не нужен.
  // SPAdj — смещение SP от пролога (ADJCALLSTACKDOWN/UP без reserved call
  // frame — только кадры с VLA, а те всегда с FP); при reserved call frame
  // (§7.3, Фаза 1) он нулевой везде.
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
  if (HasFP) {
    // R5 указывает на слот сохранённого R5 (сразу под адресом возврата):
    // адрес = FP + ObjectOffset + 4; FP в теле функции неподвижен, SPAdj
    // не учитывается.
    Offset += 2;
  } else {
    Offset += MFI.getStackSize();
    // SPAdj — смещение SP от пролога (ADJCALLSTACKDOWN/UP, раскрытые
    // eliminateCallFramePseudoInstr): при reserved call frame (§7.3,
    // Фаза 1) он нулевой везде; ненулевым бывает только в кадрах с VLA,
    // а те всегда с FP.
    Offset += SPAdj;
  }
  Offset += MIR.getOperand(FIOperandNum + 1).getImm();

  // Доп. слово режимов X(R)/@#A — 16 бит, эффективный адрес вычисляется по
  // модулю 2^16 (EA = R + X, §1.2), поэтому смещение меньше −32768
  // (assert эмиттера E1.6; диагностика ассемблера E1.6) приводится к
  // диапазону прибавлением 65536 — это тот же адрес по модулю 2^16.
  // Единственный реальный источник — кадр с FP больше 32К: смещение
  // локала от R5 меньше −32768 (от SP те же адреса положительны и
  // влезают без преобразования). Положительное смещение больше 65535
  // адресом не является (заворачивание дало бы тихо неверный адрес):
  // так бывает у стековых аргументов функции с кадром, близким к пределу
  // 64К, — честный отказ. Кадр > 64К отвергается прологом
  // (PDP11FrameLowering::emitPrologue).
  while (Offset < -32768)
    Offset += 65536;
  if (Offset > 65535)
    report_fatal_error("PDP11: смещение кадра " + Twine(Offset) +
                       " не влезает в 16-битное доп. слово режима X(R) "
                       "(кадр вместе со стековыми аргументами больше 64К, "
                       "§7.3); см. PDP11-STATE.md §4");

  if (MIR.getOpcode() == PDP11::ADDframe) {
    // «dst = FI + disp» — адрес слота кадра как ЗНАЧЕНИЕ (LEA; канон
    // MSP430 ADDframe). На PDP-11 нет LEA: псевдо становится «mov SP|FP,dst»,
    // а ненулевое смещение добавляется следующей командой «add #off,dst».
    // Вставленная команда попадает в поток PEI (без FI-операндов).
    //
    // Мёртвый результат (адрес сложился в load/store через SelectAddr, а
    // копия значения в регистр — например byval-указатель при -O0 — осталась
    // без пользователей): инструкция удаляется целиком, иначе дописанный
    // «add» оживлял бы dead-def («Using an undefined physical register»).
    if (MIR.getOperand(0).isDead()) {
      MIR.eraseFromParent();
      return true;
    }

    const PDP11InstrInfo &TII =
        *static_cast<const PDP11InstrInfo *>(MF.getSubtarget().getInstrInfo());
    DebugLoc dl = MIR.getDebugLoc();

    MIR.setDesc(TII.get(PDP11::MOV_rr));
    MIR.getOperand(FIOperandNum).ChangeToRegister(BasePtr, false);
    MIR.removeOperand(FIOperandNum + 1); // now unused offset

    if (Offset == 0)
      return false;

    // Materialize the offset.
    Register DstReg = MIR.getOperand(0).getReg();
    BuildMI(MBB, std::next(MI), dl, TII.get(PDP11::ADD_ir), DstReg)
        .addReg(DstReg)
        .addImm(Offset);
    return false;
  }

  MIR.getOperand(FIOperandNum).ChangeToRegister(BasePtr, false);
  MIR.getOperand(FIOperandNum + 1).ChangeToImmediate(Offset);
  return false;
}

Register PDP11RegisterInfo::getFrameRegister(const MachineFunction &MF) const {
  return getFrameLowering(MF)->hasFP(MF) ? PDP11::R5 : PDP11::R6; // FP / SP
}
