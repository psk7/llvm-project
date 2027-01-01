//===-- PDP11InstrInfo.cpp - инструкции PDP-11 (CodeGen)
//-------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этапы E2.2–E2.6, PDP11.md
// §6.2/§12).
//
// ОСОБЕННОСТЬ МОДЕЛИ MC (§6.1): канонические команды НЕ имеют статических
// def-слотов — «общий операнд» (GenOp) это тройка imm/reg/imm, и запись
// регистра приёмника видна только по mode==0. Поэтому:
//   * copyPhysReg эмитит MOV_rr — CodeGen-форму (E2.3) с настоящим
//     def-операндом (канонический MOV MachineVerifier не пропускает:
//     «Explicit operand marked as def»);
//   * спилы регаллокатора требуют MOV_mr/MOV_rm (E2.4);
//   * пары GR32Pair (E3.8: результат и множимое MUL_PAIR) — copyPhysReg двумя
//     MOV по словам; спилы пар — по ОДНОЙ псевдоинструкции SPILL_PAIR /
//     RELOAD_PAIR (объект 4 байта), раскрываются двумя MOV_mr / MOV_rm в
//     expandPostRAPseudo; смешанные и прочие комбинации — честный отказ;
//   * деление со знаком (E3.9: псевдо DIVMOD_rr/ir, результат — пара
//     GR32Pair) — раскрывается в expandPostRAPseudo в «MOV делимое,Rodd; SXT
//     Reven; DIV src,Reven»: цепочка MOV → SXT по флагу N неразделима
//     именно после регаллокации;
//   * сдвиги i16 на константу (E3.10, §8.1: псевдо SHL16/SRA16/SRL16) —
//     раскрываются там же по таблице §8.1, целиком на месте приёмника
//     (цепочки по флагам N/C: «tst; sxt», «clc; ror», «asl; adc»).
//   * циклы SOB сдвигов (E3.11, §8.1): SOB_cg «sob Rc,метка» — CodeGen-ветвь
//     (isBranch/isTerminator, счётчик — связка def+use, флагов не трогает);
//     строит её только проход PDP11FormSOB (PDP11FormSOB.cpp) после
//     регаллокации из «dec Rc; tst Rc; bne» и только в диапазоне SOB;
//     analyzeBranch: Cond = {SOB_cg, регистр}, условие необратимо.
//   * сдвиги i32/i64 (E3.12, §8.2): форма ASHC_PAIR_ri «ashc #amt,Reven» —
//     4 байта (доп. слово счётчика); строят только раскрытия.
//   * косвенные переходы (E3.13, §7.4/§12): JMP_r «jmp @Rn» — 2 байта,
//     JMP_JT «jmp @tbl(R)» — 4 (доп. слово — символ таблицы); в анализе
//     ветвей не участвуют (isIndirectBranch: цель неизвестна — analyzeBranch
//     даёт «не анализируется», BranchRelaxation их не трогает).
//
// Ветви (§12) анализируются по опкодам. РЕШЕНИЕ E2.3 (зафиксировано в
// PDP11.md §20): машинные ветви — CodeGen-only опкоды (BR_cg/Bcc_cg с
// операндом-меткой MBB; селекция безусловных — с E2.3, условных — E2.5);
// канонические BR/Bcc/SOB также распознаются (MachineInstr-канонических
// ветвей не бывает — путь оставлен для MC-потребителей; SOB селектируется
// своей CodeGen-формой SOB_cg — E3.11).
// Флаги isBranch/isTerminator на канонические defs по-прежнему НЕ
// ставятся: они описывают MC-форму; CodeGen-формы несут флаги сами.
//
// Штатный BranchRelaxation (E2.5, §12): isBranchOffsetInRange
// (Bcc/BR — ±256 байт от PC+2), getBranchDestBlock,
// insertIndirectBranch (JMP_cg). Дальние УСЛОВНЫЕ ветви строит сам
// проход через reverseBranchCondition + insertBranch
// («B!cc → соседний блок; BR» — форма §12); дальние безусловные —
// fixupUnconditionalBranch → insertIndirectBranch (JMP_cg rel 67).
//
// Фикс дефекта E2.5: «сравнение + ветвь» — ОДИН псевдо-терминатор
// BRCC_rr/BRCC_ir/BRCC_r/BRBIT_rr/BRBIT_ir (isTerminator; операнды: $cc —
// опкод Bcc_cg, операнды сравнения, метка). Копии phi PHIElimination
// вставляет перед первым терминатором, а CMP терминатором не был — копия
// (после RA — MOV, N/Z!) попадала между CMP и Bcc. Здесь:
//   * analyzeBranch: Cond = {Bcc, форма сравнения, операнды сравнения}
//     (Cond[0] — по-прежнему опкод Bcc, конвенция E2.3;
//     reverseBranchCondition меняет только его); insertBranch/removeBranch
//     собирают/убирают терминатор ЦЕЛИКОМ (сравнение остаётся при ветви);
//   * размер псевдо — сравнение + Bcc (4/6 байт), isBranchOffsetInRange
//     учитывает слово(а) сравнения перед Bcc;
//   * раскрытие в «CMP/BIT/TST + Bcc» — expandCompareBranch, его вызывает
//     PDP11ExpandBRCC — последний проход перед эмитом (addPreEmitPass2):
//     пара неразделима для всех общих проходов, включая BranchRelaxation
//     и BlockPlacement.
//
//===----------------------------------------------------------------------===//

#include "PDP11InstrInfo.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "PDP11Subtarget.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineMemOperand.h" // MachinePointerInfo
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/MathExtras.h" // isIntN (isBranchOffsetInRange)
#include "llvm/Target/TargetMachine.h"

using namespace llvm;

#define DEBUG_TYPE "pdp11-instr-info"

// Регистры PDP11 (PDP11::R6/R7 в расчёте размеров памяти-форм):
// enum-секция (MSVC-урок §5 п.48 STATE).
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Коды инструкций (PDP11::BR/BNE/…/SOB/JMP) — сгенерированный enum.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Определение PDP11GenInstrInfo (ctor и сгенерированные методы).
#define GET_INSTRINFO_CTOR_DTOR
#include "PDP11GenInstrInfo.inc"

// Якорь vtable.
void PDP11InstrInfo::anchor() {}

// ADJCALLSTACKDOWN/UP (E2.3): переданы в базовый PDP11GenInstrInfo — PEI
// распознаёт их по getCallFrameSetupOpcode/getCallFrameDestroyOpcode и
// удаляет при статическом кадре (hasReservedCallFrame), иначе раскрывает
// в реальную подстройку SP (E2.6).
PDP11InstrInfo::PDP11InstrInfo(const PDP11Subtarget &STI)
    : PDP11GenInstrInfo(STI, RI, PDP11::ADJCALLSTACKDOWN,
                        PDP11::ADJCALLSTACKUP),
      RI() {}

//===----------------------------------------------------------------------===//
// Копирования и спилы — до CodeGen-only форм (E2.3/E2.4)
//===----------------------------------------------------------------------===//

void PDP11InstrInfo::copyPhysReg(MachineBasicBlock &MBB,
                                 MachineBasicBlock::iterator MI,
                                 const DebugLoc &DL, Register DestReg,
                                 Register SrcReg, bool KillSrc,
                                 bool RenamableDest, bool RenamableSrc) const {
  // SP (R6) участвует в копиях кадрового уровня (E2.6): «mov SP,Rn» —
  // адрес стека для исходящих аргументов, «mov SP,R5» — пролог с FP,
  // llvm.stacksave; «mov Rn,SP» — эпилог с FP, llvm.stackrestore,
  // DYNAMIC_STACKALLOC. SP — только источник MOV_rr (класс источника с
  // E2.6 — GR16Ptr) и неявный def формы MOV_rsp: резервный регистр нельзя
  // определять явно. Неявный def PSW (N/Z) идёт от описания в TD.
  if (DestReg == PDP11::R6) {
    if (!PDP11::GR16AllocRegClass.contains(SrcReg))
      report_fatal_error("PDP11: copyPhysReg в SP — только из GR16Alloc "
                         "(пары GR32Pair в SP не копируются, §5.2)");
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rsp))
        .addReg(SrcReg,
                getKillRegState(KillSrc) | getRenamableRegState(RenamableSrc));
    return;
  }

  // MOV_rr (CodeGen-only, E2.3) — форма копии i16; источник может быть SP
  // (класс GR16Ptr), приёмник — только аллоцируемые R0..R5.
  if (PDP11::GR16AllocRegClass.contains(DestReg) &&
      PDP11::GR16PtrRegClass.contains(SrcReg)) {
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rr), DestReg)
        .addReg(SrcReg,
                getKillRegState(KillSrc) | getRenamableRegState(RenamableSrc));
    return;
  }

  // Пары GR32Pair (E3.8: результат MUL_PAIR; копия появляется из
  // двухадресной связки «dst = COPY src1» и в PHI/спилах регаллокатора):
  // два MOV по словам — старшее (sub_hi, чётный регистр) и младшее (sub_lo,
  // нечётный). Различные пары (R0_R1, R2_R3, R4_R5) не имеют общих
  // регистров, поэтому порядок слов не важен; тождественная копия пары
  // в MIR не остаётся (её стирает VirtRegRewriter). Операнды здесь уже
  // физические: индекс подрегистра несёт только виртуальный регистр
  // (MachineVerifier: «Illegal subregister index for physical register»).
  if (PDP11::GR32PairRegClass.contains(DestReg) &&
      PDP11::GR32PairRegClass.contains(SrcReg)) {
    assert(DestReg.isPhysical() && SrcReg.isPhysical() && DestReg != SrcReg &&
           "PDP11: копия пары — только после регаллокации");
    RegState Flags =
        getKillRegState(KillSrc) | getRenamableRegState(RenamableSrc);
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rr),
            RI.getSubReg(DestReg.asMCReg(), PDP11::sub_hi))
        .addReg(RI.getSubReg(SrcReg.asMCReg(), PDP11::sub_hi), Flags);
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rr),
            RI.getSubReg(DestReg.asMCReg(), PDP11::sub_lo))
        .addReg(RI.getSubReg(SrcReg.asMCReg(), PDP11::sub_lo), Flags);
    return;
  }

  // Смешанные комбинации (пара/слово, пара/SP) в MIR не возникают — честный
  // отказ вместо молчаливой порчи.
  report_fatal_error("PDP11: copyPhysReg — неподдерживаемая комбинация "
                      "регистров (смешанная пара/слово, §5.2)");
}

void PDP11InstrInfo::storeRegToStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
    bool isKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg,
    MachineInstr::MIFlag Flags) const {
  // Спилы RA/CSR (E2.4): X(SP) — режим 6, база FrameIndex (устранит
  // eliminateFrameIndex §7.3, смещение — соседний disp-слот), стиль
  // MSP430 (MOV16mr + addFrameIndex/addImm). CSR сохраняет PUSH-форма
  // (PDP11FrameLowering::spillCalleeSavedRegisters, E2.6, §7.3) — сюда
  // попадают только спилы регаллокатора.
  // Проверка — по КЛАССУ регистра: сюда регаллокатор передаёт виртуальный
  // регистр и его класс (физические не приходят: CSR — push-форма,
  // PDP11FrameLowering::spillCalleeSavedRegisters), а contains() понимает
  // только физические регистры. Класс — GR16Alloc или его подкласс
  // (операндный класс MOV_mr) либо пара GR32Pair (E3.8).
  // Пара — ОДНА псевдоинструкция SPILL_PAIR (объект 4 байта; раскрывается
  // двумя MOV_mr в expandPostRAPseudo): регаллокатор включает в интервалы
  // живости ровно одну вставленную инструкцию (канон RISCV — псевдо
  // PseudoRV32ZdinxSD для спила GPRPair).
  const bool IsWord = PDP11::GR16AllocRegClass.hasSubClassEq(RC);
  const bool IsPair = PDP11::GR32PairRegClass.hasSubClassEq(RC);
  if (!IsWord && !IsPair)
    report_fatal_error("PDP11: storeRegToStackSlot — только GR16Alloc и "
                       "пары GR32Pair, §5.2");

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();

  MachineMemOperand *MMO = MF.getMachineMemOperand(
      MachinePointerInfo::getFixedStack(MF, FrameIndex),
      MachineMemOperand::MOStore, MFI.getObjectSize(FrameIndex),
      MFI.getObjectAlign(FrameIndex));

  BuildMI(MBB, MI, DL, get(IsPair ? PDP11::SPILL_PAIR : PDP11::MOV_mr))
      .addImm(PDP11::AM_IX) // режим 6: X(SP)
      .addFrameIndex(FrameIndex)
      .addImm(0)
      .addReg(SrcReg, getKillRegState(isKill))
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

void PDP11InstrInfo::loadRegFromStackSlot(
    MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
    int FrameIdx, const TargetRegisterClass *RC, Register VReg, unsigned SubReg,
    MachineInstr::MIFlag Flags) const {
  // См. storeRegToStackSlot: MOV_rm, X(SP) через FI-базу; класс — GR16Alloc
  // (или подкласс) либо пара GR32Pair (E3.8) — ОДНА псевдоинструкция
  // RELOAD_PAIR (объект 4 байта; раскрывается двумя MOV_rm в
  // expandPostRAPseudo). SubReg != 0: с классом слова регаллокатор читает
  // подрегистр значения из соответствующей части слота (смещение слова —
  // getSubRegIdxOffset); с классом пары — слово в DestReg:SubReg.
  const bool IsWord = PDP11::GR16AllocRegClass.hasSubClassEq(RC);
  const bool IsPair = PDP11::GR32PairRegClass.hasSubClassEq(RC);
  if (!IsWord && !IsPair)
    report_fatal_error("PDP11: loadRegFromStackSlot — только GR16Alloc и "
                       "пары GR32Pair, §5.2");
  if (SubReg && SubReg != PDP11::sub_lo && SubReg != PDP11::sub_hi)
    report_fatal_error("PDP11: loadRegFromStackSlot с SubReg — только слова "
                       "пары GR32Pair (E3.8, §5.2)");

  DebugLoc DL;
  if (MI != MBB.end())
    DL = MI->getDebugLoc();
  MachineFunction &MF = *MBB.getParent();
  MachineFrameInfo &MFI = MF.getFrameInfo();

  MachinePointerInfo PI = MachinePointerInfo::getFixedStack(MF, FrameIdx);
  if (SubReg)
    PI.Offset += RI.getSubRegIdxOffset(SubReg) / 8;
  MachineMemOperand *MMO = MF.getMachineMemOperand(
      PI, MachineMemOperand::MOLoad,
      SubReg ? 2U : MFI.getObjectSize(FrameIdx), MFI.getObjectAlign(FrameIdx));

  MachineInstrBuilder MIB = BuildMI(MBB, MI, DL,
                                    get(IsPair && !SubReg ? PDP11::RELOAD_PAIR
                                                          : PDP11::MOV_rm));
  if (SubReg)
    MIB.addReg(DestReg, RegState::Define, SubReg);
  else
    MIB.addReg(DestReg, RegState::Define);
  MIB.addImm(PDP11::AM_IX) // режим 6: X(SP)
      .addFrameIndex(FrameIdx)
      .addImm(0)
      .addMemOperand(MMO)
      .setMIFlag(Flags);
}

//===----------------------------------------------------------------------===//
// Сдвиги i16 на константу (E3.10, §8.1): раскрытие псевдо SHL16/SRA16/SRL16
//===----------------------------------------------------------------------===//
//
// Таблица §8.1 (последовательности — emitShiftSeq; каждая из них
// проверена исполнением на симуляторе до включения в компилятор):
// 1..3 — повторы («asl»/«asr», srl —
// «clc; ror»); 8 — «swab» + хвост («clrb» / «movb R,R» / «bic #177400»);
// 9..11 — то же + (n−8) повторов; 15 — «ror; ror; bic #77777» / «tst;
// sxt» / «rol; rol; bic #177776»; при +eis 4..7 и 9..14 — «ash #±n»
// (srl — затем «bic #<старшие n бит>»: маска ПОСЛЕ ash, бит 15 — часть
// результата). Без EIS класс цикла (4..7, 12..14) — libcall в DAG
// (E3.11: класс цикла без EIS — цикл SOB, псевдо SHL16L/… в DAG). Все
// инструкции — на месте приёмника: def+use
// одного ФИЗИЧЕСКОГО регистра (ties ставит addOperand по дескриптору);
// «tst; sxt» (sra #15) читает источник и пишет приёмник БЕЗ копии —
// цепочка по N неразделима только здесь, после регаллокации.
namespace {

// Класс последовательности раскрытия (класс цикла без EIS — цикл SOB в DAG,
// E3.11).
enum ShiftSeqKind {
  kShiftClr,       // n >= 16: poison — «clr dst»
  kShiftAsh,       // 4..7, 12..14 (EIS): «ash #±n» (+ маска для srl)
  kShiftRep,       // 1..3: повторы однооперандных
  kShiftSwab,      // 8: «swab» + хвост
  kShiftSwabRep,   // 9..11: «swab» + повторы
  kShiftSpecial15  // 15: «ror;ror;bic» / «tst;sxt» / «rol;rol;bic»
};

// EIS: класс ash — 4..7 И 9..14 (§8.1: один «ash #±n» короче «swab» +
// повторов); 8 — всегда «swab»; 9..11 без EIS — «swab» + повторы.
ShiftSeqKind getShiftSeqKind(unsigned N, bool EIS) {
  if (N >= 16)
    return kShiftClr;
  if (EIS && ((N >= 4 && N <= 7) || (N >= 9 && N <= 14)))
    return kShiftAsh;
  if (N <= 3)
    return kShiftRep;
  if (N == 8)
    return kShiftSwab;
  if (N <= 11)
    return kShiftSwabRep;
  return kShiftSpecial15;          // N == 15
}

// Число команд и доп. слов раскрытия (без «mov dst,src»; размер =
// 2×(команды + доп. слова) + 2 при dst != src, кроме sra #15).
void countShiftSeq(unsigned Opc, unsigned N, bool EIS, unsigned &Insns,
                   unsigned &Words) {
  const bool IsSRA = Opc == PDP11::SRA16;
  const bool IsSRL = Opc == PDP11::SRL16;
  Insns = Words = 0;
  switch (getShiftSeqKind(N, EIS)) {
  case kShiftClr:
    Insns = 1;                     // «clr dst»
    return;
  case kShiftAsh:
    Insns = IsSRL ? 2 : 1;         // «ash #±n» (+ «bic» для srl)
    Words = IsSRL ? 2 : 1;        // доп. слово счётчика (+ маска)
    return;
  case kShiftRep:
    Insns = IsSRL ? 2 * N : N;     // srl: («clc; ror»)×N
    return;
  case kShiftSwab:
  case kShiftSwabRep: {
    const unsigned Rep = N >= 9 ? N - 8 : 0;   // повторы после «swab»
    Insns = 2 + (IsSRL ? 2 * Rep : Rep);
    Words = IsSRL ? 1 : 0;        // «bic #177400» — с доп. словом
    return;
  }
  case kShiftSpecial15:
    if (IsSRA) {                   // «tst src; sxt dst»
      Insns = 2;
      return;
    }
    Insns = 3;                     // «ror; ror; bic» / «rol; rol; bic»
    Words = 1;
    return;
  }
}

// Размер раскрытия псевдо SHL16/SRA16/SRL16 (§6.2). Запрашивается только
// ПОСЛЕ раскрытия — здесь защитно, как у DIVMOD.
unsigned getShiftExpandSize(const MachineInstr &MI) {
  const unsigned N = MI.getOperand(2).getImm();
  const bool EIS =
      MI.getParent()->getParent()->getSubtarget<PDP11Subtarget>().hasEIS();
  unsigned Insns, Words;
  countShiftSeq(MI.getOpcode(), N, EIS, Insns, Words);
  unsigned Size = 2 * (Insns + Words);
  // «sra #15» читает источник («tst») и пишет приёмник («sxt») — без копии.
  const bool NoCopy = MI.getOpcode() == PDP11::SRA16 && N == 15;
  if (!NoCopy && MI.getOperand(0).getReg() != MI.getOperand(1).getReg())
    Size += 2;                     // «mov dst,src»
  return Size;
}

// Раскрытие псевдо SHL16/SRA16/SRL16: последовательность §8.1 на месте
// приёмника Dst (dst != src — с «mov dst,src»; SrcKill — флаг источника
// псевдо). Каждый RMW — «def Dst + use Dst» (ties ставит addOperand по
// дескриптору), immediates — addImm.
void emitShiftSeq(const PDP11InstrInfo &TII, MachineBasicBlock &MBB,
                  MachineInstr &MI, unsigned Opc, unsigned N, bool EIS,
                  Register Dst, Register Src, bool SrcKill) {
  const DebugLoc DL = MI.getDebugLoc();
  const bool IsSHL = Opc == PDP11::SHL16;
  const bool IsSRA = Opc == PDP11::SRA16;
  assert(Opc == PDP11::SHL16 || Opc == PDP11::SRA16 || Opc == PDP11::SRL16);
  // Класс цикла (4..7, 12..14) — только с EIS: без него DAG lowering
  // отправляет его в цикл SOB (LowerShift, E3.11); сюда не доходит.
  if (!EIS && ((N >= 4 && N <= 7) || (N >= 12 && N <= 14)))
    llvm_unreachable("PDP11: класс цикла сдвига без EIS — цикл SOB в DAG");
  // «sra #15» — расширение знака: «tst src; sxt dst»; tst читает источник,
  // копия не нужна. НИКАКИХ копий между tst и sxt — поэтому раскрытие
  // после регаллокации.
  if (IsSRA && N == 15) {
    BuildMI(MBB, MI, DL, TII.get(PDP11::TST_r)).addReg(Src);
    BuildMI(MBB, MI, DL, TII.get(PDP11::SXT_r))
        .addReg(Dst, RegState::Define);
    return;
  }
  // poison (n >= 16): «clr dst», источник не читается.
  if (N >= 16) {
    BuildMI(MBB, MI, DL, TII.get(PDP11::CLR_r))
        .addReg(Dst, RegState::Define);
    return;
  }
  // Всё раскрытие — на месте приёмника; dst != src — «mov dst,src».
  if (Dst != Src)
    BuildMI(MBB, MI, DL, TII.get(PDP11::MOV_rr))
        .addReg(Dst, RegState::Define)
        .addReg(Src, getKillRegState(SrcKill));
  auto One = [&](unsigned RmwOpc) {  // однооперандная RMW на Dst
    BuildMI(MBB, MI, DL, TII.get(RmwOpc))
        .addReg(Dst, RegState::Define)
        .addReg(Dst);
  };
  auto Bic = [&](int64_t Mask) {    // «bic #mask,dst» (доп. слово)
    BuildMI(MBB, MI, DL, TII.get(PDP11::BIC_ir))
        .addReg(Dst, RegState::Define)
        .addReg(Dst)
        .addImm(Mask);
  };
  auto Clc = [&]() { BuildMI(MBB, MI, DL, TII.get(PDP11::CLC_cg)); };
  switch (getShiftSeqKind(N, EIS)) {
  case kShiftAsh:                   // «ash #±n» (+ маска для srl)
    BuildMI(MBB, MI, DL, TII.get(PDP11::ASH_ri))
        .addReg(Dst, RegState::Define)
        .addReg(Dst)
        .addImm(IsSHL ? int64_t(N) : -int64_t(N));
    if (!IsSHL && !IsSRA)           // srl: старшие n бит — в ноль
      Bic(int64_t((0xFFFFu << (16 - N)) & 0xFFFFu));
    return;
  case kShiftRep:
    for (unsigned i = 0; i < N; ++i) {
      if (IsSRA)
        One(PDP11::ASR_r);
      else if (IsSHL)
        One(PDP11::ASL_r);
      else {
        Clc();
        One(PDP11::ROR_r);
      }
    }
    return;
  case kShiftSwab:
  case kShiftSwabRep:
    One(PDP11::SWAB_r);             // старший байт x — в младшем байте Dst
    if (IsSHL)                      // «clrb»: бывший старший байт — в ноль
      One(PDP11::CLRB_r);
    else if (IsSRA)                 // «movb R,R»: знак байта — в слово
      BuildMI(MBB, MI, DL, TII.get(PDP11::MOVB_rr))
          .addReg(Dst, RegState::Define)
          .addReg(Dst);
    else                            // «bic #177400»: старший байт — в ноль
      Bic(0177400);
    for (unsigned i = 8; i < N; ++i) {
      if (IsSRA)
        One(PDP11::ASR_r);
      else if (IsSHL)
        One(PDP11::ASL_r);
      else {
        Clc();
        One(PDP11::ROR_r);
      }
    }
    return;
  case kShiftSpecial15:
    if (IsSHL) {                    // «ror; ror; bic #77777»: бит 0 — в 15
      One(PDP11::ROR_r);
      One(PDP11::ROR_r);
      Bic(077777);
    } else {                        // srl: «rol; rol; bic #177776»
      One(PDP11::ROL_r);
      One(PDP11::ROL_r);
      Bic(0177776);
    }
    return;
  case kShiftClr:
    break;                          // раскрыто выше («clr dst»)
  }
  llvm_unreachable("PDP11: неизвестный класс последовательности сдвига");
}

} // end anonymous namespace

// Раскрытие псевдоинструкций спилов пар (E3.8) — после регаллокации, когда
// пара уже физическая: два MOV_mr / MOV_rm по словам объекта 4 байта
// (little-endian: младшее слово — sub_lo, нечётный регистр — в начале
// объекта, старшее — sub_hi — в слове +2). Физический регистр-операнд не
// несёт индекса подрегистра (MachineVerifier: «Illegal subregister index
// for physical register») — берётся сам подрегистр. Адрес (mode, base, disp)
// переносится как есть: проход ExpandPostRAPseudos идёт ПОСЛЕ PEI, база
// FrameIndex уже раскрыта eliminateFrameIndex в физический регистр.
//
// Деление со знаком (E3.9, §8.3): псевдо DIVMOD_rr/ir → «MOV делимое,Rodd;
// SXT Reven; DIV src,Reven». Тоже после регаллокации и PEI, операнды уже
// физические: цепочка «MOV (ставит N по делимому) → SXT (читает N)»
// неразделима для всех общих проходов — спиллы и копии регаллокатора (MOV,
// ставящий N/Z) и копии PHI не могут встать между MOV и SXT; раскрывать до
// регаллокации (custom inserter) нельзя именно поэтому. Частное — чётный
// регистр пары (sub_hi), остаток — нечётный (sub_lo); туда же раскрытие
// заносит делимое. Флаги: MOV_rr и SXT_r читают/ставят PSW, DIV_rr/ir
// ставит; CodeGen флаги DIV не читает (потребитель ставит их сам).
// Сдвиги i16 на константу (E3.10, §8.1) — псевдо SHL16/SRA16/SRL16: тоже
// после регаллокации, последовательность целиком на месте приёмника (ни
// копий, ни спиллов внутри; sra #15 — та же цепочка по N: «tst src; sxt
// dst», без «mov dst,src»).
bool PDP11InstrInfo::expandPostRAPseudo(MachineInstr &MI) const {
  const unsigned Opc = MI.getOpcode();
  // Сдвиги i16 на константу (E3.10, §8.1): последовательность таблицы — на
  // месте приёмника (dst != src — с «mov dst,src»; sra #15 — «tst; sxt»).
  if (Opc == PDP11::SHL16 || Opc == PDP11::SRA16 || Opc == PDP11::SRL16) {
    MachineBasicBlock &MBB = *MI.getParent();
    const bool EIS = MBB.getParent()->getSubtarget<PDP11Subtarget>().hasEIS();
    emitShiftSeq(*this, MBB, MI, Opc, MI.getOperand(2).getImm(), EIS,
                 MI.getOperand(0).getReg(), MI.getOperand(1).getReg(),
                 MI.getOperand(1).isKill());
    MI.eraseFromParent();
    return true;
  }
  if (Opc == PDP11::DIVMOD_rr || Opc == PDP11::DIVMOD_ir) {
    MachineBasicBlock &MBB = *MI.getParent();
    const DebugLoc DL = MI.getDebugLoc();
    const Register PairReg = MI.getOperand(0).getReg();
    assert(PairReg.isPhysical() && PDP11::GR32PairRegClass.contains(PairReg) &&
           "PDP11: DIVMOD раскрывается после регаллокации");
    // Физический регистр-операнд не несёт индекса подрегистра — берутся сами
    // подрегистры пары: чётный (частное) и нечётный (делимое, затем остаток).
    const MCRegister Even = RI.getSubReg(PairReg.asMCReg(), PDP11::sub_hi);
    const MCRegister Odd = RI.getSubReg(PairReg.asMCReg(), PDP11::sub_lo);
    const MachineOperand &Dividend = MI.getOperand(1);
    const MachineOperand &Divisor = MI.getOperand(2);
    const RegState DefFlags =
        getDefRegState(true) | getDeadRegState(MI.getOperand(0).isDead());
    // mov делимое,Rodd — ставит N/Z по делимому (V=0, C не трогает).
    BuildMI(MBB, MI, DL, get(PDP11::MOV_rr))
        .addReg(Odd, DefFlags)
        .addReg(Dividend.getReg(), getKillRegState(Dividend.isKill()) |
                                      getUndefRegState(Dividend.isUndef()));
    // sxt Reven — 0177777 при N=1, иначе 0: старшее слово делимого.
    BuildMI(MBB, MI, DL, get(PDP11::SXT_r)).addReg(Even, DefFlags);
    // div src,Reven — частное → Reven, остаток → Rodd. Пара и читается, и
    // пишется: источник — ЯВНЫЙ операнд $src1, связанный с def констрейнтом
    // «$src1 = $dst» (флаг ties ставит addOperand по дескриптору). Флаг
    // RegState::Implicit ставить нельзя: такой операнд уходит в КОНЕЦ списка,
    // за неявные def/use, а PDP11MCInstLower адресует источник по номеру из
    // дескриптора (getNumExplicitOperands − 1) и взял бы $psw (репетиция:
    // assert getRegIndex).
    MachineInstrBuilder Div =
        BuildMI(MBB, MI, DL,
                get(Opc == PDP11::DIVMOD_rr ? PDP11::DIV_rr : PDP11::DIV_ir));
    Div.addReg(PairReg, DefFlags);
    Div.addReg(PairReg, getUndefRegState(false));   // обычное чтение, без флагов
    if (Opc == PDP11::DIVMOD_rr)
      Div.addReg(Divisor.getReg(), getKillRegState(Divisor.isKill()));
    else
      Div.addImm(Divisor.getImm());
    MI.eraseFromParent();
    return true;
  }
  const bool IsStore = Opc == PDP11::SPILL_PAIR;
  if (!IsStore && Opc != PDP11::RELOAD_PAIR)
    return false;
  MachineBasicBlock &MBB = *MI.getParent();
  MachineFunction &MF = *MBB.getParent();
  const DebugLoc DL = MI.getDebugLoc();
  const MachineMemOperand *MMO = *MI.memoperands_begin();
  const MachineOperand &RegMO = MI.getOperand(IsStore ? 3 : 0);
  const Register PairReg = RegMO.getReg();
  assert(PairReg.isPhysical() && MMO->getSize() == 4 &&
         "PDP11: спилы пар раскрываются после регаллокации");
  const unsigned Addr = IsStore ? 0 : 1; // индекс тройки cgmem (mode, base, disp)
  // Слова пары: (индекс подрегистра, смещение в объекте) — младшее, старшее.
  const unsigned Words[2][2] = {{PDP11::sub_lo, 0}, {PDP11::sub_hi, 2}};
  for (unsigned I = 0; I != 2; ++I) {
    MachinePointerInfo PI = MMO->getPointerInfo();
    PI.Offset += Words[I][1];
    MachineMemOperand *WordMMO = MF.getMachineMemOperand(
        PI, IsStore ? MachineMemOperand::MOStore : MachineMemOperand::MOLoad,
        2, MMO->getAlign());
    // Приёмник — первый операнд MOV_rm, источник — последний MOV_mr.
    MachineInstrBuilder B =
        IsStore ? BuildMI(MBB, MI, DL, get(PDP11::MOV_mr))
                : BuildMI(MBB, MI, DL, get(PDP11::MOV_rm),
                          RI.getSubReg(PairReg.asMCReg(), Words[I][0]));
    B.add(MI.getOperand(Addr))
        .add(MI.getOperand(Addr + 1))
        .addImm(MI.getOperand(Addr + 2).getImm() + Words[I][1])
        .addMemOperand(WordMMO);
    B->setFlags(MI.getFlags()); // флаги кадра (FrameSetup/FrameDestroy)
    if (IsStore)
      B.addReg(RI.getSubReg(PairReg.asMCReg(), Words[I][0]),
               getKillRegState(RegMO.isKill() && I == 1));
  }
  // Раскрытия вставлены перед псевдоинструкцией; её стирает сама цель
  // (канон RISCV::expandPostRAPseudo: проход лишь пропускает инструкцию,
  // для которой цель вернула true).
  MI.eraseFromParent();
  return true;
}

//===----------------------------------------------------------------------===//
// Псевдо-терминаторы «сравнение + ветвь» (фикс дефекта E2.5): BRCC_*,
// BRBIT_* — CMP/BIT/TST + Bcc одной инструкцией вплоть до последнего
// прохода перед эмитом (PDP11ExpandBRCC).
//===----------------------------------------------------------------------===//
namespace {

bool isFusedBrccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BRCC_rr:
  case PDP11::BRCC_ir:
  case PDP11::BRCC_r:
  case PDP11::BRBIT_rr:
  case PDP11::BRBIT_ir:
    return true;
  default:
    return false;
  }
}

/// Размер псевдо-терминатора: сравнение (слово, с #imm — два) + слово Bcc.
unsigned getFusedBrccSizeInBytes(unsigned Opc) {
  return (Opc == PDP11::BRCC_ir || Opc == PDP11::BRBIT_ir) ? 6 : 4;
}

/// Форма сравнения псевдо-терминатора (CMP_rr/CMP_ir/TST_r/BIT_rr/BIT_ir).
unsigned getFusedCompareOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BRCC_rr:
    return PDP11::CMP_rr;
  case PDP11::BRCC_ir:
    return PDP11::CMP_ir;
  case PDP11::BRCC_r:
    return PDP11::TST_r;
  case PDP11::BRBIT_rr:
    return PDP11::BIT_rr;
  case PDP11::BRBIT_ir:
    return PDP11::BIT_ir;
  default:
    llvm_unreachable("PDP11: не псевдо-терминатор «сравнение + ветвь»");
  }
}

/// Псевдо-терминатор по форме сравнения (обратно к getFusedCompareOpcode)
/// — для insertBranch (Cond = {Bcc, форма сравнения, операнды…}).
unsigned getFusedBrccOpcode(unsigned CmpOpc) {
  switch (CmpOpc) {
  case PDP11::CMP_rr:
    return PDP11::BRCC_rr;
  case PDP11::CMP_ir:
    return PDP11::BRCC_ir;
  case PDP11::TST_r:
    return PDP11::BRCC_r;
  case PDP11::BIT_rr:
    return PDP11::BRBIT_rr;
  case PDP11::BIT_ir:
    return PDP11::BRBIT_ir;
  default:
    llvm_unreachable("PDP11: неизвестная форма сравнения");
  }
}

} // end anonymous namespace

//===----------------------------------------------------------------------===//
// Размер инструкции (§6.2)
//===----------------------------------------------------------------------===//
unsigned PDP11InstrInfo::getInstSizeInBytes(const MachineInstr &MI) const {
  // Псевдо — как у MSP430: метки/CFI/DEBUG — 0 байт.
  switch (MI.getOpcode()) {
  case TargetOpcode::CFI_INSTRUCTION:
  case TargetOpcode::EH_LABEL:
  case TargetOpcode::IMPLICIT_DEF:
  case TargetOpcode::KILL:
  case TargetOpcode::DBG_VALUE:
    return 0;
  case TargetOpcode::INLINEASM:
  case TargetOpcode::INLINEASM_BR: {
    const MachineFunction *MF = MI.getParent()->getParent();
    const TargetInstrInfo &TII = *MF->getSubtarget().getInstrInfo();
    return TII.getInlineAsmLength(MI.getOperand(0).getSymbolName(),
                                  MF->getTarget().getMCAsmInfo());
  }
  case TargetOpcode::BUNDLE:
    return getInstBundleSize(MI);
  }

  // PDP-11 (§6.2): размер = 2 + 2 за каждое доп. слово «общего операнда»
  // (режимы 6/7 и PC-формы 2/3). Формат — в TSFlags MCInstrDesc (§6.1).
  // CodeGen-формы (E2.3) приходят сюда ПЕРЕД формулой: их размер фиксирован
  // формой операндов и не выводится из TSFlags (§6.1 п.2):
  //   * rr/однооперандные/PUSH/POP/RET(RTS PC)/ветви — слово;
  //   * ir — 2 слова (доп. слово #imm у источника);
  //   * ADJCALLSTACK — псевдо (0; PEI удаляет/раскрывает).
  switch (MI.getOpcode()) {
  // Сдвиги (E3.10): размер раскрытия по таблице §8.1 (запрашивается только
  // ПОСЛЕ раскрытия — здесь защитно, как у DIVMOD).
  case PDP11::SHL16:
  case PDP11::SRA16:
  case PDP11::SRL16:
    return getShiftExpandSize(MI);
  // Деление (E3.9): псевдо DIVMOD — размер раскрытия «MOV_rr (2) + SXT_r
  // (2) + DIV_rr (2) / DIV_ir (4, с доп. словом источника)».
  case PDP11::DIVMOD_rr:
    return 6;
  case PDP11::DIVMOD_ir:
    return 8;

  case PDP11::ADJCALLSTACKDOWN:
  case PDP11::ADJCALLSTACKUP:
    return 0;

  case PDP11::RET:
  case PDP11::BR_cg:
  case PDP11::BNE_cg:
  case PDP11::BEQ_cg:
  case PDP11::BGE_cg:
  case PDP11::BLT_cg:
  case PDP11::BGT_cg:
  case PDP11::BLE_cg:
  case PDP11::BPL_cg:
  case PDP11::BMI_cg:
  case PDP11::BHI_cg:
  case PDP11::BLOS_cg:
  case PDP11::BVC_cg:
  case PDP11::BVS_cg:
  case PDP11::BCC_cg:
  case PDP11::BCS_cg:
  case PDP11::PUSH_r:
  case PDP11::POP_r:
  // Кадровые формы E2.6: «mov Rn,SP»; «tst -(SP)» / «tst (SP)+».
  case PDP11::MOV_rsp:
  case PDP11::SUBSP_2:
  case PDP11::ADDSP_2:
  case PDP11::CLR_r:
  case PDP11::COM_r:
  case PDP11::INC_r:
  case PDP11::DEC_r:
  case PDP11::NEG_r:
  case PDP11::SWAB_r:
  // ADC/SBC (E3.3): «adc Rn»/«sbc Rn» — слово, без доп. слов.
  case PDP11::ADC_r:
  case PDP11::SBC_r:
  case PDP11::TST_r:
  // MOVB_rr — «movb Rsrc,Rdst» (E3.6): два регистра, без доп. слов.
  case PDP11::MOVB_rr:
  case PDP11::MOV_rr:
  case PDP11::ADD_rr:
  case PDP11::SUB_rr:
  case PDP11::BIS_rr:
  case PDP11::BIC_rr:
  // XOR_rr — «xor Rsrc, Rdst»: регистр-источник + приёмник-регистр, без
  // доп. слов (E3.2). Псевдо AND_rr/XOR_ir до сюда не доходят — их
  // раскрывает FinalizeISel.
  case PDP11::XOR_rr:
  // MUL_rr — «mul Rsrc,Rodd» (E3.7): регистр-источник + приёмник-
  // регистр, без доп. слов.
  case PDP11::MUL_rr:
  // MUL_PAIR_rr — «mul Rsrc,Reven» (E3.8): без доп. слов.
  case PDP11::MUL_PAIR_rr:
  // DIV_rr — «div Rsrc,Reven» (E3.9): без доп. слов.
  case PDP11::DIV_rr:
  // Сдвиги/вращения (E3.10, §8.1): однооперандные RMW-формы и «clc» —
  // слово, без доп. слов.
  case PDP11::ASL_r:
  case PDP11::ASR_r:
  case PDP11::ROL_r:
  case PDP11::ROR_r:
  case PDP11::CLRB_r:
  case PDP11::CLC_cg:
  // EIS-формы с регистровым счётчиком (E3.11): «ash Rc,R», «ashc Rc,Rodd»,
  // «ashc Rc,Reven» — слово, без доп. слов; SOB_cg «sob Rc,метка» — слово.
  case PDP11::ASH_rr:
  case PDP11::ASHC_rr:
  case PDP11::ASHC_PAIR_rr:
  case PDP11::SOB_cg:
  // SXT_r — «sxt R» (E3.9): однооперандная.
  case PDP11::SXT_r:
  case PDP11::CMP_rr:
  case PDP11::BIT_rr:
  // JMP_r — «jmp @Rn» (E3.13, brind): режим 1, без доп. слова.
  case PDP11::JMP_r:
    return 2;

  // «Сравнение + ветвь» (фикс E2.5): размер псевдо-терминатора —
  // сравнение + слово Bcc (BranchRelaxation ведёт его отсюда).
  case PDP11::BRCC_rr:
  case PDP11::BRCC_ir:
  case PDP11::BRCC_r:
  case PDP11::BRBIT_rr:
  case PDP11::BRBIT_ir:
    return getFusedBrccSizeInBytes(MI.getOpcode());

  case PDP11::MOV_ir:
  case PDP11::ADD_ir:
  case PDP11::SUB_ir:
  case PDP11::BIS_ir:
  case PDP11::BIC_ir:
  case PDP11::CMP_ir:
  case PDP11::BIT_ir:
  // MUL_ir — «mul #imm,Rodd» (E3.7): доп. слово источника.
  case PDP11::MUL_ir:
  // MUL_PAIR_ir — «mul #imm,Reven» (E3.8): доп. слово источника.
  case PDP11::MUL_PAIR_ir:
  // DIV_ir — «div #imm,Reven» (E3.9): доп. слово источника.
  case PDP11::DIV_ir:
  // ASH_ri/ASHC_ri — «ash #amt,R» / «ashc #amt,Rodd» (E3.10): доп. слово
  // счётчика.
  case PDP11::ASH_ri:
  case PDP11::ASHC_ri:
  // ASHC_PAIR_ri — «ashc #amt,Reven» (E3.12): доп. слово счётчика.
  case PDP11::ASHC_PAIR_ri:
  // Подстройка SP пролога/эпилога (E2.4, §7.3): «SUB/ADD #n,SP» —
  // доп. слово у непосредственного источника.
  case PDP11::SUBSP_i:
  case PDP11::ADDSP_i:
  // Дальний безусловный переход (E2.5, §12): JMP_cg — канонический
  // JMP с rel-операндом (режим 67, PC) — доп. слово смещения; JMP_JT —
  // «jmp @tbl(R)» (E3.13, режим 7): доп. слово — символ таблицы.
  case PDP11::JMP_cg:
  case PDP11::JMP_JT:
    return 4;

  // Вызов (E2.6): «JSR PC,приёмник» + доп. слово приёмника. Символ (режим
  // 67) и константа (режим 37) — с доп. словом; регистр (режим 1) — без.
  case PDP11::CALL:
    return MI.getOperand(0).isReg() ? 2 : 4;

  // Память (E2.4): размер по РЕЖИМУ операнда mode — (R) без доп.
  // слова, @#A/X(R) с доп. словом (§6.2, hasExtWord). База-FI —
  // будущий X(SP): режим 6, доп. слово есть всегда, независимо от
  // текущего disp-слота. MOV_im дополнительно несёт доп. слово
  // непосредственного источника (#imm, режим 27): 4/6 байт.
  // Байтовые формы MOVB_rm/mr/im (E3.6) — те же режимы и размеры.
  case PDP11::MOVB_rm:
  case PDP11::MOV_rm:
  case PDP11::MOV_mr:
  case PDP11::MOVB_mr: {
    unsigned ModeIdx =
        (MI.getOpcode() == PDP11::MOV_rm ||
         MI.getOpcode() == PDP11::MOVB_rm) ? 1 : 0;
    const MachineOperand &ModeMO = MI.getOperand(ModeIdx);
    const MachineOperand &BaseMO = MI.getOperand(ModeIdx + 1);
    assert(ModeMO.isImm() && "ожидание: операнд mode — imm (тройка cgmem)");
    // База PC — только синтетические формы (#/@#/rel): у нас @#A
    // (режим 3); прочее (в т.ч. FI → SP) — обычные режимы.
    unsigned RegIdx = (BaseMO.isReg() && BaseMO.getReg() == PDP11::R7)
                          ? PDP11::PCRegIdx
                          : PDP11::SPRegIdx;
    return 2 + (PDP11::hasExtWord(ModeMO.getImm(), RegIdx) ? 2 : 0);
  }
  case PDP11::MOV_im:
  case PDP11::MOVB_im: {
    // Операнды [mode, base, disp, imm]: источник #imm — всегда доп.
    // слово; приёмник-память — по режиму.
    const MachineOperand &ModeMO = MI.getOperand(0);
    const MachineOperand &BaseMO = MI.getOperand(1);
    assert(ModeMO.isImm() && "ожидание: операнд mode — imm (тройка cgmem)");
    unsigned RegIdx = (BaseMO.isReg() && BaseMO.getReg() == PDP11::R7)
                          ? PDP11::PCRegIdx
                          : PDP11::SPRegIdx;
    return 4 + (PDP11::hasExtWord(ModeMO.getImm(), RegIdx) ? 2 : 0);
  }

  default:
    break;
  }

  const MCInstrDesc &Desc = MI.getDesc();
  PDP11::GenOpLayout L = PDP11::getGenOpLayout(PDP11::getFormat(Desc));
  auto ExtWordBytes = [&MI](unsigned Idx) -> unsigned {
    // Тройка GenOp: mode (imm), reg (физический R0..R7), ext.
    if (!MI.getOperand(Idx).isImm() || !MI.getOperand(Idx + 1).isReg())
      return 0; // «несложившийся» операнд — без доп. слова
    return PDP11::hasExtWord(MI.getOperand(Idx).getImm(),
                             PDP11::getRegIndex(MI.getOperand(Idx + 1).getReg()))
               ? 2
               : 0;
  };
  unsigned Size = 2;
  if (L.hasSrc())
    Size += ExtWordBytes(L.SrcIdx);
  if (L.hasDst())
    Size += ExtWordBytes(L.DstIdx);
  return Size;
}

//===----------------------------------------------------------------------===//
// Ветви (§12): BR/Bcc/SOB
//===----------------------------------------------------------------------===//

namespace {

/// Все условные переходы Bcc (§1.3). BR — безусловный, отдельно.
bool isBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:
  case PDP11::BEQ:
  case PDP11::BGE:
  case PDP11::BLT:
  case PDP11::BGT:
  case PDP11::BLE:
  case PDP11::BPL:
  case PDP11::BMI:
  case PDP11::BHI:
  case PDP11::BLOS:
  case PDP11::BVC:
  case PDP11::BVS:
  case PDP11::BCC:
  case PDP11::BCS:
    return true;
  default:
    return false;
  }
}

/// CodeGen-формы условных переходов (Bcc_cg, E2.3): условие — в опкоде.
bool isBccCgOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE_cg:
  case PDP11::BEQ_cg:
  case PDP11::BGE_cg:
  case PDP11::BLT_cg:
  case PDP11::BGT_cg:
  case PDP11::BLE_cg:
  case PDP11::BPL_cg:
  case PDP11::BMI_cg:
  case PDP11::BHI_cg:
  case PDP11::BLOS_cg:
  case PDP11::BVC_cg:
  case PDP11::BVS_cg:
  case PDP11::BCC_cg:
  case PDP11::BCS_cg:
    return true;
  default:
    return false;
  }
}

/// Инвертированный Bcc (§12: пары BEQ/BNE, BGE/BLT, BGT/BLE, BHI/BLOS,
/// BCC/BCS, BPL/BMI, BVC/BVS). 0 — не Bcc. Канонические опкоды.
unsigned getOppositeBccOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE:  return PDP11::BEQ;
  case PDP11::BEQ:  return PDP11::BNE;
  case PDP11::BGE:  return PDP11::BLT;
  case PDP11::BLT:  return PDP11::BGE;
  case PDP11::BGT:  return PDP11::BLE;
  case PDP11::BLE:  return PDP11::BGT;
  case PDP11::BPL:  return PDP11::BMI;
  case PDP11::BMI:  return PDP11::BPL;
  case PDP11::BHI:  return PDP11::BLOS;
  case PDP11::BLOS: return PDP11::BHI;
  case PDP11::BVC:  return PDP11::BVS;
  case PDP11::BVS:  return PDP11::BVC;
  case PDP11::BCC:  return PDP11::BCS;
  case PDP11::BCS:  return PDP11::BCC;
  default:          return 0;
  }
}

/// Инвертированный Bcc — CodeGen-пространство (те же пары §12).
unsigned getOppositeBccCgOpcode(unsigned Opc) {
  switch (Opc) {
  case PDP11::BNE_cg:  return PDP11::BEQ_cg;
  case PDP11::BEQ_cg:  return PDP11::BNE_cg;
  case PDP11::BGE_cg:  return PDP11::BLT_cg;
  case PDP11::BLT_cg:  return PDP11::BGE_cg;
  case PDP11::BGT_cg:  return PDP11::BLE_cg;
  case PDP11::BLE_cg:  return PDP11::BGT_cg;
  case PDP11::BPL_cg:  return PDP11::BMI_cg;
  case PDP11::BMI_cg:  return PDP11::BPL_cg;
  case PDP11::BHI_cg:  return PDP11::BLOS_cg;
  case PDP11::BLOS_cg: return PDP11::BHI_cg;
  case PDP11::BVC_cg:  return PDP11::BVS_cg;
  case PDP11::BVS_cg:  return PDP11::BVC_cg;
  case PDP11::BCC_cg:  return PDP11::BCS_cg;
  case PDP11::BCS_cg:  return PDP11::BCC_cg;
  default:             return 0;
  }
}

/// Ветви, участвующие в анализе (§12): CodeGen-формы (BR_cg/Bcc_cg/
/// JMP_cg и псевдо-терминаторы BRCC_* — селекция E2.3/E2.5, фикс E2.5;
/// SOB_cg — ветвь цикла сдвига, E3.11) и канонические (путь для
/// MC-потребителей; см. решение E2.3 в журнале §20).
/// Косвенные JMP_r/JMP_JT (E3.13) здесь нарочно нет: цель неизвестна —
/// analyzeBranch отвечает «не анализируется» (isUnpredicatedTerminator),
/// BranchRelaxation их не спрашивает (isIndirectBranch).
bool isPDP11BranchOpcode(unsigned Opc) {
  return Opc == PDP11::BR_cg || Opc == PDP11::JMP_cg || isBccCgOpcode(Opc) ||
         isFusedBrccOpcode(Opc) || Opc == PDP11::BR || isBccOpcode(Opc) ||
         Opc == PDP11::SOB || Opc == PDP11::SOB_cg;
}

/// Равенство условий ветви по ЗНАЧЕНИЯМ операндов (регистр/imm/метка;
/// флаги kill/renamable не в счёт — MachineOperand::isIdenticalTo).
bool isSameBranchCond(ArrayRef<MachineOperand> CondA,
                      ArrayRef<MachineOperand> CondB) {
  if (CondA.size() != CondB.size())
    return false;
  for (unsigned I = 0, E = CondA.size(); I != E; ++I)
    if (!CondA[I].isIdenticalTo(CondB[I]))
      return false;
  return true;
}

/// Условие ветви для analyzeBranch/insertBranch: Bcc/Bcc_cg — {опкод};
/// SOB/SOB_cg — {опкод, регистр-счётчик}; псевдо-терминатор «сравнение +
/// ветвь» — {Bcc, форма сравнения, операнды сравнения} (операнды MI: $cc —
/// опкод Bcc_cg, операнды сравнения, метка). Cond[0] — всегда опкод Bcc.
void getBranchCond(const MachineInstr &MI,
                   SmallVectorImpl<MachineOperand> &Cond) {
  unsigned Opc = MI.getOpcode();
  if (Opc == PDP11::SOB || Opc == PDP11::SOB_cg) {
    Cond.push_back(MachineOperand::CreateImm(Opc));
    // регистр-счётчик: операнд 0 у канонического SOB, $src (операнд 1) у
    // SOB_cg — операнд 0 там связанный def
    Cond.push_back(MI.getOperand(Opc == PDP11::SOB_cg ? 1 : 0));
    return;
  }
  if (isBccOpcode(Opc) || isBccCgOpcode(Opc)) {
    Cond.push_back(MachineOperand::CreateImm(Opc));
    return;
  }
  assert(isFusedBrccOpcode(Opc) && "PDP11: getBranchCond — не условная ветвь");
  // $cc (опкод Bcc_cg) и операнды сравнения — все явные операнда, кроме
  // последнего (метки).
  for (unsigned I = 0, E = MI.getNumExplicitOperands() - 1; I != E; ++I)
    Cond.push_back(MI.getOperand(I));
  Cond.insert(Cond.begin() + 1,
              MachineOperand::CreateImm(getFusedCompareOpcode(Opc)));
}

/// Операнд-цель ветви: последний явный у псевдо-терминатора «сравнение +
/// ветвь», операнд 1 у SOB (операнд 0 — регистр-счётчик), операнд 2 у
/// SOB_cg (0 — связанный def счётчика, 1 — $src), иначе операнд 0
/// (BR_cg/Bcc_cg/JMP_cg, канонические BR/Bcc).
const MachineOperand &getBranchTargetOperand(const MachineInstr &MI) {
  if (isFusedBrccOpcode(MI.getOpcode()))
    return MI.getOperand(MI.getNumExplicitOperands() - 1);
  switch (MI.getOpcode()) {
  case PDP11::SOB:
    return MI.getOperand(1);
  case PDP11::SOB_cg:
    return MI.getOperand(2);
  default:
    return MI.getOperand(0);
  }
}

} // end anonymous namespace

bool PDP11InstrInfo::reverseBranchCondition(
    SmallVectorImpl<MachineOperand> &Cond) const {
  assert(!Cond.empty() && Cond[0].isImm() &&
         "Условие PDP-11: imm опкод Bcc/Bcc_cg/SOB [+ reg для SOB]");

  unsigned Opc = static_cast<unsigned>(Cond[0].getImm());
  if (Opc == PDP11::SOB || Opc == PDP11::SOB_cg)
    return true; // SOB необратим (§12); SOB_cg вне диапазона не бывает

  // Инверсия — в ПРОСТРАНСТВЕ опкода условия (§12, решение E2.3):
  // машинные ветви — CodeGen-формы; канонический путь оставлен для
  // MC-потребителей/SOB (журнал §20).
  unsigned Inverse = getOppositeBccCgOpcode(Opc);
  if (!Inverse)
    Inverse = getOppositeBccOpcode(Opc);
  if (!Inverse)
    return true;
  Cond[0].setImm(Inverse);
  return false;
}

bool PDP11InstrInfo::analyzeBranch(MachineBasicBlock &MBB,
                                  MachineBasicBlock *&TBB,
                                  MachineBasicBlock *&FBB,
                                  SmallVectorImpl<MachineOperand> &Cond,
                                  bool AllowModify) const {
  TBB = FBB = nullptr;

  // Снизу вверх по терминаторам. Канонические ветви PDP-11 не помечены
  // флагами isTerminator/isBranch (они описывают MC-форму, см. комментарий
  // к файлу) — распознаём по опкодам; CodeGen-формы несут флаги, но путь
  // единый.
  MachineBasicBlock::iterator I = MBB.end();
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;

    unsigned Opc = I->getOpcode();

    // Косвенный JMP (GenOp-операнд с любым режимом) не разбираем (§12);
    // в списке ниже его нет — вернуть «не analyzable».
    if (Opc == PDP11::JMP)
      return true;

    if (!isPDP11BranchOpcode(Opc)) {
      // Не ветвь: терминатор-не-ветвь (RET, будущие эпилоги) делает блок
      // не analyzable (MSP430-канон: MachineVerifier не требует тогда
      // CFG-консистентности fall-through); обычная инструкция — ветвей
      // ниже нет.
      if (isUnpredicatedTerminator(*I))
        return true;
      break;
    }

    // Цель ветви — getBranchTargetOperand (у псевдо-терминатора
    // «сравнение + ветвь» метка — последний операнд).
    const MachineOperand &TargetMO = getBranchTargetOperand(*I);

    // Безусловная BR/JMP (каноническая или CodeGen-форма). JMP_cg —
    // дальняя замена от BranchRelaxation (insertIndirectBranch), цель
    // та же — операнд-метка MBB (§12).
    if (Opc == PDP11::BR || Opc == PDP11::BR_cg || Opc == PDP11::JMP_cg) {
      if (!AllowModify) {
        TBB = TargetMO.getMBB();
        continue;
      }

      // Удалить всё после BR (мертвый код), сбросить прежний анализ.
      MBB.erase(std::next(I), MBB.end());
      Cond.clear();
      FBB = nullptr;

      // BR на следующий по layout блок — эквивалент fallthrough: убрать.
      if (MBB.isLayoutSuccessor(TargetMO.getMBB())) {
        TBB = nullptr;
        I->eraseFromParent();
        I = MBB.end();
        continue;
      }

      TBB = TargetMO.getMBB();
      continue;
    }

    // Условная (Bcc/SOB/псевдо BRCC). Первая снизу задаёт TBB/Cond;
    // последующие — только те же цель и условие (как у
    // MSP430::analyzeBranch; сравнение у BRCC — часть условия).
    SmallVector<MachineOperand, 4> ThisCond;
    getBranchCond(*I, ThisCond);
    if (Cond.empty()) {
      FBB = TBB;
      TBB = TargetMO.getMBB();
      Cond = std::move(ThisCond);
      continue;
    }

    if (TBB != TargetMO.getMBB() || !isSameBranchCond(Cond, ThisCond))
      return true;
  }

  return false;
}

unsigned PDP11InstrInfo::removeBranch(MachineBasicBlock &MBB,
                                     int *BytesRemoved) const {
  // Удалённые ветви (BranchRelaxation ведёт размеры блоков): размер — по
  // getInstSizeInBytes (Bcc/BR — слово, JMP_cg — 2 слова (rel 67, доп.
  // слово смещения), псевдо BRCC — сравнение + слово).
  MachineBasicBlock::iterator I = MBB.end();
  unsigned Count = 0;
  unsigned RemovedSize = 0;
  while (I != MBB.begin()) {
    --I;
    if (I->isDebugInstr())
      continue;
    if (!isPDP11BranchOpcode(I->getOpcode()))
      break;
    RemovedSize += getInstSizeInBytes(*I);
    I->eraseFromParent();
    I = MBB.end();
    ++Count;
  }
  if (BytesRemoved)
    *BytesRemoved += RemovedSize;
  return Count;
}

unsigned PDP11InstrInfo::insertBranch(MachineBasicBlock &MBB,
                                      MachineBasicBlock *TBB,
                                      MachineBasicBlock *FBB,
                                      ArrayRef<MachineOperand> Cond,
                                      const DebugLoc &DL,
                                      int *BytesAdded) const {
  // Безусловная ветвь не «протекает» (fallthrough) — вставлять BR.
  // BranchRelaxation ведёт размеры блоков: добавленные байты — в
  // *BytesAdded (размер — по getInstSizeInBytes).
  assert(TBB && "insertBranch must not be told to insert a fallthrough");

  if (Cond.empty()) {
    assert(!FBB && "Безусловная ветвь с несколькими приёмниками!");
    // Машинные ветви — CodeGen-формы (решение E2.3, журнал §20):
    // BR_cg с операндом-меткой MBB; канонические в MI не эмитятся.
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR_cg)).addMBB(TBB);
    if (BytesAdded)
      *BytesAdded += 2;
    return 1;
  }

  assert(Cond[0].isImm() && "Условие PDP-11: imm опкод [+ reg]");

  MachineInstr *CondMI = nullptr;

  // SOB: условие {опкод, регистр-счётчик} (флаги регистра сохраняются
  // копией операнда). SOB_cg: три операнда явно — дескриптор несёт def
  // (связка «$src = $dst»: счётчик и читается, и пишется).
  if (static_cast<unsigned>(Cond[0].getImm()) == PDP11::SOB_cg) {
    assert(Cond.size() == 2 && "SOB: условие = {опкод, регистр}");
    CondMI = BuildMI(MBB, MBB.end(), DL, get(PDP11::SOB_cg))
                 .addReg(Cond[1].getReg(), RegState::Define)
                 .addReg(Cond[1].getReg(), getKillRegState(Cond[1].isKill()))
                 .addMBB(TBB);
  } else if (static_cast<unsigned>(Cond[0].getImm()) == PDP11::SOB) {
    assert(Cond.size() == 2 && "SOB: условие = {опкод, регистр}");
    CondMI =
        BuildMI(MBB, MBB.end(), DL, get(PDP11::SOB)).add(Cond[1]).addMBB(TBB);
  } else if (Cond.size() == 1) {
    // Bcc: условие {опкод} — канонический или CodeGen (обратная инверсия
    // происходит в том же пространстве, см. reverseBranchCondition).
    assert((isBccOpcode(static_cast<unsigned>(Cond[0].getImm())) ||
            isBccCgOpcode(static_cast<unsigned>(Cond[0].getImm()))) &&
           "Условие Bcc = один опкод");
    CondMI = BuildMI(MBB, MBB.end(), DL,
                     get(static_cast<unsigned>(Cond[0].getImm())))
                 .addMBB(TBB);
  } else {
    // Псевдо-терминатор «сравнение + ветвь» (фикс E2.5): условие
    // {Bcc, форма сравнения, операнды сравнения} — ветвь пересобирается
    // ВМЕСТЕ со сравнением (Cond — из analyzeBranch этого же блока:
    // регистры операндов сравнения здесь ещё живы). Операнды MI: $cc —
    // опкод Bcc_cg, операнды сравнения, метка.
    assert(Cond[1].isImm() && Cond.size() >= 3 &&
           isBccCgOpcode(static_cast<unsigned>(Cond[0].getImm())) &&
           "Условие BRCC = {Bcc, форма сравнения, операнды}");
    // Операнды MI: Cond[0] ($cc) и Cond[2..] (операнды сравнения); Cond[1]
    // — форма сравнения — выбрал опкод и в MI не входит.
    MachineInstrBuilder MIB =
        BuildMI(MBB, MBB.end(), DL, get(getFusedBrccOpcode(Cond[1].getImm())))
            .add(Cond[0]);
    for (unsigned I = 2; I < Cond.size(); ++I)
      MIB.add(Cond[I]);
    CondMI = MIB.addMBB(TBB);
  }

  unsigned AddedSize = getInstSizeInBytes(*CondMI);
  unsigned Count = 1;

  // Двусторонняя ветвь: за условной следует BR на альтернативную цель.
  if (FBB) {
    BuildMI(MBB, MBB.end(), DL, get(PDP11::BR_cg)).addMBB(FBB);
    ++Count;
    AddedSize += 2;
  }
  if (BytesAdded)
    *BytesAdded += AddedSize;
  return Count;
}

//===----------------------------------------------------------------------===//
// Интерфейс штатного BranchRelaxation (§12, E2.5)
//===----------------------------------------------------------------------===//

bool PDP11InstrInfo::isBranchOffsetInRange(unsigned BranchOpc,
                                           int64_t BrOffset) const {
  // Дальний безусловный (вставка fixupUnconditionalBranch) и будущие
  // канонические потребители: rel 67 — слово со знаком, хватает на
  // любую функцию ≤64К.
  if (BranchOpc == PDP11::JMP_cg || BranchOpc == PDP11::JMP)
    return true;
  // SOB/SOB_cg — 0..63 слова НАЗАД от PC+2 (§1.3): NN = (P + 2 − S)/2,
  // S − P ∈ [−124, +2] (S — цель, P — начало команды; BrOffset проход
  // меряет от начала). Условие SOB необратимо, штатная релаксация его не
  // чинит — поэтому диапазон проверяется ТОЧНО, а SOB_cg строит только
  // PDP11FormSOB и только в диапазоне (вне его остаётся «dec; tst; bne»).
  if (BranchOpc == PDP11::SOB || BranchOpc == PDP11::SOB_cg)
    return BrOffset >= -124 && BrOffset <= 2;

  // Псевдо-терминатор «сравнение + ветвь» (фикс E2.5): BrOffset проход
  // меряет от НАЧАЛА псевдо, а Bcc — в его конце: вычесть размер
  // сравнения (2 слова у BRCC_ir/BRBIT_ir, 1 у остальных).
  if (isFusedBrccOpcode(BranchOpc))
    return isIntN(8, (BrOffset - getFusedBrccSizeInBytes(BranchOpc)) / 2);

  // BR/Bcc: смещение 8 бит со знаком в СЛОВАХ от PC+2 (§1.3): цель =
  // начало ветви + 2 + 2×offset, offset ∈ [−128, +127] → дистанция
  // (цель − начало ветви, BrOffset от прохода) ∈ [−254, +256] байт.
  // Чётность гарантирована (выравнивание функций 2, размеры §6.2
  // чётные) — деление точное.
  assert((BranchOpc == PDP11::BR_cg || BranchOpc == PDP11::BR ||
          isBccCgOpcode(BranchOpc) || isBccOpcode(BranchOpc)) &&
         "PDP11: isBranchOffsetInRange — неизвестная ветвь");
  return isIntN(8, (BrOffset - 2) / 2);
}

MachineBasicBlock *
PDP11InstrInfo::getBranchDestBlock(const MachineInstr &MI) const {
  // Цель — последний явный операнд у псевдо-терминатора «сравнение +
  // ветвь», операнд 1 у SOB (операнд 0 — регистр-счётчик), у остальных — 0.
  return getBranchTargetOperand(MI).getMBB();
}

void PDP11InstrInfo::insertIndirectBranch(
    MachineBasicBlock &MBB, MachineBasicBlock &NewDestBB,
    MachineBasicBlock &RestoreBB, const DebugLoc &DL, int64_t BrOffset,
    RegScavenger *RS) const {
  // Вставляется ПРЯМАЯ ветвь, несмотря на имя (BranchRelaxation::
  // fixupUnconditionalBranch; комментарий-канон AVR): JMP_cg на метку
  // NewDestBB — rel 67 (§12; в PIC тоже PC-relative). Регистры не
  // нужны — RestoreBB остаётся пустым и стирается проходом.
  BuildMI(&MBB, DL, get(PDP11::JMP_cg)).addMBB(&NewDestBB);
}

bool PDP11InstrInfo::expandCompareBranch(MachineInstr &MI) const {
  unsigned Opc = MI.getOpcode();
  if (!isFusedBrccOpcode(Opc))
    return false;

  MachineBasicBlock &MBB = *MI.getParent();
  const DebugLoc DL = MI.getDebugLoc();
  const unsigned NumExplicit = MI.getNumExplicitOperands();
  const unsigned BccOpc = MI.getOperand(0).getImm();
  assert(isBccCgOpcode(BccOpc) && "PDP11: $cc псевдо BRCC — опкод Bcc_cg");

  // Сравнение: операнды $1..$N-2 («источник, приёмник») — вместе с их
  // kill-флагами; затем Bcc на метку $N-1. Между ними уже ничто не
  // вставляется: это последний проход, трогающий инструкции.
  MachineInstrBuilder Cmp =
      BuildMI(MBB, MI, DL, get(getFusedCompareOpcode(Opc)));
  for (unsigned I = 1; I + 1 < NumExplicit; ++I)
    Cmp.add(MI.getOperand(I));
  BuildMI(MBB, MI, DL, get(BccOpc))
      .addMBB(MI.getOperand(NumExplicit - 1).getMBB());
  MI.eraseFromParent();
  return true;
}
