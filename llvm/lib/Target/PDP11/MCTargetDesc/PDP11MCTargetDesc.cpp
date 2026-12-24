//===-- PDP11MCTargetDesc.cpp - Описание MC для PDP-11 ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Регистрация MC-компонентов цели PDP-11 (этап E1, PDP11.md §4/§6):
//   MCAsmInfo, MCInstrInfo, MCRegisterInfo, MCSubtargetInfo, InstPrinter,
//   CodeEmitter, AsmBackend (+ELFObjectWriter), ELF-стример, MCInstrAnalysis.
//
// Ассемблер (AsmParser) и дизассемблер регистрируются в своих
// подкаталогах через LLVMInitializePDP11AsmParser/Disassembler
// (вызываются InitializeAllAsmParsers/Disassemblers).
//
//===----------------------------------------------------------------------===//

#include "PDP11MCTargetDesc.h"
#include "PDP11BaseInfo.h"
#include "PDP11MCChecks.h"
#include "PDP11ELFObjectWriter.h"
#include "PDP11InstPrinter.h"
#include "PDP11MCAsmInfo.h"
#include "TargetInfo/PDP11TargetInfo.h"

#include "llvm/BinaryFormat/ELF.h"
#include "llvm/MC/MCAsmBackend.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/MC/MCCodeEmitter.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCInstrAnalysis.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"

using namespace llvm;

// Enum feature-битов (FeatureMUL и т.п.) — нужен верификатором предикатов
// из PDP11GenInstrInfo.inc (ENABLE_INSTR_PREDICATE_VERIFIER).
#define GET_SUBTARGETINFO_ENUM
#include "PDP11GenSubtargetInfo.inc"

#define GET_INSTRINFO_MC_DESC
#define ENABLE_INSTR_PREDICATE_VERIFIER
#include "PDP11GenInstrInfo.inc"

// Коды инструкций (PDP11::JMP, PDP11::JSR, …) — нужны предикату
// модель-зависимых форм PDP11MCChecks (§1.4 п.3, §9.3 п.3).
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

#define GET_SUBTARGETINFO_MC_DESC
#include "PDP11GenSubtargetInfo.inc"

#define GET_REGINFO_MC_DESC
#include "PDP11GenRegisterInfo.inc"

//===----------------------------------------------------------------------===//
// Хелперы PDP11BaseInfo (нужен сгенерированный enum регистров)
//===----------------------------------------------------------------------===//

/// Номер регистра (0..7) по физическому регистру.
/// Регистры PDP11::R0..R7 по порядку enum'а соответствуют HWEncoding 0..7
/// (см. PDP11RegisterInfo.td); проверка диапазона — assert.
unsigned PDP11::getRegIndex(MCRegister PhysReg) {
  assert((PhysReg >= PDP11::R0 && PhysReg <= PDP11::R7) &&
         "Ожидался один из регистров R0..R7/SP/PC");
  return PhysReg - PDP11::R0;
}

/// Размер инструкции в байтах: 2 + 2 за каждое доп. слово GenOp (§6.2).
/// Используется дизассемблером (корректировка Size после декодирования)
/// и будет использоваться BranchRelaxation (этап E2+).
unsigned PDP11::getInstSizeInBytes(const MCInst &MI, const MCInstrDesc &Desc) {
  Format F = static_cast<Format>(Desc.TSFlags & 0xf);
  GenOpLayout L = getGenOpLayout(F);
  unsigned Size = 2;
  // Проверяем оба GenOp на наличие доп. слова.
  if (L.hasSrc() && PDP11::hasExtWord(MI.getOperand(L.SrcIdx).getImm(),
                                      getRegIndex(MI.getOperand(L.SrcIdx + 1).getReg())))
    Size += 2;
  if (L.hasDst() && PDP11::hasExtWord(MI.getOperand(L.DstIdx).getImm(),
                                      getRegIndex(MI.getOperand(L.DstIdx + 1).getReg())))
    Size += 2;
  return Size;
}

//===----------------------------------------------------------------------===//
// Модель-зависимые формы (PDP11.md §1.4 п.3; журнал решений §9.3 п.3)
//===----------------------------------------------------------------------===//

/// Предикат модель-зависимых комбинаций операндов: результат
/// различается между моделями PDP-11, для ВМ1 не подтверждён.
/// Формы (а)–(д) ассемблер принимает с предупреждением, (е) —
/// ошибка; CodeGen не порождает ни одну из них (§9.3).
unsigned PDP11MCChecks::findModelDependent(
    const MCInst &MI, const MCInstrDesc &Desc,
    SmallVectorImpl<PDP11MCChecks::ModelDepFind> &Finds) {
  using namespace PDP11;
  const unsigned Opcode = MI.getOpcode();
  const Format F = getFormat(Desc);
  const GenOpLayout L = getGenOpLayout(F);
  unsigned Mask = MD_None;

  // Режим/база GenOp-операнда (тройка MCOperand: mode, reg, ext).
  auto Mode = [&MI](unsigned Idx) {
    return static_cast<unsigned>(MI.getOperand(Idx).getImm());
  };
  auto RegIdx = [&MI](unsigned Idx) {
    return getRegIndex(MI.getOperand(Idx + 1).getReg());
  };
  // Режимы 2–5: автоинкремент/автодекремент (прямой и косвенный).
  auto isAuto = [](unsigned M) {
    return M == encodeMode(AM_AI) || M == encodeMode(AM_AID) ||
           M == encodeMode(AM_AD) || M == encodeMode(AM_ADD);
  };
  // «Настоящий» автоинкремент/автодекремент: режимы 2–5, КРОМЕ форм
  // «#»/«@#» (режимы 2/3 с PC) — их исключает уже (д), и в (а)/(б)/(г)
  // они обычные псевдоформы (константа/абсолютный адрес), а не
  // авто± с побочным эффектом (пример «MOV PC,@#A» в §1.4 п.3
  // отнесён только к (в)).
  auto isAutoReal = [&](unsigned M, unsigned R) {
    if (!isAuto(M))
      return false;
    return !(R == PCRegIdx &&
             (M == encodeMode(AM_AI) || M == encodeMode(AM_AID)));
  };
  // Порядковый номер операнда в исходной строке (для позиции
  // диагностики): у двухоперандных источник — 0, приёмник — 1;
  // у JSR/XOR GenOp — второй (после ведущего регистра), у EIS
  // (MUL/DIV/ASH(C), текст «mul src,R») — первый; у однооперандных —
  // первый.
  auto ordinal = [&](unsigned GenIdx) -> unsigned {
    if (F == Fmt1)
      return GenIdx == L.SrcIdx ? 0 : 1;
    if (F == FmtJSR || F == FmtXOR)
      return 1;
    if (F == FmtEIS)
      return 0;
    return 0;
  };
  // Не более одного срабатывания на форму: первая позиция важнее.
  auto note = [&](ModelDepCase C, unsigned R, unsigned Ord) {
    if (Mask & C)
      return;
    Mask |= C;
    Finds.push_back({C, R, Ord});
  };

  // (д) -(PC) / @-(PC): автоинкремент/автодекремент с PC. Режимы 2/3
  // с PC — формы «#»/«@#» — разрешены (§1.4 п.3).
  if (L.hasSrc()) {
    unsigned M = Mode(L.SrcIdx), R = RegIdx(L.SrcIdx);
    if ((M == encodeMode(AM_AD) || M == encodeMode(AM_ADD)) &&
        R == PCRegIdx)
      note(MD_PCAuto, R, ordinal(L.SrcIdx));
  }
  if (L.hasDst()) {
    unsigned M = Mode(L.DstIdx), R = RegIdx(L.DstIdx);
    if ((M == encodeMode(AM_AD) || M == encodeMode(AM_ADD)) &&
        R == PCRegIdx)
      note(MD_PCAuto, R, ordinal(L.DstIdx));
  }

  // (а) база Rn авто±операнда упомянута в другом операнде той же
  // команды в любом режиме (только двухоперандные).
  if (F == Fmt1 && L.hasSrc() && L.hasDst()) {
    unsigned SM = Mode(L.SrcIdx), SR = RegIdx(L.SrcIdx);
    unsigned DM = Mode(L.DstIdx), DR = RegIdx(L.DstIdx);
    if (isAutoReal(SM, SR) && DR == SR)
      note(MD_AutoBaseMention, SR, 0);
    if (isAutoReal(DM, DR) && SR == DR)
      note(MD_AutoBaseMention, DR, 1);
  }

  // (б) ведущий регистр JSR/XOR/MUL/DIV/ASH(C) (для команд с парой —
  // оба регистра пары) совпадает с базой авто±операнда. SOB здесь не
  // проверяется: цель SOB — смещение, базы не имеет (см. PDP11MCChecks.h).
  switch (Opcode) {
  case JSR:
  case XOR:
  case MUL:
  case DIV:
  case ASH:
  case ASHC: {
    unsigned GenIdx = L.hasSrc() ? L.SrcIdx : L.DstIdx;
    unsigned M = Mode(GenIdx), BR = RegIdx(GenIdx);
    if (!isAutoReal(M, BR))
      break;
    unsigned CR = getRegIndex(MI.getOperand(0).getReg());
    // Регистровая пара — только у MUL/DIV/ASHC и только с чётным
    // ведущим регистром (R:R+1); ASH работает с одиночным регистром.
    bool HasPair = (Opcode == MUL || Opcode == DIV || Opcode == ASHC) &&
                   (CR % 2) == 0;
    // Ведущий регистр в тексте: JSR/XOR — первый операнд (0), EIS
    // («mul src,R») — второй (1).
    if (CR == BR || (HasPair && BR == CR + 1))
      note(MD_RegBaseClash, CR, F == FmtEIS ? 1 : 0);
    break;
  }
  default:
    break;
  }

  // (в) SP/PC как источник (режим 0) при приёмнике, использующем тот
  // же регистр с побочным эффектом, или с доп. словом (любая база).
  if (F == Fmt1 && L.hasSrc() && L.hasDst()) {
    unsigned SM = Mode(L.SrcIdx), SR = RegIdx(L.SrcIdx);
    if (SM == encodeMode(AM_Rn) && (SR == SPRegIdx || SR == PCRegIdx)) {
      unsigned DM = Mode(L.DstIdx), DR = RegIdx(L.DstIdx);
      if ((isAutoReal(DM, DR) && DR == SR) || hasExtWord(DM, DR))
        note(MD_SrcSPPCDstComplex, SR, 0);
    }
  }

  // (г) JMP (R)+ / JMP @(R)+ / JSR R,(R)+ (для JSR в §1.4 п.3 назван
  // только прямой автоинкремент).
  if (Opcode == JMP && L.hasDst()) {
    unsigned M = Mode(L.DstIdx), R = RegIdx(L.DstIdx);
    if (isAutoReal(M, R) &&
        (M == encodeMode(AM_AI) || M == encodeMode(AM_AID)))
      note(MD_BrAutoInc, R, 0);
  }
  if (Opcode == JSR && L.hasDst()) {
    unsigned M = Mode(L.DstIdx), R = RegIdx(L.DstIdx);
    if (isAutoReal(M, R) && M == encodeMode(AM_AI))
      note(MD_BrAutoInc, R, 1);
  }

  // (е) JMP Rn / JSR R,Rn (режим 0) — аварийное прерывание.
  if (Opcode == JMP && L.hasDst() && Mode(L.DstIdx) == encodeMode(AM_Rn))
    note(MD_RegBranch, RegIdx(L.DstIdx), 0);
  if (Opcode == JSR && L.hasDst() && Mode(L.DstIdx) == encodeMode(AM_Rn))
    note(MD_RegBranch, RegIdx(L.DstIdx), 1);

  return Mask;
}

//===----------------------------------------------------------------------===//
// Фабрики MC-компонентов
//===----------------------------------------------------------------------===//

static MCInstrInfo *createPDP11MCInstrInfo() {
  MCInstrInfo *X = new MCInstrInfo();
  InitPDP11MCInstrInfo(X);
  return X;
}

static MCRegisterInfo *createPDP11MCRegisterInfo(const Triple &TT) {
  MCRegisterInfo *X = new MCRegisterInfo();
  // PC — указатель инструкции (используется DWARF/CFI по умолчанию).
  InitPDP11MCRegisterInfo(X, PDP11::R7);
  return X;
}

static MCAsmInfo *createPDP11MCAsmInfo(const MCRegisterInfo &MRI,
                                       const Triple &TT,
                                       const MCTargetOptions &Options) {
  return new PDP11MCAsmInfo(TT, Options);
}

static MCSubtargetInfo *
createPDP11MCSubtargetInfo(const Triple &TT, StringRef CPU, StringRef FS) {
  return createPDP11MCSubtargetInfoImpl(TT, CPU, /*TuneCPU*/ CPU, FS);
}

static MCInstPrinter *createPDP11MCInstPrinter(const Triple &T,
                                               unsigned SyntaxVariant,
                                               const MCAsmInfo &MAI,
                                               const MCInstrInfo &MII,
                                               const MCRegisterInfo &MRI) {
  if (SyntaxVariant == 0)
    return new PDP11InstPrinter(MAI, MII, MRI);
  return nullptr;
}

// Примечание: ELF-стример создаётся общим механизмом MC; от цели требуется
// только ObjectTargetStreamer (PDP11ELFStreamer.cpp — установка e_flags),
// зарегистрированный ниже через RegisterObjectTargetStreamer.

//===----------------------------------------------------------------------===//
// MCInstrAnalysis: вычисление цели переходов для llvm-objdump/LLDB (§6.4)
//===----------------------------------------------------------------------===//

namespace {

class PDP11MCInstrAnalysis : public MCInstrAnalysis {
public:
  explicit PDP11MCInstrAnalysis(const MCInstrInfo *Info)
      : MCInstrAnalysis(Info) {}

  /// Цель Bcc/BR: PC+2 + 2*смещение (со знаком, биты 7-0).
  /// Работает с дизассемблированными инструкциями (DecodeBrTarget
  /// превращает смещение в MCConstantExpr(адрес цели)).
  /// Дополнительно (E2.5): JMP с rel/@#-операндом (Fmt2, GenOp
  /// mode=6|reg=7 / mode=3|reg=7) — дизассемблер уже сворачивает
  /// цель в MCConstantExpr(абсолютный адрес); цель дальних ветвей
  /// BranchRelaxation (JMP_cg → «jmp .LBB») аннотируется objdump'ом.
  bool evaluateBranch(const MCInst &Inst, uint64_t Addr, uint64_t Size,
                      uint64_t &Target) const override {
    const MCInstrDesc &Desc = Info->get(Inst.getOpcode());
    PDP11::Format F = static_cast<PDP11::Format>(Desc.TSFlags & 0xf);
    if (F == PDP11::FmtBr) {
      const MCOperand &Op = Inst.getOperand(0);
      if (!Op.isExpr())
        return false;
      if (const auto *CE = dyn_cast<MCConstantExpr>(Op.getExpr())) {
        Target = CE->getValue();
        return true;
      }
      return false;
    }
    if (F == PDP11::Fmt2 && Inst.getOpcode() == PDP11::JMP &&
        Inst.getNumOperands() == 3 && Inst.getOperand(0).isImm() &&
        Inst.getOperand(1).isReg()) {
      // GenOp (mode, reg, ext): цель — только формы через PC:
      // rel (6,R7) и абсолютная @# (3,R7); ext — константа-цель.
      unsigned Mode = Inst.getOperand(0).getImm();
      if (Inst.getOperand(1).getReg() != PDP11::R7 ||
          (Mode != PDP11::AM_IX && Mode != PDP11::AM_Abs))
        return false;
      const MCOperand &Ext = Inst.getOperand(2);
      if (!Ext.isExpr())
        return false;
      if (const auto *CE = dyn_cast<MCConstantExpr>(Ext.getExpr())) {
        Target = CE->getValue();
        return true;
      }
    }
    return false;
  }
};

} // namespace

static MCInstrAnalysis *createPDP11MCInstrAnalysis(const MCInstrInfo *Info) {
  return new PDP11MCInstrAnalysis(Info);
}

//===----------------------------------------------------------------------===//
// Регистрация
//===----------------------------------------------------------------------===//

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void
LLVMInitializePDP11TargetMC() {
  Target &T = getThePDP11Target();

  TargetRegistry::RegisterMCAsmInfo(T, createPDP11MCAsmInfo);
  TargetRegistry::RegisterMCInstrInfo(T, createPDP11MCInstrInfo);
  TargetRegistry::RegisterMCRegInfo(T, createPDP11MCRegisterInfo);
  TargetRegistry::RegisterMCSubtargetInfo(T, createPDP11MCSubtargetInfo);
  TargetRegistry::RegisterMCInstPrinter(T, createPDP11MCInstPrinter);
  TargetRegistry::RegisterMCCodeEmitter(T, createPDP11MCCodeEmitter);
  TargetRegistry::RegisterMCAsmBackend(T, createPDP11AsmBackend);
  TargetRegistry::RegisterObjectTargetStreamer(
      T, llvm::createPDP11ObjectTargetStreamer);
  TargetRegistry::RegisterMCInstrAnalysis(T, createPDP11MCInstrAnalysis);
}
