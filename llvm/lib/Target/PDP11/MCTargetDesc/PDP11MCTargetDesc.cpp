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
  bool evaluateBranch(const MCInst &Inst, uint64_t Addr, uint64_t Size,
                      uint64_t &Target) const override {
    const MCInstrDesc &Desc = Info->get(Inst.getOpcode());
    if (static_cast<PDP11::Format>(Desc.TSFlags & 0xf) != PDP11::FmtBr)
      return false;
    const MCOperand &Op = Inst.getOperand(0);
    if (!Op.isExpr())
      return false;
    if (const auto *CE = dyn_cast<MCConstantExpr>(Op.getExpr())) {
      Target = CE->getValue();
      return true;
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
