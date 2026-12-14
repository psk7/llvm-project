//===-- PDP11MCTargetDesc.h - Описание MC для PDP-11 --------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Объявления фабрик MC-компонентов цели PDP-11. Все регистрируются в
// LLVMInitializePDP11TargetMC (PDP11MCTargetDesc.cpp) и вызываются
// инфраструктурой через TargetRegistry.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCTARGETDESC_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCTARGETDESC_H

#include "llvm/MC/MCRegisterInfo.h"
#include <cstdint>

namespace llvm {

class MCAsmBackend;
class MCCodeEmitter;
class MCContext;
class MCInstrInfo;
class MCObjectTargetWriter;
class MCRegisterInfo;
class MCStreamer;
class MCSubtargetInfo;
class MCTargetOptions;
class MCTargetStreamer;
class Target;

/// Внешняя функция регистрации MC-компонентов (вызывается из Targets.def,
// см. InitializeAllTargetMCs).
extern "C" LLVM_EXTERNAL_VISIBILITY void LLVMInitializePDP11TargetMC();

/// Фабрики (используются только внутри PDP11MCTargetDesc.cpp и тестов).
MCCodeEmitter *createPDP11MCCodeEmitter(const MCInstrInfo &II, MCContext &Ctx);

MCAsmBackend *createPDP11AsmBackend(const Target &T, const MCSubtargetInfo &STI,
                                    const MCRegisterInfo &MRI,
                                    const MCTargetOptions &Options);

MCObjectTargetWriter *
createPDP11ELFObjectWriter(uint32_t OSABI, uint16_t EMachine);

/// Целевой стример: устанавливает e_flags ELF-заголовка по feature'ам
/// (EF_PDP11_EIS/FIS/MXPS/MUL/VM1, PDP11.md §3.2).
MCTargetStreamer *createPDP11ObjectTargetStreamer(MCStreamer &S,
                                                   const MCSubtargetInfo &STI);

} // end namespace llvm

// Определения кодов регистров PDP-11 из TableGen (генерированный файл
// сам открывает namespace llvm::PDP11 — включать на глобальной области).
// Коды инструкций и feature-битов потребители подключают прямым
// включением (GET_INSTRINFO_ENUM / GET_SUBTARGETINFO_ENUM) по месту
// использования — как на этапе E1; дублировать enum здесь нельзя.
#define GET_REGINFO_ENUM
#include "PDP11GenRegisterInfo.inc"

// Декларация отладочного верификатора предикатов PDP11_MC::
// verifyInstructionPredicates (определение — в PDP11MCTargetDesc.cpp).
// Нужна CodeGen-слою: PDP11AsmPrinter.cpp (образец — MSP430MCTargetDesc.h).
#define GET_INSTRINFO_MC_HELPER_DECLS
#include "PDP11GenInstrInfo.inc"

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCTARGETDESC_H
