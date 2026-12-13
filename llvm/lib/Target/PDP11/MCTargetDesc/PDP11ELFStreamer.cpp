//===-- PDP11ELFStreamer.cpp - Целевой ELF-стример PDP-11 -------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Устанавливает биты e_flags ELF-заголовка по feature'ам модуля
// (PDP11.md §3.2):
//   EF_PDP11_EIS/FIS/MXPS/MUL/VM1 — какие расширения использует файл.
// Линковщик (lld, этап E7) объединяет флаги нескольких объектов по OR.
//
//===----------------------------------------------------------------------===//

#include "PDP11MCTargetDesc.h"
#include "llvm/BinaryFormat/ELF.h"
#include "llvm/MC/MCELFObjectWriter.h"
#include "llvm/MC/MCELFStreamer.h"
#include "llvm/MC/MCObjectWriter.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

// Feature-константы (PDP11::FeatureEIS и т.п.) из TableGen.
#define GET_SUBTARGETINFO_ENUM
#include "PDP11GenSubtargetInfo.inc"

namespace {

class PDP11TargetELFStreamer : public MCTargetStreamer {
public:
  PDP11TargetELFStreamer(MCStreamer &S, const MCSubtargetInfo &STI)
      : MCTargetStreamer(S) {
    // e_flags — биты используемых расширений (PDP11.md §3.2).
    // feature-константы PDP11::FeatureX берутся из сгенерированного
    // enum (PDP11GenSubtargetInfo.inc, GET_SUBTARGETINFO_HEADER).
    unsigned Flags = 0;
    if (STI.hasFeature(PDP11::FeatureEIS))
      Flags |= ELF::EF_PDP11_EIS;
    if (STI.hasFeature(PDP11::FeatureFIS))
      Flags |= ELF::EF_PDP11_FIS;
    if (STI.hasFeature(PDP11::FeatureMXPS))
      Flags |= ELF::EF_PDP11_MXPS;
    if (STI.hasFeature(PDP11::FeatureMUL))
      Flags |= ELF::EF_PDP11_MUL;
    if (STI.hasFeature(PDP11::FeatureVM1))
      Flags |= ELF::EF_PDP11_VM1;

    static_cast<MCELFStreamer &>(Streamer).getWriter().setELFHeaderEFlags(Flags);
  }
};

} // namespace

MCTargetStreamer *
llvm::createPDP11ObjectTargetStreamer(MCStreamer &S,
                                      const MCSubtargetInfo &STI) {
  return new PDP11TargetELFStreamer(S, STI);
}
