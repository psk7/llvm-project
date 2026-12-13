//===-- PDP11ELFObjectWriter.h - ELF-записыватель PDP-11 ---------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11ELFOBJECTWRITER_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11ELFOBJECTWRITER_H

#include "llvm/MC/MCELFObjectWriter.h"
#include <cstdint>

namespace llvm {

/// Целевой писатель ELF-объектов PDP-11: отображение фиксаций ассемблера
/// в релокации R_PDP11_* (PDP11.md §3.2, §6.5). Машина — EM_PDP11 = 65;
/// релокации записываются в формате RELA (с явным addend).
class PDP11ELFObjectWriter : public MCELFObjectTargetWriter {
public:
  PDP11ELFObjectWriter(uint8_t OSABI, uint16_t EMachine)
      : MCELFObjectTargetWriter(/*Is64Bit=*/false, OSABI, EMachine,
                                /*HasRelocationAddend=*/true) {}

  unsigned getRelocType(const MCFixup &Fixup, const MCValue &Target,
                        bool IsPCRel) const override;
};

MCObjectTargetWriter *createPDP11ELFObjectWriter(uint32_t OSABI,
                                                 uint16_t EMachine);
std::unique_ptr<MCObjectTargetWriter>
createPDP11ELFObjectWriterPtr(uint32_t OSABI, uint16_t EMachine);

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11ELFOBJECTWRITER_H
