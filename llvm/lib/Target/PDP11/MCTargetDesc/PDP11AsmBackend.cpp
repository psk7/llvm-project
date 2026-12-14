//===-- PDP11AsmBackend.cpp - Бэкенд ассемблера PDP-11 -----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Фиксации и релаксация (PDP11.md §6.5):
//
//  * applyFixup/adjustFixupValue — вычисление значений по видам фиксаций.
//    Во входном Value уже вычтено P (для PCRel): осталось учесть «PC после
//    слова» (+2) и деление на 2 для переходов.
//
//  * Релаксация дальних переходов:
//      Bcc far  ->  B!cc .+6 ; JMP target   (псевдо BRCC_FAR, §6.5);
//      BR  far  ->  JMP target              (обычная инструкция, 4 байта).
//    SOB за пределы диапазона — ошибка (§3.2: SOB только внутри секции).
//
//  * writeNopData — NOP 000240 (2 байта).
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11BaseInfo.h"
#include "MCTargetDesc/PDP11ELFObjectWriter.h"
#include "MCTargetDesc/PDP11FixupKinds.h"
#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "llvm/ADT/APInt.h"
#include "llvm/BinaryFormat/ELF.h"
#include "llvm/MC/MCAsmBackend.h"
#include "llvm/MC/MCAssembler.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCELFObjectWriter.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCObjectWriter.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/MC/MCSymbol.h"
#include "llvm/MC/MCTargetOptions.h"
#include "llvm/MC/MCValue.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Casting.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

using namespace llvm;

// Коды инструкций PDP-11 из TableGen (enum BR, BNE, …) — для релаксации.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

namespace {

class PDP11AsmBackend : public MCAsmBackend {
  uint8_t OSABI;

  /// Доведение значения фиксации до битового шаблона; Value уже учитывает
  /// P для PCRel-фиксаций (вычитание делает общий механизм).
  uint64_t adjustFixupValue(const MCFixup &Fixup, uint64_t Value,
                            bool IsResolved, MCContext &Ctx) const;

public:
  PDP11AsmBackend(const MCSubtargetInfo &STI, uint8_t OSABI)
      : MCAsmBackend(llvm::endianness::little), OSABI(OSABI) {}
  ~PDP11AsmBackend() override = default;

  std::unique_ptr<MCObjectTargetWriter>
  createObjectTargetWriter() const override {
    // EM_PDP11 = 65 — официальный номер машины (ELF.h).
    return createPDP11ELFObjectWriterPtr(OSABI, ELF::EM_PDP11);
  }

  MCFixupKindInfo getFixupKindInfo(MCFixupKind Kind) const override;

  void applyFixup(const MCFragment &F, const MCFixup &Fixup,
                  const MCValue &Target, uint8_t *Data, uint64_t Value,
                  bool IsResolved) override;

  /// Резолв PC-относительных фиксаций с чистой константой на месте
  /// (аналог хука ARM): штатный вычислитель PCRel резолвит только
  /// фиксации с Add-символом, константа уходила в релокацию на
  /// секцию с некорректным аддендом.
  std::optional<bool> evaluateFixup(const MCFragment &F, MCFixup &Fixup,
                                    MCValue &Target, uint64_t &Value) override;

  /// Релаксация нужна только переходам (FmtBr): дальние цели
  /// разворачиваются в B!cc+JMP / JMP.
  bool mayNeedRelaxation(unsigned Opcode, ArrayRef<MCOperand> Operands,
                         const MCSubtargetInfo &STI) const override;

  /// Выход смещения Bcc за 8-битный диапазон? (современный API,
  /// по образцу M68kAsmBackend).
  bool fixupNeedsRelaxationAdvanced(const MCFragment &F, const MCFixup &Fixup,
                                    const MCValue &Target,
                                    uint64_t UnsignedValue,
                                    bool Resolved) const override;

  /// Разворачивание: Bcc -> BRCC_FAR (B!cc .+6; JMP target), BR -> JMP.
  void relaxInstruction(MCInst &Inst, const MCSubtargetInfo &STI) const override;

  bool writeNopData(raw_ostream &OS, uint64_t Count,
                    const MCSubtargetInfo *STI) const override;
};

} // namespace

//===----------------------------------------------------------------------===//
// Таблица видов фиксаций (порядок — как в enum PDP11::Fixups)
//===----------------------------------------------------------------------===//

MCFixupKindInfo PDP11AsmBackend::getFixupKindInfo(MCFixupKind Kind) const {
  // clang-format off
  const static MCFixupKindInfo Infos[PDP11::NumTargetFixupKinds] = {
      // имя               сдвиг  бит  флаги
      {"fixup_pdp11_16",     0,   16,  0},
      {"fixup_pdp11_pc16",   0,   16,  0},
      {"fixup_pdp11_br8",    0,    8,  0},
      {"fixup_pdp11_sob6",   0,    6,  0},
      {"fixup_pdp11_8",      0,    8,  0},
      {"fixup_pdp11_32",     0,   32,  0},
      {"fixup_pdp11_pc32",   0,   32,  0},
  };
  // clang-format on
  static_assert((std::size(Infos)) == PDP11::NumTargetFixupKinds,
                "Не все виды фиксаций внесены в таблицу");

  if (Kind < FirstTargetFixupKind)
    return MCAsmBackend::getFixupKindInfo(Kind);
  return Infos[Kind - FirstTargetFixupKind];
}

//===----------------------------------------------------------------------===//
// Резолв константных PCRel-фиксаций на месте
//===----------------------------------------------------------------------===//

std::optional<bool> PDP11AsmBackend::evaluateFixup(const MCFragment &F,
                                                  MCFixup &Fixup,
                                                  MCValue &Target,
                                                  uint64_t &Value) {
  // PC-относительные фиксации с ЧИСТОЙ константой в значении
  // («br 1000» / «sob r1,0» / «mov 170000,r5»): штатный вычислитель
  // MCAssembler::evaluateFixup резолвит PCRel только при наличии
  // Add-символа (для константы IsResolved остаётся false), и фиксация
  // уходила в релокацию на секцию с бессмысленным аддендом. Считаем
  // смещение сами и резолвим на месте — по образцу хука ARM
  // (ARMAsmBackend::evaluateFixup).
  //
  // Value — в семантике штатного пути для PCRel: C - (адрес фиксации
  // внутри секции); поправка «PC после слова» (-2, деление на 2 у
  // ветвей) остаётся в adjustFixupValue, как для символьных фиксаций.
  if (!Target.isAbsolute())
    return {};
  switch ((unsigned)Fixup.getKind()) {
  case PDP11::fixup_pdp11_pc16:
  case PDP11::fixup_pdp11_br8:
  case PDP11::fixup_pdp11_sob6:
    Value =
        Target.getConstant() - (Asm->getFragmentOffset(F) + Fixup.getOffset());
    return true;
  default:
    return {};
  }
}

//===----------------------------------------------------------------------===//
// Вычисление значений фиксаций
//===----------------------------------------------------------------------===//

uint64_t PDP11AsmBackend::adjustFixupValue(const MCFixup &Fixup,
                                           uint64_t Value, bool IsResolved,
                                           MCContext &Ctx) const {
  switch ((unsigned)Fixup.getKind()) {
  case PDP11::fixup_pdp11_16:
    return Value & 0xFFFF;

  case PDP11::fixup_pdp11_pc16: {
    // Value = S+A-P (P — адрес доп. слова); «PC после слова» = P+2.
    // Здесь бывают только разрешённые фиксации (неразрешённые ушли в
    // релокации). Диапазон не проверяем: адресное пространство PDP-11 —
    // 64К слов-адресов с 16-битным wraparound, любое смещение в доп.
    // слове представимо (маскируется ниже).
    int64_t V = (int64_t)Value - 2;
    return (uint64_t)V & 0xFFFF;
  }

  case PDP11::fixup_pdp11_br8: {
    // Смещение в словах от PC+2: (S+A-P-2)/2, диапазон -128..127.
    int64_t V = ((int64_t)Value - 2) / 2;
    if (((int64_t)Value - 2) & 1)
      Ctx.reportError(Fixup.getLoc(),
                      "цель перехода не выровнена на слово (нечётный байт)");
    if (V < -128 || V > 127)
      Ctx.reportError(Fixup.getLoc(), "смещение перехода вне диапазона");
    return (uint64_t)V & 0xFF;
  }

  case PDP11::fixup_pdp11_sob6: {
    // SOB — назад: NN = (P+2-S)/2, диапазон 0..63 слов.
    int64_t V = ((int64_t)Value - 2) / 2; // знак: цель назад => Value<0
    if (((int64_t)Value - 2) & 1)
      Ctx.reportError(Fixup.getLoc(),
                      "цель SOB не выровнена на слово (нечётный байт)");
    if (V < -63 || V > 0)
      Ctx.reportError(Fixup.getLoc(),
                      "SOB: цель вне диапазона (допустимо 0..63 слов назад)");
    return (uint64_t)(-V) & 0x3F;
  }

  case PDP11::fixup_pdp11_8:
    return Value & 0xFF;

  case PDP11::fixup_pdp11_32:
  case PDP11::fixup_pdp11_pc32:
    return Value;

  // Generic-фиксации данных: на практике всегда неразрешённые (см.
  // ELF-писатель), но маскируем и их — поведение при принудительной
  // фиксации (.reloc) остаётся осмысленным: little-endian по размеру.
  case FK_Data_1:
    return Value & 0xFF;
  case FK_Data_2:
    return Value & 0xFFFF;
  case FK_Data_4:
    return Value;

  default:
    llvm_unreachable("Неизвестный вид фиксации PDP-11");
  }
}

void PDP11AsmBackend::applyFixup(const MCFragment &F, const MCFixup &Fixup,
                                 const MCValue &Target, uint8_t *Data,
                                 uint64_t Value, bool IsResolved) {
  // Неразрешённая фиксация (внешний или нелокальный символ) уходит в
  // релокацию. PDP-11 использует RELA (HasRelocationAddend=true):
  // recordRelocation обнуляет Value (адденд живёт в релокации, см.
  // ELFObjectWriter «FixedValue = usesRela ? 0 : Addend»), поэтому в поле
  // объекта ничего не пишем — оно остаётся нулевым.
  maybeAddReloc(F, Fixup, Target, Value, IsResolved);
  if (!IsResolved)
    return;

  Value = adjustFixupValue(Fixup, Value, IsResolved, getContext());
  MCFixupKindInfo Info = getFixupKindInfo(Fixup.getKind());
  if (!Value)
    return; // значение ноль — биты не меняются

  Value <<= Info.TargetOffset;
  unsigned NumBytes = alignTo(Info.TargetSize + Info.TargetOffset, 8) / 8;
  assert(Fixup.getOffset() + NumBytes <= F.getSize() && "Некорректное смещение фиксации");

  // В LLVM 23 вызывающий (MCAssembler::evaluateFixup) передаёт Data, УЖЕ
  // указывающий на место фиксации: для фиксированной части фрагмента —
  // Contents.data()+Offset, для переменной (релаксируемые инструкции) —
  // VarContents.data()+(Offset-FixedSize). Поэтому индексируем от нуля
  // (как MSP430AsmBackend::applyFixup), а не от Fixup.getOffset().
  for (unsigned i = 0; i != NumBytes; ++i)
    Data[i] |= uint8_t((Value >> (i * 8)) & 0xff);
}

//===----------------------------------------------------------------------===//
// Релаксация переходов
//===----------------------------------------------------------------------===//

/// Инвертированные условия для разворачивания дальнего Bcc (§6.5):
/// пары BEQ/BNE, BGE/BLT, BGT/BLE, BHI/BLOS, BCC/BCS, BPL/BMI, BVC/BVS.
/// Возвращает КОД КОДИРОВКИ инвертированной ветки (биты 15-8, enum Bcc) —
/// именно он упаковывается в слово «B!cc .+6» псевдоинструкции BRCC_FAR.
/// BR релаксируется в JMP и здесь не участвует.
static bool getInverseBranchCode(unsigned Opcode, PDP11::Bcc &InverseCode) {
  switch (Opcode) {
  case PDP11::BNE:  InverseCode = PDP11::Bcc_BEQ;  return true;
  case PDP11::BEQ:  InverseCode = PDP11::Bcc_BNE;  return true;
  case PDP11::BGE:  InverseCode = PDP11::Bcc_BLT;  return true;
  case PDP11::BLT:  InverseCode = PDP11::Bcc_BGE;  return true;
  case PDP11::BGT:  InverseCode = PDP11::Bcc_BLE;  return true;
  case PDP11::BLE:  InverseCode = PDP11::Bcc_BGT;  return true;
  case PDP11::BHI:  InverseCode = PDP11::Bcc_BLOS; return true;
  case PDP11::BLOS: InverseCode = PDP11::Bcc_BHI;  return true;
  case PDP11::BCC:  InverseCode = PDP11::Bcc_BCS;  return true;
  case PDP11::BCS:  InverseCode = PDP11::Bcc_BCC;  return true;
  case PDP11::BPL:  InverseCode = PDP11::Bcc_BMI;  return true;
  case PDP11::BMI:  InverseCode = PDP11::Bcc_BPL;  return true;
  case PDP11::BVC:  InverseCode = PDP11::Bcc_BVS;  return true;
  case PDP11::BVS:  InverseCode = PDP11::Bcc_BVC;  return true;
  default:
    return false;
  }
}

bool PDP11AsmBackend::mayNeedRelaxation(unsigned Opcode,
                                        ArrayRef<MCOperand> Operands,
                                        const MCSubtargetInfo &STI) const {
  // Только Bcc/BR могут выйти за 8-битное смещение.
  switch (Opcode) {
  case PDP11::BR:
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

bool PDP11AsmBackend::fixupNeedsRelaxationAdvanced(const MCFragment &,
                                                  const MCFixup &Fixup,
                                                  const MCValue &,
                                                  uint64_t UnsignedValue,
                                                  bool Resolved) const {
  // Релаксируем только смещения Bcc/BR (§6.5).
  if (Fixup.getKind() != (MCFixupKind)PDP11::fixup_pdp11_br8)
    return false;

  // Неразрешённая цель (внешний символ) — сразу релаксируем: JMP
  // относительный покрывает всё 64К адресное пространство.
  if (!Resolved)
    return true;

  // Value уже содержит вычитание P (адрес слова перехода):
  // смещение в словах = (Value-2)/2, диапазон -128..127.
  int64_t OffWords = ((int64_t)UnsignedValue - 2) / 2;
  return OffWords < -128 || OffWords > 127;
}

void PDP11AsmBackend::relaxInstruction(MCInst &MI,
                                       const MCSubtargetInfo &STI) const {
  if (MI.getOpcode() == PDP11::BR) {
    // BR far -> JMP target (режим 67, 4 байта).
    MCInst Jmp;
    Jmp.setOpcode(PDP11::JMP);
    Jmp.addOperand(MCOperand::createImm(PDP11::AM_IX));   // mode 6
    Jmp.addOperand(MCOperand::createReg(PDP11::R7));      // PC
    Jmp.addOperand(MI.getOperand(0));                    // цель
    MI = Jmp;
    return;
  }
  PDP11::Bcc InverseCode;
  if (getInverseBranchCode(MI.getOpcode(), InverseCode)) {
    // Bcc far -> BRCC_FAR: кодируется как «B!cc .+6 ; JMP target»
    // (см. PDP11MCCodeEmitter, §6.5). Операнд 0 — код B!cc (биты 15-8).
    MCInst Far;
    Far.setOpcode(PDP11::BRCC_FAR);
    Far.addOperand(MCOperand::createImm(InverseCode)); // код B!cc
    Far.addOperand(MI.getOperand(0));                   // цель перехода
    MI = Far;
    return;
  }
  llvm_unreachable("Релаксация неожидаемой инструкции PDP-11");
}

bool PDP11AsmBackend::writeNopData(raw_ostream &OS, uint64_t Count,
                                   const MCSubtargetInfo *STI) const {
  // NOP = 000240 (§1.3): заполняем парами байт; нечётное число байтов —
  // ошибка (инструкции и выравнивание всегда по слову).
  if (Count % 2)
    return false;
  uint64_t NumNops = Count / 2;
  for (uint64_t I = 0; I != NumNops; ++I)
    OS.write("\240\000", 2);
  return true;
}

MCAsmBackend *llvm::createPDP11AsmBackend(const Target &T,
                                          const MCSubtargetInfo &STI,
                                          const MCRegisterInfo &MRI,
                                          const MCTargetOptions &Options) {
  // OSABI по типу ОС из triple (None для bare-metal, §0 п.2).
  const Triple &TheTriple = STI.getTargetTriple();
  uint8_t OSABI = MCELFObjectTargetWriter::getOSABI(TheTriple.getOS());
  return new PDP11AsmBackend(STI, OSABI);
}

