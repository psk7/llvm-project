//===-- PDP11InstrInfo.h - инструкции PDP-11 (CodeGen) -----------*- C++
//-*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация TargetInstrInfo для PDP-11 (этапы E2.2–E2.6, PDP11.md
// §6.2/§12): размер инструкции (§6.2 — каноническая формула + CodeGen-
// формы, включая CALL и SP-формы кадра), анализ/вставка/удаление ветвей
// (BR_cg/Bcc_cg + канонические), интерфейс BranchRelaxation (E2.5).
// copyPhysReg — через MOV_rr (E2.3; источник может быть SP — E2.6) и
// MOV_rsp («mov Rn,SP»); спилы в стек — MOV_mr/rm по X(SP) (E2.4). Пары
// GR32Pair (E3.8) — copyPhysReg двумя MOV по словам (sub_hi, sub_lo), спилы
// пар — псевдо SPILL_PAIR / RELOAD_PAIR (объект 4 байта), раскрываются
// двумя MOV_mr/rm в expandPostRAPseudo. Деление со знаком (E3.9) — псевдо
// DIVMOD_rr/ir (результат — пара), раскрывается там же в «MOV делимое,Rodd;
// SXT Reven; DIV src,Reven» (цепочка по флагу N). Сдвиги i16 на константу
// (E3.10, §8.1) — псевдо SHL16/SRA16/SRL16, раскрываются там же по
// таблице §8.1 на месте приёмника (цепочки по N/C: «tst; sxt», «clc;
// ror», «asl; adc»).
// Циклы SOB сдвигов (E3.11, §8.1): ветвь цикла SOB_cg — CodeGen-ветвь со
// счётчиком (Cond = {SOB_cg, регистр}); строит её проход PDP11FormSOB после
// регаллокации из «dec Rc; tst Rc; bne», только в диапазоне SOB (ветвь с
// необратимым условием штатный BranchRelaxation не чинит).
// Фикс дефекта E2.5: «сравнение + ветвь» — псевдо-терминаторы BRCC_*
// (Cond = {Bcc, форма сравнения, операнды}); раскрытие перед эмитом —
// expandCompareBranch (его вызывает PDP11ExpandBRCC).
// Косвенные переходы (E3.13, §7.4/§12): JMP_r «jmp @Rn» — 2 байта, JMP_JT
// «jmp @tbl(R)» — 4 байта (доп. слово — символ таблицы); обе формы
// isIndirectBranch — анализ ветвей их не разбирает (цель неизвестна).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H

#include "PDP11RegisterInfo.h"
#include "llvm/CodeGen/TargetInstrInfo.h"

#define GET_INSTRINFO_HEADER
#include "PDP11GenInstrInfo.inc"

namespace llvm {

class PDP11Subtarget;

class PDP11InstrInfo : public PDP11GenInstrInfo {
  const PDP11RegisterInfo RI;
  virtual void anchor();

public:
  explicit PDP11InstrInfo(const PDP11Subtarget &STI);

  /// TargetInstrInfo — надмножество регистровой информации.
  const PDP11RegisterInfo &getRegisterInfo() const { return RI; }

  void copyPhysReg(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI,
                   const DebugLoc &DL, Register DestReg, Register SrcReg,
                   bool KillSrc, bool RenamableDest = false,
                   bool RenamableSrc = false) const override;

  void storeRegToStackSlot(
      MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg,
      bool isKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg,
      MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;
  void loadRegFromStackSlot(
      MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg,
      int FrameIdx, const TargetRegisterClass *RC, Register VReg,
      unsigned SubReg = 0,
      MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;

  /// Раскрытие псевдоинструкций после регаллокации (E3.8): SPILL_PAIR /
  /// RELOAD_PAIR — два MOV_mr / MOV_rm по словам объекта пары; (E3.9)
  /// DIVMOD_rr/ir — «MOV делимое,Rodd; SXT Reven; DIV src,Reven»;
  /// (E3.10, §8.1) SHL16/SRA16/SRL16 — последовательность таблицы §8.1
  /// на месте приёмника (dst != src — с «mov dst,src»; sra #15 — «tst
  /// src; sxt dst», БЕЗ копии: цепочка по N). false — инструкция не
  /// такого вида (ничего не менялось).
  bool expandPostRAPseudo(MachineInstr &MI) const override;

  /// §6.2: 2 + 2×(число «общих операндов» с доп. словом).
  unsigned getInstSizeInBytes(const MachineInstr &MI) const override;

  //--- Ветви (§12). Условие Bcc кодируется ОПКОДОМ команды (BEQ/BNE/…),
  // поэтому Cond = {imm опкод}; для SOB/SOB_cg — {imm опкод, reg счётчика};
  // для
  // псевдо-терминатора «сравнение + ветвь» (фикс E2.5) — {imm Bcc,
  // imm форма сравнения, операнды сравнения} (Cond[0] — всегда Bcc).
  bool
  reverseBranchCondition(SmallVectorImpl<MachineOperand> &Cond) const override;
  bool analyzeBranch(MachineBasicBlock &MBB, MachineBasicBlock *&TBB,
                     MachineBasicBlock *&FBB,
                     SmallVectorImpl<MachineOperand> &Cond,
                     bool AllowModify) const override;

  unsigned removeBranch(MachineBasicBlock &MBB,
                        int *BytesRemoved = nullptr) const override;
  unsigned insertBranch(MachineBasicBlock &MBB, MachineBasicBlock *TBB,
                        MachineBasicBlock *FBB, ArrayRef<MachineOperand> Cond,
                        const DebugLoc &DL,
                        int *BytesAdded = nullptr) const override;

  /// Фикс дефекта E2.5: раскрыть псевдо-терминатор «сравнение + ветвь»
  /// (BRCC_rr/BRCC_ir/BRCC_r/BRBIT_rr/BRBIT_ir) на его месте в
  /// «CMP/BIT/TST + Bcc_cg». false — MI не такого вида (ничего не менялось).
  /// Вызывает PDP11ExpandBRCC — последний проход перед эмитом.
  bool expandCompareBranch(MachineInstr &MI) const;

  //--- Интерфейс штатного BranchRelaxation (§12, этап E2.5).
  /// Диапазон ветви (§1.3): Bcc/BR — смещение 8 бит СО ЗНАКОМ в словах
  /// от PC+2: цель = ветвь + 2 + 2×offset, offset ∈ [−128, +127] →
  /// дистанция BrOffset (от НАЧАЛА ветви до цели) ∈ [−254, +256].
  /// JMP — любой (rel 67, слово со знаком); SOB/SOB_cg — назад 0..63 слова
  /// от PC+2: дистанция от НАЧАЛА команды ∈ [−124, +2]. Вне диапазона
  /// SOB_cg не возникает: PDP11FormSOB оставляет «dec; tst; bne» (§12 —
  /// ветвь с необратимым условием штатная релаксация не чинит).
  /// Для псевдо-терминатора «сравнение + ветвь» BrOffset меряется от
  /// начала псевдо: проверка учитывает сравнение перед Bcc.
  bool isBranchOffsetInRange(unsigned BranchOpc,
                             int64_t BrOffset) const override;

  /// Цель ветви: операнд 0 (BR_cg/Bcc_cg/JMP_cg, канонические BR/Bcc),
  /// операнд 2 (SOB_cg: результат-счётчик, источник-счётчик, метка) или 1
  /// (канонический SOB), последний операнд (BRCC_*).
  MachineBasicBlock *getBranchDestBlock(const MachineInstr &MI) const override;

  /// Дальняя безусловная ветвь (fixupUnconditionalBranch): JMP_cg на
  /// метку NewDestBB (§12: режим 67 rel; RestoreBB не используется —
  /// регистры не нужны, блок стирается проходом).
  void insertIndirectBranch(MachineBasicBlock &MBB,
                            MachineBasicBlock &NewDestBB,
                            MachineBasicBlock &RestoreBB, const DebugLoc &DL,
                            int64_t BrOffset,
                            RegScavenger *RS) const override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11INSTRINFO_H
