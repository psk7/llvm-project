//===-- PDP11MCChecks.h - Проверки MC-уровня PDP-11 --------------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Предикат модель-зависимых форм PDP-11 (PDP11.md §1.4 п.3, журнал §9.3):
// комбинации операндов, результат которых различается между моделями
// PDP-11 (таблица различий PDP-11 Processor Handbook) и не подтверждён
// для ВМ1. CodeGen их никогда не порождает (§9.3: TD-ограничения
// @earlyclobber, выбор форм, верификатор MachineInstr).
//
// Роль этого предиката на MC-уровне (§9.3 п.3):
//   * AsmParser: (а)–(д) — предупреждение
//     (-pdp11-warn-model-dependent=false отключает), (е) — ошибка;
//   * дизассемблер эти формы печатает как есть — без проверок;
//   * будущее: assert в отладочной печати CodeGen-вывода.
//
// Определение — в PDP11MCTargetDesc.cpp (нужен сгенерированный enum
// кодов инструкций PDP11::JMP, PDP11::JSR, …).
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCCHECKS_H
#define LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCCHECKS_H

#include "PDP11BaseInfo.h"
#include "llvm/ADT/SmallVector.h"

namespace llvm {

/// Вперёд — полный тип подключён в PDP11BaseInfo.h.
class MCInst;

namespace PDP11MCChecks {

/// Модель-зависимые формы, §1.4 п.3. Битовая маска: одна инструкция
/// может реализовать сразу несколько форм (например «MOV PC,-(PC)» —
/// (а), (в) и (д)).
enum ModelDepCase : unsigned {
  MD_None = 0,
  /// (а) база Rn автоинкрементного/автодекрементного операнда
  /// упомянута и в другом операнде той же команды в любом режиме:
  /// MOV R0,(R0)+, ADD -(R1),R1, CMP (R2)+,2(R2).
  MD_AutoBaseMention = 1u << 0,
  /// (б) ведущий регистр JSR/XOR/MUL/DIV/ASH/ASHC (для команд с
  /// регистровой парой — оба регистра пары) совпадает с базой
  /// автоинкрементного/автодекрементного операнда: JSR R5,(R5)+.
  /// SOB из §1.4 п.3 здесь не проверяется: его цель — смещение
  /// перехода и базы-регистра не имеет (прочие формы цели
  /// отклоняются парсером).
  MD_RegBaseClash = 1u << 1,
  /// (в) SP или PC как источник (режим 0) при приёмнике с побочным
  /// эффектом на том же регистре или с доп. словом: MOV SP,-(SP),
  /// MOV PC,X(R), MOV PC,@#A. Разрешённая форма — MOV PC,Rn (PIC).
  MD_SrcSPPCDstComplex = 1u << 2,
  /// (г) JMP (R)+, JMP @(R)+, JSR R,(R)+ — различаются у 11/20
  /// и последующих моделей.
  MD_BrAutoInc = 1u << 3,
  /// (д) автоинкремент/автодекремент с PC — -(PC), @-(PC)
  /// (режимы 2/3 с PC — формы «#»/«@#» — разрешены).
  MD_PCAuto = 1u << 4,
  /// (е) JMP Rn / JSR R,Rn (режим 0) — аварийное прерывание
  /// (trap 4/10 в зависимости от модели). Ассемблер — ошибка.
  MD_RegBranch = 1u << 5,
};

/// Одно срабатывание предиката.
struct ModelDepFind {
  ModelDepCase Case;
  /// «Виновный» регистр (индекс 0..7; 6 = SP, 7 = PC) — для текста
  /// диагностики. Для (д) — всегда PC.
  unsigned RegIdx;
  /// Порядковый номер операнда в исходной строке (0 — первый после
  /// мнемоники) — для позиции предупреждения.
  unsigned OpOrdinal;
};

/// Определяет, какие модель-зависимые формы реализует MCInst, и
/// добавляет по одному элементу в Finds на каждую форму (не больше
/// одной на форму). Возвращает битовую маску MD_*; MD_None — форма
/// однозначна. Desc поставляет формат (TSFlags) и код инструкции.
unsigned findModelDependent(const MCInst &MI, const MCInstrDesc &Desc,
                             SmallVectorImpl<ModelDepFind> &Finds);

/// Удобная форма «есть ли хоть что-то» (для будущих проверок
/// вывода CodeGen и тестов, §9.3 п.3): маска != 0 — MCInst
/// реализует модель-зависимую форму.
inline unsigned isModelDependent(const MCInst &MI, const MCInstrDesc &Desc) {
  SmallVector<ModelDepFind, 4> Finds;
  return findModelDependent(MI, Desc, Finds);
}

} // namespace PDP11MCChecks
} // namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_MCTARGETDESC_PDP11MCCHECKS_H
