//===-- PDP11SelectionDAGInfo.h - информация SelectionDAG -------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Минимальная информация SelectionDAG цели PDP-11 (этап E2.1): каркас на
// сгенерированной TableGen таблице описаний SDNode (PDP11GenSDNodeInfo.inc,
// раздел GET_SDNODE_ENUM подключается здесь). Узлы объявлены в
// PDP11InstrCodeGen.td: Wrapper (E2.1), RET_GLUE (E2.3), CMP/BR_CC/
// SELECT_CC (E2.5), CALL (E2.6) — пустую таблицу MSVC не компилирует.
// Наследование
// SelectionDAGGenTargetInfo (как у MSP430SelectionDAGInfo) даёт готовые
// getTargetNodeName/isTargetMemoryOpcode/verifyTargetNode из таблицы.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_PDP11SELECTIONDAGINFO_H
#define LLVM_LIB_TARGET_PDP11_PDP11SELECTIONDAGINFO_H

#include "llvm/CodeGen/SelectionDAGTargetInfo.h"

// Enum целевых ISD-узлов (llvm::PDP11ISD; пока пуст — см. комментарий
// к классу). Включается ПОСЛЕ SelectionDAGTargetInfo.h: разделу нужен
// ISD::BUILTIN_OP_END из SelectionDAGNodes.h.
#define GET_SDNODE_ENUM
#include "PDP11GenSDNodeInfo.inc"

namespace llvm {

/// Информация SelectionDAG для цели PDP-11.
class PDP11SelectionDAGInfo : public SelectionDAGGenTargetInfo {
public:
  PDP11SelectionDAGInfo();

  ~PDP11SelectionDAGInfo() override;
};

} // end namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_PDP11SELECTIONDAGINFO_H
