//===-- PDP11SelectionDAGInfo.cpp - информация SelectionDAG ---------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация минимальной информации SelectionDAG цели PDP-11: конструктор
// передаёт базовому классу сгенерированную таблицу описаний SDNode
// (PDP11GenSDNodeInfo, раздел GET_SDNODE_DESC). Пока в таблице один узел —
// PDP11ISD::Wrapper (обёртка адреса, PDP11InstrCodeGen.td); остальные узлы
// (вызовы/возвраты, BR_CC) добавляются на E2.3/E2.5/E2.6.
//
//===----------------------------------------------------------------------===//

#include "PDP11SelectionDAGInfo.h"

// Сами описания SDNode (таблица PDP11GenSDNodeInfo, внутренняя компоновка
// этого TU; см. урок §5: включать после PDP11SelectionDAGInfo.h).
#define GET_SDNODE_DESC
#include "PDP11GenSDNodeInfo.inc"

using namespace llvm;

/// Конструктор: базовый SelectionDAGGenTargetInfo получает таблицу
/// PDP11GenSDNodeInfo и сам реализует запросы по ней.
PDP11SelectionDAGInfo::PDP11SelectionDAGInfo()
    : SelectionDAGGenTargetInfo(PDP11GenSDNodeInfo) {}

PDP11SelectionDAGInfo::~PDP11SelectionDAGInfo() = default;
