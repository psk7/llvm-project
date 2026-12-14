//===-- PDP11InstrCodeGen.td - CodeGen-only инструкции PDP-11 ----*- tablegen -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// CodeGen-слой PDP-11 (PDP11.md §6.1 п.2): инструкции isCodeGenOnly=1 с
// обычными операндами (GR16/imm/wrapper) и их ISD-паттерны; перевод в
// канонические MC-мнемоники — InstrMapping «CodeGenToMC» (§6.1 п.3).
// Основное наполнение — этап E2.3 (ret и арифметика); подключён к сборке
// на этапе E2.1.
//
// ВАЖНО (E2.1): файл уже содержит первый целевой ISD-узел PDP11Wrapper —
// MSVC не компилирует пустую таблицу описаний SDNode (PDP11GenSDNodeInfo.inc
// даёт массив нулевого размера), поэтому «минимальная» SelectionDAGInfo
// требует хотя бы одного узла. Семантика узла — обёртка адреса (§7.4);
// использовать его будет Lowering на E2.4, паттерны MOVir — на E2.3.
//
//===----------------------------------------------------------------------===//

//===----------------------------------------------------------------------===//
// Целевые ISD-узлы (namespace llvm::PDP11ISD; enum генерируется TableGen
// в PDP11GenSDNodeInfo.inc — GET_SDNODE_ENUM).
//===----------------------------------------------------------------------===//

// Обёртка адреса (глобал/внешний символ/BlockAddress): результат и
// операнд — один тип (i16-указатель); снимок MSP430Wrapper.
// На E2.4 ISelLowering заворачивает адреса в PDP11ISD::Wrapper, на E2.3
// паттерны MOV выбирают материал режимом 67 (PC-rel, §7.4).
def SDT_PDP11Wrapper : SDTypeProfile<1, 1, [SDTCisSameAs<0, 1>]>;
def PDP11Wrapper      : SDNode<"PDP11ISD::Wrapper", SDT_PDP11Wrapper>;

// Остальные узлы (вызовы/возвраты, BR_CC — по §7.2/§12) добавляются на
// этапах E2.3/E2.5/E2.6 вместе с их потребителями.
