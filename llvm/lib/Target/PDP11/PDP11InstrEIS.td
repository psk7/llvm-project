//===-- PDP11InstrEIS.td - Расширение EIS: MUL/DIV/ASH/ASHC ----*- tablegen -*===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// EIS (PDP11.md §1.3, §5.1):
//   MUL 070RSS — доступна и отдельно (feature +mul, К1801ВМ1Г);
//   DIV 071RSS, ASH 072RSS, ASHC 073RSS — только с +eis
//   (feature +eis подразумевает +mul).
//
// Регистр команды — чётная пара (R,R+1) для DIV/ASHC и любой для MUL/ASH
// (§1.4 п.5-7). Каноническая MC-инструкция хранит просто GR16.
//
//===----------------------------------------------------------------------===//

// Примечание: PDP11InstrFormats.td уже включён через PDP11InstrInfo.td
// (порядок включений в PDP11.td), поэтому здесь повторного include нет.

// MUL 070RSS: при чётном R — 32-битное произведение в паре (R,R+1),
// при нечётном — младшие 16 бит в R (§1.4 п.6). Доступна с feature +mul.
let Predicates = [HasMUL], Defs = [PSW] in
def MUL : F3<0b0111000, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "mul $opnd_reg, $opnd", FEISF>;

// DIV 071RSS: (R,R+1) / src; частное -> R, остаток -> R+1 (§1.4 п.7).
let Predicates = [HasEIS], Defs = [PSW] in
def DIV : F3<0b0111001, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "div $opnd_reg, $opnd", FEISF>;

// ASH 072RSS: арифметический сдвиг R на ±(младшие 6 бит src) (§1.4 п.5).
let Predicates = [HasEIS], Defs = [PSW] in
def ASH : F3<0b0111010, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "ash $opnd_reg, $opnd", FEISF>;

// ASHC 073RSS: сдвиг пары (R,R+1); при нечётном R — циклический сдвиг R.
let Predicates = [HasEIS], Defs = [PSW] in
def ASHC : F3<0b0111011, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "ashc $opnd_reg, $opnd", FEISF>;
