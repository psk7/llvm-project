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
// ПОРЯДОК ОПЕРАНДОВ В ТЕКСТЕ — MACRO-11 / GNU as (PDP11.md §0 п.4):
// «mul src,R» — источник ПЕРВЫЙ, регистр ВТОРОЙ (у JSR/XOR наоборот:
// «jsr R,dst» — регистр первый; ср. binutils: PDP11_OPCODE_REG_OP_REV для
// mul/div/ash/ashc против PDP11_OPCODE_REG_OP для jsr/xor). В MCInst порядок
// полей единый для всей группы «регистр + операнд»: ведущий регистр
// (операнд 0), затем тройка GenOp источника. До E3.7 текст печатался и
// разбирался наоборот («mul R,src»), и парсер не проверял, что первый
// операнд — регистр: стандартный текст «mul #3,r1» собирался МОЛЧА в
// «mul PC,R1» (находка E3.7 — первого потребителя EIS в CodeGen).
//
//===----------------------------------------------------------------------===//

// Примечание: PDP11InstrFormats.td уже включён через PDP11InstrInfo.td
// (порядок включений в PDP11.td), поэтому здесь повторного include нет.

// MUL_ir (E3.7: «mul src,Rodd», приёмник — нечётный регистр GR16Odd).
// MUL ставит N/Z по результату — Defs = [PSW] (Codegen их не читает).
// MUL 070RSS: при чётном R — 32-битное произведение в паре (R,R+1),
// при нечётном — младшие 16 бит в R (§1.4 п.6). Доступна с feature +mul.
let Predicates = [HasMUL], Defs = [PSW] in
def MUL : F3<0b0111000, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "mul $opnd, $opnd_reg", FEISF>, PDP11MCRel<"MUL", 1>;

// DIV 071RSS: (R,R+1) / src; частное -> R, остаток -> R+1 (§1.4 п.7).
// Каноническая строка отношения CodeGenToMC — для CodeGen-форм DIV_rr/DIV_ir
// (E3.9: раскрытие псевдо DIVMOD, PDP11InstrInfo::expandPostRAPseudo).
let Predicates = [HasEIS], Defs = [PSW] in
def DIV : F3<0b0111001, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "div $opnd, $opnd_reg", FEISF>, PDP11MCRel<"DIV", 1>;

// ASH 072RSS: арифметический сдвиг R на ±(младшие 6 бит src) (§1.4 п.5).
// Каноническая строка отношения CodeGenToMC — для CodeGen-формы ASH_ri
// («ash #amt,R», E3.10: раскрытие псевдо SHL16/SRA16/SRL16).
let Predicates = [HasEIS], Defs = [PSW] in
def ASH : F3<0b0111010, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "ash $opnd, $opnd_reg", FEISF>, PDP11MCRel<"ASH", 1>;

// ASHC 073RSS: сдвиг пары (R,R+1); при нечётном R — циклический сдвиг R
// (§1.4 п.5) — 16-битное вращение одного регистра, счётчик < 0 — вправо
// (E3.10: раскрытие псевдо ROTL16/ROTR16). Каноническая строка отношения
// CodeGenToMC — для CodeGen-формы ASHC_ri («ashc #amt,Rodd»).
let Predicates = [HasEIS], Defs = [PSW] in
def ASHC : F3<0b0111011, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "ashc $opnd, $opnd_reg", FEISF>, PDP11MCRel<"ASHC", 1>;
