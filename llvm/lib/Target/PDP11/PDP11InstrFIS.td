//===-- PDP11InstrFIS.td - Расширение FIS: FADD/FSUB/FMUL/FDIV -*- tablegen -*===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// FIS (PDP11.md §1.3, §5.1): FADD 07500R, FSUB 07501R, FMUL 07502R,
// FDIV 07503R. Операнды — на «стеке», на который указывает R; формат
// DEC F_floating (§1.4 п.8). В CodeGen FIS доступна только через
// intrinsics/builtins (обычный float всегда soft-float); MC-слой
// поддерживает полное ассемблирование/дизассемблирование.
//
//===----------------------------------------------------------------------===//

// Примечание: PDP11InstrFormats.td уже включён через PDP11InstrInfo.td
// (порядок включений в PDP11.td), поэтому здесь повторного include нет.

class FFIS<bits<13> op, string asm>
  : FReg<op, (outs), (ins PDP11RegOp:$reg), asm, FFISF>;

let Predicates = [HasFIS], Defs = [PSW] in {
// FADD 07500R, FSUB 07501R, FMUL 07502R, FDIV 07503R:
// 13-битный опкод (биты 15-3), код операции — в младших битах поля
// (соответствует битам 5-3 слова).
def FADD : FFIS<0b0111101000000, "fadd $reg">;
def FSUB : FFIS<0b0111101000001, "fsub $reg">;
def FMUL : FFIS<0b0111101000010, "fmul $reg">;
def FDIV : FFIS<0b0111101000011, "fdiv $reg">;
}
