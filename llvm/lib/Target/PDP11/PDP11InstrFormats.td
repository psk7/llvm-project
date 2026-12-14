//===-- PDP11InstrFormats.td - Форматы команд PDP-11 -----------*- tablegen -*===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Каноническая модель MC-инструкций (PDP11.md §6.1):
//
//  * Ровно ОДНА MC-инструкция на мнемонику/формат — никаких вариантов
//    «на каждую комбинацию режимов адресации» (комбинаторика 12×12
//    неподъёмна для декодера).
//
//  * «Общий операнд» GenOp занимает ТРИ MCOperand:
//        mode (imm 0..7), reg (GR16), ext (imm/MCExpr — доп. слово).
//    Поле reg хранит ФИЗИЧЕСКИЙ регистр (R0..R7/SP/PC).
//    ext равен 0 для режимов без доп. слова.
//
//  * Первое слово инструкции описано обычными битами TableGen:
//    фиксированные биты опкода + два 6-битных поля упаковки {mode|reg}.
//    Доп. слова записывает вручную PDP11MCCodeEmitter::encodeInstruction
//    в аппаратном порядке (сначала источник, затем приёмник).
//
//  * Формат инструкции хранится в TSFlags (младшие 4 бита) и дублирует
//    enum Format из MCTargetDesc/PDP11BaseInfo.h — держать синхронно!
//
//  * Для режимов «через PC» (#n, @#A, A, @A) reg = PC и mode = 2/3/6/7;
//    никаких отдельных классов операндов не вводится (PDP11.md §1.2).
//
//===----------------------------------------------------------------------===//

//===----------------------------------------------------------------------===//
// Коды форматов (синхронно с enum Format в PDP11BaseInfo.h)
//===----------------------------------------------------------------------===//

class PDP11Fmt<bits<4> v> { bits<4> Value = v; }
def FZF    : PDP11Fmt<0>;   // FmtZero — без операндов
def F1F    : PDP11Fmt<1>;   // Fmt1    — двухоперандные
def F2F    : PDP11Fmt<2>;   // Fmt2    — однооперандные
def FJSRF  : PDP11Fmt<3>;   // FmtJSR
def FXORF  : PDP11Fmt<4>;   // FmtXOR
def FEISF  : PDP11Fmt<5>;   // FmtEIS  — MUL/DIV/ASH/ASHC
def FBRF   : PDP11Fmt<6>;   // FmtBr   — Bcc/BR
def FSOBF  : PDP11Fmt<7>;   // FmtSOB
def FRTSF  : PDP11Fmt<8>;   // FmtRTS
def FFISF  : PDP11Fmt<9>;   // FmtFIS
def FMARKF : PDP11Fmt<10>;  // FmtMARK
def FTRAPF : PDP11Fmt<11>;  // FmtTrap — EMT
def FMTPSF : PDP11Fmt<12>;  // FmtMTPS
def FMFPSF : PDP11Fmt<13>;  // FmtMFPS
def FRELBRF : PDP11Fmt<14>; // FmtRelBr — псевдо релаксации

//===----------------------------------------------------------------------===//
// «Общие операнды» GenOp (позиционные, PDP11.md §6.1)
//===----------------------------------------------------------------------===//

// Простейшие целочисленные операнды (без TableGen-типов в Target.td).
// Печать констант — восьмеричная (printPlainImm).
def u3imm  : Operand<i8>;
def u4imm  : Operand<i8> { let PrintMethod = "printPlainImm"; }
def u6imm  : Operand<i8> { let PrintMethod = "printPlainImm"; }
def u8imm  : Operand<i8> { let PrintMethod = "printPlainImm"; }

// Простой регистр (JSR/XOR/EIS/SOB/RTS/FIS): печать именем R0..R5/SP/PC
// (printSimpleReg), кодирование/декодирование — стандартные по GR16.
def PDP11RegOp : RegisterOperand<GR16> { let PrintMethod = "printSimpleReg"; }

// Источник: 6-битное поле mode|reg в битах 11-6 двухоперандной команды.
// Подоперанды по именам не связываются с полями инструкции: значение поля
// упаковывает EncoderMethod getGenOpSrcEncoding (mode<<3 | reg).
def PDP11OpSrc : Operand<i16> {
  let MIOperandInfo = (ops u3imm, GR16, i16imm);
  let PrintMethod = "printGenOpSrc";
  let EncoderMethod = "getGenOpSrcEncoding";
  let DecoderMethod = "DecodeGenOpSrc";
}

// Приёмник: 6-битное поле mode|reg в битах 5-0 (или 5-0 форматов F2/JSR/EIS).
// Используется для ЛЮБОГО операнда, занимающего позиционные биты 5-0,
// включая семантические источники (MUL R,src; XOR R,src; MTPS src).
def PDP11OpDst : Operand<i16> {
  let MIOperandInfo = (ops u3imm, GR16, i16imm);
  let PrintMethod = "printGenOpDst";
  let EncoderMethod = "getGenOpDstEncoding";
  let DecoderMethod = "DecodeGenOpDst";
}

// Цель условного перехода Bcc/BR: хранит ВЫРАЖЕНИЕ цели; в биты смещения
// кладёт 0, реальное значение (S - (P+2))/2 — через fixup fixup_pdp11_br8
// (EncoderMethod). При декодировании превращается в MCConstantExpr(адрес).
def PDP11BrTarget : Operand<i16> {
  let PrintMethod = "printBrTarget";
  let EncoderMethod = "getBrTargetEncoding";
  let DecoderMethod = "DecodeBrTarget";
}

// Цель SOB: метка назад; смещение 6 бит НАЗАД в словах от PC+2.
def PDP11SOBTarget : Operand<i16> {
  let PrintMethod = "printSOBTarget";
  let EncoderMethod = "getSOBTargetEncoding";
  let DecoderMethod = "DecodeSOBTarget";
}

//===----------------------------------------------------------------------===//
// Базовый класс команды
//===----------------------------------------------------------------------===//

class PDP11Inst<dag outs, dag ins, string asmstr, PDP11Fmt fmt> : Instruction {
  let Namespace = "PDP11";

  // Первое слово команды. Доп. слова (2/4) не входят в Inst — их записывает
  // PDP11MCCodeEmitter::encodeInstruction по операндам.
  field bits<16> Inst;

  dag OutOperandList = outs;
  dag InOperandList  = ins;
  string AsmString   = asmstr;

  // Код формата — см. enum Format в PDP11BaseInfo.h.
  let TSFlags{3-0} = fmt.Value;

  // Размер, видимый таблицам декодера (байт первого слова); истинный размер
  // инструкции вычисляет PDP11::getInstSizeInBytes по операндам (§6.2).
  let Size = 2;
}

//===----------------------------------------------------------------------===//
// Формат 1: двухоперандные команды — op(4) | src(6) | dst(6)
//   MOV/MOVB, CMP/CMPB, BIT/BITB, BIC/BICB, BIS/BISB, ADD, SUB
//===----------------------------------------------------------------------===//

class F1<bits<4> op, dag outs, dag ins, string asm>
  : PDP11Inst<outs, ins, asm, F1F> {
  bits<6> src;   // упаковка {mode:3, reg:3} источника
  bits<6> dst;   // упаковка {mode:3, reg:3} приёмника
  let Inst{15-12} = op;
  let Inst{11-6}  = src;
  let Inst{5-0}   = dst;
}

//===----------------------------------------------------------------------===//
// Формат 2: однооперандные — op(10) | dst(6)
//   CLR..ASL (+байтовые 10xx), SWAB, SXT, JMP, MFPS, MTPS
//===----------------------------------------------------------------------===//

class F2<bits<10> op, dag outs, dag ins, string asm, PDP11Fmt fmt = F2F>
  : PDP11Inst<outs, ins, asm, fmt> {
  bits<6> dst;
  let Inst{15-6} = op;
  let Inst{5-0}  = dst;
}

//===----------------------------------------------------------------------===//
// Форматы «регистр + операнд»
//   JSR: op(6)=0o004 | reg(3) | dst(6)
//   XOR: op(6)=0o074 | reg(3) | src(6)
//   EIS: op(6)=0o070..073 | reg(3) | src(6)   (MUL/DIV/ASH/ASHC)
//===----------------------------------------------------------------------===//

class F3<bits<7> op, dag outs, dag ins, string asm, PDP11Fmt fmt>
  : PDP11Inst<outs, ins, asm, fmt> {
  bits<3> opnd_reg;
  bits<6> opnd;   // GenOp в позициях 5-0 (dst-позиция)
  let Inst{15-9} = op;
  let Inst{8-6}  = opnd_reg;
  let Inst{5-0}  = opnd;
}//===----------------------------------------------------------------------===//
// Формат переходов: Bcc/BR — op(8) | смещение(8, со знаком, в словах от PC+2)
//===----------------------------------------------------------------------===//

class FBr<bits<8> op, string asm> : PDP11Inst<(outs), (ins PDP11BrTarget:$offs), asm, FBRF> {
  bits<8> offs;
  let Inst{15-8} = op;
  let Inst{7-0}  = offs;
}

//===----------------------------------------------------------------------===//
// Формат SOB: op(6)=0o077 | reg(3) | смещение(6, назад, в словах от PC+2)
//===----------------------------------------------------------------------===//

class FSOB<string asm> : PDP11Inst<(outs), (ins PDP11RegOp:$sob_reg, PDP11SOBTarget:$offs), asm, FSOBF> {
  bits<3> sob_reg;
  bits<6> offs;
  // SOB 077RNN: биты 14-9 = 0o077 (шесть единиц), R — биты 8-6,
  // NN — биты 5-0 (количество слов назад, 0..63).
  let Inst{15}    = 0;
  let Inst{14-9}  = 0b111111;   // 0o077
  let Inst{8-6}    = sob_reg;
  let Inst{5-0}   = offs;
}

//===----------------------------------------------------------------------===//
// Форматы с одним регистром: RTS, FIS
//   RTS: op(13)=0o00020 | reg(3)
//   FIS: op(13)=0o07500..0o07503 | reg(3)
//===----------------------------------------------------------------------===//

class FReg<bits<13> op, dag outs, dag ins, string asm, PDP11Fmt fmt>
  : PDP11Inst<outs, ins, asm, fmt> {
  bits<3> reg;
  let Inst{15-3} = op;
  let Inst{2-0}  = reg;
}
//===----------------------------------------------------------------------===//
// Прочие: MARK op(10)|imm(6); EMT op(8)|imm(8); безоперандные (полное слово)
//===----------------------------------------------------------------------===//

class FMARK<string asm> : PDP11Inst<(outs), (ins u6imm:$offs), asm, FMARKF> {
  bits<6> offs;
  let Inst{15-6} = 0b0000110100;   // 0o0064 (= 52)
  let Inst{5-0}  = offs;
}

class FEMT<string asm> : PDP11Inst<(outs), (ins u8imm:$offs), asm, FTRAPF> {
  bits<8> offs;
  let Inst{15-8} = 0b10001000;     // 0o104 (= 136; EMT 104000-104377)
  let Inst{7-0}  = offs;
}

// Безоперандные команды — полное фиксированное слово (HALT..RTT, NOP,
// CLC..SCC, START, STEP).
class FZ<bits<16> w, string asm> : PDP11Inst<(outs), (ins), asm, FZF> {
  let Inst = w;
}

//===----------------------------------------------------------------------===//
// Маркер соответствия «CodeGen → каноническая MC» (PDP11.md §6.1 п.3).
//
// Класс-помощник для InstrMapping «CodeGenToMC» (см. PDP11InstrCodeGen.td):
// каноническая инструкция и её CodeGen-only формы наследуют его с ОДИНАКОВЫМ
// MCName — по этому имени строки отношения и группируются. ColField
// IsCanonicalMC: 1 — канонический def, 0 — CodeGen-only форма.
//===----------------------------------------------------------------------===//

class PDP11MCRel<string mc, bit canonical = 0> {
  string MCName = mc;
  bit IsCanonicalMC = canonical;
}

//===----------------------------------------------------------------------===//
// Псевдоинструкция релаксации дальнего условного перехода (§6.5).
// Не существует в машинном коде: PDP11AsmBackend::relaxInstruction
// превращает в неё дальний Bcc, а PDP11MCCodeEmitter кодирует вручную
// последовательность «B!cc .+6 ; JMP target» (2 + 4 байта).
// Операнды: код инвертированного Bcc (u4imm), цель (выражение).
//===----------------------------------------------------------------------===//

let isPseudo = 1, Size = 6 in
def BRCC_FAR : PDP11Inst<(outs), (ins u4imm:$inv_cond, PDP11BrTarget:$offs),
                         "!relbr $offs", FRELBRF> {
  let Inst = 0;
}
