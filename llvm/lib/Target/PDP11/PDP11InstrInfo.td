//===-- PDP11InstrInfo.td - Базовый набор команд PDP-11 --------*- tablegen -*===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Канонические MC-инструкции базового набора PDP-11/40 (PDP11.md §1.3):
// все двухоперандные (+байтовые), однооперандные (+байтовые), переходы,
// JSR/RTS/XOR/SXT/SWAB/JMP/MARK/RTT, команды флагов, HALT..RESET, NOP.
//
// EIS/FIS/VM1 — в PDP11InstrEIS.td / PDP11InstrFIS.td / PDP11InstrVM1.td.
// CodeGen-only варианты по режимам адресации — PDP11InstrCodeGen.td (этап E4).
//
// Семантика флагов (Defs = [PSW]) описана по таблице §1.4 п.4:
//   MOV/CMP/BIT/TST — ставят N Z (MOV не трогает C); CLR — N=V=C=0, Z=1;
//   COM — ставит C; INC/DEC — не трогают C; ADD/SUB/ADC/SBC/ROR/ROL/ASR/ASL —
//   ставят C (и V); SWAB — ставляет N Z по байту результата; SXT — N.
// ADC/SBC читают C (implicit Uses = [PSW] — только у CodeGen-форм ADC_r/
// SBC_r, PDP11InstrCodeGen.td; MC-инструкции неявных операндов не несут).
// ROL/ROR читают C — так же (E3.10: только у CodeGen-форм ROL_r/ROR_r).
// Для MC-слоя Defs влияют только на будущий CodeGen, но фиксируются уже
// здесь, декларативно (ТЗ п.46).
//
//===----------------------------------------------------------------------===//

include "PDP11InstrFormats.td"

//===----------------------------------------------------------------------===//
// Двухоперандные: MOV 01SSDD … SUB 16SSDD (+байтовые 11..15)
//===----------------------------------------------------------------------===//

let Defs = [PSW] in {

// MOV/MOVB: ставят N и Z; C не трогают. Канонические строки отношения
// CodeGenToMC — для CodeGen-форм MOV_rr/rm/mr/im и MOVB_rr/rm/mr/im
// (E3.6, байтовые операции §7.5).
def MOV  : F1<0b0001, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "mov $src, $dst">,
          PDP11MCRel<"MOV", 1>;
def MOVB : F1<0b1001, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "movb $src, $dst">,
          PDP11MCRel<"MOVB", 1>;

// CMP/CMPB: ставят N Z V C.
def CMP  : F1<0b0010, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "cmp $src, $dst">,
          PDP11MCRel<"CMP", 1>;
def CMPB : F1<0b1010, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "cmpb $src, $dst">;

// BIT/BITB: ставляют N Z (C не трогают).
def BIT  : F1<0b0011, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bit $src, $dst">,
          PDP11MCRel<"BIT", 1>;
def BITB : F1<0b1011, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bitb $src, $dst">;

// BIC/BICB: ставляют N Z (C не трогают).
def BIC  : F1<0b0100, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bic $src, $dst">,
          PDP11MCRel<"BIC", 1>;
def BICB : F1<0b1100, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bicb $src, $dst">;

// BIS/BISB: ставляют N Z (C не трогают).
def BIS  : F1<0b0101, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bis $src, $dst">,
          PDP11MCRel<"BIS", 1>;
def BISB : F1<0b1101, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "bisb $src, $dst">;

// ADD/SUB: ставят N Z V C.
def ADD  : F1<0b0110, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "add $src, $dst">,
          PDP11MCRel<"ADD", 1>;
def SUB  : F1<0b1110, (outs), (ins PDP11OpSrc:$src, PDP11OpDst:$dst), "sub $src, $dst">,
          PDP11MCRel<"SUB", 1>;

} // Defs = [PSW]

//===----------------------------------------------------------------------===//
// Однооперандные: CLR 0050DD … ASL 0063DD (+байтовые 1050..1063)
//===----------------------------------------------------------------------===//

let Defs = [PSW] in {

def CLR  : F2<0b0000101000, (outs), (ins PDP11OpDst:$dst), "clr $dst">,
          PDP11MCRel<"CLR", 1>;      // 0o0050
def CLRB : F2<0b1000101000, (outs), (ins PDP11OpDst:$dst), "clrb $dst">,
          PDP11MCRel<"CLRB", 1>;     // 0o1050
def COM  : F2<0b0000101001, (outs), (ins PDP11OpDst:$dst), "com $dst">,
          PDP11MCRel<"COM", 1>;
def COMB : F2<0b1000101001, (outs), (ins PDP11OpDst:$dst), "comb $dst">;
def INC  : F2<0b0000101010, (outs), (ins PDP11OpDst:$dst), "inc $dst">,
          PDP11MCRel<"INC", 1>;
def INCB : F2<0b1000101010, (outs), (ins PDP11OpDst:$dst), "incb $dst">;
def DEC  : F2<0b0000101011, (outs), (ins PDP11OpDst:$dst), "dec $dst">,
          PDP11MCRel<"DEC", 1>;
def DECB : F2<0b1000101011, (outs), (ins PDP11OpDst:$dst), "decb $dst">;
def NEG  : F2<0b0000101100, (outs), (ins PDP11OpDst:$dst), "neg $dst">,
          PDP11MCRel<"NEG", 1>;
def NEGB : F2<0b1000101100, (outs), (ins PDP11OpDst:$dst), "negb $dst">;
// ADC/SBC (E3.3): ставят N Z V C, читают перенос C (цепочки многословных
// ADD/SUB, §7.4). Канонические строки отношения CodeGenToMC — для
// CodeGen-форм ADC_r/SBC_r (PDP11InstrCodeGen.td).
def ADC  : F2<0b0000101101, (outs), (ins PDP11OpDst:$dst), "adc $dst">,
          PDP11MCRel<"ADC", 1>;
def ADCB : F2<0b1000101101, (outs), (ins PDP11OpDst:$dst), "adcb $dst">;
def SBC  : F2<0b0000101110, (outs), (ins PDP11OpDst:$dst), "sbc $dst">,
          PDP11MCRel<"SBC", 1>;
def SBCB : F2<0b1000101110, (outs), (ins PDP11OpDst:$dst), "sbcb $dst">;
def TST  : F2<0b0000101111, (outs), (ins PDP11OpDst:$dst), "tst $dst">,
          PDP11MCRel<"TST", 1>;
def TSTB : F2<0b1000101111, (outs), (ins PDP11OpDst:$dst), "tstb $dst">;
// Сдвиги/вращения однооперандные: канонические строки отношения
// CodeGenToMC — для CodeGen-форм ASL_r/ASR_r/ROL_r/ROR_r (E3.10, §8.1).
def ROR  : F2<0b0000110000, (outs), (ins PDP11OpDst:$dst), "ror $dst">,
          PDP11MCRel<"ROR", 1>;
def RORB : F2<0b1000110000, (outs), (ins PDP11OpDst:$dst), "rorb $dst">;
def ROL  : F2<0b0000110001, (outs), (ins PDP11OpDst:$dst), "rol $dst">,
          PDP11MCRel<"ROL", 1>;
def ROLB : F2<0b1000110001, (outs), (ins PDP11OpDst:$dst), "rolb $dst">;
def ASR  : F2<0b0000110010, (outs), (ins PDP11OpDst:$dst), "asr $dst">,
          PDP11MCRel<"ASR", 1>;
def ASRB : F2<0b1000110010, (outs), (ins PDP11OpDst:$dst), "asrb $dst">;
def ASL  : F2<0b0000110011, (outs), (ins PDP11OpDst:$dst), "asl $dst">,
          PDP11MCRel<"ASL", 1>;
def ASLB : F2<0b1000110011, (outs), (ins PDP11OpDst:$dst), "aslb $dst">;

// SWAB 0003DD: меняет местами байты, ставит N Z.
def SWAB : F2<0b0000000011, (outs), (ins PDP11OpDst:$dst), "swab $dst">,
          PDP11MCRel<"SWAB", 1>;

// SXT 0067DD: расширяет знак N в слово (N=1 -> -1, иначе 0). N и C не
// меняет, Z ставит по результату, V очищает. Каноническая строка отношения
// CodeGenToMC — для CodeGen-формы SXT_r (E3.9: старшее слово делимого DIV).
def SXT  : F2<0b0000110111, (outs), (ins PDP11OpDst:$dst), "sxt $dst">,
          PDP11MCRel<"SXT", 1>;

// JMP 0001DD: безусловный переход; флагов не ставит. Каноническая
// строка отношения CodeGenToMC для JMP_cg (E2.5, BranchRelaxation) и
// JMP_r/JMP_JT (E3.13: brind и таблица переходов).
def JMP  : F2<0b0000000001, (outs), (ins PDP11OpDst:$dst), "jmp $dst">,
          PDP11MCRel<"JMP", 1>;

// MFPS/MTPS (feature mxps, §1.3): пересылка байта PSW.
let Predicates = [HasMXPS] in {
def MFPS : F2<0b1000110111, (outs), (ins PDP11OpDst:$dst), "mfps $dst", FMFPSF>;
def MTPS : F2<0b1000110100, (outs), (ins PDP11OpDst:$dst), "mtps $dst", FMTPSF>;
}

} // Defs = [PSW]

//===----------------------------------------------------------------------===//
// Регистр + операнд: JSR 004RDD, XOR 074RDD
//===----------------------------------------------------------------------===//

// JSR: флагов не ставит. Опкод 0o004 — биты 15-9 (7 бит).
def JSR : F3<0b0000100, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "jsr $opnd_reg, $opnd", FJSRF>,
             PDP11MCRel<"JSR", 1>;

let Defs = [PSW] in {
// XOR 074RDD: ставит N Z C. Каноническая строка отношения CodeGenToMC
// для CodeGen-формы XOR_rr (E3.2: «dst ^= src» — «xor Rsrc, Rdst»).
def XOR : F3<0b0111100, (outs), (ins PDP11RegOp:$opnd_reg, PDP11OpDst:$opnd),
             "xor $opnd_reg, $opnd", FXORF>,
             PDP11MCRel<"XOR", 1>;
}

//===----------------------------------------------------------------------===//
// Коды условий переходов — биты 15-8 слова (§1.3). Базовое слово перехода =
// восьмеричный префикс из ТЗ §1 × 64 (префикс занимает биты 15-6,
// код условия = префикс/8):
//   BR  0004xx → 0o000400 → 1;   BNE 0010 → 0o001000 → 2
//   BEQ 0014   → 0o001400 → 3;   BGE 0020 → 0o002000 → 4
//   BLT 0024   → 0o002400 → 5;   BGT 0030 → 0o003000 → 6
//   BLE 0034   → 0o003400 → 7;   BPL 1000 → 0o100000 → 128
//   BMI 1004 → 129; BHI 1010 → 130; BLOS 1014 → 131; BVC 1020 → 132;
//   BVS 1024 → 133; BCC/BHIS 1030 → 134; BCS/BLO 1034 → 135.
//===----------------------------------------------------------------------===//

def BR   : FBr<1,   "br $offs">,   PDP11MCRel<"BR", 1>;
def BNE  : FBr<2,   "bne $offs">,  PDP11MCRel<"BNE", 1>;
def BEQ  : FBr<3,   "beq $offs">,  PDP11MCRel<"BEQ", 1>;
def BGE  : FBr<4,   "bge $offs">,  PDP11MCRel<"BGE", 1>;
def BLT  : FBr<5,   "blt $offs">,  PDP11MCRel<"BLT", 1>;
def BGT  : FBr<6,   "bgt $offs">,  PDP11MCRel<"BGT", 1>;
def BLE  : FBr<7,   "ble $offs">,  PDP11MCRel<"BLE", 1>;
def BPL  : FBr<128, "bpl $offs">,  PDP11MCRel<"BPL", 1>;
def BMI  : FBr<129, "bmi $offs">,  PDP11MCRel<"BMI", 1>;
def BHI  : FBr<130, "bhi $offs">,  PDP11MCRel<"BHI", 1>;
def BLOS : FBr<131, "blos $offs">, PDP11MCRel<"BLOS", 1>;
def BVC  : FBr<132, "bvc $offs">,  PDP11MCRel<"BVC", 1>;
def BVS  : FBr<133, "bvs $offs">,  PDP11MCRel<"BVS", 1>;
def BCC  : FBr<134, "bcc $offs">,  PDP11MCRel<"BCC", 1>;
def BCS  : FBr<135, "bcs $offs">,  PDP11MCRel<"BCS", 1>;

//===----------------------------------------------------------------------===//
// SOB 077RNN — переход назад, если регистр не стал нулём (§1.3). Флагов
// НЕ ставит (счётчик уменьшается на 1; ветвь — пока он не нулём).
// Каноническая строка отношения CodeGenToMC — для CodeGen-формы SOB_cg
// (E3.11, §8.1: ветвь цикла сдвига; строит проход PDP11FormSOB).
//===----------------------------------------------------------------------===//

def SOB : FSOB<"sob $sob_reg, $offs">, PDP11MCRel<"SOB", 1>;

//===----------------------------------------------------------------------===//
// RTS 00020R — возврат из подпрограммы.
//===----------------------------------------------------------------------===//

def RTS : FReg<0b0000000010000, (outs), (ins GR16:$reg), "rts $reg", FRTSF>,
         PDP11MCRel<"RTS", 1>;

//===----------------------------------------------------------------------===//
// MARK 0064NN — очистка параметров со стека (в CodeGen не используется,
// §7.3; поддерживается для ассемблирования/дизассемблирования).
//===----------------------------------------------------------------------===//

def MARK : FMARK<"mark $offs">;

//===----------------------------------------------------------------------===//
// EMT 104000-104377 — 8-битный код системного вызова (полный диапазон).
// (TRAP 1044NN — в конце файла: 10-битный опкод + 6-битный код.)
//===----------------------------------------------------------------------===//

def EMT : FEMT<"emt $offs">;

class FTRAP<string asm> : PDP11Inst<(outs), (ins u6imm:$offs), asm, FTRAPF> {
  bits<6> offs;
  let Inst{15-6} = 0b1000100100;   // 0o1044
  let Inst{5-0}  = offs;
}

// TRAP 104400-104777 — 6-битный код.
def TRAP : FTRAP<"trap $offs">;

//===----------------------------------------------------------------------===//
// Безоперандные: HALT..RTT, NOP, команды флагов
//===----------------------------------------------------------------------===//

def HALT  : FZ<0,     "halt">;
def WAIT  : FZ<1,     "wait">;
def RTI   : FZ<2,     "rti">;
def BPT   : FZ<3,     "bpt">;
def IOT   : FZ<4,     "iot">;
def RESET : FZ<5,     "reset">;
def RTT   : FZ<6,     "rtt">;

def NOP   : FZ<160,   "nop">;   // 0o000240

// Команды работы с флагами (§1.3): CLC 000241 … SCC 000277.
let Defs = [PSW] in {
def CLC : FZ<161, "clc">, PDP11MCRel<"CLC", 1>;   // 0o000241
def CLV : FZ<162, "clv">;   // 0o000242
def CLZ : FZ<164, "clz">;   // 0o000244
def CLN : FZ<168, "cln">;   // 0o000250
def CCC : FZ<175, "ccc">;   // 0o000257
def SEC : FZ<177, "sec">;   // 0o000261
def SEV : FZ<178, "sev">;   // 0o000262
def SEZ : FZ<180, "sez">;   // 0o000264
def SEN : FZ<184, "sen">;   // 0o000270
def SCC : FZ<191, "scc">;   // 0o000277
}
