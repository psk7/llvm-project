//===-- PDP11.td - Описание цели PDP-11 ------------------------*- tablegen -*===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Точка входа TableGen для цели PDP-11. Структура и решения — PDP11.md §5.
//
//===----------------------------------------------------------------------===//

include "llvm/Target/Target.td"

//===----------------------------------------------------------------------===//
// Features (PDP11.md §5.1)
//===----------------------------------------------------------------------===//

def FeatureMUL
  : SubtargetFeature<"mul", "HasMUL", "true",
                     "Команда MUL (без остальной EIS, как у К1801ВМ1Г)">;

def FeatureEIS
  : SubtargetFeature<"eis", "HasEIS", "true",
                     "Расширенный набор EIS: MUL, DIV, ASH, ASHC",
                     [FeatureMUL]>;

def FeatureFIS
  : SubtargetFeature<"fis", "HasFIS", "true",
                     "Плавающая арифметика FIS (формат DEC F)">;

def FeatureMXPS
  : SubtargetFeature<"mxps", "HasMXPS", "true",
                     "Команды MFPS/MTPS">;

def FeatureVM1
  : SubtargetFeature<"vm1", "HasVM1", "true",
                     "Собственные команды К1801ВМ1 (START, STEP, ...)">;

def FeatureOctalAsm
  : SubtargetFeature<"octal-asm", "OctalAsm", "true",
                     "Числа без суффикса в ассемблере — восьмеричные">;

//===----------------------------------------------------------------------===//
// Предикаты. AssemblerPredicate даёт сообщения вида
// «instruction requires 'eis'» при использовании команды без feature.
//===----------------------------------------------------------------------===//

def HasMUL  : Predicate<"Subtarget->hasMUL()">,
              AssemblerPredicate<(all_of FeatureMUL)>;
def HasEIS  : Predicate<"Subtarget->hasEIS()">,
              AssemblerPredicate<(all_of FeatureEIS)>;
def HasFIS  : Predicate<"Subtarget->hasFIS()">,
              AssemblerPredicate<(all_of FeatureFIS)>;
def HasMXPS : Predicate<"Subtarget->hasMXPS()">,
              AssemblerPredicate<(all_of FeatureMXPS)>;
def HasVM1  : Predicate<"Subtarget->hasVM1()">,
              AssemblerPredicate<(all_of FeatureVM1)>;

//===----------------------------------------------------------------------===//
// Процессоры (PDP11.md §5.1, [СОГЛАСОВАНО])
//
//   generic — база PDP-11/40 (SOB, XOR, SXT, MARK, RTT) без расширений;
//   vm1a   — К1801ВМ1А (= generic + MFPS/MTPS + собственные команды);
//   vm1g   — К1801ВМ1Г = vm1a + MUL;
//   lsi11  — DEC LSI-11 (11/03): +MFPS/MTPS; расширения — через -mattr.
//===----------------------------------------------------------------------===//

def : ProcessorModel<"generic", NoSchedModel, [FeatureOctalAsm]>;
def : ProcessorModel<"vm1a",   NoSchedModel, [FeatureOctalAsm, FeatureMXPS, FeatureVM1]>;
def : ProcessorModel<"vm1g",    NoSchedModel, [FeatureOctalAsm, FeatureMXPS, FeatureVM1, FeatureMUL]>;
def : ProcessorModel<"lsi11",   NoSchedModel, [FeatureOctalAsm, FeatureMXPS]>;

//===----------------------------------------------------------------------===//
// Регистры
//===----------------------------------------------------------------------===//

include "PDP11RegisterInfo.td"
include "PDP11CallingConv.td"

//===----------------------------------------------------------------------===//
// Инструкции
//===----------------------------------------------------------------------===//

include "PDP11InstrInfo.td"
include "PDP11InstrEIS.td"
include "PDP11InstrFIS.td"
include "PDP11InstrVM1.td"
include "PDP11InstrCodeGen.td"

defm : RemapAllTargetPseudoPointerOperands<GR16>;

def PDP11InstrInfo : InstrInfo;

//===----------------------------------------------------------------------===//
// Ассемблерный вывод. PassSubtarget — методы печати получают STI
// (современный стиль; см. AsmWriter::PassSubtarget в Target.td).
//===----------------------------------------------------------------------===//

def PDP11AsmWriter : AsmWriter {
  string AsmWriterClassName = "InstPrinter";
  int PassSubtarget = 1;
}

//===----------------------------------------------------------------------===//
// Ассемблерный парсер: полностью ручной (PDP11.md §6.3); сгенерированный
// матчер не используется, поэтому описываем только факт его наличия.
//===----------------------------------------------------------------------===//

def PDP11AsmParser : AsmParser {
  let AllowDuplicateRegisterNames = 1;
}

//===----------------------------------------------------------------------===//
// Декларация цели
//===----------------------------------------------------------------------===//

def PDP11 : Target {
  let InstructionSet = PDP11InstrInfo;
  let AssemblyParsers = [PDP11AsmParser];
}
