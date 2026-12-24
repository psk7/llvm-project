//===-- PDP11AsmParser.cpp - Разбор ассемблера PDP-11 -------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Полностью ручной парсер ассемблера PDP-11 (PDP11.md §6.3): генерируемый
// TableGen матчер не используется (комбинаторика режимов адресации
// обрабатывается напрямую).
//
// Поддерживаемые формы операндов (§1.2):
//   Rn, @Rn, (Rn), (Rn)+, @(Rn)+, -(Rn), @-(Rn),
//   X(Rn), @X(Rn), #n, @#A, A, @A
// а также простые регистры (JSR/SOB/RTS/FIS), числа (MARK/EMT/TRAP) и
// цели переходов (Bcc/SOB).
//
// Порядок операндов «регистр + операнд» (§0 п.4: MACRO-11 / GNU as):
// JSR/XOR — «jsr R,dst» (регистр ПЕРВЫЙ); EIS MUL/DIV/ASH/ASHC —
// «mul src,R» (регистр ВТОРОЙ). До E3.7 EIS-четвёрка разбиралась как
// JSR/XOR, и первый операнд не проверялся на «голый регистр»: текст
// «mul #3,r1» собирался молча в «mul PC,R1» (E1.3..E3.6; исправлено в
// E3.7 — первым шагом, порождающим EIS из CodeGen).
//
// Регистронезависимые мнемоники; алиасы BHIS=BCC, BLO=BCS.
// Feature-гейтинг: mul/eis/fis/mxps/vm1 с сообщением
// «instruction requires: <feature>».
//
// Восьмеричные константы MACRO-11 — E1.4 (§6.3): «голые» числа восьмеричные,
// «N.» — десятичные, «0x» — шестнадцатеричные (лексер AsmLexer, флаг
// LexMacro11Integers; отключение -pdp11-asm-octal=false; директива .radix).
// Локальные метки MACRO-11 «n$» — E1.5 (§18): блоки, привatisation в
// невидимые .Lpdp11$<блок>$<n>, .enabl/.dsabl lsb, ссылки вперёд/назад.
// Модель-зависимые формы — E1.6 (§1.4 п.3): (а)–(д) принимаются
// с предупреждением (-pdp11-warn-model-dependent=false отключает),
// (е) JMP Rn / JSR R,Rn — ошибка; проверка — общий предикат
// PDP11MCChecks (§9.3 п.3). Константные доп. слова вне 16 бит —
// ошибка (ранее молчаливо усекались эмиттером).
//
//===----------------------------------------------------------------------===//

#include "MCTargetDesc/PDP11BaseInfo.h"
#include "MCTargetDesc/PDP11MCChecks.h"
#include "MCTargetDesc/PDP11MCTargetDesc.h"
#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/ADT/SmallString.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCExpr.h"
#include "llvm/MC/MCInst.h"
#include "llvm/MC/MCInstrInfo.h"
#include "llvm/MC/MCParser/AsmLexer.h"
#include "llvm/MC/MCParser/MCParsedAsmOperand.h"
#include "llvm/MC/MCParser/MCTargetAsmParser.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCStreamer.h"
#include "llvm/MC/MCSubtargetInfo.h"
#include "llvm/MC/MCSymbol.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Casting.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/Compiler.h"
#include "llvm/Support/raw_ostream.h"
#include <cstdint>
#include <optional>

using namespace llvm;

// Восьмеричный лексинг MACRO-11 (PDP11.md §6.3): по умолчанию включён —
// «голые» числа читаются восьмерично, «N.» — десятично, «0x» —
// шестнадцатерично. Опция `-mllvm -pdp11-asm-octal=false` возвращает
// стандартную десятичную интерпретацию (совместимость с GNU-стилем);
// директива «.radix» при выключенной опции недоступна.
static cl::opt<bool> PDP11AsmOctal(
    "pdp11-asm-octal",
    cl::desc("PDP-11: lex bare integers as MACRO-11 octal "
             "('N.' is decimal, '0x' is hex)"),
    cl::init(true));

// Предупреждения о модель-зависимых формах (§1.4 п.3, (а)–(д)): их
// результат различается между моделями PDP-11 и не подтверждён для
// ВМ1, поэтому ассемблер принимает их только предупреждая. Опция
// отключает предупреждения (сборки «под конкретную модель»);
// для llc/clang — через -mllvm, llvm-mc принимает имя напрямую.
// Форма (е) — ошибка всегда и опцией не отключается.
static cl::opt<bool> PDP11WarnModelDependent(
    "pdp11-warn-model-dependent",
    cl::desc("PDP-11: warn about model-dependent operand combinations "
             "(PDP11.md 1.4.3 (a)-(d))"),
    cl::init(true));

// Коды инструкций/регистров из TableGen.
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

// Feature-константы (FeatureMUL и т.п.) из TableGen.
#define GET_SUBTARGETINFO_ENUM
#include "PDP11GenSubtargetInfo.inc"

namespace {

/// Разобранный операнд строки ассемблера.
class PDP11Operand : public MCParsedAsmOperand {
public:
  enum KindTy {
    k_Tok,        ///< мнемоника (нулевой элемент списка)
    k_Reg,        ///< простой регистр (JSR R, SOB R, RTS R, FIS R)
    k_GenOp,      ///< общий операнд: {mode, reg, ext}
    k_Imm,        ///< число или выражение (MARK/EMT/TRAP, цели переходов)
    k_LocalLabel  ///< определение локальной метки MACRO-11 «n$:» (§18, E1.5)
  };

private:
  KindTy Kind;

  struct GenOpTy {
    unsigned Mode;        ///< код режима 0..7
    MCRegister Reg;       ///< физический регистр (R0..R7/SP/PC)
    const MCExpr *Ext;    ///< доп. слово (может быть nullptr — без доп. слова)
  };

  union {
    StringRef Tok;
    MCRegister Reg;
    GenOpTy GenOp;
    const MCExpr *Imm;
    uint64_t LabelN;      ///< номер локальной метки «n$» (десятичный)
  };

  SMLoc Start, End;

public:
  PDP11Operand(StringRef T, SMLoc const &S)
      : Kind(k_Tok), Tok(T), Start(S), End(S) {}
  PDP11Operand(KindTy K, MCRegister R, SMLoc const &S, SMLoc const &E)
      : Kind(K), Reg(R), Start(S), End(E) {}
  PDP11Operand(unsigned Mode, MCRegister R, const MCExpr *Ext, SMLoc const &S,
               SMLoc const &E)
      : Kind(k_GenOp), GenOp({Mode, R, Ext}), Start(S), End(E) {}
  PDP11Operand(const MCExpr *Expr, SMLoc const &S, SMLoc const &E)
      : Kind(k_Imm), Imm(Expr), Start(S), End(E) {}
  PDP11Operand(KindTy K, uint64_t N, SMLoc const &S, SMLoc const &E)
      : Kind(K), LabelN(N), Start(S), End(E) {}

  /// Общий операнд -> три MCOperand (mode, reg, ext) — контракт GenOp (§6.1).
  void addGenOpOperands(MCInst &Inst) const {
    assert(Kind == k_GenOp && "Ожидался общий операнд");
    Inst.addOperand(MCOperand::createImm(GenOp.Mode));
    Inst.addOperand(MCOperand::createReg(GenOp.Reg));
    // Доп. слово: константное выражение -> imm (для октальной печати),
    // иначе — выражение (фиксация вычислит значение).
    // ИСКЛЮЧЕНИЕ — относительные режимы 67/77 (режимы 6/7 с базой PC):
    // значение доп. слова = A-(PC после слова) и зависит от адреса
    // инструкции, поэтому даже чистая константа обязана идти
    // ВЫРАЖЕНИЕМ-фиксацией fixup_pdp11_pc16; сворачивание в imm писало
    // бы в код сырую константу (баг, найден при наборе E1.7:
    // «mov 170000,r5» собирался с ext=170000 вместо 167774).
    if (GenOp.Ext == nullptr) {
      Inst.addOperand(MCOperand::createImm(0));
    } else if (GenOp.Reg == PDP11::R7 &&
               (GenOp.Mode == PDP11::encodeMode(PDP11::AM_Rel) ||
                GenOp.Mode == PDP11::encodeMode(PDP11::AM_RelD)) &&
               isa<MCConstantExpr>(GenOp.Ext)) {
      Inst.addOperand(MCOperand::createExpr(GenOp.Ext));
    } else if (const auto *CE = dyn_cast<MCConstantExpr>(GenOp.Ext)) {
      Inst.addOperand(MCOperand::createImm(CE->getValue()));
    } else {
      Inst.addOperand(MCOperand::createExpr(GenOp.Ext));
    }
  }

  void addRegOperands(MCInst &Inst) const {
    assert(Kind == k_Reg && "Ожидался регистр");
    Inst.addOperand(MCOperand::createReg(Reg));
  }

  void addImmOperands(MCInst &Inst) const {
    assert(Kind == k_Imm && "Ожидалось число/выражение");
    if (const auto *CE = dyn_cast<MCConstantExpr>(Imm))
      Inst.addOperand(MCOperand::createImm(CE->getValue()));
    else
      Inst.addOperand(MCOperand::createExpr(Imm));
  }

  KindTy getKind() const { return Kind; }
  MCRegister getReg() const override { return Reg; }
  const MCExpr *getImm() const { return Imm; }
  const MCExpr *getExt() const { return GenOp.Ext; }
  unsigned getMode() const { return GenOp.Mode; }
  MCRegister getGenReg() const { return GenOp.Reg; }
  StringRef getToken() const { return Tok; }
  uint64_t getLocalLabel() const { return LabelN; }

  //--- Реализация интерфейса MCParsedAsmOperand ---
  bool isToken() const override { return Kind == k_Tok; }
  bool isImm() const override { return Kind == k_Imm; }
  bool isReg() const override { return Kind == k_Reg; }
  bool isMem() const override { return false; }
  SMLoc getStartLoc() const override { return Start; }
  SMLoc getEndLoc() const override { return End; }

  void print(raw_ostream &OS, const MCAsmInfo &MAI) const override {
    OS << "PDP11Operand(kind=" << Kind << ")";
  }

  static std::unique_ptr<PDP11Operand> createTok(StringRef T, SMLoc S) {
    return std::make_unique<PDP11Operand>(T, S);
  }
  static std::unique_ptr<PDP11Operand> createReg(MCRegister R, SMLoc S,
                                                  SMLoc E) {
    return std::make_unique<PDP11Operand>(k_Reg, R, S, E);
  }
  static std::unique_ptr<PDP11Operand>
  createGenOp(unsigned Mode, MCRegister R, const MCExpr *Ext, SMLoc S,
              SMLoc E) {
    return std::make_unique<PDP11Operand>(Mode, R, Ext, S, E);
  }
  static std::unique_ptr<PDP11Operand> createImm(const MCExpr *Expr, SMLoc S,
                                                  SMLoc E) {
    return std::make_unique<PDP11Operand>(Expr, S, E);
  }
  /// Маркер определения локальной метки «n$:» (§18): сам символ
  /// создаётся и эмитится в matchAndEmitInstruction.
  static std::unique_ptr<PDP11Operand> createLocalLabel(uint64_t N, SMLoc S,
                                                        SMLoc E) {
    return std::make_unique<PDP11Operand>(k_LocalLabel, N, S, E);
  }
};

/// Парсер ассемблера PDP-11.
class PDP11AsmParser : public MCTargetAsmParser {
  MCAsmParser &Parser;
  const MCRegisterInfo *MRI;

  //===--------------------------------------------------------------------===//
  // Локальные метки MACRO-11 «n$» (PDP11.md §18, E1.5)
  //===--------------------------------------------------------------------===//
  /// Счётчик блоков локальных символов (блок = область видимости «n$»).
  unsigned LSBBlock = 0;
  /// Действие «.enabl lsb»: обычные метки не разрывают блок до «.dsabl lsb».
  bool LSBIgnoreLabels = false;
  /// Номера «n$», определённые в текущем блоке.
  SmallVector<unsigned, 16> LSBDefined;
  /// Незакрытые ссылки текущего блока: {номер, позиция первой ссылки}.
  SmallVector<std::pair<unsigned, SMLoc>, 16> LSBPending;

  bool matchAndEmitInstruction(SMLoc IDLoc, unsigned &Opcode,
                                OperandVector &Operands, MCStreamer &Out,
                                uint64_t &ErrorInfo,
                                bool MatchingInlineAsm) override;

  bool parseRegister(MCRegister &Reg, SMLoc &StartLoc, SMLoc &EndLoc) override;
  ParseStatus tryParseRegister(MCRegister &Reg, SMLoc &StartLoc,
                               SMLoc &EndLoc) override;

  bool parseInstruction(ParseInstructionInfo &Info, StringRef Name,
                        SMLoc NameLoc, OperandVector &Operands) override;

  ParseStatus parseDirective(AsmToken DirectiveID) override;

  /// «n$» не отдаём общему механизму меток (§18): иначе будет создан
  /// НЕприватный символ «10$», попадающий в таблицу символов ELF.
  /// Определение обрабатывает сам PDP11AsmParser (parseInstruction).
  bool isLabel(AsmToken &Token) override;

  /// Обычная (неприватная) метка закрывает блок локальных символов (§18);
  /// имена с «.» (метки компилятора) и временные (directional «1:») — нет.
  void onLabelParsed(MCSymbol *Symbol) override;

  /// Конец файла закрывает последний блок: незакрытые ссылки — ошибка.
  void onEndOfFile() override;

  /// Разбор одного операнда (GenOp / регистр / число/выражение).
  bool parseOneOperand(OperandVector &Operands);

  /// Разбор общего операнда GenOp — все формы §1.2.
  bool parseGenOp(OperandVector &Operands);

  /// Разбор простого регистра.
  bool parseSimpleReg(OperandVector &Operands);

  /// Разбор числа/выражения (переходы, MARK/EMT/TRAP).
  bool parseExprOperand(OperandVector &Operands);

  /// Ручной парсер: инфраструктура генерированного матчера
  /// (карта операндов/ограничения) не используется.
  void convertToMapAndConstraints(unsigned Kind,
                                 const OperandVector &Operands) override {}

  /// Сообщение об ошибке в позиции текущего токена.
  bool TokError(const char *Msg);

  /// Ожидание закрывающей скобки «)».
  bool expectRParen(SMLoc Loc);

  /// Текст — имя локальной метки MACRO-11 «цифры$»? Возвращает десятичный
  /// номер (по тексту, не зависит от radix — §18 и урок §5.32).
  static bool isMacro11LocalLabel(StringRef Text, uint64_t &N);

  /// Разбор и проверка номера «n$» (диапазон 1..65535, §18).
  /// По ошибке печатает диагностику и возвращает false.
  bool parseLocalLabelNumber(StringRef Text, SMLoc Loc, uint64_t &N) const;

  /// Приватный символ блока для метки «n$»: «.Lpdp11$<блок>$<n>».
  /// Имя начинается с «.L», поэтому в таблицу символов ELF не попадает.
  /// Незакрытая ссылка регистрируется в LSBPending.
  MCSymbol *getOrCreateLSBSymbol(uint64_t N, SMLoc RefLoc);

  /// Определение «n$:» (из matchAndEmitInstruction): регистрация в
  /// блоке (повторное определение — ошибка) и emitLabel.
  bool emitLSBLabelDefinition(uint64_t N, SMLoc Loc, MCStreamer &Out);

  /// Закрытие блока локальных символов (§18): незакрытые ссылки —
  /// ошибка с позицией первой; сброс таблиц и новый номер блока.
  void closeLSBBlock();

  /// Разбор выражения с поддержкой ссылок «n$» (§18): токен-идентификатор
  /// вида «цифры$» превращается в ссылку на приватный символ текущего
  /// блока; иначе — общий parseExpression. Применяется во всех позициях
  /// операндов и в списках .word/.short/.byte.
  bool parseLSBAwareExpression(const MCExpr *&E, SMLoc &EndLoc);

  /// Диагностика модель-зависимых форм (§1.4 п.3) по собранной MCInst:
  /// (е) — ошибка (возврат true), (а)–(д) — предупреждения в позиции
  /// соответствующего операнда (отключается
  /// -pdp11-warn-model-dependent=false). Предикат — общий для MC-слоя
  /// PDP11MCChecks::findModelDependent (§9.3 п.3).
  bool reportModelDependentForms(const MCInst &Inst,
                                 const OperandVector &Operands, size_t Base,
                                 SMLoc IDLoc);

  /// Константное доп. слово обязано влезать в 16 бит (значения
  /// −32768..65535): усечение ранее происходило молча в эмиттере
  /// (§3.4, диагностика переполнения imm). Символьные выражения не
  /// проверяются — их значения вычисляет фиксация/линкер.
  bool checkExtWordRange(const MCExpr *E, SMLoc Loc);

  /// Неудача разбора целевой директивы → ParseStatus::Failure с
  /// ГАРАНТИРОВАННЫМ pending error (E2.6). Контракт AsmParser::
  /// parseStatement: «Failure ⇔ hasPendingError()» (assert в отладочной
  /// сборке). Лексическая ошибка — токет Error в лексере (например, цифры
  /// 8/9 в восьмеричном режиме) — сама по себе pending error НЕ создаёт:
  /// parsePrimaryExpr на ней просто возвращает true, рассчитывая, что токен
  /// дойдёт до главного цикла parseStatement; для целевой директивы это
  /// нарушало контракт (краш на «.short 8» — пойман двойной проверкой
  /// синтаксиса вывода llc). Лексическая ошибка превращается в pending
  /// штатным способом (MCAsmParser::addErrorSuffix); если ошибки нет
  /// вовсе — выдаётся Msg.
  ParseStatus directiveFailure(const Twine &Msg);

  MCAsmParser &getParser() const { return Parser; }
  AsmLexer &getLexer() const { return Parser.getLexer(); }

public:
  PDP11AsmParser(const MCSubtargetInfo &STI, MCAsmParser &Parser,
                 const MCInstrInfo &MII)
      : MCTargetAsmParser(STI, MII), Parser(Parser) {
    MCAsmParserExtension::Initialize(Parser);
    MRI = getContext().getRegisterInfo();
    // Доступные feature-биты (для гейтинга инструкций расширений).
    setAvailableFeatures(STI.getFeatureBits());
    // Восьмеричный лексинг MACRO-11 (§6.3): включён по умолчанию,
    // отключается опцией -pdp11-asm-octal=false (для остальных таргетов
    // флаг лексера не выставляется вовсе).
    getLexer().setLexMacro11Integers(PDP11AsmOctal);
  }
};

/// Сопоставление имени регистра (регистронезависимо): r0..r7, sp, pc.
/// Возвращает физический регистр или nullopt.
static std::optional<MCRegister> matchRegName(StringRef Name) {
  std::string Lower = Name.lower();
  MCRegister Found = MCRegister::NoRegister;
  if (Lower == "r0")
    Found = PDP11::R0;
  else if (Lower == "r1")
    Found = PDP11::R1;
  else if (Lower == "r2")
    Found = PDP11::R2;
  else if (Lower == "r3")
    Found = PDP11::R3;
  else if (Lower == "r4")
    Found = PDP11::R4;
  else if (Lower == "r5")
    Found = PDP11::R5;
  else if (Lower == "sp" || Lower == "r6")
    Found = PDP11::R6;
  else if (Lower == "pc" || Lower == "r7")
    Found = PDP11::R7;
  if (Found == MCRegister::NoRegister)
    return std::nullopt;
  return Found;
}

/// Имя регистра для текста диагностики по индексу 0..7
/// (6 = SP, 7 = PC — PDP11BaseInfo.h). Печать как в ассемблере:
/// R0..R5, SP, PC.
static StringRef regNameByIdx(unsigned Idx) {
  static constexpr StringRef Names[] = {"R0", "R1", "R2", "R3",
                                        "R4", "R5", "SP", "PC"};
  assert(Idx <= PDP11::PCRegIdx && "Индекс регистра вне 0..7");
  return Names[Idx];
}

/// Текст — имя локальной метки MACRO-11 «цифры$» (§18)? Номер всегда
/// ДЕСЯТИЧНЫЙ по тексту и не зависит ни от radix, ни от маркера точки
/// («10$» == «010$» — метка 10); диапазон 1..65535 проверяется выше.
/// При переполнении возвращает заведомо недопустимый номер (70000),
/// который диагностируется как «вне диапазона».
bool PDP11AsmParser::isMacro11LocalLabel(StringRef Text, uint64_t &N) {
  N = 0;
  if (!Text.ends_with("$"))
    return false;
  StringRef Digits = Text.drop_back(1);
  if (Digits.empty())
    return false;
  for (char C : Digits)
    if (C < '0' || C > '9')
      return false;
  // Переполнение uint64 практически недостижимо, но на всякий случай
  // отнесём номер к заведомо недопустимым.
  if (Digits.getAsInteger(10, N))
    N = 70000;
  return true;
}

bool PDP11AsmParser::parseLocalLabelNumber(StringRef Text, SMLoc Loc,
                                           uint64_t &N) const {
  // isMacro11LocalLabel уже подтверждён вызывающим; здесь — диапазон §18.
  if (N < 1 || N > 65535) {
    SmallString<72> Msg;
    raw_svector_ostream(Msg) << "номер локальной метки «" << Text
                             << "» вне диапазона 1..65535";
    getParser().Error(Loc, Msg.str());
    return false;
  }
  return true;
}

/// Текущий лексический токен — регистр? (без потребления)

//===----------------------------------------------------------------------===//
// Разбор операндов
//===----------------------------------------------------------------------===//

bool PDP11AsmParser::parseRegister(MCRegister &Reg, SMLoc &StartLoc,
                                   SMLoc &EndLoc) {
  auto R = tryParseRegister(Reg, StartLoc, EndLoc);
  if (R.isSuccess())
    return false;
  return true; // ошибка: не регистр
}

ParseStatus PDP11AsmParser::tryParseRegister(MCRegister &Reg, SMLoc &StartLoc,
                                              SMLoc &EndLoc) {
  StartLoc = getLexer().getLoc();
  if (getLexer().isNot(AsmToken::Identifier))
    return ParseStatus::NoMatch;

  auto R = matchRegName(getLexer().getTok().getString());
  if (!R)
    return ParseStatus::NoMatch;

  EndLoc = getLexer().getLoc();
  getLexer().Lex(); // потребляем имя регистра
  Reg = *R;
  return ParseStatus::Success;
}

bool PDP11AsmParser::TokError(const char *Msg) {
  getParser().Error(getLexer().getLoc(), Msg);
  return true;
}

bool PDP11AsmParser::expectRParen(SMLoc Loc) {
  if (getLexer().isNot(AsmToken::RParen)) {
    getParser().Error(getLexer().getLoc(), "ожидается «)»");
    return true;
  }
  getLexer().Lex();
  return false;
}

//===----------------------------------------------------------------------===//
// Локальные метки MACRO-11 «n$» (§18)
//===----------------------------------------------------------------------===//

bool PDP11AsmParser::isLabel(AsmToken &Token) {
  // «n$» (в режиме MACRO-11) не отдаём общему механизму меток: parseSymbol
  // создал бы НЕприватный символ «10$», попадающий в таблицу символов ELF,
  // а ссылка «BNE 10$» уходила бы на другой (.Lpdp11$…) символ. Обрабатывает
  // определение сам парсер — parseInstruction/matchAndEmitInstruction.
  if (PDP11AsmOctal && Token.is(AsmToken::Identifier)) {
    uint64_t N;
    if (isMacro11LocalLabel(Token.getString(), N))
      return false;
  }
  return true;
}

void PDP11AsmParser::onLabelParsed(MCSymbol *Symbol) {
  // Закрытие блока локальных символов (§18): обычная метка начинает
  // новый блок. НЕ закрывают блок:
  //  * имена, начинающиеся с «.» — метки компилятора (.L…) и наши
  //    приватные «.Lpdp11$…» (иначе смешение с кодом компилятора
  //    ломало бы блоки);
  //  * временные символы — GNU-directional «1:» (их имена не имеют
  //    «.»-префикса, но это тоже локальные метки — «наравне», §18);
  //  * любые метки при действующем «.enabl lsb».
  if (LSBIgnoreLabels)
    return;
  if (Symbol->isTemporary())
    return;
  if (Symbol->getName().starts_with("."))
    return;
  closeLSBBlock();
}

void PDP11AsmParser::onEndOfFile() {
  // Последний блок закрывается концом файла: незакрытые ссылки — ошибка.
  closeLSBBlock();
}

MCSymbol *PDP11AsmParser::getOrCreateLSBSymbol(uint64_t N, SMLoc RefLoc) {
  // Приватное детерминированное имя: ссылка и определение в одном блоке
  // сходятся на одном символе; «.L»-префикс исключает его из ELF symtab.
  SmallString<40> Name;
  raw_svector_ostream(Name) << ".Lpdp11$" << LSBBlock << "$" << N;
  MCSymbol *Sym = getContext().getOrCreateSymbol(Name);
  // Определённая метка не требует отложенной проверки; для прочих
  // запоминаем позицию ПЕРВОЙ ссылки (для диагностики при закрытии).
  if (!is_contained(LSBDefined, (unsigned)N) &&
      none_of(LSBPending, [N](const auto &P) { return P.first == N; }))
    LSBPending.push_back({(unsigned)N, RefLoc});
  return Sym;
}

bool PDP11AsmParser::emitLSBLabelDefinition(uint64_t N, SMLoc Loc,
                                            MCStreamer &Out) {
  // Повторное определение в том же блоке — ошибка (§18).
  if (is_contained(LSBDefined, (unsigned)N)) {
    SmallString<72> Msg;
    raw_svector_ostream(Msg) << "локальная метка «" << N
                             << "$» уже определена в этом блоке";
    getParser().Error(Loc, Msg.str());
    return true;
  }
  // Регистрируем определение ДО создания символа: getOrCreateLSBSymbol
  // записывает в незакрытые ссылки только неопределённые метки.
  LSBDefined.push_back((unsigned)N);
  // Ссылки на n в этом блоке закрыты определением.
  llvm::erase_if(LSBPending,
                 [N](const auto &P) { return P.first == (unsigned)N; });
  MCSymbol *Sym = getOrCreateLSBSymbol(N, Loc);
  Out.emitLabel(Sym, Loc);
  return false;
}

void PDP11AsmParser::closeLSBBlock() {
  // Незакрытые ссылки — ошибка с позицией первой (§18).
  if (!LSBPending.empty()) {
    auto [N, Loc] = LSBPending.front();
    SmallString<80> Msg;
    raw_svector_ostream(Msg) << "локальная метка «" << N
                             << "$» не определена в блоке";
    getParser().Error(Loc, Msg.str());
  }
  LSBPending.clear();
  LSBDefined.clear();
  ++LSBBlock;
}

bool PDP11AsmParser::parseLSBAwareExpression(const MCExpr *&E,
                                             SMLoc &EndLoc) {
  // Ссылка на локальную метку MACRO-11 — идентификатор «цифры$».
  // Общий parsePrimaryExpr создал бы по этому имени неприватный символ
  // «10$», поэтому перехватываем до него (§18).
  if (PDP11AsmOctal && getLexer().is(AsmToken::Identifier)) {
    uint64_t N;
    if (isMacro11LocalLabel(getLexer().getTok().getString(), N)) {
      SMLoc StartLoc = getLexer().getLoc();
      if (!parseLocalLabelNumber(getLexer().getTok().getString(), StartLoc,
                                 N))
        return true;
      MCSymbol *Sym = getOrCreateLSBSymbol(N, StartLoc);
      getLexer().Lex(); // «n$»
      E = MCSymbolRefExpr::create(Sym, getContext());
      EndLoc = getLexer().getLoc();
      return false;
    }
  }
  return getParser().parseExpression(E, EndLoc);
}

//===----------------------------------------------------------------------===//
// Модель-зависимые формы (§1.4 п.3) и диапазон доп. слова
//===----------------------------------------------------------------------===//

bool PDP11AsmParser::checkExtWordRange(const MCExpr *E, SMLoc Loc) {
  // Проверяются только константы (§3.4): «#70000.», «70000.(R0)».
  // Выражения с символами уходят фиксацией — их диапазон контролирует
  // линкер; цели переходов имеют собственные фиксации/релаксацию.
  const auto *CE = dyn_cast<MCConstantExpr>(E);
  if (!CE)
    return false;
  int64_t V = CE->getValue();
  if (V >= INT16_MIN && V <= UINT16_MAX)
    return false;
  SmallString<72> Msg;
  raw_svector_ostream(Msg) << "значение " << V
                            << " не влезает в 16-битное доп. слово";
  getParser().Error(Loc, Msg.str());
  return true;
}

bool PDP11AsmParser::reportModelDependentForms(const MCInst &Inst,
                                               const OperandVector &Operands,
                                               size_t Base, SMLoc IDLoc) {
  using namespace PDP11MCChecks;

  SmallVector<ModelDepFind, 4> Finds;
  findModelDependent(Inst, MII.get(Inst.getOpcode()), Finds);

  // (е) JMP Rn / JSR R,Rn — жёсткая ошибка (§1.4 п.3): аварийное
  // прерывание на всех моделях; опцией не отключается.
  for (const auto &Fd : Finds) {
    if (Fd.Case != MD_RegBranch)
      continue;
    const char *Msg =
        Inst.getOpcode() == PDP11::JSR
            ? "«JSR R,Rn» (режим 0) вызывает аварийное прерывание — "
              "переход по регистру не поддерживается"
            : "«JMP Rn» (режим 0) вызывает аварийное прерывание — "
              "переход по регистру не поддерживается";
    getParser().Error(IDLoc, Msg);
    return true;
  }

  if (!PDP11WarnModelDependent)
    return false;

  // (а)–(д): предупреждение в позиции соответствующего операнда.
  // Форма (д) — всегда PC; (г) — операнд перехода; (а)/(б)/(в) —
  // «виновный» регистр в тексте сообщения.
  for (const auto &Fd : Finds) {
    assert(Fd.OpOrdinal < Operands.size() - Base - 1 &&
           "Номер операнда вне списка");
    SMLoc Loc = static_cast<PDP11Operand &>(*Operands[Base + 1 + Fd.OpOrdinal])
                    .getStartLoc();
    SmallString<96> Msg;
    raw_svector_ostream OS(Msg);
    switch (Fd.Case) {
    case MD_AutoBaseMention:
      OS << "модель-зависимая форма (а): база " << regNameByIdx(Fd.RegIdx)
         << " автоинкрементного/автодекрементного операнда упомянута "
            "и в другом операнде";
      break;
    case MD_RegBaseClash:
      OS << "модель-зависимая форма (б): регистр команды "
         << regNameByIdx(Fd.RegIdx)
         << " совпадает с базой автоинкрементного/автодекрементного "
            "операнда";
      break;
    case MD_SrcSPPCDstComplex:
      OS << "модель-зависимая форма (в): " << regNameByIdx(Fd.RegIdx)
         << " как источник при приёмнике с побочным эффектом или "
            "доп. словом (разрешена только форма MOV PC,Rn)";
      break;
    case MD_BrAutoInc:
      OS << "модель-зависимая форма (г): переход по автоинкрементному "
            "операнду " << regNameByIdx(Fd.RegIdx);
      break;
    case MD_PCAuto:
      OS << "модель-зависимая форма (д): автоинкрементный/автодекрементный "
            "режим с PC (разрешены только формы # и @#)";
      break;
    case MD_RegBranch:
    case MD_None:
      llvm_unreachable("(е) обработана выше; MD_None не попадает в Finds");
    }
    getParser().Warning(Loc, Msg.str());
  }
  return false;
}

/// Разбор общего операнда GenOp (§1.2). Грамматика (по первому токену):
///   '#' expr                         -> (2, PC)     [#n]
///   '@' '#' expr                      -> (3, PC)     [@#A]
///   '@' '(' R ')' '+'                 -> (3, Rn)     [@(Rn)+]
///   '@' '(' R ')'                     -> (1, Rn)     [@(Rn)]
///   '@' '-' '(' R ')'                -> (5, Rn)     [@-(Rn)]
///   '@' Rn                           -> (1, Rn)     [@Rn]
///   '@' expr                          -> (7, PC)     [@A]
///   '-' '(' R ')'                     -> (4, Rn)     [-(Rn)]
///   '(' R ')' '+'                     -> (2, Rn)     [(Rn)+]
///   '(' R ')'                         -> (1, Rn)     [(Rn)]
///   Rn                               -> (0, Rn)     [Rn]
///   expr '(' R ')'                    -> (6, Rn)     [X(Rn)]
///   '@' expr '(' R ')'                -> (7, Rn)     [@X(Rn)]
///   expr                              -> (6, PC)     [A — относительный]
bool PDP11AsmParser::parseGenOp(OperandVector &Operands) {
  SMLoc S = getLexer().getLoc();
  AsmToken Tok = getLexer().getTok();

  // --- «#imm» : режим 27 (PC, автоинкремент) -----------------------------
  if (Tok.is(AsmToken::Hash)) {
    getLexer().Lex(); // '#'
    const MCExpr *E;
    SMLoc EndLoc;
    if (parseLSBAwareExpression(E, EndLoc))
      return true;
    if (checkExtWordRange(E, S))
      return true;
    Operands.push_back(PDP11Operand::createGenOp(
        PDP11::encodeMode(PDP11::AM_Imm), PDP11::R7, E, S, EndLoc));
    return false;
  }

  // --- «@...» : режимы 3/5/1/77 -------------------------------------------
  if (Tok.is(AsmToken::At)) {
    getLexer().Lex(); // '@'
    Tok = getLexer().getTok();

    // «@#A» — абсолютный адрес (режим 37).
    if (Tok.is(AsmToken::Hash)) {
      getLexer().Lex(); // '#'
      const MCExpr *E;
      SMLoc EndLoc;
      if (parseLSBAwareExpression(E, EndLoc))
        return true;
      if (checkExtWordRange(E, S))
        return true;
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_Abs), PDP11::R7, E, S, EndLoc));
      return false;
    }

    // «@-(Rn)» — косвенный автодекремент (режим 5). Минус, за которым
    // НЕ «(», — не автодекремент, а унарный минус выражения
    // («@-2(R0)», «@-100.»): разбор уйдёт в общий путь «@X(Rn)»/«@A»
    // ниже, parseExpression знает унарные знаки.
    if (Tok.is(AsmToken::Minus) &&
        getLexer().peekTok().is(AsmToken::LParen)) {
      getLexer().Lex(); // '-'
      if (getLexer().isNot(AsmToken::LParen))
        return TokError("после «@-» ожидается «(Rn)»");
      getLexer().Lex(); // '('
      if (getLexer().isNot(AsmToken::Identifier))
        return TokError("в «@-(Rn)» ожидается регистр");
      auto R = matchRegName(getLexer().getTok().getString());
      if (!R)
        return TokError("в «@-(Rn)» ожидается регистр");
      getLexer().Lex(); // регистр
      if (expectRParen(S))
        return true;
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_ADD), *R, nullptr, S,
          getLexer().getLoc()));
      return false;
    }

    // «@(Rn)» или «@(Rn)+» — косвенный (автоинкрементный) регистр.
    if (Tok.is(AsmToken::LParen)) {
      getLexer().Lex(); // '('
      if (getLexer().isNot(AsmToken::Identifier))
        return TokError("в «@(Rn)» ожидается регистр");
      auto R = matchRegName(getLexer().getTok().getString());
      if (!R)
        return TokError("в «@(Rn)» ожидается регистр");
      getLexer().Lex(); // регистр
      if (expectRParen(S))
        return true;
      if (getLexer().getTok().is(AsmToken::Plus)) {
        getLexer().Lex(); // '+'
        Operands.push_back(PDP11Operand::createGenOp(
            PDP11::encodeMode(PDP11::AM_AID), *R, nullptr, S,
            getLexer().getLoc()));
      } else {
        Operands.push_back(PDP11Operand::createGenOp(
            PDP11::encodeMode(PDP11::AM_IR), *R, nullptr, S,
            getLexer().getLoc()));
      }
      return false;
    }

    // «@Rn» — косвенный регистровый (режим 1)…
    if (Tok.is(AsmToken::Identifier) &&
        matchRegName(Tok.getString()).has_value()) {
      getLexer().Lex(); // регистр
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_IR), *matchRegName(Tok.getString()),
          nullptr, S, getLexer().getLoc()));
      return false;
    }

    // …иначе «@A» / «@X(Rn)» — косвенный относительный (режим 77/7).
    const MCExpr *E;
    SMLoc EndLoc;
    if (parseLSBAwareExpression(E, EndLoc))
      return true;
    if (checkExtWordRange(E, S))
      return true;
    if (getLexer().getTok().is(AsmToken::LParen)) {
      getLexer().Lex(); // '('
      if (getLexer().isNot(AsmToken::Identifier))
        return TokError("в «@X(Rn)» ожидается регистр");
      auto R = matchRegName(getLexer().getTok().getString());
      if (!R)
        return TokError("в «@X(Rn)» ожидается регистр");
      getLexer().Lex(); // регистр
      if (expectRParen(S))
        return true;
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_IXD), *R, E, S,
          getLexer().getLoc()));
    } else {
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_RelD), PDP11::R7, E, S,
          EndLoc));
    }
    return false;
  }

  // --- «-(Rn)» : автодекремент (режим 4) ----------------------------------
  // Минус, за которым НЕ «(», — унарный минус выражения («-2(SP)» —
  // классический доступ к аргументам вызывающего, «jmp -8.»): путь
  // ниже (X(Rn)/относительный) разбирает его через parseExpression.
  if (Tok.is(AsmToken::Minus) &&
      getLexer().peekTok().is(AsmToken::LParen)) {
    getLexer().Lex(); // '-'
    if (getLexer().isNot(AsmToken::LParen))
      return TokError("после «-» ожидается «(Rn)»");
    getLexer().Lex(); // '('
    if (getLexer().isNot(AsmToken::Identifier))
      return TokError("в «-(Rn)» ожидается регистр");
    auto R = matchRegName(getLexer().getTok().getString());
    if (!R)
      return TokError("в «-(Rn)» ожидается регистр");
    getLexer().Lex(); // регистр
    if (expectRParen(S))
      return true;
    Operands.push_back(PDP11Operand::createGenOp(
        PDP11::encodeMode(PDP11::AM_AD), *R, nullptr, S,
        getLexer().getLoc()));
    return false;
  }

  // --- «(Rn)» / «(Rn)+» : режимы 1/2 --------------------------------------
  if (Tok.is(AsmToken::LParen)) {
    getLexer().Lex(); // '('
    if (getLexer().isNot(AsmToken::Identifier))
      return TokError("в «(Rn)» ожидается регистр");
    auto R = matchRegName(getLexer().getTok().getString());
    if (!R)
      return TokError("в «(Rn)» ожидается регистр");
    getLexer().Lex(); // регистр
    if (expectRParen(S))
      return true;
    if (getLexer().getTok().is(AsmToken::Plus)) {
      getLexer().Lex(); // '+'
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_AI), *R, nullptr, S,
          getLexer().getLoc()));
    } else {
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_IR), *R, nullptr, S,
          getLexer().getLoc()));
    }
    return false;
  }

  // --- «Rn» : регистровый (режим 0) ----------------------------------------
  if (Tok.is(AsmToken::Identifier)) {
    if (auto R = matchRegName(Tok.getString())) {
      // Регистр не может быть основой индексной записи «X(Rn)» слева,
      // поэтому потребляем сразу.
      getLexer().Lex();
      Operands.push_back(PDP11Operand::createGenOp(
          PDP11::encodeMode(PDP11::AM_Rn), *R, nullptr, S,
          getLexer().getLoc()));
      return false;
    }
  }

  // --- «X(Rn)» / «A» : режимы 6 (индексный / относительный) ---------------
  const MCExpr *E;
  SMLoc EndLoc;
  if (parseLSBAwareExpression(E, EndLoc))
    return true;
  if (checkExtWordRange(E, S))
    return true;
  if (getLexer().getTok().is(AsmToken::LParen)) {
    getLexer().Lex(); // '('
    if (getLexer().isNot(AsmToken::Identifier))
      return TokError("в «X(Rn)» ожидается регистр");
    auto R = matchRegName(getLexer().getTok().getString());
    if (!R)
      return TokError("в «X(Rn)» ожидается регистр");
    getLexer().Lex(); // регистр
    if (expectRParen(S))
      return true;
    Operands.push_back(PDP11Operand::createGenOp(
        PDP11::encodeMode(PDP11::AM_IX), *R, E, S,
        getLexer().getLoc()));
  } else {
    // Голое выражение — относительный режим 67 (PC).
    Operands.push_back(PDP11Operand::createGenOp(
        PDP11::encodeMode(PDP11::AM_Rel), PDP11::R7, E, S, EndLoc));
  }
  return false;
}

bool PDP11AsmParser::parseSimpleReg(OperandVector &Operands) {
  SMLoc S = getLexer().getLoc();
  if (getLexer().isNot(AsmToken::Identifier))
    return TokError("ожидается регистр");
  auto R = matchRegName(getLexer().getTok().getString());
  if (!R)
    return TokError("ожидается регистр");
  getLexer().Lex();
  Operands.push_back(
      PDP11Operand::createReg(*R, S, getLexer().getLoc()));
  return false;
}

bool PDP11AsmParser::parseExprOperand(OperandVector &Operands) {
  SMLoc S = getLexer().getLoc();
  const MCExpr *E;
  SMLoc EndLoc;
  if (parseLSBAwareExpression(E, EndLoc))
    return true;
  Operands.push_back(PDP11Operand::createImm(E, S, EndLoc));
  return false;
}

bool PDP11AsmParser::parseOneOperand(OperandVector &Operands) {
  // Различение «что за операнд» выполняется в matchAndEmitInstruction
  // по мнемонике: здесь все операнды разбираются как GenOp, кроме
  // случаев, когда мнемоника требует простого регистра или числа.
  // Для унификации: разбираем GenOp (покрывает и простой регистр —
  // режим 0), а конкретизация — в matchAndEmitInstruction.
  return parseGenOp(Operands);
}

//===----------------------------------------------------------------------===//
// Инструкция
//===----------------------------------------------------------------------===//

bool PDP11AsmParser::parseInstruction(ParseInstructionInfo &Info,
                                      StringRef Name, SMLoc NameLoc,
                                      OperandVector &Operands) {
  // Определение локальных меток MACRO-11 «n$:» (§18, E1.5). Сюда
  // statement попадает потому, что isLabel() отклоняет «n$» для общего
  // механизма меток (иначе был бы создан неприватный символ «10$»).
  // MACRO-11 допускает и цепочку меток, и инструкцию на той же строке:
  //   «10$:» / «10$: 20$:» / «10$: NOP». Директива после метки на той же
  // строке не поддерживается — просим перенести на новую строку.
  if (PDP11AsmOctal) {
    uint64_t N;
    if (isMacro11LocalLabel(Name, N)) {
      // Первая метка строки.
      if (!parseLocalLabelNumber(Name, NameLoc, N))
        return true;
      if (getLexer().isNot(AsmToken::Colon)) {
        getParser().Error(NameLoc, "локальная метка «" + Name +
                                       "» ожидает «:» (определение)");
        return true;
      }
      getLexer().Lex(); // ':'
      Operands.push_back(PDP11Operand::createLocalLabel(N, NameLoc,
                                                        getLexer().getLoc()));
      // Продолжение цепочки «10$: 20$: …».
      while (getLexer().is(AsmToken::Identifier)) {
        uint64_t N2;
        StringRef Next = getLexer().getTok().getString();
        if (!isMacro11LocalLabel(Next, N2))
          break;
        SMLoc NextLoc = getLexer().getLoc();
        if (!parseLocalLabelNumber(Next, NextLoc, N2))
          return true;
        getLexer().Lex(); // «n$»
        if (getLexer().isNot(AsmToken::Colon)) {
          getParser().Error(NextLoc,
                            "локальная метка «" + Next +
                                "» ожидает «:» (определение)");
          return true;
        }
        getLexer().Lex(); // ':'
        Operands.push_back(
            PDP11Operand::createLocalLabel(N2, NextLoc, getLexer().getLoc()));
      }
      // Хвост строки: либо конец, либо инструкция (метки уже сняты).
      if (!getLexer().is(AsmToken::EndOfStatement)) {
        if (getLexer().isNot(AsmToken::Identifier) ||
            getLexer().getTok().getString().starts_with(".")) {
          getParser().Error(getLexer().getLoc(),
                            "после «n$:» допускается только инструкция; "
                            "директиву перенесите на новую строку");
          return true;
        }
        // NB: имя хранится как StringRef в буфер лексера (стабилен до
        // конца разбора); к нижнему регистру приводит сам
        // matchMnemonicOpcode — копия через .lower() создала бы
        // временный буфер и «висячий» StringRef (UB, MSVC ловит сразу).
        StringRef InstrName = getLexer().getTok().getString();
        SMLoc InstrLoc = getLexer().getLoc();
        getLexer().Lex(); // мнемоника
        Operands.push_back(PDP11Operand::createTok(InstrName, InstrLoc));
        // Операнды через запятую до конца строки.
        if (!getLexer().is(AsmToken::EndOfStatement)) {
          while (true) {
            if (parseGenOp(Operands))
              return true;
            if (getLexer().is(AsmToken::EndOfStatement))
              break;
            if (getLexer().is(AsmToken::Comma)) {
              getLexer().Lex();
              continue;
            }
            return TokError("ожидается «,» или конец инструкции");
          }
        }
      }
      getLexer().Lex(); // EndOfStatement
      return false;
    }
  }

  Operands.push_back(PDP11Operand::createTok(Name, NameLoc));

  // Операнды через запятую до конца строки.
  if (!getLexer().is(AsmToken::EndOfStatement)) {
    while (true) {
      if (parseGenOp(Operands))
        return true;
      if (getLexer().is(AsmToken::EndOfStatement))
        break;
      if (getLexer().is(AsmToken::Comma)) {
        getLexer().Lex();
        continue;
      }
      return TokError("ожидается «,» или конец инструкции");
    }
  }
  getLexer().Lex(); // EndOfStatement
  return false;
}

//===----------------------------------------------------------------------===//
// Сборка MCInst по мнемонике
//===----------------------------------------------------------------------===//

/// Таблица мнемоник: имя -> код инструкции (lowercase).
/// Возвращает 0, если мнемоника неизвестна.
static unsigned matchMnemonicOpcode(StringRef Name) {
  return StringSwitch<unsigned>(Name.lower())
      // Двухоперандные.
      .Case("mov", PDP11::MOV).Case("movb", PDP11::MOVB)
      .Case("cmp", PDP11::CMP).Case("cmpb", PDP11::CMPB)
      .Case("bit", PDP11::BIT).Case("bitb", PDP11::BITB)
      .Case("bic", PDP11::BIC).Case("bicb", PDP11::BICB)
      .Case("bis", PDP11::BIS).Case("bisb", PDP11::BISB)
      .Case("add", PDP11::ADD).Case("sub", PDP11::SUB)
      // Однооперандные.
      .Case("clr", PDP11::CLR).Case("clrb", PDP11::CLRB)
      .Case("com", PDP11::COM).Case("comb", PDP11::COMB)
      .Case("inc", PDP11::INC).Case("incb", PDP11::INCB)
      .Case("dec", PDP11::DEC).Case("decb", PDP11::DECB)
      .Case("neg", PDP11::NEG).Case("negb", PDP11::NEGB)
      .Case("adc", PDP11::ADC).Case("adcb", PDP11::ADCB)
      .Case("sbc", PDP11::SBC).Case("sbcb", PDP11::SBCB)
      .Case("tst", PDP11::TST).Case("tstb", PDP11::TSTB)
      .Case("ror", PDP11::ROR).Case("rorb", PDP11::RORB)
      .Case("rol", PDP11::ROL).Case("rolb", PDP11::ROLB)
      .Case("asr", PDP11::ASR).Case("asrb", PDP11::ASRB)
      .Case("asl", PDP11::ASL).Case("aslb", PDP11::ASLB)
      .Case("swab", PDP11::SWAB).Case("sxt", PDP11::SXT)
      .Case("jmp", PDP11::JMP)
      // Регистр + операнд.
      .Case("jsr", PDP11::JSR).Case("xor", PDP11::XOR)
      .Case("mul", PDP11::MUL).Case("div", PDP11::DIV)
      .Case("ash", PDP11::ASH).Case("ashc", PDP11::ASHC)
      // FIS.
      .Case("fadd", PDP11::FADD).Case("fsub", PDP11::FSUB)
      .Case("fmul", PDP11::FMUL).Case("fdiv", PDP11::FDIV)
      // Переходы.
      .Case("br", PDP11::BR)
      .Case("bne", PDP11::BNE).Case("beq", PDP11::BEQ)
      .Case("bge", PDP11::BGE).Case("blt", PDP11::BLT)
      .Case("bgt", PDP11::BGT).Case("ble", PDP11::BLE)
      .Case("bpl", PDP11::BPL).Case("bmi", PDP11::BMI)
      .Case("bhi", PDP11::BHI).Case("blos", PDP11::BLOS)
      .Case("bvc", PDP11::BVC).Case("bvs", PDP11::BVS)
      .Case("bcc", PDP11::BCC).Case("bcs", PDP11::BCS)
      .Case("bhis", PDP11::BCC).Case("blo", PDP11::BCS) // алиасы (§1.3)
      .Case("sob", PDP11::SOB)
      .Case("rts", PDP11::RTS)
      .Case("mark", PDP11::MARK)
      .Case("emt", PDP11::EMT).Case("trap", PDP11::TRAP)
      // MFPS/MTPS.
      .Case("mfps", PDP11::MFPS).Case("mtps", PDP11::MTPS)
      // Безоперандные.
      .Case("halt", PDP11::HALT).Case("wait", PDP11::WAIT)
      .Case("rti", PDP11::RTI).Case("bpt", PDP11::BPT)
      .Case("iot", PDP11::IOT).Case("reset", PDP11::RESET)
      .Case("rtt", PDP11::RTT).Case("nop", PDP11::NOP)
      .Case("clc", PDP11::CLC).Case("clv", PDP11::CLV)
      .Case("clz", PDP11::CLZ).Case("cln", PDP11::CLN)
      .Case("ccc", PDP11::CCC).Case("sec", PDP11::SEC)
      .Case("sev", PDP11::SEV).Case("sez", PDP11::SEZ)
      .Case("sen", PDP11::SEN).Case("scc", PDP11::SCC)
      // К1801ВМ1.
      .Case("start", PDP11::START).Case("step", PDP11::STEP)
      .Default(0);
}

/// К какой группе относится мнемоника (структура операндов).
enum MnemGroup {
  GR_2GenOp,   ///< MOV..SUB: GenOp, GenOp
  GR_1GenOp,   ///< CLR..ASL/SWAB/SXT/JMP/MFPS/MTPS: GenOp
  GR_Reg_GenOp,///< JSR/XOR: Reg, GenOp («jsr R,dst»)
  GR_GenOp_Reg,///< MUL/DIV/ASH/ASHC: GenOp, Reg («mul src,R»)
  GR_Br,       ///< BR/Bcc: цель (выражение)
  GR_SOB,      ///< SOB: Reg, цель
  GR_Reg,      ///< RTS/FIS: Reg
  GR_Imm6,     ///< MARK: 0..63
  GR_Imm8,     ///< EMT: 0..255
  GR_Trap6,    ///< TRAP: 0..63
  GR_None      ///< HALT..SCC/START/STEP
};

static MnemGroup getMnemonicGroup(unsigned Opcode) {
  switch (Opcode) {
  case PDP11::MOV: case PDP11::MOVB: case PDP11::CMP: case PDP11::CMPB:
  case PDP11::BIT: case PDP11::BITB: case PDP11::BIC: case PDP11::BICB:
  case PDP11::BIS: case PDP11::BISB: case PDP11::ADD: case PDP11::SUB:
    return GR_2GenOp;
  case PDP11::CLR: case PDP11::CLRB: case PDP11::COM: case PDP11::COMB:
  case PDP11::INC: case PDP11::INCB: case PDP11::DEC: case PDP11::DECB:
  case PDP11::NEG: case PDP11::NEGB: case PDP11::ADC: case PDP11::ADCB:
  case PDP11::SBC: case PDP11::SBCB: case PDP11::TST: case PDP11::TSTB:
  case PDP11::ROR: case PDP11::RORB: case PDP11::ROL: case PDP11::ROLB:
  case PDP11::ASR: case PDP11::ASRB: case PDP11::ASL: case PDP11::ASLB:
  case PDP11::SWAB: case PDP11::SXT: case PDP11::JMP:
  case PDP11::MFPS: case PDP11::MTPS:
    return GR_1GenOp;
  case PDP11::JSR: case PDP11::XOR:
    return GR_Reg_GenOp;
  case PDP11::MUL: case PDP11::DIV: case PDP11::ASH: case PDP11::ASHC:
    return GR_GenOp_Reg;
  case PDP11::BR: case PDP11::BNE: case PDP11::BEQ: case PDP11::BGE:
  case PDP11::BLT: case PDP11::BGT: case PDP11::BLE: case PDP11::BPL:
  case PDP11::BMI: case PDP11::BHI: case PDP11::BLOS: case PDP11::BVC:
  case PDP11::BVS: case PDP11::BCC: case PDP11::BCS:
    return GR_Br;
  case PDP11::SOB:
    return GR_SOB;
  case PDP11::RTS: case PDP11::FADD: case PDP11::FSUB:
  case PDP11::FMUL: case PDP11::FDIV:
    return GR_Reg;
  case PDP11::MARK:
    return GR_Imm6;
  case PDP11::EMT:
    return GR_Imm8;
  case PDP11::TRAP:
    return GR_Trap6;
  default:
    return GR_None;
  }
}

/// Операнд — корректная цель Bcc/SOB: голое выражение (режим 67, PC).
/// ВАЖНО: режимы 6/7 кодируются одинаково для X(Rn)/@X(Rn) и A/@A —
/// «индексный» и «относительный» различаются ТОЛЬКО регистром (PC),
/// поэтому проверяется и база. Прочие формы (#n, X(Rn), @#A, (Rn)+)
/// для смещения перехода смысла не имеют и ранее разбирались с
/// МОЛЧАЛИВОЙ потерей модификатора («br 10(R0)» собирался как
/// переход на адрес 10₈) — отклоняются (E1.6, журнал §20).
static bool isBranchTargetOperand(const PDP11Operand &Op) {
  if (Op.getKind() == PDP11Operand::k_Imm)
    return true;
  return Op.getKind() == PDP11Operand::k_GenOp &&
         Op.getMode() == PDP11::encodeMode(PDP11::AM_Rel) &&
         Op.getGenReg() == PDP11::R7;
}

bool PDP11AsmParser::matchAndEmitInstruction(SMLoc IDLoc, unsigned &,
                                             OperandVector &Operands,
                                             MCStreamer &Out, uint64_t &,
                                             bool MatchingInlineAsm) {
  assert(!Operands.empty() && "Пустой список операндов");

  // Определения локальных меток MACRO-11 «n$:» (§18): parseInstruction
  // передал их маркерами k_LocalLabel в начале строки («10$: 20$: NOP»).
  // Побочные действия здесь: регистрация определения в блоке (повторное
  // определение — ошибка) и emitLabel приватного символа.
  size_t Base = 0;
  while (Base < Operands.size() &&
         static_cast<PDP11Operand &>(*Operands[Base]).getKind() ==
             PDP11Operand::k_LocalLabel) {
    auto &LblOp = static_cast<PDP11Operand &>(*Operands[Base]);
    if (emitLSBLabelDefinition(LblOp.getLocalLabel(), LblOp.getStartLoc(),
                               Out))
      return true;
    ++Base;
  }
  // Строка была только метками («10$:») — инструкции нет.
  if (Base == Operands.size())
    return false;

  auto &MnemonicOp = static_cast<PDP11Operand &>(*Operands[Base]);
  assert(MnemonicOp.getKind() == PDP11Operand::k_Tok);

  unsigned Opcode = matchMnemonicOpcode(MnemonicOp.getToken());
  if (Opcode == 0) {
    getParser().Error(IDLoc, "неизвестная мнемоника PDP-11");
    return true;
  }

  // Feature-гейтинг (§6.3): сообщение вида «instruction requires: eis».
  auto RequireFeature = [&](unsigned Feature, const char *Name) {
    if (getSTI().hasFeature(Feature))
      return false;
    SmallString<64> Msg;
    raw_svector_ostream(Msg) << "instruction requires: " << Name;
    getParser().Error(IDLoc, Msg.str());
    return true;
  };
  switch (Opcode) {
  case PDP11::MUL:
    if (RequireFeature(PDP11::FeatureMUL, "mul"))
      return true;
    break;
  case PDP11::DIV: case PDP11::ASH: case PDP11::ASHC:
    if (RequireFeature(PDP11::FeatureEIS, "eis"))
      return true;
    break;
  case PDP11::FADD: case PDP11::FSUB: case PDP11::FMUL: case PDP11::FDIV:
    if (RequireFeature(PDP11::FeatureFIS, "fis"))
      return true;
    break;
  case PDP11::MFPS: case PDP11::MTPS:
    if (RequireFeature(PDP11::FeatureMXPS, "mxps"))
      return true;
    break;
  case PDP11::START: case PDP11::STEP:
    if (RequireFeature(PDP11::FeatureVM1, "vm1"))
      return true;
    break;
  default:
    break;
  }

  MnemGroup Group = getMnemonicGroup(Opcode);
  MCInst Inst;
  Inst.setOpcode(Opcode);

  // Число разобранных операндов (без мнемоники; метки «n$» уже сняты).
  size_t N = Operands.size() - Base - 1;
  auto GetOp = [&](size_t I) -> PDP11Operand & {
    return static_cast<PDP11Operand &>(*Operands[Base + 1 + I]);
  };

  /// Выражение цели/константы из операнда: GenOp-режим 67 (голое выражение)
  /// хранит его в Ext; для k_Imm — в Imm.
  auto getTargetExpr = [&](const PDP11Operand &Op) -> const MCExpr * {
    if (Op.getKind() == PDP11Operand::k_Imm)
      return Op.getImm();
    if (Op.getKind() == PDP11Operand::k_GenOp)
      return Op.getExt();
    return nullptr;
  };

  switch (Group) {
  case GR_None:
    if (N != 0)
      return getParser().Error(IDLoc, "команда не принимает операндов"), true;
    break;

  case GR_2GenOp: {
    if (N != 2)
      return getParser().Error(IDLoc, "ожидается два операнда"), true;
    if (GetOp(0).getKind() != PDP11Operand::k_GenOp ||
        GetOp(1).getKind() != PDP11Operand::k_GenOp)
      return getParser().Error(IDLoc, "ожидается операнд адресации"), true;
    GetOp(0).addGenOpOperands(Inst); // источник
    GetOp(1).addGenOpOperands(Inst); // приёмник
    break;
  }

  case GR_1GenOp: {
    if (N != 1)
      return getParser().Error(IDLoc, "ожидается один операнд"), true;
    if (GetOp(0).getKind() != PDP11Operand::k_GenOp)
      return getParser().Error(IDLoc, "ожидается операнд адресации"), true;
    GetOp(0).addGenOpOperands(Inst);
    break;
  }

  case GR_Reg_GenOp: {
    if (N != 2)
      return getParser().Error(IDLoc, "ожидается регистр и операнд"), true;
    // Первый операнд мог быть разобран как GenOp-режим 0 (голый регистр)
    // или как k_Reg (не бывает в GenOp-потоке) — приводим к регистру.
    const PDP11Operand &RegOp = GetOp(0);
    // Ведущий операнд — ТОЛЬКО «голый» регистр (режим 0): иначе модификатор
    // терялся бы молча («jsr (r5)+,dst» собирался бы как «jsr r5,dst»).
    if (RegOp.getKind() == PDP11Operand::k_GenOp &&
        RegOp.getMode() != PDP11::encodeMode(PDP11::AM_Rn))
      return getParser().Error(
                 RegOp.getStartLoc(),
                 "ожидается регистр (Rn) без модификаторов адресации"),
             true;
    MCRegister Reg =
        RegOp.getKind() == PDP11Operand::k_GenOp ? RegOp.getGenReg()
                                                 : RegOp.getReg();
    Inst.addOperand(MCOperand::createReg(Reg));
    if (GetOp(1).getKind() != PDP11Operand::k_GenOp)
      return getParser().Error(IDLoc, "ожидается операнд адресации"), true;
    GetOp(1).addGenOpOperands(Inst);
    break;
  }

  case GR_GenOp_Reg: {
    if (N != 2)
      return getParser().Error(IDLoc, "ожидается операнд и регистр"), true;
    // MACRO-11 / GNU as: «mul src,R» — источник ПЕРВЫЙ (любой режим
    // адресации), регистр — ВТОРОЙ и только «голый» (режим 0): иначе
    // модификатор терялся бы молча. В MCInst порядок полей прежний, как у
    // всей группы F3: ведущий регистр (операнд 0), затем тройка GenOp.
    const PDP11Operand &RegOp = GetOp(1);
    if (RegOp.getKind() != PDP11Operand::k_GenOp ||
        RegOp.getMode() != PDP11::encodeMode(PDP11::AM_Rn))
      return getParser().Error(
                 RegOp.getStartLoc(),
                 "ожидается регистр (Rn) без модификаторов адресации"),
             true;
    Inst.addOperand(MCOperand::createReg(RegOp.getGenReg()));
    if (GetOp(0).getKind() != PDP11Operand::k_GenOp)
      return getParser().Error(IDLoc, "ожидается операнд адресации"), true;
    GetOp(0).addGenOpOperands(Inst);
    break;
  }

  case GR_Br: {
    if (N != 1)
      return getParser().Error(IDLoc, "ожидается цель перехода"), true;
    // Цель Bcc — метка/адрес (режим 67); прочие формы адресации
    // отклоняются (см. isBranchTargetOperand).
    const PDP11Operand &BrOp = GetOp(0);
    if (!isBranchTargetOperand(BrOp))
      return getParser().Error(
                 BrOp.getStartLoc(),
                 "цель перехода — метка или адрес (без модификаторов "
                 "адресации)"),
             true;
    const MCExpr *Target = getTargetExpr(BrOp);
    if (!Target)
      return getParser().Error(IDLoc, "ожидается метка/адрес"), true;
    Inst.addOperand(MCOperand::createExpr(Target));
    break;
  }

  case GR_SOB: {
    if (N != 2)
      return getParser().Error(IDLoc, "ожидается регистр и цель"), true;
    const PDP11Operand &RegOp = GetOp(0);
    MCRegister Reg =
        RegOp.getKind() == PDP11Operand::k_GenOp ? RegOp.getGenReg()
                                                 : RegOp.getReg();
    Inst.addOperand(MCOperand::createReg(Reg));
    // Как и у Bcc, цель SOB — метка/адрес (режим 67): смещение не
    // имеет базы-регистра, формы с модификаторами отклоняются
    // (см. isBranchTargetOperand).
    const PDP11Operand &BrOp = GetOp(1);
    if (!isBranchTargetOperand(BrOp))
      return getParser().Error(
                 BrOp.getStartLoc(),
                 "цель перехода — метка или адрес (без модификаторов "
                 "адресации)"),
             true;
    const MCExpr *Target = getTargetExpr(BrOp);
    if (!Target)
      return getParser().Error(IDLoc, "ожидается метка/адрес"), true;
    Inst.addOperand(MCOperand::createExpr(Target));
    break;
  }

  case GR_Reg: {
    if (N != 1)
      return getParser().Error(IDLoc, "ожидается регистр"), true;
    const PDP11Operand &RegOp = GetOp(0);
    MCRegister Reg =
        RegOp.getKind() == PDP11Operand::k_GenOp ? RegOp.getGenReg()
                                                 : RegOp.getReg();
    Inst.addOperand(MCOperand::createReg(Reg));
    break;
  }

  case GR_Imm6:
  case GR_Trap6:
  case GR_Imm8: {
    if (N != 1)
      return getParser().Error(IDLoc, "ожидается число"), true;
    const MCExpr *E = getTargetExpr(GetOp(0));
    if (!E)
      return getParser().Error(IDLoc, "ожидается константа"), true;
    const auto *CE = dyn_cast<MCConstantExpr>(E);
    if (!CE)
      return getParser().Error(IDLoc, "ожидается константа"), true;
    int64_t V = CE->getValue();
    unsigned Limit = (Group == GR_Imm8) ? 255 : 63;
    if (V < 0 || V > (int64_t)Limit) {
      SmallString<64> Msg;
      raw_svector_ostream(Msg) << "значение вне диапазона 0.." << Limit;
      return getParser().Error(IDLoc, Msg.str()), true;
    }
    Inst.addOperand(MCOperand::createImm(V));
    break;
  }
  }

  // Модель-зависимые формы (§1.4 п.3): единый предикат PDP11MCChecks
  // (§9.3 п.3). (е) — ошибка; (а)–(д) — предупреждения, отключаемые
  // -pdp11-warn-model-dependent=false. Инструкция при этом собирается
  // (дизассемблер печатает такие формы как есть).
  if (reportModelDependentForms(Inst, Operands, Base, IDLoc))
    return true;

  // Отдаём собранную инструкцию стримеру (в emits через Out.emitInstruction).
  Out.emitInstruction(Inst, getSTI());
  return false;
}

//===----------------------------------------------------------------------===//
// Директивы
//===----------------------------------------------------------------------===//

/// Целевые директивы (§6.3): .blkw n (= .space 2n), .blkb n, .even
/// (= .p2align 1), .word/.short/.byte (списки значений; в LLVM их
/// разбирает таргет, как в MSP430), .radix 8|10 (переключение radix
/// «голых» чисел, E1.4), .enabl/.dsabl lsb (локальные метки, §18).
/// Остальные — общий набор GNU.
/// ВАЖНО: имя директивы приходит С ВЕДУЩЕЙ ТОЧКОЙ (токен «.blkw» целиком,
/// как у MSP430: IDVal.lower() == ".long"), сравнивать нужно с точкой.
ParseStatus PDP11AsmParser::parseDirective(AsmToken DirectiveID) {
  StringRef IDVal = DirectiveID.getIdentifier();
  SMLoc DirLoc = DirectiveID.getLoc();

  // Смена секции (§18: «.section»/«.text»/«.data») закрывает блок
  // локальных меток MACRO-11; .bss/.pushsection/.popsection добавлены
  // по смыслу (тоже границы секций). Саму директиву разбирает общий
  // парсер — здесь только закрытие блока (NoMatch пропускает далее).
  if (IDVal.equals_insensitive(".text") || IDVal.equals_insensitive(".data") ||
      IDVal.equals_insensitive(".section") ||
      IDVal.equals_insensitive(".bss") ||
      IDVal.equals_insensitive(".pushsection") ||
      IDVal.equals_insensitive(".popsection")) {
    closeLSBBlock();
    return ParseStatus::NoMatch;
  }

  // .enabl lsb / .dsabl lsb — управление разрывом блоков обычными
  // метками (§18). Обе директивы ЗАКРЫВАЮТ текущий блок; после
  // «.enabl lsb» и до «.dsabl lsb» обычные метки блок не разрывают.
  // Направление переключателя — по букве §18 (согласовано); исторический
  // MACRO-11 инвертирует смысл пары (.DSABL LSB снимает разрыв), при
  // необходимости инверсии меняется одна строка (LSBIgnoreLabels=Enable).
  if (IDVal.equals_insensitive(".enabl") ||
      IDVal.equals_insensitive(".dsabl")) {
    bool Enable = IDVal.equals_insensitive(".enabl");
    if (getLexer().isNot(AsmToken::Identifier) ||
        !getLexer().getTok().getString().equals_insensitive("lsb")) {
      getParser().Error(getLexer().getLoc(),
                        "поддерживается только «.enabl lsb» / «.dsabl lsb»");
      return ParseStatus::Failure;
    }
    getLexer().Lex(); // «lsb»
    if (getLexer().isNot(AsmToken::EndOfStatement)) {
      getParser().Error(getLexer().getLoc(),
                        "после «.enabl/.dsabl lsb» ожидается конец строки");
      return ParseStatus::Failure;
    }
    getLexer().Lex(); // конец строки
    closeLSBBlock();
    LSBIgnoreLabels = Enable;
    return ParseStatus::Success;
  }

  if (IDVal.equals_insensitive(".blkw") || IDVal.equals_insensitive(".blkb")) {
    bool IsWords = IDVal.equals_insensitive(".blkw");
    // Размер — число; локальная метка «n$» здесь бессмысленна и, не будучи
    // перехваченной, породила бы мусорный неприватный символ (§18).
    if (PDP11AsmOctal && getLexer().is(AsmToken::Identifier)) {
      uint64_t N;
      if (isMacro11LocalLabel(getLexer().getTok().getString(), N)) {
        getParser().Error(getLexer().getLoc(),
                          "размер блока не может быть локальной меткой «n$»");
        return ParseStatus::Failure;
      }
    }
    int64_t Count;
    if (getParser().parseAbsoluteExpression(Count))
      return directiveFailure("ожидался размер блока");
    if (Count < 0) {
      getParser().Error(DirLoc, "размер блока не может быть отрицательным");
      return ParseStatus::Failure;
    }
    uint64_t Bytes = IsWords ? 2 * (uint64_t)Count : (uint64_t)Count;
    getStreamer().emitZeros(Bytes);
    return ParseStatus::Success;
  }

  if (IDVal.equals_insensitive(".even")) {
    // Выравнивание на слово (§6.3): .even = .p2align 1.
    getStreamer().emitValueToAlignment(Align(2), /*Value=*/0,
                                        /*ValueSize=*/1,
                                        /*MaxBytesToEmit=*/0);
    return ParseStatus::Success;
  }

  // .word/.short (2 байта) и .byte (1 байт): списки выражений через
  // запятую. В LLVM это НЕ generic-директивы (их разбирает таргет,
  // как в MSP430); числа подчиняются режиму MACRO-11 (§6.3):
  // «.word 177776» — восьмеричное, «.word 65535.» — десятичное,
  // «.word 10$» — ссылка на локальную метку (§18).
  if (IDVal.equals_insensitive(".word") || IDVal.equals_insensitive(".short") ||
      IDVal.equals_insensitive(".byte")) {
    unsigned Size = IDVal.equals_insensitive(".byte") ? 1 : 2;
    auto parseOne = [&]() -> bool {
      const MCExpr *Value;
      SMLoc ValueEndLoc;
      if (parseLSBAwareExpression(Value, ValueEndLoc))
        return true;
      getStreamer().emitValue(Value, Size, DirLoc);
      return false;
    };
    if (getParser().parseMany(parseOne))
      return directiveFailure("ожидалось выражение — значение элемента данных");
    return ParseStatus::Success;
  }

  // .radix 8|10 — переключение radix «голых» чисел MACRO-11 (§6.3).
  // Аргумент всегда читается ДЕСЯТИЧНЫМ текстом токена (независимо от
  // текущего режима лексинга): иначе «.radix 10» при восьмеричном режиме
  // означало бы восемь и переключиться на десятичный было бы невозможно.
  // Запись «10.» также допускается (точка — маркер десятичной записи).
  if (IDVal.equals_insensitive(".radix")) {
    if (!PDP11AsmOctal) {
      getParser().Error(DirLoc,
                        "«.radix» требует восьмеричного режима MACRO-11 "
                        "(выключен опцией -pdp11-asm-octal=false)");
      return ParseStatus::Failure;
    }
    if (getLexer().isNot(AsmToken::Integer)) {
      getParser().Error(getLexer().getLoc(),
                        "«.radix» ожидает число 8 или 10");
      return ParseStatus::Failure;
    }
    StringRef Num = getLexer().getTok().getString();
    (void)Num.consume_back("."); // «10.» — допустимая запись десятичного
    unsigned Radix;
    if (Num.getAsInteger(10, Radix) || (Radix != 8 && Radix != 10)) {
      getParser().Error(getLexer().getLoc(),
                        "«.radix» поддерживает только 8 или 10, получено «" +
                            Num + "»");
      return ParseStatus::Failure;
    }
    getLexer().Lex(); // число
    if (getLexer().isNot(AsmToken::EndOfStatement))
      return TokError("после аргумента «.radix» ожидается конец строки");
    getLexer().setMacro11Radix(Radix);
    return ParseStatus::Success;
  }

  return ParseStatus::NoMatch; // прочие директивы — общему парсеру
}

ParseStatus PDP11AsmParser::directiveFailure(const Twine &Msg) {
  if (!getParser().hasPendingError()) {
    if (getLexer().is(AsmToken::Error)) {
      // Ошибка лексера ещё не дошла до парсера: AsmParser::Lex превращает
      // токет Error в pending error с текстом лексера и снимает токет
      // (иначе главный цикл напечатал бы её второй раз).
      getParser().addErrorSuffix("");
    } else {
      getParser().TokError(Msg);
    }
  }
  return ParseStatus::Failure;
}

} // namespace

namespace {
/// Фабрика парсера (тип — Target::MCAsmParserCtorTy).
static MCTargetAsmParser *
createPDP11AsmParser(const MCSubtargetInfo &STI, MCAsmParser &P,
                     const MCInstrInfo &MII) {
  return new PDP11AsmParser(STI, P, MII);
}
} // namespace

extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void LLVMInitializePDP11AsmParser() {
  TargetRegistry::RegisterMCAsmParser(getThePDP11Target(),
                                       createPDP11AsmParser);
}



