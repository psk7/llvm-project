//===-- PDP11ISelDAGToDAG.cpp - селектор инструкций PDP-11 ----------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Преобразование легализованного SelectionDAG в машинные инструкции
// PDP-11. Шаблоны — в PDP11InstrCodeGen.td (PDP11GenDAGISel.inc);
// SelectAddr (ComplexPattern addr, §9.1) сворачивает адрес в тройку
// (mode, base, disp) — этап E2.4:
//   * FrameIndex±const  → режим 6, база FI (X(SP) подставит PEI, §7.3);
//   * символ без базы    → @#A (режим 3 через PC, non-PIC §7.4;
//                          PIC-«A» режимом 67 — E7);
//   * символ с базой     → X(R) со симв. смещением (режим 6);
//   * регистр            → (R) при Disp==0 (режим 1), иначе X(R);
//   * голая константа    → @#A (режим 3, §9.1).
// Косвенность (SelectAddrDeferred, п.34 ТЗ) и автоинкремент (§10) — E4.
//
// Функции с EH-инструкциями (invoke/landingpad) получают честный отказ до
// построения DAG (E2.7): обработка исключений вне объёма (PDP11.md §14.2),
// а без EH-регистров общий код строил бы неопределённые значения.
//
// Маркер широкого сравнения CMP_WIDE2/CMP_WIDE4 (E3.4): копия SETCC' с
// операндами i32/i64, дожившая до ISel как ЗНАЧЕНИЕ, — честный отказ до
// E3.5 (условие ветви забирают BRCOND/BR_CC ещё на легализации).
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "PDP11ISelLowering.h" // reportFatalWideSetcc (маркер CMP_WIDE, E3.4)
#include "PDP11SelectionDAGInfo.h"
#include "PDP11TargetMachine.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/SelectionDAGISel.h"
#include "llvm/Config/llvm-config.h"
#include "llvm/IR/BasicBlock.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Instructions.h"
#include "llvm/Support/Debug.h"
#include "llvm/Support/ErrorHandling.h"
#include "llvm/Support/raw_ostream.h"

// Опкоды PDP11 (PDP11::MOV_rr и т.п.) — PDP11GenDAGISel.inc ссылается на
// них напрямую; секция INSTRINFO_ENUM не входит в HEADER/CTOR_DTOR и в
// PDP11MCTargetDesc.h отсутствует (MSVC-урок §5 п.48 STATE).
#define GET_INSTRINFO_ENUM
#include "PDP11GenInstrInfo.inc"

using namespace llvm;

#define DEBUG_TYPE "pdp11-isel"
#define PASS_NAME "PDP-11 DAG->DAG Pattern Instruction Selection"

namespace {

/// Накапливаемая форма адреса PDP-11 (порт MSP430ISelAddressMode):
/// база — регистр ИЛИ FrameIndex; смещение — константа и/или символ.
struct PDP11ISelAddressMode {
  enum {
    RegBase,
    FrameIndexBase
  } BaseType = RegBase;

  struct {            // This is really a union, discriminated by BaseType!
    SDValue Reg;
    int FrameIndex = 0;
  } Base;

  int16_t Disp = 0;
  const GlobalValue *GV = nullptr;
  const char *ES = nullptr;
  const BlockAddress *BlockAddr = nullptr;

  PDP11ISelAddressMode() = default;

  bool hasSymbolicDisplacement() const {
    return GV != nullptr || ES != nullptr || BlockAddr != nullptr;
  }

#if !defined(NDEBUG) || defined(LLVM_ENABLE_DUMP)
  LLVM_DUMP_METHOD void dump() {
    errs() << "PDP11ISelAddressMode " << this << '\n';
    if (BaseType == RegBase && Base.Reg.getNode() != nullptr) {
      errs() << "Base.Reg ";
      Base.Reg.getNode()->dump();
    } else if (BaseType == FrameIndexBase) {
      errs() << " Base.FrameIndex " << Base.FrameIndex << '\n';
    }
    errs() << " Disp " << Disp << '\n';
    if (GV) {
      errs() << "GV ";
      GV->dump();
      errs() << '\n';
    } else if (ES) {
      errs() << "ES ";
      errs() << ES << '\n';
    } else if (BlockAddr) {
      errs() << "BlockAddr ";
      BlockAddr->dump();
      errs() << '\n';
    }
  }
#endif
};

class PDP11DAGToDAGISel : public SelectionDAGISel {
public:
  PDP11DAGToDAGISel() = delete;

  PDP11DAGToDAGISel(PDP11TargetMachine &TM, CodeGenOptLevel OptLevel)
      : SelectionDAGISel(TM, OptLevel) {}

  // Честный отказ для функций с EH-инструкциями — до построения DAG
  // (обработка исключений вне объёма; см. определение).
  bool runOnMachineFunction(MachineFunction &MF) override;

private:
  bool MatchAddress(SDValue N, PDP11ISelAddressMode &AM);
  bool MatchWrapper(SDValue N, PDP11ISelAddressMode &AM);
  bool MatchAddressBase(SDValue N, PDP11ISelAddressMode &AM);

  // Шаблоны из PDP11InstrCodeGen.td.
  #include "PDP11GenDAGISel.inc"

  // Основной вход: целевые хуки, не покрываемые шаблонами.
  void Select(SDNode *N) override;

  /// FrameIndex as a value
  void selectFrameIndexValue(SDNode *N);

  /// ComplexPattern addr (§9.1): адрес → (mode, base, disp).
  bool SelectAddr(SDValue N, SDValue &Mode, SDValue &Base, SDValue &Disp);
};

class PDP11DAGToDAGISelLegacy : public SelectionDAGISelLegacy {
public:
  static char ID;
  PDP11DAGToDAGISelLegacy(PDP11TargetMachine &TM, CodeGenOptLevel OptLevel)
      : SelectionDAGISelLegacy(
            ID, std::make_unique<PDP11DAGToDAGISel>(TM, OptLevel)) {}
};

} // end anonymous namespace

char PDP11DAGToDAGISelLegacy::ID;

INITIALIZE_PASS(PDP11DAGToDAGISelLegacy, DEBUG_TYPE, PASS_NAME, false, false)

/// Фабрика legacy-прохода (TargetPassConfig::addInstSelector).
FunctionPass *llvm::createPDP11ISelDag(PDP11TargetMachine &TM,
                                       CodeGenOptLevel OptLevel) {
  return new PDP11DAGToDAGISelLegacy(TM, OptLevel);
}

/// Обёртка для нового CodeGen-пайплайна (llc -enable-new-pm,
/// PDP11CodeGenPassBuilder).
PDP11ISelDAGToDAGPass::PDP11ISelDAGToDAGPass(PDP11TargetMachine &TM,
                                             CodeGenOptLevel OptLevel)
    : SelectionDAGISelPass(
          std::make_unique<PDP11DAGToDAGISel>(TM, OptLevel)) {}

/// Обработка исключений — вне объёма (PDP11.md §14.2: исключения C++ не
/// поддерживаются; DwarfCFI в MCAsmInfo — только формат .cfi_-директив).
/// Цель не объявляет EH-регистры (getExceptionPointerRegister == 0), и
/// общий SelectionDAGBuilder для landingpad строит копию из «регистра 0»:
/// неопределённый vreg и мусорный код (в Release без верификатора —
/// молча). Функции с EH-инструкциями (invoke, landingpad, funclet'ы —
/// resume без landingpad не бывает) получают честный отказ до построения
/// DAG; функция с «личностью», но без EH-инструкций компилируется как
/// обычная.
bool PDP11DAGToDAGISel::runOnMachineFunction(MachineFunction &MF) {
  const Function &Fn = MF.getFunction();
  bool HasEHInstr = any_of(Fn, [](const BasicBlock &BB) {
    return any_of(BB, [](const Instruction &I) {
      return isa<InvokeInst, LandingPadInst, CatchSwitchInst, FuncletPadInst>(
          I);
    });
  });
  if (HasEHInstr)
    report_fatal_error("PDP11: обработка исключений (invoke/landingpad/resume) "
                       "вне объёма (PDP11.md §14.2); см. PDP11-STATE.md §4");

  return SelectionDAGISel::runOnMachineFunction(MF);
}

/// MatchWrapper — свернуть PDP11ISD::Wrapper (GlobalAddress /
/// ExternalSymbol / BlockAddress; продюсер — PDP11ISelLowering, §7.4)
/// в символьное смещение адреса. Канон MSP430MatchWrapper.
bool PDP11DAGToDAGISel::MatchWrapper(SDValue N,
                                     PDP11ISelAddressMode &AM) {
  // Если смещение уже символическое — второй символ не вместить
  // (одно доп. слово, §6.1).
  if (AM.hasSymbolicDisplacement())
    return true;

  SDValue N0 = N.getOperand(0);

  if (const auto *G = dyn_cast<GlobalAddressSDNode>(N0)) {
    AM.GV = G->getGlobal();
    AM.Disp += G->getOffset();
  } else if (const auto *S = dyn_cast<ExternalSymbolSDNode>(N0)) {
    AM.ES = S->getSymbol();
  } else {
    AM.BlockAddr = cast<BlockAddressSDNode>(N0)->getBlockAddress();
  }
  return false;
}

/// MatchAddressBase — добавить узел как регистровую базу без рекурсии.
bool PDP11DAGToDAGISel::MatchAddressBase(SDValue N,
                                         PDP11ISelAddressMode &AM) {
  // База уже занята?
  if (AM.BaseType != PDP11ISelAddressMode::RegBase ||
      AM.Base.Reg.getNode())
    return true;

  // По умолчанию — регистровая база.
  AM.BaseType = PDP11ISelAddressMode::RegBase;
  AM.Base.Reg = N;
  return false;
}

/// MatchAddress — рекурсивный сбор адреса (канон MSP430MatchAddress):
/// Constant → Disp; Wrapper → символ; FrameIndex → база-FI; ADD —
/// оба операнда; «X|C» как «X+C», если у X гарантированно пусты биты C.
bool PDP11DAGToDAGISel::MatchAddress(SDValue N, PDP11ISelAddressMode &AM) {
  LLVM_DEBUG(errs() << "MatchAddress: "; AM.dump());

  switch (N.getOpcode()) {
  default:
    break;
  case ISD::Constant: {
    int64_t Val = cast<ConstantSDNode>(N)->getSExtValue();
    AM.Disp += Val;
    return false;
  }

  case PDP11ISD::Wrapper:
    if (!MatchWrapper(N, AM))
      return false;
    break;

  case ISD::FrameIndex:
    if (AM.BaseType == PDP11ISelAddressMode::RegBase &&
        AM.Base.Reg.getNode() == nullptr) {
      AM.BaseType = PDP11ISelAddressMode::FrameIndexBase;
      AM.Base.FrameIndex = cast<FrameIndexSDNode>(N)->getIndex();
      return false;
    }
    break;

  case ISD::ADD: {
    PDP11ISelAddressMode Backup = AM;
    if (!MatchAddress(N.getNode()->getOperand(0), AM) &&
        !MatchAddress(N.getNode()->getOperand(1), AM))
      return false;
    AM = Backup;
    if (!MatchAddress(N.getNode()->getOperand(1), AM) &&
        !MatchAddress(N.getNode()->getOperand(0), AM))
      return false;
    AM = Backup;

    break;
  }

  case ISD::OR:
    // «X | C» как «X + C», если у X биты C гарантированно нулевые.
    if (const auto *CN = dyn_cast<ConstantSDNode>(N.getOperand(1))) {
      PDP11ISelAddressMode Backup = AM;
      int64_t Offset = CN->getSExtValue();
      if (!MatchAddress(N.getOperand(0), AM) &&
          // Смещение не должно было забрать GV-адрес.
          AM.GV == nullptr &&
          // Проверка: (X & C) == 0.
          CurDAG->MaskedValueIsZero(N.getOperand(0), CN->getAPIntValue())) {
        AM.Disp += Offset;
        return false;
      }
      AM = Backup;
    }
    break;
  }

  return MatchAddressBase(N, AM);
}

/// SelectAddr — ComplexPattern addr (§9.1): возвращает тройку операндов
/// (mode, base, disp) для cgmem-слота инструкции.
bool PDP11DAGToDAGISel::SelectAddr(SDValue N, SDValue &Mode, SDValue &Base,
                                    SDValue &Disp) {
  PDP11ISelAddressMode AM;

  if (MatchAddress(N, AM))
    return false;

  SDLoc DL(N);

  // Символ: без базы — абсолютный @#A (режим 3 через PC; non-PIC §7.4,
  // PIC-относительный «A» режимом 67 — E7), с базой — X(R) со симв.
  // смещением (режим 6).
  if (AM.hasSymbolicDisplacement()) {
    if (AM.BaseType == PDP11ISelAddressMode::RegBase &&
        AM.Base.Reg.getNode()) {
      Mode = CurDAG->getTargetConstant(PDP11::AM_IX, DL, MVT::i16);
      Base = AM.Base.Reg;
    } else {
      Mode = CurDAG->getTargetConstant(PDP11::AM_AID, DL, MVT::i16);
      Base = CurDAG->getRegister(PDP11::R7, MVT::i16); // PC
    }

    Disp =
        AM.GV ? CurDAG->getTargetGlobalAddress(AM.GV, DL, MVT::i16, AM.Disp)
      : AM.ES ? CurDAG->getTargetExternalSymbol(AM.ES, MVT::i16)
              : CurDAG->getTargetBlockAddress(AM.BlockAddr, MVT::i16);
    return true;
  }

  // FrameIndex: X(SP) — режим 6, базу подставит eliminateFrameIndex
  // (§7.3), смещение — соседний disp-слот.
  if (AM.BaseType == PDP11ISelAddressMode::FrameIndexBase) {
    Mode = CurDAG->getTargetConstant(PDP11::AM_IX, DL, MVT::i16);
    Base = CurDAG->getTargetFrameIndex(AM.Base.FrameIndex, MVT::i16);
    Disp = CurDAG->getSignedTargetConstant(AM.Disp, DL, MVT::i16);
    return true;
  }

  // Голая константа-адрес: @#const (§9.1: «@#A — константа или
  // глобальный адрес в non-PIC»).
  if (!AM.Base.Reg.getNode()) {
    Mode = CurDAG->getTargetConstant(PDP11::AM_AID, DL, MVT::i16);
    Base = CurDAG->getRegister(PDP11::R7, MVT::i16); // PC
    Disp = CurDAG->getSignedTargetConstant(AM.Disp, DL, MVT::i16);
    return true;
  }

  // Регистровая база: (R) при Disp==0 (режим 1, короче на слово),
  // иначе X(R) (режим 6).
  Mode = CurDAG->getTargetConstant(
      AM.Disp == 0 ? PDP11::AM_IR : PDP11::AM_IX, DL, MVT::i16);
  Base = AM.Base.Reg;
  Disp = CurDAG->getSignedTargetConstant(AM.Disp, DL, MVT::i16);
  return true;
}

// Адрес слота кадра как ЗНАЧЕНИЕ (E2.6; канон MSP430 Select: ISD::FrameIndex
// → ADDframe): «голый» FrameIndex выбирается псевдо ADDframe (LEA, offs 0) —
// его раскрывает eliminateFrameIndex («mov SP|FP,dst»). Сюда попадают только
// узлы-значения (byval-указатель, копия адреса alloca в регистр при -O0):
// адреса load/store поглощает ComplexPattern addr раньше (пользователи
// обходятся до операндов); «add FI, disp» как значение выбирает паттерн
// ADDframe (PDP11InstrCodeGen.td) — со СВЕЖИМ TargetFrameIndex через XForm
// to_tframeindex. Здесь узел морфится/заменяется, и ВСЕ ссылки на него (в
// том числе операнды уже выбранных machine-узлов) ведут на результат
// «ADDframe fi, 0» — поэтому никакой паттерн не должен класть в операнд сам
// узел FrameIndex (дефект E2.6..E3.3 «ADDframe %vreg, imm»;
// PDP11-STATE-EN.md sec. 3.12).
void PDP11DAGToDAGISel::selectFrameIndexValue(SDNode *N) {
  assert(N->getValueType(0) == MVT::i16 && "PDP11: FrameIndex — i16-указатель");
  SDLoc dl(N);
  int FI = cast<FrameIndexSDNode>(N)->getIndex();
  SDValue TFI = CurDAG->getTargetFrameIndex(FI, MVT::i16);
  SDValue Zero = CurDAG->getTargetConstant(0, dl, MVT::i16);
  if (N->hasOneUse()) {
    CurDAG->SelectNodeTo(N, PDP11::ADDframe, MVT::i16, TFI, Zero);
    return;
  }
  ReplaceNode(N, CurDAG->getMachineNode(PDP11::ADDframe, dl, MVT::i16, TFI,
                                        Zero));
}

void PDP11DAGToDAGISel::Select(SDNode *N) {
  // Адресация собирается ComplexPattern'ом addr (SelectAddr выше);
  // индексные загрузки/автоинкремент (§10) — E4. Остальное — шаблоны.
  if (N->getOpcode() == ISD::FrameIndex) {
    selectFrameIndexValue(N);
    return;
  }
  // Маркер широкого сравнения CMP_WIDE2/4 (E3.4): копия SETCC' с операндами
  // i32/i64, до ISel дожившая как ЗНАЧЕНИЕ (для условия ветви её забирают
  // BRCOND/BR_CC ещё на легализации и маркер умирает). Сравнение как
  // значение — честный отказ до E3.5, а не «Cannot select» и не молчаливое
  // select_cc-дерево.
  if (N->getOpcode() == PDP11ISD::CMP_WIDE2 ||
      N->getOpcode() == PDP11ISD::CMP_WIDE4)
    reportFatalWideSetcc();
  SelectCode(N);
}
