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
// Полное произведение i16 (E3.8): узел MUL_LOHI выбирает C++
// (selectMulLoHi): входная пара REG_SEQUENCE, форма MUL_PAIR_rr/ir, слова
// результата — EXTRACT_SUBREG.
// Деление i16 со знаком (E3.9): узел DIVREM выбирает C++ (selectDivRem):
// псевдо DIVMOD_rr/ir (результат — пара GR32Pair), слова результата —
// EXTRACT_SUBREG. Сдвиги/вращения i16 (E3.10/E3.11, §8.1) выбирают
// ПАТТЕРНЫ: узлы SHLI/SRAI/SRLI/ROTLI/ROTRI → псевдо SHL16/SRA16/SRL16/
// ROTL16/ROTR16, узлы SHLV/SRAV/SRLV/ROTLV/ROTRV → SHL16L/…16V, ROTL16V/
// ROTR16V (раскрытия — PDP11InstrInfo / PDP11ISelLowering).
// Сдвиги i32/i64 (E3.12, §8.2) — тоже паттернами: узлы SHL32/SRA32/SRL32,
// SHL64/SRA64/SRL64 → псевдо SHL32/…/SRL64V (раскрытие — emitWideShift).
//
// Функции с EH-инструкциями (invoke/landingpad) получают честный отказ до
// построения DAG (E2.7): обработка исключений вне объёма (PDP11.md §14.2),
// а без EH-регистров общий код строил бы неопределённые значения.
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "MCTargetDesc/PDP11BaseInfo.h"
#include "PDP11MachineFunctionInfo.h"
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

  // (E3.9b) Стереть порядок «обращение к SP ↔ libcall» блока — в начале
  // выбора каждого блока (до построения DAG следующего): узлы предыдущего
  // блока умирают вместе с его SelectionDAG (см. PDP11MachineFunctionInfo).
  void PreprocessISelDAG() override;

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

  /// Полное произведение i16 (E3.8): узел MUL_LOHI → MUL_PAIR_rr/ir.
  void selectMulLoHi(SDNode *N);

  /// Деление i16 со знаком (E3.9): узел DIVREM → DIVMOD_rr/ir.
  void selectDivRem(SDNode *N);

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

void PDP11DAGToDAGISel::PreprocessISelDAG() {
  MF->getInfo<PDP11MachineFunctionInfo>()->resetSPChain();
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

// Полное произведение i16 (E3.8, §8.3): узел MUL_LOHI → MUL_PAIR_rr (источник
// — регистр) или MUL_PAIR_ir (источник — константа). Пара — цельная:
//   * вход: REG_SEQUENCE(IMPLICIT_DEF:sub_lo, множимое:sub_hi) — множимое
//     в чётном
//     регистре, младшее слово пары командой не читается (undef);
//   * двухадресность (Constraints «$src1 = $dst» в TD): копию «dst = COPY
//     src1» вставит TwoAddressInstructionPass, уберёт коалесцер (-O1+);
//   * слова результата: машинные узлы EXTRACT_SUBREG sub_lo / sub_hi — только
//     для используемых значений (пока узел с типом i32 в DAG не выбран,
//     пользовательские узлы-слова строятся сразу машинами).
// Машинные узлы создаются здесь напрямую: узел с типом i32 в DAG до селекции
// невозможен — операционная легализация требует легальных типов у всех
// узлов (LegalizeDAG.cpp, «Unexpected illegal type!»), а i32 на цели
// нелегален (§7.4); тип значения узлов пары — легальный i16 (см. ниже:
// так требует ILP-планировщик SDAG).
void PDP11DAGToDAGISel::selectMulLoHi(SDNode *N) {
  SDLoc dl(N);
  SDValue A = N->getOperand(0);
  SDValue B = N->getOperand(1);
  // Младшее слово входа не читается: IMPLICIT_DEF — МАШИННЫЙ узел (не
  // ISD::UNDEF: узел-значение из пула селектор уже прошли и не выберет, а
  // невыбранный ISD-узел в операндах машинного рвёт планировщик).
  SDValue UndefLo(CurDAG->getMachineNode(TargetOpcode::IMPLICIT_DEF, dl,
                                         MVT::i16),
                  0);
  // Операнды машинного узла REG_SEQUENCE (канон ARM createGPRPairNode, RISCV
  // buildGPRPair): индекс регистрационного класса пары, затем пары
  // «значение, индекс подрегистра».
  SDValue PairOps[5] = {
      CurDAG->getTargetConstant(PDP11::GR32PairRegClassID, dl, MVT::i32),
      UndefLo,
      CurDAG->getTargetConstant(PDP11::sub_lo, dl, MVT::i32), A,
      CurDAG->getTargetConstant(PDP11::sub_hi, dl, MVT::i32)};
  // Тип результата пары — ЛЕГАЛЬНЫЙ MVT::i16 (не i32 и не Untyped): на цели
  // без модели планирования в -O1+ работает ILP-планировщик SDAG, и он
  // читает по типу значения каждого используемого результата давление
  // регистров — getRepRegClassFor(VT)->getID() (RegPressureDiff /
  // scheduledNode): нелегальный тип и Untyped дают nullptr. Тип значения
  // машинного узла нужен ТОЛЬКО планировщику: класс vreg берётся из
  // дескриптора инструкции, а у REG_SEQUENCE — из операнда 0.
  SDNode *PairInN = CurDAG->getMachineNode(TargetOpcode::REG_SEQUENCE, dl,
                                           MVT::i16, PairOps);
  SDValue PairIn(PairInN, 0);
  // Константа — форма с непосредственным источником («mul #imm,Reven»):
  // та же APInt слова i16, что у imm:$src2 формы MUL_ir (E3.7) —
  // InstrEmitter печатает её знаково-расширенной (как «mul #-71100»).
  bool IsImm = isa<ConstantSDNode>(B);
  if (IsImm)
    B = CurDAG->getTargetConstant(cast<ConstantSDNode>(B)->getAPIntValue(), dl,
                                  MVT::i16);
  SDValue MulOps[2] = {PairIn, B};
  SDNode *MulN = CurDAG->getMachineNode(
      IsImm ? PDP11::MUL_PAIR_ir : PDP11::MUL_PAIR_rr, dl, MVT::i16, MulOps);
  SDValue Pair(MulN, 0);
  // Слова результата — машинные узлы EXTRACT_SUBREG, и только для
  // используемых значений (неиспользуемый ISD-узел, созданный селектором,
  // не выбирается; на -O1+ список SUnit строится по ВСЕМ узлам DAG — такой
  // узел рвёт планировщик).
  auto Extract = [&](unsigned SubIdx) {
    SDValue OpsE[2] = {Pair, CurDAG->getTargetConstant(SubIdx, dl, MVT::i32)};
    return SDValue(CurDAG->getMachineNode(TargetOpcode::EXTRACT_SUBREG, dl,
                                          MVT::i16, OpsE),
                   0);
  };
  if (N->hasAnyUseOfValue(0))
    ReplaceUses(SDValue(N, 0), Extract(PDP11::sub_lo));
  if (N->hasAnyUseOfValue(1))
    ReplaceUses(SDValue(N, 1), Extract(PDP11::sub_hi));
  CurDAG->RemoveDeadNode(N);
}

// Деление i16 со знаком (E3.9, §8.3): узел DIVREM → псевдо DIVMOD_rr
// (делитель — регистр) или DIVMOD_ir (делитель — константа). Результат —
// ЦЕЛАЯ пара GR32Pair: делимое заносит в нечётный регистр пары (sub_lo)
// раскрытие псевдо после регаллокации («mov делимое,Rodd; sxt Reven; div
// src,Reven», PDP11InstrInfo::expandPostRAPseudo) — входной пары, как у
// MUL_LOHI, и двухадресной связки нет. Частное — sub_hi (чётный регистр R),
// остаток — sub_lo (R+1).
//   * слова результата: машинные узлы EXTRACT_SUBREG — только для
//     используемых значений (урок E3.8: неиспользуемый ISD-узел, созданный
//     селектором, не выбирается и рвёт планировщик);
//   * тип значения узла пары — ЛЕГАЛЬНЫЙ MVT::i16 (не i32: так требует
//     ILP-планировщик SDAG, см. selectMulLoHi; класс vreg — из дескриптора
//     инструкции);
//   * делимое-константа («100 / x»): остаётся ISD::Constant — цикл селекции
//     материализует его формой MOV_ir (шаблон imm), когда до него дойдёт;
//     делитель-константа — форма с непосредственным операндом (та же APInt
//     слова i16, что у imm:$src2 формы MUL_ir, E3.7).
void PDP11DAGToDAGISel::selectDivRem(SDNode *N) {
  SDLoc dl(N);
  SDValue A = N->getOperand(0);
  SDValue B = N->getOperand(1);
  bool IsImm = isa<ConstantSDNode>(B);
  if (IsImm)
    B = CurDAG->getTargetConstant(cast<ConstantSDNode>(B)->getAPIntValue(), dl,
                                  MVT::i16);
  SDValue Ops[2] = {A, B};
  SDValue Pair(CurDAG->getMachineNode(
                   IsImm ? PDP11::DIVMOD_ir : PDP11::DIVMOD_rr, dl, MVT::i16,
                   Ops),
               0);
  auto Extract = [&](unsigned SubIdx) {
    SDValue OpsE[2] = {Pair, CurDAG->getTargetConstant(SubIdx, dl, MVT::i32)};
    return SDValue(CurDAG->getMachineNode(TargetOpcode::EXTRACT_SUBREG, dl,
                                          MVT::i16, OpsE),
                   0);
  };
  if (N->hasAnyUseOfValue(0))
    ReplaceUses(SDValue(N, 0), Extract(PDP11::sub_hi));   // частное
  if (N->hasAnyUseOfValue(1))
    ReplaceUses(SDValue(N, 1), Extract(PDP11::sub_lo));   // остаток
  CurDAG->RemoveDeadNode(N);
}

void PDP11DAGToDAGISel::Select(SDNode *N) {
  // Адресация собирается ComplexPattern'ом addr (SelectAddr выше);
  // индексные загрузки/автоинкремент (§10) — E4. Остальное — шаблоны
  // (сравнение i32/i64 — и ветвь, и значение — целевые узлы BR_CC_WIDE*/
  // SELECT_CC_WIDE* с паттернами; E3.4/E3.5).
  if (N->getOpcode() == ISD::FrameIndex) {
    selectFrameIndexValue(N);
    return;
  }
  // Полное произведение i16 (E3.8): пара регистров — C++ (см. выше).
  if (N->getOpcode() == PDP11ISD::MUL_LOHI) {
    selectMulLoHi(N);
    return;
  }
  // Деление i16 со знаком (E3.9): пара регистров — C++ (см. выше).
  if (N->getOpcode() == PDP11ISD::DIVREM) {
    selectDivRem(N);
    return;
  }
  SelectCode(N);
}
