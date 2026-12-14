//===-- PDP11ISelDAGToDAG.cpp - селектор инструкций PDP-11 ----------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Преобразование легализованного SelectionDAG в машинные инструкции
// PDP-11. Все шаблоны — в PDP11InstrCodeGen.td (PDP11GenDAGISel.inc);
// Select() на E2.3 — чистый SelectCode: ручной разбор адресов
// (ComplexPattern addr, §9) появится вместе с формами памяти (E2.4).
//
//===----------------------------------------------------------------------===//

#include "PDP11.h"
#include "PDP11SelectionDAGInfo.h"
#include "PDP11TargetMachine.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/SelectionDAGISel.h"
#include "llvm/Config/llvm-config.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Function.h"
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

class PDP11DAGToDAGISel : public SelectionDAGISel {
public:
  PDP11DAGToDAGISel() = delete;

  PDP11DAGToDAGISel(PDP11TargetMachine &TM, CodeGenOptLevel OptLevel)
      : SelectionDAGISel(TM, OptLevel) {}

  // Шаблоны из PDP11InstrCodeGen.td.
  #include "PDP11GenDAGISel.inc"

  void Select(SDNode *N) override;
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

void PDP11DAGToDAGISel::Select(SDNode *N) {
  // Целевые хуки выбора (Wrapper в режимы адресации §7.4, сложные
  // адреса §9) — с формами памяти на E2.4; пока всё решают шаблоны.
  SelectCode(N);
}
