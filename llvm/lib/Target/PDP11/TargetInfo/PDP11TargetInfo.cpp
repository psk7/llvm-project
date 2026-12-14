//===-- PDP11TargetInfo.cpp - PDP-11 Target Implementation ----------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Регистрация цели PDP-11 в TargetRegistry (этап E0, PDP11.md §3).
//
// Функция LLVMInitializePDP11TargetInfo вызывается инфраструктурой LLVM
// (InitializeAllTargetInfos, см. llvm/Support/TargetSelect.h) для каждой
// собранной цели. Она регистрирует минимальное описание: имя «pdp11»,
// строку для llc -version и привязку к Triple::pdp11, благодаря чему
// инструменты (llc, llvm-mc и др.) узнают о существовании архитектуры.
// Полное MC-описание и кодогенерация появятся на этапах E1/E2 (функции
// LLVMInitializePDP11TargetMC и LLVMInitializePDP11Target в MCTargetDesc
// и в файле TargetMachine).
//
//===----------------------------------------------------------------------===//

#include "TargetInfo/PDP11TargetInfo.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Support/Compiler.h"
using namespace llvm;

/// Единственный глобальный объект цели PDP-11.
/// Статический объект создаётся при первом обращении и живёт до конца
/// процесса; TargetRegistry хранит только указатель на него.
Target &llvm::getThePDP11Target() {
  static Target ThePDP11Target;
  return ThePDP11Target;
}

// Внешняя функция регистрации цели: вызывается из Targets.def
// (см. InitializeAllTargetInfos). LLVM_EXTERNAL_VISIBILITY требуется,
// чтобы символ был доступен при сборке LLVM как набора разделяемых библиотек.
extern "C" LLVM_ABI LLVM_EXTERNAL_VISIBILITY void
LLVMInitializePDP11TargetInfo() {
  // Регистрируем цель с именем «pdp11» (совпадает с именем архитектуры
  // в Triple, PDP11.md §0 п.2), описанием «PDP-11 [experimental]»
  // (цель экспериментальная) и именем архитектуры «PDP11»
  // (используется как префикс в именах библиотек и ключах).
  RegisterTarget<Triple::pdp11> X(getThePDP11Target(), "pdp11",
                                   "PDP-11 [experimental]", "PDP11");
}

// ---------------------------------------------------------------------------
// ПРИМЕЧАНИЕ по этапам: функция LLVMInitializePDP11TargetMC (регистрация
// MC-компонентов) определена в MCTargetDesc/PDP11MCTargetDesc.cpp (этап E1),
// LLVMInitializePDP11Target (регистрация TargetMachine) — с этапа E2.1 в
// PDP11TargetMachine.cpp (канон MSP430: RegisterTargetMachine рядом с
// самим классом). Здесь остаётся только регистрация описания цели (TargetInfo).
// ---------------------------------------------------------------------------

