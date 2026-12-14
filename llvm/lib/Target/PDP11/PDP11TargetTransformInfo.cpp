//===-- PDP11TargetTransformInfo.cpp - TTI для PDP-11 ----------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Реализация минимального TTI PDP-11 (этап E2.1): конструктор полностью
// делегирует базовому BasicTTIImpl — тот сам берёт Subtarget и
// TargetLowering через TargetMachine (сейчас getTargetLowering()
// субтаргета возвращает nullptr, что допустимо: TTI-запросы идут только
// при наличии функций, а E2.1 работает с модулями без функций).
//
//===----------------------------------------------------------------------===//

#include "PDP11TargetTransformInfo.h"

using namespace llvm;

/// Конструктор: см. комментарий к файлу.
PDP11TTIImpl::PDP11TTIImpl(const TargetMachine *TM, const Function &F)
    : BasicTTIImpl(TM, F) {}
