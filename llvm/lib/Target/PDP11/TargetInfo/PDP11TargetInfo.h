//===-- PDP11TargetInfo.h - PDP-11 Target Implementation ---------*- C++ -*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Заголовок регистрации цели PDP-11 (этап E0 технического задания PDP11.md).
// Здесь объявлена только глобальная цель Target; всё остальное (MC-слой,
// кодогенерация) подключается на последующих этапах через отдельные функции
// регистрации LLVMInitializePDP11TargetMC и т. п.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_PDP11_TARGETINFO_PDP11TARGETINFO_H
#define LLVM_LIB_TARGET_PDP11_TARGETINFO_PDP11TARGETINFO_H

namespace llvm {

class Target;

/// Единственный глобальный объект цели PDP-11 в TargetRegistry.
Target &getThePDP11Target();

} // namespace llvm

#endif // LLVM_LIB_TARGET_PDP11_TARGETINFO_PDP11TARGETINFO_H
