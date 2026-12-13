//===-- PDP11.cpp - Зонтичный компонент цели PDP-11 ------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Назначение файла (этап E0, PDP11.md §3.3).
//
// Этот файл нужен только для создания компонентной библиотеки LLVMPDP11:
// некоторые потребители перечисляют в LINK_COMPONENTS весь список
// ${LLVM_TARGETS_TO_BUILD} (например, lld/COFF, lld/ELF, lld/MachO, lld/wasm),
// а llvm_expand_pseudo_components (llvm/cmake/modules/LLVM-Config.cmake) для
// каждой цели из LLVM_TARGETS_TO_BUILD требует наличия библиотеки
// LLVM<target>CodeGen ИЛИ LLVM<target> — иначе конфигурация CMake падает с
// ошибкой «Target <target> is not in the set of libraries».
//
// На этапе E0 кодогенерации ещё нет, поэтому «зонтичный» компонент PDP11
// представлен этой почти пустой библиотекой-якорем. Он не определяет никаких
// символов и не конфликтует с LLVMPDP11Info (TargetInfo/PDP11TargetInfo.cpp),
// где находится реальная регистрация цели (LLVMInitializePDP11TargetInfo).
//
// На этапе E2 появится библиотека LLVMPDP11CodeGen — проверка в
// llvm_expand_pseudo_components начнёт проходить по первой ветке
// (CodeGen), и этот якорь можно будет удалить вместе с объявлением
// LLVMPDP11 в PDP11/CMakeLists.txt.
//
//===----------------------------------------------------------------------===//

#include "llvm/Support/Compiler.h"
