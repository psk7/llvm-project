# Цель PDP-11 (экспериментальная, PDP11.md §2; этапы E0–E1).
#
# Сборка включается опцией
#   -DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11
#
# Кодогенерация (TargetMachine/ISel) появится на этапе E2 — тогда здесь
# будет add_llvm_target(PDP11CodeGen ...), а временные механизмы E0
# (зонтичная библиотека-якорь LLVMPDP11 и include_directories ниже)
# будут удалены (см. README.md, журнал решений PDP11.md §20).
#
# Структура повторяет llvm/lib/Target/MSP430 (см. PDP11.md §4).

add_llvm_component_group(PDP11)

# Включение корня цели в include-пути (до add_subdirectory!).
#
# Полноценные цели получают это автоматически: макрос add_llvm_target
# (llvm/cmake/modules/AddLLVM.cmake) вызывает
#   include_directories(BEFORE ${CMAKE_CURRENT_BINARY_DIR}
#                              ${CMAKE_CURRENT_SOURCE_DIR})
# — директива имеет область действия «каталог», поэтому попадает во все
# подкаталоги (TargetInfo, MCTargetDesc, AsmParser, Disassembler), и include
# вида #include "TargetInfo/PDP11TargetInfo.h" работает у всех, как у MSP430.
# На этапе E1 add_llvm_target ещё не вызывается (нет CodeGen), поэтому
# повторяем его include-настройку здесь. На этапе E2 строки ниже станут
# лишними и их можно будет удалить.
include_directories(BEFORE
  ${CMAKE_CURRENT_BINARY_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR})

# Зонтичный компонент PDP11 (якорная библиотека, PDP11.cpp).
#
# Требуется, потому что потребители вроде lld/* кладут в LINK_COMPONENTS весь
# ${LLVM_TARGETS_TO_BUILD}, а llvm_expand_pseudo_components для каждой цели
# требует LLVM<target>CodeGen ИЛИ LLVM<target>. На этапе E2 появится
# LLVMPDP11CodeGen — проверка начнёт проходить по первой ветке, и этот
# якорь можно будет удалить. Подробное обоснование — в PDP11.cpp.
add_llvm_component_library(LLVMPDP11
  PDP11.cpp

  LINK_COMPONENTS
  Support

  ADD_TO_COMPONENT
  PDP11
  )

#--- TableGen: генерация MC-таблиц (PDP11.md §6) ---------------------------
# DagISel/CallingConv появятся на этапе E2, AsmMatcher не используется
# (парсер ручной).

set(LLVM_TARGET_DEFINITIONS PDP11.td)

tablegen(LLVM PDP11GenAsmWriter.inc -gen-asm-writer)
tablegen(LLVM PDP11GenDisassemblerTables.inc -gen-disassembler)
tablegen(LLVM PDP11GenInstrInfo.inc -gen-instr-info)
tablegen(LLVM PDP11GenMCCodeEmitter.inc -gen-emitter)
tablegen(LLVM PDP11GenRegisterInfo.inc -gen-register-info)
tablegen(LLVM PDP11GenSubtargetInfo.inc -gen-subtarget)

add_public_tablegen_target(PDP11CommonTableGen)

add_subdirectory(MCTargetDesc)
add_subdirectory(TargetInfo)
add_subdirectory(AsmParser)
add_subdirectory(Disassembler)
