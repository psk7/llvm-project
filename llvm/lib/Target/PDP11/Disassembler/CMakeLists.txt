# Дизассемблер PDP-11 (этап E1): генерированные таблицы первого слова +
# кастомные методы декодирования GenOp (PDP11.md §6.4).
add_llvm_component_library(LLVMPDP11Disassembler
  PDP11Disassembler.cpp

  LINK_COMPONENTS
  MC
  MCDisassembler
  PDP11Desc
  PDP11Info
  Support

  ADD_TO_COMPONENT
  PDP11
  )
