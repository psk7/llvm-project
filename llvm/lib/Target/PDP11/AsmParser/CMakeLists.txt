# Ассемблерный парсер PDP-11 (этап E1): полностью ручной разбор
# всех режимов адресации (PDP11.md §6.3); генерируемый матчер не используется.
add_llvm_component_library(LLVMPDP11AsmParser
  PDP11AsmParser.cpp

  LINK_COMPONENTS
  CodeGenTypes
  MC
  MCParser
  PDP11Desc
  PDP11Info
  Support

  ADD_TO_COMPONENT
  PDP11
  )
