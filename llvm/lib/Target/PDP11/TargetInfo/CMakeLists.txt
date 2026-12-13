# Регистрация компонента LLVMPDP11Info (этап E0, PDP11.md §3.3).
# Библиотека входит в компонентную группу PDP11; агрегатный псевдокомпонент
# AllTargetsInfos подхватывает её автоматически, и инструменты (llc, llvm-mc)
# получают функцию LLVMInitializePDP11TargetInfo — цель «pdp11» видна в
# llc -version. Структура повторяет MSP430/TargetInfo.
add_llvm_component_library(LLVMPDP11Info
  PDP11TargetInfo.cpp

  LINK_COMPONENTS
  MC
  Support

  ADD_TO_COMPONENT
  PDP11
  )

