# Компонент MC-описания PDP-11 (этап E1, PDP11.md §4/§6):
# регистрация всех MC-фабрик, кодировщик, принтер, бэкенд ассемблера,
# ELF-писатель и стример.
add_llvm_component_library(LLVMPDP11Desc
  PDP11AsmBackend.cpp
  PDP11ELFObjectWriter.cpp
  PDP11ELFStreamer.cpp
  PDP11InstPrinter.cpp
  PDP11MCAsmInfo.cpp
  PDP11MCCodeEmitter.cpp
  PDP11MCTargetDesc.cpp

  LINK_COMPONENTS
  BinaryFormat
  MC
  PDP11Info
  Support

  ADD_TO_COMPONENT
  PDP11
  )
