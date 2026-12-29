# Цель PDP-11 (экспериментальная, PDP11.md §2; этапы E0–E2).
#
# Сборка включается опцией
#   -DLLVM_EXPERIMENTAL_TARGETS_TO_BUILD=PDP11
#
# Структура повторяет llvm/lib/Target/MSP430 (см. PDP11.md §4):
# корневая библиотека LLVMPDP11CodeGen — кодогенерация (создана на этапе
# E2.1); библиотеки MC-слоя — в подкаталогах MCTargetDesc/TargetInfo/
# AsmParser/Disassembler (этапы E0–E1).
#
# Времянки E0 удалены на E2.1 (см. README.md, журнал PDP11.md §20):
#   - зонтичная библиотека-якорь LLVMPDP11 (PDP11.cpp): с появлением
#     LLVMPDP11CodeGen проверка llvm_expand_pseudo_components проходит
#     по ветке CodeGen и якорь больше не нужен;
#   - include_directories(BEFORE …): то же самое делает макрос
#     add_llvm_target (область действия «каталог» — включает попадают
#     во все подкаталоги, как у MSP430).

add_llvm_component_group(PDP11)

#--- TableGen: генерация таблиц (PDP11.md §6) -------------------------------
# AsmMatcher НЕ генерируется: парсер полностью ручной (§6.3).
# GenDAGISel/CallingConv/SDNodeInfo добавлены на E2.1 (план PDP11-STATE.md
# §4): DagISel — матчер PDP11ISelDAGToDAG (E2.3+), CallingConv —
# PDP11CallingConv.td (E2.6: CC_PDP11/RetCC_PDP11).

set(LLVM_TARGET_DEFINITIONS PDP11.td)

tablegen(LLVM PDP11GenAsmWriter.inc -gen-asm-writer)
tablegen(LLVM PDP11GenCallingConv.inc -gen-callingconv)
tablegen(LLVM PDP11GenDAGISel.inc -gen-dag-isel)
tablegen(LLVM PDP11GenDisassemblerTables.inc -gen-disassembler)
tablegen(LLVM PDP11GenInstrInfo.inc -gen-instr-info)
tablegen(LLVM PDP11GenMCCodeEmitter.inc -gen-emitter)
tablegen(LLVM PDP11GenRegisterInfo.inc -gen-register-info)
tablegen(LLVM PDP11GenSDNodeInfo.inc -gen-sd-node-info)
tablegen(LLVM PDP11GenSubtargetInfo.inc -gen-subtarget)

add_public_tablegen_target(PDP11CommonTableGen)

#--- Кодогенерация (этапы E2.1–E2.6) ------------------------------------------
# E2.1 — каркас: TargetMachine/Subtarget/TTI/SelectionDAGInfo/AsmPrinter/
# MCInstLower. E2.2 — машинный слой: RegisterInfo/InstrInfo + оболочка
# FrameLowering. E2.3 — селекция: ISelLowering, ISelDAGToDAG, новый
# пайплайн (CodeGenPassBuilder + PassRegistry.def; обёртки AsmPrinter —
# в PDP11AsmPrinter.cpp/h). E2.6 — вызовы/кадр: полный FrameLowering,
# PDP11MachineFunctionInfo. Список LINK_COMPONENTS — по образцу MSP430.

add_llvm_target(PDP11CodeGen
  PDP11AsmPrinter.cpp
  PDP11CodeGenPassBuilder.cpp
  PDP11ExpandBRCC.cpp
  PDP11FormSOB.cpp
  PDP11FrameLowering.cpp
  PDP11InstrInfo.cpp
  PDP11ISelDAGToDAG.cpp
  PDP11ISelLowering.cpp
  PDP11MCInstLower.cpp
  PDP11MachineFunctionInfo.cpp
  PDP11RegisterInfo.cpp
  PDP11SelectionDAGInfo.cpp
  PDP11Subtarget.cpp
  PDP11TargetMachine.cpp
  PDP11TargetTransformInfo.cpp

  LINK_COMPONENTS
  Analysis
  AsmPrinter
  CodeGen
  CodeGenTypes
  Core
  IRPrinter
  MC
  ObjCARC
  PDP11Desc
  PDP11Info
  Scalar
  SelectionDAG
  Support
  Target
  TargetParser
  TransformUtils

  ADD_TO_COMPONENT
  PDP11
  )

add_subdirectory(MCTargetDesc)
add_subdirectory(TargetInfo)
add_subdirectory(AsmParser)
add_subdirectory(Disassembler)
