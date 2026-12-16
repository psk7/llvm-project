; Check that we accept functions with '$' in the name.

; RUN: llc -mtriple=pdp11-unknown-none-elf < %s | FileCheck %s

define hidden i16 @"_Z54bar$ompvariant$bar"() {
entry:
  ret i16 2
}
