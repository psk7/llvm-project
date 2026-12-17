; ЭТАП E2.6 (PDP11-STATE.md §4): ВЫЗОВЫ — LowerCall: CALLSEQ_START/END
; (Фаза 1 §7.3: hasReservedCallFrame, область исходящих аргументов — в
; прологе; псевдо ADJCALLSTACK* стирает PEI), аргументы — CopyToReg R0 и
; записи в область исходящих, узел PDP11ISD::CALL → «JSR PC,<приёмник>»
; (§9.3 п.2: только относительный 67 / абсолютный 37 / регистровый 1 —
; «JSR R,Rn» (режим 0) запрещён). Стек чистит ВЫЗЫВАЮЩИЙ (§0 п.12).
; Callee-saved наборы ЗАВИСЯТ от типа результата вызываемого (§7.2):
; узел вызова несёт маску CSR_PDP11_Ret{16,32,64} по числу регистров
; результата — единственное место ABI, зависящее от сигнатуры.
; Хвостовые вызовы не поддерживаются (E5): tail call — обычный вызов.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Маска callee-saved на узле вызова (MIR сразу после ISel).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым объектом.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0
@fptr = global ptr @callee

; Вызываемый: x → R0, y → 4(SP) (при одном сохранённом R1: StackSize 2,
; адрес входного 2(SP) = SP + 2 + 2).
; CHECK-LABEL: callee:
; CHECK:      mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov 4(SP), R1
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define i16 @callee(i16 %x, i16 %y) {
  %s = add i16 %x, %y
  ret i16 %s
}

declare i16 @ext(i16, i16)

; Прямой вызов: %a уже в R0, %b — из входного кадра в область исходящих
; (копия SP в R1, «mov R2, @R1» = запись по (R1)); «jsr PC, callee» —
; относительный (режим 67, релокация R_PDP11_PC16).
; CHECK-LABEL: direct:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: mov 10(SP), R2
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov R2, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: rts PC
define i16 @direct(i16 %a, i16 %b) {
  %r = call i16 @callee(i16 %a, i16 %b)
  ret i16 %r
}

; Внешний символ — та же форма (undefined symbol уходит релокацией).
; CHECK-LABEL: external:
; CHECK:      jsr PC, ext
define i16 @external(i16 %a, i16 %b) {
  %r = call i16 @ext(i16 %a, i16 %b)
  ret i16 %r
}

; Косвенный через регистр: «jsr PC, @R1» = JSR PC,(R1) (режим 1; НЕ режим 0).
; CHECK-LABEL: indirect:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: mov R0, R1
; CHECK-NEXT: mov 10(SP), R0
; CHECK-NEXT: mov SP, R2
; CHECK-NEXT: mov #7, @R2
; CHECK-NEXT: jsr PC, @R1
define i16 @indirect(ptr %f, i16 %x) {
  %r = call i16 %f(i16 %x, i16 7)
  ret i16 %r
}

; Косвенный через глобальный указатель.
; CHECK-LABEL: viaGlobal:
; CHECK:      mov @#fptr, R1
; CHECK-NEXT: mov SP, R2
; CHECK-NEXT: mov #3, @R2
; CHECK-NEXT: jsr PC, @R1
define i16 @viaGlobal(i16 %x) {
  %f = load ptr, ptr @fptr
  %r = call i16 %f(i16 %x, i16 3)
  ret i16 %r
}

; Вызов по константному адресу: «jsr PC, @#1750» (1750₈ = 1000, режим 37).
; CHECK-LABEL: byConst:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov SP, R0
; CHECK-NEXT: mov #10, @R0
; CHECK-NEXT: mov #11, R0
; CHECK-NEXT: jsr PC, @#1750
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
define i16 @byConst() {
  %f = inttoptr i16 1000 to ptr
  %r = call i16 %f(i16 9, i16 8)
  ret i16 %r
}

; tail call → обычный вызов (хвостовые — E5).
; CHECK-LABEL: tailc:
; CHECK:      jsr PC, callee
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define i16 @tailc(i16 %a) {
  %r = tail call i16 @callee(i16 %a, i16 1)
  ret i16 %r
}

; fastcc — то же соглашение (C и Fast lowering'ятся одинаково).
; CHECK-LABEL: fastf:
; CHECK:      jsr PC, callee
define fastcc i16 @fastf(i16 %a) {
  %r = call fastcc i16 @callee(i16 %a, i16 2)
  ret i16 %r
}

; «Вызов из вызова»: результат первого — аргумент второго (R0 сшит glue),
; область исходящих — одна на обе точки вызова (max, а не сумма).
; CHECK-LABEL: nested:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #1, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #2, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define i16 @nested(i16 %a) {
  %x = call i16 @callee(i16 %a, i16 1)
  %y = call i16 @callee(i16 %x, i16 2)
  ret i16 %y
}

; Вызовы в обеих ветвях CFG: область исходящих одна (tst -(SP) в прологе),
; эпилог один — в блоке слияния.
; CHECK-LABEL: branchy:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: sub #10, SP
; CHECK-NEXT: .cfi_def_cfa_offset 14
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov R0, 4(SP)
; CHECK-NEXT: mov 14(SP), R1
; CHECK-NEXT: mov R1, 6(SP)
; CHECK-NEXT: cmp R0, R1
; CHECK-NEXT: bge .LBB
; CHECK:      mov 4(SP), R0
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #1, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK:      mov 6(SP), R0
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #2, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK:      mov 2(SP), R0
; CHECK-NEXT: add #10, SP
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
define i16 @branchy(i16 %a, i16 %b) {
  %c = icmp slt i16 %a, %b
  br i1 %c, label %t, label %f
t:
  %x = call i16 @callee(i16 %a, i16 1)
  br label %m
f:
  %y = call i16 @callee(i16 %b, i16 2)
  br label %m
m:
  %p = phi i16 [ %x, %t ], [ %y, %f ]
  ret i16 %p
}

; Результатозависимая маска callee-saved (§7.2, п.14): у callee с
; результатом i32 набор Ret32 (R2..R5) — R1 НЕ сохраняется; с i16 — Ret16
; (R1..R5). Значение %x живо через оба вызова: через вызов Ret32 его нельзя
; держать в R1 — оно уходит в слот кадра; через вызов Ret16 — живёт в R1.
; MIR:      CALL @callee32, $r0, csr_pdp11_ret32
; MIR:      CALL @callee16, $r0, csr_pdp11_ret16
; CHECK-LABEL: liveacross:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: mov R0, 0(SP)
; CHECK-NEXT: jsr PC, callee32
; CHECK-NEXT: mov 0(SP), R1
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov R0, @#g
; CHECK-NEXT: jsr PC, callee16
; CHECK-NEXT: mov R0, @#g
; CHECK-NEXT: tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: rts PC
declare i32 @callee32(i16)
declare i16 @callee16(i16)
define void @liveacross(i16 %x) {
  %r32 = call i32 @callee32(i16 %x)
  %lo = trunc i32 %r32 to i16
  %s = add i16 %lo, %x
  store i16 %s, ptr @g
  %r16 = call i16 @callee16(i16 %s)
  store i16 %r16, ptr @g
  ret void
}

; Вызов в теле цикла с длинной задней гранью: BranchRelaxation (E2.5) учиты-
; вает 4 байта CALL — задняя грань дальше −256 байт: условная ветвь
; инвертируется на ближний выход («bge .LBB0_2»), дальняя — «jmp .LBB0_1».
; Фикс дефекта E2.5: phi-копии счётчиков цикла (mov R0, R3 и два спилла)
; встают ДО сравнения, «cmp» и «bge» идут вплотную (до фикса здесь было
; «cmp; mov; mov; bge» — bge читал флаги mov).
; CHECK-LABEL: farloop:
; CHECK:      jsr PC, callee
; CHECK-NEXT: mov R0, R2
; CHECK-NEXT: mov 2(SP), R0
; CHECK-NEXT: add #1, R2
; CHECK-NEXT: mov R2, 4(SP)
; CHECK-NEXT: add #1, R0
; CHECK-NEXT: mov R0, R3
; CHECK-NEXT: mov R3, 12(SP)
; CHECK-NEXT: mov R2, 14(SP)
; CHECK-NEXT: cmp R0, R1
; CHECK-NEXT: bge .LBB
; CHECK:      jmp .LBB
define i16 @farloop(i16 %n, i16 %v) {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inext, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %anext, %loop ]
  %x0 = add i16 %acc, %v
  %x1 = add i16 %x0, %v
  %x2 = add i16 %x1, %v
  %x3 = add i16 %x2, %v
  %x4 = add i16 %x3, %v
  %x5 = add i16 %x4, %v
  %x6 = add i16 %x5, %v
  %x7 = add i16 %x6, %v
  %x8 = add i16 %x7, %v
  %x9 = add i16 %x8, %v
  %x10 = add i16 %x9, %v
  %x11 = add i16 %x10, %v
  %x12 = add i16 %x11, %v
  %x13 = add i16 %x12, %v
  %x14 = add i16 %x13, %v
  %x15 = add i16 %x14, %v
  %x16 = add i16 %x15, %v
  %x17 = add i16 %x16, %v
  %x18 = add i16 %x17, %v
  %x19 = add i16 %x18, %v
  %x20 = add i16 %x19, %v
  %x21 = add i16 %x20, %v
  %x22 = add i16 %x21, %v
  %x23 = add i16 %x22, %v
  %x24 = add i16 %x23, %v
  %x25 = add i16 %x24, %v
  %x26 = add i16 %x25, %v
  %x27 = add i16 %x26, %v
  %x28 = add i16 %x27, %v
  %x29 = add i16 %x28, %v
  %x30 = add i16 %x29, %v
  %x31 = add i16 %x30, %v
  %x32 = add i16 %x31, %v
  %x33 = add i16 %x32, %v
  %x34 = add i16 %x33, %v
  %x35 = add i16 %x34, %v
  %x36 = add i16 %x35, %v
  %x37 = add i16 %x36, %v
  %x38 = add i16 %x37, %v
  %x39 = add i16 %x38, %v
  %x40 = add i16 %x39, %v
  %x41 = add i16 %x40, %v
  %x42 = add i16 %x41, %v
  %x43 = add i16 %x42, %v
  %x44 = add i16 %x43, %v
  %x45 = add i16 %x44, %v
  %x46 = add i16 %x45, %v
  %x47 = add i16 %x46, %v
  %x48 = add i16 %x47, %v
  %x49 = add i16 %x48, %v
  %x50 = add i16 %x49, %v
  %x51 = add i16 %x50, %v
  %x52 = add i16 %x51, %v
  %x53 = add i16 %x52, %v
  %x54 = add i16 %x53, %v
  %x55 = add i16 %x54, %v
  %x56 = add i16 %x55, %v
  %x57 = add i16 %x56, %v
  %x58 = add i16 %x57, %v
  %x59 = add i16 %x58, %v
  %x60 = add i16 %x59, %v
  %x61 = add i16 %x60, %v
  %x62 = add i16 %x61, %v
  %x63 = add i16 %x62, %v
  %x64 = add i16 %x63, %v
  %x65 = add i16 %x64, %v
  %x66 = add i16 %x65, %v
  %x67 = add i16 %x66, %v
  %x68 = add i16 %x67, %v
  %x69 = add i16 %x68, %v
  %x70 = add i16 %x69, %v
  %x71 = add i16 %x70, %v
  %x72 = add i16 %x71, %v
  %x73 = add i16 %x72, %v
  %x74 = add i16 %x73, %v
  %x75 = add i16 %x74, %v
  %x76 = add i16 %x75, %v
  %x77 = add i16 %x76, %v
  %x78 = add i16 %x77, %v
  %x79 = add i16 %x78, %v
  %x80 = add i16 %x79, %v
  %x81 = add i16 %x80, %v
  %x82 = add i16 %x81, %v
  %x83 = add i16 %x82, %v
  %x84 = add i16 %x83, %v
  %x85 = add i16 %x84, %v
  %x86 = add i16 %x85, %v
  %x87 = add i16 %x86, %v
  %x88 = add i16 %x87, %v
  %x89 = add i16 %x88, %v
  %x90 = add i16 %x89, %v
  %x91 = add i16 %x90, %v
  %x92 = add i16 %x91, %v
  %x93 = add i16 %x92, %v
  %x94 = add i16 %x93, %v
  %x95 = add i16 %x94, %v
  %x96 = add i16 %x95, %v
  %x97 = add i16 %x96, %v
  %x98 = add i16 %x97, %v
  %x99 = add i16 %x98, %v
  %x100 = add i16 %x99, %v
  %x101 = add i16 %x100, %v
  %x102 = add i16 %x101, %v
  %x103 = add i16 %x102, %v
  %x104 = add i16 %x103, %v
  %x105 = add i16 %x104, %v
  %x106 = add i16 %x105, %v
  %x107 = add i16 %x106, %v
  %x108 = add i16 %x107, %v
  %x109 = add i16 %x108, %v
  %x110 = add i16 %x109, %v
  %x111 = add i16 %x110, %v
  %x112 = add i16 %x111, %v
  %x113 = add i16 %x112, %v
  %x114 = add i16 %x113, %v
  %x115 = add i16 %x114, %v
  %x116 = add i16 %x115, %v
  %x117 = add i16 %x116, %v
  %x118 = add i16 %x117, %v
  %x119 = add i16 %x118, %v
  %x120 = add i16 %x119, %v
  %x121 = add i16 %x120, %v
  %x122 = add i16 %x121, %v
  %x123 = add i16 %x122, %v
  %x124 = add i16 %x123, %v
  %r = call i16 @callee(i16 %x124, i16 3)
  %anext = add i16 %r, 1
  %inext = add i16 %i, 1
  %c = icmp slt i16 %inext, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %anext
}

; Байты: jsr PC,callee = 00 47 6d 00 (rel 67); jsr PC,@R1 = 00 47 11 (режим 1);
; Байты (round-trip): jsr PC,f = f7 09 00 00 (режим 67, релокация
; R_PDP11_PC16); jsr PC,@R1 = c9 09 (режим 1); jsr PC,@#1750 = df 09 e8 03
; (режим 37, доп. слово 1000 = 3e8 = 1750₈); адрес глобального указателя —
; «mov @#fptr,R1» с релокацией R_PDP11_16. Дальний задний переход цикла:
; «bge 1242₈ <farloop+0x162>» на ближний выход, «jmp 546₈ <farloop+0x26>» —
; на заголовок (JMP_cg, доп. слово c4 fe = −316 слов от PC+2).
; OBJ: <callee>:
; OBJ: 81 1d 04 00   mov 4(SP), R1
; OBJ: <direct>:
; OBJ: 66 10         mov R1, -(SP)
; OBJ: e6 0b         tst -(SP)
; OBJ: f7 09 00 00   jsr PC, 36
; OBJ-NEXT: R_PDP11_PC16 callee
; OBJ: d6 0b         tst (SP)+
; OBJ: <external>:
; OBJ: f7 09 00 00   jsr PC, 70
; OBJ-NEXT: R_PDP11_PC16 ext
; OBJ: <indirect>:
; OBJ: c9 09         jsr PC, @R1
; OBJ: <viaGlobal>:
; OBJ: c1 17 00 00   mov @#0, R1
; OBJ-NEXT: R_PDP11_16 fptr
; OBJ: <byConst>:
; OBJ: df 09 e8 03   jsr PC, @#1750
; OBJ: <liveacross>:
; OBJ: jsr PC, 450
; OBJ-NEXT: R_PDP11_PC16 callee32
; OBJ: jsr PC, 466
; OBJ-NEXT: R_PDP11_PC16 callee16
; OBJ: <farloop>:
; OBJ: 02 04         bge 1242 <farloop+0x162>
; OBJ: 77 00 c4 fe   jmp 546 <farloop+0x26>
