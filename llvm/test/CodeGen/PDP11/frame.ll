; ЭТАП E2.6 (PDP11-STATE.md §4): КАДР СТЕКА (§7.3) — полный пролог/эпилог:
;   ... входные стековые аргументы ...        <- 2(SP при входе)
;   адрес возврата                             <- CFA (0(SP при входе))
;   [R5 старый, если FP]                       <- FP (R5)
;   callee-saved: «mov Rn,-(SP)» … «mov (SP)+,Rn» (PUSH/POP-форма)
;   локалы/spill: «sub #n,SP» (n = 2 — «tst -(SP)») … «add #n,SP»
;   область исходящих аргументов (reserved call frame)
; FP (R5) — только при frame-pointer=all / frameaddress / VLA (§0 п.15);
; кадр адресуется X(SP), с FP — X(R5). CFI: начальное правило
; «.cfi_def_cfa SP,2» уходит в CIE (PDP11MCAsmInfo::InitialFrameState),
; пролог/эпилог ведут .cfi_def_cfa_offset / .cfi_offset / .cfi_restore.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc (включая
; .cfi_*-директивы — регистры именами, смещения восьмерично) собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым
; объектом.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; Секции .eh_frame двух объектов совпадают (CFI идентичны после повторной
; сборки): сравнение дампов секции по одному имени файла.
; RUN: llvm-readobj -x .eh_frame %t.o > %t.eh
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-readobj -x .eh_frame %t.o | diff --strip-trailing-cr - %t.eh

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0
@h = global i16 0
declare i16 @callee(i16, i16)

; Пустой кадр: ни пролога, ни CFI-смещений (CFA = SP+2 — правило CIE).
; CHECK-LABEL: leaf:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: add #1, R0
; CHECK-NEXT: rts PC
define i16 @leaf(i16 %a) {
  %r = add i16 %a, 1
  ret i16 %r
}

; Четыре callee-saved + локал в 2 байта: PUSH-форма сохранения, для n = 2
; выделение кадра — «tst -(SP)» (короче «sub #2,SP»). Доступ к локалу —
; 0(SP) (слоты callee-saved лежат ВЫШЕ локалов), входные аргументы — от
; нового SP: 20(SP) = 4×2 (CSR) + 2 (локал) + 2 (адрес возврата) + 2.
; CFI: каждое сохранение уводит CFA на слово, .cfi_offset — смещение
; регистра от CFA (R1 — сразу под адресом возврата: −2).
; CHECK-LABEL: csr3:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov R3, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: mov R4, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 12
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 14
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: .cfi_offset R3, -6
; CHECK-NEXT: .cfi_offset R4, -10
; CHECK-NEXT: mov R0, R1
; CHECK-NEXT: mov 20(SP), R3
; CHECK:      mov R1, 0(SP)
; CHECK:      tst (SP)+
; CHECK-NEXT: .cfi_def_cfa_offset 12
; CHECK-NEXT: mov (SP)+, R4
; CHECK-NEXT: .cfi_def_cfa_offset 10
; CHECK-NEXT: mov (SP)+, R3
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: .cfi_restore R3
; CHECK-NEXT: .cfi_restore R4
; CHECK-NEXT: rts PC
define i16 @csr3(i16 %a, i16 %b, i16 %c, i16 %d) {
  %p = alloca i16
  store i16 %a, ptr %p
  %x = load i16, ptr @g
  %y = load i16, ptr @h
  %s1 = add i16 %b, %c
  %s2 = add i16 %s1, %d
  %s3 = add i16 %s2, %x
  %s4 = add i16 %s3, %y
  %v = load i16, ptr %p
  %s5 = add i16 %s4, %v
  ret i16 %s5
}

; Локалы на 6 байт: «sub #6,SP» / «add #6,SP» (доп. слово у источника).
; CHECK-LABEL: locals:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: sub #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 14
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK-NEXT: mov #1, 4(SP)
; CHECK-NEXT: mov #2, 2(SP)
; CHECK-NEXT: mov #3, 0(SP)
; CHECK:      add #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: rts PC
define i16 @locals() {
  %p = alloca i16
  %q = alloca i16
  %r = alloca i16
  store i16 1, ptr %p
  store i16 2, ptr %q
  store i16 3, ptr %r
  %x = load i16, ptr %p
  %y = load i16, ptr %q
  %z = load i16, ptr %r
  %s1 = add i16 %x, %y
  %s2 = add i16 %s1, %z
  ret i16 %s2
}

; Два возврата: эпилог (с CFI) вставляется в каждый возвращающий блок.
; CHECK-LABEL: two_returns:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov R2, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: sub #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 14
; CHECK-NEXT: .cfi_offset R1, -2
; CHECK-NEXT: .cfi_offset R2, -4
; CHECK:      bne .LBB
; CHECK:      add R1, R0
; CHECK-NEXT: add #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: rts PC
; CHECK:      jsr PC, callee
; CHECK-NEXT: add #6, SP
; CHECK-NEXT: .cfi_def_cfa_offset 6
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_restore R2
; CHECK-NEXT: rts PC
define i16 @two_returns(i16 %a, i16 %b) {
  %x = load i16, ptr @g
  %c = icmp eq i16 %a, %b
  br i1 %c, label %r0, label %r1
r0:
  %s = add i16 %x, %a
  ret i16 %s
r1:
  %r = call i16 @callee(i16 %x, i16 1)
  ret i16 %r
}

; Кадр с FP (frame-pointer=all): «mov R5,-(SP); mov SP,R5», CFA = R5+2
; (.cfi_def_cfa_register R5), локалы и область исходящих — X(R5)/от SP,
; эпилог: «add #n,SP» (если локалы), «mov (SP)+,Rn» для CSR,
; «mov (SP)+,R5» последним (слот FP — верхний в кадре).
; CHECK-LABEL: fpframe:
; CHECK-NEXT: .cfi_startproc
; CHECK-NEXT: ; %bb.0:
; CHECK-NEXT: mov R5, -(SP)
; CHECK-NEXT: .cfi_def_cfa_offset 4
; CHECK-NEXT: .cfi_offset R5, -2
; CHECK-NEXT: mov SP, R5
; CHECK-NEXT: .cfi_def_cfa_register R5
; CHECK-NEXT: mov R1, -(SP)
; CHECK-NEXT: sub #4, SP
; CHECK-NEXT: .cfi_offset R1, -4
; CHECK-NEXT: mov R0, -4(R5)
; CHECK-NEXT: mov -4(R5), R0
; CHECK-NEXT: mov @#g, R1
; CHECK-NEXT: add R1, R0
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #2, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK-NEXT: add #4, SP
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa SP, 4
; CHECK-NEXT: mov (SP)+, R5
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
define i16 @fpframe(i16 %a) "frame-pointer"="all" {
  %t = alloca i16
  store i16 %a, ptr %t
  %u = load i16, ptr %t
  %v = load i16, ptr @g
  %s1 = add i16 %u, %v
  %r = call i16 @callee(i16 %s1, i16 2)
  ret i16 %r
}

; llvm.frameaddress / llvm.returnaddress (§7.4, depth 0): берётся адрес
; кадра → функция получает FP; адрес возврата — слово над слотом R5 (2(R5)).
; CHECK-LABEL: frameaddr:
; CHECK:      mov R5, -(SP)
; CHECK:      .cfi_def_cfa_register R5
; CHECK:      mov R5, R0
; CHECK-NEXT: mov 2(R5), R1
; CHECK-NEXT: add R1, R0
; CHECK:      mov (SP)+, R5
; CHECK-NEXT: .cfi_restore R1
; CHECK-NEXT: .cfi_def_cfa_offset 2
; CHECK-NEXT: rts PC
define ptr @frameaddr() {
  %f = call ptr @llvm.frameaddress.p0(i32 0)
  %r = call ptr @llvm.returnaddress.p0(i32 0)
  %d = ptrtoint ptr %f to i16
  %e = ptrtoint ptr %r to i16
  %s = add i16 %d, %e
  %p = inttoptr i16 %s to ptr
  ret ptr %p
}
declare ptr @llvm.frameaddress.p0(i32)
declare ptr @llvm.returnaddress.p0(i32)

; VLA (динамическая alloca, §7.3): кадр с FP, «SP -= size» (результат —
; новый SP, адрес блока), область исходящих вызова НЕ резервверована —
; ADJCALLSTACKDOWN/UP раскрываются в «tst -(SP)»/«tst (SP)+» (n = 2);
; эпилог восстанавливает SP от FP: «mov R5,SP; sub #4,SP» (2 × CSR по слову),
; затем POP CSR и R5. Размер здесь — i8-массив с чётным числом байтов
; (умножение n×2 для i16-элементов — это SHL, этап E3).
; CHECK-LABEL: vla:
; CHECK:      mov R5, -(SP)
; CHECK:      .cfi_def_cfa_register R5
; CHECK:      mov R1, -6(R5)
; CHECK-NEXT: mov R1, SP
; CHECK-NEXT: mov #7, @R1
; CHECK-NEXT: tst -(SP)
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: mov #3, @R1
; CHECK-NEXT: jsr PC, callee
; CHECK-NEXT: tst (SP)+
; CHECK:      mov R5, SP
; CHECK-NEXT: sub #4, SP
; CHECK-NEXT: mov (SP)+, R2
; CHECK-NEXT: mov (SP)+, R1
; CHECK-NEXT: .cfi_def_cfa SP, 4
; CHECK-NEXT: mov (SP)+, R5
define i16 @vla(i16 %n) {
  %m = add i16 %n, %n
  %p = alloca i8, i16 %m, align 2
  store i16 7, ptr %p, align 2
  %r = call i16 @callee(i16 %n, i16 3)
  %v = load i16, ptr %p, align 2
  %s = add i16 %v, %r
  ret i16 %s
}

; llvm.stacksave / llvm.stackrestore: копия SP и «mov Rn,SP» (SP — приёмник
; только через неявный def, MOV_rsp). Статическая alloca после restore
; адресуется от FP.
; CHECK-LABEL: ssave:
; CHECK:      mov SP, R0
; CHECK-NEXT: mov SP, R1
; CHECK-NEXT: sub R2, R1
; CHECK-NEXT: mov R1, SP
; CHECK-NEXT: mov #5, @R1
; CHECK-NEXT: mov R0, SP
; CHECK-NEXT: mov #6, -6(R5)
define i16 @ssave(i16 %n) {
  %m = add i16 %n, %n
  %sp = call ptr @llvm.stacksave.p0()
  %p = alloca i8, i16 %m, align 2
  store i16 5, ptr %p, align 2
  call void @llvm.stackrestore.p0(ptr %sp)
  %q = alloca i16
  store i16 6, ptr %q
  %v = load i16, ptr %q
  ret i16 %v
}
declare ptr @llvm.stacksave.p0()
declare void @llvm.stackrestore.p0(ptr)

; Байты (round-trip): PUSH/POP = 66 10 / 81 15 (MOV с режимами 40/20 через
; SP); tst -(SP) = e6 0b; tst (SP)+ = d6 0b; sub #6,SP = c6 e5 06 00;
; add #6,SP = c6 65 06 00; mov R5,-(SP) = 66 11; mov SP,R5 = 85 11;
; mov (SP)+,R5 = 85 15; mov #6,-6(R5) = f6 71 fa 00 06 00 (−6 = fffa).
; OBJ: <leaf>:
; OBJ: 87 00         rts PC
; OBJ: <csr3>:
; OBJ: 66 10         mov R1, -(SP)
; OBJ: e6 0b         tst -(SP)
; OBJ: 83 1d 10 00   mov 20(SP), R3
; OBJ: d6 0b         tst (SP)+
; OBJ: 82 15         mov (SP)+, R2
; OBJ: <locals>:
; OBJ: c6 e5 06 00   sub #6, SP
; OBJ: c6 65 06 00   add #6, SP
; OBJ: <fpframe>:
; OBJ: 66 11         mov R5, -(SP)
; OBJ: 85 11         mov SP, R5
; OBJ: 85 15         mov (SP)+, R5
; OBJ: <frameaddr>:
; OBJ: 40 11         mov R5, R0
; OBJ: 41 1d 02 00   mov 2(R5), R1
; OBJ: <vla>:
; OBJ: 81 11         mov SP, R1
; OBJ: e6 0b         tst -(SP)
; OBJ: d6 0b         tst (SP)+
; OBJ: 46 11         mov R5, SP
; OBJ: c6 e5 04 00   sub #4, SP
; OBJ: <ssave>:
; OBJ: 06 10         mov R0, SP
; OBJ: f5 15 06 00 fa ff   mov #6, 177772(R5)