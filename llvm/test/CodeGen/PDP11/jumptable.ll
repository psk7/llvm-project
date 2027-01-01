; КОСВЕННЫЕ ПЕРЕХОДЫ: indirectbr И ТАБЛИЦА ПЕРЕХОДОВ (PDP11.md §7.4/§12;
; шаг E3.13). До E3.13 — честное «Cannot select: br_jt / brind»
; (unsupported.ll). Теперь:
;   * switch с плотным кластером (умолчания LLVM: >= 4 случаев, плотность
;     10 %) — таблица адресов блоков (.rodata, слова, печатает AsmPrinter
;     общего кода; метка .LJTI<номер функции>_<индекс>) и переход по ней:
;       cmp #(N-1), Rx ; bcs default      ; проверка диапазона (CMP считает
;                                         ; src-dst: C = заём = x > N-1);
;                                         ; нет, если default недостижим
;       asl Rx            ; индекс x2: таблица адресуется СЛОВАМИ, режим 7
;                         ; считает X + R в байтах (форма ASL_r двухадресная:
;                         ; копия ставится, только если x жив после перехода)
;       jmp @.LJTI<n>_<i>(Rx)
;     база кластера b != 0 — перед этим «sub #b»; i8/i32/i64 — индекс
;     младшее слово, проверка диапазона i32/i64 — широкая цепочка (E3.4);
;   * indirectbr — адрес блока blockaddress → «mov #.LtmpN,R» (§7.4),
;     переход «jmp @Rn» (режим 1); на -O1+ константный blockaddress
;     сворачивается в прямой br (ibr_const);
;   * FIX найденного на E3.13 дефекта ромбов (E2.5/E3.5): хвост блока,
;     уехавший в блок слияния ромба, мог рассчитывать на неявный fall-through
;     в следующий блок (голова таблицы: DAG-строитель не ставит BR в блок
;     таблицы; visitUncondBr на -O1+), а за блоком слияния стоит «другое
;     плечо» ромба — на -O0 у таблицы i32/i64 это был неверный код, на -O1+
;     ошибка MachineVerifier после ISel. Теперь fall-through хвоста —
;     явная ветвь BR_cg (makeFallthroughExplicit): sel_fall16/sel_fall32.
;
; Что закреплено (CHECK -O0 / OPT -O2, оба пайплайна): тело каждой функции;
; jt3_chain — граница порога (3 случая — цепочка cmp/beq); OBJ — объект -O0
; (цели переходов, «jmp @0(Rn)» + релокация R_PDP11_16 .rodata);
; RELOC — таблица как релокации (llvm-readobj: .rela.rodata -> .text+адрес);
; MIR после ISel (-O2): BR_JT раскрыт в ASL_r + JMP_JT %jump-table.N,
; верификатор чист; MIR0 (-O0, jt_i32): явная BR_cg после BRCC в блоке
; слияния ромба (фикс); EXP (-stop-after=pdp11-expand-brcc): проверка
; диапазона раскрыта в CMP_ir + Bcs_cg, JMP_JT жив до эмиттера; EIS — форма
; не зависит от CPU (контроль). Двойная проверка синтаксиса: asm llc
; собирается нашим ассемблером, дизассемблер совпадает с прямым объектом.

; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=OPT
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=EIS
; RUN: llc -mtriple=pdp11-unknown-none-elf -mattr=+eis -O2 -verify-machineinstrs -enable-new-pm -o - %s | FileCheck %s --check-prefix=EIS
; Объект -O0: цели переходов, «jmp @0(Rn)» + релокация R_PDP11_16 .rodata;
; таблицы как релокации (.rela.rodata -> .text+адрес блока).
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=obj -o %t.o %s
; RUN: llvm-objdump -d -r %t.o > %t.dis
; RUN: llvm-objdump -d -r %t.o | FileCheck %s --check-prefix=OBJ
; RUN: llvm-readobj -r %t.o | FileCheck %s --check-prefix=RELOC
; Двойная проверка синтаксиса (критерий E2.6): asm-вывод llc собран нашим
; ассемблером; дизассемблер (байты, цели, релокации) совпадает с прямым
; объектом, релокации таблиц -- тоже.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -filetype=asm -o %t.s %s
; RUN: llvm-mc -triple=pdp11-unknown-none-elf -filetype=obj -o %t.o %t.s
; RUN: llvm-objdump -d -r %t.o | diff --strip-trailing-cr - %t.dis
; RUN: llvm-readobj -r %t.o | FileCheck %s --check-prefix=RELOC
; MIR после ISel (-O2): BR_JT раскрыт в ASL_r + JMP_JT %jump-table.N, блок
; таблицы с преемниками-случаями; MIR0 (-O0, jt_i32): явная BR_cg после BRCC
; в блоке слияния ромба -- фикс дефекта, найденного на E3.13; EXP (после
; pdp11-expand-brcc): проверка диапазона CMP_ir + Bcs_cg, JMP_JT жив.
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O2 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR0
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=finalize-isel -o - %s | FileCheck %s --check-prefix=MIR0
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP
; RUN: llc -mtriple=pdp11-unknown-none-elf -O0 -verify-machineinstrs -enable-new-pm -stop-after=pdp11-expand-brcc -o - %s | FileCheck %s --check-prefix=EXP

target datalayout = "e-m:e-p:16:16-i1:8-i8:8-i16:16-i32:16-i64:16-f32:16-f64:16-a:8-n16-S16"

@g = global i16 0
@t = global ptr null

; RELOC: Section ({{[0-9]+}}) .rela.rodata {
; RELOC-NEXT:   0x0 R_PDP11_16 .text 0x5E
; RELOC-NEXT:   0x2 R_PDP11_16 .text 0x68
; RELOC-NEXT:   0x4 R_PDP11_16 .text 0x72
; RELOC-NEXT:   0x6 R_PDP11_16 .text 0x7C
; RELOC-NEXT:   0x8 R_PDP11_16 .text 0xAA
; RELOC-NEXT:   0xA R_PDP11_16 .text 0xB4
; RELOC-NEXT:   0xC R_PDP11_16 .text 0xBE
; RELOC-NEXT:   0xE R_PDP11_16 .text 0xC8
; RELOC-NEXT:   0x10 R_PDP11_16 .text 0xD2
; RELOC-NEXT:   0x12 R_PDP11_16 .text 0xDC
; RELOC-NEXT:   0x14 R_PDP11_16 .text 0xE6
; RELOC-NEXT:   0x16 R_PDP11_16 .text 0xF0
; RELOC-NEXT:   0x18 R_PDP11_16 .text 0x11E
; RELOC-NEXT:   0x1A R_PDP11_16 .text 0x126
; RELOC-NEXT:   0x1C R_PDP11_16 .text 0x12E
; RELOC-NEXT:   0x1E R_PDP11_16 .text 0x136
; RELOC-NEXT:   0x20 R_PDP11_16 .text 0x13E
; RELOC-NEXT:   0x22 R_PDP11_16 .text 0x146
; RELOC-NEXT:   0x24 R_PDP11_16 .text 0x14E
; RELOC-NEXT:   0x26 R_PDP11_16 .text 0x156
; RELOC-NEXT:   0x28 R_PDP11_16 .text 0x180
; RELOC-NEXT:   0x2A R_PDP11_16 .text 0x18A
; RELOC-NEXT:   0x2C R_PDP11_16 .text 0x194
; RELOC-NEXT:   0x2E R_PDP11_16 .text 0x19E
; RELOC-NEXT:   0x30 R_PDP11_16 .text 0x1D0
; RELOC-NEXT:   0x32 R_PDP11_16 .text 0x1A8
; RELOC-NEXT:   0x34 R_PDP11_16 .text 0x1B2
; RELOC-NEXT:   0x36 R_PDP11_16 .text 0x1BC
; RELOC-NEXT:   0x38 R_PDP11_16 .text 0x1C6
; RELOC-NEXT:   0x3A R_PDP11_16 .text 0x1EA
; RELOC-NEXT:   0x3C R_PDP11_16 .text 0x1F2
; RELOC-NEXT:   0x3E R_PDP11_16 .text 0x1FA
; RELOC-NEXT:   0x40 R_PDP11_16 .text 0x202
; RELOC-NEXT:   0x42 R_PDP11_16 .text 0x20A
; RELOC-NEXT:   0x44 R_PDP11_16 .text 0x212
; RELOC-NEXT:   0x46 R_PDP11_16 .text 0x21A
; RELOC-NEXT:   0x48 R_PDP11_16 .text 0x222
; RELOC-NEXT:   0x4A R_PDP11_16 .text 0x24A
; RELOC-NEXT:   0x4C R_PDP11_16 .text 0x25A
; RELOC-NEXT:   0x4E R_PDP11_16 .text 0x26A
; RELOC-NEXT:   0x50 R_PDP11_16 .text 0x27A
; RELOC-NEXT:   0x52 R_PDP11_16 .text 0x28A
; RELOC-NEXT:   0x54 R_PDP11_16 .text 0x29A
; RELOC-NEXT:   0x56 R_PDP11_16 .text 0x2AA
; RELOC-NEXT:   0x58 R_PDP11_16 .text 0x2BA
; RELOC-NEXT:   0x5A R_PDP11_16 .text 0x2F0
; RELOC-NEXT:   0x5C R_PDP11_16 .text 0x2F8
; RELOC-NEXT:   0x5E R_PDP11_16 .text 0x300
; RELOC-NEXT:   0x60 R_PDP11_16 .text 0x308
; RELOC-NEXT:   0x62 R_PDP11_16 .text 0x310
; RELOC-NEXT:   0x64 R_PDP11_16 .text 0x318
; RELOC-NEXT:   0x66 R_PDP11_16 .text 0x320
; RELOC-NEXT:   0x68 R_PDP11_16 .text 0x328
; RELOC-NEXT:   0x6A R_PDP11_16 .text 0x39C
; RELOC-NEXT:   0x6C R_PDP11_16 .text 0x3A6
; RELOC-NEXT:   0x6E R_PDP11_16 .text 0x3B0
; RELOC-NEXT:   0x70 R_PDP11_16 .text 0x3BA
; RELOC-NEXT:   0x72 R_PDP11_16 .text 0x3C4
; RELOC-NEXT:   0x74 R_PDP11_16 .text 0x3CE
; RELOC-NEXT:   0x76 R_PDP11_16 .text 0x3D8
; RELOC-NEXT:   0x78 R_PDP11_16 .text 0x3E2
; RELOC-NEXT:   0x7A R_PDP11_16 .text 0x48A
; RELOC-NEXT:   0x7C R_PDP11_16 .text 0x494
; RELOC-NEXT:   0x7E R_PDP11_16 .text 0x49E
; RELOC-NEXT:   0x80 R_PDP11_16 .text 0x4A8
; RELOC-NEXT:   0x82 R_PDP11_16 .text 0x4B2
; RELOC-NEXT:   0x84 R_PDP11_16 .text 0x4BC
; RELOC-NEXT:   0x86 R_PDP11_16 .text 0x4C6
; RELOC-NEXT:   0x88 R_PDP11_16 .text 0x4D0
; RELOC-NEXT:   0x8A R_PDP11_16 .text 0x508
; RELOC-NEXT:   0x8C R_PDP11_16 .text 0x516
; RELOC-NEXT:   0x8E R_PDP11_16 .text 0x524
; RELOC-NEXT:   0x90 R_PDP11_16 .text 0x532
; RELOC-NEXT:   0x92 R_PDP11_16 .text 0x572
; RELOC-NEXT:   0x94 R_PDP11_16 .text 0x580
; RELOC-NEXT:   0x96 R_PDP11_16 .text 0x58E
; RELOC-NEXT:   0x98 R_PDP11_16 .text 0x59C
; RELOC-NEXT:   0x9A R_PDP11_16 .text 0x5DE
; RELOC-NEXT:   0x9C R_PDP11_16 .text 0x5E8
; RELOC-NEXT:   0x9E R_PDP11_16 .text 0x5F2
; RELOC-NEXT:   0xA0 R_PDP11_16 .text 0x5FC
; RELOC-NEXT:   0xA2 R_PDP11_16 .text 0x606
; RELOC-NEXT:   0xA4 R_PDP11_16 .text 0x606
; RELOC-NEXT:   0xA6 R_PDP11_16 .text 0x606
; RELOC-NEXT:   0xA8 R_PDP11_16 .text 0x606
; RELOC-NEXT:   0xAA R_PDP11_16 .text 0x634
; RELOC-NEXT:   0xAC R_PDP11_16 .text 0x63E
; RELOC-NEXT:   0xAE R_PDP11_16 .text 0x648
; RELOC-NEXT:   0xB0 R_PDP11_16 .text 0x652
; RELOC-NEXT:   0xB2 R_PDP11_16 .text 0x65C
; RELOC-NEXT:   0xB4 R_PDP11_16 .text 0x666
; RELOC-NEXT:   0xB6 R_PDP11_16 .text 0x670
; RELOC-NEXT:   0xB8 R_PDP11_16 .text 0x67A
; RELOC-NEXT:   0xBA R_PDP11_16 .text 0x69E
; RELOC-NEXT:   0xBC R_PDP11_16 .text 0x6A8
; RELOC-NEXT:   0xBE R_PDP11_16 .text 0x6B2
; RELOC-NEXT:   0xC0 R_PDP11_16 .text 0x6BC
; RELOC-NEXT:   0xC2 R_PDP11_16 .text 0x6C6
; RELOC-NEXT:   0xC4 R_PDP11_16 .text 0x6D0
; RELOC-NEXT:   0xC6 R_PDP11_16 .text 0x6DA
; RELOC-NEXT:   0xC8 R_PDP11_16 .text 0x6E4
; RELOC-NEXT:   0xCA R_PDP11_16 .text 0x748
; RELOC-NEXT:   0xCC R_PDP11_16 .text 0x762
; RELOC-NEXT:   0xCE R_PDP11_16 .text 0x77C
; RELOC-NEXT:   0xD0 R_PDP11_16 .text 0x796
; RELOC-NEXT:   0xD2 R_PDP11_16 .text 0x7B0
; RELOC-NEXT:   0xD4 R_PDP11_16 .text 0x7CA
; RELOC-NEXT:   0xD6 R_PDP11_16 .text 0x7E4
; RELOC-NEXT:   0xD8 R_PDP11_16 .text 0x7FE
; RELOC-NEXT:   0xDA R_PDP11_16 .text 0x89E
; RELOC-NEXT:   0xDC R_PDP11_16 .text 0x8B2
; RELOC-NEXT:   0xDE R_PDP11_16 .text 0x8C6
; RELOC-NEXT:   0xE0 R_PDP11_16 .text 0x8DA
; RELOC-NEXT:   0xE2 R_PDP11_16 .text 0x8F0
; RELOC-NEXT:   0xE4 R_PDP11_16 .text 0x904
; RELOC-NEXT:   0xE6 R_PDP11_16 .text 0x91E
; RELOC-NEXT:   0xE8 R_PDP11_16 .text 0x930
; RELOC-NEXT:   0xEA R_PDP11_16 .text 0x978
; RELOC-NEXT:   0xEC R_PDP11_16 .text 0x984
; RELOC-NEXT:   0xEE R_PDP11_16 .text 0x990
; RELOC-NEXT:   0xF0 R_PDP11_16 .text 0x99C
; RELOC-NEXT:   0xF2 R_PDP11_16 .text 0x9A8
; RELOC-NEXT:   0xF4 R_PDP11_16 .text 0x9B4
; RELOC-NEXT:   0xF6 R_PDP11_16 .text 0x9C0
; RELOC-NEXT:   0xF8 R_PDP11_16 .text 0x9CC
; RELOC-NEXT:   0xFA R_PDP11_16 .text 0xB26
; RELOC-NEXT:   0xFC R_PDP11_16 .text 0xB30
; RELOC-NEXT:   0xFE R_PDP11_16 .text 0xB3A
; RELOC-NEXT:   0x100 R_PDP11_16 .text 0xB44
; RELOC-NEXT:   0x102 R_PDP11_16 .text 0xB4E
; RELOC-NEXT:   0x104 R_PDP11_16 .text 0xB58
; RELOC-NEXT:   0x106 R_PDP11_16 .text 0xB62
; RELOC-NEXT:   0x108 R_PDP11_16 .text 0xB6C
; RELOC-NEXT: }

; CHECK-LABEL: jt3_chain:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    beq .LBB0_3
; CHECK-NEXT:    br .LBB0_1
; CHECK-NEXT: .LBB0_1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    beq .LBB0_4
; CHECK-NEXT:    br .LBB0_2
; CHECK-NEXT: .LBB0_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #2, R0
; CHECK-NEXT:    beq .LBB0_5
; CHECK-NEXT:    br .LBB0_6
; CHECK-NEXT: .LBB0_3:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB0_4:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB0_5:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB0_6:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt3_chain:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #2, R0
; OPT-NEXT:    beq .LBB0_5
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    beq .LBB0_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    tst R0
; OPT-NEXT:    bne .LBB0_6
; OPT-NEXT:       ; %bb.3:                                ; %c0
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB0_4:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB0_5:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB0_6:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt3_chain:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #2, R0
; EIS-NEXT:    beq .LBB0_5
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    cmp #1, R0
; EIS-NEXT:    beq .LBB0_4
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    tst R0
; EIS-NEXT:    bne .LBB0_6
; EIS-NEXT:       ; %bb.3:                                ; %c0
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB0_4:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB0_5:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB0_6:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt3_chain>:
; OBJ: e6 0b        tst -(SP)
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 03        beq {{[0-7]+}} <jt3_chain+0x24>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt3_chain+0xc>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 0b 03        beq {{[0-7]+}} <jt3_chain+0x2c>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt3_chain+0x18>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 25 02 00  cmp #2, R0
; OBJ-NEXT: 09 03        beq {{[0-7]+}} <jt3_chain+0x34>
; OBJ-NEXT: 0c 01        br {{[0-7]+}} <jt3_chain+0x3c>
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
define i16 @jt3_chain(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
def:
  ret i16 0
}


; CHECK-LABEL: jt4:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    bcs .LBB1_6
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI1_0(R0)
; CHECK-NEXT: .LBB1_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB1_6:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt4:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #3, R0
; OPT-NEXT:    bcs .LBB1_6
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI1_0(R0)
; OPT-NEXT: .LBB1_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB1_3:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB1_4:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB1_5:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB1_6:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt4:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #3, R0
; EIS-NEXT:    bcs .LBB1_6
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI1_0(R0)
; EIS-NEXT: .LBB1_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB1_3:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB1_4:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB1_5:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB1_6:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt4>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 03 00  cmp #3, R0
; OBJ-NEXT: 19 87        bcs {{[0-7]+}} <jt4+0x42>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt4
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY [[V0]]
; MIR-NEXT:  BRCC_ir 372, 3, [[V0]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0

; EXP-LABEL: name: jt4
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP-NEXT:  liveins: $r0, $r1
; EXP:      frame-setup PUSH_r killed $r1, implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-setup CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  frame-setup SUBSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-setup CFI_INSTRUCTION def_cfa_offset 6
; EXP-NEXT:  CFI_INSTRUCTION offset $r1, -2
; EXP-NEXT:  $r1 = MOV_rr $r0, implicit-def $psw
; EXP-NEXT:  MOV_mr 6, $r6, 0, killed $r1, implicit-def $psw :: (store (s16) into %stack.0)
; EXP-NEXT:  CMP_ir 3, killed $r0, implicit-def $psw
; EXP-NEXT:  BCS_cg %bb.{{[0-9]+}}, implicit $psw
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 0, implicit-def $psw :: (load (s16) from %stack.0)
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  JMP_JT killed $r0, %jump-table.{{[0-9]+}}
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 1, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  $r1 = frame-destroy POP_r implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  CFI_INSTRUCTION restore $r1
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 2, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  $r1 = frame-destroy POP_r implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  CFI_INSTRUCTION restore $r1
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 3, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  $r1 = frame-destroy POP_r implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  CFI_INSTRUCTION restore $r1
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 4, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  $r1 = frame-destroy POP_r implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  CFI_INSTRUCTION restore $r1
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_2 implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 4
; EXP-NEXT:  $r1 = frame-destroy POP_r implicit-def $psw, implicit-def $r6, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  CFI_INSTRUCTION restore $r1
; EXP-NEXT:  RET implicit killed $r0
define i16 @jt4(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
def:
  ret i16 0
}


; CHECK-LABEL: jt8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB2_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI2_0(R0)
; CHECK-NEXT: .LBB2_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB2_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt8:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB2_10
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI2_0(R0)
; OPT-NEXT: .LBB2_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_3:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_4:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_5:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_7:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_8:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_9:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB2_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt8:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB2_10
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI2_0(R0)
; EIS-NEXT: .LBB2_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_3:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_4:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_5:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_7:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_8:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_9:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB2_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt8>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 2d 87        bcs {{[0-7]+}} <jt8+0x6a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x8
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt8(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: jt_base10:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    add #-12, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB3_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI3_0(R0)
; CHECK-NEXT: .LBB3_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB3_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_base10:
; OPT:       ; %bb.0:
; OPT-NEXT:    add #-12, R0
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB3_10
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI3_0(R0)
; OPT-NEXT: .LBB3_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_3:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_4:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_5:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_7:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_8:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_9:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB3_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_base10:
; EIS:       ; %bb.0:
; EIS-NEXT:    add #-12, R0
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB3_10
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI3_0(R0)
; EIS-NEXT: .LBB3_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_3:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_4:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_5:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_7:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_8:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_9:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB3_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_base10>:
; OBJ: e6 0b        tst -(SP)
; OBJ-NEXT: c0 65 f6 ff  add #177766, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 25 87        bcs {{[0-7]+}} <jt_base10+0x5a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x18
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_base10
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], -10, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 372, 7, [[V1]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_base10(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 10, label %c0
    i16 11, label %c1
    i16 12, label %c2
    i16 13, label %c3
    i16 14, label %c4
    i16 15, label %c5
    i16 16, label %c6
    i16 17, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: jt_hole:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #10, R0
; CHECK-NEXT:    bcs .LBB4_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI4_0(R0)
; CHECK-NEXT: .LBB4_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_6:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_7:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_8:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_9:
; CHECK-NEXT:    mov #11, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB4_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_hole:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #10, R0
; OPT-NEXT:    bcs .LBB4_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI4_0(R0)
; OPT-NEXT: .LBB4_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_3:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_4:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_5:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_7:
; OPT-NEXT:    mov #11, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_8:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_9:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB4_10:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_hole:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #10, R0
; EIS-NEXT:    bcs .LBB4_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI4_0(R0)
; EIS-NEXT: .LBB4_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_3:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_4:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_5:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_7:
; EIS-NEXT:    mov #11, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_8:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_9:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB4_10:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_hole>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 08 00  cmp #10, R0
; OBJ-NEXT: 2d 87        bcs {{[0-7]+}} <jt_hole+0x6a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x28
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 09 00  mov #11, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_hole
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY [[V0]]
; MIR-NEXT:  BRCC_ir 372, 8, [[V0]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 9, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_hole(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
    i16 8, label %c8
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
c8:
  ret i16 9
def:
  ret i16 0
}


; CHECK-LABEL: jt_unreach:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI5_0(R0)
; CHECK-NEXT: .LBB5_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB5_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT:       ; %bb.10:                               ; %def

; OPT-LABEL: jt_unreach:
; OPT:       ; %bb.0:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI5_0(R0)
; OPT-NEXT: .LBB5_1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_2:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_3:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_4:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_5:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_6:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_7:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB5_8:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_unreach:
; EIS:       ; %bb.0:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI5_0(R0)
; EIS-NEXT: .LBB5_1:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_2:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_3:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_4:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_5:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_6:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_7:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB5_8:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_unreach>:
; OBJ: e6 0b        tst -(SP)
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x3a
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_unreach
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY [[V0]]
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
define i16 @jt_unreach(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  unreachable
}


; CHECK-LABEL: jt_live:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB6_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI6_0(R0)
; CHECK-NEXT: .LBB6_2:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_3:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #2, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #3, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_6:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #5, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_7:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_8:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB6_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_live:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB6_10
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    asl R1
; OPT-NEXT:    jmp @.LJTI6_0(R1)
; OPT-NEXT: .LBB6_2:
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_3:
; OPT-NEXT:    add #5, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_4:
; OPT-NEXT:    add #3, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_5:
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_6:
; OPT-NEXT:    add #10, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_7:
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_8:
; OPT-NEXT:    add #6, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_9:
; OPT-NEXT:    add #7, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB6_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_live:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB6_10
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    asl R1
; EIS-NEXT:    jmp @.LJTI6_0(R1)
; EIS-NEXT: .LBB6_2:
; EIS-NEXT:    add #1, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_3:
; EIS-NEXT:    add #5, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_4:
; EIS-NEXT:    add #3, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_5:
; EIS-NEXT:    add #4, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_6:
; EIS-NEXT:    add #10, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_7:
; EIS-NEXT:    add #2, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_8:
; EIS-NEXT:    add #6, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_9:
; EIS-NEXT:    add #7, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB6_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_live>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 45 87        bcs {{[0-7]+}} <jt_live+0xa0>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x4a
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 02 00  add #2, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 03 00  add #3, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 04 00  add #4, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 05 00  add #5, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 06 00  add #6, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 08 00  add #10, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_live
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = COPY [[V0]]
; MIR-NEXT:  BRCC_ir 372, 7, [[V0]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_ir [[V0]], 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_live(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  %r0 = add i16 %x, 1
  ret i16 %r0
c1:
  %r1 = add i16 %x, 2
  ret i16 %r1
c2:
  %r2 = add i16 %x, 3
  ret i16 %r2
c3:
  %r3 = add i16 %x, 4
  ret i16 %r3
c4:
  %r4 = add i16 %x, 5
  ret i16 %r4
c5:
  %r5 = add i16 %x, 6
  ret i16 %r5
c6:
  %r6 = add i16 %x, 7
  ret i16 %r6
c7:
  %r7 = add i16 %x, 8
  ret i16 %r7
def:
  ret i16 0
}


; CHECK-LABEL: jt_i8:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    bic #177400, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB7_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI7_0(R0)
; CHECK-NEXT: .LBB7_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB7_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_i8:
; OPT:       ; %bb.0:
; OPT-NEXT:    bic #177400, R0
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB7_10
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI7_0(R0)
; OPT-NEXT: .LBB7_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_3:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_4:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_5:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_7:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_8:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_9:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB7_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_i8:
; EIS:       ; %bb.0:
; EIS-NEXT:    bic #177400, R0
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB7_10
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI7_0(R0)
; EIS-NEXT: .LBB7_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_3:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_4:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_5:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_7:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_8:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_9:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB7_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_i8>:
; OBJ: e6 0b        tst -(SP)
; OBJ-NEXT: c0 45 00 ff  bic #177400, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 25 87        bcs {{[0-7]+}} <jt_i8+0x5a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x5a
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_i8
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = BIC_ir [[V0]], 65280, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 372, 7, [[V1]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V2]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V3]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V6]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V7:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V7]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_i8(i8 %x) nounwind {
  switch i8 %x, label %def [
    i8 0, label %c0
    i8 1, label %c1
    i8 2, label %c2
    i8 3, label %c3
    i8 4, label %c4
    i8 5, label %c5
    i8 6, label %c6
    i8 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: jt_i32:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 14(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB8_6
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB8_4
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB8_6
; CHECK-NEXT: .LBB8_4:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB8_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB8_16
; CHECK-NEXT:    br .LBB8_7
; CHECK-NEXT: .LBB8_6:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB8_5
; CHECK-NEXT: .LBB8_7:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI8_0(R0)
; CHECK-NEXT: .LBB8_8:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_9:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_10:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_11:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_12:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_13:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_14:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_15:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB8_16:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_i32:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    blos .LBB8_2
; OPT-NEXT: .LBB8_1:
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    br .LBB8_4
; OPT-NEXT: .LBB8_2:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcs .LBB8_4
; OPT-NEXT:       ; %bb.3:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB8_1
; OPT-NEXT: .LBB8_4:
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB8_14
; OPT-NEXT:       ; %bb.5:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI8_0(R0)
; OPT-NEXT: .LBB8_6:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_7:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_8:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_9:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_10:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_11:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_12:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_13:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    br .LBB8_15
; OPT-NEXT: .LBB8_14:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB8_15:
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_i32:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    mov #1, R2
; EIS-NEXT:    tst R3
; EIS-NEXT:    blos .LBB8_2
; EIS-NEXT: .LBB8_1:
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    br .LBB8_4
; EIS-NEXT: .LBB8_2:
; EIS-NEXT:    tst R3
; EIS-NEXT:    bcs .LBB8_4
; EIS-NEXT:       ; %bb.3:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB8_1
; EIS-NEXT: .LBB8_4:
; EIS-NEXT:    tst R1
; EIS-NEXT:    bne .LBB8_14
; EIS-NEXT:       ; %bb.5:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI8_0(R0)
; EIS-NEXT: .LBB8_6:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_7:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_8:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_9:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_10:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_11:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_12:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_13:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    br .LBB8_15
; EIS-NEXT: .LBB8_14:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT: .LBB8_15:
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_i32>:
; OBJ: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <jt_i32+0x50>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 05 87        bcs {{[0-7]+}} <jt_i32+0x3e>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 09 87        bcs {{[0-7]+}} <jt_i32+0x50>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 33 02        bne {{[0-7]+}} <jt_i32+0xb4>
; OBJ-NEXT: 05 01        br {{[0-7]+}} <jt_i32+0x5a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f6 01        br {{[0-7]+}} <jt_i32+0x46>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x6a
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_i32
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 380, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 372, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_ir 372, 7, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = PHI [[V5:%[0-9]+]], %bb.{{[0-9]+}}, [[V2]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V6:%[0-9]+]]:gr16alloc = COPY [[V1]]
; MIR-NEXT:  BRCC_r 402, killed [[V4]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V5]]:gr16alloc = COPY [[V3]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V7:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V7]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V8]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V9]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  RET implicit $r0

; MIR0-LABEL: name: jt_i32
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR0-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR0-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY [[V1]]
; MIR0-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR0-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      BRCC_r 380, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      BRCC_r 372, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      BRCC_ir 372, 7, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      [[V5:%[0-9]+]]:gr16alloc = PHI [[V6:%[0-9]+]], %bb.{{[0-9]+}}, [[V3]], %bb.{{[0-9]+}}
; MIR0-NEXT:  BRCC_r 402, killed [[V5]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR0-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      [[V6]]:gr16alloc = COPY [[V4]]
; MIR0-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  successors:{{.*}}
; MIR0:      [[V7:%[0-9]+]]:gr16alloc = ASL_r [[V1]], implicit-def $psw
; MIR0-NEXT:  JMP_JT [[V7]], %jump-table.{{[0-9]+}}
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V8:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V8]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V9:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V9]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V10]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V11]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V12]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V13]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V14]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V15]]
; MIR0-NEXT:  RET implicit $r0
; MIR0:      bb.{{[0-9]+}}{{.*}}:
; MIR0-NEXT:  [[V16:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR0-NEXT:  $r0 = COPY [[V16]]
; MIR0-NEXT:  RET implicit $r0

; EXP-LABEL: name: jt_i32
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      frame-setup SUBSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-setup CFI_INSTRUCTION def_cfa_offset 12
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 14, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; EXP-NEXT:  MOV_mr 6, $r6, 2, killed $r0, implicit-def $psw :: (store (s16) into %stack.3)
; EXP-NEXT:  $r0 = MOV_rm 6, $r6, 12, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; EXP-NEXT:  MOV_mr 6, $r6, 4, $r0, implicit-def $psw :: (store (s16) into %stack.2)
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  MOV_mr 6, $r6, 6, killed $r0, implicit-def $psw :: (store (s16) into %stack.1)
; EXP-NEXT:  $r0 = MOV_ir 1, implicit-def dead $psw
; EXP-NEXT:  MOV_mr 6, $r6, 8, killed $r0, implicit-def $psw :: (store (s16) into %stack.0)
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 2, implicit-def $psw :: (load (s16) from %stack.3)
; EXP-NEXT:  TST_r $r0, implicit-def $psw
; EXP-NEXT:  BHI_cg %bb.{{[0-9]+}}, implicit $psw
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 2, implicit-def $psw :: (load (s16) from %stack.3)
; EXP-NEXT:  TST_r $r0, implicit-def $psw
; EXP-NEXT:  BCS_cg %bb.{{[0-9]+}}, implicit $psw
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 4, implicit-def $psw :: (load (s16) from %stack.2)
; EXP-NEXT:  CMP_ir 7, $r0, implicit-def $psw
; EXP-NEXT:  BCS_cg %bb.{{[0-9]+}}, implicit $psw
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 6, implicit-def $psw :: (load (s16) from %stack.1)
; EXP-NEXT:  MOV_mr 6, $r6, 0, killed $r0, implicit-def $psw :: (store (s16) into %stack.4)
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 0, implicit-def $psw :: (load (s16) from %stack.4)
; EXP-NEXT:  TST_r killed $r0, implicit-def $psw
; EXP-NEXT:  BNE_cg %bb.{{[0-9]+}}, implicit $psw
; EXP-NEXT:  BR_cg %bb.{{[0-9]+}}
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 8, implicit-def $psw :: (load (s16) from %stack.0)
; EXP-NEXT:  MOV_mr 6, $r6, 0, killed $r0, implicit-def $psw :: (store (s16) into %stack.4)
; EXP-NEXT:  BR_cg %bb.{{[0-9]+}}
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  successors:{{.*}}
; EXP:      $r0 = MOV_rm 6, $r6, 4, implicit-def $psw :: (load (s16) from %stack.2)
; EXP-NEXT:  $r0 = ASL_r $r0, implicit-def $psw
; EXP-NEXT:  JMP_JT killed $r0, %jump-table.{{[0-9]+}}
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 1, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 2, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 3, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 4, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 5, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 6, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 7, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 8, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
; EXP:      bb.{{[0-9]+}}{{.*}}:
; EXP-NEXT:  $r0 = MOV_ir 0, implicit-def dead $psw
; EXP-NEXT:  frame-destroy ADDSP_i 10, implicit-def $r6, implicit-def $psw, implicit $r6
; EXP-NEXT:  frame-destroy CFI_INSTRUCTION def_cfa_offset 2
; EXP-NEXT:  RET implicit killed $r0
define i16 @jt_i32(i32 %x) nounwind {
  switch i32 %x, label %def [
    i32 0, label %c0
    i32 1, label %c1
    i32 2, label %c2
    i32 3, label %c3
    i32 4, label %c4
    i32 5, label %c5
    i32 6, label %c6
    i32 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: jt_i64:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 20(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB9_10
; CHECK-NEXT:       ; %bb.2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB9_8
; CHECK-NEXT:       ; %bb.3:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB9_10
; CHECK-NEXT:       ; %bb.4:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB9_8
; CHECK-NEXT:       ; %bb.5:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bhi .LBB9_10
; CHECK-NEXT:       ; %bb.6:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bcs .LBB9_8
; CHECK-NEXT:       ; %bb.7:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB9_10
; CHECK-NEXT: .LBB9_8:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB9_9:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB9_20
; CHECK-NEXT:    br .LBB9_11
; CHECK-NEXT: .LBB9_10:
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB9_9
; CHECK-NEXT: .LBB9_11:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI9_0(R0)
; CHECK-NEXT: .LBB9_12:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_13:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_14:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_15:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_16:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_17:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_18:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_19:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB9_20:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_i64:
; OPT:       ; %bb.0:
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R5, -(SP)
; OPT-NEXT:    mov 22(SP), R5
; OPT-NEXT:    mov 20(SP), R4
; OPT-NEXT:    mov 16(SP), R3
; OPT-NEXT:    mov 14(SP), R0
; OPT-NEXT:    mov #0, R1
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    tst R5
; OPT-NEXT:    blos .LBB9_2
; OPT-NEXT: .LBB9_1:
; OPT-NEXT:    mov R2, R1
; OPT-NEXT:    br .LBB9_3
; OPT-NEXT: .LBB9_2:
; OPT-NEXT:    tst R5
; OPT-NEXT:    bcc .LBB9_6
; OPT-NEXT: .LBB9_3:
; OPT-NEXT:    tst R1
; OPT-NEXT:    bne .LBB9_18
; OPT-NEXT:       ; %bb.4:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI9_0(R0)
; OPT-NEXT: .LBB9_5:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_6:
; OPT-NEXT:    tst R4
; OPT-NEXT:    bhi .LBB9_1
; OPT-NEXT:       ; %bb.7:
; OPT-NEXT:    tst R4
; OPT-NEXT:    bcs .LBB9_3
; OPT-NEXT:       ; %bb.8:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bhi .LBB9_1
; OPT-NEXT:       ; %bb.9:
; OPT-NEXT:    tst R3
; OPT-NEXT:    bcs .LBB9_3
; OPT-NEXT:       ; %bb.10:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB9_1
; OPT-NEXT:    br .LBB9_3
; OPT-NEXT: .LBB9_11:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_12:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_13:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_14:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_15:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_16:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_17:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    br .LBB9_19
; OPT-NEXT: .LBB9_18:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB9_19:
; OPT-NEXT:    mov (SP)+, R5
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_i64:
; EIS:       ; %bb.0:
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov 22(SP), R5
; EIS-NEXT:    mov 20(SP), R4
; EIS-NEXT:    mov 16(SP), R3
; EIS-NEXT:    mov 14(SP), R0
; EIS-NEXT:    mov #0, R1
; EIS-NEXT:    mov #1, R2
; EIS-NEXT:    tst R5
; EIS-NEXT:    blos .LBB9_2
; EIS-NEXT: .LBB9_1:
; EIS-NEXT:    mov R2, R1
; EIS-NEXT:    br .LBB9_3
; EIS-NEXT: .LBB9_2:
; EIS-NEXT:    tst R5
; EIS-NEXT:    bcc .LBB9_6
; EIS-NEXT: .LBB9_3:
; EIS-NEXT:    tst R1
; EIS-NEXT:    bne .LBB9_18
; EIS-NEXT:       ; %bb.4:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI9_0(R0)
; EIS-NEXT: .LBB9_5:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_6:
; EIS-NEXT:    tst R4
; EIS-NEXT:    bhi .LBB9_1
; EIS-NEXT:       ; %bb.7:
; EIS-NEXT:    tst R4
; EIS-NEXT:    bcs .LBB9_3
; EIS-NEXT:       ; %bb.8:
; EIS-NEXT:    tst R3
; EIS-NEXT:    bhi .LBB9_1
; EIS-NEXT:       ; %bb.9:
; EIS-NEXT:    tst R3
; EIS-NEXT:    bcs .LBB9_3
; EIS-NEXT:       ; %bb.10:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB9_1
; EIS-NEXT:    br .LBB9_3
; EIS-NEXT: .LBB9_11:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_12:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_13:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_14:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_15:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_16:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_17:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    br .LBB9_19
; EIS-NEXT: .LBB9_18:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT: .LBB9_19:
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_i64>:
; OBJ: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 10 00  mov 20(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 22 82        bhi {{[0-7]+}} <jt_i64+0x80>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 15 87        bcs {{[0-7]+}} <jt_i64+0x6e>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 1a 82        bhi {{[0-7]+}} <jt_i64+0x80>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 0d 87        bcs {{[0-7]+}} <jt_i64+0x6e>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 12 82        bhi {{[0-7]+}} <jt_i64+0x80>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 05 87        bcs {{[0-7]+}} <jt_i64+0x6e>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 09 87        bcs {{[0-7]+}} <jt_i64+0x80>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 33 02        bne {{[0-7]+}} <jt_i64+0xe4>
; OBJ-NEXT: 05 01        br {{[0-7]+}} <jt_i64+0x8a>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f6 01        br {{[0-7]+}} <jt_i64+0x76>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x7a
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_i64
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.1, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.1)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.2, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.2)
; MIR-NEXT:  [[V3:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.3, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.3)
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 380, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 372, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 380, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 372, [[V1]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 380, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_r 372, [[V2]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BRCC_ir 372, 7, [[V3]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = PHI [[V7:%[0-9]+]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V8:%[0-9]+]]:gr16alloc = COPY [[V3]]
; MIR-NEXT:  BRCC_r 402, killed [[V6]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V7]]:gr16alloc = COPY [[V5]]
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V9:%[0-9]+]]:gr16alloc = ASL_r [[V3]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V9]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V10]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V11:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V11]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V12:%[0-9]+]]:gr16alloc = MOV_ir 3, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V12]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V13:%[0-9]+]]:gr16alloc = MOV_ir 4, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V13]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V14:%[0-9]+]]:gr16alloc = MOV_ir 5, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V14]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V15:%[0-9]+]]:gr16alloc = MOV_ir 6, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V15]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V16:%[0-9]+]]:gr16alloc = MOV_ir 7, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V16]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = MOV_ir 8, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V17]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V18:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V18]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_i64(i64 %x) nounwind {
  switch i64 %x, label %def [
    i64 0, label %c0
    i64 1, label %c1
    i64 2, label %c2
    i64 3, label %c3
    i64 4, label %c4
    i64 5, label %c5
    i64 6, label %c6
    i64 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: jt_two:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 20(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    bcs .LBB10_6
; CHECK-NEXT:       ; %bb.1:                                ; %entry
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI10_0(R0)
; CHECK-NEXT: .LBB10_2:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #2, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_4:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #3, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_5:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_6:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #5, R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_7
; CHECK-NEXT: .LBB10_7:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #-4, R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #3, R0
; CHECK-NEXT:    bcs .LBB10_13
; CHECK-NEXT:       ; %bb.8:                                ; %mid
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI10_1(R0)
; CHECK-NEXT: .LBB10_9:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_14
; CHECK-NEXT: .LBB10_10:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #13, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_14
; CHECK-NEXT: .LBB10_11:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_14
; CHECK-NEXT: .LBB10_12:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #15, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_14
; CHECK-NEXT: .LBB10_13:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB10_14
; CHECK-NEXT: .LBB10_14:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_two:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    cmp #3, R0
; OPT-NEXT:    bcs .LBB10_11
; OPT-NEXT:       ; %bb.1:                                ; %entry
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI10_0(R0)
; OPT-NEXT: .LBB10_2:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    add #-4, R1
; OPT-NEXT:    cmp #3, R1
; OPT-NEXT:    bcc .LBB10_6
; OPT-NEXT:    br .LBB10_12
; OPT-NEXT: .LBB10_3:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #3, R0
; OPT-NEXT:    add #-4, R1
; OPT-NEXT:    cmp #3, R1
; OPT-NEXT:    bcc .LBB10_6
; OPT-NEXT:    br .LBB10_12
; OPT-NEXT: .LBB10_4:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    add #-4, R1
; OPT-NEXT:    cmp #3, R1
; OPT-NEXT:    bcc .LBB10_6
; OPT-NEXT:    br .LBB10_12
; OPT-NEXT: .LBB10_5:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    add #-4, R1
; OPT-NEXT:    cmp #3, R1
; OPT-NEXT:    bcs .LBB10_12
; OPT-NEXT: .LBB10_6:
; OPT-NEXT:    asl R1
; OPT-NEXT:    jmp @.LJTI10_1(R1)
; OPT-NEXT: .LBB10_7:
; OPT-NEXT:    add #12, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB10_8:
; OPT-NEXT:    add #14, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB10_9:
; OPT-NEXT:    add #15, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB10_10:
; OPT-NEXT:    add #13, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB10_11:
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    add #5, R0
; OPT-NEXT:    add #-4, R1
; OPT-NEXT:    cmp #3, R1
; OPT-NEXT:    bcc .LBB10_6
; OPT-NEXT: .LBB10_12:
; OPT-NEXT:    add #24, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_two:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    cmp #3, R0
; EIS-NEXT:    bcs .LBB10_11
; EIS-NEXT:       ; %bb.1:                                ; %entry
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI10_0(R0)
; EIS-NEXT: .LBB10_2:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    add #1, R0
; EIS-NEXT:    add #-4, R1
; EIS-NEXT:    cmp #3, R1
; EIS-NEXT:    bcc .LBB10_6
; EIS-NEXT:    br .LBB10_12
; EIS-NEXT: .LBB10_3:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    add #3, R0
; EIS-NEXT:    add #-4, R1
; EIS-NEXT:    cmp #3, R1
; EIS-NEXT:    bcc .LBB10_6
; EIS-NEXT:    br .LBB10_12
; EIS-NEXT: .LBB10_4:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    add #4, R0
; EIS-NEXT:    add #-4, R1
; EIS-NEXT:    cmp #3, R1
; EIS-NEXT:    bcc .LBB10_6
; EIS-NEXT:    br .LBB10_12
; EIS-NEXT: .LBB10_5:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    add #2, R0
; EIS-NEXT:    add #-4, R1
; EIS-NEXT:    cmp #3, R1
; EIS-NEXT:    bcs .LBB10_12
; EIS-NEXT: .LBB10_6:
; EIS-NEXT:    asl R1
; EIS-NEXT:    jmp @.LJTI10_1(R1)
; EIS-NEXT: .LBB10_7:
; EIS-NEXT:    add #12, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB10_8:
; EIS-NEXT:    add #14, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB10_9:
; EIS-NEXT:    add #15, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB10_10:
; EIS-NEXT:    add #13, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB10_11:
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    add #5, R0
; EIS-NEXT:    add #-4, R1
; EIS-NEXT:    cmp #3, R1
; EIS-NEXT:    bcc .LBB10_6
; EIS-NEXT: .LBB10_12:
; EIS-NEXT:    add #24, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_two>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0c 00  sub #14, SP
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 25 03 00  cmp #3, R0
; OBJ-NEXT: 21 87        bcs {{[0-7]+}} <jt_two+0x5c>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x8a
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 1c 01        br {{[0-7]+}} <jt_two+0x6a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 65 02 00  add #2, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 15 01        br {{[0-7]+}} <jt_two+0x6a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 65 03 00  add #3, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 0e 01        br {{[0-7]+}} <jt_two+0x6a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 65 04 00  add #4, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 07 01        br {{[0-7]+}} <jt_two+0x6a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: c0 65 05 00  add #5, R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_two+0x6a>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 65 fc ff  add #177774, R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: c0 25 03 00  cmp #3, R0
; OBJ-NEXT: 21 87        bcs {{[0-7]+}} <jt_two+0xc6>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x92
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 0a 00  add #12, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 1c 01        br {{[0-7]+}} <jt_two+0xd4>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 0b 00  add #13, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 15 01        br {{[0-7]+}} <jt_two+0xd4>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 0c 00  add #14, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 0e 01        br {{[0-7]+}} <jt_two+0xd4>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 0d 00  add #15, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 07 01        br {{[0-7]+}} <jt_two+0xd4>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 14 00  add #24, R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_two+0xd4>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: jt_two
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = COPY [[V0]]
; MIR-NEXT:  BRCC_ir 372, 3, [[V0]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = ASL_r [[V2]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V3]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V4:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], 1, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V5:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], 2, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V6:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], 3, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V7:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], 4, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V8:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], 5, implicit-def dead $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V9:%[0-9]+]]:gr16alloc = PHI [[V7]], %bb.{{[0-9]+}}, [[V6]], %bb.{{[0-9]+}}, [[V5]], %bb.{{[0-9]+}}, [[V4]], %bb.{{[0-9]+}}, [[V8]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V10:%[0-9]+]]:gr16alloc = ADD_ir [[V1]], -4, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 372, 3, [[V10]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V11:%[0-9]+]]:gr16alloc = ASL_r [[V10]], implicit-def $psw
; MIR-NEXT:  JMP_JT [[V11]], %jump-table.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V12:%[0-9]+]]:gr16alloc = ADD_ir [[V9]], 10, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V13:%[0-9]+]]:gr16alloc = ADD_ir [[V9]], 11, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V14:%[0-9]+]]:gr16alloc = ADD_ir [[V9]], 12, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V15:%[0-9]+]]:gr16alloc = ADD_ir [[V9]], 13, implicit-def dead $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V16:%[0-9]+]]:gr16alloc = ADD_ir [[V9]], 20, implicit-def dead $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V17:%[0-9]+]]:gr16alloc = PHI [[V15]], %bb.{{[0-9]+}}, [[V14]], %bb.{{[0-9]+}}, [[V13]], %bb.{{[0-9]+}}, [[V12]], %bb.{{[0-9]+}}, [[V16]], %bb.{{[0-9]+}}
; MIR-NEXT:  $r0 = COPY [[V17]]
; MIR-NEXT:  RET implicit $r0
define i16 @jt_two(i16 %x, i16 %y) nounwind {
entry:
  switch i16 %x, label %d1 [
    i16 0, label %a0
    i16 1, label %a1
    i16 2, label %a2
    i16 3, label %a3
  ]
a0:
  %v0 = add i16 %y, 1
  br label %mid
a1:
  %v1 = add i16 %y, 2
  br label %mid
a2:
  %v2 = add i16 %y, 3
  br label %mid
a3:
  %v3 = add i16 %y, 4
  br label %mid
d1:
  %v4 = add i16 %y, 5
  br label %mid
mid:
  %v = phi i16 [ %v0, %a0 ], [ %v1, %a1 ], [ %v2, %a2 ], [ %v3, %a3 ], [ %v4, %d1 ]
  switch i16 %y, label %d2 [
    i16 4, label %b0
    i16 5, label %b1
    i16 6, label %b2
    i16 7, label %b3
  ]
b0:
  %w0 = add i16 %v, 10
  br label %join
b1:
  %w1 = add i16 %v, 11
  br label %join
b2:
  %w2 = add i16 %v, 12
  br label %join
b3:
  %w3 = add i16 %v, 13
  br label %join
d2:
  %w4 = add i16 %v, 20
  br label %join
join:
  %w = phi i16 [ %w0, %b0 ], [ %w1, %b1 ], [ %w2, %b2 ], [ %w3, %b3 ], [ %w4, %d2 ]
  ret i16 %w
}


; CHECK-LABEL: jt_range:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB11_7
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI11_0(R0)
; CHECK-NEXT: .LBB11_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB11_7:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_range:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB11_7
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI11_0(R0)
; OPT-NEXT: .LBB11_2:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB11_3:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB11_4:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB11_5:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB11_6:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB11_7:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_range:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB11_7
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI11_0(R0)
; EIS-NEXT: .LBB11_2:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB11_3:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB11_4:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB11_5:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB11_6:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB11_7:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_range>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 1e 87        bcs {{[0-7]+}} <jt_range+0x4c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0x9a
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_range(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c4
    i16 6, label %c4
    i16 7, label %c4
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
def:
  ret i16 0
}


; CHECK-LABEL: jt_defcase:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB12_4
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI12_0(R0)
; CHECK-NEXT: .LBB12_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB12_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_defcase:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB12_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI12_0(R0)
; OPT-NEXT: .LBB12_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_3:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_4:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_5:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_7:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_8:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB12_9:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_defcase:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB12_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI12_0(R0)
; EIS-NEXT: .LBB12_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_3:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_4:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_5:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_7:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_8:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB12_9:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_defcase>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 0f 87        bcs {{[0-7]+}} <jt_defcase+0x2e>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xaa
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_defcase(i16 %x) nounwind {
  switch i16 %x, label %c2 [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
}


; CHECK-LABEL: jt_sameblk:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB13_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI13_0(R0)
; CHECK-NEXT: .LBB13_2:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_3:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_4:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_5:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_6:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_7:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_9:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB13_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_sameblk:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB13_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI13_0(R0)
; OPT-NEXT: .LBB13_2:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB13_3:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_sameblk:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB13_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI13_0(R0)
; EIS-NEXT: .LBB13_2:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB13_3:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_sameblk>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 2d 87        bcs {{[0-7]+}} <jt_sameblk+0x6a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xba
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_sameblk(i16 %x) nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 7
c1:
  ret i16 7
c2:
  ret i16 7
c3:
  ret i16 7
c4:
  ret i16 7
c5:
  ret i16 7
c6:
  ret i16 7
c7:
  ret i16 7
def:
  ret i16 0
}


; CHECK-LABEL: jt_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    mov R3, -(SP)
; CHECK-NEXT:    sub #24, SP
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov 34(SP), R1
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_1
; CHECK-NEXT: .LBB14_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 16(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 20(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 22(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB14_11
; CHECK-NEXT:       ; %bb.2:                                ; %loop
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI14_0(R0)
; CHECK-NEXT: .LBB14_3:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #3, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_4:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #4, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_5:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #5, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_6:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #6, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_7:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_8:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #10, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_9:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #11, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_10:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, R0
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_11:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #1, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB14_12
; CHECK-NEXT: .LBB14_12:
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    mov 14(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R3
; CHECK-NEXT:    mov R3, 20(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R2, 22(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcc .LBB14_13
; CHECK-NEXT:       ; %bb.14:                               ; %latch
; CHECK-NEXT:       ;   in Loop: Header=BB14_1 Depth=1
; CHECK-NEXT:    jmp .LBB14_1
; CHECK-NEXT: .LBB14_13:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #24, SP
; CHECK-NEXT:    mov (SP)+, R3
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov 12(SP), R2
; OPT-NEXT:    mov R0, R3
; OPT-NEXT:    br .LBB14_3
; OPT-NEXT: .LBB14_1:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #7, R0
; OPT-NEXT: .LBB14_2:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #1, R3
; OPT-NEXT:    cmp R3, R1
; OPT-NEXT:    bcc .LBB14_12
; OPT-NEXT: .LBB14_3:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    cmp #7, R2
; OPT-NEXT:    bcs .LBB14_2
; OPT-NEXT:       ; %bb.4:                                ; %loop
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    mov R2, R4
; OPT-NEXT:    asl R4
; OPT-NEXT:    jmp @.LJTI14_0(R4)
; OPT-NEXT: .LBB14_5:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #3, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_6:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #5, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_7:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #6, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_8:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #12, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_9:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #4, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_10:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #10, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_11:
; OPT-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; OPT-NEXT:    add #11, R0
; OPT-NEXT:    br .LBB14_2
; OPT-NEXT: .LBB14_12:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    br .LBB14_3
; EIS-NEXT: .LBB14_1:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #7, R0
; EIS-NEXT: .LBB14_2:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #1, R3
; EIS-NEXT:    cmp R3, R1
; EIS-NEXT:    bcc .LBB14_12
; EIS-NEXT: .LBB14_3:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    cmp #7, R2
; EIS-NEXT:    bcs .LBB14_2
; EIS-NEXT:       ; %bb.4:                                ; %loop
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    mov R2, R4
; EIS-NEXT:    asl R4
; EIS-NEXT:    jmp @.LJTI14_0(R4)
; EIS-NEXT: .LBB14_5:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #3, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_6:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #5, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_7:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #6, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_8:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #12, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_9:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #4, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_10:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #10, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_11:
; EIS-NEXT:       ;   in Loop: Header=BB14_3 Depth=1
; EIS-NEXT:    add #11, R0
; EIS-NEXT:    br .LBB14_2
; EIS-NEXT: .LBB14_12:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: e6 10        mov R3, -(SP)
; OBJ-NEXT: c6 e5 14 00  sub #24, SP
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 81 1d 1c 00  mov 34(SP), R1
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 10 00  mov R1, 20(SP)
; OBJ-NEXT: 36 10 12 00  mov R0, 22(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_loop+0x26>
; OBJ-NEXT: 80 1d 0e 00  mov 16(SP), R0
; OBJ-NEXT: 81 1d 10 00  mov 20(SP), R1
; OBJ-NEXT: 82 1d 12 00  mov 22(SP), R2
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 6d 87        bcs {{[0-7]+}} <jt_loop+0x120>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xca
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 03 00  add #3, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 66 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 04 00  add #4, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 59 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 05 00  add #5, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 4c 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 06 00  add #6, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 3f 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 32 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 08 00  add #10, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 25 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 09 00  add #11, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 18 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 65 0a 00  add #12, R0
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 0b 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: c1 65 01 00  add #1, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_loop+0x136>
; OBJ-NEXT: 81 1d 0c 00  mov 14(SP), R1
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: b6 10 00 00  mov R2, 0(SP)
; OBJ-NEXT: 03 10        mov R0, R3
; OBJ-NEXT: f6 10 10 00  mov R3, 20(SP)
; OBJ-NEXT: b6 10 12 00  mov R2, 22(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <jt_loop+0x158>
; OBJ-NEXT: 77 00 ce fe  jmp {{[0-7]+}} <jt_loop+0x26>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c6 65 14 00  add #24, SP
; OBJ-NEXT: 83 15        mov (SP)+, R3
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_loop(i16 %n, i16 %x) nounwind {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %i2, %latch ]
  %acc = phi i16 [ 0, %entry ], [ %acc2, %latch ]
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  %s0 = add i16 %acc, 3
  %i2_0 = add i16 %i, 1
  br label %latch
c1:
  %s1 = add i16 %acc, 4
  %i2_1 = add i16 %i, 1
  br label %latch
c2:
  %s2 = add i16 %acc, 5
  %i2_2 = add i16 %i, 1
  br label %latch
c3:
  %s3 = add i16 %acc, 6
  %i2_3 = add i16 %i, 1
  br label %latch
c4:
  %s4 = add i16 %acc, 7
  %i2_4 = add i16 %i, 1
  br label %latch
c5:
  %s5 = add i16 %acc, 8
  %i2_5 = add i16 %i, 1
  br label %latch
c6:
  %s6 = add i16 %acc, 9
  %i2_6 = add i16 %i, 1
  br label %latch
c7:
  %s7 = add i16 %acc, 10
  %i2_7 = add i16 %i, 1
  br label %latch
def:
  %i2_d = add i16 %i, 1
  br label %latch
latch:
  %i2 = phi i16 [ %i2_0, %c0 ], [ %i2_1, %c1 ], [ %i2_2, %c2 ], [ %i2_3, %c3 ],
              [ %i2_4, %c4 ], [ %i2_5, %c5 ], [ %i2_6, %c6 ], [ %i2_7, %c7 ],
              [ %i2_d, %def ]
  %acc2 = phi i16 [ %s0, %c0 ], [ %s1, %c1 ], [ %s2, %c2 ], [ %s3, %c3 ],
               [ %s4, %c4 ], [ %s5, %c5 ], [ %s6, %c6 ], [ %s7, %c7 ],
               [ %acc, %def ]
  %cont = icmp ult i16 %i2, %n
  br i1 %cont, label %loop, label %exit
exit:
  ret i16 %acc2
}


; CHECK-LABEL: jt_press:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #14, SP
; CHECK-NEXT:    mov 30(SP), R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 24(SP), R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB15_10
; CHECK-NEXT:       ; %bb.1:                                ; %entry
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI15_0(R0)
; CHECK-NEXT: .LBB15_2:
; CHECK-NEXT:    mov 6(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    add R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_3:
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    sub R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_4:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    xor R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_5:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    com R1
; CHECK-NEXT:    bic R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_6:
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    bis R1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_7:
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 4(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov SP, R1
; CHECK-NEXT:    mov R2, @R1
; CHECK-NEXT:    jsr PC, __mulhi3
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_8:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_9:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #2, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB15_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #14, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_press:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    tst -(SP)
; OPT-NEXT:    mov R0, R4
; OPT-NEXT:    cmp #7, R4
; OPT-NEXT:    bcs .LBB15_11
; OPT-NEXT:       ; %bb.1:                                ; %entry
; OPT-NEXT:    mov 22(SP), R1
; OPT-NEXT:    mov 20(SP), R0
; OPT-NEXT:    mov 16(SP), R2
; OPT-NEXT:    mov 14(SP), R3
; OPT-NEXT:    asl R4
; OPT-NEXT:    jmp @.LJTI15_0(R4)
; OPT-NEXT: .LBB15_2:
; OPT-NEXT:    add R2, R3
; OPT-NEXT:    br .LBB15_8
; OPT-NEXT: .LBB15_3:
; OPT-NEXT:    bis R1, R3
; OPT-NEXT:    br .LBB15_8
; OPT-NEXT: .LBB15_4:
; OPT-NEXT:    xor R1, R2
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_5:
; OPT-NEXT:    com R1
; OPT-NEXT:    bic R1, R0
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_6:
; OPT-NEXT:    add #2, R1
; OPT-NEXT:    mov R1, R0
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_7:
; OPT-NEXT:    sub R0, R3
; OPT-NEXT: .LBB15_8:
; OPT-NEXT:    mov R3, R0
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_9:
; OPT-NEXT:    mov SP, R1
; OPT-NEXT:    mov R0, @R1
; OPT-NEXT:    mov R2, R0
; OPT-NEXT:    jsr PC, __mulhi3
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_10:
; OPT-NEXT:    add #1, R0
; OPT-NEXT:    br .LBB15_12
; OPT-NEXT: .LBB15_11:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB15_12:
; OPT-NEXT:    tst (SP)+
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_press:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R5, -(SP)
; EIS-NEXT:    mov R0, R3
; EIS-NEXT:    cmp #7, R3
; EIS-NEXT:    bcs .LBB15_11
; EIS-NEXT:       ; %bb.1:                                ; %entry
; EIS-NEXT:    mov 20(SP), R1
; EIS-NEXT:    mov 16(SP), R0
; EIS-NEXT:    mov 14(SP), R5
; EIS-NEXT:    mov 12(SP), R2
; EIS-NEXT:    asl R3
; EIS-NEXT:    jmp @.LJTI15_0(R3)
; EIS-NEXT: .LBB15_2:
; EIS-NEXT:    add R5, R2
; EIS-NEXT:    br .LBB15_8
; EIS-NEXT: .LBB15_3:
; EIS-NEXT:    bis R1, R2
; EIS-NEXT:    br .LBB15_8
; EIS-NEXT: .LBB15_4:
; EIS-NEXT:    xor R1, R5
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_5:
; EIS-NEXT:    com R1
; EIS-NEXT:    bic R1, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_6:
; EIS-NEXT:    add #2, R1
; EIS-NEXT:    mov R1, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_7:
; EIS-NEXT:    sub R0, R2
; EIS-NEXT: .LBB15_8:
; EIS-NEXT:    mov R2, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_9:
; EIS-NEXT:    mul R0, R5
; EIS-NEXT:    mov R5, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_10:
; EIS-NEXT:    add #1, R0
; EIS-NEXT:    br .LBB15_12
; EIS-NEXT: .LBB15_11:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT: .LBB15_12:
; EIS-NEXT:    mov (SP)+, R5
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_press>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 0c 00  sub #14, SP
; OBJ-NEXT: 81 1d 18 00  mov 30(SP), R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: 81 1d 16 00  mov 26(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: 81 1d 14 00  mov 24(SP), R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: 81 1d 12 00  mov 22(SP), R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0a 00  mov R1, 12(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 57 87        bcs {{[0-7]+}} <jt_press+0xe2>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xda
; OBJ-NEXT: 81 1d 06 00  mov 6(SP), R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 40 60        add R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 40 e0        sub R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 40 78        xor R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 41 0a        com R1
; OBJ-NEXT: 40 40        bic R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 40 50        bis R1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 82 1d 04 00  mov 4(SP), R2
; OBJ-NEXT: 81 11        mov SP, R1
; OBJ-NEXT: 89 10        mov R2, @R1
; OBJ-NEXT: f7 09 00 00  jsr PC, {{[0-7]+}}
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_PC16 __mulhi3
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 65 02 00  add #2, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 0c 00  add #14, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_press(i16 %x, i16 %a, i16 %b, i16 %c, i16 %d) nounwind {
entry:
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  %r0 = add i16 %a, %b
  ret i16 %r0
c1:
  %r1 = sub i16 %a, %c
  ret i16 %r1
c2:
  %r2 = xor i16 %b, %d
  ret i16 %r2
c3:
  %r3 = and i16 %c, %d
  ret i16 %r3
c4:
  %r4 = or i16 %a, %d
  ret i16 %r4
c5:
  %r5 = mul i16 %b, %c
  ret i16 %r5
c6:
  %r6 = add i16 %c, 1
  ret i16 %r6
c7:
  %r7 = add i16 %d, 2
  ret i16 %r7
def:
  ret i16 0
}


; CHECK-LABEL: jt_far:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov 10(SP), R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcc .LBB16_1
; CHECK-NEXT:       ; %bb.13:                               ; %entry
; CHECK-NEXT:    jmp .LBB16_12
; CHECK-NEXT: .LBB16_1:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI16_0(R0)
; CHECK-NEXT: .LBB16_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_9:
; CHECK-NEXT:    br .LBB16_10
; CHECK-NEXT: .LBB16_10:
; CHECK-NEXT:    mov #1, @#g
; CHECK-NEXT:    mov #2, @#g
; CHECK-NEXT:    mov #3, @#g
; CHECK-NEXT:    mov #4, @#g
; CHECK-NEXT:    mov #5, @#g
; CHECK-NEXT:    mov #6, @#g
; CHECK-NEXT:    mov #7, @#g
; CHECK-NEXT:    mov #10, @#g
; CHECK-NEXT:    mov #11, @#g
; CHECK-NEXT:    mov #12, @#g
; CHECK-NEXT:    mov #13, @#g
; CHECK-NEXT:    mov #14, @#g
; CHECK-NEXT:    mov #15, @#g
; CHECK-NEXT:    mov #16, @#g
; CHECK-NEXT:    mov #17, @#g
; CHECK-NEXT:    mov #20, @#g
; CHECK-NEXT:    mov #21, @#g
; CHECK-NEXT:    mov #22, @#g
; CHECK-NEXT:    mov #23, @#g
; CHECK-NEXT:    mov #24, @#g
; CHECK-NEXT:    mov #25, @#g
; CHECK-NEXT:    mov #26, @#g
; CHECK-NEXT:    mov #27, @#g
; CHECK-NEXT:    mov #30, @#g
; CHECK-NEXT:    mov #31, @#g
; CHECK-NEXT:    mov #32, @#g
; CHECK-NEXT:    mov #33, @#g
; CHECK-NEXT:    mov #34, @#g
; CHECK-NEXT:    mov #35, @#g
; CHECK-NEXT:    mov #36, @#g
; CHECK-NEXT:    mov #37, @#g
; CHECK-NEXT:    mov #40, @#g
; CHECK-NEXT:    mov #41, @#g
; CHECK-NEXT:    mov #42, @#g
; CHECK-NEXT:    mov #43, @#g
; CHECK-NEXT:    mov #44, @#g
; CHECK-NEXT:    mov #45, @#g
; CHECK-NEXT:    mov #46, @#g
; CHECK-NEXT:    mov #47, @#g
; CHECK-NEXT:    mov #50, @#g
; CHECK-NEXT:    mov #51, @#g
; CHECK-NEXT:    mov #52, @#g
; CHECK-NEXT:    mov #53, @#g
; CHECK-NEXT:    mov #54, @#g
; CHECK-NEXT:    mov #55, @#g
; CHECK-NEXT:    mov #56, @#g
; CHECK-NEXT:    mov #57, @#g
; CHECK-NEXT:    mov #60, @#g
; CHECK-NEXT:    br .LBB16_11
; CHECK-NEXT: .LBB16_11:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #7, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB16_12:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_far:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB16_10
; OPT-NEXT:       ; %bb.1:                                ; %entry
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI16_0(R0)
; OPT-NEXT: .LBB16_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_3:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_4:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_5:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_6:
; OPT-NEXT:    mov 2(SP), R0
; OPT-NEXT:    add #7, R0
; OPT-NEXT:    mov #60, @#g
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_7:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_8:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_9:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB16_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_far:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB16_10
; EIS-NEXT:       ; %bb.1:                                ; %entry
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI16_0(R0)
; EIS-NEXT: .LBB16_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_3:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_4:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_5:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_6:
; EIS-NEXT:    mov 2(SP), R0
; EIS-NEXT:    add #7, R0
; EIS-NEXT:    mov #60, @#g
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_7:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_8:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_9:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB16_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_far>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 81 1d 08 00  mov 10(SP), R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 02 00  mov R1, 2(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 02 86        bcc {{[0-7]+}} <jt_far+0x1e>
; OBJ-NEXT: 77 00 92 01  jmp {{[0-7]+}} <jt_far+0x1b0>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xea
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_far+0x7e>
; OBJ-NEXT: df 15 01 00 00 00 mov #1, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 02 00 00 00 mov #2, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 03 00 00 00 mov #3, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 04 00 00 00 mov #4, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 05 00 00 00 mov #5, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 06 00 00 00 mov #6, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 07 00 00 00 mov #7, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 08 00 00 00 mov #10, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 09 00 00 00 mov #11, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0a 00 00 00 mov #12, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0b 00 00 00 mov #13, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0c 00 00 00 mov #14, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0d 00 00 00 mov #15, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0e 00 00 00 mov #16, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 0f 00 00 00 mov #17, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 10 00 00 00 mov #20, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 11 00 00 00 mov #21, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 12 00 00 00 mov #22, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 13 00 00 00 mov #23, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 14 00 00 00 mov #24, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 15 00 00 00 mov #25, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 16 00 00 00 mov #26, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 17 00 00 00 mov #27, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 18 00 00 00 mov #30, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 19 00 00 00 mov #31, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1a 00 00 00 mov #32, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1b 00 00 00 mov #33, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1c 00 00 00 mov #34, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1d 00 00 00 mov #35, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1e 00 00 00 mov #36, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 1f 00 00 00 mov #37, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 20 00 00 00 mov #40, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 21 00 00 00 mov #41, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 22 00 00 00 mov #42, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 23 00 00 00 mov #43, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 24 00 00 00 mov #44, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 25 00 00 00 mov #45, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 26 00 00 00 mov #46, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 27 00 00 00 mov #47, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 28 00 00 00 mov #50, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 29 00 00 00 mov #51, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2a 00 00 00 mov #52, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2b 00 00 00 mov #53, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2c 00 00 00 mov #54, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2d 00 00 00 mov #55, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2e 00 00 00 mov #56, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 2f 00 00 00 mov #57, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: df 15 30 00 00 00 mov #60, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 g
; OBJ-NEXT: 00 01        br {{[0-7]+}} <jt_far+0x1a0>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 07 00  add #7, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_far(i16 %x, i16 %y) nounwind {
entry:
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  br label %big
big:
  store i16 1, ptr @g
  store i16 2, ptr @g
  store i16 3, ptr @g
  store i16 4, ptr @g
  store i16 5, ptr @g
  store i16 6, ptr @g
  store i16 7, ptr @g
  store i16 8, ptr @g
  store i16 9, ptr @g
  store i16 10, ptr @g
  store i16 11, ptr @g
  store i16 12, ptr @g
  store i16 13, ptr @g
  store i16 14, ptr @g
  store i16 15, ptr @g
  store i16 16, ptr @g
  store i16 17, ptr @g
  store i16 18, ptr @g
  store i16 19, ptr @g
  store i16 20, ptr @g
  store i16 21, ptr @g
  store i16 22, ptr @g
  store i16 23, ptr @g
  store i16 24, ptr @g
  store i16 25, ptr @g
  store i16 26, ptr @g
  store i16 27, ptr @g
  store i16 28, ptr @g
  store i16 29, ptr @g
  store i16 30, ptr @g
  store i16 31, ptr @g
  store i16 32, ptr @g
  store i16 33, ptr @g
  store i16 34, ptr @g
  store i16 35, ptr @g
  store i16 36, ptr @g
  store i16 37, ptr @g
  store i16 38, ptr @g
  store i16 39, ptr @g
  store i16 40, ptr @g
  store i16 41, ptr @g
  store i16 42, ptr @g
  store i16 43, ptr @g
  store i16 44, ptr @g
  store i16 45, ptr @g
  store i16 46, ptr @g
  store i16 47, ptr @g
  store i16 48, ptr @g
  br label %fin
fin:
  %r = add i16 %y, 7
  ret i16 %r
def:
  ret i16 0
}


; CHECK-LABEL: jt_minsize:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bcs .LBB17_10
; CHECK-NEXT:       ; %bb.1:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    asl R0
; CHECK-NEXT:    jmp @.LJTI17_0(R0)
; CHECK-NEXT: .LBB17_2:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_3:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_4:
; CHECK-NEXT:    mov #3, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_5:
; CHECK-NEXT:    mov #4, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_6:
; CHECK-NEXT:    mov #5, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_7:
; CHECK-NEXT:    mov #6, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_8:
; CHECK-NEXT:    mov #7, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_9:
; CHECK-NEXT:    mov #10, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC
; CHECK-NEXT: .LBB17_10:
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: jt_minsize:
; OPT:       ; %bb.0:
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bcs .LBB17_10
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    asl R0
; OPT-NEXT:    jmp @.LJTI17_0(R0)
; OPT-NEXT: .LBB17_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_3:
; OPT-NEXT:    mov #5, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_4:
; OPT-NEXT:    mov #3, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_5:
; OPT-NEXT:    mov #4, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_6:
; OPT-NEXT:    mov #10, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_7:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_8:
; OPT-NEXT:    mov #6, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_9:
; OPT-NEXT:    mov #7, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB17_10:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: jt_minsize:
; EIS:       ; %bb.0:
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bcs .LBB17_10
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    asl R0
; EIS-NEXT:    jmp @.LJTI17_0(R0)
; EIS-NEXT: .LBB17_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_3:
; EIS-NEXT:    mov #5, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_4:
; EIS-NEXT:    mov #3, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_5:
; EIS-NEXT:    mov #4, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_6:
; EIS-NEXT:    mov #10, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_7:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_8:
; EIS-NEXT:    mov #6, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_9:
; EIS-NEXT:    mov #7, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB17_10:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <jt_minsize>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: e6 0b        tst -(SP)
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 2d 87        bcs {{[0-7]+}} <jt_minsize+0x6a>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 0c        asl R0
; OBJ-NEXT: 78 00 00 00  jmp @0(R0)
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .rodata+0xfa
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 03 00  mov #3, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 04 00  mov #4, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 05 00  mov #5, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 06 00  mov #6, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 07 00  mov #7, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 08 00  mov #10, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @jt_minsize(i16 %x) minsize optsize nounwind {
  switch i16 %x, label %def [
    i16 0, label %c0
    i16 1, label %c1
    i16 2, label %c2
    i16 3, label %c3
    i16 4, label %c4
    i16 5, label %c5
    i16 6, label %c6
    i16 7, label %c7
  ]
c0:
  ret i16 1
c1:
  ret i16 2
c2:
  ret i16 3
c3:
  ret i16 4
c4:
  ret i16 5
c5:
  ret i16 6
c6:
  ret i16 7
c7:
  ret i16 8
def:
  ret i16 0
}


; CHECK-LABEL: ibr_const:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    jmp @R0
; CHECK-NEXT: [[T0]]:
; CHECK-NEXT: .LBB18_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: ibr_const:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: ibr_const:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ibr_const>:
; OBJ: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xb86
; OBJ-NEXT: 48 00        jmp @R0
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 87 00        rts PC
define i16 @ibr_const() nounwind {
entry:
  indirectbr ptr blockaddress(@ibr_const, %a), [label %a]
a:
  ret i16 1
}


; CHECK-LABEL: ibr_sel:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    tst -(SP)
; CHECK-NEXT:    cmp #4, R0
; CHECK-NEXT:    bcs .LBB19_2
; CHECK-NEXT:    br .LBB19_1
; CHECK-NEXT: .LBB19_1:
; CHECK-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_3
; CHECK-NEXT: .LBB19_2:
; CHECK-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB19_3
; CHECK-NEXT: .LBB19_3:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    jmp @R0
; CHECK-NEXT: [[T0]]:
; CHECK-NEXT: .LBB19_4:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC
; CHECK-NEXT: [[T1]]:
; CHECK-NEXT: .LBB19_5:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    tst (SP)+
; CHECK-NEXT:    rts PC

; OPT-LABEL: ibr_sel:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    cmp #5, R0
; OPT-NEXT:    blos .LBB19_3
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    jmp @R0
; OPT-NEXT: [[T0]]:
; OPT-NEXT: .LBB19_2:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: .LBB19_3:
; OPT-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    jmp @R0
; OPT-NEXT: [[T1]]:
; OPT-NEXT: .LBB19_4:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: ibr_sel:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    cmp #5, R0
; EIS-NEXT:    blos .LBB19_3
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    jmp @R0
; EIS-NEXT: [[T0]]:
; EIS-NEXT: .LBB19_2:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: .LBB19_3:
; EIS-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    jmp @R0
; EIS-NEXT: [[T1]]:
; EIS-NEXT: .LBB19_4:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ibr_sel>:
; OBJ: e6 0b        tst -(SP)
; OBJ-NEXT: c0 25 04 00  cmp #4, R0
; OBJ-NEXT: 06 87        bcs {{[0-7]+}} <ibr_sel+0x14>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_sel+0xa>
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xbb0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 05 01        br {{[0-7]+}} <ibr_sel+0x1e>
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xbb8
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_sel+0x1e>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 48 00        jmp @R0
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: d6 0b        tst (SP)+
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: ibr_sel
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir blockaddress(@ibr_sel, %ir-block.a), implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 380, 5, [[V0]], %bb.{{[0-9]+}}, implicit-def dead $psw, implicit $psw
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V2:%[0-9]+]]:gr16alloc = MOV_ir blockaddress(@ibr_sel, %ir-block.b), implicit-def dead $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V1]], %bb.{{[0-9]+}}, [[V2]], %bb.{{[0-9]+}}
; MIR-NEXT:  JMP_r [[V3]]
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V4]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
define i16 @ibr_sel(i16 %x) nounwind {
entry:
  %c = icmp ult i16 %x, 5
  br i1 %c, label %ta, label %tb
ta:
  br label %merge
tb:
  br label %merge
merge:
  %t = phi ptr [ blockaddress(@ibr_sel, %a), %ta ], [ blockaddress(@ibr_sel, %b), %tb ]
  indirectbr ptr %t, [label %a, label %b]
a:
  ret i16 1
b:
  ret i16 2
}


; CHECK-LABEL: ibr_glob:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, @#t
; CHECK-NEXT:    mov @#t, R0
; CHECK-NEXT:    jmp @R0
; CHECK-NEXT: .LBB20_1:
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    rts PC
; CHECK-NEXT: [[T0]]:
; CHECK-NEXT: .LBB20_2:
; CHECK-NEXT:    mov #2, R0
; CHECK-NEXT:    rts PC

; OPT-LABEL: ibr_glob:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    mov R0, @#t
; OPT-NEXT:    jmp @R0
; OPT-NEXT: .LBB20_1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: [[T0]]:
; OPT-NEXT: .LBB20_2:
; OPT-NEXT:    mov #2, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: ibr_glob:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    mov R0, @#t
; EIS-NEXT:    jmp @R0
; EIS-NEXT: .LBB20_1:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: [[T0]]:
; EIS-NEXT: .LBB20_2:
; EIS-NEXT:    mov #2, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ibr_glob>:
; OBJ: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xbd4
; OBJ-NEXT: 1f 10 00 00  mov R0, @#0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 t
; OBJ-NEXT: c0 17 00 00  mov @#0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 t
; OBJ-NEXT: 48 00        jmp @R0
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 02 00  mov #2, R0
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: ibr_glob
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V0:%[0-9]+]]:gr16alloc = MOV_ir blockaddress(@ibr_glob, %ir-block.b), implicit-def dead $psw
; MIR-NEXT:  MOV_mr 3, $r7, @t, [[V0]], implicit-def dead $psw :: (store (s16) into @t)
; MIR-NEXT:  JMP_r [[V0]]
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V1]]
; MIR-NEXT:  RET implicit $r0
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 2, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V2]]
; MIR-NEXT:  RET implicit $r0
define i16 @ibr_glob() nounwind {
entry:
  store ptr blockaddress(@ibr_glob, %b), ptr @t
  %p = load ptr, ptr @t
  indirectbr ptr %p, [label %a, label %b]
a:
  ret i16 1
b:
  ret i16 2
}


; CHECK-LABEL: ibr_state:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    sub #4, SP
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB21_2
; CHECK-NEXT:    br .LBB21_1
; CHECK-NEXT: .LBB21_1:
; CHECK-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB21_5
; CHECK-NEXT: .LBB21_2:
; CHECK-NEXT:    mov 2(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #1, R0
; CHECK-NEXT:    bne .LBB21_4
; CHECK-NEXT:    br .LBB21_3
; CHECK-NEXT: .LBB21_3:
; CHECK-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB21_5
; CHECK-NEXT: .LBB21_4:
; CHECK-NEXT:    mov #[[T2:\.Ltmp[0-9]+]], R0
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB21_5
; CHECK-NEXT: .LBB21_5:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    jmp @R0
; CHECK-NEXT: [[T0]]:
; CHECK-NEXT: .LBB21_6:
; CHECK-NEXT:    mov #13, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: [[T1]]:
; CHECK-NEXT: .LBB21_7:
; CHECK-NEXT:    mov #26, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC
; CHECK-NEXT: [[T2]]:
; CHECK-NEXT: .LBB21_8:
; CHECK-NEXT:    mov #41, R0
; CHECK-NEXT:    add #4, SP
; CHECK-NEXT:    rts PC

; OPT-LABEL: ibr_state:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    tst R0
; OPT-NEXT:    beq .LBB21_3
; OPT-NEXT:       ; %bb.1:                                ; %pb
; OPT-NEXT:    cmp #1, R0
; OPT-NEXT:    bne .LBB21_4
; OPT-NEXT:       ; %bb.2:
; OPT-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    jmp @R0
; OPT-NEXT: .LBB21_3:
; OPT-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    jmp @R0
; OPT-NEXT: .LBB21_4:
; OPT-NEXT:    mov #[[T2:\.Ltmp[0-9]+]], R0
; OPT-NEXT:    jmp @R0
; OPT-NEXT: [[T1]]:
; OPT-NEXT: .LBB21_5:
; OPT-NEXT:    mov #13, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: [[T2]]:
; OPT-NEXT: .LBB21_6:
; OPT-NEXT:    mov #41, R0
; OPT-NEXT:    rts PC
; OPT-NEXT: [[T0]]:
; OPT-NEXT: .LBB21_7:
; OPT-NEXT:    mov #26, R0
; OPT-NEXT:    rts PC

; EIS-LABEL: ibr_state:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    tst R0
; EIS-NEXT:    beq .LBB21_3
; EIS-NEXT:       ; %bb.1:                                ; %pb
; EIS-NEXT:    cmp #1, R0
; EIS-NEXT:    bne .LBB21_4
; EIS-NEXT:       ; %bb.2:
; EIS-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    jmp @R0
; EIS-NEXT: .LBB21_3:
; EIS-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    jmp @R0
; EIS-NEXT: .LBB21_4:
; EIS-NEXT:    mov #[[T2:\.Ltmp[0-9]+]], R0
; EIS-NEXT:    jmp @R0
; EIS-NEXT: [[T1]]:
; EIS-NEXT: .LBB21_5:
; EIS-NEXT:    mov #13, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: [[T2]]:
; EIS-NEXT: .LBB21_6:
; EIS-NEXT:    mov #41, R0
; EIS-NEXT:    rts PC
; EIS-NEXT: [[T0]]:
; EIS-NEXT: .LBB21_7:
; EIS-NEXT:    mov #26, R0
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ibr_state>:
; OBJ: c6 e5 04 00  sub #4, SP
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 06 02        bne {{[0-7]+}} <ibr_state+0x18>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_state+0xe>
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xc18
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 10 01        br {{[0-7]+}} <ibr_state+0x38>
; OBJ-NEXT: 80 1d 02 00  mov 2(SP), R0
; OBJ-NEXT: c0 25 01 00  cmp #1, R0
; OBJ-NEXT: 06 02        bne {{[0-7]+}} <ibr_state+0x2e>
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_state+0x24>
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xc22
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 05 01        br {{[0-7]+}} <ibr_state+0x38>
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xc2c
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_state+0x38>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: 48 00        jmp @R0
; OBJ-NEXT: c0 15 0b 00  mov #13, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 16 00  mov #26, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 87 00        rts PC
; OBJ-NEXT: c0 15 21 00  mov #41, R0
; OBJ-NEXT: c6 65 04 00  add #4, SP
; OBJ-NEXT: 87 00        rts PC
define i16 @ibr_state(i16 %x) nounwind {
entry:
  %c = icmp eq i16 %x, 0
  br i1 %c, label %pa, label %pb
pa:
  br label %m
pb:
  %c2 = icmp eq i16 %x, 1
  br i1 %c2, label %pc, label %pd
pc:
  br label %m
pd:
  br label %m
m:
  %t = phi ptr [ blockaddress(@ibr_state, %a), %pa ], [ blockaddress(@ibr_state, %b), %pc ], [ blockaddress(@ibr_state, %cc), %pd ]
  indirectbr ptr %t, [label %a, label %b, label %cc]
a:
  ret i16 11
b:
  ret i16 22
cc:
  ret i16 33
}


; CHECK-LABEL: ibr_loop:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    mov R2, -(SP)
; CHECK-NEXT:    sub #20, SP
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, R1
; CHECK-NEXT:    mov R1, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R0, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB22_1
; CHECK-NEXT: [[T0:\.Ltmp[0-9]+]]:
; CHECK-NEXT: .LBB22_1:
; CHECK-NEXT:       ; =>This Inner Loop Header: Depth=1
; CHECK-NEXT:    mov 12(SP), R1                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 16(SP), R2                          ; 2-byte Folded Reload
; CHECK-NEXT:    add #1, R0
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    add #2, R2
; CHECK-NEXT:    mov R2, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R2
; CHECK-NEXT:    mov R2, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #[[T0]], R2
; CHECK-NEXT:    mov R2, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp R0, R1
; CHECK-NEXT:    bcs .LBB22_4
; CHECK-NEXT:       ; %bb.2:                                ; %s0
; CHECK-NEXT:       ;   in Loop: Header=BB22_1 Depth=1
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB22_3:
; CHECK-NEXT:       ;   in Loop: Header=BB22_1 Depth=1
; CHECK-NEXT:    mov 4(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R2                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R2, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, 16(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    jmp @R0
; CHECK-NEXT: .LBB22_4:
; CHECK-NEXT:       ;   in Loop: Header=BB22_1 Depth=1
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB22_3
; CHECK-NEXT: [[T1]]:
; CHECK-NEXT: .LBB22_5:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #20, SP
; CHECK-NEXT:    mov (SP)+, R2
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: ibr_loop:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov R4, -(SP)
; OPT-NEXT:    mov R0, R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R3
; OPT-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R4
; OPT-NEXT:    br .LBB22_3
; OPT-NEXT: .LBB22_1:
; OPT-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    jmp @R4
; OPT-NEXT: [[T1]]:
; OPT-NEXT: .LBB22_2:
; OPT-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; OPT-NEXT: .LBB22_3:
; OPT-NEXT:       ; =>This Inner Loop Header: Depth=1
; OPT-NEXT:    cmp R2, R1
; OPT-NEXT:    bcs .LBB22_1
; OPT-NEXT:       ; %bb.4:                                ; %.split
; OPT-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; OPT-NEXT:    add #1, R2
; OPT-NEXT:    add #2, R0
; OPT-NEXT:    jmp @R3
; OPT-NEXT: [[T0]]:
; OPT-NEXT: .LBB22_5:
; OPT-NEXT:    mov (SP)+, R4
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: ibr_loop:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov R4, -(SP)
; EIS-NEXT:    mov R0, R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov #1, R2
; EIS-NEXT:    mov #[[T0:\.Ltmp[0-9]+]], R3
; EIS-NEXT:    mov #[[T1:\.Ltmp[0-9]+]], R4
; EIS-NEXT:    br .LBB22_3
; EIS-NEXT: .LBB22_1:
; EIS-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; EIS-NEXT:    add #1, R2
; EIS-NEXT:    add #2, R0
; EIS-NEXT:    jmp @R4
; EIS-NEXT: [[T1]]:
; EIS-NEXT: .LBB22_2:
; EIS-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; EIS-NEXT: .LBB22_3:
; EIS-NEXT:       ; =>This Inner Loop Header: Depth=1
; EIS-NEXT:    cmp R2, R1
; EIS-NEXT:    bcs .LBB22_1
; EIS-NEXT:       ; %bb.4:                                ; %.split
; EIS-NEXT:       ;   in Loop: Header=BB22_3 Depth=1
; EIS-NEXT:    add #1, R2
; EIS-NEXT:    add #2, R0
; EIS-NEXT:    jmp @R3
; EIS-NEXT: [[T0]]:
; EIS-NEXT: .LBB22_5:
; EIS-NEXT:    mov (SP)+, R4
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <ibr_loop>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: a6 10        mov R2, -(SP)
; OBJ-NEXT: c6 e5 10 00  sub #20, SP
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 01 10        mov R0, R1
; OBJ-NEXT: 76 10 0c 00  mov R1, 14(SP)
; OBJ-NEXT: 36 10 0e 00  mov R0, 16(SP)
; OBJ-NEXT: 00 01        br {{[0-7]+}} <ibr_loop+0x1c>
; OBJ-NEXT: 81 1d 0a 00  mov 12(SP), R1
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 82 1d 0e 00  mov 16(SP), R2
; OBJ-NEXT: c0 65 01 00  add #1, R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: c2 65 02 00  add #2, R2
; OBJ-NEXT: b6 10 04 00  mov R2, 4(SP)
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xcaa
; OBJ-NEXT: b6 10 06 00  mov R2, 6(SP)
; OBJ-NEXT: c2 15 00 00  mov #0, R2
; OBJ-NEXT: {{[0-9a-f]+}}:  R_PDP11_16 .text+0xc52
; OBJ-NEXT: b6 10 08 00  mov R2, 10(SP)
; OBJ-NEXT: 01 20        cmp R0, R1
; OBJ-NEXT: 0f 87        bcs {{[0-7]+}} <ibr_loop+0x6a>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: 81 1d 04 00  mov 4(SP), R1
; OBJ-NEXT: 82 1d 02 00  mov 2(SP), R2
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: b6 10 0c 00  mov R2, 14(SP)
; OBJ-NEXT: 76 10 0e 00  mov R1, 16(SP)
; OBJ-NEXT: 48 00        jmp @R0
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 00 00  mov R0, 0(SP)
; OBJ-NEXT: f0 01        br {{[0-7]+}} <ibr_loop+0x54>
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c6 65 10 00  add #20, SP
; OBJ-NEXT: 82 15        mov (SP)+, R2
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @ibr_loop(i16 %n) nounwind {
entry:
  br label %s0
s0:
  %i = phi i16 [ 0, %entry ], [ %i2, %s0 ]
  %acc = phi i16 [ 0, %entry ], [ %acc2, %s0 ]
  %i2 = add i16 %i, 1
  %acc2 = add i16 %acc, 2
  %e = icmp ult i16 %i2, %n
  %next = select i1 %e, ptr blockaddress(@ibr_loop, %s0), ptr blockaddress(@ibr_loop, %done)
  indirectbr ptr %next, [label %s0, label %done]
done:
  ret i16 %acc2
}


; CHECK-LABEL: sel_fall16:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #12, SP
; CHECK-NEXT:    mov 16(SP), R1
; CHECK-NEXT:    mov R1, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R1
; CHECK-NEXT:    mov R1, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R1
; CHECK-NEXT:    mov R1, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    beq .LBB23_3
; CHECK-NEXT:       ; %bb.1:                                ; %entry
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB23_2:
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    br .LBB23_4
; CHECK-NEXT: .LBB23_3:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB23_2
; CHECK-NEXT: .LBB23_4:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, R0
; CHECK-NEXT:    add #12, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sel_fall16:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    cmp #7, R0
; OPT-NEXT:    bne .LBB23_2
; OPT-NEXT:       ; %bb.1:
; OPT-NEXT:    mov #1, R0
; OPT-NEXT:    br .LBB23_3
; OPT-NEXT: .LBB23_2:
; OPT-NEXT:    mov #0, R0
; OPT-NEXT: .LBB23_3:
; OPT-NEXT:    mov 4(SP), R1
; OPT-NEXT:    mov R0, @R1
; OPT-NEXT:    add #12, R0
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: sel_fall16:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    cmp #7, R0
; EIS-NEXT:    bne .LBB23_2
; EIS-NEXT:       ; %bb.1:
; EIS-NEXT:    mov #1, R0
; EIS-NEXT:    br .LBB23_3
; EIS-NEXT: .LBB23_2:
; EIS-NEXT:    mov #0, R0
; EIS-NEXT: .LBB23_3:
; EIS-NEXT:    mov 4(SP), R1
; EIS-NEXT:    mov R0, @R1
; EIS-NEXT:    add #12, R0
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sel_fall16>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0a 00  sub #12, SP
; OBJ-NEXT: 81 1d 0e 00  mov 16(SP), R1
; OBJ-NEXT: 76 10 04 00  mov R1, 4(SP)
; OBJ-NEXT: c1 15 00 00  mov #0, R1
; OBJ-NEXT: 76 10 06 00  mov R1, 6(SP)
; OBJ-NEXT: c1 15 01 00  mov #1, R1
; OBJ-NEXT: 76 10 08 00  mov R1, 10(SP)
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 0c 03        beq {{[0-7]+}} <sel_fall16+0x3c>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 05 01        br {{[0-7]+}} <sel_fall16+0x46>
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <sel_fall16+0x2c>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 0a 00  add #12, R0
; OBJ-NEXT: c6 65 0a 00  add #12, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC

; MIR-LABEL: name: sel_fall16
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR-NEXT:  liveins: $r0
; MIR:      [[V0:%[0-9]+]]:gr16alloc = COPY $r0
; MIR-NEXT:  [[V1:%[0-9]+]]:gr16alloc = MOV_ir 0, implicit-def dead $psw
; MIR-NEXT:  [[V2:%[0-9]+]]:gr16alloc = MOV_ir 1, implicit-def dead $psw
; MIR-NEXT:  BRCC_ir 374, 7, [[V0]], %bb.{{[0-9]+}}, implicit-def $psw, implicit $psw
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      [[V3:%[0-9]+]]:gr16alloc = PHI [[V2]], %bb.{{[0-9]+}}, [[V1]], %bb.{{[0-9]+}}
; MIR-NEXT:  [[V4:%[0-9]+]]:gr16alloc = MOV_rm 6, %fixed-stack.0, 0, implicit-def dead $psw :: (load (s16) from %fixed-stack.0)
; MIR-NEXT:  MOV_mr 1, killed [[V4]], 0, [[V3]], implicit-def dead $psw :: (store (s16) into %ir.p)
; MIR-NEXT:  BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  successors:{{.*}}
; MIR:      BR_cg %bb.{{[0-9]+}}
; MIR:      bb.{{[0-9]+}}{{.*}}:
; MIR-NEXT:  [[V5:%[0-9]+]]:gr16alloc = ADD_ir [[V3]], 10, implicit-def dead $psw
; MIR-NEXT:  $r0 = COPY [[V5]]
; MIR-NEXT:  RET implicit $r0
define i16 @sel_fall16(i16 %a, ptr %p) nounwind {
entry:
  %c = icmp eq i16 %a, 7
  %z = zext i1 %c to i16
  store i16 %z, ptr %p
  br label %next
next:
  %r = add i16 %z, 10
  ret i16 %r
}


; CHECK-LABEL: sel_fall32:
; CHECK:       ; %bb.0:                                ; %entry
; CHECK-NEXT:    mov R1, -(SP)
; CHECK-NEXT:    sub #16, SP
; CHECK-NEXT:    mov 24(SP), R0
; CHECK-NEXT:    mov R0, 4(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 22(SP), R0
; CHECK-NEXT:    mov R0, 6(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov 26(SP), R0
; CHECK-NEXT:    mov R0, 10(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #0, R0
; CHECK-NEXT:    mov R0, 12(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:    mov #1, R0
; CHECK-NEXT:    mov R0, 14(SP)                          ; 2-byte Folded Spill
; CHECK-NEXT:       ; %bb.1:                                ; %entry
; CHECK-NEXT:    mov 4(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    tst R0
; CHECK-NEXT:    bne .LBB24_5
; CHECK-NEXT:       ; %bb.2:                                ; %entry
; CHECK-NEXT:    mov 6(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    cmp #7, R0
; CHECK-NEXT:    bne .LBB24_5
; CHECK-NEXT:       ; %bb.3:                                ; %entry
; CHECK-NEXT:    mov 14(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT: .LBB24_4:
; CHECK-NEXT:    mov 10(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov 2(SP), R1                           ; 2-byte Folded Reload
; CHECK-NEXT:    mov R1, 0(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    mov R1, @R0
; CHECK-NEXT:    br .LBB24_6
; CHECK-NEXT: .LBB24_5:
; CHECK-NEXT:    mov 12(SP), R0                          ; 2-byte Folded Reload
; CHECK-NEXT:    mov R0, 2(SP)                           ; 2-byte Folded Spill
; CHECK-NEXT:    br .LBB24_4
; CHECK-NEXT: .LBB24_6:
; CHECK-NEXT:    mov 0(SP), R0                           ; 2-byte Folded Reload
; CHECK-NEXT:    add #12, R0
; CHECK-NEXT:    add #16, SP
; CHECK-NEXT:    mov (SP)+, R1
; CHECK-NEXT:    rts PC

; OPT-LABEL: sel_fall32:
; OPT:       ; %bb.0:                                ; %entry
; OPT-NEXT:    mov R1, -(SP)
; OPT-NEXT:    mov R2, -(SP)
; OPT-NEXT:    mov R3, -(SP)
; OPT-NEXT:    mov 12(SP), R3
; OPT-NEXT:    mov 10(SP), R1
; OPT-NEXT:    mov #0, R0
; OPT-NEXT:    mov #1, R2
; OPT-NEXT:    tst R3
; OPT-NEXT:    bne .LBB24_3
; OPT-NEXT:       ; %bb.1:                                ; %entry
; OPT-NEXT:    cmp #7, R1
; OPT-NEXT:    bne .LBB24_3
; OPT-NEXT:       ; %bb.2:                                ; %entry
; OPT-NEXT:    mov R2, R0
; OPT-NEXT: .LBB24_3:
; OPT-NEXT:    mov 14(SP), R1
; OPT-NEXT:    mov R0, @R1
; OPT-NEXT:    bis #12, R0
; OPT-NEXT:    mov (SP)+, R3
; OPT-NEXT:    mov (SP)+, R2
; OPT-NEXT:    mov (SP)+, R1
; OPT-NEXT:    rts PC

; EIS-LABEL: sel_fall32:
; EIS:       ; %bb.0:                                ; %entry
; EIS-NEXT:    mov R1, -(SP)
; EIS-NEXT:    mov R2, -(SP)
; EIS-NEXT:    mov R3, -(SP)
; EIS-NEXT:    mov 12(SP), R3
; EIS-NEXT:    mov 10(SP), R1
; EIS-NEXT:    mov #0, R0
; EIS-NEXT:    mov #1, R2
; EIS-NEXT:    tst R3
; EIS-NEXT:    bne .LBB24_3
; EIS-NEXT:       ; %bb.1:                                ; %entry
; EIS-NEXT:    cmp #7, R1
; EIS-NEXT:    bne .LBB24_3
; EIS-NEXT:       ; %bb.2:                                ; %entry
; EIS-NEXT:    mov R2, R0
; EIS-NEXT: .LBB24_3:
; EIS-NEXT:    mov 14(SP), R1
; EIS-NEXT:    mov R0, @R1
; EIS-NEXT:    bis #12, R0
; EIS-NEXT:    mov (SP)+, R3
; EIS-NEXT:    mov (SP)+, R2
; EIS-NEXT:    mov (SP)+, R1
; EIS-NEXT:    rts PC

; OBJ-LABEL: {{[0-9a-f]+}} <sel_fall32>:
; OBJ: 66 10        mov R1, -(SP)
; OBJ-NEXT: c6 e5 0e 00  sub #16, SP
; OBJ-NEXT: 80 1d 14 00  mov 24(SP), R0
; OBJ-NEXT: 36 10 04 00  mov R0, 4(SP)
; OBJ-NEXT: 80 1d 12 00  mov 22(SP), R0
; OBJ-NEXT: 36 10 06 00  mov R0, 6(SP)
; OBJ-NEXT: 80 1d 16 00  mov 26(SP), R0
; OBJ-NEXT: 36 10 08 00  mov R0, 10(SP)
; OBJ-NEXT: c0 15 00 00  mov #0, R0
; OBJ-NEXT: 36 10 0a 00  mov R0, 12(SP)
; OBJ-NEXT: c0 15 01 00  mov #1, R0
; OBJ-NEXT: 36 10 0c 00  mov R0, 14(SP)
; OBJ-NEXT: 80 1d 04 00  mov 4(SP), R0
; OBJ-NEXT: c0 0b        tst R0
; OBJ-NEXT: 11 02        bne {{[0-7]+}} <sel_fall32+0x58>
; OBJ-NEXT: 80 1d 06 00  mov 6(SP), R0
; OBJ-NEXT: c0 25 07 00  cmp #7, R0
; OBJ-NEXT: 0c 02        bne {{[0-7]+}} <sel_fall32+0x58>
; OBJ-NEXT: 80 1d 0c 00  mov 14(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: 80 1d 08 00  mov 10(SP), R0
; OBJ-NEXT: 81 1d 02 00  mov 2(SP), R1
; OBJ-NEXT: 76 10 00 00  mov R1, 0(SP)
; OBJ-NEXT: 48 10        mov R1, @R0
; OBJ-NEXT: 05 01        br {{[0-7]+}} <sel_fall32+0x62>
; OBJ-NEXT: 80 1d 0a 00  mov 12(SP), R0
; OBJ-NEXT: 36 10 02 00  mov R0, 2(SP)
; OBJ-NEXT: f3 01        br {{[0-7]+}} <sel_fall32+0x48>
; OBJ-NEXT: 80 1d 00 00  mov 0(SP), R0
; OBJ-NEXT: c0 65 0a 00  add #12, R0
; OBJ-NEXT: c6 65 0e 00  add #16, SP
; OBJ-NEXT: 81 15        mov (SP)+, R1
; OBJ-NEXT: 87 00        rts PC
define i16 @sel_fall32(i32 %a, ptr %p) nounwind {
entry:
  %c = icmp eq i32 %a, 7
  %z = zext i1 %c to i16
  store i16 %z, ptr %p
  br label %next
next:
  %r = add i16 %z, 10
  ret i16 %r
}
