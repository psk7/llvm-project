; Шаг E2.4 (PDP11-STATE.md §4): материализация констант — MOV_ir
; («MOV #imm», режим 27; паттерн с E2.3, тест стабилизирует критерий).
; i16 всегда влезает в доп. слово: −32768..65535 (грабля §4 STATE —
; следить за assert'ом эмиттера и imm-диагностикой E1.6).
;
; Замечания о выводе (восьмеричная печать §6.4, знаковое значение
; доп. слова):
;  * 65535 и −1 — одинаковые биты (177777) — печать «#-1»;
;  * −32768 = −100000₈; 32767 = 77777₈.
;
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -o - %s | FileCheck %s
; RUN: llc -mtriple=pdp11-unknown-none-elf -verify-machineinstrs -filetype=obj -o %t %s
; RUN: llvm-objdump -d %t | FileCheck --check-prefix=OBJ %s

define i16 @k0()   { ret i16 0 }
define i16 @k1()   { ret i16 1 }
define i16 @km1()  { ret i16 -1 }
define i16 @kmax() { ret i16 65535 }
define i16 @klo()  { ret i16 -32768 }
define i16 @khi()  { ret i16 32767 }

; CHECK: k0:
; CHECK: mov #0, R0
; CHECK: rts PC

; CHECK: k1:
; CHECK: mov #1, R0
; CHECK: rts PC

; CHECK: km1:
; CHECK: mov #-1, R0
; CHECK: rts PC

; 65535 = 177777 — тот же доп. код, что у −1.
; CHECK: kmax:
; CHECK: mov #-1, R0
; CHECK: rts PC

; CHECK: klo:
; CHECK: mov #-100000, R0
; CHECK: rts PC

; CHECK: khi:
; CHECK: mov #77777, R0
; CHECK: rts PC

; Объектный round-trip: mov #imm,R0 = 01SSDD, SS=27 → 0o012700: c0 15 …;
;   rts PC = 87 00.  #0 → 00 00;  #1 → 01 00;  #-1 → ff ff;
;   #-100000 → 00 80;  #77777 → ff 7f.
; OBJ: c0 15 00 00
; OBJ: 87 00
; OBJ: c0 15 01 00
; OBJ: 87 00
; OBJ: c0 15 ff ff
; OBJ: 87 00
; OBJ: c0 15 ff ff
; OBJ: 87 00
; OBJ: c0 15 00 80
; OBJ: 87 00
; OBJ: c0 15 ff 7f
; OBJ: 87 00
