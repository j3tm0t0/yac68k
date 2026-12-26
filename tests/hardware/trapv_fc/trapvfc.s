| TRAPVFC.X: which function code does a real MC68000 put on the prefetch of a TRAPV that traps? (README.md)
|
| For an X68000 with an MC68000 and 12 MB, under Human68k. TRAPV lies in the last long word of the main memory, so that
| its prefetch reads the graphics memory, which gives a bus error in user mode and answers in supervisor mode.
| Written for the GNU assembler (elf2x68k); position independent.

        .equ    kSuper, 0xff20
        .equ    kPrint, 0xff09
        .equ    kExit,  0xff00
        .equ    kMemoryLimit, 0xc00000          | the graphics memory follows the main memory
        .equ    kCases, 4

        .text
        .globl  _start
_start:
        lea     stackTop(%pc),%sp               | our own stack: Human68k's may be at the end of the memory
        pea     tTitle(%pc)
        .word   kPrint
        addq.l  #4,%sp

        clr.l   -(%sp)
        .word   kSuper                          | supervisor mode, SSP = our stack
        addq.l  #4,%sp
        lea     vars(%pc),%a6
        move.l  %d0,oldSsp-vars(%a6)

        move.w  #0x2700,%sr                     | no interrupts until the vectors are restored
        lea     saved(%pc),%a0
        move.l  0x08.w,(%a0)+
        move.l  0x10.w,(%a0)+
        move.l  0x1c.w,(%a0)+
        lea     onBusError(%pc),%a0
        move.l  %a0,0x08.w
        lea     onIllegal(%pc),%a0
        move.l  %a0,0x10.w
        lea     onTrapv(%pc),%a0
        move.l  %a0,0x1c.w

        | An MC68000 has no MOVE from CCR. Later models have other bus error frames
        bsr     tryMoveCcr
        cmp.w   #4,result-vars(%a6)
        sne     notA68000-vars(%a6)
        bne     restore

        | The end of the main memory: the first 64 KB block from 1 MB on without an answer
        movea.l #0x100000,%a5
1:      cmpa.l  #kMemoryLimit,%a5
        bcc     2f
        bsr     tryRead
        cmp.w   #2,result-vars(%a6)
        beq     2f
        adda.l  #0x10000,%a5
        bra     1b
2:      move.l  %a5,memoryEnd-vars(%a6)

        | A read there in user mode has to be a bus error; without one the cases below would run on into nothing
        bsr     tryUserRead
        cmp.w   #2,result-vars(%a6)
        sne     noBusError-vars(%a6)
        bne     restore

        move.l  -4(%a5),savedCode-vars(%a6)
        lea     cases(%pc),%a3
        lea     results(%pc),%a4
        moveq   #kCases-1,%d6
3:      move.w  (%a3)+,%d0                      | the instruction
        move.w  (%a3)+,%d1                      | the SR it runs with
        addq.l  #2,%a3                          | (its text)
        bsr     runCase
        lea     result(%pc),%a0
        moveq   #8-1,%d0
4:      move.w  (%a0)+,(%a4)+
        dbf     %d0,4b
        dbf     %d6,3b
        move.l  savedCode-vars(%a6),-4(%a5)

restore:
        lea     saved(%pc),%a0
        move.l  (%a0)+,0x08.w
        move.l  (%a0)+,0x10.w
        move.l  (%a0)+,0x1c.w
        move.w  #0x2000,%sr
        move.l  oldSsp-vars(%a6),-(%sp)
        .word   kSuper                          | user mode again
        addq.l  #4,%sp

        | ---- the report
        lea     tNot68000(%pc),%a0
        tst.b   notA68000-vars(%a6)
        bne     finish
        lea     tMemoryEnd(%pc),%a0
        bsr     print
        move.l  memoryEnd-vars(%a6),%d0
        bsr     printLong
        bsr     newLine
        lea     tNoBusError(%pc),%a0
        tst.b   noBusError-vars(%a6)
        bne     finish

        lea     cases(%pc),%a3
        lea     results(%pc),%a4
        moveq   #kCases-1,%d6
5:      lea     texts(%pc),%a0
        adda.w  4(%a3),%a0
        bsr     print
        lea     tTrap(%pc),%a0
        cmp.w   #7,(%a4)
        beq     6f
        lea     tBusError(%pc),%a0
        bsr     print
        moveq   #7,%d0
        and.w   2(%a4),%d0
        bsr     printDigit
        lea     tFrame(%pc),%a0
        bsr     print
        moveq   #7-1,%d5
        lea     2(%a4),%a2
7:      move.w  (%a2)+,%d0
        bsr     printWord
        lea     tSpace(%pc),%a0
        bsr     print
        dbf     %d5,7b
        bra     8f
6:      bsr     print
8:      bsr     newLine
        addq.l  #6,%a3
        lea     16(%a4),%a4
        dbf     %d6,5b

        | Cases 2 and 3 (user) must have FC 2, case 4 (supervisor) FC 6, or no bus error if the graphics memory follows
        lea     results(%pc),%a4
        lea     tUnclear(%pc),%a0
        lea     16(%a4),%a2
        moveq   #2,%d1
        bsr     hasFc
        bne     finish
        lea     32(%a4),%a2
        bsr     hasFc
        bne     finish
        lea     48(%a4),%a2
        moveq   #6,%d1
        bsr     hasFc
        bne     finish
        | Case 1. The function code in the frame need not be the one that was on the bus (README.md): only the graphics
        | memory, which answers the supervisor and not the user, tells the latter
        lea     tNoBus(%pc),%a0
        cmp.l   #kMemoryLimit,memoryEnd-vars(%a6)
        bne     finish
        lea     tBus6(%pc),%a0
        cmp.w   #7,(%a4)
        beq     finish
        lea     tBus2(%pc),%a0
finish: bsr     print
        .word   kExit

| Z = 1 if the result at A2 is the one of function code D1: a bus error of an instruction fetch at the end of the memory
| with that code, or for code 6 the trap, if the graphics memory is there
hasFc:  move.l  memoryEnd-vars(%a6),%d2
        cmp.w   #7,(%a2)
        bne     1f
        cmp.l   #kMemoryLimit,%d2
        bne     9f
        cmp.w   #6,%d1
9:      rts
1:      cmp.w   #2,(%a2)
        bne     9b
        cmp.l   4(%a2),%d2
        bne     9b
        moveq   #7,%d0
        and.w   2(%a2),%d0
        cmp.w   %d1,%d0
        rts

| ---- experiments: result = vector and the frame. The handlers return to the caller of the experiment

tryMoveCcr:
        move.l  %sp,resume-vars(%a6)
        clr.w   result-vars(%a6)
        .word   0x42c0                          | MOVE CCR,D0
        rts

tryRead:
        move.l  %sp,resume-vars(%a6)
        clr.w   result-vars(%a6)
        tst.w   (%a5)
        rts

tryUserRead:
        move.l  %sp,resume-vars(%a6)
        clr.w   result-vars(%a6)
        pea     1f(%pc)
        move.w  #0x0700,-(%sp)
        rte
1:      tst.w   (%a5)
        illegal

| The instruction D0 in the last long word of the memory, a NOP after it, run with SR = D1
runCase:
        move.l  %sp,resume-vars(%a6)
        clr.w   result-vars(%a6)
        move.w  %d0,-4(%a5)
        move.w  #0x4e71,-2(%a5)
        pea     -4(%a5)
        move.w  %d1,-(%sp)
        rte

onBusError:
        move.w  #2,result-vars(%a6)
        bra     1f
onIllegal:
        move.w  #4,result-vars(%a6)
        bra     1f
onTrapv:
        move.w  #7,result-vars(%a6)
1:      lea     result+2(%pc),%a0               | the frame: 7 words of a bus error (a trap has 3)
        moveq   #7-1,%d0
2:      move.w  (%sp)+,(%a0)+
        dbf     %d0,2b
        movea.l resume-vars(%a6),%sp
        rts

| ---- output
print:  move.l  %a0,-(%sp)
        .word   kPrint
        addq.l  #4,%sp
        rts
newLine:
        lea     tNewLine(%pc),%a0
        bra     print
printLong:
        move.l  %d0,-(%sp)
        swap    %d0
        bsr     printWord
        move.l  (%sp)+,%d0
printWord:
        moveq   #4-1,%d4
1:      rol.w   #4,%d0
        move.w  %d0,-(%sp)
        and.w   #15,%d0
        bsr     printDigit
        move.w  (%sp)+,%d0
        dbf     %d4,1b
        rts
printDigit:
        lea     digit(%pc),%a0
        add.b   #'0',%d0
        cmp.b   #'9',%d0
        bls     1f
        addq.b  #7,%d0
1:      move.b  %d0,(%a0)
        bra     print

| instruction, SR, text
cases:  .word   0x4e76, 0x0702, t1-texts
        .word   0x4e76, 0x0700, t2-texts
        .word   0x4e71, 0x0702, t3-texts
        .word   0x4e76, 0x2702, t4-texts

texts:
t1:     .asciz  "1 TRAPV V=1 user       : "
t2:     .asciz  "2 TRAPV V=0 user       : "
t3:     .asciz  "3 NOP       user       : "
t4:     .asciz  "4 TRAPV V=1 supervisor : "
tTitle: .asciz  "TRAPVFC 1.1: function code of the prefetch of TRAPV\r\n"
tMemoryEnd:     .asciz "end of the main memory: $"
tBusError:      .asciz "bus error, FC="
tFrame:         .asciz "  frame "
tTrap:          .asciz "trap (no bus error)"
tSpace:         .asciz " "
tNewLine:       .asciz "\r\n"
tBus2:  .asciz  "Result: FC=2 (user program) on the bus: the graphics memory did not answer\r\n"
tBus6:  .asciz  "Result: FC=6 (supervisor program) on the bus: the graphics memory answered\r\n"
tNoBus: .asciz  "Result: the frame only. The FC on the bus needs 12 MB of main memory\r\n"
tUnclear:       .asciz "Result: unclear, the cases 2 to 4 are not as expected\r\n"
tNot68000:      .asciz "This is not an MC68000\r\n"
tNoBusError:    .asciz "No bus error after the main memory: not measurable here\r\n"
        .even
digit:  .byte   0, 0

        .even
vars:
oldSsp:         .long 0
memoryEnd:      .long 0
savedCode:      .long 0
resume:         .long 0
saved:          .long 0, 0, 0
result:         .space 16
results:        .space 16 * kCases
notA68000:      .byte 0
noBusError:     .byte 0
        .even
        .space  4096
stackTop:
