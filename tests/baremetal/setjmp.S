@ setjmp / longjmp for ARMv7-M (Thumb-2), soft float: saves the callee-saved registers r4-r11, sp and lr.
    .syntax unified
    .thumb
    .text

    .global setjmp
    .type setjmp, %function
    .thumb_func
setjmp:
    mov     r12, sp
    stmia   r0, {r4-r11, r12, lr}
    movs    r0, #0
    bx      lr
    .size setjmp, . - setjmp

    .global longjmp
    .type longjmp, %function
    .thumb_func
longjmp:
    ldmia   r0, {r4-r11, r12, lr}
    mov     sp, r12
    movs    r0, r1
    it      eq
    moveq   r0, #1          @ longjmp(env, 0) returns 1 from setjmp
    bx      lr
    .size longjmp, . - longjmp
