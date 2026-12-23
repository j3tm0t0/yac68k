// setjmp / longjmp for the bare-metal test (ARMv7-M, Thumb-2, soft float), given to the core with
// -DYAC68K_SETJMP_HEADER='"baremetal_setjmp.h"'. Implemented in setjmp.S.
#pragma once

// r4-r11, sp, lr (no floating-point registers: the test is built with -mfloat-abi=soft)
typedef int jmp_buf[10];

#ifdef __cplusplus
extern "C" {
#endif
int setjmp(jmp_buf env) __attribute__((returns_twice));
void longjmp(jmp_buf env, int value) __attribute__((noreturn));
#ifdef __cplusplus
}
#endif
