// Startup code and semihosting output for the bare-metal test on QEMU mps2-an385 (Cortex-M3).
#include <stdint.h>

#include "semihost.h"

extern "C" {
extern uint32_t __data_start[], __data_end[], __data_load[], __bss_start[], __bss_end[], __stack_top[];
typedef void (*InitFunc)();
extern InitFunc __init_array_start[], __init_array_end[];
void Reset_Handler();
void Fault_Handler();
}

int testMain();

namespace {

int semihost(int op, const void* arg) {
    register int r0 __asm__("r0") = op;
    register const void* r1 __asm__("r1") = arg;
    __asm__ volatile("bkpt 0xab" : "+r"(r0) : "r"(r1) : "memory");
    return r0;
}

const int SYS_WRITEC = 0x03;
const int SYS_WRITE0 = 0x04;
const int SYS_EXIT = 0x18;
const uintptr_t ADP_Stopped_ApplicationExit = 0x20026;   // QEMU exits with status 0
const uintptr_t ADP_Stopped_RunTimeErrorUnknown = 0x20023; // QEMU exits with status 1

} // namespace

void semihostPutc(char c) { semihost(SYS_WRITEC, &c); }
void semihostPuts(const char* s) { semihost(SYS_WRITE0, s); }

void semihostExit(bool ok) {
    semihost(SYS_EXIT, (const void*)(ok ? ADP_Stopped_ApplicationExit : ADP_Stopped_RunTimeErrorUnknown));
    for (;;) {
    }
}

extern "C" void Reset_Handler() {
    for (uint32_t *src = __data_load, *dst = __data_start; dst < __data_end;) *dst++ = *src++;
    for (uint32_t* dst = __bss_start; dst < __bss_end;) *dst++ = 0;
    for (InitFunc* f = __init_array_start; f < __init_array_end; f++) (*f)();
    semihostExit(testMain() == 0);
}

extern "C" void Fault_Handler() {
    semihostPuts("ARM fault\n");
    semihostExit(false);
}

// Initial SP, reset, NMI, HardFault, MemManage, BusFault, UsageFault
extern "C" __attribute__((section(".vectors"), used)) const void* const vectors[] = {
    __stack_top,
    (const void*)Reset_Handler,
    (const void*)Fault_Handler,
    (const void*)Fault_Handler,
    (const void*)Fault_Handler,
    (const void*)Fault_Handler,
    (const void*)Fault_Handler,
};
