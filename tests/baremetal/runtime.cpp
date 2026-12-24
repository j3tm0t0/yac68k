// The runtime pieces that a freestanding build of the core (and this test) needs, without a libc or libstdc++.
#include <stddef.h>

extern "C" {

// The compiler may emit calls to these for struct copies and zeroing. The volatile pointers keep the compiler from
// turning the loops into calls to memset / memcpy themselves.
void* memset(void* dst, int c, size_t n) {
    volatile unsigned char* d = (volatile unsigned char*)dst;
    while (n--) *d++ = (unsigned char)c;
    return dst;
}

void* memcpy(void* dst, const void* src, size_t n) {
    volatile unsigned char* d = (volatile unsigned char*)dst;
    const unsigned char* s = (const unsigned char*)src;
    while (n--) *d++ = *s++;
    return dst;
}

// What Clang calls to clear a large object, as the test's M68040Unit (run-time ABI for the Arm architecture)
void __aeabi_memclr(void* dst, size_t n) { memset(dst, 0, n); }
void __aeabi_memclr4(void* dst, size_t n) { memset(dst, 0, n); }
void __aeabi_memclr8(void* dst, size_t n) { memset(dst, 0, n); }

// m68k::Bus has pure virtual functions
void __cxa_pure_virtual() {
    for (;;) {
    }
}

// Registration of the destructors of the test's global objects (the Bus subclass has a non-trivial destructor):
// __aeabi_atexit from GCC, __cxa_atexit from Clang. Nothing exits here, so they are never run.
void* __dso_handle;
int __cxa_atexit(void (*)(void*), void*, void*) { return 0; }
int __aeabi_atexit(void*, void (*)(void*), void*) { return 0; }

// One-time initialization of a function-local static (the core's opcode table, built by the first Cpu constructor).
// ARM EABI: a 32-bit guard, bit 0 set once initialized. Single-threaded: nothing has to wait. With threads, these
// must lock; a toolchain's C++ runtime provides them. -fno-threadsafe-statics removes the calls.
int __cxa_guard_acquire(int* guard) { return (*guard & 1) ? 0 : 1; }
void __cxa_guard_release(int* guard) { *guard = 1; }

} // extern "C"

// m68k::Bus has a virtual destructor, so the deleting destructor of a Bus subclass refers to operator delete
// (never called here)
void operator delete(void*) noexcept {}
void operator delete(void*, size_t) noexcept {}
