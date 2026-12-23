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

} // extern "C"

// m68k::Bus has a virtual destructor, so the deleting destructor of a Bus subclass refers to operator delete
// (never called here)
void operator delete(void*) noexcept {}
void operator delete(void*, size_t) noexcept {}
