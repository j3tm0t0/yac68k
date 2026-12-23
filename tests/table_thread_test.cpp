// Several threads construct the first Cpu of the process at the same time. The opcode table is built by the first
// constructor; the others must wait for it, not build it again or use it half built. Each thread then runs the same
// short program, and the table must give, for every opcode, the handler that decode() gives.
//
// Its own executable, so that no Cpu exists before the threads start. Run it with ThreadSanitizer to check for data
// races (docs/testing.md).
#include <stdio.h>
#include <string.h>

#include <atomic>
#include <thread>
#include <vector>

#include "m68k_core.h" // src/: the opcode table
#include "yac68k/m68k.h"

namespace {

const int kThreads = 8;

struct Mem : m68k::Bus {
    uint8_t m[0x1000];
    Mem() {
        memset(m, 0, sizeof m);
        w16(0, 0x0000); // SSP $00000800
        w16(2, 0x0800);
        w16(4, 0x0000); // PC $00000400
        w16(6, 0x0400);
        // moveq #0,d0; loop: addq.l #3,d0; bra.s loop
        w16(0x400, 0x7000);
        w16(0x402, 0x5680);
        w16(0x404, 0x60fc);
    }
    void w16(uint32_t a, uint16_t v) {
        m[a] = (uint8_t)(v >> 8);
        m[a + 1] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int) override { return m[a & 0xfff]; }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)(m[a & 0xfff] << 8 | m[(a + 1) & 0xfff]); }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xfff] = v; }
    void write16(uint32_t a, uint16_t v, int) override { w16(a & 0xfff, v); }
};

std::atomic<int> ready(0);
std::atomic<bool> go(false);

void run(uint32_t* d0, uint64_t* cycles) {
    Mem mem;
    ready++;
    while (!go) {
    }
    m68k::Cpu cpu(&mem); // all threads construct their first Cpu at about the same time
    cpu.reset();
    cpu.run(1000);
    m68k::Registers r;
    cpu.getRegisters(r);
    *d0 = r.d[0];
    *cycles = cpu.cycles();
}

} // namespace

int main() {
    std::vector<std::thread> threads;
    uint32_t d0[kThreads];
    uint64_t cycles[kThreads];
    for (int i = 0; i < kThreads; i++) threads.emplace_back(run, &d0[i], &cycles[i]);
    while (ready < kThreads) {
    }
    go = true;
    for (auto& t : threads) t.join();

    int failures = 0;
    for (int i = 1; i < kThreads; i++) {
        if (d0[i] != d0[0] || cycles[i] != cycles[0]) {
            printf("  thread %d: d0 %08x, %llu cycles; thread 0: d0 %08x, %llu cycles\n", i, d0[i],
                   (unsigned long long)cycles[i], d0[0], (unsigned long long)cycles[0]);
            failures++;
        }
    }
    if (d0[0] == 0) {
        printf("  the program did not run\n");
        failures++;
    }
    typedef m68k::detail::Table68000 T;
    for (int op = 0; op < 65536; op++) {
        if (T::index()[op] >= T::count() || T::handlers()[T::index()[op]] != T::decode((uint16_t)op)) {
            printf("  opcode %04x: the table does not give the handler that decode() gives\n", op);
            failures++;
        }
    }
    printf(failures ? "FAILED (%d failures)\n" : "PASSED (%d failures)\n", failures);
    return failures ? 1 : 0;
}
