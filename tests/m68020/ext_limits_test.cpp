// Limits of the extension block API (M10.2b), added by the implementer to close the coverage gaps that
// tests/m68020/ext_test.cpp leaves: arguments out of range for extensionSize() and setExtension(), memory larger than
// 127 detail blocks, and an empty range for setPageClass(). Written from the public comments of include/yac68k/m68k.h.
#include <stdio.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK(cond)                                                                                                   \
    do {                                                                                                              \
        if (!(cond)) {                                                                                                \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                    \
            failures++;                                                                                               \
        }                                                                                                             \
    } while (0)

struct NullBus : m68k::Bus {
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t, int) override { return 0; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t, uint16_t, int) override {}
};

const size_t ONE_BLOCK = m68k::Cpu::extensionSize(1) - m68k::Cpu::extensionSize(0);
// Room for 130 detail blocks: the Cpu uses 127 of them
alignas(void*) unsigned char big[m68k::Cpu::extensionSize(127) + 3 * ONE_BLOCK];

} // namespace

int main() {
    NullBus bus;
    m68k::Cpu cpu(&bus);
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: the library is built without the 68020\n");
        return 1;
    }
    // extensionSize(): 0 outside 0 to 127 (a volatile argument, so that it runs and is not folded)
    volatile int n = -1;
    CHECK(m68k::Cpu::extensionSize(n) == 0);
    n = 128;
    CHECK(m68k::Cpu::extensionSize(n) == 0);
    n = 127;
    CHECK(m68k::Cpu::extensionSize(n) == m68k::Cpu::extensionSize(127));

    // setExtension(nullptr, size): only size 0 removes the block
    CHECK(!cpu.setExtension(nullptr, 1));
    CHECK(cpu.setExtension(nullptr, 0));

    // More memory than 127 blocks: 127 areas get a detail block, the 128th does not
    CHECK(cpu.setExtension(big, sizeof big));
    int taken = 0;
    for (uint32_t area = 1; area <= 128; area++)
        if (cpu.setPageClass(area * 256, 1, 1)) taken++;
    CHECK(taken == 127);
    CHECK(!cpu.setPageClass(129 * 256, 1, 1));

    // An empty range is accepted and takes no block, even with none left
    CHECK(cpu.setPageClass(200 * 256, 0, 1));
    CHECK(cpu.setExtension(big, m68k::Cpu::extensionSize(0)));
    CHECK(cpu.setPageClass(300, 0, 2));
    CHECK(!cpu.setPageClass(1 * 256, 1, 1)); // no detail block in this memory

    printf("%s (%d failures)\n", failures ? "FAIL" : "ok", failures);
    return failures != 0;
}
