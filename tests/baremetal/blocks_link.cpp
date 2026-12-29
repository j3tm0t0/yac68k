// A program with the MC68030 or the MC68060, for "make check-without-blocks": without WITH_BLOCKS it does not call
// setBlockMemory(), and must not have the code of the blocks of decoded instructions. Linked, not run.
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#endif

namespace {
struct Ram : m68k::Bus {
    uint16_t words[0x800];
    uint8_t read8(uint32_t a, int) override { return (uint8_t)(words[(a >> 1) & 0x7ff] >> (a & 1 ? 0 : 8)); }
    uint16_t read16(uint32_t a, int) override { return words[(a >> 1) & 0x7ff]; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t a, uint16_t v, int) override { words[(a >> 1) & 0x7ff] = v; }
};
Ram ram;
#ifdef WITH_BLOCKS
unsigned char memory[256 * 1024];
#endif
} // namespace

int testMain() {
    static m68k::Cpu cpu(&ram);
    bool ok = true;
#ifdef YAC68K_WITH_68030
    ok = cpu.setModel(m68k::Model::M68030) && ok;
#ifdef WITH_BLOCKS
    ok = cpu.setBlockMemory(memory, sizeof memory) && ok;
#endif
    cpu.reset();
    cpu.run(1000);
#endif
#ifdef YAC68K_WITH_68060
    static m68k::M68060Unit unit;
    ok = cpu.set68060(&unit, nullptr) && cpu.setModel(m68k::Model::M68LC060) && ok;
#ifdef WITH_BLOCKS
    ok = unit.setBlockMemory(memory, sizeof memory) && ok;
#endif
    cpu.reset();
    cpu.run(1000);
#endif
    return ok ? 0 : 1;
}
