// BusClass::burstRead and burstWrite: the wait states of the second to fourth long word of a line, on the 68060 and, if it
// is in the library, on the 68040. Each program takes as many clocks more than without wait states as its bus cycles
// have. The 68030: tests/m68030/dcache_test.cpp. The 68060 with memory for decoded instructions: blocks_test.cpp
#include <stdio.h>
#include <string.h>

#include "yac68k/m68060.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#endif

using m68k::BusClass;
using m68k::Model;

namespace {

int failures = 0;

// $00000: code, $10000: data, which has the bus class of the test, or code there
struct Memory : public m68k::Bus {
    uint8_t ram[0x20000];
    uint8_t read8(uint32_t a, int) override { return ram[a & 0x1ffff]; }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)(ram[a & 0x1ffff] << 8 | ram[(a + 1) & 0x1ffff]); }
    void write8(uint32_t a, uint8_t v, int) override { ram[a & 0x1ffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        ram[a & 0x1ffff] = (uint8_t)(v >> 8);
        ram[(a + 1) & 0x1ffff] = (uint8_t)v;
    }
};

const uint32_t CODE = 0x1000, DATA = 0x10000;
const uint32_t COPYBACK = 0x00ffc020; // a transparent translation register for all addresses

struct Program {
    const char* name;
    bool caches;
    uint16_t before[4], timed[4]; // NOPs at the end, which wait for the bus
    int reads, moreReads, writes, moreWrites; // the bus cycles of timed: first ones and further ones of a line
};
const uint16_t NOP = 0x4e71;
const Program programs[] = {
    {"MOVE.L (A0),D0", false, {NOP, NOP, NOP, NOP}, {0x2010, NOP, NOP, NOP}, 1, 0, 0, 0},
    {"MOVE.L D1,(A0)", false, {NOP, NOP, NOP, NOP}, {0x2081, NOP, NOP, NOP}, 0, 0, 1, 0},
    {"MOVE16 (A0)+,(A1)+", false, {NOP, NOP, NOP, NOP}, {0xf620, 0x9000, NOP, NOP}, 1, 3, 1, 3},
    {"MOVE.L (A0),D0, a line read", true, {NOP, NOP, NOP, NOP}, {0x2010, NOP, NOP, NOP}, 1, 3, 0, 0},
    {"CPUSHL (A2) of a dirty line", true, {0x20c1, 0x20c1, 0x20c1, 0x20c1}, {0xf46a, NOP, NOP, NOP}, 0, 0, 1, 3},
    {"JMP (A0), a line of instructions", true, {NOP, NOP, NOP, NOP}, {0x4ed0, NOP, NOP, NOP}, 1, 3, 0, 0},
};

bool start(m68k::Cpu& cpu, Model model) {
    static m68k::M68060Unit unit60;
#ifdef YAC68K_WITH_68040
    static m68k::M68040Unit unit40;
    if (model == Model::M68LC040) {
        if (!cpu.set68040(&unit40, nullptr) || !cpu.setModel(model)) return false;
        m68k::Mmu040Registers mmu = m68k::Mmu040Registers();
        mmu.dtt0 = COPYBACK;
        return cpu.setMmu040Registers(mmu);
    }
#endif
    if (!cpu.set68060(&unit60, nullptr) || !cpu.setModel(model)) return false;
    m68k::Mmu060Registers mmu = m68k::Mmu060Registers();
    mmu.dtt0 = COPYBACK;
    return cpu.setMmu060Registers(mmu);
}

// The clocks of p.timed
uint64_t clocks(Model model, const Program& p, const BusClass& c) {
    static Memory memory;
    alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
    memset(memory.ram, 0, sizeof memory.ram);
    uint32_t a = CODE;
    for (uint16_t w : p.before) memory.write16(a, w, 0), a += 2;
    for (uint16_t w : p.timed) memory.write16(a, w, 0), a += 2;
    for (uint32_t i = 0; i < 8; i++) memory.write16(DATA + 2 * i, NOP, 0); // for JMP
    m68k::Cpu cpu(&memory);
    m68k::ControlRegisters control;
    bool ok = start(cpu, model) && cpu.setExtension(extension, sizeof extension);
    cpu.getControlRegisters(control);
    control.cacr = p.caches ? 0x80008000u : 0;
    ok = ok && cpu.setControlRegisters(control) && cpu.setBusClass(1, c) && cpu.setPageClass(DATA >> 16, 1, 1);
    m68k::Registers r = m68k::Registers();
    r.sr = 0x2700;
    r.ssp = 0x800;
    r.pc = CODE;
    r.a[0] = DATA;
    r.a[1] = DATA + 0x100;
    r.a[2] = DATA;
    r.prefetch[0] = p.before[0];
    r.prefetch[1] = p.before[1];
    cpu.setRegisters(r);
    for (int i = 0; i < 4; i++) cpu.step();
    const uint64_t from = cpu.cycles();
    for (int i = 0; i < (p.timed[0] == 0xf620 ? 3 : 4); i++) cpu.step();
    if (!ok || cpu.halted()) {
        printf("FAIL %s: the start\n", p.name);
        failures++;
    }
    return cpu.cycles() - from;
}

void test(Model model, const char* name) {
    static const uint8_t SAME = BusClass::SAME_WAITS;
    static const struct { uint8_t read, moreReads, write, moreWrites; } waits[] = {
        {5, SAME, 7, SAME}, {5, 1, 7, 2}, {12, 0, 9, 0}, {4, 20, 3, 30}, {0, 6, 0, 4}, {254, 254, 254, 254}, {255, SAME, 255, SAME}};
    for (const Program& p : programs) {
        const uint64_t none = clocks(model, p, BusClass());
        for (const auto& w : waits) {
            BusClass c;
            c.waits.read32 = w.read;
            c.waits.write32 = w.write;
            c.burstRead = w.moreReads;
            c.burstWrite = w.moreWrites;
            const int read = w.moreReads == SAME ? w.read : w.moreReads, write = w.moreWrites == SAME ? w.write : w.moreWrites;
            // Without wait states the push of the 68040 is done 3 clocks before the NOP could go on
            const int beside = model == Model::M68LC040 && p.moreWrites && p.caches ? 3 : 0;
            const int want = p.reads * w.read + p.moreReads * read + p.writes * w.write + p.moreWrites * write - beside;
            const int got = (int)(clocks(model, p, c) - none);
            if (got == want) continue;
            printf("FAIL %s, %s, waits %d %d %d %d: %d clocks more, expected %d\n", name, p.name, w.read, read, w.write, write,
                   got, want);
            failures++;
        }
    }
}

} // namespace

int main() {
    const uint8_t* volatile same = &BusClass::SAME_WAITS; // (C++11: it needs a definition)
    if (*same != BusClass().burstRead || *same != BusClass().burstWrite) failures++;
    test(Model::M68LC060, "68LC060");
#ifdef YAC68K_WITH_68040
    test(Model::M68LC040, "68LC040");
#endif
    printf("burst wait states: %s\n", failures ? "FAIL" : "PASS");
    return failures ? 1 : 0;
}
