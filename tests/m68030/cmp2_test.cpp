// CMP2 and CHK2 of the MC68030 against the results of a real one (cmp2_measured.h). CHK2 was not measured: it has to
// set the same flags, also in the SR that its exception stacks. The 68020 and the 68040
// leave N and V as they were.
#include <stdio.h>
#include <string.h>

#include "cmp2_measured.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#endif

namespace {

int gFails = 0;

class Ram : public m68k::Bus {
public:
    uint8_t ram[0x10000];
    Ram() { memset(ram, 0, sizeof ram); }
    uint8_t read8(uint32_t addr, int) override { return ram[addr & 0xffff]; }
    uint16_t read16(uint32_t addr, int) override {
        return (uint16_t)(ram[addr & 0xffff] << 8 | ram[(addr + 1) & 0xffff]);
    }
    void write8(uint32_t addr, uint8_t v, int) override { ram[addr & 0xffff] = v; }
    void write16(uint32_t addr, uint16_t v, int) override {
        ram[addr & 0xffff] = (uint8_t)(v >> 8);
        ram[(addr + 1) & 0xffff] = (uint8_t)v;
    }
    void put(uint32_t addr, int bytes, uint32_t v) {
        for (int i = bytes - 1; i >= 0; i--, v >>= 8) ram[addr + (uint32_t)i] = (uint8_t)v;
    }
};

const uint32_t CODE = 0x1000, BOUNDS = 0x2000, STACK = 0x8000, HANDLER = 0x3000;

// The CCR after CMP2 or CHK2 (A0),D1 or A1. CHK2 has to trap if C is set (in the stacked SR), and nothing else traps:
// -1 if not
int run(Ram& bus, m68k::Cpu& cpu, const cmp2_measured::Table& t, bool chk2, uint32_t lo, uint32_t hi, uint32_t v,
        uint16_t ccr) {
    const int bytes = 1 << t.size;
    bus.put(CODE, 2, 0x00d0u | (uint32_t)t.size << 9);
    bus.put(CODE + 2, 2, 0x1000u | (t.address ? 0x8000u : 0u) | (chk2 ? 0x0800u : 0u));
    bus.put(BOUNDS, bytes, lo);
    bus.put(BOUNDS + (uint32_t)bytes, bytes, hi);
    m68k::Registers r = m68k::Registers();
    r.a[0] = BOUNDS;
    if (t.address) {
        r.a[1] = v;
        if (t.extend && t.size == 0) r.a[1] = (uint32_t)(int32_t)(int8_t)v;
        if (t.extend && t.size == 1) r.a[1] = (uint32_t)(int32_t)(int16_t)v;
    } else {
        r.d[1] = 0xa5a5a5a5;
        if (t.size == 0) r.d[1] = (r.d[1] & ~0xffu) | v;
        if (t.size == 1) r.d[1] = (r.d[1] & ~0xffffu) | v;
        if (t.size == 2) r.d[1] = v;
    }
    r.ssp = STACK;
    r.sr = (uint16_t)(0x2000 | ccr);
    r.pc = CODE;
    r.prefetch[0] = bus.read16(CODE, 6);
    r.prefetch[1] = bus.read16(CODE + 2, 6);
    cpu.setRegisters(r);
    cpu.step();
    cpu.getRegisters(r);
    if (r.pc == HANDLER) {
        const int sr = bus.read16(r.ssp, 5);
        return chk2 && (sr & 1) ? sr & 0x1f : -1;
    }
    return r.pc == CODE + 4 && !(chk2 && (r.sr & 1)) ? r.sr & 0x1f : -1;
}

void check(m68k::Model model, const char* name, bool chk2) {
    static Ram bus;
    m68k::Cpu cpu(&bus);
    const bool sets = model == m68k::Model::M68030 || model == m68k::Model::M68EC030;
    if (!sets && !m68k::Cpu::modelAvailable(model)) {
        printf("  %s: skipped, not in this build\n", name);
        return;
    }
#ifdef YAC68K_WITH_68040
    static m68k::M68040Unit unit;
    if (model == m68k::Model::M68LC040) cpu.set68040(&unit, nullptr);
#endif
    if (!cpu.setModel(model)) {
        printf("  %s: FAIL: setModel() refused\n", name);
        gFails++;
        return;
    }
    bus.put(4, 4, CODE);
    bus.put(6 * 4, 4, HANDLER);
    cpu.reset();
    int wrong = 0;
    for (const auto& t : cmp2_measured::kTables) {
        for (int row = 0; row < 36; row++) {
            for (int i = 0; i < 11; i++) {
                const uint32_t lo = cmp2_measured::kBounds[t.size][row / 6];
                const uint32_t hi = cmp2_measured::kBounds[t.size][row % 6];
                const uint32_t v = cmp2_measured::kValues[t.size][i];
                const char digit = t.rows[row][i];
                const int measured = digit <= '9' ? digit - '0' : digit - 'a' + 10;
                for (int before = 0; before < 0x20; before += 0x1f) {
                    const int want = (before & 0x10) | (sets ? measured : (measured & 5) | (before & 0xa));
                    const int got = run(bus, cpu, t, chk2, lo, hi, v, (uint16_t)before);
                    if (got == want || wrong++ >= 5) continue;
                    printf("  %s %s.%c %s, bounds %x %x, value %x, CCR %02x before: got %x, want %x\n",
                           name, chk2 ? "CHK2" : "CMP2", "BWL"[t.size], t.address ? "An" : "Dn", (unsigned)lo,
                           (unsigned)hi, (unsigned)v, (unsigned)before, (unsigned)got, (unsigned)want);
                }
            }
        }
    }
    gFails += wrong;
}

} // namespace

int main() {
    for (int chk2 = 0; chk2 < 2; chk2++) {
        check(m68k::Model::M68030, "68030", chk2 != 0);
        check(m68k::Model::M68EC030, "68EC030", chk2 != 0);
        check(m68k::Model::M68020, "68020", chk2 != 0);
        check(m68k::Model::M68LC040, "68LC040", chk2 != 0);
    }
    printf("%d failures\n", gFails);
    return gFails ? 1 : 0;
}
