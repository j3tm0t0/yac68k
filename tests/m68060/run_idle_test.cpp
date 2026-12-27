// run(n) and step() after step() give the same on every model with a CPU that is stopped or halted much of the time:
// STOP with several masks, interrupt levels that change between the calls, a double fault, a STOP whose next fetch
// fails, the wrap of the counter; the 68060 also with memory for decoded instructions.
#include <stdio.h>
#include <string.h>

#include <new>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#endif

namespace {

using m68k::Model;

const uint32_t CODE = 0x1000, HANDLERS = 0x4000, SSP = 0x8000;
const uint32_t CACHES = 0xa0808000;

// 64 KB; the next 64 KB are a bus error, then the same again
struct Mem : m68k::Bus {
    uint8_t m[0x10000];
    m68k::Cpu* cpu = nullptr;
    void check(uint32_t a, bool write, int fc) {
        if (a & 0x10000) cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        check(a, false, fc);
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        check(a, false, fc);
        return get(a);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        check(a, true, fc);
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        check(a, true, fc);
        put(a, v);
    }
    uint16_t get(uint32_t a) const { return (uint16_t)(m[a & 0xffff] << 8 | m[(a + 1) & 0xffff]); }
    void put(uint32_t a, uint32_t v) { m[a & 0xffff] = (uint8_t)(v >> 8), m[(a + 1) & 0xffff] = (uint8_t)v; }
    void putLong(uint32_t a, uint32_t v) { put(a, v >> 16), put(a + 2, v); }
};

struct Machine {
    Mem mem;
    alignas(m68k::Cpu) unsigned char room[sizeof(m68k::Cpu)];
    m68k::M68060Unit unit060;
    m68k::M68060Fpu fpu060;
#ifdef YAC68K_WITH_68040
    m68k::M68040Unit unit040;
#endif
    m68k::Cpu& cpu() { return *mem.cpu; }
};
Machine machines[2];
alignas(16) char blocks[1 << 20];

struct Kind {
    const char* name;
    Model model;
    bool caches, memory;
};
const Kind kinds[] = {
    {"68000", Model::M68000, false, false},
#ifdef YAC68K_WITH_68010
    {"68010", Model::M68010, false, false},
#endif
#ifdef YAC68K_WITH_68020
    {"68020", Model::M68020, false, false},
#endif
#ifdef YAC68K_WITH_68030
    {"68030", Model::M68030, false, false},
#endif
#ifdef YAC68K_WITH_68040
    {"68LC040", Model::M68LC040, false, false},
#endif
    {"68060", Model::M68060, false, false},
    {"68060 with caches", Model::M68060, true, false},
    {"68060 with caches and memory for decoded instructions", Model::M68060, true, true},
};

enum Case { MASK_0, MASK_3, MASK_7, HALTED, NO_FETCH, CASES }; // NO_FETCH: what follows the STOP is a bus error

bool start(Machine& t, const Kind& kind, int which, bool memory, bool wrap, uint32_t seed) {
    Mem& mem = t.mem;
    for (uint32_t a = 0; a < 0x10000; a += 2) mem.put(a, 0x4e71); // nop
    mem.putLong(0, SSP), mem.putLong(4, CODE);
    for (uint32_t v = 2; v < 256; v++) {
        const uint32_t at = HANDLERS + 0x10 * v;
        mem.putLong(4 * v, at);
        if (v > 24 && v < 32)
            mem.put(v & 1 ? at : at + 2, 0x4e73); // rte
        else
            mem.put(at, 0x4ef8), mem.put(at + 2, CODE); // jmp CODE
    }
    static const uint16_t sr[CASES] = {0x2000, 0x2300, 0x2700, 0x2000, 0x2000};
    mem.put(CODE + 4, 0x4e72), mem.put(CODE + 6, sr[which]); // stop
    mem.put(CODE + 12, 0x4ef8), mem.put(CODE + 14, CODE);    // jmp CODE
    if (which == NO_FETCH) mem.put(0xfffc, 0x4e72), mem.put(0xfffe, 0x2000);

    mem.cpu = new (t.room) m68k::Cpu(&mem);
    m68k::Cpu& cpu = t.cpu();
    bool ok = true;
#ifdef YAC68K_WITH_68040
    if (kind.model == Model::M68LC040) ok = cpu.set68040(&t.unit040, nullptr);
#endif
    if (kind.model == Model::M68060) {
        new (&t.unit060) m68k::M68060Unit;
        ok = t.unit060.setBlockMemory(memory ? blocks : nullptr, memory ? sizeof blocks : 0) &&
             cpu.set68060(&t.unit060, &t.fpu060);
    }
    ok = cpu.setModel(kind.model) && ok;
    if (kind.caches) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = CACHES;
        ok = cpu.setFastPage32(false, 0, mem.m, mem.m) && cpu.setFastPage32(true, 0, mem.m, mem.m) &&
             cpu.setControlRegisters(c) && ok;
    }
    m68k::Registers r = m68k::Registers();
    r.usp = 0x7000, r.ssp = SSP, r.sr = 0x2700;
    r.pc = which == NO_FETCH ? 0xfff8 : CODE;
    if (which == HALTED) r.ssp = 0x11000, r.pc = CODE + 1; // an address error whose frame cannot be written
    r.prefetch[0] = mem.get(r.pc), r.prefetch[1] = mem.get(r.pc + 2);
    cpu.setRegisters(r);
    if (wrap) cpu.setCycles(~(uint64_t)0 - 40 - 7 * seed);
    return ok;
}

uint32_t state;
uint32_t below(uint32_t n) {
    state = state * 1664525u + 1013904223u;
    return (state >> 12) % n;
}

bool test(const Kind& kind, int which, bool wrap, uint32_t seed) {
    if (!start(machines[0], kind, which, kind.memory, wrap, seed) || !start(machines[1], kind, which, false, wrap, seed)) {
        printf("%s: cannot be set up\n", kind.name);
        return false;
    }
    m68k::Cpu &a = machines[0].cpu(), &b = machines[1].cpu();
    state = 77 * seed + (uint32_t)which;
    for (int i = 0; i < 100; i++) {
        if (below(3) == 0) {
            static const int levels[] = {0, 0, 0, 1, 3, 5, 6, 7};
            const int level = levels[below(8)];
            a.setIPL(level), b.setIPL(level);
        }
        const uint32_t pick = below(20);
        const uint32_t n = 1 + below(pick == 0 ? 5000 : pick < 5 ? 4 : 40);
        const uint64_t from = b.cycles();
        const int64_t used = a.run(n);
        while (b.cycles() - from < n) b.step();
        m68k::CpuState s[2];
        memset(s, 0, sizeof s); // (memcmp() compares the gaps too)
        a.saveState(s[0]), b.saveState(s[1]);
        if ((uint64_t)used != b.cycles() - from || memcmp(&s[0], &s[1], sizeof s[0])) {
            printf("%s, case %d, wrap %d, seed %u, call %d: run(%u) differs from step(): %lld and %llu clocks\n", kind.name, which,
                   wrap, (unsigned)seed, i, (unsigned)n, (long long)used, (unsigned long long)(b.cycles() - from));
            return false;
        }
    }
    if (a.halted() == (which == HALTED)) return true;
    printf("%s, case %d: halted() is %d\n", kind.name, which, a.halted());
    return false;
}

// A state in which the 68060 is stopped and holds back an interrupt for one step: the time until that is 4 clocks, not
// all that is left
bool heldInterrupt(const Kind& kind) {
    bool ok = true;
    for (int k = 0; k < 2; k++) {
        ok = start(machines[k], kind, MASK_0, kind.memory && !k, false, 0) && ok;
        m68k::Cpu& cpu = machines[k].cpu();
        while (!cpu.stopped()) cpu.step();
        m68k::CpuState s;
        cpu.saveState(s);
        s.interruptHeld = true;
        ok = cpu.loadState(s) && ok;
        cpu.setIPL(4);
    }
    m68k::Cpu &a = machines[0].cpu(), &b = machines[1].cpu();
    const uint64_t from = b.cycles();
    const int64_t used = a.run(1000);
    while (b.cycles() - from < 1000) b.step();
    ok = ok && (uint64_t)used == b.cycles() - from && a.pc() == b.pc() && a.cycles() == b.cycles();
    if (!ok) printf("%s: an interrupt that is held back while stopped\n", kind.name);
    return ok;
}

} // namespace

int main() {
    int failures = 0;
    for (const Kind& kind : kinds)
        for (int which = 0; which < CASES; which++)
            for (uint32_t seed = 0; seed < 40; seed++) failures += !test(kind, which, seed & 1, seed);
    for (const Kind& kind : kinds)
        if (kind.model == Model::M68060) failures += !heldInterrupt(kind);
    printf("run() of a stopped or halted CPU: %s\n", failures ? "FAIL" : "PASS");
    return failures != 0;
}
