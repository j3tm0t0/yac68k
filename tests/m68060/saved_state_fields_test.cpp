// MC68060, MC68LC060 and MC68EC060: Mmu060State, Cache060State and Fpu060State field by field: which values the load
// functions accept, that a refused state changes nothing and an accepted one is saved again as it was, and that a load
// alone brings back everything. The programs that are saved and loaded after each step are in saved_state_test.cpp.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond) && ++failures <= 20) {                                                                            \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                               \
            printf(__VA_ARGS__);                                                                                      \
            printf("\n");                                                                                             \
        }                                                                                                             \
    } while (0)

const uint32_t CODE = 0x1000, STACK = 0x8000, DATA = 0x40000000, PHYSICAL = 0x5000;

class Memory : public m68k::Bus {
public:
    uint8_t bytes[0x10000] = {};
    m68k::Cpu* cpu = nullptr;
    uint32_t fail = 1; // an access to it is a bus error
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | bytes[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) bytes[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    uint32_t in(uint32_t a, int n, int fc) {
        if (a == fail) cpu->busError(a, false, fc);
        return get(a, n);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int) override { put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { put(a, 4, v); }
};

using m68k::Model;

struct Machine {
    Memory memory;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Cpu cpu;
    explicit Machine(Model model) : cpu(&memory) {
        memory.cpu = &cpu;
        memory.put(0, 4, STACK);
        memory.put(4, 4, CODE);
        for (uint32_t a = CODE; a < CODE + 0x100; a += 2) memory.put(a, 2, 0x4e71);
        CHECK(cpu.set68060(&unit, model == Model::M68060 ? &fpu : nullptr) && cpu.setModel(model), "model %d", (int)model);
        cpu.reset();
    }
};

// The names of save and load
bool save(Machine& m, m68k::Mmu060State& s) { return m.cpu.saveMmu060State(s); }
bool load(Machine& m, const m68k::Mmu060State& s) { return m.cpu.loadMmu060State(s); }
bool save(Machine& m, m68k::Cache060State& s) { return m.cpu.saveCache060State(s); }
bool load(Machine& m, const m68k::Cache060State& s) { return m.cpu.loadCache060State(s); }
bool save(Machine& m, m68k::Fpu060State& s) { return m.fpu.saveState(s), true; }
bool load(Machine& m, const m68k::Fpu060State& s) { return m.fpu.loadState(s); }

template <class STATE> void clear(STATE& s) { memset(static_cast<void*>(&s), 0, sizeof s); }

// Loads s, whose padding is 0
template <class STATE> void expect(Machine& m, const STATE& s, bool accepted, const char* what) {
    static STATE before, after;
    clear(before), clear(after);
    CHECK(save(m, before), "%s: save", what);
    CHECK(load(m, s) == accepted, "%s: %s", what, accepted ? "refused" : "accepted");
    CHECK(save(m, after) && !memcmp(&after, accepted ? &s : &before, sizeof s), "%s: another state after it", what);
    CHECK(load(m, before), "%s: the state from before", what);
}

#define EXPECT(base, accepted, ...)                                                                                   \
    do {                                                                                                              \
        auto s = base;                                                                                                \
        __VA_ARGS__;                                                                                                  \
        expect(m, s, accepted, #__VA_ARGS__);                                                                         \
    } while (0)

// The MC68EC060 has no paged translation: it refuses each entry and counter
void testMmu(Model model) {
    const bool pages = model != Model::M68EC060;
    Machine m(model);
    m68k::Mmu060State s0;
    clear(s0);
    CHECK(save(m, s0), "saveMmu060State()");
    EXPECT(s0, true, (void)s);
    EXPECT(s0, false, s.version = 0);
    EXPECT(s0, false, s.version = m68k::Mmu060State::VERSION + 1);
    for (Model other : {Model::M68040, Model::M68060, Model::M68LC060, Model::M68EC060})
        EXPECT(s0, other == model, s.model = other);
    EXPECT(s0, true, s.registers.tc = 0xfffe);
    EXPECT(s0, false, s.registers.tc = 1);
    EXPECT(s0, true, s.registers.urp = 0xfffffe00);
    EXPECT(s0, false, s.registers.srp = 0x100);
    EXPECT(s0, true, s.registers.dtt1 = 0xffffe364);
    EXPECT(s0, false, s.registers.itt0 = 0x10);
    EXPECT(s0, true, s.control.buscr = 0xf0000000);
    EXPECT(s0, false, s.control.buscr = 0x08000000);
    EXPECT(s0, true, s.control.pcr |= 0x83);
    EXPECT(s0, false, s.control.pcr |= 4);
    EXPECT(s0, false, s.control.pcr ^= 0x100); // another revision
    EXPECT(s0, false, s.control.pcr = 0);
    EXPECT(s0, false, s.control.pcr ^= 0x10000); // $0430 or $0431: the identification of another model
    EXPECT(s0, pages, s.data.counter = 3);
    EXPECT(s0, false, s.inst.counter = 4);
    // Entries: tag (with V in bit 0 and FC2 in bit 1) and data (with R in bit 0)
    EXPECT(s0, pages, s.data.tag[21] = 0x12345003; s.data.data[21] = 0x000457f5);
    EXPECT(s0, false, s.data.tag[21] = 0x12345003; s.data.data[21] = 0x000457f4);  // R = 0: a failed search
    EXPECT(s0, false, s.data.tag[21] = 0x12345003; s.data.data[21] = 0x00045fff);  // B, U, T
    EXPECT(s0, false, s.data.tag[21] = 0x12345007; s.data.data[21] = 0x00045001);
    EXPECT(s0, pages, s.data.tag[21] = 0x12345001; s.data.data[21] = 0x00045001);
    EXPECT(s0, false, s.data.tag[21] = 0x12345001; s.data.data[21] = 0x00045081);  // S, but of a user access
    EXPECT(s0, pages, s.data.tag[21] = 0x1234d001; s.data.data[21] = 0x00045001);   // $D, in set 5 with FOTC
    EXPECT(s0, false, s.data.tag[21] = 0x12344001; s.data.data[21] = 0x00045001);  // neither $4 nor $A
    EXPECT(s0, pages, s.inst.tag[21] = 0x1234a001; s.inst.data[21] = 0x00044001);   // 8 Kbytes
    EXPECT(s0, pages, s.inst.tag[21] = 0x1235a001; s.inst.data[21] = 0x00044001);   // 8 Kbytes, $D
    EXPECT(s0, false, s.inst.tag[21] = 0x1234a001; s.inst.data[21] = 0x00045001);  // not a page of 8 Kbytes
    EXPECT(s0, pages, s.inst.tag[53] = 0x1234d001; s.inst.data[53] = 0x00044001);
    EXPECT(s0, false, s.inst.tag[53] = 0x12345001; s.inst.data[53] = 0x00045001);  // set 13 has no address with $5
    EXPECT(s0, false, s.data.tag[20] = s.data.tag[23] = 0x12345001; s.data.data[20] = s.data.data[23] = 0x00045001);
    EXPECT(s0, pages, s.data.tag[20] = 0x12345001; s.data.tag[23] = 0x12345003; s.data.data[20] = s.data.data[23] = 1);

    // What is in an entry that is not valid does not count
    m68k::Mmu060State s = s0;
    s.data.data[5] = 0xffffffff;
    s.data.tag[5] = 0xfffffffe;
    m68k::Mmu060State again;
    clear(again);
    CHECK(load(m, s) && save(m, again) && !memcmp(&again, &s0, sizeof s0), "an entry that is not valid");

    // Why a fetch failed: only with CpuState::failedFetch, and of its kind
    EXPECT(s0, false, s.fetchFault = 0x200);
    m68k::CpuState cpu;
    for (int atc = 0; atc < 2; atc++) {
        m.cpu.saveState(cpu);
        cpu.failedFetch = CODE | 3; // of the opcode at the PC, in supervisor mode
        cpu.failedFetchAtc = atc != 0;
        CHECK(m.cpu.loadState(cpu), "a failed fetch");
        EXPECT(s0, true, s.fetchFault = 0);
        for (uint32_t why : {0x1000u, 0x800u, 0x400u, 0x200u, 0x100u, 0x40u, 0x02000040u, 0x02000200u, 0x02001000u})
            EXPECT(s0, atc != 0 && pages, s.fetchFault = why);
        EXPECT(s0, atc == 0, s.fetchFault = 0x20);
        EXPECT(s0, atc == 0, s.fetchFault = 0x28);
        EXPECT(s0, atc == 0, s.fetchFault = 0x02000028); // LK: with BUSCR.L
        for (uint32_t why : {0x80u, 0x8u, 0x300u, 0x60u, 0x02000000u, 0x02000300u, 0x10u, 0x80000000u})
            EXPECT(s0, false, s.fetchFault = why);
    }
}

void testCaches(Model model) {
    Machine m(model);
    static m68k::Cache060State s0; // static, like the others: 20 Kbytes
    clear(s0);
    CHECK(save(m, s0), "saveCache060State()");
    s0.data.tag[4 * 9 + 2] = 0x1234541f; // dirty
    s0.data.tag[4 * 9 + 3] = 0x22345001;
    s0.data.tag[511] = 0x1234541f;
    s0.inst.tag[4 * 9] = 0x12345401; // the same address as in the other cache
    for (uint32_t i = 0; i < 4; i++) s0.data.data[4 * 9 + 2][i] = 0x01020304 * (i + 1);
    s0.inst.data[4 * 9][3] = 0x4e714e71;
    s0.data.counter = 3;
    s0.inst.counter = 1;
    CHECK(!m.cpu.hasDirtyCacheLines(), "a dirty line after reset()");
#define CACHE(accepted, ...)                                                                                          \
    do {                                                                                                              \
        static m68k::Cache060State s;                                                                                 \
        memcpy(static_cast<void*>(&s), &s0, sizeof s);                                                                \
        __VA_ARGS__;                                                                                                  \
        expect(m, s, accepted, #__VA_ARGS__);                                                                         \
    } while (0)
    CACHE(true, (void)s);
    CACHE(false, s.version = 0);
    CACHE(false, s.version = m68k::Cache060State::VERSION + 1);
    for (Model other : {Model::M68040, Model::M68060, Model::M68LC060, Model::M68EC060})
        CACHE(other == model, s.model = other);
    CACHE(false, s.data.counter = 4);
    CACHE(false, s.inst.counter = 4);
    for (uint32_t d = 1; d < 15; d++) CACHE(false, s.data.tag[38] = 0x12345401 | d << 1); // one D bit for a line
    CACHE(false, s.data.tag[40] = 0x1e; s.data.data[40][0] = 0);                          // dirty, but not valid
    CACHE(false, s.inst.tag[36] |= 0x1e);
    CACHE(false, s.data.tag[38] |= 0x20);
    CACHE(false, s.inst.tag[36] |= 0x200);
    CACHE(false, s.data.tag[39] = 0x12345401); // the address of line 38
    CACHE(false, s.inst.tag[37] = 0x12345401);
    // Bit 10 of the address: sets 64 to 127 have only addresses with it, sets 0 to 63 those without it, or all (FOC, FIC)
    CACHE(true, s.data.tag[4 * 64 + 1] = 0x12345401);
    CACHE(false, s.data.tag[4 * 64 + 1] = 0x12345001);
    CACHE(true, s.inst.tag[4 * 127] = 0x12345401);
    CACHE(false, s.inst.tag[4 * 127] = 0x12345801);
    CACHE(true, s.inst.tag[4 * 63] = 0x12345801);

    // The dirty lines come back, and loadState() drops them
    m68k::CpuState cpu;
    m.cpu.saveState(cpu);
    CHECK(load(m, s0) && m.cpu.hasDirtyCacheLines(), "no dirty line after a load");
    CHECK(m.cpu.loadState(cpu) && !m.cpu.hasDirtyCacheLines(), "a dirty line after loadState()");
    CHECK(load(m, s0) && m.cpu.cacheSnoopRead(0x12345400, 0x800) && !m.cpu.hasDirtyCacheLines(), "cacheSnoopRead()");
    CHECK(m.memory.get(0x5490, 4) == 0x01020304 && m.memory.get(0x549c, 4) == 0x04080c10, "the line in memory");
    CHECK(m.cpu.setModel(Model::M68000) && !save(m, s0) && !load(m, s0), "a state of the 68060 on a 68000");
}

void testFpu() {
    Machine m(Model::M68060);
    m68k::Fpu060State s0;
    clear(s0);
    CHECK(save(m, s0), "saveState()");
    EXPECT(s0, true, (void)s);
    EXPECT(s0, false, s.version = m68k::Fpu060State::VERSION + 1);
    EXPECT(s0, false, s.used = 2);
    EXPECT(s0, false, s.fpcr = 0x10);
    EXPECT(s0, false, s.fpsr = 8);
    EXPECT(s0, false, s.fpiar = 2);
    EXPECT(s0, false, s.pending = 50; s.waits = 1);
    EXPECT(s0, true, s.used = 1; s.fpcr = 0xfff0; s.fpsr = 0x0ffffff8; s.fpiar = 0x12345678);
    EXPECT(s0, false, s.used = 1; s.fpcr = 0x10000);
    EXPECT(s0, false, s.used = 1; s.fpsr = 1);
    EXPECT(s0, true, s.used = 1; s.fp[7].signExp = 0xc000; s.fp[7].mant = 0x8000000000000001ull);
    EXPECT(s0, false, s.used = 1; s.waits = 1);
    EXPECT(s0, false, s.used = 1; s.operand.signExp = 1);
    EXPECT(s0, false, s.used = 1; s.operand.mant = 1);
    for (int v = 0; v < 256; v++) {
        const bool exists = v >= 48 && v <= 55;
        if (v) EXPECT(s0, exists, s.used = 1; s.pending = (uint8_t)v; s.waits = 1; s.operand.mant = 5);
        if (v) EXPECT(s0, exists && v != 48 && v != 50, s.used = 1; s.pending = (uint8_t)v; s.operand.signExp = 0x8001);
    }
    EXPECT(s0, false, s.used = 1; s.pending = 53; s.waits = 2);
}

// A load alone, into another Cpu: a translated access, and the registers of the processor
void testLoad(Model model) {
    Machine to(model);
    m68k::Mmu060State s;
    clear(s);
    CHECK(save(to, s), "saveMmu060State()");
    s.registers.tc = 0x8000;
    s.registers.itt0 = 0x0000a040;
    s.control.buscr = 0x20000000;
    s.control.pcr |= 1;
    s.data.tag[0] = DATA | 3;
    s.data.data[0] = PHYSICAL | 0x51;
    CHECK(load(to, s), "loadMmu060State()");
    to.memory.put(PHYSICAL + 8, 4, 0x12345678);
    to.memory.put(CODE, 2, 0x2210); // MOVE.L (A0),D1
    m68k::Registers r;
    to.cpu.getRegisters(r);
    r.pc = CODE;
    r.sr = 0x2700;
    r.a[0] = DATA + 8;
    r.prefetch[0] = 0x2210;
    r.prefetch[1] = 0x4e71;
    to.cpu.setRegisters(r);
    to.cpu.step();
    to.cpu.getRegisters(r);
    CHECK(r.d[1] == 0x12345678 && r.pc == CODE + 2, "D1 = %08x, PC = %08x", r.d[1], r.pc);
    m68k::Control060Registers c;
    to.cpu.getControl060Registers(c);
    CHECK(c.buscr == 0x20000000 && (c.pcr & 0xff) == 1, "BUSCR %08x, PCR %08x", c.buscr, c.pcr);

    // The other models have no such state
    CHECK(to.cpu.setModel(Model::M68000), "setModel()");
    CHECK(!save(to, s) && !load(to, s), "a state of the 68060 on a 68000");
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(Model::M68060)) {
        printf("SKIP: no MC68060 in this build\n");
        return 0;
    }
    for (Model model : {Model::M68060, Model::M68LC060, Model::M68EC060}) testMmu(model), testCaches(model);
    testFpu();
    testLoad(Model::M68060);
    testLoad(Model::M68LC060);
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
