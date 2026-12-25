// MC68060, MC68LC060 and MC68EC060: Mmu060State, Cache060State and Fpu060State field by field: which values the load
// functions accept, that a refused state changes nothing and an accepted one is saved again as it was, and that a load
// alone brings back everything. Programs that are saved and loaded after each step are in saved_state_test.cpp; here
// only those for the clocks of pairs and stalls.
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <memory>
#include <vector>

#include "yac68k/m68040.h"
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
    uint32_t leaveAt = 1; // a read of it leaves step()
    jmp_buf left;
    uint32_t changeAt = 1, changeTo = 0; // a read of this long word gives its value, and the next ones changeTo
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
        if (a == leaveAt) longjmp(left, 1);
        const uint32_t v = get(a, n);
        if (a == changeAt) put(a, 4, changeTo), changeAt = 1;
        return v;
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

// The fields, without the padding between them
typedef std::vector<uint64_t> Fields;
void add(Fields& f, const m68k::Mmu060State::Atc& a) {
    f.insert(f.end(), a.tag, a.tag + 64);
    f.insert(f.end(), a.data, a.data + 64);
    f.push_back(a.counter);
}
Fields fields(const m68k::Mmu060State& s) {
    const m68k::Mmu060Registers& r = s.registers;
    Fields f = {s.version, (uint64_t)s.model, r.tc,   r.urp,           r.srp,         r.itt0,
                r.itt1,    r.dtt0,            r.dtt1, s.control.buscr, s.control.pcr, s.fetchFault, s.lock};
    add(f, s.inst), add(f, s.data);
    return f;
}
void add(Fields& f, const m68k::Cache060State::Lines& l) {
    f.insert(f.end(), l.tag, l.tag + 512);
    for (const auto& line : l.data) f.insert(f.end(), line, line + 4);
    f.push_back(l.counter);
}
void add(Fields& f, const m68k::Cache060State::Timing& t) {
    for (uint16_t v : {t.busBusy, t.lineBusy, t.changed, t.quick, t.loaded, t.prevChanged, t.prevQuick, t.prevLoaded,
                       t.lastExec, t.lastAddr})
        f.push_back(v);
    for (uint8_t v : {t.fpuBusy, t.pairable, t.lastStall, t.lastMem, t.lastMoveL, t.lastOpL}) f.push_back(v);
}
Fields fields(const m68k::Cache060State::Timing& t) {
    Fields f;
    add(f, t);
    return f;
}
Fields fields(const m68k::Cache060State& s) {
    Fields f = {s.version, (uint64_t)s.model};
    add(f, s.inst), add(f, s.data), add(f, s.timing);
    return f;
}
Fields fields(const m68k::Fpu060State& s) {
    Fields f = {s.version, s.fpcr, s.fpsr, s.fpiar, s.used, s.pending, s.waits, s.operand.signExp, s.operand.mant};
    for (const m68k::FpuExtended& x : s.fp) f.push_back(x.signExp), f.push_back(x.mant);
    return f;
}

template <class STATE> void clear(STATE& s) { memset(static_cast<void*>(&s), 0, sizeof s); }

template <class STATE> void expect(Machine& m, const STATE& s, bool accepted, const char* what) {
    static STATE before, after;
    clear(before), clear(after);
    CHECK(save(m, before), "%s: save", what);
    CHECK(load(m, s) == accepted, "%s: %s", what, accepted ? "refused" : "accepted");
    CHECK(save(m, after) && fields(after) == fields(accepted ? s : before), "%s: another state after it", what);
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
    EXPECT(s0, true, s.control.buscr = 0xf0000000; s.lock = 1);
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
    CHECK(load(m, s) && save(m, again) && fields(again) == fields(s0), "an entry that is not valid");

    // LOCK of BUSCR: not 0 exactly with L, at most 3
    EXPECT(s0, false, s.lock = 1);
    for (uint8_t lock = 1; lock <= 3; lock++) EXPECT(s0, true, s.control.buscr = 0xa0000000; s.lock = lock);
    for (uint8_t lock = 1; lock <= 2; lock++) EXPECT(s0, true, s.control.buscr = 0x80000000; s.lock = lock);
    EXPECT(s0, false, s.control.buscr = 0x80000000; s.lock = 3); // only the write with LE ends it
    EXPECT(s0, false, s.control.buscr = 0x80000000; s.lock = 0);
    EXPECT(s0, false, s.control.buscr = 0x80000000; s.lock = 4);

    // Why a fetch failed: only with CpuState::failedFetch, and of its kind
    EXPECT(s0, false, s.fetchFault = 0x200);
    m68k::CpuState cpu;
    for (int k = 0; k < 4; k++) {
        const int atc = k & 1, supervisor = k & 2;
        m.cpu.saveState(cpu);
        cpu.failedFetch = CODE | 1 | (uint32_t)supervisor; // of the opcode at the PC
        cpu.failedFetchAtc = atc != 0;
        CHECK(m.cpu.loadState(cpu), "a failed fetch");
        EXPECT(s0, true, s.fetchFault = 0);
        for (uint32_t why : {0x1000u, 0x800u, 0x400u, 0x200u, 0x40u, 0x02000040u, 0x02000200u, 0x02001000u})
            EXPECT(s0, atc != 0 && pages, s.fetchFault = why);
        EXPECT(s0, atc != 0 && pages && !supervisor, s.fetchFault = 0x100); // SP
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

    // What the last instruction left for the clocks of the next
    typedef m68k::Cache060State::Timing Timing;
    CACHE(true, s.timing.busBusy = 30000; s.timing.lineBusy = 30000);
    CACHE(false, s.timing.busBusy = 30001);
    CACHE(false, s.timing.busBusy = 5; s.timing.lineBusy = 6);
    CACHE(model == Model::M68060, s.timing.fpuBusy = 74); // the others have no FPU
    CACHE(model == Model::M68060, s.timing.fpuBusy = 1);
    CACHE(false, s.timing.fpuBusy = 75);
    CACHE(true, s.timing.changed = 0xffff; s.timing.quick = 0xffff; s.timing.loaded = 0xff00);
    CACHE(false, s.timing.changed = 0xfffe; s.timing.quick = 1);
    CACHE(false, s.timing.changed = 0x7fff; s.timing.loaded = 0x8000);
    CACHE(false, s.timing.changed = 0xffff; s.timing.loaded = 0x80);
    CACHE(false, s.timing.pairable = 2);
    Timing p = Timing();
    p.pairable = p.lastMem = 1;
    p.prevChanged = p.prevQuick = p.changed = p.lastExec = 0xffff;
    p.prevLoaded = p.quick = p.loaded = p.lastAddr = 0xff00;
    p.lastStall = p.lastMoveL = p.lastOpL = 255;
    CACHE(true, s.timing = p);
    CACHE(false, s.timing = p; s.timing.changed = 0xfffe);  // without a result of the last instruction
    CACHE(false, s.timing = p; s.timing.lastExec = 0xff; s.timing.changed = 0x7fff; s.timing.quick = 0x7f00;
          s.timing.loaded = 0);                             // without an An of its addresses
    CACHE(false, s.timing = p; s.timing.quick = 0x7f00);    // which is always quick
    CACHE(false, s.timing = p; s.timing.lastExec = 0); // a register that it did not change
    CACHE(false, s.timing = p; s.timing.lastExec = s.timing.lastAddr = 0; s.timing.quick = 0);
    // MOVE.L to Rx or <op>.L to Dx, which is its one result
    p.lastExec = 0x8000;
    p.changed = 0xff00;
    CACHE(true, s.timing = p; s.timing.lastMoveL = 15);
    CACHE(false, s.timing = p; s.timing.lastMoveL = 14);
    p.lastExec = 0x80;
    p.changed = 0xff80;
    CACHE(true, s.timing = p; s.timing.lastMoveL = 7);
    CACHE(true, s.timing = p; s.timing.lastOpL = 7);
    CACHE(false, s.timing = p; s.timing.lastOpL = 6);
    CACHE(false, s.timing = p; s.timing.lastMoveL = s.timing.lastOpL = 7);
    CACHE(false, s.timing = p; s.timing.lastExec = 0x100; s.timing.changed = 0xff00;
          s.timing.lastOpL = 8);
    CACHE(false, s.timing = p; s.timing.lastExec = 0; s.timing.changed = 0xff00;
          s.timing.lastMoveL = 16);
    CACHE(false, s.timing = p; s.timing.lastExec = 0; s.timing.changed = 0xff00;
          s.timing.lastOpL = 32);
    CACHE(false, s.timing = p; s.timing.prevChanged = 0xfffe);
    CACHE(false, s.timing = p; s.timing.prevLoaded = 0xff80);
    CACHE(false, s.timing = p; s.timing.lastAddr = 0x80);
    CACHE(false, s.timing = p; s.timing.lastMem = 2);
    static m68k::Cache060State unused, saved; // without pairable the rest of it is ignored
    clear(saved);
    memcpy(static_cast<void*>(&unused), &s0, sizeof unused);
    unused.timing = p;
    unused.timing.changed = unused.timing.quick = unused.timing.loaded = 0;
    unused.timing.pairable = 0;
    unused.timing.lastMem = 2;
    CHECK(load(m, unused) && save(m, saved) && fields(saved) == fields(s0), "the history without pairable");

    // Each line counts for hasDirtyCacheLines(), also the last one alone
    for (int line : {0, 255, 256, 511}) {
        static m68k::Cache060State s;
        clear(s);
        s.version = m68k::Cache060State::VERSION;
        s.model = model;
        s.data.tag[line] = 0x1234541f;
        CHECK(load(m, s) && m.cpu.hasDirtyCacheLines(), "line %d is dirty", line);
        s.data.tag[line] = 0x12345401;
        CHECK(load(m, s) && !m.cpu.hasDirtyCacheLines(), "line %d is clean", line);
    }

    // The dirty lines come back, and loadState() drops them
    m68k::CpuState cpu;
    m.cpu.saveState(cpu);
    CHECK(load(m, s0) && m.cpu.hasDirtyCacheLines(), "no dirty line after a load");
    CHECK(m.cpu.loadState(cpu) && !m.cpu.hasDirtyCacheLines(), "a dirty line after loadState()");
    CHECK(load(m, s0) && m.cpu.cacheSnoopRead(0x12345400, 0x800) && !m.cpu.hasDirtyCacheLines(), "cacheSnoopRead()");
    CHECK(m.memory.get(0x5490, 4) == 0x01020304 && m.memory.get(0x549c, 4) == 0x04080c10, "the line in memory");
    CHECK(m.cpu.setModel(Model::M68000) && !save(m, s0) && !load(m, s0), "a state of the 68060 on a 68000");
}

// A Cpu whose step() a callback has left in the middle of an instruction: nothing of its clocks is in those of a state
// that is loaded then, also if its first step is the access error of a fetch that has failed
bool leaves(Machine& m) {
    if (setjmp(m.memory.left)) return true;
    m.cpu.step();
    return false;
}
void testLeftStep() {
    static Machine from(Model::M68060), to(Model::M68060);
    m68k::CpuState cpu;
    from.memory.fail = CODE + 0x10;
    for (int i = 0; i < 20; i++) {
        from.cpu.step();
        from.cpu.saveState(cpu);
        if (cpu.failedFetch) break;
    }
    for (int i = 0; i < 20 && from.cpu.pc() != CODE + 0x10; i++) from.cpu.step();
    from.cpu.saveState(cpu);
    static m68k::Cache060State cache;
    m68k::Mmu060State mmu;
    CHECK(cpu.failedFetch && save(from, cache) && save(from, mmu), "no failed fetch that waits");
    m68k::Registers r;
    to.cpu.getRegisters(r);
    r.a[0] = 0x5000;
    r.prefetch[0] = 0x4cd0; // MOVEM.L (A0),D0-D7
    r.prefetch[1] = 0x00ff;
    to.cpu.setRegisters(r);
    to.memory.leaveAt = 0x501c;
    CHECK(leaves(to), "the callback did not leave step()");
    CHECK(to.cpu.loadState(cpu) && load(to, mmu) && load(to, cache), "the state is refused");
    from.cpu.step();
    to.cpu.step();
    CHECK(from.cpu.cycles() == to.cpu.cycles(), "%lu clocks, %lu after a step that was left",
          (unsigned long)(from.cpu.cycles() - cpu.cycles), (unsigned long)(to.cpu.cycles() - cpu.cycles));
}

// Whatever clears what the last instruction left leaves nothing, also when the counter of clocks is near its end
void testCounterEnd(Model model) {
    static Machine m(model), to(model);
    static m68k::Cache060State s, again;
    m68k::CpuState cpu;
    m68k::Registers r;
    for (uint64_t left : {9, 1000}) {
        for (int how = 0; how < 4; how++) {
            m.cpu.setCycles(UINT64_MAX - left);
            if (how == 0) {
                m.cpu.getRegisters(r);
                m.cpu.setRegisters(r);
            } else if (how == 1) {
                m.cpu.saveState(cpu);
                CHECK(m.cpu.loadState(cpu), "loadState()");
            } else if (how == 2) {
                CHECK(m.cpu.setModel(Model::M68000) && m.cpu.setModel(model), "setModel()");
            } else {
                m.cpu.reset(); // it takes clocks
            }
            m.cpu.saveState(cpu);
            CHECK((how == 3 || cpu.cycles == UINT64_MAX - left) && save(m, s), "saveCache060State()");
            CHECK(s.timing.busBusy == 0 && s.timing.lineBusy == 0 && s.timing.fpuBusy == 0,
                  "model %d, way %d, %d clocks before the end: busy for %d, %d, %d", (int)model, how, (int)left,
                  s.timing.busBusy, s.timing.lineBusy, s.timing.fpuBusy);
            CHECK(to.cpu.loadState(cpu) && load(to, s) && save(to, again) && fields(again) == fields(s),
                  "model %d, way %d: its own state", (int)model, how);
        }
    }
}

// The longest time that the FPU works beside the integer unit is saved and accepted: FSQRT.L ([A0]),FP0
void testLongestFp() {
    static Machine m(Model::M68060);
    m.memory.put(0x5000, 4, 0x5100);
    m.memory.put(0x5100, 4, 2);
    m.memory.put(CODE + 4, 2, 0x0151);
    m68k::Registers r;
    m.cpu.getRegisters(r);
    r.a[0] = 0x5000;
    r.prefetch[0] = 0xf230;
    r.prefetch[1] = 0x4004;
    m.cpu.setRegisters(r);
    m.cpu.step();
    static m68k::Cache060State s;
    CHECK(m.cpu.pc() == CODE + 6 && save(m, s) && s.timing.fpuBusy == 74 && load(m, s), "PC %x, the FPU works for %d",
          (unsigned)m.cpu.pc(), s.timing.fpuBusy);
}

// A change from the 68040 to the 68060 while a failed fetch waits: the access error takes the same clocks as after a
// load, without the operand of the last instruction of the 68040
void testFrom68040() {
    if (!m68k::Cpu::modelAvailable(Model::M68LC040)) return;
    static Machine from(Model::M68060), to(Model::M68060);
    static m68k::M68040Unit unit;
    CHECK(from.cpu.setModel(Model::M68000) && from.cpu.set68040(&unit, nullptr) && from.cpu.setModel(Model::M68LC040),
          "setModel()");
    from.cpu.reset();
    for (uint32_t a = CODE; a < CODE + 0x10; a += 2) from.memory.put(a, 2, 0x2010); // MOVE.L (A0),D0
    m68k::Registers r;
    from.cpu.getRegisters(r);
    r.a[0] = 0x5000;
    r.prefetch[0] = r.prefetch[1] = 0x2010;
    from.cpu.setRegisters(r);
    from.memory.fail = CODE + 0x10;
    m68k::CpuState cpu;
    for (int i = 0; i < 20; i++) {
        from.cpu.step();
        from.cpu.saveState(cpu);
        if (cpu.failedFetch && from.cpu.pc() == CODE + 0x10) break;
    }
    CHECK(cpu.failedFetch && from.cpu.pc() == CODE + 0x10, "no failed fetch that waits, PC %x", (unsigned)from.cpu.pc());
    CHECK(from.cpu.setModel(Model::M68060), "setModel()");
    static m68k::Cache060State cache;
    m68k::Mmu060State mmu;
    from.cpu.saveState(cpu);
    CHECK(save(from, cache) && save(from, mmu) && to.cpu.loadState(cpu) && load(to, mmu) && load(to, cache),
          "the state is refused");
    from.cpu.step();
    to.cpu.step();
    CHECK(from.cpu.cycles() == to.cpu.cycles(), "%lu clocks, %lu after a load",
          (unsigned long)(from.cpu.cycles() - cpu.cycles), (unsigned long)(to.cpu.cycles() - cpu.cycles));
}

// Instructions that the next one can go beside or has to wait for (UM 10.1, 10.2), and traps, in random order with
// PCR.ESS set: a Cpu that is saved and loaded into another one after each step takes the same clocks as one that runs
// without a break
void testClocks(Model model) {
    const uint32_t HANDLER = 0x3000, AREA = 0x5000, WORDS = 48; // each long word at AREA is an address there
    uint32_t seed = 1;
    const auto rnd = [&seed](uint32_t n) {
        seed = seed * 1664525 + 1013904223;
        return (seed >> 16) % n;
    };
    std::unique_ptr<Machine> whole(new Machine(model)), parts[2];
    for (std::unique_ptr<Machine>& p : parts) p.reset(new Machine(model));
    static m68k::Cache060State cache;
    long pairable = 0, loaded = 0, traps = 0;
    for (int program = 0; program < 200 && !failures; program++) {
        Memory& m = whole->memory;
        for (uint32_t v = 32; v < 48; v++) m.put(4 * v, 4, HANDLER);
        const uint16_t handler[3] = {(uint16_t)(rnd(2) ? 0x2200 : 0x2250), 0x2410, 0x4e73}; // the last one: RTE
        for (uint32_t i = 0; i < 3; i++) m.put(HANDLER + 2 * i, 2, handler[i]);
        for (uint32_t a = AREA; a < AREA + 0x400; a += 4) m.put(a, 4, AREA + 4 * rnd(0x100));
        for (uint32_t i = 0; i < WORDS; i++) {
            // MOVEA.L (Ax),Ay twice; MOVE.L (Ax),Dy; MOVE.L Ax,(Ay); ADD.L Dx,Dy; MOVE.L Dx,Dy;
            // LEA (Ax),Ay; MOVEA.L Ax,Ay
            static const uint16_t ops[8] = {0x2050, 0x2050, 0x2010, 0x2088, 0xd080, 0x2000, 0x41d0, 0x2048};
            const uint32_t yx = rnd(4) << 9 | rnd(4), n = rnd(19);
            if (n >= 17 && i + 1 < WORDS) { // MOVE.L Dx,($6000).W
                m.put(CODE + 2 * i++, 2, 0x21c0 | (yx & 3));
                m.put(CODE + 2 * i, 2, 0x6000);
            } else {
                m.put(CODE + 2 * i, 2, n < 16 ? ops[n % 8] | yx : 0x4e40u); // or TRAP #0
            }
        }
        m68k::Registers r;
        whole->cpu.getRegisters(r);
        for (uint32_t i = 0; i < 4; i++) r.a[i] = AREA + 4 * rnd(0x100), r.d[i] = rnd(0x10000);
        r.sr = 0x2700;
        r.ssp = STACK;
        r.pc = CODE;
        r.prefetch[0] = (uint16_t)m.get(CODE, 2);
        r.prefetch[1] = (uint16_t)m.get(CODE + 2, 2);
        m68k::ControlRegisters c;
        whole->cpu.getControlRegisters(c);
        c.cacr = (rnd(2) ? 0x80000000 : 0) | (rnd(2) ? 0x8000 : 0) | (rnd(2) ? 0x20000000 : 0); // DE, IE, ESB
        m68k::Control060Registers k;
        whole->cpu.getControl060Registers(k);
        k.pcr |= 1;
        for (Machine* x : {whole.get(), parts[0].get()}) {
            CHECK(x->cpu.setControlRegisters(c) && x->cpu.setControl060Registers(k), "the registers");
            x->cpu.setRegisters(r);
        }
        m68k::CpuState cpu;
        m68k::Mmu060State mmu;
        whole->cpu.saveState(cpu);
        CHECK(whole->cpu.loadState(cpu) && parts[0]->cpu.loadState(cpu), "loadState()"); // no lines
        memcpy(parts[0]->memory.bytes, m.bytes, sizeof m.bytes);
        for (int step = 0, now = 0; step < 70 && whole->cpu.pc() != CODE + 2 * WORDS; step++, now ^= 1) {
            Machine &from = *parts[now], &to = *parts[now ^ 1];
            const uint32_t pc = whole->cpu.pc();
            whole->cpu.step();
            from.cpu.step();
            CHECK(whole->cpu.pc() == from.cpu.pc() && whole->cpu.cycles() == from.cpu.cycles(),
                  "model %d, program %d, step %d, %04x at %lx: %ld clocks more after a load", (int)model, program, step,
                  (unsigned)m.get(pc, 2), (unsigned long)pc, (long)(from.cpu.cycles() - whole->cpu.cycles()));
            static m68k::Cache060State other;
            CHECK(save(from, cache) && save(*whole, other) && fields(cache.timing) == fields(other.timing),
                  "model %d, program %d, step %d: another state", (int)model, program, step);
            from.cpu.saveState(cpu);
            memcpy(to.memory.bytes, from.memory.bytes, sizeof m.bytes);
            CHECK(save(from, mmu) && to.cpu.loadState(cpu) && load(to, mmu) && load(to, cache),
                  "model %d, program %d, step %d: a state is refused", (int)model, program, step);
            pairable += cache.timing.pairable;
            loaded += cache.timing.loaded != 0;
            traps += whole->cpu.pc() == HANDLER;
        }
    }
    CHECK(pairable > 1000 && loaded > 1000 && traps > 100, "too few: %ld, %ld, %ld", pairable, loaded, traps);
}

void testFpu() {
    Machine m(Model::M68060);
    m68k::Fpu060State s0;
    clear(s0);
    CHECK(save(m, s0), "saveState()");
    EXPECT(s0, true, (void)s);
    EXPECT(s0, false, s.version = m68k::Fpu060State::VERSION + 1);
    EXPECT(s0, false, s.used = 2);
    EXPECT(s0, false, s.fp[0].signExp = 0x3fff); // after reset each register is a NAN
    EXPECT(s0, false, s.fp[7].mant = 0);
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

// A fetch that failed in the MMU still waits after setModel(), but no longer its reason. What is saved then can be
// loaded
void testSetModel(Model model) {
    Machine from(Model::M68060), to(model);
    m68k::CpuState cpu;
    m68k::Mmu060State s;
    from.cpu.saveState(cpu);
    cpu.failedFetch = CODE | 3;
    cpu.failedFetchAtc = true;
    CHECK(from.cpu.loadState(cpu) && save(from, s), "a failed fetch");
    s.fetchFault = 0x200;
    s.data.counter = 2;
    CHECK(load(from, s) && save(from, s) && s.fetchFault == 0x200, "its reason");
    CHECK(from.cpu.setModel(model) && save(from, s), "setModel(%d)", (int)model);
    from.cpu.saveState(cpu);
    CHECK(cpu.failedFetchAtc && s.fetchFault == 0 && s.data.counter == 0, "after setModel(%d)", (int)model);
    CHECK(to.cpu.loadState(cpu) && load(to, s), "model %d: the state after setModel() refused", (int)model);
    uint32_t frame[2][4];
    for (int i = 0; i < 2; i++) {
        Machine& m = i ? to : from;
        m.memory.put(8, 4, CODE + 0x80);
        m.cpu.step();
        CHECK(m.cpu.pc() == CODE + 0x80, "model %d: no access error", (int)model);
        for (uint32_t k = 0; k < 4; k++) frame[i][k] = m.memory.get(STACK - 16 + 4 * k, 4);
    }
    CHECK(!memcmp(frame[0], frame[1], sizeof frame[0]) && (frame[0][3] & 0x3f00) == 0x200,
          "model %d: fault status %08x, %08x", (int)model, frame[0][3], frame[1][3]);
}

// An instruction fetch that fails while BUSCR.L is set, by a bus error or in the MMU: its word is not used yet when the
// state is saved and loaded, and L is clear when it is. LK is in the fault status, as the fetch was locked
void testLockedFetch(Model model, bool page) {
    const uint32_t ROOT = 0x2000, POINTERS = 0x2200, PAGES = 0x2400, HANDLER = CODE + 0x80;
    const uint32_t start = page ? DATA + 0xff0 : CODE, why = page ? 0x02000200 : 0x02000020; // LK, PF or RE
    Machine from(model), to(model);
    for (Machine* m : {&from, &to}) {
        m->memory.put(8, 4, HANDLER);
        for (uint32_t a = PHYSICAL; a < PHYSICAL + 0x1000; a += 2) m->memory.put(a, 2, 0x4e71);
        m->memory.put(ROOT + 4 * (DATA >> 25), 4, POINTERS | 0xa);
        m->memory.put(POINTERS, 4, PAGES | 0xa);
        m->memory.put(PAGES, 4, PHYSICAL | 0x19); // and the next page is not there
        if (!page) m->memory.fail = CODE + 0x10;
    }
    m68k::Mmu060Registers mmu;
    mmu.urp = mmu.srp = ROOT;
    mmu.itt0 = mmu.dtt0 = 0x0000a040; // supervisor accesses below 16 Mbytes
    if (page) mmu.tc = 0x8000;
    else mmu.itt0 = 0; // no TTR in the fault status
    CHECK(from.cpu.setMmu060Registers(mmu), "setMmu060Registers()");
    m68k::Control060Registers control;
    from.cpu.getControl060Registers(control);
    control.buscr = 0x80000000;
    CHECK(from.cpu.setControl060Registers(control), "setControl060Registers()");
    m68k::Registers r;
    from.cpu.getRegisters(r);
    r.pc = start;
    r.prefetch[0] = r.prefetch[1] = 0x4e71;
    from.cpu.setRegisters(r);
    m68k::CpuState cpu;
    for (int i = 0; i < 20; i++) {
        from.cpu.step();
        from.cpu.saveState(cpu);
        if (cpu.failedFetch) break;
    }
    m68k::Mmu060State s;
    CHECK(cpu.failedFetch && cpu.failedFetchAtc == page && from.cpu.pc() != HANDLER, "no failed fetch that waits");
    CHECK(save(from, s) && s.fetchFault == why, "model %d: fetchFault %08x", (int)model, s.fetchFault);
    CHECK(to.cpu.loadState(cpu) && load(to, s), "model %d: the state is refused", (int)model);
    uint32_t frame[2][4];
    for (int i = 0; i < 2; i++) {
        Machine& m = i ? to : from;
        control.buscr = 0;
        CHECK(m.cpu.setControl060Registers(control), "setControl060Registers()");
        for (int k = 0; k < 10 && m.cpu.pc() != HANDLER; k++) m.cpu.step();
        CHECK(m.cpu.pc() == HANDLER, "model %d: no access error", (int)model);
        for (uint32_t k = 0; k < 4; k++) frame[i][k] = m.memory.get(STACK - 16 + 4 * k, 4);
    }
    CHECK(!memcmp(frame[0], frame[1], sizeof frame[0]), "model %d: another frame after the load", (int)model);
    CHECK((frame[1][3] & 0x02001fe8) == (why & 0x02001fe8) && (frame[1][3] & 0x20) == (why & 0x20) &&
              frame[1][2] == start + 0x10,
          "model %d: address %08x, fault status %08x", (int)model, frame[1][2], frame[1][3]);
}

// The page descriptor changes between its read and the locked read that sets U: the later one is used, and its S and W
// count. So a user's entry never has S, and each state that is saved can be loaded. MOVES.L (A0),D1 or D1,(A0)
void testChangedDescriptor() {
    const struct {
        uint32_t first, second;
        int fc;
        bool write;
        uint32_t fault, data; // the fault status, or 0 and the data of the entry
    } kCases[] = {
        {PHYSICAL | 1, PHYSICAL | 1, 1, false, 0, PHYSICAL | 1},
        {PHYSICAL | 1, PHYSICAL | 0x81, 1, false, 0x100, 0},              // S for a user: SP
        {PHYSICAL | 0x81, PHYSICAL | 1, 1, false, 0, PHYSICAL | 1},
        {PHYSICAL | 0x81, PHYSICAL | 0x81, 1, false, 0x100, 0},
        {PHYSICAL | 1, PHYSICAL | 0x81, 5, false, 0, PHYSICAL | 0x81},    // S for the supervisor
        {PHYSICAL | 1, PHYSICAL | 5, 1, false, 0, PHYSICAL | 5},          // W
        {PHYSICAL | 5, PHYSICAL | 1, 1, false, 0, PHYSICAL | 1},
        {PHYSICAL | 0x81, PHYSICAL | 1, 1, true, 0x100, 0},               // a write stays denied: M is not set
    };
    const uint32_t ROOT = 0x2000, POINTERS = 0x2200, PAGES = 0x2400, HANDLER = CODE + 0x80;
    for (const auto& c : kCases) {
        const int line = (int)(&c - kCases);
        Machine m(Model::M68060);
        m.memory.put(8, 4, HANDLER);
        m.memory.put(ROOT + 4 * (DATA >> 25), 4, POINTERS | 0xa);
        m.memory.put(POINTERS, 4, PAGES | 0xa);
        m.memory.put(PAGES, 4, c.first);
        m.memory.changeAt = PAGES;
        m.memory.changeTo = c.second;
        m68k::Mmu060Registers mmu;
        mmu.tc = 0x8000;
        mmu.urp = mmu.srp = ROOT;
        mmu.itt0 = mmu.dtt0 = 0x0000a040; // supervisor accesses below 16 Mbytes
        CHECK(m.cpu.setMmu060Registers(mmu), "setMmu060Registers()");
        m68k::ControlRegisters control;
        m.cpu.getControlRegisters(control);
        control.sfc = control.dfc = (uint32_t)c.fc;
        CHECK(m.cpu.setControlRegisters(control), "setControlRegisters()");
        m.memory.put(CODE, 2, 0x0e90);
        m.memory.put(CODE + 2, 2, c.write ? 0x1800 : 0x1000);
        m68k::Registers r;
        m.cpu.getRegisters(r);
        r.pc = CODE;
        r.a[0] = DATA;
        r.prefetch[0] = 0x0e90;
        r.prefetch[1] = (uint16_t)m.memory.get(CODE + 2, 2);
        m.cpu.setRegisters(r);
        m.cpu.step();
        CHECK(m.cpu.pc() == (c.fault ? HANDLER : CODE + 4), "case %d: PC %08x", line, m.cpu.pc());
        if (c.fault) {
            const uint32_t status = m.memory.get(STACK - 4, 4);
            CHECK((status & 0x1ff0) == c.fault, "case %d: fault status %08x", line, status);
        }
        m68k::Mmu060State s;
        CHECK(save(m, s) && load(m, s), "case %d: what was saved is refused", line);
        const uint32_t tag = c.fault ? 0 : DATA | 1 | (c.fc & 4 ? 2 : 0);
        CHECK(s.data.tag[0] == tag && s.data.data[0] == c.data,
              "case %d: entry %08x %08x", line, s.data.tag[0], s.data.data[0]);
    }
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(Model::M68060)) {
        printf("SKIP: no MC68060 in this build\n");
        return 0;
    }
    for (Model model : {Model::M68060, Model::M68LC060, Model::M68EC060}) {
        testMmu(model);
        testCaches(model);
        testClocks(model);
        testCounterEnd(model);
    }
    testLeftStep();
    testLongestFp();
    testFrom68040();
    testFpu();
    testLoad(Model::M68060);
    testLoad(Model::M68LC060);
    testSetModel(Model::M68LC060);
    testSetModel(Model::M68EC060);
    testChangedDescriptor();
    for (Model model : {Model::M68060, Model::M68LC060, Model::M68EC060}) testLockedFetch(model, false);
    testLockedFetch(Model::M68060, true);
    testLockedFetch(Model::M68LC060, true);
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
