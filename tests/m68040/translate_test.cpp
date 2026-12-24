// MC68040: Cpu::translate(), which says where an access would go and changes nothing.
//
// Random translation trees (mmu_tables.h) and transparent translation registers. Before each access translate() is
// asked for it; then the core makes it (MOVES with any function code, or PTEST, which also fills the instruction ATC),
// and the reference model of tests/m68040/mmu_model.h too. The answer has to be what happens to the access, with the
// address, the cache mode and the reason of the fault. translate() makes no call of the Bus but peek32(), and leaves
// the saved states as they are. It is also called inside each callback of the access, which has to go on as the model
// says.
//
// Then the same with descriptors in the data cache, some of them dirty, and memory that has changed under clean lines:
// here the core itself says what is right. At last directed cases with every field.
#include <stdio.h>

#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

namespace {

using m68k::CacheMode;
using m68k::Translation;
using m68k::TranslationFault;
using m68k::TranslationSource;

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond)) {                                                                                                \
            if (++failures <= 20) {                                                                                   \
                printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                           \
                printf(__VA_ARGS__);                                                                                  \
                printf("\n");                                                                                         \
            }                                                                                                         \
        }                                                                                                             \
    } while (0)

const uint32_t CODE = 0x1000, HANDLER = 0x3000, STACK = 0x8000;
const uint32_t TT_LOW = 0x0000a040; // A31-A24 = 0, supervisor, noncachable: code, vectors, stack

class TestBus : public m68k::Bus {
public:
    mmu040::TableMemory mem;
    m68k::Cpu* cpu = nullptr;
    int calls = 0; // but of peek32()
    int peeks = 0, failPeek = -1;
    bool peekFailed = false, wrongPeek = false;
    bool probe = false; // call translate() in every callback
    uint32_t probeAddress = 0;
    uint32_t lastAddress = 0; // of the last call, and its function code
    int lastFc = 0;
    uint32_t lastData = 0; // of the last data access

    void called(uint32_t a, int fc) {
        calls++;
        lastAddress = a;
        lastFc = fc;
        if ((fc & 3) == 1) lastData = a;
        if (!probe) return;
        Translation t;
        for (int k = 0; k < 8; k++) cpu->translate(probeAddress + (uint32_t)k * 0x1000, k, k & 1, t);
    }
    uint32_t get(uint32_t a, int n) const {
        const uint32_t w = mem.peek(a & ~3u);
        const int shift = (int)(8 * (4 - n - (int)(a & 3)));
        return n == 4 ? w : (w >> shift) & ((1u << (8 * n)) - 1);
    }
    void put(uint32_t a, int n, uint32_t v) {
        const int shift = (int)(8 * (4 - n - (int)(a & 3)));
        const uint32_t mask = (n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1) << shift;
        mem.words[a & ~3u] = (mem.peek(a & ~3u) & ~mask) | (v << shift & mask);
    }
    uint8_t read8(uint32_t a, int fc) override { return called(a, fc), (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int fc) override { return called(a, fc), (uint16_t)get(a, 2); }
    uint32_t read32(uint32_t a, int fc) override { return called(a, fc), get(a, 4); }
    void write8(uint32_t a, uint8_t v, int fc) override { called(a, fc), put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int fc) override { called(a, fc), put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int fc) override { called(a, fc), put(a, 4, v); }
    void busLock(bool) override { calls++; }
    int portWidth(uint32_t, int) override { return calls++, 32; }
    bool cacheInhibit(uint32_t, int) override { return calls++, false; }
    bool peek32(uint32_t a, int fc, uint32_t& v) override {
        wrongPeek = wrongPeek || fc != 5 || (a & 3);
        if (peeks++ == failPeek) {
            peekFailed = true;
            return false;
        }
        v = get(a, 4);
        return true;
    }
};

struct Machine {
    TestBus bus;
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
    m68k::Cpu cpu;
    explicit Machine(uint64_t seed, m68k::Model model = m68k::Model::M68040) : cpu(&bus) {
        bus.mem.seed = seed;
        bus.cpu = &cpu;
        CHECK(cpu.set68040(&unit, model == m68k::Model::M68040 ? &fpu : nullptr) && cpu.setModel(model), "no MC68040");
        bus.put(0, 4, STACK);
        bus.put(4, 4, CODE);
        bus.put(8, 4, HANDLER);
        bus.put(HANDLER, 2, 0x4e71);
        cpu.reset();
    }
    // Runs one instruction with the address la in A0, x in D1 and function code fc in SFC and DFC. False: bus error
    bool step(uint32_t w0, uint32_t w1, uint32_t la, int fc, uint32_t x = 0) {
        bus.put(CODE, 2, w0);
        bus.put(CODE + 2, 2, w1);
        bus.put(CODE + 4, 2, 0x4e71);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = c.dfc = (uint32_t)fc;
        CHECK(cpu.setControlRegisters(c), "setControlRegisters()");
        m68k::Registers regs;
        cpu.getRegisters(regs);
        regs.pc = CODE;
        regs.sr = 0x2700;
        regs.ssp = STACK;
        regs.a[0] = la;
        regs.d[1] = x;
        regs.prefetch[0] = (uint16_t)w0;
        regs.prefetch[1] = (uint16_t)w1;
        cpu.setRegisters(regs);
        cpu.step();
        return cpu.pc() != HANDLER;
    }
};

// What translate() must not change
std::vector<uint64_t> state(const m68k::Cpu& cpu) {
    m68k::CpuState c;
    m68k::Mmu040State m;
    static m68k::Cache040State l;
    cpu.saveState(c);
    CHECK(cpu.saveMmu040State(m) && cpu.saveCache040State(l), "save");
    std::vector<uint64_t> f = {c.cycles, c.pc, c.ird, c.irc, c.a[7], c.faultPc, c.failedFetch, m.registers.mmusr};
    for (const m68k::Mmu040State::Atc* a : {&m.inst, &m.data}) {
        f.push_back(a->counter);
        for (uint32_t v : a->tag) f.push_back(v);
        for (uint32_t v : a->data) f.push_back(v);
    }
    for (const m68k::Cache040State::Lines* a : {&l.inst, &l.data}) {
        f.push_back(a->counter);
        for (uint32_t v : a->tag) f.push_back(v);
        for (const auto& line : a->data)
            for (uint32_t v : line) f.push_back(v);
    }
    return f;
}

struct Counts {
    long steps = 0, fault[7] = {}, source[4] = {}, mode[4] = {}, instructions = 0, cached = 0, dirty = 0, moved = 0;
};

void runOne(uint64_t seed, m68k::Model as, Counts& n) {
    mmu040::Random r(seed);
    Machine m(seed, as);
    TestBus& bus = m.bus;
    m68k::Cpu& cpu = m.cpu;
    m68k::Mmu040Registers g;
    g.tc = r.chance(95) ? 0x8000u | (r.chance(50) ? 0x4000 : 0) : 0;
    g.urp = r.next() & 0xfffffe00;
    g.srp = r.next() & 0xfffffe00;
    g.itt0 = g.dtt0 = TT_LOW;
    g.itt1 = r.chance(50) ? (r.next() & 0xffffe364) | 0x00f00000 : 0;
    g.dtt1 = r.chance(50) ? (r.next() & 0xffffe364) | 0x00f00000 : 0;
    CHECK(cpu.setMmu040Registers(g), "setMmu040Registers()");
    if (as == m68k::Model::M68EC040) g.tc = 0; // it has no effect there: from here on, what counts
    mmu040::TableMemory modelMemory;
    mmu040::Mmu model(modelMemory);
    model.setTc(g.tc);
    model.setUrp(g.urp);
    model.setSrp(g.srp);
    model.setTt(mmu040::Mmu::kInstruction, 0, g.itt0);
    model.setTt(mmu040::Mmu::kInstruction, 1, g.itt1);
    model.setTt(mmu040::Mmu::kData, 0, g.dtt0);
    model.setTt(mmu040::Mmu::kData, 1, g.dtt1);

    uint32_t pages[4];
    for (uint32_t& p : pages) p = (r.next() & 0xfffff000) | 0x01000000;
    for (int step = 0; step < 12; step++) {
        const uint32_t la = pages[r.below(4)] | (r.next() & 0xffc);
        const bool ptest = g.tc && r.chance(40);
        const int fc = ptest ? (int)((r.next() & 4) | (uint32_t)(1 + r.below(2))) : r.below(8);
        const bool write = r.chance(40);
        modelMemory.words = bus.mem.words;
        modelMemory.seed = seed;
        // MOVES makes a data access of function codes 2 and 6
        const int accessFc = ptest || (fc & 3) != 2 ? fc : fc - 1;

        // Without and with a descriptor that cannot be read
        const std::vector<uint64_t> before = state(cpu);
        const size_t words = bus.mem.words.size();
        Translation t, u;
        bus.calls = 0;
        bus.peeks = 0;
        const bool works = cpu.translate(la, accessFc, write, t);
        bus.peeks = 0;
        bus.failPeek = r.below(5);
        bus.peekFailed = false;
        const bool alsoWorks = cpu.translate(la, accessFc, write, u);
        bus.failPeek = -1;
        CHECK(bus.calls == 0 && bus.mem.words.size() == words, "seed %d: a call of the Bus", (int)seed);
        CHECK(state(cpu) == before, "seed %d step %d: the state changed", (int)seed, step);
        CHECK(works == (t.fault == TranslationFault::None), "seed %d step %d: result", (int)seed, step);
        if (bus.peekFailed) {
            CHECK(!alsoWorks && u.fault == TranslationFault::Unreadable && u.physical == 0 && !u.writeProtected &&
                      !u.supervisorOnly && u.source == TranslationSource::Tables,
                  "seed %d step %d: unreadable: fault %d", (int)seed, step, (int)u.fault);
            n.fault[(int)TranslationFault::Unreadable]++;
        } else {
            CHECK(alsoWorks == works && u.physical == t.physical && u.fault == t.fault, "seed %d step %d", (int)seed, step);
        }

        // What the model says about the access. Of PTEST: about an access on a copy, as it searches the tables always
        if (model.replaced(la, accessFc)) return; // the core can have replaced another entry
        mmu040::Result want;
        bus.probe = true;
        bus.probeAddress = la;
        if (ptest) {
            mmu040::Mmu copy(model);
            const std::map<uint32_t, uint32_t> memory = modelMemory.words;
            want = copy.access(la, fc, write ? mmu040::kWrite : mmu040::kRead);
            modelMemory.words = memory;
            model.ptest(la, fc, write);
            CHECK(m.step(write ? 0xf548 : 0xf568, 0x4e71, la, fc), "seed %d step %d: PTEST", (int)seed, step);
            n.instructions += (fc & 3) == 2;
        } else {
            want = model.moves(la, fc, write ? mmu040::kWrite : mmu040::kRead);
            const bool done = m.step(0x0e90, write ? 0x1800 : 0x1000, la, fc);
            CHECK(done == (want.fault == mmu040::kNone), "seed %d step %d: the access", (int)seed, step);
            if (done)
                CHECK(t.physical == bus.lastAddress && bus.lastFc == accessFc, "seed %d step %d: %08x, not %08x",
                      (int)seed, step, t.physical, bus.lastAddress);
        }
        bus.probe = false;

        TranslationSource source = TranslationSource::Atc;
        if (want.transparent) source = TranslationSource::Transparent;
        else if (want.alternate || !g.tc) source = TranslationSource::None;
        else if (!want.walk.empty()) source = TranslationSource::Tables;
        CHECK(t.source == source, "seed %d step %d: source %d, not %d", (int)seed, step, (int)t.source, (int)source);
        TranslationFault fault = TranslationFault::None;
        switch (want.fault) {
        case mmu040::kNone: break;
        case mmu040::kNotResident:
            fault = source == TranslationSource::Atc ? TranslationFault::FailedBefore : TranslationFault::Invalid;
            break;
        case mmu040::kSupervisorOnly: fault = TranslationFault::Supervisor; break;
        default: fault = TranslationFault::WriteProtected; break;
        }
        CHECK(t.fault == fault, "seed %d step %d: fault %d, not %d", (int)seed, step, (int)t.fault, (int)fault);
        if (works) {
            CHECK(t.physical == want.physical, "seed %d step %d: %08x, not %08x", (int)seed, step, t.physical,
                  want.physical);
            const int mode = want.alternate ? 3 : want.cacheMode; // past the caches, as the header says
            CHECK((int)t.cacheMode == mode, "seed %d step %d: mode %d, not %d", (int)seed, step, (int)t.cacheMode, mode);
        }
        if (!ptest && !want.transparent && !want.alternate && g.tc && want.fault != mmu040::kNotResident) {
            const mmu040::Entry* const e = model.lookup(la, accessFc);
            CHECK(e && t.writeProtected == ((e->bits & mmu040::kW) != 0) &&
                      t.supervisorOnly == ((e->bits & mmu040::kS) != 0),
                  "seed %d step %d: W or S", (int)seed, step);
        }
        if (failures) return;
        n.steps++;
        n.fault[(int)t.fault]++;
        n.source[(int)t.source]++;
        n.mode[(int)t.cacheMode]++;
    }
    CHECK(!bus.wrongPeek, "seed %d: peek32() with another function code or an odd address", (int)seed);
}

// ---------------------------------------------------------------- descriptors in the data cache

// Tables at 0x20000 for the logical addresses 0x40000000 to 0x4000ffff; the program reaches them with DTT1, copyback
const uint32_t ROOT = 0x20000, POINTERS = 0x20200, PAGES = 0x20400, LOGICAL = 0x40000000;

void runCached(uint64_t seed, Counts& n) {
    mmu040::Random r(seed);
    Machine m(0);
    TestBus& bus = m.bus;
    for (uint32_t i = 0; i < 8; i++) bus.put(PAGES + 4 * i, 4, 0x01000061 + (i << 12)); // the others are invalid
    bus.put(ROOT + 4 * (LOGICAL >> 25), 4, POINTERS | 2 | (r.chance(50) ? 8 : 0));
    bus.put(POINTERS, 4, PAGES | 2 | (r.chance(50) ? 8 : 0));
    m68k::Mmu040Registers g;
    g.tc = 0x8000;
    g.urp = g.srp = ROOT;
    g.itt0 = TT_LOW;
    g.dtt0 = 0x0000a020; // copyback
    CHECK(m.cpu.setMmu040Registers(g), "setMmu040Registers()");
    m68k::ControlRegisters c;
    m.cpu.getControlRegisters(c);
    c.cacr = 0x80000000;
    CHECK(m.cpu.setControlRegisters(c), "setControlRegisters()");
    for (int step = 0; step < 40; step++) {
        const uint32_t page = (uint32_t)r.below(8);
        // Noncachable pages, so that the access is on the Bus. Few of them invalid
        const uint32_t d = 0x01000000 + (uint32_t)r.below(256) * 0x1000 + 0x60 + (r.next() & 0x18) + (r.chance(90) ? 1 : 0);
        const uint32_t at = r.chance(10) ? POINTERS + (r.next() & 0xc) : PAGES + 4 * page;
        switch (r.below(6)) {
        case 0: case 1: m.step(0x2081, 0x4e71, PAGES + 4 * page, 5, d); break; // MOVE.L D1,(A0): dirty
        case 2: m.step(0x2210, 0x4e71, at, 5); break;                          // MOVE.L (A0),D1: a line
        case 3: bus.put(PAGES + 4 * page, 4, d); break;                        // a device, which the cache does not see
        case 4: m.step(0xf518, 0x4e71, 0, 5); break;                           // PFLUSHA
        default: {
            const uint32_t la = LOGICAL + page * 0x1000 + (r.next() & 0xffc);
            const bool write = r.chance(50);
            static m68k::Cache040State l;
            CHECK(m.cpu.saveCache040State(l), "saveCache040State()");
            Translation t;
            const std::vector<uint64_t> before = state(m.cpu);
            const bool works = m.cpu.translate(la, 5, write, t);
            CHECK(state(m.cpu) == before, "seed %d step %d: the state changed", (int)seed, step);
            uint32_t tag = 0; // of the line with the page descriptor
            for (int i = 4 * (int)(((PAGES + 4 * page) >> 4) & 63), k = 0; k < 4; k++)
                if ((l.data.tag[i + k] & 0xfffffc01) == ((PAGES & 0xfffffc00) | 1)) tag = l.data.tag[i + k];
            if (t.source == TranslationSource::Tables) {
                n.cached += tag != 0;
                n.dirty += (tag & 0x1e) != 0;
            }
            const uint32_t memory = bus.get(PAGES + 4 * page, 4);
            const bool done = m.step(write ? 0x2081 : 0x2210, 0x4e71, la, 5);
            CHECK(works == done, "cached, seed %d step %d: fault %d", (int)seed, step, (int)t.fault);
            if (done) {
                CHECK(t.physical == bus.lastData, "cached, seed %d step %d: %08x, not %08x", (int)seed, step,
                      t.physical, bus.lastData);
                n.moved += t.source == TranslationSource::Tables && ((memory ^ t.physical) & 0xfffff000);
            }
            break;
        }
        }
        if (failures) return;
    }
}

// ---------------------------------------------------------------- directed cases

void expect(const m68k::Cpu& cpu, const char* what, uint32_t la, int fc, bool write, uint32_t physical,
            TranslationFault fault, TranslationSource source, CacheMode mode, bool writeProtected, bool supervisorOnly) {
    Translation t;
    CHECK(cpu.translate(la, fc, write, t) == (fault == TranslationFault::None), "%s: result", what);
    CHECK(t.physical == physical && t.fault == fault && t.source == source && t.cacheMode == mode &&
              t.writeProtected == writeProtected && t.supervisorOnly == supervisorOnly,
          "%s: %08x fault %d source %d mode %d wp %d s %d", what, t.physical, (int)t.fault, (int)t.source,
          (int)t.cacheMode, t.writeProtected, t.supervisorOnly);
}

void testFields() {
    const TranslationFault OK = TranslationFault::None, S = TranslationFault::Supervisor,
                           W = TranslationFault::WriteProtected;
    const TranslationSource NONE = TranslationSource::None, TT = TranslationSource::Transparent,
                            ATC = TranslationSource::Atc, TABLES = TranslationSource::Tables;
    const CacheMode WT = CacheMode::WriteThrough, CB = CacheMode::Copyback, NS = CacheMode::NoncachableSerialized,
                    NC = CacheMode::Noncachable;
    Machine m(0);
    const m68k::Cpu& cpu = m.cpu;
    expect(cpu, "MMU off", 0x12345678, 1, true, 0x12345678, OK, NONE, WT, false, false);
    expect(cpu, "MMU off, CPU space", 0x12345678, 7, false, 0x12345678, OK, NONE, NC, false, false);
    m.bus.put(ROOT + 4 * (LOGICAL >> 25), 4, POINTERS | 2);
    m.bus.put(POINTERS, 4, PAGES | 2);
    m.bus.put(POINTERS + 4, 4, (PAGES + 0x100) | 6); // W
    m.bus.put(PAGES, 4, 0x00a00001);
    m.bus.put(PAGES + 4, 4, 0x00a01025);        // W, copyback
    m.bus.put(PAGES + 8, 4, 0x00a020c1);        // S, noncachable serialized
    m.bus.put(PAGES + 12, 4, 0x00a030e5);       // S, W, noncachable
    m.bus.put(PAGES + 16, 4, (PAGES + 4) | 2);  // indirect, to page 1
    m.bus.put(PAGES + 20, 4, 0);
    m.bus.put(PAGES + 0x100, 4, 0x00a40001);
    m68k::Mmu040Registers g;
    g.tc = 0x8000;
    g.urp = g.srp = ROOT;
    g.itt0 = TT_LOW;
    CHECK(m.cpu.setMmu040Registers(g), "setMmu040Registers()");
    const uint32_t L = LOGICAL + 0x234;
    expect(cpu, "page 0", L, 1, true, 0x00a00234, OK, TABLES, WT, false, false);
    expect(cpu, "page 0, a fetch", L, 2, false, 0x00a00234, OK, TABLES, WT, false, false);
    expect(cpu, "W, read", L + 0x1000, 1, false, 0x00a01234, OK, TABLES, CB, true, false);
    expect(cpu, "W, write", L + 0x1000, 5, true, 0x00a01234, W, TABLES, CB, true, false);
    expect(cpu, "S, supervisor", L + 0x2000, 5, true, 0x00a02234, OK, TABLES, NS, false, true);
    expect(cpu, "S, user", L + 0x2000, 1, false, 0x00a02234, S, TABLES, NS, false, true);
    expect(cpu, "S and W, user write", L + 0x3000, 1, true, 0x00a03234, S, TABLES, NC, true, true);
    expect(cpu, "indirect", L + 0x4000, 1, false, 0x00a01234, OK, TABLES, CB, true, false);
    expect(cpu, "invalid", L + 0x5000, 1, false, 0, TranslationFault::Invalid, TABLES, WT, false, false);
    expect(cpu, "W of a table", L + 0x40000, 5, true, 0x00a40234, W, TABLES, WT, true, false);
    expect(cpu, "function code 3", L, 3, true, L, OK, NONE, NC, false, false);
    expect(cpu, "function code 0", L, 0, true, L, OK, NONE, NC, false, false);
    expect(cpu, "bit 3 of the function code", L, 9, true, 0x00a00234, OK, TABLES, WT, false, false);

    // From the ATC, which PTESTR fills; then the tables change
    for (uint32_t page = 0; page < 6; page++)
        for (int fc = 1; fc <= 5; fc += 4) CHECK(m.step(0xf568, 0x4e71, L + page * 0x1000, fc), "PTESTR");
    for (uint32_t page = 0; page < 6; page++) m.bus.put(PAGES + 4 * page, 4, 0x00b00001);
    expect(cpu, "ATC, page 0", L, 1, false, 0x00a00234, OK, ATC, WT, false, false);
    expect(cpu, "ATC, M = 0", L, 1, true, 0x00b00234, OK, TABLES, WT, false, false);
    expect(cpu, "ATC, a fetch", L, 2, false, 0x00b00234, OK, TABLES, WT, false, false);
    expect(cpu, "ATC, W, write", L + 0x1000, 1, true, 0x00a01234, W, ATC, CB, true, false);
    expect(cpu, "ATC, S, user write", L + 0x2000, 1, true, 0x00a02234, S, ATC, NS, false, true);
    expect(cpu, "ATC, S, supervisor", L + 0x3000, 5, false, 0x00a03234, OK, ATC, NC, true, true);
    expect(cpu, "ATC, invalid", L + 0x5000, 5, true, 0, TranslationFault::FailedBefore, ATC, WT, false, false);

    static m68k::Mmu040State s; // other registers without a flush
    CHECK(m.cpu.saveMmu040State(s), "saveMmu040State()");
    s.registers.dtt0 = 0x4000a024; // supervisor, copyback, W
    s.registers.itt0 = 0x40008060; // user, noncachable
    CHECK(m.cpu.loadMmu040State(s), "loadMmu040State()");
    expect(cpu, "DTT0, read", L, 5, false, L, OK, TT, CB, true, false);
    expect(cpu, "DTT0, write", L, 5, true, L, W, TT, CB, true, false);
    expect(cpu, "DTT0, user", L, 1, false, 0x00a00234, OK, ATC, WT, false, false);
    expect(cpu, "ITT0", L, 2, false, L, OK, TT, NC, false, false);
    CHECK(m.bus.get(PAGES, 4) == 0x00b00001, "a descriptor changed");

    m.step(0x4e72, 0x2700, 0, 5); // STOP
    CHECK(m.cpu.stopped(), "not stopped");
    expect(cpu, "stopped", L, 1, false, 0x00a00234, OK, ATC, WT, false, false);
}

// The page descriptor in a clean line. With U = 0 the locked read goes to memory, which peek32() may not give
void testLockedRead() {
    for (uint32_t used = 0; used <= 8; used += 8) {
        Machine m(0);
        m.bus.put(ROOT + 4 * (LOGICAL >> 25), 4, POINTERS | 0xa);
        m.bus.put(POINTERS, 4, PAGES | 0xa);
        m.bus.put(PAGES, 4, 0x00a00001 | used);
        m68k::Mmu040Registers g;
        g.tc = 0x8000;
        g.urp = g.srp = ROOT;
        g.itt0 = TT_LOW;
        g.dtt0 = 0x0000a020; // copyback
        CHECK(m.cpu.setMmu040Registers(g), "setMmu040Registers()");
        m68k::ControlRegisters c;
        m.cpu.getControlRegisters(c);
        c.cacr = 0x80000000;
        CHECK(m.cpu.setControlRegisters(c), "setControlRegisters()");
        CHECK(m.step(0x2210, 0x4e71, PAGES, 5), "MOVE.L (A0),D1");
        for (int fail = -1; fail <= 2; fail++) { // 0: the root descriptor, 1: the pointer, 2: the locked read
            m.bus.peeks = 0;
            m.bus.failPeek = fail;
            Translation t;
            const bool works = m.cpu.translate(LOGICAL, 5, false, t);
            const bool readable = fail < 0 || (fail == 2 && used);
            CHECK(works == readable && (works || t.fault == TranslationFault::Unreadable) &&
                      (fail >= 0 || m.bus.peeks == (used ? 2 : 3)),
                  "U = %d, peek %d fails: fault %d after %d", used != 0, fail, (int)t.fault, m.bus.peeks);
        }
    }
}

// The locked read of a page descriptor in a line with dirty data, on a fast page: the push goes to the buffer for
// writes, the read to the one for reads, and either can be the Bus. translate() has to say what the search then finds,
// or, if one is a buffer and the other the Bus, Unreadable unless both have the same
void testPushedDescriptor() {
    const uint32_t OLD = 0x00a00001, NEW = 0x00b00001; // U = 0
    enum { SAME, SEPARATE, READ_ONLY, WRITE_ONLY, BUS };
    for (int map = SAME; map <= BUS; map++) {
        for (uint32_t pushed : {NEW, OLD}) {
            for (int lines = 0; lines < 3; lines++) { // dirty: the descriptor; it and the next; the two after it
                Machine m(0);
                static uint8_t buffer[2][0x10000];
                const auto fill = [&](uint32_t v) { // the memory, wherever it is
                    m.bus.put(PAGES, 4, v);
                    for (auto& b : buffer)
                        for (uint32_t i = 0; i < 4; i++) b[(PAGES & 0xffff) + i] = (uint8_t)(v >> (24 - 8 * i));
                };
                const uint32_t root = 0x30000, pointers = 0x30200; // not on the fast page
                fill(pushed);
                m.bus.put(root + 4 * (LOGICAL >> 25), 4, pointers | 0xa);
                m.bus.put(pointers, 4, PAGES | 0xa);
                m.cpu.setFastPage(true, PAGES >> 16, map == WRITE_ONLY || map == BUS ? nullptr : buffer[0],
                                  map == READ_ONLY || map == BUS ? nullptr : buffer[map == SAME ? 0 : 1]);
                m68k::Mmu040Registers g;
                g.tc = 0x8000;
                g.urp = g.srp = root;
                g.itt0 = TT_LOW;
                g.dtt0 = 0x0000a020; // copyback
                CHECK(m.cpu.setMmu040Registers(g), "setMmu040Registers()");
                m68k::ControlRegisters c;
                m.cpu.getControlRegisters(c);
                c.cacr = 0x80000000;
                CHECK(m.cpu.setControlRegisters(c), "setControlRegisters()");
                const uint32_t first = lines == 2 ? PAGES + 4 : PAGES;
                CHECK(m.step(0x2081, 0x4e71, first, 5, lines == 2 ? 0 : pushed), "MOVE.L D1,(A0)");
                if (lines) CHECK(m.step(0x2081, 0x4e71, first + 4, 5, 0), "MOVE.L D1,(A0)");
                fill(OLD); // and the line keeps the other one
                const bool known = map != READ_ONLY && map != WRITE_ONLY;
                Translation before, after;
                m.bus.peeks = 0;
                const bool works = m.cpu.translate(LOGICAL, 5, false, before);
                if (map == WRITE_ONLY) { // the last peek32() is that of the locked read
                    m.bus.failPeek = m.bus.peeks - 1;
                    m.bus.peeks = 0;
                    Translation t;
                    CHECK(!m.cpu.translate(LOGICAL, 5, false, t) && t.fault == TranslationFault::Unreadable &&
                              m.bus.peekFailed,
                          "map %d, line %d: fault %d without the memory", map, lines, (int)t.fault);
                    m.bus.failPeek = -1;
                }
                CHECK(m.step(0x2210, 0x4e71, LOGICAL, 5), "MOVE.L (A0),D1");
                CHECK(m.cpu.translate(LOGICAL, 5, false, after) && after.source == TranslationSource::Atc, "the ATC");
                if (known || pushed == OLD)
                    CHECK(works && before.physical == after.physical, "map %d, line %d: %08x, not %08x", map, lines,
                          before.physical, after.physical);
                else
                    CHECK(!works && before.fault == TranslationFault::Unreadable, "map %d, line %d: fault %d", map,
                          lines, (int)before.fault);
                CHECK(after.physical == ((map == SAME || map == BUS ? pushed : OLD) & 0xfffff000),
                      "map %d, line %d: %08x", map, lines, after.physical);
            }
        }
    }
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68040)) {
        printf("SKIP: no MC68040 in this build\n");
        return 0;
    }
    testFields();
    testLockedRead();
    testPushedDescriptor();
    Counts n;
    for (uint64_t seed = 1; seed <= 6000 && !failures; seed++) runOne(seed, m68k::Model::M68040, n);
    for (uint64_t seed = 1; seed <= 3000 && !failures; seed++) runCached(seed, n);
    printf("%ld accesses, %ld of them instruction fetches. Faults:", n.steps, n.instructions);
    for (long f : n.fault) printf(" %ld", f);
    printf(". Sources:");
    for (long s : n.source) printf(" %ld", s);
    printf(". Cache modes:");
    for (long s : n.mode) printf(" %ld", s);
    printf(". Searches with the page descriptor in the cache: %ld, in a dirty line: %ld, not as in memory: %ld\n",
           n.cached, n.dirty, n.moved);
    if (!failures) {
        for (int i = 0; i < 7; i++) CHECK(n.fault[i] > 100 || i == (int)TranslationFault::Limit, "fault %d is too rare", i);
        for (long s : n.source) CHECK(s > 1000, "a source that is too rare");
        for (long s : n.mode) CHECK(s > 1000, "a cache mode that is too rare");
        CHECK(n.instructions > 1000 && n.cached > 1000 && n.dirty > 1000 && n.moved > 1000, "too few of something");
    }
    for (m68k::Model model : {m68k::Model::M68LC040, m68k::Model::M68EC040}) {
        Counts o;
        for (uint64_t seed = 1; seed <= 1000 && !failures; seed++) runOne(seed, model, o);
        const long atc = o.source[(int)TranslationSource::Atc], tables = o.source[(int)TranslationSource::Tables];
        printf("model %d: %ld accesses, %ld from the ATC, %ld from the tables\n", (int)model, o.steps, atc, tables);
        if (!failures)
            CHECK(model == m68k::Model::M68EC040 ? atc + tables == 0 && o.steps > 5000 : atc > 100 && tables > 1000,
                  "model %d: the sources", (int)model);
    }
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
