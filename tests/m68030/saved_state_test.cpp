// MC68030: a CPU that is saved and loaded after every step continues exactly as one that runs without interruption
// (README, "Saving and restoring state"): CpuState, then MmuState and Cache030State in either order.
//
// Random programs with the MMU and both caches on: operands of all sizes, TAS, CAS, MOVES, MOVEM, the PMMU instructions
// and MOVEC to CACR, on more pages than the ATC has entries, some of them invalid, write-protected or noncachable. One
// machine runs on. The other one is saved after each step and loaded into another Cpu, which still has the state of an
// earlier step, or is new. After each step the clocks, the calls of the Bus with their values, and every field of the
// saved states have to be the same. The test counts what it needs to have met: a full ATC with replaced entries, an
// entry with B, a write that searches again to set M, and valid long words in both caches.
//
// Then the states that the load functions refuse, and that nothing changes then; and a load into a Cpu with fast pages
// and an ATC entry of its own.
#include <stdio.h>
#include <string.h>

#include <memory>
#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68k.h"

namespace {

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

const uint32_t CODE = 0x1000, CODE_END = 0x3000, HANDLER = 0x5000, STACK = 0x7000, ROOT = 0x8000, LOW = 0x8100,
               HIGH = 0x8200, MEMORY = 0x50000;
const int PAGES = 48;                  // of data, at the logical addresses from DATA on
const uint32_t DATA = 0x40000;
const uint32_t TC = 0x80c86600;        // 4 KB pages, IS = 8, two levels of 6 bits

class Memory : public m68k::Bus {
public:
    std::vector<uint8_t> bytes;
    std::vector<uint32_t> calls;
    Memory() : bytes(MEMORY) {}
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | bytes[(a + (uint32_t)i) % MEMORY];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) bytes[(a + (uint32_t)i) % MEMORY] = (uint8_t)v;
    }
    uint32_t log(uint32_t kind, uint32_t a, uint32_t v, int fc) {
        calls.push_back(kind << 4 | (uint32_t)fc);
        calls.push_back(a);
        calls.push_back(v);
        return v;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)log(1, a, get(a, 1), fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)log(2, a, get(a, 2), fc); }
    uint32_t read32(uint32_t a, int fc) override { return log(4, a, get(a, 4), fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { put(a, 1, log(9, a, v, fc)); }
    void write16(uint32_t a, uint16_t v, int fc) override { put(a, 2, log(10, a, v, fc)); }
    void write32(uint32_t a, uint32_t v, int fc) override { put(a, 4, log(12, a, v, fc)); }
    void busLock(bool on) override { log(16, 0, on, 0); }
    bool cacheInhibit(uint32_t a, int fc) override { return log(17, a, a >> 12 == 0x13, fc) != 0; }
};

struct States {
    m68k::CpuState cpu;
    m68k::MmuState mmu;
    m68k::Cache030State cache;
};

void save(const m68k::Cpu& cpu, States& s) {
    cpu.saveState(s.cpu);
    CHECK(cpu.saveMmuState(s.mmu), "saveMmuState()");
    CHECK(cpu.saveCache030State(s.cache), "saveCache030State()");
}

bool load(m68k::Cpu& cpu, const States& s, bool cacheFirst) {
    if (!cpu.loadState(s.cpu)) return false;
    if (cacheFirst) return cpu.loadCache030State(s.cache) && cpu.loadMmuState(s.mmu);
    return cpu.loadMmuState(s.mmu) && cpu.loadCache030State(s.cache);
}

typedef std::vector<uint64_t> Fields;

void add(Fields& f, const m68k::Cache030State::Lines& l) {
    for (uint32_t v : l.tag) f.push_back(v);
    for (uint32_t v : l.data) f.push_back(v);
    f.push_back(l.valid);
}

Fields fields(const m68k::MmuState& s) {
    const m68k::MmuRegisters& r = s.registers;
    Fields f = {s.version, (uint64_t)s.model, r.tc, r.crp, r.srp, r.tt0, r.tt1, r.mmusr, s.atcUsed, s.atcNext};
    for (uint32_t v : s.atcTag) f.push_back(v);
    for (uint32_t v : s.atcData) f.push_back(v);
    return f;
}

Fields fields(const m68k::Cache030State& s) {
    Fields f = {s.version, (uint64_t)s.model};
    add(f, s.inst);
    add(f, s.data);
    return f;
}

Fields fields(const States& s) {
    const m68k::CpuState& c = s.cpu;
    Fields f = {(uint64_t)c.model, c.inactiveSp, c.pc, c.ird, c.irc, c.flagX, c.flagN, c.flagZ, c.flagV, c.flagC,
                c.sflag, c.tflag, (uint64_t)c.imask, c.cycles, (uint64_t)c.ipl, (uint64_t)c.lastIpl, c.nmiPending,
                c.halted, c.stopped, c.faultPc, c.faultNotInstr, c.noTrace, c.curOp, c.vbr, c.sfc, c.dfc, c.t0flag,
                c.mflag, c.otherSsp, c.cacr, c.caar, c.holdAddr, c.holdData, c.holdValid, c.cacheDisabled, c.overlap};
    for (int i = 0; i < 8; i++) {
        f.push_back(c.d[i]);
        f.push_back(c.a[i]);
    }
    const Fields mmu = fields(s.mmu), cache = fields(s.cache);
    f.insert(f.end(), mmu.begin(), mmu.end());
    f.insert(f.end(), cache.begin(), cache.end());
    return f;
}

struct Counts {
    long steps = 0, full = 0, replaced = 0, failed = 0, modified = 0, inst = 0, data = 0, exceptions = 0, stopped = 0;
};

// A program at CODE. Returns the addresses of its instructions
std::vector<uint32_t> writeProgram(Memory& m, mmu_model::Random& r) {
    std::vector<uint32_t> starts;
    uint32_t at = CODE;
    while (at < CODE_END) {
        starts.push_back(at);
        const uint32_t a = (uint32_t)r.below(6), b = (uint32_t)r.below(6), d = (uint32_t)r.below(7);
        const uint32_t fc = 0x10 | (uint32_t)(r.chance(80) ? 5 : r.below(8));
        uint32_t w[5] = {0x4e71, 0, 0, 0, 0};
        int n = 1;
        switch (r.below(26)) {
        case 0: case 1: case 2: w[0] = 0x2010 | d << 9 | a; break;                       // MOVE.L (An),Dn
        case 3: case 4: w[0] = 0x3018 | d << 9 | a; break;                               // MOVE.W (An)+,Dn
        case 5: case 6: w[0] = 0x2080 | a << 9 | d; break;                               // MOVE.L Dn,(An)
        case 7: w[0] = 0x10c0 | a << 9 | d; break;                                       // MOVE.B Dn,(An)+
        case 8: case 9: w[0] = 0x20d8 | a << 9 | b; break;                               // MOVE.L (Ay)+,(Ax)+
        case 10: case 11: w[0] = 0xd190 | d << 9 | a; break;                             // ADD.L Dn,(An)
        case 12: w[0] = 0x4ad0 | a; break;                                               // TAS (An)
        case 13: w[0] = 0x0ed0 | a, w[1] = d << 6 | (d ^ 1), n = 2; break;               // CAS.L Dc,Du,(An)
        case 14: w[0] = 0x0e90 | a, w[1] = d << 12 | (r.chance(50) ? 0x800 : 0), n = 2; break; // MOVES.L
        case 15: w[0] = 0x7e00 | (uint32_t)r.below(8), w[1] = 0x4e7b, w[2] = 0x7000 | (uint32_t)r.below(2), n = 3;
            break;                                                                       // SFC or DFC
        case 16: case 17: { // CACR: mostly both caches on; sometimes frozen, cleared, WA; before it, CAAR
            uint32_t v = 0;
            if (r.chance(90)) v |= 1;
            if (r.chance(90)) v |= 0x100;
            if (r.chance(50)) v |= 0x2000;
            if (r.chance(10)) v |= 2;
            if (r.chance(10)) v |= 0x200;
            if (r.chance(20)) v |= 0x404;
            if (r.chance(5)) v |= 0x808;
            w[0] = 0x2e3c, w[1] = 0, w[2] = v, w[3] = 0x4e7b, w[4] = r.chance(80) ? 0x7002 : 0x7802, n = 5;
            break;
        }
        case 18: if (r.chance(10)) w[0] = 0xf000, w[1] = 0x2400, n = 2; break;           // PFLUSHA
        case 19: w[0] = 0xf010 | a, w[1] = 0x38e0 | fc, n = 2; break;                    // PFLUSH FC,#7,(An)
        case 20: w[0] = 0xf010 | a, w[1] = (r.chance(50) ? 0x2200 : 0x2000) | fc, n = 2; break; // PLOADR, PLOADW
        case 21: w[0] = 0xf010 | a, w[1] = 0x9fc0 | fc, n = 2; break;                    // PTESTR FC,(An),#7,A6
        case 22: w[0] = 0x4cd0 | a, w[1] = 0x000f, n = 2; break;                         // MOVEM.L (An),D0-D3
        case 23: w[0] = 0x203a | d << 9, w[1] = 0x20 + (r.next() & 0x1e), n = 2; break;  // MOVE.L (d16,PC),Dn
        case 24: if (r.chance(20)) w[0] = 0x4e72, w[1] = 0x2600, n = 2; break;           // STOP
        default: w[0] = 0x2000 | d << 9 | 0x20 | a; break;                               // MOVE.L -(An),Dn
        }
        for (int i = 0; i < n; i++, at += 2) m.put(at, 2, w[i]);
    }
    m.put(at, 2, 0x6000); // BRA.W to the start
    m.put(at + 2, 2, CODE - (at + 2));
    return starts;
}

uint32_t randomPage(mmu_model::Random& r) {
    const uint32_t physical = 0x10000 + (uint32_t)r.below(0x40) * 0x1000;
    uint32_t d = physical | 1;
    if (r.chance(10)) d |= 4;     // WP
    if (r.chance(10)) d |= 0x40;  // CI
    if (r.chance(8)) d &= ~3u;    // invalid
    return d;
}

void run(uint64_t seed, int steps, Counts& n) {
    mmu_model::Random r(seed);
    Memory memory[2];
    for (uint32_t a = 0; a < 0x400; a += 4) memory[0].put(a, 4, HANDLER);
    memory[0].put(0, 4, STACK);
    memory[0].put(4, 4, CODE);
    memory[0].put(HANDLER, 2, 0x4e71);
    for (uint32_t a = 0x10000; a < MEMORY; a += 4) memory[0].put(a, 4, r.next());
    memory[0].put(ROOT, 4, LOW | 2);
    memory[0].put(ROOT + 4, 4, HIGH | 2);
    for (uint32_t p = 0; p < 16; p++) memory[0].put(LOW + 4 * p, 4, p << 12 | 1);
    for (uint32_t p = 0; p < (uint32_t)PAGES; p++) memory[0].put(HIGH + 4 * p, 4, randomPage(r));
    const std::vector<uint32_t> starts = writeProgram(memory[0], r);
    memory[1].bytes = memory[0].bytes;

    m68k::Cpu whole(&memory[0]);
    std::unique_ptr<m68k::Cpu> parts[2];
    for (std::unique_ptr<m68k::Cpu>& p : parts) p.reset(new m68k::Cpu(&memory[1]));
    int now = 0;
    m68k::MmuRegisters registers;
    registers.tc = TC;
    registers.crp = 0x7fff000200000000ull | ROOT;
    registers.srp = registers.crp;
    m68k::ControlRegisters control;
    for (m68k::Cpu* c : {&whole, parts[0].get()}) {
        CHECK(c->setModel(m68k::Model::M68030), "setModel()");
        c->reset();
        CHECK(c->setMmuRegisters(registers), "setMmuRegisters()");
        c->getControlRegisters(control);
        control.sfc = control.dfc = 5;
        control.cacr = 0x101;
        CHECK(c->setControlRegisters(control), "setControlRegisters()");
    }

    static States a, b;
    uint8_t next = 0;
    for (int step = 0; step < steps; step++) {
        // From outside, on both: new addresses, a page that changes, the end of an exception or of STOP
        const bool resume = whole.pc() == HANDLER;
        const uint32_t pc = starts[(size_t)r.below((int)starts.size())];
        uint32_t address[6];
        for (uint32_t& x : address) x = DATA + (uint32_t)r.below(PAGES) * 0x1000 + (r.next() & 0xfff);
        const bool change = step % 12 == 0;
        const int page = r.chance(3) ? r.below(PAGES) : -1;
        const uint32_t descriptor = randomPage(r);
        const int level = whole.stopped() && r.chance(50) ? 7 : 0;
        n.exceptions += resume;
        n.stopped += whole.stopped();
        for (int i = 0; i < 2; i++) {
            m68k::Cpu& c = i ? *parts[now] : whole;
            if (resume || change) {
                m68k::Registers regs;
                c.getRegisters(regs);
                for (int k = 0; k < 6 && change; k++) regs.a[k] = address[k];
                if (resume) {
                    regs.pc = pc;
                    regs.prefetch[0] = (uint16_t)memory[i].get(pc, 2);
                    regs.prefetch[1] = (uint16_t)memory[i].get(pc + 2, 2);
                    regs.ssp = STACK;
                    regs.sr = 0x2600;
                }
                if (resume || !c.stopped()) c.setRegisters(regs);
            }
            if (page >= 0) memory[i].put(HIGH + 4 * (uint32_t)page, 4, descriptor);
            c.setIPL(level);
            memory[i].calls.clear();
        }

        const int clocks = whole.step(), others = parts[now]->step();
        CHECK(clocks == others, "seed %d step %d: %d clocks, %d after a load", (int)seed, step, clocks, others);
        CHECK(memory[0].calls == memory[1].calls, "seed %d step %d: other calls of the Bus", (int)seed, step);
        save(whole, a);
        save(*parts[now], b);
        CHECK(fields(a) == fields(b), "seed %d step %d: other states", (int)seed, step);
        if (failures) return;

        now ^= 1;
        if (r.chance(10)) parts[now].reset(new m68k::Cpu(&memory[1]));
        CHECK(load(*parts[now], b, r.chance(50)), "seed %d step %d: load", (int)seed, step);
        States again;
        save(*parts[now], again);
        CHECK(fields(again) == fields(b), "seed %d step %d: load, then save", (int)seed, step);

        n.steps++;
        int valid = 0;
        for (int i = 0; i < 22; i++) {
            valid += a.mmu.atcTag[i] & 1;
            n.failed += (a.mmu.atcData[i] & 8) != 0;
        }
        n.full += valid == 22;
        n.replaced += a.mmu.atcNext != next;
        next = a.mmu.atcNext;
        n.inst += a.cache.inst.valid != 0;
        n.data += a.cache.data.valid != 0;
        // A search that writes a descriptor with M
        for (size_t i = 0; i + 2 < memory[0].calls.size(); i += 3)
            n.modified += memory[0].calls[i] == (12u << 4 | 5) && memory[0].calls[i + 1] - HIGH < 0x100 &&
                          (memory[0].calls[i + 2] & 0x10);
    }
}

// ---------------------------------------------------------------- what is refused

template <class STATE> struct Functions;
template <> struct Functions<m68k::MmuState> {
    static bool save(const m68k::Cpu& c, m68k::MmuState& s) { return c.saveMmuState(s); }
    static bool load(m68k::Cpu& c, const m68k::MmuState& s) { return c.loadMmuState(s); }
};
template <> struct Functions<m68k::Cache030State> {
    static bool save(const m68k::Cpu& c, m68k::Cache030State& s) { return c.saveCache030State(s); }
    static bool load(m68k::Cpu& c, const m68k::Cache030State& s) { return c.loadCache030State(s); }
};

template <class STATE> void expect(m68k::Cpu& cpu, const STATE& s, bool accepted, const char* what) {
    STATE before, after;
    CHECK(Functions<STATE>::save(cpu, before), "%s: save", what);
    CHECK(Functions<STATE>::load(cpu, s) == accepted, "%s: not %s", what, accepted ? "accepted" : "refused");
    CHECK(Functions<STATE>::save(cpu, after), "%s: save", what);
    if (!accepted) CHECK(fields(before) == fields(after), "%s: refused, but something changed", what);
    CHECK(Functions<STATE>::load(cpu, before), "%s: load of the state before", what);
}

// An entry with B whose page is in the data cache: the read hits, but the entry says bus error, also after a load
void testFailedEntry() {
    Memory memory;
    m68k::Cpu cpu(&memory), other(&memory);
    memory.put(0, 4, STACK);
    memory.put(4, 4, CODE);
    memory.put(8, 4, HANDLER);
    memory.put(HANDLER, 2, 0x4e71);
    memory.put(ROOT, 4, LOW | 2);
    memory.put(ROOT + 4, 4, HIGH | 2);
    for (uint32_t p = 0; p < 16; p++) memory.put(LOW + 4 * p, 4, p << 12 | 1);
    memory.put(HIGH, 4, 0x10001);
    const uint16_t program[] = {0x2010, 0xf010, 0x2215, 0x2010}; // MOVE.L (A0),D0; PLOADR #5,(A0); MOVE.L (A0),D0
    for (uint32_t i = 0; i < 4; i++) memory.put(CODE + 2 * i, 2, program[i]);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    cpu.reset();
    m68k::MmuRegisters r;
    r.tc = TC;
    r.crp = r.srp = 0x7fff000200000000ull | ROOT;
    CHECK(cpu.setMmuRegisters(r), "setMmuRegisters()");
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = 0x100;
    CHECK(cpu.setControlRegisters(c), "setControlRegisters()");
    m68k::Registers regs;
    cpu.getRegisters(regs);
    regs.a[0] = DATA;
    cpu.setRegisters(regs);
    cpu.step();
    memory.put(HIGH, 4, 0); // the page is invalid now
    cpu.step();
    States s;
    save(cpu, s);
    CHECK(s.cache.data.valid != 0, "nothing in the data cache");
    CHECK(load(other, s, false), "load");
    for (m68k::Cpu* p : {&cpu, &other}) {
        p->step();
        CHECK(p->pc() == HANDLER, "%s: no bus error", p == &cpu ? "without a load" : "after a load");
    }
}

void testRefused() {
    Memory memory;
    m68k::Cpu cpu(&memory);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    m68k::MmuState mmu;
    CHECK(cpu.saveMmuState(mmu), "saveMmuState()");
    CHECK(mmu.version == m68k::MmuState::VERSION && mmu.model == m68k::Model::M68030, "version and model");
    mmu.registers.tc = TC;
    mmu.atcTag[3] = 0x1234500b; // function code 5
    mmu.atcData[3] = 0x00045607;
    mmu.atcTag[21] = 0x12346003;
    mmu.atcData[21] = 8;
    mmu.atcUsed = 1u << 21 | 1u << 3;
    mmu.atcNext = 21;
    expect(cpu, mmu, true, "an ATC with two entries");
    CHECK(cpu.loadMmuState(mmu), "loadMmuState()");

#define MMU(accepted, change)                                                                                         \
    do {                                                                                                              \
        m68k::MmuState s = mmu;                                                                                       \
        change;                                                                                                       \
        expect(cpu, s, accepted, #change);                                                                            \
    } while (0)
    MMU(false, s.version = 0);
    MMU(false, s.version = 2);
    MMU(false, s.model = m68k::Model::M68020);
    MMU(false, s.registers.tc = 0x80c86610);  // the fields add up to 33
    MMU(true, s.registers.tc = 0x00c86610);   // the same with E = 0
    MMU(false, s.registers.tc = 0x84c86600);
    MMU(false, s.registers.tt0 = 0x8000 | 8);
    MMU(false, s.registers.tt1 = 0x8000 | 0x800);
    MMU(true, s.registers.tt1 = 0x8000);
    MMU(false, s.registers.mmusr = 8);
    MMU(false, s.registers.crp = 1);
    MMU(false, s.registers.srp = 0x0000000400000000ull);
    MMU(true, s.registers.crp = 0x7fff000000001230ull); // DT = 0: PMOVE loads it
    MMU(false, s.atcNext = 22);
    MMU(false, s.atcUsed |= 1u << 22);
    MMU(false, s.atcTag[3] |= 0x10);
    MMU(false, s.atcTag[21] |= 0x80);
    MMU(false, s.atcData[3] |= 0x10);
    MMU(false, s.atcData[3] |= 0x80);
    MMU(false, s.atcData[3] |= 8);
    MMU(false, s.atcData[21] |= 0x100);
    MMU(true, s.atcTag[4] = s.atcTag[3]); // with PMOVEFD and another page size, a program gets there
    MMU(false, for (uint32_t i = 0; i < 22; i++) { s.atcTag[i] = i << 12 | 3; s.atcData[i] = 0; } s.atcUsed = 0);
    MMU(true, for (uint32_t i = 0; i < 22; i++) { s.atcTag[i] = i << 12 | 3; s.atcData[i] = 0; } s.atcUsed = 1);
#undef MMU
    // What is in an entry that is not valid does not matter
    m68k::MmuState odd = mmu, after;
    odd.atcTag[5] = 0xfffffffe;
    odd.atcData[5] = 0xffffffff;
    odd.atcUsed |= 1u << 5;
    CHECK(cpu.loadMmuState(odd), "an entry that is not valid");
    CHECK(cpu.saveMmuState(after) && fields(after) == fields(mmu), "an entry that is not valid is 0");

    m68k::Cache030State cache;
    CHECK(cpu.saveCache030State(cache), "saveCache030State()");
    CHECK(cache.version == m68k::Cache030State::VERSION && cache.model == m68k::Model::M68030, "version and model");
    cache.inst.tag[2] = 0x12345601;
    cache.inst.data[9] = 0x4e714e71;
    cache.inst.valid = 1u << 9;
    cache.data.tag[15] = 0x12345606;
    cache.data.data[63] = 0x01020304;
    cache.data.valid = (uint64_t)1 << 63;
    expect(cpu, cache, true, "two long words");
    CHECK(cpu.loadCache030State(cache), "loadCache030State()");
#define CACHE(accepted, change)                                                                                       \
    do {                                                                                                              \
        m68k::Cache030State s = cache;                                                                                \
        change;                                                                                                       \
        expect(cpu, s, accepted, #change);                                                                            \
    } while (0)
    CACHE(false, s.version = 0);
    CACHE(false, s.version = 2);
    CACHE(false, s.model = m68k::Model::M68020);
    CACHE(false, s.inst.tag[2] |= 2);
    CACHE(false, s.inst.tag[2] |= 0x80);
    CACHE(false, s.data.tag[15] |= 8);
    CACHE(false, s.data.tag[15] |= 0x80);
    CACHE(false, s.data.tag[15] |= 7); // CPU space
#undef CACHE
    m68k::Cache030State loose = cache, saved;
    loose.inst.tag[3] = loose.data.tag[3] = 0xffffffff;
    loose.inst.data[8] = loose.data.data[62] = 0xffffffff;
    CHECK(cpu.loadCache030State(loose), "long words that are not valid");
    CHECK(cpu.saveCache030State(saved) && fields(saved) == fields(cache), "long words that are not valid are 0");

    // loadState() before the others: it empties the caches, and leaves the MMU of a 68030 as it is
    m68k::CpuState state;
    cpu.saveState(state);
    CHECK(cpu.loadState(state), "loadState()");
    CHECK(cpu.saveMmuState(after) && fields(after) == fields(mmu), "loadState() changed the MMU");
    CHECK(cpu.saveCache030State(saved) && saved.inst.valid == 0 && saved.data.valid == 0, "loadState(): caches");

    // Another model
    for (m68k::Model model : {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020, m68k::Model::M68EC020}) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        CHECK(cpu.setModel(model), "setModel()");
        m68k::MmuState m = mmu;
        m68k::Cache030State c = cache;
        CHECK(!cpu.saveMmuState(m) && fields(m) == fields(mmu), "model %d: saveMmuState()", (int)model);
        CHECK(!cpu.saveCache030State(c) && fields(c) == fields(cache), "model %d: saveCache030State()", (int)model);
        CHECK(!cpu.loadMmuState(mmu) && !cpu.loadCache030State(cache), "model %d: load", (int)model);
        m.model = c.model = model;
        CHECK(!cpu.loadMmuState(m) && !cpu.loadCache030State(c), "model %d: load of that model", (int)model);
    }
}

// MOVE.L (A0),D1 and MOVE.L D2,(A1) in turn, with A0 = DATA and A1 = DATA + 8. No setRegisters() between them, which
// would also make the Cpu forget host pointers
void startMoves(m68k::Cpu& cpu, Memory& memory) {
    for (uint32_t at = CODE; at < CODE + 0x40; at += 4) memory.put(at, 4, 0x22102282);
    m68k::Registers regs;
    cpu.getRegisters(regs);
    regs.pc = CODE;
    regs.sr = 0x2700;
    regs.ssp = STACK;
    regs.a[0] = DATA;
    regs.a[1] = DATA + 8;
    regs.d[2] = 0x33333333;
    regs.prefetch[0] = 0x2210;
    regs.prefetch[1] = 0x2282;
    cpu.setRegisters(regs);
}

uint32_t d1(const m68k::Cpu& cpu) {
    m68k::Registers regs;
    cpu.getRegisters(regs);
    return regs.d[1];
}

// loadMmuState() alone, without loadState(), into a Cpu that has run: its ATC entry had led it to a fast page, and the
// new entry leads to another one, in host memory that only this Cpu has
void testOwnState() {
    static uint8_t pages[2][2][0x10000]; // [Cpu][physical page 1 or 2]
    Memory memory[2];
    std::unique_ptr<m68k::Cpu> cpus[2];
    for (int i = 0; i < 2; i++) {
        memory[i].put(ROOT, 4, LOW | 2);
        memory[i].put(ROOT + 4, 4, HIGH | 2);
        for (uint32_t p = 0; p < 16; p++) memory[i].put(LOW + 4 * p, 4, p << 12 | 1);
        memory[i].put(HIGH, 4, (i ? 0x10000 : 0x20000) | 0x59); // CI, M, U
        cpus[i].reset(new m68k::Cpu(&memory[i]));
        m68k::Cpu& cpu = *cpus[i];
        CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
        for (int p = 0; p < 2; p++) {
            memset(pages[i][p], 0x10 * (i + 1) + p + 1, sizeof pages[i][p]);
            cpu.setFastPage(true, p + 1, pages[i][p], pages[i][p]);
        }
        m68k::MmuRegisters g;
        g.tc = TC;
        g.crp = g.srp = 0x7fff000200000000ull | ROOT;
        CHECK(cpu.setMmuRegisters(g), "setMmuRegisters()");
        startMoves(cpu, memory[i]);
        for (int k = 0; k < 6; k++) cpu.step();
        CHECK(d1(cpu) == (i ? 0x21212121u : 0x12121212u) && pages[i][i ? 0 : 1][8] == 0x33, "Cpu %d: moves", i);
    }
    m68k::MmuState mmu;
    CHECK(cpus[0]->saveMmuState(mmu) && cpus[1]->loadMmuState(mmu), "the MMU");
    cpus[1]->step();
    CHECK(d1(*cpus[1]) == 0x22222222, "a read after a load: %08x", d1(*cpus[1]));
    CHECK(pages[1][1][8] == 0x22, "written too early");
    cpus[1]->step();
    CHECK(pages[1][1][8] == 0x33, "a write after a load");
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030)) {
        printf("SKIP: no MC68030 in this build\n");
        return 0;
    }
    testRefused();
    testFailedEntry();
    testOwnState();
    Counts n;
    for (uint64_t seed = 1; seed <= 40 && !failures; seed++) run(seed, 1000, n);
    printf("%ld steps: ATC full after %ld, the pointer moved in %ld, %ld entries with B, %ld searches that set M, "
           "valid instructions after %ld, valid data after %ld, %ld exceptions, stopped before %ld\n",
           n.steps, n.full, n.replaced, n.failed, n.modified, n.inst, n.data, n.exceptions, n.stopped);
    if (!failures)
        CHECK(n.full > 1000 && n.replaced > 500 && n.failed > 1000 && n.modified > 500 && n.inst > 1000 &&
                  n.data > 1000 && n.exceptions > 100 && n.stopped > 100,
              "too few of something");
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
