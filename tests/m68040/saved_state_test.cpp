// MC68040: a CPU that is saved and loaded after every step continues exactly as one that runs without interruption
// (README, "Saving and restoring state"): CpuState, then Mmu040State, Cache040State and Fpu040State in any order.
//
// Random programs with both MMUs, both caches and the FPU on: operands of all sizes, TAS, CAS, MOVES, MOVEM, MOVE16,
// PFLUSH, PTEST, CINV, CPUSH, MOVEC to CACR, FP instructions with enabled exceptions, FSAVE and FRESTORE, on pages of
// all cache modes, some of them invalid or write-protected. The translation tables are on a copyback page, and
// programs write there too. One machine runs on. The other one is saved after each step and loaded into another Cpu,
// with an M68040Unit and an M68040Fpu of its own, which still has the state of an earlier step, or is new. After each
// step the clocks, the calls of the Bus with their values, and every field of the saved states have to be the same. The
// test counts what it needs to have met.
//
// The same on the 68LC040 and 68EC040, without the FPU. Then the states that the load functions refuse, and that nothing
// changes then; and a load into a Cpu with fast pages, an ATC entry and a dirty line of its own.
#include <stdio.h>
#include <string.h>

#include <memory>
#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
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

const uint32_t CODE = 0x1000, CODE_END = 0x3000, HANDLER = 0x5000, STACK = 0x7000, ROOT = 0x8000, POINTERS = 0x8200,
               LOW = 0x8400, HIGH = 0x8500, MEMORY = 0x50000;
const int PAGES = 64; // of data, at the logical addresses from DATA on
const uint32_t DATA = 0x40000;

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
    m68k::Mmu040State mmu;
    m68k::Cache040State cache;
    m68k::Fpu040State fpu;
};

struct Machine {
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
    m68k::Cpu cpu;
    const m68k::Model model;
    explicit Machine(m68k::Bus* bus, m68k::Model as = m68k::Model::M68040) : cpu(bus), model(as) {
        CHECK(cpu.set68040(&unit, hasFpu() ? &fpu : nullptr), "set68040()");
    }
    bool hasFpu() const { return model == m68k::Model::M68040; }
};

void save(const Machine& m, States& s) {
    m.cpu.saveState(s.cpu);
    CHECK(m.cpu.saveMmu040State(s.mmu), "saveMmu040State()");
    CHECK(m.cpu.saveCache040State(s.cache), "saveCache040State()");
    if (m.hasFpu()) m.fpu.saveState(s.fpu); // if not, what it was: 0
}

bool load(Machine& m, const States& s, int order) {
    if (!m.cpu.loadState(s.cpu)) return false;
    bool ok = true;
    for (int i = 0; i < 3; i++) {
        switch ((order + i) % 3) {
        case 0: ok = m.cpu.loadMmu040State(s.mmu) && ok; break;
        case 1: ok = m.cpu.loadCache040State(s.cache) && ok; break;
        default: ok = (!m.hasFpu() || m.fpu.loadState(s.fpu)) && ok; break;
        }
    }
    return ok;
}

typedef std::vector<uint64_t> Fields;

void add(Fields& f, const m68k::Mmu040State::Atc& a) {
    for (uint32_t v : a.tag) f.push_back(v);
    for (uint32_t v : a.data) f.push_back(v);
    f.push_back(a.counter);
}

void add(Fields& f, const m68k::Cache040State::Lines& l) {
    for (uint32_t v : l.tag) f.push_back(v);
    for (const auto& line : l.data)
        for (uint32_t v : line) f.push_back(v);
    f.push_back(l.counter);
}

Fields fields(const m68k::Mmu040State& s) {
    const m68k::Mmu040Registers& r = s.registers;
    Fields f = {s.version, (uint64_t)s.model, r.tc, r.urp, r.srp, r.itt0, r.itt1, r.dtt0, r.dtt1, r.mmusr};
    add(f, s.inst);
    add(f, s.data);
    return f;
}

Fields fields(const m68k::Cache040State& s) {
    Fields f = {s.version, (uint64_t)s.model, s.busBusy, s.fpuBusy};
    add(f, s.inst);
    add(f, s.data);
    return f;
}

Fields fields(const m68k::Fpu040State& s) {
    Fields f = {s.version, s.fpcr, s.fpsr, s.fpiar, s.used, s.pending};
    for (const m68k::FpuExtended& x : s.fp) {
        f.push_back(x.signExp);
        f.push_back(x.mant);
    }
    for (uint32_t v : s.frame) f.push_back(v);
    return f;
}

Fields fields(const States& s) {
    const m68k::CpuState& c = s.cpu;
    Fields f = {(uint64_t)c.model, c.inactiveSp, c.pc, c.ird, c.irc, c.flagX, c.flagN, c.flagZ, c.flagV, c.flagC,
                c.sflag, c.tflag, (uint64_t)c.imask, c.cycles, (uint64_t)c.ipl, (uint64_t)c.lastIpl, c.nmiPending,
                c.halted, c.stopped, c.faultPc, c.faultNotInstr, c.noTrace, c.curOp, c.vbr, c.sfc, c.dfc, c.t0flag,
                c.mflag, c.otherSsp, c.cacr, c.caar, c.overlap, c.failedFetch, c.failedFetchAtc};
    for (int i = 0; i < 8; i++) {
        f.push_back(c.d[i]);
        f.push_back(c.a[i]);
    }
    for (const Fields& part : {fields(s.mmu), fields(s.cache), fields(s.fpu)}) f.insert(f.end(), part.begin(), part.end());
    return f;
}

struct Counts {
    long steps = 0, full = 0, replaced = 0, failed = 0, modified = 0, inst = 0, dirty = 0, dirtyTables = 0, evicted = 0,
         pending = 0, unimplemented = 0, busy = 0, null = 0, exceptions = 0, stopped = 0, busBusy = 0, fpuBusy = 0;
};

// A program at CODE. Returns the addresses of its instructions
std::vector<uint32_t> writeProgram(Memory& m, mmu040::Random& r) {
    std::vector<uint32_t> starts;
    uint32_t at = CODE;
    while (at < CODE_END) {
        starts.push_back(at);
        const uint32_t a = (uint32_t)r.below(6), b = (uint32_t)r.below(6), d = (uint32_t)r.below(7);
        const uint32_t n1 = (uint32_t)r.below(8), n2 = (uint32_t)r.below(8);
        uint32_t w[5] = {0x4e71, 0, 0, 0, 0};
        int n = 1;
        switch (r.below(40)) {
        case 0: case 1: case 2: w[0] = 0x2010 | d << 9 | a; break;                       // MOVE.L (An),Dn
        case 3: case 4: w[0] = 0x3018 | d << 9 | a; break;                               // MOVE.W (An)+,Dn
        case 5: case 6: w[0] = 0x2080 | a << 9 | d; break;                               // MOVE.L Dn,(An)
        case 7: w[0] = 0x10c0 | a << 9 | d; break;                                       // MOVE.B Dn,(An)+
        case 8: case 9: w[0] = 0x20d8 | a << 9 | b; break;                               // MOVE.L (Ay)+,(Ax)+
        case 10: case 11: w[0] = 0xd190 | d << 9 | a; break;                             // ADD.L Dn,(An)
        case 12: w[0] = 0x4ad0 | a; break;                                               // TAS (An)
        case 13: w[0] = 0x0ed0 | a, w[1] = d << 6 | (d ^ 1), n = 2; break;               // CAS.L Dc,Du,(An)
        case 14: w[0] = 0x0e90 | a, w[1] = d << 12 | (r.chance(50) ? 0x800 : 0), n = 2; break; // MOVES.L
        case 15: { // MOVE.L #fc,D7, MOVEC D7,SFC or DFC
            w[0] = 0x7e00 | (r.chance(80) ? (r.chance(50) ? 1u : 5u) : n1), w[1] = 0x4e7b;
            w[2] = 0x7000 | (uint32_t)r.below(2), n = 3;
            break;
        }
        case 16: // MOVE.L #x,D7, MOVEC D7,CACR
            w[0] = 0x2e3c, w[1] = r.chance(90) ? 0x8000 : 0, w[2] = r.chance(90) ? 0x8000 : 0, w[3] = 0x4e7b,
            w[4] = 0x7002, n = 5;
            break;
        case 17: w[0] = 0xf500 | (uint32_t)r.below(r.chance(10) ? 4 : 2) << 3 | a; break; // PFLUSH
        case 18: w[0] = (r.chance(50) ? 0xf548 : 0xf568) | a; break;                     // PTESTW, PTESTR
        case 19: { // CPUSH, seldom CINV; line or page, seldom all
            const uint32_t scope = r.chance(5) ? 3 : 1 + (uint32_t)r.below(2);
            w[0] = 0xf400 | (1 + (uint32_t)r.below(3)) << 6 | (r.chance(80) ? 0x20 : 0) | scope << 3 | a;
            break;
        }
        case 20: case 21: w[0] = 0xf620 | a, w[1] = 0x8000 | b << 12, n = 2; break;      // MOVE16 (Ax)+,(Ay)+
        case 22: w[0] = 0x4cd0 | a, w[1] = 0x000f, n = 2; break;                         // MOVEM.L (An),D0-D3
        case 23: w[0] = 0x48d0 | a, w[1] = 0x00f0, n = 2; break;                         // MOVEM.L D4-D7,(An)
        case 24: w[0] = 0x203a | d << 9, w[1] = 0x20 + (r.next() & 0x1e), n = 2; break;  // MOVE.L (d16,PC),Dn
        case 25: if (r.chance(20)) w[0] = 0x4e72, w[1] = 0x2600, n = 2; break;           // STOP
        case 26: case 27: { // ORI.L #0,(xxx).L: a descriptor becomes dirty, and keeps its value
            w[0] = 0x00b9, w[1] = 0, w[2] = 0, w[3] = 0, w[4] = HIGH + 4 * (uint32_t)r.below(PAGES), n = 5;
            break;
        }
        case 28: w[0] = 0xf210 | a, w[1] = 0x4022 | n1 << 7, n = 2; break;               // FADD.L (An),FPn
        case 29: w[0] = 0xf210 | a, w[1] = 0x4420 | n1 << 7, n = 2; break;               // FDIV.S (An),FPn
        case 30: w[0] = 0xf210 | a, w[1] = 0x7400 | n1 << 7, n = 2; break;               // FMOVE.D FPn,(An)
        case 31: w[0] = 0xf210 | a, w[1] = (r.chance(50) ? 0x4800 : 0x6000) | n1 << 7, n = 2; break; // .X in, .L out
        case 32: w[0] = 0xf200, w[1] = n2 << 10 | n1 << 7 | (r.chance(50) ? 0x23 : 0x0e), n = 2; break; // FMUL, FSIN
        case 33: w[0] = 0xf210 | a, w[1] = 0x4c00 | n1 << 7, n = 2; break;               // FMOVE.P (An),FPn
        case 34: w[0] = 0xf23c, w[1] = 0x9000, w[2] = 0, w[3] = r.chance(60) ? (r.next() & 0xff00) : 0, n = 4;
            break;                                                                       // FMOVE.L #x,FPCR
        case 35: w[0] = 0xf280 | (uint32_t)r.below(32), w[1] = 2, n = 2; break;          // FBcc to the next one
        case 36: case 37: w[0] = 0xf327; break;                                          // FSAVE -(A7)
        case 38: w[0] = 0xf35f; break;                                                   // FRESTORE (A7)+
        default: // MOVE.L -(An),Dn, or CLR.L -(A7), FRESTORE (A7)+: the FPU as after its reset
            w[0] = 0x2000 | d << 9 | 0x20 | a;
            if (r.chance(30)) w[0] = 0x42a7, w[1] = 0xf35f, n = 2;
            break;
        }
        for (int i = 0; i < n; i++, at += 2) m.put(at, 2, w[i]);
    }
    m.put(at, 2, 0x6000); // BRA.W to the start
    m.put(at + 2, 2, CODE - (at + 2));
    return starts;
}

uint32_t randomPage(mmu040::Random& r) {
    const uint32_t physical = 0x10000 + (uint32_t)r.below(0x40) * 0x1000;
    uint32_t d = physical | 1 | (r.chance(70) ? 0x20u : (uint32_t)r.below(4) << 5); // mostly copyback
    if (r.chance(10)) d |= 4;    // W
    if (r.chance(10)) d |= 0x80; // S
    if (r.chance(20)) d |= 0x400; // G
    if (r.chance(8)) d &= ~3u;   // invalid
    return d;
}

void run(uint64_t seed, int steps, m68k::Model model, Counts& n) {
    const bool paged = model != m68k::Model::M68EC040;
    mmu040::Random r(seed);
    Memory memory[2];
    for (uint32_t a = 0; a < 0x400; a += 4) memory[0].put(a, 4, HANDLER);
    memory[0].put(0, 4, STACK);
    memory[0].put(4, 4, CODE);
    memory[0].put(HANDLER, 2, 0x4e71);
    for (uint32_t a = 0x10000; a < MEMORY; a += 4) memory[0].put(a, 4, r.next());
    memory[0].put(ROOT, 4, POINTERS | 2);
    memory[0].put(POINTERS, 4, LOW | 2);
    memory[0].put(POINTERS + 4, 4, HIGH | 2);
    for (uint32_t p = 0; p < 64; p++) memory[0].put(LOW + 4 * p, 4, p < 16 ? p << 12 | 0x21 : 0); // copyback
    for (uint32_t p = 0; p < (uint32_t)PAGES; p++) memory[0].put(HIGH + 4 * p, 4, randomPage(r));
    const std::vector<uint32_t> starts = writeProgram(memory[0], r);
    memory[1].bytes = memory[0].bytes;

    Machine whole(&memory[0], model);
    std::unique_ptr<Machine> parts[2];
    for (std::unique_ptr<Machine>& p : parts) p.reset(new Machine(&memory[1], model));
    int now = 0;
    m68k::Mmu040Registers registers;
    registers.tc = 0x8000;
    registers.urp = registers.srp = ROOT;
    if (!paged) { // access control registers for all addresses: copyback, and cached instructions
        registers.dtt0 = 0x00ffc020;
        registers.itt0 = 0x00ffc000;
    }
    for (Machine* m : {&whole, parts[0].get()}) {
        CHECK(m->cpu.setModel(model), "setModel()");
        m->cpu.reset();
        CHECK(m->cpu.setMmu040Registers(registers), "setMmu040Registers()");
        m68k::ControlRegisters control;
        m->cpu.getControlRegisters(control);
        control.sfc = control.dfc = 5;
        control.cacr = 0x80008000;
        CHECK(m->cpu.setControlRegisters(control), "setControlRegisters()");
    }

    static States a, b, again, last;
    if (!whole.hasFpu()) a.fpu = b.fpu = again.fpu = last.fpu = m68k::Fpu040State();
    save(whole, last);
    for (int step = 0; step < steps; step++) {
        // From outside, on both: new addresses, a page that changes in memory, the end of an exception or of STOP
        const bool resume = whole.cpu.pc() == HANDLER;
        const uint32_t pc = starts[(size_t)r.below((int)starts.size())];
        uint32_t address[6];
        for (uint32_t& x : address)
            x = DATA + (uint32_t)r.below(paged ? PAGES : 8) * 0x1000 + (r.next() & (r.chance(50) ? 0xffc : r.chance(50) ? 0xfff : 0xf0));
        const bool change = step % 12 == 0;
        const int page = r.chance(3) ? r.below(PAGES) : -1;
        const uint32_t descriptor = randomPage(r);
        const int level = whole.cpu.stopped() && r.chance(50) ? 7 : 0;
        n.exceptions += resume;
        n.stopped += whole.cpu.stopped();
        for (int i = 0; i < 2; i++) {
            m68k::Cpu& c = i ? parts[now]->cpu : whole.cpu;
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

        const int clocks = whole.cpu.step(), others = parts[now]->cpu.step();
        CHECK(clocks == others, "seed %d step %d: %d clocks, %d after a load", (int)seed, step, clocks, others);
        CHECK(memory[0].calls == memory[1].calls, "seed %d step %d: other calls of the Bus", (int)seed, step);
        save(whole, a);
        save(*parts[now], b);
        CHECK(fields(a) == fields(b), "seed %d step %d: other states", (int)seed, step);
        CHECK(!whole.cpu.halted(), "seed %d step %d: halted", (int)seed, step);
        if (failures) return;

        now ^= 1;
        if (r.chance(10)) parts[now].reset(new Machine(&memory[1], model));
        CHECK(load(*parts[now], b, r.below(3)), "seed %d step %d: load", (int)seed, step);
        save(*parts[now], again);
        CHECK(fields(again) == fields(b), "seed %d step %d: load, then save", (int)seed, step);
        CHECK(parts[now]->cpu.hasDirtyCacheLines() == whole.cpu.hasDirtyCacheLines(), "dirty lines");

        n.steps++;
        bool full = false;
        for (int i = 0; i < 64; i++) {
            const uint32_t* const set = &a.mmu.data.tag[i & ~3];
            const bool isFull = (set[0] & set[1] & set[2] & set[3] & 1) != 0;
            full = full || isFull;
            n.failed += a.mmu.data.tag[i] && !(a.mmu.data.data[i] & 1);
            n.replaced += isFull && last.mmu.data.tag[i] && a.mmu.data.tag[i] != last.mmu.data.tag[i];
        }
        n.full += full;
        bool dirty = false, tables = false, inst = false;
        for (int i = 0; i < 256; i++) {
            const uint32_t tag = a.cache.data.tag[i], old = last.cache.data.tag[i];
            dirty = dirty || (tag & 0x1e);
            tables = tables || ((tag & 0x1e) && ((tag & 0xfffffc00) | (uint32_t)(i / 4) << 4) - HIGH < 0x100);
            n.evicted += (tag & 1) && (old & 0x1e) && ((tag ^ old) & 0xfffffc00);
            inst = inst || a.cache.inst.tag[i];
        }
        n.dirty += dirty;
        n.dirtyTables += tables;
        n.inst += inst;
        n.busBusy += a.cache.busBusy != 0;
        n.fpuBusy += a.cache.fpuBusy != 0;
        n.pending += a.fpu.pending != 0;
        n.unimplemented += (a.fpu.frame[0] >> 16 & 0xff) == 48;
        n.busy += (a.fpu.frame[0] >> 16 & 0xff) == 96;
        n.null += a.fpu.frame[0] == 0;
        for (size_t i = 0; i + 2 < memory[0].calls.size(); i += 3) // a search that writes a descriptor with M
            n.modified += memory[0].calls[i] == (12u << 4 | 5) && memory[0].calls[i + 1] - HIGH < 0x100 &&
                          (memory[0].calls[i + 2] & 0x10);
        last = a;
    }
}

// ---------------------------------------------------------------- what is refused

bool saveOf(const Machine& m, m68k::Mmu040State& s) { return m.cpu.saveMmu040State(s); }
bool saveOf(const Machine& m, m68k::Cache040State& s) { return m.cpu.saveCache040State(s); }
bool saveOf(const Machine& m, m68k::Fpu040State& s) { return m.fpu.saveState(s), true; }
bool loadOf(Machine& m, const m68k::Mmu040State& s) { return m.cpu.loadMmu040State(s); }
bool loadOf(Machine& m, const m68k::Cache040State& s) { return m.cpu.loadCache040State(s); }
bool loadOf(Machine& m, const m68k::Fpu040State& s) { return m.fpu.loadState(s); }

template <class STATE> void expect(Machine& m, const STATE& s, bool accepted, const char* what) {
    static STATE before, after;
    CHECK(saveOf(m, before), "%s: save", what);
    CHECK(loadOf(m, s) == accepted, "%s: not %s", what, accepted ? "accepted" : "refused");
    CHECK(saveOf(m, after), "%s: save", what);
    if (accepted) CHECK(fields(after) == fields(s), "%s: accepted, but not the same", what);
    else CHECK(fields(before) == fields(after), "%s: refused, but something changed", what);
    CHECK(loadOf(m, before), "%s: load of the state before", what);
}
#define EXPECT(state, accepted, change)                                                                               \
    do {                                                                                                              \
        auto s = state;                                                                                               \
        change;                                                                                                       \
        expect(m, s, accepted, #change);                                                                              \
    } while (0)

void testMmu(Machine& m) {
    static m68k::Mmu040State mmu, odd, after;
    CHECK(m.cpu.saveMmu040State(mmu), "saveMmu040State()");
    CHECK(mmu.version == m68k::Mmu040State::VERSION && mmu.model == m68k::Model::M68040, "version and model");
    mmu.registers.tc = 0x8000;
    mmu.data.tag[4 * 5 + 1] = 0x12345003; // set 5, supervisor
    mmu.data.data[4 * 5 + 1] = 0x000456b5;
    mmu.data.tag[4 * 5 + 2] = 0x22345001; // a failed search below a descriptor with W
    mmu.data.data[4 * 5 + 2] = 4;
    mmu.inst.tag[63] = 0x0001f001;
    mmu.inst.data[63] = 0x800;
    mmu.inst.tag[4 * 3] = 0x00006001; // made with pages of 8 Kbytes: the set has bits 16-13
    mmu.inst.data[4 * 3] = 0x00002001;
    mmu.data.counter = 3;
    mmu.inst.counter = 2;
    expect(m, mmu, true, "ATCs with entries");
    CHECK(m.cpu.loadMmu040State(mmu), "loadMmu040State()");
    EXPECT(mmu, false, s.version = 0);
    EXPECT(mmu, false, s.version = 2);
    EXPECT(mmu, false, s.model = m68k::Model::M68030);
    EXPECT(mmu, false, s.registers.tc |= 1);
    EXPECT(mmu, false, s.registers.urp = 0x100);
    EXPECT(mmu, false, s.registers.srp = 0x100);
    EXPECT(mmu, false, s.registers.itt0 = 1);
    EXPECT(mmu, false, s.registers.itt1 = 1);
    EXPECT(mmu, false, s.registers.dtt0 = 1);
    EXPECT(mmu, false, s.registers.dtt1 = 1);
    EXPECT(mmu, false, s.registers.mmusr = 8);
    EXPECT(mmu, false, s.data.counter = 4);
    EXPECT(mmu, false, s.inst.counter = 4);
    EXPECT(mmu, false, s.data.tag[21] |= 4);
    EXPECT(mmu, false, s.data.tag[21] |= 0x800);
    EXPECT(mmu, false, s.data.tag[21] ^= 0x1000);       // another set
    EXPECT(mmu, false, s.inst.tag[12] = 0x00007001);    // bits 16-13 are those of the set, but bit 12 is 1
    EXPECT(mmu, false, s.inst.tag[12] = 0x00008001);    // bit 12 is 0, but bits 16-13 are those of set 4
    EXPECT(mmu, false, s.inst.data[12] = 0x00003001);   // nor is bit 12 of the physical address 0
    EXPECT(mmu, true, s.inst.tag[12] = 0x00003001);
    EXPECT(mmu, true, s.inst.tag[12] = 0x00003001; s.inst.data[12] = 0x00003001);
    EXPECT(mmu, false, s.data.tag[22] = s.data.tag[21]); // twice the same address
    EXPECT(mmu, true, s.data.tag[22] = s.data.tag[21] ^ 2);
    EXPECT(mmu, false, s.data.data[21] |= 2);           // T
    EXPECT(mmu, false, s.data.data[21] |= 8);           // U
    EXPECT(mmu, false, s.data.data[21] |= 0x800);       // B with R
    EXPECT(mmu, false, s.data.data[22] |= 0x20);        // a cache mode without R
    EXPECT(mmu, false, s.data.data[22] |= 0x800);       // B with W
    odd = mmu;
    odd.data.tag[0] = 0xfffffffe;
    odd.data.data[0] = 0xffffffff;
    CHECK(m.cpu.loadMmu040State(odd), "an entry that is not valid");
    CHECK(m.cpu.saveMmu040State(after) && fields(after) == fields(mmu), "an entry that is not valid is 0");
}

void testCache(Machine& m) {
    static m68k::Cache040State cache, odd, after;
    CHECK(m.cpu.saveCache040State(cache), "saveCache040State()");
    CHECK(cache.version == m68k::Cache040State::VERSION && cache.model == m68k::Model::M68040, "version and model");
    CHECK(!m.cpu.hasDirtyCacheLines(), "dirty lines at the start");
    cache.data.tag[4 * 9 + 2] = 0x12345400 | 0x0b; // valid, long words 0 and 2 dirty
    cache.data.tag[4 * 9 + 3] = 0x22345401;
    for (uint32_t i = 0; i < 4; i++) cache.data.data[4 * 9 + 2][i] = 0x01020304 * (i + 1);
    cache.inst.tag[255] = 0x12345401;
    cache.inst.data[255][3] = 0x4e714e71;
    cache.data.counter = 3;
    cache.inst.counter = 1;
    cache.busBusy = 6;
    cache.fpuBusy = 255;
    expect(m, cache, true, "lines");
    CHECK(m.cpu.loadCache040State(cache) && m.cpu.hasDirtyCacheLines(), "loadCache040State()");
    EXPECT(cache, false, s.version = 0);
    EXPECT(cache, false, s.version = 2);
    EXPECT(cache, false, s.model = m68k::Model::M68030);
    EXPECT(cache, false, s.data.counter = 4);
    EXPECT(cache, false, s.inst.counter = 4);
    EXPECT(cache, false, s.busBusy = 7);
    EXPECT(cache, false, s.data.tag[38] |= 0x20);
    EXPECT(cache, false, s.data.tag[38] |= 0x200);
    EXPECT(cache, false, s.inst.tag[255] |= 0x20);
    EXPECT(cache, false, s.inst.tag[255] |= 2);              // a dirty instruction line
    EXPECT(cache, false, s.inst.tag[0] = 2);
    EXPECT(cache, false, s.data.tag[38] &= ~1u);             // dirty, but not valid
    EXPECT(cache, false, s.data.tag[39] = 0x12345401);       // twice the same address, one of them clean
    EXPECT(cache, false, s.inst.tag[253] = s.inst.tag[255]);
    EXPECT(cache, true, s.data.tag[38] |= 0x1e);
    odd = cache;
    odd.data.tag[0] = odd.inst.tag[0] = 0xffffffe0;
    odd.data.data[0][0] = odd.inst.data[0][0] = 1;
    CHECK(m.cpu.loadCache040State(odd), "lines that are not valid");
    CHECK(m.cpu.saveCache040State(after) && fields(after) == fields(cache), "lines that are not valid are 0");
}

void testFpu(Machine& m) {
    static m68k::Fpu040State null, idle, unimp, busy, odd, after;
    m.fpu.saveState(null);
    CHECK(null.version == m68k::Fpu040State::VERSION && !null.used && !null.pending && !null.frame[0], "after reset");
    EXPECT(null, true, (void)s);
    EXPECT(null, false, s.fpcr = 0x8000);
    EXPECT(null, false, s.fpsr = 0x01000000);
    EXPECT(null, false, s.fpiar = 0x1234);
    EXPECT(null, false, s.version = 0);
    EXPECT(null, false, s.version = 2);
    EXPECT(null, false, s.used = 1);
    EXPECT(null, false, s.used = 2);
    EXPECT(null, false, s.pending = 48);
    EXPECT(null, false, s.fpcr = 1);
    EXPECT(null, false, s.fpcr = 0x10000);
    EXPECT(null, false, s.fpsr = 1);
    EXPECT(null, false, s.frame[0] = 0x00300000);
    idle = null;
    idle.used = 1;
    idle.frame[0] = 0x41000000;
    EXPECT(idle, true, (void)s);
    EXPECT(idle, true, s.fpcr = 0xfff0; s.fpsr = 0x0ffffff8; s.fpiar = 0x1234; s.fp[7].mant = 1; s.fp[0].signExp = 0x8001);
    EXPECT(idle, false, s.used = 0);
    EXPECT(idle, false, s.pending = 50);
    EXPECT(idle, false, s.frame[0] = 0x40000000);
    EXPECT(idle, false, s.frame[0] = 0x41040000);
    unimp = idle;
    unimp.frame[0] = 0x41300000;
    unimp.frame[4] = 0x44a00000; // FDIV.S <ea>,FP1
    unimp.frame[6] = 0x04000000; // E1
    unimp.pending = 50;
    EXPECT(unimp, true, (void)s);
    EXPECT(unimp, true, s.pending = 0);
    EXPECT(unimp, true, s.pending = 48);
    EXPECT(unimp, true, s.pending = 54);
    EXPECT(unimp, false, s.pending = 47);
    EXPECT(unimp, false, s.pending = 55); // only with a BUSY frame
    EXPECT(unimp, false, s.used = 0);
    EXPECT(unimp, false, s.frame[6] = 0); // no exception in the frame
    EXPECT(unimp, false, s.frame[0] = 0x40300000);
    busy = idle;
    busy.frame[0] = 0x41600000;
    busy.frame[16] = 0x4c220000; // FADD.P <ea>,FP0: packed
    busy.frame[18] = 0x04000000;
    busy.pending = 55;
    EXPECT(busy, true, (void)s);
    EXPECT(busy, true, s.frame[16] = 0x6c000000); // FMOVE.P FP0,<ea>{#k}
    EXPECT(busy, true, s.frame[16] = 0x7c000000); // the same with {Dn}
    EXPECT(busy, false, s.frame[16] = 0x44220000); // FADD.S, both operands normalized: not vector 55
    EXPECT(busy, true, s.frame[16] = 0x44220000; s.pending = 54);
    EXPECT(busy, true, s.frame[16] = 0x44220000; s.frame[15] = 0x80000000); // STAG: denormalized
    EXPECT(busy, true, s.frame[16] = 0x44220000; s.frame[17] = 0x80000000); // DTAG
    EXPECT(busy, false, s.frame[16] = 0x44220000; s.frame[15] = s.frame[17] = 0x60000000); // NANs
    // The same in an UNIMP frame: what is after its end does not count
    EXPECT(busy, false, s.frame[0] = 0x41300000; s.frame[4] = 0x4c220000; s.frame[6] = 0x04000000);
    EXPECT(busy, false, s.pending = 56);
    EXPECT(busy, false, s.frame[18] = 0x02000000); // with E3 it is never vector 55
    EXPECT(busy, false, s.frame[18] = 0x06000000);
    EXPECT(busy, true, s.frame[18] = 0x06000000; s.pending = 53);
    EXPECT(busy, true, s.frame[18] = 0x02000000; s.pending = 53);
    EXPECT(busy, false, s.frame[18] = 0);
    odd = unimp;
    odd.frame[2] = odd.frame[13] = 0xffffffff; // reserved, and after the frame
    CHECK(m.fpu.loadState(odd), "reserved fields");
    m.fpu.saveState(after);
    CHECK(fields(after) == fields(unimp), "reserved fields are 0");
}

// BSUN right after a reset: only moves to the control registers before FBcc
void testBsun(Machine& m, Memory& memory) {
    const uint16_t program[] = {0xf23c, 0x8800, 0x0100, 0x0000,  // FMOVE.L #NAN,FPSR
                                0xf23c, 0x9000, 0x0000, 0x8000,  // FMOVE.L #BSUN,FPCR
                                0xf292, 0x0002};                 // FBGT
    for (uint32_t i = 0; i < 10; i++) memory.put(CODE + 2 * i, 2, program[i]);
    memory.put(0, 4, STACK);
    memory.put(4, 4, CODE);
    memory.put(48 * 4, 4, HANDLER);
    memory.put(HANDLER, 2, 0x4e71);
    m.cpu.reset();
    static m68k::Fpu040State s;
    for (int i = 0; i < 3; i++) {
        m.cpu.step();
        m.fpu.saveState(s);
        expect(m, s, true, "BSUN after a reset");
        CHECK(m.fpu.loadState(s), "loadState()");
    }
    CHECK(m.cpu.pc() == HANDLER && s.pending == 48 && (s.frame[0] >> 16 & 0xff) == 48, "no BSUN: pending %d", s.pending);
}

void testRefused() {
    Memory memory;
    static Machine m(&memory);
    CHECK(m.cpu.setModel(m68k::Model::M68040), "setModel()");
    testBsun(m, memory);
    CHECK(m.cpu.setModel(m68k::Model::M68000) && m.cpu.setModel(m68k::Model::M68040), "setModel()"); // as new
    testMmu(m);
    testCache(m);
    testFpu(m);

    // loadState() before the others: it empties the caches, and leaves the MMUs and the FPU of a 68040 as they are
    static States s, after;
    save(m, s);
    CHECK(s.mmu.data.tag[21] && s.cache.data.tag[38] && s.fpu.pending, "the states of the tests above");
    CHECK(m.cpu.loadState(s.cpu), "loadState()");
    save(m, after);
    CHECK(fields(after.mmu) == fields(s.mmu) && fields(after.fpu) == fields(s.fpu), "loadState(): MMUs and FPU");
    CHECK(!m.cpu.hasDirtyCacheLines() && !after.cache.data.tag[38] && !after.cache.inst.tag[255], "loadState(): caches");

    for (m68k::Model model : {m68k::Model::M68000, m68k::Model::M68020, m68k::Model::M68030}) { // another model
        if (!m68k::Cpu::modelAvailable(model)) continue;
        CHECK(m.cpu.setModel(model), "setModel()");
        after = s;
        CHECK(!m.cpu.saveMmu040State(after.mmu) && !m.cpu.saveCache040State(after.cache), "model %d: save", (int)model);
        CHECK(fields(after) == fields(s), "model %d: save changes nothing", (int)model);
        CHECK(!m.cpu.loadMmu040State(s.mmu) && !m.cpu.loadCache040State(s.cache), "model %d: load", (int)model);
        after.mmu.model = after.cache.model = model;
        CHECK(!m.cpu.loadMmu040State(after.mmu) && !m.cpu.loadCache040State(after.cache), "model %d", (int)model);
    }
}

// The 68LC040 and 68EC040 have the structs of the MMUs and the caches; no entry is valid in the ATCs of the 68EC040
void testOthers() {
    Memory memory;
    for (m68k::Model model : {m68k::Model::M68LC040, m68k::Model::M68EC040}) {
        const std::unique_ptr<Machine> machine(new Machine(&memory, model));
        Machine& m = *machine;
        CHECK(m.cpu.setModel(model), "setModel()");
        m68k::Mmu040State mmu;
        static m68k::Cache040State cache;
        CHECK(m.cpu.saveMmu040State(mmu) && m.cpu.saveCache040State(cache), "model %d: save", (int)model);
        CHECK(mmu.model == model && cache.model == model, "the model of the state");
        EXPECT(cache, true, s.data.tag[0] = 0x00100003);
        EXPECT(cache, false, s.model = m68k::Model::M68040);
        EXPECT(cache, true, s.busBusy = 6);
        EXPECT(cache, false, s.fpuBusy = 1); // they have no FPU
        EXPECT(mmu, true, s.registers.tc = 0xc000; s.registers.dtt0 = 0x00ffc020);
        EXPECT(mmu, false, s.model = m68k::Model::M68040);
        const bool paged = model == m68k::Model::M68LC040;
        EXPECT(mmu, paged, s.data.tag[21] = 0x12345001; s.data.data[21] = 0x00045001);
        EXPECT(mmu, paged, s.inst.tag[63] = 0x0001f001; s.inst.data[63] = 0x800);
        EXPECT(mmu, paged, s.inst.counter = 1);
        EXPECT(mmu, paged, s.data.counter = 1);
    }
}

// One MOVE.L between D1 and the address a in A0
uint32_t moveLong(m68k::Cpu& cpu, Memory& memory, uint32_t a, bool write, uint32_t d = 0) {
    memory.put(CODE, 2, write ? 0x2081 : 0x2210);
    memory.put(CODE + 2, 2, 0x4e71);
    m68k::Registers regs;
    cpu.getRegisters(regs);
    regs.pc = CODE;
    regs.sr = 0x2700;
    regs.ssp = STACK;
    regs.a[0] = a;
    regs.d[1] = d;
    regs.prefetch[0] = write ? 0x2081 : 0x2210;
    regs.prefetch[1] = 0x4e71;
    cpu.setRegisters(regs);
    cpu.step();
    CHECK(cpu.pc() == CODE + 2, "MOVE.L at %08x: PC %08x", a, cpu.pc());
    cpu.getRegisters(regs);
    return regs.d[1];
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

// A load alone, without loadState(), into a Cpu that has run: what it had itself is gone. Its ATC entry had led it to a
// fast page, and the new entry leads to another one, in host memory that only this Cpu has. And it had a dirty line,
// which the state has not
void testOwnState() {
    static uint8_t pages[2][2][0x10000]; // [Cpu][physical page 1 or 2]
    Memory memory[2];
    std::unique_ptr<Machine> machines[2];
    for (int i = 0; i < 2; i++) {
        memory[i].put(ROOT, 4, POINTERS | 0xa);
        memory[i].put(POINTERS + 4, 4, HIGH | 0xa);
        memory[i].put(HIGH, 4, (i ? 0x10000 : 0x20000) | 0x59); // noncachable, U and M are set
        machines[i].reset(new Machine(&memory[i]));
        m68k::Cpu& cpu = machines[i]->cpu;
        CHECK(cpu.setModel(m68k::Model::M68040), "setModel()");
        for (int p = 0; p < 2; p++) {
            memset(pages[i][p], 0x10 * (i + 1) + p + 1, sizeof pages[i][p]);
            cpu.setFastPage(true, p + 1, pages[i][p], pages[i][p]);
        }
        m68k::Mmu040Registers g;
        g.tc = 0x8000;
        g.urp = g.srp = ROOT;
        g.itt0 = 0x0000a040;
        CHECK(cpu.setMmu040Registers(g), "setMmu040Registers()");
        startMoves(cpu, memory[i]);
        for (int k = 0; k < 6; k++) cpu.step();
        CHECK(d1(cpu) == (i ? 0x21212121u : 0x12121212u) && pages[i][i ? 0 : 1][8] == 0x33, "Cpu %d: moves", i);
    }
    Machine &from = *machines[0], &to = *machines[1];
    m68k::Mmu040State mmu;
    CHECK(from.cpu.saveMmu040State(mmu) && to.cpu.loadMmu040State(mmu), "the MMUs");
    to.cpu.step();
    CHECK(d1(to.cpu) == 0x22222222, "a read after a load: %08x", d1(to.cpu));
    CHECK(pages[1][1][8] == 0x22, "written too early");
    to.cpu.step();
    CHECK(pages[1][1][8] == 0x33, "a write after a load");

    m68k::Mmu040Registers g;
    g.dtt0 = 0x0000a020; // copyback
    CHECK(to.cpu.setMmu040Registers(g), "setMmu040Registers()");
    m68k::ControlRegisters control;
    to.cpu.getControlRegisters(control);
    control.cacr = 0x80000000;
    CHECK(to.cpu.setControlRegisters(control), "setControlRegisters()");
    const uint32_t a = 0x9000;
    static m68k::Cache040State none, now;
    CHECK(from.cpu.saveCache040State(none), "saveCache040State()");
    memory[1].put(a, 4, 0x55555555);
    moveLong(to.cpu, memory[1], a, true, 0x66666666);
    CHECK(moveLong(to.cpu, memory[1], a, false) == 0x66666666 && memory[1].get(a, 4) == 0x55555555, "no dirty line");
    CHECK(to.cpu.loadCache040State(none) && to.cpu.saveCache040State(now) && fields(none) == fields(now),
          "a line that the state has not");
    CHECK(moveLong(to.cpu, memory[1], a, false) == 0x55555555, "a read of the line that is gone");
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68040)) {
        printf("SKIP: no MC68040 in this build\n");
        return 0;
    }
    testRefused();
    testOthers();
    testOwnState();
    Counts n;
    for (uint64_t seed = 1; seed <= 40 && !failures; seed++) run(seed, 1000, m68k::Model::M68040, n);
    printf("%ld steps: a full set in the ATC after %ld, %ld entries replaced, %ld failed ones, %ld searches that set M, "
           "instruction lines after %ld, dirty lines after %ld, of tables %ld, %ld dirty lines replaced, a pending FP "
           "exception after %ld, frames UNIMP %ld BUSY %ld NULL %ld, %ld exceptions, stopped before %ld, "
           "the bus busy after %ld, the FPU after %ld\n",
           n.steps, n.full, n.replaced, n.failed, n.modified, n.inst, n.dirty, n.dirtyTables, n.evicted, n.pending,
           n.unimplemented, n.busy, n.null, n.exceptions, n.stopped, n.busBusy, n.fpuBusy);
    if (!failures)
        CHECK(n.full > 1000 && n.replaced > 100 && n.failed > 1000 && n.modified > 500 && n.inst > 1000 &&
                  n.dirty > 1000 && n.dirtyTables > 1000 && n.evicted > 100 && n.pending > 300 &&
                  n.unimplemented > 100 && n.busy > 100 && n.null > 100 && n.exceptions > 1000 && n.stopped > 50 &&
                  n.busBusy > 1000 && n.fpuBusy > 300,
              "too few of something");
    for (m68k::Model model : {m68k::Model::M68LC040, m68k::Model::M68EC040}) {
        Counts o;
        for (uint64_t seed = 1; seed <= 8 && !failures; seed++) run(seed, 1000, model, o);
        printf("model %d, %ld steps: a full set in the ATC after %ld, dirty lines after %ld, %ld dirty lines replaced, %ld "
               "exceptions\n", (int)model, o.steps, o.full, o.dirty, o.evicted, o.exceptions);
        if (!failures)
            CHECK(o.dirty > 1000 && o.evicted > 20 && o.exceptions > 200 &&
                      (model == m68k::Model::M68EC040 ? o.full == 0 : o.full > 100),
                  "too few of something");
    }
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
