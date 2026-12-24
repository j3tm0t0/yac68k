// MC68030: the PMMU instructions of the core (M12.4) against the reference model (tests/m68030/mmu_model.h), with
// random translation trees (mmu_tables.h), TC, CRP, SRP and TT1. Each run is a sequence of steps sharing the ATC:
// - PTEST levels 0 to 7, R and W, with and without A1 (levels 1 to 7): the MMUSR (the bits the model defines for the
//   case), A1 (the last descriptor, where the model has one), and the bus calls: those of the model's search (reads
//   only, PRM 6-63: PTEST writes no U or M) inside one busLock(true) / busLock(false), none for level 0;
// - PLOADR / PLOADW: the search with its U and M writes (UM30 9-64), the entry loaded;
// - PFLUSHA, PFLUSH FC,#mask and PFLUSH FC,#mask,<ea> (PRM 6-32): no bus calls;
// - MOVES.L reads and writes with SFC / DFC (to fill the ATC by accesses): the search, then the physical address of the
//   data call, or the bus error;
// - PMOVE (A2) to TC, CRP, SRP and TT1 with FD = 0 (the ATC flushed) or 1 (kept), and PMOVE of TC, CRP, SRP, TT0, TT1
//   to memory (the values the model holds, CRP / SRP high long word first; PRM 6-47 to 6-50);
// - PMOVE of a TC with E = 1 that is not valid, or of a root pointer with DT = 0: the MMU configuration exception
//   (vector 56, frame $2 with the PC of the next instruction and the address of the PMOVE, UM30 8-21, 8-22), the TC
//   loaded with E cleared; the run ends there (the manual does not define searches with such a TC).
// After each step the ATC of the core is compared with the model's by PTEST level 0 of every page and function code
// the run uses (PTEST does not alter the ATC, UM30 9-64, PRM 6-63), and the descriptors in memory (U and M written)
// are compared.
// Sometimes one access of a search ends with Cpu::busError(): PTEST sets B, PLOAD loads an entry with B, MOVES takes
// the bus error.
//
// The two choices where the manual reads either way are set as the core makes them (#139): no U in a descriptor with
// S = 1 for a user access (UM30 9-21), and the IS bits kept in an early termination's address (UM30 9-34). Most runs
// use 6 pages and 3 function codes, so the ATC never has to replace a valid entry; a quarter use 12 pages, and then the
// entry replaced is the library's choice, which the model makes too (#16; the manual leaves the order open, UM30
// 9-18): that compares the history that PLOAD and accesses leave.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <map>
#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

const uint32_t CODE = 0x1000, HANDLERS = 0x3000, STACK = 0x8000, DATA = 0x6000, LOW = 0x10000;
const uint32_t SYSTEM_TT = 0x00008143; // base $00, mask $00, E, RWM, FC base 4, FC mask 3: FC 4 to 7 at $00xxxxxx

struct Call {
    uint32_t address, value;
    bool write;
    int fc, size; // size 0: busLock(write)
    bool locked;
    bool operator==(const Call& o) const {
        return address == o.address && value == o.value && write == o.write && fc == o.fc && size == o.size &&
               locked == o.locked;
    }
};

// The memory of mmu_tables.h with byte, word and long word calls. mirror: the model's memory, which gets the same
// bytes below LOW (code, vectors, handlers, stack, PMOVE data), unless the core writes them in a search
struct Bytes {
    mmu_model::TableMemory mem;
    mmu_model::TableMemory* mirror = nullptr;
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) {
            const uint32_t b = a + (uint32_t)i;
            v = v << 8 | (mem.peek(b & ~3u) >> (8 * (3 - (b & 3))) & 0xff);
        }
        return v;
    }
    void put(uint32_t a, int n, uint32_t v, bool search = false) {
        for (int i = 0; i < n; i++) {
            const uint32_t b = a + (uint32_t)i, shift = 8 * (3 - (b & 3));
            const uint32_t byte = v >> (8 * (n - 1 - i)) & 0xff;
            mem.words[b & ~3u] = (mem.peek(b & ~3u) & ~(0xffu << shift)) | byte << shift;
            if (mirror && !search && b < LOW) mirror->words[b & ~3u] = mem.words[b & ~3u];
        }
    }
};

// The bus of the core: logs the calls other than program reads; failAt: the access with this number among the locked
// FC 5 long word accesses (those of a search) ends with Cpu::busError()
class TestBus : public m68k::Bus {
public:
    Bytes b;
    m68k::Cpu* cpu = nullptr;
    std::vector<Call> calls;
    bool locked = false;
    int walkAccesses = 0, failAt = -1;

    void access(uint32_t a, int n, bool write, uint32_t v, int fc) {
        // The program: the instruction and the words after it, and the handlers (NOPs)
        const bool code = (a >= CODE && a < CODE + 0x40) || (a >= HANDLERS && a < HANDLERS + 0x200);
        if (fc == 6 && !write && !locked && code) return;
        const bool walk = locked && fc == 5 && n == 4;
        const bool fail = walk && walkAccesses++ == failAt;
        calls.push_back(Call{a, fail && !write ? 0 : v, write, fc, n, locked});
        if (fail) cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        access(a, 1, false, b.get(a, 1), fc);
        return (uint8_t)b.get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        access(a, 2, false, b.get(a, 2), fc);
        return (uint16_t)b.get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        access(a, 4, false, b.get(a, 4), fc);
        return b.get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        access(a, 1, true, v, fc);
        b.put(a, 1, v, locked);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        access(a, 2, true, v, fc);
        b.put(a, 2, v, locked);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        access(a, 4, true, v, fc);
        b.put(a, 4, v, locked);
    }
    void busLock(bool on) override {
        locked = on;
        calls.push_back(Call{0, 0, on, 0, 0, on});
    }
};

TestBus bus;
m68k::Cpu cpu(&bus);

uint32_t handler(int v) { return HANDLERS + 4 * (uint32_t)v; }

uint64_t randomRoot(mmu_model::Random& r) {
    const int dt = r.chance(10) ? 1 : 2 + r.below(2);
    uint64_t limit = 0x7fff;
    if (r.chance(30)) limit = r.chance(50) ? (uint64_t)r.below(0x8000) : (0x8000 | (uint64_t)r.below(0x8000));
    return limit << 48 | (uint64_t)dt << 32 | (r.next() & 0xfffffff0);
}

uint32_t randomTt(mmu_model::Random& r) {
    if (r.chance(40)) return 0;
    return r.next() & 0xffff8777; // E random as well
}

struct Counts {
    long runs = 0, steps = 0, ptests = 0, ptestSearches = 0, ptestB = 0, ptestL = 0, ptestI = 0, ptestW = 0,
         ptestS = 0, ptestM = 0, ptestT = 0, ploads = 0, ploadWrites = 0, flushes = 0, moves = 0, movesFaults = 0,
         pmoves = 0, pmoveKeep = 0, configs = 0, atcChecks = 0, atcValid = 0, lasts = 0;
};
Counts counts;

// The calls of a search as the core makes them: the lock pair around the model's accesses, none if it made none
std::vector<Call> expectedSearch(const mmu_model::Walk& w);

// A search that reads or writes below LOW: the instruction, the vectors and the stack are there, and the core sees them
// as they are during the instruction while the model searched before it. The run ends before such a step (rare: the
// tables are at random addresses)
bool lowSearch(const mmu_model::Walk& w) {
    for (const Call& c : expectedSearch(w))
        if (c.size != 0 && c.address < LOW) return true;
    return false;
}

std::vector<Call> expectedSearch(const mmu_model::Walk& w) {
    std::vector<Call> v;
    if (w.empty()) return v;
    v.push_back(Call{0, 0, true, 0, 0, true});
    for (const mmu_model::WalkAccess& a : w) v.push_back(Call{a.address, a.value, a.write, 5, 4, true});
    v.push_back(Call{0, 0, false, 0, 0, false});
    return v;
}

void printCalls(const char* what, const std::vector<Call>& v) {
    printf("    %s:", what);
    for (const Call& c : v) {
        if (c.size == 0) printf(" lock(%d)", c.write ? 1 : 0);
        else printf(" %c%d %08lx=%08lx fc%d%s", c.write ? 'w' : 'r', c.size, (unsigned long)c.address,
                    (unsigned long)c.value, c.fc, c.locked ? "L" : "");
    }
    printf("\n");
}

bool fail(uint64_t seed, int step, const char* op, const char* what) {
    if (++failures <= 40) printf("  seed %llu step %d %s: %s\n", (unsigned long long)seed, step, op, what);
    return false;
}

// Runs one instruction (words at CODE) with A0 = address, A2 = DATA, D0 = 0; returns the core's registers after it
m68k::Registers runInstruction(const uint16_t* words, int n, uint32_t address) {
    for (int i = 0; i < n; i++) bus.b.put(CODE + 2 * (uint32_t)i, 2, words[i]);
    bus.b.put(CODE + 2 * (uint32_t)n, 2, 0x4e71);
    m68k::Registers r;
    cpu.getRegisters(r);
    r.a[0] = address;
    r.a[1] = 0xdeadbeef;
    r.a[2] = DATA;
    r.ssp = STACK;
    r.sr = 0x2700;
    r.pc = CODE;
    r.prefetch[0] = words[0];
    r.prefetch[1] = n > 1 ? words[1] : 0x4e71;
    cpu.setRegisters(r);
    bus.calls.clear();
    bus.walkAccesses = 0;
    cpu.step();
    cpu.getRegisters(r);
    return r;
}

// The calls of a search: the lock calls and the locked ones
std::vector<Call> searchCalls() {
    std::vector<Call> v;
    for (const Call& c : bus.calls)
        if (c.size == 0 || c.locked) v.push_back(c);
    return v;
}

// The FC operand of a command word for the function code fc (PRM 6-32): #fc (10XXX), Dn (01DDD, only bits 2-0 of Dn
// count), SFC (00000) or DFC (00001); the register is set here, the other one of SFC / DFC to another value
uint16_t fcOperand(mmu_model::Random& r, int fc) {
    const int kind = r.below(4);
    if (kind == 0) return (uint16_t)(0x10 | fc);
    if (kind == 1) {
        const int d = r.below(8);
        m68k::Registers g;
        cpu.getRegisters(g);
        g.d[d] = (r.next() & ~7u) | (uint32_t)fc;
        cpu.setRegisters(g);
        return (uint16_t)(0x08 | d);
    }
    m68k::ControlRegisters cr;
    cpu.getControlRegisters(cr);
    const uint32_t other = (uint32_t)((fc + 1 + r.below(7)) & 7);
    cr.sfc = kind == 2 ? (uint32_t)fc : other;
    cr.dfc = kind == 3 ? (uint32_t)fc : other;
    if (!cpu.setControlRegisters(cr) && ++failures <= 40) printf("  setControlRegisters() refused SFC / DFC\n");
    return kind == 2 ? 0x00 : 0x01;
}

void oneRun(uint64_t seed) {
    mmu_model::Random r(seed);
    // The memories: the same seed for the core's and the model's
    bus.b.mem.words.clear();
    bus.b.mirror = nullptr; // (the last run's model memory is gone)
    bus.b.mem.seed = seed + 1;
    bus.b.mem.failAt = -1;
    mmu_model::TableMemory modelMem;
    modelMem.seed = seed + 1;
    mmu_model::Mmu model(modelMem);
    model.options.usedInViolatingDescriptor = false;
    model.options.initialShiftInOffset = true;
    // Code, vectors (VBR 0), handlers, stack, the PMOVE data at $00xxxxxx, in both memories (a table there reads the
    // same in both): TT0 maps them
    for (uint32_t a = 0; a < LOW; a += 4) {
        bus.b.mem.words[a] = 0;
        modelMem.words[a] = 0;
    }
    bus.b.mirror = &modelMem;
    for (int v = 2; v < 64; v++) bus.b.put(4 * (uint32_t)v, 4, handler(v));
    for (int v = 2; v < 64; v++) bus.b.put(handler(v), 2, 0x4e71);

    m68k::MmuRegisters m;
    m.tc = mmu_model::randomTc(r);
    if (r.chance(15)) m.tc &= ~mmu_model::kTcE; // PLOAD and PTEST search with E = 0 too (UM30 9-55)
    m.crp = randomRoot(r);
    m.srp = randomRoot(r);
    m.tt0 = SYSTEM_TT;
    m.tt1 = randomTt(r);
    m.mmusr = 0;
    if (!cpu.setMmuRegisters(m)) {
        fail(seed, -1, "setup", "setMmuRegisters() refused the registers");
        return;
    }
    model.setTc(m.tc);
    model.setCrp(m.crp);
    model.setSrp(m.srp);
    model.setTt(0, m.tt0);
    model.setTt(1, m.tt1);
    counts.runs++;

    // 3 or 6 pages (and the pages after them) and 3 function codes of 0 to 5 (the bus here takes FC 6 for the program)
    const uint32_t ps = 1u << (m.tc >> 20 & 15);
    const int nPages = r.chance(25) ? 12 : 6;
    std::vector<uint32_t> pages(nPages);
    for (int i = 0; i < nPages / 2; i++) {
        pages[2 * i] = r.next() & ~(ps - 1);
        pages[2 * i + 1] = pages[2 * i] + ps;
    }
    // Sometimes a page that TT0 maps for FC 4 and 5 (A31-A24 = 0, above the low memory), and a TT1 that maps the top
    // byte of another page: PTEST level 0 gives T there
    if (r.chance(40)) {
        pages[0] = (0x00100000 + (r.next() & 0x00e00000)) & ~(ps - 1);
        pages[1] = pages[0] + ps;
    }
    if (r.chance(30)) {
        m.tt1 = (pages[2] & 0xff000000) | 0x8000 | (r.chance(50) ? 0x0100 : (r.next() & 0x0200)) | 0x0007;
        if (!cpu.setMmuRegisters(m)) fail(seed, -1, "setup", "setMmuRegisters() refused TT1");
        model.setTt(1, m.tt1);
    }
    int fcs[3];
    for (int i = 0; i < 3; i++) fcs[i] = r.below(6);

    uint16_t lastStatus = 0, lastDefined = 0xffff; // the MMUSR that the core has to hold, and its defined bits
    // With 12 pages: more steps, most of them loading entries (PLOAD, MOVES), so that the ATC fills and entries are
    // replaced
    const int steps = nPages == 12 ? 80 : 20;
    for (int step = 0; step < steps; step++) {
        counts.steps++;
        const uint32_t la = pages[r.below(nPages)] + (r.next() & (ps - 1) & ~3u);
        const int fc = fcs[r.below(3)];
        const bool readOp = r.chance(50);
        const int failAt = r.chance(10) ? r.below(4) : -1;
        bus.failAt = failAt;
        modelMem.failAt = failAt;
        modelMem.accesses = 0;
        int what = r.below(100);
        if (nPages == 12 && r.chance(60)) what = r.chance(50) ? 35 + r.below(20) : 65 + r.below(20); // PLOAD, MOVES
        char op[64];
        uint16_t words[4];
        int n = 2;
        if (what < 35) { // PTEST
            const int level = r.below(8);
            const bool an = level > 0 && r.chance(60);
            snprintf(op, sizeof op, "PTEST%c #%d,%08lx,fc%d%s", readOp ? 'R' : 'W', level, (unsigned long)la, fc,
                     an ? ",A1" : "");
            words[0] = 0xf010;
            words[1] = (uint16_t)(0x8000 | level << 10 | (readOp ? 0x200 : 0) | (an ? 0x100 | 1 << 5 : 0) |
                                  fcOperand(r, fc));
            const mmu_model::TestResult want = model.ptest(la, fc, !readOp, level);
            if (lowSearch(want.walk)) {
                counts.steps--; // not run
                break;
            }
            const m68k::Registers g = runInstruction(words, n, la);
            counts.ptests++;
            if (g.pc != CODE + 4) {
                fail(seed, step, op, "did not complete");
                continue;
            }
            m68k::MmuRegisters got;
            cpu.getMmuRegisters(got);
            if ((got.mmusr & want.defined) != (want.status & want.defined)) {
                fail(seed, step, op, "MMUSR differs");
                if (failures <= 40) printf("    core %04x, model %04x (defined %04x)\n", got.mmusr, want.status,
                                           want.defined);
            }
            if (!an && (g.a[1] != 0xdeadbeef || g.a[0] != la)) fail(seed, step, op, "An changed without A (PRM 6-63)");
            if (an && want.hasLast) {
                counts.lasts++;
                if (g.a[1] != want.last) {
                    fail(seed, step, op, "A1 (the last descriptor) differs");
                    if (failures <= 40) printf("    core %08lx, model %08lx\n", (unsigned long)g.a[1],
                                               (unsigned long)want.last);
                }
            }
            const std::vector<Call> wantCalls = level ? expectedSearch(want.walk) : std::vector<Call>();
            if (!(bus.calls == wantCalls)) {
                fail(seed, step, op, "bus calls differ");
                if (failures <= 40) {
                    printCalls("core", bus.calls);
                    printCalls("model", wantCalls);
                }
            }
            if (level && !want.walk.empty()) counts.ptestSearches++;
            const uint16_t st = want.status & want.defined;
            counts.ptestB += !!(st & mmu_model::kStatusB);
            counts.ptestL += !!(st & mmu_model::kStatusL);
            counts.ptestI += !!(st & mmu_model::kStatusI);
            counts.ptestW += !!(st & mmu_model::kStatusW);
            counts.ptestS += !!(st & mmu_model::kStatusS);
            counts.ptestM += !!(st & mmu_model::kStatusM);
            counts.ptestT += !!(st & mmu_model::kStatusT);
            if (r.chance(30)) {
                // The MMUSR as PTEST left it, by PMOVE MMUSR,(A2): the defined bits (N and T are in the low byte)
                const uint16_t pm[2] = {0xf012, 0x6200};
                bus.b.put(DATA, 2, (uint16_t)~want.status);
                runInstruction(pm, 2, la);
                if ((bus.b.get(DATA, 2) & want.defined) != st) fail(seed, step, op, "PMOVE MMUSR,(A2) after it");
            }
        } else if (what < 55) { // PLOAD
            snprintf(op, sizeof op, "PLOAD%c %08lx,fc%d", readOp ? 'R' : 'W', (unsigned long)la, fc);
            words[0] = 0xf010;
            words[1] = (uint16_t)(0x2000 | (readOp ? 0x200 : 0) | fcOperand(r, fc));
            const mmu_model::Walk want = model.pload(la, fc, !readOp);
            if (lowSearch(want)) {
                counts.steps--; // not run
                break;
            }
            const m68k::Registers g = runInstruction(words, n, la);
            counts.ploads++;
            for (const mmu_model::WalkAccess& a : want) counts.ploadWrites += a.write;
            if (g.pc != CODE + 4) {
                fail(seed, step, op, "did not complete (PLOAD takes no bus error)");
                continue;
            }
            const std::vector<Call> wantCalls = expectedSearch(want);
            if (!(bus.calls == wantCalls)) {
                fail(seed, step, op, "bus calls differ");
                if (failures <= 40) {
                    printCalls("core", bus.calls);
                    printCalls("model", wantCalls);
                }
            }
        } else if (what < 65) { // PFLUSH
            const int kind = r.below(3), mask = r.below(8);
            words[0] = kind == 2 ? 0xf010 : 0xf000;
            if (kind == 0) {
                snprintf(op, sizeof op, "PFLUSHA");
                words[1] = 0x2400;
                model.flushAll();
            } else if (kind == 1) {
                snprintf(op, sizeof op, "PFLUSH fc%d,#%d", fc, mask);
                words[1] = (uint16_t)(0x3000 | mask << 5 | fcOperand(r, fc));
                model.flush(fc, mask);
            } else {
                snprintf(op, sizeof op, "PFLUSH fc%d,#%d,%08lx", fc, mask, (unsigned long)la);
                words[1] = (uint16_t)(0x3800 | mask << 5 | fcOperand(r, fc));
                model.flush(fc, mask, la);
            }
            const m68k::Registers g = runInstruction(words, n, la);
            counts.flushes++;
            if (g.pc != CODE + 4) fail(seed, step, op, "did not complete");
            if (!bus.calls.empty()) fail(seed, step, op, "bus calls");
        } else if (what < 85) { // MOVES.L
            snprintf(op, sizeof op, "MOVES.L %s %08lx,fc%d", readOp ? "read" : "write", (unsigned long)la, fc);
            m68k::ControlRegisters cr;
            cpu.getControlRegisters(cr);
            // The register that MOVES does not use holds another function code
            const uint32_t otherFc = (uint32_t)((fc + 1 + r.below(5)) % 6);
            cr.sfc = readOp ? (uint32_t)fc : otherFc;
            cr.dfc = readOp ? otherFc : (uint32_t)fc;
            if (!cpu.setControlRegisters(cr)) fail(seed, step, op, "setControlRegisters()");
            const uint32_t value = r.next();
            m68k::Registers d2;
            cpu.getRegisters(d2);
            d2.d[2] = value;
            cpu.setRegisters(d2);
            words[0] = 0x0e90;
            words[1] = readOp ? 0x2000 : 0x2800; // D2
            const mmu_model::Result want = model.access(la, fc, readOp ? mmu_model::kRead : mmu_model::kWrite);
            // The same for the data: a write there could change a vector
            if (lowSearch(want.walk) || (!want.fault && want.physical < LOW)) {
                counts.steps--;
                break;
            }
            const m68k::Registers g = runInstruction(words, n, la);
            counts.moves++;
            std::vector<Call> wantCalls = expectedSearch(want.walk);
            std::vector<Call> got = searchCalls();
            if (!(got == wantCalls)) {
                fail(seed, step, op, "search calls differ");
                if (failures <= 40) {
                    printCalls("core", got);
                    printCalls("model", wantCalls);
                }
            }
            // The other calls: on a fault only those of the exception (FC 5: the writes of the frame, at most 92
            // bytes below the SSP, and the read of vector 2), otherwise exactly one data call at the physical address
            // (with D2 for a write)
            std::vector<Call> other;
            size_t lastLocked = 0, firstOther = bus.calls.size(); // positions + 1 / position in bus.calls
            for (size_t i = 0; i < bus.calls.size(); i++) {
                const Call& c = bus.calls[i];
                if (c.locked) lastLocked = i + 1;
                if (c.size != 0 && !c.locked) {
                    if (other.empty()) firstOther = i;
                    other.push_back(c);
                }
            }
            // The search comes first, then the data call or the exception
            if (!other.empty() && firstOther < lastLocked) fail(seed, step, op, "a call before the end of the search");
            if (want.fault) {
                counts.movesFaults++;
                if (g.pc != handler(2)) fail(seed, step, op, "no bus error");
                int vectorReads = 0;
                for (const Call& c : other) {
                    const bool frame = c.write && c.address >= STACK - 92 && c.address <= STACK - (uint32_t)c.size;
                    const bool vector = !c.write && c.address == 8 && c.size == 4 && ++vectorReads == 1;
                    if (c.fc != 5 || !(frame || vector)) {
                        fail(seed, step, op, "a data call despite the fault");
                        break;
                    }
                }
                if (vectorReads != 1) fail(seed, step, op, "vector 2 not read once");
            } else {
                if (other.size() != 1) {
                    fail(seed, step, op, "not exactly one data call");
                    if (failures <= 40) printCalls("core", bus.calls);
                } else {
                    const Call& c = other[0];
                    if (c.address != want.physical || c.write == readOp || c.fc != fc || c.size != 4 ||
                        (c.write && c.value != value))
                        fail(seed, step, op, "data call differs");
                    if (c.write) modelMem.words[c.address] = value; // the data, in the model's memory as well
                    if (!c.write && g.d[2] != bus.b.get(c.address, 4)) fail(seed, step, op, "D2 differs");
                }
                if (g.pc != CODE + 4) fail(seed, step, op, "did not complete");
            }
        } else if (what < 95) { // PMOVE to memory
            const int reg = r.below(6); // TC, SRP, CRP, TT0, TT1, MMUSR (a word)
            const uint16_t cmd[] = {0x4000, 0x4800, 0x4c00, 0x0800, 0x0c00, 0x6000};
            const char* names[] = {"TC", "SRP", "CRP", "TT0", "TT1", "MMUSR"};
            snprintf(op, sizeof op, "PMOVE %s,(A2)", names[reg]);
            words[0] = 0xf012;
            words[1] = (uint16_t)(cmd[reg] | 0x0200);
            bus.failAt = -1;
            modelMem.failAt = -1;
            uint64_t expect = 0;
            switch (reg) {
            case 0: expect = model.tc(); break;
            case 1: expect = model.srp(); break;
            case 2: expect = model.crp(); break;
            case 5: expect = lastStatus; break;
            default: expect = model.tt(reg - 3); break;
            }
            // The destination holds other values first, so that a missing write shows
            const bool quad = reg == 1 || reg == 2;
            bus.b.put(DATA, 4, ~(uint32_t)(quad ? expect >> 32 : reg == 5 ? expect << 16 : expect));
            bus.b.put(DATA + 4, 4, ~(uint32_t)expect);
            const m68k::Registers g = runInstruction(words, n, la);
            int writes = 0;
            for (const Call& c : bus.calls) {
                if (!c.write || c.size == 0) continue;
                writes++;
                const int size = reg == 5 ? 2 : 4;
                const uint32_t at = DATA + 4 * (uint32_t)(writes - 1);
                if (c.fc != 5 || c.size != size || c.address != at) fail(seed, step, op, "a write differs");
            }
            if (writes != (quad ? 2 : 1)) fail(seed, step, op, "number of writes");
            counts.pmoves++;
            if (g.pc != CODE + 4) fail(seed, step, op, "did not complete");
            uint64_t want = 0, got = 0;
            switch (reg) {
            case 0: want = model.tc(); break;
            case 1: want = model.srp(); break;
            case 2: want = model.crp(); break;
            case 5: want = lastStatus & lastDefined; break; // of the last PTEST (the ATC check's)
            default: want = model.tt(reg - 3); break;
            }
            got = reg == 1 || reg == 2 ? (uint64_t)bus.b.get(DATA, 4) << 32 | bus.b.get(DATA + 4, 4)
                  : reg == 5           ? bus.b.get(DATA, 2) & lastDefined
                                       : bus.b.get(DATA, 4);
            if (got != want) {
                fail(seed, step, op, "value differs");
                if (failures <= 40) printf("    core %016llx, model %016llx\n", (unsigned long long)got,
                                           (unsigned long long)want);
            }
        } else { // PMOVE (A2) to TC, SRP, CRP or TT1, FD = 0 or 1
            const int reg = r.below(5); // TC, SRP, CRP, TT1, MMUSR
            const bool keep = r.chance(50) && reg < 4;
            const uint16_t cmd[] = {0x4000, 0x4800, 0x4c00, 0x0c00, 0x6000};
            const char* names[] = {"TC", "SRP", "CRP", "TT1", "MMUSR"};
            snprintf(op, sizeof op, "PMOVE (A2),%s%s", names[reg], keep ? " FD" : "");
            words[0] = 0xf012;
            words[1] = (uint16_t)(cmd[reg] | (keep ? 0x0100 : 0));
            bus.failAt = -1;
            modelMem.failAt = -1;
            bool config = false, mmusrWritten = false;
            const bool bad = r.chance(10);
            if (reg == 0) {
                // A valid TC with the page size of the run (the pages stay pages), or one that is not valid
                uint32_t tc = 0;
                for (int i = 0; i < 1000; i++) {
                    tc = mmu_model::randomTc(r);
                    if ((tc >> 20 & 15) == (m.tc >> 20 & 15)) break;
                }
                if ((tc >> 20 & 15) != (m.tc >> 20 & 15)) continue;
                if (bad) tc = (tc & ~0xf000u) | (((tc >> 12 & 15) + 1) & 15) << 12; // the sum is no longer 32
                if (bad && mmu_model::Mmu::validTc(tc)) continue;
                bus.b.put(DATA, 4, tc | (r.chance(30) ? r.next() & 0x7c000000 : 0)); // reserved bits: ignored
                config = model.setTc(tc, !keep);
            } else if (reg < 3) {
                uint64_t root = randomRoot(r);
                if (bad) root &= ~(3ull << 32); // DT = 0
                const uint64_t junk = r.chance(30) ? ((uint64_t)r.next() << 32 | r.next()) & ~0xffff0003fffffff0ull : 0;
                bus.b.put(DATA, 4, (uint32_t)((root | junk) >> 32));
                bus.b.put(DATA + 4, 4, (uint32_t)(root | junk));
                config = reg == 1 ? model.setSrp(root, !keep) : model.setCrp(root, !keep);
            } else if (reg == 4) {
                // The MMUSR as written: its bits of UM30 Figure 9-38 only ($EE47); it flushes nothing (PRM 6-47)
                const uint16_t v = (uint16_t)r.next();
                bus.b.put(DATA, 2, v);
                lastStatus = v & 0xee47;
                lastDefined = 0xffff;
                mmusrWritten = true;
            } else {
                const uint32_t tt = randomTt(r);
                bus.b.put(DATA, 4, tt | (r.chance(30) ? r.next() & ~0xffff8777u : 0));
                model.setTt(1, tt, !keep);
            }
            const m68k::Registers g = runInstruction(words, n, la);
            counts.pmoves++;
            counts.pmoveKeep += keep;
            if (config) {
                counts.configs++;
                // Vector 56, frame $2: SR, PC of the next instruction, $20E0, the address of the PMOVE
                // (UM30 8-21, 8-22)
                if (g.pc != handler(56)) fail(seed, step, op, "no configuration exception");
                else {
                    const uint32_t f = g.ssp;
                    if (f != STACK - 12) fail(seed, step, op, "frame address (12 bytes below the SSP)");
                    if (bus.b.get(f, 2) != 0x2700) fail(seed, step, op, "stacked SR");
                    if (bus.b.get(f + 2, 4) != CODE + 4) fail(seed, step, op, "stacked PC");
                    if (bus.b.get(f + 6, 2) != 0x20e0) fail(seed, step, op, "format / vector word");
                    if (bus.b.get(f + 8, 4) != CODE) fail(seed, step, op, "instruction address");
                }
                m68k::MmuRegisters got;
                cpu.getMmuRegisters(got);
                if (got.tc != model.tc() || got.crp != model.crp() || got.srp != model.srp())
                    fail(seed, step, op, "registers after the configuration exception");
                return; // searches with such a TC or root pointer are not defined
            }
            if (g.pc != CODE + 4) fail(seed, step, op, "did not complete");
            m68k::MmuRegisters got;
            cpu.getMmuRegisters(got);
            if (got.tc != model.tc() || got.crp != model.crp() || got.srp != model.srp() || got.tt1 != model.tt(1))
                fail(seed, step, op, "registers differ");
            if (mmusrWritten && got.mmusr != lastStatus) fail(seed, step, op, "MMUSR differs");
        }

        // The ATC: PTEST level 0 (R) of every page and function code of the run
        bus.failAt = -1;
        modelMem.failAt = -1;
        for (uint32_t p : pages) {
            for (int f : fcs) {
                const uint16_t w[2] = {0xf010, (uint16_t)(0x8000 | 0x200 | 0x10 | f)};
                const mmu_model::TestResult want = model.ptest(p, f, false, 0);
                const m68k::Registers g = runInstruction(w, 2, p);
                if (g.pc != CODE + 4) fail(seed, step, op, "after it, PTEST level 0 did not complete");
                if (!bus.calls.empty()) fail(seed, step, op, "after it, PTEST level 0 made bus calls");
                m68k::MmuRegisters got;
                cpu.getMmuRegisters(got);
                counts.atcChecks++;
                lastStatus = want.status;
                lastDefined = want.defined;
                counts.atcValid += !(want.status & (mmu_model::kStatusI | mmu_model::kStatusT));
                if ((got.mmusr & want.defined) != (want.status & want.defined)) {
                    char what2[96];
                    snprintf(what2, sizeof what2, "after it, PTEST level 0 of %08lx fc%d: core %04x, model %04x",
                             (unsigned long)p, f, got.mmusr, want.status);
                    fail(seed, step, op, what2);
                }
            }
        }
        // The descriptors: the words that the core and the model wrote, outside the low 64 KB
        for (const auto& w : modelMem.words) {
            if (w.first < LOW) continue;
            if (bus.b.mem.peek(w.first) != w.second) {
                char what2[96];
                snprintf(what2, sizeof what2, "memory at %08lx: core %08lx, model %08lx", (unsigned long)w.first,
                         (unsigned long)bus.b.mem.peek(w.first), (unsigned long)w.second);
                fail(seed, step, op, what2);
                break;
            }
        }
        for (const auto& w : bus.b.mem.words) {
            if (w.first < LOW) continue;
            if (modelMem.peek(w.first) != w.second) {
                char what2[96];
                snprintf(what2, sizeof what2, "memory at %08lx written by the core only", (unsigned long)w.first);
                fail(seed, step, op, what2);
                break;
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030) || !cpu.setModel(m68k::Model::M68030)) {
        printf("SKIP: no 68030 in the build\n");
        return 0;
    }
    bus.cpu = &cpu;
    const long runs = argc > 1 ? atol(argv[1]) : 1000;
    for (long i = 0; i < runs; i++) oneRun((uint64_t)i * 7919 + 13);
    const Counts& c = counts;
    printf("%ld runs, %ld steps: %ld PTEST (%ld with a search; B %ld, L %ld, I %ld, W %ld, S %ld, M %ld, T %ld, "
           "A1 %ld), %ld PLOAD (%ld U / M writes), %ld PFLUSH, %ld MOVES (%ld bus errors), %ld PMOVE (%ld FD, %ld "
           "configuration exceptions), %ld ATC checks (%ld valid)\n",
           c.runs, c.steps, c.ptests, c.ptestSearches, c.ptestB, c.ptestL, c.ptestI, c.ptestW, c.ptestS, c.ptestM,
           c.ptestT, c.lasts, c.ploads, c.ploadWrites, c.flushes, c.moves, c.movesFaults, c.pmoves, c.pmoveKeep,
           c.configs, c.atcChecks, c.atcValid);
    // Each kind of result has to happen, or the comparison shows nothing about it
    const long mins[] = {c.ptestSearches, c.ptestB, c.ptestL, c.ptestI, c.ptestW, c.ptestS, c.ptestM, c.ptestT,
                         c.lasts, c.ploadWrites, c.movesFaults, c.pmoveKeep, c.configs, c.atcValid};
    for (long v : mins)
        if (v < 5) {
            printf("  a kind of result happened fewer than 5 times\n");
            failures++;
        }
    printf(failures ? "FAIL: m68030 PMMU against the model (%d failures)\n" : "PASS: m68030 PMMU against the model\n",
           failures);
    return failures ? 1 : 0;
}
