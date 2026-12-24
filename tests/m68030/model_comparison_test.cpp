// MC68030: the address translation of the core compared with the reference model of tests/m68030/mmu_model.h, on
// random translation trees (mmu_tables.h): for each access the bus calls of the table search with their values, the
// locked sequence around them, the bus error or the physical address of the access.
//
// Each step is one MOVES.L at 0x1000 in supervisor mode, a read or a write with SFC / DFC = 0 to 4. TT0 and TT1 map
// FC 5 and FC 6 at all addresses as they are (code, vectors, stack, and the bus error frame), so the core's own
// accesses do not use the tables; the table search itself is physical. The model gets the same memory before each step.
// Sometimes one access of the search ends with a bus error.
//
// The model's options are set to the choices of src/m68030_mmu.inc. For the two where the model's default differs, the
// number of runs that a model with that default gives other results is printed, not checked (a run counts once, from
// its first difference). Each run uses at most 4 pages and 5 function codes, so at most 20 entries of the ATC: no entry
// is replaced while all are valid, whose order neither the manual nor the model defines.
#include <stdio.h>
#include <stdlib.h>

#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

const uint32_t HANDLER = 0x3000, STACK = 0x8000, CODE = 0x1000;
const uint32_t TT_FC5 = 0x00ff8150; // all addresses, E, RWM, FC base 5, FC mask 0
const uint32_t TT_FC6 = 0x00ff8160;

struct Call {
    uint32_t address, value;
    bool write;
    int fc, size; // size 0: Bus::busLock(write)
};

// The memory of mmu_tables.h (long words) with byte, word and long word calls. failAt: the access with this number in
// a locked sequence ends with Cpu::busError()
class TestBus : public m68k::Bus {
public:
    mmu_model::TableMemory mem;
    m68k::Cpu* cpu = nullptr;
    std::vector<Call> calls;
    int locks = 0, unlocks = 0;
    bool locked = false;
    int walkAccesses = 0, failAt = -1;

    uint32_t get(uint32_t a, int n) const {
        const uint32_t w = mem.peek(a & ~3u);
        const int shift = (int)(8 * (4 - n - (int)(a & 3)));
        return n == 4 ? w : (w >> shift) & ((1u << (8 * n)) - 1);
    }
    void put(uint32_t a, int n, uint32_t v) {
        if (n == 4) {
            mem.words[a] = v;
            return;
        }
        const int shift = (int)(8 * (4 - n - (int)(a & 3)));
        const uint32_t mask = ((1u << (8 * n)) - 1) << shift;
        mem.words[a & ~3u] = (mem.peek(a & ~3u) & ~mask) | (v << shift & mask);
    }
    void access(uint32_t a, int n, bool write, uint32_t v, int fc) {
        if (fc == 6) return;
        const bool fail = locked && walkAccesses++ == failAt;
        calls.push_back(Call{a, fail && !write ? 0 : v, write, fc, n});
        if (fail) cpu->busError(a, write, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        access(a, 1, false, get(a, 1), fc);
        return (uint8_t)get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        access(a, 2, false, get(a, 2), fc);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        access(a, 4, false, get(a, 4), fc);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        access(a, 1, true, v, fc);
        put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        access(a, 2, true, v, fc);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        access(a, 4, true, v, fc);
        put(a, 4, v);
    }
    void busLock(bool on) override {
        locked = on;
        (on ? locks : unlocks)++;
        calls.push_back(Call{0, 0, on, 0, 0});
    }
};

uint64_t randomRoot(mmu_model::Random& r) {
    const int dt = r.chance(10) ? 1 : 2 + r.below(2);
    uint64_t limit = 0x7fff; // L = 0: an upper limit that does not limit
    if (r.chance(30)) limit = r.chance(50) ? (uint64_t)r.below(0x8000) : (0x8000 | (uint64_t)r.below(0x8000));
    return limit << 48 | (uint64_t)dt << 32 | (r.next() & 0xfffffff0);
}

struct Counts {
    long steps = 0, walks = 0, faults = 0, busErrors = 0, other[2] = {0, 0};
};

void runOne(uint64_t seed, Counts& n) {
    mmu_model::Random r(seed);
    TestBus bus;
    bus.mem.seed = seed;
    m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68030)) {
        printf("FAIL setModel\n");
        failures++;
        return;
    }
    bus.put(0, 4, STACK);
    bus.put(4, 4, CODE);
    bus.put(8, 4, HANDLER);
    bus.put(HANDLER, 2, 0x4e71);
    cpu.reset();

    m68k::MmuRegisters m;
    m.tc = mmu_model::randomTc(r);
    m.crp = randomRoot(r);
    m.srp = randomRoot(r);
    m.tt0 = TT_FC5;
    m.tt1 = TT_FC6;
    if (!cpu.setMmuRegisters(m)) {
        printf("FAIL seed %llu: setMmuRegisters refused tc %08x\n", (unsigned long long)seed, m.tc);
        failures++;
        return;
    }
    mmu_model::TableMemory modelMem, otherMem[2];
    mmu_model::Mmu model(modelMem), other0(otherMem[0]), other1(otherMem[1]);
    mmu_model::Mmu* const others[2] = {&other0, &other1};
    for (mmu_model::Mmu* x : {&model, &other0, &other1}) {
        // Two choices of src/m68030_mmu.inc, where the manual can be read either way (README, the table search):
        x->options.usedInViolatingDescriptor = false; // no U in a descriptor with S = 1 (UM30 9-21; figure 9-29: U)
        x->options.initialShiftInOffset = true; // the IS bits stay in an early termination's address (UM30 9-34;
                                                // 9-33 and 9-10: cleared)
    }
    other0.options.usedInViolatingDescriptor = true; // the model's defaults, one at a time
    other1.options.initialShiftInOffset = false;
    for (mmu_model::Mmu* x : {&model, &other0, &other1}) {
        x->setTc(m.tc);
        x->setCrp(m.crp);
        x->setSrp(m.srp);
        x->setTt(0, m.tt0);
        x->setTt(1, m.tt1);
    }
    bool same[2] = {true, true};

    uint32_t pages[4];
    for (uint32_t& p : pages) p = r.next() & 0xffffff00;
    for (int step = 0; step < 12; step++) {
        const uint32_t la = pages[r.below(4)] | (r.next() & 0xfc);
        const int fc = r.below(5);
        const bool write = r.chance(40);
        const uint32_t value = r.next();
        const int failAt = r.chance(15) ? r.below(8) : -1;

        // The program, and the same memory for the models
        bus.put(CODE, 2, 0x0e90);
        bus.put(CODE + 2, 2, write ? 0x1800 : 0x1000);
        bus.put(CODE + 4, 2, 0x4e71);
        for (mmu_model::TableMemory* x : {&modelMem, &otherMem[0], &otherMem[1]}) {
            x->words = bus.mem.words;
            x->seed = seed;
            x->accesses = 0;
            x->failAt = failAt;
        }
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = c.dfc = (uint32_t)fc;
        if (!cpu.setControlRegisters(c)) {
            printf("FAIL setControlRegisters\n");
            failures++;
            return;
        }
        m68k::Registers regs;
        cpu.getRegisters(regs);
        regs.pc = CODE;
        regs.sr = 0x2700;
        regs.ssp = STACK;
        regs.a[0] = la;
        regs.d[1] = value;
        regs.prefetch[0] = (uint16_t)bus.get(CODE, 2);
        regs.prefetch[1] = (uint16_t)bus.get(CODE + 2, 2);
        cpu.setRegisters(regs);
        bus.calls.clear();
        bus.locks = bus.unlocks = bus.walkAccesses = 0;
        bus.failAt = failAt;
        cpu.step();

        const mmu_model::Kind kind = write ? mmu_model::kWrite : mmu_model::kRead;
        const mmu_model::Result want = model.access(la, fc, kind);
        mmu_model::Result alt[2];
        for (int k = 0; k < 2; k++) alt[k] = others[k]->access(la, fc, kind);

        // The core: busLock(true), the search, busLock(false) (all or nothing, first), then the access or the frame
        mmu_model::Walk walk;
        size_t i = 0;
        bool ok = bus.locks == (want.walk.empty() ? 0 : 1) && bus.unlocks == bus.locks;
        if (ok && bus.locks) {
            ok = bus.calls[0].size == 0 && bus.calls[0].write;
            for (i = 1; ok && i < bus.calls.size() && bus.calls[i].size != 0; i++) {
                const Call& x = bus.calls[i];
                ok = x.fc == 5 && x.size == 4;
                walk.push_back(mmu_model::WalkAccess{x.address, x.write, x.value});
            }
            ok = ok && i < bus.calls.size() && !bus.calls[i].write; // busLock(false)
            i++;
        }
        const bool faulted = cpu.pc() == HANDLER;
        ok = ok && walk == want.walk && faulted == want.fault;
        if (ok && faulted) { // the frame: writes to the stack with FC 5, then one read of the vector, and nothing else
            ok = bus.calls.size() > i + 1;
            for (size_t k = i; ok && k + 1 < bus.calls.size(); k++) {
                const Call& x = bus.calls[k];
                ok = x.size != 0 && x.write && x.fc == 5 && x.address >= STACK - 92 && // the $B frame (#140)
                     x.address + (uint32_t)x.size <= STACK;
            }
            const Call& v = bus.calls.back();
            ok = ok && v.size == 4 && !v.write && v.fc == 5 && v.address == 8;
        }
        if (ok && !faulted) {
            ok = i < bus.calls.size() && bus.calls[i].fc == fc && bus.calls[i].write == write &&
                 bus.calls[i].address == want.physical && bus.calls[i].size == 4 && i + 1 == bus.calls.size();
        }
        if (!ok) {
            failures++;
            if (failures <= 10) {
                printf("FAIL seed %llu step %d: tc %08x crp %016llx srp %016llx, %s fc %d at %08x, failAt %d\n",
                       (unsigned long long)seed, step, m.tc, (unsigned long long)m.crp, (unsigned long long)m.srp,
                       write ? "write" : "read", fc, la, failAt);
                printf("  model: fault %d physical %08x, %zu locked accesses\n", want.fault, want.physical,
                       want.walk.size());
                for (const mmu_model::WalkAccess& w : want.walk)
                    printf("    %s %08x %08x\n", w.write ? "w" : "r", w.address, w.value);
                printf("  core: fault %d, %d busLock(true)\n", faulted, bus.locks);
                for (const Call& x : bus.calls) {
                    if (!x.size) printf("    busLock(%s)\n", x.write ? "true" : "false");
                    else printf("    %s%d %08x %08x fc%d\n", x.write ? "w" : "r", x.size * 8, x.address, x.value, x.fc);
                }
            }
            return; // the states differ from here on
        }
        n.steps++;
        n.walks += !want.walk.empty();
        n.faults += want.fault;
        n.busErrors += failAt >= 0 && failAt < (int)want.walk.size();
        for (int k = 0; k < 2; k++) {
            if (same[k] && (alt[k].walk != want.walk || alt[k].fault != want.fault ||
                            (!want.fault && alt[k].physical != want.physical))) {
                same[k] = false;
                n.other[k]++;
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    const long runs = argc > 1 ? atol(argv[1]) : 20000;
    if (runs < 1) {
        printf("usage: %s [runs, from 1]\n", argv[0]);
        return 2;
    }
    {
        TestBus bus;
        m68k::Cpu cpu(&bus);
        if (!cpu.setModel(m68k::Model::M68030)) {
            printf("SKIP: no MC68030 in this build\n");
            return 0;
        }
    }
    Counts n;
    for (long seed = 1; seed <= runs; seed++) runOne((uint64_t)seed, n);
    // The default run must reach every kind of result
    if (argc == 1 && (n.walks < 10000 || n.faults < 10000 || n.steps - n.faults < 10000 || n.busErrors < 1000)) {
        printf("FAIL: too few searches, faults, translations or bus errors in the search\n");
        failures++;
    }
    printf("%ld runs, %ld steps: %ld with a table search, %ld bus error exceptions, %ld with a bus error in the "
           "search\n",
           runs, n.steps, n.walks, n.faults, n.busErrors);
    printf("runs that differ with the model's defaults (not checked): usedInViolatingDescriptor %ld, "
           "initialShiftInOffset %ld\n",
           n.other[0], n.other[1]);
    if (failures) printf("%d FAILED\n", failures);
    else printf("all passed\n");
    return failures ? 1 : 0;
}
