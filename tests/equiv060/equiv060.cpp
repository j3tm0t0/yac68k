// Is the 68060 of this library the same as that of another one? Runs random programs (program.h) and prints a hash of
// what a program that embeds the core can see (below). Built once with each library, by run.sh, which compares the
// output and shows the first difference.
//
//   equiv060 [options] SEED [COUNT]      one line for each seed: the seed, its hash, slices, clocks
//     -c               the hash after every slice too
//     -t FIRST LAST    also a trace of the slices FIRST to LAST: every Bus call with cycles(), the registers after each
//                      step or run(), and all states after each slice. The hashes stay the same
//     -s               no hashes: what the programs do (instructions, vectors, hits, pairs, stalls), counted with step()
//     -e PERCENT       the length of a seed: percent of the normal number of slices
//     -p               Cpu::pc() in the Bus calls too
//     -g               the registers and translate() of the access in the Bus calls too. The library does not promise when
//                      an instruction changes them, so another version can differ here and be right
//     -x HASH          exit status 1 if the hash of all seeds together is not this one: the test m68060_equiv_test, with
//                      the hash of 1.3.0. A change that is meant to change the 68060 (or program.h) puts the new one in
//                      CMakeLists.txt, after run.sh has shown that nothing else changed
//
// Compared: every Bus call with its address, size, value, function code and Cpu::cycles() at that moment; what step()
// and run() return; the registers and cycles() after each of them; and regularly CpuState, Mmu060State, Cache060State,
// Fpu060State and the memory. Only the public API is used, so the program builds with every version from 1.2.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <new>

#include "program.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

using namespace equiv060;
using m68k::Cache060State;
using m68k::Cpu;
using m68k::CpuState;
using m68k::Fpu060State;
using m68k::Mmu060State;
using m68k::Model;

// ---- the hash and the trace ----

static uint64_t hash;
static bool tracing = false, withPc = false, withRegisters = false;
static void registers();
static inline void mix(uint64_t v) {
    hash = (hash ^ v) * 0x9fb21c651e98df25ull;
    hash ^= hash >> 32;
}
// A result that the comparison has to show too
static void need(bool ok, const char* what) {
    mix(ok);
    if (tracing) printf("  %s: %d\n", what, ok);
}
// A value with a name: into the hash, or only printed
struct Mixer {
    void operator()(const char*, uint64_t v) { mix(v); }
    void operator()(const char*, int, uint64_t v) { mix(v); }
};
struct Printer {
    const char* of;
    void operator()(const char* name, uint64_t v) { printf("    %s.%s %llx\n", of, name, (unsigned long long)v); }
    void operator()(const char* name, int i, uint64_t v) {
        if (v) printf("    %s.%s[%d] %llx\n", of, name, i, (unsigned long long)v);
    }
};

template <class F> static void visit(const CpuState& s, F& f) {
#define V(x) f(#x, (uint64_t)s.x)
    V(version); V(model);
    for (int i = 0; i < 8; i++) f("d", i, s.d[i]);
    for (int i = 0; i < 8; i++) f("a", i, s.a[i]);
    V(inactiveSp); V(pc); V(ird); V(irc); V(flagX); V(flagN); V(flagZ); V(flagV); V(flagC); V(sflag); V(tflag);
    V(imask); V(cycles); V(ipl); V(lastIpl); V(nmiPending); V(halted); V(stopped); V(inGroup0); V(faultPc);
    V(faultNotInstr); V(noTrace); V(inIack); V(curOp); V(vbr); V(sfc); V(dfc); V(t0flag); V(mflag); V(otherSsp);
    V(cacr); V(caar); V(holdAddr); V(holdData); V(holdValid); V(cacheDisabled); V(overlap); V(copState);
    V(copInterrupts); V(copOp); V(copIrc); V(copInternal); V(copFormat); V(copPc); V(copEa); V(loopActive); V(loopOp);
    V(loopStart); V(failedFetch); V(failedFetchNext); V(failedFetchAtc); V(interruptHeld); V(failedFetchLow);
}
template <class F> static void visit(const Mmu060State& s, F& f) {
    V(version); V(model);
    V(registers.tc); V(registers.urp); V(registers.srp); V(registers.itt0); V(registers.itt1); V(registers.dtt0);
    V(registers.dtt1); V(control.buscr); V(control.pcr);
    for (int i = 0; i < 64; i++) f("inst.tag", i, s.inst.tag[i]), f("inst.data", i, s.inst.data[i]);
    for (int i = 0; i < 64; i++) f("data.tag", i, s.data.tag[i]), f("data.data", i, s.data.data[i]);
    V(inst.counter); V(data.counter); V(fetchFault); V(lock);
}
template <class F> static void visit(const Cache060State& s, F& f) {
    V(version); V(model);
    for (int k = 0; k < 2; k++) {
        const Cache060State::Lines& c = k ? s.data : s.inst;
        for (int i = 0; i < 512; i++) f(k ? "data.tag" : "inst.tag", i, c.tag[i]);
        for (int i = 0; i < 2048; i++) f(k ? "data.data" : "inst.data", i, c.data[i >> 2][i & 3]);
    }
    V(inst.counter); V(data.counter);
    V(timing.busBusy); V(timing.lineBusy); V(timing.fpuBusy); V(timing.changed); V(timing.quick); V(timing.loaded);
    V(timing.pairable); V(timing.prevChanged); V(timing.prevQuick); V(timing.prevLoaded); V(timing.lastExec);
    V(timing.lastAddr); V(timing.lastStall); V(timing.lastMem); V(timing.lastMoveL); V(timing.lastOpL);
}
template <class F> static void visit(const Fpu060State& s, F& f) {
    V(version);
    for (int i = 0; i < 8; i++) f("fp.signExp", i, s.fp[i].signExp), f("fp.mant", i, s.fp[i].mant);
    V(fpcr); V(fpsr); V(fpiar); V(operand.signExp); V(operand.mant); V(used); V(pending); V(waits);
#undef V
}

// ---- the machine: two CPUs that take turns, one memory ----

static uint8_t mem[MEM + 4], original[MEM + 4];
static m68k::M68060Unit units[2];
static m68k::M68060Fpu fpus[2];
// Memory for decoded instructions, if the library takes it (M68060Unit::setBlockMemory()): its size and place by the
// seed. It must not change anything that can be seen
template <class UNIT>
static auto giveMemory(UNIT& u, int i, uint32_t seed, int) -> decltype(UNIT::MIN_BLOCK_MEMORY, void()) {
    alignas(8) static char memory[2][(1 << 20) + 64];
    if (seed % 4 == 3) {
        (void)u.setBlockMemory(nullptr, 0); // without
    } else if (!u.setBlockMemory(memory[i] + seed % 61, seed % 3 ? sizeof memory[i] - 64 : UNIT::MIN_BLOCK_MEMORY)) {
        fprintf(stderr, "setBlockMemory() failed\n");
        exit(2);
    }
}
template <class UNIT> static void giveMemory(UNIT&, int, uint32_t, long) {}
alignas(void*) static unsigned char extensions[2][Cpu::extensionSize(2)];
static Cpu* cpus[2];
static Cpu* cpu; // the one that runs
static int active;
static Program* program;

// What Bus callbacks do, by the seed
struct Events {
    bool on = false;      // in step(), run(), reset() or a snoop
    int depth = 0;        // in a callback already
    int64_t left = 0;     // calls of the Bus until the next one
    uint32_t period = 0;  // on average; 0: none
    uint32_t weight[7];   // wait, IPL, endRun(), busError(), snoop, fast page, change of code by a device
    uint32_t total = 0;
    int waits = 0;        // fixed ones, by the address
    uint32_t inhibit = 0; // areas of 64 KB that Bus::cacheInhibit() keeps out of the caches
    bool failMore = false; // then the next call ends with one too: the same instruction, if the write was a buffered one
    bool failNow = false;
    int failWrite = 0;    // the write that ends with a bus error, counted from the next one; 0: none
};
static Events ev;
static uint64_t events[7]; // how many of each: printStats()
static Rng br(0); // the random numbers of the Bus

static void setFast(uint32_t page, uint32_t how) { // bit 0: supervisor reads, 1: its writes, 2, 3: the user's
    uint8_t* const at = mem + ((page & 15) << 16);
    for (int i = 0; i < 2; i++) {
        need(cpus[i]->setFastPage32(true, page, how & 1 ? at : nullptr, how & 2 ? at : nullptr), "setFastPage32");
        need(cpus[i]->setFastPage32(false, page, how & 4 ? at : nullptr, how & 8 ? at : nullptr), "setFastPage32");
    }
}
static uint32_t anyPage(Rng& r) { // one of those that the programs use
    const uint32_t k = r.below(8), page = r.below(16);
    return k == 0 ? page + 16 : k == 1 ? page + 256 : page;
}
static uint32_t anyFast(Rng& r) {
    static const uint8_t how[6] = {0, 15, 15, 5, 3, 12};
    return how[r.below(6)];
}
// A place of the code that changes, in memory
static void flipCode(Rng& r, bool known) { // known: to the caches
    if (!program->patchCount) return;
    const Patch& c = program->patches[r.below((uint32_t)program->patchCount)];
    const uint32_t addr = c.addr;
    if (known) {
        const bool ok = cpu->cacheSnoopWrite(addr, 2);
        need(ok, "snoop");
        if (!ok) return;
    }
    mem[addr] ^= (uint8_t)(c.flip >> 8);
    mem[addr + 1] ^= (uint8_t)c.flip;
}

static void mixTranslation(const m68k::Translation& t) {
    mix((uint64_t)t.physical << 32 | (uint32_t)t.fault << 16 | (uint32_t)t.source << 8 | (uint32_t)t.cacheMode << 4 |
        (uint32_t)t.writeProtected << 1 | (uint32_t)t.supervisorOnly);
}

struct TestBus : m68k::Bus {
    // An access of the CPU, as note() has it
    struct Access {
        const char* name;
        uint32_t kind, a, v; // v: 0 for a read
        int fc;
        bool write;
    };
    void fail(const Access& x) { // a call that ends with a bus error is compared too
        note(x.name, x.kind + 16, x.a, x.v, x.fc);
        if (tracing) printf("  ... ends with a bus error\n");
        cpu->busError(x.a, x.write, x.fc);
    }
    void event(const Access& x) {
        const uint32_t a = x.a;
        if (ev.depth || !ev.on || !ev.period) return;
        ev.left = 1 + br.below(2 * ev.period);
        uint32_t k = br.below(ev.total);
        int what = 0;
        while (k >= ev.weight[what]) k -= ev.weight[what], what++;
        if (tracing) printf("  event %d\n", what);
        events[what]++;
        switch (what) {
        case 0: cpu->addCycles((int)br.below(br.one(8) ? 200 : 6)); break;
        case 1: cpu->setIPL((int)br.below(8)); break;
        case 2: cpu->endRun(); break;
        case 3: {
            const uint32_t at = a & (MEM - 1);
            if ((at < POINTERS || at >= TABLES) && !br.one(12)) break; // mostly not in the handlers: that halts
            fail(x);
            break;
        }
        case 4: {
            uint32_t at = br.below(MEM);
            if (br.one(4)) at |= br.one(2) ? 0x100000 : 0x1000000;
            const uint32_t n = 1 + br.below(br.one(4) ? 3000 : 40);
            if (overlaps(at, n, a)) break;
            ev.depth++;
            const bool ok = br.one(2) ? cpu->cacheSnoopRead(at, n) : cpu->cacheSnoopWrite(at, n);
            ev.depth--;
            need(ok, "snoop");
            break;
        }
        case 5: {
            const uint32_t page = anyPage(br);
            setFast(page, anyFast(br));
            break;
        }
        default: {
            if (!program->patchCount) break;
            const Patch& c = program->patches[br.below((uint32_t)program->patchCount)];
            if (overlaps(c.addr, 2, a)) break;
            ev.depth++;
            const bool ok = cpu->cacheSnoopWrite(c.addr, 2);
            ev.depth--;
            need(ok, "snoop");
            if (!ok) break;
            mem[c.addr] ^= (uint8_t)(c.flip >> 8);
            mem[c.addr + 1] ^= (uint8_t)c.flip;
            break;
        }
        }
    }
    // Whether n bytes at at touch the line of a, which the CPU reads or writes now
    static bool overlaps(uint32_t at, uint32_t n, uint32_t a) {
        return (a & ~15u) < at + n && at < (a & ~15u) + 16;
    }
    void before(const char* name, uint32_t kind, uint32_t a, uint32_t v, int fc, bool write) {
        const Access x = {name, kind, a, v, fc, write};
        if (ev.waits && !ev.depth && ev.on) cpu->addCycles((int)((a >> 17) & 3) * ev.waits);
        if (ev.failNow) {
            ev.failNow = false;
            fail(x);
        }
        if (write && ev.failWrite && !--ev.failWrite) {
            ev.failNow = ev.failMore;
            fail(x);
        }
        if (--ev.left <= 0) event(x);
    }
    static void observed() { // what a callback can read, with -p and -g
        if (withPc) mix(cpu->pc());
        if (withRegisters) registers();
    }
    void note(const char* name, uint32_t kind, uint32_t a, uint32_t v, int fc) {
        m68k::Translation t;
        mix((uint64_t)a << 32 | v);
        mix(cpu->cycles());
        mix(kind << 8 | (uint32_t)fc);
        observed();
        if (withRegisters) {
            const bool write = strstr(name, "rite") != nullptr;
            need(cpu->translate(a, fc & 3 ? fc : 5, write, t), "translate");
            mixTranslation(t);
        }
        if (tracing) {
            printf("  %s %08x %x fc%d @%llu", name, a, v, fc, (unsigned long long)cpu->cycles());
            if (kind >> 8) printf(" size %u", kind >> 8);
            if (withPc) printf(" pc %08x", cpu->pc());
            if (withRegisters)
                printf(" translate %08x fault %u source %u mode %u wp %d s %d", t.physical, (unsigned)t.fault,
                       (unsigned)t.source, (unsigned)t.cacheMode, t.writeProtected, t.supervisorOnly);
            printf("\n");
        }
    }
    static uint8_t* at(uint32_t a) { return mem + (a & (MEM - 1)); }
    uint8_t read8(uint32_t a, int fc) override {
        before("read8", 1, a, 0, fc, false);
        note("read8", 1, a, *at(a), fc);
        return *at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        before("read16", 2, a, 0, fc, false);
        const uint16_t v = (uint16_t)(at(a)[0] << 8 | *at(a + 1));
        note("read16", 2, a, v, fc);
        return v;
    }
    uint32_t read32(uint32_t a, int fc) override {
        before("read32", 3, a, 0, fc, false);
        const uint32_t v = get32(at(a & ~3u));
        note("read32", 3, a, v, fc);
        return v;
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        before("write8", 4, a, v, fc, true);
        note("write8", 4, a, v, fc);
        *at(a) = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        before("write16", 5, a, v, fc, true);
        note("write16", 5, a, v, fc);
        put16(at(a & ~1u), v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        before("write32", 6, a, v, fc, true);
        note("write32", 6, a, v, fc);
        put32(at(a & ~3u), v);
    }
    uint8_t tasRead(uint32_t a, int fc) override {
        before("tasRead", 7, a, 0, fc, false);
        note("tasRead", 7, a, *at(a), fc);
        return *at(a);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        before("tasWrite", 8, a, v, fc, true);
        note("tasWrite", 8, a, v, fc);
        *at(a) = v;
    }
    int interruptAck(int level) override {
        if (!br.one(8)) cpu->setIPL(br.one(3) ? (int)br.below(8) : 0);
        before("interruptAck", 9, (uint32_t)level, 0, 7, false);
        const uint32_t k = br.below(8);
        const int v = k < 4 ? -1 : k == 4 ? -2 : 64 + (int)br.below(192);
        note("interruptAck", 9, (uint32_t)level, (uint32_t)v, 7);
        return v;
    }
    void resetDevices() override { note("resetDevices", 10, 0, 0, 0); }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        before("cpuSpaceRead", 11 | (uint32_t)size << 8, a, 0, 7, false);
        v = br.next();
        note("cpuSpaceRead", 11 | (uint32_t)size << 8, a, v, 7);
        return !br.one(3);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        before("cpuSpaceWrite", 12 | (uint32_t)size << 8, a, v, 7, true);
        note("cpuSpaceWrite", 12 | (uint32_t)size << 8, a, v, 7);
        return !br.one(3);
    }
    int portWidth(uint32_t a, int fc) override {
        note("portWidth", 13, a, 0, fc);
        return 32;
    }
    void busLock(bool locked) override { note("busLock", 14, locked, 0, 0); }
    bool cacheInhibit(uint32_t a, int fc) override {
        const bool v = (ev.inhibit >> ((a >> 16) & 15)) & 1;
        note("cacheInhibit", 15, a, v, fc);
        return v;
    }
    bool peek32(uint32_t a, int fc, uint32_t& v) override {
        v = get32(at(a & ~3u));
        mix((uint64_t)a << 32 | v);
        mix(cpu->cycles());
        mix((uint32_t)fc);
        observed(); // without translate(), which calls this
        if (tracing) {
            printf("  peek32 %08x %x fc%d @%llu", a, v, fc, (unsigned long long)cpu->cycles());
            if (withPc) printf(" pc %08x", cpu->pc());
            printf("\n");
        }
        return true;
    }
};

// ---- what is compared after a step ----

static void registers() {
    m68k::Registers g;
    cpu->getRegisters(g);
    for (int i = 0; i < 8; i += 2) mix((uint64_t)g.d[i] << 32 | g.d[i + 1]);
    for (int i = 0; i < 6; i += 2) mix((uint64_t)g.a[i] << 32 | g.a[i + 1]);
    mix((uint64_t)g.a[6] << 32 | g.usp);
    mix((uint64_t)g.ssp << 32 | g.pc);
    mix((uint64_t)g.sr << 32 | (uint32_t)g.prefetch[0] << 16 | g.prefetch[1]);
    mix(cpu->cycles());
    const uint32_t flags = (cpu->halted() ? 1u : 0) | (cpu->stopped() ? 2u : 0) | (cpu->waitingInStop() ? 4u : 0);
    mix(flags);
    mix(cpu->pc());
    if (!tracing) return;
    printf(" registers cycles %llu pc %08x sr %04x words %04x %04x flags %u pc() %08x\n  d",
           (unsigned long long)cpu->cycles(), g.pc, g.sr, g.prefetch[0], g.prefetch[1], flags, cpu->pc());
    for (int i = 0; i < 8; i++) printf(" %08x", g.d[i]);
    printf("\n  a");
    for (int i = 0; i < 7; i++) printf(" %08x", g.a[i]);
    printf(" usp %08x ssp %08x\n", g.usp, g.ssp);
}

struct Saved {
    CpuState c;
    Mmu060State m;
    Cache060State k;
    Fpu060State f;
};
static Saved now, older, looked;
static bool haveOlder;

static void save(Saved& s) {
    cpu->saveState(s.c);
    need(cpu->saveMmu060State(s.m), "saveMmu060State");
    need(cpu->saveCache060State(s.k), "saveCache060State");
    fpus[active].saveState(s.f);
}
static void load(const Saved& s) {
    need(cpu->loadState(s.c), "loadState");
    need(cpu->loadMmu060State(s.m), "loadMmu060State");
    need(cpu->loadCache060State(s.k), "loadCache060State");
    if (s.c.model == Model::M68060) need(fpus[active].loadState(s.f), "Fpu060State");
}
static void hashMemory() {
    uint64_t h[4] = {1, 2, 3, 4};
    for (uint32_t i = 0; i < MEM; i += 32)
        for (int k = 0; k < 4; k++) {
            uint64_t v = 0;
            const uint8_t* const p = mem + i + 8 * k;
            for (int n = 0; n < 8; n++) v |= (uint64_t)p[n] << (8 * n);
            h[k] = (h[k] ^ v) * 0x9fb21c651e98df25ull;
            h[k] ^= h[k] >> 29;
        }
    for (int k = 0; k < 4; k++) mix(h[k]);
}
static uint8_t shown[MEM]; // the memory as the last trace of a slice left it
static void states(int slice, bool last) {
    const bool all = last || (slice & 7) == 7;
    if ((slice & 3) == 3 || all) {
        Mixer m;
        cpu->saveState(looked.c);
        visit(looked.c, m);
        if (all) {
            need(cpu->saveMmu060State(looked.m), "saveMmu060State");
            need(cpu->saveCache060State(looked.k), "saveCache060State");
            fpus[active].saveState(looked.f);
            visit(looked.m, m), visit(looked.k, m), visit(looked.f, m);
            need(cpu->hasDirtyCacheLines(), "hasDirtyCacheLines");
        }
    }
    if ((slice & 15) == 15 || last) hashMemory();
    if (!tracing) return;
    cpu->saveState(looked.c);
    cpu->saveMmu060State(looked.m);
    cpu->saveCache060State(looked.k);
    fpus[active].saveState(looked.f);
    Printer a = {"CpuState"}, b = {"Mmu060State"}, c = {"Cache060State"}, d = {"Fpu060State"};
    visit(looked.c, a), visit(looked.m, b), visit(looked.k, c), visit(looked.f, d);
    for (uint32_t i = 0; i < MEM; i += 4)
        if (memcmp(mem + i, shown + i, 4)) printf("    memory %05x %08x\n", i, get32(mem + i));
    memcpy(shown, mem, MEM);
}

#include "stats.h"

// ---- a seed ----

struct Seed {
    Rng r;
    Style st;
    Model model;
    bool mmu, p8;
    m68k::Mmu060Registers mmuRegs;
    uint32_t sliceStyle;
    int bad = 0; // slices whose end is not in the code
    explicit Seed(uint64_t seed) : r(seed) {}

    uint32_t ttr(bool data) {
        if (r.one(2)) return 0;
        uint32_t v = 0x8000;
        const uint32_t area = r.below(3);
        if (area == 1) v |= 0x01000000;       // the third view of the memory
        if (area == 2 && !st.mmu) v |= 0x00ff0000; // everything
        v |= r.below(4) << 13;
        uint32_t mode = r.below(4);
        if (!data && r.one(2)) mode = 0;
        v |= mode << 5;
        v |= r.below(4) << 8;
        if (data && area == 1 && r.one(5)) v |= 4;
        return v;
    }
    void style(uint64_t seed) {
        const uint32_t m = (uint32_t)(seed & 7);
        model = m == 6 ? Model::M68LC060 : m == 7 ? Model::M68EC060 : Model::M68060;
        mmu = r.pct(60);
        p8 = r.one(3);
        st.mmu = mmu;
        st.fpu = model == Model::M68060;
        st.traces = r.one(4);
        st.bigLoops = r.one(2);
        st.locks = r.one(6);
        st.pairs = r.one(3) ? 85 : 55;
        st.idioms = r.one(3) ? 25 : 6;
        st.fp = !st.fpu ? r.below(2) : r.one(3) ? 30 : r.below(8);
        st.system = r.one(3) ? 0 : 1 + r.below(15);
        st.selfModify = r.one(3) ? 0 : 1 + r.below(r.one(3) ? 40 : 12);
        st.walks = r.one(3) ? 0 : 1 + r.below(20);
        st.faulty = r.one(4) ? 0 : 2 + r.below(r.one(4) ? 60 : 20);
        st.collide = r.below(3) * 40;
        st.misaligned = r.one(3) ? 0 : r.below(30);
        const uint32_t profile = r.below(10);
        st.cacr[0] = 0xa0808000u, st.cacr[1] = 0x20808000u, st.cacr[2] = 0x80808000u, st.cacr[3] = 0xa0808000u;
        if (profile >= 4) {
            st.cacr[0] = 0x80008000u | (r.next() & 0x20800000u);
            for (int i = 1; i < 4; i++) {
                const uint32_t v = r.next() & 0xf880e000u;
                st.cacr[i] = r.one(4) ? v : v | 0x80008000u;
            }
        }
        if (profile >= 7) st.cacr[0] = st.cacr[1];
        if (profile == 9) st.cacr[0] = 0;
        const uint32_t p = p8 ? 0x4000u : 0;
        for (int i = 0; i < 4; i++) st.tc[i] = mmu ? 0x8000u | p : p;
        if (mmu) {
            st.tc[1] |= r.next() & 0x3c00;
            st.tc[2] = p | (r.next() & 0x03de); // off, with the default attributes
            if (r.one(3)) st.tc[0] |= r.next() & 0x0c00;
        } else {
            for (int i = 0; i < 4; i++)
                if (r.one(2)) st.tc[i] |= r.next() & 0x03de;
            if (r.one(3)) st.tc[1 + r.below(3)] |= 0x20; // no writes at all
        }
        for (int i = 0; i < 4; i++) st.itt[i] = ttr(false), st.dtt[i] = ttr(true);
        if (mmu && r.pct(60)) st.itt[0] = st.dtt[0] = st.itt[1] = st.dtt[1] = 0;
        st.pcr[0] = r.pct(75) ? 1 : 0;
        st.pcr[1] = st.pcr[0] ^ 1;
        if (r.one(10)) st.pcr[1] |= 2;
        sliceStyle = r.below(4);

        ev = Events();
        static const uint16_t periods[8] = {0, 0, 10, 40, 100, 300, 1000, 3000};
        ev.period = periods[r.below(8)];
        for (int i = 0; i < 7; i++) {
            ev.weight[i] = r.one(3) ? 0 : 1 + r.below(8);
            if (i == 3 && r.one(2)) ev.weight[i] = 0;
            ev.total += ev.weight[i];
        }
        if (!ev.total) ev.period = 0;
        ev.left = 1;
        ev.failWrite = 0;
        ev.waits = r.one(4) ? 1 + (int)r.below(3) : 0;
        ev.inhibit = r.one(4) ? r.next() & r.next() & 0xfffe : 0;
    }

    // The translation tables: both trees map 0, $100000 and $1000000 to the memory, with their own attributes
    void tables() {
        memset(mem + TABLES, 0, 0x2000);
        const uint32_t modes = r.below(4); // write-through, copyback, any, mostly copyback
        for (int tree = 0; tree < 2; tree++) {
            const uint32_t root = tree ? TABLES_USER : TABLES;
            put32(mem + root, (root + 0x200) | 2 | (r.one(2) ? 8 : 0));
            for (uint32_t view = 0; view < 3; view++)
                for (uint32_t i = 0; i < 4; i++) {
                    const uint32_t table = root + 0x400 + (view * 4 + i) * 0x100;
                    put32(mem + root + 0x200 + 4 * ((view == 2 ? 64 : view * 4) + i), table | 2);
                    for (uint32_t k = 0; k < (p8 ? 32u : 64u); k++) {
                        uint32_t pa = i << 18 | k << (p8 ? 13 : 12);
                        const uint32_t size = p8 ? 0x2000 : 0x1000;
                        const bool kernel = pa < POINTERS || (pa < USP_TOP && pa + size >= USP_TOP) || pa >= TABLES;
                        if (view == 1) pa += 0x100000;
                        if (view == 2) pa += 0x1000000;
                        if (view && r.one(3)) pa &= MEM - 1; // the same physical address as the first view
                        const bool isCode = (pa & (MEM - 1)) >= CODE && (pa & (MEM - 1)) < CODE + CODE_SIZE;
                        if (isCode && tree && r.one(3)) pa += SHADOW;
                        uint32_t d = pa | 1;
                        uint32_t mode = modes < 2 ? modes : modes == 2 || r.one(5) ? r.below(4) : 1;
                        if ((pa & (MEM - 1)) >= TABLES && !r.one(4)) mode = 2;
                        d |= mode << 5;
                        d |= r.below(4) << 8;
                        if (r.one(4)) d |= 0x400;
                        if (r.one(2)) d |= 8 | (r.one(2) ? 0x10 : 0);
                        if (kernel) {
                            if (tree && r.one(2) && (pa & (MEM - 1)) < POINTERS) d |= 0x80;
                        } else {
                            const uint32_t odd = r.below(60);
                            if (odd == 0) d |= 4;
                            if (odd == 1) d |= 0x80;
                            if (odd == 2) d &= ~3u;
                        }
                        put32(mem + table + 4 * k, d);
                    }
                }
        }
    }

    void setMmu() {
        mmuRegs.tc = st.tc[0];
        mmuRegs.urp = TABLES_USER;
        mmuRegs.srp = TABLES;
        mmuRegs.itt0 = st.itt[0], mmuRegs.itt1 = st.itt[1], mmuRegs.dtt0 = st.dtt[0], mmuRegs.dtt1 = st.dtt[1];
        need(cpu->setMmu060Registers(mmuRegs), "setMmu060Registers");
    }
    void setPcr(uint32_t v) {
        m68k::Control060Registers c;
        cpu->getControl060Registers(c);
        c.pcr = (c.pcr & ~3u) | v;
        need(cpu->setControl060Registers(c), "setControl060Registers");
    }
    void setCacr(uint32_t v) {
        m68k::ControlRegisters c;
        cpu->getControlRegisters(c);
        c.cacr = v;
        static const uint8_t fcs[4] = {1, 2, 5, 6};
        c.sfc = fcs[r.below(4)];
        c.dfc = fcs[r.below(4)];
        need(cpu->setControlRegisters(c), "setControlRegisters");
    }
    // From the outside: to the start of a block
    void enter(int b) {
        m68k::Registers g;
        cpu->getRegisters(g);
        for (int i = 0; i < 8; i++) g.d[i] = r.one(3) ? r.next() : r.below(64);
        for (int i = 0; i < 7; i++) g.a[i] = DATA + r.below(DATA_SIZE - 0x100) * 1u;
        g.usp = USP_TOP, g.ssp = SSP_TOP;
        g.sr = program->blockSr[b];
        g.pc = program->blockAt[b];
        const uint32_t words = get32(mem + (g.pc & (MEM - 1)));
        g.prefetch[0] = (uint16_t)(words >> 16), g.prefetch[1] = (uint16_t)words;
        cpu->setRegisters(g);
        if (tracing) printf(" enter block %d\n", b);
    }
    // Before the harness itself changes the memory, which has to work: without the bus error that waits for a write
    void deviceWrites(uint32_t at, uint32_t n) {
        ev.failWrite = 0;
        ev.failNow = false;
        need(cpu->cacheSnoopWrite(at, n), "cacheSnoopWrite");
    }

    void returned(int64_t used) {
        mix((uint64_t)used);
        clocks += (uint64_t)used;
        if (tracing) printf(" returned %lld\n", (long long)used);
    }
    void slice() {
        const uint32_t k = r.below(100);
        ev.on = true;
        if (tracing) printf(" run\n");
        if (k < (sliceStyle == 0 ? 50u : 8u)) {
            const uint32_t n = 1 + r.below(60);
            for (uint32_t i = 0; i < n; i++) {
                returned(cpu->step());
                registers();
            }
        } else if (k < (sliceStyle == 1 ? 50u : 16u)) {
            const uint32_t n = 1 + r.below(60);
            for (uint32_t i = 0; i < n; i++) {
                returned(cpu->run(1));
                registers();
            }
        } else if (k < 40) {
            const uint32_t n = 1 + r.below(12), most = 1 + r.below(400);
            for (uint32_t i = 0; i < n; i++) {
                returned(cpu->run(1 + r.below(most)));
                registers();
            }
        } else {
            const uint32_t clocks = k < 90 ? 1 + r.below(2560) : 1 + r.below(20000);
            returned(cpu->run(clocks));
            registers();
        }
        ev.on = false;
    }

    // Something from the outside between two slices
    void outside() {
        const uint32_t k = r.below(32);
        if (tracing) printf(" outside %u\n", k);
        switch (k) {
        case 0: case 1: // saved and loaded again
            save(now);
            load(now);
            break;
        case 2: case 3: // the other CPU goes on
            save(now);
            active ^= 1;
            cpu = cpus[active];
            load(now);
            break;
        case 4: // the registers alone: the caches are empty then
            if (r.one(3)) need(cpu->cacheSnoopRead(0, 0xffffffff), "cacheSnoopRead");
            cpu->saveState(now.c);
            need(cpu->loadState(now.c), "loadState");
            break;
        case 5: // an older state: the caches do not fit the memory
            if (haveOlder && r.one(2)) load(older);
            else save(older), haveOlder = true;
            break;
        case 6: {
            const uint32_t at = r.below(MEM);
            need(cpu->cacheSnoopRead(at, 1 + r.below(r.one(3) ? 0x20000 : 64)), "cacheSnoopRead");
            break;
        }
        case 7: { // a device writes data
            const uint32_t at = DATA + r.below(DATA_SIZE - 0x1000), n = 1 + r.below(r.one(3) ? 0x1000 : 64);
            if (cpu->cacheSnoopWrite(at, n))
                for (uint32_t i = 0; i < n; i++) mem[at + i] = (uint8_t)(mem[at + i] + 1);
            break;
        }
        case 8: case 9: case 10: { // the code changes in memory, and the caches know it or not
            const uint32_t n = 1 + r.below(4);
            for (uint32_t i = 0; i < n; i++) {
                const bool known = !r.one(3);
                flipCode(r, known);
            }
            break;
        }
        case 11: need(cpu->setCacheDisabled(r.one(2)), "setCacheDisabled"); break;
        case 12: {
            const uint64_t v = r.next();
            cpu->setCycles(r.one(3) ? 0ull - r.below(3000) : v << r.below(20));
            break;
        }
        case 13: {
            const uint32_t page = anyPage(r);
            setFast(page, anyFast(r));
            break;
        }
        case 14: {
            const uint32_t page = anyPage(r), n = 1 + r.below(4), c = r.below(4);
            for (int i = 0; i < 2; i++) need(cpus[i]->setPageClass(page, n, (int)c), "setPageClass");
            break;
        }
        case 15: {
            m68k::Registers g;
            cpu->getRegisters(g);
            const uint32_t n = r.below(12);
            if (n < 6) g.d[n] = r.below(64);
            cpu->setRegisters(g);
            break;
        }
        case 16: setCacr(st.cacr[r.below(4)]); break;
        case 17: setMmu(); break;
        case 18: setPcr(st.pcr[r.below(2)]); break;
        case 19: case 20:
            for (int i = 0; i < 4; i++) {
                m68k::Translation t;
                uint32_t at = r.below(MEM);
                if (r.one(4)) at += 0x1000000;
                static const uint8_t fcs[4] = {1, 2, 5, 6};
                const int fc = fcs[r.below(4)];
                need(cpu->translate(at, fc, r.one(2), t), "translate");
                mixTranslation(t);
                if (tracing)
                    printf("  translate %08x fc%d: %08x fault %u source %u mode %u wp %d s %d\n", at, fc, t.physical,
                           (unsigned)t.fault, (unsigned)t.source, (unsigned)t.cacheMode, t.writeProtected,
                           t.supervisorOnly);
            }
            break;
        case 21: // another model and back: everything but the registers is new
            if (r.one(4)) {
                need(cpu->setModel(model == Model::M68LC060 ? Model::M68EC060 : Model::M68LC060), "setModel");
                need(cpu->setModel(model), "setModel");
                setMmu(), setPcr(st.pcr[0]);
            }
            break;
        case 22: { // other code in the place of a block
            const int b = (int)r.below(Program::BLOCKS);
            if (!r.one(4)) deviceWrites(program->blockAt[b], Program::BLOCK_SIZE);
            program->rewriteBlock(b);
            memcpy(original + program->blockAt[b], mem + program->blockAt[b], Program::BLOCK_SIZE);
            break;
        }
        case 23:
            if (r.one(6)) {
                ev.on = true;
                cpu->reset();
                ev.on = false;
                registers();
                setMmu(), setPcr(st.pcr[0]), setCacr(st.cacr[0]);
            }
            break;
        case 24: {
            m68k::M68060FpuRegisters f;
            fpus[active].getRegisters(f);
            f.fp[r.below(8)].signExp ^= 0x8000;
            if (model == Model::M68060) need(fpus[active].setRegisters(f), "M68060Fpu::setRegisters");
            break;
        }
        case 25: // memory for decoded instructions: another place, or none
            giveMemory(units[active], active, r.below(1000), 0);
            break;
        case 26: case 27: { // a bus error in a snoop, which writes what only the caches have
            const bool write = r.one(3);
            const uint32_t at = r.one(2) ? 0 : (uint32_t)DATA, n = r.one(2) ? 0x100000 : 0x4000;
            ev.on = true;
            ev.failMore = false;
            ev.failWrite = 1 + (int)r.below(6);
            need(write ? cpu->cacheSnoopWrite(at, n) : cpu->cacheSnoopRead(at, n),
                 write ? "cacheSnoopWrite" : "cacheSnoopRead");
            ev.failWrite = 0;
            ev.on = false;
            break;
        }
        case 28: refused(); break;
        case 30: // in what runs next, also in a push
            ev.failMore = r.one(2);
            ev.failWrite = 1 + (int)r.below(r.one(2) ? 4 : 60);
            break;
        case 29: // an NMI that is gone before the CPU looks, and one that stays for a while
            cpu->setIPL(7);
            if (r.one(3)) {
                returned(cpu->step());
                registers();
            }
            cpu->setIPL(0);
            break;
        default: enter((int)r.below(Program::BLOCKS)); break;
        }
    }
    // States with a wrong value, for which a load function says no and changes nothing (what follows shows that)
    void refused() {
        save(now);
        switch (r.below(8)) {
        case 0: now.c.version ^= 1; break;
        case 1: now.c.flagX = 2; break;
        case 2: now.c.ipl = 9; break;
        case 3: now.m.version ^= 1; break;
        case 4: now.m.data.counter = 4; break;
        case 5: // the entry of a page in the set of another one, if there is one
            for (int i = 0; i < 64; i++)
                if (now.m.inst.tag[i] & 1) {
                    now.m.inst.tag[i] ^= 0x4000;
                    break;
                }
            break;
        case 6: now.k.version ^= 1; break;
        default: now.k.data.tag[r.below(512)] ^= 2; break; // a part of a dirty line
        }
        load(now);
    }

    // The handlers, vectors and tables as they were, for a CPU that has lost its way
    void repair() {
        deviceWrites(0, CODE);
        deviceWrites(TABLES, 0x2000);
        memcpy(mem, original, POINTERS + 0x800);
        memcpy(mem + TABLES, original + TABLES, 0x2000);
        if (!r.one(3)) return;
        if (r.one(2)) deviceWrites(CODE, CODE_SIZE);
        memcpy(mem + CODE, original + CODE, CODE_SIZE);
        memcpy(mem + CODE + SHADOW, original + CODE + SHADOW, CODE_SIZE);
    }

    void run(uint64_t seed, int percent, int first, int last, bool each) {
        TestBus bus;
        Cpu a(&bus), b(&bus);
        cpus[0] = &a, cpus[1] = &b;
        active = 0, cpu = &a;
        haveOlder = false;
        hash = 0x1234567;
        br = Rng(seed ^ 0x5555555555ull);
        style(seed);
        memset(mem, 0, sizeof mem); // nothing of the seed before
        Program code(mem, r, st);
        program = &code;
        code.writeAll();
        tables();
        memcpy(original, mem, MEM);
        const uint8_t revision = (uint8_t)r.below(3);
        for (int i = 0; i < 2; i++) {
            // new ones: reset() leaves some of what a unit holds
            units[i].~M68060Unit(), fpus[i].~M68060Fpu();
            new (&units[i]) m68k::M68060Unit(), new (&fpus[i]) m68k::M68060Fpu();
            units[i].setRevision(revision);
            giveMemory(units[i], i, (uint32_t)seed, 0);
            if (!cpus[i]->set68060(&units[i], &fpus[i]) || !cpus[i]->setModel(model)) {
                fprintf(stderr, "no 68060 in this library\n");
                exit(2);
            }
        }
        if (!r.one(4)) {
            m68k::BusClass c[4];
            for (int i = 1; i < 4; i++) {
                uint8_t* const w[6] = {&c[i].waits.read8,  &c[i].waits.read16,  &c[i].waits.read32,
                                       &c[i].waits.write8, &c[i].waits.write16, &c[i].waits.write32};
                for (int k = 0; k < 6; k++) *w[k] = (uint8_t)r.below(i == 3 ? 12 : 3);
                c[i].cacheInhibit = (uint8_t)(r.one(4) ? 2 : r.below(2));
            }
            const bool one = r.one(2);
            for (int i = 0; i < 2; i++) {
                need(cpus[i]->setExtension(extensions[i], sizeof extensions[i]), "setExtension");
                for (int k = 1; k < 4; k++) need(cpus[i]->setBusClass(k, c[k]), "setBusClass");
            }
            for (uint32_t page = 0; page < 48; page++) {
                const uint32_t n = one ? 1 : r.below(4);
                for (int i = 0; i < 2; i++)
                    need(cpus[i]->setPageClass(page < 32 ? page : page + 224, 1, (int)n), "setPageClass");
            }
        }
        const uint32_t fast = r.below(3); // none, all, some
        if (fast)
            for (uint32_t page = 0; page < 48; page++)
                setFast(page < 32 ? page : page + 224, fast == 1 ? 15 : anyFast(r));
        cpu->reset();
        registers();
        setMmu(), setPcr(st.pcr[0]), setCacr(st.cacr[0]);
        if (r.one(12)) need(cpu->setCacheDisabled(true), "setCacheDisabled");

        const int episodes = 6, each_ = 32, slices = episodes * each_ * percent / 100;
        for (int n = 0; n < slices; n++) {
            tracing = n >= first && n <= last;
            if (tracing) printf("slice %d\n", n);
            if (tracing && n == first) memcpy(shown, mem, MEM);
            if (n % each_ == 0) {
                if (n && r.one(2)) repair();
                enter((int)r.below(Program::BLOCKS));
            } else {
                if (r.one(5)) outside();
                if (cpu->stopped() || r.one(12)) cpu->setIPL(r.one(2) ? 0 : (int)r.below(8));
            }
            if (cpu->halted()) {
                if (tracing) printf(" halted\n");
                repair();
                cpu->reset();
                registers();
                setMmu(), setPcr(st.pcr[0]), setCacr(st.cacr[0]);
            }
            const uint32_t pc = cpu->pc();
            bad = pc < 0x20000 || (pc & 0xffff0000u) == 0x90000 ? 0 : bad + 1;
            if (bad > 2) enter((int)r.below(Program::BLOCKS)), bad = 0;
            if (counting && n == 0) memset(stats().seen, 0, sizeof stats().seen);
            if (counting) countedSlice(r);
            else slice();
            if (!counting) states(n, n == slices - 1);
            if (tracing || each) printf("%s%llu %d %016llx\n", tracing ? "hash " : "", (unsigned long long)seed, n,
                                        (unsigned long long)hash);
        }
        tracing = false;
        if (!counting)
            printf("%llu %016llx %d %llu\n", (unsigned long long)seed, (unsigned long long)hash, slices,
                   (unsigned long long)clocks);
        program = nullptr;
    }
    uint64_t clocks = 0;
};

// A decimal number up to most. False: something else
static bool number(const char* text, uint64_t most, uint64_t& value) {
    value = 0;
    const char* c = text;
    for (; *c >= '0' && *c <= '9' && value <= most; c++) value = value * 10 + (uint64_t)(*c - '0');
    return c != text && !*c && value <= most;
}

int main(int argc, char** argv) {
    uint64_t first = 1, last = 0, percent = 100, seed = 0, count = 1;
    int i = 1;
    bool each = false, ok = true;
    const char* expected = nullptr;
    for (; i < argc && argv[i][0] == '-'; i++) {
        if (!strcmp(argv[i], "-c")) each = true;
        else if (!strcmp(argv[i], "-s")) counting = true;
        else if (!strcmp(argv[i], "-p")) withPc = true;
        else if (!strcmp(argv[i], "-g")) withRegisters = true;
        else if (!strcmp(argv[i], "-x") && i + 1 < argc) expected = argv[++i];
        else if (!strcmp(argv[i], "-e") && i + 1 < argc) ok = number(argv[++i], 10000, percent) && ok;
        else if (!strcmp(argv[i], "-t") && i + 2 < argc) ok = number(argv[i + 1], 1000000, first) && number(argv[i + 2], 1000000, last) && ok, i += 2;
        else break;
    }
    ok = ok && percent >= 1 && (argc - i == 1 || argc - i == 2) && number(argv[i], 1000000000000000ull, seed);
    if (ok && argc - i == 2) ok = number(argv[i + 1], 1000000000000ull, count) && count >= 1;
    if (!ok) {
        fprintf(stderr, "equiv060 [-c] [-s] [-p] [-g] [-e PERCENT] [-x HASH] [-t FIRST LAST] SEED [COUNT]\n");
        return 2;
    }
    uint64_t all = 0;
    for (uint64_t s = seed; s < seed + count; s++) {
        Seed one(s);
        one.run(s, (int)percent, (int)first, (int)last, each);
        all = (all ^ hash) * 0x9e3779b97f4a7c15ull;
        all ^= all >> 32;
    }
    if (counting) printStats();
    int status = 0;
    if (expected) {
        char text[17];
        snprintf(text, sizeof text, "%016llx", (unsigned long long)all);
        const bool same = !strcmp(text, expected);
        printf("all: %s, %s\n", text,
               same ? "PASS" : "FAIL: the 68060 does not do what it did (tests/equiv060/run.sh shows where)");
        status = same ? 0 : 1;
    }
    if (fflush(stdout) || ferror(stdout)) {
        fprintf(stderr, "equiv060: the output cannot be written\n");
        return 2;
    }
    return status;
}
