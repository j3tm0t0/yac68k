// MC68060: Cpu::translate(), which says where an access would go and changes nothing.
//
// Random translation trees (tests/m68040/mmu_tables.h), transparent translation registers and every bit of TC. Before
// each access translate() is asked for it, for a read and a write and each function code; then the core makes one of them
// (MOVES), or searches for it (PLPA), and the reference model (tests/m68040/mmu_model.h with k68060) too. The answer has
// to be what happens to the access, with the address, the cache mode and the reason of the fault. translate() makes no
// call of the Bus but peek32(), and leaves the saved state as it is. Then what it says about a page that a protection
// fault hides from the search of the processor, a descriptor that cannot be read, and instruction fetches.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../m68040/mmu_tables.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

using m68k::Translation;
using m68k::TranslationFault;
using m68k::TranslationSource;

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond) && ++failures <= 20) {                                                                            \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                               \
            printf(__VA_ARGS__);                                                                                      \
            printf("\n");                                                                                             \
        }                                                                                                             \
    } while (0)

const uint32_t CODE = 0x1000, HANDLER = 0x3000, STACK = 0x8000;
const uint32_t TT_LOW = 0x0000a040; // A31-A24 = 0, supervisor, noncachable: code, vectors, stack

class TestBus : public m68k::Bus {
public:
    mmu040::TableMemory mem;
    int calls = 0, peeks = 0, failPeek = -1;
    uint32_t lastData = 0; // address of the last data access
    uint32_t get(uint32_t a, int n) const {
        const int shift = 8 * (4 - n - (int)(a & 3));
        return n == 4 ? mem.peek(a) : (mem.peek(a & ~3u) >> shift) & ((1u << (8 * n)) - 1);
    }
    void put(uint32_t a, int n, uint32_t v) {
        const int shift = 8 * (4 - n - (int)(a & 3));
        const uint32_t mask = (n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1) << shift;
        mem.words[a & ~3u] = (mem.peek(a & ~3u) & ~mask) | (v << shift & mask);
    }
    void called(uint32_t a, int fc) {
        calls++;
        if ((fc & 3) != 2) lastData = a;
    }
    uint8_t read8(uint32_t a, int fc) override { return called(a, fc), (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int fc) override { return called(a, fc), (uint16_t)get(a, 2); }
    uint32_t read32(uint32_t a, int fc) override { return called(a, fc), get(a, 4); }
    void write8(uint32_t a, uint8_t v, int fc) override { called(a, fc), put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int fc) override { called(a, fc), put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int fc) override { called(a, fc), put(a, 4, v); }
    void busLock(bool) override { calls++; }
    bool peek32(uint32_t a, int fc, uint32_t& v) override {
        CHECK(fc == 5 && !(a & 3), "peek32(%08x, %d)", a, fc);
        if (peeks++ == failPeek) return false;
        v = get(a, 4);
        return true;
    }
};

struct Machine {
    TestBus bus;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Cpu cpu;
    explicit Machine(uint64_t seed, m68k::Model model = m68k::Model::M68060) : cpu(&bus) {
        bus.mem.seed = seed;
        CHECK(cpu.set68060(&unit, model == m68k::Model::M68060 ? &fpu : nullptr) && cpu.setModel(model), "model %d", (int)model);
        bus.put(0, 4, STACK);
        bus.put(4, 4, CODE);
        bus.put(8, 4, HANDLER);
        bus.put(HANDLER, 2, 0x4e71);
        cpu.reset();
    }
    // One instruction with la in A0 and fc in SFC and DFC. False: an access error
    bool step(uint32_t w0, uint32_t w1, uint32_t la, int fc) {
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
        regs.d[1] = 0;
        regs.prefetch[0] = (uint16_t)w0;
        regs.prefetch[1] = (uint16_t)w1;
        cpu.setRegisters(regs);
        cpu.step();
        return cpu.pc() != HANDLER;
    }
    uint32_t a0() const {
        m68k::Registers regs;
        cpu.getRegisters(regs);
        return regs.a[0];
    }
};

struct Counts {
    long steps = 0, fault[7] = {}, source[4] = {}, mode[4] = {}, hidden = 0;
};

// Field by field: a copy of the struct may have anything in its padding
bool sameLines(const m68k::Cache060State::Lines& a, const m68k::Cache060State::Lines& b) {
    return !memcmp(a.tag, b.tag, sizeof a.tag) && !memcmp(a.data, b.data, sizeof a.data) && a.counter == b.counter;
}

// The answer, and that nothing else happened
Translation ask(Machine& m, uint32_t la, int fc, bool write) {
    static m68k::Mmu060State before, after;
    memset(static_cast<void*>(&before), 0, sizeof before);
    memset(static_cast<void*>(&after), 0, sizeof after);
    const uint64_t cycles = m.cpu.cycles();
    CHECK(m.cpu.saveMmu060State(before), "saveMmu060State()");
    const size_t words = m.bus.mem.words.size();
    m.bus.calls = 0;
    Translation t;
    const bool works = m.cpu.translate(la, fc, write, t);
    CHECK(works == (t.fault == TranslationFault::None), "the result");
    CHECK(m.bus.calls == 0 && m.bus.mem.words.size() == words && m.cpu.cycles() == cycles, "a call of the Bus");
    CHECK(m.cpu.saveMmu060State(after) && !memcmp(&before, &after, sizeof before), "the state changed");
    return t;
}

void runOne(uint64_t seed, Counts& n) {
    mmu040::Random r(seed);
    Machine m(seed);
    m68k::Mmu060Registers g;
    g.tc = r.next() & 0x3ffe;
    if (r.chance(85)) g.tc |= 0x8000;
    if (r.chance(50)) g.tc |= 0x4000;
    g.urp = r.next() & 0xfffffe00;
    g.srp = r.next() & 0xfffffe00;
    g.itt0 = g.dtt0 = TT_LOW;
    g.itt1 = r.chance(30) ? (r.next() & 0xffffe364) | 0x00f00000 : 0;
    g.dtt1 = r.chance(30) ? (r.next() & 0xffffe364) | 0x00f00000 : 0;
    CHECK(m.cpu.setMmu060Registers(g), "setMmu060Registers()");
    mmu040::TableMemory memory;
    memory.seed = seed;
    mmu040::Mmu model(memory, mmu040::k68060);
    model.setTc(g.tc);
    model.setUrp(g.urp);
    model.setSrp(g.srp);
    model.setTt(mmu040::Mmu::kInstruction, 0, g.itt0);
    model.setTt(mmu040::Mmu::kInstruction, 1, g.itt1);
    model.setTt(mmu040::Mmu::kData, 0, g.dtt0);
    model.setTt(mmu040::Mmu::kData, 1, g.dtt1);

    uint32_t pages[4];
    for (uint32_t& p : pages) p = (r.next() & 0xfffff000) | 0x01000000;
    for (int step = 0; step < 12 && !failures; step++) {
        const uint32_t la = pages[r.below(4)] | (r.next() & 0xffc);
        memory.words = m.bus.mem.words;
        // Every access against a copy of the model
        for (int fc = 0; fc < 7; fc++) {
            if (fc == 3) continue;
            for (int write = 0; write < 2; write++) {
                const Translation t = ask(m, la, fc, write != 0);
                mmu040::Mmu copy(model);
                const std::map<uint32_t, uint32_t> words = memory.words;
                const mmu040::Kind kind = write ? mmu040::kWrite : mmu040::kRead;
                const mmu040::Result want = (fc & 3) == 2 ? copy.access(la, fc, kind) : copy.moves(la, fc, kind);
                memory.words = words;
                const bool paged = !want.transparent && !want.alternate && (g.tc & 0x8000);
                const TranslationSource source = want.transparent           ? TranslationSource::Transparent
                                                 : !paged                   ? TranslationSource::None
                                                 : want.walk.empty()        ? TranslationSource::Atc
                                                                            : TranslationSource::Tables;
                const TranslationFault fault = want.fault == mmu040::kNone             ? TranslationFault::None
                                               : want.fault == mmu040::kNotResident    ? TranslationFault::Invalid
                                               : want.fault == mmu040::kSupervisorOnly ? TranslationFault::Supervisor
                                                                                       : TranslationFault::WriteProtected;
                CHECK(t.source == source && t.fault == fault,
                      "seed %d step %d fc %d write %d: source %d, fault %d, not %d, %d", (int)seed, step, fc, write, (int)t.source, (int)t.fault, (int)source, (int)fault);
                if (fault == TranslationFault::None) {
                    CHECK(t.physical == want.physical, "seed %d step %d fc %d: %08x, not %08x", (int)seed, step, fc,
                          t.physical, want.physical);
                    CHECK((int)t.cacheMode == (want.alternate ? 3 : want.cacheMode), "seed %d step %d fc %d: mode %d",
                          (int)seed, step, fc, (int)t.cacheMode);
                }
                if (fault == TranslationFault::WriteProtected)
                    CHECK(t.writeProtected, "seed %d step %d fc %d: W", (int)seed, step, fc);
                if (fault == TranslationFault::Supervisor)
                    CHECK(t.supervisorOnly, "seed %d step %d fc %d: S", (int)seed, step, fc);
                if (fault == TranslationFault::WriteProtected && paged) {
                    // The page is that of a read, if that works
                    const Translation read = ask(m, la, fc, false);
                    CHECK(t.physical == read.physical && (read.physical == 0 || t.cacheMode == read.cacheMode) &&
                              (read.fault != TranslationFault::None || read.writeProtected),
                          "seed %d step %d fc %d: %08x of a protected page, not %08x", (int)seed, step, fc, t.physical,
                          read.physical);
                    n.hidden += read.fault == TranslationFault::None;
                }
                if (failures) return;
                n.steps++;
                n.fault[(int)t.fault]++;
                n.source[(int)t.source]++;
                n.mode[(int)t.cacheMode]++;
            }
        }
        // One of them, or PLPA, by both
        const int fc = r.below(7);
        if (fc == 3 || model.replaced(la, (fc & 4) | 1)) continue;
        const bool write = r.chance(40), plpa = r.chance(30);
        const Translation t = ask(m, la, (fc & 3) == 2 ? fc - 1 : fc, write);
        const mmu040::Result want = model.moves(la, fc, write ? mmu040::kWrite : mmu040::kRead);
        const bool done = plpa ? m.step(write ? 0xf588 : 0xf5c8, 0x4e71, la, fc)
                               : m.step(0x0e90, write ? 0x1800 : 0x1000, la, fc);
        CHECK(done == (want.fault == mmu040::kNone) && done == (t.fault == TranslationFault::None),
              "seed %d step %d: the access", (int)seed, step);
        if (done)
            CHECK((plpa ? m.a0() : m.bus.lastData) == t.physical, "seed %d step %d: %08x, not %08x", (int)seed, step,
                  t.physical, plpa ? m.a0() : m.bus.lastData);
    }
}

const uint32_t ROOT = 0x20000, POINTERS = 0x20200, PAGES = 0x20400, LOGICAL = 0x40000000;

struct Case {
    uint32_t pointer, page; // the bits of the descriptors
    int fc;
    bool write;
    TranslationFault fault;
    uint32_t physical;
    bool writeProtected, supervisorOnly;
};

// Each field after the faults with which the search of the processor ends early
void testFields(m68k::Model model) {
    typedef TranslationFault F;
    const uint32_t P = 0x00a00234;
    const Case cases[] = {
        {0x2, 0x01, 1, false, F::None, P, false, false},
        {0x2, 0x01, 1, true, F::None, P, false, false},
        {0x2, 0x05, 1, false, F::None, P, true, false},
        {0x2, 0x05, 1, true, F::WriteProtected, P, true, false},
        {0x6, 0x01, 1, false, F::None, P, true, false}, // W in the table descriptor
        {0x6, 0x01, 1, true, F::WriteProtected, P, true, false},
        {0x6, 0x00, 1, true, F::WriteProtected, 0, true, false}, // the processor does not look at the page
        {0x6, 0x00, 1, false, F::Invalid, 0, false, false},
        {0x2, 0x81, 1, false, F::Supervisor, P, false, true},
        {0x2, 0x85, 1, true, F::Supervisor, P, true, true},
        {0x6, 0x81, 1, true, F::WriteProtected, P, true, true},
        {0x2, 0x85, 5, true, F::WriteProtected, P, true, true},
        {0x2, 0x81, 5, true, F::None, P, false, true},
        {0x2, 0x81, 2, false, F::Supervisor, P, false, true}, // an instruction fetch
        {0x0, 0x01, 1, false, F::Invalid, 0, false, false},
    };
    for (const Case& c : cases) {
        Machine m(0, model);
        m.bus.put(ROOT + 4 * (LOGICAL >> 25), 4, POINTERS | 2);
        m.bus.put(POINTERS, 4, PAGES | c.pointer);
        m.bus.put(PAGES, 4, 0x00a00040 | c.page);
        m68k::Mmu060Registers g;
        g.tc = 0x8000;
        g.urp = g.srp = ROOT;
        g.itt0 = g.dtt0 = TT_LOW;
        CHECK(m.cpu.setMmu060Registers(g), "setMmu060Registers()");
        const Translation t = ask(m, LOGICAL + 0x234, c.fc, c.write);
        const int line = (int)(&c - cases);
        CHECK(t.fault == c.fault && t.physical == c.physical && t.source == TranslationSource::Tables,
              "case %d: fault %d, %08x", line, (int)t.fault, t.physical);
        CHECK(t.writeProtected == c.writeProtected && t.supervisorOnly == c.supervisorOnly &&
                  (int)t.cacheMode == (c.physical ? 2 : 0),
              "case %d: W %d, S %d, mode %d", line, t.writeProtected, t.supervisorOnly, (int)t.cacheMode);

        // The same with the page descriptor in a dirty line of the data cache: a table search does not look there
        // (UM60 5-9), so memory has to count
        m68k::ControlRegisters control;
        m.cpu.getControlRegisters(control);
        control.cacr = 0x80000000;
        CHECK(m.cpu.setControlRegisters(control), "setControlRegisters()");
        static m68k::Cache060State cache;
        CHECK(m.cpu.saveCache060State(cache), "saveCache060State()");
        cache.data.tag[(PAGES >> 4 & 127) * 4] = (PAGES & 0xfffffc00) | 0x1f;
        for (uint32_t& v : cache.data.data[(PAGES >> 4 & 127) * 4]) v = 0x00b00001;
        CHECK(m.cpu.loadCache060State(cache), "loadCache060State()");
        static m68k::Cache060State before, after;
        CHECK(m.cpu.saveCache060State(before), "saveCache060State()");
        const Translation cached = ask(m, LOGICAL + 0x234, c.fc, c.write);
        CHECK(m.cpu.saveCache060State(after), "saveCache060State()");
        CHECK(sameLines(before.data, after.data) && sameLines(before.inst, after.inst), "translate() changed a cache");
        CHECK(cached.fault == t.fault && cached.physical == t.physical, "case %d with the data cache: fault %d, %08x",
              line, (int)cached.fault, cached.physical);

        // A descriptor that cannot be read. If only the second look at a protected page needs it, the fault stays
        for (int fail = 0; fail < 3; fail++) {
            m.bus.peeks = 0;
            m.bus.failPeek = fail;
            const Translation u = ask(m, LOGICAL + 0x234, c.fc, c.write);
            const int needed = !(c.pointer & 2) || (c.write && (c.pointer & 4)) ? 2 : 3;
            CHECK(u.fault == (fail < needed ? F::Unreadable : c.fault) && (fail >= needed || u.physical == 0),
                  "case %d, peek %d: fault %d, %08x", line, fail, (int)u.fault, u.physical);
        }
        m.bus.failPeek = -1;
    }
}

// The MC68EC060 (UM60 B-1): E and P of TC, URP and SRP do nothing, so no descriptor is read. The TTRs and the default
// attributes of TC count. Against the accesses of MOVES too
void testNoPages() {
    typedef TranslationFault F;
    const uint32_t la = LOGICAL + 0x234;
    Machine m(0, m68k::Model::M68EC060);
    m.bus.put(ROOT + 4 * (LOGICAL >> 25), 4, POINTERS | 2);
    m.bus.put(POINTERS, 4, PAGES | 2);
    m.bus.put(PAGES, 4, 0x00a00041);
    for (uint32_t enable : {0u, 0x4000u, 0x8000u, 0xc000u})
        for (uint32_t bits = 0; bits < 64; bits++) { // DCO 9-8, DWO 5, DCI 4-3; bit 5 of bits: a DTT0 with W for la
            const uint32_t dco = bits & 3, dci = bits >> 2 & 3, dwo = bits >> 4 & 1;
            const bool match = (bits & 32) != 0;
            m68k::Mmu060Registers g;
            g.tc = enable | dco << 8 | dwo << 5 | dci << 3;
            g.urp = g.srp = ROOT;
            g.itt0 = g.dtt1 = TT_LOW;
            if (match) g.dtt0 = (LOGICAL & 0xff000000) | 0xc044; // E, both modes, CM 2, W
            CHECK(m.cpu.setMmu060Registers(g), "setMmu060Registers()");
            m.bus.peeks = 0;
            for (int fc : {1, 2, 5, 6})
                for (int write = 0; write < 2; write++) {
                    const bool data = (fc & 3) == 1, w = data && (match || dwo);
                    const Translation t = ask(m, la, fc, write != 0);
                    CHECK(t.physical == la && t.fault == (w && write ? F::WriteProtected : F::None) &&
                              t.source == (data && match ? TranslationSource::Transparent : TranslationSource::None) &&
                              t.writeProtected == w && !t.supervisorOnly &&
                              (uint32_t)t.cacheMode == (!data ? dci : match ? 2 : dco),
                          "TC %04x, DTT0 %08x, fc %d, write %d: %08x, fault %d, source %d, mode %d", g.tc, g.dtt0, fc,
                          write, t.physical, (int)t.fault, (int)t.source, (int)t.cacheMode);
                }
            CHECK(m.bus.peeks == 0, "TC %04x: a descriptor was read", g.tc);
            // MOVES.B D0,(A0): an access error exactly if translate() gives a fault
            const bool fault = ask(m, la, 1, true).fault != F::None;
            CHECK(m.step(0x0e10, 0x0800, la, 1) == !fault, "TC %04x, DTT0 %08x: MOVES", g.tc, g.dtt0);
        }
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68060)) {
        printf("SKIP: no MC68060 in this build\n");
        return 0;
    }
    testFields(m68k::Model::M68060);
    testFields(m68k::Model::M68LC060);
    testNoPages();
    Counts n;
    for (uint64_t seed = 1; seed <= 4000 && !failures; seed++) runOne(seed, n);
    printf("%ld answers. Faults:", n.steps);
    for (long f : n.fault) printf(" %ld", f);
    printf(". Sources:");
    for (long s : n.source) printf(" %ld", s);
    printf(". Cache modes:");
    for (long s : n.mode) printf(" %ld", s);
    printf(". Write-protected pages found by a second search or in the ATC: %ld\n", n.hidden);
    if (!failures) {
        for (TranslationFault f : {TranslationFault::None, TranslationFault::Invalid, TranslationFault::WriteProtected,
                                   TranslationFault::Supervisor})
            CHECK(n.fault[(int)f] > 1000, "fault %d is too rare", (int)f);
        for (long s : n.source) CHECK(s > 1000, "a source that is too rare");
        for (long s : n.mode) CHECK(s > 1000, "a cache mode that is too rare");
        CHECK(n.hidden > 1000, "too few protected pages");
    }
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
