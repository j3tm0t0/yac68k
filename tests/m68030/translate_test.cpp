// MC68030: Cpu::translate(), which says where an access would go and changes nothing.
//
// Random translation trees and TT1 (mmu_tables.h), as in tests/m68030/model_comparison_test.cpp. Before each access,
// translate() is asked for it; then the core makes it (MOVES with any function code but 7), and the reference model of
// tests/m68030/mmu_model.h too. The answer has to be what happens to the access, with the physical address, and the
// model's CIOUT and reason of the fault (from its PTEST). translate() makes no call of the Bus but peek32(), and
// leaves the saved states as they are. It is also called inside each callback of the access, which has to go on as
// the model says.
//
// Then directed cases: every field, fast pages, a Bus without peek32(), a stopped and a halted CPU, the other models.
#include <stdio.h>

#include <vector>

#include "mmu_tables.h"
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
const uint32_t TT_LOW = 0x00008143; // A31-A24 = 0, function codes 4 to 7, RWM: code, vectors, stack

class TestBus : public m68k::Bus {
public:
    mmu_model::TableMemory mem;
    m68k::Cpu* cpu = nullptr;
    int calls = 0;            // but of peek32()
    int peeks = 0, failPeek = -1;
    bool peekFailed = false, wrongPeek = false;
    bool probe = false;       // call translate() in every callback
    uint32_t probeAddress = 0;
    uint32_t lastAddress = 0; // of the last call, and its function code
    int lastFc = 0;

    void called(uint32_t a, int fc) {
        calls++;
        lastAddress = a;
        lastFc = fc;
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

// What translate() must not change
std::vector<uint64_t> state(const m68k::Cpu& cpu) {
    m68k::CpuState c;
    m68k::MmuState m;
    cpu.saveState(c);
    CHECK(cpu.saveMmuState(m), "saveMmuState()");
    std::vector<uint64_t> f = {c.cycles, c.pc, c.ird, c.irc, c.a[7], c.faultPc, m.atcUsed, m.atcNext, m.registers.mmusr};
    for (uint32_t v : m.atcTag) f.push_back(v);
    for (uint32_t v : m.atcData) f.push_back(v);
    return f;
}

const uint32_t ATC_M = 1, ATC_WP = 2, ATC_B = 8; // of MmuState::atcData

// Whether an access has to search the tables: no entry of the ATC is for it, or a write finds M, WP and B clear
bool needsSearch(const m68k::MmuState& s, uint32_t la, int fc, bool write) {
    const uint32_t page = ~((1u << (s.registers.tc >> 20 & 15)) - 1);
    for (int i = 0; i < 22; i++) {
        if (!(s.atcTag[i] & 1) || (int)(s.atcTag[i] >> 1 & 7) != fc || ((s.atcTag[i] ^ la) & page)) continue;
        return write && (s.atcData[i] & (ATC_M | ATC_WP | ATC_B)) == 0;
    }
    return true;
}

uint64_t randomRoot(mmu_model::Random& r) {
    const int dt = r.chance(10) ? 1 : 2 + r.below(2);
    uint64_t limit = 0x7fff;
    if (r.chance(30)) limit = r.chance(50) ? (uint64_t)r.below(0x8000) : (0x8000 | (uint64_t)r.below(0x8000));
    return limit << 48 | (uint64_t)dt << 32 | (r.next() & 0xfffffff0);
}

struct Counts {
    long steps = 0, fault[7] = {}, source[4] = {}, noncachable = 0;
};

void runOne(uint64_t seed, Counts& n) {
    mmu_model::Random r(seed);
    TestBus bus;
    bus.mem.seed = seed;
    m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    bus.put(0, 4, STACK);
    bus.put(4, 4, CODE);
    bus.put(8, 4, HANDLER);
    bus.put(HANDLER, 2, 0x4e71);
    cpu.reset();

    m68k::MmuRegisters m;
    m.tc = r.chance(95) ? mmu_model::randomTc(r) : 0;
    m.crp = randomRoot(r);
    m.srp = randomRoot(r);
    m.tt0 = TT_LOW;
    m.tt1 = r.chance(50) ? (r.next() & 0xffff8777) | 0x00f00000 : 0;
    CHECK(cpu.setMmuRegisters(m), "setMmuRegisters()");
    mmu_model::TableMemory modelMemory;
    mmu_model::Mmu model(modelMemory);
    model.options.usedInViolatingDescriptor = false; // the choices of the library (README)
    model.options.initialShiftInOffset = true;
    model.setTc(m.tc);
    model.setCrp(m.crp);
    model.setSrp(m.srp);
    model.setTt(0, m.tt0);
    model.setTt(1, m.tt1);

    uint32_t pages[4];
    for (uint32_t& p : pages) p = (r.next() & 0xffffff00) | 0x01000000;
    for (int step = 0; step < 12; step++) {
        const uint32_t la = pages[r.below(4)] | (r.next() & 0xfc);
        const int fc = r.below(7);
        const bool write = r.chance(40);
        bus.put(CODE, 2, 0x0e90); // MOVES.L (A0),D1 or D1,(A0)
        bus.put(CODE + 2, 2, write ? 0x1800 : 0x1000);
        bus.put(CODE + 4, 2, 0x4e71);
        modelMemory.words = bus.mem.words;
        modelMemory.seed = seed;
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
        regs.prefetch[0] = (uint16_t)bus.get(CODE, 2);
        regs.prefetch[1] = (uint16_t)bus.get(CODE + 2, 2);
        cpu.setRegisters(regs);

        // Without and with a descriptor that cannot be read
        const std::vector<uint64_t> before = state(cpu);
        const size_t words = bus.mem.words.size();
        m68k::MmuState mmu;
        CHECK(cpu.saveMmuState(mmu), "saveMmuState()");
        Translation t, u;
        bus.calls = 0;
        bus.peeks = 0;
        const bool works = cpu.translate(la, fc, write, t);
        bus.peeks = 0;
        bus.failPeek = r.below(12);
        bus.peekFailed = false;
        const bool alsoWorks = cpu.translate(la, fc, write, u);
        bus.failPeek = -1;
        CHECK(bus.calls == 0 && bus.mem.words.size() == words, "seed %d: a call of the Bus", (int)seed);
        CHECK(state(cpu) == before, "seed %d step %d: the state changed", (int)seed, step);
        CHECK(works == (t.fault == TranslationFault::None), "seed %d step %d: result", (int)seed, step);
        if (bus.peekFailed) {
            CHECK(!alsoWorks && u.fault == TranslationFault::Unreadable && u.physical == 0 && !u.writeProtected &&
                      !u.supervisorOnly && u.source == TranslationSource::Tables,
                  "seed %d step %d: unreadable: fault %d", (int)seed, step, (int)u.fault);
            n.fault[6]++;
        } else {
            CHECK(alsoWorks == works && u.physical == t.physical && u.fault == t.fault, "seed %d step %d", (int)seed, step);
        }

        // What the model says about the tables, then the access on both
        const mmu_model::TestResult tables = model.ptest(la, fc, write, 7);
        const mmu_model::Result want = model.access(la, fc, write ? mmu_model::kWrite : mmu_model::kRead);
        bus.probe = true;
        bus.probeAddress = la;
        cpu.step();
        bus.probe = false;
        const bool faulted = cpu.pc() == HANDLER;
        CHECK(faulted == want.fault, "seed %d step %d: the access", (int)seed, step);
        CHECK(works == !faulted, "seed %d step %d: translate() %d, but the access %s", (int)seed, step, (int)t.fault,
              faulted ? "failed" : "worked");
        if (works)
            CHECK(t.physical == bus.lastAddress && t.physical == want.physical && bus.lastFc == fc,
                  "seed %d step %d: %08x, not %08x", (int)seed, step, t.physical, bus.lastAddress);

        TranslationSource source = TranslationSource::Atc;
        TranslationFault fault = TranslationFault::None;
        if (want.transparent) source = TranslationSource::Transparent;
        else if (!m.tc) source = TranslationSource::None;
        else if (needsSearch(mmu, la, fc, write)) source = TranslationSource::Tables;
        CHECK(want.walk.empty() || source == TranslationSource::Tables, "seed %d step %d: a search", (int)seed, step);
        CHECK(t.source == source, "seed %d step %d: source %d, not %d", (int)seed, step, (int)t.source, (int)source);
        if (want.fault) {
            if (source == TranslationSource::Atc)
                fault = t.writeProtected ? TranslationFault::WriteProtected : TranslationFault::FailedBefore;
            else if (tables.status & mmu_model::kStatusL) fault = TranslationFault::Limit;
            else if (tables.status & mmu_model::kStatusI) fault = TranslationFault::Invalid;
            else if (tables.status & mmu_model::kStatusS) fault = TranslationFault::Supervisor;
            else fault = TranslationFault::WriteProtected;
        } else {
            CHECK((t.cacheMode == CacheMode::Noncachable) == want.cacheInhibit, "seed %d step %d: CI", (int)seed, step);
            CHECK(t.cacheMode == CacheMode::Noncachable || t.cacheMode == CacheMode::WriteThrough, "cache mode");
        }
        CHECK(t.fault == fault, "seed %d step %d: fault %d, not %d", (int)seed, step, (int)t.fault, (int)fault);
        if (source == TranslationSource::Tables && !(tables.status & mmu_model::kStatusI)) {
            CHECK(t.writeProtected == ((tables.status & mmu_model::kStatusW) != 0), "seed %d step %d: W", (int)seed, step);
            if (!(fc & 4))
                CHECK(t.supervisorOnly == ((tables.status & mmu_model::kStatusS) != 0), "seed %d step %d: S",
                      (int)seed, step);
        }
        if (failures) return;
        n.steps++;
        n.fault[(int)t.fault]++;
        n.source[(int)t.source]++;
        n.noncachable += t.cacheMode == CacheMode::Noncachable;
    }
    CHECK(!bus.wrongPeek, "seed %d: peek32() with another function code or an odd address", (int)seed);
}

// ---------------------------------------------------------------- directed cases

// 64 KB of memory at 0 and at HIGH, by the Bus or by fast pages
const uint32_t HIGH = 0x7f000000;
class SmallBus : public m68k::Bus {
public:
    alignas(4) uint8_t bytes[0x10000] = {};
    int calls = 0;
    uint32_t get(uint32_t a, int n) {
        calls++;
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | bytes[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = n - 1; i >= 0; i--, v >>= 8) bytes[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int) override { return (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)get(a, 2); }
    void write8(uint32_t a, uint8_t v, int) override { calls++, put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { calls++, put(a, 2, v); }
};
class PeekBus : public SmallBus {
public:
    bool peek32(uint32_t a, int, uint32_t& v) override {
        v = get(a, 4);
        calls--;
        return true;
    }
};

void expect(const m68k::Cpu& cpu, const char* what, uint32_t la, int fc, bool write, uint32_t physical,
            TranslationFault fault, TranslationSource source, CacheMode mode, bool writeProtected, bool supervisorOnly) {
    Translation t;
    CHECK(cpu.translate(la, fc, write, t) == (fault == TranslationFault::None), "%s: result", what);
    CHECK(t.physical == physical && t.fault == fault && t.source == source && t.cacheMode == mode &&
              t.writeProtected == writeProtected && t.supervisorOnly == supervisorOnly,
          "%s: %08x fault %d source %d mode %d wp %d s %d", what, t.physical, (int)t.fault, (int)t.source,
          (int)t.cacheMode, t.writeProtected, t.supervisorOnly);
}

const TranslationFault OK = TranslationFault::None;
const TranslationSource ATC = TranslationSource::Atc, TABLES = TranslationSource::Tables;
const CacheMode CACHED = CacheMode::WriteThrough, UNCACHED = CacheMode::Noncachable;

// A table of long descriptors at `at` for pages of 32 KB, IS = 8, one level of 9 bits
void writeTables(SmallBus& bus, uint32_t at) {
    const uint32_t entries[5][2] = {{0x0001, 0x00a00000},  // page 0
                                    {0x0005, 0x00a08000},  // page 1: WP
                                    {0x0101, 0x00a10000},  // page 2: S
                                    {0x0145, 0x00a18000},  // page 3: S, CI, WP
                                    {0x0000, 0x00a20000}}; // page 4: invalid
    for (uint32_t i = 0; i < 5; i++) {
        bus.put(at + 8 * i, 4, entries[i][0]);
        bus.put(at + 8 * i + 4, 4, entries[i][1]);
    }
}

m68k::MmuRegisters smallRegisters(uint32_t at) {
    m68k::MmuRegisters m;
    m.tc = 0x80f89000;
    m.crp = 0x0004000300000000ull | at; // long descriptors, indexes 0 to 4
    m.srp = m.crp;
    return m;
}

void testFields() {
    PeekBus bus;
    m68k::Cpu cpu(&bus);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    writeTables(bus, 0x4000);
    m68k::MmuRegisters m = smallRegisters(0x4000);
    CHECK(cpu.setMmuRegisters(m), "setMmuRegisters()");
    expect(cpu, "page 0", 0x00001234, 1, true, 0x00a01234, OK, TABLES, CACHED, false, false);
    expect(cpu, "WP, read", 0x00009234, 1, false, 0x00a09234, OK, TABLES, CACHED, true, false);
    expect(cpu, "WP, write", 0x00009234, 5, true, 0x00a09234, TranslationFault::WriteProtected, TABLES, CACHED, true,
           false);
    expect(cpu, "S, supervisor", 0x00011234, 5, true, 0x00a11234, OK, TABLES, CACHED, false, true);
    expect(cpu, "S, user", 0x00011234, 2, false, 0x00a11234, TranslationFault::Supervisor, TABLES, CACHED, false, true);
    expect(cpu, "all, read", 0x0001a345, 6, false, 0x00a1a345, OK, TABLES, UNCACHED, true, true);
    expect(cpu, "all, user write", 0x0001a345, 1, true, 0x00a1a345, TranslationFault::Supervisor, TABLES, UNCACHED,
           true, true);
    expect(cpu, "invalid", 0x00020000, 1, false, 0, TranslationFault::Invalid, TABLES, CACHED, false, false);
    expect(cpu, "limit", 0x00028000, 1, false, 0, TranslationFault::Limit, TABLES, CACHED, false, false);
    expect(cpu, "CPU space", 0x00028000, 7, false, 0x00028000, OK, TranslationSource::None, UNCACHED, false, false);
    expect(cpu, "bit 3 of the function code", 0x00001234, 9, true, 0x00a01234, OK, TABLES, CACHED, false, false);

    expect(cpu, "function code -1 is 7", 0x00028000, -1, false, 0x00028000, OK, TranslationSource::None, UNCACHED, false,
           false);

    // The same from the ATC: PLOADR loads it, then the tables change
    const uint16_t fc[2] = {0x2211, 0x2215}; // PLOADR #1,(A0) and #5,(A0)
    m.tt0 = 0x00ff8143;                      // the program is not translated
    CHECK(cpu.setMmuRegisters(m), "setMmuRegisters()");
    m68k::Registers r{};
    r.sr = 0x2700;
    r.ssp = 0x8000;
    for (uint32_t page = 0; page < 5; page++) {
        for (int k = 0; k < 2; k++) {
            r.a[0] = page << 15;
            r.pc = 0x1000;
            r.prefetch[0] = 0xf010;
            r.prefetch[1] = fc[k];
            cpu.setRegisters(r);
            cpu.step();
        }
    }
    m68k::MmuState s; // the registers from here on, without a flush
    CHECK(cpu.saveMmuState(s), "saveMmuState()");
    s.registers.tt0 = 0;
    CHECK(cpu.loadMmuState(s), "loadMmuState()");
    for (uint32_t i = 0; i < 5; i++) bus.put(0x4000 + 8 * i + 4, 4, 0x00b00000);
    expect(cpu, "ATC, page 0", 0x00001234, 1, false, 0x00a01234, OK, ATC, CACHED, false, false);
    expect(cpu, "ATC, M = 0", 0x00001234, 1, true, 0x00b01234, OK, TABLES, CACHED, false, false);
    expect(cpu, "ATC, WP, read", 0x00009234, 1, false, 0x00a09234, OK, ATC, CACHED, true, false);
    expect(cpu, "ATC, WP, write", 0x00009234, 1, true, 0x00a09234, TranslationFault::WriteProtected, ATC, CACHED, true,
           false);
    expect(cpu, "ATC, S, user", 0x00011234, 1, false, 0, TranslationFault::FailedBefore, ATC, CACHED, false, false);
    expect(cpu, "ATC, S, supervisor", 0x0001a345, 5, false, 0x00a1a345, OK, ATC, UNCACHED, true, false);
    expect(cpu, "ATC, invalid", 0x00020000, 5, true, 0, TranslationFault::FailedBefore, ATC, CACHED, false, false);

    // TTx, one of two with CI. A TTx comes before the ATC
    s.registers.tt0 = 0x00008350; // FC 5, reads or writes
    s.registers.tt1 = 0x00008650; // FC 5, reads, CI
    CHECK(cpu.loadMmuState(s), "loadMmuState()");
    const TranslationSource TT = TranslationSource::Transparent;
    expect(cpu, "TT0 and TT1", 0x00020000, 5, false, 0x00020000, OK, TT, UNCACHED, false, false);
    expect(cpu, "TT0", 0x00020000, 5, true, 0x00020000, OK, TT, CACHED, false, false);
    s.registers.tt0 = 0;
    CHECK(cpu.loadMmuState(s), "loadMmuState()");
    expect(cpu, "TT1", 0x00020000, 5, false, 0x00020000, OK, TT, UNCACHED, false, false);
    expect(cpu, "TT1, a write", 0x00020000, 5, true, 0, TranslationFault::FailedBefore, ATC, CACHED, false, false);
}

void testMemory() {
    // Fast pages, those of supervisor reads; without them, a Bus that does not have peek32()
    SmallBus bus;
    m68k::Cpu cpu(&bus);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    writeTables(bus, 0x4000);
    CHECK(cpu.setMmuRegisters(smallRegisters(0x4000)), "setMmuRegisters()");
    const TranslationFault UNREADABLE = TranslationFault::Unreadable;
    expect(cpu, "no peek32()", 0x1234, 1, false, 0, UNREADABLE, TABLES, CACHED, false, false);
    cpu.setFastPage(false, 0, bus.bytes, bus.bytes);
    cpu.setFastPage(true, 0, nullptr, bus.bytes);
    expect(cpu, "user, and supervisor writes", 0x1234, 1, false, 0, UNREADABLE, TABLES, CACHED, false, false);
    cpu.setFastPage(true, 0, bus.bytes, nullptr);
    expect(cpu, "fast page", 0x1234, 1, false, 0x00a01234, OK, TABLES, CACHED, false, false);
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(1)];
    CHECK(cpu.setExtension(ext, sizeof ext), "setExtension()");
    CHECK(cpu.setMmuRegisters(smallRegisters(HIGH + 0x4000)), "setMmuRegisters()");
    expect(cpu, "above 16 MB, none", 0x1234, 1, false, 0, UNREADABLE, TABLES, CACHED, false, false);
    CHECK(cpu.setFastPage32(true, HIGH >> 16, bus.bytes, nullptr), "setFastPage32()");
    expect(cpu, "above 16 MB", 0x1234, 1, false, 0x00a01234, OK, TABLES, CACHED, false, false);
    CHECK(bus.calls == 0, "%d calls of the Bus", bus.calls);
}

void testStopped() {
    PeekBus bus;
    m68k::Cpu cpu(&bus);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel()");
    writeTables(bus, 0x4000);
    m68k::MmuRegisters m = smallRegisters(0x4000);
    m.tt0 = 0x00008143;
    CHECK(cpu.setMmuRegisters(m), "setMmuRegisters()");
    m68k::Registers r{};
    r.sr = 0x2700;
    r.ssp = 0x8000;
    r.pc = 0x1000;
    r.prefetch[0] = 0x4e72; // STOP #$2700
    r.prefetch[1] = 0x2700;
    cpu.setRegisters(r);
    cpu.step();
    CHECK(cpu.stopped(), "not stopped");
    expect(cpu, "stopped", 0x1234, 1, true, 0x00a01234, OK, TABLES, CACHED, false, false);
    m68k::CpuState s;
    cpu.saveState(s);
    s.stopped = false;
    s.halted = true;
    CHECK(cpu.loadState(s) && cpu.halted(), "not halted");
    expect(cpu, "halted", 0x1234, 1, true, 0x00a01234, OK, TABLES, CACHED, false, false);
}

void testOtherModels() {
    PeekBus bus;
    m68k::Cpu cpu(&bus);
    const TranslationSource NONE = TranslationSource::None;
    expect(cpu, "68000", 0x12345678, 1, true, 0x00345678, OK, NONE, CACHED, false, false);
    expect(cpu, "68000, CPU space", 0xfffffff2, 7, false, 0x00fffff2, OK, NONE, UNCACHED, false, false);
    if (cpu.setModel(m68k::Model::M68EC020))
        expect(cpu, "68EC020", 0x12345678, 1, true, 0x00345678, OK, NONE, CACHED, false, false);
    if (cpu.setModel(m68k::Model::M68020))
        expect(cpu, "68020", 0x12345678, 1, true, 0x12345678, OK, NONE, CACHED, false, false);
    if (cpu.setModel(m68k::Model::M68030))
        expect(cpu, "68030, MMU off", 0x12345678, 1, true, 0x12345678, OK, NONE, CACHED, false, false);
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030)) {
        printf("SKIP: no MC68030 in this build\n");
        return 0;
    }
    testFields();
    testMemory();
    testStopped();
    testOtherModels();
    Counts n;
    for (uint64_t seed = 1; seed <= 20000 && !failures; seed++) runOne(seed, n);
    printf("%ld accesses. Faults:", n.steps);
    for (long f : n.fault) printf(" %ld", f);
    printf(". Sources:");
    for (long s : n.source) printf(" %ld", s);
    printf(". Noncachable: %ld\n", n.noncachable);
    if (!failures) {
        for (long f : n.fault) CHECK(f > 100, "a fault that is too rare");
        for (long s : n.source) CHECK(s > 1000, "a source that is too rare");
        CHECK(n.noncachable > 1000, "too few noncachable");
    }
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
