// MC68030 PMMU: three statements that only PTEST, PMOVE with FD = 1 and the cycles of CAS / CAS2 can show.
//
// - CAS and CAS2 under a TTx register with R/W = 0 (writes) and RWM = 0: neither cycle of a read-modify-write is
//   transparent then (UM30 9-58: "If the RWM bit equals zero, neither the read nor the write of any read-modify-write
//   cycle is transparently translated with the TTx register"; 9-16), so the write goes through the tables like the
//   read. A MOVE.L to the same address is
//   transparent (the TTx works).
// - A change of model flushes the ATC (README: "A change of model clears all of them and flushes the ATC, to the
//   68030 and from it"). An entry is loaded, the model changed to the 68000 and back, the registers restored by
//   PMOVE with FD = 1 (which does not flush, PRM 6-47): PTEST level 0 then finds no entry. Without the change of
//   model it does.
// - A root pointer with DT = 1 (UM30 9-53: the processor calculates an ATC entry, a page descriptor): a write sets
//   M in the entry (UM30 9-19: "a write operation to a page sets the M bit in both the ATC and the page descriptor";
//   with DT = 1 there is no descriptor in memory). A read alone leaves M clear.
// - PTEST level 0 with a TTx for writes, as TT0 and as TT1: T for PTESTW only (UM30 9-64).
// - An invalid entry is replaced first: the ATC filled, one entry flushed, another page loaded (UM30 9-18).
//
// The translation in all of them: CRP with DT = 1 and table address $00100000 (physical = logical + $00100000), TC
// E = 1, PS 4 KB, TIA = TIB = 10. TT0 maps FC 4 to 7 at $00xxxxxx as they are (code, vectors, stack); the data are at
// $01xxxxxx.
#include <stdio.h>
#include <string.h>

#include <map>
#include <vector>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

bool expect(const char* name, const char* what, bool ok) {
    if (!ok && ++failures <= 40) printf("  %s: %s\n", name, what);
    return ok;
}

const uint32_t CODE = 0x1000, HANDLERS = 0x3000, STACK = 0x8000, DATA = 0x6000;
const uint32_t TC = 0x80c0aa00;                                  // E, PS 12, IS 0, TIA 10, TIB 10
const uint64_t CRP = (uint64_t)0x7fff0001 << 32 | 0x00100000;   // no limit, DT 1, table address $00100000
const uint32_t OFFSET = 0x00100000;
const uint32_t TT0 = 0x00008143;                                 // $00xxxxxx, E, RWM, FC 4 to 7
const uint32_t TT1_WRITES = 0x01008050;                          // $01xxxxxx, E, R/W = 0, RWM = 0, FC 5
const uint32_t X = 0x01005000, Y = 0x01007008;                   // logical data addresses
const uint16_t STATUS_B = 0x8000, STATUS_I = 0x0400, STATUS_M = 0x0200, STATUS_T = 0x0040;

struct Call {
    uint32_t address;
    bool write;
    int fc, size;
};

class TestBus : public m68k::Bus {
public:
    std::map<uint32_t, uint8_t> mem;
    std::vector<Call> calls;

    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) {
            std::map<uint32_t, uint8_t>::const_iterator it = mem.find(a + (uint32_t)i);
            v = v << 8 | (it == mem.end() ? 0 : it->second);
        }
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) mem[a + (uint32_t)i] = (uint8_t)(v >> (8 * (n - 1 - i)));
    }
    void log(uint32_t a, bool write, int fc, int n) {
        if (fc != 6) calls.push_back(Call{a, write, fc, n});
    }
    uint8_t read8(uint32_t a, int fc) override {
        log(a, false, fc, 1);
        return (uint8_t)get(a, 1);
    }
    uint16_t read16(uint32_t a, int fc) override {
        log(a, false, fc, 2);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        log(a, false, fc, 4);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        log(a, true, fc, 1);
        put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        log(a, true, fc, 2);
        put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        log(a, true, fc, 4);
        put(a, 4, v);
    }
};

TestBus bus;
m68k::Cpu cpu(&bus);
uint32_t a0 = X; // A0 of the next instruction

uint32_t handler(int v) { return HANDLERS + 4 * (uint32_t)v; }

// The 68030 with VBR 0, SFC = DFC = 1, and the MMU registers (setMmuRegisters() flushes the ATC)
bool reset(const char* name, uint32_t tt1, uint32_t tt0 = TT0) {
    bus.mem.clear();
    for (int v = 2; v < 64; v++) {
        bus.put(4 * (uint32_t)v, 4, handler(v));
        bus.put(handler(v), 2, 0x4e71);
    }
    if (!expect(name, "setModel(M68030)", cpu.setModel(m68k::Model::M68030))) return false;
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.vbr = 0;
    c.sfc = c.dfc = 1;
    if (!expect(name, "setControlRegisters()", cpu.setControlRegisters(c))) return false;
    m68k::MmuRegisters m;
    cpu.getMmuRegisters(m);
    m.tc = TC;
    m.crp = m.srp = CRP;
    m.tt0 = tt0;
    m.tt1 = tt1;
    m.mmusr = 0;
    return expect(name, "setMmuRegisters()", cpu.setMmuRegisters(m));
}

// One instruction at CODE in supervisor mode with A0 = X, A1 = Y, A2 = DATA and the D registers given; false if it
// did not end at the next instruction
bool run(const char* name, const uint16_t* words, int n, const uint32_t* d = nullptr) {
    for (int i = 0; i < n; i++) bus.put(CODE + 2 * (uint32_t)i, 2, words[i]);
    bus.put(CODE + 2 * (uint32_t)n, 2, 0x4e71);
    m68k::Registers r;
    cpu.getRegisters(r);
    if (d) memcpy(r.d, d, sizeof r.d);
    r.a[0] = a0;
    r.a[1] = Y;
    r.a[2] = DATA;
    r.ssp = STACK;
    r.sr = 0x2700;
    r.pc = CODE;
    r.prefetch[0] = words[0];
    r.prefetch[1] = n > 1 ? words[1] : 0x4e71;
    cpu.setRegisters(r);
    bus.calls.clear();
    cpu.step();
    cpu.getRegisters(r);
    return expect(name, "the instruction did not complete", r.pc == CODE + 2 * (uint32_t)n);
}

// The data calls (FC 5, or FC 1 for MOVES; the code is FC 6 and not logged) at or above $01000000
std::vector<Call> dataCalls() {
    std::vector<Call> v;
    for (const Call& c : bus.calls)
        if (c.address >= 0x01000000) v.push_back(c);
    return v;
}

bool oneCall(const char* name, const char* what, const std::vector<Call>& v, size_t i, uint32_t address, bool write,
             int fc) {
    const bool ok = i < v.size() && v[i].address == address && v[i].write == write && v[i].size == 4 && v[i].fc == fc;
    if (!ok && ++failures <= 40) {
        printf("  %s: %s: want %c %08lx, got", name, what, write ? 'w' : 'r', (unsigned long)address);
        if (i < v.size())
            printf(" %c %08lx size %d fc %d\n", v[i].write ? 'w' : 'r', (unsigned long)v[i].address, v[i].size,
                   v[i].fc);
        else printf(" none\n");
    }
    return ok;
}

// PTESTR level 0 for FC 1 at X: the MMUSR
uint16_t ptest0(bool write = false) {
    const uint16_t w[2] = {0xf010, (uint16_t)(write ? 0x8011 : 0x8211)}; // PTESTR / PTESTW #1,(A0),#0
    run("PTEST", w, 2);
    m68k::MmuRegisters m;
    cpu.getMmuRegisters(m);
    return m.mmusr;
}

void testCas() {
    const char* name = "CAS / CAS2 under a TTx for writes (R/W = 0, RWM = 0)";
    if (!reset(name, TT1_WRITES)) return;
    // The TTx works: MOVE.L D1,(A0) is transparent
    {
        const uint16_t w[1] = {0x2081};
        uint32_t d[8] = {0};
        if (run(name, w, 1, d)) {
            const std::vector<Call> v = dataCalls();
            expect(name, "MOVE.L: one data call", v.size() == 1);
            oneCall(name, "MOVE.L D1,(A0) (transparent)", v, 0, X, true, 5);
        }
    }
    // CAS.L D0,D1,(A0) with D0 equal to the operand: the read and the write through the tables
    {
        bus.put(X + OFFSET, 4, 0x11112222);
        const uint16_t w[2] = {0x0ed0, 0x0040};
        uint32_t d[8] = {0x11112222, 0x33334444};
        if (run(name, w, 2, d)) {
            const std::vector<Call> v = dataCalls();
            expect(name, "CAS.L: two data calls", v.size() == 2);
            oneCall(name, "CAS.L read", v, 0, X + OFFSET, false, 5);
            oneCall(name, "CAS.L write (not transparent)", v, 1, X + OFFSET, true, 5);
            expect(name, "CAS.L: the operand written", bus.get(X + OFFSET, 4) == 0x33334444);
        }
    }
    // CAS2.L D0:D2,D1:D3,(A0):(A1) with both equal: two reads and two writes through the tables
    {
        bus.put(X + OFFSET, 4, 0x11112222);
        bus.put(Y + OFFSET, 4, 0x55556666);
        const uint16_t w[3] = {0x0efc, 0x8040, 0x90c2};
        uint32_t d[8] = {0x11112222, 0x33334444, 0x55556666, 0x77778888};
        if (run(name, w, 3, d)) {
            const std::vector<Call> v = dataCalls();
            expect(name, "CAS2.L: four data calls", v.size() == 4);
            oneCall(name, "CAS2.L first read", v, 0, X + OFFSET, false, 5);
            oneCall(name, "CAS2.L second read", v, 1, Y + OFFSET, false, 5);
            // The two writes in either order
            bool x = false, y = false;
            for (size_t i = 2; i < v.size(); i++) {
                if (!v[i].write || v[i].size != 4 || v[i].fc != 5) continue;
                x |= v[i].address == X + OFFSET;
                y |= v[i].address == Y + OFFSET;
            }
            expect(name, "CAS2.L: a write at the first operand through the tables", x);
            expect(name, "CAS2.L: a write at the second operand through the tables", y);
            expect(name, "CAS2.L: the operands written",
                   bus.get(X + OFFSET, 4) == 0x33334444 && bus.get(Y + OFFSET, 4) == 0x77778888);
        }
    }
}

// MOVES.L (A0),D2 with SFC = 1: an ATC entry for X, FC 1
void loadEntry(const char* name) {
    const uint16_t w[2] = {0x0e90, 0x2000};
    if (run(name, w, 2)) {
        const std::vector<Call> v = dataCalls();
        oneCall(name, "MOVES.L read through the tables", v, 0, X + OFFSET, false, 1);
    }
}

// PMOVE (A2),CRP / TT0 / TC with FD = 1
void restoreWithoutFlush(const char* name) {
    bus.put(DATA, 4, (uint32_t)(CRP >> 32));
    bus.put(DATA + 4, 4, (uint32_t)CRP);
    const uint16_t crp[2] = {0xf012, 0x4d00};
    run(name, crp, 2);
    bus.put(DATA, 4, TT0);
    const uint16_t tt0[2] = {0xf012, 0x0900};
    run(name, tt0, 2);
    bus.put(DATA, 4, TC);
    const uint16_t tc[2] = {0xf012, 0x4100};
    run(name, tc, 2);
    m68k::MmuRegisters m;
    cpu.getMmuRegisters(m);
    expect(name, "registers after PMOVE", m.tc == TC && m.crp == CRP && m.tt0 == TT0);
}

void testModelChange() {
    const char* name = "change of model";
    // Without a change of model the entry stays over PMOVE with FD = 1
    if (!reset(name, 0)) return;
    loadEntry(name);
    expect(name, "PTEST level 0 after MOVES: no entry", !(ptest0() & STATUS_I));
    restoreWithoutFlush(name);
    expect(name, "PMOVE with FD = 1 flushed the ATC", !(ptest0() & STATUS_I));
    // With one, it is gone
    if (!reset(name, 0)) return;
    loadEntry(name);
    if (!expect(name, "setModel(M68000)", cpu.setModel(m68k::Model::M68000))) return;
    if (!expect(name, "setModel(M68030)", cpu.setModel(m68k::Model::M68030))) return;
    m68k::MmuRegisters m;
    cpu.getMmuRegisters(m);
    expect(name, "registers not 0 after the change", m.tc == 0 && m.crp == 0 && m.srp == 0 && m.tt0 == 0 &&
                                                         m.tt1 == 0 && m.mmusr == 0);
    restoreWithoutFlush(name);
    expect(name, "an entry from before the change of model", (ptest0() & STATUS_I) != 0);
}

void testRootPage() {
    const char* name = "root pointer with DT = 1";
    if (!reset(name, 0)) return;
    loadEntry(name);
    uint16_t s = ptest0();
    expect(name, "after a read: no entry", !(s & STATUS_I));
    expect(name, "after a read: M", !(s & STATUS_M));
    const uint16_t w[2] = {0x0e90, 0x1800}; // MOVES.L D1,(A0) with DFC = 1
    if (run(name, w, 2)) {
        const std::vector<Call> v = dataCalls();
        oneCall(name, "MOVES.L write through the tables", v, 0, X + OFFSET, true, 1);
    }
    s = ptest0();
    expect(name, "after a write: no entry", !(s & STATUS_I));
    expect(name, "after a write: no M", (s & STATUS_M) != 0);
    // A write first, into an empty ATC
    if (!reset(name, 0)) return;
    if (run(name, w, 2)) {
        s = ptest0();
        expect(name, "after a write alone: no entry", !(s & STATUS_I));
        expect(name, "after a write alone: no M", (s & STATUS_M) != 0);
    }
}

// PTEST level 0 reports T for a TTx match, with the R/W of the register (UM30 9-64: PTESTR and PTESTW differ only
// for level 0 "when either TTx register matches the logical address and the R/W bit of that register is not
// masked"). A TTx for writes of FC 1 at $01xxxxxx, as TT0 and as TT1 (then TT1 maps the code)
void testTtLevel0() {
    const uint32_t forWrites = 0x01008010; // $01xxxxxx, E, R/W = 0, RWM = 0, FC 1
    for (int t = 0; t < 2; t++) {
        const char* name = t ? "PTEST level 0 and TT1 for writes" : "PTEST level 0 and TT0 for writes";
        if (!(t ? reset(name, forWrites) : reset(name, TT0, forWrites))) return;
        const uint16_t r = ptest0(false), w = ptest0(true);
        expect(name, "PTESTR: T", !(r & STATUS_T));
        expect(name, "PTESTR: no I (no entry in the ATC)", (r & STATUS_I) != 0);
        expect(name, "PTESTW: no T", (w & STATUS_T) != 0);
    }
}

// An invalid entry is replaced first (UM30 9-18). 22 pages fill the ATC (UM30 9-17: 22 entries); a 23rd replaces one
// of them (which one is open: "a pseudo least recently used algorithm"); PFLUSH takes out another; a 24th page must
// take the place of the flushed one, so all others stay. The first replacement leaves history bits clear, so that a
// replacement that ignored the invalid entry would take a valid one
bool present(uint32_t page) {
    // Not there: I alone (an entry with B also sets I, UM30 9-60); there: no I, B or T
    a0 = X + 0x1000 * page;
    const uint16_t s = ptest0();
    a0 = X;
    if (s & STATUS_T) expect("an invalid entry first", "T for a page outside the TTx", false);
    if (s & STATUS_B) expect("an invalid entry first", "B for a page that has no bus error", false);
    return !(s & STATUS_I);
}

void load(const char* name, uint32_t page) {
    const uint16_t moves[2] = {0x0e90, 0x2000}; // MOVES.L (A0),D2 with SFC = 1
    a0 = X + 0x1000 * page;
    run(name, moves, 2);
    a0 = X;
}

void testInvalidFirst() {
    const char* name = "an invalid entry first";
    if (!reset(name, 0)) return;
    for (uint32_t i = 0; i < 22; i++) load(name, i);
    for (uint32_t i = 0; i < 22; i++)
        if (!present(i)) expect(name, "a page missing after filling the ATC", false);
    load(name, 22);
    int replaced = -1, missing = 0;
    for (uint32_t i = 0; i < 22; i++) {
        if (present(i)) continue;
        replaced = (int)i;
        missing++;
    }
    if (!expect(name, "the 23rd page did not replace exactly one", missing == 1 && present(22))) return;
    const uint32_t flushed = ((uint32_t)replaced + 11) % 22;
    a0 = X + 0x1000 * flushed;
    const uint16_t pflush[2] = {0xf010, 0x38f1}; // PFLUSH #1,#7,(A0)
    run(name, pflush, 2);
    a0 = X;
    expect(name, "PFLUSH: the page still there", !present(flushed));
    load(name, 23);
    for (uint32_t i = 0; i <= 23; i++) {
        const bool want = i != (uint32_t)replaced && i != flushed;
        if (present(i) == want) continue;
        char what[64];
        snprintf(what, sizeof what, "page %u %s", (unsigned)i, want ? "replaced" : "still there");
        expect(name, what, false);
    }
}

} // namespace

int main() {
    if (!cpu.setModel(m68k::Model::M68030)) {
        printf("SKIP: no 68030 in this build\n");
        return 0;
    }
    testCas();
    testModelChange();
    testRootPage();
    testTtLevel0();
    testInvalidFirst();
    printf("%s: m68030 PMMU cases (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
