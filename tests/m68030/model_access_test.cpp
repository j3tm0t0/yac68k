// MC68030: the address translation of the core against the reference model (tests/m68030/mmu_model.h) for the kinds of
// access that tests/m68030/model_comparison_test.cpp does not make: bytes and words, misaligned operands, operands
// across a page boundary (the second page searched between the two bus cycles), offsets over the whole page (PS 8 to
// 15), random TT0 / TT1 (address and function code masks, R/W, RWM), and the read-modify-write accesses of TAS, CAS and
// CAS2 in user mode, inside their own bus lock. Each run is a random translation tree (mmu_tables.h) with random TC,
// CRP and SRP; its steps share the ATC, so that hits follow misses.
//
// The expected bus calls come from the same instruction on a second 68030 with translation off, whose bus reads at a
// logical address the bytes that the model maps it to: that run gives the bus cycles (sizes, order, values, the lock of
// TAS / CAS / CAS2). For each of its cycles the model gives the search (before the first call of the cycle), the bus
// error, or the physical address (UM30 9-15, Figure 9-8; the search is physical, FC 5, UM30 9-30). The core's calls
// have to be: those of the cycles at the physical addresses, with their values and lock state; before a cycle the
// accesses of the model's search, inside busLock(true) / busLock(false) of their own outside TAS / CAS / CAS2 and
// without lock calls inside them (#206); each cycle after its portWidth() with the physical address (m68k.h); after a
// bus error the bus lock released (m68k.h, busLock()) and the frame with the logical address. Sometimes one access of
// a search ends with Cpu::busError().
//
// Two kinds of runs:
// - supervisor mode, MOVES.B / .W / .L reads and writes with SFC / DFC from 3 random function codes of 0 to 5; TT1 is
//   random;
// - user mode, MOVE.B / .W / .L, TAS, CAS.B / .W / .L and CAS2.W / .L, FC 1; TT1 random but mapping the user program.
// TT0 always maps FC 4 to 7 at the addresses with A31-A24 = 0, with RWM (code, vectors, stack, frame), its other bits
// random. Each run uses at most 6 pages per function code and 3 function codes: no ATC entry is replaced while all are
// valid (the order is open, UM30 9-18).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <map>
#include <vector>

#include "mmu_tables.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;

const uint32_t HANDLER = 0x3000, STACK = 0x8000, CODE = 0x1000;
const uint32_t FRAME_B = 0x5c; // the $B frame that a bus error stacks

struct Call {
    uint32_t address, value;
    bool write;
    int fc, size; // size 0: Bus::busLock(write); -1: Bus::portWidth()
    bool locked;  // the bus lock held during the call
};

// The memory of mmu_tables.h with byte, word and long word calls
struct Bytes {
    mmu_model::TableMemory mem;
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) {
            const uint32_t b = a + (uint32_t)i;
            v = v << 8 | (mem.peek(b & ~3u) >> (8 * (3 - (b & 3))) & 0xff);
        }
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) {
            const uint32_t b = a + (uint32_t)i, shift = 8 * (3 - (b & 3));
            const uint32_t byte = v >> (8 * (n - 1 - i)) & 0xff;
            mem.words[b & ~3u] = (mem.peek(b & ~3u) & ~(0xffu << shift)) | byte << shift;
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
    int walkAccesses = 0, failAt = -1, programFc = 6;

    void access(uint32_t a, int n, bool write, uint32_t v, int fc) {
        if (fc == 6 || fc == programFc) return;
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
        b.put(a, 1, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        access(a, 2, true, v, fc);
        b.put(a, 2, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        access(a, 4, true, v, fc);
        b.put(a, 4, v);
    }
    uint8_t tasRead(uint32_t a, int fc) override { return read8(a, fc); }
    void tasWrite(uint32_t a, uint8_t v, int fc) override { write8(a, v, fc); }
    void busLock(bool on) override {
        locked = on;
        calls.push_back(Call{0, 0, on, 0, 0, on});
    }
    // Asked with the physical address (m68k.h): logged
    int portWidth(uint32_t a, int fc) override {
        if (fc != 6 && fc != programFc) calls.push_back(Call{a, 0, false, fc, -1, locked});
        return 32;
    }
};

// The bus of the run without translation: a data read at a logical address gives the bytes at the physical addresses
// that map(a) gives (0 where the model has a bus error); writes are only logged. Bus cycles are marked (portWidth())
struct RefCall {
    Call call;
    bool cycleStart;
};
class RefBus : public m68k::Bus {
public:
    const Bytes* real = nullptr;
    mmu_model::Mmu* map = nullptr; // a copy of the model, with its own memory
    int dataFc = 0, programFc = 6;
    std::vector<RefCall> calls;
    std::map<uint32_t, uint8_t> written;
    bool locked = false, cycleStart = false, rmwAccesses = false; // rmwAccesses: TAS / CAS / CAS2

    // kind: a read of a read-modify-write sequence does not match a TTx without RWM (UM30 9-16)
    uint32_t byteAt(uint32_t a, int fc, bool rmw) {
        if (fc == 6 || fc == programFc) return real->get(a, 1);
        const std::map<uint32_t, uint8_t>::const_iterator w = written.find(a);
        if (w != written.end()) return w->second;
        const mmu_model::Result r = map->access(a, fc, rmw ? mmu_model::kReadModifyWrite : mmu_model::kRead);
        return r.fault ? 0 : real->get(r.physical, 1);
    }
    uint32_t in(uint32_t a, int n, int fc) {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | byteAt(a + (uint32_t)i, fc, rmwAccesses);
        if (fc != 6 && fc != programFc) calls.push_back(RefCall{Call{a, v, false, fc, n, locked}, cycleStart});
        cycleStart = false;
        return v;
    }
    void out(uint32_t a, int n, uint32_t v, int fc) {
        for (int i = 0; i < n; i++) written[a + (uint32_t)i] = (uint8_t)(v >> (8 * (n - 1 - i)));
        calls.push_back(RefCall{Call{a, v, true, fc, n, locked}, cycleStart});
        cycleStart = false;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    // A byte cycle of its own each, without portWidth() (m68k.h)
    uint8_t tasRead(uint32_t a, int fc) override {
        cycleStart = true;
        return read8(a, fc);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        cycleStart = true;
        write8(a, v, fc);
    }
    int portWidth(uint32_t a, int fc) override {
        cycleStart = true;
        if (fc != 6 && fc != programFc) calls.push_back(RefCall{Call{a, 0, false, fc, -1, locked}, false});
        return 32;
    }
    void busLock(bool on) override {
        locked = on;
        calls.push_back(RefCall{Call{0, 0, on, 0, 0, on}, false});
    }
};

bool same(const Call& a, const Call& b) {
    if (a.size != b.size || a.write != b.write) return false;
    if (a.size < 0) return a.address == b.address && a.fc == b.fc && a.locked == b.locked;
    return a.size == 0 || (a.address == b.address && a.value == b.value && a.fc == b.fc && a.locked == b.locked);
}

void print(const char* who, const std::vector<Call>& calls, size_t faultAt) {
    printf("  %s:\n", who);
    for (size_t i = 0; i < calls.size(); i++) {
        const Call& x = calls[i];
        if (i == faultAt) printf("    (bus error exception)\n");
        if (!x.size) printf("    busLock(%s)\n", x.write ? "true" : "false");
        else if (x.size < 0) printf("    portWidth(%08x, fc%d)%s\n", x.address, x.fc, x.locked ? " locked" : "");
        else printf("    %s%d %08x %08x fc%d%s\n", x.write ? "w" : "r", x.size * 8, x.address, x.value, x.fc,
                    x.locked ? " locked" : "");
    }
    if (faultAt == calls.size()) printf("    (bus error exception)\n");
}

// A TT register (PRM Figure 1-9 / UM30 9-58): base and mask of A31-A24, E, R/W, RWM, FC base and mask
uint32_t tt(uint32_t addrBase, uint32_t addrMask, bool e, bool rw, bool rwm, uint32_t fcBase, uint32_t fcMask) {
    return addrBase << 24 | addrMask << 16 | (e ? 0x8000u : 0) | (rw ? 0x200u : 0) | (rwm ? 0x100u : 0) |
           (fcBase & 7) << 4 | (fcMask & 7);
}

uint64_t randomRoot(mmu_model::Random& r) {
    const int dt = r.chance(10) ? 1 : 2 + r.below(2);
    uint64_t limit = 0x7fff;
    if (r.chance(30)) limit = r.chance(50) ? (uint64_t)r.below(0x8000) : (0x8000 | (uint64_t)r.below(0x8000));
    return limit << 48 | (uint64_t)dt << 32 | (r.next() & 0xfffffff0);
}

struct Counts {
    long steps = 0, searches = 0, faults = 0, searchBusErrors = 0, crossings = 0, rmw = 0, rmwSearches = 0,
         casWrites = 0, transparent = 0, transparentFc0to3 = 0;
};

const uint16_t MOVE_READ[3] = {0x1210, 0x3210, 0x2210};  // MOVE.B / .W / .L (A0),D1
const uint16_t MOVE_WRITE[3] = {0x1081, 0x3081, 0x2081}; // MOVE.B / .W / .L D1,(A0)
const uint16_t CAS[3] = {0x0ad0, 0x0cd0, 0x0ed0};        // CAS.B / .W / .L D0,D1,(A0)

void runOne(uint64_t seed, Counts& n) {
    mmu_model::Random r(seed);
    const bool user = r.chance(50);
    TestBus bus;
    bus.b.mem.seed = seed;
    m68k::Cpu cpu(&bus);
    bus.cpu = &cpu;
    if (!cpu.setModel(m68k::Model::M68030)) {
        printf("FAIL setModel\n");
        failures++;
        return;
    }
    bus.programFc = user ? 2 : 6;

    m68k::MmuRegisters m;
    m.tc = mmu_model::randomTc(r);
    m.crp = randomRoot(r);
    m.srp = randomRoot(r);
    // TT0: FC 4 to 7 at A31-A24 = 0 (FC base bit 2 or mask bit 2; mask bits 1-0), RWM; the rest random
    const uint32_t mask0 = r.chance(50) ? 0 : r.next() & 0xff;
    m.tt0 = tt(r.next() & mask0, mask0, true, r.chance(50), true, r.next() | 4, 3 | (r.next() & 4));
    // TT1: random, but in user mode it maps the user program (FC 2, A31-A24 = 0, reads)
    const uint32_t mask1 = r.chance(50) ? r.next() & 0xff : r.next() & 0x0f;
    uint32_t fcBase1 = r.next() & 7, fcMask1 = r.next() & 7;
    bool e1 = r.chance(70), rw1 = r.chance(50), rwm1 = r.chance(50);
    if (user) {
        fcBase1 = (2 & ~fcMask1) | (fcBase1 & fcMask1);
        e1 = true;
        rw1 = rw1 || !rwm1;
    }
    // In supervisor mode the base is random in the compared bits too
    m.tt1 = tt(user ? r.next() & mask1 : r.next() & 0xff, mask1, e1, rw1, rwm1, fcBase1, fcMask1);

    const uint32_t pageSize = 1u << (m.tc >> 20 & 15);
    int fcs[3] = {1, 1, 1};
    if (!user) {
        for (int& fc : fcs) fc = r.below(6);
    }
    uint32_t pages[3];
    for (uint32_t& p : pages) p = r.next() & ~(pageSize - 1);

    bus.b.put(0, 4, STACK);
    bus.b.put(4, 4, CODE);
    cpu.reset();
    if (!cpu.setMmuRegisters(m)) {
        printf("FAIL seed %llu: setMmuRegisters refused\n", (unsigned long long)seed);
        failures++;
        return;
    }
    mmu_model::TableMemory modelMem, previewMem;
    mmu_model::Mmu model(modelMem);
    model.options.usedInViolatingDescriptor = false; // the choices of src/m68030_mmu.inc, as in model_comparison_test
    model.options.initialShiftInOffset = true;
    model.setTc(m.tc);
    model.setCrp(m.crp);
    model.setSrp(m.srp);
    model.setTt(0, m.tt0);
    model.setTt(1, m.tt1);

    for (int step = 0; step < 16; step++) {
        // The instruction
        const int sizeIndex = r.below(3), size = 1 << sizeIndex;
        int what = 0; // user: 0 MOVE, 1 TAS, 2 CAS, 3 CAS2
        if (user) what = r.below(4);
        const bool write = r.chance(40);
        const int fc = fcs[r.below(3)];
        auto address = [&]() {
            const uint32_t base = pages[r.below(3)];
            if (r.chance(30)) return base + pageSize - 1 - (uint32_t)r.below(3); // across the page boundary
            return base + (r.next() & (pageSize - 1));
        };
        const uint32_t la = address(), la2 = address();
        uint16_t code[4] = {0x4e71, 0x4e71, 0x4e71, 0x4e71};
        int opSize = size;
        if (!user) {
            code[0] = (uint16_t)(0x0e10 | sizeIndex << 6);
            code[1] = write ? 0x1800 : 0x1000;
        } else if (what == 0) {
            code[0] = write ? MOVE_WRITE[sizeIndex] : MOVE_READ[sizeIndex];
        } else if (what == 1) {
            code[0] = 0x4ad0;
            opSize = 1;
        } else if (what == 2) {
            code[0] = CAS[sizeIndex];
            code[1] = 0x0040;
        } else {
            opSize = sizeIndex == 2 ? 4 : 2;
            code[0] = opSize == 4 ? 0x0efc : 0x0cfc;
            code[1] = 0x8040; // (A0): D0 compare, D1 update
            code[2] = 0x90c2; // (A1): D2 compare, D3 update
        }
        const int failAt = r.chance(15) ? r.below(10) : -1;
        const int otherFc = (fc + 1 + r.below(6)) % 7; // in the register that MOVES does not use

        // The same memory for the model, and a copy of it with the model's ATC for the run without translation
        modelMem.words = bus.b.mem.words;
        modelMem.seed = seed;
        modelMem.accesses = 0;
        modelMem.failAt = failAt;
        previewMem.words = bus.b.mem.words;
        previewMem.seed = seed;
        mmu_model::Mmu preview(previewMem);
        preview.options = model.options;
        preview.setTc(model.tc(), false);
        preview.setCrp(model.crp(), false);
        preview.setSrp(model.srp(), false);
        preview.setTt(0, model.tt(0), false);
        preview.setTt(1, model.tt(1), false);
        for (int i = 0; i < mmu_model::Mmu::kEntries; i++) preview.atc[i] = model.atc[i];

        RefBus rb;
        rb.real = &bus.b;
        rb.map = &preview;
        rb.dataFc = user ? 1 : fc;
        rb.rmwAccesses = user && what >= 1;
        rb.programFc = bus.programFc;
        // D0 / D2: half the time the operand as it is, so that CAS and CAS2 write
        auto operand = [&](uint32_t a) {
            uint32_t v = 0;
            for (int i = 0; i < opSize; i++) v = v << 8 | rb.byteAt(a + (uint32_t)i, rb.dataFc, what >= 2);
            return v;
        };
        const bool equal = r.chance(50);
        const uint32_t d0 = equal ? operand(la) : r.next(), d2 = equal ? operand(la2) : r.next();
        const uint32_t d1 = r.next(), d3 = r.next();
        rb.written.clear();

        // Code, vectors and the handler again: a data write of an earlier step may have changed them
        for (int i = 0; i < 4; i++) bus.b.put(CODE + 2 * (uint32_t)i, 2, code[i]);
        bus.b.put(0, 4, STACK);
        bus.b.put(4, 4, CODE);
        bus.b.put(8, 4, HANDLER);
        bus.b.put(HANDLER, 2, 0x4e71);

        m68k::Registers regs;
        auto setUp = [&](m68k::Cpu& c) {
            c.getRegisters(regs);
            for (int i = 0; i < 8; i++) regs.d[i] = 0;
            regs.d[0] = d0;
            regs.d[1] = d1;
            regs.d[2] = d2;
            regs.d[3] = d3;
            regs.a[0] = la;
            regs.a[1] = la2;
            regs.pc = CODE;
            regs.sr = user ? 0x0000 : 0x2700;
            regs.ssp = STACK;
            regs.usp = 0x7000;
            regs.prefetch[0] = code[0];
            regs.prefetch[1] = code[1];
            c.setRegisters(regs);
            m68k::ControlRegisters cr;
            c.getControlRegisters(cr);
            cr.sfc = (uint32_t)(write ? otherFc : fc); // MOVES reads with SFC, writes with DFC (PRM 6-25)
            cr.dfc = (uint32_t)(write ? fc : otherFc);
            cr.vbr = 0;
            cr.isp = STACK;
            return c.setControlRegisters(cr);
        };

        // The run without translation
        m68k::Cpu refCpu(&rb);
        if (!refCpu.setModel(m68k::Model::M68030) || !setUp(refCpu)) {
            printf("FAIL: the run without translation could not be set up\n");
            failures++;
            return;
        }
        refCpu.step();

        // The expected calls. Before a bus cycle (before its portWidth()) the model's search: outside a held lock in a
        // lock of its own, inside one without lock calls; each of its accesses a long word cycle with its portWidth().
        // TAS, CAS and CAS2 are read-modify-write accesses (UM30 9-16, 9-22), whatever lock the run without translation
        // took; that lock is checked on its own
        const bool rmwInstruction = user && what >= 1;
        const uint32_t pageMask = ~(pageSize - 1);
        auto spans = [&](uint32_t a, int bytes) { return (a & pageMask) != ((a + (uint32_t)bytes - 1) & pageMask); };
        const bool crossed = spans(la, opSize) || (user && what == 3 && spans(la2, opSize));
        std::vector<Call> want;
        uint32_t cycleLa = 0, cyclePa = 0, faultLa = 0;
        bool fault = false, casWrite = false, held = false, heldAtFault = false, ownLock = true;
        // The run without translation on its own: every data call with the instruction's FC, locked for TAS / CAS /
        // CAS2 only, and their lock one busLock(true) before the first data call and one busLock(false) after the last
        // (m68k.h busLock()); none for the others
        {
            int lockCalls = 0, lockOns = 0;
            size_t firstData = rb.calls.size(), lastData = 0;
            for (size_t q = 0; q < rb.calls.size(); q++) {
                const Call& c = rb.calls[q].call;
                if (c.size == 0) lockCalls++;
                if (c.size == 0 && c.write) lockOns++;
                if (c.size > 0) {
                    ownLock = ownLock && c.locked == rmwInstruction && c.fc == (user ? 1 : fc);
                    if (firstData == rb.calls.size()) firstData = q;
                    lastData = q;
                }
            }
            if (!rmwInstruction) {
                ownLock = ownLock && lockCalls == 0;
            } else {
                ownLock = ownLock && lockCalls == 2 && lockOns == 1 && firstData < rb.calls.size();
                for (size_t q = 0; ownLock && q < rb.calls.size(); q++) {
                    const Call& c = rb.calls[q].call;
                    if (c.size == 0) ownLock = c.write ? q < firstData : q > lastData;
                }
            }
        }
        auto translate = [&](const Call& d) {
            const mmu_model::Kind kind = rmwInstruction ? mmu_model::kReadModifyWrite :
                                         d.write        ? mmu_model::kWrite :
                                                          mmu_model::kRead;
            const mmu_model::Result x = model.access(d.address, d.fc, kind);
            if (!x.walk.empty()) {
                if (!held) want.push_back(Call{0, 0, true, 0, 0, true});
                for (const mmu_model::WalkAccess& w : x.walk) {
                    want.push_back(Call{w.address, 0, false, 5, -1, true});
                    want.push_back(Call{w.address, w.value, w.write, 5, 4, true});
                }
                if (!held) want.push_back(Call{0, 0, false, 0, 0, false});
                n.searches++;
                if (held) n.rmwSearches++;
            }
            if (x.transparent) {
                n.transparent++;
                if (d.fc < 4) n.transparentFc0to3++;
            }
            if (x.fault) {
                fault = true;
                heldAtFault = held;
                faultLa = d.address;
                return false;
            }
            cycleLa = d.address;
            cyclePa = x.physical;
            return true;
        };
        for (size_t q = 0; q < rb.calls.size() && !fault; q++) {
            const RefCall& c = rb.calls[q];
            if (c.call.size == 0) {
                want.push_back(c.call);
                held = c.call.write;
                continue;
            }
            if (c.call.size < 0) { // the cycle's data call follows
                if (q + 1 == rb.calls.size() || rb.calls[q + 1].call.size <= 0) {
                    ownLock = false;
                    break;
                }
                if (!translate(rb.calls[q + 1].call)) break;
                Call pw = c.call;
                pw.address = cyclePa;
                want.push_back(pw);
                continue;
            }
            casWrite = casWrite || (c.call.locked && c.call.write && what >= 2);
            const bool afterWidth = q > 0 && rb.calls[q - 1].call.size < 0;
            if (c.cycleStart && !afterWidth && !translate(c.call)) break; // TAS: no portWidth()
            Call d = c.call;
            d.address = cyclePa + (c.call.address - cycleLa);
            want.push_back(d);
        }
        if (!ownLock) {
            printf("FAIL seed %llu step %d: the run without translation: lock or FC of a data call not that of the "
                   "instruction (code %04x)\n",
                   (unsigned long long)seed, step, code[0]);
            failures++;
            return;
        }

        // The core
        bus.calls.clear();
        bus.walkAccesses = 0;
        bus.failAt = failAt;
        bus.locked = false;
        if (!setUp(cpu)) {
            printf("FAIL setControlRegisters\n");
            failures++;
            return;
        }
        cpu.step();
        const bool faulted = cpu.pc() == HANDLER;
        const std::vector<Call>& got = bus.calls;

        // The same calls up to the bus error; after it the lock released, then only the frame
        bool ok = got.size() >= want.size();
        for (size_t e = 0; ok && e < want.size(); e++) ok = same(got[e], want[e]);
        if (ok && fault) {
            // The lock released if it was held, then the frame with the logical address of the cycle and the vector.
            // The 68030 stacks the 68020's $B frame for now (92 bytes; README, the 68030; its own frames come with
            // #140): the logical address of the cycle at +$10, the data cycle fault address
            ok = faulted && !bus.locked;
            size_t q = want.size();
            if (heldAtFault) ok = ok && q < got.size() && got[q].size == 0 && !got[q].write;
            if (heldAtFault) q++;
            bool vector = false;
            int frameBytes[FRAME_B] = {0};
            for (; ok && q < got.size(); q++) {
                const Call& c = got[q];
                ok = c.size != 0 && c.fc == 5 && !c.locked &&
                     (c.address == 8 || (c.address >= STACK - FRAME_B && c.address < STACK));
                vector = vector || (c.size > 0 && !c.write && c.address == 8);
                if (c.size > 0 && c.write) {
                    for (int b = 0; b < c.size; b++) {
                        const uint32_t at = c.address + (uint32_t)b - (STACK - FRAME_B);
                        if (at < FRAME_B) frameBytes[at]++;
                        else ok = false; // a write past the frame
                    }
                }
            }
            m68k::Registers h;
            cpu.getRegisters(h);
            for (uint32_t b = 0; b < FRAME_B; b++) ok = ok && frameBytes[b] == 1; // each byte of the frame written once
            ok = ok && vector && h.ssp == STACK - FRAME_B && bus.b.get(h.ssp + 0x10, 4) == faultLa;
        } else if (ok) {
            ok = !faulted && got.size() == want.size();
        }
        if (!ok) {
            failures++;
            if (failures <= 5) {
                printf("FAIL seed %llu step %d: %s, code %04x %04x %04x, A0 %08x A1 %08x, fc %d, failAt %d\n",
                       (unsigned long long)seed, step, user ? "user" : "supervisor", code[0], code[1], code[2], la,
                       la2, user ? 1 : fc, failAt);
                printf("  tc %08x crp %016llx srp %016llx tt0 %08x tt1 %08x; core faulted %d, lock held %d\n", m.tc,
                       (unsigned long long)m.crp, (unsigned long long)m.srp, m.tt0, m.tt1, faulted, bus.locked);
                print("expected", want, fault ? want.size() : (size_t)-1);
                print("core", got, (size_t)-1);
            }
            return; // the states differ from here on
        }
        n.steps++;
        n.faults += fault;
        n.searchBusErrors += failAt >= 0 && failAt < modelMem.accesses;
        n.crossings += crossed && !fault;
        n.rmw += rmwInstruction;
        n.casWrites += casWrite && !fault;
    }
}

} // namespace

int main(int argc, char** argv) {
    const long runs = argc > 1 ? atol(argv[1]) : 20000;
    const long first = argc > 2 ? atol(argv[2]) : 1;
    if (runs < 1) {
        printf("usage: %s [runs, from 1] [first seed]\n", argv[0]);
        return 2;
    }
    Counts n;
    for (long seed = first; seed < first + runs; seed++) runOne((uint64_t)seed, n);
    printf("%ld runs, %ld steps: %ld searches (%ld inside TAS / CAS / CAS2), %ld bus error exceptions, %ld with a bus "
           "error in a search, %ld across pages, %ld read-modify-write, %ld CAS / CAS2 that wrote, %ld cycles through "
           "TTx (%ld with FC 0 to 3)\n",
           runs, n.steps, n.searches, n.rmwSearches, n.faults, n.searchBusErrors, n.crossings, n.rmw, n.casWrites,
           n.transparent, n.transparentFc0to3);
    // The default run must reach every kind of case
    if (argc == 1 && (n.searches < 10000 || n.faults < 10000 || n.steps - n.faults < 10000 ||
                      n.searchBusErrors < 1000 || n.crossings < 1000 || n.rmwSearches < 1000 || n.casWrites < 1000 ||
                      n.transparentFc0to3 < 1000)) {
        printf("FAIL: too few cases of a kind\n");
        failures++;
    }
    if (failures) printf("%d FAILED\n", failures);
    else printf("all passed\n");
    return failures ? 1 : 0;
}
