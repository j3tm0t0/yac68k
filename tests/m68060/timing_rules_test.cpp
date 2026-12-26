// The clocks of the MC68060 core against section 10 of the M68060 User's Manual: the times of timing_tables.h, the
// dispatch tests and stalls of 10.1 and 10.2, and the misses of 10.3. Written from the manual and from the README's
// choices, without reading the core or its tables. (timing_test.cpp is by the author of the core.)
//
// - every row of the tables that an instruction can have, each mode alone after a NOP, with hits in the caches
// - random programs of instructions with known resources, with ESS on and off: the pairs and the stalls between them.
//   The same instruction so comes after different predecessors. saveState() between any two instructions changes
//   nothing, run() takes as long as step(), and two loadState() of one state go on with the same clocks
// - misses with 0 to 3 wait states, misaligned operands, table searches, operands that hit during a line fill, a long
//   backlog of buffered writes with up to 255 wait states, access errors in an interrupt and in CAS, TAS and MOVE16
// - every operation word with a memory operand (pushes and pulls, too: UM60 5-12, "all subsequent data cache requests")
//   while a line fill goes on, and every operation word after ADDQ.L #4,An (which An it uses for an address, the stack
//   pointer of PEA, JSR, RTS, ... too), and before TST.L with a register as base, index or operand (which registers it
//   changes, and how: also if the value stays the same, and A7 after a new SR)
// - the synchronizing instructions of 10.2, 6. and MOVE16 while the FPU, the store buffer or a line fill is busy, and
//   the FP instructions after FSQRT: the wait comes before their own bus cycles (10-8: "the OEPs will stall")
// - MOVEM, FMOVEM, TAS, CAS and MOVE16 with each cache, the store buffer, translation and fast pages on and off; the
//   clocks with fast pages are the same as without them
// - bit fields of one and two parts with buffered writes
// - buffered writes during a line fill, and a double fault after FDIV and buffered writes
// - n buffered writes by one instruction (MOVEM.L, FMOVEM.X) and by n, against a model of the four entries
// - stalls of 1, 2 and 3 clocks before instructions that wait for the bus, a full store buffer, a line fill or the FPU:
//   examples, and random programs against a model with one time line, ESS on and off
// - PULSE, which section 10 has no row for, by the README: 1 clock, no wait and no pair
//
// Choices of the README that the test takes where the manual is open:
// - "<= k" is k; each access costs w = 2 + the wait states; an interrupt and BKPT take the rows named there; a bit
//   field in Dn takes the row "< 5 Bytes"
// - EBC on is an estimate: branches backward are predicted as taken, those forward as not taken. The instruction that a
//   branch goes to takes its own clocks: no folding (10-8)
// - 10-9: MOVEQ is not the "simple move long to register", LEA has an Address_result, which test 6 does not look at,
//   and MOVE.B and MOVE.W to Dn do not need the old Dn
// - an index that MOVE.L <mem>,An has loaded stalls 1 clock as .L*1 or .L*4, else 3; one instruction between ends each
//   stall
// - the second instruction of a pair takes what its stall is longer than that of the first (10-10 gives no rule for a
//   pair)
// - a stall overlaps what the instruction waits because of those before it, and only what is longer counts.
//   What it waits for is the difference from a machine with nothing under way; so not the waits for its own writes
// - an access error takes the time of the cycle that failed, and 19 (a cycle of an interrupt's frame or vector that
//   fails only its wait states, and 19); PLPA with an ATC miss 28 and the wait states
// If both instructions of a pair change a register in ways with different stalls, each of the two is accepted.
//
// The FPU, also open in the manual, and choices of the README:
// - FMOVE of FPCR, FPSR and FPIAR takes its row without the 3 clocks of a long word; FMOVEM of two or three of them,
//   FSAVE and FRESTORE take the column (An), the only one there is, in each mode; FMOVE of FPIAR and An that of Dn
// - FMOVE to memory or Dn holds the OEP for its whole time, but lets an instruction go beside it
// - FNOP has no time: the test takes that of FBF, whose encoding it has. FBcc is predicted as Bcc
// - 10-8 is taken to mean that an FP instruction that is not pOEP-only holds the OEP for one clock and goes on beside
//   the integer instructions until its time is over. One that is pOEP-only has the OEP for its whole time
//
// Not tested: LPSTOP with wait states, what the 68060 leaves to software, and the time that a write
// in the store buffer costs a later access (only that it costs some).
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "timing_tables.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

using namespace m68060;
typedef std::vector<uint16_t> Words;

int failures = 0, checks = 0;
bool check(const std::string& name, const char* what, long got, long want) {
    checks++;
    if (got == want) return true;
    if (++failures <= 80) printf("  %s: %s: got %ld, want %ld\n", name.c_str(), what, got, want);
    return false;
}

// --- The cells of timing_tables.h as clocks. n: the registers of MOVEM

struct Column {
    const char* const* names;
    int count;
};

int clocksOf(const char* cell, int n = 0) {
    if (!cell) { // a dash: the caller asks for what does not exist
        check("timing_tables.h", "a time where the test needs one", 0, 1);
        return -10000;
    }
    if (!strncmp(cell, "<=", 2)) cell += 2;
    int sum = 0;
    while (*cell != '(') {
        int v = *cell == 'n' ? 1 : 0;
        while (*cell >= '0' && *cell <= '9') v = 10 * v + (*cell++ - '0');
        if (*cell == 'n') {
            v = (v ? v : 1) * n;
            cell++;
        }
        sum += v;
        if (*cell == '+') cell++;
    }
    return sum;
}

template <int N> const Row& row(const Row (&t)[N], const char* name, const char* size = nullptr) {
    for (const Row& r : t) {
        if (!strcmp(r.name, name) && (!size || !strcmp(r.size, size))) return r;
    }
    printf("no row %s %s\n", name, size ? size : "");
    exit(1);
}

Class classOf(const char* name) {
    for (const Classification& c : INTEGER) {
        if (!strcmp(c.name, name)) return c.c;
    }
    for (const Classification& c : PRIVILEGED) {
        if (!strcmp(c.name, name)) return c.c;
    }
    for (const Classification& c : FLOATING_POINT) {
        if (!strcmp(c.name, name)) return c.c;
    }
    printf("no class %s\n", name);
    exit(1);
}

// --- The memory: 1 MB. It counts the bus cycles

const uint32_t kCode = 0x2000, kData = 0x4000, kPointers = 0x4800, kStack = 0x4f00, kDataEnd = 0x5000;
const uint32_t kHandlers = 0x6000, kFar = 0x8000;
const uint16_t kNop = 0x4e71;
const uint32_t kNear = 0x20b0; // the target of (d8,PC,Xi*SF) from Machine::kAt

struct Memory : m68k::Bus {
    uint32_t broadcast[3] = {0, 0, 0}; // the last cpuSpaceWrite(): address, size, value
    uint8_t m[0x100000];
    long calls = 0;
    m68k::Cpu* cpu = nullptr;
    bool written = false; // since the test has cleared it
    uint32_t failAt = 0; // the long word whose cycles end with a bus error, or 0
    bool failOnce = false;
    void cycle(uint32_t a) {
        calls++;
        if (failAt && (a & ~3u) == failAt) {
            if (failOnce) failAt = 0;
            cpu->busError(a, false, 5);
        }
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xfffff];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size; i-- > 0; v >>= 8) m[(a + (uint32_t)i) & 0xfffff] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int) override { return cycle(a), (uint8_t)get(a, 1); }
    uint16_t read16(uint32_t a, int) override { return cycle(a), (uint16_t)get(a, 2); }
    uint32_t read32(uint32_t a, int) override { return cycle(a), get(a, 4); }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        calls++;
        broadcast[0] = a;
        broadcast[1] = (uint32_t)size;
        broadcast[2] = v;
        return true;
    }
    void write8(uint32_t a, uint8_t v, int) override { cycle(a), put(a, 1, v), written = true; }
    void write16(uint32_t a, uint16_t v, int) override { cycle(a), put(a, 2, v), written = true; }
    void write32(uint32_t a, uint32_t v, int) override { cycle(a), put(a, 4, v), written = true; }
};

const uint32_t kEdc = 0x80000000u, kEsb = 0x20000000u, kEbc = 0x00800000u, kEic = 0x8000u;
const uint32_t kCaches = kEdc | kEsb | kEic;

struct Machine {
    Memory bus;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Cpu cpu;
    alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(0)];
    m68k::Registers start;
    bool ready;

    Machine() : cpu(&bus) {
        memset(bus.m, 0, sizeof bus.m);
        ready = cpu.set68060(&unit, &fpu) && cpu.setModel(m68k::Model::M68060) &&
                cpu.setExtension(extension, sizeof extension);
        waits(0);
        bus.put(0, 4, kStack);
        bus.put(4, 4, kCode);
        for (uint32_t v = 2; v < 256; v++) bus.put(4 * v, 4, kHandlers + 16 * v);
        for (uint32_t a = kHandlers; a < kFar; a += 2) bus.put(a, 2, kNop);
        bus.cpu = &cpu;
        cpu.reset();
    }
    void waits(int w) {
        m68k::BusClass c;
        c.portWidth = 32;
        c.waits.read8 = c.waits.read16 = c.waits.read32 = (uint8_t)w;
        c.waits.write8 = c.waits.write16 = c.waits.write32 = (uint8_t)w;
        ready = ready && cpu.setBusClass(0, c);
    }
    void control(uint32_t cacr) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = cacr;
        if (!cpu.setControlRegisters(c)) check("CACR", "accepted", 0, 1);
    }
    void superscalar(bool on) {
        m68k::Control060Registers c;
        cpu.getControl060Registers(c);
        c.pcr = (c.pcr & ~1u) | on;
        if (!cpu.setControl060Registers(c)) check("PCR", "accepted", 0, 1);
    }
    // Default cache mode of data: 0 writethrough, 1 copyback, 2 noncachable precise, 3 noncachable imprecise
    void cacheMode(uint32_t mode) {
        m68k::Mmu060Registers r;
        r.tc = mode << 8;
        if (!cpu.setMmu060Registers(r)) check("TC", "accepted", 0, 1);
    }
    void go(uint32_t pc) {
        m68k::Registers r = start;
        r.pc = pc;
        r.prefetch[0] = (uint16_t)bus.get(pc, 2);
        r.prefetch[1] = (uint16_t)bus.get(pc + 2, 2);
        cpu.setRegisters(r);
    }
    // The exception whose handler comes next, or 0
    int vector() const {
        const uint32_t n = cpu.pc() - kHandlers;
        return n < 16 * 256 && n % 16 == 0 ? (int)n / 16 : 0;
    }
    // Steps through words that end without a branch
    void execute(Words w) {
        const uint32_t at = 0x1000;
        w.insert(w.begin(), 0xf498); // CINVA IC: the words of the last call may be in the cache
        for (size_t i = 0; i < w.size(); i++) bus.put(at + 2 * (uint32_t)i, 2, w[i]);
        for (uint32_t i = 0; i < 8; i++) bus.put(at + 2 * ((uint32_t)w.size() + i), 2, kNop);
        const uint32_t sr = start.sr;
        start.sr = 0x2700; // these are privileged
        go(at);
        start.sr = (uint16_t)sr;
        while (cpu.pc() < at + 2 * w.size()) cpu.step();
    }
    // Empties the caches and reads the vectors, the data, the pointers and the stack into the data cache
    void warm() {
        execute({0xf4d8}); // CINVA BC
        Words w;
        for (uint32_t a = 0; a < 0x100; a += 16) w.insert(w.end(), {0x4ab8, (uint16_t)a}); // TST.L (a).W
        for (uint32_t a = kData; a < kDataEnd; a += 16) w.insert(w.end(), {0x4ab8, (uint16_t)a});
        execute(w);
    }
    // The program at kCode + 64, after two NOPs: it runs once to fill the instruction cache, and once for the clocks
    // of its first `count` steps
    static const uint32_t kAt = kCode + 64;
    void load(const Words& w, bool padding = true) {
        for (uint32_t a = kCode; a < kAt + 2 * w.size() + 64 && padding; a += 2) bus.put(a, 2, kNop);
        for (size_t i = 0; i < w.size(); i++) bus.put(kAt + 2 * (uint32_t)i, 2, w[i]);
        execute({}); // empties the instruction cache
    }
    void begin() {
        go(kAt - 4);
        cpu.step();
        cpu.step();
    }
    std::vector<int> measure(const Words& w, int count, int ipl = 0) {
        std::vector<int> t;
        load(w);
        for (int pass = 0; pass < 2; pass++) {
            begin();
            t.clear();
            bus.calls = 0;
            if (ipl) cpu.setIPL(ipl);
            for (int i = 0; i < count; i++) t.push_back(cpu.step());
            cpu.setIPL(0);
            for (int i = 0; i < 6 && !pass; i++) cpu.step();
        }
        return t;
    }
};
Machine* m;

// --- Addressing modes

enum Mode {
    DN, AN, IND, POST, PRE, D16, INDEX, FULL, ABSW, ABSL, PC16, PCINDEX, PCFULL, IMM, MEMORY_INDIRECT, kModes
};
const char* const kModeNames[] = {"Dn", "An", "(An)", "(An)+", "-(An)", "(d16,An)", "(d8,An,Xi*SF)", "(bd,An,Xi*SF)",
                                  "(xxx).W", "(xxx).L", "(d16,PC)", "(d8,PC,Xi*SF)", "(bd,PC,Xi*SF)", "#<data>",
                                  "([bd,An,Xn],od)"};
bool isMemory(Mode e) { return e != DN && e != AN && e != IMM; }
bool isPc(Mode e) { return e == PC16 || e == PCINDEX || e == PCFULL; }
bool isIndexed(Mode e) { return e == INDEX || e == FULL || e == PCINDEX || e == PCFULL; }

struct Ea {
    int field = 0;
    Words ext;
    Mode mode = DN;
    int base = -1, index = -1, update = -1; // registers: D0 to D7 are 0 to 7, A0 to A7 are 8 to 15
    bool slow = false;                      // Xi.W, Xi.L*2, Xi.L*8
};

// reg: Dn or An. at: the address of the extension words (for the PC). xi: Dn, scale 0 to 3, size .L or .W
Ea ea(Mode mode, int reg, uint32_t at, int size = 4, int xi = 0, int scale = 0, bool isLong = true, int disp = 0) {
    Ea e;
    e.mode = mode;
    const uint32_t target = kData + 0x200 + (uint32_t)disp;
    const uint16_t x = (uint16_t)(xi << 12 | (isLong ? 0x800 : 0) | scale << 9);
    if (mode != DN && mode <= FULL) e.base = 8 + reg;
    if (mode == AN) e.base = -1;
    if (isIndexed(mode)) {
        e.index = xi;
        e.slow = !isLong || scale == 1 || scale == 3;
    }
    switch (mode) {
    case DN: e.field = reg; break;
    case AN: e.field = 0x08 | reg; break;
    case IND: e.field = 0x10 | reg; break;
    case POST: e.field = 0x18 | reg; e.update = 8 + reg; break;
    case PRE: e.field = 0x20 | reg; e.update = 8 + reg; break;
    case D16: e.field = 0x28 | reg; e.ext = {(uint16_t)disp}; break;
    case INDEX: e.field = 0x30 | reg; e.ext = {(uint16_t)(x | (disp & 0x7f))}; break;
    case FULL: e.field = 0x30 | reg; e.ext = {(uint16_t)(x | 0x120), (uint16_t)disp}; break;
    case ABSW: e.field = 0x38; e.ext = {(uint16_t)target}; break;
    case ABSL: e.field = 0x39; e.ext = {0, (uint16_t)target}; break;
    case PC16: e.field = 0x3a; e.ext = {(uint16_t)(target - at)}; break;
    case PCINDEX: // the target is near: only for times, not in the random programs
        e.field = 0x3b;
        e.ext = {(uint16_t)(x | (kNear - at - 4))}; // Xi is 4
        break;
    case PCFULL: e.field = 0x3b; e.ext = {(uint16_t)(x | 0x120), (uint16_t)(target - at)}; break;
    case IMM:
        e.field = 0x3c;
        e.ext = size == 4 ? Words{0, 4} : Words{4};
        break;
    default: // ([d16,A6]): no index
        e.field = 0x36;
        e.ext = {0x0161, (uint16_t)(disp & 0x3c)};
        e.base = 14;
        break;
    }
    return e;
}

int column(const char* const* names, int count, const char* name) {
    for (int i = 0; i < count; i++) {
        if (!strcmp(names[i], name)) return i;
    }
    return -1;
}
// The column of a mode; the memory indirect ones are in that of (bd,An,Xi*SF), and the PC modes in those of An
int columnOf(const char* const* names, int count, Mode e) {
    const char* name = e == MEMORY_INDIRECT ? "(bd,An,Xi*SF)" : e == ABSW || e == ABSL ? "(xxx).WL" : kModeNames[e];
    int c = column(names, count, name);
    if (c < 0 && e == IMM) c = column(names, count, "#<imm>"); // Table 10-25
    if (c < 0 && isPc(e)) c = column(names, count, kModeNames[e == PC16 ? D16 : e == PCINDEX ? INDEX : FULL]);
    return c;
}
template <int N> int cell(const Row& r, const char* const (&names)[N], Mode e, int n = 0) {
    const int c = columnOf(names, N, e);
    return clocksOf(c < 0 ? nullptr : r.cells[c], n) + (e == MEMORY_INDIRECT ? 2 : 0);
}
int eaClocks(Mode e) { return clocksOf(row(EA, kModeNames[e]).cells[0]); }

// --- Single instructions with hits

Words join(Words a, const Words& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

int expected = 0; // the vector that single() and fpSingle() want, or 0

// What single() has measured, for testOpwords(): the first case of each kind of operation word
struct Known {
    bool set;
    uint16_t op;
    Words words;
    int want, busCycles;
    m68k::Registers start;
};
std::vector<Known> known;
uint16_t kindOf(uint16_t op);

// busCycles: CAS and TAS use the bus also with a hit (locked cycles)
void single(const std::string& name, const Words& w, int want, int busCycles = 0) {
    const int sum = m->measure(w, 1)[0];
    char text[80] = "";
    for (size_t i = 0; i < w.size() && i < 8; i++) snprintf(text + 5 * i, 6, " %04x", w[i]);
    check(name + text, "clocks", sum, want);
    check(name + text, "bus cycles with hits", m->bus.calls, busCycles);
    check(name + text, "vector", m->vector(), expected);
    Known& k = known[kindOf(w[0])];
    if (!k.set && !expected) k = {true, w[0], w, want, busCycles, m->start};
}

Ea at(Mode mode, int reg, int size, int extWords = 0, int xi = 1) { // the operand of an instruction at kAt
    return ea(mode, mode == DN ? reg + 2 : reg, Machine::kAt + 2 + 2 * (uint32_t)extWords, size, xi, 0, true, 0x20);
}

void resetRegisters() {
    memset(&m->start, 0, sizeof m->start);
    for (int i = 0; i < 8; i++) m->start.d[i] = 4;
    for (uint32_t i = 0; i < 6; i++) m->start.a[i] = kData + 0x200 + 0x20 * i;
    m->start.a[6] = kPointers;
    m->start.ssp = kStack - 0x40;
    m->start.usp = kStack - 0x80;
    m->start.sr = 0x2700;
}
void fillData(uint32_t v) {
    for (uint32_t a = kData; a < kDataEnd; a += 4) m->bus.put(a, 4, v);
    for (uint32_t i = 0; i < 64; i++) m->bus.put(kPointers + 4 * i, 4, kData + 0x200 + 16 * (i & 15));
    for (uint32_t a = kNear; a < kNear + 16; a += 4) m->bus.put(a, 4, v);
    m->warm();
}

int sizeOf(int code) { return code == 0 ? 1 : code == 1 ? 2 : 4; }
const char* bwl(int code) { return code == 2 ? "Long" : "Byte, Word"; }

void testMoves() {
    for (int size = 0; size < 3; size++) {
        const int bytes = sizeOf(size);
        for (int s = 0; s < kModes; s++) {
            const Mode from = (Mode)s;
            if (size == 0 && from == AN) continue;
            const Ea a = at(from, 0, bytes);
            const char* name = from == MEMORY_INDIRECT ? "(bd,An,Xi*SF)" : kModeNames[from];
            const Row& r = size == 2 ? row(MOVE_L, name) : row(MOVE_BW, name);
            for (int d = 0; d < kModes; d++) {
                const Mode to = (Mode)d;
                if (isPc(to) || to == IMM || (size == 0 && to == AN)) continue;
                const Ea b = at(to, 1, bytes);
                const int code = size == 0 ? 0x1000 : size == 1 ? 0x3000 : 0x2000;
                const uint16_t op = (uint16_t)(code | (b.field & 7) << 9 | (b.field & 0x38) << 3 | a.field);
                int want = cell(r, DESTINATIONS, to);
                if (from == MEMORY_INDIRECT) want += 2; // 10-14: "for each memory indirect address"
                single(std::string("MOVE ") + kModeNames[from] + "," + kModeNames[to], join(join({op}, a.ext), b.ext),
                       want);
            }
        }
    }
}

int longExtra(Mode e) { // note 3 of Table 10-9
    return e == DN || e == AN || e == IND || e == POST || e == PRE || e == D16 || e == PC16 ? 0 : 1;
}

void testStandard() {
    static const struct {
        const char* name;
        int op, toAn; // the operation word for <ea>.B,D0 and <ea>.W,A0
    } kOps[] = {{"ADD", 0xd000, 0xd0c0}, {"AND", 0xc000, 0}, {"CMP", 0xb000, 0xb0c0}, {"OR", 0x8000, 0},
                {"SUB", 0x9000, 0x90c0}};
    for (const auto& o : kOps) {
        for (int size = 0; size < 3; size++) {
            const Row& r = row(STANDARD, o.name, bwl(size));
            for (int i = 0; i < kModes; i++) {
                const Mode e = (Mode)i;
                const Ea a = at(e, 1, sizeOf(size));
                if (e != AN || (o.toAn && size)) {
                    single(std::string(o.name) + " <ea>,Dn " + kModeNames[e],
                           join({(uint16_t)(o.op | size << 6 | a.field)}, a.ext), clocksOf(r.cells[1]) + eaClocks(e));
                }
                if (o.toAn && size) {
                    single(std::string(o.name) + " <ea>,An " + kModeNames[e],
                           join({(uint16_t)(o.toAn | (size == 2 ? 0x100 : 0) | a.field)}, a.ext),
                           clocksOf(r.cells[0]) + eaClocks(e));
                    if (e == POST || e == PRE) { // note 1: Ay = An
                        const Ea same = at(e, 0, sizeOf(size));
                        single(std::string(o.name) + " <ea>,An, same register " + kModeNames[e],
                               {(uint16_t)(o.toAn | (size == 2 ? 0x100 : 0) | same.field)}, clocksOf(r.cells[0]) + 1);
                    }
                }
                if (r.cells[2] && isMemory(e) && !isPc(e)) {
                    single(std::string(o.name) + " Dn,<M> " + kModeNames[e],
                           join({(uint16_t)(o.op | 0x100 | size << 6 | a.field)}, a.ext),
                           clocksOf(r.cells[2]) + eaClocks(e));
                }
            }
        }
    }
    for (int size = 0; size < 3; size++) { // EOR has only the direction Dn,<ea>
        const Row& r = row(STANDARD, "EOR", bwl(size));
        for (int i = 0; i < kModes; i++) {
            const Mode e = (Mode)i;
            if (e == AN || e == IMM || isPc(e)) continue;
            const Ea a = at(e, 1, sizeOf(size));
            single(std::string("EOR ") + kModeNames[e], join({(uint16_t)(0xb100 | size << 6 | a.field)}, a.ext),
                   clocksOf(r.cells[e == DN ? 1 : 2]) + eaClocks(e));
        }
    }
    static const struct {
        const char *name, *size;
        int op, ext;
    } kLong[] = {{"MULU", "Word", 0xc0c0, -1}, {"MULS", "Word", 0xc1c0, -1}, {"DIVU", "Word", 0x80c0, -1},
                 {"DIVS", "Word", 0x81c0, -1}, {"MULU", "Long", 0x4c00, 0},  {"MULS", "Long", 0x4c00, 0x800},
                 {"DIVU", "Long", 0x4c40, 0},  {"DIVS", "Long", 0x4c40, 0x800}};
    for (const auto& o : kLong) {
        const Row& r = row(STANDARD, o.name, o.size);
        for (int i = 0; i < kModes; i++) {
            const Mode e = (Mode)i;
            if (e == AN) continue;
            const bool isLong = o.ext >= 0;
            const Ea a = at(e, 1, isLong ? 4 : 2, isLong);
            Words w = {(uint16_t)(o.op | a.field)};
            if (isLong) w.push_back((uint16_t)o.ext);
            single(std::string(o.name) + " " + o.size + " " + kModeNames[e], join(w, a.ext),
                   clocksOf(r.cells[1]) + eaClocks(e) + (isLong ? longExtra(e) : 0));
        }
    }
}

void testOthers() {
    // Table 10-10
    static const struct {
        const char* name;
        int op;
    } kImmediate[] = {{"ADDI", 0x0600}, {"ANDI", 0x0200}, {"CMPI", 0x0c00}, {"EORI", 0x0a00}, {"ORI", 0x0000},
                      {"SUBI", 0x0400}, {"ADDQ", 0x5000}, {"SUBQ", 0x5100}};
    for (int size = 0; size < 3; size++) {
        const int bytes = sizeOf(size);
        for (int i = 0; i < kModes; i++) {
            const Mode e = (Mode)i;
            if (e == IMM || isPc(e)) continue;
            for (const auto& o : kImmediate) {
                const bool quick = o.name[3] == 'Q';
                if (e == AN && (!quick || size == 0)) continue;
                const Ea a = at(e, 1, bytes);
                Words w = {(uint16_t)(o.op | (quick ? 1 << 9 : 0) | size << 6 | a.field)};
                if (!quick) w = join(w, bytes == 4 ? Words{0, 4} : Words{4});
                single(std::string(o.name) + " " + kModeNames[e], join(w, a.ext),
                       cell(row(IMMEDIATE, o.name, bwl(size)), DESTINATIONS, e));
            }
            if (e == AN) continue;
            // Table 10-11 and 10-12
            static const struct {
                const char* name;
                int op;
            } kSingle[] = {{"NEG", 0x4400}, {"NEGX", 0x4000}, {"NOT", 0x4600}, {"TST", 0x4a00}};
            const Ea a = at(e, 1, bytes);
            for (const auto& o : kSingle) {
                single(std::string(o.name) + " " + kModeNames[e], join({(uint16_t)(o.op | size << 6 | a.field)}, a.ext),
                       clocksOf(row(SINGLE, o.name, bwl(size)).cells[e != DN]) + eaClocks(e));
            }
            single(std::string("CLR ") + kModeNames[e], join({(uint16_t)(0x4200 | size << 6 | a.field)}, a.ext),
                   cell(row(CLEAR, "CLR", bwl(size)), DESTINATIONS, e));
            if (e != DN) { // CAS Dc,Du,<ea>: D2 is not equal, D4 is
                for (int dc : {2, 4}) {
                    const Ea c = at(e, 1, bytes, 1);
                    // Memory, Dc = D4 and Du = D3 are the same: it is so again after a write
                    fillData(0x00040004);
                    m->start.d[3] = m->start.d[4] = size == 0 ? (e == PRE ? 4 : 0) : size == 1 ? 4 : 0x00040004;
                    m->start.d[2] = 1;
                    const bool plain = e == IND || e == POST || e == PRE || e == D16;
                    single(std::string("CAS ") + kModeNames[e],
                           join({(uint16_t)(0x08c0 | (size + 1) << 9 | c.field), (uint16_t)(3 << 6 | dc)}, c.ext),
                           clocksOf(row(SINGLE, "CAS", bwl(size)).cells[1]) + (plain ? 0 : 1 + eaClocks(e)),
                           2);
                    m68k::Registers after;
                    m->cpu.getRegisters(after);
                    check("CAS", "Z", after.sr >> 2 & 1, dc == 4);
                    m->start.d[2] = m->start.d[3] = m->start.d[4] = 4;
                }
            }
            if (size == 0) {
                single(std::string("NBCD ") + kModeNames[e], join({(uint16_t)(0x4800 | a.field)}, a.ext),
                       clocksOf(row(SINGLE, "NBCD").cells[e != DN]) + eaClocks(e));
                single(std::string("TAS ") + kModeNames[e], join({(uint16_t)(0x4ac0 | a.field)}, a.ext),
                       clocksOf(row(SINGLE, "TAS").cells[e != DN]) + eaClocks(e), e == DN ? 0 : 2);
                for (int cc = 0; cc < 2; cc++) { // ST, SF
                    single(std::string("Scc ") + kModeNames[e],
                           join({(uint16_t)(0x50c0 | cc << 8 | a.field)}, a.ext),
                           clocksOf(row(SINGLE, "Scc", cc ? "Byte -> False" : "Byte -> True").cells[e != DN]) +
                               eaClocks(e));
                }
                // Table 10-14 and 10-15
                static const char* const kBits[] = {"BTST", "BCHG", "BCLR", "BSET"};
                for (int b = 0; b < 4; b++) {
                    const char* n = kBits[b];
                    single(std::string(n) + " Dn " + kModeNames[e],
                           join({(uint16_t)(0x0100 | b << 6 | a.field)}, a.ext),
                           clocksOf(row(BIT_DYNAMIC, n, e == DN ? "Long" : "Byte").cells[e != DN]) + eaClocks(e));
                    const char* bitSize = e != DN ? "Byte" : b == 2 ? "" : "Long"; // BCLR: no size is printed
                    single(std::string(n) + " # " + kModeNames[e],
                           join({(uint16_t)(0x0800 | b << 6 | a.field), 1}, a.ext),
                           cell(row(BIT_STATIC, n, bitSize), DESTINATIONS, e));
                }
            }
            // Table 10-13, memory
            static const char* const kShifts[] = {"ASL, ASR", "LSL, LSR", "ROXL, ROXR", "ROL, ROR"};
            for (int s = 0; s < 4; s++) {
                const Row& r = row(SHIFT, kShifts[s], bwl(size));
                for (int left = 0; left < 2; left++) {
                    if (e == DN) {
                        const uint16_t op = (uint16_t)(0xe001 | 2 << 9 | left << 8 | size << 6 | s << 3);
                        single(kShifts[s], {op}, clocksOf(r.cells[0]));
                        for (uint32_t n : {0, 1, 8, 31, 32, 63}) { // the count in D2
                            m->start.d[2] = n;
                            single(kShifts[s] + (" by " + std::to_string(n)), {(uint16_t)(op | 0x20)},
                                   clocksOf(r.cells[0]));
                        }
                        m->start.d[2] = 4;
                    } else if (size == 1) {
                        single(std::string(kShifts[s]) + " " + kModeNames[e],
                               join({(uint16_t)(0xe0c0 | s << 9 | left << 8 | a.field)}, a.ext),
                               clocksOf(r.cells[1]) + eaClocks(e));
                    }
                }
            }
            // Table 10-23. SFC and DFC are 5: supervisor data
            if (e != DN) {
                const Ea c = at(e, 1, bytes, 1);
                for (int store = 0; store < 2; store++) {
                    single(std::string(store ? "MOVES Rn, " : "MOVES ,Rn ") + kModeNames[e],
                           join({(uint16_t)(0x0e00 | size << 6 | c.field), (uint16_t)(store ? 0x2800 : 0x2000)}, c.ext),
                           cell(row(MOVES, store ? "Rn -> Dest <DFC>" : "Source<SFC> -> Rn", bwl(size)), MOVES_COLUMNS,
                                e));
                }
            }
        }
    }
    // Sources that the loop above leaves out: PC-relative modes, An and immediate data
    for (int size = 0; size < 3; size++) {
        for (Mode e : {PC16, PCINDEX, PCFULL, AN, IMM}) {
            if (e == AN && size == 0) continue;
            const Ea t = at(e, 1, sizeOf(size));
            single(std::string("TST ") + kModeNames[e], join({(uint16_t)(0x4a00 | size << 6 | t.field)}, t.ext),
                   clocksOf(row(SINGLE, "TST", bwl(size)).cells[isPc(e)]) + eaClocks(e));
            if (!isPc(e)) continue;
            const Words data = size == 2 ? Words{0, 4} : Words{4};
            const Ea c = at(e, 1, sizeOf(size), (int)data.size());
            single(std::string("CMPI ") + kModeNames[e],
                   join(join({(uint16_t)(0x0c00 | size << 6 | c.field)}, data), c.ext),
                   cell(row(IMMEDIATE, "CMPI", bwl(size)), DESTINATIONS, e));
        }
    }
    for (Mode e : {PC16, PCINDEX, PCFULL, IMM}) {
        const Ea a = at(e, 1, 1);
        single(std::string("BTST Dn ") + kModeNames[e], join({(uint16_t)(0x0100 | a.field)}, a.ext),
               clocksOf(row(BIT_DYNAMIC, "BTST", "Byte").cells[1]) + eaClocks(e));
        if (e == IMM) continue;
        const Ea b = at(e, 1, 1, 1);
        single(std::string("BTST # ") + kModeNames[e], join({(uint16_t)(0x0800 | b.field), 1}, b.ext),
               cell(row(BIT_STATIC, "BTST", "Byte"), DESTINATIONS, e));
    }
    // Table 10-16: offset 0, width 8; offset 4, width 32 needs five bytes
    static const char* const kFields[] = {"BFTST", "BFEXTU", "BFCHG", "BFEXTS", "BFCLR", "BFFFO", "BFSET", "BFINS"};
    for (int f = 0; f < 8; f++) {
        for (int five = 0; five < 2; five++) {
            for (int i = 0; i < kModes; i++) {
                const Mode e = (Mode)i;
                // A register has no fifth byte, also if the field goes around its end (a choice)
                const Row& r = row(BIT_FIELD, kFields[f], five && e != DN ? "= 5 Bytes" : "< 5 Bytes");
                const bool changes = f == 2 || f == 4 || f == 6 || f == 7;
                if (e == AN || e == POST || e == PRE || e == IMM || (changes && isPc(e))) continue;
                const Ea a = at(e, 1, 4, 1);
                single(std::string(kFields[f]) + (five ? " 5 bytes " : " ") + kModeNames[e],
                       join({(uint16_t)(0xe8c0 | f << 8 | a.field), (uint16_t)(five ? 0x3100 : 0x3008)}, a.ext),
                       cell(r, DESTINATIONS, e));
            }
        }
    }
    // Table 10-20
    for (int i = 0; i < kModes; i++) {
        const Mode e = (Mode)i;
        if (!isMemory(e)) continue;
        if (e != POST && e != PRE) {
            const Ea a = at(e, 1, 4);
            single(std::string("LEA ") + kModeNames[e], join({(uint16_t)(0x47c0 | a.field)}, a.ext),
                   cell(row(LEA_PEA_MOVEM, "LEA"), LEA_COLUMNS, e));
            single(std::string("PEA ") + kModeNames[e], join({(uint16_t)(0x4840 | a.field)}, a.ext),
                   cell(row(LEA_PEA_MOVEM, "PEA"), LEA_COLUMNS, e));
        }
        for (int isLong = 0; isLong < 2; isLong++) {
            for (int mask : {0x0001, 0x0070, 0x00ff}) {
                const int n = mask == 1 ? 1 : mask == 0x70 ? 3 : 8;
                const Ea a = at(e, 1, 4, 1);
                if (e != PRE) {
                    single(std::string("MOVEM Mem->Reg ") + kModeNames[e],
                           join({(uint16_t)(0x4c80 | isLong << 6 | a.field), (uint16_t)mask}, a.ext),
                           cell(row(LEA_PEA_MOVEM, "MOVEM Mem->Reg"), LEA_COLUMNS, e, n));
                }
                if (e != POST && !isPc(e)) {
                    single(std::string("MOVEM Reg->Mem ") + kModeNames[e],
                           join({(uint16_t)(0x4880 | isLong << 6 | a.field), (uint16_t)mask}, a.ext),
                           cell(row(LEA_PEA_MOVEM, "MOVEM Reg->Mem"), LEA_COLUMNS, e, n));
                }
            }
        }
    }
    fillData(0x00040004); // CHK: in bounds
    // Table 10-22, 10-24: with an effective address
    for (int i = 0; i < kModes; i++) {
        const Mode e = (Mode)i;
        if (e == AN) continue;
        const Ea a = at(e, 1, 2), l = at(e, 1, 4);
        const std::string n = kModeNames[e];
        const int add = eaClocks(e), memory = e != DN && e != IMM; // an immediate operand is taken as a register's
        single("CHK.W " + n, join({(uint16_t)(0x4180 | a.field)}, a.ext),
               clocksOf(row(MISCELLANEOUS, "CHK", "Word").cells[memory]) + add);
        single("CHK.L " + n, join({(uint16_t)(0x4100 | l.field)}, l.ext),
               clocksOf(row(MISCELLANEOUS, "CHK", "Long").cells[memory]) + add);
        single("MOVE to CCR " + n, join({(uint16_t)(0x44c0 | a.field)}, a.ext),
               clocksOf(row(MISCELLANEOUS, "MOVE to CCR").cells[memory]) + add);
        if (e == IMM || isPc(e)) continue;
        single("MOVE from CCR " + n, join({(uint16_t)(0x42c0 | a.field)}, a.ext),
               clocksOf(row(MISCELLANEOUS, "MOVE from CCR").cells[memory]) + add);
        single("MOVE from SR " + n, join({(uint16_t)(0x40c0 | a.field)}, a.ext),
               clocksOf(row(STATUS, "MOVE from SR").cells[0]) + add);
    }
    fillData(0x27002700);
    m->start.d[2] = 0x2700;
    for (Mode e : {DN, IND, POST, PRE, D16, INDEX, FULL, ABSW, ABSL, PC16, PCINDEX, PCFULL, MEMORY_INDIRECT}) {
        const Ea a = at(e, e == DN ? 0 : 1, 2);
        single(std::string("MOVE to SR ") + kModeNames[e], join({(uint16_t)(0x46c0 | a.field)}, a.ext),
               clocksOf(row(STATUS, "MOVE to SR").cells[0]) + eaClocks(e));
    }
    m->start.d[2] = 4;
    fillData(0x00040004);
    single("MOVE to SR", {0x46fc, 0x2700}, clocksOf(row(STATUS, "MOVE to SR").cells[0]));
    single("ANDI to SR", {0x027c, 0xffff}, clocksOf(row(STATUS, "ANDI to SR").cells[0]));
    single("EORI to SR", {0x0a7c, 0x0000}, clocksOf(row(STATUS, "EORI to SR").cells[0]));
    single("ORI to SR", {0x007c, 0x0000}, clocksOf(row(STATUS, "ORI to SR").cells[0]));
    // The rest, without an effective address. Table 10-21, 10-24
    static const struct {
        const char* name;
        const char* size;
        Words words;
        int column;
    } kPlain[] = {
        {"ANDI to CCR", "Byte", {0x023c, 0x001f}, 0}, {"EORI to CCR", "Byte", {0x0a3c, 0}, 0},
        {"ORI to CCR", "Byte", {0x003c, 0}, 0},       {"EXG", "Long", {0xc141}, 0},
        {"EXG", "Long", {0xc149}, 0},                 {"EXG", "Long", {0xc189}, 0},
        {"EXT", "Word", {0x4880}, 0},                 {"EXT", "Long", {0x48c0}, 0},
        {"EXTB", "Long", {0x49c0}, 0},                {"LINK", "Word", {0x4e50, 0xfff8}, 0},
        {"LINK", "Long", {0x4808, 0xffff, 0xfff8}, 0}, {"MOVE from USP", "Long", {0x4e68}, 0},
        {"MOVE to USP", "Long", {0x4e60}, 0},         {"NOP", "", {0x4e71}, 0},
        {"PACK", "", {0x8141, 0}, 0},                 {"PACK", "", {0x8149, 0}, 1},
        {"UNPK", "", {0x8181, 0}, 0},                 {"UNPK", "", {0x8189, 0}, 1},
        {"SWAP", "Word", {0x4840}, 0},                {"TRAPF", "", {0x51fc}, 0},
        {"TRAPF", "", {0x51fa, 1}, 0},                {"TRAPF", "", {0x51fb, 1, 2}, 0},
        {"TRAPcc", "", {0x55fc}, 0},                  {"TRAPV", "", {0x4e76}, 0},
        {"UNLK", "", {0x4e5b}, 0},                    {"MOVEC (SFC,DFC,USP,VBR,PCR)", "Long", {0x4e7a, 0x0801}, 3},
        {"MOVEC (SFC,DFC,USP,VBR,PCR)", "Long", {0x4e7b, 0x0800}, 2},
        {"MOVEC (CACR,TC,TTR,BUSCR,URP,SRP)", "Long", {0x4e7a, 0x0806}, 3},
        {"MOVEC (CACR,TC,TTR,BUSCR,URP,SRP)", "Long", {0x4e7b, 0x5806}, 2},
        {"PFLUSH", "", {0xf508}, 0},                  {"PFLUSHN", "", {0xf500}, 0},
        {"PFLUSHAN", "", {0xf510}, 0},                {"PFLUSHA", "", {0xf518}, 0},
        {"RESET", "", {0x4e70}, 0},                   {"STOP", "Word", {0x4e72, 0x2700}, 0},
        {"LPSTOP", "Word", {0xf800, 0x01c0, 0x2700}, 0},
    };
    for (const auto& p : kPlain) {
        m68k::Registers keep = m->start;
        if (p.words[0] == 0x4e5b) m->start.a[3] = kStack - 0x20; // UNLK A3
        if (p.words[0] == 0x4e7b && p.words[1] == 0x0800) m->start.d[0] = 5;
        if (p.words[0] == 0x4e7b && p.words[1] == 0x5806) m->start.d[5] = 0x10000;
        if (p.words[0] == 0x4e7b && p.words[1] == 0x0800) { // D0 to SFC
            single(p.name, {0x4e7b, 0x0000}, clocksOf(row(MISCELLANEOUS, p.name, p.size).cells[p.column]));
        } else {
            const bool lpstop = p.words[0] == 0xf800;
            single(p.name, p.words, clocksOf(row(MISCELLANEOUS, p.name, p.size).cells[p.column]), lpstop);
            if (lpstop) { // 7.8.2.1: one write in CPU space
                check(p.name, "the address of its cycle", (long)m->bus.broadcast[0], (long)0xfffffffeu);
                check(p.name, "the size of its cycle", (long)m->bus.broadcast[1], 2);
                check(p.name, "the data of its cycle", (long)m->bus.broadcast[2], 0x2700);
            }
        }
        m->start = keep;
    }
    static const struct {
        const char* name;
        int op;
        bool byteOnly;
    } kMulti[] = {{"ADDX", 0xd100, false}, {"SUBX", 0x9100, false}, {"ABCD", 0xc100, true}, {"SBCD", 0x8100, true}};
    for (const auto& o : kMulti) {
        for (int size = 0; size < (o.byteOnly ? 1 : 3); size++) {
            const Row& r = row(MULTIPRECISION, o.name, o.byteOnly ? "Byte" : bwl(size));
            single(o.name, {(uint16_t)(o.op | size << 6 | 1)}, clocksOf(r.cells[0]));
            single(std::string(o.name) + " -(Ay),-(Ax)", {(uint16_t)(o.op | size << 6 | 9)}, clocksOf(r.cells[1]));
        }
    }
    for (int size = 0; size < 3; size++) {
        single("CMPM", {(uint16_t)(0xb109 | size << 6)}, clocksOf(row(MULTIPRECISION, "CMPM", bwl(size)).cells[1]));
    }
    single("MOVEQ", {0x7004}, clocksOf(row(IMMEDIATE, "MOVEQ").cells[0]));
    // Table 10-8: the times are those of lines that are not in the cache, eight bus cycles
    const uint32_t a0 = m->start.a[0], a1 = m->start.a[1];
    m->start.a[0] = kFar;
    m->start.a[1] = kFar + 0x100;
    single("MOVE16 (A0)+,(A1)+", {0xf620, 0x9000}, clocksOf(row(MOVE16, "(Ay)+").cells[1]), 8);
    single("MOVE16 (A0)+,(xxx).L", {0xf600, 0, 0x8200}, clocksOf(row(MOVE16, "(Ay)+").cells[2]), 8);
    single("MOVE16 (xxx).L,(A0)+", {0xf608, 0, 0x8200}, clocksOf(row(MOVE16, "(xxx).L").cells[1]), 8);
    single("MOVE16 (A0),(xxx).L", {0xf610, 0, 0x8200}, clocksOf(row(MOVE16, "(Ay)").cells[2]), 8);
    single("MOVE16 (xxx).L,(A0)", {0xf618, 0, 0x8200}, clocksOf(row(MOVE16, "(xxx).L").cells[0]), 8);
    m->start.a[0] = a0;
    m->start.a[1] = a1;
    // The maxima of Table 10-24, whatever is in the cache: of the data cache, with nothing to push
    m->execute({0xf478});
    static const char* const kScopes[] = {"", "L", "P", "A"};
    for (int scope = 1; scope < 4; scope++) {
        for (int push = 0; push < 2; push++) {
            const std::string n = std::string(push ? "CPUSH" : "CINV") + kScopes[scope];
            single(n, {(uint16_t)(0xf441 | push << 5 | scope << 3)}, clocksOf(row(MISCELLANEOUS, n.c_str()).cells[1]));
        }
    }
    m->warm();
}

// Table 10-17 to 10-19. Forward and backward by 32 bytes
void testBranches() {
    const uint16_t kForward = 32, kBackward = (uint16_t)-32;
    for (int ebc = 0; ebc < 2; ebc++) {
        m->control(kCaches | (ebc ? kEbc : 0));
        for (int back = 0; back < 2; back++) {
            const uint16_t d = back ? kBackward : kForward;
            for (int taken = 0; taken < 2; taken++) {
                // EBC on: backward taken and forward not taken are predicted correctly, a choice (README)
                const int c = !ebc ? (back ? BACKWARD_TAKEN : FORWARD_TAKEN) + !taken
                              : back != taken ? MISPREDICTED : taken ? PREDICTED_TAKEN : PREDICTED_NOT_TAKEN;
                const std::string n = std::string(ebc ? "EBC, " : "") + (back ? "backward, " : "forward, ") +
                                      (taken ? "taken" : "not taken");
                m->start.sr = 0x2700; // C = 0: CC is true, CS is not
                const uint16_t cc = taken ? 0x6400 : 0x6500;
                single("Bcc.W " + n, {cc, d}, clocksOf(row(BRANCH, "Bcc").cells[c]));
                single("Bcc.B " + n, {(uint16_t)(cc | (d & 0xff))}, clocksOf(row(BRANCH, "Bcc").cells[c]));
                single("Bcc.L " + n, {(uint16_t)(cc | 0xff), (uint16_t)(back ? 0xffff : 0), d},
                       clocksOf(row(BRANCH, "Bcc").cells[c]));
                m->start.d[0] = taken ? 4 : 0;
                single("DBRA " + n, {0x51c8, d}, clocksOf(row(BRANCH, "DBRA").cells[c]));
                single("DBCS " + n, {0x55c8, d}, clocksOf(row(BRANCH, "DBcc").cells[c]));
                m->start.d[0] = 4;
                if (!taken) continue;
                const int always = ebc ? PREDICTED_TAKEN : c;
                single("BRA " + n, {0x6000, d}, clocksOf(row(BRANCH, "BRA").cells[always]));
                single("BSR " + n, {0x6100, d}, clocksOf(row(BRANCH, "BSR").cells[always]));
                const uint16_t target = (uint16_t)(Machine::kAt + 2 + (back ? -32 : 32));
                m->start.a[1] = target;
                for (int jsr = 0; jsr < 2; jsr++) {
                    const uint16_t op = jsr ? 0x4e80 : 0x4ec0;
                    const char* j = jsr ? "JSR" : "JMP";
                    const Row& rest = row(JUMP, jsr ? "Remaining JSR" : "Remaining JMP");
                    single(std::string(j) + " (d16,PC) " + n, {(uint16_t)(op | 0x3a), d},
                           clocksOf(row(JUMP, jsr ? "JSR (d16,PC)" : "JMP (d16,PC)").cells[always]));
                    single(std::string(j) + " (xxx).W " + n, {(uint16_t)(op | 0x38), target},
                           clocksOf(row(JUMP, jsr ? "JSR xxx.WL" : "JMP xxx.WL").cells[always]));
                    single(std::string(j) + " (xxx).L " + n, {(uint16_t)(op | 0x39), 0, target},
                           clocksOf(row(JUMP, jsr ? "JSR xxx.WL" : "JMP xxx.WL").cells[always]));
                    single(std::string(j) + " (An) " + n, {(uint16_t)(op | 0x11)}, clocksOf(rest.cells[always]));
                    single(std::string(j) + " (d16,An) " + n, {(uint16_t)(op | 0x29), 0}, clocksOf(rest.cells[always]));
                    single(std::string(j) + " (bd,An) " + n, {(uint16_t)(op | 0x31), 0x0160, 0},
                           clocksOf(rest.cells[always]) + eaClocks(FULL));
                }
                resetRegisters();
            }
        }
    }
    m->control(kCaches);
    // Returns: the frame at the SSP
    const uint32_t sp = kStack - 0x40;
    m->bus.put(sp, 4, Machine::kAt + 32);
    m->warm();
    single("RTS", {0x4e75}, clocksOf(row(RETURN, "RTS").cells[0]));
    single("RTD", {0x4e74, 4}, clocksOf(row(RETURN, "RTD").cells[0]));
    m->start.ssp = sp + 2; // the PC of RTR is aligned
    m->bus.put(sp + 2, 2, 0);
    m->bus.put(sp + 4, 4, Machine::kAt + 32);
    m->warm();
    single("RTR", {0x4e77}, clocksOf(row(RETURN, "RTR").cells[0]));
    m->start.ssp = sp;
    m->bus.put(sp, 2, 0x2700);
    m->bus.put(sp + 2, 4, Machine::kAt + 32);
    m->bus.put(sp + 6, 2, 0);
    m->warm();
    single("RTE", {0x4e73}, clocksOf(row(RETURN, "RTE").cells[0]));
    m->bus.put(sp + 6, 2, 0xf000);
    m->warm();
    expected = 14;
    single("RTE, format error", {0x4e73}, clocksOf(row(EXCEPTION, "Format Error").cells[0]));
    expected = 0;
}

// Table 10-26
void testExceptions() {
    const uint16_t sr = m->start.sr;
    expected = 33;
    single("TRAP", {0x4e41}, clocksOf(row(EXCEPTION, "TRAP Instructions").cells[0]));
    expected = 4;
    for (int n = 0; n < 16; n++) {
        expected = 32 + n;
        single("TRAP", {(uint16_t)(0x4e40 | n)}, clocksOf(row(EXCEPTION, "TRAP Instructions").cells[0]));
    }
    expected = 4;
    single("ILLEGAL", {0x4afc}, clocksOf(row(EXCEPTION, "Illegal Instruction").cells[0]));
    single("BKPT", {0x484b}, clocksOf(row(EXCEPTION, "Illegal Instruction").cells[0]));
    expected = 10;
    single("line A", {0xa000}, clocksOf(row(EXCEPTION, "Line A Emulator").cells[0]));
    expected = 11;
    single("line F", {0xf600 | 0x3f, 0}, clocksOf(row(EXCEPTION, "Line F Emulator").cells[0]));
    expected = 7;
    single("TRAPT", {0x50fc}, clocksOf(row(EXCEPTION, "TRAPV, TRAPcc Instructions").cells[0]));
    m->start.sr = 0x2702;
    single("TRAPV", {0x4e76}, clocksOf(row(EXCEPTION, "TRAPV, TRAPcc Instructions").cells[0]));
    m->start.sr = 0;
    expected = 8;
    single("privilege", {0x4e72, 0x2700}, clocksOf(row(EXCEPTION, "Privilege Violation").cells[0]));
    m->start.sr = sr;
    m->start.d[0] = 0xffffffff;
    m->start.d[2] = 0;
    expected = 6;
    for (Mode e : {DN, IND, FULL}) {
        const Ea a = at(e, e == DN ? 0 : 1, 2);
        single(std::string("CHK ") + kModeNames[e], join({(uint16_t)(0x4180 | a.field)}, a.ext),
               clocksOf(row(EXCEPTION, "CHK Instruction").cells[0]) + eaClocks(e));
    }
    expected = 5;
    single("DIVU by zero", {0x80c2}, clocksOf(row(EXCEPTION, "Integer Divide By Zero").cells[0]));
    resetRegisters();
    m->start.a[1] = Machine::kAt + 1;
    expected = 3;
    single("JMP to an odd address", {0x4ed1}, clocksOf(row(EXCEPTION, "Address Error").cells[0]));
    resetRegisters();
    m->start.sr = 0xa700; // the two NOPs of measure() go to the handler, too: here without them
    m->load({kNop});
    m->go(Machine::kAt);
    m->cpu.step();
    m->go(Machine::kAt);
    check("NOP and trace", "clocks", m->cpu.step(),
          clocksOf(row(MISCELLANEOUS, "NOP").cells[0]) + clocksOf(row(EXCEPTION, "Trace").cells[0]));
    check("NOP and trace", "vector", m->vector(), 9);
    // An access error without a bus cycle: a write where a transparent translation register protects it
    m68k::Mmu060Registers protect;
    protect.tc = 0x100;
    protect.dtt0 = 0x0100c024; // $01xxxxxx, copyback, write protected
    if (!m->cpu.setMmu060Registers(protect)) check("DTT0", "accepted", 0, 1);
    resetRegisters();
    m->start.a[1] = 0x01000000 + kFar;
    expected = 2;
    single("MOVE.L D0,(A1), write protected", {0x2280}, clocksOf(row(EXCEPTION, "Bus Error").cells[0]));
    m->cacheMode(1);
    // A bus error on a read: the time of the cycle is in it, as with any other miss (10.3.4)
    for (int waits = 0; waits < 4; waits += 3) {
        m->waits(waits);
        m->start.a[1] = kFar + 0x400;
        m->bus.failAt = kFar + 0x400;
        const std::vector<int> t = m->measure({0x2011}, 1);
        m->bus.failAt = 0;
        check("MOVE.L (A1),D0, bus error", "vector", m->vector(), 2);
        check("MOVE.L (A1),D0, bus error with " + std::to_string(waits) + " wait states", "clocks", t[0],
              clocksOf(row(EXCEPTION, "Bus Error").cells[0]) + 2 + 2 + waits);
    }
    m->waits(0);
    expected = 0;
    resetRegisters();
    m->start.sr = 0x2000;
    const std::vector<int> t = m->measure({kNop, kNop}, 1, 4);
    check("interrupt", "vector", m->vector(), 28);
    check("interrupt", "clocks", t[0], clocksOf(row(EXCEPTION, "Interrupt").cells[0]));
    resetRegisters();
}

// --- Random programs: 10.1 and 10.2

struct Ins {
    Words words;
    std::string name;
    int clocks = 0;
    Class c = EITHER;
    bool memory = false, soepMode = true; // one operand in memory; a mode that test 3 allows
    std::vector<Ea> addresses;
    int a = -1, b = -1; // the inputs of the integer unit
    int result = -1, result2 = -1;
    Writer writer = ANY_OTHER;
    bool bypass = false;         // "a simple move long to register"
    bool longResult = false, storesLong = false, resultOfAgu = false;
};

struct Random {
    uint32_t s;
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    int below(int n) { return (int)(next() % (uint32_t)n); }
};

// D0 to D3 always hold 0, 4, 8 or 12 and are the index registers; D6 and D7 hold anything. A0 to A3 move about in the
// data; A4 and A5 are constant, and A6 points to the pointers
struct Writer060 {
    Random& r;
    uint32_t at;
    Ins i;

    Ea address(int extWords, bool pc) {
        static const Mode kFrom[] = {IND, IND, POST, PRE, D16, INDEX, INDEX, FULL, ABSW, ABSL, MEMORY_INDIRECT, PC16};
        const Mode e = kFrom[r.below(pc ? 12 : 11)];
        // One draw per statement: the order of evaluation of arguments is open
        const int registers = r.below(3) ? 4 : 6;
        const int base = r.below(registers);
        const int xi = r.below(4);
        const int scale = r.below(4);
        const bool isLong = r.below(3) != 0;
        const int disp = 4 * r.below(e == MEMORY_INDIRECT ? 16 : 12);
        return ea(e, base, at + 2 + 2 * (uint32_t)extWords, 4, xi, scale, isLong, disp);
    }
    void use(const Ea& e) {
        i.addresses.push_back(e);
        if (isMemory(e.mode)) i.memory = true;
        if (isPc(e.mode) || e.mode == FULL || e.mode == MEMORY_INDIRECT) i.soepMode = false;
    }
    void op(const char* name, const char* c, int code, const Words& ext, int clocks) {
        i.name = name;
        i.c = classOf(c);
        i.words = join({(uint16_t)code}, ext);
        i.clocks = clocks;
        for (const Ea& e : i.addresses) i.name += std::string(" ") + kModeNames[e.mode];
    }

    Ins make() {
        i = Ins();
        const int x = r.below(4), y = r.below(4), open = 6 + r.below(2);
        switch (r.below(26)) {
        case 0: case 1: { // MOVE.L <mem>,Dn
            const Ea e = address(0, true);
            use(e);
            const char* source = e.mode == MEMORY_INDIRECT ? "(bd,An,Xi*SF)" : kModeNames[e.mode];
            op("MOVE.L ,Dn", "MOVE,Rx", 0x2000 | x << 9 | e.field, e.ext,
               clocksOf(row(MOVE_L, source).cells[0]) + (e.mode == MEMORY_INDIRECT ? 2 : 0));
            i.result = x;
            i.bypass = true;
            i.longResult = true;
            break;
        }
        case 2: case 3: { // MOVEA.L <pointer>,An
            const uint16_t d = (uint16_t)(4 * r.below(16));
            Ea e;
            e.mode = r.below(2) ? D16 : ABSW;
            e.field = e.mode == D16 ? 0x2e : 0x38;
            e.ext = {e.mode == D16 ? d : (uint16_t)(kPointers + d)};
            if (e.mode == D16) e.base = 14;
            use(e);
            op("MOVEA.L <mem>", "MOVEA", 0x2040 | x << 9 | e.field, e.ext,
               clocksOf(row(MOVE_L, kModeNames[e.mode]).cells[1]));
            i.result = 8 + x;
            i.writer = LOAD_OF_AN;
            i.bypass = true;
            break;
        }
        case 4: case 5: { // MOVE.L Dn,<mem>
            // D6 and D7 go where nothing reads them: they may hold no multiple of 4
            const int s = r.below(2) ? y : open;
            const Ea e = s == y ? address(0, false) : ea(D16, 5, at + 2, 4, 0, 0, true, 0x400 + 4 * r.below(16));
            use(e);
            op("MOVE.L Dn,", "MOVE Ry,", 0x2000 | (e.field & 7) << 9 | (e.field & 0x38) << 3 | s, e.ext,
               cell(row(MOVE_L, "Dn"), DESTINATIONS, e.mode));
            i.a = s;
            i.storesLong = true;
            break;
        }
        case 6: { // MOVE.L <mem>,<mem>
            const Ea e = address(0, true), d = address((int)e.ext.size(), false);
            use(e);
            use(d);
            const char* source = e.mode == MEMORY_INDIRECT ? "(bd,An,Xi*SF)" : kModeNames[e.mode];
            op("MOVE.L", "MOVE <mem>y,<mem>x", 0x2000 | (d.field & 7) << 9 | (d.field & 0x38) << 3 | e.field,
               join(e.ext, d.ext),
               cell(row(MOVE_L, source), DESTINATIONS, d.mode) + (e.mode == MEMORY_INDIRECT ? 2 : 0));
            break;
        }
        case 7: // MOVE.L #,Dn
            op("MOVE.L #,Dn", "MOVE,Rx", 0x203c | x << 9, {0, (uint16_t)(4 * r.below(4))},
               clocksOf(row(MOVE_L, "#<data>").cells[0]));
            i.result = x;
            i.writer = OPTIMIZED;
            i.bypass = true;
            i.longResult = true;
            break;
        case 8: // MOVEQ
            op("MOVEQ", "MOVEQ", 0x7000 | x << 9 | 4 * r.below(4), {}, clocksOf(row(IMMEDIATE, "MOVEQ").cells[0]));
            i.result = x;
            i.writer = OPTIMIZED;
            i.longResult = true;
            break;
        case 9: // CLR.L Dn
            op("CLR.L Dn", "CLR", 0x4280 | x, {}, clocksOf(row(CLEAR, "CLR", "Long").cells[0]));
            i.result = x;
            i.writer = OPTIMIZED;
            i.longResult = true;
            break;
        case 10: case 11: { // LEA from a constant register
            const Mode e = r.below(3) == 0 ? ABSW : r.below(2) ? D16 : INDEX;
            const int base = 4 + r.below(2);
            const int scale = r.below(4);
            const bool isLong = r.below(3) != 0;
            const Ea s = ea(e, base, at + 2, 4, y, scale, isLong, 4 * r.below(12));
            i.addresses.push_back(s);
            op("LEA", "LEA", 0x41c0 | x << 9 | s.field, s.ext, cell(row(LEA_PEA_MOVEM, "LEA"), LEA_COLUMNS, e));
            i.result = 8 + x;
            i.writer = OPTIMIZED;
            i.resultOfAgu = true;
            break;
        }
        case 12: case 13: { // AND.L, OR.L, EOR.L, MOVE.L Dx,Dy
            const int k = r.below(4);
            static const char* const kNames[] = {"AND", "OR", "EOR", "MOVE,Rx"};
            const int code = k == 0 ? 0xc080 | x << 9 | y : k == 1 ? 0x8080 | x << 9 | y
                             : k == 2 ? 0xb180 | y << 9 | x : 0x2000 | x << 9 | y;
            op(kNames[k], kNames[k], code, {},
               k == 3 ? clocksOf(row(MOVE_L, "Dn").cells[0]) : clocksOf(row(STANDARD, kNames[k], "Long").cells[1]));
            i.name += " Dy,Dx";
            i.a = y;
            if (k < 3) i.b = x;
            i.result = x;
            if (k == 3) i.bypass = true;
            i.longResult = true;
            break;
        }
        case 14: { // ADD.L, SUB.L, CMP.L Dy,D6 or D7; A0 to A3 as the source, too
            const int k = r.below(3), s = r.below(3) ? y : 8 + y;
            static const char* const kNames[] = {"ADD", "SUB", "CMP"};
            const int code = (k == 0 ? 0xd080 : k == 1 ? 0x9080 : 0xb080) | open << 9 | s;
            op(kNames[k], kNames[k], code, {}, clocksOf(row(STANDARD, kNames[k], "Long").cells[1]));
            i.name += " Ry,Dx";
            i.a = s;
            i.b = open;
            if (k < 2) i.result = open;
            i.longResult = true;
            break;
        }
        case 15: { // ADD.L <mem>,D6 or D7
            const Ea e = address(0, true);
            use(e);
            op("ADD.L ,Dn", "ADD", 0xd080 | open << 9 | e.field, e.ext,
               clocksOf(row(STANDARD, "ADD", "Long").cells[1]) + eaClocks(e.mode));
            i.b = i.result = open;
            i.longResult = true;
            break;
        }
        case 16: { // OR.L Dn,<mem>
            const Ea e = address(0, false);
            use(e);
            op("OR.L Dn,", "OR", 0x8180 | y << 9 | e.field, e.ext,
               clocksOf(row(STANDARD, "OR", "Long").cells[2]) + eaClocks(e.mode));
            i.a = y;
            break;
        }
        case 17: { // TST.L, CLR.L <mem>
            const Ea e = address(0, false);
            use(e);
            if (r.below(2)) {
                op("TST.L", "TST", 0x4a80 | e.field, e.ext,
                   clocksOf(row(SINGLE, "TST", "Long").cells[1]) + eaClocks(e.mode));
            } else {
                op("CLR.L", "CLR", 0x4280 | e.field, e.ext, cell(row(CLEAR, "CLR", "Long"), DESTINATIONS, e.mode));
            }
            break;
        }
        case 18: case 19: { // ADDQ.L, SUBQ.L #4,An
            const bool sub = r.below(2) != 0;
            op(sub ? "SUBQ An" : "ADDQ An", sub ? "SUBQ" : "ADDQ", (sub ? 0x5988 : 0x5888) | x, {},
               clocksOf(row(IMMEDIATE, "ADDQ", "Long").cells[1]));
            i.b = i.result = 8 + x;
            break;
        }
        case 20: // MOVEA.L Am,An
            op("MOVEA.L Am,An", "MOVEA", 0x2048 | x << 9 | y, {}, clocksOf(row(MOVE_L, "An").cells[1]));
            i.a = 8 + y;
            i.result = 8 + x;
            i.bypass = true;
            break;
        case 21: { // ORI.L #4,<mem>: until-last with extension words of the address
            const Mode e = r.below(3) == 0 ? D16 : r.below(2) ? IND : POST;
            const Ea d = ea(e, x, at + 6, 4, 0, 0, true, 4 * r.below(12));
            use(d);
            op("ORI.L #,", e == D16 ? "Remaining ORI" : "ORI,-(Ax)+", 0x0080 | d.field, join({0, 4}, d.ext),
               cell(row(IMMEDIATE, "ORI", "Long"), DESTINATIONS, e));
            break;
        }
        case 22: { // MOVE.W <mem>,D6 or D7
            const Mode mode = r.below(2) ? IND : D16;
            const Ea e = ea(mode, x, at + 2, 2, 0, 0, true, 4 * r.below(12));
            use(e);
            op("MOVE.W ,Dn", "MOVE,Rx", 0x3000 | open << 9 | e.field, e.ext,
               clocksOf(row(MOVE_BW, kModeNames[e.mode]).cells[0]));
            i.result = open;
            break;
        }
        case 23: // Scc
            op("SEQ Dn", "Scc", 0x57c0 | open, {}, clocksOf(row(SINGLE, "Scc", "Byte -> True").cells[0]));
            i.result = open;
            break;
        case 24: { // pOEP-only
            const int k = r.below(4);
            if (k == 0) op("SWAP", "SWAP", 0x4840 | open, {}, clocksOf(row(MISCELLANEOUS, "SWAP").cells[0]));
            if (k == 1) op("MULU.W", "MULU.W", 0xc0c0 | open << 9 | y, {},
                           clocksOf(row(STANDARD, "MULU", "Word").cells[1]));
            if (k == 2) op("ADDX.L", "ADDX", 0xd180 | open << 9 | y, {},
                           clocksOf(row(MULTIPRECISION, "ADDX", "Long").cells[0]));
            if (k == 3) op("NOP", "NOP", kNop, {}, clocksOf(row(MISCELLANEOUS, "NOP").cells[0]));
            if (k < 3) i.result = open;
            break;
        }
        default: { // LSR.L #1, NOT.L, ADDI.L of D6 or D7
            const int k = r.below(3);
            if (k == 0) op("LSR.L #1", "LSR", 0xe288 | open, {}, clocksOf(row(SHIFT, "LSL, LSR", "Long").cells[0]));
            if (k == 1) op("NOT.L", "NOT", 0x4680 | open, {}, clocksOf(row(SINGLE, "NOT", "Long").cells[0]));
            if (k == 2) op("ADDI.L", "ADDI,Dx", 0x0680 | open, {0, 4},
                           clocksOf(row(IMMEDIATE, "ADDI", "Long").cells[0]));
            i.b = i.result = open;
            i.longResult = true;
        }
        }
        return i;
    }
};

// The dispatch tests 2 to 6 (10-2 to 10-9)
bool pairs(const Ins& p, const Ins& s) {
    bool test2 = false;
    for (const Pair& d : DISPATCH) {
        if (d.primary == p.c && d.secondary == s.c) test2 = d.successful;
    }
    if (!test2 || !s.soepMode || (p.memory && s.memory)) return false;
    for (const Ea& e : s.addresses) {
        for (int g : {e.base, e.index}) {
            if (g < 0) continue;
            if (g == p.result || g == p.result2) return false;
            for (const Ea& q : p.addresses) {
                if (g == q.update) return false;
            }
        }
    }
    if (p.result < 0) return true;
    if (p.resultOfAgu || (s.a != p.result && s.b != p.result)) return true;
    return p.bypass || (s.storesLong && p.longResult);
}

// Possible stalls: bit n is n clocks
typedef unsigned Stalls;
Stalls both(Stalls a, Stalls b) { // the longer one of the two
    Stalls s = 0;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            if (a >> i & b >> j & 1) s |= 1u << std::max(i, j);
        }
    }
    return s;
}
std::string text(Stalls s) {
    std::string t;
    for (int i = 0; i < 4; i++) {
        if (s >> i & 1) t += (t.empty() ? "" : " or ") + std::to_string(i);
    }
    return t;
}
int stallOf(Writer w, Use u) {
    for (const Stall& s : STALLS) {
        if (s.writer == w && s.use == u) return s.clocks;
    }
    return -1;
}

struct Changes { // what the last dispatch has changed
    bool changed[16][3];
    Changes() { clear(); }
    void clear() { memset(changed, 0, sizeof changed); }
    void add(const Ins& i) {
        for (const Ea& e : i.addresses) {
            if (e.update >= 0) changed[e.update][OPTIMIZED] = true;
        }
        if (i.result >= 0) changed[i.result][i.writer] = true;
    }
    Stalls stall(const Ins& i) const {
        Stalls all = 1;
        for (const Ea& e : i.addresses) {
            for (int k = 0; k < 2; k++) {
                const int g = k ? e.index : e.base;
                if (g < 0) continue;
                Stalls one = 0;
                for (int w = 0; w < 3; w++) {
                    if (!changed[g][w]) continue;
                    int n = stallOf((Writer)w, k ? (e.slow ? INDEX_OTHER : INDEX_L_1_4) : BASE);
                    if (n < 0) n = e.slow ? 3 : 1; // not in the manual: LOAD_OF_AN and an index
                    one |= 1u << n;
                }
                if (one) all = both(all, one);
            }
        }
        return all;
    }
};

long pairsSeen = 0, stallsSeen = 0;

// Whether the clocks follow the rules. Says where not
bool follows(const std::vector<Ins>& p, const std::vector<int>& t, bool ess, std::string& why) {
    Changes c;
    for (size_t i = 0; i < p.size(); i++) {
        const Stalls s = c.stall(p[i]);
        const int first = t[i] < p[i].clocks ? -1 : t[i] - p[i].clocks;
        if (first < 0 || first > 3 || !(s >> first & 1)) {
            why = "instruction " + std::to_string(i) + " takes " + std::to_string(t[i]) + ", want " +
                  std::to_string(p[i].clocks) + " and a stall of " + text(s);
            return false;
        }
        stallsSeen += first > 0;
        const bool pair = ess && i + 1 < p.size() && pairs(p[i], p[i + 1]);
        Changes next;
        next.add(p[i]);
        if (pair) {
            // Beside the first, the second takes only what its stall is longer
            const Stalls own = c.stall(p[i + 1]);
            Stalls second = 0;
            for (int n = 0; n < 4; n++) {
                if (own >> n & 1) second |= 1u << std::max(0, n - first);
            }
            const bool beside = t[i + 1] >= 0 && t[i + 1] < 4 && (second >> t[i + 1] & 1);
            if (!beside) {
                why = "instruction " + std::to_string(i + 1) + " beside the one before it takes " +
                      std::to_string(t[i + 1]) + ", want " + text(second);
                return false;
            }
            pairsSeen++;
            next.add(p[++i]);
        }
        c = next;
    }
    return true;
}

void describe(const std::vector<Ins>& p, const std::vector<int>& t) {
    for (size_t i = 0; i < p.size(); i++) {
        printf("      %2d: %2d (%d) %s:", (int)i, i < t.size() ? t[i] : -1, p[i].clocks, p[i].name.c_str());
        for (uint16_t w : p[i].words) printf(" %04x", w);
        printf("\n");
    }
}

void testRandom(int count, uint32_t seed) {
    int shown = 0;
    m->cacheMode(1);
    for (uint32_t a = kData; a < kDataEnd; a += 4) m->bus.put(a, 4, a >> 2 & 12);
    for (uint32_t i = 0; i < 64; i++) m->bus.put(kPointers + 4 * i, 4, kData + 0x200 + 16 * (i & 15));
    m->warm();
    for (int n = 0; n < count; n++) {
        Random r = {(seed + (uint32_t)n) * 2654435761u | 1};
        for (int i = 0; i < 10; i++) r.next();
        const bool ess = n & 1;
        m->superscalar(ess);
        std::vector<Ins> p;
        Words w;
        const int length = 2 + r.below(12);
        for (int i = 0; i < length; i++) {
            Writer060 writer = {r, Machine::kAt + 2 * (uint32_t)w.size(), Ins()};
            p.push_back(writer.make());
            w = join(w, p.back().words);
        }
        const std::vector<int> t = m->measure(w, length);
        const std::string name = "program " + std::to_string(seed + (uint32_t)n) + (ess ? ", ESS" : "");
        check(name, "bus cycles with hits", m->bus.calls, 0);
        std::string why;
        checks++;
        if (!follows(p, t, ess, why)) {
            failures++;
            if (shown++ < 12) {
                printf("  %s: %s\n", name.c_str(), why.c_str());
                describe(p, t);
            }
        }
        // saveState() changes nothing
        m->begin();
        m68k::CpuState s;
        uint32_t end = 0; // where run() stops: after the last instruction that takes clocks
        for (int i = 0; i < length; i++) {
            m->cpu.saveState(s);
            check(name, "clocks with saveState()", m->cpu.step(), t[(size_t)i]);
            if (t[(size_t)i]) end = m->cpu.pc();
        }
        // Neither does setCycles()
        m->begin();
        for (int i = 0; i < length; i++) {
            const uint64_t cycles = r.next();
            m->cpu.setCycles(cycles);
            check(name, "clocks with setCycles()", m->cpu.step(), t[(size_t)i]);
            check(name, "cycles() after setCycles()", m->cpu.cycles() == cycles + (uint64_t)t[(size_t)i], 1);
        }
        // After setRegisters() nothing is left of what ran before: no pair and no stall with it
        {
            const int cut = r.below(length);
            const std::vector<Ins> rest(p.begin() + cut, p.end());
            m68k::Registers at;
            m->begin();
            for (int i = 0; i < cut; i++) m->cpu.step();
            m->cpu.getRegisters(at);
            m->cpu.setRegisters(at);
            std::vector<int> after;
            for (int i = cut; i < length; i++) after.push_back(m->cpu.step());
            std::string where;
            const bool good = follows(rest, after, ess, where);
            check(name + ", from " + std::to_string(cut) + ", " + where, "clocks after setRegisters()", good, 1);
        }
        // run() takes the same
        m->begin();
        int64_t sum = 0;
        for (int x : t) sum += x;
        check(name, "clocks of run() as with step()", m->cpu.run(sum) == sum, 1);
        check(name, "where run() stops", m->cpu.pc(), end);
        if (n % 16 > 1) continue;
        // After loadState() the clocks depend only on the state: not on what ran before. The caches are empty then, so
        // the data goes to memory with each write
        m->cacheMode(0);
        m->warm();
        const int cut = r.below(length);
        std::vector<int> before;
        static uint8_t copy[kDataEnd - kData];
        m->begin();
        for (int i = 0; i < cut; i++) m->cpu.step();
        m->cpu.saveState(s);
        memcpy(copy, m->bus.m + kData, sizeof copy);
        const uint64_t cycles = s.cycles;
        for (int pass = 0; pass < 5; pass++) {
            if (pass == 1) m->begin(); // after two NOPs, or after the end of the program
            if (pass > 2) s.cycles = pass == 3 ? cycles + 1000 : m->cpu.cycles() + 1000; // the counter does not matter
            memcpy(m->bus.m + kData, copy, sizeof copy);
            if (!m->cpu.loadState(s)) check(name, "loadState()", 0, 1);
            std::vector<int> after;
            for (int i = cut; i < length; i++) after.push_back(m->cpu.step());
            if (pass == 0) before = after;
            check(name, pass < 3 ? "clocks after loadState()" : "clocks after loadState(), another counter",
                  after == before, 1);
        }
        m->cacheMode(1);
        m->warm();
    }
    printf("  %ld pairs, %ld stalls\n", pairsSeen, stallsSeen);
    check("random programs", "pairs", pairsSeen > count / 2, 1);
    check("random programs", "stalls", stallsSeen > count / 20, 1);
    m->superscalar(false);
}

// An address register as the index, after each kind of change (10.2, 3.), with and without an instruction between them
void testIndexes() {
    m->cacheMode(1);
    fillData(0);
    m->bus.put(kPointers, 4, 8);
    m->warm();
    static const struct {
        const char* name;
        Words words;
        Writer writer;
        bool memory;
        int clocks;
        int index; // the register that it changes
        const char* kind;
        int base; // that it uses for an address, or -1
    } kWriters[] = {
        {"MOVEA.L (A6),A3", {0x2656}, LOAD_OF_AN, true, 1, 11, "MOVEA", 14},
        {"LEA (8).W,A3", {0x47f8, 8}, OPTIMIZED, false, 1, 11, "LEA", -1},
        {"TST.L (A3)+", {0x4a9b}, OPTIMIZED, true, 1, 11, "TST", 11},
        {"TST.L -(A3)", {0x4aa3}, OPTIMIZED, true, 1, 11, "TST", 11},
        {"MOVEA.L #8,A3", {0x267c, 0, 8}, OPTIMIZED, false, 1, 11, "MOVEA", -1},
        {"ADDQ.L #4,A3", {0x588b}, ANY_OTHER, false, 1, 11, "ADDQ", -1},
        // "any op (An)+, any op -(An)"
        {"ADDX.L -(A3),-(A5)", {0xdb8b}, OPTIMIZED, true, 2, 11, "ADDX", 11},
        {"CMPM.L (A3)+,(A5)+", {0xbb8b}, OPTIMIZED, true, 2, 11, "CMPM", 11},
        {"MOVEM.L (A3)+,D0", {0x4cdb, 1}, OPTIMIZED, true, 1, 11, "MOVEM", 11},
        // The result is in the extension word
        {"MOVEM.L (A6),A3", {0x4cd6, 0x0800}, ANY_OTHER, true, 1, 11, "MOVEM", 14},
        {"MULU.L D1,D3", {0x4c01, 0x3000}, ANY_OTHER, false, 2, 3, "MULU.L", -1},
        {"BFEXTU D1{0:32},D3", {0xe9c1, 0x3000}, ANY_OTHER, false, 6, 3, "BFEXTU", -1},
        {"MOVEC VBR,D3", {0x4e7a, 0x3801}, ANY_OTHER, false, 11, 3, "MOVEC", -1},
    };
    for (const auto& o : kWriters) {
        for (int k = 0; k < 32; k++) {
            const int scale = k & 3, between = k >> 3 & 1;
            const bool isLong = k >> 2 & 1, ess = k >> 4 & 1;
            Ins writer, other, user;
            writer.name = o.name;
            writer.words = o.words;
            writer.clocks = o.clocks;
            writer.memory = o.memory;
            writer.c = classOf(o.kind);
            writer.result = o.index;
            writer.writer = o.writer;
            if (o.base >= 0) writer.addresses.push_back(ea(IND, o.base - 8, 0));
            other.name = "ADD.L D1,D2";
            other.words = {0xd481};
            other.clocks = 1;
            other.a = 1;
            other.b = other.result = 2;
            other.c = classOf("ADD");
            user.c = classOf("MOVE,Rx");
            user.name = "MOVE.L (0,A4,Xi),D0";
            user.clocks = 1;
            user.memory = true;
            user.addresses.push_back(ea(INDEX, 4, 0, 4, o.index, scale, isLong));
            user.words = join({(uint16_t)(0x2000 | user.addresses[0].field)}, user.addresses[0].ext);
            user.result = 0;
            std::vector<Ins> p = {writer};
            if (between) p.push_back(other);
            p.push_back(user);
            Words w;
            for (const Ins& i : p) w = join(w, i.words);
            m->start.a[3] = 8;
            m->superscalar(ess);
            const std::vector<int> t = m->measure(w, (int)p.size());
            std::string why;
            const std::string name = std::string(o.name) + (between ? ", ADD.L" : "") + ", index" +
                                     (isLong ? ".L*" : ".W*") + std::to_string(1 << scale) + (ess ? ", ESS: " : ": ");
            if (!follows(p, t, ess, why)) check(name + why, "clocks", 0, 1);
            checks++;
        }
    }
    m->superscalar(false);
    resetRegisters();
}

// Bcc and the instruction after it with ESS (note 1 of Table 10-2). Only one that is not taken, and forward or
// predicted so, lets another one go beside it; none goes beside the one before it
void testBranchPairs() {
    m->superscalar(true);
    for (int ebc = 0; ebc < 2; ebc++) {
        m->control(kCaches | (ebc ? kEbc : 0));
        for (int back = 0; back < 2; back++) {
            for (int taken = 0; taken < 3; taken++) { // 2: BRA
                const uint16_t op = taken == 2 ? 0x6000 : taken ? 0x6400 : 0x6500, d = back ? 0xffe0 : 32;
                Words w = {0xd481, op, d}; // ADD.L D1,D2; Bcc; and an ADD.L D1,D3 on both ways
                w.push_back(0xd681);
                m->load(w);
                m->bus.put(Machine::kAt + 4 + (back ? (uint32_t)-32 : 32u), 2, 0xd681);
                int t[3] = {0, 0, 0};
                for (int pass = 0; pass < 2; pass++) {
                    m->begin();
                    if (back) { // it is on the way: begin() does not go there
                        m->go(Machine::kAt);
                    }
                    for (int& x : t) x = m->cpu.step();
                }
                const int c = !ebc ? (back ? BACKWARD_TAKEN : FORWARD_TAKEN) + !taken
                              : taken == 2 ? PREDICTED_TAKEN
                              : back != taken ? MISPREDICTED : taken ? PREDICTED_TAKEN : PREDICTED_NOT_TAKEN;
                const std::string n = std::string(taken == 2 ? "BRA" : "Bcc") + (ebc ? ", EBC" : "") +
                                      (back ? ", backward" : ", forward") + (taken ? ", taken" : ", not taken");
                check(n, "clocks after ADD.L", t[1], clocksOf(row(BRANCH, taken == 2 ? "BRA" : "Bcc").cells[c]));
                check(n, "clocks of the next ADD.L", t[2], back || taken ? 1 : 0);
            }
        }
    }
    m->control(kCaches);
    m->superscalar(false);
}

// --- All operation words: the time does not depend on the number of a register, on the count or the data of a quick
// instruction, or on which of the conditions it is. So one that differs from a word that single() has measured only in
// these takes the same clocks. For the others there is only a bound

uint16_t kindOf(uint16_t op) {
    const int line = op >> 12, mode = op >> 3 & 7;
    const uint16_t low = mode < 7 ? 0xfff8 : 0xffff, high = 0xf1ff;
    switch (line) {
    case 0: return (uint16_t)(op & low & (op & 0x100 ? high : 0xffff));
    case 1: case 2: case 3: return (uint16_t)(op & low & ((op >> 6 & 7) < 7 ? high : 0xffff));
    case 4:
        if (op & 0x100) return (uint16_t)(op & low & ((op & 0xfff8) == 0x49c0 ? 0xffff : high)); // EXTB; LEA, CHK
        return (op & 0xfff0) == 0x4e40 || (op & 0xfff8) == 0x4e70 ? op : (uint16_t)(op & low);
    case 5:
        if ((op & 0xc0) != 0xc0) return (uint16_t)(op & low & high); // ADDQ, SUBQ
        if (mode == 1) return (uint16_t)((op & 0xf00) == 0x100 ? op & low : (op & 0xf1f8) | 0x400); // DBRA, DBcc
        if (mode == 7 && (op & 7) >= 2) return (op & 0xf00) == 0x100 ? op : (uint16_t)((op & 0xf1ff) | 0x400); // TRAPcc
        return (uint16_t)(op & 0xf1ff & low); // Scc: with the condition codes 0, the even ones are true
    case 6: {
        const int d = op & 0xff;
        const uint16_t condition = (op & 0xf00) < 0x200 ? op & 0xff00 : 0x6400 | (op & 0x100);
        return (uint16_t)(condition | (d == 0 || d == 0xff || (d & 1) ? d : d < 0x80 ? 0x20 : 0xe0));
    }
    case 7: return op & 0x100 ? op : 0x7000;
    case 8: case 9: case 11: case 12: case 13: return (uint16_t)(op & low & high);
    case 14: return (op & 0xc0) == 0xc0 ? (uint16_t)(op & low) : (uint16_t)(op & 0xf1f8);
    default: return op;
    }
}

void testOpwords() {
    long measured = 0, bounded = 0;
    fillData(0x00040004);
    m->control(kCaches);
    for (uint32_t i = 0; i < 0x10000; i++) {
        const uint16_t op = (uint16_t)i;
        const Known& k = known[kindOf(op)];
        if (k.set && k.op == op) continue;
        resetRegisters();
        m->start.a[6] = kData + 0x300;
        if (k.set) m->start = k.start;
        const int line = op >> 12, mode = op >> 3 & 7, reg = op & 7, was = k.op & 7;
        Words w = {op, 0, 0, 0, 0, 0};
        char name[16];
        snprintf(name, sizeof name, "%04x", op);
        if (!k.set) { // legal or not: with extension words 0
            const int t = m->measure(w, 1)[0];
            // CINV and CPUSH take their maxima, by the scope
            static const char* const kCache[2][4] = {{"", "CINVL", "CINVP", "CINVA"},
                                                      {"", "CPUSHL", "CPUSHP", "CPUSHA"}};
            const int scope = (op & 0xff00) == 0xf400 ? op >> 3 & 3 : 0;
            if (scope) {
                check(name, "clocks", t, clocksOf(row(MISCELLANEOUS, kCache[op >> 5 & 1][scope]).cells[1]));
            } else if (!check(name, "a sane number of clocks", t >= 1 && t <= 120, 1)) {
                printf("    got %d\n", t);
            }
            bounded++;
        } else {
            w = k.words;
            w[0] = op;
            m->start.a[6] = kData + 0x300; // no pointer: these are the modes without memory indirection
            if ((op & 0xf0f8) == 0x50c8) m->start.d[reg] = k.start.d[was]; // the counter of DBcc
            int want = k.want;
            // JMP, JSR and UNLK need their register's value
            const bool jump = (op & 0xff80) == 0x4e80 && mode < 7, unlk = (op & 0xfff8) == 0x4e58;
            if (jump || unlk) {
                const uint32_t value = k.start.a[was];
                if (reg == 7) m->start.ssp = value;
                else m->start.a[reg] = value;
                // The target is no multiple of 4: JSR with A7 pushes to a misaligned address
                if (jump && reg == 7 && !(op & 0x40)) want += MISALIGNED_WRITE;
            }
            // Note 1 of Table 10-9: the same register in ADDA, SUBA and CMPA (Ay)+,An or -(Ay),An
            if ((line == 9 || line == 11 || line == 13) && (op & 0xc0) == 0xc0 && (mode == 3 || mode == 4)) {
                want += (reg == (op >> 9 & 7)) - (was == (k.op >> 9 & 7));
            }
            const int t = m->measure(w, 1)[0];
            check(name, "clocks as with other registers", t, want);
            check(name, "vector", m->vector(), 0);
            measured++;
        }
        fillData(0x00040004); // TAS and CAS write to memory also with the caches on
    }
    printf("  %ld operation words with the time of a row, %ld with a bound\n", measured, bounded);
    check("operation words", "with the time of a row", measured > 30000, 1);
    resetRegisters();
}

// What an instruction leaves for the next one ends with loadState(), setRegisters() and reset(): the first instruction
// after them takes the same after ADDQ.L #4,A1, which stalls it, after a write that is still in the store buffer, and
// after NOPs
void testLeftovers() {
    static const char* const kNames[] = {"loadState()", "setRegisters()", "reset()"};
    for (int how = 0; how < 3; how++) {
        for (int ess = 0; ess < 2; ess++) {
            int t[3];
            for (int before = 0; before < 3; before++) {
                const uint16_t first = before == 0 ? kNop : before == 1 ? 0x5889 : 0x2480; // MOVE.L D0,(A2)
                m->waits(3);
                m->control(kCaches);
                m->cacheMode(3);
                m->superscalar(ess != 0);
                m->load({first, 0x2011, kNop}); // MOVE.L (A1),D0
                m->start.a[1] = kFar - (before == 1 ? 4 : 0);
                m->start.a[2] = kFar + 0x100;
                m68k::CpuState s;
                m68k::Registers at;
                m->begin();
                m->cpu.step();
                m->cpu.saveState(s);
                m->cpu.getRegisters(at);
                if (how == 0) {
                    s.cycles = 100000;
                    if (!m->cpu.loadState(s)) check(kNames[how], "accepted", 0, 1);
                } else if (how == 1) {
                    m->execute({}); // the instruction cache is empty in each case
                    m->begin();
                    m->cpu.step();
                    m->cpu.setRegisters(at);
                } else {
                    m->bus.put(kCode, 2, 0x2011);
                    m->execute({});
                    m->begin();
                    m->cpu.step();
                    m->cpu.reset();
                    m->control(kCaches);
                    m->cacheMode(3);
                    m->superscalar(ess != 0);
                }
                t[before] = m->cpu.step();
                m->bus.put(kCode, 2, kNop);
            }
            const std::string n = std::string(kNames[how]) + (ess ? ", ESS" : "");
            check(n, "clocks after ADDQ.L #4,A1 as after NOP", t[1], t[0]);
            check(n, "clocks after a write as after NOP", t[2], t[0]);
            resetRegisters();
        }
    }
    m->superscalar(false);
    m->waits(0);
    m->control(kCaches);
    m->cacheMode(1);
    m->warm();
}

// Table 10-26: from the end of RSTI to the first instruction, with the two reads
void testReset() {
    const uint64_t from = m->cpu.cycles();
    m->cpu.reset();
    const int want = clocksOf(row(EXCEPTION, "CPU Reset").cells[0]);
    check("reset()", "clocks as in Table 10-26", m->cpu.cycles() - from == (uint64_t)want, 1);
    m->control(kCaches);
    m->cacheMode(1);
    m68k::ControlRegisters c;
    m->cpu.getControlRegisters(c);
    c.sfc = c.dfc = 5;
    if (!m->cpu.setControlRegisters(c)) check("SFC", "accepted", 0, 1);
    m->warm();
}

// The examples of 10-8 to 10-10
void testExamples() {
    static const struct {
        const char* name;
        Words words;
        int first, second; // clocks with ESS
    } kExamples[] = {
        {"add.l #<data>,a0; mov.l (a0),d0", {0xd1fc, 0, 4, 0x2010}, 1, 1 + 2},
        {"add.l d1,d0; lea (a1,d0.l),a0", {0xd081, 0x41f1, 0x0800}, 1, 1 + 2},
        {"asl.l &k,d0; add.l d0,d1", {0xe580, 0xd280}, 1, 1},
        {"add.l <ea>,d1; sub.l d0,d1", {0xd291, 0x9280}, 1, 1},
        {"mov.l <ea>,d0; add.l d0,d1", {0x2011, 0xd280}, 1, 0},
        {"<op>.l,Dx; mov.l Dx,<mem>", {0xd081, 0x2280}, 1, 0},
        {"muls.l #<data>,d0; mov.l (a0,d0.l*4),d1", {0x4c3c, 0x0800, 0, 4, 0x2230, 0x0c00}, 2 + 1, 1 + 2},
    };
    for (int ess = 0; ess < 2; ess++) {
        m->superscalar(ess != 0);
        for (const auto& e : kExamples) {
            const std::vector<int> t = m->measure(e.words, 2);
            check(e.name, "first", t[0], e.first);
            check(e.name, ess ? "second, ESS" : "second", t[1], ess ? e.second : std::max(e.second, 1));
        }
    }
    m->superscalar(false);
}

// --- The FPU: Tables 10-4 and 10-25, the exceptions of 10-26

enum Format { FL, FS, FX, FP_PACKED, FW, FD, FB }; // the codes of the source specifier
const int kFormatSize[] = {4, 4, 12, 12, 2, 8, 1};

void resetFpu(uint32_t fpcr = 0) {
    m68k::M68060FpuRegisters f;
    memset(&f, 0, sizeof f);
    for (m68k::FpuExtended& x : f.fp) {
        x.signExp = 0x3fff; // 1.5
        x.mant = 0xc000000000000000u;
    }
    f.fp[4].signExp = 0x3fff + 1000; // too large and too small for single precision
    f.fp[5].signExp = 0x3fff - 1000;
    f.fpcr = fpcr;
    if (!m->fpu.setRegisters(f)) check("FPU", "registers accepted", 0, 1);
}

uint32_t fpcr = 0; // for fpu()
int trapped;       // the vector that the last fpu() has come to, or 0

// The clocks of w (count instructions) and a NOP, which waits for the end of the FPU's work, less those of the NOP: so
// it does not matter which of the steps has the clocks. If an exception is due, there is no NOP
int fpu(const Words& w, int count = 1) {
    int sum = 0;
    if (m->fpu.pendingException()) m->execute({0xf327}); // FSAVE -(A7) takes it away
    m->load(join(w, {kNop}));
    for (int pass = 0; pass < 2; pass++) {
        resetFpu(fpcr);
        m->begin();
        m->bus.calls = 0;
        sum = 0;
        for (int i = 0; i < count; i++) sum += m->cpu.step();
        trapped = m->vector();
        if (!trapped) sum += m->cpu.step() - clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
        // The handler must be in the instruction cache, too
        for (int i = 0; i < 2 && !pass; i++) m->cpu.step();
    }
    return sum;
}

void fpSingle(const std::string& name, const Words& w, int want, int count = 1) {
    const int got = fpu(w, count);
    char text[80] = "";
    for (size_t i = 0; i < w.size() && i < 8; i++) snprintf(text + 5 * i, 6, " %04x", w[i]);
    check(name + text, "clocks", got, want);
    check(name + text, "bus cycles with hits", m->bus.calls, 0);
    check(name + text, "vector", trapped, expected);
}

// 2 in a format, at an address
void putTwo(Format f, uint32_t a) {
    static const uint8_t kTwo[7][12] = {{0, 0, 0, 2}, {0x40}, {0x40, 0, 0, 0, 0x80}, {0}, {0, 2}, {0x40}, {2}};
    for (int i = 0; i < kFormatSize[f]; i++) m->bus.put(a + (uint32_t)i, 1, kTwo[f][i]);
}
// The FPU's operand at kAt. D1, the index, is 8, so that a double-precision operand is aligned in each mode
Ea fpAt(Mode mode, Format f) {
    Ea e = at(mode, 1, 4, 1);
    if (mode == PCINDEX) e.ext[0] = (uint16_t)(e.ext[0] - 4);
    if (mode == IMM) {
        e.ext = f == FL ? Words{0, 2} : f == FS ? Words{0x4000, 0} : f == FD ? Words{0x4000, 0, 0, 0} : Words{2};
    }
    return e;
}
uint32_t addressOf(Mode mode, Format f) {
    const uint32_t a1 = m->start.a[1];
    switch (mode) {
    case PRE: return a1 - (uint32_t)kFormatSize[f];
    case D16: return a1 + 0x20;
    case INDEX: case FULL: return a1 + 0x28;
    case ABSW: case ABSL: case PC16: return kData + 0x220;
    case PCINDEX: return kNear;
    case PCFULL: return kData + 0x228;
    case MEMORY_INDIRECT: return m->bus.get(kPointers + 0x20, 4);
    default: return a1;
    }
}

void testFpuTimes() {
    static const struct {
        const char* row;
        int opmode;
    } kOps[] = {
        {"FABS", 0x18}, {"FDABS", 0x5c}, {"FSABS", 0x58}, {"FADD", 0x22}, {"FDADD", 0x66}, {"FSADD", 0x62},
        {"FCMP", 0x38}, {"FDIV", 0x20}, {"FDDIV", 0x64}, {"FSDIV", 0x60}, {"FMOVE ,FPx", 0x00},
        {"FDMOVE ,FPx", 0x44}, {"FSMOVE ,FPx", 0x40}, {"FINT", 0x01}, {"FINTRZ", 0x03}, {"FSGLDIV", 0x24},
        {"FSGLMUL", 0x27}, {"FMUL", 0x23}, {"FDMUL", 0x67}, {"FSMUL", 0x63}, {"FNEG", 0x1a}, {"FDNEG", 0x5e},
        {"FSNEG", 0x5a}, {"FSUB", 0x28}, {"FDSUB", 0x6c}, {"FSSUB", 0x68}, {"FTST", 0x3a}, {"FSQRT", 0x04},
        {"FSSQRT", 0x41}, {"FDSQRT", 0x45},
    };
    for (const auto& o : kOps) { // FP1 to FP0
        fpSingle(std::string(o.row) + " FPn", {0xf200, (uint16_t)(1 << 10 | o.opmode)},
                 clocksOf(row(FPU, o.row).cells[0]));
    }
    for (Format f : {FL, FS, FX, FW, FD, FB}) {
        const int integer = f == FL || f == FW || f == FB ? 3 : 0, extended = f == FX ? 2 : 0;
        const std::string format = std::string(1, "LSXPWDB"[f]);
        for (int i = 0; i < kModes; i++) {
            const Mode e = (Mode)i;
            if (e == AN || (e == DN && (f == FX || f == FD)) || (e == IMM && f == FX)) continue;
            m->start.d[1] = 8;
            m->start.d[3] = f == FS ? 0x40000000 : 2;
            const Ea a = fpAt(e, f);
            if (isMemory(e)) {
                m->bus.put(kPointers + 0x20, 4, kData + 0x280);
                putTwo(f, addressOf(e, f));
                m->warm();
            }
            const int add = integer + extended + (e == IMM && f == FD ? 1 : 0);
            for (const auto& o : kOps) {
                fpSingle(std::string(o.row) + "." + format + " " + kModeNames[e],
                         join({(uint16_t)(0xf200 | a.field), (uint16_t)(0x4000 | f << 10 | o.opmode)}, a.ext),
                         cell(row(FPU, o.row), FPU_COLUMNS, e) + add);
            }
            if (e == IMM || isPc(e)) continue;
            // Note 2 of the format is for the "external operand": also for a destination
            fpSingle("FMOVE." + format + " FP0, " + kModeNames[e],
                     join({(uint16_t)(0xf200 | a.field), (uint16_t)(0x6000 | f << 10)}, a.ext),
                     cell(row(FPU, "FMOVE FPy,"), FPU_COLUMNS, e) + add);
        }
    }
    // Control registers: without the 3 clocks of a long word
    for (int i = 0; i < kModes; i++) {
        const Mode e = (Mode)i;
        if (e == AN) continue;
        m->start.d[1] = 8;
        m->start.d[3] = 0;
        Ea a = fpAt(e, FL);
        if (e == IMM) a.ext = {0, 0};
        if (isMemory(e)) {
            m->bus.put(kPointers + 0x20, 4, kData + 0x280);
            m->bus.put(addressOf(e, FL), 4, 0);
            m->warm();
        }
        for (int store = 0; store < 2; store++) {
            if (store && (e == IMM || isPc(e))) continue;
            const char* name = store ? "FMOVE FPCR," : "FMOVE ,FPCR";
            const int want = cell(row(FPU, name), FPU_COLUMNS, e);
            const Words w = join({(uint16_t)(0xf200 | a.field), (uint16_t)(store ? 0xb000 : 0x9000)}, a.ext);
            fpSingle(std::string(name) + " " + kModeNames[e], w, want);
        }
    }
    // FMOVEM. Of control registers, FSAVE and FRESTORE the table has only (An)
    for (int i = 0; i < kModes; i++) {
        const Mode e = (Mode)i;
        if (!isMemory(e)) continue;
        m->start.d[1] = 8;
        const Ea a = fpAt(e, FX);
        for (uint32_t x = kData; x < kDataEnd; x += 12) putTwo(FX, x); // any value will do
        m->bus.put(kPointers + 0x20, 4, kData + 0x280);
        m->warm();
        for (int mask : {0x01, 0x70, 0xff}) {
            const int n = mask == 1 ? 1 : mask == 0x70 ? 3 : 8;
            if (e != PRE) {
                fpSingle(std::string("FMOVEM ,FPx ") + kModeNames[e],
                         join({(uint16_t)(0xf200 | a.field), (uint16_t)(0xd000 | mask)}, a.ext),
                         cell(row(FPU, "FMOVEM ,FPx"), FPU_COLUMNS, e, n));
            }
            if (e != POST && !isPc(e)) {
                fpSingle(std::string("FMOVEM FPy, ") + kModeNames[e],
                         join({(uint16_t)(0xf200 | a.field), (uint16_t)((e == PRE ? 0xe000 : 0xf000) | mask)}, a.ext),
                         cell(row(FPU, "FMOVEM FPy,"), FPU_COLUMNS, e, n));
            }
        }
    }
    resetRegisters();
    fillData(0); // zero is good for FPCR and FPSR, and a NULL frame
    for (int list : {0x1800, 0x1c00}) {
        fpSingle("FMOVEM ,FPxR", {0xf211, (uint16_t)(0x8000 | list)}, clocksOf(row(FPU, "FMOVEM ,FPxR").cells[2]));
        fpSingle("FMOVEM FPxR,", {0xf211, (uint16_t)(0xa000 | list)}, clocksOf(row(FPU, "FMOVEM FPxR,").cells[2]));
        fillData(0);
    }
    // The other modes, with the time of (An). FMOVEM of FPCR and FPSR; a NULL frame
    static const struct {
        Mode mode;
        bool load, store;
    } kFrameModes[] = {{POST, true, false}, {PRE, false, true}, {D16, true, true},  {INDEX, true, true},
                       {FULL, true, true},  {ABSW, true, true}, {ABSL, true, true}, {PC16, true, false}};
    for (const auto& x : kFrameModes) {
        const Ea list = at(x.mode, 1, 4, 1), frame = at(x.mode, 1, 4);
        const std::string n = kModeNames[x.mode];
        if (x.load) {
            fpSingle("FMOVEM ,FPxR " + n, join({(uint16_t)(0xf200 | list.field), 0x9800}, list.ext),
                     clocksOf(row(FPU, "FMOVEM ,FPxR").cells[2]));
            fpSingle("FRESTORE " + n, join({(uint16_t)(0xf340 | frame.field)}, frame.ext),
                     clocksOf(row(FPU, "FRESTORE").cells[2]));
        }
        if (x.store) {
            fpSingle("FMOVEM FPxR, " + n, join({(uint16_t)(0xf200 | list.field), 0xb800}, list.ext),
                     clocksOf(row(FPU, "FMOVEM FPxR,").cells[2]));
            fpSingle("FSAVE " + n, join({(uint16_t)(0xf300 | frame.field)}, frame.ext),
                     clocksOf(row(FPU, "FSAVE").cells[2]));
        }
        fillData(0);
    }
    fpSingle("FRESTORE (A1)", {0xf351}, clocksOf(row(FPU, "FRESTORE").cells[2]));
    fpSingle("FSAVE (A1)", {0xf311}, clocksOf(row(FPU, "FSAVE").cells[2]));

    // FBT and FBF; FBcc as Bcc with EBC (a choice). FNOP is FBF to the next instruction
    for (int ebc = 0; ebc < 2; ebc++) {
        m->control(kCaches | (ebc ? kEbc : 0));
        for (int back = 0; back < 2; back++) {
            for (int taken = 0; taken < 2; taken++) {
                const int c = !ebc ? (back ? BACKWARD_TAKEN : FORWARD_TAKEN) + !taken
                              : back != taken ? MISPREDICTED : taken ? PREDICTED_TAKEN : PREDICTED_NOT_TAKEN;
                const uint16_t d = back ? 0xffe0 : 32;
                const std::string n = std::string(ebc ? "FBcc, EBC" : "FBcc") + (back ? ", backward" : ", forward") +
                                      (taken ? ", taken" : ", not taken");
                const uint16_t op = taken ? 0xf28f : 0xf280;
                fpSingle(n, {op, d}, clocksOf(row(BRANCH, "FBcc").cells[c]));
                fpSingle(n, {(uint16_t)(op | 0x40), (uint16_t)(back ? 0xffff : 0), d},
                         clocksOf(row(BRANCH, "FBcc").cells[c]));
            }
        }
    }
    m->control(kCaches);
    fpSingle("FNOP", {0xf280, 0}, clocksOf(row(BRANCH, "FBcc").cells[FORWARD_NOT_TAKEN]));

    // Operands of 64 bits are aligned at a multiple of 8, those of 96 bits at a multiple of 4 (10.2, 5.)
    for (uint32_t offset = 0; offset < 16; offset += 2) {
        for (Format f : {FS, FD, FX}) {
            const uint32_t boundary = f == FD ? 8 : 4;
            m->start.a[1] = kData + 0x100 + offset;
            putTwo(f, m->start.a[1]);
            m->warm();
            const std::string n = std::string(1, "LSXPWDB"[f]) + " at " + std::to_string(offset);
            const int base = f == FX ? 2 : 0, mis = offset % boundary != 0;
            fpSingle("FMOVE ,FP0 " + n, {0xf211, (uint16_t)(0x4000 | f << 10)},
                     clocksOf(row(FPU, "FMOVE ,FPx").cells[2]) + base + (mis ? MISALIGNED_READ : 0));
            fpSingle("FMOVE FP0, " + n, {0xf211, (uint16_t)(0x6000 | f << 10)},
                     clocksOf(row(FPU, "FMOVE FPy,").cells[2]) + base + (mis ? MISALIGNED_WRITE : 0));
        }
    }
    // FMOVEM of control and FP registers, FSAVE and FRESTORE move long words and numbers of 96 bits: aligned at each
    // multiple of 4, two registers also where a double-precision operand would not be
    fillData(0);
    for (uint32_t offset = 0; offset < 16; offset += 4) {
        m->start.a[1] = kData + 0x100 + offset;
        const std::string n = " at " + std::to_string(offset);
        for (uint16_t list : {0x1800, 0x1400, 0x0c00, 0x1c00}) {
            fpSingle("FMOVEM ,FPxR" + n, {0xf211, (uint16_t)(0x8000 | list)},
                     clocksOf(row(FPU, "FMOVEM ,FPxR").cells[2]));
            fpSingle("FMOVEM FPxR," + n, {0xf211, (uint16_t)(0xa000 | list)},
                     clocksOf(row(FPU, "FMOVEM FPxR,").cells[2]));
            fillData(0);
        }
        fpSingle("FRESTORE" + n, {0xf351}, clocksOf(row(FPU, "FRESTORE").cells[2]));
        fpSingle("FMOVEM ,FPx" + n, {0xf211, 0xd0c0}, cell(row(FPU, "FMOVEM ,FPx"), FPU_COLUMNS, IND, 2));
        fpSingle("FMOVEM FPy," + n, {0xf211, 0xf0c0}, cell(row(FPU, "FMOVEM FPy,"), FPU_COLUMNS, IND, 2));
        fpSingle("FSAVE" + n, {0xf311}, clocksOf(row(FPU, "FSAVE").cells[2]));
        fillData(0);
    }
    // Elsewhere each register of FMOVEM is one misaligned operand, and a frame of FSAVE and FRESTORE is one (choices)
    for (uint32_t offset : {2, 6, 14}) {
        m->start.a[1] = kData + 0x100 + offset;
        const std::string n = " at " + std::to_string(offset);
        for (int mask : {0x80, 0xe0}) {
            const int count = mask == 0x80 ? 1 : 3;
            fpSingle("FMOVEM ,FPx" + n, {0xf211, (uint16_t)(0xd000 | mask)},
                     cell(row(FPU, "FMOVEM ,FPx"), FPU_COLUMNS, IND, count) + count * MISALIGNED_READ);
            fpSingle("FMOVEM FPy," + n, {0xf211, (uint16_t)(0xf000 | mask)},
                     cell(row(FPU, "FMOVEM FPy,"), FPU_COLUMNS, IND, count) + count * MISALIGNED_WRITE);
        }
        fillData(0);
        for (uint16_t list : {0x1800, 0x1400, 0x0c00, 0x1c00}) {
            const int count = list == 0x1c00 ? 3 : 2;
            fpSingle("FMOVEM ,FPxR" + n, {0xf211, (uint16_t)(0x8000 | list)},
                     clocksOf(row(FPU, "FMOVEM ,FPxR").cells[2]) + count * MISALIGNED_READ);
            fpSingle("FMOVEM FPxR," + n, {0xf211, (uint16_t)(0xa000 | list)},
                     clocksOf(row(FPU, "FMOVEM FPxR,").cells[2]) + count * MISALIGNED_WRITE);
            fillData(0);
        }
        fpSingle("FRESTORE" + n, {0xf351}, clocksOf(row(FPU, "FRESTORE").cells[2]) + MISALIGNED_READ);
        fpSingle("FSAVE" + n, {0xf311}, clocksOf(row(FPU, "FSAVE").cells[2]) + MISALIGNED_WRITE);
        fillData(0);
    }
    // FPIAR is the only control register that An can be an operand of: the time is taken as that of Dn
    fpSingle("FMOVE A2,FPIAR", {0xf20a, 0x8400}, clocksOf(row(FPU, "FMOVE ,FPCR").cells[1]));
    fpSingle("FMOVE FPIAR,A2", {0xf20a, 0xa400}, clocksOf(row(FPU, "FMOVE FPCR,").cells[1]));
    resetRegisters();
}

// 10-8: the integer unit goes on beside an FP instruction of several clocks. The next FP instruction waits for its end
void testFpuOverlap() {
    fillData(0);
    static const struct {
        const char* row;
        int opmode;
    } kLong[] = {{"FADD", 0x22}, {"FDIV", 0x20}, {"FSQRT", 0x04}};
    const uint16_t move = 2 << 10 | 3 << 7; // FMOVE.X FP2,FP3
    for (const auto& o : kLong) {
        const int time = clocksOf(row(FPU, o.row).cells[0]), next = clocksOf(row(FPU, "FMOVE ,FPx").cells[0]);
        const Words first = {0xf200, (uint16_t)(1 << 10 | o.opmode)};
        for (int n : {0, 1, 2, 5, 36, 80}) {
            for (int load = 0; load < 2; load++) { // ADD.L D1,D2 or MOVE.L (A1),D2
                Words w = first;
                for (int i = 0; i < n; i++) w.push_back(load ? 0x2411 : 0xd481);
                const std::string name =
                    std::string(o.row) + " and " + std::to_string(n) + (load ? " MOVE.L" : " ADD.L") + ", ";
                // The first one takes the OEP for one clock
                fpSingle(name + "NOP", w, std::max(time, 1 + n), 1 + n);
                fpSingle(name + "FMOVE", join(w, {0xf200, move}), std::max(time, 1 + n) + next, 2 + n);
                fpSingle(name + "FNOP", join(w, {0xf280, 0}),
                         std::max(time, 1 + n) + clocksOf(row(BRANCH, "FBcc").cells[FORWARD_NOT_TAKEN]), 2 + n);
            }
        }
    }
    // By the same note, FDIV from these sources is pOEP-only or not; and FMOVE to memory and Dn
    static const struct {
        const char* name;
        Words words;
        int time;
        bool beside;
    } kSources[] = {
        {"FDIV.S (A1),FP0", {0xf211, 0x4420}, 37, true},
        {"FDIV.S D3,FP0", {0xf203, 0x4420}, 39, false},
        {"FDIV.S #2,FP0", {0xf23c, 0x4420, 0x4000, 0}, 38, false},
        {"FDIV.X (A1),FP0", {0xf211, 0x4820}, 37 + 2, false},
        {"FMOVE.L FP0,(A2)", {0xf212, 0x6000}, 1 + 3, false},
        {"FMOVE.L FP0,D3", {0xf203, 0x6000}, 3 + 3, false},
    };
    m->start.d[3] = 0x40000000;
    putTwo(FX, m->start.a[1]); // its first long word is 2 in single precision, too
    m->warm();
    for (const auto& o : kSources) {
        for (int n : {0, 1, 5, 80}) {
            const Words w = join(o.words, Words((size_t)n, 0xd481));
            fpSingle(std::string(o.name) + " and " + std::to_string(n) + " ADD.L", w,
                     o.beside ? std::max(o.time, 1 + n) : o.time + n, 1 + n);
        }
    }
    // Pairs with ESS: an FP instruction lets an integer instruction go beside it, but not with Dn, immediate data
    // or an extended-precision operand in memory as its source (note 1 of Table 10-4)
    m->superscalar(true);
    putTwo(FX, m->start.a[1]);
    m->warm();
    static const struct {
        const char* name;
        Words words;
        int second;
    } kPairs[] = {
        {"FMOVE.S (A1),FP0; ADD.L D1,D2", {0xf211, 0x4400, 0xd481}, 0},
        {"FMOVE.D (A1),FP0; ADD.L D1,D2", {0xf211, 0x5400, 0xd481}, 0},
        {"FMOVE.S (A1),FP0; MOVE.L (A2),D2", {0xf211, 0x4400, 0x2412}, 1},
        {"FMOVE.X (A1),FP0; ADD.L D1,D2", {0xf211, 0x4800, 0xd481}, 1},
        {"FMOVE.X FP1,FP0; ADD.L D1,D2", {0xf200, 0x0400, 0xd481}, 0},
        {"FMOVE.S D3,FP0; ADD.L D1,D2", {0xf203, 0x4400, 0xd481}, 1},
        {"FMOVE.S #2,FP0; ADD.L D1,D2", {0xf23c, 0x4400, 0x4000, 0, 0xd481}, 1},
        {"FTST.S (A1); ADD.L D1,D2", {0xf211, 0x443a, 0xd481}, 0},
        {"FMOVE.S FP0,(A1); ADD.L D1,D2", {0xf211, 0x6400, 0xd481}, 0},
        {"FMOVE.S FP0,D3; ADD.L D1,D2", {0xf203, 0x6400, 0xd481}, 0},
        {"FMOVE.S FP0,(A1); MOVE.L (A2),D2", {0xf211, 0x6400, 0x2412}, 1},
        {"FNOP; ADD.L D1,D2", {0xf280, 0, 0xd481}, 1},
        {"FMOVE.S (A1),FP0; SWAP D2", {0xf211, 0x4400, 0x4842}, 1},
    };
    for (const auto& x : kPairs) {
        resetFpu();
        check(x.name, "clocks of the second", m->measure(x.words, 2)[1], x.second);
    }
    // An integer instruction before it, which no FP instruction goes beside
    resetFpu();
    check("ADD.L D1,D2; FMOVE.S (A1),FP0", "clocks of the second", m->measure({0xd481, 0xf211, 0x4400}, 2)[1],
          clocksOf(row(FPU, "FMOVE ,FPx").cells[2]));
    m->superscalar(false);
    resetRegisters();
}

void testFpuExceptions() {
    fillData(0);
    for (uint32_t v = 48; v < 56; v++) m->bus.put(kHandlers + 16 * v, 2, 0xf327); // FSAVE -(A7), for fpu()
    // Before the next FP instruction, whose time in the OEP is in that of the exception. FP0 is 1.5
    static const struct {
        const char* row;
        int vector;
        uint32_t enable;
        Words words;
        int time; // of the instruction with the exception
    } kPre[] = {
        // FDIV.L D2,FP0 with D2 = 0; FMOVE.X FP2,FP3
        {"FP Divide By Zero", 50, 0x400, {0xf202, 0x4020, 0xf200, 0x0980}, 39 + 3},
        // FSQRT.L D1,FP0 with D1 = -1
        {"FP Operand Error", 52, 0x2000, {0xf201, 0x4004, 0xf200, 0x0980}, 70 + 3},
        // FDIV.L D3,FP0 with D3 = 7
        {"FP Inexact Result", 49, 0x200, {0xf203, 0x4020, 0xf200, 0x0980}, 39 + 3},
        // FADD.S D4,FP0 with a signaling NAN
        {"FP Signaling NAN", 54, 0x4000, {0xf204, 0x4422, 0xf200, 0x0980}, 5},
        // FSMOVE.X FP4,FP0 and FP5,FP0
        {"FP Overflow", 53, 0x1000, {0xf200, 0x1040, 0xf200, 0x0980}, 1},
        {"FP Underflow", 51, 0x800, {0xf200, 0x1440, 0xf200, 0x0980}, 1},
        // FADD.D (A1),FP0 with a denormalized number
        {"FP Unimplemented Data Type", 55, 0, {0xf211, 0x5422, 0xf200, 0x0980}, 3},
    };
    m->start.d[1] = 0xffffffff;
    m->start.d[2] = 0;
    m->start.d[3] = 7;
    m->start.d[4] = 0x7fa00000;
    m->bus.put(m->start.a[1], 4, 0);
    m->bus.put(m->start.a[1] + 4, 4, 1);
    m->warm();
    for (const auto& x : kPre) {
        fpcr = x.enable;
        expected = x.vector;
        fpSingle(std::string(x.row) + ", before the next one", x.words,
                 x.time + clocksOf(row(EXCEPTION, x.row).cells[0]), 2);
    }
    // After the instruction itself: FMOVE to memory. Note 4: with its time less 1
    m->start.d[1] = 4;
    fpcr = 0x200; // FMOVE.L FP0,(A1): 1.5 is not exact
    expected = 49;
    fpSingle("FP Inexact Result, after FMOVE.L FP0,(A1)", {0xf211, 0x6000},
             clocksOf(row(EXCEPTION, "FP Inexact Result").cells[0]) + clocksOf(row(FPU, "FMOVE FPy,").cells[2]) + 3 -
                 1);
    // FMOVE.S FP4,(A1) and FP5,(A1)
    const int store = clocksOf(row(FPU, "FMOVE FPy,").cells[2]);
    fpcr = 0x1000;
    expected = 53;
    fpSingle("FP Overflow, after FMOVE.S FP4,(A1)", {0xf211, 0x6600},
             clocksOf(row(EXCEPTION, "FP Overflow").cells[0]) + store - 1);
    fpcr = 0x800;
    expected = 51;
    fpSingle("FP Underflow, after FMOVE.S FP5,(A1)", {0xf211, 0x6680},
             clocksOf(row(EXCEPTION, "FP Underflow").cells[0]) + store - 1);
    fpcr = 0x8000; // BSUN: FBGT with a NAN in FPSR, which FTST.S of a quiet NAN sets
    m->start.d[4] = 0x7fc00000;
    expected = 48;
    fpSingle("FP Branch on Unordered Condition", {0xf204, 0x443a, 0xf292, 32},
             clocksOf(row(FPU, "FTST").cells[1]) +
                 clocksOf(row(EXCEPTION, "FP Branch on Unordered Condition").cells[0]),
             2);
    fpcr = 0;
    expected = 60;
    fpSingle("Unimplemented EA, FMOVEM.X (A1),D1", {0xf211, 0xd810},
             clocksOf(row(EXCEPTION, "Unimplemented EA").cells[0]));
    expected = 11;
    fpSingle("Nonsupported FP, FSIN", {0xf200, 0x000e}, clocksOf(row(EXCEPTION, "Nonsupported FP").cells[0]));
    for (uint32_t v = 48; v < 56; v++) m->bus.put(kHandlers + 16 * v, 2, kNop);
    m->execute({}); // the instruction cache does not see put()
    expected = 0;
    resetRegisters();
}

void testFpu() {
    resetFpu();
    m->load({0xf200, 0x0418}); // FABS.X FP1,FP0
    m->begin();
    m->cpu.step();
    if (!check("FPU", "a core with FP instructions", m->vector(), 0)) return;
    testFpuTimes();
    testFpuOverlap();
    testFpuExceptions();
}

// --- 10.3, and misaligned operands

// A read that misses, two ADD.L, and an operand that hits: the operand waits for the end of the line fill, with one or
// two instructions at a time, and also if it is misaligned. The clocks after the first read are the x + y + z of the
// line, of which one may be a part of the last instruction, and those of that instruction
void testLineFill() {
    m->cacheMode(1);
    m->control(kCaches);
    static const struct {
        const char* name;
        uint16_t op;
        uint32_t offset;
        int own;
    } kLast[] = {
        {"MOVE.L (A2),D2", 0x2412, 0, 1},
        {"MOVE.L (A2),D2, misaligned", 0x2412, 2, 1 + MISALIGNED_READ},
        {"MOVE.L (A2),D2, misaligned over two lines", 0x2412, 14, 1 + MISALIGNED_READ},
        {"MOVE.L D0,(A2)", 0x2480, 0, 1},
        {"MOVE.L D0,(A2), misaligned", 0x2480, 2, 1 + MISALIGNED_WRITE},
    };
    for (int waits = 0; waits < 4; waits += 3) {
        m->waits(waits);
        for (int ess = 0; ess < 2; ess++) {
            for (int adds = 0; adds < 3; adds++) {
                for (const auto& last : kLast) {
                    Words w = {0x2011}; // MOVE.L (A1),D0
                    for (int i = 0; i < adds; i++) w.push_back((uint16_t)(0xd681 + 0x200 * i)); // ADD.L D1,D3 and D4
                    w.push_back(last.op);
                    m->superscalar(ess != 0);
                    m->load(w);
                    int sum = 0;
                    for (int pass = 0; pass < 2; pass++) {
                        m->execute({0xf478});
                        m->execute({0x4ab8, (uint16_t)kData, 0x4ab8, (uint16_t)(kData + 16)}); // both lines of (A2)
                        m->start.a[1] = kFar + 0x100 * (uint32_t)pass;
                        m->start.a[2] = kData + last.offset;
                        m->begin();
                        m->cpu.step();
                        sum = 0;
                        for (int i = 0; i <= adds; i++) sum += m->cpu.step();
                    }
                    const int rest = std::max(3 * (1 + waits), adds);
                    const std::string name = std::string(last.name) + " during a line fill, " + std::to_string(adds) +
                                             " ADD.L, " + std::to_string(waits) + " wait states" + (ess ? ", ESS" : "");
                    if (!check(name, "waits", sum == rest + last.own || sum == rest + last.own - 1, 1)) {
                        printf("    got %d, want %d or %d\n", sum, rest + last.own - 1, rest + last.own);
                    }
                }
            }
        }
    }
    m->superscalar(false);
    m->waits(0);
    resetRegisters();
    m->warm();
}

// Every instruction with a memory operand waits for the end of a line fill, whatever it does with the operand and
// whichever pipeline runs it, and does not go beside the instruction whose operand has missed. Which words have such an
// operand: those that use the bus after the data cache has been emptied, with their own words in the instruction cache.
// They run after TST.L (xxx).L, which hits or misses, and which changes no register; the difference is the wait

// Runs one instruction, CINVA DC or CINVL DC,(A0), outside the program: that stays in the instruction cache
void invalidate(uint16_t op, uint32_t a0) {
    const m68k::Registers old = m->start;
    m->bus.put(0x1800, 2, op);
    for (uint32_t i = 1; i < 16; i++) m->bus.put(0x1800 + 2 * i, 2, kNop);
    m->start.sr = 0x2700;
    m->start.a[0] = a0;
    m->go(0x1800);
    m->cpu.step();
    m->start = old;
}

const uint32_t kMiss = kFar + 0x400;

// False if the instruction has no memory operand, or takes an exception
bool waitsForFill(const std::string& name, const Words& w, bool isFpu) {
    const int rest = 3 * (1 + 3); // x + y + z with 3 wait states
    const uint32_t at = Machine::kAt - 6;
    m->superscalar(false);
    m->load(w);
    m->bus.put(at, 2, 0x4ab9); // TST.L (xxx).L
    m->bus.put(at + 2, 4, kMiss);
    int own = 0;
    // 0: fills the instruction cache. 1: with an empty data cache. 2: with hits. 3, 4: the TST misses; 4 with ESS
    for (int pass = 0; pass < 5; pass++) {
        if (pass == 1) invalidate(0xf458, 0);
        if (pass >= 3) invalidate(0xf448, kMiss);
        if (pass == 4) m->superscalar(true);
        if (isFpu) {
            if (m->fpu.pendingException()) m->execute({0xf327});
            resetFpu();
        }
        m->go(at - 4);
        for (int i = 0; i < 3; i++) m->cpu.step();
        m->bus.calls = 0;
        const int t = m->cpu.step();
        if (m->vector()) return false;
        if (pass == 0) m->cpu.step();
        if (pass == 1 && !m->bus.calls) return false;
        if (pass == 2) own = t;
        if (pass >= 3 && !check(name + (pass == 4 ? ", ESS" : ""), "waits for a line fill",
                                t == own + rest || t == own + rest - 1, 1)) {
            printf("    got %d, want %d or %d\n", t, own + rest - 1, own + rest);
        }
    }
    return true;
}

void restoreData(uint32_t v) {
    for (uint32_t i = 2; i < 64; i++) m->bus.put(4 * i, 4, kHandlers + 16 * i); // (0).W is an operand, too
    m->bus.put(kMiss, 4, 4);
    fillData(v);
    m->bus.written = false;
}

void testFillOpwords() {
    long count = 0, fpuCount = 0;
    m->cacheMode(1);
    m->control(kCaches);
    m->waits(3);
    resetRegisters();
    restoreData(0x00040004);
    for (uint32_t i = 0; i < 0x10000; i++) {
        const uint16_t op = (uint16_t)i;
        const Known& k = known[kindOf(op)];
        // No operand: the bus cycles of LPSTOP, and those of CINV and CPUSH, which fetch the instructions again
        if (op == 0xf800 || (op & 0xff00) == 0xf400) continue;
        resetRegisters();
        Words w = {op, 0, 0, 0, 0, 0};
        if (k.set) {
            m->start = k.start;
            w = k.words;
            w[0] = op;
            const int reg = op & 7, was = k.op & 7;
            if (((op & 0xff80) == 0x4e80 && (op >> 3 & 7) < 7) || (op & 0xfff8) == 0x4e58) { // JMP, JSR, UNLK
                if (reg == 7) m->start.ssp = k.start.a[was];
                else m->start.a[reg] = k.start.a[was];
            }
        }
        m->start.a[6] = kData + 0x300;
        char name[16];
        snprintf(name, sizeof name, "%04x", op);
        count += waitsForFill(name, w, false);
        if (m->bus.written) {
            resetRegisters();
            restoreData(0x00040004);
        }
    }
    resetRegisters();
    restoreData(0xc0c0c0c0); // a normalized number in each format
    static const uint16_t kFpu[] = {
        0x4000, 0x4400, 0x4800, 0x5000, 0x5400, 0x5800, // FMOVE.<fmt> <ea>,FP0
        0x4422, 0x5420, 0x4438, 0x5404,                 // FADD.S, FDIV.D, FCMP.S, FSQRT.D
        0x6000, 0x6400, 0x6800, 0x7000, 0x7400, 0x7800, // FMOVE.<fmt> FP0,<ea>
        0xd0c0, 0xf0c0, 0xe003, 0x9000, 0xb000, 0x9c00, // FMOVEM, FMOVE of control registers
    };
    for (uint16_t op = 0xf210; op < 0xf23c; op++) {
        for (uint16_t command : kFpu) {
            resetRegisters();
            for (int r = 0; r < 7; r++) m->start.a[r] = kData + 0x200 + 0x20 * (uint32_t)r;
            char name[16];
            snprintf(name, sizeof name, "%04x %04x", op, command);
            fpuCount += waitsForFill(name, {op, command, 0, 0, 0, 0}, true);
            if (m->bus.written) {
                resetRegisters();
                restoreData(0xc0c0c0c0);
            }
        }
    }
    printf("  %ld operation words and %ld FP instructions with a memory operand after a miss\n", count, fpuCount);
    check("operation words", "with a memory operand", count > 25000, 1);
    if (m->fpu.pendingException()) m->execute({0xf327});
    resetFpu();
    m->superscalar(false);
    m->waits(0);
    resetRegisters();
    restoreData(0x00040004);
}

// --- Which address registers an operation word uses for an address: a decoder written from the PRM, for the stalls

struct Uses {
    int stall[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // of each An after an instruction that has changed it: 10.2, 3.
    int index = 0;                           // the position of an extension word with an index, or 0
    void base(int r) { stall[r] = std::max(stall[r], 2); }
};

// An effective address with its extension words from w[at] on. Returns the position after them
size_t useEa(Uses& u, const Words& w, size_t at, int mode, int reg, bool isLong) {
    if (mode >= 2 && mode <= 5) u.base(reg);
    if (mode == 5 || (mode == 7 && (reg == 0 || reg == 2))) return at + 1;
    if (mode == 7 && reg == 1) return at + 2;
    if (mode == 7 && reg == 4) return at + (isLong ? 2 : 1);
    if (mode != 6 && !(mode == 7 && reg == 3)) return at;
    const uint16_t x = at < w.size() ? w[at] : 0;
    const bool full = x & 0x100;
    u.index = (int)at;
    if (mode == 6 && !(full && (x & 0x80))) u.base(reg);
    if ((x & 0x8000) && !(full && (x & 0x40))) {
        const int scale = x >> 9 & 3, xi = x >> 12 & 7;
        u.stall[xi] = std::max(u.stall[xi], !(x & 0x800) || scale == 1 || scale == 3 ? 3 : 2);
    }
    if (!full) return at + 1;
    static const int kWords[] = {0, 0, 1, 2};
    return at + 1 + (size_t)(kWords[x >> 4 & 3] + kWords[x & 3]);
}

// The words of instructions that take an exception do not matter here
Uses usesOf(const Words& w) {
    Uses u;
    const uint16_t op = w[0];
    const int mode = op >> 3 & 7, reg = op & 7, size = op >> 6 & 3, other = op >> 9 & 7;
    const auto operand = [&](size_t at) { useEa(u, w, at, mode, reg, false); };
    switch (op >> 12) {
    case 0:
        if (op & 0x100) operand(1);                                              // bit operations with Dn
        else if (other == 4 || other == 7 || size == 3) operand(2);              // with an immediate; MOVES; CAS
        else operand(size == 2 ? 3 : 2);                                         // ORI to CMPI
        break;
    case 1: case 2: case 3: // MOVE
        useEa(u, w, useEa(u, w, 1, mode, reg, op >> 12 == 2), size | (op >> 6 & 4), other, false);
        break;
    case 4:
        if ((op & 0xfff8) == 0x4e50 || (op & 0xfff8) == 0x4808) u.base(7);       // LINK
        else if ((op & 0xfff8) == 0x4e58) u.base(reg);                           // UNLK: the new SP is An
        else if (op == 0x4e73 || op == 0x4e74 || op == 0x4e75 || op == 0x4e77) u.base(7); // RTE, RTD, RTS, RTR
        else if ((op & 0xffc0) == 0x4e40) break;                                 // TRAP, MOVE USP, NOP, RESET, ...
        else if ((op & 0xfb80) == 0x4880 && mode >= 2) operand(2);               // MOVEM
        else if ((op & 0xff80) == 0x4c00) operand(2);                            // MULx.L, DIVx.L
        else {
            operand(1);
            if (((op & 0xffc0) == 0x4840 && mode >= 2) || (op & 0xffc0) == 0x4e80) u.base(7); // PEA, JSR
        }
        break;
    case 5:
        if (size != 3 || (mode != 1 && !(mode == 7 && reg >= 2))) operand(1);    // not DBcc, TRAPcc
        break;
    case 6:
        if ((op & 0xf00) == 0x100) u.base(7); // BSR
        break;
    case 7: break;
    case 14:
        if (size == 3) operand(op & 0x800 ? 2 : 1); // bit fields; shifts in memory
        break;
    case 15:
        if ((op & 0xffc0) == 0xf200) { // FP: only with an operand in memory, or a register list
            if ((w[1] >> 13) == 2 || (w[1] >> 13) >= 3) operand(2);
            if ((w[1] & 0xfc00) == 0x5c00) u = Uses(); // FMOVECR
        } else if ((op & 0xff80) == 0xf300) {
            operand(1); // FSAVE, FRESTORE
        } else if ((op & 0xff00) == 0xf400) {
            if (mode % 4 == 1 || mode % 4 == 2) u.base(reg); // CINV and CPUSH of a line or a page
        } else if ((op & 0xfff0) == 0xf500 || (op & 0xffb8) == 0xf588) {
            u.base(reg); // PFLUSHN, PFLUSH; PLPAW, PLPAR
        } else if ((op & 0xffe0) == 0xf600) {
            u.base(reg); // MOVE16 with an absolute address
        } else if ((op & 0xfff8) == 0xf620) {
            u.base(reg), u.base(w[1] >> 12 & 7);
        }
        break;
    default: { // 8, 9, B, C, D
        const int opmode = op >> 6 & 7;
        const bool pair = opmode >= 4 && opmode < 7 && mode == 1; // CMPM, ADDX, SUBX, SBCD, ABCD, PACK, UNPK; not EXG
        if (pair && op >> 12 != 12) u.base(reg), u.base(other);
        else if (pair) (op & 0x1f8) == 0x108 ? (u.base(reg), u.base(other)) : (void)0;
        else operand(1);
        break;
    }
    }
    return u;
}

// ADDQ.L #4,An before the instruction costs the stall of 10.2, 3. if and only if it uses that An for an address.
// Returns false if the instruction takes an exception
bool stallsAfterAddq(const std::string& name, const Words& w, bool isFpu) {
    const Uses u = usesOf(w);
    const m68k::Registers start = m->start;
    int own = 0;
    bool runs = true;
    m->load(w);
    for (int r = -1; r < 8 && runs; r++) {
        m->bus.put(Machine::kAt - 2, 2, r < 0 ? kNop : 0x5888u | (uint32_t)r); // ADDQ.L #4,Ar
        invalidate(0xf488, Machine::kAt - 2);
        m->start = start;
        if (r == 7) m->start.ssp -= 4;
        else if (r >= 0) m->start.a[r] -= 4;
        int t = 0;
        for (int pass = 0; pass < 2 && runs; pass++) {
            if (isFpu) {
                if (m->fpu.pendingException()) m->execute({0xf327});
                resetFpu();
            }
            m->go(Machine::kAt - 6);
            for (int i = 0; i < 3; i++) m->cpu.step();
            t = m->cpu.step();
            runs = !m->vector();
            if (!pass && runs) m->cpu.step();
        }
        if (r < 0) own = t;
        else if (runs) check(name + " after ADDQ.L #4,A" + std::to_string(r), "stall", t - own, u.stall[r]);
    }
    m->start = start;
    return runs;
}

void testAddressRegisters() {
    long count = 0, fpuCount = 0;
    m->cacheMode(1);
    m->control(kCaches);
    m->superscalar(false);
    resetRegisters();
    restoreData(0x00040004);
    for (uint32_t i = 0; i < 0x10000; i++) {
        const uint16_t op = (uint16_t)i;
        if (op == 0xf800) continue; // LPSTOP
        const Known& k = known[kindOf(op)];
        // 0: the words that single() has used. 1 and 2: the index is A3.L or A3.W
        for (int index = 0; index < 3; index++) {
            resetRegisters();
            Words w = {op, 0, 0, 0, 0, 0};
            const int reg = op & 7, was = k.op & 7;
            if (k.set) {
                m->start = k.start;
                w = k.words;
                w[0] = op;
                if (((op & 0xff80) == 0x4e80 && (op >> 3 & 7) < 7) || (op & 0xfff8) == 0x4e58) { // JMP, JSR, UNLK
                    if (reg == 7) m->start.ssp = k.start.a[was];
                    else m->start.a[reg] = k.start.a[was];
                }
            }
            m->start.a[6] = kData + 0x300;
            if (index) {
                const int at = usesOf(w).index;
                if (!at || w[(size_t)at] & 0x100) break;
                w[(size_t)at] = index == 1 ? 0xb800 : 0xb000;
                // The sum of the base and A3 is in the data
                m->start.a[3] = reg == 3 || (op >> 9 & 7) == 3 ? (kData + 0x200) / 2 : 0x20;
            }
            char name[24];
            snprintf(name, sizeof name, "%04x%s", op, index == 1 ? " with A3.L" : index ? " with A3.W" : "");
            count += stallsAfterAddq(name, w, false);
            if (m->bus.written) {
                resetRegisters();
                restoreData(0x00040004);
            }
        }
    }
    resetRegisters();
    restoreData(0xc0c0c0c0);
    static const uint16_t kFpu[] = {
        0x0000, 0x0422, 0x5c00,                         // FMOVE.X FP0,FP0, FADD.X FP1,FP0, FMOVECR: no operand
        0x4000, 0x4400, 0x4800, 0x5000, 0x5400, 0x5800, // FMOVE.<fmt> <ea>,FP0
        0x4422, 0x5420, 0x4438, 0x5404,                 // FADD.S, FDIV.D, FCMP.S, FSQRT.D
        0x6000, 0x6400, 0x6800, 0x7000, 0x7400, 0x7800, // FMOVE.<fmt> FP0,<ea>
        0xd0c0, 0xf0c0, 0xe003, 0x9000, 0xb000, 0x9c00, // FMOVEM, FMOVE of control registers
        0x8000, 0xa000,                                 // the empty list, which is FPIAR
    };
    for (uint16_t op = 0xf200; op < 0xf23c; op++) {
        for (uint16_t command : kFpu) {
            resetRegisters();
            for (int r = 0; r < 7; r++) m->start.a[r] = kData + 0x200 + 0x20 * (uint32_t)r;
            char name[16];
            snprintf(name, sizeof name, "%04x %04x", op, command);
            fpuCount += stallsAfterAddq(name, {op, command, 0, 0, 0, 0}, true);
            if (m->bus.written) {
                resetRegisters();
                restoreData(0xc0c0c0c0);
            }
        }
    }
    printf("  %ld operation words and %ld FP instructions after ADDQ.L #4,An\n", count, fpuCount);
    check("operation words", "after ADDQ.L #4,An", count > 40000, 1);
    if (m->fpu.pendingException()) m->execute({0xf327});
    resetFpu();
    resetRegisters();
    restoreData(0x00040004);
}

// --- Which registers an operation word changes, and how: a decoder written from the PRM

struct Results {
    // D0 to D7, A0 to A7: a bit for each Writer, two if the update of (An)+ has the same register
    int how[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    void add(int a, Writer w) { how[8 + a] |= 1 << w; }
    void data(int d, Writer w = ANY_OTHER) { how[d] |= 1 << w; }
};

void dataResultsOf(const Words& w, Results& u) {
    const uint16_t op = w[0], x = w.size() > 1 ? w[1] : 0;
    const int line = op >> 12, mode = op >> 3 & 7, reg = op & 7, size = op >> 6 & 3, other = op >> 9 & 7;
    const int opmode = op >> 6 & 7;
    switch (line) {
    case 0:
        if ((op & 0x100) || other == 4) { // bit operations: all but BTST
            if (mode == 0 && size) u.data(reg);
        } else if (other == 7 && size != 3) { // MOVES
            if (!(x & 0x8800)) u.data(x >> 12 & 7);
        } else if (size == 3) { // CAS: Dc
            if (other >= 5) u.data(x & 7);
        } else if (mode == 0 && other != 6) {
            u.data(reg); // ORI, ANDI, SUBI, ADDI, EORI
        }
        break;
    case 1: case 2: case 3:
        if (opmode == 0) {
            u.data(other, line == 2 && mode == 7 && reg == 4 ? OPTIMIZED : ANY_OTHER);
        }
        break;
    case 4: {
        const int high = op >> 8 & 15;
        if ((op & 0xfff8) == 0x49c0) u.data(reg); // EXTB
        if (op & 0x100 && op < 0x4e00) break;     // CHK, LEA
        if (high < 8 && mode == 0) {              // NEGX, CLR, NEG, NOT; MOVE from SR and CCR
            if (size != 3) u.data(reg, high == 2 && size == 2 ? OPTIMIZED : ANY_OTHER);
            else if (high < 4) u.data(reg);
        }
        if (high == 8 && mode == 0) u.data(reg);                // NBCD, SWAP, EXT
        if ((op & 0xfff8) == 0x4ac0) u.data(reg);               // TAS
        if ((op & 0xffc0) == 0x4c00) u.data(x >> 12 & 7);       // MULx.L
        if ((op & 0xffc0) == 0x4c40) u.data(x >> 12 & 7), u.data(x & 7); // DIVx.L
        for (int d = 0; d < 8 && (op & 0xff80) == 0x4c80; d++) { // MOVEM
            if (x >> d & 1) u.data(d);
        }
        if (op == 0x4e7a && !(x & 0x8000)) u.data(x >> 12 & 7); // MOVEC
        break;
    }
    case 5:
        if (mode == 0 || (size == 3 && mode == 1)) u.data(reg); // ADDQ, SUBQ, Scc; DBcc
        break;
    case 7: u.data(other, OPTIMIZED); break;
    case 11:
        if (opmode >= 4 && opmode < 7 && mode == 0) u.data(reg); // EOR
        break;
    case 8: case 9: case 12: case 13:
        // OR, SUB, AND, ADD; DIVx.W, MULx.W
        if (opmode < 3 || (opmode % 4 == 3 && (line == 8 || line == 12))) u.data(other);
        if (opmode >= 4 && opmode < 7 && mode == 0) u.data(other); // SBCD, PACK, UNPK, SUBX, ABCD, EXG, ADDX
        if ((op & 0xf1f8) == 0xc140) u.data(reg);                  // EXG Dx,Dy
        if ((op & 0xf1f8) == 0xc188) u.data(other);                // EXG Dx,Ay
        break;
    case 14:
        if (size != 3) u.data(reg); // shifts
        else if (other >= 4 && (op & 0x100) && op < 0xef00) u.data(x >> 12 & 7); // BFEXTU, BFEXTS, BFFFO
        else if (other >= 4 && op >= 0xea00 && mode == 0) u.data(reg);           // BFCHG, BFCLR, BFSET, BFINS
        break;
    case 15:
        // FMOVE to Dn, also of a control register
        if ((op & 0xfff8) == 0xf200 && (x >> 13 == 3 || x >> 13 == 5)) u.data(reg);
        break;
    default: break;
    }
}

Results resultsOf(const Words& w) {
    Results u;
    dataResultsOf(w, u);
    const uint16_t op = w[0];
    const int line = op >> 12, mode = op >> 3 & 7, reg = op & 7, size = op >> 6 & 3, other = op >> 9 & 7;
    const int opmode = op >> 6 & 7;
    const bool ea = !((op & 0xfff8) == 0x4e58 || (op & 0xfff8) == 0x4e60 || (op & 0xfff8) == 0x4e68 || line == 6 ||
                      line == 7 || (line == 15 && op >= 0xf400) || (op & 0xff80) == 0xf280 ||
                      (line == 14 && size != 3)) &&
                    !(line == 15 && op < 0xf240 && w[1] >> 13 != 2 && w[1] >> 13 < 3);
    if (ea && (mode == 3 || mode == 4)) u.add(reg, OPTIMIZED);
    if (line >= 1 && line <= 3 && (opmode == 3 || opmode == 4)) u.add(other, OPTIMIZED);
    if (line == 0 && (op & 0xff00) == 0x0e00 && size != 3 && !(w[1] & 0x800) && (w[1] & 0x8000)) { // MOVES
        u.add(w[1] >> 12 & 7, ANY_OTHER);
    }
    if ((line == 2 || line == 3) && opmode == 1) { // MOVEA
        const bool isMemoryMode = mode >= 2 && !(mode == 7 && reg == 4);
        u.add(other, line == 3 || mode < 2 ? ANY_OTHER : isMemoryMode ? LOAD_OF_AN : OPTIMIZED);
    }
    if ((line == 9 || line == 13) && size == 3) u.add(other, ANY_OTHER);                      // SUBA, ADDA
    if (line == 5 && size != 3 && mode == 1) u.add(reg, ANY_OTHER);                           // ADDQ, SUBQ
    if ((op & 0xf1f8) == 0xc148) u.add(reg, ANY_OTHER), u.add(other, ANY_OTHER);              // EXG Ax,Ay
    if ((op & 0xf1f8) == 0xc188) u.add(reg, ANY_OTHER);                                       // EXG Dx,Ay
    const bool pair = (line == 8 || line == 9 || line == 12 || line == 13) && opmode >= 4 && opmode < 7 && mode == 1;
    if ((pair && line != 12) || (op & 0xf1f8) == 0xc108 || (line == 11 && opmode >= 4 && opmode < 7 && mode == 1)) {
        u.add(reg, OPTIMIZED), u.add(other, OPTIMIZED);
    }
    if (line == 4) {
        if ((op & 0x1c0) == 0x1c0 && mode >= 2) u.add(other, OPTIMIZED);                      // LEA
        // LINK and RTD: A7 is more than -(A7) or (A7)+, as the displacement is added
        if ((op & 0xfff8) == 0x4e50 || (op & 0xfff8) == 0x4808) u.add(reg, ANY_OTHER), u.add(7, ANY_OTHER);
        if (op == 0x4e74) u.add(7, ANY_OTHER);
        if ((op & 0xfff8) == 0x4e58) u.add(reg, ANY_OTHER), u.add(7, ANY_OTHER);              // UNLK
        if ((op & 0xfff8) == 0x4e68) u.add(reg, ANY_OTHER);                                   // MOVE USP,An
        if (op == 0x4e7a && (w[1] & 0x8000)) u.add(w[1] >> 12 & 7, ANY_OTHER);                // MOVEC
        if ((op & 0xff80) == 0x4c80) {                                                        // MOVEM
            for (int a = 0; a < 8; a++) {
                if (w[1] >> (8 + a) & 1) u.add(a, ANY_OTHER);
            }
        }
        if (((op & 0xffc0) == 0x4840 && mode >= 2) || (op & 0xffc0) == 0x4e80 || op == 0x4e75 || op == 0x4e77) {
            u.add(7, OPTIMIZED); // PEA, JSR, RTS, RTR
        }
    }
    // A new SR may select the other stack pointer (README). RTE is (A7)+
    if ((op & 0xffc0) == 0x46c0 || op == 0x007c || op == 0x027c || op == 0x0a7c) u.add(7, ANY_OTHER);
    if (op == 0x4e73) u.add(7, OPTIMIZED);
    if ((op & 0xff00) == 0x6100) u.add(7, OPTIMIZED);                                         // BSR
    if ((op & 0xfff8) == 0xf208 && w[1] == 0xa400) u.add(reg, ANY_OTHER);                     // FMOVE.L FPIAR,An
    if ((op & 0xffb8) == 0xf588) u.add(reg, ANY_OTHER);                                       // PLPA
    if ((op & 0xfff0) == 0xf600) u.add(reg, OPTIMIZED);                                       // MOVE16 with (An)+
    if ((op & 0xfff8) == 0xf620) u.add(reg, OPTIMIZED), u.add(w[1] >> 12 & 7, OPTIMIZED);
    return u;
}

// The instruction, and then TST.L with an An as the base or the index, or a Dn as the operand or the index: the stall
// of the README for what the first one has done to that register. It is the difference to the same two with a NOP
// between them. Once more with the results of the first run in the registers: whether a value changes does not matter
bool stallsUser(const std::string& name, const Words& w) {
    const Results u = resultsOf(w);
    const uint16_t op = w[0];
    const m68k::Registers start = m->start;
    bool counted = false;
    for (int same = 0; same < 2; same++) {
        m->load(w);
        m->begin();
        m->cpu.step();
        const uint32_t next = m->cpu.pc();
        if (m->vector() || (next & 1) || next < 0x400 || next + 16 > sizeof m->bus.m) break;
        // A branch to itself, or into its own displacement: the TST would change it
        const bool isBranch = (op >> 12 == 6 && ((op & 0xff) == 0 || (op & 0xff) == 0xff)) || (op & 0xff80) == 0xf280 ||
                              (op & 0xf0f8) == 0x50c8;
        const uint32_t length = !isBranch ? 2 : (op & 0xff) == 0xff || (op & 0xffc0) == 0xf2c0 ? 6 : 4;
        if (next >= Machine::kAt - 8 - 16 && next < Machine::kAt + length) break;
        counted = true;
        uint8_t old[16];
        memcpy(old, m->bus.m + next, sizeof old);
        m68k::Registers results;
        m->cpu.getRegisters(results);
        int base = 0;
        while (base < 7 && u.how[8 + base]) base++;
        for (int g = 0; g < 16; g++) { // D0 to D7, A0 to A7
            const int r = g & 7;
            const bool isData = g < 8;
            if (!u.how[g] && r != (op & 7) && r != (op >> 9 & 7) && g != 15) continue;
            int with = base; // the base register beside the index
            if (g == 8 + base) with = base >= 6 || u.how[9 + base] ? 7 : base + 1; // (base 7: no how[16])
            for (int use = 0; use < 4; use++) { // Dr or (Ar); Xr.L*1; Xr.L*2; Xr.W
                if (use && (with == 7 || !(u.how[g] || (isData && use == 1)))) continue;
                static const uint16_t kIndexes[] = {0, 0x0800, 0x0a00, 0x0000};
                const uint16_t index = (uint16_t)((isData ? 0 : 0x8000) | r << 12 | kIndexes[use]);
                const Words user = use ? Words{(uint16_t)(0x4ab0 | with), index}
                                       : Words{(uint16_t)((isData ? 0x4a80 : 0x4a90) | r)};
                int t[3] = {0, 0, 0}; // 0: after it; 1: with a NOP between; 2: after it with ESS
                for (int how = 0; how < 3; how++) {
                    const bool apart = how == 1;
                    Words program = apart ? join({kNop}, user) : user;
                    program.push_back(kNop);
                    for (size_t i = 0; i < program.size(); i++) m->bus.put(next + 2 * (uint32_t)i, 2, program[i]);
                    invalidate(0xf498, 0);
                    m->superscalar(how == 2);
                    // Until all operands are in the cache: the TST may have taken the place of the other line. (TAS,
                    // CAS and MOVE16 always use the bus)
                    for (int pass = 0; pass < 5; pass++) {
                        m->begin();
                        m->bus.calls = 0;
                        for (int i = 0; i < 1 + apart; i++) m->cpu.step();
                        t[how] = m->cpu.step();
                        if (pass && !m->bus.calls) break;
                        if (!pass) m->cpu.step();
                    }
                }
                m->superscalar(false);
                int allowed = 0; // a bit for each stall. An operand that is no address does not stall
                for (int k = 0; k < 3 && (use || !isData); k++) {
                    if (!(u.how[g] >> k & 1)) continue;
                    int n = stallOf((Writer)k, use == 0 ? BASE : use == 1 ? INDEX_L_1_4 : INDEX_OTHER);
                    if (n < 0) n = use >= 2 ? 3 : 1; // README: an index that MOVE.L <mem>,An has loaded
                    allowed |= 1 << n;
                }
                if (!allowed) allowed = 1;
                const int stall = t[0] - t[1];
                static const char* const kUses[] = {"", " as an index .L*1", " as an index .L*2", " as an index .W"};
                const std::string text = name + ", then " + (isData ? "D" : "A") + std::to_string(r) +
                                         (use || isData ? kUses[use] : " as a base") + (same ? ", again" : "");
                if (!check(text, "stall", stall >= 0 && stall < 4 && (allowed >> stall & 1), 1)) {
                    printf("    got %d, want one of the bits %x\n", stall, allowed);
                }
                // With ESS it does not go beside the instruction whose result it needs (tests 5 and 6), but for a
                // MOVE.L to the register that is only an operand
                if (u.how[g] && (use || !isData || op >> 12 != 2)) check(text + ", ESS", "clocks", t[2], t[0]);
            }
        }
        memcpy(m->bus.m + next, old, sizeof old);
        for (int r = 0; r < 7; r++) m->start.a[r] = results.a[r];
        memcpy(m->start.d, results.d, sizeof results.d);
        m->start.ssp = results.ssp;
        if (!memcmp(m->start.a, start.a, sizeof start.a) && !memcmp(m->start.d, start.d, sizeof start.d) &&
            m->start.ssp == start.ssp) {
            break;
        }
        // Not if the instruction would then use other addresses
        const Uses uses = usesOf(w);
        bool moves = false;
        for (int r = 0; r < 8; r++) moves = moves || (u.how[8 + r] && uses.stall[r]);
        if (moves && (op & 0xffb8) != 0xf588) break; // PLPA gives the address that it has got
    }
    m->start = start;
    return counted;
}

void testResults() {
    long count = 0;
    m->cacheMode(1);
    m->control(kCaches);
    m->superscalar(false);
    resetRegisters();
    restoreData(0x00040004);
    for (uint32_t i = 0; i < 0x10000; i++) {
        const uint16_t op = (uint16_t)i;
        // LPSTOP, STOP: an exception comes before the next instruction. CINV and CPUSH may empty the instruction cache.
        // Those that write SR: testNewSr()
        if (op == 0xf800 || op == 0x4e72 || (op & 0xff00) == 0xf400 || op == 0x4e73 || (op & 0xffc0) == 0x46c0 ||
            op == 0x007c || op == 0x027c || op == 0x0a7c) {
            continue;
        }
        const Known& k = known[kindOf(op)];
        for (int variant = 0; variant < 2; variant++) {
            resetRegisters();
            Words w = {op, 0, 0, 0, 0, 0};
            if (k.set) {
                m->start = k.start;
                w = k.words;
                w[0] = op;
                const int reg = op & 7, was = k.op & 7;
                if (((op & 0xff80) == 0x4e80 && (op >> 3 & 7) < 7) || (op & 0xfff8) == 0x4e58) { // JMP, JSR, UNLK
                    if (reg == 7) m->start.ssp = k.start.a[was];
                    else m->start.a[reg] = k.start.a[was];
                }
            }
            m->start.a[6] = kData + 0x300;
            m->start.usp = kData + 0x240;
            if (variant) { // results that the extension word names
                if ((op & 0xff80) == 0x4c80) w[1] = 0x2500;              // MOVEM: A0, A2, A5
                else if ((op & 0xff00) == 0x0e00 && (op & 0xc0) != 0xc0) w[1] = 0xa000;         // MOVES to A2
                else if (op == 0x4e7a) w[1] = 0xa801;                    // MOVEC VBR,A2
                else if ((op & 0xfff8) == 0xf200) w = {op, 0x6000, 0};   // FMOVE.L FP0,Dn
                else if ((op & 0xfff8) == 0xf208) w = {op, 0xa400, 0};   // FMOVE.L FPIAR,An
                else break;
            }
            char name[24];
            snprintf(name, sizeof name, "%04x %04x", op, w.size() > 1 ? w[1] : 0);
            count += stallsUser(name, w);
            if (m->bus.written) {
                resetRegisters();
                restoreData(0x00040004);
            }
        }
    }
    printf("  %ld operation words before TST.L with a register that they change\n", count);
    check("operation words", "before TST.L", count > 40000, 1);
    if (m->fpu.pendingException()) m->execute({0xf327});
    resetFpu();
    resetRegisters();
    restoreData(0x00040004);
}

// The instructions that write SR, with the S bit set and clear after them
void testNewSr() {
    long count = 0;
    for (uint32_t sr : {0x2700u, 0x0000u}) {
        resetRegisters();
        restoreData(sr << 16 | sr);
        const std::string to = sr ? ", S = 1" : ", S = 0";
        for (uint16_t op = 0x46c0; op < 0x46fd; op++) {
            const Known& k = known[kindOf(op)];
            if (!k.set) continue;
            m->start = k.start;
            m->start.a[6] = kData + 0x300;
            m->start.usp = kData + 0x240;
            for (int d = 0; d < 8; d++) m->start.d[d] = op < 0x46c8 ? sr : 4;
            Words w = k.words;
            w[0] = op;
            if (op == 0x46fc) w = {op, (uint16_t)sr};
            char name[24];
            snprintf(name, sizeof name, "%04x", op);
            count += stallsUser(name + to, w);
        }
        resetRegisters();
        m->start.usp = kData + 0x240;
        const uint16_t change = sr ? 0 : 0x2700;
        count += stallsUser("ORI to SR, S = 1", {0x007c, 0});
        count += stallsUser("ANDI to SR" + to, {0x027c, (uint16_t)sr});
        count += stallsUser("EORI to SR" + to, {0x0a7c, change});
        const Words frame = {(uint16_t)sr, 0, (uint16_t)(Machine::kAt + 32), 0};
        for (uint32_t i = 0; i < 4; i++) m->bus.put(m->start.ssp + 2 * i, 2, frame[i]);
        m->warm();
        count += stallsUser("RTE" + to, {0x4e73});
    }
    check("instructions that write SR", "before TST.L", count >= 90, 1);
    resetRegisters();
    restoreData(0x00040004);
}

// Results that are what the register held before: they stall the next instruction as any other
void testUnchangedResults() {
    static const struct {
        const char* name;
        Words words;
        uint32_t d2;
        int changed; // the register that it names: 2 for D2, 15 for A7
    } kOps[] = {
        {"CAS.L D2,D3,(A1), equal", {0x0ed1, 0x00c2}, 0x00040004, 2},
        {"CAS.B D2,D3,(A1), equal", {0x0ad1, 0x00c2}, 0, 2},
        {"DBT D2", {0x50ca, 8}, 5, 2},
        {"NBCD D2", {0x4802}, 0, 2},
        {"TAS D2", {0x4ac2}, 0x80, 2},
        {"MOVE.W SR,D2", {0x40c2}, 0x2700, 2},
        {"MOVE.W CCR,D2", {0x42c2}, 0, 2},
        {"ORI.W #0,SR", {0x007c, 0}, 0, 15},
        {"ANDI.W #$FFFF,SR", {0x027c, 0xffff}, 0, 15},
        {"EORI.W #0,SR", {0x0a7c, 0}, 0, 15},
        {"MOVE.W #$2700,SR", {0x46fc, 0x2700}, 0, 15},
    };
    for (const auto& x : kOps) {
        resetRegisters();
        restoreData(0x00040004);
        m->start.d[2] = x.d2;
        m->start.d[3] = 0x00040004;
        m->load(x.words);
        m->begin();
        m->cpu.step();
        m68k::Registers after;
        m->cpu.getRegisters(after);
        check(x.name, "D2 as before", (long)after.d[2], (long)x.d2);
        check(x.name, "A7 as before", (long)after.ssp, (long)m->start.ssp);
        check(x.name, "a result of the decoder", resultsOf(x.words).how[x.changed], 1 << ANY_OTHER);
        check(x.name, "runs", stallsUser(x.name, x.words), 1);
    }
    resetRegisters();
    restoreData(0x00040004);
}

// A read that misses, then writes to the store buffer while the line comes, with the program in the instruction cache:
// the first write waits for the rest of the line, once, and its bus cycle comes after that. So until the NOP, or the
// cycle of a read that is not in the cache, can go on, the time is the rest of the line and the cycles of the writes,
// and at most the instructions' own clocks. A read that hits after the write waits for the line only, not for the
// writes. The first instruction can also be one that itself writes after its read
void testWriteInFill() {
    m->control(kCaches);
    const int nop = clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
    static const struct {
        const char* name;
        Words words;
        int own, writes;
    } kWrites[] = {
        {"MOVE.L D1,(A2)", {0x2481}, 1, 1},     {"MOVE.B D1,(A2)", {0x1481}, 1, 1},
        {"CLR.W (A2)", {0x4252}, 1, 1},         {"MOVE.W SR,(A2)", {0x40d2}, 1, 1},
        {"MOVE.L #1,(A2)", {0x24bc, 0, 1}, 1, 1}, {"MOVEM.L D0-D3,(A2)", {0x48d2, 15}, 4, 4},
    };
    {
        m68k::Mmu060Registers page;
        page.tc = 1 << 8;
        page.dtt0 = 0x0100c000; // $01xxxxxx is write-through, the rest copyback
        if (!m->cpu.setMmu060Registers(page)) check("DTT0", "accepted", 0, 1);
        for (int waits : {0, 3, 20, 100}) {
            m->waits(waits);
            for (const auto& x : kWrites) {
                for (int shape = 0; shape < 72; shape++) {
                    const bool ess = shape & 1, hits = shape & 2;
                    const int count = shape & 4 ? 3 : 1, last = shape / 8 % 3, first = shape / 24;
                    static const uint16_t kLast[] = {kNop, 0x2613, 0x2614}; // MOVE.L (A3),D3; MOVE.L (A4),D3
                    static const uint16_t kFirst[] = {0x2011, 0x2491, 0xd391};
                    static const char* const kLastNames[] = {"NOP, ", "a miss, ", "a hit, "};
                    static const char* const kFirstNames[] = {"MOVE.L (A1),D0", "MOVE.L (A1),(A2)", "ADD.L D1,(A1)"};
                    const int writes = count * x.writes + (first > 0);
                    if (last == 2 && writes > 4) continue; // more than the store buffer holds: a write may wait
                    Words w = {kFirst[first]};
                    for (int i = 0; i < count; i++) w = join(w, x.words);
                    w.push_back(kLast[last]);
                    resetRegisters();
                    m->start.a[1] = 0x01000000 + kMiss;
                    m->start.a[2] = 0x01000000 + kData;
                    m->start.a[3] = kMiss + 0x100;
                    m->start.a[4] = kData + 0x100;
                    m->superscalar(ess);
                    m->load(w);
                    long sum = 0;
                    for (int pass = 0; pass < 2; pass++) {
                        invalidate(0xf448, m->start.a[1]);
                        invalidate(0xf448, m->start.a[3]);
                        if (!hits) invalidate(0xf448, m->start.a[2]);
                        m->begin();
                        sum = m->cpu.step();
                        for (int i = 0; i <= count; i++) sum += m->cpu.step();
                    }
                    // The first long word, the rest of the line and, if the last instruction waits for them, all writes
                    const long line = 2 + (2 + waits) + 3 * (1 + waits), buffered = writes * (2 + waits);
                    const long bus = line + (last < 2 ? buffered : 0) + (last == 1 ? 2 + 2 + waits : 0);
                    const long most = bus + 2 + count * x.own + (last ? 1 : nop);
                    const std::string name = std::string(kFirstNames[first]) + ", " + std::to_string(count) + " " +
                                             x.name + (hits ? " (hit)" : " (miss)") + " during a line fill, then " +
                                             kLastNames[last] + std::to_string(waits) + " wait states" +
                                             (ess ? ", ESS" : "");
                    if (!check(name, "one wait", sum >= bus && sum <= most, 1)) {
                        printf("    got %ld, want %ld to %ld\n", sum, bus, most);
                    }
                }
            }
        }
    }
    m->superscalar(false);
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    m->warm();
}

// An address error whose vector is odd halts the CPU (a double fault). It takes the clocks of the address error that
// does not halt (README), with the same wait for the FPU and for the writes in the store buffer
void testDoubleFault() {
    const int row19 = clocksOf(row(EXCEPTION, "Address Error").cells[0]);
    static const struct {
        const char* name;
        Words before;
        bool isFpu;
    } kBefore[] = {
        {"NOP", {kNop}, false},
        {"FDIV", {0xf200, 0x0420}, true},
        {"MOVEM.L to the store buffer", {0x48d2, 0xffff}, false},
    };
    const int waits = 20;
    for (const auto& x : kBefore) {
        int t[2] = {0, 0};
        for (int halts = 0; halts < 2; halts++) {
            m->cacheMode(1);
            m->bus.put(12, 4, kHandlers + 16 * 3 + (uint32_t)halts);
            m->waits(waits);
            resetRegisters();
            m->warm();
            m->start.a[1] = Machine::kAt + 1;
            m->start.a[2] = 0x01000000 + kFar;
            m->load(join(x.before, {0x4ed1})); // JMP (A1)
            m68k::Mmu060Registers page;
            page.tc = 1 << 8;
            page.dtt0 = 0x0100c000; // $01xxxxxx, where the writes go, is write-through, the rest copyback
            if (!m->cpu.setMmu060Registers(page)) check("DTT0", "accepted", 0, 1);
            for (int pass = 0; pass < 2; pass++) {
                resetFpu();
                m->begin();
                t[halts] = m->cpu.step();
                t[halts] += m->cpu.step();
                check(std::string(x.name) + ", odd address", "halts", m->cpu.halted(), halts);
                if (!halts) check(std::string(x.name) + ", odd address", "vector", m->vector(), 3);
                if (!halts && !pass) m->cpu.step();
            }
        }
        check(std::string(x.name) + ", odd address", "clocks with and without a halt", t[1], t[0]);
        const int least = row19 + (x.isFpu ? clocksOf(row(FPU, "FDIV").cells[0]) - 1 : 0);
        check(std::string(x.name) + ", odd address", "at least the row and the wait", t[1] >= least, 1);
    }
    m->bus.put(12, 4, kHandlers + 16 * 3);
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    m->go(Machine::kAt); // no longer halted
    m->warm();
}

// Writes that come faster than the bus takes them: no cycle is lost, however long the store buffer's backlog is. Until
// the NOP has waited for all of them, at least the time of all cycles has passed, and at most that and the clocks of
// the instructions
void testBacklog() {
    m->cacheMode(3);
    m->control(kCaches);
    for (int waits : {0, 3, 100, 255}) {
        m->waits(waits);
        for (int count : {1, 8}) {
            Words w;
            for (int i = 0; i < count; i++) w = join(w, {0x48d1, 0xffff}); // MOVEM.L D0-A7,(A1)
            w.push_back(kNop);
            m->start.a[1] = kFar;
            const std::vector<int> t = m->measure(w, count + 1);
            long sum = 0;
            for (int x : t) sum += x;
            const long bus = 16L * count * (2 + waits);
            const long instructions = (long)count * clocksOf(row(LEA_PEA_MOVEM, "MOVEM Reg->Mem").cells[0], 16) +
                                      clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
            const std::string name = std::to_string(count) + " MOVEM.L of 16 registers to the store buffer, " +
                                     std::to_string(waits) + " wait states";
            check(name, "bus cycles", m->bus.calls, 16L * count);
            if (!check(name, "the time of all bus cycles", sum >= bus && sum <= bus + instructions, 1)) {
                printf("    got %ld, want %ld to %ld\n", sum, bus, bus + instructions);
            }
        }
    }
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    m->warm();
}

// The store buffer's four entries (README): a write that finds the bus busy for more than three writes waits. One write
// a clock, from `start`; returns when the last one has been handed over, and in `bus` when the bus has done them all
int writesUntil(int writes, int waits, int start, int& bus) {
    const int w = 2 + waits;
    int now = start;
    bus = 0;
    for (int i = 0; i < writes; i++) {
        now = std::max(now, bus - 3 * w);
        bus = std::max(now, bus) + w;
        now++;
    }
    return now;
}

// n writes by one instruction and by n instructions: both wait for the four entries in the same way, and a NOP after
// them ends at the same time, but for the difference of their rows. MOVEM.L of 16 registers so takes 25 clocks without
// wait states, and 41 with the NOP
void testStoreBuffer() {
    const int nop = clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
    m->control(kCaches);
    resetRegisters();
    for (uint32_t mode = 0; mode < 4; mode += 3) { // write-through; noncachable, imprecise
        m->cacheMode(mode);
        for (int waits : {0, 1, 3, 20}) {
            m->waits(waits);
            for (int n = 1; n <= 16; n++) {
                const std::string name = std::to_string(n) + " buffered writes" + (mode ? ", noncachable, " : ", ") +
                                         std::to_string(waits) + " wait states";
                int bus = 0;
                const int want = writesUntil(n, waits, 0, bus), total = std::max(want, bus) + nop;
                m->start.a[1] = kFar;
                Words separate(n, 0x22c0); // MOVE.L D0,(A1)+
                separate.push_back(kNop);
                std::vector<int> t = m->measure(separate, n + 1);
                int sum = 0;
                for (int i = 0; i < n; i++) sum += t[i];
                check(name + ", MOVE.L D0,(A1)+", "clocks", sum, want);
                check(name + ", MOVE.L D0,(A1)+", "clocks with the NOP", sum + t[n], total);
                t = m->measure({0x48d1, (uint16_t)((1u << n) - 1), kNop}, 2);
                check(name + ", MOVEM.L", "bus cycles", m->bus.calls, n);
                check(name + ", MOVEM.L", "clocks", t[0], want);
                check(name + ", MOVEM.L", "clocks with the NOP", t[0] + t[1], total);
            }
            resetFpu();
            for (int n = 1; n <= 8; n++) { // FMOVEM.X: 1 + 3n. The manual does not say where the 1 is: before or after
                const std::string name = "FMOVEM.X of " + std::to_string(n) + " registers to the store buffer, " +
                                         std::to_string(waits) + " wait states" + (mode ? ", noncachable" : "");
                m->start.a[1] = kFar;
                const std::vector<int> t = m->measure({0xf211, (uint16_t)(0xf000 | (0xff & ~(0xff >> n))), kNop}, 2);
                int early = 0, late = 0;
                const int after = writesUntil(3 * n, waits, 0, early) + 1, before = writesUntil(3 * n, waits, 1, late);
                check(name, "bus cycles", m->bus.calls, 3 * n);
                if (!check(name, "clocks", t[0] >= std::min(before, after) && t[0] <= std::max(before, after), 1)) {
                    printf("    got %d, want %d or %d\n", t[0], before, after);
                }
                const int least = std::max(after, early) + nop, most = std::max(before, late) + nop;
                if (!check(name, "clocks with the NOP",
                           t[0] + t[1] >= std::min(least, most) && t[0] + t[1] <= std::max(least, most), 1)) {
                    printf("    got %d, want %d or %d\n", t[0] + t[1], least, most);
                }
            }
        }
    }
    int bus = 0;
    check("the model of the store buffer", "16 writes", writesUntil(16, 0, 0, bus), 25);
    check("the model of the store buffer", "16 writes and the NOP", bus + nop, 41);
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    m->warm();
}

// The clocks of a program of `count` instructions from kAt on, with its words in the instruction cache and the line of
// kMiss not in the data cache. last: only those of the last instruction
int vectorOfLast; // that clocksWithMiss() has come to, or 0

int clocksWithMiss(const Words& w, int count, bool last = false) {
    int sum = 0;
    m->load(w);
    for (int pass = 0; pass < 2; pass++) {
        invalidate(0xf448, kMiss);
        resetFpu();
        m->begin();
        sum = 0;
        for (int i = 0; i < count; i++) {
            const int t = m->cpu.step();
            sum = last ? t : sum + t;
        }
        vectorOfLast = m->vector();
        for (int i = 0; i < 4 && !pass; i++) m->cpu.step();
    }
    return sum;
}

const Words kFsqrt = {0xf200, 0x0404}; // FSQRT.X FP1,FP0
int fsqrtClocks() { return clocksOf(row(FPU, "FSQRT").cells[0]); }

// 10.2, 6.: a synchronizing instruction first waits for the FPU, the store buffer and the line fills, and begins then,
// with its own bus cycles. So the wait and the time that it takes alone add up, whatever the wait states. MOVE16 is not
// one of them: it waits for the bus, as it has bus cycles, but not for the FPU
void testSynchronizing() {
    static const struct {
        const char* name;
        Words words;
        bool synchronizes;
        int vector; // or 0
        uint16_t sr;
    } kLast[] = {
        {"NOP", {kNop}, true, 0, 0x2700},
        {"ORI.W #0,SR", {0x007c, 0}, true, 0, 0x2700},
        {"ANDI.W #$FFFF,SR", {0x027c, 0xffff}, true, 0, 0x2700},
        {"EORI.W #0,SR", {0x0a7c, 0}, true, 0, 0x2700},
        {"MOVE.W #$2700,SR", {0x46fc, 0x2700}, true, 0, 0x2700},
        {"MOVE.W (A1),SR", {0x46d1}, true, 0, 0x2700},
        {"CAS.B D2,D3,(A1)", {0x0ad1, 0x00c2}, true, 0, 0x2700},
        {"CAS.W D2,D3,(A1)", {0x0cd1, 0x00c2}, true, 0, 0x2700},
        {"CAS.L D2,D3,(A1)", {0x0ed1, 0x00c2}, true, 0, 0x2700},
        {"TAS (A1)", {0x4ad1}, true, 0, 0x2700},
        {"TAS (8,A1)", {0x4ae9, 8}, true, 0, 0x2700},
        {"MOVEC VBR,D3", {0x4e7a, 0x3801}, true, 0, 0x2700},
        {"MOVEC D5,CACR", {0x4e7b, 0x5002}, true, 0, 0x2700},
        {"RESET", {0x4e70}, true, 0, 0x2700},
        {"RTE", {0x4e73}, true, 0, 0x2700},
        {"STOP #$2700", {0x4e72, 0x2700}, true, 0, 0x2700},
        {"LPSTOP #$2700", {0xf800, 0x01c0, 0x2700}, true, 0, 0x2700},
        {"BKPT #0", {0x4848}, true, 4, 0x2700},
        {"HALT, here an illegal instruction", {0x4ac8}, true, 4, 0x2700},
        {"CINVL DC,(A3)", {0xf44b}, true, 0, 0x2700},
        {"CINVA DC", {0xf458}, true, 0, 0x2700},
        {"CPUSHL DC,(A3)", {0xf46b}, true, 0, 0x2700},
        {"CPUSHA DC", {0xf478}, true, 0, 0x2700},
        {"PFLUSHN (A3)", {0xf503}, true, 0, 0x2700},
        {"PFLUSH (A3)", {0xf50b}, true, 0, 0x2700},
        {"PFLUSHAN", {0xf510}, true, 0, 0x2700},
        {"PFLUSHA", {0xf518}, true, 0, 0x2700},
        {"PLPAW (A3)", {0xf58b}, true, 0, 0x2700},
        {"PLPAR (A3)", {0xf5cb}, true, 0, 0x2700},
        {"MOVE16 (A3)+,(A4)+", {0xf623, 0xc000}, false, 0, 0x2700},
        {"MOVE16 (A3)+,(xxx).L, source in the cache", {0xf603, 0, 0x8300}, false, 0, 0x2700},
        // In user mode: privilege violations
        {"MOVE.W #0,SR, user", {0x46fc, 0}, true, 8, 0},
        {"ORI.W #0,SR, user", {0x007c, 0}, true, 8, 0},
        {"ANDI.W #0,SR, user", {0x027c, 0}, true, 8, 0},
        {"EORI.W #0,SR, user", {0x0a7c, 0}, true, 8, 0},
        {"MOVEC VBR,D3, user", {0x4e7a, 0x3801}, true, 8, 0},
        {"RESET, user", {0x4e70}, true, 8, 0},
        {"RTE, user", {0x4e73}, true, 8, 0},
        {"STOP #0, user", {0x4e72, 0}, true, 8, 0},
        {"LPSTOP #0, user", {0xf800, 0x01c0, 0}, true, 8, 0},
        {"CINVA DC, user", {0xf458}, true, 8, 0},
        {"CPUSHA DC, user", {0xf478}, true, 8, 0},
        {"PFLUSHA, user", {0xf518}, true, 8, 0},
        {"PLPAR (A3), user", {0xf5cb}, true, 8, 0},
    };
    enum Before { FPU_BUSY, WRITE, FILL, FPU_AND_WRITE, WRITE_AND_FPU, kBefores };
    static const char* const kBeforeNames[] = {"FSQRT", "MOVE.L D0,(A5)", "a miss", "FSQRT, MOVE.L D0,(A5)",
                                               "MOVE.L D0,(A5), FSQRT"};
    const Words write = {0x2a80}, miss = {0x4ab9, 0, (uint16_t)kMiss}; // TST.L (xxx).L
    const Words kBeforeWords[] = {kFsqrt, write, miss, join(kFsqrt, write), join(write, kFsqrt)};
    const int fsqrt = fsqrtClocks();
    m->control(kCaches);
    restoreData(0x00040004);
    for (int waits : {0, 3, 10}) {
        for (const auto& x : kLast) {
            resetRegisters();
            m->start.a[5] = 0x01000000 + kFar;
            m->start.d[5] = kCaches;
            const bool isHit = !x.synchronizes && x.words[0] == 0xf603;
            if (!x.synchronizes) m->start.a[3] = isHit ? kData + 0x100 : kFar + 0x200;
            if (!x.synchronizes) m->start.a[4] = kFar + 0x300;
            m->bus.put(kData + 0x220, 4, 0x27002700); // for MOVE.W (A1),SR
            const Words frame = {0x2700, 0, 0x3000, 0};
            for (uint32_t i = 0; i < 4; i++) m->bus.put(m->start.ssp + 2 * i, 2, frame[i]);
            m->start.sr = x.sr;
            m->waits(waits);
            for (int ess = 0; ess < 4; ess++) { // 2 and 3: the stack is not cachable, so that a frame has wait states
                if (ess == 2) m->start.ssp += 0x02000000;
                int own = 0;
                for (int before = -1; before < kBefores; before++) {
                    // Some of the instructions empty the cache. The page of A5 is write-through, the others copyback
                    m->cacheMode(1);
                    m->control(kCaches);
                    m->superscalar(false);
                    m->warm();
                    m68k::Mmu060Registers page;
                    page.tc = 1 << 8;
                    page.dtt0 = 0x0100c000;
                    page.dtt1 = 0x0200c040; // $02xxxxxx is noncachable, precise
                    if (!m->cpu.setMmu060Registers(page)) check("DTT0", "accepted", 0, 1);
                    m->superscalar(ess & 1);
                    const bool two = before == FPU_AND_WRITE || before == WRITE_AND_FPU;
                    const Words w = before < 0 ? x.words : join(kBeforeWords[before], x.words);
                    const int t = clocksWithMiss(w, before < 0 ? 1 : two ? 3 : 2);
                    if (before < 0) {
                        own = t;
                        check(x.name, "vector", vectorOfLast, x.vector);
                        continue;
                    }
                    // When the FPU, the bus and the instructions before are ready
                    const int busy = 2 + waits, fill = 1 + 2 + 2 + waits + 3 * (1 + waits);
                    int ready = before == FPU_BUSY        ? fsqrt
                                : before == WRITE         ? busy
                                : before == FILL          ? fill
                                : before == FPU_AND_WRITE ? std::max(fsqrt, 1 + busy)
                                                          : 1 + fsqrt;
                    if (!x.synchronizes && before == FPU_BUSY) ready = 1;
                    if (!x.synchronizes && before == FPU_AND_WRITE) ready = 1 + busy;
                    if (!x.synchronizes && before == WRITE_AND_FPU) ready = std::max(2, busy);
                    // One clock of a line fill, or of a write beside FSQRT, may be a part of the instruction
                    const bool open = before == FILL || (!x.synchronizes && before == FPU_AND_WRITE && (ess & 1));
                    const std::string name = std::string(kBeforeNames[before]) + ", " + x.name + ", " +
                                             std::to_string(waits) + " wait states" + (ess & 1 ? ", ESS" : "") +
                                             (ess & 2 ? ", stack not cachable" : "");
                    if (!check(name, "the wait comes first", t == ready + own || (open && t == ready + own - 1), 1)) {
                        printf("    got %d, want %d\n", t, ready + own);
                    }
                }
            }
        }
    }
    m->superscalar(false);
    m->waits(0);
    m->control(kCaches);
    m->cacheMode(1);
    resetRegisters();
    restoreData(0x00040004);
}

// An FP instruction that finds the FPU busy waits first, and takes then what it takes alone, however many operands it
// has and wherever they are
void testFpuWait() {
    static const uint16_t kFpu[] = {
        0x0000, 0x0422, 0x5c00,                         // FMOVE.X FP0,FP0, FADD.X FP1,FP0, FMOVECR
        0x4000, 0x4400, 0x4800, 0x5000, 0x5400, 0x5800, // FMOVE.<fmt> <ea>,FP0
        0x4422, 0x5420, 0x4438, 0x5404,                 // FADD.S, FDIV.D, FCMP.S, FSQRT.D
        0x6000, 0x6400, 0x6800, 0x7000, 0x7400, 0x7800, // FMOVE.<fmt> FP0,<ea>
        0xd080, 0xd0c0, 0xd0ff, 0xf080, 0xf0c0, 0xf0ff, 0xe003, 0xe0ff, // FMOVEM.X of 1, 2 and 8
        0x9000, 0x8800, 0x9800, 0x9c00, 0xb000, 0xa800, 0xb800, 0xbc00, // FMOVEM of 1 to 3 control registers
    };
    long count = 0;
    m->control(kCaches);
    for (int setting = 0; setting < 3; setting++) { // hits; write-through with 3 wait states; noncachable with 10
        m->cacheMode(setting == 0 ? 1 : setting == 1 ? 0 : 2);
        m->waits(setting == 0 ? 0 : setting == 1 ? 3 : 10);
        resetRegisters();
        restoreData(0xc0c0c0c0);
        for (uint16_t op = 0xf200; op < 0xf380; op++) {
            if (op >= 0xf240 && op < 0xf300) continue; // FBcc: testFpuOverlap(); FScc: an exception
            for (uint16_t command : kFpu) {
                resetRegisters();
                for (int r = 0; r < 7; r++) m->start.a[r] = kData + 0x200 + 0x20 * (uint32_t)r;
                Words w = {op, command, 0, 0, 0, 0};
                if (op >= 0xf300) w = {op, 0, 0, 0, 0}; // FSAVE, FRESTORE
                if (m->fpu.pendingException()) m->execute({0xf327});
                // Two NOPs: the words are then at the same address as after FSQRT, for the PC-relative modes
                const int own = clocksWithMiss(join({kNop, kNop}, w), 3, true);
                if (m->vector()) {
                    if (op >= 0xf300) break;
                    continue;
                }
                if (m->fpu.pendingException()) m->execute({0xf327});
                const int t = clocksWithMiss(join(kFsqrt, w), 2, true);
                char name[24];
                snprintf(name, sizeof name, "%04x %04x", op, w[1]);
                check(std::string(name) + " after FSQRT" + (setting == 0 ? "" : setting == 1 ? ", w = 5" : ", w = 12"),
                      "clocks", t, own + fsqrtClocks() - 1);
                count++;
                if (m->bus.written) {
                    resetRegisters();
                    restoreData(0xc0c0c0c0);
                }
                if (op >= 0xf300) break;
            }
        }
    }
    printf("  %ld FP instructions after FSQRT\n", count);
    check("FP instructions", "after FSQRT", count > 3000, 1);
    if (m->fpu.pendingException()) m->execute({0xf327});
    resetFpu();
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    restoreData(0x00040004);
}

// The rules do not depend on how the core gets at the memory: with the caches, the store buffer, the translation and
// the fast pages on and off in every combination, instructions with several bus cycles take their row and 10.3's times.
// With the instruction cache off there are also the fetches: at most their time, and that of the writes they wait for
void testSettings() {
    enum Kind { WRITES, READS, FP_WRITES, FP_READS, LOCKED, LINE };
    static const struct {
        const char* name;
        Words words;
        Kind kind;
        int own, cycles;
    } kOps[] = {
        {"MOVEM.L D0-A7,(A1)", {0x48d1, 0xffff}, WRITES, 16, 16},
        {"MOVEM.L D0-D2,(A1)", {0x48d1, 0x0007}, WRITES, 3, 3},
        {"MOVEM.L (A1),D0-D7", {0x4cd1, 0x00ff}, READS, 8, 8},
        {"FMOVEM.X FP0-FP7,(A1)", {0xf211, 0xf0ff}, FP_WRITES, 25, 24},
        {"FMOVEM.X (A1),FP0-FP7", {0xf211, 0xd0ff}, FP_READS, 25, 24},
        {"TAS (A1)", {0x4ad1}, LOCKED, 17, 2},
        {"CAS.L D2,D3,(A1)", {0x0ed1, 0x00c2}, LOCKED, 19, 2},
        {"MOVE16 (A1)+,(A2)+", {0xf621, 0xa000}, LINE, 18, 8},
    };
    const uint32_t root = 0x10000, pointers = 0x10200, pages = 0x10400;
    static const int kModes[] = {0, 1, 3}; // write-through, copyback, noncachable imprecise
    for (int waits = 0; waits < 4; waits += 3) {
        m->waits(waits);
        const int w = 2 + waits;
        for (int mode : kModes) {
            m->bus.put(root, 4, pointers | 0x0a);
            m->bus.put(pointers, 4, pages | 0x0a);
            for (uint32_t p = 0; p < 32; p++) { // the pages of the operands; the others are copyback
                const uint32_t cm = p == kData >> 12 || p == kFar >> 12 ? (uint32_t)mode : 1;
                m->bus.put(pages + 4 * p, 4, p << 12 | cm << 5 | 0x19);
            }
            for (int caches = 0; caches < 8; caches++) {
                const bool eic = caches & 1, edc = caches & 2, esb = caches & 4;
                for (const auto& x : kOps) {
                    const bool isWrite = x.kind == WRITES || x.kind == FP_WRITES;
                    const bool cached = edc && mode != 3;
                    int least = x.own, most = x.own, bus = 0, beside = 0;
                    if (x.kind == LOCKED) {
                        least = most = x.own + 2 * waits;
                    } else if (x.kind == LINE) {
                        least = most = cached ? 11 + 4 * waits : 18 + 8 * waits;
                    } else if (!isWrite) {
                        if (!cached) least = most = x.own + x.cycles * (2 + w);
                    } else if (mode != 1 || !edc) {
                        if (esb) { // README: all pages but the noncachable precise ones, copyback without the cache too
                            const int extra = x.own - x.cycles; // FMOVEM.X: before or after the writes
                            least = most = writesUntil(x.cycles, waits, extra, bus);
                            least = std::min(least, writesUntil(x.cycles, waits, 0, bus) + extra);
                            beside = 3 * w;
                        } else {
                            least = most = x.own + x.cycles * (3 + w);
                        }
                    }
                    int alone[4], withNop[4];
                    for (int access = 0; access < 4; access++) {
                        const bool translated = access & 1, fast = access & 2;
                        resetRegisters();
                        resetFpu();
                        m->start.a[2] = kFar;
                        m->cacheMode(1);
                        m->control(kCaches);
                        restoreData(0xc0c0c0c0);
                        for (uint32_t page = 0; page < 2 && fast; page++) {
                            uint8_t* memory = m->bus.m + 0x10000 * page;
                            m->cpu.setFastPage(true, (int)page, memory, memory);
                        }
                        m68k::Mmu060Registers r;
                        r.tc = (translated ? 0x8000u : 0u) | (uint32_t)mode << 8;
                        r.srp = r.urp = root;
                        if (!m->cpu.setMmu060Registers(r)) check("MMU", "accepted", 0, 1);
                        m->control((edc ? kEdc : 0) | (esb ? kEsb : 0) | (eic ? kEic : 0));
                        const std::vector<int> steps = m->measure(join(x.words, {kNop}), 2);
                        const int t = steps[0];
                        alone[access] = t;
                        withNop[access] = t + steps[1];
                        const int fetches = eic ? 0 : 2 * (2 + w) + beside; // two long words, or one of them
                        const std::string name = std::string(x.name) + (mode == 0   ? ", WT"
                                                                      : mode == 1 ? ", CB"
                                                                                  : ", NC") +
                                                 (eic ? ", EIC" : "") + (edc ? ", EDC" : "") + (esb ? ", ESB" : "") +
                                                 (translated ? ", translated" : "") + (fast ? ", fast page" : "") +
                                                 ", " + std::to_string(waits) + " wait states";
                        if (!check(name, "clocks", t >= least && t <= most + fetches, 1)) {
                            printf("    got %d, want %d to %d\n", t, least, most + fetches);
                        }
                        check(name, "vector", m->vector(), 0);
                        if (fast) { // the same as with calls of the Bus
                            check(name, "clocks as without fast pages", t, alone[access - 2]);
                            check(name, "clocks with a NOP as without them", withNop[access], withNop[access - 2]);
                        }
                        m->cpu.clearFastPages();
                    }
                }
            }
        }
    }
    m->waits(0);
    m->control(kCaches);
    m->cacheMode(1);
    resetRegisters();
    restoreData(0x00040004);
}

// A bit field in memory that is changed: Table 10-16 counts the reads and writes, (4/2) for BFCHG of five bytes, and
// each takes a clock of the row (README). So the first write is handed to the store buffer after as many clocks as
// there are reads, and a NOP waits for the last one
void testBitFieldWrites() {
    static const struct {
        const char* name;
        uint16_t op;
    } kOps[] = {{"BFCHG", 0xead0}, {"BFCLR", 0xecd0}, {"BFSET", 0xeed0}, {"BFINS", 0xefd0}};
    const int nop = clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
    m->cacheMode(0);
    m->control(kCaches);
    for (int waits : {0, 3, 10, 40}) {
        m->waits(waits);
        for (const auto& x : kOps) {
            for (int parts = 1; parts < 3; parts++) {
                resetRegisters();
                m->start.a[0] = kData + 0x200;
                const uint16_t field = (uint16_t)(parts == 2 ? 1 << 6 : 1 << 6 | 8); // {1:32} or {1:8}
                const std::vector<int> t = m->measure({x.op, field, kNop}, 2);
                const char* const size = parts == 2 ? "= 5 Bytes" : "< 5 Bytes";
                const Row& time = row(BIT_FIELD, x.name, size);
                const int own = cell(time, DESTINATIONS, IND);
                const int reads = atoi(strchr(time.cells[columnOf(DESTINATIONS, 9, IND)], '(') + 1);
                const std::string name = std::string(x.name) + (parts == 2 ? " (A0){1:32}, " : " (A0){1:8}, ") +
                                         std::to_string(waits) + " wait states";
                check(name, "bus cycles", m->bus.calls, parts);
                check(name, "clocks", t[0], own);
                check(name, "clocks with the NOP", t[0] + t[1], std::max(own, reads + parts * (2 + waits)) + nop);
            }
        }
    }
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    restoreData(0x00040004);
}

// Access errors in the middle of something else: the 19 clocks of their own row. A read of an operand that fails adds
// 2 + w, also where the row of the instruction holds its bus cycles (README). A cycle of an interrupt's frame or vector
// that fails adds only its wait states, as each cycle of a frame or a vector does
void testAccessErrors() {
    const int row19 = clocksOf(row(EXCEPTION, "Bus Error").cells[0]);
    static const struct {
        const char* name;
        Words words;
    } kReads[] = {
        {"CAS.L D2,D3,(A1)", {0x0ed1, 0x00c2}},
        {"TAS (A1)", {0x4ad1}},
        {"MOVE16 (A1)+,(A2)+", {0xf621, 0xa000}},
        {"ADD.L D0,(A1)", {0xd191}},
    };
    for (int waits = 0; waits < 4; waits += 3) {
        m->waits(waits);
        for (const auto& x : kReads) {
            m->start.a[1] = kFar + 0x400;
            m->start.a[2] = kFar + 0x500;
            m->bus.failAt = kFar + 0x400;
            const int t = m->measure(x.words, 1)[0];
            m->bus.failAt = 0;
            const std::string name =
                std::string(x.name) + ", its read fails with " + std::to_string(waits) + " wait states";
            check(name, "clocks", t, row19 + 2 + 2 + waits);
            check(name, "vector", m->vector(), 2);
        }
    }
    // The interrupt's vector or frame, not in the cache
    m->cacheMode(2);
    m->start.sr = 0x2000;
    for (int waits = 0; waits < 4; waits += 3) {
        m->waits(waits);
        for (int frame = 0; frame < 2; frame++) {
            const std::string name = std::string("interrupt, its ") + (frame ? "frame" : "vector") + " fails with " +
                                     std::to_string(waits) + " wait states";
            m->load({kNop, kNop});
            for (int pass = 0; pass < 2; pass++) { // the first one fills the instruction cache
                m->begin();
                m->bus.failOnce = true;
                m->bus.failAt = frame ? (m->start.ssp - 8) & ~3u : 4 * 28;
                m->bus.calls = 0;
                m->cpu.setIPL(4);
                const int t = m->cpu.step();
                m->cpu.setIPL(0);
                // The interrupt's cycles, the failed one, and those of the access error's frame and vector
                if (pass) check(name, "clocks", t, row19 + waits * m->bus.calls);
                check(name, "vector", m->vector(), 2);
                m->cpu.step();
            }
            m->bus.failAt = 0;
            m->bus.failOnce = false;
        }
    }
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    m->warm();
}


void testMisses() {
    for (int waits = 0; waits < 4; waits++) {
        m->waits(waits);
        const int w = 2 + waits, line = w + 3 * (1 + waits);
        const std::string n = " with " + std::to_string(waits) + " wait states";
        // One access to a line that is not in the cache. m->measure() would bring it in with its first pass, so the
        // line is another one each time
        const auto miss = [&](const char* name, uint16_t op, uint32_t mode, uint32_t cacr, int want) {
            m->control(cacr);
            m->cacheMode(mode);
            m->load({op, kNop});
            for (int pass = 0; pass < 2; pass++) {
                m->start.a[1] = kFar + 0x100 * (uint32_t)pass;
                m->execute({0xf478}); // CPUSHA DC: the data cache is empty
                m->begin();
                const int t = m->cpu.step();
                if (pass) check(name + n, "clocks", t, want);
            }
            resetRegisters();
        };
        miss("copyback, read", 0x2011, 1, kCaches, 1 + 2 + w);
        miss("copyback, write", 0x2280, 1, kCaches, 1 + 2 + w);
        miss("writethrough, read", 0x2011, 0, kCaches, 1 + 2 + w);
        miss("noncachable precise, read", 0x2011, 2, kCaches, 1 + 2 + w);
        miss("noncachable imprecise, read", 0x2011, 3, kCaches, 1 + 2 + w);
        miss("noncachable precise, write", 0x2280, 2, kCaches, 1 + 3 + w);
        miss("noncachable imprecise, write, no buffer", 0x2280, 3, kCaches & ~kEsb, 1 + 3 + w);
        miss("noncachable imprecise, write, buffer", 0x2280, 3, kCaches, 1);
        miss("writethrough, write, buffer", 0x2280, 0, kCaches, 1);
        m->control(kCaches);
        m->cacheMode(1);
        // Two reads: the second one hits another line, the same line, or misses. "All subsequent data cache requests
        // stall until the line is completely fetched" (5-12; 10.3.4): each waits for the x + y + z of the first line,
        // of which the clock of its own instruction may be a part
        for (int second = 0; second < 3; second++) {
            m->load({0x2011, 0x2412, kNop}); // MOVE.L (A1),D0; MOVE.L (A2),D2
            int t = 0;
            for (int pass = 0; pass < 2; pass++) {
                m->execute({0xf478});
                m->execute({0x4ab8, (uint16_t)kData}); // TST.L
                m->start.a[1] = kFar + 0x100 * (uint32_t)pass;
                m->start.a[2] = second == 0 ? kData : m->start.a[1] + (second == 1 ? 4 : 0x40);
                m->begin();
                check("line fill" + n, "clocks", m->cpu.step(), 1 + 2 + w);
                t = m->cpu.step();
            }
            const int rest = 3 * (1 + waits), alone = 1 + 2 + w;
            const int own = second == 2 ? alone : 1;
            static const char* const kSecond[] = {"a hit in another line", "a hit in the same line", "a miss"};
            const std::string name = std::string(kSecond[second]) + " during a line fill" + n;
            if (!check(name, "waits", t == own + rest - 1 || t == own + rest, 1)) {
                printf("    got %d, want %d or %d\n", t, own + rest - 1, own + rest);
            }
            resetRegisters();
        }

        // The instruction cache: 32 NOPs in four lines
        const Words nops(32, kNop);
        m->load(nops);
        uint64_t total[2];
        long calls[2];
        for (int pass = 0; pass < 2; pass++) {
            m->go(Machine::kAt);
            const uint64_t from = m->cpu.cycles();
            m->bus.calls = 0;
            for (int i = 0; i < 32; i++) m->cpu.step();
            total[pass] = m->cpu.cycles() - from;
            calls[pass] = m->bus.calls;
        }
        // What setRegisters() and the words after the last NOP fetch ahead is no part of the rule: only whole lines
        check("instruction cache" + n, "no bus cycles with hits", calls[1], 0);
        check("instruction cache" + n, "clocks for each line",
              total[0] == total[1] + (uint64_t)(calls[0] / 4 * line), 1);
        check("instruction cache" + n, "lines", calls[0] % 4 == 0 && calls[0] >= 12 && calls[0] <= 20, 1);

        // Table searches: three levels, 4 KB pages. The data page is mapped to itself, copyback, as are the others
        const uint32_t root = 0x10000, pointers = 0x10200, pages = 0x10400;
        m->bus.put(root, 4, pointers | 0x0a);
        m->bus.put(pointers, 4, pages | 0x0a);
        for (uint32_t p = 0; p < 32; p++) m->bus.put(pages + 4 * p, 4, p << 12 | 0x39); // copyback, M, U, resident
        const uint32_t entry = pages + 4 * (kFar >> 12);
        static const struct {
            const char* name;
            uint16_t op;
            uint32_t descriptor;
            int row;
        } kSearches[] = {
            {"read, U is set", 0x2011, 0x29, 2},       {"write, U and M are set", 0x2280, 0x39, 2},
            {"write, M must be set", 0x2280, 0x29, 3}, {"write, U and M must be set", 0x2280, 0x21, 3},
            {"read, U must be set", 0x2011, 0x21, 4},
        };
        m->start.a[1] = kFar;
        m->execute({0x4a91}); // TST.L (A1): the line is in the cache
        m68k::Mmu060Registers on;
        on.tc = 0x8000 | 0x100;
        on.srp = on.urp = root;
        for (const auto& s : kSearches) {
            m->load({s.op, kNop});
            m->bus.put(entry, 4, kFar | s.descriptor);
            if (!m->cpu.setMmu060Registers(on)) check("MMU", "accepted", 0, 1);
            m->start.a[1] = kFar;
            m->begin();
            const Miss& x = MISSES[s.row];
            check(std::string("data ATC, ") + s.name + n, "clocks", m->cpu.step(), 1 + x.clocks + x.w * w);
            m->begin();
            check(std::string("data ATC, ") + s.name + n, "clocks with a hit", m->cpu.step(), 1);
            m->cacheMode(1);
        }
        // PLPAR and PLPAW: the 28 clocks of Table 10-24 are taken as those without wait states, with the three reads
        for (int write = 0; write < 2; write++) {
            const std::string plpa = write ? "PLPAW" : "PLPAR";
            const uint16_t op = (uint16_t)(write ? 0xf589 : 0xf5c9);
            m->load({op, kNop, op, kNop}); // the NOP, as the second one uses the An that the first one has changed
            m->bus.put(entry, 4, kFar | 0x39);
            for (int pass = 0; pass < 2; pass++) { // the first one fills the instruction cache
                if (!m->cpu.setMmu060Registers(on)) check("MMU", "accepted", 0, 1);
                m->start.a[1] = kFar;
                m->begin();
                const int miss1 = m->cpu.step();
                m->cpu.step();
                const int hit = m->cpu.step();
                if (!pass) continue;
                check(plpa + ", ATC miss" + n, "clocks", miss1,
                      clocksOf(row(MISCELLANEOUS, "PLPA (ATC miss)").cells[0]) + 3 * waits);
                check(plpa + ", ATC hit" + n, "clocks", hit, clocksOf(row(MISCELLANEOUS, "PLPA (ATC hit)").cells[0]));
            }
            m->cacheMode(1);
        }
        // Instructions: the program goes over the end of a page
        const uint32_t next = 0xa000, instructions = pages + 4 * (next >> 12);
        for (uint32_t a = next - 32; a < next + 32; a += 2) m->bus.put(a, 2, kNop);
        for (int set = 0; set < 2; set++) {
            uint64_t t[2];
            for (int pass = 0; pass < 3; pass++) { // the first one fills the caches
                if (pass < 2) {
                    m->bus.put(instructions, 4, next | (set ? 0x21 : 0x29));
                    if (!m->cpu.setMmu060Registers(on)) check("MMU", "accepted", 0, 1);
                }
                m->go(next - 16);
                const uint64_t from = m->cpu.cycles();
                for (int i = 0; i < 12; i++) m->cpu.step();
                if (pass) t[pass - 1] = m->cpu.cycles() - from;
            }
            const Miss& x = MISSES[set];
            // The first page is searched by setRegisters() or by the first step
            const uint64_t extra = t[0] - t[1], one = (uint64_t)(x.clocks + x.w * w);
            const uint64_t first = (uint64_t)(MISSES[0].clocks + MISSES[0].w * w);
            check(std::string("instruction ATC, ") + (set ? "U must be set" : "U is set") + n, "clocks",
                  extra == one || extra == one + first, 1);
            if (extra != one && extra != one + first) {
                printf("    got %ld, want %ld or %ld\n", (long)extra, (long)one, (long)(one + first));
            }
        }
        m->cacheMode(1);
        resetRegisters();
    }
    m->waits(0);
    m->warm();

    // Misaligned operands: with hits, in one line and over the end of one
    static const struct {
        const char* name;
        uint16_t op;
        int size, more;
    } kMisaligned[] = {
        {"MOVE.L (A1),D0", 0x2011, 4, MISALIGNED_READ}, {"MOVE.L D0,(A1)", 0x2280, 4, MISALIGNED_WRITE},
        {"OR.L D0,(A1)", 0x8191, 4, MISALIGNED_WRITE},  {"MOVE.W (A1),D0", 0x3011, 2, MISALIGNED_READ},
        {"MOVE.W D0,(A1)", 0x3280, 2, MISALIGNED_WRITE}, {"NOT.W (A1)", 0x4651, 2, MISALIGNED_WRITE},
        {"MOVE.B (A1),D0", 0x1011, 1, 0},
    };
    // MOVEM: each register is an operand
    for (uint32_t offset = 0; offset < 16; offset++) {
        for (int isLong = 0; isLong < 2; isLong++) {
            const uint32_t mis = offset % (isLong ? 4 : 2) != 0;
            const std::string name =
                std::string("MOVEM") + (isLong ? ".L" : ".W") + " of 3 at " + std::to_string(offset);
            m->start.a[1] = kData + 0x100 + offset;
            check(name + ", load", "clocks", m->measure({(uint16_t)(0x4c91 | isLong << 6), 0x0070}, 1)[0],
                  clocksOf(row(LEA_PEA_MOVEM, "MOVEM Mem->Reg").cells[0], 3) + (mis ? 3 * MISALIGNED_READ : 0));
            check(name + ", store", "clocks", m->measure({(uint16_t)(0x4891 | isLong << 6), 0x0070}, 1)[0],
                  clocksOf(row(LEA_PEA_MOVEM, "MOVEM Reg->Mem").cells[0], 3) + (mis ? 3 * MISALIGNED_WRITE : 0));
        }
    }
    for (uint32_t mode = 0; mode < 2; mode++) {
        m->cacheMode(mode);
        m->warm();
        for (const auto& o : kMisaligned) {
            for (uint32_t offset = 0; offset < 16; offset++) {
                m->start.a[1] = kData + 0x100 + offset;
                const std::vector<int> t = m->measure({o.op}, 1);
                const std::string name = std::string(o.name) + " at " + std::to_string(offset) +
                                         (mode ? "" : ", writethrough");
                check(name, "clocks", t[0], 1 + (offset % (uint32_t)o.size ? o.more : 0));
            }
        }
    }
    m->cacheMode(1);
    resetRegisters();
    // An instruction that synchronizes waits for the write in the buffer; one that uses no bus does not
    m->waits(3);
    m->cacheMode(3);
    m->control(kCaches);
    m->start.a[1] = kFar;
    std::vector<int> t = m->measure({0x2280, kNop}, 2);
    check("MOVE.L D0,(A1); NOP", "the write is in the buffer", t[0], 1);
    check("MOVE.L D0,(A1); NOP", "the NOP waits", t[1] > 9, 1);
    t = m->measure({0x2280, 0xd481}, 2);
    check("MOVE.L D0,(A1); ADD.L D1,D2", "no wait", t[1], 1);
    // The time of the bus goes with the counter: another time base is no reason to wait
    for (int back = 0; back < 2; back++) {
        const Words w = {0x2280, 0xd481, kNop};
        const int normal = m->measure(w, 3)[2];
        m->begin();
        m->cpu.step();
        const uint64_t cycles = back ? m->cpu.cycles() - 1000 : m->cpu.cycles() + 1000;
        m->cpu.setCycles(cycles);
        check("setCycles() with a write in the buffer", "cycles()", m->cpu.cycles() == cycles, 1);
        m->cpu.step();
        check("setCycles() with a write in the buffer", back ? "clocks, counter back" : "clocks, counter forward",
              m->cpu.step(), normal);
    }
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
}

} // namespace

// --- A change/use stall and the waits for the bus, the store buffer, a line fill and the FPU (README): the stall lies
// before the operands of the instruction, so it overlaps each wait for what was there before, and only what is longer
// counts. It does not overlap the waits for the instruction's own writes. Programs that mix them all, against a model
// with one time line. Where the README leaves a clock open the model has more than one state, and each step has to
// fit one of them

// Whether a stall that counts also moves the instruction's own bus cycles and buffered writes (the third argument). The
// operation of the FPU comes after the stall in any case
bool stallMovesOperands = true;

enum Bus060 { NO_BUS, HIT, FILL, UNCACHED, BUFFERED, LOCKED_BUS };

struct Step : Ins {
    Bus060 bus = NO_BUS;
    int writes = 0;            // BUFFERED: how many
    int line = -1;             // the line that may not be in the cache
    bool isFpu = false, synchronizes = false;
    int fpuClocks = 0;         // that the FPU is busy
};

struct TimeLine {
    int now = 0, bus = 0, fill = 0, fpu = 0; // the end of the last step; when each is free
    bool operator==(const TimeLine& o) const {
        return now == o.now && bus == o.bus && fill == o.fill && fpu == o.fpu;
    }
};

// One step that starts at `start`, with `own` clocks and no stall
TimeLine advance(const Step& i, bool misses, const TimeLine& s, int start, int own, int waits) {
    const int w = 2 + waits;
    TimeLine e = s;
    int now = start;
    const auto until = [&](int when) { now = std::max(now, when); };
    if (i.isFpu || i.synchronizes) until(s.fpu);
    if (i.synchronizes) until(std::max(s.bus, s.fill));
    int cycles = 0;
    switch (i.bus) {
    case NO_BUS: break;
    case HIT: until(s.fill); break;
    case FILL: case UNCACHED:
        until(s.fill);
        if (i.bus == UNCACHED || misses) {
            until(s.bus);
            cycles = 2 + w;
        }
        break;
    case BUFFERED:
        until(s.fill);
        for (int k = 0; k < i.writes; k++) {
            now += k;
            until(e.bus - 3 * w); // more than three writes wait: some of them may be its own
            e.bus = std::max(now, e.bus) + w;
            now -= k;
        }
        break;
    case LOCKED_BUS: cycles = 2 * waits; break;
    }
    if (i.isFpu) e.fpu = now + i.fpuClocks;
    e.now = now + own + cycles;
    return e;
}

struct StallWriter {
    Random& r;
    uint32_t a[6], d[3]; // the values of A1 to A5 (from 1) and of D1 and D2
    Step i;

    // (An), (An)+, (d16,An) or (0,An,Dn*scale); A1: write-through, A2: hits, A3: lines that come, A4: noncachable
    Ea address(int base, int extWords, uint32_t at, uint32_t& where) {
        const int k = r.below(6), xi = 1 + r.below(2), scale = r.below(4);
        const bool isLong = r.below(3) != 0;
        const Mode e = k < 3 ? IND : k == 3 ? POST : k == 4 ? D16 : INDEX;
        const Ea x = ea(e, base, at + 2 + 2 * (uint32_t)extWords, 4, xi, scale, isLong, 0);
        where = a[base] + (e == INDEX ? d[xi] << scale : 0);
        if (e == POST) a[base] += 4;
        i.addresses.push_back(x);
        i.memory = true;
        return x;
    }
    void op(const char* name, const char* c, int code, const Words& ext, int clocks) {
        i.name = name;
        i.c = classOf(c);
        i.words = join({(uint16_t)code}, ext);
        i.clocks = clocks;
        for (const Ea& e : i.addresses) {
            i.name += std::string(" ") + kModeNames[e.mode];
            if (e.base >= 0) i.name += " A" + std::to_string(e.base - 8);
        }
    }
    static uint32_t pointer(int base, int k) {
        static const uint32_t kFrom[] = {0, 0x01000000 + kFar, kData + 0x200, kMiss, 0x02000000 + kData + 0x600};
        return kFrom[base] + (base == 3 ? 20u : 12u) * (uint32_t)k;
    }

    Step make(uint32_t at) {
        i = Step();
        const int kind = r.below(24);
        uint32_t where = 0;
        if (kind < 5) { // MOVE.L D0,<mem> to the store buffer
            const Ea e = address(1, 0, at, where);
            op("write", "MOVE Ry,", 0x2000 | (e.field & 7) << 9 | (e.field & 0x38) << 3, e.ext,
               cell(row(MOVE_L, "Dn"), DESTINATIONS, e.mode));
            i.bus = BUFFERED;
            i.writes = 1;
            i.a = 0;
            i.storesLong = true;
        } else if (kind == 5) { // MOVEM.L <list>,(A1)
            i.writes = 1 + r.below(12);
            i.addresses.push_back(ea(IND, 1, at));
            i.memory = true;
            op("MOVEM.L to", "MOVEM", 0x48d1, {(uint16_t)((1 << i.writes) - 1)},
               clocksOf(row(LEA_PEA_MOVEM, "MOVEM Reg->Mem").cells[0], i.writes));
            i.name += ", " + std::to_string(i.writes);
            i.bus = BUFFERED;
        } else if (kind < 11) { // MOVE.L <mem>,D6: a hit, a line that may have to come, or not in the cache
            const int base = kind < 7 ? 2 : kind < 9 ? 3 : 4;
            const Ea e = address(base, 0, at, where);
            op(base == 2 ? "hit" : base == 3 ? "line" : "uncached read", "MOVE,Rx", 0x2c00 | e.field, e.ext,
               clocksOf(row(MOVE_L, kModeNames[e.mode]).cells[0]));
            i.bus = base == 2 ? HIT : base == 3 ? FILL : UNCACHED;
            if (base == 3) i.line = (int)(where - kMiss) / 16;
            i.result = 6;
            i.bypass = i.longResult = true;
        } else if (kind < 15) { // ADDQ.L #4,An or Dn
            const int g = r.below(6);
            if (g < 4) {
                a[1 + g] += 4;
                op("ADDQ.L An", "ADDQ", 0x5889 + g, {}, 1);
                i.b = i.result = 9 + g;
                i.name += " A" + std::to_string(1 + g);
            } else {
                const int x = g - 3;
                if (d[x] >= 12) d[x] = 0; // only 0 to 12: MOVEQ then
                else d[x] += 4;
                if (d[x]) {
                    op("ADDQ.L Dn", "ADDQ", 0x5880 | x, {}, 1);
                    i.b = x;
                } else {
                    op("MOVEQ", "MOVEQ", 0x7000 | x << 9, {}, 1);
                    i.writer = OPTIMIZED;
                }
                i.result = x;
                i.longResult = true;
                i.name += " D" + std::to_string(x);
            }
        } else if (kind < 17) { // MOVEA.L (xxx).W,An
            const int base = 1 + r.below(4), k = r.below(8);
            a[base] = pointer(base, k);
            Ea e;
            e.mode = ABSW;
            e.field = 0x38;
            e.ext = {(uint16_t)(kPointers + 32 * (base - 1) + 4 * k)};
            i.addresses.push_back(e);
            i.memory = true;
            op("MOVEA.L", "MOVEA", 0x2040 | base << 9 | e.field, e.ext, clocksOf(row(MOVE_L, "(xxx).W").cells[1]));
            i.name += " to A" + std::to_string(base);
            i.bus = HIT;
            i.result = 8 + base;
            i.writer = LOAD_OF_AN;
            i.bypass = true;
        } else if (kind == 17) {
            op("FSQRT.X", "FSQRT", 0xf200, {0x0404}, 1);
            i.isFpu = true;
            i.fpuClocks = clocksOf(row(FPU, "FSQRT").cells[0]);
        } else if (kind == 18) {
            op("FADD.X", "FADD, FDADD, FSADD", 0xf200, {0x0522}, 1);
            i.isFpu = true;
            i.fpuClocks = clocksOf(row(FPU, "FADD").cells[0]);
        } else if (kind < 21) { // FADD.S <mem>,FP3
            const Ea e = address(2, 1, at, where);
            op("FADD.S", "FADD, FDADD, FSADD", 0xf200 | e.field, join({0x45a2}, e.ext), 1);
            i.isFpu = true;
            i.fpuClocks = clocksOf(row(FPU, "FADD").cells[columnOf(FPU_COLUMNS, 10, e.mode)]);
            i.bus = HIT;
        } else if (kind == 21) {
            i.synchronizes = true;
            if (r.below(2)) {
                op("NOP", "NOP", kNop, {}, clocksOf(row(MISCELLANEOUS, "NOP").cells[0]));
            } else {
                // Not cachable: a locked access takes its line out of the cache
                i.addresses.push_back(ea(IND, 4, at));
                i.memory = true;
                op("TAS", "TAS", 0x4ad4, {}, clocksOf(row(SINGLE, "TAS").cells[1]));
                i.bus = LOCKED_BUS;
            }
        } else { // ADD.L D6,D7
            op("ADD.L D6,D7", "ADD", 0xde86, {}, 1);
            i.a = 6;
            i.b = i.result = 7;
            i.longResult = true;
        }
        return i;
    }
};

struct Seen {
    long absorbed = 0, counted = 0, partly = 0, beside = 0;
} seen;

void add(std::vector<TimeLine>& to, const TimeLine& e) {
    if (std::find(to.begin(), to.end(), e) == to.end()) to.push_back(e);
}

// What a step waits because of the instructions before it: the clocks that it would not take on a free machine
int waitsForOthers(const Step& i, bool misses, const TimeLine& s, int waits) {
    TimeLine idle;
    idle.now = s.now;
    return advance(i, misses, s, s.now, i.clocks, waits).now - advance(i, misses, idle, s.now, i.clocks, waits).now;
}

// The step at a time line, with a stall: all time lines after it
void advanceAll(const Step& i, bool misses, const TimeLine& s, int stall, int waits, bool beside,
                std::vector<TimeLine>& to) {
    // Beside another one it takes no clock of its own. Its operand comes in the clock of the first one, or after it
    for (int early = 0; early < (beside ? 2 : 1); early++) {
        const int own = beside ? early : i.clocks, start = s.now - early;
        TimeLine e = advance(i, misses, s, start + (stallMovesOperands ? stall : 0), own, waits);
        int counts = 0; // the part of the stall that the operands do not know of
        if (!stallMovesOperands) {
            TimeLine idle;
            idle.now = start;
            counts = std::max(0, advance(i, misses, idle, start, own, waits).now + stall - e.now);
        }
        const int end = e.now;
        e.now = std::max(e.now + counts, s.now);
        if (i.isFpu) e.fpu += counts; // the operation itself comes after the stall in any case
        if (i.bus == FILL && misses) {
            e.fill = e.bus = end + 3 * (1 + waits);
            add(to, e);
            e.fill = e.bus = e.fill - 1; // its first clock may be the last one of the instruction
        }
        add(to, e);
    }
}

bool followsTimeLine(const std::vector<Step>& p, const std::vector<int>& t, bool ess, int waits, std::string& why) {
    std::vector<TimeLine> states(1);
    Changes c;
    std::vector<bool> valid(64, false);
    int now = 0;
    for (size_t i = 0; i < p.size(); i++) {
        const auto missesOf = [&](const Step& x) { return x.line >= 0 && !valid[(size_t)x.line]; };
        const auto fits = [&](std::vector<TimeLine>& all, size_t k) {
            std::vector<TimeLine> good;
            std::string wanted;
            for (const TimeLine& e : all) {
                if (e.now == now + t[k]) add(good, e);
                const std::string x = std::to_string(e.now - now);
                if (wanted.find(" " + x + ",") == std::string::npos) wanted += " " + x + ",";
            }
            if (good.empty()) {
                why = "instruction " + std::to_string(k) + " takes " + std::to_string(t[k]) + ", want" + wanted;
            }
            all = good;
            now += t[k];
            return !good.empty();
        };
        const Stalls stalls = c.stall(p[i]);
        std::vector<TimeLine> next;
        const int from = now;
        for (const TimeLine& s : states) {
            for (int n = 0; n < 4; n++) {
                if (stalls >> n & 1) advanceAll(p[i], missesOf(p[i]), s, n, waits, false, next);
            }
        }
        if (stalls & ~1u) {
            // How often a stall does not count, or only a part of it
            const int before = waitsForOthers(p[i], missesOf(p[i]), states[0], waits);
            const int n = stalls & 8 ? 3 : stalls & 4 ? 2 : 1;
            (before >= n ? seen.absorbed : before ? seen.partly : seen.counted)++;
        }
        if (!fits(next, i)) return false;
        states = next;
        if (p[i].line >= 0) valid[(size_t)p[i].line] = true;
        Changes after;
        after.add(p[i]);
        if (ess && i + 1 < p.size() && pairs(p[i], p[i + 1])) {
            const Step& q = p[i + 1];
            const Stalls own = c.stall(q);
            const int late = now - from - p[i].clocks; // what the first one has waited or stalled
            std::vector<TimeLine> pair;
            bool alone = false;
            for (const TimeLine& s : states) {
                // Not beside while a line comes, if it has an operand in memory
                if (q.memory && s.fill > s.now) {
                    alone = true;
                    continue;
                }
                for (int n = 0; n < 4; n++) {
                    if (own >> n & 1) advanceAll(q, missesOf(q), s, std::max(0, n - late), waits, true, pair);
                }
            }
            const int again = now;
            if (!pair.empty() && fits(pair, i + 1)) {
                states = pair;
                if (q.line >= 0) valid[(size_t)q.line] = true;
                after.add(q);
                seen.beside++;
                i++;
            } else if (!alone) {
                return false;
            } else {
                now = again;
            }
        }
        c = after;
    }
    return true;
}

void stallSetup() {
    resetRegisters();
    restoreData(0x40404040); // 3.0 in single precision
    for (int base = 1; base < 5; base++) {
        for (int k = 0; k < 8; k++) {
            m->bus.put(kPointers + 32 * (uint32_t)(base - 1) + 4 * (uint32_t)k, 4, StallWriter::pointer(base, k));
        }
    }
    m->control(kCaches);
    m68k::Mmu060Registers page;
    page.tc = 1 << 8;
    page.dtt0 = 0x0100c000; // $01xxxxxx is write-through, $02xxxxxx noncachable and precise, the rest copyback
    page.dtt1 = 0x0200c040;
    if (!m->cpu.setMmu060Registers(page)) check("DTT0", "accepted", 0, 1);
    m->warm();
}

// Clocks of the last of `count` instructions
int lastOf(const Words& w, int count) {
    for (int pass = 0; pass < 2; pass++) {
        for (uint32_t line = 0; line < 32; line++) invalidate(0xf448, kMiss + 16 * line);
        resetFpu();
        m->load(w);
        m->begin();
        int last = 0;
        for (int i = 0; i < count; i++) last = m->cpu.step();
        if (pass) return last;
    }
    return 0;
}

void testStallExamples() {
    stallSetup();
    resetRegisters();
    for (int base = 1; base < 5; base++) m->start.a[base] = StallWriter::pointer(base, 0);
    const uint16_t kMoveq = 0x7200, kWrite = 0x2280; // MOVEQ #0,D1; MOVE.L D0,(A1)
    const auto addq = [](int an) { return (uint16_t)(0x5888 | an); };
    const Words four = {kWrite, kWrite, kWrite, kWrite}, sqrt = {0xf200, 0x0404}, add = {0xf200, 0x0522};
    const Words fadd = {0xf212, 0x45a2}; // FADD.S (A2),FP3
    const int op = clocksOf(row(FPU, "FADD").cells[0]);
    struct Example {
        const char* name;
        int waits;
        Words first;
        int count, an;
        Words last;
        int stalled, free; // clocks of the last one after ADDQ.L #4,An and after MOVEQ
    };
    const std::vector<Example> kExamples = {
        // 4 x 12 clocks of bus from clock 0; at 5 the fifth write waits until 36 are left, at 12
        {"a full store buffer", 10, four, 4, 1, {kWrite}, 8, 8},
        {"a store buffer with room", 10, {kWrite}, 1, 1, {kWrite}, 3, 1},
        // The write has the bus until 12; from 2 on 10 clocks, 1 and 2 + 12
        {"the bus", 10, {kWrite}, 1, 4, {0x2c14}, 25, 25},
        {"a free bus", 10, {kNop}, 1, 4, {0x2c14}, 17, 15},
        // The FPU is busy until 68, or 3; from 2 on
        {"the FPU", 0, sqrt, 1, 2, fadd, 67, 67},
        {"the FPU for one clock", 0, add, 1, 2, fadd, std::max(1 + op - 2, 3), 1 + op - 2},
        {"a free FPU", 0, {kNop}, 1, 2, fadd, 3, 1},
        // 25 clocks for 16 writes through a buffer of 4 at 2 clocks each: all of the waits are for its own writes
        {"MOVEM.L D0-A7,(A1)", 0, {kNop}, 1, 1, {0x48d1, 0xffff}, 27, 25},
    };
    for (const Example& e : kExamples) {
        m->waits(e.waits);
        check(e.name, "clocks after ADDQ.L #4,An", lastOf(join(join(e.first, {addq(e.an)}), e.last), e.count + 2),
              e.stalled);
        check(e.name, "clocks after MOVEQ", lastOf(join(join(e.first, {kMoveq}), e.last), e.count + 2), e.free);
    }
    // A line fill: the rest of the line is longer than any stall
    m->waits(10);
    const int with = lastOf({0x2c13, addq(2), 0x2c12}, 3), without = lastOf({0x2c13, kMoveq, 0x2c12}, 3);
    check("a line fill", "clocks after ADDQ.L #4,An as after MOVEQ", with, without);
    check("a line fill", "more than a stall", without > 3, 1);
    // A stall that no wait holds moves what the instruction leaves on the bus: the next one waits as long as without it
    if (stallMovesOperands) {
        check("NOP after a buffered write", "clocks with a stall before the write as without",
              lastOf({kNop, addq(1), kWrite, kNop}, 4), lastOf({kNop, kMoveq, kWrite, kNop}, 4));
        check("a hit after a miss", "clocks with a stall before the miss as without",
              lastOf({kNop, addq(3), 0x2c13, 0x2c12}, 4), lastOf({kNop, kMoveq, 0x2c13, 0x2c12}, 4));
    }
    m->waits(0);
}

// PULSE: 1 clock in the pOEP only, and it waits for nothing (README: section 10 has no row for it)
void testPulse() {
    const uint16_t kPulse = 0x4acc, kMoveq = 0x7200, kWrite = 0x2280; // MOVEQ #0,D1; MOVE.L D0,(A1)
    stallSetup();
    resetRegisters();
    for (int base = 1; base < 5; base++) m->start.a[base] = StallWriter::pointer(base, 0);
    m->waits(10);
    check("PULSE", "clocks after a NOP", lastOf({kNop, kPulse}, 2), 1);
    // SUB.L, CMP.L, ADD.L, AND.L, MOVE.L D1,D2. Without a row of its own PULSE would take its time from the next word, as
    // an FPU command word; with 0 there (as after the last opcode here) that is 1 clock too, so other words are needed
    for (uint16_t next : {0x9481, 0xb481, 0xd481, 0xc481, 0x2401})
        check("PULSE", "clocks before an instruction", lastOf({kNop, kPulse, next}, 2), 1);
    check("PULSE", "clocks after a buffered write", lastOf({kNop, kWrite, kPulse}, 3), 1);
    check("PULSE", "clocks after a line miss", lastOf({kNop, 0x2c13, kPulse}, 3), 1);
    check("PULSE", "clocks after FSQRT", lastOf(join(kFsqrt, {kPulse}), 2), 1);
    check("NOP", "clocks after FSQRT and PULSE", lastOf(join(kFsqrt, {kPulse, kNop}), 3),
          lastOf(join(kFsqrt, {kMoveq, kNop}), 3));
    m->superscalar(true);
    check("MOVEQ", "clocks beside MOVEQ #0,D2", lastOf({kNop, 0x7400, kMoveq}, 3), 0);
    check("PULSE", "clocks after MOVEQ, ESS", lastOf({kNop, kMoveq, kPulse}, 3), 1);
    check("MOVEQ", "clocks after PULSE, ESS", lastOf({kNop, kPulse, kMoveq}, 3), 1);
    check("PULSE", "clocks after FSQRT, ESS", lastOf(join(kFsqrt, {kPulse}), 2), 1);
    m->superscalar(false);
    m->waits(0);
}

void testStallAndWaits(int count, uint32_t seed) {
    int shown = 0;
    static const int kWaits[] = {0, 1, 3, 10};
    for (int n = 0; n < count; n++) {
        Random r = {(seed + (uint32_t)n) * 2654435761u | 1};
        for (int i = 0; i < 10; i++) r.next();
        const bool ess = n & 1;
        const int waits = kWaits[r.below(4)];
        StallWriter x = {r, {0, 0, 0, 0, 0, 0}, {0, 4, 8}, Step()};
        resetRegisters();
        for (int base = 1; base < 5; base++) m->start.a[base] = x.a[base] = StallWriter::pointer(base, r.below(8));
        m->start.d[0] = 0x40404040;
        m->start.d[1] = 4;
        m->start.d[2] = 8;
        m->superscalar(ess);
        std::vector<Step> p;
        Words w;
        const int length = 3 + r.below(12);
        for (int i = 0; i < length; i++) {
            p.push_back(x.make(Machine::kAt + 2 * (uint32_t)w.size()));
            w = join(w, p.back().words);
        }
        Step nop; // waits for all that is left
        nop.name = "NOP";
        nop.words = {kNop};
        nop.c = classOf("NOP");
        nop.synchronizes = true;
        nop.clocks = clocksOf(row(MISCELLANEOUS, "NOP").cells[0]);
        p.push_back(nop);
        w = join(w, nop.words);
        m->waits(waits);
        m->load(w);
        std::vector<int> t;
        for (int pass = 0; pass < 2; pass++) {
            for (uint32_t line = 0; line < 32; line++) invalidate(0xf448, kMiss + 16 * line);
            resetFpu();
            m->begin();
            t.clear();
            for (size_t i = 0; i < p.size(); i++) t.push_back(m->cpu.step());
            if (!pass) m->cpu.step();
        }
        std::string why;
        checks++;
        if (!followsTimeLine(p, t, ess, waits, why)) {
            failures++;
            if (shown++ < 12) {
                printf("  stall program %u, %d wait states%s: %s\n", seed + (uint32_t)n, waits, ess ? ", ESS" : "",
                       why.c_str());
                for (size_t i = 0; i < p.size(); i++) printf("    %2d  %s\n", t[i], p[i].name.c_str());
            }
        }
    }
    if (shown > 12) printf("  %d stall programs have failed\n", shown);
    printf("  stalls: %ld inside a wait, %ld partly, %ld count in full; %ld pairs\n", seen.absorbed, seen.partly,
           seen.counted, seen.beside);
    check("stall programs", "stalls inside a wait, in part inside one, and outside, and pairs",
          count < 1000 || (seen.absorbed && seen.partly && seen.counted && seen.beside), 1);
    m->superscalar(false);
    m->waits(0);
    m->cacheMode(1);
    resetRegisters();
    restoreData(0x00040004);
}

int main(int argc, char** argv) {
    std::unique_ptr<Machine> machine(new Machine);
    m = machine.get();
    if (!m->ready) {
        printf("FAIL: no 68060 in this build\n");
        return 1;
    }
    known.assign(0x10000, Known());
    resetRegisters();
    m->control(kCaches);
    m->cacheMode(1);
    {
        m68k::ControlRegisters c; // MOVES in supervisor data space
        m->cpu.getControlRegisters(c);
        c.sfc = c.dfc = 5;
        if (!m->cpu.setControlRegisters(c)) check("SFC", "accepted", 0, 1);
    }
    fillData(0x00040004);
    testMoves();
    testStandard();
    testOthers();
    fillData(0x00040004);
    testBranches();
    testExceptions();
    fillData(0x00040004);
    testFpu();
    fillData(0x00040004);
    testExamples();
    testIndexes();
    testBranchPairs();
    testOpwords();
    for (uint32_t v = 2; v < 4; v++) m->bus.put(4 * v, 4, kHandlers + 16 * v); // a MOVE16 has written to address 0
    m->warm();
    testLeftovers();
    testReset();
    fillData(0x00040004);
    testMisses();
    testLineFill();
    testFillOpwords();
    testAddressRegisters();
    testResults();
    testNewSr();
    testUnchangedResults();
    testWriteInFill();
    testDoubleFault();
    testBacklog();
    testStoreBuffer();
    testSynchronizing();
    testFpuWait();
    testSettings();
    testBitFieldWrites();
    testAccessErrors();
    if (argc > 3) stallMovesOperands = atoi(argv[3]) != 0;
    testStallExamples();
    testPulse();
    testStallAndWaits(argc > 1 ? atoi(argv[1]) : 6000, argc > 2 ? (uint32_t)strtoul(argv[2], nullptr, 0) : 1);
    testRandom(argc > 1 ? atoi(argv[1]) : 6000, argc > 2 ? (uint32_t)strtoul(argv[2], nullptr, 0) : 1);
    printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
