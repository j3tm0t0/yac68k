// The clocks of short sequences in the core beside those that were measured on an X68030 (a real MC68030 of 25 MHz,
// with an MC68882, both caches on with write allocation, no burst, no translation) and those of the manuals: the MC68030
// User's Manual (UM30), section 11, and Table 8-3 of the MC68881/MC68882 User's Manual (UM81) for the FPU. README, "The 68030 beside a
// real one", has the same table and says what the differences are.
//
// The wait states of the computer and the operands of the sequences are not known, and not always the exact form. So the
// integer sequences run with several bus classes, and the comment of a row says what was assumed.
//
// A sequence stands 16 times in a loop. The clocks of 3 passes are subtracted from those of 13, so that what comes before
// the loop and after it does not count. With and without fast pages and the memory of setBlockMemory().
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

namespace {

const uint32_t CODE = 0x1000, DATA = 0x7000, STACK = 0x9000, END = 0x20000; // END: not in a fast page
const int COPIES = 16, PASSES = 10;

alignas(4) uint8_t ram[0x20000];
alignas(16) unsigned char blocks[m68k::Cpu::MIN_BLOCK_MEMORY];
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(0)];
int failures = 0, runs = 0;

class Computer : public m68k::Bus {
public:
    m68k::Cpu cpu;
    m68k::Mc68881 fpu;
    uint64_t end = 0;  // the clock at the write to END
    int program = 0;   // reads of the code
    int dataReads = 0; // the others
    uint32_t fail = 0; // a bus error at the next read of this address

    Computer() : cpu(this), fpu(m68k::FpuModel::MC68882) {}

    uint32_t read(uint32_t a, int size) {
        (a >= CODE && a < DATA ? program : dataReads)++;
        if (fail && a == fail) {
            fail = 0;
            cpu.busError(a, false, 5);
        }
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % sizeof ram];
        return v;
    }
    void write(uint32_t a, int size, uint32_t v) {
        if (a == END) {
            end = cpu.cycles();
            cpu.endRun();
            return;
        }
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) % sizeof ram] = (uint8_t)v;
    }
    uint8_t read8(uint32_t a, int) override { return (uint8_t)read(a, 1); }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)read(a, 2); }
    uint32_t read32(uint32_t a, int) override { return read(a, 4); }
    void write8(uint32_t a, uint8_t v, int) override { write(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { write(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { write(a, 4, v); }

    // Both chips have the same clock
    void passTime() {
        fpu.addCycles((uint32_t)(cpu.cycles() - last_));
        last_ = cpu.cycles();
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        passTime();
        return fpu.cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        passTime();
        return fpu.cpuSpaceWrite(a, size, v);
    }

private:
    uint64_t last_ = 0;
};

struct Sequence {
    const char* name;
    uint16_t words[10];
    int count;           // words
    double measured;     // 0: not measured
    int core;            // with bus cycles of 2 or 3 clocks
    int manual;          // 0: the manual has no time for it
    uint32_t offset = 0; // of A0 from DATA
    int writes = 0;      // bus cycles whose wait states count, after the first one
    Sequence(const char* n, std::initializer_list<uint16_t> w, double m, int c, int um, uint32_t o = 0, int wr = 0)
        : name(n), count(0), measured(m), core(c), manual(um), offset(o), writes(wr) {
        for (uint16_t x : w) words[count++] = x;
    }
};

struct Memory {
    int waits, termination; // as in m68k::BusClass
    int clocks() const { return termination ? 2 + waits : 3 + waits; } // of a bus cycle
};

const uint16_t RTE = 0x4e73, RTS = 0x4e75;
bool returns(const Sequence& s) { return s.words[0] == RTE || s.words[0] == RTS; }

enum Way { STEP, RUN, FAST_PAGES, WITH_BLOCKS };

// The clock at the end of `passes` passes through the loop
uint64_t clocksOf(Computer& c, const Sequence& s, const Memory& m, Way way, int passes) {
    memset(ram, 0, sizeof ram);
    uint32_t p = CODE;
    const auto put = [&](uint32_t w) {
        ram[p] = (uint8_t)(w >> 8);
        ram[p + 1] = (uint8_t)w;
        p += 2;
    };
    if (returns(s)) { // each of them goes to the next one, with a frame of its own
        put(0x4ff8); // LEA DATA.W,A7, with the offset
        put(DATA + s.offset);
        const uint32_t size = s.words[0] == RTE ? 8 : 4;
        for (uint32_t i = 0; i < COPIES; i++) {
            const uint32_t to = p + 2 * (i + 1), at = DATA + s.offset + size * i + (size == 8 ? 2 : 0);
            if (size == 8) ram[at - 2] = 0x27; // the SR; the format word is 0
            ram[at + 2] = (uint8_t)(to >> 8);
            ram[at + 3] = (uint8_t)to;
        }
    }
    for (int i = 0; i < COPIES; i++)
        for (int k = 0; k < s.count; k++) put(s.words[k]);
    put(0x51cf); // DBRA D7,CODE
    put(CODE - p);
    put(0x2a80); // MOVE.L D0,(A5): to END
    put(0x60fe);

    bool ok = c.cpu.setModel(m68k::Model::M68030) && c.cpu.setExtension(extension, sizeof extension);
    m68k::BusClass cls;
    cls.waits.read8 = cls.waits.read16 = cls.waits.read32 = (uint8_t)m.waits;
    cls.waits.write8 = cls.waits.write16 = cls.waits.write32 = (uint8_t)m.waits;
    cls.termination = (uint8_t)m.termination;
    cls.portWidth = 32;
    if (!m.termination) cls.portWidth = 0;
    ok = ok && c.cpu.setBusClass(0, cls);
    for (int page = 0; page < 2; page++) {
        uint8_t* const at = way >= FAST_PAGES ? ram + 0x10000 * page : nullptr;
        c.cpu.setFastPage(true, page, at, at);
    }
    ok = c.cpu.setBlockMemory(way == WITH_BLOCKS ? blocks : nullptr, way == WITH_BLOCKS ? sizeof blocks : 0) && ok;
    m68k::ControlRegisters control;
    c.cpu.getControlRegisters(control);
    control.vbr = 0;
    control.cacr = 0x2101 | 0x0808; // WA, ED, EI; both caches cleared
    ok = c.cpu.setControlRegisters(control) && ok;

    m68k::Registers r = m68k::Registers();
    for (int i = 0; i < 7; i++) r.d[i] = 0x7fff;
    r.d[7] = (uint32_t)passes - 1;
    r.a[0] = DATA + s.offset;
    r.a[5] = END;
    r.ssp = STACK;
    r.sr = 0x2700;
    r.pc = CODE;
    r.prefetch[0] = (uint16_t)(ram[CODE] << 8 | ram[CODE + 1]);
    r.prefetch[1] = (uint16_t)(ram[CODE + 2] << 8 | ram[CODE + 3]);
    c.cpu.setRegisters(r);

    c.fpu.reset();
    c.fpu.setTiming(true);
    m68k::Mc68881State state;
    c.fpu.saveState(state);
    for (auto& fp : state.fpu.fp) fp = m68k::FpuExtended{0x3fff, 0xc000000000000000ULL}; // 1.5
    ok = c.fpu.loadState(state) && ok;

    c.end = 0;
    c.program = c.dataReads = 0;
    c.passTime();
    const uint64_t begin = c.cpu.cycles();
    for (int i = 0; i < 200000 && !c.end; i++) {
        if (way == STEP) c.cpu.step();
        else c.cpu.run(1000);
    }
    if (!ok || !c.end) {
        printf("  %s: the program did not run to its end\n", s.name);
        failures++;
    }
    return c.end - begin;
}

// `loop`: the clocks that the DBRA of the loop adds: 6 (UM30 11-48), less what it runs while the FPU is busy
void check(const Sequence& s, const Memory& m, Way way, int loop) {
    static Computer c;
    const uint64_t few = clocksOf(c, s, m, way, 3);
    const int program = c.program, reads = c.dataReads;
    const uint64_t many = clocksOf(c, s, m, way, 3 + PASSES);
    const long got = (long)(many - few) - loop * PASSES;
    const long want = (long)(s.core + s.writes * (m.clocks() > 3 ? m.clocks() - 3 : 0)) * COPIES * PASSES;
    runs++;
    if (got != want) {
        failures++;
        printf("  %s, cycles of %d clocks, way %d: got %.3f, want %.3f\n", s.name, m.clocks(), way,
               (double)got / (COPIES * PASSES), (double)want / (COPIES * PASSES));
    }
    if (program != c.program || reads != c.dataReads) { // all is in the caches. Reads of fast pages do not count
        failures++;
        printf("  %s: %d and %d reads of the Bus in the loop\n", s.name, c.program - program, c.dataReads - reads);
    }
}

// The clocks of an exception whose vector is in the data cache
enum Exception { TRAP, INTERRUPT, FRESTORE }; // TRAP #0; of level 5; the format error of an invalid format word
const char* const exceptionNames[] = {"TRAP #0", "interrupt", "FRESTORE"};
int64_t exceptionClocks(Computer& c, uint32_t vbr, Exception kind) {
    const bool interrupt = kind == INTERRUPT;
    const uint32_t op = interrupt ? 0x4e71 : kind == TRAP ? 0x4e40 : 0xf350; // NOP, TRAP #0, FRESTORE (A0)
    const uint32_t HANDLER = 0x2000;
    memset(ram, 0, sizeof ram);
    const auto put = [&](uint32_t a, uint32_t w) {
        ram[a] = (uint8_t)(w >> 8);
        ram[a + 1] = (uint8_t)w;
    };
    for (int i = 0; i < 4; i++) put(CODE + 2 * (uint32_t)i, op);
    put(HANDLER, RTE);
    put(DATA, 0xffff);
    put(vbr + 4 * (interrupt ? 24 + 5 : kind == TRAP ? 32 : 14) + 2, HANDLER);
    bool ok = c.cpu.setModel(m68k::Model::M68030);
    for (int page = 0; page < 2; page++) c.cpu.setFastPage(true, page, nullptr, nullptr);
    m68k::ControlRegisters control;
    c.cpu.getControlRegisters(control);
    control.vbr = vbr;
    control.cacr = 0x2101 | 0x0808;
    ok = c.cpu.setControlRegisters(control) && ok;
    m68k::Registers r = m68k::Registers();
    r.ssp = STACK;
    r.sr = 0x2000;
    r.pc = CODE;
    r.a[0] = DATA;
    r.prefetch[0] = r.prefetch[1] = (uint16_t)op;
    c.cpu.setRegisters(r);
    int64_t clocks = 0;
    for (int i = 0; i < 2; i++) { // the second time the vector is in the cache
        c.cpu.setIPL(interrupt ? 5 : 0);
        clocks = c.cpu.step();
        c.cpu.setIPL(0);
        ok = ok && c.cpu.pc() == HANDLER;
        c.cpu.step(); // RTE
        if (interrupt) c.cpu.step(); // NOP: the last instruction before the next interrupt is not the RTE
    }
    if (!ok) {
        printf("  %s with VBR %x did not run\n", exceptionNames[kind], (unsigned)vbr);
        failures++;
    }
    return clocks;
}

// The clocks of the RTE that ends MOVEM.L (A0),D1-D4 (or FMOVEM.X (A0),FP0-FP1) after a bus error at its first read,
// whose handler has read all of the operand into the data cache
int64_t rerunClocks(Computer& c, bool fpu, uint32_t offset) {
    const uint32_t HANDLER = 0x2000;
    memset(ram, 0, sizeof ram);
    const uint16_t code[] = {(uint16_t)(fpu ? 0xf210 : 0x4cd0), (uint16_t)(fpu ? 0xd0c0 : 0x001e), 0x4e71, 0x4e71};
    const uint16_t handler[] = {0x4cd1, 0x3cff, RTE, 0x4e71}; // MOVEM.L (A1),D0-D7/A2-A5
    for (uint32_t i = 0; i < 4; i++) {
        ram[CODE + 2 * i] = (uint8_t)(code[i] >> 8);
        ram[CODE + 2 * i + 1] = (uint8_t)code[i];
        ram[HANDLER + 2 * i] = (uint8_t)(handler[i] >> 8);
        ram[HANDLER + 2 * i + 1] = (uint8_t)handler[i];
    }
    ram[2 * 4 + 2] = HANDLER >> 8;
    bool ok = c.cpu.setModel(m68k::Model::M68030);
    for (int page = 0; page < 2; page++) c.cpu.setFastPage(true, page, nullptr, nullptr);
    m68k::ControlRegisters control;
    c.cpu.getControlRegisters(control);
    control.vbr = 0;
    control.cacr = 0x2101 | 0x0808;
    ok = c.cpu.setControlRegisters(control) && ok;
    m68k::Registers r = m68k::Registers();
    r.ssp = STACK;
    r.sr = 0x2000;
    r.pc = CODE;
    r.a[0] = DATA + offset;
    r.a[1] = DATA;
    r.prefetch[0] = code[0];
    r.prefetch[1] = code[1];
    c.cpu.setRegisters(r);
    c.fail = DATA;
    for (int i = 0; i < 8 && c.cpu.pc() != HANDLER; i++) c.cpu.step(); // with the bus error
    ok = ok && !c.fail && c.cpu.pc() == HANDLER;
    c.cpu.step();
    const int reads = c.dataReads;
    const int64_t clocks = c.cpu.step(); // RTE
    if (!ok || c.dataReads != reads || c.cpu.pc() != CODE + 4) {
        printf("  the bus error of %s did not run (offset %u)\n", fpu ? "FMOVEM" : "MOVEM", (unsigned)offset);
        failures++;
    }
    return clocks;
}

} // namespace

int main() {
    // Those where the measurement, the core and the manual agree
    static const Sequence same[] = {
        {"ADD.L D1,D2", {0xd481}, 2, 2, 2},
        {"NOP", {0x4e71}, 2, 2, 2},
        {"BRA.B", {0x6002, 0x4e71}, 6, 6, 6}, // UM30 has no row for it: that of Bcc, taken
        {"DBRA, taken", {0x51c8, 0x0002}, 6, 6, 6},
        {"Bcc.B taken, over an ADDA.L", {0x6602, 0xd3c1}, 6, 6, 6}, // assumed: ADDA only runs if it is not taken
        {"Bcc.B not taken, ADDA.L", {0x6702, 0xd3c1}, 6, 6, 4 + 2},
        {"MOVE.L (A0),D1, a hit", {0x2210}, 4, 4, 2 + 2},
        {"MOVE.L (4,A0),D1, a hit", {0x2228, 4}, 5, 5, 3 + 2},
    };
    // Those where they do not. `core` is what the README says that the core gives
    static const Sequence others[] = {
        // The rows are maxima (11-41), and the core takes them
        {"MULU.W D1,D2", {0xc4c1}, 26, 28, 28},
        {"MULU.L D1,D2", {0x4c01, 0x2002}, 44, 46, 2 + 44},
        // A misaligned operand in the data cache: two entries (6-6), no bus cycle, no time in the manual, in one line and
        // over the end of one
        {"MOVE.L (2,A0),D1, a hit", {0x2228, 2}, 6, 6, 0},
        {"MOVE.L (14,A0),D1, two lines, a hit", {0x2228, 14}, 6, 6, 0},
        // Not measured with such an address: the same clock more, an inference
        {"MOVE.L (A0),D1, address + 1, a hit", {0x2210}, 0, 5, 0, 1},
        {"MOVE.L (A0),D1, address + 2, a hit", {0x2210}, 0, 5, 0, 2},
        {"MOVE.L (A0),D1, address + 3, a hit", {0x2210}, 0, 5, 0, 3},
        {"MOVE.L (A0),D1, two lines, a hit", {0x2210}, 0, 5, 0, 14},
        {"MOVE.W (A0),D1, in one long word, a hit", {0x3210}, 0, 4, 0, 1},
        {"MOVE.W (A0),D1, in two long words, a hit", {0x3210}, 0, 5, 0, 3},
        {"ADD.L (A0),D1, address + 2, a hit", {0xd290}, 0, 5, 0, 2},
        // RTE takes none: the PC of its frame lies on two long words in the first case and not in the second
        {"RTE, stack at a multiple of 4, hits", {RTE}, 0, 18, 18},
        {"RTE, stack + 2, hits", {RTE}, 0, 18, 18, 2},
        {"RTS, hits", {RTS}, 0, 9, 9},
        {"RTS, stack + 2, hits", {RTS}, 0, 10, 0, 2},
        {"MOVEM.L (A0),D1-D3, hits", {0x4cd0, 0x000e}, 0, 22, 2 + 8 + 4 * 3},
        {"MOVEM.L (A0),D1-D3, address + 2, hits", {0x4cd0, 0x000e}, 0, 25, 0, 2},
        // The write of BSR is a bus cycle: its wait states count, but the head of RTS overlaps one of them. RTS reads
        // from the data cache, which the rules of 11-16 leave out
        {"BSR.B, RTS, BRA.B", {0x6102, 0x6002, 0x4e75}, 20.1, 21, 6 + 9 + 6, 0, 1},
    };
    static const Memory memories[] = {{0, 1}, {0, 0}, {1, 1}, {1, 0}, {2, 0}, {3, 1}, {9, 0}};
    for (const Sequence& s : same) {
        if (s.measured != s.core || s.core != s.manual) {
            failures++;
            printf("  %s: not the same\n", s.name);
        }
    }
    for (int way = STEP; way <= WITH_BLOCKS; way++) {
        for (const Memory& m : memories) {
            for (const Sequence& s : same) check(s, m, (Way)way, 6);
            for (const Sequence& s : others) check(s, m, (Way)way, returns(s) ? 6 + 4 : 6); // LEA: 4
        }
    }
    // The vector on two long words: no clock more, as in RTE (a choice)
    for (int kind = TRAP; kind <= FRESTORE; kind++) {
        static Computer c;
        const int64_t one = exceptionClocks(c, 0x6000, (Exception)kind), two = exceptionClocks(c, 0x6002, (Exception)kind);
        runs++;
        if (one != two) {
            failures++;
            printf("  %s, the vector on two long words: got %d, want %d\n", exceptionNames[kind], (int)two,
                   (int)one);
        }
    }
    // An instruction that RTE runs again after a bus error takes the clock, for each of its registers or long words
    for (int fpu = 0; fpu < 2; fpu++) {
        static Computer c;
        const int64_t one = rerunClocks(c, fpu != 0, 0), two = rerunClocks(c, fpu != 0, 2);
        runs++;
        if (two != one + (fpu ? 6 : 4)) {
            failures++;
            printf("  RTE runs %s again: aligned %d, misaligned %d\n", fpu ? "FMOVEM" : "MOVEM", (int)one, (int)two);
        }
    }
    // Operands of the FPU. In a run of the same instruction the CPU waits for the FPU, and the clock is in that wait;
    // with integer instructions after each it shows
    struct FromMemory {
        const char* name;
        uint16_t command;
        int more[4]; // with MULU.L, from an address + 1, 2, 3 and 14
    };
    static const FromMemory fromMemory[] = {
        {"FMOVE.L (A0),FP1", 0x4080, {1, 1, 1, 1}},
        {"FMOVE.W (A0),FP1", 0x5080, {0, 0, 1, 0}},
        {"FADD.D (A0),FP1", 0x54a2, {2, 2, 2, 2}},
    };
    static const uint32_t offsets[] = {1, 2, 3, 14};
    for (const FromMemory& f : fromMemory) {
        for (int way = STEP; way <= WITH_BLOCKS; way++) {
            for (int mulu = 0; mulu < 2; mulu++) {
                const auto clocks = [&](uint32_t offset) {
                    static Computer c;
                    Sequence s(f.name, {0xf210, f.command}, 0, 0, 0, offset);
                    for (int i = 0; i < 4 * mulu; i++) s.words[s.count++] = 0x4c01, s.words[s.count++] = 0x2002;
                    const uint64_t few = clocksOf(c, s, {0, 0}, (Way)way, 3);
                    return (int64_t)(clocksOf(c, s, {0, 0}, (Way)way, 3 + PASSES) - few);
                };
                const int64_t aligned = clocks(0);
                for (int i = 0; i < 4; i++) {
                    const int64_t got = clocks(offsets[i]) - aligned, want = mulu * f.more[i] * COPIES * PASSES;
                    runs++;
                    if (got == want) continue;
                    failures++;
                    printf("  %s%s, address + %d, way %d: %d clocks more, want %d\n", f.name, mulu ? ", MULU.L" : "",
                           (int)offsets[i], way, (int)got, (int)want);
                }
            }
        }
    }
    // The FPU, with 1.5 in all registers, from register to register (assumed). manual: the total of UM81 Table 8-3, which
    // is for an MC68020, less the overlap with the same instruction before, min(head, tail). The core gives the same
    static const Sequence floating[] = {
        {"FCMP.X FP0,FP1", {0xf200, 0x00b8}, 23, 21, 38 - 17},
        {"FADD.X FP0,FP1", {0xf200, 0x00a2}, 41, 39, 56 - 17},
        {"FSUB.X FP0,FP1", {0xf200, 0x00a8}, 41, 39, 56 - 17},
        {"FMUL.X FP0,FP1", {0xf200, 0x00a3}, 61, 59, 76 - 17},
    };
    // and these are also what was measured
    static const Sequence floatingSame[] = {
        {"FDIV.X FP0,FP1", {0xf200, 0x00a0}, 91, 91, 108 - 17},
        {"FSQRT.X FP0,FP1", {0xf200, 0x0084}, 93, 93, 110 - 17},
    };
    const auto checkFpu = [](const Sequence& s, bool measured) {
        if (s.core != s.manual || (measured && s.measured != s.core)) {
            failures++;
            printf("  %s: not the same\n", s.name);
        }
        for (int way = STEP; way <= WITH_BLOCKS; way++) check(s, {0, 0}, (Way)way, 0);
    };
    for (const Sequence& s : floating) checkFpu(s, false);
    for (const Sequence& s : floatingSame) checkFpu(s, true);
    // UM81: head 21, no tail (footnote * of the table), so nothing overlaps in a run of them (our reading; Table 8-5).
    // The core: the 10 clocks of the FPU after its first response (docs/fpu.md). The start by the CPU, 11 of the 21
    // clocks (UM81 8.4), takes only its bus cycles and is over before that. The FPU hides 4 of the 6 clocks of the DBRA
    const Sequence move = {"FMOVE.X FP0,FP1", {0xf200, 0x0080}, 18, 10, 21};
    for (int way = STEP; way <= WITH_BLOCKS; way++) check(move, {0, 0}, (Way)way, 2);
    printf("%s: m68030 measured_clocks_test (%d runs, %d failures)\n", failures ? "FAIL" : "PASS", runs, failures);
    return failures ? 1 : 0;
}
