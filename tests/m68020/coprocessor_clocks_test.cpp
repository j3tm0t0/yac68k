// The clocks of the CPU in a coprocessor instruction, on the 68020 and the 68030, beside the tables of the
// MC68881/MC68882 User's Manual (UM81), 8.5: with the code in the instruction cache ("cache case") and bus cycles of 3
// clocks. The coprocessor is a script of answers. For each instruction: the time of the whole, and when the coprocessor
// sees each access, which decides whether an FPU is ready then.
//
// The 68030 has the same numbers as the 68020 (README, "Time of a coprocessor instruction"): with bus cycles of 3 clocks,
// and with and without the memory of setBlockMemory().
#include <stdio.h>
#include <string.h>

#include <initializer_list>
#include <vector>

#include "yac68k/m68k.h"

namespace {

const uint32_t CODE = 0x1000, HANDLER = 0x2080, DATA = 0x7000, STACK = 0x9000, MARK = 0x7ff0, SIZE = 0x10000;
const uint16_t NOP = 0x4e71;
int failures = 0, runs = 0;

alignas(16) unsigned char blocks[m68k::Cpu::MIN_BLOCK_MEMORY];

class Computer : public m68k::Bus {
public:
    m68k::Cpu cpu;
    uint8_t ram[SIZE];
    std::vector<uint16_t> script; // the answers in the response CIR, or in the save or restore CIR
    size_t at = 0;
    uint16_t select = 0; // the register select CIR
    uint64_t begin = 0;
    std::vector<int> seen; // the clocks at the accesses to the coprocessor
    int fetches = 0;       // of code
    int fail = -1;         // the access that has a bus error, counted from 0
    int failOperand = -1;  // the same for the operands in memory
    int operands = 0;      // that were complete
    uint32_t failedCir = 0;
    int left = 0;          // how many times more
    uint64_t marked = 0;   // the clock at the last write to MARK
    bool repeat = false;   // the answers again and again
    bool failAck = false;  // a bus error in the interrupt acknowledge cycle
    uint32_t failVector = 1; // at the read of this vector

    Computer() : cpu(this) { memset(ram, 0, sizeof ram); }
    int interruptAck(int) override {
        if (failAck) cpu.busError(0xfffffff0, false, 7);
        return -1;
    }
    uint8_t read8(uint32_t a, int fc) override {
        operand(a, false, fc);
        return ram[a % SIZE];
    }
    uint16_t word(uint32_t a) const { return (uint16_t)(ram[a % SIZE] << 8 | ram[(a + 1) % SIZE]); }
    uint16_t read16(uint32_t a, int fc) override {
        operand(a, false, fc);
        return word(a);
    }
    uint32_t read32(uint32_t a, int fc) override {
        if (a >= CODE && a < DATA) fetches++;
        if (a == failVector) cpu.busError(a, false, fc);
        operand(a, false, fc);
        return (uint32_t)word(a) << 16 | word(a + 2);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        operand(a, true, fc);
        if (a == MARK) marked = cpu.cycles();
        ram[a % SIZE] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        operand(a, true, fc);
        put(a, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        operand(a, true, fc);
        put(a, v >> 16);
        put(a + 2, v & 0xffff);
    }
    // The bus error of an operand in memory
    void operand(uint32_t a, bool write, int fc) {
        if (a < DATA || a >= DATA + 0x200 || operands != failOperand || !left) {
            operands += a >= DATA && a < DATA + 0x200;
            return;
        }
        left--;
        cpu.busError(a, write, fc);
    }
    void put(uint32_t a, uint32_t v) {
        ram[a % SIZE] = (uint8_t)(v >> 8);
        ram[(a + 1) % SIZE] = (uint8_t)v;
    }
    bool access(uint32_t a) {
        seen.push_back((int)(cpu.cycles() - begin));
        if ((int)seen.size() - 1 != fail || !left) return true;
        failedCir = a & 0x1f;
        if (--left) seen.pop_back(); // the same again
        return false;
    }
    bool cpuSpaceRead(uint32_t a, int, uint32_t& v) override {
        if (!access(a)) return false;
        const uint32_t cir = a & 0x1f;
        if (repeat && at == script.size()) at = 0;
        v = cir == 0x14 ? select : cir <= 6 ? (at < script.size() ? script[at++] : 0x0802u) : 0;
        return true;
    }
    bool cpuSpaceWrite(uint32_t a, int, uint32_t) override { return access(a); }
};

struct Case {
    const char* name;
    std::vector<uint16_t> code;   // the instruction, at CODE + 4
    std::vector<uint16_t> script; // the answers
    int clocks;                   // cache case
    std::vector<int> seen;        // of the accesses to the coprocessor; empty: not checked
    int more;                     // clocks more without the cache, -1: not checked
    uint16_t select;
    int missing; // bus cycles of the table that do not happen
    Case(const char* n, std::vector<uint16_t> c, std::vector<uint16_t> a, int t, std::vector<int> s, int m, int regs = 0, int less = 0)
        : name(n), code(c), script(a), clocks(t), seen(s), more(m), select((uint16_t)regs), missing(less) {}
};

const int START = 14, END = 4;           // Tables 8-9 (general, FBcc, FScc) and 8-10
const uint16_t DONE = 0x0802;            // null, CA = 0
const uint16_t AGAIN = 0x8900;           // null, CA = 1
const uint16_t FALSE_ = 0x0800, TRUE_ = 0x0801;

const std::vector<Case>& cases() {
    static const std::vector<Case> list = {
        // The start and the end. The response CIR is read in clocks 5 to 10, and seen at 8 (Figure 8-4)
        {"cpGEN", {0xf200, 0}, {DONE}, START + END, {0, 8}, 3},
        {"cpGEN, the address too", {0xf200, 0}, {0x4900}, START + 3 + END, {0, 8, 17}, 3}, // Table 8-24
        {"cpGEN, waits", {0xf200, 0}, {AGAIN}, START + 1, {0, 8}, 3}, // 10 to the next read, less the 9 of a read
        // Operands: Table 8-11, 8-1 for the address, 8-12 for the immediate ones. Seen at the end of each access
        {"long word from Dn", {0xf200, 0}, {0x9504, DONE}, START + 14 + END, {0, 8, 17, 22}, 3},
        {"long word from (A0)", {0xf210, 0}, {0x9504, DONE}, START + 19 + 2 + END, {0, 8, 24, 29}, 3},
        {"byte from (A0)", {0xf210, 0}, {0x9501, DONE}, START + 19 + 2 + END, {0, 8, 24, 29}, 3},
        {"8 bytes from (A0)", {0xf210, 0}, {0x9608, DONE}, START + 25 + 2 + END, {0, 8, 24, 30, 35}, 3},
        {"12 bytes from (A0)", {0xf210, 0}, {0x960c, DONE}, START + 31 + 2 + END, {0, 8, 24, 30, 36, 41}, 3},
        {"12 bytes from (A0), no CA", {0xf210, 0}, {0x160c}, START + 2 + 2 + 18 + END, {0, 8, 24, 30, 36}, 3},
        {"long word from (A0)+", {0xf218, 0}, {0x9504, DONE}, START + 19 + 6 + END, {}, 3},
        {"long word from -(A0)", {0xf220, 0}, {0x9504, DONE}, START + 19 + 6 + END, {}, 3},
        {"long word from (d16,A0)", {0xf228, 0, 8}, {0x9504, DONE}, START + 19 + 2 + END, {}, -1},
        {"long word from (xxx).W", {0xf238, 0, DATA}, {0x9504, DONE}, START + 19 + 2 + END, {}, -1},
        {"long word from (xxx).L", {0xf239, 0, 0, DATA}, {0x9504, DONE}, START + 19 + 4 + END, {}, -1},
        {"long word from (d8,A0,D0)", {0xf230, 0, 0}, {0x9504, DONE}, START + 19 + 4 + END, {}, -1},
        {"long word from (d16,A0,D0)", {0xf230, 0, 0x0120, 0}, {0x9504, DONE}, START + 19 + 6 + END, {}, -1},
        {"long word from (A0), full format", {0xf230, 0, 0x0150}, {0x9504, DONE}, START + 19 + 6 + END, {}, -1},
        {"long word from (d16,B)", {0xf230, 0, 0x0160, 0}, {0x9504, DONE}, START + 19 + 8 + END, {}, -1},
        {"long word from (d32,B)", {0xf230, 0, 0x0170, 0, 0}, {0x9504, DONE}, START + 19 + 14 + END, {}, -1},
        {"long word from ([B])", {0xf230, 0, 0x0151}, {0x9504, DONE}, START + 19 + 11 + END, {}, -1},
        {"long word from ([B],d16)", {0xf230, 0, 0x0152, 0}, {0x9504, DONE}, START + 19 + 11 + END, {}, -1},
        {"long word from ([B],d32)", {0xf230, 0, 0x0153, 0, 0}, {0x9504, DONE}, START + 19 + 13 + END, {}, -1},
        {"long word from ([d16,B])", {0xf230, 0, 0x0161, 0}, {0x9504, DONE}, START + 19 + 13 + END, {}, -1},
        {"long word from ([d16,B],d32)", {0xf230, 0, 0x0163, 0, 0, 0}, {0x9504, DONE}, START + 19 + 15 + END, {}, -1},
        {"long word from ([d32,B])", {0xf230, 0, 0x0171, 0, 0}, {0x9504, DONE}, START + 19 + 19 + END, {}, -1},
        {"long word from ([d32,B],d32)", {0xf230, 0, 0x0173, 0, 0, 0, 0}, {0x9504, DONE}, START + 19 + 21 + END, {}, -1},
        {"long words from (A0,D0) and (d32,B)", {0xf230, 0, 0, 0x0170, 0, 0}, {0x9504, 0x9504, DONE}, START + 2 * 19 + 4 + 14 + END, {}, -1},
        {"byte, immediate", {0xf23c, 0, 1}, {0x9501, DONE}, START + 14 + END, {}, -1},
        {"word, immediate", {0xf23c, 0, 1}, {0x9502, DONE}, START + 14 + END, {}, -1},
        {"long word, immediate", {0xf23c, 0, 0, 1}, {0x9504, DONE}, START + 18 + END, {}, -1},
        {"8 bytes, immediate", {0xf23c, 0, 0, 1, 0, 1}, {0x9608, DONE}, START + 22 + END, {}, -1},
        {"12 bytes, immediate", {0xf23c, 0, 0, 1, 0, 1, 0, 1}, {0x960c, DONE}, START + 26 + END, {}, -1},
        // To control registers (FMOVE.L and FMOVEM.L #<data>,FPcr): Table 8-21 has rows of its own
        {"FPcr, immediate", {0xf23c, 0x9000, 0, 1}, {0x9504, DONE}, START + 16 + END, {}, -1},
        {"2 FPcr, immediate", {0xf23c, 0x9800, 0, 1, 0, 1}, {0x9608, DONE}, START + 18 + END, {}, -1},
        {"3 FPcr, immediate", {0xf23c, 0x9c00, 0, 1, 0, 1, 0, 1}, {0x960c, DONE}, START + 21 + END, {}, -1},
        {"FPcr from (A0)", {0xf210, 0x9000}, {0x9504, DONE}, START + 19 + 2 + END, {}, 3},
        {"FScc D0, words from the code", {0xf240, 0x9000, 0, 1}, {0x8f04, TRUE_}, START + 18 + END, {}, -1}, // no command
        {"FBcc.W, words from the code", {0xf280, 0x9000, 0, 1}, {0x8f04, FALSE_}, START + 18 + END, {}, -1}, // a displacement
        // To the CPU: Table 8-21, as for one control register
        {"long word to Dn", {0xf200, 0}, {0xb104, DONE}, START + 17 + END, {0, 8, 17, 25}, 3},
        {"long word to (A0)", {0xf210, 0}, {0xb204, DONE}, START + 19 + 2 + END, {0, 8, 21, 29}, 3},
        {"8 bytes to (A0)", {0xf210, 0}, {0xb208, DONE}, START + 25 + 2 + END, {}, 3},
        {"12 bytes to (A0)", {0xf210, 0}, {0xb20c, DONE}, START + 31 + 2 + END, {}, 3},
        // One register of the CPU (a k-factor, a register list): 14
        {"D0 to the coprocessor", {0xf210, 0}, {0x8c00, DONE}, START + 14 + END, {0, 8, 17, 22}, 3},
        // FMOVEM: Table 8-6 without the start, n registers of 12 bytes. The end is not in the table
        {"FMOVEM, 1 to memory", {0xf210, 0}, {0xa10c, DONE}, 37 + 25 + 2 + END, {}, 3, 0x8000},
        {"FMOVEM, 3 to memory", {0xf210, 0}, {0xa10c, DONE}, 37 + 25 * 3 + 2 + END, {}, 3, 0xe000},
        {"FMOVEM, 3 to -(A0)", {0xf220, 0}, {0xa10c, DONE}, 37 + 25 * 3 + 6 + END, {}, 3, 0xe000},
        {"FMOVEM, 1 from memory", {0xf210, 0}, {0x810c, DONE}, 35 + 31 + 2 + END, {}, 3, 0x8000},
        {"FMOVEM, 3 from memory", {0xf210, 0}, {0x810c, DONE}, 35 + 31 * 3 + 2 + END, {}, 3, 0xe000},
        {"FMOVEM, 3 from (A0)+", {0xf218, 0}, {0x810c, DONE}, 35 + 31 * 3 + 6 + END, {}, 3, 0xe000},
        // Conditional instructions: Table 8-7. The worst case of the start of FBcc is as the cache case
        {"FBcc.W, not taken", {0xf280, 0x40}, {FALSE_}, 18, {0, 8}, -1},
        {"FBcc.W, taken", {0xf280, 0x40}, {TRUE_}, 20, {0, 8}, -1},
        {"FBcc.L, not taken", {0xf2c0, 0, 0x40}, {FALSE_}, 18, {}, -1},
        {"FBcc.L, taken", {0xf2c0, 0, 0x40}, {TRUE_}, 20, {}, -1},
        {"FDBcc, true", {0xf249, 0, 0x40}, {TRUE_}, 20, {}, -1},
        {"FDBcc, false, taken", {0xf249, 0, 0x40}, {FALSE_}, 20, {}, -1},
        {"FDBcc, false, the count at its end", {0xf24a, 0, 0x40}, {FALSE_}, 24, {}, -1},
        {"FScc D0", {0xf240, 0}, {TRUE_}, 18, {}, 3},
        {"FScc (A0)+, true", {0xf258, 0}, {TRUE_}, 22, {}, 3},
        {"FScc -(A0), false", {0xf260, 0}, {FALSE_}, 21, {}, 3},
        {"FScc (A0)", {0xf250, 0}, {TRUE_}, 20 + 2, {}, 3},
        {"FTRAPcc, no trap", {0xf27c, 0}, {FALSE_}, 18, {}, 3},
        {"FTRAPcc.W, no trap", {0xf27a, 0, 0}, {FALSE_}, 20, {}, -1},
        {"FTRAPcc.L, no trap", {0xf27b, 0, 0, 0}, {FALSE_}, 22, {}, -1},
        {"FTRAPcc, trap", {0xf27c, 0}, {TRUE_}, 39, {}, -1, 0, 1},
        {"FTRAPcc.W, trap", {0xf27a, 0, 0}, {TRUE_}, 41, {}, -1, 0, 1},
        {"FTRAPcc.L, trap", {0xf27b, 0, 0, 0}, {TRUE_}, 43, {}, -1, 0, 1},
        // Table 8-8, and a frame of 6 long words (idle on the MC68881). FRESTORE: DATA has the format word
        {"FSAVE, null", {0xf310}, {0x0000}, 16 + 2, {0}, 2},
        {"FSAVE, 24 bytes", {0xf310}, {0x1f18}, 52 + 2, {}, 2},
        {"FSAVE, 24 bytes, -(A0)", {0xf320}, {0x1f18}, 52 + 6, {}, 2},
        {"FSAVE, come again", {0xf310}, {0x0100}, 10, {0}, 0}, // 8.4
        {"FRESTORE, 24 bytes", {0xf350}, {0x1f18}, 57 + 2, {}, 1},
        {"FRESTORE, 24 bytes, (A0)+", {0xf358}, {0x1f18}, 57 + 6, {}, 1},
        {"FRESTORE, not ready", {0xf350}, {0x0100}, 18 + 2 + 1, {}, 0},
        // Exceptions: Table 8-24, after the start. FRESTORE with the format error after its start (18)
        {"pre-instruction exception", {0xf200, 0}, {0x1c30}, START + 22, {}, -1, 0, 2},
        {"mid-instruction exception", {0xf200, 0}, {0x1d30}, START + 32, {}, -1, 0, 2},
        {"mid-instruction exception, vector 13", {0xf200, 0}, {0x1d0d}, START + 32, {}, -1, 0, 2},
        {"pre-instruction exception, vector 13", {0xf200, 0}, {0x1c0d}, START + 22, {}, -1, 0, 2},
        {"pre-instruction exception, vector 14", {0xf200, 0}, {0x1c0e}, START + 22, {}, -1, 0, 2},
        {"protocol violation", {0xf200, 0}, {0x0000}, START + 32, {}, -1, 0, 2},
        {"FRESTORE, format error", {0xf350}, {0x0200}, 18 + 2 + 24, {}, -1, 0, 2},
        // Not in the manual: the accesses, and 2 before the next response (choices)
        {"operation word", {0xf200, 0}, {0x8700, DONE}, START + 14 + END, {}, 3},
        {"supervisor check", {0xf200, 0}, {0x8400, DONE}, START + 11 + END, {}, 3},
        {"effective address", {0xf210, 0}, {0x8a00, DONE}, START + 2 + 14 + END, {}, 3},
        {"post-instruction exception", {0xf200, 0}, {0x1e30}, START + 22, {}, -1, 0, 1},
    };
    return list;
}

enum Way { STEP, RUN, WITH_BLOCKS };

void fail(const Case& c, m68k::Model model, const char* what, int got, int want) {
    if (++failures <= 60)
        printf("  %s, %s: %s: got %d, want %d\n", model == m68k::Model::M68020 ? "68020" : "68030", c.name, what, got, want);
}

// The computer before the instruction, with the caches on: it at CODE + 4, NOPs around it and at HANDLER
bool setUp(Computer& m, const Case& c, m68k::Model model, Way way) {
    memset(m.ram, 0, sizeof m.ram);
    for (uint32_t a = CODE; a < HANDLER + 0x40; a += 2) m.put(a, NOP);
    for (uint32_t v = 0; v < 64; v++) m.put(4 * v + 2, HANDLER);
    for (size_t i = 0; i < c.code.size(); i++) m.put(CODE + 4 + 2 * (uint32_t)i, c.code[i]);
    m.put(DATA, c.name[1] == 'R' ? 0x1f18 : 0);
    if (c.code[0] == 0xf230) m.put(DATA + 2, DATA); // a pointer
    bool ok = m.cpu.setModel(model);
    ok = m.cpu.setBlockMemory(way == WITH_BLOCKS ? blocks : nullptr, way == WITH_BLOCKS ? sizeof blocks : 0) && ok;
    m68k::ControlRegisters control;
    m.cpu.getControlRegisters(control);
    control.vbr = 0;
    control.cacr = 9;
    return m.cpu.setControlRegisters(control) && ok;
}

// The registers, and the answers from the first one
void start(Computer& m, const Case& c, uint32_t d7 = 0) {
    m68k::Registers r = m68k::Registers();
    r.d[1] = 5;
    r.d[7] = d7;
    r.a[0] = c.code[0] == 0xf320 ? DATA + 0x40 : DATA;
    if ((c.code[0] & 0x38) == 0x20 && c.code[0] != 0xf320) r.a[0] += 0x80;
    r.a[1] = DATA + 0x100;
    r.ssp = STACK;
    r.sr = 0x2700;
    r.pc = CODE + 4;
    r.prefetch[0] = (uint16_t)m.word(CODE + 4);
    r.prefetch[1] = (uint16_t)m.word(CODE + 6);
    m.cpu.setRegisters(r);
    m.script = c.script;
    m.at = 0;
    m.select = c.select;
    m.seen.clear();
    m.left = 0;
    m.operands = 0;
    m.fetches = 0;
    m.begin = m.cpu.cycles();
}

// Runs the instruction; returns its clocks. cached: the second time, with the code in the cache
int clocksOf(Computer& m, const Case& c, m68k::Model model, Way way, bool cached) {
    bool ok = setUp(m, c, model, way);
    if (!cached) {
        m68k::ControlRegisters control;
        m.cpu.getControlRegisters(control);
        control.cacr = 8;
        ok = m.cpu.setControlRegisters(control) && ok;
    }
    int clocks = 0;
    for (int pass = 0; pass < 1 + cached; pass++) {
        start(m, c);
        if (way == STEP) m.cpu.step();
        else m.cpu.run(1);
        clocks = (int)(m.cpu.cycles() - m.begin);
    }
    if (!ok) fail(c, model, "the setup", 0, 1);
    return clocks;
}

void check(const Case& c, m68k::Model model) {
    static Computer m;
    for (int way = STEP; way <= (model == m68k::Model::M68030 ? WITH_BLOCKS : RUN); way++) {
        runs++;
        const int clocks = clocksOf(m, c, model, (Way)way, true);
        // An exception has fewer bus cycles here than in the table, as frames are written by long words. On the 68030 the
        // wait states are those of the cycles that happen
        const int want = c.clocks - (model == m68k::Model::M68030 ? c.missing : 0);
        if (clocks != want) fail(c, model, "clocks", clocks, want);
        if (m.fetches) fail(c, model, "code that is not in the cache", m.fetches, 0);
        if (m.at != c.script.size()) fail(c, model, "answers read", (int)m.at, (int)c.script.size());
        for (size_t i = 0; i < c.seen.size(); i++) {
            const int got = i < m.seen.size() ? m.seen[i] : -1;
            if (got != c.seen[i]) fail(c, model, "the clock at an access", got, c.seen[i]);
        }
        if (c.more < 0) continue;
        // The instruction at a multiple of 4: two words of code are fetched at the start, with a bus cycle (Figure 8-4).
        // FSAVE and FRESTORE, of one word, fetch at the end: on the 68030 the wait state of the cycle counts beside that
        const int worst = clocksOf(m, c, model, (Way)way, false);
        const int more = c.more + (model == m68k::Model::M68030 && c.more && c.code.size() == 1);
        if (worst != c.clocks + more) fail(c, model, "clocks without the cache", worst, c.clocks + more);
    }
}

// An interrupt while the instruction waits (frame $9): UM81 Table 8-24, 36 clocks, and 47 with M set, which makes a second
// frame. The table has 8 and 11 bus cycles; here are 7 and 9, and on the 68030 the acknowledge cycle has no wait state
void checkInterrupt(m68k::Model model, bool master) {
    static Computer m;
    const Case c = {"cpGEN, an interrupt inside", {0xf200, 0}, {AGAIN}, master ? 47 : 36, {}, -1, 0, master ? 3 : 2};
    for (int way = STEP; way <= (model == m68k::Model::M68030 ? WITH_BLOCKS : RUN); way++) {
        runs++;
        if (!setUp(m, c, model, (Way)way)) fail(c, model, "the setup", 0, 1);
        m68k::ControlRegisters control;
        m.cpu.getControlRegisters(control);
        control.isp = STACK - 0x400;
        if (!m.cpu.setControlRegisters(control)) fail(c, model, "the setup", 0, 1);
        const int want = c.clocks - (model == m68k::Model::M68030 ? c.missing : 0);
        m68k::Registers r;
        // First the handler comes from the Bus: a long word. Then it is in the cache, at last also with a bus error in the
        // acknowledge cycle (a spurious interrupt)
        for (int pass = 0; pass < 3; pass++) {
            m.failAck = pass == 2;
            start(m, c);
            m.cpu.getRegisters(r);
            r.sr = master ? 0x3000 : 0x2000;
            r.ssp = STACK;
            m.cpu.setRegisters(r);
            if (way == STEP) m.cpu.step();
            else m.cpu.run(1);
            m.cpu.setIPL(3);
            const uint64_t begin = m.cpu.cycles();
            if (way == STEP) m.cpu.step();
            else m.cpu.run(1);
            const int clocks = (int)(m.cpu.cycles() - begin);
            m.cpu.setIPL(0);
            m.cpu.getRegisters(r);
            const int frame = (int)m.word(STACK - 20 + 6), wanted = pass == 2 ? 0x9060 : 0x906c;
            if (r.pc != HANDLER || frame != wanted) fail(c, model, "the frame", frame, wanted);
            if (clocks != want + (pass ? 0 : 3)) fail(c, model, "clocks", clocks, want + (pass ? 0 : 3));
        }
        m.failAck = false;
        // A bus error at the vector: its row (UM20 8-40, UM30 11-51) alone, nothing of that of the interrupt. On the 68030 the
        // wait states of the cycles that happen: 5 of the frame (7), 2 at the vector, 23 of the frame $B
        m.failVector = 4 * 27;
        start(m, c);
        m.cpu.getRegisters(r);
        r.sr = master ? 0x3000 : 0x2000;
        m.cpu.setRegisters(r);
        m.cpu.step();
        m.cpu.setIPL(3);
        const uint64_t begin = m.cpu.cycles();
        if (way == STEP) m.cpu.step();
        else m.cpu.run(1);
        const int clocks = (int)(m.cpu.cycles() - begin);
        m.cpu.setIPL(0);
        m.failVector = 1;
        const int fault = model == m68k::Model::M68020 ? 79 : 62 + 30 + (master ? 2 : 0);
        if (clocks != fault) fail(c, model, "clocks with a bus error at the vector", clocks, fault);
    }
}

// The handler of a bus error at access k does the read or write: its value in the frame, and DF clear
void handle(Computer& m, const Case& c) {
    m68k::Registers r;
    m.cpu.getRegisters(r);
    const uint32_t sp = r.ssp, v = m.failedCir == 0x14 ? c.select : m.failedCir <= 6 && m.at < m.script.size() ? m.script[m.at++] : 0;
    m.put(sp + 10, m.word(sp + 10) & ~0x100u);
    m.put(sp + 0x2c, 0);
    m.put(sp + 0x2e, v);
}

// Each access to the coprocessor after the first one has a bus error, and the handler is an RTE, which goes on in the
// dialog. What that takes more is the same at each of them, so nothing before or after the fault counts twice: the access
// that failed (3) and the rows Bus Cycle Fault (Long) and RTE (Long Fault): 79 and 92 on the 68020 (UM20 8-40), 62 and 76
// on the 68030 (UM30 11-51), and there 46 for the wait states of the frame. After RTE an instruction of two words may
// have to fetch the next long word again: its share at the end (cases()), on the 68030 with its wait state
// mode: 0 as above; the handler does the access to the coprocessor (DF clear), which is not made again; or the operand
// is misaligned, two bus cycles for each long word
enum Fault { AGAIN_BY_RTE, BY_HANDLER, MISALIGNED };
void checkFaults(const Case& c, m68k::Model model, Fault mode) {
    static Computer m;
    const int rows = model == m68k::Model::M68020 ? 3 + 79 + 92 : 3 + 62 + 76 + 46;
    for (int way = STEP; way <= (model == m68k::Model::M68030 ? WITH_BLOCKS : RUN); way++) {
        if (!setUp(m, c, model, (Way)way)) fail(c, model, "the setup", 0, 1);
        m.put(HANDLER, 0x4e73);
        int accesses = 2, operands = 0, base = c.clocks;
        uint32_t next = 0;
        const int most = mode == BY_HANDLER ? 1 : 2;
        for (int k = 0, times = 1; k < accesses + operands; times == most || !k ? (k++, times = 1) : times++) { // 0: without a fault; from accesses on: an operand in memory
            const bool memory = k >= accesses;
            m.fail = k && !memory ? k : -1;
            m.failOperand = memory ? k - accesses : -1;
            int clocks = 0;
            for (int pass = 0; pass < 2; pass++) {
                start(m, c);
                if (mode == MISALIGNED) {
                    m68k::Registers r;
                    m.cpu.getRegisters(r);
                    r.a[0] += 2;
                    m.cpu.setRegisters(r);
                }
                m.left = k ? times : 0; // the access fails again in the RTE that goes on with it
                for (int i = 0; i < (k ? 1 + times : 1); i++) {
                    if (mode == BY_HANDLER && i) handle(m, c);
                    way == STEP ? m.cpu.step() : m.cpu.run(1);
                }
                clocks = (int)(m.cpu.cycles() - m.begin);
            }
            m68k::Registers r;
            m.cpu.getRegisters(r);
            if (!k) {
                accesses = (int)m.seen.size();
                operands = mode == BY_HANDLER ? 0 : m.operands;
                next = r.pc;
                if (mode == MISALIGNED) base += 3 * m.operands / 2; // (the words are two calls)
            }
            if (r.pc != next) fail(c, model, "the PC after a fault", (int)r.pc, (int)next);
            const int calls = (int)m.seen.size(), made = accesses + (k && !memory && mode != BY_HANDLER);
            if (calls != made) fail(c, model, "accesses with a fault", calls, made);
            if (mode != BY_HANDLER && m.operands != operands) fail(c, model, "operands with a fault", m.operands, operands);
            const bool scc = (c.code[0] & 0x01c0) == 0x40 && c.code[0] < 0xf278; // no clock for it in Table 8-20
            const int share = m.fetches ? !scc + (model == m68k::Model::M68030) : 0;
            // FRESTORE's format word comes before its first access to the coprocessor: the instruction begins again, and
            // what was before the fault is not counted, as in other instructions
            const int failed = model == m68k::Model::M68020 ? 3 : 2; // (the wait state of the 68030 stays)
            const bool again = memory && k == accesses && (c.code[0] & 0x01c0) == 0x0140;
            const int want = base + (k ? times * (rows - (again ? failed : 0)) + share - (mode == BY_HANDLER ? 3 : 0) : 0);
            // With more words of code, or a branch, the fetches again after RTE can come inside the dialog, 3 clocks each
            const bool open = c.more < 0 && c.code.size() > 1, ok = open ? clocks >= want - share && clocks <= want - share + 3 * m.fetches
                                                                         : clocks == want && m.fetches <= 1;
            if (!ok) fail(c, model, "clocks with a fault", clocks, want);
            runs++;
        }
        m.fail = m.failOperand = -1;
    }
}

// The instruction 8 times in a loop that stays in the cache: the clocks of 10 rounds, with DBRA (6)
void checkLoop(const Case& c, m68k::Model model) {
    static Computer m;
    const int size = 2 * (int)c.code.size(), copies = 8;
    for (int way = STEP; way <= (model == m68k::Model::M68030 ? WITH_BLOCKS : RUN); way++) {
        if (!setUp(m, c, model, (Way)way)) fail(c, model, "the setup", 0, 1);
        for (int i = 0; i < copies; i++)
            for (size_t j = 0; j < c.code.size(); j++) m.put((uint32_t)(CODE + 4 + i * size + 2 * (int)j), c.code[j]);
        const uint32_t end = (uint32_t)(CODE + 4 + copies * size);
        m.put(end, 0x51cf); // DBRA D7,start
        m.put(end + 2, (uint16_t)(-copies * size - 2));
        m.put(end + 4, 0x11c0); // MOVE.B D0,(MARK).W
        m.put(end + 6, MARK);
        m.put(end + 8, 0x60fe); // BRA to itself
        m.repeat = true;
        int clocks[2] = {0, 0};
        for (int k = -1; k < 2; k++) { // the first run brings the code into the cache
            start(m, c, 50 + 10 * (uint32_t)(k > 0));
            m.marked = 0;
            while (!m.marked) way == STEP ? m.cpu.step() : m.cpu.run(20000);
            if (k >= 0) clocks[k] = (int)(m.marked - m.begin);
        }
        m.repeat = false;
        const int got = clocks[1] - clocks[0], want = 10 * (copies * c.clocks + 6);
        if (got != want) fail(c, model, "ten rounds of a loop", got, want);
        runs++;
    }
}

} // namespace

int main() {
    for (m68k::Model model : {m68k::Model::M68020, m68k::Model::M68030}) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        for (int master = 0; master < 2; master++) checkInterrupt(model, master != 0);
        for (const Case& c : cases()) {
            check(c, model);
            if (strstr(c.name, "exception") || strstr(c.name, "violation") || strstr(c.name, "error") || strstr(c.name, ", trap"))
                continue;
            checkFaults(c, model, AGAIN_BY_RTE);
            checkFaults(c, model, BY_HANDLER);
            if (strstr(c.name, "bytes from (A0)") || strstr(c.name, "bytes to (A0)") || strstr(c.name, "long word from (A0)"))
                checkFaults(c, model, MISALIGNED);
            if (c.more < 0 || c.clocks == START + 1 || !strcmp(c.name, "FSAVE, come again") ||
                !strcmp(c.name, "FRESTORE, not ready"))
                continue; // it branches or waits
            if ((c.code[0] & 0x38) != 0x18 && (c.code[0] & 0x38) != 0x20) checkLoop(c, model); // (A0 would move)
        }
        // Line F, which the coprocessor asks for, takes its row, and the operands before it do not count again
        static Computer f;
        const Case lineF("line F", {0xf210, 0}, {0x1c0b}, 0, {}, -1), late("12 bytes, then line F", {0xf210, 0}, {0x960c, 0x1c0b}, 0, {}, -1);
        for (int way = STEP; way <= RUN; way++) {
            const int alone = clocksOf(f, lineF, model, (Way)way, true), both = clocksOf(f, late, model, (Way)way, true);
            if (both - alone != 31 + 2) fail(late, model, "clocks", both - alone, 31 + 2);
            runs++;
        }
        // At an odd word they are fetched at the end: 1 clock (Figure 8-4, Table 8-10). The cycle of the 68030 is one of
        // 2 clocks with a wait state, which counts beside it. With a NOP before, whose fetch brought the word for the start
        static Computer m;
        const Case odd("cpGEN at an odd word", {NOP, 0xf200, 0}, {DONE}, START + END, {}, 0);
        clocksOf(m, odd, model, STEP, false);
        const int got = m.cpu.step(), want = odd.clocks + (model == m68k::Model::M68030 ? 2 : 1);
        if (got != want) fail(odd, model, "clocks without the cache", got, want);
        // After a write (MOVE.L D0,(A1)): nothing of the start overlaps with it. Its end fetches code, as above
        const Case after("cpGEN after a write", {0x2280, 0xf200, 0}, {DONE}, START + END, {}, 0);
        clocksOf(m, after, model, STEP, true);
        const int next = m.cpu.step();
        if (next != want) fail(after, model, "clocks", next, want);
        runs++;
    }
    printf("%s: m68020 coprocessor_clocks_test (%d runs, %d failures)\n", failures ? "FAIL" : "PASS", runs, failures);
    return failures ? 1 : 0;
}
