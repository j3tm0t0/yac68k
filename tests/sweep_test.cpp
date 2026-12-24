// Every opcode of the 68000's instruction forms, run on the 68010 to 68060 with a few sets of operands and compared
// with a 68000 in the same build (#233). The 68000 is checked against SingleStepTests (docs/testing.md); a later model
// has to give the same registers, flags and memory, apart from the differences that the manuals name:
//
// - MOVE from SR is privileged from the 68010 on (M68000 Family Programmer's Reference Manual, PRM 6-17; on the
//   68000 it is not, PRM 4-125): in user mode the later model takes the privilege violation.
// - Exception stack frames: the 68000's has SR and PC (M68000 User's Manual, UM 6-10, Figure 6-5), the 68010's
//   adds the format word (UM Figure 6-6), and the 68020 and later have more formats (MC68030 UM 8.4, 8-32). So
//   when an exception is taken, the vector, SR and the registers are compared, but not the supervisor stack pointer
//   and the bytes written between its old and new value. The bus and address error
//   frames are different again; their vector is compared the same way. The 68010's holds the internal state that RTE
//   reloads to continue the instruction (UM 6-17, 6.3.9.2); its address registers are those from before the
//   instruction, which the manual does not say (this library's choice, docs/m68010.md): BSR to an odd address has
//   written its return address, but A7 is back after RTE. In supervisor mode the frame is below what BSR pushed.
// - RTE reads the format word on the 68010 and later (PRM 6-84): with format $0 the stack pointer ends 2 higher.
// - Flags that the PRM leaves undefined: N and V of ABCD (4-2), NBCD (4-141) and SBCD (4-170); Z, V and C of CHK, and
//   N within the bounds (4-69); N and Z of DIVS (4-92) and DIVU (4-96) on overflow, with V too on a division by zero.
// - MOVEM of registers to -(An) with An among them: the 68020 and later write the initial An less the operand size,
//   the 68000 and 68010 the initial An (PRM 4-128).
// - Bcc, BRA and BSR with the 8-bit displacement $FF: a 32-bit displacement follows on the 68020 and later
//   (PRM 4-25, 4-55, 4-59); on the 68000 it is an odd displacement. On those models the outcome is computed: the
//   branch is taken where the 68000 takes the address error of the odd target, and not taken where the 68000 goes on.
// - The 68040 takes the address error of Bcc with an odd 8-bit displacement also when the branch is not taken (MC68040
//   UM 8-8, as the README gives it), and so does the 68060 (the README has it as the 68040; M68060 User's Manual,
//   UM60 8-7, names the odd branch target). These never run to their end there; the address error counts for them. One
//   run checks the same for a 16-bit displacement (oddWordBranch()).
// - The 68060 leaves MOVEP to software: the unimplemented integer instruction exception, vector 61, before anything
//   changes (UM60 8-8). Its SR has no T0, and M selects no other stack (UM60 Figure 3-4; one SSP, 3.2.2.1).
//
// What the operands avoid, so that the models must agree: the scale and the full format of the extension word (bits
// 10-8 are 0 in every extension word: PRM 2.4, the 68000 ignores them), odd data addresses (address errors on the
// 68000, none on the 68020 and later), and the SR bits T0 and M of the 68020 in the immediates and the data registers
// (bits 14 and 12 are 0 in the extension words and in the low words of the data registers). One set has memory of any
// bytes: there MOVE <ea>,SR on the 68020 is computed with T0 and M. Not compared: clocks, the order and number of bus
// accesses and the prefetch.
//
// The list of opcodes comes from tests/opcode_map.h (written from the PRM, independent of the core). Each opcode has
// to run to its end on each model with at least one set, so that this test also runs every opcode of the 68000's
// forms on each model: the coverage check (tests/coverage/report.py) asks for that. Ending in its exception counts for
// TRAP, and for BRA and BSR with an odd 8-bit displacement (the address error of the target).
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#include "opcode_map.h"
#include "yac68k/m68k.h"
#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#ifdef YAC68K_WITH_68060
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#endif

namespace {

int failures = 0;

const uint32_t CODE = 0x00c00000, HANDLERS = 0x00e00000; // the handler of vector n is at HANDLERS + 4n
const uint32_t SSP = 0x00a00000, USP = 0x00b00000, MSP = 0x00a80000; // MSP: the 68020's master stack pointer
// The opcodes of the 68000's forms (opcode_test checks the map's count); each later model has them all
const int kOpcodes = 45815;

// Memory of 16 MB, seen at A23-A0 by every model, so that a 68020's 32-bit addresses reach the same bytes as the
// 68000's. Each byte written is journaled with its old value; undo() restores the memory after a run
class SweepBus : public m68k::Bus {
public:
    std::vector<uint8_t> m = std::vector<uint8_t>(1u << 24);
    std::vector<std::pair<uint32_t, uint8_t> > journal;

    uint32_t in(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffffff];
        return v;
    }
    void out(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) {
            const uint32_t at = (a + (uint32_t)i) & 0xffffff;
            journal.push_back(std::make_pair(at, m[at]));
            m[at] = (uint8_t)(v >> (8 * (n - 1 - i)));
        }
    }
    void poke(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) m[(a + (uint32_t)i) & 0xffffff] = (uint8_t)(v >> (8 * (n - 1 - i)));
    }
    // The bytes written, with their final values, by address
    std::vector<std::pair<uint32_t, uint8_t> > written() const {
        std::vector<std::pair<uint32_t, uint8_t> > w;
        for (size_t i = 0; i < journal.size(); i++) w.push_back(std::make_pair(journal[i].first, m[journal[i].first]));
        std::sort(w.begin(), w.end());
        w.erase(std::unique(w.begin(), w.end()), w.end());
        return w;
    }
    void undo() {
        for (size_t i = journal.size(); i-- > 0;) m[journal[i].first] = journal[i].second;
        journal.clear();
    }

    uint8_t read8(uint32_t a, int) override { return (uint8_t)in(a, 1); }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)in(a, 2); }
    uint32_t read32(uint32_t a, int) override { return in(a, 4); }
    void write8(uint32_t a, uint8_t v, int) override { out(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { out(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { out(a, 4, v); }
};

SweepBus bus;
m68k::Cpu* reference;            // the 68000
m68k::CpuState referenceStart;   // its state at the start of the set

// Memory that no set gives a value. Restricted: words of even bytes, none zero, with bits 15, 14 and 12 clear (no T1,
// T0 or M if the program takes one as SR), so that data from memory is an even address and a divisor other than 0.
// Full: any byte, so that memory operands reach carry, overflow and the sign (no address is taken from memory but the
// stack frames below, which are written by fill(); MOVE <ea>,SR is computed for T0 and M)
uint8_t pattern(uint32_t a, bool full) {
    const uint32_t h = (a * 0x9e3779b1u) >> 24;
    if (full) return (uint8_t)h;
    return (uint8_t)(a & 1 ? (h & 0xfc) | 0x02 : (h & 0x2c) | 0x02);
}

// What RTE, RTR, RTS and RTD find on the stacks: SR $2704 (or CCR $04) with PC $00003000 for RTE and RTR, format $0
// (68010 and later); RTS and RTD take $27040000. On the user stack: SR $0000, RTS to $00003000
const uint16_t kSupervisorFrame[4] = {0x2704, 0x0000, 0x3000, 0x0000};
const uint16_t kUserFrame[4] = {0x0000, 0x3000, 0x0000, 0x3000};

struct Set {
    uint16_t sr;
    bool fullMemory; // pattern()
    uint16_t words[8]; // after the opcode: its extension words, whatever the instruction takes from them
    uint32_t d[8], a[7];
};

// The CCRs make every condition false in one of the sets (and true in another), so that each Bcc with an odd
// displacement runs to its end somewhere: 0 (HI, CC, NE, VC, PL, GE, GT true), $1F, and $18 (N and X: GE false).
// The first word is the immediate of MOVE, ANDI, ORI, EORI to SR and of STOP: S set or a change to user mode
const Set kSets[] = {
    {0x2000,
     false,
     {0x2040, 0x0846, 0x6080, 0x00fe, 0x4810, 0x1006, 0x2808, 0x0002},
     {0, 2, 0x10, 0x2ffe, 0x80000000, 0x00000002, 0x00010000, 0x12348678},
     {0x00100000, 0x00110000, 0x00120000, 0x00130000, 0x00140000, 0x00150000, 0x00160000}},
    {0x201f,
     true,
     {0x2848, 0x30f0, 0x0004, 0x8002, 0x4000, 0x6880, 0x00c0, 0x0010},
     {0x0000a0fe, 0x00000040, 0xffff8000, 0x00000006, 0x7fff8ffe, 0x00000100, 0x00008998, 0xfffe0000},
     {0x00100100, 0x00110100, 0x00120100, 0x00130100, 0x00140100, 0x00150100, 0x00160100}},
    {0x2018,
     false,
     {0x0060, 0xf8fe, 0x0802, 0x2020, 0x8840, 0x0040, 0x1868, 0x4004},
     {0x00000032, 0x87652320, 0x0000001e, 0x00000002, 0x0000003e, 0x00000040, 0x00000400, 0x00002400},
     {0x00100200, 0x00fffff0, 0x00120200, 0x00130200, 0x00140200, 0x00fffffc, 0x00160200}},
    // User mode
    {0x0004,
     false,
     {0x0848, 0x2040, 0x00fe, 0x9006, 0x0010, 0x4848, 0x6000, 0x0020},
     {0x00000008, 0x00000002, 0x00000064, 0x00000000, 0x0000000c, 0x00000000, 0x00002ffe, 0x00000000},
     {0x00100300, 0x00110300, 0x00120300, 0x00130300, 0x00140300, 0x00150300, 0x00160300}},
};
const int kSetCount = (int)(sizeof kSets / sizeof kSets[0]);

struct Outcome {
    m68k::Registers r;
    int vector = -1; // the exception taken, or -1
    bool stopped = false, halted = false;
    uint16_t format = 0; // with an exception: the format word of the frame (68010 and later)
    // With an exception: the SR and PC at the start of the frame (on the 68000 outside the address error too), and the
    // long word at +8 (the instruction address of format $2). Expected outcomes: whether frameSr and framePc are known
    uint16_t frameSr = 0;
    uint32_t framePc = 0, frameAddress = 0;
    bool frameKnown = false;
    std::vector<std::pair<uint32_t, uint8_t> > writes;
    // Expected outcomes: the stack pointer at the start of the exception processing, and the 68000's frame, whose
    // bytes are not compared ([frameLow, frameHigh), empty if want has none)
    uint32_t before = 0, frameLow = 0, frameHigh = 0;
};

struct Model {
    const char* name;
    m68k::Model model;
    unsigned map; // in opcode_map.h
    bool from68020;
    std::unique_ptr<m68k::Cpu> cpu;
    m68k::CpuState start[kSetCount];
    int completed[65536]; // sets in which the opcode ran to its end
};

void fill(const Set& s) {
    for (uint32_t a = 0; a < (1u << 24); a++) bus.m[a] = pattern(a, s.fullMemory);
    for (uint32_t v = 0; v < 256; v++) bus.poke(4 * v, 4, HANDLERS + 4 * v);
    for (int i = 0; i < 8; i++) bus.poke(CODE + 2 + 2 * (uint32_t)i, 2, s.words[i]);
    for (int i = 0; i < 4; i++) {
        bus.poke(SSP + 2 * (uint32_t)i, 2, kSupervisorFrame[i]);
        bus.poke(USP + 2 * (uint32_t)i, 2, kUserFrame[i]);
    }
}

bool prepare(m68k::Cpu& cpu, const Set& s, m68k::CpuState& state) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = s.d[i];
    for (int i = 0; i < 7; i++) r.a[i] = s.a[i];
    r.usp = USP;
    r.ssp = SSP;
    r.sr = s.sr;
    r.pc = CODE;
    r.prefetch[0] = 0x4e71;
    r.prefetch[1] = s.words[0];
    cpu.setRegisters(r);
    const m68k::Model model = cpu.model();
    if (model != m68k::Model::M68000 && model != m68k::Model::M68010 && model != m68k::Model::M68060) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.msp = MSP;
        if (!cpu.setControlRegisters(c)) return false;
    }
    cpu.saveState(state);
    return true;
}

Outcome run(m68k::Cpu& cpu, const m68k::CpuState& start, const Set& s, uint16_t op) {
    Outcome o;
    if (!cpu.loadState(start)) {
        printf("loadState failed\n");
        failures++;
    }
    m68k::Registers r;
    cpu.getRegisters(r);
    r.prefetch[0] = op;
    r.prefetch[1] = s.words[0];
    cpu.setRegisters(r);
    bus.poke(CODE, 2, op);
    cpu.step();
    cpu.getRegisters(o.r);
    o.vector = o.r.pc >= HANDLERS && o.r.pc < HANDLERS + 0x400 && !(o.r.pc & 3) ? (int)(o.r.pc - HANDLERS) / 4 : -1;
    o.stopped = cpu.stopped();
    o.halted = cpu.halted();
    if (o.vector >= 0) {
        o.format = (uint16_t)bus.in(o.r.ssp + 6, 2);
        o.frameSr = (uint16_t)bus.in(o.r.ssp, 2);
        o.framePc = bus.in(o.r.ssp + 2, 4);
        o.frameAddress = bus.in(o.r.ssp + 8, 4);
    }
    o.writes = bus.written();
    bus.undo();
    return o;
}

// The size of an exception frame by its format: $0 and $8 of the 68010 (UM Figure 6-6, 6-10; Figure 6-8, 6-18), $2,
// $A and $B of the 68020 (MC68030 UM Table 8-6, 8-33 to 8-35). -1 for another format
int frameSize(int format) {
    switch (format) {
    case 0x0: return 8;
    case 0x2: return 12;
    case 0x8: return 58;
    case 0xa: return 32;
    case 0xb: return 92;
    default: return -1;
    }
}

// The bytes written outside a frame, [low, high)
typedef std::vector<std::pair<uint32_t, uint8_t> > Writes;
Writes without(const Writes& writes, uint32_t low, uint32_t high) {
    Writes w;
    for (size_t i = 0; i < writes.size(); i++) {
        const uint32_t a = writes[i].first;
        if (!(a >= low && a < high)) w.push_back(writes[i]);
    }
    return w;
}

int reported = 0;

// A value for the report: -1 (no exception) as "none"
const char* shown(long long v, char* text) {
    if (v < 0) return "none";
    snprintf(text, 20, "%llx", (unsigned long long)v);
    return text;
}

bool report(const Model& m, uint16_t op, int set, const char* what, long long got, long long want) {
    failures++;
    char g[20], w[20];
    if (++reported <= 60)
        printf("  %s $%04x (%s) set %d: %s: got %s, want %s\n", m.name, op, findModelForm(op, M68000).name, set, what,
               shown(got, g), shown(want, w));
    return false;
}

// SR bits that the PRM leaves undefined after this instruction (with the 68000's outcome)
uint16_t undefinedFlags(uint16_t op, const Outcome& ref) {
    if ((op & 0xf1f0) == 0xc100 || (op & 0xf1f0) == 0x8100 || (op & 0xffc0) == 0x4800) return 0x0a; // ABCD SBCD NBCD
    if ((op & 0xf1c0) == 0x4180) return ref.vector == 6 ? 0x07 : 0x0f;                              // CHK
    if ((op & 0xf0c0) == 0x80c0) { // DIVU, DIVS
        if (ref.vector == 5) return 0x0e;
        if (ref.vector < 0 && (ref.r.sr & 0x02)) return 0x0c;
    }
    return 0;
}

// The 68040 and the 68060
bool from68040(const Model& m) { return m.model == m68k::Model::M68040 || m.model == m68k::Model::M68060; }

// The frame formats of the model for an exception: $0, the 68010's $8 for the address error (UM 6-10, 6-18); on the
// 68020 $2 for CHK, zero divide and TRAPV, and $A or $B for the address error (MC68030 UM Table 8-6, 8-33, 8-34)
// The 68040: $2 for the address error too (README, "MC68040"), as the 68060; there vector 61 has $0
bool formatAllowed(const Model& m, int vector, int format) {
    if (!m.from68020) return format == (vector == 3 ? 0x8 : 0x0);
    if (from68040(m)) // the 68060: UM60 Table 8-1, 8-4
        return format == (vector == 3 || (vector >= 5 && vector <= 7) ? 0x2 : 0x0);
    if (vector == 3) return format == 0xa || format == 0xb;
    if (vector == 5 || vector == 6 || vector == 7) return format == 0x2;
    return format == 0x0;
}

bool same(const Model& m, uint16_t op, int set, const Outcome& got, const Outcome& want, uint16_t undefined) {
    bool ok = true;
    if (got.vector != want.vector) return report(m, op, set, "exception vector", got.vector, want.vector);
    if (got.stopped != want.stopped) ok = report(m, op, set, "stopped", got.stopped, want.stopped);
    if (got.halted != want.halted) ok = report(m, op, set, "halted", got.halted, want.halted);
    uint32_t low = 0, high = 0; // the frame written
    if (got.vector >= 0) {
        // The frame: its format and vector offset, and the stack pointer after it
        const int format = got.format >> 12;
        int size = frameSize(format);
        if (m.from68020 && !from68040(m) && got.vector == 3 && format != 0xa && format != 0xb) {
            size = 14; // the README (68020): "Not yet: the bus and address error frames $A and $B", the 68000's frame
        } else {
            if (!formatAllowed(m, got.vector, format) || size < 0)
                return report(m, op, set, "the frame's format", format, -1);
            if ((got.format & 0xfff) != 4 * got.vector)
                ok = report(m, op, set, "the frame's vector offset", got.format & 0xfff, 4 * got.vector);
        }
        if (got.r.ssp != want.before - (uint32_t)size)
            return report(m, op, set, "SSP after the exception", got.r.ssp, want.before - (uint32_t)size);
        low = got.r.ssp;
        high = want.before;
        if (want.frameKnown) {
            if ((got.frameSr & ~undefined) != (want.frameSr & ~undefined))
                ok = report(m, op, set, "the stacked SR", got.frameSr, want.frameSr);
            if (got.framePc != want.framePc) ok = report(m, op, set, "the stacked PC", got.framePc, want.framePc);
            // Format $2: the address of the instruction that caused the exception (MC68030 UM Table 8-6, 8-33)
            if (format == 0x2 && got.frameAddress != CODE)
                ok = report(m, op, set, "the instruction address in the frame", got.frameAddress, CODE);
        }
    }
    for (int i = 0; i < 8; i++)
        if (got.r.d[i] != want.r.d[i]) ok = report(m, op, set, "a data register", got.r.d[i], want.r.d[i]);
    for (int i = 0; i < 7; i++)
        if (got.r.a[i] != want.r.a[i]) ok = report(m, op, set, "an address register", got.r.a[i], want.r.a[i]);
    if (got.r.usp != want.r.usp) ok = report(m, op, set, "USP", got.r.usp, want.r.usp);
    if (got.vector < 0 && got.r.ssp != want.r.ssp) ok = report(m, op, set, "SSP", got.r.ssp, want.r.ssp);
    if ((got.r.sr & ~undefined) != (want.r.sr & ~undefined)) ok = report(m, op, set, "SR", got.r.sr, want.r.sr);
    if (got.r.pc != want.r.pc) ok = report(m, op, set, "PC", got.r.pc, want.r.pc);
    // Each without its own frame only: a write of the model next to its frame is compared (the 68010's frame may end
    // 4 bytes lower than the 68000's)
    const Writes g = without(got.writes, low, high), w = without(want.writes, want.frameLow, want.frameHigh);
    if (g != w) {
        size_t i = 0;
        while (i < g.size() && i < w.size() && g[i] == w[i]) i++;
        if (i < g.size() && i < w.size() && g[i].first == w[i].first)
            ok = report(m, op, set, "the byte written at the address", (long long)g[i].first << 8 | g[i].second,
                        (long long)w[i].first << 8 | w[i].second);
        else // the first address written by only one of them; none: -1
            ok = report(m, op, set, "the bytes written: an address", i < g.size() ? (long long)g[i].first : -1,
                        i < w.size() ? (long long)w[i].first : -1);
    }
    return ok;
}

// Bcc (not BRA or BSR) with an odd 8-bit displacement, which never runs to its end on the 68040 and the 68060
bool oddBranch040(uint16_t op) { return (op & 0xf001) == 0x6001 && (op & 0x0e00) && (op & 0xff) != 0xff; }

// MOVEP, which the 68060 leaves to software
bool unimplemented060(uint16_t op) { return (op & 0xf138) == 0x0108; }

// Whether the instruction ran to its end: no exception, or the one that is its purpose
bool ranToEnd(const Model& m, uint16_t op, const Outcome& o) {
    if (o.vector < 0) return true;
    if ((op & 0xfff0) == 0x4e40) return o.vector == 32 + (op & 15); // TRAP
    // BRA, BSR with an odd displacement ($FF is none on the 68020 and later)
    if ((op & 0xfe01) == 0x6001 && (!m.from68020 || (op & 0xff) != 0xff)) return o.vector == 3;
    // MOVEP on the 68060: the exception that lets software do it (UM60 8-8)
    if (m.model == m68k::Model::M68060 && unimplemented060(op)) return o.vector == 61;
    return false;
}

void check(Model& m, uint16_t op, int set, const Outcome& ref) {
    const Set& s = kSets[set];
    const Outcome got = run(*m.cpu, m.start[set], s, op);
    if (ranToEnd(m, op, got)) m.completed[op]++;
    const bool user = !(s.sr & 0x2000);
    Outcome want = ref;
    // The 68000's frame: 7 words for the address error (UM Figure 6-7, 6-17), 3 for the others (Figure 6-5, 6-10).
    // Above it, the stack pointer when the exception processing began
    // Outside the address error, the 68000's frame starts with the same SR and PC as the later ones (UM Figure 6-5,
    // 6-10; Figure 6-6; MC68030 UM Table 8-6)
    want.frameKnown = ref.vector >= 0 && ref.vector != 3;
    if (ref.vector >= 0) {
        want.frameLow = ref.r.ssp;
        want.frameHigh = want.before = ref.r.ssp + (ref.vector == 3 ? 14 : 6);
    }
    // MOVE from SR in user mode: a privilege violation from the 68010 on (PRM 6-17)
    if ((op & 0xffc0) == 0x40c0 && user) {
        want.vector = 8;
        want.r.sr = (uint16_t)((s.sr & 0xff) | 0x2000);
        want.r.pc = HANDLERS + 4 * 8;
        want.writes.clear();
        for (int i = 0; i < 8; i++) want.r.d[i] = s.d[i];
        for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
        want.r.usp = USP;
        want.before = SSP;
        want.frameKnown = true; // the SR before, the PC of the MOVE (PRM 6-17; MC68030 UM Table 8-6: "first word")
        want.frameSr = s.sr;
        want.framePc = CODE;
    }
    // The 68010's address error (only BRA, BSR and Bcc to an odd address take one here): the frame holds the state to
    // continue the instruction (UM 6-17). The manual does not say which values the address registers have then; this
    // library gives those from before the instruction (docs/m68010.md), which RTE restores. In supervisor mode the
    // frame is below what the instruction has pushed: BSR's return address, and 4 bytes for an opcode whose bits 5-0
    // look like -(A7) ($27), so that it starts at SSP - 4 for those, at SSP for the others
    if (!m.from68020 && ref.vector == 3 && got.vector == 3) {
        for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
        want.r.usp = USP;
        want.before = !user && ((op & 0xff00) == 0x6100 || (op & 0x3f) == 0x27) ? SSP - 4 : SSP;
    }
    // RTE: the format word (PRM 6-84)
    if (op == 0x4e73 && !user && ref.vector < 0) want.r.ssp += 2;
    if (m.from68020) {
        // MOVE <ea>,SR in supervisor mode loads T0 and M too (MC68030 UM Figure 1-4, 1-8): the word comes from MOVE.W
        // <ea>,D0 on the 68000. With M set, the active supervisor stack pointer is the MSP
        if ((op & 0xffc0) == 0x46c0 && !user && ref.vector < 0) {
            const Outcome source = run(*reference, referenceStart, s, (uint16_t)(0x3000 | (op & 0x3f)));
            const uint16_t w = (uint16_t)source.r.d[0];
            if (m.model == m68k::Model::M68060) {
                want.r.sr = (uint16_t)(w & 0xb71f); // no T0 (UM60 Figure 3-4), and M selects no other stack
            } else {
                want.r.sr = (uint16_t)(w & 0xf71f);
                if (w & 0x1000) want.r.ssp = MSP;
            }
        }
        // MOVEM registers to -(An), An in the list: the initial An less the size (PRM 4-128)
        if ((op & 0xffb8) == 0x48a0 && ref.vector < 0) {
            const int n = op & 7, size = op & 0x40 ? 4 : 2;
            const uint16_t mask = s.words[0];
            if (mask & (1 << (7 - n))) {
                int k = 0; // An is stored as the k-th register, from A7 down
                for (int b = 0; b <= 7 - n; b++) k += mask >> b & 1;
                const uint32_t initial = s.a[n], at = (initial - (uint32_t)(size * k)) & 0xffffff;
                const uint32_t value = initial - (uint32_t)size;
                for (size_t i = 0; i < want.writes.size(); i++) {
                    const uint32_t off = (want.writes[i].first - at) & 0xffffff;
                    if (off < (uint32_t)size) want.writes[i].second = (uint8_t)(value >> (8 * (size - 1 - (int)off)));
                }
            }
        }
        // $FF: Bcc.L, BRA.L, BSR.L (PRM 4-25, 4-55, 4-59). Taken where the 68000 takes the address error
        if ((op & 0xf0ff) == 0x60ff) {
            const bool taken = ref.vector == 3;
            want = Outcome();
            want.vector = -1;
            for (int i = 0; i < 8; i++) want.r.d[i] = s.d[i];
            for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
            want.r.usp = USP;
            want.r.ssp = SSP;
            want.r.sr = s.sr;
            const uint32_t displacement = (uint32_t)s.words[0] << 16 | s.words[1];
            want.r.pc = taken ? CODE + 2 + displacement : CODE + 6;
            if ((op & 0xff00) == 0x6100) { // BSR.L: the return address on the stack
                if (user) want.r.usp -= 4;
                else want.r.ssp -= 4;
                const uint32_t sp = user ? want.r.usp : want.r.ssp, ret = CODE + 6;
                for (int i = 0; i < 4; i++)
                    want.writes.push_back(std::make_pair(sp + (uint32_t)i, (uint8_t)(ret >> (24 - 8 * i))));
            }
        }
    }
    // The 68040 and the 68060: Bcc with an odd target takes the address error also when it does not branch (MC68040
    // UM 8-8, as the README gives it; the README has the 68060 as the 68040 there, and UM60 8-7 names the odd target)
    if (from68040(m) && oddBranch040(op) && ref.vector < 0) {
        want = Outcome();
        want.vector = 3;
        for (int i = 0; i < 8; i++) want.r.d[i] = s.d[i];
        for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
        want.r.usp = USP;
        want.r.sr = (uint16_t)((s.sr & 0x071f) | 0x2000);
        want.r.pc = HANDLERS + 4 * 3;
        want.before = SSP;
    }
    // The 68060: MOVEP takes the unimplemented integer instruction exception (UM60 8-8), before it changes anything
    if (m.model == m68k::Model::M68060 && unimplemented060(op)) {
        want = Outcome();
        want.vector = 61;
        for (int i = 0; i < 8; i++) want.r.d[i] = s.d[i];
        for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
        want.r.usp = USP;
        want.r.sr = (uint16_t)((s.sr & 0x071f) | 0x2000);
        want.r.pc = HANDLERS + 4 * 61;
        want.before = SSP;
        want.frameKnown = true; // the SR before, the PC of the MOVEP (UM60 8-8)
        want.frameSr = s.sr;
        want.framePc = CODE;
    }
    same(m, op, set, got, want, undefinedFlags(op, ref));
}

// Set 0's memory: BEQ.W with the odd displacement 3, not taken (Z clear). The 68040 and 68060 take the address error
// also then (MC68040 UM 8-8, as the README gives it), with the registers before the instruction; the others go on
void oddWordBranch(Model& m) {
    Set s = kSets[0];
    s.words[0] = 0x0003;
    bus.poke(CODE + 2, 2, s.words[0]);
    const Outcome got = run(*m.cpu, m.start[0], s, 0x6700);
    bus.poke(CODE + 2, 2, kSets[0].words[0]);
    Outcome want;
    for (int i = 0; i < 8; i++) want.r.d[i] = s.d[i];
    for (int i = 0; i < 7; i++) want.r.a[i] = s.a[i];
    want.r.usp = USP;
    want.r.ssp = SSP;
    want.r.sr = s.sr;
    want.r.pc = CODE + 4;
    want.before = SSP;
    if (from68040(m)) {
        want.vector = 3;
        want.r.sr = (uint16_t)((s.sr & 0x071f) | 0x2000);
        want.r.pc = HANDLERS + 4 * 3;
    }
    same(m, 0x6700, 0, got, want, 0);
}

} // namespace

#ifdef YAC68K_WITH_68040
m68k::M68040Unit unit; // before storage: destroyed after the Cpus
m68k::M68040Fpu fpu;
#endif
#ifdef YAC68K_WITH_68060
m68k::M68060Unit unit060;
m68k::M68060Fpu fpu060;
#endif
#ifdef YAC68K_WITH_68010
const bool kBuilt68010 = true;
#else
const bool kBuilt68010 = false;
#endif
#ifdef YAC68K_WITH_68020
const bool kBuilt68020 = true;
#else
const bool kBuilt68020 = false;
#endif
#ifdef YAC68K_WITH_68030
const bool kBuilt68030 = true;
#else
const bool kBuilt68030 = false;
#endif
Model storage[5]; // static: 262 KB each

int main() {
    m68k::Cpu theM68000(&bus);
    reference = &theM68000;
    std::vector<Model*> models;
    const struct {
        const char* name;
        m68k::Model model;
        unsigned map;
        bool from68020;
        bool built; // YAC68K_WITH_...: the model has to be available
    } kModels[] = {
        {"68010", m68k::Model::M68010, M68010, false, kBuilt68010},
        {"68020", m68k::Model::M68020, M68020, true, kBuilt68020},
        {"68030", m68k::Model::M68030, M68030, true, kBuilt68030},
#ifdef YAC68K_WITH_68040
        {"68040", m68k::Model::M68040, M68040, true, true},
#endif
#ifdef YAC68K_WITH_68060
        {"68060", m68k::Model::M68060, M68060, true, true},
#endif
    };
    for (const auto& k : kModels) {
        if (!m68k::Cpu::modelAvailable(k.model)) {
            if (!k.built) continue;
            printf("%s: in the build, but not available\n", k.name);
            return 1;
        }
        Model* m = &storage[models.size()];
        m->name = k.name;
        m->model = k.model;
        m->map = k.map;
        m->from68020 = k.from68020;
        m->cpu.reset(new m68k::Cpu(&bus));
#ifdef YAC68K_WITH_68040
        if (k.model == m68k::Model::M68040 && !m->cpu->set68040(&unit, &fpu)) {
            printf("set68040 failed\n");
            return 1;
        }
#endif
#ifdef YAC68K_WITH_68060
        if (k.model == m68k::Model::M68060 && !m->cpu->set68060(&unit060, &fpu060)) {
            printf("set68060 failed\n");
            return 1;
        }
#endif
        if (!m->cpu->setModel(k.model)) {
            printf("setModel %s failed\n", k.name);
            return 1;
        }
        models.push_back(m);
    }
    if (models.empty()) {
        printf("no model besides the 68000 in this build\n");
        return 1;
    }
    for (int set = 0; set < kSetCount; set++) {
        const Set& s = kSets[set];
        for (int i = 0; i < 8; i++) {
            if ((s.words[i] & 0x0701) != 0) printf("set %d word %d: bits 10-8 or 0 set\n", set, i), failures++;
        }
        if (s.words[0] & 0xd000) printf("set %d: T1, T0 or M in the first word\n", set), failures++;
        fill(s);
        bool prepared = prepare(theM68000, s, referenceStart);
        for (size_t i = 0; i < models.size(); i++) prepared &= prepare(*models[i]->cpu, s, models[i]->start[set]);
        if (!prepared) {
            printf("set %d: setControlRegisters failed\n", set);
            return 1;
        }
        for (int op = 0; op < 65536; op++) {
            const Match base = findModelForm(op, M68000);
            if (!base.name || base.kind != INSTRUCTION || base.ambiguous) continue;
            const Outcome ref = run(theM68000, referenceStart, s, (uint16_t)op);
            for (size_t i = 0; i < models.size(); i++) {
                const Match later = findModelForm(op, models[i]->map);
                if (!later.name || later.kind != INSTRUCTION || later.ambiguous) continue;
                check(*models[i], (uint16_t)op, set, ref);
            }
        }
        if (set == 0) {
            for (size_t i = 0; i < models.size(); i++) oddWordBranch(*models[i]);
        }
    }
    for (size_t i = 0; i < models.size(); i++) {
        int never = 0, count = 0, odd = 0;
        for (int op = 0; op < 65536; op++) {
            const Match base = findModelForm(op, M68000), later = findModelForm(op, models[i]->map);
            if (!base.name || base.kind != INSTRUCTION || base.ambiguous) continue;
            if (!later.name || later.kind != INSTRUCTION || later.ambiguous) continue;
            count++;
            if (models[i]->completed[op]) continue;
            if (from68040(*models[i]) && oddBranch040((uint16_t)op)) { // check() has compared its address error
                odd++;
                continue;
            }
            failures++;
            if (++never <= 20) printf("  %s $%04x (%s): never ran to its end\n", models[i]->name, op, base.name);
        }
        printf("%s: %d opcodes, %d never ran to their end", models[i]->name, count, never);
        if (from68040(*models[i])) {
            // 14 conditions, 127 odd displacements but $FF
            printf(", %d Bcc with an odd displacement that take the address error", odd);
            if (odd != 14 * 127) printf("\n  not %d", 14 * 127), failures++;
        }
        printf("\n");
        if (count != kOpcodes) printf("  %s: %d opcodes, not %d\n", models[i]->name, count, kOpcodes), failures++;
    }
    printf(failures ? "%d failures\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
