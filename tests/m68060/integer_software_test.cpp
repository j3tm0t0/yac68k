// Programs on the MC68060 with software for the integer instructions that it does not have (M14.14): the package in
// integer_software.h finishes MOVEP, CHK2, CMP2, CAS2, the multiplications and divisions with 64 bits and misaligned
// CAS. The same program runs on an MC68020 and an MC68040, which have these instructions, all from this library, and
// has to give the same results and exceptions.
//
// - literal cases, whose results are from the PRM and not from the other models
// - random programs: every one of these instructions with every addressing mode and size, between other instructions,
//   in user and supervisor mode, and against the MC68040 also with trace (the MC68020 traces after CHK and a division
//   by zero as well). On the MC68060 interrupts come between any two instructions, also of the package and of the
//   handlers behind it
//
// Compared in front of each instruction and at each exception that a handler of the user gets: SR, PC, all registers;
// at exceptions the vector and the address in the frame, and S, T1 and the interrupt mask in the handler. At the end:
// the memory, and with the MC68020 the bytes that were read as program references. The flags that the PRM leaves
// undefined are left out, and a MOVE to CCR follows. After a division by zero these are N, Z and V; C is defined, 0
// (PRM 4-92, 4-96).
//
// UM: M68060 User's Manual, PRM: M68000 Family Programmer's Reference Manual.
#include <initializer_list>
#include <stdio.h>
#include <string.h>

#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

#include "integer_software.h"

namespace {

using m68k::Model;
using m68k::Registers;
using software060::Package;
using software060::Ram;

int failures = 0;

const uint32_t kStart = 0x1000, kIsp = 0x5f00, kUsp = 0x5000; // the program; the stacks grow down from here
const uint32_t kStackData = kIsp - 0x40;                      // A7 as an operand of programs in supervisor mode
const uint32_t kData = 0x6000, kPointers = 0x7e00, kEnd = 0x8000;
const uint32_t kPackage = 0x10000, kHandlers = 0x10400; // a NOP and RTE for each vector
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const int kInstructions = 160;

// The bits of the SR that all three models have: without T0 and M
const uint32_t kSrBits = 0xa71f;
const uint32_t kSystemBits = 0xa700; // those of them that a handler starts with, whatever the program's flags are

struct Record {
    int vector;  // 0: in front of an instruction of the program
    uint32_t sr, pc, address, unknown;
    Registers r;
};

struct Program {
    uint32_t starts[kInstructions]; // the address of each instruction
    int count;
    uint32_t end;
    uint16_t sr;
};

class Machine : public m68k::Bus {
public:
    Ram ram;
    m68k::Cpu cpu;
    Record records[2 * kInstructions + 8];
    int count = 0;
    bool finished = false;
    unsigned long interrupts = 0;          // taken
    unsigned long inHandlers = 0;          // of them: in a handler that the package went to from a locked sequence
    uint64_t programReads = 0;             // the sum of a number for each byte of data that was a program reference
    unsigned long programBytes = 0;        // and how many
    unsigned long inLock = 0, lastWrites = 0; // accesses to operands with L in BUSCR, and with L and LE
    unsigned long wrongLock = 0;           // with other bits than the package wants, or a read with LE
    Package package;

    explicit Machine(Model model) : cpu(this), model_(model) {
        ready_ = true;
#ifdef YAC68K_WITH_68040
        if (model == Model::M68040) ready_ = cpu.set68040(&unit40_, &fpu40_);
#endif
        if (model == Model::M68060) ready_ = cpu.set68060(&unit60_, &fpu60_);
        ready_ = ready_ && m68k::Cpu::modelAvailable(model) && cpu.setModel(model);
    }
    bool ready() const { return ready_; }

    // The program and its data are in the memory. random: 0, or the seed of the interrupts
    void run(const Program& p, uint64_t random) {
        for (uint32_t v = 0; v < 256; v++) {
            ram.put(4 * v, 4, v == 0 ? kIsp : v == 1 ? kStart : kHandlers + 4 * v);
            ram.put(kHandlers + 4 * v, 2, NOP);
            ram.put(kHandlers + 4 * v + 2, 2, RTE);
        }
        if (model_ == Model::M68060) {
            package.install(ram, kPackage);
            ram.put(4 * 61, 4, package.entry());
        }
        count = 0;
        finished = false;
        package.lockedAt = 0;
        programReads = 0;
        cpu.setIPL(0);
        cpu.reset();
        Registers r;
        cpu.getRegisters(r);
        for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01234567u * (i + 1);
        for (uint32_t i = 0; i < 7; i++) r.a[i] = kData + 0x100 * i;
        r.usp = kUsp;
        r.sr = p.sr;
        r.pc = kStart;
        r.prefetch[0] = (uint16_t)ram.get(kStart, 2);
        r.prefetch[1] = (uint16_t)ram.get(kStart + 2, 2);
        cpu.setRegisters(r);
        int next = 0;
        for (long steps = 0; steps < 200000 && !cpu.halted(); steps++) {
            const uint32_t pc = cpu.pc();
            bool quiet = false; // no interrupt here: what is done here is done once
            if (next < p.count && pc == p.starts[next]) {
                record(0);
                next++;
            }
            if (pc == p.end) {
                record(0);
                finished = true;
                return;
            }
            if (pc >= kHandlers && pc < kHandlers + 0x400 && !(pc & 3)) {
                const int vector = (int)(pc - kHandlers) / 4;
                if (vector == 24 + 2) {
                    interrupts++;
                    cpu.getRegisters(r);
                    const uint32_t from = ram.get(r.ssp + 2, 4); // in a handler with a frame $2 below this one?
                    if (from >= kHandlers && from < kHandlers + 0x400 && package.lockedAt &&
                        ram.get(r.ssp + 16, 4) == package.lockedAt)
                        inHandlers++;
                } else {
                    record(vector);
                }
                quiet = true;
            }
            if (model_ == Model::M68060) {
                if (pc == package.entry()) package.begin(), quiet = true;
                if (pc == package.hook()) {
                    if ((buscr() & 0xa0000000) != package.lockBits()) wrongLock++; // set or cleared by the last step
                    cpu.getRegisters(r);
                    package.handle(ram, r.ssp);
                    quiet = true;
                }
            }
            bool interrupt = false;
            if (random && !quiet) {
                random ^= random >> 12, random ^= random << 25, random ^= random >> 27; // xorshift64
                interrupt = random % 13 == 0;
            }
            if (interrupt) cpu.setIPL(2);
            cpu.step();
            if (interrupt) cpu.setIPL(0);
        }
    }
    uint32_t buscr() const {
        m68k::Control060Registers c;
        cpu.getControl060Registers(c);
        return c.buscr;
    }

    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)read(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)read(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return read(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int) override { write(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { write(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { write(a, 4, v); }

private:
    Model model_;
    bool ready_;
#ifdef YAC68K_WITH_68040
    m68k::M68040Unit unit40_;
    m68k::M68040Fpu fpu40_;
#endif
    m68k::M68060Unit unit60_;
    m68k::M68060Fpu fpu60_;

    uint32_t read(uint32_t a, int size, int fc) {
        checkLock(a, false);
        if (a >= kData && a < kEnd) { // no instructions there
            // The bus does not show it on the MC68060 (UM Table 4-2), but SFC does: only the package sets it
            uint32_t space = (uint32_t)fc;
            if (model_ == Model::M68060) {
                m68k::ControlRegisters c;
                cpu.getControlRegisters(c);
                space = c.sfc;
            }
            for (int i = 0; i < size && (space & 3) == 2; i++, programBytes++)
                programReads += (a + (uint32_t)i) * (uint64_t)0x9e3779b97f4a7c15ULL ^ space;
        }
        return ram.get(a, size);
    }
    void write(uint32_t a, int size, uint32_t v) {
        checkLock(a, true);
        ram.put(a, size, v);
    }
    void checkLock(uint32_t a, bool isWrite) {
        if (!package.lockBits() || a != package.address()) return;
        const uint32_t bits = buscr() & 0xa0000000;
        inLock += bits >> 31;
        lastWrites += bits == 0xa0000000;
        if (bits != package.lockBits() || (!isWrite && bits != 0x80000000)) wrongLock++;
    }

    void record(int vector) {
        if (count == (int)(sizeof records / sizeof *records)) return;
        Record& e = records[count++];
        cpu.getRegisters(e.r);
        e.vector = vector;
        e.sr = vector ? ram.get(e.r.ssp, 2) : e.r.sr;
        e.pc = vector ? ram.get(e.r.ssp + 2, 4) : e.r.pc;
        const uint32_t format = vector ? ram.get(e.r.ssp + 6, 2) : 0;
        e.address = format >> 12 == 2 ? ram.get(e.r.ssp + 8, 4) : 0;
        e.unknown = package.undefined;
        if (!vector) package.undefined = 0; // the MOVE to CCR is next
    }
};

// ---- Random programs ----

class Generator {
public:
    Generator(uint64_t seed, Ram& ram, Program& p, bool supervisor, bool traced)
        : state_(seed), ram_(ram), p_(p), supervisor_(supervisor), at_(kStart) {
        p.count = 0;
        p.sr = (uint16_t)((supervisor ? 0x2000 : 0) | (traced ? 0x8000 : 0) | below(2) << 8 | below(32));
        for (uint32_t a = kData; a < kEnd; a += 4) ram.put(a, 4, (uint32_t)random());
        if (supervisor) set(15, kStackData);
        while (p.count < kInstructions - 24) {
            switch (below(12)) {
            case 0: movep(); break;
            case 1: case 2: bounds(); break;
            case 3: case 4: cas(); break;
            case 5: case 6: cas2(); break;
            case 7: case 8: multiply(); break;
            case 9: case 10: divide(); break;
            default: other(); break;
            }
        }
        p.end = at_;
        put(NOP);
        put(NOP);
    }

private:
    uint64_t state_;
    Ram& ram_;
    Program& p_;
    bool supervisor_;
    uint32_t at_;
    uint32_t pointers_ = 0;

    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12, state_ ^= state_ << 25, state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }
    uint32_t below(uint32_t n) { return (uint32_t)((random() >> 32) % n); }
    uint32_t number() { // often at an edge
        static const uint32_t kEdges[] = {0, 1, 2, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff, 0x10000, 0x7fffffff,
                                          0x80000000, 0x80000001, 0xfffffffe, 0xffffffff};
        switch (below(3)) {
        case 0: return kEdges[below(15)];
        case 1: {
            const uint32_t v = (uint32_t)random(); // one statement for each number: the order is the same everywhere
            return v >> below(32);
        }
        default: return (uint32_t)random();
        }
    }

    void put(uint32_t w) { ram_.put(at_, 2, w), at_ += 2; }
    void begin(uint32_t w) { p_.starts[p_.count++] = at_, put(w); }
    void set(uint32_t reg, uint32_t v) { // MOVE.L #v,Dn or MOVEA.L #v,An
        begin((reg < 8 ? 0x203c : 0x207c) | (reg & 7) << 9);
        put(v >> 16), put(v & 0xffff);
    }
    void store(uint32_t a, uint32_t v) { // MOVE.L #v,a
        begin(0x23fc);
        put(v >> 16), put(v & 0xffff), put(a >> 16), put(a & 0xffff);
    }
    void clearFlags() { begin(0x44fc), put(below(32)); } // MOVE #,CCR: no undefined flags are left

    uint32_t anyRegister() { return below(supervisor_ ? 15 : 16); } // A7 is the stack
    uint32_t address(uint32_t size) { return kData + below(kPointers - kData - size); }

    // An effective address. pick() chooses the mode and the place of the operand; the operand and the data registers
    // are set then, and finish() sets the registers of the address and emits the instruction
    enum Modes { kControl = 0, kAlterable = 1, kData4 = 2 }; // + (An)+, -(An), no PC; + (An)+, -(An), Dn, #
    struct Ea {
        uint32_t mode, reg, target, value;
        bool stack; // A7 in supervisor mode
    };
    Ea pick(Modes modes, uint32_t size) {
        Ea e = {0, 0, 0, 0, false};
        for (;;) {
            e.mode = below(8), e.reg = below(8);
            if (e.mode == 1) continue;
            if (e.mode == 0 && modes != kData4) continue;
            if ((e.mode == 3 || e.mode == 4) && modes == kControl) continue;
            if (e.mode == 7 && e.reg > (modes == kControl ? 3u : modes == kAlterable ? 1u : 4u)) continue;
            e.stack = supervisor_ && e.reg == 7 && e.mode >= 2 && e.mode <= 6;
            if (e.stack && e.mode == 4) continue; // below A7: see integer_software.h
            break;
        }
        e.target = e.stack ? kStackData + 0x20 + 2 * below(8) : address(size);
        if (e.stack) set(15, kStackData);
        return e;
    }
    void finish(const Ea& e, uint32_t op, const uint16_t* ext, int count, uint32_t size) {
        uint16_t w[8];
        int n = 0;
        const uint32_t bias = (uint32_t)(int32_t)(int16_t)random();
        // Where the address registers are set, and where the extension words will be, for the PC-relative modes
        uint32_t base = 0, x = 16, xv = 0;
        const bool relative = e.mode == 7 && (e.reg == 2 || e.reg == 3);
        const bool indexed = e.mode == 6 || (e.mode == 7 && e.reg == 3);
        const uint32_t brief = indexed ? below(3) == 0 : 0;
        if (indexed) {
            do x = anyRegister(); while (!relative && x == 8 + e.reg);
        }
        const uint32_t pc = at_ + (e.mode >= 2 && e.mode <= 6 ? 6 : 0) + (indexed ? 6 : 0) + 2 + 2 * (uint32_t)count;
        if (e.mode == 2 || e.mode == 3) base = e.target;
        if (e.mode == 4) base = e.target + size;
        if (e.mode == 5) {
            const uint32_t d = e.stack ? 2 * below(16) : bias;
            base = e.target - d, w[n++] = (uint16_t)d;
        }
        if (indexed) {
            const bool isLong = below(2) != 0;
            const uint32_t scale = brief && relative ? 0 : below(4);
            uint32_t disp = brief ? (uint32_t)(int32_t)(int8_t)random() : 0;
            uint32_t v = isLong ? (uint32_t)random() : bias;
            if (e.stack) v = below(2), disp &= 7;
            if (brief && relative) v = e.target - pc - disp;
            xv = isLong ? v : (uint32_t)random() << 16 | (v & 0xffff);
            const uint32_t index = v << scale;
            uint32_t word = x << 12 | (isLong ? 0x800 : 0) | scale << 9;
            if (brief) {
                w[n++] = (uint16_t)(word | (disp & 0xff));
                base = e.target - disp - index;
            } else {
                // PRM Figure 2-1: BS, IS, the size of bd, and memory indirect in front of or behind the index
                bool noBase = below(4) == 0, noIndex = below(4) == 0;
                if (e.stack) noBase = false;
                // 0 no, 1 with the index in front, 2 behind. Not with the stack pointer: it would leave the stack
                uint32_t indirect = pointers_ < 60 && !e.stack ? below(3) : 0;
                if (noIndex && indirect == 2) indirect = 1;
                const uint32_t od = below(3) + 1; // null, word, long
                const uint32_t outer = od == 1 ? 0 : od == 2 ? bias : (uint32_t)random();
                uint32_t first = e.target; // what base + bd (+ index) has to give
                if (indirect) {
                    first = kPointers + 8 * pointers_++ + below(4);
                    ram_.put(first, 4, e.target - outer - (indirect == 2 ? index : 0));
                }
                if (!noIndex && indirect != 2) first -= index;
                uint32_t bd = 1 + below(3), inner = bd == 1 ? 0 : bd == 2 ? bias : (uint32_t)random();
                if (e.stack) bd = 1, inner = 0;
                if (relative && !noBase) bd = 3, inner = first - pc;
                if (noBase) bd = 3, inner = first;
                base = first - inner;
                word |= 0x100 | (noBase ? 0x80 : 0) | (noIndex ? 0x40 : 0) | bd << 4;
                if (indirect) word |= od | (indirect == 2 ? 4 : 0);
                w[n++] = (uint16_t)word;
                if (bd == 3) w[n++] = (uint16_t)(inner >> 16);
                if (bd >= 2) w[n++] = (uint16_t)inner;
                if (indirect && od == 3) w[n++] = (uint16_t)(outer >> 16);
                if (indirect && od >= 2) w[n++] = (uint16_t)outer;
            }
        }
        if (e.mode == 7 && e.reg == 0) w[n++] = (uint16_t)e.target;
        if (e.mode == 7 && e.reg == 1) w[n++] = (uint16_t)(e.target >> 16), w[n++] = (uint16_t)e.target;
        if (e.mode == 7 && e.reg == 2) w[n++] = (uint16_t)(e.target - pc);
        if (e.mode == 7 && e.reg == 4) w[n++] = (uint16_t)(e.value >> 16), w[n++] = (uint16_t)e.value;
        if (indexed) set(x, xv);
        if (e.mode >= 2 && e.mode <= 6) set(8 + e.reg, base);
        begin(op | e.mode << 3 | e.reg);
        for (int i = 0; i < count; i++) put(ext[i]);
        for (int i = 0; i < n; i++) put(w[i]);
        if (e.stack) {
            if (e.mode != 3) begin(0x2039), put(e.target >> 16), put(e.target & 0xffff); // MOVE.L the operand,D0
            set(15, kStackData);
        }
    }

    void movep() {
        const uint32_t dn = below(8), an = anyRegister() % 7;
        const uint32_t d = (uint32_t)(int32_t)(int16_t)random();
        set(8 + an, address(8) - d);
        begin(0x0108 | dn << 9 | below(4) << 6 | an);
        put(d & 0xffff);
    }

    void bounds() { // CHK2, CMP2
        const uint32_t s = below(3), size = 1u << s, m = size == 4 ? 0xffffffff : (1u << (8 * size)) - 1;
        const uint32_t top = below(2) ? (m >> 1) + 1 : 0; // signed or unsigned: the order of the bounds
        uint32_t low = number() & m, high = below(6) ? number() & m : low;
        if ((low ^ top) > (high ^ top)) {
            const uint32_t t = low;
            low = high, high = t;
        }
        const uint32_t kNear[] = {low, high, low - 1, high + 1, low + 1, high - 1, number(), number()};
        uint32_t v = kNear[below(8)];
        const uint32_t rn = anyRegister();
        if (size < 4 && below(2)) { // other upper bits in Dn, a sign-extended value in An
            const uint32_t upper = (uint32_t)random() & ~m;
            v = rn < 8 ? upper | (v & m) : size == 1 ? (uint32_t)(int32_t)(int8_t)v : (uint32_t)(int32_t)(int16_t)v;
        }
        const Ea e = pick(kControl, 2 * size);
        const uint64_t both = ((uint64_t)low << (8 * size) | high) << (64 - 16 * size);
        store(e.target, (uint32_t)(both >> 32));
        if (size == 4) store(e.target + 4, (uint32_t)both);
        set(rn, v);
        const uint16_t w = (uint16_t)(rn << 12 | (below(2) ? 0x800 : 0));
        finish(e, 0x00c0 | s << 9, &w, 1, 2 * size);
        clearFlags();
    }

    void cas() {
        const uint32_t s = below(8) ? 1 + below(2) : 0, size = 1u << s; // seldom CAS.B
        Ea e = pick(kAlterable, size);
        const uint32_t v = number(), dc = below(8), du = below(8);
        store(e.target, v);
        set(du, number());
        set(dc, below(2) ? (uint32_t)((uint64_t)v >> (32 - 8 * size)) | (size == 4 ? 0 : 0x5a5a0000) : number());
        const uint16_t w = (uint16_t)(du << 6 | dc);
        finish(e, 0x08c0 | (s + 1) << 9, &w, 1, size == 1 && e.reg == 7 ? 2 : size);
    }

    void cas2() {
        const uint32_t size = below(2) ? 4 : 2;
        const uint32_t r1 = anyRegister();
        uint32_t r2;
        do r2 = anyRegister(); while (r2 == r1);
        const uint32_t a1 = address(4);
        uint32_t a2;
        do a2 = address(4); while (a2 + 4 > a1 && a1 + 4 > a2); // overlapping operands: undefined
        const uint32_t v1 = number(), v2 = number();
        const uint32_t dc1 = below(8), dc2 = below(8), du1 = below(8), du2 = below(8);
        store(a1, v1), store(a2, v2);
        set(du1, number()), set(du2, number());
        set(dc2, below(4) ? v2 >> (32 - 8 * size) : number());
        set(dc1, below(4) ? v1 >> (32 - 8 * size) : number());
        set(r1, a1), set(r2, a2);
        begin(size == 4 ? 0x0efc : 0x0cfc);
        put(r1 << 12 | du1 << 6 | dc1);
        put(r2 << 12 | du2 << 6 | dc2);
    }

    void sourceIs(Ea& e, uint32_t v) {
        e.value = v;
        if (e.mode >= 2 && !(e.mode == 7 && e.reg == 4)) store(e.target, v);
    }

    void multiply() {
        Ea e = pick(kData4, 4);
        const uint32_t dl = below(8);
        uint32_t dh;
        do dh = below(8); while (dh == dl); // the same register: undefined
        sourceIs(e, number());
        set(dl, number());
        if (e.mode == 0 && e.reg != dl) set(e.reg, e.value);
        const uint16_t w = (uint16_t)(dl << 12 | (below(2) ? 0x800 : 0) | 0x400 | dh);
        finish(e, 0x4c00, &w, 1, 4);
    }

    void divide() {
        Ea e = pick(kData4, 4);
        const bool isSigned = below(2) != 0;
        const uint32_t s = below(12) ? number() : 0, q = number();
        // Mostly a dividend whose quotient fits: q * s + something below s
        uint64_t d = isSigned ? (uint64_t)((int64_t)(int32_t)q * (int32_t)s) : (uint64_t)q * s;
        const uint32_t size = isSigned && s >> 31 ? 0 - s : s, r = size ? number() % size : 0;
        d = isSigned && d >> 63 ? d - r : d + r;
        if (below(4) == 0) {
            d = (uint64_t)number() << 32;
            d |= number();
        }
        const uint32_t dq = below(8), dr = below(8);
        sourceIs(e, s);
        set(dr, (uint32_t)(d >> 32));
        set(dq, (uint32_t)d);
        if (e.mode == 0 && e.reg != dq && e.reg != dr) set(e.reg, s);
        const uint16_t w = (uint16_t)(dq << 12 | (isSigned ? 0x800 : 0) | 0x400 | dr);
        finish(e, 0x4c40, &w, 1, 4);
        clearFlags();
    }

    void other() {
        const uint32_t m = below(8), n = below(8);
        switch (below(6)) {
        case 0: begin(0xd180 | n << 9 | m); break; // ADDX.L Dm,Dn
        case 1: begin(0x4080 | n); break;          // NEGX.L Dn
        case 2: begin(0xe390 | n); break;          // ROXL.L #1,Dn
        case 3: begin(0x4c00 | m), put(n << 12); break; // MULU.L Dm,Dn, 32 bits
        case 4: {                                  // MOVEM.L D0-D7/A0-A6,a
            const uint32_t a = address(60);
            begin(0x48f9), put(0x7fff), put(a >> 16), put(a & 0xffff);
            break;
        }
        default: begin(0x42c0 | n); break; // MOVE CCR,Dn
        }
    }
};

// ---- The comparison ----

Machine m68060(Model::M68060), m68040(Model::M68040), m68020(Model::M68020);

struct Compared {
    unsigned long programs, records, bytes; // bytes of memory
};

bool same(const char* name, uint64_t seed, const Program& p, const Machine& other, const Machine& m, Compared& n) {
    if (failures > 20) return false;
    const char* what = nullptr;
    int i = 0;
    if (!other.finished || !m.finished) what = m.finished ? "the program does not end on the other model"
                                                          : "the program does not end on the 68060";
    for (; i < m.count && i < other.count; i++) {
        const Record &a = other.records[i], &b = m.records[i];
        const char* w = nullptr;
        if (a.vector != b.vector) w = "vector";
        else if (a.pc != b.pc) w = "PC";
        else if ((a.sr ^ b.sr) & kSrBits & ~b.unknown) w = "SR";
        else if (a.address != b.address) w = "address in the frame";
        else if (a.vector && ((a.r.sr ^ b.r.sr) & kSystemBits)) w = "SR in the handler";
        else if (memcmp(a.r.d, b.r.d, sizeof a.r.d) != 0) w = "D0 to D7";
        else if (memcmp(a.r.a, b.r.a, sizeof a.r.a) != 0) w = "A0 to A6";
        else if (a.r.usp != b.r.usp || a.r.ssp != b.r.ssp) w = "A7";
        if (w) {
            what = w;
            break;
        }
        n.records++;
    }
    if (!what && m.count != other.count) what = "number of exceptions";
    uint32_t where = 0;
    for (uint32_t a = kData; a < kEnd && !what && !where; a++, n.bytes++)
        if (other.ram.m[a] != m.ram.m[a]) where = a;
    if (where) what = "memory";
    // The MC68040 has only data references for operands
    if (!what && &other == &m68020 && other.programReads != m.programReads) what = "program references";
    n.programs++;
    if (!what) return true;
    failures++;
    printf("  %s, seed %llx: %s, record %d", name, (unsigned long long)seed, what, i);
    if (i < m.count && i < other.count && i) {
        const uint32_t at = m.records[i - 1].pc;
        const Record &a = other.records[i], &b = m.records[i];
        printf(": after %x: %04x %04x %04x %04x %04x; vectors %d %d, PC %x %x, SR %04x %04x", (unsigned)at,
               m.ram.get(at, 2), m.ram.get(at + 2, 2), m.ram.get(at + 4, 2), m.ram.get(at + 6, 2), m.ram.get(at + 8, 2),
               a.vector, b.vector, (unsigned)a.pc, (unsigned)b.pc, (unsigned)a.sr, (unsigned)b.sr);
        for (int k = 0; k < 8; k++)
            if (a.r.d[k] != b.r.d[k]) printf(", D%d %x %x", k, (unsigned)a.r.d[k], (unsigned)b.r.d[k]);
    }
    if (where) printf(" at %x: %02x %02x", (unsigned)where, other.ram.m[where], m.ram.m[where]);
    printf(" (the other model first); %d instructions\n", p.count);
    return false;
}

void check(const char* name, const char* what, bool ok) {
    if (ok) return;
    if (failures++ < 20) printf("  %s: %s\n", name, what);
}

void testPrograms() {
    static Ram ram;
    static Program p;
    unsigned long programs = 0, instructions[2] = {}, exceptions[256] = {};
    Compared compared[2] = {}; // with the 68040, with the 68020
    for (uint64_t i = 0; i < 2400; i++) {
        const uint64_t seed = 0x9e3779b97f4a7c15ULL * (i + 1);
        const bool supervisor = i & 1, traced = i % 3 == 0;
        memset(ram.m, 0, sizeof ram.m);
        const Generator generator(seed, ram, p, supervisor, traced);
        Machine* const kOthers[] = {&m68040, traced ? &m68040 : &m68020};
        m68060.ram = ram;
        m68060.run(p, seed);
        check("random programs", "a program does not end on the 68060", m68060.finished);
        check("random programs", "an instruction that the package does not know", !m68060.package.failed);
        check("random programs", "L or LE of BUSCR stays set (UM 7-5)", (m68060.buscr() & 0xa0000000) == 0);
        for (int k = 0; k < (traced ? 1 : 2); k++) {
            if (!kOthers[k]->ready()) continue; // not in this build
            kOthers[k]->ram = ram;
            kOthers[k]->run(p, 0);
            same(k ? "68020" : "68040", seed, p, *kOthers[k], m68060, compared[k]);
            instructions[k] += (unsigned long)p.count;
        }
        for (int k = 0; k < m68060.count; k++) exceptions[m68060.records[k].vector]++;
        programs++;
    }
    // At least a read and a write in each sequence, and one last write
    check("random programs", "BUSCR in the locked accesses (UM 7-5)",
          m68060.wrongLock == 0 && m68060.lastWrites == m68060.package.locked &&
              m68060.inLock >= 2 * m68060.package.locked);
    printf("  %lu programs: %lu instructions by software, %lu of them locked; %lu CHK2, %lu division by zero, "
           "%lu trace exceptions; %lu interrupts, %lu of them in a handler behind a locked sequence\n",
           programs, m68060.package.done, m68060.package.locked, exceptions[6], exceptions[5], exceptions[9],
           m68060.interrupts, m68060.inHandlers);
    check("random programs", "a kind of exception never came",
          m68060.interrupts > 1000 && exceptions[5] > 100 && exceptions[6] > 100 && exceptions[9] > 1000 &&
              m68060.package.locked > 1000);
    check("random programs", "no interrupts in the handlers behind a locked sequence", m68060.inHandlers > 100);
    check("random programs", "no program references", m68060.programBytes > 1000);
    // Everything has been compared, with each model of the build: the programs, a record for each instruction and one
    // for the end at least, all data
    for (int k = 0; k < 2; k++) {
        const char* const name = k ? "68020" : "68040";
        const bool ready = (k ? m68020 : m68040).ready();
        const Compared& n = compared[k];
        const unsigned long expected = !ready ? 0 : k ? programs - programs / 3 : programs;
        printf("  %s: %lu programs, %lu records%s\n", name, n.programs, n.records, ready ? "" : " (not in this build)");
        if (!failures)
            check(name, "not everything was compared",
                  n.programs == expected && n.records >= instructions[k] + expected &&
                      n.bytes == expected * (kEnd - kData) && (!ready || instructions[k] > 100000));
    }
}

// ---- Literal cases: the results are from the PRM ----

struct Case {
    const char* name;
    uint16_t words[4];
    int length;                     // of the instruction, in words
    uint32_t d0, d1, d2, a0, a1;    // before
    uint32_t m0, m1;                // the long words at $6000 and $6004
    int vector;                     // that a handler of the user gets, or 0
    uint32_t r0, r1, r2, n0, n1;    // D0 to D2 and the memory after
    uint32_t flags, unknown;        // X N Z V C after, and those that the PRM leaves undefined
};
const uint32_t A = 0x6000;
const Case kCases[] = {
    {"MOVEP.W D0,(0,A0)", {0x0188, 0},
     2, 0x11223344, 0, 0, A, 0, 0, 0, 0,
     0x11223344, 0, 0, 0x33004400, 0, 16, 0},
    {"MOVEP.L D0,(1,A0)", {0x01c8, 1},
     2, 0x11223344, 0, 0, A, 0, 0, 0, 0,
     0x11223344, 0, 0, 0x00110022, 0x00330044, 16, 0},
    {"MOVEP.W (0,A0),D0", {0x0108, 0},
     2, 0xaaaaaaaa, 0, 0, A, 0, 0x01020304, 0, 0,
     0xaaaa0103, 0, 0, 0x01020304, 0, 16, 0},
    {"MOVEP.L (1,A0),D0", {0x0148, 1},
     2, 0, 0, 0, A, 0, 0x01020304, 0x05060708, 0,
     0x02040608, 0, 0, 0x01020304, 0x05060708, 16, 0},
    {"MULU.L (A0),D1:D0", {0x4c10, 0x0401},
     2, 0xffffffff, 7, 0, A, 0, 0xffffffff, 0, 0,
     1, 0xfffffffe, 0, 0xffffffff, 0, 16 | 8, 0},
    {"MULS.L (A0),D1:D0", {0x4c10, 0x0c01},
     2, 0xffffffff, 7, 0, A, 0, 0xffffffff, 0, 0,
     1, 0, 0, 0xffffffff, 0, 16, 0},
    {"MULS.L (A0),D1:D0, negative", {0x4c10, 0x0c01},
     2, 3, 7, 0, A, 0, 0xfffffffe, 0, 0,
     0xfffffffa, 0xffffffff, 0, 0xfffffffe, 0, 16 | 8, 0},
    {"MULU.L #0,D1:D0", {0x4c3c, 0x0401, 0, 0},
     4, 5, 7, 0, 0, 0, 0, 0, 0,
     0, 0, 0, 0, 0, 16 | 4, 0},
    {"DIVU.L (A0),D1:D0", {0x4c50, 0x0401},
     2, 5, 1, 0, A, 0, 0x10, 0, 0,
     0x10000000, 5, 0, 0x10, 0, 16, 0},
    {"DIVU.L (A0),D1:D0, overflow", {0x4c50, 0x0401},
     2, 5, 0x10, 0, A, 0, 0x10, 0, 0,
     5, 0x10, 0, 0x10, 0, 16 | 2, 12},
    {"DIVS.L (A0),D1:D0", {0x4c50, 0x0c01},
     2, 0xfffffff9, 0xffffffff, 0, A, 0, 2, 0, 0,
     0xfffffffd, 0xffffffff, 0, 2, 0, 16 | 8, 0},
    {"DIVS.L (A0),D1:D0, the smallest quotient", {0x4c50, 0x0c01},
     2, 0x80000000, 0xffffffff, 0, A, 0, 1, 0, 0,
     0x80000000, 0, 0, 1, 0, 16 | 8, 0},
    {"DIVS.L (A0),D1:D0, one too large", {0x4c50, 0x0c01},
     2, 0x80000000, 0, 0, A, 0, 1, 0, 0,
     0x80000000, 0, 0, 1, 0, 16 | 2, 12},
    {"DIVU.L (A0),D1:D0, by zero", {0x4c50, 0x0401},
     2, 5, 1, 0, A, 0, 0, 0, 5,
     5, 1, 0, 0, 0, 16, 14},
    {"CMP2.B (A0),D0, inside, signed", {0x00d0, 0},
     2, 0x00000000, 0, 0, A, 0, 0xfb050000, 0, 0,
     0, 0, 0, 0xfb050000, 0, 16, 10},
    {"CMP2.B (A0),D0, the lower bound", {0x00d0, 0},
     2, 0x777777fb, 0, 0, A, 0, 0xfb050000, 0, 0,
     0x777777fb, 0, 0, 0xfb050000, 0, 16 | 4, 10},
    {"CMP2.W (A0),D0, below, unsigned", {0x02d0, 0},
     2, 0x000f, 0, 0, A, 0, 0x0010fff0, 0, 0,
     0x000f, 0, 0, 0x0010fff0, 0, 16 | 1, 10},
    {"CMP2.W (A0),A0, above", {0x02d0, 0x8000},
     2, 0, 0, 0, A, 0, 0xfff00010, 0, 0,
     0, 0, 0, 0xfff00010, 0, 16 | 1, 10},
    {"CHK2.L (A0),D0, the upper bound", {0x04d0, 0x0800},
     2, 9, 0, 0, A, 0, 1, 9, 0,
     9, 0, 0, 1, 9, 16 | 4, 10},
    {"CHK2.L (A0),D0, outside", {0x04d0, 0x0800},
     2, 10, 0, 0, A, 0, 1, 9, 6,
     10, 0, 0, 1, 9, 16 | 1, 10},
    {"CAS.L D0,D1,(1,A0), equal", {0x0ee8, 0x0040, 1},
     3, 0x22334455, 0xaabbccdd, 0, A, 0, 0x11223344, 0x55667788, 0,
     0x22334455, 0xaabbccdd, 0, 0x11aabbcc, 0xdd667788, 16 | 4, 0},
    {"CAS.L D0,D1,(2,A0), not equal", {0x0ee8, 0x0040, 2},
     3, 0x33445567, 0xaabbccdd, 0, A, 0, 0x11223344, 0x55667788, 0,
     0x33445566, 0xaabbccdd, 0, 0x11223344, 0x55667788, 16 | 8 | 1, 0},
    {"CAS.W D0,D1,(3,A0), equal", {0x0ce8, 0x0040, 3},
     3, 0x99994455, 0xaabbccdd, 0, A, 0, 0x11223344, 0x55667788, 0,
     0x99994455, 0xaabbccdd, 0, 0x112233cc, 0xdd667788, 16 | 4, 0},
    {"CAS2.L D0:D1,D2:D2,(A0):(A1), equal", {0x0efc, 0x8080, 0x9081},
     3, 0x11223344, 0x55667788, 0xaabbccdd, A, A + 4, 0x11223344, 0x55667788, 0,
     0x11223344, 0x55667788, 0xaabbccdd, 0xaabbccdd, 0xaabbccdd, 16 | 4, 0},
    {"CAS2.L D0:D1,D2:D2,(A0):(A1), the second differs", {0x0efc, 0x8080, 0x9081},
     3, 0x11223344, 0x55667787, 0xaabbccdd, A, A + 4, 0x11223344, 0x55667788, 0,
     0x11223344, 0x55667788, 0xaabbccdd, 0x11223344, 0x55667788, 16, 0},
    {"CAS2.W D0:D0,D2:D2,(A0):(A1), the first differs", {0x0cfc, 0x8080, 0x9080},
     3, 0x99991123, 0, 0xaabbccdd, A, A + 4, 0x11223344, 0x55667788, 0,
     0x99991122, 0, 0xaabbccdd, 0x11223344, 0x55667788, 16 | 8 | 1, 0},
};

void testLiteral() {
    static Program p;
    unsigned long compared = 0;
    for (const Case& c : kCases)
        for (int mode = 0; mode < 8; mode++) {
            const uint32_t t = mode & 1 ? 0x8000 : 0;
            const uint32_t before = mode & 4 ? 31 : 16; // the flags: all, or X
            const bool isMovep = (c.words[0] & 0xf138) == 0x0108; // changes no flags
            const uint32_t flags = isMovep ? before : c.flags | (before & c.unknown);
            char name[128];
            snprintf(name, sizeof name, "%s, %s%s%s", c.name, mode & 2 ? "supervisor" : "user", t ? ", traced" : "",
                     mode & 4 ? ", all flags set" : "");
            memset(m68060.ram.m, 0, sizeof m68060.ram.m);
            uint32_t at = kStart;
            p.count = 0;
            const auto load = [&](uint32_t op, uint32_t v) {
                p.starts[p.count++] = at;
                m68060.ram.put(at, 2, op), m68060.ram.put(at + 2, 4, v), at += 6;
            };
            load(0x203c, c.d0), load(0x223c, c.d1), load(0x243c, c.d2), load(0x207c, c.a0), load(0x227c, c.a1);
            m68060.ram.put(at, 4, 0x44fc0000 | before), p.starts[p.count++] = at, at += 4; // MOVE #before,CCR
            const uint32_t instruction = at;
            for (int i = 0; i < c.length; i++) m68060.ram.put(at, 2, c.words[i]), at += 2;
            p.starts[p.count++] = instruction;
            p.end = at;
            p.sr = (uint16_t)(t | (mode & 2 ? 0x2000 : 0) | (mode & 4 ? 0x300 : 0));
            m68060.ram.put(A, 4, c.m0), m68060.ram.put(A + 4, 4, c.m1);
            const unsigned long done = m68060.package.done;
            m68060.run(p, 0);
            check(name, "the program does not end", m68060.finished);
            check(name, "not by software", m68060.package.done == done + 1);
            if (!m68060.finished || m68060.count < 2) continue;
            const Record& e = m68060.records[m68060.count - 1];
            const uint32_t sr = p.sr | flags, known = kSrBits & ~c.unknown;
            check(name, "D0 to D2", e.r.d[0] == c.r0 && e.r.d[1] == c.r1 && e.r.d[2] == c.r2);
            check(name, "A0, A1", e.r.a[0] == c.a0 && e.r.a[1] == c.a1);
            check(name, "SR", ((e.sr ^ sr) & known) == 0);
            check(name, "undefined flags changed (UM C.2.1)", !((e.sr ^ before) & c.unknown));
            check(name, "memory", m68060.ram.get(A, 4) == c.n0 && m68060.ram.get(A + 4, 4) == c.n1);
            check(name, "stack pointers", e.r.usp == kUsp && e.r.ssp == kIsp);
            // The exception between the instruction and the end: a frame $2 (UM 8-20)
            const Record& x = m68060.records[m68060.count - 2];
            const int vector = c.vector ? c.vector : t ? 9 : 0;
            check(name, "vector", x.vector == vector);
            if (vector) {
                check(name, "frame", x.pc == p.end && x.address == instruction && ((x.sr ^ sr) & known) == 0);
                check(name, "SSP in the handler", x.r.ssp == kIsp - 12);
                check(name, "SR in the handler", (x.r.sr & kSystemBits) == (0x2000u | (p.sr & 0x700u)));
            }
            compared++;
        }
    printf("  %lu literal cases\n", compared);
    check("literal cases", "not all were compared", compared == 8 * (sizeof kCases / sizeof *kCases));
}

} // namespace

int main() {
    if (!m68060.ready()) {
        printf("FAILED: this build has no 68060\n");
        return 1;
    }
    for (Model model : {Model::M68020, Model::M68040})
        check("other models", "in the build, but not ready",
              (model == Model::M68020 ? m68020 : m68040).ready() == m68k::Cpu::modelAvailable(model));
    testLiteral();
    testPrograms();
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
