// The 68020 with the library's own MC68881 / MC68882 in its CPU space: whole FPU instructions as a program executes
// them, from the operation word to the result in memory or a register.
//
// The CPU and the chip have tests of their own, the CPU with a scripted coprocessor (coprocessor_test,
// coprocessor_dialog_test), the chip with a driver (mc68881_test). Here both do the dialog with each other. What has to
// come out is computed without it: the arithmetic by an Fpu object that is called directly; operand sizes, effective
// addresses, address registers, register lists, branch targets and stack frames by this file, from the
// MC68881/MC68882 User's Manual (UM), the MC68020 User's Manual (UM20) and the Programmer's Reference Manual (PRM).
// After each instruction all registers of both chips and the memory are compared, without the 512 bytes below the
// stack, where the frames of exceptions are left.
//
// With setTiming(true) the chip is busy and makes the CPU wait: the results have to be the same.
//
// Not tested: exceptions of the MC68882 with timing, where it depends on the time which instruction reports them
// (UM 6.1), frames in the middle of an instruction (BUSY), and the full extension words of the 68020, which ea_test
// has. The take post-instruction exception primitive and the transfer single main processor register primitive with
// An do not occur with the library's MC68881; coprocessor_dialog_test has them (testExceptions(),
// testSingleRegister()).
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

using m68k::FpuModel;
using m68k::FpuState;
using m68k::Mc68881;
using m68k::Registers;
using m68k::fpu::Command;
using m68k::fpu::Fpu;

namespace {

int failures = 0, runs = 0;
int preExceptions = 0, midExceptions = 0, traps = 0, waits = 0; // what the runs had
char title[160];

bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 40) printf("  %s: %s: got %llx, want %llx\n", title, what, got, want);
    return false;
}

uint32_t seed = 0x2468ace1;
uint32_t rnd() { // xorshift
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}
uint32_t rnd(uint32_t n) { return (rnd() >> 8) % n; }

// ---- The machine ----

const uint32_t SIZE = 0x8000, CODE = 0x1000, HANDLERS = 0x2000, SLOT = 0x20, STACK = 0x3000, DATA = 0x4000;
const uint32_t NULLS = 0x7f00; // null frames
const uint16_t NOP = 0x4e71, RTE = 0x4e73;

class Board : public m68k::Bus {
public:
    uint8_t ram[SIZE];
    Mc68881* chip = nullptr;
    m68k::Cpu* cpu = nullptr;
    uint64_t last = 0; // the time of the chip

    uint8_t read8(uint32_t a, int) override { return ram[a % SIZE]; }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)(read8(a, fc) << 8 | read8(a + 1, fc)); }
    void write8(uint32_t a, uint8_t v, int) override { ram[a % SIZE] = v; }
    void write16(uint32_t a, uint16_t v, int fc) override {
        write8(a, (uint8_t)(v >> 8), fc);
        write8(a + 1, (uint8_t)v, fc);
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        pass();
        return chip->cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        pass();
        return chip->cpuSpaceWrite(a, size, v);
    }
    void pass() {
        chip->addCycles((uint32_t)(cpu->cycles() - last));
        last = cpu->cycles();
    }
};

Board board;
m68k::Cpu cpu(&board);
Mc68881* chip; // the one of the present run
FpuModel model;
bool timed;
Fpu ref; // what the chip's FPU has to be

// What the CPU and the memory have to be. The memory is changed in both by put()
Registers want;
uint8_t image[SIZE];

void put(uint32_t a, int size, uint32_t v) {
    for (int i = 0; i < size; i++) {
        board.ram[a + (uint32_t)i] = image[a + (uint32_t)i] = (uint8_t)(v >> 8 * (size - 1 - i));
    }
}
void store(uint32_t a, int size, uint32_t v) { // only the expected memory
    for (int i = 0; i < size; i++) image[a + (uint32_t)i] = (uint8_t)(v >> 8 * (size - 1 - i));
}
uint32_t get(uint32_t a, int size) { // of the machine
    uint32_t v = 0;
    for (int i = 0; i < size; i++) v = v << 8 | board.ram[a + (uint32_t)i];
    return v;
}

uint32_t handler(int vector) { return HANDLERS + SLOT * (uint32_t)vector; }

// The handlers. The MC68881 forgets an exception when it is acknowledged, so a handler can be a single RTE (UM 6.1.13).
// The one of the MC68882 has to set bit 27 of the BIU flags, the last long word of the idle frame (UM 5.2.2, 6-32).
// `full`: that one, also for the MC68881. BSUN comes again unless the handler does something: here it turns the traps
// off (UM 6-6, the third way)
void setHandlers(bool full) {
    for (int v = 0; v < 64; v++) {
        put(4 * (uint32_t)v, 4, handler(v));
        uint32_t a = handler(v);
        const bool frame = v >= 48 && v <= 54 && full;
        if (frame) {
            put(a, 2, 0xf327); // FSAVE -(A7)
            put(a + 2, 4, 0x08ef0003); // BSET #3,(d16,A7)
            put(a + 6, 2, model == FpuModel::MC68881 ? 0x18 : 0x38);
            a += 8;
        }
        if (v == 48) {
            put(a, 4, 0xf23c9000); // FMOVE.L #0,FPCR
            put(a + 4, 4, 0);
            a += 8;
        }
        if (frame) { // the last FPU instruction, right before the RTE (UM 5.2.2, 6-22)
            put(a, 2, 0xf35f); // FRESTORE (A7)+
            a += 2;
        }
        put(a, 2, RTE);
        put(a + 2, 2, NOP);
    }
}

// Runs the instruction at CODE until it is complete or an exception starts a handler, or a handler until its RTE is
// complete, and the instruction again if the RTE returns to it. While the CPU waits for the chip, the PC is that of the
// instruction. compare() checks where it has gone: one step more would let a branch that is not taken pass
void go() {
    Registers r;
    cpu.getRegisters(r);
    int n = 0;
    bool again;
    do {
        const uint32_t before = r.pc;
        cpu.step();
        cpu.getRegisters(r);
        if (before == CODE && r.pc == CODE) waits++; // not the RTE of a handler that returns to the instruction
        again = r.pc == CODE || (r.pc >= HANDLERS && r.pc < HANDLERS + 64 * SLOT && r.pc % SLOT != 0);
    } while (again && ++n < 200000);
    if (again) check("the instruction does not end", 1, 0);
}

bool sameFpu(const FpuState& a, const FpuState& b) {
    bool ok = true;
    for (int i = 0; i < 8; i++) {
        ok &= check("FP register, sign and exponent", a.fp[i].signExp, b.fp[i].signExp);
        ok &= check("FP register, mantissa", a.fp[i].mant, b.fp[i].mant);
    }
    ok &= check("FPCR", a.fpcr, b.fpcr);
    ok &= check("FPSR", a.fpsr, b.fpsr);
    ok &= check("FPIAR", a.fpiar, b.fpiar);
    ok &= check("exceptional operand", a.exceptional.signExp, b.exceptional.signExp);
    ok &= check("exceptional operand, mantissa", a.exceptional.mant, b.exceptional.mant);
    ok &= check("pending exception", a.pending, b.pending);
    return ok & check("used", a.used, b.used);
}

void compareCpu() {
    Registers r;
    cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) check("Dn", r.d[i], want.d[i]);
    for (int i = 0; i < 7; i++) check("An", r.a[i], want.a[i]);
    check("A7", r.ssp, want.ssp);
    check("USP", r.usp, want.usp);
    check("SR", r.sr, want.sr);
    check("PC", r.pc, want.pc);
}

void compareFpu() {
    runs++;
    static m68k::Mc68881State s;
    chip->saveState(s);
    FpuState f;
    ref.saveState(f);
    sameFpu(s.fpu, f);
}

void compare() {
    compareCpu();
    // Below the stack pointer the frames of exceptions are left
    if (memcmp(board.ram, image, STACK - 0x200) || memcmp(board.ram + STACK, image + STACK, SIZE - STACK)) {
        for (uint32_t a = 0; a < SIZE; a++) {
            if (a >= STACK - 0x200 && a < STACK) continue;
            if (board.ram[a] == image[a]) continue;
            char where[40];
            snprintf(where, sizeof where, "memory at %x", (unsigned)a);
            check(where, board.ram[a], image[a]);
            break;
        }
        memcpy(board.ram, image, SIZE);
    }
    compareFpu();
}

// ---- Values ----

// A number that is not too special most of the time. packed: decimal digits
void randomOperand(int format, uint32_t data[3]) {
    for (int i = 0; i < 3; i++) data[i] = rnd();
    const uint32_t kind = rnd(8);
    const uint32_t sign = rnd() & 0x80000000u;
    switch (format) {
    case 1: // S
        if (kind < 5) data[0] = sign | (0x3f800000 - 0x03000000 + rnd(0x06000000));
        if (kind == 5) data[0] = sign | (rnd(2) ? 0x7f800000 : 0);
        break;
    case 5: // D
        if (kind < 5) data[0] = sign | (0x3ff00000 - 0x00600000 + rnd(0x00c00000));
        if (kind == 5) {
            data[0] = sign | (rnd(2) ? 0x7ff00000 : 0);
            data[1] = 0;
        }
        break;
    case 2: // X
        if (kind < 5) {
            data[0] = sign | (0x3fff - 8 + rnd(16)) << 16 | (rnd() & 0xffff); // bits 15 to 0 have no meaning
            data[1] |= 0x80000000;
        }
        if (kind == 5) {
            data[0] = sign | (rnd(2) ? 0x7fff0000 : 0);
            data[1] = data[2] = 0;
        }
        break;
    case 3: // P
        if (kind == 5) break;
        for (int i = 0; i < 3; i++) {
            uint32_t digits = 0;
            for (int k = 0; k < 8; k++) digits = digits << 4 | rnd(10);
            data[i] = digits;
        }
        data[0] = sign | (rnd() & 0x40000000) | (rnd(0x20) % 10) << 16 | rnd(10); // the exponent has one digit
        break;
    default: break; // integers
    }
}

const uint32_t kRounding = 0xf0, kTraps = 0xff00;

// New registers of the CPU and the chip. fpcr: the rounding, or also the enabled exceptions
void fresh(uint32_t fpcr) {
    FpuState s;
    ref.reset();
    ref.saveState(s);
    for (int i = 0; i < 8; i++) {
        uint32_t x[3];
        randomOperand(2, x);
        s.fp[i].signExp = (uint16_t)(x[0] >> 16);
        s.fp[i].mant = (uint64_t)x[1] << 32 | x[2];
    }
    s.fpcr = fpcr;
    s.fpsr = rnd() & 0x0ffffff8; // any condition codes, quotient, EXC and AEXC
    s.fpiar = rnd();
    s.used = 1;
    if (!ref.loadState(s)) check("loadState() of the reference", 0, 1);
    static m68k::Mc68881State c;
    Mc68881(model).saveState(c); // no dialog, nothing to wait for
    c.fpu = s;
    if (!chip->loadState(c)) check("loadState() of the chip", 0, 1);
    for (int i = 0; i < 8; i++) want.d[i] = rnd();
    for (int i = 0; i < 7; i++) want.a[i] = DATA + 0x800 + rnd(0x1000);
    want.ssp = STACK;
    want.usp = DATA + 0x2000;
    want.sr = (uint16_t)(0x2700 | rnd(32));
}

// ---- One instruction ----

struct Code {
    uint16_t w[16];
    int n = 0;
    Code& add(uint32_t v) {
        w[n++] = (uint16_t)v;
        return *this;
    }
};

enum Ea { DN, AN, IND, POST, PRE, D16, D8, ABSW, ABSL, PC16, PC8, IMM, EAS };
const char* const kEa[] = {"Dn",     "An",     "(An)",    "(An)+",    "-(An)",      "(d16,An)",
                           "(d8,An,Xn)", "(xxx).W", "(xxx).L", "(d16,PC)", "(d8,PC,Xn)", "#", ""};

uint32_t& an(int reg) { return reg == 7 ? want.ssp : want.a[reg]; }

// Bits 5-0 of the operation word. Adds the extension words (code has the words before them), and changes An in `want`.
// addr: the effective address. A7 stays even: a byte there takes two (PRM 2.2.4, 2.2.5)
int makeEa(Code& code, Ea ea, int reg, int length, uint32_t& addr) {
    const uint32_t pc = CODE + 2 * (uint32_t)code.n; // of the extension word
    addr = 0;
    const uint32_t step = (uint32_t)(reg == 7 && length == 1 ? 2 : length);
    switch (ea) {
    case DN: return reg;
    case AN: return 010 | reg;
    case IND: addr = an(reg); return 020 | reg;
    case POST:
        addr = an(reg);
        an(reg) += step;
        return 030 | reg;
    case PRE: addr = an(reg) -= step; return 040 | reg;
    case D16: {
        const uint32_t d = rnd(0x400) - 0x200;
        code.add(d);
        addr = an(reg) + d;
        return 050 | reg;
    }
    case ABSW:
    case ABSL:
        addr = DATA + 0x800 + rnd(0x1000);
        if (ea == ABSL) code.add(addr >> 16);
        code.add(addr);
        return ea == ABSW ? 070 : 071;
    case PC16:
        addr = DATA + 0x800 + rnd(0x1000);
        code.add(addr - pc);
        return 072;
    case D8:
    case PC8: {
        const int x = (int)rnd(8), scale = (int)rnd(4);
        const uint32_t d = rnd(256) - 128, base = ea == D8 ? an(reg) : pc;
        addr = (ea == D8 ? base : DATA + 0x800 + rnd(0x1000)) + rnd(0x400);
        want.d[x] = (addr - base - d) >> scale; // rounded down: the address follows
        addr = base + d + (want.d[x] << scale);
        code.add((uint32_t)x << 12 | 0x0800 | (uint32_t)scale << 9 | (d & 0xff)); // Dx.L
        return ea == D8 ? 060 | reg : 073;
    }
    default: return 074; // IMM: the caller adds the operand
    }
}

// The instruction at CODE, up to its end or to a handler
void start(const Code& code) {
    for (int i = 0; i < 0x80; i++) put(CODE + 2 * (uint32_t)i, 2, i < code.n ? code.w[i] : NOP);
    want.pc = CODE;
    want.prefetch[0] = code.w[0];
    want.prefetch[1] = code.n > 1 ? code.w[1] : NOP;
}

// The CPU gets the registers of before the instruction: `want` has changed since
Registers before;

// In the handler of `vector`, with a frame of this format, whose PC is `pc`. The frame's other words: the caller
bool inHandler(int vector, int format, uint32_t pc) {
    Registers r;
    cpu.getRegisters(r);
    const uint32_t size = format == 0 ? 8 : format == 2 ? 12 : 20;
    if (!check("the handler", r.pc, handler(vector))) return false;
    check("SSP in the handler", r.ssp, STACK - size);
    check("SR in the handler", r.sr, before.sr);
    check("stacked SR", get(r.ssp, 2), before.sr);
    check("stacked PC", get(r.ssp + 2, 4), pc);
    return check("format and vector offset", get(r.ssp + 6, 2), (uint32_t)(format << 12 | vector * 4));
}

// Executes `code`; `end` is the PC after it. If the chip has an exception from an instruction before, it comes first:
// frame $0 with the address of this instruction, which starts again after the RTE (UM20 7.4.18, UM 6.1.13)
void run(const Code& code, uint32_t end, bool reports) {
    before.pc = CODE;
    start(code);
    before.prefetch[0] = want.prefetch[0];
    before.prefetch[1] = want.prefetch[1];
    cpu.setRegisters(before);
    want.pc = end;
    const int vector = reports ? ref.pendingException() : 0;
    go();
    if (vector) {
        inHandler(vector, 0, CODE);
        preExceptions++;
        ref.acknowledgeException();
        go();
    }
}

void name(const char* what, uint32_t op, uint32_t word, Ea ea) {
    snprintf(title, sizeof title, "%s%s, %s, %04x %04x %s", model == FpuModel::MC68881 ? "MC68881" : "MC68882",
             timed ? " with timing" : "", what, (unsigned)op, (unsigned)word, kEa[ea]);
}

// ---- cpGEN ----

const int kLength[8] = {4, 4, 12, 12, 2, 8, 1, 12}; // L, S, X, P, W, D, B, P with a dynamic k-factor

// The operand of `length` bytes, left-aligned in data, and the bytes in memory
void putOperand(uint32_t addr, int length, const uint32_t data[3]) {
    for (int i = 0; i < length; i++) put(addr + (uint32_t)i, 1, data[i / 4] >> (24 - 8 * (i % 4)) & 0xff);
}
void storeOperand(uint32_t addr, int length, const uint32_t data[3]) {
    for (int i = 0; i < length; i++) store(addr + (uint32_t)i, 1, data[i / 4] >> (24 - 8 * (i % 4)) & 0xff);
}
uint32_t lowBits(int length) { return 0xffffffffu >> (32 - 8 * length); }

bool eaExists(Ea ea, int length, bool alterable) {
    if (ea == AN) return false;
    if (ea == DN) return length <= 4;
    return !alterable || ea < PC16;
}

// A7 only where no exception can come: the stack is somewhere else then
int anyRegister() { return ref.control() & kTraps ? (int)rnd(7) : (int)rnd(8); }
void moveStack(int reg, Ea ea) {
    if (reg == 7 && ea >= IND && ea <= D8) want.ssp = DATA + 0x800 + 2 * rnd(0x800);
}

// <ea> or FPm to FPn, with any operation
void arithmetic(int operation, int format, Ea ea) { // format -1: from FPm
    Code code;
    const bool memory = format >= 0;
    const int source = memory ? 0x4000 | format << 10 : (int)rnd(8) << 10;
    const uint16_t word = (uint16_t)(source | (int)rnd(8) << 7 | operation);
    const int length = memory ? kLength[format] : 0;
    code.add(0).add(word);
    uint32_t data[3] = {0, 0, 0}, addr = 0;
    int bits = 0;
    if (memory) {
        const int reg = anyRegister();
        moveStack(reg, ea);
        before = want;
        randomOperand(format, data);
        bits = makeEa(code, ea, reg, length, addr);
        for (int i = 0; i < 8; i++) before.d[i] = want.d[i]; // an index
        if (ea == DN) {
            want.d[reg] = before.d[reg] = (want.d[reg] & ~lowBits(length)) | data[0] >> (32 - 8 * length);
        } else if (ea == IMM) {
            if (length == 1) code.add(0x5a00 | data[0] >> 24); // the upper byte does not matter
            for (int i = 0; i < length / 2; i++) code.add(data[i / 2] >> (i % 2 ? 0 : 16));
        } else {
            putOperand(addr, length, data);
        }
        if (length < 4) data[0] &= ~(0xffffffffu >> 8 * length);
    } else {
        before = want;
    }
    code.w[0] = (uint16_t)(0xf200 | bits);
    name("arithmetic", code.w[0], word, memory ? ea : EAS);
    const Command c = ref.decode(word);
    check("length of the operand", c.length, (unsigned)length);
    run(code, CODE + 2 * (uint32_t)code.n, true);
    ref.execute(c, CODE, 0, data);
    compare();
}

// FMOVE FPm,<ea>
void moveOut(int format, Ea ea) {
    Code code;
    const int reg = anyRegister(), length = kLength[format];
    // The k-factor, or the data register that has it (UM 4-67). Others: 0
    const uint32_t k = format == 3 ? rnd(128) : format == 7 ? rnd(8) << 4 : 0;
    const uint16_t word = (uint16_t)(0x6000 | (uint32_t)format << 10 | rnd(8) << 7 | k);
    code.add(0).add(word);
    moveStack(reg, ea);
    before = want;
    uint32_t addr = 0, data[3] = {0, 0, 0};
    const int bits = makeEa(code, ea, reg, length, addr);
    for (int i = 0; i < 8; i++) before.d[i] = want.d[i];
    code.w[0] = (uint16_t)(0xf200 | bits);
    name("FMOVE to <ea>", code.w[0], word, ea);
    const uint32_t end = CODE + 2 * (uint32_t)code.n;
    const Command c = ref.decode(word);
    check("length of the operand", c.length, (unsigned)length);
    run(code, end, true);
    const int vector = ref.execute(c, CODE, format == 7 ? want.d[k >> 4] : 0, data);
    if (ea == DN)
        want.d[reg] = (want.d[reg] & ~lowBits(length)) | data[0] >> (32 - 8 * length);
    else
        storeOperand(addr, length, data);
    if (vector) {
        // The operand is stored, then the exception, in the middle of the instruction (UM 6-2, 7.5.4.2): the frame $9
        // has the next instruction, this one, its operation word and the effective address (UM20 Figure 7-43)
        midExceptions++;
        if (inHandler(vector, 9, end)) {
            const uint32_t frame = STACK - 20;
            check("frame $9: address of the instruction", get(frame + 8, 4), CODE);
            check("frame $9: operation word", get(frame + 14, 2), code.w[0]);
            if (ea != DN) check("frame $9: effective address", get(frame + 16, 4), addr);
            if (ea != DN) check("the first byte, in the handler", get(addr, 1), data[0] >> 24);
        }
        ref.acknowledgeException();
        go(); // the RTE does not store it again (UM 6-22)
    }
    compare();
}

// FMOVEM of FP registers. dynamic: the list is in a data register
void moveRegisters(bool out, bool dynamic, Ea ea) {
    Code code;
    const int reg = (int)rnd(7), dn = (int)rnd(8);
    const uint32_t list = 1 + rnd(255);
    int count = 0;
    for (int i = 0; i < 8; i++) count += list >> i & 1;
    code.add(0).add(0);
    if (dynamic) want.d[dn] = (rnd() & ~0xffu) | list;
    before = want;
    uint32_t addr = 0;
    // The index must not change the list
    const uint32_t kept = want.d[dn];
    const int bits = makeEa(code, ea, reg, 12 * count, addr);
    if (dynamic && want.d[dn] != kept) { // the index is this register: the list is what it has now
        want = before;
        return;
    }
    for (int i = 0; i < 8; i++) before.d[i] = want.d[i];
    // UM 4-73, 4-74: bit 7 is FP0, but FP7 for -(An)
    const uint16_t word = (uint16_t)(0xc000 | (out ? 0x2000 : 0) | (ea == PRE ? 0 : 0x1000) | (dynamic ? 0x0800 : 0) |
                                     (dynamic ? (uint32_t)dn << 4 : list));
    code.w[0] = (uint16_t)(0xf200 | bits);
    code.w[1] = word;
    name(out ? "FMOVEM to memory" : "FMOVEM from memory", code.w[0], word, ea);
    uint32_t at = addr; // FP0 is always at the lowest address
    for (int i = 0; i < 8; i++) {
        if (!(list >> (ea == PRE ? i : 7 - i) & 1)) continue;
        uint32_t data[3];
        if (out) {
            ref.readRegister(i, data);
            storeOperand(at, 12, data);
        } else {
            randomOperand(2, data);
            putOperand(at, 12, data);
            ref.writeRegister(i, data);
        }
        at += 12;
    }
    run(code, CODE + 2 * (uint32_t)code.n, false); // reports nothing (UM 4-72)
    compare();
}

// FMOVE and FMOVEM of the control registers. list: bit 2 FPCR, 1 FPSR, 0 FPIAR
void moveControl(bool out, int list, Ea ea) {
    const int count = (list >> 2) + (list >> 1 & 1) + (list & 1);
    if ((ea == DN && count > 1) || (ea == AN && list != 1)) return;
    if (out && ea >= PC16) return;
    Code code;
    const int reg = (int)rnd(7);
    const uint16_t word = (uint16_t)(0x8000 | (out ? 0x2000 : 0) | list << 10);
    code.add(0).add(word);
    before = want;
    uint32_t addr = 0, data[3] = {0, 0, 0};
    const int bits = makeEa(code, ea, reg, 4 * count, addr);
    for (int i = 0; i < 8; i++) before.d[i] = want.d[i];
    code.w[0] = (uint16_t)(0xf200 | bits);
    name(out ? "FMOVEM from control registers" : "FMOVEM to control registers", code.w[0], word, ea);
    const Command c = ref.decode(word);
    check("length of the operand", c.length, (unsigned)(4 * count));
    if (out) {
        // FPCR, FPSR, FPIAR at ascending addresses, also for -(An) (UM 4-76)
        const uint32_t values[3] = {ref.control(), ref.status(), ref.instructionAddress()};
        int n = 0;
        for (int i = 0; i < 3; i++)
            if (list >> (2 - i) & 1) data[n++] = values[i];
        if (ea == DN)
            want.d[reg] = data[0];
        else if (ea == AN)
            want.a[reg] = data[0];
        else
            storeOperand(addr, 4 * count, data);
    } else {
        for (int i = 0; i < count; i++) data[i] = rnd();
        if (ea == DN)
            before.d[reg] = want.d[reg] = data[0];
        else if (ea == AN)
            before.a[reg] = want.a[reg] = data[0];
        else if (ea == IMM)
            for (int i = 0; i < 2 * count; i++) code.add(data[i / 2] >> (i % 2 ? 0 : 16));
        else
            putOperand(addr, 4 * count, data);
        ref.execute(c, CODE, 0, data);
    }
    run(code, CODE + 2 * (uint32_t)code.n, false);
    if (out) {
        uint32_t ignored[3];
        ref.execute(c, CODE, 0, ignored); // the FPU counts it as an instruction
    }
    compare();
}

// ---- The conditional instructions ----

enum Conditional { FBCC_W, FBCC_L, FDBCC, FSCC, FTRAPCC, FTRAPCC_W, FTRAPCC_L, CONDITIONALS };
const char* const kConditional[] = {"FBcc.W", "FBcc.L", "FDBcc", "FScc", "FTRAPcc", "FTRAPcc.W", "FTRAPcc.L"};

void conditional(Conditional kind, int predicate, Ea ea = DN) {
    Code code;
    const int reg = kind == FSCC ? anyRegister() : (int)rnd(8);
    uint32_t addr = 0, target = 0;
    const uint32_t distance = 0x20 + 2 * rnd(0x40);
    want.ssp = STACK;
    if (kind == FSCC) moveStack(reg, ea);
    if (kind == FDBCC && rnd(2)) want.d[reg] &= 0xffff0000; // the count ends
    before = want;
    Registers index = want; // FScc takes its address after the condition, once
    switch (kind) {
    case FBCC_W:
        code.add(0xf280 | predicate).add(distance);
        target = CODE + 2 + distance; // from the first word of the displacement (UM20 7.2.2.1)
        break;
    case FBCC_L:
        code.add(0xf2c0 | predicate).add(0).add(distance);
        target = CODE + 2 + distance;
        break;
    case FDBCC:
        code.add(0xf248 | reg).add(predicate).add(distance);
        target = CODE + 4 + distance; // UM 4-36
        break;
    case FSCC:
        code.add(0).add(predicate);
        code.w[0] = (uint16_t)(0xf240 | makeEa(code, ea, reg, 1, addr));
        for (int i = 0; i < 8; i++) before.d[i] = index.d[i] = want.d[i];
        break;
    case FTRAPCC: code.add(0xf27c).add(predicate); break;
    case FTRAPCC_W: code.add(0xf27a).add(predicate).add(rnd()); break;
    default: code.add(0xf27b).add(predicate).add(rnd()).add(rnd()); break;
    }
    name(kConditional[kind], code.w[0], kind < FDBCC ? 0 : code.w[1], kind == FSCC ? ea : EAS);
    const uint32_t next = CODE + 2 * (uint32_t)code.n;

    // Where it goes: the condition is evaluated here first, on a copy. BSUN takes its handler, which turns the traps
    // off
    Fpu copy = ref;
    copy.acknowledgeException();
    bool result = false;
    const int bsun = copy.condition((uint16_t)predicate, CODE, result);
    Fpu again = copy;
    if (bsun) {
        uint32_t zero[3] = {0, 0, 0};
        again.acknowledgeException();
        again.execute(again.decode(0x9000), handler(48), 0, zero);
        check("BSUN without its trap", (unsigned)again.condition((uint16_t)predicate, CODE, result), 0);
    }
    uint32_t end = next;
    if (kind <= FBCC_L && result) end = target;
    if (kind == FDBCC && !result) {
        const uint16_t count = (uint16_t)(want.d[reg] - 1);
        want.d[reg] = (want.d[reg] & 0xffff0000) | count;
        if (count != 0xffff) end = target;
    }
    if (kind == FSCC) {
        if (ea == DN)
            want.d[reg] = (want.d[reg] & ~0xffu) | (result ? 0xff : 0);
        else
            store(addr, 1, result ? 0xff : 0);
    }
    run(code, end, true);
    if (bsun) {
        check("vector of BSUN", (unsigned)bsun, 48);
        preExceptions++;
        inHandler(48, 0, CODE); // a pre-instruction exception (UM 6-6)
        go();
    }
    ref = again;
    if (kind >= FTRAPCC && result) {
        traps++;
        // A post-instruction exception: the next instruction and this one (UM 6.2.1, UM20 7.5.2.4)
        if (inHandler(7, 2, next)) check("frame $2: address of the instruction", get(STACK - 12 + 8, 4), CODE);
        go();
    }
    compare();
}

// ---- The groups ----

const uint8_t kOperations[] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x06, 0x08, 0x09, 0x0a, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11,
    0x12, 0x14, 0x15, 0x16, 0x18, 0x19, 0x1a, 0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23,
    0x24, 0x25, 0x26, 0x27, 0x28, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x3a,
};

// New registers every few instructions: with timing, the next one then finds the chip busy with the last one
void maybeFresh(uint32_t fpcr) {
    static int n = 0;
    if (n++ % 4 == 0 || (ref.control() & kTraps) || an(7) != STACK) fresh(fpcr);
}

void testArithmetic() {
    for (int operation : kOperations) {
        for (int format = -1; format < 7; format++) {
            for (int e = 0; e < EAS; e++) {
                if (format < 0 ? e > 0 : !eaExists((Ea)e, kLength[format], false)) continue;
                maybeFresh(rnd() & kRounding);
                arithmetic(operation, format, (Ea)e);
            }
        }
    }
    for (int i = 0; i < 64; i++) { // FMOVECR: every offset, also those that the manual does not list
        maybeFresh(rnd() & kRounding);
        Code code;
        const uint16_t word = (uint16_t)(0x5c00 | rnd(8) << 7 | (uint32_t)i);
        code.add(0xf200).add(word);
        before = want;
        name("FMOVECR", 0xf200, word, EAS);
        run(code, CODE + 4, true);
        ref.execute(ref.decode(word), CODE, 0, nullptr);
        compare();
    }
}

void testMoves() {
    for (int round = 0; round < 8; round++) {
        for (int format = 0; format < 8; format++) {
            for (int e = 0; e < EAS; e++) {
                if (!eaExists((Ea)e, kLength[format], true)) continue;
                maybeFresh(rnd() & kRounding);
                moveOut(format, (Ea)e);
            }
        }
        for (int e = IND; e < IMM; e++) {
            for (int dynamic = 0; dynamic < 2; dynamic++) {
                for (int k = 0; k < 4; k++) {
                    maybeFresh(rnd() & kRounding);
                    if (e != PRE) moveRegisters(false, dynamic, (Ea)e);
                    if (e != POST && e < PC16) moveRegisters(true, dynamic, (Ea)e);
                }
            }
        }
        for (int e = 0; e < EAS; e++) {
            for (int list = 1; list < 8; list++) {
                fresh(rnd() & (kRounding | kTraps));
                moveControl(true, list, (Ea)e);
                moveControl(false, list, (Ea)e);
            }
        }
    }
}

void testConditionals() {
    for (int predicate = 0; predicate < 32; predicate++) {
        for (int codes = 0; codes < 16; codes++) {
            for (int kind = 0; kind < CONDITIONALS; kind++) {
                for (int bsun = 0; bsun < 2; bsun++) {
                    if (bsun && timed && model == FpuModel::MC68882) continue;
                    fresh(bsun ? 0x8000 : 0);
                    ref.setStatus((ref.status() & 0x00ffffff) | (uint32_t)codes << 24);
                    static m68k::Mc68881State s;
                    chip->saveState(s);
                    ref.saveState(s.fpu);
                    if (!chip->loadState(s)) check("loadState()", 0, 1);
                    const Ea ea = kind == FSCC && codes % 8 != AN ? (Ea)(codes % 8) : DN; // up to (xxx).W
                    conditional((Conditional)kind, predicate, ea);
                }
            }
        }
    }
}

// Every kind of exception that an operation or a store can have, enabled at random. The instruction after it reports
// the exception of an FP register; FMOVEM does not
void testExceptions() {
    for (int i = 0; i < 6000; i++) {
        fresh(rnd() & (kRounding | 0x7f00));
        const int n = 1 + (int)rnd(3);
        for (int k = 0; k < n; k++) {
            const int format = (int)rnd(8);
            Ea ea;
            switch (rnd(4)) {
            case 0:
                do ea = (Ea)rnd(EAS);
                while (!eaExists(ea, kLength[format], true));
                moveOut(format, ea);
                break;
            case 1: arithmetic(kOperations[rnd(sizeof kOperations)], -1, DN); break;
            case 2: arithmetic(0x20, -1, DN); break; // FDIV
            default:
                do ea = (Ea)rnd(EAS);
                while (!eaExists(ea, kLength[format % 7], false));
                arithmetic(kOperations[rnd(sizeof kOperations)], format % 7, ea);
            }
        }
        if (rnd(3) == 0) moveRegisters(true, false, IND);
        if (rnd(3) == 0) moveControl(true, 7, PRE);
        conditional((Conditional)rnd(CONDITIONALS), (int)rnd(32));
    }
}

// An instruction whose addressing mode the chip does not allow: line F (UM20 7.4.9), and nothing is changed
void testWrongModes() {
    static const uint16_t words[][2] = {{0x4800, DN}, {0x4c00, DN}, {0x5400, DN}, {0x4400, AN}, {0x4000, AN},
                                        {0x6800, DN}, {0x7400, DN}, {0x6400, AN}, {0x6400, PC16}, {0x9c00, DN},
                                        {0x8800, AN}, {0xd0ff, DN}, {0xf0ff, IMM}};
    for (const auto& w : words) {
        fresh(0);
        before = want;
        Code code;
        code.add(0xf200 | (w[1] == AN ? 010 : w[1] == PC16 ? 072 : w[1] == IMM ? 074 : 0)).add(w[0]);
        name("a wrong addressing mode", code.w[0], w[0], (Ea)w[1]);
        run(code, CODE + 4, false);
        inHandler(11, 0, CODE);
        want.pc = handler(11);
        want.ssp = STACK - 8;
        FpuState r, c;
        ref.saveState(r);
        static m68k::Mc68881State s;
        chip->saveState(s);
        c = s.fpu;
        // The address of the instruction may be there already, and the operand of a store. Not described
        r.fpiar = c.fpiar;
        r.exceptional = c.exceptional;
        if (!ref.loadState(r)) check("loadState()", 0, 1);
        compare();
        memcpy(board.ram, image, SIZE);
    }
}

// ---- FSAVE and FRESTORE ----

// One instruction that `ref` does not know. A7 or A0 (reg) moves by `step`, and it writes `size` bytes at `at`, with
// contents that are checked where they are read again
void plain(const char* what, const Code& code, int reg, uint32_t step, uint32_t at = 0, uint32_t size = 0) {
    snprintf(title, sizeof title, "%s, %s", model == FpuModel::MC68881 ? "MC68881" : "MC68882", what);
    before = want;
    start(code);
    before.pc = CODE;
    before.prefetch[0] = want.prefetch[0];
    before.prefetch[1] = want.prefetch[1];
    cpu.setRegisters(before);
    an(reg) += step;
    want.pc = CODE + 2 * (uint32_t)code.n;
    memcpy(image + STACK - 0x200, board.ram + STACK - 0x200, 0x200); // the frames of exceptions before
    go();
    memcpy(image + at, board.ram + at, size);
    compareCpu();
    check("nothing else is written", memcmp(board.ram, image, SIZE) != 0, 0);
    memcpy(image, board.ram, SIZE);
}

void checkChip(const char* what) {
    snprintf(title, sizeof title, "%s, %s", model == FpuModel::MC68881 ? "MC68881" : "MC68882", what);
    compareFpu();
}

// FDIV by zero, whose exception is not reported yet
void makePending() {
    fresh(0x0400 | (rnd() & kRounding)); // DZ
    uint32_t zero[3] = {0, 0, 0}, one[3] = {0x3fff0000, 0x80000000, 0};
    ref.writeRegister(1, zero);
    ref.writeRegister(2, one);
    static m68k::Mc68881State s;
    chip->saveState(s);
    ref.saveState(s.fpu);
    if (!chip->loadState(s)) check("loadState()", 0, 1);
    before = want;
    Code code;
    code.add(0xf200).add(0x0520); // FDIV.X FP1,FP2
    name("FDIV", 0xf200, 0x0520, EAS);
    run(code, CODE + 4, true);
    ref.execute(ref.decode(0x0520), CODE, 0, nullptr);
    check("a pending exception", (unsigned)ref.pendingException(), 50);
    compare();
}

// Two tasks: the first one is interrupted, with or without an exception that is not reported yet, the second one uses
// the FPU from its reset state, and then the first one goes on (UM 6.4, Figure 6-7)
void testContexts() {
    const uint32_t idle = model == FpuModel::MC68881 ? 0x1c : 0x3c; // UM 4-88
    for (int i = 0; i < 400; i++) {
        if (i % 2) {
            makePending();
        } else {
            fresh(rnd() & kRounding);
            arithmetic(0x22, 2, IND);
        }
        const Fpu first = ref;
        want.ssp = STACK + 0x800; // above the bytes that compare() leaves out
        const uint32_t a7 = want.ssp;
        put(a7 - idle, 4, 0);
        plain("FSAVE -(A7)", Code().add(0xf327), 7, 0 - idle, a7 - idle, idle);
        check("format word: size", get(want.ssp, 2) & 0xff, idle - 4);
        check("format word: a version", get(want.ssp, 1) != 0, 1);
        ref.acknowledgeException(); // the exception is only in the frame now (UM 4-88)
        checkChip("after FSAVE");
        plain("FMOVEM.X FP0-FP7,-(A7)", Code().add(0xf227).add(0xe0ff), 7, 0 - 96, a7 - idle - 96, 96);
        plain("FMOVEM.L FPCR/FPSR/FPIAR,-(A7)", Code().add(0xf227).add(0xbc00), 7, 0 - 12, a7 - idle - 108, 12);

        put(NULLS, 4, 0);
        plain("FRESTORE (xxx).L, null", Code().add(0xf379).add(0).add(NULLS), 0, 0);
        ref.reset();
        checkChip("after FRESTORE of a null frame"); // UM 6.4.2.1: the reset function
        put(NULLS + 0x10, 4, 0xffffffff);
        plain("FSAVE (xxx).L, null", Code().add(0xf339).add(0).add(NULLS + 0x10), 0, 0, NULLS + 0x10, 4);
        check("the null frame: version", board.ram[NULLS + 0x10], 0);
        checkChip("after FSAVE of a null frame");
        for (int k = 0; k < 3; k++) {
            before = want;
            const uint16_t word = (uint16_t)(0x4000 | rnd(8) << 7 | 0x22); // FADD.L D0,FPn
            name("the second task", 0xf200, word, DN);
            run(Code().add(0xf200).add(word), CODE + 4, true);
            uint32_t data[3] = {want.d[0], 0, 0};
            ref.execute(ref.decode(word), CODE, 0, data);
            compare();
        }

        plain("FMOVEM.L (A7)+,FPCR/FPSR/FPIAR", Code().add(0xf21f).add(0x9c00), 7, 12);
        plain("FMOVEM.X (A7)+,FP0-FP7", Code().add(0xf21f).add(0xd0ff), 7, 96);
        plain("FRESTORE (A7)+", Code().add(0xf35f), 7, idle);
        ref = first;
        checkChip("the first task's FPU");
        want.ssp = STACK;
        arithmetic(0x00, -1, DN); // the next instruction reports the exception
    }

    // The other modes. The frame has the exception, but not the registers (UM 6.4.2.2)
    static const struct {
        uint16_t save, restore;
        const char* title;
    } kModes[] = {{0xf310, 0xf350, "(A0)"}, {0xf328, 0xf368, "(d16,A0)"}, {0xf320, 0xf358, "-(A0) and (A0)+"}};
    for (const auto& m : kModes) {
        makePending();
        const bool d16 = m.save == 0xf328, moves = m.save == 0xf320;
        const uint32_t at = want.a[0] + (moves ? 0 - idle : d16 ? 0x100 : 0);
        Code save, restore;
        save.add(m.save);
        restore.add(m.restore);
        if (d16) {
            save.add(0x0100);
            restore.add(0x0100);
        }
        put(at, 4, 0);
        plain(m.title, save, 0, moves ? 0 - idle : 0, at, idle);
        check("the frame", get(at, 2) & 0xff, idle - 4);
        chip->reset();
        plain(m.title, restore, 0, moves ? idle : 0);
        FpuState s;
        ref.saveState(s);
        const uint32_t operand[3] = {(uint32_t)s.exceptional.signExp << 16, (uint32_t)(s.exceptional.mant >> 32),
                                     (uint32_t)s.exceptional.mant};
        ref.reset();
        ref.restore(operand, true);
        checkChip(m.title);
    }
    for (int restore = 0; restore < 2; restore++) {
        fresh(0);
        want.sr = 0x0700;
        before = want;
        const Code code = Code().add(restore ? 0xf350 : 0xf310);
        name(restore ? "FRESTORE in user mode" : "FSAVE in user mode", code.w[0], 0, IND);
        run(code, CODE + 2, false);
        Registers r;
        cpu.getRegisters(r);
        check("the privilege violation", r.pc, handler(8));
        check("frame $0", get(r.ssp + 6, 2), 0x0020);
        check("stacked PC", get(r.ssp + 2, 4), CODE);
        checkChip(restore ? "FRESTORE in user mode" : "FSAVE in user mode");
    }
}

} // namespace

int main() {
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: no 68020\n");
        return 1;
    }
    board.cpu = &cpu;
    for (int configuration = 0; configuration < 6; configuration++) {
        model = configuration % 2 ? FpuModel::MC68882 : FpuModel::MC68881;
        timed = configuration >= 4;
        const bool full = configuration >= 2 || model == FpuModel::MC68882;
        if (configuration == 3) continue; // as 1
        Mc68881 device(model);
        device.setTiming(timed);
        chip = board.chip = &device;
        for (uint32_t a = 0; a < SIZE; a++) board.ram[a] = (uint8_t)rnd();
        memcpy(image, board.ram, SIZE);
        setHandlers(full);
        fresh(0);
        if (configuration != 2) {
            testArithmetic();
            testMoves();
        }
        testConditionals();
        if (!(timed && model == FpuModel::MC68882)) testExceptions();
        testWrongModes();
        testContexts();
    }
    snprintf(title, sizeof title, "all runs");
    check("a kind of exception, or waiting, never came", !preExceptions || !midExceptions || !traps || !waits, 0);
    printf("%d exceptions of an instruction before, %d of a store, %d traps, %d waits\n", preExceptions, midExceptions,
           traps, waits);
    printf("%s: m68020 with the MC68881 (%d instructions, %d failures)\n", failures ? "FAIL" : "PASS", runs, failures);
    return failures ? 1 : 0;
}
