// Bus errors in FPU instructions, on the MC68020 and the MC68030 with the library's MC68881 / MC68882 in CPU space:
// after the handler's RTE the instruction goes on where it was (issue #222).
//
// Each program runs once without a fault, and then with each of its accesses failing in turn: operands, lists of
// FMOVEM, state frames, the interface registers, and what a handler for an FP exception does. In the end the registers
// of the CPU, the memory and the whole state of the chip have to be as without the fault. coprocessor_fault_test does
// the same with a scripted coprocessor, and has the frames.
//
// The handler is an RTE; or it does what an operating system does when it switches tasks: FSAVE, FMOVEM of all
// registers, other FP work, and then all of it back; or the RTE runs in another Cpu object. Then: a handler that does
// not return to the instruction; the FP registers in the handler; and on the 68030 programs whose operands are in pages
// that are absent (demand paging, which issue #222 is about).
//
// Sources: MC68881/MC68882 User's Manual (UM), 6.4 (FSAVE in the middle of an instruction), 7-5 (protocol violation);
// MC68030 User's Manual (UM30) 10-72 (bus errors), 8-25 to 8-34 (frames, RTE); section 7 of the design on yac68k issue
// #89: a fault while an operand is read leaves the FP registers as they were, but FMOVEM loads them one by one. Choice:
// an access that fails has no effect on the chip.
//
// The control: an interrupt at each access, with the chip busy (setTiming()), and the same comparison of the results.
#include <stdio.h>
#include <string.h>

#include <vector>

#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

using m68k::FpuModel;
using m68k::Mc68881;
using m68k::Mc68881State;
using m68k::Registers;

namespace {

int failures = 0;
char test[160];
long runs = 0, faults = 0;

bool check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 100) printf("  %s: %s: got %llx, want %llx\n", test, what, got, want);
    return false;
}
bool expect(const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 100) printf("  %s: %s\n", test, what);
    return false;
}
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)

const uint32_t SIZE = 0x20000, CODE = 0x1000, HANDLERS = 0x2000, SLOT = 0x40, STACK = 0x8000, DATA = 0xa000;
const uint32_t TABLES = 0x1c000; // of the 68030's MMU
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
const int BUS_ERROR = 2, LINE_F = 11, VIOLATION = 13, AUTOVECTOR3 = 27;
const uint32_t SSW = 0x0a, FAULT = 0x10;
const uint16_t DF = 0x0100;

uint32_t handler(int vector) { return HANDLERS + SLOT * (uint32_t)vector; }

class Board : public m68k::Bus {
public:
    uint8_t ram[SIZE];
    Mc68881* chip = nullptr;
    m68k::Cpu* cpu = nullptr;
    uint64_t last = 0;
    long count = 0, failAt = -1, interruptAt = -1; // accesses, without those to the program and to the tables
    bool failed = false;
    uint32_t failedAddress = 0;
    int failedFc = 0;
    bool failedFirst = false; // it was the first access of an instruction to the chip
    long afterFailure = 0; // accesses to the chip since the failure, until the handler begins

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % SIZE];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) ram[(a + (uint32_t)i) % SIZE] = (uint8_t)(v >> 8 * (size - 1 - i));
    }
    // Before each access. True: it fails
    bool access(uint32_t a, int fc, bool write) {
        if (fc == 2 || fc == 6 || (fc == 5 && a >= TABLES && a < SIZE)) return false;
        if (count == interruptAt) cpu->setIPL(3);
        if (count++ != failAt) {
            if (failed && fc == 7) afterFailure++;
            return false;
        }
        failed = true;
        failedAddress = a;
        failedFc = fc;
        const uint32_t reg = a & 0x1f; // the command, condition, save and restore registers (UM 7.2)
        failedFirst = fc == 7 && (write ? reg == 0x0a || reg == 0x0e || reg == 0x06 : reg == 0x04);
        if (fc != 7) cpu->busError(a, write, fc);
        return true;
    }
    uint32_t read(uint32_t a, int size, int fc) {
        access(a, fc, false);
        return get(a, size);
    }
    void write(uint32_t a, int size, uint32_t v, int fc) {
        access(a, fc, true);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)read(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)read(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return read(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { write(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { write(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { write(a, 4, v, fc); }
    int interruptAck(int) override {
        cpu->setIPL(0);
        return -1;
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        pass();
        return !access(a, 7, false) && chip->cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        pass();
        return !access(a, 7, true) && chip->cpuSpaceWrite(a, size, v);
    }
    void pass() {
        chip->addCycles((uint32_t)(cpu->cycles() - last));
        last = cpu->cycles();
    }
};

Board board;
m68k::Cpu first(&board), second(&board);
m68k::Cpu* cpu = &first;
Mc68881 chip81(FpuModel::MC68881), chip82(FpuModel::MC68882);
Mc68881* chip = &chip81;
FpuModel model = FpuModel::MC68881;

Registers registers() {
    Registers r;
    cpu->getRegisters(r);
    return r;
}

// ---- The programs ----

enum { EXCEPTION = 1, FRAMES = 2, MISALIGNED = 4, NO_MMU = 8 };
struct Program {
    const char* name;
    std::vector<uint16_t> code;
    int flags;
    uint32_t fpcr;
};

const std::vector<Program>& programs() {
    static const std::vector<Program> list = {
        {"FMOVE.X (A0)+,FP0", {0xf218, 0x4800}, 0, 0},
        {"FADD.D (A0)+,FP1", {0xf218, 0x54a2}, 0, 0},
        {"FMUL.X -(A1),FP2", {0xf221, 0x4923}, 0, 0},
        {"FADD.X (A0)+,FP3, misaligned", {0x5288, 0xf218, 0x49a2}, MISALIGNED, 0},
        {"FMOVE.S 8(A0),FP0", {0xf228, 0x4400, 8}, 0, 0},
        {"FMOVE.P (A2)+,FP4", {0xf21a, 0x4e00}, 0, 0},
        {"FMOVE.L D2,FP0; FMOVE.W #5,FP1", {0xf202, 0x4000, 0xf23c, 0x5080, 5}, 0, 0},
        {"FMOVE.D #<data>,FP0", {0xf23c, 0x5400, 0x4009, 0x21fb, 0x5444, 0x2d18}, 0, 0},
        {"FSIN.X FP1,FP2; FSINCOS.X (A0)+,FP3:FP4", {0xf200, 0x050e, 0xf218, 0x4a33}, 0, 0},
        {"FMOVE.X FP1,(A0)+", {0xf218, 0x6880}, 0, 0},
        {"FMOVE.D FP2,-(A1); FMOVE.L FP3,D3", {0xf221, 0x7500, 0xf203, 0x6180}, 0, 0},
        {"FMOVE.P FP1,(A0){D1}", {0xf210, 0x7c90}, 0, 0},
        {"FMOVE.X FP2,(A0)+, misaligned", {0x5488, 0xf218, 0x6900}, MISALIGNED, 0},
        {"FMOVEM.X (A0)+,FP0/FP2/FP7", {0xf218, 0xd0a1}, 0, 0},
        {"FMOVEM.X (A0)+,FP0-FP7", {0xf218, 0xd0ff}, 0, 0},
        {"FMOVEM.X (A0)+,D4", {0xf218, 0xd840}, 0, 0},
        {"FMOVEM.X FP0-FP7,-(A1)", {0xf221, 0xe0ff}, 0, 0},
        {"FMOVEM.X FP1/FP5,(A0)", {0xf210, 0xf044}, 0, 0},
        {"FMOVEM.X FP0-FP3,-(A7); FMOVEM.X (A7)+,FP4-FP7", {0xf227, 0xe00f, 0xf21f, 0xd00f}, 0, 0},
        {"FMOVEM.L (A3)+,FPCR/FPSR/FPIAR", {0xf21b, 0x9c00}, 0, 0},
        {"FMOVEM.L FPCR/FPSR/FPIAR,-(A1)", {0xf221, 0xbc00}, 0, 0},
        {"FTST.X FP1; FBNE.W; FSNE (A0)+", {0xf200, 0x04ba, 0xf28e, 0x0004, NOP, 0xf258, 0x000e}, 0, 0},
        {"FDBEQ D5", {0xf200, 0x04ba, 0xf24d, 0x0001, 0xfff8}, 0, 0},
        {"FTRAPNE.W", {0xf200, 0x04ba, 0xf27a, 0x000e, 1}, 0, 0},
        {"FMOVE.S FP7,(A0)+, overflow enabled", {0xf218, 0x6780}, EXCEPTION, 0x1000},
        {"FDIV.X FP6,FP0, DZ enabled; FMOVE.L D2,FP1", {0xf200, 0x1820, 0xf202, 0x4080}, EXCEPTION, 0x0400},
        {"FSAVE -(A1); FRESTORE (A1)+", {0xf321, 0xf359}, FRAMES, 0},
        {"FSAVE (A0); FRESTORE (A0)", {0xf310, 0xf350}, FRAMES, 0},
    };
    return list;
}

// ---- Running ----

std::vector<uint8_t> image;
Mc68881State initialChip;
int visits[64], inside;

void makeImage() {
    for (uint32_t a = 0; a < SIZE; a += 2) board.put(a, 2, NOP);
    for (int v = 0; v < 64; v++) {
        board.put(4 * (uint32_t)v, 4, handler(v));
        uint32_t a = handler(v);
        if (v >= 48 && v <= 54) { // sets bit 27 of the BIU flags, which the MC68882 needs (UM 5.2.2, 6-32)
            board.put(a, 2, 0xf327); // FSAVE -(A7)
            board.put(a + 2, 4, 0x08ef0003); // BSET #3,(d16,A7)
            board.put(a + 6, 2, model == FpuModel::MC68881 ? 0x18 : 0x38);
            board.put(a + 8, 2, 0xf35f); // FRESTORE (A7)+
            a += 10;
        }
        board.put(a, 2, RTE);
    }
    for (uint32_t i = 0; i < 0x400; i += 12) { // extended numbers from about 2^-20 to 2^20
        const uint32_t n = i / 12;
        board.put(DATA + i, 4, (0x3feb + n % 40) << 16 | (n % 3 ? 0 : 0x80000000));
        board.put(DATA + i + 4, 4, 0x80000000 | n * 0x01234567);
        board.put(DATA + i + 8, 4, n * 0x89abcdef);
    }
    board.put(DATA + 0x400, 4, 0x00020001); // packed: 1.2345...E2
    board.put(DATA + 0x404, 4, 0x23456789);
    board.put(DATA + 0x408, 4, 0x01234567);
    board.put(DATA + 0x500, 4, 0x00000090); // FPCR, FPSR, FPIAR
    board.put(DATA + 0x504, 4, 0x04000008);
    board.put(DATA + 0x508, 4, 0x00123456);
    image.assign(board.ram, board.ram + SIZE);
    chip->reset();
    chip->saveState(initialChip);
    for (int i = 0; i < 8; i++) {
        initialChip.fpu.fp[i].signExp = (uint16_t)(0x4000 + i);
        initialChip.fpu.fp[i].mant = 0xc90fdaa22168c235ull + (uint64_t)i;
    }
    initialChip.fpu.fp[6].signExp = 0; // zero
    initialChip.fpu.fp[6].mant = 0;
    initialChip.fpu.fp[7].signExp = 0x5000; // too large for single precision
    initialChip.fpu.used = 1;
}

uint32_t endOf(const Program& p) { return CODE + 2 * (uint32_t)p.code.size(); }

void start(const Program& p, bool timed = false) {
    cpu = &first;
    board.cpu = cpu;
    board.chip = chip;
    memcpy(board.ram, image.data(), SIZE);
    for (size_t i = 0; i < p.code.size(); i++) board.put(CODE + 2 * (uint32_t)i, 2, p.code[i]);
    chip->reset();
    chip->setTiming(timed);
    Mc68881State s = initialChip;
    s.fpu.fpcr = p.fpcr;
    check("Mc68881::loadState()", chip->loadState(s), true);
    cpu->setIPL(0);
    m68k::ControlRegisters c;
    cpu->getControlRegisters(c);
    c.vbr = 0;
    c.isp = STACK;
    c.msp = STACK;
    check("setControlRegisters()", cpu->setControlRegisters(c), true);
    Registers r;
    memset(&r, 0, sizeof r);
    r.d[1] = 5; // k-factor
    r.d[2] = 0xfffffff3;
    r.d[4] = 0x5a; // register list
    r.d[5] = 2;
    r.a[0] = DATA;
    r.a[1] = DATA + 0x300;
    r.a[2] = DATA + 0x400;
    r.a[3] = DATA + 0x500;
    r.usp = STACK - 0x800;
    r.ssp = STACK;
    r.sr = 0x2000;
    r.pc = CODE;
    r.prefetch[0] = p.code[0];
    r.prefetch[1] = (uint16_t)board.get(CODE + 2, 2);
    cpu->setRegisters(r);
    memset(visits, 0, sizeof visits);
    inside = 0;
    board.count = 0;
    board.failAt = board.interruptAt = -1;
    board.failed = false;
    board.afterFailure = 0;
    board.last = cpu->cycles();
}

enum Stop { kEnd, kFaulted, kNoCoprocessor, kInterrupted, kHalted, kLost };
const char* const kStops[] = {"at the end", "bus error", "line F", "interrupt", "halted", "lost"};

Stop go(uint32_t end) {
    for (long i = 0; i < 100000; i++) {
        if (cpu->halted()) return kHalted;
        const uint32_t at = registers().pc;
        if (at == end) return kEnd;
        if (at == handler(BUS_ERROR)) return kFaulted;
        if (at == handler(LINE_F)) return kNoCoprocessor;
        if (at == handler(AUTOVECTOR3)) return kInterrupted;
        if (at >= HANDLERS && at < HANDLERS + 64 * SLOT) {
            const int v = (int)((at - HANDLERS) / SLOT);
            if (at == handler(v) && v != inside) visits[v]++;
            inside = v;
        } else {
            inside = 0;
        }
        cpu->step();
    }
    return kLost;
}

struct Outcome {
    Registers r;
    Mc68881State s;
    std::vector<uint8_t> memory;
    int visits[64];
    long count;
};

Outcome outcome() {
    Outcome o;
    o.r = registers();
    chip->saveState(o.s);
    o.memory.assign(board.ram, board.ram + SIZE);
    memcpy(o.visits, visits, sizeof visits);
    o.count = board.count;
    return o;
}

// chipState: all of the chip, else only what a program sees
void compare(const Outcome& want, bool chipState) {
    const Registers r = registers();
    for (int i = 0; i < 8; i++) check("Dn", r.d[i], want.r.d[i]);
    for (int i = 0; i < 7; i++) check("An", r.a[i], want.r.a[i]);
    check("SSP", r.ssp, want.r.ssp);
    check("SR", r.sr, want.r.sr);
    Mc68881State s;
    chip->saveState(s);
    for (int i = 0; i < 8; i++) {
        check("FP register, sign and exponent", s.fpu.fp[i].signExp, want.s.fpu.fp[i].signExp);
        check("FP register, mantissa", s.fpu.fp[i].mant, want.s.fpu.fp[i].mant);
    }
    check("FPCR", s.fpu.fpcr, want.s.fpu.fpcr);
    check("FPSR", s.fpu.fpsr, want.s.fpu.fpsr);
    check("FPIAR", s.fpu.fpiar, want.s.fpu.fpiar);
    if (chipState) {
        check("exceptional operand", s.fpu.exceptional.mant, want.s.fpu.exceptional.mant);
        check("pending exception", s.fpu.pending, want.s.fpu.pending);
        check("phase of the dialog", s.phase, want.s.phase);
        check("long words transferred", s.longs, want.s.longs);
        check("registers transferred", s.registers, want.s.registers);
        check("vector", s.vector, want.s.vector);
        check("command", s.word, want.s.word);
        for (int i = 0; i < 3; i++) check("operand", s.data[i], want.s.data[i]);
    }
    for (uint32_t a = 0; a < TABLES; a++) {
        if (a >= STACK - 0x800 && a < want.r.ssp) continue;
        if (a == handler(BUS_ERROR)) a += SLOT; // another handler
        if (board.ram[a] == want.memory[a]) continue;
        char what[32];
        snprintf(what, sizeof what, "memory at %lx", (unsigned long)a);
        check(what, board.ram[a], want.memory[a]);
        break;
    }
    for (int v = 0; v < 64; v++)
        if (v != BUS_ERROR && v != LINE_F && v != AUTOVECTOR3 && visits[v] != want.visits[v]) {
            char what[40];
            snprintf(what, sizeof what, "exceptions with vector %d", v);
            check(what, (unsigned long long)visits[v], (unsigned long long)want.visits[v]);
        }
}

void toOtherCpu() {
    const Registers r = registers();
    m68k::ControlRegisters c;
    cpu->getControlRegisters(c);
    m68k::MmuRegisters mmu;
    cpu->getMmuRegisters(mmu); // zero on the 68020
    cpu = &second;
    board.cpu = cpu;
    board.last = cpu->cycles();
    check("setControlRegisters()", cpu->setControlRegisters(c), true);
    if (mmu.crp) check("setMmuRegisters()", cpu->setMmuRegisters(mmu), true);
    cpu->setRegisters(r);
}

// An operating system that runs another task with FP instructions (UM 6.4)
void taskSwitch() {
    static const uint16_t code[] = {0xf327,                 // FSAVE -(A7)
                                    0xf227, 0xe0ff,         // FMOVEM.X FP0-FP7,-(A7)
                                    0xf227, 0xbc00,         // FMOVEM.L FPCR/FPSR/FPIAR,-(A7)
                                    0x42a7, 0xf35f,         // CLR.L -(A7); FRESTORE (A7)+: a null frame
                                    0xf200, 0x5c00,         // FMOVECR #0,FP0
                                    0xf200, 0x0080,         // FMOVE.X FP0,FP1
                                    0xf21f, 0x9c00,         // FMOVEM.L (A7)+,FPCR/FPSR/FPIAR
                                    0xf21f, 0xd0ff,         // FMOVEM.X (A7)+,FP0-FP7
                                    0xf35f, RTE};           // FRESTORE (A7)+
    for (size_t i = 0; i < sizeof code / 2; i++) board.put(handler(BUS_ERROR) + 2 * (uint32_t)i, 2, code[i]);
    Registers r = registers();
    r.prefetch[0] = code[0];
    r.prefetch[1] = code[1];
    cpu->setRegisters(r);
}

bool checkFrame() {
    const uint32_t sp = registers().ssp, format = board.get(sp + 6, 2);
    if (!expect("the frame is neither $A nor $B", format >> 13 == 5)) return false;
    check("vector offset", format & 0xfff, (unsigned long long)(BUS_ERROR * 4));
    const uint32_t ssw = board.get(sp + SSW, 2);
    check("DF and function code", ssw & (DF | 7), (unsigned long long)(DF | board.failedFc));
    expect("data fault address", board.get(sp + FAULT, 4) - (board.failedAddress & ~3u) < 8);
    return true;
}

// ---- The tests ----

enum Mode { kRerun, kTaskSwitch, kOtherCpu, kModes };
const char* const kModeNames[] = {"", ", FSAVE and FRESTORE in the handler", ", RTE in another Cpu"};
const char* chipName() { return model == FpuModel::MC68881 ? "MC68881" : "MC68882"; }

void testFaults() {
    for (const Program& p : programs()) {
        NAME("%s, %s", chipName(), p.name);
        const uint32_t end = endOf(p);
        start(p);
        if (!check("the run without a fault", go(end), kEnd)) continue;
        const Outcome clean = outcome();
        for (int mode = kRerun; mode < kModes; mode++) {
            // FSAVE in the middle of an FSAVE or FRESTORE loses the first one. A response with an exception after FMOVE
            // to memory is not in the idle frame that FSAVE gives there (docs/fpu.md)
            if (mode == kTaskSwitch && (p.flags & (FRAMES | EXCEPTION))) continue;
            for (long n = 0; n < clean.count; n++) {
                NAME("%s, %s, access %ld%s", chipName(), p.name, n, kModeNames[mode]);
                start(p);
                board.failAt = n;
                runs++;
                Stop stop = go(end);
                // The first access to the chip: line F, and the instruction starts again
                if (!check(kStops[stop], stop, board.failedFirst ? kNoCoprocessor : kFaulted)) continue;
                if (stop == kFaulted) {
                    if (!checkFrame()) continue;
                    faults++;
                    expect("an access to the chip after the one that failed", !board.afterFailure);
                }
                if (mode == kTaskSwitch && stop == kFaulted) {
                    taskSwitch();
                    for (int i = 0; i < 40 && board.get(registers().pc, 2) != RTE; i++) cpu->step();
                }
                if (mode == kOtherCpu) toOtherCpu();
                cpu->step(); // RTE
                stop = go(end);
                if (check(kStops[stop], stop, kEnd)) compare(clean, mode != kTaskSwitch);
            }
        }
    }
    NAME("%s", chipName());
    expect("no bus errors", faults > 0);
}

// The control: the interrupt comes at access n, and is taken where the chip lets the CPU wait, or between instructions.
// Then the same as for a bus error
void testInterrupts() {
    int middle = 0;
    for (const Program& p : programs()) {
        NAME("%s, %s", chipName(), p.name);
        const uint32_t end = endOf(p);
        start(p, true);
        if (!check("the run without an interrupt", go(end), kEnd)) continue;
        const Outcome clean = outcome();
        for (int mode = kRerun; mode < kModes; mode++) {
            if (mode == kTaskSwitch && (p.flags & (FRAMES | EXCEPTION))) continue;
            for (long n = 0; n < clean.count; n++) {
                NAME("%s, %s, interrupt at access %ld%s", chipName(), p.name, n, kModeNames[mode]);
                start(p, true);
                board.interruptAt = n;
                runs++;
                Stop stop = go(end);
                if (stop == kInterrupted) {
                    middle += board.get(registers().ssp + 6, 2) >> 12 == 9;
                    if (mode == kTaskSwitch) {
                        taskSwitch();
                        Registers r = registers();
                        r.pc = handler(BUS_ERROR);
                        cpu->setRegisters(r);
                        for (int i = 0; i < 100000 && board.get(registers().pc, 2) != RTE; i++) cpu->step();
                    }
                    if (mode == kOtherCpu) toOtherCpu();
                    cpu->step();
                    stop = go(end);
                }
                cpu->setIPL(0);
                if (check(kStops[stop], stop, kEnd)) compare(clean, false);
            }
        }
    }
    NAME("%s", chipName());
    expect("no interrupt in the middle of an instruction", middle > 0);
}

// The FP registers in the handler: as before the instruction if an operand was read, but FMOVEM has loaded those whose
// 12 bytes the chip has
void testRegistersInHandler() {
    const Program add = {"FADD.X (A0)+,FP3", {0xf218, 0x49a2}, 0, 0};
    const Program control = {"FMOVEM.L (A3)+,FPCR/FPSR/FPIAR", {0xf21b, 0x9c00}, 0, 0};
    const Program list = {"FMOVEM.X (A0)+,FP0-FP7", {0xf218, 0xd0ff}, 0, 0};
    for (const Program* p : {&add, &control, &list}) {
        start(*p);
        if (go(endOf(*p)) != kEnd) return;
        const Outcome clean = outcome();
        long operands = 0;
        for (long n = 0; n < clean.count; n++) {
            NAME("%s, %s, the FP registers after a fault at access %ld", chipName(), p->name, n);
            start(*p);
            board.failAt = n;
            if (go(endOf(*p)) != kFaulted) continue;
            if (board.failedFc == 7) continue;
            // The fault is at this long word of the operands
            const uint32_t from = p == &control ? DATA + 0x500 : DATA;
            const int loaded = p == &list ? (int)((board.failedAddress - from) / 12) : 0;
            operands++;
            Mc68881State s;
            chip->saveState(s);
            for (int i = 0; i < 8; i++) {
                const m68k::FpuExtended& want = i < loaded ? clean.s.fpu.fp[i] : initialChip.fpu.fp[i];
                check("mantissa", s.fpu.fp[i].mant, want.mant);
                check("sign and exponent", s.fpu.fp[i].signExp, want.signExp);
            }
            check("FPCR", s.fpu.fpcr, 0);
            check("FPSR", s.fpu.fpsr, initialChip.fpu.fpsr);
        }
        check("operand cycles", (unsigned long long)operands, p == &list ? 24 : 3);
    }
}

// A handler that does not go back: the chip is still in the middle of the instruction, so that the next one is a
// protocol violation (UM 7-5), unless FRESTORE of a null frame has ended it
void testLeave() {
    const Program p = {"FADD.X (A0)+,FP3", {0xf218, 0x49a2}, 0, 0};
    for (int restore = 0; restore < 2; restore++) {
        NAME("%s, handler leaves the instruction, FRESTORE %d", chipName(), restore);
        start(p);
        board.failAt = 3; // the second long word or its transfer
        if (!check("bus error", go(endOf(p)), kFaulted)) continue;
        const uint32_t at = CODE + 0x100;
        const uint16_t code[] = {0x42a7, 0xf35f, 0xf202, 0x4000}; // CLR.L -(A7); FRESTORE (A7)+; FMOVE.L D2,FP0
        for (int i = 0; i < 4; i++) board.put(at + 2 * (uint32_t)i, 2, code[i]);
        Registers r = registers();
        r.pc = restore ? at : at + 4;
        r.prefetch[0] = (uint16_t)board.get(r.pc, 2);
        r.prefetch[1] = (uint16_t)board.get(r.pc + 2, 2);
        cpu->setRegisters(r);
        for (int i = 0; i < 4 && registers().pc != at + 8 && registers().pc != handler(VIOLATION); i++) cpu->step();
        check("PC", registers().pc, restore ? at + 8 : handler(VIOLATION));
        if (!restore) continue;
        Mc68881State s;
        chip->saveState(s);
        check("FP0, sign and exponent", s.fpu.fp[0].signExp, 0xc002); // -13
        check("FP0, mantissa", s.fpu.fp[0].mant, 0xd000000000000000ull);
    }
}

// ---- Demand paging on the MC68030 ----

const uint32_t PAGE = 0x1000, PTES = TABLES + 0x1000;

void setPage(uint32_t a, bool present) { board.put(PTES + a / PAGE * 4, 4, a / PAGE * PAGE | (present ? 1 : 0)); }
void flush() {
    m68k::MmuRegisters r;
    cpu->getMmuRegisters(r);
    r.tc = 0x80c0aa00; // 4 KB, two levels of 10 bits
    r.crp = r.srp = (uint64_t)0x7fff0002 << 32 | TABLES;
    check("setMmuRegisters()", cpu->setMmuRegisters(r), true);
}
void mmuOff() {
    for (m68k::Cpu* c : {&first, &second}) {
        m68k::MmuRegisters r;
        c->getMmuRegisters(r);
        if (!r.crp) continue;
        r.tc = 0;
        check("setMmuRegisters()", c->setMmuRegisters(r), true);
    }
}

// The operands lie across the end of a page, at each distance; that page and the next are absent. The handler maps the
// page of the fault address. No access that the MMU stops reaches the bus, so the chip sees the same as without faults
void testPaging() {
    int twoPages = 0;
    for (const Program& p : programs()) {
        const uint32_t end = endOf(p);
        for (uint32_t before = 0; before <= 108; before += 4) {
            Outcome clean = outcome();
            bool ok = true;
            for (int paging = 0; paging < 2 && ok; paging++) {
                for (int mode = kRerun; mode < (paging ? (int)kModes : 1); mode++) {
                    if (mode == kTaskSwitch && (p.flags & (FRAMES | EXCEPTION))) continue;
                    NAME("%s, %s, paging, %d bytes before the end of a page%s", chipName(), p.name, (int)before,
                         kModeNames[mode]);
                    start(p);
                    Registers r = registers();
                    // The data moves with A0 to A3: each of them to a page end of its own
                    for (int i = 0; i < 4; i++) {
                        const uint32_t from = r.a[i], to = 0xc000 + 0x3000 * (uint32_t)i + PAGE - before;
                        for (int k = -240; k < 240; k++) {
                            const uint32_t b = from + (uint32_t)k;
                            board.ram[to + (uint32_t)k] = b >= DATA ? image[b] : 0;
                        }
                        r.a[i] = to;
                    }
                    cpu->setRegisters(r);
                    for (uint32_t a = TABLES; a < PTES; a += 4) board.put(a, 4, 0);
                    board.put(TABLES, 4, PTES | 2);
                    for (uint32_t a = 0; a < 0x400000; a += PAGE)
                        if (PTES + a / PAGE * 4 < SIZE) setPage(a, a < SIZE);
                    for (uint32_t a = 0xc000; paging && a < 0xc000 + 4 * 0x3000; a += PAGE)
                        if (a < TABLES) setPage(a, false);
                    flush();
                    runs++;
                    int count = 0;
                    Stop stop;
                    while ((stop = go(end)) == kFaulted && count++ < 12) {
                        const uint32_t sp = registers().ssp;
                        if (!expect("the frame is neither $A nor $B", board.get(sp + 6, 2) >> 13 == 5)) break;
                        const uint32_t a = board.get(sp + FAULT, 4);
                        expect("DF", (board.get(sp + SSW, 2) & DF) != 0);
                        if (!expect("the fault address is not in an absent page",
                                    a < TABLES && !(board.get(PTES + a / PAGE * 4, 4) & 1)))
                            break;
                        setPage(a, true);
                        flush();
                        if (mode == kTaskSwitch) {
                            taskSwitch();
                            for (int i = 0; i < 40 && board.get(registers().pc, 2) != RTE; i++) cpu->step();
                        }
                        if (mode == kOtherCpu && cpu == &first) toOtherCpu();
                        cpu->step();
                    }
                    ok = check(kStops[stop], stop, kEnd);
                    if (!ok) break;
                    twoPages += count >= 2;
                    if (!paging) clean = outcome();
                    else compare(clean, mode != kTaskSwitch);
                }
            }
        }
    }
    mmuOff();
    NAME("%s, paging", chipName());
    expect("no program with two page faults", twoPages > 0);
}

} // namespace

// Argument "68030": on the MC68030, with the paging test
int main(int argc, char** argv) {
    const bool m68030 = argc > 1 && strcmp(argv[1], "68030") == 0;
    const m68k::Model cpuModel = m68030 ? m68k::Model::M68030 : m68k::Model::M68020;
    if (!first.setModel(cpuModel) || !second.setModel(cpuModel)) {
        printf("no %s\n", m68030 ? "68030" : "68020");
        return 1;
    }
    const struct {
        const char* name;
        void (*run)();
        bool mmu;
    } kTests[] = {{"control: interrupts", testInterrupts, false},
                  {"bus errors", testFaults, false},
                  {"registers in the handler", testRegistersInHandler, false},
                  {"handler that leaves", testLeave, false},
                  {"paging", testPaging, true}};
    int total = 0;
    for (FpuModel m : {FpuModel::MC68881, FpuModel::MC68882}) {
        model = m;
        chip = m == FpuModel::MC68881 ? &chip81 : &chip82;
        makeImage();
        for (const auto& t : kTests) {
            if (t.mmu && !m68030) continue;
            failures = 0;
            t.run();
            printf("%s, %-28s %d failures\n", chipName(), t.name, failures);
            total += failures;
        }
    }
    printf("%ld runs, %ld bus errors\n", runs, faults);
    printf(total ? "%d failures\n" : "OK\n", total);
    return total ? 1 : 0;
}
