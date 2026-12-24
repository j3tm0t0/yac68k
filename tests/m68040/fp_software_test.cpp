// Programs on the MC68040 with floating-point support software (M13.16): the package in fp_software.h finishes what the
// hardware leaves to software. The same program runs on an MC68020 with an MC68881 on its coprocessor bus, both from
// this library, and must end in the same state and give the user's handlers the same exceptions.
//
// - literal cases, whose results are from the manuals and not from the MC68881 of the library
// - random programs: every operation, format and most addressing modes, with all kinds of operands, precisions,
//   rounding modes and enabled exceptions, in user and supervisor mode, some with trace. On the MC68040 a change of
//   tasks (FSAVE, FMOVEM, a null frame, FRESTORE) can come between any two instructions, also of the handlers
//
// Compared at each exception that a user's handler or the trace handler gets: vector, SR, PC, SSP, all registers, and
// the operand or intermediate result in the state frame. At the end: all registers and the memory of the program. Not
// compared, because the chips differ:
// - FPIAR, except in a handler for an FP exception
// - for a trace handler that comes before a pending exception is dealt with: the destination register of that
//   instruction, and in FPSR what it still changes
// - SSP and memory below it; the operand in the state frame if it is packed. If only INEX is reported, the result
//   there is compared with the register, and only for what the package has calculated
// The package gets one thing that no real handler has, Package::statusBefore.
//
// UM: M68040 User's Manual, UM881: MC68881/MC68882 User's Manual, PRM: M68000 Family Programmer's Reference Manual.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"
#include "yac68k/mc68881.h"

#include "../fpu_cases.h"
#include "fp_software.h"

namespace {

using fpsoftware::Code;
using fpsoftware::Image;
using fpsoftware::Ram;
using m68k::fpu::Extended;

int failures = 0;
unsigned long cases = 0;

const uint32_t kCode = 0x1000, kIsp = 0x5000, kUsp = 0x5ff0, kData = 0x6000, kDataEnd = 0x7e00, kResults = 0x7e00;
const uint32_t kPackage = 0x10000, kUser = 0x10100, kTrace = 0x10200, kTask = 0x10300, kSpoil = 0x10380,
               kUserVectors = 0x10400, kUnexpected = 0x10800;

struct Event { // what a handler of the user sees
    int vector;
    uint16_t sr;
    uint32_t pc, address, ssp;
    uint32_t fpcr, fpsr, fpiar, usp, integers[15];
    Extended fp[8];
    Extended operand;   // SNAN, OPERR, DZ: the source operand; OVFL, UNFL, INEX: the intermediate result
    bool unfinished;    // the state frame has an exception that nobody has dealt with yet
    bool software;      // the exception is from the arithmetic of the package
    int destination;    // of that instruction, or -1
};

class Machine : public m68k::Bus {
public:
    static const int kEvents = 256;
    Ram ram;
    m68k::Cpu cpu;
    Event events[kEvents];
    int eventCount = 0;
    int stop = 0; // the vector of an exception that should not come, or -1 if the program does not end
    unsigned long tasks = 0;
    fpsoftware::Package package;

    explicit Machine(bool is040) : cpu(this), is040_(is040) {
        if (is040) {
            ready_ = cpu.set68040(&unit_, &fpu_) && cpu.setModel(m68k::Model::M68040);
        } else {
            ready_ = cpu.setModel(m68k::Model::M68020);
        }
    }
    bool ready() const { return ready_; }

    // The program is in the memory already
    void run(uint16_t sr, uint32_t end, fpu_cases::Generator* interrupts) {
        for (uint32_t v = 0; v < 256; v++) {
            ram.put(4 * v, 4, v == 0 ? kIsp : v == 1 ? kCode : kUnexpected + 2 * v);
            ram.put(kUserVectors + 4 * v, 4, kUnexpected + 2 * v);
            ram.put(kUnexpected + 2 * v, 2, 0x4e71);
        }
        package.code.install(ram, kPackage);
        package.userVectors = kUserVectors;
        user_.install(ram, kUser);
        trace_.install(ram, kTrace);
        task_.install(ram, kTask);
        static const uint16_t kSpoilCode[] = {
            0x42a7, 0xf35f,                 // CLR.L -(A7); FRESTORE (A7)+: a null frame
            0xf200, 0x0022, 0xf200, 0x040e, // FADD.X FP0,FP0; FSIN.X FP1,FP0
            0xf23c, 0x9000, 0, 0xff30,      // FMOVE.L #$FF30,FPCR
            0x4ef9, 0, (uint16_t)0          // JMP to the exit code
        };
        fpsoftware::putCode(ram, kSpoil, kSpoilCode, 13);
        ram.put(kSpoil + 22, 4, task_.restore);
        for (uint32_t v = 48; v < 55; v++) ram.put(kUserVectors + 4 * v, 4, user_.entry);
        ram.put(kUserVectors + 4 * 9, 4, trace_.entry);
        ram.put(4 * 9, 4, trace_.entry);
        ram.put(4 * 26, 4, task_.entry);
        if (is040_) ram.put(4 * 11, 4, package.code.entry);
        for (uint32_t v = 48; v < 56; v++) {
            const bool direct = !is040_ || v == 49 || v == 50; // no work for the package (UM 9-36, 9-37)
            ram.put(4 * v, 4, direct ? user_.entry : package.code.entry);
        }
        eventCount = 0;
        stop = 0;
        fpu881_.reset();
        cpu.reset();
        m68k::Registers r;
        cpu.getRegisters(r);
        r.usp = kUsp;
        r.sr = sr;
        r.pc = kCode;
        r.prefetch[0] = (uint16_t)ram.get(kCode, 2);
        r.prefetch[1] = (uint16_t)ram.get(kCode + 2, 2);
        cpu.setRegisters(r);
        ram.put(4 * 7, 4, trace_.entry); // FTRAPcc: only recorded
        for (long steps = 0; steps < 200000; steps++) {
            const uint32_t pc = cpu.pc();
            if (pc == end) return;
            if (pc >= kUnexpected && pc < kUnexpected + 0x200) {
                stop = (int)(pc - kUnexpected) / 2;
                return;
            }
            // Only for instructions of the program itself: the handlers and the task code have no FMOVE to memory
            if (is040_ && pc < end && ram.get(pc, 1) == 0xf2 && ram.get(pc + 2, 1) >> 5 == 3) { // FMOVE to memory
                m68k::M68040FpuRegisters f;
                fpu_.getRegisters(f);
                package.statusBefore = f.fpsr;
            }
            const bool hook = pc == kPackage + fpsoftware::kHook || pc == kUser + fpsoftware::kHook ||
                              pc == kTrace + fpsoftware::kHook || pc == kTask + fpsoftware::kHook;
            if (hook) work(pc - fpsoftware::kHook);
            if (stop) return;
            const bool interrupt = !hook && interrupts && interrupts->below(24) == 0;
            if (interrupt) cpu.setIPL(2);
            cpu.step();
            if (interrupt) cpu.setIPL(0);
            if (cpu.halted()) break;
        }
        stop = -1;
    }

    uint8_t read8(uint32_t a, int) override { return (uint8_t)ram.get(a, 1); }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)ram.get(a, 2); }
    uint32_t read32(uint32_t a, int) override { return ram.get(a, 4); }
    void write8(uint32_t a, uint8_t v, int) override { ram.put(a, 1, v); }
    void write16(uint32_t a, uint16_t v, int) override { ram.put(a, 2, v); }
    void write32(uint32_t a, uint32_t v, int) override { ram.put(a, 4, v); }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        return !is040_ && fpu881_.cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        return !is040_ && fpu881_.cpuSpaceWrite(a, size, v);
    }

private:
    bool is040_, ready_;
    m68k::M68040Unit unit_;
    m68k::M68040Fpu fpu_;
    m68k::Mc68881 fpu881_;
    Code user_, trace_, task_;

    void work(uint32_t entry) {
        m68k::Registers r;
        cpu.getRegisters(r);
        const uint32_t sp = r.ssp;
        if (entry == kPackage) {
            package.handle(ram, sp);
            return;
        }
        const uint32_t format = ram.get(sp + fpsoftware::kReserved + fpsoftware::kState, 2);
        // The frames of the MC68881 (UM881 Figure 6-4): null, and idle with 28 bytes
        const int longs = is040_ ? fpsoftware::stateLongs(format) : format == 0x1f18 ? 7 : 1;
        Image i;
        i.load(ram, sp, longs);
        if (entry == kTask) {
            tasks++;
            i.store(ram, sp, task_, true, task_.restore + fpsoftware::kExitRte);
            ram.put(ram.get(sp, 4), 4, kSpoil);
            return;
        }
        record(i);
        if (entry == kTrace) {
            i.store(ram, sp, trace_, true, trace_.restore + fpsoftware::kExitRte);
            return;
        }
        // A user's handler. It leaves the result as it is
        if (i.vector == 48) i.fpsr &= ~0x01000000u; // UM 9-26: so that the instruction does not trap again
        uint32_t next = user_.restore + fpsoftware::kExitRte;
        bool restore = true;
        if (is040_) {
            fpsoftware::StateFrame f(i);
            restore = longs == 25 && f.e3(); // UM 9-33: clear E3, or discard the frame
            if (restore) f.clearE3();
            if (i.format == 3 && (i.sr & 0x8000)) { // UM 8-20: the handler checks for a trace
                i.makeTrace();
                next = trace_.entry;
            }
        } else if (longs == 7) {
            i.state[6] |= (uint32_t)1 << 27; // UM881 6-33: no exception is pending
        }
        i.store(ram, sp, user_, restore, next);
    }

    void record(const Image& i) {
        if (eventCount == kEvents) {
            stop = -2;
            return;
        }
        Event& e = events[eventCount++];
        e.vector = i.vector;
        e.sr = i.sr;
        e.pc = i.pc;
        e.address = i.address;
        e.ssp = i.at + (i.format == 0 ? 8 : i.format == 9 ? 20 : 12);
        e.fpcr = i.fpcr;
        e.fpsr = i.fpsr;
        e.fpiar = i.fpiar;
        e.usp = i.usp;
        memcpy(e.integers, i.integers, sizeof e.integers);
        memcpy(e.fp, i.fp, sizeof e.fp);
        e.operand = Extended{0, 0};
        e.unfinished = false;
        e.software = is040_ && i.vector >= 49 && i.vector <= 54 && package.software;
        if (i.vector >= 49 && i.vector <= 54) package.software = false;
        e.destination = -1;
        Image copy = i;
        if (!is040_) { // UM881 6-28: the exceptional operand
            if (i.stateLength == 7) {
                e.operand = Extended{(uint16_t)(i.state[2] >> 16), (uint64_t)i.state[3] << 32 | i.state[4]};
            }
            return;
        }
        if (i.stateLength == 1) return;
        const fpsoftware::StateFrame f(copy);
        if (i.vector == 9) {
            const uint16_t word = f.cmdreg1b();
            e.unfinished = f.e3() || (f.e1() && word >> 13 != 3 && fpsoftware::Package::native(word));
            e.destination = (f.e3() ? f.cmdreg3b() : word) >> 7 & 7;
        } else if (i.vector == 53 || i.vector == 51 || i.vector == 49) { // UM Table 9-16
            e.operand = f.e3() ? f.wbtemp() : f.fptemp();
        } else {
            e.operand = fpsoftware::Package::source(f, (uint16_t)ram.get(i.fpiar + 2, 2));
        }
    }
};

Machine soft(true), reference(false);

// --- A program, in two versions of the same length: FSADD and the like do not exist on the MC68881

struct Program {
    static const int kMax = 1024;
    uint16_t w[2][kMax];
    int length = 0;
    uint32_t fpcr = 0;
    bool padded = false; // a byte is on the stack at the end

    void add(uint32_t a, uint32_t b) {
        w[0][length] = (uint16_t)a;
        w[1][length++] = (uint16_t)b;
    }
    void add(uint32_t a) { add(a, a); }
    void add32(uint32_t v) {
        add(v >> 16);
        add(v & 0xffff);
    }
    void fnop() {
        add(0xf280);
        add(0);
    }
    uint32_t here() const { return kCode + 2 * (uint32_t)length; }
};

bool check(const char* name, const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %llx, want %llx\n", name, what, got, want);
    return false;
}

bool checkExtended(const char* name, const char* what, Extended got, Extended want) {
    if (got.signExp == want.signExp && got.mant == want.mant) return true;
    if (++failures <= 60) {
        printf("  %s: %s: got %04x.%016llx, want %04x.%016llx\n", name, what, got.signExp, (unsigned long long)got.mant,
               want.signExp, (unsigned long long)want.mant);
    }
    return false;
}

// Compared results of INEX alone: of unimplemented instructions and packed operands, of other unsupported operands
unsigned long inexactResults[2];

// What the user's handler finds in the state frame. word: the command word on the MC68881, word040: on the MC68040
void checkOperand(const char* name, const Event& a, const Event& b, uint32_t word, uint32_t word040) {
    if (b.vector == 54 || b.vector == 52 || b.vector == 50) { // UM Table 9-16; UM881 6-7, 6-8, 6-14
        const bool packed = word >> 10 == 0x13 || word >> 10 == 0x17; // or FMOVECR
        if (!packed) checkExtended(name, "operand in the state frame", a.operand, b.operand);
        return;
    }
    // UM881 6-10, 6-13: rounded to extended precision, with a wrapped exponent for an FP register, or 0 if it does not
    // fit. The MC68040 has the lower 15 bits of the exponent; after OVFL the mantissa is rounded to the precision
    // of the instruction, and after UNFL not at all
    const bool memory = word >> 13 == 3;
    if (b.vector == 49) {
        // The MC68881 has nothing defined for INEX alone (UM881 6-16). Of an instruction that the package has executed,
        // also for an unsupported operand, it gives the rounded result (choice)
        const int n = word >> 7 & 7;
        if (a.software && !memory && !(b.fpsr & 0x1800)) {
            inexactResults[fpsoftware::Package::native((uint16_t)word) && word >> 10 != 0x13]++;
            checkExtended(name, "result in the state frame", a.operand, a.fp[n]);
        }
        return;
    }
    if (b.vector != 53 && b.vector != 51) return;
    int want = b.operand.signExp & 0x7fff;
    if (!memory && !want) return;
    if (!memory) want = (want + (b.vector == 53 ? 0x6000 : -0x6000)) & 0x7fff;
    const int got = a.operand.signExp & 0x7fff;
    const uint64_t top = (uint64_t)1 << 63;
    const uint64_t x = a.operand.mant, y = b.operand.mant;
    // The distance, also over the end of the mantissa. Only the number in the register of an FMOVE to memory can be
    // denormalized, and then both have the same
    uint64_t distance = ~(uint64_t)0;
    if (!(x >> 63) || !(y >> 63)) distance = got == want && x == y ? 0 : distance;
    else if (got == want) distance = x > y ? x - y : y - x;
    else if (got == ((want + 1) & 0x7fff)) distance = (x - top) + (0 - y);
    else if (want == ((got + 1) & 0x7fff)) distance = (y - top) + (0 - x);
    const uint32_t format = word >> 10 & 7, op = word040 & 0x7f;
    const uint32_t precision = memory ? (format == 1 ? 1 : format == 5 ? 2 : 0)
                             : op >= 0x40 ? (op & 4 ? 2 : 1)
                             : op == 0x24 || op == 0x27 ? 1 // FSGLDIV, FSGLMUL
                             : a.fpcr >> 6 & 3;
    const bool rounded = b.vector == 53 || memory; // one of the two is rounded to the precision
    const uint64_t allowed = !rounded || !precision ? 1 : (uint64_t)1 << (precision == 1 ? 40 : 11);
    const bool ok = (a.operand.signExp & 0x8000) == (b.operand.signExp & 0x8000) && distance <= allowed;
    if (!ok) checkExtended(name, "intermediate result in the state frame", a.operand,
                           Extended{(uint16_t)((b.operand.signExp & 0x8000) | want), y});
}

// Runs both and compares. The program must end with finish()
bool runBoth(const char* name, const Program& p, uint16_t sr, fpu_cases::Generator* interrupts) {
    const int before = failures;
    for (int i = 0; i < p.length; i++) {
        soft.ram.put(kCode + 2 * (uint32_t)i, 2, p.w[0][i]);
        reference.ram.put(kCode + 2 * (uint32_t)i, 2, p.w[1][i]);
    }
    const uint32_t end = p.here();
    soft.run(sr, end, interrupts);
    reference.run(sr, end, nullptr);
    check(name, "68881: end of the program", (unsigned)reference.stop, 0);
    check(name, "end of the program", (unsigned)soft.stop, 0);
    if (soft.stop || reference.stop) return false;
    const int events = soft.eventCount < reference.eventCount ? soft.eventCount : reference.eventCount;
    for (int i = 0; i < events && failures == before; i++) {
        const Event &a = soft.events[i], &b = reference.events[i];
        char what[80];
        snprintf(what, sizeof what, "%s, exception %d (vector %d)", name, i, b.vector);
        check(what, "vector", (unsigned)a.vector, (unsigned)b.vector);
        check(what, "PC", a.pc, b.pc);
        check(what, "SR", a.sr, b.sr);
        check(what, "FPCR", a.fpcr, b.fpcr);
        // A trace handler of the MC68040 can come before the end of an instruction whose exception is pending: then the
        // condition codes and EXC are not final, and bits of the accrued byte can still come
        if (a.unfinished) {
            check(what, "quotient byte", a.fpsr & 0xff0000, b.fpsr & 0xff0000);
            check(what, "accrued bits that are too many", a.fpsr & ~b.fpsr & 0xff, 0);
        } else {
            check(what, "FPSR", a.fpsr, b.fpsr);
        }
        // The MC68881 asks for the address of an instruction only if exceptions are enabled (UM881 7-6), the MC68040
        // always keeps it (UM 9-6). So FPIAR is only the same after an exception
        if (b.vector < 48) check(what, "address in the frame $2", a.address, b.address);
        else check(what, "FPIAR", a.fpiar, b.fpiar);
        check(what, "USP", a.usp, b.usp);
        check(what, "SSP before the exception", a.ssp, b.ssp);
        for (int n = 0; n < 15; n++) check(what, n < 8 ? "Dn" : "An", a.integers[n], b.integers[n]);
        for (int n = 0; n < 8; n++) {
            if (!a.unfinished || n != a.destination) checkExtended(what, "FPn", a.fp[n], b.fp[n]);
        }
        checkOperand(what, a, b, reference.ram.get(b.fpiar + 2, 2), soft.ram.get(a.fpiar + 2, 2));
    }
    if (failures == before) {
        check(name, "number of exceptions", (unsigned)soft.eventCount, (unsigned)reference.eventCount);
    }
    m68k::Registers a, b;
    soft.cpu.getRegisters(a);
    reference.cpu.getRegisters(b);
    for (int n = 0; n < 8; n++) check(name, "Dn", a.d[n], b.d[n]);
    for (int n = 0; n < 7; n++) check(name, "An", a.a[n], b.a[n]);
    check(name, "USP", a.usp, b.usp);
    check(name, "SSP", a.ssp, b.ssp);
    check(name, "SR", a.sr, b.sr);
    for (uint32_t at = a.ssp; at < 0x8000 && failures == before; at += 2) {
        char what[40];
        snprintf(what, sizeof what, "memory at %x", (unsigned)at);
        // The byte that -(A7) leaves out for an operand of one byte is not written
        const uint32_t mask = p.padded && at == a.ssp ? 0xff00 : 0xffff;
        check(name, what, soft.ram.get(at, 2) & mask, reference.ram.get(at, 2) & mask);
    }
    return failures == before;
}

// The registers into memory at the end
void finish(Program& p) {
    p.fnop();
    p.add(0xf239); // FMOVEM.X FP0-FP7,kResults
    p.add(0xf0ff);
    p.add32(kResults);
    p.add(0xf239); // FMOVEM.L FPCR/FPSR,kResults + 96
    p.add(0xb800);
    p.add32(kResults + 96);
}

void print(const Program& p, uint16_t sr) {
    if (failures > 60) return;
    printf("  SR %04x, program:", sr);
    for (int i = 0; i < p.length; i++) {
        if (p.w[0][i] == p.w[1][i]) printf(" %04x", p.w[0][i]);
        else printf(" %04x/%04x", p.w[0][i], p.w[1][i]);
    }
    printf("\n");
}

// --- Literal cases

void both(uint32_t a, int size, uint32_t v) {
    soft.ram.put(a, size, v);
    reference.ram.put(a, size, v);
}
void bothExtended(uint32_t a, Extended x) {
    fpsoftware::writeExtended(soft.ram, a, x);
    fpsoftware::writeExtended(reference.ram, a, x);
}

const uint64_t kTop = 0x8000000000000000ULL;
const uint32_t kStored = kData + 0x100;

struct Literal {
    const char* name;
    uint32_t mode;       // of FPCR
    Extended fp0, fp1;
    uint16_t words[8];
    int length;
    enum { kFp0, kMemory, kD0 } where;
    uint32_t want[3];    // the result
    uint32_t fpsr;
    int vector;          // with all exceptions enabled
    uint16_t plain;      // command word on the MC68881 with `precision` in FPCR, or 0 for the same one
    uint32_t precision;
};
#define TO_MEMORY 0xf239 // FMOVE.x FP0,kStored
#define STORED 0, 0x6100
const Literal kLiterals[] = {
    // Unimplemented instructions (PRM section 5)
    {"FSIN 0", 0, {0, 0}, {0, 0}, {0xf200, 0x040e}, 2, Literal::kFp0, {0, 0, 0}, 0x04000000, 0, 0, 0},
    {"FINT 2.5", 0, {0, 0}, {0x4000, 0xa000000000000000ULL}, {0xf200, 0x0401}, 2,
     Literal::kFp0, {0x40000000, 0x80000000, 0}, 0x00000208, 49, 0, 0},
    {"FINTRZ -2.5, to +infinity", 0x30, {0, 0}, {0xc000, 0xa000000000000000ULL}, {0xf200, 0x0403}, 2,
     Literal::kFp0, {0xc0000000, 0x80000000, 0}, 0x08000208, 49, 0, 0},
    {"FGETEXP 8", 0, {0, 0}, {0x4002, kTop}, {0xf200, 0x041e}, 2,
     Literal::kFp0, {0x40000000, 0xc0000000, 0}, 0, 0, 0, 0},
    {"FSCALE 1 by 3", 0, {0x3fff, kTop}, {0x4000, 0xc000000000000000ULL}, {0xf200, 0x0426}, 2,
     Literal::kFp0, {0x40020000, 0x80000000, 0}, 0, 0, 0, 0},
    {"FACOS 2", 0, {0, 0}, {0x4000, kTop}, {0xf200, 0x041c}, 2,
     Literal::kFp0, {0x7fff0000, 0xffffffff, 0xffffffff}, 0x01002080, 52, 0, 0},
    {"FLOGN 0", 0, {0, 0}, {0, 0}, {0xf200, 0x0414}, 2, Literal::kFp0, {0xffff0000, 0, 0}, 0x0a000410, 50, 0, 0},
    {"FMOVECR 10^0", 0, {0, 0}, {0, 0}, {0xf200, 0x5c32}, 2, Literal::kFp0, {0x3fff0000, 0x80000000, 0}, 0, 0, 0, 0},
    // Unsupported operands
    {"FADD.P 1.5 to 1", 0, {0x3fff, kTop}, {0, 0}, {0xf23c, 0x4c22, 0, 1, 0x5000, 0, 0, 0}, 8,
     Literal::kFp0, {0x40000000, 0xa0000000, 0}, 0, 0, 0, 0},
    {"FADD, denormalized", 0, {0, 0x4000000000000000ULL}, {0, 0x4000000000000000ULL}, {0xf200, 0x0422}, 2,
     Literal::kFp0, {0, 0x80000000, 0}, 0, 0, 0, 0},
    {"FMOVE.S 2^-149", 0, {0, 0}, {0, 0}, {0xf23c, 0x4400, 0, 1}, 4,
     Literal::kFp0, {0x3f6a0000, 0x80000000, 0}, 0, 0, 0, 0},
    {"FMOVE.D -2^-1074", 0, {0, 0}, {0, 0}, {0xf23c, 0x5400, 0x8000, 0, 0, 1}, 6,
     Literal::kFp0, {0xbbcd0000, 0x80000000, 0}, 0x08000000, 0, 0, 0},
    // Overflow (UM Table 9-12) and underflow (UM 9-34, Table 9-13)
    {"FMUL, overflow", 0, {0x7ffe, kTop}, {0x4000, kTop}, {0xf200, 0x0423}, 2,
     Literal::kFp0, {0x7fff0000, 0, 0}, 0x02001048, 53, 0, 0},
    {"FMUL, overflow to zero", 0x10, {0xfffe, kTop}, {0x4000, kTop}, {0xf200, 0x0423}, 2,
     Literal::kFp0, {0xfffe0000, 0xffffffff, 0xffffffff}, 0x08001048, 53, 0, 0},
    {"FSMOVE 2^128 to zero", 0x10, {0, 0}, {0x3fff + 128, kTop}, {0xf200, 0x0440}, 2,
     Literal::kFp0, {0x407e0000, 0xffffff00, 0}, 0x00001048, 53, 0x0400, 0x40},
    {"FDADD, overflow to +infinity", 0x30, {0x3fff + 1023, kTop}, {0x3fff + 1023, kTop}, {0xf200, 0x0466}, 2,
     Literal::kFp0, {0x7fff0000, 0, 0}, 0x02001048, 53, 0x0422, 0x80},
    {"FMUL, exact underflow", 0, {0, kTop}, {0x3ffe, kTop}, {0xf200, 0x0423}, 2,
     Literal::kFp0, {0, 0x40000000, 0}, 0x00000800, 51, 0, 0},
    {"FSDIV, 2^-150", 0, {0x3fff - 126, kTop}, {0x3fff + 24, kTop}, {0xf200, 0x0460}, 2,
     Literal::kFp0, {0, 0, 0}, 0x04000a28, 51, 0x0420, 0x40},
    {"FSDIV, 2^-150 to +infinity", 0x30, {0x3fff - 126, kTop}, {0x3fff + 24, kTop}, {0xf200, 0x0460}, 2,
     Literal::kFp0, {0x3f6a0000, 0x80000000, 0}, 0x00000a28, 51, 0x0420, 0x40},
    // FMOVE to memory and to a data register (UM 9-28, 9-30, 9-31)
    {"FMOVE.B -128", 0, {0xc006, kTop}, {0, 0}, {0xf200, 0x7800}, 2, Literal::kD0, {0x12345680, 0, 0}, 0, 0, 0, 0},
    {"FMOVE.W 40000", 0, {0x400e, 0x9c40000000000000ULL}, {0, 0}, {0xf200, 0x7000}, 2,
     Literal::kD0, {0x12347fff, 0, 0}, 0x00002080, 52, 0, 0},
    {"FMOVE.L, signaling NAN", 0, {0x7fff, 0x8123456789abcdefULL}, {0, 0}, {TO_MEMORY, 0x6000, STORED}, 4,
     Literal::kMemory, {0xc1234567, 0, 0}, 0x00004080, 54, 0, 0},
    {"FMOVE.W -infinity", 0, {0xffff, 0}, {0, 0}, {TO_MEMORY, 0x7000, STORED}, 4,
     Literal::kMemory, {0x80000000, 0, 0}, 0x00002080, 52, 0, 0},
    {"FMOVE.S 2^-130", 0, {0x3fff - 130, kTop}, {0, 0}, {TO_MEMORY, 0x6400, STORED}, 4,
     Literal::kMemory, {0x00080000, 0, 0}, 0x00000800, 51, 0, 0},
    {"FMOVE.S 2^128", 0, {0x3fff + 128, kTop}, {0, 0}, {TO_MEMORY, 0x6400, STORED}, 4,
     Literal::kMemory, {0x7f800000, 0, 0}, 0x00001048, 53, 0, 0},
    {"FMOVE.D 2^1024 to zero", 0x10, {0x3fff + 1024, kTop}, {0, 0}, {TO_MEMORY, 0x7400, STORED}, 4,
     Literal::kMemory, {0x7fefffff, 0xffffffff, 0}, 0x00001048, 53, 0, 0},
    {"FMOVE.P 1.5{#17}", 0, {0x3fff, 0xc000000000000000ULL}, {0, 0}, {TO_MEMORY, 0x6c11, STORED}, 4,
     Literal::kMemory, {0x00000001, 0x50000000, 0}, 0, 0, 0, 0},
};
#undef TO_MEMORY
#undef STORED

void testLiterals() {
    static_assert(kStored == 0x6100, "the address in the instructions");
    for (const Literal& c : kLiterals) {
        for (int enabled = 0; enabled < 2; enabled++) {
            cases++;
            for (uint32_t a = 0x4000; a < 0x8000; a += 4) both(a, 4, 0);
            bothExtended(kData, c.fp0);
            bothExtended(kData + 12, c.fp1);
            Program p;
            p.add(0x203c); // MOVE.L #$12345678,D0
            p.add32(0x12345678);
            p.add(0xf239); // FMOVEM.X kData,FP0/FP1
            p.add(0xd0c0);
            p.add32(kData);
            const uint32_t fpcr = c.mode | (enabled ? 0xff00 : 0);
            p.add(0xf23c); // FMOVE.L #<data>,FPCR
            p.add(0x9000);
            p.add(0);
            p.add(fpcr, fpcr | c.precision);
            const uint32_t at = p.here();
            for (int i = 0; i < c.length; i++) p.add(c.words[i], i == 1 && c.plain ? c.plain : c.words[i]);
            const uint32_t next = p.here();
            finish(p);
            char name[80];
            snprintf(name, sizeof name, "%s%s", c.name, enabled ? ", exceptions enabled" : "");
            Machine* const machines[] = {&soft, &reference};
            for (int i = 0; i < p.length; i++) {
                for (int m = 0; m < 2; m++) machines[m]->ram.put(kCode + 2 * (uint32_t)i, 2, p.w[m][i]);
            }
            for (Machine* m : machines) {
                char what[100];
                snprintf(what, sizeof what, "%s%s", m == &soft ? "" : "68881: ", name);
                m->run(0, p.here(), nullptr);
                check(what, "end of the program", (unsigned)m->stop, 0);
                check(what, "number of exceptions", (unsigned)m->eventCount, enabled && c.vector ? 1 : 0);
                if (enabled && c.vector && m->eventCount == 1) {
                    const Event& e = m->events[0];
                    check(what, "vector", (unsigned)e.vector, (unsigned)c.vector);
                    check(what, "stacked PC", e.pc, next); // of the FNOP
                    check(what, "FPIAR", e.fpiar, at);
                    check(what, "EXC and AEXC", e.fpsr & 0xffff, c.fpsr & 0xffff);
                    if (m == &soft && c.vector == 49) { // only emulated instructions; FPTEMP is a choice of the package
                        const fpu_cases::Words w = fpu_cases::wordsOf(e.operand);
                        for (int i = 0; i < 3; i++) check(what, "FPTEMP", w.w[i], c.want[i]);
                    }
                }
                // An enabled SNAN, OPERR or DZ leaves an FP register and the condition codes alone (UM881 6-7, 6-8,
                // 6-14)
                const bool kept = enabled && c.where == Literal::kFp0 && c.vector >= 50 && c.vector != 51 &&
                                  c.vector != 53;
                const fpu_cases::Words before = fpu_cases::wordsOf(c.fp0);
                m68k::Registers r;
                m->cpu.getRegisters(r);
                const uint32_t from = c.where == Literal::kFp0 ? kResults : kStored;
                for (int i = 0; i < (c.where == Literal::kD0 ? 1 : 3); i++) {
                    const uint32_t got = c.where == Literal::kD0 ? r.d[0] : m->ram.get(from + 4 * (uint32_t)i, 4);
                    check(what, "result", got, kept ? before.w[i] : c.want[i]);
                }
                check(what, "FPSR", m->ram.get(kResults + 100, 4), kept ? c.fpsr & 0xffff : c.fpsr);
            }
        }
    }
}

// FMOVE.B of a number that rounds to -128 is no operand error, but inexact (UM 9-30)
void testRoundedMinimum() {
    static const struct {
        uint32_t enable;
        int vector;
    } kCases[] = {{0, 0}, {0x2000, 0}, {0x0200, 49}, {0x2200, 49}};
    for (const auto& c : kCases) {
        cases++;
        for (uint32_t a = 0x4000; a < 0x8000; a += 4) both(a, 4, 0);
        bothExtended(kData, Extended{0xc006, 0x8040000000000000ULL}); // -128.25
        Program p;
        p.add(0xf239); // FMOVEM.X kData,FP0
        p.add(0xd080);
        p.add32(kData);
        p.add(0xf23c); // FMOVE.L #<data>,FPCR
        p.add(0x9000);
        p.add32(c.enable);
        p.add(0xf200); // FMOVE.B FP0,D0
        p.add(0x7800);
        finish(p);
        char name[40];
        snprintf(name, sizeof name, "FMOVE.B -128.25, ENABLE %02x", (unsigned)c.enable >> 8);
        runBoth(name, p, 0, nullptr);
        m68k::Registers r;
        soft.cpu.getRegisters(r);
        check(name, "D0", r.d[0] & 0xff, 0x80);
        check(name, "FPSR", soft.ram.get(kResults + 100, 4), 0x208);
        check(name, "number of exceptions", (unsigned)soft.eventCount, c.vector ? 1 : 0);
        if (soft.eventCount) check(name, "vector", (unsigned)soft.events[0].vector, (unsigned)c.vector);
    }
}

// --- Random programs

class Writer {
public:
    Writer(Program& p, fpu_cases::Generator& g) : p_(p), g_(g) {}

    void fill() { // the memory for operands, for both
        for (uint32_t a = kData; a < kDataEnd; a += 16) {
            uint32_t d[4];
            operand((int)g_.below(8), d);
            d[3] = (uint32_t)g_.random();
            for (uint32_t i = 0; i < 4; i++) both(a + 4 * i, 4, d[i]);
        }
        for (uint32_t a = 0x4000; a < kData; a += 4) both(a, 4, 0);
        for (uint32_t a = kResults; a < 0x8000; a += 4) both(a, 4, 0);
        for (uint32_t i = 0; i < 8; i++) { // FP0 to FP7
            const fpu_cases::Words w = fpu_cases::wordsOf(g_.below(3) ? moderate() : g_.operand());
            for (uint32_t j = 0; j < 3; j++) both(kData + 12 * i + 4 * j, 4, w.w[j]);
        }
    }
    void start(bool exceptions) {
        exceptions_ = exceptions;
        for (uint32_t i = 0; i < 6; i++) {
            p_.add(0x203c | i << 9); // MOVE.L #<data>,Dn
            p_.add32(g_.below(2) ? g_.below(40) - 20 : (uint32_t)g_.random());
        }
        p_.add(0xf239); // FMOVEM.X kData,FP0-FP7
        p_.add(0xd0ff);
        p_.add32(kData);
        control();
    }
    void instruction(bool traced) {
        switch (g_.below(16)) {
        case 0: control(); break;
        case 1: constant(); break;
        case 2: condition(traced); break;
        case 3: move(); break;
        case 4: case 5: case 6: case 7: case 8: store(); break;
        case 9:
            arithmetic(true, traced);
            break;
        default: arithmetic(false, traced); break;
        }
    }

private:
    Program& p_;
    fpu_cases::Generator& g_;
    bool exceptions_ = false;
    int pushed_ = -1; // format of an operand on the stack

    Extended moderate() { return g_.number(0x3fff - 12 + (int)g_.below(24)); }

    void operand(int format, uint32_t d[3]) {
        using namespace model040;
        const Extended x = g_.below(2) ? moderate() : g_.operand();
        g_.memory(format, x, d);
        if (format == kP || format == kPd) {
            // Digits in most cases: signs, exponent, 17 digits
            const uint32_t how = g_.below(8);
            if (how < 7) {
                for (int i = 0; i < 3; i++) {
                    uint32_t v = 0;
                    for (int j = 0; j < 8; j++) v = v << 4 | (g_.below(3) ? g_.below(10) : 0);
                    d[i] = v;
                }
                const uint32_t exponent = g_.below(3) ? g_.below(3) << 20 : d[1] >> 4 & 0x0fff0000;
                d[0] = (d[0] & 0x000f000f) | g_.below(4) << 30 | exponent;
                if (how == 0) d[0] |= 0x7fff0000;
            }
        } else if (g_.below(2) && (format == kS || format == kD)) { // near 1
            if (format == kS) d[0] = (d[0] & 0x807fffff) | (0x7f - 8 + g_.below(16)) << 23;
            else d[0] = (d[0] & 0x800fffff) | (0x3ff - 8 + g_.below(16)) << 20;
        } else if (g_.below(2) && format < kPd && format != kX) {
            d[0] = g_.below(2) ? d[0] >> 26 : ~(d[0] >> 26);
        }
    }

    // The mode bits of the operation word; `extension` gets the words after the command word
    struct Ea {
        uint32_t mode;
        uint32_t words[6];
        int count;
    };
    Ea ea(int format, bool out) {
        static const int kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};
        const int size = kSizes[format];
        const uint32_t at = kData + 16 * g_.below((kDataEnd - kData) / 16);
        const uint32_t n = g_.below(6);
        Ea e = {0, {0, 0, 0, 0, 0, 0}, 0};
        const uint32_t kind = g_.below(12);
        switch (kind) {
        case 0:
        case 1:
            if (size > 4) break;
            e.mode = g_.below(8);
            return e;
        case 2: // the stack, one operand at a time
            if (out && pushed_ < 0) {
                pushed_ = format;
                p_.padded = size == 1;
                e.mode = 0x27;
                return e;
            }
            if (!out && pushed_ == format) {
                pushed_ = -1;
                p_.padded = false;
                e.mode = 0x1f;
                return e;
            }
            break;
        case 3:
            if (out) break;
            e.mode = 0x3c;
            {
                uint32_t d[3];
                operand(format, d);
                if (size == 1) d[0] >>= 8;
                e.count = (size + 1) / 2;
                for (int i = 0; i < e.count; i++) e.words[i] = d[i / 2] >> (i & 1 ? 0 : 16) & 0xffff;
            }
            return e;
        case 4: // absolute, short
            e = Ea{0x38, {at, 0, 0, 0, 0, 0}, 1};
            return e;
        case 5: // long
            e = Ea{0x39, {at >> 16, at & 0xffff, 0, 0, 0, 0}, 2};
            return e;
        case 6: // (d16,An)
            pointer(n, at - 0x123);
            e = Ea{0x28 | n, {0x123, 0, 0, 0, 0, 0}, 1};
            return e;
        case 7: // ([d16,An],d16): the pointer is in the stack area of the user
            pointer(n, 0x5500 - 6);
            p_.add(0x23fc); // MOVE.L #<data>,$5500
            p_.add32(at - 0x10);
            p_.add32(0x5500);
            e = Ea{0x30 | n, {0x0162, 6, 0x10, 0, 0, 0}, 3};
            return e;
        case 8:
            pointer(n, at + (uint32_t)size);
            e.mode = 0x20 | n;
            return e;
        case 9:
            pointer(n, at);
            e.mode = 0x18 | n;
            return e;
        default: break;
        }
        pointer(n, at);
        e.mode = 0x10 | n;
        return e;
    }
    void pointer(uint32_t n, uint32_t at) {
        p_.add(0x207c | n << 9); // MOVEA.L #<data>,An
        p_.add32(at);
    }

    void setControl(uint32_t value) {
        // The MC68881 does not report an exception before this, the MC68040 does (docs/fpu.md)
        p_.fnop();
        p_.add(0xf23c); // FMOVE.L #<data>,FPCR
        p_.add(0x9000);
        p_.add32(value);
        p_.fpcr = value;
    }
    void control() {
        // One call of the generator in each expression, so that all compilers make the same programs
        uint32_t v = g_.below(4) << 4;
        v |= (g_.below(2) ? 0 : g_.below(3)) << 6;
        if (exceptions_ && g_.below(4)) {
            const uint32_t mask = g_.below(2) ? 0xff00 : 0x0f00;
            v |= (uint32_t)(g_.random() >> 32) & mask;
        }
        setControl(v);
    }
    void constant() {
        static const uint32_t kOffsets[] = {0, 0xb, 0xc, 0xd, 0xe, 0xf, 0x30, 0x31, 0x32, 0x33, 0x36, 0x3b, 0x3f, 0x04};
        p_.add(0xf200);
        const uint32_t n = g_.below(8);
        p_.add(0x5c00 | n << 7 | kOffsets[g_.below(14)]);
    }
    void condition(bool traced) {
        const uint32_t predicate = g_.below(32);
        const uint32_t kind = g_.below(traced ? 4 : 5);
        if (kind == 0) { // FScc Dn
            p_.add(0xf240 | g_.below(6));
            p_.add(predicate);
        } else if (kind == 1) { // FBcc over an ADDQ
            p_.add(0xf280 | predicate);
            p_.add(4);
            p_.add(0x5281);
        } else if (kind == 2) { // FDBcc over an ADDQ
            p_.add(0xf248 | g_.below(6));
            p_.add(predicate);
            p_.add(4);
            p_.add(0x5281);
        } else if (kind == 4) { // FTRAPcc.W. With trace the MC68040 leaves the trace to the handler (UM 8-20)
            p_.add(0xf27a);
            p_.add(predicate);
            p_.add(0x1234);
        } else {
            const Ea e = ea(model040::kB, true);
            p_.add(0xf240 | e.mode);
            p_.add(predicate);
            words(e);
        }
    }
    void move() {
        p_.fnop();
        const uint32_t at = kData + 16 * g_.below((kDataEnd - kData) / 16 - 6);
        switch (g_.below(3)) {
        case 0: // FMOVE.L FPSR,Dn
            p_.add(0xf200 | g_.below(6));
            p_.add(0xa800);
            break;
        case 1: // FMOVEM.X to and from memory
            p_.add(0xf239);
            p_.add(0xf000 | g_.below(256));
            p_.add32(at);
            break;
        default:
            p_.add(0xf239);
            p_.add(0xd000 | 1u << g_.below(8));
            p_.add32(at);
            break;
        }
    }
    void words(const Ea& e) {
        for (int i = 0; i < e.count; i++) p_.add(e.words[i]);
    }
    void store() {
        const uint32_t format = g_.below(8), n = g_.below(8);
        uint32_t factor = 0;
        if (format == 3) factor = g_.below(4) ? g_.below(18) : g_.below(128);
        if (format == 7) factor = g_.below(6) << 4;
        const Ea e = ea((int)format, true);
        p_.add(0xf200 | e.mode);
        p_.add(0x6000 | format << 10 | n << 7 | factor);
        words(e);
    }
    void arithmetic(bool forced, bool traced) {
        static const uint8_t kCodes[] = {
            0x00, 0x01, 0x02, 0x03, 0x04, 0x06, 0x08, 0x09, 0x0a, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x14, 0x15,
            0x16, 0x18, 0x19, 0x1a, 0x1c, 0x1d, 0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x38,
            0x3a, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x00, 0x00,
            0x04, 0x18, 0x1a, 0x20, 0x20, 0x22, 0x22, 0x23, 0x23, 0x24, 0x27, 0x28,
            0x28, 0x38, 0x3a, 0x23, 0x23, 0x20, 0x22};
        static const uint8_t kForced[][3] = { // PRM section 5: the code, that of the MC68881, the precision
            {0x40, 0x00, 1}, {0x41, 0x04, 1}, {0x44, 0x00, 2}, {0x45, 0x04, 2}, {0x58, 0x18, 1}, {0x5a, 0x1a, 1},
            {0x5c, 0x18, 2}, {0x5e, 0x1a, 2}, {0x60, 0x20, 1}, {0x62, 0x22, 1}, {0x63, 0x23, 1}, {0x64, 0x20, 2},
            {0x66, 0x22, 2}, {0x67, 0x23, 2}, {0x68, 0x28, 1}, {0x6c, 0x28, 2}};
        const uint8_t* f = kForced[g_.below(16)];
        const uint32_t n = g_.below(8), m = g_.below(8);
        uint32_t format = g_.below(7);
        const bool memory = g_.below(3) != 0;
        if (pushed_ >= 0 && pushed_ < 7 && g_.below(2)) format = (uint32_t)pushed_;
        // The MC68881 gets the precision in FPCR: for this instruction only, or on both chips, and then without more
        // instructions around it
        const bool lasting = forced && (traced || g_.below(3) == 0);
        if (lasting) setControl((p_.fpcr & ~0xc0u) | (uint32_t)f[2] << 6);
        const bool single = forced && !lasting;
        const Ea e = memory ? ea((int)format, false) : Ea{0, {0, 0, 0, 0, 0, 0}, 0};
        if (single) p_.fnop();
        if (single) precision((p_.fpcr & ~0xc0u) | (uint32_t)f[2] << 6);
        const uint32_t code = kCodes[g_.below(sizeof kCodes)];
        const uint32_t word = memory ? 0x4000 | format << 10 | n << 7 : m << 10 | n << 7;
        p_.add(0xf200 | e.mode);
        p_.add(word | (forced ? f[0] : code), word | (forced ? f[1] : code));
        words(e);
        if (single) precision(p_.fpcr);
    }
    void precision(uint32_t fpcr) { // only on the MC68881
        p_.add(0x4e71, 0xf23c);
        p_.add(0x4e71, 0x9000);
        p_.add(0x4e71, 0);
        p_.add(0x4e71, fpcr);
    }
};

void testRandom(uint32_t count) {
    fpu_cases::Generator g(20261224);
    fpu_cases::Generator interrupts(174);
    unsigned long events[256] = {0};
    int bad = 0;
    for (uint32_t n = 0; n < count && bad < 6; n++) {
        cases++;
        const bool traced = g.below(6) == 0;
        const uint16_t sr = (uint16_t)((traced ? 0x8000 : 0) | (g.below(4) ? 0 : 0x2000));
        Program p;
        Writer w(p, g);
        w.fill();
        w.start(g.below(3) != 0);
        const uint32_t length = 1 + g.below(16);
        for (uint32_t i = 0; i < length; i++) w.instruction(traced);
        finish(p);
        char name[40];
        snprintf(name, sizeof name, "program %u", (unsigned)n);
        if (!runBoth(name, p, sr, g.below(2) ? &interrupts : nullptr)) {
            print(p, sr);
            bad++;
        }
        for (int i = 0; i < reference.eventCount; i++) events[reference.events[i].vector & 255]++;
    }
    printf("  user's handlers:");
    for (int v = 0; v < 256; v++) {
        if (events[v]) printf(" %d: %lu", v, events[v]);
    }
    printf("\n  package:");
    for (int v = 0; v < 256; v++) {
        if (soft.package.handled[v]) printf(" %d: %lu", v, soft.package.handled[v]);
    }
    printf("; %lu to the user, %lu to trace; %lu changes of tasks\n", soft.package.passed, soft.package.traces,
           soft.tasks);
    check("package", "exceptions that no FP instruction causes", soft.package.unexpected, 0);
    // Every kind of work has to come up. The results alone do not tell if the MC68040 did not trap
    static const int kKinds[] = {11, 48, 51, 52, 53, 54, 55};
    for (int v : kKinds) {
        char what[40];
        snprintf(what, sizeof what, "vector %d came up", v);
        check("package", what, soft.package.handled[v] != 0, 1);
    }
    check("package", "OPERR of the largest negative integer came up", soft.package.notAnError != 0, 1);
    check("package", "INEX alone of an unimplemented instruction came up", inexactResults[0] != 0, 1);
    check("package", "INEX alone of an unsupported operand came up", inexactResults[1] != 0, 1);
}

} // namespace

int main(int argc, char**) {
    if (!soft.ready() || !reference.ready()) {
        printf("FAIL: a model is missing\n");
        return 1;
    }
    testLiterals();
    testRoundedMinimum();
    testRandom(argc > 1 ? 1000 : 15000);
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures ? 1 : 0;
}
