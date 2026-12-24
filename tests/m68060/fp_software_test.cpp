// Programs on the MC68060 with floating-point support software (M14.14): the package in fp_software.h finishes what the
// hardware leaves to software. fp_software_programs.h has the programs, and the MC68020 with an MC68881 to compare.
//
// UM: M68060 User's Manual, PRM: M68000 Family Programmer's Reference Manual.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"

#include "../fp_software_programs.h"
#include "fp_software.h"

namespace {

using namespace fpsoftware;
using software060::FpPackage;

class Soft : public Machine {
public:
    FpPackage package;
    unsigned long destinations[8] = {};        // addresses in frames $3 that were compared, by the mode
    mutable unsigned long inexactOperands = 0; // operands of INEX with OVFL or UNFL that were compared
    Soft() { ready_ = cpu.set68060(&unit_, &fpu_) && cpu.setModel(m68k::Model::M68060); }

    // UM 6-37. INEX alone has no operand; with OVFL or UNFL, which are not enabled then, it is theirs (6-34)
    void compareOperand(Comparison& c, const char* name, const Event& a, const Event& b) const override {
        if (b.vector < 49 || b.vector > 54) return;
        if (b.vector == 49 && !(b.fpsr & (kOvfl | kUnfl))) return;
        inexactOperands += b.vector == 49;
        c.checkExtended(name, "operand in the state frame", a.operand, b.operand);
    }

protected:
    void start() override {
        package.code.install(ram, kPackage);
        package.userVectors = kUserVectors;
        package.accruedUnknown = false;
    }
    // UM C-19: the package has nothing to do for DZ, except for a source operand that the core has right, and for BSUN
    bool needsSoftware(int vector) const override {
        return vector == 11 || vector == 60 || (vector >= 49 && vector <= 55 && vector != 50);
    }
    void runPackage(uint32_t sp) override {
        package.handle(ram, sp);
        if (package.accruedUnknown) unknownStatus = 0x20;
    }
    int longsOf(uint32_t) const override { return 3; } // UM 6-35
    uint32_t nullLongs() const override { return 3; }
    bool leave(Image&) override { return false; } // UM 6-37: it is quicker to discard the frame
    void describe(Image& i, Event& e) override {
        e.operand = Extended{(uint16_t)(i.state[0] >> 16), (uint64_t)i.state[1] << 32 | i.state[2]};
        const uint16_t word = (uint16_t)ram.get(i.fpiar + 2, 2);
        e.unfinished = i.vector == 9 && (i.state[0] & 0xff00) == 0xe000 &&
                       !FpPackage::missing((uint16_t)ram.get(i.fpiar, 2), word);
        e.destination = word >> 7 & 7;
        // UM Table 6-10, 8-20: the format $3 is for FMOVE to memory or a data register, with the address of the operand
        const bool out = i.vector >= 49 && word >> 13 == 3;
        e.wrongFrame = i.format != (i.vector < 48 ? 2 : out ? 3 : 0);
        uint32_t destination;
        if (out && destinationOf(i, word, destination)) {
            e.wrongFrame |= i.address != destination;
            destinations[ram.get(i.fpiar, 2) >> 3 & 7]++;
        } else if (out && (ram.get(i.fpiar, 2) & 0x38)) { // the address of a data register is undefined (UM 6-34)
            e.wrongFrame = true;
        }
    }

private:
    // The address of the operand of an FMOVE that is complete, from the registers after it. False: a data register, or
    // a mode that the programs do not have
    bool destinationOf(const Image& i, uint16_t word, uint32_t& address) const {
        static const uint32_t kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};
        const uint32_t op = ram.get(i.fpiar, 2), mode = op >> 3 & 7, n = op & 7;
        const uint32_t size = kSizes[word >> 10 & 7];
        const uint32_t an = n < 7 ? i.integers[8 + n] : i.sr & 0x2000 ? i.at + (i.format == 3 ? 12 : 8) : i.usp;
        switch (mode) {
        case 2: case 4: address = an; return true;
        case 3: address = an - (n == 7 && size == 1 ? 2 : size); return true;
        case 5: address = an + (uint32_t)(int32_t)(int16_t)ram.get(i.fpiar + 4, 2); return true;
        case 6: // ([d16,An],d16)
            if (ram.get(i.fpiar + 4, 2) != 0x0162) return false;
            address = ram.get(an + (uint32_t)(int32_t)(int16_t)ram.get(i.fpiar + 6, 2), 4) +
                      (uint32_t)(int32_t)(int16_t)ram.get(i.fpiar + 8, 2);
            return true;
        case 7:
            address = n ? ram.get(i.fpiar + 4, 4) : (uint32_t)(int32_t)(int16_t)ram.get(i.fpiar + 4, 2);
            return true;
        default: return false;
        }
    }

    m68k::M68060Unit unit_;
    m68k::M68060Fpu fpu_;
};

Soft soft;
Reference reference;

// What only the MC68060 leaves to software, with results from the manuals. Each program begins after a reset, with
// zeros in the memory for operands, except kData: 1.0, 2.0 and 3.0 in extended precision
struct Case {
    const char* name;
    uint16_t sr;
    uint16_t words[24];
    int length;
    uint32_t d0, d1;     // at the end
    int vector;          // the only exception that a handler gets, or 0
    int at;              // the word of the program to which its stacked PC points
    uint32_t result[3];  // at kData + $100 (memory), or FP0
    bool memory;
};
#define D0(n) 0x203c, (n) >> 16, (n) & 0xffff // MOVE.L #n,D0
const Case kCases[] = {
    // Nothing else has used the FPU, so its state is NULL (UM 6-36). The registers must have the values at the end
    {"FMOVEM.L #<data>,FPCR/FPIAR after a reset", 0, {0xf23c, 0x9400, 0, 0x30, 0x12, 0x3456, 0xf200, 0xb000,
     0xf201, 0xa400}, 10, 0x30, 0x123456, 0, 0, {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    // The list D0 = $05 is FP5 and FP7 (PRM 5-88)
    {"FMOVEM.X kData,D0", 0, {D0(5), 0xf238, 0xd800, 0x6000, 0xf200, 0x1400}, 8, 5, 0, 0, 0,
     {0x3fff0000, 0x80000000, 0}, false},
    // The list D0 = $05 is FP0 and FP2 (PRM 5-88); FP2 is above FP0
    {"FMOVEM.X D0,-(A0)", 0, {0xf238, 0xd0e0, 0x6000, D0(5), 0x207c, 0, 0x6118, 0xf220, 0xe800}, 11, 5, 0, 0, 0,
     {0x3fff0000, 0x80000000, 0}, true},
    {"FMOVEM.X D0,-(A0): FP2", 0, {0xf238, 0xd0e0, 0x6000, D0(5), 0x207c, 0, 0x610c, 0xf220, 0xe800}, 11, 5, 0, 0, 0,
     {0x40000000, 0xc0000000, 0}, true},
    {"FMOVE.X #1.5,FP0", 0, {0xf23c, 0x4800, 0x3fff, 0, 0xc000, 0, 0, 0}, 8, 0, 0, 0, 0, {0x3fff0000, 0xc0000000, 0},
     false},
    {"FMOVE.P #-25,FP0", 0, {0xf23c, 0x4c00, 0x8001, 2, 0x5000, 0, 0, 0}, 8, 0, 0, 0, 0, {0xc0030000, 0xc8000000, 0},
     false},
    // FScc, FDBcc and FTRAPcc after FTST of 0: EQ is true (PRM 5-34, 5-110, 5-145)
    {"FSEQ D0", 0, {0xf23c, 0x443a, 0, 0, 0xf240, 0x0001}, 6, 0xff, 0, 0, 0, {0x7fff0000, 0xffffffff, 0xffffffff},
     false},
    {"FSNE D0", 0, {D0(0x12345678), 0xf23c, 0x443a, 0, 0, 0xf240, 0x000e}, 9, 0x12345600, 0, 0, 0,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    {"FDBNE D0, four times", 0, {D0(0x00010003), 0xf23c, 0x443a, 0, 0, 0x5281, 0xf248, 0x000e, 0xfffa}, 11, 0x0001ffff,
     4, 0, 0, {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    {"FDBEQ D0", 0, {D0(3), 0xf23c, 0x443a, 0, 0, 0x5281, 0xf248, 0x0001, 0xfffa}, 11, 3, 1, 0, 0,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    {"FTRAPEQ.W", 0, {0xf23c, 0x443a, 0, 0, 0xf27a, 0x0001, 0x4afc}, 7, 0, 0, 7, 7,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    {"FTRAPNE.L", 0, {0xf23c, 0x443a, 0, 0, 0xf27b, 0x000e, 0x4afc, 0x4afc}, 8, 0, 0, 0, 0,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    // BSUN enabled, FTST of the NAN after a reset, FSGT D0 (UM 6-24, 6-25). The handler clears the NAN bit, and then
    // greater than is true
    {"FSGT D0, BSUN", 0, {0xf23c, 0x9000, 0, 0x8000, 0xf200, 0x003a, 0xf240, 0x0012}, 8, 0xff, 0, 48, 6,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    // INEX2 enabled, 1/3 (FP0 = 1, FP2 = 3) with the source in memory (UM C-19), reported by the FNOP
    {"FDIV.X kData + 24,FP0, INEX2", 0, {0xf238, 0xd0e0, 0x6000, 0xf23c, 0x9000, 0, 0x0200, 0xf238, 0x4820, 0x6018,
     0xf280, 0}, 12, 0, 0, 49, 10, {0x3ffd0000, 0xaaaaaaaa, 0xaaaaaaab}, false},
    {"FDIV.X FP2,FP0, INEX2", 0, {0xf238, 0xd0e0, 0x6000, 0xf23c, 0x9000, 0, 0x0200, 0xf200, 0x0820, 0xf280, 0}, 11, 0,
     0, 49, 9, {0x3ffd0000, 0xaaaaaaaa, 0xaaaaaaab}, false},
    // The exception of FLOGN waits for the FNOP (UM C-21)
    {"FLOGN.L #0, DZ", 0, {0xf23c, 0x9000, 0, 0x0400, 0xf23c, 0x4014, 0, 0, 0x7201, 0xf280, 0}, 11, 0, 1, 50, 9,
     {0x7fff0000, 0xffffffff, 0xffffffff}, false},
    // The packed string takes the user's handler at once (UM C-21): k-factor 18 (UM 6-27)
    {"FMOVE.P FP0,$6100{#18}, OPERR", 0, {0xf238, 0xd080, 0x6000, 0xf23c, 0x9000, 0, 0x2000, 0xf238, 0x6c12, 0x6100},
     10, 0, 0, 52, 10, {1, 0, 0}, true},
};
#undef D0

void testCases(Comparison& c) {
    for (const Case& t : kCases) {
        c.cases++;
        for (uint32_t a = 0x4000; a < 0x8000; a += 4) c.both(a, 4, 0);
        c.bothExtended(kData, Extended{0x3fff, kTop});
        c.bothExtended(kData + 12, Extended{0x4000, kTop});
        c.bothExtended(kData + 24, Extended{0x4000, 0xc000000000000000ULL});
        Program p;
        p.add(0x7000); // MOVEQ #0,D0; MOVEQ #0,D1
        p.add(0x7200);
        const uint32_t start = p.here();
        for (int i = 0; i < t.length; i++) p.add(t.words[i]);
        finish(p);
        c.load(p);
        Machine* const machines[] = {&soft, &reference};
        for (Machine* m : machines) {
            char what[100];
            snprintf(what, sizeof what, "%s%s", m == &soft ? "" : "68881: ", t.name);
            m->run(t.sr, p.here(), nullptr);
            c.check(what, "end of the program", (unsigned)m->stop, 0);
            m68k::Registers r;
            m->cpu.getRegisters(r);
            c.check(what, "D0", r.d[0], t.d0);
            c.check(what, "D1", r.d[1], t.d1);
            c.check(what, "number of exceptions", (unsigned)m->eventCount, t.vector ? 1 : 0);
            if (t.vector && m->eventCount == 1) {
                c.check(what, "vector", (unsigned)m->events[0].vector, (unsigned)t.vector);
                c.check(what, "stacked PC", m->events[0].pc, start + 2 * (uint32_t)t.at);
            }
            for (uint32_t i = 0; i < 3; i++) {
                c.check(what, "result", m->ram.get((t.memory ? kStored : kResults) + 4 * i, 4), t.result[i]);
            }
        }
    }
}

// FMUL with a normalized result and the exponent 0 (UM 6-31, C-17), exact and inexact: no exception for the user
void testFalseUnderflow(Comparison& c) {
    for (int inexact = 0; inexact < 2; inexact++) {
        for (int enabled = 0; enabled < 2; enabled++) {
            c.cases++;
            c.bothExtended(kData, Extended{1, inexact ? kTop | 1 : kTop});
            c.bothExtended(kData + 12, Extended{0x3ffe, inexact ? kTop | 1 : kTop});
            Program p;
            p.add(0xf238); // FMOVEM.X kData,FP0/FP1
            p.add(0xd0c0);
            p.add(kData);
            p.add(0xf23c); // FMOVE.L #<data>,FPCR: UNFL
            p.add(0x9000);
            p.add32(enabled ? 0x800 : 0);
            p.add(0xf200); // FMUL.X FP1,FP0
            p.add(0x0423);
            finish(p);
            c.load(p);
            const unsigned long before = soft.package.notUnderflow;
            soft.run(0, p.here(), nullptr);
            c.check("FMUL, false underflow", "end of the program", (unsigned)soft.stop, 0);
            c.check("FMUL, false underflow", "corrections", soft.package.notUnderflow - before, 1);
            c.check("FMUL, false underflow", "number of exceptions", (unsigned)soft.eventCount, 0);
            c.check("FMUL, false underflow", "exponent", soft.ram.get(kResults, 4), 0);
            c.check("FMUL, false underflow", "upper bits", soft.ram.get(kResults + 4, 4), 0x80000000);
            c.check("FMUL, false underflow", "lower bits", soft.ram.get(kResults + 8, 4), inexact ? 2 : 0);
            // The accrued UNFL bit is left out if the result is inexact (see fp_software.h)
            const uint32_t status = soft.ram.get(kResults + 100, 4);
            c.check("FMUL, false underflow", "FPSR", inexact ? status & ~0x20u : status, inexact ? 0x208 : 0);
        }
    }
}

// Vector 55, frame $0, for either operand (UM 6-21), and not for a register that the instruction does not read. The
// result alone would not show it
void testUnsupported(Comparison& c) {
    const Extended one = {0x3fff, kTop}, denormalized = {0, 1}, unnormalized = {0x3fff, 1};
    const struct {
        const char* name;
        Extended fp0, fp1;
        uint16_t words[6];
        int length;
        unsigned count;
    } cases[] = {
        {"FADD, normalized", one, one, {0xf200, 0x0422}, 2, 0},
        {"FADD, denormalized source", one, denormalized, {0xf200, 0x0422}, 2, 1},
        {"FADD, denormalized destination", denormalized, one, {0xf200, 0x0422}, 2, 1},
        {"FADD, unnormalized source", one, unnormalized, {0xf200, 0x0422}, 2, 1},
        {"FCMP, unnormalized destination", unnormalized, one, {0xf200, 0x0438}, 2, 1},
        {"FMOVE to a denormalized register", denormalized, one, {0xf200, 0x0400}, 2, 0},
        {"FADD.S #2^-149", one, one, {0xf23c, 0x4422, 0, 1}, 4, 1},
        {"FADD.D #2^-1074", one, one, {0xf23c, 0x5422, 0, 0, 0, 1}, 6, 1},
    };
    for (const auto& t : cases) {
        c.cases++;
        c.bothExtended(kData, t.fp0);
        c.bothExtended(kData + 12, t.fp1);
        Program p;
        p.add(0xf238); // FMOVEM.X kData,FP0/FP1
        p.add(0xd0c0);
        p.add(kData);
        for (int i = 0; i < t.length; i++) p.add(t.words[i]);
        finish(p);
        const unsigned long before = soft.package.handled[55][0];
        c.run(t.name, p, 0, nullptr);
        c.check(t.name, "exceptions of vector 55", soft.package.handled[55][0] - before, t.count);
    }
}

// Each kind of exception that the package gets, and each kind of instruction, came at least once
void testCoverage(Comparison& c) {
    static const int kKinds[][2] = {{11, 2}, {49, 0}, {49, 3}, {51, 0}, {51, 3}, {52, 0}, {52, 3}, {53, 0},
                                    {53, 3}, {54, 0}, {54, 3}, {55, 0}, {55, 2}, {55, 3}, {60, 0}};
    static const char* const kNames[] = {"operations", "FMOVECR", "FScc", "FDBcc", "FTRAPcc", "packed, in",
                                         "packed, out", "#<data>, X", "#<data>, P", "FMOVEM.L #<data>",
                                         "FMOVEM.X, list in Dn"};
    unsigned long all = 0, known = 0;
    printf("  package:");
    for (const int* k : kKinds) {
        const unsigned long n = soft.package.handled[k[0]][k[1]];
        printf(" %d/$%d: %lu", k[0], k[1], n);
        char what[60];
        snprintf(what, sizeof what, "vector %d with frame $%d came", k[0], k[1]);
        c.check("package", what, n != 0, 1);
        known += n;
    }
    for (int v = 0; v < 256; v++) {
        for (int f = 0; f < 4; f++) all += soft.package.handled[v][f];
    }
    c.check("package", "exceptions of another kind", all - known + soft.package.unexpected, 0);
    unsigned long addresses = 0;
    for (int mode = 2; mode < 8; mode++) {
        addresses += soft.destinations[mode];
        c.check("frames $3 to the user", "addresses compared in each mode", soft.destinations[mode] != 0, 1);
    }
    c.check("INEX with OVFL or UNFL", "operands compared", soft.inexactOperands != 0, 1);
    printf("\n  %lu addresses in frames $3, %lu operands of INEX with OVFL or UNFL", addresses,
           soft.inexactOperands);
    printf("\n  package:");
    for (int i = 0; i < FpPackage::kClasses; i++) {
        printf(" %s: %lu;", kNames[i], soft.package.instructions[i]);
        c.check("package came to", kNames[i], soft.package.instructions[i] != 0, 1);
    }
    printf(" %lu to the user, %lu to trace, %lu no underflow\n", soft.package.passed, soft.package.traces,
           soft.package.notUnderflow);
}

} // namespace

int main(int argc, char**) {
    if (!soft.ready() || !reference.ready()) {
        printf("FAIL: a model is missing\n");
        return 1;
    }
    Comparison c(soft, reference);
    // None: with INEX alone, the state frame of the 68060 has no operand (UM 6-34, 6-37)
    c.check("literals", "results in a state frame compared", testLiterals(c), 0);
    testRoundedMinimum(c);
    testCases(c);
    testFalseUnderflow(c);
    testUnsupported(c);
    testRandom(c, argc > 1 ? 1000 : 15000, true);
    testCoverage(c);
    printf("%s: %lu cases, %d failures\n", c.failures ? "FAIL" : "PASS", c.cases, c.failures);
    return c.failures ? 1 : 0;
}
