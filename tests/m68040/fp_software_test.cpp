// Programs on the MC68040 with floating-point support software (M13.16): the package in fp_software.h finishes what the
// hardware leaves to software. fp_software_programs.h has the programs, and the MC68020 with an MC68881 to compare.
//
// In the state frame, the operand is not compared if it is packed. If only INEX is reported, the result there is
// compared with the register, and only for what the package has calculated. The package gets one thing that no real
// handler has, Package::statusBefore.
//
// UM: M68040 User's Manual, UM881: MC68881/MC68882 User's Manual.
#include <stdio.h>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

#include "../fp_software_programs.h"
#include "fp_software.h"

namespace {

using namespace fpsoftware;
using software040::Package;
using software040::StateFrame;

// Compared results of INEX alone: of unimplemented instructions and packed operands, of other unsupported operands
unsigned long inexactResults[2];

class Soft : public Machine {
public:
    Package package;
    Soft() { ready_ = cpu.set68040(&unit_, &fpu_) && cpu.setModel(m68k::Model::M68040); }

    void compareOperand(Comparison& c, const char* name, const Event& a, const Event& b) const override {
        // The command word on the MC68881, and on the MC68040
        const uint32_t word = c.reference.ram.get(b.fpiar + 2, 2), word040 = ram.get(a.fpiar + 2, 2);
        if (b.vector == 54 || b.vector == 52 || b.vector == 50) { // UM Table 9-16; UM881 6-7, 6-8, 6-14
            const bool packed = word >> 10 == 0x13 || word >> 10 == 0x17; // or FMOVECR
            if (!packed) c.checkExtended(name, "operand in the state frame", a.operand, b.operand);
            return;
        }
        // UM881 6-10, 6-13: rounded to extended precision, with a wrapped exponent for an FP register, or 0 if it does
        // not fit. The MC68040 has the lower 15 bits of the exponent; after OVFL the mantissa is rounded to the
        // precision of the instruction, and after UNFL not at all
        const bool memory = word >> 13 == 3;
        if (b.vector == 49) {
            // The MC68881 has nothing defined for INEX alone (UM881 6-16). Of an instruction that the package has
            // executed, also for an unsupported operand, it gives the rounded result (choice)
            const int n = word >> 7 & 7;
            if (a.software && !memory && !(b.fpsr & 0x1800)) {
                inexactResults[Package::native((uint16_t)word) && word >> 10 != 0x13]++;
                c.checkExtended(name, "result in the state frame", a.operand, a.fp[n]);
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
        if (!ok) c.checkExtended(name, "intermediate result in the state frame", a.operand,
                               Extended{(uint16_t)((b.operand.signExp & 0x8000) | want), y});
    }

protected:
    void start() override {
        package.code.install(ram, kPackage);
        package.userVectors = kUserVectors;
    }
    // No work for the package in 49 and 50 (UM 9-36, 9-37)
    bool needsSoftware(int vector) const override {
        return vector == 11 || (vector >= 48 && vector <= 55 && vector != 49 && vector != 50);
    }
    // Only for instructions of the program itself: the handlers and the task code have no FMOVE to memory
    void beforeInstruction(uint32_t pc) override {
        if (ram.get(pc, 1) != 0xf2 || ram.get(pc + 2, 1) >> 5 != 3) return;
        m68k::M68040FpuRegisters f;
        fpu_.getRegisters(f);
        package.statusBefore = f.fpsr;
    }
    void runPackage(uint32_t sp) override { package.handle(ram, sp); }
    int longsOf(uint32_t format) const override { return software040::stateLongs(format >> 16); }
    bool leave(Image& i) override { // UM 9-33: clear E3, or discard the frame
        StateFrame f(i);
        if (i.stateLength != 25 || !f.e3()) return false;
        f.clearE3();
        return true;
    }
    void describe(Image& i, Event& e) override {
        if (i.vector >= 49 && i.vector <= 54) {
            e.software = package.software;
            package.software = false;
        }
        if (i.stateLength == 1) return;
        const StateFrame f(i);
        if (i.vector == 9) {
            const uint16_t word = f.cmdreg1b();
            e.unfinished = f.e3() || (f.e1() && word >> 13 != 3 && Package::native(word));
            e.destination = (f.e3() ? f.cmdreg3b() : word) >> 7 & 7;
        } else if (i.vector == 53 || i.vector == 51 || i.vector == 49) { // UM Table 9-16
            e.operand = f.e3() ? f.wbtemp() : f.fptemp();
        } else {
            e.operand = Package::source(f, (uint16_t)ram.get(i.fpiar + 2, 2));
        }
    }

private:
    m68k::M68040Unit unit_;
    m68k::M68040Fpu fpu_;
};

Soft soft;
Reference reference;

// Every kind of work has to come up. The results alone do not tell if the MC68040 did not trap
void testCoverage(Comparison& c) {
    printf("  package:");
    for (int v = 0; v < 256; v++) {
        if (soft.package.handled[v]) printf(" %d: %lu", v, soft.package.handled[v]);
    }
    printf("; %lu to the user, %lu to trace\n", soft.package.passed, soft.package.traces);
    c.check("package", "exceptions that no FP instruction causes", soft.package.unexpected, 0);
    static const int kKinds[] = {11, 48, 51, 52, 53, 54, 55};
    for (int v : kKinds) {
        char what[40];
        snprintf(what, sizeof what, "vector %d came up", v);
        c.check("package", what, soft.package.handled[v] != 0, 1);
    }
    c.check("package", "OPERR of the largest negative integer came up", soft.package.notAnError != 0, 1);
    c.check("package", "INEX alone of an unimplemented instruction came up", inexactResults[0] != 0, 1);
    c.check("package", "INEX alone of an unsupported operand came up", inexactResults[1] != 0, 1);
}

} // namespace

int main(int argc, char**) {
    if (!soft.ready() || !reference.ready()) {
        printf("FAIL: a model is missing\n");
        return 1;
    }
    Comparison c(soft, reference);
    c.check("literals", "results in a state frame compared", testLiterals(c) != 0, 1);
    testRoundedMinimum(c);
    testRandom(c, argc > 1 ? 1000 : 15000, false);
    testCoverage(c);
    printf("%s: %lu cases, %d failures\n", c.failures ? "FAIL" : "PASS", c.cases, c.failures);
    return c.failures ? 1 : 0;
}
