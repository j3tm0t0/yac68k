// Runs ftest from Motorola's M68060 Software Package on the MC68020 and the MC68030, those in the build, with the
// library's MC68881 and MC68882 in their CPU space (#89): the image ftest.sa, fetched by tests/itest/fetch.sh at a
// pinned commit and checksum (it is not part of this repository).
//
//   yac68k_ftest_runner FTEST_SA
//
// ftest checks FMUL, FABS, FADD, FDIV, FSIN, FTAN, FMOVECR, FScc, FDBcc, FTRAPcc, FMOVEM of both kinds, immediate,
// packed, denormalized and unnormalized operands, and the six arithmetic exceptions, enabled and not. After each
// instruction it compares D0-D7, A0-A6, the CCR, FP0-FP7, FPCR, FPSR and FPIAR with what Motorola expects. test.doc of
// the package describes the image; its source, ftest.s, is there "for documentation purposes". Nothing else of the
// package was read.
//
// No exception is taken. On an MC68881 the next arithmetic or conditional instruction reports it, but ftest goes on
// with FMOVEM, which never does (MC68881/MC68882 User's Manual 4-68), and disables the traps before the next one (6-33:
// FPCR counts at the time of the report). The exceptions, their frames, FSAVE and FRESTORE are in tests/m68020/, in
// fpu_test.cpp and fpu_context_test.cpp.
//
// The package completes the FPU of the MC68060, so in three points it expects something else than an MC68881 does or
// than this library chose (kDifferences and isAddress()). ftest leaves a group of tests at the first difference. So the
// runner looks at the two copies of the FPU registers before ftest compares them, checks that they differ in exactly
// these points, and makes them equal there. The image is not changed.
#include <initializer_list>

#include "package.h"
#include "yac68k/mc68881.h"

namespace {

const char EXPECTED[] = "Testing 68060 FPSP started:\n"
                        "\tUnimplemented <ea>...passed\n"
                        "\tUnimplemented data type/format...passed\n"
                        "\tNon-maskable overflow...passed\n"
                        "\tNon-maskable underflow...passed\n"
                        "Testing 68060 FPSP unimplemented instruction started:\n"
                        "\tUnimplemented FP instructions...passed\n"
                        "Testing 68060 FPSP exception enabled started:\n"
                        "\tEnabled SNAN...passed\n"
                        "\tEnabled OPERR...passed\n"
                        "\tEnabled overflow...passed\n"
                        "\tEnabled underflow...passed\n"
                        "\tEnabled DZ...passed\n"
                        "\tEnabled inexact...passed\n";

// ---- What may differ. Words of the registers: 0 to 23 are FP0 to FP7, then FPCR, FPSR and FPIAR

const int FPCR = 24, FPSR = 25, FPIAR = 26, WORDS = 27;

struct Difference {
    const char* group; // the last words of the line that is printed
    uint32_t test;     // number in the group
    int word;
    uint32_t theirs, ours;
};
const Difference kDifferences[] = {
    // FSIN of pi, rounded to extended precision. The sine is the error of that rounding, -$ECE675D1FC8F8CBB * 2^-128,
    // which this library returns; the package gives -2^-64. Both have INEX2
    {"Unimplemented FP instructions...", 1, 0, 0xbfbf0000, 0xbfbe0000},
    {"Unimplemented FP instructions...", 1, 1, 0x80000000, 0xece675d1},
    {"Unimplemented FP instructions...", 1, 2, 0x00000000, 0xfc8f8cbb},
    // With the trap enabled, SNAN, OPERR and DZ leave the FP register unchanged. The MC68881/MC68882 User's Manual does
    // not name the condition codes for this case; its general rule (2.3.1, 4.5.5.1) sets them at the end of every
    // operation from the result. The package has those of the result without the trap (NAN with its sign, NAN,
    // infinity); here they stay as they were (docs/fpu.md, the table of choices)
    {"Enabled SNAN...", 1, FPSR, 0x09004080, 0x00004080},
    {"Enabled OPERR...", 1, FPSR, 0x01002080, 0x00002080},
    {"Enabled DZ...", 1, FPSR, 0x02000410, 0x00000410},
};
// An instruction gives its address to FPIAR "unless all arithmetic exceptions are disabled" (MC68881/MC68882 User's
// Manual 2-7); the MC68060 always does. ftest clears FPIAR before, so it is still 0
const int ADDRESSES = 13; // instructions of ftest with all exceptions disabled for which it expects the address

// ---- The machine

struct FtestBus : PackageBus {
    m68k::Mc68881 fpu;
    m68k::Cpu cpu;
    uint64_t last = 0;
    FtestBus(m68k::FpuModel model, bool timing) : fpu(model), cpu(this) { fpu.setTiming(timing); }
    void pass() {
        fpu.addCycles((uint32_t)(cpu.cycles() - last));
        last = cpu.cycles();
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& v) override {
        pass();
        return fpu.cpuSpaceRead(a, size, v);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t v) override {
        pass();
        return fpu.cpuSpaceWrite(a, size, v);
    }
};

struct Watch {
    FtestBus& bus;
    uint32_t compare = 0; // where ftest compares the FPU registers
    unsigned seen = 0;    // of kDifferences
    int addresses = 0;

    explicit Watch(FtestBus& b) : bus(b) {}
    uint32_t get(uint32_t a) { return (uint32_t)bus.read16(a, 5) << 16 | bus.read16(a + 2, 5); }

    // The subroutine of ftest begins with lea (-224,a6),a0; lea (-320,a6),a1. Only this one does
    bool find() {
        int places = 0;
        for (uint32_t a = IMAGE; a + 8 <= STACK; a += 2)
            if (get(a) == 0x41eeff20 && get(a + 4) == 0x43eefec0) compare = a, places++;
        return places == 1;
    }
    bool isAddress(int word, uint32_t fpcr, uint32_t theirs, uint32_t ours) const {
        return word == FPIAR && !(fpcr & 0xff00) && theirs >= IMAGE && theirs < compare && ours == 0;
    }
    // The stack frame of ftest: what it expects, at -224 (FP0 to FP7) and -332, what it got, at -320 and -344, and the
    // number of the test at -352
    void step() {
        if (bus.cpu.pc() != compare) return;
        m68k::Registers r;
        bus.cpu.getRegisters(r);
        const uint32_t frame = r.a[6], test = get(frame - 352), fpcr = get(frame - 344);
        for (int i = 0; i < WORDS; i++) {
            const uint32_t n = 4 * (uint32_t)(i < FPCR ? i : i - FPCR);
            const uint32_t at = frame - (i < FPCR ? 224 : 332) + n;
            const uint32_t theirs = get(at), ours = get(frame - (i < FPCR ? 320 : 344) + n);
            if (theirs == ours) continue;
            bool known = isAddress(i, fpcr, theirs, ours);
            addresses += known;
            for (size_t k = 0; k < sizeof kDifferences / sizeof kDifferences[0]; k++) {
                const Difference& d = kDifferences[k];
                const size_t length = strlen(d.group);
                if (bus.out.size() < length || bus.out.compare(bus.out.size() - length, length, d.group) != 0) continue;
                if (d.test != test || d.word != i || d.theirs != theirs || d.ours != ours) continue;
                seen |= 1u << k;
                known = true;
            }
            if (known) put32(bus.mem, at, ours);
            else printf("[test %u, word %d: %08x, not %08x] ", (unsigned)test, i, (unsigned)ours, (unsigned)theirs);
        }
    }
    bool complete() const {
        const unsigned all = (1u << sizeof kDifferences / sizeof kDifferences[0]) - 1;
        if (seen == all && addresses == ADDRESSES) return true;
        printf("FAIL: not every listed difference was there: %x of %x, and %d addresses of %d\n", seen, all, addresses,
               ADDRESSES);
        return false;
    }
};

bool runOn(m68k::Model model, m68k::FpuModel fpu, bool timing, const char* path) {
    FtestBus bus(fpu, timing);
    if (!prepare(bus.mem, path, 3)) return false;
    Watch watch(bus);
    if (!watch.find()) {
        printf("FAIL: this is not the ftest that the runner knows\n");
        return false;
    }
    if (!bus.cpu.setModel(model)) return false;
    return runTest(bus.cpu, bus, EXPECTED, watch) && watch.complete();
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: %s FTEST_SA\n", argv[0]);
        return 2;
    }
    int runs = 0;
    for (m68k::Model model : {m68k::Model::M68020, m68k::Model::M68030}) {
        if (!m68k::Cpu::modelAvailable(model)) continue;
        for (int i = 0; i < 4; i++, runs++) {
            const bool mc68882 = (i & 1) != 0, timing = (i & 2) != 0;
            printf("MC680%d0 and MC6888%d%s\n", model == m68k::Model::M68020 ? 2 : 3, mc68882 ? 2 : 1,
                   timing ? ", with execution times" : "");
            if (!runOn(model, mc68882 ? m68k::FpuModel::MC68882 : m68k::FpuModel::MC68881, timing, argv[1])) return 1;
        }
    }
    if (!runs) {
        fprintf(stderr, "the library is built without the 68020 and the 68030\n");
        return 2;
    }
    printf("ok\n");
    return 0;
}
