// Runs itest from Motorola's M68060 Software Package on the MC68020 (#38): the image itest.sa, fetched by
// tests/itest/fetch.sh at a pinned commit and checksum (it is not part of this repository).
//
//   yac68k_itest_runner ITEST_SA
//
// itest checks 64-bit MULU.L / MULS.L, 64-bit DIVU.L / DIVS.L, CMP2 / CHK2, MOVEP, addressing modes, CAS and CAS2,
// each group against Motorola's expected registers and whole condition code register, and prints "passed" or the
// number of the first failing case and "failed" (test.doc of the package describes the image and its call-outs). The
// runner gives it the two call-outs, _print_string and _print_number, runs it, and compares what it prints with
// EXPECTED below.
//
// The package was written to check the 68060's emulation of these instructions, so it is a cross-check of the 68020,
// not proof of it. Every group passes; no case is listed as an exception (results that the PRM calls undefined would
// be listed here with their reason).
#include "package.h"

namespace {

const char EXPECTED[] = "Testing 68060 ISP started:\n"
                        "\t64-bit multiply...passed\n"
                        "\t64-bit divide...passed\n"
                        "\tcmp2,chk2...passed\n"
                        "\tmovep...passed\n"
                        "\tEffective addresses...passed\n"
                        "\tcas...passed\n"
                        "\tcas2...passed\n";

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: %s ITEST_SA\n", argv[0]);
        return 2;
    }
    PackageBus bus;
    if (!prepare(bus.mem, argv[1], 1)) return 2;
    m68k::Cpu cpu(&bus);
    if (!cpu.setModel(m68k::Model::M68020)) {
        fprintf(stderr, "the library is built without the 68020\n");
        return 2;
    }
    NoWatch watch;
    if (!runTest(cpu, bus, EXPECTED, watch)) return 1;
    printf("ok\n");
    return 0;
}
