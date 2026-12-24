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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "yac68k/m68k.h"

namespace {

const uint32_t MEM_SIZE = 0x100000;
const uint32_t MAIN = 0x1000;        // jsr ITEST; move.l #1,DONE
const uint32_t STUBS = 0x1100;       // _print_string at +0, _print_number at +16
const uint32_t UNEXPECTED = 0x1200;  // every exception vector
const uint32_t CALLOUT = 0x10000;    // the 128-byte call-out section; the image follows it
const uint32_t ITEST = CALLOUT + 128;
const uint32_t STACK = 0x80000;
const uint32_t IO = 0xffff0000;      // IO + 0: string address, IO + 4: number, IO + 8: done

const char EXPECTED[] = "Testing 68060 ISP started:\n"
                        "\t64-bit multiply...passed\n"
                        "\t64-bit divide...passed\n"
                        "\tcmp2,chk2...passed\n"
                        "\tmovep...passed\n"
                        "\tEffective addresses...passed\n"
                        "\tcas...passed\n"
                        "\tcas2...passed\n";

struct ItestBus : m68k::Bus {
    std::vector<uint8_t> mem = std::vector<uint8_t>(MEM_SIZE);
    std::string out;
    bool done = false;
    uint32_t ioHigh = 0;
    uint8_t read8(uint32_t a, int) override { return a < MEM_SIZE ? mem[a] : 0xff; }
    uint16_t read16(uint32_t a, int f) override { return (uint16_t)(read8(a, f) << 8 | read8(a + 1, f)); }
    void write8(uint32_t a, uint8_t v, int) override {
        if (a < MEM_SIZE) mem[a] = v;
    }
    void write16(uint32_t a, uint16_t v, int f) override {
        if (a >= IO) {
            if (!(a & 2)) {
                ioHigh = v;
                return;
            }
            uint32_t value = ioHigh << 16 | v;
            const size_t shown = out.size();
            switch (a & ~3u) {
            case IO + 0:
                for (uint32_t p = value; p < MEM_SIZE && mem[p]; p++) out += (char)mem[p];
                break;
            case IO + 4: out += std::to_string(value); break;
            case IO + 8:
                if (value == 1) done = true;
                break;
            default: out += "[write to an unknown I/O address]"; // makes the comparison fail
            }
            fputs(out.c_str() + shown, stdout); // as it comes, so that a crash keeps what was printed
            fflush(stdout);
            return;
        }
        write8(a, (uint8_t)(v >> 8), f);
        write8(a + 1, (uint8_t)v, f);
    }
};

void put16(std::vector<uint8_t>& m, uint32_t a, uint16_t v) {
    m[a] = (uint8_t)(v >> 8);
    m[a + 1] = (uint8_t)v;
}
void put32(std::vector<uint8_t>& m, uint32_t a, uint32_t v) {
    put16(m, a, (uint16_t)(v >> 16));
    put16(m, a + 2, (uint16_t)v);
}

// itest.sa: lines of "dc.l $xxxxxxxx,$xxxxxxxx,..." after the notice
bool loadImage(const char* path, std::vector<uint8_t>& m, uint32_t at, uint32_t& size) {
    FILE* f = fopen(path, "r");
    if (!f) return false;
    char line[512];
    size = 0;
    while (fgets(line, sizeof line, f)) {
        const char* p = strstr(line, "dc.l");
        if (!p || line[0] == '#') continue;
        for (p += 4; (p = strchr(p, '$')) != nullptr;) {
            char* end;
            unsigned long v = strtoul(p + 1, &end, 16);
            if (end == p + 1 || at + size + 4 > MEM_SIZE) {
                fclose(f);
                return false;
            }
            put32(m, at + size, (uint32_t)v);
            size += 4;
            p = end;
        }
    }
    fclose(f);
    return size > 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        fprintf(stderr, "usage: %s ITEST_SA\n", argv[0]);
        return 2;
    }
    ItestBus bus;
    std::vector<uint8_t>& m = bus.mem;
    uint32_t size;
    if (!loadImage(argv[1], m, ITEST, size)) {
        fprintf(stderr, "cannot read %s\n", argv[1]);
        return 2;
    }
    for (int v = 0; v < 256; v++) put32(m, (uint32_t)v * 4, UNEXPECTED);
    put32(m, 0, STACK);
    put32(m, 4, MAIN);
    // MAIN: jsr ITEST.l; move.l #1,(IO + 8).l; bra.s *
    put16(m, MAIN, 0x4eb9);
    put32(m, MAIN + 2, ITEST);
    put16(m, MAIN + 6, 0x23fc);
    put32(m, MAIN + 8, 1);
    put32(m, MAIN + 12, IO + 8);
    put16(m, MAIN + 16, 0x60fe);
    // The call-outs: move.l 4(sp),(IO + n).l; rts
    for (uint32_t n = 0; n < 2; n++) {
        uint32_t s = STUBS + 16 * n;
        put16(m, s, 0x23ef);
        put16(m, s + 2, 4);
        put32(m, s + 4, IO + 4 * n);
        put16(m, s + 8, 0x4e75);
        put32(m, CALLOUT + 4 * n, s - CALLOUT);
    }
    put16(m, UNEXPECTED, 0x60fe); // bra.s *: seen as no progress

    m68k::Cpu cpu(&bus);
    if (!cpu.setModel(m68k::Model::M68020)) {
        fprintf(stderr, "the library is built without the 68020\n");
        return 2;
    }
    cpu.reset();
    long steps = 0;
    for (; !bus.done && steps < 10000000; steps++) {
        cpu.step();
        if (cpu.pc() == UNEXPECTED) {
            printf("FAIL: unexpected exception after %ld instructions\n", steps);
            break;
        }
    }
    if (!bus.done) {
        printf("FAIL: itest did not return\n");
        return 1;
    }
    if (bus.out != EXPECTED) {
        printf("FAIL: expected\n%s", EXPECTED);
        return 1;
    }
    printf("ok\n");
    return 0;
}
