// Tests of the DIVU / DIVS cycles and of the ABCD / SBCD / NBCD results and flags.
// Unless noted otherwise, the expected values are copied from the register-direct tests of DIVU, DIVS, ABCD, SBCD and
// NBCD in v1 of SingleStepTests/m68000 (MIT, THIRD_PARTY.md): operands, CCR, result and length (with the registers
// changed to D1 / D0). "m68000 <file> <number>" in a comment is the number at the start of that test's name.
// With register operands, the cycles are the length of the whole instruction.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

class Mem : public m68k::Bus {
public:
    uint8_t m[1 << 24];
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffffff]; }
    uint16_t read16(uint32_t a, int) override {
        return (uint16_t)((m[a & 0xffffff] << 8) | m[(a + 1) & 0xffffff]);
    }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        m[a & 0xffffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffffff] = (uint8_t)v;
    }
};

Mem mem;

struct Result {
    uint32_t d0;
    uint16_t sr;
    uint32_t cycles;
};

// Puts op at 0x1000 and executes that one instruction with D0 = d0, D1 = d1, SR = sr
Result run(uint16_t op, uint32_t d0, uint32_t d1, uint16_t sr) {
    memset(mem.m, 0, sizeof mem.m);
    mem.m[0x1000] = (uint8_t)(op >> 8);
    mem.m[0x1001] = (uint8_t)op;
    mem.m[0x1002] = 0x4e;
    mem.m[0x1003] = 0x71;
    m68k::Cpu cpu(&mem);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = d0;
    r.d[1] = d1;
    r.ssp = 0x8000;
    r.sr = sr;
    r.pc = 0x1000;
    r.prefetch[0] = op;
    r.prefetch[1] = 0x4e71;
    cpu.setRegisters(r);
    uint64_t c0 = cpu.cycles();
    cpu.step();
    cpu.getRegisters(r);
    return Result{r.d[0], r.sr, (uint32_t)(cpu.cycles() - c0)};
}

const uint16_t DIVU_D1_D0 = 0x80c1, DIVS_D1_D0 = 0x81c1;
const uint16_t ABCD_D1_D0 = 0xc101, SBCD_D1_D0 = 0x8101, NBCD_D0 = 0x4800;

// A division whose quotient fits: compares D0, SR and the cycles
void div(uint16_t op, uint32_t dividend, uint16_t divisor, uint16_t sr, uint32_t wantD, uint16_t wantSr,
         uint32_t wantCycles) {
    Result r = run(op, dividend, divisor, sr);
    CHECK_EQ(r.d0, wantD);
    CHECK_EQ(r.sr, wantSr);
    CHECK_EQ(r.cycles, wantCycles);
}

// A division that overflows: starts with SR = 0x2700 and checks that D0 is unchanged, NZVC (the rules of opDiv) and
// the cycles
void divOverflow(uint16_t op, uint32_t dividend, uint16_t divisor, uint32_t wantCycles) {
    Result r = run(op, dividend, divisor, 0x2700);
    CHECK_EQ(r.d0, dividend);
    CHECK_EQ(r.sr & 0x0f, 0x0a); // N=1 Z=0 V=1 C=0
    CHECK_EQ(r.cycles, wantCycles);
}

void testDivu() {
    div(DIVU_D1_D0, 0x52c8434e, 0x64b2, 0x271d, 0x39f4d275, 0x2718, 120); // m68000 DIVU 008
    div(DIVU_D1_D0, 0xd49d15dc, 0xdb39, 0x2701, 0x35d4f848, 0x2708, 114); // m68000 DIVU 020
    div(DIVU_D1_D0, 0x43503cf4, 0x6f34, 0x270c, 0x18fc9af6, 0x2708, 116); // m68000 DIVU 055
    div(DIVU_D1_D0, 0x828a7750, 0xd1a5, 0x2718, 0xa2ed9f67, 0x2718, 96); // m68000 DIVU 179
    divOverflow(DIVU_D1_D0, 0x74c09614, 0x565e, 10); // m68000 DIVU 026
    divOverflow(DIVU_D1_D0, 0x49b6405c, 0x0963, 10); // m68000 DIVU 061
}

void testDivs() {
    div(DIVS_D1_D0, 0x06470657, 0x869f, 0x271d, 0x2d3af2c3, 0x2718, 138); // m68000 DIVS 032
    div(DIVS_D1_D0, 0x012a692c, 0x0281, 0x2717, 0x017f772d, 0x2710, 132); // m68000 DIVS 094
    div(DIVS_D1_D0, 0xe9f123ba, 0xbea8, 0x2711, 0xc22a566a, 0x2710, 138); // m68000 DIVS 204
    div(DIVS_D1_D0, 0xf8e49b8e, 0x659a, 0x270e, 0xe91eee18, 0x2708, 144); // m68000 DIVS 936
    divOverflow(DIVS_D1_D0, 0x52270a72, 0xeed7, 16); // m68000 DIVS 227
    divOverflow(DIVS_D1_D0, 0x42343d51, 0xf7c1, 16); // m68000 DIVS 244
    divOverflow(DIVS_D1_D0, 0x906fd3ab, 0x4078, 18); // m68000 DIVS 031
    divOverflow(DIVS_D1_D0, 0xad434d62, 0x51df, 18); // m68000 DIVS 086
    divOverflow(DIVS_D1_D0, 0xe8a07a56, 0xd3d2, 136); // m68000 DIVS 118
    divOverflow(DIVS_D1_D0, 0x993caf16, 0x9026, 136); // m68000 DIVS 151
}


// Edge values. They are not in the data, so the expected values come from the formulas in the comments of
// m68k_ops.inc
void testDivBounds() {
    div(DIVU_D1_D0, 0x00000005, 0x0007, 0x2700, 0x00050000, 0x2704, 136); // quotient 0: the maximum, 136
    div(DIVU_D1_D0, 0x7fffffff, 0x8000, 0x2700, 0x7fffffff, 0x2708, 106); // divisor 0x8000: bit 15 is never set
    div(DIVU_D1_D0, 0xfffeffff, 0xffff, 0x2700, 0xfffeffff, 0x2708, 76);  // bit 15 set at every step: the minimum, 76
    div(DIVU_D1_D0, 0x8000ffff, 0x8001, 0x2700, 0x8000ffff, 0x2708, 76);  // divisor 0x8001, upper word = divisor - 1
    divOverflow(DIVU_D1_D0, 0x8000ffff, 0x8000, 10);                     // upper word = divisor
    div(DIVS_D1_D0, 0x00001234, 0x8000, 0x2700, 0x12340000, 0x2704, 152); // divisor -32768, quotient 0
    div(DIVS_D1_D0, 0x00400000, 0x8000, 0x2700, 0x0000ff80, 0x2708, 150); // divisor -32768, quotient -128
    div(DIVS_D1_D0, 0xffff8000, 0x0001, 0x2700, 0x00008000, 0x2708, 154); // quotient exactly -32768 (no overflow)
    divOverflow(DIVS_D1_D0, 0x00008000, 0x0001, 148);                    // quotient +32768: overflow, upper < |divisor|
    divOverflow(DIVS_D1_D0, 0x00008001, 0x0001, 148);                    // quotient +32769: its bit 0 adds no time
    div(DIVU_D1_D0, 0x00000006, 0x0007, 0x2700, 0x00060000, 0x2704, 136); // quotient 0 and
    div(DIVU_D1_D0, 0x00000007, 0x0007, 0x2700, 0x00000001, 0x2700, 136); // quotient 1 take the same
    divOverflow(DIVS_D1_D0, 0x80000000, 0x0001, 18);                     // |dividend| = 0x80000000
    divOverflow(DIVS_D1_D0, 0x80000000, 0x8000, 18);
}

// BCD: s = source (low byte of D1), d = destination (low byte of D0).
// ccr is the 5 bits X N Z V C. Also checks that the upper 24 bits of D0 are unchanged
void bcd(uint16_t op, uint8_t s, uint8_t d, uint8_t ccr, uint8_t want, uint8_t wantCcr) {
    Result r = run(op, 0xa5a5a500u | d, 0x5a5a5a00u | s, (uint16_t)(0x2700 | ccr));
    CHECK_EQ(r.d0, 0xa5a5a500u | want);
    CHECK_EQ(r.sr, 0x2700 | wantCcr);
    CHECK_EQ(r.cycles, 6);
}

void testAbcd() {
    bcd(ABCD_D1_D0, 0xe3, 0x06, 0x13, 0x50, 0x11); // m68000 ABCD 010
    bcd(ABCD_D1_D0, 0xd5, 0xe6, 0x1f, 0x22, 0x11); // m68000 ABCD 011
    bcd(ABCD_D1_D0, 0xd7, 0xfa, 0x0a, 0x37, 0x11); // m68000 ABCD 012
    bcd(ABCD_D1_D0, 0x1e, 0x2d, 0x06, 0x51, 0x00); // m68000 ABCD 017
    bcd(ABCD_D1_D0, 0xe1, 0x7d, 0x0b, 0xc4, 0x1b); // m68000 ABCD 024
    bcd(ABCD_D1_D0, 0x78, 0xa7, 0x09, 0x85, 0x1b); // m68000 ABCD 029
    bcd(ABCD_D1_D0, 0xe3, 0x34, 0x1d, 0x78, 0x11); // m68000 ABCD 032
    bcd(ABCD_D1_D0, 0xcd, 0x86, 0x0c, 0xb9, 0x1b); // m68000 ABCD 037
    bcd(ABCD_D1_D0, 0x45, 0x55, 0x02, 0x00, 0x11); // m68000 ABCD 077
    bcd(ABCD_D1_D0, 0xee, 0xac, 0x0d, 0x00, 0x15); // m68000 ABCD 802
}

void testSbcd() {
    bcd(SBCD_D1_D0, 0x78, 0x0c, 0x1f, 0x33, 0x13); // m68000 SBCD 000
    bcd(SBCD_D1_D0, 0x31, 0x10, 0x1a, 0x78, 0x13); // m68000 SBCD 007
    bcd(SBCD_D1_D0, 0x01, 0xda, 0x0b, 0xd9, 0x08); // m68000 SBCD 013
    bcd(SBCD_D1_D0, 0x19, 0xb2, 0x1d, 0x92, 0x08); // m68000 SBCD 021
    bcd(SBCD_D1_D0, 0xd4, 0xa4, 0x05, 0x70, 0x13); // m68000 SBCD 022
    bcd(SBCD_D1_D0, 0x13, 0x3f, 0x16, 0x2b, 0x00); // m68000 SBCD 023
    bcd(SBCD_D1_D0, 0x28, 0x4b, 0x1a, 0x22, 0x00); // m68000 SBCD 028
    bcd(SBCD_D1_D0, 0x9a, 0xaa, 0x0a, 0x10, 0x00); // m68000 SBCD 029
    bcd(SBCD_D1_D0, 0x4c, 0x53, 0x12, 0x00, 0x00); // m68000 SBCD 541
    bcd(SBCD_D1_D0, 0x1b, 0x1b, 0x00, 0x00, 0x00); // m68000 SBCD 2358
}

void testNbcd() {
    bcd(NBCD_D0, 0x00, 0x80, 0x04, 0x20, 0x13); // m68000 NBCD 008
    bcd(NBCD_D0, 0x00, 0x25, 0x1a, 0x74, 0x13); // m68000 NBCD 020
    bcd(NBCD_D0, 0x00, 0x49, 0x1b, 0x50, 0x13); // m68000 NBCD 021
    bcd(NBCD_D0, 0x00, 0xe2, 0x17, 0xb7, 0x19); // m68000 NBCD 067
    bcd(NBCD_D0, 0x00, 0xc0, 0x19, 0xd9, 0x19); // m68000 NBCD 088
    bcd(NBCD_D0, 0x00, 0xfe, 0x0e, 0x9c, 0x19); // m68000 NBCD 089
    bcd(NBCD_D0, 0x00, 0x0b, 0x09, 0x8f, 0x19); // m68000 NBCD 092
    bcd(NBCD_D0, 0x00, 0x73, 0x04, 0x27, 0x13); // m68000 NBCD 105
}

} // namespace

int main() {
    testDivu();
    testDivs();
    testDivBounds();
    testAbcd();
    testSbcd();
    testNbcd();
    if (failures) {
        printf("cpu_divbcd_test: %d failures\n", failures);
        return 1;
    }
    printf("cpu_divbcd_test: OK\n");
    return 0;
}
