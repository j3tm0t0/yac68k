// Tests of src/fpu.cpp, the registers and command words of the MC68881, with cases derived from the MC68881/MC68882
// User's Manual (UM).
#include <stdio.h>

#include "fpu_arith_cases.h"
#include "fpu_codes_cases.h"
#include "fpu_sequence.h"
#include "yac68k/detail/fpu.h"

using namespace m68k::fpu;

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

FpuState stateOf(const Fpu& fpu) {
    FpuState s;
    fpu.saveState(s);
    return s;
}

bool same(const FpuState& a, const FpuState& b) {
    for (int i = 0; i < 8; i++) {
        if (a.fp[i].signExp != b.fp[i].signExp || a.fp[i].mant != b.fp[i].mant) return false;
    }
    return a.version == b.version && a.fpcr == b.fpcr && a.fpsr == b.fpsr && a.fpiar == b.fpiar && a.pending == b.pending &&
           a.used == b.used && a.exceptional.signExp == b.exceptional.signExp &&
           a.exceptional.mant == b.exceptional.mant;
}

void writeControl(Fpu& fpu, uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    uint32_t data[3] = {fpcr, fpsr, fpiar};
    fpu.execute(fpu.decode(0x9c00), 0, 0, data); // FMOVEM.L <ea>,FPCR/FPSR/FPIAR
}

void testReset() {
    Fpu fpu;
    for (int round = 0; round < 2; round++) {
        const FpuState s = stateOf(fpu);
        for (int i = 0; i < 8; i++) {
            CHECK_EQ(s.fp[i].signExp, 0x7fff); // positive
            CHECK_EQ(s.fp[i].mant >> 62 & 1, 1); // non-signaling
        }
        CHECK_EQ(s.fpcr, 0);
        CHECK_EQ(s.fpsr, 0);
        CHECK_EQ(s.fpiar, 0);
        CHECK_EQ(s.used, 0);
        const uint32_t one[3] = {0x3fff0000, 0x80000000, 0};
        writeControl(fpu, 0xffffffff, 0xffffffff, 0xffffffff);
        for (int i = 0; i < 8; i++) fpu.writeRegister(i, one);
        CHECK_EQ(stateOf(fpu).used, 1);
        fpu.reset();
    }
}

// The command words, written from UM Tables 4-13 to 4-18 and 7-5. x: does not matter; d: number of the data register
const struct {
    const char* bits; // 15 to 0
    Transfer transfer;
    int length;
    EaClass ea; // where the operand has an address
    int address; // passAddress: 0 never, 1 if an exception is enabled, 2 always
} kWords[] = {
    {"000xxxxxx0xxxxxx", kNoTransfer, 0, kEaAny, 1},               // FPm,FPn
    {"000xxxxxx1xxxxxx", kIllegal, 0, kEaAny, 2},                  // extension $40-$7F
    {"001xxxxxxxxxxxxx", kIllegal, 0, kEaAny, 2},                  // undefined
    {"010000xxx0xxxxxx", kOperandIn, 4, kEaData, 1},               // L
    {"010001xxx0xxxxxx", kOperandIn, 4, kEaData, 1},               // S
    {"010010xxx0xxxxxx", kOperandIn, 12, kEaMemory, 1},            // X
    {"010011xxx0xxxxxx", kOperandIn, 12, kEaMemory, 1},            // P
    {"010100xxx0xxxxxx", kOperandIn, 2, kEaData, 1},               // W
    {"010101xxx0xxxxxx", kOperandIn, 8, kEaMemory, 1},             // D
    {"010110xxx0xxxxxx", kOperandIn, 1, kEaData, 1},               // B
    {"0100xxxxx1xxxxxx", kIllegal, 0, kEaAny, 2},
    {"01010xxxx1xxxxxx", kIllegal, 0, kEaAny, 2},
    {"010110xxx1xxxxxx", kIllegal, 0, kEaAny, 2},
    {"010111xxxxxxxxxx", kNoTransfer, 0, kEaAny, 1},               // FMOVECR
    {"011000xxxxxxxxxx", kOperandOut, 4, kEaDataAlterable, 1},     // L
    {"011001xxxxxxxxxx", kOperandOut, 4, kEaDataAlterable, 1},     // S
    {"011010xxxxxxxxxx", kOperandOut, 12, kEaMemoryAlterable, 1},  // X
    {"011011xxxxxxxxxx", kOperandOut, 12, kEaMemoryAlterable, 1},  // P, static k-factor
    {"011100xxxxxxxxxx", kOperandOut, 2, kEaDataAlterable, 1},     // W
    {"011101xxxxxxxxxx", kOperandOut, 8, kEaMemoryAlterable, 1},   // D
    {"011110xxxxxxxxxx", kOperandOut, 1, kEaDataAlterable, 1},     // B
    {"011111xxxdddxxxx", kOperandOut, 12, kEaMemoryAlterable, 1},  // P, dynamic k-factor
    {"100000xxxxxxxxxx", kControlIn, 4, kEaAny, 0},                // as FPIAR
    {"100001xxxxxxxxxx", kControlIn, 4, kEaAny, 0},                // FPIAR
    {"100010xxxxxxxxxx", kControlIn, 4, kEaData, 0},               // FPSR
    {"100011xxxxxxxxxx", kControlIn, 8, kEaMemory, 0},
    {"100100xxxxxxxxxx", kControlIn, 4, kEaData, 0},               // FPCR
    {"100101xxxxxxxxxx", kControlIn, 8, kEaMemory, 0},
    {"100110xxxxxxxxxx", kControlIn, 8, kEaMemory, 0},
    {"100111xxxxxxxxxx", kControlIn, 12, kEaMemory, 0},
    {"101000xxxxxxxxxx", kControlOut, 4, kEaAlterable, 0},
    {"101001xxxxxxxxxx", kControlOut, 4, kEaAlterable, 0},
    {"101010xxxxxxxxxx", kControlOut, 4, kEaDataAlterable, 0},
    {"101011xxxxxxxxxx", kControlOut, 8, kEaMemoryAlterable, 0},
    {"101100xxxxxxxxxx", kControlOut, 4, kEaDataAlterable, 0},
    {"101101xxxxxxxxxx", kControlOut, 8, kEaMemoryAlterable, 0},
    {"101110xxxxxxxxxx", kControlOut, 8, kEaMemoryAlterable, 0},
    {"101111xxxxxxxxxx", kControlOut, 12, kEaMemoryAlterable, 0},
    {"110x0xxxxxxxxxxx", kRegistersIn, 12, kEaControl, 0},         // static list
    {"110x1xxxxdddxxxx", kRegistersIn, 12, kEaControl, 0},         // dynamic list
    {"111x0xxxxxxxxxxx", kRegistersOut, 12, kEaControlAlterable, 0},
    {"111x1xxxxdddxxxx", kRegistersOut, 12, kEaControlAlterable, 0},
};

void testDecode() {
    static const uint32_t kFpcr[] = {0, 0x8000, 0x4000, 0x0100, 0x00f0}; // enables: none, BSUN, SNAN, INEX1, none
    for (int e = 0; e < 5; e++) {
        Fpu fpu;
        writeControl(fpu, kFpcr[e], 0, 0);
        const bool enabled = e == 2 || e == 3;
        const int before = failures;
        const FpuState start = stateOf(fpu);
        for (uint32_t w = 0; w < 0x10000 && failures < before + 20; w++) {
            int rows = 0;
            for (const auto& row : kWords) {
                int reg = 0;
                bool dynamic = false, match = true;
                for (int i = 0; i < 16; i++) {
                    const int bit = w >> (15 - i) & 1;
                    if (row.bits[i] == 'd') {
                        dynamic = true;
                        reg = reg * 2 + bit;
                    } else if (row.bits[i] != 'x' && row.bits[i] - '0' != bit) {
                        match = false;
                    }
                }
                if (!match) continue;
                rows++;
                const Command c = fpu.decode((uint16_t)w);
                const bool address = row.address == 2 || (row.address == 1 && enabled);
                if (c.word != w || c.transfer != row.transfer || c.length != row.length || c.ea != row.ea ||
                    c.dataRegister != (dynamic ? reg : kNoRegister) || c.passAddress != address) {
                    printf("  command word %04x: transfer %d length %d ea %d Dn %d address %d\n", (unsigned)w,
                           c.transfer, c.length, c.ea, c.dataRegister, c.passAddress);
                    failures++;
                }
            }
            if (rows != 1) {
                printf("  command word %04x is in %d rows of the table\n", (unsigned)w, rows);
                failures++;
            }
        }
        // A caller that gives up after decode(), for example after a bus error, has changed nothing
        CHECK_EQ(same(start, stateOf(fpu)), 1);
    }
}

void testControlRegisters() {
    Fpu fpu;
    // Only the bits that exist (UM 4-68)
    writeControl(fpu, 0xffffffff, 0xffffffff, 0xffffffff);
    uint32_t data[3] = {1, 2, 3};
    fpu.execute(fpu.decode(0xbc00), 0, 0, data);
    CHECK_EQ(data[0], 0x0000fff0);
    CHECK_EQ(data[1], 0x0ffffff8);
    CHECK_EQ(data[2], 0xffffffff);
    // Every list in both directions, in the order FPCR, FPSR, FPIAR
    for (int list = 0; list < 8; list++) {
        const int chosen = list ? list : 1;
        writeControl(fpu, 0x1230, 0x4567800, 0x89abcdef);
        uint32_t in[3] = {0x10, 0x20, 0x40}, want[3] = {0x1230, 0x4567800, 0x89abcdef};
        fpu.execute(fpu.decode((uint16_t)(0x8000 | list << 10)), 0, 0, in);
        int n = 0;
        for (int i = 0; i < 3; i++) {
            if (chosen & (4 >> i)) want[i] = in[n++];
        }
        const FpuState s = stateOf(fpu);
        CHECK_EQ(s.fpcr, want[0]);
        CHECK_EQ(s.fpsr, want[1]);
        CHECK_EQ(s.fpiar, want[2]);
        uint32_t out[3] = {0xdead, 0xdead, 0xdead};
        fpu.execute(fpu.decode((uint16_t)(0xa000 | list << 10)), 0, 0, out);
        n = 0;
        for (int i = 0; i < 3; i++) {
            if (chosen & (4 >> i)) CHECK_EQ(out[n++], want[i]);
        }
        while (n < 3) CHECK_EQ(out[n++], 0xdead);
        CHECK_EQ(same(s, stateOf(fpu)), 1);
    }
}

void testRegisters() {
    Fpu fpu;
    // Any 80 bits are moved without conversion: here also signaling NANs and unnormalized numbers (UM 4-72)
    for (int i = 0; i < 8; i++) {
        const uint32_t in[3] = {0x7fff1234u + ((uint32_t)i << 16), 0x00000001u << i, 0x9abcdef0u + (uint32_t)i};
        fpu.writeRegister(i, in);
    }
    for (int i = 0; i < 8; i++) {
        uint32_t out[3];
        fpu.readRegister(i, out);
        CHECK_EQ(out[0], 0x7fff0000u + ((uint32_t)i << 16)); // the unused word reads as zero
        CHECK_EQ(out[1], 0x00000001u << i);
        CHECK_EQ(out[2], 0x9abcdef0u + (uint32_t)i);
    }
    CHECK_EQ(stateOf(fpu).fpsr, 0);
    // The lists: the most significant bit is FP7 with bit 12 clear, FP0 with bit 12 set (UM 4-127, 4-128)
    uint8_t list[8];
    static const uint16_t kModes[] = {0xc000, 0xd000, 0xe000, 0xf000};
    for (uint16_t mode : kModes) {
        const bool fromFp0 = (mode & 0x1000) != 0;
        CHECK_EQ(fpu.registerList(fpu.decode(mode), 0xff, list), 0); // static: Dn does not matter
        CHECK_EQ(fpu.registerList(fpu.decode(mode | 0x83), 0, list), 3);
        CHECK_EQ(list[0], fromFp0 ? 0 : 7);
        CHECK_EQ(list[1], fromFp0 ? 6 : 1);
        CHECK_EQ(list[2], fromFp0 ? 7 : 0);
        const Command dynamic = fpu.decode(mode | 0x850);
        CHECK_EQ(dynamic.dataRegister, 5);
        CHECK_EQ(fpu.registerList(dynamic, 0xffffff00, list), 0); // the upper 24 bits are ignored
        CHECK_EQ(fpu.registerList(dynamic, 0x41, list), 2);
        CHECK_EQ(list[0], fromFp0 ? 1 : 6);
        CHECK_EQ(list[1], fromFp0 ? 7 : 0);
        CHECK_EQ(fpu.registerList(dynamic, 0xff, list), 8);
        for (int i = 0; i < 8; i++) CHECK_EQ(list[i], fromFp0 ? i : 7 - i);
    }
    // Command words as an assembler encodes them (UM 4-71 to 4-74)
    const struct {
        uint16_t word;
        int count, first, last;
    } kExamples[] = {
        {0xe003, 2, 1, 0}, // FMOVEM.X FP0-FP1,-(A7): FP1 goes to the higher address, first
        {0xd0c0, 2, 0, 1}, // FMOVEM.X (A7)+,FP0-FP1
        {0xf0c0, 2, 0, 1}, // FMOVEM.X FP0-FP1,(A0)
        {0xe0fc, 6, 7, 2}, // FMOVEM.X FP2-FP7,-(A7)
        {0xd03f, 6, 2, 7}, // FMOVEM.X (A7)+,FP2-FP7
    };
    for (const auto& e : kExamples) {
        CHECK_EQ(fpu.registerList(fpu.decode(e.word), 0, list), e.count);
        CHECK_EQ(list[0], e.first);
        CHECK_EQ(list[e.count - 1], e.last);
    }
    // FMOVEM is an instruction, also with an empty list
    fpu.reset();
    fpu.registerList(fpu.decode(0xf000), 0, list);
    CHECK_EQ(stateOf(fpu).used, 1);
}

void testState() {
    Fpu a, b;
    const uint32_t x[3] = {0xc0010000, 0x12345678, 0x9abcdef0};
    writeControl(a, 0xff50, 0x0fabcdf8, 0x00123456);
    a.writeRegister(3, x);
    FpuState s = stateOf(a);
    CHECK_EQ(b.loadState(s), 1);
    CHECK_EQ(same(s, stateOf(b)), 1);
    // Rejected, and nothing changes
    b.reset();
    const FpuState clean = stateOf(b);
    s.version++;
    CHECK_EQ(b.loadState(s), 0);
    s.version--;
    s.fpcr = 0x10000;
    CHECK_EQ(b.loadState(s), 0);
    s.fpcr = 0;
    s.fpsr = 4;
    CHECK_EQ(b.loadState(s), 0);
    s.fpsr = 0;
    s.pending = 2;
    CHECK_EQ(b.loadState(s), 0);
    s.pending = 1;
    s.used = 2;
    CHECK_EQ(b.loadState(s), 0);
    CHECK_EQ(same(clean, stateOf(b)), 1);
    s.used = 1;
    s.fpcr = 0xff00;
    s.fpsr = 0x4000;
    s.exceptional = {0x1234, 5};
    CHECK_EQ(b.loadState(s), 1);
    CHECK_EQ(b.pendingException(), kVectorSignalingNan);
    CHECK_EQ(b.exceptionalOperand().signExp, 0x1234);
    CHECK_EQ(b.exceptionalOperand().mant, 5);
}

// --- Arithmetic. The expected values come from the functions of fpu_arith.h, called as in fpu_oracle_test, which
// compares them with MPFR. The operation codes and the rules for FPSR are written here from the manual.

const uint32_t kAddress = 0x00123456;
const uint64_t kOne = 0x8000000000000000ULL;
const Extended kSnanX = {0x7fff, 0x8000000000000001ULL};
const Extended kZeroX = {0, 0};
const Extended kOneX = {0x3fff, kOne};
const Extended kInfX = {0x7fff, 0};
const Extended kLargest = {0x7ffe, 0xffffffffffffffffULL};
const Extended kSmallest = {0, kOne};

void set(Fpu& fpu, int n, Extended x) {
    const uint32_t data[3] = {(uint32_t)x.signExp << 16, (uint32_t)(x.mant >> 32), (uint32_t)x.mant};
    fpu.writeRegister(n, data);
}

bool equal(Extended a, Extended b) { return a.signExp == b.signExp && a.mant == b.mant; }

int runWord(Fpu& fpu, uint16_t word, uint32_t* data = nullptr, uint32_t dn = 0) {
    uint32_t none[3];
    return fpu.execute(fpu.decode(word), kAddress, dn, data ? data : none);
}

uint32_t codesOf(Extended x) { // UM Table 2-1
    uint32_t codes = x.signExp & 0x8000 ? 0x08000000 : 0;
    if ((x.signExp & 0x7fff) == 0x7fff) return codes | (x.mant << 1 ? 0x01000000 : 0x02000000);
    return codes | (x.mant ? 0 : 0x04000000);
}

uint32_t accruedOf(uint32_t exc) { // UM 2-7
    const bool bsun = exc & 0x80, snan = exc & 0x40, operr = exc & 0x20, ovfl = exc & 0x10, unfl = exc & 8;
    const bool dz = exc & 4, inex2 = exc & 2, inex1 = exc & 1;
    return (bsun || snan || operr ? 0x80 : 0) | (ovfl ? 0x40 : 0) | (unfl && inex2 ? 0x20 : 0) | (dz ? 0x10 : 0) |
           (inex1 || inex2 || ovfl ? 8 : 0);
}

int vectorOf(uint32_t exc, uint32_t enable) { // UM 6-18, 6-19 and Table 7-6
    static const int kVectors[] = {48, 54, 52, 53, 51, 50};
    for (int i = 0; i < 6; i++) {
        if (exc & enable & (0x80 >> i)) return kVectors[i];
    }
    const bool inexact = ((exc & 0x12) && (enable & 2)) || (exc & enable & 1);
    return inexact ? 49 : 0;
}

const struct {
    fpu_cases::Op op;
    int code; // UM Table 4-13
} kCodes[] = {
    {fpu_cases::kMove, 0x00},   {fpu_cases::kInt, 0x01},    {fpu_cases::kSinh, 0x02},   {fpu_cases::kIntrz, 0x03},
    {fpu_cases::kSqrt, 0x04},   {fpu_cases::kLognp1, 0x06}, {fpu_cases::kEtoxm1, 0x08}, {fpu_cases::kTanh, 0x09},
    {fpu_cases::kAtan, 0x0a},   {fpu_cases::kAsin, 0x0c},   {fpu_cases::kAtanh, 0x0d},  {fpu_cases::kSin, 0x0e},
    {fpu_cases::kTan, 0x0f},    {fpu_cases::kEtox, 0x10},   {fpu_cases::kTwotox, 0x11}, {fpu_cases::kTentox, 0x12},
    {fpu_cases::kLogn, 0x14},   {fpu_cases::kLog10, 0x15},  {fpu_cases::kLog2, 0x16},   {fpu_cases::kAbs, 0x18},
    {fpu_cases::kCosh, 0x19},   {fpu_cases::kNeg, 0x1a},    {fpu_cases::kAcos, 0x1c},   {fpu_cases::kCos, 0x1d},
    {fpu_cases::kGetExp, 0x1e}, {fpu_cases::kGetMan, 0x1f}, {fpu_cases::kDiv, 0x20},    {fpu_cases::kMod, 0x21},
    {fpu_cases::kAdd, 0x22},    {fpu_cases::kMul, 0x23},    {fpu_cases::kSglDiv, 0x24}, {fpu_cases::kRem, 0x25},
    {fpu_cases::kScale, 0x26},  {fpu_cases::kSglMul, 0x27}, {fpu_cases::kSub, 0x28},    {fpu_cases::kCompare, 0x38},
    {fpu_cases::kTest, 0x3a},
};

// Every operation between registers, against run() of fpu_arith_cases.h
void testOperations() {
    fpu_cases::Generator g(20260101);
    int count[fpu_cases::kOps] = {};
    for (uint32_t i = 0; i < 200000 && failures < 20; i++) {
        fpu_cases::Case t = g.next();
        int code = -1;
        for (const auto& c : kCodes) {
            if (c.op == t.op) code = c.code;
        }
        if (code < 0) continue;
        count[t.op]++;
        // Registers and enabled exceptions change with i
        const int source = i & 7, destination = i >> 3 & 7;
        const uint32_t enable = i % 3 ? 0 : (i / 3 * 0x35) & 0xff;
        if (source == destination) t.dst = t.src;
        Fpu fpu;
        const uint32_t before = 0x0f5a0000 | (i & 0xff) << 8 | (i & 0x1f) << 3;
        writeControl(fpu, enable << 8 | (uint32_t)t.precision << 6 | (uint32_t)t.rounding << 4, before, 7);
        set(fpu, destination, t.dst);
        set(fpu, source, t.src);
        FpuState want = stateOf(fpu);
        CHECK_EQ(runWord(fpu, (uint16_t)(source << 10 | destination << 7 | code)), 0);

        const fpu_cases::Result r = fpu_cases::run(t);
        want.fpsr = (before & 0x0fff00f8) | (uint32_t)r.exc << 8 | accruedOf(r.exc);
        want.fpiar = enable & 0x7f ? kAddress : 7;
        const int vector = vectorOf(r.exc, enable);
        want.pending = vector != 0;
        CHECK_EQ(fpu.pendingException(), vector);
        if (r.exc) want.exceptional = r.exc & 0x18 ? r.exceptional : t.src;
        // An enabled SNAN, OPERR or DZ keeps the result out of the register (UM 6-7, 6-8, 6-13), but the condition
        // codes are set from it at the end of every operation (UM 2-4, 4-14)
        const bool flagsOnly = t.op == fpu_cases::kCompare || t.op == fpu_cases::kTest;
        if (!flagsOnly && !(r.exc & enable & 0x64)) want.fp[destination] = r.x;
        want.fpsr = (want.fpsr & 0x00ffffff) | (flagsOnly ? (uint32_t)r.bits << 24 : codesOf(r.x));
        // kUnchanged can also be the quotient. It is one unless the result is a NAN, as after SNAN and OPERR
        const bool divides = t.op == fpu_cases::kRem || t.op == fpu_cases::kMod;
        if (divides && !(codesOf(r.x) & 0x01000000)) {
            want.fpsr = (want.fpsr & 0xff00ffff) | (uint32_t)r.quotient << 16;
        }
        if (!same(want, stateOf(fpu))) {
            printf("  operation %02x: src %04x %016llx dst %04x %016llx FPCR %x\n", code, t.src.signExp,
                   (unsigned long long)t.src.mant, t.dst.signExp, (unsigned long long)t.dst.mant, (unsigned)want.fpcr);
            failures++;
        }
    }
    for (const auto& c : kCodes) {
        if (count[c.op] < 1000) {
            printf("  operation %02x: only %d cases\n", c.code, count[c.op]);
            failures++;
        }
    }
}

// Operands in memory formats: 5 and -3 where possible, and the upper part of the long word for B and W
void testLoadFormats() {
    const struct {
        int format;
        uint32_t data[3];
        uint16_t signExp;
        uint64_t mant;
        uint32_t exc;
    } kLoads[] = {
        {0, {0xfffffffd, 1, 1}, 0xc000, 0xc000000000000000ULL, 0},
        {1, {0xc0400000, 1, 1}, 0xc000, 0xc000000000000000ULL, 0},
        {2, {0xc0001234, 0xc0000000, 1}, 0xc000, 0xc000000000000001ULL, 0},
        {3, {0x80000003, 0, 0}, 0xc000, 0xc000000000000000ULL, 0},          // -3
        {3, {0x40010001, 0, 0}, 0x3ffb, 0xccccccccccccccccULL + 1, 0x01},  // 0.1: INEX1
        {4, {0xfffd7fff, 1, 1}, 0xc000, 0xc000000000000000ULL, 0},
        {5, {0xc0080000, 0x00000000, 1}, 0xc000, 0xc000000000000000ULL, 0},
        {5, {0xc0080000, 0x00000001, 1}, 0xc000, 0xc000000000000800ULL, 0},
        {6, {0xfd7fffff, 1, 1}, 0xc000, 0xc000000000000000ULL, 0},
    };
    for (const auto& l : kLoads) {
        Fpu fpu;
        uint32_t data[3] = {l.data[0], l.data[1], l.data[2]};
        CHECK_EQ(runWord(fpu, (uint16_t)(0x4000 | l.format << 10 | 5 << 7), data), 0); // FMOVE <ea>,FP5
        const FpuState s = stateOf(fpu);
        CHECK_EQ(s.fp[5].signExp, l.signExp);
        CHECK_EQ(s.fp[5].mant, l.mant);
        CHECK_EQ(s.fpsr >> 8 & 0xff, l.exc);
        // As the source of a subtraction: 0 - x
        set(fpu, 5, kZeroX);
        runWord(fpu, (uint16_t)(0x4028 | l.format << 10 | 5 << 7), data);
        CHECK_EQ(stateOf(fpu).fp[5].signExp, l.signExp ^ 0x8000);
    }
    // INEX1 of the conversion and INEX2 of the operation come together
    Fpu fpu;
    uint32_t tenth[3] = {0x40010001, 0, 0};
    writeControl(fpu, 0x40, 0, 0); // single precision
    runWord(fpu, 0x4c00, tenth);
    CHECK_EQ(stateOf(fpu).fpsr, 0x00000308);
    // FMOVECR: pi, with the offset in all seven bits
    writeControl(fpu, 0, 0x04550000, 0);
    runWord(fpu, 0x5c00 | 3 << 7);
    CHECK_EQ(equal(stateOf(fpu).fp[3], Extended{0x4000, 0xc90fdaa22168c235ULL}), 1);
    CHECK_EQ(stateOf(fpu).fpsr, 0x00550208);
    runWord(fpu, 0x5c32 | 3 << 7); // 10^0
    CHECK_EQ(equal(stateOf(fpu).fp[3], Extended{0x3fff, kOne}), 1);
    runWord(fpu, 0x5c72 | 3 << 7); // not in the manual: 0
    CHECK_EQ(stateOf(fpu).fpsr & 0x0f000000, 0x04000000);
}

void testStoreFormats() {
    const Extended x = {0xc001, 0xb000000000000000ULL}; // -5.5
    const struct {
        uint16_t word;
        uint32_t data[3];
        uint32_t exc;
    } kStores[] = {
        {0x6000, {0xfffffffa, 0, 0}, 0x02}, // -6, to nearest even
        {0x6400, {0xc0b00000, 0, 0}, 0},
        {0x6800, {0xc0010000, 0xb0000000, 0}, 0},
        {0x6c02, {0x80000005, 0x50000000, 0}, 0},    // P{#2}
        {0x6c01, {0x80000006, 0, 0}, 0x02},          // P{#1}
        {0x6c7f, {0x80000005, 0x50000000, 0}, 0},    // P{#-1}: one digit after the decimal point
        {0x6c40, {0x80000005, 0x50000000, 0}, 0},    // P{#-64}, the smallest k-factor
        {0x7000, {0xfffa0000, 0, 0}, 0x02},
        {0x7400, {0xc0160000, 0, 0}, 0},
        {0x7800, {0xfa000000, 0, 0}, 0x02},
        {0x7c30, {0x80000005, 0x50000000, 0}, 0},    // P{D3} with $ffffff82: only the lower 7 bits, 2
    };
    for (const auto& st : kStores) {
        Fpu fpu;
        set(fpu, 6, x);
        writeControl(fpu, 0, 0x0a550000, 0);
        const FpuState before = stateOf(fpu);
        uint32_t data[3] = {0xdead, 0xdead, 0xdead};
        CHECK_EQ(runWord(fpu, (uint16_t)(st.word | 6 << 7), data, 0xffffff82), 0);
        for (int i = 0; i < 3; i++) CHECK_EQ(data[i], st.data[i]);
        FpuState want = before; // condition codes and quotient stay
        want.fpsr |= st.exc << 8 | accruedOf(st.exc);
        if (st.exc) want.exceptional = x;
        CHECK_EQ(same(want, stateOf(fpu)), 1);
    }
    // An enabled exception: the operand is stored, the exception is returned at once and not again
    Fpu fpu;
    set(fpu, 0, kInfX);
    writeControl(fpu, 0x2000, 0, 0);
    uint32_t data[3];
    CHECK_EQ(runWord(fpu, 0x6000, data), kVectorOperandError);
    CHECK_EQ(data[0], 0x7fffffff);
    CHECK_EQ(stateOf(fpu).fpiar, kAddress);
    CHECK_EQ(fpu.pendingException(), 0);
}

void testExceptions() {
    Fpu fpu;
    runWord(fpu, 0x0000);
    CHECK_EQ(stateOf(fpu).used, 1);
    // A pending exception is reported by the next instruction, which does nothing (UM 7-16)
    set(fpu, 1, kZeroX);
    set(fpu, 2, Extended{0x3fff, kOne});
    writeControl(fpu, 0x0400, 0, 0); // DZ
    const uint16_t divide = 1 << 10 | 2 << 7 | 0x20;
    CHECK_EQ(runWord(fpu, divide), 0);
    CHECK_EQ(fpu.pendingException(), kVectorDivideByZero);
    CHECK_EQ(equal(stateOf(fpu).fp[2], Extended{0x3fff, kOne}), 1);
    const FpuState pending = stateOf(fpu);
    bool result = true;
    uint32_t data[3] = {0, 0, 0};
    CHECK_EQ(fpu.execute(fpu.decode(0x0000), 1, 0, data), kVectorDivideByZero);
    CHECK_EQ(fpu.execute(fpu.decode(0x4000), 1, 0, data), kVectorDivideByZero);
    CHECK_EQ(fpu.execute(fpu.decode(0x6000), 1, 0, data), kVectorDivideByZero);
    CHECK_EQ(fpu.execute(fpu.decode(0x2000), 1, 0, data), kVectorDivideByZero); // before the line F exception
    CHECK_EQ(fpu.condition(0, 1, result), kVectorDivideByZero);
    CHECK_EQ(same(pending, stateOf(fpu)), 1);
    // Moves of control registers and FMOVEM work and leave it
    CHECK_EQ(runWord(fpu, 0xbc00, data), 0);
    CHECK_EQ(data[0], 0x0400);
    uint8_t list[8];
    CHECK_EQ(fpu.registerList(fpu.decode(0xf0ff), 0, list), 8);
    CHECK_EQ(fpu.pendingException(), kVectorDivideByZero);
    fpu.acknowledgeException();
    CHECK_EQ(fpu.pendingException(), 0);
    CHECK_EQ(fpu.condition(0x0f, 1, result), 0);
    CHECK_EQ(result, 1);

    // execute() does not do FMOVEM
    const FpuState before = stateOf(fpu);
    CHECK_EQ(runWord(fpu, 0xd0ff, data), 0);
    CHECK_EQ(runWord(fpu, 0xf0ff, data), 0);
    CHECK_EQ(same(before, stateOf(fpu)), 1);

    // Illegal commands: line F, the address in FPIAR, nothing else, also not "used"
    static const uint16_t kIllegalWords[] = {0x0040, 0x2000, 0x3fff, 0x4040};
    for (uint16_t w : kIllegalWords) {
        fpu.reset();
        FpuState want = stateOf(fpu);
        want.fpiar = kAddress;
        CHECK_EQ(runWord(fpu, w), kVectorLineF);
        CHECK_EQ(same(want, stateOf(fpu)), 1);
    }

    // Results with the exception enabled: SNAN, OPERR and DZ leave the register, the others store the result. The
    // condition codes are those of the result in either case (UM 2-4)
    const struct {
        int code;
        Extended dst, src;
        uint32_t enable;
        int vector;
        bool stored;
        uint32_t codes;
    } kTraps[] = {
        {0x22, kZeroX, kSnanX, 0x4000, 54, false, 1},
        {0x22, kZeroX, kSnanX, 0x2000, 0, true, 1},
        {0x38, kZeroX, kSnanX, 0x4000, 54, false, 1}, // FCMP and FTST too
        {0x3a, kZeroX, kSnanX, 0x4000, 54, false, 1},
        {0x04, kZeroX, {0xbfff, kOne}, 0x2000, 52, false, 1},
        {0x20, {0x3fff, kOne}, kZeroX, 0x0400, 50, false, 2},
        {0x23, kLargest, kLargest, 0x1000, 53, true, 2},
        {0x23, kLargest, kLargest, 0x0200, 49, true, 2},       // overflow causes the inexact exception too
        {0x23, kLargest, kLargest, 0x0100, 0, true, 2},        // but only that of INEX2
        {0x23, kSmallest, {0x3ffe, kOne}, 0x0800, 51, true, 0},
        {0x23, kSmallest, {0x3ffe, kOne}, 0x0200, 0, true, 0}, // exact
        {0x20, {0x3fff, kOne}, {0x4000, 0xc000000000000000ULL}, 0x0200, 49, true, 0},
        {0x20, {0x3fff, kOne}, {0x4000, 0xc000000000000000ULL}, 0x0100, 0, true, 0},
    };
    for (const auto& t : kTraps) {
        fpu.reset();
        set(fpu, 3, t.src);
        set(fpu, 4, t.dst);
        writeControl(fpu, t.enable, 0x0f330000, 0);
        CHECK_EQ(runWord(fpu, (uint16_t)(3 << 10 | 4 << 7 | t.code)), 0);
        const FpuState s = stateOf(fpu);
        CHECK_EQ(fpu.pendingException(), t.vector);
        CHECK_EQ(equal(s.fp[4], t.dst), !t.stored);
        CHECK_EQ(s.fpsr >> 24, t.codes);
    }
}

// The table that all models have in common
void testConditionCodes() {
    for (const fpu_codes::Case& t : fpu_codes::kCases) {
        const int before = failures;
        const bool store = t.word >> 13 == 3;
        Fpu fpu;
        set(fpu, 1, t.src);
        set(fpu, 2, t.dst);
        writeControl(fpu, t.fpcr, t.before, 0);
        uint32_t data[3] = {t.data[0], t.data[1], t.data[2]};
        CHECK_EQ(runWord(fpu, t.word, data), store ? t.mc68881.vector : 0);
        const FpuState s = stateOf(fpu);
        CHECK_EQ(fpu.pendingException(), store ? 0 : t.mc68881.vector);
        CHECK_EQ(s.fpsr, t.mc68881.after);
        CHECK_EQ(equal(s.fp[2], t.mc68881.stored ? t.result : t.dst), 1);
        CHECK_EQ(equal(s.fp[1], t.src), 1);
        if (failures != before) printf("  in \"%s\"\n", t.name);
    }
}

void testConditions() {
    // All predicates with all condition codes, against condition() of fpu_arith.h
    for (int p = 0; p < 64; p++) {
        for (uint32_t codes = 0; codes < 16; codes++) {
            Fpu fpu;
            writeControl(fpu, 0, codes << 24 | 0x00126640, 5);
            bool result = false;
            CHECK_EQ(fpu.condition((uint16_t)p, kAddress, result), 0); // bit 5 is ignored (UM 4-130)
            Context c = {kToNearest, kExtended, 0};
            CHECK_EQ(result, condition(c, p & 31, (uint8_t)codes));
            CHECK_EQ(c.exc, (p & 16) && (codes & 1) ? 0x80 : 0);
            // The other bits of EXC stay, and BSUN is only set
            CHECK_EQ(stateOf(fpu).fpsr, codes << 24 | 0x00126640 | (c.exc ? 0x8080 : 0));
            CHECK_EQ(stateOf(fpu).fpiar, 5);
        }
    }
    Fpu fpu;
    bool result = false;
    CHECK_EQ(fpu.condition(0, 0, result), 0); // FNOP
    CHECK_EQ(stateOf(fpu).used, 1);
    // BSUN enabled: the exception instead of the result, and again until the cause is gone (UM 6-6)
    writeControl(fpu, 0x8000, 0x01000000, 0);
    CHECK_EQ(fpu.condition(0x12, kAddress, result), kVectorBsun);
    CHECK_EQ(stateOf(fpu).fpiar, kAddress);
    CHECK_EQ(stateOf(fpu).fpsr, 0x01008080);
    CHECK_EQ(fpu.pendingException(), 0);
    CHECK_EQ(fpu.condition(0x12, kAddress, result), kVectorBsun);
    CHECK_EQ(fpu.condition(0x02, kAddress, result), 0); // no BSUN, and the old bit does not cause it
    CHECK_EQ(stateOf(fpu).fpsr, 0x01008080);
}

void testSincos() {
    Fpu fpu;
    const Extended x = {0x3fff, 0xc000000000000000ULL};
    Context c = {kToNearest, kExtended, 0};
    const Extended sine = m68k::fpu::sin(c, x), cosine = m68k::fpu::cos(c, x);
    set(fpu, 1, x);
    runWord(fpu, 1 << 10 | 2 << 7 | 0x35); // FSINCOS FP1,FP5:FP2
    CHECK_EQ(equal(stateOf(fpu).fp[2], sine), 1);
    CHECK_EQ(equal(stateOf(fpu).fp[5], cosine), 1);
    CHECK_EQ(stateOf(fpu).fpsr, 0x00000208);
    set(fpu, 2, kZeroX);
    runWord(fpu, 1 << 10 | 2 << 7 | 0x32); // the same register: the sine stays
    CHECK_EQ(equal(stateOf(fpu).fp[2], sine), 1);
    set(fpu, 2, kZeroX);
    runWord(fpu, 1 << 10 | 2 << 7 | 0x31); // the operand is read first
    CHECK_EQ(equal(stateOf(fpu).fp[2], sine), 1);
    CHECK_EQ(equal(stateOf(fpu).fp[1], cosine), 1);
    // An exception without a result leaves both registers
    set(fpu, 1, kInfX);
    writeControl(fpu, 0x2000, 0, 0);
    runWord(fpu, 1 << 10 | 2 << 7 | 0x35);
    CHECK_EQ(fpu.pendingException(), kVectorOperandError);
    CHECK_EQ(equal(stateOf(fpu).fp[2], sine), 1);
    CHECK_EQ(equal(stateOf(fpu).fp[5], cosine), 1);
}

// Codes that the manual calls redundant without telling with which: a guess (docs/fpu.md)
void testRedundantCodes() {
    static const uint8_t kPairs[][2] = {{0x05, 0x04}, {0x07, 0x06}, {0x0b, 0x0a}, {0x13, 0x12}, {0x17, 0x16},
                                        {0x1b, 0x1a}, {0x29, 0x28}, {0x2a, 0x28}, {0x2b, 0x28}, {0x2c, 0x28},
                                        {0x2d, 0x28}, {0x2e, 0x28}, {0x2f, 0x28}, {0x39, 0x38}, {0x3b, 0x3a},
                                        {0x3c, 0x3a}, {0x3d, 0x3a}, {0x3e, 0x3a}, {0x3f, 0x3a}};
    for (const auto& pair : kPairs) {
        FpuState s[2];
        for (int i = 0; i < 2; i++) {
            Fpu fpu;
            set(fpu, 0, Extended{0x3fff, 0xc000000000000000ULL});
            set(fpu, 1, Extended{0x4001, 0xa000000000000000ULL});
            CHECK_EQ(runWord(fpu, (uint16_t)(0x0080 | pair[i])), 0); // FP0,FP1
            s[i] = stateOf(fpu);
        }
        CHECK_EQ(same(s[0], s[1]), 1);
    }
}

// A generated sequence, whose state goes to a second FPU before each step
void testSequence() {
    Fpu a;
    fpu_sequence::Generator g(2);
    int vectors[64] = {};
    for (int i = 0; i < 20000 && failures < 20; i++) {
        const fpu_sequence::Step step = g.next();
        const FpuState s = stateOf(a);
        Fpu b;
        CHECK_EQ(b.loadState(s), 1);
        const fpu_sequence::Result ra = run(a, step), rb = run(b, step);
        CHECK_EQ(fpu_sequence::add(0, ra), fpu_sequence::add(0, rb));
        CHECK_EQ(same(stateOf(a), stateOf(b)), 1);
        vectors[ra.vector & 63]++;
    }
    static const int kExpected[] = {0, 11, 48, 49, 50, 51, 52, 53, 54};
    for (int v : kExpected) CHECK_EQ(vectors[v] > 10, 1);
    CHECK_EQ(fpu_sequence::checksum(fpu_sequence::kSteps), fpu_sequence::kChecksum);
}

// The exceptional operand (UM 6-8 to 6-17)
void testExceptionalOperand() {
    Fpu fpu;
    // The source operand in extended precision, also if the exception is not enabled
    uint32_t data[3] = {0x7f800001, 0, 0}; // a signaling NAN in single precision
    runWord(fpu, 0x4422, data);            // FADD.S
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0x7fff, 0x8000010000000000ULL}), 1);
    set(fpu, 1, kOneX);
    data[0] = 0;
    runWord(fpu, 0x4020 | 1 << 7, data); // FDIV.L #0,FP1
    CHECK_EQ(equal(fpu.exceptionalOperand(), kZeroX), 1);
    set(fpu, 1, Extended{0xc000, kOne});
    runWord(fpu, 1 << 10 | 0x04); // FSQRT of -2
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0xc000, kOne}), 1);
    // An instruction without an exception leaves it
    set(fpu, 2, kOneX);
    runWord(fpu, 2 << 10 | 0x04);
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0xc000, kOne}), 1);
    // A store: the register, or the rounded number
    set(fpu, 3, kInfX);
    runWord(fpu, 0x6000 | 3 << 7, data);
    CHECK_EQ(equal(fpu.exceptionalOperand(), kInfX), 1);
    set(fpu, 3, kLargest);
    runWord(fpu, 0x6400 | 3 << 7, data); // to single precision
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0x7fff, kOne}), 1);
    // FMOVECR: the constant, as the inexact result; one above the range of the precision does not overflow
    writeControl(fpu, 0, 0, 0);
    runWord(fpu, 0x5c00); // pi
    CHECK_EQ(equal(fpu.exceptionalOperand(), stateOf(fpu).fp[0]), 1);
    writeControl(fpu, 0x1040, 0, 0); // single precision
    runWord(fpu, 0x5c39);            // 10^64
    CHECK_EQ(fpu.pendingException(), kNoException);
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0x40d3, 0xc2781f0000000000ULL}), 1);
    fpu.reset();
    CHECK_EQ(equal(fpu.exceptionalOperand(), Extended{0x7fff, ~(uint64_t)0}), 1);
}

// FATANH.X of 1 and -1 as measured on an MC68882, in the four rounding modes: the opposite signs of the manuals
void testMeasuredPoles() {
    for (uint32_t mode = 0; mode < 0x40; mode += 0x10) {
        for (int negative = 0; negative < 2; negative++) {
            Fpu fpu;
            writeControl(fpu, mode, 0, 0);
            uint32_t data[3] = {negative ? 0xbfff0000 : 0x3fff0000, 0x80000000, 0};
            CHECK_EQ(runWord(fpu, 0x480d, data), 0); // FATANH.X <ea>,FP0
            const FpuState s = stateOf(fpu);
            CHECK_EQ(equal(s.fp[0], Extended{(uint16_t)(negative ? 0xffff : 0x7fff), 0}), 1);
            CHECK_EQ(s.fpsr, negative ? 0x0a000410 : 0x02000410);
        }
    }
}

// EXC and ENABLE decide at the time of the report which exception is pending (UM 6-33, 6-34)
void testPendingVector() {
    Fpu fpu;
    const uint16_t divide = 1 << 10 | 2 << 7 | 0x20;
    for (int i = 0; i < 2; i++) {
        set(fpu, 1, kZeroX);
        set(fpu, 2, kOneX);
        writeControl(fpu, 0x0400, 0, 0);
        runWord(fpu, divide);
        CHECK_EQ(fpu.pendingException(), kVectorDivideByZero);
        writeControl(fpu, 0x4400, 0x4400, 0); // a signaling NAN as well, which has priority
        CHECK_EQ(fpu.pendingException(), kVectorSignalingNan);
        CHECK_EQ(runWord(fpu, 0x0000), kVectorSignalingNan);
        writeControl(fpu, 0, 0x4400, 0); // none enabled: nothing to report, and the next instruction runs
        CHECK_EQ(fpu.pendingException(), 0);
        CHECK_EQ(stateOf(fpu).pending, 1);
        set(fpu, 0, kOneX);
        bool result;
        if (i == 0) {
            CHECK_EQ(runWord(fpu, 0x0080), 0); // FMOVE FP0,FP1
            CHECK_EQ(equal(stateOf(fpu).fp[1], kOneX), 1);
        } else {
            CHECK_EQ(fpu.condition(0, 0, result), 0);
        }
        // It is gone for good
        CHECK_EQ(stateOf(fpu).pending, 0);
        writeControl(fpu, 0xff00, 0xff00, 0);
        CHECK_EQ(fpu.pendingException(), 0);
    }
    // The same with a store
    FpuState s = stateOf(fpu);
    s.pending = 1;
    s.fpcr = 0;
    CHECK_EQ(fpu.loadState(s), 1);
    uint32_t data[3];
    CHECK_EQ(runWord(fpu, 0x6000, data), 0);
    CHECK_EQ(stateOf(fpu).pending, 0);
    // An exception made by software: only BSUN cannot come from an arithmetic instruction
    s.fpcr = s.fpsr = 0x8000;
    CHECK_EQ(fpu.loadState(s), 1);
    CHECK_EQ(runWord(fpu, 0x0000), kVectorBsun);
}

} // namespace

int main() {
    testReset();
    testDecode();
    testControlRegisters();
    testRegisters();
    testState();
    testOperations();
    testLoadFormats();
    testStoreFormats();
    testExceptions();
    testConditionCodes();
    testConditions();
    testSincos();
    testRedundantCodes();
    testExceptionalOperand();
    testMeasuredPoles();
    testPendingVector();
    testSequence();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("OK\n");
    return 0;
}
