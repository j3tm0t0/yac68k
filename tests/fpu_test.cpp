// Tests of src/fpu.cpp, the registers and command words of the MC68881, with cases derived from the MC68881/MC68882
// User's Manual (UM).
#include <stdio.h>

#include "../src/fpu.h"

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
    return a.version == b.version && a.fpcr == b.fpcr && a.fpsr == b.fpsr && a.fpiar == b.fpiar && a.used == b.used;
}

void writeControl(Fpu& fpu, uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    uint32_t data[3] = {fpcr, fpsr, fpiar};
    fpu.execute(fpu.decode(0x9c00), data); // FMOVEM.L <ea>,FPCR/FPSR/FPIAR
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
    fpu.execute(fpu.decode(0xbc00), data);
    CHECK_EQ(data[0], 0x0000fff0);
    CHECK_EQ(data[1], 0x0ffffff8);
    CHECK_EQ(data[2], 0xffffffff);
    // Every list in both directions, in the order FPCR, FPSR, FPIAR
    for (int list = 0; list < 8; list++) {
        const int chosen = list ? list : 1;
        writeControl(fpu, 0x1230, 0x4567800, 0x89abcdef);
        uint32_t in[3] = {0x10, 0x20, 0x40}, want[3] = {0x1230, 0x4567800, 0x89abcdef};
        fpu.execute(fpu.decode((uint16_t)(0x8000 | list << 10)), in);
        int n = 0;
        for (int i = 0; i < 3; i++) {
            if (chosen & (4 >> i)) want[i] = in[n++];
        }
        const FpuState s = stateOf(fpu);
        CHECK_EQ(s.fpcr, want[0]);
        CHECK_EQ(s.fpsr, want[1]);
        CHECK_EQ(s.fpiar, want[2]);
        uint32_t out[3] = {0xdead, 0xdead, 0xdead};
        fpu.execute(fpu.decode((uint16_t)(0xa000 | list << 10)), out);
        n = 0;
        for (int i = 0; i < 3; i++) {
            if (chosen & (4 >> i)) CHECK_EQ(out[n++], want[i]);
        }
        while (n < 3) CHECK_EQ(out[n++], 0xdead);
        CHECK_EQ(same(s, stateOf(fpu)), 1);
    }
    // The arithmetic is not connected yet
    const FpuState s = stateOf(fpu);
    fpu.execute(fpu.decode(0x0000), data);
    CHECK_EQ(same(s, stateOf(fpu)), 1);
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
    CHECK_EQ(same(clean, stateOf(b)), 1);
}

} // namespace

int main() {
    testReset();
    testDecode();
    testControlRegisters();
    testRegisters();
    testState();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("OK\n");
    return 0;
}
