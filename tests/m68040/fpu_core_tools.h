// What the tests of the FP instructions in the cores of the MC68040 and the MC68060 share: a bus that logs the accesses
// byte by byte and can fail at one, and the random operands and addressing modes.
#pragma once
#include "yac68k/m68k.h"

#include "fpu_core_model.h"

namespace fpucore {

// --- The bus

class Bus : public m68k::Bus {
public:
    Memory memory;
    m68k::Cpu* cpu = nullptr;
    static const int kLog = 1024;
    Access log[kLog];
    int count = 0;
    uint32_t order[64]; // the addresses of the writes
    int writes = 0;
    bool fail = false; // a bus error at the access to the byte at failAt
    bool failProgram = false; // in program space
    bool failWrites = false; // not at a read
    uint32_t failAt = 0;
    int atFailure = 0, programAtFailure = 0; // the lengths of the logs then
    Access program[kLog]; // reads in program space: instruction words
    int programCount = 0;

    void access(uint32_t a, int size, bool write, int fc, uint32_t v) {
        const bool inProgram = (fc & 3) == 2;
        for (int i = 0; i < size; i++) {
            if (fail && inProgram == failProgram && (write || !failWrites) && a + (uint32_t)i == failAt) {
                fail = false;
                atFailure = count;
                programAtFailure = programCount;
                cpu->busError(a, write, fc);
            }
        }
        for (int i = 0; i < size; i++) {
            const Access x = {a + (uint32_t)i, write, fc, (uint8_t)(v >> (8 * (size - 1 - i)))};
            if (inProgram && !write) {
                if (programCount < kLog) program[programCount++] = x;
            } else if (count < kLog) {
                log[count++] = x;
            }
        }
        if (write && writes < 64) order[writes++] = a;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        access(a, size, false, fc, 0);
        return memory.get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        access(a, size, true, fc, v);
        memory.put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

class Generator {
public:
    explicit Generator(uint64_t seed) : state_(seed) {}
    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }
    uint32_t word() { return (uint32_t)(random() >> 32); }
    uint32_t below(uint32_t n) { return word() % n; }
    bool chance(uint32_t n) { return below(n) == 0; }

    Extended operand() {
        static const Extended kSpecial[] = {{0, 0}, {0x8000, 0}, {0x7fff, 0}, {0xffff, 0}, {0x7fff, 0x8000000000000001ULL},
                                            {0xffff, 0xc000000000000000ULL}, {0, 1}, {0x3fff, 1}, {0x7ffe, ~(uint64_t)0},
                                            {1, 0x8000000000000000ULL}};
        if (chance(3)) return kSpecial[below(10)];
        uint64_t m = random();
        if (below(2)) m &= ~(uint64_t)0 << (40 + below(23));
        const uint16_t sign = below(2) ? 0x8000 : 0;
        const uint32_t near = 0x3fff - 8 + below(48);
        const uint32_t exp = chance(4) ? below(0x7fff) : near;
        return Extended{(uint16_t)(sign | exp), m | (uint64_t)1 << 63};
    }

private:
    uint64_t state_;
};

struct Program {
    uint16_t w[16];
    int n;
    void add(uint32_t v) { w[n++] = (uint16_t)v; }
};

// The extension words of a mode; op gets the mode
inline void addMode(Generator& g, Program& p, int col, int size) {
    const uint32_t reg = g.below(8);
    p.w[0] = (uint16_t)(p.w[0] | (col < 7 ? (uint32_t)col << 3 | reg : 0x38 | (uint32_t)(col - 7)));
    switch (col) {
    case kDisplacement:
    case kShort:
    case kPcDisplacement: p.add(g.word()); break;
    case kLong:
        p.add(g.word());
        p.add(g.word());
        break;
    case kIndexed:
    case kPcIndexed: {
        uint32_t e = g.word() & 0xffff;
        if (e & 0x0100) { // the defined full formats (PRM Table 2-2), with something left to add
            e &= ~8u;
            if (!(e & 0x30)) e |= 0x20;
            if ((e & 7) == 4 || ((e & 0x40) && (e & 4))) e &= ~4u;
            if ((e & 0xf0) == 0xd0) e |= 0x30;
        }
        p.add(e);
        if (!(e & 0x0100)) break;
        const uint32_t sizes[] = {e >> 4 & 3, e & 7 ? e & 3 : 0};
        for (uint32_t s : sizes) {
            for (uint32_t i = 1; i < s; i++) p.add(g.word());
        }
        break;
    }
    case kNumber:
        for (int i = 0; i < size; i += 2) p.add(g.word());
        break;
    default: break;
    }
}

inline int pick(Generator& g, unsigned modes) { // one of the modes, or now and then any
    for (;;) {
        const int col = (int)g.below(12);
        if ((modes >> col & 1) || g.chance(40)) return col;
    }
}

const int kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};

} // namespace fpucore
