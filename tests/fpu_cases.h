// Operands and generated operands for the tests of the FPUs that are on the chip of a CPU (fpu_040_test.cpp and
// fpu_060_test.cpp). The page numbers are those of fpu_040_model.h.
#pragma once
#include "fpu_040_model.h"

namespace fpu_cases {

using m68k::fpu::Extended;

const uint64_t kOne = 0x8000000000000000ULL;

struct Words {
    uint32_t w[3];
};

inline Words wordsOf(Extended x) {
    return Words{{(uint32_t)x.signExp << 16, (uint32_t)(x.mant >> 32), (uint32_t)x.mant}};
}

// Bytes of an operand by its format (PRM 5-27, 5-79)
const uint8_t kLengths[8] = {4, 4, 12, 12, 2, 8, 1, 12};

const Extended kOperands[] = {
    {0x3fff, kOne}, {0xc000, 0xc000000000000000ULL},           // 1, -3
    {0x4000, 0xaaaaaaaaaaaaaaabULL},                           // needs all 64 bits
    {0x7ffe, ~(uint64_t)0}, {0x8000, kOne},                    // the largest; the smallest normalized, exponent 0
    {0x3fff + 128, 0xc000000000000000ULL}, {0x3fff - 127, 0xc000000000000001ULL}, // not single
    {0x3fff + 1024, kOne}, {0xbfff - 1023, kOne},              // not double
    {0, 0}, {0x8000, 0},                                       // zeros
    {0x7fff, 0}, {0xffff, 0}, {0x7fff, kOne},                  // infinities
    {0x7fff, 0xc000000000000001ULL}, {0xffff, 0x4000000000000000ULL}, // nonsignaling NANs
    {0x7fff, 0x8123456789abcdefULL}, {0xffff, 0x0000000000000001ULL}, // signaling NANs
    {0, 0x7fffffffffffffffULL}, {0x8000, 1},                   // denormalized
    {0x3fff, 0x7fffffffffffffffULL}, {0xc000, 1}, {0x0001, 0}, // unnormalized. Choice: also a mantissa of zero
};
const int kOperandCount = (int)(sizeof kOperands / sizeof kOperands[0]);

const struct {
    int format;
    uint32_t data[3];
} kMemory[] = {
    {0, {0, 9, 9}},          {0, {0x80000000, 9, 9}},          {0, {0x7fffffff, 9, 9}},
    {4, {0x8000ffff, 9, 9}}, {4, {0x0000ffff, 9, 9}},          {6, {0xffffffff, 9, 9}},
    {6, {0x00ffffff, 9, 9}}, {1, {0x3f800000, 9, 9}},          {1, {0x80800000, 9, 9}}, // the smallest normalized
    {1, {0x80000000, 9, 9}}, {1, {0xff800000, 9, 9}},          {1, {0x7fc00001, 9, 9}},
    {1, {0xff800001, 9, 9}}, {1, {0x00000001, 9, 9}},          {1, {0x807fffff, 9, 9}},
    {5, {0xbff00000, 1, 9}}, {5, {0x00100000, 0, 9}},          {5, {0x00000000, 0, 9}},
    {5, {0x7ff00000, 0, 9}}, {5, {0xfff80000, 1, 9}},          {5, {0x7ff00000, 1, 9}}, // signaling: the last bit
    {5, {0x00000000, 1, 9}}, {5, {0x800fffff, 0xffffffff, 9}},
    {3, {0x00000003, 0, 0}}, {3, {0xc0011234, 0x56789012, 0x34567890}}, {3, {0x7fff0000, 0, 1}},
    {3, {0, 0, 0}},
};

// Around the limits of the integers and of single and double precision
const Extended kMore[] = {
    {0x4005, 0xfe00000000000000ULL}, {0x4005, 0xff00000000000000ULL}, {0x4006, kOne},            // 127, 127.5, 128
    {0xc005, 0xff00000000000000ULL}, {0xc005, 0xfeffffffffffffffULL}, {0xc006, kOne},            // -127.5, -128
    // -128.5, -129
    {0xc006, 0x8080000000000000ULL}, {0xc006, 0x8080000000000001ULL}, {0xc006, 0x8100000000000000ULL},
    {0xc00d, 0xfffeffffffffffffULL}, {0xc00d, 0xffff000000000000ULL}, {0xc00e, kOne},            // -32767.5, -32768
    {0xc00e, 0x8000800000000000ULL}, {0xc00e, 0x8001000000000000ULL}, {0x400d, 0xfffe000000000000ULL},
    // -2^31 + 0.5, -2^31
    {0xc01d, 0xfffffffeffffffffULL}, {0xc01d, 0xffffffff00000000ULL}, {0xc01e, kOne},
    {0xc01e, 0x8000000080000000ULL}, {0xc01e, 0x8000000100000000ULL}, {0x401d, 0xfffffffe00000000ULL},
    {0x3ffe, kOne}, {0xbffe, kOne}, {0x3ffe, 0x8000000000000001ULL}, {0x3fff, 0xc000000000000000ULL}, // 0.5, 1.5
    {0x3000, kOne}, {0xb000, kOne}, {0x403e, kOne}, {0x4025, ~(uint64_t)0},
    {0x3fff + 127, 0xffffff7fffffffffULL}, {0x3fff + 127, 0xffffff8000000000ULL},                 // single
    {0xbfff - 126, kOne}, {0x3fff - 127, kOne}, {0xbfff - 149, kOne}, {0x3fff - 150, kOne},
    {0x3fff - 151, ~(uint64_t)0},
    // rounds to 2^-126
    {0x3fff - 127, ~(uint64_t)0},
    {0x3fff + 1023, 0xfffffffffffffbffULL}, {0x3fff + 1023, 0xfffffffffffffc00ULL},               // double
    {0xbfff - 1022, kOne}, {0x3fff - 1023, kOne}, {0xbfff - 1074, kOne}, {0x3fff - 1075, kOne},
    {0x3fff - 1023, ~(uint64_t)0},
};
const int kMoreCount = (int)(sizeof kMore / sizeof kMore[0]);

// Operands near the limits of the formats
class Generator {
public:
    explicit Generator(uint64_t seed) : state_(seed) {}
    uint32_t below(uint32_t n) { return (uint32_t)((random() >> 32) % n); }
    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }

    uint64_t mantissa() {
        uint64_t m = random();
        const uint32_t n = below(63);
        switch (below(6)) {
        case 0: m = 0; break;
        case 1: m &= ~(uint64_t)0 << (1 + n); break; // few bits
        case 2: m |= ~(uint64_t)0 >> (1 + n); break; // ones at the end
        case 3: {                                    // near a tie of 24, 53 bits
            const int bits = below(2) ? 24 : 53;
            m = (m >> (64 - bits) << (64 - bits)) + ((uint64_t)1 << (63 - bits));
            m += below(3);
            m -= 1;
            break;
        }
        default: break;
        }
        return m | kOne;
    }

    // Biased, near a limit of a format in most cases
    int exponent() {
        static const int kLimits[] = {0,      0x3fff - 1022, 0x3fff - 126,  0x3fff,
                                      0x3fff, 0x3fff + 127,  0x3fff + 1023, 0x7ffe};
        const uint32_t i = below(9);
        return i == 8 ? (int)below(0x7fff) : kLimits[i] + (int)below(9) - 4;
    }

    Extended operand() {
        const uint32_t how = below(40);
        if (how < (uint32_t)kOperandCount / 2) return kOperands[below((uint32_t)kOperandCount)];
        return number(exponent());
    }
    Extended number(int exp) {
        const int e = exp < 0 ? 0 : exp > 0x7ffe ? 0x7ffe : exp;
        const uint64_t m = mantissa();
        return Extended{(uint16_t)((below(2) ? 0x8000 : 0) | e), m};
    }

    // A source for dst so that the exponent of the result is near a limit
    Extended partner(model040::Operation op, Extended dst) {
        const int target = exponent(), e = dst.signExp & 0x7fff;
        switch (op) {
        case model040::kMul:
        case model040::kSglMul: return number(target - e + 0x3fff);
        case model040::kDiv:
        case model040::kSglDiv: return number(e - target + 0x3fff);
        case model040::kAdd:
        case model040::kSub:
        case model040::kCmp: {
            Extended x = number(e - (int)below(below(2) ? 4 : 140));
            if (below(8) == 0) x = dst;
            if (below(8) == 0) x.mant = dst.mant ^ (uint64_t)1 << below(63);
            return x;
        }
        default: return operand();
        }
    }

    void memory(int format, Extended x, uint32_t d[3]) {
        const uint64_t r = random();
        d[0] = (uint32_t)(r >> 32);
        d[1] = (uint32_t)r;
        d[2] = (uint32_t)(r >> 16);
        const uint32_t special = below(4);
        if (format == 2) {
            d[0] = (uint32_t)x.signExp << 16 | (d[0] & 0xffff);
            d[1] = (uint32_t)(x.mant >> 32);
            d[2] = (uint32_t)x.mant;
        } else if (format == 1 && special == 0) {
            d[0] = (d[0] & 0x80000000) | (d[0] & 1 ? 0x7f800000 : 0) | (d[1] & 1 ? d[0] & 0x7fffff : 0);
        } else if (format == 5 && special == 0) {
            d[0] = (d[0] & 0x80000000) | (d[0] & 1 ? 0x7ff00000 : 0) | (d[0] & 2 ? d[0] & 0xfffff : 0);
            if (d[0] & 4) d[1] = 0;
        } else if (special == 1 && (format == 0 || format == 4 || format == 6)) {
            d[0] = below(2) ? 0 : 0x80000000;
        }
    }

private:
    uint64_t state_;
};

} // namespace fpu_cases
