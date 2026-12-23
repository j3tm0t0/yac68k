// Generated test cases for src/fpu_arith.cpp. fpu_oracle_test.cpp checks them against GNU MPFR; fpu_arith_test.cpp and
// the bare-metal test compare a checksum of the same results, so that platforms without MPFR are covered as well.
// Freestanding: no libc.
#pragma once
#include <stdint.h>

#include "../src/fpu_arith.h"

namespace fpu_cases {

using m68k::fpu::Extended;

enum Op {
    kMove, kToSingle, kToDouble, kToExtended, kToByte, kToWord, kToLong, kFromSingle, kFromDouble, kFromLong,
    kAdd, kSub, kMul, kCompare,
    kDiv, kSqrt, kRem, kMod,
    kAbs, kNeg, kInt, kIntrz, kGetExp, kGetMan, kScale, kSglMul, kSglDiv,
    kTest, kConstant,
    kFromPacked, kToPacked,
    kEtox, kEtoxm1, kTwotox, kTentox, kSinh, kCosh, kTanh,
    kLogn, kLognp1, kLog2, kLog10, kAtanh, kAtan, kAsin, kAcos,
    kSin, kCos, kTan,
    kOps
};

struct Case {
    Op op;
    m68k::fpu::Rounding rounding;
    m68k::fpu::Precision precision;
    Extended dst, src; // the monadic operations use src only
    uint64_t bits;     // operand of kFrom..., offset of kConstant
    uint32_t first;    // first long word of kFromPacked (the others are in bits), k-factor + 64 of kToPacked
};

struct Result {
    Extended x;       // in an FP register or stored as X; the mantissa is the first long word of kToPacked
    uint64_t bits;    // stored in another format, or condition codes
    uint8_t exc;
    uint8_t quotient; // kUnchanged if the operation did not set it
    Extended exceptional; // of the context; 0 without an overflow or underflow. Not in the checksum
};

const uint8_t kUnchanged = 0x55;

inline Result run(const Case& t) {
    using namespace m68k::fpu;
    Context c = {t.rounding, t.precision, 0};
    Result r; // an initializer can become a call of memset
    r.x = Extended{0, 0};
    r.bits = 0;
    r.quotient = kUnchanged;
    switch (t.op) {
    case kMove: r.x = move(c, t.src); break;
    case kToSingle: r.bits = toSingle(c, t.src); break;
    case kToDouble: r.bits = toDouble(c, t.src); break;
    case kToExtended: r.x = toExtended(c, t.src); break;
    case kToByte: r.bits = toInteger(c, t.src, 8); break;
    case kToWord: r.bits = toInteger(c, t.src, 16); break;
    case kToLong: r.bits = toInteger(c, t.src, 32); break;
    case kFromSingle: r.x = fromSingle((uint32_t)t.bits); break;
    case kFromDouble: r.x = fromDouble(t.bits); break;
    case kFromLong: r.x = fromInteger((int32_t)(uint32_t)t.bits); break;
    case kAdd: r.x = add(c, t.dst, t.src); break;
    case kSub: r.x = sub(c, t.dst, t.src); break;
    case kMul: r.x = mul(c, t.dst, t.src); break;
    case kDiv: r.x = div(c, t.dst, t.src); break;
    case kSqrt: r.x = sqrt(c, t.src); break;
    case kCompare: r.bits = compare(c, t.dst, t.src); break;
    case kRem: r.x = remainder(c, t.dst, t.src, true, r.quotient); break;
    case kMod: r.x = remainder(c, t.dst, t.src, false, r.quotient); break;
    case kAbs: r.x = absolute(c, t.src); break;
    case kNeg: r.x = negate(c, t.src); break;
    case kInt: r.x = integerPart(c, t.src); break;
    case kIntrz: r.x = truncate(c, t.src); break;
    case kGetExp: r.x = getExponent(c, t.src); break;
    case kGetMan: r.x = getMantissa(c, t.src); break;
    case kScale: r.x = scale(c, t.dst, t.src); break;
    case kSglMul: r.x = singleMul(c, t.dst, t.src); break;
    case kSglDiv: r.x = singleDiv(c, t.dst, t.src); break;
    case kTest: r.bits = test(c, t.src); break;
    case kConstant: r.x = romConstant(c, (int)t.bits); break;
    case kFromPacked: {
        const uint32_t p[3] = {t.first, (uint32_t)(t.bits >> 32), (uint32_t)t.bits};
        r.x = fromPacked(c, p);
        break;
    }
    case kToPacked: {
        uint32_t p[3];
        toPacked(c, t.src, (int)t.first - 64, p);
        r.x.mant = p[0];
        r.bits = (uint64_t)p[1] << 32 | p[2];
        break;
    }
    case kEtox: r.x = etox(c, t.src); break;
    case kEtoxm1: r.x = etoxm1(c, t.src); break;
    case kTwotox: r.x = twotox(c, t.src); break;
    case kTentox: r.x = tentox(c, t.src); break;
    case kSinh: r.x = m68k::fpu::sinh(c, t.src); break;
    case kCosh: r.x = m68k::fpu::cosh(c, t.src); break;
    case kTanh: r.x = m68k::fpu::tanh(c, t.src); break;
    case kLogn: r.x = m68k::fpu::logn(c, t.src); break;
    case kLognp1: r.x = m68k::fpu::lognp1(c, t.src); break;
    case kLog2: r.x = m68k::fpu::log2(c, t.src); break;
    case kLog10: r.x = m68k::fpu::log10(c, t.src); break;
    case kAtanh: r.x = m68k::fpu::atanh(c, t.src); break;
    case kAtan: r.x = m68k::fpu::atan(c, t.src); break;
    case kAsin: r.x = m68k::fpu::asin(c, t.src); break;
    case kAcos: r.x = m68k::fpu::acos(c, t.src); break;
    case kSin: r.x = m68k::fpu::sin(c, t.src); break;
    case kCos: r.x = m68k::fpu::cos(c, t.src); break;
    case kTan: r.x = m68k::fpu::tan(c, t.src); break;
    default: break;
    }
    r.exc = c.exc;
    r.exceptional = c.exceptional;
    return r;
}

// Plain random operands almost never give ties, exact results or results near the limits of a format, so most
// operands are built for one of these.
class Generator {
public:
    explicit Generator(uint64_t seed) : state_(seed ? seed : 1) {}

    Case next() {
        Case t;
        t.op = (Op)below(kOps);
        t.rounding = (m68k::fpu::Rounding)below(4);
        t.precision = (m68k::fpu::Precision)below(3);
        t.dst = operand();
        t.src = operand();
        t.bits = shortFormat(t.op);
        t.first = 0;
        if (t.op == kFromPacked) packed(t);
        const uint32_t how = below(8);
        if (t.op == kToPacked) {
            toDecimal(t, how);
        } else if (t.op >= kEtox) {
            forFunction(t, how);
        } else if (how < 3) {
            relate(t);
        } else if (how == 3) {
            construct(t);
        }
        if (t.op >= kToByte && t.op <= kToLong && below(4)) {
            // Around the range of the integers
            setExp(t.src, (int)(0x3fff - 3 + below(38)));
        }
        return t;
    }

private:
    uint64_t state_;

    uint64_t random() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }
    uint32_t below(uint32_t n) { return (uint32_t)((random() >> 32) % n); }
    // Never use two random numbers in one expression: the order of the calls would not be defined.
    // random() >> (first to first + n - 1)
    uint64_t shifted(uint32_t first, uint32_t n) {
        const uint64_t v = random();
        return v >> (first + below(n));
    }
    // m, or the number before or after it
    uint64_t near(uint64_t m) { return m + below(3) - 1; }

    // Infinities and NANs stay as they are
    static void setExp(Extended& x, int exp) {
        if ((x.signExp & 0x7fff) == 0x7fff) return;
        if (exp < 0) exp = 0;
        if (exp > 0x7ffe) exp = 0x7ffe;
        x.signExp = (uint16_t)((x.signExp & 0x8000) | exp);
    }

    uint64_t mantissa() {
        uint64_t m = random();
        switch (below(8)) {
        case 0: m = 0; break;                                  // powers of two
        case 1: m = ~(uint64_t)0; break;
        case 2: m &= ~(uint64_t)0 << (1 + below(63)); break;   // few bits
        case 3: m |= ~(uint64_t)0 >> (1 + below(63)); break;
        case 4: m = (uint64_t)1 << below(64); break;           // two bits
        case 5: {                                              // at and next to a tie for 24 or 53 bits
            const int bits = below(2) ? 24 : 53;
            m = (m >> (64 - bits) << (64 - bits)) + ((uint64_t)1 << (63 - bits)) + below(3) - 1;
            break;
        }
        default: break;
        }
        return m | (uint64_t)1 << 63;
    }

    int exponent() {
        // The limits of the formats, zero (the bias) and everything
        static const int kCenters[] = {0, 0x3fff - 1022, 0x3fff - 126, 0x3fff, 0x3fff + 127, 0x3fff + 1023, 0x7ffe};
        const uint32_t i = below(10);
        int exp = i < 7 ? kCenters[i] + (int)below(141) - 70 : (int)below(0x7fff);
        return exp < 0 ? 0 : exp > 0x7ffe ? 0x7ffe : exp;
    }

    Extended operand() {
        Extended x;
        x.mant = mantissa();
        int exp = exponent();
        switch (below(24)) {
        case 0: x.mant = 0; exp = below(2) ? 0 : exp; break;           // zero, also with a nonzero exponent
        case 1: x.mant = below(2) ? (uint64_t)1 << 63 : 0; exp = 0x7fff; break; // infinity
        case 2: exp = 0x7fff; x.mant = random(); break;                // NAN
        case 3: exp = 0; x.mant >>= 1 + below(63); break;              // denormalized
        case 4: x.mant >>= 1 + below(63); break;                       // unnormalized
        default: break;
        }
        x.signExp = (uint16_t)((below(2) ? 0x8000 : 0) | exp);
        return x;
    }

    // A packed decimal number
    void packed(Case& t) {
        const uint32_t how = below(16);
        uint64_t digits = random();
        uint32_t first = (uint32_t)(random() >> 32);
        if (how) {
            // Digits up to 9, and often only some of them
            for (int i = 0; i < 64; i += 4) {
                if ((digits >> i & 15) > 9) digits ^= (uint64_t)8 << i;
            }
            for (int i = 0; i < 32; i += 4) {
                if ((first >> i & 15) > 9 && i != 28) first ^= 8u << i;
            }
            first &= 0xcfffffff;
        }
        if (how < 6) digits &= ~(uint64_t)0 << (4 * below(16));
        if (how >= 10) first &= 0xf00fffff; // exponents up to 99 in most cases, for exact results and ties
        if (how >= 13) {
            first &= 0xf003ffff;
            first |= below(4) << 20;
        }
        if (how == 1) digits = 0;
        if (how == 2) first |= 0x7fff0000;                // infinity or NAN
        if (how == 3) first |= 0x0fff0000;                // like it, but a number
        if (how == 4) {
            first = (first & 0x80000000) | 0x7fff0000;    // NAN with a simple fraction
            digits = random() & (uint64_t)3 << 62;
        }
        if (below(8) == 0) first &= ~(uint32_t)15;
        t.first = first;
        t.bits = digits;
    }

    // Operand and k-factor for a conversion to packed decimal
    void toDecimal(Case& t, uint32_t how) {
        t.first = 64 + 1 + below(17);
        if (how == 0) t.first = below(128);
        if (how >= 4) {
            // An integer with a few binary digits after the point: exact results, and ties
            t.src.mant = shifted(0, 64);
            setExp(t.src, 0x3fff + 63 - (int)below(8));
            if (how >= 6) t.first = 64 - below(8);
        } else if (how == 3) {
            // Digits after the point, for numbers around 1
            setExp(t.src, 0x3fff - 100 + (int)below(150));
            t.first = 64 - below(33);
        }
    }

    // x, or the number before or after it. x is 0 or normalized.
    Extended neighbour(Extended x) {
        const uint32_t which = below(3);
        if (x.mant == 0) return x;
        if (which == 0 && x.mant-- == (uint64_t)1 << 63) {
            x.mant = ~(uint64_t)0;
            x.signExp--;
        } else if (which == 1 && ++x.mant == 0) {
            x.mant = (uint64_t)1 << 63;
            x.signExp++;
        }
        return x;
    }

    // n / 64 as seen by the tables of fpu_functions.cpp, which have steps of 1/32: entries (even n) and the midpoints
    // between two of them. Only arithmetic from fpu_arith.cpp is used, because fpu_accuracy_test redirects the rounding
    // of the functions.
    void tableBoundary(Case& t) {
        using namespace m68k::fpu;
        Context c = {kToNearest, kExtended, 0};
        const Extended one = fromInteger(1);
        Extended f = fromInteger((int32_t)(1 + below(128)));
        f.signExp = (uint16_t)(f.signExp - 6);
        const bool negative = below(2) != 0;
        const int exponent = (int)below(200) - 100;
        switch (t.op) {
        case kTwotox: break;
        case kTentox: f = mul(c, f, romConstant(c, 0x0b)); break; // log10(2)
        case kEtox:
        case kEtoxm1:
        case kSinh:
        case kCosh: f = mul(c, f, romConstant(c, 0x30)); break; // ln(2)
        case kTanh:
            f = mul(c, f, romConstant(c, 0x30));
            f.signExp--;
            break;
        case kLogn:
        case kLog2:
        case kLog10: setExp(f, (f.signExp & 0x7fff) + exponent); break;
        case kLognp1: f = sub(c, f, one); break;
        case kAtanh: f = div(c, sub(c, f, one), add(c, f, one)); break;
        case kAtan:
            if (below(2)) f = div(c, one, f);
            break;
        case kAsin: f = div(c, f, m68k::fpu::sqrt(c, add(c, one, mul(c, f, f)))); break;
        case kAcos: {
            const Extended square = mul(c, f, f);
            f = div(c, sub(c, one, square), add(c, one, square));
            break;
        }
        default: break;
        }
        f = neighbour(f);
        if (negative && !(t.op >= kLogn && t.op <= kLog10)) f.signExp ^= 0x8000;
        t.src = f;
    }

    // Operands next to the ends of the range of a format: overflow, and for FETOX, FTWOTOX and FTENTOX also underflow
    void rangeEnd(Case& t) {
        using namespace m68k::fpu;
        static const int16_t kExponents[] = {16384, 1024, 128, -16383, -1022, -126, -16446, -16447, -1074, -1075,
                                             -149, -150};
        Context c = {kToNearest, kExtended, 0};
        int e = kExponents[below(12)];
        if (t.op == kSinh || t.op == kCosh) e++; // half of e^x
        t.src = fromInteger(e);
        if (t.op != kTwotox) t.src = mul(c, t.src, romConstant(c, t.op == kTentox ? 0x0b : 0x30));
        t.src = neighbour(t.src);
    }

    // Operands of the transcendental functions
    void forFunction(Case& t, uint32_t how) {
        const uint32_t hard = below(16);
        if (hard < 2) {
            tableBoundary(t);
            return;
        }
        if (hard == 2) {
            // Denormalized operand
            t.src.mant = shifted(1, 63);
            t.src.signExp = (uint16_t)(t.src.signExp & 0x8000);
            return;
        }
        if (hard == 3 && t.op <= kCosh) {
            rangeEnd(t);
            return;
        }
        if (t.op >= kLogn && t.op <= kLog10 && t.op != kLognp1 && below(16)) t.src.signExp &= 0x7fff;
        if (how == 0) return;
        if (t.op >= kSin && how >= 5) {
            if (how == 5) {
                setExp(t.src, 0x3fff + (int)below(0x3fff)); // large angles
                return;
            }
            // The numbers next to multiples of pi / 4
            m68k::fpu::Context c = {m68k::fpu::kToNearest, m68k::fpu::kExtended, 0};
            const uint32_t n = 1 + (uint32_t)(shifted(0, 31) >> 33);
            const m68k::fpu::Extended quarter = {0x3ffe, 0xc90fdaa22168c235ULL};
            t.src = mul(c, m68k::fpu::fromInteger((int32_t)n), quarter);
            if (below(2)) t.src.mant = near(t.src.mant);
            if (below(2)) t.src.signExp |= 0x8000;
            return;
        }
        if (t.op >= kLogn && how >= 6) {
            if (how == 6 && below(2)) {
                // Next to 1, where logarithms are 0 and the inverse functions end
                t.src.mant = shifted(0, 64);
                t.src.mant |= (uint64_t)1 << 63;
                if (below(2)) t.src.mant = 0 - (t.src.mant << 1 >> 1);
                setExp(t.src, t.src.mant << 1 >> 1 > (uint64_t)1 << 62 ? 0x3ffe : 0x3fff);
            } else {
                // Powers of ten and two, and their neighbours
                m68k::fpu::Context c = {m68k::fpu::kToNearest, m68k::fpu::kExtended, 0};
                const uint32_t n = below(30);
                t.src = m68k::fpu::fromInteger(1);
                if (below(2)) {
                    for (uint32_t i = 0; i < n; i++) t.src = mul(c, t.src, m68k::fpu::fromInteger(10));
                } else {
                    setExp(t.src, 0x3fff + (int)n);
                }
                if (below(2)) t.src.mant = near(t.src.mant);
            }
            return;
        }
        if (how < 5) {
            // Where the functions are interesting
            setExp(t.src, 0x3fff - 8 + (int)below(23));
        } else if (how == 5) {
            // Small ones: the result is next to 0, 1 or the operand
            setExp(t.src, 0x3fff - 140 + (int)below(141));
        } else if (how == 6) {
            // Integers, and multiples of 1/32 with a tiny difference
            t.src = m68k::fpu::fromInteger((int32_t)below(1 << (1 + below(20))));
            if (below(2)) t.src.signExp |= 0x8000;
            if (below(2)) t.src.mant = near(t.src.mant);
            if (below(2) && t.src.signExp & 0x7fff) setExp(t.src, (t.src.signExp & 0x7fff) - 5);
        } else {
            // Around the ends of the range: 2^14 * log(2), and the same for single and double precision
            static const uint16_t kEnds[] = {16384, 1024, 128, 11356, 710, 89, 4932, 308, 38, 16446, 1074, 149,
                                             11399, 744, 103, 4950, 323, 45};
            t.src = m68k::fpu::fromInteger(kEnds[below(18)]);
            if (below(2)) t.src.signExp |= 0x8000;
            t.src.mant += shifted(6, 58);
        }
    }

    // Operands in a relation that matters for the operation
    void relate(Case& t) {
        const int s = t.src.signExp & 0x7fff;
        static const int kLimits[] = {0, 0x3fff - 1022, 0x3fff - 126, 0x3fff + 127, 0x3fff + 1023, 0x7ffe};
        int target = kLimits[below(6)]; // exponent of the result
        target += (int)below(131) - 65;
        uint64_t fraction;
        switch (t.op) {
        case kMul:
        case kSglMul: setExp(t.dst, target - s + 0x3fff); break;
        case kDiv:
        case kSglDiv: setExp(t.dst, target + s - 0x3fff); break;
        case kSqrt:
            t.src.signExp &= 0x7fff;
            setExp(t.src, 2 * target - 0x3fff + (int)below(2));
            break;
        case kInt:
        case kIntrz: setExp(t.src, 0x3fff - 3 + (int)below(70)); break;
        case kScale:
            if ((t.src.signExp & 0x7fff) == 0x7fff) break;
            t.src = m68k::fpu::fromInteger(target - (t.dst.signExp & 0x7fff));
            fraction = random(); // the order of two calls in one expression is not defined
            t.src.mant |= fraction >> (1 + below(63));
            break;
        default:
            // Close exponents: cancellation, ties, small quotients
            setExp(t.dst, s + (int)below(141) - 70);
            if (below(4) == 0) {
                t.dst.mant = t.src.mant + below(3) - 1;
                if (below(2)) setExp(t.dst, s);
            }
            break;
        }
    }

    // Exact results and their neighbours
    void construct(Case& t) {
        const uint64_t a = (random() >> 32) | 0x80000000u, b = (random() >> 32) | 0x80000000u;
        const uint64_t low = below(3); // -1, 0, +1 unit
        switch (t.op) {
        case kSqrt:
            t.src.mant = a * a + low - 1;
            t.src.signExp &= 0x7fff;
            break;
        case kDiv:
        case kRem:
        case kMod:
            t.dst.mant = a * b + low - 1;
            t.src.mant = a << 32;
            // dst / src = b / 2, a tie if b is odd
            if (t.op != kDiv && below(2)) setExp(t.dst, (t.src.signExp & 0x7fff) + 31);
            break;
        case kMul:
            t.dst.mant = a << 32;
            t.src.mant = (b << 32) | (uint64_t)(below(3) ? 0 : 0x80000000u);
            break;
        case kSglMul: // 27 bits, for 24 in the result
            t.dst.mant = a << 32 & ~(uint64_t)0 << 40;
            t.src.mant = (uint64_t)(4 + below(4)) << 61;
            break;
        case kScale: setExp(t.src, 0x3fff - 1 + (int)below(18)); break;
        default: break;
        }
    }

    uint64_t shortFormat(Op op) {
        const uint64_t v = random();
        const uint32_t how = below(8);
        if (op == kFromDouble) {
            if (how == 0) return v & 0x800fffffffffffffULL; // zero exponent
            if (how == 1) return (v & 0x8000000000000000ULL) | 0x7ff0000000000000ULL | (below(2) ? 0 : v >> 12);
            if (how == 2) return (v & 0x8000000000000000ULL) | (v & 0xfffffffffffffULL) >> below(53);
            return v;
        }
        if (op == kConstant) return how ? (v & 0x0f) | (how & 1 ? 0 : 0x30) : v & 0x7f;
        const uint32_t w = (uint32_t)(v >> 32);
        if (op == kFromSingle) {
            if (how == 0) return w & 0x807fffffu;
            if (how == 1) return (w & 0x80000000u) | 0x7f800000u | (below(2) ? 0 : w >> 9);
            if (how == 2) return (w & 0x80000000u) | (w & 0x7fffffu) >> below(24);
            return w;
        }
        if (how == 0) return 0;
        if (how == 1) return 0x80000000u;
        const uint32_t v32 = w >> below(32);
        return how & 1 ? 0 - v32 : v32;
    }
};

class Checksum { // FNV-1a over 64-bit words
public:
    void add(const Result& r) {
        word(r.x.signExp);
        word(r.x.mant);
        word(r.bits);
        word((uint64_t)r.exc << 8 | r.quotient);
    }
    uint64_t value() const { return h_; }

private:
    uint64_t h_ = 0xcbf29ce484222325ULL;
    void word(uint64_t v) {
        h_ = (h_ ^ v) * 0x100000001b3ULL;
        h_ ^= h_ >> 32;
    }
};

const uint64_t kSeed = 0x68881;

inline uint64_t checksum(uint32_t cases) {
    Generator g(kSeed);
    Checksum sum;
    for (uint32_t i = 0; i < cases; i++) sum.add(run(g.next()));
    return sum.value();
}

// The value of checksum(kChecksumCases). fpu_oracle_test checks these cases, and then this value.
const uint32_t kChecksumCases = 20000;
const uint64_t kChecksum = 0x21e04aa0e3ec73d4ULL;

} // namespace fpu_cases
