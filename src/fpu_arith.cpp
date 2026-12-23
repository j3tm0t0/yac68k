// yac68k: extended precision arithmetic of the MC68881/MC68882. See fpu_arith.h.
#include "fpu_arith.h"

namespace m68k {
namespace fpu {

namespace {

const int kBias = 16383;
const int kMaxExp = 0x7fff; // exponent of infinities and NANs
const uint64_t kTop = (uint64_t)1 << 63;
const uint64_t kQuiet = (uint64_t)1 << 62; // MSB of the fraction: clear in a signaling NAN

struct U128 {
    uint64_t hi, lo;
};

// Shift right by n > 0. Bit 0 of the result is also set if any 1 is shifted out, so that the result still rounds
// like the exact value.
U128 shiftRightSticky(U128 a, int n) {
    U128 r;
    uint64_t lost;
    if (n < 64) {
        r.hi = a.hi >> n;
        r.lo = (a.hi << (64 - n)) | (a.lo >> n);
        lost = a.lo << (64 - n);
    } else if (n < 128) {
        r.hi = 0;
        r.lo = a.hi >> (n - 64);
        lost = a.lo | (n == 64 ? 0 : a.hi << (128 - n));
    } else {
        r.hi = r.lo = 0;
        lost = a.hi | a.lo;
    }
    if (lost) r.lo |= 1;
    return r;
}

// Leading zeros; v is not 0
int leadingZeros(uint64_t v) {
    int n = 0;
    for (int s = 32; s; s >>= 1) {
        if (!(v >> (64 - s))) {
            v <<= s;
            n += s;
        }
    }
    return n;
}

enum Kind { kZeroNumber, kFinite, kInfinity, kNan };

// An operand taken apart. A finite one has bit 63 of mant set and the value mant * 2^(exp - kBias - 63); exp is
// negative for denormalized numbers.
struct Number {
    Kind kind;
    bool sign;
    int exp;
    uint64_t mant;
};

Number unpack(Extended x) {
    Number n;
    n.sign = (x.signExp & 0x8000) != 0;
    n.exp = x.signExp & 0x7fff;
    n.mant = x.mant;
    if (n.exp == kMaxExp) {
        // The integer bit does not matter
        n.kind = (x.mant & ~kTop) ? kNan : kInfinity;
    } else if (x.mant == 0) {
        n.kind = kZeroNumber;
    } else {
        n.kind = kFinite;
        int shift = leadingZeros(x.mant);
        n.mant <<= shift;
        n.exp -= shift;
    }
    return n;
}

Extended pack(bool sign, int exp, uint64_t mant) {
    Extended x;
    x.signExp = (uint16_t)((sign ? 0x8000 : 0) | exp);
    x.mant = mant;
    return x;
}

Extended zero(bool sign) { return pack(sign, 0, 0); }
Extended infinity(bool sign) { return pack(sign, kMaxExp, 0); }

// Make a NAN operand non-signaling
Extended quiet(Context& c, Extended x) {
    if (!(x.mant & kQuiet)) c.exc |= kSnan;
    x.mant |= kQuiet;
    return x;
}

// Whether rounding an inexact number adds one unit. odd: the last bit kept; rest: the bits dropped, with the first one
// in bit 63, not 0.
bool roundsUp(Rounding mode, bool sign, bool odd, uint64_t rest) {
    switch (mode) {
    case kToNearest: return rest > kTop || (rest == kTop && odd);
    case kToZero: return false;
    case kToMinusInfinity: return sign;
    default: return !sign;
    }
}

struct Format {
    int bits;           // of the mantissa, with the integer bit
    int minExp, maxExp; // of normalized numbers, with the bias of extended precision
};

Format format(Precision p) {
    static const Format kFormats[] = {
        {64, 0, kMaxExp - 1}, {24, kBias - 126, kBias + 127}, {53, kBias - 1022, kBias + 1023}, {64, 0, kMaxExp - 1}};
    return kFormats[p & 3];
}

// The end of every operation (UM 4.5.5.2): check for underflow, round, check for overflow. The exact result is
// m * 2^(exp - kBias - 127), with bit 63 of m.hi set and any lost bits collected in bit 0 of m.lo.
Extended finish(Context& c, Precision precision, bool sign, int exp, U128 m) {
    const Format f = format(precision);
    if (exp < f.minExp) {
        // Tiny before rounding. UNFL does not depend on a loss of accuracy (UM 6-13).
        c.exc |= kUnfl;
        m = shiftRightSticky(m, f.minExp - exp);
        exp = f.minExp;
    }
    if (f.bits < 64) {
        // Move the bits after the rounding point into m.lo
        int drop = 64 - f.bits;
        uint64_t sticky = m.lo ? 1 : 0;
        m.lo = (m.hi << f.bits) | sticky;
        m.hi = m.hi >> drop << drop;
    }
    if (m.lo) {
        c.exc |= kInex2;
        uint64_t unit = (uint64_t)1 << (64 - f.bits);
        if (roundsUp(c.rounding, sign, (m.hi & unit) != 0, m.lo)) {
            m.hi += unit;
            if (m.hi == 0) {
                m.hi = kTop;
                exp++;
            }
        }
    }
    if (exp > f.maxExp) {
        // INEX2 is not set for the overflow itself (UM 6-17)
        c.exc |= kOvfl;
        const Rounding away = sign ? kToMinusInfinity : kToPlusInfinity;
        if (c.rounding == kToNearest || c.rounding == away) return infinity(sign);
        return pack(sign, f.maxExp, ~(uint64_t)0 << (64 - f.bits));
    }
    if (m.hi == 0) return zero(sign);
    // A denormalized single or double is a normalized number in extended precision
    while (!(m.hi & kTop) && exp > 0) {
        m.hi <<= 1;
        exp--;
    }
    return pack(sign, exp, m.hi);
}

Extended round(Context& c, Precision precision, Extended src) {
    Number s = unpack(src);
    switch (s.kind) {
    case kNan: return quiet(c, src);
    case kInfinity: return infinity(s.sign);
    case kZeroNumber: return zero(s.sign);
    default: break;
    }
    U128 m = {s.mant, 0};
    return finish(c, precision, s.sign, s.exp, m);
}

// A number in a shorter IEEE format to extended precision. The arguments are the fields, with the fraction moved up
// to bit 62.
Extended widen(bool sign, int exp, uint64_t fraction, int maxExp, int bias) {
    if (exp == maxExp) return pack(sign, kMaxExp, fraction ? fraction | kTop : 0);
    if (exp) return pack(sign, exp - bias + kBias, fraction | kTop);
    if (!fraction) return zero(sign);
    int shift = leadingZeros(fraction);
    return pack(sign, 1 - bias + kBias - shift, fraction << shift);
}

// The reverse, for a number that is already rounded to the format. fractionBits: 23 or 52
uint64_t narrow(Extended x, int fractionBits, int maxExp, int bias) {
    uint64_t sign = (uint64_t)(x.signExp >> 15);
    int exp = x.signExp & 0x7fff;
    uint64_t mant = x.mant;
    if (exp == kMaxExp) {
        exp = maxExp;
    } else {
        exp += bias - kBias;
        if (exp <= 0) {
            // Denormalized or zero. A number as small as an extended zero shifts out completely.
            mant = exp > -63 ? mant >> (1 - exp) : 0;
            exp = 0;
        }
    }
    uint64_t fraction = (mant & ~kTop) >> (63 - fractionBits);
    return (((sign * ((uint64_t)maxExp + 1)) | (uint64_t)exp) << fractionBits) | fraction;
}

} // namespace

Extended fromInteger(int32_t v) {
    if (v == 0) return zero(false);
    uint64_t magnitude = v < 0 ? (uint64_t)0 - (uint64_t)(int64_t)v : (uint64_t)v;
    int shift = leadingZeros(magnitude);
    return pack(v < 0, kBias + 63 - shift, magnitude << shift);
}

Extended fromSingle(uint32_t v) {
    return widen((v >> 31) != 0, (int)(v >> 23) & 0xff, (uint64_t)(v & 0x7fffff) << 40, 0xff, 127);
}

Extended fromDouble(uint64_t v) {
    return widen((v >> 63) != 0, (int)(v >> 52) & 0x7ff, (v & 0xfffffffffffff) << 11, 0x7ff, 1023);
}

Extended move(Context& c, Extended src) { return round(c, c.precision, src); }

uint32_t toSingle(Context& c, Extended src) { return (uint32_t)narrow(round(c, kSingle, src), 23, 0xff, 127); }

uint64_t toDouble(Context& c, Extended src) { return narrow(round(c, kDouble, src), 52, 0x7ff, 1023); }

Extended toExtended(Context& c, Extended src) { return round(c, kExtended, src); }

uint32_t toInteger(Context& c, Extended src, int bits) {
    const Number s = unpack(src);
    if (s.kind == kNan) {
        // The most significant bits of the NAN (UM 6-6, 6-8)
        if (src.mant & kQuiet) c.exc |= kOperr;
        return (uint32_t)(quiet(c, src).mant >> (64 - bits));
    }
    if (s.kind == kZeroNumber) return 0;
    const uint64_t limit = ((uint64_t)1 << (bits - 1)) - (s.sign ? 0 : 1);
    uint64_t v = kTop; // too large for every size
    if (s.kind == kFinite && s.exp < kBias + 63) {
        U128 m = {s.mant, 0};
        m = shiftRightSticky(m, kBias + 63 - s.exp);
        v = m.hi;
        if (m.lo) {
            // Also when the integer is too large; the manual does not say
            c.exc |= kInex2;
            if (roundsUp(c.rounding, s.sign, (v & 1) != 0, m.lo)) v++;
        }
    }
    if (v > limit) {
        c.exc |= kOperr;
        v = limit;
    }
    return (uint32_t)((s.sign ? 0 - v : v) & (((uint64_t)1 << bits) - 1));
}

} // namespace fpu
} // namespace m68k
