// yac68k: extended precision arithmetic of the MC68881/MC68882. See fpu_arith.h.
#include "fpu_internal.h"

namespace m68k {
namespace fpu {

const uint64_t kQuiet = (uint64_t)1 << 62; // MSB of the fraction: clear in a signaling NAN

namespace detail {

U128 multiply(uint64_t a, uint64_t b) {
    uint64_t a1 = a >> 32, a0 = a & 0xffffffff, b1 = b >> 32, b0 = b & 0xffffffff;
    uint64_t low = a0 * b0;
    uint64_t mid = a1 * b0 + (low >> 32);
    uint64_t mid2 = a0 * b1 + (mid & 0xffffffff);
    U128 r = {a1 * b1 + (mid >> 32) + (mid2 >> 32), (mid2 << 32) | (low & 0xffffffff)};
    return r;
}

U128 subtract(U128 a, U128 b) {
    U128 r = {a.hi - b.hi - (a.lo < b.lo ? 1 : 0), a.lo - b.lo};
    return r;
}

bool less(U128 a, U128 b) { return a.hi != b.hi ? a.hi < b.hi : a.lo < b.lo; }

U128 shiftLeft(U128 a, int n) {
    if (n == 0) return a;
    U128 r = {(a.hi << n) | (a.lo >> (64 - n)), a.lo << n};
    return r;
}

U128 shiftRightSticky(U128 a, int n) {
    if (n == 0) return a;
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

Extended operandError(Context& c) {
    c.exc |= kOperr;
    return pack(false, kMaxExp, ~(uint64_t)0);
}

Extended quiet(Context& c, Extended x) {
    if (!(x.mant & kQuiet)) c.exc |= kSnan;
    x.mant |= kQuiet;
    return x;
}

} // namespace detail

using namespace detail;

namespace {

// The result when at least one operand is a NAN: that NAN, or the destination if both are (UM 4.5.4)
Extended propagateNan(Context& c, const Number& d, Extended dst, const Number& s, Extended src) {
    if (s.kind == kNan) src = quiet(c, src);
    return d.kind == kNan ? quiet(c, dst) : src;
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
    uint64_t largest;   // mantissa of the largest number
    int tinyBits;       // like bits, for results below minExp
};

const uint64_t kOnes = ~(uint64_t)0;
const uint64_t kSingleMask = kOnes << 40;
// FSGLMUL and FSGLDIV: 24 bits for normalized results only. A smaller one is a number of extended precision, and so is
// the largest one (UM 4-15).
const Format kSingleMantissa = {24, 0, kMaxExp - 1, kOnes, 64};

Format format(Precision p) {
    static const Format kFormats[] = {
        {64, 0, kMaxExp - 1, kOnes, 64},
        {24, kBias - 126, kBias + 127, kSingleMask, 24},
        {53, kBias - 1022, kBias + 1023, kOnes << 11, 53},
        {64, 0, kMaxExp - 1, kOnes, 64}};
    return kFormats[p & 3];
}

// Rounds the mantissa to the given number of bits, without limits for the exponent. For less than 64 bits m.lo is 0.
uint64_t roundMantissa(Rounding mode, int bits, bool sign, int& exp, U128 m) {
    if (bits < 64) {
        const int drop = 64 - bits;
        m.lo = m.hi << bits;
        m.hi = m.hi >> drop << drop;
    }
    const uint64_t unit = (uint64_t)1 << (64 - bits);
    if (m.lo && roundsUp(mode, sign, (m.hi & unit) != 0, m.lo)) {
        m.hi += unit;
        if (m.hi == 0) {
            m.hi = kTop;
            exp++;
        }
    }
    return m.hi;
}

// Context::exceptional for an FP register
Extended wrapped(Rounding mode, bool sign, int exp, U128 m) {
    const uint64_t mant = roundMantissa(mode, 64, sign, exp, m);
    const int unbiased = exp - kBias;
    if (unbiased > 0xa000 || unbiased < -0x9ffe) {
        exp = 0;
    } else {
        exp = (unbiased > 0 ? exp - 0x6000 : exp + 0x6000) & 0x7fff;
    }
    return pack(sign, exp, mant);
}

// See detail::finish()
Extended finish(Context& c, Format f, bool sign, int exp, U128 m) {
    const int exactExp = exp;
    const U128 exact = m;
    if (exp < f.minExp) {
        // Tiny before rounding. UNFL does not depend on a loss of accuracy (UM 6-13).
        c.exc |= kUnfl;
        c.exceptional = wrapped(c.rounding, sign, exp, m);
        m = shiftRightSticky(m, f.minExp - exp);
        exp = f.minExp;
        f.bits = f.tinyBits;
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
                c.roundOverflow = true;
            }
        }
    }
    // A denormalized mantissa that becomes a normalized one
    if (exactExp < f.minExp && (m.hi & kTop)) c.roundOverflow = true;
    if (exp > f.maxExp) {
        // INEX2 is not set for the overflow itself (UM 6-17)
        c.exc |= kOvfl;
        c.exceptional = wrapped(c.rounding, sign, exactExp, exact);
        const Rounding away = sign ? kToMinusInfinity : kToPlusInfinity;
        if (c.rounding == kToNearest || c.rounding == away) return infinity(sign);
        return pack(sign, f.maxExp, f.largest);
    }
    if (m.hi == 0) return zero(sign);
    // A denormalized single or double is a normalized number in extended precision
    while (!(m.hi & kTop) && exp > 0) {
        m.hi <<= 1;
        exp--;
    }
    return pack(sign, exp, m.hi);
}

} // namespace

Extended detail::finish(Context& c, Precision precision, bool sign, int exp, U128 m) {
    return finish(c, format(precision), sign, exp, m);
}

namespace {

Extended finish(Context& c, bool sign, int exp, uint64_t mant) {
    U128 m = {mant, 0};
    return finish(c, c.precision, sign, exp, m);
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

// round() for a store to memory. The context must have no exceptions yet
Extended roundStored(Context& c, Precision precision, Extended src) {
    const Extended result = round(c, precision, src);
    if (c.exc & (kOvfl | kUnfl)) {
        const Number s = unpack(src);
        const U128 m = {s.mant, 0};
        int exp = s.exp;
        const uint64_t mant = roundMantissa(c.rounding, format(precision).bits, s.sign, exp, m);
        c.exceptional = pack(s.sign, exp & 0x7fff, mant);
    }
    return result;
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

// dst + src, with the sign of src given separately
Extended addSigned(Context& c, const Number& d, const Number& s, bool srcSign) {
    if (d.kind == kInfinity || s.kind == kInfinity) {
        if (d.kind == s.kind && d.sign != srcSign) return operandError(c);
        return infinity(d.kind == kInfinity ? d.sign : srcSign);
    }
    const bool zeroSign = c.rounding == kToMinusInfinity; // of x - x
    if (d.kind == kZeroNumber && s.kind == kZeroNumber) return zero(d.sign == srcSign ? d.sign : zeroSign);
    if (d.kind == kZeroNumber) return finish(c, srcSign, s.exp, s.mant);
    if (s.kind == kZeroNumber) return finish(c, d.sign, d.exp, d.mant);

    // a: the one with the larger magnitude
    const bool swap = d.exp != s.exp ? d.exp < s.exp : d.mant < s.mant;
    const Number& a = swap ? s : d;
    const Number& b = swap ? d : s;
    const bool sign = swap ? srcSign : d.sign;
    int exp = a.exp;
    U128 m = {a.mant, 0};
    U128 n = {b.mant, 0};
    n = shiftRightSticky(n, a.exp - b.exp);
    if (d.sign == srcSign) {
        // m.lo is 0, so only the high halves can carry
        m.hi += n.hi;
        m.lo = n.lo;
        if (m.hi < n.hi) {
            m = shiftRightSticky(m, 1);
            m.hi |= kTop;
            exp++;
        }
    } else {
        m = subtract(m, n);
        if (m.hi == 0 && m.lo == 0) return zero(zeroSign);
        if (m.hi == 0) {
            // Only when the exponents differ by 1: the result is the bit in m.lo
            m.hi = m.lo;
            m.lo = 0;
            exp -= 64;
        }
        int shift = leadingZeros(m.hi);
        m = shiftLeft(m, shift);
        exp -= shift;
    }
    return finish(c, c.precision, sign, exp, m);
}

// d * s, neither a NAN
Extended multiplyNumbers(Context& c, const Format& f, const Number& d, const Number& s) {
    const bool sign = d.sign != s.sign;
    if (d.kind == kInfinity || s.kind == kInfinity) {
        if (d.kind == kZeroNumber || s.kind == kZeroNumber) return operandError(c);
        return infinity(sign);
    }
    if (d.kind == kZeroNumber || s.kind == kZeroNumber) return zero(sign);
    U128 m = multiply(d.mant, s.mant);
    int exp = d.exp + s.exp - kBias + 1;
    if (!(m.hi & kTop)) {
        m = shiftLeft(m, 1);
        exp--;
    }
    return finish(c, f, sign, exp, m);
}

// d / s, neither a NAN
Extended divideNumbers(Context& c, const Format& f, const Number& d, const Number& s) {
    const bool sign = d.sign != s.sign;
    if (d.kind == s.kind && d.kind != kFinite) return operandError(c); // 0 / 0, infinity / infinity
    if (d.kind == kInfinity) return infinity(sign);
    if (s.kind == kInfinity || d.kind == kZeroNumber) return zero(sign);
    if (s.kind == kZeroNumber) {
        c.exc |= kDz;
        return infinity(sign);
    }
    // One quotient bit per step. rest < s.mant before each step, and bit 63 of the quotient is set.
    int exp = d.exp - s.exp + kBias;
    uint64_t rest = d.mant;
    uint64_t q = 0;
    int steps = 64;
    if (rest >= s.mant) {
        rest -= s.mant;
        q = 1;
        steps = 63;
    } else {
        exp--;
    }
    while (steps--) {
        const bool carry = (rest & kTop) != 0;
        rest <<= 1;
        q <<= 1;
        if (carry || rest >= s.mant) {
            rest -= s.mant;
            q |= 1;
        }
    }
    // The rest of the quotient is rest / s.mant. It is never exactly 1/2: that quotient would have 65 bits, and its
    // product with s.mant more than the 64 bits of d.mant.
    U128 m = {q, 0};
    if (rest) m.lo = rest > s.mant - rest ? kTop | 1 : 1;
    return finish(c, f, sign, exp, m);
}

// FINT and FINTRZ. The integer is then rounded to the selected precision, with c.rounding.
Extended toIntegral(Context& c, Extended src, Rounding mode) {
    Number s = unpack(src);
    if (s.kind != kFinite || s.exp >= kBias + 63) return round(c, c.precision, src);
    U128 m = {s.mant, 0};
    m = shiftRightSticky(m, kBias + 63 - s.exp);
    if (m.lo) {
        c.exc |= kInex2;
        if (roundsUp(mode, s.sign, (m.hi & 1) != 0, m.lo)) m.hi++;
    }
    if (m.hi == 0) return zero(s.sign);
    const int shift = leadingZeros(m.hi);
    return finish(c, s.sign, kBias + 63 - shift, m.hi << shift);
}

// n: 0-27
uint64_t powerOfFive(int n) {
    uint64_t v = 1;
    while (n--) v *= 5;
    return v;
}

// The number w * 2^(exp - 191), for the powers of five; w[0] holds the least significant bits, bit 31 of w[5] is set
struct Wide {
    int16_t exp;
    uint32_t w[6];
};

// a * b, truncated
Wide times(const Wide& a, const Wide& b) {
    uint32_t p[12];
    for (int i = 0; i < 6; i++) p[i] = 0; // an initializer can become a call of memset
    for (int i = 0; i < 6; i++) {
        uint64_t carry = 0;
        for (int j = 0; j < 6; j++) {
            carry += (uint64_t)a.w[i] * b.w[j] + p[i + j];
            p[i + j] = (uint32_t)carry;
            carry >>= 32;
        }
        p[i + 6] = (uint32_t)carry;
    }
    const int shift = p[11] >> 31 ? 0 : 1;
    Wide r;
    r.exp = (int16_t)(a.exp + b.exp + 1 - shift);
    for (int i = 0; i < 6; i++) r.w[i] = p[i + 6] << shift | (shift ? p[i + 5] >> 31 : 0);
    return r;
}

// v is not 0
Wide wide(uint64_t v) {
    const int shift = leadingZeros(v);
    v <<= shift;
    Wide r = {(int16_t)(63 - shift), {0, 0, 0, 0, (uint32_t)v, (uint32_t)(v >> 32)}};
    return r;
}

// mant * 10^p = result * 2^(exp - 127), with bit 63 of result.hi set and any lost bits collected in bit 0 of
// result.lo. Bit 63 of mant is set; p: -5184 to 5183.
// For |p| > 27 the result is too small by a factor of up to 1 - 2^-188. No number that the conversions compute is close
// enough to an integer or a tie to be rounded wrongly because of that, and none is one: tests/fpu_decimal_proof.py.
U128 timesPowerOfTen(uint64_t mant, int p, int& exp) {
    U128 m;
    if (p < 0 && p >= -27) {
        // One quotient bit per step. rest < five < 2^63
        const uint64_t five = powerOfFive(-p);
        uint64_t rest = mant % five;
        m.hi = 0;
        m.lo = mant / five;
        exp = p + 127;
        while (!(m.hi & kTop)) {
            m = shiftLeft(m, 1);
            exp--;
            rest <<= 1;
            if (rest >= five) {
                rest -= five;
                m.lo |= 1;
            }
        }
        if (rest) m.lo |= 1;
        return m;
    }
    // 5^(432 * i) for i = -12 to 11, and 5^(27 * i) for i = 0 to 15, truncated
    static const Wide kPowers[] = {
#include "fpu_powers.inc"
    };
    const int n = p + 12 * 432;
    const Wide power = times(times(kPowers[n / 432], kPowers[24 + n % 432 / 27]), wide(powerOfFive(n % 27)));
    const Wide v = times(power, wide(mant));
    exp = v.exp + p;
    m.hi = (uint64_t)v.w[5] << 32 | v.w[4];
    m.lo = (uint64_t)v.w[3] << 32 | v.w[2];
    if (p < 0 || p > 27) m.lo |= 1; // otherwise exact: at most 127 bits
    return m;
}

// |s| * 10^p < 2^63: the integer in hi, and the fraction in lo with any lost bits collected in bit 0
U128 decimalInteger(const Number& s, int p) {
    int exp;
    const U128 m = timesPowerOfTen(s.mant, p, exp);
    return shiftRightSticky(m, 63 - (exp + s.exp - kBias - 63));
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

uint32_t toSingle(Context& c, Extended src) { return (uint32_t)narrow(roundStored(c, kSingle, src), 23, 0xff, 127); }

uint64_t toDouble(Context& c, Extended src) { return narrow(roundStored(c, kDouble, src), 52, 0x7ff, 1023); }

Extended toExtended(Context& c, Extended src) { return roundStored(c, kExtended, src); }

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

Extended absolute(Context& c, Extended src) {
    if (unpack(src).kind != kNan) src.signExp &= 0x7fff;
    return move(c, src);
}

Extended negate(Context& c, Extended src) {
    if (unpack(src).kind != kNan) src.signExp ^= 0x8000;
    return move(c, src);
}

Extended integerPart(Context& c, Extended src) { return toIntegral(c, src, c.rounding); }

Extended truncate(Context& c, Extended src) { return toIntegral(c, src, kToZero); }

Extended getExponent(Context& c, Extended src) {
    const Number s = unpack(src);
    switch (s.kind) {
    case kNan: return quiet(c, src);
    case kInfinity: return operandError(c);
    case kZeroNumber: return zero(s.sign);
    default: return fromInteger(s.exp - kBias); // at most 15 bits, so there is nothing to round
    }
}

Extended getMantissa(Context& c, Extended src) {
    const Number s = unpack(src);
    switch (s.kind) {
    case kNan: return quiet(c, src);
    case kInfinity: return operandError(c);
    case kZeroNumber: return zero(s.sign);
    default: return finish(c, s.sign, kBias, s.mant);
    }
}

Extended scale(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    if (s.kind == kInfinity) return operandError(c);
    if (d.kind != kFinite || s.kind == kZeroNumber || s.exp < kBias) return move(c, dst);
    // From 2^14 on "an overflow or underflow always results" (UM 4-90), so make it large enough for that
    int n = 0x10000;
    if (s.exp < kBias + 14) n = (int)(s.mant >> (kBias + 63 - s.exp));
    return finish(c, d.sign, d.exp + (s.sign ? -n : n), d.mant);
}

Extended add(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    return addSigned(c, d, s, s.sign);
}

Extended sub(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    return addSigned(c, d, s, !s.sign);
}

Extended mul(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    return multiplyNumbers(c, format(c.precision), d, s);
}

Extended div(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    return divideNumbers(c, format(c.precision), d, s);
}

Extended singleMul(Context& c, Extended dst, Extended src) {
    Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    d.mant &= kSingleMask;
    s.mant &= kSingleMask;
    return multiplyNumbers(c, kSingleMantissa, d, s);
}

Extended singleDiv(Context& c, Extended dst, Extended src) {
    Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    d.mant &= kSingleMask;
    s.mant &= kSingleMask;
    return divideNumbers(c, kSingleMantissa, d, s);
}

Extended sqrt(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return zero(s.sign);
    if (s.sign) return operandError(c);
    if (s.kind == kInfinity) return infinity(false);
    // The root of mant * 2^63 (even exponent) or mant * 2^64 (odd exponent), two bits of the radicand per step
    const int e = s.exp + kBias;
    U128 radicand = {s.mant, 0};
    if (!(e & 1)) radicand = shiftRightSticky(radicand, 1);
    U128 rest = {0, 0};
    uint64_t root = 0;
    for (int i = 0; i < 64; i++) {
        rest = shiftLeft(rest, 2);
        rest.lo |= radicand.hi >> 62;
        radicand = shiftLeft(radicand, 2);
        const U128 trial = {root >> 62, (root << 2) | 1};
        root <<= 1;
        if (!less(rest, trial)) {
            rest = subtract(rest, trial);
            root |= 1;
        }
    }
    // The exact root is above root + 1/2 if rest > root, and never equal to it
    U128 m = {root, 0};
    if (rest.hi || rest.lo > root) {
        m.lo = kTop | 1;
    } else if (rest.lo) {
        m.lo = 1;
    }
    return finish(c, c.precision, false, e >> 1, m);
}

uint8_t conditionCodes(Extended result) {
    static const uint8_t kCodes[] = {kCcZ, 0, kCcI, kCcNan}; // by Kind
    const Number n = unpack(result);
    return (uint8_t)(kCodes[n.kind] | (n.sign ? kCcN : 0));
}

uint8_t test(Context& c, Extended src) {
    if (unpack(src).kind == kNan) src = quiet(c, src);
    return conditionCodes(src);
}

bool condition(Context& c, int predicate, uint8_t codes) {
    const bool n = (codes & kCcN) != 0, z = (codes & kCcZ) != 0, nan = (codes & kCcNan) != 0;
    if ((predicate & 0x10) && nan) c.exc |= kBsun;
    // The equations of UM 4-9 and 4-10 (PRM Table 3-23)
    switch (predicate & 0xf) {
    case 0x0: return false;            // F, SF
    case 0x1: return z;                // EQ, SEQ
    case 0x2: return !(nan || z || n); // OGT, GT
    case 0x3: return z || !(nan || n); // OGE, GE
    case 0x4: return n && !(nan || z); // OLT, LT
    case 0x5: return z || (n && !nan); // OLE, LE
    case 0x6: return !(nan || z);      // OGL, GL
    case 0x7: return !nan;             // OR, GLE
    case 0x8: return nan;              // UN, NGLE
    case 0x9: return nan || z;         // UEQ, NGL
    case 0xa: return nan || !(n || z); // UGT, NLE
    case 0xb: return nan || z || !n;   // UGE, NLT; the bar over N is missing in the equation of UGE
    case 0xc: return nan || (n && !z); // ULT, NGE
    case 0xd: return nan || z || n;    // ULE, NGT
    case 0xe: return !z;               // NE, SNE
    default: return true;              // T, ST
    }
}

Extended romConstant(Context& c, int offset) {
    static const struct {
        uint8_t offset;
        int16_t exp;
        uint64_t high, low;
    } kConstants[] = {
#include "fpu_constants.inc"
    };
    for (const auto& k : kConstants) {
        if (k.offset == offset) {
            const U128 m = {k.high, k.low};
            return finish(c, c.precision, false, k.exp + kBias, m);
        }
    }
    return zero(false); // 0.0 at offset 0x0f, and undefined offsets
}

Extended fromPacked(Context& c, const uint32_t src[3]) {
    const bool sign = (src[0] >> 31) != 0;
    const uint64_t fraction = (uint64_t)src[1] << 32 | src[2];
    // SE, the YY bits and all of the exponent set: infinity, or a NAN with its bits in the fraction
    if ((src[0] & 0x7fff0000) == 0x7fff0000) return pack(sign, kMaxExp, fraction);
    // Digits above 9 count with their value (UM 3-12)
    uint64_t mant = src[0] & 15;
    for (int i = 60; i >= 0; i -= 4) mant = mant * 10 + (fraction >> i & 15);
    if (mant == 0) return zero(sign);
    int p = (int)((src[0] >> 24 & 15) * 100 + (src[0] >> 20 & 15) * 10 + (src[0] >> 16 & 15));
    if (src[0] & 0x40000000) p = -p;
    const int shift = leadingZeros(mant);
    int exp;
    const U128 m = timesPowerOfTen(mant << shift, p - 16, exp);
    Context own = {c.rounding, kExtended, 0};
    const Extended x = finish(own, kExtended, sign, exp - shift + kBias, m);
    if (own.exc) c.exc |= kInex1; // never too large or too small
    return x;
}

void toPacked(Context& c, Extended src, int k, uint32_t dst[3]) {
    const uint64_t kSixteenDigits = 10000000000000000ULL; // 10^16, the smallest number of 17 digits
    const Number s = unpack(src);
    dst[0] = s.sign ? 0x80000000 : 0;
    dst[1] = dst[2] = 0;
    if (k > 17) c.exc |= kOperr;
    if (s.kind == kZeroNumber) return;
    if (s.kind != kFinite) {
        dst[0] |= 0x7fff0000;
        if (s.kind == kNan) {
            src = quiet(c, src);
            dst[1] = (uint32_t)(src.mant >> 32);
            dst[2] = (uint32_t)src.mant;
        }
        return;
    }
    // The decimal exponent: floor(log10(2^e)), or one more. The offset keeps the shifted number positive.
    const int e = s.exp - kBias;
    int exponent = (int)((e * (int64_t)1292913986 + ((int64_t)5000 << 32)) >> 32) - 5000;
    if (decimalInteger(s, 16 - exponent).hi >= 10 * kSixteenDigits) exponent++;
    // The last digit counts 10^unit. There are at most 17 digits.
    int unit = k > 0 ? exponent + 1 - k : k;
    if (unit < exponent - 16) unit = exponent - 16;
    U128 m = {0, 1}; // less than 1/10 of the unit
    if (unit <= exponent + 1) m = decimalInteger(s, -unit);
    if (m.lo) {
        c.exc |= kInex2;
        if (roundsUp(c.rounding, s.sign, (m.hi & 1) != 0, m.lo)) m.hi++;
    }
    if (m.hi == 0) return;
    exponent = unit + 16;
    if (m.hi == 10 * kSixteenDigits) {
        m.hi = kSixteenDigits;
        exponent++;
    }
    while (m.hi < kSixteenDigits) {
        m.hi *= 10;
        exponent--;
    }
    for (int i = 0; i < 16; i++) {
        dst[2 - i / 8] |= (uint32_t)(m.hi % 10) << i % 8 * 4;
        m.hi /= 10;
    }
    dst[0] |= (uint32_t)m.hi;
    if (exponent < 0) {
        dst[0] |= 0x40000000;
        exponent = -exponent;
    }
    if (exponent > 999) c.exc |= kOperr;
    dst[0] |= (uint32_t)(exponent / 1000) << 12 | (uint32_t)(exponent / 100 % 10) << 24 |
              (uint32_t)(exponent / 10 % 10) << 20 | (uint32_t)(exponent % 10) << 16;
}

uint8_t compare(Context& c, Extended dst, Extended src) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) {
        const Extended nan = propagateNan(c, d, dst, s, src);
        return (uint8_t)(kCcNan | ((nan.signExp & 0x8000) ? kCcN : 0));
    }
    // Magnitudes: zero < finite < infinity
    int order = d.kind != s.kind ? (d.kind < s.kind ? -1 : 1) : 0;
    if (order == 0 && d.kind == kFinite) {
        if (d.exp != s.exp) {
            order = d.exp < s.exp ? -1 : 1;
        } else if (d.mant != s.mant) {
            order = d.mant < s.mant ? -1 : 1;
        }
    }
    // N for equal negative numbers: the table (UM 4-30) has it for zeros and infinities, and leaves the others open
    const bool bothZero = d.kind == kZeroNumber && s.kind == kZeroNumber;
    if (bothZero || (order == 0 && d.sign == s.sign)) return (uint8_t)(kCcZ | (d.sign ? kCcN : 0));
    const bool negative = d.sign != s.sign ? d.sign : (order < 0) != d.sign;
    return (uint8_t)(negative ? kCcN : 0);
}

Extended remainder(Context& c, Extended dst, Extended src, bool nearest, uint8_t& quotient) {
    const Number d = unpack(dst), s = unpack(src);
    if (d.kind == kNan || s.kind == kNan) return propagateNan(c, d, dst, s, src);
    if (d.kind == kInfinity || s.kind == kZeroNumber) return operandError(c);
    const uint8_t quotientSign = d.sign != s.sign ? 0x80 : 0;
    quotient = quotientSign;
    if (d.kind == kZeroNumber) return zero(d.sign);
    if (s.kind == kInfinity || d.exp < s.exp - 1) return finish(c, d.sign, d.exp, d.mant);

    bool sign = d.sign;
    int exp = s.exp;
    uint64_t rest = d.mant;
    uint32_t q = 0;
    if (d.exp < s.exp) {
        // 1/4 < |dst / src| < 1: the quotient is 0, or 1 if rounding to nearest and |dst| > |src| / 2
        exp = d.exp;
        if (nearest && rest > s.mant) {
            rest = s.mant - (rest - s.mant);
            q = 1;
            sign = !sign;
        }
    } else {
        for (int steps = d.exp - s.exp;; steps--) {
            if (rest >= s.mant) {
                rest -= s.mant;
                q |= 1;
            }
            // rest < s.mant
            if (steps == 0) break;
            q <<= 1;
            if (rest & kTop) {
                // 2 * rest >= 2^64 > s.mant: subtract here, where the carry is known. The result is below s.mant.
                rest = (rest << 1) - s.mant;
                q |= 1;
            } else {
                rest <<= 1;
            }
        }
        if (nearest) {
            const uint64_t other = s.mant - rest;
            if (rest > other || (rest == other && (q & 1))) {
                rest = other;
                q++;
                sign = !sign;
            }
        }
    }
    quotient = (uint8_t)(quotientSign | (q & 0x7f));
    if (rest == 0) return zero(d.sign);
    const int shift = leadingZeros(rest);
    return finish(c, sign, exp - shift, rest << shift);
}

} // namespace fpu
} // namespace m68k
