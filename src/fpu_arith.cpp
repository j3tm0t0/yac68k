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

} // namespace

uint64_t detail::roundMantissa(Rounding mode, int bits, bool sign, int& exp, U128 m) {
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

namespace {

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
    if (c.intermediate) {
        const Intermediate exact = {sign, exp, m.hi, m.lo, f.bits};
        *c.intermediate = exact;
    }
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

// The second bit after a mantissa of 64 bits. Rounding does not need it, but the MC68040 shows it in its state frames,
// so a quotient or root has it in Context::intermediate.
const uint64_t kRound = (uint64_t)1 << 62;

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
    // The rest of the quotient is rest / s.mant. It is never 1/4, 1/2 or 3/4: the quotient would then be an odd number
    // of 65 or 66 bits (times a power of two) that divides d.mant times a power of two, and so d.mant with its 64 bits.
    U128 m = {q, 0};
    if (rest) {
        const uint64_t other = s.mant - rest;
        m.lo = rest > other ? kTop | 1 : 1;
        if (c.intermediate) {
            rest = rest > other ? rest - other : rest << 1;
            if (rest > s.mant - rest) m.lo |= kRound;
        }
    }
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
    // The exact root is above root + 1/2 if rest > root, and never equal to it. The same for the next bit, after one
    // more step: the square of a root of 65 or 66 bits has more bits than the radicand.
    U128 m = {root, 0};
    if (rest.hi || rest.lo > root) {
        m.lo = kTop | 1;
    } else if (rest.lo) {
        m.lo = 1;
    }
    if (c.intermediate && m.lo) {
        const uint64_t guard = m.lo >> 63;
        rest = shiftLeft(rest, 2);
        if (guard) {
            const U128 trial = {root >> 62, (root << 2) | 1};
            rest = subtract(rest, trial);
        }
        const U128 longer = {root >> 63, (root << 1) | guard};
        if (less(longer, rest)) m.lo |= kRound;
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
