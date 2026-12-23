// yac68k: transcendental functions of the MC68881/MC68882. See fpu_arith.h.
//
// Every function computes a Real of 128 bits with a relative error below 2^-110 and rounds it once, so the result is
// the correctly rounded one unless the exact value is within 2^-46 units of a rounding boundary (docs/fpu.md).
#include "fpu_internal.h"

namespace m68k {
namespace fpu {

using namespace detail;

namespace {

// m * 2^(exp - 127), with bit 63 of m.hi set, or zero if m.hi is 0
struct Real {
    bool sign;
    int exp;
    U128 m;
};

// Constants and tables, rounded to 128 bits
struct Constant {
    int16_t exp;
    uint64_t hi, lo;
};
#include "fpu_tables.inc"

Real real(bool sign, int exp, uint64_t hi, uint64_t lo = 0) {
    Real r = {sign, exp, {hi, lo}};
    return r;
}

Real real(const Constant& c) { return real(false, c.exp, c.hi, c.lo); }

Real real(const Number& n) { return real(n.sign, n.exp - kBias, n.mant); }

const Real kOneReal = {false, 0, {kTop, 0}};
const Real kTwoReal = {false, 1, {kTop, 0}};

Real fromInt(int v) {
    if (v == 0) return real(false, 0, 0);
    const uint64_t magnitude = v < 0 ? 0 - (uint64_t)(int64_t)v : (uint64_t)v;
    const int shift = leadingZeros(magnitude);
    return real(v < 0, 63 - shift, magnitude << shift);
}

Real absolute(Real a) {
    a.sign = false;
    return a;
}

// a * 2^n
Real scaled(Real a, int n) {
    a.exp += n;
    return a;
}

// Relative error below 6 * 2^-128 < 2^-125, always toward zero
Real operator*(const Real& a, const Real& b) {
    if (!(a.m.hi & b.m.hi & kTop)) return real(false, 0, 0); // one of them is 0
    // Without a.m.lo * b.m.lo
    U128 p = multiply(a.m.hi, b.m.hi);
    const U128 x = multiply(a.m.hi, b.m.lo), y = multiply(a.m.lo, b.m.hi);
    const uint64_t rest = x.lo + y.lo;
    const uint64_t addends[] = {x.hi, y.hi, rest < x.lo ? 1u : 0u};
    for (int i = 0; i < 3; i++) {
        p.lo += addends[i];
        if (p.lo < addends[i]) p.hi++;
    }
    int exp = a.exp + b.exp + 1;
    if (!(p.hi & kTop)) {
        p = shiftLeft(p, 1);
        p.lo |= rest >> 63;
        exp--;
    }
    return real(a.sign != b.sign, exp, p.hi, p.lo);
}

// The error is below 2^-126 times the larger one of the operands and the result. If bit 0 of the larger operand is 0,
// as in 1 + tiny, the result is not exact when something was lost, and it is on the right side of that operand.
Real operator+(const Real& x, const Real& y) {
    if (x.m.hi == 0) return y;
    if (y.m.hi == 0) return x;
    const bool swap = x.exp != y.exp ? x.exp < y.exp : less(x.m, y.m);
    Real a = swap ? y : x;
    const Real& b = swap ? x : y;
    const U128 n = shiftRightSticky(b.m, a.exp - b.exp);
    if (a.sign != b.sign) {
        a.m = subtract(a.m, n);
        if (a.m.hi == 0 && a.m.lo == 0) return real(false, 0, 0);
        if (a.m.hi == 0) {
            a.m.hi = a.m.lo;
            a.m.lo = 0;
            a.exp -= 64;
        }
        const int shift = leadingZeros(a.m.hi);
        a.m = shiftLeft(a.m, shift);
        a.exp -= shift;
        return a;
    }
    const uint64_t lo = a.m.lo + n.lo, carry = lo < n.lo ? 1 : 0;
    const uint64_t hi = a.m.hi + n.hi + carry;
    a.m.lo = lo;
    const bool overflow = carry ? hi <= a.m.hi : hi < a.m.hi;
    if (overflow) {
        a.m.hi = hi;
        a.m = shiftRightSticky(a.m, 1);
        a.m.hi |= kTop;
        a.exp++;
        return a;
    }
    a.m.hi = hi;
    return a;
}

Real operator-(const Real& a, Real b) {
    b.sign = !b.sign;
    return a + b;
}

// Neither is 0. Relative error below 2^-127, toward zero
Real operator/(const Real& a, const Real& b) {
    // One quotient bit per step. rest < b.m before each step
    U128 rest = a.m, q = {0, 0};
    int exp = a.exp - b.exp, steps = 128;
    if (less(rest, b.m)) {
        exp--;
    } else {
        rest = subtract(rest, b.m);
        q.lo = 1;
        steps = 127;
    }
    while (steps--) {
        const bool carry = (rest.hi & kTop) != 0;
        rest = shiftLeft(rest, 1);
        q = shiftLeft(q, 1);
        if (carry || !less(rest, b.m)) {
            rest = subtract(rest, b.m);
            q.lo |= 1;
        }
    }
    return real(a.sign != b.sign, exp, q.hi, q.lo);
}

// a / n for 1 < n < 2^16. Relative error below 2^-127, toward zero
Real divide(const Real& a, uint32_t n) {
    if (a.m.hi == 0) return a;
    // 32 more bits than a.m, so that the quotient has at least 128
    const uint32_t digits[] = {(uint32_t)(a.m.hi >> 32), (uint32_t)a.m.hi, (uint32_t)(a.m.lo >> 32), (uint32_t)a.m.lo,
                               0};
    uint32_t q[5];
    uint64_t rest = 0;
    for (int i = 0; i < 5; i++) {
        rest = rest << 32 | digits[i];
        q[i] = (uint32_t)(rest / n);
        rest %= n;
    }
    U128 m = {(uint64_t)q[0] << 32 | q[1], (uint64_t)q[2] << 32 | q[3]};
    const int shift = leadingZeros(m.hi);
    m = shiftLeft(m, shift);
    m.lo |= q[4] >> (32 - shift); // n > 1, so shift is not 0
    return real(a.sign, a.exp - shift, m.hi, m.lo);
}

// The end of every function. exact: the Real is the result itself. Otherwise the result has no finite binary fraction,
// so it is inexact even if the 128 bits look like a number with 64.
Extended finish(Context& c, Real r, bool exact = false) {
    if (!exact) r.m.lo |= 1;
    return detail::finish(c, c.precision, r.sign, r.exp + kBias, r.m);
}

// e^r - 1 for |r| < 0.011: r + r^2 / 2! + ..., 14 terms. Relative error below 2^-125
Real smallExponential(const Real& r) {
    Real h = real(false, 0, 0);
    for (uint32_t k = 14; k >= 2; k--) h = divide(r * (kOneReal + h), k);
    return r + r * h;
}

// base^x = 2^n * 2^(i / 32) * (1 + s)
//
// The relative error is that of 1 + s, 2^-123 or less, plus the absolute error of r. r is the difference of at most two
// products with a size of |x| * ln(base). Relative to that size, each product has an error of 6 * 2^-128 and 2^-128 more
// for the constant, and the subtraction one of 2 * 2^-128 (its operands are close to each other). Results in the range
// of extended precision have |x| * ln(base) < 11400, so the error of r is below 16 * 2^-128 * 11400 < 2^-110.5, and the
// total below 2^-110.
//
// e^x - 1 divides the absolute error by |e^x - 1|. For |x| < 0.0108 it is s itself. Up to |x| = 1 the error is 2^-122
// at most, and is divided by 0.0107 or more. A larger x at most doubles the relative error of e^x, of which there is
// 2^-124 per unit of |x|; for a negative one e^x also becomes small.
struct Exponential {
    int n;  // |n| < 2^17
    int i;  // -16 to 15
    Real s; // e^r - 1, |r| < 0.011
    Real power() const { return scaled(real(kPowersOfTwo[i + 16]), n) * (kOneReal + s); }
    Real powerMinusOne() const;
};

enum Base { kBase2, kBaseE, kBase10 };

// |x| < 2^16 for base 2, else 2^15
Exponential exponential(const Real& x, Base base) {
    // The nearest integer to 32 * log2(base) * |x|
    Real y = absolute(x);
    if (base != kBase2) y = y * real(base == kBaseE ? kLog2E : kLog2Ten);
    int steps = y.exp < -6 ? 0 : (int)(((y.m.hi >> (57 - y.exp)) + 1) >> 1);
    if (x.sign) steps = -steps;
    Exponential e;
    const int kOffset = 1 << 20; // makes the dividend positive
    e.n = (steps + 16 + 32 * kOffset) / 32 - kOffset;
    e.i = steps - 32 * e.n;
    const Real part = scaled(fromInt(steps), -5);
    if (base == kBase2) {
        e.s = smallExponential((x - part) * real(kLnTwo));
    } else {
        e.s = smallExponential((base == kBaseE ? x : x * real(kLnTen)) - part * real(kLnTwo));
    }
    return e;
}

Real Exponential::powerMinusOne() const {
    const Real t = scaled(real(kPowersOfTwo[i + 16]), n); // 1 for a small x, and then the result is just s
    return (t - kOneReal) + t * s;
}

bool isInteger(const Number& s) {
    if (s.exp < kBias) return false;
    return s.exp >= kBias + 63 || (s.mant << (s.exp - kBias) << 1) == 0;
}

// The operands that need no calculation: NANs, zeros, infinities. False for the others
bool special(Context& c, const Number& s, Extended src, Extended atZero, Extended atInfinity, Extended atMinusInfinity,
             Extended& result) {
    switch (s.kind) {
    case kNan: result = quiet(c, src); return true;
    case kZeroNumber: result = atZero; return true;
    case kInfinity: result = s.sign ? atMinusInfinity : atInfinity; return true;
    default: return false;
    }
}

const Extended kOneExtended = {kBias, kTop};

// 2^x, e^x and 10^x
Extended power(Context& c, Extended src, Base base) {
    const Number s = unpack(src);
    Extended result;
    if (special(c, s, src, kOneExtended, infinity(false), zero(false), result)) return result;
    const bool integer = isInteger(s);
    if (s.exp >= kBias + (base == kBase2 ? 16 : 15)) {
        // Far outside the range, also that of Context::exceptional
        return finish(c, real(false, s.sign ? -0x10000 : 0x10000, kTop), base == kBase2 && integer);
    }
    if (base == kBase10 && integer && !s.sign && s.exp < kBias + 5) {
        const int n = (int)(s.mant >> (kBias + 63 - s.exp));
        if (n <= 27) { // 5^27 < 2^64
            uint64_t five = 1;
            for (int i = 0; i < n; i++) five *= 5;
            const int shift = leadingZeros(five);
            return finish(c, real(false, n + 63 - shift, five << shift), true);
        }
    }
    return finish(c, exponential(real(s), base).power(), base == kBase2 && integer);
}

// Below 2^-40 the first two terms of a series are enough: the next one is smaller by a factor of 2^-160. The general
// way would not show on which side of x the result is.
bool tiny(const Real& x) { return x.exp < -40; }

// The square root of a > 0. Relative error below 2^-125
Real root(const Real& a) {
    // a = m * 4^n with 1 <= m < 4. 1 + (m - 1) / 3 is off by up to 6 %, and each step of Newton's method squares the
    // error and halves it: 2^-9, 2^-19, 2^-39, 2^-80, 2^-161. What remains is the rounding error of the last step.
    Real m = a;
    m.exp = a.exp % 2 ? 1 : 0;
    Real r = divide(m + kTwoReal, 3);
    for (int i = 0; i < 5; i++) r = scaled(r + m / r, -1);
    return scaled(r, (a.exp - m.exp) / 2);
}

// 2 * atanh(z) for |z| < 0.0112: 2 * (z + z^3 / 3 + ...), 11 terms. Relative error below 2^-124
Real twiceArtanh(const Real& z) {
    const Real square = z * z;
    Real h = real(false, 0, 0);
    for (uint32_t k = 21; k >= 3; k -= 2) h = square * (divide(kOneReal, k) + h);
    return scaled(z + z * h, 1);
}

// ln(x) = exp * ln(2) + rest for x > 0; rest is 0 for powers of two
//
// Where the two parts of a sum have opposite signs, here and in ln(f) + 2 * atanh(...), the result is at least about
// half as large as the larger part, so the relative error at most doubles. It stays below 2^-121.
struct Logarithm {
    int exp;
    Real rest;
    Real natural() const { return fromInt(exp) * real(kLnTwo) + rest; }
};

Logarithm logarithm(Real x) {
    // x = 2^exp * m with 23/32 <= m < 46/32, and f = i / 32 next to it: ln(m) = ln(f) + 2 * atanh((m - f) / (m + f))
    Logarithm l;
    l.exp = x.exp;
    x.exp = 0;
    if (x.m.hi >> 58 >= 46) {
        x.exp = -1;
        l.exp++;
    }
    const int i = (int)(((x.m.hi >> (57 - x.exp)) + 1) >> 1);
    const Real f = scaled(fromInt(i), -5);
    l.rest = real(kLogarithms[i - 23]);
    l.rest.sign = i < 32;
    const Real difference = x - f;
    if (difference.m.hi) l.rest = l.rest + twiceArtanh(difference / (x + f));
    return l;
}

// ln(1 + x) for x > -1, x not 0. From 2^-6 the error of 1 + x, up to 2^-126, counts relative to the logarithm, which is
// at least 0.0155: below 2^-119.9, and the total below 2^-119. For an x of 64 bits 1 + x is exact.
Real logarithmPlusOne(const Real& x) {
    // 1 + x would lose the last bits of a small x
    if (x.exp < -6) return twiceArtanh(x / (kTwoReal + x));
    return logarithm(kOneReal + x).natural();
}

// atan(x) for x > 0
Real arcTangent(Real x) {
    const bool inverse = x.exp >= 0;
    if (inverse) x = kOneReal / x; // pi / 2 - atan(1 / x)
    // f = i / 32 next to x: atan(x) = atan(f) + atan(t) with t = (x - f) / (1 + x * f), |t| <= 1/64
    const int i = x.exp < -6 ? 0 : (int)(((x.m.hi >> (57 - x.exp)) + 1) >> 1);
    Real t = x, result = real(kArcTangents[i]);
    if (i) {
        const Real f = scaled(fromInt(i), -5);
        t = x - f;
        if (t.m.hi) t = t / (kOneReal + x * f);
    }
    if (t.m.hi) {
        // t - t^3 / 3 + ..., 12 terms
        const Real square = t * t;
        Real h = real(false, 0, 0);
        for (uint32_t k = 23; k >= 3; k -= 2) h = square * (divide(kOneReal, k) - h);
        result = result + (t - t * h);
    }
    return inverse ? real(kHalfPi) - result : result;
}

// The order of |s| and 1: -1, 0, 1. Not for zeros and NANs
int compareWithOne(const Number& s) {
    if (s.exp < kBias) return -1;
    return s.kind == kFinite && s.exp == kBias && s.mant == kTop ? 0 : 1;
}

Extended divisionByZero(Context& c, bool sign) {
    c.exc |= kDz;
    return infinity(sign);
}

// n if x = 10^n for n = 0 to 27, else -1
int exponentOfTen(const Number& s) {
    uint64_t five = 1;
    for (int n = 0; n <= 27; n++) {
        const int shift = leadingZeros(five);
        if (s.mant == five << shift && s.exp == kBias + n + 63 - shift) return n;
        five *= 5;
    }
    return -1;
}

// ln(x), log2(x) and log10(x)
Extended logarithm(Context& c, Extended src, Base base) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return divisionByZero(c, true);
    if (s.sign) return operandError(c);
    if (s.kind == kInfinity) return infinity(false);
    if (compareWithOne(s) == 0) return zero(false);
    const Logarithm l = logarithm(real(s));
    if (base == kBaseE) return finish(c, l.natural());
    if (base == kBase2) {
        // Exact for the powers of two
        if (l.rest.m.hi == 0) return finish(c, fromInt(l.exp), true);
        return finish(c, fromInt(l.exp) + l.rest * real(kLog2E));
    }
    const int n = exponentOfTen(s);
    if (n > 0) return finish(c, fromInt(n), true);
    return finish(c, l.natural() * real(kLog10E));
}

// |x| = (n + r / (pi / 2)) * pi / 2 with |r| <= pi / 4; only n modulo 4 is known
struct Quadrant {
    int n;
    Real r;
};

// Any x of 64 bits (x.m.lo is 0), by multiplication with those bits of 2 / pi that matter (Payne and Hanek). No operand comes closer to a
// multiple of pi / 2 than 2^-77 quarter turns (tests/fpu_reduction_proof.py), so the relative error of r is below
// 2^-124.
Quadrant reduce(const Real& x) {
    Quadrant result = {0, absolute(x)};
    if (x.exp < -1) return result;
    // |x| = mant * 2^e. Bits of 2 / pi above 2^(2 - e) contribute multiples of 4 to the product: start at the word with
    // the first bit after them. Ten words leave an error below 2^-223.
    const uint32_t mant[] = {(uint32_t)x.m.hi, (uint32_t)(x.m.hi >> 32)};
    const int e = x.exp - 63;
    const int start = e < 2 ? 0 : (e - 2) / 32;
    uint32_t p[13]; // the product, least significant word first
    uint64_t carry = 0;
    for (int i = 0; i < 12; i++) {
        // Two words of mant: the sum of two products and the carry can have 66 bits, so add them in halves
        uint64_t low = carry & 0xffffffff, high = carry >> 32;
        for (int j = 0; j < 2; j++) {
            if (i - j < 0 || i - j > 9) continue;
            const uint64_t product = (uint64_t)mant[j] * kTwoOverPi[start + 9 - (i - j)];
            low += product & 0xffffffff;
            high += product >> 32;
        }
        p[i] = (uint32_t)low;
        carry = high + (low >> 32);
    }
    p[12] = 0;
    // The product counts 2^(e - 32 * (start + 10)). Shift the binary point to between p[11] and p[12].
    const int shift = 64 + e - 32 * start;
    const int words = shift / 32, bits = shift % 32;
    for (int i = 12; i >= 0; i--) {
        const uint32_t upper = i >= words ? p[i - words] : 0, lower = i > words ? p[i - words - 1] : 0;
        p[i] = upper << bits | (bits ? lower >> (32 - bits) : 0);
    }
    result.n = (int)(p[12] & 3);
    const bool above = (p[11] >> 31) != 0;
    if (above) {
        // Nearer to the next multiple: 1 - fraction. The lowest words are 0 or do not matter
        result.n++;
        for (int i = 0; i < 12; i++) p[i] = ~p[i];
    }
    int top = 11;
    while (p[top] == 0) top--; // at least 9
    U128 m = {(uint64_t)p[top] << 32 | p[top - 1], (uint64_t)p[top - 2] << 32 | p[top - 3]};
    const int zeros = leadingZeros(m.hi);
    m = shiftLeft(m, zeros);
    m.lo |= (uint64_t)p[top - 4] << zeros >> 32;
    result.r = real(above, -1 - 32 * (11 - top) - zeros, m.hi, m.lo) * real(kHalfPi);
    return result;
}

// sin(r) and cos(r) for |r| <= pi / 4, 16 terms each. Relative error below 2^-123
Real sineSeries(const Real& r) {
    const Real square = r * r;
    Real h = real(false, 0, 0);
    for (uint32_t k = 32; k >= 2; k -= 2) h = divide(square * (kOneReal - h), k * (k + 1));
    return r - r * h;
}

Real cosineSeries(const Real& r) {
    const Real square = r * r;
    Real h = real(false, 0, 0);
    for (uint32_t k = 32; k >= 2; k -= 2) h = divide(square * (kOneReal - h), k * (k - 1));
    return kOneReal - h;
}

// sin(q.r + n * pi / 2)
Real sine(const Quadrant& q, int n) {
    Real v = n & 1 ? cosineSeries(q.r) : sineSeries(q.r);
    if (n & 2) v.sign = !v.sign;
    return v;
}

Real sineOf(const Number& s, const Quadrant& q) {
    Real v = sine(q, q.n);
    if (s.sign) v.sign = !v.sign;
    return v;
}

Real cosineOf(const Quadrant& q) { return sine(q, q.n + 1); }

} // namespace

Extended twotox(Context& c, Extended src) { return power(c, src, kBase2); }
Extended etox(Context& c, Extended src) { return power(c, src, kBaseE); }
Extended tentox(Context& c, Extended src) { return power(c, src, kBase10); }

Extended etoxm1(Context& c, Extended src) {
    const Number s = unpack(src);
    Extended result;
    if (special(c, s, src, zero(s.sign), infinity(false), pack(true, kBias, kTop), result)) return result;
    Real x = real(s);
    if (x.exp >= 15) {
        if (!s.sign) return finish(c, real(false, 0x10000, kTop));
        x = real(true, 14, kTop); // e^x is below 2^-20000 as well
    }
    return finish(c, exponential(x, kBaseE).powerMinusOne());
}

Extended sinh(Context& c, Extended src) {
    const Number s = unpack(src);
    Extended result;
    if (special(c, s, src, zero(s.sign), infinity(false), infinity(true), result)) return result;
    const Real x = real(s);
    if (tiny(x)) return finish(c, x + divide(x * x * x, 6));
    if (x.exp >= 15) return finish(c, real(s.sign, 0x10000, kTop));
    const Real t = exponential(absolute(x), kBaseE).powerMinusOne();
    Real r = scaled(t + t / (t + kOneReal), -1);
    r.sign = s.sign;
    return finish(c, r);
}

Extended cosh(Context& c, Extended src) {
    const Number s = unpack(src);
    Extended result;
    if (special(c, s, src, kOneExtended, infinity(false), infinity(false), result)) return result;
    const Real x = real(s);
    if (tiny(x)) return finish(c, kOneReal + scaled(x * x, -1));
    if (x.exp >= 15) return finish(c, real(false, 0x10000, kTop));
    const Real t = exponential(absolute(x), kBaseE).power();
    return finish(c, scaled(t + kOneReal / t, -1));
}

Extended tanh(Context& c, Extended src) {
    const Number s = unpack(src);
    Extended result;
    if (special(c, s, src, zero(s.sign), kOneExtended, pack(true, kBias, kTop), result)) return result;
    const Real x = real(s);
    if (tiny(x)) return finish(c, x - divide(x * x * x, 3));
    // From 64 on 1 - tanh(|x|) is less than 2^-180
    if (x.exp >= 6) return finish(c, real(s.sign, -1, ~(uint64_t)0, ~(uint64_t)0));
    const Real t = exponential(scaled(absolute(x), 1), kBaseE).powerMinusOne();
    Real r = t / (t + kTwoReal);
    r.sign = s.sign;
    return finish(c, r);
}

Extended logn(Context& c, Extended src) { return logarithm(c, src, kBaseE); }
Extended log2(Context& c, Extended src) { return logarithm(c, src, kBase2); }
Extended log10(Context& c, Extended src) { return logarithm(c, src, kBase10); }

Extended lognp1(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return zero(s.sign);
    if (s.sign && compareWithOne(s) >= 0) {
        return compareWithOne(s) == 0 ? divisionByZero(c, true) : operandError(c);
    }
    if (s.kind == kInfinity) return infinity(false);
    const Real x = real(s);
    // Two terms of the series, as for tiny(); the third one is smaller by a factor of 2^-128
    if (x.exp < -64) return finish(c, x - scaled(x * x, -1));
    return finish(c, logarithmPlusOne(x));
}

Extended atanh(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return zero(s.sign);
    const int order = compareWithOne(s);
    if (order > 0) return operandError(c);
    // Minus infinity for +1 and plus infinity for -1, as all manuals say (UM 4-26 and 6-13). Probably their error, see
    // docs/fpu.md. The mathematical signs would be divisionByZero(c, s.sign).
    if (order == 0) return divisionByZero(c, !s.sign);
    const Real x = real(s);
    if (tiny(x)) return finish(c, x + divide(x * x * x, 3));
    const Real a = absolute(x);
    Real r = scaled(logarithmPlusOne(scaled(a, 1) / (kOneReal - a)), -1);
    r.sign = s.sign;
    return finish(c, r);
}

Extended atan(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return zero(s.sign);
    Real r = real(kHalfPi);
    if (s.kind == kFinite) {
        const Real x = real(s);
        if (tiny(x)) return finish(c, x - divide(x * x * x, 3));
        r = arcTangent(absolute(x));
    }
    r.sign = s.sign;
    return finish(c, r);
}

Extended asin(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return zero(s.sign);
    const int order = compareWithOne(s);
    if (order > 0) return operandError(c);
    Real r = real(kHalfPi);
    if (order < 0) {
        const Real x = real(s);
        if (tiny(x)) return finish(c, x + divide(x * x * x, 6));
        const Real a = absolute(x);
        r = arcTangent(a / root((kOneReal - a) * (kOneReal + a)));
    }
    r.sign = s.sign;
    return finish(c, r);
}

Extended acos(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kZeroNumber) return finish(c, real(kHalfPi));
    const int order = compareWithOne(s);
    if (order > 0) return operandError(c);
    if (order == 0) return s.sign ? finish(c, scaled(real(kHalfPi), 1)) : zero(false);
    const Real x = real(s);
    return finish(c, scaled(arcTangent(root((kOneReal - x) / (kOneReal + x))), 1));
}

void sincos(Context& c, Extended src, Extended& sine, Extended& cosine) {
    const Number s = unpack(src);
    if (s.kind != kFinite) {
        sine = s.kind == kNan ? quiet(c, src) : s.kind == kInfinity ? operandError(c) : zero(s.sign);
        cosine = s.kind == kZeroNumber ? kOneExtended : sine;
        return;
    }
    const Quadrant q = reduce(real(s));
    sine = finish(c, sineOf(s, q));
    cosine = finish(c, cosineOf(q));
}

Extended sin(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kInfinity) return operandError(c);
    if (s.kind == kZeroNumber) return zero(s.sign);
    return finish(c, sineOf(s, reduce(real(s))));
}

Extended cos(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kInfinity) return operandError(c);
    if (s.kind == kZeroNumber) return kOneExtended;
    const Quadrant q = reduce(real(s));
    return finish(c, cosineOf(q));
}

Extended tan(Context& c, Extended src) {
    const Number s = unpack(src);
    if (s.kind == kNan) return quiet(c, src);
    if (s.kind == kInfinity) return operandError(c);
    if (s.kind == kZeroNumber) return zero(s.sign);
    const Real x = real(s);
    if (tiny(x)) return finish(c, x + divide(x * x * x, 3));
    const Quadrant q = reduce(x);
    return finish(c, sineOf(s, q) / cosineOf(q));
}

} // namespace fpu
} // namespace m68k
