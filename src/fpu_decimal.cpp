// yac68k: packed decimal and the constants of FMOVECR (see fpu_arith.h). Apart from the rest of the arithmetic, because
// the FPU of the MC68040 has neither, and a linker takes whole object files from a library.
#include "fpu_internal.h"

namespace m68k {
namespace fpu {

using namespace detail;

namespace {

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

// Rounded as an MC68882 does it (measured, #330): to the bits of the selected precision, with the exponent of the
// extended format, so that no constant overflows (UM 4-70: OVFL is cleared). Its ROM has less of some constants than
// they have: log10(2) and e are below the middle of two extended numbers, log10(e) is an extended number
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
            const bool below = offset == 0x0b || offset == 0x0c;
            const U128 m = {k.high, below ? 1 : offset == 0x0e ? 0 : k.low};
            const int bits = c.precision == kSingle ? 24 : c.precision == kDouble ? 53 : 64;
            int exp = k.exp + kBias;
            // (it drops m.lo for less than 64 bits: no constant is that near to a number or to the middle of two)
            const uint64_t mant = roundMantissa(c.rounding, bits, false, exp, m);
            if (m.lo || mant != m.hi) c.exc |= kInex2;
            return pack(false, exp, mant);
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

} // namespace fpu
} // namespace m68k
