// Tests of src/fpu_arith.cpp with cases derived from the MC68881/MC68882 User's Manual (UM) and the M68000 Family
// Programmer's Reference Manual (PRM), and a checksum over generated cases that fpu_oracle_test.cpp checks with MPFR.
#include <stdio.h>

#include "fpu_arith_cases.h"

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

#define CHECK_X(x, se, m)               \
    do {                                \
        const Extended x_ = (x);        \
        CHECK_EQ(x_.signExp, se);       \
        CHECK_EQ(x_.mant, m);           \
    } while (0)

Extended ext(uint16_t signExp, uint64_t mant) {
    Extended x = {signExp, mant};
    return x;
}

Context ctx(Rounding r = kToNearest, Precision p = kExtended) {
    Context c = {r, p, 0};
    return c;
}

const uint64_t kOne = 0x8000000000000000ULL;
const uint64_t kOnes = 0xffffffffffffffffULL;
const Extended kInf = {0x7fff, 0};
const Extended kMinusInf = {0xffff, 0};
const Extended kZero = {0, 0};
const Extended kMinusZero = {0x8000, 0};

void testLoad() {
    CHECK_X(fromInteger(0), 0, 0);
    CHECK_X(fromInteger(1), 0x3fff, kOne);
    CHECK_X(fromInteger(-3), 0xc000, 0xc000000000000000ULL);
    CHECK_X(fromInteger(-2147483647 - 1), 0xc01e, kOne);
    CHECK_X(fromInteger(2147483647), 0x401d, 0xfffffffe00000000ULL);
    CHECK_X(fromSingle(0x3fc00000), 0x3fff, 0xc000000000000000ULL);      // 1.5
    CHECK_X(fromSingle(0x80000000), 0x8000, 0);
    CHECK_X(fromSingle(0x00000001), 0x3fff - 149, kOne);                 // denormalized: 2^-149
    CHECK_X(fromSingle(0xff800000), 0xffff, 0);
    CHECK_X(fromSingle(0x7f800001), 0x7fff, 0x8000010000000000ULL);      // still signaling
    CHECK_X(fromDouble(0xbff8000000000000ULL), 0xbfff, 0xc000000000000000ULL);
    CHECK_X(fromDouble(0x0000000000000001ULL), 0x3fff - 1074, kOne);
    CHECK_X(fromDouble(0x7ff0000000000000ULL), 0x7fff, 0);
    CHECK_X(fromDouble(0x7fffffffffffffffULL), 0x7fff, 0xfffffffffffff800ULL);
}

// The FPU does not distinguish redundant encodings (UM 3-4), and exponent 0 has no other bias than the rest
void testMove() {
    Context c = ctx();
    CHECK_X(move(c, ext(0x4000, 0x4000000000000000ULL)), 0x3fff, kOne); // unnormalized 1.0
    CHECK_X(move(c, kZero), 0, 0);
    CHECK_X(move(c, ext(0xc000, 0)), 0x8000, 0);                        // unnormalized zero
    CHECK_X(move(c, ext(0x7fff, kOne)), 0x7fff, 0);                     // infinity: the integer bit does not matter
    CHECK_X(move(c, ext(0, kOne)), 0, kOne);                            // the smallest normalized number
    CHECK_EQ(c.exc, 0);
    CHECK_X(move(c, ext(1, 0x2000000000000000ULL)), 0, 0x4000000000000000ULL); // unnormalized to denormalized
    CHECK_EQ(c.exc, kUnfl);                                             // tiny, although exact (UM 4-63, 6-13)

    c = ctx(kToNearest, kSingle);
    CHECK_X(move(c, ext(0x3fff, 0x8000008000000000ULL)), 0x3fff, kOne); // a tie goes to even
    CHECK_X(move(c, ext(0x3fff, 0x8000018000000000ULL)), 0x3fff, 0x8000020000000000ULL);
    CHECK_X(move(c, ext(0x3fff, kOnes)), 0x4000, kOne);
    CHECK_EQ(c.exc, kInex2);

    // Largest and smallest single precision numbers, in extended format (UM 6-16)
    c = ctx(kToMinusInfinity, kSingle);
    CHECK_X(move(c, ext(0x407f, kOne)), 0x407e, 0xffffff0000000000ULL);
    CHECK_EQ(c.exc, kOvfl); // INEX2 is not set by the overflow alone (UM 6-17)
    CHECK_X(move(c, ext(0xc07f, kOne)), 0xffff, 0);
    c = ctx(kToPlusInfinity, kSingle);
    CHECK_X(move(c, ext(0x0001, kOne)), 0x3fff - 149, kOne);
    CHECK_X(move(c, ext(0x8001, kOne)), 0x8000, 0);
    CHECK_EQ(c.exc, kUnfl | kInex2);
    c = ctx(kToZero, kDouble);
    CHECK_X(move(c, ext(0x7ffe, kOnes)), 0x43fe, 0xfffffffffffff800ULL);
    CHECK_EQ(c.exc, kOvfl | kInex2);
    c = ctx(kToZero);
    CHECK_X(add(c, ext(0x7ffe, kOne), ext(0x7ffe, kOne)), 0x7ffe, kOnes);
    CHECK_EQ(c.exc, kOvfl);

    // Tiny before rounding: UNFL stays set when the rounded result is a normalized number
    c = ctx(kToNearest, kDouble);
    CHECK_X(move(c, ext(0x3c00, kOnes)), 0x3c01, kOne);
    CHECK_EQ(c.exc, kUnfl | kInex2);
}

void testNan() {
    const Extended quietNan = ext(0xffff, 0x4000000000000123ULL), otherNan = ext(0x7fff, 0xc000000000000456ULL);
    const Extended signaling = ext(0x7fff, 0x0000000000000789ULL);
    Context c = ctx(kToNearest, kSingle);
    CHECK_X(move(c, quietNan), 0xffff, 0x4000000000000123ULL); // not rounded
    CHECK_EQ(c.exc, 0);
    CHECK_X(move(c, signaling), 0x7fff, 0x4000000000000789ULL);
    CHECK_X(toExtended(c, signaling), 0x7fff, 0x4000000000000789ULL);
    CHECK_EQ(toSingle(c, signaling), 0x7fc00000);
    CHECK_EQ(toDouble(c, ext(0xffff, 0x8000000000000fffULL)), 0xfff8000000000001ULL);
    CHECK_EQ(toInteger(c, signaling, 32), 0x40000000); // the top of the mantissa (UM 6-6), SNAN but not OPERR
    CHECK_EQ(c.exc, kSnan);
    c.exc = 0;
    CHECK_EQ(toInteger(c, otherNan, 16), 0xc000);
    CHECK_EQ(c.exc, kOperr);
    c.exc = 0;
    CHECK_X(add(c, quietNan, otherNan), 0xffff, 0x4000000000000123ULL); // the destination, not rounded
    CHECK_X(add(c, kInf, otherNan), 0x7fff, 0xc000000000000456ULL);
    CHECK_X(mul(c, quietNan, kZero), 0xffff, 0x4000000000000123ULL);
    CHECK_EQ(compare(c, fromInteger(1), quietNan), kCcNan | kCcN);
    CHECK_EQ(c.exc, 0);
    CHECK_X(mul(c, quietNan, signaling), 0xffff, 0x4000000000000123ULL);
    CHECK_EQ(c.exc, kSnan);
    c.exc = 0;
    CHECK_X(sub(c, fromInteger(1), signaling), 0x7fff, 0x4000000000000789ULL);
    CHECK_EQ(c.exc, kSnan);
    c.exc = 0;
    CHECK_X(div(c, quietNan, signaling), 0xffff, 0x4000000000000123ULL);
    CHECK_EQ(c.exc, kSnan);
    c.exc = 0;
    CHECK_X(sqrt(c, signaling), 0x7fff, 0x4000000000000789ULL);
    CHECK_EQ(c.exc, kSnan);
    c.exc = 0;
    uint8_t q = 0x5a;
    CHECK_X(remainder(c, otherNan, kZero, true, q), 0x7fff, 0xc000000000000456ULL);
    CHECK_EQ(q, 0x5a);
    CHECK_EQ(c.exc, 0);
}

void testStore() {
    Context c = ctx();
    CHECK_EQ(toSingle(c, fromInteger(-1)), 0xbf800000);
    CHECK_EQ(toDouble(c, fromInteger(-1)), 0xbff0000000000000ULL);
    CHECK_EQ(toSingle(c, kMinusInf), 0xff800000);
    CHECK_EQ(toDouble(c, kMinusZero), 0x8000000000000000ULL);
    CHECK_EQ(c.exc, 0);
    CHECK_EQ(toSingle(c, ext(0x3fff - 149, kOne)), 1);
    CHECK_EQ(toDouble(c, ext(0x3fff - 1074, kOne)), 1);
    CHECK_EQ(c.exc, kUnfl); // exact
    c.exc = 0;
    CHECK_EQ(toSingle(c, ext(0x407f, kOne)), 0x7f800000);
    CHECK_EQ(c.exc, kOvfl);

    // The precision in FPCR is ignored (UM 2-3)
    c = ctx(kToNearest, kSingle);
    CHECK_X(toExtended(c, ext(0x3fff, kOnes)), 0x3fff, kOnes);
    CHECK_EQ(toDouble(c, ext(0x3fff, 0x8000000000000800ULL)), 0x3ff0000000000001ULL);
    CHECK_EQ(c.exc, 0);

    c = ctx();
    CHECK_EQ(toInteger(c, fromInteger(-128), 8), 0x80);
    CHECK_EQ(toInteger(c, fromInteger(32767), 16), 0x7fff);
    CHECK_EQ(toInteger(c, fromInteger(-1), 32), 0xffffffff);
    CHECK_EQ(toInteger(c, kMinusZero, 32), 0);
    CHECK_EQ(c.exc, 0);
    CHECK_EQ(toInteger(c, ext(0x4000, 0xa000000000000000ULL), 8), 2); // 2.5
    CHECK_EQ(toInteger(c, ext(0x0000, 1), 8), 0);                     // underflow to 0 is only inexact (UM 6-11)
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_EQ(toInteger(c, fromInteger(128), 8), 0x7f);
    CHECK_EQ(toInteger(c, fromInteger(-129), 8), 0x80);
    CHECK_EQ(toInteger(c, kInf, 32), 0x7fffffff);
    CHECK_EQ(toInteger(c, kMinusInf, 16), 0x8000);
    CHECK_EQ(c.exc, kOperr);
}

void testAdd() {
    Context c = ctx();
    CHECK_X(add(c, fromInteger(2), fromInteger(3)), 0x4001, 0xa000000000000000ULL);
    CHECK_X(sub(c, fromInteger(2), fromInteger(3)), 0xbfff, kOne);
    CHECK_X(sub(c, kInf, kMinusInf), 0x7fff, 0);
    CHECK_X(add(c, fromInteger(1), kMinusInf), 0xffff, 0);
    CHECK_X(add(c, kZero, fromInteger(1)), 0x3fff, kOne);
    CHECK_X(sub(c, kZero, fromInteger(1)), 0xbfff, kOne);
    CHECK_X(sub(c, fromInteger(1), kZero), 0x3fff, kOne);
    // Zeros (UM 4-20): -0 only from two of them or when rounding toward minus infinity
    CHECK_X(add(c, kMinusZero, kMinusZero), 0x8000, 0);
    CHECK_X(add(c, kZero, kMinusZero), 0, 0);
    CHECK_X(sub(c, fromInteger(7), fromInteger(7)), 0, 0);
    // Adjacent numbers on both sides of a power of two: all 64 leading bits cancel
    CHECK_X(sub(c, fromInteger(1), ext(0x3ffe, kOnes)), 0x3fff - 64, kOne);
    CHECK_EQ(c.exc, 0);
    CHECK_X(add(c, fromInteger(1), ext(0x3fff - 64, kOne)), 0x3fff, kOne); // tie to even
    CHECK_X(add(c, fromInteger(1), ext(0x3fff - 64, kOne + 1)), 0x3fff, kOne + 1);
    CHECK_EQ(c.exc, kInex2);
    // Just past a tie, by a bit far below the 64 of the result: 1 - 2^-65 is halfway between two numbers
    CHECK_X(sub(c, fromInteger(1), ext(0x3fff - 65, kOne)), 0x3fff, kOne);
    CHECK_X(sub(c, fromInteger(1), ext(0x3fff - 65, kOne + 1)), 0x3ffe, kOnes);
    c = ctx(kToMinusInfinity);
    CHECK_X(add(c, kZero, kMinusZero), 0x8000, 0);
    CHECK_X(sub(c, fromInteger(7), fromInteger(7)), 0x8000, 0);
    CHECK_EQ(c.exc, 0);
    CHECK_X(sub(c, fromInteger(1), ext(0x0000, 1)), 0x3ffe, kOnes);
    CHECK_EQ(c.exc, kInex2);
    c = ctx();
    CHECK_X(add(c, kInf, kMinusInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
}

void testMultiply() {
    Context c = ctx();
    CHECK_X(mul(c, fromInteger(-6), fromInteger(7)), 0xc004, 0xa800000000000000ULL);
    CHECK_X(mul(c, kMinusZero, fromInteger(7)), 0x8000, 0);
    CHECK_X(mul(c, fromInteger(7), kZero), 0, 0);
    CHECK_X(mul(c, kInf, fromInteger(-7)), 0xffff, 0);
    CHECK_X(mul(c, fromInteger(-7), kMinusInf), 0x7fff, 0);
    CHECK_EQ(c.exc, 0);
    CHECK_X(mul(c, kInf, kZero), 0x7fff, kOnes);
    CHECK_X(mul(c, kZero, kInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
    c.exc = 0;
    CHECK_X(mul(c, ext(0, kOne), ext(0x3ffe, kOne)), 0, 0x4000000000000000ULL); // denormalized, exact
    CHECK_EQ(c.exc, kUnfl);
    c.exc = 0;
    // (1 + 2^-63)^2 * 2^-16385: denormalizing leaves a tie, except for the last bit of the exact product
    CHECK_X(mul(c, ext(0, kOne + 1), ext(0x3ffd, kOne + 1)), 0, 0x2000000000000001ULL);
    CHECK_EQ(c.exc, kUnfl | kInex2);
    c.exc = 0;
    CHECK_X(mul(c, ext(0, kOne), ext(0, kOne)), 0, 0);
    CHECK_EQ(c.exc, kUnfl | kInex2);
}

void testDivide() {
    Context c = ctx();
    CHECK_X(div(c, fromInteger(42), fromInteger(-7)), 0xc001, 0xc000000000000000ULL);
    CHECK_X(div(c, fromInteger(-7), kInf), 0x8000, 0);
    CHECK_X(div(c, kZero, fromInteger(-7)), 0x8000, 0);
    CHECK_X(div(c, kInf, kMinusZero), 0xffff, 0); // no DZ: the dividend is not in range
    CHECK_EQ(c.exc, 0);
    CHECK_X(div(c, fromInteger(1), fromInteger(3)), 0x3ffd, 0xaaaaaaaaaaaaaaabULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(div(c, fromInteger(1), kMinusZero), 0xffff, 0);
    CHECK_EQ(c.exc, kDz);
    c.exc = 0;
    CHECK_X(div(c, kZero, kZero), 0x7fff, kOnes);
    CHECK_X(div(c, kInf, kMinusInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
    c = ctx(kToZero);
    CHECK_X(div(c, fromInteger(1), fromInteger(3)), 0x3ffd, 0xaaaaaaaaaaaaaaaaULL);
}

void testSqrt() {
    Context c = ctx();
    CHECK_X(sqrt(c, fromInteger(144)), 0x4002, 0xc000000000000000ULL);
    CHECK_X(sqrt(c, ext(0, 1)), 0x3fff - 8223, kOne); // 2^-16446
    CHECK_X(sqrt(c, kMinusZero), 0x8000, 0);
    CHECK_X(sqrt(c, kInf), 0x7fff, 0);
    CHECK_EQ(c.exc, 0);
    CHECK_X(sqrt(c, fromInteger(2)), 0x3fff, 0xb504f333f9de6484ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(sqrt(c, fromInteger(-1)), 0x7fff, kOnes);
    CHECK_X(sqrt(c, kMinusInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
}

// The table of FCMP (UM 4-30). The I bit is never set.
void testCompare() {
    const Extended v[] = {kMinusInf, fromInteger(-2), fromInteger(-1), kMinusZero,
                          kZero,     fromInteger(1),  fromInteger(2),  kInf};
    Context c = ctx();
    for (int d = 0; d < 8; d++) {
        for (int s = 0; s < 8; s++) {
            const bool equal = d == s || ((d == 3 || d == 4) && (s == 3 || s == 4));
            const uint8_t want = equal ? (uint8_t)(kCcZ | (d <= 3 ? kCcN : 0)) : d < s ? kCcN : 0;
            CHECK_EQ(compare(c, v[d], v[s]), want);
        }
    }
    CHECK_EQ(compare(c, ext(0x3fff, kOne + 1), fromInteger(1)), 0);
    CHECK_EQ(compare(c, fromInteger(1), ext(0x3fff, kOne + 1)), kCcN);
    CHECK_EQ(compare(c, ext(0x4000, 0x4000000000000000ULL), fromInteger(1)), kCcZ); // unnormalized 1.0
    CHECK_EQ(c.exc, 0);
}

void testRemainder() {
    Context c = ctx();
    uint8_t q = 0;
    CHECK_X(remainder(c, fromInteger(17), fromInteger(5), false, q), 0x4000, kOne); // 17 = 3 * 5 + 2
    CHECK_EQ(q, 3);
    CHECK_X(remainder(c, fromInteger(18), fromInteger(-5), true, q), 0xc000, kOne); // 18 = 4 * 5 - 2
    CHECK_EQ(q, 0x84);
    CHECK_X(remainder(c, fromInteger(18), fromInteger(-5), false, q), 0x4000, 0xc000000000000000ULL);
    CHECK_EQ(q, 0x83);
    CHECK_X(remainder(c, fromInteger(15), fromInteger(10), true, q), 0xc001, 0xa000000000000000ULL); // tie: N = 2
    CHECK_EQ(q, 2);
    CHECK_X(remainder(c, fromInteger(5), fromInteger(10), true, q), 0x4001, 0xa000000000000000ULL);  // tie: N = 0
    CHECK_EQ(q, 0);
    CHECK_X(remainder(c, fromInteger(25), fromInteger(10), true, q), 0x4001, 0xa000000000000000ULL); // tie: N = 2
    CHECK_EQ(q, 2);
    CHECK_X(remainder(c, fromInteger(6), fromInteger(10), true, q), 0xc001, kOne);
    CHECK_EQ(q, 1);
    CHECK_X(remainder(c, fromInteger(-1000), fromInteger(1), true, q), 0x8000, 0); // the zero has the sign of dst
    CHECK_EQ(q, 0x80 | (1000 & 0x7f));
    CHECK_X(remainder(c, kMinusZero, fromInteger(3), true, q), 0x8000, 0);
    CHECK_EQ(q, 0x80);
    CHECK_X(remainder(c, fromInteger(3), kMinusInf, false, q), 0x4000, 0xc000000000000000ULL);
    CHECK_EQ(q, 0x80);
    // The largest difference of exponents: 2^(16383 + 16446) is a multiple of the smallest number
    CHECK_X(remainder(c, ext(0x7ffe, kOne), ext(0, 1), false, q), 0, 0);
    CHECK_EQ(q, 0);
    CHECK_EQ(c.exc, 0);
    q = 0x5a;
    CHECK_X(remainder(c, kInf, fromInteger(3), true, q), 0x7fff, kOnes);
    CHECK_X(remainder(c, fromInteger(3), kZero, false, q), 0x7fff, kOnes);
    CHECK_EQ(q, 0x5a);
    CHECK_EQ(c.exc, kOperr);
}

void testParts() {
    Context c = ctx();
    CHECK_X(absolute(c, fromInteger(-5)), 0x4001, 0xa000000000000000ULL);
    CHECK_X(absolute(c, kMinusInf), 0x7fff, 0);
    CHECK_X(absolute(c, ext(0xffff, kOnes)), 0xffff, kOnes); // a NAN keeps its sign
    CHECK_X(negate(c, fromInteger(5)), 0xc001, 0xa000000000000000ULL);
    CHECK_X(negate(c, kZero), 0x8000, 0);
    CHECK_X(negate(c, ext(0x7fff, kOnes)), 0x7fff, kOnes);
    CHECK_EQ(c.exc, 0);

    // The examples of UM 4-48 and 4-50: 137.57 and 12.45
    const Extended v = ext(0x4006, 0x8991eb851eb851ecULL);
    CHECK_X(integerPart(c, v), 0x4006, 0x8a00000000000000ULL); // 138
    CHECK_EQ(c.exc, kInex2);
    CHECK_X(truncate(c, v), 0x4006, 0x8900000000000000ULL);
    CHECK_X(truncate(c, ext(0x4002, 0xc733333333333333ULL)), 0x4002, 0xc000000000000000ULL);
    c = ctx(kToMinusInfinity);
    CHECK_X(integerPart(c, v), 0x4006, 0x8900000000000000ULL);
    c = ctx(kToPlusInfinity);
    CHECK_X(truncate(c, v), 0x4006, 0x8900000000000000ULL);
    CHECK_X(integerPart(c, ext(0xbffe, kOne)), 0x8000, 0); // -0.5: the zero keeps the sign
    CHECK_X(integerPart(c, ext(0, 1)), 0x3fff, kOne);
    c = ctx();
    CHECK_X(integerPart(c, ext(0x4000, 0xa000000000000000ULL)), 0x4000, kOne); // 2.5: even
    CHECK_X(integerPart(c, ext(0x4000, 0xe000000000000000ULL)), 0x4001, kOne); // 3.5
    CHECK_X(truncate(c, ext(0x3fff + 62, kOnes)), 0x3fff + 62, kOnes - 1);
    c.exc = 0;
    CHECK_X(integerPart(c, ext(0x7000, kOnes)), 0x7000, kOnes);
    CHECK_X(integerPart(c, kMinusInf), 0xffff, 0);
    CHECK_X(integerPart(c, kMinusZero), 0x8000, 0);
    CHECK_X(integerPart(c, fromInteger(-7)), 0xc001, 0xe000000000000000ULL);
    CHECK_EQ(c.exc, 0);

    CHECK_X(getExponent(c, fromInteger(-1)), 0, 0);
    CHECK_X(getExponent(c, fromInteger(-300)), 0x4002, kOne); // 8
    CHECK_X(getExponent(c, ext(0x3ff0, kOnes)), 0xc002, 0xf000000000000000ULL);
    CHECK_X(getExponent(c, kMinusZero), 0x8000, 0);
    CHECK_X(getMantissa(c, fromInteger(-6)), 0xbfff, 0xc000000000000000ULL);
    CHECK_X(getMantissa(c, kMinusZero), 0x8000, 0);
    CHECK_EQ(c.exc, 0);
    CHECK_X(getExponent(c, kMinusInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
    c.exc = 0;
    CHECK_X(getMantissa(c, kInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
    c.exc = 0;
    CHECK_X(getExponent(c, ext(0xffff, kOne + 1)), 0xffff, 0xc000000000000001ULL);
    CHECK_X(getMantissa(c, ext(0xffff, kOne + 1)), 0xffff, 0xc000000000000001ULL);
    CHECK_EQ(c.exc, kSnan);
}

void testScale() {
    Context c = ctx();
    CHECK_X(scale(c, fromInteger(-3), fromInteger(4)), 0xc004, 0xc000000000000000ULL);
    CHECK_X(scale(c, fromInteger(3), ext(0xc000, 0xffffffffffffffffULL)), 0x3ffd, 0xc000000000000000ULL); // -3.99...
    CHECK_X(scale(c, fromInteger(3), ext(0xbffe, kOnes)), 0x4000, 0xc000000000000000ULL);                 // -0.99...
    CHECK_X(scale(c, fromInteger(3), kMinusZero), 0x4000, 0xc000000000000000ULL);
    CHECK_X(scale(c, kMinusZero, fromInteger(20000)), 0x8000, 0);
    CHECK_X(scale(c, kMinusInf, fromInteger(-20000)), 0xffff, 0);
    CHECK_X(scale(c, ext(0x7fff, kOnes), kInf), 0x7fff, kOnes);
    CHECK_X(scale(c, fromInteger(1), ext(0xffff, kOnes)), 0xffff, kOnes);
    CHECK_EQ(c.exc, 0);
    CHECK_X(scale(c, ext(0x3fff - 63, kOne), fromInteger(-16383)), 0, 1);
    CHECK_EQ(c.exc, kUnfl);
    c.exc = 0;
    CHECK_X(scale(c, fromInteger(2), fromInteger(16383)), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(scale(c, kZero, kMinusInf), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
}

void testSingle() {
    Context c = ctx(kToNearest, kDouble); // the precision is ignored
    CHECK_X(singleMul(c, fromInteger(-6), fromInteger(7)), 0xc004, 0xa800000000000000ULL);
    CHECK_X(singleDiv(c, fromInteger(42), fromInteger(-7)), 0xc001, 0xc000000000000000ULL);
    CHECK_X(singleMul(c, ext(0x6000, kOne), ext(0x5ffe, kOne)), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(singleMul(c, ext(0x5000, kOne), ext(0x5000, kOne)), 0x6001, kOne); // far above single precision
    CHECK_X(singleMul(c, ext(0x7fff, kOnes), kInf), 0x7fff, kOnes);
    CHECK_X(singleDiv(c, kInf, ext(0xffff, kOnes)), 0xffff, kOnes);
    CHECK_EQ(c.exc, 0);
    CHECK_X(singleDiv(c, fromInteger(1), fromInteger(3)), 0x3ffd, 0xaaaaab0000000000ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(singleDiv(c, fromInteger(1), kZero), 0x7fff, 0);
    CHECK_EQ(c.exc, kDz);
    c.exc = 0;
    CHECK_X(singleMul(c, kInf, kZero), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);
    // The largest number has an extended precision mantissa (UM 4-15)
    c = ctx(kToZero);
    CHECK_X(singleMul(c, ext(0x7000, kOne), ext(0xf000, kOne)), 0xfffe, kOnes);
    CHECK_EQ(c.exc, kOvfl);
}

void testConditions() {
    Context c = ctx();
    CHECK_EQ(conditionCodes(fromInteger(7)), 0);
    CHECK_EQ(conditionCodes(ext(0x8000, 1)), kCcN);
    CHECK_EQ(conditionCodes(ext(0xc000, 0)), kCcN | kCcZ); // unnormalized zero
    CHECK_EQ(conditionCodes(kInf), kCcI);
    CHECK_EQ(conditionCodes(ext(0xffff, kOnes)), kCcN | kCcNan);
    CHECK_EQ(test(c, kMinusInf), kCcN | kCcI);
    CHECK_EQ(test(c, ext(0x0001, 1)), 0);
    CHECK_EQ(test(c, ext(0x7fff, kOnes)), kCcNan);
    CHECK_EQ(c.exc, 0);
    CHECK_EQ(test(c, ext(0x7fff, 1)), kCcNan);
    CHECK_EQ(c.exc, kSnan);

    // Bits 0-3 of the predicate stand for equal, greater, less and unordered: the condition is true if the bit of the
    // relation is set. Bit 4 selects BSUN.
    const Extended nan = ext(0x7fff, kOnes), minusNan = ext(0xffff, kOnes);
    const struct {
        Extended dst, src;
        int relation;
    } kPairs[] = {{kZero, kMinusZero, 1},          {kMinusInf, kMinusInf, 1},        {fromInteger(2), kMinusInf, 2},
                  {fromInteger(-2), kMinusInf, 2}, {fromInteger(-2), kInf, 4},
                  {fromInteger(2), fromInteger(3), 4}, {nan, kZero, 8}, {kZero, minusNan, 8}};
    for (const auto& p : kPairs) {
        const uint8_t codes = compare(c, p.dst, p.src);
        for (int predicate = 0; predicate < 32; predicate++) {
            c.exc = 0;
            CHECK_EQ(condition(c, predicate, codes), (predicate & p.relation) != 0);
            CHECK_EQ(c.exc, p.relation == 8 && predicate >= 16 ? kBsun : 0);
        }
    }
    // Codes that no operation gives, but a write to FPSR can: the equations of PRM Table 3-23 with NAN and Z
    for (int predicate = 0; predicate < 32; predicate++) {
        CHECK_EQ(condition(c, predicate, kCcNan | kCcZ), 0xbf2a >> (predicate & 15) & 1);
        CHECK_EQ(condition(c, predicate, kCcNan | kCcZ | kCcN), 0xbf2a >> (predicate & 15) & 1);
    }
}

void testConstants() {
    Context c = ctx();
    CHECK_X(romConstant(c, 0x0f), 0, 0);
    CHECK_X(romConstant(c, 0x32), 0x3fff, kOne);
    CHECK_X(romConstant(c, 0x33), 0x4002, 0xa000000000000000ULL);
    CHECK_X(romConstant(c, 0x36), 0x4019, 0xbebc200000000000ULL);
    CHECK_X(romConstant(c, 0x37), 0x4034, 0x8e1bc9bf04000000ULL);
    CHECK_EQ(c.exc, 0);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fdaa22168c235ULL);
    CHECK_EQ(c.exc, kInex2);
    CHECK_X(romConstant(c, 0x0b), 0x3ffd, 0x9a209a84fbcff798ULL); // log10(2): 0.56 more, but not in the ROM
    CHECK_X(romConstant(c, 0x0c), 0x4000, 0xadf85458a2bb4a9aULL); // e: 0.69 more
    CHECK_X(romConstant(c, 0x0d), 0x3fff, 0xb8aa3b295c17f0bcULL); // log2(e)
    CHECK_X(romConstant(c, 0x0e), 0x3ffd, 0xde5bd8a937287195ULL); // log10(e)
    CHECK_X(romConstant(c, 0x30), 0x3ffe, 0xb17217f7d1cf79acULL); // ln(2)
    CHECK_X(romConstant(c, 0x31), 0x4000, 0x935d8dddaaa8ac17ULL); // ln(10)
    c = ctx(kToZero, kSingle);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fda0000000000ULL);
    c = ctx(kToPlusInfinity, kDouble);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fdaa22168c800ULL);
}

// What a real MC68882 gave (#330) where the exact constant, rounded into the range of the precision, is something else
void testMeasuredConstants() {
    const struct {
        int offset;
        Precision precision;
        Rounding rounding;
        uint16_t signExp;
        uint64_t mant;
    } kMeasured[] = {
        {0x0b, kExtended, kToNearest, 0x3ffd, 0x9a209a84fbcff798ULL},
        {0x0c, kExtended, kToNearest, 0x4000, 0xadf85458a2bb4a9aULL},
        {0x0e, kExtended, kToNearest, 0x3ffd, 0xde5bd8a937287195ULL},
        {0x0e, kExtended, kToZero, 0x3ffd, 0xde5bd8a937287195ULL},
        {0x0e, kExtended, kToMinusInfinity, 0x3ffd, 0xde5bd8a937287195ULL},
        {0x0e, kExtended, kToPlusInfinity, 0x3ffd, 0xde5bd8a937287195ULL},
        {0x39, kSingle, kToNearest, 0x40d3, 0xc2781f0000000000ULL},
        {0x3a, kSingle, kToNearest, 0x41a8, 0x93ba480000000000ULL},
        {0x3b, kSingle, kToNearest, 0x4351, 0xaa7eec0000000000ULL},
        {0x3c, kSingle, kToNearest, 0x46a3, 0xe319a10000000000ULL},
        {0x3d, kSingle, kToNearest, 0x4d48, 0xc976760000000000ULL},
        {0x3e, kSingle, kToNearest, 0x5a92, 0x9e8b3b0000000000ULL},
        {0x3f, kSingle, kToNearest, 0x7525, 0xc460520000000000ULL},
        {0x39, kSingle, kToZero, 0x40d3, 0xc2781f0000000000ULL},
        {0x3a, kSingle, kToZero, 0x41a8, 0x93ba470000000000ULL},
        {0x3b, kSingle, kToZero, 0x4351, 0xaa7eeb0000000000ULL},
        {0x3c, kSingle, kToZero, 0x46a3, 0xe319a00000000000ULL},
        {0x3d, kSingle, kToZero, 0x4d48, 0xc976750000000000ULL},
        {0x3e, kSingle, kToZero, 0x5a92, 0x9e8b3b0000000000ULL},
        {0x3f, kSingle, kToZero, 0x7525, 0xc460520000000000ULL},
        {0x39, kSingle, kToMinusInfinity, 0x40d3, 0xc2781f0000000000ULL},
        {0x3a, kSingle, kToMinusInfinity, 0x41a8, 0x93ba470000000000ULL},
        {0x3b, kSingle, kToMinusInfinity, 0x4351, 0xaa7eeb0000000000ULL},
        {0x3c, kSingle, kToMinusInfinity, 0x46a3, 0xe319a00000000000ULL},
        {0x3d, kSingle, kToMinusInfinity, 0x4d48, 0xc976750000000000ULL},
        {0x3e, kSingle, kToMinusInfinity, 0x5a92, 0x9e8b3b0000000000ULL},
        {0x3f, kSingle, kToMinusInfinity, 0x7525, 0xc460520000000000ULL},
        {0x39, kSingle, kToPlusInfinity, 0x40d3, 0xc278200000000000ULL},
        {0x3a, kSingle, kToPlusInfinity, 0x41a8, 0x93ba480000000000ULL},
        {0x3b, kSingle, kToPlusInfinity, 0x4351, 0xaa7eec0000000000ULL},
        {0x3c, kSingle, kToPlusInfinity, 0x46a3, 0xe319a10000000000ULL},
        {0x3d, kSingle, kToPlusInfinity, 0x4d48, 0xc976760000000000ULL},
        {0x3e, kSingle, kToPlusInfinity, 0x5a92, 0x9e8b3c0000000000ULL},
        {0x3f, kSingle, kToPlusInfinity, 0x7525, 0xc460530000000000ULL},
        {0x3c, kDouble, kToNearest, 0x46a3, 0xe319a0aea60e9000ULL},
        {0x3d, kDouble, kToNearest, 0x4d48, 0xc976758681751000ULL},
        {0x3e, kDouble, kToNearest, 0x5a92, 0x9e8b3b5dc53d6000ULL},
        {0x3f, kDouble, kToNearest, 0x7525, 0xc46052028a209800ULL},
        {0x3c, kDouble, kToZero, 0x46a3, 0xe319a0aea60e9000ULL},
        {0x3d, kDouble, kToZero, 0x4d48, 0xc976758681750800ULL},
        {0x3e, kDouble, kToZero, 0x5a92, 0x9e8b3b5dc53d5800ULL},
        {0x3f, kDouble, kToZero, 0x7525, 0xc46052028a209000ULL},
        {0x3c, kDouble, kToMinusInfinity, 0x46a3, 0xe319a0aea60e9000ULL},
        {0x3d, kDouble, kToMinusInfinity, 0x4d48, 0xc976758681750800ULL},
        {0x3e, kDouble, kToMinusInfinity, 0x5a92, 0x9e8b3b5dc53d5800ULL},
        {0x3f, kDouble, kToMinusInfinity, 0x7525, 0xc46052028a209000ULL},
        {0x3c, kDouble, kToPlusInfinity, 0x46a3, 0xe319a0aea60e9800ULL},
        {0x3d, kDouble, kToPlusInfinity, 0x4d48, 0xc976758681751000ULL},
        {0x3e, kDouble, kToPlusInfinity, 0x5a92, 0x9e8b3b5dc53d6000ULL},
        {0x3f, kDouble, kToPlusInfinity, 0x7525, 0xc46052028a209800ULL},
    };
    for (const auto& t : kMeasured) {
        Context c = ctx(t.rounding, t.precision);
        CHECK_X(romConstant(c, t.offset), t.signExp, t.mant);
        CHECK_EQ(c.exc, t.offset == 0x0e ? 0 : kInex2);
    }
    Context c = ctx(kToNearest, kSingle); // 10^16: exact in extended precision, not in single
    CHECK_X(romConstant(c, 0x37), 0x4034, 0x8e1bca0000000000ULL);
    CHECK_EQ(c.exc, kInex2);
}

// Three long words of packed decimal
struct Packed {
    uint32_t w[3];
};

Packed toPacked(Context& c, Extended x, int k) {
    Packed p;
    m68k::fpu::toPacked(c, x, k, p.w);
    return p;
}

Extended fromPacked(Context& c, uint32_t w0, uint32_t w1 = 0, uint32_t w2 = 0) {
    const uint32_t w[3] = {w0, w1, w2};
    return m68k::fpu::fromPacked(c, w);
}

#define CHECK_P(p, w0, w1, w2)      \
    do {                            \
        const Packed p_ = (p);      \
        CHECK_EQ(p_.w[0], w0);      \
        CHECK_EQ(p_.w[1], w1);      \
        CHECK_EQ(p_.w[2], w2);      \
    } while (0)

void testPacked() {
    Context c = ctx();
    CHECK_X(fromPacked(c, 0x00000001), 0x3fff, kOne);
    CHECK_X(fromPacked(c, 0x80000000), 0x8000, 0);
    CHECK_X(fromPacked(c, 0xc0010005), 0xbffe, kOne);                                  // -5E-1
    CHECK_X(fromPacked(c, 0x00160001, 0x23456789, 0x01234567), 0x4034, 0xaf715175ad2e1c00ULL); // 12345678901234567
    CHECK_X(fromPacked(c, 0x00270001), 0x4058, 0xcecb8f27f4200f3aULL);                 // 10^27, the last exact one
    CHECK_X(fromPacked(c, 0x00430000, 0, 1), 0x4058, 0xcecb8f27f4200f3aULL);           // the same
    CHECK_X(fromPacked(c, 0xffff0000), 0xffff, 0);
    CHECK_X(fromPacked(c, 0x7fff0000, 0x00000000, 0x00000001), 0x7fff, 1); // still signaling
    CHECK_EQ(c.exc, 0);
    // INEX1, and extended precision whatever the selected precision is
    c = ctx(kToNearest, kSingle);
    CHECK_X(fromPacked(c, 0x40010001), 0x3ffb, 0xcccccccccccccccdULL);
    CHECK_EQ(c.exc, kInex1);
    c = ctx(kToZero);
    CHECK_X(fromPacked(c, 0xc0010001), 0xbffb, 0xccccccccccccccccULL);
    CHECK_EQ(c.exc, kInex1);
    c = ctx(kToMinusInfinity);
    CHECK_X(fromPacked(c, 0xc0010001), 0xbffb, 0xcccccccccccccccdULL);
    // The largest and the smallest number
    c = ctx();
    CHECK_X(fromPacked(c, 0x09990009, 0x99999999, 0x99999999), 0x4cf8, 0xf38db1f9dd3dab56ULL);
    CHECK_X(fromPacked(c, 0x49990000, 0x00000000, 0x00000001), 0x32d3, 0x977ae278d0b9c1fbULL);

    // The table of k-factors (UM 4-67, PRM 5-79)
    const Extended x = fromPacked(c, 0x00040001, 0x23456787, 0x65000000);
    static const struct {
        int k;
        uint32_t w0, w1, w2;
    } kTable[] = {{-5, 0x00040001, 0x23456787, 0x70000000}, {-3, 0x00040001, 0x23456790, 0},
                  {-1, 0x00040001, 0x23457000, 0},          {0, 0x00040001, 0x23460000, 0},
                  {1, 0x00040001, 0, 0},                    {3, 0x00040001, 0x23000000, 0},
                  {5, 0x00040001, 0x23460000, 0}};
    for (const auto& t : kTable) {
        c = ctx();
        CHECK_P(toPacked(c, x, t.k), t.w0, t.w1, t.w2);
        CHECK_EQ(c.exc, kInex2);
    }
    c = ctx();
    CHECK_P(toPacked(c, fromInteger(-100), 17), 0x80020001, 0, 0);
    CHECK_P(toPacked(c, ext(0x3ffa, kOne), 17), 0x40020003, 0x12500000, 0); // 1/32
    CHECK_P(toPacked(c, ext(0x4058, 0xcecb8f27f4200f3aULL), 1), 0x00270001, 0, 0);
    CHECK_P(toPacked(c, kMinusZero, 1), 0x80000000, 0, 0);
    CHECK_P(toPacked(c, ext(0xffff, kOnes), 1), 0xffff0000, 0xffffffff, 0xffffffff);
    CHECK_EQ(c.exc, 0);
    CHECK_P(toPacked(c, ext(0x7fff, 1), 1), 0x7fff0000, 0x40000000, 1);
    CHECK_EQ(c.exc, kSnan);
    // k > 17
    c = ctx();
    CHECK_P(toPacked(c, fromInteger(7), 18), 0x00000007, 0, 0);
    CHECK_EQ(c.exc, kOperr);
    // Ties, and a carry into a new digit
    c = ctx();
    CHECK_P(toPacked(c, fromInteger(25), 1), 0x00010002, 0, 0);
    CHECK_P(toPacked(c, fromInteger(35), 1), 0x00010004, 0, 0);
    CHECK_P(toPacked(c, fromInteger(9999), 3), 0x00040001, 0, 0);
    CHECK_P(toPacked(c, ext(0x3ffe, 0xffffffffffffffffULL), 17), 0x00000001, 0, 0);
    c = ctx(kToMinusInfinity);
    CHECK_P(toPacked(c, fromInteger(-21), 1), 0x80010003, 0, 0);
    CHECK_P(toPacked(c, fromInteger(29), 1), 0x00010002, 0, 0);
    // Exponents of four digits: the fourth one is in bits 15-12. 9.9999E999 becomes one by rounding
    c = ctx();
    const Extended e999 = fromPacked(c, 0x09990009, 0x99990000);
    c.exc = 0;
    CHECK_P(toPacked(c, e999, 5), 0x09990009, 0x99990000, 0);
    CHECK_EQ(c.exc, kInex2);
    CHECK_P(toPacked(c, e999, 4), 0x00001001, 0, 0);
    CHECK_EQ(c.exc, kOperr | kInex2);
    c = ctx();
    CHECK_P(toPacked(c, ext(0x7ffe, kOnes), 17), 0x09324001, 0x18973149, 0x53572318);
    CHECK_P(toPacked(c, ext(0, 1), 17), 0x49514001, 0x82259976, 0x59412373);
    CHECK_EQ(c.exc, kOperr | kInex2);
}

// Numbers whose decimal or binary digits after the last one are almost 000..., 999... or 5000..., printed by
// fpu_decimal_proof.py. low: rounded down; up: whether to nearest rounds up
void testPackedHard() {
    static const struct {
        uint16_t signExp;
        uint64_t mant;
        int digits, exponent; // exponent of the first digit
        uint64_t low;
        int up;
    } kToDecimal[] = {
        // Next to an integer
        {0x336d, 0xeb6e26bd07c289bdULL, 8, -969, 35491658ULL, 1}, // 2^-84
        {0x336e, 0xeb6e26bd07c289bdULL, 8, -969, 70983317ULL, 1}, // 2^-83
        {0x1449, 0xbffe6e523806e8b3ULL, 11, -3369, 44712187218ULL, 1}, // 2^-83
        {0x336f, 0xeb6e26bd07c289bdULL, 9, -968, 141966635ULL, 1}, // 2^-82
        {0x336c, 0xeb6e26bd07c289bdULL, 9, -969, 177458294ULL, 1}, // 2^-82
        {0x144a, 0xbffe6e523806e8b3ULL, 11, -3369, 89424374437ULL, 1}, // 2^-82
        // Next to a tie
        {0x336c, 0xeb6e26bd07c289bdULL, 8, -969, 17745829ULL, 0}, // 2^-85
        {0x1448, 0xbffe6e523806e8b3ULL, 11, -3369, 22356093609ULL, 0}, // 2^-84
        {0x1445, 0x99985841c66bed5cULL, 11, -3370, 22356093609ULL, 0}, // 2^-84
        {0x336b, 0xeb6e26bd07c289bdULL, 8, -970, 88729147ULL, 0}, // 2^-83
        {0x1446, 0xe6648462a9a1e40aULL, 11, -3370, 67068280828ULL, 0}, // 2^-82
        {0x1444, 0x99985841c66bed5cULL, 12, -3370, 111780468047ULL, 0}, // 2^-81
    };
    static const struct {
        uint64_t digits;
        int exponent;
        uint16_t signExp;
        uint64_t low;
        int up;
    } kToBinary[] = {
        // Next to an integer
        {99528233991125202ULL, 915, 0x4be1, 0xeb74b19e4fefd2a5ULL, 0}, // 2^-66
        {49764116995562601ULL, 915, 0x4be0, 0xeb74b19e4fefd2a5ULL, 0}, // 2^-66
        {77504065147723177ULL, 103, 0x4158, 0x8a6a77bad876d9b3ULL, 1}, // 2^-65
        {77504065147723177ULL, 104, 0x415b, 0xad0515a98e949020ULL, 1}, // 2^-64
        {30591400640209309ULL, -465, 0x39f7, 0xf19d42d76109b84aULL, 1}, // 2^-64
        {61182801280418618ULL, -465, 0x39f8, 0xf19d42d76109b84aULL, 1}, // 2^-64
        // Next to a tie
        {85472084994772971ULL, -925, 0x3401, 0x9ee61fe1b2f122d8ULL, 0}, // 2^-67
        {34742740578729299ULL, 183, 0x4260, 0xd1516bd67061a9d1ULL, 1}, // 2^-65
        {69485481157458598ULL, 183, 0x4261, 0xd1516bd67061a9d1ULL, 1}, // 2^-65
        {36007966905721901ULL, -829, 0x353e, 0xfab7f92b9c0c11c6ULL, 0}, // 2^-64
        {72015933811443802ULL, -829, 0x353f, 0xfab7f92b9c0c11c6ULL, 0}, // 2^-64
        {98135354497630679ULL, 436, 0x45aa, 0xc99c1f71aade9292ULL, 0}, // 2^-64
    };
    for (int mode = 0; mode < 4; mode++) {
        for (const auto& t : kToDecimal) {
            Context c = ctx((Rounding)mode);
            uint64_t v = t.low + (mode == kToPlusInfinity || (mode == kToNearest && t.up) ? 1 : 0);
            const Packed p = toPacked(c, ext(t.signExp, t.mant), t.digits);
            uint64_t got = p.w[0] & 15;
            const uint64_t fraction = (uint64_t)p.w[1] << 32 | p.w[2];
            for (int i = 1; i < t.digits; i++) got = got * 10 + (fraction >> (64 - 4 * i) & 15);
            CHECK_EQ(got, v);
            CHECK_EQ(fraction << (4 * (t.digits - 1)), 0);
            const int e = -t.exponent;
            CHECK_EQ(p.w[0] >> 4, (uint32_t)(0x4000000 | e / 100 % 10 << 20 | e / 10 % 10 << 16 | e % 10 << 12 |
                                             e / 1000 << 8));
            CHECK_EQ(c.exc, kInex2 | (e > 999 ? kOperr : 0));
        }
        for (const auto& t : kToBinary) {
            Context c = ctx((Rounding)mode);
            const int e = t.exponent < 0 ? -t.exponent : t.exponent;
            uint32_t w[3] = {(t.exponent < 0 ? 0x40000000u : 0) |
                                 (uint32_t)(e / 100 << 24 | e / 10 % 10 << 20 | e % 10 << 16), 0, 0};
            uint64_t v = t.digits;
            for (int i = 0; i < 17; i++, v /= 10) w[2 - i / 8] |= (uint32_t)(v % 10) << i % 8 * 4;
            CHECK_X(m68k::fpu::fromPacked(c, w), t.signExp,
                    t.low + (mode == kToPlusInfinity || (mode == kToNearest && t.up) ? 1 : 0));
            CHECK_EQ(c.exc, kInex1);
        }
    }
}

typedef Extended (*Function)(Context& c, Extended src);

void testExponential() {
    // The operation tables of the PRM: 0, -0, infinity, -infinity
    const Extended one = ext(0x3fff, kOne), minusOne = ext(0xbfff, kOne);
    const struct {
        Function f;
        Extended atZero, atMinusZero, atInfinity, atMinusInfinity;
    } kTable[] = {{etox, one, one, kInf, kZero},           {twotox, one, one, kInf, kZero},
                  {tentox, one, one, kInf, kZero},         {etoxm1, kZero, kMinusZero, kInf, minusOne},
                  {m68k::fpu::sinh, kZero, kMinusZero, kInf, kMinusInf}, {m68k::fpu::cosh, one, one, kInf, kInf},
                  {m68k::fpu::tanh, kZero, kMinusZero, one, minusOne}};
    for (const auto& t : kTable) {
        Context c = ctx();
        CHECK_X(t.f(c, kZero), t.atZero.signExp, t.atZero.mant);
        CHECK_X(t.f(c, kMinusZero), t.atMinusZero.signExp, t.atMinusZero.mant);
        CHECK_X(t.f(c, kInf), t.atInfinity.signExp, t.atInfinity.mant);
        CHECK_X(t.f(c, kMinusInf), t.atMinusInfinity.signExp, t.atMinusInfinity.mant);
        CHECK_X(t.f(c, ext(0xffff, kOnes)), 0xffff, kOnes);
        CHECK_EQ(c.exc, 0);
        CHECK_X(t.f(c, ext(0x7fff, 1)), 0x7fff, 0x4000000000000001ULL);
        CHECK_EQ(c.exc, kSnan);
    }

    // e, sqrt(10) and sqrt(2)
    Context c = ctx();
    CHECK_X(etox(c, one), 0x4000, 0xadf85458a2bb4a9bULL);
    CHECK_EQ(c.exc, kInex2);
    CHECK_X(tentox(c, ext(0x3ffe, kOne)), 0x4000, 0xca62c1d6d2da9490ULL);
    CHECK_X(twotox(c, ext(0x3ffe, kOne)), 0x3fff, 0xb504f333f9de6484ULL);
    c = ctx(kToNearest, kSingle);
    CHECK_X(etox(c, one), 0x4000, 0xadf8540000000000ULL);
    c = ctx(kToMinusInfinity);
    CHECK_X(etox(c, one), 0x4000, 0xadf85458a2bb4a9aULL);

    // Next to the operand or to 1: which side is known however small the operand is
    const Extended small = ext(0x1000, kOne), minusSmall = ext(0x9000, kOne);
    const struct {
        Function f;
        Extended x, down, up;
    } kSides[] = {{etox, small, one, ext(0x3fff, kOne + 1)},
                  {etox, minusSmall, ext(0x3ffe, kOnes), one},
                  {tentox, minusSmall, ext(0x3ffe, kOnes), one},
                  {m68k::fpu::cosh, minusSmall, one, ext(0x3fff, kOne + 1)},
                  {etoxm1, small, small, ext(0x1000, kOne + 1)},
                  {etoxm1, minusSmall, minusSmall, ext(0x8fff, kOnes)},
                  {m68k::fpu::sinh, small, small, ext(0x1000, kOne + 1)},
                  {m68k::fpu::sinh, minusSmall, ext(0x9000, kOne + 1), minusSmall},
                  {m68k::fpu::tanh, small, ext(0x0fff, kOnes), small},
                  {m68k::fpu::tanh, ext(0x4005, kOne), ext(0x3ffe, kOnes), one}, // tanh(64)
                  {etoxm1, ext(0xc010, kOne), minusOne, ext(0xbffe, kOnes)}};    // e^-131072 - 1
    for (const auto& t : kSides) {
        c = ctx(kToMinusInfinity);
        CHECK_X(t.f(c, t.x), t.down.signExp, t.down.mant);
        CHECK_EQ(c.exc, kInex2);
        c = ctx(kToPlusInfinity);
        CHECK_X(t.f(c, t.x), t.up.signExp, t.up.mant);
        CHECK_EQ(c.exc, kInex2);
    }

    // The ends of the range
    c = ctx();
    CHECK_X(etox(c, ext(0x400c, kOnes)), 0x7fff, 0); // e^16384
    CHECK_EQ(c.exc, kOvfl | kInex2);
    c = ctx();
    CHECK_X(etox(c, ext(0xc00c, kOnes)), 0, 0);
    CHECK_EQ(c.exc, kUnfl | kInex2);
    c = ctx();
    CHECK_X(twotox(c, fromInteger(-16446)), 0, 1);
    CHECK_EQ(c.exc, kUnfl);
    c = ctx();
    CHECK_X(m68k::fpu::sinh(c, ext(0xc010, kOne)), 0xffff, 0);
    CHECK_X(m68k::fpu::cosh(c, ext(0xc010, kOne)), 0x7fff, 0);
    CHECK_X(etoxm1(c, ext(0x4010, kOne)), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl | kInex2);
}

void testLogarithms() {
    const Extended one = ext(0x3fff, kOne), minusOne = ext(0xbfff, kOne), two = fromInteger(2);
    const Extended halfPi = ext(0x3fff, 0xc90fdaa22168c235ULL), minusHalfPi = ext(0xbfff, 0xc90fdaa22168c235ULL);
    const Extended nan = ext(0x7fff, kOnes);
    // The operation tables of the PRM, and the ends of the range (UM 6-7 and 6-13). exc: apart from INEX2
    const struct {
        Function f;
        Extended x, result;
        uint8_t exc;
    } kTable[] = {
        {logn, kZero, kMinusInf, kDz},    {logn, kMinusZero, kMinusInf, kDz},
        {logn, minusOne, nan, kOperr},    {logn, kInf, kInf, 0},
        {logn, kMinusInf, nan, kOperr},   {logn, one, kZero, 0},
        {m68k::fpu::log2, kMinusZero, kMinusInf, kDz}, {m68k::fpu::log2, minusOne, nan, kOperr},
        {m68k::fpu::log2, kInf, kInf, 0}, {m68k::fpu::log2, one, kZero, 0},
        {m68k::fpu::log10, kZero, kMinusInf, kDz}, {m68k::fpu::log10, kMinusInf, nan, kOperr},
        {m68k::fpu::log10, kInf, kInf, 0}, {m68k::fpu::log10, one, kZero, 0},
        {lognp1, kZero, kZero, 0},        {lognp1, kMinusZero, kMinusZero, 0},
        {lognp1, ext(0xbfff, kOne + 1), nan, kOperr}, {lognp1, kInf, kInf, 0}, {lognp1, kMinusInf, nan, kOperr},
        {m68k::fpu::atanh, kZero, kZero, 0}, {m68k::fpu::atanh, kMinusZero, kMinusZero, 0},
        {m68k::fpu::atanh, two, nan, kOperr}, {m68k::fpu::atanh, kMinusInf, nan, kOperr},
        {m68k::fpu::atan, kZero, kZero, 0}, {m68k::fpu::atan, kMinusZero, kMinusZero, 0},
        {m68k::fpu::atan, kInf, halfPi, 0}, {m68k::fpu::atan, kMinusInf, minusHalfPi, 0},
        {m68k::fpu::asin, kZero, kZero, 0}, {m68k::fpu::asin, kMinusZero, kMinusZero, 0},
        {m68k::fpu::asin, one, halfPi, 0}, {m68k::fpu::asin, minusOne, minusHalfPi, 0},
        {m68k::fpu::asin, two, nan, kOperr}, {m68k::fpu::asin, kInf, nan, kOperr},
        {m68k::fpu::acos, kMinusZero, halfPi, 0}, {m68k::fpu::acos, one, kZero, 0},
        {m68k::fpu::acos, minusOne, ext(0x4000, 0xc90fdaa22168c235ULL), 0},
        {m68k::fpu::acos, ext(0xbfff, kOne + 1), nan, kOperr}, {m68k::fpu::acos, kInf, nan, kOperr}};
    for (const auto& t : kTable) {
        Context c = ctx();
        CHECK_X(t.f(c, t.x), t.result.signExp, t.result.mant);
        const bool pi = (t.result.mant | 1) == 0xc90fdaa22168c235ULL;
        CHECK_EQ(c.exc, t.exc | (pi ? kInex2 : 0));
        c.exc = 0;
        CHECK_X(t.f(c, ext(0xffff, 5)), 0xffff, 0x4000000000000005ULL);
        CHECK_EQ(c.exc, kSnan);
    }

    // ln(2), ln(10), log10(2), log2(10) and pi / 4 have the digits of the FMOVECR constants
    Context c = ctx(), d = ctx();
    const struct {
        Extended result, expected;
    } kConstants[] = {{logn(c, two), romConstant(d, 0x30)},
                      {lognp1(c, one), romConstant(d, 0x30)},
                      {logn(c, fromInteger(10)), romConstant(d, 0x31)},
                      {m68k::fpu::log10(c, two), ext(0x3ffd, 0x9a209a84fbcff799ULL)}, // (the ROM has less)
                      {m68k::fpu::log2(c, fromInteger(10)), ext(0x4000, 0xd49a784bcd1b8afeULL)},
                      {m68k::fpu::atan(c, one), ext(0x3ffe, 0xc90fdaa22168c235ULL)}};
    for (const auto& t : kConstants) CHECK_X(t.result, t.expected.signExp, t.expected.mant);
    CHECK_EQ(c.exc, kInex2);

    // Next to the operand or to pi / 2
    const Extended small = ext(0x1000, kOne), minusSmall = ext(0x9000, kOne);
    const Extended above = ext(0x1000, kOne + 1), below = ext(0x0fff, kOnes);
    const struct {
        Function f;
        Extended x, down, up;
    } kSides[] = {{lognp1, small, below, small},
                  {lognp1, minusSmall, ext(0x9000, kOne + 1), minusSmall},
                  {m68k::fpu::atanh, small, small, above},
                  {m68k::fpu::atan, small, below, small},
                  {m68k::fpu::asin, minusSmall, ext(0x9000, kOne + 1), minusSmall},
                  {m68k::fpu::acos, small, ext(0x3fff, 0xc90fdaa22168c234ULL), halfPi},
                  {m68k::fpu::atan, ext(0x7000, kOne), ext(0x3fff, 0xc90fdaa22168c234ULL), halfPi}};
    for (const auto& t : kSides) {
        c = ctx(kToMinusInfinity);
        CHECK_X(t.f(c, t.x), t.down.signExp, t.down.mant);
        CHECK_EQ(c.exc, kInex2);
        c = ctx(kToPlusInfinity);
        CHECK_X(t.f(c, t.x), t.up.signExp, t.up.mant);
        CHECK_EQ(c.exc, kInex2);
    }
}

void testTrigonometric() {
    using m68k::fpu::sin;
    using m68k::fpu::cos;
    using m68k::fpu::tan;
    const Extended one = ext(0x3fff, kOne), nan = ext(0x7fff, kOnes);
    // The operation tables of the PRM, and the largest number. The values were computed with MPFR.
    const struct {
        Extended x, sine, cosine, tangent;
        uint8_t exc;
    } kTable[] = {
        {kZero, kZero, one, kZero, 0},
        {kMinusZero, kMinusZero, one, kMinusZero, 0},
        {kInf, nan, nan, nan, kOperr},
        {kMinusInf, nan, nan, nan, kOperr},
        {ext(0xffff, 5), ext(0xffff, 0x4000000000000005ULL), ext(0xffff, 0x4000000000000005ULL),
         ext(0xffff, 0x4000000000000005ULL), kSnan},
        {one, ext(0x3ffe, 0xd76aa47848677021ULL), ext(0x3ffe, 0x8a51407da8345c92ULL),
         ext(0x3fff, 0xc75922e5f71d2dc5ULL), kInex2},
        {ext(0x7ffe, kOnes), ext(0x3ffe, 0xfdfd9d4b6d0e5f7cULL), ext(0xbffc, 0x800bbd0061d4f543ULL),
         ext(0xc001, 0xfde654994ce86fdbULL), kInex2},
        // The number next to a multiple of pi / 2, printed by fpu_reduction_proof.py
        {ext(0x6961, 0xf28ab66522546ee1ULL), ext(0xbfff, kOne), ext(0xbfb3, 0xb05944258a463fafULL),
         ext(0x404a, 0xb9d04d43b965fb2cULL), kInex2}};
    for (const auto& t : kTable) {
        Context c = ctx();
        CHECK_X(sin(c, t.x), t.sine.signExp, t.sine.mant);
        CHECK_EQ(c.exc, t.exc);
        c.exc = 0;
        CHECK_X(cos(c, t.x), t.cosine.signExp, t.cosine.mant);
        CHECK_EQ(c.exc, t.exc);
        c.exc = 0;
        CHECK_X(tan(c, t.x), t.tangent.signExp, t.tangent.mant);
        CHECK_EQ(c.exc, t.exc);
    }

    // Next to the operand and to 1
    const Extended small = ext(0x1000, kOne), below = ext(0x0fff, kOnes);
    Context c = ctx(kToZero);
    CHECK_X(sin(c, small), below.signExp, below.mant);
    CHECK_X(cos(c, small), 0x3ffe, kOnes);
    CHECK_X(tan(c, small), small.signExp, small.mant);
    CHECK_EQ(c.exc, kInex2);
    c = ctx(kToMinusInfinity);
    CHECK_X(tan(c, ext(0x9000, kOne)), 0x9000, kOne + 1);
    c = ctx(kToNearest, kSingle);
    CHECK_X(sin(c, small), 0, 0);
    CHECK_EQ(c.exc, kUnfl | kInex2);

    // FSINCOS gives the results and the exceptions of both
    fpu_cases::Generator g(1);
    for (int i = 0; i < 100000; i++) {
        const fpu_cases::Case t = g.next();
        if (t.op != fpu_cases::kSin) continue;
        Context a = ctx(t.rounding, t.precision), b = a;
        const Extended sine = sin(a, t.src), cosine = cos(a, t.src);
        Extended s, co;
        sincos(b, t.src, s, co);
        CHECK_X(s, sine.signExp, sine.mant);
        CHECK_X(co, cosine.signExp, cosine.mant);
        CHECK_EQ(b.exc, a.exc);
    }
}

// One test for each row of the table in docs/fpu.md, in the same order; rows without one are tested in fpu_test.cpp
void testChoices() {
    // Smallest extended precision numbers: exponents 0 and 1 have the same bias
    Context c = ctx();
    CHECK_X(move(c, ext(1, 0x4000000000000000ULL)), 0, kOne); // 1/2 * 2^(1 - 16383) = 2^-16383
    CHECK_X(move(c, ext(63, 1)), 0, kOne);                    // 2^-63 * 2^(63 - 16383)
    CHECK_EQ(c.exc, 0);
    CHECK_X(move(c, ext(0, 1)), 0, 1);                        // 2^-16446
    CHECK_EQ(c.exc, kUnfl);
    CHECK_X(mul(c, ext(0, kOne), ext(0x7ffe, kOne)), 0x3fff, kOne);   // 2^-16383 * 2^16383 = 1
    CHECK_X(mul(c, ext(0, 1), ext(0x7ffe, kOne)), 0x3fff - 63, kOne); // 2^-16446 * 2^16383 = 2^-63

    // Rounding precision 11
    c = ctx(kToNearest, (Precision)3);
    CHECK_X(move(c, ext(0x7ffe, kOnes)), 0x7ffe, kOnes);
    CHECK_EQ(c.exc, 0);

    // Integer bit of a NAN loaded from single or double precision
    CHECK_X(fromSingle(0x7fc00000), 0x7fff, 0xc000000000000000ULL);
    CHECK_X(fromDouble(0x7ff8000000000000ULL), 0x7fff, 0xc000000000000000ULL);

    // Sign of the NAN that an operand error creates
    c = ctx();
    CHECK_X(mul(c, kMinusInf, kZero), 0x7fff, kOnes);
    CHECK_EQ(c.exc, kOperr);

    // INEX2 when an integer is too large for the destination
    c = ctx();
    CHECK_EQ(toInteger(c, ext(0x4007, 0x8000000000000000ULL), 8), 0x7f); // 256
    CHECK_EQ(c.exc, kOperr);
    c = ctx();
    CHECK_EQ(toInteger(c, ext(0x4007, 0x8040000000000000ULL), 8), 0x7f); // 256.5
    CHECK_EQ(c.exc, kOperr | kInex2);

    // N after FCMP of two equal negative numbers
    c = ctx();
    CHECK_EQ(compare(c, fromInteger(-5), fromInteger(-5)), kCcN | kCcZ);

    // N after FCMP with a NAN: the destination if both are NANs
    CHECK_EQ(compare(c, ext(0xffff, kOnes), ext(0x7fff, kOnes)), kCcN | kCcNan);
    CHECK_EQ(compare(c, fromInteger(-1), ext(0x7fff, kOnes)), kCcNan);
    CHECK_EQ(compare(c, fromInteger(1), ext(0xffff, kOnes)), kCcN | kCcNan);

    // INEX2 after FREM
    uint8_t q = 0;
    c = ctx(kToNearest, kSingle);
    CHECK_X(remainder(c, ext(0x3fff, kOne + 1), fromInteger(4), true, q), 0x3fff, kOne);
    CHECK_EQ(c.exc, kInex2);

    // OVFL after FREM and FMOD
    for (int nearest = 0; nearest < 2; nearest++) {
        c = ctx(kToNearest, kSingle);
        CHECK_X(remainder(c, ext(0x5000, kOne), ext(0x5001, kOne), nearest != 0, q), 0x7fff, 0);
        CHECK_EQ(c.exc, kOvfl);
    }

    // Quotient byte when FREM or FMOD has an operand error or a NAN
    q = 0x5a;
    c = ctx();
    remainder(c, kInf, fromInteger(3), true, q);
    CHECK_EQ(c.exc, kOperr);
    c.exc = 0;
    remainder(c, fromInteger(3), ext(0x7fff, kOnes), false, q);
    CHECK_EQ(c.exc, 0);
    CHECK_EQ(q, 0x5a);

    // INEX2 after FABS, FNEG, FGETMAN and FSCALE
    const Extended longNumber = ext(0x3fff, kOne + 1);
    c = ctx(kToNearest, kSingle);
    CHECK_X(absolute(c, longNumber), 0x3fff, kOne);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(negate(c, longNumber), 0xbfff, kOne);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(getMantissa(c, ext(0x5000, kOnes)), 0x4000, kOne); // even 2
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(scale(c, longNumber, fromInteger(1)), 0x4000, kOne);
    CHECK_EQ(c.exc, kInex2);

    // Large integers after FINT and FINTRZ: 2^24 + 1 and 2^24 + 3 in single precision
    c = ctx(kToNearest, kSingle);
    CHECK_X(integerPart(c, fromInteger(0x1000001)), 0x4017, kOne);
    CHECK_EQ(c.exc, kInex2);
    c = ctx(kToPlusInfinity, kSingle);
    CHECK_X(truncate(c, fromInteger(0x1000001)), 0x4017, 0x8000010000000000ULL); // the mode of FPCR
    CHECK_EQ(c.exc, kInex2);
    c = ctx(kToNearest, kSingle);

    // OVFL after FABS, FNEG, FINT and FINTRZ
    const Extended large = ext(0x5000, kOne);
    c.exc = 0;
    CHECK_X(absolute(c, large), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(negate(c, large), 0xffff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(integerPart(c, large), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(truncate(c, large), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);

    // FGETEXP and FGETMAN of a denormalized number
    c = ctx();
    CHECK_X(getExponent(c, ext(0, 1)), 0xc00d, 0x807c000000000000ULL); // -16446
    CHECK_X(getMantissa(c, ext(0, 3)), 0x3fff, 0xc000000000000000ULL);
    CHECK_EQ(c.exc, 0);

    // INEX2 when FSCALE drops the fraction of the source
    CHECK_X(scale(c, fromInteger(1), ext(0x3fff, 0xc000000000000000ULL)), 0x4000, kOne); // 2^1.5
    CHECK_EQ(c.exc, 0);

    // FSCALE by 2^14 or more
    CHECK_X(scale(c, ext(0, kOne), fromInteger(16383)), 0x3fff, kOne);
    CHECK_EQ(c.exc, 0);
    CHECK_X(scale(c, ext(0, kOne), fromInteger(16384)), 0x7fff, 0);
    CHECK_EQ(c.exc, kOvfl);
    c.exc = 0;
    CHECK_X(scale(c, ext(0x7ffe, kOne), fromInteger(-16384)), 0, 0);
    CHECK_EQ(c.exc, kUnfl | kInex2);
    c = ctx(kToPlusInfinity);
    CHECK_X(scale(c, ext(0x7ffe, kOne), fromInteger(-16384)), 0, 1);
    CHECK_EQ(c.exc, kUnfl | kInex2);

    // Operands of FSGLMUL and FSGLDIV: only 24 bits count
    const Extended cut = ext(0x3fff, 0x800000ffffffffffULL);
    c = ctx();
    CHECK_X(singleMul(c, cut, cut), 0x3fff, kOne);
    CHECK_X(singleDiv(c, cut, fromInteger(1)), 0x3fff, kOne);
    CHECK_X(singleDiv(c, fromInteger(1), cut), 0x3fff, kOne);
    CHECK_EQ(c.exc, 0);

    // Results of FSGLMUL and FSGLDIV below the normalized numbers: (1 + 2^-23)^2 * 2^-16384
    const Extended odd = ext(0x3fff, 0x8000010000000000ULL);
    CHECK_X(singleMul(c, ext(0, 0x8000010000000000ULL), ext(0x3ffe, 0x8000010000000000ULL)), 0, 0x4000010000010000ULL);
    CHECK_EQ(c.exc, kUnfl);
    c.exc = 0;
    CHECK_X(singleDiv(c, ext(0, kOne), fromInteger(3)), 0, 0x2aaaaaaaaaaaaaabULL);
    CHECK_EQ(c.exc, kUnfl | kInex2);
    c.exc = 0;
    CHECK_X(singleMul(c, odd, odd), 0x3fff, 0x8000020000000000ULL); // the same mantissa, normalized
    CHECK_EQ(c.exc, kInex2);

    // The equation of UGE: false for a negative number only
    CHECK_EQ(condition(c, 11, kCcN), 0);
    CHECK_EQ(condition(c, 11, 0), 1);

    // FMOVECR: rounded from the exact constant
    c = ctx(kToMinusInfinity);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fdaa22168c234ULL);
    CHECK_EQ(c.exc, kInex2);

    // The last power in the range of single and double precision, and the first one outside
    c = ctx(kToZero, kSingle);
    CHECK_X(romConstant(c, 0x38), 0x4069, 0x9dc5ad0000000000ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(romConstant(c, 0x39), 0x40d3, 0xc2781f0000000000ULL);
    CHECK_EQ(c.exc, kInex2);
    c = ctx(kToZero, kDouble);
    CHECK_X(romConstant(c, 0x3b), 0x4351, 0xaa7eebfb9df9d800ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(romConstant(c, 0x3c), 0x46a3, 0xe319a0aea60e9000ULL);
    CHECK_EQ(c.exc, kInex2);

    // Undefined offsets
    c = ctx();
    CHECK_X(romConstant(c, 0x01), 0, 0);
    CHECK_X(romConstant(c, 0x7f), 0, 0);
    CHECK_EQ(c.exc, 0);

    // Packed decimal: k-factors up to 0 that ask for more than 17 digits
    c = ctx();
    CHECK_P(toPacked(c, fromInteger(1), -64), 0x00000001, 0, 0);
    CHECK_EQ(c.exc, 0);
    CHECK_P(toPacked(c, fromPacked(c, 0x40010001), -17), 0x40010001, 0, 0);

    // Numbers below the last digit that such a k-factor asks for: like every other digit, 0 or 1
    c = ctx();
    CHECK_P(toPacked(c, ext(0x3ffe, kOne), 0), 0, 0, 0); // 0.5, a tie
    CHECK_P(toPacked(c, ext(0xbffe, kOne + 1), 0), 0x80000001, 0, 0);
    CHECK_P(toPacked(c, ext(0xbff0, kOne), -1), 0x80000000, 0, 0);
    CHECK_EQ(c.exc, kInex2);
    c = ctx(kToPlusInfinity);
    CHECK_P(toPacked(c, ext(0x3ff0, kOne), -1), 0x40010001, 0, 0);

    // OPERR for k > 17 when the number needs no digits
    const Extended kNoDigits[] = {kZero, kInf, ext(0x7fff, kOnes)};
    for (const Extended x : kNoDigits) {
        c = ctx();
        toPacked(c, x, 18);
        CHECK_EQ(c.exc, kOperr);
    }

    // The exponent $FFF without SE or one of the YY bits: a number, 1.0E1665
    c = ctx();
    CHECK_X(fromPacked(c, 0x3fff0001), 0x559a, 0x80ea4726cf1afd39ULL);
    CHECK_X(fromPacked(c, 0x6fff0000), 0, 0);

    // The only bit of the fraction is the one that does not matter in a NAN
    CHECK_X(fromPacked(c, 0x7fff0000, 0x80000000), 0x7fff, kOne);

    // The integer digit of an infinity or NAN is ignored when read, and written as 0
    CHECK_X(fromPacked(c, 0x7fffffff), 0x7fff, 0);
    CHECK_P(toPacked(c, kInf, 5), 0x7fff0000, 0, 0);

    // The exponent of zero is written as 0
    CHECK_P(toPacked(c, ext(0x1234, 0), 5), 0, 0, 0);

    // INEX2 after a transcendental function with an exact result
    c = ctx();
    CHECK_X(tentox(c, fromInteger(1)), 0x4002, 0xa000000000000000ULL);
    CHECK_X(tentox(c, fromInteger(27)), 0x4058, 0xcecb8f27f4200f3aULL);
    CHECK_X(twotox(c, fromInteger(-3)), 0x3ffc, kOne);
    CHECK_EQ(c.exc, 0);
    tentox(c, fromInteger(28)); // the first power that needs more than 64 bits
    CHECK_EQ(c.exc, kInex2);
    c = ctx();
    CHECK_X(twotox(c, ext(0x4010, kOne)), 0x7fff, 0); // 2^131072: an overflow alone does not set INEX2
    CHECK_EQ(c.exc, kOvfl);
    c = ctx();
    CHECK_X(twotox(c, ext(0x4010, kOne + 1)), 0x7fff, 0); // not an integer
    CHECK_EQ(c.exc, kOvfl | kInex2);
    c = ctx();
    CHECK_X(m68k::fpu::log2(c, ext(0, 1)), 0xc00d, 0x807c000000000000ULL); // -16446
    CHECK_X(m68k::fpu::log10(c, ext(0x4058, 0xcecb8f27f4200f3aULL)), 0x4003, 0xd800000000000000ULL); // 27
    CHECK_EQ(c.exc, 0);

    // FATANH of 1 and -1: the sign of the operand, as measured on an MC68882
    CHECK_X(m68k::fpu::atanh(c, fromInteger(1)), 0x7fff, 0);
    CHECK_EQ(c.exc, kDz);
    c.exc = 0;
    CHECK_X(m68k::fpu::atanh(c, fromInteger(-1)), 0xffff, 0);
    CHECK_EQ(c.exc, kDz);

    // FSIN, FCOS and FTAN of a large angle: 2^100, compared with MPFR
    c = ctx();
    CHECK_X(m68k::fpu::sin(c, ext(0x4063, kOne)), 0xbffe, 0xdf476cbd60fac5f5ULL);
    CHECK_X(m68k::fpu::cos(c, ext(0x4063, kOne)), 0x3ffd, 0xfa759ffb371b6697ULL);
    CHECK_X(m68k::fpu::tan(c, ext(0x4063, kOne)), 0xbfff, 0xe437dfd4676618f8ULL);

    // FLOGNP1 of -1
    c = ctx();
    CHECK_X(lognp1(c, fromInteger(-1)), 0xffff, 0);
    CHECK_EQ(c.exc, kDz);
}

// The values for the handler of an overflow or underflow (UM 6-10, 6-13)
void testExceptional() {
    struct {
        Extended (*f)(Context&, Extended, Extended);
        Precision precision;
        Extended dst, src;
        uint16_t signExp;
        uint64_t mant;
    } static const kCases[] = {
        // 2^16383 * 2 = 2^16384: $4000 + $3FFF - $6000 = $1FFF, the smallest exponent of an overflow
        {mul, kExtended, {0x7ffe, kOne}, {0x4000, kOne}, 0x1fff, kOne},
        {mul, kExtended, {0xfffe, kOnes}, {0x7ffe, kOnes}, 0x8000 | ((0x7fff + 0x3fff - 0x6000) & 0x7fff), kOnes - 1},
        {div, kExtended, {0x7ffe, kOne}, {0, kOne}, 0x7ffe + 0x3fff - 0x6000, kOne},
        // Rounded to extended precision, whatever the precision of the result is
        {mul, kSingle, {0x3fff + 100, kOne + 1}, {0x3fff + 100, kOne}, 0x3fff + 200 - 0x6000 + 0x8000, kOne + 1},
        {mul, kDouble, {0x3fff - 1000, kOne + 1}, {0x3fff - 100, kOne}, (0x3fff - 1100 + 0x6000) & 0x7fff, kOne + 1},
        // 2^-16384: -$4000 + $3FFF + $6000 = $5FFF, the largest exponent of an underflow; not denormalized
        {div, kExtended, {0, kOne}, {0xc000, kOne}, 0xdfff, kOne},
        {mul, kExtended, {0, 1}, {0, 1}, (0x3fff - 2 * (16383 + 63) + 0x6000) & 0x7fff, kOne},
        // Mantissas of 24 bits, but the result has up to 48
        {singleMul, kSingle, {0x7ffe, 0xffffff0000000000ULL}, {0x4000, 0xffffff0000000000ULL}, 0x2000,
         0xfffffe0000010000ULL},
        // FSCALE by 2^14 and more is always out of range (UM 4-90)
        {scale, kExtended, {0x3fff, kOne}, {0x400d, kOne}, 0x0000, 0},
        {scale, kExtended, {0x3fff, kOne}, {0xc00d, kOne}, 0x0000, 0},
    };
    for (const auto& t : kCases) {
        Context c = ctx(kToNearest, t.precision);
        t.f(c, t.dst, t.src);
        CHECK_EQ((c.exc & (kOvfl | kUnfl)) != 0, 1);
        CHECK_EQ(c.exceptional.signExp, t.signExp & 0xffff);
        if (t.signExp & 0x7fff) CHECK_EQ(c.exceptional.mant, t.mant);
    }
    // The limits: 2^$A000 has the exponent $7FFF, and above it is 0; 2^-$9FFE has 1, and below it is 0
    static const struct {
        int32_t power;
        uint16_t signExp;
    } kLimits[] = {{0x7fff, 0x5ffe}, {0x8000, 0x5fff}, {0xa000, 0x7fff}, {0xa001, 0}, {0x10000, 0}, {0x7fffffff, 0},
                   {-0x7fff, 0x2000}, {-0x8000, 0x1fff}, {-0x9ffe, 1}, {-0x9fff, 0}, {-0x10000, 0}};
    Context c = ctx();
    for (const auto& t : kLimits) {
        c = ctx();
        twotox(c, fromInteger(t.power));
        CHECK_X(c.exceptional, t.signExp, kOne);
    }
    static Extended (*const kFunctions[])(Context&, Extended) = {etox, etoxm1, tentox, m68k::fpu::sinh, m68k::fpu::cosh};
    for (const auto f : kFunctions) {
        for (int n = 30000; n < 1500000000; n += n / 3) {
            c = ctx();
            f(c, fromInteger(n));
            CHECK_EQ(c.exc & kOvfl, kOvfl);
            CHECK_EQ(c.exceptional.signExp, 0);
        }
    }
    // To memory: rounded to the precision of the destination, with the normal bias
    c = ctx();
    toSingle(c, ext(0x3fff + 128, kOne + 1));
    CHECK_X(c.exceptional, 0x3fff + 128, kOne);
    toSingle(c, ext(0x3fff + 128, kOne + ((uint64_t)1 << 39))); // ties go to the even number
    CHECK_X(c.exceptional, 0x3fff + 128, kOne);
    toSingle(c, ext(0x3fff + 128, kOne + ((uint64_t)3 << 39)));
    CHECK_X(c.exceptional, 0x3fff + 128, kOne + ((uint64_t)1 << 41));
    c = ctx(kToPlusInfinity);
    toSingle(c, ext(0x3fff - 140, kOne + 1)); // the stored number has 10 bits only
    CHECK_X(c.exceptional, 0x3fff - 140, kOne + ((uint64_t)1 << 40));
    c = ctx(kToMinusInfinity);
    toDouble(c, ext(0xbfff - 1023, kOnes)); // the mantissa rounds up to 2
    CHECK_X(c.exceptional, 0xbfff - 1022, kOne);
    c = ctx();
    toExtended(c, ext(0, 1)); // 2^-16446
    CHECK_X(c.exceptional, (0x3fff - 16446) & 0x7fff, kOne);
    // Nothing without an overflow or underflow
    c = ctx();
    div(c, ext(0x3fff, kOne), ext(0x4000, 0xc000000000000000ULL));
    CHECK_X(c.exceptional, 0, 0);
}

} // namespace

int main() {
    testLoad();
    testMove();
    testNan();
    testStore();
    testAdd();
    testMultiply();
    testCompare();
    testDivide();
    testSqrt();
    testRemainder();
    testParts();
    testScale();
    testSingle();
    testConditions();
    testConstants();
    testMeasuredConstants();
    testPacked();
    testPackedHard();
    testExponential();
    testLogarithms();
    testTrigonometric();
    testChoices();
    testExceptional();
    CHECK_EQ(fpu_cases::checksum(fpu_cases::kChecksumCases), fpu_cases::kChecksum);
    printf(failures ? "FAILED: %d\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
