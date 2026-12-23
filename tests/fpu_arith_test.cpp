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
    c = ctx(kToZero, kSingle);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fda0000000000ULL);
    c = ctx(kToPlusInfinity, kDouble);
    CHECK_X(romConstant(c, 0x00), 0x4000, 0xc90fdaa22168c800ULL);
}

// One test for each row of the table in docs/fpu.md, in the same order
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

    // OVFL after FMOVECR
    c = ctx(kToNearest, kSingle);
    CHECK_X(romConstant(c, 0x3f), 0x7fff, 0);
    CHECK_EQ(c.exc & kOvfl, kOvfl);
    // The last power in the range of single and double precision, and the first one outside
    c = ctx(kToZero, kSingle);
    CHECK_X(romConstant(c, 0x38), 0x4069, 0x9dc5ad0000000000ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(romConstant(c, 0x39), 0x407e, 0xffffff0000000000ULL);
    CHECK_EQ(c.exc, kOvfl | kInex2);
    c = ctx(kToZero, kDouble);
    CHECK_X(romConstant(c, 0x3b), 0x4351, 0xaa7eebfb9df9d800ULL);
    CHECK_EQ(c.exc, kInex2);
    c.exc = 0;
    CHECK_X(romConstant(c, 0x3c), 0x43fe, 0xfffffffffffff800ULL);
    CHECK_EQ(c.exc, kOvfl | kInex2);

    // Undefined offsets
    c = ctx();
    CHECK_X(romConstant(c, 0x01), 0, 0);
    CHECK_X(romConstant(c, 0x7f), 0, 0);
    CHECK_EQ(c.exc, 0);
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
    testChoices();
    CHECK_EQ(fpu_cases::checksum(fpu_cases::kChecksumCases), fpu_cases::kChecksum);
    printf(failures ? "FAILED: %d\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
