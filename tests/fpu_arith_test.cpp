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

// One test for each row of the table in docs/fpu.md, in the same order
void testChoices() {
    // Smallest extended precision numbers: exponents 0 and 1 have the same bias
    Context c = ctx();
    CHECK_X(move(c, ext(1, 0x4000000000000000ULL)), 0, kOne); // 1/2 * 2^(1 - 16383) = 2^-16383
    CHECK_X(move(c, ext(63, 1)), 0, kOne);                    // 2^-63 * 2^(63 - 16383)
    CHECK_EQ(c.exc, 0);
    CHECK_X(move(c, ext(0, 1)), 0, 1);                        // 2^-16446
    CHECK_EQ(c.exc, kUnfl);

    // Rounding precision 11
    c = ctx(kToNearest, (Precision)3);
    CHECK_X(move(c, ext(0x7ffe, kOnes)), 0x7ffe, kOnes);
    CHECK_EQ(c.exc, 0);

    // Integer bit of a NAN loaded from single or double precision
    CHECK_X(fromSingle(0x7fc00000), 0x7fff, 0xc000000000000000ULL);
    CHECK_X(fromDouble(0x7ff8000000000000ULL), 0x7fff, 0xc000000000000000ULL);

    // INEX2 when an integer is too large for the destination
    c = ctx();
    CHECK_EQ(toInteger(c, ext(0x4007, 0x8000000000000000ULL), 8), 0x7f); // 256
    CHECK_EQ(c.exc, kOperr);
    c = ctx();
    CHECK_EQ(toInteger(c, ext(0x4007, 0x8040000000000000ULL), 8), 0x7f); // 256.5
    CHECK_EQ(c.exc, kOperr | kInex2);
}

} // namespace

int main() {
    testLoad();
    testMove();
    testNan();
    testStore();
    testChoices();
    CHECK_EQ(fpu_cases::checksum(fpu_cases::kChecksumCases), fpu_cases::kChecksum);
    printf(failures ? "FAILED: %d\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
