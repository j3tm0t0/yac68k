// yac68k: what fpu_arith.cpp and fpu_functions.cpp share
#pragma once
#include "fpu_arith.h"

namespace m68k {
namespace fpu {
namespace detail {

const int kBias = 16383;
const int kMaxExp = 0x7fff; // exponent of infinities and NANs
const uint64_t kTop = (uint64_t)1 << 63;

struct U128 {
    uint64_t hi, lo;
};

U128 multiply(uint64_t a, uint64_t b);
U128 subtract(U128 a, U128 b);
bool less(U128 a, U128 b);
// n: 0-63
inline U128 shiftLeft(U128 a, int n) {
    if (n == 0) return a;
    U128 r = {(a.hi << n) | (a.lo >> (64 - n)), a.lo << n};
    return r;
}
// Shift right by n >= 0. Bit 0 of the result is also set if any 1 is shifted out, so that the result still rounds
// like the exact value.
inline U128 shiftRightSticky(U128 a, int n) {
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
// Leading zeros; v is not 0
inline int leadingZeros(uint64_t v) {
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

Number unpack(Extended x);
Extended pack(bool sign, int exp, uint64_t mant);
Extended zero(bool sign);
Extended infinity(bool sign);

// The NAN that an operand error gives, and OPERR
Extended operandError(Context& c);
// Make a NAN operand non-signaling
Extended quiet(Context& c, Extended x);

// Whether rounding an inexact number adds one unit. odd: the last bit kept; rest: the bits dropped, with the first one
// in bit 63, not 0.
inline bool roundsUp(Rounding mode, bool sign, bool odd, uint64_t rest) {
    switch (mode) {
    case kToNearest: return rest > kTop || (rest == kTop && odd);
    case kToZero: return false;
    case kToMinusInfinity: return sign;
    default: return !sign;
    }
}

// Rounds the mantissa to the given number of bits, without limits for the exponent. For less than 64 bits m.lo is 0.
uint64_t roundMantissa(Rounding mode, int bits, bool sign, int& exp, U128 m);

// The end of every operation (UM 4.5.5.2): check for underflow, round, check for overflow. The exact result is
// m * 2^(exp - kBias - 127), with bit 63 of m.hi set and any lost bits collected in bit 0 of m.lo.
Extended finish(Context& c, Precision precision, bool sign, int exp, U128 m);

} // namespace detail
} // namespace fpu
} // namespace m68k
