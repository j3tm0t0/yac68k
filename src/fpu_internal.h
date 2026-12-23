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
U128 shiftLeft(U128 a, int n);
// Shift right by n >= 0. Bit 0 of the result is also set if any 1 is shifted out, so that the result still rounds
// like the exact value.
U128 shiftRightSticky(U128 a, int n);
// Leading zeros; v is not 0
int leadingZeros(uint64_t v);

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

// The end of every operation (UM 4.5.5.2): check for underflow, round, check for overflow. The exact result is
// m * 2^(exp - kBias - 127), with bit 63 of m.hi set and any lost bits collected in bit 0 of m.lo.
Extended finish(Context& c, Precision precision, bool sign, int exp, U128 m);

} // namespace detail
} // namespace fpu
} // namespace m68k
