// yac68k: extended precision arithmetic of the MC68881/MC68882 (internal, not part of the 68000 build)
//
// Integer code only: no host floating point, no heap, no libc. Written from the MC68881/MC68882 User's Manual (UM)
// and the M68000 Family Programmer's Reference Manual (PRM). The caller owns FPCR, FPSR and the traps: every function
// returns what the FPU delivers with the trap disabled and adds the exceptions to Context::exc.
#pragma once
#include <stdint.h>

namespace m68k {
namespace fpu {

// A number in extended precision: sign and 15-bit exponent (bias 16383), 64-bit mantissa with an explicit integer bit.
// Unlike x87, exponent 0 has the same bias, so a normalized number may have exponent 0 (PRM Table 1-6).
struct Extended {
    uint16_t signExp;
    uint64_t mant;
};

// RND and PREC as encoded in FPCR. Precision 3 is undefined on the chip and rounds as extended here.
enum Rounding { kToNearest = 0, kToZero = 1, kToMinusInfinity = 2, kToPlusInfinity = 3 };
enum Precision { kExtended = 0, kSingle = 1, kDouble = 2 };

// The FPSR exception status byte (EXC)
enum : uint8_t {
    kBsun = 0x80,
    kSnan = 0x40,
    kOperr = 0x20,
    kOvfl = 0x10,
    kUnfl = 0x08,
    kDz = 0x04,
    kInex2 = 0x02,
    kInex1 = 0x01
};

// The FPSR condition codes, shifted down to bits 3-0
enum : uint8_t { kCcN = 8, kCcZ = 4, kCcI = 2, kCcNan = 1 };

struct Context {
    Rounding rounding;
    Precision precision; // of results in FP registers; stores to memory round to the format of the destination
    uint8_t exc;         // exceptions are ORed into this
    // Written only with OVFL and UNFL: the result before it was made to fit (UM 6-10, 6-13), for the handler of the
    // exception. For an FP register it is rounded to extended precision, and the bias of the exponent is $3FFF - $6000
    // after an overflow and $3FFF + $6000 after an underflow, in 15 bits; the exponent is 0 if the unbiased one is above
    // $A000 or below -$9FFE. For memory it is rounded to the precision of the destination, with the normal bias.
    Extended exceptional;

    Context(Rounding r, Precision p, uint8_t e) : rounding(r), precision(p), exc(e), exceptional() {}
};

// Operands to extended precision. Always exact. A signaling NAN stays one until an operation uses it.
Extended fromInteger(int32_t v);
Extended fromSingle(uint32_t v);
Extended fromDouble(uint64_t v);

// FMOVE to an FP register: normalizes the operand and rounds it to the selected precision
Extended move(Context& c, Extended src);

// FMOVE from an FP register to memory or a data register. c.precision is ignored.
// toInteger: bits is 8, 16 or 32; the result is in the low bits.
uint32_t toInteger(Context& c, Extended src, int bits);
uint32_t toSingle(Context& c, Extended src);
uint64_t toDouble(Context& c, Extended src);
Extended toExtended(Context& c, Extended src);

// Packed decimal, three long words with the first one in memory as [0]. Both directions round correctly over the whole
// range. A signaling NAN stays one here as well, but a number is rounded to extended precision with c.rounding (INEX1).
Extended fromPacked(Context& c, const uint32_t src[3]);
// k: the k-factor, -64 to 63
void toPacked(Context& c, Extended src, int k, uint32_t dst[3]);

Extended absolute(Context& c, Extended src);      // FABS
Extended negate(Context& c, Extended src);        // FNEG
Extended integerPart(Context& c, Extended src);   // FINT: rounded to an integer with c.rounding
Extended truncate(Context& c, Extended src);      // FINTRZ: rounded to an integer toward zero
Extended getExponent(Context& c, Extended src);   // FGETEXP
Extended getMantissa(Context& c, Extended src);   // FGETMAN
Extended scale(Context& c, Extended dst, Extended src); // FSCALE: dst * 2^src, src truncated to an integer

Extended add(Context& c, Extended dst, Extended src);
Extended sub(Context& c, Extended dst, Extended src); // dst - src
Extended mul(Context& c, Extended dst, Extended src);
Extended div(Context& c, Extended dst, Extended src); // dst / src
Extended sqrt(Context& c, Extended src);

// FSGLMUL and FSGLDIV: operands and result with a mantissa of 24 bits and the range of extended precision.
// Denormalized results and the largest number have 64 bits. c.precision is ignored.
Extended singleMul(Context& c, Extended dst, Extended src);
Extended singleDiv(Context& c, Extended dst, Extended src);

// Transcendental functions (fpu_functions.cpp)
Extended etox(Context& c, Extended src);
Extended etoxm1(Context& c, Extended src); // e^x - 1
Extended twotox(Context& c, Extended src);
Extended tentox(Context& c, Extended src);
Extended sinh(Context& c, Extended src);
Extended cosh(Context& c, Extended src);
Extended tanh(Context& c, Extended src);
Extended logn(Context& c, Extended src);
Extended lognp1(Context& c, Extended src); // ln(x + 1)
Extended log2(Context& c, Extended src);
Extended log10(Context& c, Extended src);
Extended atanh(Context& c, Extended src);
Extended atan(Context& c, Extended src);
Extended asin(Context& c, Extended src);
Extended acos(Context& c, Extended src);
Extended sin(Context& c, Extended src);
Extended cos(Context& c, Extended src);
Extended tan(Context& c, Extended src);
void sincos(Context& c, Extended src, Extended& sine, Extended& cosine);

// The condition codes for the result of an operation
uint8_t conditionCodes(Extended result);

// FTST: the condition codes for src, which is not rounded
uint8_t test(Context& c, Extended src);

// One of the 32 conditions of FBcc, FScc, FDBcc and FTRAPcc. Predicates 16-31 set BSUN if the NAN bit is set.
bool condition(Context& c, int predicate, uint8_t codes);

// FMOVECR: a constant of the ROM, offset 0-127
Extended romConstant(Context& c, int offset);

// FCMP: the condition codes for dst - src. The I bit is never set.
uint8_t compare(Context& c, Extended dst, Extended src);

// FREM (nearest) and FMOD (!nearest): dst - src * N with N = dst / src rounded to nearest even or toward zero.
// quotient gets the FPSR quotient byte (sign, low 7 bits of N). It is not changed after an operand error or for a NAN.
Extended remainder(Context& c, Extended dst, Extended src, bool nearest, uint8_t& quotient);

} // namespace fpu
} // namespace m68k
