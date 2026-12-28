// Compares src/fpu_arith.cpp with GNU MPFR, which computes with any precision, and on x86-64 also with the x87 FPU.
//   yac68k_fpu_oracle_test [CASES [SEED]]
// MPFR does the arithmetic; the range, the denormalized numbers and the exceptions of the MC68881 are written here
// from the manual, independently of the code under test. Built only with -DYAC68K_FPU_ORACLE=ON.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MPFR_USE_INTMAX_T // mpfr_set_uj_2exp, mpfr_get_uj, mpfr_get_sj
#include <mpfr.h>
#if MPFR_VERSION < MPFR_VERSION_NUM(4, 1, 0) // mpfr_get_str with one digit
#error MPFR 4.1 or later is needed
#endif

#include "fpu_arith_cases.h"
#include "yac68k/detail/fpu_040.h"

using namespace fpu_cases;
using namespace m68k::fpu;

namespace {

mpfr_t gDst, gSrc, gTrunc, gRound, gLimit;

const mpfr_rnd_t kModes[] = {MPFR_RNDN, MPFR_RNDZ, MPFR_RNDD, MPFR_RNDU};

bool isNan(Extended x) { return (x.signExp & 0x7fff) == 0x7fff && (x.mant << 1) != 0; }

void load(mpfr_t r, Extended x) {
    const int exp = x.signExp & 0x7fff;
    const int sign = (x.signExp & 0x8000) ? -1 : 1;
    if (exp == 0x7fff) {
        mpfr_set_inf(r, sign);
        return;
    }
    if (x.mant == 0) {
        mpfr_set_zero(r, sign);
        return;
    }
    mpfr_set_uj_2exp(r, x.mant, exp - 16383 - 63, MPFR_RNDN);
    if (sign < 0) mpfr_neg(r, r, MPFR_RNDN);
}

// r holds an exact extended precision number, never denormalized for the MC68881 unless its exponent is 0
Extended store(const mpfr_t r) {
    Extended x = {(uint16_t)(mpfr_signbit(r) ? 0x8000 : 0), 0};
    if (mpfr_zero_p(r)) return x;
    if (mpfr_inf_p(r)) {
        x.signExp |= 0x7fff;
        return x;
    }
    int exp = (int)mpfr_get_exp(r) - 1 + 16383; // r = 1.f * 2^(exp - 16383)
    if (exp < 0) exp = 0;
    mpfr_t m;
    mpfr_init2(m, 64);
    mpfr_abs(m, r, MPFR_RNDN);
    mpfr_mul_2si(m, m, 63 + 16383 - exp, MPFR_RNDN);
    if (!mpfr_integer_p(m)) abort();
    x.mant = mpfr_get_uj(m, MPFR_RNDN);
    x.signExp = (uint16_t)(x.signExp | exp);
    mpfr_clear(m);
    return x;
}

long gQuotient;
long gScale;

int gOffset;

// The constants of FMOVECR (UM 4-71), without a table in between. In extended precision the ROM of the MC68882 has less
// than log10(2) and e, below the middle of two numbers, and log10(e) as a number of 64 bits (measured, #330)
int evaluateConstant(mpfr_t r, mpfr_rnd_t mode) {
    const bool wide = mpfr_get_prec(r) == 64;
    if (wide && (gOffset == 0x0b || gOffset == 0x0c) && mode == MPFR_RNDN) mode = MPFR_RNDZ;
    if (wide && gOffset == 0x0e) mode = MPFR_RNDZ;
    if (gOffset == 0x00) return mpfr_const_pi(r, mode);
    if (gOffset == 0x30) return mpfr_const_log2(r, mode);
    if (gOffset >= 0x32 && gOffset <= 0x3f) {
        return mpfr_ui_pow_ui(r, 10, gOffset == 0x32 ? 0 : 1ul << (gOffset - 0x33), mode);
    }
    // log2(e) = 1 / ln(2) and log10(e) = 1 / ln(10), with enough bits for one correct rounding
    mpfr_t v;
    mpfr_init2(v, 300);
    mpfr_set_ui(v, gOffset == 0x0b || gOffset == 0x0d ? 2 : gOffset == 0x0c ? 1 : 10, MPFR_RNDN);
    int inexact;
    switch (gOffset) {
    case 0x0b: inexact = mpfr_log10(r, v, mode); break;
    case 0x0c: inexact = mpfr_exp(r, v, mode); break;
    case 0x31: inexact = mpfr_log(r, v, mode); break;
    case 0x0d:
    case 0x0e:
        mpfr_log(v, v, MPFR_RNDN);
        inexact = mpfr_ui_div(r, 1, v, mode);
        break;
    default:
        mpfr_set_zero(r, 1);
        inexact = 0;
        break;
    }
    mpfr_clear(v);
    return wide && gOffset == 0x0e ? 0 : inexact;
}

// The operation itself, rounded by MPFR to the precision of r
int evaluate(Op op, mpfr_t r, mpfr_rnd_t mode) {
    switch (op) {
    case kAdd: return mpfr_add(r, gDst, gSrc, mode);
    case kSub: return mpfr_sub(r, gDst, gSrc, mode);
    case kMul: return mpfr_mul(r, gDst, gSrc, mode);
    case kDiv: return mpfr_div(r, gDst, gSrc, mode);
    case kSqrt: return mpfr_sqrt(r, gSrc, mode);
    case kRem: return mpfr_remquo(r, &gQuotient, gDst, gSrc, mode);
    case kMod: return mpfr_fmodquo(r, &gQuotient, gDst, gSrc, mode);
    case kAbs: return mpfr_abs(r, gSrc, mode);
    case kNeg: return mpfr_neg(r, gSrc, mode);
    case kScale: return mpfr_mul_2si(r, gDst, gScale, mode);
    case kSglMul: return mpfr_mul(r, gDst, gSrc, mode);
    case kSglDiv: return mpfr_div(r, gDst, gSrc, mode);
    case kConstant: return evaluateConstant(r, mode);
    case kEtox: return mpfr_exp(r, gSrc, mode);
    case kEtoxm1: return mpfr_expm1(r, gSrc, mode);
    case kTwotox: return mpfr_exp2(r, gSrc, mode);
    case kTentox: return mpfr_exp10(r, gSrc, mode);
    case kSinh: return mpfr_sinh(r, gSrc, mode);
    case kCosh: return mpfr_cosh(r, gSrc, mode);
    case kTanh: return mpfr_tanh(r, gSrc, mode);
    case kLogn: return mpfr_log(r, gSrc, mode);
    case kLognp1: return mpfr_log1p(r, gSrc, mode);
    case kLog2: return mpfr_log2(r, gSrc, mode);
    case kLog10: return mpfr_log10(r, gSrc, mode);
    case kAtanh: return mpfr_atanh(r, gSrc, mode);
    case kAtan: return mpfr_atan(r, gSrc, mode);
    case kAsin: return mpfr_asin(r, gSrc, mode);
    case kAcos: return mpfr_acos(r, gSrc, mode);
    case kSin: return mpfr_sin(r, gSrc, mode);
    case kCos: return mpfr_cos(r, gSrc, mode);
    case kTan: return mpfr_tan(r, gSrc, mode);
    default: return mpfr_set(r, gSrc, mode);
    }
}

void operandError(Result& e) {
    e.exc |= 0x20;
    e.x.signExp = 0x7fff;
    e.x.mant = ~(uint64_t)0;
}

// The exceptional operand (UM 6-10, 6-13), from the exact result. bits: precision of the destination
void expectExceptional(const Case& t, int bits, Result& e) {
    const bool memory = t.op == kToSingle || t.op == kToDouble || t.op == kToExtended;
    mpfr_set_prec(gTrunc, memory ? bits : 64);
    evaluate(t.op, gTrunc, kModes[t.rounding]);
    const long exp = (long)mpfr_get_exp(gTrunc) - 1; // up to 17 bits
    mpfr_abs(gTrunc, gTrunc, MPFR_RNDN);
    mpfr_mul_2si(gTrunc, gTrunc, 63 - exp, MPFR_RNDN);
    e.exceptional.mant = mpfr_get_uj(gTrunc, MPFR_RNDN);
    mpfr_set_prec(gTrunc, 64);
    long biased = exp + 0x3fff;
    if (!memory) {
        biased += e.exc & 0x10 ? -0x6000 : 0x6000;
        if (exp > 0xa000 || exp <= 0x16001 - 0x20000) biased = 0;
    }
    e.exceptional.signExp = (uint16_t)((mpfr_signbit(gRound) ? 0x8000 : 0) | (biased & 0x7fff));
}

// The operation in the MC68881's range. bits, minExp, maxExp: precision and exponents of 1.f * 2^exp
void expectRounded(const Case& t, int bits, int minExp, int maxExp, Result& e) {
    const mpfr_rnd_t mode = kModes[t.rounding];
    mpfr_set_prec(gRound, bits);
    int inexact = evaluate(t.op, gRound, mode);
    if (mpfr_nan_p(gRound)) {
        operandError(e);
        return;
    }
    if ((t.op == kDiv || t.op == kSglDiv) && mpfr_zero_p(gSrc) && mpfr_regular_p(gDst)) e.exc |= 0x04;
    if (!mpfr_regular_p(gRound)) { // MPFR's own exponent range is never left
        e.x = store(gRound);
        return;
    }
    // Truncated to 64 bits, to find the exponent of the exact result
    const int truncated = evaluate(t.op, gTrunc, MPFR_RNDZ);
    const int exp = (int)mpfr_get_exp(gTrunc) - 1;
    if (exp < minExp) {
        e.exc |= 0x08;
        const int kept = bits - (minExp - exp);
        if (kept >= 1) {
            mpfr_set_prec(gRound, kept);
            inexact = evaluate(t.op, gRound, mode);
        } else {
            // Below the smallest denormalized number: 0 or that number
            const int sign = mpfr_signbit(gTrunc) ? -1 : 1;
            mpfr_set_prec(gRound, bits);
            mpfr_set_ui_2exp(gLimit, 1, minExp - bits, MPFR_RNDN); // half of it
            const int half = mpfr_cmpabs(gTrunc, gLimit);
            const bool up = mode == MPFR_RNDN ? half > 0 || (half == 0 && truncated != 0)
                                              : mode == (sign < 0 ? MPFR_RNDD : MPFR_RNDU);
            if (up) {
                mpfr_set_si_2exp(gRound, sign, minExp - bits + 1, MPFR_RNDN);
            } else {
                mpfr_set_zero(gRound, sign);
            }
            inexact = 1;
        }
    }
    if (inexact) e.exc |= 0x02;
    mpfr_set_ui_2exp(gLimit, 1, maxExp + 1, MPFR_RNDN);
    if (mpfr_cmpabs(gRound, gLimit) >= 0) {
        e.exc |= 0x10;
        const int sign = mpfr_signbit(gRound) ? -1 : 1;
        if (mode == MPFR_RNDN || mode == (sign < 0 ? MPFR_RNDD : MPFR_RNDU)) {
            mpfr_set_inf(gRound, sign);
        } else {
            mpfr_set(gRound, gLimit, MPFR_RNDN);
            mpfr_nextbelow(gRound);
            if (sign < 0) mpfr_neg(gRound, gRound, MPFR_RNDN);
        }
    }
    if (e.exc & 0x18) expectExceptional(t, bits, e);
    e.x = store(gRound);
}

// FSGLMUL and FSGLDIV (UM 4-15)
void expectSingle(const Case& t, Result& e) {
    mpfr_prec_round(gDst, 24, MPFR_RNDZ);
    mpfr_prec_round(gSrc, 24, MPFR_RNDZ);
    evaluate(t.op, gTrunc, MPFR_RNDZ);
    const bool tiny = mpfr_regular_p(gTrunc) && mpfr_get_exp(gTrunc) - 1 < -16383;
    expectRounded(t, tiny ? 64 : 24, -16383, 16383, e);
    if ((e.exc & 0x10) && e.x.mant) e.x.mant = ~(uint64_t)0;
    mpfr_set_prec(gDst, 64);
    mpfr_set_prec(gSrc, 64);
}

void expectConstant(const Case& t, Result& e) {
    static const int kBits[] = {64, 24, 53};
    gOffset = (int)t.bits;
    expectRounded(t, kBits[t.precision], -16383, 16383, e); // no limits of the precision (UM 4-70, #330)
}

void expectInteger(const Case& t, int bits, Result& e) {
    mpfr_set_prec(gRound, 64);
    const uint64_t mask = ((uint64_t)1 << bits) - 1;
    const int64_t max = ((int64_t)1 << (bits - 1)) - 1;
    int64_t v;
    if (mpfr_inf_p(gSrc)) {
        v = mpfr_signbit(gSrc) ? -max - 1 : max;
        e.exc |= 0x20;
    } else {
        mpfr_rint(gRound, gSrc, kModes[t.rounding]);
        if (!mpfr_equal_p(gRound, gSrc)) e.exc |= 0x02;
        if (mpfr_cmp_si(gRound, max) > 0) {
            v = max;
            e.exc |= 0x20;
        } else if (mpfr_cmp_si(gRound, -max - 1) < 0) {
            v = -max - 1;
            e.exc |= 0x20;
        } else {
            v = mpfr_get_sj(gRound, MPFR_RNDN);
        }
    }
    e.bits = (uint64_t)v & mask;
}

// Host floating point: IEEE formats
uint64_t encode(const Extended& x, Op op) {
    mpfr_set_prec(gRound, 64);
    load(gRound, x);
    if (op == kToSingle) {
        const float f = mpfr_get_flt(gRound, MPFR_RNDN);
        uint32_t v;
        memcpy(&v, &f, 4);
        return v;
    }
    const double d = mpfr_get_d(gRound, MPFR_RNDN);
    uint64_t v;
    memcpy(&v, &d, 8);
    return v;
}

bool dyadic(Op op) { return (op >= kAdd && op <= kMod && op != kSqrt) || (op >= kScale && op <= kSglDiv); }

void expectNan(const Case& t, Result& e) {
    Extended nan = t.src;
    if (dyadic(t.op) && isNan(t.dst)) nan = t.dst;
    const bool srcSignaling = isNan(t.src) && !(t.src.mant >> 62 & 1);
    const bool dstSignaling = dyadic(t.op) && isNan(t.dst) && !(t.dst.mant >> 62 & 1);
    if (srcSignaling || dstSignaling) e.exc |= 0x40;
    nan.mant |= (uint64_t)1 << 62;
    const uint64_t sign = nan.signExp >> 15;
    switch (t.op) {
    case kToByte:
    case kToWord:
    case kToLong:
        if (!srcSignaling) e.exc |= 0x20;
        e.bits = nan.mant >> (t.op == kToByte ? 56 : t.op == kToWord ? 48 : 32);
        break;
    case kToSingle: e.bits = sign << 31 | 0x7f800000 | (nan.mant << 1 >> 41); break;
    case kToDouble: e.bits = sign << 63 | 0x7ff0000000000000ULL | (nan.mant << 1 >> 12); break;
    case kCompare:
    case kTest: e.bits = 1 | sign << 3; break;
    default: e.x = nan; break;
    }
}

// MPFR's own decimal conversions, which work on strings
void expectFromPacked(const Case& t, Result& e) {
    const uint32_t sign = t.first >> 31;
    if ((t.first >> 16 & 0x7fff) == 0x7fff) {
        e.x.signExp = (uint16_t)(sign << 15 | 0x7fff);
        e.x.mant = t.bits;
        return;
    }
    uint64_t digits = t.first & 15; // 58 bits
    for (int i = 15; i >= 0; i--) digits = digits * 10 + (t.bits >> (4 * i) & 15);
    const int exp = (int)((t.first >> 24 & 15) * 100 + (t.first >> 20 & 15) * 10 + (t.first >> 16 & 15));
    char s[64];
    snprintf(s, sizeof s, "%s%llue%d", sign ? "-" : "", (unsigned long long)digits,
             ((t.first >> 30 & 1) ? -exp : exp) - 16);
    mpfr_set_prec(gRound, 64);
    if (mpfr_strtofr(gRound, s, nullptr, 10, kModes[t.rounding])) e.exc |= 0x01;
    e.x = store(gRound);
}

void expectToPacked(const Case& t, Result& e) {
    const uint32_t sign = t.src.signExp >> 15;
    int k = (int)t.first - 64;
    if (k > 17) {
        e.exc |= 0x20;
        k = 17;
    }
    e.x.mant = sign << 31;
    if (isNan(t.src)) {
        if (!(t.src.mant >> 62 & 1)) e.exc |= 0x40;
        e.bits = t.src.mant | (uint64_t)1 << 62;
        e.x.mant |= 0x7fff0000;
        return;
    }
    load(gSrc, t.src);
    if (mpfr_inf_p(gSrc)) e.x.mant |= 0x7fff0000;
    if (!mpfr_regular_p(gSrc)) return;
    char s[32], number[48];
    mpfr_exp_t exp; // 0.DIGITS * 10^exp
    mpfr_get_str(s, &exp, 10, 17, gSrc, MPFR_RNDZ);
    long n = k > 0 ? k : (long)exp - k; // digits
    if (n > 17) n = 17;
    const mpfr_rnd_t mode = kModes[t.rounding];
    if (n > 0) {
        mpfr_get_str(s, &exp, 10, (size_t)n, gSrc, mode);
    } else {
        // Less than one unit: 0 or 1
        mpfr_set_prec(gRound, 64);
        snprintf(number, sizeof number, "5e%d", k - 1);
        // Half of the unit, truncated to 64 bits like the operand. The unit is not reached at a tie: 0 is even
        mpfr_strtofr(gRound, number, nullptr, 10, MPFR_RNDZ);
        const bool up = mode == MPFR_RNDN ? mpfr_cmpabs(gSrc, gRound) > 0
                                          : mode == (sign ? MPFR_RNDD : MPFR_RNDU);
        exp = k + 1;
        snprintf(s, sizeof s, "%s%d", sign ? "-" : "", up ? 1 : 0);
        if (!up) exp = 1;
    }
    const char* digits = s + sign;
    // Exact? 10^4933 has fewer than 12000 bits after the powers of two are removed
    snprintf(number, sizeof number, "%s0.%se%ld", sign ? "-" : "", digits, (long)exp);
    mpfr_set_prec(gRound, 12000);
    if (mpfr_strtofr(gRound, number, nullptr, 10, MPFR_RNDN) || !mpfr_equal_p(gRound, gSrc)) e.exc |= 0x02;
    char all[18];
    snprintf(all, sizeof all, "%s%s", digits, &"00000000000000000"[strlen(digits)]);
    e.x.mant |= (uint64_t)(all[0] - '0');
    for (int i = 1; i < 17; i++) e.bits = e.bits << 4 | (uint64_t)(all[i] - '0');
    exp--;
    if (exp < 0) e.x.mant |= 0x40000000;
    if (exp < -999 || exp > 999) e.exc |= 0x20;
    snprintf(number, sizeof number, "%04ld", labs((long)exp));
    e.x.mant |= (uint64_t)strtoul(number + 1, nullptr, 16) << 16 | (uint64_t)(number[0] - '0') << 12;
}

Result expect(const Case& t) {
    Result e = {{0, 0}, 0, 0, kUnchanged, {0, 0}};
    if (t.op == kFromPacked) {
        expectFromPacked(t, e);
        return e;
    }
    if (t.op == kToPacked) {
        expectToPacked(t, e);
        return e;
    }
    if (t.op == kFromSingle || t.op == kFromDouble) {
        mpfr_set_prec(gRound, 64);
        double d;
        uint64_t fraction;
        if (t.op == kFromSingle) {
            const uint32_t v = (uint32_t)t.bits;
            float f;
            memcpy(&f, &v, 4);
            d = f;
            fraction = (uint64_t)v << 40;
        } else {
            memcpy(&d, &t.bits, 8);
            fraction = t.bits << 11;
        }
        if (d != d) {
            e.x.signExp = (uint16_t)((t.op == kFromSingle ? t.bits >> 31 : t.bits >> 63) << 15 | 0x7fff);
            e.x.mant = fraction | (uint64_t)1 << 63;
            return e;
        }
        mpfr_set_d(gRound, d, MPFR_RNDN);
        e.x = store(gRound);
        return e;
    }
    if (t.op == kFromLong) {
        mpfr_set_prec(gRound, 64);
        mpfr_set_si(gRound, (int32_t)(uint32_t)t.bits, MPFR_RNDN);
        e.x = store(gRound);
        return e;
    }
    if (t.op == kConstant) {
        expectConstant(t, e);
        return e;
    }
    if (isNan(t.src) || (dyadic(t.op) && isNan(t.dst))) {
        expectNan(t, e);
        return e;
    }
    load(gDst, t.dst);
    load(gSrc, t.src);
    static const int kBits[] = {64, 24, 53}, kMin[] = {-16383, -126, -1022}, kMax[] = {16383, 127, 1023};
    switch (t.op) {
    case kToByte: expectInteger(t, 8, e); return e;
    case kToWord: expectInteger(t, 16, e); return e;
    case kToLong: expectInteger(t, 32, e); return e;
    case kToSingle:
    case kToDouble: {
        const int p = t.op == kToSingle ? 1 : 2;
        expectRounded(t, kBits[p], kMin[p], kMax[p], e);
        e.bits = encode(e.x, t.op);
        e.x.signExp = 0;
        e.x.mant = 0;
        return e;
    }
    case kCompare: {
        const int order = mpfr_cmp(gDst, gSrc);
        e.bits = order < 0 ? 8 : order > 0 ? 0 : 4 | (mpfr_signbit(gDst) ? 8 : 0);
        return e;
    }
    case kTest:
        e.bits = (mpfr_signbit(gSrc) ? 8 : 0) | (mpfr_zero_p(gSrc) ? 4 : 0) | (mpfr_inf_p(gSrc) ? 2 : 0);
        return e;
    case kSglMul:
    case kSglDiv: expectSingle(t, e); return e;
    case kInt:
    case kIntrz:
        // Two steps: the integer, and then the selected precision like every result
        if (mpfr_regular_p(gSrc)) {
            const int inexact = mpfr_rint(gSrc, gSrc, t.op == kInt ? kModes[t.rounding] : MPFR_RNDZ);
            if (inexact == 2 || inexact == -2) e.exc |= 0x02; // MPFR: the operand was not an integer
        }
        break;
    case kGetExp:
    case kGetMan:
        if (mpfr_inf_p(gSrc)) {
            operandError(e);
            return e;
        }
        if (mpfr_zero_p(gSrc)) break;
        if (t.op == kGetExp) {
            mpfr_set_si(gSrc, mpfr_get_exp(gSrc) - 1, MPFR_RNDN);
        } else {
            mpfr_set_exp(gSrc, 1);
        }
        break;
    case kEtox:
    case kEtoxm1:
    case kTwotox:
    case kTentox:
    case kSinh:
    case kCosh:
    case kTanh:
        // Keep the results within MPFR's range: 2^17 is as good as any larger number
        if (mpfr_regular_p(gSrc) && mpfr_cmpabs_ui(gSrc, 1 << 17) > 0) {
            const bool integer = mpfr_integer_p(gSrc) != 0, negative = mpfr_signbit(gSrc) != 0;
            mpfr_set_d(gSrc, integer ? 131072 : 131072.5, MPFR_RNDN);
            if (negative) mpfr_neg(gSrc, gSrc, MPFR_RNDN);
        }
        break;
    case kLogn:
    case kLognp1:
    case kLog2:
    case kLog10:
        // The poles (UM 6-13)
        if (t.op == kLognp1 ? mpfr_cmp_si(gSrc, -1) == 0 : mpfr_zero_p(gSrc)) {
            e.exc |= 0x04;
            e.x.signExp = 0xffff;
            return e;
        }
        break;
    case kAtanh:
        if (mpfr_cmpabs_ui(gSrc, 1) == 0) {
            e.exc |= 0x04;
            e.x.signExp = mpfr_signbit(gSrc) ? 0xffff : 0x7fff;
            return e;
        }
        break;
    case kScale:
        if (mpfr_inf_p(gSrc)) {
            operandError(e);
            return e;
        }
        // From 2^14 on always an overflow or underflow
        gScale = mpfr_cmpabs_ui(gSrc, 1 << 14) >= 0 ? (mpfr_signbit(gSrc) ? -100000 : 100000)
                                                    : mpfr_get_si(gSrc, MPFR_RNDZ);
        break;
    default: break;
    }
    const int p = t.op == kToExtended ? 0 : (int)t.precision;
    expectRounded(t, kBits[p], kMin[p], kMax[p], e);
    if ((t.op == kRem || t.op == kMod) && !(e.exc & 0x20)) {
        const bool negative = mpfr_signbit(gDst) != mpfr_signbit(gSrc);
        const unsigned long magnitude = gQuotient < 0 ? 0 - (unsigned long)gQuotient : (unsigned long)gQuotient;
        e.quotient = (uint8_t)((negative ? 0x80 : 0) | (magnitude & 0x7f));
    }
    return e;
}

void print(const char* name, const Result& r) {
    printf("  %s: x %04x %016llx bits %llx exc %02x quotient %02x exceptional %04x %016llx\n", name,
           r.x.signExp, (unsigned long long)r.x.mant,
           (unsigned long long)r.bits, r.exc, r.quotient, r.exceptional.signExp,
           (unsigned long long)r.exceptional.mant);
}

bool same(const Result& a, const Result& b) {
    // With an exponent of 0 the mantissa has no meaning: the code and MPFR replace very large operands by others
    return a.x.signExp == b.x.signExp && a.x.mant == b.x.mant && a.bits == b.bits && a.exc == b.exc &&
           a.quotient == b.quotient && a.exceptional.signExp == b.exceptional.signExp &&
           ((b.exceptional.signExp & 0x7fff) == 0 || a.exceptional.mant == b.exceptional.mant);
}

#if defined(__x86_64__) && defined(__GNUC__)
const bool kHaveX87 = true;

struct X87 {
    uint8_t b[16];
};

X87 toX87(Extended x) {
    X87 r;
    memset(&r, 0, sizeof r);
    memcpy(r.b, &x.mant, 8);
    memcpy(r.b + 8, &x.signExp, 2);
    return r;
}

// x87 gives denormalized numbers another value, so only numbers well above them are compared
bool usual(Extended x) { return (x.mant >> 63) && (x.signExp & 0x7fff) > 100 && (x.signExp & 0x7fff) < 0x7fff; }

// e: the expected result. False if the case is not comparable
bool runX87(const Case& t, const Result& e, Extended& x, uint8_t& inexact, int& quotient) {
    if (t.op < kAdd || t.op > kMod || t.op == kCompare) return false;
    if ((dyadic(t.op) && !usual(t.dst)) || !usual(t.src)) return false;
    if (e.exc & ~kInex2) return false; // also single and double range, which x87 does not limit
    if (e.x.mant && !usual(e.x)) return false;
    const bool rem = t.op == kRem || t.op == kMod;
    if (rem && t.precision != kExtended) return false; // x87 ignores the precision here
    static const uint16_t kPrecision[] = {0x300, 0x000, 0x200}, kRounding[] = {0x000, 0xc00, 0x400, 0x800};
    const uint16_t cw = (uint16_t)(0x7f | kPrecision[t.precision] | kRounding[t.rounding]);
    uint16_t old, sw = 0;
    X87 a = toX87(t.dst), b = toX87(t.src), z;
    memset(&z, 0, sizeof z);
    __asm__ volatile("fnstcw %0" : "=m"(old));
    __asm__ volatile("fldcw %0" : : "m"(cw));
#define X87_OP(insn)                                                                                      \
    __asm__ volatile("fnclex\n fldt %2\n fldt %3\n " insn "\n fnstsw %1\n fstpt %0" : "=m"(z), "=m"(sw)   \
                     : "m"(a), "m"(b) : "st", "st(1)")
    switch (t.op) {
    case kAdd: X87_OP("faddp"); break;
    case kSub: X87_OP("fsubrp %%st, %%st(1)"); break;
    case kMul: X87_OP("fmulp"); break;
    case kDiv: X87_OP("fdivrp %%st, %%st(1)"); break;
    case kSqrt:
        __asm__ volatile("fnclex\n fldt %2\n fsqrt\n fnstsw %1\n fstpt %0" : "=m"(z), "=m"(sw) : "m"(b) : "st");
        break;
    default:
        // st = dst, st(1) = src; repeated until C2 (0x400) is clear
        if (t.op == kRem) {
            __asm__ volatile("fnclex\n fldt %3\n fldt %2\n 1: fprem1\n fnstsw %%ax\n testb $4, %%ah\n jnz 1b\n"
                             " movw %%ax, %1\n fstpt %0\n fstp %%st(0)"
                             : "=m"(z), "=m"(sw) : "m"(a), "m"(b) : "ax", "cc", "st", "st(1)");
        } else {
            __asm__ volatile("fnclex\n fldt %3\n fldt %2\n 1: fprem\n fnstsw %%ax\n testb $4, %%ah\n jnz 1b\n"
                             " movw %%ax, %1\n fstpt %0\n fstp %%st(0)"
                             : "=m"(z), "=m"(sw) : "m"(a), "m"(b) : "ax", "cc", "st", "st(1)");
        }
        break;
    }
#undef X87_OP
    __asm__ volatile("fldcw %0" : : "m"(old));
    memcpy(&x.mant, z.b, 8);
    memcpy(&x.signExp, z.b + 8, 2);
    inexact = (uint8_t)((sw & 0x20) ? kInex2 : 0);
    quotient = rem ? ((sw & 0x100) ? 4 : 0) | ((sw & 0x4000) ? 2 : 0) | ((sw & 0x200) ? 1 : 0) : -1;
    return true;
}
#else
const bool kHaveX87 = false;
bool runX87(const Case&, const Result&, Extended&, uint8_t&, int&) { return false; }
#endif

// The instructions of the MC68040 that round to single or double precision whatever FPCR says (68040UM 9-13), with the
// operands of the same cases. The precision in FPCR is always another one. Returns the number of failures.
int compareForced(unsigned long cases, uint64_t seed) {
    static const struct {
        Op op;
        int single, twice; // PRM section 5
    } kForced[] = {{kMove, 0x40, 0x44}, {kSqrt, 0x41, 0x45}, {kAbs, 0x58, 0x5c}, {kNeg, 0x5a, 0x5e},
                   {kDiv, 0x60, 0x64}, {kAdd, 0x62, 0x66}, {kMul, 0x63, 0x67}, {kSub, 0x68, 0x6c}};
    const int kinds = (int)(sizeof kForced / sizeof kForced[0]);
    unsigned long count[kinds][2] = {}, stored[kinds][2] = {};
    int failures = 0;
    Generator g(seed);
    for (unsigned long i = 0; i < cases && failures < 20; i++) {
        Case t = g.next();
        int k = 0;
        while (k < kinds && kForced[k].op != t.op) k++;
        if (k == kinds) continue;
        const bool twice = (i & 1) != 0;
        t.precision = twice ? kDouble : kSingle;
        // Denormalized and unnormalized operands are not for the hardware (68040UM 9-22)
        const Extended operands[] = {t.src, dyadic(t.op) ? t.dst : t.src};
        bool supported = true;
        for (const Extended& x : operands) {
            const int exp = x.signExp & 0x7fff;
            if (exp != 0x7fff && !(x.mant >> 63) && (exp || x.mant)) supported = false;
        }
        if (!supported) continue;
        const Result e = expect(t);
        m68k::fpu::Fpu040 fpu;
        uint32_t control[3] = {(uint32_t)(twice ? i >> 1 & 1 : i & 2) << 6 | (uint32_t)t.rounding << 4, 0, 0};
        fpu.execute(fpu.decode(0x9000), 0, control);
        const Extended before[] = {t.src, t.dst};
        for (int n = 0; n < 2; n++) {
            const uint32_t d[3] = {(uint32_t)before[n].signExp << 16, (uint32_t)(before[n].mant >> 32),
                                   (uint32_t)before[n].mant};
            fpu.writeRegister(n, d);
        }
        const int code = twice ? kForced[k].twice : kForced[k].single;
        fpu.execute(fpu.decode((uint16_t)(1 << 7 | code)), 0, control); // FP0,FP1
        uint32_t d[3] = {0x5a5a5a5a, 0x5a5a5a5a, 0x5a5a5a5a};
        fpu.readRegister(1, d);
        const Extended x = {(uint16_t)(d[0] >> 16), (uint64_t)d[1] << 32 | d[2]};
        // OVFL and UNFL always trap and leave the register (68040UM 9-31, 9-34)
        const int vector = e.exc & 0x10 ? 53 : e.exc & 0x08 ? 51 : 0;
        const Extended want = vector ? t.dst : e.x;
        count[k][twice]++;
        if (!vector) stored[k][twice]++;
        // The integer bit of an infinity: 0, as in the comparison of the MC68881 above
        if (x.signExp == want.signExp && x.mant == want.mant && fpu.pendingException() == vector &&
            (fpu.status() >> 8 & 0xff) == e.exc) {
            continue;
        }
        failures++;
        printf("MC68040, code %02x, rounding %d: dst %04x %016llx src %04x %016llx\n", code, t.rounding, t.dst.signExp,
               (unsigned long long)t.dst.mant, t.src.signExp, (unsigned long long)t.src.mant);
        printf("  got  %04x %016llx EXC %02x vector %d\n", x.signExp, (unsigned long long)x.mant,
               (unsigned)(fpu.status() >> 8 & 0xff), fpu.pendingException());
        printf("  want %04x %016llx EXC %02x vector %d\n", want.signExp, (unsigned long long)want.mant, e.exc, vector);
    }
    printf("MC68040, forms with forced precision (cases, and those with a result), %d failures\n", failures);
    for (int k = 0; k < kinds; k++) {
        printf("  %02x %9lu %9lu  %02x %9lu %9lu\n", kForced[k].single, count[k][0], stored[k][0], kForced[k].twice,
               count[k][1], stored[k][1]);
        if (cases >= 1000000 && (stored[k][0] < 1000 || stored[k][1] < 1000)) {
            printf("too few cases\n");
            failures++;
        }
    }
    return failures;
}

} // namespace

int main(int argc, char** argv) {
    const unsigned long cases = argc > 1 ? strtoul(argv[1], nullptr, 0) : 5000000;
    const uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : kSeed;
    mpfr_inits2(64, gDst, gSrc, gTrunc, gRound, gLimit, (mpfr_ptr)0);
    static const char* const kNames[] = {"move", "toS", "toD", "toX", "toB", "toW", "toL", "fromS", "fromD", "fromL",
                                         "add", "sub", "mul", "cmp", "div", "sqrt", "rem", "mod",
                                         "abs", "neg", "int", "intrz", "getexp", "getman", "scale", "sglmul", "sgldiv",
                                         "tst", "const", "fromP", "toP",
                                         "etox", "etoxm1", "twotox", "tentox", "sinh", "cosh", "tanh",
                                         "logn", "lognp1", "log2", "log10", "atanh", "atan", "asin", "acos",
                                         "sin", "cos", "tan"};
    unsigned long count[kOps] = {}, special[kOps][8] = {}, x87[kOps] = {};
    int failures = 0;
    Generator g(seed);
    for (unsigned long i = 0; i < cases; i++) {
        const Case t = g.next();
        const Result r = run(t);
        const Result e = expect(t);
        count[t.op]++;
        for (int b = 0; b < 8; b++) special[t.op][b] += r.exc >> b & 1;
        const bool ok = same(r, e);
        Extended x = {0, 0};
        uint8_t inexact = 0;
        bool ok87 = true;
        int quotient = -1;
        if (runX87(t, e, x, inexact, quotient)) {
            x87[t.op]++;
            ok87 = x.signExp == e.x.signExp && x.mant == e.x.mant && inexact == e.exc &&
                   (quotient < 0 || quotient == (e.quotient & 7));
        }
        if (ok && ok87) continue;
        failures++;
        printf("case %lu: %s rounding %d precision %d dst %04x %016llx src %04x %016llx bits %llx first %x\n", i,
               kNames[t.op], t.rounding, t.precision, t.dst.signExp, (unsigned long long)t.dst.mant, t.src.signExp,
               (unsigned long long)t.src.mant, (unsigned long long)t.bits, (unsigned)t.first);
        print("got", r);
        if (!ok) print("MPFR", e);
        if (!ok87) {
            printf("  x87: %04x %016llx inexact %02x quotient %d\n", x.signExp, (unsigned long long)x.mant, inexact,
                   quotient);
        }
        if (failures == 20) break;
    }
    printf("MPFR %s, %lu cases, %d failures\n", mpfr_get_version(), cases, failures);
    if (!kHaveX87) printf("no comparison with x87: not an x86-64 build\n");
    printf("%-6s %9s %8s %8s %8s %8s %8s %8s %8s\n", "", "cases", "SNAN", "OPERR", "OVFL", "UNFL", "DZ", "INEX2",
           "INEX1");
    for (int op = 0; op < kOps; op++) {
        printf("%-6s %9lu", kNames[op], count[op]);
        for (int b = 6; b >= 0; b--) printf(" %8lu", special[op][b]);
        if (x87[op]) printf("  x87: %lu", x87[op]);
        printf("\n");
    }
    failures += compareForced(cases, seed + 1);
    mpfr_clears(gDst, gSrc, gTrunc, gRound, gLimit, (mpfr_ptr)0);
    mpfr_free_cache();
    if (failures) return 1;
    if (checksum(kChecksumCases) != kChecksum) {
        printf("wrong checksum");
        if (seed == kSeed && cases >= kChecksumCases) { // only a value that was compared above
            printf(": kChecksum in fpu_arith_cases.h must be 0x%016llxULL",
                   (unsigned long long)checksum(kChecksumCases));
        }
        printf("\n");
        return 1;
    }
    for (int op = kAdd; op <= kMod; op++) {
        if (kHaveX87 && cases >= 100000 && op != kCompare && !x87[op]) {
            printf("no case of %s was compared with x87\n", kNames[op]);
            return 1;
        }
    }
    return 0;
}
