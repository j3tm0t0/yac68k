// Compares src/fpu_arith.cpp with GNU MPFR, which computes with any precision.
//   yac68k_fpu_oracle_test [CASES [SEED]]
// MPFR does the arithmetic; the range, the denormalized numbers and the exceptions of the MC68881 are written here
// from the manual, independently of the code under test. Built only with -DYAC68K_FPU_ORACLE=ON.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MPFR_USE_INTMAX_T // mpfr_set_uj_2exp, mpfr_get_uj, mpfr_get_sj
#include <mpfr.h>
#if MPFR_VERSION_MAJOR < 4
#error MPFR 4 or later is needed
#endif

#include "fpu_arith_cases.h"

using namespace fpu_cases;
using namespace m68k::fpu;

namespace {

mpfr_t gSrc, gTrunc, gRound, gLimit;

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

// The operation itself, rounded by MPFR to the precision of r
int evaluate(Op op, mpfr_t r, mpfr_rnd_t mode) {
    switch (op) {
    default: return mpfr_set(r, gSrc, mode);
    }
}

// The operation in the MC68881's range. bits, minExp, maxExp: precision and exponents of 1.f * 2^exp
void expectRounded(const Case& t, int bits, int minExp, int maxExp, Result& e) {
    const mpfr_rnd_t mode = kModes[t.rounding];
    mpfr_set_prec(gRound, bits);
    int inexact = evaluate(t.op, gRound, mode);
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
    e.x = store(gRound);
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

void expectNan(const Case& t, Result& e) {
    Extended nan = t.src;
    const bool srcSignaling = isNan(t.src) && !(t.src.mant >> 62 & 1);
    if (srcSignaling) e.exc |= 0x40;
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
    default: e.x = nan; break;
    }
}

Result expect(const Case& t) {
    Result e = {{0, 0}, 0, 0};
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
    if (isNan(t.src)) {
        expectNan(t, e);
        return e;
    }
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
    default: break;
    }
    const int p = t.op == kToExtended ? 0 : (int)t.precision;
    expectRounded(t, kBits[p], kMin[p], kMax[p], e);
    return e;
}

void print(const char* name, const Result& r) {
    printf("  %s: x %04x %016llx bits %llx exc %02x\n", name, r.x.signExp, (unsigned long long)r.x.mant,
           (unsigned long long)r.bits, r.exc);
}

bool same(const Result& a, const Result& b) {
    return a.x.signExp == b.x.signExp && a.x.mant == b.x.mant && a.bits == b.bits && a.exc == b.exc;
}

} // namespace

int main(int argc, char** argv) {
    const unsigned long cases = argc > 1 ? strtoul(argv[1], nullptr, 0) : 5000000;
    const uint64_t seed = argc > 2 ? strtoull(argv[2], nullptr, 0) : kSeed;
    mpfr_inits2(64, gSrc, gTrunc, gRound, gLimit, (mpfr_ptr)0);
    static const char* const kNames[] = {"move", "toS", "toD", "toX", "toB", "toW", "toL", "fromS", "fromD", "fromL"};
    unsigned long count[kOps] = {}, special[kOps][8] = {};
    int failures = 0;
    Generator g(seed);
    for (unsigned long i = 0; i < cases; i++) {
        const Case t = g.next();
        const Result r = run(t);
        const Result e = expect(t);
        count[t.op]++;
        for (int b = 0; b < 8; b++) special[t.op][b] += r.exc >> b & 1;
        if (same(r, e)) continue;
        failures++;
        printf("case %lu: %s rounding %d precision %d src %04x %016llx bits %llx\n", i, kNames[t.op], t.rounding,
               t.precision, t.src.signExp, (unsigned long long)t.src.mant, (unsigned long long)t.bits);
        print("got", r);
        print("MPFR", e);
        if (failures == 20) break;
    }
    printf("MPFR %s, %lu cases, %d failures\n", mpfr_get_version(), cases, failures);
    printf("%-6s %9s %8s %8s %8s %8s %8s %8s\n", "", "cases", "SNAN", "OPERR", "OVFL", "UNFL", "DZ", "INEX2");
    for (int op = 0; op < kOps; op++) {
        printf("%-6s %9lu", kNames[op], count[op]);
        for (int b = 6; b >= 1; b--) printf(" %8lu", special[op][b]);
        printf("\n");
    }
    mpfr_clears(gSrc, gTrunc, gRound, gLimit, (mpfr_ptr)0);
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
    return 0;
}
