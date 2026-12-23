// Measures the error of the transcendental functions before the final rounding, against GNU MPFR:
//   yac68k_fpu_accuracy_test [CASES]
// fpu_oracle_test compares the rounded results. They hide everything below the last bit, so this test includes
// fpu_functions.cpp with its call of finish() redirected. Built only with -DYAC68K_FPU_ORACLE=ON.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define MPFR_USE_INTMAX_T // mpfr_set_uj_2exp
#include <mpfr.h>

#include "../src/fpu_internal.h"

namespace m68k {
namespace fpu {
namespace detail {
namespace {

bool gCaptured;
bool gSign;
int gExp;
U128 gMantissa;

Extended capture(Context&, Precision, bool sign, int exp, U128 m) {
    gCaptured = true;
    gSign = sign;
    gExp = exp - kBias - 127;
    gMantissa = m;
    return zero(false);
}

} // namespace
} // namespace detail
} // namespace fpu
} // namespace m68k

#define finish capture
#include "../src/fpu_functions.cpp"
#undef finish

#include "fpu_arith_cases.h"

using namespace fpu_cases;

namespace {

const double kLimit = -110; // the logarithm of the error that docs/fpu.md promises

typedef int (*Reference)(mpfr_ptr r, mpfr_srcptr x, mpfr_rnd_t mode);

const struct {
    Op op;
    const char* name;
    m68k::fpu::Extended (*function)(m68k::fpu::Context& c, m68k::fpu::Extended src);
    Reference reference;
} kFunctions[] = {
    {kEtox, "FETOX", m68k::fpu::etox, mpfr_exp},          {kEtoxm1, "FETOXM1", m68k::fpu::etoxm1, mpfr_expm1},
    {kTwotox, "FTWOTOX", m68k::fpu::twotox, mpfr_exp2},   {kTentox, "FTENTOX", m68k::fpu::tentox, mpfr_exp10},
    {kSinh, "FSINH", m68k::fpu::sinh, mpfr_sinh},         {kCosh, "FCOSH", m68k::fpu::cosh, mpfr_cosh},
    {kTanh, "FTANH", m68k::fpu::tanh, mpfr_tanh},         {kLogn, "FLOGN", m68k::fpu::logn, mpfr_log},
    {kLognp1, "FLOGNP1", m68k::fpu::lognp1, mpfr_log1p},  {kLog2, "FLOG2", m68k::fpu::log2, mpfr_log2},
    {kLog10, "FLOG10", m68k::fpu::log10, mpfr_log10},     {kAtanh, "FATANH", m68k::fpu::atanh, mpfr_atanh},
    {kAtan, "FATAN", m68k::fpu::atan, mpfr_atan},         {kAsin, "FASIN", m68k::fpu::asin, mpfr_asin},
    {kAcos, "FACOS", m68k::fpu::acos, mpfr_acos},         {kSin, "FSIN", m68k::fpu::sin, mpfr_sin},
    {kCos, "FCOS", m68k::fpu::cos, mpfr_cos},             {kTan, "FTAN", m68k::fpu::tan, mpfr_tan},
};
const int kCount = (int)(sizeof kFunctions / sizeof kFunctions[0]);

} // namespace

int main(int argc, char** argv) {
    const unsigned long cases = argc > 1 ? strtoul(argv[1], nullptr, 0) : 1000000;
    mpfr_t x, exact, computed, low;
    mpfr_inits2(400, x, exact, computed, low, (mpfr_ptr)0);
    double worst[kCount];
    Extended worstOperand[kCount] = {};
    unsigned long count[kCount] = {};
    for (double& w : worst) w = -1000;
    Generator g(kSeed);
    for (unsigned long i = 0; i < cases;) {
        const Case t = g.next();
        int f = 0;
        while (f < kCount && kFunctions[f].op != t.op) f++;
        if (f == kCount) continue;
        i++;
        m68k::fpu::detail::gCaptured = false;
        m68k::fpu::Context c = {t.rounding, t.precision, 0};
        kFunctions[f].function(c, t.src);
        // Special operands need no calculation; infinity as an operand of FATAN is not measured
        if (!m68k::fpu::detail::gCaptured || (t.src.signExp & 0x7fff) == 0x7fff) continue;
        const int exp = m68k::fpu::detail::gExp;
        const int operandExp = (t.src.signExp & 0x7fff) - 16383 - 63;
        mpfr_set_uj_2exp(x, t.src.mant, operandExp, MPFR_RNDN);
        if (t.src.signExp & 0x8000) mpfr_neg(x, x, MPFR_RNDN);
        kFunctions[f].reference(exact, x, MPFR_RNDN);
        // Outside the range of extended precision any large or small number will do
        if (!mpfr_regular_p(exact) || mpfr_get_exp(exact) > 16384 || mpfr_get_exp(exact) < -16446) continue;
        mpfr_set_uj_2exp(computed, m68k::fpu::detail::gMantissa.hi, exp + 64, MPFR_RNDN);
        mpfr_set_uj_2exp(low, m68k::fpu::detail::gMantissa.lo, exp, MPFR_RNDN);
        mpfr_add(computed, computed, low, MPFR_RNDN);
        if (m68k::fpu::detail::gSign) mpfr_neg(computed, computed, MPFR_RNDN);
        mpfr_reldiff(computed, exact, computed, MPFR_RNDN);
        count[f]++;
        if (mpfr_zero_p(computed)) continue;
        mpfr_abs(computed, computed, MPFR_RNDN);
        mpfr_log2(computed, computed, MPFR_RNDN);
        const double error = mpfr_get_d(computed, MPFR_RNDU);
        if (error > worst[f]) {
            worst[f] = error;
            worstOperand[f] = t.src;
        }
    }
    bool ok = true;
    printf("Largest relative error before the final rounding\n");
    for (int f = 0; f < kCount; f++) {
        printf("%-8s %8lu cases  2^%.1f at %04x %016llx\n", kFunctions[f].name, count[f], worst[f],
               worstOperand[f].signExp, (unsigned long long)worstOperand[f].mant);
        if (count[f] == 0 || worst[f] >= kLimit) ok = false;
    }
    mpfr_clears(x, exact, computed, low, (mpfr_ptr)0);
    mpfr_free_cache();
    printf(ok ? "OK: all below 2^%.0f\n" : "FAILED: the limit is 2^%.0f\n", kLimit);
    return ok ? 0 : 1;
}
