// What the FPU on the chip of the MC68040 does, written for the tests from the manuals and without src/fpu_040.cpp:
// - UM: M68040 User's Manual (M68040UM/AD Rev. 1), section 9
// - PRM: M68000 Family Programmer's Reference Manual (M68000PM/AD Rev. 1)
// "Choice" marks what the manuals leave open or contradict; the rule is then that of the design in issue #17.
// One choice for all results, conversions and stores: the integer bit of an infinity is 0. PRM 1-19 has "don't care";
// the MC68881 model of the library gives 0 (fpu_arith_test.cpp), so the tests compare it like every other bit.
// The arithmetic is computed here too, exactly in 128 bits, and uses nothing of src/.
#pragma once
#include <stdint.h>

#include "yac68k/detail/fpu_040.h"

namespace model040 {

using m68k::fpu::Extended;
using m68k::fpu::TrapState;

// --- Exact arithmetic

struct U128 {
    uint64_t hi, lo;
};

inline bool less(U128 a, U128 b) { return a.hi < b.hi || (a.hi == b.hi && a.lo < b.lo); }
inline U128 plus(U128 a, U128 b) {
    U128 r = {a.hi + b.hi, a.lo + b.lo};
    if (r.lo < a.lo) r.hi++;
    return r;
}
inline U128 minus(U128 a, U128 b) {
    U128 r = {a.hi - b.hi, a.lo - b.lo};
    if (a.lo < b.lo) r.hi--;
    return r;
}
inline U128 left1(U128 a) { return U128{a.hi << 1 | a.lo >> 63, a.lo << 1}; }
// To the right; what falls out is collected in the lowest bit
inline U128 rightSticky(U128 a, int n) {
    for (; n > 0 && (a.hi || a.lo > 1); n--) a = U128{a.hi >> 1, a.hi << 63 | a.lo >> 1 | (a.lo & 1)};
    return a;
}
inline U128 product(uint64_t a, uint64_t b) {
    U128 r = {0, 0};
    for (int i = 63; i >= 0; i--) {
        r = left1(r);
        if (a >> i & 1) r = plus(r, U128{0, b});
    }
    return r;
}

// m * 2^(exp - $3FFF - 127), bit 127 of m set. The lowest bit of m also stands for everything below it.
struct Exact {
    bool sign;
    int exp;
    U128 m;
};

inline Exact normalized(bool sign, int exp, U128 m) {
    while (!(m.hi >> 63)) {
        m = left1(m);
        exp--;
    }
    return Exact{sign, exp, m};
}

inline int expOf(Extended x) { return x.signExp & 0x7fff; }
inline bool signOf(Extended x) { return (x.signExp & 0x8000) != 0; }
inline Exact exactly(Extended x) { return Exact{signOf(x), expOf(x), U128{x.mant, 0}}; }

// a + b, not zero
inline Exact exactSum(Exact a, Exact b) {
    if (a.exp < b.exp || (a.exp == b.exp && less(a.m, b.m))) {
        const Exact t = a;
        a = b;
        b = t;
    }
    b.m = rightSticky(b.m, a.exp - b.exp);
    if (a.sign != b.sign) return normalized(a.sign, a.exp, minus(a.m, b.m));
    U128 m = plus(a.m, b.m);
    if (less(m, a.m)) { // carry
        m = rightSticky(m, 1);
        m.hi |= (uint64_t)1 << 63;
        a.exp++;
    }
    return Exact{a.sign, a.exp, m};
}

inline Exact exactProduct(Extended a, Extended b) {
    // 1.f * 1.f is in [1, 4), so the point is one bit further to the right
    return normalized(signOf(a) != signOf(b), expOf(a) + expOf(b) - 0x3fff + 1, product(a.mant, b.mant));
}

inline Exact exactQuotient(Extended a, Extended b) {
    U128 rest = {0, a.mant}, q = {0, 0};
    const U128 divisor = {0, b.mant};
    for (int i = 0; i < 128; i++) { // from the integer bit downwards
        q = left1(q);
        if (!less(rest, divisor)) {
            rest = minus(rest, divisor);
            q.lo |= 1;
        }
        rest = left1(rest);
    }
    Exact r = normalized(signOf(a) != signOf(b), expOf(a) - expOf(b) + 0x3fff, q);
    if (rest.lo | rest.hi) r.m.lo |= 1;
    return r;
}

inline Exact exactRoot(Extended a) {
    const int e = expOf(a) - 0x3fff;
    const bool odd = (e & 1) != 0;
    // Two bits of the radicand for each bit of the root
    U128 radicand = odd ? U128{a.mant, 0} : U128{a.mant >> 1, a.mant << 63};
    U128 rest = {0, 0}, root = {0, 0};
    const int kBits = 100;
    for (int i = 0; i < kBits; i++) {
        for (int j = 0; j < 2; j++) {
            rest = left1(rest);
            rest.lo |= radicand.hi >> 63;
            radicand = left1(radicand);
        }
        U128 trial = left1(left1(root));
        trial.lo |= 1;
        root = left1(root);
        if (!less(rest, trial)) {
            rest = minus(rest, trial);
            root.lo |= 1;
        }
    }
    Exact r = {false, (e - (odd ? 1 : 0)) / 2 + 0x3fff, root};
    for (int i = kBits; i < 128; i++) r.m = left1(r.m);
    if (rest.lo | rest.hi) r.m.lo |= 1;
    return r;
}

// --- Rounding (UM 9-13 to 9-16)

enum { kRn, kRz, kRm, kRp };
enum : uint8_t { kBsun = 0x80, kSnan = 0x40, kOperr = 0x20, kOvfl = 0x10, kUnfl = 0x08, kDz = 0x04, kInex2 = 0x02 };

struct Format {
    int bits, min, max; // of the mantissa; biased exponents of normalized numbers
};
const Format kExtendedFormat = {64, 0, 0x7ffe};
const Format kSingleFormat = {24, 0x3fff - 126, 0x3fff + 127};
const Format kDoubleFormat = {53, 0x3fff - 1022, 0x3fff + 1023};
// FSGLMUL, FSGLDIV: "the result mantissa is rounded to single precision, and the result exponent is rounded to
// extended precision" (PRM 5-112). Choice: a denormalized result has 64 bits, as in the MC68881 model
const Format kSingleMantissa = {24, 0, 0x7ffe};

inline bool roundsUp(bool odd, bool guard, bool rest, bool sign, int mode) {
    if (mode == kRn) return guard && (rest || odd);
    return (guard || rest) && mode == (sign ? kRm : kRp);
}

struct Rounded {
    Extended x;     // the result; not normalized after UNFL
    uint8_t exc;    // OVFL, UNFL, INEX2
    Extended whole; // rounded, but before the range check: exponent modulo 2^15
};

inline Rounded roundTo(Exact e, Format f, int mode) {
    Rounded r = {{0, 0}, 0, {0, 0}};
    if (e.exp < f.min) { // checked before rounding (UM 9-33)
        r.exc |= kUnfl;
        if (f.bits == 24 && f.min == 0) f.bits = 64;
        e.m = rightSticky(e.m, f.min - e.exp);
        e.exp = f.min;
    }
    const uint64_t unit = (uint64_t)1 << (64 - f.bits), below = unit - 1;
    const bool guard = unit > 1 ? (e.m.hi & unit >> 1) != 0 : e.m.lo >> 63 != 0;
    const bool rest = unit > 1 ? (e.m.hi & below >> 1) || e.m.lo : e.m.lo << 1 != 0;
    uint64_t m = e.m.hi & ~below;
    if (guard || rest) r.exc |= kInex2;
    if (roundsUp((m & unit) != 0, guard, rest, e.sign, mode)) {
        m += unit;
        if (!m) {
            m = (uint64_t)1 << 63;
            e.exp++;
        }
    }
    const uint16_t sign = e.sign ? 0x8000 : 0;
    r.x = r.whole = Extended{(uint16_t)(sign | (e.exp & 0x7fff)), m};
    if (e.exp > f.max) { // UM Table 9-12
        r.exc |= kOvfl;
        const bool infinite = mode == kRn || mode == (e.sign ? kRm : kRp);
        r.x.signExp = (uint16_t)(sign | (infinite ? 0x7fff : f.max));
        // OVFL always traps, so this number or infinity never gets to a register, only to memory (FMOVE)
        r.x.mant = infinite ? 0 : ~below;
    }
    return r;
}

// --- Data types (UM 9-43)

inline uint8_t tagOf(Extended x) {
    using namespace m68k::fpu;
    if (expOf(x) == 0x7fff) return x.mant << 1 ? kTagNan : kTagInfinity; // the integer bit does not matter (PRM 1-19)
    if (x.mant >> 63) return kTagNormalized;
    // Choice: a mantissa of zero with another exponent than 0 is unnormalized
    return x.signExp << 1 & 0xffff || x.mant ? kTagDenormalized : kTagZero;
}
inline bool isSignaling(Extended x) { return tagOf(x) == m68k::fpu::kTagNan && !(x.mant >> 62 & 1); }
inline Extended quiet(Extended x) { return Extended{x.signExp, x.mant | (uint64_t)1 << 62}; }

enum { kL, kS, kX, kP, kW, kD, kB, kPd }; // formats in bits 12-10 (PRM 5-27)

inline Extended fromInteger(int32_t v) {
    if (!v) return Extended{0, 0};
    const uint64_t m = v < 0 ? 0 - (uint64_t)(int64_t)v : (uint64_t)v;
    const Exact e = normalized(v < 0, 0x3fff + 63, U128{m, 0});
    return Extended{(uint16_t)((v < 0 ? 0x8000 : 0) | e.exp), e.m.hi};
}

// The operand in memory in extended precision. A denormalized one as in UM Figure 9-9
inline Extended fromMemory(int format, const uint32_t d[3], uint8_t& tag) {
    using namespace m68k::fpu;
    Extended x = {0, 0};
    switch (format) {
    case kL: x = fromInteger((int32_t)d[0]); break;
    case kW: x = fromInteger((int16_t)(d[0] >> 16)); break;
    case kB: x = fromInteger((int8_t)(d[0] >> 24)); break;
    case kX: x = Extended{(uint16_t)(d[0] >> 16), (uint64_t)d[1] << 32 | d[2]}; break;
    default: {
        const bool single = format == kS;
        const int exp = single ? d[0] >> 23 & 0xff : d[0] >> 20 & 0x7ff, last = single ? 0xff : 0x7ff;
        // The fraction from bit 62 down
        const uint64_t fraction = single ? (uint64_t)(d[0] & 0x7fffff) << 40
                                         : ((uint64_t)(d[0] & 0xfffff) << 32 | d[1]) << 11;
        const uint16_t sign = (uint16_t)(d[0] >> 16 & 0x8000);
        x = Extended{sign, fraction};
        if (exp == last) {
            x.signExp = (uint16_t)(sign | 0x7fff);
            if (fraction) x.mant |= (uint64_t)1 << 63;
        } else if (exp) {
            x = Extended{(uint16_t)(sign | (exp - (single ? 127 : 1023) + 0x3fff)), fraction | (uint64_t)1 << 63};
        } else if (fraction) {
            tag = kTagShortDenormalized;
            return x;
        }
        break;
    }
    }
    tag = tagOf(x);
    return x;
}

// --- Instructions

enum Operation { kNone, kMove, kSqrt, kAbs, kNeg, kDiv, kAdd, kMul, kSglDiv, kSglMul, kSub, kCmp, kTst };
enum Hardware { kIllegalCode, kSoftware, kSoftwareDyadic, kInHardware };

struct Opmode {
    int code;
    const char* name;
    Hardware where;
    Operation op;
    int precision; // -1: that of FPCR; else kSingle or kDouble
};

// Every instruction (PRM section 5, the field "Opmode" of each), and where it is executed: PRM Table 5-1 and UM Table
// 9-10. Choice: FSGLMUL and FSGLDIV in hardware. All other codes are illegal (UM 9-20).
const Opmode kOpmodes[] = {
    {0x00, "FMOVE", kInHardware, kMove, -1},     {0x01, "FINT", kSoftware, kNone, -1},
    {0x02, "FSINH", kSoftware, kNone, -1},       {0x03, "FINTRZ", kSoftware, kNone, -1},
    {0x04, "FSQRT", kInHardware, kSqrt, -1},     {0x06, "FLOGNP1", kSoftware, kNone, -1},
    {0x08, "FETOXM1", kSoftware, kNone, -1},     {0x09, "FTANH", kSoftware, kNone, -1},
    {0x0a, "FATAN", kSoftware, kNone, -1},       {0x0c, "FASIN", kSoftware, kNone, -1},
    {0x0d, "FATANH", kSoftware, kNone, -1},      {0x0e, "FSIN", kSoftware, kNone, -1},
    {0x0f, "FTAN", kSoftware, kNone, -1},        {0x10, "FETOX", kSoftware, kNone, -1},
    {0x11, "FTWOTOX", kSoftware, kNone, -1},     {0x12, "FTENTOX", kSoftware, kNone, -1},
    {0x14, "FLOGN", kSoftware, kNone, -1},       {0x15, "FLOG10", kSoftware, kNone, -1},
    {0x16, "FLOG2", kSoftware, kNone, -1},       {0x18, "FABS", kInHardware, kAbs, -1},
    {0x19, "FCOSH", kSoftware, kNone, -1},       {0x1a, "FNEG", kInHardware, kNeg, -1},
    {0x1c, "FACOS", kSoftware, kNone, -1},       {0x1d, "FCOS", kSoftware, kNone, -1},
    {0x1e, "FGETEXP", kSoftware, kNone, -1},     {0x1f, "FGETMAN", kSoftware, kNone, -1},
    {0x20, "FDIV", kInHardware, kDiv, -1},       {0x21, "FMOD", kSoftwareDyadic, kNone, -1},
    {0x22, "FADD", kInHardware, kAdd, -1},       {0x23, "FMUL", kInHardware, kMul, -1},
    {0x24, "FSGLDIV", kInHardware, kSglDiv, -1}, {0x25, "FREM", kSoftwareDyadic, kNone, -1},
    {0x26, "FSCALE", kSoftwareDyadic, kNone, -1}, {0x27, "FSGLMUL", kInHardware, kSglMul, -1},
    {0x28, "FSUB", kInHardware, kSub, -1},
    {0x30, "FSINCOS", kSoftware, kNone, -1},     {0x31, "FSINCOS", kSoftware, kNone, -1},
    {0x32, "FSINCOS", kSoftware, kNone, -1},     {0x33, "FSINCOS", kSoftware, kNone, -1},
    {0x34, "FSINCOS", kSoftware, kNone, -1},     {0x35, "FSINCOS", kSoftware, kNone, -1},
    {0x36, "FSINCOS", kSoftware, kNone, -1},     {0x37, "FSINCOS", kSoftware, kNone, -1},
    {0x38, "FCMP", kInHardware, kCmp, -1},       {0x3a, "FTST", kInHardware, kTst, -1},
    {0x40, "FSMOVE", kInHardware, kMove, m68k::fpu::kSingle}, {0x41, "FSSQRT", kInHardware, kSqrt, m68k::fpu::kSingle},
    {0x44, "FDMOVE", kInHardware, kMove, m68k::fpu::kDouble}, {0x45, "FDSQRT", kInHardware, kSqrt, m68k::fpu::kDouble},
    {0x58, "FSABS", kInHardware, kAbs, m68k::fpu::kSingle},   {0x5a, "FSNEG", kInHardware, kNeg, m68k::fpu::kSingle},
    {0x5c, "FDABS", kInHardware, kAbs, m68k::fpu::kDouble},   {0x5e, "FDNEG", kInHardware, kNeg, m68k::fpu::kDouble},
    {0x60, "FSDIV", kInHardware, kDiv, m68k::fpu::kSingle},   {0x62, "FSADD", kInHardware, kAdd, m68k::fpu::kSingle},
    {0x63, "FSMUL", kInHardware, kMul, m68k::fpu::kSingle},   {0x64, "FDDIV", kInHardware, kDiv, m68k::fpu::kDouble},
    {0x66, "FDADD", kInHardware, kAdd, m68k::fpu::kDouble},   {0x67, "FDMUL", kInHardware, kMul, m68k::fpu::kDouble},
    {0x68, "FSSUB", kInHardware, kSub, m68k::fpu::kSingle},   {0x6c, "FDSUB", kInHardware, kSub, m68k::fpu::kDouble},
};

inline Opmode opmode(int code) {
    for (const Opmode& o : kOpmodes) {
        if (o.code == code) return o;
    }
    return Opmode{code, "illegal", kIllegalCode, kNone, -1};
}

inline bool isDyadic(Operation op) { return op >= kDiv && op <= kCmp; }
// FADD, FSUB, FMUL, FDIV, FSQRT end in the write-back unit (UM 9-42). Choice: FSGLMUL and FSGLDIV as well
inline bool isWriteBack(Operation op) { return op == kSqrt || (op >= kDiv && op <= kSub); }

inline uint16_t commandForConversion(uint16_t word) { // CMDREG1B (UM 9-42): FSQRT, but not offset $04 of FMOVECR
    const bool root = (word & 0xa07f) == 0x04 && word >> 10 != 0x17;
    return (uint16_t)(word | (root ? 1 : 0));
}
inline uint16_t commandForWriteBack(uint16_t word) { // CMDREG3B (UM Figure 9-11)
    const uint16_t w = commandForConversion(word);
    return (uint16_t)((w & 0x03c3) | (w >> 1 & 0x1c) | (w & 4) << 3);
}

// --- State

struct State {
    Extended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    bool used;
    int pending;
    m68k::fpu::FrameKind frame; // of a trap, else kFrameNull
    TrapState trap;
    bool packed; // the fields that are undefined for a packed source are not compared

    m68k::fpu::FrameKind frameKind() const {
        return frame != m68k::fpu::kFrameNull ? frame : used ? m68k::fpu::kFrameIdle : m68k::fpu::kFrameNull;
    }
    void frameSaved() {
        frame = m68k::fpu::kFrameNull;
        pending = 0;
    }
};

inline State resetState() {
    State s = State();
    for (Extended& x : s.fp) x = Extended{0x7fff, ~(uint64_t)0}; // UM 9-3
    return s;
}

struct Outcome {
    int vector;
    bool stores;
    uint32_t data[3];
};

inline int vectorOf(uint8_t exc) { // the order of UM 9-24 and the numbers of Table 9-9
    return exc & kBsun ? 48 : exc & kSnan ? 54 : exc & kOperr ? 52 : exc & kOvfl ? 53 : exc & kUnfl ? 51
         : exc & kDz ? 50 : exc & kInex2 ? 49 : 0;
}

inline uint32_t accrued(uint8_t exc) { // UM 9-6, and for BSUN PRM 5-23
    return (exc & (kBsun | kSnan | kOperr) ? 0x80 : 0) | (exc & kOvfl ? 0x40 : 0) |
           ((exc & kUnfl) && (exc & kInex2) ? 0x20 : 0) | (exc & kDz ? 0x10 : 0) | (exc & (kInex2 | kOvfl) ? 8 : 0);
}

inline uint32_t codesOf(Extended x) { // UM Table 9-7
    const uint32_t n = signOf(x) ? 8 : 0;
    switch (tagOf(x)) {
    case m68k::fpu::kTagNan: return n | 1;
    case m68k::fpu::kTagInfinity: return n | 2;
    case m68k::fpu::kTagZero: return n | 4;
    default: return n;
    }
}

inline void trapWith(State& s, m68k::fpu::FrameKind kind, int vector, bool post) {
    s.frame = kind;
    s.pending = vector;
    s.trap.e1 = !s.trap.e3;
    s.trap.t = post;
    s.trap.fpiarcu = s.fpiar; // choice: UM 9-42 only has "the instruction address register" of the unit
}

// The result of an operation with operands that the hardware supports
struct Result {
    Extended x;
    uint8_t exc;
    int codes;   // of FCMP and FTST; -1 if x is the result
    bool finite; // e is valid
    Exact e;
    Extended whole; // Rounded::whole
};

inline Result calculate(const Opmode& o, Extended dst, Extended src, int precision, int mode) {
    using namespace m68k::fpu;
    Result r = {{0, 0}, 0, -1, false, {false, 0, {0, 0}}, {0, 0}};
    const bool dyadic = isDyadic(o.op);
    const uint8_t st = tagOf(src), dt = dyadic ? tagOf(dst) : (uint8_t)kTagNormalized;
    const bool cmp = o.op == kCmp;
    if (st == kTagNan || dt == kTagNan) {
        // Choice: of two NANs the one in the destination, and no rounding, as in the MC68881 model
        if (isSignaling(src) || (dyadic && isSignaling(dst))) r.exc = kSnan;
        r.x = quiet(dt == kTagNan ? dst : src);
        if (cmp || o.op == kTst) r.codes = (int)codesOf(r.x);
        return r;
    }
    const bool sign = signOf(src) != (dyadic && signOf(dst));
    const Extended infinity = {(uint16_t)(sign ? 0xffff : 0x7fff), 0}, zero = {(uint16_t)(sign ? 0x8000 : 0), 0};
    const bool si = st == kTagInfinity, sz = st == kTagZero, di = dt == kTagInfinity, dz = dt == kTagZero;
    bool invalid = false;
    if (o.op == kSub) src.signExp ^= 0x8000;
    if (o.op == kAbs) src.signExp &= 0x7fff;
    if (o.op == kNeg) src.signExp ^= 0x8000;
    switch (o.op) {
    case kTst: r.codes = (int)codesOf(src); return r;
    case kCmp: { // PRM 5-25: never the I bit
        const bool ds = signOf(dst), ss = signOf(src);
        int order; // of the magnitudes
        if (di || si) order = (di ? 1 : 0) - (si ? 1 : 0);
        else if (dz || sz) order = (dz ? 0 : 1) - (sz ? 0 : 1);
        else if (expOf(dst) != expOf(src)) order = expOf(dst) < expOf(src) ? -1 : 1;
        else order = dst.mant < src.mant ? -1 : dst.mant > src.mant ? 1 : 0;
        if (dz && sz) r.codes = 4 | (ds ? 8 : 0);
        else if (ds != ss) r.codes = ds ? 8 : 0;
        else if (order == 0) r.codes = 4 | (ds ? 8 : 0);
        else r.codes = (order < 0) != ds ? 8 : 0;
        return r;
    }
    case kMove:
    case kAbs:
    case kNeg:
        r.x = si ? Extended{(uint16_t)(src.signExp | 0x7fff), 0} : src;
        if (si || sz) return r;
        r.e = exactly(src);
        break;
    case kSqrt: // PRM 5-128. UM Table 9-11 has "+-inf" as an operand error. Choice: only -inf, as the PRM
        invalid = signOf(src) && !sz;
        r.x = si ? Extended{0x7fff, 0} : src;
        if (invalid) break;
        if (si || sz) return r;
        r.e = exactRoot(src);
        break;
    case kAdd:
    case kSub: // PRM 5-11, 5-132
        invalid = di && si && signOf(dst) != signOf(src);
        if (invalid) break;
        if (di || si) {
            r.x = Extended{(uint16_t)((di ? dst : src).signExp | 0x7fff), 0};
            return r;
        }
        if ((dz && sz) || (dst.mant == src.mant && (dst.signExp ^ src.signExp) == 0x8000)) {
            const bool negative = signOf(dst) == signOf(src) ? signOf(dst) : mode == kRm;
            r.x = Extended{(uint16_t)(negative ? 0x8000 : 0), 0};
            return r;
        }
        r.e = dz ? exactly(src) : sz ? exactly(dst) : exactSum(exactly(dst), exactly(src));
        break;
    case kMul:
    case kSglMul: // PRM 5-94, 5-115
        invalid = (di && sz) || (dz && si);
        if (invalid) break;
        r.x = di || si ? infinity : zero;
        if (di || si || dz || sz) return r;
        if (o.op == kSglMul) {
            src.mant &= ~(uint64_t)0 << 40;
            dst.mant &= ~(uint64_t)0 << 40;
        }
        r.e = exactProduct(dst, src);
        break;
    default: // kDiv, kSglDiv: PRM 5-36, 5-112
        invalid = (di && si) || (dz && sz);
        if (invalid) break;
        r.x = di || sz ? infinity : zero;
        if (sz && !di) r.exc = kDz;
        if (di || si || dz || sz) return r;
        if (o.op == kSglDiv) {
            src.mant &= ~(uint64_t)0 << 40;
            dst.mant &= ~(uint64_t)0 << 40;
        }
        r.e = exactQuotient(dst, src);
        break;
    }
    if (invalid) { // UM 9-29
        r.x = Extended{0x7fff, ~(uint64_t)0};
        r.exc = kOperr;
        return r;
    }
    r.finite = true;
    const int p = o.precision >= 0 ? o.precision : precision;
    const Format f = o.op == kSglMul || o.op == kSglDiv ? kSingleMantissa
                   : p == kSingle ? kSingleFormat : p == kDouble ? kDoubleFormat : kExtendedFormat;
    const Rounded rounded = roundTo(r.e, f, mode);
    r.x = rounded.x;
    r.exc = rounded.exc;
    r.whole = rounded.whole;
    return r;
}

// Opclasses 0 and 2, for a word that is not illegal
inline int operate(State& s, uint16_t word, uint32_t address, const uint32_t data[3]) {
    using namespace m68k::fpu;
    const bool memory = (word & 0x4000) != 0;
    const int field = word >> 10 & 7, n = word >> 7 & 7;
    const bool constant = memory && field == 7; // FMOVECR
    const bool packed = memory && field == kP;
    const Opmode o = constant ? Opmode{0, "FMOVECR", kSoftware, kNone, -1} : opmode(word & 0x7f);
    s.used = true;
    s.fpiar = address;
    s.fpsr &= ~0xff00u; // choice: EXC is cleared by every instruction of this kind
    s.frameSaved();
    s.trap = TrapState();
    s.packed = packed;
    s.trap.cmdreg1b = commandForConversion(word);
    const bool dyadic = o.where == kSoftwareDyadic || isDyadic(o.op);
    Extended src = {0, 0};
    uint8_t tag = 0;
    if (packed) {
        s.trap.etemp.mant = (uint64_t)data[1] << 32 | data[2];
        s.trap.fptemp.mant = data[0];
    } else if (!constant) {
        src = memory ? fromMemory(field, data, tag) : s.fp[field];
        if (!memory) tag = tagOf(src);
        s.trap.etemp = src;
        s.trap.stag = tag;
        if (dyadic) s.trap.fptemp = s.fp[n];
    }
    if (dyadic) s.trap.dtag = tagOf(s.fp[n]);
    if (o.where != kInHardware) {
        trapWith(s, kFrameUnimplemented, 0, false);
        s.trap.e1 = packed; // choice: UM 9-42, not Table 9-16 ("always 1")
        return 11;
    }
    if (packed || tag >= kTagDenormalized || (dyadic && tagOf(s.fp[n]) == kTagDenormalized)) { // UM 9-22
        trapWith(s, kFrameBusy, 55, false);
        return 0;
    }
    const Result r = calculate(o, s.fp[n], src, s.fpcr >> 6 & 3, s.fpcr >> 4 & 3);
    s.fpsr |= (uint32_t)r.exc << 8 | accrued(r.exc);
    // OVFL and UNFL always trap (UM 9-31, 9-34)
    const int vector = vectorOf((uint8_t)(r.exc & (s.fpcr >> 8 | kOvfl | kUnfl)));
    // Only an inexact result is stored together with an exception (UM 9-37)
    if ((vector == 0 || vector == 49) && r.codes < 0) s.fp[n] = r.x;
    // "at the end of all arithmetic instructions" (UM 9-4), so also of one whose result an enabled SNAN, OPERR or DZ
    // keeps out of the register. Choice: not with OVFL and UNFL, where the handler makes the result (UM 9-31, 9-34)
    if (vector != 53 && vector != 51) {
        s.fpsr = (s.fpsr & 0x00ffffff) | (r.codes < 0 ? codesOf(r.x) : (uint32_t)r.codes) << 24;
    }
    if (!vector) return 0;
    if (vector != 53 && vector != 51 && vector != 49) {
        trapWith(s, kFrameUnimplemented, vector, false);
        return 0;
    }
    // UM Table 9-16: rounded for OVFL, otherwise not
    const uint16_t sign = r.e.sign ? 0x8000 : 0;
    const Extended intermediate = vector == 53 ? r.whole
                                               : Extended{(uint16_t)(sign | (r.e.exp & 0x7fff)), r.e.m.hi};
    if (isWriteBack(o.op)) {
        s.trap.cmdreg1b = 0; // choice, as Table 9-16 does not name it
        s.trap.cmdreg3b = commandForWriteBack(word);
        s.trap.e3 = true;
        s.trap.wbtemp = intermediate;
        if (vector != 53) {
            // Choice: the true bit; UM 9-46 has "1 for underflow", also where the exponent is still positive
            s.trap.wbte15 = r.e.exp < 0;
            s.trap.guard = r.e.m.lo >> 63 != 0;
            s.trap.round = (r.e.m.lo >> 62 & 1) != 0;
            s.trap.sticky = r.e.m.lo << 2 != 0;
        }
        trapWith(s, kFrameBusy, vector, false);
    } else {
        s.trap.fptemp = intermediate;
        trapWith(s, kFrameUnimplemented, vector, false);
    }
    return 0;
}

// Opclass 3: FMOVE to memory or a data register
inline Outcome store(State& s, uint16_t word, uint32_t address) {
    using namespace m68k::fpu;
    Outcome out = {0, true, {0, 0, 0}};
    const int format = word >> 10 & 7, mode = s.fpcr >> 4 & 3;
    const Extended x = s.fp[word >> 7 & 7];
    const uint8_t tag = tagOf(x);
    s.used = true;
    s.fpiar = address;
    s.fpsr &= ~0xff00u;
    s.frameSaved();
    s.trap = TrapState();
    s.packed = false;
    s.trap.cmdreg1b = word;
    s.trap.etemp = x;
    s.trap.stag = tag;
    if (format == kP || format == kPd || tag == kTagDenormalized) {
        trapWith(s, kFrameBusy, 55, true);
        out.vector = 55;
        out.stores = false;
        return out;
    }
    uint8_t exc = isSignaling(x) ? kSnan : 0;
    const bool integer = format == kL || format == kW || format == kB;
    const uint32_t sign = signOf(x) ? 0x80000000 : 0;
    Extended intermediate = x; // what is not rounded is the operand itself
    if (integer) {
        const int bits = format == kL ? 32 : format == kW ? 16 : 8;
        const uint64_t largest = (uint64_t)1 << (bits - 1);
        uint64_t whole = 0;
        const int e = expOf(x) - 0x3fff;
        if (tag == kTagNan) {
            if (!exc) exc = kOperr;
        } else if (tag == kTagInfinity || e >= 63) {
            exc = kOperr;
        } else if (tag != kTagZero) {
            const U128 v = rightSticky(U128{x.mant, 0}, 63 - e);
            whole = v.hi;
            if (v.lo) exc |= kInex2;
            if (roundsUp((whole & 1) != 0, v.lo >> 63 != 0, v.lo << 1 != 0, sign != 0, mode)) whole++;
            // Also the largest negative integer itself (UM 9-30). Choice: after rounding, and OPERR is set
            if (whole >= largest) exc |= kOperr;
        }
        out.data[0] = (uint32_t)(sign ? 0 - whole : whole) << (32 - bits);
    } else if (format == kX) {
        out.data[0] = (uint32_t)x.signExp << 16;
        const uint64_t m = tag == kTagNan ? quiet(x).mant : tag == kTagInfinity ? 0 : x.mant;
        out.data[1] = (uint32_t)(m >> 32);
        out.data[2] = (uint32_t)m;
    } else {
        const bool single = format == kS;
        const Format f = single ? kSingleFormat : kDoubleFormat;
        uint32_t exp = 0;
        uint64_t m = 0;
        if (tag == kTagNan || tag == kTagInfinity) {
            exp = single ? 0xff : 0x7ff;
            m = tag == kTagNan ? quiet(x).mant : 0; // the rest is cut off (UM 9-27)
        } else if (tag != kTagZero) {
            const Rounded r = roundTo(exactly(x), f, mode);
            exc |= r.exc;
            // Choice: after OVFL and UNFL, where the UM has "an undefined result", the value of the MC68881
            exp = expOf(r.x) == 0x7fff ? (single ? 0xff : 0x7ff)
                : r.x.mant >> 63 ? (uint32_t)(expOf(r.x) - f.min + 1) : 0;
            m = r.x.mant;
            if (exc & kOvfl) intermediate = r.whole;
        }
        m = m << 1; // without the integer bit
        if (single) {
            out.data[0] = sign | exp << 23 | (uint32_t)(m >> 41);
        } else {
            out.data[0] = sign | exp << 20 | (uint32_t)(m >> 44);
            out.data[1] = (uint32_t)(m >> 12);
        }
    }
    s.fpsr |= (uint32_t)exc << 8 | accrued(exc);
    // UM 9-27, 9-30, 9-31, 9-34
    const int always = kOvfl | kUnfl | (integer ? kSnan | kOperr : 0);
    out.vector = vectorOf((uint8_t)(exc & (s.fpcr >> 8 | (uint32_t)always)));
    // Choice: "not written" in the design, for the cases where the handler writes the integer
    out.stores = !(integer && (exc & (kSnan | kOperr)));
    if (out.vector) {
        if (out.vector == 53 || out.vector == 51 || out.vector == 49) s.trap.fptemp = intermediate;
        trapWith(s, kFrameUnimplemented, out.vector, true);
    }
    return out;
}

// FMOVE and FMOVEM of control registers (PRM 5-85, 5-90; UM 9-3 for FPCR)
inline void moveControl(State& s, uint16_t word, uint32_t* data) {
    const int list = word >> 10 & 7 ? word >> 10 & 7 : 1;
    const bool in = !(word & 0x2000);
    s.used = true;
    if (in) s.frameSaved(); // choice: an UNIMP frame belongs to the last instruction (UM 9-39)
    if (list & 4) {
        if (in) s.fpcr = *data & 0xfff0; else *data = s.fpcr;
        data++;
    }
    if (list & 2) {
        if (in) s.fpsr = *data & 0x0ffffff8; else *data = s.fpsr;
        data++;
    }
    if (list & 1) {
        if (in) s.fpiar = *data; else *data = s.fpiar;
    }
}

// FBcc and the others (UM Table 9-8). Returns 48 or 0
inline int conditional(State& s, int predicate, bool& result) {
    using namespace m68k::fpu;
    const uint32_t codes = s.fpsr >> 24;
    const bool n = (codes & 8) != 0, z = (codes & 4) != 0, nan = (codes & 1) != 0;
    // An unimplemented instruction whose frame was not saved (choice)
    s.frameSaved();
    if ((predicate & 16) && nan) {
        s.fpsr |= 0x8080; // PRM 5-23
        if (s.fpcr & 0x8000) {
            s.trap = TrapState();
            s.packed = false;
            trapWith(s, kFrameUnimplemented, 48, false);
            return 48;
        }
    }
    switch (predicate & 15) {
    case 0: result = false; break;             // F
    case 1: result = z; break;                 // EQ
    case 2: result = !(nan || z || n); break;  // OGT
    case 3: result = z || !(nan || n); break;  // OGE
    case 4: result = n && !(nan || z); break;  // OLT
    case 5: result = z || (n && !nan); break;  // OLE
    case 6: result = !(nan || z); break;       // OGL
    case 7: result = !nan; break;              // OR
    case 8: result = nan; break;               // UN
    case 9: result = nan || z; break;          // UEQ
    case 10: result = nan || !(n || z); break; // UGT
    case 11: result = nan || z || !n; break;   // UGE
    case 12: result = nan || (n && !z); break; // ULT
    case 13: result = nan || z || n; break;    // ULE
    case 14: result = !z; break;               // NE
    default: result = true; break;             // T
    }
    return 0;
}

// --- State frames (UM Figure 9-10, whose offsets divided by 4 are the indexes here)

struct Frame {
    int length; // long words
    uint32_t w[25];
};

// Offset and mask of the named fields, all others are reserved. UNIMP
const uint32_t kUnimplementedMask[13] = {
    0xffff0000, 0x07ff0000, 0, 0xe7800000, 0xffff0000, 0xe0100000, 0x06100000, // to T
    0xffff0000, 0xffffffff, 0xffffffff, 0xffff0000, 0xffffffff, 0xffffffff,    // FPTEMP, ETEMP
};
const uint32_t kBusyMask[25] = {
    0xffff0000, 0, 0xfe000000, 0, 0, 0, 0xffff0000, 0xffffffff, 0xffffffff, // to WBTEMP
    0, 0xffffffff, 0, 0,                                                    // FPIARCU
    0x07ff0000, 0, 0xe7800000, 0xffff0000, 0xe0100000, 0x06100000,          // as UNIMP
    0xffff0000, 0xffffffff, 0xffffffff, 0xffff0000, 0xffffffff, 0xffffffff,
};

// The length for a format word, 0 for a format error (UM 9-39; choice: every size byte with version 0)
inline int lengthOf(uint32_t format) {
    return format < 0x100 || format == 0x4100 ? 1 : format == 0x4130 ? 13 : format == 0x4160 ? 25 : 0;
}

inline Frame frameOf(const State& s) {
    using namespace m68k::fpu;
    Frame f = Frame();
    f.length = 1;
    const FrameKind kind = s.frameKind();
    if (kind == kFrameNull) return f;
    f.w[0] = 0x41000000;
    if (kind == kFrameIdle) return f;
    const TrapState& t = s.trap;
    const bool busy = kind == kFrameBusy;
    f.length = busy ? 25 : 13;
    f.w[0] = busy ? 0x41600000 : 0x41300000;
    if (busy) {
        f.w[2] = (uint32_t)t.cuSavepc << 25;
        f.w[6] = (uint32_t)t.wbtemp.signExp << 16;
        f.w[7] = (uint32_t)(t.wbtemp.mant >> 32);
        f.w[8] = (uint32_t)t.wbtemp.mant;
        f.w[10] = t.fpiarcu;
    }
    uint32_t* w = busy ? f.w + 12 : f.w; // $34 is $04 of the short frame, and so on
    w[1] = (uint32_t)t.cmdreg3b << 16;
    w[3] = (uint32_t)t.stag << 29 | (uint32_t)t.wbtm66 << 26 | (uint32_t)t.guard << 25 | (uint32_t)t.round << 24 |
           (uint32_t)t.sticky << 23;
    w[4] = (uint32_t)t.cmdreg1b << 16;
    w[5] = (uint32_t)t.dtag << 29 | (uint32_t)t.wbte15 << 20;
    w[6] = (uint32_t)t.e1 << 26 | (uint32_t)t.e3 << 25 | (uint32_t)t.t << 20;
    w[7] = (uint32_t)t.fptemp.signExp << 16;
    w[8] = (uint32_t)(t.fptemp.mant >> 32);
    w[9] = (uint32_t)t.fptemp.mant;
    w[10] = (uint32_t)t.etemp.signExp << 16;
    w[11] = (uint32_t)(t.etemp.mant >> 32);
    w[12] = (uint32_t)t.etemp.mant;
    return f;
}

// What is pending after FRESTORE (design 2.4: found as at the first time, from the frame, FPSR and FPCR)
inline int restoredVector(const State& s) {
    const TrapState& t = s.trap;
    if (!t.e1 && !t.e3) return 0;
    const int opclass = t.cmdreg1b >> 13, format = t.cmdreg1b >> 10 & 7;
    if (s.frame == m68k::fpu::kFrameBusy && !t.e3) {
        const bool packed = (opclass == 2 && format == 3) || (opclass == 3 && (format == 3 || format == 7));
        if (packed || t.stag >= 4 || t.dtag >= 4) return 55;
    }
    uint32_t traps = (s.fpcr >> 8 & 0xff) | kOvfl | kUnfl;
    if (!t.e3 && opclass == 3 && (format == 0 || format == 4 || format == 6)) traps |= kSnan | kOperr;
    const uint32_t exc = s.fpsr >> 8 & traps & 0xff;
    return exc & 1 && !(exc & ~1u) ? 49 : vectorOf((uint8_t)exc); // INEX1 alone: only from the program
}

// FRESTORE of a frame with a valid format word
inline void restore(State& s, const uint32_t* w) {
    using namespace m68k::fpu;
    if (w[0] >> 24 == 0) {
        s = resetState();
        return;
    }
    s.used = true;
    s.frameSaved();
    s.trap = TrapState();
    s.packed = false;
    const uint32_t size = w[0] >> 16 & 0xff;
    if (!size) return;
    TrapState& t = s.trap;
    s.frame = size == 0x60 ? kFrameBusy : kFrameUnimplemented;
    if (size == 0x60) {
        t.cuSavepc = (uint8_t)(w[2] >> 25);
        t.wbtemp = Extended{(uint16_t)(w[6] >> 16), (uint64_t)w[7] << 32 | w[8]};
        t.fpiarcu = w[10];
        w += 12;
    }
    t.cmdreg3b = (uint16_t)(w[1] >> 16 & 0x7ff);
    t.stag = (uint8_t)(w[3] >> 29);
    t.wbtm66 = (w[3] >> 26 & 1) != 0;
    t.guard = (w[3] >> 25 & 1) != 0;
    t.round = (w[3] >> 24 & 1) != 0;
    t.sticky = (w[3] >> 23 & 1) != 0;
    t.cmdreg1b = (uint16_t)(w[4] >> 16);
    t.dtag = (uint8_t)(w[5] >> 29);
    t.wbte15 = (w[5] >> 20 & 1) != 0;
    t.e1 = (w[6] >> 26 & 1) != 0;
    t.e3 = (w[6] >> 25 & 1) != 0;
    t.t = (w[6] >> 20 & 1) != 0;
    t.fptemp = Extended{(uint16_t)(w[7] >> 16), (uint64_t)w[8] << 32 | w[9]};
    t.etemp = Extended{(uint16_t)(w[10] >> 16), (uint64_t)w[11] << 32 | w[12]};
    s.pending = restoredVector(s);
}

} // namespace model040
