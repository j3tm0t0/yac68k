// yac68k: execution times of the MC68881 (see fpu_clocks.h)
#include "fpu_clocks.h"

#include "fpu_internal.h"

namespace m68k {
namespace fpu {

namespace {

bool singleOrDouble(Precision p) { return p == kSingle || p == kDouble; }
bool directed(Rounding r) { return r == kToMinusInfinity || r == kToPlusInfinity; }

// Table 8-13 with a normalized destination or none: normalized, not normalized, zero, infinity, NAN
struct Input {
    uint16_t normalized, notNormalized;
    uint8_t zero, infinity, nan;
};
enum Source : uint8_t { kInteger, kSingleSource, kDoubleSource, kExtendedSource, kPackedSource, kRegisterSource };
// Indexed by the format in the command word: L, S, X, P, W, D, B. 7 is FMOVECR, which has no source.
const Source kSources[8] = {kInteger, kSingleSource, kExtendedSource, kPackedSource,
                            kInteger, kDoubleSource, kInteger,        kInteger};
const Input kInputTwo[6] = {{24, 0, 22, 0, 0},   {18, 36, 22, 24, 26},  {16, 34, 20, 22, 24},
                            {10, 26, 12, 12, 14}, {822, 0, 22, 22, 24}, {14, 30, 16, 16, 18}};
// One operand; the last two are the same as above
const Input kInputOne[6] = {{22, 0, 20, 0, 0},  {16, 30, 20, 24, 24}, {14, 28, 18, 22, 22},
                            {8, 20, 10, 12, 12}, {822, 0, 22, 22, 24}, {14, 30, 16, 16, 18}};

// Table 8-18. Its times for an overflow with a "round overflow not caused by rounding" (extended precision) are not
// used, because the manual does not explain the term.
uint32_t roundClocks(Precision precision, const Context& c, bool zero) {
    if (!singleOrDouble(precision)) {
        if (c.exc & kUnfl) return 34;
        if (c.exc & kOvfl) return (c.roundOverflow ? 20u : 14u) + (directed(c.rounding) ? 2 : 0);
        return 6;
    }
    uint32_t clocks;
    if (c.exc & kUnfl) {
        clocks = 56;
    } else if (c.exc & kOvfl) {
        clocks = directed(c.rounding) ? 32 : 30;
    } else if (zero) {
        return 6;
    } else {
        clocks = 24;
    }
    return clocks + (c.roundOverflow ? 4 : 0);
}

// Table 8-19
uint32_t operandErrorClocks(const Operand& source) { return source.denormalized ? 32 : 20; }
uint32_t nanClocks(uint32_t clocks, const Operand& nan) { return clocks + (nan.signaling ? 2 : 0); }

// Tables 8-14 and 8-15: an entry with R ("+" in the manual) needs the time for rounding as well
const uint8_t R = 0x80;
const uint8_t kOperandError = 0x40;

// Indexed by the types of destination and source, each number, zero, infinity; then by their signs: ++, +-, -+, --
// (destination first). The entry for two numbers is in kNumbers.
struct Pairs {
    uint8_t clocks[3][3][4];
};

const Pairs kAdd = {{{{0, 0, 0, 0}, {2 | R, 2 | R, 2 | R, 2 | R}, {6, 6, 6, 6}},
                     {{2 | R, 2 | R, 2 | R, 2 | R}, {6, 26, 26, 6}, {6, 6, 6, 6}},
                     {{6, 6, 6, 6}, {6, 6, 6, 6}, {6, 20, 20, 6}}}};
const Pairs kSub = {{{{0, 0, 0, 0}, {2 | R, 2 | R, 2 | R, 2 | R}, {8, 8, 8, 8}},
                     {{4 | R, 4 | R, 4 | R, 4 | R}, {26, 8, 8, 26}, {8, 8, 8, 8}},
                     {{6, 6, 6, 6}, {6, 6, 6, 6}, {20, 8, 8, 20}}}};
const Pairs kCmp = {{{{8, 6, 6, 8}, {6, 6, 6, 6}, {8, 6, 6, 8}},
                     {{8, 6, 6, 8}, {6, 6, 6, 6}, {8, 6, 6, 8}},
                     {{6, 6, 6, 6}, {6, 6, 6, 6}, {6, 6, 6, 6}}}};
const Pairs kMul = {{{{0, 0, 0, 0}, {6, 6, 8, 8}, {6, 6, 8, 8}},
                     {{6, 8, 6, 8}, {6, 8, 6, 8}, {20, 20, 20, 20}},
                     {{6, 8, 6, 8}, {20, 20, 20, 20}, {6, 8, 6, 8}}}};
const Pairs kDiv = {{{{0, 0, 0, 0}, {20, 20, 20, 20}, {6, 8, 8, 6}},
                     {{6, 8, 6, 8}, {20, 20, 20, 20}, {6, 8, 6, 8}},
                     {{6, 8, 6, 8}, {6, 8, 6, 8}, {20, 20, 20, 20}}}};
const Pairs kRemainder = {{{{0, 0, 0, 0}, {20, 20, 20, 20}, {6 | R, 6 | R, 6 | R, 6 | R}},
                           {{6 | R, 6 | R, 6 | R, 6 | R}, {20, 20, 20, 20}, {6 | R, 6 | R, 6 | R, 6 | R}},
                           {{kOperandError, kOperandError, kOperandError, kOperandError},
                            {20, 20, 20, 20},
                            {20, 20, 20, 20}}}};
const Pairs kScale = {{{{0, 0, 0, 0}, {6 | R, 6 | R, 6 | R, 6 | R}, {20, 20, 20, 20}},
                       {{6, 6, 6, 6}, {6, 6, 6, 6}, {20, 20, 20, 20}},
                       {{6, 6, 6, 6}, {6, 6, 6, 6}, {20, 20, 20, 20}}}};

// Operations $20-$28 and FCMP. The time for two numbers without rounding: the manual refers to footnotes that it does
// not have, so these come from Table 8-2: the total less 11 (start), 14 (conversion) and 6 (rounding), see
// docs/fpu.md. FMOD and FREM depend on the operands; this is the typical time.
const uint8_t kFrem = 69;
const uint8_t kNumbers[9] = {72, 39, 20, 40, 38, kFrem, 10, 28, 20};
const Pairs* const kPairs[9] = {&kDiv, &kRemainder, &kAdd, &kMul, &kDiv, &kRemainder, &kScale, &kMul, &kSub};

// Table 8-15, operations $00-$1F and FTST
enum Special : uint8_t {
    kNothing,
    kFixed,      // no rounding
    kPositive,   // an operand error for a negative number
    kAboveMinus1, // the time of an operand error for -1 and below
    kReduced,    // outside of -9 to 9 the time of FREM is added
    kExponent,   // FGETEXP
    kIntegral    // FINT, FINTRZ
};
struct One {
    uint16_t number;
    uint8_t zero, plusInfinity, minusInfinity;
    Special special;
};
const One kOne[32] = {
    {2, 6, 6, 6, kNothing},              // $00 FMOVE
    {0, 6, 60, 60, kIntegral},            // $01 FINT
    {656, 6, 6, 6, kNothing},            // $02 FSINH
    {0, 6, 60, 60, kIntegral},            // $03 FINTRZ
    {76, 6, 6, 20, kPositive},           // $04 FSQRT
    {0, 0, 0, 0, kNothing},
    {540, 6, 6, 20, kAboveMinus1},       // $06 FLOGNP1
    {0, 0, 0, 0, kNothing},
    {514, 6, 6, 8, kNothing},            // $08 FETOXM1
    {630, 6, 8, 8, kNothing},            // $09 FTANH
    {372, 6, 12, 14, kNothing},          // $0A FATAN
    {0, 0, 0, 0, kNothing},
    {550, 6, 20, 20, kNothing},          // $0C FASIN
    {662, 6, 20, 20, kNothing},          // $0D FATANH
    {360, 6, 20, 20, kReduced},          // $0E FSIN
    {442, 6, 20, 20, kReduced},          // $0F FTAN
    {466, 8, 6, 6, kNothing},            // $10 FETOX
    {536, 8, 6, 6, kNothing},            // $11 FTWOTOX
    {536, 8, 6, 6, kNothing},            // $12 FTENTOX
    {0, 0, 0, 0, kNothing},
    {494, 22, 6, 20, kPositive},         // $14 FLOGN
    {550, 22, 6, 20, kPositive},         // $15 FLOG10
    {550, 22, 6, 20, kPositive},         // $16 FLOG2
    {0, 0, 0, 0, kNothing},
    {4, 4 | R, 8, 8, kNothing},          // $18 FABS
    {576, 8, 8, 8, kNothing},            // $19 FCOSH
    {4, 4 | R, 8, 8, kNothing},          // $1A FNEG
    {0, 0, 0, 0, kNothing},
    {594, 12, 20, 20, kNothing},         // $1C FACOS
    {360, 8, 20, 20, kReduced},          // $1D FCOS
    {0, 6, 20, 20, kExponent},           // $1E FGETEXP
    {6, 6, 20, 20, kFixed},              // $1F FGETMAN
};
const One kSincos = {420, 20, 26, 26, kReduced};
const One kTest = {8, 8, 8, 8, kFixed};

uint32_t twoOperands(int operation, const Operand& dst, const Operand& source, Extended result, const Context& c) {
    const bool compare = operation == 0x38;
    if (source.type == kNanOperand) {
        if (dst.type != kNanOperand) return nanClocks(compare ? 30 : 28, source); // NAN4, NAN2
        if (source.signaling && !dst.signaling) return 32;                        // NAN3
        return source.signaling || dst.signaling ? 30 : 28;
    }
    if (dst.type == kNanOperand) { // NAN1 with a number, else NAN2
        return nanClocks(source.denormalized ? 52 : 28, dst);
    }
    uint32_t clocks;
    bool round;
    if (!compare && dst.type == kNumberOperand && source.type == kNumberOperand) {
        clocks = kNumbers[operation - 0x20];
        round = true;
    } else {
        const Pairs& pairs = compare ? kCmp : *kPairs[operation - 0x20];
        const uint8_t entry = pairs.clocks[dst.type][source.type][(dst.negative ? 2 : 0) + (source.negative ? 1 : 0)];
        if (entry == kOperandError) return operandErrorClocks(source);
        clocks = entry & ~R;
        round = (entry & R) != 0;
    }
    if (!round) return clocks;
    // FSGLDIV and FSGLMUL do not depend on the precision
    const Precision precision = operation == 0x24 || operation == 0x27 ? kExtended : c.precision;
    return clocks + roundClocks(precision, c, classify(result).type == kZeroOperand);
}

uint32_t oneOperand(int operation, const Operand& source, Extended src, Extended result, const Context& c) {
    const bool sincos = operation >= 0x30 && operation < 0x38, test = operation == 0x3a;
    const One& t = sincos ? kSincos : test ? kTest : kOne[operation];
    const bool zero = classify(result).type == kZeroOperand;
    switch (source.type) {
    case kNanOperand: return nanClocks(sincos ? 38 : test ? 8 : 28, source); // NAN6, NAN5, NAN2
    case kZeroOperand:
        if (operation == 0x1c && singleOrDouble(c.precision)) return 20;
        return t.zero & R ? (t.zero & ~R) + roundClocks(c.precision, c, zero) : t.zero;
    case kInfinityOperand: {
        const uint32_t clocks = source.negative ? t.minusInfinity : t.plusInfinity;
        return clocks + (operation == 0x0a && singleOrDouble(c.precision) ? 8 : 0);
    }
    default: break;
    }
    const detail::Number x = detail::unpack(src);
    uint32_t clocks = t.number;
    switch (t.special) {
    case kFixed: return clocks;
    case kPositive:
        if (x.sign) return operandErrorClocks(source);
        break;
    case kAboveMinus1:
        if (x.sign && x.exp >= detail::kBias) return operandErrorClocks(source);
        break;
    case kReduced: // 9 is 1.001 * 2^3
        if (x.exp > detail::kBias + 3 || (x.exp == detail::kBias + 3 && x.mant > (uint64_t)9 << 60)) clocks += kFrem;
        break;
    case kExponent: return x.exp == detail::kBias ? 16 : x.exp > detail::kBias ? 20 : 22;
    case kIntegral: {
        const int bits = x.exp - detail::kBias + 1; // before the binary point
        if (bits >= 64 || (bits > 0 && !(x.mant << bits))) return 8;
        return zero ? 28 : 30;
    }
    default: break;
    }
    return clocks + roundClocks(c.precision, c, zero);
}

} // namespace

Operand classify(Extended x) {
    const detail::Number n = detail::unpack(x);
    Operand o = {kNumberOperand, n.sign, true, false, false};
    switch (n.kind) {
    case detail::kZeroNumber: o.type = kZeroOperand; break;
    case detail::kInfinity: o.type = kInfinityOperand; break;
    case detail::kNan:
        o.type = kNanOperand;
        o.signaling = !(x.mant >> 62 & 1);
        break;
    default:
        o.normalized = (x.mant & detail::kTop) != 0;
        o.denormalized = n.exp < 0;
        break;
    }
    return o;
}

Operand classifySource(int format, const uint32_t data[3], Extended src) {
    Operand o = classify(src);
    if (o.type == kNumberOperand) {
        const bool denormalized = (format == 1 && !(data[0] & 0x7f800000)) || (format == 5 && !(data[0] & 0x7ff00000));
        if (denormalized) {
            o.normalized = false;
            o.denormalized = true;
        }
    }
    return o;
}

bool hasTwoOperands(int operation) { return (operation >= 0x20 && operation <= 0x28) || operation == 0x38; }

uint32_t inputClocks(int format, const Operand& src, const Operand* dst) {
    const Source from = format == kFromRegister ? kRegisterSource : kSources[format];
    const Input& t = (dst ? kInputTwo : kInputOne)[from];
    uint32_t clocks;
    switch (src.type) {
    case kNumberOperand:
        clocks = src.normalized ? t.normalized : t.notNormalized;
        if (from == kInteger && src.negative) clocks += 2;
        break;
    case kZeroOperand: clocks = t.zero; break;
    case kInfinityOperand: clocks = t.infinity; break;
    default: clocks = t.nan; break;
    }
    if (!dst || (dst->type == kNumberOperand && dst->normalized)) return clocks;
    if (from == kPackedSource && src.type == kNumberOperand) clocks += 14;
    switch (dst->type) {
    case kNumberOperand: return clocks + 12;
    case kInfinityOperand: return clocks + 4;
    default: return clocks + 6;
    }
}

uint32_t operationClocks(int operation, const Operand& dst, const Operand& source, Extended src, Extended result,
                         const Context& c) {
    return hasTwoOperands(operation) ? twoOperands(operation, dst, source, result, c)
                                     : oneOperand(operation, source, src, result, c);
}

uint32_t constantClocks(Precision precision) { return singleOrDouble(precision) ? 26 : 18; }

uint32_t outputClocks(int format, Extended src, const Context& c) {
    const Operand o = classify(src);
    switch (format) {
    case 1:
    case 5: { // Table 8-17
        if (o.type == kZeroOperand) return 16;
        if (o.type == kInfinityOperand) return 18;
        if (o.type == kNanOperand) return nanClocks(22, o); // NAN7
        uint32_t clocks = 38;
        if (c.exc & kOvfl) clocks = directed(c.rounding) ? 46 : 44;
        if (c.exc & kUnfl) clocks = 66;
        return clocks + (c.roundOverflow ? 4 : 0) + (o.normalized ? 0 : 10);
    }
    case 2:
        if (o.type == kNanOperand) return nanClocks(22, o);
        if (o.type != kNumberOperand) return 16;
        if (o.normalized) return 18;
        return o.denormalized ? 56 : 26;
    case 3:
    case 7: // typical: up to 3674
        if (o.type == kNanOperand) return nanClocks(28, o); // NAN2
        return o.type == kNumberOperand ? kMaximumClocks : 24;
    default: break;
    }
    // Integers
    if (o.type == kZeroOperand) return 18;
    if (o.type == kNanOperand) return 24;
    if (o.type == kInfinityOperand) return o.negative ? 26 : 24;
    const uint32_t clocks = c.exc & kOperr ? (o.negative ? 56 : 52) : (o.negative ? 52 : 50);
    return clocks + (o.normalized ? 0 : 10);
}

uint32_t arithmeticUnitClocks(int operation, int format, uint32_t clocks) {
    const bool two = hasTwoOperands(operation);
    const Source from = format == kFromRegister ? kRegisterSource : kSources[format];
    if (from == kPackedSource) return clocks + 21;
    if (from == kInteger) return operation == 0 ? clocks - 12 : clocks + (two ? 14 : 6);
    return clocks - (two ? kInputTwo : kInputOne)[from].normalized + (two ? 13 : 11);
}

uint32_t arithmeticUnitConstantClocks(uint32_t clocks) { return clocks + 3; }

uint32_t arithmeticUnitOutputClocks(int format, uint32_t clocks) {
    if (format == 3 || format == 7) return clocks + 4;
    return format == 1 || format == 2 || format == 5 ? clocks : clocks + 10;
}

bool isOrdinary(const Operand& src) { return src.type != kNanOperand && src.normalized; }

} // namespace fpu
} // namespace m68k
