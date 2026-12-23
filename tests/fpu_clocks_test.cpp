// Tests of src/fpu_clocks.cpp, the execution times of the MC68881. The tables are typed in from section 8 of the
// MC68881/MC68882 User's Manual (UM) as they are printed there, not in the form that the library uses.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yac68k/detail/fpu.h"

using namespace m68k::fpu;
using m68k::FpuState;

namespace {

int failures = 0, checks = 0;

void check(const char* what, int a, int b, int c, long got, long want) {
    checks++;
    if (got == want) return;
    if (failures++ < 40) printf("  %s %02x/%d/%d: got %ld, want %ld\n", what, a, b, c, got, want);
}

enum Format { kLong, kSingleF, kExtendedF, kPackedF, kWord, kDoubleF, kByte, kRegister };

// Types of operands. Tables 8-14 and 8-15 have the first eight.
enum Type {
    kPlus, kMinus, kPlusZero, kMinusZero, kPlusInf, kMinusInf, kQnan, kSnan, kDenormalized, kUnnormalized, kTypes
};

// 1.5 or, with small, 1.0
Extended extendedOf(int type, bool small) {
    const uint64_t mant = small ? 0x8000000000000000ULL : 0xc000000000000000ULL;
    switch (type) {
    case kPlus: return {0x3fff, mant};
    case kMinus: return {0xbfff, mant};
    case kPlusZero: return {0, 0};
    case kMinusZero: return {0x8000, 0};
    case kPlusInf: return {0x7fff, 0};
    case kMinusInf: return {0xffff, 0};
    case kQnan: return {0x7fff, 0xc000000000000000ULL};
    case kSnan: return {0x7fff, 0x8000000000000001ULL};
    case kDenormalized: return {0, mant >> 1};
    default: return {0x4000, mant >> 1}; // the same number as kPlus
    }
}

// The operand in memory. False if the format does not have the type
bool operand(int format, int type, bool small, uint32_t data[3]) {
    data[0] = data[1] = data[2] = 0;
    const bool minus = type == kMinus || type == kMinusZero || type == kMinusInf;
    const uint32_t sign = minus ? 0x80000000 : 0;
    switch (format) {
    case kSingleF: {
        static const uint32_t k[kTypes] = {0x3fc00000, 0x3fc00000, 0, 0, 0x7f800000,
                                           0x7f800000, 0x7fc00000, 0x7f800001, 1, 0};
        data[0] = sign | (small && type <= kMinus ? 0x3f800000 : k[type]);
        return type != kUnnormalized;
    }
    case kDoubleF: {
        static const uint32_t k[kTypes] = {0x3ff80000, 0x3ff80000, 0, 0, 0x7ff00000,
                                           0x7ff00000, 0x7ff80000, 0x7ff00000, 0, 0};
        data[0] = sign | (small && type <= kMinus ? 0x3ff00000 : k[type]);
        if (type == kDenormalized) data[0] = 0x000fffff;
        data[1] = type == kSnan;
        return type != kUnnormalized;
    }
    case kExtendedF: {
        const Extended x = extendedOf(type, small);
        data[0] = (uint32_t)x.signExp << 16;
        data[1] = (uint32_t)(x.mant >> 32);
        data[2] = (uint32_t)x.mant;
        return true;
    }
    case kPackedF:
        if (type <= kMinus) {
            data[0] = sign | 1;
            data[1] = small ? 0 : 0x50000000;
        } else if (type >= kPlusInf && type <= kSnan) {
            data[0] = sign | 0x7fff0000;
            data[1] = type == kQnan ? 0x40000000 : 0;
            data[2] = type == kSnan;
        } else {
            data[0] = sign;
        }
        return type <= kSnan;
    default:
        if (type > kPlusZero) return false;
        data[0] = type == kPlus ? 1 : type == kMinus ? 0xffffffff : 0;
        if (format == kWord) data[0] <<= 16;
        if (format == kByte) data[0] <<= 24;
        return true;
    }
}

Fpu fpu;

void prepare(uint32_t fpcr, Extended destination, Extended source) {
    FpuState s;
    fpu.reset();
    fpu.saveState(s);
    s.fpcr = fpcr;
    s.fp[1] = destination;
    s.fp[2] = source;
    if (!fpu.loadState(s)) abort();
}

uint32_t run(uint16_t word, uint32_t data[3], uint32_t dn = 0) {
    fpu.execute(fpu.decode(word), 0, dn, data);
    return fpu.clocks();
}

// FP1 with a source in memory or, with kRegister, in FP2
uint32_t operate(int operation, int format, uint32_t data[3]) {
    return run((uint16_t)((format == kRegister ? 2 << 10 : 0x4000 | format << 10) | 1 << 7 | operation), data);
}

// Column of Table 8-13: normalized +, -, not normalized, zero, infinity, NAN
int inputColumn(int type) {
    static const int k[kTypes] = {0, 1, 3, 3, 4, 4, 5, 5, 2, 2};
    return k[type];
}
// Row of Table 8-13: normalized, unnormalized, zero, infinity, NAN
int inputRow(int type) {
    static const int k[kTypes] = {0, 0, 2, 2, 3, 3, 4, 4, 1, 1};
    return k[type];
}

const int kIntegerInput[5][6] = {
    {24, 26, 0, 22, 0, 0}, {36, 38, 0, 34, 0, 0}, {30, 32, 0, 28, 0, 0}, {28, 30, 0, 26, 0, 0}, {30, 32, 0, 28, 0, 0}};
const int kSingleInput[5][6] = {{18, 18, 36, 22, 24, 26},
                                {30, 30, 48, 34, 36, 38},
                                {24, 24, 42, 28, 30, 32},
                                {22, 22, 40, 26, 28, 30},
                                {24, 24, 42, 28, 30, 32}};
const int kDoubleInput[5][6] = {{16, 16, 34, 20, 22, 24},
                                {28, 28, 46, 32, 34, 36},
                                {22, 22, 40, 26, 28, 30},
                                {20, 20, 38, 24, 26, 28},
                                {22, 22, 40, 26, 28, 30}};
const int kExtendedInput[5][6] = {{10, 10, 26, 12, 12, 14},
                                  {22, 22, 38, 24, 24, 26},
                                  {16, 16, 32, 18, 18, 20},
                                  {14, 14, 30, 16, 16, 18},
                                  {16, 16, 32, 18, 18, 20}};
const int kPackedInput[5][6] = {{822, 822, 822, 22, 22, 24},
                                {848, 848, 848, 34, 34, 36},
                                {842, 842, 842, 28, 28, 30},
                                {840, 840, 840, 26, 26, 28},
                                {842, 842, 842, 28, 28, 30}};
const int kRegisterInput[5][6] = {{14, 14, 30, 16, 16, 18},
                                  {26, 26, 42, 28, 28, 30},
                                  {20, 20, 36, 22, 22, 24},
                                  {18, 18, 34, 20, 20, 22},
                                  {20, 20, 36, 22, 22, 24}};
const int (*const kInput[8])[6] = {kIntegerInput, kSingleInput, kExtendedInput, kPackedInput,
                                   kIntegerInput, kDoubleInput, kIntegerInput,  kRegisterInput};
const int kMonadicInput[8][6] = {{22, 24, 0, 20, 0, 0},      {16, 16, 30, 20, 24, 24}, {8, 8, 20, 10, 12, 12},
                                 {822, 822, 822, 22, 22, 24}, {22, 24, 0, 20, 0, 0},    {14, 14, 28, 18, 22, 22},
                                 {22, 24, 0, 20, 0, 0},      {14, 14, 30, 16, 16, 18}};

// Table 8-14. Rows: destination +, - normalized, zero, infinity. Columns: source the same. NAN: see nanTime().
// "+": with the time for rounding. x: the time from Table 8-2, for operands that are both normalized
struct Dyadic {
    int operation;
    const char* name;
    int numbers;
    const char* table[6];
};
const Dyadic kDyadic[] = {
    {0x22, "FADD", 20,
     {"x+ x+ 2+ 2+ 6 6", "x+ x+ 2+ 2+ 6 6", "2+ 2+ 6 26 6 6",
      "2+ 2+ 26 6 6 6", "6 6 6 6 6 20", "6 6 6 6 20 6"}},
    {0x38, "FCMP", 8, {"x 6 6 6 8 6", "6 x 6 6 6 8", "8 6 6 6 8 6", "6 8 6 6 6 8", "6 6 6 6 6 6", "6 6 6 6 6 6"}},
    {0x20, "FDIV", 72,
     {"x+ x+ 20 20 6 8", "x+ x+ 20 20 8 6", "6 8 20 20 6 8",
      "6 8 20 20 6 8", "6 8 6 8 20 20", "6 8 6 8 20 20"}},
    {0x21, "FMOD", 39,
     {"x+ x+ 20 20 6+ 6+", "x+ x+ 20 20 6+ 6+", "6+ 6+ 20 20 6+ 6+",
      "6+ 6+ 20 20 6+ 6+", "20 20 20 20 20 20", "20 20 20 20 20 20"}},
    {0x23, "FMUL", 40,
     {"x+ x+ 6 6 6 6", "x+ x+ 8 8 8 8", "6 8 6 8 20 20",
      "6 8 6 8 20 20", "6 8 20 20 6 8", "6 8 20 20 6 8"}},
    {0x25, "FREM", 69,
     {"x+ x+ 20 20 6+ 6+", "x+ x+ 20 20 6+ 6+", "6+ 6+ 20 20 6+ 6+",
      "6+ 6+ 20 20 6+ 6+", "20 20 20 20 20 20", "20 20 20 20 20 20"}},
    {0x26, "FSCALE", 10,
     {"x+ x+ 6+ 6+ 20 20", "x+ x+ 6+ 6+ 20 20", "6 6 6 6 20 20",
      "6 6 6 6 20 20", "6 6 6 6 20 20", "6 6 6 6 20 20"}},
    {0x24, "FSGLDIV", 38,
     {"x+ x+ 20 20 6 8", "x+ x+ 20 20 8 6", "6 8 20 20 6 8",
      "6 8 20 20 6 8", "6 8 6 8 20 20", "6 8 6 8 20 20"}},
    {0x27, "FSGLMUL", 28,
     {"x+ x+ 6 6 6 6", "x+ x+ 8 8 8 8", "6 8 6 8 20 20",
      "6 8 6 8 20 20", "6 8 20 20 6 8", "6 8 20 20 6 8"}},
    {0x28, "FSUB", 20,
     {"x+ x+ 2+ 2+ 8 8", "x+ x+ 2+ 2+ 8 8", "4+ 4+ 26 8 8 8",
      "4+ 4+ 8 26 8 8", "6 6 6 6 20 8", "6 6 6 6 8 20"}},
};

// Table 8-19 for two operands of which one or both are NANs
int nanTime(int operation, int dst, int src) {
    const bool dstNan = dst == kQnan || dst == kSnan, srcNan = src == kQnan || src == kSnan;
    if (dstNan && srcNan) { // NAN3
        if (dst == kQnan) return src == kQnan ? 28 : 32;
        return 30;
    }
    if (srcNan) { // NAN4, NAN2
        if (operation == 0x38) return src == kQnan ? 30 : 32;
        return src == kQnan ? 28 : 30;
    }
    if (src == kDenormalized) return dst == kQnan ? 52 : 54; // NAN1
    return dst == kQnan ? 28 : 30;                                                    // NAN1, NAN2
}

int signOf(int type) { return type == kDenormalized || type == kUnnormalized ? 0 : type; }

// All pairs of types, formats and precisions. The operands are 1.5 and 1, so nothing overflows
void testDyadic() {
    for (const Dyadic& d : kDyadic) {
        for (int precision = 0; precision < 4; precision++) {
            for (int dst = 0; dst < kTypes; dst++) {
                for (int src = 0; src < kTypes; src++) {
                    for (int format = 0; format < 8; format++) {
                        uint32_t data[3];
                        // The smallest numbers can underflow, which testRounding() has
                        const bool dstNumber = dst <= kMinus || dst == kUnnormalized;
                        const bool addition = d.operation == 0x22 || d.operation == 0x28;
                        if (dst == kDenormalized || (src == kDenormalized && dstNumber)) continue;
                        if (src == kDenormalized && addition && dst <= kMinusZero) continue;
                        if (format != kRegister && !operand(format, src, true, data)) continue;
                        prepare((uint32_t)precision << 6, extendedOf(dst, false), extendedOf(src, true));
                        const long got = operate(d.operation, format, data);
                        long want = kInput[format][inputRow(dst)][inputColumn(src)];
                        if (dst == kQnan || dst == kSnan || src == kQnan || src == kSnan) {
                            want += nanTime(d.operation, dst, src);
                        } else {
                            const char* p = d.table[signOf(dst) == kPlus ? 0 : signOf(dst)];
                            for (int i = signOf(src); i > 0; i--) p = strchr(p, ' ') + 1;
                            want += *p == 'x' ? d.numbers : atoi(p);
                            const size_t length = strcspn(p, " ");
                            // IOP is longer for a denormalized number
                            const bool remainder = d.operation == 0x21 || d.operation == 0x25;
                            if (remainder && (dst == kPlusInf || dst == kMinusInf) && src == kDenormalized) want += 12;
                            if (p[length - 1] == '+') {
                                FpuState s;
                                fpu.saveState(s);
                                const bool zero = !s.fp[1].mant;
                                const bool single = d.operation == 0x24 || d.operation == 0x27;
                                want += single || zero || precision == 0 || precision == 3 ? 6 : 24;
                            }
                        }
                        check(d.name, dst, src, format | precision << 4, got, want);
                    }
                }
            }
        }
    }
}

// Table 8-15: normalized +, -, zero, +infinity, -infinity, NAN that is quiet. "+" as above, i: IOP
struct Monadic {
    int operation;
    const char* name;
    const char* table;
};
const Monadic kMonadic[] = {
    {0x18, "FABS", "4+ 4+ 4+ 8 8 28"},
    {0x1c, "FACOS", "594+ 594+ 12/20 20 20 28"},
    {0x0c, "FASIN", "550+ 550+ 6 20 20 28"},
    {0x0a, "FATAN", "372+ 372+ 6 12/20 14/22 28"},
    {0x0d, "FATANH", "662+ 662+ 6 20 20 28"},
    {0x1d, "FCOS", "360+ 360+ 8 20 20 28"},
    {0x19, "FCOSH", "576+ 576+ 8 8 8 28"},
    {0x10, "FETOX", "466+ 466+ 8 6 6 28"},
    {0x08, "FETOXM1", "514+ 514+ 6 6 8 28"},
    {0x1e, "FGETEXP", "22 22 6 20 20 28"},
    {0x1f, "FGETMAN", "6 6 6 20 20 28"},
    {0x01, "FINT", "28 28 6 60 60 28"},
    {0x03, "FINTRZ", "28 28 6 60 60 28"},
    {0x14, "FLOGN", "494+ i 22 6 20 28"},
    {0x06, "FLOGNP1", "540+ 540+ 6 6 20 28"},
    {0x15, "FLOG10", "550+ i 22 6 20 28"},
    {0x16, "FLOG2", "550+ i 22 6 20 28"},
    {0x00, "FMOVE", "2+ 2+ 6 6 6 28"},
    {0x1a, "FNEG", "4+ 4+ 4+ 8 8 28"},
    {0x0e, "FSIN", "360+ 360+ 6 20 20 28"},
    {0x30, "FSINCOS", "420+ 420+ 20 26 26 38"},
    {0x37, "FSINCOS", "420+ 420+ 20 26 26 38"},
    {0x02, "FSINH", "656+ 656+ 6 6 6 28"},
    {0x04, "FSQRT", "76+ i 6 6 20 28"},
    {0x0f, "FTAN", "442+ 442+ 6 20 20 28"},
    {0x09, "FTANH", "630+ 630+ 6 8 8 28"},
    {0x12, "FTENTOX", "536+ 536+ 8 6 6 28"},
    {0x3a, "FTST", "8 8 8 8 8 8"},
    {0x11, "FTWOTOX", "536+ 536+ 8 6 6 28"},
};

const char* entry(const char* table, int column) {
    while (column-- > 0) table = strchr(table, ' ') + 1;
    return table;
}

void testMonadic() {
    for (const Monadic& m : kMonadic) {
        for (int precision = 0; precision < 4; precision++) {
            const bool shorter = precision == 1 || precision == 2;
            for (int type = 0; type <= kSnan; type++) {
                for (int format = 0; format < 8; format++) {
                    uint32_t data[3];
                    Extended x = extendedOf(type, false);
                    if (type <= kMinus) { // 0.375 or -0.375, in the range of every function
                        if (format != kRegister && format != kExtendedF && format != kSingleF) continue;
                        x.signExp -= 2;
                    }
                    if (format != kRegister && !operand(format, type, false, data)) continue;
                    if (type <= kMinus && format == kSingleF) data[0] -= 2 << 23;
                    if (type <= kMinus && format == kExtendedF) data[0] -= 2 << 16;
                    prepare((uint32_t)precision << 6, extendedOf(kQnan, false), x);
                    const long got = operate(m.operation, format, data);
                    static const int kColumn[] = {0, 1, 2, 2, 3, 4, 5, 5};
                    const char* p = entry(m.table, kColumn[type]);
                    long want = kMonadicInput[format][inputColumn(type)];
                    const size_t length = strcspn(p, " ");
                    if (*p == 'i') {
                        want += 20;
                    } else {
                        const char* second = (const char*)memchr(p, '/', length);
                        want += atoi(second && shorter ? second + 1 : p);
                    }
                    if (length && p[length - 1] == '+') want += type >= kPlusZero || !shorter ? 6 : 24;
                    if (type == kSnan) want += 2;
                    check(m.name, type, format, precision, got, want);
                }
            }
        }
    }
}

// Every type of operand in every format, with FTST: 8 clocks, NAN5 for a NAN
void testMonadicInput() {
    for (int type = 0; type < kTypes; type++) {
        for (int format = 0; format < 8; format++) {
            uint32_t data[3];
            if (format != kRegister && !operand(format, type, false, data)) continue;
            prepare(0, extendedOf(kUnnormalized, false), extendedOf(type, false)); // the destination does not matter
            const long want = kMonadicInput[format][inputColumn(type)] + (type == kSnan ? 10 : 8);
            check("input", type, format, 0, operate(0x3a, format, data), want);
        }
    }
}

uint32_t withRegister(int operation, uint32_t fpcr, Extended src, Extended dst = {0x3fff, 0x8000000000000000ULL}) {
    uint32_t data[3];
    prepare(fpcr, dst, src);
    return operate(operation, kRegister, data);
}

const uint64_t kTopBit = 0x8000000000000000ULL;
const uint64_t kOnes = ~(uint64_t)0;

// Entries of Table 8-15 that depend on the value, and its notes. 14: from an FP register
void testValues() {
    const Extended one = {0x3fff, kTopBit}, big = {0x4005, kTopBit}, half = {0x3ffe, kTopBit};
    const Extended nine = {0x4002, 9ULL << 60}, aboveNine = {0x4002, (9ULL << 60) + 1}, sixteen = {0x4003, kTopBit};
    const Extended minusNine = {0xc002, 9ULL << 60}, belowMinusNine = {0xc002, (9ULL << 60) + 1};
    check("FGETEXP", 0, 0, 0, withRegister(0x1e, 0, one), 14 + 16);
    check("FGETEXP", 1, 0, 0, withRegister(0x1e, 0, big), 14 + 20);
    check("FGETEXP", 2, 0, 0, withRegister(0x1e, 0, half), 14 + 22);
    const Extended fraction = {0x4000, kTopBit | (uint64_t)1 << 61}; // 2.5
    const Extended huge = {0x403e, kOnes}, noFraction = {0x403d, kOnes - 1}, lastBit = {0x403d, kOnes};
    const int functions[] = {0x01, 0x03};
    for (int f : functions) {
        check("FINT", f, 0, 0, withRegister(f, 0, one), 14 + 8);
        check("FINT", f, 1, 0, withRegister(f, 0, fraction), 14 + 30);
        check("FINT", f, 2, 0, withRegister(f, 0, half), 14 + 28);
        check("FINT", f, 3, 0, withRegister(f, 0, huge), 14 + 8);
        check("FINT", f, 4, 0, withRegister(f, 0, noFraction), 14 + 8);
        check("FINT", f, 5, 0, withRegister(f, 0, lastBit), 14 + 30);
    }
    const struct {
        int operation, clocks;
    } kReduced[] = {{0x0e, 360}, {0x0f, 442}, {0x1d, 360}, {0x30, 420}};
    for (const auto& r : kReduced) {
        check("reduction", r.operation, 0, 0, withRegister(r.operation, 0, nine), 14 + r.clocks + 6);
        check("reduction", r.operation, 1, 0, withRegister(r.operation, 0, minusNine), 14 + r.clocks + 6);
        check("reduction", r.operation, 2, 0, withRegister(r.operation, 0, aboveNine), 14 + r.clocks + 69 + 6);
        check("reduction", r.operation, 3, 0, withRegister(r.operation, 0, belowMinusNine), 14 + r.clocks + 69 + 6);
        check("reduction", r.operation, 4, 0, withRegister(r.operation, 0, sixteen), 14 + r.clocks + 69 + 6);
    }
    const Extended minusOne = {0xbfff, kTopBit}, aboveMinusOne = {0xbffe, kOnes}, minusTwo = {0xc000, kTopBit};
    check("FLOGNP1", 0, 0, 0, withRegister(0x06, 0, minusOne), 14 + 20);
    check("FLOGNP1", 1, 0, 0, withRegister(0x06, 0, minusTwo), 14 + 20);
    check("FLOGNP1", 2, 0, 0, withRegister(0x06, 0, aboveMinusOne), 14 + 540 + 6);
    // IOP with a denormalized operand
    const Extended tiny = {0x8000, 1};
    const int roots[] = {0x04, 0x14, 0x15, 0x16};
    // An unnormalized number is not one, unless it is too small for a normalized one
    const Extended unnormalized = {0xbfff, kTopBit >> 1}, unnormalizedTiny = {0x8001, kTopBit >> 2};
    for (int f : roots) {
        check("IOP", f, 0, 0, withRegister(f, 0, tiny), 30 + 32);
        check("IOP", f, 1, 0, withRegister(f, 0, unnormalized), 30 + 20);
        check("IOP", f, 2, 0, withRegister(f, 0, unnormalizedTiny), 30 + 32);
    }
    // Denormalized destination: 12 more for its conversion
    const Extended small = {0, kTopBit >> 1};
    check("denormalized", 0, 0, 0, withRegister(0x22, 0, one, small), 14 + 12 + 20 + 6);    // FADD
    check("denormalized", 1, 0, 0, withRegister(0x23, 0, one, small), 14 + 12 + 40 + 34);   // FMUL, underflow
    check("denormalized", 2, 0, 0, withRegister(0x20, 0, small, small), 30 + 12 + 72 + 6);  // FDIV
    check("denormalized", 3, 0, 0, withRegister(0x38, 0, small, one), 30 + 8);              // FCMP
    check("denormalized", 4, 0, 0, withRegister(0x28, 0, small, small), 30 + 12 + 20 + 6);  // FSUB: zero
}

// Table 8-18, with FMOVE (2), FADD (20) and FMUL (40)
void testRounding() {
    const Extended one = {0x3fff, kTopBit}, large = {0x7ffe, kTopBit}, small = {0, kTopBit};
    const Extended three = {0x4000, kTopBit | kTopBit >> 1};
    const Extended maximum = {0x7ffe, kOnes}, ulp = {0x7ffe - 64, kTopBit};
    for (int mode = 0; mode < 4; mode++) {
        const uint32_t fpcr = (uint32_t)mode << 4;
        const int directed = mode >= 2 ? 2 : 0;
        check("round X", mode, 0, 0, withRegister(0x23, fpcr, one, three), 14 + 40 + 6);
        check("round X", mode, 1, 0, withRegister(0x23, fpcr, small, small), 14 + 40 + 34);
        check("round X", mode, 2, 0, withRegister(0x23, fpcr, large, large), 14 + 40 + 14 + directed);
        // Rounds up only to nearest and to plus infinity
        const bool up = mode == 0 || mode == 3;
        check("round X", mode, 3, 0, withRegister(0x22, fpcr, ulp, maximum), 14 + 20 + (up ? 20 + directed : 6));
        const Extended ones = {0x3fff, kOnes}, last = {0x3fff - 64, kTopBit};
        check("round X", mode, 4, 0, withRegister(0x22, fpcr, last, ones), 14 + 20 + 6);
        for (int precision = 1; precision <= 2; precision++) {
            const uint32_t p = fpcr | (uint32_t)precision << 6;
            const int range = precision == 1 ? 127 : 1023;
            const uint16_t top = (uint16_t)(0x3fff + range), bottom = (uint16_t)(0x3fff - range);
            const Extended over = {(uint16_t)(top + 1), kTopBit}, edge = {top, kOnes}, below = {bottom, kOnes};
            const Extended under = {bottom, kTopBit};
            check("round", mode, precision, 0, withRegister(0x00, p, one), 14 + 2 + 24);
            check("round", mode, precision, 1, withRegister(0x00, p, ones), 14 + 2 + (up ? 28 : 24));
            check("round", mode, precision, 2, withRegister(0x00, p, under), 14 + 2 + 56);
            check("round", mode, precision, 3, withRegister(0x00, p, below), 14 + 2 + (up ? 60 : 56));
            check("round", mode, precision, 4, withRegister(0x00, p, over), 14 + 2 + 30 + directed);
            check("round", mode, precision, 5, withRegister(0x00, p, edge), 14 + 2 + (up ? 34 + directed : 24));
            const Extended lowest = {(uint16_t)(bottom + 1), kTopBit};
            check("round", mode, precision, 7, withRegister(0x00, p, lowest), 14 + 2 + 24);
            // x - x is zero
            check("round", mode, precision, 6, withRegister(0x28, p, one, one), 14 + 20 + 6);
        }
    }
}

uint32_t storeClocks(int format, uint32_t fpcr, Extended x, uint32_t dn = 0) {
    uint32_t data[3];
    prepare(fpcr, x, extendedOf(kPlus, false));
    return run((uint16_t)(0x6000 | format << 10 | 1 << 7), data, dn);
}

// Tables 8-16 and 8-17
void testStores() {
    const Extended one = {0x3fff, kTopBit}, minusOne = {0xbfff, kTopBit};
    const Extended big = {0x4030, kTopBit}, minusBig = {0xc030, kTopBit};
    const Extended unOne = {0x4000, kTopBit >> 1}, unMinusOne = {0xc000, kTopBit >> 1};
    const Extended unBig = {0x4031, kTopBit >> 1}, unMinusBig = {0xc031, kTopBit >> 1};
    const int integers[] = {kLong, kWord, kByte};
    for (int f : integers) {
        check("store integer", f, 0, 0, storeClocks(f, 0, one), 50);
        check("store integer", f, 1, 0, storeClocks(f, 0, minusOne), 52);
        check("store integer", f, 2, 0, storeClocks(f, 0, unOne), 60);
        check("store integer", f, 3, 0, storeClocks(f, 0, unMinusOne), 62);
        check("store integer", f, 4, 0, storeClocks(f, 0, big), 52);
        check("store integer", f, 5, 0, storeClocks(f, 0, minusBig), 56);
        check("store integer", f, 6, 0, storeClocks(f, 0, unBig), 62);
        check("store integer", f, 7, 0, storeClocks(f, 0, unMinusBig), 66);
        check("store integer", f, 8, 0, storeClocks(f, 0, extendedOf(kPlusZero, false)), 18);
        check("store integer", f, 9, 0, storeClocks(f, 0, extendedOf(kPlusInf, false)), 24);
        check("store integer", f, 10, 0, storeClocks(f, 0, extendedOf(kMinusInf, false)), 26);
        check("store integer", f, 11, 0, storeClocks(f, 0, extendedOf(kQnan, false)), 24);
        check("store integer", f, 12, 0, storeClocks(f, 0, extendedOf(kSnan, false)), 24);
    }
    const int reals[] = {kSingleF, kDoubleF, kExtendedF};
    for (int f : reals) {
        check("store real", f, 0, 0, storeClocks(f, 0, extendedOf(kPlusZero, false)), 16);
        check("store real", f, 1, 0, storeClocks(f, 0, extendedOf(kMinusInf, false)), f == kExtendedF ? 16 : 18);
        check("store real", f, 2, 0, storeClocks(f, 0, extendedOf(kQnan, false)), 22);
        check("store real", f, 3, 0, storeClocks(f, 0, extendedOf(kSnan, false)), 24);
    }
    check("store X", 0, 0, 0, storeClocks(kExtendedF, 0, one), 18);
    check("store X", 1, 0, 0, storeClocks(kExtendedF, 0, unOne), 26);
    check("store X", 2, 0, 0, storeClocks(kExtendedF, 0, extendedOf(kDenormalized, false)), 56);
    check("store X", 3, 0, 0, storeClocks(kExtendedF, 0, {1, kTopBit >> 1}), 26);
    check("store X", 4, 0, 0, storeClocks(kExtendedF, 0, {1, kTopBit >> 2}), 56);
    const int packed[] = {kPackedF, 7};
    for (int f : packed) {
        check("store P", f, 0, 0, storeClocks(f, 0, one, 17), 1942);
        check("store P", f, 1, 0, storeClocks(f, 0, unOne, 17), 1942);
        check("store P", f, 2, 0, storeClocks(f, 0, extendedOf(kMinusZero, false), 17), 24);
        check("store P", f, 3, 0, storeClocks(f, 0, extendedOf(kPlusInf, false), 17), 24);
        check("store P", f, 4, 0, storeClocks(f, 0, extendedOf(kQnan, false), 17), 28);
        check("store P", f, 5, 0, storeClocks(f, 0, extendedOf(kSnan, false), 17), 30);
    }
    for (int mode = 0; mode < 4; mode++) {
        const bool up = mode == 0 || mode == 3;
        const int directed = mode >= 2 ? 2 : 0;
        const uint32_t fpcr = (uint32_t)mode << 4;
        for (int f = kSingleF; f <= kDoubleF; f += kDoubleF - kSingleF) {
            const int range = f == kSingleF ? 127 : 1023;
            const uint16_t top = (uint16_t)(0x3fff + range), bottom = (uint16_t)(0x3fff - range);
            for (int un = 0; un < 2; un++) { // the same values, normalized and not normalized
                const uint16_t e = (uint16_t)un;
                const int more = 10 * un;
                const uint64_t ones = un ? kOnes >> 1 : kOnes, unit = kTopBit >> un;
                const Extended n = {(uint16_t)(0x3fff + e), unit}, carry = {(uint16_t)(0x3fff + e), ones};
                const Extended over = {(uint16_t)(top + 1 + e), unit}, edge = {(uint16_t)(top + e), ones};
                const Extended under = {(uint16_t)(bottom + e), unit};
                const Extended below = {(uint16_t)(bottom + e), ones};
                check("store", mode, f, un, storeClocks(f, fpcr, n), 38 + more);
                check("store carry", mode, f, un, storeClocks(f, fpcr, carry), (up ? 42 : 38) + more);
                check("store over", mode, f, un, storeClocks(f, fpcr, over), 44 + directed + more);
                check("store edge", mode, f, un, storeClocks(f, fpcr, edge), (up ? 48 + directed : 38) + more);
                check("store under", mode, f, un, storeClocks(f, fpcr, under), 66 + more);
                check("store below", mode, f, un, storeClocks(f, fpcr, below), (up ? 70 : 66) + more);
            }
        }
    }
}

// Table 8-2, the typical times with an MC68020: FPm, integer, single, double, extended, packed. The rest of the total
// is the start and the transfer: 17 - 6 clocks from a register (Table 8-9), and from memory 17 and the times of Table
// 8-11 less 8 or, for double, 6. The table has the time of a negative integer.
void testTypical() {
    const struct {
        int operation;
        const char* name;
        int total[6];
    } kTypical[] = {
        {0x18, "FABS", {35, 62, 54, 60, 58, 872}},           {0x1c, "FACOS", {625, 652, 644, 650, 648, 1462}},
        {0x22, "FADD", {51, 80, 72, 78, 76, 888}},           {0x0c, "FASIN", {581, 608, 600, 606, 604, 1418}},
        {0x0a, "FATAN", {403, 430, 422, 428, 426, 1240}},    {0x0d, "FATANH", {693, 720, 712, 718, 716, 1530}},
        {0x38, "FCMP", {33, 62, 54, 60, 58, 870}},           {0x1d, "FCOS", {391, 418, 410, 416, 414, 1228}},
        {0x19, "FCOSH", {607, 634, 626, 632, 630, 1444}},    {0x20, "FDIV", {103, 132, 124, 130, 128, 940}},
        {0x10, "FETOX", {497, 524, 516, 522, 520, 1334}},    {0x08, "FETOXM1", {545, 572, 564, 570, 568, 1382}},
        {0x1f, "FGETMAN", {31, 58, 50, 56, 54, 868}},        {0x21, "FMOD", {70, 99, 91, 97, 95, 907}},
        {0x00, "FMOVE", {33, 60, 52, 58, 56, 870}},          {0x23, "FMUL", {71, 100, 92, 98, 96, 908}},
        {0x1a, "FNEG", {35, 62, 54, 60, 58, 872}},           {0x25, "FREM", {100, 129, 121, 127, 125, 937}},
        {0x26, "FSCALE", {41, 70, 62, 68, 66, 878}},         {0x24, "FSGLDIV", {69, 98, 90, 96, 94, 906}},
        {0x27, "FSGLMUL", {59, 88, 80, 86, 84, 896}},        {0x0e, "FSIN", {391, 418, 410, 416, 414, 1228}},
        {0x30, "FSINCOS", {451, 478, 470, 476, 474, 1288}},  {0x02, "FSINH", {687, 714, 706, 712, 710, 1524}},
        {0x28, "FSUB", {51, 80, 72, 78, 76, 888}},           {0x0f, "FTAN", {473, 500, 492, 498, 496, 1310}},
        {0x09, "FTANH", {661, 688, 680, 686, 684, 1498}},    {0x12, "FTENTOX", {567, 594, 586, 592, 590, 1404}},
        {0x3a, "FTST", {33, 60, 52, 58, 56, 870}},           {0x11, "FTWOTOX", {567, 594, 586, 592, 590, 1404}},
        // Operands that must be positive
        {0x14, "FLOGN", {525, 552, 544, 550, 548, 1362}},    {0x06, "FLOGNP1", {571, 598, 590, 596, 594, 1408}},
        {0x15, "FLOG10", {581, 608, 600, 606, 604, 1418}},   {0x16, "FLOG2", {581, 608, 600, 606, 604, 1418}},
        {0x04, "FSQRT", {107, 134, 126, 132, 130, 944}},
        // FGETEXP with a positive exponent, FINT with a fraction
        {0x1e, "FGETEXP", {45, 72, 64, 70, 68, 882}},        {0x01, "FINT", {55, 82, 74, 80, 78, 892}},
        {0x03, "FINTRZ", {55, 82, 74, 80, 78, 892}},
    };
    const int formats[6] = {kRegister, kLong, kSingleF, kDoubleF, kExtendedF, kPackedF};
    const int transfer[6] = {17 - 6, 17 + 19 - 8, 17 + 19 - 8, 17 + 25 - 6, 17 + 31 - 8, 17 + 31 - 8};
    for (const auto& t : kTypical) {
        const bool exponent = t.operation == 0x1e, fraction = t.operation == 0x01 || t.operation == 0x03;
        const int o = t.operation;
        const bool positive = o == 0x14 || o == 0x06 || o == 0x15 || o == 0x16 || o == 0x04;
        for (int i = 0; i < 6; i++) {
            if (fraction && i == 1) continue; // an integer has no fraction
            uint32_t data[3] = {};
            Extended x = extendedOf(kPlus, false);
            if (exponent) x.signExp = 0x4000;
            operand(formats[i], kPlus, false, data);
            if (exponent) {
                if (i == 1) data[0] = (uint32_t)-3;
                if (i == 2 || i == 3) data[0] = 0x40000000;
                if (i == 4) data[0] = 0x40000000;
                if (i == 5) data[0] = 3;
            } else if (i == 1) {
                data[0] = positive ? 2 : 0xffffffff;
            }
            prepare(0, extendedOf(i == 1 && t.operation == 0x38 ? kMinus : kPlus, false), x);
            const int more = i == 1 && positive ? 2 : 0;
            check(t.name, i, 0, 0, transfer[i] + (long)operate(t.operation, formats[i], data) + more, t.total[i]);
        }
    }
    uint32_t data[3];
    prepare(0, extendedOf(kPlus, false), extendedOf(kPlus, false));
    check("FMOVECR", 0, 0, 0, 11 + (long)run(0x5c80, data), 29);
}

void testOthers() {
    uint32_t data[3] = {0, 0, 0};
    for (int precision = 0; precision < 4; precision++) {
        prepare((uint32_t)precision << 6, extendedOf(kPlus, false), extendedOf(kPlus, false));
        check("FMOVECR", precision, 0, 0, run(0x5c80, data), precision == 1 || precision == 2 ? 26 : 18);
    }
    // Commands without arithmetic, also after one that took time
    check("control", 0, 0, 0, run(0xa400, data), 0);
    run(0x5c80, data);
    check("illegal", 0, 0, 0, run(0x2000, data), 0);
    run(0x5c80, data);
    check("FMOVEM", 0, 0, 0, run(0xf0ff, data), 0);
    // An exception with a trap: the instruction takes its time, and the next one is not executed
    prepare(0x0400, extendedOf(kPlus, false), extendedOf(kPlusZero, false));
    check("trap", 0, 0, 0, operate(0x20, kRegister, data), 16 + 20);
    check("trap", 1, 0, 0, operate(0x20, kRegister, data), 0);
    prepare(0, extendedOf(kPlus, false), extendedOf(kPlus, false));
    run(0x5c80, data);
    fpu.reset();
    check("reset", 0, 0, 0, fpu.clocks(), 0);
}

// No instruction takes longer than what Mc68881::loadState() accepts, with the clocks that an operand needs besides
// (UM 8-24)
void testMaximum() {
    const Extended large = {0x7ffe, kOnes}, tiny = {0, 1}, reduced = {0x4010, kTopBit};
    uint32_t longest = 0, data[3];
    const auto add = [&longest](uint32_t clocks) { longest = clocks > longest ? clocks : longest; };
    for (uint32_t fpcr = 0; fpcr < 0x100; fpcr += 0x10) {
        for (int src = 0; src < kTypes + 3; src++) {
            const Extended extra = src == kTypes ? large : src == kTypes + 1 ? tiny : reduced;
            const Extended x = src < kTypes ? extendedOf(src, false) : extra;
            for (int operation = 0; operation < 0x40; operation++) {
                for (int dst = 0; dst < kTypes; dst++) {
                    for (int format = 0; format < 8; format++) {
                        if (format != kRegister && (src >= kTypes || !operand(format, src, false, data))) continue;
                        prepare(fpcr, extendedOf(dst, false), x);
                        add(operate(operation, format, data) + 5);
                    }
                }
            }
            for (int format = 0; format < 8; format++) add(storeClocks(format, fpcr, x, 17));
        }
        prepare(fpcr, tiny, tiny);
        add(run(0x5c80, data)); // FMOVECR
    }
    check("maximum", 0, 0, 0, longest, 1942); // FMOVE.P to memory
}

} // namespace

int main() {
    testDyadic();
    testMonadic();
    testMonadicInput();
    testValues();
    testRounding();
    testStores();
    testTypical();
    testOthers();
    testMaximum();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("%d checks OK\n", checks);
    return 0;
}
