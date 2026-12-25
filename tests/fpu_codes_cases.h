// Literal cases for the condition codes of an instruction that causes an exception, with FPSR before and after it. The
// same table is for the MC68881 and MC68882 (fpu_test.cpp, mc68881_test.cpp), the MC68040 (fpu_040_test.cpp) and the
// MC68060 (fpu_060_test.cpp). All values are worked out by hand from the manuals:
// - UM881: MC68881/MC68882 User's Manual, UM40: M68040 User's Manual, UM60: M68060 User's Manual
//
// The codes are "set at the end of all arithmetic instructions" from the data type of the result (UM881 2-4, 4-14; UM40
// 9-4, 9-16; UM60 6-5, 6-16). So they are those of the result without the trap also after an enabled SNAN, OPERR or DZ,
// which leaves the FP register unchanged (UM881 6-7, 6-8, 6-13; UM40 9-27, 9-30, 9-36; UM60 6-26, 6-28, 6-33), and
// after INEX on an MC68060 with the source in memory, which does not store the result (UM60 C-19).
//
// Choice: the codes stay with OVFL and UNFL on the MC68040 and MC68060, where software makes the result (UM40 9-31,
// 9-34; UM60 C-16), and with the vectors 11 and 55, where nothing was calculated.
#pragma once
#include <stdint.h>

#include "yac68k/detail/fpu.h"

namespace fpu_codes {

using m68k::fpu::Extended;

struct Want {
    int vector;     // of the exception, also if a later instruction reports it; or 0
    uint32_t after; // FPSR
    bool stored;    // the result is in the FP register
};

struct Case {
    const char* name;
    uint16_t word;     // command word. The source is FP1 or `data`, the destination FP2
    Extended dst, src; // FP2, FP1
    uint32_t data[3];
    uint32_t fpcr, before; // before: FPSR, with codes that differ from those of the result
    Want mc68881, mc68040, mc68060;
    Extended result; // where it is stored
};

const uint64_t kTop = 0x8000000000000000ULL;
const Extended kPlusOne = {0x3fff, kTop}, kMinusOne = {0xbfff, kTop}, kThree = {0x4000, 0xc000000000000000ULL};
const Extended kPlusZero = {0, 0}, kMinusZero = {0x8000, 0}, kPlusInf = {0x7fff, 0}, kMinusInf = {0xffff, 0};
const Extended kPlusSnan = {0x7fff, 0x8000000000000001ULL}, kMinusSnan = {0xffff, 0x8000000000000001ULL};
const Extended kNone = {0, 0};

const uint16_t kFp = 1 << 10 | 2 << 7;                                                          // FP1,FP2
const uint16_t kLong = 0x4000 | 2 << 7, kSingle = 0x4400 | 2 << 7, kExtended = 0x4800 | 2 << 7; // <ea>,FP2
const uint16_t kOut = 0x6000 | 1 << 7;                                                          // FMOVE.L FP1,<ea>

#define SAME(vector, after, stored) {vector, after, stored}, {vector, after, stored}, {vector, after, stored}

const Case kCases[] = {
    // The FPSR that Motorola's test for the first three has: $09004080, $01002080, $02000410
    {"FADD, negative signaling NAN", kFp | 0x22, kPlusOne, kMinusSnan, {0, 0, 0}, 0x4000, 0x06000000,
     SAME(54, 0x09004080, false), kNone},
    {"FSQRT of -1", kFp | 0x04, kPlusOne, kMinusOne, {0, 0, 0}, 0x2000, 0x0e000000, SAME(52, 0x01002080, false), kNone},
    {"FDIV, 1 / 0", kFp | 0x20, kPlusOne, kPlusZero, {0, 0, 0}, 0x0400, 0x0d000000, SAME(50, 0x02000410, false), kNone},

    // SNAN. The result is the NAN itself, with its sign, and that of the destination if both are NANs (UM881 4-13). All
    // operations handle NANs in the same way, so also FCMP and FTST
    {"FADD, signaling NAN", kFp | 0x22, kPlusOne, kPlusSnan, {0, 0, 0}, 0x4000, 0x0e5aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FMUL, negative signaling NAN in the destination", kFp | 0x23, kMinusSnan, kPlusOne, {0, 0, 0}, 0x4000, 0x065aff00,
     SAME(54, 0x095a4080, false), kNone},
    {"FSUB, two signaling NANs", kFp | 0x28, kPlusSnan, kMinusSnan, {0, 0, 0}, 0x4000, 0x0e5aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FMOVE, signaling NAN, everything enabled", kFp | 0x00, kPlusOne, kPlusSnan, {0, 0, 0}, 0xff00, 0x005aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FMOVE.S, negative signaling NAN", kSingle | 0x00, kPlusOne, kPlusOne, {0xff800001, 0, 0}, 0x4000, 0x065aff00,
     SAME(54, 0x095a4080, false), kNone},
    {"FMOVE.X, signaling NAN", kExtended | 0x00, kPlusOne, kPlusOne, {0x7fff0000, 0x80000000, 1}, 0x4000, 0x0e5aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FCMP, signaling NAN", kFp | 0x38, kPlusOne, kPlusSnan, {0, 0, 0}, 0x4000, 0x0e5aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FCMP, negative signaling NAN", kFp | 0x38, kPlusOne, kMinusSnan, {0, 0, 0}, 0x4000, 0x065aff00,
     SAME(54, 0x095a4080, false), kNone},
    {"FTST, signaling NAN", kFp | 0x3a, kMinusOne, kPlusSnan, {0, 0, 0}, 0x4000, 0x0e5aff00,
     SAME(54, 0x015a4080, false), kNone},
    {"FTST.S, negative signaling NAN", kSingle | 0x3a, kPlusOne, kPlusOne, {0xff800001, 0, 0}, 0x4000, 0x065aff00,
     SAME(54, 0x095a4080, false), kNone},
    {"FADD, negative signaling NAN, not enabled", kFp | 0x22, kPlusOne, kMinusSnan, {0, 0, 0}, 0xbf00, 0x065aff00,
     SAME(0, 0x095a4080, true), {0xffff, 0xc000000000000001ULL}},

    // OPERR. The result is a NAN with all bits of the mantissa set (UM881 6-8, UM40 9-29). The manuals do not name its
    // sign: positive, as in $01002080
    {"FMUL, 0 * -infinity", kFp | 0x23, kPlusZero, kMinusInf, {0, 0, 0}, 0x2000, 0x0e5aff00,
     SAME(52, 0x015a2080, false), kNone},
    {"FSUB, infinity - infinity", kFp | 0x28, kPlusInf, kPlusInf, {0, 0, 0}, 0xff00, 0x025aff00,
     SAME(52, 0x015a2080, false), kNone},
    {"FDIV.L, 0 / 0", kLong | 0x20, kPlusZero, kPlusOne, {0, 0, 0}, 0x2400, 0x045aff00,
     SAME(52, 0x015a2080, false), kNone},
    {"FDIV, 0 / 0, not enabled", kFp | 0x20, kPlusZero, kPlusZero, {0, 0, 0}, 0xdf00, 0x0e5aff00,
     SAME(0, 0x015a2080, true), {0x7fff, ~(uint64_t)0}},

    // DZ. An infinity whose sign is the exclusive OR of the signs (UM881 6-13, UM40 9-36, UM60 6-33)
    {"FDIV, -1 / 0", kFp | 0x20, kMinusOne, kPlusZero, {0, 0, 0}, 0x0400, 0x055aff00,
     SAME(50, 0x0a5a0410, false), kNone},
    {"FSGLDIV, 1 / -0", kFp | 0x24, kPlusOne, kMinusZero, {0, 0, 0}, 0xff00, 0x055aff00,
     SAME(50, 0x0a5a0410, false), kNone},
    {"FDIV, -1 / -0", kFp | 0x20, kMinusOne, kMinusZero, {0, 0, 0}, 0x0400, 0x0d5aff00,
     SAME(50, 0x025a0410, false), kNone},
    {"FDIV.L, -1 / 0", kLong | 0x20, kMinusOne, kPlusOne, {0, 0, 0}, 0x0400, 0x055aff00,
     SAME(50, 0x0a5a0410, false), kNone},
    {"FDIV, -1 / 0, not enabled", kFp | 0x20, kMinusOne, kPlusZero, {0, 0, 0}, 0xfb00, 0x055aff00,
     SAME(0, 0x0a5a0410, true), kMinusInf},

    // INEX: -1 / 3 and 1 / 3
    {"FDIV, -1 / 3", kFp | 0x20, kMinusOne, kThree, {0, 0, 0}, 0x0200, 0x075aff00,
     SAME(49, 0x085a0208, true), {0xbffd, 0xaaaaaaaaaaaaaaabULL}},
    {"FDIV.L, -1 / 3", kLong | 0x20, kMinusOne, kPlusOne, {3, 0, 0}, 0x0200, 0x075aff00,
     {49, 0x085a0208, true}, {49, 0x085a0208, true}, {49, 0x085a0208, false}, {0xbffd, 0xaaaaaaaaaaaaaaabULL}},
    {"FDIV.X, 1 / 3", kExtended | 0x20, kPlusOne, kPlusOne, {0x40000000, 0xc0000000, 0}, 0x0200, 0x0f5aff00,
     {49, 0x005a0208, true}, {49, 0x005a0208, true}, {49, 0x005a0208, false}, {0x3ffd, 0xaaaaaaaaaaaaaaabULL}},
    {"FDIV.L, -1 / 3, not enabled", kLong | 0x20, kMinusOne, kPlusOne, {3, 0, 0}, 0xfc00, 0x075aff00,
     SAME(0, 0x085a0208, true), {0xbffd, 0xaaaaaaaaaaaaaaabULL}},

    // OVFL and UNFL. The MC68881 stores the result with the trap (UM881 6-9, 6-12), the others leave it to software
    {"FMUL, -2^16384", kFp | 0x23, {0x7ffe, kTop}, {0xc000, kTop}, {0, 0, 0}, 0x1000, 0x055aff00,
     {53, 0x0a5a1048, true}, {53, 0x055a1048, false}, {53, 0x055a1048, false}, kMinusInf},
    {"FMUL, -2^16384, INEX2 enabled", kFp | 0x23, {0x7ffe, kTop}, {0xc000, kTop}, {0, 0, 0}, 0x0200, 0x055aff00,
     {49, 0x0a5a1048, true}, {53, 0x055a1048, false}, {53, 0x055a1048, false}, kMinusInf},
    {"FMUL, -2^16384, not enabled", kFp | 0x23, {0x7ffe, kTop}, {0xc000, kTop}, {0, 0, 0}, 0, 0x055aff00,
     {0, 0x0a5a1048, true}, {53, 0x055a1048, false}, {53, 0x055a1048, false}, kMinusInf},
    {"FMUL, -2^-16392", kFp | 0x23, {0x0001, kTop}, {0xbfff - 10, kTop}, {0, 0, 0}, 0x0800, 0x075aff00,
     {51, 0x085a0800, true}, {51, 0x075a0800, false}, {51, 0x075a0800, false}, {0x8000, kTop >> 9}},
    {"FMUL, -2^-16392, not enabled", kFp | 0x23, {0x0001, kTop}, {0xbfff - 10, kTop}, {0, 0, 0}, 0, 0x075aff00,
     {0, 0x085a0800, true}, {51, 0x075a0800, false}, {51, 0x075a0800, false}, {0x8000, kTop >> 9}},

    // Vectors 55 and 11: only the MC68881 calculates something
    {"FADD, denormalized", kFp | 0x22, {0x8000, kTop >> 1}, {0x8000, kTop >> 1}, {0, 0, 0}, 0xff00, 0x075aff00,
     {0, 0x085a0000, true}, {55, 0x075a0000, false}, {55, 0x075a0000, false}, {0x8000, kTop}},
    {"FSIN of -0", kFp | 0x0e, kPlusOne, kMinusZero, {0, 0, 0}, 0xff00, 0x035aff00,
     {0, 0x0c5a0000, true}, {11, 0x035a0000, false}, {11, 0x035a0000, false}, kMinusZero},

    // The quotient byte belongs to the result: it stays with the register
    {"FREM, signaling NAN", kFp | 0x25, kPlusOne, kPlusSnan, {0, 0, 0}, 0x4000, 0x0e5aff00,
     {54, 0x015a4080, false}, {11, 0x0e5a0000, false}, {11, 0x0e5a0000, false}, kNone},
    {"FMOD, 1 by 0", kFp | 0x21, kPlusOne, kPlusZero, {0, 0, 0}, 0x2000, 0x0e5aff00,
     {52, 0x015a2080, false}, {11, 0x0e5a0000, false}, {11, 0x0e5a0000, false}, kNone},

    // FMOVE to memory does not affect the codes (UM881 2-4, UM40 9-4, UM60 6-5)
    {"FMOVE.L to memory, signaling NAN", kOut, kPlusOne, kMinusSnan, {0, 0, 0}, 0x4000, 0x065aff00,
     SAME(54, 0x065a4080, false), kNone},
    {"FMOVE.L to memory, infinity", kOut, kPlusOne, kMinusInf, {0, 0, 0}, 0x2000, 0x055aff00,
     SAME(52, 0x055a2080, false), kNone},
};
#undef SAME

} // namespace fpu_codes
