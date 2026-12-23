// yac68k: what the FPUs on the chip of the MC68040 and MC68060 do alike: which operations they have, and the arithmetic
// of an instruction. static: with a single caller in each file the compiler can inline them.
#pragma once
#include "fpu_internal.h"

namespace m68k {
namespace fpu {
namespace onchip {

// Formats in bits 12-10 of the command word
const int kPacked = 3, kPackedDynamic = 7;

// Bits 6-0 of the command word
enum { kFmove = 0x00, kFint = 0x01, kFintrz = 0x03, kFsqrt = 0x04, kFabs = 0x18, kFneg = 0x1a, kFdiv = 0x20,
       kFadd = 0x22, kFmul = 0x23, kFsgldiv = 0x24, kFsglmul = 0x27, kFsub = 0x28, kFcmp = 0x38, kFtst = 0x3a };

enum Support : uint8_t { kNone, kSoftware, kHardware };

// The operations of the MC68040. A code that is not an instruction of the MC68881 is not one here either (68040UM
// 9-20). $00 to $3F: 68040UM Table 9-10 and PRM Table 5-1; FSGLDIV and FSGLMUL are in the hardware by both, in contrast
// to 68040UM Table 9-11.
static inline Support support040(int operation) {
    static const uint8_t kSupport[64] = {
        2, 1, 1, 1, 2, 0, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, // FMOVE, FSQRT
        1, 1, 1, 0, 1, 1, 1, 0, 2, 1, 2, 0, 1, 1, 1, 1, // FABS, FNEG
        2, 1, 2, 2, 2, 1, 1, 2, 2, 0, 0, 0, 0, 0, 0, 0, // FDIV, FADD, FMUL, FSGLDIV, FSGLMUL, FSUB
        1, 1, 1, 1, 1, 1, 1, 1, 2, 0, 2, 0, 0, 0, 0, 0, // FCMP, FTST
    };
    if (operation < 0x40) return (Support)kSupport[operation];
    // With rounding to single (bit 2 clear) or double precision: FSMOVE and FSSQRT are $40 and $41, the others have
    // bit 6 set in the code of the operation
    switch (operation & ~4) {
    case 0x40:
    case 0x41:
    case 0x58:
    case 0x5a:
    case 0x60:
    case 0x62:
    case 0x63:
    case 0x68: return kHardware;
    default: return kNone;
    }
}

// The operation without the forced precision
static inline int baseOperation(int operation) {
    if (operation < 0x40) return operation;
    operation &= ~0x44;
    return operation == 1 ? kFsqrt : operation;
}

static inline Precision precisionOf(int operation, uint32_t fpcr) {
    if (operation < 0x40) return (Precision)(fpcr >> 6 & 3);
    return operation & 4 ? kDouble : kSingle;
}

// Whether the instruction reads the destination register: FADD and so on, FCMP, and FMOD, FREM, FSCALE
static inline bool readsDestination(int base) { return (base >= 0x20 && base <= 0x28) || base == kFcmp; }

// Denormalized, or unnormalized: also a mantissa of 0 with an exponent that is not 0
static inline bool isUnsupported(Extended x) {
    const int exp = x.signExp & 0x7fff;
    return exp != detail::kMaxExp && !(x.mant & detail::kTop) && (x.mant || exp);
}

} // namespace onchip
} // namespace fpu
} // namespace m68k
