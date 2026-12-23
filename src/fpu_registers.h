// yac68k: the short functions of FpuRegisters (yac68k/detail/fpu.h), for inlining into the FPUs that use them
#pragma once
#include "fpu_arith.h"

namespace m68k {
namespace fpu {

// Bits 12-10 of the command word as a list of control registers
enum { kSelectFpcr = 4, kSelectFpsr = 2, kSelectFpiar = 1 };

// An empty list means FPIAR (UM 4-127)
inline int controlList(uint16_t word) {
    const int list = word >> 10 & 7;
    return list ? list : kSelectFpiar;
}

// The bytes of an operand, for the format in bits 12-10 of a command word
inline uint8_t formatLength(int format) {
    // Indexed by the source or destination format (UM Tables 4-14 and 4-15): L, S, X, P, W, D, B, P with Dn
    static const uint8_t kLength[8] = {4, 4, 12, 12, 2, 8, 1, 12};
    return kLength[format];
}

inline void FpuRegisters::decodeMove(Command& c) {
    const uint16_t word = c.word;
    const int format = word >> 10 & 7;
    const bool out = (word & 0x2000) != 0;
    switch (word >> 13) {
    case 3: // FMOVE to memory or a data register
        c.transfer = kOperandOut;
        c.length = formatLength(format);
        c.ea = c.length > 4 ? kEaMemoryAlterable : kEaDataAlterable;
        if (format == 7) c.dataRegister = word >> 4 & 7;
        break;
    case 4:
    case 5: { // control registers (UM Table 4-17)
        const int list = controlList(word);
        const int count = (list >> 2) + (list >> 1 & 1) + (list & 1);
        c.transfer = out ? kControlOut : kControlIn;
        c.length = (uint8_t)(4 * count);
        if (count > 1) {
            c.ea = out ? kEaMemoryAlterable : kEaMemory;
        } else if (list == kSelectFpiar) {
            c.ea = out ? kEaAlterable : kEaAny;
        } else {
            c.ea = out ? kEaDataAlterable : kEaData;
        }
        c.passAddress = false;
        break;
    }
    case 6:
    case 7: // FMOVEM of FP registers (UM Table 4-18)
        c.transfer = out ? kRegistersOut : kRegistersIn;
        c.length = 12;
        c.ea = out ? kEaControlAlterable : kEaControl;
        if (word & 0x800) c.dataRegister = word >> 4 & 7;
        c.passAddress = false;
        break;
    default: // 1: undefined
        c.transfer = kIllegal;
        break;
    }
}

inline void FpuRegisters::setExceptions(uint8_t exc) {
    uint32_t accrued = 0;
    if (exc & (kBsun | kSnan | kOperr)) accrued |= 0x80;
    if (exc & kOvfl) accrued |= 0x40;
    if ((exc & kUnfl) && (exc & kInex2)) accrued |= 0x20;
    if (exc & kDz) accrued |= 0x10;
    if (exc & (kInex1 | kInex2 | kOvfl)) accrued |= 0x08;
    fpsr_ = (fpsr_ & ~(uint32_t)0xff00) | (uint32_t)exc << 8 | accrued;
}

inline int FpuRegisters::vectorOf(uint8_t exc) {
    if (exc & kBsun) return kVectorBsun;
    if (exc & kSnan) return kVectorSignalingNan;
    if (exc & kOperr) return kVectorOperandError;
    if (exc & kOvfl) return kVectorOverflow;
    if (exc & kUnfl) return kVectorUnderflow;
    if (exc & kDz) return kVectorDivideByZero;
    return exc ? kVectorInexact : kNoException;
}

} // namespace fpu
} // namespace m68k
