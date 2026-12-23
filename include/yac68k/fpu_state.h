// yac68k: the registers of the FPU as saved in a state (part of Mc68881State, yac68k/mc68881.h)
#pragma once
#include <stdint.h>

namespace m68k {

// A number in extended precision: sign and 15-bit exponent (bias 16383), 64-bit mantissa with an explicit integer bit.
// Unlike x87, exponent 0 has the same bias, so a normalized number may have exponent 0 (PRM Table 1-6).
struct FpuExtended {
    uint16_t signExp;
    uint64_t mant;
};

// The FPU without the state of a dialog. The layout in a file is up to the user.
struct FpuState {
    // Changes when fields are added or their meaning changes. Mc68881State::VERSION then changes too.
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveState() writes VERSION; loadState() checks it
    FpuExtended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    FpuExtended exceptional; // the exceptional operand, which FSAVE stores
    uint8_t pending;         // 1: an exception was not reported yet
    uint8_t used;            // 1: an instruction was executed since the reset
};

} // namespace m68k
