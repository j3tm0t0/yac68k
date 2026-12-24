// Handlers for the floating-point exceptions of an MC68040, an MC68060, or an MC68020 with an MC68881, in the tests of
// the support software: the code around them, and the registers and frames that they see and change.
//
// All handlers begin with the same code, which saves everything on the supervisor stack: FSAVE first (M68040 User's
// Manual 9-39, M68060 User's Manual 6-35), then the integer registers, USP, the control registers and FP0 to FP7. At a
// NOP the test program does the work of the handler. It leaves an image of the registers on the stack, which more code
// loads, with FRESTORE if there is a state frame, and ends in RTE or at another handler.
#pragma once
#include <stdint.h>
#include <string.h>

#include "yac68k/detail/fpu.h"

namespace fpsoftware {

using m68k::fpu::Extended;

// Memory as the CPU sees it, without caches and address translation
class Ram {
public:
    static const uint32_t kSize = 0x20000;
    uint8_t m[kSize];
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) % kSize];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) m[(a + (uint32_t)i) % kSize] = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
};

// --- The code around the handlers

// What the entry code has stored, from the lowest address up, behind the long word for the address of the image and
// space that keeps the image away from it, also if operands go to -(A7). Then the state frame and the exception frame
// follow
const uint32_t kReserved = 132;
enum Offset : uint32_t {
    kNext = 0,       // where the exit code begins
    kFp = 4,         // FP0 to FP7
    kFpcr = 100,
    kFpsr = 104,
    kFpiar = 108,
    kUsp = 112,
    kIntegers = 116, // D0 to D7, A0 to A6
    kState = 176
};

const uint16_t kEntryCode[] = {
    0xf327,         // FSAVE -(A7)
    0x48e7, 0xfffe, // MOVEM.L D0-D7/A0-A6,-(A7)
    0x4e68,         // MOVE USP,A0
    0x2f08,         // MOVE.L A0,-(A7)
    0xf227, 0xbc00, // FMOVEM.L FPCR/FPSR/FPIAR,-(A7)
    0xf227, 0xe0ff, // FMOVEM.X FP0-FP7,-(A7)
    0x42a7,         // CLR.L -(A7): kNext
    0x4fef, 0xff7c, // LEA -132(A7),A7
    0x4e71,         // NOP: here the handler works
    0x2e57,         // MOVEA.L (A7),A7: the image that it has left
    0x4e75          // RTS: to the exit code
};
const uint32_t kHook = 24; // offset of the NOP
const uint16_t kExitCode[] = {
    0xf21f, 0xd0ff, // FMOVEM.X (A7)+,FP0-FP7
    0xf21f, 0x9c00, // FMOVEM.L (A7)+,FPCR/FPSR/FPIAR
    0x205f,         // MOVEA.L (A7)+,A0
    0x4e60,         // MOVE A0,USP
    0x4cdf, 0x7fff, // MOVEM.L (A7)+,D0-D7/A0-A6
    0xf35f,         // FRESTORE (A7)+, or NOP if the state frame was discarded
    0x4e75,         // RTS: to an RTE or another handler
    0x4e73          // RTE
};
const uint32_t kExitRte = 20;

inline void putCode(Ram& ram, uint32_t at, const uint16_t* words, int count) {
    for (int i = 0; i < count; i++) ram.put(at + 2 * (uint32_t)i, 2, words[i]);
}

// The pieces of code: an entry for each set of handlers, and the two exits
struct Code {
    uint32_t entry, restore, discard;
    void install(Ram& ram, uint32_t at) {
        entry = at;
        restore = at + 0x20;
        discard = at + 0x40;
        putCode(ram, entry, kEntryCode, sizeof kEntryCode / 2);
        putCode(ram, restore, kExitCode, sizeof kExitCode / 2);
        putCode(ram, discard, kExitCode, sizeof kExitCode / 2);
        ram.put(discard + 16, 2, 0x4e71);
    }
};

inline Extended readExtended(const Ram& ram, uint32_t a) {
    return Extended{(uint16_t)ram.get(a, 2), (uint64_t)ram.get(a + 4, 4) << 32 | ram.get(a + 8, 4)};
}
inline void writeExtended(Ram& ram, uint32_t a, Extended x) {
    ram.put(a, 4, (uint32_t)x.signExp << 16);
    ram.put(a + 4, 4, (uint32_t)(x.mant >> 32));
    ram.put(a + 8, 4, (uint32_t)x.mant);
}

// The registers and frames on the stack, which a handler reads, changes and writes back
struct Image {
    Extended fp[8];
    uint32_t fpcr, fpsr, fpiar, usp, integers[15];
    uint32_t state[25] = {}; // the state frame
    int stateLength;
    uint32_t at;        // of the exception frame
    uint16_t sr;
    uint32_t pc;
    int format, vector;
    uint32_t address;   // of the formats $2 and $3

    // sp: A7 at the NOP of the entry code
    void load(const Ram& ram, uint32_t sp, int longs) {
        sp += kReserved;
        for (uint32_t i = 0; i < 8; i++) fp[i] = readExtended(ram, sp + kFp + 12 * i);
        fpcr = ram.get(sp + kFpcr, 4);
        fpsr = ram.get(sp + kFpsr, 4);
        fpiar = ram.get(sp + kFpiar, 4);
        usp = ram.get(sp + kUsp, 4);
        for (uint32_t i = 0; i < 15; i++) integers[i] = ram.get(sp + kIntegers + 4 * i, 4);
        stateLength = longs;
        for (int i = 0; i < longs; i++) state[i] = ram.get(sp + kState + 4 * (uint32_t)i, 4);
        at = sp + kState + 4 * (uint32_t)longs;
        sr = (uint16_t)ram.get(at, 2);
        pc = ram.get(at + 2, 4);
        format = (int)(ram.get(at + 6, 2) >> 12);
        vector = (int)(ram.get(at + 6, 2) & 0xfff) / 4;
        address = format ? ram.get(at + 8, 4) : 0;
    }
    // Writes everything below the exception frame, whose size stays, and tells the entry code at sp where it is.
    // to: the handler or RTE after the exit code
    void store(Ram& ram, uint32_t sp, const Code& code, bool restore, uint32_t to) const {
        ram.put(at, 2, sr);
        ram.put(at + 2, 4, pc);
        ram.put(at + 6, 2, (uint32_t)(format << 12 | vector * 4));
        if (format == 2 || format == 3) ram.put(at + 8, 4, address);
        ram.put(at - 4, 4, to);
        uint32_t a = at - 4;
        if (restore) {
            a -= 4 * (uint32_t)stateLength;
            for (int i = 0; i < stateLength; i++) ram.put(a + 4 * (uint32_t)i, 4, state[i]);
        }
        a -= kState;
        ram.put(sp, 4, a);
        ram.put(a + kNext, 4, restore ? code.restore : code.discard);
        for (uint32_t i = 0; i < 8; i++) writeExtended(ram, a + kFp + 12 * i, fp[i]);
        ram.put(a + kFpcr, 4, fpcr);
        ram.put(a + kFpsr, 4, fpsr);
        ram.put(a + kFpiar, 4, fpiar);
        ram.put(a + kUsp, 4, usp);
        for (uint32_t i = 0; i < 15; i++) ram.put(a + kIntegers + 4 * i, 4, integers[i]);
    }
    // The trace exception that the instruction would have caused (M68040 User's Manual 8-20): a frame of the same
    // size
    void makeTrace() {
        format = 2;
        vector = 9;
        address = fpiar;
    }
};

// --- Instructions

enum : uint32_t { kSnan = 0x4000, kOperr = 0x2000, kOvfl = 0x1000, kUnfl = 0x800, kDz = 0x400, kInex2 = 0x200,
                  kInex1 = 0x100 }; // in FPSR and FPCR

// The instruction of the MC68881 for an operation code, and its precision (PRM: FSADD, FDADD and so on)
inline int plainOperation(int op, int& precision) {
    if (op < 0x40) return op;
    precision = op & 4 ? 2 : 1;
    op &= ~4;
    switch (op) {
    case 0x40: return 0x00;
    case 0x41: return 0x04;
    case 0x58: return 0x18;
    case 0x5a: return 0x1a;
    case 0x60: return 0x20;
    case 0x62: return 0x22;
    case 0x63: return 0x23;
    default: return 0x28;
    }
}

} // namespace fpsoftware
