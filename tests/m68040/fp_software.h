// A small floating-point support package for the MC68040, for the tests: it finishes the FP instructions that the
// hardware leaves to software, so that a program gets the results of an MC68881.
//
// Written only from the M68040 User's Manual (UM), section 9, and the M68000 Family Programmer's Reference Manual
// (PRM). No code of Motorola's package or of an emulator was read or used.
//
// How it works. All vectors of the package lead to the entry code of fp_software_image.h, and Package::handle() does
// the work. It knows nothing but A7, and sees only memory: what the entry code and the exception have stored, the
// operation word at FPIAR and the vector table of the user.
//
// The arithmetic is that of the library's MC68881 (m68k::fpu::Fpu). Overflow, underflow and the integers that FMOVE
// stores after an exception are calculated here, from the intermediate result in the frame.
//
// Exceptions that the program has enabled go to the user's handler, as UM 9-24 to 9-38 describe:
// - unimplemented instruction: the exceptional state goes back into the FPU, and the next FP instruction reports it
//   (UM 9-22). CMDREG1B has the code of the instruction (UM 9-47, note), which tells the package that it is complete
// - all others: at once, with the stack frame of the hardware
//
// Choices, where the manual is open or contradicts itself:
// - UM 9-23 describes the end of an instruction with an unsupported operand without a report of arithmetic exceptions,
//   and refers to Motorola's package for that. Here they are reported at once, because the exception for the operand
//   came where an MC68881 would report them: before the next FP instruction, or after FMOVE to memory
// - an exception that the software has found is an E1 exception in the state frame, whatever the instruction. UM 9-47
//   leaves both CMDREG1B and CMDREG3B open. For OVFL, UNFL and INEX, FPTEMP has the intermediate result as Table 9-16
//   says, but rounded to extended precision; if only INEX is reported, the rounded result
// - an enabled SNAN leaves an FP register alone. UM 9-27 says so, and 9-28 that the handler stores a nonsignaling NAN.
//   The MC68881 leaves the register alone (its User's Manual, 6-7). The condition codes are those of the result that
//   the register does not get, as the hardware sets them at the end of every operation (UM 9-4)
#pragma once
#include "../fp_software_image.h"

namespace software040 {

using namespace fpsoftware;

inline int stateLongs(uint32_t format) { // UM Figure 9-10: 4, 4, 52 and 100 bytes
    return format >> 8 == 0 || format == 0x4100 ? 1 : format == 0x4130 ? 13 : format == 0x4160 ? 25 : 0;
}

// --- The state frame (UM Figure 9-10, 9-42 to 9-47)

class StateFrame {
public:
    explicit StateFrame(Image& i) : w_(i.stateLength == 25 ? i.state + 12 : i.state), busy_(i.state) {}
    uint16_t cmdreg1b() const { return (uint16_t)(w_[4] >> 16); }
    uint16_t cmdreg3b() const { return (uint16_t)(w_[1] >> 16 & 0x7ff); }
    int stag() const { return (int)(w_[3] >> 29); }
    bool e1() const { return (w_[6] >> 26 & 1) != 0; }
    bool e3() const { return (w_[6] >> 25 & 1) != 0; }
    void clearE3() { w_[6] &= ~((uint32_t)1 << 25); }
    Extended fptemp() const { return extended(w_ + 7); }
    Extended etemp() const { return extended(w_ + 10); }
    // Bits 95 to 0 of a packed source (UM 9-42, 9-43)
    void packed(uint32_t data[3]) const {
        data[0] = w_[9];
        data[1] = w_[11];
        data[2] = w_[12];
    }
    Extended wbtemp() const { return extended(busy_ + 6); }
    int wbExponent() const { // 16 bits with a sign
        return (int)(busy_[6] >> 16 & 0x7fff) - (w_[5] >> 20 & 1 ? 0x8000 : 0);
    }
    int guardRoundSticky() const { return (int)(w_[3] >> 23 & 7); }
    // An exception that was found by the software. T stays as the hardware has set it
    void setException() { w_[6] = (w_[6] & ~((uint32_t)1 << 25)) | (uint32_t)1 << 26; }
    void setIntermediate(Extended x) { // UM Table 9-16
        w_[7] = (uint32_t)x.signExp << 16;
        w_[8] = (uint32_t)(x.mant >> 32);
        w_[9] = (uint32_t)x.mant;
        w_[3] &= 0x1fffffff; // STAG: normalized
    }

private:
    uint32_t* w_;
    uint32_t* busy_;
    static Extended extended(const uint32_t* w) {
        return Extended{(uint16_t)(w[0] >> 16), (uint64_t)w[1] << 32 | w[2]};
    }
};

// --- Numbers

enum : uint32_t { kAccruedIop = 0x80, kAccruedUnfl = 0x20, kAccruedInex = 8 };

struct Range { // of a destination format
    int bits, min, max;
};
inline Range rangeOf(int precision) { // as in FPCR (UM Table 9-1): extended, single, double
    return precision == 1 ? Range{24, 0x3fff - 126, 0x3fff + 127}
         : precision == 2 ? Range{53, 0x3fff - 1022, 0x3fff + 1023} : Range{64, 0, 0x7ffe};
}

inline uint32_t conditionCodes(Extended x) { // UM Table 9-7
    const uint32_t n = x.signExp & 0x8000 ? 0x08000000 : 0;
    if ((x.signExp & 0x7fff) == 0x7fff) return n | (x.mant << 1 ? 0x01000000 : 0x02000000);
    return n | (x.mant ? 0 : 0x04000000);
}

inline Extended normalized(uint16_t sign, int exp, uint64_t mant) { // the exponent does not go below 0
    if (!mant) return Extended{sign, 0};
    while (!(mant >> 63) && exp > 0) {
        mant <<= 1;
        exp--;
    }
    return Extended{(uint16_t)(sign | exp), mant};
}

// UM Table 9-12
inline Extended overflowed(bool negative, int mode, Range r) {
    const bool infinite = mode == 0 || mode == (negative ? 2 : 3);
    const uint16_t sign = negative ? 0x8000 : 0;
    if (infinite) return Extended{(uint16_t)(sign | 0x7fff), 0};
    return Extended{(uint16_t)(sign | r.max), ~(uint64_t)0 << (64 - r.bits)};
}

// UM 9-34: shift to the smallest exponent of the format, then round. low: the bits below the mantissa, from bit 63 down
inline Extended underflowed(bool negative, int exp, uint64_t mant, uint64_t low, int mode, Range r, bool& inexact) {
    for (int n = r.min - exp; n > 0 && (mant || low > 1); n--) {
        low = low >> 1 | (low & 1) | mant << 63;
        mant >>= 1;
    }
    uint64_t odd = mant & 1;
    if (r.bits < 64) {
        const int drop = 64 - r.bits;
        low = low >> 1 | (low & 1);
        low = mant << r.bits | (low ? 1 : 0);
        mant = mant >> drop << drop;
        odd = mant >> drop & 1;
    }
    inexact = low != 0;
    const uint64_t half = (uint64_t)1 << 63;
    const bool up = mode == 0 ? low > half || (low == half && odd) : low && mode == (negative ? 2 : 3);
    if (up) mant += (uint64_t)1 << (64 - r.bits); // no carry: the integer bit is 0 here
    return normalized(negative ? 0x8000 : 0, r.min, mant);
}

// FMOVE to B, W or L of a number: rounded, or false if it is beyond 32 bits
inline bool toInteger(Extended x, int mode, int64_t& value) {
    const int e = (x.signExp & 0x7fff) - 0x3fff;
    const bool negative = (x.signExp & 0x8000) != 0;
    if (e > 32) return false;
    uint64_t whole = e < 0 ? 0 : x.mant >> (63 - e);
    const uint64_t rest = e < -1 ? 1 : e == -1 ? x.mant : x.mant << (e + 1);
    const uint64_t half = (uint64_t)1 << 63;
    if (mode == 0 ? rest > half || (rest == half && (whole & 1)) : rest && mode == (negative ? 2 : 3)) whole++;
    value = negative ? -(int64_t)whole : (int64_t)whole;
    return true;
}

// --- The package

class Package {
public:
    unsigned long handled[256];   // by vector
    unsigned long passed, traces; // to a handler of the user
    unsigned long unexpected;     // something that no FP instruction can cause
    uint32_t userVectors;         // the table of the user's handlers
    // A help that real software does not have: FPSR before the instruction. FMOVE of the largest negative integer to B,
    // W or L is no error, but causes OPERR (UM 9-30). It is a choice of the library that the accrued IOP is set too
    // (docs/fpu.md), and nothing in the frame tells whether it was set before
    uint32_t statusBefore;
    unsigned long notAnError; // how often that happened
    bool software; // for the test: the exception that the user's handler gets next is from this package's arithmetic
    Code code;

    Package()
        : passed(0), traces(0), unexpected(0), userVectors(0), statusBefore(0), notAnError(0), software(false), code() {
        memset(handled, 0, sizeof handled);
    }

    // sp: A7 at the NOP of the entry code
    void handle(Ram& ram, uint32_t sp) {
        const int longs = stateLongs(ram.get(sp + kReserved + kState, 2));
        Image i;
        i.load(ram, sp, longs ? longs : 1);
        computed_ = false;
        // What the MC68040 can give to these handlers (UM 8-21 to 8-23): checked before anything uses it
        const bool known = i.vector == 11 ? i.format == 2 : i.vector == 48 ? i.format == 0
                         : i.vector >= 51 && i.vector <= 55 && (i.format == 0 || i.format == 3);
        if (!known) {
            unexpected++;
            i.store(ram, sp, code, false, code.restore + kExitRte);
            return;
        }
        handled[i.vector]++;
        if (i.vector == 48) { // UM 9-26
            i.fpiar = i.pc;
            passed++;
            i.store(ram, sp, code, true, ram.get(userVectors + 4 * 48, 4));
            return;
        }
        if (longs < 13) {
            unexpected++;
            i.store(ram, sp, code, true, code.restore + kExitRte);
            return;
        }
        StateFrame f(i);
        const uint16_t word = f.cmdreg1b();
        const int opclass = word >> 13;
        // An instruction that this package has finished before (see above)
        const bool finished = i.vector != 11 && !f.e3() && opclass != 3 && !native(word);
        if (i.vector == 11) {
            operate(i, f, word);
        } else if (finished) {
            // only the user's handler is left
        } else if (i.vector == 55) {
            if (opclass == 3) convert(ram, i, f, word);
            else operate(i, f, word);
        } else if (i.vector == 53 || i.vector == 51) {
            outOfRange(ram, i, f, word);
        } else if (opclass == 3 && isInteger(word)) {
            storeInteger(ram, i, f, word, i.vector == 54);
        } // else SNAN or OPERR that the user has enabled: nothing to correct

        const int vector = enabled(i);
        // Stays until the user's handler has it: another task without enabled exceptions can use the package before
        if (vector && !finished) software = computed_;
        if (vector && computed_) {
            f.setException();
            if (vector == 53 || vector == 51 || vector == 49) f.setIntermediate(intermediate_);
        }
        if (vector && i.vector == 11) { // the next FP instruction reports it
            finish(ram, sp, i, true);
        } else if (vector) {
            // "restores the FPU to its exceptional state" and continues at the user's handler (UM 9-28 and others)
            passed++;
            i.vector = vector;
            i.store(ram, sp, code, true, ram.get(userVectors + 4 * (uint32_t)vector, 4));
        } else {
            // An E3 exception goes away when its bit is cleared, others with the frame (UM 9-33, 9-35)
            const bool restore = f.e3();
            f.clearE3();
            finish(ram, sp, i, restore);
        }
    }

    // Whether the MC68040 has the instruction (UM Table 9-10 has those that it does not have). CMDREG1B
    static bool native(uint16_t word) {
        if (word >> 10 == 0x17) return false; // FMOVECR
        const int op = word & 0x7f;
        if (op >= 0x40) return true;
        switch (op) {
        case 0x00: case 0x04: case 0x05: case 0x18: case 0x1a: case 0x20: case 0x22: case 0x23: case 0x24: case 0x27:
        case 0x28: case 0x38: case 0x3a: return true;
        default: return false;
        }
    }
    // The source operand in ETEMP (UM Figure 9-9 on 9-24, 9-43). word: with the format of the operand
    static Extended source(const StateFrame& f, uint16_t word) {
        Extended x = f.etemp();
        if (f.stag() != 5) return x;
        const bool single = (word >> 10 & 7) == 1;
        return normalized(x.signExp & 0x8000, 0x3fff - (single ? 126 : 1022), x.mant);
    }

private:
    bool computed_ = false; // execute() has done the instruction, and this is what it leaves for FPTEMP
    Extended intermediate_ = {0, 0};

    void finish(Ram& ram, uint32_t sp, Image& i, bool restore) {
        // UM 8-20. With the format $0 the instruction at the stacked PC has not been executed yet
        if (i.format != 0 && (i.sr & 0x8000)) {
            traces++;
            i.makeTrace();
            i.store(ram, sp, code, restore, ram.get(userVectors + 4 * 9, 4));
        } else {
            i.store(ram, sp, code, restore, code.restore + kExitRte);
        }
    }

    // The highest exception that the user has enabled (UM 9-24, and the note on 9-38), or 0
    static int enabled(const Image& i) {
        const uint32_t exc = i.fpsr & i.fpcr;
        if (exc & kSnan) return 54;
        if (exc & kOperr) return 52;
        if (exc & kOvfl) return 53;
        if (exc & kUnfl) return 51;
        if (exc & kDz) return 50;
        return (exc & (kInex2 | kInex1)) || ((i.fpsr & kOvfl) && (i.fpcr & kInex2)) ? 49 : 0;
    }

    static bool isInteger(uint16_t word) {
        const int format = word >> 10 & 7;
        return format == 0 || format == 4 || format == 6;
    }
    static int plainOperation(int op, int& precision) { // for a code from CMDREG1B
        return op == 0x05 ? 0x04 : fpsoftware::plainOperation(op, precision); // UM 9-42: FSQRT
    }
    static uint16_t withoutArrows(uint16_t w) { // CMDREG3B back to the operation code (UM Figure 9-11)
        return (uint16_t)((w & 0x43) | (w & 0x1c) << 1 | (w >> 3 & 4));
    }

    // The software's arithmetic. Results, FPSR and condition codes get into the image
    void execute(Image& i, uint16_t word, uint32_t dn, uint32_t data[3], int precision, const Extended* dst) {
        m68k::fpu::FpuState s = m68k::fpu::FpuState();
        s.version = m68k::fpu::FpuState::VERSION;
        memcpy(s.fp, i.fp, sizeof s.fp);
        const int n = word >> 7 & 7;
        if (dst) s.fp[n] = *dst;
        s.fpcr = (i.fpcr & 0x30) | (uint32_t)precision << 6;
        s.fpsr = i.fpsr;
        s.fpiar = i.fpiar;
        s.used = 1;
        m68k::fpu::Fpu fpu;
        if (!fpu.loadState(s)) return;
        fpu.execute(fpu.decode(word), i.fpiar, dn, data);
        fpu.saveState(s);
        i.fpsr = s.fpsr;
        // The MC68881 keeps the intermediate result of an overflow or underflow with another bias of the exponent if it
        // is for an FP register (its User's Manual, 6-10, 6-13); an exponent of 0 is not valid
        computed_ = true;
        const bool memory = word >> 13 == 3;
        intermediate_ = s.exceptional;
        if (!(s.fpsr & (kOvfl | kUnfl))) {
            intermediate_ = memory ? *dst : s.fp[n];
        } else if (!memory && s.exceptional.signExp & 0x7fff) {
            const int bias = s.fpsr & kOvfl ? 0x6000 : -0x6000;
            intermediate_.signExp = (uint16_t)((s.exceptional.signExp & 0x8000) |
                                               ((s.exceptional.signExp + bias) & 0x7fff));
        }
        // An enabled SNAN, OPERR or DZ leaves the register alone (UM 9-27, 9-30, 9-36), but not the condition codes
        if (s.fpsr & i.fpcr & (kSnan | kOperr | kDz)) return;
        if (word >> 13 != 3) memcpy(i.fp, s.fp, sizeof s.fp);
    }

    // Unimplemented instructions and unsupported operands, to an FP register
    void operate(Image& i, const StateFrame& f, uint16_t word) {
        uint32_t data[3] = {0, 0, 0};
        int precision = (int)(i.fpcr >> 6 & 3);
        if (word >> 10 == 0x17) { // FMOVECR
            execute(i, word, 0, data, precision, nullptr);
        } else {
            const int op = plainOperation(word & 0x7f, precision);
            const bool packed = word >> 10 == 0x13;
            const bool dyadic = (op >= 0x20 && op <= 0x28) || op == 0x38;
            const Extended dst = f.fptemp();
            if (packed) {
                f.packed(data);
            } else {
                const Extended x = source(f, word);
                data[0] = (uint32_t)x.signExp << 16;
                data[1] = (uint32_t)(x.mant >> 32);
                data[2] = (uint32_t)x.mant;
            }
            // The source as an operand in memory: extended, or packed as it was. With a packed source the other operand
            // is still in its register (UM 9-22)
            const uint16_t plain = (uint16_t)((packed ? 0x4c00 : 0x4800) | (word & 0x0380) | op);
            execute(i, plain, 0, data, precision, dyadic && !packed ? &dst : nullptr);
        }
    }

    // Writes an operand of FMOVE to memory or a data register (UM 9-31). The first bytes are the upper ones
    void put(Ram& ram, Image& i, uint16_t word, const uint32_t data[3]) {
        static const int kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};
        const int size = kSizes[word >> 10 & 7];
        const uint32_t op = ram.get(i.fpiar, 2);
        if (!(op & 0x38)) {
            if (size > 4) { // no such instruction
                unexpected++;
                return;
            }
            uint32_t& d = i.integers[op & 7];
            const int shift = 32 - 8 * size;
            d = (size == 4 ? 0 : d >> (8 * size) << (8 * size)) | data[0] >> shift;
            return;
        }
        for (int j = 0; j < size; j++) ram.put(i.address + (uint32_t)j, 1, data[j / 4] >> (24 - 8 * (j & 3)) & 0xff);
    }

    // FMOVE to memory of an unsupported number, or in packed decimal
    void convert(Ram& ram, Image& i, const StateFrame& f, uint16_t word) {
        uint32_t data[3] = {0, 0, 0};
        const Extended x = f.etemp();
        const uint32_t dn = i.integers[word >> 4 & 7]; // the k-factor of format 7 (PRM 5-79)
        execute(i, word, dn, data, (int)(i.fpcr >> 6 & 3), &x);
        put(ram, i, word, data);
    }

    // SNAN and OPERR of FMOVE to B, W and L (UM 9-28, 9-30)
    void storeInteger(Ram& ram, Image& i, const StateFrame& f, uint16_t word, bool signaling) {
        const int format = word >> 10 & 7, bits = format == 0 ? 32 : format == 4 ? 16 : 8;
        const Extended x = f.etemp();
        const uint32_t largestNegative = (uint32_t)1 << 31;
        uint32_t data[3] = {0, 0, 0};
        int64_t value = 0;
        if (signaling || f.stag() == 3) {
            data[0] = (uint32_t)((x.mant | (uint64_t)1 << 62) >> 32);
        } else if (f.stag() != 2 && toInteger(x, (int)(i.fpcr >> 4 & 3), value) &&
                   value == -((int64_t)1 << (bits - 1))) {
            data[0] = largestNegative; // no error at all
            i.fpsr &= ~(uint32_t)kOperr;
            if (!(statusBefore & kAccruedIop)) i.fpsr &= ~(uint32_t)kAccruedIop;
            notAnError++;
        } else {
            data[0] = x.signExp & 0x8000 ? largestNegative : ~largestNegative;
        }
        put(ram, i, word, data);
    }

    // Overflow and underflow (UM 9-31 to 9-35), from the intermediate result
    void outOfRange(Ram& ram, Image& i, const StateFrame& f, uint16_t word) {
        const bool e3 = f.e3(), memory = !e3 && word >> 13 == 3;
        const int mode = (int)(i.fpcr >> 4 & 3);
        int precision = (int)(i.fpcr >> 6 & 3), op = 0;
        if (memory) precision = (word >> 10 & 7) == 1 ? 1 : (word >> 10 & 7) == 5 ? 2 : 0;
        else op = plainOperation(e3 ? withoutArrows(f.cmdreg3b()) : word & 0x7f, precision);
        Range r = rangeOf(precision);
        const Extended x = e3 ? f.wbtemp() : f.fptemp();
        const bool negative = (x.signExp & 0x8000) != 0;
        // FSGLDIV, FSGLMUL: only the mantissa of a normalized result has 24 bits (PRM 5-112, 5-115). Choice, as in the
        // MC68881 of the library: a denormalized one and the largest number have 64 bits
        if (op == 0x24 || op == 0x27) r = rangeOf(0);
        Extended y;
        if (i.vector == 53) {
            y = overflowed(negative, mode, r);
        } else {
            bool inexact = false;
            const int exp = e3 ? f.wbExponent() : x.signExp & 0x7fff;
            const uint64_t low = e3 ? (uint64_t)f.guardRoundSticky() << 61 : 0;
            y = underflowed(negative, exp, x.mant, low, mode, r, inexact);
            if (inexact) i.fpsr |= kInex2 | kAccruedUnfl | kAccruedInex;
        }
        if (!memory) {
            i.fp[(e3 ? f.cmdreg3b() : word) >> 7 & 7] = y;
            i.fpsr = (i.fpsr & 0xf0ffffff) | conditionCodes(y);
            return;
        }
        // In the format of the destination (UM Tables 9-3, 9-4): S or D, as X has no such exceptions
        const bool s = precision == 1;
        uint64_t m = y.mant;
        int exp = y.signExp & 0x7fff;
        if (exp == 0x7fff) {
            exp = s ? 0xff : 0x7ff;
        } else {
            for (; m && exp < r.min; exp++) m >>= 1;
            exp = m >> 63 ? exp - r.min + 1 : 0;
        }
        const uint32_t sign = negative ? 0x80000000 : 0;
        m <<= 1;
        uint32_t data[3] = {0, 0, 0};
        data[0] = sign | (s ? (uint32_t)exp << 23 | (uint32_t)(m >> 41) : (uint32_t)exp << 20 | (uint32_t)(m >> 44));
        data[1] = s ? 0 : (uint32_t)(m >> 12);
        put(ram, i, word, data);
    }
};

} // namespace software040
