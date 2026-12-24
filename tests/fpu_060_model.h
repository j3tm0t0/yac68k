// What the FPU on the chip of the MC68060 does, written for the tests from the manuals and without src/fpu_060.cpp:
// - UM: M68060 User's Manual, sections 6 and C.3.2.3
// - PRM: M68000 Family Programmer's Reference Manual
// "Choice" marks what the manuals leave open or contradict; the rule is then that of the design in issue #18.
// The arithmetic is that of fpu_040_model.h, which uses nothing of src/.
#pragma once
#include "fpu_040_model.h"
#include "yac68k/detail/fpu_060.h"

namespace model060 {

using m68k::fpu::Extended;
using model040::accrued;
using model040::codesOf;
using model040::isSignaling;
using model040::tagOf;
using model040::vectorOf;

struct State {
    Extended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    bool used;
    int pending;
    bool waits; // the pending exception is for the next FP instruction (UM 6-19), not at once after this one
    Extended operand; // of the EXCP frame

    void frameSaved() {
        pending = 0;
        operand = Extended{0, 0};
    }
};

inline State resetState() { // UM 6-36
    State s = State();
    for (Extended& x : s.fp) x = Extended{0x7fff, ~(uint64_t)0};
    return s;
}

struct Outcome {
    int vector, frame; // frame is only valid if vector is not 0
    bool stores;
    uint32_t data[3];
};

// --- Two choices of the design that a test on a chip may change (issue #18, decision 7). Each is only here.

// Whether the result is stored when only INEX traps. C-19 says "for opclass two" that it is not; the text around it
// names "opclass zero and two" where it means both. So it is with the source in an FP register (UM 6-34)
inline bool storesInexact(bool fromMemory) { return !fromMemory; }

// The operand of the EXCP frame: the source, exactly (UM 6-37, C-17 to C-19). The chip gives another value for some
// operands, OVFL and UNFL, and the manual does not say which. 0 for BSUN and for a packed source
inline Extended exceptionOperand(Extended source) { return source; }

// --- Instructions

enum Kind { kIllegalWord, kSoftware, kHardware };

// UM Table 6-11: as on the MC68040, but FINT and FINTRZ are in the hardware. Choice: FSGLMUL and FSGLDIV too
inline Kind kindOf(int code) {
    if (code == 0x01 || code == 0x03) return kHardware;
    const model040::Hardware where = model040::opmode(code).where;
    return where == model040::kIllegalCode ? kIllegalWord : where == model040::kInHardware ? kHardware : kSoftware;
}

// An operand in memory, exactly in extended precision: a denormalized single or double is normalized
inline Extended exactlyFromMemory(int format, const uint32_t data[3], bool& supported) {
    uint8_t tag = 0;
    Extended x = model040::fromMemory(format, data, tag);
    supported = tag < m68k::fpu::kTagDenormalized;
    if (tag == m68k::fpu::kTagShortDenormalized) {
        // The fraction starts at bit 62, and bit 63 has the weight of the smallest normalized number
        int exp = 0x3fff - (format == model040::kS ? 126 : 1022);
        while (!(x.mant >> 63)) {
            x.mant <<= 1;
            exp--;
        }
        x.signExp = (uint16_t)((x.signExp & 0x8000) | exp);
    }
    return x;
}

// FINT, FINTRZ (PRM 5-52, 5-55). Choice, as in the MC68881 model: a second rounding to the precision of FPCR
inline model040::Result integerPart(bool toZero, Extended src, int precision, int mode) {
    using namespace model040;
    Result r = {{0, 0}, 0, -1, false, {false, 0, {0, 0}}, {0, 0}};
    const uint8_t tag = tagOf(src);
    if (tag == m68k::fpu::kTagNan) {
        if (isSignaling(src)) r.exc = kSnan;
        r.x = quiet(src);
        return r;
    }
    r.x = src;
    if (tag == m68k::fpu::kTagZero) return r;
    if (tag == m68k::fpu::kTagInfinity) {
        r.x.mant = 0;
        return r;
    }
    const bool sign = signOf(src);
    const int e = expOf(src) - 0x3fff;
    U128 m = {src.mant, 0};
    if (e < 63) {
        const U128 v = rightSticky(m, 63 - e);
        uint64_t whole = v.hi;
        if (v.lo) r.exc |= kInex2;
        // Below 2^63, so that it cannot overflow
        if (roundsUp((whole & 1) != 0, v.lo >> 63 != 0, v.lo << 1 != 0, sign, toZero ? kRz : mode)) whole++;
        if (!whole) {
            r.x = Extended{(uint16_t)(sign ? 0x8000 : 0), 0};
            return r;
        }
        m = U128{whole, 0};
    }
    const Exact exact = e < 63 ? normalized(sign, 0x3fff + 63, m) : exactly(src);
    const Rounded rounded = roundTo(exact, precision == m68k::fpu::kSingle ? kSingleFormat
                                         : precision == m68k::fpu::kDouble ? kDoubleFormat : kExtendedFormat, mode);
    r.x = rounded.x;
    r.exc |= rounded.exc;
    return r;
}

// Opclasses 0 and 2, for a word that is not illegal
inline Outcome operate(State& s, uint16_t word, uint32_t address, const uint32_t data[3]) {
    using namespace model040;
    Outcome out = {0, 0, false, {0, 0, 0}};
    const bool memory = (word & 0x4000) != 0;
    const int field = word >> 10 & 7, n = word >> 7 & 7, code = word & 0x7f;
    s.used = true;
    s.fpiar = address; // UM 6-21: the software finds the instruction with it
    s.fpsr &= ~0xff00u; // choice: also by an instruction that software finishes
    s.frameSaved();
    if ((memory && field == 7) || kindOf(code) == model060::kSoftware) { // FMOVECR; UM 6-20
        out.vector = 11;
        out.frame = 2;
        return out;
    }
    if (memory && field == kP) { // UM 6-21. Choice: at once, because only this frame has an address
        s.pending = out.vector = 55;
        s.waits = false;
        out.frame = 2;
        return out;
    }
    const Opmode o = opmode(code);
    bool supported = true;
    Extended src = s.fp[field];
    if (memory) src = exactlyFromMemory(field, data, supported);
    else supported = tagOf(src) < m68k::fpu::kTagDenormalized;
    if (isDyadic(o.op) && tagOf(s.fp[n]) >= m68k::fpu::kTagDenormalized) supported = false;
    if (!supported) { // before the next FP instruction
        s.pending = 55;
        s.waits = true;
        s.operand = model060::exceptionOperand(src);
        return out;
    }
    const int precision = s.fpcr >> 6 & 3, mode = s.fpcr >> 4 & 3;
    Result r = code == 0x01 || code == 0x03 ? integerPart(code == 0x03, src, precision, mode)
                                            : calculate(o, s.fp[n], src, precision, mode);
    // A documented fault of the chip: UNFL for a normalized product with the exponent 0 (UM 6-31, C-17)
    if ((o.op == kMul || o.op == kSglMul) && r.finite && expOf(r.x) == 0 && r.x.mant >> 63) r.exc |= kUnfl;
    s.fpsr |= (uint32_t)r.exc << 8 | accrued(r.exc);
    const int vector = vectorOf((uint8_t)(r.exc & (s.fpcr >> 8 | kOvfl | kUnfl))); // UM 6-28, 6-30
    if ((!vector || (vector == 49 && storesInexact(memory))) && r.codes < 0) s.fp[n] = r.x;
    // "at the end of all arithmetic instructions" (UM 6-5), so also of one whose result SNAN, OPERR, DZ or INEX keeps
    // out of the register. Choice: not with OVFL and UNFL, where the handler makes the result (UM 6-28, 6-30, C-16)
    if (vector != 53 && vector != 51) {
        s.fpsr = (s.fpsr & 0x00ffffff) | (r.codes < 0 ? codesOf(r.x) : (uint32_t)r.codes) << 24;
    }
    if (vector) {
        s.pending = vector;
        s.waits = true;
        s.operand = model060::exceptionOperand(src);
    }
    return out;
}

// Opclass 3. Everything traps at once here (UM 6-21, 6-26 to 6-34)
inline Outcome store(State& s, uint16_t word, uint32_t address) {
    using namespace model040;
    Outcome out = {0, 3, true, {0, 0, 0}};
    const int format = word >> 10 & 7, mode = s.fpcr >> 4 & 3;
    const Extended x = s.fp[word >> 7 & 7];
    const uint8_t tag = tagOf(x);
    const bool packed = format == kP || format == kPd;
    s.used = true;
    s.fpiar = address;
    s.fpsr &= ~0xff00u;
    s.frameSaved();
    uint8_t exc = 0;
    if (packed || tag == m68k::fpu::kTagDenormalized) {
        out.vector = 55;
        out.frame = packed ? 2 : 3;
        out.stores = false;
    } else {
        if (format == kL || format == kW || format == kB) {
            const int bits = format == kL ? 32 : format == kW ? 16 : 8;
            const bool sign = signOf(x);
            // UM 6-27: too large numbers and infinities give the largest integer of that sign, NANs their upper bits
            const uint64_t limit = ((uint64_t)1 << (bits - 1)) - (sign ? 0 : 1);
            const int e = expOf(x) - 0x3fff;
            uint64_t whole = 0;
            if (tag == m68k::fpu::kTagNan) {
                exc = isSignaling(x) ? kSnan : kOperr;
                out.data[0] = (uint32_t)(quiet(x).mant >> (64 - bits)) << (32 - bits);
            } else {
                if (tag == m68k::fpu::kTagInfinity || e >= 63) {
                    whole = limit + 1;
                } else if (tag != m68k::fpu::kTagZero) {
                    const U128 v = rightSticky(U128{x.mant, 0}, 63 - e);
                    whole = v.hi;
                    if (v.lo) exc = kInex2;
                    if (roundsUp((whole & 1) != 0, v.lo >> 63 != 0, v.lo << 1 != 0, sign, mode)) whole++;
                }
                if (whole > limit) { // the largest negative integer is not an error, unlike on the MC68040
                    exc |= kOperr;
                    whole = limit;
                }
                out.data[0] = (uint32_t)(sign ? 0 - whole : whole) << (32 - bits);
            }
        } else { // S, D, X: the same data and exceptions as on the MC68040
            model040::State t = model040::resetState();
            for (int i = 0; i < 8; i++) t.fp[i] = s.fp[i];
            t.fpcr = s.fpcr;
            const model040::Outcome r = model040::store(t, word, address);
            for (int i = 0; i < 3; i++) out.data[i] = r.data[i];
            exc = (uint8_t)(t.fpsr >> 8);
        }
        s.fpsr |= (uint32_t)exc << 8 | accrued(exc);
        // SNAN, OPERR and INEX are maskable for every format (UM C-17). Choice: the data is stored in any case
        out.vector = vectorOf((uint8_t)(exc & (s.fpcr >> 8 | kOvfl | kUnfl)));
    }
    if (out.vector) {
        s.pending = out.vector;
        s.waits = false;
        s.operand = model060::exceptionOperand(x);
    }
    return out;
}

// Control registers, as on the MC68881 (PRM 5-85, 5-90; UM 6-3)
inline void moveControl(State& s, uint16_t word, uint32_t* data) {
    const int list = word >> 10 & 7 ? word >> 10 & 7 : 1;
    const bool in = !(word & 0x2000);
    uint32_t* const registers[3] = {&s.fpcr, &s.fpsr, &s.fpiar};
    static const uint32_t kMask[3] = {0xfff0, 0x0ffffff8, 0xffffffff};
    s.used = true;
    for (int i = 0; i < 3; i++) {
        if (!(list & 4 >> i)) continue;
        if (in) *registers[i] = *data & kMask[i];
        else *data = *registers[i];
        data++;
    }
}

// FBcc and FNOP (UM Table 6-9, 6-24). Returns 48 or 0. FPIAR: UM 6-7, "the subset of the floating-point instructions
// that generate exception traps", and FBcc generates BSUN in hardware, "MC68881-compatible" (6-24). The MC68881 loads
// it only when it takes BSUN (MC68881UM 7-10, 7-38)
inline int conditional(State& s, int predicate, uint32_t address, bool& result) {
    model040::State t = model040::resetState(); // the conditions are the same
    t.fpcr = s.fpcr;
    t.fpsr = s.fpsr;
    const int vector = model040::conditional(t, predicate, result);
    s.used = true; // choice: UM 6-36 has no exception for these, unlike the MC68040
    s.fpsr = t.fpsr;
    if (vector) s.fpiar = address;
    s.pending = vector;
    s.waits = true;
    s.operand = Extended{0, 0};
    return vector;
}

// FScc, FDBcc, FTRAPcc (UM 6-20): always 11
inline void unimplementedConditional(State& s, uint32_t address) {
    s.used = true;
    s.fpiar = address;
}

// --- State frames (UM 6-35 to 6-37)

struct Frame {
    uint32_t w[3];
};

inline Frame frameOf(const State& s) {
    if (!s.pending) return Frame{{s.used ? 0x6000u : 0u, 0, 0}}; // choice: the operand is 0
    // V2 to V0
    static const int kVectors[8] = {48, 49, 50, 51, 52, 53, 54, 55};
    uint32_t v = 0;
    while (kVectors[v] != s.pending) v++;
    return Frame{{(uint32_t)s.operand.signExp << 16 | 0xe000 | v, (uint32_t)(s.operand.mant >> 32),
                  (uint32_t)s.operand.mant}};
}

inline bool isFrame(uint32_t first) {
    const uint32_t format = first >> 8 & 0xff;
    return format == 0 || format == 0x60 || format == 0xe0;
}

inline void restore(State& s, const uint32_t w[3]) {
    const uint32_t format = w[0] >> 8 & 0xff;
    if (!format) {
        s = resetState();
        return;
    }
    s.used = true;
    s.frameSaved();
    if (format != 0xe0) return;
    s.pending = 48 + (int)(w[0] & 7);
    // The frame does not say it. UM Table 6-10: vectors 48 and 50 always wait. Choice: the others do not
    s.waits = s.pending == 48 || s.pending == 50;
    s.operand = Extended{(uint16_t)(w[0] >> 16), (uint64_t)w[1] << 32 | w[2]};
}

} // namespace model060
