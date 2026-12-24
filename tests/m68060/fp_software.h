// A small floating-point support package for the MC68060, for the tests: it finishes the FP instructions that the
// hardware leaves to software, so that a program gets the results of an MC68881.
//
// Written only from the M68060 User's Manual (UM), section 6, 8-19 to 8-21 and appendix C (C-12 to C-21, C-26), which
// describes Motorola's package from outside, and the M68000 Family Programmer's Reference Manual (PRM). No code of
// Motorola's package or of an emulator was read or used.
//
// The arithmetic is that of the library's MC68881 (m68k::fpu::Fpu), which does the whole instruction again: the chip
// provides neither the results of an overflow or underflow nor the operand for the user's handler (UM C-17). The
// package sees only memory: what the exception and the entry code (fp_software_image.h) have stored, the instruction
// and the vector table of the user. It keeps nothing between two exceptions, so tasks can change at any time.
//
// - vector 11, 55 with frame $2, 60: the operand comes from memory, a register or the instruction (UM 6-19 to 6-22).
//   An exception that the user has enabled goes back into the FPU, and the next FP instruction reports it (UM C-21).
//   The package gets it again, finds an instruction that the hardware does not have, and passes it on
// - vector 55 with frame $0, 51 and 53 with a result in an FP register: the register is as before (UM 6-28, 6-31), and
//   the source is that of the state frame. Then to the user's handler at once if the exception is enabled: C-21 gives
//   it back to the FPU here too, but the user sees no difference
// - 49 with a source in memory: the register has no result yet (UM C-19)
// - FMOVE to memory or Dn: the package always stores the result (UM 6-28, 6-31, C-18, C-19)
//
// It rests on choices of the core where the manual leaves something open (docs/fpu.md):
// - the operand in the state frame is the source also for vectors 51, 53 and 55. For 51 and 53, C-17 only says that the
//   chip does not provide the "exceptional operand"; a memory operand behind (An)+ could not be found again otherwise
// - the operand of vectors 49, 50, 52 and 54 is right. By C-18 and C-19 that of the chip is not for some operands in
//   memory: single and double zeros, infinities, NANs and denormalized numbers, and long integers with INEX
// - INEX with both operands in FP registers has its result already
// - An does not change with a frame $2, and the address field for -(An) is that of the operand
//
// Not here: the disabled FPU (PCR.DFP, frame $4). In supervisor mode an operand is not where the exception frame is:
// a source at -(A7) and a destination at (A7)+ (C-26) cannot work.
#pragma once
#include "../fp_software_image.h"

namespace software060 {

using fpsoftware::Extended;
using fpsoftware::Image;
using fpsoftware::Ram;

class FpPackage {
public:
    enum Class { kOperation, kConstant, kScc, kDbcc, kTrapcc, kPackedIn, kPackedOut, kImmediateX, kImmediateP,
                 kControls, kList, kClasses };
    unsigned long handled[256][4]; // by vector and frame format
    unsigned long instructions[kClasses]; // what the hardware does not have
    unsigned long passed, traces;  // to a handler of the user
    unsigned long notUnderflow;    // FMUL with a normalized result (UM 6-31)
    unsigned long unexpected;      // something that no FP instruction can cause
    // The accrued UNFL bit of FPSR is not known: the chip has reported an underflow that is none, with an inexact
    // result, and nothing tells what the bit was before (UM 6-7: it is UNFL and INEX2)
    bool accruedUnknown;
    uint32_t userVectors;          // the table of the user's handlers
    fpsoftware::Code code;

    FpPackage() : passed(0), traces(0), notUnderflow(0), unexpected(0), accruedUnknown(false), userVectors(0), code() {
        memset(handled, 0, sizeof handled);
        memset(instructions, 0, sizeof instructions);
    }

    // sp: A7 at the NOP of the entry code
    void handle(Ram& ram, uint32_t sp) {
        ram_ = &ram;
        sp_ = sp;
        Image i;
        i.load(ram, sp, kStateLongs);
        const int format = i.format;
        at_ = i.vector == 60 ? i.pc : i.fpiar;
        if (i.vector >= 256 || format >= 4) { // the vector comes from 10 bits of the frame
            unexpected++;
            leave(i, false);
            return;
        }
        handled[i.vector][format]++;
        op_ = (uint16_t)ram.get(at_, 2);
        word_ = (uint16_t)ram.get(at_ + 2, 2);
        if (i.vector == 11 || i.vector == 60 || (i.vector == 55 && format == 2)) {
            software(i);
        } else if (word_ >> 13 == 3 && format == 3) {
            store(i, i.address);
        } else if (format == 0 && word_ >> 13 != 3) {
            hardware(i);
        } else {
            unexpected++;
            leave(i, false);
        }
    }

    // Whether an instruction with a result in an FP register is one that software() does. Its first two words
    static bool missing(uint16_t op, uint16_t word) {
        const int format = word >> 10 & 7;
        if (word >> 13 == 2 && format == 7) return true; // FMOVECR
        if (word >> 13 == 2 && (format == 3 || (format == 2 && (op & 0x3f) == 0x3c))) return true;
        return software(word & 0x7f);
    }

private:
    static const int kStateLongs = 3; // UM 6-35
    Ram* ram_ = nullptr;
    uint32_t sp_ = 0, at_ = 0;
    uint16_t op_ = 0, word_ = 0;

    int mode() const { return op_ >> 3 & 7; }
    int reg() const { return op_ & 7; }
    int format() const { return word_ >> 10 & 7; } // of the operand
    bool immediate() const { return (op_ & 0x3f) == 0x3c; }

    // ---- The ways out

    // To the program, or to the trace handler if the instruction is complete: no exception of group 3 makes the trace
    // exception itself (UM 8-11)
    void leave(Image& i, bool restore, bool complete = true) {
        if (complete && i.format != 0 && (i.sr & 0x8000)) {
            traces++;
            i.makeTrace();
            i.address = at_;
            i.store(*ram_, sp_, code, restore, user(9));
        } else {
            i.store(*ram_, sp_, code, restore, code.restore + fpsoftware::kExitRte);
        }
    }
    // To the user's handler for this vector
    void pass(Image& i, int vector, bool restore) {
        passed++;
        i.vector = vector;
        i.store(*ram_, sp_, code, restore, user(vector));
    }
    uint32_t user(int vector) const { return ram_->get(userVectors + 4 * (uint32_t)vector, 4); }
    // The state frame with an exception (UM Figures 6-10 and 6-11)
    static void setState(Image& i, int vector, Extended operand) {
        i.state[0] = (uint32_t)operand.signExp << 16 | 0xe000 | (uint32_t)(vector - 48);
        i.state[1] = (uint32_t)(operand.mant >> 32);
        i.state[2] = (uint32_t)operand.mant;
    }

    // ---- The instruction once more, by an MC68881

    // Returns the vector of an exception that the user has enabled, or 0, and its operand
    int execute(Image& i, uint16_t word, uint32_t dn, uint32_t data[3], Extended& operand) const {
        m68k::fpu::Fpu fpu;
        int precision = (int)(i.fpcr >> 6 & 3);
        if (word >> 13 != 3 && word >> 10 != 0x17) {
            word = (uint16_t)((word & 0xff80) | fpsoftware::plainOperation(word & 0x7f, precision));
        }
        if (!load(fpu, i, (i.fpcr & ~0xc0u) | (uint32_t)precision << 6)) return 0;
        int vector = fpu.execute(fpu.decode(word), at_, dn, data);
        if (!vector) vector = fpu.pendingException();
        operand = fpu.exceptionalOperand();
        get(fpu, i);
        return vector;
    }
    static bool load(m68k::fpu::Fpu& fpu, const Image& i, uint32_t fpcr) {
        m68k::fpu::FpuState s = m68k::fpu::FpuState();
        s.version = m68k::fpu::FpuState::VERSION;
        memcpy(s.fp, i.fp, sizeof s.fp);
        s.fpcr = fpcr;
        s.fpsr = i.fpsr;
        s.used = 1;
        return fpu.loadState(s);
    }
    static void get(const m68k::fpu::Fpu& fpu, Image& i) {
        m68k::fpu::FpuState s;
        fpu.saveState(s);
        memcpy(i.fp, s.fp, sizeof s.fp);
        i.fpsr = s.fpsr;
    }

    // ---- What the hardware began: vectors 49, 51 to 54 and 55 with frame $0

    // The next FP instruction has been reached, but it is not executed yet
    void hardware(Image& i) {
        const int opclass = word_ >> 13;
        const bool finished = i.vector != 55 && missing(op_, word_);
        const bool result = i.vector == 51 || i.vector == 53 || i.vector == 55 || (i.vector == 49 && opclass == 2);
        if (finished || !result) { // SNAN and OPERR have no result (UM 6-26, 6-28)
            pass(i, i.vector, true);
            return;
        }
        uint32_t data[3] = {0, 0, 0};
        uint16_t word = word_;
        if (opclass == 2) { // the source is in the state frame, in extended precision
            data[0] = i.state[0] & 0xffff0000;
            data[1] = i.state[1];
            data[2] = i.state[2];
            word = (uint16_t)((word & ~0x1c00) | 0x0800);
        }
        Extended operand;
        const int vector = execute(i, word, 0, data, operand);
        if (i.vector == 51 && !(i.fpsr & fpsoftware::kUnfl)) { // UM 6-31, C-17
            notUnderflow++;
            if (i.fpsr & fpsoftware::kInex2) accruedUnknown = true;
        }
        if (vector) {
            setState(i, vector, operand);
            pass(i, vector, true);
        } else {
            leave(i, false);
        }
    }
    static bool software(int operation) { // UM Table 6-11
        switch (operation) {
        case 0x02: case 0x06: case 0x08: case 0x09: case 0x0a: case 0x0c: case 0x0d: case 0x0e: case 0x0f: case 0x10:
        case 0x11: case 0x12: case 0x14: case 0x15: case 0x16: case 0x19: case 0x1c: case 0x1d: case 0x1e: case 0x1f:
        case 0x21: case 0x25: case 0x26: return true;
        default: return operation >= 0x30 && operation < 0x38; // FSINCOS
        }
    }

    // FMOVE to memory or a data register (UM 6-25 to 6-34). A frame $3 now also for packed decimal: the user's handler
    // finds the same as after any other FMOVE (UM C-21)
    void store(Image& i, uint32_t address) {
        uint32_t data[3] = {0, 0, 0};
        Extended operand;
        const int vector = execute(i, word_, i.integers[word_ >> 4 & 7], data, operand); // Dn: the k-factor (PRM 5-79)
        const int size = length();
        if (mode() == 0) {
            uint32_t& d = i.integers[reg()];
            d = size == 4 ? data[0] : (d >> (8 * size) << (8 * size)) | data[0] >> (32 - 8 * size);
        } else {
            for (int j = 0; j < size; j++) {
                ram_->put(address + (uint32_t)j, 1, data[j / 4] >> (24 - 8 * (j & 3)) & 0xff);
            }
        }
        if (vector) {
            i.format = 3;
            setState(i, vector, operand);
            pass(i, vector, true);
        } else {
            leave(i, false);
        }
    }

    // ---- What the hardware does not have: vectors 11, 55 with frame $2, and 60

    int length() const { // of an operand in memory
        static const int kSizes[8] = {4, 4, 12, 12, 2, 8, 1, 12};
        return kSizes[format()];
    }

    void software(Image& i) {
        const int opclass = word_ >> 13;
        if ((op_ & 0x1c0) == 0x40) {
            condition(i);
        } else if (i.vector == 55 && opclass == 3) {
            instructions[kPackedOut]++;
            step(i, 12);
            store(i, i.address);
        } else if (i.vector == 60 && opclass == 4) {
            instructions[kControls]++;
            controls(i);
        } else if (i.vector == 60 && opclass >= 6) {
            instructions[kList]++;
            list(i);
        } else {
            operation(i);
        }
    }

    // An of (An)+ and -(An). In supervisor mode the exception frame goes with A7
    void step(Image& i, int size) {
        if (mode() != 3 && mode() != 4) return;
        if (reg() == 7 && size == 1) size = 2;
        const uint32_t by = mode() == 3 ? (uint32_t)size : 0 - (uint32_t)size;
        if (reg() < 7) i.integers[8 + reg()] += by;
        else if (i.sr & 0x2000) i.at += by;
        else i.usp += by;
    }
    // After vector 60: the instruction is complete, and the trace exception needs a larger frame
    void complete(Image& i, uint32_t next) {
        i.pc = next;
        if (!(i.sr & 0x8000)) return;
        i.at -= 4;
        i.format = 2;
    }

    void operation(Image& i) { // with a result in an FP register
        const bool constant = word_ >> 10 == 0x17, memory = word_ >> 13 == 2 && !constant;
        uint32_t data[3] = {0, 0, 0};
        const int size = length();
        if (memory && mode() == 0) {
            data[0] = i.integers[reg()] << (32 - 8 * size);
        } else if (memory) {
            const uint32_t from = immediate() ? at_ + 4 + (size == 1 ? 1 : 0) : i.address;
            for (int j = 0; j < size; j++) data[j / 4] |= ram_->get(from + (uint32_t)j, 1) << (24 - 8 * (j & 3));
            step(i, size);
        }
        // #<data> in extended precision or packed decimal comes with vector 60 only, and nothing else does (UM 6-22)
        const bool special = memory && immediate() && (format() == 2 || format() == 3);
        if (special != (i.vector == 60)) unexpected++;
        instructions[special ? (format() == 2 ? kImmediateX : kImmediateP) : i.vector == 55 ? kPackedIn
                     : constant ? kConstant : kOperation]++;
        Extended operand;
        const int vector = execute(i, word_, 0, data, operand);
        i.fpiar = at_; // vector 60 leaves it (docs/fpu.md)
        if (i.vector == 60) complete(i, at_ + 4 + (uint32_t)size);
        if (vector) setState(i, vector, operand);
        leave(i, vector != 0);
    }

    // FScc, FDBcc and FTRAPcc (PRM 5-34, 5-110, 5-145)
    void condition(Image& i) {
        m68k::fpu::Fpu fpu;
        bool result = false;
        const int bsun = load(fpu, i, i.fpcr) ? fpu.condition(word_ & 0x3f, at_, result) : 0;
        get(fpu, i);
        const bool dbcc = mode() == 1, trapcc = mode() == 7 && reg() >= 2;
        instructions[dbcc ? kDbcc : trapcc ? kTrapcc : kScc]++;
        if (bsun) { // before the instruction, as the hardware does for FBcc (UM 6-24)
            i.pc = at_;
            i.format = 0;
            i.at += 4;
            setState(i, bsun, Extended{0, 0});
            pass(i, bsun, true);
            return;
        }
        if (dbcc) {
            uint32_t& d = i.integers[reg()];
            if (!result) {
                const uint32_t counter = (d - 1) & 0xffff;
                d = (d & 0xffff0000) | counter;
                if (counter != 0xffff) i.pc = at_ + 4 + (uint32_t)(int32_t)(int16_t)ram_->get(at_ + 4, 2);
            }
        } else if (trapcc) {
            if (result) { // the frame of the hardware's TRAPcc (UM 8-20), and no trace
                i.address = at_;
                pass(i, 7, false);
                return;
            }
        } else if (mode() == 0) {
            uint32_t& d = i.integers[reg()];
            d = (d & 0xffffff00) | (result ? 0xff : 0);
        } else {
            step(i, 1);
            ram_->put(i.address, 1, result ? 0xff : 0);
        }
        leave(i, false);
    }

    void controls(Image& i) { // FMOVEM.L #<data>,<list> (PRM 5-90)
        uint32_t from = at_ + 4;
        if (word_ & 0x1000) i.fpcr = ram_->get(from, 4), from += 4;
        if (word_ & 0x0800) i.fpsr = ram_->get(from, 4), from += 4;
        if (word_ & 0x0400) i.fpiar = ram_->get(from, 4), from += 4;
        complete(i, from);
        leave(i, false);
    }

    void list(Image& i) { // FMOVEM.X with the list in Dn (PRM 5-85 to 5-88)
        const bool out = (word_ & 0x2000) != 0, down = !(word_ & 0x1000);
        const uint32_t registers = i.integers[word_ >> 4 & 7] & 0xff;
        int count = 0;
        for (int n = 0; n < 8; n++) count += (int)(registers >> n & 1);
        uint32_t next = at_ + 4;
        uint32_t a = 0;
        if (mode() == 3 || mode() == 4) {
            a = reg() < 7 ? i.integers[8 + reg()] : i.sr & 0x2000 ? i.at + 8 : i.usp;
            if (mode() == 4) a -= 12 * (uint32_t)count;
            step(i, 12 * count);
        } else {
            a = address(i, next);
        }
        for (int n = 0; n < 8; n++) { // FP0 is at the lowest address in each case
            if (!(registers >> (down ? n : 7 - n) & 1)) continue;
            if (out) fpsoftware::writeExtended(*ram_, a, i.fp[n]);
            else i.fp[n] = fpsoftware::readExtended(*ram_, a);
            a += 12;
        }
        complete(i, next);
        leave(i, false);
    }

    // The control addressing modes (PRM section 2). next: behind the words of the instruction so far
    uint32_t word(uint32_t& next) const {
        next += 2;
        return (uint32_t)(int32_t)(int16_t)ram_->get(next - 2, 2);
    }
    uint32_t longWord(uint32_t& next) const {
        next += 4;
        return ram_->get(next - 4, 4);
    }
    static uint32_t integer(const Image& i, uint32_t n) { // D0 to D7, A0 to A7
        return n < 15 ? i.integers[n] : i.sr & 0x2000 ? i.at + 8 : i.usp;
    }
    uint32_t address(const Image& i, uint32_t& next) const {
        const uint32_t from = next;
        const uint32_t an = integer(i, 8 + (uint32_t)reg());
        switch (mode()) {
        case 2: return an;
        case 5: return an + word(next);
        case 6: return indexed(i, an, next);
        default: break;
        }
        switch (reg()) {
        case 0: return word(next);
        case 1: return longWord(next);
        case 2: return from + word(next);
        default: return indexed(i, from, next);
        }
    }
    uint32_t indexed(const Image& i, uint32_t base, uint32_t& next) const { // PRM Figure 2-1, Tables 2-1 and 2-2
        const uint32_t w = word(next);
        uint32_t x = integer(i, w >> 12 & 15);
        if (!(w & 0x800)) x = (uint32_t)(int32_t)(int16_t)x;
        x <<= w >> 9 & 3;
        if (!(w & 0x100)) return base + x + (uint32_t)(int32_t)(int8_t)w;
        if (w & 0x40) x = 0;
        uint32_t a = w & 0x80 ? 0 : base;
        a += (w >> 4 & 3) == 2 ? word(next) : (w >> 4 & 3) == 3 ? longWord(next) : 0;
        if (!(w & 7)) return a + x;
        const uint32_t outer = (w & 3) == 2 ? word(next) : (w & 3) == 3 ? longWord(next) : 0;
        return w & 4 ? ram_->get(a, 4) + x + outer : ram_->get(a + x, 4) + outer;
    }
};

} // namespace software060
