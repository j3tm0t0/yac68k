// A small software package for the MC68060, for the tests: it finishes the integer instructions that the hardware
// leaves to software (vector 61), so that a program gets the results of an MC68020 or MC68040. MOVEP, CHK2, CMP2, CAS2,
// MULU.L and MULS.L with a 64-bit product, DIVU.L and DIVS.L with a 64-bit dividend, CAS.W and CAS.L with a misaligned
// operand.
//
// Written only from the M68060 User's Manual (UM): 7-4, 7-5 (BUSCR), 7-29, 7-31, 8-8, 8-19 to 8-21; and the M68000
// Family Programmer's Reference Manual (PRM): section 2 (addressing modes), 4-66 to 4-73, 4-82, 4-92 to 4-99, 4-131 to
// 4-141. No code of Motorola's package or of an emulator was read or used.
//
// How it works. Vector 61 leads to MC68060 code that saves the registers on the supervisor stack and comes to a NOP.
// There the test program calls Package::handle(), which knows nothing but A7. It decodes the instruction and
// calculates, but it does not access the memory of the program itself: it asks for one access, or for a step of the
// locked sequence, and the MC68060 code does it, with MOVES and the function code of the program, and comes back to the
// NOP. handle() starts again from the beginning each time, with the answers that it has got so far. At the end it
// leaves an image of the registers and the exception frame, which the exit code loads. It ends in RTE or in another
// handler: the trace handler (T was set), or that of CHK or of a division by zero, with the frame $2 that these
// exceptions have.
//
// PC-relative operands, and the pointers of the PC memory indirect modes, are program references (PRM 2.1, 2.2.11 to
// 2.2.15): SFC gets the code of the program space. The MC68060 makes a data access of it (UM Table 4-2).
//
// Limits: VBR is 0. The next handler starts with the interrupt mask of the program, but with the X, N, Z, V and C of
// this code; those of the program are in its frame. In supervisor mode an operand below A7
// cannot work, -(A7) included: the exception frame is there.
#pragma once
#include <stdint.h>

namespace software060 {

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

// ---- The MC68060 code ----

// The stack at the NOP, from A7 up
enum Offset : uint32_t {
    kRoutine = 0, // where to go on
    kCode = 4,    // the function code, or the address of the image
    kAddress = 8,
    kValue = 12,
    kImage = 16,  // DFC, SFC, USP, D0 to D7, A0 to A6; then the address of the next handler and one long word
    kRegisters = 28,
    kFrame = 96
};
const uint32_t kImageSize = 80; // up to a frame $0

const uint16_t kProgram[] = {
    0x518f,                         // 00 entry: SUBQ.L #8,A7
    0x48e7, 0xfffe,                 // 02 MOVEM.L D0-D7/A0-A6,-(A7)
    0x4e68, 0x2f08,                 // 06 MOVE USP,A0; MOVE.L A0,-(A7)
    0x4e7a, 0x0000, 0x2f00,         // 0a MOVEC SFC,D0; MOVE.L D0,-(A7)
    0x4e7a, 0x0001, 0x2f00,         // 10 MOVEC DFC,D0; MOVE.L D0,-(A7)
    0x4fef, 0xfff0,                 // 16 LEA -16(A7),A7
    0x4e71,                         // 1a NOP: here the test program works
    0x2057, 0x4ed0,                 // 1c MOVEA.L (A7),A0; JMP (A0)
    0x4cef, 0x0202, 0x0004,         // 20 read a byte: MOVEM.L 4(A7),D1/A1
    0x4e7b, 0x1000,                 // 26 MOVEC D1,SFC
    0x0e11, 0x0000,                 // 2a MOVES.B (A1),D0
    0x2f40, 0x000c, 0x60e6,         // 2e MOVE.L D0,12(A7); BRA.S the NOP
    0x4cef, 0x0202, 0x0004,         // 34 read a word
    0x4e7b, 0x1000, 0x0e51, 0x0000, // 3a
    0x2f40, 0x000c, 0x60d2,         // 42
    0x4cef, 0x0202, 0x0004,         // 48 read a long word
    0x4e7b, 0x1000, 0x0e91, 0x0000, // 4e
    0x2f40, 0x000c, 0x60be,         // 56
    0x4cef, 0x0202, 0x0004,         // 5c write a byte: MOVEM.L 4(A7),D1/A1
    0x4e7b, 0x1001,                 // 62 MOVEC D1,DFC
    0x202f, 0x000c,                 // 66 MOVE.L 12(A7),D0
    0x0e11, 0x0800, 0x60aa,         // 6a MOVES.B D0,(A1); BRA.S the NOP
    0x4cef, 0x0202, 0x0004,         // 70 write a word
    0x4e7b, 0x1001, 0x202f, 0x000c, // 76
    0x0e51, 0x0800, 0x6096,         // 7e
    0x4cef, 0x0202, 0x0004,         // 84 write a long word
    0x4e7b, 0x1001, 0x202f, 0x000c, // 8a
    0x0e91, 0x0800, 0x6082,         // 92
    0x007c, 0x0700,                 // 98 begin the locked sequence, without interrupts (UM 7-5): ORI #$0700,SR
    0x203c, 0x8000, 0x0000,         // 9c MOVE.L #$80000000,D0 (L)
    0x4e7b, 0x0008, 0x6000, 0xff72, // a2 MOVEC D0,BUSCR; BRA.W the NOP
    0x203c, 0xa000, 0x0000,         // aa the next write is the last one: MOVE.L #$A0000000,D0 (L and LE)
    0x4e7b, 0x0008, 0x6000, 0xff64, // b0
    0x7000,                         // b8 the end, and the interrupt mask as before (UM C-7): MOVEQ #0,D0
    0x4e7b, 0x0008,                 // ba MOVEC D0,BUSCR
    0x202f, 0x000c, 0x46c0,         // be MOVE.L 12(A7),D0; MOVE D0,SR
    0x6000, 0xff54,                 // c4 BRA.W the NOP
    0x2e6f, 0x0004,                 // c8 exit: MOVEA.L 4(A7),A7
    0x201f, 0x4e7b, 0x0001,         // cc MOVE.L (A7)+,D0; MOVEC D0,DFC
    0x201f, 0x4e7b, 0x0000,         // d2 MOVE.L (A7)+,D0; MOVEC D0,SFC
    0x205f, 0x4e60,                 // d8 MOVEA.L (A7)+,A0; MOVE A0,USP
    0x4cdf, 0x7fff,                 // dc MOVEM.L (A7)+,D0-D7/A0-A6
    0x4e75,                         // e0 RTS: to the next handler, or here:
    0x588f, 0x4e73                  // e2 ADDQ.L #4,A7; RTE
};
enum Routine : uint32_t { // offsets in kProgram
    kHook = 0x1a,
    kRead1 = 0x20,
    kRead2 = 0x34,
    kRead4 = 0x48,
    kWrite1 = 0x5c,
    kWrite2 = 0x70,
    kWrite4 = 0x84,
    kLock = 0x98,
    kLastWrite = 0xaa,
    kUnlock = 0xb8,
    kExit = 0xc8,
    kReturn = 0xe2
};

// ---- What the package does at the NOP ----

const uint32_t C = 1, V = 2, Z = 4, N = 8;

class Package {
public:
    uint32_t undefined = 0; // the flags that the PRM leaves undefined after the last instruction; they are unchanged
    unsigned long done = 0, locked = 0; // instructions, and those of them with a locked sequence
    uint32_t lockedAt = 0;              // the address of the last one with a locked sequence
    bool failed = false;                // an instruction that this package does not know

    void install(Ram& ram, uint32_t at) {
        base_ = at;
        for (uint32_t i = 0; i < sizeof kProgram / 2; i++) ram.put(at + 2 * i, 2, kProgram[i]);
    }
    uint32_t entry() const { return base_; }
    uint32_t hook() const { return base_ + kHook; }

    // What the MC68060 code does at the moment: the address of its access to the program's memory, and the bits L and
    // LE that BUSCR has to have in that access (UM 7-5)
    uint32_t address() const { return address_; }
    uint32_t lockBits() const { return lockBits_; }

    // Call at the entry
    void begin() { answers_ = 0, asked_ = false; }

    // Call at the NOP. sp: A7 there
    void handle(Ram& ram, uint32_t sp) {
        if (asked_) answer_[answers_++] = ram.get(sp + kValue, 4);
        load(ram, sp);
        step_ = 0;
        asked_ = false;
        next_ = pc_;
        Outcome o = run();
        if (!asked_ && o.vector == 0 && (sr_ & 0x8000)) o = Outcome{9};
        uint32_t target = base_ + kReturn;
        if (!asked_ && o.vector) target = read(4 * (uint32_t)o.vector, 4, 5);
        if (asked_) { // one more step for the MC68060 code
            ram.put(sp + kRoutine, 4, base_ + routine_);
            ram.put(sp + kCode, 4, code_);
            ram.put(sp + kAddress, 4, address_);
            ram.put(sp + kValue, 4, value_);
            if (routine_ == kLock) lockBits_ = 0x80000000;
            if (routine_ == kLastWrite) lockBits_ = 0xa0000000;
            if (routine_ == kUnlock) lockBits_ = 0;
            return;
        }
        done++;
        locked += lockSeen_;
        if (lockSeen_) lockedAt = pc_;
        // The frame ends where the program's A7 is now
        const uint32_t end = supervisor() ? a7_ : sp + kFrame + 8;
        const uint32_t image = end - 8 - kImageSize;
        const uint32_t frame = end - (o.vector ? 12 : 8);
        ram.put(sp + kRoutine, 4, base_ + kExit);
        ram.put(sp + kCode, 4, image);
        ram.put(image, 4, dfc_);
        ram.put(image + 4, 4, sfc_);
        ram.put(image + 8, 4, supervisor() ? usp_ : a7_);
        for (uint32_t i = 0; i < 15; i++) ram.put(image + 12 + 4 * i, 4, r_[i]);
        ram.put(image + 72, 4, target);
        ram.put(frame, 2, sr_);
        ram.put(frame + 2, 4, next_);
        ram.put(frame + 6, 2, (uint32_t)(o.vector ? 0x2000 | 4 * o.vector : 4 * 61)); // UM 8-19, 8-20
        if (o.vector) ram.put(frame + 8, 4, pc_);
    }

private:
    struct Outcome {
        int vector; // of an exception that the instruction ends in, or 0
    };
    uint32_t base_ = 0;
    uint32_t answer_[64];
    int answers_ = 0, step_ = 0;
    bool asked_ = false, lockSeen_ = false;
    uint32_t routine_ = 0, code_ = 0, address_ = 0, value_ = 0, lockBits_ = 0;
    uint32_t r_[15], a7_ = 0, usp_ = 0, sfc_ = 0, dfc_ = 0, pc_ = 0, next_ = 0;
    uint32_t sr_ = 0;
    uint32_t space_ = 0; // the function code for the operand that ea() has found

    bool supervisor() const { return (sr_ & 0x2000) != 0; }
    uint32_t& reg(uint32_t n) { return n == 15 ? a7_ : r_[n]; } // D0 to D7, A0 to A7
    static uint32_t mask(int size) { return size == 4 ? 0xffffffff : ((uint32_t)1 << (8 * size)) - 1; }
    static uint32_t extended(uint32_t v, int size) {
        return size == 1 ? (uint32_t)(int32_t)(int8_t)v : size == 2 ? (uint32_t)(int32_t)(int16_t)v : v;
    }
    void setLow(uint32_t n, uint32_t v, int size) { reg(n) = (reg(n) & ~mask(size)) | (v & mask(size)); }

    void load(const Ram& ram, uint32_t sp) {
        dfc_ = ram.get(sp + kImage, 4);
        sfc_ = ram.get(sp + kImage + 4, 4);
        usp_ = ram.get(sp + kImage + 8, 4);
        for (uint32_t i = 0; i < 15; i++) r_[i] = ram.get(sp + kRegisters + 4 * i, 4);
        sr_ = ram.get(sp + kFrame, 2);
        pc_ = ram.get(sp + kFrame + 2, 4);
        a7_ = supervisor() ? sp + kFrame + 8 : usp_;
        lockSeen_ = false;
    }

    // One step of the MC68060 code. After the first one without an answer nothing counts until handle() ends
    uint32_t step(uint32_t routine, uint32_t code, uint32_t address, uint32_t value) {
        if (asked_) return 0;
        if (step_ < answers_) return answer_[step_++];
        asked_ = true;
        routine_ = routine, code_ = code, address_ = address, value_ = value;
        return 0;
    }
    uint32_t data() const { return supervisor() ? 5 : 1; }
    uint32_t read(uint32_t a, int size, uint32_t fc) {
        return step(size == 1 ? kRead1 : size == 2 ? kRead2 : kRead4, fc, a, 0) & mask(size);
    }
    void write(uint32_t a, int size, uint32_t v) {
        step(size == 1 ? kWrite1 : size == 2 ? kWrite2 : kWrite4, data(), a, v);
    }
    uint32_t word() { // of the instruction
        const uint32_t v = read(next_, 2, data() + 1);
        next_ += 2;
        return v;
    }
    uint32_t longWord() {
        const uint32_t v = word() << 16;
        return v | word();
    }

    // The locked sequence. The operands in aligned pieces: "the final operand write cycle must not be misaligned"
    void lock() { step(kLock, 0, 0, 0), lockSeen_ = true; }
    void unlock() { step(kUnlock, 0, 0, 0x2000 | (sr_ & 0x1700)); } // no trace of this code
    static int piece(uint32_t a, int size) { return a & 1 ? 1 : size >= 4 && !(a & 2) ? 4 : size >= 2 ? 2 : 1; }
    uint32_t readPieces(uint32_t a, int size) {
        uint32_t v = 0;
        while (size) {
            const int n = piece(a, size);
            v = (n == 4 ? 0 : v << (8 * n)) | read(a, n, data());
            a += (uint32_t)n, size -= n;
        }
        return v;
    }
    void writePieces(uint32_t a, int size, uint32_t v, bool last) {
        while (size) {
            const int n = piece(a, size);
            if (last && n == size) step(kLastWrite, 0, 0, 0);
            write(a, n, v >> (8 * (size - n)) & mask(n));
            a += (uint32_t)n, size -= n;
        }
    }

    // The address of an operand of size bytes (PRM section 2). (An)+ and -(An) change An. Mode 0 and #data: operand()
    uint32_t ea(uint32_t mode, uint32_t n, int size) {
        space_ = data();
        uint32_t& an = reg(8 + n);
        const uint32_t step = (uint32_t)(size == 1 && n == 7 ? 2 : size);
        switch (mode) {
        case 2: return an;
        case 3: an += step; return an - step;
        case 4: an -= step; return an;
        case 5: return an + extended(word(), 2);
        case 6: return indexed(an);
        default: break;
        }
        const uint32_t at = next_; // PC-relative: from the extension word
        switch (n) {
        case 0: return extended(word(), 2);
        case 1: return longWord();
        case 2: space_ = data() + 1; return at + extended(word(), 2);
        case 3: space_ = data() + 1; return indexed(at);
        default: failed = true; return 0;
        }
    }
    uint32_t indexed(uint32_t base) { // PRM Figure 2-1, Table 2-1, 2-2
        const uint32_t w = word();
        const uint32_t x = reg(w >> 12);
        const uint32_t index = (w & 0x800 ? x : extended(x, 2)) << (w >> 9 & 3);
        if (!(w & 0x100)) return base + index + extended(w, 1);
        const uint32_t i = w & 0x40 ? 0 : index;
        uint32_t a = w & 0x80 ? 0 : base;
        const uint32_t bd = w >> 4 & 3, od = w & 3;
        a += bd == 2 ? extended(word(), 2) : bd == 3 ? longWord() : 0;
        if (!(w & 7)) return a + i;
        const uint32_t outer = od == 2 ? extended(word(), 2) : od == 3 ? longWord() : 0;
        const bool post = (w & 4) != 0;
        return read(a + (post ? 0 : i), 4, space_) + (post ? i : 0) + outer;
    }
    uint32_t operand(uint32_t op) { // a long word
        const uint32_t mode = op >> 3 & 7, n = op & 7;
        if (mode == 0) return r_[n];
        if (mode == 7 && n == 4) return longWord();
        const uint32_t a = ea(mode, n, 4); // sets space_
        return read(a, 4, space_);
    }

    void setFlags(uint32_t flags, uint32_t unknown = 0) { // N, Z, V, C
        sr_ = (sr_ & (~(uint32_t)15 | unknown)) | (flags & ~unknown);
        if (!asked_) undefined = unknown;
    }
    uint32_t compare(uint32_t destination, uint32_t source, int size) { // the flags of CMP (PRM 4-75)
        const uint32_t top = (mask(size) >> 1) + 1;
        const uint32_t d = destination & mask(size), s = source & mask(size), r = (d - s) & mask(size);
        return (r & top ? N : 0) | (r ? 0 : Z) | ((d ^ s) & (d ^ r) & top ? V : 0) | (s > d ? C : 0);
    }

    Outcome run() {
        const uint32_t op = word();
        if (asked_) return Outcome{0};
        if ((op & 0xf138) == 0x0108) return movep(op);
        if (op == 0x0cfc || op == 0x0efc) return cas2(op == 0x0efc ? 4 : 2);
        if ((op & 0xfdc0) == 0x0cc0) return cas(op, op & 0x0200 ? 4 : 2);
        if ((op & 0xf9c0) == 0x00c0) return chk2(op, 1 << (op >> 9 & 3));
        if ((op & 0xffc0) == 0x4c00) return multiply(op);
        if ((op & 0xffc0) == 0x4c40) return divide(op);
        failed = true;
        return Outcome{0};
    }

    Outcome movep(uint32_t op) { // PRM 4-131. No flags
        const uint32_t dn = op >> 9 & 7;
        const int size = op & 0x40 ? 4 : 2;
        const uint32_t a = reg(8 + (op & 7)) + extended(word(), 2);
        uint32_t v = 0;
        for (int i = 0; i < size; i++) {
            const uint32_t at = a + 2 * (uint32_t)i;
            if (op & 0x80) write(at, 1, r_[dn] >> (8 * (size - 1 - i)) & 0xff);
            else v = v << 8 | read(at, 1, data());
        }
        if (!(op & 0x80)) setLow(dn, v, size);
        if (!asked_) undefined = 0;
        return Outcome{0};
    }

    Outcome chk2(uint32_t op, int size) { // PRM 4-71, 4-82
        const uint32_t w = word();
        const uint32_t a = ea(op >> 3 & 7, op & 7, size);
        uint32_t low = read(a, size, space_), high = read(a + (uint32_t)size, size, space_);
        uint32_t v = reg(w >> 12), m = mask(size);
        if (w & 0x8000) low = extended(low, size), high = extended(high, size), m = 0xffffffff;
        v &= m;
        // In a circle: right for signed and for unsigned bounds
        const bool out = ((v - low) & m) > ((high - low) & m);
        setFlags((v == low || v == high ? Z : 0) | (out ? C : 0), N | V);
        return Outcome{out && (w & 0x800) ? 6 : 0};
    }

    Outcome cas(uint32_t op, int size) { // PRM 4-66
        const uint32_t w = word();
        const uint32_t dc = w & 7, du = w >> 6 & 7;
        const uint32_t a = ea(op >> 3 & 7, op & 7, size);
        lock();
        const uint32_t v = readPieces(a, size);
        const uint32_t f = compare(v, r_[dc], size);
        writePieces(a, size, f & Z ? r_[du] & mask(size) : v, true); // always, as the hardware does (UM 7-29)
        unlock();
        if (!(f & Z)) setLow(dc, v, size);
        setFlags(f);
        return Outcome{0};
    }

    Outcome cas2(int size) { // PRM 4-66 to 4-68
        const uint32_t w1 = word(), w2 = word();
        const uint32_t a1 = reg(w1 >> 12), a2 = reg(w2 >> 12);
        lock();
        const uint32_t v1 = readPieces(a1, size), v2 = readPieces(a2, size);
        uint32_t f = compare(v1, r_[w1 & 7], size);
        if (f & Z) f = compare(v2, r_[w2 & 7], size);
        if (f & Z) {
            writePieces(a1, size, r_[w1 >> 6 & 7] & mask(size), false);
            writePieces(a2, size, r_[w2 >> 6 & 7] & mask(size), true);
        } else {
            writePieces(a1, size, v1, true);
        }
        unlock();
        if (!(f & Z)) setLow(w2 & 7, v2, size), setLow(w1 & 7, v1, size); // Dc1 = Dc2: operand 1
        setFlags(f);
        return Outcome{0};
    }

    Outcome multiply(uint32_t op) { // PRM 4-135, 4-138
        const uint32_t w = word();
        const uint32_t s = operand(op), d = r_[w >> 12 & 7];
        const uint64_t p = w & 0x800 ? (uint64_t)((int64_t)(int32_t)s * (int32_t)d) : (uint64_t)s * d;
        r_[w & 7] = (uint32_t)(p >> 32);
        r_[w >> 12 & 7] = (uint32_t)p;
        setFlags((p >> 63 ? N : 0) | (p ? 0 : Z));
        return Outcome{0};
    }

    Outcome divide(uint32_t op) { // PRM 4-92 to 4-99
        const uint32_t w = word();
        const uint32_t dq = w >> 12 & 7, dr = w & 7;
        const bool isSigned = (w & 0x800) != 0;
        const uint32_t s = operand(op);
        if (s == 0) {
            setFlags(0, N | Z | V); // "C - Always cleared" (PRM 4-92, 4-96), with no exception for this case
            return Outcome{5};
        }
        const uint64_t d = (uint64_t)r_[dr] << 32 | r_[dq];
        const bool minusD = isSigned && d >> 63, minusS = isSigned && s >> 31;
        const uint64_t ad = minusD ? 0 - d : d;
        const uint32_t as = minusS ? 0 - s : s;
        const uint64_t q = ad / as;
        const uint32_t r = (uint32_t)(ad % as);
        const bool minus = minusD != minusS;
        if (q > (!isSigned ? 0xffffffffu : minus ? 0x80000000u : 0x7fffffffu)) {
            setFlags(V, N | Z);
            return Outcome{0};
        }
        const uint32_t result = minus ? 0 - (uint32_t)q : (uint32_t)q;
        r_[dr] = minusD ? 0 - r : r;
        r_[dq] = result; // after the remainder: Dr = Dq gives the quotient
        setFlags((result >> 31 ? N : 0) | (result ? 0 : Z));
        return Outcome{0};
    }
};

} // namespace software060
