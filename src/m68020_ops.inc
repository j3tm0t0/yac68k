// MC68020 integer instructions that the 68000 and 68010 do not have: Core<MODEL> with MODEL >= 2 (included from
// m68k_core.inc). PRM section 4; the decisions where the manual leaves a result undefined are in the README ("CPU
// model"). Their time comes from the tables of UM section 8 (src/m68020_timing.inc).

namespace m68k {
namespace detail {

// MULU.L / MULS.L <ea>,Dl or <ea>,Dh:Dl (PRM 4-135, 4-138). Extension word: 14-12 Dl, 11 signed, 10 64-bit result,
// 2-0 Dh. A 64-bit result with Dh = Dl (undefined in the manual) leaves the high half there (it is written last)
template <int MODEL> void Core<MODEL>::opMulL(uint16_t op) {
    if (MODEL == 6 && (irc_ & 0x0400)) return unimplemented060(); // a 64-bit product (src/m68060_ops.inc)
    const uint16_t ext = readExt();
    uint32_t addr = 0;
    const uint32_t s = readOperand<4>(MODE, REG, addr);
    const int dl = (ext >> 12) & 7, dh = ext & 7;
    const bool sgn = (ext & 0x0800) != 0;
    if (MODEL == 4) t020_.var = sgn; // the timing's case
    const uint32_t d = d_[dl];
    const uint64_t r = sgn ? (uint64_t)((int64_t)(int32_t)s * (int64_t)(int32_t)d) : (uint64_t)s * d;
    if (ext & 0x0400) {
        d_[dl] = (uint32_t)r;
        d_[dh] = (uint32_t)(r >> 32);
        flagN_ = (uint32_t)(r >> 63);
        flagZ_ = r == 0;
        flagV_ = 0;
    } else {
        const uint32_t lo = (uint32_t)r;
        d_[dl] = lo;
        flagN_ = lo >> 31;
        flagZ_ = lo == 0;
        flagV_ = sgn ? (int64_t)r != (int64_t)(int32_t)lo : (r >> 32) != 0; // the high half is lost
    }
    flagC_ = 0;
    prefetch();
}

// DIVU.L / DIVS.L / DIVUL.L / DIVSL.L (PRM 4-92 to 4-99). Extension word: 14-12 Dq, 11 signed, 10 64-bit dividend
// (Dr:Dq), 2-0 Dr. The remainder goes to Dr, then the quotient to Dq: with Dr = Dq only the quotient is kept.
// Overflow: V = 1, C = 0, the registers, N and Z unchanged. Division by zero: C = 0, N, Z and V unchanged (undefined
// in the manual), then the exception (vector 5)
template <int MODEL> void Core<MODEL>::opDivL(uint16_t op) {
    if (MODEL == 6 && (irc_ & 0x0400)) return unimplemented060(); // a 64-bit dividend (src/m68060_ops.inc)
    const uint16_t ext = readExt();
    uint32_t addr = 0;
    const uint32_t s = readOperand<4>(MODE, REG, addr);
    const int dq = (ext >> 12) & 7, dr = ext & 7;
    const bool sgn = (ext & 0x0800) != 0, wide = (ext & 0x0400) != 0;
    t020_.var = sgn; // the timing's case (src/m68020_timing.inc)
    if (s == 0) {
        rememberCcr040();
        flagC_ = 0;
        exception(5, pc_ + 2, 0);
        return;
    }
    uint32_t q, rem;
    if (!sgn) {
        const uint64_t n = wide ? ((uint64_t)d_[dr] << 32) | d_[dq] : d_[dq];
        const uint64_t q64 = n / s;
        if (q64 > 0xffffffffu) {
            flagV_ = 1;
            flagC_ = 0;
            prefetch();
            return;
        }
        q = (uint32_t)q64;
        rem = (uint32_t)(n % s);
    } else {
        const int64_t n = wide ? (int64_t)(((uint64_t)d_[dr] << 32) | d_[dq]) : (int64_t)(int32_t)d_[dq];
        const int64_t v = (int32_t)s;
        // INT64_MIN / -1 does not fit (and is undefined in C++); other quotients outside 32 bits overflow too
        if ((v == -1 && n == INT64_MIN) || n / v < INT32_MIN || n / v > INT32_MAX) {
            flagV_ = 1;
            flagC_ = 0;
            prefetch();
            return;
        }
        q = (uint32_t)(int32_t)(n / v);
        rem = (uint32_t)(int32_t)(n % v); // the sign of the dividend, as the manual says
    }
    d_[dr] = rem;
    d_[dq] = q;
    flagN_ = q >> 31;
    flagZ_ = q == 0;
    flagV_ = flagC_ = 0;
    prefetch();
}

// CHK.L <ea>,Dn (PRM 4-69). The flags that the manual leaves undefined are set as by CHK.W
template <int MODEL> void Core<MODEL>::opChkL(uint16_t op) {
    uint32_t addr = 0;
    const int32_t bound = (int32_t)readOperand<4>(MODE, REG, addr);
    const int32_t v = (int32_t)d_[REG9];
    rememberCcr040();
    flagN_ = v < 0;
    flagZ_ = v == 0;
    flagV_ = flagC_ = 0;
    if (v > bound || v < 0) {
        pageEnd040(); // src/m68040_fault.inc
        exception(6, pc_ + 2, 0);
        return;
    }
    prefetch();
}

template <int S> static inline uint32_t extend32(uint32_t v) { return S == 1 ? sext8(v) : S == 2 ? sext16(v) : v; }

// CHK2 / CMP2 <ea>,Rn (PRM 4-71, 4-82): the lower bound at ea, the upper bound after it. For a data register the low
// S bytes are compared; for An the bounds are sign-extended and all 32 bits compared. The range goes up from the
// lower bound to the upper bound with wraparound, which is right for signed and for unsigned bounds (the manual asks
// for the smaller one as the lower bound). Z: equal to a bound; C: out of the range. N and V are undefined: the 68030
// has them from one of the subtractions, as measured (#332); the others leave them unchanged (not measured)
template <int MODEL> template <int S> void Core<MODEL>::opChk2(uint16_t op) {
    const uint16_t ext = readExt();
    t020_.var = (ext >> 11) & 1; // CHK2: the timing's case
    const int mode = MODE, reg = REG;
    const uint32_t addr = ea<S>(mode, reg);
    const bool prog = mode == 7 && (reg == 2 || reg == 3);
    uint32_t lo = read<S>(addr, prog), hi = read<S>(addr + S, prog);
    const int r = (ext >> 12) & 7;
    uint32_t v;
    if (ext & 0x8000) {
        v = a_[r];
        if (S == 1) {
            lo = sext8(lo);
            hi = sext8(hi);
        } else if (S == 2) {
            lo = sext16(lo);
            hi = sext16(hi);
        }
    } else {
        v = d_[r] & Mask<S>::v;
    }
    // The timing's cases (src/m68040_timing.inc)
    if (MODEL == 4) t020_.var = (uint8_t)(t020_.var | (ext & 0x8000 ? 2 : 0) | (hi < lo ? 4 : 0));
    rememberCcr040();
    flagZ_ = v == lo || v == hi;
    // Unsigned distances from the lower bound: inside if v - lo <= hi - lo (for the size of the comparison)
    const uint32_t m = (ext & 0x8000) ? 0xffffffffu : Mask<S>::v;
    flagC_ = ((v - lo) & m) > ((hi - lo) & m);
    if (MODEL == 3) chk2Flags030(extend32<S>(lo), extend32<S>(hi), ext & 0x8000 ? v : extend32<S>(v));
    if ((ext & 0x0800) && flagC_) {
        exception(6, pc_ + 2, 0);
        return;
    }
    prefetch();
}

// N and V of CHK2 and CMP2 on the 68030, from 32-bit numbers, compared as unsigned: all 6336 results measured on a chip
// (CMP2 with .B, .W and .L, Dn and An) are these. C and Z of the subtraction are the instruction's too
template <int MODEL> void Core<MODEL>::chk2Flags030(uint32_t lo, uint32_t hi, uint32_t v) {
    flagN_ = flagV_ = 0;
    if (v == lo || v == hi) return;
    uint32_t a = v, b = lo; // a - b
    if (lo <= hi && v > lo) a = hi, b = v;
    if (lo > hi && v < hi) a = lo, b = v;
    const uint32_t r = a - b;
    flagN_ = r >> 31;
    flagV_ = ((a ^ b) & (a ^ r)) >> 31;
}

// Bcc / BRA / BSR with the 32-bit displacement (8-bit field $FF; PRM 4-25, 4-55, 4-59). The displacement is
// relative to the address of its first word (opcode + 2). Each word is fetched once: the high word is in IRC
template <int MODEL> void Core<MODEL>::bccLong(uint16_t op) {
    const int cc = (op >> 8) & 15;
    useWord(pc_ + 2);
    const uint32_t hi = irc_, lo = fetch(pc_ + 4);
    useWord(pc_ + 4);
    const uint32_t target = pc_ + 2 + ((hi << 16) | lo);
    if (MODEL == 6) t020_.var = (int32_t)(target - pc_) <= 0; // backward, for the timing (src/m68060_timing.inc)
    if (cc == 1) { // BSR
        remember040(7);
        push32(pc_ + 6);
        setFaultPc(target);
        jump(target);
        return;
    }
    if (MODEL >= 4 && (target & 1)) addressError(target, false, true); // also when not taken (src/m68040_core.inc)
    if (cond(cc)) {
        jump(target);
        return;
    }
    pc_ += 2; // past the high word, with the low word in IRC
    irc_ = (uint16_t)lo;
    readExt();
    prefetch();
}

// LINK.L An,#d32 (PRM 4-111)
template <int MODEL> void Core<MODEL>::opLinkL(uint16_t op) {
    const int an = REG;
    const uint32_t disp = readExtLong();
    push32(a_[an]);
    a_[an] = a_[7];
    a_[7] += disp;
    prefetch();
}

// EXTB.L Dn (PRM 4-106)
template <int MODEL> void Core<MODEL>::opExtb(uint16_t op) {
    const int dn = REG;
    d_[dn] = logic<4>(sext8(d_[dn]));
    prefetch();
}

// TRAPcc, TRAPcc.W #d16, TRAPcc.L #d32 (PRM 4-189): the operand is only skipped. If cc is true, the exception
// (vector 7) with the address of the next instruction
template <int MODEL> void Core<MODEL>::opTrapcc(uint16_t op) {
    const int words = (op & 7) == 2 ? 1 : (op & 7) == 3 ? 2 : 0;
    for (int i = 0; i < words; i++) readExt();
    prefetch();
    if (cond((op >> 8) & 15)) exception(7, pc_, 0);
}

// PACK / UNPK (PRM 4-156, 4-195), with the 16-bit adjustment after the opcode. No flags.
// Memory form: PACK reads its two bytes from -(Ax) (first the low-order one, at Ax - 1) and writes one byte to -(Ay);
// UNPK reads one byte from -(Ax) and writes two to -(Ay) (first the low-order one). The single byte steps A7 by 2, as
// every byte -(A7) does; the two bytes of a word step it by 1 each
template <int MODEL> template <bool UNPK> void Core<MODEL>::opPack(uint16_t op) {
    const uint16_t adj = readExt();
    const int x = REG, y = REG9;
    if (!(op & 8)) {
        if (!UNPK) {
            const uint32_t v = (d_[x] + adj) & 0xffff;
            setD<1>(y, ((v >> 4) & 0xf0) | (v & 0x0f));
        } else {
            const uint32_t b = d_[x] & 0xff;
            setD<2>(y, ((((b & 0xf0) << 4) | (b & 0x0f)) + adj) & 0xffff);
        }
    } else if (!UNPK) {
        remember040(x);
        a_[x] -= 1;
        const uint32_t lo = read<1>(a_[x]);
        a_[x] -= 1;
        const uint32_t hi = read<1>(a_[x]);
        const uint32_t v = (((hi << 8) | lo) + adj) & 0xffff;
        a_[y] -= y == 7 ? 2 : 1;
        write<1>(a_[y], ((v >> 4) & 0xf0) | (v & 0x0f));
    } else {
        remember040(x);
        a_[x] -= x == 7 ? 2 : 1;
        const uint32_t b = read<1>(a_[x]);
        const uint32_t v = ((((b & 0xf0) << 4) | (b & 0x0f)) + adj) & 0xffff;
        const bool held = MODEL == 6 && holdLock060(); // one operand of 16 bits for LE (src/m68k_core.h)
        a_[y] -= 1;
        write<1>(a_[y], v & 0xff);
        a_[y] -= 1;
        write<1>(a_[y], v >> 8);
        if (MODEL == 6) endOperand060(held);
    }
    prefetch();
}

// The bytes of a bit field in memory: n = 1 to 5 bytes from addr, big-endian, as one operand. 1 to 4 bytes are one
// operand of that size, split into bus cycles as any other; 5 bytes are split at the long word boundary inside them
template <int MODEL> uint32_t Core<MODEL>::bfReadPart(uint32_t addr, int n, int fc) {
    switch (n) { // through readOp020(): a bus error can be continued (src/m68020_fault.inc)
    case 1: return readOp020<1>(addr, fc);
    case 2: return readOp020<2>(addr, fc);
    case 3: return readOp020<3>(addr, fc);
    default: return readOp020<4>(addr, fc);
    }
}
template <int MODEL> void Core<MODEL>::bfWritePart(uint32_t addr, int n, uint32_t v, int fc) {
    switch (n) {
    case 1: writeOp020<1>(addr, v, fc); break;
    case 2: writeOp020<2>(addr, v, fc); break;
    case 3: writeOp020<3>(addr, v, fc); break;
    default: writeOp020<4>(addr, v, fc); break;
    }
}
template <int MODEL> uint64_t Core<MODEL>::bfRead(uint32_t addr, int n, int fc) {
    if (n < 5) return bfReadPart(addr, n, fc);
    if (MODEL >= 4) { // src/m68040_fault.inc
        unit().fieldAddr_ = addr;
        undo040_ |= UNDO_FIELD;
    }
    const int first = 4 - (int)(addr & 3);
    const uint64_t hi = bfReadPart(addr, first, fc);
    return hi << (8 * (5 - first)) | bfReadPart(addr + (uint32_t)first, 5 - first, fc);
}
template <int MODEL> void Core<MODEL>::bfWrite(uint32_t addr, int n, uint64_t v) {
    if (MODEL == 4) return bfWrite040(addr, n, v); // src/m68040_fault.inc
    const int fc = fcData();
    if (n < 5) {
        bfWritePart(addr, n, (uint32_t)v, fc);
        return;
    }
    const int first = 4 - (int)(addr & 3), rest = 5 - first;
    if (MODEL == 6 && slow040_) return writeField060(addr, v); // src/m68060_mmu.inc
    bfWritePart(addr, first, (uint32_t)(v >> (8 * rest)), fc);
    bfWritePart(addr + (uint32_t)first, rest, (uint32_t)v & (uint32_t)((1ull << (8 * rest)) - 1), fc);
}

// BFTST, BFEXTU, BFCHG, BFEXTS, BFCLR, BFFFO, BFSET, BFINS (PRM 4-33 to 4-52), opcode bits 10-8 in that order.
// Extension word: 14-12 Dn, 11 Do, 10-6 offset or its register, 5 Dw, 4-0 width or its register.
// - Offset: 0 to 31, or Dn as a signed 32-bit number. Width: 1 to 32 (0 means 32); from Dn, modulo 32.
// - Offset 0 is the most significant bit: of Dn (the field wraps from bit 0 to bit 31 of the register), or
//   of the byte at the address (in memory the offset moves the address by offset / 8, rounded down, which can be
//   below it). In memory only the bytes that hold the field are read and written: 1 to 5.
// - Flags from the field (BFINS: from the inserted value): N its most significant bit, Z if all zero, V = C = 0, X
//   kept. BFFFO gives offset + the position of the first set bit in the field, or offset + width if there is none.
template <int MODEL> void Core<MODEL>::opBitField(uint16_t op) {
    if (MODEL < 2) return; // decoded for the 68020 and later only
    const int kind = (op >> 8) & 7;
    const uint16_t ext = readExt();
    const int mode = MODE, reg = REG, dn = (ext >> 12) & 7;
    uint32_t addr = mode != 0 ? ea<1>(mode, reg) : 0;
    uint32_t offsetReg = d_[(ext >> 6) & 7], widthReg = d_[ext & 7];
    if (mode != 0 && (ext & 0x0800)) offsetReg = latch020(offsetReg); // (src/m68020_fault.inc)
    if (mode != 0 && (ext & 0x0020)) widthReg = latch020(widthReg);
    const int32_t offset = (ext & 0x0800) ? (int32_t)offsetReg : (ext >> 6) & 31;
    int width = (int)(((ext & 0x0020) ? widthReg : ext) & 31);
    if (width == 0) width = 32;
    if (MODEL == 4) t020_.var = ext & 0x0820 ? 2 : 0; // for the timing of a field in Dn
    const uint32_t ones = width == 32 ? 0xffffffffu : (1u << width) - 1;
    uint32_t field;
    uint32_t rot = 0;           // register: the value rotated so that the field starts at bit 31
    int n = 0, shift = 0;       // memory: bytes, and the position of the field's lowest bit in them
    uint64_t data = 0;
    int off = 0;
    if (mode == 0) {
        off = offset & 31;
        const uint32_t v = d_[reg];
        rot = off ? (v << off) | (v >> (32 - off)) : v;
        field = (rot >> (32 - width)) & ones;
    } else {
        const int64_t o = offset;
        const int64_t bytes = o >= 0 ? o / 8 : -((-o + 7) / 8); // rounded down
        const int bit = (int)(o - bytes * 8);
        addr += (uint32_t)bytes;
        n = (bit + width + 7) / 8;
        t020_.var = n == 5; // the timing's case
        if (MODEL == 4) t020_.var = (addr & 3) + (uint32_t)n > 4; // src/m68040_timing.inc
        shift = n * 8 - bit - width;
        const bool prog = mode == 7 && (reg == 2 || reg == 3); // only for the reading ones; 68040: UM40 8-28
        data = bfRead(addr, n, prog && MODEL < 4 ? fcProg() : fcData());
        field = (uint32_t)(data >> shift) & ones;
    }
    uint32_t flagsFrom = field, result = field;
    switch (kind) {
    case 1: d_[dn] = field; break;          // BFEXTU
    case 2: result = ~field & ones; break;  // BFCHG
    case 3: // BFEXTS
        d_[dn] = width == 32 ? field : (uint32_t)(((int32_t)(field << (32 - width))) >> (32 - width));
        break;
    case 4: result = 0; break;              // BFCLR
    case 5: {                               // BFFFO
        int pos = 0;
        while (pos < width && !((field >> (width - 1 - pos)) & 1)) pos++;
        d_[dn] = (uint32_t)offset + (uint32_t)pos;
        break;
    }
    case 6: result = ones; break;                     // BFSET
    case 7: result = flagsFrom = d_[dn] & ones; break; // BFINS
    }
    flagN_ = (flagsFrom >> (width - 1)) & 1;
    flagZ_ = flagsFrom == 0;
    flagV_ = flagC_ = 0;
    if (kind == 2 || kind == 4 || kind == 6 || kind == 7) {
        if (mode == 0) {
            const uint32_t m = ones << (32 - width);
            rot = (rot & ~m) | ((result << (32 - width)) & m);
            d_[reg] = off ? (rot >> off) | (rot << (32 - off)) : rot;
        } else {
            data = (data & ~((uint64_t)ones << shift)) | ((uint64_t)result << shift);
            if (MODEL == 6 && kind != 7) readAgain060(n < 5 ? 1 : 2); // src/m68060_timing.inc
            bfWrite(addr, n, data);
        }
    }
    prefetch();
}

template <int MODEL> void Core<MODEL>::lockBus(bool locked) {
    busLocked_ = locked;
    if (MODEL == 6 && lock060_) { // LOCK of BUSCR (src/m68k_state.cpp): the read of TAS or CAS is an operand access
        M68060Unit& u = *unit060_;
        if (u.lock_ == LOCK_ON) return;
        u.lock_ = LOCK_ON; // locked: TAS and CAS end their lock with LOCK of BUSCR asserted, or after it has ended
    }
    bus_->busLock(locked);
}

// CAS Dc,Du,<ea> (PRM 4-66 to 4-68). Extension word: 8-6 Du, 2-0 Dc (the other bits are not checked). The operand is
// read and compared as CMP does (ea - Dc); if equal, Du is written to it, otherwise it goes to the low part of Dc.
// The accesses are a locked sequence (busLock()); they always call the Bus, never a fast page, as TAS. When the
// comparison fails, no write cycle follows (UM 5-39; UM 8-38 gives CAS 12(1/0/0) and CAS2 19(2/0/0) for an
// unsuccessful compare, with no write; the PRM, 4-68, names writing the operand back as a 68040 feature).
template <int MODEL> template <int S> void Core<MODEL>::opCas(uint16_t op) {
    if (MODEL < 2) return; // decoded for the 68020 and later only
    const uint16_t ext = readExt();
    const int du = (ext >> 6) & 7, dc = ext & 7;
    const uint32_t an = a_[REG];
    const uint32_t addr = ea<S>(MODE, REG);
    if (MODEL == 6 && (addr & (S - 1))) { // a misaligned operand: (An)+ and -(An) undone (src/m68060_ops.inc)
        a_[REG] = an;
        return unimplemented060();
    }
    const uint32_t m = Mask<S>::v;
    if (MODEL >= 4) checkLocked040(addr, S); // src/m68040_mmu.inc
    const bool again = lockStart020(); // completed before a bus error after it (src/m68020_fault.inc)
    if (!again) lockBus(true);
    const uint32_t v = lockedRead020<S>(addr);
    cmp<S>(d_[dc], v);
    if (flagZ_) {
        lockedWrite020<S>(addr, d_[du] & m);
    } else {
        d_[dc] = (d_[dc] & ~m) | v;
        // 68040: the value read is written back, so that the locked sequence ends with a write (UM40 7-26)
        if (MODEL >= 4) writeCycles<S, false>(addr, v, fcData());
    }
    if (!again) lockBus(false);
    opLock_ = 0xffff;
    prefetch();
}

// CAS2 Dc1:Dc2,Du1:Du2,(Rn1):(Rn2), word or long (PRM 4-66 to 4-68). Two extension words: 15 D/A, 14-12 Rn, 8-6 Du,
// 2-0 Dc (the other bits are not checked). Both operands are read, operand 1 first; the flags come from comparing
// operand 1 and, if equal, operand 2. Both equal: Du1 is written to operand 1, then Du2 to operand 2 (the order of
// the two writes is yac68k's choice; the PRM does not give it). Otherwise both operands go to Dc1 and Dc2, Dc1 last,
// so that operand 1 is kept when Dc1 = Dc2 (PRM 4-68). Overlapping operands are undefined in the PRM; here they are
// read and written in the order above.
template <int MODEL> template <int S> void Core<MODEL>::opCas2(uint16_t op) {
    (void)op;
    if (MODEL < 2) return; // decoded for the 68020 and later only
    const uint16_t e1 = readExt();
    const uint16_t e2 = readExt();
    const uint32_t m = Mask<S>::v;
    const uint32_t a1 = (e1 & 0x8000) ? a_[(e1 >> 12) & 7] : d_[(e1 >> 12) & 7];
    const uint32_t a2 = (e2 & 0x8000) ? a_[(e2 >> 12) & 7] : d_[(e2 >> 12) & 7];
    const int dc1 = e1 & 7, dc2 = e2 & 7, du1 = (e1 >> 6) & 7, du2 = (e2 >> 6) & 7;
    if (MODEL >= 4) {
        checkLocked040(a1, S);
        checkLocked040(a2, S);
    }
    const bool again = lockStart020(); // completed before a bus error after it (src/m68020_fault.inc)
    if (!again) lockBus(true);
    const uint32_t v1 = lockedRead020<S>(a1);
    const uint32_t v2 = lockedRead020<S>(a2);
    cmp<S>(d_[dc1], v1);
    if (flagZ_) cmp<S>(d_[dc2], v2);
    if (flagZ_) {
        lockedWrite020<S>(a1, d_[du1] & m);
        lockedWrite020<S>(a2, d_[du2] & m);
    } else {
        d_[dc2] = (d_[dc2] & ~m) | v2;
        d_[dc1] = (d_[dc1] & ~m) | v1;
        if (MODEL == 4) writeCycles<S, false>(a2, v2, fcData()); // operand 2 (UM40 7-26; PRM 4-68: 1)
    }
    if (!again) lockBus(false);
    opLock_ = 0xffff;
    prefetch();
}

} // namespace detail
} // namespace m68k
