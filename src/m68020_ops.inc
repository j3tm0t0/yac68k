// MC68020 integer instructions that the 68000 and 68010 do not have: Core<MODEL> with MODEL >= 2 (included from
// m68k_core.inc). PRM section 4; the decisions where the manual leaves a result undefined are in the README ("CPU
// model"). The clocks are placeholders until the 68020 timing (M10.10): each instruction costs its bus cycles only.

namespace m68k {
namespace detail {

// MULU.L / MULS.L <ea>,Dl or <ea>,Dh:Dl (PRM 4-135, 4-138). Extension word: 14-12 Dl, 11 signed, 10 64-bit result,
// 2-0 Dh. A 64-bit result with Dh = Dl (undefined in the manual) leaves the high half there (it is written last)
template <int MODEL> void Core<MODEL>::opMulL(uint16_t op) {
    const uint16_t ext = readExt();
    uint32_t addr = 0;
    const uint32_t s = readOperand<4>(MODE, REG, addr);
    const int dl = (ext >> 12) & 7, dh = ext & 7;
    const bool sgn = (ext & 0x0800) != 0;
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
    const uint16_t ext = readExt();
    uint32_t addr = 0;
    const uint32_t s = readOperand<4>(MODE, REG, addr);
    const int dq = (ext >> 12) & 7, dr = ext & 7;
    const bool sgn = (ext & 0x0800) != 0, wide = (ext & 0x0400) != 0;
    if (s == 0) {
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
    flagN_ = v < 0;
    flagZ_ = v == 0;
    flagV_ = flagC_ = 0;
    if (v > bound || v < 0) {
        exception(6, pc_ + 2, 0);
        return;
    }
    prefetch();
}

// CHK2 / CMP2 <ea>,Rn (PRM 4-71, 4-82): the lower bound at ea, the upper bound after it. For a data register the low
// S bytes are compared; for An the bounds are sign-extended and all 32 bits compared. The range goes up from the
// lower bound to the upper bound with wraparound, which is right for signed and for unsigned bounds (the manual asks
// for the smaller one as the lower bound). Z: equal to a bound; C: out of the range. N and V are left unchanged
// (undefined)
template <int MODEL> template <int S> void Core<MODEL>::opChk2(uint16_t op) {
    const uint16_t ext = readExt();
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
    flagZ_ = v == lo || v == hi;
    // Unsigned distances from the lower bound: inside if v - lo <= hi - lo (for the size of the comparison)
    const uint32_t m = (ext & 0x8000) ? 0xffffffffu : Mask<S>::v;
    flagC_ = ((v - lo) & m) > ((hi - lo) & m);
    if ((ext & 0x0800) && flagC_) {
        exception(6, pc_ + 2, 0);
        return;
    }
    prefetch();
}

// Bcc / BRA / BSR with the 32-bit displacement (8-bit field $FF; PRM 4-25, 4-55, 4-59). The displacement is
// relative to the address of its first word (opcode + 2). Each word is fetched once: the high word is in IRC
template <int MODEL> void Core<MODEL>::bccLong(uint16_t op) {
    const int cc = (op >> 8) & 15;
    const uint32_t hi = irc_, lo = fetch(pc_ + 4);
    const uint32_t target = pc_ + 2 + ((hi << 16) | lo);
    if (cc == 1) { // BSR
        push32(pc_ + 6);
        setFaultPc(target);
        jump(target);
        return;
    }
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
        a_[x] -= 1;
        const uint32_t lo = read<1>(a_[x]);
        a_[x] -= 1;
        const uint32_t hi = read<1>(a_[x]);
        const uint32_t v = (((hi << 8) | lo) + adj) & 0xffff;
        a_[y] -= y == 7 ? 2 : 1;
        write<1>(a_[y], ((v >> 4) & 0xf0) | (v & 0x0f));
    } else {
        a_[x] -= x == 7 ? 2 : 1;
        const uint32_t b = read<1>(a_[x]);
        const uint32_t v = ((((b & 0xf0) << 4) | (b & 0x0f)) + adj) & 0xffff;
        a_[y] -= 1;
        write<1>(a_[y], v & 0xff);
        a_[y] -= 1;
        write<1>(a_[y], v >> 8);
    }
    prefetch();
}

} // namespace detail
} // namespace m68k
