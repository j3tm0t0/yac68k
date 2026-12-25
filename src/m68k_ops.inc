// MC68000 instruction handlers (included from m68k_core.inc)
//
// When an instruction starts, pc_ is its address, ird_ the opcode and irc_ the word at pc_ + 2.
// The cycles are 4 per bus access plus the internal cycles added with idle().

namespace m68k {
namespace detail {

#define MODE ((op >> 3) & 7)
#define REG (op & 7)
#define REG9 ((op >> 9) & 7)

static inline bool isRegOrImm(int mode, int reg) { return mode <= 1 || (mode == 7 && reg == 4); }

// ---------------------------------------------------------------- arithmetic and logic

template <int MODEL> template <int S, int OP> void Core<MODEL>::opArithEaDn(uint16_t op) {
    int mode = MODE, reg = REG, dn = REG9;
    uint32_t addr = 0;
    uint32_t s = readOperand<S>(mode, reg, addr);
    uint32_t d = d_[dn] & Mask<S>::v;
    uint32_t r = 0;
    switch (OP) {
    case OP_ADD: r = add<S>(s, d, 0, false); break;
    case OP_SUB: r = sub<S>(s, d, 0, false); break;
    case OP_AND: r = logic<S>(d & s); break;
    case OP_OR: r = logic<S>(d | s); break;
    case OP_CMP: cmp<S>(s, d); break;
    }
    prefetch();
    // 68000: 8 cycles for a long word from a register or immediate (Table 8-4); 68010: 6 in every mode (Table 9-6)
    if (S == 4) idle(OP == OP_CMP || MODEL >= 1 ? 2 : (isRegOrImm(mode, reg) ? 4 : 2));
    if (OP != OP_CMP) setD<S>(dn, r);
}

template <int MODEL> template <int S, int OP> void Core<MODEL>::opArithDnEa(uint16_t op) {
    int mode = MODE, reg = REG, dn = REG9;
    uint32_t s = d_[dn] & Mask<S>::v;
    if (mode == 0) { // EOR Dn,Dn
        uint32_t r = logic<S>(d_[reg] ^ s);
        prefetch();
        if (S == 4) idle(MODEL >= 1 ? 2 : 4); // 68010: Table 9-6
        setD<S>(reg, r);
        return;
    }
    uint32_t addr = ea<S>(mode, reg);
    uint32_t d = read<S>(addr);
    uint32_t r = 0;
    switch (OP) {
    case OP_ADD: r = add<S>(s, d, 0, false); break;
    case OP_SUB: r = sub<S>(s, d, 0, false); break;
    case OP_AND: r = logic<S>(d & s); break;
    case OP_OR: r = logic<S>(d | s); break;
    case OP_EOR: r = logic<S>(d ^ s); break;
    }
    prefetch();
    writeBack<S>(addr, r);
}

template <int MODEL> template <int S, bool SUB> void Core<MODEL>::opAddxSubx(uint16_t op) {
    int rx = REG9, ry = REG;
    if (!(op & 8)) {
        uint32_t r = SUB ? sub<S>(d_[ry], d_[rx], flagX_, true) : add<S>(d_[ry], d_[rx], flagX_, true);
        prefetch();
        if (S == 4) idle(MODEL >= 1 ? 2 : 4); // 68010: Table 9-17
        setD<S>(rx, r);
        return;
    }
    idle(2);
    setFaultPc(pc_ + 4);
    uint32_t s, d;
    if (S == 4) {
        // long -(An): the 68000 and 68010 read the low word, then the high word, decrementing by 2 bytes each time
        // (the 68020 reads the long at once: readPredecLong())
        s = readPredecLong(ry);
        d = readPredecLong(rx);
    } else {
        remember040(ry);
        a_[ry] -= (S == 1 && ry == 7) ? 2 : S;
        s = read<S>(a_[ry]);
        remember040(rx);
        a_[rx] -= (S == 1 && rx == 7) ? 2 : S;
        d = read<S>(a_[rx]);
    }
    uint32_t r = SUB ? sub<S>(s, d, flagX_, true) : add<S>(s, d, flagX_, true);
    if (S == 4 && MODEL < 2) {
        // Low word, prefetch, high word (the 68020 writes the long in ascending order, below)
        write<2>(a_[rx] + 2, r & 0xffff);
        prefetch();
        write<2>(a_[rx], r >> 16);
        return;
    }
    prefetch();
    write<S>(a_[rx], r);
}

template <int MODEL> template <int S, bool SUB> void Core<MODEL>::opAdda(uint16_t op) {
    int mode = MODE, reg = REG, an = REG9;
    uint32_t addr = 0;
    uint32_t s = readOperand<S>(mode, reg, addr);
    if (S == 2) s = sext16(s);
    a_[an] = SUB ? a_[an] - s : a_[an] + s;
    prefetch();
    idle(S == 2 ? 4 : (isRegOrImm(mode, reg) && MODEL == 0 ? 4 : 2)); // 68010: a long word 6 in every mode (9-6)
}

template <int MODEL> template <int S> void Core<MODEL>::opCmpa(uint16_t op) {
    int mode = MODE, reg = REG, an = REG9;
    uint32_t addr = 0;
    uint32_t s = readOperand<S>(mode, reg, addr);
    if (S == 2) s = sext16(s);
    cmp<4>(s, a_[an]);
    prefetch();
    idle(2);
}

template <int MODEL> template <int S> void Core<MODEL>::opCmpm(uint16_t op) {
    int ax = REG9, ay = REG;
    setFaultPc(pc_ + 4);
    // On an address error on the source, Ay has advanced by 2 (even for long); on the destination, Ay has advanced by
    // the full size. Ax is not advanced in either case
    uint32_t as = a_[ay];
    noteCycle(CYCLE_DATA);
    if (S != 1 && oddFault(as)) {
        a_[ay] += 2;
        addressError(as, false, false);
    }
    uint32_t s = read<S>(ea<S>(3, ay));
    if (S != 1 && oddFault(a_[ax])) addressError(a_[ax], false, false);
    uint32_t d = read<S>(ea<S>(3, ax));
    cmp<S>(s, d);
    prefetch();
}

template <int MODEL> template <int S, int OP> void Core<MODEL>::opImm(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t imm = readImm<S>();
    uint32_t d, addr = 0;
    if (mode == 0)
        d = d_[reg] & Mask<S>::v;
    else {
        addr = ea<S>(mode, reg);
        // CMPI with a PC-relative destination (68020): program space
        d = read<S>(addr, MODEL >= 2 && OP == IMM_CMPI && mode == 7 && reg >= 2);
    }
    uint32_t r = 0;
    switch (OP) {
    case IMM_ORI: r = logic<S>(d | imm); break;
    case IMM_ANDI: r = logic<S>(d & imm); break;
    case IMM_SUBI: r = sub<S>(imm, d, 0, false); break;
    case IMM_ADDI: r = add<S>(imm, d, 0, false); break;
    case IMM_EORI: r = logic<S>(d ^ imm); break;
    case IMM_CMPI: cmp<S>(imm, d); break;
    }
    prefetch();
    if (mode == 0) {
        if (S == 4) idle((OP == IMM_CMPI ? 2 : 4) - (MODEL >= 1 ? 2 : 0)); // 68010: 2 fewer (Table 9-8)
        if (OP != IMM_CMPI) setD<S>(reg, r);
    } else if (OP != IMM_CMPI) {
        writeBack<S>(addr, r);
    }
}

template <int MODEL> template <int OP> void Core<MODEL>::opImmSr(uint16_t op) {
    bool toSr = (op & 0x40) != 0;
    if (toSr && !sflag_) {
        privilegeViolation();
        return;
    }
    uint16_t imm = readExt();
    uint16_t v = getSR();
    switch (OP) {
    case IMM_ORI: v |= imm; break;
    case IMM_ANDI: v &= imm; break;
    case IMM_EORI: v ^= imm; break;
    }
    if (toSr)
        setSR(v);
    else
        setCCR((uint8_t)v);
    idle(8);
    if (MODEL >= 2 && toSr)
        refetch(); // 68020: the pipe is refilled after ANDI, EORI, ORI to SR (UM 2-3)
    // 68010: 16(2/0), without the refetch of the 68000's 20(3/0) (Table 9-18). A choice the manuals leave open: the
    // next opcode was read by readExt() before SR changed (with the old FC), only the word after it with the new one;
    // the other order that gives 16(2/0), SR first and both words with the new FC, is as possible
    else if (MODEL >= 1)
        prefetch();
    else
        refetch();
}

// ADDQ and SUBQ are separate functions rather than one with a bool template parameter (a compiler, Apple clang 15,
// miscompiled the combined form)
template <int MODEL> template <int S> void Core<MODEL>::opAddq(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t q = REG9;
    if (q == 0) q = 8;
    if (mode == 1) {
        a_[reg] = a_[reg] + q;
        prefetch();
        // 68000: .w and .l both take 8 cycles, as in SingleStepTests/m68000 (the manual gives 4 for .w). 68010: 4 for
        // .w (Table 9-8)
        idle(S == 2 && MODEL >= 1 ? 0 : 4);
        return;
    }
    if (mode == 0) {
        uint32_t r = add<S>(q, d_[reg], 0, false);
        prefetch();
        if (S == 4) idle(4);
        setD<S>(reg, r);
        return;
    }
    uint32_t addr = ea<S>(mode, reg);
    uint32_t d = read<S>(addr);
    uint32_t r = add<S>(q, d, 0, false);
    prefetch();
    writeBack<S>(addr, r);
}

template <int MODEL> template <int S> void Core<MODEL>::opSubq(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t q = REG9;
    if (q == 0) q = 8;
    if (mode == 1) {
        a_[reg] = a_[reg] - q;
        prefetch();
        // 68000: .w and .l both take 8 cycles, as in the manual and SingleStepTests/m68000. 68010: 4 for .w (Table 9-8)
        idle(S == 2 && MODEL >= 1 ? 0 : 4);
        return;
    }
    if (mode == 0) {
        uint32_t r = sub<S>(q, d_[reg], 0, false);
        prefetch();
        if (S == 4) idle(4);
        setD<S>(reg, r);
        return;
    }
    uint32_t addr = ea<S>(mode, reg);
    uint32_t d = read<S>(addr);
    uint32_t r = sub<S>(q, d, 0, false);
    prefetch();
    writeBack<S>(addr, r);
}

// ---------------------------------------------------------------- moves

// Address error on a MOVE.L write. The flags are only partly set (matched with SingleStepTests/m68000):
// - Register or immediate source: (An) and (An)+ leave the flags unchanged. (d16, An) and (d8, An, Xn) set N and Z from
//   the high word and leave V and C unchanged. The other modes set them as usual
// - Memory source: (An) and (An)+ (and an absolute long write done before the extension words are refilled) set N and Z
//   from the last word read, the other modes from the first word read (the high word), and clear V and C
// 68010: no fault while RTE continues the instruction: a word done by the handler (RR set) or run again at the
// frame's fault address (checked by the gate); the write goes on word by word
template <int MODEL>
void Core<MODEL>::moveLongWriteFault(uint32_t addr, uint32_t v, int smode, int sreg, int dmode, bool absLongMem) {
    if (replaying()) return; // the gate checks the address it puts in
    if (!isRegOrImm(smode, sreg)) {
        bool last = absLongMem || dmode == 2 || dmode == 3; // reads the high word first, then the low word
        setNZ<2>(last ? v & 0xffff : v >> 16);
        flagV_ = flagC_ = 0;
    } else if (dmode == 5 || dmode == 6) {
        flagN_ = v >> 31;
        flagZ_ = (v >> 16) == 0;
    } else if (dmode != 2 && dmode != 3) {
        setNZ<4>(v);
        flagV_ = flagC_ = 0;
    }
    noteCycle(0, (uint16_t)(dmode == 4 ? v : v >> 16)); // the word written first
    addressError(addr, true, false);
}

template <int MODEL> template <int S> void Core<MODEL>::opMove(uint16_t op) {
    int smode = MODE, sreg = REG;
    int dmode = (op >> 6) & 7, dreg = REG9;
    uint32_t addr = 0;
    uint32_t v = readOperand<S>(smode, sreg, addr);
    if (dmode == 0) {
        setNZ<S>(v);
        flagV_ = flagC_ = 0;
        prefetch();
        setD<S>(dreg, v);
        return;
    }
    // PC stacked by an address error on the write: pc_ + 4 for (An) and (An)+, else pc_ + 2
    if (dmode == 2 || dmode == 3)
        setFaultPc(pc_ + 4);
    else
        faultPcSet_ = false;
    if (dmode == 7 && dreg == 1 && !isRegOrImm(smode, sreg)) {
        // Memory source and absolute long destination: write with the low word still in IRC, then refill
        uint32_t hi = readExt();
        useWord(pc_ + 2);
        uint32_t daddr = (hi << 16) | irc_;
        if (S == 4 && oddFault(daddr)) moveLongWriteFault(daddr, v, smode, sreg, dmode, true);
        setNZ<S>(v);
        flagV_ = flagC_ = 0;
        write<S>(daddr, v);
        readExt();
        prefetch();
        return;
    }
    if (dmode == 3) {
        // (An)+: advance An after the write
        if (S == 4 && oddFault(a_[dreg])) moveLongWriteFault(a_[dreg], v, smode, sreg, dmode, false);
        setNZ<S>(v);
        flagV_ = flagC_ = 0;
        write<S>(a_[dreg], v);
        a_[dreg] += (S == 1 && dreg == 7) ? 2 : S;
        prefetch();
        return;
    }
    if (dmode == 4 && S == 4) {
        // long -(An): checked after the prefetch at the low word's address (An - 2). On an address error An is
        // unchanged
        setNZ<S>(v);
        flagV_ = flagC_ = 0;
        if (MODEL >= 1 && smode <= 1) idle(2); // 68010: MOVE.L Rn,-(An) is 14(1/2) (Table 9-4)
        prefetch();
        if (oddFault(a_[dreg])) moveLongWriteFault(a_[dreg] - 2, v, smode, sreg, dmode, false);
        a_[dreg] -= 4;
        writeLongLowFirst<4>(a_[dreg], v);
        return;
    }
    uint32_t daddr = ea<S>(dmode, dreg, 0);
    if (dmode != 2) faultPcSet_ = false;
    if (S == 4 && oddFault(daddr)) moveLongWriteFault(daddr, v, smode, sreg, dmode, false);
    setNZ<S>(v);
    flagV_ = flagC_ = 0;
    if (dmode == 4) {
        prefetch();
        // byte / word -(An): the IR stacked by a group 0 exception (and the high part of the status word) is the
        // prefetched next instruction
        curOp_ = ird_;
        write<S>(daddr, v);
    } else {
        write<S>(daddr, v);
        prefetch();
    }
}

template <int MODEL> template <int S> void Core<MODEL>::opMovea(uint16_t op) {
    int smode = MODE, sreg = REG;
    uint32_t addr = 0;
    uint32_t v = readOperand<S>(smode, sreg, addr);
    if (S == 2) v = sext16(v);
    a_[REG9] = v;
    prefetch();
}

template <int MODEL> void Core<MODEL>::opMoveq(uint16_t op) {
    uint32_t v = sext8(op);
    d_[REG9] = v;
    setNZ<4>(v);
    flagV_ = flagC_ = 0;
    prefetch();
}

template <int MODEL> template <int S, int OP> void Core<MODEL>::opUnary(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t d = 0, addr = 0;
    if (mode == 0) {
        d = d_[reg];
    } else {
        addr = ea<S>(mode, reg);
        // The 68010 (UM Table 9-10) and the 68020 (PRM, CLR: only the MC68000 and MC68008 read first): CLR does not
        // read. 68010: 2 more for (d8,An,Xn) (the 68020's time comes from its tables, src/m68020_timing.inc)
        if (OP == UN_CLR && MODEL >= 1) {
            if (mode == 6) idle(2);
            noteCycle(0);
            if (S != 1 && oddFault(addr)) addressError(S == 4 ? addr + 2 : addr, true, false); // the first word written
        } else {
            d = read<S>(addr);
        }
    }
    uint32_t r = 0;
    switch (OP) {
    case UN_NEGX: r = sub<S>(d, 0, flagX_, true); break;
    case UN_CLR:
        r = 0;
        flagN_ = flagV_ = flagC_ = 0;
        flagZ_ = 1;
        break;
    case UN_NEG: r = sub<S>(d, 0, 0, false); break;
    case UN_NOT: r = logic<S>(~d); break;
    }
    prefetch();
    if (mode == 0) {
        if (S == 4) idle(2);
        setD<S>(reg, r);
    } else {
        writeBack<S>(addr, r);
    }
}

template <int MODEL> template <int S> void Core<MODEL>::opTst(uint16_t op) {
    uint32_t addr = 0;
    uint32_t v = readOperand<S>(MODE, REG, addr);
    logic<S>(v);
    prefetch();
}

template <int MODEL> void Core<MODEL>::opTas(uint16_t op) {
    int mode = MODE, reg = REG;
    if (mode == 0) {
        logic<1>(d_[reg]);
        d_[reg] |= 0x80;
        prefetch();
        return;
    }
    uint32_t addr = ea<1>(mode, reg);
    if (MODEL >= 1) idle(noFetchIdle(mode)); // 68010: 14(2/1) and the "no fetch" address calculation (Table 9-9)
    if (MODEL == 1) cycleKind_ = CYCLE_DATA | CYCLE_RMW | CYCLE_BYTE;
    uint32_t a = addr;
    uint16_t g;
    uint8_t v;
    if (FAULT020 && lockBegin020(a, v)) { // completed before a bus error after it (src/m68020_fault.inc)
        logic<1>(v);
        prefetch();
        return;
    }
    if (MODEL == 1 && replaying() && gateRead(a, g, false)) {
        v = (uint8_t)g;
    } else {
        if (MODEL < 2) cycles_ += 4; // the 68020 counts it in tasWaits()
        if (MODEL >= 4) a = tasTranslate040(addr); // src/m68040_fault.inc
        if (MODEL >= 2) lockBus(true); // 68020: a read-modify-write cycle with RMC (UM 5-39, Figure 5-30)
        if (MODEL == 3) {
            xlatCi_ = false;
            a = translate(a, fcData(), false, true); // 68030: one translation for both cycles
        }
        if (MODEL == 4) tasLine040(a); // src/m68040_cache.inc
        if (MODEL >= 2) tasWaits(a, false);
        if (MODEL == 3 && dataCacheOn()) v = dcTasRead(addr, a, fcData()); // src/m68030_cache.inc
        else v = bus_->tasRead(a & busMask(), fcData());
        noteRead(v);
    }
    logic<1>(v);
    idle(2);
    if (MODEL == 1) {
        cycleKind_ = CYCLE_RMW | CYCLE_BYTE;
        cycleValue_ = (uint16_t)(v | 0x80);
    }
    // The write goes where the read went (after RTE: the frame's fault address, if the handler changed it)
    if (FAULT020) lockWrite020(v | 0x80);
    if (!(MODEL == 1 && replaying() && gateWrite(a, false))) {
        if (MODEL < 2) cycles_ += 4;
        if (MODEL >= 2) tasWaits(a, true);
        if (MODEL == 3 && dataCacheOn()) dcTas(addr, (uint8_t)(v | 0x80), fcData()); // src/m68030_cache.inc
        if (MODEL >= 4)
            tasWrite040(addr, a, v | 0x80);
        else
            bus_->tasWrite(a & busMask(), v | 0x80, fcData());
        noteWrite();
    }
    if (MODEL >= 2) lockBus(false);
    if (FAULT020) lockEnd020(v);
    prefetch();
}

template <int MODEL> void Core<MODEL>::opScc(uint16_t op) {
    int mode = MODE, reg = REG;
    bool t = cond((op >> 8) & 15);
    uint32_t v = t ? 0xff : 0;
    if (mode == 0) {
        prefetch();
        if (t && MODEL == 0) idle(2); // 68010: 4 cycles also when true (Table 9-9)
        setD<1>(reg, v);
        return;
    }
    uint32_t addr = ea<1>(mode, reg);
    if (MODEL >= 1) // 68010: no read, 8(1/1) and the "no fetch" address calculation (Table 9-9)
        idle(noFetchIdle(mode));
    else
        read<1>(addr);
    prefetch();
    write<1>(addr, v);
}

template <int MODEL> void Core<MODEL>::opSwap(uint16_t op) {
    uint32_t v = d_[REG];
    v = (v >> 16) | (v << 16);
    d_[REG] = v;
    logic<4>(v);
    prefetch();
}

template <int MODEL> template <int S> void Core<MODEL>::opExt(uint16_t op) {
    int reg = REG;
    if (S == 2) {
        uint32_t v = sext8(d_[reg]) & 0xffff;
        setD<2>(reg, v);
        logic<2>(v);
    } else {
        uint32_t v = sext16(d_[reg]);
        d_[reg] = v;
        logic<4>(v);
    }
    prefetch();
}

template <int MODEL> void Core<MODEL>::opExg(uint16_t op) {
    int rx = REG9, ry = REG;
    uint32_t t;
    switch ((op >> 3) & 0x1f) {
    case 0x08: // Dx,Dy
        t = d_[rx];
        d_[rx] = d_[ry];
        d_[ry] = t;
        break;
    case 0x09: // Ax,Ay
        t = a_[rx];
        a_[rx] = a_[ry];
        a_[ry] = t;
        break;
    default: // 0x11: Dx,Ay (the decode table makes only these 3 into EXG)
        t = d_[rx];
        d_[rx] = a_[ry];
        a_[ry] = t;
        break;
    }
    prefetch();
    idle(2);
}

template <int MODEL> void Core<MODEL>::opMoveFromSr(uint16_t op) {
    if (MODEL >= 1) {
        // 68010: privileged (PRM 6-17), and no read before the write
        if (!sflag_) {
            privilegeViolation();
            return;
        }
        moveFromStatus(op, getSR());
        return;
    }
    int mode = MODE, reg = REG;
    uint16_t v = getSR();
    if (mode == 0) {
        prefetch();
        idle(2);
        setD<2>(reg, v);
        return;
    }
    uint32_t addr = ea<2>(mode, reg);
    read<2>(addr);
    prefetch();
    write<2>(addr, v);
}

// 68010: MOVE from CCR (PRM 4-121), not privileged; the CCR zero-extended to a word
template <int MODEL> void Core<MODEL>::opMoveFromCcr(uint16_t op) { moveFromStatus(op, (uint16_t)(getSR() & 0x1f)); }

// 68010: MOVE from SR and MOVE from CCR. The operand is written without being read first, and the cycles are those of
// UM Table 9-18 with the "no fetch" column of Table 9-1: 4(1/0) to Dn, 8(1/1) plus the address calculation to memory.
// The manual does not say where in the instruction the internal cycles fall: here, before the prefetch and the write
template <int MODEL> void Core<MODEL>::moveFromStatus(uint16_t op, uint16_t v) {
    int mode = MODE, reg = REG;
    if (mode == 0) {
        prefetch();
        setD<2>(reg, v);
        return;
    }
    // The "no fetch" address calculation of Table 9-1 (noFetchIdle): (An) 2, (An)+ 4, -(An) 2 + 2, (d16,An) 0,
    // (d8,An,Xn) 2 + 2, (xxx).W and (xxx).L 0 internal cycles. Table 9-1 prints 4(0/0) for (d16,An); the extension
    // word makes it 4(1/0), as in the long column
    uint32_t addr = ea<2>(mode, reg);
    idle(noFetchIdle(mode));
    prefetch();
    write<2>(addr, v);
}

template <int MODEL> void Core<MODEL>::opMoveToCcr(uint16_t op) {
    uint32_t addr = 0;
    uint32_t v = readOperand<2>(MODE, REG, addr);
    setCCR((uint8_t)v);
    idle(4);
    refetch();
}

template <int MODEL> void Core<MODEL>::opMoveToSr(uint16_t op) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    uint32_t addr = 0;
    uint32_t v = readOperand<2>(MODE, REG, addr);
    setSR((uint16_t)v);
    idle(4);
    refetch();
}

template <int MODEL> void Core<MODEL>::opMoveUsp(uint16_t op) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    if (op & 8)
        a_[REG] = inactiveSp_;
    else
        inactiveSp_ = a_[REG];
    prefetch();
    if (MODEL >= 1) idle(2); // 68010: 6 (Table 9-18)
}

// 68010: MOVEC (PRM 6-22). $4E7A: control register to Rn, $4E7B: Rn to control register. The control registers of the
// 68010 are SFC ($000), DFC ($001), USP ($800) and VBR ($801); SFC and DFC keep the low 3 bits. Another code takes the
// illegal instruction exception, with the address of the MOVEC stacked. Cycles (UM Table 9-18): 10(2/0) to Rn,
// 12(2/0) to the control register: the extension word and the prefetch, and 2 or 4 internal cycles.
// The manuals do not say whether the privilege or the control register code is checked first, nor which bus cycles
// come before the illegal instruction exception: here the privilege first, and the code is taken from IRC, so the
// exception comes before any bus cycle
template <int MODEL> void Core<MODEL>::opMovec(uint16_t op) {
    if (MODEL == 6) return movec060(op); // the code before the privilege (src/m68060_ops.inc)
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    useIrc();
    if (MODEL == 4) return movec040(op); // src/m68040_ops.inc
    uint16_t ext = irc_;
    int code = ext & 0xfff;
    // The 68020 adds CACR ($002), CAAR ($802), MSP ($803) and ISP ($804)
    const bool known = code == 0x000 || code == 0x001 || code == 0x800 || code == 0x801 ||
                       (MODEL >= 2 && (code == 0x002 || (code >= 0x802 && code <= 0x804)));
    if (!known) {
        noTrace_ = true;
        illegal(op);
        return;
    }
    if (MODEL == 3) t020_.var = code <= 0x002; // the timing's case: SFC, DFC, CACR (src/m68030_timing.inc)
    uint32_t& rn = (ext & 0x8000) ? a_[(ext >> 12) & 7] : d_[(ext >> 12) & 7];
    readExt();
    if (op & 1) { // Rn to the control register
        uint32_t v = rn;
        switch (code) {
        case 0x000: sfc_ = v & 7; break;
        case 0x001: dfc_ = v & 7; break;
        case 0x800: inactiveSp_ = v; break; // in supervisor mode, the USP is the inactive stack pointer
        case 0x801: vbr_ = v; break;
        case 0x002: writeCacr(v); break;
        case 0x802: caar_ = v; break;
        case 0x803: (mflag_ ? a_[7] : otherSsp_) = v; break; // in supervisor mode, M selects the active one
        default: (mflag_ ? otherSsp_ : a_[7]) = v; break;    // ISP
        }
        idle(4);
    } else {
        switch (code) {
        case 0x000: rn = sfc_; break;
        case 0x001: rn = dfc_; break;
        case 0x800: rn = inactiveSp_; break;
        case 0x801: rn = vbr_; break;
        case 0x002: rn = cacr_; break;
        case 0x802: rn = caar_; break;
        case 0x803: rn = mflag_ ? a_[7] : otherSsp_; break;
        default: rn = mflag_ ? otherSsp_ : a_[7]; break; // ISP
        }
        idle(2);
    }
    prefetch();
}

// One bus cycle of MOVES in the address space fc (SFC or DFC). Never through the fast pages, which belong to the
// ordinary data and program spaces. CPU space (fc 7) goes to Bus::cpuSpaceRead / cpuSpaceWrite
template <int MODEL> uint16_t Core<MODEL>::movesRead(uint32_t addr, int size, int fc) {
    cycleKind_ = CYCLE_DATA | (size == 1 ? CYCLE_BYTE : 0);
    uint16_t r;
    if (replaying() && gateRead(addr, r, size != 1)) return r;
    plainCycle(false);
    addr &= busMask(); // 24 bits on the 68010 and 68EC020, 32 on the 68020
    if (fc == 7) {
        uint32_t v = 0;
        if (!bus_->cpuSpaceRead(addr, size, v)) busError(addr, false, 7);
        r = (uint16_t)(size == 1 ? v & 0xff : v);
    } else {
        r = size == 1 ? bus_->read8(addr, fc) : bus_->read16(addr, fc);
    }
    noteRead(r);
    return r;
}

template <int MODEL> void Core<MODEL>::movesWrite(uint32_t addr, int size, uint16_t v, int fc) {
    cycleKind_ = size == 1 ? CYCLE_BYTE : 0;
    cycleValue_ = v;
    if (replaying() && gateWrite(addr, size != 1)) return;
    plainCycle(true);
    addr &= busMask(); // 24 bits on the 68010 and 68EC020, 32 on the 68020
    if (fc == 7) {
        if (!bus_->cpuSpaceWrite(addr, size, size == 1 ? (v & 0xffu) : v)) busError(addr, true, 7);
    } else if (size == 1) {
        bus_->write8(addr, (uint8_t)v, fc);
    } else {
        bus_->write16(addr, v, fc);
    }
    noteWrite();
}

// MOVES on the 68020: the operand in one piece through the 68020 bus cycles (split by the port width, ascending, no
// address error at an odd address), never through a fast page. CPU space (fc 7): one call of Bus::cpuSpaceRead /
// cpuSpaceWrite with the size of the operand (1, 2 or 4)
template <int MODEL> template <int S> void Core<MODEL>::moves020(uint32_t addr, uint16_t ext, bool toMem, int fc) {
    const int r = (ext >> 12) & 7;
    const uint32_t a = addr; // (the bus masks it)
    const uint32_t mask = S == 1 ? 0xff : S == 2 ? 0xffff : 0xffffffff;
    // 68040 (src/m68040_ops.inc): the program spaces become the data spaces, and no function code is a CPU space access
    if (MODEL >= 4 && (fc == FC_USER_PROG || fc == FC_SUPER_PROG)) fc--; // the 68060 too (UM60 4-20)
    const bool cpuSpace = MODEL < 4 && fc == 7;
    if (toMem) {
        const uint32_t v = ((ext & 0x8000) ? a_[r] : d_[r]) & mask;
        if (!cpuSpace) writeOp020<S, false>(a, v, fc); // src/m68020_fault.inc: a bus error is continued
        else cpuWrite020(a, S, v);
        return;
    }
    const uint32_t v = !cpuSpace ? readOp020<S, false>(a, fc) : cpuRead020(a, S);
    if (ext & 0x8000) a_[r] = S == 1 ? sext8(v) : S == 2 ? sext16(v) : v; // An: sign-extended
    else setD<S>(r, v);
}

// MOVES Rn,<ea> / <ea>,Rn (PRM 6-24): the operand in the address space of DFC (writes) or SFC (reads). Cycles from UM
// Table 9-16: its totals less 4 per bus cycle (and the 2 that ea() adds for -(An) and (d8,An,Xn)) are internal
// cycles, placed after the address calculation and before the check for an odd address and the operand access (the
// manuals do not say where). Wait states added by the Bus (addCycles()) come on top, as for any instruction. A long
// word takes the order of MOVE.L: high word first, but low word first for a write to -(An). The register is read after
// the address calculation, so MOVES An,(An)+ / -(An) stores the changed An, as PRM 6-26 says of the MC68010
template <int MODEL> template <int S> void Core<MODEL>::opMoves(uint16_t op) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    static const int8_t kIdle[7] = {6, 8, 6, 4, 6, 4, 4}; // (An) (An)+ -(An) (d16,An) (d8,An,Xn) .W .L; any size
    const uint16_t ext = irc_; // the bits 10-0, zero in the manual, are not checked
    readExt();
    const int mode = MODE, reg = REG, r = (ext >> 12) & 7;
    const bool toMem = (ext & 0x0800) != 0;
    if (MODEL >= 2) t020_.var = toMem; // the timing's case (src/m68020_timing.inc)
    if (MODEL == 4 && !toMem && (ext & 0x8000)) t020_.var = 2; // to An
    const int fc = toMem ? dfc_ : sfc_;
    uint32_t addr = ea<S>(mode, reg);
    idle(kIdle[mode == 7 ? 5 + reg : mode - 2]);
    if (MODEL >= 2) {
        moves020<S>(addr, ext, toMem, fc);
        prefetch();
        return;
    }
    if (S != 1 && (addr & 1)) {
        const bool lowFirst = S == 4 && toMem && mode == 4;
        const uint32_t v = (ext & 0x8000) ? a_[r] : d_[r];
        cycleKind_ = toMem ? 0 : CYCLE_DATA;
        cycleValue_ = (uint16_t)(S == 4 && !lowFirst ? v >> 16 : v); // the word that would be written first
        idle(4);
        group0(3, lowFirst ? addr + 2 : addr, toMem, fc);
    }
    if (toMem) {
        const uint32_t v = (ext & 0x8000) ? a_[r] : d_[r];
        if (S == 1) {
            movesWrite(addr, 1, (uint16_t)(v & 0xff), fc);
        } else if (S == 2) {
            movesWrite(addr, 2, (uint16_t)v, fc);
        } else if (mode == 4) {
            movesWrite(addr + 2, 2, (uint16_t)v, fc);
            movesWrite(addr, 2, (uint16_t)(v >> 16), fc);
        } else {
            movesWrite(addr, 2, (uint16_t)(v >> 16), fc);
            movesWrite(addr + 2, 2, (uint16_t)v, fc);
        }
    } else {
        uint32_t v = movesRead(addr, S == 1 ? 1 : 2, fc);
        if (S == 4) v = (v << 16) | movesRead(addr + 2, 2, fc);
        if (ext & 0x8000) a_[r] = S == 1 ? sext8(v) : S == 2 ? sext16(v) : v; // An: sign-extended
        else setD<S>(r, v);
    }
    prefetch();
}

template <int MODEL> template <int S> void Core<MODEL>::opMovemToMem(uint16_t op) {
    int mode = MODE, reg = REG;
    uint16_t mask = readExt();
    if (MODEL >= 2) t020_.n = MODEL == 4 ? mask : (uint16_t)popcount16(mask); // the timing's n
    setFaultPc(pc_ + 4);
    if (mode == 4) {
        uint32_t addr = MODEL == 4 ? movemEa040<S>(mode, reg) : a_[reg];
        for (int i = 0; i < 16; i++) {
            if (!(mask & (1 << i))) continue;
            int r = 15 - i;
            uint32_t v = r < 8 ? d_[r] : a_[r - 8];
            if (MODEL >= 2 && r == reg + 8) v = a_[reg] - S; // 68020: An in the list is stored as An - size (PRM 4-128)
            addr -= S;
            if (MODEL == 4)
                writeRestart<S>(addr, v); // src/m68040_fault.inc
            else if (S == 4)
                writeLongLowFirst<4>(addr, v);
            else
                write<2>(addr, v);
        }
        a_[reg] = addr;
    } else {
        uint32_t addr = MODEL == 4 ? movemEa040<S>(mode, reg) : ea<S>(mode, reg);
        setFaultPc(pc_ + 4);
        for (int r = 0; r < 16; r++) {
            if (!(mask & (1 << r))) continue;
            uint32_t v = r < 8 ? d_[r] : a_[r - 8];
            writeRestart<S>(addr, v);
            addr += S;
        }
    }
    prefetch();
}

template <int MODEL> template <int S> void Core<MODEL>::opMovemToReg(uint16_t op) {
    int mode = MODE, reg = REG;
    uint16_t mask = readExt();
    if (MODEL >= 2) t020_.n = MODEL == 4 ? mask : (uint16_t)popcount16(mask);
    uint32_t addr = MODEL == 4 ? movemEa040<S>(mode, reg) : (mode == 3) ? a_[reg] : ea<S>(mode, reg);
    setFaultPc(pc_ + 4);
    const bool pcRel = mode == 7 && (reg == 2 || reg == 3);
    // 68010 and 68020: after RTE of a bus or address error, the registers loaded before it are skipped. A fault keeps
    // those it has loaded, and the log only the words (68020: the operand) of the transfer it is in
    int skip = 0;
    if (MODEL >= 1) {
        if (movemResume_) {
            movemResume_ = false;
            addr = movemBase_;
            skip = movemSkip_;
        }
        movemBase_ = addr;
        movemDone_ = 0;
        movemA7_ = false;
        movemFirst_ = movemReg_ = (uint8_t)readNo();
        istate_ |= IS_MOVEM;
    }
    for (int r = 0; r < 16; r++) {
        if (!(mask & (1 << r))) continue;
        if (MODEL >= 1) {
            if (skip) { // loaded before the fault: its cycles were completed (and count for a fault after them)
                skip--;
                for (int w = 0; w < (MODEL >= 2 ? 1 : S / 2); w++) {
                    replayLeft_ = (uint8_t)(replayLeft_ - (replayLeft_ != 0)); // (a changed frame: never below 0)
                    if (MODEL >= 2)
                        noteRead020(0);
                    else
                        noteRead(0);
                }
                if (r == 15) movemA7_ = true;
                movemDone_++;
                addr += S;
                continue;
            }
            movemReg_ = (uint8_t)readNo();
        }
        // The value of An seen on a bus error. On an address error for an odd An (on the first transfer) it is
        // unchanged
        if (mode == 3 && !oddFault(addr)) a_[reg] = addr + 2;
        uint32_t v = read<S>(addr, pcRel);
        if (S == 2) v = sext16(v);
        if (r < 8)
            d_[r] = v;
        else
            a_[r - 8] = v;
        addr += S;
        if (MODEL >= 1) {
            movemDone_++;
            if (r == 15) movemA7_ = true;
        }
    }
    if (MODEL == 1) movemReg_ = (uint8_t)readNo();
    if (MODEL < 2) read<2>(addr, pcRel); // the 68000 reads one word more; the 68020 reads only the registers
    if (mode == 3) a_[reg] = addr;
    prefetch();
}

template <int MODEL> template <int S> void Core<MODEL>::opMovep(uint16_t op) {
    int dx = REG9, ay = REG;
    uint32_t addr = a_[ay] + sext16(readExt());
    // 68010: the bytes from bits 15-8 of a word of the register (i even) are marked HB in a bus error frame. The
    // 68020 makes its own bus cycles (read<1>, write<1>)
    if (!(op & 0x80)) { // memory to register
        uint32_t v = 0;
        for (int i = 0; i < S; i++) {
            if (MODEL >= 2) {
                v = (v << 8) | read<1>(addr + 2 * i);
                continue;
            }
            if (MODEL == 1) cycleKind_ = CYCLE_DATA | CYCLE_BYTE | (i & 1 ? 0 : CYCLE_HB);
            v = (v << 8) | readByteRaw(addr + 2 * i, fcData());
        }
        setD<S>(dx, v);
    } else {
        uint32_t v = d_[dx];
        for (int i = 0; i < S; i++) {
            if (MODEL >= 2) {
                writeRestart<1>(addr + 2 * i, v >> (8 * (S - 1 - i)));
                continue;
            }
            if (MODEL == 1) cycleKind_ = CYCLE_BYTE | (i & 1 ? 0 : CYCLE_HB);
            writeByteRaw(addr + 2 * i, (uint8_t)(v >> (8 * (S - 1 - i))), fcData());
        }
    }
    prefetch();
}

// ---------------------------------------------------------------- program control

template <int MODEL> void Core<MODEL>::opBcc(uint16_t op) {
    int cc = (op >> 8) & 15;
    uint32_t disp = sext8(op);
    bool word = (op & 0xff) == 0;
    if (word) {
        useWord(pc_ + 2);
        disp = sext16(irc_);
    }
    if (MODEL >= 2 && (op & 0xff) == 0xff) { // 68020: a 32-bit displacement follows (PRM 4-25)
        bccLong(op);
        return;
    }
    uint32_t target = pc_ + 2 + disp;
    if (MODEL == 6) t020_.var = (int32_t)(target - pc_) <= 0; // backward, for the timing (src/m68060_timing.inc)
    if (cc == 1) { // BSR
        uint32_t ret = pc_ + (word ? 4 : 2);
        idle(2);
        remember040(7);
        push32(ret);
        setFaultPc(target); // if the target is odd, the stacked PC is the target
        jump(target);
        return;
    }
    if (MODEL >= 4 && (target & 1)) addressError(target, false, true); // also when not taken (src/m68040_core.inc)
    if (cond(cc)) {
        idle(2);
        jump(target);
        return;
    }
    idle(MODEL >= 1 ? 2 : 4); // 68010: not taken 6 (byte) and 10 (word) (Table 9-15)
    if (word) readExt();
    prefetch();
}

// ---------------------------------------------------------------- 68010 loop mode

// The clocks of a pass in loop mode, for the three ends. (An) and (An)+ take the same, -(An) 2 more (MOVE: as source
// or destination). CMP.W count expired: 16(3/0), not the printed 16(4/0), as in the An column (tests/m68010/
// timing_tables.h lists this and the other cells taken as misprints)
template <int MODEL> int Core<MODEL>::loopClocks(uint16_t op, int end) {
    struct Cells {
        uint8_t c[3];
    };
    static const Cells kMove[2][3] = {{{{10, 18, 16}}, {{14, 20, 18}}, {{16, 22, 20}}},  // 9-3: Rn, (An), -(An)
                                      {{{14, 20, 18}}, {{22, 28, 24}}, {{24, 30, 26}}}}; // 9-5
    const int hi = op >> 12, mode = (op >> 3) & 7, opmode = (op >> 6) & 7;
    const bool isLong = ((op >> 6) & 3) == 2, pre = mode == 4;
    Cells v;
    int add = pre ? 2 : 0;
    if (hi <= 3) { // MOVE (hi is not 0: not loopable)
        v = kMove[hi == 2][mode <= 1 ? 0 : pre ? 2 : 1];
        add = opmode == 4 ? 2 : 0;
    } else if (hi == 4) { // 9-11
        if ((op & 0x0f00) == 0x0800)
            v = {{18, 24, 22}}; // NBCD
        else if ((op & 0x0f00) == 0x0200)
            v = isLong ? Cells{{14, 22, 20}} : Cells{{10, 18, 16}}; // CLR
        else if ((op & 0x0f00) == 0x0a00)
            v = isLong ? Cells{{18, 24, 20}} : Cells{{12, 18, 16}}; // TST
        else
            v = isLong ? Cells{{24, 30, 28}} : Cells{{16, 22, 20}}; // NEG, NEGX, NOT
    } else if (hi == 14) {
        v = {{18, 24, 22}}; // 9-13
    } else if ((op & 0x0138) == 0x0108) { // 9-17
        add = 0;
        if (hi == 11)
            v = isLong ? Cells{{24, 30, 26}} : Cells{{14, 20, 18}}; // CMPM
        else if (hi == 12 || hi == 8)
            v = {{24, 30, 28}}; // ABCD, SBCD
        else
            v = isLong ? Cells{{32, 38, 36}} : Cells{{22, 28, 26}}; // ADDX, SUBX
    } else if (opmode == 3 || opmode == 7) { // 9-7, <ea>,An
        v = hi == 11 ? (opmode == 7 ? Cells{{18, 24, 20}} : Cells{{12, 18, 16}})
                     : (opmode == 7 ? Cells{{22, 28, 26}} : Cells{{18, 24, 22}});
    } else if (opmode >= 4) { // Dn,<M>
        v = opmode == 6 ? Cells{{24, 30, 28}} : Cells{{16, 22, 20}};
    } else if (opmode == 2) { // <ea>,Dn, long
        v = hi == 11 ? Cells{{18, 24, 20}} : hi == 9 ? Cells{{20, 26, 24}} : Cells{{22, 28, 26}};
    } else {
        v = hi == 11 ? Cells{{12, 18, 16}} : Cells{{16, 22, 20}};
    }
    return v.c[end] + add;
}

// DBcc in loop mode: no instruction words are read while the loop goes on, and a pass (the instruction and the DBcc)
// takes the clocks of the tables from loopStart_
template <int MODEL> void Core<MODEL>::opDbccLoop(uint16_t op) {
    const int reg = REG;
    const uint32_t loop = pc_ - 2; // a displacement of -4
    if (cond((op >> 8) & 15)) {
        loopActive_ = false;
        loopEnding_ = true;
        readExt();
        prefetch();
        loopEnding_ = false;
        loopIdle(1);
        return;
    }
    const uint16_t cnt = (uint16_t)(d_[reg] - 1);
    setD<2>(reg, cnt);
    if (cnt == 0xffff) { // the two words after the DBcc are read
        loopActive_ = false;
        loopEnding_ = true;
        setFaultPc(pc_ + 4);
        readExt();
        prefetch();
        loopEnding_ = false;
        loopIdle(2);
        return;
    }
    pc_ = loop;
    ird_ = loopOp_;
    irc_ = op;
    loopIdle(0);
    loopStart_ = cycles_;
}

// 68010: DBcc branching back to the instruction before it (displacement -4). The branch reads the instruction and the
// DBcc's first word again; if they are a loopable instruction and this DBcc, loop mode starts (UM A-2: "When the
// processor fetches the looped instruction the second time ..."), so the next pass already takes its clocks and reads
// no words. An instruction that changed the code before it was read is not looped. When traced, the trace exception
// after the DBcc ends loop mode
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::dbccBack(uint16_t op, uint32_t target) {
    jump(target);
    if (irc_ == op && loopable(ird_)) {
        loopActive_ = true;
        loopOp_ = ird_;
        loopStart_ = cycles_;
    }
}

template <int MODEL> void Core<MODEL>::opDbcc(uint16_t op) {
    if (MODEL == 1 && loopActive_) {
        opDbccLoop(op);
        return;
    }
    if (MODEL >= 4) return dbcc040(op); // src/m68040_ops.inc
    int reg = REG;
    if (cond((op >> 8) & 15)) {
        idle(MODEL >= 1 ? 2 : 4); // 68010: 10 (Table 9-15)
        readExt();
        prefetch();
        return;
    }
    useIrc();
    uint32_t target = pc_ + 2 + sext16(irc_);
    uint16_t cnt = (uint16_t)(d_[reg] - 1);
    if (cnt != 0xffff) {
        idle(2);
        setFaultPc(pc_ + 4);
        if (target & 1) jump(target); // an odd target gives an address error, and Dn is not decremented
        setD<2>(reg, cnt);
        if (MODEL == 1 && irc_ == 0xfffc) {
            dbccBack(op, target);
            return;
        }
        jump(target);
        return;
    }
    // When the count runs out, one word at the target is still read. If odd, an address error, with Dn not decremented
    // as when branching (SingleStepTests/m68000 has no such case). On a bus error on an even read, Dn has been
    // decremented. 68010: 16 (Table 9-15)
    idle(MODEL >= 1 ? 4 : 2);
    setFaultPc(pc_ + 4);
    noteCycle(0); // an instruction fetch
    // 68020 and 68030: the target is not taken, so an odd one is no address error (that comes only with a jump to it,
    // at the boundary); the word read is the one at the even address below it, as instruction words are (a choice)
    if (!FAULT020 && (target & 1)) addressError(target, false, true);
    setD<2>(reg, cnt);
    fetch(FAULT020 ? target & ~1u : target);
    readExt();
    prefetch();
}

template <int MODEL> void Core<MODEL>::opLea(uint16_t op) {
    a_[REG9] = ea<4>(MODE, REG, 2, 2);
    prefetch();
}

template <int MODEL> void Core<MODEL>::opPea(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t addr = ea<4>(mode, reg, 2, 2);
    if (mode == 7 && reg <= 1) { // absolute: the push comes before the prefetch
        push32(addr);
        prefetch();
        return;
    }
    prefetch();
    // The push is not an access to the operand, so the value ea() set for the displacement and index modes does not
    // apply: a fault on the push stacks the start + 2 + 2 per word fetched (extension words and the prefetch), as
    // MOVE.W (d16,An),-(An) with an odd -(An) does in SingleStepTests (start + 6).
    faultPcSet_ = false;
    push32(addr);
}

template <int MODEL> void Core<MODEL>::opJmp(uint16_t op) {
    uint32_t t = MODEL >= 2 ? ea<4>(MODE, REG) : eaControlJump(MODE, REG);
    jump(t);
}

static inline int jumpExtWords(int mode, int reg) {
    if (mode == 2) return 0;
    if (mode == 7 && reg == 1) return 2;
    return 1;
}

template <int MODEL> void Core<MODEL>::opJsr(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t t, ret;
    if (MODEL >= 2) { // the extension words of the new modes are read as for other instructions
        t = ea<4>(mode, reg);
        ret = pc_ + 2;
    } else {
        t = eaControlJump(mode, reg);
        ret = pc_ + 2 + 2 * jumpExtWords(mode, reg);
    }
    if (MODEL >= 4 && (t & 1)) { // the push is done when the address error is taken (src/m68040_core.inc)
        if (MODEL == 4) remember040(7);
        push32(ret);
        addressError(t, false, true);
    }
    setFaultPc(ret);
    // First word of the target, push of the return address, second word of the target.
    // An odd target or a bus error on the first word comes before the push (the stacked PC is the return address)
    flowChanged(); // JSR loads the PC itself, not through jump()
    if (FAULT020 && (t & 1)) { // the push is made; the address error comes at the boundary (src/m68020_fault.inc)
        push32(ret);
        return oddTarget020(t);
    }
    uint16_t first = fetch(t);
    push32(ret);
    pc_ = t;
    ird_ = first;
    irc_ = fetch(t + 2);
}

template <int MODEL> void Core<MODEL>::opRts(uint16_t) {
    uint32_t t = pop32();
    jump(t);
}

// 68010: RTD #d16 (PRM 4-166): PC from the stack, then SP += 4 + d16. 16(4/0) (UM Table 9-18): the two words of the
// return address and the two words at the target; the displacement is already in IRC, so it costs no bus cycle. An
// odd return address gives an address error after SP has moved (as for RTS), with the PC that jump() stacks
template <int MODEL> void Core<MODEL>::opRtd(uint16_t) {
    useWord(pc_ + 2);
    uint32_t disp = sext16(irc_);
    uint32_t t = pop32();
    a_[7] += disp;
    jump(t);
}

template <int MODEL> void Core<MODEL>::opRtr(uint16_t) {
    uint16_t ccr = (uint16_t)read<2>(a_[7]);
    remember040(7);
    a_[7] += 2;
    uint32_t t = pop32();
    setCCR((uint8_t)ccr);
    jump(t);
}

template <int MODEL> void Core<MODEL>::opRte(uint16_t) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    if (MODEL >= 2) return rte020(); // src/m68020_exc.inc
    uint32_t sp = a_[7];
    if (MODEL >= 1) {
        // 68010: the format word decides the frame: $0, or $8 (rteLong); any other format takes the format error
        // exception (vector 14) with SP unchanged. The manuals do not give the order of the reads, nor the stacked PC
        // of the format error: the format word is read first, and the format error stacks the address of the RTE
        // (as the other exceptions of an instruction that is not executed)
        uint16_t format = (uint16_t)read<2>(sp + 6);
        if (MODEL == 1 && (format >> 12) == 8) { // the 68020's frames: M10.7
            rteLong(sp);
            return;
        }
        if ((format >> 12) != 0) {
            noTrace_ = true;
            // 50 cycles (UM Table 9-19, 50(7/4)). Its two reads beyond the format word and those of the exception are
            // not described: they are internal cycles here
            idle(8);
            exception(14, pc_, 4);
            return;
        }
    }
    uint16_t sr = (uint16_t)read<2>(sp);
    uint32_t pc = read<4>(sp + 2);
    a_[7] = sp + (MODEL >= 1 ? 8 : 6);
    setSR(sr);
    jump(pc);
}

template <int MODEL> void Core<MODEL>::opTrap(uint16_t op) { exception(32 + (op & 15), pc_ + 2, 4); }

template <int MODEL> void Core<MODEL>::opTrapv(uint16_t) {
    prefetch();
    if (flagV_) exception(7, pc_, 0);
}

template <int MODEL> void Core<MODEL>::opLink(uint16_t op) {
    int an = REG;
    uint32_t disp = sext16(readExt());
    // LINK A7 pushes the value A7 had before the decrement (as SingleStepTests/m68000; docs/accuracy.md)
    uint32_t v = a_[an];
    push32(v);
    a_[an] = a_[7];
    a_[7] += disp;
    prefetch();
}

template <int MODEL> void Core<MODEL>::opUnlk(uint16_t op) {
    int an = REG;
    // Read from An before changing A7. If An is odd, an address error with A7 unchanged (as SingleStepTests/m68000)
    setFaultPc(pc_ + 4);
    uint32_t v = read<4>(a_[an]);
    a_[7] = a_[an] + 4;
    a_[an] = v; // UNLK A7: A7 = the value read
    prefetch();
}

template <int MODEL> void Core<MODEL>::opNop(uint16_t) { prefetch(); }

template <int MODEL> void Core<MODEL>::opReset(uint16_t) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    bus_->resetDevices();
    idle(MODEL >= 1 ? 126 : 128); // 68010: 130 (Table 9-18)
    prefetch();
}

template <int MODEL> void Core<MODEL>::opStop(uint16_t) {
    if (!sflag_) {
        privilegeViolation();
        return;
    }
    // The immediate is in IRC, so there is no bus access (4 cycles). PC points at the next instruction, but IRD / IRC
    // are not read again. The stopped state ends with an interrupt or a trace exception; both stack the address
    // of the next instruction and read the new instruction with jump()
    useWord(pc_ + 2);
    setSR(irc_);
    pc_ += 4;
    idle(4);
    stopped_ = true;
    updateAttention();
}

// No trace exception after an instruction that was not executed (illegal, line A / F, privilege violation)
template <int MODEL> void Core<MODEL>::opIllegal(uint16_t op) {
    noTrace_ = true;
    illegal(op);
}

// BKPT #n on the 68010 (PRM 4-53, UM 5.1.4 and the note in 6.3.6): a breakpoint acknowledge cycle in CPU space with
// all address lines low, before the stacking, then the illegal instruction exception whatever ended the cycle. Here
// a read of size 2 at address 0 through Bus::cpuSpaceRead(); its value and result are ignored, and Cpu::busError()
// in it is caught as in interrupt acknowledge. Cycles: UM Table 9-19 prints 45(5/4), which cannot be (odd); 46 is
// taken here, as for an interrupt, the other exception with a 4-clock acknowledge cycle and 5 reads and 4 writes
// On the 68020 (UM 5.4.2 on 5-50, 6.1.10 on 6-18) the cycle has the number on A4-A2 (address n << 2), and when it
// ends normally, the word that it read is executed in place of BKPT (the debugger's copy of the instruction that BKPT
// replaced; its extension words follow BKPT in memory). A bus error ends it with the illegal instruction exception, as
// on the 68010
template <int MODEL> void Core<MODEL>::opBkpt(uint16_t op) {
    if (MODEL >= 4) return bkpt040(op); // src/m68040_ops.inc
    plainCycle(false);
    volatile bool answered = false; // set between setjmp and a possible longjmp
    uint32_t value = 0;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false; // Cpu::busError() in the cycle: the same as a refused cycle
    } else {
        inIack_ = true;
        answered = bus_->cpuSpaceRead(MODEL >= 2 ? (uint32_t)(op & 7) << 2 : 0, 2, value);
        inIack_ = false;
    }
    if (MODEL >= 2 && answered) {
        const uint16_t o = (uint16_t)value;
        ird_ = o;
        if ((o & 0xfff8) == 0x4848) {
            // Another BKPT: it runs as the next instruction, so that a Bus that always answers with BKPT does not
            // recurse here; step() and run() see one instruction per breakpoint cycle
            noTrace_ = true;
            return;
        }
        curOp_ = o;
        t020_.op = o;
        t020_.bkpt = t020_.special = true; // the timing adds BKPT's row to the time of o
        if (traceFlow_ && srWrite020(o)) traceFlow_ = false; // T0: the replacement writes the SR (src/m68020_exc.inc)
        handlers_[index_[o]](this, o);
        return;
    }
    idle(4);
    if (MODEL >= 2) t020_.bkpt = t020_.special = true; // the time: BKPT's row + the illegal instruction exception's
    opIllegal(op);
}
template <int MODEL> void Core<MODEL>::opLineA(uint16_t) {
    pageEnd040();
    noTrace_ = true;
    if (FAULT020) dropRerun020(); // src/m68020_fault.inc
    exception(10, pc_, 4);
}
template <int MODEL> void Core<MODEL>::opLineF(uint16_t) {
    pageEnd040();
    noTrace_ = true;
    if (FAULT020) dropRerun020();
    exception(11, pc_, 4);
}

// ---------------------------------------------------------------- bit operations

template <int OP> static inline uint32_t bitOp(uint32_t v, int bit) {
    switch (OP) {
    case BIT_CHG: return v ^ (1u << bit);
    case BIT_CLR: return v & ~(1u << bit);
    case BIT_SET: return v | (1u << bit);
    default: return v;
    }
}

static inline int bitRegIdle(int op, int bit) {
    if (op == BIT_TST) return 2;
    int n = bit < 16 ? 2 : 4;
    return op == BIT_CLR ? n + 2 : n;
}

template <int MODEL> template <int OP> void Core<MODEL>::opBitDyn(uint16_t op) {
    int mode = MODE, reg = REG;
    uint32_t bitsrc = d_[REG9];
    if (mode == 0) {
        int bit = bitsrc & 31;
        flagZ_ = ((d_[reg] >> bit) & 1) ? 0 : 1;
        prefetch();
        idle(bitRegIdle(OP, bit));
        d_[reg] = bitOp<OP>(d_[reg], bit);
        return;
    }
    int bit = bitsrc & 7;
    uint32_t addr = 0;
    uint32_t v = readOperand<1>(mode, reg, addr);
    flagZ_ = ((v >> bit) & 1) ? 0 : 1;
    prefetch();
    if (OP == BIT_TST) {
        if (mode == 7 && reg == 4) idle(2);
        return;
    }
    if (MODEL >= 1 && OP == BIT_CLR) idle(2); // 68010: BCLR to memory is 2 more than BCHG / BSET (Table 9-14)
    write<1>(addr, bitOp<OP>(v, bit));
}

template <int MODEL> template <int OP> void Core<MODEL>::opBitImm(uint16_t op) {
    int mode = MODE, reg = REG;
    int bitsrc = readExt() & 0xff;
    if (mode == 0) {
        int bit = bitsrc & 31;
        flagZ_ = ((d_[reg] >> bit) & 1) ? 0 : 1;
        prefetch();
        idle(bitRegIdle(OP, bit));
        d_[reg] = bitOp<OP>(d_[reg], bit);
        return;
    }
    int bit = bitsrc & 7;
    uint32_t addr = ea<1>(mode, reg);
    uint32_t v = read<1>(addr, mode == 7 && (reg == 2 || reg == 3));
    flagZ_ = ((v >> bit) & 1) ? 0 : 1;
    prefetch();
    if (MODEL >= 1 && OP == BIT_CLR) idle(2); // 68010: Table 9-14
    if (OP != BIT_TST) write<1>(addr, bitOp<OP>(v, bit));
}

// ---------------------------------------------------------------- shifts and rotates

template <int MODEL> template <int S, int TYPE, bool LEFT> uint32_t Core<MODEL>::shift(uint32_t v, int count) {
    const uint32_t m = Mask<S>::v, msb = Msb<S>::v;
    v &= m;
    flagV_ = 0;
    if (count == 0) {
        flagC_ = (TYPE == SH_ROX) ? flagX_ : 0;
        setNZ<S>(v);
        return v;
    }
    uint32_t c = 0;
    for (int i = 0; i < count; i++) {
        if (LEFT) {
            c = (v & msb) ? 1 : 0;
            uint32_t nv = (v << 1) & m;
            if (TYPE == SH_ROX) nv |= flagX_;
            if (TYPE == SH_RO) nv |= c;
            if (TYPE == SH_AS && ((nv ^ v) & msb)) flagV_ = 1;
            v = nv;
        } else {
            c = v & 1;
            uint32_t nv = v >> 1;
            if (TYPE == SH_AS) nv |= v & msb;
            if (TYPE == SH_ROX && flagX_) nv |= msb;
            if (TYPE == SH_RO && c) nv |= msb;
            v = nv;
        }
        if (TYPE == SH_ROX) flagX_ = c;
    }
    flagC_ = c;
    if (TYPE == SH_AS || TYPE == SH_LS) flagX_ = c;
    setNZ<S>(v);
    return v;
}

template <int MODEL> template <int S, int TYPE, bool LEFT> void Core<MODEL>::opShiftReg(uint16_t op) {
    int reg = REG;
    int count = (op & 0x20) ? (int)(d_[REG9] & 63) : (REG9 ? REG9 : 8);
    if (MODEL == 3) t020_.var = count > 8 * S; // the timing's case (src/m68030_timing.inc)
    uint32_t r = shift<S, TYPE, LEFT>(d_[reg], count);
    prefetch();
    idle((S == 4 ? 4 : 2) + 2 * count);
    setD<S>(reg, r);
}

template <int MODEL> template <int TYPE, bool LEFT> void Core<MODEL>::opShiftMem(uint16_t op) {
    uint32_t addr = ea<2>(MODE, REG);
    uint32_t v = read<2>(addr);
    uint32_t r = shift<2, TYPE, LEFT>(v, 1);
    prefetch();
    write<2>(addr, r);
}

// ---------------------------------------------------------------- multiply and divide

template <int MODEL> template <bool SIGNED> void Core<MODEL>::opMul(uint16_t op) {
    uint32_t addr = 0;
    uint32_t s = readOperand<2>(MODE, REG, addr);
    int dn = REG9;
    uint32_t r;
    int n;
    if (SIGNED) {
        r = (uint32_t)((int32_t)(int16_t)d_[dn] * (int32_t)(int16_t)s);
        n = popcount16(s ^ (s << 1));
    } else {
        r = (d_[dn] & 0xffff) * s;
        n = popcount16(s);
    }
    d_[dn] = r;
    logic<4>(r);
    prefetch();
    // 68010: UM Table 9-6 gives only maximums, 42 and 40 on two lines under MULS/MULU, and no rule for the data. Here
    // they are the time for any operand (a choice): MULS 42, MULU 40
    if (MODEL >= 1) idle(SIGNED ? 38 : 36);
    else idle(34 + 2 * n);
}

// Execution cycles of DIVU.W / DIVS.W (including the opcode fetch, not the EA time).
// The caller handles division by zero first.
// The formulas were fitted by least squares to 68000 register-direct test data for DIVU / DIVS.
// They match the register-direct cases of SingleStepTests/m68000 (including overflows).
// Following the division bit by bit as restoring division (shift the partial remainder left, set the quotient bit to 1
// if the divisor can be subtracted), and telling apart in each step "cannot subtract", "subtracted" and "bit 15 of
// the partial remainder was set before the shift", every step has the same weight, and the last step (quotient bit 0)
// does not affect the time.
// The values in the MC68000UM instruction timing tables (DIVU 140, DIVS 158) are upper bounds; these formulas give at
// most 136 / 156.

// DIVU: 10 on overflow (high word >= divisor). Otherwise 136, minus 2 for each step of quotient bits 15..1 that
// subtracted, and minus 2 more for each of those where bit 15 of the partial remainder was set.
static int divuCycles(uint32_t dividend, uint16_t divisor) {
    uint32_t high = dividend >> 16;
    if (high >= divisor) return 10;
    int cycles = 136 - 2 * popcount16((dividend / divisor) & 0xfffe);
    // The partial remainder is below the divisor, so bit 15 can be set only if the divisor > 0x8000
    if (divisor > 0x8000) {
        uint32_t part = high;
        for (int bit = 15; bit > 0; bit--) {
            cycles -= (int)(part >> 14) & 2;
            part = (part << 1) | ((dividend >> bit) & 1);
            if (part >= divisor) part -= divisor;
        }
    }
    return cycles;
}

// DIVS: divide the absolute values. If the high word of |dividend| >= |divisor|, it ends early: 16 for a dividend >= 0,
// 18 for a negative one. Otherwise (also when the quotient overflows) 150, minus 2 for each 1 in bits 15..1 of
// |quotient|, plus a sign term:
// +6 for a negative dividend, +2 for a negative divisor, +4 if both (fitted over the 4 sign cases).
// The case "high word of |dividend| < |divisor| but it overflows" is counted with this formula too (as
// SingleStepTests/m68000).
static int divsCycles(int32_t dividend, int16_t divisor) {
    uint32_t negDividend = (uint32_t)dividend >> 31, negDivisor = (uint16_t)divisor >> 15;
    uint32_t num = negDividend ? 0u - (uint32_t)dividend : (uint32_t)dividend;
    uint32_t den = negDivisor ? 0u - (uint32_t)(int32_t)divisor : (uint32_t)divisor;
    if ((num >> 16) >= den) return 16 + 2 * (int)negDividend;
    // sign correction without branches: 6a + 2b - 4ab (a = dividend negative, b = divisor negative)
    int sign = (int)(6 * negDividend + 2 * negDivisor - 4 * (negDividend & negDivisor));
    return 150 + sign - 2 * popcount16((num / den) & 0xfffe);
}

template <int MODEL> template <bool SIGNED> void Core<MODEL>::opDiv(uint16_t op) {
    uint32_t addr = 0;
    uint32_t s = readOperand<2>(MODE, REG, addr);
    int dn = REG9;
    uint32_t d = d_[dn];
    if (s == 0) {
        // Flags on division by zero: the manual leaves N, Z and V undefined. These values were chosen to match the
        // WinUAE emulator; SingleStepTests/m68000 has no such case, and no document or measurement confirms them
        // (README, "Differences from the manual").
        // DIVU: N = high word < 0, Z = high word == 0, V = C = 0. DIVS: Z = 1, N = V = C = 0
        rememberCcr040();
        flagV_ = flagC_ = 0;
        if (SIGNED) {
            flagN_ = 0;
            flagZ_ = 1;
        } else {
            flagN_ = (d & 0x80000000) ? 1 : 0;
            flagZ_ = (d >> 16) == 0;
        }
        exception(5, pc_ + 2, 8);
        return;
    }
    if (!SIGNED) {
        uint32_t q = d / s, rem = d % s;
        // 68010: DIVU 108 (UM Table 9-6, not marked as a maximum), here also on overflow (a choice)
        idle((MODEL >= 1 ? 108 : divuCycles(d, (uint16_t)s)) - 4);
        if (q > 0xffff) {
            // overflow: V = 1, N = 1, Z = 0, C = 0 (N and Z are undefined in the manual; as SingleStepTests/m68000)
            flagV_ = flagN_ = 1;
            flagZ_ = flagC_ = 0;
        } else {
            d_[dn] = (rem << 16) | q;
            flagN_ = (q & 0x8000) ? 1 : 0;
            flagZ_ = q ? 0 : 1;
            flagV_ = flagC_ = 0;
        }
    } else {
        int32_t dividend = (int32_t)d;
        int32_t divisor = (int16_t)s;
        // 68010: DIVS 122 (UM Table 9-6, not marked as a maximum), here also on overflow (a choice)
        idle((MODEL >= 1 ? 122 : divsCycles(dividend, (int16_t)divisor)) - 4);
        int64_t q = (int64_t)dividend / divisor;
        int64_t rem = (int64_t)dividend % divisor;
        if (q < -32768 || q > 32767) {
            flagV_ = flagN_ = 1;
            flagZ_ = flagC_ = 0;
        } else {
            d_[dn] = ((uint32_t)(rem & 0xffff) << 16) | ((uint32_t)q & 0xffff);
            flagN_ = (q & 0x8000) ? 1 : 0;
            flagZ_ = (q & 0xffff) ? 0 : 1;
            flagV_ = flagC_ = 0;
        }
    }
    prefetch();
}

template <int MODEL> void Core<MODEL>::opChk(uint16_t op) {
    uint32_t addr = 0;
    int16_t bound = (int16_t)readOperand<2>(MODE, REG, addr);
    int16_t v = (int16_t)d_[REG9];
    rememberCcr040();
    // Undefined flags: N is Dn < 0 (also without the trap), Z is Dn = 0, V/C are 0 (as SingleStepTests/m68000)
    flagN_ = v < 0;
    flagZ_ = v == 0;
    flagV_ = flagC_ = 0;
    if (v > bound || v < 0) pageEnd040();
    if (v > bound) { // the upper bound is compared first
        exception(6, pc_ + 2, 8);
        return;
    }
    if (v < 0) {
        // 38 cycles if Dn - <ea> (16 bits) is positive (positive by overflow), 40 if zero or negative
        // (as SingleStepTests/m68000; docs/accuracy.md)
        int16_t diff = (int16_t)(uint16_t)((uint16_t)v - (uint16_t)bound);
        exception(6, pc_ + 2, diff > 0 ? 8 : 10);
        return;
    }
    idle(MODEL >= 1 ? 4 : 6); // 68010: 8 (Table 9-18)
    prefetch();
}

// ---------------------------------------------------------------- BCD

template <int MODEL> template <bool SUB> void Core<MODEL>::opBcd(uint16_t op) {
    int rx = REG9, ry = REG;
    if (!(op & 8)) {
        uint8_t r = SUB ? sbcd((uint8_t)d_[ry], (uint8_t)d_[rx]) : abcd((uint8_t)d_[ry], (uint8_t)d_[rx]);
        prefetch();
        idle(2);
        setD<1>(rx, r);
        return;
    }
    idle(2);
    setFaultPc(pc_ + 4); // as ADDX / SUBX -(An) (bytes have no address errors; this is for bus errors)
    remember040(ry);
    a_[ry] -= (ry == 7) ? 2 : 1;
    uint8_t s = (uint8_t)read<1>(a_[ry]);
    remember040(rx);
    a_[rx] -= (rx == 7) ? 2 : 1;
    uint8_t d = (uint8_t)read<1>(a_[rx]);
    uint8_t r = SUB ? sbcd(s, d) : abcd(s, d);
    prefetch();
    write<1>(a_[rx], r);
}

template <int MODEL> void Core<MODEL>::opNbcd(uint16_t op) {
    int mode = MODE, reg = REG;
    if (mode == 0) {
        uint8_t r = sbcd((uint8_t)d_[reg], 0);
        prefetch();
        idle(2);
        setD<1>(reg, r);
        return;
    }
    uint32_t addr = ea<1>(mode, reg);
    uint8_t r = sbcd((uint8_t)read<1>(addr), 0);
    prefetch();
    write<1>(addr, r);
}

} // namespace detail
} // namespace m68k

#include "m68020_ops.inc"    // the 68020's instructions, with the macros above
#include "m68020_module.inc" // CALLM and RTM
#include "m68040_ops.inc"
#include "m68060_ops.inc"
#include "m68040_fp.inc"
#include "m68060_fp.inc"

#undef MODE
#undef REG
#undef REG9
