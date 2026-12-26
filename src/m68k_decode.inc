// Builds the table from opcodes to instruction handlers (included from m68k_core.inc)
// Opcodes and addressing mode combinations that are illegal on the 68000 give the illegal instruction exception;
// opcodes $Axxx and $Fxxx give the line A and line F exceptions.

namespace m68k {
namespace detail {

namespace {

enum : int {
    EA_DN = 1 << 0,
    EA_AN = 1 << 1,
    EA_AI = 1 << 2,
    EA_PI = 1 << 3,
    EA_PD = 1 << 4,
    EA_DI = 1 << 5,
    EA_IX = 1 << 6,
    EA_AW = 1 << 7,
    EA_AL = 1 << 8,
    EA_PCD = 1 << 9,
    EA_PCX = 1 << 10,
    EA_IM = 1 << 11,
    EA_ALL = 0xfff,
    EA_DATA = EA_ALL & ~EA_AN,
    EA_MEM = EA_ALL & ~(EA_DN | EA_AN),
    EA_ALT = EA_DN | EA_AN | EA_AI | EA_PI | EA_PD | EA_DI | EA_IX | EA_AW | EA_AL,
    EA_DALT = EA_ALT & ~EA_AN,
    EA_MALT = EA_DALT & ~EA_DN,
    EA_CTRL = EA_AI | EA_DI | EA_IX | EA_AW | EA_AL | EA_PCD | EA_PCX,
};

int eaBit(int mode, int reg) {
    if (mode < 7) return 1 << mode;
    if (reg <= 4) return 1 << (7 + reg);
    return 0;
}

bool eaOk(uint16_t op, int set) { return (eaBit((op >> 3) & 7, op & 7) & set) != 0; }

template <int MODEL> struct Decoder {
using C = Core<MODEL>;
using H = typename C::Handler;

// The last case of a switch is the default: the caller passes a 2-bit value, and size 3 has been excluded
template <int OP> static H arithEaDn(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opArithEaDn<1, OP>>;
    case 1: return &C::template thunk<&C::template opArithEaDn<2, OP>>;
    default: return &C::template thunk<&C::template opArithEaDn<4, OP>>;
    }
}
template <int OP> static H arithDnEa(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opArithDnEa<1, OP>>;
    case 1: return &C::template thunk<&C::template opArithDnEa<2, OP>>;
    default: return &C::template thunk<&C::template opArithDnEa<4, OP>>;
    }
}
template <bool SUB> static H addxSubx(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opAddxSubx<1, SUB>>;
    case 1: return &C::template thunk<&C::template opAddxSubx<2, SUB>>;
    default: return &C::template thunk<&C::template opAddxSubx<4, SUB>>;
    }
}
template <int OP> static H imm(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opImm<1, OP>>;
    case 1: return &C::template thunk<&C::template opImm<2, OP>>;
    default: return &C::template thunk<&C::template opImm<4, OP>>;
    }
}
template <int OP> static H unary(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opUnary<1, OP>>;
    case 1: return &C::template thunk<&C::template opUnary<2, OP>>;
    default: return &C::template thunk<&C::template opUnary<4, OP>>;
    }
}
static H addq(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opAddq<1>>;
    case 1: return &C::template thunk<&C::template opAddq<2>>;
    default: return &C::template thunk<&C::template opAddq<4>>;
    }
}
static H subq(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opSubq<1>>;
    case 1: return &C::template thunk<&C::template opSubq<2>>;
    default: return &C::template thunk<&C::template opSubq<4>>;
    }
}
static H tst(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opTst<1>>;
    case 1: return &C::template thunk<&C::template opTst<2>>;
    default: return &C::template thunk<&C::template opTst<4>>;
    }
}
static H cmpm(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opCmpm<1>>;
    case 1: return &C::template thunk<&C::template opCmpm<2>>;
    default: return &C::template thunk<&C::template opCmpm<4>>;
    }
}
template <int TYPE, bool LEFT> static H shiftReg(int sz) {
    switch (sz) {
    case 0: return &C::template thunk<&C::template opShiftReg<1, TYPE, LEFT>>;
    case 1: return &C::template thunk<&C::template opShiftReg<2, TYPE, LEFT>>;
    default: return &C::template thunk<&C::template opShiftReg<4, TYPE, LEFT>>;
    }
}
template <bool LEFT> static H shiftRegType(int type, int sz) {
    switch (type) {
    case SH_AS: return shiftReg<SH_AS, LEFT>(sz);
    case SH_LS: return shiftReg<SH_LS, LEFT>(sz);
    case SH_ROX: return shiftReg<SH_ROX, LEFT>(sz);
    default: return shiftReg<SH_RO, LEFT>(sz);
    }
}
template <bool LEFT> static H shiftMemType(int type) {
    switch (type) {
    case SH_AS: return &C::template thunk<&C::template opShiftMem<SH_AS, LEFT>>;
    case SH_LS: return &C::template thunk<&C::template opShiftMem<SH_LS, LEFT>>;
    case SH_ROX: return &C::template thunk<&C::template opShiftMem<SH_ROX, LEFT>>;
    default: return &C::template thunk<&C::template opShiftMem<SH_RO, LEFT>>;
    }
}
static H bitDyn(int t) {
    switch (t) {
    case 0: return &C::template thunk<&C::template opBitDyn<BIT_TST>>;
    case 1: return &C::template thunk<&C::template opBitDyn<BIT_CHG>>;
    case 2: return &C::template thunk<&C::template opBitDyn<BIT_CLR>>;
    default: return &C::template thunk<&C::template opBitDyn<BIT_SET>>;
    }
}
static H bitImm(int t) {
    switch (t) {
    case 0: return &C::template thunk<&C::template opBitImm<BIT_TST>>;
    case 1: return &C::template thunk<&C::template opBitImm<BIT_CHG>>;
    case 2: return &C::template thunk<&C::template opBitImm<BIT_CLR>>;
    default: return &C::template thunk<&C::template opBitImm<BIT_SET>>;
    }
}

// Add / subtract / logic (common part of lines 0x8, 0x9, 0xC, 0xD)
// OP_EA_DN: <ea>,Dn  OP_DN_EA: Dn,<ea>. opmodes 3 and 7 (other instructions: ADDA / SUBA, MULU / MULS, DIVU / DIVS)
// are handled by the caller
template <int OP> static H arith(uint16_t op, int eaDnSet) {
    int opmode = (op >> 6) & 7;
    int sz = opmode & 3;
    if (opmode < 3) {
        int set = eaDnSet;
        if (sz == 0) set &= ~EA_AN;
        return eaOk(op, set) ? arithEaDn<OP>(sz) : nullptr;
    }
    return eaOk(op, EA_MALT) ? arithDnEa<OP>(sz) : nullptr;
}

static H decodeLine0(uint16_t op) {
    int sz = (op >> 6) & 3;
    if ((op & 0x0138) == 0x0108 && MODEL == 6) return &C::template thunk<&C::opUnimplemented060>; // MOVEP
    if ((op & 0x0138) == 0x0108)
        return (op & 0x40) ? &C::template thunk<&C::template opMovep<4>> : &C::template thunk<&C::template opMovep<2>>;
    if (op & 0x0100) {
        int t = (op >> 6) & 3;
        return eaOk(op, t == 0 ? EA_DATA : EA_DALT) ? bitDyn(t) : nullptr;
    }
    if ((op & 0x0f00) == 0x0800) {
        int t = (op >> 6) & 3;
        return eaOk(op, t == 0 ? (EA_DATA & ~EA_IM) : EA_DALT) ? bitImm(t) : nullptr;
    }
    int k = (op >> 9) & 7;
    if ((op & 0xff) == 0x3c || (op & 0xff) == 0x7c) {
        switch (k) {
        case 0: return &C::template thunk<&C::template opImmSr<IMM_ORI>>;
        case 1: return &C::template thunk<&C::template opImmSr<IMM_ANDI>>;
        case 5: return &C::template thunk<&C::template opImmSr<IMM_EORI>>;
        }
        return nullptr;
    }
    // CAS $0AC0 / $0CC0 / $0EC0 and CAS2 $0CFC / $0EFC (68020; bit 8 set returned above)
    if (MODEL >= 2 && sz == 3 && k >= 5) {
        if ((op & 0x3f) == 0x3c) {
            if (k == 5) return nullptr; // no CAS2.B
            if (MODEL == 6) return &C::template thunk<&C::opUnimplemented060>;
            return k == 6 ? &C::template thunk<&C::template opCas2<2>> : &C::template thunk<&C::template opCas2<4>>;
        }
        if (!eaOk(op, EA_MALT)) return nullptr;
        return k == 5 ? &C::template thunk<&C::template opCas<1>>
                      : k == 6 ? &C::template thunk<&C::template opCas<2>> : &C::template thunk<&C::template opCas<4>>;
    }
    if (MODEL >= 2 && sz == 3 && k == 3) { // $06C0-$06FF (68020): RTM Rn, CALLM #,<ea> (src/m68020_module.inc)
        if (MODEL != 2) return nullptr; // the 68030 has neither: illegal (UM30 12-4)
        if (((op >> 3) & 7) <= 1) return &C::template thunk<&C::opRtm>;
        return eaOk(op, EA_CTRL) ? &C::template thunk<&C::opCallm> : nullptr;
    }
    if (MODEL >= 2 && sz == 3) { // CHK2 / CMP2 (68020; bit 8 set and k == 3 returned above, so k is 0 to 2)
        if (!eaOk(op, EA_CTRL)) return nullptr;
        if (MODEL == 6) return &C::template thunk<&C::opUnimplemented060>;
        return k == 0 ? &C::template thunk<&C::template opChk2<1>>
                      : k == 1 ? &C::template thunk<&C::template opChk2<2>> : &C::template thunk<&C::template opChk2<4>>;
    }
    // CMPI on the 68020 also takes PC-relative destinations (PRM 4-80); size 3 with k = 6 returned above (CAS)
    if (MODEL >= 2 && k == 6 && eaOk(op, EA_PCD | EA_PCX)) return imm<IMM_CMPI>(sz);
    if (MODEL >= 1 && k == 7) { // MOVES (68010)
        if (sz == 3 || !eaOk(op, EA_MALT)) return nullptr;
        if (sz == 0) return &C::template thunk<&C::template opMoves<1>>;
        return sz == 1 ? &C::template thunk<&C::template opMoves<2>> : &C::template thunk<&C::template opMoves<4>>;
    }
    if (sz == 3 || !eaOk(op, EA_DALT)) return nullptr;
    switch (k) {
    case 0: return imm<IMM_ORI>(sz);
    case 1: return imm<IMM_ANDI>(sz);
    case 2: return imm<IMM_SUBI>(sz);
    case 3: return imm<IMM_ADDI>(sz);
    case 5: return imm<IMM_EORI>(sz);
    case 6: return imm<IMM_CMPI>(sz);
    }
    return nullptr;
}

static H decodeMove(uint16_t op) {
    int line = op >> 12;
    int S = line == 1 ? 1 : line == 3 ? 2 : 4;
    int dm = (op >> 6) & 7, dr = (op >> 9) & 7;
    int srcSet = EA_ALL;
    if (S == 1) srcSet &= ~EA_AN;
    if (!eaOk(op, srcSet)) return nullptr;
    if (dm == 1) {
        if (S == 1) return nullptr;
        return S == 2 ? &C::template thunk<&C::template opMovea<2>> : &C::template thunk<&C::template opMovea<4>>;
    }
    if (!(eaBit(dm, dr) & EA_DALT)) return nullptr;
    switch (S) {
    case 1: return &C::template thunk<&C::template opMove<1>>;
    case 2: return &C::template thunk<&C::template opMove<2>>;
    default: return &C::template thunk<&C::template opMove<4>>;
    }
}

static H decodeLine4(uint16_t op) {
    int sz = (op >> 6) & 3;
    if (MODEL == 6 && op == 0x4acc) return &C::template thunk<&C::opNop>;     // PULSE (src/m68060_ops.inc)
    if (MODEL == 6 && op == 0x4ac8) return &C::template thunk<&C::opHalt060>; // HALT
    switch (op) {
    case 0x4afc: return &C::template thunk<&C::opIllegal>;
    case 0x4e70: return &C::template thunk<&C::opReset>;
    case 0x4e71: return &C::template thunk<&C::opNop>;
    case 0x4e72: return &C::template thunk<&C::opStop>;
    case 0x4e73: return &C::template thunk<&C::opRte>;
    case 0x4e75: return &C::template thunk<&C::opRts>;
    case 0x4e76: return &C::template thunk<&C::opTrapv>;
    case 0x4e77: return &C::template thunk<&C::opRtr>;
    }
    if (MODEL >= 1) { // the 68010's new instructions (PRM Table A-1)
        if (op == 0x4e74) return &C::template thunk<&C::opRtd>;
        if ((op & 0xfff8) == 0x4848) return &C::template thunk<&C::opBkpt>;
        if (op == 0x4e7a || op == 0x4e7b) return &C::template thunk<&C::opMovec>;
        if ((op & 0xffc0) == 0x42c0) return eaOk(op, EA_DALT) ? &C::template thunk<&C::opMoveFromCcr> : nullptr;
    }
    if (MODEL >= 2) { // the 68020's new instructions in line 4 (PRM Table A-1)
        if ((op & 0xfff8) == 0x4808) return &C::template thunk<&C::opLinkL>;
        if ((op & 0xfff8) == 0x49c0) return &C::template thunk<&C::opExtb>;
        if ((op & 0xf1c0) == 0x4100) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opChkL> : nullptr;
        if ((op & 0xffc0) == 0x4c00) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opMulL> : nullptr;
        if ((op & 0xffc0) == 0x4c40) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opDivL> : nullptr;
        // TST: also An (word and long), PC-relative and immediate (PRM 4-193)
        if ((op & 0xff00) == 0x4a00 && sz != 3) return eaOk(op, sz == 0 ? EA_DATA : EA_ALL) ? tst(sz) : nullptr;
    }
    if ((op & 0xfff0) == 0x4e40) return &C::template thunk<&C::opTrap>;
    if ((op & 0xfff8) == 0x4e50) return &C::template thunk<&C::opLink>;
    if ((op & 0xfff8) == 0x4e58) return &C::template thunk<&C::opUnlk>;
    if ((op & 0xfff0) == 0x4e60) return &C::template thunk<&C::opMoveUsp>;
    if ((op & 0xffc0) == 0x4e80) return eaOk(op, EA_CTRL) ? &C::template thunk<&C::opJsr> : nullptr;
    if ((op & 0xffc0) == 0x4ec0) return eaOk(op, EA_CTRL) ? &C::template thunk<&C::opJmp> : nullptr;
    if ((op & 0xf1c0) == 0x41c0) return eaOk(op, EA_CTRL) ? &C::template thunk<&C::opLea> : nullptr;
    if ((op & 0xf1c0) == 0x4180) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opChk> : nullptr;
    if ((op & 0xffc0) == 0x40c0) return eaOk(op, EA_DALT) ? &C::template thunk<&C::opMoveFromSr> : nullptr;
    if ((op & 0xffc0) == 0x44c0) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opMoveToCcr> : nullptr;
    if ((op & 0xffc0) == 0x46c0) return eaOk(op, EA_DATA) ? &C::template thunk<&C::opMoveToSr> : nullptr;
    // From here on, for 0x40, 0x44, 0x46 and 0x4a, size 3 has been handled as the instructions above (0x4a: TAS).
    // Size 3 of 0x42 (CLR) is illegal on the 68000, so it needs the condition
    if ((op & 0xff00) == 0x4000) return eaOk(op, EA_DALT) ? unary<UN_NEGX>(sz) : nullptr;
    if ((op & 0xff00) == 0x4200 && sz != 3) return eaOk(op, EA_DALT) ? unary<UN_CLR>(sz) : nullptr;
    if ((op & 0xff00) == 0x4400) return eaOk(op, EA_DALT) ? unary<UN_NEG>(sz) : nullptr;
    if ((op & 0xff00) == 0x4600) return eaOk(op, EA_DALT) ? unary<UN_NOT>(sz) : nullptr;
    if ((op & 0xffc0) == 0x4800) return eaOk(op, EA_DALT) ? &C::template thunk<&C::opNbcd> : nullptr;
    if ((op & 0xfff8) == 0x4840) return &C::template thunk<&C::opSwap>;
    if ((op & 0xffc0) == 0x4840) return eaOk(op, EA_CTRL) ? &C::template thunk<&C::opPea> : nullptr;
    if ((op & 0xfff8) == 0x4880) return &C::template thunk<&C::template opExt<2>>;
    if ((op & 0xfff8) == 0x48c0) return &C::template thunk<&C::template opExt<4>>;
    if ((op & 0xff80) == 0x4880) { // mode 0 is EXT
        if (!eaOk(op, EA_AI | EA_PD | EA_DI | EA_IX | EA_AW | EA_AL)) return nullptr;
        return (op & 0x40)
                ? &C::template thunk<&C::template opMovemToMem<4>>
                : &C::template thunk<&C::template opMovemToMem<2>>;
    }
    if ((op & 0xff80) == 0x4c80) {
        if (!eaOk(op, EA_AI | EA_PI | EA_DI | EA_IX | EA_AW | EA_AL | EA_PCD | EA_PCX)) return nullptr;
        return (op & 0x40)
                ? &C::template thunk<&C::template opMovemToReg<4>>
                : &C::template thunk<&C::template opMovemToReg<2>>;
    }
    if ((op & 0xffc0) == 0x4ac0) return eaOk(op, EA_DALT) ? &C::template thunk<&C::opTas> : nullptr;
    if ((op & 0xff00) == 0x4a00) return eaOk(op, EA_DALT) ? tst(sz) : nullptr;
    return nullptr;
}

static H decodeLine5(uint16_t op) {
    int sz = (op >> 6) & 3;
    int mode = (op >> 3) & 7;
    if (sz == 3) {
        if (mode == 1) return &C::template thunk<&C::opDbcc>;
        // TRAPcc (68020): Scc's mode 7 with register 2, 3 or 4, which are not destinations
        if (MODEL >= 2 && mode == 7 && (op & 7) >= 2 && (op & 7) <= 4) return &C::template thunk<&C::opTrapcc>;
        return eaOk(op, EA_DALT) ? &C::template thunk<&C::opScc> : nullptr;
    }
    int set = EA_ALT;
    if (sz == 0) set &= ~EA_AN;
    if (!eaOk(op, set)) return nullptr;
    return (op & 0x100) ? subq(sz) : addq(sz);
}

static H decodeLine8(uint16_t op) {
    int opmode = (op >> 6) & 7;
    int mode = (op >> 3) & 7;
    if (opmode == 3) return eaOk(op, EA_DATA) ? &C::template thunk<&C::template opDiv<false>> : nullptr;
    if (opmode == 7) return eaOk(op, EA_DATA) ? &C::template thunk<&C::template opDiv<true>> : nullptr;
    if (opmode == 4 && mode <= 1) return &C::template thunk<&C::template opBcd<true>>;
    if (MODEL >= 2 && opmode == 5 && mode <= 1) return &C::template thunk<&C::template opPack<false>>; // PACK
    if (MODEL >= 2 && opmode == 6 && mode <= 1) return &C::template thunk<&C::template opPack<true>>;  // UNPK
    return arith<OP_OR>(op, EA_DATA);
}

static H decodeAddSub(uint16_t op, bool sub) {
    int opmode = (op >> 6) & 7;
    int mode = (op >> 3) & 7;
    if (opmode == 3) {
        if (!eaOk(op, EA_ALL)) return nullptr;
        return sub
                ? &C::template thunk<&C::template opAdda<2, true>>
                : &C::template thunk<&C::template opAdda<2, false>>;
    }
    if (opmode == 7) {
        if (!eaOk(op, EA_ALL)) return nullptr;
        return sub
                ? &C::template thunk<&C::template opAdda<4, true>>
                : &C::template thunk<&C::template opAdda<4, false>>;
    }
    if (opmode >= 4 && mode <= 1) return sub ? addxSubx<true>(opmode & 3) : addxSubx<false>(opmode & 3);
    return sub ? arith<OP_SUB>(op, EA_ALL) : arith<OP_ADD>(op, EA_ALL);
}

static H decodeLineB(uint16_t op) {
    int opmode = (op >> 6) & 7;
    int mode = (op >> 3) & 7;
    if (opmode == 3) return eaOk(op, EA_ALL) ? &C::template thunk<&C::template opCmpa<2>> : nullptr;
    if (opmode == 7) return eaOk(op, EA_ALL) ? &C::template thunk<&C::template opCmpa<4>> : nullptr;
    if (opmode < 3) {
        int set = EA_ALL;
        if (opmode == 0) set &= ~EA_AN;
        return eaOk(op, set) ? arithEaDn<OP_CMP>(opmode) : nullptr;
    }
    if (mode == 1) return cmpm(opmode & 3);
    return eaOk(op, EA_DALT) ? arithDnEa<OP_EOR>(opmode & 3) : nullptr;
}

static H decodeLineC(uint16_t op) {
    int opmode = (op >> 6) & 7;
    int mode = (op >> 3) & 7;
    if (opmode == 3) return eaOk(op, EA_DATA) ? &C::template thunk<&C::template opMul<false>> : nullptr;
    if (opmode == 7) return eaOk(op, EA_DATA) ? &C::template thunk<&C::template opMul<true>> : nullptr;
    if ((op & 0xf1f8) == 0xc140 || (op & 0xf1f8) == 0xc148 || (op & 0xf1f8) == 0xc188)
        return &C::template thunk<&C::opExg>;
    if (opmode == 4 && mode <= 1) return &C::template thunk<&C::template opBcd<false>>;
    return arith<OP_AND>(op, EA_DATA);
}

static H decodeLineE(uint16_t op) {
    int sz = (op >> 6) & 3;
    bool left = (op & 0x100) != 0;
    if (MODEL >= 2 && (op & 0xf8c0) == 0xe8c0) { // the bit field instructions (68020; PRM 4-33 to 4-52)
        // Dn or control modes; the ones that write (BFCHG, BFCLR, BFSET, BFINS) need a control alterable mode
        const int k = (op >> 8) & 7;
        const bool writes = k == 2 || k == 4 || k == 6 || k == 7;
        const int modes = EA_DN | (writes ? EA_CTRL & ~(EA_PCD | EA_PCX) : EA_CTRL);
        return eaOk(op, modes) ? &C::template thunk<&C::opBitField> : nullptr;
    }
    if (sz == 3) {
        if (op & 0x0800) return nullptr;
        if (!eaOk(op, EA_MALT)) return nullptr;
        int type = (op >> 9) & 3;
        return left ? shiftMemType<true>(type) : shiftMemType<false>(type);
    }
    int type = (op >> 3) & 3;
    return left ? shiftRegType<true>(type, sz) : shiftRegType<false>(type, sz);
}

// The instructions of the 68040 for its MMUs and caches: MOVE16 $F600-$F627, and those that are privileged: in user
// mode a privilege violation (UM40 8-9; PRM section 6). PFLUSH $F500-$F51F, PTEST $F548-$F54F and $F568-$F56F
// (src/m68040_mmu.inc), CINV and CPUSH (src/m68040_cache.inc) with a scope (bits 4-3) other than 00, which UM40 9-20
// gives to line F. FSAVE and FRESTORE are in decodeFp040()
static H decodeCache040(uint16_t op) {
    if ((op & 0xffe0) == 0xf500) return &C::template thunk<&C::opPflush040>;
    if ((op & 0xffd8) == 0xf548) return &C::template thunk<&C::opPtest040>;
    if ((op & 0xff00) == 0xf400 && (op & 0x18) != 0) return &C::template thunk<&C::opCache040>;
    if (op >= 0xf600 && op < 0xf628) return &C::template thunk<&C::opMove16>;
    return nullptr;
}

// The FP instructions of the 68040, $F200 to $F3FF (PRM section 5; src/m68040_fp.inc). The addressing modes of the
// general type depend on the second word
static H decodeFp040(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    switch ((op >> 6) & 7) {
    case 0: return &C::template thunk<&C::opFpGeneral040>;
    case 1:
        if (mode == 1) return &C::template thunk<&C::opFpDbcc040>;
        if (mode == 7 && reg >= 2 && reg <= 4) return &C::template thunk<&C::opFpTrapcc040>;
        return eaOk(op, EA_DALT) ? &C::template thunk<&C::opFpScc040> : nullptr;
    case 2:
    case 3: return &C::template thunk<&C::opFpBcc040>;
    case 4: return eaOk(op, (EA_CTRL & EA_ALT) | EA_PD) ? &C::template thunk<&C::opFsave040> : nullptr;
    case 5: return eaOk(op, EA_CTRL | EA_PI) ? &C::template thunk<&C::opFrestore040> : nullptr;
    default: return nullptr;
    }
}

// The FP instructions of the 68060, $F200 to $F3FF (PRM section 5; src/m68060_fp.inc). FScc, FDBcc and FTRAPcc have
// one handler: the chip leaves them to software
static H decodeFp060(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    switch ((op >> 6) & 7) {
    case 0: return &C::template thunk<&C::opFpGeneral060>;
    case 1:
        if (mode == 1 || (mode == 7 && reg >= 2 && reg <= 4) || eaOk(op, EA_DALT))
            return &C::template thunk<&C::opFpCondition060>;
        return nullptr;
    case 2:
    case 3: return &C::template thunk<&C::opFpBcc060>;
    case 4: return eaOk(op, (EA_CTRL & EA_ALT) | EA_PD) ? &C::template thunk<&C::opFsave060> : nullptr;
    case 5: return eaOk(op, EA_CTRL | EA_PI) ? &C::template thunk<&C::opFrestore060> : nullptr;
    default: return nullptr;
    }
}

// Line F on the 68020: the coprocessor instructions by the type in bits 8-6 (UM20 7.2, 7.5.2.2). An encoding that fits
// none of them, and types 6 and 7, take the line F exception without any access to a coprocessor
static H decodeLineF(uint16_t op) {
    if (MODEL == 4 && (op & 0x0e00) == 0x0200) return decodeFp040(op);
    if (MODEL == 4) return decodeCache040(op);
    if (MODEL == 6 && op >= 0xf600 && op < 0xf628) return &C::template thunk<&C::opMove16>;
    if (MODEL == 6 && (op & 0x0e00) == 0x0200) return decodeFp060(op);
    if (MODEL == 6 && op == 0xf800) return &C::template thunk<&C::opLpstop060>;
    if (MODEL == 6) return C::privileged060(op) ? &C::template thunk<&C::opPrivileged060> : nullptr;
    // 68030: coprocessor ID 0 is the MMU (src/m68030_mmu.inc)
    if (MODEL == 3 && (op & 0x0e00) == 0) return &C::template thunk<&C::opMmu>;
    switch ((op >> 6) & 7) {
    case 0: return &C::template thunk<&C::opCpGen>; // bits 5-0 matter only if the coprocessor asks for the ea
    case 1:
        if (((op >> 3) & 7) == 1) return &C::template thunk<&C::opCpDbcc>;
        if (((op >> 3) & 7) == 7 && (op & 7) >= 2 && (op & 7) <= 4) return &C::template thunk<&C::opCpTrapcc>;
        return eaOk(op, EA_DALT) ? &C::template thunk<&C::opCpScc> : nullptr;
    case 2:
    case 3: return &C::template thunk<&C::opCpBcc>;
    case 4: return eaOk(op, (EA_CTRL & EA_ALT) | EA_PD) ? &C::template thunk<&C::opCpSave> : nullptr;
    case 5: return eaOk(op, EA_CTRL | EA_PI) ? &C::template thunk<&C::opCpRestore> : nullptr;
    default: return nullptr;
    }
}
};

} // namespace

template <int MODEL> typename Core<MODEL>::Handler Core<MODEL>::decode(uint16_t op) {
    using C = Core;
    using H = Handler;
    H h = nullptr;
    switch (op >> 12) {
    case 0x0: h = Decoder<MODEL>::decodeLine0(op); break;
    case 0x1:
    case 0x2:
    case 0x3: h = Decoder<MODEL>::decodeMove(op); break;
    case 0x4: h = Decoder<MODEL>::decodeLine4(op); break;
    case 0x5: h = Decoder<MODEL>::decodeLine5(op); break;
    case 0x6: h = &C::template thunk<&C::opBcc>; break;
    case 0x7: h = (op & 0x100) ? nullptr : &C::template thunk<&C::opMoveq>; break;
    case 0x8: h = Decoder<MODEL>::decodeLine8(op); break;
    case 0x9: h = Decoder<MODEL>::decodeAddSub(op, true); break;
    case 0xa: return &C::template thunk<&C::opLineA>;
    case 0xb: h = Decoder<MODEL>::decodeLineB(op); break;
    case 0xc: h = Decoder<MODEL>::decodeLineC(op); break;
    case 0xd: h = Decoder<MODEL>::decodeAddSub(op, false); break;
    case 0xe: h = Decoder<MODEL>::decodeLineE(op); break;
    default: // line F: the coprocessor instructions on the 68020 (src/m68020_cop.inc)
        if (MODEL >= 2) h = Decoder<MODEL>::decodeLineF(op);
        return h ? h : &C::template thunk<&C::opLineF>;
    }
    return h ? h : &C::template thunk<&C::opIllegal>;
}

// Decodes every opcode and stores, per opcode, the index of its handler in handlers_ (each distinct handler once; on
// the 68020 each distinct handler and row of the timing tables). A small open-addressed hash of the handler pointers
// finds the index; it is static so that a bare-metal stack does not need room for it.
template <int MODEL> void Core<MODEL>::buildTable() {
    static const int HASH = 1024; // a power of two; at most half full, so a probe always finds a free slot quickly
    static_assert(HASH >= 2 * MAX_HANDLERS && (HASH & (HASH - 1)) == 0, "HASH too small or not a power of two");
    static uint16_t slot[HASH];
    const uint16_t EMPTY = 0xffff;
    for (int i = 0; i < HASH; i++) slot[i] = EMPTY;
    handlerCount_ = 0;
    // op = -1 enters the illegal instruction handler first, as handlers_[0]
    for (int op = -1; op < 65536; op++) {
        Handler h = op < 0 ? &thunk<&Core::opIllegal> : decode((uint16_t)op);
        const uint16_t row = MODEL >= 2 ? classify020(op < 0 ? 0x4afc : (uint16_t)op) : 0;
        uintptr_t k = (uintptr_t)h;
        unsigned i = (unsigned)((k >> 2) ^ (k >> 12) ^ row) & (HASH - 1);
        while (slot[i] != EMPTY && (handlers_[slot[i]] != h || (MODEL >= 2 && timeRows_[slot[i]] != row)))
            i = (i + 1) & (HASH - 1);
        if (slot[i] == EMPTY) {
            if (handlerCount_ == MAX_HANDLERS) {
                // More distinct handlers than MAX_HANDLERS (a decoder change): the rest take the illegal instruction
                // exception instead of being written past handlers_, and opcode_test fails
                index_[op] = 0;
                continue;
            }
            slot[i] = (uint16_t)handlerCount_;
            if (MODEL >= 2) noteEntry020(handlerCount_, row);
            handlers_[handlerCount_++] = h;
        }
        if (op >= 0) index_[op] = slot[i];
        if (MODEL == 6 && op >= 0)
            noteFact060((uint16_t)op, row, h != &thunk<&Core::opIllegal> && h != &thunk<&Core::opLineF>);
    }
}

} // namespace detail
} // namespace m68k
