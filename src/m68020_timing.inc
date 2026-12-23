// The MC68020's instruction timing (M10.10): Core<MODEL> with MODEL >= 2 (included from m68k_core.inc).
//
// The manual gives no exact times (UM 8-1, 8-11, 8-12): for each instruction a best case (in the cache, with the
// most overlap), a cache case (in the cache, no overlap) and a worst case (not in the cache, no overlap), with the
// read, prefetch and write cycles (UM 8-9; the tables of 8.2 are in m68020_timing_data.inc, from
// tools/timing020). The time is charged by unit: an instruction, or exception processing outside one (an interrupt,
// a trace). While a unit runs, its bus cycles are counted, and only their wait states go to cycles_, as each cycle
// happens. When it ends, it adds:
//   1. the cache case of its row and of the effective address table that the row's footnote names;
//   2. for each long word that it really prefetched from the Bus, its share of (worst case - cache case): the
//      difference divided by the worst case's prefetches; 3 clocks for each further bus cycle of a prefetch (a
//      narrow port);
//   3. 3 clocks (a bus cycle without wait states: UM 5-24, 8-9) for each data cycle beyond the row's reads and
//      writes (a misaligned operand, a narrow port);
//   4. less the overlap: a unit whose last data cycle is a write leaves 1 clock, plus that write's wait states, to
//      the next unit; the next unit is never below its best case.
// With the overlap of 1, the four examples on UM 8-4 to 8-11 take 15, 16, 13 and 14 clocks (the manual: 16, 16, 12
// and 13). Which bus cycles happen, their order, size and address, and the cache hits are exact; the clocks at which
// they happen and the instruction times are approximate.
//
// cycles_ never goes back: in a unit only wait states are added; at its end, 0 or more. A unit takes at least 1
// clock unless the overlap took it all (UM 8-5: ADD #2 takes 0); every row with a write has a best case above 0, so
// time advances over any two units.
//
// Cases the tables do not give, and the choices made here (README, "CPU model"):
// - An exception taken by an instruction after it started (CHK, CHK2, division by zero, the format error) costs the
//   instruction's own time plus the trap time of TRAPcc; TRAP #n, TRAPcc and TRAPV have their own rows; an illegal
//   or privileged instruction, line A and line F take only their exception row.
// - A bus or address error: the short bus fault row (8-40) in place of the unit it ends, whose wait states stay.
// - An effective address kind that an immediate table leaves out, or whose row is misprinted (tools/timing020): the
//   table without immediate for the kind plus the immediate's row with Dn.
// - NBCD in memory: as NEG in memory. EXTB.L, CHK.L: as EXT and CHK. MOVE from CCR: as MOVE from SR. BKPT that runs
//   an instruction: BKPT's row and that instruction's.
// - The two CALLM rows printed "(Type 1)-No Stack Copy" (8-38) are told apart by their reads: 5 without a change of
//   stack, 6 with one.
// - (d16,An,Xn) of the tables is the full format with a word displacement, a base and an index; a word displacement
//   without one of them is (d16,B).
// - Outside a unit (reset, a halted or stopped CPU), a bus cycle takes 4 clocks and internal steps their clocks.

namespace m68k {
namespace detail {

struct T020 {
    uint16_t bc, cc, wc; // clocks: best case, cache case, worst case
    uint8_t r, p, w;     // reads and writes of the cache case, prefetches of the worst case
};
static const T020 NONE_T = {0xffff, 0xffff, 0xffff, 0, 0, 0};

enum EaKind020 {
    EK_DN, EK_AN, EK_AI, EK_PI, EK_PD, EK_DI, EK_AW, EK_AL, EK_IMMW, EK_IMML, EK_IX8, EK_IX16, EK_B, EK_D16B, EK_D32B,
    EK_MI, // 9 kinds of memory indirection: EK_MI + 3 x (base displacement: null, word, long) + outer displacement
    EK_COUNT = EK_MI + 9
};
// The effective address table that a row's footnote adds
enum EaTable020 { EA_NONE, EA_FETCH, EA_FETCH_IMM, EA_CALC, EA_CALC_IMM, EA_JUMP };

#include "m68020_timing_data.inc"

// A sum of table cells
struct Time020 {
    int bc = 0, cc = 0, wc = 0, r = 0, p = 0, w = 0;
    bool known = true;
    void add(const T020& t, int times = 1) {
        if (t.cc == 0xffff) {
            known = false;
            return;
        }
        bc += t.bc * times;
        cc += t.cc * times;
        wc += t.wc * times;
        r += t.r * times;
        p += t.p * times;
        w += t.w * times;
    }
    void addRow(int row) { add(instr020[row]); }
};

// An immediate table, or for a kind it leaves out (UM 8-15, 8-18), the table without immediate and the immediate's
// row with Dn
static inline void addImm020(Time020& t, const T020* imm, const T020* plain, int kind) {
    if (imm[kind].cc != 0xffff) {
        t.add(imm[kind]);
        return;
    }
    t.add(plain[kind]);
    t.add(imm[EK_DN]);
}

// A row and the effective address table of its footnote, for the kind of the instruction's effective address
template <int MODEL> void Core<MODEL>::instrRow020(Time020& s, int row, int kind, bool longImm) {
    s.addRow(row);
    switch (instrEa020[row]) {
    case EA_FETCH: s.add(fetchEa020[kind]); break;
    case EA_FETCH_IMM: addImm020(s, longImm ? fetchImmL020 : fetchImmW020, fetchEa020, kind); break;
    case EA_CALC: s.add(calcEa020[kind]); break;
    case EA_CALC_IMM: addImm020(s, calcImmW020, calcEa020, kind); break;
    case EA_JUMP: s.add(jumpEa020[kind]); break;
    }
}

// The kind of an indexed mode that indexed020() decoded (UM 8-13: B = base, I = index), once it is known valid
template <int MODEL> void Core<MODEL>::noteIndexed020(uint16_t ext) {
    uint8_t k;
    if (!(ext & 0x0100)) {
        k = EK_IX8;
    } else {
        const int bd = (ext >> 4) & 3; // 1 null, 2 word, 3 long
        const int iis = ext & 7;
        if (iis != 0)
            k = (uint8_t)(EK_MI + 3 * (bd - 1) + ((iis & 3) - 1));
        else if (bd == 1)
            k = EK_B;
        else if (bd == 3)
            k = EK_D32B;
        else // a word displacement: (d16,An,Xn) with both base and index, otherwise (d16,B) (a choice)
            k = (ext & 0x00c0) == 0 ? EK_IX16 : EK_D16B;
    }
    Timing020& t = t020_;
    if (t.ixCount < 2) t.ixKind[t.ixCount++] = k;
}

// The kind of an effective address field. slot: how many indexed modes come before it in the instruction
template <int MODEL> int Core<MODEL>::eaKind020(int mode, int reg, int size, int slot) const {
    switch (mode) {
    case 0: return EK_DN;
    case 1: return EK_AN;
    case 2: return EK_AI;
    case 3: return EK_PI;
    case 4: return EK_PD;
    case 5: return EK_DI;
    case 6: return slot < t020_.ixCount ? (int)t020_.ixKind[slot] : (int)EK_IX8;
    }
    switch (reg) {
    case 0: return EK_AW;
    case 1: return EK_AL;
    case 2: return EK_DI;
    case 3: return slot < t020_.ixCount ? (int)t020_.ixKind[slot] : (int)EK_IX8;
    }
    return size == 4 ? EK_IMML : EK_IMMW;
}

static inline bool indexedMode020(int mode, int reg) { return mode == 6 || (mode == 7 && reg == 3); }

// One bus cycle. Outside a unit (reset, and the cycles of a halted or stopped CPU), 4 clocks and its wait states
template <int MODEL> void Core<MODEL>::busCycle020(int waits, bool write) {
    Timing020& t = t020_;
    cycles_ += (uint64_t)waits;
    if (!t.counting) {
        cycles_ += 4;
        return;
    }
    if (t.fetching) {
        t.fetchCycles++;
        return;
    }
    if (write)
        t.writes++;
    else
        t.reads++;
    t.lastIsWrite = write;
    t.lastWriteWaits = (uint8_t)(waits < 255 ? waits : 255);
}

template <int MODEL> void Core<MODEL>::beginTiming020() {
    Timing020& t = t020_;
    t.reads = t.writes = t.fetchLongs = t.fetchCycles = 0;
    t.n = 0;
    t.exc = t.row = -1;
    t.var = 0;
    t.ixCount = 0;
    t.lastIsWrite = false;
    t.fetching = false;
    t.bkpt = false;
    t.counting = true;
}

template <int MODEL> void Core<MODEL>::beginInterrupt020() {
    beginTiming020();
    t020_.row = mflag_ ? R_INTERRUPT_M_STACK : R_INTERRUPT_I_STACK; // the stack in use when the interrupt came
}

template <int MODEL> void Core<MODEL>::beginTrace020() {
    beginTiming020();
    t020_.row = R_TRACE;
}

// A group 0 exception: the unit becomes its exception processing. What the ended instruction did is not counted,
// other than the wait states already added
template <int MODEL> void Core<MODEL>::faultTiming020(int vector) {
    Timing020& t = t020_;
    t.reads = t.writes = t.fetchLongs = t.fetchCycles = 0;
    t.lastIsWrite = false;
    t.fetching = false;
    t.exc = (int16_t)vector;
    t.bkpt = false;
    t.counting = true;
}

// The end of a unit: its time, less the wait states already in cycles_
template <int MODEL> void Core<MODEL>::finishTiming020() {
    Timing020& t = t020_;
    Time020 s;
    if (t.exc == 2 || t.exc == 3)
        s.addRow(R_BUS_CYCLE_FAULT_SHORT);
    else if (t.row >= 0)
        s.addRow(t.row);
    else if (t.exc >= 0)
        exceptionTime020(s, t.exc, curOp_);
    else
        timeOf020(s, curOp_);
    if (t.bkpt) s.addRow(R_BKPT);
    int64_t total;
    if (s.known) {
        total = s.cc;
        // The prefetches that went to the Bus, each with its share of the worst case's extra time
        if (s.p > 0 && s.wc > s.cc) total += (int64_t)(s.wc - s.cc) * t.fetchLongs / s.p;
        const int data = t.reads + t.writes;
        if (data > s.r + s.w) total += 3 * (int64_t)(data - s.r - s.w);
        total -= t.carry;
        if (total < s.bc) total = s.bc;
    } else {
        total = 3 * (int64_t)(t.reads + t.writes + t.fetchLongs); // no row: the bus cycles alone
    }
    if (t.fetchCycles > t.fetchLongs) total += 3 * (int64_t)(t.fetchCycles - t.fetchLongs);
    // At least 1 clock, unless the overlap with the last unit's write took it all (UM 8-5: ADD #2 takes 0). A unit with
    // a write has a best case above 0 in every row, so time always advances over two units
    if (total < 1 && t.carry == 0) total = 1;
    cycles_ += (uint64_t)total;
    t.carry = t.lastIsWrite ? (uint8_t)(t.lastWriteWaits < 254 ? 1 + t.lastWriteWaits : 255) : 0;
    t.counting = false;
}

// The rows of an exception that an instruction took (UM 8-39)
template <int MODEL> void Core<MODEL>::exceptionTime020(Time020& s, int vector, uint16_t op) {
    switch (vector) {
    case 4: s.addRow(R_ILLEGAL_INSTRUCTION); return;
    case 8: s.addRow(R_PRIVILEGE_VIOLATION); return;
    case 10: s.addRow(R_A_LINE_TRAP); return;
    case 11: s.addRow(R_F_LINE_TRAP); return;
    case 7:
        if (op == 0x4e76) {
            s.addRow(R_TRAPV_TRAP);
        } else {
            const int k = op & 7; // TRAPcc: 4 no operand, 2 word, 3 long
            s.addRow(k == 4 ? R_TRAPCC_TRAP : k == 2 ? R_TRAPCC_W_TRAP : R_TRAPCC_L_TRAP);
        }
        return;
    }
    if (vector >= 32 && vector < 48) {
        s.addRow(R_TRAP_N);
        return;
    }
    // Taken by an instruction after it started (CHK, CHK2, division by zero, the format error): its time and the
    // trap time of TRAPcc
    timeOf020(s, op);
    s.addRow(R_TRAPCC_TRAP);
}

// The time of the instruction op from the tables, with its effective addresses
template <int MODEL> void Core<MODEL>::timeOf020(Time020& s, uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    const int sz = (op >> 6) & 3;
    const int kind = eaKind020(mode, reg, sz == 2 ? 4 : 2, 0);
    const bool mem = mode >= 2;
    const Timing020& t = t020_;
    switch (op >> 12) {
    case 0x0: {
        if ((op & 0x0138) == 0x0108) { // MOVEP
            const bool lng = (op & 0x40) != 0;
            s.addRow((op & 0x80) ? (lng ? R_MOVEP_L_DN_D16_AN : R_MOVEP_W_DN_D16_AN)
                                 : (lng ? R_MOVEP_L_D16_AN_DN : R_MOVEP_W_D16_AN_DN));
            return;
        }
        if (op & 0x0100) { // BTST, BCHG, BCLR, BSET Dn,<ea>
            static const uint8_t dn[4] = {R_BTST_DN_DN, R_BCHG_DN_DN, R_BCLR_DN_DN, R_BSET_DN_DN};
            static const uint8_t mm[4] = {R_BTST_DN_MEM, R_BCHG_DN_MEM, R_BCLR_DN_MEM, R_BSET_DN_MEM};
            instrRow020(s, mem ? mm[sz] : dn[sz], kind);
            return;
        }
        const int k = (op >> 9) & 7;
        if (k == 4) { // BTST, BCHG, BCLR, BSET #,<ea>
            static const uint8_t dn[4] = {R_BTST_DATA_DN, R_BCHG_DATA_DN, R_BCLR_DATA_DN, R_BSET_DATA_DN};
            static const uint8_t mm[4] = {R_BTST_DATA_MEM, R_BCHG_DATA_MEM, R_BCLR_DATA_MEM, R_BSET_DATA_MEM};
            instrRow020(s, mem ? mm[sz] : dn[sz], kind);
            return;
        }
        if ((op & 0xbf) == 0x3c) { // ORI, ANDI, EORI to CCR / SR
            const bool sr = (op & 0x40) != 0;
            s.addRow(k == 0 ? (sr ? R_ORI_TO_SR : R_ORI_TO_CCR)
                            : k == 1 ? (sr ? R_ANDI_TO_SR : R_ANDI_TO_CCR) : (sr ? R_EORI_TO_SR : R_EORI_TO_CCR));
            return;
        }
        if (sz == 3) {
            if (k >= 5) { // CAS, CAS2: the Z flag says whether the comparison succeeded
                if ((op & 0x3f) == 0x3c)
                    s.addRow(flagZ_ ? R_CAS2_SUCCESSFUL_COMPARE : R_CAS2_UNSUCCESSFUL_COMPARE);
                else
                    instrRow020(s, flagZ_ ? R_CAS_SUCCESSFUL_COMPARE : R_CAS_UNSUCCESSFUL_COMPARE, kind);
                return;
            }
            if (k == 3) { // RTM, CALLM
                if (mode <= 1) {
                    s.addRow(t.var ? R_RTM_TYPE_1 : R_RTM_TYPE_0); // var: type $01
                    return;
                }
                // var: 0 type $00, 1 type $01, 2 and a change of stack, 3 and a copy of n bytes
                static const uint8_t rows[4] = {R_CALLM_TYPE_0, R_CALLM_TYPE_1_SAME_STACK, R_CALLM_TYPE_1_NEW_STACK,
                                                R_CALLM_TYPE_1_STACK_COPY};
                instrRow020(s, rows[t.var & 3], kind);
                if (t.var == 3) s.add(perN020[N_CALLM_TYPE_1_STACK_COPY], t.n);
                return;
            }
            instrRow020(s, t.var ? R_CHK2_EA_RN : R_CMP2_EA_RN, kind); // CMP2, CHK2 (var)
            return;
        }
        if (k == 7) { // MOVES: var = to memory
            instrRow020(s, t.var ? R_MOVES_RN_EA : R_MOVES_EA_RN, kind);
            return;
        }
        static const int16_t dn[8] = {R_ORI_DATA_DN, R_ANDI_DATA_DN, R_SUBI_DATA_DN, R_ADDI_DATA_DN, -1,
                                     R_EORI_DATA_DN, R_CMPI_DATA_EA, -1};
        static const int16_t mm[8] = {R_ORI_DATA_MEM, R_ANDI_DATA_MEM, R_SUBI_DATA_MEM, R_ADDI_DATA_MEM, -1,
                                     R_EORI_DATA_MEM, R_CMPI_DATA_EA, -1};
        if (dn[k] < 0) break;
        instrRow020(s, mem ? mm[k] : dn[k], kind, sz == 2);
        return;
    }
    case 0x1:
    case 0x2:
    case 0x3: { // MOVE, MOVEA
        const int size = (op >> 12) == 1 ? 1 : (op >> 12) == 3 ? 2 : 4;
        const int dmode = (op >> 6) & 7, dreg = (op >> 9) & 7;
        int src;
        if (mode <= 1) {
            src = 0; // Rn
        } else if (mode == 7 && reg == 4) {
            src = size == 4 ? 2 : 1;
        } else {
            const int k = eaKind020(mode, reg, size, 0);
            src = k <= EK_AL ? k + 1 : k - 1; // (An) to (xxx).L from 3, (d8,An,Xn) on from 9
        }
        const int k = eaKind020(dmode, dreg, size, indexedMode020(mode, reg) ? 1 : 0);
        s.add(move020[src][k <= EK_AL ? k : k - 2]); // Dn, An, (An) to (xxx).L; (d8,An,Xn) on from 8
        return;
    }
    case 0x4:
        switch (op) {
        case 0x4afc: s.addRow(R_ILLEGAL_INSTRUCTION); return;
        case 0x4e70: s.addRow(R_RESET_INSTRUCTION); return;
        case 0x4e71: s.addRow(R_NOP); return;
        case 0x4e72: s.addRow(R_STOP); return;
        case 0x4e73: { // RTE: var = the format of the frame
            static const int16_t rows[16] = {R_RTE_NORMAL, R_RTE_THROWAWAY, R_RTE_SIX_WORD, -1, -1, -1, -1, -1,
                                            -1, R_RTE_COPROCESSOR, R_RTE_SHORT_FAULT, R_RTE_LONG_FAULT, -1, -1, -1, -1};
            if (rows[t.var & 15] < 0) break;
            s.addRow(rows[t.var & 15]);
            return;
        }
        case 0x4e74: s.addRow(R_RTD); return;
        case 0x4e75: s.addRow(R_RTS); return;
        case 0x4e76: s.addRow(R_TRAPV_NO_TRAP); return;
        case 0x4e77: s.addRow(R_RTR); return;
        case 0x4e7a: s.addRow(R_MOVEC_CR_RN); return;
        case 0x4e7b: s.addRow(R_MOVEC_RN_CR); return;
        }
        switch (op & 0xfff8) {
        case 0x4848: s.addRow(R_BKPT); return;
        case 0x4808: s.addRow(R_LINK_L); return;
        case 0x4840: s.addRow(R_SWAP_RX_RY); return;
        case 0x4880: // EXT.W
        case 0x48c0: // EXT.L
        case 0x49c0: s.addRow(R_EXT_DN); return; // EXTB.L
        case 0x4e50: s.addRow(R_LINK_W); return;
        case 0x4e58: s.addRow(R_UNLK); return;
        case 0x4e60:
        case 0x4e68: s.addRow(R_MOVE_USP); return;
        }
        if ((op & 0xfff0) == 0x4e40) {
            s.addRow(R_TRAP_N);
            return;
        }
        if ((op & 0xf140) == 0x4100) { // CHK.W, CHK.L
            instrRow020(s, R_CHK, kind);
            return;
        }
        if ((op & 0xf1c0) == 0x41c0) {
            instrRow020(s, R_LEA, kind);
            return;
        }
        if ((op & 0xff80) == 0x4c00) { // MULx.L, DIVx.L: var = signed
            instrRow020(s, !(op & 0x40) ? R_MUL_L_EA_DN : t.var ? R_DIVS_L_EA_DN : R_DIVU_L_EA_DN, kind);
            return;
        }
        if ((op & 0xff80) == 0x4e80) {
            instrRow020(s, (op & 0x40) ? R_JMP : R_JSR, kind);
            return;
        }
        if ((op & 0xfb80) == 0x4880) { // MOVEM: n registers
            const bool toReg = (op & 0x0400) != 0;
            instrRow020(s, toReg ? R_MOVEM_EA_RL : R_MOVEM_RL_EA, kind);
            s.add(perN020[toReg ? N_MOVEM_EA_RL : N_MOVEM_RL_EA], t.n);
            return;
        }
        switch (op & 0xffc0) {
        case 0x40c0: // MOVE from SR
        case 0x42c0: // MOVE from CCR
            instrRow020(s, mem ? R_MOVE_PSW_MEM : R_MOVE_PSW_RN, kind);
            return;
        case 0x44c0: instrRow020(s, R_MOVE_EA_CCR, kind); return;
        case 0x46c0: instrRow020(s, R_MOVE_EA_SR, kind); return;
        case 0x4840: instrRow020(s, R_PEA, kind); return;
        case 0x4800: instrRow020(s, mem ? R_NEG_MEM : R_NBCD_DN, kind); return; // NBCD in memory: as NEG
        case 0x4ac0: instrRow020(s, mem ? R_TAS_MEM : R_TAS_DN, kind); return;
        }
        if ((op & 0xff00) == 0x4a00) {
            instrRow020(s, R_TST_EA, kind);
            return;
        }
        if ((op & 0xf900) == 0x4000) { // NEGX, CLR, NEG, NOT
            static const uint8_t dn[4] = {R_NEGX_DN, R_CLR_DN, R_NEG_DN, R_NOT_DN};
            static const uint8_t mm[4] = {R_NEGX_MEM, R_CLR_MEM, R_NEG_MEM, R_NOT_MEM};
            const int k = (op >> 9) & 3;
            instrRow020(s, mem ? mm[k] : dn[k], kind);
            return;
        }
        break;
    case 0x5:
        if (sz == 3) {
            if (mode == 1) { // DBcc: the condition and the count as the instruction left them
                if (cond((op >> 8) & 15))
                    s.addRow(R_DBCC_CC_TRUE);
                else
                    s.addRow((d_[reg] & 0xffff) == 0xffff ? R_DBCC_CC_FALSE_COUNT_EXPIRED
                                                          : R_DBCC_CC_FALSE_COUNT_NOT_EXPIRED);
                return;
            }
            if (mode == 7 && reg >= 2) { // TRAPcc without the trap
                s.addRow(reg == 4 ? R_TRAPCC_NO_TRAP : reg == 2 ? R_TRAPCC_W_NO_TRAP : R_TRAPCC_L_NO_TRAP);
                return;
            }
            instrRow020(s, mem ? R_SCC_MEM : R_SCC_DN, kind);
            return;
        }
        if (op & 0x100)
            instrRow020(s, mode <= 1 ? R_SUBQ_DATA_RN : R_SUBQ_DATA_MEM, kind);
        else
            instrRow020(s, mode <= 1 ? R_ADDQ_DATA_RN : R_ADDQ_DATA_MEM, kind);
        return;
    case 0x6: { // Bcc, BRA, BSR: the condition as the instruction tested it
        const int cc = (op >> 8) & 15;
        if (cc == 1) {
            s.addRow(R_BSR);
        } else if (cc == 0 || cond(cc)) {
            s.addRow(R_BCC_TAKEN);
        } else {
            const int d = op & 0xff;
            s.addRow(d == 0 ? R_BCC_W_NOT_TAKEN : d == 0xff ? R_BCC_L_NOT_TAKEN : R_BCC_B_NOT_TAKEN);
        }
        return;
    }
    case 0x7: s.addRow(R_MOVEQ_DATA_DN); return;
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd: {
        const int line = op >> 12, opmode = (op >> 6) & 7;
        if (opmode == 3 || opmode == 7) {
            int row;
            if (line == 0x8)
                row = opmode == 7 ? R_DIVS_W_EA_DN : R_DIVU_W_EA_DN;
            else if (line == 0xc)
                row = R_MUL_W_EA_DN;
            else
                row = line == 0xb ? R_CMPA_EA_AN : line == 0x9 ? R_SUBA_EA_AN : R_ADDA_EA_AN;
            instrRow020(s, row, kind);
            return;
        }
        if (opmode >= 4 && mode <= 1) { // the forms with two registers or two -(An)
            const bool m = mode == 1;
            switch (line) {
            case 0x8:
                if (opmode == 4)
                    s.addRow(m ? R_SBCD_AN_AN : R_SBCD_DN_DN);
                else if (opmode == 5)
                    s.addRow(m ? R_PACK_AN_AN_DATA : R_PACK_DN_DN_DATA);
                else
                    s.addRow(m ? R_UNPK_AN_AN_DATA : R_UNPK_DN_DN_DATA);
                return;
            case 0xc:
                s.addRow(opmode == 4 ? (m ? R_ABCD_AN_AN : R_ABCD_DN_DN) : R_EXG_RY_RX);
                return;
            case 0xb:
                if (m) {
                    s.addRow(R_CMPM_AN_AN);
                    return;
                }
                break; // EOR Dn,Dn
            default:
                s.addRow(line == 0x9 ? (m ? R_SUBX_AN_AN : R_SUBX_DN_DN) : (m ? R_ADDX_AN_AN : R_ADDX_DN_DN));
                return;
            }
        }
        const bool toEa = opmode >= 4;
        int row;
        switch (line) {
        case 0x8: row = toEa ? R_OR_DN_EA : R_OR_EA_DN; break;
        case 0x9: row = toEa ? R_SUB_DN_EA : R_SUB_EA_DN; break;
        case 0xb: row = toEa ? (mem ? R_EOR_DN_MEM : R_EOR_DN_DN) : R_CMP_EA_DN; break;
        case 0xc: row = toEa ? R_AND_DN_EA : R_AND_EA_DN; break;
        default: row = toEa ? R_ADD_DN_EA : R_ADD_EA_DN; break;
        }
        instrRow020(s, row, kind);
        return;
    }
    case 0xe: {
        if ((op & 0xf8c0) == 0xe8c0) { // bit fields: var = 5 bytes in memory
            static const uint8_t dn[8] = {R_BFTST_DN, R_BFEXTU_DN, R_BFCHG_DN, R_BFEXTS_DN,
                                          R_BFCLR_DN, R_BFFFO_DN, R_BFSET_DN, R_BFINS_DN};
            static const uint8_t lt5[8] = {R_BFTST_MEM_LT5_BYTES, R_BFEXTU_MEM_LT5_BYTES, R_BFCHG_MEM_LT5_BYTES,
                                           R_BFEXTS_MEM_LT5_BYTES, R_BFCLR_MEM_LT5_BYTES, R_BFFFO_MEM_LT5_BYTES,
                                           R_BFSET_MEM_LT5_BYTES, R_BFINS_MEM_LT5_BYTES};
            static const uint8_t b5[8] = {R_BFTST_MEM_5_BYTES, R_BFEXTU_MEM_5_BYTES, R_BFCHG_MEM_5_BYTES,
                                          R_BFEXTS_MEM_5_BYTES, R_BFCLR_MEM_5_BYTES, R_BFFFO_MEM_5_BYTES,
                                          R_BFSET_MEM_5_BYTES, R_BFINS_MEM_5_BYTES};
            const int k = (op >> 8) & 7;
            if (!mem)
                s.addRow(dn[k]);
            else
                instrRow020(s, t.var ? b5[k] : lt5[k], kind);
            return;
        }
        const bool left = (op & 0x100) != 0;
        if (sz == 3) { // memory, by 1
            static const uint8_t l[4] = {R_ASL_MEM_BY_1, R_LSL_MEM_BY_1, R_ROXD_MEM_BY_1, R_ROL_MEM_BY_1};
            static const uint8_t r[4] = {R_ASR_MEM_BY_1, R_LSR_MEM_BY_1, R_ROXD_MEM_BY_1, R_ROR_MEM_BY_1};
            const int type = (op >> 9) & 3;
            instrRow020(s, left ? l[type] : r[type], kind);
            return;
        }
        const bool dynamic = (op & 0x20) != 0;
        switch ((op >> 3) & 3) {
        case 0: s.addRow(left ? R_ASL_DN : R_ASR_DN); return;
        case 1:
            if (dynamic)
                s.addRow(left ? R_LSL_DN_DYNAMIC : R_LSR_DN_DYNAMIC);
            else
                s.addRow(left ? R_LSL_DN_STATIC : R_LSR_DN_STATIC);
            return;
        case 2: s.addRow(left ? R_ROXL_DN : R_ROXR_DN); return;
        default: s.addRow(left ? R_ROL_DN : R_ROR_DN); return;
        }
    }
    case 0xa: s.addRow(R_A_LINE_TRAP); return;
    case 0xf: s.addRow(R_F_LINE_TRAP); return;
    }
    s.known = false;
}

} // namespace detail
} // namespace m68k
