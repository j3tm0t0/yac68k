// The MC68020's instruction timing (M10.10): Core<MODEL> with MODEL >= 2 (included from m68k_core.inc). The 68030,
// 68040 and 68060 have their own, in m68030_timing.inc, m68040_timing.inc and m68060_timing.inc; here only the start
// of a unit is for them too.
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
// clock unless the overlap took it all (UM 8-5: ADD #2 takes 0): every row and MOVE cell has a cache case of 1 or more
// (gen.py checks it), and a unit without a row takes 1 or more. Every row with a write has a best case above 0, so
// time advances over any two units.
//
// Cases the tables do not give, and the choices made here (README, "MC68020"):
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
// - A unit without a row takes 3 clocks for each of its bus cycles, and at least 1 clock: RTE with a frame format that
//   has no row (and its format error). A coprocessor instruction (UM section 8 has no row for them) takes the clocks of
//   src/m68020_cop.inc, which pass during its dialog. RTE takes the row of the frame that ends it, plus RTE
//   (Throwaway) for each throwaway frame before it (the footnote of UM 8-40).
// - Outside a unit (reset, a halted or stopped CPU), a bus cycle takes 4 clocks and internal steps their clocks.

namespace m68k {
namespace detail {

// A table cell in one word, so that a sum of cells is a sum of words: the clocks of the best case, the cache case and
// the worst case (12 bits each), the prefetches of the worst case (8 bits) and the reads and writes of the cache case
// (12 bits). No sum in the tables comes near these limits
static constexpr uint64_t T020(unsigned bc, unsigned cc, unsigned wc, unsigned r, unsigned p, unsigned w) {
    return (uint64_t)bc | (uint64_t)cc << 12 | (uint64_t)wc << 24 | (uint64_t)p << 36 | (uint64_t)(r + w) << 44;
}
static constexpr uint64_t NONE_T = 0xfff; // a best case that no instruction has, so that a check finds its use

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
    uint64_t t = 0;
    void add(uint64_t cell, unsigned times = 1) { t += cell * times; }
};

// The effective address tables by footnote (EaTable020) and the size of the immediate (.W, .L)
static const uint64_t noEa020[EK_COUNT] = {};
static const uint64_t* const eaTables020[6][2] = {
    {noEa020, noEa020},           {fetchEa020, fetchEa020}, {fetchImmW020, fetchImmL020},
    {calcEa020, calcEa020},       {calcImmW020, calcImmL020}, {jumpEa020, jumpEa020}};

// The kind of an indexed mode that indexed020() decoded (UM 8-13: B = base, I = index), once it is known valid
template <int MODEL> void Core<MODEL>::noteIndexed020(uint16_t ext, bool pc) {
    if (MODEL == 3) return noteIndexed030(ext); // src/m68030_timing.inc
    if (MODEL == 4) return noteIndexed040(ext, pc); // src/m68040_timing.inc
    if (MODEL == 6) return noteIndexed060(ext); // src/m68060_timing.inc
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

// One bus cycle. Outside a unit (reset, and the cycles of a halted or stopped CPU), 4 clocks and its wait states
template <int MODEL> void Core<MODEL>::busCycle020(int waits, bool write) {
    if (MODEL == 3) return busCycle030(waits, write); // src/m68030_timing.inc
    if (MODEL == 4) return busCycle040(waits, write, 2, false); // src/m68040_timing.inc
    if (MODEL == 6) return busCycle060(waits, write); // src/m68060_timing.inc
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
    t.data++;
    if (write)
        t.carryNext = (uint8_t)(waits < 254 ? 1 + waits : 255);
    else
        t.carryNext = 0;
}

template <int MODEL> void Core<MODEL>::beginTiming020() {
    Timing020& t = t020_;
    t.data = t.fetchLongs = t.fetchCycles = 0;
    t.exc = t.row = -1;
    t.ixCount = 0;
    t.carryNext = 0;
    t.special = t.bkpt = t.fetching = false;
    t.counting = true;
    if (MODEL == 6) beginUnit060();
    if (MODEL == 3) begin030();
}

template <int MODEL> void Core<MODEL>::beginInterrupt020() {
    beginTiming020();
    t020_.row = mflag_ ? R_INTERRUPT_M_STACK : R_INTERRUPT_I_STACK; // the stack in use when the interrupt came
    t020_.special = true;
}

template <int MODEL> void Core<MODEL>::beginTrace020() {
    beginTiming020();
    t020_.row = R_TRACE;
    t020_.special = true;
}

// A group 0 exception: the unit becomes its exception processing. What the ended instruction did is not counted,
// other than the wait states already added. frameB: the $B frame (Bus Cycle Fault (Long)), else $A (Short)
template <int MODEL> void Core<MODEL>::faultTiming020(int vector, bool frameB) {
    Timing020& t = t020_;
    // 68060: the bus cycles of the unit that it stops, the failed one too, took their time (README); after a unit that
    // ended, charge060() cleared t.data
    if (MODEL != 6) t.data = 0;
    // CAS, TAS, MOVE16
    if (MODEL == 6 && unit060_->time_.own) t.data = (uint16_t)(t.data + unit060_->time_.ownBase);
    t.fetchLongs = t.fetchCycles = 0;
    t.carryNext = 0;
    t.fetching = false;
    t.exc = (int16_t)vector;
    // -1: also a group 0 exception on the frame or vector of an interrupt or trace does not keep the row of that one
    t.row = frameB ? (int16_t)R_BUS_CYCLE_FAULT_LONG : (int16_t)-1;
    t.bkpt = false;
    t.special = t.counting = true;
    if (MODEL == 6) beginUnit060();
    if (MODEL == 3) begin030();
}

// Timing020::row: no row, and clocks of a dialog with a coprocessor have passed in this unit (copPass())
static constexpr int16_t COP_PASSED = -2;
static constexpr uint64_t UNKNOWN_T = ~(uint64_t)0; // the time of a unit without a row

// The end of a unit: its time, less the wait states already in cycles_. v: the sum of its cells, or UNKNOWN_T
template <int MODEL> void Core<MODEL>::chargeUnit020(uint64_t v) {
    if (v != UNKNOWN_T) {
        chargeRow020(v);
        return;
    }
    // No row: the bus cycles alone (there are some: the coprocessor's registers, RTE's frame)
    endUnit020(3 * (int64_t)(t020_.data + t020_.fetchCycles));
}

// A double fault ends the unit (group0()): the tables have no row for that, so its bus cycles so far count, 3 clocks
// each (68030: 2), and at least 1 clock: time goes on in every step
template <int MODEL> void Core<MODEL>::endHalted020() {
    if (MODEL == 3) return chargeUnknown030(); // src/m68030_timing.inc
    chargeUnit020(UNKNOWN_T);
}

// The end of a unit with a row, whose cells sum to v
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::chargeRow020(uint64_t v) {
    const Timing020& t = t020_;
    const int bc = (int)(v & 0xfff), cc = (int)(v >> 12 & 0xfff);
    int64_t total = cc;
    // The prefetches that went to the Bus, each with its share of the worst case's extra time
    if (t.fetchLongs) {
        const int wc = (int)(v >> 24 & 0xfff), p = (int)(v >> 36 & 0xff);
        if (p > 0 && wc > cc) total += (int64_t)(wc - cc) * t.fetchLongs / p;
        if (t.fetchCycles > t.fetchLongs) total += 3 * (int64_t)(t.fetchCycles - t.fetchLongs);
    }
    const int data = t.data, rw = (int)(v >> 44 & 0xfff);
    if (data > rw) total += 3 * (int64_t)(data - rw);
    total -= t.carry;
    if (total < bc) total = bc;
    endUnit020(total);
}

// Without overlap, at least 1 clock: the cache case of every row is 1 or more. A unit with a write has a best case
// above 0 in every row, so time always advances over two units
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::endUnit020(int64_t total) {
    Timing020& t = t020_;
    cycles_ += (uint64_t)total;
    t.carry = t.carryNext;
    t.counting = false;
}

// The end of an instruction (execOne()): the usual cases here (quickTime020()), the others in finishTiming020()
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::endInstr020() {
    if (MODEL == 3) return endInstr030(); // src/m68030_timing.inc
    if (MODEL == 4) return endInstr040();
    if (MODEL == 6) return endInstr060(factOf060(t020_.op));
    uint64_t v;
    if (t020_.special || !quickTime020(t020_.op, v))
        finishTiming020();
    else
        chargeRow020(v);
}

template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::finishTiming020() {
    if (MODEL == 3) return finishTiming030();
    if (MODEL == 4) return finishTiming040();
    if (MODEL == 6) return finishTiming060();
    const Timing020& t = t020_;
    uint64_t v;
    if (t.exc == 2 || t.exc == 3) { // $B: the long row (fault020()), $A the short one
        v = instr020[t.row == R_BUS_CYCLE_FAULT_LONG ? R_BUS_CYCLE_FAULT_LONG : R_BUS_CYCLE_FAULT_SHORT];
    } else if (t.row >= 0) {
        v = instr020[t.row];
    } else if (t.exc >= 0) {
        v = exceptionTime020(t.exc, t.op);
    } else {
        v = rowTime020(t.op);
    }
    if (t.bkpt && v != UNKNOWN_T) v += instr020[R_BKPT];
    chargeUnit020(v);
}

// The rows of an exception that an instruction took (UM 8-39)
template <int MODEL> uint64_t Core<MODEL>::exceptionTime020(int vector, uint16_t op) {
    switch (vector) {
    case 4: return instr020[R_ILLEGAL_INSTRUCTION];
    case 8: return instr020[R_PRIVILEGE_VIOLATION];
    case 10: return instr020[R_A_LINE_TRAP];
    case 11: return instr020[R_F_LINE_TRAP];
    case 7:
        if (op >= 0xf000) return UNKNOWN_T; // cpTRAPcc: a coprocessor instruction, without a row
        if (op == 0x4e76) return instr020[R_TRAPV_TRAP];
        switch (op & 7) { // TRAPcc: 4 no operand, 2 word, 3 long
        case 4: return instr020[R_TRAPCC_TRAP];
        case 2: return instr020[R_TRAPCC_W_TRAP];
        default: return instr020[R_TRAPCC_L_TRAP];
        }
    }
    if ((vector & ~15) == 32) return instr020[R_TRAP_N]; // TRAP #0 to #15
    // Taken by an instruction after it started (CHK, CHK2, division by zero, the format error): its time and the
    // trap time of TRAPcc
    const uint64_t v = rowTime020(op);
    return v == UNKNOWN_T ? v : v + instr020[R_TRAPCC_TRAP];
}

// The row of the instruction op, found once per opcode when the opcode table is built (buildTable()): a row of
// instr020, or one of these codes for instructions whose row depends on what they did; with T_IMM_EA if an immediate
// operand in its effective address is a long word, T_IMM_L if its footnote's immediate table is that of .L
enum TimeCode020 {
    S_MOVE = R_COUNT, // move020
    S_BCC,            // Bcc: taken or not
    S_DBCC,
    S_CAS,  // Z: the comparison succeeded
    S_CAS2,
    S_CMP2,  // var: CHK2
    S_MOVES, // var: to memory
    S_DIVL,  // var: signed
    S_MOVEM_R,
    S_MOVEM_M, // n registers
    S_BF,      // var: 5 bytes
    S_CALLM,   // var, n
    S_RTM,     // var: type $01
    S_RTE,     // var: the format
    S_UNKNOWN, // no row: the coprocessor instructions (UM section 8 has none); the bus cycles alone
    T_IMM_EA = 0x100,
    T_IMM_L = 0x200
};
static_assert(S_UNKNOWN < 256, "rows and codes fit a byte");

template <int MODEL> uint16_t Core<MODEL>::classify020(uint16_t op) {
    if (MODEL == 3) return classify030(op);
    if (MODEL == 4) return classify040(op);
    if (MODEL == 6) return classify060(op);
    const int mode = (op >> 3) & 7, reg = op & 7;
    const int sz = (op >> 6) & 3;
    const bool mem = mode >= 2;
    const int immEa = sz == 2 ? T_IMM_EA : 0; // the size in bits 7-6
    switch (op >> 12) {
    case 0x0: {
        if ((op & 0x0138) == 0x0108) { // MOVEP
            const bool lng = (op & 0x40) != 0;
            return (op & 0x80) ? (lng ? R_MOVEP_L_DN_D16_AN : R_MOVEP_W_DN_D16_AN)
                               : (lng ? R_MOVEP_L_D16_AN_DN : R_MOVEP_W_D16_AN_DN);
        }
        if (op & 0x0100) { // BTST, BCHG, BCLR, BSET Dn,<ea>
            static const uint8_t dn[4] = {R_BTST_DN_DN, R_BCHG_DN_DN, R_BCLR_DN_DN, R_BSET_DN_DN};
            static const uint8_t mm[4] = {R_BTST_DN_MEM, R_BCHG_DN_MEM, R_BCLR_DN_MEM, R_BSET_DN_MEM};
            return mem ? mm[sz] : dn[sz]; // BTST Dn,#<data>: the byte immediate as a word
        }
        const int k = (op >> 9) & 7;
        if (k == 4) { // BTST, BCHG, BCLR, BSET #,<ea>
            static const uint8_t dn[4] = {R_BTST_DATA_DN, R_BCHG_DATA_DN, R_BCLR_DATA_DN, R_BSET_DATA_DN};
            static const uint8_t mm[4] = {R_BTST_DATA_MEM, R_BCHG_DATA_MEM, R_BCLR_DATA_MEM, R_BSET_DATA_MEM};
            return mem ? mm[sz] : dn[sz];
        }
        if ((op & 0xbf) == 0x3c) { // ORI, ANDI, EORI to CCR / SR
            const bool sr = (op & 0x40) != 0;
            return k == 0 ? (sr ? R_ORI_TO_SR : R_ORI_TO_CCR)
                          : k == 1 ? (sr ? R_ANDI_TO_SR : R_ANDI_TO_CCR) : (sr ? R_EORI_TO_SR : R_EORI_TO_CCR);
        }
        if (sz == 3) {
            if (k >= 5) return (op & 0x3f) == 0x3c ? S_CAS2 : S_CAS;
            if (k == 3) return mode <= 1 ? S_RTM : S_CALLM;
            return S_CMP2;
        }
        if (k == 7) return S_MOVES;
        // k is 0 to 3, 5 or 6 here (4 and 7 returned above)
        static const int16_t dn[8] = {R_ORI_DATA_DN, R_ANDI_DATA_DN, R_SUBI_DATA_DN, R_ADDI_DATA_DN, 0,
                                      R_EORI_DATA_DN, R_CMPI_DATA_EA, 0};
        static const int16_t mm[8] = {R_ORI_DATA_MEM, R_ANDI_DATA_MEM, R_SUBI_DATA_MEM, R_ADDI_DATA_MEM, 0,
                                      R_EORI_DATA_MEM, R_CMPI_DATA_EA, 0};
        return (uint16_t)((mem ? mm[k] : dn[k]) | (sz == 2 ? T_IMM_L | T_IMM_EA : 0)); // CMPI #,#: PC-relative only
    }
    case 0x1:
    case 0x2:
    case 0x3: return (uint16_t)(S_MOVE | ((op >> 12) == 2 ? T_IMM_EA : 0));
    case 0x4:
        switch (op) {
        case 0x4afc: return R_ILLEGAL_INSTRUCTION;
        case 0x4e70: return R_RESET_INSTRUCTION;
        case 0x4e71: return R_NOP;
        case 0x4e72: return R_STOP;
        case 0x4e73: return S_RTE;
        case 0x4e74: return R_RTD;
        case 0x4e75: return R_RTS;
        case 0x4e76: return R_TRAPV_NO_TRAP;
        case 0x4e77: return R_RTR;
        case 0x4e7a: return R_MOVEC_CR_RN;
        case 0x4e7b: return R_MOVEC_RN_CR;
        }
        switch (op & 0xfff8) {
        case 0x4848: return R_BKPT;
        case 0x4808: return R_LINK_L;
        case 0x4840: return R_SWAP_RX_RY;
        case 0x4880: // EXT.W
        case 0x48c0: // EXT.L
        case 0x49c0: return R_EXT_DN; // EXTB.L
        case 0x4e50: return R_LINK_W;
        case 0x4e58: return R_UNLK;
        case 0x4e60:
        case 0x4e68: return R_MOVE_USP;
        }
        if ((op & 0xfff0) == 0x4e40) return R_TRAP_N;
        if ((op & 0xf140) == 0x4100) return (uint16_t)(R_CHK | ((op & 0x80) ? 0 : T_IMM_EA)); // CHK.W 0x180, .L 0x100
        if ((op & 0xf1c0) == 0x41c0) return R_LEA;
        if ((op & 0xffc0) == 0x4c00) return R_MUL_L_EA_DN | T_IMM_EA; // MULU.L, MULS.L (the extension word: .W)
        if ((op & 0xffc0) == 0x4c40) return S_DIVL | T_IMM_EA;
        if ((op & 0xff80) == 0x4e80) return (op & 0x40) ? R_JMP : R_JSR;
        if ((op & 0xfb80) == 0x4880) return (op & 0x0400) ? S_MOVEM_R : S_MOVEM_M;
        switch (op & 0xffc0) {
        case 0x40c0: // MOVE from SR
        case 0x42c0: // MOVE from CCR
            return mem ? R_MOVE_PSW_MEM : R_MOVE_PSW_RN;
        case 0x44c0: return R_MOVE_EA_CCR;
        case 0x46c0: return R_MOVE_EA_SR;
        case 0x4840: return R_PEA;
        case 0x4800: return mem ? R_NEG_MEM : R_NBCD_DN; // NBCD in memory: as NEG
        case 0x4ac0: return mem ? R_TAS_MEM : R_TAS_DN;
        }
        if ((op & 0xff00) == 0x4a00) return (uint16_t)(R_TST_EA | immEa);
        if ((op & 0xf900) == 0x4000) { // NEGX, CLR, NEG, NOT
            static const uint8_t dn[4] = {R_NEGX_DN, R_CLR_DN, R_NEG_DN, R_NOT_DN};
            static const uint8_t mm[4] = {R_NEGX_MEM, R_CLR_MEM, R_NEG_MEM, R_NOT_MEM};
            const int k = (op >> 9) & 3;
            return mem ? mm[k] : dn[k];
        }
        return S_UNKNOWN;
    case 0x5:
        if (sz == 3) {
            if (mode == 1) return S_DBCC;
            if (mode == 7 && reg >= 2) // TRAPcc without the trap (a trap: exceptionTime020)
                return reg == 4 ? R_TRAPCC_NO_TRAP : reg == 2 ? R_TRAPCC_W_NO_TRAP : R_TRAPCC_L_NO_TRAP;
            return mem ? R_SCC_MEM : R_SCC_DN;
        }
        if (op & 0x100) return mode <= 1 ? R_SUBQ_DATA_RN : R_SUBQ_DATA_MEM;
        return mode <= 1 ? R_ADDQ_DATA_RN : R_ADDQ_DATA_MEM;
    case 0x6: {
        const int cc = (op >> 8) & 15;
        if (cc == 1) return R_BSR;
        if (cc == 0) return R_BCC_TAKEN; // BRA
        return S_BCC;
    }
    case 0x7: return R_MOVEQ_DATA_DN;
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd: {
        const int line = op >> 12, opmode = (op >> 6) & 7;
        if (opmode == 3 || opmode == 7) {
            if (line == 0x8) return opmode == 7 ? R_DIVS_W_EA_DN : R_DIVU_W_EA_DN;
            if (line == 0xc) return R_MUL_W_EA_DN;
            const int row = line == 0xb ? R_CMPA_EA_AN : line == 0x9 ? R_SUBA_EA_AN : R_ADDA_EA_AN;
            return (uint16_t)(row | (opmode == 7 ? T_IMM_EA : 0));
        }
        if (opmode >= 4 && mode <= 1) { // the forms with two registers or two -(An)
            const bool m = mode == 1;
            switch (line) {
            case 0x8:
                if (opmode == 4) return m ? R_SBCD_AN_AN : R_SBCD_DN_DN;
                if (opmode == 5) return m ? R_PACK_AN_AN_DATA : R_PACK_DN_DN_DATA;
                return m ? R_UNPK_AN_AN_DATA : R_UNPK_DN_DN_DATA;
            case 0xc: return opmode == 4 ? (m ? R_ABCD_AN_AN : R_ABCD_DN_DN) : R_EXG_RY_RX;
            case 0xb:
                if (m) return R_CMPM_AN_AN;
                break; // EOR Dn,Dn
            default: return line == 0x9 ? (m ? R_SUBX_AN_AN : R_SUBX_DN_DN) : (m ? R_ADDX_AN_AN : R_ADDX_DN_DN);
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
        return (uint16_t)(row | immEa);
    }
    case 0xe: {
        if ((op & 0xf8c0) == 0xe8c0) { // bit fields
            static const uint8_t dn[8] = {R_BFTST_DN, R_BFEXTU_DN, R_BFCHG_DN, R_BFEXTS_DN,
                                          R_BFCLR_DN, R_BFFFO_DN, R_BFSET_DN, R_BFINS_DN};
            if (mem) return S_BF;
            return dn[(op >> 8) & 7];
        }
        const bool left = (op & 0x100) != 0;
        if (sz == 3) { // memory, by 1
            static const uint8_t l[4] = {R_ASL_MEM_BY_1, R_LSL_MEM_BY_1, R_ROXD_MEM_BY_1, R_ROL_MEM_BY_1};
            static const uint8_t r[4] = {R_ASR_MEM_BY_1, R_LSR_MEM_BY_1, R_ROXD_MEM_BY_1, R_ROR_MEM_BY_1};
            const int type = (op >> 9) & 3;
            return left ? l[type] : r[type];
        }
        const bool dynamic = (op & 0x20) != 0;
        switch ((op >> 3) & 3) {
        case 0: return left ? R_ASL_DN : R_ASR_DN;
        case 1:
            if (dynamic) return left ? R_LSL_DN_DYNAMIC : R_LSR_DN_DYNAMIC;
            return left ? R_LSL_DN_STATIC : R_LSR_DN_STATIC;
        case 2: return left ? R_ROXL_DN : R_ROXR_DN;
        default: return left ? R_ROL_DN : R_ROR_DN;
        }
    }
    case 0xa: return R_A_LINE_TRAP;
    default: return S_UNKNOWN; // 0xf (every other value of op >> 12 has its case): the coprocessor instructions
    }
}

// The kinds of the effective address modes other than the indexed ones and the immediate, by mode and register
static const uint8_t eaKinds020[64] = {
    EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN,
    EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI,
    EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI,
    EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_AW, EK_AL, EK_DI, EK_IX8, EK_IMMW, EK_IMMW,
    EK_IMMW, EK_IMMW};

// The kind of the effective address field in bits 5-0 of f. slot: how many indexed modes come before it in the
// instruction; immLong: an immediate operand is a long word
template <int MODEL> int Core<MODEL>::eaKind020(int f, int slot, bool immLong) const {
    const int k = eaKinds020[f & 63];
    if (k == EK_IX8) return t020_.ixKind[slot]; // noteIndexed020() recorded it when the handler took the address
    if (k == EK_IMMW && immLong) return EK_IMML;
    return k;
}

static inline bool indexedMode020(int f) { return eaKinds020[f & 63] == EK_IX8; }

// quickTime020(): an entry's selector (bits 63-56 of timeEntry_) names the effective address table of its row's
// footnote, with the size of its immediates: 1 + ((footnote - 1) * 2 + T_IMM_L) * 2 + T_IMM_EA, 0 for none. Selectors 13
// to 16 (EA_CALC_IMM) are never made: the rows with that footnote (MOVEM, MOVES, bit fields in memory, CAS) depend on
// what the instruction did, and take SEL_SLOW. The other selectors: MOVE (.W / .L immediate), Bcc, DBcc and the others,
// which rowTime020() finds
enum { SEL_MOVE_W = 21, SEL_MOVE_L, SEL_BCC, SEL_DBCC, SEL_SLOW };
static constexpr uint64_t SEL_BITS = (uint64_t)0xff << 56; // the selector in an entry (timeEntry_); T020() uses 56 bits
// The kinds by bits 5-0, with a word and with a long immediate as the effective address (T_IMM_EA: bit 0 of the
// selector - 1); EK_IX8, an indexed mode, is found by rowTime020()
static const uint8_t eaSelKinds020[2][64] = {
    {EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN,
     EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI,
     EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI,
     EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_AW, EK_AL, EK_DI, EK_IX8, EK_IMMW, EK_IMMW,
     EK_IMMW, EK_IMMW},
    {EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_DN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN, EK_AN,
     EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_AI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI, EK_PI,
     EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_PD, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI, EK_DI,
     EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_IX8, EK_AW, EK_AL, EK_DI, EK_IX8, EK_IMML, EK_IMML,
     EK_IMML, EK_IMML}};
// The cells by selector (as eaTables020, named directly so that the table needs no constructor at run time)
static const uint64_t* const eaSelCells020[21] = {
    noEa020,      fetchEa020,   fetchEa020,   fetchEa020,   fetchEa020,  fetchImmW020, fetchImmW020,
    fetchImmL020, fetchImmL020, calcEa020,    calcEa020,    calcEa020,   calcEa020,    calcImmW020,
    calcImmW020,  calcImmL020,  calcImmL020,  jumpEa020,    jumpEa020,   jumpEa020,    jumpEa020};
static_assert(EA_FETCH == 1 && EA_JUMP == 5, "the selectors follow the footnotes");
// MOVE: the row of move020 by the source's bits 5-0 (mode, register; with a word or a long immediate), the column by
// the destination's bits 11-6 (register, mode); NO for an indexed mode. Rows: Rn 0, #<data>.B/W 1, #<data>.L 2, (An)
// 3 to (xxx).L 8, (d16,PC) as (d16,An); columns: Dn 0, An 1, (An) 2 to (xxx).L 7 (mode 7 with registers 2 to 7 is
// no destination of MOVE)
static constexpr uint8_t NO = 0x80;
static const uint8_t moveSrc020[2][64] = {
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3,  3,  3,  3,  3,  3,  3,  3,  4, 4, 4, 4,  4, 4, 4, 4,
     5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, NO, NO, NO, NO, NO, NO, NO, NO, 7, 8, 6, NO, 1, 1, 1, 1},
    {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 3,  3,  3,  3,  3,  3,  3,  3,  4, 4, 4, 4,  4, 4, 4, 4,
     5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, NO, NO, NO, NO, NO, NO, NO, NO, 7, 8, 6, NO, 2, 2, 2, 2}};
static const uint8_t moveDst020[64] = {0, 1, 2, 3, 4, 5, NO, 6, 0, 1, 2, 3, 4, 5, NO, 7, 0, 1, 2, 3, 4, 5, NO, 5,
                                       0, 1, 2, 3, 4, 5, NO, NO, 0, 1, 2, 3, 4, 5, NO, 6, 0, 1, 2, 3, 4, 5, NO, 6,
                                       0, 1, 2, 3, 4, 5, NO, 6, 0, 1, 2, 3, 4, 5, NO, 6};

static constexpr uint64_t response020 = T020(5, 5, 5, 0, 0, 0); // a read of the response CIR

// The time of the instruction op from the tables, with its effective addresses: the sum of the cells, or UNKNOWN_T
template <int MODEL> YAC68K_ALWAYS_INLINE uint64_t Core<MODEL>::rowTime020(uint16_t op) {
    const uint16_t code = timeRows_[index_[op]];
    const int row = code & 0xff;
    if (row >= R_COUNT) return specialTime020(op, code);
    uint64_t v = instr020[row];
    const int mark = instrEa020[row];
    if (mark != EA_NONE) v += eaTables020[mark][(code & T_IMM_L) != 0][eaKind020(op, 0, (code & T_IMM_EA) != 0)];
    return v;
}

// The usual cases of rowTime020(), from what noteEntry020() stored for the entry of op: a row and an effective
// address that is not indexed, MOVE without an indexed mode, a Bcc, and a DBcc that branched. jump() sets flow_, so a
// branch taken is one that changed the flow (an exception that it took is in finishTiming020()). False for the others
template <int MODEL> YAC68K_ALWAYS_INLINE bool Core<MODEL>::quickTime020(uint16_t op, uint64_t& v) {
    const uint64_t w = timeEntry_[index_[op]];
    const unsigned sel = (unsigned)(w >> 56);
    if (sel == 0) { // no effective address
        v = w;
        return true;
    }
    if (sel < SEL_MOVE_W) {
        const int k = eaSelKinds020[(sel - 1) & 1][op & 63];
        v = (w & ~SEL_BITS) + eaSelCells020[sel][k];
        return k != EK_IX8;
    }
    if (sel <= SEL_MOVE_L) {
        const unsigned src = moveSrc020[sel - SEL_MOVE_W][op & 63], dst = moveDst020[(op >> 6) & 63];
        if ((src | dst) & NO) return false;
        v = move020[src][dst];
        return true;
    }
    if (sel == SEL_BCC) {
        const int d = op & 0xff;
        v = instr020[flow_ ? R_BCC_TAKEN : d == 0 ? R_BCC_W_NOT_TAKEN : d == 0xff ? R_BCC_L_NOT_TAKEN : R_BCC_B_NOT_TAKEN];
        return true;
    }
    if (sel == SEL_DBCC && flow_) { // the condition false and the count not expired: it branched
        v = instr020[R_DBCC_CC_FALSE_COUNT_NOT_EXPIRED];
        return true;
    }
    return false; // a DBcc that did not branch, and SEL_SLOW
}

// For quickTime020(): the time of the row of an entry, and how the end of its instructions finds their time
template <int MODEL> void Core<MODEL>::noteEntry020(int entry, uint16_t code) {
    if (MODEL == 3) return noteEntry030(entry, code);
    if (MODEL == 4) return noteEntry040(entry, code);
    timeRows_[entry] = code;
    if (MODEL == 6) return; // it has noteFact060()
    const int row = code & 0xff;
    int sel = SEL_SLOW;
    if (row < R_COUNT) {
        const int mark = instrEa020[row];
        sel = mark == EA_NONE ? 0
                              : 1 + ((mark - 1) * 2 + ((code & T_IMM_L) != 0)) * 2 + ((code & T_IMM_EA) != 0);
    } else if (row == S_MOVE) {
        sel = (code & T_IMM_EA) ? SEL_MOVE_L : SEL_MOVE_W;
    } else if (row == S_BCC) {
        sel = SEL_BCC;
    } else if (row == S_DBCC) {
        sel = SEL_DBCC;
    }
    timeEntry_[entry] = (row < R_COUNT ? instr020[row] : 0) | (uint64_t)sel << 56;
}

// The instructions whose row depends on what they did
template <int MODEL> YAC68K_NOINLINE uint64_t Core<MODEL>::specialTime020(uint16_t op, uint16_t code) {
    const Timing020& t = t020_;
    Time020 s;
    int row;
    {
        switch (code & 0xff) {
        case S_MOVE: {
            const bool immLong = (code & T_IMM_EA) != 0;
            const int k = eaKind020(op, 0, immLong);
            const int src = k <= EK_AN ? 0 : k <= EK_AL ? k + 1 : k == EK_IMMW ? 1 : k == EK_IMML ? 2 : k - 1;
            const int d = eaKind020(((op >> 9) & 7) | ((op >> 3) & 0x38), indexedMode020(op) ? 1 : 0, false);
            return move020[src][d <= EK_AL ? d : d - 2]; // Dn, An, (An) to (xxx).L; (d8,An,Xn) on from 8
        }
        case S_BCC: {
            const int d = op & 0xff;
            return instr020[cond((op >> 8) & 15) ? R_BCC_TAKEN
                            : d == 0 ? R_BCC_W_NOT_TAKEN : d == 0xff ? R_BCC_L_NOT_TAKEN : R_BCC_B_NOT_TAKEN];
        }
        case S_DBCC: // the condition and the count as the instruction left them
            if (cond((op >> 8) & 15)) return instr020[R_DBCC_CC_TRUE];
            return instr020[(d_[op & 7] & 0xffff) == 0xffff ? R_DBCC_CC_FALSE_COUNT_EXPIRED
                                                            : R_DBCC_CC_FALSE_COUNT_NOT_EXPIRED];
        case S_CAS: row = flagZ_ ? R_CAS_SUCCESSFUL_COMPARE : R_CAS_UNSUCCESSFUL_COMPARE; break;
        case S_CAS2: row = flagZ_ ? R_CAS2_SUCCESSFUL_COMPARE : R_CAS2_UNSUCCESSFUL_COMPARE; break;
        case S_CMP2: row = t.var ? R_CHK2_EA_RN : R_CMP2_EA_RN; break;
        case S_MOVES: row = t.var ? R_MOVES_RN_EA : R_MOVES_EA_RN; break;
        case S_DIVL: row = t.var ? R_DIVS_L_EA_DN : R_DIVU_L_EA_DN; break;
        case S_MOVEM_R:
            row = R_MOVEM_EA_RL;
            s.add(perN020[N_MOVEM_EA_RL], t.n);
            break;
        case S_MOVEM_M:
            row = R_MOVEM_RL_EA;
            s.add(perN020[N_MOVEM_RL_EA], t.n);
            break;
        case S_BF: {
            static const uint8_t lt5[8] = {R_BFTST_MEM_LT5_BYTES, R_BFEXTU_MEM_LT5_BYTES, R_BFCHG_MEM_LT5_BYTES,
                                           R_BFEXTS_MEM_LT5_BYTES, R_BFCLR_MEM_LT5_BYTES, R_BFFFO_MEM_LT5_BYTES,
                                           R_BFSET_MEM_LT5_BYTES, R_BFINS_MEM_LT5_BYTES};
            static const uint8_t b5[8] = {R_BFTST_MEM_5_BYTES, R_BFEXTU_MEM_5_BYTES, R_BFCHG_MEM_5_BYTES,
                                          R_BFEXTS_MEM_5_BYTES, R_BFCLR_MEM_5_BYTES, R_BFFFO_MEM_5_BYTES,
                                          R_BFSET_MEM_5_BYTES, R_BFINS_MEM_5_BYTES};
            row = t.var ? b5[(op >> 8) & 7] : lt5[(op >> 8) & 7];
            break;
        }
        case S_CALLM: {
            // var: 0 type $00, 1 type $01, 2 and a change of stack, 3 and a copy of n bytes
            static const uint8_t rows[4] = {R_CALLM_TYPE_0, R_CALLM_TYPE_1_SAME_STACK, R_CALLM_TYPE_1_NEW_STACK,
                                            R_CALLM_TYPE_1_STACK_COPY};
            row = rows[t.var & 3];
            if (t.var == 3) s.add(perN020[N_CALLM_TYPE_1_STACK_COPY], t.n);
            break;
        }
        case S_RTM: return instr020[t.var ? R_RTM_TYPE_1 : R_RTM_TYPE_0];
        case S_RTE: {
            // The row of the frame that ends it, and RTE (Throwaway) for each throwaway frame before (UM 8-40: "Add
            // the time for RTE on second stack frame"); a format error has no row
            // (rte020() ends only with $0, $2, $3 (68060), $9, $A or $B, or with the format error: var is then
            // RTE_FORMAT_ERROR). $3 has no row of the 68020: that of $2, as long
            static const int16_t rows[16] = {R_RTE_NORMAL, 0, R_RTE_SIX_WORD, R_RTE_SIX_WORD, 0, 0, 0, 0, 0,
                                             R_RTE_COPROCESSOR, R_RTE_SHORT_FAULT, R_RTE_LONG_FAULT, 0, 0, 0, 0};
            if (t.var > 15) return UNKNOWN_T;
            s.add(instr020[R_RTE_THROWAWAY], t.n);
            // (the read of the response CIR that follows is in this row: UM81 Table 8-24. It has its own time here)
            if (t.var == 9 && t.exc < 0) s.t -= response020;
            row = rows[t.var];
            break;
        }
        default: return UNKNOWN_T; // S_UNKNOWN
        }
    }
    s.t += instr020[row];
    const int mark = instrEa020[row];
    if (mark != EA_NONE) s.t += eaTables020[mark][(code & T_IMM_L) != 0][eaKind020(op, 0, (code & T_IMM_EA) != 0)];
    return s.t;
}

} // namespace detail
} // namespace m68k
