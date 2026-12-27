// The MC68060's instruction timing: Core<MODEL> with MODEL == 6 (included from m68k_core.inc, after m68020_timing.inc).
// The functions of the 68020's timing that the rest of the core calls hand over to those here.
//
// Source: M68060 User's Manual (UM60) section 10. The tables (m68060_timing_data.inc, from tools/timing060) give one
// time per instruction with every access a hit in the ATCs and caches, and section 10.3 what a miss adds. The bus
// cycles that happen are exact (the caches and buffers are modelled); the clocks are approximate, and the manual gives
// nothing to measure them against (no example with a total, unlike those of the 68020 and 68030).
//
// An instruction's time is that of its row, with the effective address calculation where the table says to add it
// (Table 10-5), and these:
//   1. A bus cycle on the path of the instruction (UM60 10.3), with w = 2 + its wait states, the time of a transfer of
//      the 2-1-1-1 memory of 10.2 (4.):
//      - a line of instructions w + x + y + z, x, y and z = 1 + the wait states (10.3.3, the conservative estimate);
//      - a line of data 2 + w; the rest of the line goes on beside the instruction (10.3.4);
//      - a read that is not cached 2 + w, a write that is not buffered 3 + w (10.3.4); an instruction fetch that is
//        not cached as such a read;
//      - a table search 8 + the cycles' w (data) or 10 + (instructions), 6 more for each write and 2 for each read
//        after the third (10.3.1, 10.3.2: those four formulas are this rule for their numbers of cycles).
//      Buffered writes and pushes use the bus beside the instruction: a cycle on the path waits until they are done.
//   2. A misaligned operand in a cached page: 1 clock for a read, 2 for a write or read-modify-write (10.2, 5.).
//   3. An instruction that synchronizes the pipeline (10.2, 6.) waits first until the bus is free.
//   4. Branches (Tables 10-17, 10-18): with the branch cache off (CACR EBC = 0), or without an entry in it, the columns
//      "not predicted"; else as the entry predicts (predict060()).
//   5. A branch that takes 0 clocks is folded on what is before it (10-8: one or two instructions), but not on another
//      branch: then it takes 1. So run() always goes on.
//   6. With PCR ESS set, an instruction that passes the dispatch tests 2 to 6 of 10.1 goes beside the one before and
//      takes 0 clocks (test 1 always passes: 10.2, 2.). Otherwise a register that the dispatch before changed and that
//      it uses for an address stalls it as 10.2 (3.) says (dispatch060()).
// What one instruction leaves for the next (Timing060) is cleared by loadState(), setRegisters(), reset(), a halt, a
// change of model (CpuCore::clearTiming060()) and every exception (finishTiming060()); setCycles() moves the time the
// bus is busy with the counter (CpuCore::moveTiming060()). Cache060State has it: a new field that lives from one
// instruction to the next belongs there too.
// The rows that include their own bus cycles (MOVE16, CPUSH, CAS, TAS memory: their times are for a 2-1-1-1 memory or
// locked cycles) add only the wait states of them. The time of an exception (Table 10-26) includes that of the
// instruction that took it.
//
// What the manual does not give, and the choices here (README, "MC68060"):
// - The stalls take the maxima of 10.2 (3.): "may be incurred" is always. A register counts as changed if the
//   instruction names it as its result, by its opcode and extension word (not by its value).
// - A time printed "<= k" is k. MULS.L and MULU.L, DIVS.W and DIVU.W, the two rows of Scc: the manual gives the same.
// - Tables without columns for the PC-relative modes take those of An (BTST, the bit fields). An immediate source of
//   TST, MOVE to CCR and the dynamic BTST takes the column "Register" or "Memory" as the manual's (xxx) does.
// - EOR Dn,Dn takes the column op <ea>,Dn. The PACK and UNPK of -(An) take the column "Memory".
// - The exceptions without a row (BKPT, format error of RTE, the spurious interrupt) take those nearest to them:
//   BKPT the illegal instruction, every interrupt that of Interrupt, every other vector 19 clocks.
// - Outside an instruction (reset, a halted or stopped CPU), a bus cycle takes w clocks.
//
// What only the opcode decides is computed once for each opcode, when the opcode table is built: the time of its row,
// its registers and the rest of Fact060 (src/m68k_core.h). The functions that find it (rowTime060(), resources060(),
// fact060()) also run at the end of an instruction if more decides (decideVaries060()).
//
// Timing020 (t020_) has the counts of the unit; data: the clocks that the bus cycles add (1. and 2.); carry: bit 0 set
// if the last instruction was a branch that took 0 clocks and the next one can be one too. M68060Unit::time_ has the rest.

#include "m68060_timing_data.inc"

namespace m68k {
namespace detail {

// Whether JMP or JSR goes to an address that its words give: xxx.W, xxx.L or (d16,PC). Only those are in the branch cache
// (Table 10-18: the others take the same time whatever is predicted)
static bool fixedJump060(uint16_t op) { return (op & 0x3f) >= 0x38 && (op & 0x3f) <= 0x3a; }

// Whether op can be a branch that takes 0 clocks: Bcc, BRA and those JMP
static bool folds060(uint16_t op) {
    return ((op >> 12) == 6 && (op & 0x0f00) != 0x0100) || ((op & 0xffc0) == 0x4ec0 && fixedJump060(op));
}

// How a row finds its cell (Row060::how)
enum : uint8_t {
    T60H_ONE,    // column a
    T60H_ONE_EA, // column a, and the calculation of the effective address in bits 5-0
    T60H_RM,     // column a for Dn, An or an immediate, else column b and the calculation
    T60H_SHIFT,  // shifts and rotates: column a for a register, b and the calculation for memory (size field 3)
    T60H_EA,     // the column of the effective address in bits 5-0 (Row060::ea)
    T60H_MOVE,   // MOVE: the row of the source, the column of the destination
    T60H_MP,     // ADDX, SUBX, ABCD, SBCD, CMPM: column a for registers, b for memory
    T60H_CACHE,  // CINV, CPUSH: row by the scope in bits 4-3, a for CINV, b for CPUSH
    // From here on what the instruction did or its extension word decides too
    T60H_VARIES,
    T60H_BRANCH = T60H_VARIES, // Bcc, BRA, BSR, DBcc: the columns of Table 10-17
    T60H_JUMP,   // JMP, JSR: Table 10-18, and the calculation
    T60H_MOVEM,  // column of the effective address, with n registers
    T60H_BF,     // bit fields: row a for less than 5 bytes, b for 5
    T60H_MOVE16, // 18, 11 if the line was read from the cache
    T60H_PLPA,   // the row of an ATC hit, or of a miss (row + 1)
    T60H_MOVEC,  // the row of SFC, DFC, USP, VBR, PCR, or of the others (row + 1): column a for Rn to the register
    T60H_DIVL,   // DIVU.L or DIVS.L by var
    T60H_MOVES,  // MOVES: the column of the effective address; var: a write, two rows on; .L the next row
    T60H_FP,     // the FPU's instructions of the general type: Table 10-25 by the command word (fpTime060())
    T60H_NONE    // no row: the instruction always takes an exception (vector 61, illegal)
};
// Row060::flags
enum : uint8_t {
    T60F_SYNC = 1,    // synchronizes the pipeline (10.2, 6.)
    T60F_OWN = 2,     // its time includes its bus cycles: they add only their wait states
    T60F_AN_EA = 4,   // footnote 1 of Table 10-9: 1 more if the source is (Ay)+ or -(Ay) with Ay = An
    T60F_LONG_EA = 8, // footnote 3 of 10-9 (and 1 of 10-11, CAS): 1 more for modes other than Rn, (An), (An)+, -(An),
                   // (d16,An) (10-9 also (d16,PC))
    T60F_CAS = 16,    // CAS: the calculation added too, as footnote 1 of 10-11 says
    T60F_WALK = 32,   // PLPA: the row of a miss has the table search; its cycles add only their wait states
    T60F_FP = 64      // an FP instruction: it waits for the FPU (10-8)
};

struct Row060 {
    const uint16_t* cells; // the first cell of the row
    const int8_t* ea;      // the columns of the effective addresses, for T60H_EA and T60H_MOVEM
    uint8_t a, b, how, flags; // b: a column, or for T60H_JUMP, BF, PLPA, MOVEC, MOVES the index of the row
};

// The rows of the instructions; classify060() gives the index
enum Code060 {
#define R60(name, cells, ea, a, b, how, flags) C60_##name,
#include "m68060_timing_rows.inc"
#undef R60
    C60_COUNT
};
static const Row060 rows060[C60_COUNT] = {
#define R60(name, cells, ea, a, b, how, flags) {cells, ea, a, b, how, flags},
#include "m68060_timing_rows.inc"
#undef R60
};
static_assert(C60_COUNT < 256, "a code fits a byte");

// ---------------------------------------------------------------- the row of an opcode

template <int MODEL> uint16_t Core<MODEL>::classify060(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7;
    const int sz = (op >> 6) & 3;
    const bool mem = mode >= 2;
    const bool lng = sz == 2;
    switch (op >> 12) {
    case 0x0: {
        if ((op & 0x0138) == 0x0108) return C60_NONE; // MOVEP: vector 61
        if (op & 0x0100) {                            // BTST, BCHG, BCLR, BSET Dn,<ea>
            static const uint8_t m[4] = {C60_BTST_DYN_B, C60_BCHG_DYN_B, C60_BCLR_DYN_B, C60_BSET_DYN_B};
            static const uint8_t r[4] = {C60_BTST_DYN_L, C60_BCHG_DYN_L, C60_BCLR_DYN_L, C60_BSET_DYN_L};
            return mode == 0 ? r[sz] : m[sz]; // BTST Dn,#: the column "Memory"
        }
        const int k = (op >> 9) & 7;
        if (k == 4) { // BTST, BCHG, BCLR, BSET #,<ea>
            static const uint8_t m[4] = {C60_BTST_ST_B, C60_BCHG_ST_B, C60_BCLR_ST_B, C60_BSET_ST_B};
            static const uint8_t r[4] = {C60_BTST_ST_L, C60_BCHG_ST_L, C60_BCLR_ST_L, C60_BSET_ST_L};
            return mode == 0 ? r[sz] : m[sz];
        }
        if ((op & 0xbf) == 0x3c) { // ORI, ANDI, EORI to CCR / SR
            const bool sr = (op & 0x40) != 0;
            return k == 0 ? (sr ? C60_ORI_SR : C60_ORI_CCR)
                          : k == 1 ? (sr ? C60_ANDI_SR : C60_ANDI_CCR) : (sr ? C60_EORI_SR : C60_EORI_CCR);
        }
        if (sz == 3) {
            if (k >= 5 && (op & 0x3f) != 0x3c) return k == 7 ? C60_CAS_L : C60_CAS_BW; // CAS2: vector 61
            return C60_NONE; // CAS2, CHK2, CMP2: vector 61
        }
        if (k == 7) return C60_MOVES; // the direction is in the extension word
        static const uint8_t bw[8] = {C60_ORI_BW, C60_ANDI_BW, C60_SUBI_BW, C60_ADDI_BW,
                                      0,          C60_EORI_BW, C60_CMPI_BW, 0};
        static const uint8_t l[8] = {C60_ORI_L, C60_ANDI_L, C60_SUBI_L, C60_ADDI_L, 0, C60_EORI_L, C60_CMPI_L, 0};
        return lng ? l[k] : bw[k];
    }
    case 0x1:
    case 0x2:
    case 0x3: return C60_MOVE;
    case 0x4:
        switch (op) {
        case 0x4afc: return C60_NONE; // ILLEGAL
        case 0x4e70: return C60_RESET;
        case 0x4e71: return C60_NOP;
        case 0x4e72: return C60_STOP;
        case 0x4e73: return C60_RTE;
        case 0x4e74: return C60_RTD;
        case 0x4e75: return C60_RTS;
        case 0x4e76: return C60_TRAPV;
        case 0x4e77: return C60_RTR;
        case 0x4e7a: return C60_MOVEC_FROM;
        case 0x4e7b: return C60_MOVEC_TO;
        }
        switch (op & 0xfff8) {
        case 0x4848: return C60_SYNC_NONE; // BKPT: the illegal instruction exception
        case 0x4ac8: return op == 0x4ac8 ? C60_SYNC_NONE : op == 0x4acc ? C60_PULSE : C60_NONE; // HALT, PULSE
        case 0x4808: return C60_LINK_L;
        case 0x4840: return C60_SWAP;
        case 0x4880: return C60_EXT_W;
        case 0x48c0: return C60_EXT_L;
        case 0x49c0: return C60_EXTB;
        case 0x4e50: return C60_LINK_W;
        case 0x4e58: return C60_UNLK;
        case 0x4e60: return C60_MOVE_TO_USP;
        case 0x4e68: return C60_MOVE_FROM_USP;
        }
        if ((op & 0xfff0) == 0x4e40) return C60_NONE; // TRAP #n: the exception
        if ((op & 0xf140) == 0x4100) return (op & 0x80) ? C60_CHK_W : C60_CHK_L;
        if ((op & 0xf1c0) == 0x41c0) return C60_LEA;
        if ((op & 0xffc0) == 0x4c00) return C60_MULL; // a 64-bit product: vector 61
        if ((op & 0xffc0) == 0x4c40) return C60_DIVL;
        if ((op & 0xff80) == 0x4e80) return (op & 0x40) ? C60_JMP : C60_JSR;
        if ((op & 0xfb80) == 0x4880) return (op & 0x0400) ? C60_MOVEM_TO_REG : C60_MOVEM_TO_MEM;
        switch (op & 0xffc0) {
        case 0x40c0: return C60_MOVE_FROM_SR;
        case 0x42c0: return C60_MOVE_FROM_CCR;
        case 0x44c0: return C60_MOVE_TO_CCR;
        case 0x46c0: return C60_MOVE_TO_SR;
        case 0x4840: return C60_PEA;
        case 0x4800: return C60_NBCD;
        case 0x4ac0: return C60_TAS;
        }
        if ((op & 0xff00) == 0x4a00) return lng ? C60_TST_L : C60_TST_BW;
        if ((op & 0xff00) == 0x4200) return lng ? C60_CLR_L : C60_CLR_BW;
        if ((op & 0xf900) == 0x4000) { // NEGX, NEG, NOT
            const int k = (op >> 9) & 3;
            if (k == 0) return lng ? C60_NEGX_L : C60_NEGX_BW;
            if (k == 2) return lng ? C60_NEG_L : C60_NEG_BW;
            return lng ? C60_NOT_L : C60_NOT_BW;
        }
        return C60_NONE;
    case 0x5:
        if (sz == 3) {
            if (mode == 1) return ((op >> 8) & 15) == 1 ? C60_DBRA : C60_DBCC;
            if (mode == 7 && reg >= 2) return C60_TRAPCC;
            return C60_SCC;
        }
        if (op & 0x100) return lng ? C60_SUBQ_L : C60_SUBQ_BW;
        return lng ? C60_ADDQ_L : C60_ADDQ_BW;
    case 0x6: {
        const int cc = (op >> 8) & 15;
        return cc == 0 ? C60_BRA : cc == 1 ? C60_BSR : C60_BCC;
    }
    case 0x7: return C60_MOVEQ;
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd: {
        const int line = op >> 12, opmode = (op >> 6) & 7;
        if (opmode == 3 || opmode == 7) {
            if (line == 0x8) return opmode == 7 ? C60_DIVS_W : C60_DIVU_W;
            if (line == 0xc) return opmode == 7 ? C60_MULS_W : C60_MULU_W;
            const bool l = opmode == 7;
            return line == 0xb ? (l ? C60_CMPA_L : C60_CMPA_W)
                               : line == 0x9 ? (l ? C60_SUBA_L : C60_SUBA_W) : (l ? C60_ADDA_L : C60_ADDA_W);
        }
        if (opmode >= 4 && mode <= 1) { // the forms with two registers or two -(An)
            switch (line) {
            case 0x8:
                if (opmode == 4) return C60_SBCD;
                return opmode == 5 ? C60_PACK : C60_UNPK;
            case 0xc:
                if (opmode == 4) return C60_ABCD;
                return C60_EXG;
            case 0xb:
                if (mode == 1) return lng ? C60_CMPM_L : C60_CMPM_BW;
                break; // EOR Dn,Dn
            default: return line == 0x9 ? (lng ? C60_SUBX_L : C60_SUBX_BW) : (lng ? C60_ADDX_L : C60_ADDX_BW);
            }
        }
        const bool toEa = opmode >= 4;
        switch (line) {
        case 0x8: return lng ? (toEa ? C60_OR_L_M : C60_OR_L) : (toEa ? C60_OR_BW_M : C60_OR_BW);
        case 0x9: return lng ? (toEa ? C60_SUB_L_M : C60_SUB_L) : (toEa ? C60_SUB_BW_M : C60_SUB_BW);
        case 0xb:
            if (!toEa) return lng ? C60_CMP_L : C60_CMP_BW;
            return lng ? (mem ? C60_EOR_L_M : C60_EOR_L) : (mem ? C60_EOR_BW_M : C60_EOR_BW);
        case 0xc: return lng ? (toEa ? C60_AND_L_M : C60_AND_L) : (toEa ? C60_AND_BW_M : C60_AND_BW);
        default: return lng ? (toEa ? C60_ADD_L_M : C60_ADD_L) : (toEa ? C60_ADD_BW_M : C60_ADD_BW);
        }
    }
    case 0xe: {
        if ((op & 0xf8c0) == 0xe8c0) { // bit fields
            static const uint8_t bf[8] = {C60_BFTST, C60_BFEXTU, C60_BFCHG, C60_BFEXTS,
                                          C60_BFCLR, C60_BFFFO,  C60_BFSET, C60_BFINS};
            return bf[(op >> 8) & 7];
        }
        static const uint8_t bw[4] = {C60_AS_BW, C60_LS_BW, C60_ROX_BW, C60_RO_BW};
        static const uint8_t l[4] = {C60_AS_L, C60_LS_L, C60_ROX_L, C60_RO_L};
        if (sz == 3) return bw[(op >> 9) & 3]; // memory, by 1
        const int type = (op >> 3) & 3;
        return lng ? l[type] : bw[type];
    }
    case 0xf:
        if (op >= 0xf600 && op < 0xf628) return C60_MOVE16;
        if (op == 0xf800) return C60_LPSTOP;
        if ((op & 0xff20) == 0xf400) return C60_CINV; // scope in bits 4-3; 00 is a line F exception
        if ((op & 0xff20) == 0xf420) return C60_CPUSH;
        if ((op & 0xffe0) == 0xf500) { // PFLUSHN (An), PFLUSH (An), PFLUSHAN, PFLUSHA
            static const uint8_t pf[4] = {C60_PFLUSHN, C60_PFLUSH, C60_PFLUSHAN, C60_PFLUSHA};
            return pf[(op >> 3) & 3];
        }
        if ((op & 0xffb8) == 0xf588) return C60_PLPA;
        if ((op & 0xffc0) == 0xf200) return C60_FP;
        if ((op & 0xff80) == 0xf280) return C60_FBCC; // and FNOP
        if ((op & 0xffc0) == 0xf300) return C60_FSAVE;
        if ((op & 0xffc0) == 0xf340) return C60_FRESTORE;
        return C60_NONE; // FScc, FDBcc, FTRAPcc: vector 11
    default: return C60_NONE; // 0xa: line A
    }
}

// ---------------------------------------------------------------- the counts during a unit

// The kind of the indexed mode that indexed020() decoded: brief (d8,An,Xi), full without memory indirection, memory
// indirect. For the PC: the kinds of the PC (eaKind060())
template <int MODEL> void Core<MODEL>::noteIndexed060(uint16_t ext) {
    const bool full = (ext & 0x0100) != 0;
    const uint8_t k = !full ? EA060_D8X : (ext & 7) ? EA060_MI : EA060_BDX;
    Timing020& t = t020_;
    if (t.ixCount >= 2) return;
    Timing060& m = unit060_->time_;
    const int n = t.ixCount;
    m.ixReg[n] = full && (ext & 0x40) ? 0xff : (uint8_t)(ext >> 12); // IS: no index
    m.ixSlow[n] = !(ext & 0x0800) || (ext & 0x0200); // .W, or scale 2 or 8
    m.ixNoBase[n] = full && (ext & 0x80);           // BS
    t.ixKind[t.ixCount++] = k;
}

// The time line of a unit: the moment of the access under way is its start (cycles_), the clocks of its row that have
// passed (Timing060::passed) and what it has waited and spent on its path (t020_.data). A wait for a moment that may
// lie ahead (the bus, the store buffer, a fill) is the part of it after now, and moves now on (README)
template <int MODEL> YAC68K_ALWAYS_INLINE uint64_t Core<MODEL>::now060() const {
    return cycles_ + t020_.data + unit060_->time_.passed;
}

// Waits until the moment end if it lies ahead (by at most M68060Unit::BUS_AHEAD); whether it did. A stall of the
// instruction (dispatch060()) lies before its operands, so inside the waits for what was there before it
// (Timing060::slack): limit is how much later the unit could have begun without a change of end
template <int MODEL> YAC68K_ALWAYS_INLINE bool Core<MODEL>::waitUntil060(uint64_t end, unsigned limit) {
    const uint64_t left = end - now060();
    if (left == 0 || left > M68060Unit::BUS_AHEAD) return false;
    t020_.data = (uint16_t)(t020_.data + left);
    Timing060& m = unit060_->time_;
    const uint64_t slack = m.slack + left;
    m.slack = (uint16_t)(slack < limit ? slack : limit);
    return true;
}

// The bus must be free before this cycle: the instruction waits for buffered writes and pushes
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::busWait060() {
    waitUntil060(unit060_->time_.busFree, unit060_->time_.busSlack);
}

// Before a write into the store buffer of four entries (UM60 section 5) that takes so many clocks on the bus: when it
// is full, the instruction waits until the oldest entry is done (an estimate: the bus time ahead counts as entries of
// this size)
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::bufferWait060(int clocks) {
    waitUntil060(unit060_->time_.busFree - 3 * (uint64_t)clocks, unit060_->time_.busSlack);
}

// A cycle beside the instruction, of so many clocks
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::busBeside060(int clocks) {
    Timing060& m = unit060_->time_;
    const uint64_t now = now060();
    const uint64_t left = m.busFree - now;
    const bool busy = left <= M68060Unit::BUS_AHEAD;
    const uint64_t slack = m.slack + (busy ? left : 0); // it could begin so much later and find the bus busy still
    if (slack < m.busSlack) m.busSlack = (uint16_t)slack;
    m.busFree = (busy ? m.busFree : now) + (uint64_t)clocks;
}

// An operand of the unit, before its translation and bus cycles (readCycles040(), writeCycles040(), TAS, MOVE16): the
// row has 1 clock for each operand before it (an estimate, README), and the operand waits for the rest of the fill of
// a data line that an instruction before started, also if it hits another line (10.3.4). Not outside a unit (reset())
// nor in exception processing, whose vector and frame are in its row and which waits for the bus at its end
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::operand060() {
    Timing060& m = unit060_->time_;
    const Timing020& t = t020_;
    if (!t.counting || t.exc >= 0 || t.row >= 0) return;
    if (m.operand) m.passed++;
    m.operand = true;
    if (waitUntil060(m.lineWait, Timing060::NO_LIMIT)) m.fillWaited = true;
}

// BFCHG, BFCLR and BFSET read their field twice (Table 10-16: (2/1) for less than 5 bytes, (4/2) for 5), the core
// once: the operands of the second reading on the time line, before the writes (README)
template <int MODEL> void Core<MODEL>::readAgain060(int parts) {
    Timing060& m = unit060_->time_;
    m.passed = (uint16_t)(m.passed + parts);
}

// One bus cycle (busCycle020()); its wait states go to cycles_ at once if the instruction waits for it
template <int MODEL> void Core<MODEL>::busCycle060(int waits, bool write) {
    Timing020& t = t020_;
    Timing060& m = unit060_->time_;
    if (!t.counting) {
        cycles_ += (uint64_t)(2 + waits);
        return;
    }
    if (inWalk_ && m.ownWalk) { // PLPA: in the row's time
        cycles_ += (uint64_t)waits;
        return;
    }
    if (inWalk_) { // a table search: 2 + w each, 6 more for a write, 2 for a read after the third
        busWait060();
        cycles_ += (uint64_t)waits;
        t.data = (uint16_t)(t.data + 2 + (write ? 6 : m.walkReads++ >= 3 ? 2 : 0));
        return;
    }
    if (!t.fetching && (t.exc >= 0 || t.row >= 0)) { // the vector and the frame of an exception: in Table 10-26's time
        cycles_ += (uint64_t)waits;
        return;
    }
    // The operands of MOVE16, CPUSH, CAS, TAS: in the row's time; an instruction fetch is not (10.3.3), but for the
    // fetch again after CINV and CPUSH, in the maxima of Table 10-24 (a choice)
    if (m.own && (!t.fetching || m.ownFetch)) {
        if (!t.fetching) busWait060(); // a buffered write or a push before it (MOVE16: no synchronization)
        cycles_ += (uint64_t)waits;
        if (t.fetching) return;
        if (!write) m.ownReads++;
        m.ownBase = (uint16_t)(m.ownBase + (write ? 5 : 4)); // 3 + w, 2 + w: if an access error stops the unit
        return;
    }
    switch (m.kind) {
    case Timing060::LINE_FIRST:
        busWait060();
        cycles_ += (uint64_t)waits;
        t.data = (uint16_t)(t.data + (t.fetching ? 2 : 4)); // w, or 2 + w
        return;
    case Timing060::LINE_REST:
        if (t.fetching) {
            cycles_ += (uint64_t)waits;
            t.data = (uint16_t)(t.data + 1);
        } else {
            busBeside060(1 + waits);
            // An operand reference of a later instruction waits for it (10.3.4)
            if (!write) m.lineFree = m.busFree, m.lineSlack = m.busSlack;
        }
        return;
    case Timing060::PUSH: busBeside060(2 + waits); return; // its other long words: LINE_REST
    case Timing060::BUFFERED:
        bufferWait060(2 + waits);
        busBeside060(2 + waits);
        return;
    default: break;
    }
    if (write && m.kind != Timing060::PRECISE && (cacr_ & CACR060_ESB) && !locked040()) { // (frames: above)
        bufferWait060(2 + waits); // a write of a fast page, without caches: through the store buffer
        busBeside060(2 + waits);
        return;
    }
    busWait060();
    cycles_ += (uint64_t)waits;
    t.data = (uint16_t)(t.data + (write ? 5 : 4)); // 3 + w, 2 + w
}

// The start of a table search; unit 1: instructions
template <int MODEL> void Core<MODEL>::walk060(int unit) {
    Timing020& t = t020_; // in a unit always: the prefetch after an instruction is in it, and reset() clears TC
    unit060_->time_.walkReads = 0;
    unit060_->time_.walks++;
    if (unit060_->time_.ownWalk) return;
    t.data = (uint16_t)(t.data + (unit ? 10 : 8));
}

// An operand of size bytes at addr in a page of the given mode, read or written: 1 or 2 clocks if it is misaligned in a
// cached page. A read and a write of the same operand (read-modify-write) take 2
template <int MODEL> void Core<MODEL>::misaligned060(uint32_t addr, int size, uint8_t mode, bool write) {
    if (unit060_->time_.fpLen) { // an operand of 8 or 12 bytes of the FPU: by its own size, once (fpOperand060())
        Timing060& m = unit060_->time_;
        if (m.fpCounted || mode > Unit040::COPYBACK || !dataCache040()) return;
        m.fpCounted = true;
        if (m.fpAddr & (m.fpLen == 8 ? 7u : 3u)) t020_.data = (uint16_t)(t020_.data + (write ? 2 : 1));
        return;
    }
    if (size < 2 || !(addr & (uint32_t)((size >= 4 ? 4 : size) - 1)) || mode > Unit040::COPYBACK) return;
    if (!dataCache040()) return;
    Timing060& m = unit060_->time_;
    Timing020& t = t020_;
    if (!write) {
        m.misRead = addr;
        m.misReadSet = true;
        t.data = (uint16_t)(t.data + 1);
    } else {
        t.data = (uint16_t)(t.data + (m.misReadSet && m.misRead == addr ? 1 : 2));
        m.misReadSet = false;
    }
}

// A bus cycle of a line or a push (readLongs040(), writePush040())

// An operand of the FPU in memory of len bytes at addr, before its accesses; len 0 after them. One of 8 bytes is
// misaligned unless at a multiple of 8, one of 12 unless at a multiple of 4 (10.2, 5.), and that costs once
template <int MODEL> void Core<MODEL>::fpOperand060(uint32_t addr, int len) {
    Timing060& m = unit060_->time_;
    m.fpLen = (uint8_t)(len >= 8 ? len : 0);
    m.fpAddr = addr;
    m.fpCounted = false;
}
template <int MODEL> void Core<MODEL>::timedCycle060(const CycleClass& c, int n, bool write, uint8_t kind) {
    Timing060& m = unit060_->time_;
    const uint8_t old = m.kind;
    m.kind = kind;
    if (kind == Timing060::LINE_REST) busCycle020(c.waits ? c.waits[write ? 7 : 6] : 0, write);
    else chargeCycle(c, n, write);
    m.kind = old;
}

// The start of a unit (beginTiming020())
template <int MODEL> void Core<MODEL>::beginUnit060() {
    Timing060& m = unit060_->time_;
    // In the order of the members, so that it takes few stores
    m.kind = Timing060::NONE;
    m.own = m.ownWalk = m.ownFetch = false;
    m.ownReads = m.walks = 0;
    m.ownBase = 0;
    m.operand = m.synced = m.fillWaited = m.misReadSet = false;
    m.passed = m.slack = 0;
    m.busSlack = m.lineSlack = Timing060::NO_LIMIT;
    m.fpLen = 0; // after a bus error in the middle of an operand of the FPU
}

// ---------------------------------------------------------------- the end of a unit

// What the time and the resources of an instruction depend on besides its opcode
struct Given060 {
    uint16_t ext = 0; // its first extension word
    // Its indexed modes in their order (noteIndexed060(); not those that it did not come to): how many, their kinds,
    // registers, whether these are .W or scaled by 2 or 8, whether the base register is suppressed
    int ixCount = 0;
    uint8_t ixKind[2] = {0, 0}, ixReg[2] = {0, 0};
    bool ixSlow[2] = {false, false}, ixNoBase[2] = {false, false};
    // What it did: Timing020::var and n; the reads of a unit whose row has them, the table searches; backward: JMP or
    // JSR to a lower address. predicted: correctly
    uint16_t n = 0;
    uint8_t var = 0, ownReads = 0, walks = 0;
    bool backward = false, predicted = false;
};

template <int MODEL> Given060 Core<MODEL>::given060() const {
    const Timing020& t = t020_;
    const Timing060& m = unit060_->time_;
    Given060 g;
    g.ext = m.ext;
    g.ixCount = t.ixCount;
    for (int i = 0; i < t.ixCount; i++) {
        g.ixKind[i] = t.ixKind[i];
        g.ixReg[i] = m.ixReg[i];
        g.ixSlow[i] = m.ixSlow[i];
        g.ixNoBase[i] = m.ixNoBase[i];
    }
    g.n = t.n;
    g.var = t.var;
    g.ownReads = m.ownReads;
    g.walks = m.walks;
    g.backward = (int32_t)(pc_ - frameInstr_) <= 0;
    g.predicted = m.predicted == Timing060::CORRECTLY;
    return g;
}

// The kind of the effective address in bits 5-0 of f. slot: how many indexed modes come before it
static int eaKind060(int f, int slot, const Given060& g) {
    static const uint8_t kinds[64] = {
        EA060_DN,   EA060_DN,   EA060_DN,    EA060_DN,  EA060_DN,  EA060_DN,  EA060_DN,  EA060_DN,
        EA060_AN,   EA060_AN,   EA060_AN,    EA060_AN,  EA060_AN,  EA060_AN,  EA060_AN,  EA060_AN,
        EA060_AI,   EA060_AI,   EA060_AI,    EA060_AI,  EA060_AI,  EA060_AI,  EA060_AI,  EA060_AI,
        EA060_PI,   EA060_PI,   EA060_PI,    EA060_PI,  EA060_PI,  EA060_PI,  EA060_PI,  EA060_PI,
        EA060_PD,   EA060_PD,   EA060_PD,    EA060_PD,  EA060_PD,  EA060_PD,  EA060_PD,  EA060_PD,
        EA060_D16,  EA060_D16,  EA060_D16,   EA060_D16, EA060_D16, EA060_D16, EA060_D16, EA060_D16,
        EA060_D8X,  EA060_D8X,  EA060_D8X,   EA060_D8X, EA060_D8X, EA060_D8X, EA060_D8X, EA060_D8X,
        EA060_ABSW, EA060_ABSL, EA060_D16PC, EA060_D8PC, EA060_IMM, EA060_IMM, EA060_IMM, EA060_IMM};
    int k = kinds[f & 63];
    if (k == EA060_D8X || k == EA060_D8PC) {
        // not known for the table of facts, and not decoded if an exception came first
        const int ix = slot < g.ixCount ? g.ixKind[slot] : (int)EA060_D8X;
        k = k == EA060_D8PC ? ix + (EA060_D8PC - EA060_D8X) : ix;
    }
    return k;
}

static_assert(EA060_MI == EA060_BDX + 1 && EA060_MIPC == EA060_BDPC + 1, "the memory indirect kinds");

// The time of Table 10-5 for the effective address in bits 5-0 of f
static int eaTime060(int f, int slot, const Given060& g) {
    return ea060[eaRowEa[eaKind060(f, slot, g)]][0];
}

// The cell of the effective address in bits 5-0 of f, in a row whose columns are effective addresses. Memory indirect:
// that of (bd,An,Xi*SF) and 2 (the footnotes of these tables); the PC-relative modes as those of An if the table has
// none of its own
static int eaCell060(const uint16_t* cells, const int8_t* columns, int k) {
    int more = 0;
    if (k == EA060_MI || k == EA060_MIPC) {
        k--;
        more = 2;
    }
    int c = columns[k];
    if (c < 0) c = columns[k - (EA060_D16PC - EA060_D16)]; // only a PC-relative mode can have no column
    return cells[c] + more;
}

// An FP instruction of the general type by its command word (Table 10-25 and its notes), one that has a row (the
// others take vector 11, 55 or 60 before their time): its clocks, and whether it goes on beside the integer unit after one clock in the OEP (10-8: those
// that Table 10-4 calls pOEP-but-allows-sOEP, but for a source in Dn, an immediate or extended precision in memory,
// note 1). FMOVE to memory or Dn takes its whole time in the OEP (a choice: its result goes to the integer side)
static int fpTime060(uint16_t op, const Given060& g, bool& beside) {
    const uint16_t cmd = g.ext;
    const int opclass = cmd >> 13, format = (cmd >> 10) & 7, f = op & 63;
    beside = false;
    if (opclass == 0 || opclass == 2) { // FPm or <ea> to FPn
        static const int8_t rows[128] = {
            // 0x00 FMOVE, 0x01 FINT, 0x03 FINTRZ, 0x04 FSQRT, 0x18 FABS, 0x1a FNEG, 0x20 FDIV, 0x22 FADD, 0x23 FMUL,
            // 0x24 FSGLDIV, 0x27 FSGLMUL, 0x28 FSUB, 0x38 FCMP, 0x3a FTST; 0x40 and up: the S and D forms
            T60_FP_FMOVE_EA_TO_FPX, T60_FP_FINT, -1, T60_FP_FINTRZ, T60_FP_FSQRT, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            T60_FP_FABS, -1, T60_FP_FNEG, -1, -1, -1, -1, -1,
            T60_FP_FDIV, -1, T60_FP_FADD, T60_FP_FMUL, T60_FP_FSGLDIV, -1, -1, T60_FP_FSGLMUL,
            T60_FP_FSUB, -1, -1, -1, -1, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            T60_FP_FCMP, -1, T60_FP_FTST, -1, -1, -1, -1, -1,
            T60_FP_FSMOVE_EA_TO_FPX, T60_FP_FSSQRT, -1, -1, T60_FP_FDMOVE_EA_TO_FPX, T60_FP_FDSQRT, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            T60_FP_FSABS, -1, T60_FP_FSNEG, -1, T60_FP_FDABS, -1, T60_FP_FDNEG, -1,
            T60_FP_FSDIV, -1, T60_FP_FSADD, T60_FP_FSMUL, T60_FP_FDDIV, -1, T60_FP_FDADD, T60_FP_FDMUL,
            T60_FP_FSSUB, -1, -1, -1, T60_FP_FDSUB, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1,
            -1, -1, -1, -1, -1, -1, -1, -1};
        const int row = rows[cmd & 0x7f];
        if (row < 0) return 0; // (vector 11 comes before: only Blocks::make() asks)
        if (opclass == 0) {
            beside = true;
            return fp060[row][T60_FP_C_FPN];
        }
        const int k = eaKind060(f, 0, g);
        int time = eaCell060(fp060[row], fpColumnEa, k);
        if (format == 0 || format == 4 || format == 6) time += 3; // byte, word, long
        if (format == 2) time += 2;                               // extended
        if (format == 5 && k == EA060_IMM) time++;                // a double immediate
        beside = k != EA060_DN && k != EA060_IMM && format != 2;
        return time;
    }
    if (opclass == 3) { // FMOVE FPn,<ea>
        int time = eaCell060(fp060[T60_FP_FMOVE_FPY_TO_EA], fpColumnEa, eaKind060(f, 0, g)); // not packed: vector 55
        if (format == 0 || format == 4 || format == 6) time += 3;
        if (format == 2) time += 2;
        return time;
    }
    if (opclass == 4 || opclass == 5) { // control registers: one by its row, two or three by that of FMOVEM, (An)
        const int list = (cmd >> 10) & 7;
        if (list & (list - 1))
            return fp060[opclass == 4 ? T60_FP_FMOVEM_EA_TO_FPXR : T60_FP_FMOVEM_FPXR_TO_EA][T60_FP_C_I_AN];
        const int k = eaKind060(f, 0, g); // FPIAR from or to An: the column Dn (a choice)
        return eaCell060(fp060[opclass == 4 ? T60_FP_FMOVE_EA_TO_FPCR : T60_FP_FMOVE_FPCR_TO_EA], fpColumnEa,
                         k == EA060_AN ? EA060_DN : k);
    }
    // FMOVEM of FP registers (opclass 6, 7), with the list in the command word; opclass 1 is no instruction (vector 11)
    const int c = eaCell060(fp060[opclass == 6 ? T60_FP_FMOVEM_EA_TO_FPX : T60_FP_FMOVEM_FPY_TO_EA], fpColumnEa,
                            eaKind060(f, 0, g));
    int n = 0;
    for (unsigned l = cmd & 0xffu; l; l &= l - 1) n++;
    return (c & 0x1fff) + (c >> 13) * n;
}

// Bcc, BRA, BSR, DBcc, FBcc. The columns of Table 10-17: not predicted forward taken, not taken, backward taken, not
// taken; predicted correctly taken, not taken; predicted incorrectly
static YAC68K_ALWAYS_INLINE int branchTime060(const Row060& r, bool taken, bool backward, int predicted) {
    int c;
    if (r.a && predicted == Timing060::INCORRECTLY) // BRA, BSR: an entry of another branch that was there
        c = backward ? 2 : 0;
    else if (predicted == Timing060::CORRECTLY)
        c = taken ? 4 : 5;
    else if (predicted == Timing060::INCORRECTLY)
        c = 6;
    else
        c = (backward ? 2 : 0) + !taken;
    return r.cells[c];
}

// The clocks of the instruction op with the row r in the OEP; rest: those that an FP instruction then goes on beside
// the integer unit. Not for T60H_BRANCH (branchTime060()). Before T60H_VARIES they depend only on op and the kinds of
// its indexed modes
static int rowTime060(const Row060& r, uint16_t op, const Given060& g, int& rest) {
    rest = 0;
    const int f = op & 63, mode = (op >> 3) & 7, sz = (op >> 6) & 3;
    int clocks = -1;
    switch (r.how) {
    case T60H_ONE: clocks = r.cells[r.a]; break;
    case T60H_ONE_EA: clocks = r.cells[r.a] + eaTime060(f, 0, g); break;
    case T60H_SHIFT: clocks = sz == 3 ? r.cells[r.b] + eaTime060(f, 0, g) : r.cells[r.a]; break;
    case T60H_RM: // a row without "Register" (the dynamic BTST of an immediate) takes "Memory"
        if ((mode <= 1 || f == 0x3c) && r.cells[r.a] != NONE_060)
            clocks = r.cells[r.a];
        else
            clocks = r.cells[r.b] + eaTime060(f, 0, g);
        break;
    case T60H_EA: clocks = eaCell060(r.cells, r.ea, eaKind060(f, 0, g)); break;
    case T60H_MOVEM: {
        const int c = eaCell060(r.cells, r.ea, eaKind060(f, 0, g));
        clocks = (c & 0x1fff) + (c >> 13) * g.n;
        break;
    }
    case T60H_MOVE: {
        const bool indexed = (f >= 0x30 && f < 0x38) || f == 0x3b; // the destination's is the second one
        const int from = eaKind060(f, 0, g), to = eaKind060((op >> 9 & 7) | (op >> 3 & 0x38), indexed, g);
        int more = 0, row = from, column = to;
        if (row == EA060_MI || row == EA060_MIPC) row--, more += 2;
        if (column == EA060_MI) column--, more += 2;
        const int c = move060[moveRowEa[row]][moveColumnEa[column]];
        clocks = c + more;
        break;
    }
    case T60H_MP: clocks = r.cells[mode ? r.b : r.a]; break;
    case T60H_JUMP: {
        const int k = eaKind060(f, 0, g);
        const bool fixed = k == EA060_D16PC || k == EA060_ABSW || k == EA060_ABSL;
        const uint16_t* cells = jump060[r.b + (fixed ? (k == EA060_D16PC ? 0 : 1) : 2)];
        clocks = cells[g.predicted && fixed ? T60_JUMP_C_PREDICTED_CORRECTLY_AS_TAKEN
                             : g.backward ? T60_JUMP_C_NOT_PREDICTED_BACKWARD_TAKEN
                                          : T60_JUMP_C_NOT_PREDICTED_FORWARD_TAKEN] +
                 eaTime060(f, 0, g);
        break;
    }
    case T60H_BF: {
        const uint16_t* cells = bitField060[r.b + (g.var && mode != 0)]; // Dn: "< 5 Bytes"
        clocks = eaCell060(cells, bitFieldColumnEa, eaKind060(f, 0, g));
        break;
    }
    case T60H_MOVE16: clocks = g.ownReads ? 18 : 11; break;
    case T60H_CACHE: {
        const int scope = (op >> 3) & 3; // 1 line, 2 page, 3 all
        static const uint8_t cinv[4] = {0, T60_MISC_CINVL, T60_MISC_CINVP, T60_MISC_CINVA};
        static const uint8_t cpush[4] = {0, T60_MISC_CPUSHL, T60_MISC_CPUSHP, T60_MISC_CPUSHA};
        clocks = misc060[r.a ? cpush[scope] : cinv[scope]][T60_MISC_C_MEMORY];
        break;
    }
    case T60H_PLPA: clocks = misc060[r.b + (g.walks != 0)][0]; break;
    case T60H_MOVEC: clocks = misc060[r.b + (g.var != 0)][r.a]; break;
    case T60H_DIVL:
        clocks = standard060[g.var ? T60_STANDARD_DIVS_LONG : T60_STANDARD_DIVU_LONG][T60_STANDARD_C_OP_EA_DN] +
                 eaTime060(f, 0, g);
        break;
    case T60H_MOVES:
        clocks = eaCell060(moves060[r.b + (g.var ? 2 : 0) + (sz == 2)], r.ea, eaKind060(f, 0, g));
        break;
    default: { // T60H_FP
        bool beside;
        const int time = fpTime060(op, g, beside);
        clocks = beside ? 1 : time; // the rest beside the integer unit (charge060())
        rest = time - clocks;
        return clocks;
    }
    }
    clocks &= 0x1fff;
    if (r.flags & (T60F_AN_EA | T60F_LONG_EA | T60F_CAS)) {
        if (r.flags & T60F_AN_EA && (mode == 3 || mode == 4) && (op & 7) == ((op >> 9) & 7)) clocks++;
        if (r.flags & T60F_CAS && mode > 5) clocks += eaTime060(f, 0, g);
        if (r.flags & T60F_LONG_EA && mode > 5 && f != 0x3a) clocks++;
    }
    return clocks;
}

// ---------------------------------------------------------------- two instructions at once, and the stalls

// The resources of an instruction (UM60 10.1): the registers that it uses for addresses (Base, Index) and in the
// integer unit (A, B), those that it changes there (Execute_result) and by (An)+ and -(An) or LEA (Address_result), as
// masks (bit 0-7 Dn, 8-15 An)
struct Res060 {
    enum : uint8_t { PO, PS, UL, AS }; // pOEP-only, pOEP | sOEP, pOEP-until-last, pOEP-but-allows-sOEP
    uint16_t base = 0, index = 0, slow = 0, ab = 0, exec = 0, addr = 0;
    uint8_t cls = PO;
    bool mem = false;      // a memory operand
    bool ea = false;       // eaRes060() has seen the effective address in bits 5-0
    bool secondary = true; // test 3: no (bd,An,Xi*SF), memory indirect or PC-relative mode
    bool quick = false;    // its exec register can be used for an address without a stall (10.2, 3.)
    bool loaded = false;   // MOVE.L <mem>,An
    uint8_t moveL = 0xff, opL = 0xff, moveDx = 0xff; // MOVE.L to Rx; <op>.L to Dx; MOVE.L Dx,<mem>
    bool usesExt = false;  // the extension word decides about some of these
};

// Whether bits 5-0 of op are an effective address, by groups of opcodes (instructions that take an exception before
// their time, as MOVEP and CAS2 with vector 61, do not matter)
static bool hasEa060(uint16_t op) {
    switch (op >> 12) {
    case 0x4: return (op & 0xffc0) != 0x4e40; // $4E40-$4E7F: TRAP, LINK, UNLK, MOVE USP, RTS, MOVEC, ...
    case 0x5: return false; // ADDQ, SUBQ and Scc have theirs above; DBcc and TRAPcc have none
    case 0x6:
    case 0x7: return false; // Bcc, BSR, MOVEQ
    case 0xe: return (op & 0xc0) == 0xc0; // shifts of memory, bit fields; not those of a register
    case 0xf: // FSAVE and FRESTORE (the general type has its own above; FScc, FDBcc and FTRAPcc take a line F
        return (op & 0xff80) == 0xf300; // exception, vector 11: UM60 6-20); not FBcc, CINV, CPUSH, PFLUSH, PLPA, MOVE16
    default: return true;
    }
}

// The effective address in bits 5-0 of f. slot: the indexed modes before it
static void eaRes060(int f, int slot, const Given060& g, Res060& r) {
    const int mode = (f >> 3) & 7, reg = f & 7;
    if (!slot) r.ea = true;
    if (mode <= 1 || f == 0x3c) return;
    r.mem = true;
    if (mode == 7 && reg <= 1) return;
    if (mode == 7) r.secondary = false; // the PC
    if (mode == 6 || f == 0x3b) {
        // Known only at the end of the instruction, not for the table of facts
        if (slot < g.ixCount) {
            if (g.ixKind[slot] != EA060_D8X) r.secondary = false;
            if (g.ixReg[slot] < 16) {
                r.index |= (uint16_t)(1u << g.ixReg[slot]);
                if (g.ixSlow[slot]) r.slow |= (uint16_t)(1u << g.ixReg[slot]);
            }
            if (g.ixNoBase[slot] || mode == 7) return;
        }
    }
    if (mode == 7) return;
    r.base |= (uint16_t)(0x100u << reg);
    if (mode == 3 || mode == 4) r.addr |= (uint16_t)(0x100u << reg);
}

// The first extension word, for the instructions whose resources depend on it
static uint16_t ext060(const Given060& g, Res060& r) {
    r.usesExt = true;
    return g.ext;
}

static void resources060(uint16_t op, const Given060& g, Res060& r) {
    const int mode = (op >> 3) & 7, reg = op & 7, sz = (op >> 6) & 3, f = op & 63;
    const uint16_t rn = (uint16_t)(mode == 1 ? 0x100u << reg : 1u << reg); // Dn or An of the field
    const uint16_t dn = (uint16_t)(1u << ((op >> 9) & 7)), an = (uint16_t)(dn << 8);
    const bool indexed = (f >= 0x30 && f < 0x38) || f == 0x3b;
    switch (op >> 12) {
    case 0x0: {
        const int k = (op >> 9) & 7;
        if ((op & 0x0100) ? mode != 1 : k == 4) { // BTST, BCHG, BCLR, BSET with Dn or #<imm> (not MOVEP)
            if (!(op & 0x0100)) r.cls = Res060::UL;
            eaRes060(f, 0, g, r);
            if (op & 0x0100) r.ab = dn; // the number of the bit
            if (mode == 0) {
                r.ab |= rn;
                if (sz != 0) r.exec = rn; // BTST changes only Z
            }
            break;
        }
        // (MOVEP, CHK2, CMP2 and CAS2 take vector 61, other words here are illegal: no dispatch)
        if (sz == 3) { // CAS: Dc, also when it compares equal (a choice)
            r.exec = (uint16_t)(1u << (ext060(g, r) & 7));
            break;
        }
        if (k == 7) { // MOVES: Rn of the extension word when it is the destination
            if (!(ext060(g, r) & 0x0800)) r.exec = (uint16_t)(1u << (g.ext >> 12));
            break;
        }
        if ((op & 0xbf) == 0x3c) { // ORI, ANDI, EORI to CCR or to SR
            if (op & 0x40) r.exec = 0x8000; // a new S may select another A7
            break;
        }
        // ORI, ANDI, SUBI, ADDI, EORI, CMPI
        r.cls = mode <= 4 ? Res060::PS : Res060::UL;
        eaRes060(f, 0, g, r);
        if (mode == 0) {
            r.ab = rn;
            if (k != 6) r.exec = rn;
        }
        break;
    }
    case 0x1:
    case 0x2:
    case 0x3: { // MOVE, MOVEA
        const int to = (op >> 6) & 7, dreg = (op >> 9) & 7;
        const bool fromMem = mode >= 2, toMem = to >= 2, lng = (op >> 12) == 2;
        r.cls = !toMem || (mode <= 1) ? Res060::PS : Res060::UL;
        eaRes060(f, 0, g, r);
        if (mode <= 1) r.ab = rn;
        if (toMem) {
            eaRes060(dreg | to << 3, indexed, g, r);
            if (lng && mode == 0) r.moveDx = (uint8_t)reg;
        } else {
            const int x = to == 1 ? 8 + dreg : dreg;
            r.exec = (uint16_t)(1u << x);
            if (lng) r.moveL = (uint8_t)x;
            r.quick = lng && f == 0x3c;
            r.loaded = lng && to == 1 && fromMem && f != 0x3c;
        }
        return; // both addresses accounted for, MOVE.L uses moveL rather than opL
    }
    case 0x4:
        if ((op & 0xf1c0) == 0x41c0 && mode >= 2) { // LEA (not EXTB.L)
            r.cls = Res060::PS;
            eaRes060(f, 0, g, r);
            r.mem = false;
            r.addr |= an;
            r.quick = true;
        } else if ((op & 0xff00) == 0x4200 && sz != 3) { // CLR
            r.cls = Res060::PS;
            eaRes060(f, 0, g, r);
            if (mode == 0) r.exec = rn, r.quick = sz == 2;
        } else if (((op & 0xff00) == 0x4400 || (op & 0xff00) == 0x4600 || (op & 0xff00) == 0x4a00) && sz != 3) {
            r.cls = Res060::PS; // NEG, NOT, TST
            eaRes060(f, 0, g, r);
            if (mode <= 1) {
                r.ab = rn;
                if ((op & 0xff00) != 0x4a00) r.exec = rn;
            }
        } else if ((op & 0xfff8) == 0x4880 || (op & 0xfff8) == 0x48c0 || (op & 0xfff8) == 0x49c0) { // EXT, EXTB
            r.cls = Res060::PS;
            r.ab = r.exec = rn;
        } else if ((op & 0xffc0) == 0x44c0) { // MOVE to CCR
            r.cls = Res060::PS;
            eaRes060(f, 0, g, r);
            if (mode == 0) r.ab = rn;
        } else if ((op & 0xfff8) == 0x4e50 || (op & 0xfff8) == 0x4808) { // LINK
            r.cls = Res060::UL;
            r.mem = true;
            r.ab = (uint16_t)(0x100u << reg) | 0x8000;
            r.exec = r.ab;
        } else {
            // pOEP-only: the results that the extension word names, and the An of -(An) and (An)+ (10.2, 3.)
            if ((op & 0xfb80) == 0x4880) { // MOVEM (EXT and EXTB above)
                r.mem = true;
                if (op & 0x0400) r.exec = ext060(g, r);
                if (mode == 3 || mode == 4) r.addr = (uint16_t)(0x100u << reg);
            } else if ((op & 0xffc0) == 0x4c00) { // MULU.L, MULS.L
                r.exec = (uint16_t)(1u << ((ext060(g, r) >> 12) & 7)); // (a product of 64 bits: vector 61)
            } else if ((op & 0xffc0) == 0x4c40) { // DIVU.L, DIVS.L: quotient and remainder
                r.exec = (uint16_t)(1u << ((ext060(g, r) >> 12) & 7) | 1u << (g.ext & 7));
            } else if ((op & 0xfff8) == 0x4840) { // SWAP
                r.exec = rn;
            } else if ((op & 0xff00) == 0x4000 && sz != 3 && mode == 0) { // NEGX Dn
                r.exec = rn;
            } else if (mode == 0 && ((op & 0xffc0) == 0x4800 || (op & 0xfdc0) == 0x40c0 || (op & 0xffc0) == 0x4ac0)) {
                r.exec = rn; // NBCD, MOVE from SR, MOVE from CCR, TAS Dn
            } else if ((op & 0xfff8) == 0x4e68) { // MOVE USP,An
                r.exec = (uint16_t)(0x100u << reg);
            } else if ((op & 0xfff8) == 0x4e58) { // UNLK An
                r.exec = (uint16_t)(0x100u << reg | 0x8000);
            } else if ((op & 0xffc0) == 0x46c0) { // MOVE to SR: a new S may select another A7 (STOP: an exception
                                                   // ends it, and that clears what it changed)
                r.exec = 0x8000;
            } else if (op == 0x4e74) { // RTD
                r.exec = 0x8000;
            } else if (op == 0x4e7a) { // MOVEC to Rn
                r.exec = (uint16_t)(1u << (ext060(g, r) >> 12));
            }
        }
        break;
    case 0x5:
        if (sz == 3) {
            if (mode == 1) { // DBcc: its counter is a Dn
                r.exec = (uint16_t)(1u << reg);
                return;
            }
            if (mode == 7 && reg >= 2) {
                if (((op >> 8) & 15) == 1) r.cls = Res060::PS; // TRAPF
                break;
            }
            r.cls = Res060::AS; // Scc
            eaRes060(f, 0, g, r);
            if (mode == 0) r.exec = rn;
            break;
        }
        r.cls = Res060::PS; // ADDQ, SUBQ
        eaRes060(f, 0, g, r);
        if (mode <= 1) r.ab = r.exec = rn;
        break;
    case 0x7: // MOVEQ
        r.cls = Res060::PS;
        r.exec = dn;
        r.quick = true;
        break;
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd: {
        const int line = op >> 12, opmode = (op >> 6) & 7;
        if (opmode == 3 || opmode == 7) {
            if (line == 0x8 || line == 0xc) { // DIVU, DIVS, MULU, MULS .W
                eaRes060(f, 0, g, r);
                r.exec = dn;
                break;
            }
            r.cls = Res060::PS;                   // ADDA, SUBA, CMPA
            eaRes060(f, 0, g, r);
            r.ab = an | (mode <= 1 ? rn : 0);
            if (line != 0xb) r.exec = an;
            break;
        }
        if (opmode >= 4 && mode <= 1 && !(line == 0xb && mode == 0)) {
            if (line == 0xb) { // CMPM
                r.cls = Res060::UL;
                r.mem = true;
                r.base = r.addr = (uint16_t)(an | 0x100u << reg);
            } else if (line == 0xc && (opmode == 5 || opmode == 6)) { // EXG
                r.exec = (uint16_t)((opmode == 5 && mode == 0 ? dn : an) | rn);
                if (opmode == 6) r.exec = (uint16_t)(dn | rn);
            } else if (mode == 1) { // ABCD, SBCD, ADDX, SUBX, PACK, UNPK -(Ay),-(Ax)
                r.mem = true;
                r.base = r.addr = (uint16_t)(an | 0x100u << reg);
            } else {
                r.exec = dn;
            }
            break; // pOEP-only
        }
        r.cls = Res060::PS;
        eaRes060(f, 0, g, r);
        if (opmode >= 4) { // Dn,<ea>
            r.ab = dn;
            if (mode == 0) r.ab |= rn, r.exec = rn;
        } else {
            r.ab = dn | (mode <= 1 ? rn : 0);
            if (line != 0xb) r.exec = dn;
            if (opmode == 2 && line != 0xb) r.opL = (uint8_t)((op >> 9) & 7);
        }
        break;
    }
    case 0xe:
        if ((op & 0xf8c0) == 0xe8c0) { // bit fields: BFEXTU, BFEXTS, BFFFO write Dn of the extension word
            eaRes060(f, 0, g, r);
            const int k = (op >> 8) & 7; // 0 BFTST, 1 BFEXTU, 2 BFCHG, 3 BFEXTS, 4 BFCLR, 5 BFFFO, 6 BFSET, 7 BFINS
            if (k == 1 || k == 3 || k == 5) r.exec = (uint16_t)(1u << ((ext060(g, r) >> 12) & 7));
            if (mode == 0 && (k == 2 || k == 4 || k >= 6)) r.exec = rn;
            break;
        }
        if (sz == 3) {                      // memory, by 1
            if (((op >> 9) & 3) != 2) r.cls = Res060::PS;
            eaRes060(f, 0, g, r);
            break;
        }
        if (((op >> 3) & 3) == 2) { // ROXL, ROXR
            r.exec = (uint16_t)(1u << reg);
            break;
        }
        r.cls = Res060::PS;
        r.ab = r.exec = (uint16_t)(1u << reg);
        if (op & 0x20) r.ab |= dn; // the count in Dx
        break;
    case 0xf:
        if ((op & 0xffc0) == 0xf200) { // the general type: its command word decides (Table 10-4)
            const uint16_t cmd = ext060(g, r);
            const int opclass = cmd >> 13;
            bool beside;
            fpTime060(op, g, beside);
            if (beside || opclass == 3) r.cls = Res060::AS;
            r.ea = opclass == 0; // no operand in <ea> (an empty list of control registers is FPIAR)
            if (r.ea) break;
            eaRes060(f, 0, g, r);
            if (mode <= 1) {
                if (opclass == 3 || opclass == 5) r.exec = rn; // FMOVE to Dn (or An: FPIAR)
                else r.ab = rn;
            }
        } else if (((op & 0xff00) == 0xf400 && (op & 0x18) != 0x18) || (op & 0xfff0) == 0xf500 ||
                   (op & 0xffb8) == 0xf588) {
            r.base = (uint16_t)(0x100u << reg); // CINV, CPUSH of a line or a page, PFLUSH(N) (An), PLPA (An)
            if ((op & 0xffb8) == 0xf588) r.exec = r.base; // PLPA: the physical address in An
        } else if ((op & 0xffe0) == 0xf600) { // MOVE16 (Ay)+ or (Ay) with an absolute address
            r.base = (uint16_t)(0x100u << reg);
            if (!(op & 0x10)) r.addr = r.base;
        } else if ((op & 0xfff8) == 0xf620) { // MOVE16 (Ax)+,(Ay)+, Ay in the extension word
            r.base = r.addr = (uint16_t)(0x100u << reg | 0x100u << ((ext060(g, r) >> 12) & 7));
        }
        break;
    default: break;
    }
    // Every other instruction whose bits 5-0 are an effective address (hasEa060()): the registers of its address
    if (!r.ea && hasEa060(op)) eaRes060(f, 0, g, r);
    // A7 of the stack is an address too (10.2, 3.): pushes and pulls as -(A7) and (A7)+ (PEA, JSR, BSR, RTS, RTR,
    // RTE), and LINK and RTD, which add to it; UNLK An uses An only
    if ((op >> 12) == 4 || (op >> 12) == 6) {
        const bool push = ((op & 0xffc0) == 0x4840 && mode >= 2) || (op & 0xffc0) == 0x4e80 || (op & 0xff00) == 0x6100 ||
                          op == 0x4e75 || op == 0x4e77 || op == 0x4e73;
        if (push) r.addr |= 0x8000;
        if (push || (op & 0xfff8) == 0x4808 || (op & 0xfff8) == 0x4e50 || op == 0x4e74) r.base |= 0x8000;
        if ((op & 0xfff8) == 0x4e58) r.base |= (uint16_t)(0x100u << reg);
    }
    // <op>.L to Dx, for the second exception of test 6 (10-9): an instruction of the size long whose one result is a Dn
    const int line = op >> 12, opm = (op >> 6) & 7;
    const bool lng = line == 7 || (line == 0x4 && ((op & 0xfff8) == 0x48c0 || (op & 0xfff8) == 0x49c0)) ||
                     ((line == 0x0 || line == 0x5 || line == 0xe || (line == 0x4 && !(op & 0x0800))) && sz == 2) ||
                     ((line == 0x8 || line == 0x9 || line == 0xb || line == 0xc || line == 0xd) &&
                      (opm == 2 || opm == 6));
    if (r.opL == 0xff && lng && r.exec && !(r.exec & 0xff00)) // a Dn alone
        for (int i = 0; i < 8; i++)
            if (r.exec == (1u << i)) r.opL = (uint8_t)i;
}

// ---------------------------------------------------------------- what an opcode says, once

// The extension words of the effective address in bits 5-0 of f; immediate: those of #<data>. An index word counts as
// the brief format (the full one has bit 8 set and says how many follow it)
template <int MODEL> int Core<MODEL>::eaWords060(int f, int immediate) {
    const int mode = f >> 3 & 7, reg = f & 7;
    if (mode < 7) return mode >= 5;
    return reg == 1 ? 2 : reg == 4 ? immediate : 1;
}

// The length in words of the instruction op, whose first extension word is ext, with index words as in eaWords060(),
// for code that looks ahead of the execution. Not for those that the 68060 leaves to software (vector 61)
template <int MODEL> int Core<MODEL>::words060(uint16_t op, uint16_t ext) {
    const int f = op & 63, mode = f >> 3, reg = op & 7, sz = op >> 6 & 3, line = op >> 12;
    const int ea = eaWords060(f, sz == 2 ? 2 : 1); // with an immediate of the size in bits 7-6
    switch (line) {
    case 0x0:
        if (op & 0x0100) return 1 + ea;              // BTST, BCHG, BCLR, BSET with Dn
        if (f == 0x3c) return 2;                     // to CCR, SR
        return ((op >> 9 & 7) < 7 && (op >> 9 & 7) != 4 && sz == 2 ? 3 : 2) + ea;
    case 0x1:
    case 0x2:
    case 0x3: return 1 + eaWords060(f, line == 2 ? 2 : 1) + eaWords060((op >> 9 & 7) | (op >> 3 & 0x38), 0);
    case 0x4:
        if ((op & 0xffc0) == 0x4e40) // $4E50 LINK.W, STOP, RTD, MOVEC
            return 1 + ((op & 0xfff8) == 0x4e50 || op == 0x4e72 || op == 0x4e74 || (op & 0xfffe) == 0x4e7a);
        if ((op & 0xfff8) == 0x4808) return 3;                     // LINK.L
        if ((op & 0xfb80) == 0x4880 && mode >= 2) return 2 + ea;   // MOVEM
        if ((op & 0xff80) == 0x4c00) return 2 + eaWords060(f, 2);  // MULU.L, MULS.L, DIVU.L, DIVS.L
        if ((op & 0xf140) == 0x4100) return 1 + eaWords060(f, op & 0x80 ? 1 : 2); // CHK.W, CHK.L
        return 1 + ea;
    case 0x5:
        if (sz == 3 && mode == 1) return 2;                              // DBcc
        if (sz == 3 && mode == 7 && reg >= 2) return reg == 4 ? 1 : reg; // TRAPcc
        return 1 + ea;
    case 0x6: return (op & 0xff) == 0 ? 2 : (op & 0xff) == 0xff ? 3 : 1;
    case 0x7: return 1;
    case 0xe:
        if (sz != 3) return 1;
        return (op & 0x0800 ? 2 : 1) + ea;
    case 0xf:
        if (op == 0xf800) return 3; // LPSTOP
        if ((op & 0xffc0) == 0xf200) {
            // The immediates by format: long, single, extended, packed, word, double, byte
            static const uint8_t format[8] = {2, 2, 6, 6, 1, 4, 1, 0};
            const int opclass = ext >> 13, list = ext >> 10 & 7;
            if (opclass == 0) return 2;
            if (opclass == 4) // to the control registers of list; an empty one is FPIAR
                return 2 + eaWords060(f, list ? 2 * ((list & 1) + (list >> 1 & 1) + (list >> 2)) : 2);
            return 2 + eaWords060(f, format[list]);
        }
        if ((op & 0xff80) == 0xf280) return sz == 3 ? 3 : 2;       // FBcc
        if ((op & 0xff80) == 0xf300) return 1 + ea;                // FSAVE, FRESTORE
        if ((op & 0xffc0) == 0xf600) return op & 0x20 ? 2 : 3;     // MOVE16
        return 1;
    default: { // $8, $9, $B, $C, $D (line A: always the exception)
        const int opmode = op >> 6 & 7;
        if (opmode >= 4 && opmode != 7 && mode <= 1) return line == 8 && opmode >= 5 ? 2 : 1; // PACK, UNPK
        return 1 + (opmode == 7 && line != 8 && line != 0xc ? eaWords060(f, 2) : ea);
    }
    }
}

// All that the end of the instruction op with the row code uses of the above. With only the opcode known (g without
// extension word and indexed modes) it is right but for what varies names and for indexed modes: a brief index word
// adds only its register, for a full one everything is computed again
template <int MODEL> Fact060 Core<MODEL>::fact060(uint16_t op, int code, const Given060& g) {
    const Row060& row = rows060[code];
    Res060 r;
    resources060(op, g, r);
    Fact060 f;
    f.ab = r.ab;
    f.exec = r.exec;
    f.quick = (uint16_t)((r.quick ? r.exec : 0) | r.addr);
    f.base = (uint8_t)(r.base >> 8);
    f.addr = (uint8_t)(r.addr >> 8);
    f.row = row.flags;
    f.moveL = r.moveL;
    f.opL = r.opL;
    f.moveDx = r.moveDx;
    int rest;
    f.clocks = (uint16_t)(row.how < T60H_VARIES ? rowTime060(row, op, g, rest) : code);
    f.flags = (uint8_t)((r.cls == Res060::PS && r.secondary ? Fact060::SECOND : 0) |
                        (r.cls != Res060::PO ? Fact060::FIRST : 0) | (r.mem ? Fact060::MEMORY : 0) |
                        (r.loaded ? Fact060::LOADED : 0) |
                        ((op >> 12) == 6 && ((op >> 8) & 15) > 1 ? Fact060::BCC : 0));
    f.varies = (uint8_t)((r.usesExt ? Fact060::EXTENSION : 0) |
                         (row.how < T60H_VARIES ? 0 : row.how == T60H_BRANCH ? Fact060::BRANCH : Fact060::TIME));
    return f;
}

// A record as four words: whether two are the same, and a hash
struct Packed060 {
    uint32_t w[4];
    explicit Packed060(const Fact060& f)
        : w{f.ab | (uint32_t)f.exec << 16, f.quick | (uint32_t)f.base << 16 | (uint32_t)f.addr << 24,
            f.clocks | (uint32_t)f.row << 16 | (uint32_t)f.flags << 24,
            f.varies | (uint32_t)f.moveL << 8 | (uint32_t)f.opL << 16 | (uint32_t)f.moveDx << 24} {}
    bool same(const Packed060& o) const {
        return !((w[0] ^ o.w[0]) | (w[1] ^ o.w[1]) | (w[2] ^ o.w[2]) | (w[3] ^ o.w[3]));
    }
    uint32_t hash() const {
        const uint32_t h = (((w[0] * 0x01000193u ^ w[1]) * 0x01000193u ^ w[2]) * 0x01000193u ^ w[3]) * 0x9e3779b1u;
        return h >> 16;
    }
};

// Fills the table for the opcode op with the row code (buildTable()): each distinct record once, found by a hash.
// instruction: op has a handler of its own, so its row has a time for its effective address
template <int MODEL> void Core<MODEL>::noteFact060(uint16_t op, int code, bool instruction) {
    static const int LISTS = MODEL == 6 ? 2048 : 1;
    static uint16_t first[LISTS], next[MAX_FACTS060]; // lists of the records with the same hash; 0 ends one
    Fact060 f = {};
    if (instruction && rows060[code].how != T60H_NONE)
        f = fact060(op, code, Given060());
    else
        f.row = rows060[code].flags; // always an exception (finishTiming060())
    const Packed060 packed(f);
    const uint32_t h = packed.hash() % LISTS;
    int i = first[h];
    while (i && !packed.same(Packed060(facts060_[i]))) i = next[i];
    if (!i && factCount060_ < MAX_FACTS060 - 1) { // never more (facts_test): then record 0, which has no opcode
        i = ++factCount060_;
        facts060_[i] = f;
        next[i] = first[h];
        first[h] = (uint16_t)i;
    }
    factIndex060_[op] = (uint16_t)i;
}

template <int MODEL> YAC68K_ALWAYS_INLINE const Fact060& Core<MODEL>::factOf060(uint16_t op) {
    return facts060_[factIndex060_[op]];
}

// The stall of an instruction that uses the registers uses for addresses (slow: those as an index .W, *2 or *8) after
// a dispatch that changed those of changed (10.2, 3.): 2 for a base or another index, 3 for a slow index; none after
// the instructions of 10.2 (quick) but for a slow index, and 1 after MOVE.L <mem>,An (loaded)
static YAC68K_ALWAYS_INLINE int stall060(unsigned uses, unsigned slow, unsigned changed, unsigned quick,
                                         unsigned loaded) {
    const unsigned u = uses & changed;
    if (!u) return 0;
    if (u & slow) return 3;
    if (u & ~(quick | loaded)) return 2;
    return (u & ~quick) != 0;
}

// The unit begins stall clocks later: how much later it ends, as its waits for what was there before it hold some or
// all of them; the bus and the line that its own cycles keep busy are free later in the same way
template <int MODEL> int Core<MODEL>::stallUnit060(int stall) {
    Timing060& m = unit060_->time_;
    if (stall > m.busSlack) m.busFree += (uint64_t)(stall - m.busSlack);
    if (stall > m.lineSlack) m.lineFree += (uint64_t)(stall - m.lineSlack);
    return stall > m.slack ? stall - m.slack : 0;
}

// The dispatch of the instruction with the facts f that took clocks, with the index registers index (slow: those .W or
// scaled by 2 or 8): 0 if it goes to the secondary pipeline beside the one before (UM60 10.1, with PCR ESS set), else
// the stall of a register that the dispatch before changed and that it uses in an address (10.2, 3.) is added
template <int MODEL>
YAC68K_ALWAYS_INLINE int Core<MODEL>::dispatch060(const Fact060& f, unsigned index, unsigned slow, int clocks,
                                                      int allows) {
    Timing060& m = unit060_->time_;
    const unsigned uses = (unsigned)f.base << 8 | index;
    const unsigned changed = (unsigned)f.exec | f.quick; // by its opcode and extension word, not by value
    const unsigned loaded = f.flags & Fact060::LOADED ? f.exec : 0u;
    // One that waited for a fill (operand060()) is not beside the one before: it waits alone (10.3.4)
    if (m.pairable && (f.flags & Fact060::SECOND) && !(m.lastMem && (f.flags & Fact060::MEMORY)) && !m.fillWaited &&
        !(uses & (m.lastExec | m.lastAddr)) &&
        // Test 6, and its two exceptions: the pOEP is MOVE.L to Rx; or <op>.L to Dx and this is MOVE.L Dx,<mem>
        (!(f.ab & m.lastExec) || m.lastMoveL < 16 || (m.lastOpL < 8 && f.moveDx == m.lastOpL))) {
        // It waits with the first for a register that the dispatch before them changed (10.2, 3.)
        const int stall = stall060(uses, slow, m.prevChanged, m.prevQuick, m.prevLoaded) - m.lastStall;
        m.changed |= (uint16_t)changed;
        m.quick |= f.quick;
        m.loaded |= (uint16_t)loaded;
        m.pairable = false;
        return stall > 0 ? stallUnit060(stall) : 0;
    }
    int stall = stall060(uses, slow, m.changed, m.quick, m.loaded);
    if (stall) clocks += stallUnit060(stall);
    m.pairable = false;
    if ((unit060_->pcr_ & 1) && ((f.flags | allows) & Fact060::FIRST)) { // ESS: the next one may go beside it
        m.pairable = true;
        if (m.slack > stall) stall = m.slack;
        m.lastStall = (uint8_t)(stall < 255 ? stall : 255);
        m.prevChanged = m.changed;
        m.prevQuick = m.quick;
        m.prevLoaded = m.loaded;
        m.lastExec = f.exec;
        m.lastAddr = (uint16_t)(f.addr << 8);
        m.lastMem = (f.flags & Fact060::MEMORY) != 0;
        m.lastMoveL = f.moveL;
        m.lastOpL = f.opL;
    }
    m.changed = (uint16_t)changed;
    m.quick = f.quick;
    m.loaded = (uint16_t)loaded;
    return clocks;
}

// The time of an exception that the unit took (Table 10-26); it includes that of the instruction
template <int MODEL> int Core<MODEL>::exceptionTime060(int vector, uint16_t op) {
    switch (vector) {
    case 2: return exception060[T60_EXCEPTION_BUS_ERROR][0];
    case 3: return exception060[T60_EXCEPTION_ADDRESS_ERROR][0];
    case 4: return exception060[T60_EXCEPTION_ILLEGAL_INSTRUCTION][0];
    case 5: return exception060[T60_EXCEPTION_INTEGER_DIVIDE_BY_ZERO][0] + eaTime060(op & 63, 0, given060());
    case 6: return exception060[T60_EXCEPTION_CHK_INSTRUCTION][0] + eaTime060(op & 63, 0, given060());
    case 7: return exception060[T60_EXCEPTION_TRAPV_TRAPCC_INSTRUCTIONS][0];
    case 8: return exception060[T60_EXCEPTION_PRIVILEGE_VIOLATION][0];
    case 10: return exception060[T60_EXCEPTION_LINE_A_EMULATOR][0];
    case 11: return exception060[T60_EXCEPTION_LINE_F_EMULATOR][0];
    case 14: return exception060[T60_EXCEPTION_FORMAT_ERROR][0];
    case 48: return exception060[T60_EXCEPTION_FP_BRANCH_ON_UNORDERED_CONDITION][0];
    case 55: return exception060[T60_EXCEPTION_FP_UNIMPLEMENTED_DATA_TYPE][0];
    case 60: return exception060[T60_EXCEPTION_UNIMPLEMENTED_EA][0];
    case 61: return exception060[T60_EXCEPTION_UNIMPLEMENTED_INTEGER][0];
    }
    if ((vector & ~15) == 32) return exception060[T60_EXCEPTION_TRAP_INSTRUCTIONS][0];
    // 49 to 54, the FP exceptions; a trace and an interrupt have t020_.row instead (finishTiming060())
    int clocks = exception060[T60_EXCEPTION_FP_INEXACT_RESULT][0];
    if (unit060_->time_.fpPost) { // of FMOVE to memory or Dn itself: its time less 1 more (note 4 of 10-26)
        int rest;
        clocks += rowTime060(rows060[C60_FP], op, given060(), rest) - 1;
    }
    return clocks;
}

// An FP instruction, and one that synchronizes the pipeline (10.2, 6.: TAS and CAS too, and an exception), waits for
// the FPU (10-8); the second waits for the bus as well, for whichever is done last. An instruction waits before its
// first operand (beginInstr060()), an exception at its end
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::sync060(unsigned flags) {
    Timing060& m = unit060_->time_;
    m.synced = true;
    if (!(flags & (T60F_SYNC | T60F_FP))) return;
    uint64_t end = m.fpFree;
    const uint64_t now = now060(), fp = end - now, bus = m.busFree - now;
    if (fp > M68060Unit::BUS_AHEAD) end = now;
    if ((flags & T60F_SYNC) && bus <= M68060Unit::BUS_AHEAD && bus > end - now) end = m.busFree;
    waitUntil060(end, Timing060::NO_LIMIT);
}

// The end of a unit of so many clocks; rest: those that an FP instruction goes on beside the next ones (10-8)
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::charge060(int clocks, unsigned flags, int rest) {
    Timing020& t = t020_;
    Timing060& m = unit060_->time_;
    if (!m.synced) sync060(flags); // an exception: at its end
    int time = clocks + t.data;
    if (time == 0 && (t.carry & 1)) time = 1; // two branches in a row never take 0 together
    t.carry = (uint8_t)(time == 0 && flow_ && folds060(ird_)); // (one beside another instruction takes 0 too)
    cycles_ += (uint64_t)time;
    t.data = 0; // counted: an access error after the unit (finishWrites060(), needOpcode040()) adds it no more
    t.counting = false;
    m.own = m.ownFetch = false;
    if (flags & T60F_FP) m.fpFree = cycles_ + (uint64_t)rest;
}

// The end of an instruction (execOne()) with the facts f
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::endInstr060(const Fact060& f) {
    const Timing020& t = t020_;
    if (t.special) return finishTiming060();
    if (!(f.varies | t.ixCount)) return charge060(dispatch060(f, 0, 0, f.clocks), f.row);
    if (f.varies == Fact060::BRANCH) return endBranch060(f);
    endVaries060(f);
}

// The dispatch of the instruction t020_.op with the facts known, after or as if after its execution: returns its
// clocks. This one for Bcc, BRA, BSR, DBcc and FBcc (Fact060::BRANCH): whether it branched, its direction and what the
// branch cache said (Timing060::predicted) decide
template <int MODEL> YAC68K_ALWAYS_INLINE int Core<MODEL>::decideBranch060(const Fact060& known, Ended060& e) {
    const bool backward = t020_.var != 0;
    const int predicted = unit060_->time_.predicted;
    e.clocks = branchTime060(rows060[known.clocks], flow_, backward, predicted);
    e.rest = 0;
    e.flags = known.row;
    e.uses = (unsigned)known.base << 8;
    // A Bcc that is not taken allows one beside it if that was predicted, or if it was not predicted and is forward (10-6, 1)
    const bool expected = predicted == Timing060::CORRECTLY || (predicted == Timing060::NOT_PREDICTED && !backward);
    const int allows = (known.flags & Fact060::BCC) && !flow_ && expected ? Fact060::FIRST : 0;
    return dispatch060(known, 0, 0, e.clocks, allows);
}

// The same for the others. A brief index word adds only its register to what is known; with a full one, or if the first
// extension word decides, all is computed again
template <int MODEL> YAC68K_ALWAYS_INLINE int Core<MODEL>::decideVaries060(const Fact060& known, Ended060& e) {
    const Timing020& t = t020_;
    const Timing060& m = unit060_->time_;
    unsigned index = 0, slow = 0;
    bool again = (known.varies & Fact060::EXTENSION) != 0;
    for (int i = 0; i < t.ixCount; i++) {
        if (t.ixKind[i] != EA060_D8X) again = true;
        if (m.ixReg[i] >= 16) continue;
        index |= 1u << m.ixReg[i];
        if (m.ixSlow[i]) slow |= 1u << m.ixReg[i];
    }
    Fact060 f = known;
    e.clocks = f.clocks;
    e.rest = 0;
    if (again || (known.varies & Fact060::TIME)) {
        const Given060 g = given060();
        const int code = timeRows_[index_[t.op]];
        if (again) f = fact060(t.op, code, g);
        e.clocks = f.varies & Fact060::TIME ? rowTime060(rows060[code], t.op, g, e.rest) : f.clocks;
    }
    e.flags = f.row;
    e.uses = (unsigned)f.base << 8 | index;
    return dispatch060(f, index, slow, e.clocks);
}

// The branch or jump at pc ends: what the branch cache (UM60 5.11) said about it, in Timing060::predicted, and what it
// notes. The manual says only that it has 256 entries, 4 to a set, and "a five-state prediction model based on past
// execution history". The choices here: the five states are no entry, and a count from 0 to 3 that steps up when the
// branch is taken and down when it is not; from 2 on it is predicted as taken. Only a branch that is taken gets an entry,
// with 3. The set has the number of the address bits 7-2; an entry that is not valid is taken first, then each in turn
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::predict060(uint32_t pc, bool taken) {
    M68060Unit& u = *unit060_;
    Timing060& m = u.time_;
    m.predicted = Timing060::NOT_PREDICTED;
    if (!(cacr_ & CACR060_EBC)) return;
    const uint32_t tag = M68060Unit::branchTag(pc, sflag_);
    uint32_t* const set = u.branches_ + M68060Unit::branchSet(pc);
    int free = -1;
    for (int i = 3; i >= 0; i--) {
        const uint32_t e = set[i];
        if ((e & ~(uint32_t)M68060Unit::BRANCH_COUNT) == tag) {
            const uint32_t n = e & M68060Unit::BRANCH_COUNT;
            m.predicted = (n >= 2) == taken ? Timing060::CORRECTLY : Timing060::INCORRECTLY;
            if (taken ? n < 3 : n > 0) set[i] = taken ? e + 1 : e - 1;
            return;
        }
        if (!e) free = i;
    }
    if (!taken) return;
    if (free < 0) {
        free = u.branchCounter_;
        u.branchCounter_ = (uint8_t)((free + 1) & 3);
    }
    set[free] = tag | 3;
}

// The end of a branch, and of another instruction if more than the opcode decides
template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::endBranch060(const Fact060& known) {
    Ended060 e;
    predict060(frameInstr_, flow_);
    const int clocks = decideBranch060(known, e);
    charge060(clocks, e.flags, e.rest);
}

template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::endVaries060(const Fact060& known) {
    Ended060 e;
    if ((t020_.op & 0xff80) == 0x4e80 && fixedJump060(t020_.op)) predict060(frameInstr_, true);
    const int clocks = decideVaries060(known, e);
    charge060(clocks, e.flags, e.rest);
}

template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::finishTiming060() {
    const Timing020& t = t020_;
    unit060_->time_.pairable = false;
    unit060_->time_.changed = 0;
    if (t.row >= 0) // an interrupt or trace (beginInterrupt020(), beginTrace020())
        return charge060(exception060[t.row == R_TRACE ? T60_EXCEPTION_TRACE : T60_EXCEPTION_INTERRUPT][0], T60F_SYNC);
    // An exception that the unit took: special is set only with one (BKPT: the illegal instruction's)
    const int clocks = exceptionTime060(t.exc, t.op);
    unit060_->time_.fpPost = false;
    unit060_->time_.synced = false;
    charge060(clocks, T60F_SYNC);
}

// A double fault ends the unit (group0()): the exception processing that was under way (faultTiming020() has set its
// vector) takes its row of Table 10-26 (an access error: 19) on top of the bus cycles before it, and waits for the FPU
// and the bus, as when it does not halt (a choice: no row for it)
template <int MODEL> void Core<MODEL>::endHalted060() {
    unit060_->time_.synced = false;
    charge060(exceptionTime060(t020_.exc, t020_.op), T60F_SYNC);
}

// Before the handler of op: whether its bus cycles are in its row (busCycle060())
template <int MODEL> YAC68K_ALWAYS_INLINE const Fact060& Core<MODEL>::beginInstr060(uint16_t op) {
    Timing060& m = unit060_->time_;
    const Fact060& f = factOf060(op);
    const unsigned flags = f.row;
    m.own = (flags & T60F_OWN) != 0;
    m.ownWalk = (flags & T60F_WALK) != 0;
    m.ext = irc_;
    m.lineWait = m.lineFree;
    sync060(flags);
    return f;
}

} // namespace detail
} // namespace m68k
