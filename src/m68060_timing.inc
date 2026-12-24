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
//   4. Branches (Tables 10-17, 10-18): with the branch cache off (CACR EBC = 0) the columns "not predicted". With it
//      on, an estimate without its state: BRA, BSR, JMP and JSR count as predicted correctly, and so do a Bcc or DBcc
//      backward that is taken and one forward that is not; the others as predicted incorrectly.
//   5. Two instructions in a row never take 0 clocks together, so that run() always goes on.
// The rows that include their own bus cycles (MOVE16, CPUSH, CAS, TAS memory: their times are for a 2-1-1-1 memory or
// locked cycles) add only the wait states of them. The time of an exception (Table 10-26) includes that of the
// instruction that took it.
//
// What the manual does not give, and the choices here (README, "MC68060"):
// - The second instruction of a pair, the stalls after a register change: not yet (#200, level B).
// - A time printed "<= k" is k. MULS.L and MULU.L, DIVS.W and DIVU.W, the two rows of Scc: the manual gives the same.
// - Tables without columns for the PC-relative modes take those of An (BTST, the bit fields). An immediate source of
//   TST, MOVE to CCR and the dynamic BTST takes the column "Register" or "Memory" as the manual's (xxx) does.
// - EOR Dn,Dn takes the column op <ea>,Dn. The PACK and UNPK of -(An) take the column "Memory".
// - The exceptions without a row (BKPT, format error of RTE, the spurious interrupt) take those nearest to them:
//   BKPT the illegal instruction, every interrupt that of Interrupt, every other vector 19 clocks.
// - Outside an instruction (reset, a halted or stopped CPU), a bus cycle takes w clocks.
//
// Timing020 (t020_) has the counts of the unit; data: the clocks that the bus cycles add (1. and 2.); carry: bit 0 set
// if the last instruction took 0 clocks. M68060Unit::time_ has the rest.

#include "m68060_timing_data.inc"

namespace m68k {
namespace detail {

// How a row finds its cell (Row060::how)
enum : uint8_t {
    T60H_ONE,    // column a
    T60H_ONE_EA, // column a, and the calculation of the effective address in bits 5-0
    T60H_RM,     // column a for Dn, An or an immediate, else column b and the calculation
    T60H_EA,     // the column of the effective address in bits 5-0 (Row060::ea)
    T60H_MOVE,   // MOVE: the row of the source, the column of the destination
    T60H_MP,     // ADDX, SUBX, ABCD, SBCD, CMPM: column a for registers, b for memory
    T60H_BRANCH, // Bcc, BRA, BSR, DBcc: the columns of Table 10-17
    T60H_JUMP,   // JMP, JSR: Table 10-18, and the calculation
    T60H_MOVEM,  // column of the effective address, with n registers
    T60H_BF,     // bit fields: row a for less than 5 bytes, b for 5
    T60H_MOVE16, // 18, 11 if the line was read from the cache
    T60H_CACHE,  // CINV, CPUSH: row by the scope in bits 4-3, a for CINV, b for CPUSH
    T60H_PLPA,   // the row of an ATC hit, or of a miss (row + 1)
    T60H_MOVEC,  // the row of SFC, DFC, USP, VBR, PCR, or of the others (row + 1): column a for Rn to the register
    T60H_DIVL,   // DIVU.L or DIVS.L by var
    T60H_MOVES,  // MOVES: the column of the effective address; var: a write, two rows on; .L the next row
    T60H_NONE    // no row: the instruction always takes an exception (vector 61, illegal)
};
// Row060::flags
enum : uint8_t {
    T60F_SYNC = 1,    // synchronizes the pipeline (10.2, 6.)
    T60F_OWN = 2,     // its time includes its bus cycles: they add only their wait states
    T60F_AN_EA = 4,   // footnote 1 of Table 10-9: 1 more if the source is (Ay)+ or -(Ay) with Ay = An
    T60F_LONG_EA = 8, // footnote 3 of 10-9 (and 1 of 10-11, CAS): 1 more for modes other than Rn, (An), (An)+, -(An),
                   // (d16,An) (10-9 also (d16,PC))
    T60F_CAS = 16     // CAS: the calculation added too, as footnote 1 of 10-11 says
};

struct Row060 {
    const uint16_t* cells; // the first cell of the row
    const int8_t* ea;      // the columns of the effective addresses, for T60H_EA and T60H_MOVEM
    uint8_t a, b, how, flags;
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
            if (k >= 5 && (op & 0x3f) != 0x3c) return lng || k == 7 ? C60_CAS_L : C60_CAS_BW; // CAS2: vector 61
            return C60_NONE; // CAS2, CHK2, CMP2: vector 61
        }
        if (k == 7) return C60_MOVES; // the direction is in the extension word
        static const uint8_t bw[8] = {C60_ORI_BW, C60_ANDI_BW, C60_SUBI_BW, C60_ADDI_BW, 0, C60_EORI_BW, C60_CMPI_BW, 0};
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
        case 0x4848: return C60_NONE; // BKPT: the illegal instruction exception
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
        return C60_NONE;
    default: return C60_NONE; // 0xa: line A
    }
}

template <int MODEL> void Core<MODEL>::noteEntry060(int entry, uint16_t code) {
    timeRows_[entry] = code;
    timeEntry_[entry] = rows060[code].flags;
}

// ---------------------------------------------------------------- the counts during a unit

// The kind of the indexed mode that indexed020() decoded: brief (d8,An,Xi), full without memory indirection, memory
// indirect. For the PC: the kinds of the PC (eaKind060())
template <int MODEL> void Core<MODEL>::noteIndexed060(uint16_t ext) {
    const uint8_t k = !(ext & 0x0100) ? EA060_D8X : (ext & 7) ? EA060_MI : EA060_BDX;
    Timing020& t = t020_;
    if (t.ixCount < 2) t.ixKind[t.ixCount++] = k;
}

// The bus must be free before this cycle: the clocks that the instruction waits for buffered writes and pushes
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::busWait060() {
    Timing020& t = t020_;
    const uint64_t now = cycles_ + t.data, left = unit060_->time_.busFree - now;
    if (left <= M68060Unit::BUS_AHEAD) t.data = (uint16_t)(t.data + left);
}

// A cycle beside the instruction, of so many clocks
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::busBeside060(int clocks) {
    Timing060& m = unit060_->time_;
    const uint64_t now = cycles_ + t020_.data;
    const uint64_t left = m.busFree - now;
    m.busFree = (left <= M68060Unit::BUS_AHEAD ? m.busFree : now) + (uint64_t)clocks;
}

// One bus cycle (busCycle020()); its wait states go to cycles_ at once if the instruction waits for it
template <int MODEL> void Core<MODEL>::busCycle060(int waits, bool write) {
    Timing020& t = t020_;
    Timing060& m = unit060_->time_;
    if (!t.counting) {
        cycles_ += (uint64_t)(2 + waits);
        return;
    }
    if (inWalk_) { // a table search: 2 + w each, 6 more for a write, 2 for a read after the third
        busWait060();
        cycles_ += (uint64_t)waits;
        t.data = (uint16_t)(t.data + 2 + (write ? 6 : m.walkReads++ >= 3 ? 2 : 0));
        return;
    }
    if (m.own) { // MOVE16, CPUSH, CAS, TAS: in the row's time
        cycles_ += (uint64_t)waits;
        if (!write) m.ownReads++;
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
        }
        return;
    case Timing060::PUSH: busBeside060(2 + waits); return; // its other long words: LINE_REST
    case Timing060::BUFFERED: busBeside060(2 + waits); return;
    default: break;
    }
    if (write && m.kind != Timing060::PRECISE && (cacr_ & CACR060_ESB) && !busLocked_ && !inGroup0_) {
        busBeside060(2 + waits); // a write of a fast page, without caches: through the store buffer
        return;
    }
    busWait060();
    cycles_ += (uint64_t)waits;
    t.data = (uint16_t)(t.data + (write ? 5 : 4)); // 3 + w, 2 + w
}

// A cycle in CPU space (the acknowledge of an interrupt or BKPT, LPSTOP's broadcast): in the time of the row
template <int MODEL> void Core<MODEL>::plainCycle060() {
    if (!t020_.counting) cycles_ += 2;
}

// The start of a table search; unit 1: instructions
template <int MODEL> void Core<MODEL>::walk060(int unit) {
    Timing020& t = t020_;
    if (!t.counting) return;
    unit060_->time_.walkReads = 0;
    unit060_->time_.walks++;
    t.data = (uint16_t)(t.data + (unit ? 10 : 8));
}

// An operand of size bytes at addr in a page of the given mode, read or written: 1 or 2 clocks if it is misaligned in a
// cached page. A read and a write of the same operand (read-modify-write) take 2
template <int MODEL> void Core<MODEL>::misaligned060(uint32_t addr, int size, uint8_t mode, bool write) {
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
template <int MODEL> void Core<MODEL>::timedCycle060(const CycleClass& c, int n, bool write, uint8_t kind) {
    Timing060& m = unit060_->time_;
    const uint8_t old = m.kind;
    m.kind = kind;
    chargeCycle(c, n, write);
    m.kind = old;
}

// The start of a unit (beginTiming020())
template <int MODEL> void Core<MODEL>::beginUnit060() {
    Timing060& m = unit060_->time_;
    m.kind = Timing060::NONE;
    m.own = false;
    m.ownReads = m.walks = 0;
    m.misReadSet = false;
}

// ---------------------------------------------------------------- the end of a unit

// The kind of the effective address in bits 5-0 of f. slot: how many indexed modes come before it
template <int MODEL> int Core<MODEL>::eaKind060(int f, int slot) const {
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
        const int ix = slot < t020_.ixCount ? t020_.ixKind[slot] : EA060_D8X; // not decoded if an exception came first
        k = k == EA060_D8PC ? ix + (EA060_D8PC - EA060_D8X) : ix;
    }
    return k;
}

static_assert(EA060_MI == EA060_BDX + 1 && EA060_MIPC == EA060_BDPC + 1, "the memory indirect kinds");

// The time of Table 10-5 for the effective address in bits 5-0 of f
template <int MODEL> int Core<MODEL>::eaTime060(int f, int slot) const {
    return ea060[eaRowEa[eaKind060(f, slot)]][0];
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
    if (c < 0 && k >= EA060_D16PC && k <= EA060_BDPC) c = columns[k - (EA060_D16PC - EA060_D16)];
    if (c < 0 || cells[c] == NONE_060) return -1;
    return cells[c] + more;
}

// The clocks of the instruction op, whatever it did, and the flags of its row
template <int MODEL> int Core<MODEL>::rowTime060(uint16_t op, unsigned& flags) {
    const Timing020& t = t020_;
    const Timing060& m = unit060_->time_;
    const Row060& r = rows060[timeRows_[index_[op]]];
    flags = r.flags;
    const int f = op & 63, mode = (op >> 3) & 7, sz = (op >> 6) & 3;
    int clocks = -1;
    switch (r.how) {
    case T60H_ONE: clocks = r.cells[r.a]; break;
    case T60H_ONE_EA: clocks = r.cells[r.a] + eaTime060(f, 0); break;
    case T60H_RM: // a row without "Register" (the dynamic BTST of an immediate) takes "Memory"
        if ((mode <= 1 || f == 0x3c) && r.cells[r.a] != NONE_060)
            clocks = r.cells[r.a];
        else
            clocks = r.cells[r.b] + eaTime060(f, 0);
        break;
    case T60H_EA: clocks = eaCell060(r.cells, r.ea, eaKind060(f, 0)); break;
    case T60H_MOVEM: {
        const int c = eaCell060(r.cells, r.ea, eaKind060(f, 0));
        if (c >= 0) clocks = (c & 0x1fff) + (c >> 13) * t.n;
        break;
    }
    case T60H_MOVE: {
        const bool indexed = (f >= 0x30 && f < 0x38) || f == 0x3b; // the destination's is the second one
        const int from = eaKind060(f, 0), to = eaKind060((op >> 9 & 7) | (op >> 3 & 0x38), indexed);
        int more = 0, row = from, column = to;
        if (row == EA060_MI || row == EA060_MIPC) row--, more += 2;
        if (column == EA060_MI) column--, more += 2;
        const int c = move060[moveRowEa[row]][moveColumnEa[column]];
        clocks = c == NONE_060 ? -1 : c + more;
        break;
    }
    case T60H_MP: clocks = r.cells[mode ? r.b : r.a]; break;
    case T60H_BRANCH: {
        // The columns of Table 10-17: not predicted forward taken, not taken, backward taken, not taken; predicted
        // correctly taken, not taken; predicted incorrectly. var: backward
        const bool taken = flow_, backward = t.var != 0;
        int c;
        if (!(cacr_ & CACR060_EBC)) {
            c = (backward ? 2 : 0) + !taken;
        } else if (r.a) { // BRA, BSR
            c = 4;
        } else {
            c = backward == taken ? (taken ? 4 : 5) : 6;
        }
        clocks = r.cells[c];
        if (clocks == NONE_060) clocks = r.cells[backward ? 2 : 0]; // BRA, BSR: always taken
        break;
    }
    case T60H_JUMP: {
        const int k = eaKind060(f, 0);
        const bool fixed = k == EA060_D16PC || k == EA060_ABSW || k == EA060_ABSL;
        const uint16_t* cells = r.cells + (fixed ? (k == EA060_D16PC ? 0 : 1) : 2) * T60_JUMP_COLUMNS;
        const bool backward = (int32_t)(pc_ - frameInstr_) <= 0;
        clocks = cells[(cacr_ & CACR060_EBC) ? T60_JUMP_C_PREDICTED_CORRECTLY_AS_TAKEN
                                             : backward ? T60_JUMP_C_NOT_PREDICTED_BACKWARD_TAKEN
                                                        : T60_JUMP_C_NOT_PREDICTED_FORWARD_TAKEN] +
                 eaTime060(f, 0);
        break;
    }
    case T60H_BF: {
        const uint16_t* cells = t.var ? r.cells + T60_BITFIELD_COLUMNS : r.cells;
        clocks = eaCell060(cells, bitFieldColumnEa, eaKind060(f, 0));
        break;
    }
    case T60H_MOVE16: clocks = m.ownReads ? 18 : 11; break;
    case T60H_CACHE: {
        const int scope = (op >> 3) & 3; // 1 line, 2 page, 3 all
        static const uint8_t cinv[4] = {0, T60_MISC_CINVL, T60_MISC_CINVP, T60_MISC_CINVA};
        static const uint8_t cpush[4] = {0, T60_MISC_CPUSHL, T60_MISC_CPUSHP, T60_MISC_CPUSHA};
        clocks = misc060[r.a ? cpush[scope] : cinv[scope]][T60_MISC_C_MEMORY];
        break;
    }
    case T60H_PLPA: clocks = r.cells[m.walks ? T60_MISC_COLUMNS : 0]; break;
    case T60H_MOVEC: clocks = (r.cells + (t.var ? T60_MISC_COLUMNS : 0))[r.a]; break;
    case T60H_DIVL:
        clocks = standard060[t.var ? T60_STANDARD_DIVS_LONG : T60_STANDARD_DIVU_LONG][T60_STANDARD_C_OP_EA_DN] +
                 eaTime060(f, 0);
        break;
    case T60H_MOVES:
        clocks = eaCell060(r.cells + ((t.var ? 2 : 0) + (sz == 2)) * T60_MOVES_COLUMNS, r.ea, eaKind060(f, 0));
        break;
    default: break;
    }
    if (clocks < 0) return 1; // a mode that the tables leave out
    clocks &= 0x1fff;
    if (r.flags & (T60F_AN_EA | T60F_LONG_EA | T60F_CAS)) {
        if (r.flags & T60F_AN_EA && (mode == 3 || mode == 4) && (op & 7) == ((op >> 9) & 7)) clocks++;
        if (r.flags & T60F_CAS && mode > 5) clocks += eaTime060(f, 0);
        if (r.flags & T60F_LONG_EA && mode > 5 && f != 0x3a) clocks++;
    }
    return clocks;
}

// The time of an exception that the unit took (Table 10-26); it includes that of the instruction
template <int MODEL> int Core<MODEL>::exceptionTime060(int vector, uint16_t op) {
    switch (vector) {
    case 2: return exception060[T60_EXCEPTION_BUS_ERROR][0];
    case 3: return exception060[T60_EXCEPTION_ADDRESS_ERROR][0];
    case 4: return exception060[T60_EXCEPTION_ILLEGAL_INSTRUCTION][0];
    case 5: return exception060[T60_EXCEPTION_INTEGER_DIVIDE_BY_ZERO][0] + eaTime060(op & 63, 0);
    case 6: return exception060[T60_EXCEPTION_CHK_INSTRUCTION][0] + eaTime060(op & 63, 0);
    case 7: return exception060[T60_EXCEPTION_TRAPV_TRAPCC_INSTRUCTIONS][0];
    case 8: return exception060[T60_EXCEPTION_PRIVILEGE_VIOLATION][0];
    case 9: return exception060[T60_EXCEPTION_TRACE][0];
    case 10: return exception060[T60_EXCEPTION_LINE_A_EMULATOR][0];
    case 11: return exception060[T60_EXCEPTION_LINE_F_EMULATOR][0];
    case 14: return exception060[T60_EXCEPTION_FORMAT_ERROR][0];
    case 48: return exception060[T60_EXCEPTION_FP_BRANCH_ON_UNORDERED_CONDITION][0];
    case 55: return exception060[T60_EXCEPTION_NONSUPPORTED_FP][0];
    case 60: return exception060[T60_EXCEPTION_UNIMPLEMENTED_EA][0];
    case 61: return exception060[T60_EXCEPTION_UNIMPLEMENTED_INTEGER][0];
    }
    if ((vector & ~15) == 32) return exception060[T60_EXCEPTION_TRAP_INSTRUCTIONS][0];
    if (vector >= 49 && vector <= 54) return exception060[T60_EXCEPTION_FP_INEXACT_RESULT][0];
    if (vector >= 24 && vector <= 31) return exception060[T60_EXCEPTION_INTERRUPT][0];
    return 19;
}

// The end of a unit of so many clocks
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::charge060(int clocks, unsigned flags) {
    Timing020& t = t020_;
    if (flags & T60F_SYNC) busWait060();
    int time = clocks + t.data;
    if (time == 0 && (t.carry & 1)) time = 1; // two in a row never take 0 together
    t.carry = (uint8_t)(time == 0);
    cycles_ += (uint64_t)time;
    t.counting = false;
    unit060_->time_.own = false;
}

// The end of an instruction (execOne())
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::endInstr060() {
    if (t020_.special) return finishTiming060();
    unsigned flags;
    const int clocks = rowTime060(t020_.op, flags);
    charge060(clocks, flags);
}

template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::finishTiming060() {
    const Timing020& t = t020_;
    if (t.row >= 0) // an interrupt or trace (beginInterrupt020(), beginTrace020())
        return charge060(exception060[t.row == R_TRACE ? T60_EXCEPTION_TRACE : T60_EXCEPTION_INTERRUPT][0], T60F_SYNC);
    if (t.exc >= 0) return charge060(exceptionTime060(t.exc, t.op), T60F_SYNC);
    unsigned flags;
    const int clocks = rowTime060(t.op, flags);
    charge060(clocks, flags);
}

// Before the handler of op: whether its bus cycles are in its row (busCycle060())
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::beginInstr060(uint16_t op) {
    Timing060& m = unit060_->time_;
    const unsigned flags = (unsigned)timeEntry_[index_[op]];
    m.own = (flags & T60F_OWN) != 0;
}

} // namespace detail
} // namespace m68k
