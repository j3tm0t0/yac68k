// The MC68040's instruction timing: Core<MODEL> with MODEL == 4 (included from m68k_core.inc, after m68020_timing.inc).
// The functions of the 68020's timing that the rest of the core calls hand over to those here.
//
// Source: M68040 User's Manual (UM40) section 10, and section 7 for the bus. The manual gives two times for each
// instruction and addressing mode, all accesses in the caches: that of the <ea> calculate stage and that of the
// execute stage. "2L + 1" clocks to execute: 1 clock, after a lead of 2 clocks in which the execute stage can still be
// busy with the instruction before. The bus cycles that happen are exact; the clocks here follow the manual's rules
// (UM40 10-3 to 10-7), which are themselves an approximation of the chip.
//
// The model. An instruction's time is what the end of its execute stage is later than that of the instruction before.
// The only state between instructions is how far the calculate stage is ahead, beyond the 2 clocks of instructions that
// take 1 clock in each stage ("ahead"), the time of the last execution, and until when the bus and the FPU are busy:
//   1. time = base + what is left of the lead: max(0, lead - ahead).
//   2. ahead grows by time - calculate, and is never below 0: then the execute stage waits, and time grows instead.
//   3. An instruction that interlocks the stages (the rows with that note, and every indexed mode) and waits longer
//      than its lead keeps the calculate stage for the rest of the wait (UM40 10-4, Figure 10-3).
//   4. Only one instruction can wait in the <ea> fetch stage, so ahead is at most time + the last base - 2.
//   5. An instruction that synchronizes starts with ahead = 0 and after the last bus cycle.
// With the stage times that Figures 10-1 to 10-3 print, this gives their clocks.
//
// The bus. A cycle takes 2 clocks, the further three long words of a line 1 clock each (UM40 7-13, 7-20: a burst).
//   - The first cycle of an operand's read adds its clocks to the execute time (UM40 10-3), and so does each cycle of
//     an operand that takes several, or of one that is not cached.
//   - The first cycle of the fetch at the target of a change of flow adds its clocks to the calculate time.
//   - Writes, pushes, the rest of a line and the other fetches use the bus beside the stages. An instruction waits only
//     if they are more than BUS_AHEAD clocks behind (three write-backs: UM40 8-24 has WB1 to WB3).
//   - The cycles of a table search count at once. TAS, CAS and CAS2 have theirs in their times.
//   - Wait states (Cpu::addCycles() and those of a bus class) count at once, also for writes.
// Outside a unit (reset, and the acknowledge cycle before one) a cycle takes 2 clocks too.
//
// The FPU works beside the integer unit: an instruction for it waits until the one before is complete, without the
// overlap of the FPU's own three stages. How long it takes is Fpu040::clocks() (src/fpu_040.cpp).
//
// What the manual does not give, and the choices here (README, "MC68040"):
// - Exceptions: 16 clocks, the time of TRAP and of the unimplemented instructions, for all without a time of their own
//   (interrupt, trace, privilege violation, access error, address error), and the bus cycles of long frames as above.
//   CHK, CHK2, the format error and the FP exceptions as the manual has it for a division by zero (UM40 10-20): 16 and
//   the calculate time of the instruction. RTE that goes on with an exception (frame $7 with CU, CT or CP, and $3): its
//   row and 16.
// - STOP: as MOVE to SR. CMPA.W as CMPA.L, LINK.L as LINK. PTEST: 25 clocks less the 12 of the three
//   descriptors in the manual's measurement, and the cycles of the search. CPUSHP and CPUSHA: 267 clocks, and for each
//   line pushed what its bus cycles take beyond 1 clock (UM40 Table 10-4: 11 + 256 x Line).
// - MOVE from (BR,Xn): as (b16,BR,Xn). MOVE to SR from (BR,Xn), which has dashes: between its neighbours. FMOVEM from
//   (d16,PC): the row that is printed for an immediate, which FMOVEM does not have. FRESTORE relative to the PC: 1
//   clock more in both stages, as the manual says for BR = PC. BTST Dn,#: as Dn.
// - FMOVEM of 2 or 3 control registers: 1 clock more for each. FTST: as FCMP in the integer unit, as FMOVE in the FPU.
// - The host's Bus does not say whether a line can burst, so it always does.
//
// Timing020 (t020_) has the counts of the unit, with other meanings here: data: the clocks of the bus cycles that the
// execute stage waits for; fetchLongs: those that the calculate stage waits for; fetchCycles: those beside the stages;
// carryNext: the next fetch is that of a new flow; carry: ahead in bits 3-0, in bits 7-4 the base of the last
// instruction - 1 (at most 14), or AFTER_MOVE16.

namespace m68k {
namespace detail {

// The times of a row in one word: calculate, lead and base. Rows can be added
static constexpr uint32_t C(unsigned calculate, unsigned lead, unsigned base) {
    return calculate | lead << 10 | base << 16;
}
// How a row uses the stages. LOCK: interlocks them. SYNC: also waits for the bus and starts with empty stages.
// OWN_BUS: its time includes its operand cycles. FP_UNIT: waits for the FPU
enum : unsigned { LOCK = 1, SYNC = 3, OWN_BUS = 4, FP_UNIT = 8, MOVE16 = 16 };
static constexpr unsigned BUS_AHEAD = CpuCore::BUS_AHEAD040, AFTER_MOVE16 = 15, MAX_FP_CLOCKS = 255;
static constexpr uint32_t EXCEPTION040 = C(16, 0, 16);

// The columns of the tables of UM40 10.6 and 10.7 (there: the rows): the addressing modes. BR: base register; COL_BR
// (BR,Xn), COL_BD (bd,BR,Xn), then ([bd,BR,Xn]), ([bd,BR,Xn],od), ([bd,BR],Xn) and ([bd,BR],Xn,od)
enum Column040 {
    COL_DN, COL_AN, COL_AI, COL_PI, COL_PD, COL_DI, COL_DIPC, COL_ABS, COL_IMM, COL_IX, COL_IXPC, COL_BR, COL_BD,
    COL_PRE, COL_PREOD, COL_POST, COL_POSTOD, COL_COUNT,
    COL_PC = 0x20 // with an indexed column: BR is the PC
};
static const uint8_t columns040[64] = {
    COL_DN, COL_DN, COL_DN, COL_DN, COL_DN, COL_DN, COL_DN, COL_DN,
    COL_AN, COL_AN, COL_AN, COL_AN, COL_AN, COL_AN, COL_AN, COL_AN,
    COL_AI, COL_AI, COL_AI, COL_AI, COL_AI, COL_AI, COL_AI, COL_AI,
    COL_PI, COL_PI, COL_PI, COL_PI, COL_PI, COL_PI, COL_PI, COL_PI,
    COL_PD, COL_PD, COL_PD, COL_PD, COL_PD, COL_PD, COL_PD, COL_PD,
    COL_DI, COL_DI, COL_DI, COL_DI, COL_DI, COL_DI, COL_DI, COL_DI,
    COL_IX, COL_IX, COL_IX, COL_IX, COL_IX, COL_IX, COL_IX, COL_IX,
    COL_ABS, COL_ABS, COL_DIPC, COL_IX, COL_IMM, COL_IMM, COL_IMM, COL_IMM};

// The tables. 0: the instruction does not have the mode. The names are those of the first instruction of a table;
// _IMM and _DN: the bit number is immediate or in Dn; FP: FP instructions with a source operand, FOUT: FMOVE to <ea>
enum Group040 {
    G_ADD, G_ADDA, G_ADDI, G_ADDQ, G_ASL, G_LSL, G_BCHG_IMM, G_BCHG_DN, G_BFCHG, G_BFEXT, G_BFFFO, G_BFINS, G_BFTST,
    G_BTST_IMM, G_BTST_DN, G_CAS, G_CHK, G_CHK2, G_CLR, G_CMP, G_CMPA, G_CMPI, G_CMP2, G_DIV_W, G_DIV_L, G_JMP,
    G_JSR, G_LEA, G_FROM_CCR, G_TO_CCR, G_FROM_SR, G_TO_SR, G_MOVEA_L, G_MOVEA_W, G_MOVEM_MEM, G_MOVEM_REG,
    G_MOVES_AN, G_MOVES_DN, G_MOVES_MEM, G_MULS_W, G_MULS_L, G_MULU_W, G_MULU_L, G_NBCD, G_NEG, G_PEA, G_ROL, G_ROXL,
    G_SCC, G_SUBA, G_TAS, G_FP_BW, G_FP_LS, G_FP_D, G_FP_X, G_FOUT_INT, G_FOUT_SD, G_FOUT_X, G_FCONTROL, G_FMOVEM,
    G_FSCC, G_FSAVE_IDLE, G_FSAVE_SHORT, G_FSAVE_LONG, G_FRESTORE_IDLE, G_FRESTORE_SHORT, G_FRESTORE_LONG,
    G_COUNT
};

static const uint32_t groups040[G_COUNT][COL_COUNT] = {
    // ADD
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1),
     C(3, 0, 3), C(5, 1, 4), C(6, 1, 5), C(7, 1, 6), C(10, 1, 9), C(11, 1, 11), C(11, 3, 8), C(12, 3, 10)},
    // ADDA
    {C(1, 0, 2), C(1, 0, 1), C(1, 0, 2), C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), C(3, 2, 2), C(1, 0, 2), C(1, 0, 1),
     C(4, 0, 5), C(5, 1, 5), C(6, 1, 6), C(7, 1, 7), C(10, 1, 10), C(11, 1, 12), C(11, 3, 9), C(12, 3, 11)},
    // ADDI
    {C(1, 0, 1), 0, C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), 0, C(2, 1, 1), 0, C(3, 0, 3), 0, C(7, 1, 6),
     C(8, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // ADDQ
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), 0, C(1, 0, 1), 0, C(3, 0, 3), 0,
     C(7, 1, 6), C(8, 1, 7), C(10, 1, 9), C(11, 1, 11), C(11, 3, 8), C(12, 3, 10)},
    // ASL
    {0, 0, C(1, 0, 3), C(1, 0, 3), C(1, 0, 3), C(1, 0, 3), 0, C(1, 0, 3), 0, C(3, 0, 5), 0, C(7, 1, 8), C(8, 1, 9),
     C(10, 1, 11), C(11, 1, 12), C(11, 3, 10), C(12, 3, 11)},
    // LSL
    {0, 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), 0, C(1, 0, 2), 0, C(3, 0, 4), 0, C(7, 1, 7), C(8, 1, 8),
     C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // BCHG_IMM
    {C(1, 0, 3), 0, C(1, 0, 3), C(1, 0, 3), C(1, 0, 3), C(2, 1, 3), 0, C(2, 1, 3), 0, C(3, 0, 5), 0, C(7, 1, 8),
     C(8, 1, 9), C(10, 1, 11), C(11, 1, 12), C(11, 3, 10), C(12, 3, 11)},
    // BCHG_DN
    {C(1, 0, 4), 0, C(1, 0, 4), C(1, 0, 4), C(1, 0, 4), C(1, 0, 4), 0, C(1, 0, 4), 0, C(3, 0, 6), 0, C(7, 1, 9),
     C(8, 1, 10), C(10, 1, 12), C(11, 1, 13), C(11, 3, 11), C(12, 3, 12)},
    // BFCHG
    {0, 0, C(9, 2, 8), 0, 0, C(9, 2, 8), 0, C(9, 2, 8), 0, C(10, 0, 11), 0, C(13, 1, 13), C(14, 1, 14), C(16, 1, 16),
     C(17, 1, 17), C(17, 3, 15), C(18, 3, 16)},
    // BFEXT
    {0, 0, C(9, 2, 7), 0, 0, C(9, 2, 7), C(10, 3, 7), C(9, 2, 7), 0, C(10, 0, 10), C(11, 1, 10), C(13, 1, 12),
     C(14, 1, 13), C(16, 1, 15), C(17, 1, 16), C(17, 3, 14), C(18, 3, 15)},
    // BFFFO
    {0, 0, C(9, 2, 9), 0, 0, C(9, 2, 9), C(10, 3, 9), C(9, 2, 9), 0, C(10, 0, 12), C(11, 1, 12), C(13, 1, 14),
     C(14, 1, 15), C(16, 1, 17), C(17, 1, 18), C(17, 3, 16), C(18, 3, 17)},
    // BFINS
    {0, 0, C(9, 2, 7), 0, 0, C(9, 2, 7), 0, C(9, 2, 7), 0, C(10, 0, 10), 0, C(13, 1, 12), C(14, 1, 13), C(16, 1, 15),
     C(17, 1, 16), C(17, 3, 14), C(18, 3, 15)},
    // BFTST
    {0, 0, C(9, 2, 7), 0, 0, C(9, 2, 7), C(10, 3, 7), C(9, 2, 7), 0, C(10, 0, 10), C(11, 1, 10), C(13, 1, 12),
     C(14, 1, 13), C(16, 1, 15), C(17, 1, 16), C(17, 3, 14), C(18, 3, 15)},
    // BTST_IMM
    {C(1, 0, 1), 0, C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(2, 1, 1), C(3, 2, 1), C(2, 1, 1), 0, C(3, 0, 3),
     C(5, 1, 4), C(7, 1, 6), C(8, 1, 7), C(10, 1, 9), C(11, 1, 10), C(11, 3, 8), C(12, 3, 9)},
    // BTST_DN
    {C(1, 0, 2), 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(3, 2, 2), C(1, 0, 2), C(1, 0, 2), C(3, 0, 4),
     C(5, 1, 5), C(6, 1, 7), C(7, 1, 8), C(9, 1, 10), C(10, 1, 11), C(10, 3, 9), C(11, 3, 10)},
    // CAS
    {0, 0, C(36, 6, 31), C(37, 5, 31), C(37, 5, 31), C(37, 5, 31), 0, C(36, 5, 31), 0, C(36, 0, 36), 0, C(36, 1, 35),
     C(37, 1, 36), C(42, 0, 40), C(42, 1, 41), C(42, 3, 38), C(42, 3, 39)},
    // CHK
    {C(8, 1, 7), 0, C(9, 2, 7), C(9, 2, 7), C(9, 2, 7), C(9, 2, 7), C(10, 3, 7), C(9, 2, 7), C(8, 1, 7),
     C(10, 0, 10), C(11, 1, 10), C(12, 1, 11), C(13, 1, 12), C(16, 1, 15), C(17, 1, 16), C(17, 3, 14), C(18, 3, 15)},
    // CHK2
    {0, 0, C(11, 2, 9), 0, 0, C(11, 2, 9), C(12, 3, 9), C(11, 2, 9), 0, C(13, 1, 12), C(14, 2, 12), C(15, 2, 13),
     C(16, 2, 14), C(19, 2, 17), C(20, 2, 18), C(20, 4, 16), C(21, 4, 17)},
    // CLR
    {C(1, 0, 1), 0, C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), 0, C(1, 0, 1), 0, C(3, 0, 3), 0, C(6, 1, 5),
     C(7, 1, 6), C(9, 1, 8), C(10, 1, 9), C(10, 3, 7), C(11, 3, 8)},
    // CMP
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1),
     C(3, 0, 3), C(5, 1, 4), C(6, 1, 5), C(7, 1, 6), C(9, 1, 8), C(10, 1, 9), C(10, 3, 7), C(11, 3, 8)},
    // CMPA
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1),
     C(3, 0, 3), C(5, 1, 4), C(6, 1, 5), C(7, 1, 6), C(9, 1, 8), C(10, 1, 9), C(10, 3, 7), C(11, 3, 8)},
    // CMPI
    {C(1, 0, 1), 0, C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(3, 2, 1), C(2, 1, 1), 0, C(3, 0, 3),
     C(5, 2, 4), C(6, 2, 5), C(7, 2, 6), C(9, 2, 8), C(10, 2, 9), C(10, 4, 7), C(11, 4, 8)},
    // CMP2
    {0, 0, C(13, 2, 11), 0, 0, C(13, 2, 11), C(14, 3, 11), C(13, 2, 11), 0, C(15, 1, 14), C(16, 2, 14), C(17, 2, 15),
     C(18, 2, 16), C(21, 2, 19), C(22, 2, 20), C(22, 4, 18), C(23, 4, 19)},
    // DIV_W
    {C(8, 0, 27), 0, C(8, 0, 27), C(8, 0, 27), C(8, 0, 27), C(8, 0, 27), C(11, 3, 27), C(8, 0, 27), C(8, 0, 27),
     C(11, 0, 30), C(12, 1, 30), C(13, 1, 31), C(14, 1, 32), C(17, 1, 35), C(18, 1, 36), C(18, 3, 34), C(19, 3, 35)},
    // DIV_L
    {C(9, 0, 44), 0, C(9, 0, 44), C(9, 0, 44), C(9, 0, 44), C(11, 2, 44), C(12, 3, 44), C(11, 2, 44), C(10, 1, 44),
     C(12, 0, 47), C(13, 1, 47), C(14, 1, 48), C(15, 1, 49), C(18, 1, 52), C(19, 1, 53), C(19, 3, 51), C(20, 3, 52)},
    // JMP
    {0, 0, C(3, 2, 1), 0, 0, C(4, 3, 1), C(6, 5, 1), C(3, 2, 1), 0, C(6, 0, 6), C(7, 1, 6), C(8, 1, 7), C(9, 1, 8),
     C(12, 1, 11), C(12, 1, 11), C(13, 3, 10), C(14, 3, 11)},
    // JSR
    {0, 0, C(3, 2, 1), 0, 0, C(4, 3, 1), C(6, 5, 1), C(3, 2, 1), 0, C(6, 0, 6), C(7, 1, 6), C(8, 1, 7), C(9, 1, 8),
     C(12, 1, 11), C(13, 1, 12), C(13, 3, 10), C(14, 3, 11)},
    // LEA
    {0, 0, C(1, 0, 1), 0, 0, C(2, 1, 1), C(4, 3, 1), C(1, 0, 1), 0, C(4, 0, 4), C(5, 1, 4), C(6, 1, 5), C(7, 1, 6),
     C(9, 1, 8), C(10, 1, 9), C(10, 3, 7), C(11, 3, 8)},
    // FROM_CCR
    {C(1, 0, 2), 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), 0, C(1, 0, 2), 0, C(3, 0, 4), 0, C(6, 1, 6),
     C(7, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // TO_CCR
    {C(1, 0, 2), 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(3, 2, 2), C(1, 0, 2), C(1, 0, 2), C(3, 0, 4),
     C(4, 1, 4), C(6, 1, 6), C(7, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // FROM_SR
    {C(2, 1, 2), 0, C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), 0, C(2, 1, 2), 0, C(4, 0, 5), 0, C(6, 1, 6),
     C(7, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // TO_SR
    {C(9, 1, 8), 0, C(10, 2, 8), C(10, 2, 8), C(10, 2, 8), C(10, 2, 8), C(11, 3, 8), C(10, 2, 8), C(9, 1, 8),
     C(11, 0, 11), C(12, 1, 11), C(13, 1, 12), C(14, 1, 13), C(17, 1, 16), C(18, 1, 17), C(18, 3, 15), C(19, 3, 16)},
    // MOVEA_L
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1),
     C(4, 0, 4), C(5, 1, 4), C(6, 1, 5), C(7, 1, 6), C(10, 1, 9), C(11, 1, 10), C(11, 3, 8), C(12, 3, 9)},
    // MOVEA_W
    {C(1, 0, 1), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(3, 2, 2), C(1, 0, 2), C(1, 0, 1),
     C(4, 0, 5), C(5, 1, 5), C(6, 1, 6), C(7, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // MOVEM_MEM
    {0, 0, C(2, 1, 1), 0, C(2, 1, 1), C(2, 1, 1), 0, C(2, 1, 1), 0, C(9, 2, 7), 0, C(11, 3, 8), C(12, 3, 9),
     C(15, 3, 12), C(16, 3, 13), C(16, 5, 11), C(17, 5, 12)},
    // MOVEM_REG
    {0, 0, C(3, 1, 2), C(3, 1, 2), 0, C(3, 1, 2), C(4, 2, 2), C(3, 1, 2), 0, C(10, 2, 8), C(11, 3, 8), C(12, 3, 9),
     C(13, 3, 10), C(16, 3, 13), C(17, 3, 14), C(17, 5, 12), C(18, 5, 13)},
    // MOVES_AN
    {0, 0, C(28, 4, 24), C(28, 4, 24), C(17, 2, 15), C(29, 4, 24), 0, C(17, 2, 15), 0, C(29, 1, 27), 0, C(21, 2, 19),
     C(22, 2, 20), C(35, 2, 32), C(31, 2, 29), C(36, 4, 31), C(32, 4, 28)},
    // MOVES_DN
    {0, 0, C(20, 4, 19), C(20, 4, 19), C(11, 0, 12), C(21, 4, 19), 0, C(11, 4, 10), 0, C(21, 1, 22), 0, C(15, 2, 14),
     C(16, 2, 15), C(26, 2, 27), C(23, 2, 24), C(27, 4, 26), C(24, 4, 23)},
    // MOVES_MEM
    {0, 0, C(13, 4, 9), C(13, 4, 9), C(11, 2, 9), C(14, 4, 9), 0, C(11, 2, 9), 0, C(14, 1, 12), 0, C(15, 2, 13),
     C(16, 2, 14), C(21, 2, 17), C(20, 2, 18), C(21, 4, 16), C(21, 4, 17)},
    // MULS_W
    {C(1, 0, 16), 0, C(1, 0, 16), C(1, 0, 16), C(1, 0, 16), C(1, 0, 16), C(3, 2, 16), C(1, 0, 16), C(1, 0, 16),
     C(3, 0, 18), C(5, 1, 19), C(6, 1, 20), C(7, 1, 21), C(9, 1, 23), C(10, 1, 24), C(10, 3, 22), C(11, 3, 23)},
    // MULS_L
    {C(1, 0, 20), 0, C(1, 0, 20), C(1, 0, 20), C(1, 0, 20), C(2, 0, 20), C(3, 2, 20), C(2, 0, 20), C(1, 0, 20),
     C(3, 0, 22), C(5, 1, 23), C(6, 1, 24), C(7, 1, 25), C(9, 1, 27), C(10, 1, 28), C(10, 3, 26), C(11, 3, 27)},
    // MULU_W
    {C(1, 0, 14), 0, C(1, 0, 14), C(1, 0, 14), C(1, 0, 14), C(1, 0, 14), C(3, 0, 14), C(1, 0, 14), C(1, 0, 14),
     C(3, 0, 16), C(5, 1, 17), C(6, 1, 18), C(7, 1, 19), C(9, 1, 21), C(10, 1, 22), C(10, 3, 20), C(11, 3, 21)},
    // MULU_L
    {C(1, 0, 20), 0, C(1, 0, 20), C(1, 0, 20), C(1, 0, 20), C(2, 0, 20), C(3, 0, 20), C(2, 0, 20), C(1, 0, 20),
     C(3, 0, 22), C(5, 1, 23), C(6, 1, 24), C(7, 1, 25), C(9, 1, 27), C(10, 1, 28), C(10, 3, 26), C(11, 3, 27)},
    // NBCD
    {C(1, 0, 3), 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), 0, C(1, 0, 2), 0, C(3, 0, 4), 0, C(6, 1, 6),
     C(7, 1, 7), C(9, 1, 9), C(10, 1, 10), C(10, 3, 8), C(11, 3, 9)},
    // NEG
    {C(1, 0, 1), 0, C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), 0, C(1, 0, 1), 0, C(3, 0, 3), 0, C(6, 1, 5),
     C(7, 1, 6), C(9, 1, 8), C(10, 1, 9), C(10, 3, 7), C(11, 3, 8)},
    // PEA
    {0, 0, C(2, 1, 1), 0, 0, C(2, 1, 1), C(4, 3, 1), C(2, 1, 1), 0, C(4, 1, 3), C(6, 2, 4), C(7, 2, 5), C(8, 2, 6),
     C(10, 2, 8), C(11, 2, 9), C(11, 4, 7), C(12, 4, 8)},
    // ROL
    {0, 0, C(1, 0, 3), C(1, 0, 3), C(1, 0, 3), C(1, 0, 3), 0, C(1, 0, 3), 0, C(3, 0, 5), 0, C(6, 1, 7), C(7, 1, 8),
     C(9, 1, 10), C(10, 1, 11), C(10, 3, 9), C(11, 3, 10)},
    // ROXL
    {0, 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), 0, C(1, 0, 2), 0, C(3, 0, 4), 0, C(6, 1, 6), C(7, 1, 7),
     C(9, 1, 9), C(10, 1, 10), C(10, 3, 8), C(11, 3, 9)},
    // SCC
    {C(1, 0, 2), 0, C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), C(1, 0, 2), 0, C(1, 0, 2), 0, C(4, 0, 5), 0, C(6, 1, 6),
     C(7, 1, 7), C(10, 1, 10), C(11, 1, 11), C(11, 3, 9), C(12, 3, 10)},
    // SUBA
    {C(1, 0, 1), C(1, 0, 2), C(1, 0, 2), C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), C(3, 2, 2), C(1, 0, 2), C(1, 0, 2),
     C(4, 0, 5), C(5, 1, 5), C(6, 1, 6), C(7, 1, 7), C(9, 1, 9), C(10, 1, 10), C(10, 3, 8), C(11, 3, 9)},
    // TAS
    {C(1, 0, 2), 0, C(26, 2, 24), C(26, 2, 24), C(26, 2, 24), C(26, 2, 24), 0, C(26, 2, 24), 0, C(27, 0, 27), 0,
     C(30, 1, 28), C(31, 1, 29), C(33, 0, 33), C(35, 0, 34), C(34, 3, 31), C(36, 3, 32)},
    // FP_BW
    {C(2, 1, 2), 0, C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(4, 2, 2), C(3, 1, 2), C(5, 3, 2), C(5, 0, 5),
     C(6, 1, 5), C(7, 1, 6), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // FP_LS
    {C(2, 1, 2), 0, C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(4, 2, 2), C(3, 1, 2), C(3, 1, 2), C(5, 0, 5),
     C(6, 1, 5), C(7, 1, 6), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // FP_D
    {0, 0, C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(2, 0, 2), C(4, 1, 3), C(3, 1, 2), C(4, 2, 2), C(5, 0, 5),
     C(6, 0, 6), C(7, 1, 6), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // FP_X
    {C(2, 1, 2), 0, C(3, 0, 3), C(3, 0, 3), C(3, 0, 3), C(3, 0, 3), C(5, 1, 4), C(4, 1, 3), C(5, 2, 3), C(6, 0, 6),
     C(7, 0, 7), C(8, 1, 7), C(9, 1, 8), C(12, 1, 11), C(13, 1, 12), C(13, 3, 10), C(14, 3, 11)},
    // FOUT_INT
    {C(9, 9, 3), 0, C(8, 9, 2), C(8, 9, 2), C(8, 9, 2), C(8, 9, 2), 0, C(8, 9, 2), 0, C(8, 6, 5), 0, C(7, 4, 6),
     C(8, 4, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // FOUT_SD
    {C(2, 1, 3), 0, C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), C(2, 1, 2), 0, C(3, 1, 2), 0, C(5, 0, 5), 0, C(7, 1, 6),
     C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // FOUT_X
    {0, 0, C(4, 1, 3), C(4, 1, 3), C(4, 1, 3), C(4, 1, 3), 0, C(4, 1, 3), 0, C(6, 0, 6), 0, C(8, 1, 7), C(9, 1, 8),
     C(12, 1, 11), C(13, 1, 12), C(13, 3, 10), C(14, 3, 11)},
    // FCONTROL
    {C(2, 1, 2), C(2, 1, 2), C(4, 2, 3), C(4, 2, 3), C(5, 3, 3), C(4, 2, 3), C(5, 4, 3), C(4, 2, 3), C(4, 2, 3),
     C(5, 0, 6), C(6, 1, 6), C(7, 1, 7), C(8, 1, 8), C(11, 1, 11), C(12, 1, 13), C(12, 3, 10), C(13, 3, 12)},
    // FMOVEM
    {0, 0, C(17, 2, 15), C(17, 2, 15), C(16, 1, 15), C(17, 2, 15), C(19, 1, 17), C(19, 3, 15), 0, C(19, 0, 18),
     C(20, 1, 18), C(20, 1, 19), C(21, 1, 20), C(25, 1, 23), C(25, 1, 24), C(26, 3, 22), C(26, 3, 23)},
    // FSCC
    {C(5, 0, 6), 0, C(4, 0, 5), C(6, 2, 5), C(6, 2, 5), C(4, 0, 5), 0, C(4, 0, 5), 0, C(7, 0, 8), 0, C(9, 1, 9),
     C(10, 1, 10), C(13, 1, 13), C(14, 1, 14), C(14, 3, 12), C(15, 3, 13)},
    // FSAVE_IDLE
    {0, 0, C(12, 1, 11), 0, C(11, 0, 11), C(12, 1, 11), 0, C(13, 1, 11), 0, C(13, 0, 13), 0, C(16, 1, 14),
     C(17, 1, 15), C(19, 1, 18), C(21, 1, 19), C(20, 3, 17), C(22, 3, 18)},
    // FSAVE_SHORT
    {0, 0, C(33, 1, 32), 0, C(32, 0, 32), C(33, 1, 32), 0, C(34, 1, 32), 0, C(34, 0, 34), 0, C(37, 1, 35),
     C(38, 1, 36), C(40, 1, 39), C(42, 1, 40), C(41, 3, 38), C(46, 3, 42)},
    // FSAVE_LONG
    {0, 0, C(50, 1, 49), 0, C(49, 0, 49), C(50, 1, 49), 0, C(51, 1, 49), 0, C(51, 0, 51), 0, C(54, 1, 52),
     C(55, 1, 53), C(57, 1, 56), C(59, 1, 57), C(58, 3, 55), C(65, 3, 61)},
    // FRESTORE_IDLE
    {0, 0, C(13, 1, 12), C(13, 1, 12), 0, C(13, 1, 12), C(14, 2, 12), C(14, 1, 12), 0, C(14, 0, 14), C(15, 1, 14),
     C(16, 1, 14), C(17, 1, 15), C(20, 1, 19), C(21, 1, 19), C(21, 3, 18), C(22, 3, 19)},
    // FRESTORE_SHORT
    {0, 0, C(26, 1, 25), C(26, 1, 25), 0, C(26, 1, 25), C(27, 2, 25), C(27, 1, 25), 0, C(27, 0, 27), C(28, 1, 27),
     C(29, 1, 27), C(30, 1, 28), C(33, 1, 32), C(34, 1, 32), C(34, 3, 31), C(35, 3, 31)},
    // FRESTORE_LONG
    {0, 0, C(40, 1, 39), C(40, 1, 39), 0, C(40, 1, 39), C(41, 2, 39), C(41, 1, 39), 0, C(41, 0, 41), C(42, 1, 41),
     C(43, 1, 41), C(44, 1, 42), C(47, 1, 46), C(48, 1, 46), C(48, 3, 45), C(49, 3, 45)},
};

static const uint8_t groupFlags040[G_COUNT] = {
    0, 0, 0, 0, 0, 0, 0, 0, LOCK, LOCK, LOCK, LOCK, LOCK, 0, 0, SYNC | OWN_BUS, LOCK, LOCK, 0, 0, 0, 0, 0, LOCK,
    LOCK, 0, 0, 0, 0, 0, LOCK, SYNC, 0, 0, LOCK, LOCK, SYNC, SYNC, SYNC, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    SYNC | OWN_BUS, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT,
    FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT, FP_UNIT,
};

// MOVE (UM40 10-9, 10-10): by the destination and the source
static const uint32_t move040[12][15] = {
    // to Dn
    {C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(1, 0, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1), C(3, 0, 3),
     C(5, 1, 4), C(7, 1, 6), C(10, 1, 9), C(11, 1, 10), C(11, 3, 8), C(12, 3, 9)},
    // to AI
    {C(1, 0, 1), C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(3, 2, 1), C(1, 0, 1), C(1, 0, 1), C(4, 0, 4),
     C(5, 1, 4), C(7, 1, 6), C(10, 1, 9), C(11, 1, 10), C(11, 3, 8), C(12, 3, 9)},
    // to PI
    {C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(3, 2, 1), C(2, 1, 1), C(2, 1, 1), C(5, 0, 5),
     C(6, 1, 5), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // to PD
    {C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(3, 2, 1), C(2, 1, 1), C(2, 1, 1), C(5, 0, 5),
     C(6, 1, 5), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // to DI
    {C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(4, 3, 1), C(2, 1, 1), C(2, 1, 1), C(5, 0, 5),
     C(6, 1, 5), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // to ABS
    {C(1, 0, 1), C(1, 0, 1), C(2, 1, 1), C(2, 1, 1), C(2, 1, 1), C(4, 3, 1), C(2, 1, 1), C(2, 1, 1), C(5, 0, 5),
     C(6, 1, 5), C(8, 1, 7), C(11, 1, 10), C(12, 1, 11), C(12, 3, 9), C(13, 3, 10)},
    // to IX
    {C(3, 0, 3), C(4, 0, 4), C(4, 0, 4), C(4, 0, 4), C(4, 0, 4), C(8, 4, 4), C(4, 0, 4), C(3, 0, 3), C(8, 0, 8),
     C(9, 1, 8), C(11, 1, 10), C(14, 1, 13), C(15, 1, 14), C(15, 3, 12), C(16, 3, 13)},
    // to BD
    {C(7, 1, 6), C(7, 1, 6), C(7, 1, 6), C(7, 1, 6), C(7, 1, 6), C(10, 4, 6), C(7, 1, 6), C(7, 1, 6), C(10, 0, 10),
     C(11, 1, 10), C(13, 1, 12), C(16, 1, 15), C(17, 1, 16), C(17, 3, 14), C(18, 3, 15)},
    // to PRE
    {C(10, 1, 9), C(10, 1, 9), C(10, 1, 9), C(10, 1, 9), C(10, 1, 9), C(13, 4, 9), C(10, 1, 9), C(10, 1, 9),
     C(13, 0, 13), C(14, 1, 13), C(16, 1, 15), C(19, 1, 18), C(20, 1, 19), C(20, 3, 17), C(21, 3, 18)},
    // to PREOD
    {C(11, 1, 10), C(11, 1, 10), C(11, 1, 10), C(11, 1, 10), C(11, 1, 10), C(14, 4, 10), C(11, 1, 10), C(11, 1, 10),
     C(14, 0, 14), C(15, 1, 14), C(17, 1, 16), C(20, 1, 19), C(21, 1, 20), C(21, 3, 18), C(22, 3, 19)},
    // to POST
    {C(11, 3, 8), C(11, 3, 8), C(11, 3, 8), C(11, 3, 8), C(11, 3, 8), C(14, 6, 8), C(11, 3, 8), C(11, 3, 8),
     C(14, 0, 14), C(15, 1, 14), C(17, 1, 16), C(20, 1, 19), C(21, 1, 20), C(21, 3, 18), C(22, 3, 19)},
    // to POSTOD
    {C(12, 3, 9), C(12, 3, 9), C(12, 3, 9), C(12, 3, 9), C(12, 3, 9), C(15, 6, 9), C(12, 3, 9), C(12, 3, 9),
     C(15, 0, 15), C(16, 1, 15), C(18, 1, 17), C(21, 1, 20), C(22, 1, 21), C(22, 3, 19), C(23, 3, 20)},
};

// The rows of move040 by the column of the source and of the destination
static const uint8_t moveFrom040[COL_COUNT] = {0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14};
static const uint8_t moveTo040[COL_COUNT] = {0, 0, 1, 2, 3, 4, 0, 5, 0, 6, 0, 7, 7, 8, 9, 10, 11};

// What an entry of handlers_ is, in timeRows_: F_: a row without an effective address; ROW_GROUP + a group: a table;
// SP_: an instruction whose row depends on more than its opcode
enum Fixed040 {
    F_ONE, F_BCD, F_BCD_MEM, F_ADDX_MEM, F_PACK_MEM, F_UNPK, F_UNPK_MEM, F_TO_CCR, F_TO_SR, F_BSR, F_CAS2, F_CMPM,
    F_EXG_AA, F_EXT_W, F_ILLEGAL, F_LINK, F_USP_AN, F_AN_USP, F_MOVE16_PP, F_MOVE16, F_MOVE16_AP, F_MOVEC_TO,
    F_MOVEC_FROM, F_MOVEP_W_MEM, F_MOVEP_L_MEM, F_MOVEP_W_DN, F_MOVEP_L_DN, F_NOP, F_PFLUSH, F_PFLUSHAN, F_PTEST,
    F_RESET, F_RTD, F_RTR, F_RTS, F_TRAPCC, F_UNLK, F_SHIFT2, F_SHIFT3, F_SHIFT4, F_SHIFT5, F_SHIFT6, F_CINV, F_CINVP,
    F_CPUSHL, F_CPUSH, F_FDBCC, F_FTRAPCC,
    F_COUNT,
    ROW_GROUP = 0x100,
    SP_FIRST = 0x200,
    SP_MOVE = SP_FIRST, SP_BCC, SP_DBCC, SP_FBCC, SP_BF, SP_CHK2, SP_MOVES, SP_MULL, SP_MOVEM_MEM, SP_MOVEM_REG, SP_RTE,
    SP_CAS2, SP_FP, SP_FDBCC, SP_FSAVE, SP_FRESTORE
};
struct Row040 {
    uint32_t cell;
    uint8_t flags;
};
static const Row040 fixed040[F_COUNT] = {
    {C(1, 0, 1), 0},              // F_ONE: ADDX, SUBX Dn, EXG with a Dn, EXT.L, EXTB.L, MOVEQ
    {C(1, 0, 3), 0},              // F_BCD: ABCD, SBCD, PACK Dn; SWAP is F_EXT_W
    {C(3, 1, 3), 0},              // F_BCD_MEM
    {C(3, 1, 2), 0},              // F_ADDX_MEM: ADDX, SUBX
    {C(3, 2, 3), 0},              // F_PACK_MEM
    {C(1, 0, 4), 0},              // F_UNPK
    {C(3, 2, 4), 0},              // F_UNPK_MEM
    {C(1, 0, 4), 0},              // F_TO_CCR: ANDI, EORI, ORI
    {C(9, 1, 8), SYNC},           // F_TO_SR: the same, and STOP
    {C(2, 1, 1), 0},              // F_BSR
    {C(56, 6, 49), SYNC | OWN_BUS}, // F_CAS2: the comparisons are true
    {C(3, 1, 2), 0},              // F_CMPM
    {C(2, 1, 1), 0},              // F_EXG_AA: two address registers
    {C(1, 0, 2), 0},              // F_EXT_W: EXT.W, SWAP
    {EXCEPTION040, SYNC},         // F_ILLEGAL: also TRAP
    {C(3, 2, 1), 0},              // F_LINK
    {C(3, 2, 1), 0},              // F_USP_AN: MOVE USP,An
    {C(7, 1, 6), SYNC},           // F_AN_USP
    {C(6, 1, 7), LOCK | MOVE16},  // F_MOVE16_PP: (Ax)+,(Ay)+
    {C(4, 0, 7), LOCK | MOVE16},  // F_MOVE16
    {C(5, 0, 8), LOCK | MOVE16},  // F_MOVE16_AP: xxx.L,(An)+
    {C(7, 1, 6), SYNC},           // F_MOVEC_TO: Rn,Rc
    {C(11, 1, 10), SYNC},         // F_MOVEC_FROM
    {C(11, 2, 9), LOCK},          // F_MOVEP_W_MEM
    {C(13, 2, 11), LOCK},         // F_MOVEP_L_MEM
    {C(4, 2, 5), LOCK},           // F_MOVEP_W_DN
    {C(8, 2, 8), LOCK},           // F_MOVEP_L_DN
    {C(8, 1, 7), SYNC},           // F_NOP
    {C(11, 1, 10), SYNC},         // F_PFLUSH: PFLUSH, PFLUSHA, PFLUSHN
    {C(27, 1, 26), SYNC},         // F_PFLUSHAN
    {C(13, 11, 2), SYNC},         // F_PTEST: 25 / 11L + 14 with three descriptors of 4 clocks
    {C(521, 0, 521), SYNC},       // F_RESET
    {C(6, 1, 5), LOCK},           // F_RTD
    {C(7, 1, 6), LOCK},           // F_RTR
    {C(5, 0, 5), LOCK},           // F_RTS
    {C(5, 0, 5), LOCK},           // F_TRAPCC: not taken; TRAPV
    {C(2, 1, 1), 0},              // F_UNLK
    {C(1, 0, 2), 0},              // F_SHIFT2: a shift or rotate of Dn with so many clocks to execute
    {C(1, 0, 3), 0},
    {C(1, 0, 4), 0},
    {C(1, 0, 5), 0},
    {C(1, 0, 6), 0},
    {C(9, 0, 9), SYNC},           // F_CINV: CINVL, CINVA
    {C(266, 0, 266), SYNC},       // F_CINVP
    {C(6, 0, 6), SYNC},           // F_CPUSHL
    {C(267, 0, 267), SYNC},       // F_CPUSH: CPUSHP, CPUSHA
    {C(9, 1, 7), FP_UNIT},        // F_FDBCC: the condition is true
    {C(6, 1, 5), FP_UNIT},        // F_FTRAPCC: not taken
};

// ---------------------------------------------------------------- the row of an opcode

// The row of op, for the table of handlers (buildTable())
template <int MODEL> uint16_t Core<MODEL>::classify040(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7, sz = (op >> 6) & 3;
    const auto group = [](int g) { return (uint16_t)(ROW_GROUP + g); };
    switch (op >> 12) {
    case 0x0: {
        if ((op & 0x0138) == 0x0108) { // MOVEP
            static const uint8_t rows[4] = {F_MOVEP_W_DN, F_MOVEP_L_DN, F_MOVEP_W_MEM, F_MOVEP_L_MEM};
            return rows[sz];
        }
        if (op & 0x0100) return group(sz ? G_BCHG_DN : G_BTST_DN);
        const int k = (op >> 9) & 7;
        if (k == 4) return group(sz ? G_BCHG_IMM : G_BTST_IMM);
        if ((op & 0xbf) == 0x3c) return (op & 0x40) ? F_TO_SR : F_TO_CCR;
        if (sz == 3) {
            if (k >= 5) return (op & 0x3f) == 0x3c ? (uint16_t)SP_CAS2 : group(G_CAS);
            return SP_CHK2;
        }
        if (k == 7) return SP_MOVES;
        return group(k == 6 ? G_CMPI : G_ADDI);
    }
    case 0x1:
    case 0x2:
    case 0x3:
        if ((op & 0x01c0) == 0x0040) return group((op >> 12) == 2 ? G_MOVEA_L : G_MOVEA_W);
        return SP_MOVE;
    case 0x4:
        switch (op) {
        case 0x4e70: return F_RESET;
        case 0x4e71: return F_NOP;
        case 0x4e72: return F_TO_SR; // STOP
        case 0x4e73: return SP_RTE;
        case 0x4e74: return F_RTD;
        case 0x4e75: return F_RTS;
        case 0x4e76: return F_TRAPCC; // TRAPV
        case 0x4e77: return F_RTR;
        case 0x4e7a: return F_MOVEC_FROM;
        case 0x4e7b: return F_MOVEC_TO;
        }
        switch (op & 0xfff8) {
        case 0x4808: // LINK.L
        case 0x4e50: return F_LINK;
        case 0x4840: // SWAP
        case 0x4880: return F_EXT_W;
        case 0x48c0:
        case 0x49c0: return F_ONE; // EXT.L, EXTB.L
        case 0x4e58: return F_UNLK;
        case 0x4e60: return F_AN_USP;
        case 0x4e68: return F_USP_AN;
        }
        if ((op & 0xf140) == 0x4100) return group(G_CHK);
        if ((op & 0xf1c0) == 0x41c0) return group(G_LEA);
        if ((op & 0xffc0) == 0x4c00) return SP_MULL;
        if ((op & 0xffc0) == 0x4c40) return group(G_DIV_L);
        if ((op & 0xff80) == 0x4e80) return group((op & 0x40) ? G_JMP : G_JSR);
        if ((op & 0xfb80) == 0x4880) return (op & 0x0400) ? SP_MOVEM_REG : SP_MOVEM_MEM;
        switch (op & 0xffc0) {
        case 0x40c0: return group(G_FROM_SR);
        case 0x42c0: return group(G_FROM_CCR);
        case 0x44c0: return group(G_TO_CCR);
        case 0x46c0: return group(G_TO_SR);
        case 0x4840: return mode == 1 ? (uint16_t)F_ILLEGAL : group(G_PEA); // BKPT
        case 0x4800: return group(G_NBCD);
        case 0x4ac0: return op == 0x4afc ? (uint16_t)F_ILLEGAL : group(G_TAS);
        }
        if ((op & 0xff00) == 0x4a00) return group(G_ADD); // TST
        if ((op & 0xff00) == 0x4200) return group(G_CLR);
        if ((op & 0xf900) == 0x4000) return group(G_NEG);
        return F_ILLEGAL; // TRAP too
    case 0x5:
        if (sz != 3) return group(G_ADDQ);
        if (mode == 1) return SP_DBCC;
        return mode == 7 && reg >= 2 ? (uint16_t)F_TRAPCC : group(G_SCC);
    case 0x6: return ((op >> 8) & 15) == 1 ? F_BSR : SP_BCC;
    case 0x7: return F_ONE;
    case 0x8:
    case 0x9:
    case 0xb:
    case 0xc:
    case 0xd: {
        const int line = op >> 12, opmode = (op >> 6) & 7;
        if (opmode == 3 || opmode == 7) {
            if (line == 0x8) return group(G_DIV_W);
            if (line == 0xc) return group(opmode == 7 ? G_MULS_W : G_MULU_W);
            return group(line == 0xb ? G_CMPA : line == 0x9 ? G_SUBA : G_ADDA);
        }
        if (opmode >= 4 && mode <= 1) { // the forms with two registers or two -(An)
            const bool m = mode == 1;
            if (line == 0x8) {
                if (opmode == 6) return m ? F_UNPK_MEM : F_UNPK;
                return !m ? F_BCD : opmode == 4 ? F_BCD_MEM : F_PACK_MEM;
            }
            if (line == 0xc) {
                if (opmode == 4) return m ? F_BCD_MEM : F_BCD;
                return opmode == 5 && m ? F_EXG_AA : F_ONE;
            }
            if (line != 0xb) return m ? F_ADDX_MEM : F_ONE;
            if (m) return F_CMPM;
        }
        return group(line == 0xb && opmode < 4 ? G_CMP : G_ADD);
    }
    case 0xe: {
        if ((op & 0xf8c0) == 0xe8c0) return SP_BF;
        const int type = sz == 3 ? (op >> 9) & 3 : (op >> 3) & 3; // ASd, LSd, ROXd, ROd
        const bool asl = type == 0 && (op & 0x100);
        if (sz == 3) return group(asl ? G_ASL : type < 2 ? G_LSL : type == 2 ? G_ROXL : G_ROL);
        return (uint16_t)((asl || type == 3 ? F_SHIFT3 : type == 2 ? F_SHIFT5 : F_SHIFT2) + ((op >> 5) & 1));
    }
    case 0xa: return F_ILLEGAL;
    default: break;
    }
    if ((op & 0x0e00) == 0x0200) { // the FPU
        switch ((op >> 6) & 7) {
        case 0: return SP_FP;
        case 1: return mode == 1 ? (uint16_t)SP_FDBCC : mode == 7 && reg >= 2 ? (uint16_t)F_FTRAPCC : group(G_FSCC);
        case 2:
        case 3: return SP_FBCC;
        case 4: return SP_FSAVE;
        case 5: return SP_FRESTORE;
        default: return F_ILLEGAL;
        }
    }
    if ((op & 0xff00) == 0xf400) {
        if (op & 0x20) return mode == 5 ? F_CPUSHL : F_CPUSH;
        return mode == 2 ? F_CINVP : F_CINV;
    }
    if ((op & 0xffe0) == 0xf500) return (op & 0x18) == 0x10 ? F_PFLUSHAN : F_PFLUSH;
    if ((op & 0xffd8) == 0xf548) return F_PTEST;
    if ((op & 0xffe0) == 0xf600) return (op & 0x18) == 0x08 ? F_MOVE16_AP : F_MOVE16;
    if ((op & 0xfff8) == 0xf620) return F_MOVE16_PP;
    return F_ILLEGAL;
}

// An entry (timeEntry_): the row's times in bits 31-0, its flags in 39-32, its group in 47-40, and in 63-56 how
// endInstr040() finds the time
enum { SEL_FIXED, SEL_GROUP, SEL_MOVE040, SEL_BRANCH, SEL_SLOW040 };

template <int MODEL> void Core<MODEL>::noteEntry040(int entry, uint16_t code) {
    timeRows_[entry] = code;
    Row040 r = {0, 0};
    int g = 0, sel = SEL_SLOW040;
    if (code < F_COUNT) {
        r = fixed040[code];
        sel = SEL_FIXED;
    } else if (code < SP_FIRST) {
        g = code - ROW_GROUP;
        r.flags = groupFlags040[g];
        sel = SEL_GROUP;
    } else if (code == SP_MOVE) {
        sel = SEL_MOVE040;
    } else if (code <= SP_FBCC) { // taken; notTaken040() has the rest
        r.cell = code == SP_BCC ? C(2, 0, 2) : code == SP_DBCC ? C(3, 0, 3) : C(7, 0, 7);
        if (code != SP_BCC) r.flags = code == SP_DBCC ? LOCK : FP_UNIT;
        sel = SEL_BRANCH;
    }
    timeEntry_[entry] = r.cell | (uint64_t)r.flags << 32 | (uint64_t)g << 40 | (uint64_t)sel << 56;
}

// ---------------------------------------------------------------- the counts during a unit

// The indexed mode that indexed020() decoded. pc: the base register is the PC, which only counts if it is not
// suppressed
template <int MODEL> void Core<MODEL>::noteIndexed040(uint16_t ext, bool pc) {
    int k;
    if (!(ext & 0x0100)) {
        k = pc ? COL_IXPC : COL_IX;
    } else {
        const int iis = ext & 7;
        if (iis == 0)
            k = ((ext >> 4) & 3) == 1 ? COL_BR : COL_BD;
        else
            k = (iis & 4 ? COL_POST : COL_PRE) + ((iis & 3) > 1);
        if (pc && !(ext & 0x0080)) k |= COL_PC;
    }
    Timing020& t = t020_;
    if (t.ixCount < 2) t.ixKind[t.ixCount++] = (uint8_t)k;
}

// One bus cycle of so many clocks, or one of the further long words of a line (tail)
template <int MODEL> void Core<MODEL>::busCycle040(int waits, bool write, int clocks, bool tail) {
    Timing020& t = t020_;
    cycles_ += (uint64_t)waits;
    if (!t.counting || inWalk_) {
        cycles_ += (uint64_t)clocks;
    } else if (t.fetching && t.carryNext) {
        t.carryNext = 0;
        t.fetchLongs = (uint16_t)clocks;
    } else if (t.fetching || write || tail) {
        t.fetchCycles = (uint16_t)(t.fetchCycles + clocks);
    } else {
        t.data = (uint16_t)(t.data + clocks);
    }
}

// The cycle of long word n of a line, a burst
template <int MODEL> void Core<MODEL>::lineCycle040(const CycleClass& c, bool write, bool first) {
    busCycle040(c.waits ? c.waits[first ? (write ? 5 : 2) : (write ? 7 : 6)] : 0, write, first ? 2 : 1, !first);
}

// ---------------------------------------------------------------- the end of a unit

// The column of the effective address field in bits 5-0 of f; slot: how many indexed modes come before it
template <int MODEL> int Core<MODEL>::column040(int f, int slot) const {
    const int k = columns040[f & 63];
    if (k != COL_IX) return k;
    return slot < t020_.ixCount ? t020_.ixKind[slot] : (int)COL_IX; // not decoded if an exception came first
}

template <int MODEL> uint32_t Core<MODEL>::groupTime040(int g, int column) const {
    return groups040[g][column & ~COL_PC] + (column & COL_PC ? C(1, 1, 0) : 0);
}

// The end of a unit with these times. fpClocks: how long the FPU goes on after it
template <int MODEL>
YAC68K_ALWAYS_INLINE void Core<MODEL>::charge040(uint32_t cell, unsigned flags, unsigned fpClocks) {
    Timing020& t = t020_;
    M68040Unit& u = *unit040_;
    int calc = (int)(cell & 0x3ff) + t.fetchLongs, wait = t.data;
    const int lead = (int)(cell >> 10 & 0x3f), base = (int)(cell >> 16);
    int ahead = t.carry & 15;
    const int last = t.carry >> 4;
    unsigned bus = t.fetchCycles;
    if (t.ixCount) flags |= LOCK;
    // How long the bus is still busy. The differences are right when cycles_ wraps, too
    uint64_t left = u.busFree_ - cycles_;
    if (left > BUS_AHEAD) left = 0;
    if (flags & (OWN_BUS | FP_UNIT | MOVE16 | (SYNC & ~LOCK))) {
        if ((flags & SYNC) == SYNC) {
            ahead = 0;
            cycles_ += left;
            left = 0;
        }
        if (flags & OWN_BUS) { // the reads; CAS2 has two. The writes are over long before the instruction
            const int own = base >= 44 ? 4 : 2;
            wait = wait > own ? wait - own : 0;
        }
        if (flags & FP_UNIT) {
            const uint64_t busy = u.fpFree_ - cycles_;
            if (busy <= MAX_FP_CLOCKS) wait += (int)busy;
        }
        if (flags & MOVE16 && last == (int)AFTER_MOVE16) wait += 8; // successive ones, both stages (UM40 10-12)
    }
    int time = base + wait + (lead > ahead ? lead - ahead : 0);
    if (flags & LOCK) calc += wait + (ahead > lead ? ahead - lead : 0);
    ahead += time - calc;
    if (ahead < 0) {
        time -= ahead;
        ahead = 0;
    }
    if (left | bus) {
        // The cycles of the stages come first, those beside them after that
        const int behind = (int)(left + bus) + t.data + t.fetchLongs - time - (int)BUS_AHEAD;
        if (behind > 0) {
            time += behind;
            ahead += behind;
        }
        u.busFree_ = cycles_ + left + bus + t.data + t.fetchLongs;
    }
    const int most = time + (last == (int)AFTER_MOVE16 ? 8 : last + 1) - 2;
    if (ahead > most) ahead = most;
    if (ahead > 15) ahead = 15;
    cycles_ += (uint64_t)time;
    if (fpClocks) u.fpFree_ = cycles_ + fpClocks;
    const unsigned next = flags & MOVE16 ? AFTER_MOVE16 : base > 14 ? 14 : (unsigned)base - 1;
    t.carry = (uint8_t)((unsigned)ahead | next << 4);
    t.counting = false;
}

// The end of an instruction: the usual cases here, the others in finishTiming040()
template <int MODEL> YAC68K_ALWAYS_INLINE void Core<MODEL>::endInstr040() {
    if (t020_.special) return finishTiming040();
    const uint16_t op = t020_.op;
    const uint64_t w = timeEntry_[index_[op]];
    const int sel = (int)(w >> 56);
    uint32_t cell = (uint32_t)w;
    if (sel == SEL_GROUP) {
        cell = groupTime040((int)(w >> 40 & 0xff), column040(op, 0));
    } else if (sel == SEL_MOVE040) {
        const int from = column040(op, 0);
        const int to = column040((op >> 9 & 7) | (op >> 3 & 0x38), columns040[op & 63] == COL_IX);
        cell = move040[moveTo040[to & ~COL_PC]][moveFrom040[from & ~COL_PC]] + (from & COL_PC ? C(1, 1, 0) : 0);
    } else if (sel == SEL_SLOW040 || (sel == SEL_BRANCH && !flow_)) {
        return finishTiming040();
    }
    charge040(cell, (unsigned)(w >> 32 & 0xff), 0);
}

// The time of the instruction op, whatever it is. Never a cell of 0: those are for effective addresses that the
// instruction does not have, and are illegal opcodes
template <int MODEL> uint32_t Core<MODEL>::rowTime040(uint16_t op, unsigned& flags, unsigned& fpClocks) const {
    const Timing020& t = t020_;
    const uint16_t code = timeRows_[index_[op]];
    const uint64_t w = timeEntry_[index_[op]];
    const int column = column040(op, 0);
    flags = (unsigned)(w >> 32 & 0xff);
    if (code < F_COUNT) return (uint32_t)w;
    int g = code - ROW_GROUP;
    uint32_t more = 0;
    switch (code) {
    case SP_BCC: return C(3, 0, 3); // not taken; endInstr040() has the others
    case SP_DBCC: return C(4, 0, 4); // the same: the condition is true, or the count is -1
    case SP_FBCC: return C(6, 0, 6); // not taken, as FNOP and one that takes BSUN
    case SP_FDBCC: // var: the condition
        flags = FP_UNIT;
        return t.var ? fixed040[F_FDBCC].cell : C(11, 1, 9);
    case SP_CAS2:
        flags = fixed040[F_CAS2].flags;
        return flagZ_ ? fixed040[F_CAS2].cell : C(51, 6, 44);
    case SP_BF: { // var: 1 the field crosses a long word boundary, 2 its offset or width is in a register
        static const uint8_t groups[8] = {G_BFTST, G_BFEXT, G_BFCHG, G_BFEXT, G_BFCHG, G_BFFFO, G_BFCHG, G_BFINS};
        static const uint32_t dn[8] = {C(1, 0, 3), C(1, 0, 4), C(3, 0, 6), C(1, 0, 4),
                                       C(3, 0, 6), C(3, 0, 6), C(3, 0, 6), C(2, 0, 5)};
        static const uint32_t cross[8] = {0,            C(0, 0, 2), C(10, 0, 9), C(0, 0, 2),
                                          C(10, 0, 9),  C(0, 0, 2), C(10, 0, 9), C(7, 0, 7)};
        const int k = op >> 8 & 7;
        flags = LOCK;
        if (column == COL_DN) return dn[k] + (t.var & 2 ? C(1, 0, 1) : 0);
        g = groups[k];
        if (t.var & 1) more = cross[k];
        break;
    }
    case SP_CHK2: // var: 1 CHK2, 2 Rn is An, 4 the upper bound is below the lower one
        g = t.var & 1 ? G_CHK2 : G_CMP2;
        if (t.var & 1) more = C(t.var >> 1 & 1, 0, t.var >> 1 & 1) + (t.var & 4 ? C(3, 0, 3) : 0);
        break;
    case SP_MOVES: g = t.var == 1 ? G_MOVES_MEM : t.var ? G_MOVES_AN : G_MOVES_DN; break; // 1: to memory, 2: to An
    case SP_MULL: g = t.var ? G_MULS_L : G_MULU_L; break;                                 // var: signed
    case SP_MOVEM_MEM:
    case SP_MOVEM_REG: { // n: the register list. No data register counts as one (UM40 10-23). MOVEM.W to registers
                         // of which none is an address register: nothing is added (the note is not clear on N = 0)
        const bool out = code == SP_MOVEM_MEM, swap = out && (op & 0x38) == 0x20; // -(An): D0 in bit 15
        const int data = popcount16(swap ? t.n & 0xff00 : t.n & 0xff), addr = popcount16(t.n) - data;
        g = out ? G_MOVEM_MEM : G_MOVEM_REG;
        int calc = (data ? data : 1) + addr, exec = calc;
        if (!out && !(op & 0x40) && addr) calc += addr - 2, exec += addr;
        more = C((unsigned)calc, 0, (unsigned)exec);
        break;
    }
    case SP_RTE: { // var: the last frame, after n throwaway frames, at most 8 (rte020()): the fields do not overflow
        flags = SYNC;
        uint32_t cell = t.n * C(4, 0, 23);
        switch (t.var) {
        case 0: return cell + C(2, 0, 13);
        case 2: return cell + C(2, 0, 14);
        case 3: return cell + C(3, 0, 20);
        case 4: return cell + C(2, 0, 15); // 68LC040, 68EC040
        case 7: return cell + C(4, 0, 23);
        default: return cell + C(2, 0, 13); // the format error: with what an exception adds
        }
    }
    case SP_FP: // var: the group, and 0x80 without an effective address. n: clocks of the FPU, or of more registers
        flags = FP_UNIT;
        g = t.var & 0x7f;
        if (g == G_FMOVEM || g == G_FCONTROL)
            more = C(t.n, 0, t.n);
        else
            fpClocks = t.n;
        if (t.var & 0x80) return groupTime040(g, COL_DN);
        break;
    case SP_FSAVE:
    case SP_FRESTORE: // var: 0 a null or idle frame, 1 a short one, 2 a long one
        g = (code == SP_FSAVE ? G_FSAVE_IDLE : G_FRESTORE_IDLE) + t.var;
        break;
    default: break; // the groups. Not SP_MOVE, whose g would be out of range: endInstr040() has its time, and it cannot
                    // take an exception after it started
    }
    flags = groupFlags040[g];
    return groupTime040(g, column) + more;
}

template <int MODEL> YAC68K_NOINLINE void Core<MODEL>::finishTiming040() {
    const Timing020& t = t020_;
    const int vector = t.exc;
    unsigned flags = 0, fpClocks = 0;
    if (t.row >= 0 || vector == 2 || vector == 3) return charge040(EXCEPTION040, SYNC, 0);
    if (vector < 0) {
        const uint32_t cell = rowTime040(t.op, flags, fpClocks);
        return charge040(cell, flags, fpClocks);
    }
    const bool rte = t.op == 0x4e73;
    if (vector == 4 || vector == 8 || vector == 10 || (vector == 11 && !rte) || (vector & ~15) == 32)
        return charge040(EXCEPTION040, SYNC, 0);
    if (vector == 7 && t.op < 0xf000) return charge040(C(19, 0, 19), SYNC, 0); // TRAPcc, TRAPV
    // After the instruction has started (UM40 10-20): with its calculate time. RTE that goes on with an exception: with
    // all of its time
    const uint32_t cell = rowTime040(t.op, flags, fpClocks);
    const unsigned more = rte && vector != 14 ? cell >> 16 : cell & 0x3ff;
    charge040(EXCEPTION040 + C(more, 0, more), flags | SYNC, fpClocks);
}

} // namespace detail
} // namespace m68k
