// The instruction timing of the M68060 User's Manual (M68060UM/AD, section 10, pages 10-1 to 10-26), for the tests: the
// classes of Table 10-1 to 10-4, every row of Table 10-5 to 10-26, their notes, and the numbers in the text of 10.2 and
// 10.3. Copied from the pages as printed, misprints included, and independently of the core's own tables.
// timing_tables_test.cpp lists the rows that look like misprints.
//
// The times are for one instruction alone, with hits in the ATCs and caches, aligned operands, no wait for the
// instruction buffer and no stall (10-10, 10-11). MOVE16 and CPUSH: a 2-1-1-1 memory (10-11), and MOVE16 misses the
// data cache with the read and the write (10-15).
#pragma once

namespace m68060 {

// --- 10.1: which instructions can run at the same time

enum Class {
    EITHER,          // "pOEP | sOEP"
    POEP_ONLY,       // "pOEP-only"
    POEP_UNTIL_LAST, // "pOEP-until-last"
    POEP_BUT_ALLOWS, // "pOEP-but-allows-sOEP"
};

// Table 10-1 on 10-4: whether test 2 is successful
struct Pair {
    Class primary, secondary;
    bool successful;
};
const Pair DISPATCH[] = {
    {EITHER, EITHER, true},
    {EITHER, POEP_ONLY, false},
    {EITHER, POEP_UNTIL_LAST, false},
    {EITHER, POEP_BUT_ALLOWS, false},
    {POEP_ONLY, EITHER, false},
    {POEP_ONLY, POEP_ONLY, false},
    {POEP_ONLY, POEP_UNTIL_LAST, false},
    {POEP_ONLY, POEP_BUT_ALLOWS, false},
    {POEP_UNTIL_LAST, EITHER, true},
    {POEP_UNTIL_LAST, POEP_ONLY, false},
    {POEP_UNTIL_LAST, POEP_UNTIL_LAST, false},
    {POEP_UNTIL_LAST, POEP_BUT_ALLOWS, false},
    {POEP_BUT_ALLOWS, EITHER, true},
    {POEP_BUT_ALLOWS, POEP_ONLY, false},
    {POEP_BUT_ALLOWS, POEP_UNTIL_LAST, false},
    {POEP_BUT_ALLOWS, POEP_BUT_ALLOWS, false},
};

enum ClassNote {
    NO_NOTE,
    // 10-6: POEP_BUT_ALLOWS "if it is not predicted from the branch cache and the direction of the branch is forward or
    // if the Bcc is predicted as a "not-taken" branch"
    BCC_NOTE,
    // 10-7: POEP_ONLY for F<op> Dm,FPn, F<op> #imm,FPn and F<op>.X <mem>,FPn
    FP_NOTE,
};
struct Classification {
    const char* name;
    Class c;
    ClassNote note;
};

// Table 10-2, 10-4 to 10-6. "-(Ax)+" is (Ax), (Ax)+ and -(Ax)
const Classification INTEGER[] = {
    {"ABCD", POEP_ONLY, NO_NOTE},
    {"ADD", EITHER, NO_NOTE},
    {"ADDA", EITHER, NO_NOTE},
    {"ADDI,Dx", EITHER, NO_NOTE},
    {"ADDI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining ADDI", POEP_UNTIL_LAST, NO_NOTE},
    {"ADDQ", EITHER, NO_NOTE},
    {"ADDX", POEP_ONLY, NO_NOTE},
    {"AND", EITHER, NO_NOTE},
    {"ANDI,Dx", EITHER, NO_NOTE},
    {"ANDI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining ANDI", POEP_UNTIL_LAST, NO_NOTE},
    {"ANDI to CCR", POEP_ONLY, NO_NOTE},
    {"ASL", EITHER, NO_NOTE},
    {"ASR", EITHER, NO_NOTE},
    {"Bcc", POEP_ONLY, BCC_NOTE},
    {"BCHG Dy,", POEP_ONLY, NO_NOTE},
    {"BCHG #<imm>,", POEP_UNTIL_LAST, NO_NOTE},
    {"BCLR Dy,", POEP_ONLY, NO_NOTE},
    {"BCLR #<imm>,", POEP_UNTIL_LAST, NO_NOTE},
    {"BFCHG", POEP_ONLY, NO_NOTE},
    {"BFCLR", POEP_ONLY, NO_NOTE},
    // 10-5
    {"BFEXTS", POEP_ONLY, NO_NOTE},
    {"BFEXTU", POEP_ONLY, NO_NOTE},
    {"BFFFO", POEP_ONLY, NO_NOTE},
    {"BFINS", POEP_ONLY, NO_NOTE},
    {"BFSET", POEP_ONLY, NO_NOTE},
    {"BFTST", POEP_ONLY, NO_NOTE},
    {"BKPT", POEP_ONLY, NO_NOTE},
    {"BRA", POEP_ONLY, NO_NOTE},
    {"BSET Dy,", POEP_ONLY, NO_NOTE},
    {"BSET #<imm>,", POEP_UNTIL_LAST, NO_NOTE},
    {"BSR", POEP_ONLY, NO_NOTE},
    {"BTST Dy,", POEP_ONLY, NO_NOTE},
    {"BTST #<imm>,", POEP_UNTIL_LAST, NO_NOTE},
    {"CAS", POEP_ONLY, NO_NOTE},
    {"CHK", POEP_ONLY, NO_NOTE},
    {"CLR", EITHER, NO_NOTE},
    {"CMP", EITHER, NO_NOTE},
    {"CMPA", EITHER, NO_NOTE},
    {"CMPI,Dx", EITHER, NO_NOTE},
    {"CMPI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining CMPI", POEP_UNTIL_LAST, NO_NOTE},
    {"CMPM", POEP_UNTIL_LAST, NO_NOTE},
    {"DBcc", POEP_ONLY, NO_NOTE},
    {"DIVS.L", POEP_ONLY, NO_NOTE},
    {"DIVS.W", POEP_ONLY, NO_NOTE},
    {"DIVU.L", POEP_ONLY, NO_NOTE},
    {"DIVU.W", POEP_ONLY, NO_NOTE},
    {"EOR", EITHER, NO_NOTE},
    {"EORI,Dx", EITHER, NO_NOTE},
    {"EORI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining EORI", POEP_UNTIL_LAST, NO_NOTE},
    {"EORI to CCR", POEP_ONLY, NO_NOTE},
    {"EXG", POEP_ONLY, NO_NOTE},
    {"EXT", EITHER, NO_NOTE},
    {"EXTB.L", EITHER, NO_NOTE},
    {"ILLEGAL", EITHER, NO_NOTE},
    {"JMP", POEP_ONLY, NO_NOTE},
    {"JSR", POEP_ONLY, NO_NOTE},
    {"LEA", EITHER, NO_NOTE},
    {"LINK", POEP_UNTIL_LAST, NO_NOTE},
    {"LSL", EITHER, NO_NOTE},
    {"LSR", EITHER, NO_NOTE},
    {"MOVE,Rx", EITHER, NO_NOTE},
    {"MOVE Ry,", EITHER, NO_NOTE},
    {"MOVE <mem>y,<mem>x", POEP_UNTIL_LAST, NO_NOTE},
    {"MOVE #<imm>,<mem>x", POEP_UNTIL_LAST, NO_NOTE},
    {"MOVEA", EITHER, NO_NOTE},
    {"MOVE from CCR", POEP_ONLY, NO_NOTE},
    // 10-6
    {"MOVE to CCR", EITHER, NO_NOTE},
    {"MOVE16", POEP_ONLY, NO_NOTE},
    {"MOVEM", POEP_ONLY, NO_NOTE},
    {"MOVEQ", EITHER, NO_NOTE},
    {"MULS.L", POEP_ONLY, NO_NOTE},
    {"MULS.W", POEP_ONLY, NO_NOTE},
    {"MULU.L", POEP_ONLY, NO_NOTE},
    {"MULU.W", POEP_ONLY, NO_NOTE},
    {"NBCD", POEP_ONLY, NO_NOTE},
    {"NEG", EITHER, NO_NOTE},
    {"NEGX", POEP_ONLY, NO_NOTE},
    {"NOP", POEP_ONLY, NO_NOTE},
    {"NOT", EITHER, NO_NOTE},
    {"OR", EITHER, NO_NOTE},
    {"ORI,Dx", EITHER, NO_NOTE},
    {"ORI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining ORI", POEP_UNTIL_LAST, NO_NOTE},
    {"ORI to CCR", POEP_ONLY, NO_NOTE},
    {"PACK", POEP_ONLY, NO_NOTE},
    {"PEA", POEP_ONLY, NO_NOTE},
    {"ROL", EITHER, NO_NOTE},
    {"ROR", EITHER, NO_NOTE},
    {"ROXL", POEP_ONLY, NO_NOTE},
    {"ROXR", POEP_ONLY, NO_NOTE},
    {"RTD", POEP_ONLY, NO_NOTE},
    {"RTR", POEP_ONLY, NO_NOTE},
    {"RTS", POEP_ONLY, NO_NOTE},
    {"SBCD", POEP_ONLY, NO_NOTE},
    {"Scc", POEP_BUT_ALLOWS, NO_NOTE},
    {"SUB", EITHER, NO_NOTE},
    {"SUBA", EITHER, NO_NOTE},
    {"SUBI,Dx", EITHER, NO_NOTE},
    {"SUBI,-(Ax)+", EITHER, NO_NOTE},
    {"Remaining SUBI", POEP_UNTIL_LAST, NO_NOTE},
    {"SUBQ", EITHER, NO_NOTE},
    {"SUBX", POEP_ONLY, NO_NOTE},
    {"SWAP", POEP_ONLY, NO_NOTE},
    {"TAS", POEP_ONLY, NO_NOTE},
    {"TRAP", EITHER, NO_NOTE},
    {"TRAPF", EITHER, NO_NOTE},
    {"remaining TRAPcc", POEP_ONLY, NO_NOTE},
    {"TRAPV", POEP_ONLY, NO_NOTE},
    {"TST", EITHER, NO_NOTE},
    {"UNLK", POEP_ONLY, NO_NOTE},
    {"UNPK", POEP_ONLY, NO_NOTE},
};

// Table 10-3, 10-7
const Classification PRIVILEGED[] = {
    {"ANDI to SR", POEP_ONLY, NO_NOTE},
    {"CINV", POEP_ONLY, NO_NOTE},
    {"CPUSH", POEP_ONLY, NO_NOTE},
    {"EORI to SR", POEP_ONLY, NO_NOTE},
    {"MOVE from SR", POEP_ONLY, NO_NOTE},
    {"MOVE to SR", POEP_ONLY, NO_NOTE},
    {"MOVE USP", POEP_ONLY, NO_NOTE},
    {"MOVEC", POEP_ONLY, NO_NOTE},
    {"MOVES", POEP_ONLY, NO_NOTE},
    {"ORI to SR", POEP_ONLY, NO_NOTE},
    {"PFLUSH", POEP_ONLY, NO_NOTE},
    {"PLPA", POEP_ONLY, NO_NOTE},
    {"RESET", POEP_ONLY, NO_NOTE},
    {"RTE", POEP_ONLY, NO_NOTE},
    {"STOP", POEP_ONLY, NO_NOTE},
};

// Table 10-4, 10-7
const Classification FLOATING_POINT[] = {
    {"FABS, FDABS, FSABS", POEP_BUT_ALLOWS, FP_NOTE},
    {"FADD, FDADD, FSADD", POEP_BUT_ALLOWS, FP_NOTE},
    {"FBcc", POEP_ONLY, NO_NOTE},
    {"FCMP", POEP_BUT_ALLOWS, FP_NOTE},
    {"FDIV, FDDIV, FSDIV, FSGLDIV", POEP_BUT_ALLOWS, FP_NOTE},
    {"FINT, FINTRZ", POEP_BUT_ALLOWS, FP_NOTE},
    {"FMOVE, FDMOVE, FSMOVE", POEP_BUT_ALLOWS, FP_NOTE}, // "Move Floating-Point Data Register"
    {"FMOVE", POEP_ONLY, NO_NOTE},                       // "Move System Control Register"
    {"FMOVEM", POEP_ONLY, NO_NOTE},
    {"FMUL, FDMUL, FSMUL, FSGLMUL", POEP_BUT_ALLOWS, FP_NOTE},
    {"FNEG, FDNEG, FSNEG", POEP_BUT_ALLOWS, FP_NOTE},
    {"FNOP", POEP_ONLY, NO_NOTE},
    {"FSQRT", POEP_BUT_ALLOWS, FP_NOTE},
    {"FSUB, FDSUB, FSSUB", POEP_BUT_ALLOWS, FP_NOTE},
    {"FTST", POEP_BUT_ALLOWS, FP_NOTE},
};

// The pairs of 10-8 to 10-10. failingTest: 5 or 6, or 0 if test 6 succeeds, the last one that the text speaks of
struct PairExample {
    const char *primary, *secondary;
    int failingTest;
};
const PairExample PAIRS[] = {
    {"add.l #<data>,a0", "mov.l (a0),d0", 5},
    {"add.l d1,d0", "lea (a1,d0.l),a0", 5},
    {"asl.l &k,d0", "add.l d0,d1", 6},
    {"add.l <ea>,d1", "sub.l d0,d1", 6},
    {"mov.l <ea>,d0", "add.l d0,d1", 0},
    {"<op>.l,Dx", "mov.l Dx,<mem>", 0},
};

// --- 10.2: stalls and additions, 10-10 to 10-12

enum Writer { // what has changed the register that the next instruction uses in an address
    ANY_OTHER,
    OPTIMIZED,   // LEA, MOVE.L #imm,Rn, MOVEQ, CLR.L Dn, and An of any (An)+ or -(An)
    LOAD_OF_AN,  // MOVE.L <mem>,An
};
enum Use {
    BASE,
    INDEX_L_1_4, // Xi.L*1 and Xi.L*4
    INDEX_OTHER, // Xi.L*2, Xi.L*8 and Xi.W
};
struct Stall {
    Writer writer;
    Use use;
    int clocks; // the maximum
};
const Stall STALLS[] = {
    {ANY_OTHER, BASE, 2},      {ANY_OTHER, INDEX_L_1_4, 2}, {ANY_OTHER, INDEX_OTHER, 3},
    {OPTIMIZED, BASE, 0},      {OPTIMIZED, INDEX_L_1_4, 0}, {OPTIMIZED, INDEX_OTHER, 3},
    {LOAD_OF_AN, BASE, 1}, // "used in an operand address calculation": the text does not speak of an index
};
// The example: muls.l #<data>,d0; mov.l (a0,d0.l*4),d1
const int MULS_THEN_INDEX_STALL = 2;

const int MISALIGNED_READ = 1;
const int MISALIGNED_WRITE = 2; // and for a read-modify-write

// The instructions that wait until the pipelines, the caches and the buffers are idle, 10-12
const char* const SYNCHRONIZING[] = {
    "andi_to_sr", "bkpt", "cas",       "cinv",   "cpush", "eori_to_sr", "halt", "lpstop", "move_to_sr",
    "movec",      "nop",  "ori_to_sr", "pflush", "plpa",  "reset",      "rte",  "stop",   "tas",
};

// --- 10.3: misses, 10-12 and 10-13. Memory that answers in w-x-y-z clocks

struct Miss {
    const char* name;
    int clocks, w, xyz;  // clocks + w * W + xyz * (X + Y + Z)
    int reads, writes;   // -1: not given
};
const Miss MISSES[] = {
    {"instruction ATC, U is set", 10, 3, 0, 3, 0},
    {"instruction ATC, U must be set", 18, 5, 0, 4, 1},
    {"data ATC, U and M in the proper state", 8, 3, 0, 3, 0},
    {"data ATC, M or U and M must be set", 14, 4, 0, 3, 1},
    {"data ATC, only U must be set", 16, 5, 0, 4, 1},
    {"instruction cache, line fill", 0, 1, 1, -1, -1},
    // "{+, if during x+y+z a memory data operand reference is made by a subsequent instruction, an operand execution
    // pipeline stall will take place until the entire line is written into the data cache during x+y+z}"
    {"data cache, copyback, line fill", 2, 1, 0, -1, -1},
    {"data cache, noncachable read", 2, 1, 0, -1, -1},
    {"data cache, noncachable write, precise or write buffer disabled", 3, 1, 0, -1, -1},
};

// --- 10.4 to 10.16: the tables. A cell is as printed, "clocks(reads/writes)", without the marks of the notes

#define DASH nullptr

enum Note {
    ADD_EA = 1,          // add the time of Table 10-5
    INDIRECT = 2,        // add 2(1/0) to the time of (bd,An,Xi*SF) for a memory indirect address
    SAME_REGISTER = 4,   // "op <ea>,An": one clock more if <ea> is (Ay)+ or -(Ay) and Ay = An
    EA_PLUS_ONE = 8,     // one clock more for all modes but Rn, (An), (An)+, -(An), (d16,An) and (d16,PC)
    CAS_EA = 16,         // 1 + the time of Table 10-5 for all modes but Rn, (An), (An)+, -(An) and (d16,An)
    CONDITIONAL = 32,    // "Word divides have conditional exit points"
    READ_HIT_11 = 64,    // MOVE16: the time is for misses of both accesses; 11(1/1) if the read hits in the data cache
    LINES = 128,         // the reads and writes are lines
    // The notes of Table 10-25, for the rows whose instruction has a format of the operand. The manual says "for all FPU
    // operations", and excepts FMOVEM only from FP_EXTENDED. FMOVEM, FSAVE and FRESTORE have no B, W or L to choose, but
    // FMOVEM of control registers moves long words: whether that adds the 3 clocks is open
    FP_FORMATS = 256,    // 3 clocks more for a B, W or L operand, 1(0/0) more for a double-precision immediate operand
    FP_EXTENDED = 512,   // 2 clocks more for an extended-precision operand
    FROM_RSTI = 1024,    // from the negation of RSTI until the first instruction enters the OEP
    ZERO_WAIT = 2048,    // autovector, or external vector without wait states
    POST_EXCEPTION = 4096, // add the time of the instruction minus 1 if a post-exception fault occurs
};

const int kColumns = 10;
struct Row {
    const char *name, *size; // "" as printed
    int notes;
    const char* cells[kColumns];
};

// Table 10-5, 10-14
const Row EA[] = {
    {"Dn", "", 0, {"0(0/0)"}},
    {"An", "", 0, {"0(0/0)"}},
    {"(An)", "", 0, {"0(0/0)"}},
    {"(An)+", "", 0, {"0(0/0)"}},
    {"-(An)", "", 0, {"0(0/0)"}},
    {"(d16,An)", "", 0, {"0(0/0)"}},
    {"(d8,An,Xi*SF)", "", 0, {"0(0/0)"}},
    {"(bd,An,Xi*SF)", "", 0, {"1(0/0)"}},
    {"([bd,An,Xn],od)", "", 0, {"3(1/0)"}},
    {"([bd,An],Xn,od)", "", 0, {"3(1/0)"}},
    {"(xxx).W", "", 0, {"0(0/0)"}},
    {"(xxx).L", "", 0, {"0(0/0)"}},
    {"(d16,PC)", "", 0, {"0(0/0)"}},
    {"(d8,PC,Xi*SF)", "", 0, {"0(0/0)"}},
    {"(bd,PC,Xi*SF)", "", 0, {"1(0/0)"}},
    {"#<data>", "", 0, {"0(0/0)"}},
    {"([bd,PC,Xn],od)", "", 0, {"3(1/0)"}},
    {"([bd,PC],Xn,od)", "", 0, {"3(1/0)"}},
};

// The columns "Destination" of Table 10-6, 10-7, 10-10, 10-12, 10-15 and 10-16
const char* const DESTINATIONS[] = {"Dn",       "An",            "(An)",          "(An)+",   "-(An)",
                                    "(d16,An)", "(d8,An,Xi*SF)", "(bd,An,Xi*SF)", "(xxx).WL"};

// Table 10-6, 10-15. INDIRECT for the source and for the destination (10-14)
const Row MOVE_BW[] = {
    {"Dn", "Byte, Word", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
    {"An", "Byte, Word", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
    {"(An)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(An)+", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"-(An)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d16,An)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d8,An,Xi*SF)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(bd,An,Xi*SF)", "Byte, Word", INDIRECT,
     {"2(1/0)", "2(1/0)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "4(1/1)", "3(1/1)"}},
    {"(xxx).W", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(xxx).L", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d16,PC)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d8,PC,Xi*SF)", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(bd,PC,Xi*SF)", "Byte, Word", INDIRECT,
     {"2(1/0)", "2(1/0)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "4(1/1)", "3(1/1)"}},
    {"#<data>", "Byte, Word", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "2(0/1)", "3(0/1)", "2(0/1)"}},
};

// Table 10-7, 10-15
const Row MOVE_L[] = {
    {"Dn", "Long", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
    {"An", "Long", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
    {"(An)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(An)+", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"-(An)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d16,An)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d8,An,Xi*SF)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(bd,An,Xi*SF)", "Long", INDIRECT,
     {"2(1/0)", "2(1/0)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "4(1/1)", "3(1/1)"}},
    {"(xxx).W", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(xxx).L", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d16,PC)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(d8,PC,Xi*SF)", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"(bd,PC,Xi*SF)", "Long", INDIRECT,
     {"2(1/0)", "2(1/0)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "3(1/1)", "4(1/1)", "3(1/1)"}},
    {"#<data>", "Long", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "2(0/1)", "3(0/1)", "2(0/1)"}},
};

// Table 10-8, 10-15. Columns: (Ax), (Ax)+, (xxx).L
const Row MOVE16[] = {
    {"(Ay)", "", READ_HIT_11 | LINES, {DASH, DASH, "18(1/1)"}},
    {"(Ay)+", "", READ_HIT_11 | LINES, {DASH, "18(1/1)", "18(1/1)"}},
    {"(xxx).L", "", READ_HIT_11 | LINES, {"18(1/1)", "18(1/1)", DASH}},
};

// Table 10-9, 10-16. Columns: op <ea>,An (SAME_REGISTER is only for this one), op <ea>,Dn, op Dn,<M>
const Row STANDARD[] = {
    {"ADD", "Byte, Word", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", "1(1/1)"}},
    {"ADD", "Long", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", "1(1/1)"}},
    {"AND", "Byte, Word", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"AND", "Long", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"CMP", "Byte, Word", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", DASH}},
    {"CMP", "Long", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", DASH}},
    {"DIVS", "Word", ADD_EA | CONDITIONAL, {DASH, "<=22(1/0)", DASH}},
    {"DIVS", "Long", ADD_EA | EA_PLUS_ONE, {DASH, "38(1/0)", DASH}},
    {"DIVU", "Word", ADD_EA | CONDITIONAL, {DASH, "<=22(1/0)", DASH}},
    {"DIVU", "Long", ADD_EA | EA_PLUS_ONE, {DASH, "38(1/0)", DASH}},
    {"EOR", "Byte, Word", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"EOR", "Long", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"MULS", "Word", ADD_EA, {DASH, "2(1/0)", DASH}},
    {"MULS", "Long", ADD_EA | EA_PLUS_ONE, {DASH, "2(1/0)", DASH}},
    {"MULU", "Word", ADD_EA, {DASH, "2(1/0)", DASH}},
    {"MULU", "Long", ADD_EA | EA_PLUS_ONE, {DASH, "2(1/0)", DASH}},
    {"OR", "Byte, Word", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"OR", "Long", ADD_EA, {DASH, "1(1/0)", "1(1/1)"}},
    {"SUB", "Byte, Word", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", "1(1/1)"}},
    {"SUB", "Long", ADD_EA | SAME_REGISTER, {"1(1/0)", "1(1/0)", "1(1/1)"}},
};

// Table 10-10, 10-17
const Row IMMEDIATE[] = {
    {"ADDI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"ADDI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"ADDQ", "Byte, Word", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "1(1/1)"}},
    {"ADDQ", "Long", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "1(1/1)"}},
    {"ANDI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"ANDI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"CMPI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "2(1/0)", "3(1/0)", "2(1/0)"}},
    {"CMPI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "2(1/0)", "3(1/0)", "2(1/0)"}},
    {"EORI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"EORI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"MOVEQ", "Long", INDIRECT, {"1(0/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"ORI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"ORI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"SUBI", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"SUBI", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"SUBQ", "Byte, Word", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "1(1/1)"}},
    {"SUBQ", "Long", INDIRECT,
     {"1(0/0)", "1(0/0)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "1(1/1)"}},
};

// Table 10-11, 10-18. Columns: Register, Memory. ADD_EA is for the memory
const Row SINGLE[] = {
    {"CAS", "Byte, Word", CAS_EA, {DASH, "19(1/1)"}},
    {"CAS", "Long", CAS_EA, {DASH, "19(1/1)"}},
    {"NBCD", "Byte", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NEG", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NEG", "Long", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NEGX", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NEGX", "Long", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NOT", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"NOT", "Long", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"Scc", "Byte -> False", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"Scc", "Byte -> True", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"TAS", "Byte", ADD_EA, {"1(0/0)", "17(1/1)"}},
    {"TST", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/0)"}},
    {"TST", "Long", ADD_EA, {"1(0/0)", "1(1/0)"}},
};

// Table 10-12, 10-18
const Row CLEAR[] = {
    {"CLR", "Byte, Word", INDIRECT,
     {"1(0/0)", DASH, "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
    {"CLR", "Long", INDIRECT,
     {"1(0/0)", DASH, "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "1(0/1)"}},
};

// Table 10-13, 10-19. Columns: Register, Memory. ADD_EA is for the memory; "These operations are word-size only"
const Row SHIFT[] = {
    {"ASL, ASR", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"ASL, ASR", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"LSL, LSR", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"LSL, LSR", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"ROL, ROR", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"ROL, ROR", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"ROXL, ROXR", "Byte, Word", ADD_EA, {"1(0/0)", "1(1/1)"}},
    {"ROXL, ROXR", "Long", ADD_EA, {"1(0/0)", DASH}},
};

// Table 10-14, 10-19. Columns: Register, Memory. ADD_EA is for the memory
const Row BIT_DYNAMIC[] = {
    {"BCHG", "Byte", ADD_EA, {DASH, "1(1/1)"}},
    {"BCHG", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"BCLR", "Byte", ADD_EA, {DASH, "1(1/1)"}},
    {"BCLR", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"BSET", "Byte", ADD_EA, {DASH, "1(1/1)"}},
    {"BSET", "Long", ADD_EA, {"1(0/0)", DASH}},
    {"BTST", "Byte", ADD_EA, {DASH, "1(1/0)"}},
    {"BTST", "Long", ADD_EA, {"1(0/0)", DASH}},
};

// Table 10-15, 10-20. The size of the second row of BCLR is not printed
const Row BIT_STATIC[] = {
    {"BCHG", "Byte", INDIRECT,
     {DASH, DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"BCHG", "Long", INDIRECT, {"1(0/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"BCLR", "Byte", INDIRECT,
     {DASH, DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"BCLR", "", INDIRECT, {"1(0/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"BSET", "Byte", INDIRECT,
     {DASH, DASH, "1(1/1)", "1(1/1)", "1(1/1)", "2(1/1)", "2(1/1)", "3(1/1)", "2(1/1)"}},
    {"BSET", "Long", INDIRECT, {"1(0/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"BTST", "Byte", INDIRECT,
     {DASH, DASH, "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "2(1/0)", "3(1/0)", "2(1/0)"}},
    {"BTST", "Long", INDIRECT, {"1(0/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
};

// Table 10-16, 10-20. "The type of offset and width (static, dynamic) does not affect the execution time"
const Row BIT_FIELD[] = {
    {"BFCHG", "< 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/1)", DASH, DASH, "8(2/1)", "9(2/1)", "10(2/1)", "9(2/1)"}},
    {"BFCHG", "= 5 Bytes", INDIRECT,
     {"12(0/0)", DASH, "12(4/2)", DASH, DASH, "12(4/2)", "13(4/2)", "14(4/2)", "13(4/2)"}},
    {"BFCLR", "< 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/1)", DASH, DASH, "8(2/1)", "9(2/1)", "10(2/1)", "9(2/1)"}},
    {"BFCLR", "= 5 Bytes", INDIRECT,
     {"12(0/0)", DASH, "12(4/2)", DASH, DASH, "12(4/2)", "13(4/2)", "14(4/2)", "13(4/2)"}},
    {"BFEXTS", "< 5 Bytes", INDIRECT,
     {"6(0/0)", DASH, "6(1/0)", DASH, DASH, "6(1/0)", "7(1/0)", "8(1/0)", "7(1/0)"}},
    {"BFEXTS", "= 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/0)", DASH, DASH, "8(2/0)", "9(2/0)", "10(2/0)", "9(2/0)"}},
    {"BFEXTU", "< 5 Bytes", INDIRECT,
     {"6(0/0)", DASH, "6(1/0)", DASH, DASH, "6(1/0)", "7(1/0)", "8(1/0)", "7(1/0)"}},
    {"BFEXTU", "= 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/0)", DASH, DASH, "8(2/0)", "9(2/0)", "10(2/0)", "9(2/0)"}},
    {"BFFFO", "< 5 Bytes", INDIRECT,
     {"9(0/0)", DASH, "9(1/0)", DASH, DASH, "9(1/0)", "10(1/0)", "11(1/0)", "10(1/0)"}},
    {"BFFFO", "= 5 Bytes", INDIRECT,
     {"11(0/0)", DASH, "11(2/0)", DASH, DASH, "11(2/0)", "12(2/0)", "13(2/0)", "12(2/0)"}},
    {"BFINS", "< 5 Bytes", INDIRECT,
     {"6(0/0)", DASH, "6(1/1)", DASH, DASH, "6(1/1)", "7(1/1)", "8(1/1)", "7(1/1)"}},
    {"BFINS", "= 5 Bytes", INDIRECT,
     {"6(0/0)", DASH, "6(2/2)", DASH, DASH, "6(2/2)", "7(2/2)", "8(2/2)", "7(2/2)"}},
    {"BFSET", "< 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/1)", DASH, DASH, "8(2/1)", "9(2/1)", "10(2/1)", "9(2/1)"}},
    {"BFSET", "= 5 Bytes", INDIRECT,
     {"12(0/0)", DASH, "12(4/2)", DASH, DASH, "12(4/2)", "13(4/2)", "14(4/2)", "13(4/2)"}},
    {"BFTST", "< 5 Bytes", INDIRECT,
     {"6(0/0)", DASH, "6(1/0)", DASH, DASH, "6(1/0)", "7(1/0)", "8(1/0)", "7(1/0)"}},
    {"BFTST", "= 5 Bytes", INDIRECT,
     {"8(0/0)", DASH, "8(2/0)", DASH, DASH, "8(2/0)", "9(2/0)", "10(2/0)", "9(2/0)"}},
};

// The columns of Table 10-17 and 10-18
enum BranchCase {
    FORWARD_TAKEN,      // "Not Predicted, Forward, Taken"
    FORWARD_NOT_TAKEN,  // "Not Predicted, Forward, Not Taken"
    BACKWARD_TAKEN,     // "Not Predicted, Backward, Taken"
    BACKWARD_NOT_TAKEN, // "Not Predicted, Backward, Not Taken"
    PREDICTED_TAKEN,    // "Predicted Correctly as Taken"
    PREDICTED_NOT_TAKEN, // "Predicted Correctly as Not Taken"
    MISPREDICTED,       // "Predicted Incorrectly"
};

// Table 10-17, 10-21
const Row BRANCH[] = {
    {"Bcc", "", 0, {"7(0/0)", "1(0/0)", "3(0/0)", "7(0/0)", "0(0/0)", "1(0/0)", "7(0/0)"}},
    {"BRA", "", 0, {"3(0/0)", DASH, "3(0/0)", DASH, "0(0/0)", DASH, DASH}},
    {"BSR", "", 0, {"3(0/1)", DASH, "3(0/1)", DASH, "1(0/1)", DASH, DASH}},
    {"DBcc", "", 0, {"3(0/0)", "8(0/0)", "3(0/0)", "8(0/0)", "2(0/0)", "2(0/0)", "8(0/0)"}},
    {"DBRA", "", 0, {"3(0/0)", "7(0/0)", "3(0/0)", "7(0/0)", "1(0/0)", "1(0/0)", "7(0/0)"}},
    {"FBcc", "", 0, {"8(0/0)", "2(0/0)", "8(0/0)", "2(0/0)", "2(0/0)", "2(0/0)", "8(0/0)"}},
};

// Table 10-18, 10-21
const Row JUMP[] = {
    {"JMP (d16,PC)", "", ADD_EA, {"3(0/0)", DASH, "3(0/0)", DASH, "0(0/0)", DASH, DASH}},
    {"JMP xxx.WL", "", ADD_EA, {"3(0/0)", DASH, "3(0/0)", DASH, "0(0/0)", DASH, DASH}},
    {"Remaining JMP", "", ADD_EA, {"5(0/0)", DASH, "5(0/0)", DASH, "5(0/0)", DASH, DASH}},
    {"JSR (d16,PC)", "", ADD_EA, {"3(0/1)", DASH, "3(0/1)", DASH, "1(0/1)", DASH, DASH}},
    {"JSR xxx.WL", "", ADD_EA, {"3(0/1)", DASH, "3(0/1)", DASH, "1(0/1)", DASH, DASH}},
    {"Remaining JSR", "", ADD_EA, {"5(0/1)", DASH, "5(0/1)", DASH, "5(0/1)", DASH, DASH}},
};

// Table 10-19, 10-21
const Row RETURN[] = {
    {"RTD", "", 0, {"7(1/0)"}},
    {"RTE", "", 0, {"17(3/0)"}},
    {"RTR", "", 0, {"8(2/0)"}},
    {"RTS", "", 0, {"7(1/0)"}},
};

// Table 10-20, 10-22. n: the number of registers. INDIRECT also for (bd,PC,Xi*SF)
const char* const LEA_COLUMNS[] = {"(An)",          "(An)+",    "-(An)",    "(d16,An)",      "(d8,An,Xi*SF)",
                                   "(bd,An,Xi*SF)", "(xxx).WL", "(d16,PC)", "(d8,PC,Xi*SF)", "(bd,PC,Xi*SF)"};
const Row LEA_PEA_MOVEM[] = {
    {"LEA", "", INDIRECT,
     {"1(0/0)", DASH, DASH, "1(0/0)", "1(0/0)", "2(0/0)", "1(0/0)", "1(0/0)", "1(0/0)", "2(0/0)"}},
    {"PEA", "", INDIRECT,
     {"1(0/1)", DASH, DASH, "2(0/1)", "2(0/1)", "3(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "2(0/1)"}},
    {"MOVEM Mem->Reg", "", INDIRECT,
     {"n(n/0)", "n(n/0)", DASH, "n(n/0)", "1+n(n/0)", "2+n(n/0)", "1+n(n/0)", "n(n/0)", "1+n(n/0)", "2+n(n/0)"}},
    {"MOVEM Reg->Mem", "", INDIRECT,
     {"n(0/n)", DASH, "n(0/n)", "n(0/n)", "1+n(0/n)", "2+n(0/n)", "1+n(0/n)", DASH, DASH, DASH}},
};

// Table 10-21, 10-22. Columns: op Dy,Dx; op <ea>y,<ea>x: (Ay)+,(Ax)+ for CMPM, -(Ay),-(Ax) for the others
const Row MULTIPRECISION[] = {
    {"ADDX", "Byte, Word", 0, {"1(0/0)", "2(2/1)"}},
    {"ADDX", "Long", 0, {"1(0/0)", "2(2/1)"}},
    {"CMPM", "Byte, Word", 0, {DASH, "2(2/0)"}},
    {"CMPM", "Long", 0, {DASH, "2(2/0)"}},
    {"SUBX", "Byte, Word", 0, {"1(0/0)", "2(2/1)"}},
    {"SUBX", "Long", 0, {"1(0/0)", "2(2/1)"}},
    {"ABCD", "Byte", 0, {"1(0/0)", "2(2/1)"}},
    {"SBCD", "Byte", 0, {"1(0/0)", "2(2/1)"}},
};

// Table 10-22, 10-23
const Row STATUS[] = {
    {"ANDI to SR", "", 0, {"12(0/0)"}},
    {"EORI to SR", "", 0, {"12(0/0)"}},
    {"MOVE from SR", "", ADD_EA, {"1(0/1)"}},
    {"MOVE to SR", "", ADD_EA, {"12(1/0)"}},
    {"ORI to SR", "", 0, {"5(0/0)"}},
};

// Table 10-23, 10-23
const char* const MOVES_COLUMNS[] = {"(An)",          "(An)+",         "-(An)",   "(d16,An)",
                                     "(d8,An,Xi*SF)", "(bd,An,Xi*SF)", "(xxx).WL"};
const Row MOVES[] = {
    {"Source<SFC> -> Rn", "Byte, Word", INDIRECT,
     {"1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)"}},
    {"Source<SFC> -> Rn", "Long", INDIRECT,
     {"1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)"}},
    {"Rn -> Dest <DFC>", "Byte, Word", INDIRECT,
     {"1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "3(0/1)", "2(0/1)"}},
    {"Rn -> Dest <DFC>", "Long", INDIRECT,
     {"1(0/1)", "1(0/1)", "1(0/1)", "1(0/1)", "2(0/1)", "3(0/1)", "2(0/1)"}},
};

// Table 10-24, 10-23 and 10-24. Columns: Register, Memory, Reg -> Dest, Source -> Reg. ADD_EA is for the memory
const Row MISCELLANEOUS[] = {
    {"ANDI to CCR", "Byte", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"CHK", "Word", ADD_EA, {"2(0/0)", "2(1/0)", DASH, DASH}},
    {"CHK", "Long", ADD_EA, {"2(0/0)", "2(1/0)", DASH, DASH}},
    {"CINVA", "", 0, {DASH, "<=17(0/0)", DASH, DASH}},
    {"CINVL", "", 0, {DASH, "<=18(0/0)", DASH, DASH}},
    {"CINVP", "", 0, {DASH, "<=274(0/0)", DASH, DASH}},
    {"CPUSHA", "", LINES, {DASH, "<=5394(0/512)", DASH, DASH}},
    {"CPUSHL", "", LINES, {DASH, "<=26(0/1)", DASH, DASH}},
    {"CPUSHP", "", LINES, {DASH, "<=2838(0/256)", DASH, DASH}},
    {"EORI to CCR", "Byte", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"EXG", "Long", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"EXT", "Word", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"EXT", "Long", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"EXTB", "Long", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"LINK", "Word", 0, {"2(0/1)", DASH, DASH, DASH}},
    {"LINK", "Long", 0, {"2(0/1)", DASH, DASH, DASH}},
    {"LPSTOP", "Word", 0, {"15(0/1)", DASH, DASH, DASH}},
    {"MOVE from CCR", "Word", ADD_EA, {"1(0/0)", "1(0/1)", DASH, DASH}},
    {"MOVE to CCR", "Word", ADD_EA, {"1(0/0)", "1(1/0)", DASH, DASH}},
    {"MOVE from USP", "Long", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"MOVE to USP", "Long", 0, {"2(0/0)", DASH, DASH, DASH}},
    {"MOVEC (SFC,DFC,USP,VBR,PCR)", "Long", 0, {DASH, DASH, "12(0/0)", "11(0/0)"}},
    {"MOVEC (CACR,TC,TTR,BUSCR,URP,SRP)", "Long", 0, {DASH, DASH, "15(0/0)", "14(0/0)"}},
    {"NOP", "", 0, {"9(0/0)", DASH, DASH, DASH}},
    {"ORI to CCR", "Byte", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"PACK", "", 0, {"2(0/0)", "2(1/1)", DASH, DASH}},
    // 10-24
    {"PLPA (ATC hit)", "", 0, {"15(0/0)", DASH, DASH, DASH}},
    {"PLPA (ATC miss)", "", 0, {"28(0/0)", DASH, DASH, DASH}},
    {"PFLUSH", "", 0, {"18(0/0)", DASH, DASH, DASH}},
    {"PFLUSHN", "", 0, {"18(0/0)", DASH, DASH, DASH}},
    {"PFLUSHAN", "", 0, {"33(0/0)", DASH, DASH, DASH}},
    {"PFLUSHA", "", 0, {"33(0/0)", DASH, DASH, DASH}},
    {"RESET", "", 0, {"520(0/0)", DASH, DASH, DASH}},
    {"STOP", "Word", 0, {"8(0/0)", DASH, DASH, DASH}},
    {"SWAP", "Word", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"TRAPF", "", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"TRAPcc", "", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"TRAPV", "", 0, {"1(0/0)", DASH, DASH, DASH}},
    {"UNLK", "", 0, {"1(1/0)", DASH, DASH, DASH}},
    {"UNPK", "", 0, {"2(0/0)", "2(1/1)", DASH, DASH}},
};

// Table 10-25, 10-24 and 10-25. The columns of (d16,An), (d8,An,Xi*SF) and (bd,An,Xi*SF) are also
// those of the same modes with PC. n: the number of registers
const char* const FPU_COLUMNS[] = {"FPn",      "Dn",            "(An)",          "(An)+",    "-(An)",
                                   "(d16,An)", "(d8,An,Xi*SF)", "(bd,An,Xi*SF)", "(xxx).WL", "#<imm>"};
const int kFp = FP_FORMATS | FP_EXTENDED | INDIRECT;
const Row FPU[] = {
    {"FABS", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FDABS", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FSABS", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FADD", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FDADD", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FSADD", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FCMP", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FDIV", "", kFp,
     {"37(0/0)", "39(0/0)", "37(1/0)", "37(1/0)", "37(1/0)", "37(1/0)", "38(1/0)", "39(1/0)", "38(1/0)", "38(0/0)"}},
    {"FDDIV", "", kFp,
     {"37(0/0)", "39(0/0)", "37(1/0)", "37(1/0)", "37(1/0)", "37(1/0)", "38(1/0)", "39(1/0)", "38(1/0)", "38(0/0)"}},
    {"FSDIV", "", kFp,
     {"37(0/0)", "39(0/0)", "37(1/0)", "37(1/0)", "37(1/0)", "37(1/0)", "38(1/0)", "39(1/0)", "38(1/0)", "38(0/0)"}},
    {"FMOVE ,FPx", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "1(0/0)"}},
    {"FDMOVE ,FPx", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "1(0/0)"}},
    {"FSMOVE ,FPx", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "1(0/0)"}},
    {"FMOVE FPy,", "", kFp,
     {DASH, "3(0/0)", "1(0/1)", "1(0/1)", "1(0/1)", "1(1/0)", "2(0/1)", "3(0/1)", "2(0/1)", DASH}},
    {"FMOVE ,FPCR", "", kFp,
     {DASH, "8(0/0)", "6(1/0)", "6(1/0)", "6(1/0)", "6(1/0)", "7(1/0)", "8(1/0)", "7(1/0)", "7(0/0)"}},
    {"FMOVE FPCR,", "", kFp,
     {DASH, "4(0/0)", "2(0/1)", "2(0/1)", "2(0/1)", "2(1/0)", "3(0/1)", "4(0/1)", "3(0/1)", DASH}},
    {"FINT", "", kFp,
     {"3(0/0)", "4(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "5(1/0)", "3(1/0)", "3(0/0)"}},
    {"FINTRZ", "", kFp,
     {"3(0/0)", "4(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "5(1/0)", "3(1/0)", "3(0/0)"}},
    // 10-25
    {"FSGLDIV", "", kFp,
     {"37(0/0)", "39(0/0)", "37(1/0)", "37(1/0)", "37(1/0)", "37(1/0)", "38(1/0)", "39(1/0)", "38(1/0)", "38(0/0)"}},
    {"FSGLMUL", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FMOVEM ,FPx", "", INDIRECT,
     {DASH, DASH, "1+3n(3n/0)", "1+3n(3n/0)", DASH, "1+3n(3n/0)", "2+3n(3n/0)", "3+3n(3n/0)", "2+3n(3n/0)", DASH}},
    {"FMOVEM FPy,", "", INDIRECT,
     {DASH, DASH, "1+3n(0/3n)", DASH, "1+3n(0/3n)", "1+3n(0/3n)", "2+3n(0/3n)", "3+3n(0/3n)", "2+3n(0/3n)", DASH}},
    {"FMUL", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FDMUL", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FSMUL", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "4(0/0)"}},
    {"FNEG", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FDNEG", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FSNEG", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "2(0/0)"}},
    {"FSUB", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "3(0/0)"}},
    {"FDSUB", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "3(0/0)"}},
    {"FSSUB", "", kFp,
     {"3(0/0)", "5(0/0)", "3(1/0)", "3(1/0)", "3(1/0)", "3(1/0)", "4(1/0)", "5(1/0)", "4(1/0)", "3(0/0)"}},
    {"FTST", "", kFp,
     {"1(0/0)", "3(0/0)", "1(1/0)", "1(1/0)", "1(1/0)", "1(1/0)", "2(1/0)", "3(1/0)", "2(1/0)", "1(0/0)"}},
    {"FSQRT", "", kFp,
     {"68(0/0)", "70(0/0)", "68(1/0)", "68(1/0)", "68(1/0)", "68(1/0)", "69(1/0)", "70(1/0)", "69(1/0)", "69(0/0)"}},
    {"FSSQRT", "", kFp,
     {"68(0/0)", "70(0/0)", "68(1/0)", "68(1/0)", "68(1/0)", "68(1/0)", "69(1/0)", "70(1/0)", "69(1/0)", "69(0/0)"}},
    {"FDSQRT", "", kFp,
     {"68(0/0)", "70(0/0)", "68(1/0)", "68(1/0)", "68(1/0)", "68(1/0)", "69(1/0)", "70(1/0)", "69(1/0)", "69(0/0)"}},
    {"FSAVE", "", 0, {DASH, DASH, "3(0/3)", DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"FRESTORE", "", 0, {DASH, DASH, "6(3/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"FMOVEM ,FPxR", "", 0, {DASH, DASH, "7(n/0)", DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
    {"FMOVEM FPxR,", "", 0, {DASH, DASH, "5(0/n)", DASH, DASH, DASH, DASH, DASH, DASH, DASH}},
};

// Table 10-26, 10-26. With the time of the instruction, the frame, the vector and the fetch of the handler's first
// instruction
const Row EXCEPTION[] = {
    {"CPU Reset", "", FROM_RSTI, {"45(2/0)"}},
    {"Bus Error", "", 0, {"19(1/4)"}},
    {"Address Error", "", 0, {"19(1/3)"}},
    {"Illegal Instruction", "", 0, {"19(1/2)"}},
    {"Integer Divide By Zero", "", ADD_EA, {"20(1/3)"}},
    {"CHK Instruction", "", ADD_EA, {"20(1/3)"}},
    {"TRAPV, TRAPcc Instructions", "", 0, {"19(1/3)"}},
    {"Privilege Violation", "", 0, {"19(1/2)"}},
    {"Trace", "", 0, {"19(1/3)"}},
    {"Line A Emulator", "", 0, {"19(1/2)"}},
    {"Line F Emulator", "", 0, {"19(1/2)"}},
    {"Unimplemented EA", "", 0, {"19(1/2)"}},
    {"Unimplemented Integer", "", 0, {"19(1/2)"}},
    {"Format Error", "", 0, {"23(1/2)"}},
    {"Nonsupported FP", "", 0, {"19(1/3)"}},
    {"Interrupt", "", ZERO_WAIT, {"23(1/2)"}},
    {"TRAP Instructions", "", 0, {"19(1/2)"}},
    {"FP Branch on Unordered Condition", "", 0, {"21(1/3)"}},
    {"FP Inexact Result", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Divide By Zero", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Underflow", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Operand Error", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Overflow", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Signaling NAN", "", POST_EXCEPTION, {"19(1/3)"}},
    {"FP Unimplemented Data Type", "", 0, {"19(1/3)"}},
};

} // namespace m68060
