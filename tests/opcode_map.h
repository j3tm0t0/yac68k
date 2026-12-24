// The 68000 instructions, and those that the 68010 adds. Each instruction form has its opcode bits and the addressing
// modes it allows.
//
// Written from the instruction formats in section 8.2 and the addressing mode tables of each instruction in chapter 4
// (those that apply to the 68000) of the M68000 Family Programmer's Reference Manual (M68000PM/AD). Kept independent
// of the core's decoder.
//
// The MC68LC040 and MC68EC040 have the operation words of the MC68040 (PRM table A-1, UM40 A-5, B-10): what differs is
// the exception of the FP instructions, and that PFLUSH and PTEST do nothing on the MC68EC040.
// The MC68EC030 has the operation words of the MC68030: which command words exist differs (tests/m68030/ec_test.cpp).
#pragma once

#include <stdint.h>

namespace {

// Allowed addressing modes, from the left:
//   Dn, An, (An), (An)+, -(An), (d16,An), (d8,An,Xn), (xxx).W, (xxx).L, (d16,PC), (d8,PC,Xn), #<data>
#define EA_ANY "111111111111"        // all
#define EA_DATA "1-1111111111"       // all but An
#define EA_DATA_NOIMM "1-111111111-" // all but An and #<data>
#define EA_ALT "111111111---"        // alterable
#define EA_DATA_ALT "1-1111111---"   // data alterable
#define EA_MEM_ALT "--1111111---"    // memory alterable
#define EA_CTRL "--1--111111-"       // control
#define EA_TO_MEM "--1-11111---"     // MOVEM registers to memory
#define EA_TO_REG "--11-111111-"     // MOVEM memory to registers

struct Form {
    const char* name;
    uint16_t mask, value;
    const char* ea; // Modes allowed when the low 6 bits are an effective address. nullptr: no effective address
};

const Form kForms[] = {
    // 0000: bit operations, MOVEP, immediate
    {"ORI to CCR", 0xffff, 0x003c, nullptr},
    {"ORI to SR", 0xffff, 0x007c, nullptr},
    {"ORI.B", 0xffc0, 0x0000, EA_DATA_ALT},
    {"ORI.W", 0xffc0, 0x0040, EA_DATA_ALT},
    {"ORI.L", 0xffc0, 0x0080, EA_DATA_ALT},
    {"ANDI to CCR", 0xffff, 0x023c, nullptr},
    {"ANDI to SR", 0xffff, 0x027c, nullptr},
    {"ANDI.B", 0xffc0, 0x0200, EA_DATA_ALT},
    {"ANDI.W", 0xffc0, 0x0240, EA_DATA_ALT},
    {"ANDI.L", 0xffc0, 0x0280, EA_DATA_ALT},
    {"SUBI.B", 0xffc0, 0x0400, EA_DATA_ALT},
    {"SUBI.W", 0xffc0, 0x0440, EA_DATA_ALT},
    {"SUBI.L", 0xffc0, 0x0480, EA_DATA_ALT},
    {"ADDI.B", 0xffc0, 0x0600, EA_DATA_ALT},
    {"ADDI.W", 0xffc0, 0x0640, EA_DATA_ALT},
    {"ADDI.L", 0xffc0, 0x0680, EA_DATA_ALT},
    {"EORI to CCR", 0xffff, 0x0a3c, nullptr},
    {"EORI to SR", 0xffff, 0x0a7c, nullptr},
    {"EORI.B", 0xffc0, 0x0a00, EA_DATA_ALT},
    {"EORI.W", 0xffc0, 0x0a40, EA_DATA_ALT},
    {"EORI.L", 0xffc0, 0x0a80, EA_DATA_ALT},
    {"CMPI.B", 0xffc0, 0x0c00, EA_DATA_ALT}, // PC relative from the 68020 on
    {"CMPI.W", 0xffc0, 0x0c40, EA_DATA_ALT},
    {"CMPI.L", 0xffc0, 0x0c80, EA_DATA_ALT},
    {"BTST #", 0xffc0, 0x0800, EA_DATA_NOIMM},
    {"BCHG #", 0xffc0, 0x0840, EA_DATA_ALT},
    {"BCLR #", 0xffc0, 0x0880, EA_DATA_ALT},
    {"BSET #", 0xffc0, 0x08c0, EA_DATA_ALT},
    {"BTST Dn", 0xf1c0, 0x0100, EA_DATA},
    {"BCHG Dn", 0xf1c0, 0x0140, EA_DATA_ALT},
    {"BCLR Dn", 0xf1c0, 0x0180, EA_DATA_ALT},
    {"BSET Dn", 0xf1c0, 0x01c0, EA_DATA_ALT},
    {"MOVEP.W to Dn", 0xf1f8, 0x0108, nullptr},
    {"MOVEP.L to Dn", 0xf1f8, 0x0148, nullptr},
    {"MOVEP.W to memory", 0xf1f8, 0x0188, nullptr},
    {"MOVEP.L to memory", 0xf1f8, 0x01c8, nullptr},
    // 0001, 0010, 0011: MOVE (one line per destination mode)
#define MOVE_FORMS(size, line, src)                                       \
    {"MOVE." size " to Dn", 0xf1c0, (line) | 0x000, src},                 \
        {"MOVE." size " to (An)", 0xf1c0, (line) | 0x080, src},           \
        {"MOVE." size " to (An)+", 0xf1c0, (line) | 0x0c0, src},          \
        {"MOVE." size " to -(An)", 0xf1c0, (line) | 0x100, src},          \
        {"MOVE." size " to (d16,An)", 0xf1c0, (line) | 0x140, src},       \
        {"MOVE." size " to (d8,An,Xn)", 0xf1c0, (line) | 0x180, src},     \
        {"MOVE." size " to (xxx).W", 0xffc0, (line) | 0x1c0, src},        \
        {"MOVE." size " to (xxx).L", 0xffc0, (line) | 0x3c0, src}
    MOVE_FORMS("B", 0x1000, EA_DATA), // no An source for a byte
    MOVE_FORMS("L", 0x2000, EA_ANY),
    MOVE_FORMS("W", 0x3000, EA_ANY),
    {"MOVEA.L", 0xf1c0, 0x2040, EA_ANY},
    {"MOVEA.W", 0xf1c0, 0x3040, EA_ANY},
    // 0100: miscellaneous
    {"NEGX.B", 0xffc0, 0x4000, EA_DATA_ALT},
    {"NEGX.W", 0xffc0, 0x4040, EA_DATA_ALT},
    {"NEGX.L", 0xffc0, 0x4080, EA_DATA_ALT},
    {"MOVE from SR", 0xffc0, 0x40c0, EA_DATA_ALT},
    {"CLR.B", 0xffc0, 0x4200, EA_DATA_ALT},
    {"CLR.W", 0xffc0, 0x4240, EA_DATA_ALT},
    {"CLR.L", 0xffc0, 0x4280, EA_DATA_ALT},
    {"NEG.B", 0xffc0, 0x4400, EA_DATA_ALT},
    {"NEG.W", 0xffc0, 0x4440, EA_DATA_ALT},
    {"NEG.L", 0xffc0, 0x4480, EA_DATA_ALT},
    {"MOVE to CCR", 0xffc0, 0x44c0, EA_DATA},
    {"NOT.B", 0xffc0, 0x4600, EA_DATA_ALT},
    {"NOT.W", 0xffc0, 0x4640, EA_DATA_ALT},
    {"NOT.L", 0xffc0, 0x4680, EA_DATA_ALT},
    {"MOVE to SR", 0xffc0, 0x46c0, EA_DATA},
    {"NBCD", 0xffc0, 0x4800, EA_DATA_ALT},
    {"SWAP", 0xfff8, 0x4840, nullptr},
    {"PEA", 0xffc0, 0x4840, EA_CTRL},
    {"EXT.W", 0xfff8, 0x4880, nullptr},
    {"EXT.L", 0xfff8, 0x48c0, nullptr},
    {"MOVEM.W to memory", 0xffc0, 0x4880, EA_TO_MEM},
    {"MOVEM.L to memory", 0xffc0, 0x48c0, EA_TO_MEM},
    {"MOVEM.W to registers", 0xffc0, 0x4c80, EA_TO_REG},
    {"MOVEM.L to registers", 0xffc0, 0x4cc0, EA_TO_REG},
    {"TST.B", 0xffc0, 0x4a00, EA_DATA_ALT}, // An, PC relative and #<data> from the 68020 on
    {"TST.W", 0xffc0, 0x4a40, EA_DATA_ALT},
    {"TST.L", 0xffc0, 0x4a80, EA_DATA_ALT},
    {"TAS", 0xffc0, 0x4ac0, EA_DATA_ALT},
    {"LEA", 0xf1c0, 0x41c0, EA_CTRL},
    {"CHK.W", 0xf1c0, 0x4180, EA_DATA},
    {"TRAP", 0xfff0, 0x4e40, nullptr},
    {"LINK", 0xfff8, 0x4e50, nullptr},
    {"UNLK", 0xfff8, 0x4e58, nullptr},
    {"MOVE to USP", 0xfff8, 0x4e60, nullptr},
    {"MOVE from USP", 0xfff8, 0x4e68, nullptr},
    {"RESET", 0xffff, 0x4e70, nullptr},
    {"NOP", 0xffff, 0x4e71, nullptr},
    {"STOP", 0xffff, 0x4e72, nullptr},
    {"RTE", 0xffff, 0x4e73, nullptr},
    {"RTS", 0xffff, 0x4e75, nullptr},
    {"TRAPV", 0xffff, 0x4e76, nullptr},
    {"RTR", 0xffff, 0x4e77, nullptr},
    {"JSR", 0xffc0, 0x4e80, EA_CTRL},
    {"JMP", 0xffc0, 0x4ec0, EA_CTRL},
    // 0101: ADDQ, SUBQ, Scc, DBcc
    {"ADDQ.B", 0xf1c0, 0x5000, EA_DATA_ALT}, // An only for word and long
    {"ADDQ.W", 0xf1c0, 0x5040, EA_ALT},
    {"ADDQ.L", 0xf1c0, 0x5080, EA_ALT},
    {"SUBQ.B", 0xf1c0, 0x5100, EA_DATA_ALT},
    {"SUBQ.W", 0xf1c0, 0x5140, EA_ALT},
    {"SUBQ.L", 0xf1c0, 0x5180, EA_ALT},
    {"Scc", 0xf0c0, 0x50c0, EA_DATA_ALT},
    {"DBcc", 0xf0f8, 0x50c8, nullptr},
    // 0110, 0111
    {"BRA/BSR/Bcc", 0xf000, 0x6000, nullptr},
    {"MOVEQ", 0xf100, 0x7000, nullptr},
    // 1000: OR, DIV, SBCD
    {"OR.B to Dn", 0xf1c0, 0x8000, EA_DATA},
    {"OR.W to Dn", 0xf1c0, 0x8040, EA_DATA},
    {"OR.L to Dn", 0xf1c0, 0x8080, EA_DATA},
    {"OR.B to <ea>", 0xf1c0, 0x8100, EA_MEM_ALT},
    {"OR.W to <ea>", 0xf1c0, 0x8140, EA_MEM_ALT},
    {"OR.L to <ea>", 0xf1c0, 0x8180, EA_MEM_ALT},
    {"DIVU.W", 0xf1c0, 0x80c0, EA_DATA},
    {"DIVS.W", 0xf1c0, 0x81c0, EA_DATA},
    {"SBCD", 0xf1f0, 0x8100, nullptr},
    // 1001: SUB, SUBX
    {"SUB.B to Dn", 0xf1c0, 0x9000, EA_DATA},
    {"SUB.W to Dn", 0xf1c0, 0x9040, EA_ANY},
    {"SUB.L to Dn", 0xf1c0, 0x9080, EA_ANY},
    {"SUB.B to <ea>", 0xf1c0, 0x9100, EA_MEM_ALT},
    {"SUB.W to <ea>", 0xf1c0, 0x9140, EA_MEM_ALT},
    {"SUB.L to <ea>", 0xf1c0, 0x9180, EA_MEM_ALT},
    {"SUBA.W", 0xf1c0, 0x90c0, EA_ANY},
    {"SUBA.L", 0xf1c0, 0x91c0, EA_ANY},
    {"SUBX.B", 0xf1f0, 0x9100, nullptr},
    {"SUBX.W", 0xf1f0, 0x9140, nullptr},
    {"SUBX.L", 0xf1f0, 0x9180, nullptr},
    // 1011: CMP, EOR
    {"CMP.B", 0xf1c0, 0xb000, EA_DATA},
    {"CMP.W", 0xf1c0, 0xb040, EA_ANY},
    {"CMP.L", 0xf1c0, 0xb080, EA_ANY},
    {"CMPA.W", 0xf1c0, 0xb0c0, EA_ANY},
    {"CMPA.L", 0xf1c0, 0xb1c0, EA_ANY},
    {"EOR.B", 0xf1c0, 0xb100, EA_DATA_ALT},
    {"EOR.W", 0xf1c0, 0xb140, EA_DATA_ALT},
    {"EOR.L", 0xf1c0, 0xb180, EA_DATA_ALT},
    {"CMPM.B", 0xf1f8, 0xb108, nullptr},
    {"CMPM.W", 0xf1f8, 0xb148, nullptr},
    {"CMPM.L", 0xf1f8, 0xb188, nullptr},
    // 1100: AND, MUL, ABCD, EXG
    {"AND.B to Dn", 0xf1c0, 0xc000, EA_DATA},
    {"AND.W to Dn", 0xf1c0, 0xc040, EA_DATA},
    {"AND.L to Dn", 0xf1c0, 0xc080, EA_DATA},
    {"AND.B to <ea>", 0xf1c0, 0xc100, EA_MEM_ALT},
    {"AND.W to <ea>", 0xf1c0, 0xc140, EA_MEM_ALT},
    {"AND.L to <ea>", 0xf1c0, 0xc180, EA_MEM_ALT},
    {"MULU.W", 0xf1c0, 0xc0c0, EA_DATA},
    {"MULS.W", 0xf1c0, 0xc1c0, EA_DATA},
    {"ABCD", 0xf1f0, 0xc100, nullptr},
    {"EXG Dx,Dy", 0xf1f8, 0xc140, nullptr},
    {"EXG Ax,Ay", 0xf1f8, 0xc148, nullptr},
    {"EXG Dx,Ay", 0xf1f8, 0xc188, nullptr},
    // 1101: ADD, ADDX
    {"ADD.B to Dn", 0xf1c0, 0xd000, EA_DATA},
    {"ADD.W to Dn", 0xf1c0, 0xd040, EA_ANY},
    {"ADD.L to Dn", 0xf1c0, 0xd080, EA_ANY},
    {"ADD.B to <ea>", 0xf1c0, 0xd100, EA_MEM_ALT},
    {"ADD.W to <ea>", 0xf1c0, 0xd140, EA_MEM_ALT},
    {"ADD.L to <ea>", 0xf1c0, 0xd180, EA_MEM_ALT},
    {"ADDA.W", 0xf1c0, 0xd0c0, EA_ANY},
    {"ADDA.L", 0xf1c0, 0xd1c0, EA_ANY},
    {"ADDX.B", 0xf1f0, 0xd100, nullptr},
    {"ADDX.W", 0xf1f0, 0xd140, nullptr},
    {"ADDX.L", 0xf1f0, 0xd180, nullptr},
    // 1110: shifts and rotates (in memory: by 1 bit, word only)
    {"ASR <ea>", 0xffc0, 0xe0c0, EA_MEM_ALT},
    {"ASL <ea>", 0xffc0, 0xe1c0, EA_MEM_ALT},
    {"LSR <ea>", 0xffc0, 0xe2c0, EA_MEM_ALT},
    {"LSL <ea>", 0xffc0, 0xe3c0, EA_MEM_ALT},
    {"ROXR <ea>", 0xffc0, 0xe4c0, EA_MEM_ALT},
    {"ROXL <ea>", 0xffc0, 0xe5c0, EA_MEM_ALT},
    {"ROR <ea>", 0xffc0, 0xe6c0, EA_MEM_ALT},
    {"ROL <ea>", 0xffc0, 0xe7c0, EA_MEM_ALT},
#define SHIFT_FORMS(size, bits)                            \
    {"ASR." size, 0xf1d8, 0xe000 | (bits), nullptr},       \
        {"LSR." size, 0xf1d8, 0xe008 | (bits), nullptr},   \
        {"ROXR." size, 0xf1d8, 0xe010 | (bits), nullptr},  \
        {"ROR." size, 0xf1d8, 0xe018 | (bits), nullptr},   \
        {"ASL." size, 0xf1d8, 0xe100 | (bits), nullptr},   \
        {"LSL." size, 0xf1d8, 0xe108 | (bits), nullptr},   \
        {"ROXL." size, 0xf1d8, 0xe110 | (bits), nullptr},  \
        {"ROL." size, 0xf1d8, 0xe118 | (bits), nullptr}
    SHIFT_FORMS("B", 0x00),
    SHIFT_FORMS("W", 0x40),
    SHIFT_FORMS("L", 0x80),
};

// The forms that the 68010 adds (PRM Table A-1 and the instruction pages; BKPT follows with its step of #13)
const Form kForms68010[] = {
    {"MOVE from CCR", 0xffc0, 0x42c0, EA_DATA_ALT}, // PRM 4-121
    {"RTD", 0xffff, 0x4e74, nullptr},               // PRM 4-166
    {"MOVEC Rc,Rn", 0xffff, 0x4e7a, nullptr},       // PRM 6-22
    {"MOVEC Rn,Rc", 0xffff, 0x4e7b, nullptr},
    {"MOVES.B", 0xffc0, 0x0e00, EA_MEM_ALT}, // PRM 6-24
    {"MOVES.W", 0xffc0, 0x0e40, EA_MEM_ALT},
    {"MOVES.L", 0xffc0, 0x0e80, EA_MEM_ALT},
    {"BKPT", 0xfff8, 0x4848, nullptr}, // PRM 4-53: the illegal instruction exception after a CPU space cycle
};

// The models. Bit masks, so that a form can name the models that have it
enum : unsigned {
    M68000 = 1,
    M68010 = 2,
    M68020 = 4,
    M68030 = 8,
    M68040 = 16,
    M68060 = 32,
    FROM_68020 = M68020 | M68030 | M68040 | M68060,
    FROM_68040 = M68040 | M68060
};

// What an operation word is on a model, beyond the forms above
enum Kind {
    INSTRUCTION, // an instruction (also where the second word decides whether the addressing mode is valid)
    PENDING,     // an instruction by the manuals that the core does not have yet: line F there until it comes
    PRIVILEGED,  // no instruction, but privileged: a privilege violation in user mode, before anything else
};

struct ModelForm {
    Form form;
    unsigned models;
    Kind kind;
    unsigned cpIds; // for a coprocessor form, the IDs in bits 11-9 that it is (bit n: ID n); 0 for another form
};

// Addressing modes of the 68020 and later beyond the 68000's, and of their new instructions
#define EA_CTRL_ALT "--1--1111---"     // control alterable
#define EA_DN_CTRL "1-1--111111-"      // Dn and control (BFTST, BFEXTU, BFEXTS, BFFFO)
#define EA_DN_CTRL_ALT "1-1--1111---"  // Dn and control alterable (BFCHG, BFCLR, BFSET, BFINS)
#define EA_SAVE "--1-11111---"         // control alterable and -(An): cpSAVE, FSAVE
#define EA_RESTORE "--11-111111-"      // control and (An)+: cpRESTORE, FRESTORE (m68020/coprocessor_opcodes.h)
#define EA_PC "---------11-"           // (d16,PC), (d8,PC,Xn)
#define EA_PC_IMM "---------111"       // and #<data>
#define EA_AN_PC_IMM "-1-------111"    // An, (d16,PC), (d8,PC,Xn), #<data>

// The coprocessor instructions as forms of bits 8-0 (UM20 7.2 and Figures 7-6 to 7-17; PRM 4-88, 6-6, 6-7), for the IDs
// in ids, on the models in models. The FPUs of the 68040 and 68060 have the same forms with ID 1 (PRM section 5; UM40
// 9.1; UM60 6-1). CP_KINDS gives a kind to the eight forms of instructions and one to SAVE and RESTORE
#define CP_KINDS(prefix, models, ids, op, state)                                     \
    {{prefix "GEN", 0xf1c0, 0xf000, nullptr}, models, op, ids},                      \
        {{prefix "Scc", 0xf1c0, 0xf040, EA_DATA_ALT}, models, op, ids},              \
        {{prefix "DBcc", 0xf1f8, 0xf048, nullptr}, models, op, ids},                 \
        {{prefix "TRAPcc.W", 0xf1ff, 0xf07a, nullptr}, models, op, ids},             \
        {{prefix "TRAPcc.L", 0xf1ff, 0xf07b, nullptr}, models, op, ids},             \
        {{prefix "TRAPcc", 0xf1ff, 0xf07c, nullptr}, models, op, ids},               \
        {{prefix "Bcc.W", 0xf1c0, 0xf080, nullptr}, models, op, ids},                \
        {{prefix "Bcc.L", 0xf1c0, 0xf0c0, nullptr}, models, op, ids},                \
        {{prefix "SAVE", 0xf1c0, 0xf100, EA_SAVE}, models, state, ids},              \
        {{prefix "RESTORE", 0xf1c0, 0xf140, EA_RESTORE}, models, state, ids}
#define CP_FORMS(prefix, models, ids) CP_KINDS(prefix, models, ids, INSTRUCTION, INSTRUCTION)

// What the 68020, 68030, 68040 and 68060 add to the 68010's forms, and the forms that are not on all of them. From the
// M68000 Family Programmer's Reference Manual (PRM) Table A-1 and its instruction pages, and the User's Manuals of the
// MC68020 (UM20), MC68030 (UM30), MC68040 (UM40) and MC68060 (UM60). The 68EC020 has the 68020's. To add a form of a
// later model, or one that comes to the core: a line here (PENDING until the core has it).
const ModelForm kLaterForms[] = {
    // Wider addressing modes of 68000 instructions (PRM 4-79, 4-192)
    {{"CMPI.B (PC)", 0xffc0, 0x0c00, EA_PC}, FROM_68020, INSTRUCTION, 0},
    {{"CMPI.W (PC)", 0xffc0, 0x0c40, EA_PC}, FROM_68020, INSTRUCTION, 0},
    {{"CMPI.L (PC)", 0xffc0, 0x0c80, EA_PC}, FROM_68020, INSTRUCTION, 0},
    {{"TST.B (PC, #)", 0xffc0, 0x4a00, EA_PC_IMM}, FROM_68020, INSTRUCTION, 0}, // no An for a byte
    {{"TST.W (An, PC, #)", 0xffc0, 0x4a40, EA_AN_PC_IMM}, FROM_68020, INSTRUCTION, 0},
    {{"TST.L (An, PC, #)", 0xffc0, 0x4a80, EA_AN_PC_IMM}, FROM_68020, INSTRUCTION, 0},
    // Line 0
    {{"CHK2/CMP2.B", 0xffc0, 0x00c0, EA_CTRL}, FROM_68020, INSTRUCTION, 0}, // PRM 4-72, 4-81
    {{"CHK2/CMP2.W", 0xffc0, 0x02c0, EA_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"CHK2/CMP2.L", 0xffc0, 0x04c0, EA_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"RTM", 0xfff0, 0x06c0, nullptr}, M68020, INSTRUCTION, 0}, // PRM 4-167; not on the 68030 (UM30 12-4) or later
    {{"CALLM", 0xffc0, 0x06c0, EA_CTRL}, M68020, INSTRUCTION, 0}, // PRM 4-58
    {{"CAS.B", 0xffc0, 0x0ac0, EA_MEM_ALT}, FROM_68020, INSTRUCTION, 0}, // PRM 4-62
    {{"CAS.W", 0xffc0, 0x0cc0, EA_MEM_ALT}, FROM_68020, INSTRUCTION, 0},
    {{"CAS.L", 0xffc0, 0x0ec0, EA_MEM_ALT}, FROM_68020, INSTRUCTION, 0},
    {{"CAS2.W", 0xffff, 0x0cfc, nullptr}, FROM_68020, INSTRUCTION, 0}, // PRM 4-65
    {{"CAS2.L", 0xffff, 0x0efc, nullptr}, FROM_68020, INSTRUCTION, 0},
    // Line 4
    {{"CHK.L", 0xf1c0, 0x4100, EA_DATA}, FROM_68020, INSTRUCTION, 0},        // PRM 4-69
    {{"LINK.L", 0xfff8, 0x4808, nullptr}, FROM_68020, INSTRUCTION, 0},       // PRM 4-111
    {{"EXTB.L", 0xfff8, 0x49c0, nullptr}, FROM_68020, INSTRUCTION, 0},       // PRM 4-98
    {{"MULU.L/MULS.L", 0xffc0, 0x4c00, EA_DATA}, FROM_68020, INSTRUCTION, 0}, // PRM 4-136, 4-140
    {{"DIVU.L/DIVS.L", 0xffc0, 0x4c40, EA_DATA}, FROM_68020, INSTRUCTION, 0}, // PRM 4-94, 4-99
    // Line 5: TRAPcc (PRM 4-189)
    {{"TRAPcc.W", 0xf0ff, 0x50fa, nullptr}, FROM_68020, INSTRUCTION, 0},
    {{"TRAPcc.L", 0xf0ff, 0x50fb, nullptr}, FROM_68020, INSTRUCTION, 0},
    {{"TRAPcc", 0xf0ff, 0x50fc, nullptr}, FROM_68020, INSTRUCTION, 0},
    // Line 8: PACK and UNPK, register or -(An) (PRM 4-150, 4-190)
    {{"PACK", 0xf1f0, 0x8140, nullptr}, FROM_68020, INSTRUCTION, 0},
    {{"UNPK", 0xf1f0, 0x8180, nullptr}, FROM_68020, INSTRUCTION, 0},
    // Line E: the bit fields (PRM 4-33 to 4-52)
    {{"BFTST", 0xffc0, 0xe8c0, EA_DN_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"BFEXTU", 0xffc0, 0xe9c0, EA_DN_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"BFCHG", 0xffc0, 0xeac0, EA_DN_CTRL_ALT}, FROM_68020, INSTRUCTION, 0},
    {{"BFEXTS", 0xffc0, 0xebc0, EA_DN_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"BFCLR", 0xffc0, 0xecc0, EA_DN_CTRL_ALT}, FROM_68020, INSTRUCTION, 0},
    {{"BFFFO", 0xffc0, 0xedc0, EA_DN_CTRL}, FROM_68020, INSTRUCTION, 0},
    {{"BFSET", 0xffc0, 0xeec0, EA_DN_CTRL_ALT}, FROM_68020, INSTRUCTION, 0},
    {{"BFINS", 0xffc0, 0xefc0, EA_DN_CTRL_ALT}, FROM_68020, INSTRUCTION, 0},
    // Line F. The 68020: the coprocessor interface for every ID. The 68030: ID 0 is its MMU, never a coprocessor
    // (UM30 1-13, 10-4)
    CP_FORMS("cp", M68020, 0xff),
    CP_FORMS("cp", M68030, 0xfe),
    // The 68030's PMMU instructions (UM30 9.8; PRM 6-32 to 6-34, 6-43 to 6-50, 6-63 to 6-67): PMOVE, PFLUSH, PLOAD and
    // PTEST with a control alterable <ea> (26 words), PFLUSHA and PFLUSH without one ($F000). The second word decides
    // which. So 27 of the 512 words of ID 0 are instructions, and the other 485 are privileged (below)
    {{"PMMU <ea>", 0xffc0, 0xf000, EA_CTRL_ALT}, M68030, INSTRUCTION, 0},
    {{"PFLUSHA, PFLUSH FC,#mask", 0xffff, 0xf000, nullptr}, M68030, INSTRUCTION, 0},
    // Every other word of ID 0 is privileged: a privilege violation in user mode, line F in supervisor mode (UM30 9-64,
    // 9-65)
    {{"ID 0 (no PMMU instruction)", 0xfe00, 0xf000, nullptr}, M68030, PRIVILEGED, 0},
    // The 68040: its FPU with ID 1 (PRM section 5), and no coprocessor interface for the other IDs (UM40 9.1)
    CP_FORMS("F", M68040, 0x02),
    // The 68060: the FP instructions are pending (#190); FSAVE and FRESTORE are privileged already (UM60 8-9)
    CP_KINDS("F", M68060, 0x02, PENDING, INSTRUCTION),
    // CINV and CPUSH with a scope other than 00 (UM40 9-20 gives 00 to line F; UM60 D-12 an "illegal instruction
    // trap", line F by UM60 8-9), PFLUSH and PTEST (PRM 4-26 to 4-27, 6-38 to 6-41, 6-58 to 6-61): privileged
    // instructions. The 68060 has no PTEST, which is line F there (UM60 8-9), but PLPAW and PLPAR (UM60 D-23)
    {{"CINVL", 0xff38, 0xf408, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"CINVP", 0xff38, 0xf410, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"CINVA", 0xff38, 0xf418, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"CPUSHL", 0xff38, 0xf428, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"CPUSHP", 0xff38, 0xf430, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"CPUSHA", 0xff38, 0xf438, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"PFLUSH", 0xffe0, 0xf500, nullptr}, FROM_68040, INSTRUCTION, 0},
    {{"PTESTW", 0xfff8, 0xf548, nullptr}, M68040, INSTRUCTION, 0},
    {{"PTESTR", 0xfff8, 0xf568, nullptr}, M68040, INSTRUCTION, 0},
    {{"PLPAW", 0xfff8, 0xf588, nullptr}, M68060, INSTRUCTION, 0},
    {{"PLPAR", 0xfff8, 0xf5c8, nullptr}, M68060, INSTRUCTION, 0},
    // MOVE16 (PRM 4-128): pending #194 on the 68060
    {{"MOVE16 (xxx).L", 0xffe0, 0xf600, nullptr}, M68040, INSTRUCTION, 0},
    {{"MOVE16 (xxx).L", 0xffe0, 0xf600, nullptr}, M68060, PENDING, 0},
    {{"MOVE16 (Ax)+,(Ay)+", 0xfff8, 0xf620, nullptr}, M68040, INSTRUCTION, 0},
    {{"MOVE16 (Ax)+,(Ay)+", 0xfff8, 0xf620, nullptr}, M68060, PENDING, 0},
    // LPSTOP (UM60 D-19). Its second word is $01C0; with another one it is a line F word
    {{"LPSTOP", 0xffff, 0xf800, nullptr}, M68060, INSTRUCTION, 0},
};

struct Match {
    const char* name; // nullptr: not an instruction
    bool ea;          // whether bits 5-0 are an effective address
    Kind kind;
    bool coprocessor; // a coprocessor form: the same for each ID
    bool ambiguous;   // more than one form fits (an error in the tables)
};

bool eaAllowed(const char* ea, int op) {
    int mode = (op >> 3) & 7, reg = op & 7;
    if (mode == 7 && reg > 4) return false; // undefined
    return ea[mode < 7 ? mode : 7 + reg] == '1';
}

const Form kAmbiguous = {"(two forms)", 0, 0, nullptr};

// The instruction form that matches op on the 68000, or with m68010 on the 68010. nullptr if none; &kAmbiguous if more
// than one (an error in the table)
const Form* findForm(int op, bool m68010 = false) {
    const Form* found = nullptr;
    for (const Form& f : kForms) {
        if ((op & f.mask) != f.value || (f.ea && !eaAllowed(f.ea, op))) continue;
        if (found) return &kAmbiguous;
        found = &f;
    }
    if (!m68010) return found;
    for (const Form& f : kForms68010) {
        if ((op & f.mask) != f.value || (f.ea && !eaAllowed(f.ea, op))) continue;
        if (found) return &kAmbiguous;
        found = &f;
    }
    return found;
}

// What op is on a model (a bit of the enum above). Instructions first; then PENDING, then PRIVILEGED
inline Match findModelForm(int op, unsigned model) { // inline: not every test that includes this uses it
    Match m = {nullptr, false, INSTRUCTION, false, false};
    int count = 0;
    const Form* base = findForm(op, model != M68000);
    if (base == &kAmbiguous) m.ambiguous = true;
    if (base) {
        m.name = base->name;
        m.ea = base->ea != nullptr;
        count++;
    }
    const ModelForm* other = nullptr;
    for (const ModelForm& f : kLaterForms) {
        if (!(f.models & model) || (op & f.form.mask) != f.form.value || (f.form.ea && !eaAllowed(f.form.ea, op)))
            continue;
        if (f.cpIds && !(f.cpIds >> ((op >> 9) & 7) & 1)) continue;
        if (f.kind != INSTRUCTION) {
            if (!other || f.kind < other->kind) other = &f;
            continue;
        }
        if (++count > 1) m.ambiguous = true;
        m.name = f.form.name;
        m.ea = f.form.ea != nullptr;
        m.coprocessor = f.cpIds != 0 && model != M68040;
    }
    if (!count && other) {
        m.name = other->form.name;
        m.ea = other->form.ea != nullptr;
        m.kind = other->kind;
    }
    return m;
}

} // namespace
