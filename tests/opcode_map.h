// The 68000 instructions, and those that the 68010 and the 68020 add. Each instruction form has its opcode bits and the
// addressing modes it allows.
//
// Written from the instruction formats in section 8.2 and the addressing mode tables of each instruction in chapter 4
// (those that apply to the 68000) of the M68000 Family Programmer's Reference Manual (M68000PM/AD). Kept independent
// of the core's decoder.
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
// From the 68020 on. The new modes, with a base displacement or a memory indirection, are other extension words of
// (d8,An,Xn) and (d8,PC,Xn), not other opcodes
#define EA_FIELD "1-1--111111-"      // Dn and control
#define EA_FIELD_ALT "1-1--1111---"  // Dn and control alterable
#define EA_CTRL_ALT_PRE "--1-11111---" // control alterable and -(An): cpSAVE
#define EA_AN "-1----------"
#define EA_PC "---------11-"
#define EA_PC_IMM "---------111"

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

// The forms that the 68020 adds, without those of line F. Which instructions it has: PRM Table A-1; their opcodes and
// addressing modes: the instruction pages. Instructions with the same opcode, told apart by the extension word, are
// one form. An instruction of kForms that allows more addressing modes on the 68020 has a second line here with those.
// Bcc.L, BRA.L and BSR.L are no new opcodes: the displacement $FF is one of the 68000's too
const Form kForms68020[] = {
    {"CMP2/CHK2.B", 0xffc0, 0x00c0, EA_CTRL}, // PRM 4-72, 4-83
    {"CMP2/CHK2.W", 0xffc0, 0x02c0, EA_CTRL},
    {"CMP2/CHK2.L", 0xffc0, 0x04c0, EA_CTRL},
    {"RTM", 0xfff0, 0x06c0, nullptr}, // PRM 4-167: Dn or An
    {"CALLM", 0xffc0, 0x06c0, EA_CTRL}, // PRM 4-64
    {"CAS.B", 0xffc0, 0x0ac0, EA_MEM_ALT}, // PRM 4-67
    {"CAS.W", 0xffc0, 0x0cc0, EA_MEM_ALT},
    {"CAS.L", 0xffc0, 0x0ec0, EA_MEM_ALT},
    {"CAS2.W", 0xffff, 0x0cfc, nullptr}, // PRM 4-68
    {"CAS2.L", 0xffff, 0x0efc, nullptr},
    {"CMPI.B", 0xffc0, 0x0c00, EA_PC}, // PRM 4-80
    {"CMPI.W", 0xffc0, 0x0c40, EA_PC},
    {"CMPI.L", 0xffc0, 0x0c80, EA_PC},
    {"CHK.L", 0xf1c0, 0x4100, EA_DATA}, // PRM 4-69, 4-70
    {"LINK.L", 0xfff8, 0x4808, nullptr}, // PRM 4-111
    {"EXTB.L", 0xfff8, 0x49c0, nullptr}, // PRM 4-106
    {"TST.B", 0xffc0, 0x4a00, EA_PC_IMM}, // PRM 4-193: An only for word and long
    {"TST.W", 0xffc0, 0x4a40, EA_PC_IMM},
    {"TST.L", 0xffc0, 0x4a80, EA_PC_IMM},
    {"TST.W An", 0xffc0, 0x4a40, EA_AN},
    {"TST.L An", 0xffc0, 0x4a80, EA_AN},
    {"MULU.L/MULS.L", 0xffc0, 0x4c00, EA_DATA}, // PRM 4-137, 4-140
    // PRM 4-94, 4-98. The text for DIVS says "data alterable", but the table has the PC relative modes and #<data>
    {"DIVU.L/DIVS.L", 0xffc0, 0x4c40, EA_DATA}, // and DIVUL.L, DIVSL.L
    {"TRAPcc.W", 0xf0ff, 0x50fa, nullptr}, // PRM 4-190
    {"TRAPcc.L", 0xf0ff, 0x50fb, nullptr},
    {"TRAPcc", 0xf0ff, 0x50fc, nullptr},
    {"PACK", 0xf1f0, 0x8140, nullptr}, // PRM 4-157
    {"UNPK", 0xf1f0, 0x8180, nullptr}, // PRM 4-196
    {"BFTST", 0xffc0, 0xe8c0, EA_FIELD}, // PRM 4-51, 4-52
    {"BFEXTU", 0xffc0, 0xe9c0, EA_FIELD}, // PRM 4-40, 4-41
    {"BFCHG", 0xffc0, 0xeac0, EA_FIELD_ALT}, // PRM 4-33, 4-34
    {"BFEXTS", 0xffc0, 0xebc0, EA_FIELD}, // PRM 4-37, 4-38
    {"BFCLR", 0xffc0, 0xecc0, EA_FIELD_ALT}, // PRM 4-35, 4-36
    {"BFFFO", 0xffc0, 0xedc0, EA_FIELD}, // PRM 4-43, 4-44
    {"BFSET", 0xffc0, 0xeec0, EA_FIELD_ALT}, // PRM 4-49, 4-50
    {"BFINS", 0xffc0, 0xefc0, EA_FIELD_ALT}, // PRM 4-46, 4-47
};

// The coprocessor instructions of the 68020, for any of the 8 coprocessor IDs in bits 11-9. (ID 0 is not one of the
// 68020's own: only the MC68030 takes the line F exception for it, or has its MMU there.) Without a coprocessor that
// answers, each of them takes the line F exception too, but after a bus cycle in CPU space
const Form kFormsCoprocessor[] = {
    // PRM 4-86: which modes are allowed depends on the operation, and the main processor does not know it
    {"cpGEN", 0xf1c0, 0xf000, nullptr},
    {"cpDBcc", 0xf1f8, 0xf048, nullptr}, // PRM 4-85
    {"cpTRAPcc.W", 0xf1ff, 0xf07a, nullptr}, // PRM 4-89
    {"cpTRAPcc.L", 0xf1ff, 0xf07b, nullptr},
    {"cpTRAPcc", 0xf1ff, 0xf07c, nullptr},
    {"cpScc", 0xf1c0, 0xf040, EA_DATA_ALT}, // PRM 4-87, 4-88
    {"cpBcc.W", 0xf1c0, 0xf080, nullptr}, // PRM 4-84: bits 5-0 are the condition
    {"cpBcc.L", 0xf1c0, 0xf0c0, nullptr},
    {"cpSAVE", 0xf1c0, 0xf100, EA_CTRL_ALT_PRE}, // PRM 6-7, 6-8
    // PRM 6-6. Its table lists #<data>, against its text ("only postincrement or control"): not an instruction here, as
    // in m68020/coprocessor_opcodes.h
    {"cpRESTORE", 0xf1c0, 0xf140, EA_TO_REG},
};

// The number of opcodes in each table (without ILLEGAL, 4AFC). kForms: 45,815
//   The 68010's: MOVE from CCR 50, RTD 1, MOVEC 2, MOVES 3 x 42, BKPT 8
//   The 68020's: CMP2/CHK2 3 x 28, RTM 16, CALLM 28, CAS 3 x 42, CAS2 2, CMPI 3 x 2, CHK.L 8 x 53, LINK.L 8, EXTB.L 8,
//   TST 3 x 3 + 2 x 8, MULx.L 53, DIVx.L 53, TRAPcc 3 x 16, PACK 128, UNPK 128, bit fields 4 x 36 + 4 x 34
//   Coprocessor, for each ID: cpGEN 64, cpDBcc 8, cpTRAPcc 3, cpScc 50, cpBcc 2 x 64, cpSAVE 34, cpRESTORE 36
const int kCount68000 = 45815;
const int kCount68010 = 50 + 1 + 2 + 3 * 42 + 8;
const int kCount68020 = 3 * 28 + 16 + 28 + 3 * 42 + 2 + 3 * 2 + 8 * 53 + 8 + 8 + 3 * 3 + 2 * 8 + 53 + 53 + 3 * 16 +
                        128 + 128 + 4 * 36 + 4 * 34;
const int kCountCoprocessor = 8 * (64 + 8 + 3 + 50 + 2 * 64 + 34 + 36);

bool eaAllowed(const char* ea, int op) {
    int mode = (op >> 3) & 7, reg = op & 7;
    if (mode == 7 && reg > 4) return false; // undefined
    return ea[mode < 7 ? mode : 7 + reg] == '1';
}

const Form kAmbiguous = {"(two forms)", 0, 0, nullptr};

// The form of the table that matches op, found if none does; &kAmbiguous if there is another one
template <int N> const Form* findIn(const Form (&forms)[N], int op, const Form* found) {
    for (const Form& f : forms) {
        if ((op & f.mask) != f.value || (f.ea && !eaAllowed(f.ea, op))) continue;
        if (found) return &kAmbiguous;
        found = &f;
    }
    return found;
}

// The instruction form that matches op on the 68000 (model 0), 68010 (1) or 68020 (2: line F, the coprocessor
// instructions, included). nullptr if none; &kAmbiguous if more than one (an error in the tables)
const Form* findForm(int op, int model = 0) {
    const Form* found = findIn(kForms, op, nullptr);
    if (model >= 1) found = findIn(kForms68010, op, found);
    if (model >= 2) found = findIn(kFormsCoprocessor, op, findIn(kForms68020, op, found));
    return found;
}

} // namespace
