// The 4,096 line F operation words of the MC68020: which coprocessor instruction each one is, and with which access to
// the coprocessor it begins.
//
// Written from the MC68020/MC68EC020 User's Manual (UM), 7.2, 7.5.2.2 and Figures 7-6 to 7-17, and the addressing mode
// tables of cpScc, cpSAVE and cpRESTORE in the M68000 Family Programmer's Reference Manual (PRM 4-88, 6-6, 6-7).
// Independent of the core's decoder.
#pragma once

#include <stdint.h>

namespace coprocessor {

// The coprocessor interface registers, by address bits 4-0 (UM Figure 7-5)
enum Register : uint32_t {
    kResponse = 0x00,
    kControl = 0x02,
    kSave = 0x04,
    kRestore = 0x06,
    kOperationWord = 0x08,
    kCommand = 0x0a,
    kCondition = 0x0e,
    kOperand = 0x10,
    kSelect = 0x14,
    kInstructionAddress = 0x18,
    kOperandAddress = 0x1c
};

enum Kind { kGeneral, kSet, kDecrement, kTrap, kBranchWord, kBranchLong, kSaveState, kRestoreState, kLineF };

// What the first access transfers
enum First {
    kNothing,         // no access: line F
    kSecondWord,      // writes the word after the operation word
    kOperationItself, // writes the operation word
    kReadsFormat,     // reads the format word
    kWritesFormat     // writes the format word that it has read from memory at the effective address
};

struct Form {
    Kind kind;
    const char* name;
    uint16_t mask, value; // of bits 8-0
    // The addressing modes, from the left (nullptr: bits 5-0 are not checked):
    //   Dn, An, (An), (An)+, -(An), (d16,An), (d8,An,Xn), (xxx).W, (xxx).L, (d16,PC), (d8,PC,Xn), #<data>
    const char* modes;
    First first;
    Register reg;
    bool privileged;
};

// The first line that fits counts. The ID of the coprocessor is in bits 11-9.
const Form kForms[] = {
    // If the coprocessor never asks for the effective address, bits 5-0 have no meaning (UM 7.2.1.1), so all are valid
    {kGeneral, "cpGEN", 0x1c0, 0x000, nullptr, kSecondWord, kCommand, false},
    {kDecrement, "cpDBcc", 0x1f8, 0x048, nullptr, kSecondWord, kCondition, false},
    {kTrap, "cpTRAPcc.W", 0x1ff, 0x07a, nullptr, kSecondWord, kCondition, false}, // UM Table 7-1
    {kTrap, "cpTRAPcc.L", 0x1ff, 0x07b, nullptr, kSecondWord, kCondition, false},
    {kTrap, "cpTRAPcc", 0x1ff, 0x07c, nullptr, kSecondWord, kCondition, false},
    {kSet, "cpScc", 0x1c0, 0x040, "1-1111111---", kSecondWord, kCondition, false}, // data alterable
    {kBranchWord, "cpBcc.W", 0x1c0, 0x080, nullptr, kOperationItself, kCondition, false},
    {kBranchLong, "cpBcc.L", 0x1c0, 0x0c0, nullptr, kOperationItself, kCondition, false},
    {kSaveState, "cpSAVE", 0x1c0, 0x100, "--1-11111---", kReadsFormat, kSave, true}, // control alterable and -(An)
    // Control and (An)+. The manuals do not agree about #<data>: PRM 6-6 says "only postincrement or control", but its
    // table lists the mode; UM 7-24 says "all memory addressing modes except the predecrement". Not valid here, as for
    // FRESTORE (PRM 6-13), and because an immediate operand is no place for a state frame.
    {kRestoreState, "cpRESTORE", 0x1c0, 0x140, "--11-111111-", kWritesFormat, kRestore, true},
};

const Form kInvalid = {kLineF, "line F", 0, 0, nullptr, kNothing, kResponse, false};

inline const Form& form(uint16_t word) {
    const int mode = word >> 3 & 7, reg = word & 7;
    const int column = mode < 7 ? mode : 7 + reg; // 12 and more: no addressing mode
    for (const Form& f : kForms) {
        if ((word & f.mask) != f.value) continue;
        if (!f.modes || (column < 12 && f.modes[column] == '1')) return f;
    }
    return kInvalid;
}

// The address in CPU space (UM Figures 7-3 and 7-4)
inline uint32_t address(uint16_t word, uint32_t reg) { return 0x20000u | (uint32_t)(word >> 9 & 7) << 13 | reg; }

} // namespace coprocessor
