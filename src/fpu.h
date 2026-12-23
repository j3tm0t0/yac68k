// yac68k: the MC68881 as a unit without a CPU (internal, not part of the 68000 build)
//
// Fpu has the registers and executes command words, the second word of an FPU instruction. It reads no memory and no
// CPU register: decode() says what a command needs, the caller gets it, and execute() does the whole operation. The
// FPU has no state between the two, so a caller that cannot finish reading an operand (a bus error) has changed
// nothing and can start again. Written from the MC68881/MC68882 User's Manual (UM).
//
// Internal until the FPU is connected to a CPU. What may still change until then:
// - the names, the namespace, and which part of this file becomes public
// - FpuState: FSAVE needs more of the internal state, such as the exceptional operand
// - execute() and decode(): the timing, and with it the concurrency of the MC68882
#pragma once
#include <stdint.h>

#include "fpu_arith.h"

namespace m68k {
namespace fpu {

enum Transfer : uint8_t {
    kNoTransfer,
    kOperandIn,    // to the FPU
    kOperandOut,   // from the FPU
    kControlIn,    // one or more of FPCR, FPSR and FPIAR, in this order
    kControlOut,
    kRegistersIn,  // FMOVEM of FP registers: registerList(), then writeRegister() or readRegister() for each
    kRegistersOut,
    kIllegal       // line F exception
};

// Classes of addressing modes, with the codes of the response primitives (UM Table 7-4)
enum EaClass : uint8_t {
    kEaControlAlterable = 0,
    kEaDataAlterable = 1,
    kEaMemoryAlterable = 2,
    kEaAlterable = 3,
    kEaControl = 4,
    kEaData = 5,
    kEaMemory = 6,
    kEaAny = 7
};

const uint8_t kNoRegister = 0xff;

// What a command word needs from the caller
struct Command {
    uint16_t word;
    Transfer transfer;
    uint8_t length;       // bytes of the operand or of all control registers; 12 for each FP register; else 0
    EaClass ea;           // allowed addressing modes; for kRegistersIn also (An)+, for kRegistersOut also -(An)
    uint8_t dataRegister; // number of the Dn with the k-factor or the register list, or kNoRegister
    bool passAddress;     // the FPU wants the address of the instruction for FPIAR
};

// The state for saveState() and loadState(). The layout in a file is up to the user.
struct FpuState {
    static constexpr uint32_t VERSION = 1; // changes when fields are added or their meaning changes
    uint32_t version;                      // saveState() writes VERSION; loadState() rejects other values
    Extended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    bool used; // an instruction was executed since the reset
};

class Fpu {
public:
    Fpu() { reset(); }

    // The hardware reset
    void reset();

    Command decode(uint16_t word) const;

    // Executes a command, except FMOVEM of FP registers. So far only moves of control registers: the arithmetic is not
    // connected yet, and its commands do nothing.
    // data: the operand, up to three long words. The first byte in memory is the most significant byte of data[0], so
    // an operand of one or two bytes is in the upper part (UM Figure 7-4). Written for kOperandOut and kControlOut:
    // as many long words as the operand has, with zeros after a short one.
    void execute(const Command& c, uint32_t data[3]);

    // FMOVEM of FP registers. dn: the data register that decode() asked for. Returns the number of registers and
    // their numbers in the order of the transfer: ascending addresses, but descending ones for -(An).
    int registerList(const Command& c, uint32_t dn, uint8_t list[8]);
    void readRegister(int n, uint32_t data[3]) const;
    void writeRegister(int n, const uint32_t data[3]);

    void saveState(FpuState& s) const;
    // Returns false and changes nothing if the version or a value is not valid
    bool loadState(const FpuState& s);

private:
    Extended fp_[8];
    uint32_t fpcr_, fpsr_, fpiar_;
    bool used_;
};

} // namespace fpu
} // namespace m68k
