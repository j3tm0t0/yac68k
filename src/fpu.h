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

// Exception vectors (UM Table 7-6)
enum Vector {
    kNoException = 0,
    kVectorLineF = 11,
    kVectorBsun = 48,
    kVectorInexact = 49,
    kVectorDivideByZero = 50,
    kVectorUnderflow = 51,
    kVectorOperandError = 52,
    kVectorOverflow = 53,
    kVectorSignalingNan = 54
};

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
    // Changes when fields are added or their meaning changes, from the first release with the FPU on
    static constexpr uint32_t VERSION = 1;
    uint32_t version;                      // saveState() writes VERSION; loadState() rejects other values
    Extended fp[8];
    uint32_t fpcr, fpsr, fpiar;
    Extended exceptional; // see Fpu::exceptionalOperand()
    uint8_t pending;      // 1: an exception was not reported yet
    uint8_t used;         // 1: an instruction was executed since the reset
};

class Fpu {
public:
    Fpu() { reset(); }

    // The hardware reset
    void reset();

    Command decode(uint16_t word) const;

    // Executes a command, except FMOVEM of FP registers. Returns the vector of an exception to take now, or 0.
    // address: of the instruction, used if passAddress is set. dn: the data register that decode() asked for.
    // data: the operand, up to three long words. The first byte in memory is the most significant byte of data[0], so
    // an operand of one or two bytes is in the upper part (UM Figure 7-4). Written for kOperandOut (all
    // three, zero where the operand has nothing) and kControlOut. Not used for kNoTransfer and kIllegal.
    //
    // Exceptions that are enabled in FPCR: for a result in an FP register the exception stays pending, and the next
    // execute() or condition() returns it instead of doing anything; only moves of control registers and FMOVEM ignore
    // it. For kOperandOut execute() returns the exception at once, and data has to be stored all the same.
    int execute(const Command& c, uint32_t address, uint32_t dn, uint32_t data[3]);

    // FBcc, FScc, FDBcc, FTRAPcc, FNOP: whether the condition is true (predicate: bits 5-0 of the word). Returns the
    // vector of an exception to take instead, or 0.
    int condition(uint16_t predicate, uint32_t address, bool& result);

    // The pending exception, or 0. A caller can ask before it reads an operand. After taking the exception it has to
    // acknowledge it (UM 7.2.2). EXC in FPSR and ENABLE in FPCR decide which one it is at the time of the report, so
    // that software can change it in between (UM 6-33).
    int pendingException() const { return pending_ ? enabledException() : kNoException; }
    void acknowledgeException() { pending_ = false; }

    // What the last instruction with an exception in EXC leaves for the handler: the source operand in extended
    // precision, or after an overflow or underflow Context::exceptional
    Extended exceptionalOperand() const { return exceptional_; }

    // FMOVEM of FP registers. dn: the data register that decode() asked for. Returns the number of registers and
    // their numbers in the order of the transfer: ascending addresses, but descending ones for -(An).
    int registerList(const Command& c, uint32_t dn, uint8_t list[8]);
    void readRegister(int n, uint32_t data[3]) const;
    void writeRegister(int n, const uint32_t data[3]);

    // For a CPU or a device that has its own way to FPSR and FPIAR, outside of any command
    uint32_t status() const { return fpsr_; }
    static bool isStatus(uint32_t value); // only bits that FPSR has
    void setStatus(uint32_t fpsr) { fpsr_ = fpsr; } // a value for which isStatus() is true
    uint32_t instructionAddress() const { return fpiar_; }
    void setInstructionAddress(uint32_t address) { fpiar_ = address; }
    bool used() const { return used_; } // an instruction was executed since the reset

    // The MC68882: a reported exception stays pending until FSAVE
    void keepException() { pending_ = true; }
    // FRESTORE of a frame that is not null: the exceptional operand, and whether an exception is pending
    void restore(const uint32_t exceptional[3], bool pending);

    void saveState(FpuState& s) const;
    // Returns false and changes nothing if the version or a value is not valid
    bool loadState(const FpuState& s);

private:
    Extended fp_[8];
    uint32_t fpcr_, fpsr_, fpiar_;
    Extended exceptional_;
    bool pending_, used_;

    void moveControl(const Command& c, uint32_t* data);
    int raise(uint8_t exc);
    int enabledException() const;
    void keepExceptional(const Context& c, Extended source);
    Extended load(Context& c, int format, const uint32_t data[3]) const;
    void operate(Context& c, int operation, int n, Extended src);
    void store(Context& c, uint16_t word, uint32_t dn, uint32_t data[3]) const;
};

} // namespace fpu
} // namespace m68k
