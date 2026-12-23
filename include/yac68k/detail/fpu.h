// yac68k: the MC68881 as a unit without a CPU (internal)
//
// Fpu has the registers and executes command words, the second word of an FPU instruction. It reads no memory and no
// CPU register: decode() says what a command needs, the caller gets it, and execute() does the whole operation. The
// FPU has no state between the two, so a caller that cannot finish reading an operand (a bus error) has changed
// nothing and can start again. Written from the MC68881/MC68882 User's Manual (UM).
//
// Internal, as everything in yac68k/detail: include yac68k/mc68881.h instead. This may change in any version:
// - the names and the namespace
// - execute() and decode(): the timing, and with it the concurrency of the MC68882
#pragma once
#include <stdint.h>

#include "../fpu_state.h"

namespace m68k {
namespace fpu {

typedef FpuExtended Extended;
using m68k::FpuState;

// RND and PREC as encoded in FPCR. Precision 3 is undefined on the chip and rounds as extended here.
enum Rounding { kToNearest = 0, kToZero = 1, kToMinusInfinity = 2, kToPlusInfinity = 3 };
enum Precision { kExtended = 0, kSingle = 1, kDouble = 2 };

// The FPSR exception status byte (EXC)
enum : uint8_t {
    kBsun = 0x80,
    kSnan = 0x40,
    kOperr = 0x20,
    kOvfl = 0x10,
    kUnfl = 0x08,
    kDz = 0x04,
    kInex2 = 0x02,
    kInex1 = 0x01
};

// The FPSR condition codes, shifted down to bits 3-0
enum : uint8_t { kCcN = 8, kCcZ = 4, kCcI = 2, kCcNan = 1 };

// The exact result of an operation before it was made to fit: m * 2^(exp - $3FFF - 127), with m = hi:lo, bit 63 of hi
// set, and any lost bits collected in bit 0 of lo. bits: the length of the mantissa to which it is rounded.
struct Intermediate {
    bool sign;
    int exp;
    uint64_t hi, lo;
    int bits;
};

struct Context {
    Rounding rounding;
    Precision precision; // of results in FP registers; stores to memory round to the format of the destination
    uint8_t exc;         // exceptions are ORed into this
    // Written only with OVFL and UNFL: the result before it was made to fit (UM 6-10, 6-13), for the handler of the
    // exception. For an FP register it is rounded to extended precision, and the bias of the exponent is $3FFF - $6000
    // after an overflow and $3FFF + $6000 after an underflow, in 15 bits; the exponent is 0 if the unbiased one is above
    // $A000 or below -$9FFE. For memory it is rounded to the precision of the destination, with the normal bias.
    Extended exceptional;
    bool roundOverflow;    // set if rounding carried into the next exponent; only for the execution time
    // If not null: written by each operation that ends with rounding, so always with OVFL, UNFL or INEX2
    Intermediate* intermediate;

    Context(Rounding r, Precision p, uint8_t e)
        : rounding(r), precision(p), exc(e), exceptional(), roundOverflow(false), intermediate(nullptr) {}
};

enum Transfer : uint8_t {
    kNoTransfer,
    kOperandIn,    // to the FPU
    kOperandOut,   // from the FPU
    kControlIn,    // one or more of FPCR, FPSR and FPIAR, in this order
    kControlOut,
    kRegistersIn,  // FMOVEM of FP registers: registerList(), then writeRegister() or readRegister() for each
    kRegistersOut,
    kIllegal,      // line F exception
    kUnimplemented // only the MC68040: length and ea are of the source operand; length 0 if it is not in memory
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

// The registers, and what the FPUs do alike with them
class FpuRegisters {
public:
    // FMOVEM of FP registers. dn: the data register that decode() asked for. Returns the number of registers and
    // their numbers in the order of the transfer: ascending addresses, but descending ones for -(An).
    int registerList(const Command& c, uint32_t dn, uint8_t list[8]);
    void readRegister(int n, uint32_t data[3]) const;
    void writeRegister(int n, const uint32_t data[3]);

    // For a CPU or a device that has its own way to FPSR and FPIAR, outside of any command
    uint32_t control() const { return fpcr_; }
    uint32_t status() const { return fpsr_; }
    static bool isStatus(uint32_t value); // only bits that FPSR has
    void setStatus(uint32_t fpsr) { fpsr_ = fpsr; } // a value for which isStatus() is true
    uint32_t instructionAddress() const { return fpiar_; }
    void setInstructionAddress(uint32_t address) { fpiar_ = address; }
    bool used() const { return used_; } // an instruction was executed since the reset

protected:
    Extended fp_[8];
    uint32_t fpcr_, fpsr_, fpiar_;
    bool used_;

    void resetRegisters();
    static bool isControl(uint32_t value); // only bits that FPCR has
    // The command words that are the same everywhere, by c.word: FMOVE to memory, control registers and FMOVEM. Sets
    // the other fields as needed, and kIllegal for the undefined opclass 1
    static void decodeMove(Command& c);
    void moveControl(const Command& c, uint32_t* data);
    // Sets EXC to exc and collects it in AEXC
    void setExceptions(uint8_t exc);
    // The exception with the highest priority (UM 6-18, 6-19), or 0
    static int vectorOf(uint8_t exc);
    // Evaluates a condition. Sets BSUN if it applies, and returns whether it does
    bool evaluate(uint16_t predicate, bool& result);
};

class Fpu : public FpuRegisters {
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

    // How long the FPU itself is busy with the last command given to execute(), in clocks of the MC68881: conversion,
    // calculation and rounding, without any transfer (UM 8.5.2). 0 if execute() reported an exception of an earlier
    // command or did no arithmetic. Not part of the saved state: read it right after execute().
    uint32_t clocks() const { return clocks_; }
    // The same for the arithmetic unit of an MC68882
    uint32_t arithmeticUnitClocks() const { return arithmeticUnitClocks_; }
    // Whether the MC68882 can do the last command, an FMOVE to an FP register, without its arithmetic unit
    // (UM Table 5-5)
    bool isPlainMove() const { return plainMove_; }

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

    // FRESTORE of a frame that is not null: the exceptional operand, and whether an exception is pending
    void restore(const uint32_t exceptional[3], bool pending);

    void saveState(FpuState& s) const;
    // Returns false and changes nothing if the version or a value is not valid
    bool loadState(const FpuState& s);

private:
    Extended exceptional_;
    bool pending_;
    uint32_t clocks_, arithmeticUnitClocks_;
    bool plainMove_;

    int raise(uint8_t exc);
    int enabledException() const;
    void keepExceptional(const Context& c, Extended source);
    Extended load(Context& c, int format, const uint32_t data[3]) const;
    void operate(Context& c, int operation, int n, Extended src, int format, const uint32_t data[3]);
    void store(Context& c, uint16_t word, uint32_t dn, uint32_t data[3]) const;
};

} // namespace fpu
} // namespace m68k
