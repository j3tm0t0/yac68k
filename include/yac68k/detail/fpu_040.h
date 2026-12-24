// yac68k: the FPU on the chip of the MC68040, as a unit without a CPU (internal)
//
// The same registers and results as Fpu (the MC68881), but only a small part of the operations. For the rest, and for
// results that are too large or too small, it traps, and software finishes the instruction with what FSAVE stores.
// Written from the M68040 User's Manual (68040UM), section 9.
//
// How a CPU executes one instruction:
//
//   const Command c = fpu.decode(word);
//   c.transfer == kIllegal: line F exception, frame $0. No FP instruction, so nothing else happens
//   v = fpu.pendingException(): if not 0, take it before the instruction: frame $0, PC of this instruction
//   read the operand (c.length bytes), if transfer is kOperandIn, kControlIn or kUnimplemented
//   v = fpu.execute(c, address, data);
//   store data, if transfer is kControlOut, or kOperandOut and fpu.storesData()
//   the store fails: fpu.undoStore(), and the instruction starts again later
//   v not 0: take it after the instruction, PC of the next one: frame $3, or $2 for kUnimplemented
//
// FMOVEM of FP registers: pendingException(), then registerList() with readRegister() or writeRegister(). An access
// fails: fpu.undoStore(), which does not take back a writeRegister().
// Conditional instructions: pendingException(), then condition(); undoStore() if FScc cannot store the result.
// FSAVE and FRESTORE never ask for the exception:
//
//   FSAVE: n = fpu.saveFrame(frame); write n long words; frameSaved(). Nothing has changed if a write fails
//   FRESTORE: read a long word; n = Fpu040::frameLength(its upper word); 0: format error (vector 14)
//             read the other n - 1 long words; restoreFrame(frame). Nothing has changed if a read fails
//
// Internal, as everything in yac68k/detail: it may change in any version.
#pragma once
#include "fpu.h"

namespace m68k {
namespace fpu {

// Data types of operands as in the state frame (68040UM 9-43)
enum OperandTag : uint8_t {
    kTagNormalized = 0,
    kTagZero = 1,
    kTagInfinity = 2,
    kTagNan = 3,
    kTagDenormalized = 4,     // extended precision, denormalized or unnormalized
    kTagShortDenormalized = 5 // single or double precision, denormalized
};

// What the FPU keeps of an instruction that trapped: the fields of the UNIMP and BUSY state frames (68040UM 9-40 to
// 9-47), with their names. Where Table 9-16 does not mention a field for an exception, ETEMP, FPTEMP and the tags have
// the operands, and the others 0. A signaling NAN is stored as it was. The rounded integer that the table has in WBTEMP
// after OPERR of FMOVE to memory is left out, because the UNIMP frame has no WBTEMP.
struct TrapState {
    uint16_t cmdreg1b;    // the command word, FSQRT with $05 instead of $04
    uint16_t cmdreg3b;    // bits 10-0, with the bits of the operation in another order
    uint8_t stag, dtag;   // OperandTag of the source and of the destination operand
    bool e1, e3, t;       // e3: OVFL, UNFL or INEX2 of an operation that ends in WBTEMP. t: post-instruction
    Extended etemp;       // the source operand, not normalized. Packed: mant has the lower 64 bits
    Extended fptemp;      // the destination operand or an intermediate result. Packed: mant has the upper 32 bits
    Extended wbtemp;      // for e3: the intermediate result, with the lower 15 bits of the exponent
    bool wbte15;          // bit 15 of that exponent
    bool wbtm66;          // overflow of the mantissa; never set here
    bool guard, round, sticky; // WBTM1, WBTM0 and SBIT
    uint32_t fpiarcu;     // the address of the instruction. Only in the BUSY frame, as wbtemp
    uint8_t cuSavepc;     // 7 bits without a described meaning: 0, or from FRESTORE. Only in the BUSY frame
};

enum FrameKind : uint8_t { kFrameNull, kFrameIdle, kFrameUnimplemented, kFrameBusy };

class Fpu040 : public FpuRegisters {
public:
    Fpu040() { reset(); }

    // The hardware reset, and FRESTORE of a null frame
    void reset();

    // kUnimplemented for instructions of the MC68881 that the chip leaves to software. passAddress is always false:
    // execute() takes the address anyway. dataRegister is as for Fpu; only registerList() needs its value here,
    // because the software reads the k-factor of FMOVE.P.
    Command decode(uint16_t word) const;

    // The vector of the exception to take before the next FP instruction other than FSAVE and FRESTORE, or 0. It stays
    // until FSAVE, because every other FP instruction reports it again (68040UM 9-39).
    int pendingException() const { return pending_; }
    // The same if it is a post-instruction exception (T is set), otherwise 0: RTE from a frame $3 takes it at once
    // (68040UM 8-23)
    int pendingPostInstruction() const { return trap_ != kFrameNull && state_.t ? pending_ : 0; }

    // Executes a command, except FMOVEM of FP registers. Call it only if pendingException() is 0; otherwise it changes
    // nothing and returns that vector. address: of the instruction. data: as for Fpu::execute().
    // Returns the vector of the exception that this instruction causes at once, or 0:
    // - kUnimplemented: 11 always
    // - kOperandOut: also for exceptions that are not enabled, if the result is not that of an MC68881
    // For a result in an FP register it returns 0, and the exception is pending.
    // If nothing is pending, kIllegal returns 11, and kRegistersIn and kRegistersOut return 0; all change nothing.
    // What an earlier instruction left for FSAVE is gone afterwards, except after kControlOut and those three.
    int execute(const Command& c, uint32_t address, uint32_t data[3]);

    // After execute() of kOperandIn or kNoTransfer: the clocks that the FPU takes for it (68040UM 10.7.3), its three
    // stages one after the other, rounded up
    int clocks(const Command& c) const;

    // After execute() of kOperandOut: whether data is to be stored. False for vector 55, and for SNAN and OPERR with
    // an integer.
    bool storesData() const { return storesData_; }
    // After execute() of kOperandOut or kControlOut, registerList(), or condition() that returned 0, if an access
    // failed and the instruction will start again: FPSR, FPIAR, used(), the exceptions and the frame are as before it.
    // So FSAVE in the handler of the failed access still writes a null frame if this was the first instruction
    void undoStore();
    int registerList(const Command& c, uint32_t dn, uint8_t list[8]);

    // FBcc, FScc, FDBcc, FTRAPcc, FNOP: as Fpu::condition(). BSUN does not change FPIAR. Call it only if
    // pendingException() is 0; otherwise it changes nothing and returns that vector.
    int condition(uint16_t predicate, bool& result);

    // Writes FPCR, FPSR and FPIAR from outside of any instruction, as a debugger does, with the rule of kControlIn: a
    // frame that nobody saved is dropped if nothing is pending. A pending exception stays, with its vector. Returns
    // false and changes nothing if a value has bits that the register does not have.
    bool setControlRegisters(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar);
    void setStatus(uint32_t) = delete; // it would not follow that rule
    // For M68040Fpu::loadState(), without that rule
    static bool validControlRegisters(uint32_t fpcr, uint32_t fpsr) { return isControl(fpcr) && isStatus(fpsr); }
    void loadRegisters(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
        fpcr_ = fpcr;
        fpsr_ = fpsr;
        fpiar_ = fpiar;
    }

    // For FSAVE: which frame to write, and its fields for kFrameUnimplemented and kFrameBusy
    FrameKind frameKind() const { return trap_ != kFrameNull ? trap_ : used_ ? kFrameIdle : kFrameNull; }
    const TrapState& trapState() const { return state_; }

    static const int kLongestFrame = 25; // long words
    // The frame for FSAVE, frame[0] with the format word in its upper half at the lowest address. Returns its length in
    // long words: 1 (NULL and IDLE), 13 (UNIMP) or 25 (BUSY). Reserved fields are 0
    int saveFrame(uint32_t frame[kLongestFrame]) const;
    // FSAVE has written the frame: nothing is pending any more. Not before the last write, which can fail
    void frameSaved();

    // The length in long words of the frame with this format word, or 0 if the MC68040 does not have it
    static int frameLength(uint16_t format);
    // FRESTORE of a frame for which frameLength() is not 0. NULL: reset(). The others do not change the registers.
    // Exceptions of the frame (E1, E3) are pending again: vector 55 if a BUSY frame without E3 has an unsupported
    // operand, otherwise the vector that FPSR and FPCR give now. That can be none, although E1 or E3 is set. The other
    // fields come back with the next saveFrame(), unless an instruction is executed before.
    void restoreFrame(const uint32_t frame[kLongestFrame]);

    // For M68040Fpu::loadState(): a frame of saveFrame(), with used() and pendingException() as they were then. The
    // registers stay. Returns false and changes nothing if they do not fit together
    bool resume(const uint32_t frame[kLongestFrame], bool used, int pending);

private:
    TrapState state_;
    FrameKind trap_; // kFrameNull: none
    uint8_t pending_;
    bool storesData_;
    struct {
        uint32_t fpsr, fpiar;
        bool used;
        FrameKind trap;
        TrapState state; // only if trap is not kFrameNull
    } before_; // the last instruction that undoStore() can take back

    void remember();
    int unimplemented(const Command& c, const uint32_t data[3]);
    int store(const Command& c, uint32_t data[3]);
    void operate(const Command& c, const uint32_t data[3]);
    void captureOperands(const Command& c, const uint32_t data[3]);
    void captureResult(const Intermediate& exact, const Context& c, bool writeBack);
    uint8_t enabled(uint8_t exc, uint8_t always) const;
    int restoredException() const;
    void trap(FrameKind frame, int vector, bool post);
};

} // namespace fpu
} // namespace m68k
