// yac68k: the FPU on the chip of the MC68060, as a unit without a CPU (internal)
//
// The registers of the MC68881 and a small part of its operations, as on the MC68040 (fpu_040.h), but with other gaps
// and with much less in the state frames. This is the chip alone: what Motorola's software package adds is not here.
// Written from the M68060 User's Manual (68060UM), section 6 and appendix C.3.2.3.
//
// How a CPU executes one instruction, if the FPU is not disabled:
//
//   const Command c = fpu.decode(word);
//   c.transfer == kIllegal: line F exception, frame $0. No FP instruction, so nothing else happens
//   v = fpu.pendingException(): if not 0, take it before the instruction: frame $0, PC of this instruction
//   Fpu060::unimplementedAddress(c, immediate): vector 60, frame $0, PC of this instruction. Nothing else happens
//   read the operand (c.length bytes) for kControlIn, and for kOperandIn if Fpu060::readsOperand(c)
//   v = fpu.execute(c, address, data);
//   store data, if transfer is kControlOut, or kOperandOut and fpu.storesData()
//   the store of kOperandOut or kControlOut fails: fpu.undoStore(), and the instruction starts again later
//   v not 0: take it after the instruction, PC of the next one, frame fpu.frameFormat(): $2 or $3. If the frame cannot
//   be written: fpu.undoStore(), as above; also for the exceptions of condition() and unimplementedCondition()
//
// FMOVEM of FP registers with the list in the instruction: pendingException(), then registerList() with readRegister()
// or writeRegister(); a failed access: undoStore(). FBcc and FNOP: pendingException(), then condition(). FScc, FDBcc
// and FTRAPcc: pendingException(), then unimplementedCondition(). FSAVE and FRESTORE never ask for the exception.
//
// FSAVE: saveFrame(), write the frame, then frameSaved(). FRESTORE: read the first long word; frameLength() 0 is a
// format error (vector 14); otherwise read the rest of the frame, then restoreFrame().
//
// Internal, as everything in yac68k/detail: it may change in any version.
#pragma once
#include "fpu.h"

namespace m68k {
namespace fpu {

const int kVectorUnimplementedAddress = 60;

class Fpu060 : public FpuRegisters {
public:
    Fpu060() { reset(); }

    // The hardware reset, and FRESTORE of a null frame
    void reset();

    // kUnimplemented for instructions of the MC68881 that the chip leaves to software. Their operand is not read, but
    // its address goes into the frame; length and ea are for that. passAddress is always false: execute() takes the
    // address anyway. dataRegister is as for Fpu.
    Command decode(uint16_t word) const;
    // Whether the addressing mode is one that the chip leaves to software: an immediate operand of 12 bytes or for two
    // or three control registers, and FMOVEM with the register list in Dn. immediate: the instruction has mode #<data>
    static bool unimplementedAddress(const Command& c, bool immediate);
    // Whether execute() needs the operand of kOperandIn. False for packed decimal, which always traps
    static bool readsOperand(const Command& c);

    // FPCR, FPSR and FPIAR at once, for a debugger: false, and nothing changes, if FPCR or FPSR has a bit that does not
    // exist. FSAVE then writes no NULL frame, as after an instruction. A pending exception stays pending
    bool setControlRegisters(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar);
    static bool validControlRegisters(uint32_t fpcr, uint32_t fpsr);
    // The rest of a saved state, beside the FP registers: false, and nothing changes, if it cannot be. operand and waits
    // are those of the exception pending, a vector or 0; without one both are 0
    bool resume(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar, bool used, int pending, Extended operand, bool waits);
    void setStatus(uint32_t) = delete; // it would not follow that rule

    // The vector of the exception to take before the next FP instruction other than FSAVE and FRESTORE, or 0. It stays
    // until FSAVE (68060UM 6-35, D-14).
    int pendingException() const { return pending_; }
    // The same, but 0 for one that only the next FP instruction reports (a "pre-instruction exception", 68060UM 6-19):
    // that of an instruction with an FP register as destination, BSUN and divide by zero (Table 6-10). After
    // restoreFrame() any other than these two counts, as the frame does not have the difference. For RTE (8-20)
    int postInstructionException() const { return waits_ ? 0 : pending_; }
    bool exceptionWaits() const { return pending_ && waits_; } // for the next FP instruction only

    // Executes a command, except FMOVEM of FP registers. Call it only if pendingException() is 0; otherwise it changes
    // nothing and returns that vector. address: of the instruction. data: as for Fpu::execute().
    // Returns the vector of the exception that this instruction causes at once, or 0:
    // - kUnimplemented: 11 always. Nothing is pending then
    // - packed decimal: 55
    // - kOperandOut: 55 for a denormalized or unnormalized number, and the arithmetic exceptions
    // For other exceptions with a result in an FP register it returns 0, and the exception is pending.
    // If nothing is pending, kIllegal returns 11, and kRegistersIn and kRegistersOut return 0; all change nothing.
    int execute(const Command& c, uint32_t address, uint32_t data[3]);
    // The stack frame, 2 or 3, for the vector that execute() or unimplementedCondition() has just returned. Not for a
    // vector that was pending before, and not for kIllegal: these have frame 0
    int frameFormat() const { return frameFormat_; }

    // After execute() of kOperandOut: whether data is to be stored. False only for vector 55
    bool storesData() const { return storesData_; }
    // After execute() of kOperandOut or kControlOut, or registerList(), if an access failed and the instruction will
    // start again; also after execute(), condition() or unimplementedCondition() has returned a vector, if the frame of
    // that exception could not be written: FPSR, FPIAR, used() and pendingException() are as before it. So a NULL state
    // stays NULL (UM60 6-36, D-17: the instruction has not been executed). Not after a vector that was pending before
    void undoStore();
    // FMOVEM of FP registers: as FpuRegisters::registerList(), and remembers the state for undoStore()
    int registerList(const Command& c, uint32_t dn, uint8_t list[8]);

    // FBcc and FNOP. Returns 48 (BSUN), which is also pending then, or 0. BSUN loads FPIAR with
    // address, that of the instruction (UM 6-7, 6-24); without the exception FPIAR stays. Call it only if
    // pendingException() is 0; otherwise it changes nothing and returns that vector.
    int condition(uint16_t predicate, uint32_t address, bool& result);
    // FScc, FDBcc and FTRAPcc: loads FPIAR and returns 11, for a frame $2. Call it only if pendingException() is 0;
    // otherwise it changes nothing and returns that vector.
    int unimplementedCondition(uint32_t address);

    // The operand that FSAVE stores with a pending exception. Without one it is 0
    Extended exceptionOperand() const { return operand_; }

    static const int kFrameLength = 3; // long words, for all frames
    // The frame for FSAVE, frame[0] at the lowest address: EXCP with a pending exception, otherwise IDLE or NULL
    void saveFrame(uint32_t frame[kFrameLength]) const;
    // FSAVE has written the frame: nothing is pending any more. Not before the last write, which can fail
    void frameSaved() { clearException(); }

    // kFrameLength, or 0 if the MC68060 does not have the format. first: the whole first long word of the frame. The
    // format is in bits 15-8, not in the upper half as on the other chips.
    static int frameLength(uint32_t first);
    // FRESTORE of a frame for which frameLength() is not 0. NULL: reset(). The others do not change the registers.
    // EXCP: the exception of the frame is pending, whatever FPSR and FPCR contain, and saveFrame() gives the operand
    // back.
    void restoreFrame(const uint32_t frame[kFrameLength]);

private:
    Extended operand_;
    uint8_t pending_, frameFormat_;
    bool storesData_, waits_; // waits_: only valid if pending_ is not 0
    struct {
        uint32_t fpsr, fpiar;
        bool used;
    } before_; // the last execute(), registerList(), condition() or unimplementedCondition()

    void remember();

    void start(uint32_t address);
    void operate(const Command& c, const uint32_t data[3]);
    int store(const Command& c, uint32_t data[3]);
    void trap(int vector, uint16_t word, Extended source, bool waits);
    void clearException();
};

} // namespace fpu
} // namespace m68k
