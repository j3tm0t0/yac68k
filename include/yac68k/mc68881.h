// yac68k: the MC68881, as a peripheral on a 16-bit bus or as the coprocessor of a 68020 (library yac68k::mc68881)
//
// As a peripheral it is for a CPU without a coprocessor interface, such as the 68000 or 68010. Software does the dialog
// that a 68020 does by itself: it writes the command word to a register, reads the response register, does what the
// response asks for, and so on. Mc68881 has these registers (CIR, coprocessor interface registers) and the dialog; Fpu
// does the instructions.
// Written from the MC68881/MC68882 User's Manual (UM), sections 6.4, 7 and 11.2.
//
// By default every instruction is complete at once. setTiming() gives arithmetic instructions their execution times.
#pragma once
#include <stdint.h>

#include "detail/fpu.h"
#include "detail/nodiscard.h"
#include "fpu_state.h"

namespace m68k {

// The MC68882 has other state frames, and a write to the control register does not clear its exceptions (UM 5.2.2). It
// insists on the address of the instruction when it asks for it, and does not ask to read the response register again
// after S, D and X operands, except after an FMOVE to memory that may have an exception to report (UM 7.2.10, 7.5.1).
enum class FpuModel : uint8_t { MC68881, MC68882 };

// The state for saveState() and loadState(). The layout in a file is up to the user.
struct Mc68881State {
    // Changes when fields are added or their meaning changes, here or in FpuState
    static constexpr uint32_t VERSION = 1;
    uint32_t version;   // saveState() writes VERSION; loadState() accepts only VERSION so far
    FpuState fpu;
    FpuModel model;     // loadState() rejects the other one
    uint8_t phase;      // of the dialog
    uint8_t longs;      // long words of the operand that are transferred
    uint8_t registers;  // FP registers of FMOVEM that are transferred
    uint8_t vector;     // exception to report after the operand was read, or 0
    uint8_t address;    // MC68882: 1 if the address of the instruction was requested and not written yet
    uint16_t word;      // command word or condition
    uint16_t primitive; // of an exception
    uint16_t restore;   // what the restore register returns
    uint32_t dn;        // data register with the k-factor or the register list
    uint32_t data[3];   // the operand
    uint32_t fpsr;      // before FMOVE to memory or, with setTiming(), the last arithmetic instruction
    uint8_t frameLongs; // size of the state frame that is transferred
    uint32_t frame[11]; // its contents, without the long words that have no meaning
    // With setTiming(), else 0:
    uint32_t clocks;     // until the FPU has finished all instructions, except FMOVE to memory
    uint32_t waitClocks; // until it can begin another instruction, or transfer the operand of FMOVE to memory
    // MC68882: a bit for each FP register that the last instruction for the arithmetic unit writes. While the driver
    // still has to read the response after an L, W, B or P operand, it is the instruction before that one.
    uint8_t written;
    // MC68882: 1 if the last instruction was an FMOVE that does not need to wait for the end of `clocks`. When it is
    // complete, an instruction before it can still be in the arithmetic unit.
    uint8_t moved;
};

class Mc68881 {
public:
    Mc68881() : Mc68881(FpuModel::MC68881) {}
    explicit Mc68881(FpuModel model) : model_(model), timing_(false) { reset(); }

    // The RESET pin. The choice of setTiming() stays.
    void reset();

    // With true, an arithmetic instruction or an FMOVE takes the time that the manual gives for its operands (UM 8.5).
    // For the MC68882 it is derived from the total times, because the manual has no detailed tables (docs/fpu.md).
    // The MC68882 can begin an instruction while it is busy with another one (UM 5.1.1.2). Conditions, FMOVEM and moves
    // of control registers take no time. Until the time is over, the responses tell the CPU to wait or to go on without
    // the result. The class has no clock of its own: addCycles() must be called with the time that has passed, or a
    // program that polls the response register never gets out of its loop. With false, the default, every instruction
    // is complete at once, and addCycles() does nothing.
    // It is not part of the saved state. Without it, loadState() completes an instruction in progress at once.
    void setTiming(bool on);
    // Time that has passed, in clocks of the FPU, which need not be those of the CPU
    void addCycles(uint32_t clocks) {
        busy_ -= clocks < busy_ ? clocks : busy_;
        wait_ -= clocks < wait_ ? clocks : wait_;
    }

    // An access to the register that bits 4-1 of the address select. The other bits are ignored. The registers are
    // 16 bits wide on this bus (the 32-bit ones take two accesses), and the chip does not see which byte the CPU wants:
    // an access to one byte has the effect of an access to the whole word. In particular each byte that is read from
    // the response register moves the dialog on. So for a byte the user calls read16() too and takes one half, or
    // write16() with the byte in both halves, as the 68000 puts it on the bus:
    //   read8:  (uint8_t)(address & 1 ? read16(address) : read16(address) >> 8)
    //   write8: write16(address, (uint16_t)(value * 0x0101))
    uint16_t read16(uint32_t address);
    void write16(uint32_t address, uint16_t value);

    // The chip on the 32-bit bus of a 68020, for a CPU that does the dialog by itself: Bus::cpuSpaceRead() and
    // Bus::cpuSpaceWrite() can forward to these. size is 1 to 4, with the value in the low bits. They return false and
    // do nothing for another size, or if A19-A13 of the address do not select the coprocessor with this ID (CPU space
    // type 2; the MC68020 User's Manual, 7.1.4.2). A read that returns false leaves `value` as it was.
    // $10 to $1F is a 32-bit port here (UM Table 9-3): one bus cycle of any size at the operand register transfers one
    // long word of the operand, or its last bytes, which are in the upper part; a read of the unused lower half gives
    // ones (a choice). An access that the 68020 makes in
    // several bus cycles acts on the registers in ascending order. If it leaves the addresses of the coprocessor, it
    // returns false there; what came before has taken effect, as with a bus error on the chip.
    bool cpuSpaceRead(uint32_t address, int size, uint32_t& value, int id = 1);
    bool cpuSpaceWrite(uint32_t address, int size, uint32_t value, int id = 1);

    void saveState(Mc68881State& s) const;
    // Returns false and changes nothing if the version or a value is not valid
    YAC68K_NODISCARD bool loadState(const Mc68881State& s);

private:
    // What the dialog waits for. In the phases marked with R, the next read of the response register goes on.
    enum Phase : uint8_t {
        kIdle,        // a command or a condition
        kRelease,     // the same; R returns once more that an instruction is being executed
        kException,   // the acknowledge
        kCommand,     // R: the first response to a command
        kCondition,   // R: the result of a condition
        kConverting,  // R: the k-factor has arrived, the next response is kRequest
        kRequest,     // R: the request to transfer the operand or the FP registers
        kRegister,    // the data register, written to the operand register
        kSelect,      // a read of the register list
        kTransferIn,  // writes of the operand register
        kTransferOut, // reads of the operand register
        kSaveFrame,   // reads of the operand register: the state frame, from its last long word to the first
        kRestoreFrame, // writes of the operand register: the state frame, from its first long word to the last
        kPhases
    };

    FpuModel model_;
    fpu::Fpu fpu_;
    Phase phase_;
    uint8_t longs_, registers_, vector_, address_;
    uint16_t word_, primitive_, restore_;
    uint32_t dn_, data_[3], fpsr_;
    uint8_t frameLongs_;
    uint32_t frame_[11];
    bool timing_;
    uint32_t busy_; // clocks until the results of all instructions are there
    uint32_t wait_; // clocks until the next instruction can begin, or until the operand of FMOVE to memory is ready
    uint8_t written_;
    uint8_t moved_;

    fpu::Command command() const;
    uint16_t response();
    uint16_t nextResponse();
    bool writeAddress(bool lower);
    static bool readsAgain(const fpu::Fpu& fpu, FpuModel model, const fpu::Command& c);
    bool readsAgain(const fpu::Command& c) const { return readsAgain(fpu_, model_, c); }
    uint16_t firstResponse();
    uint16_t evaluate();
    uint16_t request();
    uint16_t readSelect();
    uint16_t readOperand(bool lower);
    void writeOperand(bool lower, uint16_t value);
    bool usesLowerHalf() const;
    uint32_t read32(uint32_t address);
    void write32(uint32_t address, uint32_t value);
    void start(Phase phase, uint16_t word);
    int execute(const fpu::Command& c);
    void convert();
    void beginTransfer(Phase phase);
    bool nextLong(bool lower, int length);
    void received(const fpu::Command& c);
    void sent(const fpu::Command& c);
    uint16_t exception(uint16_t primitive);
    bool keepsException() const;
    void violation();
    static uint8_t destinations(uint16_t word);
    void release();
    static bool validClocks(const Mc68881State& s, const fpu::Command& c);
    static bool overlaps(const fpu::Fpu& fpu, const fpu::Command& c);
    bool waits(const fpu::Command& c) const;
    void startClocks(const fpu::Command& c);
    enum Stop { kDialog, kLastInstruction, kAllInstructions };
    void stop(Stop extent);
    int unitLongs() const;
    int framePosition() const;
    uint16_t save();
    void restore(uint16_t format);
    void restoreIdle();
    void restoreBusy();
};

} // namespace m68k
