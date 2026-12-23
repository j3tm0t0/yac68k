// yac68k: coprocessor interface registers and dialogs of the MC68881 (see mc68881.h)
#include "mc68881.h"

namespace m68k {

using namespace fpu;

namespace {

// Response primitives (UM Table 7-7)
enum : uint16_t {
    kNullFalse = 0x0800,     // result of a condition; bit 0 is set if it is true
    kNullIdle = 0x0802,
    kNullExecuting = 0x0900, // no further service needed
    kNullComeAgain = 0x8900,
    kPreInstruction = 0x1c00,
    kMidInstruction = 0x1d00,
    kDataRegister = 0x8c00,
    kEvaluateIn = 0x9000,
    kEvaluateOut = 0xb000,
    kMultipleIn = 0x810c,
    kMultipleOut = 0xa10c,
    kPassAddress = 0x4000    // the PC bit
};

const uint16_t kVectorProtocolViolation = 13;
const uint16_t kProtocolViolation = kMidInstruction | kVectorProtocolViolation;
const uint16_t kInvalidFormat = 0x0200; // UM Table 6-6

int longsOf(int bytes) { return (bytes + 3) / 4; }

bool isRegisters(Transfer t) { return t == kRegistersIn || t == kRegistersOut; }

// Moves of control registers and FMOVEM do not report exceptions (UM 4-68)
bool reportsExceptions(Transfer t) { return t != kControlIn && t != kControlOut && !isRegisters(t); }

bool isArithmeticVector(int vector) { return vector >= kVectorInexact && vector <= kVectorSignalingNan; }

bool isException(uint16_t primitive) {
    return primitive == kProtocolViolation || primitive == (kPreInstruction | kPassAddress | kVectorLineF) ||
           (primitive & ~kPassAddress) == (kPreInstruction | kVectorBsun) || // without the address if software made it
           ((primitive & 0xfe00) == kPreInstruction && isArithmeticVector(primitive & 0xff));
}

} // namespace

void Mc68881::reset() {
    fpu_.reset();
    phase_ = kIdle;
    longs_ = registers_ = vector_ = 0;
    word_ = primitive_ = 0;
    restore_ = kInvalidFormat;
    dn_ = data_[0] = data_[1] = data_[2] = fpsr_ = 0;
}

uint16_t Mc68881::read16(uint32_t address) {
    switch (address & 0x1e) {
    case 0x00: return response();
    case 0x04: // save. There are no frames yet, so only the state after a reset can be saved
        if (fpu_.used()) return kInvalidFormat;
        phase_ = kIdle;
        return 0;
    case 0x06: return restore_;
    case 0x10: return readOperand(false);
    case 0x12: return readOperand(true);
    case 0x14: return readSelect();
    default: return 0xffff; // write-only, reserved or not implemented (UM 7-3)
    }
}

void Mc68881::write16(uint32_t address, uint16_t value) {
    switch (address & 0x1e) {
    case 0x02: // control: any value aborts and acknowledges (UM 7-4)
        stop();
        fpu_.acknowledgeException();
        break;
    case 0x06: // restore. The null frame resets the FPU
        if (value >> 8 == 0) {
            reset();
            restore_ = value;
        } else {
            stop();
            restore_ = kInvalidFormat;
        }
        break;
    case 0x0a: start(kCommand, value); break;
    case 0x0e: start(kCondition, value); break;
    case 0x10: writeOperand(false, value); break;
    case 0x12: writeOperand(true, value); break;
    case 0x14: violation(); break; // the only read-only register where a write matters (UM 6-20)
    case 0x18: fpu_.setInstructionAddress((fpu_.instructionAddress() & 0xffff) | (uint32_t)value << 16); break;
    case 0x1a: fpu_.setInstructionAddress((fpu_.instructionAddress() & 0xffff0000) | value); break;
    default: break; // read-only or not implemented
    }
}

// The command in progress. The address of the instruction comes through its own register, at any time or never
// (UM 7-7), so Fpu must not take one.
Command Mc68881::command() const {
    Command c = fpu_.decode(word_);
    c.passAddress = false;
    return c;
}

void Mc68881::start(Phase phase, uint16_t word) {
    if (phase_ > kException) {
        violation(); // UM 7-5
    } else if (phase_ != kException || primitive_ != kProtocolViolation) {
        phase_ = phase;
        word_ = word;
    }
}

uint16_t Mc68881::response() {
    switch (phase_) {
    case kIdle: return kNullIdle;
    case kRelease: phase_ = kIdle; return kNullExecuting;
    case kException: return primitive_;
    case kCommand: return firstResponse();
    case kCondition: return evaluate();
    case kConverting: phase_ = kRequest; return kNullComeAgain;
    case kRequest: return request();
    default: return kNullComeAgain; // the last request was not served yet
    }
}

uint16_t Mc68881::firstResponse() {
    const Command c = command();
    if (reportsExceptions(c.transfer) && fpu_.pendingException()) {
        return exception((uint16_t)(kPreInstruction | fpu_.pendingException()));
    }
    const uint16_t pass = fpu_.decode(word_).passAddress ? kPassAddress : 0;
    switch (c.transfer) {
    case kIllegal: return exception(kPreInstruction | kPassAddress | kVectorLineF);
    case kNoTransfer:
        fpu_.execute(c, 0, 0, data_);
        phase_ = kIdle;
        return kNullExecuting | pass;
    case kOperandOut:
        if (c.dataRegister == kNoRegister) {
            convert();
            phase_ = kRequest;
            return kNullComeAgain | pass;
        }
        break;
    default:
        if (c.dataRegister == kNoRegister) return request() | pass;
        break;
    }
    beginTransfer(kRegister);
    return (uint16_t)(kDataRegister | pass | c.dataRegister);
}

uint16_t Mc68881::evaluate() {
    if (fpu_.pendingException()) return exception((uint16_t)(kPreInstruction | fpu_.pendingException()));
    bool result = false;
    // FPIAR stays as it is until the CPU answers the request for the address
    const int vector = fpu_.condition(word_, fpu_.instructionAddress(), result);
    if (vector) return exception((uint16_t)(kPreInstruction | kPassAddress | vector));
    phase_ = kIdle;
    return kNullFalse | (result ? 1 : 0);
}

// The primitive that asks for the transfer
uint16_t Mc68881::request() {
    const Command c = command();
    switch (c.transfer) {
    case kRegistersIn: phase_ = kSelect; return kMultipleIn;
    case kRegistersOut: phase_ = kSelect; return kMultipleOut;
    case kOperandIn:
    case kControlIn:
        registers_ = 0;
        beginTransfer(kTransferIn);
        return (uint16_t)(kEvaluateIn | c.ea << 8 | c.length);
    case kControlOut: fpu_.execute(c, 0, 0, data_); break;
    default: break; // kOperandOut: converted already
    }
    longs_ = 0;
    registers_ = 0;
    phase_ = kTransferOut;
    return (uint16_t)(kEvaluateOut | c.ea << 8 | c.length);
}

// FMOVE to memory: the whole instruction, before the operand is requested
void Mc68881::convert() {
    fpsr_ = fpu_.status();
    vector_ = (uint8_t)fpu_.execute(command(), 0, dn_, data_);
}

uint16_t Mc68881::readSelect() {
    if (phase_ != kSelect) {
        violation();
        return 0xffff;
    }
    const Command c = command();
    uint8_t list[8];
    registers_ = 0;
    if (fpu_.registerList(c, dn_, list) == 0) {
        phase_ = kIdle;
    } else if (c.transfer == kRegistersIn) {
        beginTransfer(kTransferIn);
    } else {
        beginTransfer(kTransferOut);
        fpu_.readRegister(list[0], data_);
    }
    return (uint16_t)((c.dataRegister == kNoRegister ? word_ : dn_) << 8);
}

void Mc68881::beginTransfer(Phase phase) {
    phase_ = phase;
    longs_ = 0;
    data_[0] = data_[1] = data_[2] = 0;
}

// An access to one half of the operand register. The one with the last byte of the operand or of the long word
// completes the long word. Returns whether the operand is complete.
bool Mc68881::nextLong(bool lower, int length) {
    if (lower != (length - 4 * longs_ > 2)) return false;
    return ++longs_ == longsOf(length);
}

void Mc68881::writeOperand(bool lower, uint16_t value) {
    if (phase_ != kRegister && phase_ != kTransferIn) {
        violation();
        return;
    }
    uint32_t& data = data_[longs_];
    data = lower ? (data & 0xffff0000) | value : (data & 0xffff) | (uint32_t)value << 16;
    const Command c = command();
    if (phase_ == kTransferIn) {
        if (nextLong(lower, c.length)) received(c);
    } else if (nextLong(lower, 4)) {
        dn_ = data_[0];
        if (isRegisters(c.transfer)) {
            phase_ = kRequest;
        } else {
            convert();
            phase_ = kConverting;
        }
    }
}

// The operand, or one FP register, was written
void Mc68881::received(const Command& c) {
    if (c.transfer == kRegistersIn) {
        uint8_t list[8];
        const int count = fpu_.registerList(c, dn_, list);
        fpu_.writeRegister(list[registers_++], data_);
        beginTransfer(registers_ < count ? kTransferIn : kIdle);
    } else {
        fpu_.execute(c, 0, 0, data_);
        phase_ = c.transfer == kOperandIn ? kRelease : kIdle;
    }
}

uint16_t Mc68881::readOperand(bool lower) {
    if (phase_ != kTransferOut) {
        violation();
        return 0xffff;
    }
    const uint32_t data = data_[longs_];
    const Command c = command();
    if (nextLong(lower, c.length)) sent(c);
    return (uint16_t)(lower ? data : data >> 16);
}

// The operand, or one FP register, was read
void Mc68881::sent(const Command& c) {
    phase_ = kIdle;
    if (c.transfer == kRegistersOut) {
        uint8_t list[8];
        if (++registers_ < fpu_.registerList(c, dn_, list)) {
            beginTransfer(kTransferOut);
            fpu_.readRegister(list[registers_], data_);
        }
    } else if (c.transfer == kOperandOut && vector_) {
        exception((uint16_t)(kMidInstruction | vector_));
    }
}

uint16_t Mc68881::exception(uint16_t primitive) {
    phase_ = kException;
    primitive_ = primitive;
    return primitive;
}

void Mc68881::violation() {
    stop();
    exception(kProtocolViolation);
}

// Ends the dialog. FMOVE to memory changed nothing if its operand was not read to the end (UM 7-4)
void Mc68881::stop() {
    const bool converted = phase_ == kConverting || phase_ == kRequest || phase_ == kTransferOut;
    if (converted && command().transfer == kOperandOut) fpu_.setStatus(fpsr_);
    phase_ = kIdle;
}

void Mc68881::saveState(Mc68881State& s) const {
    s.version = Mc68881State::VERSION;
    fpu_.saveState(s.fpu);
    s.phase = phase_;
    s.longs = longs_;
    s.registers = registers_;
    s.vector = vector_;
    s.word = word_;
    s.primitive = primitive_;
    s.restore = restore_;
    s.dn = dn_;
    for (int i = 0; i < 3; i++) s.data[i] = data_[i];
    s.fpsr = fpsr_;
}

bool Mc68881::loadState(const Mc68881State& s) {
    Fpu fpu;
    if (s.version != Mc68881State::VERSION || s.phase >= kPhases) return false;
    // stop() can bring the earlier FPSR back
    if (!Fpu::isStatus(s.fpsr) || !fpu.loadState(s.fpu)) return false;
    // The position in a transfer has to fit the command, because it is an index
    const Command c = fpu.decode(s.word);
    uint8_t list[8];
    const int count = isRegisters(c.transfer) ? fpu.registerList(c, s.dn, list) : 1;
    bool valid = s.vector == kNoException || isArithmeticVector(s.vector);
    // The dialog of a command starts only after the report of a pending exception
    if (s.phase >= kConverting && reportsExceptions(c.transfer) && fpu.pendingException()) valid = false;
    if (!valid) return false;
    switch (s.phase) {
    case kException: valid = isException(s.primitive); break;
    case kConverting: valid = c.transfer == kOperandOut && c.dataRegister != kNoRegister; break;
    case kRequest: valid = c.transfer == kOperandOut || (isRegisters(c.transfer) && c.dataRegister != kNoRegister); break;
    case kRegister: valid = c.dataRegister != kNoRegister && s.longs == 0; break;
    case kSelect: valid = isRegisters(c.transfer); break;
    case kTransferIn:
        valid = (c.transfer == kOperandIn || c.transfer == kControlIn || c.transfer == kRegistersIn) &&
                s.longs < longsOf(c.length) && s.registers < count;
        break;
    case kTransferOut:
        valid = (c.transfer == kOperandOut || c.transfer == kControlOut || c.transfer == kRegistersOut) &&
                s.longs < longsOf(c.length) && s.registers < count;
        break;
    default: break;
    }
    if (!valid) return false;
    fpu_.loadState(s.fpu);
    phase_ = (Phase)s.phase;
    longs_ = s.longs;
    registers_ = s.registers;
    vector_ = s.vector;
    word_ = s.word;
    primitive_ = s.primitive;
    restore_ = s.restore;
    dn_ = s.dn;
    for (int i = 0; i < 3; i++) data_[i] = s.data[i];
    fpsr_ = s.fpsr;
    return true;
}

} // namespace m68k
