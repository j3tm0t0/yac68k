// yac68k: coprocessor interface registers and dialogs of the MC68881 (see yac68k/mc68881.h)
#include "yac68k/mc68881.h"

#include "fpu_clocks.h"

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

// Format words (UM Table 6-6): the version and the number of bytes that follow the first long word of the frame
const uint16_t kComeAgainFormat = 0x0100;
const uint16_t kInvalidFormat = 0x0200;
const uint16_t kIdleFormat = 0x1f18;
const uint16_t kBusyFormat = 0x1fb4;
const int kIdleLongs = 6, kBusyLongs = 45;
const int kUnitLongs = 8; // more in the frames of the MC68882: its conversion unit

// The BIU flags of an idle frame (UM 6-31 to 6-33)
const uint32_t kViolationPending = 0x80000000;
const uint32_t kInstructionMask = 0x70000000; // UM Table 6-4
const uint32_t kNoInstruction = 0x70000000;
const uint32_t kCommandPending = 0x30000000;
const uint32_t kConditionPending = 0x10000000;
const uint32_t kNoExceptionPending = 0x08000000;
const uint32_t kNoOperandPending = 0x04000000;
const uint32_t kUndefinedFlags = 0x0000ffff; // written as ones

const int kFrameData = 10; // long words of a frame that have a meaning
const int kUnitData = kFrameData; // index in frame_ of the first long word of the conversion unit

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
    longs_ = registers_ = vector_ = address_ = 0;
    word_ = primitive_ = 0;
    restore_ = kInvalidFormat;
    dn_ = data_[0] = data_[1] = data_[2] = fpsr_ = 0;
    frameLongs_ = 0;
    for (uint32_t& x : frame_) x = 0;
    busy_ = 0;
}

void Mc68881::setTiming(bool on) {
    timing_ = on;
    if (!on) busy_ = 0;
}

uint16_t Mc68881::read16(uint32_t address) {
    switch (address & 0x1e) {
    case 0x00: return response();
    case 0x04: return save();
    case 0x06: return restore_;
    case 0x10: return readOperand(false);
    case 0x12: return readOperand(true);
    case 0x14: return readSelect();
    default: return 0xffff; // write-only, reserved or not implemented (UM 7-3)
    }
}

void Mc68881::write16(uint32_t address, uint16_t value) {
    switch (address & 0x1e) {
    case 0x02: { // control: any value aborts and acknowledges (UM 7-4)
        // The MC68882 completes an earlier instruction. The last one can be aborted until the driver has made all of its
        // accesses, also the read of the response after the operand and the write of the instruction address.
        const bool last = phase_ == kRelease ? readsAgain(command()) : phase_ == kIdle && address_;
        address_ = 0;
        if (keepsException()) break;
        // The MC68882 clears a pending exception only with that of a protocol violation (UM 6-20, 7-4)
        if (model_ == FpuModel::MC68881 || (phase_ == kException && primitive_ == kProtocolViolation)) {
            fpu_.acknowledgeException();
        }
        stop(model_ == FpuModel::MC68881 || last);
        break;
    }
    case 0x06: restore(value); break;
    case 0x0a: start(kCommand, value); break;
    case 0x0e: start(kCondition, value); break;
    case 0x10: writeOperand(false, value); break;
    case 0x12: writeOperand(true, value); break;
    case 0x14: violation(); break; // the only read-only register where a write matters (UM 6-20)
    case 0x18:
        if (writeAddress(false)) {
            fpu_.setInstructionAddress((fpu_.instructionAddress() & 0xffff) | (uint32_t)value << 16);
        }
        break;
    case 0x1a:
        if (writeAddress(true)) fpu_.setInstructionAddress((fpu_.instructionAddress() & 0xffff0000) | value);
        break;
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
    if (phase_ > kException || address_) {
        violation(); // UM 7-5
    } else if (!keepsException() && (phase_ != kException || primitive_ != kProtocolViolation)) {
        phase_ = phase;
        word_ = word;
    }
}

uint16_t Mc68881::response() {
    const uint16_t r = nextResponse();
    if (model_ == FpuModel::MC68882 && (r & kPassAddress)) address_ = 1;
    return r;
}

// An access to the instruction address register. The one to the lower half completes it. The MC68881 accepts it at any
// time, the MC68882 only when it has asked for it (UM 6-20, 7-7).
bool Mc68881::writeAddress(bool lower) {
    if (model_ == FpuModel::MC68882) {
        if (!address_) {
            violation();
            return false;
        }
        if (lower) address_ = 0;
    }
    return true;
}

// Whether the request for the operand has the CA bit: the driver reads the response again after the transfer. The
// MC68882 leaves that out for S, X and D, unless FMOVE to memory may still have an exception to report (UM 7-24).
bool Mc68881::readsAgain(const Command& c) const {
    const int format = c.word >> 10 & 7;
    if (model_ == FpuModel::MC68881 || (format != 1 && format != 2 && format != 5)) return true;
    if (c.transfer == kOperandIn) return false;
    uint32_t x[3];
    fpu_.readRegister(c.word >> 7 & 7, x);
    const uint32_t exponent = x[0] >> 16 & 0x7fff;
    if (exponent == 0x7fff) {
        if ((x[1] << 1) | x[2]) return true; // a NAN
    } else if (!(x[1] >> 31) && (exponent | x[1] | x[2])) {
        return true; // denormalized or unnormalized
    }
    return format != 2 && ((fpu_.status() & (kOvfl | kUnfl) << 8) || (fpu_.control() & kInex2 << 8));
}

uint16_t Mc68881::nextResponse() {
    if (busy_) {
        switch (phase_) {
        case kCommand:
        case kCondition: // waits for the earlier instruction (UM 8-6)
        case kRequest: return kNullComeAgain;
        case kRelease: phase_ = kIdle; return kNullExecuting;
        case kIdle: return kNullExecuting;
        default: break;
        }
    }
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
        execute(c);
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
    const bool again = c.transfer == kControlIn || c.transfer == kControlOut || readsAgain(c);
    switch (c.transfer) {
    case kRegistersIn: phase_ = kSelect; return kMultipleIn;
    case kRegistersOut: phase_ = kSelect; return kMultipleOut;
    case kOperandIn:
    case kControlIn:
        registers_ = 0;
        beginTransfer(kTransferIn);
        return (uint16_t)((kEvaluateIn | c.ea << 8 | c.length) & (again ? 0xffff : 0x7fff));
    case kControlOut: fpu_.execute(c, 0, 0, data_); break;
    default: break; // kOperandOut: converted already
    }
    longs_ = 0;
    registers_ = 0;
    phase_ = kTransferOut;
    return (uint16_t)((kEvaluateOut | c.ea << 8 | c.length) & (again ? 0xffff : 0x7fff));
}

// An instruction with arithmetic. Its results are there at once, but nothing can see them before the time is over.
int Mc68881::execute(const Command& c) {
    const uint32_t before = fpu_.status();
    const int vector = fpu_.execute(c, 0, dn_, data_);
    if (timing_) {
        busy_ = fpu_.clocks();
        fpsr_ = before;
    }
    return vector;
}

// FMOVE to memory: the whole instruction, before the operand is requested
void Mc68881::convert() {
    fpsr_ = fpu_.status();
    vector_ = (uint8_t)execute(command());
}

uint16_t Mc68881::readSelect() {
    if (phase_ != kSelect || address_) {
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
    if (phase_ == kRestoreFrame) {
        const int position = framePosition();
        if (position >= 0) {
            uint32_t& data = frame_[position];
            data = lower ? (data & 0xffff0000) | value : (data & 0xffff) | (uint32_t)value << 16;
        }
        if (nextLong(lower, 4 * frameLongs_)) {
            if (frameLongs_ == kIdleLongs + unitLongs()) {
                restoreIdle();
            } else {
                restoreBusy();
            }
            // A busy frame that was rejected leaves nothing
            const bool valid = frameLongs_ != kBusyLongs + unitLongs() || phase_ != kIdle;
            if (model_ == FpuModel::MC68882 && valid) address_ = frame_[kUnitData] & 1;
        }
        return;
    }
    if ((phase_ != kRegister && phase_ != kTransferIn) || address_) {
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
        if (c.transfer == kControlIn) {
            fpu_.execute(c, 0, 0, data_);
            phase_ = kIdle;
            return;
        }
        execute(c);
        phase_ = kRelease;
        // The operand needs some more clocks to get from the operand register to the inside of the FPU (UM 8-24)
        if (timing_) busy_ += c.length == 8 ? 5 : 3;
    }
}

uint16_t Mc68881::readOperand(bool lower) {
    if (phase_ == kSaveFrame) {
        const int position = framePosition();
        const uint32_t data = position >= 0 ? frame_[position] : 0;
        if (nextLong(lower, 4 * frameLongs_)) phase_ = kIdle;
        return (uint16_t)(lower ? data : data >> 16);
    }
    if (phase_ != kTransferOut || address_) {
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

// After the response with a floating-point exception, the MC68882 repeats it for every instruction until FSAVE or
// FRESTORE (UM 7-15, 7-30)
bool Mc68881::keepsException() const {
    return model_ == FpuModel::MC68882 && phase_ == kException && (primitive_ & 0xff) >= kVectorBsun;
}

void Mc68881::violation() {
    stop(true);
    exception(kProtocolViolation);
}

// Ends the dialog. FMOVE to memory changed nothing if its operand was not read to the end (UM 7-4). earlier: also ends
// an instruction without a dialog that the FPU is still busy with. Of that one only the FP register has changed.
void Mc68881::stop(bool earlier) {
    const bool converted = phase_ == kConverting || phase_ == kRequest || phase_ == kTransferOut;
    if (converted && command().transfer == kOperandOut) {
        fpu_.setStatus(fpsr_);
        busy_ = 0;
    } else if (busy_ && earlier) {
        fpu_.setStatus(fpsr_);
        fpu_.acknowledgeException(); // the instruction did not get as far as its exception
        busy_ = 0;
    }
    phase_ = kIdle;
    address_ = 0;
}

int Mc68881::unitLongs() const { return model_ == FpuModel::MC68882 ? kUnitLongs : 0; }

// The index in frame_ of the long word that is transferred, or -1 if it has no meaning. The part of the conversion unit
// comes after the first long word (UM 6-31).
int Mc68881::framePosition() const {
    int position = phase_ == kSaveFrame ? frameLongs_ - 1 - longs_ : longs_;
    if (position > 0) {
        position -= unitLongs();
        if (position <= 0) return position == 1 - unitLongs() ? kUnitData : -1;
    }
    return position < kFrameData ? position : -1;
}

// FSAVE (UM 6.4.3, 7.5.3.1): takes the state apart, so that the operand register can deliver the frame. Afterwards no
// instruction is in progress and no exception is pending.
uint16_t Mc68881::save() {
    if (phase_ == kSaveFrame || phase_ == kRestoreFrame) return kInvalidFormat;
    if (busy_) return kComeAgainFormat;
    if (phase_ == kIdle && !fpu_.used()) {
        address_ = 0;
        return 0;
    }
    FpuState s;
    fpu_.saveState(s);
    const uint32_t exceptional[3] = {(uint32_t)s.exceptional.signExp << 16, (uint32_t)(s.exceptional.mant >> 32),
                                     (uint32_t)s.exceptional.mant};
    const bool busy = phase_ >= kConverting;
    for (uint32_t& x : frame_) x = 0;
    if (busy) {
        // UM Figure 6-4 does not tell what is in it
        frame_[0] = (uint32_t)phase_ << 24 | (uint32_t)longs_ << 16 | (uint32_t)registers_ << 8 | vector_;
        frame_[1] = (uint32_t)word_ << 16 | s.pending;
        frame_[2] = dn_;
        for (int i = 0; i < 3; i++) frame_[3 + i] = data_[i];
        frame_[6] = fpsr_;
        for (int i = 0; i < 3; i++) frame_[7 + i] = exceptional[i];
    } else {
        const bool violation = phase_ == kException && primitive_ == kProtocolViolation;
        // An exception that was reported, but not acknowledged, is still pending. A line F exception is not.
        const bool pending = s.pending || (phase_ == kException && (primitive_ & 0xff) >= kVectorBsun);
        frame_[0] = (uint32_t)word_ << 16 | 0xffff;
        for (int i = 0; i < 3; i++) frame_[1 + i] = exceptional[i];
        // The operand register, frame_[4], is marked as not valid
        frame_[5] = kUndefinedFlags | kNoOperandPending | (violation ? kViolationPending : 0) |
                    (pending ? 0 : kNoExceptionPending) |
                    (phase_ == kCommand ? kCommandPending : phase_ == kCondition ? kConditionPending : kNoInstruction);
    }
    frame_[kUnitData] = address_;
    address_ = 0;
    fpu_.acknowledgeException();
    phase_ = kSaveFrame;
    longs_ = 0;
    frameLongs_ = (uint8_t)((busy ? kBusyLongs : kIdleLongs) + unitLongs());
    return (uint16_t)((busy ? kBusyFormat : kIdleFormat) + 4 * unitLongs());
}

// FRESTORE (UM 6.4.4, 7.5.3.2), with the format word of the frame
void Mc68881::restore(uint16_t format) {
    if (format >> 8 == 0) { // the null frame: a reset. The lower byte does not matter (UM 6-31)
        reset();
        restore_ = format;
        return;
    }
    stop(true);
    restore_ = kInvalidFormat;
    const int unit = unitLongs();
    if (format != kIdleFormat + 4 * unit && format != kBusyFormat + 4 * unit) return;
    restore_ = format;
    fpu_.acknowledgeException();
    phase_ = kRestoreFrame;
    longs_ = 0;
    frameLongs_ = (uint8_t)((format & 0xff) / 4);
    for (uint32_t& x : frame_) x = 0;
}

// The last long word of an idle frame was written. Software may have changed it (UM 6-33).
void Mc68881::restoreIdle() {
    const uint32_t flags = frame_[5];
    phase_ = kIdle;
    fpu_.restore(&frame_[1], !(flags & kNoExceptionPending));
    if (flags & kViolationPending) {
        exception(kProtocolViolation);
    } else if ((flags & kInstructionMask) == kCommandPending) {
        start(kCommand, (uint16_t)(frame_[0] >> 16));
    } else if ((flags & kInstructionMask) == kConditionPending) {
        start(kCondition, (uint16_t)(frame_[0] >> 16));
    }
}

// The same with a busy frame. It goes through the checks of loadState(). If it is damaged, nothing is in progress.
void Mc68881::restoreBusy() {
    phase_ = kIdle;
    fpu_.restore(&frame_[7], false);
    Mc68881State s;
    saveState(s);
    s.phase = (uint8_t)(frame_[0] >> 24);
    if (s.phase < kConverting || s.phase > kTransferOut) return;
    s.longs = (uint8_t)(frame_[0] >> 16);
    s.registers = (uint8_t)(frame_[0] >> 8);
    s.vector = (uint8_t)frame_[0];
    s.word = (uint16_t)(frame_[1] >> 16);
    s.fpu.pending = frame_[1] & 1;
    s.dn = frame_[2];
    for (int i = 0; i < 3; i++) s.data[i] = frame_[3 + i];
    s.fpsr = frame_[6];
    loadState(s);
}

void Mc68881::saveState(Mc68881State& s) const {
    s.version = Mc68881State::VERSION;
    fpu_.saveState(s.fpu);
    s.model = model_;
    s.phase = phase_;
    s.longs = longs_;
    s.registers = registers_;
    s.vector = vector_;
    s.address = address_;
    s.word = word_;
    s.primitive = primitive_;
    s.restore = restore_;
    s.dn = dn_;
    for (int i = 0; i < 3; i++) s.data[i] = data_[i];
    s.fpsr = fpsr_;
    s.frameLongs = frameLongs_;
    for (int i = 0; i <= kUnitData; i++) s.frame[i] = frame_[i];
    s.clocks = busy_;
}

bool Mc68881::loadState(const Mc68881State& s) {
    Fpu fpu;
    if (s.version != Mc68881State::VERSION || s.model != model_ || s.phase >= kPhases) return false;
    // stop() can bring the earlier FPSR back
    if (!Fpu::isStatus(s.fpsr) || !fpu.loadState(s.fpu)) return false;
    // The position in a transfer has to fit the command, because it is an index
    const Command c = fpu.decode(s.word);
    uint8_t list[8];
    const int count = isRegisters(c.transfer) ? fpu.registerList(c, s.dn, list) : 1;
    bool valid = s.vector == kNoException || isArithmeticVector(s.vector);
    // The dialog of a command starts only after the report of a pending exception
    const bool dialog = s.phase >= kConverting && s.phase <= kTransferOut;
    if (dialog && reportsExceptions(c.transfer) && fpu.pendingException()) valid = false;
    if (s.address > (model_ == FpuModel::MC68882)) valid = false;
    // Before the transfer of an operand from the FPU, or after the dialog. Another command may wait already.
    const bool converted = (s.phase == kConverting || s.phase == kRequest) && c.transfer == kOperandOut;
    if (s.clocks > kMaximumClocks) valid = false;
    if (s.clocks && (!s.fpu.used || (s.address && s.phase != kIdle && !converted))) valid = false;
    if (s.clocks && !converted && (s.phase == kException || s.phase > kCondition)) valid = false;
    if (!valid) return false;
    switch (s.phase) {
    case kRelease: valid = c.transfer == kOperandIn; break;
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
    case kSaveFrame:
    case kRestoreFrame:
        valid = (s.frameLongs == kIdleLongs + unitLongs() || s.frameLongs == kBusyLongs + unitLongs()) &&
                s.longs < s.frameLongs && !s.address;
        break;
    default: break;
    }
    if (!valid) return false;
    fpu_.loadState(s.fpu);
    phase_ = (Phase)s.phase;
    longs_ = s.longs;
    registers_ = s.registers;
    vector_ = s.vector;
    address_ = s.address;
    word_ = s.word;
    primitive_ = s.primitive;
    restore_ = s.restore;
    dn_ = s.dn;
    for (int i = 0; i < 3; i++) data_[i] = s.data[i];
    fpsr_ = s.fpsr;
    frameLongs_ = s.frameLongs;
    for (int i = 0; i <= kUnitData; i++) frame_[i] = s.frame[i];
    busy_ = timing_ ? s.clocks : 0;
    return true;
}

#if __cplusplus < 201703L
// Before C++17, odr-used static constexpr members need a definition outside the class
constexpr uint32_t Mc68881State::VERSION;
#endif

} // namespace m68k
