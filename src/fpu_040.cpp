// yac68k: the FPU of the MC68040 (see yac68k/detail/fpu_040.h). UM: the M68040 User's Manual
#include "yac68k/detail/fpu_040.h"

#include "fpu_internal.h"
#include "fpu_registers.h"

namespace m68k {
namespace fpu {

using namespace detail;

namespace {

const int kPacked = 3, kPackedDynamic = 7; // formats
const uint8_t kFirstUnsupportedTag = kTagDenormalized;

// Bits 6-0 of the command word
enum { kFmove = 0x00, kFsqrt = 0x04, kFabs = 0x18, kFneg = 0x1a, kFdiv = 0x20, kFadd = 0x22, kFmul = 0x23,
       kFsgldiv = 0x24, kFsglmul = 0x27, kFsub = 0x28, kFcmp = 0x38, kFtst = 0x3a };

enum Support : uint8_t { kNone, kSoftware, kHardware };

// For $00 to $3F: UM Table 9-10, and PRM Table 5-1. FSGLDIV and FSGLMUL are in the hardware by both, in contrast to
// UM Table 9-11. A code that is not an instruction of the MC68881 is not one here either (UM 9-20).
Support support(int operation) {
    static const uint8_t kSupport[64] = {
        2, 1, 1, 1, 2, 0, 1, 0, 1, 1, 1, 0, 1, 1, 1, 1, // FMOVE, FSQRT
        1, 1, 1, 0, 1, 1, 1, 0, 2, 1, 2, 0, 1, 1, 1, 1, // FABS, FNEG
        2, 1, 2, 2, 2, 1, 1, 2, 2, 0, 0, 0, 0, 0, 0, 0, // FDIV, FADD, FMUL, FSGLDIV, FSGLMUL, FSUB
        1, 1, 1, 1, 1, 1, 1, 1, 2, 0, 2, 0, 0, 0, 0, 0, // FCMP, FTST
    };
    if (operation < 0x40) return (Support)kSupport[operation];
    // With rounding to single (bit 2 clear) or double precision: FSMOVE and FSSQRT are $40 and $41, the others have
    // bit 6 set in the code of the operation
    switch (operation & ~4) {
    case 0x40:
    case 0x41:
    case 0x58:
    case 0x5a:
    case 0x60:
    case 0x62:
    case 0x63:
    case 0x68: return kHardware;
    default: return kNone;
    }
}

// The operation without the forced precision
int baseOperation(int operation) {
    if (operation < 0x40) return operation;
    operation &= ~0x44;
    return operation == 1 ? kFsqrt : operation;
}

Precision precisionOf(int operation, uint32_t fpcr) {
    if (operation < 0x40) return (Precision)(fpcr >> 6 & 3);
    return operation & 4 ? kDouble : kSingle;
}

// Whether the instruction reads the destination register: FADD and so on, FCMP, and FMOD, FREM, FSCALE
bool readsDestination(int base) { return (base >= 0x20 && base <= 0x28) || base == kFcmp; }

// The operations that end in the write-back unit, with E3 for OVFL, UNFL and INEX2 (UM 9-42). FSGLDIV and FSGLMUL are
// not named there; as forms of FDIV and FMUL they are included.
bool usesWriteBack(int base) { return base == kFsqrt || (base >= 0x20 && base <= 0x28); }

OperandTag tagOf(Extended x) {
    const int exp = x.signExp & 0x7fff;
    if (exp == kMaxExp) return (x.mant & ~kTop) ? kTagNan : kTagInfinity;
    if (x.mant & kTop) return kTagNormalized;
    return x.mant || exp ? kTagDenormalized : kTagZero; // a mantissa of 0 with another exponent is unnormalized
}

// A denormalized single or double: sign, exponent 0, and the fraction from bit 62 on (UM Figure 9-9)
Extended shortDenormalized(uint32_t high, uint64_t fraction) { return pack((high >> 31) != 0, 0, fraction); }

// The source operand as the state frame has it. Not for packed decimal
Extended loadOperand(int format, const uint32_t data[3], uint8_t& tag) {
    Extended x;
    switch (format) {
    case 0: x = fromInteger((int32_t)data[0]); break;
    case 1:
        if (!(data[0] & 0x7f800000) && (data[0] & 0x7fffff)) {
            tag = kTagShortDenormalized;
            return shortDenormalized(data[0], (uint64_t)(data[0] & 0x7fffff) << 40);
        }
        x = fromSingle(data[0]);
        break;
    case 2:
        x.signExp = (uint16_t)(data[0] >> 16);
        x.mant = (uint64_t)data[1] << 32 | data[2];
        break;
    case 4: x = fromInteger((int16_t)(data[0] >> 16)); break;
    case 5: {
        const uint64_t v = (uint64_t)data[0] << 32 | data[1];
        const uint64_t fraction = v & 0xfffffffffffff;
        if (!(data[0] & 0x7ff00000) && fraction) {
            tag = kTagShortDenormalized;
            return shortDenormalized(data[0], fraction << 11);
        }
        x = fromDouble(v);
        break;
    }
    default: x = fromInteger((int8_t)(data[0] >> 24)); break;
    }
    tag = tagOf(x);
    return x;
}

// CMDREG1B for opclasses 0 and 2: the command word, with FSQRT as $05 (UM 9-42). $04 of FMOVECR is an offset
uint16_t commandForFrame(uint16_t word) {
    const bool rom = word >> 10 == (2 << 3 | kPackedDynamic);
    return (word & 0x7f) == kFsqrt && !rom ? (uint16_t)(word | 1) : word;
}

// CMDREG3B from CMDREG1B: bit 2 of the operation moves to bit 5, and bits 5-3 move down (UM Figure 9-11)
uint16_t writeBackCommand(uint16_t cmdreg1b) {
    return (uint16_t)((cmdreg1b & 0x3c3) | (cmdreg1b & 4) << 3 | (cmdreg1b & 0x38) >> 1);
}

// Field by field: compilers turn an assignment of TrapState() into a call of a library function
void clear(TrapState& s) {
    s.cmdreg1b = s.cmdreg3b = 0;
    s.stag = s.dtag = 0;
    s.e1 = s.e3 = s.t = false;
    s.etemp.signExp = s.fptemp.signExp = s.wbtemp.signExp = 0;
    s.etemp.mant = s.fptemp.mant = s.wbtemp.mant = 0;
    s.wbte15 = s.wbtm66 = s.guard = s.round = s.sticky = false;
    s.fpiarcu = 0;
    s.cuSavepc = 0;
}

void copy(TrapState& to, const TrapState& s) {
    to.cmdreg1b = s.cmdreg1b;
    to.cmdreg3b = s.cmdreg3b;
    to.stag = s.stag;
    to.dtag = s.dtag;
    to.e1 = s.e1;
    to.e3 = s.e3;
    to.t = s.t;
    to.etemp = s.etemp;
    to.fptemp = s.fptemp;
    to.wbtemp = s.wbtemp;
    to.wbte15 = s.wbte15;
    to.wbtm66 = s.wbtm66;
    to.guard = s.guard;
    to.round = s.round;
    to.sticky = s.sticky;
    to.fpiarcu = s.fpiarcu;
    to.cuSavepc = s.cuSavepc;
}

} // namespace

void Fpu040::reset() {
    resetRegisters();
    clear(state_);
    trap_ = kFrameNull;
    pending_ = 0;
    storesData_ = false;
    before_.fpsr = before_.fpiar = 0;
    before_.used = false;
    before_.trap = kFrameNull;
    clear(before_.state);
}

Command Fpu040::decode(uint16_t word) const {
    const int opclass = word >> 13, format = word >> 10 & 7;
    Command c = {word, kIllegal, 0, kEaAny, kNoRegister, false};
    if (opclass != 0 && opclass != 2) {
        c.transfer = kNoTransfer;
        decodeWord(c);
        return c;
    }
    const bool rom = opclass == 2 && format == 7; // FMOVECR
    const Support s = rom ? kSoftware : support(word & 0x7f);
    if (s == kNone) return c;
    const bool operand = opclass == 2 && !rom;
    c.transfer = s == kSoftware ? kUnimplemented : operand ? kOperandIn : kNoTransfer;
    if (operand) {
        c.length = formatLength(format);
        c.ea = c.length > 4 ? kEaMemory : kEaData;
    }
    return c;
}

// The exceptions of exc that trap: enabled ones, and those that always do
uint8_t Fpu040::enabled(uint8_t exc, uint8_t always) const { return (uint8_t)(exc & (fpcr_ >> 8 | always)); }

// post: the exception is taken now, so T is set. It is pending all the same, until FSAVE
void Fpu040::trap(FrameKind frame, int vector, bool post) {
    trap_ = frame;
    pending_ = (uint8_t)vector;
    state_.fpiarcu = fpiar_;
    state_.t = post;
}

void Fpu040::remember() {
    before_.fpsr = fpsr_;
    before_.fpiar = fpiar_;
    before_.used = used_;
    before_.trap = trap_;
    if (trap_ != kFrameNull) copy(before_.state, state_);
}

int Fpu040::registerList(const Command& c, uint32_t dn, uint8_t list[8]) {
    remember();
    return FpuRegisters::registerList(c, dn, list);
}

bool Fpu040::setControlRegisters(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    if (!isControl(fpcr) || !isStatus(fpsr)) return false;
    fpcr_ = fpcr;
    fpsr_ = fpsr;
    fpiar_ = fpiar;
    used_ = true;
    if (!pending_) trap_ = kFrameNull;
    return true;
}

int Fpu040::execute(const Command& c, uint32_t address, uint32_t data[3]) {
    if (pending_) return pending_;
    if (c.transfer == kIllegal) return kVectorLineF;
    if (c.transfer == kRegistersIn || c.transfer == kRegistersOut) return kNoException; // not for execute()
    if (c.transfer == kOperandOut || c.transfer == kControlOut || c.transfer == kUnimplemented) remember();
    if (c.transfer == kControlIn || c.transfer == kControlOut) {
        moveControl(c, data);
        // A frame that nobody saved is no longer that of the last instruction (UM 9-39). It must not stay when FPCR or
        // FPSR changes: FSAVE and FRESTORE could then find an exception in it that was not pending before.
        if (c.transfer == kControlIn) trap_ = kFrameNull;
        return kNoException;
    }
    fpiar_ = address;
    used_ = true;
    trap_ = kFrameNull; // a frame of an unimplemented instruction that nobody saved
    fpsr_ &= ~(uint32_t)0xff00; // the start of an operation clears EXC (UM 9-5)
    if (c.transfer == kUnimplemented) return unimplemented(c, data);
    if (c.transfer == kOperandOut) return store(c, data);
    operate(c, data);
    return kNoException;
}

// The operands of opclasses 0 and 2 to state_
void Fpu040::captureOperands(const Command& c, const uint32_t data[3]) {
    clear(state_);
    state_.cmdreg1b = commandForFrame(c.word);
    const int format = c.word >> 10 & 7;
    const bool fromMemory = (c.word & 0x4000) != 0;
    if (fromMemory && format == kPackedDynamic) return; // FMOVECR has no operand
    const bool destination = readsDestination(baseOperation(c.word & 0x7f));
    const Extended dst = fp_[c.word >> 7 & 7];
    if (destination) state_.dtag = tagOf(dst);
    if (fromMemory && format == kPacked) {
        // The destination operand stays in its register (UM 9-23). The other fields are undefined; 0 here
        state_.fptemp.mant = data[0];
        state_.etemp.mant = (uint64_t)data[1] << 32 | data[2];
        return;
    }
    if (fromMemory) {
        state_.etemp = loadOperand(format, data, state_.stag);
    } else {
        state_.etemp = fp_[format];
        state_.stag = tagOf(state_.etemp);
    }
    if (destination) state_.fptemp = dst;
}

int Fpu040::unimplemented(const Command& c, const uint32_t data[3]) {
    captureOperands(c, data);
    // UM 9-42: E1 says that the source is packed. Table 9-16 has "always 1"
    state_.e1 = c.word >> 10 == (2 << 3 | kPacked);
    trap(kFrameUnimplemented, kNoException, false);
    return kVectorLineF;
}

void Fpu040::operate(const Command& c, const uint32_t data[3]) {
    captureOperands(c, data);
    const bool packed = c.word >> 10 == (2 << 3 | kPacked);
    if (packed || state_.stag >= kFirstUnsupportedTag || state_.dtag >= kFirstUnsupportedTag) {
        state_.e1 = true;
        trap(kFrameBusy, kVectorUnsupportedType, false);
        return;
    }
    const int operation = c.word & 0x7f, base = baseOperation(operation);
    const int n = c.word >> 7 & 7;
    const Extended src = state_.etemp, dst = fp_[n];
    Intermediate exact = {false, 0, 0, 0, 64};
    Context context = {(Rounding)(fpcr_ >> 4 & 3), precisionOf(operation, fpcr_), 0};
    context.intermediate = &exact;
    Extended r = {0, 0};
    uint8_t codes = 0;
    bool writes = true;
    switch (base) {
    case kFmove: r = move(context, src); break;
    case kFsqrt: r = fpu::sqrt(context, src); break;
    case kFabs: r = absolute(context, src); break;
    case kFneg: r = negate(context, src); break;
    case kFdiv: r = fpu::div(context, dst, src); break;
    case kFadd: r = add(context, dst, src); break;
    case kFmul: r = mul(context, dst, src); break;
    case kFsgldiv: r = singleDiv(context, dst, src); break;
    case kFsglmul: r = singleMul(context, dst, src); break;
    case kFsub: r = sub(context, dst, src); break;
    case kFcmp:
        codes = compare(context, dst, src);
        writes = false;
        break;
    default: // FTST
        codes = test(context, src);
        writes = false;
        break;
    }
    fpsr_ = withExceptions(fpsr_, context.exc);
    const uint8_t trapping = enabled(context.exc, kOvfl | kUnfl);
    // Only an inexact result is stored although the instruction traps (UM 9-37)
    if (!(trapping & ~(kInex2 | kInex1))) {
        if (writes) {
            codes = conditionCodes(r);
            fp_[n] = r;
        }
        fpsr_ = (fpsr_ & 0x00ffffff) | (uint32_t)codes << 24;
    }
    if (!trapping) return;
    const int vector = vectorOf(trapping);
    if (!(trapping & (kOvfl | kUnfl | kInex2))) { // SNAN, OPERR, DZ: the operands are what the handler needs
        state_.e1 = true;
        trap(kFrameUnimplemented, vector, false);
        return;
    }
    captureResult(exact, context, usesWriteBack(base));
    trap(state_.e3 ? kFrameBusy : kFrameUnimplemented, vector, false);
}

int Fpu040::store(const Command& c, uint32_t data[3]) {
    const int format = c.word >> 10 & 7;
    const Extended x = fp_[c.word >> 7 & 7];
    data[0] = data[1] = data[2] = 0;
    clear(state_);
    state_.cmdreg1b = c.word;
    state_.etemp = x;
    state_.stag = tagOf(x);
    state_.e1 = true;
    if (format == kPacked || format == kPackedDynamic || state_.stag >= kFirstUnsupportedTag) {
        storesData_ = false;
        trap(kFrameBusy, kVectorUnsupportedType, true);
        return kVectorUnsupportedType;
    }
    Intermediate exact = {false, 0, 0, 0, 64};
    Context context = {(Rounding)(fpcr_ >> 4 & 3), kExtended, 0};
    context.intermediate = &exact;
    int bits = 0; // of an integer
    switch (format) {
    case 0: bits = 32; break;
    case 1: data[0] = toSingle(context, x); break;
    case 2: {
        const Extended r = toExtended(context, x);
        data[0] = (uint32_t)r.signExp << 16;
        data[1] = (uint32_t)(r.mant >> 32);
        data[2] = (uint32_t)r.mant;
        break;
    }
    case 4: bits = 16; break;
    case 5: {
        const uint64_t r = toDouble(context, x);
        data[0] = (uint32_t)(r >> 32);
        data[1] = (uint32_t)r;
        break;
    }
    default: bits = 8; break;
    }
    uint8_t always = kOvfl | kUnfl;
    if (bits) {
        const uint32_t v = toInteger(context, x, bits);
        data[0] = v << (32 - bits);
        // The largest negative integer is an operand error of its own (UM 9-30), which software corrects
        if (data[0] == 0x80000000 && state_.stag != kTagNan) context.exc |= kOperr;
        always |= kSnan | kOperr;
    }
    fpsr_ = withExceptions(fpsr_, context.exc);
    const uint8_t trapping = enabled(context.exc, always);
    storesData_ = !(bits && (trapping & (kSnan | kOperr)));
    if (!trapping) return kNoException;
    const int vector = vectorOf(trapping);
    if (bits) {
        if (vector == kVectorInexact) state_.fptemp = x; // before rounding to an integer it is the number itself
    } else if (vector != kVectorSignalingNan) {
        captureResult(exact, context, false);
    }
    trap(kFrameUnimplemented, vector, true);
    return vector;
}

// The intermediate result of an overflow, underflow or inexact result (UM Table 9-16): after an overflow the mantissa
// is rounded, otherwise it is exact
void Fpu040::captureResult(const Intermediate& exact, const Context& c, bool writeBack) {
    U128 m = {exact.hi, exact.lo};
    int exp = exact.exp;
    if (c.exc & kOvfl) {
        if (exact.bits < 64 && m.lo) m.hi |= 1; // roundMantissa() does not look at m.lo then
        m.hi = roundMantissa(c.rounding, exact.bits, exact.sign, exp, m);
        m.lo = 0;
    }
    const Extended x = pack(exact.sign, exp & 0x7fff, m.hi);
    if (!writeBack) {
        state_.e1 = true;
        state_.fptemp = x; // the exponent is that of the operand, so 15 bits are enough
        return;
    }
    state_.cmdreg3b = writeBackCommand(state_.cmdreg1b);
    state_.cmdreg1b = 0;
    state_.e3 = true;
    state_.wbtemp = x;
    // Bit 15 of the exponent. UM 9-45 has 0 for every overflow, also for an exponent of $8000 and more
    state_.wbte15 = !(c.exc & kOvfl) && exp < 0;
    state_.guard = (m.lo >> 63) != 0;
    state_.round = (m.lo >> 62 & 1) != 0;
    state_.sticky = (m.lo << 2) != 0;
}

void Fpu040::undoStore() {
    fpsr_ = before_.fpsr;
    fpiar_ = before_.fpiar;
    used_ = before_.used;
    trap_ = before_.trap; // of an unimplemented instruction, or none: with a pending exception nothing is executed
    if (trap_ != kFrameNull) copy(state_, before_.state);
    pending_ = 0;
}

void Fpu040::frameSaved() {
    trap_ = kFrameNull;
    pending_ = 0;
}

int Fpu040::condition(uint16_t predicate, bool& result) {
    if (pending_) return pending_;
    remember();
    trap_ = kFrameNull;
    if (!evaluate(predicate, result) || !(fpcr_ >> 8 & kBsun)) return kNoException;
    // Nothing in the frame is of use to the handler (UM 9-26), but FSAVE has to end the exception
    clear(state_);
    state_.e1 = true;
    trap(kFrameUnimplemented, kVectorBsun, false);
    return kVectorBsun;
}

} // namespace fpu
} // namespace m68k
