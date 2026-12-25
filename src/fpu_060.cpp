// yac68k: the FPU of the MC68060 (see yac68k/detail/fpu_060.h). UM: the M68060 User's Manual
#include "yac68k/detail/fpu_060.h"

#include "fpu_internal.h"
#include "fpu_onchip.h"
#include "fpu_registers.h"

namespace m68k {
namespace fpu {

using namespace detail;
using namespace onchip;

namespace {

// UM Table 6-11 (6-20). FSGLDIV and FSGLMUL are not in it and have times in Table 10-25, in contrast to Table 6-12 and
// page D-3
Support support(int operation) {
    return operation == kFint || operation == kFintrz ? kHardware : support040(operation);
}

bool isPacked(uint16_t word) {
    const int opclass = word >> 13, format = word >> 10 & 7;
    return (opclass == 2 && format == kPacked) || (opclass == 3 && (format == kPacked || format == kPackedDynamic));
}

// Whether the source operand is an FP register
bool isRegisterToRegister(uint16_t word) { return word >> 13 == 0; }

// ---- Two points that the manual leaves open. Only software for the chip can settle them.

// Whether the rounded result is stored although INEX traps. UM C-19 says that it is not "for opclass two", a source in
// memory or a data register. Table C-2 does not make a difference between that and two FP registers.
bool storesInexact(uint16_t word) { return isRegisterToRegister(word); }

// The operand of the EXCP state frame. word: the command word. source: the source operand, converted to extended
// precision. By the manual (UM C-18, C-19) the chip does not convert some sources in memory correctly: zeros,
// infinities, NANs and denormalized numbers in single and double precision, and long words with INEX; and it does not
// provide the operand for OVFL and UNFL. What it stores then is not described; here it is always the correct value.
Extended frameOperand(int vector, uint16_t word, Extended source) {
    const Extended none = {0, 0};
    if (vector == kVectorBsun) return none;                                                // there is no operand
    if (vector == kVectorUnsupportedType && word >> 13 == 2 && isPacked(word)) return none; // it was not read
    return source;
}

// ----

// unsupported: the operand is denormalized or unnormalized. Not for packed decimal
Extended loadOperand(int format, const uint32_t data[3], bool& unsupported) {
    Extended x;
    unsupported = false;
    switch (format) {
    case 0: return fromInteger((int32_t)data[0]);
    case 1:
        unsupported = !(data[0] & 0x7f800000) && (data[0] & 0x7fffff);
        return fromSingle(data[0]);
    case 2:
        x.signExp = (uint16_t)(data[0] >> 16);
        x.mant = (uint64_t)data[1] << 32 | data[2];
        unsupported = isUnsupported(x);
        return x;
    case 4: return fromInteger((int16_t)(data[0] >> 16));
    case 5:
        unsupported = !(data[0] & 0x7ff00000) && ((data[0] & 0xfffff) || data[1]);
        return fromDouble((uint64_t)data[0] << 32 | data[1]);
    default: return fromInteger((int8_t)(data[0] >> 24));
    }
}

// The multiplier takes the UNFL exception for a normalized result with the exponent $0000, although it is not too small
// (UM 6-31, C-17)
bool isFalseUnderflow(int base, Extended r) {
    return (base == kFmul || base == kFsglmul) && !(r.signExp & 0x7fff) && (r.mant & kTop);
}

} // namespace

void Fpu060::clearException() {
    pending_ = 0;
    operand_.signExp = 0;
    operand_.mant = 0;
}

void Fpu060::reset() {
    resetRegisters();
    clearException();
    frameFormat_ = 0;
    storesData_ = waits_ = false;
    before_.fpsr = before_.fpiar = 0;
    before_.used = false;
}

bool Fpu060::setControlRegisters(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar) {
    if (!validControlRegisters(fpcr, fpsr)) return false;
    fpcr_ = fpcr;
    fpsr_ = fpsr;
    fpiar_ = fpiar;
    used_ = true;
    return true;
}

bool Fpu060::validControlRegisters(uint32_t fpcr, uint32_t fpsr) { return isControl(fpcr) && isStatus(fpsr); }

bool Fpu060::resume(uint32_t fpcr, uint32_t fpsr, uint32_t fpiar, bool used, int pending, Extended operand,
                    bool waits) {
    if (!validControlRegisters(fpcr, fpsr)) return false;
    if (!used && (pending || (fpcr | fpsr | fpiar))) return false; // what writes them ends the state after reset
    if (pending) {
        if (pending < kVectorBsun || pending > kVectorUnsupportedType) return false;
        if (!waits && (pending == kVectorBsun || pending == kVectorDivideByZero)) return false; // restoreFrame()
    } else if (waits || operand.signExp || operand.mant) {
        return false;
    }
    reset();
    fpcr_ = fpcr;
    fpsr_ = fpsr;
    fpiar_ = fpiar;
    pending_ = (uint8_t)pending;
    used_ = used;
    operand_ = operand;
    waits_ = waits;
    return true;
}

Command Fpu060::decode(uint16_t word) const {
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

bool Fpu060::unimplementedAddress(const Command& c, bool immediate) {
    switch (c.transfer) {
    case kOperandIn:
    case kUnimplemented: return immediate && c.length == 12;
    case kControlIn: return immediate && c.length > 4;
    case kRegistersIn:
    case kRegistersOut: return c.dataRegister != kNoRegister;
    default: return false;
    }
}

bool Fpu060::readsOperand(const Command& c) { return c.transfer == kOperandIn && !isPacked(c.word); }

void Fpu060::trap(int vector, uint16_t word, Extended source, bool waits) {
    pending_ = (uint8_t)vector;
    waits_ = waits;
    operand_ = frameOperand(vector, word, source);
}

// What every instruction of opclass 0, 2 and 3 does first
void Fpu060::start(uint32_t address) {
    fpiar_ = address;
    used_ = true;
    fpsr_ &= ~(uint32_t)0xff00; // EXC
}

int Fpu060::execute(const Command& c, uint32_t address, uint32_t data[3]) {
    if (pending_) return pending_;
    if (c.transfer == kIllegal) return kVectorLineF;
    if (c.transfer == kRegistersIn || c.transfer == kRegistersOut) return kNoException; // not for execute()
    if (c.transfer == kControlIn || c.transfer == kControlOut) {
        remember();
        moveControl(c, data);
        return kNoException;
    }
    remember();
    start(address);
    if (c.transfer == kUnimplemented) {
        frameFormat_ = 2;
        return kVectorLineF;
    }
    if (c.transfer == kOperandOut) return store(c, data);
    if (isPacked(c.word)) { // the operand was not read
        const Extended none = {0, 0};
        frameFormat_ = 2;
        trap(kVectorUnsupportedType, c.word, none, false);
        return kVectorUnsupportedType;
    }
    operate(c, data);
    return kNoException;
}

void Fpu060::operate(const Command& c, const uint32_t data[3]) {
    const int operation = c.word & 0x7f, base = baseOperation(operation);
    const int n = c.word >> 7 & 7, format = c.word >> 10 & 7;
    const Extended dst = fp_[n];
    Extended src;
    bool unsupported;
    if (isRegisterToRegister(c.word)) {
        src = fp_[format];
        unsupported = isUnsupported(src);
    } else {
        src = loadOperand(format, data, unsupported);
    }
    if (unsupported || (readsDestination(base) && isUnsupported(dst))) {
        trap(kVectorUnsupportedType, c.word, src, true);
        return;
    }
    Context context = {(Rounding)(fpcr_ >> 4 & 3), precisionOf(operation, fpcr_), 0};
    Extended r = {0, 0};
    uint8_t codes = 0;
    bool writes = true;
    switch (base) {
    case kFmove: r = move(context, src); break;
    case kFint: r = integerPart(context, src); break;
    case kFintrz: r = truncate(context, src); break;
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
    if (isFalseUnderflow(base, r)) context.exc |= kUnfl;
    fpsr_ = withExceptions(fpsr_, context.exc);
    const uint8_t trapping = (uint8_t)(context.exc & (fpcr_ >> 8 | kOvfl | kUnfl));
    // The condition codes are set at the end of every operation (UM 6.1.3.1), also if the register is not modified. Not
    // with OVFL and UNFL: the software for them makes the result
    if (!(trapping & (kOvfl | kUnfl))) {
        if (writes) codes = conditionCodes(r);
        fpsr_ = (fpsr_ & 0x00ffffff) | (uint32_t)codes << 24;
    }
    if (writes && (!trapping || (!(trapping & ~(kInex2 | kInex1)) && storesInexact(c.word)))) fp_[n] = r;
    if (trapping) trap(vectorOf(trapping), c.word, src, true);
}

int Fpu060::store(const Command& c, uint32_t data[3]) {
    const int format = c.word >> 10 & 7;
    const Extended x = fp_[c.word >> 7 & 7];
    data[0] = data[1] = data[2] = 0;
    const bool packed = isPacked(c.word);
    frameFormat_ = packed ? 2 : 3;
    storesData_ = !packed && !isUnsupported(x);
    if (!storesData_) {
        trap(kVectorUnsupportedType, c.word, x, false);
        return kVectorUnsupportedType;
    }
    Context context = {(Rounding)(fpcr_ >> 4 & 3), kExtended, 0};
    switch (format) {
    case 0: data[0] = toInteger(context, x, 32); break;
    case 1: data[0] = toSingle(context, x); break;
    case 2: {
        const Extended r = toExtended(context, x);
        data[0] = (uint32_t)r.signExp << 16;
        data[1] = (uint32_t)(r.mant >> 32);
        data[2] = (uint32_t)r.mant;
        break;
    }
    case 4: data[0] = toInteger(context, x, 16) << 16; break;
    case 5: {
        const uint64_t r = toDouble(context, x);
        data[0] = (uint32_t)(r >> 32);
        data[1] = (uint32_t)r;
        break;
    }
    default: data[0] = toInteger(context, x, 8) << 24; break;
    }
    fpsr_ = withExceptions(fpsr_, context.exc);
    const uint8_t trapping = (uint8_t)(context.exc & (fpcr_ >> 8 | kOvfl | kUnfl));
    if (!trapping) return kNoException;
    const int vector = vectorOf(trapping);
    trap(vector, c.word, x, false);
    return vector;
}

void Fpu060::remember() {
    before_.fpsr = fpsr_;
    before_.fpiar = fpiar_;
    before_.used = used_;
}

int Fpu060::registerList(const Command& c, uint32_t dn, uint8_t list[8]) {
    remember();
    return FpuRegisters::registerList(c, dn, list);
}

void Fpu060::undoStore() {
    fpsr_ = before_.fpsr;
    fpiar_ = before_.fpiar;
    used_ = before_.used;
    clearException();
}

int Fpu060::condition(uint16_t predicate, uint32_t address, bool& result) {
    if (pending_) return pending_;
    remember();
    used_ = true;
    if (!evaluate(predicate, result) || !(fpcr_ >> 8 & kBsun)) return kNoException;
    fpiar_ = address;
    const Extended none = {0, 0};
    trap(kVectorBsun, 0, none, true);
    return kVectorBsun;
}

int Fpu060::unimplementedCondition(uint32_t address) {
    if (pending_) return pending_;
    remember();
    fpiar_ = address;
    used_ = true;
    frameFormat_ = 2;
    return kVectorLineF;
}

// ---- State frames (UM 6.7). The first long word has the sign and exponent of the operand in its upper half, the
// format in bits 15-8, and the exception in bits 2-0, as its vector - 48 (Figure 6-11)

namespace {

enum FrameFormat : uint32_t { kFrameNull = 0x00, kFrameIdle = 0x60, kFrameException = 0xe0 };

} // namespace

void Fpu060::saveFrame(uint32_t frame[kFrameLength]) const {
    frame[0] = (pending_ ? kFrameException : used_ ? kFrameIdle : kFrameNull) << 8;
    if (pending_) frame[0] |= (uint32_t)operand_.signExp << 16 | (uint32_t)(pending_ - kVectorBsun);
    frame[1] = (uint32_t)(operand_.mant >> 32); // 0 if nothing is pending
    frame[2] = (uint32_t)operand_.mant;
}

int Fpu060::frameLength(uint32_t first) {
    const uint32_t format = first >> 8 & 0xff;
    return format == kFrameNull || format == kFrameIdle || format == kFrameException ? kFrameLength : 0;
}

void Fpu060::restoreFrame(const uint32_t frame[kFrameLength]) {
    const uint32_t format = frame[0] >> 8 & 0xff;
    if (format == kFrameNull) {
        reset();
        return;
    }
    used_ = true;
    clearException();
    if (format != kFrameException) return;
    pending_ = (uint8_t)(kVectorBsun + (frame[0] & 7));
    waits_ = pending_ == kVectorBsun || pending_ == kVectorDivideByZero;
    operand_.signExp = (uint16_t)(frame[0] >> 16);
    operand_.mant = (uint64_t)frame[1] << 32 | frame[2];
}

} // namespace fpu
} // namespace m68k
