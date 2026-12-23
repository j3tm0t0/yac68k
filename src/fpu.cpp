// yac68k: registers and command words of the MC68881 (see yac68k/detail/fpu.h)
#include "yac68k/detail/fpu.h"

#include "fpu_arith.h"
#include "fpu_clocks.h"

namespace m68k {
namespace fpu {

namespace {

// The bits that exist. The others read as zero and ignore writes (UM 4-68).
const uint32_t kFpcrBits = 0x0000fff0;
const uint32_t kFpsrBits = 0x0ffffff8;

// All enable bits except BSUN: an arithmetic instruction can cause an exception
const uint32_t kArithmeticEnables = 0x7f00;

// Bits 12-10 of the command word as a list of control registers
enum { kSelectFpcr = 4, kSelectFpsr = 2, kSelectFpiar = 1 };

// An empty list means FPIAR (UM 4-127)
int controlList(uint16_t word) {
    const int list = word >> 10 & 7;
    return list ? list : kSelectFpiar;
}

// The operation for bits 5-0 of the command word (UM Table 4-13). The manual calls the codes that are not in its list
// redundant with valid ones, without telling which. A guess, not confirmed on a chip: the next lower valid code.
const uint8_t kOperations[64] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x04, 0x06, 0x06, // $05 as FSQRT, $07 as FLOGNP1
    0x08, 0x09, 0x0a, 0x0a, 0x0c, 0x0d, 0x0e, 0x0f, // $0B as FATAN
    0x10, 0x11, 0x12, 0x12, 0x14, 0x15, 0x16, 0x16, // $13 as FTENTOX, $17 as FLOG2
    0x18, 0x19, 0x1a, 0x1a, 0x1c, 0x1d, 0x1e, 0x1f, // $1B as FNEG
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
    0x28, 0x28, 0x28, 0x28, 0x28, 0x28, 0x28, 0x28, // $29-$2F as FSUB
    0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, // FSINCOS, with the register of the cosine
    0x38, 0x38, 0x3a, 0x3a, 0x3a, 0x3a, 0x3a, 0x3a, // $39 as FCMP, $3B-$3F as FTST
};

} // namespace

void Fpu::reset() {
    for (Extended& x : fp_) { // non-signaling NANs (UM 2-1)
        x.signExp = 0x7fff;
        x.mant = ~(uint64_t)0;
    }
    fpcr_ = fpsr_ = fpiar_ = 0;
    exceptional_ = fp_[0];
    pending_ = used_ = false;
    clocks_ = arithmeticUnitClocks_ = 0;
    plainMove_ = false;
}

Command Fpu::decode(uint16_t word) const {
    // Indexed by the source or destination format (UM Tables 4-14 and 4-15): L, S, X, P, W, D, B, P with Dn
    static const uint8_t kLength[8] = {4, 4, 12, 12, 2, 8, 1, 12};
    Command c = {word, kNoTransfer, 0, kEaAny, kNoRegister, (fpcr_ & kArithmeticEnables) != 0};
    const int format = word >> 10 & 7;
    const bool out = (word & 0x2000) != 0;
    switch (word >> 13) {
    case 0: // FP register to FP register
        if (word & 0x40) c.transfer = kIllegal;
        break;
    case 2: // operand to FP register
        if (format == 7) break; // FMOVECR
        if (word & 0x40) {
            c.transfer = kIllegal;
            break;
        }
        c.transfer = kOperandIn;
        c.length = kLength[format];
        c.ea = c.length > 4 ? kEaMemory : kEaData;
        break;
    case 3: // FMOVE to memory or a data register
        c.transfer = kOperandOut;
        c.length = kLength[format];
        c.ea = c.length > 4 ? kEaMemoryAlterable : kEaDataAlterable;
        if (format == 7) c.dataRegister = word >> 4 & 7;
        break;
    case 4:
    case 5: { // control registers (UM Table 4-17)
        const int list = controlList(word);
        const int count = (list >> 2) + (list >> 1 & 1) + (list & 1);
        c.transfer = out ? kControlOut : kControlIn;
        c.length = (uint8_t)(4 * count);
        if (count > 1) {
            c.ea = out ? kEaMemoryAlterable : kEaMemory;
        } else if (list == kSelectFpiar) {
            c.ea = out ? kEaAlterable : kEaAny;
        } else {
            c.ea = out ? kEaDataAlterable : kEaData;
        }
        c.passAddress = false;
        break;
    }
    case 6:
    case 7: // FMOVEM of FP registers (UM Table 4-18)
        c.transfer = out ? kRegistersOut : kRegistersIn;
        c.length = 12;
        c.ea = out ? kEaControlAlterable : kEaControl;
        if (word & 0x800) c.dataRegister = word >> 4 & 7;
        c.passAddress = false;
        break;
    default: // 1: undefined
        c.transfer = kIllegal;
        break;
    }
    if (c.transfer == kIllegal) c.passAddress = true; // the primitive for the exception asks for it (UM 7-16)
    return c;
}

// Sets EXC to exc, collects it in AEXC, and returns the vector of the exception to take, or 0
int Fpu::raise(uint8_t exc) {
    uint32_t accrued = 0;
    if (exc & (kBsun | kSnan | kOperr)) accrued |= 0x80;
    if (exc & kOvfl) accrued |= 0x40;
    if ((exc & kUnfl) && (exc & kInex2)) accrued |= 0x20;
    if (exc & kDz) accrued |= 0x10;
    if (exc & (kInex1 | kInex2 | kOvfl)) accrued |= 0x08;
    fpsr_ = (fpsr_ & ~(uint32_t)0xff00) | (uint32_t)exc << 8 | accrued;

    return enabledException();
}

// The exception in EXC with the highest priority that is enabled (UM 6-18, 6-19)
int Fpu::enabledException() const {
    uint8_t exc = (uint8_t)(fpsr_ >> 8);
    if (exc & kOvfl) exc |= kInex2; // an overflow also causes the inexact exception, without INEX2 in EXC (UM 6-17)
    const uint8_t enabled = (uint8_t)(exc & fpcr_ >> 8);
    if (enabled & kBsun) return kVectorBsun;
    if (enabled & kSnan) return kVectorSignalingNan;
    if (enabled & kOperr) return kVectorOperandError;
    if (enabled & kOvfl) return kVectorOverflow;
    if (enabled & kUnfl) return kVectorUnderflow;
    if (enabled & kDz) return kVectorDivideByZero;
    return enabled ? kVectorInexact : kNoException;
}

Extended Fpu::load(Context& c, int format, const uint32_t data[3]) const {
    switch (format) {
    case 0: return fromInteger((int32_t)data[0]);
    case 1: return fromSingle(data[0]);
    case 2: {
        const Extended x = {(uint16_t)(data[0] >> 16), (uint64_t)data[1] << 32 | data[2]};
        return x;
    }
    case 3: return fromPacked(c, data);
    case 4: return fromInteger((int16_t)(data[0] >> 16));
    case 5: return fromDouble((uint64_t)data[0] << 32 | data[1]);
    default: return fromInteger((int8_t)(data[0] >> 24));
    }
}

void Fpu::store(Context& c, uint16_t word, uint32_t dn, uint32_t data[3]) const {
    const Extended x = fp_[word >> 7 & 7];
    const int format = word >> 10 & 7;
    switch (format) {
    case 0: data[0] = toInteger(c, x, 32); break;
    case 1: data[0] = toSingle(c, x); break;
    case 2: {
        const Extended r = toExtended(c, x);
        data[0] = (uint32_t)r.signExp << 16;
        data[1] = (uint32_t)(r.mant >> 32);
        data[2] = (uint32_t)r.mant;
        break;
    }
    case 4: data[0] = toInteger(c, x, 16) << 16; break;
    case 5: {
        const uint64_t r = toDouble(c, x);
        data[0] = (uint32_t)(r >> 32);
        data[1] = (uint32_t)r;
        break;
    }
    case 6: data[0] = toInteger(c, x, 8) << 24; break;
    default: { // 3 and 7: packed decimal, the k-factor is a signed number of 7 bits
        const int k = (int)((format == 7 ? dn : word) & 0x7f);
        toPacked(c, x, k < 64 ? k : k - 128, data);
        break;
    }
    }
}

// The arithmetic instructions: fp_[n] is the destination. format and data: where src comes from, for the execution time
void Fpu::operate(Context& c, int operation, int n, Extended src, int format, const uint32_t data[3]) {
    const Extended dst = fp_[n];
    Extended r = {0, 0}, cosine = {0, 0};
    uint8_t quotient = (uint8_t)(fpsr_ >> 16);
    uint8_t codes = 0;
    bool store = true;
    switch (operation) {
    case 0x00: r = move(c, src); break;
    case 0x01: r = integerPart(c, src); break;
    case 0x02: r = fpu::sinh(c, src); break;
    case 0x03: r = truncate(c, src); break;
    case 0x04: r = fpu::sqrt(c, src); break;
    case 0x06: r = lognp1(c, src); break;
    case 0x08: r = etoxm1(c, src); break;
    case 0x09: r = fpu::tanh(c, src); break;
    case 0x0a: r = fpu::atan(c, src); break;
    case 0x0c: r = fpu::asin(c, src); break;
    case 0x0d: r = fpu::atanh(c, src); break;
    case 0x0e: r = fpu::sin(c, src); break;
    case 0x0f: r = fpu::tan(c, src); break;
    case 0x10: r = etox(c, src); break;
    case 0x11: r = twotox(c, src); break;
    case 0x12: r = tentox(c, src); break;
    case 0x14: r = logn(c, src); break;
    case 0x15: r = fpu::log10(c, src); break;
    case 0x16: r = fpu::log2(c, src); break;
    case 0x18: r = absolute(c, src); break;
    case 0x19: r = fpu::cosh(c, src); break;
    case 0x1a: r = negate(c, src); break;
    case 0x1c: r = fpu::acos(c, src); break;
    case 0x1d: r = fpu::cos(c, src); break;
    case 0x1e: r = getExponent(c, src); break;
    case 0x1f: r = getMantissa(c, src); break;
    case 0x20: r = fpu::div(c, dst, src); break;
    case 0x21: r = fpu::remainder(c, dst, src, false, quotient); break;
    case 0x22: r = add(c, dst, src); break;
    case 0x23: r = mul(c, dst, src); break;
    case 0x24: r = singleDiv(c, dst, src); break;
    case 0x25: r = fpu::remainder(c, dst, src, true, quotient); break;
    case 0x26: r = scale(c, dst, src); break;
    case 0x27: r = singleMul(c, dst, src); break;
    case 0x28: r = sub(c, dst, src); break;
    case 0x38:
        codes = compare(c, dst, src);
        store = false;
        break;
    case 0x3a:
        codes = test(c, src);
        store = false;
        break;
    default: sincos(c, src, r, cosine); break; // 0x30-0x37
    }
    const Operand source = classifySource(format, data, src), destination = classify(dst);
    clocks_ = inputClocks(format, source, hasTwoOperands(operation) ? &destination : nullptr) +
              operationClocks(operation, destination, source, src, r, c);
    arithmeticUnitClocks_ = fpu::arithmeticUnitClocks(operation, format, clocks_);
    const bool real = format == kFromRegister || format == 1 || format == 2 || format == 5;
    plainMove_ = operation == 0 && real && c.precision == kExtended && isOrdinary(source);
    // With one of these exceptions enabled the instruction ends without a result (UM 6-7, 6-8, 6-13)
    if (c.exc & (kSnan | kOperr | kDz) & fpcr_ >> 8) return;
    if (store) {
        codes = conditionCodes(r);
        if (operation >= 0x30) fp_[operation & 7] = cosine; // first, so that the sine stays in the same register
        fp_[n] = r;
    }
    fpsr_ = (fpsr_ & 0x0000ffff) | (uint32_t)codes << 24 | (uint32_t)quotient << 16;
}

// source: of the instruction
void Fpu::keepExceptional(const Context& c, Extended source) {
    if (c.exc) exceptional_ = c.exc & (kOvfl | kUnfl) ? c.exceptional : source;
}

int Fpu::execute(const Command& c, uint32_t address, uint32_t dn, uint32_t data[3]) {
    clocks_ = arithmeticUnitClocks_ = 0;
    plainMove_ = false;
    if (c.transfer == kControlIn || c.transfer == kControlOut) {
        moveControl(c, data);
        return kNoException;
    }
    if (c.transfer == kRegistersIn || c.transfer == kRegistersOut) return kNoException; // not for execute()
    if (const int vector = pendingException()) return vector;
    if (c.passAddress) fpiar_ = address;
    if (c.transfer == kIllegal) return kVectorLineF;
    used_ = true;
    pending_ = false; // it can only be one that is not enabled any more
    Context context = {(Rounding)(fpcr_ >> 4 & 3), (Precision)(fpcr_ >> 6 & 3), 0};
    if (c.transfer == kOperandOut) {
        data[0] = data[1] = data[2] = 0;
        store(context, c.word, dn, data);
        clocks_ = outputClocks(c.word >> 10 & 7, fp_[c.word >> 7 & 7], context);
        arithmeticUnitClocks_ = arithmeticUnitOutputClocks(c.word >> 10 & 7, clocks_);
        keepExceptional(context, fp_[c.word >> 7 & 7]);
        return raise(context.exc);
    }
    const int n = c.word >> 7 & 7;
    const int format = c.word >> 10 & 7;
    if (c.transfer == kOperandIn) {
        const Extended src = load(context, format, data);
        operate(context, kOperations[c.word & 0x3f], n, src, format, data);
        keepExceptional(context, src);
    } else if (c.word & 0x4000) { // FMOVECR
        fp_[n] = romConstant(context, c.word & 0x7f);
        clocks_ = constantClocks(context.precision);
        arithmeticUnitClocks_ = arithmeticUnitConstantClocks(clocks_);
        fpsr_ = (fpsr_ & 0x00ffffff) | (uint32_t)conditionCodes(fp_[n]) << 24;
        keepExceptional(context, fp_[n]);
    } else {
        const Extended src = fp_[format];
        operate(context, kOperations[c.word & 0x3f], n, src, kFromRegister, data);
        keepExceptional(context, src);
    }
    pending_ = raise(context.exc) != kNoException;
    return kNoException;
}

int Fpu::condition(uint16_t predicate, uint32_t address, bool& result) {
    if (const int vector = pendingException()) return vector;
    pending_ = false;
    used_ = true;
    // Only BSUN can change (UM 4-28), and it is not cleared
    Context c = {kToNearest, kExtended, 0};
    result = fpu::condition(c, predicate & 0x1f, (uint8_t)(fpsr_ >> 24));
    if (!c.exc) return kNoException;
    const uint32_t accruedAndCodes = fpsr_;
    raise(kBsun);
    fpsr_ |= accruedAndCodes & 0xff00;
    if (!(fpcr_ >> 8 & kBsun)) return kNoException;
    fpiar_ = address;
    return kVectorBsun;
}

void Fpu::moveControl(const Command& c, uint32_t* data) {
    used_ = true;
    const int list = controlList(c.word);
    if (c.transfer == kControlIn) {
        if (list & kSelectFpcr) fpcr_ = *data++ & kFpcrBits;
        if (list & kSelectFpsr) fpsr_ = *data++ & kFpsrBits;
        if (list & kSelectFpiar) fpiar_ = *data;
    } else {
        if (list & kSelectFpcr) *data++ = fpcr_;
        if (list & kSelectFpsr) *data++ = fpsr_;
        if (list & kSelectFpiar) *data = fpiar_;
    }
}

int Fpu::registerList(const Command& c, uint32_t dn, uint8_t list[8]) {
    used_ = true;
    const uint32_t mask = c.dataRegister == kNoRegister ? c.word : dn;
    const bool fromFp0 = (c.word & 0x1000) != 0;
    int count = 0;
    for (int i = 0; i < 8; i++) { // the list is read from its most significant bit (UM 4-127)
        if (mask & (0x80u >> i)) list[count++] = (uint8_t)(fromFp0 ? i : 7 - i);
    }
    return count;
}

void Fpu::readRegister(int n, uint32_t data[3]) const {
    data[0] = (uint32_t)fp_[n].signExp << 16;
    data[1] = (uint32_t)(fp_[n].mant >> 32);
    data[2] = (uint32_t)fp_[n].mant;
}

void Fpu::writeRegister(int n, const uint32_t data[3]) {
    fp_[n].signExp = (uint16_t)(data[0] >> 16);
    fp_[n].mant = (uint64_t)data[1] << 32 | data[2];
}

void Fpu::restore(const uint32_t exceptional[3], bool pending) {
    exceptional_.signExp = (uint16_t)(exceptional[0] >> 16);
    exceptional_.mant = (uint64_t)exceptional[1] << 32 | exceptional[2];
    pending_ = pending;
    used_ = true;
}

void Fpu::saveState(FpuState& s) const {
    s.version = FpuState::VERSION;
    for (int i = 0; i < 8; i++) s.fp[i] = fp_[i];
    s.fpcr = fpcr_;
    s.fpsr = fpsr_;
    s.fpiar = fpiar_;
    s.exceptional = exceptional_;
    s.pending = pending_;
    s.used = used_;
}

bool Fpu::isStatus(uint32_t value) { return !(value & ~kFpsrBits); }

bool Fpu::loadState(const FpuState& s) {
    if (s.version != FpuState::VERSION || (s.fpcr & ~kFpcrBits) || !isStatus(s.fpsr) ||
        s.pending > 1 || s.used > 1) {
        return false;
    }
    for (int i = 0; i < 8; i++) fp_[i] = s.fp[i];
    fpcr_ = s.fpcr;
    fpsr_ = s.fpsr;
    fpiar_ = s.fpiar;
    exceptional_ = s.exceptional;
    pending_ = s.pending != 0;
    used_ = s.used != 0;
    return true;
}

} // namespace fpu

#if __cplusplus < 201703L
// Before C++17, odr-used static constexpr members need a definition outside the class
constexpr uint32_t FpuState::VERSION;
#endif

} // namespace m68k
