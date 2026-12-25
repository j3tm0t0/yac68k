// yac68k: the state frames of the MC68040's FPU, for FSAVE and FRESTORE (see yac68k/detail/fpu_040.h).
// UM: the M68040 User's Manual, 9.8. The positions of the fields are from the drawing, Figure 9-10.
#include "yac68k/detail/fpu_040.h"

#include "fpu_internal.h"
#include "fpu_registers.h"

namespace m68k {
namespace fpu {

using namespace detail;

namespace {

const uint32_t kVersion = 0x41;
const uint32_t kUnimplementedSize = 0x30, kBusySize = 0x60; // bytes after the first long word

// The UNIMP frame is the end of the BUSY frame, after the first long word: its long word n is n + kOffset there
const int kOffset = 12;

// Bits of long words, by the number in the BUSY frame
const uint32_t kWbtm66 = 1u << 26, kWbtm1 = 1u << 25, kWbtm0 = 1u << 24, kSbit = 1u << 23; // 15
const uint32_t kWbte15 = 1u << 20;                                                      // 17
const uint32_t kE1 = 1u << 26, kE3 = 1u << 25, kT = 1u << 20;                           // 18

// An operand of a type that the FPU does not support, vector 55: packed decimal, denormalized or unnormalized
bool unsupported(uint16_t cmdreg1b, uint8_t stag, uint8_t dtag) {
    const int opclass = cmdreg1b >> 13, format = cmdreg1b >> 10 & 7;
    const bool packed = (opclass == 2 && format == 3) || (opclass == 3 && (format == 3 || format == 7));
    return packed || stag >= kTagDenormalized || dtag >= kTagDenormalized;
}

uint32_t bit(bool set, uint32_t mask) { return set ? mask : 0; }

// Three long words: sign and exponent in the upper half of the first, then the mantissa
void put(uint32_t* w, Extended x) {
    w[0] = (uint32_t)x.signExp << 16;
    w[1] = (uint32_t)(x.mant >> 32);
    w[2] = (uint32_t)x.mant;
}

Extended get(const uint32_t* w) {
    Extended x;
    x.signExp = (uint16_t)(w[0] >> 16);
    x.mant = (uint64_t)w[1] << 32 | w[2];
    return x;
}

} // namespace

int Fpu040::saveFrame(uint32_t frame[kLongestFrame]) const {
    const FrameKind kind = frameKind();
    if (kind == kFrameNull || kind == kFrameIdle) {
        frame[0] = kind == kFrameNull ? 0 : kVersion << 24;
        return 1;
    }
    const bool busy = kind == kFrameBusy;
    const int length = busy ? 1 + (int)kBusySize / 4 : 1 + (int)kUnimplementedSize / 4;
    for (int i = 0; i < length; i++) frame[i] = 0;
    frame[0] = kVersion << 24 | (busy ? kBusySize : kUnimplementedSize) << 16;
    const TrapState& s = state_;
    if (busy) {
        frame[2] = (uint32_t)s.cuSavepc << 25;
        put(frame + 6, s.wbtemp);
        frame[10] = s.fpiarcu;
    }
    uint32_t* const w = busy ? frame + kOffset : frame; // w[1] to w[12] are the same in both
    w[1] = (uint32_t)s.cmdreg3b << 16;
    w[3] = (uint32_t)s.stag << 29 | bit(s.wbtm66, kWbtm66) | bit(s.guard, kWbtm1) | bit(s.round, kWbtm0) |
           bit(s.sticky, kSbit);
    w[4] = (uint32_t)s.cmdreg1b << 16;
    w[5] = (uint32_t)s.dtag << 29 | bit(s.wbte15, kWbte15);
    w[6] = bit(s.e1, kE1) | bit(s.e3, kE3) | bit(s.t, kT);
    put(w + 7, s.fptemp);
    put(w + 10, s.etemp);
    return length;
}

int Fpu040::frameLength(uint16_t format) {
    const uint32_t version = format >> 8, size = format & 0xff;
    if (version == 0) return 1; // NULL: the size is undefined
    if (version != kVersion || (size != 0 && size != kUnimplementedSize && size != kBusySize)) return 0;
    return 1 + (int)size / 4;
}

void Fpu040::restoreFrame(const uint32_t frame[kLongestFrame]) {
    if (!(frame[0] >> 24)) {
        reset();
        return;
    }
    used_ = true;
    frameSaved(); // nothing is pending
    const uint32_t size = frame[0] >> 16 & 0xff;
    if (size == 0) return;
    const bool busy = size == kBusySize;
    TrapState& s = state_;
    s.cuSavepc = busy ? (uint8_t)(frame[2] >> 25) : 0;
    s.wbtemp.signExp = 0;
    s.wbtemp.mant = 0;
    if (busy) s.wbtemp = get(frame + 6);
    s.fpiarcu = busy ? frame[10] : 0;
    const uint32_t* const w = busy ? frame + kOffset : frame;
    s.cmdreg3b = (uint16_t)(w[1] >> 16 & 0x7ff);
    s.stag = (uint8_t)(w[3] >> 29);
    s.wbtm66 = (w[3] & kWbtm66) != 0;
    s.guard = (w[3] & kWbtm1) != 0;
    s.round = (w[3] & kWbtm0) != 0;
    s.sticky = (w[3] & kSbit) != 0;
    s.cmdreg1b = (uint16_t)(w[4] >> 16);
    s.dtag = (uint8_t)(w[5] >> 29);
    s.wbte15 = (w[5] & kWbte15) != 0;
    s.e1 = (w[6] & kE1) != 0;
    s.e3 = (w[6] & kE3) != 0;
    s.t = (w[6] & kT) != 0;
    s.fptemp = get(w + 7);
    s.etemp = get(w + 10);
    trap_ = busy ? kFrameBusy : kFrameUnimplemented;
    pending_ = (uint8_t)restoredException();
}

bool Fpu040::resume(const uint32_t frame[kLongestFrame], bool used, int pending) {
    const uint32_t version = frame[0] >> 24, size = frame[0] >> 16 & 0xff;
    const bool busy = version == kVersion && size == kBusySize;
    if (busy || (version == kVersion && size == kUnimplementedSize)) {
        const uint32_t exception = frame[busy ? 18 : 6] & (kE1 | kE3);
        const uint32_t* const w = frame + kOffset; // only of a BUSY frame
        const bool type = busy && !(exception & kE3) &&
                          unsupported((uint16_t)(w[4] >> 16), (uint8_t)(w[3] >> 29), (uint8_t)(w[5] >> 29));
        const int last = type ? kVectorUnsupportedType : kVectorSignalingNan;
        if (!used || (pending && (!exception || pending < kVectorBsun || pending > last))) return false;
        restoreFrame(frame);
    } else {
        if (size || pending || version != (used ? kVersion : 0)) return false;
        frameSaved();
    }
    used_ = used;
    pending_ = (uint8_t)pending;
    return true;
}

// The same vector as when the exception was detected, so that FSAVE and FRESTORE for a change of tasks make no
// difference. 0 if neither E1 nor E3 is set, or if FPSR has no exception that traps
int Fpu040::restoredException() const {
    const TrapState& s = state_;
    if (!s.e1 && !s.e3) return kNoException;
    const int opclass = s.cmdreg1b >> 13, format = s.cmdreg1b >> 10 & 7;
    if (trap_ == kFrameBusy && !s.e3 && unsupported(s.cmdreg1b, s.stag, s.dtag)) return kVectorUnsupportedType;
    uint8_t always = kOvfl | kUnfl;
    const bool toInteger = opclass == 3 && (format == 0 || format == 4 || format == 6);
    if (!s.e3 && toInteger) always |= kSnan | kOperr;
    return vectorOf(enabled((uint8_t)(fpsr_ >> 8), always));
}

} // namespace fpu
} // namespace m68k
