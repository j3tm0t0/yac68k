// yac68k: the registers of the FPU, and the instructions that only move them (see yac68k/detail/fpu.h)
#include "fpu_registers.h"

namespace m68k {
namespace fpu {

namespace {

// The bits that exist. The others read as zero and ignore writes (UM 4-68).
const uint32_t kFpcrBits = 0x0000fff0;
const uint32_t kFpsrBits = 0x0ffffff8;

} // namespace

void FpuRegisters::resetRegisters() {
    for (Extended& x : fp_) { // non-signaling NANs (UM 2-1)
        x.signExp = 0x7fff;
        x.mant = ~(uint64_t)0;
    }
    fpcr_ = fpsr_ = fpiar_ = 0;
    used_ = false;
}

bool FpuRegisters::evaluate(uint16_t predicate, bool& result) {
    // Only BSUN can change (UM 4-28), and it is not cleared
    Context c = {kToNearest, kExtended, 0};
    result = fpu::condition(c, predicate & 0x1f, (uint8_t)(fpsr_ >> 24));
    if (!c.exc) return false;
    const uint32_t accruedAndCodes = fpsr_;
    setExceptions(kBsun);
    fpsr_ |= accruedAndCodes & 0xff00;
    return true;
}

bool FpuRegisters::isControl(uint32_t value) { return !(value & ~kFpcrBits); }
bool FpuRegisters::isStatus(uint32_t value) { return !(value & ~kFpsrBits); }

void FpuRegisters::moveControl(const Command& c, uint32_t* data) {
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

int FpuRegisters::registerList(const Command& c, uint32_t dn, uint8_t list[8]) {
    used_ = true;
    const uint32_t mask = c.dataRegister == kNoRegister ? c.word : dn;
    const bool fromFp0 = (c.word & 0x1000) != 0;
    int count = 0;
    for (int i = 0; i < 8; i++) { // the list is read from its most significant bit (UM 4-127)
        if (mask & (0x80u >> i)) list[count++] = (uint8_t)(fromFp0 ? i : 7 - i);
    }
    return count;
}

void FpuRegisters::readRegister(int n, uint32_t data[3]) const {
    data[0] = (uint32_t)fp_[n].signExp << 16;
    data[1] = (uint32_t)(fp_[n].mant >> 32);
    data[2] = (uint32_t)fp_[n].mant;
}

void FpuRegisters::writeRegister(int n, const uint32_t data[3]) {
    fp_[n].signExp = (uint16_t)(data[0] >> 16);
    fp_[n].mant = (uint64_t)data[1] << 32 | data[2];
}

} // namespace fpu
} // namespace m68k
