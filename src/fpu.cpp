// yac68k: registers and command words of the MC68881 (see fpu.h)
#include "fpu.h"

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

} // namespace

void Fpu::reset() {
    for (Extended& x : fp_) { // non-signaling NANs (UM 2-1)
        x.signExp = 0x7fff;
        x.mant = ~(uint64_t)0;
    }
    fpcr_ = fpsr_ = fpiar_ = 0;
    used_ = false;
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

void Fpu::execute(const Command& c, uint32_t data[3]) {
    if (c.transfer != kControlIn && c.transfer != kControlOut) return; // the arithmetic is not connected yet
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

void Fpu::saveState(FpuState& s) const {
    s.version = FpuState::VERSION;
    for (int i = 0; i < 8; i++) s.fp[i] = fp_[i];
    s.fpcr = fpcr_;
    s.fpsr = fpsr_;
    s.fpiar = fpiar_;
    s.used = used_;
}

bool Fpu::loadState(const FpuState& s) {
    if (s.version != FpuState::VERSION || (s.fpcr & ~kFpcrBits) || (s.fpsr & ~kFpsrBits)) return false;
    for (int i = 0; i < 8; i++) fp_[i] = s.fp[i];
    fpcr_ = s.fpcr;
    fpsr_ = s.fpsr;
    fpiar_ = s.fpiar;
    used_ = s.used;
    return true;
}

} // namespace fpu
} // namespace m68k
