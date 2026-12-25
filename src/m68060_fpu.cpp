// yac68k: the FPU of the MC68060 as the object that a Cpu uses (see yac68k/m68060_fpu.h)
#include "yac68k/m68060_fpu.h"

namespace m68k {

struct M68060FpuAccess {
    static void reset(M68060Fpu& f) {
        f.undo_ = false;
        f.fpu_.reset();
    }
    static fpu::Command decode(const M68060Fpu& f, uint16_t word) { return f.fpu_.decode(word); }
    static bool unimplementedAddress(const fpu::Command& c, bool immediate) {
        return fpu::Fpu060::unimplementedAddress(c, immediate);
    }
    static bool readsOperand(const fpu::Command& c) { return fpu::Fpu060::readsOperand(c); }
    static int pendingException(const M68060Fpu& f) { return f.fpu_.pendingException(); }
    static int postInstructionException(const M68060Fpu& f) { return f.fpu_.postInstructionException(); }
    static int execute(M68060Fpu& f, const fpu::Command& c, uint32_t address, uint32_t* data) {
        return f.fpu_.execute(c, address, data);
    }
    static int frameFormat(const M68060Fpu& f) { return f.fpu_.frameFormat(); }
    static bool storesData(const M68060Fpu& f) { return f.fpu_.storesData(); }
    static void undoStore(M68060Fpu& f) {
        f.undo_ = false;
        f.fpu_.undoStore();
    }
    static int registerList(M68060Fpu& f, const fpu::Command& c, uint32_t dn, uint8_t* list) {
        return f.fpu_.registerList(c, dn, list);
    }
    static void readRegister(const M68060Fpu& f, int n, uint32_t* data) { f.fpu_.readRegister(n, data); }
    static void writeRegister(M68060Fpu& f, int n, const uint32_t* data) { f.fpu_.writeRegister(n, data); }
    static int condition(M68060Fpu& f, uint16_t predicate, uint32_t address, bool& result) {
        return f.fpu_.condition(predicate, address, result);
    }
    static int unimplementedCondition(M68060Fpu& f, uint32_t address) { return f.fpu_.unimplementedCondition(address); }
    static void saveFrame(const M68060Fpu& f, uint32_t* frame) { f.fpu_.saveFrame(frame); }
    static void frameSaved(M68060Fpu& f) { f.fpu_.frameSaved(); }
    static int frameLength(uint32_t first) { return fpu::Fpu060::frameLength(first); }
    static void restoreFrame(M68060Fpu& f, const uint32_t* frame) { f.fpu_.restoreFrame(frame); }

    static const detail::Fpu060Calls kCalls;
};

const detail::Fpu060Calls M68060FpuAccess::kCalls = {
    &reset,        &decode,       &unimplementedAddress,     &readsOperand, &pendingException,
    &postInstructionException,    &execute,                  &frameFormat,  &storesData,
    &undoStore,    &registerList, &readRegister,             &writeRegister, &condition,
    &unimplementedCondition,      &saveFrame,                &frameSaved,   &frameLength,
    &restoreFrame,
};

M68060Fpu::M68060Fpu() : calls_(&M68060FpuAccess::kCalls), undo_(false) {}

void M68060Fpu::getRegisters(M68060FpuRegisters& r) const {
    for (int i = 0; i < 8; i++) {
        uint32_t data[3];
        fpu_.readRegister(i, data);
        r.fp[i].signExp = (uint16_t)(data[0] >> 16);
        r.fp[i].mant = (uint64_t)data[1] << 32 | data[2];
    }
    r.fpcr = fpu_.control();
    r.fpsr = fpu_.status();
    r.fpiar = fpu_.instructionAddress();
}

bool M68060Fpu::setRegisters(const M68060FpuRegisters& r) {
    M68060FpuRegisters now;
    getRegisters(now);
    bool same = r.fpcr == now.fpcr && r.fpsr == now.fpsr && r.fpiar == now.fpiar;
    for (int i = 0; i < 8; i++) same = same && r.fp[i].signExp == now.fp[i].signExp && r.fp[i].mant == now.fp[i].mant;
    if (same) return true;
    if (!fpu_.setControlRegisters(r.fpcr, r.fpsr, r.fpiar)) return false;
    for (int i = 0; i < 8; i++) {
        const uint32_t data[3] = {(uint32_t)r.fp[i].signExp << 16, (uint32_t)(r.fp[i].mant >> 32),
                                  (uint32_t)r.fp[i].mant};
        fpu_.writeRegister(i, data);
    }
    return true;
}

void M68060Fpu::saveState(Fpu060State& s) const {
    M68060FpuRegisters r;
    getRegisters(r);
    s.version = Fpu060State::VERSION;
    for (int i = 0; i < 8; i++) { // not whole structs, whose padding would come along
        s.fp[i].signExp = r.fp[i].signExp;
        s.fp[i].mant = r.fp[i].mant;
    }
    s.fpcr = r.fpcr;
    s.fpsr = r.fpsr;
    s.fpiar = r.fpiar;
    const fpu::Extended operand = fpu_.exceptionOperand();
    s.operand.signExp = operand.signExp;
    s.operand.mant = operand.mant;
    s.used = fpu_.used();
    s.pending = (uint8_t)fpu_.pendingException();
    s.waits = fpu_.exceptionWaits();
}

bool M68060Fpu::loadState(const Fpu060State& s) {
    if (s.version != Fpu060State::VERSION || s.used > 1 || s.waits > 1) return false;
    for (int i = 0; i < 8 && !s.used; i++) // as after reset: NANs (what writes a register ends that state)
        if (s.fp[i].signExp != 0x7fff || s.fp[i].mant != ~(uint64_t)0) return false;
    fpu::Extended operand;
    operand.signExp = s.operand.signExp;
    operand.mant = s.operand.mant;
    if (!fpu_.resume(s.fpcr, s.fpsr, s.fpiar, s.used != 0, s.pending, operand, s.waits != 0)) return false;
    undo_ = false;
    for (int i = 0; i < 8; i++) {
        const uint32_t data[3] = {(uint32_t)s.fp[i].signExp << 16, (uint32_t)(s.fp[i].mant >> 32),
                                  (uint32_t)s.fp[i].mant};
        fpu_.writeRegister(i, data);
    }
    return true;
}

#if __cplusplus < 201703L
constexpr uint32_t Fpu060State::VERSION;
#endif

} // namespace m68k
