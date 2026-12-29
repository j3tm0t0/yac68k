// yac68k: the FPU of the MC68040 as the object that a Cpu uses (see yac68k/m68040_fpu.h)
#include "yac68k/m68040_fpu.h"

namespace m68k {

struct M68040FpuAccess {
    static void reset(M68040Fpu& f) {
        f.undo_ = false;
        f.fpu_.reset();
    }
    static fpu::Command decode(const M68040Fpu& f, uint16_t word) { return f.fpu_.decode(word); }
    static int pendingException(const M68040Fpu& f) { return f.fpu_.pendingException(); }
    static int pendingPostInstruction(const M68040Fpu& f) { return f.fpu_.pendingPostInstruction(); }
    static int execute(M68040Fpu& f, const fpu::Command& c, uint32_t address, uint32_t* data) {
        return f.fpu_.execute(c, address, data);
    }
    static int clocks(const M68040Fpu& f, const fpu::Command& c) { return f.fpu_.clocks(c); }
    static bool storesData(const M68040Fpu& f) { return f.fpu_.storesData(); }
    static void undoStore(M68040Fpu& f) {
        f.undo_ = false;
        f.fpu_.undoStore();
    }
    static int registerList(M68040Fpu& f, const fpu::Command& c, uint32_t dn, uint8_t* list) {
        return f.fpu_.registerList(c, dn, list);
    }
    static void readRegister(const M68040Fpu& f, int n, uint32_t* data) { f.fpu_.readRegister(n, data); }
    static void writeRegister(M68040Fpu& f, int n, const uint32_t* data) { f.fpu_.writeRegister(n, data); }
    static int condition(M68040Fpu& f, uint16_t predicate, bool& result) { return f.fpu_.condition(predicate, result); }
    static int saveFrame(const M68040Fpu& f, uint32_t* frame) { return f.fpu_.saveFrame(frame); }
    static void frameSaved(M68040Fpu& f) { f.fpu_.frameSaved(); }
    static int frameLength(uint16_t format) { return fpu::Fpu040::frameLength(format); }
    static void restoreFrame(M68040Fpu& f, const uint32_t* frame) { f.fpu_.restoreFrame(frame); }

    static const detail::Fpu040Calls kCalls;
};

const detail::Fpu040Calls M68040FpuAccess::kCalls = {
    &reset,         &decode,    &pendingException, &pendingPostInstruction, &execute,       &clocks,
    &storesData,    &undoStore, &registerList,     &readRegister,           &writeRegister, &condition,
    &saveFrame,     &frameSaved, &frameLength,     &restoreFrame,
};

M68040Fpu::M68040Fpu() : calls_(&M68040FpuAccess::kCalls), undo_(false) {}

void M68040Fpu::getRegisters(M68040FpuRegisters& r) const {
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

bool M68040Fpu::setRegisters(const M68040FpuRegisters& r) {
    M68040FpuRegisters now;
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

void M68040Fpu::saveState(Fpu040State& s) const {
    M68040FpuRegisters r;
    getRegisters(r);
    s.version = Fpu040State::VERSION;
    for (int i = 0; i < 8; i++) { // not whole structs, whose padding would come along
        s.fp[i].signExp = r.fp[i].signExp;
        s.fp[i].mant = r.fp[i].mant;
    }
    s.fpcr = r.fpcr;
    s.fpsr = r.fpsr;
    s.fpiar = r.fpiar;
    s.used = fpu_.used();
    s.pending = (uint8_t)fpu_.pendingException();
    for (uint32_t& w : s.frame) w = 0;
    fpu_.saveFrame(s.frame);
}

bool M68040Fpu::loadState(const Fpu040State& s) {
    if (s.version != Fpu040State::VERSION || s.used > 1) return false;
    if (!fpu::Fpu040::validControlRegisters(s.fpcr, s.fpsr)) return false;
    if (!s.used && (s.fpcr | s.fpsr | s.fpiar) != 0) return false; // what writes them ends the state after reset
    if (!fpu_.resume(s.frame, s.used != 0, s.pending)) return false;
    undo_ = false;
    fpu_.loadRegisters(s.fpcr, s.fpsr, s.fpiar);
    for (int i = 0; i < 8; i++) {
        const uint32_t data[3] = {(uint32_t)s.fp[i].signExp << 16, (uint32_t)(s.fp[i].mant >> 32),
                                  (uint32_t)s.fp[i].mant};
        fpu_.writeRegister(i, data);
    }
    return true;
}

#if __cplusplus < 201703L
constexpr uint32_t Fpu040State::VERSION;
#endif

} // namespace m68k
