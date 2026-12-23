// yac68k: Cpu and the MC68000 core
#include "yac68k/m68k.h"

#include "yac68k/m68k_internal.h"

#include "m68k_core.inc"

namespace m68k {

using detail::Core;

static_assert(sizeof(Core<0>) == sizeof(detail::CpuCore) && alignof(Core<0>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");

#ifdef YAC68K_INSTANTIATE_ALL
// Coverage builds only: instantiate every non-template member, so that one that nothing calls shows as not covered.
// Other builds instantiate what is used: an explicit instantiation makes every member an exported weak symbol, which
// costs a call through a stub per instruction on some platforms
template class detail::Core<0>;
#endif

namespace {
// The core that the constructor made in storage_ (YAC68K_LAUNDER: include/yac68k/m68k.h)
Core<0>* core68000(unsigned char* storage) { return YAC68K_LAUNDER(reinterpret_cast<Core<0>*>(storage)); }
} // namespace

Cpu::Cpu(Bus* bus, detail::SameSettings) {
    // The opcode table is built once, by the first constructor. C++11 initializes a function-local static once, also
    // when several threads construct the first Cpu at the same time (the compiler guards it, with __cxa_guard_acquire
    // and __cxa_guard_release on GCC and Clang: docs/platforms.md).
    static const bool tableBuilt = (Core<0>::buildTable(), true);
    (void)tableBuilt;
    new (storage_) Core<0>(bus);
}

bool Cpu::modelAvailable(Model model) { return model == Model::M68000; }

bool Cpu::setModel(Model model) {
    if (!modelAvailable(model)) return false;
    core68000(storage_)->model_ = model;
    return true;
}

bool Cpu::loadState(const CpuState& s) {
    // The model is checked here, where setModel() checks it (after the version: another version may not have it);
    // the core checks the rest and changes the model with it
    if (s.version != CpuState::VERSION || !modelAvailable(s.model)) return false;
    return core68000(storage_)->loadState(s);
}

bool Cpu::setControlRegisters(const ControlRegisters& r) {
    detail::CpuCore* c = core();
    if (c->model_ == Model::M68000 || r.sfc > 7 || r.dfc > 7) return false; // the 68000 has none
    c->vbr_ = r.vbr;
    c->sfc_ = r.sfc;
    c->dfc_ = r.dfc;
    return true;
}

void Cpu::reset() { core68000(storage_)->reset(); }

int Cpu::step() {
    Core<0>* c = core68000(storage_);
    uint64_t start = c->cycles_;
    if (YAC68K_SETJMP(c->abort_)) {
        c->inGroup0_ = false;
        return (int)(c->cycles_ - start);
    }
    c->execOne();
    return (int)(c->cycles_ - start);
}

int64_t Cpu::run(int64_t cycles) { return core68000(storage_)->run(cycles); }

void Cpu::busError(uint32_t addr, bool write, int fc) { core68000(storage_)->busError(addr, write, fc); }

namespace detail {
uint16_t* Table68000::index() { return Core<0>::index_; }
Table68000::Handler* Table68000::handlers() { return Core<0>::handlers_; }
int Table68000::count() { return Core<0>::handlerCount_; }
int Table68000::maxHandlers() { return Core<0>::MAX_HANDLERS; }
Table68000::Handler Table68000::decode(uint16_t op) { return Core<0>::decode(op); }
Table68000::Handler Table68000::illegal() { return &Core<0>::thunk<&Core<0>::opIllegal>; }
Table68000::Handler Table68000::lineA() { return &Core<0>::thunk<&Core<0>::opLineA>; }
Table68000::Handler Table68000::lineF() { return &Core<0>::thunk<&Core<0>::opLineF>; }
} // namespace detail

} // namespace m68k
