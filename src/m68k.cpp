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
#ifdef YAC68K_WITH_68010
template class detail::Core<1>;
#endif
#ifdef YAC68K_WITH_68020
template class detail::Core<2>;
#endif
#endif

namespace {

// The core that the constructor or the last change of model made in storage_ (YAC68K_LAUNDER: include/yac68k/m68k.h)
template <int MODEL> Core<MODEL>* coreAs(unsigned char* storage) {
    return YAC68K_LAUNDER(reinterpret_cast<Core<MODEL>*>(storage));
}

// The opcode table of a model is built once, before its first core. C++11 initializes a function-local static once,
// also when several threads get here at the same time (the compiler guards it, with __cxa_guard_acquire and
// __cxa_guard_release on GCC and Clang: docs/platforms.md).
template <int MODEL> void buildTableOnce() {
    static const bool tableBuilt = (Core<MODEL>::buildTable(), true);
    (void)tableBuilt;
}

// Replace the core in storage by one of MODEL with the same state. The state is copied out first: constructing the new
// core ends the old one, and its values cannot be read after that.
template <int MODEL> void switchCore(unsigned char* storage, Model model) {
    buildTableOnce<MODEL>();
    detail::CpuCore saved(*YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(storage)));
    saved.model_ = model;
    new (storage) Core<MODEL>(saved);
}

// Clear the registers that the new model does not have (CpuState requires 0 for them). A7 keeps its value: the
// active stack stays the active one
void clearMissing(detail::CpuCore* c) {
    if (c->model_ == Model::M68000) c->vbr_ = c->sfc_ = c->dfc_ = 0;
    if (c->model_ != Model::M68010) { // the loop mode of the 68010
        c->loopActive_ = c->loopEnding_ = false;
        c->loopOp_ = 0;
    }
    // A coprocessor instruction that waited runs again from its start on the new model, whatever the models are:
    // nothing of a dialog half done survives a change of model
    c->copGiveUp();
    c->copInterrupts_ = false;
    if (!c->hasMaster()) {
        c->t0flag_ = c->mflag_ = false;
        c->otherSsp_ = c->cacr_ = c->caar_ = 0;
        c->cacheDisabled_ = false;
    }
    c->t020_.carry = 0; // the overlap after a write (CpuState::overlap): none across a change of model (loadState()
                        // then takes the state's value)
    c->invalidateCache(); // the entries belong to the old model (the 68020 and 68EC020 differ in addresses)
    // The 68EC020 puts only 24 address bits on the bus (Core<2> masks with addrMask_; the other cores with 0xffffff)
    c->addrMask_ = c->model_ == Model::M68020 ? 0xffffffff : 0xffffff;
}

void switchTo(unsigned char* storage, Model model) {
    // An if chain, not a switch: coverage would count the #ifdef lines between the cases as code that never runs
    void (*make)(unsigned char*, Model) = &switchCore<0>;
#ifdef YAC68K_WITH_68010
    if (model == Model::M68010) make = &switchCore<1>;
#endif
#ifdef YAC68K_WITH_68020
    if (model == Model::M68020 || model == Model::M68EC020) make = &switchCore<2>;
#endif
    make(storage, model);
    clearMissing(YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(storage)));
}

} // namespace

#ifdef YAC68K_WITH_68010
static_assert(sizeof(Core<1>) == sizeof(detail::CpuCore) && alignof(Core<1>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");
#endif
#ifdef YAC68K_WITH_68020
static_assert(sizeof(Core<2>) == sizeof(detail::CpuCore) && alignof(Core<2>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");
#endif
// Calls f on the core of the current model, the 68000 first
#if defined(YAC68K_WITH_68010) && defined(YAC68K_WITH_68020)
#define YAC68K_DISPATCH(f)                                                                                             \
    (core()->model_ == Model::M68000   ? coreAs<0>(storage_)->f                                                       \
     : core()->model_ == Model::M68010 ? coreAs<1>(storage_)->f                                                       \
                                       : coreAs<2>(storage_)->f)
#elif defined(YAC68K_WITH_68010)
#define YAC68K_DISPATCH(f) (core()->model_ == Model::M68000 ? coreAs<0>(storage_)->f : coreAs<1>(storage_)->f)
#elif defined(YAC68K_WITH_68020)
#define YAC68K_DISPATCH(f) (core()->model_ == Model::M68000 ? coreAs<0>(storage_)->f : coreAs<2>(storage_)->f)
#else
#define YAC68K_DISPATCH(f) (coreAs<0>(storage_)->f)
#endif

Cpu::Cpu(Bus* bus, detail::SameSettings) {
    buildTableOnce<0>();
    new (storage_) Core<0>(bus);
}

bool Cpu::modelAvailable(Model model) {
#ifdef YAC68K_WITH_68010
    if (model == Model::M68010) return true;
#endif
#ifdef YAC68K_WITH_68020
    if (model == Model::M68020 || model == Model::M68EC020) return true;
#endif
    return model == Model::M68000;
}

bool Cpu::setModel(Model model) {
    if (!modelAvailable(model)) return false;
    if (model != core()->model_) switchTo(storage_, model);
    return true;
}

uint32_t Bus::readTwo16(uint32_t addr, int fc) {
    uint32_t hi = read16(addr, fc);
    return (hi << 16) | read16(addr + 2, fc);
}

void Bus::writeTwo16(uint32_t addr, uint32_t value, int fc) {
    write16(addr, (uint16_t)(value >> 16), fc);
    write16(addr + 2, (uint16_t)value, fc);
}

bool Cpu::loadState(const CpuState& s) {
    // Version 4 (1.0) lacks the fields of the 68020: validState() and assignState() take them as 0. (No copy of s: a
    // struct copy can call a memcpy variant that a target without a C library does not have)
    if (s.version == 4) {
        if (s.model != Model::M68000 && s.model != Model::M68010) return false; // version 4 had no other model
    } else if (s.version != CpuState::VERSION) {
        return false;
    }
    // Everything is checked before anything changes; the model is checked here, where setModel() checks it (after the
    // version: another version may not have it)
    if (!modelAvailable(s.model) || !detail::CpuCore::validState(s)) return false;
    if (s.model != core()->model_) switchTo(storage_, s.model);
    core()->assignState(s);
    return true;
}

bool Cpu::setControlRegisters(const ControlRegisters& r) { return core()->setControlRegisters(r); }

// The 68020 is the model with a cache; a build without it has none
#ifdef YAC68K_WITH_68020
bool Cpu::setCacheDisabled(bool disabled) {
    if (!core()->hasMaster()) return false;
    core()->cacheDisabled_ = disabled;
    return true;
}

bool Cpu::saveCacheState(CacheState& s) const {
    if (!core()->hasMaster()) return false;
    core()->saveCacheState(s);
    return true;
}

bool Cpu::loadCacheState(const CacheState& s) {
    if (!core()->hasMaster() || s.model != core()->model_ || !detail::CpuCore::validCacheState(s)) return false;
    core()->assignCacheState(s);
    return true;
}
#else
bool Cpu::setCacheDisabled(bool) { return false; }
bool Cpu::saveCacheState(CacheState&) const { return false; }
bool Cpu::loadCacheState(const CacheState&) { return false; }
#endif

void Cpu::reset() { YAC68K_DISPATCH(reset()); }

namespace {
// step() of the other models (not inlined: it calls setjmp)
template <int MODEL> int stepCore(Core<MODEL>* c) {
    uint64_t start = c->cycles_;
    if (YAC68K_SETJMP(c->abort_)) {
        c->aborted();
        return (int)(c->cycles_ - start);
    }
    c->execOne();
    return (int)(c->cycles_ - start);
}
} // namespace

int Cpu::step() {
#if defined(YAC68K_WITH_68010) || defined(YAC68K_WITH_68020)
    if (core()->model_ != Model::M68000) {
#if defined(YAC68K_WITH_68010) && defined(YAC68K_WITH_68020)
        if (core()->model_ == Model::M68010) return stepCore(coreAs<1>(storage_));
        return stepCore(coreAs<2>(storage_));
#elif defined(YAC68K_WITH_68010)
        return stepCore(coreAs<1>(storage_));
#else
        return stepCore(coreAs<2>(storage_));
#endif
    }
#endif
    // The 68000 here, not through stepCore(): compilers do not inline a function that calls setjmp
    Core<0>* c = coreAs<0>(storage_);
    uint64_t start = c->cycles_;
    if (YAC68K_SETJMP(c->abort_)) {
        c->aborted();
        return (int)(c->cycles_ - start);
    }
    c->execOne();
    return (int)(c->cycles_ - start);
}

int64_t Cpu::run(int64_t cycles) { return YAC68K_DISPATCH(run(cycles)); }

void Cpu::busError(uint32_t addr, bool write, int fc) { YAC68K_DISPATCH(busError(addr, write, fc)); }

namespace detail {
#define YAC68K_TABLE_HOOK(T, M)                                                                 \
    uint16_t* T::index() { return Core<M>::index_; }                                            \
    T::Handler* T::handlers() { return Core<M>::handlers_; }                                     \
    int T::count() { return Core<M>::handlerCount_; }                                            \
    int T::maxHandlers() { return Core<M>::MAX_HANDLERS; }                                       \
    T::Handler T::decode(uint16_t op) { return Core<M>::decode(op); }                            \
    T::Handler T::illegal() { return &Core<M>::thunk<&Core<M>::opIllegal>; }                     \
    T::Handler T::lineA() { return &Core<M>::thunk<&Core<M>::opLineA>; }                         \
    T::Handler T::lineF() { return &Core<M>::thunk<&Core<M>::opLineF>; }
YAC68K_TABLE_HOOK(Table68000, 0)
#ifdef YAC68K_WITH_68010
YAC68K_TABLE_HOOK(Table68010, 1)
#endif
#ifdef YAC68K_WITH_68020
YAC68K_TABLE_HOOK(Table68020, 2)
#endif
} // namespace detail

} // namespace m68k
