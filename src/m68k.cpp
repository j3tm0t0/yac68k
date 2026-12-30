// yac68k: Cpu and the MC68000 core
#include "yac68k/m68k.h"

// A build with a C or C++ compiler alone may have no <string.h> (docs/platforms.md, "Bare metal")
#if defined(__GNUC__) || defined(__clang__)
#define YAC68K_MEMCPY(to, from, size) __builtin_memcpy(to, from, size)
#else
#include <string.h>
#define YAC68K_MEMCPY(to, from, size) memcpy(to, from, size)
#endif

#include "yac68k/m68040.h"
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
#ifdef YAC68K_WITH_68030
template class detail::Core<3>;
#endif
#ifdef YAC68K_WITH_68040
template class detail::Core<4>;
#endif
#ifdef YAC68K_WITH_68060
template class detail::Core<6>;
#endif
#endif

namespace {

// The core that the constructor or the last change of model made in storage_ (YAC68K_LAUNDER: include/yac68k/m68k.h)
template <int MODEL> Core<MODEL>* coreAs(unsigned char* storage) {
    return YAC68K_LAUNDER(reinterpret_cast<Core<MODEL>*>(storage));
}

template <int MODEL> const Core<MODEL>* coreAs(const unsigned char* storage) {
    return YAC68K_LAUNDER(reinterpret_cast<const Core<MODEL>*>(storage));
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
    // Failed fetches of the 68020 and 68030 that are not taken yet (CpuState::failedFetch, failedFetchNext): the
    // 68000 and 68010 have no such state, nor the 68040 (frames of its own). They are dropped; the words in the pipe
    // stay as they are (0). One of the 68040 becomes their mark: taken when its word is used
    const bool marks = detail::CpuCore::hasMarks(c->model_);
    if (!marks) c->clearFaults020();
    c->clearRerun();
    if (marks && c->failedFetch_) {
        c->pfMark_[0] = c->failedFetch_;
        c->pfMark_[1] = 0;
        c->pfLow_ = 0;
        c->fetchHook_ = c->pipeFault_ = true;
        c->failedFetch_ = 0;
        c->failedFetchAtc_ = false; // (a bus error on these models, whatever the 68040's cause was)
        c->updateAttention();
    }
    if (!c->hasMaster()) {
        c->t0flag_ = c->mflag_ = false;
        c->otherSsp_ = c->cacr_ = c->caar_ = 0;
    }
    if (detail::CpuCore::is040(c->model_)) c->caar_ = 0;
    if (c->oneSsp()) c->t0flag_ = false, c->otherSsp_ = c->caar_ = 0; // the 68060: the SSP that M selected stays
    c->inIack_ = false; // this and writeFaults_: as in Core::enter() and leftUnit()
    c->writeFaults_ = 0;
    c->interruptHeld_ = false; // a handler's first instruction belongs to the old model
    c->updateAttention();
    c->cacr_ &= detail::CpuCore::cacrBits(c->model_);
    if (!c->hasCacheDisable()) c->cacheDisabled_ = false; // CDIS: the 68020 and later
    c->t020_.carry = 0; // no overlap (CpuState::overlap) is left to the first instruction on another model
    c->t020_.data = 0;  // nor the operands of the 68040's last one to a fetch that has failed (faultTiming020())
    c->clearTiming060();
    // The MMU registers: 0 on the other models, and 0 after a change to the 68030
    c->clearMmu();
    c->startCache(); // the entries belong to the old model (the 68020 and 68EC020 differ in addresses)
    // The 68EC020 puts only 24 address bits on the bus (Core<2> and later mask with addrMask_; the other cores with
    // 0xffffff)
    const uint32_t oldMask = c->addrMask_;
    c->addrMask_ = c->hasMaster() && c->model_ != Model::M68EC020 ? 0xffffffff : 0xffffff;
    // The marks and the images of fetches (src/m68020_fault.inc) hold bus addresses: made those of the new width.
    // Their long words are near the PC (the words of the instruction and those after it): the address is the PC's
    // plus the distance that the old width gives, signed, so that a carry past bit 23 counts (PC $00FFFFFE, the long
    // word at $01000000, 0 in 24 bits). Bits 0 and 1 (valid, the FC's S) are inside both masks
    const uint32_t pc = c->pc_ & ~3u;
    uint32_t* keys[] = {&c->pfMark_[0], &c->pfMark_[1], &c->imgKey_[0], &c->imgKey_[1]};
    for (uint32_t* k : keys) {
        if (!*k) continue;
        uint32_t d = ((*k & ~3u) - pc) & oldMask;
        if (d > (oldMask >> 1)) d |= ~oldMask; // behind the PC (the long word of the PC itself is at distance 0)
        *k = ((pc + d) | (*k & 3u)) & c->addrMask_;
    }
}

void switchTo(unsigned char* storage, Model model) {
    // A bus lock, and one of BUSCR, end with the old model (src/m68k_state.cpp)
    detail::CpuCore* old = YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(storage));
    old->endBusLock();
    if (detail::CpuCore::is060(old->model_) && old->lock060_) old->setLock060(detail::CpuCore::LOCK_NONE);
    // An if chain, not a switch: coverage would count the #ifdef lines between the cases as code that never runs
    void (*make)(unsigned char*, Model) = &switchCore<0>;
#ifdef YAC68K_WITH_68010
    if (model == Model::M68010) make = &switchCore<1>;
#endif
#ifdef YAC68K_WITH_68020
    if (model == Model::M68020 || model == Model::M68EC020) make = &switchCore<2>;
#endif
#ifdef YAC68K_WITH_68030
    if (detail::CpuCore::is030(model)) make = &switchCore<3>;
#endif
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(model)) make = &switchCore<4>;
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(model)) make = &switchCore<6>;
#endif
    make(storage, model);
    clearMissing(YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(storage)));
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(model)) coreAs<4>(storage)->powerOn040();
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(model)) coreAs<6>(storage)->powerOn060();
#endif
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
#ifdef YAC68K_WITH_68060
void detail::CpuCore::goBlocks060(CpuCore* c, uint64_t end) { static_cast<Core<6>*>(c)->runBlocks(end); }
#endif
#ifdef YAC68K_WITH_68030
void detail::CpuCore::goBlocks030(CpuCore* c, uint64_t end) { static_cast<Core<3>*>(c)->runBlocks030(end); }
uint32_t detail::CpuCore::faultPc030(const CpuCore* c) { return Core<3>::Blocks030::faultPcOf(c); }
static_assert(sizeof(Core<3>) == sizeof(detail::CpuCore) && alignof(Core<3>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");
#endif
#ifdef YAC68K_WITH_68040
static_assert(sizeof(Core<4>) == sizeof(detail::CpuCore) && alignof(Core<4>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");
#endif
#ifdef YAC68K_WITH_68060
static_assert(sizeof(Core<6>) == sizeof(detail::CpuCore) && alignof(Core<6>) == alignof(detail::CpuCore),
              "Core<MODEL> must not add data members");
#endif

// G(N, f) on the core of the current model, Core<N>: the 68000 first, then the models of the build in order. The
// last model of the build is taken without a test, so that no test is left that can never be false (coverage).
// YAC68K_PICK3(G, f) is the choice among the cores from Core<3> on, YAC68K_PICK2 from Core<2> on, and so on
#define YAC68K_IS_020 (core()->model_ == Model::M68020 || core()->model_ == Model::M68EC020)
#ifdef YAC68K_WITH_68060
#define YAC68K_PICK6(G, f) G(6, f)
#endif
#if defined(YAC68K_WITH_68040) && defined(YAC68K_PICK6)
#define YAC68K_PICK4(G, f) (detail::CpuCore::is040(core()->model_) ? G(4, f) : YAC68K_PICK6(G, f))
#elif defined(YAC68K_WITH_68040)
#define YAC68K_PICK4(G, f) G(4, f)
#elif defined(YAC68K_PICK6)
#define YAC68K_PICK4(G, f) YAC68K_PICK6(G, f)
#endif
#if defined(YAC68K_WITH_68030) && defined(YAC68K_PICK4)
#define YAC68K_PICK3(G, f) (detail::CpuCore::is030(core()->model_) ? G(3, f) : YAC68K_PICK4(G, f))
#elif defined(YAC68K_WITH_68030)
#define YAC68K_PICK3(G, f) G(3, f)
#elif defined(YAC68K_PICK4)
#define YAC68K_PICK3(G, f) YAC68K_PICK4(G, f)
#endif
#if defined(YAC68K_WITH_68020) && defined(YAC68K_PICK3)
#define YAC68K_PICK2(G, f) (YAC68K_IS_020 ? G(2, f) : YAC68K_PICK3(G, f))
#elif defined(YAC68K_WITH_68020)
#define YAC68K_PICK2(G, f) G(2, f)
#elif defined(YAC68K_PICK3)
#define YAC68K_PICK2(G, f) YAC68K_PICK3(G, f)
#endif
#if defined(YAC68K_WITH_68010) && defined(YAC68K_PICK2)
#define YAC68K_PICK1(G, f) (core()->model_ == Model::M68010 ? G(1, f) : YAC68K_PICK2(G, f))
#elif defined(YAC68K_WITH_68010)
#define YAC68K_PICK1(G, f) G(1, f)
#elif defined(YAC68K_PICK2)
#define YAC68K_PICK1(G, f) YAC68K_PICK2(G, f)
#endif
#ifdef YAC68K_PICK1
#define YAC68K_OTHER_MODELS 1
#endif
#define YAC68K_CALL(N, f) coreAs<N>(storage_)->f
// Calls f on the core of the current model
#ifdef YAC68K_OTHER_MODELS
#define YAC68K_DISPATCH(f) (core()->model_ == Model::M68000 ? coreAs<0>(storage_)->f : YAC68K_PICK1(YAC68K_CALL, f))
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
#ifdef YAC68K_WITH_68030
    if (detail::CpuCore::is030(model)) return true;
#endif
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(model)) return true;
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(model)) return true;
#endif
    return model == Model::M68000;
}

// Whether the Cpu has the objects that the model needs (Cpu::set68040(), set68060()); for a model that the build does
// not have, always
static bool objectsSet(const detail::CpuCore* c, Model model) {
    (void)c, (void)model;
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(model)) return c->unit040_ && (c->fpu040_ || model != Model::M68040);
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(model)) return c->unit060_ && (c->fpu060_ || model != Model::M68060);
#endif
    return true;
}

bool Cpu::setModel(Model model) {
    if (!modelAvailable(model) || !objectsSet(core(), model)) return false;
    if (model != core()->model_) {
        core()->endCall();
        switchTo(storage_, model);
    }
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
    // Version 4 (1.0) lacks the fields of the 68020, version 5 (1.1) those of the later models: validState() and
    // assignState() take them as 0. (No copy of s: a struct copy can call a memcpy variant that a target without a C
    // library does not have)
    if (s.version == 4) {
        if (s.model != Model::M68000 && s.model != Model::M68010) return false; // version 4 had no other model
    } else if (s.version == 5) {
        if (s.model >= Model::M68030) return false; // nor version 5 these
    } else if (s.version != CpuState::VERSION) {
        return false;
    }
    // Everything is checked before anything changes; the model is checked here, where setModel() checks it (after the
    // version: another version may not have it)
    if (!modelAvailable(s.model) || !objectsSet(core(), s.model) || !detail::CpuCore::validState(s)) return false;
    core()->endBusLock(); // BUSCR is not part of the state: with L set, LOCK waits for the next operand
    if (s.model != core()->model_) switchTo(storage_, s.model);
    core()->assignState(s);
    return true;
}

bool Cpu::setControlRegisters(const ControlRegisters& r) { return core()->setControlRegisters(r); }

bool Cpu::setCacheDisabled(bool disabled) {
    if (!core()->hasCacheDisable()) return false;
    core()->cacheDisabled_ = disabled;
    if (detail::CpuCore::is040(core()->model_) || detail::CpuCore::is060(core()->model_)) core()->updateSlow040();
    return true;
}

// The contents of the 68020's cache
#ifdef YAC68K_WITH_68020
bool Cpu::saveCacheState(CacheState& s) const {
    if (!core()->has020Cache()) return false;
    core()->saveCacheState(s);
    return true;
}

bool Cpu::loadCacheState(const CacheState& s) {
    if (!core()->has020Cache() || s.model != core()->model_ || !detail::CpuCore::validCacheState(s)) return false;
    core()->assignCacheState(s);
    return true;
}
#else
bool Cpu::saveCacheState(CacheState&) const { return false; }
bool Cpu::loadCacheState(const CacheState&) { return false; }
#endif

// The MMU and the caches of the 68030
#ifdef YAC68K_WITH_68030
bool Cpu::saveMmuState(MmuState& s) const {
    if (!core()->hasMmu()) return false;
    core()->saveMmuState(s);
    return true;
}

bool Cpu::loadMmuState(const MmuState& s) {
    if (!core()->hasMmu() || s.model != core()->model_ || !detail::CpuCore::validMmuState(s)) return false;
    core()->assignMmuState(s);
    return true;
}

bool Cpu::saveCache030State(Cache030State& s) const {
    if (!detail::CpuCore::is030(core()->model_)) return false;
    core()->saveCache030State(s);
    return true;
}

bool Cpu::loadCache030State(const Cache030State& s) {
    if (!detail::CpuCore::is030(core()->model_) || s.model != core()->model_ ||
        !detail::CpuCore::validCache030State(s))
        return false;
    core()->assignCache030State(s);
    return true;
}
#else
bool Cpu::saveMmuState(MmuState&) const { return false; }
bool Cpu::loadMmuState(const MmuState&) { return false; }
bool Cpu::saveCache030State(Cache030State&) const { return false; }
bool Cpu::loadCache030State(const Cache030State&) { return false; }
#endif

// The MMUs and the caches of the 68040
#ifdef YAC68K_WITH_68040
bool Cpu::saveMmu040State(Mmu040State& s) const {
    if (!detail::CpuCore::is040(core()->model_)) return false;
    core()->saveMmu040State(s);
    return true;
}

bool Cpu::loadMmu040State(const Mmu040State& s) {
    if (!detail::CpuCore::is040(core()->model_) || s.model != core()->model_ || !detail::CpuCore::validMmu040State(s))
        return false;
    core()->assignMmu040State(s);
    return true;
}

bool Cpu::saveCache040State(Cache040State& s) const {
    if (!detail::CpuCore::is040(core()->model_)) return false;
    core()->saveCache040State(s);
    return true;
}

bool Cpu::loadCache040State(const Cache040State& s) {
    if (!detail::CpuCore::is040(core()->model_) || s.model != core()->model_ || !detail::CpuCore::validCache040State(s))
        return false;
    core()->assignCache040State(s);
    return true;
}
#else
bool Cpu::saveMmu040State(Mmu040State&) const { return false; }
bool Cpu::loadMmu040State(const Mmu040State&) { return false; }
bool Cpu::saveCache040State(Cache040State&) const { return false; }
bool Cpu::loadCache040State(const Cache040State&) { return false; }
#endif

// The MMUs and caches of the 68060
#ifdef YAC68K_WITH_68060
bool Cpu::saveMmu060State(Mmu060State& s) const {
    if (!detail::CpuCore::is060(core()->model_)) return false;
    core()->saveMmu060State(s);
    return true;
}

bool Cpu::loadMmu060State(const Mmu060State& s) {
    if (!detail::CpuCore::is060(core()->model_) || !core()->validMmu060State(s)) return false;
    core()->assignMmu060State(s);
    return true;
}

bool Cpu::saveCache060State(Cache060State& s) const {
    if (!detail::CpuCore::is060(core()->model_)) return false;
    core()->saveCache060State(s);
    return true;
}

bool Cpu::loadCache060State(const Cache060State& s) {
    if (!detail::CpuCore::is060(core()->model_) || s.model != core()->model_ || !detail::CpuCore::validCache060State(s))
        return false;
    core()->assignCache060State(s);
    return true;
}
#else
bool Cpu::saveMmu060State(Mmu060State&) const { return false; }
bool Cpu::loadMmu060State(const Mmu060State&) { return false; }
bool Cpu::saveCache060State(Cache060State&) const { return false; }
bool Cpu::loadCache060State(const Cache060State&) { return false; }
#endif

bool Cpu::translate(uint32_t logical, int fc, bool write, Translation& t) const {
    t.physical = logical & core()->addrMask_;
    t.fault = TranslationFault::None;
    t.source = TranslationSource::None;
    t.cacheMode = CacheMode::WriteThrough;
    t.writeProtected = t.supervisorOnly = false;
    fc &= 7;
    if (fc == 7) t.cacheMode = CacheMode::Noncachable; // CPU space is neither translated nor cached
#ifdef YAC68K_WITH_68030
    else if (detail::CpuCore::is030(core()->model_)) coreAs<3>(storage_)->translateOnly030(logical, fc, write, t);
#endif
#ifdef YAC68K_WITH_68040
    else if (detail::CpuCore::is040(core()->model_)) coreAs<4>(storage_)->translateOnly040(logical, fc, write, t);
#endif
#ifdef YAC68K_WITH_68060
    else if (detail::CpuCore::is060(core()->model_)) coreAs<6>(storage_)->translateOnly040(logical, fc, write, t);
#endif
    (void)write;
    return t.fault == TranslationFault::None;
}

bool Cpu::cacheSnoopRead(uint32_t physical, uint32_t length) {
    (void)physical, (void)length; // without the 68040 and the 68060
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(core()->model_)) return coreAs<4>(storage_)->snoop040(physical, length, false);
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(core()->model_)) return coreAs<6>(storage_)->snoop040(physical, length, false);
#endif
    return true;
}
bool Cpu::cacheSnoopWrite(uint32_t physical, uint32_t length) {
    (void)physical, (void)length;
#ifdef YAC68K_WITH_68040
    if (detail::CpuCore::is040(core()->model_)) return coreAs<4>(storage_)->snoop040(physical, length, true);
#endif
#ifdef YAC68K_WITH_68060
    if (detail::CpuCore::is060(core()->model_)) return coreAs<6>(storage_)->snoop040(physical, length, true);
#endif
    return true;
}

void Cpu::reset() { YAC68K_DISPATCH(reset()); }

namespace {
// step() of the other models (not inlined: it calls setjmp)
template <int MODEL> int stepCore(Core<MODEL>* c) {
    uint64_t start = c->cycles_; // (before enter(), which can call the Bus)
    c->enter();
    if (YAC68K_SETJMP(c->abort_)) {
        c->aborted();
        return (int)(c->cycles_ - start);
    }
    c->execOne();
    return (int)(c->cycles_ - start);
}
} // namespace

#ifdef YAC68K_OTHER_MODELS
#define YAC68K_STEP(N, f) stepCore(coreAs<N>(storage_))
// step() of the models other than the 68000, out of line: the choice among them stays out of the 68000's path
YAC68K_NOINLINE int Cpu::stepOther() { return YAC68K_PICK1(YAC68K_STEP, _); }
#endif

int Cpu::step() {
#ifdef YAC68K_OTHER_MODELS
    if (core()->model_ != Model::M68000) return stepOther();
#endif
    // The 68000 here, not through stepCore(): compilers do not inline a function that calls setjmp
    // (without enter(): execOne() does its work on this model)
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
#ifdef YAC68K_WITH_68030
YAC68K_TABLE_HOOK(Table68030, 3)
#endif
#ifdef YAC68K_WITH_68040
YAC68K_TABLE_HOOK(Table68040, 4)
#endif
#ifdef YAC68K_WITH_68060
YAC68K_TABLE_HOOK(Table68060, 6)
int Facts68060::count() { return Core<6>::factCount060_; }
int Facts68060::maxFacts() { return Core<6>::MAX_FACTS060; }
const Fact060& Facts68060::known(uint16_t op) { return Core<6>::factOf060(op); }
Fact060 Facts68060::of(uint16_t op, uint16_t ext) {
    Given060 g;
    g.ext = ext;
    return Core<6>::fact060(op, Core<6>::classify060(op), g);
}
int Facts68060::words(uint16_t op, uint16_t ext) { return Core<6>::words060(op, ext); }
#endif
} // namespace detail

} // namespace m68k
