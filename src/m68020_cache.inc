// The MC68020's instruction cache and cache holding register (M10.9; UM 1-12, 1-13, 4-1 to 4-4, 5-21). Included by
// src/m68k_core.inc. The storage, DirectCache and the functions that do not depend on the model are in CpuCore
// (include/yac68k/m68k.h, src/m68k_state.cpp).
//
// Every instruction fetch reads the aligned long word that holds the word (UM 5-21, whatever the port width), into
// the holding register, from which the next sequential fetch takes the other word without a bus cycle or a cache
// access, whether the cache is enabled or not (UM 1-12, 1-13). A change of flow and the instructions after which the
// pipe is refilled (refetch()) empty it. The cache: 64 long words, tag address bits 31-8 and FC2 (also on the
// 68EC020: the full 32-bit address, UM 4-1), used while CACR.E = 1 and CDIS is not asserted; a miss is stored unless
// CACR.F = 1 (UM 4-2); a bus error in that read marks the entry invalid (UM 5-56). Only instruction fetches use it: a
// data write does not change a cached instruction.
// A fast page only makes the read of a miss cheaper: hits and stale entries are the same with or without it.

namespace m68k {
namespace detail {

template <int MODEL> uint16_t Core<MODEL>::fetch020(uint32_t addr) {
    const int fc = fcProg();
    const uint32_t key = (addr & ~3u) | HOLD_VALID | (uint32_t)(fc >> 2);
    if (holdKey_ != key) {
        if (MODEL < 4) return fetchMiss020(addr, key);
        if (!fetchLong040(addr & ~3u, fc)) return 0; // src/m68040_fault.inc
        holdKey_ = key;
    }
    return (uint16_t)((addr & 2) ? holdData_ : holdData_ >> 16);
}

// The word at addr is not in the holding register; key is the register's for it. Apart, so that a word that is there
// does not save and restore the host registers that only this needs
template <int MODEL> uint16_t Core<MODEL>::fetchMiss020(uint32_t addr, uint32_t key) {
    const int fc = fcProg();
    // The second word of a long word whose first one is not wanted (a jump there): an image is enough for it,
    // and one whose fetch failed gives 0 without a bus cycle, although the first word may be good
    if (fetchHook_ && (addr & 2)) {
        uint16_t image = 0;
        if (image020(addr, image) || pfMarked020(addr, fc)) return image;
    }
    const uint32_t v = fetchLong020(addr & ~3u, fc);
    holdData_ = v;
    holdKey_ = key;
    return (uint16_t)((addr & 2) ? v : v >> 16);
}

// The long word at addr (a multiple of 4): from the cache, or from the Bus. A bus error in the read of a miss that the
// cache would store leaves the entry invalid (UM 5-56); with F = 1, E = 0 or CDIS the entry stays as it was
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::fetchLong020(uint32_t addr, int fc) {
    if (fetchHook_) { // a long word whose fetch failed, or images from a $B frame (src/m68020_fault.inc)
        uint32_t v;
        if (fetchSpecial020(addr, fc, v)) return v;
    }
    if (MODEL == 3 && (cacr_ & 1) && !cacheDisabled_) return fetchLong030(addr, fc); // src/m68030_cache.inc
    DirectCache<64, 1>& c = cache_.inst020;
    const uint32_t tag = (addr & ~0xffu) | (uint32_t)(fc >> 2);
    const bool on = MODEL == 2 && (cacr_ & 1) && !cacheDisabled_;
    if (on && c.hit(addr, tag)) return c.data[c.slot(addr)];
    const bool store = on && !(cacr_ & 2);
    // Invalid until the read is complete, so that a bus error leaves it so (UM 5-56), as on the 68030. A Bus callback
    // that saves the cache in the read sees the entry invalid, which costs only a miss after loadCacheState()
    if (store) c.valid &= ~((uint64_t)1 << c.slot(addr));
    const uint32_t v = busFetch020(addr, fc);
    if (store) c.store(addr, tag, v);
    return v;
}

// The bus cycles of a prefetch of the long word at addr (logical): never through the data cache of the 68030
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::busFetch020(uint32_t addr, int fc) {
    t020_.fetching = true; // the timing counts it as a prefetch (a bus error ends the unit, which clears this)
    fetchLa_ = addr;       // for a bus error: the fault marks the logical address (src/m68020_fault.inc)
    const uint32_t v = readCycles<4, true, true, false>(addr, fc);
    t020_.fetching = false;
    t020_.fetchLongs++;
    return v;
}

} // namespace detail
} // namespace m68k
