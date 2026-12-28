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

// The long word v goes to the holding register, key is the register's for it; the word at addr is returned
template <int MODEL> YAC68K_HOT uint16_t Core<MODEL>::hold020(uint32_t addr, uint32_t key, uint32_t v) {
    holdData_ = v;
    holdKey_ = key;
    return (uint16_t)((addr & 2) ? v : v >> 16);
}

// The word at addr is not in the holding register: here a hit in the cache (as in fetchLong020() and fetchLong030()).
// Apart from fetch020(), and the other cases from this one, so that a word that is there does not save and restore
// host registers that only they need
template <int MODEL> uint16_t Core<MODEL>::fetchMiss020(uint32_t addr, uint32_t key) {
    if (fetchHook_) return fetchHooked020(addr, key);
    if (MODEL == 3 && blockMemory_ && !atcBad_) { // (src/m68030_blocks.inc)
        const uint32_t page = (addr >> 16) + 1 + ((uint32_t)sflag_ << 16);
        if (codeKey_ != page) learnCode030(addr);
        if (codeKey_ == page) {
            DirectCache<16, 4>& c = cache_.c030.inst;
            const bool on = (cacr_ & 1) && !cacheDisabled_;
            const uint32_t tag = (addr & ~0xffu) | (uint32_t)sflag_;
            if (on && c.hit(addr, tag)) return hold020(addr, key, c.data[c.slot(addr)]);
            const uint8_t* const p = codeHost_ + (addr & 0xfffc);
            const uint32_t v = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
            cycles_ += codeWaits_ + (t020_.counting ? 0u : 2u);
            if (t020_.counting) t020_.fetchCycles++;
            t020_.fetchLongs++;
            fetchLa_ = addr & ~3u;
            if (on && codeFill_ && !(cacr_ & 2)) c.store(addr, tag, v), xlatCi_ = false;
            return hold020(addr, key, v);
        }
    }
    if ((cacr_ & 1) && !cacheDisabled_) {
        const uint32_t tag = (addr & ~0xffu) | (uint32_t)(fcProg() >> 2);
        if (MODEL == 3) {
            const DirectCache<16, 4>& c = cache_.c030.inst;
            if (!atcBad_ && c.hit(addr, tag)) return hold020(addr, key, c.data[c.slot(addr)]);
        } else {
            const DirectCache<64, 1>& c = cache_.inst020;
            if (c.hit(addr, tag)) return hold020(addr, key, c.data[c.slot(addr)]);
        }
        return fetchFill020(addr, key);
    }
    return fetchUncached020(addr, key); // skip the cache checks in fetchLong020()
}

template <int MODEL> uint16_t Core<MODEL>::fetchUncached020(uint32_t addr, uint32_t key) {
    return hold020(addr, key, busFetch020(addr & ~3u, fcProg()));
}

template <int MODEL> uint16_t Core<MODEL>::fetchFill020(uint32_t addr, uint32_t key) {
    return hold020(addr, key, fetchLong020(addr & ~3u, fcProg()));
}

// The same when there is a long word whose fetch failed, or images from a $B frame (src/m68020_fault.inc)
template <int MODEL> uint16_t Core<MODEL>::fetchHooked020(uint32_t addr, uint32_t key) {
    const int fc = fcProg();
    // The second word of a long word whose first one is not wanted (a jump there): an image is enough for it,
    // and one whose fetch failed gives 0 without a bus cycle, although the first word may be good
    if (addr & 2) {
        uint16_t image = 0;
        if (image020(addr, image) || pfMarked020(addr, fc)) return image;
    }
    uint32_t v;
    if (!fetchSpecial020(addr & ~3u, fc, v)) v = fetchLong020(addr & ~3u, fc);
    return hold020(addr, key, v);
}

// The long word at addr (a multiple of 4): from the cache, or from the Bus. A bus error in the read of a miss that the
// cache would store leaves the entry invalid (UM 5-56); with F = 1, E = 0 or CDIS the entry stays as it was
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::fetchLong020(uint32_t addr, int fc) {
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
    const uint32_t v = readCycles020<4, true, true, false>(addr, fc);
    t020_.fetching = false;
    t020_.fetchLongs++;
    return v;
}

} // namespace detail
} // namespace m68k
