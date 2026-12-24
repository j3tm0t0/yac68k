// The MC68030's on-chip caches (UM30 section 6): Core<MODEL> with MODEL == 3. Included by src/m68k_core.inc. The
// storage (CpuCore::cache_.inst030, a DirectCache<16, 4>) and CACR's clear operations are in CpuCore
// (include/yac68k/m68k.h). The data cache comes with M12.8.
//
// The instruction cache (UM30 6-4 to 6-6, 6-20 to 6-23): 16 lines of 4 long words, a valid bit per long word, the tag
// logical address bits 31-8 and FC2; A7-A4 select the line, A3-A2 the long word. Instruction fetches go through the
// holding register as on the 68020 (src/m68020_cache.inc, figure 6-2), and the long word that it misses comes from
// here:
// - While CACR.EI = 1 and CDIS is not asserted, a hit gives the long word without translation or bus cycle (UM30 6-3):
//   no ATC history bit, no table search. The one exception: an ATC entry with B for the address (atcBlocks()).
// - A miss reads the long word through the translation. It is stored unless CACR.FI = 1 or the translation has CI set
//   (CIOUT; UM30 6-3, 6-4): a tag that differs replaces the line, so the other three long words become invalid; a tag
//   that matches fills only the missing long word (UM30 6-6). A bus error in the read marks the long word invalid,
//   whatever tag it had (UM30 6-15, 7-83); a fault of the translation (no bus cycle), FI = 1 or CIOUT leaves it.
// - Every fill is a single entry (UM30 6-10): IBE is stored, but bursts need a synchronous bus with burst support,
//   which comes with M12.9. CIIN (the Bus's cache inhibit input) comes with M12.8.
// - Data writes do not change the instruction cache: code that a program writes runs stale from the cache until CI,
//   CEI or a miss replaces it.
// - CEI clears the long word that CAAR bits 7-2 select without a tag compare, CI all, whatever EI and FI are; reset
//   clears all and CACR (UM30 6-20 to 6-23). A change of model clears all.

namespace m68k {
namespace detail {

// The long word at addr (a multiple of 4) while the cache is enabled (CACR.EI = 1, CDIS not asserted: fetchLong020())
template <int MODEL> uint32_t Core<MODEL>::fetchLong030(uint32_t addr, int fc) {
    DirectCache<16, 4>& c = cache_.inst030;
    const uint32_t tag = (addr & ~0xffu) | (uint32_t)(fc >> 2);
    if (c.hit(addr, tag) && !(atcBad_ && atcBlocks(addr, fc))) return c.data[c.slot(addr)];
    xlatCi_ = false; // translate() sets it when TTx or the ATC translates
    if (!(cacr_ & 2)) fillSlot_ = (uint8_t)(c.slot(addr) + 1);
    t020_.fetching = true; // as in fetchLong020()
    fetchLa_ = addr;
    const uint32_t v = readCycles<4>(addr, fc);
    t020_.fetching = false;
    t020_.fetchLongs++;
    fillSlot_ = 0;
    if (!(cacr_ & 2) && !xlatCi_) c.store(addr, tag, v);
    return v;
}

} // namespace detail
} // namespace m68k
