// MC68060: address translation, Core<MODEL> with MODEL == 6 (included from m68k_core.inc). Source: M68060 User's Manual
// (UM60) section 4, 8-22 to 8-27 and D-23. The TTRs, the ATCs, the table search and PFLUSH are the code of the 68040
// (src/m68040_mmu.inc), with these differences:
// - Without a TTR that matches and with TC.E = 0 the access has the default attributes DCO and DWO, or DCI, of TC
//   (4-4). translate040_ is false while they are 0 too
// - A search that fails makes no entry (4-26), and what it found goes into the FSLW, as there is no MMUSR
// - NAD and NAI: a miss searches, but makes no entry (4-4)
// - The searches do not look into the data cache (4-19)
// - PLPAR and PLPAW in place of PTEST
//
// Choices where the manual is open or contradicts itself:
// - No entry after a protection fault: 4-22 and 4-26 say so; 8-26 says that the ATC "has been updated" and has to be
//   flushed. An entry that was there before stays
// - A write ends its search at the first table descriptor with W = 1 (4-22), without U of this descriptor; those before
//   it have got theirs. A page descriptor with W = 1, or below one with it, is not changed by a write (Table 4-1)
// - S comes before W, if a page has both: SP and not WP in the FSLW
// - The half size: Core::atcSets040()
// - The counter for the replacement starts with 0, and each translation through that ATC counts (4-27), PLPA too
// - TAS and CAS translate their operand once, as a write (4-13, 4-28), before the locked accesses. The read of an
//   instruction that writes its operand back without a lock, such as ADD Dn,<ea>, is a read here; the write is
//   translated again
// - The write of a bit field in 5 bytes: writeField060()

namespace m68k {
namespace detail {

// As translate040(). fault_ has the bits of the FSLW: with false the reason, otherwise TTR or 0
template <int MODEL> bool Core<MODEL>::translate060(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode) {
    M68060Unit& u = *unit060_;
    pa = la;
    mode = Unit040::BYPASS;
    u.fault_ = 0;
    const int unit = (fc & 3) - 1; // 0: data, 1: instructions
    if (unit < 0 || unit > 1) return true;
    mode = Unit040::WRITE_THROUGH;
    if (!translate040_) return true;
    const int k = knownEntry040(la, fc, write ? Unit040::KNOWN_WRITE : Unit040::KNOWN_READ);
    if (k >= 0) { // the fast path (src/m68040_mmu.inc)
        const uint32_t e = u.atcData_[unit][k], in = pageSize040() - 1;
        u.atcCounter_[unit] = (u.atcCounter_[unit] + 1) & 3;
        pa = (e & ~in) | (la & in);
        mode = (e >> 5) & 3;
        return true;
    }
    if (const uint32_t t = matchTtr040(la, fc)) {
        mode = (t >> 5) & 3;
        const bool denied = write && (t & mmu040::W);
        u.fault_ = denied ? mmu060::TTR | mmu060::WP : mmu060::TTR;
        return !denied;
    }
    const uint32_t tc = tcOf(u);
    if (!(tc & TC040_E)) { // DCO 9-8, DWO 5, DCI 4-3
        mode = (tc >> (unit == 0 ? 8 : 3)) & 3;
        if (!(write && (tc & 0x20))) return true;
        u.fault_ = mmu060::WP;
        return false;
    }

    const uint32_t offset = pageSize040() - 1;
    u.atcCounter_[unit] = (u.atcCounter_[unit] + 1) & 3;
    bool hit;
    const int i = slot040(la, fc, hit);
    uint32_t d = u.atcData_[unit][i];
    // A user's entry never has S: a search that finds S makes none
    if (hit && write && (d & mmu040::W)) {
        u.fault_ = mmu060::WP;
        return false;
    }
    if (!hit || (write && !(d & mmu040::M))) {
        walk060(unit); // src/m68060_timing.inc
        inWalk_ = true; // for the time of its bus cycles (busCycle020())
        d = searchTables040(BusWalk040{this}, la, fc, write);
        inWalk_ = false;
        if (!(d & mmu040::R)) {
            u.fault_ = d;
            return false;
        }
        if (hit || !(tc & (0x2000u >> unit))) { // NAD, NAI; a write still updates the entry that is there (4-4)
            if (unit || u.known_[unit][i]) u.dropPage(unit, u.atcTag_[unit][i]);
            u.atcTag_[unit][i] = atcTag040(la, fc);
            u.atcData_[unit][i] = d;
            u.known_[unit][i] = 0;
            hit = true;
        }
    }
    if (hit) learnEntry040(i, la, fc);
    pa = (la & offset) | (d & ~offset);
    mode = (d >> 5) & 3;
    return true;
}

// The write of a bit field in 5 bytes, v, with slow040_: one operand, whose first bytes, up to the long word boundary,
// are a bus cycle or more of their own. Every page is translated once, before the first write. After it a search could
// fail (with NAD each access searches), and the instruction would start again with a part changed. Under the lock of
// BUSCR both parts go to the Bus, and LE ends it after the second one
template <int MODEL> void Core<MODEL>::writeField060(uint32_t addr, uint64_t v) {
    const int fc = fcData(), first = 4 - (int)(addr & 3), rest = 5 - first;
    operand060(); // an operand for each part, as on the other paths: they do not pass writeCycles040()
    noteAccess040(addr, 5, (uint32_t)v, fc, true);
    if (const uint8_t why = locate040(addr, 5, fc, true)) atcFault040(why);
    const M68060Unit& u = *unit060_;
    const bool fast = !lock060_;
    const bool held = holdLock060(); // until the last part (cleared also by writeBuscr060() and exceptionBuscr060())
    writePart060(0, u.physical_[0], (uint32_t)(v >> (8 * rest)), first, fc, fast);
    operand060();
    if (u.firstPart_ == 5) writePart060(0, u.physical_[0] + (uint32_t)first, (uint32_t)v, rest, fc, fast);
    else writePart060(1, u.physical_[1], (uint32_t)v, rest, fc, fast);
    endOperand060(held);
}

// PLPAW (An) and PLPAR (An) (bit 6) (UM60 4-30, D-23), in supervisor mode: An becomes the physical address of An in the
// space of DFC, with the search and the history bits of a write or a read. If that would fault, the access error, An
// unchanged. Choices: always in the data MMU, as MOVES, so DFC = 0, 3, 4 and 7 change nothing; the FSLW is that of a
// byte access
template <int MODEL> void Core<MODEL>::opPlpa060(uint16_t op) {
    const int reg = op & 7, fc = (dfc_ & 3) == 2 ? (int)dfc_ - 1 : (int)dfc_;
    const bool write = !(op & 0x40);
    uint32_t pa;
    uint8_t mode;
    noteAccess040(a_[reg], 1, 0, fc, write);
    if (!translate060(a_[reg], fc, write, pa, mode)) atcFault040(Unit040::ATC_FAULT);
    a_[reg] = pa;
    prefetch();
}

} // namespace detail
} // namespace m68k
