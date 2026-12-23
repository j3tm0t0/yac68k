// MC68030 paged memory management unit: Core<MODEL> with MODEL == 3 (included from m68k_core.inc).
//
// Sources: MC68030 Enhanced 32-bit Microprocessor User's Manual, third edition (UM30), section 9; M68000 Family
// Programmer's Reference Manual (PRM). The registers are in CpuCore (tc_, crp_, srp_, tt0_, tt1_, mmusr_; their
// checks for Cpu::setMmuRegisters() are in src/m68k_state.cpp).
//
// The line F words of coprocessor ID 0, which is the MMU on the 68030 and never a coprocessor (UM30 1-13, 10-4). None
// of them is a PMMU instruction yet (M12.4): each takes the rule of the encodings that the 68030 does not support (UM30
// 8-10, 9-64, 12-4): a privilege violation in user mode, the line F exception in supervisor mode.
//
// Address translation (UM30 9-14 to 9-43): each bus cycle of a 68030 access is translated in readCycles() /
// writeCycles() (src/m68020_bus.inc), from its logical address and function code:
// - CPU space (FC 7) is never translated;
// - TT0 or TT1 matching: physical = logical (UM30 9-16, 9-57 to 9-59);
// - TC.E = 0: physical = logical;
// - otherwise the ATC (CpuCore::atcTag_ / atcData_), and on a miss a table search that loads it. The access is then
//   retried, and takes a bus error if the entry has B, or for a write or read-modify-write if it has WP. A write or
//   read-modify-write to an entry with M = 0 searches the tables again to set M, and replaces that entry (UM30 9-15,
//   9-19).
// A read-modify-write access (TAS, CAS, CAS2: Bus::busLock() is held) counts as a write for WP and M (UM30 8-31, 9-22)
// and matches TTx only with RWM = 1. Faults are bus errors at the logical address.
//
// The table search (UM30 9-28 to 9-44, figures 9-25 to 9-29) reads and writes physical addresses with FC 5 through
// the bus cycles of the 68020 (port widths, classes, wait states, fast pages), with Bus::busLock(true) before its first
// access and busLock(false) after its last (none for a search without accesses). Inside TAS, CAS or CAS2, whose lock is held already, it makes no busLock
// calls of its own. A short descriptor is one long read; a long one two, the long word with DT and the status bits
// first, also when it is invalid. A descriptor is written back, one long write of the long word with U and M, only
// when U or M changes. Cpu::busError() in a search ends it and loads the entry with B.
//
// Points where the manual is unclear, and the choice made here:
// - The limit of an early termination page descriptor (long format) is checked against the next index field, as UM30
//   9-22 and 9-33 say, also at the function code level (the flowchart of figure 9-28 omits the function code level).
//   A root pointer with DT = 1 checks its limit against the TIA field whatever FCL is (UM30 9-53).
// - Physical address of an early termination: the page address plus the logical address with the bits of the index
//   fields used so far and the page offset cleared (UM30 9-34, figure 9-27); the initial shift bits are not used in
//   the search, so they stay in that sum. The page offset comes from the logical address (UM30 9-20).
// - WP and S of a descriptor count from that descriptor on: a user access does not set U (or M) in a descriptor with
//   S = 1, nor in any later one; M is not set in a page descriptor whose own WP is set (UM30 9-21, 9-22, 9-32).
// - An indirect descriptor (DT 2 or 3 at the last level) has no status bits (figures 9-17, 9-18): it is not written
//   and its bits do not count; the page descriptor it points to is updated as any page descriptor.
// - A root pointer with DT = 1 has no descriptor to hold M: the entry gets M = 1 for a write or read-modify-write.
//   Its table address is added to the page address bits of the logical address; its bits below the page size are
//   not used, as an ATC entry holds a page frame and the page offset is not translated (UM30 9-18 to 9-20, 9-53
//   "an ATC entry ... within the current page").
// - A root pointer with DT = 0 (possible only as the zero CRP / SRP after a change of model) gives B.
// - An entry with M = 0 that a write finds is replaced in place by the new search.

namespace m68k {
namespace detail {

template <int MODEL> void Core<MODEL>::opMmu(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    opLineF(op);
}

// The physical address of a bus cycle at the logical address la in the space fc. write: the cycle writes; rmw: it
// belongs to a read-modify-write sequence. CPU space (FC 7) never comes here: it has its own Bus calls
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::translate(uint32_t la, int fc, bool write, bool rmw) {
    if (((tc_ & TC_E) | ((tt0_ | tt1_) & TT_E)) == 0) return la;
    return translateSlow(la, fc, write, rmw);
}

// TTx: A31-A24 against the base with the mask, the function code likewise; R/W must match unless RWM = 1, and a
// read-modify-write access matches only with RWM = 1 (UM30 9-16, 9-58)
template <int MODEL> bool Core<MODEL>::ttMatch(uint32_t tt, uint32_t la, int fc, bool write, bool rmw) {
    if (!(tt & TT_E) || (((la >> 24) ^ (tt >> 24)) & ~(tt >> 16) & 0xff) != 0) return false;
    if ((((uint32_t)fc ^ (tt >> 4)) & ~tt & 7) != 0) return false;
    if (tt & TT_RWM) return true;
    return !rmw && ((tt & TT_RW) != 0) == !write;
}

template <int MODEL> uint32_t Core<MODEL>::translateSlow(uint32_t la, int fc, bool write, bool rmw) {
    if (ttMatch(tt0_, la, fc, write, rmw) || ttMatch(tt1_, la, fc, write, rmw) || !(tc_ & TC_E)) return la;
    const bool wr = write || rmw;
    const uint32_t page = ~(((uint32_t)1 << ((tc_ >> 20) & 15)) - 1); // the page address bits (PS = 8 to 15)
    const uint32_t key = (la & 0xffffff00u) | (uint32_t)fc << 1 | ATC_V;
    int i = 0;
    while (i < ATC_ENTRIES && ((atcTag_[i] ^ key) & (page | 0xf)) != 0) i++;
    if (i == ATC_ENTRIES || (wr && (atcData_[i] & (ATC_M | ATC_WP | ATC_B)) == 0)) i = atcLoad(la, fc, wr, i);
    atcUsed_ |= (uint32_t)1 << i;
    const uint32_t d = atcData_[i];
    if ((d & ATC_B) || (wr && (d & ATC_WP))) busError(la, write, fc);
    return (d & page) | (la & ~page);
}

// The entry for a new translation: an invalid one first, otherwise the first from atcNext_ on whose history bit is
// clear, clearing the bits it passes
template <int MODEL> int Core<MODEL>::atcVictim() {
    for (int i = 0; i < ATC_ENTRIES; i++)
        if (!(atcTag_[i] & ATC_V)) return i;
    for (;;) {
        const int i = atcNext_;
        atcNext_ = (uint8_t)(i + 1 == ATC_ENTRIES ? 0 : i + 1);
        const uint32_t bit = (uint32_t)1 << i;
        if (!(atcUsed_ & bit)) return i;
        atcUsed_ &= ~bit;
    }
}

// Search the tables for la and load the result into entry slot (ATC_ENTRIES: a new entry). Returns the entry
template <int MODEL> int Core<MODEL>::atcLoad(uint32_t la, int fc, bool wr, int slot) {
    if (slot == ATC_ENTRIES) slot = atcVictim();
    const uint32_t data = searchCaught(la, fc, wr);
    atcTag_[slot] = (la & 0xffffff00u) | (uint32_t)fc << 1 | ATC_V;
    atcData_[slot] = data;
    return slot;
}

// searchTables() with the bus lock from its first access to its last (walkLock()), unless TAS, CAS or CAS2 holds it; a
// search without an access makes no busLock calls. Cpu::busError() in the search ends it: the entry gets B
template <int MODEL> uint32_t Core<MODEL>::searchCaught(uint32_t la, int fc, bool wr) {
    // volatile: the value lives across setjmp (a longjmp back may leave other locals with stale values)
    volatile uint32_t data = ATC_B;
    walkLocked_ = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inWalk_ = false;
    } else {
        inWalk_ = true;
        data = searchTables(la, fc, wr);
        inWalk_ = false;
    }
    if (walkLocked_) walkLocked_ = false, bus_->busLock(false);
    return data;
}

namespace mmu {
// Descriptor bits (UM30 9-21 to 9-27): DT 1-0, WP 2, U 3, M 4 and CI 6 (page descriptors), S 8 (long format)
enum : uint32_t { WP = 4, U = 8, M = 0x10, CI = 0x40, S = 0x100 };
// The limit of a long descriptor or a root pointer (L/U in bit 31, LIMIT in 30-16 of the long word with DT) against
// the index of the next level (UM30 9-22, 9-32, figure 9-28)
inline bool outOfLimit(uint32_t d, uint32_t index) {
    const uint32_t limit = (d >> 16) & 0x7fff;
    return (d & 0x80000000u) ? index < limit : index > limit;
}
} // namespace mmu

// The status of an ATC entry from its page descriptor pd (CI and M) and the WP bits of the search
template <int MODEL> uint32_t Core<MODEL>::atcBits(uint32_t pd, bool wp) {
    uint32_t b = wp ? (uint32_t)ATC_WP : 0u;
    if (pd & mmu::CI) b |= ATC_CI;
    if (pd & mmu::M) b |= ATC_M;
    return b;
}

// The table search for la in the space fc (wr: a write or read-modify-write access). Returns the ATC entry's data.
// Kept out of searchCaught(), whose setjmp a bus error returns to: no local variable here is used after it
template <int MODEL> uint32_t Core<MODEL>::searchTables(uint32_t la, int fc, bool wr) {
    const uint32_t tc = tc_;
    const uint32_t page = ~(((uint32_t)1 << ((tc >> 20) & 15)) - 1);
    const int is = (tc >> 16) & 15;
    // TIA to TID, and 0 after TID: a level is the last when the next field is 0
    const int ti[5] = {(int)(tc >> 12) & 15, (int)(tc >> 8) & 15, (int)(tc >> 4) & 15, (int)tc & 15, 0};
    const bool user = !(fc & 4);
    const uint64_t rp = (fc & 4) && (tc & TC_SRE) ? srp_ : crp_; // UM30 9-28, table 9-2
    uint32_t hi = (uint32_t)(rp >> 32), addr = (uint32_t)rp & 0xfffffff0u;
    int used = is; // logical address bits used so far, from the top: the initial shift, then the index fields
    // A root pointer with DT = 0 cannot be loaded (UM30 9-53), but the zero CRP and SRP of a change of model can stay
    // while TC is enabled (Cpu::setMmuRegisters() does not check a register it does not change): no search
    if ((hi & 3) == 0) return ATC_B;
    if ((hi & 3) == 1) {
        // Early termination at the root: physical = table address + logical address (UM30 9-34, 9-53)
        if (mmu::outOfLimit(hi, (la << is) >> (32 - ti[0]))) return ATC_B;
        return ((addr + (la & page)) & page) | (wr ? (uint32_t)ATC_M : 0u);
    }
    int size = (hi & 3) == 2 ? 4 : 8; // of the descriptors in the table that addr points to
    bool limit = !(tc & TC_FCL);      // the root's limit applies to TIA, not to the function code (UM30 9-53)
    bool wp = false, s = false;
    for (int x = (tc & TC_FCL) ? -1 : 0;; x++) {
        uint32_t index;
        if (x < 0) {
            index = (uint32_t)fc;
        } else {
            index = (la << used) >> (32 - ti[x]);
            if (limit && mmu::outOfLimit(hi, index)) return ATC_B;
            used += ti[x];
        }
        uint32_t pa = addr + index * (uint32_t)size;
        uint32_t d = walkRead(pa);
        uint32_t lo = size == 8 ? walkRead(pa + 4) : d;
        if ((d & 3) == 0) return ATC_B;
        const bool last = ti[x + 1] == 0;
        if ((d & 3) != 1 && last) {
            // An indirect descriptor: the page descriptor at its address, handled below (UM30 9-34, 9-37)
            size = (d & 3) == 2 ? 4 : 8;
            pa = lo & 0xfffffffcu;
            d = walkRead(pa);
            lo = size == 8 ? walkRead(pa + 4) : d;
            if ((d & 3) != 1) return ATC_B;
        }
        wp = wp || (d & mmu::WP);
        s = s || (size == 8 && (d & mmu::S));
        const bool denied = user && s;
        if ((d & 3) == 1) {
            // A page descriptor: at the last level a normal one, above it an early termination (UM30 9-33)
            const uint32_t nd = d | mmu::U | (wr && !wp && !denied ? (uint32_t)mmu::M : 0u);
            if (!denied && nd != d) walkWrite(pa, nd);
            if (!last && size == 8 && mmu::outOfLimit(d, (la << used) >> (32 - ti[x + 1]))) return ATC_B;
            if (denied) return ATC_B;
            uint32_t phys = lo & 0xffffff00u;
            // Early termination: plus the logical address with the index bits used and the page offset cleared
            if (!last) phys += la & page & ~((0xffffffffu >> is) & ~(0xffffffffu >> used));
            return (phys & page) | atcBits(nd, wp);
        }
        // A table descriptor
        if (!denied && !(d & mmu::U)) walkWrite(pa, d | mmu::U);
        limit = size == 8;
        hi = d;
        addr = lo & 0xfffffff0u;
        size = (d & 3) == 2 ? 4 : 8;
    }
}

} // namespace detail
} // namespace m68k
