// MC68040: address translation, Core<MODEL> with MODEL == 4 (included from m68k_core.inc). Source: M68040 User's Manual
// (UM40) section 3, 7-26 and 8.4.6. The registers, both ATCs and the counters are in M68040Unit.
//
// An operand is translated once for each page that it touches, before its first bus cycle; an instruction fetch once
// per long word. translate040_ is false while TC and the four TTRs are off: then no address changes. In this order:
// - MOVES with function code 0, 3, 4 or 7: not translated (Table 3-2)
// - a transparent translation register that matches, the first one before the second (UM40 3-30)
// - TC.E = 0: the physical address is the logical one (UM40 3-4)
// - the ATC, after a table search if it has no entry or a write finds M = 0 (Figures 3-9, 3-10, 3-22)
// A read of TAS, CAS and CAS2 counts as a write (UM40 8-28). A fault is an access error with the ATC bit
// (src/m68040_fault.inc). A failed search makes an entry too, with which every access faults until it is flushed.
// With the address comes the cache mode of the page, for src/m68040_cache.inc.
//
// Choices where the manual is open:
// - Both pages of an operand are translated before its first bus cycle, so that no part of it is done twice. On the
//   chip the access to the first page "always happens twice" (UM40 4-3)
// - The counter for the replacement starts with 0, and each translation through that ATC counts (UM40 3-29)
// - The scheduled write of U in a table descriptor is done also if the read of the next descriptor has a bus error
//   (Figure 3-10: the write comes before the check)
// - A user access to a supervisor page sets U, but not M (UM40 3-21; Figure 3-10 does not look at S)

namespace m68k {
namespace detail {

namespace mmu040 {
// Bits of the descriptors (Figures 3-11, 3-12). atcData_ has the format of the MMUSR (Figure 3-6): a page descriptor
// without U, W of all levels, R, and B after a bus error in the search
enum : uint32_t { R = 1, T = 2, W = 4, U = 8, M = 0x10, S = 0x80, G = 0x400, B = 0x800 };
enum : uint32_t { KEPT = 0x7f0 }; // of a page descriptor: G, U1, U0, S, CM, M
enum : uint32_t { TABLE = 2, INDIRECT = 2, TYPE = 3, PAGE = 1 };
} // namespace mmu040

// The transparent translation register that matches an access with function code fc (1, 2, 5 or 6), or 0
template <int MODEL> uint32_t Core<MODEL>::matchTtr040(uint32_t la, int fc) const {
    const Mmu040Registers& m = unit040_->mmu_;
    const bool program = (fc & 3) == 2;
    const uint32_t tt[2] = {program ? m.itt0 : m.dtt0, program ? m.itt1 : m.dtt1};
    for (uint32_t t : tt) { // base 31-24, mask 23-16; S field 0: user, 1: supervisor, 2 and 3: both (Figure 3-5)
        if (!(t & TT040_E) || (((t ^ la) >> 24) & ~(t >> 16) & 0xff)) continue;
        if (!(t & 0x4000) && ((t >> 13) & 1) != (uint32_t)(fc >> 2)) continue;
        return t;
    }
    return 0;
}

// The entry of la in the ATC for fc (hit), or the one that a new entry replaces
template <int MODEL> int Core<MODEL>::slot040(uint32_t la, int fc, bool& hit) const {
    const M68040Unit& u = *unit040_;
    const int unit = (fc & 3) - 1;
    const int set = (int)(la / pageSize040() & 15) * 4;
    const uint32_t key = atcTag040(la, fc);
    int invalid = -1;
    hit = true;
    for (int i = set; i < set + 4; i++) {
        if (u.atcTag_[unit][i] == key) return i;
        if (invalid < 0 && !(u.atcTag_[unit][i] & 1)) invalid = i;
    }
    hit = false;
    return invalid >= 0 ? invalid : set + u.atcCounter_[unit];
}

// A table search, whose result goes into entry i. Returns atcData_
template <int MODEL> uint32_t Core<MODEL>::loadAtc040(int i, uint32_t la, int fc, bool write) {
    const int unit = (fc & 3) - 1;
    inWalk_ = true; // for the time of its bus cycles (busCycle020())
    const uint32_t d = searchTables040(BusWalk040{this}, la, fc, write);
    inWalk_ = false;
    unit040_->atcTag_[unit][i] = atcTag040(la, fc);
    unit040_->atcData_[unit][i] = d;
    return d;
}

// The physical address of la for an access with function code fc, and its cache mode. False: an ATC fault
template <int MODEL> bool Core<MODEL>::translate040(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode) {
    pa = la;
    mode = M68040Unit::BYPASS;
    const int space = fc & 3; // 1: data, 2: program
    if (space == 0 || space == 3) return true;
    M68040Unit& u = *unit040_;
    mode = M68040Unit::WRITE_THROUGH; // without translation (UM40 4-6)
    if (!translate040_) return true;
    if (const uint32_t t = matchTtr040(la, fc)) {
        mode = (t >> 5) & 3;
        return !(write && (t & mmu040::W));
    }
    if (!(u.mmu_.tc & TC040_E)) return true;

    const uint32_t offset = pageSize040() - 1;
    const int unit = space - 1;
    u.atcCounter_[unit] = (u.atcCounter_[unit] + 1) & 3;
    bool hit;
    const int i = slot040(la, fc, hit);
    uint32_t d = u.atcData_[unit][i];
    const bool denied = (d & mmu040::S) && !(fc & 4);
    if (!hit || (write && (d & (mmu040::R | mmu040::W | mmu040::M)) == mmu040::R && !denied))
        d = loadAtc040(i, la, fc, write);
    if (!(d & mmu040::R) || ((d & mmu040::S) && !(fc & 4)) || (write && (d & mmu040::W))) return false;
    pa = (d & ~offset) | (la & offset);
    mode = (d >> 5) & 3;
    return true;
}

// Cpu::translate(): what translate040() would do now for a read or a write, without the bus and without a change. The
// descriptors come from peek040(). U and M are not written: if tables overlap so that a search reads a descriptor that
// it has changed itself, the result can differ
template <int MODEL> void Core<MODEL>::translateOnly040(uint32_t la, int fc, bool write, Translation& t) const {
    const int unit = (fc & 3) - 1;
    if (unit != 0 && unit != 1) {
        t.cacheMode = CacheMode::Noncachable; // MOVES: past the caches
        return;
    }
    const M68040Unit& u = *unit040_;
    if (const uint32_t tt = matchTtr040(la, fc)) {
        t.source = TranslationSource::Transparent;
        t.cacheMode = (CacheMode)((tt >> 5) & 3);
        t.writeProtected = (tt & mmu040::W) != 0;
        if (write && t.writeProtected) t.fault = TranslationFault::WriteProtected;
        return;
    }
    if (!(u.mmu_.tc & TC040_E)) return;
    bool hit;
    const int i = slot040(la, fc, hit);
    uint32_t d = hit ? u.atcData_[unit][i] : 0;
    const bool hidden = (d & mmu040::S) && !(fc & 4); // from a user access
    if (!hit || (write && (d & (mmu040::R | mmu040::W | mmu040::M)) == mmu040::R && !hidden)) {
        t.source = TranslationSource::Tables;
        d = searchTables040(PeekWalk040{this}, la, fc, write);
        if (!(d & mmu040::R)) t.fault = d & mmu040::B ? TranslationFault::Unreadable : TranslationFault::Invalid;
    } else {
        t.source = TranslationSource::Atc;
        if (!(d & mmu040::R)) t.fault = TranslationFault::FailedBefore;
    }
    if (t.fault != TranslationFault::None) {
        t.physical = 0;
        return;
    }
    const uint32_t offset = pageSize040() - 1;
    t.physical = (d & ~offset) | (la & offset);
    t.cacheMode = (CacheMode)((d >> 5) & 3);
    t.writeProtected = (d & mmu040::W) != 0;
    t.supervisorOnly = (d & mmu040::S) != 0;
    if (t.supervisorOnly && !(fc & 4)) t.fault = TranslationFault::Supervisor;
    else if (write && t.writeProtected) t.fault = TranslationFault::WriteProtected;
}

// The table search (Figures 3-9 and 3-10). Returns atcData_ for the page. If a descriptor is invalid, only W of those
// before it; if an access has a bus error, only B. walk: the accesses, those of the bus (BusWalk040) or of
// translateOnly040() (PeekWalk040)
template <int MODEL>
template <class WALK>
uint32_t Core<MODEL>::searchTables040(WALK walk, uint32_t la, int fc, bool write) const {
    const Mmu040Registers& m = unit040_->mmu_;
    const uint32_t offset = pageSize040() - 1;
    const bool large = offset != 0xfff;
    const uint32_t index[3] = {la >> 25, (la >> 18) & 0x7f, (la & 0x3ffff) / (offset + 1)};
    uint32_t table = fc & 4 ? m.srp : m.urp, at = 0, d = 0, wp = 0;
    uint32_t usedAt = 0, used = 0; // U of the descriptor before: written after the read of the next one
    for (int level = 0;; level++) {
        at = table | index[level] << 2;
        bool ok = walk.read(at, d);
        if (used && !walk.write(usedAt, used)) ok = false;
        used = 0;
        if (!ok) return mmu040::B;
        if (level == 2) break;
        if (!(d & mmu040::TABLE)) return wp;
        wp |= d & mmu040::W;
        if (!(d & mmu040::U)) {
            usedAt = at;
            used = d | mmu040::U;
        }
        table = d & (level == 0 ? 0xfffffe00u : large ? 0xffffff80u : 0xffffff00u);
    }
    if ((d & mmu040::TYPE) == mmu040::INDIRECT) {
        at = d & ~3u;
        if (!walk.read(at, d)) return mmu040::B;
    }
    if (!(d & mmu040::PAGE)) return wp; // also a second indirect one (UM40 3-17)
    wp |= d & mmu040::W;
    const bool denied = (d & mmu040::S) && !(fc & 4);
    if (write && !wp && !denied && !(d & mmu040::M)) {
        d |= mmu040::U | mmu040::M;
        if (!walk.write(at, d)) return mmu040::B;
    } else if (!(d & mmu040::U)) {
        if (!walk.setUsed(at, d)) return mmu040::B;
    }
    return (d & ~offset) | (d & mmu040::KEPT) | wp | mmu040::R;
}

// Sets U in the page descriptor at the address at with a locked read-modify-write (UM40 3-21); d: what it read. In CAS2
// the lock can be there already, if one of its operands took the place of the other in the ATC. False: bus error
template <int MODEL> bool Core<MODEL>::walkSetUsed040(uint32_t at, uint32_t& d) {
    const bool lock = !busLocked_;
    if (lock) bus_->busLock(true);
    const bool ok = walkRead040(at, d, true) && tryWrite040(at, d | mmu040::U, 4, FC_SUPER_DATA, true);
    if (lock) bus_->busLock(false);
    return ok;
}

// A descriptor from memory, at a physical address. False: bus error
template <int MODEL> YAC68K_NOINLINE bool Core<MODEL>::tryRead040(uint32_t pa, uint32_t& d) {
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        d = readPart040(pa, 4, FC_SUPER_DATA, true);
        inIack_ = false;
        return true;
    }
}

// The bus cycles of a part of an operand (1 to 4 bytes inside a page) at a physical address
template <int MODEL> uint32_t Core<MODEL>::readPart040(uint32_t pa, int left, int fc, bool fast) {
    uint32_t v = 0;
    while (left > 0) {
        CycleClass c;
        const uint8_t* p = cyclePage(pa, fc, false, c);
        const int n = pieceBytes040(pa, left);
        chargeCycle(c, n, false);
        uint32_t part = 0;
        if (p && fast) {
            p += pa & 0xffff;
            for (int i = 0; i < n; i++) part = part << 8 | p[i];
        } else {
            part = busReadCycle(pa, n, fc);
        }
        v = n == 4 ? part : v << (8 * n) | part;
        pa += (uint32_t)n;
        left -= n;
    }
    return v;
}

// Translates an operand: physical_[0] is the address of its first firstPart_ bytes, physical_[1] that of the rest, on
// the next page. Returns 0, or why there is an access error
template <int MODEL> uint8_t Core<MODEL>::locate040(uint32_t addr, int size, int fc, bool write) {
    M68040Unit& u = *unit040_;
    const uint32_t room = pageSize040() - (addr & (pageSize040() - 1));
    u.firstPart_ = (uint8_t)size;
    if (!translate040(addr, fc, write, u.physical_[0], u.mode_[0])) return M68040Unit::ATC_FAULT;
    if ((uint32_t)size <= room) return 0;
    u.firstPart_ = (uint8_t)room;
    if (translate040(addr + room, fc, write, u.physical_[1], u.mode_[1])) return 0;
    return M68040Unit::ATC_FAULT | M68040Unit::SECOND_PAGE;
}

// An ATC fault of the operand in access_, after which the instruction or the exception starts again
template <int MODEL> void Core<MODEL>::atcFault040(uint8_t why) {
    M68040Unit::Access& a = unit040_->access_;
    if (!inGroup0_) a.why = why; // otherwise the CPU halts
    group0(2, a.addr, a.write, a.fc);
}

// For readCycles040(), with slow040_. allocate: a miss in the data cache may make a new line
template <int MODEL>
uint32_t Core<MODEL>::readTranslated040(uint32_t addr, int size, int fc, bool fast, bool allocate) {
    if (size == 3) { // of a bit field: there is no operand of 3 bytes
        const int n = pieceBytes040(addr, 3);
        const uint32_t v = readTranslated040(addr, n, fc, fast);
        return v << (8 * (3 - n)) | readTranslated040(addr + (uint32_t)n, 3 - n, fc, fast);
    }
    noteAccess040(addr, size, 0, fc, false);
    if (const uint8_t why = locate040(addr, size, fc, busLocked_)) atcFault040(why);
    const M68040Unit& u = *unit040_;
    const int rest = size - u.firstPart_;
    const uint32_t v = readData040(u.physical_[0], u.firstPart_, fc, fast, u.mode_[0], allocate);
    return rest ? v << (8 * rest) | readData040(u.physical_[1], rest, fc, fast, u.mode_[1], allocate) : v;
}

// For writeCycles040(), with slow040_
template <int MODEL> void Core<MODEL>::writeSlow040(uint32_t addr, uint32_t v, int size, int fc, bool fast) {
    if (writeFaults_) return addWrite040(addr, size, v, fc);
    const uint8_t why = locate040(addr, size, fc, true);
    if (why) return addWrite040(addr, size, v, fc, why);
    const M68040Unit& u = *unit040_;
    const int rest = size - u.firstPart_;
    Written w = writeData040(u.physical_[0], v >> (8 * rest), u.firstPart_, fc, fast, u.mode_[0]);
    if (rest && w == Written::DONE)
        w = writeData040(u.physical_[1], v, rest, fc, fast, u.mode_[1]);
    else if (rest && w == Written::PUSHED)
        w = Written::PUSH_FIRST;
    if (w == Written::PUSHED || w == Written::PUSH_FIRST) addPush040();
    if (w == Written::FAILED || w == Written::PUSH_FIRST) addWrite040(addr, size, v, fc);
}

// For fetchLong040(), with slow040_
template <int MODEL> bool Core<MODEL>::fetchSlow040(uint32_t addr, int fc) {
    if (failedFetch_) return false;
    uint32_t pa;
    uint8_t mode;
    const bool atc = !translate040(addr, fc, false, pa, mode);
    if (!atc && (instCache040() && mode < M68040Unit::NONCACHABLE ? fetchCached040(pa, fc) : fetchPhysical040(pa, fc)))
        return true;
    if (inGroup0_) group0(2, addr, false, fc);
    failFetch040(addr, fc, atc);
    return false;
}

// For writeRestart(), with slow040_ and the operand in access_
template <int MODEL> void Core<MODEL>::writeRestartTranslated040() {
    const M68040Unit& u = *unit040_;
    const M68040Unit::Access& a = u.access_;
    if (const uint8_t why = locate040(a.addr, a.size, a.fc, true)) atcFault040(why);
    const int rest = a.size - u.firstPart_;
    if (dataCache040()) {
        Written w = writeData040(u.physical_[0], a.value >> (8 * rest), u.firstPart_, a.fc, true, u.mode_[0]);
        if (rest && w == Written::DONE) w = writeData040(u.physical_[1], a.value, rest, a.fc, true, u.mode_[1]);
        if (w == Written::FAILED) group0(2, a.addr, true, a.fc);
        if (w != Written::DONE) pushFault040();
        return;
    }
    writeRest040(u.physical_[0], a.value >> (8 * rest), u.firstPart_, a.fc, true);
    writeRest040(u.physical_[1], a.value, rest, a.fc, true);
}

// An operand of TAS, CAS or CAS2 before the bus is locked: every page that the instruction touches has to be writable
// before its first read (UM40 8-28), and of a table search only the read-modify-write is locked (UM40 3-21)
template <int MODEL> void Core<MODEL>::checkLocked040(uint32_t addr, int size) {
    if (!translate040_) return;
    noteAccess040(addr, size, 0, fcData(), false);
    if (const uint8_t why = locate040(addr, size, fcData(), true)) atcFault040(why | M68040Unit::LOCKED);
}

// Before FSAVE writes its first long word: the pages of all n have to be there (UM40 7-38). No write-back
template <int MODEL> void Core<MODEL>::checkFrame040(uint32_t addr, int n) {
    if (!translate040_) return;
    const uint32_t page = ~(pageSize040() - 1);
    for (int i = 0; i < n; i++) {
        const uint32_t a = addr + 4 * (uint32_t)i;
        if (i > 0 && !(((a - 1) ^ (a + 3)) & page)) continue; // on the page of the long word before
        noteAccess040(a, 4, 0, fcData(), true);
        if (const uint8_t why = locate040(a, 4, fcData(), true)) atcFault040(why | M68040Unit::ONLY_CHECKED);
    }
}

// PFLUSHN (An), PFLUSH (An), PFLUSHAN and PFLUSHA: bits 4-3 = 0 to 3 (PRM 6-35), in both ATCs, also with TC.E = 0
// (UM40 3-4). N: not the global entries. The function code is in DFC; with 0, 3, 4 and 7, which are undefined, the
// forms with An do nothing (a choice). As after MOVEC, the next words are fetched again
template <int MODEL> void Core<MODEL>::opPflush040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    M68040Unit& u = *unit040_;
    const bool all = (op & 0x10) != 0, global = (op & 8) != 0;
    if (all || (dfc_ & 3) == 1 || (dfc_ & 3) == 2) {
        const uint32_t key = atcTag040(a_[op & 7], dfc_);
        for (int unit = 0; unit < 2; unit++)
            for (int i = 0; i < 64; i++)
                if ((all || u.atcTag_[unit][i] == key) && (global || !(u.atcData_[unit][i] & mmu040::G)))
                    u.atcTag_[unit][i] = 0;
    }
    refetch();
}

// PTESTW (An) and PTESTR (An) (bit 5) (PRM 6-70, UM40 3-6, 3-33): the search of a write or a read with the function
// code in DFC, a new entry in the ATC for it, and the result in the MMUSR. A bus error in the search sets B, there is
// no exception. Choices:
// - A TTR that matches gives T and R; the entry of the address is flushed then too, and no new one made
// - Undefined in the manual: without a match, TC.E = 0 gives MMUSR = 0; DFC = 0, 3, 4 or 7 changes nothing
// - After an invalid descriptor the MMUSR has only W, of the descriptors before it. Bit 12 is 0 with pages of 8 Kbytes
// - The replacement counter does not step (UM40 3-29: "each access"; whether PTEST is one is open)
template <int MODEL> void Core<MODEL>::opPtest040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    M68040Unit& u = *unit040_;
    const uint32_t la = a_[op & 7];
    const int fc = dfc_, unit = (fc & 3) - 1;
    if (unit == 0 || unit == 1) {
        const bool transparent = matchTtr040(la, fc) != 0;
        if (transparent || (u.mmu_.tc & TC040_E)) {
            bool hit;
            int i = slot040(la, fc, hit);
            if (hit) {
                u.atcTag_[unit][i] = 0;
                i = slot040(la, fc, hit);
            }
            u.mmu_.mmusr = transparent ? mmu040::T | mmu040::R : loadAtc040(i, la, fc, !(op & 0x20));
        } else {
            u.mmu_.mmusr = 0;
        }
    }
    refetch();
}

} // namespace detail
} // namespace m68k
