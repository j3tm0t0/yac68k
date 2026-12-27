// MC68040: address translation, Core<MODEL> with MODEL == 4 (included from m68k_core.inc). Source: M68040 User's Manual
// (UM40) section 3, 7-26 and 8.4.6. The registers, both ATCs and the counters are in M68040Unit.
// The 68060 (MODEL == 6) uses the same code for the TTRs, the ATCs, the table search and the bus cycles; what it does
// otherwise is in src/m68060_mmu.inc, and here where it is a line or two.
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
// The fast path (not on the chip; the results are the same without it), as on the 68030 (src/m68030_mmu.inc). After the
// first access that an entry translates, learnEntry040() notes that no TTR matches, that a read or a write takes no
// fault and no search, and the host memory of a fast page. translate040() then takes the address and the cache mode
// from the entry. While the cache of the access is off, an operand inside one page and a long word of instructions go
// straight to the host memory (hostOperand040()). The replacement counter steps and the bus cycles count as ever.
// The accesses of TAS, CAS and CAS2 count as writes in translate040(), and never go to the host memory.
// CpuCore::forgetXlat() drops what is known; updateTranslate040() calls it for every change of TC and the TTRs.
// The 68060 does the same (translate060(), writeSlow060()). There only an entry that is in the ATC is known: a search
// that fails, or one with NAD or NAI, makes none. A write to host memory cannot fail, so the store buffer makes no
// difference. The default attributes of TC (E = 0) need no entry.
//
// The MC68EC040 (UM40 B-5 to B-12) has no paged translation: its access control registers are the transparent
// translation registers, and unit040_->tc_ is 0, whatever its TC holds. So there is no table search, and its ATCs
// stay empty.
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
    const auto& m = unit().mmu_;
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
    const Unit& u = unit();
    const int unit = (fc & 3) - 1;
    const int set = (int)(la / pageSize040() & atcSets040(unit)) * 4;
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
    unit040_->known_[unit][i] = 0;
    return d;
}

// The entry for la in the ATC for fc (1, 2, 5 or 6) if the bits need of known_ are set for it, or -1. A set never has
// two entries for one address: a new one is made only if there is none
template <int MODEL> YAC68K_HOT int Core<MODEL>::knownEntry040(uint32_t la, int fc, uint8_t need) {
    Unit& u = unit();
    const int unit = (fc & 3) - 1, shift = tcOf(u) & 0x4000 ? 13 : 12, set = (int)((la >> shift) & atcSets040(unit));
    const uint32_t key = atcTag040(la, fc);
    int i = set * 4 + u.way_[unit][set];
    if (u.atcTag_[unit][i] != key) {
        const int end = set * 4 + 4;
        for (i = set * 4; i < end && u.atcTag_[unit][i] != key; i++) {}
        if (i == end) return -1;
        u.way_[unit][set] = (uint8_t)(i & 3);
    }
    return u.known_[unit][i] & need ? i : -1;
}

// Entry i has just translated an access to la: note what holds for the next ones. From the registers as they are now: a
// Bus callback in the search may have changed them
template <int MODEL> void Core<MODEL>::learnEntry040(int i, uint32_t la, int fc) {
    Unit& u = unit();
    const int unit = (fc & 3) - 1;
    const uint32_t d = u.atcData_[unit][i];
    uint8_t known = 0;
    if ((tcOf(u) & TC040_E) && !matchTtr040(la, fc) && !xlatOff_) {
        known = M68040Unit::KNOWN_READ;
        if ((d & (mmu040::M | mmu040::W)) == mmu040::M) known |= M68040Unit::KNOWN_WRITE;
        const uint32_t pa = d & (0u - pageSize040());
        CycleClass c;
        uint8_t* const p = cyclePage(pa, fc, false, c); // the 68040 ignores the port width of a class
        if (p) {
            u.host_[unit][i] = p + (pa & 0xffff);
            u.anyHost_ = true;
            known = (uint8_t)(known | M68040Unit::HOST_READ | classOf(c) << 4);
            if ((known & M68040Unit::KNOWN_WRITE) && cyclePage(pa, fc, true, c) == p) known |= M68040Unit::HOST_WRITE;
        }
    }
    // Before, it was 0 or the same: what it depends on makes it 0 when it changes. Of data nobody has used an entry with 0
    if (unit && u.known_[unit][i] != known) u.dropPage(unit, u.atcTag_[unit][i]);
    u.known_[unit][i] = known;
}

// The host memory of an operand of size bytes (1, 2 or 4) with function code 1, 2, 5 or 6, in a page known to be a fast
// page, with its bus cycles counted and the replacement counter stepped; nullptr: the access goes the long way. need:
// HOST_READ or HOST_WRITE. Only while the cache of the access is off
template <int MODEL>
YAC68K_HOT uint8_t* Core<MODEL>::hostOperand040(uint32_t addr, int size, int fc, uint8_t need) {
    Unit& u = unit();
    if (!u.anyHost_) return nullptr;
    const int unit = (fc & 3) - 1, i = knownEntry040(addr, fc, need);
    const uint32_t offset = addr & (pageSize040() - 1);
    if (i < 0 || offset + (uint32_t)size > pageSize040()) return nullptr;
    u.atcCounter_[unit] = (u.atcCounter_[unit] + 1) & 3;
    const CycleClass c = {32, extMem_ ? ext()->classWaits[u.known_[unit][i] >> 4] : nullptr, 0, 0};
    // 68060: a write that the store buffer does not take (a noncachable precise page) is precise, as on the Bus
    const bool precise =
        MODEL == 6 && need == M68040Unit::HOST_WRITE && !buffered060(fc, (uint8_t)((u.atcData_[unit][i] >> 5) & 3));
    if (precise) unit060_->time_.kind = Timing060::PRECISE;
    for (int left = size, n; left > 0; left -= n) {
        n = pieceBytes040(addr + (uint32_t)(size - left), left);
        chargeCycle(c, n, need == M68040Unit::HOST_WRITE);
    }
    if (precise) unit060_->time_.kind = Timing060::NONE;
    return u.host_[unit][i] + offset;
}

// The physical address of la for an access with function code fc, and its cache mode. False: an ATC fault
template <int MODEL> bool Core<MODEL>::translate040(uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode) {
    if (MODEL == 6) return translate060(la, fc, write, pa, mode);
    pa = la;
    mode = M68040Unit::BYPASS;
    const int space = fc & 3; // 1: data, 2: program
    if (space == 0 || space == 3) return true;
    M68040Unit& u = *unit040_;
    mode = M68040Unit::WRITE_THROUGH; // without translation (UM40 4-6)
    if (!translate040_) return true;
    const int k = knownEntry040(la, fc, write ? M68040Unit::KNOWN_WRITE : M68040Unit::KNOWN_READ);
    if (k >= 0) {
        const uint32_t e = u.atcData_[space - 1][k], in = pageSize040() - 1;
        u.atcCounter_[space - 1] = (u.atcCounter_[space - 1] + 1) & 3;
        pa = (e & ~in) | (la & in);
        mode = (e >> 5) & 3;
        return true;
    }
    if (const uint32_t t = matchTtr040(la, fc)) {
        mode = (t >> 5) & 3;
        return !(write && (t & mmu040::W));
    }
    if (!(u.tc_ & TC040_E)) return true;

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
    learnEntry040(i, la, fc);
    pa = (d & ~offset) | (la & offset);
    mode = (d >> 5) & 3;
    return true;
}

// Cpu::translate(): what translate040() would do now for a read or a write, without the bus and without a change. The
// descriptors come from peek040(). U and M are not written: if tables overlap so that a search reads a descriptor that
// it has changed itself, the result can differ
template <int MODEL> void Core<MODEL>::translateOnly040(uint32_t la, int fc, bool write, Translation& t) const {
    const Unit& u = unit();
    const int unit = (fc & 3) - 1;
    if (unit != 0 && unit != 1) {
        t.cacheMode = CacheMode::Noncachable; // MOVES: past the caches
        return;
    }
    if (const uint32_t tt = matchTtr040(la, fc)) {
        t.source = TranslationSource::Transparent;
        t.cacheMode = (CacheMode)((tt >> 5) & 3);
        t.writeProtected = (tt & mmu040::W) != 0;
        if (write && t.writeProtected) t.fault = TranslationFault::WriteProtected;
        return;
    }
    if (!(tcOf(u) & TC040_E)) {
        if (MODEL != 6) return;
        const uint32_t tc = tcOf(u); // the default attributes: DCO 9-8, DWO 5, DCI 4-3 (UM60 4-4)
        t.cacheMode = (CacheMode)((tc >> (unit == 0 ? 8 : 3)) & 3);
        t.writeProtected = unit == 0 && (tc & 0x20) != 0;
        if (write && t.writeProtected) t.fault = TranslationFault::WriteProtected;
        return;
    }
    bool hit;
    const int i = slot040(la, fc, hit);
    uint32_t d = hit ? u.atcData_[unit][i] : 0;
    const bool hidden = (d & mmu040::S) && !(fc & 4); // from a user access
    if (!hit || (write && (d & (mmu040::R | mmu040::W | mmu040::M)) == mmu040::R && !hidden)) {
        t.source = TranslationSource::Tables;
        d = searchTables040(PeekWalk040{this}, la, fc, write);
        const uint32_t unreadable = MODEL == 6 ? mmu060::TWE : (uint32_t)mmu040::B;
        if (MODEL == 6 && !(d & mmu040::R) && (d & (mmu060::WP | mmu060::SP))) {
            // The search of the 68060 ends there; a second one finds the page, if there is one
            const TranslationFault why = d & mmu060::SP ? TranslationFault::Supervisor : TranslationFault::WriteProtected;
            d = searchTables040(PageWalk060{this}, la, fc, false);
            t.fault = why;
            if (!(d & mmu040::R)) {
                t.physical = 0;
                t.writeProtected = why == TranslationFault::WriteProtected;
                t.supervisorOnly = why == TranslationFault::Supervisor;
                return;
            }
        } else if (!(d & mmu040::R)) {
            t.fault = d & unreadable ? TranslationFault::Unreadable : TranslationFault::Invalid;
        }
    } else {
        t.source = TranslationSource::Atc;
        if (!(d & mmu040::R)) t.fault = TranslationFault::FailedBefore;
    }
    if (!(d & mmu040::R)) {
        t.physical = 0;
        return;
    }
    const uint32_t offset = pageSize040() - 1;
    t.physical = (d & ~offset) | (la & offset);
    t.cacheMode = (CacheMode)((d >> 5) & 3);
    t.writeProtected = (d & mmu040::W) != 0;
    t.supervisorOnly = (d & mmu040::S) != 0;
    if (t.fault != TranslationFault::None) return;
    if (t.supervisorOnly && !(fc & 4)) t.fault = TranslationFault::Supervisor;
    else if (write && t.writeProtected) t.fault = TranslationFault::WriteProtected;
}

// The table search (Figures 3-9 and 3-10). Returns atcData_ for the page. If a descriptor is invalid, only W of those
// before it; if an access has a bus error, only B. 68060: if there is a fault, its bits in the FSLW, without R. walk: the
// accesses, those of the bus (BusWalk040) or of translateOnly040() (PeekWalk040)
template <int MODEL>
template <class WALK>
uint32_t Core<MODEL>::searchTables040(WALK walk, uint32_t la, int fc, bool write) const {
    const auto& m = unit().mmu_;
    const uint32_t offset = pageSize040() - 1;
    const bool large = offset != 0xfff;
    const uint32_t busError = MODEL == 6 ? mmu060::TWE : (uint32_t)mmu040::B;
    const uint32_t index[3] = {la >> 25, (la >> 18) & 0x7f, (la & 0x3ffff) / (offset + 1)};
    uint32_t table = fc & 4 ? m.srp : m.urp, at = 0, d = 0, wp = 0;
    uint32_t usedAt = 0, used = 0; // U of the descriptor before: written after the read of the next one
    for (int level = 0;; level++) {
        at = table | index[level] << 2;
        bool ok = walk.read(at, d);
        if (used && !walk.write(usedAt, used)) ok = false;
        used = 0;
        if (!ok) return busError;
        if (level == 2) break;
        if (!(d & mmu040::TABLE)) return MODEL == 6 ? (level ? mmu060::PTB : mmu060::PTA) : wp;
        wp |= d & mmu040::W;
        if (MODEL == 6 && write && wp) return mmu060::WP; // at once, without U of this descriptor (UM60 4-22)
        if (!(d & mmu040::U)) {
            usedAt = at;
            used = d | mmu040::U;
        }
        table = d & (level == 0 ? 0xfffffe00u : large ? 0xffffff80u : 0xffffff00u);
    }
    if ((d & mmu040::TYPE) == mmu040::INDIRECT) {
        at = d & ~3u;
        if (!walk.read(at, d)) return busError;
    }
    if (MODEL == 6 && !(d & mmu040::PAGE)) return d & mmu040::TYPE ? mmu060::IL : mmu060::PF;
    if (!(d & mmu040::PAGE)) return wp; // also a second indirect one (UM40 3-17)
    const uint32_t above = wp;
    wp |= d & mmu040::W;
    bool denied = (d & mmu040::S) && !(fc & 4);
    if (MODEL == 6 && write && wp) return denied ? mmu060::SP : mmu060::WP; // no update (UM60 Table 4-1)
    if (write && !wp && !denied && (!(d & mmu040::M) || (MODEL == 6 && !(d & mmu040::U)))) {
        d |= mmu040::U | mmu040::M;
        if (!walk.write(at, d)) return busError;
    } else if (!(d & mmu040::U)) {
        if (!walk.setUsed(at, d)) return MODEL == 6 ? busError | FSLW_LK : busError;
        // 68060: if this locked read gave another descriptor, that one is used, and decides about the protection too
        // (a choice). So an entry of a user access never has S. A write comes here only if the first one denied it: it
        // stays denied, as M is not set
        if (MODEL == 6) wp = above | (d & mmu040::W);
        if (MODEL == 6) denied = ((d & mmu040::S) || write) && !(fc & 4);
    }
    if (MODEL == 6 && denied && !WALK::ANY_PAGE) return mmu060::SP;
    return (d & ~offset) | (d & mmu040::KEPT) | wp | mmu040::R;
}

// Sets U in the page descriptor at the address at with a locked read-modify-write (UM40 3-21); d: what it read. In CAS2
// the lock can be there already, if one of its operands took the place of the other in the ATC. False: bus error
template <int MODEL> bool Core<MODEL>::walkSetUsed040(uint32_t at, uint32_t& d) {
    // A locked read-modify-write (UM40 3-21). 68060: or inside that of BUSCR, which this write does not end (LE ends it
    // with an operand's write only)
    // walkLocked_: so that endBusLock() ends it if a callback leaves step() in between
    const bool lock = !busLocked_ && !(MODEL == 6 && unit060_->lock_ == LOCK_ON);
    if (lock) walkLocked_ = true, bus_->busLock(true);
    const bool ok = walkRead040(at, d, true) && tryWrite040(at, d | mmu040::U, 4, FC_SUPER_DATA, true);
    if (lock) walkLocked_ = false, bus_->busLock(false);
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
    lockOperand060();
    while (left > 0) {
        if (MODEL == 6) unit().cycleAddr_ = pa;
        CycleClass c;
        const uint8_t* p = cyclePage(pa, fc, false, c);
        const int n = pieceBytes040(pa, left);
        chargeCycle(c, n, false);
        uint32_t part = 0;
        const bool fails = failsAgain060(pa, false);
        if (p && fast && !fails) {
            p += pa & 0xffff;
            for (int i = 0; i < n; i++) part = part << 8 | p[i];
        } else {
            if (fails) readAgain060(pa, fc); // src/m68060_fault.inc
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
    Unit& u = unit();
    const uint32_t room = pageSize040() - (addr & (pageSize040() - 1));
    u.firstPart_ = (uint8_t)size;
    if (!translate040(addr, fc, write, u.physical_[0], u.mode_[0])) return M68040Unit::ATC_FAULT;
    if (MODEL == 6) unit060_->matched_[0] = unit060_->fault_;
    if ((uint32_t)size <= room) return 0;
    u.firstPart_ = (uint8_t)room;
    const bool ok = translate040(addr + room, fc, write, u.physical_[1], u.mode_[1]);
    if (MODEL == 6) unit060_->matched_[1] = unit060_->fault_;
    if (ok) return 0;
    return M68040Unit::ATC_FAULT | M68040Unit::SECOND_PAGE;
}

// An ATC fault of the operand in access_, after which the instruction or the exception starts again
template <int MODEL> void Core<MODEL>::atcFault040(uint8_t why) {
    M68040Unit::Access& a = unit().access_;
    if (!inGroup0_) a.why = why; // otherwise the CPU halts
    group0(2, a.addr, a.write, a.fc);
}

// For readCycles040(), with slow040_. allocate: a miss in the data cache may make a new line
template <int MODEL>
uint32_t Core<MODEL>::readTranslated040(uint32_t addr, int size, int fc, bool fast, bool allocate) {
    if (MODEL != 6 && size == 3) { // of a bit field: there is no operand of 3 bytes
        const int n = pieceBytes040(addr, 3);
        const uint32_t v = readTranslated040(addr, n, fc, fast);
        return v << (8 * (3 - n)) | readTranslated040(addr + (uint32_t)n, 3 - n, fc, fast);
    }
    if (MODEL == 6 && lock060_) fast = false; // an operand of the lock of BUSCR goes to the Bus, as those of CAS
    if (fast && translate040_ && !dataCache040()) {
        if (const uint8_t* p = hostOperand040(addr, size, fc, M68040Unit::HOST_READ)) {
            uint32_t v = 0;
            for (int i = 0; i < size; i++) v = v << 8 | p[i];
            return v;
        }
    }
    noteAccess040(addr, size, 0, fc, false);
    // 68060: TAS and CAS translate once, before the lock (checkLocked040()). It has no CAS2
    if (!(MODEL == 6 && busLocked_))
        if (const uint8_t why = locate040(addr, size, fc, busLocked_)) atcFault040(why);
    const Unit& u = unit();
    if (MODEL == 6) misaligned060(addr, size, u.mode_[0], false); // src/m68060_timing.inc
    const int rest = size - u.firstPart_;
    const uint32_t v = readData040(u.physical_[0], u.firstPart_, fc, fast, u.mode_[0], allocate);
    return rest ? v << (8 * rest) | readData040(u.physical_[1], rest, fc, fast, u.mode_[1], allocate) : v;
}

// For writeCycles040(), with slow040_
template <int MODEL> void Core<MODEL>::writeSlow040(uint32_t addr, uint32_t v, int size, int fc, bool fast) {
    if (MODEL == 6) return writeSlow060(addr, v, size, fc, fast); // src/m68060_fault.inc
    if (writeFaults_) return addWrite040(addr, size, v, fc);
    if (fast && translate040_ && !dataCache040()) {
        if (uint8_t* p = hostOperand040(addr, size, fc, M68040Unit::HOST_WRITE)) {
            for (int i = size - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
    }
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
    if (!translate040_) {
        // Program space maps directly with write-through caching. translate060() also clears the fault status.
        if (MODEL == 6) unit060_->fault_ = 0;
        if (instCache040() ? fetchCached040(addr, fc) : fetchPhysical040(addr, fc)) return true;
        return fetchFault040(addr, fc, false);
    }
    if (!instCache040()) {
        t020_.fetching = true; // as in fetchPhysical040()
        const uint8_t* p = hostOperand040(addr, 4, fc, M68040Unit::HOST_READ);
        t020_.fetching = false;
        if (p) {
            holdData_ = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
            if (MODEL == 6) t020_.fetchLongs++; // as in fetchPhysical040()
            return true;
        }
    }
    uint32_t pa;
    uint8_t mode;
    const bool atc = !translate040(addr, fc, false, pa, mode);
    if (!atc && (instCache040() && mode < M68040Unit::NONCACHABLE ? fetchCached040(pa, fc) : fetchPhysical040(pa, fc)))
        return true;
    return fetchFault040(addr, fc, atc);
}

template <int MODEL> bool Core<MODEL>::fetchFault040(uint32_t addr, int fc, bool atc) {
    if (inGroup0_ && !deferred060(addr)) group0(2, addr, false, fc);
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
    if (MODEL != 6 && !translate040_) return;
    noteAccess040(addr, size, 0, fcData(), false);
    if (const uint8_t why = locate040(addr, size, fcData(), true)) atcFault040(why | M68040Unit::LOCKED);
    // Its line leaves the data cache before the lock (UM60 5-5, C-7). There is one: opCas() leaves a misaligned operand
    // to software
    if (MODEL == 6) tasLine040(unit().physical_[0]);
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
// forms with An do nothing (a choice). As after MOVEC, the next words are fetched again. The MC68EC040 does nothing
// else (PRM 6-37)
template <int MODEL> void Core<MODEL>::opPflush040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    Unit& u = unit();
    const bool all = (op & 0x10) != 0, global = (op & 8) != 0;
    if (all || (dfc_ & 3) == 1 || (dfc_ & 3) == 2) {
        const uint32_t key = atcTag040(a_[op & 7], dfc_);
        for (int unit = 0; unit < 2; unit++)
            for (int i = 0; i < 64; i++)
                if ((all || u.atcTag_[unit][i] == key) && (global || !(u.atcData_[unit][i] & mmu040::G)))
                    u.atcTag_[unit][i] = 0, u.atcGen_++;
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
// The MC68EC040 has no operation here, "possibly" with extraneous bus cycles (PRM 6-72): none, and its MMUSR stays
template <int MODEL> void Core<MODEL>::opPtest040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    M68040Unit& u = *unit040_;
    const uint32_t la = a_[op & 7];
    const int fc = dfc_, unit = (fc & 3) - 1;
    if ((unit == 0 || unit == 1) && model_ != Model::M68EC040) {
        const bool transparent = matchTtr040(la, fc) != 0;
        if (transparent || (u.tc_ & TC040_E)) {
            bool hit;
            int i = slot040(la, fc, hit);
            if (hit) {
                u.atcTag_[unit][i] = 0, u.atcGen_++;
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
