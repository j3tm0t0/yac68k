// The MC68030's on-chip caches (UM30 section 6): Core<MODEL> with MODEL == 3. Included by src/m68k_core.inc. The
// storage (CpuCore::cache_.c030: two DirectCache<16, 4>) and CACR's clear operations are in CpuCore
// (include/yac68k/m68k.h).
//
// Both caches: 16 lines of 4 long words, a valid bit per long word, logical tags; A7-A4 select the line, A3-A2 the
// long word. A hit uses no translation and no bus cycle, so the MMU and its CI bits are ignored (UM30 6-3), with one
// exception, the choice for "unless an invalid translation resides in the MMU": an ATC entry with B for the address
// (atcBlocks()). A miss is translated first; the entry is filled only if the cache is not frozen, the translation has
// no CI (CIOUT) and CIIN is negated (cachable(): the page's bus class, a fast page, or Bus::cacheInhibit()). The
// entry is invalid from the start of a fill until it is complete, so a bus error in the fill leaves it invalid,
// whatever tag it had (UM30 6-15, 7-83). Every fill is a single entry (UM30 6-10); bursts come with #145. CI / CEI and
// CD / CED clear all entries or the long word of CAAR bits 7-2 without a tag compare, whatever the enable and freeze
// bits are; reset clears all and CACR (UM30 6-20 to 6-23); a change of model clears all.
//
// The instruction cache (UM30 6-4 to 6-6): the tag is A31-A8 and FC2. Instruction fetches go through the holding
// register as on the 68020 (src/m68020_cache.inc, figure 6-2); the long word that it misses comes from here while
// CACR.EI = 1 and CDIS is not asserted. Its fills are whole aligned long words, as every fetch is. Data writes do not
// change it: code that a program writes runs stale until CI, CEI or a miss replaces it.
//
// The data cache (UM30 6-6 to 6-10): the tag is A31-A8 and FC2-FC0. It sees every data access (readCycles() and
// writeCycles() with DATA, src/m68020_bus.inc) while CACR.ED = 1 and CDIS is not asserted: operands, the stack,
// vectors, PC-relative operands, MOVES, in every space but CPU space (which never reaches it); never a table search.
// An operand that spans two long words is two independent accesses, one per entry (UM30 6-6).
// - Read hit: the bytes from the entry, no bus cycle.
// - Read miss, not cachable: the bus cycles of the 68020 for the operand's bytes.
// - Read miss, cachable: the whole long word is read (UM30 6-10 to 6-14). First the operand's bytes, then the rest of
//   the long word from its first byte up; each bus cycle moves the whole port of the device at the address of its first
//   needed byte, so it is one call of read8 / read16 / read32 at a multiple of its size: a byte at $03 is read32($00)
//   from a 32-bit port, read16($02) then read16($00) from a 16-bit port, and $03, $00, $01, $02 from an 8-bit port
//   (figures 6-5 to 6-10). A bus error in the operand's bytes is the exception; in the rest only ends the fill, with
//   no exception (UM30 6-15).
// - Write: write-through, translated first. A fault of the translation invalidates an entry that holds the address
//   (UM30 6-7). With CIOUT the cache is ignored (UM30 6-9). Otherwise a hit is updated, also when frozen; a miss with
//   WA = 1 and FD = 0 (UM30 6-21: frozen ignores WA) allocates an aligned long word (a new tag invalidates the other
//   three) and invalidates the entry of a tag that differs for a smaller or misaligned write; a miss with WA = 0
//   changes nothing (figure 6-4). The cache is updated before the bus cycles, so a bus error there leaves the new value
//   (UM30 6-7, 7-83).
// - Read-modify-write (TAS, CAS, CAS2; UM30 6-10): the read always misses and fills when cachable; the write is a
//   write. TAS's read is Bus::tasRead() for its byte; a fill reads the rest of the long word with fill cycles.

namespace m68k {
namespace detail {

// CIIN for a fill whose first bus cycle reads the byte at the physical address pa: false if the bus class says 2, or
// says 0 and the Bus says so; a fast page is cachable unless its class says 2. The Bus gets pa, the address that the
// cycle puts on the bus (A1-A0 of the first byte needed), which is also the address of the read call if the answer
// is inhibited
template <int MODEL> bool Core<MODEL>::cachable(uint32_t pa, int fc, bool fast) {
    CycleClass c;
    const uint8_t* p = cyclePage(pa, fc, false, c);
    if (c.inhibit) return c.inhibit == 1;
    if (p && fast) return true;
    return !bus_->cacheInhibit(pa, fc);
}

// The long word at addr (a multiple of 4) while the instruction cache is enabled (CACR.EI = 1, CDIS not asserted:
// fetchLong020())
template <int MODEL> uint32_t Core<MODEL>::fetchLong030(uint32_t addr, int fc) {
    DirectCache<16, 4>& c = cache_.c030.inst;
    const uint32_t tag = (addr & ~0xffu) | (uint32_t)(fc >> 2);
    if (c.hit(addr, tag) && !(atcBad_ && atcBlocks(addr, fc))) return c.data[c.slot(addr)];
    xlatCi_ = false; // translate() sets it when TTx or the ATC translates
    const uint32_t pa = translate(addr, fc, false, false);
    const bool fill = !(cacr_ & 2) && !xlatCi_ && cachable(pa, fc, true);
    if (fill) c.valid &= ~((uint64_t)1 << c.slot(addr)); // until the read is complete (a bus error leaves it so)
    const uint32_t v = busFetch020(addr, fc); // src/m68020_cache.inc
    if (fill) c.store(addr, tag, v);
    return v;
}

// ---- the data cache

// An operand of size bytes (1 to 4) at addr: one access per long word that it touches
template <int MODEL> uint32_t Core<MODEL>::dcRead(uint32_t addr, int size, int fc, bool fast) {
    uint32_t v = 0;
    while (size > 0) {
        const uint32_t la = addr & busMask();
        int n = 4 - (int)(la & 3);
        if (n > size) n = size;
        const uint32_t part = dcReadPart(la, n, fc, fast);
        v = n == 4 ? part : (v << (8 * n)) | part; // n = 4 only for a whole aligned long, when v is still 0
        addr += (uint32_t)n;
        size -= n;
    }
    return v;
}

// The first k of the n bytes at la that the entry of slot s holds are done: for a bus error after them, the operand's
// bytes done (src/m68020_fault.inc), from done and before (opDone_ and opPart_ before these n bytes)
template <int MODEL> void Core<MODEL>::dcDone(int s, uint32_t la, int k, uint8_t done, uint32_t before) {
    const uint32_t e = cache_.c030.data.data[s] >> (8 * (4 - (int)(la & 3) - k));
    opDone_ = (uint8_t)(done + k);
    opPart_ = k == 4 ? e : (before << (8 * k)) | (e & ((1u << (8 * k)) - 1));
}

// n bytes at la, inside one long word
template <int MODEL> uint32_t Core<MODEL>::dcReadPart(uint32_t la, int n, int fc, bool fast) {
    DirectCache<16, 4>& c = cache_.c030.data;
    const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
    const int s = c.slot(la), off = (int)(la & 3), shift = 8 * (4 - off - n);
    const uint32_t mask = n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1;
    const uint8_t done = opDone_; // (plainRead() counts its bus cycles itself; a hit or a fill here)
    const uint32_t before = opPart_;
    // The read of TAS, CAS and CAS2 always misses (UM30 6-10)
    if (!busLocked_ && c.hit(la, tag) && !(atcBad_ && atcBlocks(la, fc))) {
        dcDone(s, la, n, done, before);
        return (c.data[s] >> shift) & mask;
    }
    xlatCi_ = false;
    const uint32_t pa = translate(la, fc, false, busLocked_);
    if ((cacr_ & CACR_FD) || xlatCi_ || !cachable(pa, fc, fast)) return plainRead(la, n, fc, fast);
    c.valid &= ~((uint64_t)1 << s); // until the long word is complete (a bus error leaves it so)
    uint8_t got = 0;                // bit i: byte i of the long word is in the entry
    for (int i = off; i < off + n;) { // per bus cycle: a bus error in the next one has these bytes done
        i = (int)chunkRead(la, i, fc, fast, got);
        dcDone(s, la, (i < off + n ? i : off + n) - off, done, before);
    }
    if (got == 0xf || fillRest(la, fc, fast, got)) {
        const int line = s / 4;
        if (c.tag[line] != tag) {
            c.valid &= ~((uint64_t)0xf << (line * 4));
            c.tag[line] = tag;
        }
        c.valid |= (uint64_t)1 << s;
    }
    return (c.data[s] >> shift) & mask;
}

// One bus cycle of a fill: the whole port of the device at byte i of la's long word, into the entry. Returns the
// byte after it
template <int MODEL> uint32_t Core<MODEL>::chunkRead(uint32_t la, int i, int fc, bool fast, uint8_t& got) {
    const uint32_t a = (la & ~3u) + (uint32_t)i;
    const uint32_t pa = translate(a, fc, false, busLocked_);
    CycleClass c;
    const uint8_t* p = cyclePage(pa, fc, false, c);
    if (!fast) p = nullptr;
    const int width = c.width ? c.width : p ? 32 : bus_->portWidth(pa, fc);
    const int size = width == 8 ? 1 : width == 16 ? 2 : 4;
    const int first = i & ~(size - 1);
    const uint32_t start = pa - (uint32_t)(i - first);
    chargeCycle(c, size, false);
    uint32_t part;
    if (p) {
        const uint8_t* q = p + (start & 0xffff);
        part = q[0];
        for (int k = 1; k < size; k++) part = (part << 8) | q[k];
    } else {
        part = busReadCycle(start, size, fc);
    }
    DirectCache<16, 4>& d = cache_.c030.data;
    const int shift = 8 * (4 - first - size);
    const uint32_t m = (size == 4 ? 0xffffffffu : (1u << (8 * size)) - 1) << shift;
    uint32_t& e = d.data[d.slot(la)];
    e = (e & ~m) | ((part << shift) & m);
    got = (uint8_t)(got | (((1u << size) - 1) << first));
    return (uint32_t)(first + size);
}

// The bus cycles that only complete the entry: a bus error there ends the fill without an exception (UM30 6-15).
// false then. Kept apart from dcReadPart(), whose locals a longjmp back to the setjmp here does not touch
template <int MODEL> bool Core<MODEL>::fillRest(uint32_t la, int fc, bool fast, uint8_t got) {
    volatile bool done = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inFill_ = false;
    } else {
        inFill_ = true;
        uint8_t g = got;
        for (int i = 0; i < 4;) {
            if ((g >> i) & 1) i++;
            else i = (int)chunkRead(la, i, fc, fast, g);
        }
        inFill_ = false;
        done = true;
    }
    return done;
}

// An operand write of size bytes (1 to 4) at addr: per long word, the cache first, then the bus cycles
template <int MODEL> void Core<MODEL>::dcWrite(uint32_t addr, int size, uint32_t v, int fc, bool fast) {
    DirectCache<16, 4>& c = cache_.c030.data;
    while (size > 0) {
        const uint32_t la = addr & busMask();
        int n = 4 - (int)(la & 3);
        if (n > size) n = size;
        uint32_t part = v >> (8 * (size - n));
        if (n < 4) part &= (1u << (8 * n)) - 1;
        const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
        const int s = c.slot(la);
        const uint64_t bit = (uint64_t)1 << s;
        const bool hit = c.hit(la, tag);
        if (hit) c.valid &= ~bit; // a fault of the translation leaves it invalid (UM30 6-7)
        xlatCi_ = false;
        translate(la, fc, true, busLocked_);
        if (hit) c.valid |= bit;
        if (!xlatCi_) {
            if (hit) {
                const int shift = 8 * (4 - (int)(la & 3) - n);
                const uint32_t m = (n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1) << shift;
                c.data[s] = (c.data[s] & ~m) | (part << shift);
            } else if ((cacr_ & (CACR_WA | CACR_FD)) == CACR_WA) {
                if (n == 4) c.store(la, tag, part);              // an aligned long word: allocated
                else c.valid &= ~bit; // smaller or misaligned: invalid (with the same tag it is invalid already)
            }
        }
        plainWrite(la, n, part, fc, fast); // (it counts the bytes done for a bus error: src/m68020_fault.inc)
        addr += (uint32_t)n;
        size -= n;
    }
}

// TAS's read (UM30 6-10): always a miss. Its byte is Bus::tasRead() at pa; when cachable (not frozen, no CIOUT: xlatCi_
// is from TAS's one translation, CIIN negated) the rest of the long word is read as for a fill (fillRest(), inside the
// bus lock), and the entry holds the long word, as after the read of CAS. The chip takes the whole port from its one
// cycle; tasRead() gives one byte, so the fill reads the operand's port again (a choice: one call more on a 16- or
// 32-bit port, a fill cycle in the time and for a bus error)
template <int MODEL> uint8_t Core<MODEL>::dcTasRead(uint32_t la, uint32_t pa, int fc) {
    DirectCache<16, 4>& c = cache_.c030.data;
    const int s = c.slot(la), off = (int)(la & 3), shift = 8 * (3 - off);
    const bool fill = !(cacr_ & CACR_FD) && !xlatCi_ && cachable(pa, fc, false);
    if (fill) c.valid &= ~((uint64_t)1 << s); // until the long word is complete (a bus error leaves it so)
    const uint8_t v = bus_->tasRead(pa & busMask(), fc);
    if (fill) {
        c.data[s] = (c.data[s] & ~(0xffu << shift)) | ((uint32_t)v << shift);
        if (fillRest(la, fc, false, (uint8_t)(1u << off))) {
            const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
            const int line = s / 4;
            if (c.tag[line] != tag) {
                c.valid &= ~((uint64_t)0xf << (line * 4));
                c.tag[line] = tag;
            }
            c.valid |= (uint64_t)1 << s;
        }
    }
    return v;
}

// TAS's write, a byte write, in the cache only (opTas() makes the bus cycle)
template <int MODEL> void Core<MODEL>::dcTas(uint32_t la, uint8_t v, int fc) {
    if (xlatCi_) return;
    DirectCache<16, 4>& c = cache_.c030.data;
    const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
    const int s = c.slot(la), shift = 8 * (3 - (int)(la & 3));
    if (c.hit(la, tag)) c.data[s] = (c.data[s] & ~(0xffu << shift)) | ((uint32_t)v << shift);
    else if ((cacr_ & (CACR_WA | CACR_FD)) == CACR_WA) c.valid &= ~((uint64_t)1 << s); // (a miss of the same tag is
                                                                                       // invalid already)
}

// The bus cycles of the 68020 for n bytes inside one long word, without the data cache
template <int MODEL> uint32_t Core<MODEL>::plainRead(uint32_t addr, int n, int fc, bool fast) {
    if (fast) {
        switch (n) {
        case 1: return readCycles<1, true, true, false>(addr, fc);
        case 2: return readCycles<2, true, true, false>(addr, fc);
        case 3: return readCycles<3, true, true, false>(addr, fc);
        default: return readCycles<4, true, true, false>(addr, fc);
        }
    }
    switch (n) {
    case 1: return readCycles<1, false, true, false>(addr, fc);
    case 2: return readCycles<2, false, true, false>(addr, fc);
    case 3: return readCycles<3, false, true, false>(addr, fc);
    default: return readCycles<4, false, true, false>(addr, fc);
    }
}

template <int MODEL> void Core<MODEL>::plainWrite(uint32_t addr, int n, uint32_t v, int fc, bool fast) {
    if (fast) {
        switch (n) {
        case 1: writeCycles<1, true, true, false>(addr, v, fc); return;
        case 2: writeCycles<2, true, true, false>(addr, v, fc); return;
        case 3: writeCycles<3, true, true, false>(addr, v, fc); return;
        default: writeCycles<4, true, true, false>(addr, v, fc); return;
        }
    }
    switch (n) {
    case 1: writeCycles<1, false, true, false>(addr, v, fc); return;
    case 2: writeCycles<2, false, true, false>(addr, v, fc); return;
    case 3: writeCycles<3, false, true, false>(addr, v, fc); return;
    default: writeCycles<4, false, true, false>(addr, v, fc); return;
    }
}

} // namespace detail
} // namespace m68k
