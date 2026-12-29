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
// whatever tag it had (UM30 6-15, 7-83). A fill is a single entry (UM30 6-10), or with CBREQ (IBE / DBE) and a bus
// class with termination 2 a burst of the whole line (burst(); UM30 6-15 to 6-19). CI / CEI and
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
    int waits = 0;
    unsigned cache = 0;
    if (!((tt0_ | tt1_) & TT_E)) {
        if (hostCycle(addr & busMask(), 4, fc, false, waits, cache)) {
            const bool fill = !(cacr_ & 2) && (cache & 3) != 2;
            if (!(fill && (cacr_ & CACR_IBE) && cache >> 2 == 2)) { // no burst: as below, without a bus error
                const uint32_t v = busFetch020(addr, fc);
                if (fill) c.store(addr, tag, v);
                return v;
            }
        }
    }
    const uint32_t pa = translate(addr, fc, false, false);
    const bool fill = !(cacr_ & 2) && !xlatCi_ && cachable(pa, fc, true);
    const bool cbreq = fill && (cacr_ & CACR_IBE) && burstLine(c, addr, tag);
    // Invalid until the read is complete (a bus error leaves it so); with CBREQ the whole line: "If the bus error
    // occurs during the first cycle of a burst ..., the entire associated cache line is marked 'invalid'" (UM30 6-19)
    if (fill) c.valid &= ~(cbreq ? (uint64_t)0xf << (c.slot(addr) & ~3) : (uint64_t)1 << c.slot(addr));
    const uint32_t v = busFetch020(addr, fc); // src/m68020_cache.inc
    if (fill) {
        c.store(addr, tag, v);
        if (cbreq) burst(c, addr, pa, fc, true, nullptr);
    }
    return v;
}

// The cache's condition for CBREQ (UM30 6-15, 7-59): the line of addr has another tag, or no valid long word
template <int MODEL> bool Core<MODEL>::burstLine(const DirectCache<16, 4>& c, uint32_t addr, uint32_t tag) {
    const int line = c.slot(addr) / 4;
    return c.tag[line] != tag || !((c.valid >> (line * 4)) & 0xf);
}

// The rest of a burst (UM30 6-15 to 6-19, 7-59 to 7-62, 7-88), after a first cycle that filled the long word at la
// (physical pa) with CBREQ asserted: if that cycle's bus class says termination 2 (STERM and CBACK), the other three
// long words of the line follow in wrap order, each a read32() at the physical line. Each fills its entry. CIIN
// (cachable(), asked before each) keeps the data of its cycle out of the cache and ends the burst; a bus error leaves
// its entry invalid and ends the burst, without an exception. held: where the data of the long word after la goes if
// CIIN kept it out (nullptr: not needed); returns true then
template <int MODEL>
bool Core<MODEL>::burst(DirectCache<16, 4>& c, uint32_t la, uint32_t pa, int fc, bool fast, uint32_t* held) {
    CycleClass cls;
    const uint8_t* p = cyclePage(pa, fc, false, cls);
    if (cls.termination != 2) return false;
    if (!fast) p = nullptr;
    volatile bool kept = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inFill_ = false;
        return kept;
    }
    inFill_ = true; // Cpu::busError() ends the burst
    for (uint32_t k = 4; k < 16; k += 4) {
        const uint32_t off = (la + k) & 12, a = (pa & ~15u) | off;
        const bool inhibited = !cachable(a, fc, fast);
        burstCycle030(cls); // src/m68030_timing.inc
        uint32_t v;
        if (p) {
            const uint8_t* q = p + (a & 0xffff);
            v = (uint32_t)q[0] << 24 | (uint32_t)q[1] << 16 | (uint32_t)q[2] << 8 | q[3];
        } else {
            v = bus_->read32(a, fc);
        }
        if (inhibited) {
            if (held && k == 4) {
                *held = v;
                kept = true;
            }
            break;
        }
        const int s = c.slot((la & ~15u) | off);
        c.data[s] = v;
        c.valid |= (uint64_t)1 << s;
    }
    inFill_ = false;
    return kept;
}

// ---- the data cache

// An operand of size bytes (1 to 4) at addr: one access per long word that it touches
template <int MODEL> uint32_t Core<MODEL>::dcRead(uint32_t addr, int size, int fc, bool fast) {
    const uint8_t hits = t020_.hits030;
    uint32_t v = 0, held = 0;
    bool kept = false;    // a burst cycle that CIIN kept out of the cache read the rest: no other cycle (UM30 6-19)
    bool noCbreq = false; // CIIN on the first part ended the burst request: the rest is read without CBREQ (6-19)
    while (size > 0) {
        const uint32_t la = addr & busMask();
        int n = 4 - (int)(la & 3);
        if (n > size) n = size;
        uint32_t part;
        if (kept) { // the rest starts at byte 0 of its long word
            part = held >> (8 * (4 - n));
            opDone_ = (uint8_t)(opDone_ + n); // (as dcReadPart() counts; this is the operand's last part)
            opPart_ = (opPart_ << (8 * n)) | part;
        } else {
            part = dcReadPart(la, n, fc, fast, size > n, kept, held, noCbreq);
        }
        v = n == 4 ? part : (v << (8 * n)) | part; // n = 4 only for a whole aligned long, when v is still 0
        addr += (uint32_t)n;
        size -= n;
    }
    if ((uint8_t)(t020_.hits030 - hits) == 2) cycles_ += 1; // the second look-up (src/m68030_timing.inc, rule 4)
    return v;
}

// dcRead() for an operand of S bytes. A hit, or a miss that reads one long word of a fast page, is done here if the
// operand lies in one long word. No bus error can happen in it, and none in the operand after it, so its bytes
// done (opDone_, opPart_) are not counted, as in readCycles020()
template <int MODEL>
template <int S, bool FAST>
uint32_t Core<MODEL>::dcReadOne(uint32_t addr, int fc) {
    const uint32_t la = addr & busMask();
    if ((S == 1 || (int)(la & 3) + S <= 4) && !busLocked_ && !atcBad_) {
        DirectCache<16, 4>& c = cache_.c030.data;
        const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
        const int s = c.slot(la);
        int waits = 0;
        unsigned cache = 0;
        const uint8_t* p;
        if (c.hit(la, tag)) {
            hitRead030();
        } else if (FAST && !(cacr_ & CACR_FD) && !((tt0_ | tt1_) & TT_E) &&
                   (p = hostCycle(la & ~3u, 4, fc, false, waits, cache)) != nullptr && (cache & 3) != 2 &&
                   !((cacr_ & CACR_DBE) && cache >> 2 == 2)) {
            xlatCi_ = false;
            busCycle030(waits, false);
            c.store(la, tag, (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]);
        } else {
            return FAST ? dcReadPort<S>(addr, fc) : dcRead(addr, S, fc, false);
        }
        const uint32_t v = c.data[s] >> (8 * (4 - (int)(la & 3) - S));
        return S == 4 ? v : v & ((1u << (8 * (S & 3))) - 1);
    }
    return dcRead(addr, S, fc, FAST);
}

// The misses that dcReadOne() leaves, of an operand inside one long word. With an extension block and nothing that
// translates, two of them are frequent: the operand's bus cycles without a fill (CIIN), and the two cycles of a fill from a
// 16-bit port in a fast page. The rest is for dcRead()
template <int MODEL> template <int S> uint32_t Core<MODEL>::dcReadPort(uint32_t addr, int fc) {
    if (extMem_ && !(cacr_ & CACR_FD) && !((tt0_ | tt1_) & TT_E) && !(tc_ & TC_E)) {
        const uint32_t la = addr & busMask();
        CycleClass c;
        const uint8_t* p = cyclePage(la & ~3u, fc, false, c);
        xlatCi_ = false; // (dcRead() clears it too)
        if (c.inhibit == 2) return readLoop<S, true, true>(la, fc, 0);
        if (p && twoWords(c, 0)) {
            chargeCycle(c, 2, false);
            chargeCycle(c, 2, false);
            p += la & 0xfffc;
            const uint32_t e = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
            cache_.c030.data.store(la, (la & ~0xffu) | (uint32_t)fc, e);
            const uint32_t v = e >> (8 * (4 - (int)(la & 3) - S));
            return S == 4 ? v : v & ((1u << (8 * (S & 3))) - 1);
        }
    }
    return dcRead(addr, S, fc, true);
}

// The first k of the n bytes at la that the entry of slot s holds are done: for a bus error after them, the operand's
// bytes done (src/m68020_fault.inc), from done and part (opDone_ and opPart_ before these n bytes)
template <int MODEL> void Core<MODEL>::dcDone(int s, uint32_t la, int k, uint8_t done, uint32_t part) {
    const uint32_t e = cache_.c030.data.data[s] >> (8 * (4 - (int)(la & 3) - k));
    opDone_ = (uint8_t)(done + k);
    opPart_ = k == 4 ? e : (part << (8 * k)) | (e & ((1u << (8 * k)) - 1));
}

// n bytes at la, inside one long word. more: the operand goes on in the next long word; kept and held: as burst();
// noCbreq: no CBREQ for this part, and set for the next part if CIIN ends this one's request
template <int MODEL>
uint32_t Core<MODEL>::dcReadPart(uint32_t la, int n, int fc, bool fast, bool more, bool& kept, uint32_t& held,
                                 bool& noCbreq) {
    DirectCache<16, 4>& c = cache_.c030.data;
    const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
    const int s = c.slot(la), off = (int)(la & 3), shift = 8 * (4 - off - n);
    const uint32_t mask = n == 4 ? 0xffffffffu : (1u << (8 * n)) - 1;
    const uint8_t done = opDone_; // (plainRead() counts its bytes itself; a hit or a fill here)
    const uint32_t part = done ? opPart_ : 0;
    // The read of TAS, CAS and CAS2 always misses (UM30 6-10)
    if (!busLocked_ && c.hit(la, tag) && !(atcBad_ && atcBlocks(la, fc))) {
        dcDone(s, la, n, done, part);
        hitRead030(); // for the timing (src/m68030_timing.inc)
        return (c.data[s] >> shift) & mask;
    }
    xlatCi_ = false;
    const uint32_t pa = translate(la, fc, false, busLocked_);
    if ((cacr_ & CACR_FD) || xlatCi_) return plainRead(la, n, fc, fast);
    // No CBREQ in a read-modify-write, nor for the first part of an operand that goes on in the next line (UM30 6-18)
    const bool first = !(more && (la & 12) == 12);
    if (!cachable(pa, fc, fast)) {
        noCbreq = more && first; // "a second read cycle is initiated ... with CBREQ negated" (UM30 6-19)
        return plainRead(la, n, fc, fast);
    }
    const bool cbreq = (cacr_ & CACR_DBE) && !busLocked_ && first && !noCbreq && burstLine(c, la, tag);
    // Invalid until the long word is complete (a bus error leaves it so). With CBREQ the whole line while the cycles of
    // the operand run: "If the bus error occurs during the first cycle of a burst ..., the entire associated cache line
    // is marked 'invalid'" (UM30 6-19); after them only the entry, as for a bus error in a cycle that only fills it
    // (UM30 6-15: "the corresponding entry is marked invalid")
    const uint64_t entry = (uint64_t)1 << s, lineBits = (uint64_t)0xf << (s & ~3), before = c.valid;
    c.valid &= ~(cbreq ? lineBits : entry);
    uint8_t got = 0;                // bit i: byte i of the long word is in the entry
    for (int i = off; i < off + n;) { // per bus cycle: a bus error in the next one has these bytes done
        i = (int)chunkRead(la, i, fc, fast, got);
        dcDone(s, la, (i < off + n ? i : off + n) - off, done, part);
    }
    if (cbreq) c.valid |= before & lineBits & ~entry;
    if (got == 0xf || fillRest(la, fc, fast, got)) {
        const int line = s / 4;
        if (c.tag[line] != tag) {
            c.valid &= ~((uint64_t)0xf << (line * 4));
            c.tag[line] = tag;
        }
        c.valid |= (uint64_t)1 << s;
        if (cbreq) kept = burst(c, la, pa, fc, fast, more ? &held : nullptr);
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
    // The read of TAS's port again (dcTasRead()) is not a bus cycle of the chip: no time
    if ((unsigned)(t020_.tasByte030 - first) < (unsigned)size) t020_.tasByte030 = 0xff;
    else chargeCycle(c, size, false);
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

// dcWrite() for an operand of S bytes: here if it lies in one long word of a fast page with a 32-bit port and nothing
// translates
template <int MODEL>
template <int S, bool FAST>
void Core<MODEL>::dcWriteOne(uint32_t addr, uint32_t v, int fc) {
    const uint32_t la = addr & busMask();
    int waits = 0;
    unsigned cache = 0;
    if (!FAST || !(S == 1 || (int)(la & 3) + S <= 4) || ((tt0_ | tt1_) & TT_E)) return dcWrite(addr, S, v, fc, FAST);
    uint8_t* const p = hostCycle(la, S, fc, true, waits, cache);
    if (!p) return dcWritePort<S>(addr, v, fc);
    dcWriteEntry<S>(la, v, fc);
    busCycle030(waits, true);
    for (int i = S - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
}

// The other ports and the Bus: in a page of the first 16 MB, with an extension block and without translation tables,
// writeLoop() has the class of the page anyway, so nothing else looks for it
template <int MODEL> template <int S> void Core<MODEL>::dcWritePort(uint32_t addr, uint32_t v, int fc) {
    const uint32_t la = addr & busMask(), page = la >> 16;
    if (!extMem_ || (tc_ & TC_E) || page >= (uint32_t)FAST_PAGES) return dcWrite(addr, S, v, fc, true);
    dcWriteEntry<S>(la, v, fc);
    writeLoop<S, true, true>(la, v, fc, 0);
}

// What a write of S bytes inside one long word does to the cache if nothing translates its address
template <int MODEL>
template <int S>
YAC68K_ALWAYS_INLINE void Core<MODEL>::dcWriteEntry(uint32_t la, uint32_t v, int fc) {
    DirectCache<16, 4>& c = cache_.c030.data;
    const uint32_t tag = (la & ~0xffu) | (uint32_t)fc;
    const int s = c.slot(la);
    xlatCi_ = false;
    if (c.hit(la, tag)) {
        const int shift = 8 * (4 - (int)(la & 3) - S);
        const uint32_t m = (S == 4 ? 0xffffffffu : (1u << (8 * (S & 3))) - 1) << shift;
        c.data[s] = (c.data[s] & ~m) | (v << shift & m);
    } else if ((cacr_ & (CACR_WA | CACR_FD)) == CACR_WA) {
        if (S == 4) c.store(la, tag, v);
        else c.valid &= ~((uint64_t)1 << s);
    }
}

// TAS's read (UM30 6-10): always a miss. Its byte is Bus::tasRead() at pa; when cachable (not frozen, no CIOUT: xlatCi_
// is from TAS's one translation, CIIN negated) the rest of the long word is read as for a fill (fillRest(), inside the
// bus lock), and the entry holds the long word, as after the read of CAS. The chip takes the whole port from its one
// cycle; tasRead() gives one byte, so the fill reads the operand's port again (a choice: one call more on a 16- or
// 32-bit port, a fill cycle for a bus error, but not in the time: chunkRead())
template <int MODEL> uint8_t Core<MODEL>::dcTasRead(uint32_t la, uint32_t pa, int fc) {
    DirectCache<16, 4>& c = cache_.c030.data;
    const int s = c.slot(la), off = (int)(la & 3), shift = 8 * (3 - off);
    const bool fill = !(cacr_ & CACR_FD) && !xlatCi_ && cachable(pa, fc, false);
    if (fill) c.valid &= ~((uint64_t)1 << s); // until the long word is complete (a bus error leaves it so)
    const uint8_t v = bus_->tasRead(pa & busMask(), fc);
    if (fill) {
        c.data[s] = (c.data[s] & ~(0xffu << shift)) | ((uint32_t)v << shift);
        t020_.tasByte030 = (uint8_t)off; // chunkRead(): the operand's port read again takes no time
        const bool done = fillRest(la, fc, false, (uint8_t)(1u << off));
        t020_.tasByte030 = 0xff;
        if (done) {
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

// The bus cycles of the 68020 for n bytes inside one long word, without the data cache. The operand can go on
// after them: they are done then, for a bus error in the rest (readCycles() counts between its cycles only)
template <int MODEL> uint32_t Core<MODEL>::plainRead(uint32_t addr, int n, int fc, bool fast) {
    const uint8_t done = opDone_;
    const uint32_t part = done ? opPart_ : 0;
    uint32_t v;
    if (fast) {
        switch (n) {
        case 1: v = readCycles<1, true, true, false>(addr, fc); break;
        case 2: v = readCycles<2, true, true, false>(addr, fc); break;
        case 3: v = readCycles<3, true, true, false>(addr, fc); break;
        default: v = readCycles<4, true, true, false>(addr, fc); break;
        }
    } else {
        switch (n) {
        case 1: v = readCycles<1, false, true, false>(addr, fc); break;
        case 2: v = readCycles<2, false, true, false>(addr, fc); break;
        case 3: v = readCycles<3, false, true, false>(addr, fc); break;
        default: v = readCycles<4, false, true, false>(addr, fc); break;
        }
    }
    opDone_ = (uint8_t)(done + n);
    opPart_ = n == 4 ? v : (part << (8 * n)) | v;
    return v;
}

template <int MODEL> void Core<MODEL>::plainWrite(uint32_t addr, int n, uint32_t v, int fc, bool fast) {
    const uint8_t done = opDone_;
    if (fast) {
        switch (n) {
        case 1: writeCycles<1, true, true, false>(addr, v, fc); break;
        case 2: writeCycles<2, true, true, false>(addr, v, fc); break;
        case 3: writeCycles<3, true, true, false>(addr, v, fc); break;
        default: writeCycles<4, true, true, false>(addr, v, fc); break;
        }
    } else {
        switch (n) {
        case 1: writeCycles<1, false, true, false>(addr, v, fc); break;
        case 2: writeCycles<2, false, true, false>(addr, v, fc); break;
        case 3: writeCycles<3, false, true, false>(addr, v, fc); break;
        default: writeCycles<4, false, true, false>(addr, v, fc); break;
        }
    }
    opDone_ = (uint8_t)(done + n); // (as in plainRead())
}

} // namespace detail
} // namespace m68k
