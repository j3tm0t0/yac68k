// MC68040 and MC68060: the instruction and the data cache, Core<MODEL> with MODEL == 4 or 6 (included from
// m68k_core.inc). Sources: M68040 User's Manual (UM40) section 4, 3-21, 7-37 and 8-29; M68060 User's Manual (UM60)
// section 5. The lines and counters are in the unit (detail::CacheUnit040); 64 sets by address bits 9-4, on the 68060
// 128 by bits 10-4, 4 lines each, physical addresses.
//
// The 68060 differs in this:
// - One dirty bit for a line (all four D bits here), so a push always writes 16 bytes
// - A write-through access that hits a dirty line, also a read, pushes it first (cleanLine060())
// - TAS and CAS push their line before the lock (checkLocked040()), and BUSCR.L works as the lock of these instructions
//   (the LOCK pin of BUSCR: CpuCore::setLock060(), src/m68k_state.cpp)
// - NAD and NAI: a miss makes no line. FOC and FIC: half a cache (cacheSet040())
// - Table searches go past the data cache
// - A push that fails does not stop the instruction, and the store buffer (src/m68060_fault.inc)
//
// slow040_ is set while a cache is on, so that the fast paths need no test of their own; the accesses then come from
// src/m68040_mmu.inc with a physical address and a cache mode, once for each page of the operand. Here they are split
// at the lines (16 bytes). A line that is replaced or pushed goes through push_, the push buffer.
//
// Choices where the manual is open:
// - The four long words of a push are written in ascending order, with function code 5
// - TAS, CAS and CAS2 are as noncachable in every mode (UM40 4-7 calls them serialized; 3-21 says it for table
//   searches)
// - A noncachable instruction fetch leaves the instruction cache as it is
// - A line that is not kept gives only the operand, or one long word of instructions; the next one reads it again
// - A copyback write whose line cannot be read whole, but the long words of the operand can, goes to memory
// - A push that fails in the locked part of a table search ends the search as a bus error, and the line stays dirty
// - The replacement counters: README, "MC68040". The 68060's step in the same way ("pseudo round-robin", UM60 5-4)

namespace m68k {
namespace detail {

// ---------------------------------------------------------------- a line

// n = 1 to 4 bytes at offset at of a line; they end inside it
template <int MODEL> uint32_t Core<MODEL>::lineBytes040(const uint32_t* line, uint32_t at, int n) {
    const uint32_t* p = line + (at >> 2);
    const int end = (int)(at & 3) + n;
    const uint32_t v = end <= 4 ? p[0] >> (8 * (4 - end)) : p[0] << (8 * (end - 4)) | p[1] >> (8 * (8 - end));
    return n == 4 ? v : v & ((1u << (8 * n)) - 1);
}

// Writes the low n bytes of v there. Returns the D bits of the long words that they touch
template <int MODEL> uint32_t Core<MODEL>::setLineBytes040(uint32_t* line, uint32_t at, int n, uint32_t v) {
    const uint32_t w = at >> 2;
    const int end = (int)(at & 3) + n;
    uint32_t mask = 0xffffffffu >> (8 * (at & 3)); // of the first long word
    if (end <= 4) {
        const int shift = 8 * (4 - end);
        mask = mask >> shift << shift;
        line[w] = (line[w] & ~mask) | ((v << shift) & mask);
        return M68040Unit::LINE_D0 << w;
    }
    line[w] = (line[w] & ~mask) | ((v >> (8 * (end - 4))) & mask);
    const int shift = 8 * (8 - end);
    line[w + 1] = (line[w + 1] & ((1u << shift) - 1)) | v << shift;
    return M68040Unit::LINE_D0 * 3 << w;
}

// The line with pa in a cache (0: data, 1: instructions), or -1
template <int MODEL> YAC68K_ALWAYS_INLINE int Core<MODEL>::findLine040(int cache, uint32_t pa) const {
    const uint32_t* tags = unit().cacheTag_[cache];
    const int set = cacheSet040(cache, pa) * 4;
    const uint32_t key = (pa & M68040Unit::LINE_TAG) | M68040Unit::LINE_VALID;
    for (int i = set; i < set + 4; i++)
        if ((tags[i] & (M68040Unit::LINE_TAG | M68040Unit::LINE_VALID)) == key) return i;
    return -1;
}

// The line that a new one for pa replaces: the first invalid one of the set, otherwise by the counter (UM40 4-4)
template <int MODEL> int Core<MODEL>::victim040(int cache, uint32_t pa) const {
    const Unit& u = unit();
    const int set = cacheSet040(cache, pa) * 4;
    for (int i = set; i < set + 4; i++)
        if (!(u.cacheTag_[cache][i] & M68040Unit::LINE_VALID)) return i;
    return set + (u.cacheCounter_[cache] & 3);
}

// ---------------------------------------------------------------- pushes

// Line i of the data cache into the push buffer
template <int MODEL> void Core<MODEL>::takeLine040(int i) {
    Unit& u = unit();
    const uint32_t tag = u.cacheTag_[0][i], dirty = tag & M68040Unit::LINE_DIRTY;
    u.pushDirty_ = dirty != 0;
    if (!dirty) return;
    u.pushAddr_ = (tag & M68040Unit::LINE_TAG) | (uint32_t)(i >> 2) << 4;
    u.pushSize_ = 16;
    if (!(dirty & (dirty - 1))) { // one long word (UM40 4-13)
        u.pushSize_ = 4;
        for (uint32_t d = dirty; d != M68040Unit::LINE_D0; d >>= 1) u.pushAddr_ += 4;
    }
    for (int n = 0; n < 4; n++) u.push_[n] = u.cacheData_[0][i][n];
}

// The bus cycles of the push buffer, from pushAddr_ on; a line wraps at its end (MOVE16)
template <int MODEL> void Core<MODEL>::writePush040(int fc, bool fast) {
    const Unit& u = unit();
    CycleClass c;
    uint8_t* p = cyclePage(u.pushAddr_, fc, true, c);
    if (!fast) p = nullptr;
    for (uint32_t n = 0; n < u.pushSize_; n += 4) {
        const uint32_t a = (u.pushAddr_ & ~15u) | ((u.pushAddr_ + n) & 12), v = u.push_[(a >> 2) & 3];
        if (MODEL == 6)
            timedCycle060(c, 4, true, n ? Timing060::LINE_REST : Timing060::PUSH); // src/m68060_timing.inc
        else
            lineCycle040(c, true, n == 0);
        if (p) {
            uint8_t* q = p + (a & 0xffff);
            q[0] = (uint8_t)(v >> 24);
            q[1] = (uint8_t)(v >> 16);
            q[2] = (uint8_t)(v >> 8);
            q[3] = (uint8_t)v;
        } else {
            bus_->write32(a, v, fc);
        }
    }
}

// Writes the push buffer to memory if it is dirty. False: bus error
template <int MODEL> bool Core<MODEL>::pushCycles040(int fc) {
    if (!unit().pushDirty_) return true;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        writePush040(fc);
        inIack_ = false;
        return true;
    }
}

// The same, but on the 68060 the instruction goes on after a bus error (src/m68060_fault.inc): always true
template <int MODEL> bool Core<MODEL>::tryPush040(int fc) {
    if (pushCycles040(fc)) return true;
    if (MODEL != 6) return false;
    latePush060();
    return true;
}

// Pushes line i of the data cache if it is dirty, and invalidates it. False: bus error; the line is invalid then too
template <int MODEL> bool Core<MODEL>::dropLine040(int i) {
    takeLine040(i);
    unit().cacheTag_[0][i] = 0;
    unit().dropNear(i);
    return tryPush040();
}

// A push failed, and the instruction or the exception starts again after the access error
template <int MODEL> void Core<MODEL>::pushFault040() {
    Unit& u = unit();
    if (!inGroup0_) { // otherwise the CPU halts
        noteAccess040(u.pushAddr_, u.pushSize_, 0, 0, true);
        u.access_.why = M68040Unit::PUSH;
        for (int n = 0; n < 4; n++) u.failedPush_[n] = u.push_[n];
    }
    group0(2, u.pushAddr_, true, FC_SUPER_DATA);
}

// Before a write-through access of the 68060 to line i of the data cache: a dirty one is pushed, and stays valid (UM60
// 5-10, Table 5-3). The 68040 leaves it dirty
template <int MODEL> void Core<MODEL>::cleanLine060(int i) {
    if (MODEL != 6 || !(unit().cacheTag_[0][i] & M68040Unit::LINE_DIRTY)) return;
    takeLine040(i);
    unit().cacheTag_[0][i] &= ~(uint32_t)M68040Unit::LINE_DIRTY;
    unit().dropNear(i);
    tryPush040();
}

// A push failed in a write of an instruction that goes on: its first write fault
template <int MODEL> void Core<MODEL>::addPush040() {
    M68040Unit& u = *unit040_;
    for (int n = 0; n < 4; n++) u.failedPush_[n] = u.push_[n];
    addWrite040(u.pushAddr_, u.pushSize_, 0, 0, M68040Unit::PUSH);
}

// Before the first cycle of TAS, inside the lock (68060: before it, also for CAS): its line leaves the data cache
template <int MODEL> void Core<MODEL>::tasLine040(uint32_t pa) {
    if (!dataCache040()) return;
    const int i = findLine040(0, pa);
    if (i >= 0 && !dropLine040(i)) pushFault040();
}

// ---------------------------------------------------------------- line fills

// Whether TCI is set for the line fill that starts at pa
template <int MODEL> bool Core<MODEL>::inhibited040(uint32_t pa, int fc, bool fastPage) {
    if (extMem_) {
        const ExtHeader* e = ext();
        const uint32_t page = pa >> 16;
        int cls;
        if (page < (uint32_t)FAST_PAGES) {
            cls = e->lowClass[page];
        } else {
            cls = e->area[page >> 8];
            if (cls & ExtHeader::AREA_DETAIL) cls = extDetail(cls & 0x7f)->pageClass[page & 255];
        }
        if (const int inhibit = e->classCache[cls] & 3) return inhibit == 2;
    }
    return !fastPage && bus_->cacheInhibit(pa, fc);
}

// The four long words of the line of pa into fill_, from the one at pa on; fillCount_: how many could be read. p: the
// fast page, or nullptr
template <int MODEL>
YAC68K_ALWAYS_INLINE void Core<MODEL>::readLongs040(uint32_t pa, int fc, const uint8_t* p, const CycleClass& c) {
    Unit& u = unit();
    for (uint32_t n = 0; n < 16; n += 4) {
        const uint32_t a = (pa & ~15u) | ((pa + n) & 12);
        if (MODEL == 6)
            timedCycle060(c, 4, false, n ? Timing060::LINE_REST : Timing060::LINE_FIRST); // src/m68060_timing.inc
        else
            lineCycle040(c, false, n == 0);
        uint32_t v;
        if (p) {
            const uint8_t* q = p + (a & 0xffff);
            v = (uint32_t)q[0] << 24 | (uint32_t)q[1] << 16 | (uint32_t)q[2] << 8 | q[3];
        } else {
            v = bus_->read32(a, fc);
        }
        u.fill_[(a >> 2) & 3] = v;
        u.fillCount_++;
    }
}

// Reads the line of pa for a cache. False: a bus error, or the line is not to be cached
template <int MODEL> YAC68K_NOINLINE bool Core<MODEL>::readLine040(uint32_t pa, int fc, bool fast) {
    Unit& u = unit();
    u.fillCount_ = 0;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false;
        return false;
    } else {
        inIack_ = true;
        CycleClass c;
        const uint8_t* p = cyclePage(pa, fc, false, c);
        if (!fast) p = nullptr;
        const bool keep = !inhibited040(pa & ~3u, fc, p != nullptr);
        readLongs040(pa, fc, p, c);
        inIack_ = false;
        return keep;
    }
}

// A new line for pa in place of line i. The old one is in the push buffer then, for tryPush040(). False: the line of pa
// is only in fill_, as far as it could be read; a dirty line i stays, a clean one is invalid (UM40 4-12, 7-37)
template <int MODEL> bool Core<MODEL>::allocate040(int cache, int i, uint32_t pa, int fc, bool fast) {
    Unit& u = unit();
    if (cache) u.dropCode(i);
    else u.dropNear(i);
    if (!(u.cacheTag_[cache][i] & M68040Unit::LINE_DIRTY)) u.cacheTag_[cache][i] = 0;
    if (!readLine040(pa, fc, fast)) return false;
    if (cache == 0) takeLine040(i);
    u.cacheTag_[cache][i] = (pa & M68040Unit::LINE_TAG) | M68040Unit::LINE_VALID;
    for (int n = 0; n < 4; n++) u.cacheData_[cache][i][n] = u.fill_[n];
    return true;
}

// ---------------------------------------------------------------- the accesses

// The part of an operand on one page (1 to 4 bytes) with the cache mode of the page. allocate: a miss reads the line. A
// bus error is that of the operand in access_
template <int MODEL>
uint32_t Core<MODEL>::readData040(uint32_t pa, int left, int fc, bool fast, uint8_t mode, bool allocate) {
    if (!dataCache040() || mode == M68040Unit::BYPASS) return readPart040(pa, left, fc, fast);
    Unit& u = unit();
    if (MODEL == 6 && (cacr_ & CACR060_NAD)) allocate = false;
    uint32_t v = 0;
    while (left > 0) {
        const uint32_t at = pa & 15;
        const int n = left < (int)(16 - at) ? left : (int)(16 - at);
        const int i = findLine040(0, pa);
        uint32_t part;
        if (mode >= M68040Unit::NONCACHABLE || locked040()) {
            if (i >= 0 && !dropLine040(i)) pushFault040();
            part = readPart040(pa, n, fc, fast);
        } else {
            const int old = i < 0 && allocate ? victim040(0, pa) : 0;
            u.cacheCounter_[0] = (uint8_t)(u.cacheCounter_[0] + ((int)(at & 7) + n > 8 ? 2 : 1)); // half-lines
            if (i >= 0) {
                if (mode == M68040Unit::WRITE_THROUGH) cleanLine060(i);
                part = lineBytes040(u.cacheData_[0][i], at, n);
            } else if (!allocate) {
                part = readPart040(pa, n, fc, fast);
            } else {
                const bool kept = allocate040(0, old, pa, fc, fast);
                if (u.fillCount_ < ((int)(at & 3) + n + 3) >> 2) {
                    if (MODEL == 6) fillFault060(pa); // src/m68060_fault.inc
                    group0(2, u.access_.addr, false, fc);
                }
                part = lineBytes040(u.fill_, at, n);
                if (kept && !tryPush040()) pushFault040();
            }
        }
        v = n == 4 ? part : v << (8 * n) | part;
        pa += (uint32_t)n;
        left -= n;
    }
    return v;
}

// The same for a write. After PUSHED all of it is written, but a push failed; after PUSH_FIRST the push failed before
// the end of it
template <int MODEL>
typename Core<MODEL>::Written Core<MODEL>::writeData040(uint32_t pa, uint32_t v, int left, int fc, bool fast,
                                                        uint8_t mode) {
    if (!dataCache040() || mode == M68040Unit::BYPASS)
        return writeMemory040(pa, v, left, fc, fast, mode) ? Written::DONE : Written::FAILED;
    Unit& u = unit();
    while (left > 0) {
        const uint32_t at = pa & 15;
        const int n = left < (int)(16 - at) ? left : (int)(16 - at);
        left -= n;
        const uint32_t part = v >> (8 * left);
        int i = findLine040(0, pa);
        bool memory = true;
        if (mode >= M68040Unit::NONCACHABLE || locked040()) {
            if (i >= 0 && !dropLine040(i)) return Written::PUSH_FIRST;
        } else if (mode == M68040Unit::WRITE_THROUGH) { // the line first (UM40 7-37)
            if (MODEL == 6 && i >= 0) {
                writeThrough060(i, pa, part, n, fc, fast);
                memory = false;
            } else if (i >= 0) {
                setLineBytes040(u.cacheData_[0][i], at, n, part);
            }
            for (int done = 0; done < n; u.cacheCounter_[0]++) done += pieceBytes040(pa + (uint32_t)done, n - done);
        } else {
            // The frame of an exception makes no new line (UM40 4-7, UM60 5-9)
            const bool allocate = !exception040() && !(MODEL == 6 && (cacr_ & CACR060_NAD));
            const int old = i < 0 && allocate ? victim040(0, pa) : 0;
            u.cacheCounter_[0]++;
            bool made = false;
            if (i < 0 && allocate) {
                if (allocate040(0, old, pa, fc, fast)) {
                    made = true;
                    i = old;
                } else if (u.fillCount_ < ((int)(at & 3) + n + 3) >> 2) {
                    if (MODEL == 6) fillFault060(pa);
                    return Written::FAILED;
                }
            }
            if (i >= 0) {
                const uint32_t dirty = setLineBytes040(u.cacheData_[0][i], at, n, part);
                u.dropNear(i);
                u.cacheTag_[0][i] |= MODEL == 6 ? (uint32_t)M68040Unit::LINE_DIRTY : dirty;
                memory = false;
                if (made && !tryPush040()) return left > 0 ? Written::PUSH_FIRST : Written::PUSHED;
            }
        }
        if (memory && !writeMemory040(pa, part, n, fc, fast, mode)) return Written::FAILED;
        pa += (uint32_t)n;
    }
    return Written::DONE;
}

// A write-through write of n bytes to line i. The line after the memory, for each bus cycle, so that it has nothing of
// a write that failed and that the instruction does again after RTE
template <int MODEL>
void Core<MODEL>::writeThrough060(int i, uint32_t pa, uint32_t v, int n, int fc, bool fast) {
    cleanLine060(i);
    while (n > 0) {
        const int part = pieceBytes040(pa, n);
        n -= part;
        writeMemory040(pa, v >> (8 * n), part, fc, fast, M68040Unit::WRITE_THROUGH);
        setLineBytes040(unit().cacheData_[0][i], pa & 15, part, v >> (8 * n));
        pa += (uint32_t)part;
    }
}

// The long word of instructions at pa, a multiple of 4, into holdData_. False: bus error. The line is read from the
// half-line on (UM40 7-13), on the 68060 from the long word on (UM60 7-16)
template <int MODEL> bool Core<MODEL>::fetchCached040(uint32_t pa, int fc) {
    Unit& u = unit();
    const int i = findLine040(1, pa), w = (int)((pa >> 2) & 3);
    if (i >= 0) {
        u.cacheCounter_[1]++;
        holdData_ = u.cacheData_[1][i][w];
        t020_.carryNext = 0; // for the timing: at a new address there is nothing to wait for
        return true;
    }
    const int old = victim040(1, pa);
    u.cacheCounter_[1]++;
    if (MODEL == 6 && (cacr_ & CACR060_NAI)) return fetchPhysical040(pa, fc);
    t020_.fetching = true; // for the timing (src/m68040_timing.inc)
    allocate040(1, old, MODEL == 6 ? pa : pa & ~7u, fc, true);
    t020_.fetching = false;
    if (u.fillCount_ <= (MODEL == 6 ? 0 : w & 1)) return false;
    holdData_ = u.fill_[w];
    return true;
}

// A descriptor of a table search (UM40 3-21): a hit is read from the line, a miss makes no new one. locked: for the
// read-modify-write, the line leaves the cache first. False: bus error. The searches of the 68060 go past the cache
// (UM60 5-9)
template <int MODEL> bool Core<MODEL>::walkRead040(uint32_t pa, uint32_t& d, bool locked) {
    if (MODEL != 6 && dataCache040()) {
        Unit& u = unit();
        const int i = findLine040(0, pa);
        if (locked) {
            if (i >= 0) {
                takeLine040(i);
                if (!tryPush040()) return false;
                u.cacheTag_[0][i] = 0;
                u.dropNear(i);
            }
        } else {
            u.cacheCounter_[0]++;
            if (i >= 0) {
                d = u.cacheData_[0][i][(pa >> 2) & 3];
                return true;
            }
        }
    }
    return tryRead040(pa, d);
}

// The unlocked write of a descriptor: write-through
template <int MODEL> bool Core<MODEL>::walkWrite040(uint32_t pa, uint32_t d) {
    if (MODEL != 6 && dataCache040()) {
        Unit& u = unit();
        const int i = findLine040(0, pa);
        if (i >= 0) u.cacheData_[0][i][(pa >> 2) & 3] = d;
        u.cacheCounter_[0]++;
    }
    return tryWrite040(pa, d, 4, FC_SUPER_DATA, true);
}

// What walkRead040() would read, without a change. locked: the line is pushed first, all of it or the one dirty long
// word (takeLine040()), and memory is read. The read finds what was pushed if both use the Bus or the same fast page.
// With two buffers it finds what the one for reads has. With one buffer and the Bus only the host knows if they are the
// same memory, so only a value that both have is an answer. False: no answer, or neither the cache, a fast page nor
// Bus::peek32() has it
template <int MODEL> bool Core<MODEL>::peek040(uint32_t pa, uint32_t& d, bool locked) const {
    int i = -1;
    if (MODEL != 6 && dataCache040()) i = findLine040(0, pa); // the 68060: walkRead040()
    if (MODEL != 6 && i >= 0) {
        const uint32_t w = (pa >> 2) & 3, dirty = unit040_->cacheTag_[0][i] & M68040Unit::LINE_DIRTY;
        const uint32_t cached = unit040_->cacheData_[0][i][w];
        const bool pushed = (dirty & (dirty - 1)) || (dirty & (M68040Unit::LINE_D0 << w));
        CycleClass c;
        const uint8_t* const from = locked && pushed ? cyclePage(pa, FC_SUPER_DATA, false, c) : nullptr;
        const uint8_t* const to = locked && pushed ? cyclePage(pa, FC_SUPER_DATA, true, c) : nullptr;
        if (!locked || (pushed && from == to)) {
            d = cached;
            return true;
        }
        if (pushed && (!from || !to)) return peekLong(pa, d) && d == cached;
    }
    return peekLong(pa, d);
}

// ---------------------------------------------------------------- snooping (Cpu::cacheSnoopRead(), cacheSnoopWrite())

// The dirty long words of line i of the data cache to memory, without cycles of the CPU. Not through push_, which a
// push may be using when a Bus callback calls this
template <int MODEL> void Core<MODEL>::writeDirty040(int i) {
    const uint32_t tag = unit().cacheTag_[0][i];
    const uint32_t line = (tag & M68040Unit::LINE_TAG) | (uint32_t)(i >> 2) << 4;
    CycleClass c;
    uint8_t* p = cyclePage(line, FC_SUPER_DATA, true, c);
    for (uint32_t n = 0; n < 4; n++) {
        if (!(tag & (M68040Unit::LINE_D0 << n))) continue;
        const uint32_t v = unit().cacheData_[0][i][n];
        if (p) {
            uint8_t* q = p + (line & 0xffff) + 4 * n;
            q[0] = (uint8_t)(v >> 24);
            q[1] = (uint8_t)(v >> 16);
            q[2] = (uint8_t)(v >> 8);
            q[3] = (uint8_t)v;
        } else {
            bus_->write32(line + 4 * n, v, FC_SUPER_DATA);
        }
    }
}

// The same, and the line is clean then. False: bus error, and it stays dirty. The access of the CPU in whose callback
// this may run has its own jmp_buf, abort_ or iackAbort_, and goes on either way
template <int MODEL> bool Core<MODEL>::snoopPush040(int i) {
    jmp_buf here;
    void* const outer = unit().snoopAbort_; // of a snoop in whose write the Bus calls this one, if inside
    const bool inside = inSnoop_;
    if (YAC68K_SETJMP(here)) {
        unit().snoopAbort_ = outer;
        inSnoop_ = inside;
        return false;
    }
    unit().snoopAbort_ = &here;
    inSnoop_ = true;
    writeDirty040(i);
    unit().snoopAbort_ = outer;
    inSnoop_ = inside;
    unit().cacheTag_[0][i] &= ~(uint32_t)M68040Unit::LINE_DIRTY;
    unit().dropNear(i);
    return true;
}

// A device is going to read or write length bytes at the physical address addr (a simple form of UM40 4-8 to 4-10; the
// 68060's snooping only invalidates, UM60 5-10, but this does the same for it). First the dirty lines that it does not
// overwrite completely go to memory. Only when that has worked do lines become invalid: after a bus error the device
// does not write, and no data is lost
template <int MODEL> bool Core<MODEL>::snoop040(uint32_t addr, uint32_t length, bool write) {
    if (length == 0) return true;
    Unit& u = unit();
    const uint32_t last = length - 1 > ~addr ? 0xffffffffu : addr + (length - 1);
    const uint32_t lines = (last >> 4) - (addr >> 4) + 1;
    bool ok = true;
    for (int pass = 0; pass <= (write ? 2 : 0) && ok; pass++) { // 0: push, 1 and 2: invalidate data, instructions
        const int cache = pass == 2 ? 1 : 0;
        for (uint32_t n = 0; n < lines && n < 64; n++) {
            const int set = (int)(((addr >> 4) + n) & 63) * 4;
            for (int i = set; i < Unit::LINES; i += (i & 3) == 3 ? 253 : 1) { // 68060: also those of set + 64
                const uint32_t tag = u.cacheTag_[cache][i];
                const uint32_t line = (tag & M68040Unit::LINE_TAG) | (uint32_t)(i >> 2) << 4;
                if (!(tag & M68040Unit::LINE_VALID) || (line | 15) < addr || line > last) continue;
                if (pass > 0) {
                    u.cacheTag_[cache][i] = 0;
                    if (cache) u.dropCode(i);
                    else u.dropNear(i);
                } else if ((tag & M68040Unit::LINE_DIRTY) && !(write && line >= addr && (line | 15) <= last))
                    ok = snoopPush040(i) && ok;
            }
        }
    }
    return ok;
}

// ---------------------------------------------------------------- the instructions

// CINV (bit 5 = 0) and CPUSH (PRM 6-3, 6-8; UM40 4-5), also for a cache that is off. Bits 7-6: the caches, 4-3: a line,
// a page or all; An is a physical address. Afterwards the next words are fetched again (UM40 4-10). Choices:
// - A push that fails: the line is invalid (UM40 7-37), and the instruction runs again after RTE for the other lines
// - No interrupt is taken before all lines are done. The page size is TC.P, also with TC.E = 0
// On the 68060 a push that fails does not stop the instruction, DPI keeps the lines of the data cache that CPUSH writes
// (UM60 5-6), and with half a cache (FOC, FIC) all lines count, also those that no access finds then (a choice)
template <int MODEL> void Core<MODEL>::opCache040(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    Unit& u = unit();
    const uint32_t addr = a_[op & 7];
    const int scope = (op >> 3) & 3;
    const uint32_t mask = scope == 1 ? ~15u : scope == 2 ? ~(pageSize040() - 1) : 0;
    const bool keep = MODEL == 6 && (cacr_ & CACR060_DPI);
    // A line: the 4 of its set, on the 68060 of the two sets where it can be
    const int first = scope == 1 ? (int)((addr >> 4) & 63) * 4 : 0;
    const int next = scope == 1 ? 256 : (int)Unit::LINES, n = scope == 1 ? 4 : (int)Unit::LINES;
    uint16_t lines = 0; // 68040: pushed; they are in the time of CPUSHP and CPUSHA with 1 clock
    for (int cache = 0; cache < 2; cache++) {
        if (!(op & (0x40 << cache))) continue;
        for (int start = first; start < Unit::LINES; start += next) {
            for (int i = start; i < start + n; i++) {
                const uint32_t tag = u.cacheTag_[cache][i];
                const uint32_t line = (tag & M68040Unit::LINE_TAG) | (uint32_t)(i >> 2) << 4;
                if (!(tag & M68040Unit::LINE_VALID) || ((line ^ addr) & mask)) continue;
                if (cache == 0 && (op & 0x20) && keep) {
                    cleanLine060(i);
                } else if (cache == 0 && (op & 0x20)) {
                    if (!dropLine040(i)) pushFault040();
                    if (scope != 1 && u.pushDirty_) lines++;
                } else {
                    u.cacheTag_[cache][i] = 0;
                    if (cache) u.dropCode(i);
                    else u.dropNear(i);
                }
            }
        }
    }
    if (MODEL == 4) {
        t020_.data = (uint16_t)(t020_.fetchCycles - lines); // the instruction waits for its pushes (UM40 10-8)
        t020_.fetchCycles = 0;
    }
    if (MODEL == 6) {
        if (op & 0x80) unit060_->clearBranches(); // of the instruction cache, whatever the scope (UM60 5-15)
        unit060_->time_.ownFetch = true;          // src/m68060_timing.inc
    }
    refetch();
}

// The accesses of MOVE16 (UM40 4-7, 8-29): a line is read from the data cache if it is there, and written to memory; no
// new line is made. A bus error of the write is write-back 1 of a complete instruction, any other fault repeats it.
// Choices:
// - A line of a noncachable page leaves the cache before the read or the write, as for other accesses: pushed if it is
//   dirty, and invalidated. For a write to a cachable page it is only invalidated, as all of it is written
// - The counter steps as for other accesses: by 2 half-lines and by 1 write, if the page is cachable
// The 68060 (UM60 5-9) does the same, but a bus error of the write is that of a push, or of the instruction
// (moveLine060(), src/m68060_fault.inc)
template <int MODEL> void Core<MODEL>::copyLine040(uint32_t from, uint32_t to) {
    Unit& u = unit();
    const int fc = fcData();
    uint32_t pa;
    uint8_t mode;
    if (MODEL == 6) operand060(); // its source: the time line (src/m68060_timing.inc)
    noteAccess040(from, 16, 0, fc, false);
    if (!translate040(from, fc, false, pa, mode)) atcFault040(M68040Unit::ATC_FAULT | M68040Unit::LINE);
    const bool cachable = mode < M68040Unit::NONCACHABLE && !(MODEL == 6 && locked040());
    const int i = dataCache040() ? findLine040(0, pa) : -1;
    if (dataCache040() && cachable) u.cacheCounter_[0] = (uint8_t)(u.cacheCounter_[0] + 2);
    if (i >= 0 && cachable) {
        for (int n = 0; n < 4; n++) u.fill_[n] = u.cacheData_[0][i][n];
        if (mode == M68040Unit::WRITE_THROUGH) cleanLine060(i);
    } else {
        if (i >= 0 && !dropLine040(i)) pushFault040();
        u.access_.why = M68040Unit::LINE; // for a bus error
        CycleClass c;
        const uint8_t* p = cyclePage(pa, fc, false, c);
        if (MODEL == 6 && lock060_) p = nullptr; // an operand of the lock of BUSCR goes to the Bus, as those of CAS
        u.fillCount_ = 0;
        lockOperand060(); // src/m68k_core.h
        readLongs040(pa, fc, p, c);
        u.access_.why = 0;
    }

    for (int n = 0; n < 4; n++) u.failedPush_[n] = u.fill_[n]; // PD0 to PD3, if the write fails
    noteAccess040(to, 16, 0, fc, true);
    if (!translate040(to, fc, true, pa, mode)) atcFault040(M68040Unit::ATC_FAULT | M68040Unit::LINE);
    if (dataCache040()) {
        const int old = findLine040(0, pa);
        // The 68060 pushes a dirty line first, but not on a copyback page (UM60 5-9, 5-10, 5-14). On the 68040 a
        // noncachable write pushes a dirty line first (UM40 4-7); else the line is only invalidated
        if (MODEL == 6 && old >= 0 && (mode != M68040Unit::COPYBACK || locked040())) dropLine040(old);
        if (MODEL != 6 && old >= 0 && mode >= M68040Unit::NONCACHABLE && !dropLine040(old)) pushFault040();
        if (old >= 0) {
            u.cacheTag_[0][old] = 0;
            u.dropNear(old);
        }
        if (mode < M68040Unit::NONCACHABLE) u.cacheCounter_[0]++;
    }
    for (int n = 0; n < 4; n++) u.push_[n] = u.fill_[n];
    u.pushAddr_ = pa;
    u.pushSize_ = 16;
    u.pushDirty_ = true;
    if (MODEL == 6) return moveLine060(fc, mode);
    if (!tryPush040(fc)) addWrite040(to, 16, 0, fc, M68040Unit::LINE);
}

// MOVE16 (PRM 4-126): (Ax)+,(Ay)+ with Ay in the second word, or one absolute address. With Ax = Ay the register is
// incremented once (UM40 1-20)
template <int MODEL> void Core<MODEL>::opMove16(uint16_t op) {
    const int x = op & 7;
    if (op & 0x20) {
        const int y = (readExt() >> 12) & 7; // the other bits are ignored (a choice)
        copyLine040(a_[x], a_[y]);
        a_[x] += 16;
        if (y != x) a_[y] += 16;
    } else {
        const uint32_t addr = readExtLong();
        if (op & 8)
            copyLine040(addr, a_[x]);
        else
            copyLine040(a_[x], addr);
        if (!(op & 0x10)) a_[x] += 16;
    }
    prefetch();
}

} // namespace detail
} // namespace m68k
