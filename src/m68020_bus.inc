// MC68020 bus cycles: Core<MODEL> with MODEL >= 2 (included from m68k_core.inc).
// UM 5-5 to 5-21 and Table 5-6. Each operand is split into bus cycles. A cycle moves the bytes from its address up to
// the next boundary of the port width (the device's, from Bus::portWidth(); 32 bits for a fast page), at most the rest
// of the operand, in ascending address order. A cycle is one call, or two if no single call can make it (3 bytes, or
// 2 bytes at 4n+1); it is one bus cycle, which src/m68020_timing.inc counts. The Bus never gets a misaligned read16,
// read32, write16 or write32.

namespace m68k {
namespace detail {

// The page of a bus cycle at addr: its fast page (nullptr if none), and with an extension block its class's port width
// and wait states. The read and write pointers of a page are the same kind of pointer here; a read only reads
template <int MODEL> uint8_t* Core<MODEL>::cyclePage(uint32_t addr, int fc, bool write, CycleClass& c) const {
    int s = (fc >> 2) & 1;
    uint32_t page = addr >> 16;
    uint8_t* p = nullptr;
    const ExtHeader* e = extMem_ ? ext() : nullptr;
    int cls = 0;
    if (page < (uint32_t)FAST_PAGES) {
        p = write ? fastWrite_[s][page] : const_cast<uint8_t*>(fastRead_[s][page]);
        if (e) cls = e->lowClass[page];
    } else if (e) {
        uint8_t a = e->area[page >> 8];
        if (a & ExtHeader::AREA_DETAIL) {
            const ExtDetail* d = extDetail(a & 0x7f);
            cls = d->pageClass[page & 255];
            p = write ? d->fastWrite[s][page & 255] : const_cast<uint8_t*>(d->fastRead[s][page & 255]);
        } else {
            cls = a;
        }
    }
    if (e) {
        c.width = e->classWidth[cls];
        c.waits = e->classWaits[cls];
        const uint8_t k = e->classCache[cls];
        c.inhibit = k & 3;
        c.termination = k >> 2;
    } else {
        c.width = c.inhibit = c.termination = 0;
        c.waits = nullptr;
    }
    return p;
}

// The long word at the physical address pa, a multiple of 4, for Cpu::translate(): what a table search would read,
// without a bus cycle. False if neither a fast page nor the Bus gives it
template <int MODEL> bool Core<MODEL>::peekLong(uint32_t pa, uint32_t& v) const {
    CycleClass c;
    const uint8_t* p = cyclePage(pa, FC_SUPER_DATA, false, c);
    if (!p) return bus_->peek32(pa, FC_SUPER_DATA, v);
    p += pa & 0xffff;
    v = (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    return true;
}

// Bytes that a bus cycle at addr moves at most: up to the next boundary of the port. Width 0: a fast page is a 32-bit
// port, otherwise the Bus says
template <int MODEL> int Core<MODEL>::cycleBytes(uint32_t addr, int fc, bool fast, int width) {
    if (width == 0) width = fast ? 32 : bus_->portWidth(addr, fc);
    int port = width == 8 ? 1 : width == 16 ? 2 : 4;
    return port - (int)(addr & (uint32_t)(port - 1));
}

// A bus cycle of n bytes, with the wait states of its class (src/m68020_timing.inc counts it)
template <int MODEL> void Core<MODEL>::chargeCycle(const CycleClass& c, int n, bool write) {
    if (MODEL == 3) return cycle030(c, n, write); // src/m68030_timing.inc
    busCycle020(c.waits ? c.waits[(write ? 3 : 0) + (n == 1 ? 0 : n == 2 ? 1 : 2)] : 0, write);
}

// One bus cycle of n bytes (1 to 4, inside one long word) through the Bus
template <int MODEL> uint32_t Core<MODEL>::busReadCycle(uint32_t addr, int n, int fc) {
    switch (n) {
    case 1:
        return bus_->read8(addr, fc);
    case 2:
        if (!(addr & 1)) return bus_->read16(addr, fc);
        {
            uint32_t hi = bus_->read8(addr, fc); // 4n+1: two bytes on the middle lanes
            return (hi << 8) | bus_->read8((addr + 1) & busMask(), fc);
        }
    case 3:
        if (addr & 1) {
            uint32_t hi = bus_->read8(addr, fc);
            return (hi << 16) | bus_->read16((addr + 1) & busMask(), fc);
        } else {
            uint32_t hi = bus_->read16(addr, fc);
            return (hi << 8) | bus_->read8((addr + 2) & busMask(), fc);
        }
    default:
        return bus_->read32(addr, fc);
    }
}

template <int MODEL> void Core<MODEL>::busWriteCycle(uint32_t addr, int n, uint32_t v, int fc) {
    switch (n) {
    case 1:
        bus_->write8(addr, (uint8_t)v, fc);
        return;
    case 2:
        if (!(addr & 1)) {
            bus_->write16(addr, (uint16_t)v, fc);
        } else {
            bus_->write8(addr, (uint8_t)(v >> 8), fc);
            bus_->write8((addr + 1) & busMask(), (uint8_t)v, fc);
        }
        return;
    case 3:
        if (addr & 1) {
            bus_->write8(addr, (uint8_t)(v >> 16), fc);
            bus_->write16((addr + 1) & busMask(), (uint16_t)v, fc);
        } else {
            bus_->write16(addr, (uint16_t)(v >> 8), fc);
            bus_->write8((addr + 2) & busMask(), (uint8_t)v, fc);
        }
        return;
    default:
        bus_->write32(addr, v, fc);
    }
}

// No extension block (so no classes) and no translation tables: an address that TTx translate stays the same, and who
// needs their CI bits (xlatCi_) calls translate()
template <int MODEL> YAC68K_HOT bool Core<MODEL>::plainBus() const {
    return !extMem_ && !(MODEL == 3 && (tc_ & TC_E));
}

// The same results as cyclePage() and chargeCycle(), for the most frequent cycle with an extension block: in a fast page of
// the first 16 MB whose class is a 32-bit port (or has no width), without translation tables. The host memory at pa, with
// waits: what busCycle030() / busCycle020() count for n bytes, and cache: ExtHeader::classCache; nullptr: any other cycle.
// TTx keep the address, and who needs their CI bits looks at them (as for plainBus())
template <int MODEL>
YAC68K_ALWAYS_INLINE uint8_t* Core<MODEL>::hostCycle(uint32_t pa, int n, int fc, bool write, int& waits,
                                                     unsigned& cache) const {
    const uint32_t page = pa >> 16;
    if (page >= (uint32_t)FAST_PAGES || (MODEL == 3 && (tc_ & TC_E))) return nullptr;
    const int s = (fc >> 2) & 1;
    uint8_t* const p = write ? fastWrite_[s][page] : const_cast<uint8_t*>(fastRead_[s][page]);
    if (!p) return nullptr;
    cache = 0;
    waits = 0;
    if (extMem_) {
        const ExtHeader* const e = ext();
        const int cls = e->lowClass[page];
        if (e->classWidth[cls] & 31) return nullptr; // 8 or 16
        cache = e->classCache[cls];
        waits = e->classWaits[cls][(write ? 3 : 0) + (n == 1 ? 0 : n == 2 ? 1 : 2)];
    }
    if (MODEL == 3 && cache >> 2 == 0) waits++; // (as in cycle030())
    return p + (pa & 0xffff);
}

// An operand of S bytes at any address. Most are one bus cycle, made here; the others, and all with an extension block
// or a translation that hostCycle() or hostOperand() do not know, go to readLoop(). Both do the same for the same cycle
template <int MODEL>
template <int S, bool FAST, bool XLATE, bool DATA>
uint32_t Core<MODEL>::readCycles(uint32_t addr, int fc) {
    if (MODEL >= 4) return readCycles040<S, FAST>(addr, fc); // src/m68040_fault.inc
    return readCycles020<S, FAST, XLATE, DATA>(addr, fc);
}

// Also called directly by busFetch020(), where the long word is known to be aligned.
template <int MODEL>
template <int S, bool FAST, bool XLATE, bool DATA>
YAC68K_HOT uint32_t Core<MODEL>::readCycles020(uint32_t addr, int fc) {
    if (MODEL == 3 && XLATE && DATA && dataCacheOn()) return dcReadOne<S, FAST>(addr, fc); // src/m68030_cache.inc
    int width = 0;
    const bool one = S == 1 || (int)(addr & 3) + S <= 4;
    if (FAST && MODEL < 4 && one && extMem_) {
        int waits = 0;
        unsigned cache = 0;
        if (const uint8_t* p = hostCycle(addr & busMask(), S, fc, false, waits, cache)) {
            if (MODEL == 3) busCycle030(waits, false);
            else busCycle020(waits, false);
            uint32_t v = p[0];
            for (int i = 1; i < S; i++) v = (v << 8) | p[i];
            return v;
        }
    }
    if (one && plainBus()) {
        const uint32_t a = addr & busMask(), page = a >> 16;
        const uint8_t* p = FAST && page < (uint32_t)FAST_PAGES ? fastRead_[(fc >> 2) & 1][page] : nullptr;
        if (!p) width = bus_->portWidth(a, fc);
        if (p || cycleBytes(a, fc, false, width ? width : 32) >= S) {
            chargeCycle(CycleClass{0, nullptr, 0, 0}, S, false);
            if (!p) return busReadCycle(a, S, fc);
            p += a & 0xffff;
            uint32_t v = p[0];
            for (int i = 1; i < S; i++) v = (v << 8) | p[i];
            return v;
        }
    }
    if (MODEL == 3 && XLATE && FAST && hostRead_) {
        if (const uint8_t* p = hostOperand<S>(addr, fc, false)) { // src/m68030_mmu.inc
            uint32_t v = 0;
            for (int i = 0; i < S; i++) v = (v << 8) | p[i];
            return v;
        }
    }
    return readLoop<S, FAST, XLATE>(addr, fc, width);
}

// Two bus cycles of a word each, of the class c, for a long word at the physical address a: a 16-bit port and a multiple of
// 4. In a fast page nothing can come between the two
template <int MODEL>
YAC68K_ALWAYS_INLINE bool Core<MODEL>::twoWords(const CycleClass& c, uint32_t a) {
    return c.width == 16 && !(a & 3);
}

// The second word cycle of readWords() and writeWords(). The Bus may have changed what is known of the page, for example with
// setFastPage(). If this cycle goes through the Bus as the first one did, in a page of the first 16 MB: true, and it is
// counted. TC.E is clear, and a callback may not change that
template <int MODEL>
template <bool FAST>
YAC68K_ALWAYS_INLINE bool Core<MODEL>::secondWord(uint32_t a, int fc, bool write) {
    const uint32_t page = a >> 16;
    if (!extMem_ || page >= (uint32_t)FAST_PAGES) return false;
    const ExtHeader* const e = ext();
    const int cls = e->lowClass[page], s = (fc >> 2) & 1;
    if (e->classWidth[cls] != 16 || (FAST && (write ? fastWrite_[s][page] : fastRead_[s][page]))) return false;
    const int waits = e->classWaits[cls][write ? 4 : 1];
    if (MODEL == 3) busCycle030(waits + 1, write); // (as in cycle030(): a 16-bit port has termination 0)
    else busCycle020(waits, write);
    return true;
}

// A long word through the Bus as the two words of twoWords(), for the loops below: a is the physical address, the same as the
// logical one, and waits ExtHeader::classWaits of the class of the first cycle (not the CycleClass itself: a reference to it
// would keep it in memory and make the loops slower)
template <int MODEL>
template <bool FAST, bool XLATE>
uint32_t Core<MODEL>::readWords(uint32_t a, int fc, const uint8_t* waits) {
    chargeCycle(CycleClass{16, waits, 0, 0}, 2, false);
    const uint32_t v = bus_->read16(a, fc);
    if (FAULT020 && XLATE) opPart_ = v, opDone_ = 2; // (as in readLoop(): nothing is done before a whole long word)
    if (secondWord<FAST>(a + 2, fc, false)) return v << 16 | bus_->read16(a + 2, fc);
    return v << 16 | readLoop<2, FAST, XLATE>(a + 2, fc, 0);
}

template <int MODEL>
template <bool FAST, bool XLATE>
void Core<MODEL>::writeWords(uint32_t a, uint32_t v, int fc, const uint8_t* waits) {
    chargeCycle(CycleClass{16, waits, 0, 0}, 2, true);
    bus_->write16(a, (uint16_t)(v >> 16), fc);
    if (FAULT020 && XLATE) opDone_ = 2;
    if (secondWord<FAST>(a + 2, fc, true)) return bus_->write16(a + 2, (uint16_t)v, fc);
    writeLoop<2, FAST, XLATE>(a + 2, v, fc, 0);
}

// width: what the Bus has said for the first cycle, which is not in a fast page; 0: not asked. On the 68030 each bus
// cycle is translated (src/m68030_mmu.inc): a cycle stays inside its long word, so inside one page, while the operand
// may not. When the first translated cycle covers the whole operand on the Bus, use its constant size S
// directly. There is no partial transfer to record for a later fault.
template <int MODEL>
template <int S, bool FAST, bool XLATE>
uint32_t Core<MODEL>::readLoop(uint32_t addr, int fc, int width) {
    // The tables are asked for each cycle. Looked at before the first one: a Bus callback in its table search can clear TC.E
    const bool tables = MODEL == 3 && (tc_ & TC_E);
    uint32_t v = 0;
    for (int left = S; left > 0;) {
        uint32_t a = addr & busMask();
        if (MODEL == 3 && XLATE) a = translate(a, fc, false, busLocked_);
        CycleClass c;
        const uint8_t* p = cyclePage(a, fc, false, c);
        if (!FAST || width) p = nullptr;
        if (S == 4 && left == 4 && !tables && p && twoWords(c, a)) {
            chargeCycle(c, 2, false);
            chargeCycle(c, 2, false);
            p += a & 0xffff;
            return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
        }
        if (S == 4 && left == 4 && !tables && !p && twoWords(c, a)) return readWords<FAST, XLATE>(a, fc, c.waits);
        if (S == 2 && left == 2 && !p && c.width == 16 && !(a & 1)) { // the whole operand
            chargeCycle(c, 2, false);
            return bus_->read16(a, fc);
        }
        int n = cycleBytes(a, fc, p != nullptr, width ? width : c.width);
        width = 0;
        if (n > left) n = left;
        chargeCycle(c, n, false);
        if (MODEL == 3 && XLATE && !p && n == S) return busReadCycle(a, S, fc);
        uint32_t part;
        if (p) {
            p += a & 0xffff; // a cycle stays inside its long word, so inside the page
            part = p[0];
            for (int i = 1; i < n; i++) part = (part << 8) | p[i];
        } else {
            part = busReadCycle(a, n, fc);
        }
        v = n == 4 ? part : (v << (8 * n)) | part; // n = 4 only for a whole long, when v is still 0
        // For a bus error on the operand's next cycle (src/m68020_fault.inc), so not after its last one: where this is
        // a part of an operand, plainRead() counts that. Not a table search's
        if (FAULT020 && XLATE && left > n) {
            opPart_ = opDone_ ? (opPart_ << (8 * n)) | part : part;
            opDone_ = (uint8_t)(opDone_ + n);
        }
        addr += (uint32_t)n;
        left -= n;
    }
    return v;
}

template <int MODEL>
template <int S, bool FAST, bool XLATE, bool DATA>
void Core<MODEL>::writeCycles(uint32_t addr, uint32_t v, int fc) {
    if (MODEL >= 4) return writeCycles040<S, FAST>(addr, v, fc); // src/m68040_fault.inc
    if (MODEL == 3 && XLATE && DATA && dataCacheOn()) {
        dcWriteOne<S, FAST>(addr, v, fc);
        return;
    }
    int width = 0;
    const bool one = S == 1 || (int)(addr & 3) + S <= 4; // (as in readCycles())
    if (FAST && one && extMem_) {
        int waits = 0;
        unsigned cache = 0;
        if (uint8_t* p = hostCycle(addr & busMask(), S, fc, true, waits, cache)) {
            if (MODEL == 3) busCycle030(waits, true);
            else busCycle020(waits, true);
            for (int i = S - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
    }
    if (one && plainBus()) {
        const uint32_t a = addr & busMask(), page = a >> 16;
        uint8_t* p = FAST && page < (uint32_t)FAST_PAGES ? fastWrite_[(fc >> 2) & 1][page] : nullptr;
        if (!p) width = bus_->portWidth(a, fc);
        if (p || cycleBytes(a, fc, false, width ? width : 32) >= S) {
            chargeCycle(CycleClass{0, nullptr, 0, 0}, S, true);
            if (!p) return busWriteCycle(a, S, v, fc); // (it takes the low S bytes of v)
            p += a & 0xffff;
            for (int i = S - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
    }
    if (MODEL == 3 && XLATE && FAST && hostWrite_) {
        if (uint8_t* p = hostOperand<S>(addr, fc, true)) {
            for (int i = S - 1; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
    }
    writeLoop<S, FAST, XLATE>(addr, v, fc, width);
}

template <int MODEL>
template <int S, bool FAST, bool XLATE>
void Core<MODEL>::writeLoop(uint32_t addr, uint32_t v, int fc, int width) {
    const bool tables = MODEL == 3 && (tc_ & TC_E); // (as in readLoop())
    for (int left = S; left > 0;) {
        uint32_t a = addr & busMask();
        if (MODEL == 3 && XLATE) a = translate(a, fc, true, busLocked_);
        CycleClass c;
        uint8_t* p = cyclePage(a, fc, true, c);
        if (!FAST || width) p = nullptr;
        if (S == 4 && left == 4 && !tables && p && twoWords(c, a)) {
            chargeCycle(c, 2, true);
            chargeCycle(c, 2, true);
            p += a & 0xffff;
            for (int i = 3; i >= 0; i--, v >>= 8) p[i] = (uint8_t)v;
            return;
        }
        if (S == 4 && left == 4 && !tables && !p && twoWords(c, a)) return writeWords<FAST, XLATE>(a, v, fc, c.waits);
        if (S == 2 && left == 2 && !p && c.width == 16 && !(a & 1)) { // (as in readLoop())
            chargeCycle(c, 2, true);
            return bus_->write16(a, (uint16_t)v, fc);
        }
        int n = cycleBytes(a, fc, p != nullptr, width ? width : c.width);
        width = 0;
        if (n > left) n = left;
        chargeCycle(c, n, true);
        if (MODEL == 3 && XLATE && !p && n == S) return busWriteCycle(a, S, v, fc);
        uint32_t part = v >> (8 * (left - n));
        if (n < 4) part &= (1u << (8 * n)) - 1;
        if (p) {
            p += a & 0xffff;
            for (int i = n - 1; i >= 0; i--, part >>= 8) p[i] = (uint8_t)part;
        } else {
            busWriteCycle(a, n, part, fc);
        }
        if (FAULT020 && XLATE && left > n) opDone_ = (uint8_t)(opDone_ + n); // (as in readLoop())
        addr += (uint32_t)n;
        left -= n;
    }
}

// The wait states of the class of TAS's byte (the fast pages do not matter: TAS always calls the Bus)
template <int MODEL> void Core<MODEL>::tasWaits(uint32_t addr, bool write) {
    CycleClass c;
    cyclePage(addr & busMask(), fcData(), write, c);
    if (MODEL == 3) return cycle030(c, 1, write); // src/m68030_timing.inc
    busCycle020(c.waits ? c.waits[write ? 3 : 0] : 0, write);
}

} // namespace detail
} // namespace m68k
