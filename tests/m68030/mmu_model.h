// A reference model of the MMU of the MC68030, for tests. It has no code of the core and is not a part of the library.
//
// Written from section 9 of the MC68030 User's Manual, third edition (UM), and the pages of PTEST, PLOAD, PFLUSH and
// PMOVE in the Programmer's Reference Manual (PRM). It is made to be compared with the figures of the manual, not to be
// fast. The flowcharts are UM Figures 9-8 and 9-25 to 9-29.
//
// It gives for an access: the physical address, CIOUT, or the bus error; the accesses of the table search in their
// order; and for PTEST the MMUSR with the bits that the manual defines, and the address of the last descriptor.
//
// Where the manual is open or contradicts itself, Options has a member with the choice. Not modelled: MMUDIS, clocks,
// and the caches, which a read can hit without a translation. PLOAD and PTEST also run with E = 0 (UM 9-55), so with a
// TC that no PMOVE accepts with E = 1. The manual does not say what they do then; do not compare that.
#pragma once

#include <stdint.h>

#include <vector>

namespace mmu_model {

struct Options {
    // The limit of a root pointer with DT = 1 is checked with FCL = 1 too (UM 9-53). In Figures 9-27 and 9-28 it is not
    bool rootPageLimitWithFcl = true;
    // U is set in the descriptor whose own S bit makes the supervisor violation. It is never set in a later one:
    // "except after a supervisor violation is detected" (UM 9-21). Figure 9-29 writes U first and accrues S afterwards
    bool usedInViolatingDescriptor = true;
    // The bits that IS excludes are in the offset of an early termination page. UM 9-34 has "the logical address with
    // the bits used in the search set to zero". But UM 9-33 maps a region of 2^(PS+n) bytes with the n unused low bits,
    // and UM 9-10 has the IS bits "explicitly ignored". A root pointer with DT = 1 adds the whole address (UM 9-53)
    bool initialShiftInOffset = false;
    // N of the MMUSR counts a table whose access ends with a bus error: "the actual number of tables accessed" (UM
    // 9-60)
    bool countFailedTable = true;
};

// The physical memory with the translation tables. All accesses are long words. false: bus error
class Memory {
public:
    virtual ~Memory() {}
    virtual bool read(uint32_t address, uint32_t& value) = 0;
    virtual bool write(uint32_t address, uint32_t value) = 0;
};

// An access of a table search: always 4 bytes, physical, with the function code 5 (supervisor data). RMC is asserted
// from the first access of a search to the last (UM 9-30): one locked sequence for each list that is not empty.
// Reads that end with a bus error are in the list, with the value 0.
struct WalkAccess {
    uint32_t address;
    bool write;
    uint32_t value;
    bool operator==(const WalkAccess& o) const {
        return address == o.address && write == o.write && value == o.value;
    }
};
typedef std::vector<WalkAccess> Walk;

enum Kind { kRead, kWrite, kReadModifyWrite }; // kReadModifyWrite: each access of TAS, CAS and CAS2, the reads as well

// Descriptor types and bits (UM Figures 9-10 to 9-18)
enum { kInvalid = 0, kPage = 1, kShort = 2, kLong = 3 };
const uint32_t kWp = 1 << 2, kU = 1 << 3, kM = 1 << 4, kCi = 1 << 6, kS = 1 << 8, kLower = 1u << 31;

// Bits of the MMUSR (UM Figure 9-38)
const uint16_t kStatusB = 0x8000, kStatusL = 0x4000, kStatusS = 0x2000, kStatusW = 0x0800, kStatusI = 0x0400;
const uint16_t kStatusM = 0x0200, kStatusT = 0x0040, kStatusN = 0x0007;

// Fields of TC (UM Figure 9-36)
const uint32_t kTcE = 1u << 31, kTcSre = 1 << 25, kTcFcl = 1 << 24;

struct Result {
    uint32_t physical = 0; // if not fault
    bool fault = false;    // the access takes a bus error exception, without a bus cycle of its own
    bool cacheInhibit = false; // CIOUT
    bool transparent = false;  // through TT0 or TT1
    Walk walk;
};

struct TestResult {
    uint16_t status = 0;  // MMUSR
    uint16_t defined = 0; // the bits of it that the manual defines in this case
    // For the address register: the last descriptor that was read completely. 0 with a root pointer of DT = 1 (PRM
    // 6-64). The manual does not say what it is if there was none for another reason: then hasLast is false
    uint32_t last = 0;
    bool hasLast = true;
    Walk walk;
};

struct Entry { // of the ATC (UM 9-18 to 9-20)
    bool valid = false;
    int fc = 0;
    uint32_t logical = 0, physical = 0; // bits 31-8
    bool b = false, ci = false, wp = false, m = false;
    bool used = false; // history, see Mmu::insert()
};

class Mmu {
public:
    static const int kEntries = 22;
    Options options;
    Entry atc[kEntries];

    explicit Mmu(Memory& memory) : memory_(memory) {}

    // ---- Registers, as PMOVE writes them. flush: FD = 0. The result is whether the MMU configuration exception
    // follows

    bool setTc(uint32_t value, bool flush = true) {
        if (flush) flushAll();
        tc_ = value & 0x83ffffff;
        if (!(tc_ & kTcE) || validTc(tc_)) return false;
        tc_ &= ~kTcE; // UM 9-54
        return true;
    }
    bool setCrp(uint64_t value, bool flush = true) { return setRoot(crp_, value, flush); }
    bool setSrp(uint64_t value, bool flush = true) { return setRoot(srp_, value, flush); }
    void setTt(int index, uint32_t value, bool flush = true) { // PRM Figure 1-9
        if (flush) flushAll();
        tt_[index] = value & 0xffff8777;
    }
    uint32_t tc() const { return tc_; }
    uint64_t crp() const { return crp_; }
    uint64_t srp() const { return srp_; }
    uint32_t tt(int index) const { return tt_[index]; }

    // The ATC stays as it is (UM 9-15)
    void reset() {
        tc_ &= ~kTcE;
        for (uint32_t& tt : tt_) tt &= ~0x8000u;
    }

    // PS + IS + the TIx up to the first zero = 32, and PS from 8 (UM 9-54, 9-56, 9-62)
    static bool validTc(uint32_t tc) {
        int sum = (int)(tc >> 20 & 15) + (int)(tc >> 16 & 15);
        for (int shift = 12; shift >= 0 && (tc >> shift & 15); shift -= 4) sum += (int)(tc >> shift & 15);
        return tc >> 23 & 1 && sum == 32;
    }

    // ---- An access of the processor (UM Figure 9-8, without the caches)

    Result access(uint32_t logical, int fc, Kind kind) {
        Result r;
        r.physical = logical;
        if (fc == 7) return r;
        for (uint32_t tt : tt_) {
            if (!matches(tt, logical, fc, kind)) continue;
            r.transparent = true;
            r.cacheInhibit = r.cacheInhibit || (tt & 0x0400);
        }
        if (r.transparent || !(tc_ & kTcE)) return r;

        const bool write = kind != kRead;
        Entry* e = find(logical, fc);
        // The search for a write to a page with M = 0 replaces the entry (UM 9-19). The checks of B and WP come before
        // it (Figure 9-8). The new entry takes the old one's place (the library's choice: the manual says only that
        // the entry is replaced; it shows when the ATC is full)
        if (!e || (write && !e->b && !e->wp && !e->m)) {
            e = load(logical, fc, write, r.walk, e);
        }
        e->used = true;
        r.fault = e->b || (write && e->wp);
        r.physical = r.fault ? 0 : e->physical | (logical & (pageSize() - 1));
        r.cacheInhibit = !r.fault && e->ci;
        return r;
    }

    // ---- Instructions

    void flushAll() {
        for (Entry& e : atc) e.valid = false;
    }
    // PFLUSH FC,#mask: a bit set in the mask is a bit of the function code that is compared (PRM 6-32)
    void flush(int fc, int mask) {
        for (Entry& e : atc) {
            if (((e.fc ^ fc) & mask) == 0) e.valid = false;
        }
    }
    // PFLUSH FC,#mask,<ea>
    void flush(int fc, int mask, uint32_t logical) {
        for (Entry& e : atc) {
            if (((e.fc ^ fc) & mask) == 0 && samePage(e.logical, logical)) e.valid = false;
        }
    }

    // PLOADR and PLOADW (UM 9-64), whatever TC.E and TTx are. The old entry is flushed and the new one goes where
    // victim() says, so an invalid entry first, often the old one's place (the library's choice: UM 9-18, 9-19 leave
    // the place open)
    Walk pload(uint32_t logical, int fc, bool write) {
        flush(fc, 7, logical);
        Walk walk;
        load(logical, fc, write, walk);
        return walk;
    }

    // PTESTR and PTESTW with the level 0-7 (UM Table 9-3)
    TestResult ptest(uint32_t logical, int fc, bool write, int level) {
        TestResult r;
        if (level == 0) {
            r.hasLast = false; // no address register is allowed (PRM 6-64)
            r.defined = 0xffff;
            for (uint32_t tt : tt_) {
                if (matches(tt, logical, fc, write ? kWrite : kRead)) r.status = r.defined = kStatusT;
            }
            if (r.status) return r;
            const Entry* e = find(logical, fc);
            if (!e || e->b) {
                r.status = kStatusI | (e ? kStatusB : 0);
                r.defined = (uint16_t)~(kStatusW | kStatusM);
            } else {
                r.status = (uint16_t)((e->wp ? kStatusW : 0) | (e->m ? kStatusM : 0));
            }
            return r;
        }
        const Search s = search(logical, fc, write, false, level, r.walk);
        r.status = (uint16_t)s.tables;
        r.defined = 0xffff;
        r.last = s.last;
        r.hasLast = s.hasLast;
        if (s.busError) r.status |= kStatusB;
        if (s.limit) r.status |= kStatusL;
        if (s.invalid || s.busError || s.limit) {
            r.status |= kStatusI;
            r.defined = (uint16_t)~(kStatusS | kStatusW | kStatusM);
            return r;
        }
        if (s.supervisor && !(fc & 4)) r.status |= kStatusS;
        if (s.writeProtected) r.status |= kStatusW;
        if (s.modified) r.status |= kStatusM;
        return r;
    }

private:
    struct Descriptor {
        int type = kInvalid;
        bool isLong = false; // so it has a limit
        bool root = false;
        uint32_t status = 0;  // the first long word: L/U, LIMIT and the bits. Bits 1-0 of it are not used
        uint32_t address = 0; // the long word with the address field
    };
    struct Search {
        bool busError = false, limit = false, invalid = false;                   // the search ended with that
        bool supervisor = false, writeProtected = false;                         // of all descriptors
        bool modified = false, cacheInhibit = false;                             // of the page descriptor
        uint32_t page = 0;                                                       // physical address
        int tables = 0;                                                          // N of the MMUSR
        uint32_t last = 0;
        bool hasLast = false;
    };

    bool setRoot(uint64_t& root, uint64_t value, bool flush) { // UM Figure 9-35
        if (flush) flushAll();
        root = value & 0xffff0003fffffff0;
        return (value >> 32 & 3) == kInvalid;
    }

    static bool matches(uint32_t tt, uint32_t logical, int fc, Kind kind) { // UM 9-16, 9-57 to 9-59
        if (!(tt & 0x8000)) return false;
        const uint32_t addressMask = tt >> 16 & 0xff, fcMask = tt & 7;
        if (((tt ^ logical) >> 24) & ~addressMask) return false;
        if (((tt >> 4 & 7) ^ (uint32_t)fc) & ~fcMask) return false;
        if (tt & 0x0100) return true; // RWM
        return kind == ((tt & 0x0200) ? kRead : kWrite); // never for read-modify-write
    }

    uint32_t pageSize() const { return 1u << (tc_ >> 20 & 15); }
    bool samePage(uint32_t a, uint32_t b) const { return !((a ^ b) & ~(pageSize() - 1)); }

    Entry* find(uint32_t logical, int fc) {
        for (Entry& e : atc) {
            if (e.valid && e.fc == fc && samePage(e.logical, logical)) return &e;
        }
        return nullptr;
    }

    // An entry that is not valid is replaced first (UM 9-18). If there is none, the manual says only "a pseudo least
    // recently used algorithm" with a history bit. Choice of the library (#16): the first entry from a pointer that
    // goes round whose bit is clear; the pointer clears the bits that it passes. No test may take that for the
    // hardware's.
    Entry& victim() {
        for (Entry& e : atc) {
            if (!e.valid) return e;
        }
        for (;;) {
            Entry& e = atc[next_];
            next_ = (next_ + 1) % kEntries;
            if (!e.used) return e;
            e.used = false;
        }
    }

    Entry* load(uint32_t logical, int fc, bool write, Walk& walk, Entry* into = nullptr) {
        const Search s = search(logical, fc, write, true, 7, walk);
        Entry& e = into ? *into : victim();
        e.valid = true;
        e.fc = fc;
        e.logical = logical & ~(pageSize() - 1);
        e.physical = s.page;
        e.b = s.busError || s.limit || s.invalid || (s.supervisor && !(fc & 4)); // UM 9-19
        e.wp = s.writeProtected;
        e.ci = s.cacheInhibit;
        e.m = s.modified;
        e.used = true;
        return &e;
    }

    // UM Figure 9-28. index: of the table at the next level
    static bool outside(const Descriptor& d, uint32_t index) {
        const uint32_t limit = d.status >> 16 & 0x7fff;
        return d.isLong && (d.status & kLower ? index < limit : index > limit);
    }

    // UM Figures 9-25 and 9-29. update: U and M are written. level: the search ends after so many descriptors
    Search search(uint32_t logical, int fc, bool write, bool update, int level, Walk& walk) {
        Search s;
        // The indexes of the levels, from bit `low` up. The first one is the function code with FCL = 1
        struct Level {
            uint32_t index;
            int low;
        };
        std::vector<Level> levels;
        const bool fcl = tc_ & kTcFcl;
        const int top = 32 - (int)(tc_ >> 16 & 15); // the bits from here on are excluded by IS
        if (fcl) levels.push_back(Level{(uint32_t)fc, top});
        for (int shift = 12, low = top; shift == 12 || (shift >= 0 && (tc_ >> shift & 15)); shift -= 4) {
            const int bits = (int)(tc_ >> shift & 15);
            low -= bits;
            // low < 0 only with a TC that is not valid: PLOAD and PTEST can still be called
            levels.push_back(Level{low < 0 || low > 31 ? 0 : logical >> low & ((1u << bits) - 1), low < 0 ? 0 : low});
        }

        const uint64_t rp = tc_ & kTcSre && fc & 4 ? srp_ : crp_; // UM Table 9-2
        Descriptor d;
        d.type = (int)(rp >> 32 & 3);
        d.isLong = d.root = true;
        d.status = (uint32_t)(rp >> 32);
        d.address = (uint32_t)rp;
        s.modified = d.type == kPage && update && write; // there is no bit in memory for it

        for (size_t i = 0;; i++) { // d points to the table of levels[i], or is an early termination page
            const bool functionCode = fcl && i == 0;
            if (d.type == kPage) {
                if (d.root) s.hasLast = true; // 0 (PRM 6-64)
                // The function code has no limit. If a root pointer has one here, it is that of TIA
                const Level& unused = levels[functionCode ? 1 : i];
                if ((!functionCode || options.rootPageLimitWithFcl) && outside(d, unused.index)) {
                    s.limit = true;
                    return s;
                }
                uint32_t offset = logical;
                const int bits = i == 0 ? top : levels[i - 1].low; // not used yet, from bit 0
                if (!d.root && !options.initialShiftInOffset && bits < 32) offset &= (1u << bits) - 1;
                if (!d.root && options.initialShiftInOffset) offset = withoutIndexes(logical, top, bits);
                // The bits of the address field below the page size are not used. UM 9-53 adds the whole field, but the
                // offset in the page always comes from the logical address (UM 9-20)
                const uint32_t mask = ~(pageSize() - 1);
                s.page = (offset & mask) + (d.address & mask);
                return s;
            }
            if (d.type == kInvalid) { // a root pointer that was loaded in spite of the exception
                s.invalid = true;
                return s;
            }
            if (!functionCode && outside(d, levels[i].index)) {
                s.limit = true;
                return s;
            }
            const bool lastLevel = i + 1 == levels.size();
            const bool isLong = d.type == kLong;
            const uint32_t at = (d.address & ~15u) + levels[i].index * (isLong ? 8 : 4);
            d = Descriptor();
            if (!fetch(at, isLong, lastLevel, false, fc, write, update, s, d, walk)) return s;
            if (lastLevel && d.type != kPage) { // indirect
                if (s.tables == level) return s;
                const uint32_t target = d.address & ~3u;
                const bool targetIsLong = d.type == kLong;
                d = Descriptor();
                if (!fetch(target, targetIsLong, true, true, fc, write, update, s, d, walk)) return s;
            }
            if (lastLevel) {
                s.page = d.address & ~(pageSize() - 1);
                return s;
            }
            if (d.type != kPage && s.tables == level) return s;
        }
    }

    // The logical address without the bits from `low` to `top`
    static uint32_t withoutIndexes(uint32_t logical, int top, int low) {
        const uint32_t below = low < 32 ? (1u << low) - 1 : ~0u, above = top < 32 ? ~0u << top : 0;
        return logical & (below | above);
    }

    // Reads a descriptor and updates its history (UM Figure 9-29). false: the search is over, s says why.
    // page: a table of the last level, or the target of an indirect descriptor
    bool fetch(uint32_t at, bool isLong, bool page, bool indirectTarget, int fc, bool write, bool update, Search& s,
               Descriptor& d, Walk& walk) {
        s.tables++;
        uint32_t second = 0;
        if (!read(at, d.status, walk) || (isLong && !read(at + 4, second, walk))) {
            s.busError = true;
            if (!options.countFailedTable) s.tables--;
            return false;
        }
        s.last = at;
        s.hasLast = true;
        d.isLong = isLong;
        d.type = (int)(d.status & 3);
        d.address = isLong ? second : d.status;
        // The target of an indirect descriptor must be a page descriptor. Otherwise it is "treated as invalid" (UM
        // 9-37)
        if (d.type == kInvalid || (indirectTarget && d.type != kPage)) {
            s.invalid = true;
            return false;
        }
        // An indirect descriptor has no bits but DT: its bits 3 and 2 belong to the address or are unused (UM 9-27,
        // 9-28)
        if (page && d.type != kPage) return true;

        const bool user = !(fc & 4);
        const bool violationBefore = user && s.supervisor;
        s.supervisor = s.supervisor || (isLong && d.status & kS);
        s.writeProtected = s.writeProtected || d.status & kWp;
        const bool violation = user && s.supervisor;
        uint32_t status = d.status;
        if (!(options.usedInViolatingDescriptor ? violationBefore : violation)) status |= kU;
        if (d.type == kPage && write && !s.writeProtected && !violation) status |= kM; // UM 9-22, 9-32
        if (update && status != d.status) {
            d.status = status;
            walk.push_back(WalkAccess{at, true, status});
            if (!memory_.write(at, status)) {
                s.busError = true;
                return false;
            }
        }
        if (d.type == kPage) {
            s.modified = d.status & kM;
            s.cacheInhibit = d.status & kCi;
        }
        return true;
    }

    bool read(uint32_t at, uint32_t& value, Walk& walk) {
        const bool ok = memory_.read(at, value);
        if (!ok) value = 0;
        walk.push_back(WalkAccess{at, false, value});
        return ok;
    }

    Memory& memory_;
    uint32_t tc_ = 0, tt_[2] = {0, 0};
    uint64_t crp_ = 0, srp_ = 0;
    int next_ = 0;
};

} // namespace mmu_model
