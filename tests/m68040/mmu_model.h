// A reference model of the MMU of the MC68040 and the MC68060, for tests. It has no code of the core and is not a part
// of the library.
//
// Written from section 3 of the M68040 User's Manual, Rev. 1 (UM), and the pages of PTEST and PFLUSH in the
// Programmer's Reference Manual (PRM). It is made to be compared with the figures of the manual, not to be fast. The
// flowcharts are UM Figures 3-9, 3-10 and 3-22.
// For the MC68060: section 4 of the M68060 User's Manual (060UM), with Figure 8-6 and the page of PLPA (D-23).
// 060UM Figures 4-8 and 4-9 are those of the 68040 but for the failed searches.
//
// It gives for an access: the physical address, the cache mode and the user attributes, or the reason of the access
// error; the accesses of the table search in their order; and for PTEST the MMUSR with the bits that the manual
// defines.
//
// Where the manual is open or contradicts itself, Options has a member with the choice. Choices without a member:
// - The order of the reasons in Fault, if there are two. The manual has only an access error
// - An entry of a failed search has G = 0, also if the search failed at the update of a page descriptor with G = 1
// - U and M are set in a page descriptor with U = 0 and M = 1 as Table 3-1 has it, although software must not have such
//   descriptors (UM 3-12)
//
// Choices for the 68060 without a member:
// - Table 4-1 and the text on 4-22 count for page descriptors, not Figure 4-9, which is still that of the 68040: a
//   write to a write-protected page changes no page descriptor, and one with U = 0 and M = 1 gets U by a write without
//   LOCK
// - U of a table descriptor is set by a write after the read of the next level (Figure 4-9). The text on 4-19 has a
//   locked read-modify-write for "any access"
// - The address in a pointer descriptor has the bits 31-8 or 31-7 (4-9). Figure 4-10 has 31-9
// - No entry after a protection fault in a search (4-22, 4-26). 8-26 says that the ATC "has been updated". An entry
//   that was there before, for reads, stays
// - The half size is half of the sets: the index loses its highest bit. The manual has only "32 entries"
// - NAD also counts for PLPA
// - S comes before W if a page descriptor has both and a user writes: SP in the FSLW, and not WP. The manual says only
//   that they are mutually exclusive (8-26)
//
// The descriptors must not change during a search, other than by the search itself. Not modelled:
// - The data cache, which a table search of the 68040 looks into (UM 3-21). The list has the accesses as if it were
//   off. That of the 68060 does not (060UM 4-9)
// - MDIS, clocks, and which bus cycles LOCK covers beyond WalkAccess::locked.
//
// Do not compare, as the manual does not define it:
// - What an ATC does with entries that were made with the other page size (UM 3-29 advises to flush them)
// - The contents of a set of an ATC after an entry was replaced in it: see Mmu::replaced()
// - The MMUSR and the ATCs after PTEST with TC.E = 0 (UM 3-4)
// - The ATCs after a change of FOTC or FITC without PFLUSHA
// - PLPA with DFC = 0, 3, 4 or 7. Here it changes nothing, as MOVES does not translate then
// - PTEST and PFLUSH with DFC = 0, 3, 4 or 7 (PRM 6-35, 6-70). Here they do nothing, and PTEST defines no bit
#pragma once

#include <stdint.h>

#include <vector>

namespace mmu040 {

enum Model { k68040, k68060 };

struct Options {
    // A user access to a page with S = 1 sets U in the page descriptor. UM 3-21: "the U-bit in each encountered
    // descriptor is checked and set"; 060UM 4-19: "for any access". Figure 3-10 and Table 3-1 have no test of S at all.
    // That such an access does not set M is clear from the text (UM 3-14 and 3-21, 060UM 4-13 and 4-19). A write of the
    // 68060 to a page that also has W = 1 does not set U either (Table 4-1)
    bool usedInViolatingPage = true;
    // The write of U in a table descriptor, which comes after the read of the next descriptor, also happens if that
    // read ends with a bus error. In Figure 3-10 the write is before the check of the terminations
    bool scheduledWriteAfterBusError = true;
    // PTEST flushes the entry of the address also if a TTR matches, so that there is no search and no new entry. PRM
    // 6-70 has "will be flushed by PTEST" without an exception
    bool ptestFlushesIfTransparent = true;
    // 68060: a search for a write ends at the first table descriptor with W = 1: "the table search will terminate
    // immediately", and U of that descriptor is not updated (060UM 4-22). Otherwise it goes on to the page descriptor,
    // as Figures 4-8 and 4-9 have it, sets U in the tables, and may end with another fault
    bool stopAtWriteProtect = true;
};

// The physical memory with the translation tables. All accesses are long words. false: transfer error (TEA)
class Memory {
public:
    virtual ~Memory() {}
    virtual bool read(uint32_t address, uint32_t& value) = 0;
    virtual bool write(uint32_t address, uint32_t value) = 0;
};

// An access of a table search: 4 bytes at a physical address. The transfer modifier is 3 for the data MMU and 4 for the
// instruction MMU (UM Table 5-3). Reads that end with a bus error are in the list, with the value 0.
//
// locked: a part of a read-modify-write access. It repeats the read of the descriptor (UM 3-21), so a page descriptor
// whose U is set that way is in the list three times: read, locked read, locked write.
struct WalkAccess {
    uint32_t address;
    bool write, locked;
    uint32_t value;
    bool operator==(const WalkAccess& o) const {
        return address == o.address && write == o.write && locked == o.locked && value == o.value;
    }
};
typedef std::vector<WalkAccess> Walk;

// kReadModifyWrite: each access of TAS, CAS and CAS2, the reads as well. It is the same as a write (UM 3-14)
enum Kind { kRead, kWrite, kReadModifyWrite };

// Bits of descriptors (UM Figures 3-11 and 3-12). W, U: all. The others: page descriptors
const uint32_t kW = 1 << 2, kU = 1 << 3, kM = 1 << 4, kCm = 3 << 5, kS = 1 << 7, kU0 = 1 << 8, kU1 = 1 << 9;
const uint32_t kG = 1 << 10;
// Types: UDT of a table descriptor is resident if bit 1 is set (UM 3-15), PDT of a page descriptor if bit 0 is set
// (UM 3-14)
const uint32_t kTable = 2, kPage = 1, kIndirect = 2;

// Bits of the MMUSR that are not those of a page descriptor (UM Figure 3-6). Bit 3 is zero
const uint32_t kStatusB = 1 << 11, kStatusT = 1 << 1, kStatusR = 1 << 0;

const uint32_t kTcE = 0x8000, kTcP = 0x4000; // UM Figure 3-4
const uint32_t kTtE = 0x8000;                // UM Figure 3-5
// 68060 only (060UM Figure 4-4). DCO, DUO, DWO, DCI and DUI are in Mmu::defaults()
const uint32_t kTcNad = 0x2000, kTcNai = 0x1000, kTcFotc = 0x0800, kTcFitc = 0x0400, kTcDwo = 0x0020;

// The bits of the FSLW that the MMU decides (060UM Figure 8-6)
const uint32_t kPta = 1 << 12, kPtb = 1 << 11, kIl = 1 << 10, kPf = 1 << 9, kSp = 1 << 8, kWp = 1 << 7;
const uint32_t kTwe = 1 << 6, kTtr = 1 << 3;

// All of these set ATC in the SSW (UM 8-26)
enum Fault {
    kNone,
    kNotResident,          // an invalid descriptor, or a bus error in the table search
    kSupervisorOnly,       // user access and S = 1
    kWriteProtected,       // W in a descriptor
    kTransparentProtected, // W in a TTR
    kDefaultProtected,     // 68060: DWO in TC
};

struct Result {
    Fault fault = kNone;   // if not kNone, the access has no bus cycle of its own
    uint32_t physical = 0; // if no fault
    int cacheMode = 0;     // CM (UM 3-6)
    int userAttributes = 0; // U1 and U0, for UPA1 and UPA0
    bool transparent = false; // through a TTR
    bool alternate = false; // MOVES to an alternate address space. The manual gives no cache mode then
    int fc = 0;            // the function code of the access, which is not that of SFC or DFC for 2 and 6
    uint32_t fslw = 0;     // 68060, with a fault: the bits from kPta to kTtr
    Walk walk;
};

struct TestResult {
    uint32_t status = 0;  // MMUSR
    uint32_t defined = 0; // the bits of it that the manual defines in this case
    Walk walk;
};

struct Entry { // of an ATC (UM Figure 3-21)
    bool valid = false;
    bool global = false, supervisor = false; // G and FC2 of the tag
    uint32_t logical = 0, physical = 0;
    // The bits U1, U0, S, CM and M are those of the page descriptor. W is that of all descriptors that were read and
    // valid. No other bit is set
    uint32_t bits = 0;
    bool resident = false;
};

class Mmu {
public:
    static const int kSets = 16, kWays = 4;
    enum { kData = 0, kInstruction = 1 }; // the two ATCs, and the pairs of TTRs
    Options options;
    Entry atc[2][kSets][kWays];
    // The way that is replaced in a full set. The manual has only "a pseudo-random replacement algorithm" with a
    // counter that is incremented for each access (UM 3-29). Which accesses count, and its start, is a choice of this
    // model
    int counter[2] = {0, 0};

    explicit Mmu(Memory& memory, Model model = k68040) : memory_(memory), model_(model) {}

    // ---- Registers, as MOVEC writes them. None of them flushes an ATC (UM 3-34)

    void setTc(uint32_t value) { tc_ = value & (model_ == k68060 ? 0xfffe : kTcE | kTcP); }
    void setUrp(uint32_t value) { urp_ = value & 0xfffffe00; }
    void setSrp(uint32_t value) { srp_ = value & 0xfffffe00; }
    void setTt(int which, int index, uint32_t value) { tt_[which][index] = value & 0xffffe364; }
    uint32_t tc() const { return tc_; }
    uint32_t urp() const { return urp_; }
    uint32_t srp() const { return srp_; }
    uint32_t tt(int which, int index) const { return tt_[which][index]; }

    // The ATCs stay as they are (UM 3-31, 060UM 4-28), and P of the 68040. The 68060 clears all of TC (060UM 4-4)
    void reset() {
        tc_ &= model_ == k68060 ? 0 : ~kTcE;
        for (auto& pair : tt_) {
            for (uint32_t& tt : pair) tt &= ~kTtE;
        }
    }

    // ---- Accesses

    // An instruction prefetch (fc = 2 or 6) or a data access (1 or 5), PC relative operands included (UM 3-30)
    Result access(uint32_t logical, int fc, Kind kind) { // UM Figure 3-22
        Result r;
        r.fc = fc;
        const int which = unit(fc);
        const bool write = kind != kRead;
        if (const uint32_t tt = matching(which, logical, fc)) {
            r.transparent = true;
            if (write && tt & kW) {
                return fail(r, kTransparentProtected, kWp | kTtr);
            }
            return finish(r, logical, tt);
        }
        if (!(tc_ & kTcE)) { // UM 3-4, 060UM 4-4
            if (write && which == kData && tc_ & kTcDwo) return fail(r, kDefaultProtected, kWp);
            return finish(r, logical, defaults(which));
        }

        counter[which] = (counter[which] + 1) % kWays;
        if (model_ == k68060) return paged060(r, logical, fc, write);
        Entry* e = find(which, logical, fc);
        for (;;) {
            if (!e) {
                e = load(which, logical, fc, write, nullptr, r.walk);
                continue;
            }
            // Figure 3-22 leaves out S, but it has to be before the test of M: the search never sets M for such an
            // access
            if (!e->resident) {
                r.fault = kNotResident;
            } else if (e->bits & kS && !(fc & 4)) {
                r.fault = kSupervisorOnly;
            } else if (write && e->bits & kW) {
                r.fault = kWriteProtected;
            } else if (write && !(e->bits & kM)) {
                load(which, logical, fc, write, e, r.walk); // over the old entry (UM 3-27)
                continue;
            } else {
                const uint32_t offset = pageSize() - 1;
                return finish(r, e->physical | (logical & offset), e->bits);
            }
            return r;
        }
    }

    // An operand of MOVES with SFC or DFC (UM Table 3-2)
    Result moves(uint32_t logical, int fc, Kind kind) {
        if (defined(fc)) return access(logical, (fc & 4) | 1, kind);
        Result r;
        r.alternate = true;
        r.fc = fc;
        r.physical = logical;
        return r;
    }

    // ---- Instructions. fc: DFC

    // PLPAR and PLPAW of the 68060 (060UM 4-30, D-23): `physical` is the new An, if there is no fault. All of it is in
    // the data unit
    Result plpa(uint32_t logical, int fc, bool write) { return moves(logical, fc, write ? kWrite : kRead); }

    void pflusha() {
        flush([](const Entry&) { return true; });
        forget();
    }
    void pflushan() {
        flush([](const Entry& e) { return !e.global; });
    }
    // In both ATCs
    void pflush(uint32_t logical, int fc) {
        if (!defined(fc)) return;
        flush([=](const Entry& e) { return matches(e, logical, fc); });
    }
    void pflushn(uint32_t logical, int fc) {
        if (!defined(fc)) return;
        flush([=](const Entry& e) { return !e.global && matches(e, logical, fc); });
    }

    // PTESTR and PTESTW of the 68040 (PRM 6-70). The search is that of an access, so PTESTW sets M only where a write
    // would. The 68060 has no PTEST: nothing happens, and no bit is defined
    TestResult ptest(uint32_t logical, int fc, bool write) {
        TestResult r;
        if (!defined(fc) || model_ == k68060) return r;
        const int which = unit(fc);
        const bool transparent = matching(which, logical, fc) != 0;
        if (!transparent && !(tc_ & kTcE)) return r; // "PTEST results are undefined if the MMU is disabled" (UM 3-4)
        Entry* const old = find(which, logical, fc);
        if (old && (!transparent || options.ptestFlushesIfTransparent)) old->valid = false;
        if (transparent) {
            r.status = kStatusT | kStatusR;
            r.defined = tc_ & kTcE ? ~0u : 0;
            return r;
        }
        bool busError = false;
        const Entry& e = *load(which, logical, fc, write, nullptr, r.walk, &busError);
        r.defined = ~0u;
        if (busError) {
            r.status = kStatusB;
        } else if (!e.resident) {
            // W is that of "any of the descriptors encountered" (UM 3-7), but nothing of the invalid one counts (UM
            // 3-14). There is no page descriptor, and the manual does not say what the bits from there are
            r.status = e.bits & kW;
            r.defined = kStatusB | kU | kW | kStatusT | kStatusR;
        } else {
            r.status = e.physical | (e.global ? kG : 0) | e.bits | kStatusR;
            if (tc_ & kTcP) r.defined &= ~0x1000u; // UM 3-6
        }
        return r;
    }

    // ---- For comparisons

    // An entry was replaced in the set of this address since the last PFLUSHA. Which one it was is not defined, so
    // another implementation can miss where this one hits
    bool replaced(uint32_t logical, int fc) const { return replaced_[unit(fc)][set(unit(fc), logical)]; }
    const Entry* lookup(uint32_t logical, int fc) const { return const_cast<Mmu*>(this)->find(unit(fc), logical, fc); }

    static bool defined(int fc) { return (fc & 3) == 1 || (fc & 3) == 2; }

private:
    static int unit(int fc) { return (fc & 3) == 2 ? kInstruction : kData; }
    uint32_t pageSize() const { return tc_ & kTcP ? 0x2000 : 0x1000; }
    int set(int which, uint32_t logical) const { // UM 3-28
        const bool half = (tc_ & (which == kData ? kTcFotc : kTcFitc)) != 0;
        return (int)(logical / pageSize() % (half ? kSets / 2 : kSets));
    }

    // The default TTR of the 68060, as finish() takes it. 0 on the 68040
    uint32_t defaults(int which) const {
        const uint32_t mode = tc_ >> (which == kData ? 8 : 3) & 3, attributes = tc_ >> (which == kData ? 6 : 1) & 3;
        return mode << 5 | attributes << 8;
    }

    Result& fail(Result& r, Fault fault, uint32_t fslw) const {
        r.fault = fault;
        if (model_ == k68060) r.fslw = fslw;
        return r;
    }

    Result& finish(Result& r, uint32_t physical, uint32_t bits) const {
        r.physical = physical;
        r.cacheMode = (int)(bits >> 5 & 3);
        r.userAttributes = (int)(bits >> 8 & 3);
        return r;
    }

    // The TTR for the address, or 0. If both match, the first one counts (UM 3-30)
    uint32_t matching(int which, uint32_t logical, int fc) const { // UM 3-5
        for (uint32_t tt : tt_[which]) {
            const uint32_t s = tt >> 13 & 3;
            if (!(tt & kTtE) || (((tt ^ logical) >> 24) & ~(tt >> 16) & 0xff)) continue;
            if (s >= 2 || s == (fc & 4 ? 1u : 0u)) return tt;
        }
        return 0;
    }

    bool matches(const Entry& e, uint32_t logical, int fc) const {
        return e.supervisor == ((fc & 4) != 0) && !((e.logical ^ logical) & ~(pageSize() - 1));
    }
    Entry* find(int which, uint32_t logical, int fc) {
        for (Entry& e : atc[which][set(which, logical)]) {
            if (e.valid && matches(e, logical, fc)) return &e;
        }
        return nullptr;
    }
    template <class F> void flush(F selected) {
        for (auto& cache : atc) {
            for (auto& ways : cache) {
                for (Entry& e : ways) {
                    if (selected(e)) e.valid = false;
                }
            }
        }
    }
    void forget() {
        for (auto& cache : replaced_) {
            for (bool& r : cache) r = false;
        }
    }

    struct Search {
        // kSupervisor, kProtected: 68060 only. On the 68040 such a search makes an entry
        enum End {
            kInvalidRoot,
            kInvalidPointer,
            kInvalidPage,
            kSecondIndirect,
            kBusError,
            kSupervisor,
            kProtected,
            kResident
        } end;
        uint32_t page;       // the page descriptor
        bool writeProtected; // WP: W of all descriptors
    };

    // An entry that is not valid comes first (UM 3-29)
    Entry* victim(int which, uint32_t logical) {
        Entry* const ways = atc[which][set(which, logical)];
        for (int i = 0; i < kWays; i++) {
            if (!ways[i].valid) return &ways[i];
        }
        replaced_[which][set(which, logical)] = true;
        return &ways[counter[which] % kWays];
    }

    // The bottom of UM Figure 3-9. e: the entry to write over, or nullptr
    Entry* load(int which, uint32_t logical, int fc, bool write, Entry* e, Walk& walk, bool* busError = nullptr) {
        const Search s = search(logical, fc, write, walk);
        if (busError) *busError = s.end == Search::kBusError;
        if (!e) e = victim(which, logical);
        *e = entry(logical, fc, s);
        return e;
    }

    Entry entry(uint32_t logical, int fc, const Search& s) const {
        Entry e;
        e.valid = true;
        e.supervisor = (fc & 4) != 0;
        e.logical = logical & ~(pageSize() - 1);
        if (s.writeProtected) e.bits = kW;
        if (s.end != Search::kResident) return e; // nothing of an invalid descriptor counts (UM 3-14), so G = 0
        e.resident = true;
        e.global = (s.page & kG) != 0;
        e.physical = s.page & ~(pageSize() - 1);
        e.bits |= s.page & (kU1 | kU0 | kS | kCm | kM);
        return e;
    }

    // The bottom of 060UM Figure 4-21. A search that fails changes no entry (060UM 4-26)
    Result& paged060(Result& r, uint32_t logical, int fc, bool write) {
        const int which = unit(fc);
        Entry* const old = find(which, logical, fc);
        Entry e;
        if (old) {
            e = *old;
            if (e.bits & kS && !(fc & 4)) return fail(r, kSupervisorOnly, kSp);
            if (write && e.bits & kW) return fail(r, kWriteProtected, kWp);
        }
        if (!old || (write && !(e.bits & kM))) {
            const Search s = search(logical, fc, write, r.walk);
            switch (s.end) {
            case Search::kInvalidRoot: return fail(r, kNotResident, kPta);
            case Search::kInvalidPointer: return fail(r, kNotResident, kPtb);
            case Search::kSecondIndirect: return fail(r, kNotResident, kIl);
            case Search::kInvalidPage: return fail(r, kNotResident, kPf);
            case Search::kBusError: return fail(r, kNotResident, kTwe);
            case Search::kSupervisor: return fail(r, kSupervisorOnly, kSp);
            case Search::kProtected: return fail(r, kWriteProtected, kWp);
            case Search::kResident: break;
            }
            e = entry(logical, fc, s);
            // With NAD, a write still updates the entry that is there (060UM 4-4)
            if (old) {
                *old = e;
            } else if (!(tc_ & (which == kData ? kTcNad : kTcNai))) {
                *victim(which, logical) = e;
            }
        }
        return finish(r, e.physical | (logical & (pageSize() - 1)), e.bits);
    }

    Search search(uint32_t logical, int fc, bool write, Walk& walk) { // UM Figures 3-9 and 3-10
        const bool large = (tc_ & kTcP) != 0, is060 = model_ == k68060;
        const uint32_t index[3] = {logical >> 25, logical >> 18 & 0x7f,
                                   large ? logical >> 13 & 0x1f : logical >> 12 & 0x3f};
        const uint32_t addressMask[2] = {0xfffffe00, large ? 0xffffff80 : 0xffffff00};
        Search s = {Search::kBusError, 0, false};
        uint32_t table = fc & 4 ? srp_ : urp_, at = 0, d = 0;
        uint32_t scheduledAt = 0, scheduled = 0; // the write of U for the previous descriptor. scheduled = 0: none

        for (int level = 0; level < 3; level++) {
            at = table | index[level] << 2;
            bool ok = read(at, d, false, walk);
            if (scheduled && (ok || options.scheduledWriteAfterBusError)) {
                if (!this->write(scheduledAt, scheduled, false, walk)) ok = false;
            }
            scheduled = 0;
            if (!ok) return s;
            if (level == 2) break;
            if (!(d & kTable)) {
                s.end = level ? Search::kInvalidPointer : Search::kInvalidRoot;
                return s;
            }
            if (d & kW) {
                s.writeProtected = true;
                if (is060 && write && options.stopAtWriteProtect) {
                    s.end = Search::kProtected;
                    return s;
                }
            }
            if (!(d & kU)) {
                scheduledAt = at;
                scheduled = d | kU;
            }
            table = d & addressMask[level];
        }
        if ((d & 3) == kIndirect) { // it has no bits but the address and PDT
            at = d & ~3u;
            if (!read(at, d, false, walk)) return s;
        }
        if (!(d & kPage)) { // also a second indirect one (UM 3-17)
            s.end = d & 3 ? Search::kSecondIndirect : Search::kInvalidPage;
            return s;
        }
        if (d & kW) s.writeProtected = true;

        const bool violation = d & kS && !(fc & 4);
        if (is060 && write && s.writeProtected) {
            s.end = violation ? Search::kSupervisor : Search::kProtected;
            return s;
        }
        const bool locked = !is060 || !write || violation; // 060UM Table 4-1, "Write to Set U"
        if (write && !s.writeProtected && !violation && !(d & kM)) {
            d |= kU | kM;
            if (!this->write(at, d, false, walk)) return s;
        } else if (!(d & kU) && (!violation || options.usedInViolatingPage)) {
            if (locked && !read(at, d, true, walk)) return s;
            d |= kU;
            if (!this->write(at, d, locked, walk)) return s;
        }
        s.page = d;
        s.end = is060 && violation ? Search::kSupervisor : Search::kResident;
        return s;
    }

    bool read(uint32_t at, uint32_t& value, bool locked, Walk& walk) {
        const bool ok = memory_.read(at, value);
        if (!ok) value = 0;
        walk.push_back(WalkAccess{at, false, locked, value});
        return ok;
    }
    bool write(uint32_t at, uint32_t value, bool locked, Walk& walk) {
        walk.push_back(WalkAccess{at, true, locked, value});
        return memory_.write(at, value);
    }

    Memory& memory_;
    const Model model_;
    uint32_t tc_ = 0, urp_ = 0, srp_ = 0, tt_[2][2] = {{0, 0}, {0, 0}};
    bool replaced_[2][kSets] = {};
};

} // namespace mmu040
