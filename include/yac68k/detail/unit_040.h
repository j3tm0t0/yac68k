// yac68k: what the on-chip units of the MC68040 and the MC68060 have in common (internal): the address translation
// caches, the caches, and the operand and the instruction in progress. M68040Unit (yac68k/m68040.h) and M68060Unit
// (yac68k/m68060.h) derive from it; the code that uses it is in src/m68040_mmu.inc, src/m68040_cache.inc and
// src/m68040_fault.inc.
//
// Internal, as everything in yac68k/detail: it may change in any version.
#pragma once
#include <stdint.h>

namespace m68k {
namespace detail {

struct Unit040 {
    // The address translation caches (UM40 3-28, 3-29, UM60 4-24 to 4-27; src/m68040_mmu.inc), data and instructions:
    // 16 sets of 4 entries. atcTag_: logical address, FC2 in bit 1, V in bit 0. atcData_: as the MMUSR after PTEST: the
    // page's address and status bits, W of all levels, R in bit 0; without R (68040 only) only W, or B after a bus
    // error
    uint32_t atcTag_[2][64] = {}, atcData_[2][64] = {};
    // The fast path (src/m68040_mmu.inc): what is known of the entries of both ATCs. known_: the bits below, and
    // the bus class of the page in bits 7-4; host_: the host memory of its page, if it is a fast page; way_: for
    // each set the way that was found last. Dropped by CpuCore::forgetXlat(), and for one entry when a new one
    // takes its place
    enum : uint8_t { KNOWN_READ = 1, KNOWN_WRITE = 2, HOST_READ = 4, HOST_WRITE = 8 };
    uint8_t* host_[2][64] = {};
    uint8_t known_[2][64] = {}, way_[2][16] = {};
    // For src/m68060_blocks.inc: how often a line of the instruction cache, and a translation
    // have changed what was there
    uint32_t codeGen_ = 1, atcGen_ = 1;
    uint32_t atcCode_ = 1; // as atcGen_, if only translations of instruction fetches have changed
    // Lines of the data cache that the blocks have found: by bits 11-4 of the address, for reads and then for writes; then
    // in steps how often this has changed there.
    // dropNear(): line i has another tag, or is dirty and was not, or the reverse
    struct Near {
        uint32_t key, steps;
        uint32_t* line;
    };
    enum { NEARS = 256 }; // a multiple of 128, the sets of the 68060
    Near* near_ = nullptr;
    uint32_t nearStep_ = 64; // a set has the lines of each so many times 16 bytes: 128, in half of the cache 64
    // No address belongs to the key that is put there: its bits 11-4 are of another place
    void dropNear(int i) {
        if (!near_) return;
        for (uint32_t n = (uint32_t)(i >> 2) & (nearStep_ - 1); n < NEARS; n += nearStep_)
            near_[n].key = near_[NEARS + n].key = (n ^ 1) << 4, near_[2 * NEARS + n].steps++;
    }
    // Lines of the instruction cache that have changed since the blocks looked (then codeGen_ has too)
    // codeStales_ of them; more than STALE: too many to name
    enum { STALE = 8 };
    uint16_t codeStale_[STALE] = {}, codeStales_ = 0;
    void dropCode(int i) {
        codeGen_++;
        if (codeStales_ < STALE) codeStale_[codeStales_] = (uint16_t)i;
        if (codeStales_ <= STALE) codeStales_++;
    }
    // The same for the pages whose translation for data has changed, by the tag of their entry, without atcGen_
    uint32_t dataStale_[STALE] = {};
    uint16_t dataStales_ = 0;
    // An entry with this tag is replaced or changed
    void dropPage(int unit, uint32_t tag) {
        if (unit) {
            atcCode_++;
            return;
        }
        if (dataStales_ < STALE) dataStale_[dataStales_] = tag;
        if (dataStales_ <= STALE) dataStales_++;
    }
    bool anyHost_ = false; // HOST_READ was set for an entry: without fast pages no access looks for one
    uint8_t atcCounter_[2] = {}; // of the ATCs
    void forgetXlat() {
        atcGen_++;
        for (int i = 0; i < 64; i++) known_[0][i] = known_[1][i] = 0;
        anyHost_ = false;
    }
    void flushAtcs() {
        atcGen_++;
        for (int i = 0; i < 64; i++) atcTag_[0][i] = atcTag_[1][i] = 0;
    }
    uint32_t physical_[2] = {}; // of the operand in progress, on its first and second page
    uint8_t firstPart_ = 0;     // its bytes on the first one
    uint8_t mode_[2] = {};      // the cache modes of the two pages: CM (UM40 4-6, UM60 4-5), or
    enum : uint8_t { WRITE_THROUGH = 0, COPYBACK = 1, NONCACHABLE = 2, BYPASS = 4 }; // past the caches: MOVES
    // Access errors (src/m68040_fault.inc). Used only within one step
    // ONLY_CHECKED: no write yet. PUSH: a line that leaves the data cache; its data is in failedPush_. LINE: of
    // MOVE16; the data of a write is there too. FILL (68060): the line for the operand, also one that is written, could
    // not be read
    enum : uint8_t { ATC_FAULT = 1, SECOND_PAGE = 2, ONLY_CHECKED = 4, LOCKED = 8, PUSH = 16, LINE = 32, FILL = 64 };
    struct Access { // an operand, for the access error frame
        uint32_t addr, value;
        uint8_t size, fc; // size in bytes
        bool write;
        uint8_t why; // 0: bus error of the access itself
    };
    Access access_ = {};     // the one in progress
    uint32_t cycleAddr_ = 0; // the last bus cycle of a write; 68060: of any operand
    uint16_t undoSr_ = 0;    // what an exception has changed (CpuCore::undo040_ says whether it is in use)
    uint32_t undoSp_[3] = {}, undoPc_ = 0;
    uint32_t fieldAddr_ = 0; // of a bit field of 5 bytes, on the 68060 also of a double precision operand
};

// The same with the two caches, data and instructions, of SETS sets of 4 lines of 4 long words (UM40 4-2 to 4-4, UM60
// 5-1 to 5-4; src/m68040_cache.inc)
template <int SETS> struct CacheUnit040 : Unit040 {
    static constexpr int LINES = 4 * SETS;
    // cacheTag_: physical address bits 31-10, D3 to D0 in bits 4-1, V in bit 0. The 68060 has one D bit: there all four
    // are set or clear
    enum : uint32_t { LINE_TAG = 0xfffffc00u, LINE_DIRTY = 0x1e, LINE_D0 = 2, LINE_VALID = 1 };
    // The push buffer: what tryPush040() writes, 16 bytes or one long word, if pushDirty_. push_: the whole line
    // failedPush_: the line of a push that failed, until the frame is written; a table search may push another before
    uint32_t push_[4] = {}, failedPush_[4] = {}, pushAddr_ = 0;
    uint8_t pushSize_ = 0;
    bool pushDirty_ = false;
    void* snoopAbort_ = nullptr; // while a snoop function writes a line: the jmp_buf for a bus error in it
    uint8_t fillCount_ = 0; // of the last line fill: the long words that could be read, in fill_
    uint8_t cacheCounter_[2] = {};
    uint32_t fill_[4] = {};
    uint32_t cacheTag_[2][4 * SETS] = {};
    uint32_t cacheData_[2][4 * SETS][4]; // read only where a tag is valid, so not initialized
    void clearCaches() {
        for (int i = 0; i < 4 * SETS; i++) dropCode(i);
        for (int i = 0; i < 128; i++) dropNear(4 * i);
        for (int i = 0; i < 4 * SETS; i++) cacheTag_[0][i] = cacheTag_[1][i] = 0;
        cacheCounter_[0] = cacheCounter_[1] = 0;
    }
};

} // namespace detail
} // namespace m68k
