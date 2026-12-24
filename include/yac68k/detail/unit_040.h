// yac68k: what the on-chip units of the MC68040 and the MC68060 have in common (internal): the address translation
// caches, and the operand and the instruction in progress. M68040Unit (yac68k/m68040.h) and M68060Unit
// (yac68k/m68060.h) derive from it; the code that uses it is in src/m68040_mmu.inc and src/m68040_fault.inc.
//
// Internal, as everything in yac68k/detail: it may change in any version.
#pragma once
#include <stdint.h>

namespace m68k {
namespace detail {

struct Unit040 {
    // The address translation caches (UM40 3-28, 3-29, UM60 4-24 to 4-27; src/m68040_mmu.inc), data and instructions:
    // 16 sets of 4 entries. atcTag_: logical address, FC2 in bit 1, V in bit 0. atcData_: as the MMUSR after PTEST: the
    // page's address and status bits, W of all levels, R in bit 0; without R (68040 only) only W, or B after a bus error
    uint32_t atcTag_[2][64] = {}, atcData_[2][64] = {};
    uint8_t atcCounter_[2] = {};
    void flushAtcs() {
        for (int i = 0; i < 64; i++) atcTag_[0][i] = atcTag_[1][i] = 0;
    }
    uint32_t physical_[2] = {}; // of the operand in progress, on its first and second page
    uint8_t firstPart_ = 0;     // its bytes on the first one
    uint8_t mode_[2] = {};      // the cache modes of the two pages: CM (UM40 4-6, UM60 4-5), or
    enum : uint8_t { WRITE_THROUGH = 0, COPYBACK = 1, NONCACHABLE = 2, BYPASS = 4 }; // past the caches: MOVES
    // Access errors (src/m68040_fault.inc). Used only within one step
    // ONLY_CHECKED: no write yet. PUSH: a line that leaves the data cache; its data is in failedPush_. LINE: of
    // MOVE16; the data of a write is there too
    enum : uint8_t { ATC_FAULT = 1, SECOND_PAGE = 2, ONLY_CHECKED = 4, LOCKED = 8, PUSH = 16, LINE = 32 };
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

} // namespace detail
} // namespace m68k
