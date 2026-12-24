// yac68k: the parts of the MC68040 that a Cpu does not contain
//
// They are large, so a Cpu does not have them: the program supplies them, only if it uses the MC68040.
// M68040Unit is here; M68040Fpu, the floating-point unit, is in yac68k/m68040_fpu.h.
//
//   #include "yac68k/m68040.h"
//   #include "yac68k/m68040_fpu.h"
//   static m68k::M68040Unit unit;
//   static m68k::M68040Fpu fpu;
//   m68k::Cpu cpu(&bus);
//   cpu.set68040(&unit, &fpu);
//   if (!cpu.setModel(m68k::Model::M68040)) ... // not in this build, or an object is missing
//   cpu.reset();
//
// M68040Fpu also needs the library yac68k::fpu_040. Each Cpu needs its own objects. They must exist as long as the Cpu
// uses them, and are state, not configuration.
// The MC68LC040 (Model::M68LC040) and MC68EC040 (Model::M68EC040) have no FPU: cpu.set68040(&unit, nullptr), without
// yac68k/m68040_fpu.h and its library.
// Nothing here allocates memory. Still in progress (README, "MC68040").
#pragma once
#include "m68k.h"

namespace m68k {

namespace detail {
template <int MODEL> class Core;
}

// The registers of the MC68040's memory management units (Cpu::getMmu040Registers(), setMmu040Registers()), in the
// layouts of the M68040 User's Manual 3.1 (Figures 3-3 to 3-6). Bits that the manual shows as 0 are 0.
// On the MC68EC040 itt0, itt1, dtt0 and dtt1 are its access control registers IACR0, IACR1, DACR0 and DACR1, in the
// same layout (Figure B-4); the others hold what is written to them and have no effect
struct Mmu040Registers {
    uint32_t tc = 0;   // translation control: E 15, P 14. A 16-bit register
    uint32_t urp = 0;  // user root pointer: bits 31-9
    uint32_t srp = 0;  // supervisor root pointer: bits 31-9
    uint32_t itt0 = 0; // transparent translation, instructions: base 31-24, mask 23-16, E 15, S 14-13, U1 9, U0 8,
    uint32_t itt1 = 0; // CM 6-5, W 2
    uint32_t dtt0 = 0; // the same for data
    uint32_t dtt1 = 0;
    uint32_t mmusr = 0; // status of PTEST: address 31-12, B 11, G 10, U1 9, U0 8, S 7, CM 6-5, M 4, W 2, T 1, R 0
};

// The memory management units and the caches of the MC68040, and what the access error needs. About 12,600
// bytes, 8,192 of them the data of the caches: on a small system better a static object than one on the stack
class M68040Unit {
public:
    M68040Unit() {}
    M68040Unit(const M68040Unit&) = delete;
    M68040Unit& operator=(const M68040Unit&) = delete;

private:
    friend class detail::CpuCore;
    template <int MODEL> friend class detail::Core;
    Mmu040Registers mmu_;
    // The TC that counts (updateTranslate040()): mmu_.tc, or 0 on the MC68EC040, whose pages have 4 KB
    uint32_t tc_ = 0;
    // The address translation caches (UM 3-28, 3-29; src/m68040_mmu.inc), data and instructions: 16 sets of 4 entries.
    // atcTag_: logical address, FC2 in bit 1, V in bit 0. atcData_: as the MMUSR after PTEST: the page's address and
    // status bits, W of all levels, R in bit 0; without R only W, or B after a bus error
    uint32_t atcTag_[2][64] = {}, atcData_[2][64] = {};
    uint8_t atcCounter_[2] = {};
    void flushAtcs() {
        for (int i = 0; i < 64; i++) atcTag_[0][i] = atcTag_[1][i] = 0;
    }
    // The fast path (src/m68040_mmu.inc): what is known of the entries of both ATCs. known_: the bits below, and the bus
    // class of the page in bits 7-4; host_: the host memory of its page, if it is a fast page; way_: for each set the
    // way that was found last. Dropped by CpuCore::forgetXlat(), and for one entry when a new one takes its place
    enum : uint8_t { KNOWN_READ = 1, KNOWN_WRITE = 2, HOST_READ = 4, HOST_WRITE = 8 };
    uint8_t* host_[2][64] = {};
    uint8_t known_[2][64] = {}, way_[2][16] = {};
    void forgetXlat() {
        for (int i = 0; i < 64; i++) known_[0][i] = known_[1][i] = 0;
    }
    uint32_t physical_[2] = {}; // of the operand in progress, on its first and second page
    uint8_t firstPart_ = 0;     // its bytes on the first one
    uint8_t mode_[2] = {};      // the cache modes of the two pages: CM (UM40 4-6), or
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
    Access writes_[3] = {};  // of the instruction: the write or push that failed; the writes after it, two of them only
                             // after a push
    uint32_t cycleAddr_ = 0; // the last bus cycle of a write
    bool writeLocked_ = false;
    uint8_t undoCcr_ = 0; // what an instruction or exception has changed (CpuCore::undo040_ says which are in use)
    uint16_t undoSr_ = 0;
    uint32_t undoA_[2] = {}, undoSp_[3] = {}, undoPc_ = 0;
    uint32_t movemEa_ = 0, fieldAddr_ = 0;
    // The caches (UM40 4-2 to 4-4; src/m68040_cache.inc), data and instructions: 64 sets of 4 lines of 4 long words.
    // cacheTag_: physical address bits 31-10, D3 to D0 in bits 4-1, V in bit 0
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
    uint32_t cacheTag_[2][256] = {};
    uint64_t busFree_ = 0, fpFree_ = 0; // the time when the bus and the FPU are idle again (src/m68040_timing.inc)
    uint32_t cacheData_[2][256][4]; // read only where a tag is valid, so not initialized
    void clearCaches() {
        for (int i = 0; i < 256; i++) cacheTag_[0][i] = cacheTag_[1][i] = 0;
        cacheCounter_[0] = cacheCounter_[1] = 0;
    }
};

} // namespace m68k
