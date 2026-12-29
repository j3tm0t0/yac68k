// yac68k: the parts of the MC68060 that a Cpu does not contain
//
// As for the MC68040 (yac68k/m68040.h), the program supplies them, only if it uses the MC68060. M68060Unit is here;
// M68060Fpu, the floating-point unit, is in yac68k/m68060_fpu.h.
//
//   #include "yac68k/m68060.h"
//   #include "yac68k/m68060_fpu.h"
//   static m68k::M68060Unit unit;
//   static m68k::M68060Fpu fpu;
//   m68k::Cpu cpu(&bus);
//   cpu.set68060(&unit, &fpu);
//   if (!cpu.setModel(m68k::Model::M68060)) ... // not in this build, or an object is missing
//   cpu.reset();
//
// The MC68LC060 (Model::M68LC060) and MC68EC060 (Model::M68EC060) have no FPU: cpu.set68060(&unit, nullptr), without
// yac68k/m68060_fpu.h and its library.
// Each Cpu needs its own objects. They must exist as long as the Cpu uses them, and are state, not configuration.
// Nothing here allocates memory (README, "MC68060").
#pragma once
#include "detail/unit_040.h"
#include "m68k.h"

namespace m68k {

namespace detail {
template <int MODEL> class Core;

// What the 68060's timing keeps between the bus cycles of a unit and from one unit to the next
// (src/m68060_timing.inc)
struct Timing060 {
    enum : uint8_t { NONE, LINE_FIRST, LINE_REST, PUSH, BUFFERED, PRECISE }; // kind: the bus cycle to come
    uint64_t busFree = 0; // when the buffered writes, the pushes and the rest of a line of data are done
    // Set by the start of a unit (beginUnit060()): together, so that it takes few stores
    uint8_t kind = NONE;
    // own: the unit's row has its bus cycles; ownWalk: its table search (PLPA); ownFetch: CINV, CPUSH: the row has the
    // fetches after the caches changed too (opCache040())
    bool own = false, ownWalk = false, ownFetch = false;
    uint8_t ownReads = 0; // the reads of a unit whose row has its bus cycles
    uint8_t walks = 0;    // the table searches of the unit
    uint16_t ownBase = 0; // the clocks of own cycles without the wait states, for an access error that stops the unit
    // The time line of the unit (now060()): the clocks of its row that have passed before the operand under way (1 for
    // each operand before it: passed), whether it has had an operand, whether it has waited for the FPU and the bus
    // (sync060()) and for the fill of a data line; misRead is set
    bool operand = false, synced = false, fillWaited = false, misReadSet = false;
    uint16_t passed = 0;
    // How much later the unit could have begun and still be where it is on the time line, thanks to its waits for what
    // was there before it; and how much for the bus to be free, and the fill of a data line to end, when they are
    // (NO_LIMIT: the unit has not used the bus, or read no line)
    enum : uint16_t { NO_LIMIT = 0xffff };
    uint16_t slack = 0, busSlack = NO_LIMIT, lineSlack = NO_LIMIT;
    uint8_t walkReads = 0; // the reads of the table search in progress
    uint8_t lastStall = 0; // with prevChanged
    uint16_t ext = 0;      // the first extension word of the instruction
    uint32_t misRead = 0;  // the last misaligned read of the unit, if misReadSet
    // An operand of the FPU of 8 or 12 bytes in memory, while it is read or written: misaligned by its own size
    uint32_t fpAddr = 0;
    uint8_t fpLen = 0;
    bool fpCounted = false;
    // The index registers of the indexed modes of the unit (0-7 Dn, 8-15 An, 0xff suppressed), whether each is .W or
    // scaled by 2 or 8, whether its base register is suppressed
    uint8_t ixReg[2] = {0xff, 0xff};
    bool ixSlow[2] = {false, false}, ixNoBase[2] = {false, false};
    // From the last dispatch (one instruction, or two at once), as masks of registers (bit 0-7 Dn, 8-15 An): those it
    // changed, of them those a next address calculation uses without a stall, and the An it loaded from memory
    uint16_t changed = 0, quick = 0, loaded = 0;
    // The same of the dispatch before the last one, and the stall of the last (lastStall): for a second instruction
    // beside it. Set only if pairable
    uint16_t prevChanged = 0, prevQuick = 0, prevLoaded = 0;
    // The last instruction, if it went to the primary pipeline and a next one may go beside it: its results, whether
    // it had a memory operand, the Rx of MOVE.L to Rx and the Dx of <op>.L to Dx (0xff: none)
    uint16_t lastExec = 0, lastAddr = 0;
    uint8_t lastMoveL = 0xff, lastOpL = 0xff;
    bool pairable = false, lastMem = false;
    // What the branch cache said about the branch or jump that ends (Core::predict060())
    enum : uint8_t { NOT_PREDICTED, CORRECTLY, INCORRECTLY };
    uint8_t predicted = NOT_PREDICTED;
    bool fpPost = false; // the exception of the unit is that of an FMOVE to memory or Dn itself (frame $3)
    uint64_t fpFree = 0; // when the FPU has done the instruction that runs beside the integer unit (10-8)
    uint64_t lineFree = 0, lineWait = 0; // the end of the fill of a data line; its value when the instruction began
};
} // namespace detail

// The registers of the MC68060's memory management units (Cpu::getMmu060Registers(), setMmu060Registers()), in the
// layouts of the M68060 User's Manual 4.1 (Figures 4-3 to 4-5). Bits that the manual shows as 0 are 0. There is no
// MMUSR (UM 11-4)
struct Mmu060Registers {
    // Translation control (bits 31-16 are 0): E 15, P 14, NAD 13, NAI 12, FOTC 11, FITC 10, DCO 9-8, DUO 7-6, DWO 5,
    // DCI 4-3, DUI 2-1
    uint32_t tc = 0;
    uint32_t urp = 0;  // user root pointer: bits 31-9
    uint32_t srp = 0;  // supervisor root pointer: bits 31-9
    uint32_t itt0 = 0; // transparent translation, instructions: base 31-24, mask 23-16, E 15, S 14-13, U1 9, U0 8,
    uint32_t itt1 = 0; // CM 6-5, W 2
    uint32_t dtt0 = 0; // the same for data
    uint32_t dtt1 = 0;
};

// The two control registers that only the MC68060 has (Cpu::getControl060Registers(), setControl060Registers())
struct Control060Registers {
    uint32_t buscr = 0; // bus control (UM 7-4, 7-5): L 31, SL 30, LE 29, SLE 28
    // Processor configuration (UM 3-5): identification 31-16 ($0430; $0431 on the MC68LC060 and MC68EC060, UM A-1,
    // B-1) and revision 15-8, which MOVEC does not change; EDEBUG 7, DFP 1, ESS 0
    uint32_t pcr = 0;
};

// The state of the 68060's MMUs and of its own control registers (Cpu::saveMmu060State() / loadMmu060State()), apart from
// CpuState. Entries that are not valid are saved as 0, and loadMmu060State() ignores their data. Also for the
// 68LC060, and for the 68EC060, where no entry can be valid and the counters are 0
struct Mmu060State {
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveMmu060State() writes VERSION; loadMmu060State() accepts only it
    Model model;      // loadMmu060State() returns false for another model than the Cpu's
    Mmu060Registers registers;
    Control060Registers control; // the identification and the revision have to be those of the Cpu
    struct Atc {
        // 16 sets of 4 entries: entry n is in set n / 4. The set has the number of the logical address bits 15-12, or
        // 16-13 with pages of 8 Kbytes; with FOTC (data) or FITC (instructions) without the highest of these bits. TC
        // as it was when the entry was made
        uint32_t tag[64];  // logical address bits 31-12 (31-13 with 8 Kbytes), FC2 in bit 1; bit 0: the entry is valid
        uint32_t data[64]; // physical address 31-12, G 10, U1 9, U0 8, S 7, CM 6-5, M 4, W 2 of all levels, bit 0: 1
        uint8_t counter;   // 0 to 3, for the entry of a full set that is replaced: an access adds 1 first
    } inst, data;
    // Why the instruction fetch of CpuState::failedFetch failed: its bits of the fault status long word (UM 8-22 to
    // 8-24). 0 if none waits, or if the reason is not known: the access error then has only PF or RE
    uint32_t fetchFault;
    // LOCK of BUSCR (README, "Bus lock of the 68060"): 0 none (L is clear), 1 waits for the next operand access, 2
    // asserted, 3 ended by the write with LE while L stays set. Not 0 exactly when L in control.buscr is set; 3 only
    // with LE. loadMmu060State() calls Bus::busLock() if that changes whether LOCK is asserted, as its last step
    uint8_t lock;
};

// The contents of the 68060's caches (Cpu::saveCache060State() / loadCache060State()), apart from CpuState: about 21
// Kbytes, so on a small system better a static object. Lines that are not valid are saved as 0, and
// loadCache060State() ignores what is in them, but refuses one that is dirty. Also for the 68LC060 and 68EC060
struct Cache060State {
    static constexpr uint32_t VERSION = 2;
    // saveCache060State() writes VERSION; loadCache060State() also accepts 1 (yac68k 1.2), which has no branches:
    // then the branch cache is empty
    uint32_t version;
    Model model;      // loadCache060State() returns false for another model than the Cpu's
    struct Lines {
        // 128 sets of 4 lines: line n is in set n / 4, the number of the physical address bits 10-4; with FOC (data) or
        // FIC (instructions) without bit 10. CACR as it was when the line was made
        uint32_t tag[512];     // physical address bits 31-10; bit 0: the line is valid; data cache: bits 1 to 4, all set
                               // or all clear, say that the line is dirty, so memory does not have it yet
        uint32_t data[512][4]; // the long words, the byte at the lowest address in bits 31-24
        uint8_t counter;       // 0 to 3: the line of a full set that is replaced next
    } inst, data;
    // No contents of a cache, but nor is it in CpuState: what one instruction leaves for the clocks of the next.
    // loadCache060State() refuses values out of range or that contradict each other here, but does not prove that an
    // instruction exists that leaves them: each state that it accepts is safe and takes the clocks that its fields say
    struct Timing {
        // The clocks from CpuState::cycles on for which the bus still works beside the instructions, on buffered
        // writes, pushes and lines (0 to 30000), the fill of a line of data goes on (0 to busBusy), and the FPU works
        // on its last instruction (0 to 74; 0 without FPU)
        uint16_t busBusy, lineBusy;
        uint8_t fpuBusy;
        // Registers, bit 0-7 Dn, 8-15 An: those that the last instruction, or the last two at once, changed; of them
        // those that an address can use without a stall, and the An loaded from memory
        uint16_t changed, quick, loaded;
        // 1 if the next instruction may go beside the last one (PCR.ESS). If 0, the rest is saved as 0 and ignored
        uint8_t pairable;
        uint16_t prevChanged, prevQuick, prevLoaded; // the same of the instruction before the last one
        uint16_t lastExec, lastAddr; // of the last one: its results, and the An that its addresses changed
        uint8_t lastStall, lastMem;  // the clocks it waited; 1 if it had an operand in memory
        uint8_t lastMoveL, lastOpL;  // Rx of MOVE.L to Rx (0 to 15), Dx of <op>.L to Dx (0 to 7), or 255
    } timing;
    // The branch cache (from version 2 on). Entries that are not valid are saved as 0
    struct Branches {
        // 64 sets of 4 entries: entry n is in set n / 4, the number of the address bits 7-2 of the branch. Its address
        // bits 31-8, bit 1 in bit 7; bit 6: a branch in supervisor mode; bit 2: the entry is valid; bits 1-0: how often
        // it was taken lately, 0 to 3 (2 and 3: it is predicted as taken)
        uint32_t entry[256];
        uint8_t counter; // 0 to 3: the entry of a full set that is replaced next
    } branches;
};

// The memory management units and the caches of the MC68060, and what the access error needs. About 23,000 bytes,
// 16,384 of them the data of the caches: on a small system better a static object than one on the stack
class M68060Unit : private detail::CacheUnit040<128> {
public:
    M68060Unit() {}
    M68060Unit(const M68060Unit&) = delete;
    M68060Unit& operator=(const M68060Unit&) = delete;

    // The revision number in bits 15-8 of the PCR. The manual gives only the first one, 0 (UM 3-5), which is the value
    // until this is called. Software may choose workarounds by it. Any time; MOVEC reads the new value at once
    void setRevision(uint8_t r) { revision_ = r; }
    uint8_t revision() const { return revision_; }

    // Memory for decoded instructions, which make the 68060 many times as fast while its instruction cache is on
    // (README, "Speed of the 68060"); what it does is the same with them, to the clock (two exceptions for what a Bus
    // callback does are there). size: at least MIN_BLOCK_MEMORY
    // bytes, better 1 Mbyte or more; any address. The memory is the unit's until this is called again, with nullptr to
    // go on without. Not from a Bus callback. False if size is too small: then it has none.
    // run() can take more stack with it, at most about 64 KB in 64-bit builds and 8 KB in 32-bit ones; about 1 KB in
    // optimized builds with Clang on x86-64 and 64-bit ARM
    static constexpr size_t MIN_BLOCK_MEMORY = 256 * 1024;
    // A program that never calls this can be linked without the code for it (--gc-sections; docs/platforms.md)
    bool setBlockMemory(void* memory, size_t size);

private:
    friend class detail::CpuCore;
    template <int MODEL> friend class detail::Core;
    Mmu060Registers mmu_;
    // src/m68060_blocks.inc: the only read or write of an operand on the Bus in an instruction has failed: it comes
    // again without its callback, but with the wait states that this added
    uint64_t failedWaits_ = 0;
    enum : uint8_t { FAILED_NONE, FAILED_READ, FAILED_WRITE };
    uint8_t failed_ = FAILED_NONE;
    uint32_t buscr_ = 0;
    // The LOCK pin as BUSCR drives it: CpuCore::LOCK_NONE (L = 0), LOCK_ARMED (L is set, no operand since), LOCK_ON,
    // LOCK_ENDED (the write with LE set is done, L is still set)
    uint8_t lock_ = 0;
    uint32_t pcr_ = 0; // EDEBUG, DFP and ESS: the bits that can be written
    uint8_t revision_ = 0;
    // The ATCs, the caches and the operand in progress: detail::CacheUnit040. The bits of the fault status long word
    // (UM 8-22 to 8-24) that come from the translation: of the last one, of the two pages of the operand, and of the
    // long word of instructions that could not be fetched (CpuCore::failedFetch_)
    uint32_t fault_ = 0, matched_[2] = {}, fetchFault_ = 0;
    // The first buffered write or push of the instruction that had a bus error (CpuCore::writeFaults_)
    uint32_t lostAddr_ = 0, lostStatus_ = 0;
    detail::Timing060 time_;
    // More than any buffered cycles (each up to 3 + 255 clocks, without a limit on how many are pending): a busFree
    // further ahead is not right. Below 32768, so that t020_.data (16 bits) holds a wait for it
    static constexpr uint64_t BUS_AHEAD = 30000;
    // The most clocks that an FP instruction goes on beside the integer unit: FSQRT.L with memory indirect addressing,
    // 70 + 2 + 3 (Table 10-25 and its notes) less the 1 in the OEP
    static constexpr uint64_t FPU_AHEAD = 74;
    // With the memory of setBlockMemory(): run() to the clock end, CpuCore::goBlocks060(). Only setBlockMemory() names
    // that function, and the core calls it only through this, so that a linker can leave out the code
    void (*goBlocks_)(detail::CpuCore* c, uint64_t end) = nullptr;
    void* blocks_ = nullptr; // Core<6>::Blocks in that memory; the memory itself until the next run() makes them:
    size_t blockSize_ = 0;   // its size until then, after that 0
    // The branch cache: Cache060State::Branches
    enum : uint32_t { BRANCHES = 256, BRANCH_VALID = 4, BRANCH_SUPER = 0x40, BRANCH_COUNT = 3 };
    uint32_t branches_[BRANCHES] = {};
    uint8_t branchCounter_ = 0;
    // The entry of a branch at pc without its count, and the first one of its set
    static uint32_t branchTag(uint32_t pc, bool supervisor) {
        return (pc & 0xffffff00u) | (pc & 2) << 6 | (supervisor ? (uint32_t)BRANCH_SUPER : 0) | BRANCH_VALID;
    }
    static uint32_t branchSet(uint32_t pc) { return pc & 0xfc; }
    // CABC, CUBC (user: only the entries of user mode), CINV and CPUSH
    void clearBranches(bool user = false) {
        for (uint32_t i = 0; i < BRANCHES; i++)
            if (!user || !(branches_[i] & BRANCH_SUPER)) branches_[i] = 0;
    }
    bool extensionWord_ = false; // the word that could not be fetched is not the first one of its instruction
};

} // namespace m68k
