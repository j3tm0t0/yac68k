// MC68030 paged memory management unit: Core<MODEL> with MODEL == 3 (included from m68k_core.inc).
//
// Sources: MC68030 Enhanced 32-bit Microprocessor User's Manual, third edition (UM30), section 9; M68000 Family
// Programmer's Reference Manual (PRM). The registers are in CpuCore (tc_, crp_, srp_, tt0_, tt1_, mmusr_; their
// checks for Cpu::setMmuRegisters() are in src/m68k_state.cpp).
//
// The line F words of coprocessor ID 0, which is the MMU on the 68030 and never a coprocessor (UM30 1-13, 10-4): the
// PMMU instructions (UM30 9.8; PRM 6-32 to 6-34, 6-43 to 6-50, 6-63 to 6-67). All are privileged: in user mode every
// such word takes the privilege violation. In supervisor mode a word the 68030 does not support takes the line F
// exception (UM30 9-64, 9-65): the other coprocessor instruction types (PBcc, PDBcc, PScc, PTRAPcc, PSAVE, PRESTORE),
// the MC68851's forms and registers, and any form of the PRM's tables with another value in a field they fix:
// - the effective address must be control alterable ((An), (d16,An), (d8,An,Xn) and the full formats, (xxx).W,
//   (xxx).L) in every form that has one; PFLUSHA and PFLUSH FC,#mask do not use the field;
// - the FC operand must be 10XXX (immediate), 01DDD (Dn, bits 2-0), 00000 (SFC) or 00001 (DFC);
// - PTEST with level 0 and A = 1 (PRM 6-66), and PTEST with A = 0 and a register field other than 0 (a choice: the
//   PRM says the field "must contain 0");
// - the bits that the formats show as 0 (a choice for each: the manual does not say what the processor does). FD is
//   not checked in a PMOVE to memory, where it has no meaning.
// The command word is checked before it is read, so a word that is not supported is stacked with the PC at its first
// word, as any line F word.
//
// PMOVE (UM30 9-54, 9-61, 9-62): TC and TTx long, CRP and SRP quad (the long word with DT first, at the lower address),
// MMUSR word. A write masks the bits the manual shows as 0. FD = 0 flushes the whole ATC, MMUSR excepted. A TC with
// E = 1 that fails the consistency check (PS of 8 or more, PS + IS + the TIx up to the first 0 = 32) is loaded with E
// cleared, a CRP or SRP with DT = 0 as it is; then the MMU configuration exception follows: vector 56, frame $2 with
// the PC of the next instruction and the address of the PMOVE (UM30 8-21, 8-22). The flush comes first (a choice).
// PFLUSHA invalidates every entry; PFLUSH FC,#mask the entries whose function code matches FC in the bits set in the
// mask; with <ea> only those of the page of that logical address.
// PLOAD (PLOADR: R/W = 1, PLOADW: R/W = 0) invalidates the entry for the logical address and function code, searches
// the tables as an access would (U, and M for PLOADW), and loads the result, whatever TC.E and TTx are (UM30 9-55).
// PTEST level 0 reads the ATC (T if TT0 or TT1 matches, with R/W from the instruction; I if there is no entry; B and I
// if it has B; otherwise W and M of the entry). Levels 1 to 7 search the tables without writing U or M and without
// loading the ATC, and stop after that many descriptors (an indirect descriptor and its page descriptor count as two):
// B on a bus error, L on a limit, I with either or an invalid descriptor (then S, W and M stay 0); otherwise S (a long
// descriptor with S = 1 and FC2 = 0), W and the M of the page descriptor read. N counts the descriptors read, one that
// ended with a bus error included. With A = 1, An gets the address of the last descriptor read completely (the first
// long word of a long one); 0 with a root pointer of DT = 1 (PRM 6-64), and 0 if none was read (a choice: the manual
// does not say). Level 0 changes nothing but the MMUSR, not even the history bits.
// With a TC that PMOVE cannot load with E = 1 (E = 0: PLOAD and PTEST still search), an index field of 0 gives index
// 0, page sizes below 256 bytes keep only the physical address bits 31-8, and no shift exceeds 31 bits. The manual does
// not say what the processor does then.
//
// The MC68EC030 (PRM 1-11 to 1-13, 6-51, 6-52, 6-68, 6-69) has no paged translation: its registers are AC0, AC1 (tt0_,
// tt1_, in the same layout) and ACUSR (mmusr_), and as its tc_ is always 0, the code below never searches a table.
// A match drives CIOUT as with TTx. Its instructions are PMOVE of these registers, without FD, and PTESTR and PTESTW
// FC,<ea>, which set only bit 6 of ACUSR: a match in AC0 or AC1. The other bits are undefined (PRM 1-11); here 0.
// Choices:
// - The P-register field of AC0 is 001 or 010, that of AC1 011. The manual contradicts itself: PRM 6-52 prints 001 and
//   011, but also says that the MC68030 calls the two registers TT0 and TT1, and TT0 has 010 (PRM 6-50)
// - Every other word of ID 0, PFLUSH and PLOAD among them (PRM A-6: not on the MC68EC030), takes the line F exception,
//   in user mode the privilege violation, as on the MC68030
//
// Address translation (UM30 9-14 to 9-43): each bus cycle of a 68030 access is translated in readCycles() /
// writeCycles() (src/m68020_bus.inc), from its logical address and function code:
// - CPU space (FC 7) is never translated;
// - TT0 or TT1 matching: physical = logical (UM30 9-16, 9-57 to 9-59);
// - TC.E = 0: physical = logical;
// - otherwise the ATC (CpuCore::atcTag_ / atcData_), and on a miss a table search that loads it. The access is then
//   retried, and takes a bus error if the entry has B, or for a write or read-modify-write if it has WP. A write or
//   read-modify-write to an entry with M = 0 searches the tables again to set M, and replaces that entry (UM30 9-15,
//   9-19).
// A read-modify-write access (TAS, CAS, CAS2: Bus::busLock() is held) counts as a write for WP and M (UM30 8-31, 9-22)
// and matches TTx only with RWM = 1. Faults are bus errors at the logical address.
//
// The table search (UM30 9-28 to 9-44, figures 9-25 to 9-29) reads and writes physical addresses with FC 5 through the
// bus cycles of the 68020 (port widths, classes, wait states, fast pages), with Bus::busLock(true) before its first
// access and busLock(false) after its last (none for a search without accesses). Inside TAS, CAS or CAS2, whose lock is
// held already, it makes no busLock calls of its own. A short descriptor is one long read; a long one two, the long
// word with DT and the status bits first, also when it is invalid. A descriptor is written back, one long write of the
// long word with U and M, only when U or M changes. Cpu::busError() in a search ends it and loads the entry with B.
//
// The fast path (not on the chip; the results are the same without it). The first access that an ATC entry translates
// goes the way above; learnEntry() then notes what the next ones need not find out again: that no TTx matches, that a
// read or a write takes no fault and no search (xlatRead_, xlatWrite_), and the host memory of a fast page (hostRead_,
// hostWrite_). A later access finds the entry with atcHint_ and one compare of its tag, instead of a search of the 22;
// if two pages in use share a hint, it is searched for again.
// - translateSlow() then takes the physical address from the entry; so do the accesses of both caches and those that
//   reach the Bus.
// - readCycles() and writeCycles() go straight to the host memory for an operand inside one page (hostOperand()),
//   with the bus cycles of a 32-bit port counted as ever. A page whose class has a port of 8 or 16 bits goes the way
//   above, and so do writes if the page's read and write pointers differ.
// Both set the entry's history bit. The cycles of TAS, CAS and CAS2 (busLocked_) always go the way above: they use
// no fast page. A page of at most 32 KB, whose frame the entry holds, lies inside one fast page. CpuCore::forgetXlat()
// drops what is known; it has the list of what has to call it. The hint is the entry that atcFind() gives: two entries
// can match one address (after a PMOVE to TC with FD = 1), but everything is forgotten then, and a match is loaded only
// when there is none.
//
// Points where the manual is unclear, and the choice made here:
// - The limit of an early termination page descriptor (long format) is checked against the next index field, as UM30
//   9-22 and 9-33 say, also at the function code level (the flowchart of figure 9-28 omits the function code level).
//   A root pointer with DT = 1 checks its limit against the TIA field whatever FCL is (UM30 9-53).
// - Physical address of an early termination: the page address plus the logical address with the bits of the index
//   fields used so far and the page offset cleared (UM30 9-34, figure 9-27); the initial shift bits are not used in
//   the search, so they stay in that sum. The page offset comes from the logical address (UM30 9-20). A choice:
//   UM30 9-33 and 9-10 can be read as clearing the initial shift bits as well.
// - WP and S of a descriptor count from that descriptor on: a user access does not set U (or M) in a descriptor with
//   S = 1, nor in any later one; M is not set in a page descriptor whose own WP is set (UM30 9-21, 9-22, 9-32). A
//   choice for U: the flowchart of figure 9-29 can be read as setting U in the descriptor with S = 1 as well.
// - An indirect descriptor (DT 2 or 3 at the last level) has no status bits (figures 9-17, 9-18): it is not written
//   and its bits do not count; the page descriptor it points to is updated as any page descriptor.
// - A root pointer with DT = 1 has no descriptor to hold M: the entry gets M = 1 for a write or read-modify-write.
//   Its table address is added to the page address bits of the logical address; its bits below the page size are
//   not used, as an ATC entry holds a page frame and the page offset is not translated (UM30 9-18 to 9-20, 9-53
//   "an ATC entry ... within the current page").
// - A root pointer with DT = 0 (loaded by a PMOVE with the configuration exception, or the zero CRP / SRP after a
//   change of model) gives B.
// - An entry with M = 0 that a write finds is replaced in place by the new search.

namespace m68k {
namespace detail {

namespace mmu {
// Descriptor bits (UM30 9-21 to 9-27): DT 1-0, WP 2, U 3, M 4 and CI 6 (page descriptors), S 8 (long format)
enum : uint32_t { WP = 4, U = 8, M = 0x10, CI = 0x40, S = 0x100 };
// MMUSR (UM30 figure 9-38)
enum : uint16_t {
    SR_B = 0x8000,
    SR_L = 0x4000,
    SR_S = 0x2000,
    SR_W = 0x0800,
    SR_I = 0x0400,
    SR_M = 0x0200,
    SR_T = 0x0040
};
// The limit of a long descriptor or a root pointer (L/U in bit 31, LIMIT in 30-16 of the long word with DT) against
// the index of the next level (UM30 9-22, 9-32, figure 9-28)
inline bool outOfLimit(uint32_t d, uint32_t index) {
    const uint32_t limit = (d >> 16) & 0x7fff;
    return (d & 0x80000000u) ? index < limit : index > limit;
}
// The `bits` bits of la after its `used` highest ones (0 for a field of 0 bits)
inline uint32_t field(uint32_t la, int used, int bits) {
    return bits == 0 || used >= 32 ? 0u : (la << used) >> (32 - bits);
}
// All ones below the `n` highest bits
inline uint32_t below(int n) { return n >= 32 ? 0u : 0xffffffffu >> n; }
// The page address bits of TC's page size, of those an ATC entry holds (31-8)
inline uint32_t pageBits(uint32_t tc) { return ~(((uint32_t)1 << ((tc >> 20) & 15)) - 1) & 0xffffff00u; }
} // namespace mmu

template <int MODEL> void Core<MODEL>::opMmu(uint16_t op) {
    if (!sflag_) return privilegeViolation();
    useIrc(); // a command word whose fetch failed: the bus error first (src/m68020_fault.inc)
    const uint16_t w = irc_; // the command word, not read yet
    if (!mmuSupported(op, w)) return opLineF(op);
    readExt();
    switch (w >> 13) {
    case 1: return ((w >> 10) & 7) == 0 ? opPload(op, w) : opPflush(op, w);
    case 4: return opPtest(op, w);
    default: return opPmove(op, w);
    }
}

// Whether op with the command word w is an instruction of the 68030's MMU, or of the 68EC030's access control unit (the
// rules at the top of this file)
template <int MODEL> bool Core<MODEL>::mmuSupported(uint16_t op, uint16_t w) const {
    if ((op & 0x01c0) != 0) return false; // only type 0 (general) has 68030 instructions
    const int mode = (op >> 3) & 7, reg = op & 7;
    const bool control = mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 1);
    const int p = (w >> 10) & 7;
    if (model_ == Model::M68EC030) {
        switch (w >> 13) {
        case 0: return control && p >= 1 && p <= 3 && (w & 0x1ff) == 0; // PMOVE AC0 (1, 2) / AC1 (3)
        case 3: return control && p == 0 && (w & 0x1ff) == 0;           // PMOVE ACUSR
        case 4: return control && (w & 0x1de0) == 0 && mmuFc(w) >= 0;   // PTEST
        default: return false;
        }
    }
    switch (w >> 13) {
    case 0: return control && (p == 2 || p == 3) && (w & 0xff) == 0;           // PMOVE TT0 / TT1
    case 2: return control && (p == 0 || p == 2 || p == 3) && (w & 0xff) == 0; // PMOVE TC / SRP / CRP
    case 3: return control && p == 0 && (w & 0x1ff) == 0;                      // PMOVE MMUSR
    case 1:
        if (p == 0) return control && (w & 0x1e0) == 0 && mmuFc(w) >= 0; // PLOAD
        if (p == 1) return (w & 0x3ff) == 0;                             // PFLUSHA
        if (p == 4) return (w & 0x300) == 0 && mmuFc(w) >= 0;            // PFLUSH FC,#mask
        if (p == 6) return control && (w & 0x300) == 0 && mmuFc(w) >= 0; // PFLUSH FC,#mask,<ea>
        return false;
    case 4: // PTEST
        if ((w & 0x100) ? p == 0 : (w & 0xe0) != 0) return false;
        return control && mmuFc(w) >= 0;
    default: return false;
    }
}

// The FC operand of the command word w (bits 4-0), or -1 for an encoding that does not exist
template <int MODEL> int Core<MODEL>::mmuFc(uint16_t w) const {
    const int f = w & 0x1f;
    if (f & 0x10) return (f & 0x08) ? -1 : f & 7; // 10XXX
    if (f & 0x08) return (int)(d_[f & 7] & 7);    // 01DDD
    if (f == 0) return (int)(sfc_ & 7);
    if (f == 1) return (int)(dfc_ & 7);
    return -1;
}

// PMOVE to or from TC, SRP, CRP (010), TT0, TT1 (000) and MMUSR (011)
template <int MODEL> void Core<MODEL>::opPmove(uint16_t op, uint16_t w) {
    const uint32_t addr = ea<4>((op >> 3) & 7, op & 7);
    const bool toMemory = (w & 0x200) != 0, flush = (w & 0x100) == 0;
    const int p = (w >> 10) & 7;
    bool config = false;
    // The timing's row (src/m68030_timing.inc)
    t020_.var = (w >> 13) == 3 ? (toMemory ? R30_PMOVE_FROM_MMUSR : R30_PMOVE_TO_MMUSR)
                : (w >> 13) == 0 ? (toMemory ? R30_PMOVE_FROM_TT0_TT1 : R30_PMOVE_TO_TT0_TT1)
                : p == 0 ? (toMemory ? R30_PMOVE_FROM_TC : R30_PMOVE_TO_TC)
                : (toMemory ? R30_PMOVE_FROM_CRP_SRP : R30_PMOVE_TO_CRP_SRP_VALID);
    if ((w >> 13) == 3) {
        if (toMemory) write<2>(addr, mmusr_);
        else mmusr_ = (uint16_t)(read<2>(addr) & MMUSR_BITS); // never flushes
    } else if ((w >> 13) == 0) {
        uint32_t& tt = p == 3 ? tt1_ : tt0_;
        if (toMemory) {
            write<4>(addr, tt);
        } else {
            tt = read<4>(addr) & TT_BITS;
            forgetXlat(); // also with FD = 1
            if (flush) flushAtc();
        }
    } else if (p == 0) {
        if (toMemory) {
            write<4>(addr, tc_);
        } else {
            uint32_t tc = read<4>(addr) & TC_BITS;
            config = (tc & TC_E) != 0 && !tcValid(tc);
            if (tc & TC_E) t020_.var = config ? R30_PMOVE_TO_TC_INVALID : R30_PMOVE_TO_TC_VALID;
            if (config) tc &= ~(uint32_t)TC_E;
            tc_ = tc;
            forgetXlat(); // also with FD = 1
            if (flush) flushAtc();
        }
    } else {
        uint64_t& rp = p == 2 ? srp_ : crp_;
        if (toMemory) {
            write<4>(addr, (uint32_t)(rp >> 32));
            write<4>(addr + 4, (uint32_t)rp);
        } else {
            const uint64_t hi = read<4>(addr);
            const uint32_t lo = read<4>(addr + 4);
            rp = (hi << 32 | lo) & RP_BITS;
            config = ((rp >> 32) & 3) == 0;
            if (config) t020_.var = R30_PMOVE_TO_CRP_SRP_INVALID;
            if (flush) flushAtc();
        }
    }
    if (config) return exception(56, pc_ + 2, 0); // after the instruction: the PC of the next one
    prefetchMmu();
}

// PFLUSHA (001), PFLUSH FC,#mask (100), PFLUSH FC,#mask,<ea> (110)
template <int MODEL> void Core<MODEL>::opPflush(uint16_t op, uint16_t w) {
    const int p = (w >> 10) & 7;
    const bool sfc = (w & 0x18) == 0; // the FC operand is SFC or DFC: the timing's row (src/m68030_timing.inc)
    t020_.var = p == 1   ? R30_PFLUSHA
                : p == 4 ? (sfc ? R30_PFLUSH_FC_MASK_FC_IS_IN_SFC_OR_DFC_REGISTER
                                : R30_PFLUSH_FC_MASK_FC_IS_IMMEDIATE_OR_DATA_REGISTER)
                         : (sfc ? R30_PFLUSH_FC_MASK_EA_FC_IS_IN_SFC_OR_DFC_REGISTER
                                : R30_PFLUSH_FC_MASK_EA_FC_IS_IMMEDIATE_OR_DATA_REGISTER);
    if (p == 1) {
        flushAtc();
        return prefetchMmu();
    }
    const uint32_t fc = (uint32_t)mmuFc(w), mask = (w >> 5) & 7;
    const uint32_t la = p == 6 ? ea<4>((op >> 3) & 7, op & 7) : 0;
    const uint32_t page = p == 6 ? mmu::pageBits(tc_) : 0;
    for (int i = 0; i < ATC_ENTRIES; i++) {
        const uint32_t tag = atcTag_[i];
        if (!(tag & ATC_V) || (((tag >> 1) ^ fc) & mask) != 0 || ((tag ^ la) & page) != 0) continue;
        dropAtc(i);
    }
    prefetchMmu();
}

// PLOADR (R/W = 1) and PLOADW (R/W = 0)
template <int MODEL> void Core<MODEL>::opPload(uint16_t op, uint16_t w) {
    const int fc = mmuFc(w);
    t020_.var = (w & 0x18) == 0 ? R30_PLOAD_R_W_FC_EA_FC_IS_IN_SFC_OR_DFC_REGISTER // the timing's row
                                : R30_PLOAD_R_W_FC_EA_FC_IS_IMMEDIATE_OR_DATA_REGISTER;
    const uint32_t la = ea<4>((op >> 3) & 7, op & 7);
    const int i = atcFind(la, fc);
    if (i < ATC_ENTRIES) dropAtc(i);
    atcUsed_ |= (uint32_t)1 << atcLoad(la, fc, (w & 0x200) == 0, ATC_ENTRIES);
    prefetchMmu();
}

// PTESTR (R/W = 1) and PTESTW (R/W = 0), level 0 to 7, An with A = 1
template <int MODEL> void Core<MODEL>::opPtest(uint16_t op, uint16_t w) {
    const int fc = mmuFc(w), level = (w >> 10) & 7;
    t020_.var = R30_PTEST_R_W_FC_EA_0; // the timing: levels 1 to 7 add the time of their search
    const bool write = (w & 0x200) == 0;
    const uint32_t la = ea<4>((op >> 3) & 7, op & 7);
    uint16_t status;
    if (level == 0) {
        if (ttMatch(tt0_, la, fc, write, false) || ttMatch(tt1_, la, fc, write, false)) {
            status = mmu::SR_T; // on the 68EC030: AC, the same bit
        } else if (model_ == Model::M68EC030) {
            status = 0;
        } else {
            const int i = atcFind(la, fc);
            const uint32_t d = i < ATC_ENTRIES ? atcData_[i] : 0;
            if (i == ATC_ENTRIES) status = mmu::SR_I;
            else if (d & ATC_B) status = mmu::SR_B | mmu::SR_I;
            else status = (uint16_t)(((d & ATC_WP) ? mmu::SR_W : 0) | ((d & ATC_M) ? mmu::SR_M : 0));
        }
    } else {
        MmuProbe probe = {level, 0, 0, 0, false};
        searchCaught(la, fc, write, &probe);
        status = (uint16_t)(probe.status | probe.tables);
        if (w & 0x100) a_[(w >> 5) & 7] = probe.last;
    }
    mmusr_ = status;
    prefetchMmu();
}

// The ATC entry for la in the space fc, or ATC_ENTRIES
template <int MODEL> int Core<MODEL>::atcFind(uint32_t la, int fc) const {
    const uint32_t key = (la & 0xffffff00u) | (uint32_t)fc << 1 | ATC_V;
    const uint32_t mask = mmu::pageBits(tc_) | 0xf;
    int i = 0;
    while (i < ATC_ENTRIES && ((atcTag_[i] ^ key) & mask) != 0) i++;
    return i;
}

// The physical address of a bus cycle at the logical address la in the space fc. write: the cycle writes; rmw: it
// belongs to a read-modify-write sequence. CPU space (FC 7) never comes here: it has its own Bus calls
template <int MODEL> YAC68K_HOT uint32_t Core<MODEL>::translate(uint32_t la, int fc, bool write, bool rmw) {
    if (((tc_ & TC_E) | ((tt0_ | tt1_) & TT_E)) == 0) return la;
    return translateSlow(la, fc, write, rmw);
}

// TTx: A31-A24 against the base with the mask, the function code likewise; R/W must match unless RWM = 1, and a
// read-modify-write access matches only with RWM = 1 (UM30 9-16, 9-58)
template <int MODEL> bool Core<MODEL>::ttMatch(uint32_t tt, uint32_t la, int fc, bool write, bool rmw) {
    if (!(tt & TT_E) || (((la >> 24) ^ (tt >> 24)) & ~(tt >> 16) & 0xff) != 0) return false;
    if ((((uint32_t)fc ^ (tt >> 4)) & ~tt & 7) != 0) return false;
    if (tt & TT_RWM) return true;
    return !rmw && ((tt & TT_RW) != 0) == !write;
}

template <int MODEL> uint32_t Core<MODEL>::translateSlow(uint32_t la, int fc, bool write, bool rmw) {
    if (!rmw) {
        const int k = knownEntry(la, fc, write ? xlatWrite_ : xlatRead_);
        if (k >= 0) {
            atcUsed_ |= (uint32_t)1 << k;
            const uint32_t d = atcData_[k], offset = ((uint32_t)1 << ((tc_ >> 20) & 15)) - 1;
            xlatCi_ = (d & ATC_CI) != 0;
            return (d & ~offset) | (la & offset);
        }
    }
    // TTx: CIOUT is the OR of the CI bits of the registers that match (UM30 9-16)
    const bool t0 = ttMatch(tt0_, la, fc, write, rmw), t1 = ttMatch(tt1_, la, fc, write, rmw);
    xlatCi_ = (((t0 ? tt0_ : 0) | (t1 ? tt1_ : 0)) & TT_CI) != 0;
    if (t0 || t1) return la;
    if (!(tc_ & TC_E)) return la;
    const bool wr = write || rmw;
    const uint32_t page = ~(((uint32_t)1 << ((tc_ >> 20) & 15)) - 1); // the page address bits (PS = 8 to 15)
    int i = atcFind(la, fc);
    if (i == ATC_ENTRIES || (wr && (atcData_[i] & (ATC_M | ATC_WP | ATC_B)) == 0)) i = atcLoad(la, fc, wr, i);
    atcUsed_ |= (uint32_t)1 << i;
    const uint32_t d = atcData_[i];
    if ((d & ATC_B) || (wr && (d & ATC_WP))) busError(la, write, fc);
    learnEntry(i, la, fc);
    xlatCi_ = (d & ATC_CI) != 0;
    return (d & page) | (la & ~page);
}

// ---- the fast path (at the top of this file)

// The place in atcHint_ of the page of la in the space fc
inline int hintOf(uint32_t la, int fc, int pageShift) {
    return (int)(((la >> pageShift) ^ ((uint32_t)fc << 3)) & (CpuCore::ATC_HINTS - 1));
}

// The entry for la in the space fc if it is known to be one of entries (xlatRead_ and the others), or -1. With TC.E = 0
// none is known
template <int MODEL> YAC68K_HOT int Core<MODEL>::knownEntry(uint32_t la, int fc, uint32_t entries) const {
    const int shift = (int)(tc_ >> 20) & 15;
    const int i = atcHint_[hintOf(la, fc, shift)];
    const uint32_t key = (la & 0xffffff00u) | (uint32_t)fc << 1 | ATC_V;
    if (((atcTag_[i] ^ key) & ((0xffffffffu << shift) | 0xf)) != 0 || !((entries >> i) & 1)) return -1;
    return i;
}

// The number of the class that cyclePage() gave (0 without an extension block)
template <int MODEL> uint8_t Core<MODEL>::classOf(const CycleClass& c) const {
    int n = 0;
    while (c.waits && c.waits != ext()->classWaits[n]) n++;
    return (uint8_t)n;
}

// Entry i, which has no B, has just translated an access to la in the space fc: note what holds for the next ones. From
// the registers as they are now: a Bus callback in the search may have changed them
template <int MODEL> void Core<MODEL>::learnEntry(int i, uint32_t la, int fc) {
    const uint32_t bit = (uint32_t)1 << i, d = atcData_[i];
    forgetEntries(bit);
    if (!(tc_ & TC_E) || xlatOff_) return;
    atcHint_[hintOf(la, fc, (int)(tc_ >> 20) & 15)] = (uint8_t)i;
    if (!ttMatch(tt0_, la, fc, false, false) && !ttMatch(tt1_, la, fc, false, false)) xlatRead_ |= bit;
    if ((d & (ATC_M | ATC_WP)) == ATC_M && !ttMatch(tt0_, la, fc, true, false) && !ttMatch(tt1_, la, fc, true, false))
        xlatWrite_ |= bit;
    const uint32_t pa = d & mmu::pageBits(tc_);
    CycleClass c;
    uint8_t* const p = cyclePage(pa, fc, false, c);
    if (!p || (c.width != 0 && c.width != 32)) return;
    atcHost_[i] = p + (pa & 0xffff);
    atcClass_[i] = classOf(c);
    hostRead_ |= xlatRead_ & bit;
    if (cyclePage(pa, fc, true, c) == p) hostWrite_ |= xlatWrite_ & bit;
}

// The host memory of an operand of S bytes that lies in a page known to be a fast page, with its bus cycles counted and
// the history bit set; nullptr: the access goes the long way. xlatCi_ is not set: who needs it calls translate()
template <int MODEL>
template <int S>
YAC68K_HOT uint8_t* Core<MODEL>::hostOperand(uint32_t addr, int fc, bool write) {
    const uint32_t last = ((uint32_t)1 << ((tc_ >> 20) & 15)) - 1, offset = addr & last;
    const int i = knownEntry(addr, fc, write ? hostWrite_ : hostRead_);
    if (i < 0 || offset + S - 1 > last) return nullptr;
    atcUsed_ |= (uint32_t)1 << i;
    // Its class: the wait states, and the termination for the time of the cycles (cycle030(), src/m68030_timing.inc)
    const CycleClass c = {32, extMem_ ? ext()->classWaits[atcClass_[i]] : nullptr, 0,
                          extMem_ ? ext()->classCache[atcClass_[i]] >> 2 : 0};
    const int n = 4 - (int)(addr & 3); // to the end of the long word
    if (n < S) {
        chargeCycle(c, n, write);
        chargeCycle(c, S - n, write);
    } else {
        chargeCycle(c, S, write);
    }
    return atcHost_[i] + offset;
}

// Whether a read of la in the space fc that hits in a cache must not use the hit: the address is translated by an ATC
// entry with B. UM30 6-3: a hit ignores the MMU "unless an invalid translation resides in the MMU"; the access then
// goes to the bus, and its translation takes the bus error (a choice: the manual does not say more). TTx and TC.E = 0
// translate without the ATC. Reads only: the history bits stay as they are
template <int MODEL> bool Core<MODEL>::atcBlocks(uint32_t la, int fc) const {
    if (!(tc_ & TC_E) || ttMatch(tt0_, la, fc, false, false) || ttMatch(tt1_, la, fc, false, false)) return false;
    const int i = atcFind(la, fc);
    return i < ATC_ENTRIES && (atcData_[i] & ATC_B) != 0;
}

// Cpu::translate(): what translateSlow() would do now for a read or a write, without the bus and without a change. The
// table search is that of PTEST, with descriptors from peekLong(). Its U and M are not written: if tables overlap so
// that a search reads a descriptor that it has changed itself, the result can differ
template <int MODEL> void Core<MODEL>::translateOnly030(uint32_t la, int fc, bool write, Translation& t) const {
    const bool t0 = ttMatch(tt0_, la, fc, write, false), t1 = ttMatch(tt1_, la, fc, write, false);
    if (t0 || t1) {
        t.source = TranslationSource::Transparent;
        if (((t0 ? tt0_ : 0) | (t1 ? tt1_ : 0)) & TT_CI) t.cacheMode = CacheMode::Noncachable;
        return;
    }
    if (!(tc_ & TC_E)) return;
    const int i = atcFind(la, fc);
    uint32_t d = i < ATC_ENTRIES ? atcData_[i] : 0;
    if (i < ATC_ENTRIES && !(write && (d & (ATC_M | ATC_WP | ATC_B)) == 0)) {
        t.source = TranslationSource::Atc;
        if (d & ATC_B) t.fault = TranslationFault::FailedBefore;
    } else {
        t.source = TranslationSource::Tables;
        MmuProbe probe = {7, 0, 0, 0, false}; // no search has more than 6 descriptors
        d = searchTables(PeekWalk{this}, la, fc, write, &probe);
        t.supervisorOnly = probe.supervisor;
        if (probe.status & mmu::SR_B) t.fault = TranslationFault::Unreadable;
        else if (probe.status & mmu::SR_L) t.fault = TranslationFault::Limit;
        else if (probe.status & mmu::SR_I) t.fault = TranslationFault::Invalid;
        else if (probe.status & mmu::SR_S) t.fault = TranslationFault::Supervisor;
    }
    if (t.fault != TranslationFault::None && t.fault != TranslationFault::Supervisor) {
        t.physical = 0;
        t.supervisorOnly = false;
        return;
    }
    const uint32_t page = mmu::pageBits(tc_);
    t.physical = (d & page) | (la & ~page);
    t.writeProtected = (d & ATC_WP) != 0;
    if (d & ATC_CI) t.cacheMode = CacheMode::Noncachable;
    if (write && t.writeProtected && t.fault == TranslationFault::None) t.fault = TranslationFault::WriteProtected;
}

// The entry for a new translation: an invalid one first, otherwise the first from atcNext_ on whose history bit is
// clear, clearing the bits it passes
template <int MODEL> int Core<MODEL>::atcVictim() {
    for (int i = 0; i < ATC_ENTRIES; i++)
        if (!(atcTag_[i] & ATC_V)) return i;
    for (;;) {
        const int i = atcNext_;
        atcNext_ = (uint8_t)(i + 1 == ATC_ENTRIES ? 0 : i + 1);
        const uint32_t bit = (uint32_t)1 << i;
        if (!(atcUsed_ & bit)) return i;
        atcUsed_ &= ~bit;
    }
}

// Search the tables for la and load the result into entry slot (ATC_ENTRIES: a new entry). Returns the entry
template <int MODEL> int Core<MODEL>::atcLoad(uint32_t la, int fc, bool wr, int slot) {
    if (slot == ATC_ENTRIES) slot = atcVictim();
    const uint32_t data = searchCaught(la, fc, wr);
    atcTag_[slot] = (la & 0xffffff00u) | (uint32_t)fc << 1 | ATC_V;
    atcData_[slot] = data;
    forgetEntries((uint32_t)1 << slot);
    if (data & ATC_B) atcBad_ |= (uint32_t)1 << slot;
    else atcBad_ &= ~((uint32_t)1 << slot);
    return slot;
}

// searchTables() with the bus lock from its first access to its last (walkLock()), unless TAS, CAS or CAS2 holds it; a
// search without an access makes no busLock calls. Cpu::busError() in the search ends it: the entry gets B, a probe
// (PTEST) B and I
template <int MODEL> uint32_t Core<MODEL>::searchCaught(uint32_t la, int fc, bool wr, MmuProbe* probe) {
    // volatile: the value lives across setjmp (a longjmp back may leave other locals with stale values)
    volatile uint32_t data = ATC_B;
    walkLocked_ = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inWalk_ = false;
        walkAbort030(); // the timing (src/m68030_timing.inc)
        if (probe) probe->status = mmu::SR_B | mmu::SR_I;
    } else {
        inWalk_ = true;
        data = searchTables(BusWalk{this}, la, fc, wr, probe);
        inWalk_ = false;
    }
    if (walkLocked_) walkLocked_ = false, bus_->busLock(false);
    return data;
}

// The status of an ATC entry from its page descriptor pd (CI and M) and the WP bits of the search
template <int MODEL> uint32_t Core<MODEL>::atcBits(uint32_t pd, bool wp) {
    uint32_t b = wp ? (uint32_t)ATC_WP : 0u;
    if (pd & mmu::CI) b |= ATC_CI;
    if (pd & mmu::M) b |= ATC_M;
    return b;
}

// The table search for la in the space fc (wr: a write or read-modify-write access). Returns the ATC entry's data.
// With a probe (PTEST), it writes nothing, stops after probe->level descriptors and leaves the MMUSR bits in the probe.
// Kept out of searchCaught(), whose setjmp a bus error returns to: no local variable here is used after it
// walk: the accesses, those of a bus (BusWalk) or of translateOnly030() (PeekWalk), whose reads can fail
template <int MODEL>
template <class WALK>
uint32_t Core<MODEL>::searchTables(WALK walk, uint32_t la, int fc, bool wr, MmuProbe* probe) const {
    const uint32_t tc = tc_;
    const uint32_t page = mmu::pageBits(tc);
    const int is = (tc >> 16) & 15;
    // TIA to TID, and 0 after TID: a level is the last when the next field is 0
    const int ti[5] = {(int)(tc >> 12) & 15, (int)(tc >> 8) & 15, (int)(tc >> 4) & 15, (int)tc & 15, 0};
    const bool user = !(fc & 4);
    const uint64_t rp = (fc & 4) && (tc & TC_SRE) ? srp_ : crp_; // UM30 9-28, table 9-2
    uint32_t hi = (uint32_t)(rp >> 32), addr = (uint32_t)rp & 0xfffffff0u;
    int used = is; // logical address bits used so far, from the top: the initial shift, then the index fields
    bool wp = false, s = false;
    // The end of a probe: a fault (bits B or L, or neither for an invalid descriptor) with I; otherwise S, W and M
    struct End {
        MmuProbe* probe;
        uint32_t fault(uint16_t bits) const {
            if (probe) probe->status = (uint16_t)(bits | mmu::SR_I);
            return ATC_B;
        }
        uint32_t good(uint32_t data, bool s, bool wp, uint32_t pd) const {
            if (probe) {
                const uint16_t m = (pd & mmu::M) ? mmu::SR_M : 0;
                probe->status = (uint16_t)((s ? mmu::SR_S : 0) | (wp ? mmu::SR_W : 0) | m);
            }
            return data;
        }
    } end = {probe};
    // A root pointer with DT = 0: PMOVE loads it with the MMU configuration exception (UM30 9-53, 9-62), and the zero
    // CRP and SRP of a change of model can stay. No search
    if ((hi & 3) == 0) return end.fault(0);
    walk.time((tc & TC_FCL) ? WALK_START_FCL : WALK_START); // the time of the search (src/m68030_timing.inc)
    if ((hi & 3) == 1) {
        // Early termination at the root: physical = table address + logical address (UM30 9-34, 9-53)
        if (mmu::outOfLimit(hi, mmu::field(la, is, ti[0]))) return end.fault(mmu::SR_L);
        return end.good(((addr + (la & page)) & page) | (wr && !probe ? (uint32_t)ATC_M : 0u), false, false, 0);
    }
    int size = (hi & 3) == 2 ? 4 : 8; // of the descriptors in the table that addr points to
    bool limit = !(tc & TC_FCL);      // the root's limit applies to TIA, not to the function code (UM30 9-53)
    for (int x = (tc & TC_FCL) ? -1 : 0;; x++) {
        uint32_t index;
        if (x < 0) {
            index = (uint32_t)fc;
        } else {
            index = mmu::field(la, used, ti[x]);
            if (limit && mmu::outOfLimit(hi, index)) return end.fault(mmu::SR_L);
            used += ti[x];
        }
        uint32_t pa = addr + index * (uint32_t)size;
        if (probe) probe->tables++;
        uint32_t d, lo;
        if (!walk.read(pa, size, d, lo)) return end.fault(mmu::SR_B);
        if (probe) probe->last = pa;
        const bool last = ti[x + 1] == 0;
        // The time (UM30 11-54, 11-55): an indirect descriptor (DT 2 or 3 at the last level) by its own terms
        if ((d & 3) >= 2 && last) walk.time(size == 8 ? WALK_INDIRECT_LONG : WALK_INDIRECT_SHORT);
        else walk.time((d & 3) == 1 && size == 8 ? WALK_LONG_PAGE : size == 8 ? WALK_LONG : WALK_SHORT);
        if ((d & 3) == 0) return end.fault(0);
        if ((d & 3) != 1 && last) {
            // An indirect descriptor: the page descriptor at its address, handled below (UM30 9-34, 9-37)
            if (probe && probe->tables == probe->level) return end.good(0, user && s, wp, 0);
            size = (d & 3) == 2 ? 4 : 8;
            pa = lo & 0xfffffffcu;
            if (probe) probe->tables++;
            if (!walk.read(pa, size, d, lo)) return end.fault(mmu::SR_B);
            if (probe) probe->last = pa;
            walk.time(size == 8 ? WALK_LONG_PAGE : WALK_SHORT); // the page descriptor behind it
            if ((d & 3) != 1) return end.fault(0);
        }
        wp = wp || (d & mmu::WP);
        s = s || (size == 8 && (d & mmu::S));
        if (probe) probe->supervisor = s;
        const bool denied = user && s;
        if ((d & 3) == 1) {
            // A page descriptor: at the last level a normal one, above it an early termination (UM30 9-33)
            const uint32_t nd = d | mmu::U | (wr && !wp && !denied ? (uint32_t)mmu::M : 0u);
            if (!probe && !denied && nd != d) {
                walk.write(pa, nd);
                walk.time(WALK_PAGE_UM);
            }
            if (!last) walk.time(WALK_EARLY);
            if (!last && size == 8 && mmu::outOfLimit(d, mmu::field(la, used, ti[x + 1])))
                return end.fault(mmu::SR_L);
            if (denied && !probe) return ATC_B;
            uint32_t phys = lo & 0xffffff00u;
            // Early termination: plus the logical address with the index bits used and the page offset cleared
            if (!last) phys += la & page & ~(mmu::below(is) & ~mmu::below(used));
            return end.good((phys & page) | atcBits(nd, wp), denied, wp, d);
        }
        // A table descriptor
        if (!probe && !denied && !(d & mmu::U)) {
            walk.write(pa, d | mmu::U);
            walk.time(WALK_TABLE_U);
        }
        if (probe && probe->tables == probe->level) return end.good(0, denied, wp, 0);
        limit = size == 8;
        hi = d;
        addr = lo & 0xfffffff0u;
        size = (d & 3) == 2 ? 4 : 8;
    }
}

} // namespace detail
} // namespace m68k
