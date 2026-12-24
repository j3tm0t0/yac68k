// MC68030 bus errors: what differs from the 68020's $A and $B frames (src/m68020_fault.inc), which the 68030 shares.
// Core<MODEL> with MODEL == 3 (included from m68k_core.inc). MMU faults (src/m68030_mmu.inc) are bus errors at the
// logical address and need nothing of their own.
//
// Sources: MC68030 User's Manual, third edition (UM30), 7.5.4 (7-94), 8.1.2 (8-7, 8-8), 8.2 (8-27 to 8-31), 12-22.
// - The version of the internal words of $B is 2, so that RTE of a 68020's frame is a format error (UM30 8-25).
// - The failed long word holds the word that the frame names as stage C (UM30 8-27): the next opcode at 4n is stage C
//   of nothing in $A (its stage C, at PC + 2, is in the same long word); one at 4n + 2, whose PC + 2 is in the next
//   long word, perhaps on another page, takes $B, which has an address for the stages (frameOpcode030()).
// - A fetch fault in the exception processing of a bus error, address error or reset halts only for the handler's
//   first instruction word: a prefetch after it is a fault only when its word is used (UM30 8-27, 12-22). In reset
//   both halt (UM30 12-22: "the prefetch for the first instruction").
// - An MMU instruction is not run again when its last prefetch fails: it has changed the translation of its own
//   words, or searched the tables.

namespace m68k {
namespace detail {

// The next opcode, at pc_ = 4n + 2, could not be fetched: $B at the instruction boundary, kind 6 (nothing to run
// again), stacked PC the opcode. Stage C is the opcode (FC, RC), stage B the word after it (RB: not fetched)
template <int MODEL> void Core<MODEL>::frameOpcode030() {
    if (t020_.counting) finishTiming020();
    faultTiming020(2, true);
    clearFaults020();
    updateAttention();
    istate_ = 0;
    instrPc_ = pc_;
    inGroup0_ = true; // a fault on this frame halts (UM30 8-8)
    const uint16_t old = getSR();
    const uint32_t pc = pc_, stageB = pc + 2;
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(4);
    a_[7] -= FRAME_B_SIZE;
    const uint32_t sp = a_[7];
    uint16_t w[FRAME_B_SIZE / 2] = {};
    w[0x00 / 2] = old;
    w[0x02 / 2] = w[0x14 / 2] = (uint16_t)(pc >> 16);
    w[0x04 / 2] = w[0x16 / 2] = (uint16_t)pc;
    w[0x06 / 2] = formatWord(0xb, 2);
    w[0x08 / 2] = 6;
    w[0x0a / 2] = 0xb000;
    w[0x1c / 2] = old;
    w[0x24 / 2] = (uint16_t)(stageB >> 16);
    w[0x26 / 2] = (uint16_t)stageB;
    w[0x36 / 2] = (uint16_t)(FRAME_B_VERSION << 12 | packSR020(old));
    for (int i = 0; i < FRAME_B_SIZE / 2; i += 2) write<4>(sp + 2 * (uint32_t)i, (uint32_t)w[i] << 16 | w[i + 1]);
    jumpVector(read<4>(vectorAddress(2)));
    inGroup0_ = false;
    finishTiming020();
}

// RTE of that frame (its words in w, the frame off the stack): the opcode and the word after it, from the images where
// the handler cleared RC and RB, else fetched. They run in the next step
template <int MODEL> void Core<MODEL>::rteOpcode030(const uint16_t* w) {
    const uint16_t ssw = w[0x0a / 2];
    setSR(w[0]);
    const uint32_t pc = (uint32_t)w[0x14 / 2] << 16 | w[0x16 / 2];
    flowChanged();
    pc_ = pc;
    ird_ = (ssw & 0x2000) ? fetch(pc) : w[0x0c / 2];
    irc_ = (ssw & 0x1000) ? fetch(pc + 2) : w[0x0e / 2];
}

// jumpVector() in the exception processing of a bus or address error (addr is even): a fault on the long word of the
// handler's first instruction word halts, one on the next long word is deferred as any prefetch
template <int MODEL> void Core<MODEL>::handlerFetch030(uint32_t addr) {
    noteCycle(0);
    flowChanged();
    pc_ = addr;
    ird_ = fetch(addr);
    idle(2);
    inGroup0_ = false;
    irc_ = fetch(addr + 2);
}

// The last prefetch of PMOVE, PFLUSH, PLOAD and PTEST. If it fails, deferFetch020() marks the long word and ends the
// instruction here (deferMmu030()); its trace, if any, comes in rerunFetch020() (endMmu030())
template <int MODEL> void Core<MODEL>::prefetchMmu() {
    mmuDone_ = true;
    prefetch();
    mmuDone_ = false;
}

template <int MODEL> bool Core<MODEL>::deferMmu030() {
    if (!mmuDone_) return false;
    irc_ = 0; // prefetch() has moved pc_ and ird_ on already
    if (rerunDepth_) endRteUnit020(); // run by RTE of $B: its time ends here
    rerunDepth_ = 0;
    replayLeft_ = 0;
    faultMode_ = FAULT_NONE;
    imgKey_[0] = imgKey_[1] = 0;
    prefetchRerun_ = true;
    return true;
}

template <int MODEL> bool Core<MODEL>::endMmu030() {
    if (!mmuDone_) return false;
    mmuDone_ = false;
    if (t020_.counting) finishTiming020();
    if ((tflag_ || t0flag_) && traced020()) {
        beginTrace020();
        exception(9, pc_, 4);
        finishTiming020();
    }
    return true;
}

} // namespace detail
} // namespace m68k
