// The MC68030's blocks, a prototype to measure (issue #335): Core<MODEL> with MODEL == 3 (included from m68k_core.inc).
// In use only if the program gave them memory (Cpu::setBlockMemory()).

namespace m68k {
namespace detail {

// What fetchMiss020() needs of the page of addr, if its long words need no more than a look at the host's memory
template <int MODEL> void Core<MODEL>::learnCode030(uint32_t addr) {
    codeKey_ = 0;
    if ((tt0_ | tt1_) & TT_E) return;
    int waits = 0;
    unsigned cache = 0;
    const uint8_t* const p = hostCycle(addr & busMask() & ~3u, 4, fcProg(), false, waits, cache);
    if (!p || cache >> 2 == 2) return; // a burst: the general way
    codeHost_ = p - (addr & 0xfffc);
    codeWaits_ = (uint8_t)waits;
    codeFill_ = (cache & 3) != 2;
    codeKey_ = (addr >> 16) + 1 + ((uint32_t)sflag_ << 16);
}

// Step 1: a list of handlers with their rows, by the address. The handlers make their fetches
template <int MODEL> struct Core<MODEL>::Blocks030 {
    struct Uop {
        Handler fn;
        uint64_t ea, row;
        uint16_t op;
        uint8_t how, kind; // kind: 0 rows, 1: endInstr020()
    };
    enum : uint32_t { SIZE = 4096 };
    Uop u[SIZE];
    static void make(Core* c, Uop& u, uint16_t op) {
        u.op = op;
        u.fn = handlers_[index_[op]];
        const unsigned sel = (unsigned)(timeEntry_[index_[op]] >> 56);
        unsigned how = 0;
        u.kind = sel == SEL30_BCC || sel == SEL30_DBCC || !c->quickTime030(op, u.ea, u.row, how);
        u.how = (uint8_t)how;
    }
};

template <int MODEL> void Core<MODEL>::runBlocks030(uint64_t end) {
    typedef Blocks030 B;
    if (MODEL != 3) return;
    if (!blocks_) {
        static_assert(sizeof(B) + 64 <= Cpu::MIN_BLOCK_MEMORY, "");
        blocks_ = reinterpret_cast<void*>(((uintptr_t)blockMemory_ + 63) & ~(uintptr_t)63);
        for (uint32_t i = 0; i < B::SIZE; i++) B::make(this, static_cast<B*>(blocks_)->u[i], 0);
    }
    B* const b = static_cast<B*>(blocks_);
    do {
        while (cycles_ < end) {
            if (attention_ || tflag_ || t0flag_) {
                if (!execOne()) break;
                continue;
            }
            typename B::Uop& u = b->u[(pc_ >> 1) & (B::SIZE - 1)];
            const uint16_t op = ird_;
            if (u.op != op) B::make(this, u, op);
            curOp_ = op;
            beginInstr020(op);
            noTrace_ = false;
            faultPcSet_ = false;
            beginTiming020();
            t020_.op = op;
            u.fn(this, op);
            if (t020_.special || u.kind) endInstr020();
            else if (!u.ea && !t020_.data && !t020_.hits030) chargeAlone030(u.row);
            else charge030(0, u.ea, u.row, u.how);
            endStep020();
        }
    } while (runsOn((int64_t)(end - cycles_)));
}

} // namespace detail
} // namespace m68k
