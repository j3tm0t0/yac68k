// Blocks of decoded instructions of the MC68030: Core<MODEL> with MODEL == 3 (included from m68k_core.inc). Not on the
// chip; the results are the same without them. In use only if the program gave them memory (Cpu::setBlockMemory()).
//
// A block is a run of decoded instructions from a fast page: one Uop for each, a function and what it needs, with the
// times of its rows (src/m68030_timing.inc) worked out as far as they do not depend on the run. The functions call each
// other as the last thing that they do. Unlike the blocks of the 68060 (src/m68060_blocks.inc) they do not need the
// instruction cache: they work with it on or off.
//
// What makes the results the same:
// - verify(): before a block runs, each of its long words is what the pipeline would get now: the one in the emulated
//   instruction cache if it has it (stale or not), else the one in memory. A write of the block itself into its own
//   words is found by its address (codeLo_) and left to execOne(); after it, and after each call of the Bus, the block is
//   compared again (rest()). So no other write has to be noticed
// - verify() also tells which long words are not in the instruction cache (bits of f). Each Uop has the bits of those
//   that it fetches, and adds their time and wait states. They go into the emulated cache when the block is left or the
//   Bus is called, as far as they were fetched (commit()); nothing looks at it before
// - A block starts with no overlap from before (Timing020::carry 0); what there really was is taken off when it is
//   entered, and so are the wait states of a write in the tail of its instruction (B3_WROTE). put() undoes that if the
//   block is left just there
// - An operand that is not one or two bus cycles to a fast page goes through the core's read() and write(), in the state
//   that the instruction has there (open()). What a callback may change (README, "Callbacks") is looked at after it
// - Most bytes and words of such operands take one bus cycle, and call the Bus directly with only the state made that a
//   callback may see (openLean()). The rest of the state is made if that call ends with a bus error or changes something
// - All that is not done here (another instruction, a write into the block, ...) goes through execOne(), from the exact
//   state before the instruction (put()): step()
// - run() ends before the first instruction that would start at its end or later: each Uop looks. What the saved state has
//   of the last instruction is worked out then (lastOf())

#if defined(__has_cpp_attribute) && defined(__clang__) &&                                                              \
    (defined(__x86_64__) || defined(_M_X64) || defined(__aarch64__) || defined(_M_ARM64))
#if __has_cpp_attribute(clang::musttail)
#define B3_TAIL [[clang::musttail]] return
#define B3_ALWAYS_TAIL
#endif
#endif
#ifndef B3_TAIL
#define B3_TAIL return
#endif
#if !defined(B3_ALWAYS_TAIL) && defined(_MSC_VER) && !defined(__clang__)
extern "C" void* _AddressOfReturnAddress(void); // (as in intrin.h)
#pragma intrinsic(_AddressOfReturnAddress)
#endif
// deep() in the macros below, where the calls can stay on the stack. Without optimization the functions have large frames:
// it is asked after every instruction then
#ifdef B3_ALWAYS_TAIL
#define B3_OR_DEEP
#define B3_LEAVE_LEARNT
#else
#define B3_OR_DEEP || deep(b)
#define B3_LEAVE_LEARNT                                                                                                \
    if (deep(b)) B3_TAIL atEnd(B3_PASS)
#endif
#if !defined(B3_ALWAYS_TAIL) && ((defined(__GNUC__) && !defined(__OPTIMIZE__)) || defined(_DEBUG))
#define B3_OR_DEEP_NEXT || deep(b)
#define B3_LEAVE_DEEP                                                                                                  \
    if (deep(b)) B3_TAIL atEnd(B3_PASS)
#else
#define B3_OR_DEEP_NEXT
#define B3_LEAVE_DEEP
#endif
#define B3_ARGS Core *c, const Uop *u, uint64_t cyc, uint64_t end, Blocks030 *b, uint64_t f
#define B3_PASS c, u, cyc, end, b, f
#define B3_ENTER                                                                                                       \
    if (YAC68K_UNLIKELY(cyc >= end)) B3_TAIL atEnd(B3_PASS)
#define B3_SLOW                                                                                                        \
    do {                                                                                                               \
        B3_TAIL step(B3_PASS);                                                                                         \
    } while (0)
#define B3_NEXT(time)                                                                                                  \
    do {                                                                                                               \
        cyc += (uint64_t)(time);                                                                                       \
        u++;                                                                                                           \
        B3_LEAVE_DEEP;                                                                                                 \
        B3_TAIL u->fn(B3_PASS);                                                                                        \
    } while (0)
// The end of an instruction whose tail grows by w, the wait states of its last write
#define B3_WROTE(time, w)                                                                                              \
    do {                                                                                                               \
        cyc += (uint64_t)(time);                                                                                       \
        b->late_ = (uint32_t)(w);                                                                                      \
        const unsigned over = u->nh < (unsigned)(w) ? u->nh : (unsigned)(w);                                           \
        u++;                                                                                                           \
        if (YAC68K_UNLIKELY(cyc >= end) B3_OR_DEEP_NEXT) {                                                             \
            cyc -= over;                                                                                               \
            B3_TAIL atEnd(B3_PASS);                                                                                    \
        }                                                                                                              \
        cyc -= over;                                                                                                   \
        B3_TAIL u->fn(B3_PASS);                                                                                        \
    } while (0)
// Before something else is done about the access at a: what is known of its page, and once more. Nothing has changed since
// the start of the instruction, and each page is new, so it ends
#define B3_LEARN(a, what)                                                                                              \
    do {                                                                                                               \
        if (YAC68K_UNLIKELY(b->learn(c, a, what))) {                                                                   \
            B3_LEAVE_LEARNT;                                                                                           \
            B3_TAIL u->fn(B3_PASS);                                                                                    \
        }                                                                                                              \
    } while (0)

namespace m68k {
namespace detail {

template <int MODEL> struct Core<MODEL>::Blocks030 : BlockHead {
    struct Uop;
    typedef void (*Fn)(B3_ARGS);
    struct alignas(8) Uop {
        Fn fn;
        uint32_t imm;  // a constant, displacement or address of the source; a branch: its target
        uint32_t imm2; // of the destination; a branch and the end of a block: the block there, as offset (0: not known)
        uint8_t rs, rd, xs, xd; // registers 0-15 (Dn, An); index registers: bits 3-0 Rn, 4 long, 6-5 scale
        // Its time without a fetch from the Bus, and more with one (reads: the no-cache case less the other)
        uint8_t clk, x;
        uint8_t hop, tail; // reads: the head of the operation and the tail of the operand's part
        // Reads: clk if the data cache has it, and the overlap in the instruction then. Others: x of 2 fetches
        uint8_t hit, over;
        uint8_t top, nh;  // the tail that it leaves; how much more of it the next one can overlap (STATIC: never more)
        uint8_t sh, mask; // the bits in f of the long words that it fetches: from sh on, mask (31, 0: none)
        uint8_t dv, m;    // x is for 1 << dv fetches; 1: the operand is in program space
    };
    enum : uint8_t { STATIC = 0xff };
    static_assert(sizeof(void*) > 8 || sizeof(Uop) <= 32, "small Uops");
    enum { MAXI = 16, MAXL = 12, TABLE = 4096, SEEN = 16384 };
    // Without B3_ALWAYS_TAIL the calls may stay on the stack. deep(): there are STACK bytes of them, so the block has to be
    // left; run() goes on with it at once. Asked wherever the way through the blocks can come by again, and after what
    // takes much stack, also before an instruction begins again (B3_LEARN: up to three times for TRAP). So from one time to
    // the next it is at most the instructions of one block, each once.
    // run() cannot stand still by that, however small STACK is: where it is asked an instruction has ended, or a page is
    // known that was not.
    // The stack has to grow to lower addresses.
    // (GCC makes no jump of the last call of a function that has the address of a parameter: f goes by value to what is
    // not inlined, and no struct comes back in memory)
#ifdef B3_ALWAYS_TAIL
    static YAC68K_ALWAYS_INLINE void bottom(Blocks030*) {}
    static YAC68K_ALWAYS_INLINE bool deep(const Blocks030*) { return false; }
#else
    static constexpr uintptr_t STACK = UINTPTR_MAX > 0xffffffff ? 48 * 1024 : 4 * 1024;
    static YAC68K_ALWAYS_INLINE uintptr_t
    frame() { // (not the address of a variable: a sanitizer can have it elsewhere)
#if defined(__GNUC__) || defined(__clang__)
        return (uintptr_t)__builtin_frame_address(0);
#elif defined(_MSC_VER)
        return (uintptr_t)_AddressOfReturnAddress();
#else
        volatile char here;
        return (uintptr_t)&here;
#endif
    }
    static YAC68K_ALWAYS_INLINE void bottom(Blocks030* b) {
        const uintptr_t at = frame();
        b->low_ = at > STACK ? at - STACK : 0;
    }
    static YAC68K_ALWAYS_INLINE bool deep(const Blocks030* b) { return YAC68K_UNLIKELY(frame() < b->low_); }
#endif
    // Its long words as numbers follow it, from the start of its first line of 16 bytes on and to the end of its last one,
    // then the Uops, then two bytes for each: its first word, its head
    struct alignas(8) Block {
        uint32_t key;   // its address | S
        uint32_t next;  // the next one at the same place of the table
        uint32_t gen;   // gen_ when all of its long words were found in the instruction cache
        uint16_t want;  // bit k: long word k is one of the block
        uint16_t entry; // the bits of the long words that a jump to it fetches
        // Uops, without the last one, which leaves it (fall()) if there is one; the end of its long words
        uint8_t n, longs;
        uint8_t first; // the word in the line where it starts
        uint8_t h0;    // the head of the first instruction
        uint8_t fails;
        uint8_t ops; // where the Uops are, in 8 bytes
        // For step() and rows(). Bit i: instruction i goes through the core, or did so the last time (core); it is a jump,
        // or `fall`, and leads to one that does (back); it is for the core when it comes in a row (row); it goes through the
        // core and so does the next one (run); that is all that is known of what comes after it, and that a jump leads there
        // (once). age: fresh()
        uint16_t core, run, once, age;
        uint32_t back, row;
        const uint32_t* code() const { return reinterpret_cast<const uint32_t*>(this + 1); }
        const Uop* uops() const {
            return reinterpret_cast<const Uop*>(reinterpret_cast<const char*>(this) + 8 * (size_t)ops);
        }
        unsigned at(unsigned i) const { return reinterpret_cast<const uint8_t*>(uops() + n + 1)[2 * i]; }
        unsigned hd(unsigned i) const { return reinterpret_cast<const uint8_t*>(uops() + n + 1)[2 * i + 1]; }
        uint32_t val(unsigned k) const { return code()[k]; }
        unsigned lead() const { return first >> 1; }
    };
    struct Page { // of 64 KB
        uint8_t* host = nullptr;
        uint8_t w[3] = {}; // the wait states of 1, 2, 4 bytes, with the clock of an asynchronous cycle
        uint8_t kind = 0;  // NO_FILL: not cachable, BURST: termination 2. 0: nobody has asked yet (learn())
    };
    // DIRECT: no fast page, but its class has a port width. A byte or aligned word that the port takes in one cycle is
    // one call of the Bus then, with the wait states w (MORE: not that way, more than one cycle or very many wait states)
    enum : uint8_t { NO_FILL = 1, BURST = 2, KNOWN = 4, DIRECT = 8 };
    enum : uint8_t { MORE = 255 };
    enum { READ, WRITE, FETCH };
    // f: from bit 32 the wait states of a fetch, then these
    enum : uint64_t { DATA = (uint64_t)1 << 40, FILL = (uint64_t)1 << 41 };

    Page *rp_, *wp_; // of the current S
    uint32_t late_;  // the wait states of the last write; at resumed_: the tail there
    const Uop* resumed_;
    uintptr_t codeLo_, codeLen_; // where a write is one to the block's words (codeLen_ 0: it runs from the cache)
    Block* cur_;
    uint64_t bits_; // of f, without the misses
    uint32_t gen_, fc_;
    uint32_t codeKey_; // the page of cur_ (and S), 0: none
    const uint8_t* codeHost_;
    uint32_t miss_; // the long words of cur_ that are not in the cache, when it was looked at last
    uint8_t odd_;
    uint8_t mode_, to_; // of the operand for rdBus(), stBus(); mmBus()
    // The call of the Bus that is running, for restOf()
    struct Call {
        const Uop* u;
        uint64_t cyc, f;  // before it
        uint32_t a, v;    // its address; a write: the value
        uint32_t *an, by; // the address register that has changed (or nullptr), and by how much
        uint32_t read;    // the operand read before a write
        uint8_t size, w;  // the wait states
        bool write, both; // both: it follows a read, with
        uint8_t w0, hit;  // these wait states, or a hit in the data cache (1)
    } call_;
    uint32_t value_, a_, to2_; // for them too: the value to write, the address, mmBus(): that of the write
    const Uop* rest_;          // the one in cur_ before which the last run() ended, or nullptr
    uint64_t leftAt_;          // the clock then: if it is another at the next run(), step() may have fetched something
    // The last instruction before resumed_ and its block. 0: the core did it; bit 0: it is just before, not a jump
    uintptr_t from_;
    const Block* fromBlock_;
    bool icache_;
    // config()
    uint32_t cacr_;
    uint8_t s_, disabled_;
    Uop* linkAt_;
    uintptr_t low_; // deep()
    char *arena_, *free_, *top_;
    Block nowhere_;
    // The least time between two times that the memory is given up, by its size. To make a block takes the host as long as
    // some hundred clocks of the 68030
    enum { CLOCKS_A_BYTE = 16 };
    uint64_t emptyAt_; // the clock at the last time
    bool full_;        // no blocks are made
    bool away_;        // the last look found that there can be no block for this page, or with this state of the CPU
    uint32_t alone_;   // the instructions that rows() has left to the core
    uint32_t turn_, need_; // many()
    // Where the last run() ended among instructions for the core. loopLength_: in a loop of so many; or left_: before so many
    // of a row. start_: where the last jump back has led to, count_ of them ago
    uint32_t loopAt_, loopLength_, left_, start_, count_;
    uint32_t table_[TABLE];
    uint8_t seen_[SEEN];
    Page pages_[2][3][FAST_PAGES]; // S; read, write, instruction fetch

    static void make(Blocks030* b) {
        static_assert(2 * 64 + sizeof(Blocks030) + 64 * 1024 <= Cpu::MIN_BLOCK_MEMORY,
                      "MIN_BLOCK_MEMORY has to be enough");
        b->arena_ = reinterpret_cast<char*>(((uintptr_t)(b + 1) + 63) & ~(uintptr_t)63);
        b->top_ = reinterpret_cast<char*>(b) + b->size;
        b->gen_ = ~0u - 1000; // (so that each program comes to the end of the numbers: newGen())
        b->cacr_ = 0;
        b->disabled_ = 0;
        b->leftAt_ = 0;
        b->emptyAt_ = 0;
        b->full_ = false;
        b->away_ = false;
        b->alone_ = 0;
        b->turn_ = 0;
        b->need_ = LONG;
        b->loopAt_ = 1; // (no instruction is there)
        b->loopLength_ = b->left_ = b->count_ = 0;
        b->start_ = 1;
        b->s_ = 2;
        b->nowhere_ = Block();
        b->nowhere_.key = ~0u;
        b->drop();
        b->made = true;
    }
    // The memory is full: all of it is given up, but not so often that the program is slower than without. If it was filled
    // in a short time, the blocks that are there stay in use for a while, and the core does the rest
    bool room(const Core* c) {
        full_ = c->cycles_ - emptyAt_ < (uint64_t)(top_ - arena_) * CLOCKS_A_BYTE;
        if (full_) return false;
        drop();
        emptyAt_ = c->cycles_;
        return true;
    }
    void drop() {
        rest_ = nullptr;
        free_ = arena_;
        linkAt_ = nullptr;
        cur_ = nullptr;
        for (int i = 0; i < TABLE; i++) table_[i] = nowhere();
        for (int i = 0; i < SEEN; i++) seen_[i] = 0;
    }
    // The instruction cache may have changed. The numbers begin again after 32 bits: no block may keep one from before
    YAC68K_ALWAYS_INLINE void newGen() {
        if (YAC68K_UNLIKELY(!++gen_)) firstGen();
    }
    YAC68K_NOINLINE void firstGen() {
        gen_ = 1;
        for (int i = 0; i < TABLE; i++)
            for (Block* n = block(table_[i]); n->next; n = block(n->next)) n->gen = 0;
    }
    YAC68K_ALWAYS_INLINE Block* block(uint32_t offset) {
        return reinterpret_cast<Block*>(reinterpret_cast<char*>(this) + offset);
    }
    uint32_t nowhere() { return (uint32_t)(reinterpret_cast<char*>(&nowhere_) - reinterpret_cast<char*>(this)); }
    static YAC68K_ALWAYS_INLINE uint32_t& R(Core* c, unsigned i) { // d_ and a_ follow each other in *c
        static_assert(offsetof(CpuCore, a_) == offsetof(CpuCore, d_) + 8 * 4, "a_ has to follow d_");
        char* const p = reinterpret_cast<char*>(c);
        return *reinterpret_cast<uint32_t*>(p + (reinterpret_cast<char*>(c->d_) - p) + 4 * (size_t)i);
    }

    // ------------------------------------------------ the state of the CPU and of the memory map

    YAC68K_NOINLINE bool newConfig(Core* c) {
        if (changes == ALL) {
            for (int k = 0; k < 2 * 3 * FAST_PAGES; k++)
                pages_[k / (3 * FAST_PAGES)][k / FAST_PAGES % 3][k % FAST_PAGES] = Page();
        } else {
            for (int k = 0; k < changes; k++)
                for (int w = 0; w < 3; w++) pages_[changed[k] >> 8][w][changed[k] & 255] = Page();
        }
        changes = 0;
        cacheChanged = false;
        s_ = c->sflag_;
        cacr_ = c->cacr_;
        disabled_ = c->cacheDisabled_;
        rp_ = pages_[s_][0];
        wp_ = pages_[s_][1];
        fc_ = (uint32_t)c->fcData();
        icache_ = (cacr_ & 1) && !disabled_;
        odd_ = cacr_ & CACR_FD ? 7 : cacr_ & CACR_DBE ? NO_FILL | BURST : NO_FILL;
        codeKey_ = 0;
        bits_ = 0;
        newGen();
        return true;
    }
    YAC68K_ALWAYS_INLINE bool same(const Core* c) const {
        return (changes | (uint8_t)cacheChanged | (cacr_ ^ c->cacr_) | (uint32_t)(s_ ^ (uint8_t)c->sflag_) |
                (uint32_t)(disabled_ ^ (uint8_t)c->cacheDisabled_)) == 0;
    }
    static YAC68K_ALWAYS_INLINE bool busy(const Core* c) {
        return c->attention_ || c->tflag_ || c->t0flag_ || c->fetchHook_ || c->atcBad_ ||
               (c->tc_ & TC_E) || ((c->tt0_ | c->tt1_) & TT_E);
    }
    // The page of an access that is not done here: true if that was only because nobody had asked for it yet
    YAC68K_ALWAYS_INLINE bool learn(Core* c, uint32_t a, int what) {
        return !(a >> 24) && !pages_[s_][what][a >> 16].kind && ask(c, a >> 16, what);
    }
    YAC68K_NOINLINE bool ask(Core* c, uint32_t page, int what) {
        Page p;
        p.kind = KNOWN;
        for (int n = 0; n < 3; n++) {
            int waits = 0;
            unsigned cache = 0;
            p.host = c->hostCycle(page << 16, 1 << n, what == FETCH ? c->fcProg() : c->fcData(), what == WRITE, waits,
                                  cache);
            if (!p.host) {
                if (what != FETCH) busPage(c, page, what, p);
                break;
            }
            if (waits > 250) {
                p.host = nullptr;
                break;
            }
            p.w[n] = (uint8_t)waits;
            p.kind = (uint8_t)(KNOWN | ((cache & 3) == 2 ? NO_FILL : 0) | (cache >> 2 == 2 ? BURST : 0));
        }
        pages_[s_][what][page] = p;
        return p.host != nullptr;
    }
    // A page without fast memory
    static void busPage(const Core* c, uint32_t page, int what, Page& p) {
        CycleClass k;
        if (c->cyclePage(page << 16, c->fcData(), what == WRITE, k) || !k.width) return;
        p.kind = (uint8_t)(KNOWN | DIRECT | (k.inhibit == 2 ? NO_FILL : 0));
        for (int n = 0; n < 2; n++) {
            const int w = k.waits[(what == WRITE ? 3 : 0) + n] + (k.termination == 0 ? 1 : 0); // (as in cycle030())
            p.w[n] = w < 250 && 8 << n <= k.width ? (uint8_t)w : (uint8_t)MORE;
        }
    }
    YAC68K_NOINLINE bool newPage(Core* c, uint32_t pc) {
        away_ = true;
        if (pc >> 24) return false;
        (void)learn(c, pc, FETCH);
        const Page& p = pages_[s_][FETCH][pc >> 16];
        if (!p.host || (p.kind & BURST)) return false; // a burst: the general way
        away_ = false;
        codeKey_ = (pc >> 16) + 1 + ((uint32_t)s_ << 16);
        codeHost_ = p.host;
        bits_ = (uint64_t)p.w[2] << 32 | (c->dataCacheOn() ? (uint64_t)DATA : 0) |
                (icache_ && !(p.kind & NO_FILL) && !(cacr_ & 2) ? (uint64_t)FILL : 0);
        return true;
    }

    // ------------------------------------------------ the words of a block

    static YAC68K_ALWAYS_INLINE uint32_t long32(const uint8_t* p) {
        return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    }
    // Two long words at once: as numbers in memory; from big-endian memory; those of bits 0 and 1 of m
    static YAC68K_ALWAYS_INLINE uint64_t two(const uint32_t* p) {
        uint64_t x;
        YAC68K_MEMCPY(&x, p, 8);
        return x;
    }
#if defined(__GNUC__) && defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    static YAC68K_ALWAYS_INLINE uint64_t two(const uint8_t* p) {
        uint64_t x;
        YAC68K_MEMCPY(&x, p, 8);
        x = __builtin_bswap64(x);
        return x >> 32 | x << 32;
    }
    static YAC68K_ALWAYS_INLINE uint64_t both(unsigned m) {
        return (0 - (uint64_t)(m & 1)) >> 32 | (0 - (uint64_t)(m >> 1 & 1)) << 32;
    }
#else
    static uint64_t two(const uint8_t* p) {
        const uint32_t x[2] = {long32(p), long32(p + 4)};
        return two(x);
    }
    static uint64_t both(unsigned m) {
        const uint32_t x[2] = {0 - (m & 1), 0 - (m >> 1 & 1)};
        return two(x);
    }
#endif
    // Whether the memory has the long words of n
    static YAC68K_ALWAYS_INLINE bool equal(const uint8_t* p, const Block* n) {
        const uint32_t* q = n->code();
        uint64_t d = 0;
        for (unsigned w = n->want; w; w >>= 4, p += 16, q += 4)
            d |= ((two(p) ^ two(q)) & both(w)) | ((two(p + 8) ^ two(q + 2)) & both(w >> 2));
        return d == 0;
    }
    // The cache is on and may not have all of n: the long words that it does not have, or ~0 if words differ. host: its
    // first line in memory. Without branches that depend on the state of the cache
    YAC68K_NOINLINE uint64_t verifyCached(Core* c, Block* n, const uint8_t* host) {
        DirectCache<16, 4>& i = c->cache_.c030.inst;
        const uint32_t s = n->key & 1;
        const uint32_t* q = n->code();
        const uint64_t valid = i.valid;
        uint32_t a = n->key & ~15u;
        unsigned in = 0;
        uint64_t d = 0;
        for (unsigned l = 0, w = n->want; w; l += 4, w >>= 4, a += 16, host += 16, q += 4) {
            const unsigned line = (a >> 4) & 15;
            const unsigned v = i.tag[line] == ((a & ~0xffu) | s) ? (unsigned)(valid >> (4 * line)) & 15 : 0;
            const uint32_t* const data = &i.data[4 * line];
            const uint64_t x = two(host), y = two(host + 8);
            in |= v << l;
            d |= ((x ^ ((x ^ two(data)) & both(v))) ^ two(q)) & both(w);
            d |= ((y ^ ((y ^ two(data + 2)) & both(v >> 2))) ^ two(q + 2)) & both(w >> 2);
        }
        if (d) return ~(uint64_t)0;
        const uint32_t miss = n->want & ~in;
        if (!miss) n->gen = gen_;
        return miss;
    }
    // Whether the pipeline would get the words of n; the bits of f for it
    YAC68K_ALWAYS_INLINE bool verify(Core* c, Block* n, uint64_t& f) {
        const uint32_t page = (n->key >> 16) + 1 + ((uint32_t)s_ << 16);
        if (YAC68K_UNLIKELY(codeKey_ != page) && !newPage(c, n->key)) return false;
        if (YAC68K_LIKELY(n->gen == gen_)) {
            f = bits_;
            miss_ = 0;
            codeLen_ = 0;
            return true;
        }
        const uint8_t* const host = codeHost_ + (n->key & 0xfff0);
        codeLo_ = (uintptr_t)host + 4 * (uintptr_t)n->lead() - 3;
        codeLen_ = 4 * (uintptr_t)(n->longs - n->lead()) + 3;
        if (icache_) {
            const uint64_t miss = verifyCached(c, n, host);
            if (miss == ~(uint64_t)0) return false;
            if (!miss) codeLen_ = 0;
            miss_ = (uint32_t)miss;
            f = bits_ | miss;
            return true;
        }
        if (!equal(host, n)) {
            return false;
        }
        miss_ = n->want;
        f = bits_ | miss_;
        return true;
    }
    // The long words of the block up to number `reach` that were not in the cache have been fetched
    YAC68K_ALWAYS_INLINE void commit(Core* c, const Block* n, uint64_t f, unsigned reach) {
        uint32_t m = (uint32_t)f & ((2u << reach) - 1);
        if ((f & FILL) && m) fill(c, n, m);
    }
    YAC68K_NOINLINE void fill(Core* c, const Block* n, uint32_t m) {
        DirectCache<16, 4>& i = c->cache_.c030.inst;
        const uint32_t s = n->key & 1;
        const uint32_t* q = n->code();
        uint64_t valid = i.valid;
        uint32_t a = n->key & ~15u;
        for (; m; m >>= 4, a += 16, q += 4) {
            const unsigned line = (a >> 4) & 15, w = m & 15;
            const uint32_t tag = (a & ~0xffu) | s, old = i.tag[line];
            uint32_t* const data = &i.data[4 * line];
            const uint64_t x = two(data), y = two(data + 2);
            const uint64_t xx = x ^ ((x ^ two(q)) & both(w)), yy = y ^ ((y ^ two(q + 2)) & both(w >> 2));
            YAC68K_MEMCPY(data, &xx, 8);
            YAC68K_MEMCPY(data + 2, &yy, 8);
            i.tag[line] = w ? tag : old;
            const uint64_t lose = w && old != tag ? 15 : 0;
            valid = (valid & ~(lose << (4 * line))) | (uint64_t)w << (4 * line);
        }
        i.valid = valid;
        newGen();
    }
    static YAC68K_ALWAYS_INLINE unsigned longOf(const Block* n, unsigned word) { return (word + n->first) >> 1; }
    static YAC68K_ALWAYS_INLINE uint16_t word(const Block* n, unsigned w) {
        const unsigned i = w + n->first;
        return (uint16_t)(i & 1 ? n->val(i >> 1) : n->val(i >> 1) >> 16);
    }

    // ------------------------------------------------ leaving

    // The tail that the instruction before u has left, and what has been taken off the time for it
    YAC68K_ALWAYS_INLINE unsigned carryAt(const Block* n, const Uop* u, unsigned& over) const {
        const unsigned i = (unsigned)(u - n->uops());
        const unsigned folded = i ? n->uops()[i - 1].top : 0;
        over = 0;
        if (u == resumed_) {
            const unsigned h = n->hd((unsigned)(i));
            over = (h < late_ ? h : late_) - (h < folded ? h : folded);
            return late_;
        }
        if (n->uops()[i - 1].nh == STATIC) return folded;
        over = n->uops()[i - 1].nh < late_ ? n->uops()[i - 1].nh : late_;
        const unsigned t = folded + late_;
        return t < 255 ? t : 255;
    }
    // The state of the CPU before the instruction of u
    static YAC68K_NOINLINE void put(B3_ARGS) {
        (void)end;
        const Block* const n = b->cur_;
        const unsigned i = (unsigned)(u - n->uops()), a = n->at((unsigned)(i));
        unsigned over;
        c->t020_.carry = (uint8_t)b->carryAt(n, u, over);
        c->cycles_ = cyc + (uint64_t)(int64_t)(int)over;
        c->pc_ = (n->key & ~1u) + 2 * a;
        c->ird_ = word(n, a);
        c->irc_ = word(n, a + 1);
        c->holdKey_ = ((c->pc_ + 2) & ~3u) | HOLD_VALID | (n->key & 1);
        c->holdData_ = n->val(longOf(n, a + 1));
        b->commit(c, n, f, longOf(n, a + 1));
    }
    static YAC68K_NOINLINE void atEnd(B3_ARGS) {
        put(B3_PASS);
        before(c, b, u);
        b->rest_ = u;
    }
    // What the saved state has of the last instruction, the one before u: curOp_ and faultPc_
    static void before(Core* c, const Blocks030* b, const Uop* u) {
        if (u != b->resumed_) lastOf(c, b->cur_, u - 1, false);
        else if (b->from_)
            lastOf(c, b->fromBlock_, reinterpret_cast<const Uop*>(b->from_ & ~(uintptr_t)1), !(b->from_ & 1));
    }
    // u: the last instruction; jumped: it went to pc_. As its function in m68k_ops.inc leaves them
    static YAC68K_NOINLINE void lastOf(Core* c, const Block* n, const Uop* u, bool jumped) {
        const unsigned i = (unsigned)(u - n->uops()), a = n->at(i), op = word(n, a), line = op >> 12;
        const unsigned mode = op >> 3 & 7, reg = op & 7, sz = op >> 6 & 3;
        const uint32_t pc = (n->key & ~1u) + 2 * a;
        c->curOp_ = (uint16_t)op;
        c->faultPcSet_ = false;
        const uint64_t none = ~(uint64_t)0;
        uint64_t at = jumped ? pc + 2 : none;
        const bool special = (op & 0xffc0) == 0x4e40, bits = line == 0 && ((op & 0x100) || (op & 0xf00) == 0x800);
        const bool movem = (op & 0xfb80) == 0x4880 && mode >= 2;
        if (line == 6) {
            if ((op & 0xf00) == 0x100) at = c->pc_;
        } else if (line == 5 && sz == 3) { // DBcc
            at = jumped || !c->cond(op >> 8 & 15) ? pc + 4 : none;
        } else if (special) {
            if ((op & 0xf8) == 0x58) at = pc + 4; // UNLK
            if ((op & 0xf0) == 0x40) at = c->pc_; // TRAP
        } else if (line != 7 && line != 14) {
            // The words of the instruction before those of the effective address
            const unsigned first = movem ? 1 : line || (op & 0x100) ? 0 : !bits && sz == 2 ? 2 : 1;
            const bool offset = mode == 5 || mode == 6 || (mode == 7 && (reg == 2 || reg == 3));
            const unsigned length = offset || (mode == 7 && reg == 0) ? 1 : mode == 7 && reg == 1 ? 2 : 0;
            const uint32_t end = pc + 2 * (first + length);
            const bool isLong =
                line == 2 ||
                (line >= 4 && !bits && (sz == 3 ? (line & 7) != 0 && (line & 7) != 4 && (op & 0x100) : sz == 2)) ||
                (line == 0 && !bits && sz == 2);
            if (offset) at = end;
            if (mode == 4 && !isLong) at = end + 4;
            if (movem) at = end + 4;
            if ((op & 0xffc0) == 0x4e80) at = end + 2;                          // JSR
            if ((op & 0xffc0) == 0x4ec0 && !offset) at = end + 2;               // JMP
            if ((op & 0xffc0) == 0x4840 && !(mode == 7 && reg <= 1)) at = none; // PEA
            if (line >= 1 && line <= 3) {
                const unsigned to = op >> 6 & 7;
                const unsigned words = mode == 7 && reg == 4 ? (line == 2 ? 2 : 1) : length;
                if (to == 2 || to == 3) at = pc + 2 * words + 4;
                else if (to >= 4)
                    at = none;
                if (to == 4 && line != 2) c->curOp_ = word(n, n->at(i + 1));
            }
        }
        if (at != none) c->setFaultPc((uint32_t)at);
    }
    static void other(B3_ARGS) { // an instruction that is not done here
        if (YAC68K_UNLIKELY(cyc >= end)) B3_TAIL atEnd(B3_PASS);
        B3_TAIL step(B3_PASS);
    }
    static YAC68K_NOINLINE void stepCore(Core* c) {
        c->blocks_->slow = nullptr;
        c->execOne();
    }
    // To leave a block for the core and to come back takes the host about as long as it wins with two or three instructions
    // in the block. So rows() leaves the next instructions to the core too while they are its own, or a single other one
    // stands between two of them. Only that is taken from the marks: the core executes what is there, as without blocks
    enum { FORGET = 4096 };
    // The marks of n as they are to be used now. From time to time only those stay that always hold: the operand of an
    // instruction can be somewhere else by then
    YAC68K_ALWAYS_INLINE void fresh(Block* n) {
        if (YAC68K_UNLIKELY(n->age != (uint16_t)(alone_ / FORGET))) forget(n);
    }
    YAC68K_NOINLINE void forget(Block* n) {
        n->age = (uint16_t)(alone_ / FORGET);
        n->core = 0;
        n->back = 0;
        const Uop* const us = n->uops();
        for (unsigned i = 0; i <= n->n; i++) {
            if (us[i].fn == &other) {
                n->core = (uint16_t)(n->core | 1u << i);
            } else if (us[i].fn == &fall || isJump(word(n, n->at(i)))) {
                const Block* const o = us[i].imm2 <= MAXI ? n : block(us[i].imm2);
                if (o != &nowhere_ && o->uops()[us[i].imm2 <= MAXI ? us[i].imm2 : 0].fn == &other) n->back |= 1u << i;
            }
        }
        marked(n);
    }
    // Whether imm2 is where it goes
    static bool isJump(unsigned op) {
        return (op & 0xf0f8) == 0x50c8 || (op >> 12 == 6 && (op >> 8 & 15) != 1) || (op & 0xffc0) == 0x4ec0;
    }
    static void marked(Block* n) {
        const uint32_t to = n->core | n->back, falls = n->uops()[n->n].fn == &fall ? 1u << n->n : 0;
        n->run = (uint16_t)((n->core | (n->back & falls)) >> 1 | n->core >> 2);
        n->once = (uint16_t)(to >> 1 & ~(uint32_t)n->run);
        n->row = (to | (to >> 1 & (uint32_t)n->core << 1)) & ~falls;
    }
    // Instruction i of n has gone through the core, and nobody knew that it would
    static YAC68K_NOINLINE void note(Blocks030* b, Block* n, unsigned i) {
        b->fresh(n);
        n->core = (uint16_t)(n->core | 1u << i);
        for (unsigned j = 0; j < n->n; j++) // the branches to it
            if (n->uops()[j].imm2 == i && n->uops()[j].fn != &other && isJump(word(n, n->at(j)))) n->back |= 1u << j;
        marked(n);
        b->led(n->uops() + i);
    }
    // The jump, or the end of a block, that led to u, which is for the core
    YAC68K_ALWAYS_INLINE void led(const Uop* u) {
        if (u == resumed_ && from_)
            leads(const_cast<Block*>(fromBlock_), reinterpret_cast<const Uop*>(from_ & ~(uintptr_t)1) + (from_ & 1));
    }
    static void leads(Block* n, const Uop* u) {
        const uint32_t bit = 1u << (u - n->uops());
        if (n->back & bit) return;
        n->back |= bit;
        marked(n);
    }
    // u is for the core, and the jump after it leads to one more: true if to go on in rows() is likely to win, in a loop
    // that has had some turns already, fewer if the last one was long
    enum { SHORT = 4, LONG = 32 };
    YAC68K_ALWAYS_INLINE bool many(const Uop* u) {
        if (u == resumed_ && !(from_ & 1)) {
            if (from_) return ++turn_ >= need_;
            const Block* const n = cur_;
            return loopAt_ ==
                   (n->key & ~1u) + 2 * n->at((unsigned)(u - n->uops())); // (rows() at the end of the last run)
        }
        turn_ = 0;
        return false;
    }
    // How many of them there are from number i on
    static YAC68K_ALWAYS_INLINE unsigned row(const Block* n, unsigned i) {
        const uint32_t m = ~((n->row | (n->core >> 1 & 1u << i)) >> i); // (its lowest bit: the end)
        unsigned k = 0;
        for (unsigned s = 16; s; s >>= 1)
            if (!(m >> k & ((1u << s) - 1))) k += s;
        return k;
    }
    // k instructions through the core: how many it did. on: false if the run ends here. changed: the instruction cache may
    // be another one
    static YAC68K_NOINLINE unsigned alone(Core* c, uint64_t end, unsigned k, bool& on, unsigned& changed) {
        c->blocks_->slow = nullptr;
        unsigned x = 0, left = k;
        bool go;
        do {
            go = c->execOne();
            x |= c->t020_.fetchLongs | c->t020_.special;
        } while (--left && go && c->cycles_ < end);
        changed |= x;
        on = go && c->cycles_ < end;
        return k - left;
    }
    // A loop of k instructions, from any of them on. The first turn counts them; the next ones are as long as it was, so that
    // only the clock is looked at. If the run ends in the loop, the next one goes on here
    static YAC68K_NOINLINE bool around(Core* c, Blocks030* b, uint64_t end, unsigned k) {
        const uint32_t was = b->alone_ / FORGET, pc = c->pc_;
        const uint64_t from = c->cycles_;
        bool on;
        unsigned changed = 0, done = alone(c, end, k, on, changed);
        if (on && c->pc_ == pc) {
            uint64_t time = c->cycles_ - from;
            bool go;
            do {
                const uint64_t stop = end - c->cycles_ < time ? end : c->cycles_ + time;
                do go = c->execOne();
                while (go && c->cycles_ < stop);
                done += k;
                if (k < 8 && done >= 64) k *= 2, time *= 2; // a short one: not each turn is looked at
            } while (go && c->cycles_ < end && c->pc_ == pc && done < FORGET);
            on = go && c->cycles_ < end;
        }
        b->alone_ += done;
        b->loopLength_ = on || was != b->alone_ / FORGET ? 0 : k;
        b->loopAt_ = c->pc_;
        b->start_ = 1;
        return on;
    }
    // After a jump back. If the last one led there too, this is a loop
    static YAC68K_NOINLINE bool turned(Core* c, Blocks030* b, uint64_t end, bool on, unsigned& changed) {
        if (c->pc_ == b->start_) {
            if (on) {
                const uint32_t was = b->alone_;
                on = around(c, b, end, b->count_);
                b->need_ = !on || b->alone_ - was >= 64 ? SHORT : LONG;
                changed = 1;
            } else {
                b->loopLength_ = b->count_;
            }
        }
        b->start_ = c->pc_;
        b->count_ = 0;
        return on;
    }
    // A new run() where the last one ended
    static YAC68K_NOINLINE void again(Core* c, Blocks030* b, uint64_t end) {
        const uint32_t loop = b->loopLength_, k = b->left_, pc = c->pc_;
        b->loopLength_ = b->left_ = 0;
        if (loop) {
            (void)around(c, b, end, loop);
            b->newGen();
        }
        if (loop || !k) return;
        bool on;
        unsigned changed = 0;
        const unsigned done = alone(c, end, k, on, changed);
        b->alone_ += done;
        b->count_ += done;
        b->left_ = k - done;
        if (done == k && c->pc_ <= pc) (void)turned(c, b, end, on, changed);
        b->loopAt_ = c->pc_;
        if (changed) b->newGen();
    }
    static YAC68K_NOINLINE void rows(B3_ARGS) {
        Block* n = b->cur_;
        unsigned i = (unsigned)(u - n->uops());
        b->led(u);
        put(B3_PASS);
        if (c->pc_ != b->loopAt_) b->start_ = 1;
        unsigned changed = 0;
        bool on = true, there = true; // the run goes on; at instruction i of n
        for (unsigned k; (k = row(n, i)) != 0;) {
            const unsigned done = alone(c, end, k, on, changed);
            b->alone_ += done;
            b->count_ += done;
            b->left_ =
                k - done + 1; // and the next one: it may be the jump back, and to begin with a block there takes longer
            if (done == k && (c->pc_ | b->s_) <= n->key + 2 * n->at(i + k - 1)) on = turned(c, b, end, on, changed);
            if (!on) break;
            const uint32_t pc = c->pc_ | b->s_;
            const Uop* const us = n->uops();
            i += k;
            uint32_t to = 0; // where it goes on, if not at number i
            if (n->back >> (i - 1) & 1 && (i > n->n || pc != n->key + 2 * n->at(i))) { // the jump was taken
                to = us[i - 1].imm2;
                if (to <= MAXI) i = to, to = 0;
            } else if (i == n->n && us[i].fn == &fall) {
                const Block* const o = b->block(us[i].imm2);
                if ((o->core | o->back) & 1) leads(n, us + i), to = us[i].imm2;
            }
            if (to) n = b->block(to), i = 0;
            there = to ? n != &b->nowhere_ && pc == n->key : i <= n->n && pc == n->key + 2 * n->at(i);
            if (!there) break;
            b->fresh(n);
        }
        b->loopAt_ = on ? 1 : c->pc_;
        if (changed) b->newGen();
        if (!on || !there) return;
        cyc = c->cycles_;
        const unsigned a = n->at(i);
        if (busy(c) || !b->same(c) || !b->piped(c, n, a) || !b->verify(c, n, f)) return;
        f &= ~(uint64_t)((2u << longOf(n, a + 1)) - 1);
        b->start(c, n, i, cyc);
        u = n->uops() + i;
        if (deep(b)) B3_TAIL atEnd(B3_PASS);
        B3_TAIL u->fn(B3_PASS);
    }
    // The instruction of u through execOne(), then on in the block if that is possible
    static YAC68K_NOINLINE void step(B3_ARGS) {
        {
            Block* const n = b->cur_;
            const unsigned i = (unsigned)(u - n->uops());
            if (YAC68K_UNLIKELY(!(n->core >> i & 1))) note(b, n, i);
            if (n->run >> i & 1 || (n->once >> i & 1 && b->many(u))) B3_TAIL rows(B3_PASS);
        }
        put(B3_PASS);
        stepCore(c);
        Block* const n = b->cur_;
        const unsigned i = (unsigned)(u - n->uops()) + 1;
        const unsigned longs = c->t020_.fetchLongs;
        if (longs) b->newGen();
        if (c->t020_.special) {
            b->newGen();
            return;
        }
        cyc = c->cycles_;
        if (cyc >= end || i > n->n || c->pc_ != (n->key & ~1u) + 2 * n->at(i) || busy(c) || !b->same(c) ||
            !b->piped(c, n, n->at(i)))
            return;
        const unsigned reach = longOf(n, n->at(i) + 1u);
        const uint32_t done = (2u << reach) - 1;
        if (b->icache_ && longs &&
            longs != (unsigned)popcount16((uint16_t)(f & done & ~((2u << longOf(n, n->at(i - 1) + 1u)) - 1)))) {
            if (!b->verify(c, n, f))
                return; // DBcc at its end, for example, reads another word: that may have taken a place here
        } else if (!b->rest(n)) {
            return;
        }
        if (i == n->n && n->uops()[i].fn == &fall) {
            const Block* const o = b->block(n->uops()[i].imm2);
            if ((o->core | o->back) & 1) leads(n, n->uops() + i);
        }
        f &= ~(uint64_t)done; // (what it has fetched is in the cache)
        b->start(c, n, i, cyc);
        u = n->uops() + i;
        if (deep(b)) B3_TAIL atEnd(B3_PASS);
        B3_TAIL u->fn(B3_PASS);
    }
    // After something that may have written to memory: whether the long words of the block are still those there, as far as
    // it may still take them from there. All of them: a branch can go back
    YAC68K_ALWAYS_INLINE bool rest(const Block* n) const {
        return !codeLen_ || equal(reinterpret_cast<const uint8_t*>(codeLo_ + 3) - 4 * (size_t)n->lead(), n);
    }

    // ------------------------------------------------ operands that need the core's bus cycles

    // The Bus, a narrow port, an operand in two long words, the block's own words: the core's read() or write(), in the
    // state that the instruction has there. If nothing has changed that the block depends on, the rest of the instruction is
    // done here and the block goes on; else its last prefetch and its time are the core's too (finish()). A bus error
    // leaves with a longjmp: the core has all that it needs for it
    struct Access {
        int32_t over;      // (put())
        uint32_t k;        // the long words that the instruction fetches from the Bus
        uint16_t k0, late; // those before the operand; 1: a write after the last prefetch
        // The bits of the long words up to the last one that it has fetched. They are cleared in f only for speed: nothing
        // reads them again, but the next commit() would fill the cache once more
        uint32_t done;
    };
    Access access_; // of fetchOperand()
    static YAC68K_NOINLINE Access open(Core* c, const Uop* u, uint64_t cyc, Blocks030* b, uint64_t f, bool write) {
        const Block* const n = b->cur_;
        const unsigned i = (unsigned)(u - n->uops()), a = n->at(i), op = word(n, a),
                       late = write && (op >> 12 == 4 || b->mode_ == PD), last = n->at(i + 1) + late;
        b->slow = u;
        Access x;
        unsigned over;
        const unsigned carry = b->carryAt(n, u, over);
        x.over = (int32_t)over;
        const uint32_t pc = (n->key & ~1u) + 2 * a;
        const unsigned l0 = longOf(n, a + 1), l1 = longOf(n, last);
        x.late = (uint16_t)late;
        c->t020_.carry = (uint8_t)carry;
        c->pc_ = pc;
        c->ird_ = (uint16_t)op;
        c->irc_ = word(n, a + 1);
        c->beginInstr020((uint16_t)op);
        c->curOp_ = (uint16_t)op;
        c->noTrace_ = c->faultPcSet_ = false;
        c->beginTiming020();
        c->t020_.op = (uint16_t)op;
        const unsigned m = misses<true>(u, f);
        x.k = m;
        x.done = (2u << l1) - 1;
        const uint32_t before = (uint32_t)f & x.done & ~((2u << l0) - 1);
        x.k0 = before ? (before & (before - 1)) ? 2 : 1 : 0;
        c->t020_.fetchLongs = c->t020_.fetchCycles = (uint16_t)x.k0;
        c->cycles_ = cyc + (uint64_t)(int64_t)x.over + x.k0 * ((unsigned)(f >> 32) & 0xff);
        c->pc_ = pc + 2 * (last - a - 1);
        c->irc_ = word(n, last);
        if (late) c->ird_ = word(n, last - 1);
        c->holdKey_ = ((c->pc_ + 2) & ~3u) | HOLD_VALID | (n->key & 1);
        c->holdData_ = n->val(l1);
        b->commit(c, n, f, l1);
        return x;
    }
    // Whether the rest of the instruction of u, and the block, can go on after the access
    YAC68K_ALWAYS_INLINE bool clean(const Core* c) const { return same(c) && !c->fetchHook_ && rest(cur_); }
    static YAC68K_NOINLINE void finish(Core* c, const Uop* u, Blocks030* b, unsigned late, uint32_t* d = nullptr,
                                       uint32_t old = 0) {
        const uint32_t v = d ? *d : 0;
        if (d) *d = old;
        if (!late) {
            c->noteFaultPc(faultPcOf(c)); // (its callback can leave run() too)
            c->prefetch();
        }
        if (d) *d = v;
        c->endInstr020();
        lastOf(c, b->cur_, u, false);
        b->newGen();
    }
    template <int S> static uint32_t addressOf(Core* c, unsigned mode, unsigned r, unsigned x, uint32_t imm) {
        switch (mode) {
        case AI: return address<S, AI>(c, r, x, imm);
        case PI: return address<S, PI>(c, r, x, imm);
        case PD: return address<S, PD>(c, r, x, imm);
        case DI: return address<S, DI>(c, r, x, imm);
        case IX: return address<S, IX>(c, r, x, imm);
        case PCX: return address<S, PCX>(c, r, x, imm);
        default: return imm;
        }
    }
    YAC68K_ALWAYS_INLINE void indexed(Core* c) const {
        if (mode_ == IX || mode_ == PCX) c->t020_.ixCount = 1, c->t020_.ixKind[0] = K30_IX;
    }
    // rd() with such an operand; mode_: its mode
    struct Got {
        uint32_t v;
        bool clean;
    };
    template <int S>
    static YAC68K_NOINLINE Got fetchOperand(Core* c, const Uop* u, uint64_t cyc, Blocks030* b, uint64_t f) {
        Got g;
        b->access_ = open(c, u, cyc, b, f, false);
        b->indexed(c);
        const uint32_t a = addressOf<S>(c, b->mode_, u->rs, u->xs, u->imm);
        g.v = c->template read<S>(a, b->mode_ >= ABS && u->m);
        g.clean = b->clean(c);
        return g;
    }
    // ---- The short way for most of them: one bus cycle to a page that is DIRECT
    //
    // Only what a callback may see is made before the call (README, "Callbacks"), and what stays if it never comes back:
    // the registers, the PC, the two words behind it, the clock and the fields of the saved state. What open() and read() or
    // write() leave besides is for a bus error, and for finish(): restOf() makes it then

    // Whether the operand of S bytes at a is one: a byte or an aligned word. A read: with the data cache on it has missed
    // there already (load())
    template <int S, bool WR> static YAC68K_ALWAYS_INLINE bool direct(const Page* pages, uint32_t a, uint64_t f) {
        if (S == 4 || YAC68K_UNLIKELY((a >> 24) || (a & (S - 1)))) return false;
        const Page& p = pages[a >> 16];
        return (p.kind & DIRECT) && p.w[S >> 1] != MORE && (WR || !(f & DATA) || (p.kind & NO_FILL));
    }
    // What of open() is needed before the call; w: the wait states until its end
    static YAC68K_ALWAYS_INLINE Access openLean(Core* c, const Uop* u, uint64_t cyc, Blocks030* b, uint64_t f,
                                                unsigned w, bool write) {
        const Block* const n = b->cur_;
        const unsigned i = (unsigned)(u - n->uops()), a = n->at(i), op = word(n, a),
                       late = write && (op >> 12 == 4 || b->mode_ == PD), last = n->at(i + 1) + late;
        const unsigned l0 = longOf(n, a + 1), l1 = longOf(n, last);
        Access x;
        x.late = (uint16_t)late;
        x.k = misses<true>(u, f);
        x.done = (2u << l1) - 1;
        const uint32_t before = (uint32_t)f & x.done & ~((2u << l0) - 1);
        x.k0 = before ? (before & (before - 1)) ? 2 : 1 : 0;
        unsigned over;
        c->t020_.carry = (uint8_t)b->carryAt(n, u, over);
        x.over = (int32_t)over;
        c->cycles_ = cyc + (uint64_t)(int64_t)x.over + x.k0 * ((unsigned)(f >> 32) & 0xff) + w;
        const uint32_t pc = (n->key & ~1u) + 2 * (last - 1);
        c->pc_ = pc;
        c->ird_ = late ? word(n, last - 1) : (uint16_t)op;
        c->irc_ = word(n, last);
        c->curOp_ = write && b->mode_ == PD && op >> 12 != 4 ? c->ird_ : (uint16_t)op;
        c->noTrace_ = c->faultPcSet_ = false;
        c->holdKey_ = ((pc + 2) & ~3u) | HOLD_VALID | (n->key & 1);
        c->holdData_ = n->val(l1);
        b->commit(c, n, f, l1);
        return x;
    }
    // (An)+ and -(An): An changes before the call
    template <int S> static YAC68K_ALWAYS_INLINE void moveAn(Core* c, Call& k, unsigned mode, unsigned r) {
        k.an = nullptr;
        if (mode != PI && mode != PD) return;
        k.an = &R(c, r);
        k.by = mode == PI ? stepOf<S>(r) : 0 - stepOf<S>(r);
        *k.an += k.by;
    }
    // CpuState::faultPc while the operand of an instruction is read or written, here or by the core (`slow`): what ea() and
    // opMove() have left. Worked out only for a callback that has left run() (saveState(), endCall())
    static uint32_t faultPcOf(const CpuCore* core) {
        const Core* const c = static_cast<const Core*>(core);
        const Blocks030* const b = static_cast<const Blocks030*>(c->blocks_);
        const Call& k = b->call_;
        const bool direct = b->fault != nullptr, write = direct ? k.write : c->opWrite_;
        const Uop* const u = direct ? k.u : static_cast<const Uop*>(b->slow);
        const unsigned op = word(b->cur_, b->cur_->at((unsigned)(u - b->cur_->uops()))), from = op & 0x3f;
        if (write && op >> 12 != 4) {                                               // MOVE
            const unsigned mode = from >= 0x10 && from != 0x3c ? b->to_ : b->mode_; // (from memory: mmBus())
            return mode == AI || mode == PI ? c->pc_ + 4 : Core::NO_FAULT_PC;
        }
        const unsigned mode = b->mode_;
        const uint32_t pc = c->pc_ - (write ? 2 : 0); // (CLR writes after its last prefetch)
        if (mode == PD && (direct ? k.size : c->opSize_) != 4) return pc + 4;
        return mode == DI || mode == IX || mode == PCX || (mode == ABS && !write && u->m) ? pc : Core::NO_FAULT_PC;
    }
    static YAC68K_NOINLINE void restOf(CpuCore* core) {
        Core* const c = static_cast<Core*>(core);
        Blocks030* const b = static_cast<Blocks030*>(c->blocks_);
        const Call& k = b->call_; // (by and read, w0, hit only if an and both say so)
        b->fault = nullptr;
        const uint64_t now = c->cycles_;
        const uint16_t curOp = c->curOp_;
        const uint32_t flags[4] = {c->snapFlags_[1], c->snapFlags_[2], c->snapFlags_[3], c->snapFlags_[4]};
        if (k.an) *k.an -= k.by;
        // (without FILL: the cache has them already, and may have been cleared since)
        (void)open(c, k.u, k.cyc, b, k.f & ~(uint64_t)FILL, k.write && !k.both);
        b->indexed(c);
        if (k.an) *k.an += k.by;
        if (k.write)
            for (int i = 0; i < 4; i++) c->snapFlags_[i + 1] = flags[i];
        if (k.both) {
            if (k.hit) c->hitRead030();
            else
                c->busCycle030(k.w0, false);
            c->noteRead020(k.read);
        }
        c->busCycle030(k.w, k.write);
        c->opAddr_ = k.a;
        c->opSize_ = k.size;
        c->opDone_ = 0;
        c->opWrite_ = k.write;
        c->opActive_ = true;
        c->opFc_ = (uint8_t)(b->fc_ + (k.write ? 0 : b->mode_ >= ABS && k.u->m));
        if (k.write) c->opValue_ = k.v;
        c->curOp_ = curOp;
        c->cycles_ = now;
    }
    // After the call, if clean() says no: as after read() or write()
    static YAC68K_NOINLINE void allOf(Core* c, uint32_t v) {
        restOf(c);
        c->opActive_ = false;
        if (c->opWrite_) c->istate_ += Core::IS_CYCLE;
        else
            c->noteRead020(v);
    }
    struct Direct {
        uint64_t cyc;
        uint64_t v; // bit 32: not clean, and the state is that after read()
    };
    template <int S> static YAC68K_NOINLINE Direct readDirect(Core* c, const Uop* u, uint64_t cyc, Blocks030* b,
                                                              uint64_t f, uint32_t a) {
        const unsigned w = b->rp_[a >> 16].w[S >> 1], mode = b->mode_;
        const Access x = openLean(c, u, cyc, b, f, w, false);
        Call& k = b->call_;
        k.u = u, k.cyc = cyc, k.f = f, k.a = a, k.size = S, k.w = (uint8_t)w, k.write = k.both = false;
        moveAn<S>(c, k, mode, u->rs);
        const int fc = (int)b->fc_ + (mode >= ABS && u->m);
        b->fault = &restOf;
        Direct r;
        r.v = S == 1 ? c->bus_->read8(a, fc) : c->bus_->read16(a, fc);
        if (YAC68K_UNLIKELY(!b->clean(c))) {
            allOf(c, (uint32_t)r.v);
            r.v |= (uint64_t)1 << 32;
            r.cyc = 0;
            return r;
        }
        b->fault = nullptr;
        const unsigned tail = u->tail + w, over = u->hop < tail ? u->hop : tail; // (as timeOf())
        r.cyc = c->cycles_ - (uint64_t)(int64_t)x.over + u->clk - over + (((u->x + over) * x.k) >> u->dv) +
                (x.k - x.k0) * ((unsigned)(f >> 32) & 0xff);
        return r;
    }
    template <int S> static YAC68K_ALWAYS_INLINE void callWrite(Core* c, Blocks030* b, uint32_t a, uint32_t v) {
        const int fc = (int)b->fc_;
        b->fault = &restOf;
        if (S == 1) c->bus_->write8(a, (uint8_t)v, fc);
        else
            c->bus_->write16(a, (uint16_t)v, fc);
    }
    static YAC68K_ALWAYS_INLINE void keepFlags(Core* c) { // (flagsOf() comes before a write)
        c->snapFlags_[1] = c->flagN_;
        c->snapFlags_[2] = c->flagZ_;
        c->snapFlags_[3] = c->flagV_;
        c->snapFlags_[4] = c->flagC_;
    }
    // The long words that are in the cache after the operand of u (open())
    static YAC68K_ALWAYS_INLINE uint32_t done(const Blocks030* b, const Uop* u, unsigned late) {
        const Block* const n = b->cur_;
        return (2u << longOf(n, n->at((unsigned)(u - n->uops()) + 1) + late)) - 1;
    }
    // The time at the end of an instruction with such a read
    static YAC68K_NOINLINE uint64_t timeOf(Core* c, const Uop* u, uint64_t f, Access x) {
        const Timing020& t = c->t020_;
        const bool hit = t.hitBits030 & 1;
        const unsigned tail = u->tail + t.readWait030[0], cycles = (unsigned)t.reads030 - t.hits030;
        const unsigned over = hit ? u->over : u->hop < tail ? u->hop : tail;
        c->t020_.counting = false;
        return c->cycles_ - (uint64_t)(int64_t)x.over + (hit ? u->hit : u->clk) - over +
               (((u->x + over) * x.k) >> u->dv) + (x.k - x.k0) * ((unsigned)(f >> 32) & 0xff) +
               (cycles > 1 ? 2 * (cycles - 1) : 0);
    }
    template <int OP, int S> static YAC68K_NOINLINE void rdBus(B3_ARGS) {
        Got g;
        const bool lone = direct<S, false>(b->rp_, b->a_, f);
        if (YAC68K_LIKELY(lone)) {
            const Direct r = readDirect<S>(c, u, cyc, b, f, b->a_);
            g.v = (uint32_t)r.v;
            g.clean = !(r.v >> 32);
            cyc = r.cyc;
        } else {
            g = fetchOperand<S>(c, u, cyc, b, f);
        }
        const uint32_t old = R(c, u->rd);
        operate<OP, S>(c, u, g.v);
        if (YAC68K_UNLIKELY(!g.clean)) {
            // These change Dn after the last prefetch, which can call the Bus now
            const bool after = OP == MOVE || OP == ADD || OP == SUB || OP == AND || OP == OR;
            return finish(c, u, b, 0, after ? &R(c, u->rd) : nullptr, old);
        }
        if (!lone) cyc = timeOf(c, u, f, b->access_);
        f &= ~(uint64_t)done(b, u, 0);
        u++;
        if (YAC68K_UNLIKELY(cyc >= end || c->attention_) || deep(b)) B3_TAIL atEnd(B3_PASS);
        B3_TAIL u->fn(B3_PASS);
    }
    // st()
    template <int S> static YAC68K_NOINLINE void stBus(B3_ARGS) {
        if (YAC68K_LIKELY((direct<S, true>(b->wp_, b->a_, f)))) {
            const uint32_t a = b->a_, v = b->value_;
            const unsigned w = b->wp_[a >> 16].w[S >> 1], mode = b->mode_;
            const Access x = openLean(c, u, cyc, b, f, w, true);
            const bool after = mode == PI && !x.late; // MOVE changes An after the write, CLR before it
            Call& k = b->call_;
            k.u = u, k.cyc = cyc, k.f = f, k.a = a, k.v = v, k.size = S, k.w = (uint8_t)w, k.write = true,
            k.both = false;
            moveAn<S>(c, k, after ? (unsigned)AI : mode, u->rd);
            keepFlags(c);
            flagsOf<S>(c, v);
            if (f & DATA) c->template dcWriteEntry<S>(a, v, (int)b->fc_);
            callWrite<S>(c, b, a, v);
            const bool clean = b->clean(c);
            if (YAC68K_UNLIKELY(!clean)) allOf(c, 0);
            b->fault = nullptr;
            if (after) R(c, u->rd) += stepOf<S>(u->rd);
            if (YAC68K_UNLIKELY(!clean)) return finish(c, u, b, x.late);
            const uint64_t time = u->clk +
                                  (x.k == 0   ? 0
                                   : x.k == 1 ? u->x
                                              : u->hit) +
                                  (x.k - x.k0) * ((unsigned)(f >> 32) & 0xff);
            cyc = c->cycles_ - (uint64_t)(int64_t)x.over;
            f &= ~(uint64_t)x.done;
            if (YAC68K_UNLIKELY(c->attention_) || deep(b)) end = 0;
            B3_WROTE(time, w);
        }
        const Access x = open(c, u, cyc, b, f, true);
        b->indexed(c);
        const uint32_t v = b->value_;
        const uint32_t a = addressOf<S>(c, b->mode_, u->rd, u->xd, u->imm2);
        if (S < 4 && b->mode_ == PD && c->curOp_ >> 12 != 4) c->curOp_ = c->ird_; // as opMove() (for a bus error)
        const bool after = b->mode_ == PI && !x.late; // MOVE changes An after the write, CLR before it
        if (after) undo<S, PI>(c, u->rd);
        flagsOf<S>(c, v);
        c->template write<S>(a, S == 1 ? v & 0xff : S == 2 ? v & 0xffff : v);
        if (after) R(c, u->rd) += stepOf<S>(u->rd);
        if (YAC68K_UNLIKELY(!b->clean(c))) return finish(c, u, b, x.late);
        const Timing020& t = c->t020_;
        const unsigned w = t.writeWait030, k = x.k;
        const uint64_t time = u->clk +
                              (k == 0   ? 0
                               : k == 1 ? u->x
                                        : u->hit) +
                              (k - x.k0) * ((unsigned)(f >> 32) & 0xff) +
                              (t.writes030 > 1 ? 2 * ((unsigned)t.writes030 - 1) : 0);
        cyc = c->cycles_ - (uint64_t)(int64_t)x.over;
        f &= ~(uint64_t)x.done;
        c->t020_.counting = false;
        if (YAC68K_UNLIKELY(c->attention_) || deep(b)) end = 0;
        B3_WROTE(time, w);
    }

    // The pipeline holds what n has from its word a on
    bool piped(const Core* c, const Block* n, unsigned a) const {
        return c->ird_ == word(n, a) && c->irc_ == word(n, a + 1) &&
               c->holdKey_ == (((c->pc_ + 2) & ~3u) | HOLD_VALID | (n->key & 1)) &&
               c->holdData_ == n->val(longOf(n, a + 1));
    }
    // The block begins, or goes on, at number i, after what the core did
    YAC68K_ALWAYS_INLINE void start(Core* c, Block* n, unsigned i, uint64_t& cyc) {
        c->noTrace_ = false;
        cur_ = n;
        resumed_ = n->uops() + i;
        from_ = 0;
        late_ = c->t020_.carry;
        unsigned over;
        carryAt(n, resumed_, over);
        cyc -= (uint64_t)(int64_t)(int)over;
    }

    // ------------------------------------------------ from block to block

    // Whether the two words at a are in a fast page that jumped() can read
    YAC68K_ALWAYS_INLINE bool plain(uint32_t a) const {
        if ((a >> 24) || (a & 1) || (a & 0xffff) == 0xfffe) return false;
        const Page& p = rp_[a >> 16];
        return p.host && !(p.kind & BURST);
    }
    // A jump to target, with the tail `top`; the time without the fetches is in cyc. The next Uop, or nullptr when the
    // state is in the core
    static YAC68K_ALWAYS_INLINE const Uop* go(Core* c, const Uop* u, uint64_t& cyc, uint64_t end, Blocks030* b,
                                              uint64_t& f, uint32_t target, Block* n, unsigned top) {
        const unsigned seq = (unsigned)(f >> u->sh) & 1; // before the jump
        b->commit(c, b->cur_, f, u->over);
        b->from_ = (uintptr_t)u;
        b->fromBlock_ = b->cur_;
        const unsigned w = (unsigned)(f >> 32) & 0xff;
        if (YAC68K_UNLIKELY(n->key != (target | b->s_)) || !b->verify(c, n, f)) {
            jumped(c, u, cyc, b, target, top, seq, w);
            return nullptr;
        }
        const unsigned m = ((unsigned)f & n->entry) >> n->lead(), k = m - (m >> 1);
        cyc += ((u->x * (k + seq)) >> u->dv) + seq * w + k * ((unsigned)(f >> 32) & 0xff);
        b->cur_ = n;
        b->resumed_ = n->uops();
        b->late_ = top;
        const unsigned over = n->h0 < top ? n->h0 : top;
        const bool left = cyc >= end || deep(b);
        cyc -= over;
        if (YAC68K_UNLIKELY(left)) {
            atEnd(c, n->uops(), cyc, end, b, f);
            return nullptr;
        }
        return n->uops();
    }
    // The same without a block at the target
    static YAC68K_NOINLINE void jumped(Core* c, const Uop* u, uint64_t cyc, Blocks030* b, uint32_t target, unsigned top,
                                       unsigned seq, unsigned w) {
        c->cycles_ = cyc + seq * w;
        c->holdKey_ = 0;
        c->pc_ = target;
        c->beginTiming020();
        c->t020_.op = 0;
        c->ird_ = c->fetch020(target);
        c->irc_ = c->fetch020(target + 2);
        const unsigned k = c->t020_.fetchLongs;
        if (k) b->newGen();
        c->t020_.counting = false;
        c->cycles_ += (u->x * (k + seq)) >> u->dv;
        c->t020_.carry = (uint8_t)top;
        b->linkAt_ = const_cast<Uop*>(u);
        lastOf(c, b->cur_, u, true);
    }
    // The end of a block that is no jump
    static void fall(B3_ARGS) {
        if (YAC68K_UNLIKELY(cyc >= end)) B3_TAIL atEnd(B3_PASS);
        const Block* const o = b->cur_;
        const unsigned a = o->at((unsigned)(u - o->uops()));
        Block* const n = b->block(u->imm2);
        if (YAC68K_LIKELY(n->key == (u->imm | b->s_))) {
            unsigned over;
            const unsigned top = b->carryAt(o, u, over); // (over: 0, as the head here is)
            const unsigned k = longOf(o, a);
            uint32_t d = o->val(k) ^ n->val(n->lead());
            if (n->first & 1) d |= o->val(k + 1) ^ n->val(n->lead() + 1);
            if (d == 0) {
                b->commit(c, o, f, longOf(o, a + 1));
                if (b->verify(c, n, f)) {
                    f &= ~(uint64_t)n->entry;
                    if (u != b->resumed_) {
                        b->from_ = (uintptr_t)(u - 1) | 1;
                        b->fromBlock_ = o;
                    }
                    b->cur_ = n;
                    b->resumed_ = n->uops();
                    b->late_ = top;
                    cyc -= n->h0 < top ? n->h0 : top;
                    u = n->uops();
                    if (deep(b)) B3_TAIL atEnd(B3_PASS);
                    B3_TAIL u->fn(B3_PASS);
                }
                f = 0; // (the misses are in the cache already)
            }
        }
        put(B3_PASS);
        before(c, b, u);
        b->linkAt_ = const_cast<Uop*>(u);
    }

    // ------------------------------------------------ from the core

    static uint32_t place(uint32_t key) { return ((key >> 1) ^ (key >> 13)) & (TABLE - 1); }
    // The block that begins there, or nowhere_
    static YAC68K_ALWAYS_INLINE Block* lookUp(Blocks030* b, uint32_t target) {
        const uint32_t key = target | b->s_;
        Block* n = b->block(b->table_[place(key)]);
        while (n->key != key && n->next) n = b->block(n->next);
        return n;
    }
    // On in the block where the last run() ended
    YAC68K_NOINLINE bool goesOn(Core* c, uint64_t end) {
        const Uop* const u = rest_;
        Block* const n = cur_;
        const unsigned i = (unsigned)(u - n->uops()), a = n->at(i);
        uint64_t f, cyc = c->cycles_;
        rest_ = nullptr;
        if (c->pc_ != (n->key & ~1u) + 2 * a || (n->key & 1) != s_ || !piped(c, n, a) || !verify(c, n, f)) return false;
        f &= ~(uint64_t)((2u << longOf(n, a + 1)) - 1);
        start(c, n, i, cyc);
        if (cyc >= end) return false; // (more was taken off the time of u than there is: it would not run)
        u->fn(c, u, cyc, end, this, f);
        return true;
    }
    static YAC68K_NOINLINE bool enter(Core* c, Blocks030* b, uint64_t end) {
        if (busy(c) || (c->pc_ & 1) || c->cycles_ < 256) { // (an odd one can come from loadState())
            b->away_ = c->tflag_ || (c->tc_ & TC_E) || ((c->tt0_ | c->tt1_) & TT_E);
            return false;
        }
        if (!b->same(c)) b->newConfig(c);
        if (b->rest_ && b->goesOn(c, end)) return true;
        const uint32_t key = c->pc_ | b->s_;
        Block* n = lookUp(b, c->pc_);
        uint64_t f = 0;
        if (n->key != key) {
            uint8_t& seen = b->seen_[(key >> 1) & (SEEN - 1)];
            const uint8_t mark = (uint8_t)((key >> 15) ^ (key << 7)) | 1;
            if (seen != mark) return seen = mark, false;
            n = b->build(c, key, 0);
            if (!n || !b->verify(c, n, f)) return false;
        } else if (!b->verify(c, n, f)) {
            if (n->fails >= 250) return false;
            n = b->build(c, key, n->fails + 1);
            if (!n || !b->verify(c, n, f)) return false;
        }
        if (!b->piped(c, n, 0)) return b->linkAt_ = nullptr, false;
        if (b->linkAt_) {
            const Uop* const l = b->linkAt_;
            if (l->imm == c->pc_) {
                b->linkAt_->imm2 = (uint32_t)(reinterpret_cast<char*>(n) - reinterpret_cast<char*>(b));
                if ((n->core | n->back) & 1) leads(b->cur_, l);
            }
            b->linkAt_ = nullptr;
        }
        f &= ~(uint64_t)n->entry;
        uint64_t cyc = c->cycles_;
        b->start(c, n, 0, cyc);
        n->uops()->fn(c, n->uops(), cyc, end, b, f);
        return true;
    }
    // ------------------------------------------------ operands

    template <int S> static YAC68K_ALWAYS_INLINE uint32_t get(const uint8_t* p) {
        return S == 1 ? p[0] : S == 2 ? (uint32_t)(p[0] << 8 | p[1]) : long32(p);
    }
    template <int S> static YAC68K_ALWAYS_INLINE void set(uint8_t* p, uint32_t v) {
        if (S == 4) p[0] = (uint8_t)(v >> 24), p[1] = (uint8_t)(v >> 16), p[2] = (uint8_t)(v >> 8), p[3] = (uint8_t)v;
        else if (S == 2)
            p[0] = (uint8_t)(v >> 8), p[1] = (uint8_t)v;
        else
            p[0] = (uint8_t)v;
    }
    template <int S> static YAC68K_ALWAYS_INLINE bool split(uint32_t a) {
        return S == 4 ? (a & 3) : S == 2 ? (a & 3) == 3 : false;
    }
    // dcReadOne() (src/m68030_cache.inc) for an operand that needs one bus cycle at most, to a fast page. False: nothing
    // is done
    template <int S> static YAC68K_ALWAYS_INLINE bool load(Core* c, Blocks030* b, uint64_t f, uint32_t a, uint32_t prog,
                                                           uint32_t& v, unsigned& w, bool& hit) {
        v = w = 0;
        hit = false;
        if (YAC68K_UNLIKELY(split<S>(a))) return false;
        if (f & DATA) {
            DirectCache<16, 4>& d = c->cache_.c030.data;
            const unsigned s = (a >> 2) & 63;
            const uint32_t tag = (a & ~0xffu) | (b->fc_ + prog);
            if (d.tag[s >> 2] == tag && (d.valid >> s & 1)) {
                hit = true;
                w = 0;
                v = d.data[s] >> (8 * (4 - (a & 3) - S));
                if (S < 4) v &= (1u << (8 * (S & 3))) - 1;
                return true;
            }
            if (YAC68K_UNLIKELY(a >> 24)) return false;
            const Page& p = b->rp_[a >> 16];
            if (YAC68K_UNLIKELY(!p.host || (p.kind & b->odd_))) return false;
            const uint32_t l = long32(p.host + (a & 0xfffc));
            d.store(a, tag, l);
            w = p.w[2];
            v = l >> (8 * (4 - (a & 3) - S));
            if (S < 4) v &= (1u << (8 * (S & 3))) - 1;
            return true;
        }
        if (YAC68K_UNLIKELY(a >> 24)) return false;
        const Page& p = b->rp_[a >> 16];
        if (YAC68K_UNLIKELY(!p.host)) return false;
        w = p.w[S >> 1];
        v = get<S>(p.host + (a & 0xffff));
        return true;
    }
    // Where a write of S bytes at a goes, or nullptr: not here
    template <int S> static YAC68K_ALWAYS_INLINE uint8_t* target(Blocks030* b, uint32_t a, unsigned& w) {
        if (YAC68K_UNLIKELY(split<S>(a) || (a >> 24))) return nullptr;
        const Page& p = b->wp_[a >> 16];
        if (YAC68K_UNLIKELY(!p.host)) return nullptr;
        w = p.w[S >> 1];
        uint8_t* const q = p.host + (a & 0xffff);
        return YAC68K_UNLIKELY((uintptr_t)q - b->codeLo_ < b->codeLen_) ? nullptr : q;
    }
    // dcWriteOne()
    template <int S>
    static YAC68K_ALWAYS_INLINE void store(Core* c, Blocks030* b, uint64_t f, uint32_t a, uint8_t* q, uint32_t v) {
        if (f & DATA) {
            DirectCache<16, 4>& d = c->cache_.c030.data;
            const unsigned s = (a >> 2) & 63;
            const uint32_t tag = (a & ~0xffu) | b->fc_;
            if (d.tag[s >> 2] == tag && (d.valid >> s & 1)) {
                const unsigned shift = 8 * (4 - (a & 3) - S);
                const uint32_t m = (S == 4 ? 0xffffffffu : (1u << (8 * (S & 3))) - 1) << shift;
                d.data[s] = (d.data[s] & ~m) | (v << shift & m);
            } else if ((b->cacr_ & (CACR_WA | CACR_FD)) == CACR_WA) {
                if (S == 4) d.store(a, tag, v);
                else
                    d.valid &= ~((uint64_t)1 << s);
            }
        }
        set<S>(q, v);
    }

    // A long word at 4n + 2: two bus cycles of a word each, or looks into the data cache for its two halves (dcRead(),
    // readLoop()). False: nothing is done
    struct Two {
        uint32_t v;
        unsigned w,
            more; // the wait states of the first read; the time of the second one, with the 2 clocks of a cycle more
        unsigned w2, bus; // of the second one; how many were on the bus
        bool hit;         // the first
    };
    static YAC68K_ALWAYS_INLINE uint8_t* pageOfTwo(const Page* pages, uint32_t a) {
        return (a & 3) != 2 || (a >> 24) || (a & 0xffff) == 0xfffe ? nullptr : pages[a >> 16].host;
    }
    static YAC68K_NOINLINE bool loadTwo(Core* c, Blocks030* b, uint64_t f, uint32_t a, uint32_t prog, Two& t) {
        const uint8_t* const h = pageOfTwo(b->rp_, a);
        if (!h) return false;
        const Page& p = b->rp_[a >> 16];
        if (f & DATA) {
            DirectCache<16, 4>& d = c->cache_.c030.data;
            const uint32_t fc = b->fc_ + prog, t1 = (a & ~0xffu) | fc, t2 = ((a + 2) & ~0xffu) | fc;
            const bool h1 = d.hit(a, t1), h2 = d.hit(a + 2, t2);
            if (!(h1 && h2) && (p.kind & b->odd_)) return false;
            if (!h1) d.store(a, t1, long32(h + (a & 0xfffc)));
            if (!h2) d.store(a + 2, t2, long32(h + ((a + 2) & 0xfffc)));
            t.v = d.data[d.slot(a)] << 16 | d.data[d.slot(a + 2)] >> 16;
            t.w = h1 ? 0 : p.w[2];
            t.w2 = h2 ? 0 : p.w[2];
            t.bus = 2u - h1 - h2;
            t.more = t.w2 + (t.bus == 1 ? 0 : t.bus ? 2 : 1); // (two hits: dcRead())
            t.hit = h1;
            return true;
        }
        t.v = long32(h + (a & 0xffff));
        t.w = t.w2 = p.w[1];
        t.bus = 2;
        t.more = t.w2 + 2;
        t.hit = false;
        return true;
    }
    static YAC68K_NOINLINE uint8_t* targetTwo(Blocks030* b, uint32_t a, unsigned& w) {
        uint8_t* const h = pageOfTwo(b->wp_, a);
        if (!h) return nullptr;
        uint8_t* const q = h + (a & 0xffff);
        if (YAC68K_UNLIKELY((uintptr_t)q - b->codeLo_ < b->codeLen_)) return nullptr;
        w = b->wp_[a >> 16].w[1];
        return q;
    }
    static YAC68K_NOINLINE void storeTwo(Core* c, Blocks030* b, uint64_t f, uint32_t a, uint8_t* q, uint32_t v) {
        store<2>(c, b, f, a, q, v >> 16);
        store<2>(c, b, f, a + 2, q + 2, v & 0xffff);
    }
    // A long word pushed at a. more: 0, or for two cycles the time of the first one and 2 clocks; w: the wait states of
    // the last
    static YAC68K_ALWAYS_INLINE uint8_t* pushAt(Blocks030* b, uint32_t a, unsigned& w, unsigned& more) {
        more = 0;
        uint8_t* q = target<4>(b, a, w);
        if (YAC68K_UNLIKELY(!q) && (q = targetTwo(b, a, w)) != nullptr) more = w + 2;
        return q;
    }
    static YAC68K_ALWAYS_INLINE void push(Core* c, Blocks030* b, uint64_t f, uint32_t a, uint8_t* q, uint32_t v,
                                          unsigned more) {
        if (more) storeTwo(c, b, f, a, q, v);
        else
            store<4>(c, b, f, a, q, v);
    }

    enum Mode { REG, IMM, AI, PI, PD, DI, IX, ABS, PCX };
    template <int S> static YAC68K_ALWAYS_INLINE uint32_t stepOf(unsigned r) {
        return S == 1 ? 1u + (r == 15) : (uint32_t)S;
    }
    static YAC68K_ALWAYS_INLINE uint32_t index(Core* c, unsigned x) {
        uint32_t v = R(c, x & 15);
        if (!(x & 16)) v = sext16(v);
        return v << (x >> 5 & 3);
    }
    // The address of a mode; (An)+ and -(An) change An
    template <int S, int M>
    static YAC68K_ALWAYS_INLINE uint32_t address(Core* c, unsigned r, unsigned x, uint32_t imm) {
        switch (M) {
        case AI: return R(c, r);
        case PI: {
            uint32_t& an = R(c, r);
            const uint32_t a = an;
            an = a + stepOf<S>(r);
            return a;
        }
        case PD: return R(c, r) -= stepOf<S>(r);
        case DI: return R(c, r) + imm;
        case IX: return R(c, r) + imm + index(c, x);
        case PCX: return imm + index(c, x);
        default: return imm;
        }
    }
    template <int S, int M> static YAC68K_ALWAYS_INLINE void undo(Core* c, unsigned r) {
        if (M == PI) R(c, r) -= stepOf<S>(r);
        if (M == PD) R(c, r) += stepOf<S>(r);
    }

    // ------------------------------------------------ times

    template <bool TWO> static YAC68K_ALWAYS_INLINE unsigned misses(const Uop* u, uint64_t f) {
        const unsigned m = (unsigned)(f >> u->sh) & (TWO ? u->mask : 1u);
        return TWO ? m - (m >> 1) : m;
    }
    // Without an operand read that counts (nothing to work out but the fetches)
    template <bool TWO> static YAC68K_ALWAYS_INLINE unsigned time(const Uop* u, uint64_t f) {
        const unsigned k = misses<TWO>(u, f), w = (unsigned)(f >> 32) & 0xff;
        if (TWO) return u->clk + (k == 0 ? 0 : k == 1 ? u->x + w : u->hit + 2 * w);
        return u->clk + k * (u->x + w);
    }
    // With an operand read with w wait states, or a hit
    template <bool TWO> static YAC68K_ALWAYS_INLINE unsigned timeRead(const Uop* u, uint64_t f, unsigned w, bool hit) {
        const unsigned k = misses<TWO>(u, f), fw = (unsigned)(f >> 32) & 0xff;
        const unsigned t = u->tail + w;
        const unsigned over = hit ? u->over : u->hop < t ? u->hop : t;
        return (hit ? u->hit : u->clk + w) - over + (((u->x + over) * k) >> u->dv) + k * fw;
    }

    // ------------------------------------------------ the instructions

    enum Op {
        ADD,
        SUB,
        CMP,
        AND,
        OR,
        EOR,
        MOVE,
        MOVEA,
        ADDA,
        SUBA,
        CMPA,
        TST,
        MULU,
        MULS,
        BTST,
        NEG,
        NOT,
        BCHG,
        BCLR,
        BSET,
        CMPI
    };
    template <int S> static YAC68K_ALWAYS_INLINE void flagsOf(Core* c, uint32_t v) {
        c->template setNZ<S>(v);
        c->flagV_ = c->flagC_ = 0;
    }
    template <int OP, int S> static YAC68K_ALWAYS_INLINE void operate(Core* c, const Uop* u, uint32_t v) {
        uint32_t& d = R(c, u->rd);
        switch (OP) {
        case ADD: c->template setD<S>(u->rd, c->template add<S>(v, d, 0, false)); break;
        case SUB: c->template setD<S>(u->rd, c->template sub<S>(v, d, 0, false)); break;
        case CMP: c->template cmp<S>(v, d); break;
        case AND: c->template setD<S>(u->rd, c->template logic<S>(d & v)); break;
        case OR: c->template setD<S>(u->rd, c->template logic<S>(d | v)); break;
        case EOR: c->template setD<S>(u->rd, c->template logic<S>(d ^ v)); break;
        case MOVE:
            flagsOf<S>(c, v);
            c->template setD<S>(u->rd, v);
            break;
        case MOVEA: d = S == 2 ? sext16(v) : v; break;
        case ADDA: d += S == 2 ? sext16(v) : v; break;
        case SUBA: d -= S == 2 ? sext16(v) : v; break;
        case CMPA: c->template cmp<4>(S == 2 ? sext16(v) : v, d); break;
        case TST: flagsOf<S>(c, v); break;
        case MULU:
            d = (d & 0xffff) * v;
            flagsOf<4>(c, d);
            break;
        case MULS:
            d = (uint32_t)((int32_t)(int16_t)d * (int32_t)(int16_t)v);
            flagsOf<4>(c, d);
            break;
        case CMPI: c->template cmp<S>(u->imm2, v); break;
        case BTST: c->flagZ_ = !(v >> ((u->xd ? u->imm2 : d) & 7) & 1); break;
        }
    }
    // <ea>,Rn: the source is a register, a constant or in memory
    template <int OP, int S, int M> static void rd(B3_ARGS) {
        B3_ENTER;
        if (M == REG || M == IMM) {
            const uint32_t v = M == REG ? R(c, u->rs) : u->imm;
            operate<OP, S>(c, u, S == 1 ? v & 0xff : S == 2 ? v & 0xffff : v);
            B3_NEXT((time < M == IMM && S == 4 > (u, f)));
        }
        const uint32_t a = address<S, M>(c, u->rs, u->xs, u->imm);
        uint32_t v;
        unsigned w;
        bool hit;
        if (YAC68K_UNLIKELY(!load<S>(c, b, f, a, M == ABS || M == PCX ? u->m : 0u, v, w, hit))) {
            undo<S, M>(c, u->rs);
            B3_LEARN(a, READ);
            b->mode_ = (uint8_t)M;
            b->a_ = a;
            if (S == 4 && pageOfTwo(b->rp_, a)) B3_TAIL rdTwo<OP>(B3_PASS);
            B3_TAIL rdBus<OP, S>(B3_PASS);
        }
        operate<OP, S>(c, u, v);
        B3_NEXT((timeRead < M == ABS || OP == BTST || OP == CMPI > (u, f, w, hit)));
    }
    // MOVE to memory from a register or a constant, and CLR
    template <int S, int V, int M> static void st(B3_ARGS) {
        B3_ENTER;
        const uint32_t v = V == REG ? R(c, u->rs) : u->imm;
        const uint32_t a = address<S, M>(c, u->rd, u->xd, u->imm2);
        unsigned w;
        uint8_t* const q = target<S>(b, a, w);
        if (YAC68K_UNLIKELY(!q)) {
            undo<S, M>(c, u->rd);
            B3_LEARN(a, WRITE);
            b->mode_ = (uint8_t)M;
            b->value_ = v;
            b->a_ = a;
            if (S == 4 && pageOfTwo(b->wp_, a)) B3_TAIL stTwo(B3_PASS);
            B3_TAIL stBus<S>(B3_PASS);
        }
        flagsOf<S>(c, v);
        store<S>(c, b, f, a, q, v);
        B3_WROTE((time < V == IMM || M == ABS > (u, f)) + w, w);
    }
    static YAC68K_ALWAYS_INLINE void undoOf(Core* c, unsigned mode, unsigned r) {
        if (mode == PI) undo<4, PI>(c, r);
        if (mode == PD) undo<4, PD>(c, r);
    }
    // rd() and st() of a long word at 4n + 2
    template <int OP> static YAC68K_NOINLINE void rdTwo(B3_ARGS) {
        const uint32_t a = addressOf<4>(c, b->mode_, u->rs, u->xs, u->imm);
        Two t;
        if (YAC68K_UNLIKELY(!loadTwo(c, b, f, a, b->mode_ >= ABS && u->m, t))) {
            undoOf(c, b->mode_, u->rs);
            B3_TAIL rdBus<OP, 4>(B3_PASS);
        }
        operate<OP, 4>(c, u, t.v);
        B3_NEXT((timeRead<true>(u, f, t.w, t.hit)) + t.more);
    }
    static YAC68K_NOINLINE void stTwo(B3_ARGS) {
        const uint32_t a = addressOf<4>(c, b->mode_, u->rd, u->xd, u->imm2);
        unsigned w = 0;
        uint8_t* const q = targetTwo(b, a, w);
        if (YAC68K_UNLIKELY(!q)) {
            undoOf(c, b->mode_, u->rd);
            B3_TAIL stBus<4>(B3_PASS);
        }
        flagsOf<4>(c, b->value_);
        storeTwo(c, b, f, a, q, b->value_);
        B3_WROTE((time<true>(u, f)) + 2 * w + 2, w);
    }
    // mm() to (An) and (An)+
    template <int S> static YAC68K_NOINLINE void mmBus(B3_ARGS) {
        // From a fast page, or the data cache, to a DIRECT one
        uint32_t got;
        unsigned w0;
        bool hit;
        if (YAC68K_LIKELY((direct<S, true>(b->wp_, b->to2_, f))) &&
            load<S>(c, b, f, b->a_, b->mode_ == ABS ? u->m : 0u, got, w0, hit)) {
            const uint32_t t = b->to2_;
            const unsigned ww = b->wp_[t >> 16].w[S >> 1], mode = b->mode_;
            const Access x = openLean(c, u, cyc, b, f, w0 + ww, false);
            Call& k = b->call_;
            k.u = u, k.cyc = cyc, k.f = f, k.a = t, k.v = k.read = got, k.size = S, k.w = (uint8_t)ww;
            k.write = k.both = true, k.w0 = (uint8_t)w0, k.hit = hit;
            moveAn<S>(c, k, mode, u->rs);
            keepFlags(c);
            flagsOf<S>(c, got);
            if (f & DATA) c->template dcWriteEntry<S>(t, got, (int)b->fc_);
            callWrite<S>(c, b, t, got);
            const bool clean = b->clean(c);
            if (YAC68K_UNLIKELY(!clean)) allOf(c, 0);
            b->fault = nullptr;
            if (b->to_ == PI) R(c, u->rd) += stepOf<S>(u->rd);
            if (YAC68K_UNLIKELY(!clean)) return finish(c, u, b, 0);
            const unsigned tail = u->tail + w0, over = hit ? u->over : u->hop < tail ? u->hop : tail; // (as timeOf())
            cyc = c->cycles_ - (uint64_t)(int64_t)x.over + (hit ? u->hit : u->clk) - over +
                  (((u->x + over) * x.k) >> u->dv) + (x.k - x.k0) * ((unsigned)(f >> 32) & 0xff);
            f &= ~(uint64_t)x.done;
            if (YAC68K_UNLIKELY(c->attention_) || deep(b)) end = 0;
            B3_WROTE(0, ww);
        }
        // The other way round
        uint8_t* const q = direct<S, false>(b->rp_, b->a_, f) ? target<S>(b, b->to2_, w0) : nullptr;
        if (q) {
            const Direct r = readDirect<S>(c, u, cyc, b, f, b->a_);
            const bool clean = !(r.v >> 32); // (then q is still right)
            got = (uint32_t)r.v;
            flagsOf<S>(c, got);
            if (clean) store<S>(c, b, f, b->to2_, q, got);
            else
                c->template write<S>(b->to2_, got);
            if (b->to_ == PI) R(c, u->rd) += stepOf<S>(u->rd);
            if (YAC68K_UNLIKELY(!clean)) return finish(c, u, b, 0);
            cyc = r.cyc;
            f &= ~(uint64_t)done(b, u, 0);
            if (YAC68K_UNLIKELY(c->attention_) || deep(b)) end = 0;
            B3_WROTE(w0, w0);
        }
        const Access x = open(c, u, cyc, b, f, false);
        b->indexed(c);
        const uint32_t v =
            c->template read<S>(addressOf<S>(c, b->mode_, u->rs, u->xs, u->imm), b->mode_ >= ABS && u->m);
        flagsOf<S>(c, v);
        c->template write<S>(R(c, u->rd), v);
        if (b->to_ == PI) R(c, u->rd) += stepOf<S>(u->rd);
        if (YAC68K_UNLIKELY(!b->clean(c))) return finish(c, u, b, 0);
        const unsigned w = c->t020_.writeWait030,
                       more = c->t020_.writes030 > 1 ? 2 * ((unsigned)c->t020_.writes030 - 1) : 0;
        cyc = timeOf(c, u, f, x);
        f &= ~(uint64_t)x.done;
        if (YAC68K_UNLIKELY(c->attention_) || deep(b)) end = 0;
        B3_WROTE(more, w);
    }
    template <int S, int M, int D> static void mm(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = address<S, M>(c, u->rs, u->xs, u->imm);
        const uint32_t t = address<S, D>(c, u->rd, u->xd, u->imm2);
        unsigned w, ww;
        uint32_t v;
        bool hit;
        uint8_t* const q = target<S>(b, t, ww);
        if (YAC68K_UNLIKELY(!q || !load<S>(c, b, f, a, M == ABS ? u->m : 0u, v, w, hit))) {
            undo<S, D>(c, u->rd);
            undo<S, M>(c, u->rs);
            if (!q) B3_LEARN(t, WRITE);
            B3_LEARN(a, READ);
            if (D == AI || D == PI) {
                b->mode_ = (uint8_t)M;
                b->to_ = (uint8_t)D;
                b->a_ = a;
                b->to2_ = t;
                B3_TAIL mmBus<S>(B3_PASS);
            }
            B3_SLOW;
        }
        flagsOf<S>(c, v);
        store<S>(c, b, f, t, q, v);
        B3_WROTE((timeRead<true>(u, f, w, hit)) + ww, ww);
    }
    // Read, change, write. xd: the operation, 0x80: with the constant imm2, else with register rd
    template <int S, int M> static void rmw(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = address<S, M>(c, u->rs, u->xs, u->imm);
        unsigned w, ww;
        uint32_t v;
        bool hit;
        uint8_t* const q = target<S>(b, a, ww);
        if (YAC68K_UNLIKELY(!q || !load<S>(c, b, f, a, 0, v, w, hit))) {
            undo<S, M>(c, u->rs);
            if (q) B3_LEARN(a, READ);
            else
                B3_LEARN(a, WRITE);
            B3_SLOW;
        }
        const uint32_t s = u->xd & 0x80 ? u->imm2 : R(c, u->rd);
        switch (u->xd & 0x7f) {
        case ADD: v = c->template add<S>(s, v, 0, false); break;
        case SUB: v = c->template sub<S>(s, v, 0, false); break;
        case AND: v = c->template logic<S>(v & s); break;
        case OR: v = c->template logic<S>(v | s); break;
        case EOR: v = c->template logic<S>(v ^ s); break;
        case NEG: v = c->template sub<S>(v, 0, 0, false); break;
        case NOT: v = c->template logic<S>(~v); break;
        default: {
            const uint32_t bit = 1u << (s & 7);
            c->flagZ_ = (v & bit) ? 0 : 1;
            v = (u->xd & 0x7f) == BCHG ? v ^ bit : (u->xd & 0x7f) == BCLR ? v & ~bit : v | bit;
        }
        }
        store<S>(c, b, f, a, q, v);
        B3_WROTE((timeRead<true>(u, f, w, hit)) + ww, ww);
    }
    template <int M> static void lea(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = address<4, M>(c, u->rs, u->xs, u->imm);
        R(c, u->rd) = a;
        B3_NEXT((time<false>(u, f)));
    }
    template <int M> static void pea(B3_ARGS) {
        B3_ENTER;
        const uint32_t v = address<4, M>(c, u->rs, u->xs, u->imm), a = c->a_[7] - 4;
        unsigned w, more;
        uint8_t* const q = pushAt(b, a, w, more);
        if (YAC68K_UNLIKELY(!q)) {
            B3_LEARN(a, WRITE);
            B3_SLOW;
        }
        c->a_[7] = a;
        push(c, b, f, a, q, v, more);
        B3_WROTE((time<true>(u, f)) + w + more, w);
    }
    template <int OP, int S> static void unary(B3_ARGS) { // NEG, NOT, CLR (MOVE), EXT (ADD), SWAP (SUB)
        B3_ENTER;
        const uint32_t v = R(c, u->rd);
        switch (OP) {
        case NEG: c->template setD<S>(u->rd, c->template sub<S>(v, 0, 0, false)); break;
        case NOT: c->template setD<S>(u->rd, c->template logic<S>(~v)); break;
        case ADD: {
            const uint32_t r = S == 4 ? sext16(v) : sext8(v);
            flagsOf<(S == 1 ? 4 : S)>(c, r);
            c->template setD<(S == 1 ? 4 : S)>(u->rd, r);
            break;
        }
        case SUB:
            R(c, u->rd) = v >> 16 | v << 16;
            flagsOf<4>(c, v >> 16 | v << 16);
            break;
        }
        B3_NEXT((time<false>(u, f)));
    }
    template <int OP> static void bit(B3_ARGS) { // on Dn
        B3_ENTER;
        const uint32_t k = 1u << ((u->xd ? u->imm : R(c, u->rs)) & 31);
        uint32_t& d = R(c, u->rd);
        c->flagZ_ = (d & k) ? 0 : 1;
        if (OP == BCHG) d ^= k;
        if (OP == BCLR) d &= ~k;
        if (OP == BSET) d |= k;
        B3_NEXT((time<false>(u, f)));
    }
    // By a constant (xd) or a register: at most the size of the operand, else another row (ROd: any)
    template <int S, int TYPE, bool LEFT> static void shifts(B3_ARGS) {
        B3_ENTER;
        const unsigned size = 8 * S;
        unsigned n = u->xd ? u->imm : R(c, u->rs) & 63;
        if (YAC68K_UNLIKELY(n > size)) {
            B3_SLOW;
        }
        const uint32_t v = R(c, u->rd) & Mask<S>::v;
        uint32_t r = v, over = 0;
        if (n == 0) {
            c->flagC_ = 0;
        } else {
            uint32_t out;
            if (TYPE == SH_RO) {
                const unsigned k = n & (size - 1);
                if (k) r = (LEFT ? v << k | v >> (size - k) : v >> k | v << (size - k)) & Mask<S>::v;
                out = LEFT ? r & 1 : r >> (size - 1) & 1;
            } else if (LEFT) {
                out = v >> (size - n) & 1;
                r = (uint32_t)((uint64_t)v << n) & Mask<S>::v;
                if (TYPE == SH_AS) {
                    if (n == size) {
                        over = v != 0;
                    } else {
                        const uint32_t t = v >> (size - 1 - n), all = (2u << n) - 1;
                        over = t != 0 && t != all;
                    }
                }
            } else if (TYPE == SH_AS) {
                const int32_t x = S == 4 ? (int32_t)v : S == 2 ? (int32_t)(int16_t)v : (int32_t)(int8_t)v;
                out = (uint32_t)(x >> (n - 1)) & 1;
                r = (uint32_t)(x >> (n > 31 ? 31 : n)) & Mask<S>::v;
            } else {
                out = v >> (n - 1) & 1;
                r = (uint32_t)((uint64_t)v >> n);
            }
            c->flagC_ = out;
            if (TYPE != SH_RO) c->flagX_ = out;
        }
        c->flagV_ = over;
        c->template setNZ<S>(r);
        c->template setD<S>(u->rd, r);
        B3_NEXT((time<false>(u, f)));
    }
    static void nop(B3_ARGS) {
        B3_ENTER;
        B3_NEXT((time<false>(u, f)));
    }
    static uint32_t& control(Core* c, uint32_t code) {
        return code == 0x800 ? c->inactiveSp_ : code == 0x801 ? c->vbr_ : c->caar_;
    }
    static void fromControl(B3_ARGS) {
        B3_ENTER;
        const uint32_t code = u->imm;
        R(c, u->rs) = code >= 0x800 ? control(c, code) : code == 2 ? c->cacr_ : code ? c->dfc_ : c->sfc_;
        B3_NEXT((time<false>(u, f)));
    }
    static void toControl(B3_ARGS) {
        B3_ENTER;
        const uint32_t code = u->imm, v = R(c, u->rs);
        if (code >= 0x800) control(c, code) = v;
        else if (code)
            c->dfc_ = v & 7;
        else
            c->sfc_ = v & 7;
        B3_NEXT((time<false>(u, f)));
    }
    static void exg(B3_ARGS) {
        B3_ENTER;
        const uint32_t v = R(c, u->rs);
        R(c, u->rs) = R(c, u->rd);
        R(c, u->rd) = v;
        B3_NEXT((time<false>(u, f)));
    }
    static YAC68K_ALWAYS_INLINE bool same64K(uint32_t a, uint32_t bytes) {
        return (a >> 16) == ((a + bytes - 1) >> 16) && !(a >> 24);
    }
    // MOVEM.L at 4n + 2
    static YAC68K_NOINLINE void movemLoadTwo(B3_ARGS) {
        const unsigned mode = b->mode_, n = u->rd;
        uint32_t a = mode == PI ? R(c, u->rs) : addressOf<4>(c, mode, u->rs, u->xs, u->imm);
        const Page& p = b->rp_[(a >> 16) & 255];
        if (YAC68K_UNLIKELY(!same64K(a, 4 * n) || !p.host || ((f & DATA) && (p.kind & b->odd_)))) {
            B3_LEARN(a, READ);
            B3_SLOW;
        }
        unsigned time = 0, bus = 0;
        for (uint32_t m = u->imm2, r = 0; m; m >>= 1, r++) {
            if (!(m & 1)) continue;
            Two t;
            (void)loadTwo(c, b, f, a, u->m, t);
            time += t.w - (t.w < 2 ? t.w : 2) + t.w2 - (t.w2 < 2 ? t.w2 : 2) + !t.bus;
            bus += t.bus;
            R(c, r) = t.v;
            a += 4;
        }
        if (mode == PI) R(c, u->rs) = a;
        if (bus > n) time += 2 * (bus - n);
        B3_NEXT((Blocks030::time<true>(u, f)) + time);
    }
    static YAC68K_NOINLINE void movemStoreTwo(B3_ARGS) {
        const unsigned mode = b->mode_, n = u->rd;
        uint32_t a = mode == PD ? R(c, u->rs) - 4 * n : addressOf<4>(c, mode, u->rs, u->xs, u->imm);
        const Page& p = b->wp_[(a >> 16) & 255];
        uint8_t* q = p.host + (a & 0xffff);
        if (YAC68K_UNLIKELY((uintptr_t)q + 4 * n > b->codeLo_ && (uintptr_t)q < b->codeLo_ + b->codeLen_)) {
            B3_SLOW;
        }
        const uint32_t m0 = u->imm2, first = a;
        if (mode == PD) {
            if (m0 >> u->rs & 1) R(c, u->rs) -= 4; // as it is stored
            a += 4 * n;
            q += 4 * n;
            for (int r = 15; r >= 0; r--) {
                if (!(m0 >> r & 1)) continue;
                a -= 4;
                q -= 4;
                storeTwo(c, b, f, a, q, R(c, (unsigned)r));
            }
            R(c, u->rs) = first;
        } else {
            for (uint32_t m = m0, r = 0; m; m >>= 1, r++) {
                if (!(m & 1)) continue;
                storeTwo(c, b, f, a, q, R(c, r));
                a += 4;
                q += 4;
            }
        }
        const unsigned w = p.w[1];
        unsigned top = w <= 2 ? (n - 1) * w : n * w + n * (w - 2);
        if (top > 255) top = 255;
        B3_WROTE((time<true>(u, f)) + 2 * n * w + 2 * n - (w < 2 ? w : 2), top);
    }
    // MOVEM. imm2: the registers (bit 0: D0), rd: how many
    template <int S, int M> static void movemLoad(B3_ARGS) {
        B3_ENTER;
        uint32_t a = M == PI ? R(c, u->rs) : address<S, M>(c, u->rs, u->xs, u->imm);
        const unsigned n = u->rd;
        const Page& p = b->rp_[(a >> 16) & 255];
        if (S == 4 && YAC68K_UNLIKELY((a & 3) == 2)) {
            b->mode_ = (uint8_t)M;
            B3_TAIL movemLoadTwo(B3_PASS);
        }
        if (YAC68K_UNLIKELY((a & (S - 1)) || !same64K(a, S * n) || !p.host || ((f & DATA) && (p.kind & b->odd_)))) {
            B3_LEARN(a, READ);
            B3_SLOW;
        }
        unsigned waits = 0, capped = 0;
        for (uint32_t m = u->imm2, r = 0; m; m >>= 1, r++) {
            if (!(m & 1)) continue;
            uint32_t v = 0;
            unsigned w = 0;
            bool hit;
            (void)load<S>(c, b, f, a, u->m, v, w, hit);
            waits += w;
            capped += w < 2 ? w : 2;
            R(c, r) = S == 2 ? sext16(v) : v;
            a += S;
        }
        if (M == PI) R(c, u->rs) = a;
        B3_NEXT((time<true>(u, f)) + waits - capped);
    }
    template <int S, int M> static void movemStore(B3_ARGS) {
        B3_ENTER;
        const unsigned n = u->rd;
        const uint32_t a = M == PD ? R(c, u->rs) - S * n : address<S, M>(c, u->rs, u->xs, u->imm);
        const Page& p = b->wp_[(a >> 16) & 255];
        if (YAC68K_UNLIKELY((a & (S - 1) & ~2u) || !same64K(a, S * n) || !p.host)) {
            B3_LEARN(a, WRITE);
            B3_SLOW;
        }
        if (S == 4 && YAC68K_UNLIKELY((a & 3) == 2)) {
            b->mode_ = (uint8_t)M;
            B3_TAIL movemStoreTwo(B3_PASS);
        }
        uint8_t* q = p.host + (a & 0xffff);
        if (YAC68K_UNLIKELY((uintptr_t)q + S * n > b->codeLo_ && (uintptr_t)q < b->codeLo_ + b->codeLen_)) {
            B3_SLOW;
        }
        uint32_t t = a;
        const uint32_t m0 = u->imm2;
        if (M == PD && (m0 >> u->rs & 1)) R(c, u->rs) -= S; // as it is stored
        if (M == PD && (f & DATA) &&
            (b->cacr_ & CACR_WA)) { // in the order of the chip: it decides what stays in the cache
            t = a + S * n;
            q += S * n;
            for (int r = 15; r >= 0; r--) {
                if (!(m0 >> r & 1)) continue;
                t -= S;
                q -= S;
                store<S>(c, b, f, t, q, R(c, (unsigned)r));
            }
        } else {
            for (uint32_t m = m0, r = 0; m; m >>= 1, r++) {
                if (!(m & 1)) continue;
                store<S>(c, b, f, t, q, R(c, r));
                t += S;
                q += S;
            }
        }
        if (M == PD) R(c, u->rs) = a;
        const unsigned w = p.w[S >> 1];
        unsigned top = w <= 2 ? (n - 1) * w : n * w + n * (w - 2);
        if (top > 255) top = 255;
        B3_WROTE((time<true>(u, f)) + n * w - (w < 2 ? w : 2), top);
    }
    static void link(B3_ARGS) {
        B3_ENTER;
        const uint32_t v = R(c, u->rs), a = c->a_[7] - 4;
        unsigned w, more;
        uint8_t* const q = pushAt(b, a, w, more);
        if (YAC68K_UNLIKELY(!q)) {
            B3_LEARN(a, WRITE);
            B3_SLOW;
        }
        push(c, b, f, a, q, v, more);
        c->a_[7] = a;
        R(c, u->rs) = a;
        c->a_[7] += u->imm;
        B3_WROTE((time<false>(u, f)) + w + more, w);
    }
    static void unlk(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = R(c, u->rs);
        uint32_t v;
        unsigned w;
        bool hit;
        if (YAC68K_UNLIKELY(!load<4>(c, b, f, a, 0, v, w, hit))) {
            Two t;
            if (!loadTwo(c, b, f, a, 0, t)) {
                B3_LEARN(a, READ);
                B3_SLOW;
            }
            v = t.v;
            w = t.w + t.more;
        }
        c->a_[7] = a + 4;
        R(c, u->rs) = v;
        B3_NEXT((time<false>(u, f)) + w);
    }

    template <int CC> static YAC68K_ALWAYS_INLINE bool holds(const Core* c) {
        switch (CC) {
        case 0: return true;
        case 2: return !(c->flagC_ | c->flagZ_);
        case 3: return (c->flagC_ | c->flagZ_) != 0;
        case 4: return !c->flagC_;
        case 5: return c->flagC_ != 0;
        case 6: return !c->flagZ_;
        case 7: return c->flagZ_ != 0;
        case 8: return !c->flagV_;
        case 9: return c->flagV_ != 0;
        case 10: return !c->flagN_;
        case 11: return c->flagN_ != 0;
        case 12: return c->flagN_ == c->flagV_;
        case 13: return c->flagN_ != c->flagV_;
        case 14: return !(c->flagZ_ | (c->flagN_ ^ c->flagV_));
        default: return (c->flagZ_ | (c->flagN_ ^ c->flagV_)) != 0;
        }
    }
    // A jump to an instruction of the same block. imm: the bits of the long words that it fetches there, imm2: its number,
    // xs: how much is taken off the time for the tail of this one, less what is at the end of the one before it
    template <bool KNOWN> YAC68K_ALWAYS_INLINE const Uop* local(Core*, const Uop* u, uint64_t& cyc, uint64_t& f) {
        const Block* const n = cur_;
        if (!KNOWN) {
            const uint32_t done = (2u << u->over) - 1, below = (u->imm & (0u - u->imm)) - 1;
            if (!icache_) f = bits_ | miss_;
            else
                f &= ~(uint64_t)(below & ~done); // forward: it does not fetch these
        }
        const unsigned m = (unsigned)f & u->imm, k = (m & (m - 1)) ? 2 : m ? 1 : 0;
        cyc += u->clk + ((u->x * k) >> u->dv) + k * ((unsigned)(f >> 32) & 0xff);
        late_ = u->top;
        from_ = (uintptr_t)u;
        fromBlock_ = n;
        return resumed_ = n->uops() + u->imm2;
    }
    // Whether again() has to come before it.
    // miss_: from the last look at the cache; since then the block has only filled some of them. If none of those that
    // it has gone through is there, there is nothing to look at again
    YAC68K_ALWAYS_INLINE bool stale(const Uop* u, uint64_t f) const {
        if (!icache_ || !miss_) return false;
        const uint32_t done = (2u << u->over) - 1, below = (u->imm & (0u - u->imm)) - 1;
        return (below & done) == done ? !(f & FILL) : (miss_ & done) != 0;
    }
    YAC68K_NOINLINE uint64_t again(Core* c, const Uop* u, uint64_t f) {
        commit(c, cur_, f, u->over);
        (void)verify(c, cur_, f); // (it is as it was)
        return f & ~(uint64_t)((u->imm & (0u - u->imm)) - 1);
    }
#define B3_LOCAL(KNOWN)                                                                                                \
    do {                                                                                                               \
        const int over = (int8_t)u->xs;                                                                                \
        u = b->template local<KNOWN>(c, u, cyc, f);                                                                    \
        const bool left = cyc >= end B3_OR_DEEP;                                                                       \
        cyc -= (uint64_t)(int64_t)over;                                                                                \
        if (YAC68K_UNLIKELY(left)) B3_TAIL atEnd(B3_PASS);                                                             \
        B3_TAIL u->fn(B3_PASS);                                                                                        \
    } while (0)
    // A branch that is taken: to another instruction of the block, to another block
    static YAC68K_NOINLINE void nearAgain(B3_ARGS) { // (apart: near() needs few registers without the call)
        f = b->again(c, u, f);
        B3_LOCAL(true);
    }
    static YAC68K_NOINLINE void near(B3_ARGS) {
        if (YAC68K_UNLIKELY(b->stale(u, f))) B3_TAIL nearAgain(B3_PASS);
        B3_LOCAL(false);
    }
    static YAC68K_NOINLINE void far(B3_ARGS) {
        cyc += u->clk;
        u = go(c, u, cyc, end, b, f, u->imm, b->block(u->imm2), u->top);
        if (YAC68K_UNLIKELY(!u)) return;
        B3_TAIL u->fn(B3_PASS);
    }
    static void bra(B3_ARGS) {
        B3_ENTER;
        B3_TAIL near(B3_PASS);
    }
    // Taken: clk, x for 1 << dv fetches, top, over: the number of the last long word fetched before. Not: hit, tail; hop:
    // how much smaller its head is (Bcc.B)
    template <int CC, bool LOCAL> static void bcc(B3_ARGS) {
        B3_ENTER;
        if (holds<CC>(c)) {
            if (LOCAL) B3_TAIL near(B3_PASS);
            f &= ~((uint64_t)1 << u->sh); // it does not fetch the next word
            B3_TAIL far(B3_PASS);
        }
        const unsigned k = (unsigned)(f >> u->sh) & 1;
        if (u->hop && YAC68K_UNLIKELY(u == b->resumed_ || u->m)) cyc += b->lessHead(u);
        B3_NEXT(u->hit + k * (u->tail + ((unsigned)(f >> 32) & 0xff)));
    }
    // The time was taken off for the head of the branch when it is taken; it is 2 clocks smaller when it is not
    YAC68K_NOINLINE unsigned lessHead(const Uop* u) const {
        unsigned over;
        const unsigned carry = carryAt(cur_, u, over), i = (unsigned)(u - cur_->uops()),
                       folded = i ? cur_->uops()[i - 1].top : 0;
        const unsigned h = cur_->hd((unsigned)(i)), l = h - u->hop;
        // clk and hit have their own heads with `folded`; the difference between the two for the real one
        return ((h < carry ? h : carry) - (h < folded ? h : folded)) -
               ((l < carry ? l : carry) - (l < folded ? l : folded));
    }
    // DBcc that does not branch: the condition is true, or the count is at its end. Then it reads the long word of the
    // target too, in place of the one that the pipeline holds
    template <bool LOCAL> static YAC68K_NOINLINE void dbccEnd(B3_ARGS) {
        const Block* const n = b->cur_;
        const unsigned i = (unsigned)(u - n->uops()), l1 = longOf(n, n->at(i) + 1u), l3 = longOf(n, n->at(i) + 3u);
        const bool yes = c->cond(u->rd);
        const uint32_t t = LOCAL ? (n->key & ~1u) + 2u * n->at(u->imm2) : u->imm, at = (n->key & ~15u) + 4 * l1;
        const uint64_t w = (f >> 32) & 0xff;
        if (YAC68K_UNLIKELY(b->icache_ ? !(f & FILL) : false)) {
            B3_SLOW;
        }
        unsigned k;
        const uint32_t next =
            ((2u << l3) - 1) & ~((2u << l1) - 1); // the long words of the next two words, but that one
        if (yes) {
            k = ((uint32_t)f & next) != 0;
            const uint64_t e = instr030[R30_DBCC_CC_TRUE];
            B3_NEXT(u->clk + k * (ncc30(e) - cc30(e) + w));
        }
        if (b->icache_) {
            const DirectCache<16, 4>& ic = c->cache_.c030.inst;
            b->commit(c, n, f, l1);
            f &= ~(uint64_t)((2u << l1) - 1);
            // (that at l1 can be in the pipeline and not in the cache)
            if (YAC68K_UNLIKELY(!ic.hit(t & ~3u, (t & ~0xffu) | (n->key & 1)) ||
                                !ic.hit(at, (at & ~0xffu) | (n->key & 1)))) {
                B3_SLOW;
            }
            k = ((uint32_t)f & next) != 0;
        } else {
            // (the long word at l1, or that behind it, is read once then)
            if (YAC68K_UNLIKELY(((t ^ at) & ~3u) == 0 || ((t ^ (at + 4)) & ~3u) == 0)) {
                B3_SLOW;
            }
            k = 2 + (longOf(n, n->at(i) + 2u) ==
                     l1); // the target; the long word at l1 again if it has the next word; the next
        }
        uint32_t& d = R(c, u->rs);
        d |= 0xffff;
        const uint64_t e = instr030[R30_DBCC_CC_FALSE_COUNT_EXPIRED], o = instr030[R30_DBCC_CC_FALSE_COUNT_NOT_EXPIRED];
        unsigned over; // its head is longer
        const int carry = (int)b->carryAt(n, u, over), h = head30(e), l = head30(o);
        cyc -= (uint64_t)(int64_t)((h < carry ? h : carry) - (l < carry ? l : carry));
        B3_NEXT(u->clk + cc30(e) - cc30(o) + (ncc30(e) - cc30(e)) * k / pre30(e) + k * w);
    }
    template <bool ALWAYS, bool LOCAL> static void dbcc(B3_ARGS) {
        B3_ENTER;
        uint32_t& d = R(c, u->rs);
        if (YAC68K_UNLIKELY(!(d & 0xffff) || (!ALWAYS && c->cond(u->rd)))) B3_TAIL dbccEnd<LOCAL>(B3_PASS);
        d = (d & 0xffff0000u) | ((d - 1) & 0xffff);
        if (LOCAL) B3_TAIL near(B3_PASS);
        B3_TAIL far(B3_PASS);
    }
    // M: BSR and the constant addresses, AI, DI, IX, PCX. imm: the address or displacement; rd: words of the instruction
    template <int M, bool CALL> static void jump(B3_ARGS) {
        B3_ENTER;
        const uint32_t t = address<4, M>(c, u->rs, u->xs, u->imm);
        if (YAC68K_UNLIKELY(!b->plain(t))) {
            B3_LEARN(t, READ);
            B3_SLOW;
        }
        unsigned top = 0;
        if (CALL) {
            const uint32_t a = c->a_[7] - 4;
            unsigned w = 0, more;
            uint8_t* const q = pushAt(b, a, w, more);
            // (JSR reads its first long word there before the push)
            if (YAC68K_UNLIKELY(!q || (uintptr_t)q - ((uintptr_t)b->rp_[t >> 16].host + (t & 0xfffc) - 3) < 7)) {
                B3_LEARN(a, WRITE);
                B3_SLOW;
            }
            const Block* const n = b->cur_;
            c->a_[7] = a;
            push(c, b, f, a, q, (n->key & ~1u) + 2u * (n->at((unsigned)(u - n->uops())) + u->rd), more);
            cyc += w + more;
            top = w;
        }
        top += u->top;
        cyc += u->clk;
        u = go(c, u, cyc, end, b, f, t, M == ABS ? b->block(u->imm2) : lookUp(b, t), top);
        if (YAC68K_UNLIKELY(!u)) return;
        B3_TAIL u->fn(B3_PASS);
    }
    // The long word at 4n + 2 as loadTwo() would get it
    static uint32_t peekTwo(const Core* c, const Blocks030* b, uint64_t f, uint32_t a, const uint8_t* h) {
        const DirectCache<16, 4>& d = c->cache_.c030.data;
        const uint32_t e = a + 2;
        const uint32_t x = (f & DATA) && d.hit(a, (a & ~0xffu) | b->fc_) ? d.data[d.slot(a)] : long32(h + (a & 0xfffc));
        const uint32_t y = (f & DATA) && d.hit(e, (e & ~0xffu) | b->fc_) ? d.data[d.slot(e)] : long32(h + (e & 0xfffc));
        return x << 16 | y >> 16;
    }
    static void rts(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = c->a_[7];
        uint32_t t;
        unsigned w;
        bool hit;
        if (const uint8_t* const h = pageOfTwo(b->rp_, a)) {
            t = peekTwo(c, b, f, a, h);
            Two two;
            if (YAC68K_UNLIKELY(!b->plain(t) || !loadTwo(c, b, f, a, 0, two))) {
                B3_LEARN(t, READ);
                B3_SLOW;
            }
            c->a_[7] = a + 4;
            cyc += u->clk + two.w + two.more;
            u = go(c, u, cyc, end, b, f, t, lookUp(b, t), u->top);
            if (YAC68K_UNLIKELY(!u)) return;
            B3_TAIL u->fn(B3_PASS);
        }
        if (f & DATA) { // nothing may change before it is sure where it goes
            if (YAC68K_UNLIKELY((a & 3) || (a >> 24))) {
                B3_LEARN(a, READ);
                B3_SLOW;
            }
            const DirectCache<16, 4>& d = c->cache_.c030.data;
            const uint8_t* const h = b->rp_[a >> 16].host;
            if (d.hit(a, (a & ~0xffu) | b->fc_)) t = d.data[d.slot(a)];
            else if (h)
                t = long32(h + (a & 0xffff));
            else {
                B3_LEARN(a, READ);
                B3_SLOW;
            }
            if (YAC68K_UNLIKELY(!b->plain(t))) {
                B3_LEARN(t, READ);
                B3_SLOW;
            }
        }
        if (YAC68K_UNLIKELY(!load<4>(c, b, f, a, 0, t, w, hit) || !b->plain(t))) {
            B3_LEARN(a, READ);
            B3_SLOW;
        }
        c->a_[7] = a + 4;
        cyc += u->clk + w;
        u = go(c, u, cyc, end, b, f, t, lookUp(b, t), u->top);
        if (YAC68K_UNLIKELY(!u)) return;
        B3_TAIL u->fn(B3_PASS);
    }

    // A long word at an even address that load() or loadTwo() would get, whose page is fast; and that load
    static uint32_t peek(const Core* c, const Blocks030* b, uint64_t f, uint32_t a, const uint8_t* h) {
        if (a & 3) return peekTwo(c, b, f, a, h);
        const DirectCache<16, 4>& d = c->cache_.c030.data;
        return (f & DATA) && d.hit(a, (a & ~0xffu) | b->fc_) ? d.data[d.slot(a)] : long32(h + (a & 0xffff));
    }
    static unsigned loadWaits(Core* c, Blocks030* b, uint64_t f, uint32_t a) {
        if (a & 3) {
            Two t;
            (void)loadTwo(c, b, f, a, 0, t);
            return t.w + t.w2; // (RTE: no clock for a second look-up, as in twoHits030(). A vector is aligned)
        }
        uint32_t v;
        unsigned w;
        bool hit;
        (void)load<4>(c, b, f, a, 0, v, w, hit);
        return w;
    }
    // RTE from a frame of four words, and TRAP, both from supervisor mode to supervisor mode
    static void rte(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = c->a_[7];
        const Page& p = b->rp_[(a >> 16) & 255];
        if (YAC68K_UNLIKELY((a & 1) || !same64K(a, 8) || !p.host || ((f & DATA) && (p.kind & b->odd_)))) {
            B3_LEARN(a, READ);
            B3_SLOW;
        }
        const uint32_t hi = peek(c, b, f, a, p.host), lo = peek(c, b, f, a + 4, p.host), t = hi << 16 | lo >> 16;
        if (YAC68K_UNLIKELY((lo & 0xf000) || (hi >> 28) != (c->mflag_ ? 3u : 2u) || !b->plain(t))) {
            B3_LEARN(t, READ);
            B3_SLOW;
        }
        cyc += u->clk + loadWaits(c, b, f, a);
        cyc += loadWaits(c, b, f, a + 4);
        c->a_[7] = a + 8;
        c->imask_ = (int)(hi >> 24 & 7);
        c->updateAttention();
        c->setCCR((uint8_t)(hi >> 16));
        u = go(c, u, cyc, c->attention_ ? 0 : end, b, f, t, lookUp(b, t), u->top);
        if (YAC68K_UNLIKELY(!u)) return;
        B3_TAIL u->fn(B3_PASS);
    }
    static void trap(B3_ARGS) {
        B3_ENTER;
        const uint32_t a = c->a_[7] - 8, v = c->vbr_ + u->imm;
        const Page &p = b->wp_[(a >> 16) & 255], &r = b->rp_[(v >> 16) & 255];
        uint8_t* const q = p.host ? p.host + (a & 0xffff) : nullptr;
        if (YAC68K_UNLIKELY((a & 1) || !same64K(a, 8) || !q || (v & 3) || (v >> 24) || !r.host ||
                            ((f & DATA) && (r.kind & b->odd_)) ||
                            // The frame goes over the vector: in memory, or in the data cache (the page can have other
                            // memory for reads than for writes)
                            (uintptr_t)q - (uintptr_t)(r.host + (v & 0xffff)) + 7 < 11 || a - v + 7 < 11 ||
                            ((uintptr_t)q + 8 > b->codeLo_ && (uintptr_t)q < b->codeLo_ + b->codeLen_))) {
            B3_LEARN(a, WRITE);
            B3_LEARN(v, READ);
            B3_SLOW;
        }
        const uint32_t t = long32(r.host + (v & 0xffff));
        if (YAC68K_UNLIKELY(peek(c, b, f, v, r.host) != t ||
                            !b->plain(t))) { // (the frame may take its place in the cache)
            B3_LEARN(t, READ);
            B3_SLOW;
        }
        const Block* const n = b->cur_;
        const uint32_t pc = (n->key & ~1u) + 2u * n->at((unsigned)(u - n->uops())) + 2;
        const uint32_t hi = (uint32_t)c->getSR() << 16 | pc >> 16, lo = pc << 16 | u->imm;
        unsigned w;
        if (a & 3) {
            storeTwo(c, b, f, a, q, hi);
            storeTwo(c, b, f, a + 4, q + 4, lo);
            w = p.w[1];
            cyc += 4 * w;
        } else {
            store<4>(c, b, f, a, q, hi);
            store<4>(c, b, f, a + 4, q + 4, lo);
            w = p.w[2];
            cyc += 2 * w;
        }
        c->a_[7] = a;
        cyc += u->clk + loadWaits(c, b, f, v);
        u = go(c, u, cyc, end, b, f, t, lookUp(b, t), u->top + w);
        if (YAC68K_UNLIKELY(!u)) return;
        B3_TAIL u->fn(B3_PASS);
    }

    // ------------------------------------------------ making a block

    struct Ea {
        int mode = REG, words = 0;
        uint8_t r = 0, x = 0, prog = 0;
        uint32_t imm = 0;
    };
    struct Maker {
        uint16_t w[2 * MAXL + 1];
        unsigned words; // that there are
        uint32_t pc;
        bool super;
        mutable bool full;
        bool have(unsigned i) const { return i < words; }
        // The effective address in bits 5-0 of o, whose extension words begin at number i
        bool ea(unsigned o, unsigned i, int size, Ea& e) const {
            const unsigned mode = o >> 3 & 7, r = o & 7;
            e = Ea();
            e.r = (uint8_t)(r + (mode ? 8 : 0));
            if (mode <= 1) return e.mode = REG, true;
            if (mode <= 4) return e.mode = (int)mode - 2 + AI, true;
            if (!have(i + 1)) return false;
            e.words = 1;
            const uint32_t x = w[i], at = pc + 2 * i;
            if (mode == 5) return e.mode = DI, e.imm = sext16(x), true;
            if (mode == 6 || r == 3) {
                if (x & 0x100) return full = true, false;
                e.mode = mode == 6 ? IX : PCX;
                e.prog = mode != 6;
                e.x = (uint8_t)(x >> 12 | (x & 0x800 ? 16 : 0) | (x >> 9 & 3) << 5);
                e.imm = sext8(x) + (mode == 6 ? 0 : at);
                return true;
            }
            e.mode = ABS;
            if (r == 0) return e.imm = sext16(x), true;
            if (r == 2) return e.imm = at + sext16(x), e.prog = 1, true;
            if (r == 4) e.mode = IMM;
            if (r == 4 && size < 4) return e.imm = size == 1 ? x & 0xff : x, true;
            if (r > 4) return false;
            e.words = 2;
            e.imm = x << 16 | w[i + 1];
            return true;
        }
    };
    template <int OP, int S> static Fn rdMode(int m) {
        switch (m) {
        case REG: return &rd<OP, S, REG>;
        case IMM: return &rd<OP, S, IMM>;
        case AI: return &rd<OP, S, AI>;
        case PI: return &rd<OP, S, PI>;
        case PD: return &rd<OP, S, PD>;
        case DI: return &rd<OP, S, DI>;
        case IX: return &rd<OP, S, IX>;
        case ABS: return &rd<OP, S, ABS>;
        default: return &rd<OP, S, PCX>;
        }
    }
    template <int OP> static Fn rdOf(int size, int m) {
        return size == 1 ? rdMode<OP, 1>(m) : size == 2 ? rdMode<OP, 2>(m) : rdMode<OP, 4>(m);
    }
    template <int OP> static Fn rdAn(int size, int m) { return size == 2 ? rdMode<OP, 2>(m) : rdMode<OP, 4>(m); }
    static Fn rdOp(int op, int size, int m) {
        switch (op) {
        case ADD: return rdOf<ADD>(size, m);
        case SUB: return rdOf<SUB>(size, m);
        case CMP: return rdOf<CMP>(size, m);
        case AND: return rdOf<AND>(size, m);
        case OR: return rdOf<OR>(size, m);
        case EOR: return m == REG ? rdEor<REG>(size) : rdEor<IMM>(size);
        case MOVE: return rdOf<MOVE>(size, m);
        case CMPI: return rdOf<CMPI>(size, m);
        default: return rdOf<TST>(size, m);
        }
    }
    template <int M> static Fn rdEor(int size) {
        return size == 1 ? &rd<EOR, 1, M> : size == 2 ? &rd<EOR, 2, M> : &rd<EOR, 4, M>;
    }
    template <int S, int V> static Fn stMode(int m) {
        switch (m) {
        case AI: return &st<S, V, AI>;
        case PI: return &st<S, V, PI>;
        case PD: return &st<S, V, PD>;
        case DI: return &st<S, V, DI>;
        case IX: return &st<S, V, IX>;
        default: return &st<S, V, ABS>;
        }
    }
    template <int V> static Fn stOf(int size, int m) {
        return size == 1 ? stMode<1, V>(m) : size == 2 ? stMode<2, V>(m) : stMode<4, V>(m);
    }
    template <int S, int M> static Fn mmTo(int m) {
        switch (m) {
        case AI: return &mm<S, M, AI>;
        case PI: return &mm<S, M, PI>;
        case PD: return &mm<S, M, PD>;
        case DI: return &mm<S, M, DI>;
        case ABS: return &mm<S, M, ABS>;
        default: return nullptr;
        }
    }
    template <int S> static Fn mmFrom(int m, int to) {
        switch (m) {
        case AI: return mmTo<S, AI>(to);
        case PI: return mmTo<S, PI>(to);
        case DI: return mmTo<S, DI>(to);
        case ABS: return mmTo<S, ABS>(to);
        default: return nullptr;
        }
    }
    static Fn mmOf(int size, int m, int to) {
        return size == 1 ? mmFrom<1>(m, to) : size == 2 ? mmFrom<2>(m, to) : mmFrom<4>(m, to);
    }
    template <int S> static Fn rmwMode(int m) {
        switch (m) {
        case AI: return &rmw<S, AI>;
        case PI: return &rmw<S, PI>;
        case PD: return &rmw<S, PD>;
        case DI: return &rmw<S, DI>;
        case IX: return &rmw<S, IX>;
        default: return &rmw<S, ABS>;
        }
    }
    static Fn rmwOf(int size, int m) { return size == 1 ? rmwMode<1>(m) : size == 2 ? rmwMode<2>(m) : rmwMode<4>(m); }
    template <int S> static Fn shiftOf(int type, bool left) {
        switch (type * 2 + left) {
        case SH_AS * 2: return &shifts<S, SH_AS, false>;
        case SH_AS * 2 + 1: return &shifts<S, SH_AS, true>;
        case SH_LS * 2: return &shifts<S, SH_LS, false>;
        case SH_LS * 2 + 1: return &shifts<S, SH_LS, true>;
        case SH_RO * 2: return &shifts<S, SH_RO, false>;
        case SH_RO * 2 + 1: return &shifts<S, SH_RO, true>;
        default: return nullptr;
        }
    }
    template <bool L> static Fn bccOf(int cc) {
        static const Fn t[16] = {nullptr,     nullptr,     &bcc<2, L>,  &bcc<3, L>, &bcc<4, L>,  &bcc<5, L>,
                                 &bcc<6, L>,  &bcc<7, L>,  &bcc<8, L>,  &bcc<9, L>, &bcc<10, L>, &bcc<11, L>,
                                 &bcc<12, L>, &bcc<13, L>, &bcc<14, L>, &bcc<15, L>};
        return t[cc];
    }
    template <int S> static Fn movemOf(bool toReg, int m) {
        if (toReg)
            return m == PI    ? &movemLoad<S, PI>
                   : m == AI  ? &movemLoad<S, AI>
                   : m == DI  ? &movemLoad<S, DI>
                   : m == ABS ? &movemLoad<S, ABS>
                              : nullptr;
        return m == PD    ? &movemStore<S, PD>
               : m == AI  ? &movemStore<S, AI>
               : m == DI  ? &movemStore<S, DI>
               : m == ABS ? &movemStore<S, ABS>
                          : nullptr;
    }

    // What an instruction does besides its rows
    enum Kind { GENERIC, PLAIN, READS, BRANCH, JUMP, LOOP };
    struct Made {
        Uop u;
        Kind kind = GENERIC;
        int words = 0; // its length, 0: not known (a GENERIC one ends the block then)
        bool writes = false;
        int bits = -1;   // the registers of a MOVEM
        uint8_t var = 0; // (Timing020)
    };
    static bool store(Made& d, const Ea& e, Fn fn) {
        d.u.fn = fn;
        d.kind = PLAIN;
        d.writes = true;
        d.u.rd = e.r, d.u.xd = e.x, d.u.imm2 = e.imm;
        return true;
    }
    static void source(Made& d, const Ea& e, Fn fn) {
        d.u.fn = fn;
        d.kind = e.mode == REG || e.mode == IMM ? PLAIN : READS;
        d.u.rs = e.r, d.u.xs = e.x, d.u.imm = e.imm, d.u.m = e.prog;
    }
    static void change(Made& d, const Ea& e, int size, int op, bool constant, unsigned r, uint32_t v) {
        source(d, e, rmwOf(size, e.mode));
        d.writes = true;
        d.u.xd = (uint8_t)(op | (constant ? 0x80 : 0));
        d.u.rd = (uint8_t)r;
        d.u.imm2 = v;
    }
    // The instruction at word a. All that is not found here is GENERIC
    static void decode(const Maker& k, unsigned a, Made& d) {
        const unsigned op = k.w[a], r = op & 7, r9 = op >> 9 & 7, sz = op >> 6 & 3, mode = op >> 3 & 7;
        const int size = 1 << sz;
        Uop& u = d.u;
        u = Uop();
        Ea e, t;
        d = Made();
        if (handlers_[index_[op]] == &thunk<&Core::opIllegal>) return;
        switch (op >> 12) {
        case 0: {
            const unsigned o = op >> 9 & 7;
            if (op & 0x100 || o == 4) {                              // bits
                if ((op & 0x138) == 0x108) return void(d.words = 2); // MOVEP
                const int c = op & 0x100 ? 0 : 1;
                static const int kOps[4] = {BTST, BCHG, BCLR, BSET};
                if (!k.ea(op, a + 1 + (unsigned)c, 1, e) || e.mode == IMM) return;
                d.words = 1 + c + e.words;
                const uint32_t n = c ? k.w[a + 1] & 0xff : 0;
                if (e.mode == REG) {
                    static const Fn kFn[4] = {&bit<BTST>, &bit<BCHG>, &bit<BCLR>, &bit<BSET>};
                    u.fn = kFn[sz], d.kind = PLAIN;
                    u.rd = e.r, u.rs = (uint8_t)r9, u.xd = (uint8_t)c, u.imm = n;
                } else if (sz == 0) {
                    source(d, e, rdMode<BTST, 1>(e.mode));
                    u.rd = (uint8_t)r9, u.xd = (uint8_t)c, u.imm2 = n;
                } else {
                    change(d, e, 1, kOps[sz], c != 0, r9, n);
                }
                return;
            }
            if (o == 7 && sz != 3 && k.have(a + 2) && k.ea(op, a + 2, size, e)) d.words = 2 + e.words; // MOVES
            if ((op & 0x3f) == 0x3c && sz < 2) d.words = 2;                                            // to SR, CCR
            if (sz == 3 || o == 7 || ((op & 0x3f) == 0x3c)) return;
            static const int kOps[8] = {OR, AND, SUB, ADD, 0, EOR, CMP, 0};
            if (!k.ea(0x3c, a + 1, size, t) || !k.ea(op, a + 1 + (unsigned)t.words, size, e)) return;
            d.words = 1 + t.words + e.words;
            if (e.mode == REG) {
                source(d, t, rdOp(kOps[o], size, IMM));
                u.rd = e.r;
            } else if (o == 6) {
                source(d, e, rdOp(CMPI, size, e.mode));
                u.imm2 = t.imm;
            } else {
                change(d, e, size, kOps[o], true, 0, t.imm);
            }
            return;
        }
        case 1:
        case 2:
        case 3: {
            const int s = op >> 12 == 1 ? 1 : op >> 12 == 2 ? 4 : 2;
            if (!k.ea(op, a + 1, s, e) || !k.ea(sz << 3 | (op >> 5 & 8) << 2 | r9, a + 1 + (unsigned)e.words, s, t))
                return;
            d.words = 1 + e.words + t.words;
            if (t.mode == REG) {
                source(d, e, t.r < 8 ? rdOp(MOVE, s, e.mode) : rdAn<MOVEA>(s, e.mode));
                u.rd = t.r;
            } else if (e.mode == REG || e.mode == IMM) {
                store(d, t, e.mode == REG ? stOf<REG>(s, t.mode) : stOf<IMM>(s, t.mode));
                u.rs = e.r, u.imm = e.imm;
            } else if (Fn fn = mmOf(s, e.mode, t.mode)) {
                source(d, e, fn);
                d.writes = true;
                u.rd = t.r, u.xd = t.x, u.imm2 = t.imm;
            }
            return;
        }
        case 4:
            if (op == 0x4e71) return d.words = 1, d.kind = PLAIN, void(u.fn = &nop);
            if (op == 0x4e75) return d.words = 1, d.kind = JUMP, void(u.fn = &rts);
            if (op == 0x4e73 && k.super) return d.words = 1, d.kind = JUMP, void(u.fn = &rte);
            if ((op & 0xfff0) == 0x4e40 && k.super)
                return d.words = 1, d.kind = JUMP, u.fn = &trap, void(u.imm = 4 * (32 + (op & 15)));
            if ((op & 0xfff8) == 0x4e50) {
                if (!k.have(a + 1)) return;
                return d.words = 2, d.kind = PLAIN, d.writes = true, u.fn = &link, u.rs = (uint8_t)(8 + r),
                       void(u.imm = sext16(k.w[a + 1]));
            }
            if ((op & 0xfff8) == 0x4e58)
                return d.words = 1, d.kind = PLAIN, u.fn = &unlk, void(u.rs = (uint8_t)(8 + r));
            if ((op & 0xfff8) == 0x4840)
                return d.words = 1, d.kind = PLAIN, u.fn = &unary<SUB, 4>, void(u.rd = (uint8_t)r);
            if ((op & 0xfff8) == 0x4880)
                return d.words = 1, d.kind = PLAIN, u.fn = &unary<ADD, 2>, void(u.rd = (uint8_t)r);
            if ((op & 0xfff8) == 0x48c0)
                return d.words = 1, d.kind = PLAIN, u.fn = &unary<ADD, 4>, void(u.rd = (uint8_t)r);
            if ((op & 0xfff8) == 0x49c0)
                return d.words = 1, d.kind = PLAIN, u.fn = &unary<ADD, 1>, void(u.rd = (uint8_t)r);
            if ((op & 0xfffe) == 0x4e7a) { // MOVEC, in supervisor mode; not to CACR, MSP, ISP
                if (!k.have(a + 1)) return;
                const unsigned x = k.w[a + 1], code = x & 0xfff;
                d.words = 2;
                if (!k.super || !(code <= 2 || (code >= 0x800 && code <= 0x802)) || (op == 0x4e7b && code == 2)) return;
                d.kind = PLAIN;
                d.var = code <= 2;
                u.fn = op & 1 ? &toControl : &fromControl;
                u.rs = (uint8_t)(x >> 12);
                u.imm = code;
                return;
            }
            if ((op & 0xf1c0) == 0x41c0) {
                if (!k.ea(op, a + 1, 4, e)) return;
                d.words = 1 + e.words;
                source(d, e,
                       e.mode == ABS  ? &rd<MOVEA, 4, IMM>
                       : e.mode == AI ? &lea<AI>
                       : e.mode == DI ? &lea<DI>
                       : e.mode == IX ? &lea<IX>
                                      : &lea<PCX>);
                d.kind = PLAIN;
                u.rd = (uint8_t)(8 + r9);
                return;
            }
            if ((op & 0xffc0) == 0x4840) {
                if (!k.ea(op, a + 1, 4, e)) return;
                d.words = 1 + e.words;
                source(d, e,
                       e.mode == ABS  ? &pea<ABS>
                       : e.mode == AI ? &pea<AI>
                       : e.mode == DI ? &pea<DI>
                       : e.mode == IX ? &pea<IX>
                                      : &pea<PCX>);
                d.kind = PLAIN;
                d.writes = true;
                return;
            }
            if ((op & 0xff80) == 0x4e80) {
                if (!k.ea(op, a + 1, 4, e)) return;
                const bool call = !(op & 0x40);
                d.words = 1 + e.words;
                source(d, e,
                       e.mode == ABS   ? (call ? &jump<ABS, true> : &jump<ABS, false>)
                       : e.mode == AI  ? (call ? &jump<AI, true> : &jump<AI, false>)
                       : e.mode == IX  ? (call ? &jump<IX, true> : &jump<IX, false>)
                       : e.mode == PCX ? (call ? &jump<PCX, true> : &jump<PCX, false>)
                                       : (call ? &jump<DI, true> : &jump<DI, false>));
                d.kind = JUMP;
                u.rd = (uint8_t)d.words;
                return;
            }
            if ((op & 0xfb80) == 0x4880) { // MOVEM
                const int s = op & 0x40 ? 4 : 2;
                const bool load = (op & 0x400) != 0;
                if (!k.have(a + 2) || !k.ea(op, a + 2, s, e)) return;
                d.words = 2 + e.words;
                uint32_t m = k.w[a + 1], q = 0;
                if (mode == 4) {
                    for (int i = 0; i < 16; i++) q |= (m >> i & 1) << (15 - i);
                    m = q;
                }
                int n = 0;
                for (int i = 0; i < 16; i++) n += m >> i & 1;
                Fn const fn = s == 4 ? movemOf<4>(load, e.mode) : movemOf<2>(load, e.mode);
                if (!n || !fn) return;
                source(d, e, fn);
                d.kind = PLAIN;
                d.writes = !load;
                d.bits = n;
                u.rd = (uint8_t)n, u.imm2 = m;
                return;
            }
            if ((op & 0xff00) == 0x4a00 && sz != 3) {
                if (!k.ea(op, a + 1, size, e)) return;
                d.words = 1 + e.words;
                return source(d, e, rdOp(TST, size, e.mode));
            }
            if ((op & 0xf900) == 0x4000 && sz != 3) { // NEGX, CLR, NEG, NOT
                if (!k.ea(op, a + 1, size, e)) return;
                d.words = 1 + e.words;
                if (r9 == 0) return;
                if (r9 == 1 && e.mode == REG) {
                    source(d, e, rdOp(MOVE, size, IMM));
                    u.rd = (uint8_t)r, u.imm = 0;
                } else if (r9 == 1) {
                    store(d, e, stOf<IMM>(size, e.mode));
                    u.imm = 0;
                } else if (e.mode == REG) {
                    d.kind = PLAIN, u.rd = (uint8_t)r;
                    u.fn = r9 == 2 ? (size == 1   ? &unary<NEG, 1>
                                      : size == 2 ? &unary<NEG, 2>
                                                  : &unary<NEG, 4>)
                                   : (size == 1   ? &unary<NOT, 1>
                                      : size == 2 ? &unary<NOT, 2>
                                                  : &unary<NOT, 4>);
                } else {
                    change(d, e, size, r9 == 2 ? NEG : NOT, true, 0, 0);
                }
                return;
            }
            if ((op & 0xf1c0) == 0x4180 || (op & 0xffc0) == 0x4800 || (op & 0xffc0) == 0x4ac0) // CHK, NBCD, TAS
                if (k.ea(op, a + 1, 2, e)) d.words = 1 + e.words;
            if ((op & 0xf9c0) == 0x40c0 && k.ea(op, a + 1, 2, e)) d.words = 1 + e.words; // MOVE from and to SR, CCR
            if ((op & 0xfff0) == 0x4e60) d.words = 1;                                    // MOVE USP
            if ((op & 0xff80) == 0x4c00 && k.have(a + 2) && k.ea(op, a + 2, 4, e))
                d.words = 2 + e.words; // MULx.L, DIVx.L
            return;
        case 5:
            if (sz == 3 && mode == 1) {
                if (!k.have(a + 1)) return;
                d.words = 2;
                const uint32_t to = k.pc + 2 * a + 2 + sext16(k.w[a + 1]);
                const unsigned cc = op >> 8 & 15;
                if (cc == 0 || !inPage(k.pc, to)) return;
                d.kind = LOOP;
                u.fn = cc == 1 ? &dbcc<true, false> : &dbcc<false, false>;
                u.rs = (uint8_t)r, u.rd = (uint8_t)cc, u.imm = to;
                return;
            }
            if (sz == 3) {
                if (mode == 7 && r >= 2) return;                  // TRAPcc
                if (k.ea(op, a + 1, 1, e)) d.words = 1 + e.words; // Scc
                return;
            }
            if (!k.ea(op, a + 1, size, e)) return;
            d.words = 1 + e.words;
            t.mode = IMM, t.imm = r9 ? r9 : 8;
            if (e.mode == REG && e.r >= 8) {
                source(d, t, op & 0x100 ? &rd<SUBA, 4, IMM> : &rd<ADDA, 4, IMM>);
                u.rd = e.r;
            } else if (e.mode == REG) {
                source(d, t, rdOp(op & 0x100 ? SUB : ADD, size, IMM));
                u.rd = e.r;
            } else {
                change(d, e, size, op & 0x100 ? SUB : ADD, true, 0, t.imm);
            }
            return;
        case 6: {
            const unsigned cc = op >> 8 & 15, b8 = op & 0xff;
            if (b8 == 0xff || !k.have(a + 1)) return;
            d.words = b8 ? 1 : 2;
            const uint32_t to = k.pc + 2 * a + 2 + (b8 ? sext8(b8) : sext16(k.w[a + 1]));
            u.imm = to;
            if (cc <= 1) {
                d.kind = JUMP;
                u.fn = cc ? &jump<ABS, true> : &jump<ABS, false>;
                u.rd = (uint8_t)d.words;
            } else if (inPage(k.pc, to)) {
                d.kind = BRANCH;
                u.fn = bccOf<false>((int)cc);
            }
            return;
        }
        case 7:
            d.words = 1, d.kind = PLAIN, u.fn = &rd<MOVE, 4, IMM>;
            u.rd = (uint8_t)r9, u.imm = sext8(op);
            return;
        case 8:
        case 9:
        case 11:
        case 12:
        case 13: {
            const unsigned line = op >> 12, om = op >> 6 & 7;
            if (om == 3 || om == 7) {
                const int s = line == 8 || line == 12 || om == 3 ? 2 : 4;
                if (!k.ea(op, a + 1, s, e)) return;
                d.words = 1 + e.words;
                if (line == 8) return; // DIVx.W
                if (line == 12) source(d, e, om == 3 ? rdMode<MULU, 2>(e.mode) : rdMode<MULS, 2>(e.mode));
                else
                    source(d, e,
                           line == 9    ? rdAn<SUBA>(s, e.mode)
                           : line == 11 ? rdAn<CMPA>(s, e.mode)
                                        : rdAn<ADDA>(s, e.mode));
                u.rd = (uint8_t)(line == 12 ? r9 : 8 + r9);
                return;
            }
            const int o = line == 8 ? OR : line == 9 ? SUB : line == 12 ? AND : line == 13 ? ADD : om >= 4 ? EOR : CMP;
            if (om >= 4 && mode <= 1 && !(line == 11 && mode == 0)) {
                d.words = 1; // (PACK, UNPK: 2)
                if (line == 8 && om > 4) d.words = 2;
                if (line == 12 && om > 4) { // EXG
                    d.kind = PLAIN, u.fn = &exg;
                    u.rs = (uint8_t)(r9 + (om == 5 && mode == 1 ? 8 : 0)), u.rd = (uint8_t)(r + (mode == 1 ? 8 : 0));
                }
                return;
            }
            if (!k.ea(op, a + 1, size, e)) return;
            d.words = 1 + e.words;
            if (om < 4) {
                source(d, e, rdOp(o, size, e.mode));
                u.rd = (uint8_t)r9;
            } else if (e.mode == REG) { // EOR Dn,Dn
                source(d, e, rdOp(EOR, size, REG));
                u.rs = (uint8_t)r9, u.rd = (uint8_t)r;
            } else {
                change(d, e, size, o, false, r9, 0);
            }
            return;
        }
        case 14: {
            if ((op & 0xf8c0) == 0xe8c0) { // bit fields
                if (k.have(a + 2) && k.ea(op, a + 2, 4, e)) d.words = 2 + e.words;
                return;
            }
            if (sz == 3) {
                if (k.ea(op, a + 1, 2, e)) d.words = 1 + e.words;
                return;
            }
            d.words = 1;
            const int type = (int)(op >> 3 & 3);
            Fn const fn = size == 1   ? shiftOf<1>(type, (op & 0x100) != 0)
                          : size == 2 ? shiftOf<2>(type, (op & 0x100) != 0)
                                      : shiftOf<4>(type, (op & 0x100) != 0);
            if (!fn) return;
            d.kind = PLAIN, u.fn = fn, u.rd = (uint8_t)r, u.rs = (uint8_t)r9;
            if (!(op & 0x20)) u.xd = 1, u.imm = r9 ? r9 : 8;
            return;
        }
        }
    }
    static bool inPage(uint32_t pc, uint32_t to) { return !((pc ^ to) >> 16) && !(to & 1) && (to & 0xffff) != 0xfffe; }

    // The times of d, an instruction at word a of n, whose rows are p, after a tail of `carry`. False: not here
    static bool times(const Block* n, unsigned a, Made& d, const Parts030& p, uint64_t notTaken, unsigned carry,
                      uint8_t& head) {
        Uop& u = d.u;
        const uint64_t ea = p.ea, op = p.op;
        const int hop = head30(op), hea = head30(ea) + (opHead30(ea) ? hop : 0), h = ea ? hea : hop;
        const int fetches = pre30(ea) + pre30(op), extra = ncc30(ea) + ncc30(op) - cc30(ea) - cc30(op);
        const int sum = cc30(ea) + cc30(op), tea = tail30(ea);
        // The words that it fetches
        const int from = (int)a + 2, count = d.kind == LOOP   ? 0
                                             : d.kind != JUMP ? d.words
                                             : isBra(n, a)    ? 0
                                                              : d.words - 1;
        unsigned mask = 0, first = 31;
        for (int i = from; i < from + count; i++) {
            if ((i + n->first) & 1) continue;
            const unsigned l = longOf(n, (unsigned)i);
            if (first == 31) first = l;
            mask |= 1u << (l - first);
        }
        const int over = ea ? (hop < tea ? hop : tea) : 0;
        if (mask > 3 || (d.kind == PLAIN ? fetches < 1 : fetches != 1 && fetches != 2 && fetches != 4)) return false;
        if (extra < 0 || h > 100 || sum - h - (d.kind == READS ? hop : over) < 0 || sum + extra > 200) return false;
        u.sh = (uint8_t)first, u.mask = (uint8_t)mask;
        u.dv = fetches == 1 ? 0 : fetches == 2 ? 1 : 2;
        head = (uint8_t)h;
        const int base = sum - (h < (int)carry ? h : (int)carry);
        u.top = d.bits >= 0 ? 0 : (uint8_t)tail30(op);
        u.nh = STATIC;
        const int reads = d.kind == READS || u.fn == &rts || u.fn == &unlk ? 1 : d.bits >= 0 && !d.writes ? d.bits : 0;
        const int writes = d.writes || (d.kind == JUMP && writes30(op)) ? (d.bits >= 0 ? d.bits : 1) : 0;
        if (reads > reads30(ea) + reads30(op) || writes > writes30(ea) + writes30(op) || (d.writes && !writes30(op)))
            return false;
        if (d.kind == READS) {
            if (!(p.how & H30_FETCH) || reads30(ea) != 1) return false;
            const int less = tea == 1 ? 1 : tea > 1 ? tea - 1 : 0, t = tea > 1 ? 1 : 0;
            u.clk = (uint8_t)base;
            u.x = (uint8_t)extra;
            u.hop = (uint8_t)hop;
            u.tail = (uint8_t)tea;
            u.hit = (uint8_t)(base - less);
            u.over = (uint8_t)(hop < t ? hop : t);
            return base - less - u.over >= 0;
        }
        u.clk = (uint8_t)(base - over);
        if (d.kind == PLAIN) {
            u.x = (uint8_t)((extra + over) / fetches);
            u.hit = (uint8_t)(2 * (extra + over) / fetches);
            return true;
        }
        u.x = (uint8_t)(extra + over);
        u.over = (uint8_t)longOf(n, a + (d.kind == JUMP && count ? (unsigned)d.words : 1u));
        if (d.kind == BRANCH) {
            const int l = head30(notTaken);
            u.hop = (uint8_t)(h - l);
            u.hit = (uint8_t)(cc30(notTaken) - (l < (int)carry ? l : (int)carry));
            u.tail = (uint8_t)(ncc30(notTaken) - cc30(notTaken));
            if (pre30(notTaken) != 1 || tail30(notTaken) || u.top || l > h) return false;
        }
        return true;
    }
    static bool isBra(const Block* n, unsigned a) { return word(n, a) >> 12 == 6; }

    // Jump i goes to another instruction of the block
    static void inside(const Block* n, Uop* us, const uint8_t* at, const uint8_t* hd, unsigned i, unsigned count) {
        Uop& u = us[i];
        const unsigned op = word(n, at[i]);
        const bool db = (op & 0xf0f8) == 0x50c8, b = op >> 12 == 6 && (op >> 8 & 15) != 1;
        if (u.fn == &other || (!db && !b)) return;
        unsigned j = 0;
        while (j < count && (n->key & ~1u) + 2u * at[j] != u.imm) j++;
        if (j == count) return;
        const unsigned h = hd[j], folded = j ? us[j - 1].top : 0;
        u.xs = (uint8_t)((h < u.top ? h : u.top) - (h < folded ? h : folded));
        u.imm = ((at[j] + n->first) & 1 ? 3u : 1u) << longOf(n, at[j]);
        u.imm2 = j;
        u.fn = db               ? (u.fn == &dbcc<true, false> ? &dbcc<true, true> : &dbcc<false, true>)
               : (op >> 8 & 15) ? bccOf<true>((int)(op >> 8 & 15))
                                : &bra;
    }

    Block* build(Core* c, uint32_t key, unsigned fails) {
        const uint32_t pc = key & ~1u;
        if (codeKey_ != (pc >> 16) + 1 + ((uint32_t)s_ << 16) && !newPage(c, pc)) return nullptr;
        if ((size_t)(top_ - free_) < sizeof(Block) + 4 * 16 + 8 + (MAXI + 1) * (sizeof(Uop) + 2) && !room(c))
            return nullptr;
        Block* const n = reinterpret_cast<Block*>(free_);
        uint32_t* const code = reinterpret_cast<uint32_t*>(n + 1);
        Uop us[MAXI + 1];
        uint8_t at[MAXI + 1], hd[MAXI + 1];
        n->key = key;
        n->gen = 0;
        n->fails = (uint8_t)fails;
        n->first = (uint8_t)(pc >> 1 & 7);
        n->entry = (uint16_t)((n->first & 1 ? 3 : 1) << n->lead());
        // The words as the pipeline would get them now
        const uint8_t* const host = codeHost_ + (pc & 0xfff0);
        const DirectCache<16, 4>& i = c->cache_.c030.inst;
        unsigned longs = (0x10000 - (pc & 0xfffc)) / 4;
        if (longs > MAXL) longs = MAXL;
        longs += n->lead();
        for (unsigned l = 0; l < 16; l++) code[l] = 0;
        Maker k;
        k.pc = pc;
        k.super = key & 1;
        for (unsigned l = n->lead(); l < longs; l++) {
            const uint32_t a = (pc & ~15u) + 4 * l;
            const uint32_t v = icache_ && i.hit(a, (a & ~0xffu) | s_) ? i.data[i.slot(a)] : long32(host + 4 * l);
            code[l] = v;
        }
        k.words = 2 * longs - n->first;
        for (unsigned w = 0; w < k.words; w++) k.w[w] = word(n, w);
        k.w[k.words] = 0;
        unsigned a = 0, count = 0, carry = 0, last = 1;
        // Where another block begins: this one ends there, so that the same instructions are not in many. But a loop around
        // that place stays in one block: it would go through two at each turn
        unsigned cut = 0;
        bool ended = false;
        Timing020& t = c->t020_;
        while (count < MAXI && a + 1 < k.words) {
            if (count && !cut && lookUp(this, pc + 2 * a)->key == key + 2 * a) cut = count, at[cut] = (uint8_t)a;
            Made d;
            k.full = false;
            decode(k, a, d);
            if (d.words && a + (unsigned)d.words + 1 >= k.words) {
                if (d.kind != JUMP || a + (unsigned)d.words >= k.words) break;
            }
            if (!d.words && count && a + 6 > k.words) break; // its words may just not be here
            const uint16_t op = k.w[a];
            uint8_t head = 0;
            if (d.kind != GENERIC) {
                Parts030 p;
                uint64_t notTaken = 0;
                t.ixKind[0] = t.ixKind[1] = K30_IX;
                t.var = d.var;
                t.n = 0;
                if (d.bits >= 0) t.n = (uint16_t)d.bits;
                if (d.kind == BRANCH) {
                    p.op = instr030[R30_BCC_TAKEN];
                    notTaken = instr030[op & 0xff ? R30_BCC_B_NOT_TAKEN : R30_BCC_W_NOT_TAKEN];
                } else if ((op & 0xf0f8) == 0x50c8) {
                    p.op = instr030[R30_DBCC_CC_FALSE_COUNT_NOT_EXPIRED];
                } else {
                    p = c->rowTime030(op);
                }
                if (!p.op || !times(n, a, d, p, notTaken, carry, head)) d.kind = GENERIC;
            }
            if (d.kind == GENERIC) {
                Uop g = Uop();
                g.fn = &other;
                g.nh = STATIC;
                d.u = g;
                head = 0;
            }
            Uop& u = us[count];
            u = d.u;
            at[count] = (uint8_t)a;
            hd[count] = head;
            if (d.kind >= BRANCH) u.imm2 = nowhere();
            if (count && us[count - 1].nh != STATIC) {
                us[count - 1].nh = (uint8_t)(head > us[count - 1].top ? head - us[count - 1].top : 0);
                if (d.kind == BRANCH) u.m = 1;
            }
            if (d.writes && d.kind != GENERIC && d.kind != JUMP) u.nh = 0;
            carry = u.top;
            last = a + 1;
            count++;
            if (cut && d.kind >= BRANCH && d.kind != JUMP && u.imm >= pc && u.imm < pc + 2 * at[cut]) cut = 0;
            if (d.kind == JUMP) {
                last = a + (unsigned)d.words;
                ended = true;
                break;
            }
            if (!d.words) {
                ended = true;
                break;
            }
            a += (unsigned)d.words;
        }
        if (!count) return nullptr;
        if (cut) count = cut, a = at[cut], ended = false;
        n->n = (uint8_t)(count - 1);
        if (!ended) {
            Uop& u = us[count];
            u = Uop();
            u.fn = &fall;
            u.imm = pc + 2 * a;
            u.imm2 = nowhere();
            u.nh = STATIC;
            if (us[count - 1].nh != STATIC) us[count - 1].nh = 0;
            at[count] = (uint8_t)a;
            hd[count] = 0;
            n->n = (uint8_t)count;
            last = a + 1;
        }
        n->h0 = hd[0];
        n->longs = (uint8_t)(longOf(n, last) + 1);
        n->want = (uint16_t)(((1u << n->longs) - 1) & ~((1u << n->lead()) - 1));
        n->ops = (uint8_t)((sizeof(Block) + 16 * (((size_t)n->longs + 3) / 4) + 7) / 8);
        for (unsigned i = 0; i < count; i++) inside(n, us, at, hd, i, count);
        Uop* const to = const_cast<Uop*>(n->uops());
        uint8_t* const more = reinterpret_cast<uint8_t*>(to + n->n + 1);
        for (unsigned i = 0; i <= n->n; i++) {
            to[i] = us[i];
            more[2 * i] = at[i];
            more[2 * i + 1] = hd[i];
        }
        forget(n);
        n->next = table_[place(key)];
        table_[place(key)] = (uint32_t)(reinterpret_cast<char*>(n) - reinterpret_cast<char*>(this));
        free_ = reinterpret_cast<char*>(((uintptr_t)(more + 2 * (n->n + 1)) + 7) & ~(uintptr_t)7);
        return n;
    }
};

template <int MODEL, bool HAS> struct RunBlocks030 {
    static void run(Core<MODEL>*, uint64_t) {}
};
template <int MODEL> struct RunBlocks030<MODEL, true> {
    static bool one(Core<MODEL>* c, typename Core<MODEL>::Blocks030* b) {
        const uint64_t valid = c->cache_.c030.inst.valid;
        const bool on = c->execOne();
        if (c->t020_.special || c->t020_.fetchLongs || valid != c->cache_.c030.inst.valid || c->attention_) b->newGen();
        return on;
    }
    static void run(Core<MODEL>* c, uint64_t end) {
        typedef typename Core<MODEL>::Blocks030 B;
        B* const b = static_cast<B*>(c->blocks_);
        if (!b->made) B::make(b);
        b->linkAt_ = nullptr;
        B::bottom(b);
        const bool goesOn = c->cycles_ == b->leftAt_;
        if (!goesOn) b->newGen();                                // step() may have changed the instruction cache
        b->leftAt_ = ~(uint64_t)0;                               // (a callback can leave with longjmp())
        if (goesOn && b->loopAt_ == c->pc_) B::again(c, b, end); // (not after a bus error: that can be at the end)
        do {
            while (c->cycles_ < end) {
                if (B::enter(c, b, end)) continue;
                b->slow = nullptr;
                bool on;
                if (b->away_) { // no blocks for code there, or with this state: likely also not for the next instructions
                    int n = 64;
                    do on = c->execOne();
                    while (on && --n && c->cycles_ < end);
                    b->away_ = false;
                    b->newGen();
                    if (!on) break;
                    continue;
                }
                uint32_t pc;
                do { // no block here. If none is made now, look again after a jump: most blocks begin at the target of one
                    pc = c->pc_;
                    on = one(c, b);
                } while (on && b->full_ && c->pc_ - pc <= 10 && c->cycles_ < end);
                if (!on) break;
            }
        } while (c->runsOn((int64_t)(end - c->cycles_)));
        b->leftAt_ = c->cycles_;
    }
};
template <int MODEL> void Core<MODEL>::runBlocks030(uint64_t end) { RunBlocks030<MODEL, MODEL == 3>::run(this, end); }

#undef B3_ARGS
#undef B3_PASS
#undef B3_TAIL
#undef B3_ALWAYS_TAIL
#undef B3_OR_DEEP
#undef B3_OR_DEEP_NEXT
#undef B3_LEAVE_LEARNT
#undef B3_LEAVE_DEEP
#undef B3_LEARN
#undef B3_ENTER
#undef B3_SLOW
#undef B3_NEXT
#undef B3_WROTE

} // namespace detail
} // namespace m68k
