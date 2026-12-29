// The MC68060's blocks: Core<MODEL> with MODEL == 6 (included from m68k_core.inc). Not on the chip; the results are
// the same without them. In use only if the program gave them memory (M68060Unit::setBlockMemory()).
//
// execOne() finds out everything about an instruction each time: what it is, its operands, its registers for the
// pairing and the stalls, its time. A block has this for a run of instructions: one Uop for each, a function and what
// it needs, made once. The functions call each other as the last thing that they do.
//
// What makes the results the same:
// - The instructions of a block are in the instruction cache, in lines that hold the same words as when it was made,
//   and the fetches would be translated without a table search and without a fault. When a line changes
//   (Unit040::dropCode()), the blocks with words in it are not used until current() has found the words again; when a
//   translation may have changed (atcGen_), no block is until its own has been looked up. The emulated cache does not
//   follow writes to memory, so these need no care
// - A block starts from one exact state of the pipelines (Past: what the last dispatches leave for the pairing and the
//   stalls). It is made by the functions of src/m68060_timing.inc, with the state that each instruction finds. The
//   same instructions after another past are another block
// - An operand that is in the data cache and in the ATC, and a write that the store buffer takes, are done here, for MOVE
//   also one to the Bus (busStore()). All else (a miss, a fault, a read from the Bus, instructions without a function here) goes through execOne(), from the exact
//   state before the instruction (put()). If it leaves what the block has expected, the block goes on (step())
// - A write that waits for the store buffer takes longer than its Uop says. That is counted here (store()); if it also
//   changes the time of the instructions after it, the block is left and another one found, for that past
// - The counters of the caches and ATCs, which step at each hit, are collected and added when the block is left
// - run() ends before the first instruction that would start at its end or later: each Uop looks
//
// Memory: Blocks at the start, then the blocks one after the other. When it is full, everything is dropped.

#if defined(__GNUC__)
#define YAC68K_LIKELY(x) __builtin_expect(!!(x), 1)
#define YAC68K_UNLIKELY(x) __builtin_expect(!!(x), 0)
#define YAC68K_PREFETCH(p) __builtin_prefetch(p)
#else
#define YAC68K_LIKELY(x) (x)
#define YAC68K_UNLIKELY(x) (x)
#define YAC68K_PREFETCH(p) (void)(p)
#endif

namespace m68k {
namespace detail {

// The calls from one Uop to the next are the last thing that each function does, so an optimizing compiler makes jumps of
// them. Where it does not, the stack grows until the block engine returns to run() (deep()). Clang is told to on x86-64
// and 64-bit ARM; on others, as 32-bit ARM, it can stop with an error at a call that has arguments on the stack
// (YAC68K_BLOCK_STACK: another limit, for a test, which has to work with Clang too)
#if defined(__has_cpp_attribute) && defined(__clang__) && !defined(YAC68K_BLOCK_STACK) &&                              \
    (defined(__x86_64__) || defined(_M_X64) || defined(__aarch64__) || defined(_M_ARM64))
#if __has_cpp_attribute(clang::musttail)
#define B6_TAIL [[clang::musttail]] return
#define B6_ALWAYS_TAIL
#endif
#endif
#ifndef B6_TAIL
#define B6_TAIL return
#endif
#if !defined(B6_ALWAYS_TAIL) && defined(_MSC_VER) && !defined(__clang__)
extern "C" void* _AddressOfReturnAddress(void); // (as in intrin.h)
#pragma intrinsic(_AddressOfReturnAddress)
#endif
// B6_LEAVE_DEEP: deep() is asked after every instruction, where all functions have large frames: without optimization
// (MSVC tells only that it is a debug build), or with the address sanitizer. B6_LEAVE_SLOW: also after an instruction whose function may have a larger frame than
// those for registers and near operands, where the stack is small
#if (defined(__GNUC__) && !defined(__OPTIMIZE__)) || defined(_DEBUG) || defined(__SANITIZE_ADDRESS__)
#define B6_LARGE_FRAMES
#elif defined(__has_feature) // Clang
#if __has_feature(address_sanitizer)
#define B6_LARGE_FRAMES
#endif
#endif
#if !defined(B6_ALWAYS_TAIL) && defined(B6_LARGE_FRAMES)
#define B6_LEAVE_DEEP                                                                                                  \
    if (YAC68K_UNLIKELY(deep(b))) B6_TAIL atEnd(B6_PASS)
#else
#define B6_LEAVE_DEEP
#endif
#if !defined(B6_ALWAYS_TAIL) && UINTPTR_MAX <= 0xffffffff
#define B6_LEAVE_SLOW                                                                                                  \
    if (YAC68K_UNLIKELY(deep(b))) B6_TAIL atEnd(B6_PASS)
#else
#define B6_LEAVE_SLOW B6_LEAVE_DEEP
#endif
// Without optimization a function has room for all variables of all functions that are inlined in it: 5 KB in some of
// those for MOVE. That is too much where the stack is small, so there these are functions of their own
#if !defined(B6_ALWAYS_TAIL) && UINTPTR_MAX <= 0xffffffff && defined(__GNUC__) && !defined(__OPTIMIZE__)
#define B6_INLINE inline
#else
#define B6_INLINE YAC68K_ALWAYS_INLINE
#endif
#define B6_ARGS Core *c, const Uop *u, uint64_t cyc, uint64_t end, Blocks *b, uint64_t steps
#define B6_PASS c, u, cyc, end, b, steps
#define B6_NEXT(time)                                                                                                  \
    do {                                                                                                               \
        cyc += (uint64_t)(time);                                                                                       \
        u++;                                                                                                           \
        B6_LEAVE_DEEP;                                                                                                 \
        B6_TAIL u->fn(B6_PASS);                                                                                        \
    } while (0)
#define B6_NEXT_SLOW(time)                                                                                             \
    do {                                                                                                               \
        cyc += (uint64_t)(time);                                                                                       \
        u++;                                                                                                           \
        B6_LEAVE_SLOW;                                                                                                 \
        B6_TAIL u->fn(B6_PASS);                                                                                        \
    } while (0)
#define B6_ENTER                                                                                                       \
    if (YAC68K_UNLIKELY(cyc >= end)) B6_TAIL atEnd(B6_PASS)
// The same for the last Uop of a block
#define B6_ENTER_LAST                                                                                                  \
    if (YAC68K_UNLIKELY((int)(cyc >= end) | (int)deep(b))) B6_TAIL atEnd(B6_PASS)
#define B6_SLOW B6_TAIL step(B6_PASS)
#define B6_LEAVE B6_TAIL leaveSlow(B6_PASS)
// After load() or loadFor(), which may have read a line
#define B6_SLOW_AFTER(t)                                                                                               \
    do {                                                                                                               \
        takeBack(c, b, t);                                                                                             \
        B6_SLOW;                                                                                                       \
    } while (0)

template <int MODEL> struct Core<MODEL>::Blocks {
    typedef M68060Unit Unit6;
    static constexpr uint64_t AHEAD = M68060Unit::BUS_AHEAD;

    // What the instructions before leave for the pairing, the stalls and the time of the next ones (Timing060, and
    // Timing020::carry). While pairable is 0 the members after it are 0
    // (a build without a C library has no memcmp())
    static B6_INLINE bool differs(const void* x, const void* y) { // 24 bytes
        uint64_t a[3], b[3];
        YAC68K_MEMCPY(a, x, sizeof a);
        YAC68K_MEMCPY(b, y, sizeof b);
        return ((a[0] ^ b[0]) | (a[1] ^ b[1]) | (a[2] ^ b[2])) != 0;
    }
    struct Past {
        uint16_t changed, quick, loaded, prevChanged, prevQuick, prevLoaded, lastExec, lastAddr;
        uint8_t lastStall, lastMoveL, lastOpL, lastMem, pairable, carry;
        uint8_t used, zero;
        bool same(const Past& o) const { return !differs(this, &o); } // (no gaps: below)
    };
    static_assert(sizeof(Past) == 24, "same() compares all bytes");
    struct Uop;
    typedef void (*Fn)(B6_ARGS);
    enum : uint8_t { ODD_WAIT = 1, SECOND = 4, FORCED = 8, OPCODE = 32, INDEXED = 64 }; // odd: a wait for the bus changes what follows;
    // SECOND: it is beside the one before; FORCED: a branch of 1 clock, not 0, after one of 0 (for way 1 the next bit);
    // OPCODE: it leaves the word after it in curOp_; INDEXED: a MOVE with an indexed mode, also one that is another here,
    // as it is without the index register
    struct alignas(8) Uop { // (last_ has flags in the lowest bits; a Way comes behind the last one)
        Fn fn;
        uint32_t imm, imm2;    // a constant or displacement of the source and of the destination
        uint8_t rs, rd;        // registers of the source and the destination
        uint8_t xs, xd;        // their index registers: bits 3-0 Rn, bit 4 long, bits 6-5 scale
        uint8_t ms, md;        // their modes, where one function has several
        uint8_t clk, row, stall; // its time if it waits for nothing; the time of its row and its stall
        uint8_t odd;
        uint8_t w;             // its first word in Block::words()
        uint8_t dispatch;      // the Uop of the last dispatch before it, NONE: in a block before
        uint8_t fault;         // what it leaves in faultPc_ (words from its start, 0: nothing)
        uint8_t at;            // its place in the block
        uint16_t past;         // before it
    };
    static_assert(alignof(Uop) >= 8 && sizeof(Uop) % 8 == 0, "TAKEN, WAITED and STEPPED need the lowest three bits");
    static_assert(sizeof(void*) > 8 || sizeof(Uop) <= 32, "many Uops are read: they should take few lines of the host's cache");
    enum : uint8_t { NONE = 0xff, FAULT_TARGET = 0xff };
    struct Block;
    // Behind the last Uop of a block that ends with a branch or jump, two of these: [0] the way to the next instruction,
    // [1] to the target. One that ends with a jump to anywhere has only [1], and in [0] the clocks for a jump backward
    // (clk) and forward (unknown)
    struct alignas(8) Way {
        Block* next;    // nowhere_: not found yet
        uint64_t steps; // the fetches of the block, and of the jump
        uint32_t target; // the address; in [0] what M68060Unit::branchTag() gives for the branch
        // The clocks of it: if the branch cache is off, or it is on and has predicted this way (or need not have, forward
        // to the next instruction); if it has no entry; if it has predicted the other way. entry: the one that it had last
        uint8_t clk, unknown, wrong, entry;
    };
    // A block in the list of a line of the instruction cache (users_), as offsets from this object; 0: none
    struct Use {
        uint32_t next, block;
        int32_t line; // -1: in no list, as the line has changed
    };
    struct alignas(8) Block { // (as the Uops behind it: last_ has flags in the lowest bits)
        uint32_t gen;      // gen_ when it was made or checked last
        uint32_t xlat;     // the gen_ at which its fetches were last known to go to pa
        uint32_t pc, pa;   // its first word; pa: of its line of 16 bytes
        uint32_t cutAt;    // cut: the address of the first word that was not in the cache
        uint32_t fetches[2], jumped; // steps of the fetches: to its end (see Way), and those of a jump to it
        uint16_t past, after[2], slow[2]; // after a way: as long as Way::clk says, and longer (unknown, wrong)
        uint16_t codeAt;   // the bytes from here to its words
        uint8_t cfg, base; // base: words before the first one in its long word
        uint8_t words, fall; // of words(); the place of the instruction after it
        uint8_t n;         // Uops, without the one at its end that leaves it
        bool noFall, cut;  // the words after the branch were not in the cache; and are not in another page
        bool atc;          // the fetches go through the ATC
        bool folds;        // its first instruction can be a branch of 0 clocks: only then Past::carry matters
        uint32_t chain;    // the link to the next one in the same place of table_
        Uop* uops() { return reinterpret_cast<Uop*>(this + 1); }
        const Uop* uops() const { return reinterpret_cast<const Uop*>(this + 1); }
        uint16_t* code() { return reinterpret_cast<uint16_t*>(reinterpret_cast<char*>(this) + codeAt); }
        // Behind the words: the lines of the cache with them
        unsigned lines() const { return ((pc & 12) + 2u * words + 15) >> 4; }
        Use* uses() { return reinterpret_cast<Use*>(code() + words); }
        const uint16_t* code() const { return reinterpret_cast<const uint16_t*>(reinterpret_cast<const char*>(this) + codeAt); }
    };
    static Block* blockOf(const Uop* u) { return reinterpret_cast<Block*>(const_cast<Uop*>(u - u->at)) - 1; }
    static B6_INLINE Way& wayOf(const Uop* u, int way) {
        return reinterpret_cast<Way*>(const_cast<Uop*>(u + 1))[way];
    }
    // Where the operands of 16 bytes of logical addresses are, checked once (place()). key: the address, SUPER and
    // UNCACHED in the bits that an aligned operand of 1, 2 or 4 bytes does not have
    enum : uint32_t { SUPER = 8, UNCACHED = 4, LINE_BUSY = 1 };
    enum : uint32_t { CACHE_STEP = 1, ATC_STEP = 0x10000 };
    struct Place {
        uint32_t key;
        uint32_t steps;  // for dSteps_
        uint32_t* line;  // of the data cache, or nullptr
        uint32_t* tag;   // of it, which is still this line if (*tag & mask) == want
        uint32_t want, mask;
        uint8_t* host;   // the memory, for reads that are not cached and writes that are not copyback
        uint32_t lines;  // no line: linesAt() then, as a new line can be this one
        bool precise;    // a write that the instruction waits for
        uint8_t waits[3]; // wait states of 1, 2 and 4 bytes
        uint32_t busKey, pa; // a write through the store buffer with a callback of the Bus: as key; for busStore()
    };
    // A block begins in a line of the instruction cache and has no instruction that begins after the next line: MAXI and
    // MAXW (from its long word on) are enough
    enum { MAXI = 16, MAXW = 32, PLACES = Unit040::NEARS, TABLE = 8192, PASTS = 2048, SEEN = 4096 };
    // Clocks until run() is seen again. At most so many that no field of steps overflows
    enum { LONGEST = 8192 };
    // Without B6_ALWAYS_TAIL the calls may stay on the stack. deep(): there are STACK bytes of them, so the block has to be
    // left; run() goes on with it at once. Asked by the last Uop of each block (a block has no loop in it), where another
    // one is found for the rest of a block (again(), onward()), and after an instruction in the core (step()). So from one
    // time to the next it is at most the instructions of one block, each once, and what is done to find the next block.
    // 32-bit builds, where that has to be less than 5 KB, also ask after each one with an operand in memory that is not
    // near (B6_LEAVE_SLOW). The first instruction of a block runs before anything is asked again: its function, step() and
    // put() come on top of STACK, so none of them may have a large frame there (B6_INLINE)
    // The stack has to grow to lower addresses
#ifdef B6_ALWAYS_TAIL
    static YAC68K_ALWAYS_INLINE void bottom(Blocks*) {}
    static YAC68K_ALWAYS_INLINE bool deep(const Blocks*) { return false; }
#else
#ifdef YAC68K_BLOCK_STACK
    static constexpr uintptr_t STACK = YAC68K_BLOCK_STACK;
#else
    static constexpr uintptr_t STACK = UINTPTR_MAX > 0xffffffff ? 40 * 1024 : 3 * 1024;
#endif
    uintptr_t low_;
    // Where the stack is now, about. __builtin_frame_address() makes GCC keep a frame pointer in each function that asks,
    // which costs much of the time of a branch; so the stack pointer itself where its name is known. (Not the address of a
    // variable: a sanitizer can have it elsewhere)
    static YAC68K_ALWAYS_INLINE uintptr_t stackNow() {
#if defined(__GNUC__) && (defined(__aarch64__) || defined(__arm__) || defined(__x86_64__) || defined(__i386__))
        uintptr_t sp;
#if defined(__aarch64__)
        __asm__("mov %x0, sp" : "=r"(sp)); // (x: also where a pointer has 32 bits)
#elif defined(__arm__)
        __asm__("mov %0, sp" : "=r"(sp));
#elif defined(__x86_64__)
        __asm__("{mov %%rsp, %q0|mov %q0, rsp}" : "=r"(sp)); // AT&T syntax, or that of -masm=intel
#else
        __asm__("{mov %%esp, %0|mov %0, esp}" : "=r"(sp));
#endif
        return sp;
#elif defined(__GNUC__) || defined(__clang__)
        return (uintptr_t)__builtin_frame_address(0);
#elif defined(_MSC_VER)
        return (uintptr_t)_AddressOfReturnAddress();
#else
        volatile char here;
        return (uintptr_t)&here;
#endif
    }
    static YAC68K_ALWAYS_INLINE void bottom(Blocks* b) {
        const uintptr_t at = stackNow();
        b->low_ = at > STACK ? at - STACK : 0;
    }
    static YAC68K_ALWAYS_INLINE bool deep(const Blocks* b) { return stackNow() < b->low_; }
#endif

    Block* cur_;        // the block that runs
    uintptr_t last_;    // the last Uop of the one before it, or 0, and flags of this pass of the block:
    enum : uintptr_t { TAKEN = 1, WAITED = 2, STEPPED = 4 }; // came by a jump; waited_ and stepped_ are of it
    const Uop* waited_;  // the last one in it that waited for the bus, and its stall then (Timing060::lastStall)
    const Uop* rest_;    // the one in cur_ before which run() ended, or nullptr
    const Uop* stepped_; // the one after the last instruction that went through execOne()
    uint8_t waitedFor_;
    uint32_t gen_, bias_, nearBias_; // nearBias_: with LINE_BUSY while a line is read, then no key fits
    uint32_t noTag_;
    uint8_t why_, cfg_;
    bool esb_, full_, blocked_;
    enum : uint8_t { END, SLOW, AGAIN, STOPPED };
    uint32_t serial_, codeGen_, atcGen_, atcCode_, dataCfg_;
    char *arena_, *free_, *top_;
    typedef Unit040::Near Near;
    Near near_[3 * PLACES]; // lines of the data cache: reads, then writes (copyback, dirty already)
    Place read_[PLACES], write_[PLACES];
    // What place() has found for 4 KB, valid as long as the places
    struct Page {
        uint32_t key; // address | bias_, or NO_PAGE
        uint32_t pa, steps;
        uint8_t* host;
        uint8_t mode, waits[3], rest; // rest: of the further long words of a line
    };
    enum : uint32_t { PAGES = 32, NO_PAGE = ~0u };
    struct None { // build() has made nothing. pc: odd, if there is none
        uint32_t pc, what, code, gen;
        uint32_t op; // its first word if that is why, for any past; or NO_OP
    };
    enum : uint32_t { NONES = 256, NO_OP = 0x10000 };
    None none_[NONES];
    // What find() has found last: near together, while the blocks and table_ are far apart
    struct Found {
        uint32_t pc, past;
        Block* block; // or nowhere_
    };
    enum : uint32_t { FOUNDS = 2048 };
    Found found_[FOUNDS];
    struct Later { // after(): key: past, and from bit 16 the stall + 1 or 0; NO_PAGE: none
        uint32_t key, past;
    };
    enum : uint32_t { LATERS = 512 };
    Later laters_[LATERS];
    uint32_t noOp_; // make(): as None::op
    Page pages_[2][PAGES]; // for reads, for writes
    // The key of the read, or of the write with WRITE_MISS, for which place() has just found no line, or NO_PAGE
    enum : uint32_t { WRITE_MISS = 2 };
    uint32_t miss_;
    uint32_t pagesUsed_[2], used_[2][PLACES / 32]; // bits: those of pages_, read_ and write_ that may have a key
    Block nowhere_;
    struct Undo {
        uint64_t busFree, lineFree;
        uint32_t tag, data[4];
        int line;
    } undo_; // what fill() has changed last, if it has pushed nothing (Late::clean)
    // Links to blocks: from bit 20 a part of the hash of the one that it leads to, so that most others are not looked at;
    // below, its place from this object in UNITs. 0: none
    enum : uint32_t { LINK = (1u << 20) - 1, UNIT = 32 };
    // Behind this object: at least TABLE and PASTS, and more if there is more memory; the masks: their number - 1
    uint32_t* table_;
    Past* pasts_;
    uint32_t* branches_; // M68060Unit::branches_
    uint32_t tableMask_, pastMask_, pastCount_;
    uint16_t seen_[SEEN];
    uint32_t users_[Unit6::LINES];
    // While a block is made
    uint16_t w_[MAXW];
    Uop u_[MAXI + 1];

    static constexpr size_t LEAST = 64 * 1024; // besides this object
    static Blocks* make(void* memory, size_t size) {
        static_assert(64 + sizeof(Blocks) + TABLE * sizeof(uint32_t) + PASTS * sizeof(Past) + LEAST <= M68060Unit::MIN_BLOCK_MEMORY,
                      "MIN_BLOCK_MEMORY has to be enough");
        const uintptr_t at = ((uintptr_t)memory + 63) & ~(uintptr_t)63;
        const size_t lost = (size_t)(at - (uintptr_t)memory);
        // (all of these types are trivial to make, so an array of unsigned char has them where they are first written: P0593)
        Blocks* b = reinterpret_cast<Blocks*>(at);
        size_t pasts = PASTS; // (a program of many instructions has many; if they are too few, all blocks are made again)
        while (pasts < 32768 && 2 * pasts * sizeof(Past) <= size / 8) pasts *= 2;
        size_t table = TABLE; // (for a block in 256 bytes; place() has 16 bits)
        while (table < 65536 && table * 256 < size) table *= 2;
        const uintptr_t behind = at + ((sizeof(Blocks) + 63) & ~(size_t)63);
        b->table_ = reinterpret_cast<uint32_t*>(behind);
        b->tableMask_ = (uint32_t)table - 1;
        b->pasts_ = reinterpret_cast<Past*>(behind + table * sizeof(uint32_t));
        b->pastMask_ = (uint32_t)pasts - 1;
        b->arena_ = reinterpret_cast<char*>((behind + table * sizeof(uint32_t) + pasts * sizeof(Past) + 63) & ~(uintptr_t)63);
        const size_t reach = (size_t)LINK * UNIT; // more would have no link
        b->top_ = size - lost > reach ? reinterpret_cast<char*>(at + reach) : static_cast<char*>(memory) + size;
        b->drop();
        return b;
    }
    void drop() {
        free_ = arena_;
        full_ = false;
        cur_ = nullptr;
        last_ = 0;
        waited_ = stepped_ = rest_ = nullptr;
        waitedFor_ = 0;
        serial_ = 1;
        cfg_ = 0;
        gen_ = 1 << 8;
        bias_ = nearBias_ = 0;
        why_ = 0;
        esb_ = blocked_ = false;
        noTag_ = 0;
        nowhere_ = Block(); // (gen: 0)
        hint_ = Miss();
        hintFirst_ = 0;
        codeGen_ = atcGen_ = atcCode_ = 0;
        dataCfg_ = ~0u; // that of no CACR: look() forgets the places
        pastCount_ = 0;
        for (uint32_t i = 0; i <= tableMask_; i++) table_[i] = 0;
        for (int i = 0; i < SEEN; i++) seen_[i] = 0;
        for (int i = 0; i < Unit6::LINES; i++) users_[i] = 0;
        for (uint32_t i = 0; i <= pastMask_; i++) pasts_[i].used = 0;
        miss_ = NO_PAGE;
        for (uint32_t i = 0; i < FOUNDS; i++) found_[i].pc = 1, found_[i].block = &nowhere_;
        for (uint32_t i = 0; i < LATERS; i++) laters_[i].key = NO_PAGE;
        for (uint32_t i = 0; i < NONES; i++) none_[i].pc = 1;
        for (int unit = 0; unit < 2; unit++) {
            pagesUsed_[unit] = ~0u;
            for (uint32_t n = 0; n < PLACES / 32; n++) used_[unit][n] = ~0u;
        }
        for (int i = 0; i < PLACES; i++) {
            read_[i].tag = write_[i].tag = &noTag_;
            near_[2 * PLACES + i].steps = 0;
        }
        forgetPlaces();
    }
    // In the key of a place of near_ for writes: they go through the store buffer to memory that has a pointer, that of
    // write_, and into the line if there is one. (Like noKey() it is in the bits 11-4, so no line has this key)
    enum : uint32_t { THROUGH = 0x800 };
    static uint32_t noKey(uint32_t i) { return (i ^ 1) << 4; } // as Unit040::dropNear()
    // Only those that place() has been called for since the last time: some programs come here thousands of times a frame
    void forgetPlaces() {
        for (int unit = 0; unit < 2; unit++) {
            for (uint32_t m = pagesUsed_[unit]; m; m &= m - 1) pages_[unit][lowest(m)].key = NO_PAGE;
            pagesUsed_[unit] = 0;
            for (uint32_t n = 0; n < PLACES / 32; n++) {
                for (uint32_t m = used_[unit][n]; m; m &= m - 1) forgetPlace(unit, 32 * n + lowest(m));
                used_[unit][n] = 0;
            }
        }
    }
    void forgetPlace(int unit, uint32_t i) {
        Place* const places = unit ? write_ : read_;
        Place& p = places[i];
        p.key = p.busKey = near_[unit * PLACES + i].key = noKey(i);
    }
    // The same for the addresses that are this one but for the bits that are not in mask, at least 4 KB
    void forgetPage(uint32_t a, uint32_t mask) {
        a &= mask;
        for (int unit = 0; unit < 2; unit++) {
            for (uint32_t m = pagesUsed_[unit]; m; m &= m - 1)
                if ((pages_[unit][lowest(m)].key & mask) == a) pages_[unit][lowest(m)].key = NO_PAGE;
            for (uint32_t n = 0; n < PLACES / 32; n++)
                for (uint32_t m = used_[unit][n]; m; m &= m - 1) {
                    const uint32_t i = 32 * n + lowest(m);
                    const Place* const places = unit ? write_ : read_;
                    const Place& p = places[i];
                    // (all of them, if one is of the page: that is right for each)
                    if ((p.key & mask) == a || (p.busKey & mask) == a || (near_[unit * PLACES + i].key & mask) == a) forgetPlace(unit, i);
                }
        }
    }

    // ------------------------------------------------ the past

    static void clearPast(Past& p) {
        p.changed = p.quick = p.loaded = p.prevChanged = p.prevQuick = p.prevLoaded = p.lastExec = p.lastAddr = 0;
        p.lastStall = p.lastMoveL = p.lastOpL = p.lastMem = p.pairable = p.carry = p.zero = 0;
        p.used = 1;
    }
    static Past pastOf(const Core* c) {
        const Timing060& m = c->unit060_->time_;
        Past p;
        clearPast(p);
        p.changed = m.changed;
        p.quick = m.quick;
        p.loaded = m.loaded;
        p.pairable = m.pairable;
        p.carry = c->t020_.carry & 1;
        if (m.pairable) {
            p.prevChanged = m.prevChanged;
            p.prevQuick = m.prevQuick;
            p.prevLoaded = m.prevLoaded;
            p.lastExec = m.lastExec;
            p.lastAddr = m.lastAddr;
            p.lastStall = m.lastStall;
            p.lastMoveL = m.lastMoveL;
            p.lastOpL = m.lastOpL;
            p.lastMem = m.lastMem;
        }
        return p;
    }
    static void setPast(Core* c, const Past& p) {
        Timing060& m = c->unit060_->time_;
        m.changed = p.changed;
        m.quick = p.quick;
        m.loaded = p.loaded;
        m.pairable = p.pairable != 0;
        c->t020_.carry = p.carry;
        m.prevChanged = p.prevChanged;
        m.prevQuick = p.prevQuick;
        m.prevLoaded = p.prevLoaded;
        m.lastExec = p.lastExec;
        m.lastAddr = p.lastAddr;
        m.lastStall = p.lastStall;
        m.lastMoveL = p.lastMoveL;
        m.lastOpL = p.lastOpL;
        m.lastMem = p.lastMem != 0;
    }
    // The number of p in pasts_; if there is no more room, full_ is set and the number is not to be used
    uint16_t number(const Past& p) {
        uint32_t x = p.changed * 0x9e3779b1u ^ p.quick * 0x85ebca6bu ^ p.loaded * 0xc2b2ae35u;
        x ^= (p.lastExec | (uint32_t)p.lastAddr << 16) * 0x27d4eb2fu ^ (p.prevChanged | (uint32_t)p.prevQuick << 16) * 0x165667b1u;
        x ^= (p.lastStall | (uint32_t)p.lastMoveL << 8 | (uint32_t)p.lastOpL << 16 | (uint32_t)p.carry << 24 |
              (uint32_t)p.pairable << 25 | (uint32_t)p.lastMem << 26) * 0x9e3779b1u;
        x ^= x >> 16;
        for (;; x++) {
            Past& e = pasts_[x & pastMask_];
            if (!e.used) {
                if (pastCount_ > pastMask_ / 4 * 3) return full_ = true, (uint16_t)0;
                pastCount_++;
                e = p;
                return (uint16_t)(x & pastMask_);
            }
            if (e.same(p)) return (uint16_t)(x & pastMask_);
        }
    }

    // The past that an instruction finds instead of this one if the one before it has taken a clock more, and the last
    // dispatch has waited stall clocks (-1: as known)
    uint32_t after(uint32_t past, int stall) {
        const uint32_t key = past | (uint32_t)(stall + 1) << 16;
        Later& l = laters_[(past ^ (uint32_t)(stall + 1) * 37u) & (LATERS - 1)];
        if (YAC68K_LIKELY(l.key == key)) return l.past;
        Past p = pasts_[past];
        p.carry = 0;
        if (!p.pairable) p.prevChanged = p.prevQuick = p.prevLoaded = p.lastExec = p.lastAddr = p.lastStall = p.lastMoveL = p.lastOpL = p.lastMem = 0;
        else p.lastStall = (uint8_t)stall; // (it was the last dispatch: again())
        const uint32_t n = number(p);
        l.key = key, l.past = n; // (if full_ now: drop() comes)
        return n;
    }

    // ------------------------------------------------ in and out

    static uint32_t longAt(const uint16_t* w) { return (uint32_t)w[0] << 16 | w[1]; }
    // How often the counters step: in bits 31-0 for operands, 63-32 for instructions (CACHE_STEP, ATC_STEP)
    static uint32_t fetched(uint32_t longs, bool atc) { return longs * (atc ? CACHE_STEP | ATC_STEP : CACHE_STEP); }
    static bool atStop(uintptr_t last) {
        const Uop* const u = reinterpret_cast<const Uop*>(last & ~(uintptr_t)7);
        return u && u->fn == &stop;
    }
    // The state of the CPU before the instruction of u, as execOne() would have left it
    static void put(Core* c, const Uop* u, uint64_t cyc, Blocks* b, uint64_t steps) {
        const Block& k = *b->cur_;
        Unit6& m = *c->unit060_;
        const uint16_t* code = k.code();
        const unsigned w = u->w, l = (w + 1) >> 1;
        c->cycles_ = cyc;
        c->pc_ = k.pc + 2 * (w - k.base);
        c->ird_ = code[w];
        c->irc_ = code[w + 1];
        c->holdKey_ = ((k.pc & ~3u) + 4 * l) | HOLD_VALID | (uint32_t)c->sflag_;
        c->holdData_ = longAt(code + 2 * l);
        steps += (uint64_t)fetched(l - ((k.base + 1u) >> 1), k.atc) << 32;
        const uint32_t i = (uint32_t)(steps >> 32), d = (uint32_t)steps;
        m.cacheCounter_[1] = (uint8_t)(m.cacheCounter_[1] + i);
        m.atcCounter_[1] = (uint8_t)((m.atcCounter_[1] + (i >> 16)) & 3);
        m.cacheCounter_[0] = (uint8_t)(m.cacheCounter_[0] + d);
        m.atcCounter_[0] = (uint8_t)((m.atcCounter_[0] + (d >> 16)) & 3);
        setPast(c, b->pasts_[u->past]);
        const Uop* const first = k.uops();
        if (b->waitedBefore(k, u)) m.time_.lastStall = b->waitedFor_;
        // what the last instruction leaves that a saved state has
        if ((b->last_ & STEPPED) && u == b->stepped_) { // execOne() has just left it
        } else if (u != first || atStop(b->last_)) {
            // (the one before the end of a block that goes on in this one)
            const Uop& e = u != first ? u[-1] : reinterpret_cast<const Uop*>(b->last_)[-1];
            const Block& k = *blockOf(&e);
            const uint16_t* const code = k.code();
            const unsigned w = (&e)[1].w;
            c->curOp_ = code[e.odd & OPCODE ? w : e.w];
            c->noTrace_ = c->flow_ = false;
            c->faultPcSet_ = e.fault != 0;
            if (e.fault) c->faultPc_ = k.pc + 2 * ((unsigned)e.w - k.base + e.fault);
        } else if (b->last_ & ~(uintptr_t)7) {
            const Uop& e = *reinterpret_cast<const Uop*>(b->last_ & ~(uintptr_t)7);
            const Block* const p = blockOf(&e);
            const bool taken = (b->last_ & TAKEN) != 0;
            c->curOp_ = p->code()[e.w];
            c->noTrace_ = false;
            c->faultPcSet_ = c->flow_ = taken;
            if (taken) c->faultPc_ = e.fault == FAULT_TARGET ? k.pc : p->pc + 2 * ((unsigned)e.w - p->base + e.fault);
        }
    }
    static void leave(Core* c, const Uop* u, uint64_t cyc, Blocks* b, uint64_t steps, uint8_t why) {
        put(c, u, cyc, b, steps);
        b->why_ = why;
    }
    static YAC68K_NOINLINE void atEnd(B6_ARGS) {
        (void)end;
        leave(c, u, cyc, b, steps, END);
        b->rest_ = u;
    }
    static YAC68K_NOINLINE void leaveSlow(B6_ARGS) {
        (void)end;
        leave(c, u, cyc, b, steps, SLOW);
    }
    // The instruction of u by execOne(). If all is then as the block expects, it goes on
    static YAC68K_NOINLINE void step(B6_ARGS) {
        put(c, u, cyc, b, steps);
        Block* const k = b->cur_;
        const uint32_t gen = b->gen_;
        // If a callback has made an access fail, and has also asked for an interrupt or the end of run(), that comes after
        // the instruction, which is only done again here
        if (c->unit060_->failed_) c->attention_ = false;
        (void)c->execOne(); // (true: without attention_)
        c->unit060_->failed_ = Unit6::FAILED_NONE;
        c->updateAttention();
        b->why_ = AGAIN;
        if (!usable(c)) return;
        b->look(c);
        if (b->gen_ != gen || !b->goesOn(c, k, u + 1, steps)) return;
        cyc = c->cycles_;
        u++;
        if (YAC68K_UNLIKELY(deep(b))) B6_TAIL atEnd(B6_PASS);
        B6_TAIL u->fn(B6_PASS);
    }
    static uint32_t addrOfUop(const Block* k, const Uop* u) { return k->pc + 2 * ((unsigned)u->w - k->base); }
    // After look(): whether the block k can go on with u from the state of the core. steps: for that
    B6_INLINE bool goesOn(const Core* c, const Block* k, const Uop* u, uint64_t& steps) {
        const uint16_t* const code = k->code();
        const unsigned l = (u->w + 1u) >> 1;
        const uint32_t differs = (c->pc_ ^ addrOfUop(k, u)) | (k->gen ^ gen_) | ((uint32_t)(c->ird_ ^ code[u->w]) | (uint32_t)(c->irc_ ^ code[u->w + 1])) |
                                 (c->holdKey_ ^ (((k->pc & ~3u) + 4 * l) | HOLD_VALID | (uint32_t)c->sflag_)) | (c->holdData_ ^ longAt(code + 2 * l));
        if (differs || !pastOf(c).same(pasts_[u->past])) return false;
        last_ = (last_ & ~(uintptr_t)WAITED) | STEPPED;
        stepped_ = u;
        steps = 0 - ((uint64_t)fetched(l - ((k->base + 1u) >> 1), k->atc) << 32); // put() counts them from its start
        return true;
    }
    static void other060(B6_ARGS) { // an instruction without a function here
        B6_ENTER;
        B6_SLOW;
    }
    // After put(): on in a block for the past that is there now, as run() does
    static YAC68K_NOINLINE void onward(B6_ARGS) {
        (void)u;
        (void)steps;
        b->why_ = AGAIN;
        const uint16_t past = b->number(pastOf(c));
        if (b->full_ || cyc >= end || deep(b)) return;
        Block* const k = b->find(c, c->pc_, past);
        if (!k) return;
        b->cur_ = k;
        b->last_ = 0;
        u = k->uops();
        steps = 0;
        B6_TAIL u->fn(B6_PASS);
    }
    // The Uop at the end of a block without a branch
    static void stop(B6_ARGS) {
        B6_ENTER_LAST;
        const Way& w = wayOf(u, 0);
        const uintptr_t last = b->last_;
        // (the last dispatch waited longer than the next block expects: run() looks for the one after this past)
        if (b->waitedBefore(*b->cur_, u)) {
            put(c, u, cyc, b, steps);
            B6_TAIL onward(B6_PASS);
        }
        if (!open(b, w)) B6_TAIL seek<0>(B6_PASS);
        Block* const n = w.next;
        steps += w.steps;
        b->cur_ = n;
        if ((last & STEPPED) && b->stepped_ == u) {
            b->last_ = STEPPED;
            b->stepped_ = n->uops();
        } else {
            b->last_ = reinterpret_cast<uintptr_t>(u);
        }
        u = n->uops();
        B6_TAIL u->fn(B6_PASS);
    }

    // ------------------------------------------------ operands

    // The clocks of an instruction besides its row: as t020_.data, slack and busSlack of Timing060
    struct Late {
        uint32_t data = 0, slack = 0, busSlack = NO_LIMIT, passed = 0;
        uint32_t waits = 0;  // of reads, which cycles() has at once
        uint64_t waited = 0; // Cpu::addCycles() in a callback
        bool filled = false; // it has read a line
        bool clean = false;  // fill() pushes no dirty line, as takeBack() may come, also after a callback that has unmapped it
        bool began = false;  // it found a line being read, or has read one itself. Then:
        uint32_t lineSlack;  // as busSlack, for the rest of that line
        uint32_t misread = 1; // the address of a misaligned read (misaligned060())
        enum : uint32_t { NO_LIMIT = 0xffff };
    };
    // Whether end lies ahead of now, and by how much (waitUntil060())
    static B6_INLINE uint64_t ahead(uint64_t end, uint64_t now) {
        const uint64_t left = end - now;
        return left <= AHEAD ? left : 0;
    }
    static B6_INLINE void waitFor(Late& t, uint64_t left) {
        t.data += (uint32_t)left;
        t.slack += (uint32_t)left;
        if (t.slack > t.busSlack) t.slack = t.busSlack;
    }
    template <int S> static B6_INLINE uint32_t keyOf(uint32_t a, uint32_t bias) {
        return (a & ~15u) | (a & (uint32_t)(S - 1)) | bias;
    }
    // Lines are words of the host
    template <int S> static B6_INLINE uint32_t fromLine(const uint32_t* line, uint32_t a) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        if (S == 1) return reinterpret_cast<const uint8_t*>(line)[(a & 15) ^ 3];
        if (S == 2) {
            uint16_t v;
            YAC68K_MEMCPY(&v, reinterpret_cast<const char*>(line) + ((a & 15) ^ 2), 2);
            return v;
        }
#endif
        const uint32_t l = line[(a >> 2) & 3];
        return S == 4 ? l : S == 2 ? (l >> (~a & 2) * 8) & 0xffff : (l >> (~a & 3) * 8) & 0xff;
    }
    template <int S> static B6_INLINE void toLine(uint32_t* line, uint32_t a, uint32_t v) {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        if (S == 1) {
            reinterpret_cast<uint8_t*>(line)[(a & 15) ^ 3] = (uint8_t)v;
            return;
        }
        if (S == 2) {
            const uint16_t w = (uint16_t)v;
            YAC68K_MEMCPY(reinterpret_cast<char*>(line) + ((a & 15) ^ 2), &w, 2);
            return;
        }
        line[(a >> 2) & 3] = v;
#else
        const uint32_t sh = S == 4 ? 0 : S == 2 ? (~a & 2) * 8 : (~a & 3) * 8, k = Mask<S>::v << sh;
        uint32_t& l = line[(a >> 2) & 3];
        l = (l & ~k) | ((v << sh) & k);
#endif
    }
    // The frequent case, each a comparison: a line that the cache has, for a write one that is copyback and dirty.
    // No wait and no fault is possible. Unit040::dropNear() takes away what is not so any more
    template <int S> static B6_INLINE bool nearRead(Blocks* b, uint32_t a, uint64_t& steps, uint32_t& v) {
        const Near& n = b->near_[(a >> 4) & (PLACES - 1)];
        if (YAC68K_UNLIKELY(n.key != keyOf<S>(a, b->nearBias_))) return false;
        steps += n.steps;
        v = fromLine<S>(n.line, a);
        return true;
    }
    template <int S> static B6_INLINE void toHost(uint8_t* h, uint32_t v) {
        if (S == 4) {
            h[0] = (uint8_t)(v >> 24);
            h[1] = (uint8_t)(v >> 16);
            h[2] = (uint8_t)(v >> 8);
            h[3] = (uint8_t)v;
        } else if (S == 2) {
            h[0] = (uint8_t)(v >> 8);
            h[1] = (uint8_t)v;
        } else {
            h[0] = (uint8_t)v;
        }
    }
    static B6_INLINE void nowThrough(Blocks* b, const Place& p, uint32_t a) {
        Near& n = b->near_[PLACES + ((a >> 4) & (PLACES - 1))];
        n.key = p.key ^ THROUGH;
        n.steps = p.steps;
        n.line = p.line;
    }
    // The whole write of an instruction that has not waited for anything, as canStore(), store() and finish(). False:
    // it goes another way, or waits for the store buffer; then nothing has changed
    template <int S> static B6_INLINE bool through(Core* c, const Uop* u, Blocks* b, uint32_t a, uint32_t v, uint64_t cyc, uint64_t& steps) {
        const uint32_t i = (a >> 4) & (PLACES - 1);
        const Near& n = b->near_[PLACES + i];
        if (n.key != (keyOf<S>(a, b->nearBias_) ^ THROUGH)) return false;
        const Place& p = b->write_[i];
        const uint32_t q = 2u + p.waits[S >> 1];
        uint64_t& free = c->unit060_->time_.busFree;
        const uint64_t left = ahead(free, cyc);
        if (YAC68K_UNLIKELY(left > 3 * q)) return false;
        free = cyc + (left > u->stall ? left : u->stall) + q;
        steps += n.steps;
        toHost<S>(p.host + (a & 15), v);
        if (n.line) toLine<S>(n.line, a, v);
        return true;
    }
    // Whether through() can do it
    template <int S> static B6_INLINE bool canThrough(const Core* c, const Blocks* b, uint32_t a, uint64_t cyc) {
        const uint32_t i = (a >> 4) & (PLACES - 1);
        return b->near_[PLACES + i].key == (keyOf<S>(a, b->nearBias_) ^ THROUGH) &&
               ahead(c->unit060_->time_.busFree, cyc) <= 3 * (2u + b->write_[i].waits[S >> 1]);
    }
    static B6_INLINE bool throughSplit(const Blocks* b, uint32_t a) {
        const Near *p, *q;
        return nearSplit(b->near_ + PLACES, a, b->nearBias_ ^ THROUGH, p, q) && (p->steps & CACHE_STEP); // as cached()
    }
    template <int S> static B6_INLINE const Near* nearLine(const Blocks* b, uint32_t a) {
        const Near& n = b->near_[PLACES + ((a >> 4) & (PLACES - 1))];
        return YAC68K_LIKELY(n.key == keyOf<S>(a, b->nearBias_)) ? &n : nullptr;
    }
    // The first operand of an instruction in the general case: it waits for the rest of a line that is being read
    // (operand060()). False: that also decides about the pairing
    static B6_INLINE bool begin(const Core* c, const Uop* u, Blocks* b, uint64_t cyc, Late& t) {
        if (YAC68K_LIKELY(b->nearBias_ == b->bias_) || t.began) return true;
        const uint32_t left = (uint32_t)ahead(c->unit060_->time_.lineFree, cyc);
        if (!left) {
            b->nearBias_ = b->bias_;
            return true;
        }
        if (u->odd & SECOND) return false;
        t.began = true;
        t.lineSlack = Late::NO_LIMIT;
        t.data = t.slack = left;
        return true;
    }
    // A long word at 4n + 2, in one or two lines that the cache has: whether readSplit() or writeSplit() can do it
    static B6_INLINE bool cached(Core* c, Blocks* b, uint32_t a, bool write) {
        const Place* const places = write ? b->write_ : b->read_;
        const Place* const p = &places[(a >> 4) & (PLACES - 1)];
        if ((p->key != ((a & ~15u) | b->bias_) || (*p->tag & p->mask) != p->want || (!p->line && p->lines != b->linesAt(a))) &&
            !b->place(c, a & ~15u, write))
            return false;
        return write ? (p->steps & CACHE_STEP) != 0 : p->line != nullptr;
    }
    static YAC68K_NOINLINE bool canSplit(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, Late& t, bool write) {
        if ((a & 3) != 2 || (a & 0xffe) == 0xffe) return false; // (that may be in two pages)
        if (!cached(c, b, a, write) || ((a & 15) == 14 && !cached(c, b, a + 2, write))) return false;
        return begin(c, u, b, cyc, t);
    }
    // The same with lines that are near (nearRead(), nearLine()), one page: false: not both
    static B6_INLINE bool nearSplit(const Near* from, uint32_t a, uint32_t bias, const Near*& p, const Near*& q) {
        p = &from[(a >> 4) & (PLACES - 1)], q = &from[((a + 2) >> 4) & (PLACES - 1)];
        return (a & 3) == 2 && p->key == ((a & ~15u) ^ bias) && q->key == (((a + 2) & ~15u) ^ bias) && (a & 0xffe) != 0xffe;
    }
    static B6_INLINE bool nearReadSplit(Blocks* b, uint32_t a, uint64_t& steps, Late& t, uint32_t& v) {
        const Near *p, *q;
        if (!nearSplit(b->near_, a, b->nearBias_, p, q)) return false;
        steps += p->steps + ((a & 7) == 6 ? (uint32_t)CACHE_STEP : 0); // as readSplit()
        t.data++;
        t.misread = a;
        v = fromLine<2>(p->line, a) << 16 | fromLine<2>(q->line, a + 2);
        return true;
    }
    static B6_INLINE bool nearWriteSplit(Blocks* b, uint32_t a, uint32_t v, uint64_t& steps, Late& t) {
        const Near *p, *q;
        if (!nearSplit(b->near_ + PLACES, a, b->nearBias_, p, q)) return false;
        steps += p->steps + ((a & 15) == 14 ? (uint32_t)CACHE_STEP : 0); // as writeSplit()
        t.data += t.misread == a ? 1 : 2;
        toLine<2>(p->line, a, v >> 16);
        toLine<2>(q->line, a + 2, v & 0xffff);
        return true;
    }
    static B6_INLINE void nowNear(Blocks* b, const Place& p, uint32_t a) {
        Near& n = b->near_[(a >> 4) & (PLACES - 1)];
        n.key = p.key;
        n.steps = p.steps;
        n.line = p.line;
    }
    static B6_INLINE uint32_t readSplit(Blocks* b, uint32_t a, uint64_t& steps, Late& t) {
        const Place &p = b->read_[(a >> 4) & (PLACES - 1)], &q = b->read_[((a + 2) >> 4) & (PLACES - 1)];
        steps += p.steps + ((a & 7) == 6 ? (uint32_t)CACHE_STEP : 0); // by half-lines
        t.data++;
        t.misread = a;
        nowNear(b, p, a);
        nowNear(b, q, a + 2);
        return fromLine<2>(p.line, a) << 16 | fromLine<2>(q.line, a + 2);
    }
    static B6_INLINE void writeSplit(Core* c, Blocks* b, uint32_t a, uint32_t v, uint64_t cyc, uint64_t& steps, Late& t) {
        const Place &p = b->write_[(a >> 4) & (PLACES - 1)], &q = b->write_[((a + 2) >> 4) & (PLACES - 1)];
        steps += p.steps + ((a & 15) == 14 || p.host ? (uint32_t)CACHE_STEP : 0); // by lines, and by bus cycles
        t.data += t.misread == a ? 1 : 2;
        uint64_t none = 0;
        store<2>(c, b, &p, a, v >> 16, cyc, none, t);
        store<2>(c, b, &q, a + 2, v & 0xffff, cyc, none, t);
    }
    // After a write to a line of a copyback page
    static B6_INLINE void written(Blocks* b, const Place* p, uint32_t a) {
        Near* const r = &b->near_[(a >> 4) & (PLACES - 1)];
        if (!(*p->tag & M68040Unit::LINE_DIRTY)) r->key = noKey((a >> 4) & (PLACES - 1)); // a read may push it (write-through)
        *p->tag |= M68040Unit::LINE_DIRTY;
        Near& n = r[PLACES];
        n.key = p->key;
        n.steps = p->steps;
        n.line = p->line;
    }
    // The line of a for the data cache (readData040(), allocate040()), if nothing can go wrong: from a fast page, in place
    // of a line that is not dirty. False: nothing has changed
    static YAC68K_NOINLINE bool fill(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, uint64_t steps, Late& t, bool write = false) {
        Unit6& m = *c->unit060_;
        b->miss_ = NO_PAGE;
        const Page& g = b->pages_[write][(a >> 12) & (PAGES - 1)]; // place() has just looked for it
        if (g.key != ((a & ~4095u) | b->bias_)) return false;
        const uint32_t pa = g.pa | (a & 0xfff);
        if ((b->bias_ & UNCACHED) || (c->cacr_ & CACR060_NAD)) return false;
        if (g.mode > Unit040::COPYBACK || c->findLine040(0, pa) >= 0) return false;
        const uint8_t* from = g.host;
        uint32_t w = g.waits[2], rest = g.rest;
        if (write) { // (those are for writes; the page is copyback: WRITE_MISS)
            CycleClass k;
            const uint8_t* const page = c->cyclePage(pa, c->fcData(), false, k);
            if (!page) return false;
            from = page + (pa & 0xf000);
            w = k.waits ? k.waits[2] : 0;
            rest = k.waits ? k.waits[6] : 0;
        }
        if (!from || c->inhibited040(pa & ~3u, c->fcData(), true)) return false;
        const uint8_t counter = m.cacheCounter_[0];
        m.cacheCounter_[0] = (uint8_t)(counter + (uint32_t)steps);
        const int i = c->victim040(0, pa);
        m.cacheCounter_[0] = counter;
        uint8_t* push = nullptr;
        uint32_t pushWaits = 0;
        if (m.cacheTag_[0][i] & M68040Unit::LINE_DIRTY) { // all of it: it goes to memory after the read
            if (t.clean) return false;
            const uint32_t to = (m.cacheTag_[0][i] & M68040Unit::LINE_TAG) | (uint32_t)(i >> 2) << 4;
            CycleClass k;
            uint8_t* const page = c->cyclePage(to, FC_SUPER_DATA, true, k);
            if (!page) return false;
            push = page + (to & 0xffff);
            pushWaits = k.waits ? k.waits[5] + 3u * k.waits[7] : 0;
        }
        if (!begin(c, u, b, cyc, t)) return false;
        b->undo_.busFree = m.time_.busFree;
        b->undo_.lineFree = m.time_.lineFree;
        const uint64_t busy = ahead(m.time_.busFree, cyc + t.passed + t.data);
        waitFor(t, busy);
        t.data += 4 + w;
        t.waits += w;
        // the rest of the line: three times busBeside060(1 + rest)
        const uint64_t now = cyc + t.passed + t.data, left = ahead(m.time_.busFree, now);
        t.lineSlack = t.busSlack = t.slack + (uint32_t)left;
        m.time_.busFree = m.time_.lineFree = now + left + 3 * (1 + rest);
        Undo& old = b->undo_;
        old.line = i;
        old.tag = m.cacheTag_[0][i];
        from += pa & 0xff0;
        if (old.tag & M68040Unit::LINE_VALID) // (else nothing may ever have been there)
            for (int n = 0; n < 4; n++) old.data[n] = m.cacheData_[0][i][n];
        for (int n = 0; n < 4; n++, from += 4)
            m.cacheData_[0][i][n] = (uint32_t)from[0] << 24 | (uint32_t)from[1] << 16 | (uint32_t)from[2] << 8 | from[3];
        if (push) {
            m.time_.busFree += 5 + pushWaits; // busBeside060(2 + the waits), and three times (1 + the waits)
            for (int n = 0; n < 16; n++) push[n] = (uint8_t)(old.data[n >> 2] >> (24 - 8 * (n & 3)));
        }
        m.dropNear(i);
        m.cacheTag_[0][i] = (pa & M68040Unit::LINE_TAG) | M68040Unit::LINE_VALID;
        b->nearBias_ = b->bias_ | LINE_BUSY;
        t.began = t.filled = true;
        if (write) return true;
        // As place() would find it
        Place& p = b->read_[(a >> 4) & (PLACES - 1)];
        b->used_[0][(a >> 9) & (PLACES / 32 - 1)] |= 1u << ((a >> 4) & 31);
        p.key = (a & ~15u) | b->bias_;
        p.busKey = noKey((a >> 4) & (PLACES - 1));
        p.steps = g.steps + CACHE_STEP;
        p.line = m.cacheData_[0][i];
        p.tag = &m.cacheTag_[0][i];
        p.want = m.cacheTag_[0][i];
        p.mask = g.mode == Unit040::COPYBACK ? ~(uint32_t)M68040Unit::LINE_DIRTY : ~0u;
        p.host = nullptr;
        p.lines = b->linesAt(a);
        p.precise = false;
        return true;
    }
    // The same for a long word at 4n + 2, if one line is missing. t: also with its clock then, which readSplit() adds again
    static YAC68K_NOINLINE bool fillSplit(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, uint64_t steps, Late& t) {
        if ((a & 3) != 2 || (a & 0xffe) == 0xffe || !begin(c, u, b, cyc, t)) return false;
        const bool two = (a & 15) == 14, first = cached(c, b, a, false);
        if (two && first == cached(c, b, a + 2, false)) return false;
        t.data++; // before the read of the line
        if (!fill(c, u, b, first ? a + 2 : a, cyc, steps + (first ? (uint32_t)CACHE_STEP : 0), t)) return false;
        t.data--;
        return true; // (the other line is still there: it is in another set)
    }
    // Takes fill() back, for an instruction that execOne() does again
    static void unfill(Core* c, Blocks* b) {
        Unit6& m = *c->unit060_;
        const Undo& old = b->undo_;
        m.dropNear(old.line);
        m.cacheTag_[0][old.line] = old.tag;
        if (old.tag & M68040Unit::LINE_VALID)
            for (int n = 0; n < 4; n++) m.cacheData_[0][old.line][n] = old.data[n];
        m.time_.busFree = old.busFree;
        m.time_.lineFree = old.lineFree;
    }
    // For an instruction that is to leave everything as it was
    static B6_INLINE void takeBack(Core* c, Blocks* b, Late& t) {
        if (YAC68K_UNLIKELY(t.filled)) unfill(c, b), t.filled = false;
    }
    // A read for an instruction that then writes to a: a line only if the write goes to memory, as nothing can stop it.
    // BUS: or to memory of the Bus with busStore(), which can take the line back
    template <int S, bool BUS = false>
    static B6_INLINE bool loadFor(Core* c, const Uop* u, Blocks* b, uint32_t from, uint32_t a, uint64_t cyc, uint64_t& steps, Late& t, uint32_t& v) {
        if (YAC68K_LIKELY((load<S, false>(c, u, b, from, cyc, steps, t, v)))) return true;
        const Place* const p = canStore<S>(c, u, b, a, cyc, t);
        // (load() asks begin(), before anything changes)
        t.clean = true;
        return (p ? p->host != nullptr : BUS && onBus<S>(b, &b->write_[(a >> 4) & (PLACES - 1)], a)) && load<S>(c, u, b, from, cyc, steps, t, v);
    }
    // Reads. False: not here, and nothing has changed
    // FILL: also if the line has to be read
    template <int S, bool FILL = true>
    static B6_INLINE bool load(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, uint64_t& steps, Late& t, uint32_t& v) {
        const Place* p = &b->read_[(a >> 4) & (PLACES - 1)];
        const Unit6& m = *c->unit060_;
        if (p->key != keyOf<S>(a, b->bias_) || (*p->tag & p->mask) != p->want || (!p->line && p->lines != b->linesAt(a))) {
            if (S == 4 && (a & 3)) {
                if (YAC68K_LIKELY(nearReadSplit(b, a, steps, t, v))) return true;
                if (!canSplit(c, u, b, a, cyc, t, false) && !(FILL && fillSplit(c, u, b, a, cyc, steps, t))) return false;
                v = readSplit(b, a, steps, t);
                return true;
            }
            if (a & (S - 1)) return false;
            if ((FILL && b->miss_ == ((a & ~15u) | b->bias_)) || !b->place(c, a, false))
                if (!FILL || !fill(c, u, b, a, cyc, steps, t)) return false;
        }
        if (!begin(c, u, b, cyc, t)) return false;
        steps += p->steps;
        if (!p->line) { // not cached: it waits for the bus, and 2 + w
            const uint8_t* h = p->host + (a & 15);
            waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
            t.data += 4u + p->waits[S >> 1];
            t.waits += p->waits[S >> 1];
            v = S == 1 ? h[0] : S == 2 ? (uint32_t)h[0] << 8 | h[1] : (uint32_t)h[0] << 24 | (uint32_t)h[1] << 16 | (uint32_t)h[2] << 8 | h[3];
            return true;
        }
        Near& n = b->near_[(a >> 4) & (PLACES - 1)];
        n.key = p->key;
        n.steps = p->steps;
        n.line = p->line;
        v = fromLine<S>(p->line, a);
        return true;
    }
    // Whether store() can do the write; then nothing can go wrong any more
    template <int S>
    static B6_INLINE const Place* canStore(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, Late& t) {
        const Place* p = &b->write_[(a >> 4) & (PLACES - 1)];
        if (p->key != keyOf<S>(a, b->bias_) || (*p->tag & p->mask) != p->want || (!p->line && p->lines != b->linesAt(a))) {
            if (S == 4 && (a & 3)) return throughSplit(b, a) || canSplit(c, u, b, a, cyc, t, true) ? p : nullptr;
            if ((a & (S - 1)) || onBus<S>(b, p, a) || !b->place(c, a, true)) return nullptr;
        }
        return begin(c, u, b, cyc, t) ? p : nullptr;
    }
    // The same after it for a write without a read before it: also if the line has to be read, or nullptr
    template <int S>
    static YAC68K_NOINLINE const Place* lineFor(Core* c, const Uop* u, Blocks* b, uint32_t a, uint64_t cyc, uint64_t steps, Late& t) {
        if ((a & (S - 1)) || b->pages_[1][(a >> 12) & (PAGES - 1)].key != ((a & ~4095u) | b->bias_) || !fill(c, u, b, a, cyc, steps, t, true))
            return nullptr;
        (void)b->place(c, a, true); // (now it has the line)
        return &b->write_[(a >> 4) & (PLACES - 1)];
    }
    // Whether p is that of a for a write through the store buffer to memory of the Bus (busStore())
    template <int S> static B6_INLINE bool onBus(const Blocks* b, const Place* p, uint32_t a) {
        return p->busKey == keyOf<S>(a, b->bias_) && (*p->tag & p->mask) == p->want && (p->line || p->lines == b->linesAt(a));
    }
    // A write through the store buffer with w wait states: bufferWait060(), busBeside060()
    static B6_INLINE void beside(Unit6& m, uint32_t w, uint64_t cyc, Late& t) {
        uint64_t now = cyc + t.passed + t.data, left = ahead(m.time_.busFree, now);
        const uint32_t q = 2 + w;
        if (left > 3 * q) {
            const uint64_t wait = left - 3 * q;
            waitFor(t, wait);
            now += wait;
            left -= wait;
        }
        const uint32_t slack = t.slack + (uint32_t)left;
        if (slack < t.busSlack) t.busSlack = slack;
        m.time_.busFree = now + left + q;
    }
    template <int S>
    static B6_INLINE void store(Core* c, Blocks* b, const Place* p, uint32_t a, uint32_t v, uint64_t cyc, uint64_t& steps, Late& t) {
        if (S == 4 && (a & 3)) return writeSplit(c, b, a, v, cyc, steps, t);
        Unit6& m = *c->unit060_;
        steps += p->steps;
        if (uint8_t* h = p->host) {
            toHost<S>(h + (a & 15), v);
            const uint32_t w = p->waits[S >> 1];
            if (YAC68K_UNLIKELY(p->precise)) { // busWait060(), and 3 + w
                waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
                t.data += 5 + w;
            } else {
                beside(m, w, cyc, t);
                nowThrough(b, *p, a);
            }
        }
        if (p->line) {
            toLine<S>(p->line, a, v);
            if (!p->host) written(b, p, a);
        }
    }
    // u has waited: dispatch060() keeps that as lastStall
    B6_INLINE void waits(const Uop* u, const Late& t) {
        const uint32_t stall = u->stall > t.slack ? u->stall : t.slack;
        waited_ = u;
        last_ |= WAITED;
        waitedFor_ = (uint8_t)(stall < 255 ? stall : 255);
    }
    // Whether the last dispatch before u of k is that one (NONE is behind all of them)
    B6_INLINE bool waitedBefore(const Block& k, const Uop* u) const {
        return (last_ & WAITED) && (uintptr_t)waited_ == (uintptr_t)k.uops() + u->dispatch * sizeof(Uop);
    }
    // The time of an instruction with operands. True: it has waited, and the next one has another past for that
    static B6_INLINE bool finish(Core* c, const Uop* u, Blocks* b, const Late& t, uint32_t& time) {
        time = u->clk;
        if (u->stall > t.busSlack) c->unit060_->time_.busFree += u->stall - t.busSlack;
        if (YAC68K_UNLIKELY(t.began) && u->stall > t.lineSlack) c->unit060_->time_.lineFree += u->stall - t.lineSlack;
        if (YAC68K_LIKELY(!t.data)) return false;
        time = u->row + (u->stall > t.slack ? u->stall - t.slack : 0) + t.data;
        if (!t.slack) return false;
        b->waits(u, t);
        return (u->odd & ODD_WAIT) != 0;
    }
    static YAC68K_NOINLINE void again(B6_ARGS) { // cyc: after it
        // the next instruction finds what this one left, and how long it has waited
        const Uop* const v = u + 1;
        const Block& k = *b->cur_;
        const uint32_t past = b->after(v->past, b->waitedFor_);
        const uint32_t pc = k.pc + 2u * ((unsigned)v->w - k.base);
        const Found& f = b->found_[hash(pc, past, b->cfg_) >> 7 & (FOUNDS - 1)];
        if (YAC68K_LIKELY(f.pc == pc && f.past == past && f.block->gen == b->gen_ && !b->full_ && cyc < end && !deep(b) && !more(c, *f.block))) {
            // as put() and onward()
            c->curOp_ = k.code()[u->odd & OPCODE ? v->w : u->w];
            c->noTrace_ = c->flow_ = false;
            c->faultPcSet_ = u->fault != 0;
            if (u->fault) c->faultPc_ = k.pc + 2 * ((unsigned)u->w - k.base + u->fault);
            steps += (uint64_t)fetched(((v->w + 1u) >> 1) - ((k.base + 1u) >> 1), k.atc) << 32;
            b->cur_ = f.block;
            b->last_ = 0;
            u = f.block->uops();
            B6_TAIL u->fn(B6_PASS);
        }
        put(c, v, cyc, b, steps);
        B6_TAIL onward(B6_PASS);
    }
#define B6_FINISH(t)                                                                                                   \
    do {                                                                                                               \
        uint32_t time;                                                                                                 \
        if (YAC68K_UNLIKELY(finish(c, u, b, t, time))) {                                                               \
            cyc += time;                                                                                               \
            B6_TAIL again(B6_PASS);                                                                                    \
        }                                                                                                              \
        B6_NEXT_SLOW(time);                                                                                            \
    } while (0)

    uint32_t linesAt(uint32_t a) const { return near_[2 * PLACES + ((a >> 4) & (PLACES - 1))].steps; }
    // line, tag, want: of p, if the cache has it; it is written after the memory
    bool bus(Place& p, uint32_t a, uint32_t pa, uint32_t steps, uint32_t* tag, uint32_t want) {
        p.precise = !esb_ || pages_[1][(a >> 12) & (PAGES - 1)].mode == Unit040::NONCACHABLE;
        if (p.line) p.tag = tag, p.want = want, p.mask = ~0u;
        else p.want = 0;
        p.lines = linesAt(a);
        p.steps = steps;
        p.pa = pa;
        p.busKey = (a & ~15u) | bias_;
        return false; // not for store()
    }
    // Finds out where the 16 bytes of a are, for reads or for writes. False: the instruction goes the slow way
    YAC68K_NOINLINE bool place(Core* c, uint32_t a, bool write) {
        Unit6& m = *c->unit060_;
        // Not (write ? write_ : read_)[...]: with -fsanitize=undefined of GCC 14.2 what is written to p is lost then (#349)
        Place* const places = write ? write_ : read_;
        Place& p = places[(a >> 4) & (PLACES - 1)];
        used_[write][(a >> 9) & (PLACES / 32 - 1)] |= 1u << ((a >> 4) & 31);
        p.tag = &noTag_;
        p.want = 1;
        p.mask = 0;
        p.key = p.busKey = noKey((a >> 4) & (PLACES - 1));
        if (write) near_[PLACES + ((a >> 4) & (PLACES - 1))].key = p.key; // (THROUGH: it is of the old one)
        if (blocked_) return false;
        const bool cached = !(bias_ & UNCACHED);
        Page& g = pages_[write][(a >> 12) & (PAGES - 1)];
        if (YAC68K_UNLIKELY(g.key != ((a & ~4095u) | bias_))) {
            const int fc = c->fcData();
            g.key = NO_PAGE;
            if (!where(c, a & ~4095u, fc, write, g.pa, g.mode, g.steps)) return false;
            CycleClass k;
            uint8_t* const page = c->cyclePage(g.pa, fc, write, k);
            for (int i = 0; i < 3; i++) g.waits[i] = k.waits ? k.waits[(write ? 3 : 0) + i] : 0;
            g.rest = k.waits ? k.waits[write ? 7 : 6] : 0;
            g.host = page ? page + (g.pa & 0xffff) : nullptr;
            g.key = (a & ~4095u) | bias_;
            pagesUsed_[write] |= 1u << ((a >> 12) & (PAGES - 1));
        }
        const uint32_t pa = g.pa | (a & 0xff0);
        uint32_t steps = g.steps;
        const uint8_t mode = g.mode;
        for (int i = 0; i < 3; i++) p.waits[i] = g.waits[i];
        p.host = g.host ? g.host + (a & 0xff0) : nullptr;
        p.line = nullptr;
        p.precise = false;
        uint32_t *tag = &noTag_, want = 0, mask = 0;
        if (cached && mode <= Unit040::COPYBACK) {
            const int i = c->findLine040(0, pa);
            steps += CACHE_STEP;
            if (i >= 0) {
                p.line = m.cacheData_[0][i];
                tag = &m.cacheTag_[0][i];
                mask = mode == Unit040::COPYBACK ? ~(uint32_t)M68040Unit::LINE_DIRTY : ~0u;
                want = (pa & M68040Unit::LINE_TAG) | M68040Unit::LINE_VALID;
                if ((*tag & mask) != want) return false; // a dirty line is pushed first
                if (!write || mode == Unit040::COPYBACK) p.host = nullptr;
                else if (!p.host) return bus(p, a, pa, steps, tag, want);
            } else if (!write || mode == Unit040::COPYBACK) {
                miss_ = (a & ~15u) | bias_ | (write ? (uint32_t)WRITE_MISS : 0);
                return false; // a miss
            } else if (!p.host) {
                return bus(p, a, pa, steps, tag, want);
            }
        } else {
            if (write && !p.host && !(cached && c->findLine040(0, pa) >= 0))
                return bus(p, a, pa, steps, tag, want);
            if (!p.host || (cached && c->findLine040(0, pa) >= 0)) return false;
        }
        if (write && p.host) p.precise = !esb_ || mode == Unit040::NONCACHABLE;
        p.lines = linesAt(a);
        p.steps = steps;
        p.tag = tag;
        p.want = want;
        p.mask = mask;
        p.key = (a & ~15u) | bias_;
        return true;
    }
    // As translate060(), without a change: false if it would do more than look
    static bool where(Core* c, uint32_t la, int fc, bool write, uint32_t& pa, uint8_t& mode, uint32_t& steps) {
        Unit6& m = *c->unit060_;
        const int unit = (fc & 3) - 1;
        pa = la;
        mode = Unit040::WRITE_THROUGH;
        steps = 0;
        if (!c->translate040_) return true;
        const int k = c->knownEntry040(la, fc, write ? Unit040::KNOWN_WRITE : Unit040::KNOWN_READ);
        if (k >= 0) {
            const uint32_t e = m.atcData_[unit][k], in = c->pageSize040() - 1;
            pa = (e & ~in) | (la & in);
            mode = (e >> 5) & 3;
            steps = ATC_STEP;
            return true;
        }
        if (const uint32_t t = c->matchTtr040(la, fc)) {
            mode = (t >> 5) & 3;
            return !(write && (t & mmu040::W));
        }
        const uint32_t tc = c->tcOf(m);
        if (tc & TC040_E) return false;
        mode = (tc >> (unit == 0 ? 8 : 3)) & 3;
        return !(write && (tc & 0x20));
    }

    // The address of an operand. M: DN, AN, IMM: none; the others as the mode field, ABS: a constant (also d16(PC)),
    // PCX: a constant and an index
    enum { DN, AN, AI, PI, PD, D16, IX, ABS, IMM, PCX };
    static B6_INLINE uint32_t index(const Core* c, unsigned x) {
        uint32_t v = x & 8 ? c->a_[x & 7] : c->d_[x & 7];
        if (!(x & 16)) v = sext16(v);
        return v << (x >> 5);
    }
    template <int S> static B6_INLINE uint32_t stepOf(int r) { return S == 1 && r == 7 ? 2 : S; }
    template <int S, int M>
    static B6_INLINE uint32_t addr(const Core* c, int r, uint32_t k, unsigned x) {
        return M == ABS   ? k
               : M == PCX ? k + index(c, x)
               : M == IX  ? c->a_[r] + k + index(c, x)
               : M == D16 ? c->a_[r] + k
               : M == PD  ? c->a_[r] - stepOf<S>(r)
                          : c->a_[r];
    }
    template <int S, int M> static B6_INLINE void moved(Core* c, int r, uint32_t a) {
        if (M == PI) c->a_[r] = a + stepOf<S>(r);
        if (M == PD) c->a_[r] = a;
    }
    // The same with the mode at run time, for what is less frequent
    template <int S> static B6_INLINE uint32_t addrOf(const Core* c, int m, int r, uint32_t k, unsigned x) {
        switch (m) {
        case AI:
        case PI: return c->a_[r];
        case PD: return c->a_[r] - stepOf<S>(r);
        case D16: return c->a_[r] + k;
        case IX: return c->a_[r] + k + index(c, x);
        case PCX: return k + index(c, x);
        default: return k;
        }
    }
    template <int S> static B6_INLINE void movedOf(Core* c, int m, int r, uint32_t a) {
        if (m == PI) c->a_[r] = a + stepOf<S>(r);
        else if (m == PD) c->a_[r] = a;
    }
    // The source operand. N: only the near ones. FILL: as for load()
    template <int S, int M, bool N, bool FILL>
    static B6_INLINE bool source(Core* c, const Uop* u, Blocks* b, uint64_t cyc, uint64_t& steps, Late& t, uint32_t& v) {
        if (M == DN) v = c->d_[u->rs];
        else if (M == AN) v = c->a_[u->rs];
        else if (M == IMM) v = u->imm;
        else {
            const uint32_t a = addr<S, M>(c, u->rs, u->imm, u->xs);
            if (!(N ? nearRead<S>(b, a, steps, v) : load<S, FILL>(c, u, b, a, cyc, steps, t, v))) return false;
            moved<S, M>(c, u->rs, a);
        }
        return true;
    }

    // ------------------------------------------------ the instructions

    // Those with operands in memory are there twice: N, for near ones only, which goes to the other if they are not
#define B6_SOURCE(S, M, N, v, ...) B6_SOURCE_OF(true, S, M, N, v, __VA_ARGS__)
// FILL: false if the instruction can still go to step() after it
#define B6_SOURCE_OF(FILL, S, M, N, v, ...)                                                                            \
    Late t;                                                                                                            \
    uint32_t v;                                                                                                        \
    if (YAC68K_UNLIKELY(!(source<S, M, N, FILL>(c, u, b, cyc, steps, t, v)))) {                                        \
        if (N) B6_TAIL __VA_ARGS__(B6_PASS);                                                                           \
        B6_SLOW;                                                                                                       \
    }
// The same for an instruction that is pOEP-only: what follows does not depend on its time
#define B6_FINISH_ALONE(t)                                                                                             \
    do {                                                                                                               \
        uint32_t time;                                                                                                 \
        (void)finish(c, u, b, t, time);                                                                                \
        B6_NEXT_SLOW(time);                                                                                            \
    } while (0)
#define B6_DONE_ALONE(N)                                                                                               \
    if (N) B6_NEXT(u->clk);                                                                                            \
    B6_FINISH_ALONE(t)
#define B6_DONE(N)                                                                                                     \
    if (N) B6_NEXT(u->clk);                                                                                            \
    B6_FINISH(t)

    template <int S, int M, bool N> static void moveToD(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        if (YAC68K_UNLIKELY(!(source<S, M, N, true>(c, u, b, cyc, steps, t, v)))) {
            if (N) B6_TAIL moveToD<S, M, false>(B6_PASS);
            B6_TAIL busToD<S, M>(B6_PASS);
        }
        c->template setD<S>(u->rd, v);
        c->template logic<S>(v);
        B6_DONE(N || !inMemory(M));
    }
    enum { TO_A, ADD_A, SUB_A, CMP_A };
    template <int S, int M, int OP, bool N> static void toA(B6_ARGS) {
        B6_ENTER;
        // the destination after the source has changed its register (ADDA.L (A0)+,A0)
        B6_SOURCE(S, M, N, v, toA<S, M, OP, false>)
        if (S == 2) v = sext16(v);
        uint32_t& a = c->a_[u->rd];
        if (OP == TO_A) a = v;
        if (OP == ADD_A) a += v;
        if (OP == SUB_A) a -= v;
        if (OP == CMP_A) c->template cmp<4>(v, a);
        B6_DONE(N || !inMemory(M));
    }
    template <int M> static void lea(B6_ARGS) {
        B6_ENTER;
        c->a_[u->rd] = addr<4, M>(c, u->rs, u->imm, u->xs);
        B6_NEXT(u->clk);
    }
    // A write through the store buffer to memory of the Bus, after which the instruction of u is done. t: before it, for
    // the time and the wait states of a read. DONE: time is that of the instruction; LEAVE: the same, but the callback has
    // changed something. A bus error: the instruction is done again by execOne(), where the write fails without a callback
    enum BusStore { NOT_BUS, DONE, LEAVE, FAILED };
    template <int S>
    static B6_INLINE BusStore busStore(Core* c, const Uop* u, Blocks* b, uint32_t a, uint32_t v, uint64_t cyc, uint64_t& steps, Late& t) {
        const Place* const p = &b->write_[(a >> 4) & (PLACES - 1)];
        Unit6& m = *c->unit060_;
        if (!onBus<S>(b, p, a) || !begin(c, u, b, cyc, t)) return NOT_BUS;
        if (YAC68K_UNLIKELY(p->precise)) { // as store()
            waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
            t.data += 5 + p->waits[S >> 1];
            t.waits += p->waits[S >> 1];
        }
        const uint64_t before = cyc + t.waits;
        c->cycles_ = before;
        c->pc_ = b->cur_->pc + 2 * ((unsigned)u[1].w - 1 - b->cur_->base);
        if (!c->busStore060(p->pa | (a & 15), S == 4 ? v : v & Mask<S>::v, S)) {
            m.failedWaits_ = c->cycles_ - before;
            m.failed_ = Unit6::FAILED_WRITE;
            takeBack(c, b, t);
            return FAILED;
        }
        steps += p->steps;
        if (YAC68K_LIKELY(!p->precise)) beside(m, p->waits[S >> 1], cyc, t);
        // (if the callback has not taken the line away)
        if (p->line && (*p->tag & p->mask) == p->want) toLine<S>(p->line, a, v);
        t.waited = c->cycles_ - before;
        return changedIn(c, b) ? LEAVE : DONE;
    }
    // Whether a callback may have changed something that the block takes as given
    static bool changedIn(const Core* c, const Blocks* b) {
        const Unit6& m = *c->unit060_;
        return c->attention_ || ((m.codeGen_ ^ b->codeGen_) | (m.atcGen_ ^ b->atcGen_) | (m.atcCode_ ^ b->atcCode_) | (uint32_t)m.dataStales_);
    }
    // The same for a read from memory of the Bus that is not cached; it is the only operand of u in memory
    template <int S>
    static YAC68K_NOINLINE BusStore busLoad(Core* c, const Uop* u, Blocks* b, uint32_t a, uint32_t& v, uint64_t cyc, uint64_t& steps, Late& t) {
        const Page& g = b->pages_[0][(a >> 12) & (PAGES - 1)];
        Unit6& m = *c->unit060_;
        if ((a & (S - 1)) || g.key != ((a & ~4095u) | b->bias_) || g.host) return NOT_BUS; // (no page is known while blocked_)
        const uint32_t pa = g.pa | (a & 0xfff);
        if (!(b->bias_ & UNCACHED) && (g.mode <= Unit040::COPYBACK || c->findLine040(0, pa) >= 0)) return NOT_BUS;
        if (!begin(c, u, b, cyc, t)) return NOT_BUS;
        const uint32_t w = g.waits[S >> 1];
        waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
        t.data += 4 + w;
        t.waits += w;
        const uint64_t before = cyc + t.waits;
        c->cycles_ = before;
        c->pc_ = b->cur_->pc + 2 * ((unsigned)u[1].w - b->cur_->base);
        if (!c->busLoad060(pa, v, S)) {
            m.failedWaits_ = c->cycles_ - before;
            m.failed_ = Unit6::FAILED_READ;
            return FAILED;
        }
        steps += g.steps;
        t.waited = c->cycles_ - before;
        return changedIn(c, b) ? LEAVE : DONE;
    }
    // An instruction whose only operand in memory is read from there; after: what it does with v
#define B6_BUS_LOAD(S, a, v, ...)                                                                                      \
    do {                                                                                                               \
        const BusStore done = busLoad<S>(c, u, b, a, v, cyc, steps, t);                                                \
        if (done == NOT_BUS || done == FAILED) B6_SLOW;                                                                \
        __VA_ARGS__;                                                                                                   \
        cyc += t.waited;                                                                                               \
        if (done == DONE) B6_FINISH(t);                                                                                \
        if (c->unit060_->codeGen_ != b->codeGen_ && (u[1].w & 1))                                                      \
            return fetchAfter(c, u, cyc - t.waited, b, steps, t);                                                      \
        uint32_t time;                                                                                                 \
        finish(c, u, b, t, time);                                                                                      \
        cyc += time;                                                                                                   \
        B6_TAIL leaveStore(B6_PASS);                                                                                   \
    } while (0)
    template <int S, int M> static YAC68K_NOINLINE void busToD(B6_ARGS) { // MOVE <ea>,Dn
        const uint32_t a = addr<S, M>(c, u->rs, u->imm, u->xs);
        Late t;
        uint32_t v = 0;
        B6_BUS_LOAD(S, a, v, (moved<S, M>(c, u->rs, a), c->template setD<S>(u->rd, v), c->template logic<S>(v)));
    }
    template <int S, int OP> static YAC68K_NOINLINE void busWithD(B6_ARGS) { // ADD, SUB, AND, OR, CMP <ea>,Dn
        const uint32_t a = addrOf<S>(c, u->ms, u->rs, u->imm, u->xs), d = c->d_[u->rd];
        Late t;
        uint32_t v = 0;
        B6_BUS_LOAD(S, a, v, movedOf<S>(c, u->ms, u->rs, a);
                    if (OP == CMP) c->template cmp<S>(v, d);
                    else c->template setD<S>(u->rd, alu<S, OP>(c, v, d)));
    }
    enum { NO_BIT, BIT_OF_D, BIT_IMM };
    template <int S, int OP, int BIT> static YAC68K_NOINLINE void busTest(B6_ARGS) { // TST, CMPI, BTST
        const uint32_t bit = 1u << ((BIT == BIT_OF_D ? c->d_[u->rs] : u->imm) & 7);
        const uint32_t a = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
        Late t;
        uint32_t v = 0;
        // (fetchAfter() takes the word after the first one for that of the index)
        if ((u->odd & INDEXED) && (OP == CMP || BIT == BIT_IMM)) B6_SLOW;
        B6_BUS_LOAD(S, a, v, movedOf<S>(c, u->md, u->rd, a);
                    if (BIT != NO_BIT) c->flagZ_ = !(v & bit);
                    else if (OP == CMP) c->template cmp<S>(u->imm, v);
                    else c->template logic<S>(v));
    }
    // After LEAVE: run() goes on
    static YAC68K_NOINLINE void leaveStore(B6_ARGS) { // cyc: after it
        (void)end;
        put(c, u + 1, cyc, b, steps);
        b->why_ = AGAIN;
    }
    // Whether the write of u, a MOVE, comes before the fetch of the last long word with the next two words: not if that is
    // the first of the two, unless it writes from memory to an absolute long address, and not for -(An), which writes last
    static bool fetchesAfter(const Blocks* b, const Uop* u) {
        const uint16_t op = b->cur_->code()[u->w];
        return u[1].w & 1 ? (op & 0x01c0) != 0x0100 : early(op);
    }
    // Whether the MOVE op writes before the fetches of its last two words: from memory to an absolute long address
    static bool early(uint16_t op) { return (op & 0x0fc0) == 0x03c0 && (op & 0x30) && (op & 0x3f) != 0x3c; }
    // The same if a line of the instruction cache has changed, and the last fetch of the instruction, after its write, is
    // of another long word: that comes now. cyc: when it began
    static YAC68K_NOINLINE void fetchAfter(Core* c, const Uop* u, uint64_t cyc, Blocks* b, uint64_t steps, const Late& t) {
        const Block& k = *b->cur_;
        const uint16_t* const code = k.code();
        const unsigned l = (u[1].w + 1u) / 2 - 1;
        Unit6& m = *c->unit060_;
        put(c, u + 1, cyc + t.waits + t.waited, b, steps);
        setPast(c, b->pasts_[u->past]);
        if (b->waitedBefore(k, u)) m.time_.lastStall = b->waitedFor_;
        c->holdKey_ = ((k.pc & ~3u) + 4 * l) | HOLD_VALID | (uint32_t)c->sflag_;
        c->holdData_ = longAt(code + 2 * l);
        m.cacheCounter_[1]--;
        if (k.atc) m.atcCounter_[1] = (m.atcCounter_[1] - 1) & 3;
        c->beginTiming020();
        c->t020_.op = code[u->w];
        c->t020_.data = (uint16_t)(t.data - t.waits);
        Timing060& time = m.time_;
        time.own = time.ownWalk = false;
        time.ext = code[u->w + 1];
        if (u->odd & INDEXED) c->noteIndexed060(code[u->w + 1]); // (a read: busToD())
        time.lineWait = time.lineFree;
        time.operand = time.synced = true;
        time.passed = (uint16_t)t.passed;
        time.slack = (uint16_t)t.slack;
        time.busSlack = (uint16_t)t.busSlack;
        time.lineSlack = (uint16_t)(t.began ? t.lineSlack : Late::NO_LIMIT);
        c->pc_ -= 2;
        c->irc_ = u[1].w & 1 ? c->ird_ : c->fetch(c->pc_ + 2);
        c->prefetch();
        c->endInstr060(c->factOf060(code[u->w]));
        c->endStep020();
        b->why_ = AGAIN;
    }
#define B6_BUS_STORE(S, before, after)                                                                                       \
    do {                                                                                                               \
        const BusStore done = busStore<S>(c, u, b, a, v, cyc, steps, t);                                               \
        if (done == NOT_BUS || done == FAILED) {                                                                       \
            before;                                                                                                    \
            B6_SLOW_AFTER(t);                                                                                          \
        }                                                                                                              \
        after;                                                                                                         \
        c->template logic<S>(v);                                                                                       \
        cyc += t.waited;                                                                                               \
        if (done == DONE) B6_FINISH(t);                                                                                \
        if (c->unit060_->codeGen_ != b->codeGen_ && fetchesAfter(b, u)) return fetchAfter(c, u, cyc - t.waited, b, steps, t);           \
        uint32_t time;                                                                                                 \
        finish(c, u, b, t, time);                                                                                      \
        cyc += time;                                                                                                   \
        B6_TAIL leaveStore(B6_PASS);                                                                                   \
    } while (0)
    // The same if the line is copyback and not in the cache
    template <int S, int D> static YAC68K_NOINLINE void moveToLine(B6_ARGS) {
        const uint32_t a = addr<S, D>(c, u->rd, u->imm2, u->xd), v = u->ms == DN ? c->d_[u->rs] : u->ms == AN ? c->a_[u->rs] : u->imm;
        Late t;
        const Place* const p = lineFor<S>(c, u, b, a, cyc, steps, t);
        if (!p) B6_SLOW;
        store<S>(c, b, p, a, v, cyc, steps, t);
        moved<S, D>(c, u->rd, a);
        c->template logic<S>(v);
        B6_FINISH(t);
    }
    template <int S, int M, int D, bool N> static void moveToM(B6_ARGS) { // from a register or a constant
        B6_ENTER;
        const uint32_t v = M == DN ? c->d_[u->rs] : M == AN ? c->a_[u->rs] : u->imm;
        const uint32_t a = addr<S, D>(c, u->rd, u->imm2, u->xd);
        if (N) {
            const Near* const n = nearLine<S>(b, a);
            if (n) {
                toLine<S>(n->line, a, v);
                steps += n->steps;
            } else if (YAC68K_UNLIKELY(!through<S>(c, u, b, a, v, cyc, steps))) {
                B6_TAIL moveToM<S, M, D, false>(B6_PASS);
            }
            moved<S, D>(c, u->rd, a);
            c->template logic<S>(v);
            B6_NEXT(u->clk);
        }
        Late t;
        if (S == 4 && (a & 3) && nearWriteSplit(b, a, v, steps, t)) {
            moved<S, D>(c, u->rd, a);
            c->template logic<S>(v);
            B6_FINISH_ALONE(t); // (it has not waited)
        }
        const Place* const p = canStore<S>(c, u, b, a, cyc, t);
        if (YAC68K_UNLIKELY(!p && b->miss_ == ((a & ~15u) | b->bias_ | WRITE_MISS))) B6_TAIL moveToLine<S, D>(B6_PASS);
        if (!p && (u->odd & INDEXED)) B6_SLOW;
        if (!p) B6_BUS_STORE(S, (void)0, (moved<S, D>(c, u->rd, a)));
        store<S>(c, b, p, a, v, cyc, steps, t);
        moved<S, D>(c, u->rd, a);
        c->template logic<S>(v);
        B6_FINISH(t);
    }
    template <int S, bool N> static void moveMem(B6_ARGS) { // from memory to memory
        B6_ENTER;
        Late t;
        uint32_t v;
        uint64_t both = steps;
        const uint32_t from = addrOf<S>(c, u->ms, u->rs, u->imm, u->xs), old = c->a_[u->rs];
        if (!(N ? nearRead<S>(b, from, both, v) : load<S, false>(c, u, b, from, cyc, both, t, v))) {
            if (N) B6_TAIL moveMem<S, false>(B6_PASS);
            movedOf<S>(c, u->ms, u->rs, from);
            const uint32_t to = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
            const bool ok = (u->odd & INDEXED) ? loadFor<S>(c, u, b, from, to, cyc, both, t, v)
                                                                       : loadFor<S, true>(c, u, b, from, to, cyc, both, t, v);
            c->a_[u->rs] = old;
            if (!ok) B6_SLOW_AFTER(t);
        }
        movedOf<S>(c, u->ms, u->rs, from);
        const uint32_t a = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
        if (N) {
            const Near* const n = nearLine<S>(b, a);
            if (n) {
                toLine<S>(n->line, a, v);
                both += n->steps;
            } else if (YAC68K_UNLIKELY(!through<S>(c, u, b, a, v, cyc + 1, both))) {
                c->a_[u->rs] = old;
                B6_TAIL moveMem<S, false>(B6_PASS);
            }
            steps = both;
        } else if (S == 4 && (a & 3) && nearWriteSplit(b, a, v, both, t)) {
            steps = both;
        } else {
            const Place* const p = canStore<S>(c, u, b, a, cyc, t);
            const uint64_t none = steps;
            steps = both;
            t.passed = 1;
            if (!p && (u->odd & INDEXED)) {
                c->a_[u->rs] = old;
                steps = none;
                B6_SLOW_AFTER(t);
            }
            if (!p) B6_BUS_STORE(S, (c->a_[u->rs] = old, steps = none), movedOf<S>(c, u->md, u->rd, a));
            store<S>(c, b, p, a, v, cyc, steps, t);
        }
        movedOf<S>(c, u->md, u->rd, a);
        c->template logic<S>(v);
        B6_DONE(N);
    }
    enum { ADD, SUB, AND, OR, EOR, CMP, NEG, NOT, TST, CLR };
    template <int S, int OP> static B6_INLINE uint32_t alu(Core* c, uint32_t s, uint32_t d) {
        switch (OP) {
        case ADD: return c->template add<S>(s, d, 0, false);
        case SUB: return c->template sub<S>(s, d, 0, false);
        case AND: return c->template logic<S>(d & s);
        case OR: return c->template logic<S>(d | s);
        case EOR: return c->template logic<S>(d ^ s);
        case NEG: return c->template sub<S>(d, 0, 0, false);
        case NOT: return c->template logic<S>(~d);
        default: return c->template logic<S>(0); // CLR
        }
    }
    template <int S, int M, int OP, bool N> static void toD(B6_ARGS) { // <ea>,Dn
        B6_ENTER;
        Late t;
        uint32_t v;
        if (YAC68K_UNLIKELY(!(source<S, M, N, true>(c, u, b, cyc, steps, t, v)))) {
            if (N) B6_TAIL toD<S, M, OP, false>(B6_PASS);
            B6_TAIL busWithD<S, OP>(B6_PASS);
        }
        const uint32_t d = c->d_[u->rd];
        if (OP == CMP) c->template cmp<S>(v, d);
        else c->template setD<S>(u->rd, alu<S, OP>(c, v, d));
        B6_DONE(N || !inMemory(M));
    }
    template <int S, bool REG_SOURCE, int OP, bool N> static void toMem(B6_ARGS) { // Dn or a constant to memory
        B6_ENTER;
        Late t;
        uint32_t d = 0;
        const uint32_t v = REG_SOURCE ? c->d_[u->rs] : u->imm, a = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
        if (OP == CMP || OP == TST) {
            if (!(N ? nearRead<S>(b, a, steps, d) : load<S>(c, u, b, a, cyc, steps, t, d))) {
                if (N) B6_TAIL toMem<S, REG_SOURCE, OP, false>(B6_PASS);
                takeBack(c, b, t);
                B6_TAIL busTest<S, OP, NO_BIT>(B6_PASS);
            }
            if (OP == CMP) c->template cmp<S>(v, d);
            else c->template logic<S>(d);
        } else if (N) {
            const Near* const n = nearLine<S>(b, a);
            if (n) {
                steps += n->steps;
                if (OP != CLR) {
                    steps += n->steps; // read and written, in the same line
                    d = fromLine<S>(n->line, a);
                }
                toLine<S>(n->line, a, alu<S, OP>(c, v, d));
            } else {
                const uint64_t then = cyc + (OP != CLR);
                if (!canThrough<S>(c, b, a, then) || (OP != CLR && !nearRead<S>(b, a, steps, d))) B6_TAIL toMem<S, REG_SOURCE, OP, false>(B6_PASS);
                through<S>(c, u, b, a, alu<S, OP>(c, v, d), then, steps);
            }
        } else {
            uint64_t both = steps;
            if (OP != CLR) {
                if (!loadFor<S>(c, u, b, a, a, cyc, both, t, d)) B6_SLOW_AFTER(t);
                t.passed = 1;
            }
            const Place* const p = canStore<S>(c, u, b, a, cyc, t);
            if (!p) B6_SLOW_AFTER(t);
            steps = both;
            store<S>(c, b, p, a, alu<S, OP>(c, v, d), cyc, steps, t);
        }
        movedOf<S>(c, u->md, u->rd, a);
        B6_DONE(N);
    }
    template <int S, int OP> static void unary(B6_ARGS) { // Dn
        B6_ENTER;
        const uint32_t d = c->d_[u->rd];
        if (OP == TST) c->template logic<S>(d);
        else c->template setD<S>(u->rd, alu<S, OP>(c, 0, d));
        B6_NEXT(u->clk);
    }
    enum { SWAP, EXT_W, EXT_L, EXTB, EXG_DD, EXG_AA, EXG_DA, NOTHING };
    template <int OP> static void other(B6_ARGS) {
        B6_ENTER;
        uint32_t& d = c->d_[u->rd];
        switch (OP) {
        case SWAP: d = c->template logic<4>(d >> 16 | d << 16); break;
        case EXT_W: c->template setD<2>(u->rd, c->template logic<2>(sext8(d))); break;
        case EXT_L: d = c->template logic<4>(sext16(d)); break;
        case EXTB: d = c->template logic<4>(sext8(d)); break;
        case EXG_DD:
        case EXG_AA:
        default: { // EXG_DA
            uint32_t &x = OP == EXG_AA ? c->a_[u->rd] : d, &y = OP == EXG_DD ? c->d_[u->rs] : c->a_[u->rs];
            const uint32_t v = x;
            x = y;
            y = v;
            break;
        }
        }
        B6_NEXT(u->clk);
    }
    // The bit fields of Dn whose offset and width are in the extension word. KIND as in opBitField(); imm: the offset,
    // 32 - the width in bits 15-8
    template <int KIND> static void fieldD(B6_ARGS) {
        B6_ENTER;
        const unsigned off = u->imm & 31, rest = u->imm >> 8;
        uint32_t &d = c->d_[u->rd], &n = c->d_[u->rs];
        const uint32_t ones = 0xffffffffu >> rest, rot = off ? d << off | d >> (32 - off) : d;
        const uint32_t field = rot >> rest, from = KIND == 7 ? n & ones : field;
        c->flagN_ = (from >> (31 - rest)) & 1;
        c->flagZ_ = from == 0;
        c->flagV_ = c->flagC_ = 0;
        if (KIND == 1) n = field;
        if (KIND == 3) n = (uint32_t)((int32_t)rot >> rest);
        if (KIND == 5) {
            uint32_t at = 0;
            for (uint32_t bit = 0x80000000u >> rest; bit && !(field & bit); bit >>= 1) at++;
            n = off + at;
        }
        if (KIND == 2 || KIND == 4 || KIND >= 6) {
            const uint32_t v = KIND == 2 ? ~field & ones : KIND == 4 ? 0 : KIND == 6 ? ones : from;
            const uint32_t x = (rot & ~(ones << rest)) | v << rest;
            d = off ? x >> off | x << (32 - off) : x;
        }
        B6_NEXT(u->clk);
    }
    // Shifts and rotates of Dn. TYPE: 0 AS, 1 LS, 3 RO (ROX: execOne()); BY_REG: the count in Dn
    template <int S, int TYPE, bool LEFT, bool BY_REG> static void shiftD(B6_ARGS) {
        B6_ENTER;
        const unsigned bits = 8 * S, n = BY_REG ? c->d_[u->rs] & 63 : u->rs;
        const uint32_t v = c->d_[u->rd] & Mask<S>::v;
        uint32_t x = v, out = 0;
        c->flagV_ = 0;
        if (n) {
            if (TYPE == 3) {
                const unsigned k = n & (bits - 1);
                if (k) x = LEFT ? v << k | v >> (bits - k) : v >> k | v << (bits - k);
                x &= Mask<S>::v;
                out = LEFT ? x & 1 : (x & Msb<S>::v) != 0;
            } else if (LEFT) {
                const uint64_t wide = (uint64_t)v << n; // n < 64: 32 + 63 bits do not fit, but bit <bits> does if n <= 32
                x = n < bits ? (uint32_t)wide & Mask<S>::v : 0;
                out = n <= bits ? (uint32_t)(wide >> bits) & 1 : 0;
                if (TYPE == 0) { // V: the sign has changed at any time
                    const uint32_t top = n >= bits ? Mask<S>::v : Mask<S>::v & ~(Mask<S>::v >> n >> 1);
                    c->flagV_ = n >= bits ? v != 0 : ((v & top) != 0 && (v & top) != top);
                }
            } else {
                const int32_t s = S == 1 ? (int32_t)(int8_t)v : S == 2 ? (int32_t)(int16_t)v : (int32_t)v;
                if (TYPE == 0) {
                    const unsigned k = n < bits ? n : bits - 1;
                    x = (uint32_t)(s >> k) & Mask<S>::v;
                    out = n <= bits ? (uint32_t)(s >> (n - 1 < 31 ? n - 1 : 31)) & 1 : (uint32_t)(s < 0);
                } else {
                    x = n < bits ? v >> n : 0;
                    out = n <= bits ? (v >> (n - 1)) & 1 : 0;
                }
            }
            if (TYPE != 3) c->flagX_ = out;
        }
        c->flagC_ = out;
        c->template setNZ<S>(x);
        c->template setD<S>(u->rd, x);
        B6_NEXT(u->clk);
    }
    enum { BTST, BCHG, BCLR, BSET };
    static B6_INLINE uint32_t bitOf(int op, uint32_t v, uint32_t bit) {
        return op == BCHG ? v ^ bit : op == BCLR ? v & ~bit : op == BSET ? v | bit : v;
    }
    template <int OP, bool BY_REG> static void bitD(B6_ARGS) {
        B6_ENTER;
        uint32_t& d = c->d_[u->rd];
        const uint32_t bit = 1u << ((BY_REG ? c->d_[u->rs] : u->imm) & 31);
        c->flagZ_ = !(d & bit);
        d = bitOf(OP, d, bit);
        B6_NEXT(u->clk);
    }
    template <int OP, bool BY_REG, bool N> static void bitMem(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        const uint32_t bit = 1u << ((BY_REG ? c->d_[u->rs] : u->imm) & 7);
        const uint32_t a = addrOf<1>(c, u->md, u->rd, u->imm2, u->xd);
        if (N) {
            if (OP == BTST) {
                if (YAC68K_UNLIKELY(!nearRead<1>(b, a, steps, v))) B6_TAIL bitMem<OP, BY_REG, false>(B6_PASS);
            } else {
                const Near* const n = nearLine<1>(b, a);
                if (n) {
                    steps += 2 * (uint64_t)n->steps;
                    v = fromLine<1>(n->line, a);
                    toLine<1>(n->line, a, bitOf(OP, v, bit));
                } else {
                    if (!canThrough<1>(c, b, a, cyc + 1) || !nearRead<1>(b, a, steps, v)) B6_TAIL bitMem<OP, BY_REG, false>(B6_PASS);
                    through<1>(c, u, b, a, bitOf(OP, v, bit), cyc + 1, steps);
                }
            }
        } else {
            uint64_t both = steps;
            if (!loadFor<1>(c, u, b, a, a, cyc, both, t, v)) {
                takeBack(c, b, t);
                if (OP == BTST) B6_TAIL busTest<1, TST, BY_REG ? BIT_OF_D : BIT_IMM>(B6_PASS);
                B6_SLOW;
            }
            if (OP != BTST) {
                const Place* const p = canStore<1>(c, u, b, a, cyc, t);
                if (!p) B6_SLOW_AFTER(t);
                t.passed = 1;
                store<1>(c, b, p, a, bitOf(OP, v, bit), cyc, both, t);
            }
            steps = both;
        }
        c->flagZ_ = !(v & bit);
        movedOf<1>(c, u->md, u->rd, a);
        B6_DONE(N);
    }
    template <int M, bool SIGNED, bool N> static void mulW(B6_ARGS) {
        B6_ENTER;
        B6_SOURCE(2, M, N, v, mulW<M, SIGNED, false>)
        uint32_t& d = c->d_[u->rd];
        d = c->template logic<4>(SIGNED ? (uint32_t)((int32_t)(int16_t)d * (int32_t)(int16_t)v) : (d & 0xffff) * (v & 0xffff));
        B6_DONE_ALONE(N || !inMemory(M));
    }
    template <int M, bool N> static void divL(B6_ARGS) { // a dividend of 32 bits; imm2: 1 signed, 2 * Dr
        B6_ENTER;
        const uint64_t before = steps;
        const uint32_t an = c->a_[u->rs];
        B6_SOURCE_OF(false, 4, M, N, v, divL<M, false>)
        const uint32_t x = c->d_[u->rd];
        const bool sgn = (u->imm2 & 1) != 0;
        if (YAC68K_UNLIKELY(!v || (sgn && v == 0xffffffffu))) {
            steps = before;
            if (inMemory(M)) c->a_[u->rs] = an;
            B6_SLOW;
        }
        const uint32_t q = sgn ? (uint32_t)((int32_t)x / (int32_t)v) : x / v;
        c->d_[u->imm2 >> 1] = x - q * v;
        c->d_[u->rd] = q;
        c->flagN_ = q >> 31;
        c->flagZ_ = q == 0;
        c->flagV_ = c->flagC_ = 0;
        B6_DONE_ALONE(N || !inMemory(M));
    }
    template <int M, bool N> static void mulL(B6_ARGS) { // a product of 32 bits; imm2: 1 signed
        B6_ENTER;
        B6_SOURCE(4, M, N, v, mulL<M, false>)
        uint32_t& d = c->d_[u->rd];
        const bool sgn = u->imm2 != 0;
        const uint64_t p = sgn ? (uint64_t)((int64_t)(int32_t)v * (int64_t)(int32_t)d) : (uint64_t)v * d;
        const uint32_t lo = (uint32_t)p;
        d = lo;
        c->flagN_ = lo >> 31;
        c->flagZ_ = lo == 0;
        c->flagV_ = sgn ? (int64_t)p != (int64_t)(int32_t)lo : (p >> 32) != 0;
        c->flagC_ = 0;
        B6_DONE_ALONE(N || !inMemory(M));
    }
    static B6_INLINE unsigned lowest(uint32_t mask) { // the place of its lowest 1
#if defined(__GNUC__)
        return (unsigned)__builtin_ctz(mask);
#else
        unsigned n = 0;
        while (!(mask >> n & 1)) n++;
        return n;
#endif
    }
    // For MOVEM.L at 4n + 2: whether all its lines are there, in one page
    static YAC68K_NOINLINE bool allThere(Core* c, const Uop* u, Blocks* b, uint32_t at, uint32_t size, uint64_t cyc, Late& t, bool write) {
        if ((at & 3) != 2 || ((at ^ (at + size - 1)) & ~0xfffu)) return false;
        for (uint32_t a = at; a - at < size; a = (a & ~15u) + 16)
            if (!cached(c, b, a, write)) return false;
        return begin(c, u, b, cyc, t);
    }
    // MOVEM. rd: the number of registers; the mask with D0 in bit 0, also for -(An): the order in memory is the same.
    // First it looks whether all the lines are there
    template <int S, bool N> static void movemToM(B6_ARGS) {
        B6_ENTER;
        const uint32_t size = (uint32_t)S * u->rd;
        const uint32_t at = u->ms == PD ? c->a_[u->rs] - size : addrOf<S>(c, u->ms, u->rs, u->imm, u->xs);
        const bool split = S == 4 && !N && (at & 3);
        Late t;
        if (split && !allThere(c, u, b, at, size, cyc, t, true)) B6_SLOW;
        // (the order of the writes, from the last on, matters if the page before is written in another way)
        if (!N && u->ms == PD && ((at ^ (at + size - 1)) & ~0xfffu)) B6_SLOW;
        for (uint32_t a = at; !split && a - at < size; a = (a & ~15u) + 16) {
            if (N) {
                if (YAC68K_UNLIKELY(!nearLine<S>(b, a | (at & (S - 1))))) B6_TAIL movemToM<S, false>(B6_PASS);
            } else {
                const Place* const p = canStore<S>(c, u, b, a | (at & (S - 1)), cyc, t);
                if (!p) B6_SLOW;
            }
        }
        const uint32_t own = c->a_[u->rs];
        if (u->ms == PD) c->a_[u->rs] = own - S; // what is stored for An, if it is in the list
        uint32_t a = at;
        for (uint32_t m = u->imm2; m; m &= m - 1, a += S) {
            const unsigned i = lowest(m);
            const uint32_t v = i < 8 ? c->d_[i] : c->a_[i - 8];
            if (N) {
                const Near& n = b->near_[PLACES + ((a >> 4) & (PLACES - 1))];
                toLine<S>(n.line, a, v);
                steps += n.steps;
            } else if (split) {
                writeSplit(c, b, a, v, cyc, steps, t);
                t.passed++;
            } else {
                store<S>(c, b, &b->write_[(a >> 4) & (PLACES - 1)], a, v, cyc, steps, t);
                t.passed++; // (each operand is one)
            }
        }
        if (u->ms == PD) c->a_[u->rs] = at;
        if (!N) B6_FINISH_ALONE(t);
        B6_NEXT(u->clk);
    }
    template <int S, bool N> static void movemToR(B6_ARGS) {
        B6_ENTER;
        const uint32_t size = (uint32_t)S * u->rd, at = addrOf<S>(c, u->ms, u->rs, u->imm, u->xs);
        const bool split = S == 4 && !N && (at & 3);
        Late t;
        if (split && !allThere(c, u, b, at, size, cyc, t, false)) B6_SLOW;
        for (uint32_t a = at; !split && a - at < size; a = (a & ~15u) + 16) {
            uint32_t v;
            uint64_t none = 0;
            if (N) {
                if (YAC68K_UNLIKELY(!nearRead<S>(b, a | (at & (S - 1)), none, v))) B6_TAIL movemToR<S, false>(B6_PASS);
            } else {
                if (!load<S, false>(c, u, b, a | (at & (S - 1)), cyc, none, t, v) || !b->read_[(a >> 4) & (PLACES - 1)].line) B6_SLOW;
            }
        }
        uint32_t a = at;
        for (uint32_t m = u->imm2; m; m &= m - 1, a += S) {
            const unsigned i = lowest(m);
            const Near& n = b->near_[(a >> 4) & (PLACES - 1)];
            uint32_t v;
            if (split) {
                v = readSplit(b, a, steps, t);
            } else {
                v = S == 2 ? sext16(fromLine<S>(n.line, a)) : fromLine<S>(n.line, a);
                steps += n.steps;
            }
            if (i < 8) c->d_[i] = v;
            else c->a_[i - 8] = v;
        }
        if (u->ms == PI) c->a_[u->rs] = a;
        if (!N) B6_FINISH_ALONE(t);
        B6_NEXT(u->clk);
    }
    template <bool N> static void link(B6_ARGS) { // imm: the displacement
        B6_ENTER;
        const uint32_t sp = c->a_[7] - 4, v = c->a_[u->rd];
        Late t;
        if (N) {
            const Near* const n = nearLine<4>(b, sp);
            if (n) {
                toLine<4>(n->line, sp, v);
                steps += n->steps;
            } else if (YAC68K_UNLIKELY(!through<4>(c, u, b, sp, v, cyc, steps))) {
                B6_TAIL link<false>(B6_PASS);
            }
        } else {
            const Place* const p = canStore<4>(c, u, b, sp, cyc, t);
            if (!p) B6_SLOW;
            store<4>(c, b, p, sp, v, cyc, steps, t);
        }
        c->a_[7] = sp;
        c->a_[u->rd] = sp;
        c->a_[7] += u->imm;
        B6_DONE(N);
    }
    template <bool N> static void unlk(B6_ARGS) {
        B6_ENTER;
        const uint32_t a = c->a_[u->rd];
        Late t;
        uint32_t v;
        if (!(N ? nearRead<4>(b, a, steps, v) : load<4>(c, u, b, a, cyc, steps, t, v))) {
            if (N) B6_TAIL unlk<false>(B6_PASS);
            B6_SLOW;
        }
        c->a_[7] = a + 4;
        c->a_[u->rd] = v;
        B6_DONE_ALONE(N);
    }
    // DIV: by zero, and what overflows a register of the host, with execOne()
    template <int M, bool SIGNED, bool N> static void divW(B6_ARGS) {
        B6_ENTER;
        const uint64_t before = steps;
        const uint32_t an = c->a_[u->rs];
        B6_SOURCE_OF(false, 2, M, N, v, divW<M, SIGNED, false>)
        v &= 0xffff;
        uint32_t& d = c->d_[u->rd];
        if (YAC68K_UNLIKELY(!v || (SIGNED && v == 0xffff))) {
            steps = before;
            if (inMemory(M)) c->a_[u->rs] = an;
            B6_SLOW;
        }
        uint32_t q, rest;
        bool over;
        if (SIGNED) {
            const int32_t s = (int32_t)(int16_t)v, x = (int32_t)d / s;
            over = x < -32768 || x > 32767;
            q = (uint32_t)x & 0xffff;
            rest = (uint32_t)((int32_t)d % s);
        } else {
            q = d / v;
            over = q > 0xffff;
            rest = d % v;
        }
        c->flagV_ = over;
        c->flagC_ = 0;
        c->flagN_ = over ? 1 : q >> 15;
        c->flagZ_ = over ? 0 : q == 0;
        if (!over) d = rest << 16 | q;
        B6_DONE_ALONE(N || !inMemory(M));
    }
    template <int S, bool SUBTRACT> static void addx(B6_ARGS) { // Dn,Dn
        B6_ENTER;
        const uint32_t v = c->d_[u->rs], d = c->d_[u->rd];
        c->template setD<S>(u->rd, SUBTRACT ? c->template sub<S>(v, d, c->flagX_, true) : c->template add<S>(v, d, c->flagX_, true));
        B6_NEXT(u->clk);
    }
    template <int S> static void negx(B6_ARGS) { // Dn
        B6_ENTER;
        c->template setD<S>(u->rd, c->template sub<S>(c->d_[u->rd], 0, c->flagX_, true));
        B6_NEXT(u->clk);
    }
    template <int S, bool LEFT, bool BY_REG> static void roxD(B6_ARGS) {
        B6_ENTER;
        const int n = BY_REG ? (int)(c->d_[u->rs] & 63) : u->rs;
        c->template setD<S>(u->rd, c->template shift<S, SH_ROX, LEFT>(c->d_[u->rd], n));
        B6_NEXT(u->clk);
    }
    static void sccD(B6_ARGS) {
        B6_ENTER;
        c->template setD<1>(u->rd, c->cond(u->rs) ? 0xff : 0);
        B6_NEXT(u->clk);
    }
    template <int S> static void tstA(B6_ARGS) {
        B6_ENTER;
        c->template logic<S>(c->a_[u->rd]);
        B6_NEXT(u->clk);
    }
    static void sccM(B6_ARGS) {
        B6_ENTER;
        const uint32_t a = addrOf<1>(c, u->md, u->rd, u->imm2, u->xd), v = c->cond(u->rs) ? 0xff : 0;
        Late t;
        const Place* const p = canStore<1>(c, u, b, a, cyc, t);
        if (!p) B6_SLOW;
        store<1>(c, b, p, a, v, cyc, steps, t);
        movedOf<1>(c, u->md, u->rd, a);
        B6_FINISH(t);
    }
    template <bool N> static void pea(B6_ARGS) {
        B6_ENTER;
        const uint32_t v = addrOf<4>(c, u->ms, u->rs, u->imm, u->xs), a = c->a_[7] - 4;
        if (N) {
            const Near* const n = nearLine<4>(b, a);
            if (n) {
                toLine<4>(n->line, a, v);
                steps += n->steps;
            } else if (YAC68K_UNLIKELY(!through<4>(c, u, b, a, v, cyc, steps))) {
                B6_TAIL pea<false>(B6_PASS);
            }
            c->a_[7] = a;
            B6_NEXT(u->clk);
        }
        Late t;
        const Place* const p = canStore<4>(c, u, b, a, cyc, t);
        if (!p) B6_SLOW;
        store<4>(c, b, p, a, v, cyc, steps, t);
        c->a_[7] = a;
        B6_FINISH_ALONE(t);
    }

    // ------------------------------------------------ the end of a block

    // Whether the block that a way led to can be used again: mostly only a line has gone and come back
    B6_INLINE bool again(Core* c, const Way& w) {
        return w.next != &nowhere_ && current(c, *w.next) == YES && !more(c, *w.next);
    }
    // On to the block of a way
#define B6_GO(w, way, time)                                                                                            \
    do {                                                                                                               \
        Block* const n = (w).next;                                                                                     \
        steps += (w).steps;                                                                                            \
        cyc += (time);                                                                                                 \
        b->cur_ = n;                                                                                                   \
        b->last_ = reinterpret_cast<uintptr_t>(u) | (uintptr_t)(way);                                                  \
        u = n->uops();                                                                                                 \
        B6_TAIL u->fn(B6_PASS);                                                                                        \
    } while (0)

    // ---- A branch or jump whose fetch of the next instruction is not in the cache. The line is read here if it is in
    // a fast page, so that nothing can go wrong, and has the words of a block from before
    struct Miss {
        Block* next;
        uint32_t from[2];        // the physical addresses of the lines to be read
        const uint8_t* host[2];  // their memory
        uint32_t waits[2];       // the wait states of all four long words
        int lines;
    };
    Miss hint_;          // next: from waiting(), or nullptr
    unsigned hintFirst_;
    // Whether k, to which a way leads, only waits for lines from memory with its first words: there is no other block then,
    // and find() is not needed. first, last: as for missed(), which gets k from here then
    YAC68K_NOINLINE bool waiting(Core* c, Block& k, unsigned first, unsigned last) {
        hint_.next = nullptr;
        if (&k == &nowhere_ || k.xlat != gen_ || (c->cacr_ & CACR060_NAI)) return false;
        if (first <= last && fits(c, k, first, last, hint_)) {
            hintFirst_ = first;
        } else {
            const Uop* const u = k.uops();
            if (last || k.lines() < 2 || (16 - (k.pc & 15)) / 2 > next(k, u) - u->w + 1 || !fits(c, k, 1, 1, hint_)) return false;
            hintFirst_ = 1;
        }
        hint_.next = &k;
        return true;
    }
    // The place of the instruction after u, which can be the last one
    static unsigned next(const Block& k, const Uop* u) { return u->at + 1u < k.n ? u[1].w : k.fall; }
    // Whether the first instruction of k goes on into its line j (build(): it cannot be done without that)
    static bool reaches(const Block& k, unsigned j) {
        const Uop* const u = k.uops();
        const int line = k.code()[u->w] >> 12;
        return next(k, u) + (line < 4 || line > 6 ? 2u : 0u) > 8 * j - ((k.pc & 12) >> 1);
    }
    // The block for the instruction at `to` after past, if of its lines only those from first to last are not in the cache
    YAC68K_NOINLINE bool missed(Core* c, uint32_t to, uint16_t past, unsigned first, unsigned last, Miss& s) {
        if ((to & 1) || full_ || (c->cacr_ & CACR060_NAI)) return false;
        if (Block* const k = hint_.next) {
            if (!((k->pc ^ to) | (uint32_t)(k->past ^ past))) {
                if (first != hintFirst_) return false; // (then crossing() asks)
                s = hint_;
                hint_.next = nullptr;
                return true;
            }
            hint_.next = nullptr;
        }
        const uint32_t x = hash(to, past, cfg_);
        for (uint32_t link = table_[place(x)], next; link; link = next) {
            Block* const k = at(link);
            next = k->chain;
            if (((link & ~(uint32_t)LINK) ^ tagOf(x)) | (k->pc ^ to) | (uint32_t)(k->past ^ past) | (uint32_t)(k->cfg ^ cfg_)) continue;
            if (k->xlat != gen_ && !translated(c, *k)) continue;
            if (fits(c, *k, first, last, s)) return s.next = k, true;
            for (unsigned j = last + 1; j < k->lines(); j++)
                if (c->findLine040(1, k->pa + 16 * j) < 0) {
                    if (reaches(*k, j)) return false;
                    break;
                }
        }
        if (!seen(to)) return false;
        Block* const k = build(c, to, past, first, last);
        if (!k) return false;
        s.next = k;
        return fits(c, *k, first, last, s); // (it does: build() has just looked)
    }
    // Whether k has the words of its lines; those that are to be read (from line `first` to line `last` of it) from memory
    static bool fits(Core* c, Block& k, unsigned first, unsigned last, Miss& s) {
        const unsigned lines = k.lines(), before = (k.pc & 12) >> 1;
        const uint16_t* const code = k.code();
        s.lines = 0;
        for (unsigned j = 0; j < lines; j++) {
            if (k.uses()[j].line >= 0) continue;
            const uint32_t pa = k.pa + 16 * j;
            const int l = c->findLine040(1, pa);
            const uint8_t* from = nullptr;
            if (l < 0) {
                if (j < first || j > last) return false;
                from = lineAt(c, pa, s.waits[s.lines]);
                if (!from) return false;
                s.from[s.lines] = pa;
                s.host[s.lines++] = from;
            }
            const unsigned end = 8 * j + 8 < before + k.words ? 8 * j + 8 : before + k.words;
            for (unsigned i = j ? 8 * j : before; i < end; i += 2) {
                const uint32_t v = from ? hostLong(from + 2 * (i & 7)) : c->unit060_->cacheData_[1][l][(i & 7) >> 1];
                if (v != longAt(code + (i - before))) return false;
            }
        }
        return s.lines != 0;
    }
    // The memory of the line at pa, if that can be read here into the instruction cache
    static const uint8_t* lineAt(Core* c, uint32_t pa, uint32_t& waits) {
        CycleClass e;
        const uint8_t* const p = c->cyclePage(pa, c->fcProg(), false, e);
        if (!p || c->inhibited040(pa, c->fcProg(), true)) return nullptr;
        waits = e.waits ? e.waits[2] + 3u * e.waits[6] : 0;
        return p + (pa & 0xfff0);
    }
    static uint32_t hostLong(const uint8_t* p) {
        return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
    }
    // Reads the lines (fetchCached040(), readLongs040()). count: the steps of the instruction cache's counter until the
    // fetch of the first one
    void fetchLines(Core* c, const Miss& s, uint32_t count, uint64_t cyc, Late& t) {
        Unit6& m = *c->unit060_;
        for (int n = 0; n < s.lines; n++) {
            const uint32_t pa = s.from[n], w = s.waits[n];
            const uint8_t counter = m.cacheCounter_[1];
            m.cacheCounter_[1] = (uint8_t)(counter + count + (uint32_t)n);
            const int i = c->victim040(1, pa);
            m.cacheCounter_[1] = counter;
            m.dropCode(i);
            for (int j = 0; j < 4; j++) m.cacheData_[1][i][j] = hostLong(s.host[n] + 4 * j);
            m.cacheTag_[1][i] = (pa & M68040Unit::LINE_TAG) | M68040Unit::LINE_VALID;
            waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
            t.data += 5 + w;
            t.waits += w;
        }
        codeGen_ = m.codeGen_;
        dropLines(c);
        linked<false>(c, *s.next); // (fits() has compared the words)
    }
    // After a branch of 0 clocks (Past::carry) the block is the same as after a longer one, if it does not begin with a
    // branch: the one without carry. For such a past these two look for that first
    uint32_t without(uint32_t past) { return pasts_[past].carry == 1 ? after(past, -1) : past; }
    Block* findAfter(Core* c, uint32_t to, uint16_t past) {
        const uint16_t less = (uint16_t)without(past);
        Block* const n = find(c, to, less);
        return less == past || (n && !n->folds) ? n : find(c, to, past);
    }
    bool missedAfter(Core* c, uint32_t to, uint16_t past, unsigned first, unsigned last, Miss& s) {
        const uint16_t less = (uint16_t)without(past);
        if (less == past) return missed(c, to, past, first, last, s);
        const Miss hint = hint_;
        if (missed(c, to, less, first, last, s) && !s.next->folds) return true;
        hint_ = hint;
        return missed(c, to, past, first, last, s);
    }
    // Whether n is the block after past
    bool follows(const Block* n, uint16_t past) { return n->past == past || (!n->folds && n->past == without(past)); }
    // The time and the past of a way if the branch u takes more clocks than that: one of 0 leaves another past then
    template <int WAY> void longer(const Uop* u, uint32_t& clk, uint16_t& past) {
        if (clk > 1) return;
        if (clk) {
            if (u->odd & (WAY ? FORCED << 1 : FORCED)) clk = 0; // (1 instead of 0: not then)
            return;
        }
        Past p = pasts_[past];
        p.carry = 0;
        past = number(p);
    }
    // Whether the operand of size s of u with this mode is in the cache: then nothing waits for it, nor it for anything
    template <int S> bool here(Core* c, int m, int r, uint32_t k, unsigned x, bool write, bool& bus) {
        const uint32_t a = addrOf<S>(c, m, r, k, x);
        const Place* const places = write ? write_ : read_;
        const Place& p = places[(a >> 4) & (PLACES - 1)];
        if (p.key != keyOf<S>(a, bias_) || (*p.tag & p.mask) != p.want || (!p.line && p.lines != linesAt(a))) {
            if (S == 4 && (a & 3) == 2 && (a & 0xffe) != 0xffe) // two words in lines
                return !write && cached(c, this, a, false) && cached(c, this, a + 2, false);
            if ((a & (S - 1)) || !place(c, a, write)) return false;
        }
        if (!write) return p.line != nullptr;
        if (!p.host) return true;
        bus = true; // the store buffer
        return !p.precise;
    }
    bool here(Core* c, int s, int m, int r, uint32_t k, unsigned x, bool write, bool& bus) {
        if (!inMemory(m)) return true;
        return s == 1 ? here<1>(c, m, r, k, x, write, bus) : s == 2 ? here<2>(c, m, r, k, x, write, bus) : here<4>(c, m, r, k, x, write, bus);
    }
    // Whether the time of u is the same if a wait that comes in it is put before it: no operand waits for the bus.
    // memory: it has operands there; bus: it writes one through the store buffer, but not to the Bus
    bool alone(Core* c, const Uop* u, uint16_t op, bool& memory, bool& bus) {
        const int mode = (op >> 3) & 7, sz = (op >> 6) & 3, line = op >> 12;
        int s = 1 << sz;
        bool reads = true, writes = false; // of md
        bus = false;
        memory = inMemory(u->ms) || inMemory(u->md);
        if (u->fn == &other060) return false;
        switch (line) {
        case 0:
            if (op & 0x0100) s = 1;
            if (((op >> 9) & 7) == 4) s = 1;
            writes = op & 0x0100 || ((op >> 9) & 7) == 4 ? sz != 0 : ((op >> 9) & 7) != 6;
            break;
        case 1:
        case 2:
        case 3:
            s = line == 1 ? 1 : line == 2 ? 4 : 2;
            reads = false;
            writes = true;
            if (inMemory(u->ms) && inMemory(u->md) && u->rs == u->rd && (u->ms == PI || u->ms == PD)) return false;
            break;
        case 4:
            if ((op & 0xf1c0) == 0x41c0 && mode >= 2) return memory = false, true; // LEA
            if ((op & 0xffc0) == 0x4c00) {
                s = 4;
                break;
            }
            if ((op & 0xf900) == 0x4000) { // (MOVE from SR and to CCR have no function)
                writes = true;
                reads = (op & 0xff00) != 0x4200;
                break;
            }
            if ((op & 0xff00) == 0x4a00) break;
            return mode == 0 && (op & 0xfe00) == 0x4800; // EXT, SWAP
        case 5:
            if (sz == 3) {
                if (mode == 1) return false;
                s = 1;
                reads = false;
            }
            writes = true;
            break;
        case 7: return true;
        case 8:
        case 9:
        case 0xb:
        case 0xc:
        case 0xd:
            if (sz == 3) {
                if (line == 8) return false;
                s = line != 0xc && (op & 0x100) ? 4 : 2;
            } else {
                writes = (op & 0x100) != 0;
            }
            break;
        case 0xe: return true;
        default: return false;
        }
        if (!memory) return true;
        if (nearBias_ != bias_) return false; // (a line is being read)
        return here(c, s, u->ms, u->rs, u->imm, u->xs, false, bus) &&
               (!reads || here(c, s, u->md, u->rd, u->imm2, u->xd, false, bus)) &&
               (!writes || here(c, s, u->md, u->rd, u->imm2, u->xd, true, bus));
    }
    // A block at pc whose first instruction goes on into the next line, which is not in the cache: it is read here, and
    // cyc is later by the time that this takes. count: as for fetchLines(), at the start of the instruction. Only if
    // that is the same as to wait in the middle of the instruction. fresh: from run(). nullptr: nothing has changed
    YAC68K_NOINLINE Block* crossing(Core* c, uint32_t pc, uint16_t past, uint32_t count, uint64_t end, uint64_t& cyc, Late& t, bool fresh = false) {
        const unsigned words = (16 - (pc & 15)) / 2; // of the first line
        Miss s;
        if (words < 2 || words > 6 || !missedAfter(c, pc, past, 1, 1, s)) return nullptr;
        const Block& k = *s.next;
        const Uop* const u = k.uops();
        const unsigned own = next(k, u) - u->w; // it fetches one more
        if (words > own + 1 || (fresh && !held(c, k))) return nullptr;
        bool memory, bus;
        const uint16_t op = k.code()[u->w];
        if (!alone(c, u, op, memory, bus)) return nullptr;
        if (bus && words + ((op >> 12) - 1u < 3 && early(op)) > own) return nullptr; // (the write comes before the fetch)
        const uint64_t busy = ahead(c->unit060_->time_.busFree, cyc);
        if (cyc + busy + 5 + s.waits[0] + u->clk >= end) return nullptr;
        if (busy && (memory || (u->odd & ODD_WAIT))) return nullptr;
        fetchLines(c, s, count + ((16 - (pc & 12)) >> 2) - ((k.base + 1u) >> 1) - 1, cyc, t);
        cyc += t.data - (u->stall < t.slack ? u->stall : t.slack);
        return s.next;
    }
    template <int WAY> static void counted(Core* c, const Block* k, const Uop* u) { // the register of DBcc
        if ((k->code()[u->w] >> 12) != 5) return;
        uint32_t& d = c->d_[u->rd];
        if (WAY) d--;
        else if (!c->cond(u->rs)) d |= 0xffff;
    }
    // For Bcc and DBcc
    template <int WAY> static YAC68K_NOINLINE void branchMiss(B6_ARGS) {
        Block* const k = b->cur_;
        const Way& w = wayOf(u, WAY);
        const uint32_t to = WAY ? w.target : k->pc + 2u * ((unsigned)k->fall - k->base);
        uint16_t past = k->after[WAY];
        uint32_t time = w.clk;
        b->template longer<WAY>(u, time, past);
        Miss s;
        Late t;
        // (after a branch that is not taken only the second of the two words is fetched)
        const unsigned second = (to & 15) == 14;
        if (!b->missedAfter(c, to, past, WAY ? 0 : second, second, s)) {
            uint64_t later = cyc + w.clk;
            Block* const n = b->crossing(c, to, k->after[WAY], (uint32_t)(steps >> 32) + k->fetches[WAY] + (WAY ? 1 + ((to & 3) >> 1) : 0),
                                         end, later, t);
            if (!n) B6_LEAVE;
            counted<WAY>(c, k, u);
            Way now;
            now.next = n;
            now.steps = (uint64_t)(k->fetches[WAY] + (WAY ? n->jumped : 0)) << 32;
            const_cast<Way&>(w).next = n;
            const_cast<Way&>(w).steps = now.steps;
            steps += now.steps;
            cyc = later;
            b->cur_ = n;
            b->last_ = reinterpret_cast<uintptr_t>(u) | (uintptr_t)WAY;
            u = n->uops();
            if (t.slack) b->waits(u, t);
            B6_TAIL u->fn(B6_PASS);
        }
        if (b->pasts_[past].pairable && ahead(c->unit060_->time_.busFree, cyc)) B6_LEAVE;
        const uint32_t before = (uint32_t)(steps >> 32) + k->fetches[WAY];
        b->fetchLines(c, s, WAY ? before + (s.from[0] != s.next->pa) : before - 1, cyc, t);
        time += t.data; // (a branch uses no address register: no stall)
        counted<WAY>(c, k, u);
        Way now;
        now.next = s.next;
        now.steps = (uint64_t)(k->fetches[WAY] + (WAY ? s.next->jumped : 0)) << 32;
        if (b->follows(s.next, k->after[WAY])) const_cast<Way&>(w).next = now.next, const_cast<Way&>(w).steps = now.steps;
        B6_GO(now, WAY, time);
    }
    // The block at the end of a way that is not known, or was made at another gen_. Nothing has changed yet: then the
    // branch is done again
    template <int WAY> static YAC68K_NOINLINE void seek(B6_ARGS) {
        Block* const k = b->cur_;
        Way& w = wayOf(u, WAY);
        const bool branch = WAY || u->fn != &stop;
        b->hint_.next = nullptr;
        if (!WAY && k->noFall) {
            if (!more(c, *k)) B6_TAIL branchMiss<0>(B6_PASS);
            k->gen = 0; // (find() is to make a longer one)
            B6_LEAVE;
        }
        soon(w.next);
        if (b->again(c, w)) B6_TAIL u->fn(B6_PASS);
        const uint32_t to = WAY ? w.target : k->pc + 2u * ((unsigned)k->fall - k->base);
        const unsigned second = (to & 15) == 14;
        Block* const n = b->waiting(c, *w.next, branch ? (WAY ? 0 : second) : 1, branch ? second : 0) ? nullptr : b->findAfter(c, to, k->after[WAY]);
        if (!n && branch) B6_TAIL branchMiss<WAY>(B6_PASS);
        if (!n) {
            Late t;
            Block* const x = b->crossing(c, to, k->after[0],
                                         (uint32_t)(steps >> 32) + k->fetches[0], end, cyc, t);
            if (!x) B6_LEAVE;
            const uint64_t more = (uint64_t)k->fetches[0] << 32; // as stop()
            w.next = x;
            w.steps = more;
            steps += more;
            b->cur_ = x;
            b->last_ = reinterpret_cast<uintptr_t>(u);
            u = x->uops();
            if (t.slack) b->waits(u, t);
            B6_TAIL u->fn(B6_PASS);
        }
        w.next = n;
        w.steps = (uint64_t)(k->fetches[WAY] + (WAY ? n->jumped : 0)) << 32;
        B6_TAIL u->fn(B6_PASS);
    }
    // The header of n is read now, and these lines next
    static B6_INLINE void soon(const Block* n) {
        const uintptr_t p = (uintptr_t)n; // (it can be the last block, with less than that behind it)
        YAC68K_PREFETCH(reinterpret_cast<const void*>(p + 64));
        YAC68K_PREFETCH(reinterpret_cast<const void*>(p + 128));
        YAC68K_PREFETCH(reinterpret_cast<const void*>(p + 192));
    }
    static B6_INLINE bool open(const Blocks* b, const Way& w) { return YAC68K_LIKELY(w.next->gen == b->gen_); }

    // ---- The branch cache (Core::predict060()). A way is only gone at once if that changes nothing there: the entry says
    // so with its highest count, or its lowest, or there is none and it stays so
    enum { OFF, FORWARD, BACKWARD }; // Bcc: without the branch cache, and its direction
    static B6_INLINE bool takenAsExpected(const Blocks* b, const Uop* u) {
        return YAC68K_LIKELY(b->branches_[wayOf(u, 1).entry] == (wayOf(u, 0).target | 3));
    }
    static B6_INLINE bool passedAsExpected(const Blocks* b, const Uop* u) {
        return YAC68K_LIKELY(b->branches_[wayOf(u, 0).entry] == wayOf(u, 0).target);
    }
    // A Bcc forward that is not taken takes the same without an entry
    static B6_INLINE bool passedForward(const Blocks* b, const Uop* u) {
        const uint32_t tag = wayOf(u, 0).target;
        const uint32_t* const set = b->branches_ + (wayOf(u, 0).entry & ~3u);
        const auto counts = [tag, set](int i) { return (unsigned)((set[i] ^ tag) - 1 < 3); }; // from 1 to 3
        return YAC68K_LIKELY(!(counts(0) | counts(1) | counts(2) | counts(3)));
    }
    // The entry of u, or -1
    static int entryOf(const Blocks* b, const Uop* u) {
        const uint32_t tag = wayOf(u, 0).target, set = wayOf(u, 0).entry & ~3u;
        for (uint32_t i = set; i < set + 4; i++)
            if ((b->branches_[i] ^ tag) < 4) return (int)i;
        return -1;
    }
    // The entry of u says that it goes this way: true, and it has its highest or lowest count now
    template <int WAY> static bool expected(Blocks* b, const Uop* u) {
        const int i = entryOf(b, u);
        if (i < 0 || ((b->branches_[i] & 3) >= 2) != (WAY != 0)) return false;
        wayOf(u, WAY).entry = (uint8_t)i;
        b->branches_[i] = wayOf(u, 0).target | (WAY ? 3 : 0);
        return true;
    }
    // Bcc and DBcc that are not yet known to go the way that was expected
    template <int WAY> static YAC68K_NOINLINE void surprise(B6_ARGS) {
        if (expected<WAY>(b, u)) B6_TAIL u->fn(B6_PASS);
        Block* const k = b->cur_;
        if (!WAY && k->noFall) B6_LEAVE;
        Way& w = wayOf(u, WAY);
        if (w.next->past != k->slow[WAY] || !(open(b, w) || b->again(c, w))) {
            const uint32_t to = WAY ? w.target : k->pc + 2u * ((unsigned)k->fall - k->base);
            b->hint_.next = nullptr;
            Block* const n = b->find(c, to, k->slow[WAY]);
            if (!n) B6_LEAVE;
            const uint64_t more = (uint64_t)(k->fetches[WAY] + (WAY ? n->jumped : 0)) << 32;
            if (!b->follows(n, k->after[WAY]) && (WAY || u->xs != BACKWARD)) {
                const uint32_t time = entryOf(b, u) < 0 ? w.unknown : w.wrong;
                c->predict060(k->pc + 2 * ((unsigned)u->w - k->base), WAY != 0);
                counted<WAY>(c, k, u);
                Way now;
                now.next = n;
                now.steps = more;
                B6_GO(now, WAY, time);
            }
            w.next = n; // (a loop mostly ends as it was not expected to: for that way bcc() looks at the past)
            w.steps = more;
        }
        const uint32_t time = entryOf(b, u) < 0 ? w.unknown : w.wrong;
        c->predict060(k->pc + 2 * ((unsigned)u->w - k->base), WAY != 0);
        counted<WAY>(c, k, u);
        B6_GO(w, WAY, time);
    }
    // The same for BSR, and JMP and JSR to an address in the instruction
    static YAC68K_NOINLINE void surprised(B6_ARGS) {
        if (expected<1>(b, u)) B6_TAIL u->fn(B6_PASS);
        B6_LEAVE;
    }

    template <int CC, int CACHE> static void bcc(B6_ARGS) {
        B6_ENTER_LAST;
        const uint32_t N = c->flagN_, Z = c->flagZ_, V = c->flagV_, C = c->flagC_;
        const bool yes = CC == 0   ? true
                         : CC == 2 ? !(C | Z)
                         : CC == 3 ? (C | Z) != 0
                         : CC == 4 ? !C
                         : CC == 5 ? C != 0
                         : CC == 6 ? !Z
                         : CC == 7 ? Z != 0
                         : CC == 8 ? !V
                         : CC == 9 ? V != 0
                         : CC == 10 ? !N
                         : CC == 11 ? N != 0
                         : CC == 12 ? N == V
                         : CC == 13 ? N != V
                         : CC == 14 ? !(Z | (N ^ V))
                                    : (Z | (N ^ V)) != 0;
        if (yes) {
            if (CACHE && !takenAsExpected(b, u)) B6_TAIL surprise<1>(B6_PASS);
            const Way& w = wayOf(u, 1);
            if (!open(b, w)) B6_TAIL seek<1>(B6_PASS);
            B6_GO(w, 1, w.clk);
        }
        if (CACHE && !(CACHE == FORWARD ? passedForward(b, u) : passedAsExpected(b, u))) B6_TAIL surprise<0>(B6_PASS);
        Way& w = wayOf(u, 0);
        if (CACHE == BACKWARD && w.next->past != b->cur_->after[0]) w.next = &b->nowhere_; // that of surprise()
        if (!open(b, w)) B6_TAIL seek<0>(B6_PASS);
        B6_GO(w, 0, w.clk);
    }
    template <bool ALWAYS_COUNTS, bool CACHE> static void dbcc(B6_ARGS) { // ALWAYS_COUNTS: DBRA
        B6_ENTER_LAST;
        const uint32_t d = c->d_[u->rd];
        const bool count = ALWAYS_COUNTS || !c->cond(u->rs);
        if (count && (d & 0xffff) != 0) {
            if (CACHE && !takenAsExpected(b, u)) B6_TAIL surprise<1>(B6_PASS);
            const Way& w = wayOf(u, 1);
            if (!open(b, w)) B6_TAIL seek<1>(B6_PASS);
            c->d_[u->rd] = d - 1;
            B6_GO(w, 1, w.clk);
        }
        if (CACHE && !passedAsExpected(b, u)) B6_TAIL surprise<0>(B6_PASS);
        const Way& w = wayOf(u, 0);
        if (!open(b, w)) B6_TAIL seek<0>(B6_PASS);
        if (count) c->d_[u->rd] = d | 0xffff;
        B6_GO(w, 0, w.clk);
    }
    // The block at an address that is known only now
    static YAC68K_NOINLINE bool seekJump(Core* c, const Uop* u, Blocks* b, uint32_t to) {
        Block* const k = b->cur_;
        Way& w = wayOf(u, 1);
        b->hint_.next = nullptr;
        if (to & 1) return false;
        if (w.target == to && (b->again(c, w) || b->waiting(c, *w.next, 0, (to & 15) == 14))) return !b->hint_.next;
        Block* const n = b->findAfter(c, to, k->after[1]);
        if (!n) return false;
        const Way& times = wayOf(u, 0);
        w.next = n;
        w.target = to;
        w.steps = (uint64_t)(k->fetches[1] + n->jumped) << 32;
        w.clk = (int32_t)(to - (k->pc + 2 * ((unsigned)u->w - k->base))) > 0 ? times.unknown : times.clk;
        return true;
    }
    // Whether the long word that canStore() has found places for goes to the memory of the lines of s, of which
    // missedAfter() has compared the words: pages can have the same memory
    bool changes(const Miss& s, uint32_t a) const {
        for (int i = 0; i < 2; i++, a += 2) {
            const uint8_t* const h = write_[(a >> 4) & (PLACES - 1)].host;
            for (int n = 0; h && n < s.lines; n++)
                if ((uintptr_t)h + (a & 15) + 1 - (uintptr_t)s.host[n] < 17) return true; // 2 bytes, of 16
        }
        return false;
    }
    // JMP, JSR, BSR and RTS. The time of a jump depends on its direction. It cannot be beside another instruction in
    // the pipelines, so no wait of an earlier one matters after it
    enum { JMP, JSR, RTS };
    // JSR and BSR: the first word at the target is fetched before the push, or after it
    template <int OP> static YAC68K_NOINLINE void jumpMiss(B6_ARGS) {
        Block* const k = b->cur_;
        const uint32_t sp = c->a_[7];
        const bool bsr = OP == JSR && (k->code()[u->w] >> 12) == 6;
        Late t;
        Miss s;
        uint32_t to;
        const Place* p = nullptr;
        uint64_t all = steps;
        if (OP == RTS) {
            if (!load<4, false>(c, u, b, sp, cyc, all, t, to)) B6_LEAVE;
        } else {
            to = addrOf<4>(c, u->ms, u->rs, u->imm, u->xs);
            if (OP == JSR && !(p = canStore<4>(c, u, b, sp - 4, cyc, t))) B6_LEAVE;
            if (OP == JSR && !bsr && (to & 15) == 14) B6_LEAVE; // (the push is between the two lines)
        }
        const Way& times = wayOf(u, 0);
        const uint8_t clk = (int32_t)(to - (k->pc + 2 * ((unsigned)u->w - k->base))) > 0 ? times.unknown : times.clk;
        uint32_t time = clk;
        uint16_t past = k->after[1];
        b->template longer<1>(u, time, past);
        if (!b->missedAfter(c, to, past, 0, (to & 15) == 14, s)) B6_LEAVE;
        if (bsr && b->changes(s, sp - 4)) B6_LEAVE;
        const uint32_t count = (uint32_t)(steps >> 32) + k->fetches[1] + (s.from[0] != s.next->pa);
        if (!bsr) b->fetchLines(c, s, count, cyc, t);
        if (OP == RTS) c->a_[7] = sp + 4;
        if (OP == JSR) {
            store<4>(c, b, p, sp - 4, u->imm2, cyc, all, t);
            c->a_[7] = sp - 4;
        }
        if (bsr) b->fetchLines(c, s, count, cyc, t);
        if (u->stall > t.busSlack) c->unit060_->time_.busFree += u->stall - t.busSlack;
        time = time - u->stall + (u->stall > t.slack ? u->stall - t.slack : 0) + t.data;
        Way now;
        now.next = s.next;
        now.steps = (uint64_t)(k->fetches[1] + s.next->jumped) << 32;
        if (b->follows(s.next, k->after[1])) { // as seekJump()
            Way& w = wayOf(u, 1);
            w.next = now.next;
            w.steps = now.steps;
            w.target = to;
            w.clk = clk;
        }
        steps = all;
        B6_GO(now, 1, time);
    }
    // CACHE: the branch cache is on, and this one can be in it
    template <int OP, bool N, bool CACHE> static void jumps(B6_ARGS) {
        B6_ENTER_LAST;
        if (CACHE && !takenAsExpected(b, u)) B6_TAIL surprised(B6_PASS);
        Late t;
        uint32_t to;
        uint64_t all = steps;
        const uint32_t sp = c->a_[7];
        const Place* p = nullptr;
        const Near* near = nullptr;
        if (OP == RTS) {
            if (!(N ? nearRead<4>(b, sp, all, to) : load<4, false>(c, u, b, sp, cyc, all, t, to))) { // (no line is read, as it can still leave)
                if (N) B6_TAIL jumps<OP, false, CACHE>(B6_PASS);
                B6_LEAVE;
            }
        } else {
            to = addrOf<4>(c, u->ms, u->rs, u->imm, u->xs);
            if (OP == JSR && N) {
                near = nearLine<4>(b, sp - 4);
                if (YAC68K_UNLIKELY(!near)) B6_TAIL jumps<OP, false, CACHE>(B6_PASS);
            } else if (OP == JSR) {
                p = canStore<4>(c, u, b, sp - 4, cyc, t);
                if (!p) B6_LEAVE;
            }
        }
        const Way& w = wayOf(u, 1);
        if (YAC68K_UNLIKELY(w.target != to || !open(b, w)))
            if (!seekJump(c, u, b, to)) B6_TAIL jumpMiss<OP>(B6_PASS);
        steps = all;
        if (OP == RTS) c->a_[7] = sp + 4;
        if (OP == JSR) {
            if (N) {
                toLine<4>(near->line, sp - 4, u->imm2);
                steps += near->steps;
            } else {
                store<4>(c, b, p, sp - 4, u->imm2, cyc, steps, t);
            }
            c->a_[7] = sp - 4;
        }
        if (N || OP == JMP) B6_GO(w, 1, w.clk);
        uint32_t time = w.clk;
        if (u->stall > t.busSlack) c->unit060_->time_.busFree += u->stall - t.busSlack;
        if (t.data) time = time - u->stall + (u->stall > t.slack ? u->stall - t.slack : 0) + t.data;
        B6_GO(w, 1, time);
    }

    // ------------------------------------------------ decoding

    // One instruction for u: its function, or step() for one without
    struct Decoded {
        int words; // 0: the block ends before it
        enum : uint8_t { ON, BRANCH, ALWAYS, JUMP } end;
        uint32_t target;
        int indexed; // the places of the brief or full extension words of its indexed modes (-1: none)
        int indexed2;
        bool ahead; // JMP, JSR: it reads its extension words, and so the one after them
    };
    enum { W_MOVE = 16, W_TO_A, W_ADD_A, W_SUB_A, W_CMP_A };
    static constexpr bool inMemory(int m) { return m != DN && m != AN && m != IMM; }
    template <int S, int M> static Fn pickM(int what) {
        switch (what) {
        case ADD: return &toD<S, M, ADD, inMemory(M)>;
        case SUB: return &toD<S, M, SUB, inMemory(M)>;
        case AND: return &toD<S, M, AND, inMemory(M)>;
        case OR: return &toD<S, M, OR, inMemory(M)>;
        case EOR: return &toD<S, M, EOR, inMemory(M)>;
        case CMP: return &toD<S, M, CMP, inMemory(M)>;
        case W_MOVE: return &moveToD<S, M, inMemory(M)>;
        case W_TO_A: return &toA<S, M, TO_A, inMemory(M)>;
        case W_ADD_A: return &toA<S, M, ADD_A, inMemory(M)>;
        case W_SUB_A: return &toA<S, M, SUB_A, inMemory(M)>;
        default: return &toA<S, M, CMP_A, inMemory(M)>;
        }
    }
    template <int S> static Fn pickS(int m, int what) {
        switch (m) {
        case DN: return pickM<S, DN>(what);
        case AN: return pickM<S, AN>(what);
        case AI: return pickM<S, AI>(what);
        case PI: return pickM<S, PI>(what);
        case PD: return pickM<S, PD>(what);
        case D16: return pickM<S, D16>(what);
        case IX: return pickM<S, IX>(what);
        case ABS: return pickM<S, ABS>(what);
        case IMM: return pickM<S, IMM>(what);
        default: return pickM<S, PCX>(what);
        }
    }
    static Fn pick(int s, int m, int what) { return s == 1 ? pickS<1>(m, what) : s == 2 ? pickS<2>(m, what) : pickS<4>(m, what); }
    template <int S, int M> static Fn pickToM(int n) {
        switch (n) {
        case AI: return &moveToM<S, M, AI, true>;
        case PI: return &moveToM<S, M, PI, true>;
        case PD: return &moveToM<S, M, PD, true>;
        case D16: return &moveToM<S, M, D16, true>;
        case IX: return &moveToM<S, M, IX, true>;
        case PCX: return &moveToM<S, M, PCX, true>;
        default: return &moveToM<S, M, ABS, true>;
        }
    }
    template <int S> static Fn pickMove(int m, int n) {
        return m == DN ? pickToM<S, DN>(n) : m == AN ? pickToM<S, AN>(n) : m == IMM ? pickToM<S, IMM>(n) : &moveMem<S, true>;
    }
    template <int S, bool R> static Fn pickMem(int what) {
        switch (what) {
        case ADD: return &toMem<S, R, ADD, true>;
        case SUB: return &toMem<S, R, SUB, true>;
        case AND: return &toMem<S, R, AND, true>;
        case OR: return &toMem<S, R, OR, true>;
        case EOR: return &toMem<S, R, EOR, true>;
        case CMP: return &toMem<S, false, CMP, true>;
        case NEG: return &toMem<S, false, NEG, true>;
        case NOT: return &toMem<S, false, NOT, true>;
        case TST: return &toMem<S, false, TST, true>;
        default: return &toMem<S, false, CLR, true>;
        }
    }
    static Fn mem(int s, bool reg, int what) {
        if (reg) return s == 1 ? pickMem<1, true>(what) : s == 2 ? pickMem<2, true>(what) : pickMem<4, true>(what);
        return s == 1 ? pickMem<1, false>(what) : s == 2 ? pickMem<2, false>(what) : pickMem<4, false>(what);
    }
    template <int S> static Fn pickUnary(int what) {
        return what == NEG ? &unary<S, NEG> : what == NOT ? &unary<S, NOT> : what == CLR ? &unary<S, CLR> : &unary<S, TST>;
    }
    template <int S, bool R> static Fn pickShift(int type, bool left) {
        if (type == 0) return left ? &shiftD<S, 0, true, R> : &shiftD<S, 0, false, R>;
        if (type == 1) return left ? &shiftD<S, 1, true, R> : &shiftD<S, 1, false, R>;
        return left ? &shiftD<S, 3, true, R> : &shiftD<S, 3, false, R>;
    }
    template <bool R> static Fn pickBit(int op, bool memory) {
        switch (op) {
        case BTST: return memory ? &bitMem<BTST, R, true> : &bitD<BTST, R>;
        case BCHG: return memory ? &bitMem<BCHG, R, true> : &bitD<BCHG, R>;
        case BCLR: return memory ? &bitMem<BCLR, R, true> : &bitD<BCLR, R>;
        default: return memory ? &bitMem<BSET, R, true> : &bitD<BSET, R>;
        }
    }
    template <bool SIGNED> static Fn pickMul(int m) {
        switch (m) {
        case DN: return &mulW<DN, SIGNED, inMemory(DN)>;
        case AI: return &mulW<AI, SIGNED, inMemory(AI)>;
        case PI: return &mulW<PI, SIGNED, inMemory(PI)>;
        case PD: return &mulW<PD, SIGNED, inMemory(PD)>;
        case D16: return &mulW<D16, SIGNED, inMemory(D16)>;
        case IX: return &mulW<IX, SIGNED, inMemory(IX)>;
        case ABS: return &mulW<ABS, SIGNED, inMemory(ABS)>;
        case IMM: return &mulW<IMM, SIGNED, inMemory(IMM)>;
        default: return &mulW<PCX, SIGNED, inMemory(PCX)>;
        }
    }
    static Fn pickMulL(int m) {
        switch (m) {
        case DN: return &mulL<DN, false>;
        case AI: return &mulL<AI, true>;
        case PI: return &mulL<PI, true>;
        case PD: return &mulL<PD, true>;
        case D16: return &mulL<D16, true>;
        case IX: return &mulL<IX, true>;
        case ABS: return &mulL<ABS, true>;
        case IMM: return &mulL<IMM, false>;
        default: return &mulL<PCX, true>;
        }
    }
    static Fn pickDivL(int m) {
        switch (m) {
        case DN: return &divL<DN, false>;
        case AI: return &divL<AI, true>;
        case PI: return &divL<PI, true>;
        case PD: return &divL<PD, true>;
        case D16: return &divL<D16, true>;
        case IX: return &divL<IX, true>;
        case ABS: return &divL<ABS, true>;
        case IMM: return &divL<IMM, false>;
        default: return &divL<PCX, true>;
        }
    }
    template <bool SIGNED> static Fn pickDiv(int m) {
        switch (m) {
        case DN: return &divW<DN, SIGNED, false>;
        case AI: return &divW<AI, SIGNED, true>;
        case PI: return &divW<PI, SIGNED, true>;
        case PD: return &divW<PD, SIGNED, true>;
        case D16: return &divW<D16, SIGNED, true>;
        case IX: return &divW<IX, SIGNED, true>;
        case ABS: return &divW<ABS, SIGNED, true>;
        case IMM: return &divW<IMM, SIGNED, false>;
        default: return &divW<PCX, SIGNED, true>;
        }
    }
    template <int S> static Fn pickRox(bool by, bool left) {
        return by ? (left ? &roxD<S, true, true> : &roxD<S, false, true>) : (left ? &roxD<S, true, false> : &roxD<S, false, false>);
    }
    static Fn pickLea(int m) {
        switch (m) {
        case AI: return &lea<AI>;
        case D16: return &lea<D16>;
        case IX: return &lea<IX>;
        case ABS: return &lea<ABS>;
        default: return &lea<PCX>;
        }
    }
    template <int CACHE> static Fn pickBcc(int cc) {
        static const Fn f[16] = {&bcc<0, CACHE>,  nullptr,         &bcc<2, CACHE>,  &bcc<3, CACHE>,
                                 &bcc<4, CACHE>,  &bcc<5, CACHE>,  &bcc<6, CACHE>,  &bcc<7, CACHE>,
                                 &bcc<8, CACHE>,  &bcc<9, CACHE>,  &bcc<10, CACHE>, &bcc<11, CACHE>,
                                 &bcc<12, CACHE>, &bcc<13, CACHE>, &bcc<14, CACHE>, &bcc<15, CACHE>};
        return f[cc];
    }
    // The function of a branch at the end of a block (for the others, decode()). cache: OFF, FORWARD or BACKWARD
    static Fn pickBranch(uint16_t op, int cache) {
        const int cc = (op >> 8) & 15;
        if ((op >> 12) == 6) return cache == OFF ? pickBcc<OFF>(cc) : cache == FORWARD ? pickBcc<FORWARD>(cc) : pickBcc<BACKWARD>(cc);
        if (cache == OFF) return cc == 1 ? &dbcc<true, false> : &dbcc<false, false>;
        return cc == 1 ? &dbcc<true, true> : &dbcc<false, true>;
    }

    // The effective address in mode and reg whose extension words begin at w[n] (n: words from the instruction at pc):
    // the mode here, or -1 for one without a function; n goes past its words. fault: as Uop::fault
    struct Ea {
        int m;
        uint8_t r, x;
        uint32_t k;
        uint8_t fault;
    };
    static Ea eaOf(const uint16_t* w, uint32_t pc, int mode, int reg, int size, int& n, Decoded& d) {
        Ea e = {mode, (uint8_t)reg, 0, 0, 0};
        switch (mode) {
        case 0:
        case 1:
        case 2:
        case 3: return e;
        case 4:
            if (size != 4) e.fault = (uint8_t)(n + 1);
            return e;
        case 5:
            e.k = sext16(w[n++]);
            e.fault = (uint8_t)(n - 1);
            return e;
        default: break;
        }
        if (mode == 6 || reg == 3) {
            const uint32_t base = mode == 6 ? 0 : pc + 2u * (unsigned)n;
            const uint16_t ext = w[n];
            (d.indexed < 0 ? d.indexed : d.indexed2) = n;
            n++;
            e.x = (uint8_t)(ext >> 12 | (ext & 0x0800 ? 16 : 0) | ((ext >> 9) & 3) << 5);
            e.k = base + sext8(ext);
            e.m = mode == 6 ? IX : PCX;
            if (ext & 0x0100) { // the full format
                static const uint8_t more[4] = {0, 0, 1, 2};
                const int bd = more[(ext >> 4) & 3];
                if (ext & 0x80) e.m = PCX;                   // without the base register
                if (ext & 0x40) e.m = mode == 6 && !(ext & 0x80) ? D16 : ABS; // without the index register
                if ((ext & 0x0f) || !(ext & 0x30)) e.m = -1;                 // an indirect one, or not legal
                e.k = (ext & 0x80 ? 0 : base) + (bd == 2 ? (uint32_t)w[n] << 16 | w[n + 1] : bd ? sext16(w[n]) : 0);
                n += bd + more[ext & 3];
            }
            e.fault = (uint8_t)(n - 1);
            return e;
        }
        e.m = ABS;
        e.r = 0;
        switch (reg) {
        case 0: e.k = sext16(w[n++]); break;
        case 1:
            e.k = (uint32_t)w[n] << 16 | w[n + 1];
            n += 2;
            break;
        case 2:
            e.k = pc + 2u * (unsigned)n + sext16(w[n]);
            n++;
            e.fault = (uint8_t)(n - 1);
            break;
        default: // 4, the last one that is valid
            e.m = IMM;
            if (size == 4) e.k = (uint32_t)w[n] << 16 | w[n + 1], n += 2;
            else e.k = size == 1 ? w[n] & 0xff : w[n], n++;
            break;
        }
        return e;
    }
    // Instructions that change the flow, the SR or the caches, stop, or are not there: they end a block before them.
    // Others without a function: their words, for step()
    static int wordsOf(const uint16_t* w, uint32_t pc, Decoded& d) {
        const uint16_t op = w[0];
        const int mode = (op >> 3) & 7, reg = op & 7, sz = (op >> 6) & 3;
        int n = 1, size = 2;
        switch (op >> 12) {
        case 0x0:
            if ((op & 0x3f) == 0x3c || (op & 0x0138) == 0x0108) return 0;
            if (op & 0x0100) {
                size = 1;
            } else if ((op & 0x0f00) == 0x0800) {
                n++;
                size = 1;
            } else if ((op & 0x0f00) == 0x0e00) {
                return 0; // MOVES, CAS.L
            } else {
                if (sz == 3) return 0;
                n += sz == 2 ? 2 : 1;
            }
            break;
        case 0x1:
        case 0x2:
        case 0x3: {
            size = (op >> 12) == 1 ? 1 : (op >> 12) == 2 ? 4 : 2;
            if (mode == 7 && reg > 4) return 0;
            if (mode >= 5) (void)eaOf(w, pc, mode, reg, size, n, d);
            const int to = (op >> 6) & 7, r = (op >> 9) & 7;
            if (to == 7 && r > 1) return 0;
            if (to >= 5) (void)eaOf(w, pc, to, r, size, n, d);
            return n;
        }
        case 0x4:
            if ((op & 0xfb80) == 0x4880 && mode >= 2) { // MOVEM
                n++;
                break;
            }
            if ((op & 0xff80) == 0x4c00) { // MULx.L, DIVx.L
                n++;
                size = 4;
                break;
            }
            if ((op & 0xf1c0) == 0x41c0) break;
            if ((op & 0xf900) == 0x4000 && sz != 3) { // NEGX, CLR, NEG, NOT
                size = 1 << sz;
                break;
            }
            if ((op & 0xff00) == 0x4a00) {
                if (op >= 0x4ac0) return 0;
                size = 1 << sz;
                break;
            }
            if ((op & 0xffc0) == 0x4800 || (op & 0xffc0) == 0x4840) break; // NBCD, PEA
            return 0;
        case 0x5:
            if (sz == 3 && mode == 7) return 0; // TRAPcc
            break;
        case 0x8:
        case 0x9:
        case 0xb:
        case 0xc:
        case 0xd:
            size = sz == 3 ? (op & 0x100 && (op >> 12) != 8 && (op >> 12) != 0xc ? 4 : 2) : 1 << sz;
            if ((op & 0x0100) && sz != 3 && mode <= 1) {
                if ((op >> 12) == 8 && sz != 0) return 2; // PACK, UNPK
                return 1;
            }
            break;
        case 0xe:
            if ((op & 0xf8c0) == 0xe8c0) n++;
            break;
        case 0xf:
            if ((op & 0xffc0) != 0xf200) return 0;
            n++;
            if (!(w[1] & 0x4000) && !(w[1] & 0x8000)) return (w[1] & 0x2000) ? 0 : 2;
            {
                const int f = (w[1] >> 10) & 7;
                if (w[1] & 0x8000 && mode == 7 && reg == 4) return 0;
                size = f == 4 || f == 0 ? (f == 0 ? 4 : 2) : f == 6 ? 1 : f == 1 ? 4 : 0;
                if (mode == 7 && reg == 4 && !size) return 0;
            }
            break;
        default: return 0;
        }
        if (mode == 7 && reg > 4) return 0;
        if (mode >= 5) (void)eaOf(w, pc, mode, reg, size, n, d);
        return n;
    }
    void decode(const uint16_t* w, uint32_t pc, Uop& u, Decoded& d) {
        const uint16_t op = w[0];
        const int mode = (op >> 3) & 7, reg = op & 7, r9 = (op >> 9) & 7, sz = (op >> 6) & 3, line = op >> 12;
        d.words = 0;
        d.end = Decoded::ON;
        d.target = 0;
        d.indexed = d.indexed2 = -1;
        d.ahead = false;
        u.fn = nullptr;
        u.imm = u.imm2 = 0;
        u.rs = u.rd = u.xs = u.xd = u.ms = u.md = u.fault = u.odd = 0;
        int n = 1;
        const bool valid = !(mode == 7 && reg > 4);
        switch (line) {
        case 0x0: {
            const int k = (op >> 9) & 7;
            if (!valid) break;
            if ((op & 0x0100) ? mode != 1 : k == 4) { // BTST, BCHG, BCLR, BSET
                const bool dyn = (op & 0x0100) != 0;
                if (mode == 1 || (mode == 7 && reg > (sz == 0 ? 3 : 1))) break;
                if (dyn) u.rs = (uint8_t)r9;
                else u.imm = w[n++] & 0xff;
                const Ea e = eaOf(w, pc, mode, reg, 1, n, d);
                if (e.m < 0) break;
                u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
                u.fn = dyn ? pickBit<true>(sz, mode != 0) : pickBit<false>(sz, mode != 0);
                break;
            }
            if ((op & 0x0100) || sz == 3 || k == 7 || mode == 1 || (op & 0x3f) == 0x3c) break;
            if (mode == 7 && reg > (k == 6 ? 3 : 1)) break;
            static const uint8_t ops[8] = {OR, AND, SUB, ADD, 0, EOR, CMP, 0};
            const int s = 1 << sz;
            if (s == 4) u.imm = (uint32_t)w[1] << 16 | w[2], n = 3;
            else u.imm = s == 1 ? w[1] & 0xff : w[1], n = 2;
            const Ea e = eaOf(w, pc, mode, reg, s, n, d);
            if (e.m < 0) break;
            u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
            u.fn = mode == 0 ? pick(s, IMM, ops[k]) : mem(s, false, ops[k]);
            break;
        }
        case 0x1:
        case 0x2:
        case 0x3: {
            const int s = line == 1 ? 1 : line == 2 ? 4 : 2, to = (op >> 6) & 7;
            if (!valid || (s == 1 && (mode == 1 || to == 1)) || (to == 7 && r9 > 1)) break;
            const Ea e = eaOf(w, pc, mode, reg, s, n, d);
            const int before = n;
            if (e.m < 0) break;
            u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = e.fault;
            u.rd = (uint8_t)r9;
            if (d.indexed >= 0) u.odd = INDEXED;
            if (to <= 1) {
                u.fn = pick(s, e.m, to ? W_TO_A : W_MOVE);
                break;
            }
            const Ea f = eaOf(w, pc, to, r9, s, n, d);
            if (f.m < 0) break;
            u.rd = f.r, u.xd = f.x, u.imm2 = f.k, u.md = (uint8_t)f.m;
            u.fault = (uint8_t)(to == 2 || to == 3 ? before + 1 : 0);
            if (d.indexed >= 0) u.odd = INDEXED;
            if (to == 4 && s != 4) u.odd |= OPCODE;
            u.fn = s == 1 ? pickMove<1>(e.m, f.m) : s == 2 ? pickMove<2>(e.m, f.m) : pickMove<4>(e.m, f.m);
            break;
        }
        case 0x4: {
            if (op == 0x4e75) {
                u.fn = &jumps<RTS, true, false>;
                u.fault = 1;
                d.end = Decoded::JUMP;
                break;
            }
            if ((op & 0xff80) == 0x4e80 || (op & 0xf1c0) == 0x41c0 || (op & 0xffc0) == 0x4840) { // JSR, JMP, LEA, PEA
                if (mode < 2 || mode == 3 || mode == 4 || (mode == 7 && reg > 3)) {
                    if ((op & 0xfff8) == 0x4840) u.rd = (uint8_t)reg, u.fn = &other<SWAP>;
                    if ((op & 0xfff8) == 0x49c0) u.rd = (uint8_t)reg, u.fn = &other<EXTB>;
                    break;
                }
                const Ea e = eaOf(w, pc, mode, reg, 4, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m;
                if ((op & 0xf1c0) == 0x41c0) {
                    u.rd = (uint8_t)r9;
                    u.fault = e.fault;
                    u.fn = pickLea(e.m);
                } else if ((op & 0xffc0) == 0x4840) {
                    u.fn = &pea<true>;
                } else {
                    d.end = Decoded::JUMP;
                    d.ahead = n > 1;
                    const bool jsr = !(op & 0x40);
                    u.fault = (uint8_t)(jsr || !e.fault ? n : e.fault);
                    u.imm2 = pc + 2u * (unsigned)n;
                    u.fn = !((cfg_ & 1) && fixedJump060(op)) ? (jsr ? &jumps<JSR, true, false> : &jumps<JMP, true, false>)
                           : jsr                            ? &jumps<JSR, true, true>
                                                            : &jumps<JMP, true, true>;
                }
                break;
            }
            if ((op & 0xfb80) == 0x4880 && mode >= 2) { // MOVEM
                const bool load = (op & 0x0400) != 0;
                if (!valid || (mode == 7 && reg > (load ? 3 : 1)) || mode == (load ? 4 : 3) || !w[1]) break;
                const int s = op & 0x40 ? 4 : 2;
                n = 2;
                const Ea e = eaOf(w, pc, mode, reg, s, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = (uint8_t)(n + 1);
                u.rd = (uint8_t)popcount16(w[1]);
                u.imm2 = w[1];
                if (mode == 4)
                    for (int i = u.imm2 = 0; i < 16; i++) u.imm2 |= (uint32_t)((w[1] >> i) & 1) << (15 - i);
                u.fn = load ? (s == 4 ? &movemToR<4, true> : &movemToR<2, true>) : (s == 4 ? &movemToM<4, true> : &movemToM<2, true>);
                break;
            }
            if ((op & 0xfff8) == 0x4e50 || (op & 0xfff8) == 0x4808) { // LINK
                const bool lng = (op & 0xfff8) == 0x4808;
                u.rd = (uint8_t)reg;
                u.imm = lng ? (uint32_t)w[1] << 16 | w[2] : sext16(w[1]);
                n = lng ? 3 : 2;
                u.fn = &link<true>;
                break;
            }
            if ((op & 0xfff8) == 0x4e58) {
                u.rd = (uint8_t)reg;
                u.fault = 2;
                u.fn = &unlk<true>;
                break;
            }
            if ((op & 0xff80) == 0x4c00) { // MULU.L, MULS.L, DIVU.L, DIVS.L
                if (!valid || mode == 1 || (w[1] & 0x0400)) break;
                n = 2;
                const Ea e = eaOf(w, pc, mode, reg, 4, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = e.fault;
                u.rd = (uint8_t)((w[1] >> 12) & 7);
                u.imm2 = (w[1] >> 11) & 1;
                if (op & 0x40) u.imm2 |= (w[1] & 7u) << 1;
                u.fn = op & 0x40 ? pickDivL(e.m) : pickMulL(e.m);
                break;
            }
            if (mode == 0 && (op & 0xff00) == 0x4000 && sz != 3) { // NEGX
                u.rd = (uint8_t)reg;
                u.fn = sz == 0 ? &negx<1> : sz == 1 ? &negx<2> : &negx<4>;
                break;
            }
            if (mode == 0 && (op & 0xffc0) == 0x4880) u.rd = (uint8_t)reg, u.fn = &other<EXT_W>;
            if (mode == 0 && (op & 0xffc0) == 0x48c0) u.rd = (uint8_t)reg, u.fn = &other<EXT_L>;
            const int k = (op >> 8) & 15, what = k == 2 ? CLR : k == 4 ? NEG : k == 6 ? NOT : k == 10 ? TST : -1;
            if (what == TST && mode == 1 && (sz == 1 || sz == 2)) u.rd = (uint8_t)reg, u.fn = sz == 1 ? &tstA<2> : &tstA<4>;
            if (u.fn || what < 0 || sz == 3 || mode == 1 || !valid) break;
            if (mode == 7 && reg > (what == TST ? 3 : 1)) break;
            const int s = 1 << sz;
            const Ea e = eaOf(w, pc, mode, reg, s, n, d);
            if (e.m < 0) break;
            u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
            u.fn = mode ? mem(s, false, what) : s == 1 ? pickUnary<1>(what) : s == 2 ? pickUnary<2>(what) : pickUnary<4>(what);
            break;
        }
        case 0x5: {
            if (sz == 3) {
                if (mode == 1) { // DBcc
                    d.target = pc + 2 + sext16(w[1]);
                    if (d.target & 1) return;
                    d.end = Decoded::BRANCH;
                    n = 2;
                    u.rd = (uint8_t)reg;
                    u.rs = (uint8_t)((op >> 8) & 15);
                    u.fault = 1;
                    u.fn = pickBranch(op, cfg_ & 1 ? FORWARD : OFF);
                } else if (mode == 0) {
                    u.rd = (uint8_t)reg;
                    u.rs = (uint8_t)((op >> 8) & 15);
                    u.fn = &sccD;
                } else if (mode < 7 || reg < 2) {
                    const Ea e = eaOf(w, pc, mode, reg, 1, n, d);
                    if (e.m < 0) break;
                    u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
                    u.rs = (uint8_t)((op >> 8) & 15);
                    u.fn = &sccM;
                }
                break;
            }
            if (mode == 7 && reg > 1) break;
            const int s = 1 << sz;
            if (s == 1 && mode == 1) break;
            const Ea e = eaOf(w, pc, mode, reg, s, n, d);
            if (e.m < 0) break;
            u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
            u.imm = r9 ? (uint32_t)r9 : 8;
            const bool minus = (op & 0x100) != 0;
            u.fn = mode == 1   ? pick(4, IMM, minus ? W_SUB_A : W_ADD_A)
                   : mode == 0 ? pick(s, IMM, minus ? SUB : ADD)
                               : mem(s, false, minus ? SUB : ADD);
            break;
        }
        case 0x6: {
            const int cc = (op >> 8) & 15;
            const bool word = (op & 0xff) == 0, lng = (op & 0xff) == 0xff;
            d.target = pc + 2 + (lng ? (uint32_t)w[1] << 16 | w[2] : word ? sext16(w[1]) : sext8(op));
            if (d.target & 1) return;
            n = lng ? 3 : word ? 2 : 1;
            u.fault = 1;
            if (cc == 1) { // BSR
                d.end = Decoded::JUMP;
                u.fault = FAULT_TARGET;
                u.ms = ABS;
                u.imm = d.target;
                u.imm2 = pc + 2u * (unsigned)n;
                u.fn = cfg_ & 1 ? &jumps<JSR, true, true> : &jumps<JSR, true, false>;
                break;
            }
            d.end = cc == 0 ? Decoded::ALWAYS : Decoded::BRANCH;
            u.xs = !(cfg_ & 1) ? OFF : (int32_t)(d.target - pc) > 0 ? FORWARD : BACKWARD;
            u.fn = pickBranch(op, u.xs);
            break;
        }
        case 0x7:
            if (op & 0x100) return;
            u.rd = (uint8_t)r9;
            u.imm = sext8(op);
            u.fn = pick(4, IMM, W_MOVE);
            break;
        case 0x8:
        case 0x9:
        case 0xb:
        case 0xc:
        case 0xd: {
            if (!valid) break;
            if (sz == 3) {
                const bool lng = (op & 0x100) != 0;
                if ((line == 8 || line == 0xc) && mode == 1) break;
                const int s = line != 8 && line != 0xc && lng ? 4 : 2;
                const Ea e = eaOf(w, pc, mode, reg, s, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = e.fault;
                u.rd = (uint8_t)r9;
                u.fn = line == 0xc   ? (lng ? pickMul<true>(e.m) : pickMul<false>(e.m))
                       : line == 0x8 ? (lng ? pickDiv<true>(e.m) : pickDiv<false>(e.m))
                       : line == 0x9 ? pick(s, e.m, W_SUB_A)
                       : line == 0xb ? pick(s, e.m, W_CMP_A)
                                     : pick(s, e.m, W_ADD_A);
                break;
            }
            const int s = 1 << sz, what = line == 8 ? OR : line == 9 ? SUB : line == 0xb ? CMP : line == 0xc ? AND : ADD;
            if (!(op & 0x100)) {
                if (mode == 1 && (s == 1 || line == 8 || line == 0xc)) break;
                const Ea e = eaOf(w, pc, mode, reg, s, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = e.fault;
                u.rd = (uint8_t)r9;
                u.fn = pick(s, e.m, what);
                break;
            }
            if (mode <= 1) {
                if (line == 0xb && mode == 0) { // EOR Dn,Dn
                    u.rs = (uint8_t)r9;
                    u.rd = (uint8_t)reg;
                    u.fn = pick(s, DN, EOR);
                } else if (mode == 0 && (line == 0x9 || line == 0xd)) { // SUBX, ADDX
                    u.rs = (uint8_t)reg;
                    u.rd = (uint8_t)r9;
                    u.fn = line == 0x9 ? (s == 1 ? &addx<1, true> : s == 2 ? &addx<2, true> : &addx<4, true>)
                                       : (s == 1 ? &addx<1, false> : s == 2 ? &addx<2, false> : &addx<4, false>);
                } else if (line == 0xc && s != 1) {
                    u.rd = (uint8_t)r9;
                    u.rs = (uint8_t)reg;
                    const int k = (op >> 3) & 0x1f;
                    u.fn = k == 8 ? &other<EXG_DD> : k == 9 ? &other<EXG_AA> : k == 0x11 ? &other<EXG_DA> : nullptr;
                }
                break;
            }
            if (mode == 7 && reg > 1) break;
            const Ea e = eaOf(w, pc, mode, reg, s, n, d);
            if (e.m < 0) break;
            u.rs = (uint8_t)r9;
            u.rd = e.r, u.xd = e.x, u.imm2 = e.k, u.md = (uint8_t)e.m, u.fault = e.fault;
            u.fn = mem(s, true, line == 0xb ? EOR : what);
            break;
        }
        case 0xe: {
            const int type = (op >> 3) & 3;
            if (sz == 3) {
                if (!(op & 0x0800) || mode != 0 || (w[1] & 0x0820)) break;
                static const Fn fields[8] = {&fieldD<0>, &fieldD<1>, &fieldD<2>, &fieldD<3>,
                                             &fieldD<4>, &fieldD<5>, &fieldD<6>, &fieldD<7>};
                n = 2;
                u.rd = (uint8_t)reg;
                u.rs = (uint8_t)((w[1] >> 12) & 7);
                u.imm = ((w[1] >> 6) & 31u) | ((32u - w[1]) & 31) << 8;
                u.fn = fields[(op >> 8) & 7];
                break;
            }
            u.rd = (uint8_t)reg;
            const bool by = (op & 0x20) != 0, left = (op & 0x100) != 0;
            u.rs = (uint8_t)(by || r9 ? r9 : 8);
            if (type == 2) {
                u.fn = sz == 0 ? pickRox<1>(by, left) : sz == 1 ? pickRox<2>(by, left) : pickRox<4>(by, left);
                break;
            }
            u.fn = by ? (sz == 0 ? pickShift<1, true>(type, left) : sz == 1 ? pickShift<2, true>(type, left) : pickShift<4, true>(type, left))
                      : (sz == 0 ? pickShift<1, false>(type, left) : sz == 1 ? pickShift<2, false>(type, left) : pickShift<4, false>(type, left));
            break;
        }
        default: break;
        }
        if (u.fn) {
            d.words = n;
            return;
        }
        d.end = Decoded::ON;
        d.indexed = d.indexed2 = -1;
        d.words = wordsOf(w, pc, d);
        u.fault = u.odd = 0;
        u.fn = &other060;
    }

    // ------------------------------------------------ making and finding blocks

    // The blocks with words in lines that have changed are not to be used until current() has seen the words again
    void dropLines(Core* c) {
        Unit6& m = *c->unit060_;
        if (m.codeStales_ <= Unit040::STALE)
            for (int n = 0; n < m.codeStales_; n++) dropLine(m.codeStale_[n]);
        else
            for (int n = 0; n < Unit6::LINES; n++) dropLine(n);
        m.codeStales_ = 0;
    }
    void dropLine(int n) {
        for (uint32_t at = users_[n]; at;) {
            Use& e = *reinterpret_cast<Use*>(reinterpret_cast<char*>(this) + at);
            reinterpret_cast<Block*>(reinterpret_cast<char*>(this) + e.block)->gen = 0;
            e.line = -1;
            at = e.next;
        }
        users_[n] = 0;
    }
    uint32_t offset(const void* p) const {
        return (uint32_t)(static_cast<const char*>(p) - reinterpret_cast<const char*>(this));
    }
    // Whether the words of k are in the instruction cache, and the fetches translated as when it was made
    enum Current { YES, NOT_NOW, NEVER }; // NEVER: the lines are there with other words
    Current current(Core* c, Block& k) { return linked<true>(c, k); }
    // COMPARE: false if the words are known to be the same
    template <bool COMPARE> B6_INLINE Current linked(Core* c, Block& k) {
        if (k.xlat != gen_) {
            if (!translated(c, k)) return NOT_NOW;
            k.xlat = gen_;
        }
        const uint16_t* const code = k.code();
        Use* const uses = k.uses();
        const unsigned lines = k.lines(), before = (k.pc & 12) >> 1; // words of the first line before the block
        for (unsigned j = 0; j < lines; j++) {
            if (uses[j].line >= 0) continue;
            const int l = c->findLine040(1, k.pa + 16 * j);
            if (l < 0) return NOT_NOW;
            const uint32_t* const line = c->unit060_->cacheData_[1][l];
            const unsigned end = 8 * j + 8 < before + k.words ? 8 * j + 8 : before + k.words;
            for (unsigned i = j ? 8 * j : before; COMPARE && i < end; i += 2)
                if (line[(i & 7) >> 1] != longAt(code + (i - before))) return NEVER;
            uses[j].line = l;
            uses[j].next = users_[l];
            users_[l] = offset(&uses[j]);
        }
        k.gen = gen_;
        return YES;
    }
    // Whether the fetches of k go to the same place as when it was made: it can be in two pages
    static bool translated(Core* c, const Block& k) {
        const uint32_t first = k.pc & ~15u, last = first + 16 * (k.lines() - 1);
        uint32_t pa;
        bool atc;
        if (!codeAt(c, first, pa, atc) || pa != k.pa || atc != k.atc) return false;
        return !((first ^ last) & ~4095u) || (codeAt(c, last, pa, atc) && !((pa ^ (k.pa + (last - first))) | (uint32_t)(atc ^ k.atc)));
    }
    static bool more(const Core* c, const Block& k) { return k.cut && c->findLine040(1, k.cutAt) >= 0; }
    static bool codeAt(Core* c, uint32_t la, uint32_t& pa, bool& atc) {
        uint8_t mode;
        uint32_t s;
        if (!where(c, la, c->fcProg(), false, pa, mode, s)) return false;
        atc = s != 0;
        return mode <= Unit040::COPYBACK;
    }
    void forget(Block* k) {
        uint32_t* p = &table_[place(hash(k->pc, k->past, k->cfg))];
        while (at(*p) != k) p = &at(*p)->chain;
        *p = k->chain;
        k->gen = 0; // no link leads to it any more
    }
    Block* at(uint32_t link) { return reinterpret_cast<Block*>(reinterpret_cast<char*>(this) + (size_t)(link & LINK) * UNIT); }
    uint32_t place(uint32_t hash) const { return hash >> 16 & tableMask_; }
    static uint32_t tagOf(uint32_t hash) { return hash << 16 & ~(uint32_t)LINK; }
    static uint32_t hash(uint32_t pc, uint32_t past, uint32_t cfg) {
        return ((pc >> 1) + cfg * 0x101u) * 0x9e3779b1u ^ past * 0x85ebca6bu;
    }
    static uint16_t seenTag(uint32_t pc) { return (uint16_t)((pc >> 13) ^ (pc >> 28) ^ 0x8000); }
    bool seen(uint32_t pc) const { return seen_[(pc >> 1) & (SEEN - 1)] == seenTag(pc); }
    // The block for the instruction at pc after past; nullptr: none (yet)
    YAC68K_NOINLINE Block* find(Core* c, uint32_t pc, uint16_t past) {
        const uint32_t x = hash(pc, past, cfg_);
        Found& f = found_[x >> 7 & (FOUNDS - 1)];
        if (f.pc == pc && f.past == past) { // (often it has only lost a line that is there again)
            Block* const k = f.block;
            if ((k->gen == gen_ || (k->cfg == cfg_ && current(c, *k) == YES)) && !more(c, *k)) return k;
        }
        Block* const k = search(c, pc, past, x);
        if (k) f.pc = pc, f.past = past, f.block = k;
        return k;
    }
    Block* search(Core* c, uint32_t pc, uint16_t past, uint32_t x) {
        Block* best = nullptr; // the longest
        for (uint32_t link = table_[place(x)], next; link; link = next) {
            Block* const k = at(link);
            next = k->chain;
            if (((link & ~(uint32_t)LINK) ^ tagOf(x)) | (k->pc ^ pc) | (uint32_t)(k->past ^ past) | (uint32_t)(k->cfg ^ cfg_)) continue;
            soon(k);
            if (best && best->words >= k->words) continue;
            const Current now = k->gen == gen_ ? YES : current(c, *k);
            if (now == YES) best = k;
            if (now == NEVER) forget(k);
            if (now == NOT_NOW && k->xlat == gen_) { // build() does no better if its first instruction waits for a line
                unsigned j = 0;
                while (k->uses()[j].line >= 0) j++;
                if (j == 0 || reaches(*k, j)) return nullptr;
            }
        }
        if (best) {
            if (!more(c, *best)) return best;
            Block* const k = build(c, pc, past);
            if (k) forget(best); // (k is the same with the way to the next instruction: Block::cut)
            return k;
        }
        // At the first time an instruction goes through execOne(), which also brings it into the cache
        if (!seen(pc)) return seen_[(pc >> 1) & (SEEN - 1)] = seenTag(pc), nullptr;
        return build(c, pc, past);
    }
    // After build(), which uses the functions of the timing
    static void restore(Core* c, const Timing060& time, const Timing020& unit, uint32_t pc, uint32_t instr, bool flow) {
        c->unit060_->time_ = time;
        c->t020_ = unit;
        c->pc_ = pc;
        c->frameInstr_ = instr;
        c->flow_ = flow;
    }
    // first, last: these lines of it may be in memory only, and then it is not to be used before they are read. nullptr if
    // it has none of them
    // (There are places in loops where no block can begin: that is known until a line of the instruction cache changes.
    // If it is not true any more, only time is lost)
    Block* build(Core* c, uint32_t pc, uint16_t past, unsigned first = 1, unsigned last = 0) {
        None& n = none_[(pc >> 1) & (NONES - 1)];
        const uint32_t code = c->unit060_->codeGen_, what = (uint32_t)past << 16 | first << 8 | last;
        if (n.pc == pc && n.gen == gen_) {
            if (n.code == code && (n.what == what || n.op != NO_OP)) return nullptr;
            if (n.op != NO_OP && firstWord(c, pc) == n.op) return n.code = code, nullptr;
        }
        noOp_ = NO_OP;
        Block* const k = make(c, pc, past, first, last);
        if (!k && !full_) {
            n.pc = pc;
            n.what = what;
            n.code = code;
            n.gen = gen_;
            n.op = noOp_;
        }
        return k;
    }
    // The word at pc in the instruction cache, or NO_OP
    static uint32_t firstWord(Core* c, uint32_t pc) {
        uint32_t pa = 0;
        bool atc;
        (void)codeAt(c, pc & ~15u, pa, atc); // (true, as when None::op was noted: the same gen_)
        const int l = c->findLine040(1, pa);
        if (l < 0) return NO_OP;
        return c->unit060_->cacheData_[1][l][(pc >> 2) & 3] >> (pc & 2 ? 0 : 16) & 0xffff;
    }
    YAC68K_NOINLINE Block* make(Core* c, uint32_t pc, uint16_t past, unsigned first, unsigned last) {
        uint32_t pa;
        bool atc;
        if (!codeAt(c, pc & ~15u, pa, atc)) return nullptr;
        // The words that are in the cache, in this page or also in the next one, if that follows it in memory too
        const uint32_t from = pc & ~3u;
        unsigned words = 0;
        unsigned absent = MAXW; // the first line that is not there
        bool page = false, both = false;
        while (words < MAXW) {
            const uint32_t a = from + 2 * words;
            if (((a ^ pc) & ~4095u) && !both) {
                uint32_t next;
                bool same;
                both = codeAt(c, a, next, same) && !((next ^ (pa + (a - (pc & ~15u)))) | (uint32_t)(same ^ atc));
                if (!both) {
                    page = true;
                    break;
                }
            }
            const uint32_t at = pa + (a - (pc & ~15u));
            const int l = c->findLine040(1, at);
            const unsigned j = ((pc & 12) + 2 * words) >> 4;
            uint32_t v, waits;
            if (l >= 0) {
                v = c->unit060_->cacheData_[1][l][(at >> 2) & 3];
            } else {
                const uint8_t* const host = j < first || j > last ? nullptr : lineAt(c, at & ~15u, waits);
                if (!host) break;
                v = hostLong(host + (at & 12));
                if (absent > j) absent = j;
            }
            w_[words++] = (uint16_t)(v >> 16);
            w_[words++] = (uint16_t)v;
        }
        // (that the first instruction needs more is known without decode())
        const unsigned odd = (pc & 2) >> 1;
        if (words < odd + 2) return nullptr;
        const unsigned least = odd + (unsigned)Core::words060(w_[odd], w_[odd + 1]);
        const int line = w_[odd] >> 12;
        if (least > words || (least + 2 > words && (line < 4 || line > 6))) return nullptr;
        for (unsigned i = words; i < MAXW; i++) w_[i] = 0;
        Timing060& m = c->unit060_->time_;
        if (pasts_[past].pairable && !(c->unit060_->pcr_ & 1)) return nullptr; // ESS has just been cleared
        const Timing060 time = m;
        const Timing020 unit = c->t020_;
        const uint32_t oldPc = c->pc_, oldInstr = c->frameInstr_;
        const bool flow = c->flow_;

        const unsigned at0 = pc & 12; // of w_ in the line
        Block k;
        Way times[2] = {}; // clk, unknown and wrong
        uint32_t target = 0;
        k.after[0] = k.after[1] = k.slow[0] = k.slow[1] = 0;
        k.noFall = k.cut = false;
        k.base = (uint8_t)((pc & 2) >> 1);
        k.folds = folds060(w_[k.base]);
        unsigned w = k.base, i = 0, used = 0;
        uint8_t dispatch = NONE;
        uint16_t now = past;
        Decoded d;
        d.end = Decoded::ON;
        for (; ; i++) {
            Uop& u = u_[i];
            u.w = (uint8_t)w;
            u.past = now;
            u.dispatch = dispatch;
            u.clk = u.row = u.stall = u.odd = 0;
            d.end = Decoded::ON;
            used = w + 2;
            // Blocks end with the second line of the cache: then few depend on whether later ones are there
            if (i && at0 + 2 * w >= 32) break; // (there are 2 words more: below, and least)
            const uint32_t at = pc + 2 * (w - k.base);
            Decoded e;
            decode(&w_[w], at, u, e);
            if (!e.words) {
                if (!i) noOp_ = w_[w];
                break;
            }
            const unsigned next = w + (unsigned)e.words;
            // An instruction goes on to the one after it and one word more
            if (next + e.ahead > words || (e.end == Decoded::ON && next + 2 > words)) break;
            k.noFall = e.end == Decoded::BRANCH && next + 2 > words;
            k.cut = k.noFall && !page;
            const Past before = pasts_[now];
            const uint16_t op = w_[w];
            bool second = false;
            unsigned ways = u.odd | (e.indexed >= 0 ? INDEXED : 0); // (OPCODE)
            const int from = e.end == Decoded::ALWAYS ? 1 : 0, to = e.end == Decoded::ON ? 0 : 1;
            for (int way = from; way <= to; way++) {
                c->beginTiming020();
                m.ext = w_[w + 1];
                if ((op & 0xfb80) == 0x4880) c->t020_.n = (uint16_t)popcount16(w_[w + 1]); // MOVEM
                c->t020_.op = op;
                if (e.indexed >= 0) c->noteIndexed060(w_[w + (unsigned)e.indexed]);
                if (e.indexed2 >= 0) c->noteIndexed060(w_[w + (unsigned)e.indexed2]);
                setPast(c, before);
                c->flow_ = e.end == Decoded::JUMP || way;
                c->t020_.var = e.end != Decoded::ON && (int32_t)(e.target - at) <= 0;
                if ((op & 0xffc0) == 0x4c40) c->t020_.var = (w_[w + 1] & 0x0800) != 0; // DIVU.L, DIVS.L
                c->frameInstr_ = 0x1000; // for JMP and JSR: way 1 is forward
                c->pc_ = way ? 0x2000 : 0x1000;
                const Fact060& f = c->factOf060(op);
                Ended060 ended;
                m.predicted = Timing060::NOT_PREDICTED;
                if ((cfg_ & 1) && e.end != Decoded::ON) {
                    if (e.end != Decoded::JUMP) { // not as expected: never 0 clocks
                        times[way].unknown = (uint8_t)c->decide060(f, ended);
                        setPast(c, before);
                        m.predicted = Timing060::INCORRECTLY;
                        times[way].wrong = (uint8_t)c->decide060(f, ended);
                        c->t020_.carry = 0;
                        k.slow[way] = number(pastOf(c));
                        setPast(c, before);
                    }
                    m.predicted = Timing060::CORRECTLY;
                }
                const int all = c->decide060(f, ended);
                second = before.pairable && (f.flags & Fact060::SECOND) && !m.pairable;
                int t = all;
                const bool forced = t == 0 && (c->t020_.carry & 1);
                if (forced) t = 1;
                const bool folded = t == 0 && c->flow_; // as charge060()
                c->t020_.carry = folded;
                u.clk = (uint8_t)t;
                u.row = (uint8_t)(second ? 0 : ended.clocks);
                u.stall = (uint8_t)(all - u.row);
                u.odd = 0;
                if (second) u.odd |= SECOND;
                if (forced) ways |= way ? FORCED << 1 : FORCED;
                if (second && i && (ended.uses & before.prevChanged)) u_[i - 1].odd |= ODD_WAIT;
                now = number(pastOf(c));
                k.after[way] = now;
                times[way].clk = u.clk;
            }
            u.odd = (uint8_t)(u.odd | ways);
            if (!second) dispatch = (uint8_t)i;
            if (full_) return restore(c, time, unit, oldPc, oldInstr, flow), nullptr;
            d = e;
            w = next;
            if (e.end != Decoded::ON) {
                i++;
                target = e.target;
                used = u.w + 2;
                if (used < next + e.ahead) used = next + e.ahead;
                if (e.end == Decoded::BRANCH && !k.noFall) used = next + 2;
                break;
            }
        }
        restore(c, time, unit, oldPc, oldInstr, flow);
        if (!i) return nullptr;
        const bool open = d.end == Decoded::ON;
        if (open) k.after[0] = now;
        if (open) u_[i].fn = &stop;
        k.pc = pc;
        k.pa = pa;
        k.past = past;
        k.cfg = cfg_;
        k.gen = 0;
        k.xlat = gen_;
        k.cutAt = pa + (from - (pc & ~15u)) + 2 * words;
        k.atc = atc;
        k.n = (uint8_t)i;
        k.fall = (uint8_t)w;
        k.words = (uint8_t)((used + 1) & ~1u);
        if (first <= last && absent >= k.lines()) return nullptr;
        const unsigned at = (k.base + 1u) >> 1;
        k.fetches[0] = fetched(((w + 1) >> 1) - at, atc);
        k.fetches[1] = fetched(((u_[i - 1].w + 1u) >> 1) - at, atc);
        if (d.end != Decoded::ON && !d.ahead && w - u_[i - 1].w == 3) k.fetches[1] = fetched(((w - 1) >> 1) - at, atc); // Bcc.L
        if (d.end == Decoded::JUMP && d.ahead) k.fetches[1] = fetched((w >> 1) - at, atc);
        k.jumped = fetched(k.base ? 2 : 1, atc);
        const unsigned uops = i + open;
        k.codeAt = (uint16_t)(sizeof(Block) + uops * sizeof(Uop) + (open ? 1 : 2) * sizeof(Way));
        const size_t size = (k.codeAt + k.words * sizeof(uint16_t) + k.lines() * sizeof(Use) + UNIT - 1) & ~(size_t)(UNIT - 1);
        if ((size_t)(top_ - free_) < size) return full_ = true, nullptr;
        Block* const b = reinterpret_cast<Block*>(free_);
        free_ += size;
        *b = k;
        for (unsigned j = 0; j < uops; j++) {
            b->uops()[j] = u_[j];
            b->uops()[j].at = (uint8_t)j;
        }
        Way ways[2];
        const uint32_t branch = pc + 2 * ((unsigned)u_[i - 1].w - k.base);
        for (int way = 0; way < 2; way++) {
            ways[way].next = &nowhere_;
            ways[way].steps = 0;
            ways[way].clk = times[way].clk;
            ways[way].unknown = times[way].unknown;
            ways[way].wrong = times[way].wrong;
            ways[way].entry = (uint8_t)M68060Unit::branchSet(branch); // (its set)
        }
        ways[0].target = M68060Unit::branchTag(branch, c->sflag_);
        ways[1].target = target;
        if (d.end == Decoded::JUMP) ways[0].unknown = ways[1].clk, ways[1].target = 1; // (no target)
        for (int way = 0; way < 2 - open; way++) wayOf(b->uops() + uops - 1, way) = ways[way];
        for (unsigned j = 0; j < k.words; j++) b->code()[j] = w_[j];
        for (unsigned j = 0; j < k.lines(); j++) {
            b->uses()[j].block = offset(b);
            b->uses()[j].line = -1;
        }
        current(c, *b); // (it is, if all of its lines are there)
        const uint32_t x = hash(pc, past, cfg_);
        uint32_t& t = table_[place(x)];
        b->chain = t;
        t = tagOf(x) | offset(b) / UNIT;
        return b;
    }

    // ------------------------------------------------ run()

    static B6_INLINE bool usable(const Core* c) {
        return !c->attention_ && !c->tflag_ && c->instCache040();
    }
    // What has changed since the last look
    void look(Core* c) {
        const Unit6& m = *c->unit060_;
        const uint32_t cacr = c->cacr_;
        cfg_ = (uint8_t)((cacr & CACR060_EBC ? 1 : 0) | (m.pcr_ & 1) << 1 | (c->sflag_ ? 4 : 0) | (cacr & CACR060_FIC ? 8 : 0));
        const bool atcs = m.atcGen_ != atcGen_;
        if (m.codeGen_ != codeGen_) {
            codeGen_ = m.codeGen_;
            dropLines(c);
        }
        if (atcs || m.atcCode_ != atcCode_) {
            atcGen_ = m.atcGen_;
            atcCode_ = m.atcCode_;
            if (++serial_ == 1u << 24) full_ = true, serial_ = 1; // (the numbers begin again: run() drops the blocks)
        }
        gen_ = serial_ << 8 | cfg_;
        bias_ = (c->sflag_ ? (uint32_t)SUPER : 0) | (c->dataCache040() ? 0 : (uint32_t)UNCACHED);
        nearBias_ = bias_ | (ahead(m.time_.lineFree, c->cycles_) ? (uint32_t)LINE_BUSY : 0);
        esb_ = (cacr & CACR060_ESB) != 0;
        blocked_ = c->lock060_ || (m.buscr_ & BUSCR_L); // (busLocked_: only inside of an instruction)
        const uint32_t data = (cacr & (CACR060_ESB | CACR060_FOC)) | blocked_;
        if (atcs || data != dataCfg_ || m.dataStales_ > Unit040::STALE) {
            dataCfg_ = data;
            c->unit060_->nearStep_ = cacr & CACR060_FOC ? 64 : 128;
            forgetPlaces();
        } else {
            for (int i = 0; i < m.dataStales_; i++) forgetPage(m.dataStale_[i], 0u - c->pageSize040());
        }
        c->unit060_->dataStales_ = 0;
    }
    static void start(Core* c, uint64_t end) {
        Unit6& m = *c->unit060_;
        if (m.blockSize_) {
            Blocks* const b = make(m.blocks_, m.blockSize_);
            b->branches_ = m.branches_;
            m.blocks_ = b;
            m.blockSize_ = 0;
            m.near_ = b->near_;
        }
        run(c, end, static_cast<Blocks*>(m.blocks_));
    }
    // Whether the core has the first words of k (words from before the cache was on differ)
    static bool held(const Core* c, const Block& k) {
        const uint16_t* const code = k.code();
        return !((uint32_t)(code[k.base] ^ c->ird_) | (uint32_t)(code[k.base + 1] ^ c->irc_) | (longAt(code + 2 * k.base) ^ c->holdData_));
    }
    static YAC68K_NOINLINE void run(Core* c, uint64_t end, Blocks* b) {
        bool slow = false;
        bottom(b);
        while (c->cycles_ < end) {
            if (!slow && usable(c)) {
                if (b->full_) b->drop();
                b->look(c);
                if (const Uop* const u = b->rest_) { // on in the same block, if nothing has changed
                    uint64_t steps;
                    b->rest_ = nullptr;
                    if (b->goesOn(c, b->cur_, u, steps)) {
#ifndef B6_ALWAYS_TAIL
                        const uint64_t from = c->cycles_;
#endif
                        u->fn(c, u, c->cycles_, end - c->cycles_ > LONGEST ? c->cycles_ + LONGEST : end, b, steps);
                        slow = b->why_ == SLOW;
#ifndef B6_ALWAYS_TAIL
                        // The frame of this one function is larger than STACK, so it would never do anything
                        slow |= b->why_ == END && b->rest_ == u && c->cycles_ == from;
#endif
                        continue;
                    }
                }
                if (c->holdKey_ == (((c->pc_ + 2) & ~3u) | HOLD_VALID | (uint32_t)c->sflag_)) {
                    const uint16_t past = b->number(pastOf(c));
                    b->hint_.next = nullptr;
                    Block* k = b->full_ ? nullptr : b->find(c, c->pc_, past);
                    uint64_t cyc = c->cycles_;
                    Late t;
                    if (!k) k = b->crossing(c, c->pc_, past, 0, end - cyc > LONGEST ? cyc + LONGEST : end, cyc, t, true);
                    if (k && held(c, *k)) {
                        b->cur_ = k;
                        b->last_ = 0;
                        const Uop* const u = k->uops();
                        const uint64_t left = end - cyc;
                        if (t.slack) b->waits(u, t);
                        u->fn(c, u, cyc, left > LONGEST ? cyc + LONGEST : end, b, 0);
                        slow = b->why_ == SLOW;
                        continue;
                    }
                }
            }
            slow = false;
            b->rest_ = nullptr;
            if (!c->execOne() && !c->runsOn((int64_t)(end - c->cycles_))) return;
        }
    }
};

// (the other models have no Blocks: these would only make them larger)
template <int MODEL, bool IS_060> struct RunBlocks {
    static void run(Core<MODEL>* c, uint64_t end) { c->runUntil(end); }
};
template <int MODEL> struct RunBlocks<MODEL, true> {
    static void run(Core<MODEL>* c, uint64_t end) {
        Core<MODEL>::Blocks::start(c, end);
    }
};
template <int MODEL> void Core<MODEL>::runBlocks(uint64_t end) { RunBlocks<MODEL, MODEL == 6>::run(this, end); }

#undef B6_ARGS
#undef B6_NEXT
#undef B6_NEXT_SLOW
#undef B6_ENTER
#undef B6_ENTER_LAST
#undef B6_LARGE_FRAMES
#undef B6_INLINE
#undef B6_LEAVE_DEEP
#undef B6_LEAVE_SLOW
#undef B6_ALWAYS_TAIL
#undef B6_SLOW
#undef B6_FINISH
#undef B6_PASS
#undef B6_LEAVE
#undef B6_GO
#undef B6_DONE
#undef B6_SOURCE
#undef B6_SOURCE_OF
#undef B6_TAIL

} // namespace detail
} // namespace m68k
