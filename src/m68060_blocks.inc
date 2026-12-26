// The MC68060's blocks: Core<MODEL> with MODEL == 6 (included from m68k_core.inc). Not on the chip; the results are
// the same without them. In use only if the program gave them memory (M68060Unit::setBlockMemory()).
//
// execOne() finds out everything about an instruction each time: what it is, its operands, its registers for the
// pairing and the stalls, its time. A block has this for a run of instructions: one Uop for each, a function and what
// it needs, made once. The functions call each other as the last thing that they do.
//
// What makes the results the same:
// - The instructions of a block are in the instruction cache, in lines that hold the same words as when it was made,
//   and the fetches would be translated without a table search and without a fault. M68060Unit::codeGen_ counts the
//   changes of the cache and the ATCs; a block that was made or checked at another count is checked again (current()).
//   The emulated cache does not follow writes to memory, so these need no care
// - A block starts from one exact state of the pipelines (Past: what the last dispatches leave for the pairing and the
//   stalls). It is made by the functions of src/m68060_timing.inc, with the state that each instruction finds. The
//   same instructions after another past are another block
// - An operand that is in the data cache and in the ATC, and a write that the store buffer takes, are done here. All
//   else (a miss, a fault, the Bus, instructions without a function here) goes through execOne(), from the exact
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
#else
#define YAC68K_LIKELY(x) (x)
#define YAC68K_UNLIKELY(x) (x)
#endif

namespace m68k {
namespace detail {

// The calls from one Uop to the next are the last thing that each function does, so an optimizing compiler makes jumps of
// them. Where it does not, the stack grows, so after CHAIN blocks they return to run().
#define B6_ARGS Core *c, const Uop *u, uint64_t cyc, uint64_t end, Blocks *b
#define B6_NEXT(time) return u[1].fn(c, u + 1, cyc + (uint64_t)(time), end, b)
#define B6_ENTER                                                                                                       \
    if (cyc >= end) return atEnd(c, u, cyc, end, b)
#define B6_SLOW return step(c, u, cyc, end, b)

template <int MODEL> struct Core<MODEL>::Blocks {
    typedef M68060Unit Unit6;
    static constexpr uint64_t AHEAD = M68060Unit::BUS_AHEAD;

    // What the instructions before leave for the pairing, the stalls and the time of the next ones (Timing060, and
    // Timing020::carry). While pairable is 0 the members after it are 0
    struct Past {
        uint16_t changed, quick, loaded, prevChanged, prevQuick, prevLoaded, lastExec, lastAddr;
        uint8_t lastStall, lastMoveL, lastOpL, lastMem, pairable, carry;
        uint8_t used, zero;
        bool same(const Past& o) const {
            return changed == o.changed && quick == o.quick && loaded == o.loaded && lastExec == o.lastExec &&
                   lastAddr == o.lastAddr && prevChanged == o.prevChanged && prevQuick == o.prevQuick &&
                   prevLoaded == o.prevLoaded && lastStall == o.lastStall && lastMoveL == o.lastMoveL &&
                   lastOpL == o.lastOpL && lastMem == o.lastMem && pairable == o.pairable && carry == o.carry;
        }
    };
    struct Uop;
    typedef void (*Fn)(B6_ARGS);
    enum : uint8_t { ODD_WAIT = 1, ODD_DATA = 2 }; // odd: a wait for the bus, or any clock more, changes what follows
    struct Uop {
        Fn fn;
        uint32_t imm, imm2;    // a constant or displacement of the source and of the destination
        uint8_t rs, rd;        // registers of the source and the destination
        uint8_t xs, xd;        // their index registers: bits 3-0 Rn, bit 4 long, bits 6-5 scale
        uint8_t ms, md;        // their modes, where one function has several
        uint8_t clk, row, stall; // its time if it waits for nothing; the time of its row and its stall
        uint8_t odd;
        uint8_t w;             // its first word in Block::words()
        uint8_t dispatch;      // the Uop of the last dispatch before it, NONE: in a block before
        uint8_t fault, opcode; // what it leaves in faultPc_ (words from its start, 0: nothing), 1: the next word in curOp_
        uint16_t past;         // before it
    };
    enum : uint8_t { NONE = 0xff, FAULT_TARGET = 0xff };
    struct Block {
        Block* chain;      // in the same place of table_
        Block* next[2];    // after it: not taken (or the only one), taken
        uint32_t gen;      // gen_ when it was made or checked last
        uint32_t pc, pa;   // its first word; pa: of its line of 16 bytes
        uint32_t target;   // of the branch, or of the last jump
        uint32_t fetches[2], jumped; // what the fetches add to iSteps_: to its end, and those of a jump to it
        uint16_t past, after[2];
        uint8_t cfg, base; // base: words before the first one in its long word
        uint8_t words, fall; // of words(); the place of the instruction after it
        uint8_t n;         // Uops, without the one at its end that leaves it
        uint8_t clk[2];
        bool noFall, cut;  // the words after the branch, or of the next instruction, were not in the cache
        bool waits;        // its last dispatch is not the branch's, but one that may wait
        bool atc;          // the fetches go through the ATC
        Uop* uops() { return reinterpret_cast<Uop*>(this + 1); }
        const Uop* uops() const { return reinterpret_cast<const Uop*>(this + 1); }
        uint16_t* code() { return reinterpret_cast<uint16_t*>(uops() + n + 1); }
        const uint16_t* code() const { return reinterpret_cast<const uint16_t*>(uops() + n + 1); }
    };
    // Where the operands of 16 bytes of logical addresses are, checked once (place()). key: the address, SUPER and
    // UNCACHED in the bits that an aligned operand of 1, 2 or 4 bytes does not have
    enum : uint32_t { SUPER = 8, UNCACHED = 4 };
    enum : uint32_t { CACHE_STEP = 1, ATC_STEP = 0x10000 };
    struct Place {
        uint32_t key;
        uint32_t steps;  // for dSteps_
        uint32_t* line;  // of the data cache, or nullptr
        uint32_t* tag;   // of it, which is still this line if (*tag & mask) == want
        uint32_t want, mask;
        uint8_t* host;   // the memory, for reads that are not cached and writes that are not copyback
        uint32_t lines;  // no line: dataLines_ then, as a new line can be this one
        bool precise;    // a write that the instruction waits for
        uint8_t waits[3]; // wait states of 1, 2 and 4 bytes
    };
    enum { MAXI = 32, MAXW = 80, PLACES = 64, TABLE = 2048, PASTS = 2048, SEEN = 4096, CHAIN = 16 };

    Block* cur_;        // the block that runs
    const Uop* stepped_; // the one after the last instruction that went through execOne()
    const Uop* waited_; // the last one in it that waited for the bus, and its stall then (Timing060::lastStall)
    Block* last_;       // the one before it, or nullptr, and its way out
    uint32_t waitedFor_;
    uint32_t iSteps_, dSteps_; // steps of the counters of the caches (low half) and the ATCs, instructions and data
    uint32_t gen_, bias_;
    uint32_t left_, noTag_;
    uint8_t lastWay_, why_, cfg_;
    bool esb_, full_, blocked_;
    enum : uint8_t { END, SLOW, AGAIN, STOPPED };
    uint32_t serial_, codeGen_, atcGen_, dataCfg_;
    char *arena_, *free_, *top_;
    Place read_[PLACES], write_[PLACES];
    Block* table_[TABLE];
    Past pasts_[PASTS];
    uint32_t pastCount_;
    uint16_t seen_[SEEN];
    // While a block is made
    uint16_t w_[MAXW];
    Uop u_[MAXI + 1];

    static constexpr size_t LEAST = 64 * 1024; // besides this object
    // nullptr: too small
    static Blocks* make(void* memory, size_t size) {
        const uintptr_t at = ((uintptr_t)memory + 63) & ~(uintptr_t)63;
        const size_t lost = (size_t)(at - (uintptr_t)memory);
        if (size < lost + sizeof(Blocks) + LEAST) return nullptr;
        Blocks* b = reinterpret_cast<Blocks*>(at);
        b->arena_ = reinterpret_cast<char*>(at + ((sizeof(Blocks) + 63) & ~(size_t)63));
        b->top_ = static_cast<char*>(memory) + size;
        b->drop();
        return b;
    }
    void drop() {
        free_ = arena_;
        full_ = false;
        cur_ = last_ = nullptr;
        waited_ = stepped_ = nullptr;
        waitedFor_ = iSteps_ = dSteps_ = 0;
        serial_ = 1;
        cfg_ = 0;
        gen_ = 1 << 8;
        bias_ = left_ = 0;
        lastWay_ = why_ = 0;
        esb_ = blocked_ = false;
        noTag_ = 0;
        codeGen_ = atcGen_ = dataCfg_ = 0;
        pastCount_ = 0;
        for (int i = 0; i < TABLE; i++) table_[i] = nullptr;
        for (int i = 0; i < SEEN; i++) seen_[i] = 0;
        for (int i = 0; i < PASTS; i++) pasts_[i].used = 0;
        forgetPlaces();
    }
    void forgetPlaces() {
        for (int i = 0; i < PLACES; i++) {
            read_[i].tag = write_[i].tag = &noTag_; // that is no line
            read_[i].want = write_[i].want = 1;
            read_[i].mask = write_[i].mask = 0;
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
            Past& e = pasts_[x & (PASTS - 1)];
            if (!e.used) {
                if (pastCount_ >= PASTS * 3 / 4) return full_ = true, (uint16_t)0;
                pastCount_++;
                e = p;
                return (uint16_t)(x & (PASTS - 1));
            }
            if (e.same(p)) return (uint16_t)(x & (PASTS - 1));
        }
    }

    // ------------------------------------------------ in and out

    static uint32_t longAt(const uint16_t* w) { return (uint32_t)w[0] << 16 | w[1]; }
    static uint32_t steps(uint32_t longs, bool atc) { return longs * (atc ? CACHE_STEP | ATC_STEP : CACHE_STEP); }
    // The state of the CPU before the instruction of u, as execOne() would have left it
    static void put(Core* c, const Uop* u, uint64_t cyc, Blocks* b) {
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
        const uint32_t i = b->iSteps_ + steps(l - ((k.base + 1u) >> 1), k.atc), d = b->dSteps_;
        m.cacheCounter_[1] = (uint8_t)(m.cacheCounter_[1] + i);
        m.atcCounter_[1] = (uint8_t)((m.atcCounter_[1] + (i >> 16)) & 3);
        m.cacheCounter_[0] = (uint8_t)(m.cacheCounter_[0] + d);
        m.atcCounter_[0] = (uint8_t)((m.atcCounter_[0] + (d >> 16)) & 3);
        b->iSteps_ = b->dSteps_ = 0;
        setPast(c, b->pasts_[u->past]);
        const Uop* const first = k.uops();
        if (b->waited_ && u->dispatch != NONE && b->waited_ == first + u->dispatch)
            m.time_.lastStall = (uint8_t)(b->waitedFor_ < 255 ? b->waitedFor_ : 255);
        // what the last instruction leaves that a saved state has
        if (u == b->stepped_) { // execOne() has just left it
        } else if (u != first) {
            const Uop& e = u[-1];
            c->curOp_ = code[e.opcode ? w : e.w];
            c->noTrace_ = c->flow_ = false;
            c->faultPcSet_ = e.fault != 0;
            if (e.fault) c->faultPc_ = k.pc + 2 * ((unsigned)e.w - k.base + e.fault);
        } else if (const Block* const p = b->last_) {
            const Uop& e = p->uops()[p->n - 1];
            c->curOp_ = p->code()[e.w];
            c->noTrace_ = false;
            c->faultPcSet_ = c->flow_ = b->lastWay_ != 0;
            if (b->lastWay_)
                c->faultPc_ = e.fault == FAULT_TARGET ? k.pc : p->pc + 2 * ((unsigned)e.w - p->base + e.fault);
        }
    }
#ifdef B6_DEBUG
    static void dump(Core* c, const char* what) {
        const Unit6& m = *c->unit060_;
        const Timing060& t = m.time_;
        fprintf(stderr, "@%llu:%x I%d D%d i%d d%d f%x cur%x hold%x busy%lld line%lld past %x %x %x %d %d %x %x %x %x %x %d %d %d %d ccr %d%d%d%d%d regs", (unsigned long long)c->cycles_, c->pc_,
                m.cacheCounter_[1], m.cacheCounter_[0], m.atcCounter_[1], m.atcCounter_[0], c->faultPcSet_ ? c->faultPc_ : 0xffffffff, c->curOp_, c->holdKey_,
                (long long)ahead(t.busFree, c->cycles_), (long long)ahead(t.lineFree, c->cycles_), t.changed, t.quick, t.loaded, t.pairable, c->t020_.carry & 1,
                t.pairable ? t.prevChanged : 0, t.pairable ? t.prevQuick : 0, t.pairable ? t.prevLoaded : 0, t.pairable ? t.lastExec : 0, t.pairable ? t.lastAddr : 0,
                t.pairable ? t.lastStall : 0, t.pairable ? t.lastMoveL : 0, t.pairable ? t.lastOpL : 0, t.pairable ? t.lastMem : 0,
                (int)c->flagX_, (int)c->flagN_, (int)c->flagZ_, (int)c->flagV_, (int)c->flagC_);
        for (int i = 0; i < 8; i++) fprintf(stderr, " %x", c->d_[i]);
        for (int i = 0; i < 8; i++) fprintf(stderr, " %x", c->a_[i]);
        fprintf(stderr, " op %04x %s\n", c->ird_, what);
    }
#endif
    static YAC68K_NOINLINE void leave(Core* c, const Uop* u, uint64_t cyc, Blocks* b, uint8_t why) {
        put(c, u, cyc, b);
#ifdef B6_DEBUG
        if (why != END) dump(c, "leave");
#endif
        b->why_ = why;
    }
    static void atEnd(B6_ARGS) {
        (void)end;
        leave(c, u, cyc, b, END);
    }
    // The instruction of u by execOne(). If all is then as the block expects, it goes on
    static YAC68K_NOINLINE void step(B6_ARGS) {
        put(c, u, cyc, b);
#ifdef B6_DEBUG
        dump(c, "step");
#endif
        Block* const k = b->cur_;
        const uint32_t gen = b->gen_;
        if (!c->execOne()) {
            b->why_ = STOPPED;
            return;
        }
        b->why_ = AGAIN;
        const Uop* const n = u + 1;
        if (!usable(c) || c->pc_ != k->pc + 2 * ((unsigned)n->w - k->base)) return;
        b->look(c);
        const uint16_t* const code = k->code();
        const unsigned l = (n->w + 1u) >> 1;
        if (b->gen_ != gen || c->ird_ != code[n->w] || c->irc_ != code[n->w + 1] ||
            c->holdKey_ != (((k->pc & ~3u) + 4 * l) | HOLD_VALID | (uint32_t)c->sflag_) ||
            c->holdData_ != longAt(code + 2 * l))
            return;
        if (!pastOf(c).same(b->pasts_[n->past])) return;
        b->waited_ = nullptr;
        b->stepped_ = n;
        b->iSteps_ = 0u - steps(l - ((k->base + 1u) >> 1), k->atc); // put() counts them from the start of the block
        return n->fn(c, n, c->cycles_, end, b);
    }
    static void other060(B6_ARGS) { // an instruction without a function here
        B6_ENTER;
        B6_SLOW;
    }
    // The Uop at the end of a block without a branch
    static void stop(B6_ARGS) {
        B6_ENTER;
        if (b->cur_->cut) b->forget(b->cur_);
        leave(c, u, cyc, b, SLOW);
    }

    // ------------------------------------------------ operands

    // The clocks of an instruction besides its row: as t020_.data, slack and busSlack of Timing060
    struct Late {
        uint32_t data = 0, slack = 0, busSlack = NO_LIMIT, passed = 0;
        enum : uint32_t { NO_LIMIT = 0xffff };
    };
    // Whether end lies ahead of now, and by how much (waitUntil060())
    static YAC68K_ALWAYS_INLINE uint64_t ahead(uint64_t end, uint64_t now) {
        const uint64_t left = end - now;
        return left <= AHEAD ? left : 0;
    }
    static YAC68K_ALWAYS_INLINE void waitFor(Late& t, uint64_t left) {
        t.data += (uint32_t)left;
        t.slack += (uint32_t)left;
        if (t.slack > t.busSlack) t.slack = t.busSlack;
    }
    template <int S> static YAC68K_ALWAYS_INLINE uint32_t keyOf(uint32_t a, const Blocks* b) {
        return ((a & ~15u) | (a & (uint32_t)(S - 1))) + b->bias_;
    }
    // Reads. False: not here, and nothing has changed
    template <int S>
    static YAC68K_ALWAYS_INLINE bool load(Core* c, Blocks* b, uint32_t a, uint64_t cyc, Late& t, uint32_t& v) {
        const Place* p = &b->read_[(a >> 4) & (PLACES - 1)];
        const Unit6& m = *c->unit060_;
        const uint32_t key = keyOf<S>(a, b);
        if (YAC68K_UNLIKELY(p->key != key || (*p->tag & p->mask) != p->want)) {
            if ((a & (S - 1)) || !b->place(c, a, false)) return false;
        }
        if (YAC68K_UNLIKELY(ahead(m.time_.lineFree, cyc))) return false; // (its value when the instruction began)
        if (YAC68K_UNLIKELY(!p->line)) { // not cached: it waits for the bus, and 2 + w
            if (p->lines != m.dataLines_ && !b->place(c, a, false)) return false;
            const uint8_t* h = p->host + (a & 15);
            waitFor(t, ahead(m.time_.busFree, cyc + t.passed + t.data));
            t.data += 4u + p->waits[S >> 1];
            b->dSteps_ += p->steps;
            v = S == 1 ? h[0] : S == 2 ? (uint32_t)h[0] << 8 | h[1] : (uint32_t)h[0] << 24 | (uint32_t)h[1] << 16 | (uint32_t)h[2] << 8 | h[3];
            return true;
        }
        b->dSteps_ += p->steps;
        const uint32_t l = p->line[(a >> 2) & 3];
        v = S == 4 ? l : S == 2 ? (l >> (~a & 2) * 8) & 0xffff : (l >> (~a & 3) * 8) & 0xff;
        return true;
    }
    // Whether store() can do the write; then nothing can go wrong any more
    template <int S>
    static YAC68K_ALWAYS_INLINE const Place* canStore(Core* c, Blocks* b, uint32_t a, uint64_t cyc) {
        const Place* p = &b->write_[(a >> 4) & (PLACES - 1)];
        const Unit6& m = *c->unit060_;
        if (YAC68K_UNLIKELY(p->key != keyOf<S>(a, b) || (*p->tag & p->mask) != p->want ||
                            (!p->line && p->lines != m.dataLines_))) {
            if ((a & (S - 1)) || !b->place(c, a, true)) return nullptr;
        }
        if (YAC68K_UNLIKELY(ahead(m.time_.lineFree, cyc))) return nullptr;
        return p;
    }
    template <int S>
    static YAC68K_ALWAYS_INLINE void store(Core* c, Blocks* b, const Place* p, uint32_t a, uint32_t v, uint64_t cyc, Late& t) {
        Unit6& m = *c->unit060_;
        b->dSteps_ += p->steps;
        if (uint8_t* h = p->host) {
            h += a & 15;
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
            const uint32_t w = p->waits[S >> 1];
            uint64_t now = cyc + t.passed + t.data;
            uint64_t left = ahead(m.time_.busFree, now);
            if (YAC68K_UNLIKELY(p->precise)) { // busWait060(), and 3 + w
                waitFor(t, left);
                t.data += 5 + w;
            } else { // bufferWait060(), busBeside060()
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
        }
        if (uint32_t* l = p->line) {
            l += (a >> 2) & 3;
            if (S == 4) {
                *l = v;
            } else {
                const uint32_t sh = S == 2 ? (~a & 2) * 8 : (~a & 3) * 8, k = Mask<S>::v << sh;
                *l = (*l & ~k) | ((v << sh) & k);
            }
            if (!p->host) *p->tag |= M68040Unit::LINE_DIRTY;
        }
    }
    // The time of an instruction with operands. True: other than expected, and the next one has another past
    static YAC68K_ALWAYS_INLINE bool finish(Core* c, const Uop* u, Blocks* b, const Late& t, uint32_t& time) {
        time = u->clk;
        if (u->stall > t.busSlack) c->unit060_->time_.busFree += u->stall - t.busSlack;
        if (YAC68K_LIKELY(!t.data)) return false;
        time = u->row + (u->stall > t.slack ? u->stall - t.slack : 0) + t.data;
        if (t.slack) {
            b->waited_ = u;
            b->waitedFor_ = u->stall > t.slack ? u->stall : t.slack;
            if (u->odd) return true;
        }
        return (u->odd & ODD_DATA) != 0;
    }
    static YAC68K_NOINLINE void again(B6_ARGS) { // cyc: after it
        (void)end;
        // the next instruction finds what this one left, but no zero clocks
        put(c, u + 1, cyc, b);
        c->t020_.carry = 0;
#ifdef B6_DEBUG
        dump(c, "again");
#endif
        b->why_ = AGAIN;
    }
#define B6_FINISH(t)                                                                                                   \
    do {                                                                                                               \
        uint32_t time;                                                                                                 \
        if (YAC68K_UNLIKELY(finish(c, u, b, t, time))) return again(c, u, cyc + time, end, b);                         \
        B6_NEXT(time);                                                                                                 \
    } while (0)

    // Finds out where the 16 bytes of a are, for reads or for writes. False: the instruction goes the slow way
    YAC68K_NOINLINE bool place(Core* c, uint32_t a, bool write) {
        Unit6& m = *c->unit060_;
        Place& p = (write ? write_ : read_)[(a >> 4) & (PLACES - 1)];
        p.tag = &noTag_;
        p.want = 1;
        p.mask = 0;
        if (blocked_) return false;
        const bool cached = !(bias_ & UNCACHED);
        const int fc = c->fcData();
        uint32_t pa, steps;
        uint8_t mode;
        if (!where(c, a & ~15u, fc, write, pa, mode, steps)) return false;
        CycleClass k;
        uint8_t* const page = c->cyclePage(pa, fc, write, k);
        for (int i = 0; i < 3; i++) p.waits[i] = k.waits ? k.waits[(write ? 3 : 0) + i] : 0;
        p.host = page ? page + (pa & 0xffff) : nullptr;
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
                else if (!p.host) return false;
            } else if (!write || mode == Unit040::COPYBACK) {
                return false; // a miss
            } else if (!p.host) {
                return false;
            }
        } else {
            if (!p.host || (cached && c->findLine040(0, pa) >= 0)) return false;
        }
        if (write && p.host) p.precise = !esb_ || mode == Unit040::NONCACHABLE;
        p.lines = m.dataLines_;
        p.steps = steps;
        p.tag = tag;
        p.want = want;
        p.mask = mask;
        p.key = (a & ~15u) + bias_;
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
    static YAC68K_ALWAYS_INLINE uint32_t index(const Core* c, unsigned x) {
        uint32_t v = x & 8 ? c->a_[x & 7] : c->d_[x & 7];
        if (!(x & 16)) v = sext16(v);
        return v << (x >> 5);
    }
    template <int S> static YAC68K_ALWAYS_INLINE uint32_t stepOf(int r) { return S == 1 && r == 7 ? 2 : S; }
    template <int S, int M>
    static YAC68K_ALWAYS_INLINE uint32_t addr(const Core* c, int r, uint32_t k, unsigned x) {
        return M == ABS   ? k
               : M == PCX ? k + index(c, x)
               : M == IX  ? c->a_[r] + k + index(c, x)
               : M == D16 ? c->a_[r] + k
               : M == PD  ? c->a_[r] - stepOf<S>(r)
                          : c->a_[r];
    }
    template <int S, int M> static YAC68K_ALWAYS_INLINE void moved(Core* c, int r, uint32_t a) {
        if (M == PI) c->a_[r] = a + stepOf<S>(r);
        if (M == PD) c->a_[r] = a;
    }
    // The same with the mode at run time, for what is less frequent
    template <int S> static YAC68K_ALWAYS_INLINE uint32_t addrOf(const Core* c, int m, int r, uint32_t k, unsigned x) {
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
    template <int S> static YAC68K_ALWAYS_INLINE void movedOf(Core* c, int m, int r, uint32_t a) {
        if (m == PI) c->a_[r] = a + stepOf<S>(r);
        else if (m == PD) c->a_[r] = a;
    }
    // The source operand
    template <int S, int M>
    static YAC68K_ALWAYS_INLINE bool source(Core* c, const Uop* u, Blocks* b, uint64_t cyc, Late& t, uint32_t& v) {
        if (M == DN) v = c->d_[u->rs];
        else if (M == AN) v = c->a_[u->rs];
        else if (M == IMM) v = u->imm;
        else {
            const uint32_t a = addr<S, M>(c, u->rs, u->imm, u->xs);
            if (!load<S>(c, b, a, cyc, t, v)) return false;
            moved<S, M>(c, u->rs, a);
        }
        return true;
    }

    // ------------------------------------------------ the instructions

    template <int S, int M> static void moveToD(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        if (!source<S, M>(c, u, b, cyc, t, v)) B6_SLOW;
        c->template setD<S>(u->rd, v);
        c->template logic<S>(v);
        B6_FINISH(t);
    }
    enum { TO_A, ADD_A, SUB_A, CMP_A };
    template <int S, int M, int OP> static void toA(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        // the destination after the source has changed its register (ADDA.L (A0)+,A0)
        if (!source<S, M>(c, u, b, cyc, t, v)) B6_SLOW;
        if (S == 2) v = sext16(v);
        uint32_t& a = c->a_[u->rd];
        if (OP == TO_A) a = v;
        if (OP == ADD_A) a += v;
        if (OP == SUB_A) a -= v;
        if (OP == CMP_A) c->template cmp<4>(v, a);
        B6_FINISH(t);
    }
    template <int M> static void lea(B6_ARGS) {
        B6_ENTER;
        c->a_[u->rd] = addr<4, M>(c, u->rs, u->imm, u->xs);
        B6_NEXT(u->clk);
    }
    template <int S, int M, int N> static void moveToM(B6_ARGS) { // from a register or a constant
        B6_ENTER;
        Late t;
        const uint32_t v = M == DN ? c->d_[u->rs] : M == AN ? c->a_[u->rs] : u->imm;
        const uint32_t a = addr<S, N>(c, u->rd, u->imm2, u->xd);
        const Place* const p = canStore<S>(c, b, a, cyc);
        if (!p) B6_SLOW;
        store<S>(c, b, p, a, v, cyc, t);
        moved<S, N>(c, u->rd, a);
        c->template logic<S>(v);
        B6_FINISH(t);
    }
    template <int S> static void moveMem(B6_ARGS) { // from memory to memory
        B6_ENTER;
        Late t;
        uint32_t v;
        const uint32_t from = addrOf<S>(c, u->ms, u->rs, u->imm, u->xs), old = c->a_[u->rs];
        movedOf<S>(c, u->ms, u->rs, from);
        const uint32_t a = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
        const Place* const p = canStore<S>(c, b, a, cyc);
        if (!p || !load<S>(c, b, from, cyc, t, v)) {
            c->a_[u->rs] = old;
            B6_SLOW;
        }
        t.passed = 1;
        store<S>(c, b, p, a, v, cyc, t);
        movedOf<S>(c, u->md, u->rd, a);
        c->template logic<S>(v);
        B6_FINISH(t);
    }
    enum { ADD, SUB, AND, OR, EOR, CMP, NEG, NOT, TST, CLR };
    template <int S, int OP> static YAC68K_ALWAYS_INLINE uint32_t alu(Core* c, uint32_t s, uint32_t d) {
        switch (OP) {
        case ADD: return c->template add<S>(s, d, 0, false);
        case SUB: return c->template sub<S>(s, d, 0, false);
        case AND: return c->template logic<S>(d & s);
        case OR: return c->template logic<S>(d | s);
        case EOR: return c->template logic<S>(d ^ s);
        case NEG: return c->template sub<S>(d, 0, 0, false);
        case NOT: return c->template logic<S>(~d);
        case CLR: return c->template logic<S>(0);
        default: return 0;
        }
    }
    template <int S, int M, int OP> static void toD(B6_ARGS) { // <ea>,Dn
        B6_ENTER;
        Late t;
        uint32_t v;
        if (!source<S, M>(c, u, b, cyc, t, v)) B6_SLOW;
        const uint32_t d = c->d_[u->rd];
        if (OP == CMP) c->template cmp<S>(v, d);
        else c->template setD<S>(u->rd, alu<S, OP>(c, v, d));
        B6_FINISH(t);
    }
    template <int S, bool REG_SOURCE, int OP> static void toMem(B6_ARGS) { // Dn or a constant to memory
        B6_ENTER;
        Late t;
        uint32_t d;
        const uint32_t v = REG_SOURCE ? c->d_[u->rs] : u->imm, a = addrOf<S>(c, u->md, u->rd, u->imm2, u->xd);
        if (OP == CMP || OP == TST) {
            if (!load<S>(c, b, a, cyc, t, d)) B6_SLOW;
            if (OP == CMP) c->template cmp<S>(v, d);
            else c->template logic<S>(d);
        } else {
            const Place* const p = canStore<S>(c, b, a, cyc);
            if (!p) B6_SLOW;
            if (OP == CLR) {
                d = 0;
            } else {
                if (!load<S>(c, b, a, cyc, t, d)) B6_SLOW;
                t.passed = 1;
            }
            store<S>(c, b, p, a, alu<S, OP>(c, v, d), cyc, t);
        }
        movedOf<S>(c, u->md, u->rd, a);
        B6_FINISH(t);
    }
    template <int S, int OP> static void unary(B6_ARGS) { // Dn
        B6_ENTER;
        const uint32_t d = c->d_[u->rd];
        if (OP == TST) c->template logic<S>(d);
        else c->template setD<S>(u->rd, alu<S, OP>(c, 0, d));
        B6_NEXT(u->clk);
    }
    enum { SWAP, EXT_W, EXT_L, EXTB, TST_A, EXG_DD, EXG_AA, EXG_DA, NOTHING };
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
        case EXG_DA: {
            uint32_t &x = OP == EXG_AA ? c->a_[u->rd] : d, &y = OP == EXG_DD ? c->d_[u->rs] : c->a_[u->rs];
            const uint32_t v = x;
            x = y;
            y = v;
            break;
        }
        default: break;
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
                    const uint32_t top = n >= bits ? Mask<S>::v : Mask<S>::v & ~(Mask<S>::v >> (n + 1));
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
    static YAC68K_ALWAYS_INLINE uint32_t bitOf(int op, uint32_t v, uint32_t bit) {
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
    template <int OP, bool BY_REG> static void bitMem(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        const uint32_t bit = 1u << ((BY_REG ? c->d_[u->rs] : u->imm) & 7);
        const uint32_t a = addrOf<1>(c, u->md, u->rd, u->imm2, u->xd);
        const Place* const p = OP == BTST ? nullptr : canStore<1>(c, b, a, cyc);
        if ((OP != BTST && !p) || !load<1>(c, b, a, cyc, t, v)) B6_SLOW;
        c->flagZ_ = !(v & bit);
        if (OP != BTST) {
            t.passed = 1;
            store<1>(c, b, p, a, bitOf(OP, v, bit), cyc, t);
        }
        movedOf<1>(c, u->md, u->rd, a);
        B6_FINISH(t);
    }
    template <int M, bool SIGNED> static void mulW(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t v;
        if (!source<2, M>(c, u, b, cyc, t, v)) B6_SLOW;
        uint32_t& d = c->d_[u->rd];
        d = c->template logic<4>(SIGNED ? (uint32_t)((int32_t)(int16_t)d * (int32_t)(int16_t)v) : (d & 0xffff) * (v & 0xffff));
        B6_FINISH(t);
    }
    static void sccD(B6_ARGS) {
        B6_ENTER;
        c->template setD<1>(u->rd, c->cond(u->rs) ? 0xff : 0);
        B6_NEXT(u->clk);
    }
    static void pea(B6_ARGS) {
        B6_ENTER;
        Late t;
        const uint32_t v = addrOf<4>(c, u->ms, u->rs, u->imm, u->xs), a = c->a_[7] - 4;
        const Place* const p = canStore<4>(c, b, a, cyc);
        if (!p) B6_SLOW;
        store<4>(c, b, p, a, v, cyc, t);
        c->a_[7] = a;
        B6_FINISH(t);
    }

    // ------------------------------------------------ the end of a block

    // The block n after this one. way: 1 a jump to it, 0 the next instruction
    static YAC68K_ALWAYS_INLINE void go(Core* c, Block* n, int way, uint64_t cyc, uint64_t end, Blocks* b) {
        Block* const k = b->cur_;
        b->iSteps_ += k->fetches[way] + (way ? n->jumped : 0);
        b->last_ = k;
        b->lastWay_ = (uint8_t)way;
        b->cur_ = n;
        b->waited_ = b->stepped_ = nullptr;
        const Uop* const u = n->uops();
        if (YAC68K_UNLIKELY(--b->left_ == 0)) return leave(c, u, cyc, b, AGAIN);
        return u->fn(c, u, cyc, end, b);
    }
    static YAC68K_NOINLINE Block* link(Core* c, Blocks* b, int way) {
        Block* const k = b->cur_;
        if (!way && k->noFall) return b->forget(k), nullptr;
        Block* const n = b->find(c, way ? k->target : k->pc + 2u * ((unsigned)k->fall - k->base), k->after[way]);
        if (n) k->next[way] = n;
        return n;
    }
    static YAC68K_ALWAYS_INLINE Block* following(Core* c, Blocks* b, int way) {
        Block* const n = b->cur_->next[way];
        if (YAC68K_LIKELY(n && n->gen == b->gen_)) return n;
        return link(c, b, way);
    }
    static YAC68K_ALWAYS_INLINE void branch(B6_ARGS, int way) { // nothing has changed yet
        Block* const k = b->cur_;
        Block* const n = following(c, b, way);
        if (YAC68K_UNLIKELY(!n || (k->waits && b->waited_))) return leave(c, u, cyc, b, SLOW);
        return go(c, n, way, cyc + k->clk[way], end, b);
    }
    template <int CC> static void bcc(B6_ARGS) {
        B6_ENTER;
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
        if (yes) return branch(c, u, cyc, end, b, 1);
        return branch(c, u, cyc, end, b, 0);
    }
    static void dbra(B6_ARGS) {
        B6_ENTER;
        const uint32_t d = c->d_[u->rd];
        const int way = (d & 0xffff) != 0;
        if (YAC68K_UNLIKELY(!following(c, b, way) || (b->cur_->waits && b->waited_))) return leave(c, u, cyc, b, SLOW);
        c->d_[u->rd] = (d & 0xffff0000u) | ((d - 1) & 0xffff);
        return go(c, b->cur_->next[way], way, cyc + b->cur_->clk[way], end, b);
    }
    static void dbcc(B6_ARGS) {
        B6_ENTER;
        const uint32_t d = c->d_[u->rd];
        const bool count = !c->cond(u->rs);
        const int way = count && (d & 0xffff) != 0;
        if (YAC68K_UNLIKELY(!following(c, b, way) || (b->cur_->waits && b->waited_))) return leave(c, u, cyc, b, SLOW);
        if (count) c->d_[u->rd] = (d & 0xffff0000u) | ((d - 1) & 0xffff);
        return go(c, b->cur_->next[way], way, cyc + b->cur_->clk[way], end, b);
    }
    // The block at an address that is known only now
    static YAC68K_ALWAYS_INLINE Block* jumpTo(Core* c, Blocks* b, uint32_t to) {
        Block* const k = b->cur_;
        if (YAC68K_LIKELY(k->target == to)) return following(c, b, 1);
        if (to & 1) return nullptr;
        k->target = to;
        k->next[1] = nullptr;
        return link(c, b, 1);
    }
    // JMP, JSR, BSR and RTS. The time of a jump depends on its direction (clk[1] forward, clk[0] backward); it cannot
    // wait and be the last dispatch of an instruction beside it, as these go to the primary pipeline alone
    enum { JMP, JSR, RTS };
    template <int OP> static void jumps(B6_ARGS) {
        B6_ENTER;
        Late t;
        uint32_t to, sp = c->a_[7];
        const Place* p = nullptr;
        if (OP == RTS) {
            if (!load<4>(c, b, sp, cyc, t, to)) return leave(c, u, cyc, b, SLOW);
        } else {
            to = addrOf<4>(c, u->ms, u->rs, u->imm, u->xs);
            if (OP == JSR && !(p = canStore<4>(c, b, sp - 4, cyc))) return leave(c, u, cyc, b, SLOW);
        }
        Block* const k = b->cur_;
        Block* const n = jumpTo(c, b, to);
        if (!n) {
            if (OP == RTS) b->dSteps_ -= b->read_[(sp >> 4) & (PLACES - 1)].steps; // it is read again
            return leave(c, u, cyc, b, SLOW);
        }
        if (OP == RTS) c->a_[7] = sp + 4;
        if (OP == JSR) {
            store<4>(c, b, p, sp - 4, u->imm2, cyc, t);
            c->a_[7] = sp - 4;
        }
        const int way = (int32_t)(to - (k->pc + 2 * ((unsigned)u->w - k->base))) > 0;
        uint32_t time = k->clk[way];
        if (u->stall > t.busSlack) c->unit060_->time_.busFree += u->stall - t.busSlack;
        if (YAC68K_UNLIKELY(t.data)) {
            time = time - u->stall + (u->stall > t.slack ? u->stall - t.slack : 0) + t.data;
        }
        return go(c, n, 1, cyc + time, end, b);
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
    template <int S, int M> static Fn pickM(int what) {
        switch (what) {
        case ADD: return &toD<S, M, ADD>;
        case SUB: return &toD<S, M, SUB>;
        case AND: return &toD<S, M, AND>;
        case OR: return &toD<S, M, OR>;
        case EOR: return &toD<S, M, EOR>;
        case CMP: return &toD<S, M, CMP>;
        case W_MOVE: return &moveToD<S, M>;
        case W_TO_A: return &toA<S, M, TO_A>;
        case W_ADD_A: return &toA<S, M, ADD_A>;
        case W_SUB_A: return &toA<S, M, SUB_A>;
        default: return &toA<S, M, CMP_A>;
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
        case AI: return &moveToM<S, M, AI>;
        case PI: return &moveToM<S, M, PI>;
        case PD: return &moveToM<S, M, PD>;
        case D16: return &moveToM<S, M, D16>;
        case IX: return &moveToM<S, M, IX>;
        default: return &moveToM<S, M, ABS>;
        }
    }
    template <int S> static Fn pickMove(int m, int n) {
        return m == DN ? pickToM<S, DN>(n) : m == AN ? pickToM<S, AN>(n) : m == IMM ? pickToM<S, IMM>(n) : &moveMem<S>;
    }
    template <int S, bool R> static Fn pickMem(int what) {
        switch (what) {
        case ADD: return &toMem<S, R, ADD>;
        case SUB: return &toMem<S, R, SUB>;
        case AND: return &toMem<S, R, AND>;
        case OR: return &toMem<S, R, OR>;
        case EOR: return &toMem<S, R, EOR>;
        case CMP: return &toMem<S, false, CMP>;
        case NEG: return &toMem<S, false, NEG>;
        case NOT: return &toMem<S, false, NOT>;
        case TST: return &toMem<S, false, TST>;
        default: return &toMem<S, false, CLR>;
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
        case BTST: return memory ? &bitMem<BTST, R> : &bitD<BTST, R>;
        case BCHG: return memory ? &bitMem<BCHG, R> : &bitD<BCHG, R>;
        case BCLR: return memory ? &bitMem<BCLR, R> : &bitD<BCLR, R>;
        default: return memory ? &bitMem<BSET, R> : &bitD<BSET, R>;
        }
    }
    template <bool SIGNED> static Fn pickMul(int m) {
        switch (m) {
        case DN: return &mulW<DN, SIGNED>;
        case AI: return &mulW<AI, SIGNED>;
        case PI: return &mulW<PI, SIGNED>;
        case PD: return &mulW<PD, SIGNED>;
        case D16: return &mulW<D16, SIGNED>;
        case IX: return &mulW<IX, SIGNED>;
        case ABS: return &mulW<ABS, SIGNED>;
        case IMM: return &mulW<IMM, SIGNED>;
        default: return &mulW<PCX, SIGNED>;
        }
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
    static Fn pickBcc(int cc) {
        static const Fn f[16] = {&bcc<0>, nullptr, &bcc<2>,  &bcc<3>,  &bcc<4>,  &bcc<5>,  &bcc<6>,  &bcc<7>,
                                 &bcc<8>, &bcc<9>, &bcc<10>, &bcc<11>, &bcc<12>, &bcc<13>, &bcc<14>, &bcc<15>};
        return f[cc];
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
                n += more[(ext >> 4) & 3] + more[ext & 3];
                e.m = -1;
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
        case 4:
            e.m = IMM;
            if (size == 4) e.k = (uint32_t)w[n] << 16 | w[n + 1], n += 2;
            else e.k = size == 1 ? w[n] & 0xff : w[n], n++;
            break;
        default: e.m = -1; break;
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
            if ((op & 0xffb8) == 0x4880 || (op & 0xfff8) == 0x49c0 || (op & 0xfff8) == 0x4840) return 1;
            if ((op & 0xff80) == 0x4c00) { // MULx.L, DIVx.L
                n++;
                size = 4;
                break;
            }
            if ((op & 0xfff8) == 0x4e50) return 2;
            if ((op & 0xfff8) == 0x4808) return 3;
            if ((op & 0xfff8) == 0x4e58 || op == 0x4e71) return 1;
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
            if (sz == 3 && (mode == 1 || (mode == 7 && reg > 1))) return 0;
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
            else if (sz != 3) return 1;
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
    static void decode(const uint16_t* w, uint32_t pc, Uop& u, Decoded& d) {
        const uint16_t op = w[0];
        const int mode = (op >> 3) & 7, reg = op & 7, r9 = (op >> 9) & 7, sz = (op >> 6) & 3, line = op >> 12;
        d.words = 0;
        d.end = Decoded::ON;
        d.target = 0;
        d.indexed = d.indexed2 = -1;
        d.ahead = false;
        u.fn = nullptr;
        u.imm = u.imm2 = 0;
        u.rs = u.rd = u.xs = u.xd = u.ms = u.md = u.fault = u.opcode = 0;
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
            if (to <= 1) {
                u.fn = pick(s, e.m, to ? W_TO_A : W_MOVE);
                break;
            }
            const Ea f = eaOf(w, pc, to, r9, s, n, d);
            if (f.m < 0) break;
            u.rd = f.r, u.xd = f.x, u.imm2 = f.k, u.md = (uint8_t)f.m;
            u.fault = (uint8_t)(to == 2 || to == 3 ? before + 1 : 0);
            u.opcode = to == 4 && s != 4;
            u.fn = s == 1 ? pickMove<1>(e.m, f.m) : s == 2 ? pickMove<2>(e.m, f.m) : pickMove<4>(e.m, f.m);
            break;
        }
        case 0x4: {
            if (op == 0x4e75) {
                u.fn = &jumps<RTS>;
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
                    u.fn = &pea;
                } else {
                    d.end = Decoded::JUMP;
                    d.ahead = n > 1;
                    const bool jsr = !(op & 0x40);
                    u.fault = (uint8_t)(jsr || !e.fault ? n : e.fault);
                    u.imm2 = pc + 2u * (unsigned)n;
                    u.fn = jsr ? &jumps<JSR> : &jumps<JMP>;
                }
                break;
            }
            if (mode == 0 && (op & 0xffc0) == 0x4880) u.rd = (uint8_t)reg, u.fn = &other<EXT_W>;
            if (mode == 0 && (op & 0xffc0) == 0x48c0) u.rd = (uint8_t)reg, u.fn = &other<EXT_L>;
            const int k = (op >> 8) & 15, what = k == 2 ? CLR : k == 4 ? NEG : k == 6 ? NOT : k == 10 ? TST : -1;
            if (u.fn || what < 0 || sz == 3 || mode == 1 || !valid || (op & 0x0100)) break;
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
                    u.fn = u.rs == 1 ? &dbra : &dbcc;
                } else if (mode == 0) {
                    u.rd = (uint8_t)reg;
                    u.rs = (uint8_t)((op >> 8) & 15);
                    u.fn = &sccD;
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
            if ((op & 0xff) == 0xff) return;
            const bool word = (op & 0xff) == 0;
            d.target = pc + 2 + (word ? sext16(w[1]) : sext8(op));
            if (d.target & 1) return;
            n = word ? 2 : 1;
            u.fault = 1;
            if (cc == 1) { // BSR
                d.end = Decoded::JUMP;
                u.fault = FAULT_TARGET;
                u.ms = ABS;
                u.imm = d.target;
                u.imm2 = pc + 2u * (unsigned)n;
                u.fn = &jumps<JSR>;
                break;
            }
            d.end = cc == 0 ? Decoded::ALWAYS : Decoded::BRANCH;
            u.fn = pickBcc(cc);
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
                if (line == 8 || (line == 0xc && mode == 1)) break; // DIV
                const int s = line != 0xc && lng ? 4 : 2;
                const Ea e = eaOf(w, pc, mode, reg, s, n, d);
                if (e.m < 0) break;
                u.rs = e.r, u.xs = e.x, u.imm = e.k, u.ms = (uint8_t)e.m, u.fault = e.fault;
                u.rd = (uint8_t)r9;
                u.fn = line == 0xc   ? (lng ? pickMul<true>(e.m) : pickMul<false>(e.m))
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
            if (sz == 3 || type == 2) break;
            u.rd = (uint8_t)reg;
            const bool by = (op & 0x20) != 0, left = (op & 0x100) != 0;
            u.rs = (uint8_t)(by || r9 ? r9 : 8);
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
        u.fault = u.opcode = 0;
        u.fn = &other060;
    }

    // ------------------------------------------------ making and finding blocks

    // Whether the words of k are in the instruction cache still, and the fetches translated as then
    bool current(Core* c, Block& k) {
        uint32_t pa;
        bool atc;
        if (!codeAt(c, k.pc & ~15u, pa, atc) || pa != k.pa || atc != k.atc) return false;
        const uint16_t* code = k.code();
        const uint32_t from = k.pa + (k.pc & 12);
        const uint32_t* line = nullptr;
        for (unsigned i = 0; i < k.words; i += 2) {
            const uint32_t a = from + 2 * i;
            if (!line || !(a & 15)) {
                const int l = c->findLine040(1, a);
                if (l < 0) return false;
                line = c->unit060_->cacheData_[1][l];
            }
            if (line[(a >> 2) & 3] != ((uint32_t)code[i] << 16 | code[i + 1])) return false;
        }
        k.gen = gen_;
        return true;
    }
    static bool codeAt(Core* c, uint32_t la, uint32_t& pa, bool& atc) {
        uint8_t mode;
        uint32_t s;
        if (!where(c, la, c->fcProg(), false, pa, mode, s)) return false;
        atc = s != 0;
        return mode <= Unit040::COPYBACK;
    }
    void forget(Block* k) {
        for (Block** p = &table_[place(k->pc, k->past, k->cfg)]; *p; p = &(*p)->chain)
            if (*p == k) {
                *p = k->chain;
                break;
            }
        k->gen = 0; // no link leads to it any more
    }
    static uint32_t place(uint32_t pc, uint32_t past, uint32_t cfg) {
        const uint32_t x = ((pc >> 1) + cfg * 0x101u) * 0x9e3779b1u ^ past * 0x85ebca6bu;
        return (x >> 16) & (TABLE - 1);
    }
    // The block for the instruction at pc after past; nullptr: none (yet)
    YAC68K_NOINLINE Block* find(Core* c, uint32_t pc, uint16_t past) {
        for (Block* k = table_[place(pc, past, cfg_)]; k; k = k->chain) {
            if (k->pc != pc || k->past != past || k->cfg != cfg_) continue;
            if (k->gen == gen_ || current(c, *k)) return k;
            forget(k);
            break;
        }
        // At the first time an instruction goes through execOne(), which also brings it into the cache
        uint16_t& s = seen_[(pc >> 1) & (SEEN - 1)];
        const uint16_t tag = (uint16_t)((pc >> 13) ^ (pc >> 28) ^ 0x8000);
        if (s != tag) return s = tag, nullptr;
        return full_ ? nullptr : build(c, pc, past);
    }
    Block* build(Core* c, uint32_t pc, uint16_t past) {
        uint32_t pa;
        bool atc;
        if (!codeAt(c, pc & ~15u, pa, atc)) return nullptr;
        // The words that are in the cache, in this page
        const uint32_t from = pc & ~3u;
        unsigned words = 0;
        bool page = false;
        while (words < MAXW) {
            const uint32_t a = from + 2 * words;
            if ((a ^ pc) & (0u - c->pageSize040())) {
                page = true;
                break;
            }
            const uint32_t at = pa + (a - (pc & ~15u));
            const int l = c->findLine040(1, at);
            if (l < 0) break;
            const uint32_t v = c->unit060_->cacheData_[1][l][(at >> 2) & 3];
            w_[words++] = (uint16_t)(v >> 16);
            w_[words++] = (uint16_t)v;
        }
        for (unsigned i = words; i < MAXW; i++) w_[i] = 0;
        Timing060& m = c->unit060_->time_;
        if (pasts_[past].pairable && !(c->unit060_->pcr_ & 1)) return nullptr; // ESS has just been cleared
        const Timing060 time = m;
        const Timing020 unit = c->t020_;
        const uint32_t oldPc = c->pc_, oldInstr = c->frameInstr_;
        const bool flow = c->flow_;

        Block k;
        k.next[0] = k.next[1] = nullptr;
        k.clk[0] = k.clk[1] = 0;
        k.after[0] = k.after[1] = 0;
        k.target = 0;
        k.noFall = k.cut = false;
        k.base = (uint8_t)((pc & 2) >> 1);
        unsigned w = k.base, i = 0, used = 0;
        uint8_t dispatch = NONE;
        uint16_t now = past;
        Decoded d;
        d.end = Decoded::ON;
        for (; i <= MAXI; i++) {
            Uop& u = u_[i];
            u.w = (uint8_t)w;
            u.past = now;
            u.dispatch = dispatch;
            u.clk = u.row = u.stall = u.odd = 0;
            d.end = Decoded::ON;
            used = w + 2;
            if (i == MAXI || w + 2 > words) {
                k.cut = i < MAXI && !page && words < MAXW;
                break;
            }
            const uint32_t at = pc + 2 * (w - k.base);
            Decoded e;
            decode(&w_[w], at, u, e);
            if (!e.words) break;
            const unsigned next = w + (unsigned)e.words;
            // An instruction goes on to the one after it and one word more
            if (next + e.ahead > words || (e.end == Decoded::ON && next + 2 > words)) {
                k.cut = !page && words < MAXW;
                break;
            }
            k.noFall = e.end == Decoded::BRANCH && next + 2 > words;
            const Past before = pasts_[now];
            const uint16_t op = w_[w];
            bool second = false;
            const int first = e.end == Decoded::ALWAYS ? 1 : 0, last = e.end == Decoded::ON ? 0 : 1;
            for (int way = first; way <= last; way++) {
                c->beginTiming020();
                m.ext = w_[w + 1];
                c->t020_.op = op;
                if (e.indexed >= 0) c->noteIndexed060(w_[w + (unsigned)e.indexed]);
                if (e.indexed2 >= 0) c->noteIndexed060(w_[w + (unsigned)e.indexed2]);
                setPast(c, before);
                c->flow_ = e.end == Decoded::JUMP || way;
                c->t020_.var = e.end != Decoded::ON && (int32_t)(e.target - at) <= 0;
                c->frameInstr_ = 0x1000; // for JMP and JSR: way 1 is forward
                c->pc_ = way ? 0x2000 : 0x1000;
                unsigned flags;
                const int row = c->rowTime060(op, flags);
                Res060 r;
                c->resources060(op, r);
                const int all = c->dispatch060(op, row);
                second = before.pairable && r.cls == Res060::PS && !m.pairable;
                int t = all;
                const bool forced = t == 0 && (c->t020_.carry & 1);
                if (forced) t = 1;
                c->t020_.carry = t == 0;
                u.clk = (uint8_t)t;
                u.row = (uint8_t)(second ? 0 : row);
                u.stall = (uint8_t)(all - u.row);
                u.odd = t == 0 || forced ? ODD_DATA : 0;
                if (second && i && ((r.base | r.index) & before.prevChanged)) u_[i - 1].odd |= ODD_WAIT;
                now = number(pastOf(c));
                k.after[way] = now;
                k.clk[way] = u.clk;
            }
            if (!second) dispatch = (uint8_t)i;
            // (a jump whose two directions leave another past)
            const bool bad = e.end == Decoded::JUMP && k.after[0] != k.after[1];
            if (bad || full_) {
                u.fn = nullptr;
                now = u.past;
                dispatch = u.dispatch;
                break;
            }
            d = e;
            w = next;
            if (e.end != Decoded::ON) {
                i++;
                k.target = e.target;
                used = u.w + 2;
                if (used < next + e.ahead) used = next + e.ahead;
                if (e.end == Decoded::BRANCH && !k.noFall) used = next + 2;
                break;
            }
        }
        m = time;
        c->t020_ = unit;
        c->pc_ = oldPc;
        c->frameInstr_ = oldInstr;
        c->flow_ = flow;
        if (!i || full_) return nullptr;
        const bool open = d.end == Decoded::ON;
        if (open) u_[i].fn = &stop;
        else u_[i] = u_[i - 1]; // not reached
        k.pc = pc;
        k.pa = pa;
        k.past = past;
        k.cfg = cfg_;
        k.gen = gen_;
        k.atc = atc;
        k.n = (uint8_t)i;
        k.fall = (uint8_t)w;
        k.words = (uint8_t)((used + 1) & ~1u);
        k.waits = !open && dispatch != i - 1 && dispatch != NONE;
        const unsigned at = (k.base + 1u) >> 1;
        k.fetches[0] = steps(((w + 1) >> 1) - at, atc);
        k.fetches[1] = steps(((u_[i - 1].w + 1u) >> 1) - at, atc);
        if (d.end == Decoded::JUMP && d.ahead) k.fetches[1] = steps((w >> 1) - at, atc);
        k.jumped = steps(k.base ? 2 : 1, atc);
        const size_t size = (sizeof(Block) + (i + 1) * sizeof(Uop) + k.words * sizeof(uint16_t) + 63) & ~(size_t)63;
        if ((size_t)(top_ - free_) < size) return full_ = true, nullptr;
        Block* const b = reinterpret_cast<Block*>(free_);
        free_ += size;
        *b = k;
        for (unsigned j = 0; j <= i; j++) b->uops()[j] = u_[j];
        for (unsigned j = 0; j < k.words; j++) b->code()[j] = w_[j];
        Block*& t = table_[place(pc, past, cfg_)];
        b->chain = t;
        t = b;
        return b;
    }

    // ------------------------------------------------ run()

    static YAC68K_ALWAYS_INLINE bool usable(const Core* c) {
        return !c->attention_ && !c->tflag_ && !c->writeFaults_ && c->instCache040();
    }
    // What has changed since the last look
    void look(Core* c) {
        const Unit6& m = *c->unit060_;
        const uint32_t cacr = c->cacr_;
        cfg_ = (uint8_t)((cacr & CACR060_EBC ? 1 : 0) | (m.pcr_ & 1) << 1 | (c->sflag_ ? 4 : 0) | (cacr & CACR060_FIC ? 8 : 0));
        const bool atcs = m.atcGen_ != atcGen_;
        if (atcs || m.codeGen_ != codeGen_) {
            codeGen_ = m.codeGen_;
            atcGen_ = m.atcGen_;
            if (++serial_ == 1u << 24) full_ = true, serial_ = 1; // (the numbers begin again: run() drops the blocks)
        }
        gen_ = serial_ << 8 | cfg_;
        bias_ = (c->sflag_ ? SUPER : 0) | (c->dataCache040() ? 0 : UNCACHED);
        esb_ = (cacr & CACR060_ESB) != 0;
        blocked_ = c->lock060_ || c->busLocked_ || (m.buscr_ & BUSCR_L);
        const uint32_t data = (cacr & (CACR060_ESB | CACR060_FOC)) | blocked_;
        if (atcs || data != dataCfg_) {
            dataCfg_ = data;
            forgetPlaces();
        }
    }
    static void start(Core* c, uint64_t end) {
        Unit6& m = *c->unit060_;
#ifdef B6_DEBUG
        if (getenv("NO_BLOCKS")) {
            while (c->cycles_ < end) {
                dump(c, "ref");
                if (!c->execOne()) return;
            }
            return;
        }
#endif
        if (!m.blocks_) m.blocks_ = make(m.blockMemory_, m.blockSize_);
        if (!m.blocks_) return c->runUntil(end); // (MIN_BLOCK_MEMORY is enough)
        run(c, end, static_cast<Blocks*>(m.blocks_));
    }
    static YAC68K_NOINLINE void run(Core* c, uint64_t end, Blocks* b) {
        bool slow = false;
        while (c->cycles_ < end) {
            if (!slow && usable(c)) {
                if (b->full_) b->drop();
                b->look(c);
                if (c->holdKey_ == (((c->pc_ + 2) & ~3u) | HOLD_VALID | (uint32_t)c->sflag_)) {
                    const uint16_t past = b->number(pastOf(c));
                    Block* const k = b->full_ ? nullptr : b->find(c, c->pc_, past);
                    if (k && k->code()[k->base] == c->ird_ && k->code()[k->base + 1] == c->irc_ &&
                        longAt(k->code() + 2 * k->base) == c->holdData_) { // (words from before the cache was on differ)
                        b->cur_ = k;
                        b->last_ = nullptr;
                        b->waited_ = b->stepped_ = nullptr;
                        b->left_ = CHAIN;
                        const Uop* const u = k->uops();
                        u->fn(c, u, c->cycles_, end, b);
                        if (b->why_ == STOPPED) return;
                        slow = b->why_ == SLOW;
                        continue;
                    }
                }
            }
            slow = false;
#ifdef B6_DEBUG
            dump(c, "one");
#endif
            if (!c->execOne()) return;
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
#undef B6_ENTER
#undef B6_SLOW
#undef B6_FINISH

} // namespace detail
} // namespace m68k
