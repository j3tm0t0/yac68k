// EXPERIMENT (#313): blocks of decoded instructions for the MC68060
namespace m68k {
namespace detail {

#define NEXT(cyc_) return u[1].fn(c, u + 1, cyc_, end)

template <int MODEL> struct Core<MODEL>::Blocks {
    typedef Core<MODEL> C;
    struct Hist { // what a dispatch leaves for the next ones
        uint16_t changed, quick, loaded, prevChanged, prevQuick, prevLoaded, lastExec, lastAddr;
        uint8_t lastStall, lastMoveL, lastOpL, pairable, lastMem, carry;
        bool operator==(const Hist& o) const { return memcmp(this, &o, sizeof o) == 0; }
    };
    struct Uop;
    typedef void (*Fn)(C*, const Uop*, uint64_t, uint64_t);
    struct Uop {
        Fn fn;
        uint32_t imm;
        uint8_t rs, rd;     // register numbers of source and destination
        uint8_t w;          // first word of the instruction in Block::words
        uint8_t clk;        // its time if it waits for nothing
        uint8_t row, stall; // the same in parts, for one that waits
        uint8_t odd;        // a wait changes the time of what follows
        uint8_t lastDisp;   // the uop of the last dispatch to the primary pipeline before this one, 0xff: before the block
        uint32_t hist;      // before this instruction
        uint32_t imm2;
        uint8_t fpc, cop; // fpc: words from its start to the fault PC that it leaves (0: none); cop: curOp_ is the next one
    };
    enum { MAXI = 24, MAXW = 64 };
    struct Block {
        uint32_t pc, hist, gen, cfg, target;
        uint32_t line[5]; // physical addresses of the lines
        Block* next[2];
        uint32_t outHist[2];
        uint8_t clk[2], n, words, base, lines; // base: words before pc in the long word
        uint8_t fetch[2], jumpFetch, fall;       // long words fetched to the end; by a jump here; words to the next one
        uint8_t tailWait;
        bool noFall, cut; // the words after the branch, or those of the next instruction, are not in the cache yet
        uint16_t w[MAXW];
        Uop u[MAXI + 1];
    };
    enum { NB = 4096, NH = 8192 };
    static Block blocks[NB];
    static Hist hists[NH];
    static uint32_t gen, cfg;
    static Block* cur;
    static Block* last; // the block before it, and how it ended
    static int lastWay;
    static const Uop* waitU;
    static uint32_t waitVal;
    static int why;
    static uint16_t seen[4096];
    static bool dRead, dWrite, esb;
    enum { SLOW, END, AGAIN };
    static uint64_t cnt[8];

    static uint32_t intern(const Hist& h) {
        uint32_t x = 2166136261u;
        const uint16_t* p = &h.changed;
        for (unsigned i = 0; i < sizeof h / 2; i++) x = (x ^ p[i]) * 16777619u;
        x ^= x >> 15;
        for (;; x++) {
            Hist& e = hists[x & (NH - 1)];
            if (e.lastMem == 2) {
                e = h;
                return x & (NH - 1);
            }
            if (e == h) return x & (NH - 1);
        }
    }
    static void flush() {
        for (int i = 0; i < NB; i++) blocks[i].gen = 0, blocks[i].pc = 1, blocks[i].next[0] = blocks[i].next[1] = nullptr;
        for (int i = 0; i < NH; i++) hists[i] = Hist(), hists[i].lastMem = 2;
    }
    static Hist histOf(C* c) {
        const Timing060& m = c->unit060_->time_;
        Hist h;
        memset(&h, 0, sizeof h);
        h.changed = m.changed, h.quick = m.quick, h.loaded = m.loaded;
        h.pairable = m.pairable;
        h.carry = c->t020_.carry;
        if (m.pairable) {
            h.prevChanged = m.prevChanged, h.prevQuick = m.prevQuick, h.prevLoaded = m.prevLoaded;
            h.lastExec = m.lastExec, h.lastAddr = m.lastAddr;
            h.lastStall = m.lastStall, h.lastMoveL = m.lastMoveL, h.lastOpL = m.lastOpL, h.lastMem = m.lastMem;
        }
        return h;
    }
    static void setHist(C* c, const Hist& h) {
        Timing060& m = c->unit060_->time_;
        m.changed = h.changed, m.quick = h.quick, m.loaded = h.loaded;
        m.pairable = h.pairable;
        c->t020_.carry = h.carry;
        m.prevChanged = h.prevChanged, m.prevQuick = h.prevQuick, m.prevLoaded = h.prevLoaded;
        m.lastExec = h.lastExec, m.lastAddr = h.lastAddr;
        m.lastStall = h.lastStall, m.lastMoveL = h.lastMoveL, m.lastOpL = h.lastOpL, m.lastMem = h.lastMem;
    }
    // The state before the instruction of u
    static void leave(C* c, const Uop* u, uint64_t cyc, int reason) {
        const Block& b = *cur;
        const unsigned w = u->w; // counts from the long word of pc
        c->cycles_ = cyc;
        c->pc_ = b.pc + 2 * (w - b.base);
        c->ird_ = b.w[w];
        c->irc_ = b.w[w + 1];
        const unsigned l = (w + 1) >> 1, l0 = (b.base + 1u) >> 1;
        c->holdKey_ = ((b.pc & ~3u) + 4 * l) | HOLD_VALID | (uint32_t)c->sflag_;
        c->holdData_ = (uint32_t)b.w[2 * l] << 16 | b.w[2 * l + 1];
        addFetches(c, l - l0);
        setHist(c, hists[u->hist]);
        if (waitU && u->lastDisp != 0xff && waitU == &b.u[u->lastDisp])
            c->unit060_->time_.lastStall = (uint8_t)(waitVal > 255 ? 255 : waitVal);
        why = reason;
        // what the last instruction left (saveState())
        if (u != b.u) {
            const Uop& e = u[-1];
            c->curOp_ = b.w[e.cop ? u->w : e.w];
            c->flow_ = c->noTrace_ = false;
            c->faultPcSet_ = e.fpc != 0;
            if (e.fpc) c->faultPc_ = b.pc + 2 * ((unsigned)e.w - b.base + e.fpc);
        } else if (last) {
            const Uop& e = last->u[last->n - 1];
            c->curOp_ = last->w[e.w];
            c->noTrace_ = false;
            c->faultPcSet_ = c->flow_ = lastWay != 0;
            if (lastWay) c->faultPc_ = last->pc + 2 * ((unsigned)e.w - last->base) + 2;
        }
    }
    static YAC68K_ALWAYS_INLINE void addFetches(C* c, unsigned n) {
        M68060Unit& u = *c->unit060_;
        u.cacheCounter_[1] = (uint8_t)(u.cacheCounter_[1] + n);
        if (cfg & 1) u.atcCounter_[1] = (u.atcCounter_[1] + n) & 3;
    }

    // ------------------------------------------------ memory
    static YAC68K_ALWAYS_INLINE int line(const M68060Unit& u, uint32_t pa, bool half) {
        const int set = (int)((pa >> 4) & (half ? 63 : 127)) * 4;
        const uint32_t* t = &u.cacheTag_[0][set];
        const uint32_t key = (pa & 0xfffffc00u) | 1;
        for (int i = 0; i < 4; i++)
            if ((t[i] & 0xfffffc01u) == key) return set + i;
        return -1;
    }
    // False: the instruction goes the slow way, nothing has changed
    template <int S> static YAC68K_ALWAYS_INLINE bool rd(C* c, uint32_t a, uint64_t cyc, uint32_t& v) {
        M68060Unit& u = *c->unit060_;
        if (!dRead || (a & (S - 1)) || u.time_.lineFree - cyc - 1 < M68060Unit::BUS_AHEAD) return false;
        uint32_t pa = a;
        int mode = 0;
        if (cfg & 1) {
            const int k = c->knownEntry040(a, c->fcData(), Unit040::KNOWN_READ);
            if (k < 0) return false;
            const uint32_t e = u.atcData_[0][k];
            pa = (e & 0xfffff000u) | (a & 0xfff); // (4 KB pages only here)
            mode = (e >> 5) & 3;
            if (mode > 1) return false;
        }
        const int i = line(u, pa, c->cacr_ & CACR060_FOC);
        if (i < 0 || (mode == 0 && (u.cacheTag_[0][i] & 0x1e))) return false;
        if (cfg & 1) u.atcCounter_[0] = (u.atcCounter_[0] + 1) & 3;
        u.cacheCounter_[0]++;
        const uint32_t l = u.cacheData_[0][i][(pa >> 2) & 3];
        v = S == 4 ? l : S == 2 ? (l >> (16 - 8 * (pa & 2))) & 0xffff : (l >> (24 - 8 * (pa & 3))) & 0xff;
        return true;
    }
    // t: the time of the instruction
    template <int S>
    static YAC68K_ALWAYS_INLINE bool wr(C* c, const Uop* o, uint32_t a, uint64_t cyc, uint32_t v, uint32_t& t, bool& odd) {
        M68060Unit& u = *c->unit060_;
        if (!dWrite || (a & (S - 1)) || u.time_.lineFree - cyc - 1 < M68060Unit::BUS_AHEAD) return false;
        if (!(cfg & 1)) return false;
        const int k = c->knownEntry040(a, c->fcData(), Unit040::KNOWN_WRITE);
        if (k < 0) return false;
        const uint32_t e = u.atcData_[0][k];
        const uint32_t pa = (e & 0xfffff000u) | (a & 0xfff);
        const int mode = (e >> 5) & 3;
        if (mode > 1) return false;
        const int i = line(u, pa, c->cacr_ & CACR060_FOC);
        t = o->clk;
        if (mode == 1) {
            if (i < 0) return false;
        } else {
            if (!(u.known_[0][k] & Unit040::HOST_WRITE) || (u.known_[0][k] >> 4)) return false;
            if (i >= 0 && (u.cacheTag_[0][i] & 0x1e)) return false;
            if (!esb && u.time_.busFree - cyc - 1 < M68060Unit::BUS_AHEAD) return false;
            uint8_t* p = u.host_[0][k] + (a & 0xfff);
            for (int n = S - 1, x = 0; n >= 0; n--, x += 8) p[n] = (uint8_t)(v >> x);
            Timing060& m = u.time_;
            const uint64_t left = m.busFree - cyc;
            if (!esb) { // the instruction waits for it: 3 + w
                t = (uint32_t)o->row + o->stall + 5;
                odd = o->clk == 0 || o->clk != o->row + o->stall;
            } else if (left - 1 < M68060Unit::BUS_AHEAD) { // the bus is busy
                const uint64_t wait = left > 6 ? left - 6 : 0;
                m.busFree += 2;
                if (wait | o->stall) { // left is what it could begin later
                    if (o->stall > left) m.busFree += o->stall - left;
                    t = (uint32_t)(o->row + (o->stall > wait ? o->stall - wait : 0) + wait);
                    if (wait) {
                        waitU = o, waitVal = (uint32_t)(wait > o->stall ? wait : o->stall);
                        odd = o->odd;
                    } else {
                        t = o->clk;
                    }
                }
            } else {
                m.busFree = cyc + 2 + o->stall;
            }
        }
        if (cfg & 1) u.atcCounter_[0] = (u.atcCounter_[0] + 1) & 3;
        u.cacheCounter_[0]++;
        if (i >= 0) {
            uint32_t& l = u.cacheData_[0][i][(pa >> 2) & 3];
            if (S == 4) {
                l = v;
            } else {
                const int sh = S == 2 ? 16 - 8 * (int)(pa & 2) : 24 - 8 * (int)(pa & 3);
                const uint32_t msk = (S == 2 ? 0xffffu : 0xffu) << sh;
                l = (l & ~msk) | ((v << sh) & msk);
            }
            if (mode == 1) u.cacheTag_[0][i] |= 0x1e;
        }
        return true;
    }

    // ------------------------------------------------ the instructions
    template <int S, int M> static YAC68K_ALWAYS_INLINE uint32_t addr(C* c, int r, uint32_t imm) {
        const uint32_t step = S == 1 && r == 7 ? 2 : S;
        return M == 7 ? imm : M == 5 ? c->a_[r] + imm : M == 4 ? c->a_[r] - step : c->a_[r];
    }
    template <int S, int M> static YAC68K_ALWAYS_INLINE void after(C* c, int r, uint32_t a) {
        const uint32_t step = S == 1 && r == 7 ? 2 : S;
        if (M == 3) c->a_[r] = a + step;
        if (M == 4) c->a_[r] = a;
    }
#define ENTER                                                                                                          \
    if (cyc >= end) return leave(c, u, cyc, END)
#define MISS return leave(c, u, cyc, SLOW)
    // The source: M 0 Dn, 1 An, 8 immediate, else memory
    template <int S, int M> static YAC68K_ALWAYS_INLINE bool src(C* c, const Uop* u, uint64_t cyc, uint32_t& v) {
        if (M == 0) v = c->d_[u->rs];
        else if (M == 1) v = c->a_[u->rs];
        else if (M == 8) v = u->imm;
        else {
            const uint32_t a = addr<S, M>(c, u->rs, u->imm);
            if (!rd<S>(c, a, cyc, v)) return false;
            after<S, M>(c, u->rs, a);
        }
        return true;
    }
    template <int S> static YAC68K_ALWAYS_INLINE void setd(C* c, int r, uint32_t v) {
        if (S == 4) c->d_[r] = v;
        else if (S == 2) c->d_[r] = (c->d_[r] & 0xffff0000u) | (v & 0xffff);
        else c->d_[r] = (c->d_[r] & 0xffffff00u) | (v & 0xff);
    }
    template <int S, int M> static void moveToD(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        uint32_t v;
        if (!src<S, M>(c, u, cyc, v)) MISS;
        setd<S>(c, u->rd, v);
        c->template logic<S>(v);
        NEXT(cyc + u->clk);
    }
    template <int S, int M> static void moveToA(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        uint32_t v;
        if (!src<S, M>(c, u, cyc, v)) MISS;
        c->a_[u->rd] = S == 2 ? sext16(v) : v;
        NEXT(cyc + u->clk);
    }
    template <int S, int M, int N> static void moveToM(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        const uint32_t v = M == 0 ? c->d_[u->rs] : M == 1 ? c->a_[u->rs] : u->imm;
        const uint32_t a = addr<S, N>(c, u->rd, u->imm2);
        uint32_t t;
        bool odd = false;
        if (!wr<S>(c, u, a, cyc, v, t, odd)) MISS;
        after<S, N>(c, u->rd, a);
        c->template logic<S>(v);
        if (odd) return again(c, u, cyc + t);
        NEXT(cyc + t);
    }
    static YAC68K_NOINLINE void again(C* c, const Uop* u, uint64_t cyc) {
        leave(c, u + 1, cyc, AGAIN);
        c->t020_.carry = 0;
    }
    enum { ADD, SUB, AND, OR, EOR, CMP };
    template <int S, int OP, int M> static void alu(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        uint32_t v;
        if (!src<S, M>(c, u, cyc, v)) MISS;
        const uint32_t d = c->d_[u->rd];
        if (OP == CMP) {
            c->template cmp<S>(v, d);
        } else {
            setd<S>(c, u->rd,
                    OP == ADD   ? c->template add<S>(v, d, 0, false)
                    : OP == SUB ? c->template sub<S>(v, d, 0, false)
                    : OP == AND ? c->template logic<S>(v & d)
                    : OP == OR  ? c->template logic<S>(v | d)
                                : c->template logic<S>(v ^ d));
        }
        NEXT(cyc + u->clk);
    }
    static void rolL(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        const uint32_t v = c->d_[u->rd], r = v << u->imm | v >> (32 - u->imm);
        c->d_[u->rd] = r;
        c->template setNZ<4>(r);
        c->flagC_ = r & 1;
        c->flagV_ = 0;
        NEXT(cyc + u->clk);
    }
    static void lslL(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        const uint32_t v = c->d_[u->rd], r = v << u->imm;
        c->d_[u->rd] = r;
        c->template setNZ<4>(r);
        c->flagC_ = c->flagX_ = (v >> (32 - u->imm)) & 1;
        c->flagV_ = 0;
        NEXT(cyc + u->clk);
    }
    // The end of a block
    static YAC68K_ALWAYS_INLINE void go(C* c, const Uop* u, uint64_t cyc, uint64_t end, int way) {
        Block* const b = cur;
        Block* const n = b->next[way];
        addFetches(c, b->fetch[way] + (way ? n->jumpFetch : 0u));
        last = b;
        lastWay = way;
        cur = n;
        waitU = nullptr;
        return n->u[0].fn(c, n->u, cyc, end);
    }
    // The block after this one, or nullptr: the last instruction goes the slow way
    static YAC68K_NOINLINE bool link(C* c, int way) {
        Block* const b = cur;
        const uint32_t pc = way ? b->target : b->pc + 2u * (b->fall - b->base);
        Block* n = lookup(c, pc, b->outHist[way]);
        cnt[4]++;
        b->next[way] = n;
        return n != nullptr;
    }
    static YAC68K_NOINLINE bool retry(C*) {
        cur->gen = 0; // built again when it is wanted next
        cur->cfg = ~0u;
        return false;
    }
    static YAC68K_ALWAYS_INLINE bool linked(C* c, int way) {
        const Block* const b = cur;
        const Block* const n = b->next[way];
        if (!way && b->noFall) return retry(c);
        if (n && n->gen == gen && n->hist == b->outHist[way] &&
            n->pc == (way ? b->target : b->pc + 2u * (b->fall - b->base)))
            return true;
        return link(c, way);
    }
    static void dbra(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        const uint32_t d = c->d_[u->rd];
        const int way = (d & 0xffff) != 0;
        if (!linked(c, way) || (cur->tailWait && waitU)) MISS;
        c->d_[u->rd] = (d & 0xffff0000u) | ((d - 1) & 0xffff);
        go(c, u, cyc + cur->clk[way], end, way);
    }
    static void bcc(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        const int way = c->cond((int)u->rd);
        if (!linked(c, way) || (cur->tailWait && waitU)) MISS;
        go(c, u, cyc + cur->clk[way], end, way);
    }
    static void stop(C* c, const Uop* u, uint64_t cyc, uint64_t end) {
        ENTER;
        if (cur->cut) (void)retry(c);
        MISS;
    }

    // ------------------------------------------------ decoding
    template <int S, int M> static Fn pickToM(int n) {
        switch (n) {
        case 2: return &moveToM<S, M, 2>;
        case 3: return &moveToM<S, M, 3>;
        case 4: return &moveToM<S, M, 4>;
        case 5: return &moveToM<S, M, 5>;
        default: return &moveToM<S, M, 7>;
        }
    }
    template <int S, int M> static Fn pick(int what) {
        switch (what) {
        case ADD: return &alu<S, ADD, M>;
        case SUB: return &alu<S, SUB, M>;
        case AND: return &alu<S, AND, M>;
        case OR: return &alu<S, OR, M>;
        case EOR: return &alu<S, EOR, M>;
        case CMP: return &alu<S, CMP, M>;
        case 6: return &moveToD<S, M>;
        default: return &moveToA<S, M>;
        }
    }
    template <int S> static Fn pickS(int m, int what) {
        switch (m) {
        case 0: return pick<S, 0>(what);
        case 1: return pick<S, 1>(what);
        case 2: return pick<S, 2>(what);
        case 3: return pick<S, 3>(what);
        case 4: return pick<S, 4>(what);
        case 5: return pick<S, 5>(what);
        case 7: return pick<S, 7>(what);
        case 8: return pick<S, 8>(what);
        default: return nullptr;
        }
    }
    static Fn pickOp(int s, int m, int what) {
        return s == 1 ? pickS<1>(m, what) : s == 2 ? pickS<2>(m, what) : pickS<4>(m, what);
    }
    // An effective address: its mode here (-1: not here), register, constant, extension words
    static int eaOf(const uint16_t* w, uint32_t pc, int mode, int reg, int s, uint8_t& r, uint32_t& imm, int& n) {
        r = (uint8_t)reg;
        if (mode < 5) return mode;
        if (mode == 5) return imm = sext16(w[n]), n++, 5;
        if (mode == 6) return -1;
        switch (reg) {
        case 0: imm = sext16(w[n]), n++; return 7;
        case 1: imm = (uint32_t)w[n] << 16 | w[n + 1], n += 2; return 7;
        case 2: imm = pc + 2u * (unsigned)n + sext16(w[n]), n++; return 7;
        case 4:
            if (s == 4) imm = (uint32_t)w[n] << 16 | w[n + 1], n += 2;
            else imm = w[n], n++;
            return 8;
        default: return -1;
        }
    }
    // The fault PC that ea<S>() leaves, in words from the instruction (before: extension words before its own)
    static uint8_t fpcOf(int mode, int reg, int s, int before) {
        if (mode == 4 && s != 4) return (uint8_t)(before + 2);
        if (mode == 5 || mode == 6 || (mode == 7 && (reg == 2 || reg == 3))) return (uint8_t)(before + 1);
        return 0;
    }
    // Decodes the instruction at w (pc) into u. Its words, or 0; ends: 1 a branch
    static int decode(const uint16_t* w, uint32_t pc, Uop& u, int& ends, uint32_t& target) {
        const uint16_t op = w[0];
        const int mode = (op >> 3) & 7, reg = op & 7, r9 = (op >> 9) & 7, sz = (op >> 6) & 3;
        int n = 1;
        ends = 0;
        u.fn = nullptr;
        u.imm = u.imm2 = 0;
        u.rs = u.rd = u.fpc = u.cop = 0;
        const int line = op >> 12;
        if (line >= 1 && line <= 3) {
            const int s = line == 1 ? 1 : line == 2 ? 4 : 2, to = (op >> 6) & 7;
            if (s == 1 && (mode == 1 || to == 1)) return 0;
            const int m = eaOf(w, pc, mode, reg, s, u.rs, u.imm, n);
            if (m < 0) return 0;
            u.rd = (uint8_t)r9;
            u.fpc = fpcOf(mode, reg, s, 0);
            if (to <= 1) {
                u.fn = pickOp(s, m, to == 0 ? 6 : 7);
                return n;
            }
            if (m > 1 && m != 8) return 0;
            if (to == 7 && r9 > 1) return 0;
            const int t = eaOf(w, pc, to, r9, s, u.rd, u.imm2, n);
            if (t < 0) return 0;
            u.fn = s == 1 ? (m == 0 ? pickToM<1, 0>(t) : m == 1 ? pickToM<1, 1>(t) : pickToM<1, 8>(t))
                 : s == 2 ? (m == 0 ? pickToM<2, 0>(t) : m == 1 ? pickToM<2, 1>(t) : pickToM<2, 8>(t))
                          : (m == 0 ? pickToM<4, 0>(t) : m == 1 ? pickToM<4, 1>(t) : pickToM<4, 8>(t));
            u.fpc = to == 2 || to == 3 ? (uint8_t)(n + 1) : to == 4 && s == 2 ? 0 : 0;
            u.cop = to == 4 && s != 4;
            return n;
        }
        if (line == 5 && sz != 3 && mode == 0) {
            u.rd = (uint8_t)reg;
            u.imm = r9 ? (uint32_t)r9 : 8;
            u.fn = pickOp(1 << sz, 8, op & 0x100 ? SUB : ADD);
            return 1;
        }
        if (line == 7) {
            u.rd = (uint8_t)r9;
            u.imm = sext8(op);
            u.fn = pickOp(4, 8, 6);
            return 1;
        }
        if ((op & 0xf1c0) == 0x41c0) { // LEA
            if (mode < 2 || mode == 3 || mode == 4 || (mode == 7 && reg == 4)) return 0;
            const int m = eaOf(w, pc, mode, reg, 4, u.rs, u.imm, n);
            u.rd = (uint8_t)r9;
            if (m != 7) return 0;
            u.fn = pickOp(4, 8, 7);
            return n;
        }
        if ((line == 0x8 || line == 0x9 || line == 0xb || line == 0xc || line == 0xd) && sz != 3 && !(op & 0x100)) {
            const int s = 1 << sz;
            if (s == 1 && mode == 1) return 0;
            if (mode == 1 && (line == 8 || line == 0xc)) return 0;
            const int m = eaOf(w, pc, mode, reg, s, u.rs, u.imm, n);
            if (m < 0) return 0;
            u.rd = (uint8_t)r9;
            u.fpc = fpcOf(mode, reg, s, 0);
            u.fn = pickOp(s, m, line == 8 ? OR : line == 9 ? SUB : line == 0xb ? CMP : line == 0xc ? AND : ADD);
            return n;
        }
        if ((op & 0xf1f8) == 0xe198 || (op & 0xf1f8) == 0xe188) {
            u.rd = (uint8_t)reg;
            u.imm = r9 ? (uint32_t)r9 : 8;
            u.fn = op & 0x10 ? &rolL : &lslL;
            return 1;
        }
        if ((op & 0xfff8) == 0x51c8) {
            ends = 1;
            u.rd = (uint8_t)reg;
            target = pc + 2 + sext16(w[1]);
            u.fn = &dbra;
            return target & 1 ? 0 : 2;
        }
        if (line == 6 && ((op >> 8) & 15) != 1 && (op & 0xff) != 0xff) {
            ends = 1;
            u.rd = (uint8_t)((op >> 8) & 15);
            const bool word = (op & 0xff) == 0;
            target = pc + 2 + (word ? sext16(w[1]) : sext8(op));
            u.fn = &bcc;
            return target & 1 ? 0 : word ? 2 : 1;
        }
        return 0;
    }

    static uint32_t physical(C* c, uint32_t pc, bool& ok) {
        ok = true;
        if (!(cfg & 1)) return pc;
        const int k = c->knownEntry040(pc, c->fcProg(), Unit040::KNOWN_READ);
        const uint32_t e = k < 0 ? 0 : c->unit060_->atcData_[1][k];
        if (k < 0 || ((e >> 5) & 3) > 1) return ok = false, 0;
        return (e & 0xfffff000u) | (pc & 0xfff);
    }
    static const uint32_t* codeLine(C* c, uint32_t pa) {
        const int i = c->findLine040(1, pa);
        return i < 0 ? nullptr : c->unit060_->cacheData_[1][i];
    }
    static bool revalidate(C* c, Block& b) {
        cnt[2]++;
        if (b.cfg != cfg) return false;
        bool ok;
        const uint32_t pa = physical(c, b.pc & ~15u, ok);
        if (!ok || pa != b.line[0]) return false;
        const unsigned first = (b.pc & 12) >> 1; // words of the first line before w[0]
        for (unsigned l = 0; l < b.lines; l++) {
            const uint32_t* d = codeLine(c, pa + 16 * l);
            if (!d) return false;
            for (unsigned i = 0; i < 8; i += 2) {
                const int w = (int)(l * 8 + i) - (int)first;
                if (w < 0 || w >= b.words) continue;
                if (d[i >> 1] != ((uint32_t)b.w[w] << 16 | b.w[w + 1])) return false;
            }
        }
        b.gen = gen;
        return true;
    }
    static Block* lookup(C* c, uint32_t pc, uint32_t hist) {
        const uint32_t x = ((pc >> 1) * 0x9e3779b1u) ^ (hist * 0x85ebca6bu);
        Block& b = blocks[(x >> 16) & (NB - 1)];
        if (b.pc == pc && b.hist == hist && b.cfg == cfg) {
            if (b.gen == gen || revalidate(c, b)) return b.n ? &b : nullptr;
        }
        if (&b == cur || &b == last) return nullptr;
        uint16_t& s = seen[(pc >> 1) & 4095];
        const uint16_t tag = (uint16_t)(pc >> 13 ^ pc >> 1);
        if (s != tag) return s = tag, nullptr;
        return build(c, b, pc, hist) ? &b : nullptr;
    }
    static bool build(C* c, Block& b, uint32_t pc, uint32_t hist) {
        cnt[1]++;
        b.pc = 1;
        b.next[0] = b.next[1] = nullptr;
        bool ok;
        const uint32_t pa = physical(c, pc & ~15u, ok);
        if (!ok) return false;
        // the words there are, in this page
        const uint32_t from = pc & ~3u;
        b.words = 0;
        b.noFall = b.cut = false;
        bool pageEnd = false;
        while (b.words < MAXW - 2) {
            const uint32_t a = from + 2u * b.words;
            if ((a ^ pc) & ~0xfffu) {
                pageEnd = true;
                break;
            }
            const uint32_t* d = codeLine(c, pa + (a - (pc & ~15u)));
            if (!d) break;
            const uint32_t v = d[(a >> 2) & 3];
            b.w[b.words++] = (uint16_t)(v >> 16);
            b.w[b.words++] = (uint16_t)v;
        }
        b.base = (uint8_t)((pc & 2) >> 1);
        // times: as the instructions would find them
        Timing060& m = c->unit060_->time_;
        const Timing060 m0 = m;
        const Timing020 t0 = c->t020_;
        const bool flow0 = c->flow_;
        setHist(c, hists[hist]);
        unsigned w = b.base, i = 0;
        int ends = 0;
        uint32_t h = hist;
        uint8_t disp = 0xff;
        b.target = 0;
        for (; i < MAXI; i++) {
            Uop& u = b.u[i];
            u.w = (uint8_t)w;
            u.hist = h;
            u.lastDisp = disp;
            if (w + 2 > b.words) {
                b.cut = !pageEnd;
                break;
            }
            const int n = decode(&b.w[w], pc + 2 * (w - b.base), u, ends, b.target);
            if (!n) {
                ends = 0;
                break;
            }
            b.noFall = w + (unsigned)n + 2 > b.words;
            if (b.noFall && !(ends && w + 2 <= b.words && w + (unsigned)n <= b.words)) {
                b.cut = !pageEnd;
                b.noFall = false;
                ends = 0;
                break;
            }
            const uint16_t op = b.w[w];
            Uop base = u;
            const Hist before = histOf(c);
            for (int way = 0; way <= ends; way++) {
                c->beginTiming020();
                m.ext = b.w[w + 1];
                setHist(c, before);
                c->flow_ = way;
                c->t020_.var = ends && (int32_t)(b.target - (pc + 2 * (w - b.base))) <= 0;
                unsigned flags;
                const int row = c->rowTime060(op, flags);
                const int all = c->dispatch060(op, row);
                int time = all;
                const bool forced = time == 0 && (c->t020_.carry & 1);
                if (forced) time = 1;
                c->t020_.carry = time == 0;
                const bool second = pairedNow060;
                base.clk = (uint8_t)time;
                base.row = (uint8_t)(second ? 0 : row);
                base.stall = (uint8_t)(all - base.row);
                base.odd = time == 0 || forced;
                if (ends) {
                    b.clk[way] = base.clk;
                    b.outHist[way] = intern(histOf(c));
                }
                if (!second && way == ends) disp = (uint8_t)i;
                Res060 r;
                c->resources060(op, r);
                if (second && i && ((r.base | r.index) & before.prevChanged)) b.u[i - 1].odd = 1;
            }
            u.clk = base.clk, u.row = base.row, u.stall = base.stall, u.odd = base.odd;
            h = intern(histOf(c));
            w += (unsigned)n;
            if (ends) {
                i++;
                break;
            }
        }
        m = m0;
        c->t020_ = t0;
        c->flow_ = flow0;
        b.n = (uint8_t)i;
        if (!i) return false;
        if (!ends) { // the next instruction goes the slow way
            Uop& u = b.u[i];
            u.fn = &stop;
            u.w = (uint8_t)w;
            u.hist = h;
            u.lastDisp = disp;
        }
        b.tailWait = ends && b.u[i - 1].lastDisp != 0xff; // refined below
        if (b.tailWait) b.tailWait = disp != i - 1;
        b.fall = (uint8_t)w;
        b.fetch[0] = (uint8_t)(((w + 1) >> 1) - ((b.base + 1u) >> 1));
        b.fetch[1] = (uint8_t)(((b.u[i - 1].w + 1u) >> 1) - ((b.base + 1u) >> 1));
        // words used: to the prefetch of the last instruction (taken) or of the one after it
        b.words = (uint8_t)((((b.noFall ? b.u[i - 1].w : w) + 2) + 1) & ~1u);
        b.jumpFetch = b.base ? 2 : 1;
        b.lines = (uint8_t)((((pc & 12) >> 1) + b.words + 7) >> 3);
        b.line[0] = pa;
        b.pc = pc;
        b.hist = hist;
        b.gen = gen;
        b.cfg = cfg;
        return true;
    }
    static uint32_t unitGen;

    static void refresh(C* c) {
        const M68060Unit& u = *c->unit060_;
        const uint32_t k = (c->translate040_ ? 1u : 0) | (c->cacr_ & (CACR060_EBC | CACR060_FIC)) | (u.pcr_ & 1) << 1 |
                           (uint32_t)c->sflag_ << 2;
        if (k != cfg || u.codeGen_ != unitGen) cfg = k, unitGen = u.codeGen_, gen++;
        const bool plain = c->dataCache040() && !c->lock060_ && !c->busLocked_ && !(u.buscr_ & BUSCR_L);
        dRead = plain;
        dWrite = plain;
        esb = (c->cacr_ & CACR060_ESB) != 0;
    }
    static YAC68K_ALWAYS_INLINE bool eligible(C* c) {
        return !c->attention_ && !c->tflag_ && c->instCache040() && !c->writeFaults_ && !(c->unit060_->mmu_.tc & 0x4000);
    }
    struct Report {
        ~Report() {
            if (getenv("BLK")) {
                fprintf(stderr, "execOne %llu built %llu revalidated %llu entered %llu links %llu end %llu again %llu\n",
                        (unsigned long long)cnt[0], (unsigned long long)cnt[1], (unsigned long long)cnt[2],
                        (unsigned long long)cnt[3], (unsigned long long)cnt[4], (unsigned long long)cnt[5], (unsigned long long)cnt[6]);
                for (int i = 0; i < 65536; i++) if (slowOp[i] > 1000) fprintf(stderr, "  %04x %llu\n", i, (unsigned long long)slowOp[i]);
            }
        }
    };
    static uint64_t slowOp[65536];
    static YAC68K_NOINLINE void run(C* c, uint64_t end) {
        static Report report;
        static bool first = true;
        if (first) flush(), first = false, gen = 1;
        bool slow = false;
        while (c->cycles_ < end) {
            if (slow || !eligible(c)) {
                cnt[0]++, slowOp[c->ird_]++;
                if (!c->execOne()) return;
                slow = false;
                continue;
            }
            refresh(c);
            if ((c->ird_ | 0) && c->holdKey_ == (((c->pc_ + 2) & ~3u) | HOLD_VALID | (uint32_t)c->sflag_)) {
                Block* b = lookup(c, c->pc_, intern(histOf(c)));
                if (b && b->w[b->base] == c->ird_ && b->w[b->base + 1] == c->irc_) {
                    cnt[3]++;
                    cur = b;
                    last = nullptr;
                    waitU = nullptr;
                    b->u[0].fn(c, b->u, c->cycles_, end);
                    slow = why == SLOW;
                    if (why == END) cnt[5]++;
                    if (why == AGAIN) cnt[6]++;
                    continue;
                }
            }
            slow = true;
        }
    }
};
#define B6(t) template <int MODEL> t Core<MODEL>::Blocks
template <int MODEL> typename Core<MODEL>::Blocks::Block Core<MODEL>::Blocks::blocks[Core<MODEL>::Blocks::NB];
template <int MODEL> typename Core<MODEL>::Blocks::Hist Core<MODEL>::Blocks::hists[Core<MODEL>::Blocks::NH];
template <int MODEL> typename Core<MODEL>::Blocks::Block* Core<MODEL>::Blocks::cur;
template <int MODEL> const typename Core<MODEL>::Blocks::Uop* Core<MODEL>::Blocks::waitU;
template <int MODEL> typename Core<MODEL>::Blocks::Block* Core<MODEL>::Blocks::last;
B6(int)::lastWay;
B6(uint32_t)::gen;
B6(uint32_t)::cfg;
B6(uint32_t)::waitVal;
B6(int)::why;
B6(uint16_t)::seen[4096];
B6(bool)::dRead;
B6(bool)::dWrite;
B6(bool)::esb;
B6(uint64_t)::cnt[8];
B6(uint64_t)::slowOp[65536];
B6(uint32_t)::unitGen;
} // namespace detail
} // namespace m68k
