// The random programs of tests/equiv060: 68060 code in blocks with loops, subroutines, stalls and pairs, code that
// changes itself, cache and MMU instructions, and handlers that always lead back into a block.
//
// The same seed has to give the same program with every compiler: one draw of the random numbers in a statement, or
// draws in an order that C++ fixes (never two in the operands of + or |, or in the arguments of a function).
#pragma once
#include <stdint.h>
#include <string.h>

namespace equiv060 {

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(mixed(mixed(seed + 0x1234567) + 0x9e3779b97f4a7c15ull)) {} // seeds far apart
    static uint64_t mixed(uint64_t z) {
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return z ^ (z >> 31);
    }
    uint32_t next() { return (uint32_t)(mixed(s += 0x9e3779b97f4a7c15ull) >> 32); }
    uint32_t below(uint32_t n) { return (uint32_t)(((uint64_t)next() * n) >> 32); }
    bool one(uint32_t n) { return below(n) == 0; }           // one time in n
    bool pct(uint32_t p) { return below(100) < p; }
};

// ---- The memory: 1 MB, which repeats in the whole address space ----
//
//   000000 vectors, 001000 the stubs of the 256 vectors, 002000 the handlers, 003000 a second vector table, 003800 what
//   the handlers use, to 006000 the supervisor stack; 006000 pointers that stay valid, 006400 pointers to the
//   subroutines, 006800 data for (xxx).W, 007800 a subroutine for (xxx).W; 00f000 the user stack, down;
//   010000 code, 020000 data, 07b000 FP numbers; 090000 the code again with other instructions at the places that
//   change; 0a0000 a short subroutine in every 2 KB, all in the same sets of the instruction cache; 0e0000 the
//   translation tables of the supervisor and, at 0e1000, of the user
// The MMU maps 000000, 100000 and 1000000 to it, each with attributes of its own. Without it these are three physical
// addresses of the same memory.
enum : uint32_t {
    MEM = 1u << 20,
    STUBS = 0x1000,
    HANDLERS = 0x2000,
    VECTORS2 = 0x3000,
    VARS = 0x3800, // +0 the number of the next entry, +4 counters, +$100 the 32 entries: SR.L, PC.L
    SSP_TOP = 0x5f00,
    POINTERS = 0x6000,
    SUB_POINTERS = 0x6400,
    LOW_DATA = 0x6800,
    LOW_SUB = 0x7800,
    USP_TOP = 0xf000,
    CODE = 0x10000,
    CODE_SIZE = 0x10000,
    DATA = 0x20000,
    DATA_SIZE = 0x5b000,
    FP_EXTENDED = 0x7b000, // numbers of 12 bytes
    FP_NUMBERS = 0x7c000,  // each long word is a single precision number, two are a double
    LEAVES = 0xa0000,
    LEAVES_END = 0xe0000,
    SHADOW = 0x80000, // from the code to its copy
    TABLES = 0xe0000,
    TABLES_USER = 0xe1000,
};
inline uint32_t get32(const uint8_t* p) {
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}
inline void put16(uint8_t* p, uint32_t v) { p[0] = (uint8_t)(v >> 8), p[1] = (uint8_t)v; }
inline void put32(uint8_t* p, uint32_t v) { put16(p, v >> 16), put16(p + 2, v); }

// The kinds of an effective address, as bits
enum : uint32_t {
    E_DN = 1, E_AN = 2, E_AI = 4, E_PI = 8, E_PD = 0x10, E_D16 = 0x20, E_IX = 0x40, E_FULL = 0x80, E_MI = 0x100,
    E_AW = 0x200, E_AL = 0x400, E_PC16 = 0x800, E_PCX = 0x1000, E_PCF = 0x2000, E_PCMI = 0x4000, E_IMM = 0x8000,
    E_SIMPLE = E_DN | E_AN | E_AI | E_PI | E_PD | E_D16 | E_IX | E_AW | E_AL | E_IMM,
    E_MEMALT = E_AI | E_PI | E_PD | E_D16 | E_IX | E_FULL | E_MI | E_AW | E_AL,
    E_DATAALT = E_DN | E_MEMALT,
    E_CONTROL = E_AI | E_D16 | E_IX | E_FULL | E_MI | E_AW | E_AL | E_PC16 | E_PCX | E_PCF | E_PCMI,
    E_CTLALT = E_AI | E_D16 | E_IX | E_FULL | E_MI | E_AW | E_AL,
    E_PCREL = E_PC16 | E_PCX | E_PCF | E_PCMI,
    E_DATA = E_DATAALT | E_PCREL | E_IMM,
    E_ALL = E_DATA | E_AN,
};
struct Ea {
    uint32_t kind;
    int reg;     // bits 2-0 of the opcode
    int field() const { // bits 5-0
        switch (kind) {
        case E_DN: return reg;
        case E_AN: return 0x08 | reg;
        case E_AI: return 0x10 | reg;
        case E_PI: return 0x18 | reg;
        case E_PD: return 0x20 | reg;
        case E_D16: return 0x28 | reg;
        case E_IX: case E_FULL: case E_MI: return 0x30 | reg;
        case E_AW: return 0x38;
        case E_AL: return 0x39;
        case E_PC16: return 0x3a;
        case E_PCX: case E_PCF: case E_PCMI: return 0x3b;
        default: return 0x3c;
        }
    }
};

// A place in the code that can change: the word at addr takes another valid value with ^ flip
struct Patch {
    uint32_t addr;
    uint16_t flip;
};

// What a seed prefers
struct Style {
    bool fpu, mmu, traces, bigLoops, locks;
    uint32_t pairs;      // percent of the instructions that are simple ones which go in pairs
    uint32_t idioms;     // percent: a register changes and is used for an address
    uint32_t fp;         // percent of FP instructions
    uint32_t system;     // percent of supervisor instructions in a supervisor's block
    uint32_t selfModify; // percent of changes of the code
    uint32_t walks;      // percent: a loop goes on in memory by a large step, for data or for subroutines
    uint32_t faulty;     // of 1000: instructions that take an exception
    uint32_t collide;    // percent of the blocks whose data are in the same sets of the caches or ATCs
    uint32_t misaligned; // percent of the data addresses
    uint32_t cacr[4], tc[4], itt[4], dtt[4], pcr[2];
};

class Program {
public:
    static const int BLOCKS = 24, SUBS = 8, ENTRIES = 32, MAX_PATCHES = 1024;
    Program(uint8_t* memory, Rng& random, const Style& style) : m(memory), r(random), st(style) {}

    uint32_t blockAt[BLOCKS], subAt[SUBS];
    uint16_t blockSr[BLOCKS];
    Patch patches[MAX_PATCHES];
    int patchCount = 0;

    void writeAll() {
        for (int i = 0; i < SUBS; i++) {
            subAt[i] = i == 0 ? (uint32_t)LOW_SUB : CODE + 0xc800 + (uint32_t)(i - 1) * 0x700;
            if (i) subAt[i] += r.below(0x200) * 2;
        }
        for (int i = 0; i < BLOCKS; i++) {
            blockAt[i] = CODE + 0x600 + (uint32_t)i * 0x800;
            blockAt[i] += r.below(0x1e0) * 2;
            blockSr[i] = r.pct(45) ? 0x2000 : 0;
            if (st.traces && r.one(4)) blockSr[i] |= 0x8000;
            if (r.one(6)) blockSr[i] |= 0x1000;
            if (r.one(3)) blockSr[i] |= (uint16_t)(r.below(8) << 8);
        }
        data();
        kernel();
        subDepth = 0;
        leaves();
        for (int i = SUBS - 1; i >= 0; i--) sub(i); // a subroutine calls only later ones
        for (int i = 0; i < BLOCKS; i++) block(i);
        shadow();
    }
    // Other code at the place of a block (between two slices)
    void rewriteBlock(int i) {
        int n = 0;
        for (int k = 0; k < patchCount; k++)
            if (patches[k].addr - blockAt[i] >= BLOCK_SIZE) patches[n++] = patches[k];
        patchCount = n;
        block(i);
    }
    static const uint32_t BLOCK_SIZE = 0x420;

    // The vectors, stubs and handlers: also to repair them
    void kernel() {
        for (uint32_t v = 0; v < 256; v++) {
            put32(m + 4 * v, STUBS + 16 * v);
            put32(m + VECTORS2 + 4 * v, STUBS + 16 * v);
        }
        put32(m, SSP_TOP);
        put32(m + VECTORS2, SSP_TOP);
        put32(m + 4, blockAt[0]);
        put32(m + VECTORS2 + 4, blockAt[0]);
        p = HANDLERS;
        const uint32_t go = p; // a new stack and frame, to the next entry
        w(0x4ff8), w(SSP_TOP);                          // lea SSP_TOP.w,sp
        w(0x2038), w(VARS);                             // move.l VARS.w,d0
        w(0x5080);                                      // addq.l #8,d0
        w(0x0280), l(8 * ENTRIES - 8);                  // andi.l #..,d0
        w(0x21c0), w(VARS);                             // move.l d0,VARS.w
        w(0x41f8), w(VARS + 0x100);                     // lea entries.w,a0
        w(0xd1c0);                                      // adda.l d0,a0
        w(0x4267);                                      // clr.w -(sp)
        w(0x2f28), w(4);                                // move.l 4(a0),-(sp)
        w(0x3f28), w(2);                                // move.w 2(a0),-(sp)
        w(0x4e73);                                      // rte
        const uint32_t goFrame = p; // the same in the frame that is there
        w(0x48e7), w(0x8080);                           // movem.l d0/a0,-(sp)
        w(0x2038), w(VARS);
        w(0x5080);
        w(0x0280), l(8 * ENTRIES - 8);
        w(0x21c0), w(VARS);
        w(0x41f0), w(0x01a0), w(VARS + 0x100);          // lea (entries.w,d0.w),a0
        w(0x3f68), w(2), w(8);                          // move.w 2(a0),8(sp)
        w(0x2f68), w(4), w(10);                         // move.l 4(a0),10(sp)
        w(0x4cdf), w(0x0101);                           // movem.l (sp)+,d0/a0
        w(0x4e73);
        const uint32_t retry = p; // three times again, then on
        w(0x5238), w(VARS + 5);                         // addq.b #1,counter.w
        w(0x0838), w(1), w(VARS + 5);                   // btst #1,counter.w
        w(0x6600), w(goFrame - p);                      // bne goFrame
        w(0x4e73);
        const uint32_t count = p; // an interrupt or TRAP: some work, and back
        w(0x52b8), w(VARS + 8);                         // addq.l #1,counter.w
        w(0x4e73);
        const uint32_t save = p;
        w(0x48e7), w(0xfffe);                           // movem.l d0-d7/a0-a6,-(sp)
        w(0x41f8), w(VARS + 0x20);                      // lea x.w,a0
        w(0x7007);                                      // moveq #7,d0
        w(0x5298);                                      // l: addq.l #1,(a0)+
        w(0x51c8), w(0xfffc);                           // dbf d0,l
        w(0x4cdf), w(0x7fff);                           // movem.l (sp)+,d0-d7/a0-a6
        w(0x4e73);
        const uint32_t trace = p; // back, but from time to time without the T bit
        w(0x5238), w(VARS + 12);
        w(0x6b02);                                      // bmi +2
        w(0x4e73);
        w(0x4238), w(VARS + 12);                        // clr.b
        w(0x0257), w(0x7fff);                           // andi.w #$7fff,(sp)
        w(0x4e73);
        const uint32_t fp = p; // an FP exception: a null frame clears it
        w(0x42a7);                                      // clr.l -(sp)
        w(0xf35f);                                      // frestore (sp)+
        w(0x6000), w(goFrame - p);
        const uint32_t fp2 = p; // the same by FSAVE and FRESTORE of its frame
        w(0xf327);                                      // fsave -(sp)
        w(0x3f7c), w(0x6000), w(2);                     // move.w #$6000,2(sp): idle
        w(0xf35f);
        w(0x4e73);                                      // the instruction again
        kernelEnd = p;
        for (uint32_t v = 0; v < 256; v++) {
            uint32_t to = r.one(3) ? go : goFrame;
            if (v == 2) to = r.one(4) ? goFrame : retry;
            if (v == 9) to = trace;
            if (v >= 24 && v < 48) to = r.one(3) ? save : count;
            if (v >= 48 && v <= 54) to = r.one(3) ? fp2 : fp;
            if (v >= 64) to = r.one(3) ? save : count;
            if (v == 47) to = go; // TRAP #15: the next entry
            p = STUBS + 16 * v;
            if (r.one(4)) w(0x4e71);
            w(0x6000), w(to - p);
        }
        for (int i = 0; i < ENTRIES; i++) {
            const int b = i < BLOCKS ? i : (int)r.below(BLOCKS);
            put32(m + VARS + 0x100 + 8 * i, blockSr[b]);
            put32(m + VARS + 0x104 + 8 * i, blockAt[b]);
        }
        put32(m + VARS, r.below(ENTRIES) * 8);
        pointers();
    }
    uint32_t kernelEnd = 0;

private:
    uint8_t* const m;
    Rng& r;
    const Style& st;
    uint32_t p = 0;       // where the next word goes
    uint32_t limit = 0;   // the end of the block
    bool super = false;
    int subDepth = 0;     // the number of the subroutine being written, or -1
    uint32_t dirtyA = 0;  // An without a valid address
    uint32_t dirtyD = 0;
    int narrow = 0;       // a block with few registers: more conflicts

    void w(uint32_t v) { put16(m + (p & (MEM - 1)), v), p += 2; }
    void l(uint32_t v) { w(v >> 16), w(v & 0xffff); }

    // ---- data ----

    uint32_t dataAddress(int align) {
        uint32_t a = DATA + 0x2000 + r.below(DATA_SIZE - 0x8000);
        a &= ~(uint32_t)(align - 1);
        const uint32_t where = r.below(100);
        if (where >= 85) a += where >= 92 ? 0x1000000 : 0x100000;
        return a;
    }
    void pointers() {
        for (uint32_t i = 0; i < 0x400; i += 4) put32(m + POINTERS + i, dataAddress(r.one(8) ? 1 : 4));
        for (uint32_t i = 0; i < SUBS; i++) put32(m + SUB_POINTERS + 4 * i, subAt[i]);
    }
    void data() {
        for (uint32_t a = DATA; a < DATA + DATA_SIZE; a += 4) {
            const uint32_t k = r.next();
            put32(m + a, (k & 3) < 2 ? DATA + 0x2000 + ((k >> 8) % (DATA_SIZE - 0x8000) & ~3u)
                                     : (k & 3) == 2 ? k >> 24 : k * 2654435761u);
        }
        for (uint32_t a = LOW_DATA; a < CODE; a += 4) put32(m + a, r.next());
        for (uint32_t a = FP_NUMBERS; a < FP_NUMBERS + 0x4000; a += 4) {
            const uint32_t v = r.next();
            put32(m + a, r.one(400) ? v : 0x3f800000u + (v & 0x80ffffff));
        }
        for (uint32_t a = FP_EXTENDED; a + 12 <= FP_NUMBERS; a += 12) {
            put32(m + a, 0x3fff0000u + (r.below(8) << 16));
            const uint32_t v = r.next();
            put32(m + a + 4, r.one(400) ? v : v | 0x80000000u);
            put32(m + a + 8, r.next());
        }
    }
    uint32_t leafAt = 0; // where in its 2 KB
    void leaves() {
        super = false;
        leafAt = r.below(0x7c) * 16;
        for (uint32_t a = LEAVES; a < LEAVES_END; a += 0x800) {
            p = a + leafAt;
            const uint32_t n = 1 + r.below(4);
            for (uint32_t i = 0; i < n; i++) {
                const int before = patchCount;
                quickie();
                if (!r.one(4)) patchCount = before;
            }
            w(0x4e75);
        }
    }
    void shadow() {
        memcpy(m + CODE + SHADOW, m + CODE, CODE_SIZE);
        for (int i = 0; i < patchCount; i++) {
            const uint32_t a = patches[i].addr;
            if (a - CODE >= CODE_SIZE || !r.one(2)) continue; // those of the leaves have no copy
            m[a + SHADOW] ^= (uint8_t)(patches[i].flip >> 8);
            m[a + SHADOW + 1] ^= (uint8_t)patches[i].flip;
        }
    }

    // ---- registers. D7 and D6 count loops, D4 and D5 stay small for an index, A6 points to the pointers ----

    int dn() {
        if (r.one(150)) return 6 + (int)r.below(2);
        if (r.one(12)) return 4 + (int)r.below(2);
        return (int)r.below(narrow ? 2 : 4);
    }
    int dsrc() { return (int)(narrow ? r.below(3) : r.below(8)); }
    int an() { // for an address
        for (int i = 0; i < 6; i++) {
            const int n = (int)r.below(narrow ? 3 : 6);
            if (!((dirtyA >> n) & 1) || r.one(20)) return n;
        }
        const int n = (int)r.below(6);
        leaData(n);
        return n;
    }
    int adst() { return (int)r.below(narrow ? 3 : 6); }
    void touchA(int n) { dirtyA |= 1u << n; }
    void touchD(int n) { dirtyD |= 1u << n; }

    uint32_t collideBase = 0;
    int loopPatches = 0; // patches before the loop being written
    uint32_t pickData() {
        uint32_t a;
        if (collideBase && r.pct(80)) {
            const uint32_t step = collideBase & 1 ? 0x800 : collideBase & 2 ? 0x10000 : 0x400;
            a = (collideBase & ~15u) + step * r.below(collideBase & 2 ? 5 : 12);
            a += r.below(16) * 4;
        } else {
            a = dataAddress(4);
        }
        if (r.one(12)) a = (a | 0xfff) - 7 + r.below(8); // the end of a page
        else if (r.pct(st.misaligned)) a += 1 + r.below(3);
        return a;
    }
    void leaData(int n) {
        const uint32_t a = pickData();
        switch (r.below(4)) {
        case 0: w(0x41f9 | n << 9), l(a); break;          // lea a.l,An
        case 1: w(0x207c | n << 9), l(a); break;          // movea.l #a,An
        case 2:
            if (r.one(20)) w(0x41fa | n << 9), w((r.below(0x400) - 0x200) & ~1u); // lea x(pc),An: writes to code
            else w(0x2078 | n << 9), w(POINTERS + 4 * r.below(0x100));            // movea.l x.w,An
            break;
        default: w(0x206e | n << 9), w(4 * r.below(0x80)); break; // movea.l x(a6),An
        }
        dirtyA &= ~(1u << n);
    }
    void tameD(int n) {
        switch (r.below(4)) {
        case 0: w(0x7000 | n << 9 | r.below(64)); break;           // moveq
        case 1: w(0x0280 | n), l(0x3e | r.below(2)); break;        // andi.l
        case 2: w(0x203c | n << 9), l(r.below(0x100)); break;      // move.l #
        default: w(0x4280 | n); break;                             // clr.l
        }
        dirtyD &= ~(1u << n);
    }

    // ---- effective addresses ----

    Ea ea(uint32_t kinds) {
        uint32_t set = kinds;
        if (r.pct(65) && (kinds & E_SIMPLE)) set = kinds & E_SIMPLE;
        int n = 0;
        for (uint32_t k = set; k; k &= k - 1) n++;
        int pick = (int)r.below((uint32_t)n);
        uint32_t k = set;
        while (pick--) k &= k - 1;
        k &= ~(k - 1);
        Ea e;
        e.kind = k;
        e.reg = k == E_DN ? dsrc() : k == E_AN ? (int)r.below(8) : 0;
        if (k == E_AI || k == E_PI || k == E_PD || k == E_D16 || k == E_IX || k == E_FULL || k == E_MI) e.reg = an();
        if (k == E_IX || k == E_FULL) indexReg(); // may write an instruction, so before the opcode
        if (k == E_D16 && r.one(6)) e.reg = 6;
        return e;
    }
    int ixReg = 4;
    void indexReg() {
        ixReg = 4 + (int)r.below(2);
        if (r.one(6)) ixReg = (int)r.below(6);
        if (r.one(25)) ixReg = 8 + (int)r.below(8);
        if (ixReg < 8 && ((dirtyD >> ixReg) & 1) && !r.one(12)) tameD(ixReg);
    }
    uint32_t ixBits() {
        uint32_t x = (uint32_t)ixReg << 12;
        if (r.one(2)) x |= 0x800;
        x |= r.below(4) << 9;
        return x;
    }
    // The extension words of e; size 1, 2, 4 or, for the FPU, 8 and 12
    void ext(const Ea& e, int size) {
        switch (e.kind) {
        case E_D16:
            if (e.reg == 6) { // the pointers
                w(4 * r.below(0x80));
                break;
            }
            w(r.one(4) ? r.below(0x400) - 0x200 : r.below(0x20) * (uint32_t)(size > 4 ? 4 : size));
            break;
        case E_IX: {
            uint32_t x = ixBits();
            x |= r.one(3) ? r.below(256) : r.below(16) * 4;
            w(x);
            break;
        }
        case E_FULL: {
            uint32_t x = ixBits() | 0x100;
            const uint32_t bd = 1 + r.below(3);
            x |= bd << 4;
            if (r.one(5)) x |= 0x40; // no index
            const bool noBase = bd == 3 && r.one(2);
            if (noBase) x |= 0x80;
            w(x);
            if (bd == 2) w(r.below(0x100) * 2);
            if (bd == 3) l(noBase ? pickData() : r.below(0x1000) * 2);
            break;
        }
        case E_MI: {
            // ([bd]), the index after it or none; bd is a pointer that stays valid. Or ([bd,An]) with any long word
            const bool any = r.one(12);
            uint32_t x = ixBits() | 0x100;
            const uint32_t od = 1 + r.below(3);
            const uint32_t at = POINTERS + 4 * r.below(0x100);
            const bool wide = r.one(2);
            x |= wide ? 0x30 : 0x20;
            if (!any) x |= 0x80;
            if (r.one(2)) x |= 0x40 | od;
            else x |= 4 | od;
            if (any) {
                w(x);
                if (wide) l(4 * r.below(0x40)); else w(4 * r.below(0x40));
            } else {
                w(x);
                if (wide) l(at); else w(at);
            }
            if (od == 2) w(r.below(0x40) * 2);
            if (od == 3) l(r.below(0x400) * 2);
            break;
        }
        case E_AW: {
            const uint32_t at = r.below(0xf00);
            w(LOW_DATA + (r.one(8) ? at : at & ~3u));
            break;
        }
        case E_AL: l(pickData()); break;
        case E_PC16: {
            const uint32_t d = r.below(0x400) - 0x200;
            w(r.one(6) ? d : d & ~3u);
            break;
        }
        case E_PCX: {
            const uint32_t x = ixBits(), d = r.below(0x80);
            w(x | d);
            break;
        }
        case E_PCF: {
            uint32_t x = ixBits() | 0x100;
            const uint32_t bd = 1 + r.below(3);
            x |= bd << 4;
            if (r.one(3)) x |= 0x40;
            w(x);
            if (bd == 2) w(r.below(0x100) * 2);
            if (bd == 3) l(r.below(0x800) * 2);
            break;
        }
        case E_PCMI: {
            uint32_t x = ixBits() | 0x130;
            const uint32_t od = 1 + r.below(3);
            x |= r.one(2) ? 0x40 | od : 4 | od;
            const uint32_t pc = p;
            w(x);
            l(POINTERS + 4 * r.below(0x100) - pc);
            if (od == 2) w(r.below(0x40) * 2);
            if (od == 3) l(r.below(0x400) * 2);
            break;
        }
        case E_IMM:
            if (size <= 2) {
                if (size == 2 && r.one(6)) patch(p, (uint16_t)(1u << r.below(16)));
                w(size == 1 ? r.below(256) : r.next() & 0xffff);
            } else {
                for (int i = 0; i < size; i += 4) {
                    if (r.one(6)) patch(p + 2, (uint16_t)(1u << r.below(16)));
                    if (size == 4 && r.one(2)) l(r.below(0x100));
                    else l(size > 4 && i == 0 ? 0x3ff00000u + (r.below(64) << 16) : r.next());
                }
            }
            break;
        default: break;
        }
    }
    void patch(uint32_t addr, uint16_t flip) {
        if (patchCount < MAX_PATCHES) patches[patchCount] = Patch{addr, flip}, patchCount++;
        else patches[r.below(MAX_PATCHES)] = Patch{addr, flip};
    }

    // ---- instructions ----

    // op | the effective address, then its extension words
    void op(uint32_t code, const Ea& e, int size) {
        w(code | (uint32_t)e.field());
        ext(e, size);
        if (e.kind == E_PI && r.one(30)) touchA(e.reg);
    }
    int size3() { return 1 << r.below(3); }
    static uint32_t sizeBits(int size) { return size == 1 ? 0u : size == 2 ? 0x40u : 0x80u; }

    void move(uint32_t from, uint32_t to) {
        const int size = size3();
        if (size == 1) from &= ~E_AN;
        const Ea d = ea(to);
        const int ix = ixReg;
        const Ea s = ea(from);
        const uint32_t reg = (uint32_t)d.field() & 7, mode = (uint32_t)d.field() >> 3;
        w((size == 1 ? 0x1000u : size == 2 ? 0x3000u : 0x2000u) | reg << 9 | mode << 6 | (uint32_t)s.field());
        ext(s, size);
        if (d.kind == E_IX || d.kind == E_FULL) ixReg = ix;
        ext(d, size);
        if (d.kind == E_DN) touchD(d.reg);
    }
    int destD(Ea& e) { // a destination Dn is not a loop's counter
        if (e.kind == E_DN) {
            e.reg = dn();
            touchD(e.reg);
        }
        return e.reg;
    }

    void simple() { // most of them can go in pairs (ESS)
        const uint32_t start = p;
        switch (r.below(20)) {
        case 0: case 1: move(E_ALL, E_DATAALT); break;
        case 2: { // to Dn
            const int size = size3();
            const Ea s = ea(size == 1 ? E_DATA : E_ALL);
            const int d = dn();
            op((size == 1 ? 0x1000u : size == 2 ? 0x3000u : 0x2000u) | (uint32_t)d << 9, s, size);
            touchD(d);
            break;
        }
        case 3: { // moveq
            const int d = dn();
            w(0x7000 | d << 9 | r.below(256));
            touchD(d);
            patch(start, (uint16_t)(1u << r.below(8)));
            break;
        }
        case 4: case 5: { // addq, subq
            const int size = size3();
            Ea e = ea(size == 1 ? E_DATAALT : E_DATAALT | E_AN);
            destD(e);
            if (e.kind == E_AN) e.reg = adst();
            const uint32_t at = p, n = r.below(8), sub = r.below(2);
            op(0x5000 | n << 9 | sub << 8 | sizeBits(size), e, size);
            patch(at, 0x100);
            break;
        }
        case 6: case 7: case 8: { // add, sub, and, or, cmp <ea>,Dn
            static const uint16_t ops[5] = {0xd000, 0x9000, 0xc000, 0x8000, 0xb000};
            const uint32_t code = ops[r.below(5)];
            const int size = size3();
            const Ea e = ea((size > 1 && code != 0xc000 && code != 0x8000) ? E_ALL : E_DATA);
            const int d = dn();
            const uint32_t at = p;
            op(code | (uint32_t)d << 9 | sizeBits(size), e, size);
            if (code != 0xb000) touchD(d);
            if (code == 0xd000 || code == 0x9000) patch(at, 0x4000);
            break;
        }
        case 9: { // add, sub, and, or, eor Dn,<ea>
            static const uint16_t ops[5] = {0xd100, 0x9100, 0xc100, 0x8100, 0xb100};
            const uint32_t code = ops[r.below(5)];
            const int size = size3();
            const int s = dsrc();
            Ea e = ea(code == 0xb100 ? E_DATAALT : E_MEMALT);
            destD(e);
            op(code | (uint32_t)s << 9 | sizeBits(size), e, size);
            break;
        }
        case 10: { // adda, suba, cmpa
            static const uint16_t ops[3] = {0xd0c0, 0x90c0, 0xb0c0};
            const uint32_t code = ops[r.below(3)];
            const bool lng = r.one(2);
            const Ea e = ea(E_ALL);
            const int d = adst();
            op(code | (uint32_t)d << 9 | (lng ? 0x100 : 0), e, lng ? 4 : 2);
            if (code != 0xb0c0) touchA(d);
            break;
        }
        case 11: { // movea
            const bool lng = !r.one(4);
            const int d = adst();
            if (lng && r.one(2)) {
                w(0x206e | d << 9), w(4 * r.below(0x80)); // a valid pointer
                dirtyA &= ~(1u << d);
                break;
            }
            const Ea e = ea(E_ALL);
            op((lng ? 0x2040u : 0x3040u) | (uint32_t)d << 9, e, lng ? 4 : 2);
            touchA(d);
            break;
        }
        case 12: case 13: { // with an immediate
            static const uint16_t ops[6] = {0x0000, 0x0200, 0x0400, 0x0600, 0x0a00, 0x0c00};
            const uint32_t code = ops[r.below(6)];
            const int size = size3();
            Ea e = ea(code == 0x0c00 ? E_DATAALT | E_PCREL : E_DATAALT);
            destD(e);
            const uint32_t at = p;
            w(code | sizeBits(size) | (uint32_t)e.field());
            Ea i;
            i.kind = E_IMM, i.reg = 0;
            ext(i, size);
            ext(e, size);
            if (code == 0x0400 || code == 0x0600) patch(at, 0x0200);
            break;
        }
        case 14: { // clr, neg, not, tst
            static const uint16_t ops[4] = {0x4200, 0x4400, 0x4600, 0x4a00};
            const uint32_t code = ops[r.below(4)];
            const int size = size3();
            Ea e = ea(code == 0x4a00 ? (size == 1 ? E_DATA : E_ALL) : E_DATAALT);
            if (code != 0x4a00) destD(e);
            const uint32_t at = p;
            op(code | sizeBits(size), e, size);
            if (code == 0x4400 || code == 0x4600) patch(at, 0x0200);
            break;
        }
        case 15: { // ext, extb
            static const uint16_t ops[3] = {0x4880, 0x48c0, 0x49c0};
            const uint32_t code = ops[r.below(3)];
            const int d = dn();
            w(code | d);
            break;
        }
        case 16: { // lea
            const Ea e = ea(E_CONTROL);
            const int d = adst();
            op(0x41c0 | (uint32_t)d << 9, e, 4);
            if (e.kind == E_IX || e.kind == E_PCX || e.kind == E_MI) touchA(d);
            else dirtyA &= ~(1u << d);
            break;
        }
        case 17: case 18: { // shifts of a register
            const int d = dn();
            uint32_t code = 0xe000 | r.below(8) << 9;
            code |= r.below(3) << 6;
            code |= r.below(8) << 3; // the type and whether the count is in Dn
            code |= r.below(2) << 8;
            w(code | (uint32_t)d);
            touchD(d);
            patch(start, 0x100);
            break;
        }
        default: { // shifts of memory
            uint32_t code = 0xe0c0 | r.below(4) << 9;
            code |= r.below(2) << 8;
            const Ea e = ea(E_MEMALT);
            op(code, e, 2);
            break;
        }
        }
    }

    void other() {
        switch (r.below(32)) {
        case 0: { // btst, bchg, bclr, bset Dn
            const uint32_t k = r.below(4);
            const int s = dsrc();
            Ea e = ea(k == 0 ? E_DATA : E_DATAALT);
            if (k) destD(e);
            op(0x0100 | (uint32_t)s << 9 | k << 6, e, 1);
            break;
        }
        case 1: { // the same with a number
            const uint32_t k = r.below(4);
            Ea e = ea(k == 0 ? E_DATAALT | E_PCREL : E_DATAALT);
            if (k) destD(e);
            w(0x0800 | k << 6 | (uint32_t)e.field());
            w(r.below(32));
            ext(e, 1);
            break;
        }
        case 2: { // Scc
            Ea e = ea(E_DATAALT);
            destD(e);
            op(0x50c0 | r.below(16) << 8, e, 1);
            break;
        }
        case 3: { // negx, nbcd, move from SR (supervisor) and CCR
            const uint32_t k = r.below(4);
            Ea e = ea(E_DATAALT);
            destD(e);
            const int size = size3();
            if (k < 2) op(0x4000 | sizeBits(size), e, size);
            else if (k == 2) op(0x4800, e, 1);
            else op(super ? 0x40c0 : 0x42c0, e, 2);
            break;
        }
        case 4: case 5: { // addx, subx, abcd, sbcd, cmpm, pack, unpk
            static const uint16_t ops[7] = {0xd100, 0x9100, 0xc100, 0x8100, 0xb108, 0x8140, 0x8180};
            const uint32_t k = r.below(7);
            const bool memory = r.one(2) || k == 4;
            uint32_t code = ops[k];
            if (k < 2 || k == 4) code |= r.below(3) << 6;
            int x, y;
            if (memory) x = an(), y = an(), code |= 8;
            else x = dn(), y = dsrc(), touchD(x);
            w(code | (uint32_t)x << 9 | (uint32_t)y);
            if (k >= 5) w(r.below(0x40));
            break;
        }
        case 6: { // exg, swap
            const uint32_t k = r.below(4);
            const int x = (int)r.below(4), y = (int)r.below(4);
            if (k == 0) w(0xc140 | x << 9 | y);
            else if (k == 1) w(0xc148 | x << 9 | y), dirtyA |= 15;
            else if (k == 2 && r.one(3)) w(0xc188 | x << 9 | y), touchA(y);
            else w(0x4840 | x);
            touchD(x), touchD(y);
            break;
        }
        case 7: case 8: { // mulu.w, muls.w, mul.l
            const Ea e = ea(E_DATA);
            const int d = dn();
            const uint32_t k = r.below(4);
            if (k < 2) {
                op((k ? 0xc1c0u : 0xc0c0u) | (uint32_t)d << 9, e, 2);
            } else {
                w(0x4c00 | (uint32_t)e.field());
                uint32_t x = (uint32_t)d << 12 | r.below(8);
                if (k == 3) x |= 0x800;
                w(x);
                ext(e, 4);
            }
            touchD(d);
            break;
        }
        case 9: case 10: { // divu.w, divs.w, div.l, most of them by something else than 0
            const int d = dn(), q = (int)r.below(4);
            const uint32_t k = r.below(4);
            Ea e = ea(E_DATA);
            if (!faulty(8)) {
                if (r.one(2)) {
                    e.kind = E_DN, e.reg = q;
                    w(k < 2 ? 0x0040 | q : 0x0080 | q);
                    if (k >= 2) l(1u << r.below(20)); else w(1u << r.below(15));
                } else {
                    e.kind = E_IMM;
                }
            }
            if (k < 2) {
                w((k ? 0x81c0u : 0x80c0u) | (uint32_t)d << 9 | (uint32_t)e.field());
                if (e.kind == E_IMM) w(1 + r.below(0x7ff)); else ext(e, 2);
            } else {
                w(0x4c40 | (uint32_t)e.field());
                const int rest = dn();
                w((uint32_t)d << 12 | (k == 3 ? 0x800u : 0) | (uint32_t)rest);
                touchD(rest);
                if (e.kind == E_IMM) l(1 + r.below(0xffffff)); else ext(e, 4);
            }
            touchD(d);
            break;
        }
        case 11: case 12: case 13: { // bit fields
            const uint32_t k = r.below(8);
            const Ea e = ea(k == 0 || k == 1 || k == 3 || k == 5 ? E_DN | E_CONTROL : E_DN | E_CTLALT);
            Ea to = e;
            if (k != 0 && k != 1 && k != 3 && k != 5) destD(to);
            const int d = dn();
            uint32_t x = (uint32_t)d << 12;
            if (r.one(4)) x |= 0x800 | (4 + r.below(2)) << 6; // the offset in D4 or D5
            else x |= r.below(32) << 6;
            if (r.one(5)) x |= 0x20 | r.below(4);
            else x |= r.below(32);
            w(0xe8c0 | k << 8 | (uint32_t)to.field());
            w(x);
            ext(to, 4);
            if (k == 1 || k == 3 || k == 5) touchD(d);
            break;
        }
        case 14: case 15: { // movem to memory
            const Ea e = ea(E_CTLALT | E_PD);
            const bool lng = r.one(2);
            w(0x4880 | (lng ? 0x40 : 0) | (uint32_t)e.field());
            w(mask(false));
            ext(e, 4);
            break;
        }
        case 16: { // movem to registers
            const Ea e = ea(E_CONTROL | E_PI);
            const bool lng = r.one(2);
            const uint32_t list = mask(true);
            w(0x4c80 | (lng ? 0x40 : 0) | (uint32_t)e.field());
            w(list);
            ext(e, 4);
            dirtyD |= list & 0xff;
            dirtyA |= list >> 8;
            break;
        }
        case 17: { // link, unlk
            const int a = 5;
            if (r.one(3)) w(0x4808 | a), l(0u - 4 * r.below(16));
            else w(0x4e50 | a), w(0u - 4 * r.below(16));
            const uint32_t n = r.below(3);
            for (uint32_t i = 0; i < n; i++) quickie();
            w(0x4e58 | a);
            dirtyA |= 1u << a;
            break;
        }
        case 18: { // pea, and the stack back
            const Ea e = ea(E_CONTROL);
            op(0x4840, e, 4);
            const uint32_t k = r.below(4);
            if (k == 0) w(0x588f);                       // addq.l #4,sp
            else if (k == 1) w(0x4fef), w(4);            // lea 4(sp),sp
            else if (k == 2) w(0x201f | dn() << 9);      // move.l (sp)+,Dn
            else w(0xdffc), l(4);                        // adda.l #4,sp
            break;
        }
        case 19: { // to CCR
            const uint32_t k = r.below(4);
            if (k == 0) {
                const Ea e = ea(E_DATA);
                op(0x44c0, e, 2);
            } else {
                w(k == 1 ? 0x003c : k == 2 ? 0x023c : 0x0a3c);
                w(r.below(32));
            }
            break;
        }
        case 20: case 21: { // cas
            const uint32_t k = r.below(3);
            const int size = 1 << k;
            const int a = adst();
            uint32_t to = pickData();
            if (!faulty(10)) to &= ~(uint32_t)(size - 1);
            w(0x207c | a << 9), l(to);
            dirtyA &= ~(1u << a);
            if (r.one(3)) {
                const uint32_t du = r.below(8) << 6, dc = (uint32_t)dn();
                w(0x08c0 | (k + 1) << 9 | 0x39), w(du | dc), l(to);
            } else {
                static const uint8_t modes[4] = {0x10, 0x18, 0x20, 0x28};
                const uint32_t mode = modes[r.below(4)];
                w(0x08c0 | (k + 1) << 9 | mode | (uint32_t)a);
                const uint32_t du = r.below(8) << 6;
                w(du | (uint32_t)dn());
                if (mode == 0x28) w(r.below(32) * 4);
            }
            break;
        }
        case 22: { // tas, eor to Dn
            if (r.one(2)) {
                const int d = dn(), from = dsrc(), size = size3();
                w(0xb100 | (uint32_t)from << 9 | sizeBits(size) | (uint32_t)d);
                touchD(d);
                break;
            }
            Ea e = ea(E_DATAALT);
            destD(e);
            op(0x4ac0, e, 1);
            break;
        }
        case 23: { // chk, trapcc, trapv
            const uint32_t k = r.below(4);
            if (k < 2) {
                if (faulty(6)) {
                    const Ea e = ea(E_DATA);
                    op((k ? 0x4180u : 0x4100u) | (uint32_t)dsrc() << 9, e, k ? 2 : 4);
                } else {
                    w(0x7000 | (r.one(3) ? 0 : r.below(100))); // moveq, chk #
                    dirtyD &= ~1u;
                    if (k) w(0x41bc), w(0x7f);
                    else w(0x413c), l(0x7f);
                }
            } else if (k == 2) {
                const uint32_t cc = faulty(6) ? r.below(16) : 1; // trapf
                const uint32_t form = 2 + r.below(3);
                w(0x50f8 | cc << 8 | form);
                if (form == 2) w(r.next() & 0xffff);
                if (form == 3) l(r.next());
            } else {
                if (faulty(20)) w(0x003c), w(2); // V
                else w(0x023c), w(0x1d);
                w(0x4e76);
            }
            break;
        }
        case 24: case 25: { // move16
            const int a = an(), b = an();
            const uint32_t k = r.below(5);
            if (k == 0) w(0xf620 | a), w(0x8000 | b << 12);
            else w(0xf600 | (k - 1) << 3 | a), l(pickData());
            break;
        }
        case 26: w(0x4e71); break;
        case 27: w(0x4acc); break; // pulse
        case 28: w(0x4e40 | r.below(15)); break; // trap
        default: idiom(); break;
        }
    }
    uint32_t mask(bool load) {
        uint32_t v = r.next() & r.next() & 0xffff;
        if (load) v &= 0x0f0f & ~(r.one(4) ? 0u : 0x0f00u);
        if (r.one(6)) v = load ? 0x000f : 0xffff;
        if (r.one(30)) v = 0;
        return v;
    }
    bool faulty(uint32_t more) { return r.below(1000) < st.faulty * more; }
    void quickie() { // one word
        const uint32_t at = p;
        const int d = (int)r.below(4);
        switch (r.below(5)) {
        case 0: w(0x5280 | d); patch(at, 0x100); break;
        case 1: w(0x7000 | d << 9 | r.below(64)); break;
        case 2: w(0xd080 | d << 9 | r.below(6)); patch(at, 0x4000); break;
        case 3: w(0x4640 | d); patch(at, 0x0200); break;
        default: // one word that becomes the first of two
            w(0x5240 | d);
            patch(at, (uint16_t)(0x5240 ^ 0x0640));
            w(0x5280 | (3 - d));
            break;
        }
        touchD(d);
    }

    // A register changes, and the next instruction or the one after it uses it for an address, or as an operand
    void idiom() {
        const bool data = r.one(2);
        const int a = adst(), x = 4 + (int)r.below(2);
        if (data) {
            if ((dirtyD >> x) & 1) tameD(x);
            switch (r.below(11)) {
            case 0: w(0x7000 | x << 9 | r.below(64)); break;
            case 1: w(0x203c | x << 9), l(r.below(256)); break;
            case 2: w(0x4280 | x); break;
            case 3: w(0x5280 | x); break;
            case 4: w(0x0280 | x), l(0x3f); break;
            case 5: w(0xe288 | x); break;                    // lsr.l #1
            case 6: w(0x0240 | x), w(0x3f); break;
            case 7: w(0x48c0 | x); break;                    // ext.l
            case 8: w(0x2000 | x << 9 | (9 - x)); break;     // move.l the other one
            case 9: w(0xc0fc | x << 9), w(1 + r.below(3)); break; // mulu.w
            default: w(0xe9c0), w((uint32_t)x << 12 | 26 << 6 | 6); break;  // bfextu
            }
            dirtyD &= ~(1u << x);
        } else {
            const uint32_t v = pickData();
            switch (r.below(10)) {
            case 0: w(0x207c | a << 9), l(v); break;         // movea.l #
            case 1: w(0x41f9 | a << 9), l(v); break;         // lea
            case 2: w(0x206e | a << 9), w(4 * r.below(0x80)); break; // movea.l (mem)
            case 3: w(0x2078 | a << 9), w(POINTERS + 4 * r.below(0x100)); break;
            case 4: w(0x41f9 | a << 9), l(v), w(0x5888 | a); break;  // addq.l #4
            case 5: w(0x41f9 | a << 9), l(v), w(0xd0fc | a << 9), w(r.below(64) * 2); break; // adda.w #
            case 6: w(0x41f9 | a << 9), l(v), w(0x4a98 | a); break;  // tst.l (An)+
            case 7: w(0x2040 | a << 9 | 8 | (uint32_t)an()); break;  // movea.l Am,An
            case 8: w(0x41f9 | a << 9), l(v), w(0x91fc | a << 9), l(4); break; // suba.l #
            default: w(0x41f9 | a << 9), l(v), w(0xd1c0 | a << 9 | (uint32_t)x); break; // adda.l Dn: slow
            }
            dirtyA &= ~(1u << a);
        }
        if (r.one(4)) quickie();
        // the use
        const int b = data ? an() : a;
        const int d = (int)r.below(4);
        const uint32_t to = (uint32_t)d << 9;
        const uint32_t scale = r.below(8) << 9; // .W or .L, *1 to *8
        switch (r.below(9)) {
        case 0: w(0x2030 | to | b), w((uint32_t)x << 12 | scale | r.below(64)); break;           // move.l (d8,An,Xi)
        case 1: w(0x2180 | (uint32_t)b << 9 | d), w((uint32_t)x << 12 | scale | r.below(64)); break;
        case 2: { // lea
            const int n = adst();
            w(0x41f0 | (uint32_t)n << 9 | b), w((uint32_t)x << 12 | scale);
            touchA(n);
            break;
        }
        case 3: { // add.l (bd,An,Xi), move.w Dn,(bd,An,Xi) or lea, full: at times without the index or the base register
            const bool free = r.one(3);
            const uint32_t bd = free ? 3 : 1 + r.below(3), other = free ? 0x80 : r.one(4) ? 0x40 : 0;
            const uint32_t full = (uint32_t)x << 12 | scale | 0x100 | bd << 4 | other;
            switch (r.below(4)) {
            case 0: w(0x3180 | (uint32_t)b << 9 | d), w(full); break;
            case 1: w(0x1030 | to | b), w(full); break;
            case 2: w(0x4a30 | b), w(full); break;
            default: w(0xd0b0 | to | b), w(full); break;
            }
            if (bd == 2) w(2 * r.below(32));
            if (bd == 3) l(free ? pickData() : 2 * r.below(32));
            break;
        }
        case 4: w(0x2018 | to | b); break;
        case 5: w(0x2020 | to | b); break;
        case 6: w(0x2028 | to | b), w(4 * r.below(16)); break;
        case 7: w(0x2080 | (uint32_t)b << 9 | d); break;
        default: w(0xd080 | to | (data ? x : 8 | a)); break; // an operand, not an address
        }
        touchD(d);
        if (r.one(3)) quickie();
    }
    // The next place in memory, by a step that keeps to the same sets of a cache or an ATC. D3 has the distance. For
    // subroutines, each at the same place of its 2 KB
    void walk() {
        static const uint32_t steps[8] = {0x800, 0x800, 0x810, 0x400, 0x1000, 0x10000, 0x10800, 0x2000};
        const uint32_t by = steps[r.below(8)], view = r.below(6);
        const uint32_t at = view == 0 ? 0x100000 : view == 1 ? 0x1000000 : 0;
        const int a = adst(), d = (int)r.below(3);
        const bool code = r.one(3);
        w(0x0683), l(code && by & 0x7ff ? 0x800 : by);                    // addi.l #,d3
        w(0x0283), l(code ? 0x3f800 : 0x3fffc);                           // andi.l #,d3
        w(0x41f9 | a << 9), l(at + (code ? LEAVES + leafAt : (uint32_t)DATA)); // lea a.l,An
        if (code) {
            w(0x4eb0 | a), w(0x3800); // jsr (An,d3.l)
            for (int i = 0; i < 4; i++) touchD(i);
            return;
        }
        const uint32_t n = 1 + r.below(2);
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t x = 0x3800 | r.below(32) * 4;
            switch (r.below(8)) {
            case 0: case 1: w(0x2030 | d << 9 | a), w(x); break;           // move.l (d8,An,d3.l),Dn
            case 2: case 3: w(0x2180 | (uint32_t)a << 9 | d), w(x); break; // move.l Dn,(...)
            case 4: w(0xd1b0 | d << 9 | a), w(x); break;                   // add.l Dn,(...)
            case 5: w(0x4230 | a), w(x | 1); break;                        // clr.b
            case 6: w(0x48f0 | a), w(0x0307), w(x); break;                 // movem.l d0-d2/a0-a1,(...)
            default: w(0x5270 | a), w(x | 2); break;                       // addq.w
            }
        }
        touchD(d);
    }
    // Two instructions on either side of a dispatch test
    void pair() {
        const int d = (int)r.below(4), e = (int)r.below(4), a = an(), b = an();
        switch (r.below(12)) {
        case 0: w(0x2010 | d << 9 | a), w(0x2010 | e << 9 | b); break;             // two memory operands
        case 1: w(0x2000 | d << 9 | e), w(0xd080 | (3 - d) << 9 | d); break;       // MOVE.L to Rx, then used
        case 2: w(0x3000 | d << 9 | e), w(0xd080 | (3 - d) << 9 | d); break;       // MOVE.W: not
        case 3: w(0xd080 | d << 9 | e), w(0x2080 | b << 9 | d); break;             // <op>.L to Dx, MOVE.L Dx,<mem>
        case 4: w(0xd040 | d << 9 | e), w(0x2080 | b << 9 | d); break;             // <op>.W: not
        case 5: w(0x2010 | d << 9 | a), w(0x5280 | e); break;
        case 6: w(0x5280 | e), w(0x2010 | d << 9 | a); break;
        case 7: w(0x5280 | d), w(0x203a | e << 9), w(r.below(64) * 2); break;      // a PC-relative second one
        case 8: w(0x2018 | d << 9 | a), w(0xd088 | e << 9 | a); break;             // (An)+, then An as an operand
        case 9: w(0x5280 | d), w(0x4240 | e), w(0x4640 | (3 - e)); break;          // three simple ones
        case 10: w(0x54c0 | d), w(0x5280 | e); break;                              // Scc allows one beside it
        default: w(0x4840 | d), w(0x5280 | e); break;                              // SWAP does not
        }
        for (int i = 0; i < 4; i++) touchD(i);
    }

    void fp() {
        const uint32_t k = r.below(16);
        const uint32_t from = r.below(8), to = r.below(8) << 7;
        static const uint8_t ops[27] = {0x00, 0x22, 0x23, 0x28, 0x20, 0x38, 0x3a, 0x18, 0x1a, 0x01, 0x03, 0x04, 0x24, 0x27,
                                        0x40, 0x44, 0x62, 0x66, 0x63, 0x67, 0x68, 0x6c, 0x60, 0x64, 0x58, 0x5c, 0x41};
        const uint32_t code = ops[r.below(27)];
        if (k < 6) {
            w(0xf200), w(from << 10 | to | code);
        } else if (k < 11) {
            static const uint8_t formats[5] = {0, 1, 4, 5, 6};
            const uint32_t f = r.one(10) ? 2 : formats[r.below(5)];
            const int size = f == 6 ? 1 : f == 4 ? 2 : f == 5 ? 8 : f == 2 ? 12 : 4;
            // Mostly numbers, not any long word: that would often be a denormalized one, vector 55
            const bool real = f == 1 || f == 2 || f == 5;
            Ea e;
            if (real && !r.one(25)) {
                const uint32_t at = f == 2 ? FP_EXTENDED + 12 * r.below(0x140) : FP_NUMBERS + 4 * r.below(0xf00);
                static const uint32_t kinds[6] = {E_AI, E_PI, E_PD, E_D16, E_AL, E_IMM};
                e.kind = kinds[r.below(f == 2 ? 5 : 6)], e.reg = adst();
                if (e.kind != E_IMM && e.kind != E_AL) w(0x41f9 | e.reg << 9), l(at), dirtyA &= ~(1u << e.reg);
                w(0xf200 | (uint32_t)e.field());
                w(0x4000 | f << 10 | to | code);
                if (e.kind == E_IMM && f == 1) l(0x3f800000u + (r.below(64) << 20));
                else if (e.kind == E_AL) l(at);
                else if (e.kind == E_D16) w(size * r.below(8));
                else ext(e, size);
            } else {
                uint32_t kinds = E_DATA & ~(size > 4 ? E_DN : 0u);
                if (size == 12) kinds &= ~E_IMM;
                e = ea(kinds);
                w(0xf200 | (uint32_t)e.field());
                w(0x4000 | f << 10 | to | code);
                ext(e, size);
            }
        } else if (k < 13) { // to memory or Dn
            static const uint8_t formats[5] = {0, 1, 4, 5, 6};
            const uint32_t f = r.one(5) ? 2 : formats[r.below(5)];
            const int size = f == 6 ? 1 : f == 4 ? 2 : f == 5 ? 8 : f == 2 ? 12 : 4;
            Ea e = ea(size > 4 ? E_MEMALT : E_DATAALT);
            destD(e);
            w(0xf200 | (uint32_t)e.field());
            w(0x6000 | f << 10 | to);
            ext(e, size);
        } else if (k == 13) { // fmovem of FP registers
            const bool store = r.one(2);
            const uint32_t list = r.next() & r.next() & 0xff;
            if (!store && !r.one(25)) { // numbers that no instruction leaves to software
                const int a = adst();
                w(0x41f9 | a << 9), l(FP_EXTENDED + 12 * r.below(0x140));
                w(0xf210 | (r.one(2) ? 8 : 0) | (uint32_t)a), w(0xd000 | list);
                dirtyA &= ~(1u << a);
                return;
            }
            const Ea e = ea(store ? E_CTLALT | E_PD : E_CONTROL | E_PI);
            w(0xf200 | (uint32_t)e.field());
            w((store ? 0xe000 : 0xc000) | (e.kind == E_PD ? 0 : 0x1000u) | list);
            ext(e, 12);
        } else if (k == 14) { // control registers
            const bool store = !r.one(4);
            const uint32_t list = store ? 1 + r.below(7) : 1;
            if (store) {
                Ea e = ea(E_MEMALT);
                w(0xf200 | (uint32_t)e.field());
                w(0xa000 | list << 10);
                ext(e, 4);
            } else if (r.one(6)) {
                w(0xf23c), w(0x9000), l(r.one(3) ? r.below(256) << 8 : r.below(16) << 4); // FPCR
            } else {
                w(0xf23c), w(0x8400), l(r.next()); // FPIAR
            }
        } else if (r.one(3)) { // FBcc
            w(0xf280 | r.below(16));
            w(r.one(2) ? 2 : 4);
            w(0x5280 | r.below(4));
        } else if (super) {
            w(0xf327), w(0xf35f); // fsave -(sp), frestore (sp)+
        } else {
            w(0xf280), w(0); // fnop
        }
    }

    void unimplemented() {
        const uint32_t x = r.below(8), y = r.below(8);
        switch (r.below(28)) {
        case 0: w(0x0108 | x << 9 | y), w(r.below(64)); break;                                  // movep
        case 1: w(0x02d0 | (uint32_t)an()), w(r.below(16) << 12 | 0x800); break;                // chk2
        case 2: w(0x4c00 | r.below(8)), w(0x0400 | x << 12 | y); break;                         // mulu.l, 64 bits
        case 3: w(0x4c40 | r.below(8)), w(0x0c00 | x << 12 | y); break;
        case 4: w(0x0efc), l(0x80409081); break;                                                // cas2
        case 5: w(0x4afc); break;
        case 6: w(0xa000 | r.below(0x1000)); break;
        case 7: w(0xf000 | r.below(0x1000)); break;
        case 8: w(0xf200), w(0x0e | r.below(16) << 7); break;                                   // fsin
        case 9: w(0xf200), w(0x5c00 | r.below(64)); break;                                      // fmovecr
        case 10: w(0x4848 | r.below(8)); break;                                                 // bkpt
        case 11: w(0x46c0 | r.below(8)); break;                                                 // move to SR
        case 12: w(0x4ac8); break;                                                              // halt
        case 13: w(0x4ef9), l(CODE + 2 * r.below(0x4000) + 1); break;                           // an odd target
        case 14: w(r.next() & 0xffff); break;
        case 15: w(0x4e7a), w(0x0003); break;                                                   // movec: privileged
        case 16: w(0x80fc | (x & 3) << 9 | r.below(2) << 8), w(0); break;                       // divu, divs by 0
        case 17: w(0xf23c), w(0x4800 | x << 7 | 0x22), l(0x40000000), l(r.next()), l(0); break;  // fadd.x #
        case 18: w(0xf210 | (uint32_t)an()), w((r.one(2) ? 0xd800 : 0xf800) | (y & 3) << 4); break; // fmovem.x, a list in Dn
        case 19: // divs.l, $80000000 / -1: too large
            w(0x7000 | x << 9 | 0xff), w(0x203c | ((x + 1) & 7) << 9), l(0x80000000u);
            w(0x4c40 | x), w(((x + 1) & 7) << 12 | 0x800 | ((x + 1) & 7));
            break;
        case 20: w(0xf2c0 | r.below(16)), l(r.one(2) ? 4 : 6), w(0x5280); break;                 // fbcc.l
        case 21: w(0xf248 | y), w(r.below(32)), w(2); break;                                     // fdbcc
        case 22: { // ftrapcc
            const uint32_t form = 2 + r.below(3);
            w(0xf278 | form), w(r.below(32));
            if (form == 2) w(r.next() & 0xffff);
            if (form == 3) l(r.next());
            break;
        }
        case 23: // frestore of a frame that is none
            w(0x42a7), w(0x42a7), w(0x2f3c), l(r.next()), w(0xf35f);
            break;
        case 24: w(0xf800), w(0x01c0), w(r.one(2) ? 0x2000 : 0x0000); break; // lpstop: privileged, or a wrong SR
        default: fpException(); break;
        }
    }
    // One of the exceptions of FP arithmetic is enabled and comes (vectors 48 to 54), mostly
    void fpException() {
        static const uint32_t enable[7] = {0x8000, 0x4000, 0x2000, 0x1000, 0x0800, 0x0400, 0x0200};
        const uint32_t k = r.below(7), d = r.below(8) << 7;
        w(0xf23c), w(0x9000), l(enable[k] | r.below(16) << 4); // fmove.l #,fpcr
        if (r.one(3)) simple();
        const auto load = [&](uint32_t v) { w(0xf23c), w(0x4400 | d), l(v); }; // fmove.s #,FPn
        switch (k) {
        case 0: load(0x7fc00000), w(0xf290 | r.below(16)), w(2), w(0x4e71); break; // BSUN: a NaN, FBcc
        case 1: load(0x7f800001); break;                                           // SNAN
        case 2: load(0x7f800000), w(0xf23c), w(0x4428 | d), l(0x7f800000); break;  // OPERR: infinity - infinity
        case 3: load(0x7f000000), w(0xf239), w(0x6400 | d), l(DATA + 4 * r.below(0x100));
            load(0x7f000000), w(0xf23c), w(0x4463 | d), l(0x7f000000); break; // OVFL: fsmul.s
        case 4: load(0x00800000), w(0xf23c), w(0x4463 | d), l(0x00800000); break;  // UNFL
        case 5: load(0x3f800000), w(0xf23c), w(0x4420 | d), l(0); break;           // DZ: fdiv.s
        default: load(0x3f800000), w(0xf23c), w(0x4420 | d), l(0x40400000); break; // INEX2: 1 / 3
        }
        if (r.one(2)) simple();
        w(r.one(3) ? 0xf280 : 0xf200), w(0); // FNOP or FMOVE: here it is taken at the latest
        if (!r.one(4)) w(0xf23c), w(0x9000), l(0);
    }

    // ---- what a supervisor does ----

    void movecTo(uint32_t reg, uint32_t value) {
        const int d = (int)r.below(4);
        w(0x203c | d << 9), l(value);
        if (r.one(4)) quickieNot(d);
        w(0x4e7b), w((uint32_t)d << 12 | reg);
        touchD(d);
    }
    void quickieNot(int d) { w(0x5280 | ((d + 1) & 3)); }
    // An address of code: of a place that changes, or of any block
    uint32_t codeAddress() {
        if (patchCount && !r.one(5)) return patches[r.below((uint32_t)patchCount)].addr;
        const uint32_t a = blockAt[r.below(BLOCKS)];
        return a + r.below(0x100) * 2;
    }
    void cacheOp(uint32_t target) { // CINV and CPUSH
        const int a = adst();
        const uint32_t scope = 1 + r.below(3), caches = 1 + r.below(3);
        // CINV of the data cache loses data: rare, as it often loses the stack too
        const bool push = (caches & 1) ? !r.one(30) : r.one(2);
        if (scope != 3) w(0x41f9 | a << 9), l(target);
        w(0xf400 | caches << 6 | (push ? 0x20 : 0) | scope << 3 | (uint32_t)a);
        dirtyA |= 1u << a;
    }
    void system() {
        switch (r.below(24)) {
        case 0: case 1: { // the data cache on and off, with some work between
            const uint32_t on = r.one(2) ? 0xa0808000u : st.cacr[0], off = r.one(2) ? 0x20808000u : st.cacr[1];
            movecTo(2, off);
            uint32_t n = 1 + r.below(4);
            for (uint32_t i = 0; i < n; i++) simple();
            movecTo(2, on);
            n = r.below(3);
            for (uint32_t i = 0; i < n; i++) simple();
            break;
        }
        case 2: movecTo(2, st.cacr[r.below(4)]); break;
        case 3: movecTo(3, st.tc[r.below(4)]); break;
        case 4: { // ITT0, ITT1, DTT0, DTT1
            const uint32_t k = r.below(4);
            movecTo(4 + k, k < 2 ? st.itt[r.below(4)] : st.dtt[r.below(4)]);
            break;
        }
        case 5: movecTo(0x808, st.pcr[r.below(2)]); break;
        case 6: { // the root pointers: the two trees map the code to different places
            const uint32_t k = r.below(2);
            if (k || r.one(4)) movecTo(0x806 + k, r.one(4) ? TABLES_USER : TABLES);
            else movecTo(0x806, r.one(2) ? TABLES_USER : TABLES);
            break;
        }
        case 7:
            if (st.locks) {
                movecTo(8, r.one(2) ? 0x80000000u : 0xa0000000u);
                const uint32_t n = r.below(3);
                for (uint32_t i = 0; i < n; i++) simple();
                if (r.one(2)) movecTo(8, 0);
            } else {
                movecTo(0x801, r.one(2) ? (uint32_t)VECTORS2 : 0u);
            }
            break;
        case 8: { // movec from
            static const uint16_t regs[14] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 0x800, 0x801, 0x806, 0x807, 0x808};
            const int d = dn();
            w(0x4e7a), w((uint32_t)d << 12 | regs[r.below(14)]);
            touchD(d);
            break;
        }
        case 9: case 10: { // moves
            static const uint8_t fcs[6] = {1, 1, 5, 5, 2, 6};
            const uint32_t which = r.below(2);
            movecTo(which, fcs[r.below(6)]);
            const Ea e = ea(E_MEMALT);
            const int size = size3(), d = dn();
            const uint32_t dir = r.below(2) << 11;
            w(0x0e00 | sizeBits(size) | (uint32_t)e.field());
            w((uint32_t)d << 12 | dir);
            ext(e, size);
            touchD(d);
            break;
        }
        case 11: case 12: cacheOp(r.one(2) ? codeAddress() : pickData()); break;
        case 13: case 14: { // PFLUSH
            static const uint8_t fcs[4] = {1, 2, 5, 6};
            const uint32_t k = r.below(4);
            if (k < 2 && r.one(2)) movecTo(1, fcs[r.below(4)]); // (An) in the space of DFC
            const int a = adst();
            if (k < 2) w(0x41f9 | a << 9), l(r.one(2) ? codeAddress() : pickData()), dirtyA |= 1u << a;
            w(0xf500 | k << 3 | (uint32_t)a);
            break;
        }
        case 15: { // PLPA
            const int a = an();
            w((r.one(2) ? 0xf588 : 0xf5c8) | (uint32_t)a);
            break;
        }
        case 16: w(0x4e60 | (r.one(2) ? 8 : 0) | 5), dirtyA |= 32; break; // MOVE USP and A5
        case 17: { // the SR
            const uint32_t k = r.below(4);
            if (k == 0) w(0x007c), w(r.below(8) << 8);
            else if (k == 1) w(0x027c), w(0xf8ff);
            else if (k == 2) w(0x46fc), w(0x2000 | r.below(8) << 8);
            else w(0x0a7c), w(st.traces && r.one(3) ? 0x8000 : 0x1000);
            break;
        }
        case 18:
            if (r.one(6)) w(0x4e72), w(0x2000);                    // stop
            else if (r.one(6)) w(0xf800), w(0x01c0), w(0x2000);    // lpstop
            else if (r.one(6)) w(0x4e70);                          // reset
            else w(0x4e71);
            break;
        case 19: case 20: case 21: case 22: pageTable(); break;
        default: { // RTE of a frame of its own to the next instruction
            const uint32_t fmt = r.below(3);
            if (fmt) w(0x42a7); // the address of the frames $2 and $3
            w(0x3f3c), w(fmt == 0 ? 0 : fmt == 1 ? 0x2000 : 0x3000);
            w(0x487a), w(6);    // pea
            w(0x40e7);          // move sr,-(sp)
            w(0x4e73);
            break;
        }
        }
    }
    // Changes the descriptor of a page: its cache mode, its write protection, or for code its place
    void pageTable() {
        const bool code = r.one(2);
        const uint32_t target = code ? codeAddress() : pickData();
        const uint32_t tree = r.one(3) ? TABLES_USER : TABLES;
        const bool p8 = (st.tc[0] & 0x4000) != 0;
        const uint32_t where = target >= 0x1000000 ? 8 + ((target >> 18) & 3) : (target >> 18) & 7;
        const uint32_t entry = p8 ? (target >> 13) & 31 : (target >> 12) & 63;
        const uint32_t at = tree + 0x400 + where * 0x100 + 4 * entry;
        const uint32_t k = r.below(8);
        const uint32_t flip = code && k < 5 ? (uint32_t)SHADOW : k == 7 ? 0x4u : k == 6 && !code ? 1u : 0x20u << r.below(2);
        w(0x0ab9), l(flip), l(at); // eori.l
        const uint32_t then = r.below(8);
        const int a = adst();
        if (then < 3) w(0x41f9 | a << 9), l(target), w(0xf508 | (uint32_t)a), dirtyA |= 1u << a; // pflush (An)
        else if (then < 5) w(0xf518);                                                             // pflusha
        else if (then == 5) w(0xf510);                                                            // pflushan
    }

    // ---- code that changes ----

    void selfModify() {
        if (patchCount <= loopPatches) quickie(); // so that this loop has something that changes
        if (!patchCount) return;
        if (patchCount > MAX_PATCHES - 8) loopPatches = MAX_PATCHES - 12;
        const uint32_t n = r.one(4) ? 2 : 1;
        uint32_t last = 0;
        for (uint32_t i = 0; i < n; i++) {
            // mostly a place of this loop: it is run again
            const bool any = r.one(4) || patchCount <= loopPatches;
            const uint32_t span = (uint32_t)(any ? patchCount : patchCount - loopPatches);
            const Patch& c = patches[(uint32_t)patchCount - 1 - r.below(span)];
            uint32_t at = c.addr;
            const uint32_t alias = r.below(16);
            if (alias == 0) at += 0x100000;
            if (alias == 1) at += 0x1000000;
            switch (r.below(4)) {
            case 0: case 1: w(0x0a79), w(c.flip), l(at); break; // eori.w #,(xxx).L
            case 2: { // with a register
                const int a = adst(), d = (int)r.below(4);
                w(0x303c | d << 9), w(c.flip);
                w(0x41f9 | a << 9), l(at);
                w(0xb150 | d << 9 | a);
                touchD(d), dirtyA |= 1u << a;
                break;
            }
            default: { // as a part of a long word
                w(0x0ab9);
                if (at & 2) l(c.flip), l(at - 2);
                else l((uint32_t)c.flip << 16), l(at);
                break;
            }
            }
            last = at;
        }
        if (!super) return;
        // what follows: nothing, a push of the data and an invalidation of the code, or one of them alone
        const uint32_t then = r.below(10);
        const int a = adst();
        if (then < 3) return;
        w(0x41f9 | a << 9), l(last);
        dirtyA |= 1u << a;
        if (then < 7) {
            static const uint16_t push[3] = {0xf468, 0xf470, 0xf478}; // CPUSHL, CPUSHP, CPUSHA of the data
            const uint32_t k = r.below(3);
            w(push[k] | (k < 2 ? (uint32_t)a : 0));
        }
        if (then == 6) return;
        const uint32_t k = r.below(4);
        if (k == 0) w(0xf488 | (uint32_t)a);      // CINVL of the code
        else if (k == 1) w(0xf490 | (uint32_t)a); // CINVP
        else if (k == 2) w(0xf498);               // CINVA
        else w(0xf4f8);                           // CPUSHA of both
    }

    // ---- control flow ----

    void call() {
        const int first = subDepth < 0 ? 0 : subDepth + 1;
        if (first >= SUBS) return quickie();
        const int s = first + (int)r.below((uint32_t)(SUBS - first));
        const uint32_t to = subAt[s];
        const bool args = s == 3; // it ends with RTD #4
        if (args) w(0x4878), w(r.below(64)); // pea x.w
        const uint32_t k = r.below(s == 0 ? 11 : 10);
        const int a = adst(), x = 4 + (int)r.below(2);
        switch (k) {
        case 0: case 1: case 2: // bsr.w, or .l if it is far
            if (k < 2 && to - p < 0x7000) w(0x6100), w(to - p);
            else w(0x61ff), l(to - p);
            break;
        case 3: w(0x41f9 | a << 9), l(to), w(0x4e90 | a); break;                      // jsr (An)
        case 4: w(0x41f9 | a << 9), l(to - 0x40), w(0x4ea8 | a), w(0x40); break;      // jsr d16(An)
        case 5: w(0x4eb9), l(to); break;
        case 6: // jsr d8(An,Xi)
            w(0x41f9 | a << 9), l(to - 24);
            w(0x7000 | x << 9 | 4);
            w(0x4eb0 | a), w((uint32_t)x << 12 | 0x800 | 1 << 9 | 16);
            dirtyD &= ~(1u << x);
            break;
        case 7: w(0x4eb0 | a), w(0x01f1), l(SUB_POINTERS + 4 * (uint32_t)s); break;   // jsr ([bd])
        case 8: w(0x4eb0 | a), w(0x01f0), l(to); break;                               // jsr (bd) alone
        case 9: w(0x4ebb), w(0x0170), l(to - (p - 2)); break;                         // jsr (bd,pc)
        default: w(0x4eb8), w(to); break;
        }
        if (k == 3 || k == 4 || k == 6) dirtyA |= 1u << a;
        for (int i = 0; i < 6; i++) dirtyD |= 1u << i;
        dirtyA |= 63;
    }
    void forward() { // a Bcc over some instructions, or a BRA
        const uint32_t cc = r.one(6) ? 0 : 2 + r.below(14);
        const uint32_t form = r.below(5); // .B mostly
        const uint32_t at = p;
        w(0x6000 | cc << 8);
        if (form == 3) w(0);
        if (form == 4) l(0);
        const uint32_t from = p, n = 1 + r.below(3);
        for (uint32_t i = 0; i < n; i++) step(true);
        const uint32_t d = p - at - 2;
        if (form == 3) put16(m + at + 2, d);
        else if (form == 4) put16(m + at, 0x60ff | cc << 8), put32(m + at + 2, d);
        else if (d < 0x7f && p != from) m[at + 1] = (uint8_t)d;
        else put16(m + at, 0x4e71); // too far
        if (r.one(3) && cc >= 2 && get32(m + at) >> 28 == 6) patch(at, 0x100); // the opposite condition
    }

    // One step of a block: an instruction or a few that belong together
    void step(bool plain) {
        if (p + 90 > limit) return;
        const uint32_t k = r.below(100);
        if (r.below(1000) < st.faulty) return unimplemented();
        if (!plain) {
            if (k < 4) return forward();
            if (k < 6) return call();
            if (r.pct(st.selfModify)) return selfModify();
        }
        if (super && r.pct(st.system)) return system();
        if (!super && r.one(400)) return system(); // privilege violations
        if (r.pct(st.walks)) return walk();
        if (r.pct(st.idioms)) return idiom();
        if (r.pct(st.fp)) return fp();
        if (r.pct(st.pairs)) {
            if (r.one(4)) return pair();
            return simple();
        }
        return other();
    }
    // Good registers again
    void fresh() {
        for (int i = 0; i < 6; i++)
            if (((dirtyA >> i) & 1) || r.one(4)) leaData(i);
        for (int i = 4; i < 6; i++)
            if ((dirtyD >> i) & 1) tameD(i);
    }
    void loop(int depth) {
        const int counter = depth ? 6 : 7;
        uint32_t n = 2 + r.below(30);
        if (st.bigLoops && r.one(3)) n = 50 + r.below(400);
        if (depth) n = 1 + r.below(12);
        w(0x3e3c - (depth ? 0x200 : 0)), w(n); // move.w #n,D7 or D6
        const bool longCount = depth && r.one(2);
        if (longCount) w(0x48c6);              // ext.l d6
        const uint32_t top = p;
        if (!depth) loopPatches = patchCount;
        const uint32_t steps = 1 + r.below(r.one(3) ? 14 : 6);
        if (r.one(2)) fresh();
        const uint32_t inner = depth == 0 && r.one(3) ? r.below(steps) : 99;
        for (uint32_t i = 0; i < steps; i++) {
            if (i == inner) loop(1);
            step(false);
        }
        if (longCount) {
            w(0x5386);                         // subq.l #1,d6
            const uint32_t d = top - p - 2;
            if (d > 0xffffff80u && r.one(2)) w(0x6600 | (d & 0xff));
            else w(0x6600), w(d);
        } else {
            const uint32_t cc = r.one(8) ? r.below(16) : 1;
            w(0x50c8 | cc << 8 | (uint32_t)counter), w(top - p);
        }
    }

    void body(int loops) {
        for (int i = 0; i < loops; i++) {
            if (p + 200 > limit) break;
            loop(0);
            const uint32_t n = r.below(4);
            for (uint32_t k = 0; k < n; k++) step(false);
        }
    }
    void begin() {
        narrow = r.one(2);
        loopPatches = patchCount;
        dirtyA = 0xff, dirtyD = 0xff;
        collideBase = 0;
        if (r.pct(st.collide)) {
            collideBase = (DATA + 0x2000 + r.below(0x4000)) & ~15u;
            collideBase |= 1u << r.below(3);
        }
    }
    void block(int i) {
        super = (blockSr[i] & 0x2000) != 0;
        subDepth = -1;
        p = blockAt[i];
        limit = p + 0x3e0;
        begin();
        w(0x4ff9), l(super ? (uint32_t)SSP_TOP : (uint32_t)USP_TOP); // lea,sp
        w(0x4df8), w(POINTERS + 4 * r.below(0x60)); // lea,a6
        fresh();
        if (st.system && super && r.one(4)) {
            const uint32_t which = r.below(3);
            if (which == 0) movecTo(2, st.cacr[r.below(2)]);
            if (which == 1) movecTo(3, st.tc[0]);
            if (which == 2) movecTo(0x808, st.pcr[0]);
        }
        const uint32_t loops = 1 + r.below(3);
        body((int)loops);
        // on to a block of the same mode, or by a trap to the next entry
        int next = (int)r.below(BLOCKS);
        if (((blockSr[next] ^ blockSr[i]) & 0x2000) || r.one(4)) {
            w(0x4e4f);
            return;
        }
        const uint32_t to = blockAt[next];
        switch (r.below(4)) {
        case 0: w(0x4ef9), l(to); break;
        case 1: w(0x60ff), l(to - p); break;
        case 2: w(0x41f9), l(to), w(0x4ed0); break;
        default: w(0x4efb), w(0x0170), l(to - (p - 2)); break;
        }
    }
    void sub(int i) {
        super = false;
        subDepth = i;
        p = subAt[i];
        limit = p + (i == 0 ? 0x180 : 0x1c0);
        begin();
        const bool frame = i == 1, ccr = i == 2;
        if (frame) w(0x4e55), w(0xffe0);     // link a5
        if (ccr) w(0x42e7);                  // move ccr,-(sp)
        fresh();
        const uint32_t n = 1 + r.below(7);
        for (uint32_t k = 0; k < n; k++) step(false);
        if (frame) {
            // A5 may have changed: the stack from SP instead of UNLK
            w(0x4fef), w(0x20), w(0x2a5f);
            w(0x4e75);
        } else if (ccr) {
            w(0x4e77);
        } else if (i == 3) {
            w(0x4e74), w(4);
        } else {
            w(0x4e75);
        }
    }
};

} // namespace equiv060
