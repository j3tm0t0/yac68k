// The fast path of translated accesses of the MC68060 changes no result: as tests/m68040/fast_path_test.cpp, with and
// without it (CpuCore::xlatOff_) the same registers, clocks, ATCs, replacement counters, tags of the caches and Bus
// calls after each instruction, the same data in the caches after each 50, and the same memory at the end. The programs
// use what the MC68060 has of its own: all bits of TC (NAD, NAI, FOTC, FITC and the defaults without translation) and
// CACR, the four cache modes, PLPA, BUSCR.L, and the writes that are lost after a bus error (UM 8-25 to 8-28).
//
// The frames: the handler resets the stack, so the next frame overwrites the last one, and it can be in a line of the
// data cache that never gets to memory. So the first step of a handler compares the frame's bytes in memory and in the
// cache, and the handler of access errors loads the fault address and the FSLW into D6 and D7, which are compared as
// all registers. testFrames() changes one bit of an FSLW and shows that both find it.
//
// The code is there four times, in page 0 and in the pages 17 to 19, and the blocks run in all of them, so that the ATC
// for instructions has to replace entries too.
#include "../m68030/fast_path_machine.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"

namespace {

// As mix(), but a word at a time: there are 1,024 tags
inline void mixWord(uint32_t& h, uint32_t v) { h = ((h << 7 | h >> 25) ^ v) * 16777619u; }

struct Known { // what the fast path knows: host memory of data for reads and writes, and of instructions; anything;
               // host memory that no access looks for, because anyHost_ is not set
    bool read, write, fetch, any, hidden;
};

} // namespace

namespace m68k {
namespace detail {
// M68060Unit lets every Core look at its members. No CPU model has this number
template <> class Core<-1> {
    static bool covers(uint32_t tag, uint32_t a) {
        return (tag & M68060Unit::LINE_VALID) && !((tag ^ a) & M68060Unit::LINE_TAG);
    }

public:
    static void note(const M68060Unit& u, uint32_t& h, bool all) {
        for (int unit = 0; unit < 2; unit++) {
            for (int i = 0; i < 64; i++) {
                const uint32_t tag = u.atcTag_[unit][i];
                mixWord(h, tag), mixWord(h, tag & 1 ? u.atcData_[unit][i] : 0); // an invalid one can be of another run
            }
            for (uint32_t v : u.cacheTag_[unit]) mixWord(h, v);
            mix(h, u.atcCounter_[unit]), mix(h, u.cacheCounter_[unit]);
            for (int i = 0; all && i < M68060Unit::LINES; i++)
                for (int n = 0; (u.cacheTag_[unit][i] & M68060Unit::LINE_VALID) && n < 4; n++)
                    mixWord(h, u.cacheData_[unit][i][n]);
        }
    }
    // The valid lines of the data cache with the tag of the first or the last byte of the frame at a: 1 KB, so more
    // than the frame, whichever line of the cache has it
    static void noteFrame(const M68060Unit& u, uint32_t& h, uint32_t a) {
        for (int i = 0; i < M68060Unit::LINES; i++) {
            if (!covers(u.cacheTag_[0][i], a) && !covers(u.cacheTag_[0][i], a + 15)) continue;
            mix(h, (uint32_t)i);
            for (uint32_t v : u.cacheData_[0][i]) mix(h, v);
        }
    }
    // For testFrames(): changes bits of the byte at a, if it is in the data cache
    static void change(M68060Unit& u, uint32_t a, uint32_t bits) {
        for (int i = 0; i < M68060Unit::LINES; i++)
            if (covers(u.cacheTag_[0][i], a) && ((uint32_t)i >> 2 & 63) == (a >> 4 & 63)) // the 64 sets with FOC
                u.cacheData_[0][i][a >> 2 & 3] ^= bits << (24 - 8 * (a & 3));
    }
    static Known known(const M68060Unit& u) {
        uint8_t bits[2] = {0, 0};
        for (int unit = 0; unit < 2; unit++)
            for (uint8_t k : u.known_[unit]) bits[unit] |= k;
        const bool host = ((bits[0] | bits[1]) & (Unit040::HOST_READ | Unit040::HOST_WRITE)) != 0;
        const Known k = {(bits[0] & Unit040::HOST_READ) != 0, (bits[0] & Unit040::HOST_WRITE) != 0,
                         (bits[1] & Unit040::HOST_READ) != 0, (bits[0] | bits[1]) != 0, host && !u.anyHost_};
        return k;
    }
};
} // namespace detail
} // namespace m68k

namespace {

typedef m68k::detail::Core<-1> Inside;

enum : uint32_t { TC_E = 0x8000, TC_P = 0x4000, TC_NAD = 0x2000, TC_NAI = 0x1000, TC_FOTC = 0x0800, TC_FITC = 0x0400,
                  TC_DWO = 0x20 }; // UM Figure 4-4
enum : uint32_t { EDC = 0x80000000u, NAD = 0x40000000u, ESB = 0x20000000u, DPI = 0x10000000u, FOC = 0x08000000u,
                  EBC = 0x00800000u, EIC = 0x8000, NAI = 0x4000, FIC = 0x2000 }; // UM Figure 5-5
enum : uint32_t { FSLW_PBE = 0x4000, FSLW_SBE = 0x2000 }; // UM Figure 8-6
const uint32_t BUSCR_L = 0x80000000u, STACK = 0x8000;
const uint32_t COPIES = 0x110000; // the code again, in the pages 17 to 19

uint32_t handler(uint32_t vector) { return HANDLER + 16 * vector; }

uint32_t roots[2][2]; // [pages of 8 KB][tree]

void buildTables(Machine& m, Random& r) {
    uint32_t at = TABLES;
    for (uint32_t large = 0; large < 2; large++) {
        for (int tree = 0; tree < 2; tree++) {
            at = (at + 0x1ff) & ~0x1ffu; // a root or pointer table is at a multiple of 512
            const uint32_t root = at, pointers = at + 0x200, perTable = large ? 32 : 64, size = large ? 0x2000 : 0x1000;
            roots[large][tree] = root;
            at += 0x400;
            for (uint32_t i = 0; i < 0x400; i += 4) m.put(root + i, 4, 0);
            m.put(root, 4, pointers | 2);
            for (uint32_t t = 0; t < 5; t++) { // 256 KB each: page 0, those of the operands, the copies of the code
                const bool data = t > 0 && t < 4;
                m.put(pointers + t * 4, 4, at | 2 | (r.chance(50) ? 8u : 0u) | (data && r.chance(10) ? 4u : 0u));
                for (uint32_t i = 0; i < perTable; i++, at += 4) {
                    const uint32_t la = (t * perTable + i) * size;
                    uint32_t d = 1;
                    if (la < 0x10000 || t == 4) {
                        d |= la;
                    } else {
                        uint32_t frame = (r.chance(20) ? DEVICE : 1 + r.below(6)) << 16;
                        if (r.chance(12)) frame = HIGH << 16;
                        d |= (frame | (r.next() & 0xffff)) & (0u - size);
                        if (r.chance(15)) d |= 4;           // W
                        if (r.chance(8)) d |= 0x80;         // S
                        if (r.chance(8)) d &= ~(uint32_t)3; // invalid
                    }
                    d |= r.below(4) << 5;         // CM: writethrough, copyback, noncachable precise and imprecise
                    if (r.chance(20)) d |= 0x400; // G
                    if (r.chance(50)) d |= 8;
                    if (r.chance(30)) d |= 0x18; // U and M
                    if (data && i && r.chance(4)) d = (at - 4) | 2; // indirect: the descriptor before this one
                    m.put(at, 4, d);
                }
            }
        }
    }
}

void movec(Writer& w, uint32_t value, uint32_t reg) { // MOVE.L #value,D0; MOVEC D0,reg
    w.absolute(0x203c, value);
    w.words(0x4e7b, reg);
}
uint32_t randomTc(Random& r) { // without E, P and DWO
    uint32_t tc = r.next() & 0x03de; // the defaults
    if (r.chance(35)) tc |= TC_NAD;
    if (r.chance(35)) tc |= TC_NAI;
    if (r.chance(40)) tc |= TC_FOTC;
    if (r.chance(40)) tc |= TC_FITC;
    return tc;
}
uint32_t randomCacr(Random& r) {
    uint32_t cacr = r.next() & (NAI | FOC | FIC | DPI | EBC);
    if (r.chance(30)) cacr |= EDC;
    if (r.chance(30)) cacr |= NAD;
    if (r.chance(60)) cacr |= ESB;
    if (r.chance(30)) cacr |= EIC;
    return cacr;
}
// Writes to supervisor addresses are nearly always possible: without them there is no frame, but a double fault
uint32_t randomTtr(Random& r) {
    const uint32_t s = r.below(4);
    return (r.chance(25) ? 0x8000u : 0u) | s << 13 | r.below(4) << 5 | (r.chance(s ? 2 : 30) ? 4u : 0u);
}

class Program {
    Machine& m_;
    Random& r_;
    uint32_t pool_[64];

    // An address for an operand
    uint32_t address() {
        const uint32_t la = pool_[r_.chance(60) ? r_.below(10) : r_.below(64)];
        switch (r_.below(10)) {
        case 0: return (la & ~0xfffu) + 0x1000 - r_.below(4);    // across the end of a page of 4 KB
        case 1: return (la & ~0xffffu) + 0x10000 - r_.below(4);  // of 64 KB
        case 2: return (la & ~0x1ffu) + 0x11c + r_.below(0x34);  // a bus error in the device page
        case 3: case 4: return la + r_.below(256);
        default: return la + r_.below(64) * 4;
        }
    }
    void operation(Writer& w, bool user) { // at most 12 bytes
        static const uint16_t kPlain[] = {0x2239, 0x3239, 0x1239, 0x23c1, 0x33c1, 0x13c1, 0x52b9, 0xd179,
                                          0x2239, 0x23c2, 0x4279, 0x4aba, 0x2439, 0x4ab9, 0x4639, 0xd3b9};
        const uint32_t la = address(), op = r_.below(user ? 80 : 102);
        if (op < 50) {
            const uint16_t code = kPlain[r_.below(sizeof kPlain / sizeof kPlain[0])];
            if (code == 0x4aba) w.words(code, r_.below(0x1000)); // TST.L (d16,PC)
            else w.absolute(code, la);
        } else if (op < 54) w.absolute(0x48f9, 0x000f, la); // MOVEM.L D0-D3,la
        else if (op < 58) w.absolute(0x4cf9, 0x000f, la);   // MOVEM.L la,D0-D3
        else if (op < 61) w.absolute(0x4af9, la);           // TAS
        else if (op < 64) w.absolute(0x0ef9, 0x0040, r_.chance(80) ? la & ~3u : la); // CAS.L D0,D1,la
        else if (op < 67) w.absolute(0xe9f9, 0x20c0, la);   // BFEXTU la{3:32},D2
        else if (op < 69) w.absolute(0xeff9, 0x1154, la);   // BFINS D1,la{5:20}
        else if (op < 71) w.absolute(0xeff9, 0x10c0, la);   // BFINS D1,la{3:32}
        else if (op < 74) { // MOVE16 (A0)+,xxx or xxx,(A0)+, and the two with (A0)
            w.absolute(0x207c, la);
            w.absolute(0xf600 | r_.below(4) << 3, address());
        } else if (op < 77) w.absolute(0x4879, la); // PEA
        else if (op < 78) w.word(0x201f);           // MOVE.L (A7)+,D0
        else if (op < 80) w.word(0x5282);           // ADDQ.L #1,D2
        // Privileged from here on
        else if (op < 84) w.absolute(0x0eb9, r_.chance(50) ? 0x1000 : 0x1800, la);    // MOVES.L
        else if (op < 86) w.word(0x7000 | r_.below(8)), w.words(0x4e7b, r_.below(2)); // MOVEC to SFC, DFC
        else if (op < 87) w.word(0xf510 | r_.below(2) << 3);                          // PFLUSHAN, PFLUSHA
        else if (op < 89) w.absolute(0x207c, la), w.word(0xf500 | r_.below(2) << 3);  // PFLUSHN, PFLUSH (A0)
        else if (op < 92) w.absolute(0x207c, la), w.word(0xf588 | r_.below(2) << 6);  // PLPAW, PLPAR (A0)
        else if (op < 95) { // CINV and CPUSH of lines, pages or all, both caches or one; A0 is a physical address
            w.absolute(0x207c, r_.chance(80) ? (1 + r_.below(7)) << 16 | (la & 0xffff) : la);
            w.word(0xf400 | (1 + r_.below(3)) << 6 | (r_.chance(70) ? 0x20 : 0) | (1 + r_.below(3)) << 3);
        } else if (op < 98) movec(w, randomTtr(r_), 4 + r_.below(4)); // for all addresses of the program
        else movec(w, randomCacr(r_), 2);
    }

public:
    Program(Machine& m, Random& r) : m_(m), r_(r) {}

    void build() {
        for (uint32_t v = 0; v < 256; v++) m_.put(v * 4, 4, handler(v < 64 ? v : 63));
        m_.put(0, 4, STACK), m_.put(4, 4, CODE);
        for (uint32_t v = 0; v < 64; v++) {
            Writer h = {m_, handler(v)};
            if (v == 2) h.words(0x2c2f, 8), h.words(0x2e2f, 12); // MOVE.L (8,A7),D6; MOVE.L (12,A7),D7
            h.absolute(0x2e7c, STACK);                           // MOVEA.L #STACK,A7
            h.word(0x4ed6);                                      // JMP (A6)
        }
        for (int i = 0; i < 64; i++) { // every third in few sets of an ATC
            pool_[i] = 0x10000 + (r_.below(0xe0000) & ~0xffu);
            if (i % 3 == 0) pool_[i] = (pool_[i] & 0xff0fffu) | 0x3000;
        }
        enum Kind { ORDINARY, TREE, PROTECTED, LOCKED } last = ORDINARY;
        for (uint32_t b = 0; b < BLOCKS; b++) {
            Writer w = {m_, CODE + b * BLOCK};
            const uint32_t end = w.at + BLOCK, copy = r_.below(4), choice = r_.below(100);
            // LEA next,A6
            w.absolute(0x4df9, CODE + (b + 1) % BLOCKS * BLOCK + (copy ? COPIES + ((copy - 1) << 16) : 0));
            const Kind before = last;
            last = ORDINARY;
            if (before == LOCKED) movec(w, 0, 8); // if an exception left it on
            if (b == 0 || before == PROTECTED || (before != LOCKED && choice < 8)) {
                // Another tree, with translation off (the code is mapped 1:1); the entries of the ATCs stay half of the
                // time. Now and then translation stays off
                last = TREE;
                const uint32_t large = r_.below(2);
                movec(w, 0, 3);
                if (before == PROTECTED) movec(w, 0, 6);
                movec(w, roots[large][r_.below(2)], 0x806);
                movec(w, roots[large][r_.below(2)], 0x807);
                movec(w, randomTc(r_) | (r_.chance(88) ? TC_E : 0) | (large ? TC_P : 0), 3);
                if (r_.chance(50)) w.word(0xf518); // PFLUSHA
                large_ = large;
                w.word(0x4ed6);
                continue;
            }
            if (before != LOCKED && choice < 16) {
                // The same page size, translation stays on: other bits of TC, also DWO, which has no effect then
                movec(w, roots[large_][r_.below(2)], 0x806);
                movec(w, roots[large_][r_.below(2)], 0x807);
                movec(w, randomTc(r_) | TC_E | (large_ ? TC_P : 0) | (r_.chance(30) ? TC_DWO : 0), 3);
                if (r_.chance(50)) w.word(0xf510 | r_.below(2) << 3); // PFLUSHAN, PFLUSHA
                w.word(0x4ed6);
                continue;
            }
            if (before != LOCKED && choice < 18) {
                // DWO without translation: only reads, but for the supervisor, whose stack DTT0 covers
                last = PROTECTED;
                movec(w, 0xa000 | r_.below(4) << 5, 6);
                movec(w, randomTc(r_) | TC_DWO, 3);
                w.words(0x46fc, 0x0000); // MOVE #0,SR
                while (w.at + 14 <= end) operation(w, true);
                w.word(0x4e40);
                continue;
            }
            if (before != LOCKED && choice < 23) {
                last = LOCKED;
                movec(w, BUSCR_L, 8);
                operation(w, true), operation(w, true);
                movec(w, 0, 8);
                w.word(0x4ed6);
                continue;
            }
            const bool user = r_.chance(35);
            if (user) w.words(0x46fc, 0x0000); // MOVE #0,SR
            while (w.at + 14 <= end) operation(w, user);
            w.word(user ? 0x4e40 : 0x4ed6); // TRAP #0 or JMP (A6)
        }
        for (uint32_t a = CODE; a < CODE + BLOCKS * BLOCK; a += 4)
            for (uint32_t n = 0; n < 3; n++) m_.put(COPIES + (n << 16) + a, 4, m_.get(a, 4));
    }

private:
    uint32_t large_ = 0;
};

struct Counts { // steps, in all runs
    uint64_t steps, nad, nai, fotc, fitc, esb, buffered, uncached, off, defaultProtect, locked;
    uint64_t hostRead, hostWrite, hostFetch;               // the fast path has host memory, in the runs with it
    uint64_t frames, accessErrors, lostWrites, lostPushes; // exceptions; vector 2, and those with SBE, with PBE
    uint64_t knownOff;                                     // what the fast path knows in the runs without it
    uint64_t hidden;                                       // host memory is known, but not used
};

class M68060 : public Tested {
    mutable Machine* machine_ = nullptr;
    mutable uint32_t accessErrors_ = 0; // in this run

public:
    mutable Counts counts = Counts();
    uint32_t changed = 0; // for testFrames(): the FSLW of this access error of a run gets another bit; 0: none
    mutable size_t changedStep = 0;
    m68k::Model chip = m68k::Model::M68060; // or the MC68LC060

    bool select(m68k::Cpu& cpu) const override {
        static m68k::M68060Unit unit;
        static m68k::M68060Fpu fpu;
        accessErrors_ = 0;
        return cpu.set68060(&unit, &fpu) && cpu.setModel(chip);
    }
    void build(Machine& m, Random& r) const override {
        machine_ = &m;
        steps_ = 0;
        buildTables(m, r);
        Program(m, r).build();
    }
    // In the device page: every access to 16 bytes, and to others only the writes, so that a line can be read, become
    // dirty, and fail when it is pushed
    bool fails(uint32_t a, bool write) const override {
        return Tested::fails(a, write) || (write && (a & 0x1f0) == 0x140);
    }
    void toggle(m68k::Cpu& cpu, Random& r) const override {
        // Fast pages again: Machine::change() takes all of them away now and then, but never gives back those with the
        // copies of the code, and the others one at a time
        for (int n = 0; n < 20; n++) {
            if (n > 6 && n < 17) continue;
            for (int s = 0; s < 2; s++) {
                const int kind = Machine::anyKind(r);
                machine_->mapPage(n, s != 0, kind == 3 && (n == 0 || n > 6) ? 2 : kind);
            }
        }
        m68k::Mmu060Registers m;
        cpu.getMmu060Registers(m);
        (r.chance(50) ? m.dtt0 : m.itt1) ^= 0x8000u;
        (void)!cpu.setMmu060Registers(m);
    }
    void turnOff(m68k::Cpu& cpu) const override {
        m68k::Mmu060Registers m;
        cpu.getMmu060Registers(m);
        m.tc &= ~(uint32_t)TC_E;
        (void)!cpu.setMmu060Registers(m);
    }
    bool note(m68k::Cpu& cpu, Record& rec, bool all) const override {
        m68k::detail::CpuCore* const core = coreOf(cpu);
        m68k::M68060Unit& unit = *core->unit060_;
        m68k::Mmu060Registers m;
        m68k::Control060Registers x;
        m68k::ControlRegisters c;
        m68k::Registers g;
        cpu.getMmu060Registers(m);
        cpu.getControl060Registers(x);
        cpu.getControlRegisters(c);
        cpu.getRegisters(g);
        for (uint32_t v : {m.tc, m.urp, m.srp, m.itt0, m.itt1, m.dtt0, m.dtt1, x.buscr, x.pcr}) mix(rec.registers, v);
        // There is no MMUSR. In its place the frame, if the step ended with an exception
        rec.mmusr = 0;
        if (g.pc >= handler(0) && g.pc < handler(64) && g.pc % 16 == 0) {
            counts.frames++;
            const uint32_t sp = g.ssp;
            if (g.pc == handler(2)) {
                counts.accessErrors++;
                if (++accessErrors_ == changed) {
                    machine_->put(sp + 15, (uint8_t)(machine_->get(sp + 15) ^ 8)); // TTR
                    Inside::change(unit, sp + 15, 8);
                    changedStep = steps_;
                }
            }
            rec.mmusr = 2166136261u;
            for (uint32_t i = 0; i < 16; i += 4) mix(rec.mmusr, machine_->get(sp + i, 4));
            Inside::noteFrame(unit, rec.mmusr, sp);
        }
        Inside::note(unit, rec.atc, all);

        steps_++;
        counts.steps++;
        const bool on = (m.tc & TC_E) != 0;
        if (on) {
            counts.nad += (m.tc & TC_NAD) != 0, counts.nai += (m.tc & TC_NAI) != 0;
            counts.fotc += (m.tc & TC_FOTC) != 0, counts.fitc += (m.tc & TC_FITC) != 0;
            counts.uncached += !(c.cacr & (EDC | EIC));
        }
        counts.off += !on;
        counts.defaultProtect += !on && (m.tc & TC_DWO);
        counts.esb += (c.cacr & ESB) != 0;
        counts.buffered += (c.cacr & ESB) && !(c.cacr & EDC);
        counts.locked += (x.buscr & BUSCR_L) != 0;
        if (g.pc == handler(2) + 8) { // D7 has the FSLW
            counts.lostWrites += (g.d[7] & FSLW_SBE) != 0;
            counts.lostPushes += (g.d[7] & FSLW_PBE) != 0;
        }
        const Known k = Inside::known(unit);
        counts.hidden += k.hidden;
        if (core->xlatOff_) counts.knownOff += k.any;
        else counts.hostRead += k.read, counts.hostWrite += k.write, counts.hostFetch += k.fetch;
        return on;
    }

private:
    mutable size_t steps_ = 0;
};

// One bit of an FSLW is different, in memory and in the data cache: the comparison has to find it after this step, and,
// but for what the host does in between, in D7 two instructions later
bool testFrames() {
    M68060 model;
    const int steps = 2000;
    const uint32_t seed = 1, errors = 12;
    const Result want = run(model, seed, steps, true, true, true);
    uint32_t loaded = 0;
    for (uint32_t n = 1; n <= errors; n++) {
        model.changed = n;
        model.changedStep = (size_t)steps;
        const Result got = run(model, seed, steps, true, true, true);
        const size_t at = model.changedStep;
        size_t first = 0;
        while (first < want.records.size() && want.records[first].mmusr == got.records[first].mmusr &&
               want.records[first].registers == got.records[first].registers)
            first++;
        if (at + 2 >= (size_t)steps || first != at) {
            printf("FAIL a wrong FSLW in step %u is found in step %u\n", (unsigned)at, (unsigned)first);
            return false;
        }
        loaded += want.records[at + 2].registers != got.records[at + 2].registers;
    }
    printf("a wrong FSLW: found in %u of %u frames, and by the handler in %u\n", (unsigned)errors, (unsigned)errors,
           (unsigned)loaded);
    if (loaded + 2 >= errors) return true;
    printf("FAIL the handler does not load the FSLW\n");
    return false;
}

} // namespace

int main(int argc, char** argv) {
    if (!testFrames()) return 1;
    M68060 model;
    if (compareRuns(model, argc, argv)) return 1;
    // The MC68LC060. Not the MC68EC060: it has no table search, so the fast path never knows anything there
    int failures = 0;
    for (uint32_t seed = 1; seed <= 40 && !failures && argc < 2; seed++) {
        M68060 other;
        other.chip = m68k::Model::M68LC060;
        const Result fast = run(other, seed, 4000, true, true, true);
        if (!other.counts.hostRead) failures++, printf("FAIL no fast path\n");
        if (!same(fast, run(other, seed, 4000, false, true, true), true, seed, "LC060")) failures++;
        if (other.counts.knownOff) failures++, printf("FAIL the LC060's fast path is in use in the run without it\n");
        if (other.counts.hidden) failures++, printf("FAIL the LC060 does not use the host memory that it knows\n");
    }
    // The programs have to do what they are for. Of a million steps, at least
    const Counts& n = model.counts;
    const struct {
        const char* what;
        uint64_t count, least;
    } kinds[] = {
        {"TC.E and NAD", n.nad, 100000},
        {"TC.E and NAI", n.nai, 100000},
        {"TC.E and FOTC", n.fotc, 100000},
        {"TC.E and FITC", n.fitc, 100000},
        {"TC.E, both caches off", n.uncached, 150000},
        {"translation off", n.off, 50000},
        {"translation off, DWO", n.defaultProtect, 2000},
        {"ESB", n.esb, 200000},
        {"ESB, data cache off", n.buffered, 100000},
        {"BUSCR.L", n.locked, 5000},
        {"host memory for reads", n.hostRead, 100000},
        {"host memory for writes", n.hostWrite, 100000},
        {"host memory for instructions", n.hostFetch, 100000},
        {"exceptions", n.frames, 20000},
        {"access errors", n.accessErrors, 10000},
        {"access errors with SBE", n.lostWrites, 100},
        {"access errors with PBE", n.lostPushes, 15},
    };
    printf("of %llu steps in all runs:\n", (unsigned long long)n.steps);
    for (const auto& k : kinds) {
        const bool few = k.count * 1000000 < k.least * n.steps;
        printf("  %-30s %llu%s\n", k.what, (unsigned long long)k.count, few ? "  FAIL: too few" : "");
        failures += few;
    }
    if (n.hidden) {
        printf("FAIL host memory is known in %llu steps, but not used\n", (unsigned long long)n.hidden);
        failures++;
    }
    if (n.knownOff) {
        printf("FAIL the fast path is in use in %llu steps without it\n", (unsigned long long)n.knownOff);
        failures++;
    }
    return failures ? 1 : 0;
}
