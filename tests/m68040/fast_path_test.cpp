// The fast path of translated accesses of the MC68040 (src/m68040_mmu.inc) changes no result: as
// tests/m68030/fast_path_test.cpp, with and without it (CpuCore::xlatOff_) the same registers, clocks, ATCs, replacement
// counters, tags of the caches and Bus calls after each instruction, the same data in the caches after each 50, and the
// same memory at the end. The programs change TC (pages of 4 and 8 KB), the root pointers and the four TTRs without a
// flush, use PFLUSH, PTEST, CINV, CPUSH and MOVE16 and more pages than a set of an ATC holds, and switch the caches; the
// host changes the fast pages, bus classes and extension block, also in a Bus callback, and the MMU registers during a
// table search. The MC68LC040 runs some of the programs too.
#include "../m68030/fast_path_machine.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"

namespace m68k {
namespace detail {
// M68040Unit lets every Core look at its members. No CPU model has this number
template <> class Core<-1> {
public:
    static void note(const M68040Unit& u, uint32_t& h, bool all) {
        for (int unit = 0; unit < 2; unit++) {
            for (int i = 0; i < 64; i++) {
                const uint32_t tag = u.atcTag_[unit][i];
                mix(h, tag), mix(h, tag & 1 ? u.atcData_[unit][i] : 0); // an invalid entry can be of another run
            }
            for (uint32_t v : u.cacheTag_[unit]) mix(h, v);
            mix(h, u.atcCounter_[unit]), mix(h, u.cacheCounter_[unit]);
            for (int i = 0; all && i < 256; i++)
                for (int n = 0; (u.cacheTag_[unit][i] & M68040Unit::LINE_VALID) && n < 4; n++)
                    mix(h, u.cacheData_[unit][i][n]);
        }
    }
};
} // namespace detail
} // namespace m68k

namespace {

uint32_t roots[2][2]; // [pages of 8 KB][tree]

void buildTables(Machine& m, Random& r) {
    uint32_t at = TABLES;
    for (uint32_t large = 0; large < 2; large++) {
        for (int tree = 0; tree < 2; tree++) {
            const uint32_t root = at, pointers = at + 0x200, perTable = large ? 32 : 64, size = large ? 0x2000 : 0x1000;
            roots[large][tree] = root;
            at += 0x400;
            for (uint32_t i = 0; i < 0x400; i += 4) m.put(root + i, 4, 0);
            m.put(root, 4, pointers | 2);
            for (uint32_t t = 0; t < 4; t++) { // 256 KB each
                m.put(pointers + t * 4, 4, at | 2 | (r.chance(50) ? 8u : 0u) | (t && r.chance(10) ? 4u : 0u));
                for (uint32_t i = 0; i < perTable; i++, at += 4) {
                    const uint32_t la = (t * perTable + i) * size;
                    uint32_t d = 1;
                    if (la < 0x10000) {
                        d |= la;
                    } else {
                        uint32_t frame = (r.chance(12) ? DEVICE : 1 + r.below(6)) << 16;
                        if (r.chance(12)) frame = HIGH << 16;
                        d |= (frame | (r.next() & 0xffff)) & (0u - size);
                        if (r.chance(15)) d |= 4;                            // W
                        if (r.chance(8)) d |= 0x80;                          // S
                        if (r.chance(8)) d &= ~(uint32_t)3;                  // invalid
                        d |= r.chance(50) ? 0x40 : r.below(2) << 5;          // CM: noncachable, or cachable
                    }
                    if (r.chance(20)) d |= 0x400; // G
                    if (r.chance(50)) d |= 8;
                    if (r.chance(30)) d |= 0x18; // U and M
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

void buildProgram(Machine& m, Random& r) {
    for (uint32_t v = 0; v < 256; v++) m.put(v * 4, 4, HANDLER);
    m.put(0, 4, 0x8000), m.put(4, 4, CODE);
    Writer h = {m, HANDLER};
    h.absolute(0x2e7c, 0x8000); // MOVEA.L #$8000,A7
    h.word(0x4ed6);             // JMP (A6)
    uint32_t pool[64];
    for (uint32_t& p : pool) p = 0x10000 + (r.below(0xf0000) & ~0xffu);
    for (uint32_t b = 0; b < BLOCKS; b++) {
        Writer w = {m, CODE + b * BLOCK};
        const uint32_t end = w.at + BLOCK, next = CODE + (b + 1) % BLOCKS * BLOCK;
        w.words(0x4df8, next); // LEA next,A6
        if (b == 0 || r.chance(6)) {
            // Another tree, with translation off (the code is mapped 1:1); the entries of the ATCs stay half of the time
            const uint32_t large = r.below(2);
            movec(w, 0, 3);
            movec(w, roots[large][r.below(2)], 0x806);
            movec(w, roots[large][r.below(2)], 0x807);
            movec(w, 0x8000 | large << 14, 3);
            if (r.chance(50)) w.word(0xf518); // PFLUSHA
            w.word(0x4ed6);
            continue;
        }
        const bool user = r.chance(35);
        if (user) w.words(0x46fc, 0x0000); // MOVE #0,SR
        while (w.at + 14 <= end) {
            uint32_t la = pool[r.chance(60) ? r.below(10) : r.below(64)];
            const uint32_t where = r.below(8);
            if (where == 0) la = (la & ~0xfffu) + 0x1000 - r.below(4);        // across the end of a page of 4 KB
            else if (where == 1) la = (la & ~0xffffu) + 0x10000 - r.below(4); // of 64 KB
            else if (where < 6) la += r.below(64) * 4;
            else la += r.below(256);
            static const uint16_t kPlain[] = {0x2239, 0x3239, 0x1239, 0x23c1, 0x33c1, 0x13c1, 0x52b9, 0xd179,
                                              0x2239, 0x23c2, 0x4279, 0x4aba, 0x2439, 0x4ab9, 0x4639};
            const uint32_t op = r.below(user ? 80 : 100);
            if (op < 50) {
                const uint16_t code = kPlain[r.below(sizeof kPlain / sizeof kPlain[0])];
                if (code == 0x4aba) w.words(code, r.below(0x1000)); // TST.L (d16,PC)
                else w.absolute(code, la);
            } else if (op < 54) w.absolute(0x48f9, 0x000f, la); // MOVEM.L D0-D3,la
            else if (op < 58) w.absolute(0x4cf9, 0x000f, la);   // MOVEM.L la,D0-D3
            else if (op < 61) w.absolute(0x4af9, la);           // TAS
            else if (op < 64) w.absolute(0x0ef9, 0x0040, la);   // CAS.L D0,D1,la
            else if (op < 67) w.absolute(0xe9f9, 0x20c0, la);   // BFEXTU la{3:32},D2
            else if (op < 69) w.absolute(0xeff9, 0x1154, la);   // BFINS D1,la{5:20}
            else if (op < 71) w.absolute(0xeff9, 0x10c0, la);   // BFINS D1,la{3:32}
            else if (op < 74) w.absolute(0x207c, la), w.absolute(0xf600 | r.below(2) << 3, pool[r.below(10)]); // MOVE16
            else if (op < 77) w.absolute(0x4879, la);           // PEA
            else if (op < 78) w.word(0x201f);                   // MOVE.L (A7)+,D0
            else if (op < 80) w.word(0x5282);                   // ADDQ.L #1,D2
            // Privileged from here on
            else if (op < 84) w.absolute(0x0eb9, r.chance(50) ? 0x1000 : 0x1800, la);   // MOVES.L
            else if (op < 86) w.word(0x7000 | r.below(7)), w.words(0x4e7b, r.below(2)); // MOVEC to SFC, DFC
            else if (op < 87) w.word(0xf510 | r.below(2) << 3);                         // PFLUSHAN, PFLUSHA
            else if (op < 89) w.absolute(0x207c, la), w.word(0xf500 | r.below(2) << 3); // PFLUSHN, PFLUSH (A0)
            else if (op < 92) w.absolute(0x207c, la), w.word(0xf548 | r.below(2) << 5); // PTESTW, PTESTR (A0)
            else if (op < 94) // CINV and CPUSH of lines, pages or all, both caches or one
                w.absolute(0x207c, la), w.word(0xf400 | (1 + r.below(3)) << 6 | r.below(2) << 5 | (1 + r.below(3)) << 3);
            else if (op < 97) // a TTR for all addresses of the program: E, user / supervisor / both, CM, W
                movec(w, (r.chance(40) ? 0x8000u : 0u) | (r.chance(70) ? 0u : r.below(4) << 13) | r.below(4) << 5 |
                             (r.chance(15) ? 4u : 0u), 4 + r.below(4));
            else { // CACR: DE and IE
                static const uint32_t kCacr[] = {0, 0, 0, 0x8000, 0x80000000, 0x80008000};
                movec(w, kCacr[r.below(sizeof kCacr / sizeof kCacr[0])], 2);
            }
        }
        w.word(user ? 0x4e40 : 0x4ed6); // TRAP #0 or JMP (A6)
    }
}

class M68040 : public Tested {
    m68k::Model model_;

public:
    explicit M68040(m68k::Model model) : model_(model) {}
    bool select(m68k::Cpu& cpu) const override {
        static m68k::M68040Unit unit;
        static m68k::M68040Fpu fpu;
        return cpu.set68040(&unit, &fpu) && cpu.setModel(model_);
    }
    void build(Machine& m, Random& r) const override {
        buildTables(m, r);
        buildProgram(m, r);
    }
    void toggle(m68k::Cpu& cpu, Random& r) const override {
        m68k::Mmu040Registers m;
        cpu.getMmu040Registers(m);
        (r.chance(50) ? m.dtt0 : m.itt1) ^= 0x8000u;
        (void)!cpu.setMmu040Registers(m);
    }
    void turnOff(m68k::Cpu& cpu) const override {
        m68k::Mmu040Registers m;
        cpu.getMmu040Registers(m);
        m.tc &= 0x7fffu;
        (void)!cpu.setMmu040Registers(m);
    }
    bool note(m68k::Cpu& cpu, Record& rec, bool all) const override {
        m68k::Mmu040Registers m;
        cpu.getMmu040Registers(m);
        rec.mmusr = m.mmusr;
        for (uint32_t v : {m.tc, m.urp, m.srp, m.itt0, m.itt1, m.dtt0, m.dtt1}) mix(rec.registers, v);
        m68k::detail::Core<-1>::note(*coreOf(cpu)->unit040_, rec.atc, all);
        return (m.tc & 0x8000u) != 0;
    }
};

} // namespace

int main(int argc, char** argv) {
    if (compareRuns(M68040(m68k::Model::M68040), argc, argv)) return 1;
    // The MC68LC040 has the same MMUs. A few programs show that it drops what is known when it has to
    char name[] = "68LC040", programs[] = "60";
    char* lc[] = {name, programs, nullptr};
    return compareRuns(M68040(m68k::Model::M68LC040), argc > 1 ? argc : 2, argc > 1 ? argv : lc);
}
