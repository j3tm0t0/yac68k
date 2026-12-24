// The fast path of translated accesses of the MC68030 (src/m68030_mmu.inc) changes no result: random programs run with
// it and without it (CpuCore::xlatOff_), and after each instruction the registers, the clocks, the ATC with its history
// bits and all Bus calls have to be the same, and the memory at the end. The programs change what the path relies on:
// TC, TT0, TT1 and the root pointers with and without FD, PFLUSH, PLOAD, more pages than the ATC holds, the fast pages,
// bus classes and extension block (also from a Bus callback in the middle of an instruction), reset, saved states, both
// caches.
//
// A quarter of the programs also runs without fast pages: the same registers, clocks and memory, and the same calls for
// the tables and the device.
#include "fast_path_machine.h"

namespace {

struct Config {
    int ps, tia, tib;
};
// IS = 8, so that the tables cover 16 MB; they map the first MB
const Config kConfigs[4] = {{12, 6, 6}, {8, 8, 8}, {15, 4, 5}, {13, 5, 6}};

// Constants for PMOVE from memory
const uint32_t ZERO = CONSTANTS, TTS = CONSTANTS + 0x10, TCS = CONSTANTS + 0x80, ROOTS = CONSTANTS + 0x100;

void buildTables(Machine& m, Random& r) {
    uint32_t at = TABLES;
    for (int c = 0; c < 4; c++) {
        const Config& k = kConfigs[c];
        for (int tree = 0; tree < 2; tree++) {
            const uint32_t root = at, entries = 1u << k.tia, perTable = 1u << k.tib;
            at += entries * 4;
            m.put(ROOTS + (uint32_t)(c * 2 + tree) * 8, 4, 0x7fff0002); // no limit, short descriptors
            m.put(ROOTS + (uint32_t)(c * 2 + tree) * 8 + 4, 4, root);
            const uint32_t tables = ((1u << 20 >> k.ps) + perTable - 1) / perTable;
            for (uint32_t t = 0; t < entries; t++) m.put(root + t * 4, 4, 0);
            for (uint32_t t = 0; t < tables; t++) {
                m.put(root + t * 4, 4, at | 2 | (r.chance(50) ? 8u : 0u) | (t && r.chance(5) ? 4u : 0u));
                for (uint32_t i = 0; i < perTable; i++, at += 4) {
                    const uint32_t la = (t * perTable + i) << k.ps, page = la >> 16;
                    uint32_t d = 1;
                    if (page == 0) {
                        d |= la;
                    } else {
                        uint32_t frame = (r.chance(12) ? DEVICE : 1 + r.below(6)) << 16;
                        if (r.chance(12)) frame = HIGH << 16;
                        d |= (frame | (r.next() & 0xffff)) & (0u - (1u << k.ps));
                        if (r.chance(15)) d |= 4;          // WP
                        if (r.chance(10)) d |= 0x40;       // CI
                        if (r.chance(8)) d &= ~(uint32_t)3; // invalid
                    }
                    if (r.chance(50)) d |= 8;
                    if (r.chance(30)) d |= 0x18; // U and M
                    m.put(at, 4, d);
                }
            }
        }
    }
}

void buildProgram(Machine& m, Random& r) {
    for (uint32_t v = 0; v < 256; v++) m.put(v * 4, 4, HANDLER);
    m.put(0, 4, 0x8000), m.put(4, 4, CODE);
    Writer h = {m, HANDLER};
    h.absolute(0x2e7c, 0x8000); // MOVEA.L #$8000,A7
    h.word(0x4ed6);             // JMP (A6)
    m.put(ZERO, 4, 0);
    for (uint32_t i = 0; i < 8; i++) {
        // Base and mask 0: A31-A24 = 0, all addresses of the program; random E, CI, R/W, RWM, function code and mask
        const uint32_t tt = (r.chance(60) ? 0x8000u : 0u) | (r.chance(20) ? 0x400u : 0u) | (r.next() & 0x377);
        m.put(TTS + i * 4, 4, r.chance(70) ? tt & ~4u & ~0x40u : tt); // more often for the user spaces only
    }
    for (uint32_t c = 0; c < 4; c++) {
        const Config& k = kConfigs[c];
        const uint32_t tc = 0x80080000u | (uint32_t)k.ps << 20 | (uint32_t)k.tia << 12 | (uint32_t)k.tib << 8;
        m.put(TCS + c * 4, 4, tc), m.put(TCS + 16 + c * 4, 4, tc | 0x02000000); // SRE
    }
    // The pages of the operands: more than the ATC holds, some much more often than others
    uint32_t pool[48];
    for (uint32_t& p : pool) p = 0x10000 + (r.below(0xf0000) & ~0xffu);
    for (uint32_t b = 0; b < BLOCKS; b++) {
        Writer w = {m, CODE + b * BLOCK};
        const uint32_t end = w.at + BLOCK, next = CODE + (b + 1) % BLOCKS * BLOCK;
        w.words(0x4df8, next); // LEA next,A6
        if (b == 0 || r.chance(6)) {
            // Another tree: translation off (the code is mapped 1:1), the root pointers, TC. FD = 1 half of the time
            const uint32_t c = r.below(4);
            w.absolute(0xf039, 0x4000 | (r.chance(50) ? 0x100u : 0u), ZERO);
            w.absolute(0xf039, 0x4c00 | (r.chance(50) ? 0x100u : 0u), ROOTS + (c * 2 + r.below(2)) * 8);
            w.absolute(0xf039, 0x4800 | (r.chance(50) ? 0x100u : 0u), ROOTS + (c * 2 + r.below(2)) * 8);
            w.absolute(0xf039, 0x4000 | (r.chance(50) ? 0x100u : 0u), TCS + (c + 4 * r.below(2)) * 4);
            w.word(0x4ed6);
            continue;
        }
        const bool user = r.chance(35);
        if (user) w.words(0x46fc, 0x0000); // MOVE #0,SR
        while (w.at + 12 <= end) {
            uint32_t la = pool[r.chance(60) ? r.below(10) : r.below(48)];
            const uint32_t where = r.below(8);
            if (where == 0) la = (la & ~0xffu) - 1 - r.below(3);          // across the end of a page of 256 bytes
            else if (where == 1) la = (la & ~0xfffu) + 0x1000 - r.below(4); // of 4 KB
            else if (where == 2) la = (la & ~0xffffu) + 0x10000 - r.below(4); // of 64 KB
            else if (where < 6) la += r.below(64) * 4;
            else la += r.below(256);
            const uint32_t fc = 0x10 | r.below(7);
            static const uint16_t kPlain[] = {0x2239, 0x3239, 0x1239, 0x23c1, 0x33c1, 0x13c1, 0x52b9, 0xd179,
                                              0x2239, 0x23c2, 0x4279, 0x4aba, 0x2439, 0x4ab9, 0x4639};
            const uint32_t op = r.below(user ? 80 : 100);
            if (op < 50) {
                const uint16_t code = kPlain[r.below(sizeof kPlain / sizeof kPlain[0])];
                if (code == 0x4aba) w.words(code, r.below(0x1000)); // TST.L (d16,PC)
                else w.absolute(code, la);
            } else if (op < 54) w.absolute(0x48f9, 0x000f, la);     // MOVEM.L D0-D3,la
            else if (op < 58) w.absolute(0x4cf9, 0x000f, la);       // MOVEM.L la,D0-D3
            else if (op < 61) w.absolute(0x4af9, la);               // TAS
            else if (op < 64) w.absolute(0x0ef9, 0x0040, la);       // CAS.L D0,D1,la
            else if (op < 68) w.absolute(0xe9f9, 0x20c0, la);       // BFEXTU la{3:32},D2
            else if (op < 71) w.absolute(0xeff9, 0x1154, la);       // BFINS D1,la{5:20}
            else if (op < 76) w.absolute(0x4879, la);               // PEA
            else if (op < 78) w.word(0x201f);                       // MOVE.L (A7)+,D0
            else if (op < 80) w.word(0x5282);                       // ADDQ.L #1,D2
            // Privileged from here on
            else if (op < 84) w.absolute(0x0eb9, r.chance(50) ? 0x1000 : 0x1800, la); // MOVES.L
            else if (op < 86) w.word(0x7000 | r.below(7)), w.words(0x4e7b, r.below(2)); // MOVEC to SFC, DFC
            else if (op < 87) w.words(0xf000, 0x2400);                                  // PFLUSHA
            else if (op < 89) w.words(0xf000, 0x3000 | r.below(8) << 5 | fc);           // PFLUSH FC,#mask
            else if (op < 91) w.absolute(0xf039, 0x3800 | r.below(8) << 5 | fc, la);    // PFLUSH FC,#mask,la
            else if (op < 93) w.absolute(0xf039, 0x2000 | r.below(2) << 9 | fc, la);    // PLOADW, PLOADR
            else if (op < 96) w.absolute(0xf039, 0x8000 | (r.chance(70) ? 0 : 7u << 10) | r.below(2) << 9 | fc, la);
            else if (op < 98) // PMOVE TTS,TT0 or TT1, with or without FD
                w.absolute(0xf039, 0x0800 | r.below(2) << 10 | r.below(2) << 8, TTS + r.below(8) * 4);
            else { // MOVEC to CACR
                static const uint32_t kCacr[] = {0, 0, 1, 0x100, 0x2101, 0x0301, 0x0103, 0x0808, 0x2909,
                                                   0x0111, 0x1100, 0x1111, 0x3111}; // IBE, DBE
                w.absolute(0x203c, kCacr[r.below(sizeof kCacr / sizeof kCacr[0])]);
                w.words(0x4e7b, 0x0002);
            }
        }
        w.word(user ? 0x4e40 : 0x4ed6); // TRAP #0 or JMP (A6)
    }
}

class M68030 : public Tested {
public:
    bool select(m68k::Cpu& cpu) const override { return cpu.setModel(m68k::Model::M68030); }
    void build(Machine& m, Random& r) const override {
        buildTables(m, r);
        buildProgram(m, r);
    }
    void toggle(m68k::Cpu& cpu, Random& r) const override {
        m68k::MmuRegisters m;
        cpu.getMmuRegisters(m);
        m.tt0 ^= r.chance(50) ? 0x8000u : 0u;
        m.tt1 ^= r.chance(50) ? 0x8000u : 0u;
        (void)!cpu.setMmuRegisters(m);
    }
    void turnOff(m68k::Cpu& cpu) const override {
        m68k::MmuRegisters m;
        cpu.getMmuRegisters(m);
        m.tc &= 0x7fffffffu;
        (void)!cpu.setMmuRegisters(m);
    }
    bool note(m68k::Cpu& cpu, Record& rec, bool) const override {
        m68k::MmuRegisters m;
        cpu.getMmuRegisters(m);
        rec.mmusr = m.mmusr;
        for (uint32_t v : {m.tc, m.tt0, m.tt1, (uint32_t)(m.crp >> 32), (uint32_t)m.crp, (uint32_t)(m.srp >> 32),
                           (uint32_t)m.srp})
            mix(rec.registers, v);
        const m68k::detail::CpuCore& c = *coreOf(cpu);
        for (uint32_t v : c.atcTag_) mix(rec.atc, v);
        for (uint32_t v : c.atcData_) mix(rec.atc, v);
        mix(rec.atc, c.atcUsed_), mix(rec.atc, c.atcNext_);
        return (m.tc & 0x80000000u) != 0;
    }
};

} // namespace

int main(int argc, char** argv) { return compareRuns(M68030(), argc, argv); }
