// What the programs of tests/equiv060 do, for equiv060 -s: to see what they do not reach. Included by equiv060.cpp.
// Counted with step(), so a slice is not the same as in the comparison (endRun() does nothing here).
#pragma once
#include <map>
#include <string>

static bool counting = false;

enum { SETTINGS = 12 };
static const char* const settingNames[SETTINGS] = {
    "68060", "68LC060", "68EC060", "superscalar dispatch", "branch cache", "NAD", "NAI", "DPI", "FOC", "FIC",
    "8 KB pages (MMU on)", "FOTC or FITC (MMU on)"};
struct Stats {
    uint64_t steps = 0, clocks = 0, paired = 0, again = 0, changed = 0, halts = 0, user = 0, traced = 0;
    uint64_t vectors[256] = {}, ops[65536] = {};
    uint64_t sampled = 0, hits[4] = {}, misses[4] = {}, pushed = 0; // instructions, data; the two ATCs
    uint64_t stalls[8] = {}, stallSamples = 0, bus = 0, line = 0, fpu = 0;
    uint32_t seen[MEM / 2] = {}; // the word last executed at an address | 0x10000
    uint64_t cacr[8] = {}, translated = 0, settings[SETTINGS] = {}, modes[4] = {}, translations = 0;
};
static Stats& stats() {
    static Stats* const s = new Stats;
    return *s;
}

// The name of a group of opcodes
static const char* groupOf(uint16_t op) {
    const int mode = (op >> 3) & 7, reg = op & 7, sz = (op >> 6) & 3, om = (op >> 6) & 7;
    switch (op >> 12) {
    case 0:
        if (op & 0x100) return mode == 1 ? "MOVEP" : sz ? "BCHG/BCLR/BSET Dn" : "BTST Dn";
        if (((op >> 9) & 7) == 4) return sz ? "BCHG/BCLR/BSET #" : "BTST #";
        if ((op & 0xbf) == 0x3c) return op & 0x40 ? "ORI/ANDI/EORI SR" : "ORI/ANDI/EORI CCR";
        if (sz == 3) return op == 0xcfc || op == 0xefc ? "CAS2" : op & 0x800 ? "CAS" : "CHK2/CMP2";
        if ((op & 0xe00) == 0xe00) return "MOVES";
        return (op & 0xe00) == 0xc00 ? "CMPI" : "ORI/ANDI/SUBI/ADDI/EORI";
    case 1: case 2: case 3: return om == 1 ? "MOVEA" : mode <= 1 && om == 0 ? "MOVE Rn,Dn" : "MOVE";
    case 4:
        if (op == 0x4e70) return "RESET";
        if (op == 0x4e71) return "NOP";
        if (op == 0x4e72) return "STOP";
        if (op == 0x4e73) return "RTE";
        if (op == 0x4e74) return "RTD";
        if (op == 0x4e75) return "RTS";
        if (op == 0x4e76) return "TRAPV";
        if (op == 0x4e77) return "RTR";
        if ((op & 0xfffe) == 0x4e7a) return op & 1 ? "MOVEC to" : "MOVEC from";
        if (op == 0x4afc) return "ILLEGAL";
        if (op == 0x4acc) return "PULSE";
        if (op == 0x4ac8) return "HALT";
        if ((op & 0xfff8) == 0x4808 || (op & 0xfff8) == 0x4e50) return "LINK";
        if ((op & 0xfff8) == 0x4e58) return "UNLK";
        if ((op & 0xfff0) == 0x4e60) return "MOVE USP";
        if ((op & 0xfff0) == 0x4e40) return "TRAP";
        if ((op & 0xfff8) == 0x4840) return "SWAP";
        if ((op & 0xfff8) == 0x4848) return "BKPT";
        if ((op & 0xfff8) == 0x4880 || (op & 0xfff8) == 0x48c0 || (op & 0xfff8) == 0x49c0) return "EXT/EXTB";
        if ((op & 0x140) == 0x100) return "CHK";
        if ((op & 0x1c0) == 0x1c0 && (op & 0x100)) return "LEA";
        if ((op & 0xffc0) == 0x4c00) return "MULx.L";
        if ((op & 0xffc0) == 0x4c40) return "DIVx.L";
        if ((op & 0xffc0) == 0x4e80) return "JSR";
        if ((op & 0xffc0) == 0x4ec0) return "JMP";
        if ((op & 0xfb80) == 0x4880) return op & 0x400 ? "MOVEM to Rn" : "MOVEM to memory";
        if ((op & 0xffc0) == 0x4840) return "PEA";
        if ((op & 0xffc0) == 0x4800) return "NBCD";
        if ((op & 0xffc0) == 0x4ac0) return "TAS";
        if ((op & 0xf9c0) == 0x40c0) return op & 0x400 ? "MOVE to SR/CCR" : "MOVE from SR/CCR";
        if ((op & 0xff00) == 0x4a00) return "TST";
        if ((op & 0xff00) == 0x4200) return "CLR";
        if ((op & 0xff00) == 0x4000) return "NEGX";
        return "NEG/NOT";
    case 5: return sz < 3 ? "ADDQ/SUBQ" : mode == 1 ? "DBcc" : mode == 7 && reg > 1 ? "TRAPcc" : "Scc";
    case 6: return (op & 0xf00) == 0x100 ? "BSR" : (op & 0xf00) ? "Bcc" : "BRA";
    case 7: return "MOVEQ";
    case 8: case 9: case 11: case 12: case 13: {
        const int l = op >> 12;
        if (sz == 3) return l == 8 ? "DIVx.W" : l == 12 ? "MULx.W" : "ADDA/SUBA/CMPA";
        if (om >= 4 && mode <= 1) {
            if (l == 8) return om == 4 ? "ABCD/SBCD" : "PACK/UNPK";
            if (l == 12) return om == 4 ? "ABCD/SBCD" : "EXG";
            if (l == 11) return mode ? "CMPM" : "EOR";
            return "ADDX/SUBX";
        }
        if (om >= 4) return "ADD/SUB/AND/OR/EOR Dn,<mem>";
        return l == 11 ? "CMP" : "ADD/SUB/AND/OR <ea>,Dn";
    }
    case 14: return sz < 3 ? "shift Dn" : op & 0x800 ? "bit field" : "shift memory";
    case 15:
        if (op == 0xf800) return "LPSTOP";
        if ((op & 0xffc0) == 0xf200) return "FP general";
        if ((op & 0xff80) == 0xf280) return "FBcc/FNOP";
        if ((op & 0xff80) == 0xf300) return op & 0x40 ? "FRESTORE" : "FSAVE";
        if ((op & 0xff00) == 0xf400) return op & 0x20 ? "CPUSH" : "CINV";
        if ((op & 0xffe0) == 0xf500) return "PFLUSH";
        if ((op & 0xffb8) == 0xf588) return "PLPA";
        if (op >= 0xf600 && op < 0xf628) return "MOVE16";
        return "line F, other";
    default: return "line A";
    }
}

static void countStep() {
    Stats& s = stats();
    static Saved before, after;
    const bool sample = s.steps % 64 == 0;
    if (sample) save(before);
    m68k::Registers g;
    cpu->getRegisters(g);
    const int used = cpu->step();
    s.steps++;
    s.clocks += (uint64_t)used;
    if (cpu->halted()) {
        s.halts++;
        return;
    }
    const uint32_t pc = cpu->pc();
    if (pc >= STUBS && pc < HANDLERS && !(pc & 15)) s.vectors[(pc - STUBS) >> 4]++;
    s.ops[g.prefetch[0]]++;
    if (!(g.sr & 0x2000)) s.user++;
    if (g.sr & 0x8000) s.traced++;
    if (used == 0) s.paired++;
    uint32_t& seen = s.seen[(g.pc & (MEM - 1)) >> 1];
    if (seen) s.again++;
    if (seen && seen != (0x10000u | g.prefetch[0])) s.changed++;
    seen = 0x10000u | g.prefetch[0];
    if (!sample) return;
    save(after);
    s.sampled++;
    const uint32_t c = before.c.cacr;
    s.cacr[(c >> 31) | (c >> 14 & 2) | (c >> 27 & 4)]++;
    const uint32_t tc = before.m.registers.tc;
    const bool on = (tc & 0x8000) != 0;
    if (on) s.translated++;
    m68k::Control060Registers x;
    cpu->getControl060Registers(x);
    const bool is[SETTINGS] = {
        before.c.model == Model::M68060, before.c.model == Model::M68LC060, before.c.model == Model::M68EC060,
        (x.pcr & 1) != 0, (c & 0x00800000u) != 0, (c & 0x40000000u) != 0, (c & 0x4000) != 0, (c & 0x10000000u) != 0,
        (c & 0x08000000u) != 0, (c & 0x2000) != 0, on && (tc & 0x4000), on && (tc & 0x0c00)};
    for (int k = 0; k < SETTINGS; k++) s.settings[k] += is[k];
    for (int k = 0; k < 64; k++) // the entries of the data ATC
        if (on && (before.m.data.tag[k] & 1)) s.modes[before.m.data.data[k] >> 5 & 3]++, s.translations++;
    for (int k = 0; k < 4; k++) {
        int made = 0;
        bool moved;
        if (k < 2) {
            const Cache060State::Lines &x = k ? before.k.data : before.k.inst, &y = k ? after.k.data : after.k.inst;
            for (int i = 0; i < 512; i++) {
                if ((y.tag[i] & 1) && ((x.tag[i] ^ y.tag[i]) & 0xfffffc01u)) {
                    made++;
                    if (x.tag[i] & 2) s.pushed++;
                }
            }
            moved = x.counter != y.counter;
        } else {
            const Mmu060State::Atc &x = k == 3 ? before.m.data : before.m.inst, &y = k == 3 ? after.m.data : after.m.inst;
            for (int i = 0; i < 64; i++) made += (y.tag[i] & 1) && x.tag[i] != y.tag[i];
            moved = x.counter != y.counter;
        }
        if (made) s.misses[k]++;
        else if (moved) s.hits[k]++;
    }
    const Cache060State::Timing& t = after.k.timing;
    if (t.pairable) s.stallSamples++, s.stalls[t.lastStall < 7 ? t.lastStall : 7]++;
    s.bus += t.busBusy != 0, s.line += t.lineBusy != 0, s.fpu += t.fpuBusy != 0;
}
static void countedSlice(Rng& r) {
    const uint64_t end = stats().clocks + 1 + r.below(r.one(10) ? 20000 : 2560);
    ev.on = true;
    for (int n = 0; n < 20000 && stats().clocks < end && !cpu->halted(); n++) countStep();
    ev.on = false;
}

static void printStats() {
    const Stats& s = stats();
    const double n = (double)(s.steps ? s.steps : 1) / 100;
    printf("%llu steps, %llu clocks, %llu halts\n", (unsigned long long)s.steps, (unsigned long long)s.clocks,
           (unsigned long long)s.halts);
    printf("%.1f%% in user mode, %.1f%% traced, %.1f%% take 0 clocks (paired)\n", (double)s.user / n,
           (double)s.traced / n, (double)s.paired / n);
    printf("%.1f%% at an address that ran before in the seed, %.2f%% there with another opcode\n", (double)s.again / n,
           (double)s.changed / n);
    std::map<std::string, uint64_t> groups, forms;
    for (uint32_t op = 0; op < 65536; op++) {
        if (!s.ops[op]) continue;
        const char* const g = groupOf((uint16_t)op);
        groups[g] += s.ops[op];
        forms[g]++;
    }
    printf("\ngroup: percent of the steps, different opcodes\n");
    for (std::map<std::string, uint64_t>::const_iterator i = groups.begin(); i != groups.end(); ++i)
        printf("  %-28s %8.3f %6llu\n", i->first.c_str(), (double)i->second / n, (unsigned long long)forms[i->first]);
    printf("\nvector: times\n");
    uint64_t others = 0;
    for (int v = 0; v < 256; v++) {
        if (v >= 64) others += s.vectors[v];
        else if (s.vectors[v]) printf("  %3d %10llu\n", v, (unsigned long long)s.vectors[v]);
    }
    printf("  64-255 %7llu\n", (unsigned long long)others);
    const double m = (double)(s.sampled ? s.sampled : 1) / 100;
    static const char* const names[4] = {"instruction cache", "data cache", "instruction ATC", "data ATC"};
    printf("\nof one step in 64 (%llu): percent that only hit, as far as the counter shows it, percent that make an entry\n",
           (unsigned long long)s.sampled);
    for (int k = 0; k < 4; k++)
        printf("  %-18s %6.1f %6.1f\n", names[k], (double)s.hits[k] / m, (double)s.misses[k] / m);
    printf("  a dirty line replaced %.2f; MMU on %.1f\n", (double)s.pushed / m, (double)s.translated / m);
    printf("  after the step the bus is busy %.1f, a line is read %.1f, the FPU is busy %.1f\n", (double)s.bus / m,
           (double)s.line / m, (double)s.fpu / m);
    printf("  CACR (store buffer, instruction cache, data cache):");
    for (int k = 0; k < 8; k++) printf(" %d%d%d %.1f", k >> 2, k >> 1 & 1, k & 1, (double)s.cacr[k] / m);
    printf("\n  settings:");
    for (int k = 0; k < SETTINGS; k++) printf("%s %s %.1f", k ? "," : "", settingNames[k], (double)s.settings[k] / m);
    const double t = (double)(s.translations ? s.translations : 1) / 100;
    printf("\n  entries of the data ATC: write-through %.1f, copyback %.1f, not cached: precise %.1f, imprecise %.1f",
           (double)s.modes[0] / t, (double)s.modes[1] / t, (double)s.modes[2] / t, (double)s.modes[3] / t);
    printf("\n  in Bus calls, times: addCycles() %llu, setIPL() %llu, endRun() %llu, busError() at most %llu, snoop %llu,"
           " fast page %llu, code changed %llu",
           (unsigned long long)events[0], (unsigned long long)events[1], (unsigned long long)events[2],
           (unsigned long long)events[3], (unsigned long long)events[4], (unsigned long long)events[5],
           (unsigned long long)events[6]);
    printf("\n  stall of an instruction that another may join (%llu):", (unsigned long long)s.stallSamples);
    for (int k = 0; k < 8; k++)
        printf(" %d: %.1f", k, 100.0 * (double)s.stalls[k] / (double)(s.stallSamples ? s.stallSamples : 1));
    printf("\n");
}
