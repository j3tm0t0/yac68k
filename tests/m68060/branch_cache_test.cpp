// The branch cache of the MC68060 (UM60 5.11), and branches folded on what is before them (10-8).
//
// The manual gives the size (256 entries, 4 to a set), what clears them (CABC and CUBC of the CACR, CINV and CPUSH of the
// instruction cache) and the times (Tables 10-17, 10-18: timing_tables.h). The rest are the choices of the README, which
// the model here has once more, written from there: the set, the count of an entry, which branch gets one, and which
// entry goes.
//
// 1. Loops by hand, among them the one that was measured on a real MC68060: ADDQ.L, TST.B (An) and Bcc in one clock
// 2. Random branches and jumps at random addresses, in user and supervisor mode, with everything that clears entries:
//    the clocks of each one and the saved state against the model
// 3. Cache060State: states of version 1, and damaged ones
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <map>
#include <memory>
#include <vector>

#include "timing_tables.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

using namespace m68060;

const uint32_t RAM = 0x100000, CODE = 0x10000, DATA = 0x8000, HANDLERS = 0x1000;
const uint32_t EDC = 1u << 31, EBC = 1u << 23, CABC = 1u << 22, CUBC = 1u << 21, EIC = 1u << 15;

struct Memory : public m68k::Bus {
    uint8_t ram[RAM];
    uint8_t read8(uint32_t a, int) override { return ram[a % RAM]; }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)(ram[a % RAM] << 8 | ram[(a + 1) % RAM]); }
    void write8(uint32_t a, uint8_t v, int) override { ram[a % RAM] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        ram[a % RAM] = (uint8_t)(v >> 8);
        ram[(a + 1) % RAM] = (uint8_t)v;
    }
    void w(uint32_t a, uint32_t v) { write16(a, (uint16_t)v, 5); }
    void l(uint32_t a, uint32_t v) { w(a, v >> 16), w(a + 2, v); }
};

Memory memory;
m68k::Cpu cpu(&memory);
m68k::M68060Unit unit;
m68k::M68060Fpu fpu;
alignas(void*) unsigned char extension[m68k::Cpu::extensionSize(3)];
std::unique_ptr<m68k::Cache060State> state(new m68k::Cache060State), other(new m68k::Cache060State);

int checks = 0, failures = 0;
bool check(const char* what, uint32_t number, uint64_t got, uint64_t want) {
    checks++;
    if (got == want) return true;
    if (++failures <= 30) printf("  %s %u: got %llu, want %llu\n", what, number, (unsigned long long)got, (unsigned long long)want);
    return false;
}

void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    check("setControlRegisters()", 0, cpu.setControlRegisters(c), 1);
}

void go(uint32_t pc, uint16_t sr) {
    m68k::Registers r = m68k::Registers();
    r.a[0] = DATA;
    r.usp = 0x7000;
    r.ssp = 0x6000;
    r.sr = sr;
    r.pc = pc;
    r.prefetch[0] = memory.read16(pc, 6);
    r.prefetch[1] = memory.read16(pc + 2, 6);
    cpu.setRegisters(r);
}

// Table 10-17 and 10-18
template <size_t N> const Row& row(const Row (&rows)[N], const char* name) {
    for (const Row& r : rows)
        if (!strcmp(r.name, name)) return r;
    check(name, 0, 0, 1);
    return rows[0];
}

// ---- The model

enum { BCC, DBRA, BRA, BSR, JMP, JSR, KINDS };
struct Model {
    struct Entry {
        bool valid, super;
        uint32_t pc;
        int count;
    } entry[64][4];
    int next;
    bool on;
    Model() { memset(this, 0, sizeof *this); }
    // The column of Table 10-17
    int branch(uint32_t pc, bool super, bool taken, bool backward) {
        const int plain = (backward ? BACKWARD_TAKEN : FORWARD_TAKEN) + !taken;
        if (!on) return plain;
        Entry* const set = entry[(pc >> 2) & 63];
        for (int i = 0; i < 4; i++) {
            Entry& e = set[i];
            if (!e.valid || e.pc != pc || e.super != super) continue;
            const bool expected = e.count >= 2;
            e.count += taken ? e.count < 3 : -(e.count > 0);
            return expected != taken ? MISPREDICTED : taken ? PREDICTED_TAKEN : PREDICTED_NOT_TAKEN;
        }
        if (taken) {
            int i = 0;
            while (i < 4 && set[i].valid) i++;
            if (i == 4) i = next, next = (next + 1) % 4;
            set[i].valid = true;
            set[i].super = super;
            set[i].pc = pc;
            set[i].count = 3;
        }
        return plain;
    }
    void clear(bool userOnly) {
        for (int s = 0; s < 64; s++)
            for (int i = 0; i < 4; i++)
                if (!userOnly || !entry[s][i].super) entry[s][i].valid = false;
    }
    uint32_t word(int i) const { // as in Cache060State
        const Entry& e = entry[i / 4][i % 4];
        return e.valid ? (e.pc & 0xffffff00u) | (e.pc & 2) << 6 | (e.super ? 0x40u : 0) | 4 | (uint32_t)e.count : 0;
    }
};

// ---- 1. Loops

void superscalar(bool on) {
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    c.pcr = (c.pcr & ~1u) | on;
    check("setControl060Registers()", 0, cpu.setControl060Registers(c), 1);
}

// The clocks of `passes` passes of the loop, which begins at CODE, when it has run for a while
uint64_t loop(std::vector<uint16_t> words, int steps, int passes) {
    for (size_t i = 0; i < words.size(); i++) memory.w(CODE + 2 * (uint32_t)i, words[i]);
    memory.w(CODE + 2 * (uint32_t)words.size(), 0x4e71);
    memory.w(CODE + 2 * (uint32_t)words.size() + 2, 0x4e71);
    memory.w(0x3000, 0xf4d8); // CINVA BC
    memory.w(0x3002, 0x4e71);
    go(0x3000, 0x2700);
    cpu.step();
    go(CODE, 0x2700);
    for (int i = 0; i < 10 * steps; i++) cpu.step();
    const uint64_t c = cpu.cycles();
    for (int i = 0; i < passes * steps; i++) cpu.step();
    return cpu.cycles() - c;
}

void loops() {
    setCacr(EDC | EBC | EIC);
    superscalar(true);
    memory.ram[DATA] = 1; // TST.B clears Z
    // The loop of a benchmark, 1.0 clock per pass on a real MC68060 at 50 MHz: ADDQ.L #1,D0; TST.B (A0); BNE
    check("ADDQ.L, TST.B, BNE", 0, loop({0x5280, 0x4a10, 0x66fa}, 3, 100), 100);
    check("ADDQ.L, BNE", 0, loop({0x5280, 0x66fc}, 2, 100), 100);
    // A pair and one more
    check("ADDQ.L, TST.B, ADDQ.L, BNE", 0, loop({0x5280, 0x4a10, 0x5281, 0x66f8}, 4, 100), 200);
    // Branches are not folded on each other: one of two takes 1
    check("BRA to itself", 0, loop({0x60fe}, 1, 100), 50);
    check("BRA, BRA", 0, loop({0x6000, 0x0002, 0x60fa}, 2, 100), 100);
    check("ADDQ.L, BRA, BRA", 0, loop({0x5280, 0x6000, 0x0002, 0x60f8}, 3, 100), 200);
    superscalar(false);
    check("ADDQ.L, TST.B, BNE, ESS off", 0, loop({0x5280, 0x4a10, 0x66fa}, 3, 100), 200);
    setCacr(EDC | EIC);
    check("ADDQ.L, TST.B, BNE, EBC off", 0, loop({0x5280, 0x4a10, 0x66fa}, 3, 100), 500);
}

// ---- 2. Random branches

struct Random {
    uint32_t s;
    explicit Random(uint32_t seed) : s(seed * 2654435761u ^ 0x9e3779b9u) {}
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s * 0x9e3779b1u >> 4;
    }
    uint32_t below(uint32_t n) { return next() % n; }
};

// A branch alone, with the words around it NOP. After an instruction of more than 0 clocks, so none of its own is added
struct Branch {
    uint32_t pc, to;
    int kind;
    uint32_t likely; // of 8 times
};

void random(uint32_t seed, long counts[]) {
    Random r(seed);
    Model model;
    superscalar(false);
    memory.w(0x3000, 0xf4d8); // CINVA BC
    memory.w(0x3002, 0x4e71);
    go(0x3000, 0x2700);
    cpu.step();
    m68k::Mmu060Registers mmu;
    mmu.tc = 0x100; // copyback: the pushes of BSR and JSR stay in the data cache
    check("setMmu060Registers()", 0, cpu.setMmu060Registers(mmu), 1);
    cpu.saveCache060State(*state);
    model.next = state->branches.counter;
    for (uint32_t a = CODE; a < CODE + 0x8000; a += 2) memory.w(a, 0x4e71);
    // Few sets, so that they are full
    std::vector<Branch> all;
    std::map<uint32_t, int> used;
    for (int tries = 0; tries < 400 && all.size() < 60; tries++) {
        Branch b;
        b.pc = CODE + 0x1000 + 0x100 * r.below(0x40) + 4 * r.below(8) * r.below(2) + 2 * r.below(2);
        b.kind = (int)r.below(KINDS);
        b.to = b.pc + (r.below(2) ? 0x40 + 2 * r.below(16) : 0u - 0x40 - 2 * r.below(16));
        b.likely = 1 + r.below(7);
        bool room = true;
        for (uint32_t a = b.pc - 8; a < b.pc + 12; a += 2) room &= !used.count(a);
        for (uint32_t a = b.to; a < b.to + 8; a += 2) room &= !used.count(a);
        if (!room) continue;
        for (uint32_t a = b.pc - 4; a < b.pc + 8; a += 2) used[a] = 1;
        const uint32_t d = b.to - b.pc - 2;
        if (b.kind == BCC) memory.w(b.pc, 0x6600), memory.w(b.pc + 2, d); // BNE
        if (b.kind == DBRA) memory.w(b.pc, 0x51c8), memory.w(b.pc + 2, d);
        if (b.kind == BRA) memory.w(b.pc, 0x6000 | (d & 0xff));
        if (b.kind == BSR) memory.w(b.pc, 0x6100), memory.w(b.pc + 2, d);
        if (b.kind == JMP) memory.w(b.pc, 0x4efa), memory.w(b.pc + 2, d);
        if (b.kind == JSR) memory.w(b.pc, 0x4eb9), memory.l(b.pc + 2, b.to);
        all.push_back(b);
    }
    const Row* const rows[KINDS] = {&row(BRANCH, "Bcc"), &row(BRANCH, "DBRA"), &row(BRANCH, "BRA"), &row(BRANCH, "BSR"),
                                    &row(JUMP, "JMP (d16,PC)"), &row(JUMP, "JSR xxx.WL")};
    uint32_t cacr = EDC | EIC | EBC;
    setCacr(cacr);
    model.on = true;
    for (int i = 0; i < 4000; i++) {
        const uint32_t what = r.below(900);
        if (what < 6) { // MOVEC D0,CACR; CINV, CPUSH
            static const uint16_t clears[] = {0xf488, 0xf490, 0xf498, 0xf4a8, 0xf4b0, 0xf4b8, 0xf4d8, 0xf458, 0xf478, 0xf448};
            const uint32_t v = cacr | (what == 0 ? CABC : what == 1 ? CUBC : 0u) | (what == 2 ? CABC | CUBC : 0u);
            const uint16_t op = clears[r.below(10)];
            memory.w(0x3000, what < 4 ? 0x4e7b : op); // (CINV and CPUSH with (A0))
            memory.w(0x3002, what < 4 ? 0x0002 : 0x4e71);
            m68k::Registers g;
            go(0x3000, 0x2700);
            cpu.getRegisters(g);
            g.d[0] = v;
            cpu.setRegisters(g);
            cpu.step();
            if (what < 4 && (v & (CABC | CUBC))) model.clear(!(v & CABC));
            if (what >= 4 && (op & 0x80)) model.clear(false);
            counts[0]++;
        } else if (what < 9) {
            cacr ^= EBC;
            setCacr(cacr); // the entries stay
            model.on = (cacr & EBC) != 0;
        } else if (what < 11) { // the state goes to a CPU with an empty branch cache and back
            cpu.saveCache060State(*state);
            memset(other.get(), 0, sizeof *other);
            other->version = m68k::Cache060State::VERSION;
            other->model = m68k::Model::M68060;
            check("the empty state", seed, cpu.loadCache060State(*other), 1);
            check("the state", seed, cpu.loadCache060State(*state), 1);
        }
        const Branch& b = all[r.below(r.below(2) ? (uint32_t)all.size() : 12)];
        const bool super = r.below(3) != 0;
        const bool taken = b.kind > DBRA || r.below(8) < b.likely;
        uint64_t clocks = 0;
        for (int pass = 0; pass < 2; pass++) {
            // The first pass with the branch cache off, so that all lines are in the caches
            setCacr(pass ? cacr : cacr & ~EBC);
            go(b.pc - 4, super ? 0x2700 : 0);
            m68k::Registers g;
            cpu.getRegisters(g);
            g.d[0] = b.kind == DBRA && taken ? 5 : 0;
            if (!taken) g.sr |= 4; // Z
            cpu.setRegisters(g);
            cpu.step();
            cpu.step();
            const uint64_t c = cpu.cycles();
            cpu.step();
            clocks = cpu.cycles() - c;
            check("the way of", b.pc, cpu.pc(), taken ? b.to : b.pc + 4);
        }
        const bool backward = b.to < b.pc;
        int column = model.branch(b.pc, super, taken, backward);
        if (b.kind >= BRA && column == MISPREDICTED) column = (backward ? BACKWARD_TAKEN : FORWARD_TAKEN);
        counts[1 + column]++;
        if (!check("clocks", b.pc, clocks, (uint64_t)atoi(rows[b.kind]->cells[column]))) return;
    }
    cpu.saveCache060State(*state);
    for (int i = 0; i < 256; i++) check("entry", (uint32_t)i, state->branches.entry[i], model.word(i));
    check("the counter", seed, state->branches.counter, (uint64_t)model.next);
}

// ---- 3. The state

void states() {
    cpu.saveCache060State(*state);
    check("the version", 0, state->version, 2);
    const auto tries = [](const char* what, bool good) { check(what, 0, cpu.loadCache060State(*state), good); };
    memset(&state->branches, 0, sizeof state->branches);
    const uint32_t entry = 0x12345600 | 0x80 | 0x40 | 4;
    state->branches.entry[5] = entry | 3;
    tries("an entry", true);
    cpu.saveCache060State(*other);
    check("the entry", 0, other->branches.entry[5], entry | 3);
    state->branches.entry[7] = entry;
    tries("an address twice in a set", false);
    state->branches.entry[7] = entry ^ 0x40;
    tries("user and supervisor", true);
    state->branches.entry[7] = entry ^ 4;
    tries("an entry that is not valid", false);
    for (uint32_t bit = 8; bit < 0x40; bit *= 2) {
        state->branches.entry[7] = 0x9900 | 4 | bit;
        tries("a bit that no entry has", false);
    }
    state->branches.entry[7] = 0;
    state->branches.counter = 4;
    tries("the counter", false);
    // Version 1 has no branches
    state->version = 1;
    tries("version 1", true);
    cpu.saveCache060State(*other);
    check("no entry after it", 0, other->branches.entry[5] | other->branches.counter, 0);
    state->version = 3;
    tries("version 3", false);
    state->version = 0;
    tries("version 0", false);
    // loadState() empties it like the caches
    state->version = 2;
    state->branches.counter = 1;
    tries("version 2", true);
    static m68k::CpuState s;
    cpu.saveState(s);
    check("loadState()", 0, cpu.loadState(s), 1);
    cpu.saveCache060State(*other);
    check("no entry after loadState()", 0, other->branches.entry[5] | other->branches.counter, 0);
    // So does the change to a 68060
    tries("version 2 again", true);
    check("setModel()", 0, cpu.setModel(m68k::Model::M68000) && cpu.setModel(m68k::Model::M68060), 1);
    cpu.saveCache060State(*other);
    check("no entry after setModel()", 0, other->branches.entry[5] | other->branches.counter, 0);
}

} // namespace

int main() {
    if (!cpu.set68060(&unit, &fpu) || !cpu.setModel(m68k::Model::M68060) ||
        !cpu.setExtension(extension, sizeof extension)) {
        printf("the CPU cannot be a 68060\n");
        return 1;
    }
    for (uint32_t v = 0; v < 256; v++) memory.l(4 * v, HANDLERS);
    memory.w(HANDLERS, 0x60fe);
    loops();
    long counts[8] = {};
    for (uint32_t seed = 1; seed <= 40; seed++) random(seed, counts);
    for (int i = 0; i < 8; i++) check("enough of each kind", (uint32_t)i, counts[i] > 100, 1);
    states();
    printf("%d checks, %d failures; %ld clears, %ld predicted, %ld incorrectly\n", checks, failures, counts[0],
           counts[1 + PREDICTED_TAKEN] + counts[1 + PREDICTED_NOT_TAKEN], counts[1 + MISPREDICTED]);
    return failures != 0;
}
