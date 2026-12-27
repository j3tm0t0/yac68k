// The clocks of the MC68060 (M14.15), from the M68060 User's Manual (UM60) section 10 and section 9 of the M14 design
// (issue #18). Each case runs NOP and then the instruction, once to fill the caches and once to measure; the time is
// that of the instruction in the second run. The memory has no wait states, so w = 2 in the formulas of 10.3.
//
// 1. Times of the tables, all accesses hits (10.2, 4.): rows, columns, the calculation of Table 10-5, footnotes.
// 2. The formulas of 10.3 for a miss: a line of instructions, a line of data, a read and a write not cached, the store
//    buffer, table searches with and without an update of U.
// 3. Misaligned operands (10.2, 5.), the wait of an instruction that synchronizes (10.2, 6.).
// 4. Branches with the branch cache off (the columns "not predicted") and on, and run()
//    with BRA to itself: two instructions in a row never take 0 clocks together.
// 5. Exceptions (Table 10-26).
// 6. The FPU (Table 10-25, 10-8): rows with their notes, the FPU beside the integer unit and the wait of the next FP
//    instruction, which nothing after loadState(), setRegisters(), a change of model or reset() leaves, and the
//    exceptions of an earlier instruction and of FMOVE to memory itself.
//
// The tables themselves are compared with an independent transcription in another test.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;
const char* title = "";

void check(const char* what, unsigned long long got, unsigned long long want) {
    if (got == want) return;
    failures++;
    printf("  %s: %s: got %llu, want %llu\n", title, what, got, want);
}
void expect(const char* what, bool ok) {
    if (ok) return;
    failures++;
    printf("  %s: %s\n", title, what);
}

const uint32_t CODE = 0x2000, SSP = 0x8000, A = 0x3000, B = 0x3100;
const uint32_t ROOTS = 0x5000, POINTERS = 0x5200, PAGES = 0x5400;
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
uint32_t handler(int v) { return 0x4000 + 0x10 * (uint32_t)v; }
const uint32_t EDC = 1u << 31, ESB = 1u << 29, EBC = 1u << 23, EIC = 1u << 15; // CACR

void writeError(uint32_t a, int fc);
void readError(uint32_t a, int fc);

class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    int reads = 0, writes = 0;     // data and table search cycles (not instruction fetches)
    uint32_t failAt = 0xffffffffu;     // a write there ends with a bus error
    uint32_t readFailAt = 0xffffffffu; // and a read there

    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffff];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) m[(a + (uint32_t)i) & 0xffff] = (uint8_t)v;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        if (a == readFailAt) readError(a, fc);
        if ((fc & 3) != 2) reads++;
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        if (a == failAt) writeError(a, fc);
        writes++;
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

Mem mem;
m68k::Cpu cpu(&mem);
m68k::M68060Unit unit;
m68k::M68060Fpu fpu;
void writeError(uint32_t a, int fc) { cpu.busError(a, true, fc); }
void readError(uint32_t a, int fc) { cpu.busError(a, false, fc); }

void setCacr(uint32_t v) {
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = v;
    expect("setControlRegisters() refused", cpu.setControlRegisters(c));
}
// The data in copyback mode by DTT0 (UM60 4-6), or the default mode, writethrough
void copyback(bool on) {
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.dtt0 = on ? 0x0000c000 | 1u << 5 : 0;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}
// Translation on: instructions transparent (ITT0), data through the tables, one page descriptor for each 4 KB page of
// the first 64 KB, mapped to itself. pageBits: the bits of the descriptor of A's page (U = 8, M = 0x10)
void mmu(uint32_t pageBits) {
    for (uint32_t a = ROOTS; a < PAGES + 0x100; a += 4) mem.put(a, 4, 0);
    mem.put(ROOTS, 4, POINTERS | 0xb); // UDT resident, U set
    mem.put(POINTERS, 4, PAGES | 0xb);
    for (uint32_t i = 0; i < 16; i++) mem.put(PAGES + 4 * i, 4, i << 12 | 0x19); // PDT resident, U, M
    mem.put(PAGES + 4 * (A >> 12), 4, (A & ~0xfffu) | pageBits | 1);
    m68k::Mmu060Registers r;
    cpu.getMmu060Registers(r);
    r.tc = 0x8000;
    r.urp = r.srp = ROOTS;
    r.itt0 = 0x0000c000; // all, cached writethrough
    r.dtt0 = r.dtt1 = 0;
    expect("setMmu060Registers() refused", cpu.setMmu060Registers(r));
}

// The program: NOP, then the words; D0 = 0, D1 = 5, A0 = A, A1 = B
m68k::Registers first;
void program(const char* name, std::initializer_list<uint16_t> words) {
    title = name;
    expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
    expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
    cpu.clearFastPages();
    for (uint32_t a = 0; a < 0x10000; a += 2) mem.put(a, 2, 0);
    for (int v = 0; v < 256; v++) {
        mem.put(4 * (uint32_t)v, 4, handler(v));
        mem.put(handler(v), 2, RTE);
        mem.put(handler(v) + 2, 2, NOP);
    }
    uint32_t a = CODE;
    mem.put(a, 2, NOP), a += 2;
    for (uint16_t w : words) mem.put(a, 2, w), a += 2;
    for (int i = 0; i < 8; i++) mem.put(a + 2 * (uint32_t)i, 2, NOP);
    cpu.getRegisters(first);
    memset(first.d, 0, sizeof first.d);
    first.pc = CODE;
    first.sr = 0x2700;
    first.ssp = SSP;
    first.a[0] = A;
    first.a[1] = B;
    first.d[1] = 5;
    first.prefetch[0] = NOP;
    first.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    setCacr(0);
    copyback(false);
}
// The clocks of the instruction after the NOP, or of the last of n; warm: run them once before
uint64_t measure(bool warm = true, int n = 1) {
    if (warm) {
        cpu.setRegisters(first);
        for (int i = 0; i <= n; i++) cpu.step();
    }
    cpu.setRegisters(first);
    for (int i = 0; i < n; i++) cpu.step();
    mem.reads = mem.writes = 0;
    const uint64_t c = cpu.cycles();
    cpu.step();
    return cpu.cycles() - c;
}
void setPcr(uint32_t v) {
    m68k::Control060Registers c;
    cpu.getControl060Registers(c);
    c.pcr = (c.pcr & ~0xffu) | v;
    expect("setControl060Registers() refused", cpu.setControl060Registers(c));
}
// The time of the second of two instructions (first, second: their words), all in the caches; ess: PCR ESS set
void pair(const char* name, std::initializer_list<uint16_t> words, uint64_t want, bool ess = true, int n = 2) {
    program(name, words);
    setCacr(EDC | EIC);
    copyback(true);
    setPcr(ess ? 1 : 0);
    check("clocks", measure(true, n), want);
    setPcr(0);
}
// The time of words with all in the caches, data in copyback mode
void hit(const char* name, std::initializer_list<uint16_t> words, uint64_t want, uint32_t cacr = EDC | EIC) {
    program(name, words);
    setCacr(cacr);
    copyback(true);
    check("clocks", measure(), want);
}

// 1. Tables 10-5 to 10-24, with hits
void testTables() {
    hit("MOVEQ #1,D0 (10-10)", {0x7001}, 1);
    hit("ADD.L (A0),D0 (10-9 op <ea>,Dn)", {0xd090}, 1);
    hit("ADD.L D0,(A0) (10-9 op Dn,<M>)", {0xd190}, 1);
    hit("ADDA.L (A0)+,A0 (10-9 footnote 1)", {0xd1d8}, 2);
    hit("ADDA.L (A1)+,A0 (10-9 An)", {0xd1d9}, 1);
    hit("MULU.L (A0),D1 (10-9)", {0x4c10, 0x1000}, 2);
    hit("MULU.L (8,A0,D0.L),D1 (footnote 3)", {0x4c30, 0x1000, 0x0808}, 3);
    hit("MULU.L (8,A0),D1 (footnote 3: not (d16,An))", {0x4c28, 0x1000, 0x0008}, 2);
    hit("DIVU.W D1,D0 (<= 22)", {0x80c1}, 22);
    hit("DIVU.L #5,D0 (38, immediate + 1)", {0x4c7c, 0x0000, 0x0000, 0x0005}, 39);
    hit("MOVE.L (A0),(A1) (10-7)", {0x2290}, 2);
    hit("MOVE.L #1,(A1) (10-7 #<data>)", {0x22bc, 0, 1}, 1);
    hit("MOVE.L (16,A0),(16,A1) (10-7)", {0x2368, 0x0010, 0x0010}, 2);
    hit("MOVE.L ([A0]),D0 (memory indirect + 2)", {0x2030, 0x0151}, 4);
    hit("MOVE.L D0,([A1]) (destination memory indirect + 2)", {0x2380, 0x0151}, 4);
    // The pointer is at A
    hit("MOVE.L ([$FFC,PC]),D0 (PC memory indirect + 2)", {0x203b, 0x0161, A - (CODE + 4)}, 4);
    hit("MOVE.L ([$FFC,PC]),(A1) (PC memory indirect + 2)", {0x22bb, 0x0161, A - (CODE + 4)}, 5);
    hit("MOVE.L (8,A0,D0.L),(0,A1,D0.L) (two indexed)", {0x2370, 0x0808, 0x0800}, 2);
    hit("MOVE.L (8,A0,D0.L),(0.L,A1,D0.L) (the second is full)", {0x23b0, 0x0808, 0x0930, 0, 0}, 3);
    hit("LEA (8,A0,D0.L),A2 (10-20)", {0x45f0, 0x0808}, 1);
    hit("LEA (8.W,A0,D0.L),A2 (10-20 bd)", {0x45f0, 0x0920, 0x0008}, 2);
    hit("LEA ([A0]),A2 (10-20 memory indirect)", {0x45f0, 0x0151}, 4);
    hit("PEA (16,A0) (10-20)", {0x4868, 0x0010}, 2);
    hit("MOVEM.L (A0),D0-D3 (n = 4)", {0x4cd0, 0x000f}, 4);
    hit("MOVEM.L D0-D3,-(A1) (n = 4)", {0x48e1, 0xf000}, 4);
    hit("MOVEM.L (16,A0),D0-D1 (n)", {0x4ce8, 0x0003, 0x0010}, 2);
    hit("MOVEM.L (8,A0,D0.L),D0-D1 (1 + n)", {0x4cf0, 0x0003, 0x0808}, 3);
    hit("CLR.L (A0) (10-12)", {0x4290}, 1);
    hit("CLR.L (16,A0) (10-12)", {0x42a8, 0x0010}, 1);
    hit("NEG.L (16,A0) (10-11 + 0)", {0x44a8, 0x0010}, 1);
    hit("NEG.L (0.L,A0) (10-11 + 1)", {0x44b0, 0x0170, 0, 0}, 2);
    hit("ADDI.L #1,(16,A0) (10-10)", {0x06a8, 0, 1, 0x0010}, 2);
    hit("ADDQ.L #1,A0 (10-10 An)", {0x5288}, 1);
    hit("BTST #1,(A0) (10-15)", {0x0810, 0x0001}, 1);
    hit("BTST #1,(16,PC) (10-15, as (d16,An))", {0x083a, 0x0001, 0x0010}, 2);
    hit("BSET D1,(A0) (10-14)", {0x03d0}, 1);
    hit("BFEXTU (A0){0:8},D0 (10-16)", {0xe9d0, 0x0008}, 6);
    hit("BFEXTU (A0){4:32},D0 (5 bytes)", {0xe9d0, 0x0100}, 8);
    hit("ASL.W (A0) (10-13)", {0xe1d0}, 1);
    hit("LSL.L #1,D0 (10-13)", {0xe388}, 1);
    hit("ADDX.L -(A0),-(A1) (10-21)", {0xd388}, 2);
    hit("CMPM.L (A0)+,(A1)+ (10-21)", {0xb388}, 2);
    hit("EXG D0,D1 (10-24)", {0xc141}, 1);
    hit("LINK A6,#-8 (10-24)", {0x4e56, 0xfff8}, 2);
    hit("SWAP D0 (10-24)", {0x4840}, 1);
    hit("CHK.W (18,PC),D1 (10-24 + 0)", {0x43ba, 0x000e}, 2); // the bound: NOP
    hit("MOVE.W (A0),CCR (10-24)", {0x44d0}, 1);
    hit("MOVE.W SR,(16,A0) (10-22 + 0)", {0x40e8, 0x0010}, 1);
    hit("ORI #$700,SR (10-22)", {0x007c, 0x0700}, 5);
    hit("MOVE #$2700,SR (10-22)", {0x46fc, 0x2700}, 12);
    hit("MOVEC VBR,D0 (10-24)", {0x4e7a, 0x0801}, 11);
    hit("MOVEC D0,TC (10-24)", {0x4e7b, 0x0003}, 15);
    hit("MOVEC D0,DFC (10-24)", {0x4e7b, 0x0001}, 12);
    hit("NOP (10-24)", {NOP}, 9);
    hit("RTS (10-19)", {0x4e75}, 7);
    hit("JMP (A0) (10-18 remaining)", {0x4ed0}, 5);
    hit("JMP ([A0]) (10-18 remaining + 3)", {0x4ef0, 0x0151}, 8);
    hit("TAS (A0) (10-11)", {0x4ad0}, 17);
    hit("CAS.L D0,D1,(A0) (10-11)", {0x0ed0, 0x0040}, 19);
    hit("CAS.L D0,D1,(0.L,A0) (10-11 + 1 + 1)", {0x0ef0, 0x0040, 0x0170, 0, 0}, 21);
    hit("CINVA DC (10-24, <= 17)", {0xf458}, 17);
}

// 2. Misses (10.3)
void testMisses() {
    program("a line of instructions: w+x+y+z", {0x7001}); // MOVEQ in the line at $2000, NOP before it
    setCacr(EDC | EIC);
    cpu.setRegisters(first);
    uint64_t c = cpu.cycles();
    cpu.step(); // NOP: fills the line at $2000 (the second long word on)
    check("NOP and the line", cpu.cycles() - c, 9 + 5);

    program("a line of data: 2 + w", {0xd090}); // ADD.L (A0),D0
    setCacr(EDC | EIC);
    copyback(true);
    measure(); // warm, and in the cache
    setCacr(EDC | EIC); // CACR: invalidates nothing; push the data line out by CINVA DC? Instead a new address:
    first.a[0] = A + 0x100;
    check("clocks", measure(false), 1 + 4);
    check("reads", mem.reads, 4);

    program("a read not cached: 2 + w", {0xd090});
    setCacr(EIC); // the data cache off
    check("clocks", measure(), 1 + 4);
    check("reads", mem.reads, 1);

    program("a precise write: 3 + w", {0x2080}); // MOVE.L D0,(A0); writethrough, no store buffer
    setCacr(EDC | EIC);
    check("clocks", measure(), 1 + 5);
    check("writes", mem.writes, 1);

    program("a buffered write", {0x2080});
    setCacr(EDC | EIC | ESB);
    check("clocks", measure(), 1);
    check("writes", mem.writes, 1);

    program("a buffered write, then NOP waits for it", {0x2080, NOP});
    setCacr(EDC | EIC | ESB);
    check("MOVE", measure(), 1);
    c = cpu.cycles();
    cpu.step();
    check("NOP: 9 and the rest of the write (2 + w after 1)", cpu.cycles() - c, 9 + 1);

    program("a misaligned read: + 1", {0x2028, 0x0002}); // MOVE.L (2,A0),D0
    setCacr(EDC | EIC);
    copyback(true);
    check("clocks", measure(), 2);
    program("a misaligned write: + 2", {0x2140, 0x0002}); // MOVE.L D0,(2,A0)
    setCacr(EDC | EIC);
    copyback(true);
    check("clocks", measure(), 3);
    program("a misaligned read-modify-write: + 2", {0xd1a8, 0x0002}); // ADD.L D0,(2,A0)
    setCacr(EDC | EIC);
    copyback(true);
    check("clocks", measure(), 3);

    // A data ATC miss: the cycles of the search (10.3.2). The ATC keeps the entry: each run is preceded by PFLUSHA
    // in the warm run? The search is done once per setModel() and program(): measure without warming the ATC
    program("data ATC miss, U and M as they are: 8 + 3w (3/0)", {0xd090});
    setCacr(EIC);
    mmu(0x18);
    check("clocks", measure(false), 1 + 14 + 4);
    check("reads", mem.reads, 4);
    program("data ATC miss, U to set: 16 + 5w (4/1)", {0xd090});
    setCacr(EIC);
    mmu(0x10);
    check("clocks", measure(false), 1 + 26 + 4);
    check("reads", mem.reads, 5);
    check("writes", mem.writes, 1);
}

// Two instructions at once (UM60 10.1) and the stalls of a register changed and used for an address (10.2, 3.)
void testPairs() {
    // 10-8: test 5
    pair("ADDA.L #4,A0 / MOVE.L (A0),D0: test 5 fails (base), a stall of 2", {0xd1fc, 0, 4, 0x2010}, 1 + 2);
    pair("ADD.L D1,D0 / LEA (A1,D0.L),A0: test 5 fails (index), a stall of 2", {0xd081, 0x41f1, 0x0800}, 1 + 2);
    // 10-9: test 6 and its exceptions
    pair("ASL.L #1,D0 / ADD.L D0,D1: test 6 fails", {0xe380, 0xd280}, 1);
    pair("ADD.L (A0),D1 / SUB.L D0,D1: test 6 fails", {0xd290, 0x9280}, 1);
    pair("MOVE.L (A0),D0 / ADD.L D0,D1: MOVE.L to Rx", {0x2010, 0xd280}, 0);
    pair("ADD.L D1,D0 / MOVE.L D0,(A1): <op>.L Dx and MOVE.L Dx,<mem>", {0xd081, 0x2280}, 0);
    pair("ADD.L D1,D0 / MOVE.W D0,(A1): not MOVE.L", {0xd081, 0x3280}, 1);
    pair("ASR.L D1,D0 / ROXR.L #1,D2: register shifts", {0xe2a0, 0xe292}, 1);
    hit("BFTST D3{0:8} (< 5 bytes for Dn)", {0xe8c3, 0x0008}, 6);
    // Tests 2 to 4
    pair("MOVEQ #1,D0 / MOVEQ #2,D1", {0x7001, 0x7202}, 0);
    pair("MOVEQ #1,D0 / MOVEQ #2,D1 without ESS", {0x7001, 0x7202}, 1, false);
    pair("ADD.L (A0),D0 / ADD.L (A1),D1: test 4 fails", {0xd090, 0xd291}, 1);
    pair("MOVEQ #1,D0 / ADD.L (18,PC),D1: test 3 fails", {0x7001, 0xd2ba, 0x0012}, 1);
    pair("MOVEQ #1,D0 / ADD.L (0.W,A1,D2.L),D1: test 3 fails", {0x7001, 0xd2b1, 0x2920, 0}, 2);
    pair("MULU.W D1,D0 / MOVEQ #2,D1: pOEP-only", {0xc0c1, 0x7202}, 1);
    pair("MOVE.L (A0),(A1) / MOVEQ #2,D1: pOEP-until-last", {0x2290, 0x7202}, 0);
    pair("MOVEQ #1,D0 / MOVE.L (A0),(A1): pOEP-until-last in the sOEP", {0x7001, 0x2290}, 2);
    pair("BEQ.S forward, not taken / MOVEQ", {0x6702, 0x7202}, 0);
    pair("MOVEQ / MOVEQ / MOVEQ: the third after a pair", {0x7001, 0x7202, 0x7403}, 1, true, 3);
    // The second of a pair waits for a register that the dispatch before the pair changed
    pair("MOVE.L (A0),D0 / MOVE.L (A2),D1 + LEA (A1,D0.L*2),A2: 3", {0x2010, 0x2212, 0x45f1, 0x0a00}, 3, true, 3);
    pair("MOVE.L (A0),D0 / MOVE.L (A2),D1 + LEA (A1,D3.L*2),A2: none", {0x2010, 0x2212, 0x45f1, 0x3a00}, 0, true, 3);
    // <op>.L to Dx, then MOVE.L Dx,<mem> (10-9, 2.)
    pair("MOVEQ #1,D0 / MOVE.L D0,(A1)", {0x7001, 0x2280}, 0);
    pair("LSR.L #1,D0 / MOVE.L D0,(A1)", {0xe288, 0x2280}, 0);
    pair("EXT.W D0 / MOVE.L D0,(A1): not long", {0x4880, 0x2280}, 1);
    // EXTB.L is pOEP | sOEP as EXT (Table 10-2); its operation word is that of LEA with a register, which does not exist
    pair("EXTB.L D0 / ADD.L D0,D1: test 6 fails", {0x49c0, 0xd280}, 1);
    pair("ADD.L D1,D0 / EXTB.L D0: test 6 fails", {0xd081, 0x49c0}, 1);
    pair("EXTB.L D0 / MOVE.L D0,(A1): <op>.L Dx and MOVE.L Dx,<mem>", {0x49c0, 0x2280}, 0);
    pair("EXTB.L D0 / MOVE.L (A4),D1: A4 is not changed", {0x49c0, 0x2214}, 0);
    pair("EXTB.L D0 (D0 stays 0) / MOVE.L (A0,D0.L*4),D1: 2", {0x49c0, 0x2230, 0x0c00}, 1 + 2, false);
    // The stalls (10-10), without ESS
    pair("MULS.W #3,D0 / MOVE.L (A0,D0.L*4),D1: 2", {0xc1fc, 3, 0x2230, 0x0c00}, 1 + 2, false);
    pair("MULS.W #3,D0 / MOVE.L (A0,D0.L*2),D1: 3", {0xc1fc, 3, 0x2230, 0x0a00}, 1 + 3, false);
    pair("MOVEQ #8,D0 / MOVE.L (A0,D0.L*4),D1: none", {0x7008, 0x2230, 0x0c00}, 1, false);
    pair("MULS.L #3,D0 (D0 stays 0) / MOVE.L (A0,D0.L*4),D1: 2", {0x4c3c, 0x0800, 0, 3, 0x2230, 0x0c00}, 1 + 2, false);
    pair("MOVEM.L D2,-(A1) / MOVE.L (4,A1),D2: none after -(An)", {0x48e1, 0x2000, 0x2429, 0x0004}, 1, false);
    pair("CHK.W D0,D4 / MOVEQ: CHK is pOEP-only", {0x4980, 0x7202}, 1);
    pair("MOVEQ #8,D0 / MOVE.L (A0,D0.W),D1: 3", {0x7008, 0x2230, 0x0000}, 1 + 3, false);
    pair("MOVEQ #1,D0 / ADD.L (18,PC),D1 without ESS", {0x7001, 0xd2ba, 0x0012}, 1, false);
    pair("LEA (4,A1),A0 / MOVE.L (A0),D1: none", {0x41e9, 0x0004, 0x2210}, 1, false);
    pair("ADDQ.L #4,A0 / MOVE.L (A0),D1: 2", {0x5888, 0x2210}, 1 + 2, false);
    pair("MOVE.L (A1),A0 / MOVE.L (A0),D1: 1", {0x2051, 0x2210}, 1 + 1, false);
    pair("MOVE.L (A1)+,D0 / MOVE.L (A1),D1: none after (An)+", {0x2019, 0x2211}, 1, false);
    // Bit operations: their memory operand, the register they change, and the registers of their address
    pair("BTST #0,(A0) / MOVE.L (A1),D1: test 4 fails", {0x0810, 0, 0x2211}, 1);
    pair("BSET #0,D0 / ADD.L D0,D1: test 6 fails", {0x08c0, 0, 0xd280}, 1);
    pair("BTST #0,D0 / ADD.L D0,D1: BTST changes no register", {0x0800, 0, 0xd280}, 0);
    pair("BCLR #0,D0 / MOVE.L (0,A0,D0.L),D1: test 5 fails, a stall of 2", {0x0880, 0, 0x2230, 0x0800}, 1 + 2);
    pair("ADDQ.L #4,A0 / BCHG D1,(A0): a stall of 2", {0x5888, 0x0350}, 1 + 2, false);
}

// Nothing that one instruction leaves for the next (the pair, the changed registers, the busy bus) survives
// loadState(), setRegisters() or a change of model: the clocks after them depend only on the state loaded
void testState() {
    // MOVE.L D0,(A1) buffered, NOP waits; MOVEQ pair; ADDQ.L #4,A0 / MOVE.L (A0),D1 stall; MOVE.L D1,(A1)+; MOVEQ
    const std::initializer_list<uint16_t> words = {0x2280, 0x4e71, 0x7001, 0x7202, 0x5888, 0x2210, 0x22c1, 0x7403};
    const int steps = 9;
    for (int k = 1; k < steps; k++) {
        uint64_t times[2][steps] = {};
        for (int other = 0; other < 2; other++) {
            program("save and load between instructions", words);
            setCacr(EDC | EIC | ESB);
            copyback(true);
            setPcr(1);
            cpu.setRegisters(first);
            for (int i = 0; i < k; i++) cpu.step();
            m68k::CpuState st;
            cpu.saveState(st);
            if (other) { // another history: the rest of the program, and again from the start
                for (int i = k; i < steps; i++) cpu.step();
                cpu.setRegisters(first);
                for (int i = 0; i < 4; i++) cpu.step();
            }
            expect("loadState() refused", cpu.loadState(st));
            for (int i = k; i < steps; i++) {
                const uint64_t c = cpu.cycles();
                cpu.step();
                times[other][i] = cpu.cycles() - c;
            }
        }
        for (int i = k; i < steps; i++) check("clocks after loadState()", times[1][i], times[0][i]);
    }
    // setCycles() moves the bus busy time with the counter: MOVE.L D0,(A1) into the store buffer, then NOP waits
    for (int by = -1000; by <= 1000; by += 2000) {
        program("setCycles() before a NOP that waits for the store buffer", {0x2280, NOP});
        setCacr(EDC | EIC | ESB);
        const uint64_t want = measure(true, 2);
        cpu.setRegisters(first);
        cpu.step();
        cpu.step();
        cpu.setCycles(cpu.cycles() + (uint64_t)(int64_t)by);
        const uint64_t c = cpu.cycles();
        cpu.step();
        check("NOP", cpu.cycles() - c, want);
    }
    // setModel() before a stall, without setRegisters() after it: ADDQ.L #4,A0 against ADDQ.L #4,D0, with the same
    // fetches and misses after the change of model
    uint64_t after[2] = {0, 0};
    for (int an = 0; an < 2; an++) {
        program("setModel() before a stall", {(uint16_t)(an ? 0x5888 : 0x5880), 0x2210});
        setCacr(EDC | EIC);
        copyback(true);
        measure(true, 2);
        cpu.setRegisters(first);
        cpu.step();
        cpu.step(); // ADDQ.L #4
        expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
        expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
        setCacr(EDC | EIC);
        copyback(true);
        const uint64_t c = cpu.cycles();
        cpu.step();
        after[an] = cpu.cycles() - c;
    }
    check("no stall after setModel()", after[1], after[0]);
    // setRegisters() before a stall: the MOVE.L (A0),D1 right after it, its data line still in the cache
    program("setRegisters() before a stall", {0x5888, 0x2210});
    setCacr(EDC | EIC);
    copyback(true);
    const uint64_t cold = measure(true, 2);
    cpu.setRegisters(first);
    cpu.step();
    cpu.step(); // ADDQ.L #4,A0
    m68k::Registers r;
    cpu.getRegisters(r);
    cpu.setRegisters(r);
    const uint64_t c = cpu.cycles();
    cpu.step();
    check("no stall after it", cpu.cycles() - c, cold - 2);
    setPcr(0);
}

// Every opcode, with its extension words $3000: no instruction falls into an empty cell of the tables (which would
// take thousands of clocks), with the caches on and off. RESET (520 and misses) is the longest of the others
void testAllOpcodes() {
    for (int caches = 0; caches < 2; caches++) {
        program(caches ? "every opcode, caches on" : "every opcode", {NOP});
        setCacr(caches ? EDC | EIC : 0);
        uint32_t worst = 0, worstOp = 0;
        for (uint32_t op = 0; op < 0x10000; op++) {
            for (int v = 0; v < 256; v++) mem.put(4 * (uint32_t)v, 4, handler(v));
            mem.put(CODE, 2, op);
            for (uint32_t i = 1; i < 6; i++) mem.put(CODE + 2 * i, 2, 0x3000);
            m68k::Registers r = first;
            r.prefetch[0] = (uint16_t)op;
            r.prefetch[1] = 0x3000;
            cpu.setRegisters(r);
            const uint64_t c = cpu.cycles();
            cpu.step();
            const uint64_t t = cpu.cycles() - c;
            if ((op & 0xff20) == 0xf420) continue; // CPUSH: "<= 5394" and "<= 2838" (Table 10-24) are long
            if (t > worst) worst = (uint32_t)t, worstOp = op;
        }
        char text[80];
        snprintf(text, sizeof text, "the longest (opcode $%04x, %u clocks)", (unsigned)worstOp, (unsigned)worst);
        title = text;
        check("clocks at most 600", worst <= 600, true);
    }
}

// 4. Branches
void testBranches() {
    hit("BRA.S forward (not predicted)", {0x6002, NOP, NOP}, 3);
    hit("BRA.S forward (predicted)", {0x6002, NOP, NOP}, 0, EDC | EIC | EBC);
    hit("BEQ.S forward, not taken (Z clear)", {0x6702}, 1);
    hit("BNE.S forward, taken", {0x6602, NOP, NOP}, 7);
    hit("BNE.S forward, taken, predicted", {0x6602, NOP, NOP}, 0, EDC | EIC | EBC);
    first.sr |= 4; // Z: the same BNE again
    check("clocks when it is not taken, predicted incorrectly", measure(false), 7);
    hit("BSR.S (not predicted)", {0x6102, NOP, NOP}, 3);
    hit("BSR.S (predicted)", {0x6102, NOP, NOP}, 1, EDC | EIC | EBC);
    hit("DBRA D1 backward, taken", {0x51c9, 0xfffc}, 3);
    hit("DBRA D1 backward, taken, predicted", {0x51c9, 0xfffc}, 1, EDC | EIC | EBC);
    hit("JMP (16,PC) (not predicted)", {0x4efa, 0x000e}, 3);
    hit("JMP (16,PC) (predicted)", {0x4efa, 0x000e}, 0, EDC | EIC | EBC);
    hit("JSR (16,PC) (predicted)", {0x4eba, 0x000e}, 1, EDC | EIC | EBC);

    program("run(): BRA.S to itself", {0x60fe});
    setCacr(EDC | EIC | EBC);
    cpu.setRegisters(first);
    cpu.step();
    cpu.step();
    const int64_t ran = cpu.run(100);
    expect("run() ended", ran >= 100 && ran < 110);
    m68k::Registers r;
    cpu.getRegisters(r);
    check("PC", r.pc, CODE + 2);
}

// 5. Exceptions (Table 10-26)
// A read of the long word at a, so that its line is in the data cache
void prime(uint32_t a) {
    m68k::Registers r = first;
    r.pc = 0x2800;
    mem.put(0x2800, 2, 0x4ab8); // TST.L (a).W
    mem.put(0x2802, 2, a);
    r.prefetch[0] = 0x4ab8;
    r.prefetch[1] = (uint16_t)a;
    cpu.setRegisters(r);
    cpu.step();
}
// words take the exception vector; the time of the last instruction
void trap(const char* name, std::initializer_list<uint16_t> words, int vector, uint64_t want) {
    program(name, words);
    setCacr(EDC | EIC);
    copyback(true);
    prime(4 * (uint32_t)vector);
    prime(SSP - 12);
    cpu.setRegisters(first);
    for (size_t i = 0; i < words.size() && i < 2; i++) cpu.step(); // warm the code
    const int before = words.begin()[0] == 0x44fc ? 2 : 1;
    for (int run = 0; run < 2; run++) {
        cpu.setRegisters(first);
        for (int i = 0; i < before; i++) cpu.step();
        mem.reads = mem.writes = 0;
        const uint64_t c = cpu.cycles();
        cpu.step();
        if (run) check("clocks", cpu.cycles() - c, want);
    }
    check("no bus cycle", (uint64_t)(mem.reads + mem.writes), 0);
}

void testExceptions() {
    program("reset", {NOP});
    mem.put(0, 4, SSP);
    mem.put(4, 4, CODE);
    {
        const uint64_t c = cpu.cycles();
        cpu.reset();
        check("clocks (Table 10-26)", cpu.cycles() - c, 45);
    }
    // The vector and the frame in the cache too: exception processing makes no new line for them (UM60 5-9), so they
    // are read first
    trap("TRAP #0", {0x4e40}, 32, 19);
    trap("ILLEGAL", {0x4afc}, 4, 19);
    trap("MOVEP.L (A0),D0: vector 61, Unimplemented Integer", {0x0148, 0x0000}, 61, 19);
    trap("DIVU.W #0,D1", {0x82fc, 0x0000}, 5, 20);
    trap("DIVU.W (A0),D1: + 0", {0x82d0}, 5, 20);
    trap("DIVU.W (0.L,A0),D1: + 1", {0x82f0, 0x0170, 0, 0}, 5, 21);
    trap("CHK.W #-1,D1", {0x43bc, 0xffff}, 6, 20);
    trap("TRAPV", {0x44fc, 0x0002, 0x4e76}, 7, 19); // MOVE #2,CCR first: V set
    hit("TRAPV (V clear: no trap, 10-24)", {0x4e76}, 1);
    // An exception without the lines in the cache: Table 10-26 counts the vector read and the frame writes, which
    // add only their wait states
    program("TRAP #0 with misses", {0x4e40});
    setCacr(EDC | EIC);
    copyback(true);
    check("clocks", measure(), 19);
    check("reads", mem.reads, 1);
    check("writes", mem.writes, 2);
}

} // namespace

// 6. The FPU. FP0 = 1.5, FP1 = 2, D2 = 0, D3 = 7
void fpRegisters(uint32_t fpcr) {
    m68k::M68060FpuRegisters f;
    memset(&f, 0, sizeof f);
    for (m68k::FpuExtended& x : f.fp) {
        x.signExp = 0x4000; // 2
        x.mant = 0x8000000000000000u;
    }
    f.fp[0].signExp = 0x3fff; // 1.5
    f.fp[0].mant = 0xc000000000000000u;
    f.fpcr = fpcr;
    expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
}
// The clocks of the words up to and with a NOP after them, less those of the NOP alone: so it does not matter which
// step has the wait for the FPU. steps: the instructions before the NOP
uint64_t fpTime(const char* name, std::initializer_list<uint16_t> words, int steps, uint32_t fpcr = 0) {
    program(name, words);
    setCacr(EDC | EIC);
    copyback(true);
    first.d[3] = 7;
    mem.put(A, 4, 0x40000000); // 2 in extended precision
    mem.put(A + 4, 4, 0x80000000);
    mem.put(A + 16, 4, B + 0x20); // a pointer to 2 in single precision
    mem.put(B + 0x20, 4, 0x40000000);
    uint64_t t = 0;
    for (int run = 0; run < 2; run++) {
        fpRegisters(fpcr);
        cpu.setRegisters(first);
        cpu.step(); // the NOP before
        const uint64_t c = cpu.cycles();
        for (int i = 0; i <= steps; i++) cpu.step();
        t = cpu.cycles() - c - 9; // NOP: 9 (Table 10-24)
    }
    return t;
}

void testFpu() {
    // Rows (Table 10-25) and their notes
    check("FADD.X FP1,FP0", fpTime("FADD.X FP1,FP0", {0xf200, 0x0422}, 1), 3);
    check("FADD.L D3,FP0: 5 and 3 for a long word", fpTime("FADD.L D3,FP0", {0xf203, 0x4022}, 1), 8);
    check("FADD.X (A0),FP0: 3 and 2 for extended", fpTime("FADD.X (A0),FP0", {0xf210, 0x4822}, 1), 5);
    check("FADD.D #,FP0: 4 and 1 for a double immediate",
          fpTime("FADD.D #,FP0", {0xf23c, 0x5422, 0x4000, 0, 0, 0}, 1), 5);
    check("FADD.S ([16,A0]),FP0: 5 and 2 for memory indirect",
          fpTime("FADD.S ([16,A0]),FP0", {0xf230, 0x4422, 0x0161, 0x0010}, 1), 7);
    check("FSQRT.X FP1,FP0", fpTime("FSQRT.X FP1,FP0", {0xf200, 0x0404}, 1), 68);
    check("FMOVE.L FP0,D2: 3 and 3", fpTime("FMOVE.L FP0,D2", {0xf202, 0x6000}, 1), 6);
    check("FMOVE.L (A1),FPCR: 6 (without 3 more)", fpTime("FMOVE.L (A1),FPCR", {0xf211, 0x9000}, 1), 6);
    check("FMOVEM.X FP0-FP2,(A1): 1 + 3n", fpTime("FMOVEM.X FP0-FP2,(A1)", {0xf211, 0xf0e0}, 1), 10);
    check("FSAVE (A1)", fpTime("FSAVE (A1)", {0xf311}, 1), 3);
    check("FNOP: FBcc forward not taken", fpTime("FNOP", {0xf280, 0}, 1), 2);
    // Misaligned: a double at a multiple of 4 that is no multiple of 8 costs 1 more, once
    check("FMOVE.D (A1),FP0 at B + 4", fpTime("FMOVE.D (4,A1),FP0", {0xf229, 0x5400, 4}, 1), 1 + 1);
    check("FMOVE.D (A1),FP0 at B + 2", fpTime("FMOVE.D (2,A1),FP0", {0xf229, 0x5400, 2}, 1), 1 + 1);
    check("FMOVE.D (A1),FP0 at B + 8", fpTime("FMOVE.D (8,A1),FP0", {0xf229, 0x5400, 8}, 1), 1);
    // FMOVEM: each register an operand of 12 bytes
    check("FMOVEM.X (2,A1),FP0-FP1: 1 + 3n and 1, once for each register",
          fpTime("FMOVEM.X (2,A1),FP0-FP1", {0xf229, 0xd0c0, 2}, 1), 7 + 2);
    check("FMOVEM.X FP0-FP1,(2,A1): 1 + 3n and 2 for each", fpTime("FMOVEM.X FP0-FP1,(2,A1)", {0xf229, 0xf0c0, 2}, 1),
          7 + 4);
    // FPIAR from and to An: the column Dn
    check("FMOVE.L A2,FPIAR", fpTime("FMOVE.L A2,FPIAR", {0xf20a, 0x8400}, 1), 8);
    check("FMOVE.L FPIAR,A2", fpTime("FMOVE.L FPIAR,A2", {0xf20a, 0xa400}, 1), 4);

    // 10-8: FDIV holds the OEP for one clock, the integer unit goes on; the next FP instruction waits
    check("FDIV.X FP1,FP0; 3 x ADDQ", fpTime("FDIV; ADDQ", {0xf200, 0x0420, 0x5280, 0x5280, 0x5280}, 4), 37);
    check("FDIV.X FP1,FP0; 40 x ADDQ", fpTime("FDIV; 40 ADDQ", {0xf200, 0x0420, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280,
                                                                0x5280, 0x5280, 0x5280, 0x5280, 0x5280, 0x5280},
                                                41),
          41);
    check("FDIV.L D3,FP0 (pOEP-only); 3 x ADDQ",
          fpTime("FDIV.L D3,FP0; ADDQ", {0xf203, 0x4020, 0x5280, 0x5280, 0x5280}, 4), 42 + 3);
    {
        program("FDIV, then ADDQ beside it", {0xf200, 0x0420, 0x5280});
        setCacr(EDC | EIC);
        fpRegisters(0);
        check("ADDQ", measure(true, 2), 1);
        fpRegisters(0);
        check("FDIV", measure(true, 1), 1);
    }

    // What FDIV leaves (the FPU busy) is gone after loadState(), setRegisters(), a change of model and reset(), and
    // moves with setCycles(). Against LEA (16,A0),A2 in the place of FDIV, of the same length
    for (int how = 0; how < 6; how++) {
        static const char* const names[] = {"loadState()", "setRegisters()", "setModel()", "reset()",
                                            "setCycles(+1000)", "setCycles(-1000)"};
        uint64_t got[2] = {0, 0};
        for (int fp = 0; fp < 2; fp++) {
            if (fp)
                program(names[how], {0xf200, 0x0420, NOP});
            else
                program(names[how], {0x45e8, 0x0010, NOP});
            setCacr(EDC | EIC);
            mem.put(0, 4, SSP);
            mem.put(4, 4, CODE + 6); // reset() goes to the NOP
            fpRegisters(0);
            measure(true, 2);
            cpu.setRegisters(first);
            cpu.step();
            cpu.step(); // FDIV or LEA
            m68k::Registers r;
            cpu.getRegisters(r);
            m68k::CpuState st;
            cpu.saveState(st);
            switch (how) {
            case 0: expect("loadState() refused", cpu.loadState(st)); break;
            case 1: cpu.setRegisters(r); break;
            case 2:
                expect("setModel() refused", cpu.setModel(m68k::Model::M68000));
                expect("setModel() refused", cpu.setModel(m68k::Model::M68060));
                setCacr(EDC | EIC); // no setRegisters(): it would clear what is left as well
                break;
            case 3:
                cpu.reset();
                setCacr(EDC | EIC);
                break;
            default: cpu.setCycles(cpu.cycles() + (uint64_t)(how == 4 ? 1000 : -1000)); break;
            }
            const uint64_t c = cpu.cycles();
            cpu.step();
            got[fp] = cpu.cycles() - c;
        }
        title = names[how];
        check("NOP after FDIV", got[1], got[0] + (how >= 4 ? 36 : 0)); // FDIV: 37, of which 1 is past
    }

    // An exception that FDIV.X FP1,FP0 left, which runs beside the integer unit: the next FP instruction waits for its
    // end, then takes 19
    {
        program("FDIV.X FP1,FP0 by 0; FMOVE.X FP2,FP3", {0xf200, 0x0420, 0xf200, 0x0980});
        setCacr(EDC | EIC);
        mem.put(handler(50), 2, 0xf311); // FSAVE (A1) takes the exception away
        mem.put(handler(50) + 2, 2, RTE);
        uint64_t t = 0;
        for (int run = 0; run < 2; run++) {
            fpRegisters(0x400);
            m68k::M68060FpuRegisters f;
            fpu.getRegisters(f);
            f.fp[1].signExp = 0; // 0
            f.fp[1].mant = 0;
            expect("M68060Fpu::setRegisters() refused", fpu.setRegisters(f));
            cpu.setRegisters(first);
            cpu.step();
            cpu.step(); // FDIV: 1
            const uint64_t c = cpu.cycles();
            cpu.step();
            t = cpu.cycles() - c;
            cpu.step(); // FSAVE
        }
        check("FMOVE.X FP2,FP3: the rest of FDIV, then the exception", t, 36 + 19);
    }

    // An exception that FDIV left takes 19 at the next FP instruction, also at FMOVE to memory (Table 10-26). The
    // handler takes it away with FSAVE (A1), so that the second run starts as the first
    for (int own = 0; own < 2; own++) {
        if (own) // FMOVE.L FP0,(A1) of 1.5, with INEX: its own exception, after its store: 19 and its time less 1
            program("FMOVE.L FP0,(A1) inexact", {0xf211, 0x6000});
        else
            program("FDIV.L D2,FP0 by 0; FMOVE.L FP0,(A1)", {0xf202, 0x4020, 0xf211, 0x6000});
        setCacr(EDC | EIC);
        copyback(true);
        const int vector = own ? 49 : 50;
        mem.put(handler(vector), 2, 0xf311);
        mem.put(handler(vector) + 2, 2, RTE);
        uint64_t t = 0;
        for (int run = 0; run < 2; run++) {
            fpRegisters(own ? 0x200 : 0x400); // INEX2, DZ
            cpu.setRegisters(first);
            for (int i = 0; i < 2 - own; i++) cpu.step();
            const uint64_t c = cpu.cycles();
            cpu.step();
            t = cpu.cycles() - c;
            m68k::Registers q;
            cpu.getRegisters(q);
            expect("in the handler", q.pc == handler(vector));
            cpu.step(); // FSAVE
        }
        check("FMOVE.L FP0,(A1)", t, own ? 19 + 1 + 3 - 1 : 19);
    }
    fpRegisters(0);
}

// 7. Points of the review of #200
// The cycles of the instruction after the NOP and n before it, with the caches set by cacr, data in copyback mode
uint64_t timed(const char* name, std::initializer_list<uint16_t> words, uint32_t cacr, int n) {
    program(name, words);
    setCacr(cacr);
    copyback(true);
    return measure(true, n);
}
void testReview() {
    // An instruction fetch of MOVE16 is no operand: it does not take the 18 of a source not in the cache, and it costs
    // as for another instruction (10.3.3, Table 10-8). MOVE.L (A0),D2 puts the source in the data cache; against
    // ADDI.W #1,D3, of the same length; the instruction cache off for misses of the fetches
    {
        const std::initializer_list<uint16_t> move16 = {0x2410, 0xf620, 0x9000}, addi = {0x2410, 0x0643, 0x0001};
        const uint64_t hit = timed("MOVE16 (A0)+,(A1)+, all hits", move16, EDC | EIC, 2);
        check("clocks", hit, 11);
        const uint64_t miss = timed("MOVE16 (A0)+,(A1)+, fetches not cached", move16, EDC, 2);
        const uint64_t otherHit = timed("ADDI.W #1,D3, all hits", addi, EDC | EIC, 2);
        const uint64_t otherMiss = timed("ADDI.W #1,D3, fetches not cached", addi, EDC, 2);
        title = "MOVE16 (A0)+,(A1)+";
        expect("fetches not cached cost something", otherMiss > otherHit);
        check("the fetches as for ADDI.W", miss - hit, otherMiss - otherHit);
    }
    // TAS and CAS hold only their operands in their rows: their fetches cost as those of MOVEQ and ADDI.W #1,D3, of the
    // same lengths (fable-fpu's cases), the instruction cache off; after 0 to 1 MOVEQ, for both alignments
    for (int pad = 0; pad < 2; pad++) {
        static const char* const names[4] = {"TAS (A0)", "MOVEQ #1,D0", "CAS.L D0,D1,(A0)", "ADDI.W #1,D3"};
        static const uint16_t words[4][2] = {{0x4ad0, NOP}, {0x7001, NOP}, {0x0ed0, 0x0040}, {0x0643, 0x0001}};
        uint64_t d[4];
        for (int k = 0; k < 4; k++) {
            uint64_t t[2];
            for (int ic = 0; ic < 2; ic++) {
                if (pad)
                    t[ic] = timed(names[k], {0x7203, words[k][0], words[k][1]}, EDC | (ic ? EIC : 0), 2);
                else
                    t[ic] = timed(names[k], {words[k][0], words[k][1]}, EDC | (ic ? EIC : 0), 1);
            }
            d[k] = t[0] - t[1];
        }
        title = pad ? "fetches not cached, after MOVEQ" : "fetches not cached";
        check("TAS (A0) as MOVEQ", d[0], d[1]);
        check("CAS.L as ADDI.W", d[2], d[3]);
        expect("a fetch costs", pad || d[1] + d[3] > 0);
    }
    // ADD.L (A0),D0 that misses, MOVEQ, MOVEQ, ADD.L (4,A0),D1: with ESS the last waits for the fill as without it
    {
        uint64_t t[2][4] = {};
        for (int ess = 0; ess < 2; ess++) {
            program("ADD.L (A0),D0 / MOVEQ / MOVEQ / ADD.L (4,A0),D1", {0xd090, 0x7001, 0x7402, 0xd2a8, 4});
            setCacr(EDC | EIC);
            copyback(true);
            setPcr((uint32_t)ess);
            measure(true, 4);
            first.a[0] = A + 0x400 + 0x40 * (uint32_t)ess; // a line not in the cache
            cpu.setRegisters(first);
            cpu.step();
            for (int i = 0; i < 4; i++) {
                const uint64_t c = cpu.cycles();
                cpu.step();
                t[ess][i] = cpu.cycles() - c;
            }
            setPcr(0);
        }
        title = "ADD.L (A0),D0 / MOVEQ / MOVEQ / ADD.L (4,A0),D1";
        check("the last, ESS: it waits", t[1][3] + t[1][2], t[0][3] + t[0][2] + t[0][1] - t[1][1]);
    }
    // One with a memory operand does not go beside the one before while a data line fills (10.3.4, README): MOVE.W
    // (A0),D0 misses, ADD.L D0,D3 (test 6 fails), then MOVE.L (A1),D1 that hits takes the time it takes without ESS
    {
        const std::initializer_list<uint16_t> words = {0x3010, 0xd680, 0x2211};
        uint64_t t[2] = {0, 0};
        for (int ess = 0; ess < 2; ess++) {
            program(ess ? "MOVE.L (A1),D1 after a miss, ESS" : "MOVE.L (A1),D1 after a miss", words);
            setCacr(EDC | EIC);
            copyback(true);
            setPcr((uint32_t)ess);
            check("all hits", measure(true, 3), ess ? 0 : 1);
            first.a[0] = A + 0x200 + 0x40 * (uint32_t)ess; // a line not in the cache
            t[ess] = measure(false, 3);
            setPcr(0);
        }
        title = "MOVE.L (A1),D1 after a miss";
        expect("it waits for the fill", t[0] > 1);
        check("ESS: as without", t[1], t[0]);
    }
    // An access error of a buffered write after the instruction: its bus time is not counted twice. MOVE.L (2,A0),(A1)
    // has a misaligned read (1 more in t020_.data), MOVE.L (4,A0),(A1) not; the write to B fails or not
    {
        uint64_t t[2][2] = {{0, 0}, {0, 0}};
        for (int fail = 0; fail < 2; fail++) {
            for (int mis = 0; mis < 2; mis++) {
                program(fail ? "MOVE.L (d16,A0),(A1), the write fails" : "MOVE.L (d16,A0),(A1)",
                        {0x22a8, (uint16_t)(mis ? 2 : 4)});
                setCacr(EDC | EIC | ESB);
                mem.failAt = fail ? B : 0xffffffffu;
                t[fail][mis] = measure(true, 1);
                mem.failAt = 0xffffffffu;
                if (fail) {
                    m68k::Registers q;
                    cpu.getRegisters(q);
                    expect("in the handler", q.pc == handler(2));
                }
            }
        }
        title = "MOVE.L (d16,A0),(A1)";
        check("misaligned: 1 more", t[0][1], t[0][0] + 1);
        check("misaligned, the write fails: 1 more", t[1][1], t[1][0] + 1);
    }
    // FMOVEM.X: each register is one operand of 12 bytes, misaligned unless at a multiple of 4, once (10.2, 5.): 2 for
    // a write, 1 for a read
    check("FMOVEM.X FP0-FP2,(2,A1)", fpTime("FMOVEM.X FP0-FP2,(2,A1)", {0xf229, 0xf0e0, 2}, 1),
          fpTime("FMOVEM.X FP0-FP2,(8,A1)", {0xf229, 0xf0e0, 8}, 1) + 3 * 2);
    check("FMOVEM.X (2,A1),FP0-FP2", fpTime("FMOVEM.X (2,A1),FP0-FP2", {0xf229, 0xd0e0, 2}, 1),
          fpTime("FMOVEM.X (8,A1),FP0-FP2", {0xf229, 0xd0e0, 8}, 1) + 3);
    check("FMOVEM.X FP0,(4,A1): aligned", fpTime("FMOVEM.X FP0,(4,A1)", {0xf229, 0xf080, 4}, 1),
          fpTime("FMOVEM.X FP0,(8,A1)", {0xf229, 0xf080, 8}, 1));
    // UM60 10.2, 5. (fable-fpu's numbers): FMOVEM.X of eight registers 25 aligned, at 2 mod 4 33 (read) and 41 (write)
    check("FMOVEM.X (8,A1),FP0-FP7", fpTime("FMOVEM.X (8,A1),FP0-FP7", {0xf229, 0xd0ff, 8}, 1), 25);
    check("FMOVEM.X (2,A1),FP0-FP7", fpTime("FMOVEM.X (2,A1),FP0-FP7", {0xf229, 0xd0ff, 2}, 1), 33);
    check("FMOVEM.X FP0-FP7,(2,A1)", fpTime("FMOVEM.X FP0-FP7,(2,A1)", {0xf229, 0xf0ff, 2}, 1), 41);
    // FSAVE and FRESTORE: the frame of 12 bytes is one operand (a NULL frame: all 0)
    check("FSAVE (2,A1)", fpTime("FSAVE (2,A1)", {0xf329, 2}, 1), fpTime("FSAVE (8,A1)", {0xf329, 8}, 1) + 2);
    check("FRESTORE (2,A1)", fpTime("FRESTORE (2,A1)", {0xf369, 2}, 1), fpTime("FRESTORE (8,A1)", {0xf369, 8}, 1) + 1);
    // FMOVEM of two control registers: long words, aligned at a multiple of 4 also when that is no multiple of 8
    check("FMOVEM.L (4,A1),FPCR/FPSR", fpTime("FMOVEM.L (4,A1),FPCR/FPSR", {0xf229, 0x9800, 4}, 1),
          fpTime("FMOVEM.L (8,A1),FPCR/FPSR", {0xf229, 0x9800, 8}, 1));
    check("FMOVEM.L FPCR/FPSR,(4,A1)", fpTime("FMOVEM.L FPCR/FPSR,(4,A1)", {0xf229, 0xb800, 4}, 1),
          fpTime("FMOVEM.L FPCR/FPSR,(8,A1)", {0xf229, 0xb800, 8}, 1));
    // The same with MOVE.L (2,A1),D1, a misaligned hit: its 1 more in t020_.data is no wait for the bus
    {
        uint64_t t[2] = {0, 0};
        for (int ess = 0; ess < 2; ess++) {
            program("MOVE.L (2,A1),D1 after a miss", {0x3010, 0xd680, 0x2229, 0x0002});
            setCacr(EDC | EIC);
            copyback(true);
            setPcr((uint32_t)ess);
            check("all hits", measure(true, 3), ess ? 1 : 2);
            first.a[0] = A + 0x600 + 0x40 * (uint32_t)ess; // a line not in the cache
            t[ess] = measure(false, 3);
            setPcr(0);
        }
        title = "MOVE.L (2,A1),D1 after a miss";
        expect("it waits for the fill", t[0] > 2);
        check("ESS: as without", t[1], t[0]);
    }
    // fable-fpu's cases: during the fill of A0's line, a misaligned access to another line in the cache waits for the
    // fill as an aligned one does, and then takes its 1 (read) or 2 (write) more (10.3.4, 10.2, 5.)
    {
        static const char* const names[3] = {"MOVE.L (d16,A1),D1", "MOVE.L D1,(d16,A1)", "FMOVE.D (d16,A1),FP0"};
        static const uint16_t ops[3][2] = {{0x2229, 0}, {0x2341, 0}, {0xf229, 0x5400}};
        static const uint16_t aligned[3] = {4, 4, 8}, misaligned[3] = {2, 2, 4};
        static const int more[3] = {1, 2, 1};
        for (int k = 0; k < 3; k++) {
            uint64_t t[2] = {0, 0};
            for (int mis = 0; mis < 2; mis++) {
                const uint16_t d = mis ? misaligned[k] : aligned[k];
                if (k == 2)
                    program(names[k], {0xd090, ops[k][0], ops[k][1], d});
                else
                    program(names[k], {0xd090, ops[k][0], d});
                setCacr(EDC | EIC);
                copyback(true);
                fpRegisters(0);
                measure(true, 2);
                first.a[0] = A + 0x800 + 0x40 * (uint32_t)mis; // a line not in the cache
                t[mis] = measure(false, 2);
            }
            title = names[k];
            check("after ADD.L (A0),D0 that misses: misaligned", t[1], t[0] + (uint64_t)more[k]);
        }
    }
    // An access error of the read of CAS or TAS, whose rows hold their bus cycles: 19 and the failed read (2 + w), as
    // for another instruction (README)
    {
        program("CAS.L D0,D1,(A0), the read fails", {0x0ed0, 0x0040});
        setCacr(EIC);
        mem.readFailAt = A;
        check("clocks", measure(true, 1), 19 + 4);
        program("TAS (A0), the read fails", {0x4ad0});
        setCacr(EIC);
        mem.readFailAt = A;
        check("clocks", measure(true, 1), 19 + 4);
        mem.readFailAt = 0xffffffffu;
    }
    // An access error of an interrupt's vector: the row of the access error (19), not that of the interrupt (23); the
    // cycles of a vector add only their wait states
    {
        program("an interrupt whose vector fails", {NOP});
        setCacr(EIC);
        mem.readFailAt = 4 * 31; // the autovector of level 7
        uint64_t c = 0;
        for (int run = 0; run < 2; run++) { // the second with the handler in the instruction cache
            cpu.setRegisters(first);
            cpu.step();
            cpu.setIPL(7);
            c = cpu.cycles();
            cpu.step();
            cpu.setIPL(0);
        }
        mem.readFailAt = 0xffffffffu;
        title = "an interrupt whose vector fails";
        m68k::Registers q;
        cpu.getRegisters(q);
        expect("in the handler of the access error", q.pc == handler(2));
        check("clocks", cpu.cycles() - c, 19);
    }
    // Buffered writes of more than 30000 clocks: eight MOVEM.L of 16 registers with 255 wait states on each long
    // write, then NOP waits for all of them (2 + w each)
    {
        program("8 x MOVEM.L D0-A7,(A1) with 255 wait states, then NOP",
                {0x48d1, 0xffff, 0x48d1, 0xffff, 0x48d1, 0xffff, 0x48d1, 0xffff, 0x48d1, 0xffff, 0x48d1, 0xffff,
                 0x48d1, 0xffff, 0x48d1, 0xffff, NOP});
        setCacr(EDC | EIC | ESB);
        copyback(false);
        alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
        expect("setExtension() refused", cpu.setExtension(extension, sizeof extension));
        m68k::BusClass slow;
        slow.portWidth = 32;
        slow.waits.write32 = 255;
        expect("setBusClass() refused", cpu.setBusClass(1, slow));
        expect("setPageClass() refused", cpu.setPageClass(0, 1, 1));
        uint64_t c = 0;
        for (int run = 0; run < 2; run++) { // the second with the instructions in the cache
            cpu.setRegisters(first);
            cpu.step();
            c = cpu.cycles();
            for (int i = 0; i < 9; i++) cpu.step();
        }
        // The store buffer holds four writes: the MOVEMs wait for it, and the bus is busy all the time
        check("8 x MOVEM and NOP", cpu.cycles() - c, 128 * (2 + 255) + 9);
        expect("setPageClass() refused", cpu.setPageClass(0, 1, 0));
    }
    // run(1) again and again goes through the states that step() does: pairs of 0 clocks, the FPU beside the integer
    // unit, a loop with the branch cache
    {
        program("run(1) and step()", {0x7001, 0x7402, 0xf200, 0x0420, 0x5280, 0x5280, 0x5280, 0xf200, 0x0422,
                                      0x5283, 0x51c9, 0xfffc});
        setCacr(EDC | EIC | EBC);
        setPcr(1);
        const int steps = 26;
        uint32_t pcs[steps];
        uint64_t times[steps];
        for (int run = 0; run < 2; run++) { // the second with the caches and the branch cache warm
            fpRegisters(0);
            cpu.setRegisters(first);
            const uint64_t c = cpu.cycles();
            for (int i = 0; i < steps; i++) {
                cpu.step();
                m68k::Registers q;
                cpu.getRegisters(q);
                pcs[i] = q.pc;
                times[i] = cpu.cycles() - c;
            }
        }
        fpRegisters(0);
        cpu.setRegisters(first);
        const uint64_t c = cpu.cycles();
        int calls = 0, unknown = 0;
        while (cpu.cycles() - c < times[steps - 1] && calls < 1000) {
            cpu.run(1);
            calls++;
            m68k::Registers q;
            cpu.getRegisters(q);
            bool found = false;
            for (int i = 0; i < steps; i++) found = found || (pcs[i] == q.pc && times[i] == cpu.cycles() - c);
            if (!found) unknown++;
        }
        check("run(1) in a state that step() has not", (unsigned long long)unknown, 0);
        check("the time at the end", cpu.cycles() - c, times[steps - 1]);
        setPcr(0);
    }
    // A double fault: the exception processing that halts takes the time it takes when it does not (a choice). An
    // access error of MOVE.L $5000.W,D0, the vector odd or not. step() and run(1) agree
    {
        uint64_t t[2] = {0, 0};
        for (int odd = 0; odd < 2; odd++) {
            program(odd ? "MOVE.L $5000.W,D0, vector odd: double fault" : "MOVE.L $5000.W,D0", {0x2038, 0x5000});
            setCacr(EIC);
            if (odd) mem.put(8, 4, handler(2) + 1);
            mem.readFailAt = 0x5000;
            t[odd] = measure(true, 1);
            expect("halted", cpu.halted() == (odd != 0));
            cpu.setRegisters(first);
            cpu.step();
            const uint64_t c = cpu.cycles();
            const int64_t ran = cpu.run(1);
            check("run(1)", (unsigned long long)ran, t[odd]);
            check("cycles of run(1)", cpu.cycles() - c, t[odd]);
            mem.readFailAt = 0xffffffffu;
        }
        title = "MOVE.L $5000.W,D0";
        check("double fault: as without", t[1], t[0]);
        check("an access error: 19 and the failed read (2 + w)", t[0], 19 + 4);
    }
    // A write after the lock of BUSCR has ended (L stays set, UM60 7-5) is not buffered (buffered060()), also through
    // a fast page: the same clocks with and without fast pages. MOVE.L D0,(A1) twice with BUSCR L and LE; the store
    // buffer on, the caches off, no translation
    {
        uint64_t t[2][3] = {};
        for (int fast = 0; fast < 2; fast++) {
            program(fast ? "writes after the lock, fast pages" : "writes after the lock", {0x2280, 0x2280, NOP});
            setCacr(ESB);
            if (fast) {
                cpu.setFastPage(true, 0, mem.m, mem.m);
                cpu.setFastPage(false, 0, mem.m, mem.m);
            }
            m68k::Control060Registers r;
            cpu.getControl060Registers(r);
            r.buscr = 0xa0000000u; // L, LE
            expect("setControl060Registers() refused", cpu.setControl060Registers(r));
            cpu.setRegisters(first);
            cpu.step();
            for (int i = 0; i < 3; i++) {
                const uint64_t c = cpu.cycles();
                cpu.step();
                t[fast][i] = cpu.cycles() - c;
            }
            cpu.getControl060Registers(r);
            r.buscr = 0;
            expect("setControl060Registers() refused", cpu.setControl060Registers(r));
            cpu.clearFastPages();
        }
        title = "writes after the lock";
        for (int i = 0; i < 3; i++) check("fast pages: as through the Bus", t[1][i], t[0][i]);
    }
    cpu.setRegisters(first);
    // reset(): 45 clocks with the two reads and the first long word of instructions (Table 10-26); a PC of 2 mod 4
    // needs two long words
    for (int odd = 0; odd < 2; odd++) {
        program(odd ? "reset(), PC = 2 mod 4" : "reset()", {NOP});
        mem.put(0, 4, SSP);
        mem.put(4, 4, CODE + 2 * (uint32_t)odd);
        const uint64_t c = cpu.cycles();
        cpu.reset();
        check("clocks", cpu.cycles() - c, odd ? 47 : 45);
    }
}

// The third review of #200
void testReview3() {
    // An instruction whose operand resources060() does not name, as MULU.L (A1),D1, DIVU.L (A1),D1 and PEA (A1)
    // (pOEP-only), waits for the fill of a data line as ADD.L (A1),D1 does when it hits another line (10.3.4); ADD.L
    // (A0),D0 misses
    {
        static const char* const names[4] = {"ADD.L (A1),D1", "MULU.L (A1),D1", "DIVU.L (A1),D1", "PEA (A1)"};
        static const uint16_t ops[4][2] = {{0xd291, NOP}, {0x4c11, 0x1001}, {0x4c51, 0x1001}, {0x4851, NOP}};
        uint64_t d[4] = {0, 0, 0, 0};
        for (int k = 0; k < 4; k++) {
            uint64_t t[2] = {0, 0};
            for (int miss = 0; miss < 2; miss++) {
                program(names[k], {0xd090, ops[k][0], ops[k][1]});
                mem.put(B, 4, 3);
                setCacr(EDC | EIC);
                copyback(true);
                t[0] = measure(true, 2);
                first.a[0] = A + 0xa00; // a line not in the cache
                t[1] = measure(false, 2);
            }
            d[k] = t[1] - t[0];
        }
        title = "after ADD.L (A0),D0 that misses";
        expect("ADD.L (A1),D1 waits for the fill", d[0] > 0);
        check("MULU.L (A1),D1 as ADD.L (A1),D1", d[1], d[0]);
        check("DIVU.L (A1),D1 as ADD.L (A1),D1", d[2], d[0]);
        check("PEA (A1), a write, as ADD.L (A1),D1", d[3], d[0]);
    }
    // A buffered write while a data line fills: what it waited for the store buffer is no more wait for the fill.
    // ADD.L (A0),D0 misses with 255 wait states on each read; then MOVE.L D1,(A1) to a write-through page with the
    // store buffer waits as TST.L (A1), a hit, does, and takes its bus time beside
    {
        static const char* const names[2] = {"TST.L (A1)", "MOVE.L D1,(A1)"};
        static const uint16_t ops[2] = {0x4a91, 0x2281};
        uint64_t t[2] = {0, 0};
        alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
        for (int k = 0; k < 2; k++) {
            program(names[k], {0xd090, ops[k]});
            setCacr(EDC | EIC | ESB);
            expect("setExtension() refused", cpu.setExtension(extension, sizeof extension));
            m68k::BusClass slow;
            slow.portWidth = 32;
            slow.waits.read32 = 255;
            expect("setBusClass() refused", cpu.setBusClass(1, slow));
            expect("setPageClass() refused", cpu.setPageClass(0, 1, 1));
            measure(true, 2);
            first.a[0] = A + 0xc00; // a line not in the cache
            t[k] = measure(false, 2);
            expect("setPageClass() refused", cpu.setPageClass(0, 1, 0));
        }
        title = "after ADD.L (A0),D0 that misses, 255 wait states";
        expect("TST.L (A1) waits for the fill", t[0] > 3 * 255);
        check("MOVE.L D1,(A1) as TST.L (A1)", t[1], t[0]);
    }
    // A double fault after FDIV.X FP1,FP0: the halted exception processing waits for the FPU as the one that goes on
    // does (charge060()). MOVE.L $5000.W,D0 fails, the vector odd or not
    {
        uint64_t t[2] = {0, 0};
        for (int odd = 0; odd < 2; odd++) {
            program(odd ? "FDIV, MOVE.L $5000.W,D0, vector odd: double fault" : "FDIV, MOVE.L $5000.W,D0",
                    {0xf200, 0x0420, 0x2038, 0x5000});
            setCacr(EIC);
            if (odd) mem.put(8, 4, handler(2) + 1);
            mem.readFailAt = 0x5000;
            fpRegisters(0);
            t[odd] = measure(true, 2);
            expect("halted", cpu.halted() == (odd != 0));
            mem.readFailAt = 0xffffffffu;
        }
        title = "FDIV.X FP1,FP0, MOVE.L $5000.W,D0";
        check("double fault: as without", t[1], t[0]);
        expect("it waits for the FPU", t[0] > 19 + 4);
    }
    // The push of a dirty line is no fill: a hit after it does not wait for it (README). Four lines of one set made
    // dirty or clean by MOVE.L D1,(An) or TST.L (An), then TST.L (A6) misses in the same set and pushes or not; TST.L
    // (A1) hits. CINVA DC first, then TST.L (A1) puts B's line in the cache
    {
        uint64_t t[2] = {0, 0};
        for (int dirty = 0; dirty < 2; dirty++) {
            const uint16_t w = dirty ? 0x2481 : 0x4a92; // MOVE.L D1,(A2) or TST.L (A2); +0x200 or +1 for the next An
            const uint16_t step = dirty ? 0x200 : 1;
            program(dirty ? "TST.L (A1) after a push" : "TST.L (A1) after a miss without a push",
                    {0xf458, 0x4a91, w, (uint16_t)(w + step), (uint16_t)(w + 2 * step), (uint16_t)(w + 3 * step),
                     0x4a96, 0x4a91});
            setCacr(EDC | EIC);
            copyback(true);
            for (int i = 2; i <= 6; i++) first.a[i] = 0x6400 + 0x800 * (uint32_t)(i - 2); // one set
            t[dirty] = measure(true, 8);
        }
        title = "TST.L (A1) after TST.L (A6) that misses";
        check("after a push as without", t[1], t[0]);
    }
    // The store buffer of four entries and the time line of one instruction (fable-fpu's F3): MOVEM.L D0-A7,(A1) with
    // its 16 writes, 1 clock of its row each, takes what 16 x MOVE.L D0,(A1)+ take: 25, and the NOP after it 16, as
    // the bus does a write in 2 clocks (write-through with ESB, no wait states, all in the caches)
    {
        uint64_t movem = 0, nop = 0, moves = 0;
        for (int k = 0; k < 2; k++) {
            if (k)
                program("16 x MOVE.L D0,(A1)+, NOP", {0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0,
                                                    0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0});
            else
                program("MOVEM.L D0-A7,(A1), NOP", {0x48d1, 0xffff});
            setCacr(EDC | EIC | ESB);
            uint64_t c = 0, mid = 0;
            for (int run = 0; run < 2; run++) {
                cpu.setRegisters(first);
                cpu.step();
                c = cpu.cycles();
                for (int i = 0; i < (k ? 16 : 1); i++) cpu.step();
                mid = cpu.cycles();
                cpu.step(); // NOP
            }
            if (k)
                moves = mid - c;
            else
                movem = mid - c;
            nop = cpu.cycles() - mid;
            title = k ? "16 x MOVE.L D0,(A1)+, NOP" : "MOVEM.L D0-A7,(A1), NOP";
            check("the NOP waits for the bus", nop, 16);
        }
        title = "MOVEM.L D0-A7,(A1)";
        check("clocks", movem, 25);
        check("as 16 x MOVE.L D0,(A1)+", movem, moves);
    }
    // The stall of a register used for an address lies inside the wait for a fill (10.2, 3.; 10.3.4): ADD.L (A0),D0
    // misses with 3 wait states on each read, ADDQ.L #1,A1 or ADDQ.L #1,D3, then MOVE.L (A1),D1 hits another line and
    // waits as long with its stall of 2 as without
    {
        uint64_t t[2] = {0, 0};
        alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
        for (int stall = 0; stall < 2; stall++) {
            program(stall ? "ADDQ.L #1,A1, MOVE.L (A1),D1 after a miss" : "ADDQ.L #1,D3, MOVE.L (A1),D1 after a miss",
                    {0xd090, (uint16_t)(stall ? 0x5289 : 0x5283), 0x2211});
            setCacr(EDC | EIC);
            copyback(true);
            expect("setExtension() refused", cpu.setExtension(extension, sizeof extension));
            m68k::BusClass slow;
            slow.portWidth = 32;
            slow.waits.read32 = 3;
            expect("setBusClass() refused", cpu.setBusClass(1, slow));
            expect("setPageClass() refused", cpu.setPageClass(0, 1, 1));
            first.a[1] = B - 1; // (A1) at B after the ADDQ, or B - 1: the same line
            if (!stall) first.a[1] = B;
            measure(true, 3);
            first.a[0] = A + 0xe00; // a line not in the cache
            t[stall] = measure(false, 3);
            expect("setPageClass() refused", cpu.setPageClass(0, 1, 0));
        }
        title = "MOVE.L (A1),D1 during a fill";
        expect("it waits for the fill", t[0] > 2);
        check("with a stall of 2 as without", t[1], t[0]);
    }
}

// Wait states on every access of the 64 KB of the test (0: none)
void waitStates(int read, int write) {
    alignas(void*) static unsigned char extension[m68k::Cpu::extensionSize(0)];
    expect("setExtension() refused", cpu.setExtension(extension, sizeof extension));
    m68k::BusClass slow;
    slow.portWidth = 32;
    slow.waits.read8 = slow.waits.read16 = slow.waits.read32 = (uint8_t)read;
    slow.waits.write8 = slow.waits.write16 = slow.waits.write32 = (uint8_t)write;
    expect("setBusClass() refused", cpu.setBusClass(1, slow));
    expect("setPageClass() refused", cpu.setPageClass(0, 1, read || write ? 1 : 0));
}

// The clocks of the instructions words after the NOP and with the NOP after them (steps: the instructions), in the
// second run; FP registers set for each run
uint64_t clocksOf(const char* name, std::initializer_list<uint16_t> words, int steps, uint32_t cacr, int read = 0,
                  int write = 0, void (*setup)() = nullptr) {
    program(name, words);
    setCacr(cacr);
    waitStates(read, write);
    if (setup) setup();
    mem.put(A, 4, 3); // no divide by zero
    mem.put(A + 4, 4, 3);
    mem.put(B, 4, 3);
    uint64_t t = 0;
    for (int run = 0; run < 2; run++) {
        fpRegisters(0);
        cpu.setRegisters(first);
        cpu.step();
        const uint64_t c = cpu.cycles();
        for (int i = 0; i <= steps; i++) cpu.step();
        t = cpu.cycles() - c;
    }
    waitStates(0, 0);
    return t;
}

// The stall of a register used for an address (10.2, 3.) lies before the operands: inside a wait for the bus time or the
// store buffer that was there before the instruction, but not inside one for its own writes. ADDQ.L #4,A1 or ADDQ.L
// #4,A3, then a write to (A1), with a stall of 2 after the first
void testStallInWait() {
    const auto clocks = [](const char* name, std::initializer_list<uint16_t> words, int steps, int write) {
        return clocksOf(name, words, steps - 1, EIC | ESB, 0, write); // without the NOP
    };
    title = "a stall inside the wait for the store buffer";
    // MOVE.L D0,(A2) four times, with 10 wait states: the next write waits
    const uint64_t dep = clocks("ADDQ.L #4,A1, MOVE.L D0,(A1)", {0x2480, 0x2480, 0x2480, 0x2480, 0x5889, 0x2280}, 6, 10);
    const uint64_t free = clocks("ADDQ.L #4,A3, MOVE.L D0,(A1)", {0x2480, 0x2480, 0x2480, 0x2480, 0x588b, 0x2280}, 6, 10);
    const uint64_t before = clocks("MOVE.L D0,(A2), ADDQ.L #4,A3", {0x2480, 0x2480, 0x2480, 0x2480, 0x588b}, 5, 10);
    check("the write waits", free - before, 8);
    check("no longer with the stall", dep, free);

    title = "a stall before writes that fill the store buffer";
    const uint64_t own1 = clocks("ADDQ.L #4,A1, MOVEM.L D0-A7,(A1)", {0x5889, 0x48d1, 0xffff}, 2, 0);
    const uint64_t own0 = clocks("ADDQ.L #4,A3, MOVEM.L D0-A7,(A1)", {0x588b, 0x48d1, 0xffff}, 2, 0);
    check("the whole stall", own1 - own0, 2);

    // The write of MOVE.L D0,(A2) takes 2 + 1 on the bus: 1 is left after it and ADDQ
    title = "a stall longer than the bus is busy";
    const uint64_t part1 = clocks("MOVE.L, ADDQ.L #4,A1, MOVEM.L", {0x2480, 0x5889, 0x48d1, 0xffff}, 3, 1);
    const uint64_t part0 = clocks("MOVE.L, ADDQ.L #4,A3, MOVEM.L", {0x2480, 0x588b, 0x48d1, 0xffff}, 3, 1);
    check("the rest of the stall", part1 - part0, 1);

    // With ESS: MOVE USP,A1 or A3 (pOEP-only), MOVEQ #1,D4 and beside it MOVE.L D0,(A1); before them the four writes
    // with 10 wait states, or without: then the bus is free, and the stall counts
    title = "the stall of a second instruction inside its wait";
    uint64_t second[2][2];
    for (int k = 0; k < 4; k++)
        second[k >> 1][k & 1] = clocksOf("MOVE USP,An, MOVEQ, MOVE.L D0,(A1)",
                                         {0x2480, 0x2480, 0x2480, 0x2480, (uint16_t)(k & 1 ? 0x4e6b : 0x4e69), 0x7801,
                                          0x2280},
                                         6, EIC | ESB, 0, k & 2 ? 10 : 0, [] {
                                             setPcr(1);
                                             first.usp = B;
                                         });
    check("with the bus free it counts", second[0][0] - second[0][1], 2);
    check("no longer with the stall", second[1][0], second[1][1]);

    // The instruction's own cycles beside it begin later with the stall: a NOP after the write waits as long as without
    title = "a buffered write after a stall";
    const uint64_t nop1 = clocksOf("ADDQ.L #4,A1, MOVE.L D0,(A1), NOP", {0x5889, 0x2280}, 2, EIC | ESB, 0, 10);
    const uint64_t nop0 = clocksOf("ADDQ.L #4,A3, MOVE.L D0,(A1), NOP", {0x588b, 0x2280}, 2, EIC | ESB, 0, 10);
    check("the bus is free later", nop1 - nop0, 2);

    // And the fill of a line of data: ADD.L (A0),D0 misses, MOVE.L (A2),D1 hits another line and waits for it
    uint64_t fill[2];
    for (int stall = 0; stall < 2; stall++) {
        program(stall ? "ADDQ.L #4,A0, ADD.L (A0),D0, MOVE.L (A2),D1" : "ADDQ.L #4,A3, ADD.L (A0),D0, MOVE.L (A2),D1",
                {(uint16_t)(stall ? 0x5888 : 0x588b), 0xd090, 0x2212});
        setCacr(EDC | EIC);
        waitStates(3, 0);
        first.a[2] = B;
        measure(true, 3);
        first.a[0] = A + 0x400 - (stall ? 4 : 0); // a line not in the cache
        fill[stall] = measure(false, 3);
        waitStates(0, 0);
    }
    title = "the fill of a line after a stall";
    expect("it waits for the fill", fill[0] > 4);
    check("the fill ends later", fill[1], fill[0]);
}

// The source of MOVE16 waits for the fill of a data line as every operand does (10.3.4), before the table search for it:
// TST.L (A3) for the ATC, ADD.L (A0),D0 that misses or ADD.L D1,D0, then MOVE16 (A1)+,(A2)+ from a page that is not in
// the ATC. With 10 wait states on reads the rest of the line takes 3 x 11, of which ADD.L leaves all but its 1
void testMove16InFill() {
    uint64_t t[2];
    for (int miss = 0; miss < 2; miss++) {
        program(miss ? "TST.L (A3), ADD.L (A0),D0, MOVE16 (A1)+,(A2)+" : "TST.L (A3), ADD.L D1,D0, MOVE16 (A1)+,(A2)+",
                {0x4a93, (uint16_t)(miss ? 0xd090 : 0xd081), 0xf621, 0xa000});
        mmu(0x18);
        setCacr(EDC | EIC);
        waitStates(10, 0);
        first.a[2] = A + 0x500;
        first.a[3] = A + 0x600;
        measure(true, 3);
        first.a[0] = A + 0x700; // a line not in the cache
        first.a[1] = 0x9000;    // a page not in the ATC
        t[miss] = measure(false, 3);
        waitStates(0, 0);
    }
    title = "MOVE16 (A1)+,(A2)+ during a fill";
    check("the search begins after the fill", t[1] - t[0], 3 * 11 - 1);
}

// The fourth review of #200 (astra's six): the classes of one time line, one place for every operand, the registers of
// every effective address
void testReview4() {
    // MOVEM.L D0-A7,(A1) with the caches and translation off goes through the same time line (the direct path of a
    // write): as 16 x MOVE.L D0,(A1)+, both with the NOP after them
    {
        const uint64_t movem = clocksOf("MOVEM.L D0-A7,(A1), caches off", {0x48d1, 0xffff}, 1, EIC | ESB);
        const uint64_t moves = clocksOf("16 x MOVE.L D0,(A1)+, caches off",
                                        {0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0,
                                         0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0, 0x22c0},
                                        16, EIC | ESB);
        title = "MOVEM.L D0-A7,(A1), caches off";
        check("as 16 x MOVE.L D0,(A1)+", movem, moves);
        check("and NOP", movem, 41);
        // With the instruction cache off too (no cache: the direct path), only the fetches cost more, about as for
        // ADDI.W #1,D3 of the same length (the time line of the writes adds no 15 clocks)
        const uint64_t m0 = clocksOf("MOVEM.L D0-A7,(A1), no cache", {0x48d1, 0xffff}, 1, ESB);
        const uint64_t a0 = clocksOf("ADDI.W #1,D3, no cache", {0x0643, 0x0001}, 1, ESB);
        const uint64_t a1 = clocksOf("ADDI.W #1,D3", {0x0643, 0x0001}, 1, EIC | ESB);
        expect("no cache: the fetches cost", a0 > a1);
        expect("no cache: only the fetches cost more", m0 - movem < 2 * (a0 - a1));
    }
    // MOVE16 waits for the bus that a buffered write before it uses: MOVE.L D0,(A0) or MOVE.L D0,D3 before it, 30 wait
    // states on writes; the difference is the time left of the write (2 + 30, less the 1 of MOVE.L)
    {
        const uint64_t after = clocksOf("MOVE.L D0,(A0), MOVE16 (A1)+,(A2)+", {0x2080, 0xf621, 0xa000}, 2, EIC | ESB, 0,
                                        30);
        const uint64_t alone = clocksOf("MOVE.L D0,D3, MOVE16 (A1)+,(A2)+", {0x2600, 0xf621, 0xa000}, 2, EIC | ESB, 0,
                                        30);
        title = "MOVE16 after a buffered write";
        check("it waits for the write", after - alone, 2 + 30 - 1);
    }
    // The wait for the FPU comes before the first operand: after FSQRT.X FP1,FP0, FMOVEM.L (A1),FPCR/FPSR takes as
    // much more than FMOVE.L (A1),FPCR as it does alone
    {
        const uint64_t two = clocksOf("FSQRT, FMOVEM.L (A1),FPCR/FPSR", {0xf200, 0x0404, 0xf211, 0x9800}, 2, EIC | EDC);
        const uint64_t one = clocksOf("FSQRT, FMOVE.L (A1),FPCR", {0xf200, 0x0404, 0xf211, 0x9000}, 2, EIC | EDC);
        const uint64_t twoAlone = clocksOf("FMOVEM.L (A1),FPCR/FPSR", {0xf211, 0x9800}, 1, EIC | EDC);
        const uint64_t oneAlone = clocksOf("FMOVE.L (A1),FPCR", {0xf211, 0x9000}, 1, EIC | EDC);
        title = "FMOVEM.L (A1),FPCR/FPSR after FSQRT";
        check("the second register as alone", two - one, twoAlone - oneAlone);
    }
    // TAS waits for the FPU before its own bus cycles (10.2, 6.): after FSQRT their wait states add as much as alone
    {
        const uint64_t slow = clocksOf("FSQRT, TAS (A0), 10 wait states", {0xf200, 0x0404, 0x4ad0}, 2, EIC, 10, 10);
        const uint64_t fast = clocksOf("FSQRT, TAS (A0)", {0xf200, 0x0404, 0x4ad0}, 2, EIC);
        const uint64_t slowAlone = clocksOf("TAS (A0), 10 wait states", {0x4ad0}, 1, EIC, 10, 10);
        const uint64_t fastAlone = clocksOf("TAS (A0)", {0x4ad0}, 1, EIC);
        title = "TAS (A0) after FSQRT";
        expect("wait states cost", slowAlone > fastAlone);
        check("its wait states as alone", slow - fast, slowAlone - fastAlone);
    }
    // PFLUSHA has no effective address: no stall after ADDQ.L #1,A0 ($F518 is no (A0)+)
    check("PFLUSHA after ADDQ.L #1,A0", clocksOf("ADDQ.L #1,A0, PFLUSHA", {0x5288, 0xf518}, 2, EIC),
          clocksOf("ADDQ.L #1,A1, PFLUSHA", {0x5289, 0xf518}, 2, EIC));
    // MULU.L (A0),D1 and DIVU.L (A0),D1 use A0 for the address: 2 clocks of stall after ADDQ.L #4,A0 (10.2, 3.)
    {
        static const char* const names[2] = {"MULU.L (A0),D1", "DIVU.L (A0),D1"};
        static const uint16_t ops[2] = {0x4c10, 0x4c50};
        for (int k = 0; k < 2; k++) {
            const uint64_t a0 = clocksOf(names[k], {0x5888, ops[k], 0x1001}, 2, EIC | EDC);
            const uint64_t a2 = clocksOf(names[k], {0x588a, ops[k], 0x1001}, 2, EIC | EDC);
            title = names[k];
            check("a stall of 2 after ADDQ.L #4,A0", a0 - a2, 2);
        }
    }
}

// The registers used for an address that are not in an effective address (10.2, 3.): a push of the stack and
// MOVE16 (Ay)+ are address results, as -(An) and (An)+, so a later use of the register as a base does not stall
void testReview5() {
    check("MOVE.L (A7),D1 after PEA (A0)", clocksOf("PEA (A0), MOVE.L (A7),D1", {0x4850, 0x2217}, 2, EIC | EDC),
          clocksOf("PEA (A0), MOVE.L (A1),D1", {0x4850, 0x2211}, 2, EIC | EDC));
    check("MOVE.L (A0),D1 after MOVE16 (A0)+,$3200",
          clocksOf("MOVE16 (A0)+,$3200, MOVE.L (A0),D1", {0xf600, 0, 0x3200, 0x2210}, 2, EIC | EDC),
          clocksOf("MOVE16 (A0)+,$3200, MOVE.L (A1),D1", {0xf600, 0, 0x3200, 0x2211}, 2, EIC | EDC));
}

// The fifth review of #200 (astra's three at 78b1b806)
void testReview6() {
    // BKPT synchronizes before its exception (10.2, 6.): the wait states of its frame writes come after FSQRT's end,
    // as alone (the steps: FSQRT, BKPT, the RTE of the handler)
    {
        const uint64_t slow = clocksOf("FSQRT, BKPT #0, 10 wait states", {0xf200, 0x0404, 0x4848}, 2, EIC, 0, 10);
        const uint64_t fast = clocksOf("FSQRT, BKPT #0", {0xf200, 0x0404, 0x4848}, 2, EIC);
        const uint64_t slowAlone = clocksOf("BKPT #0, 10 wait states", {0x4848}, 1, EIC, 0, 10);
        const uint64_t fastAlone = clocksOf("BKPT #0", {0x4848}, 1, EIC);
        title = "BKPT #0 after FSQRT";
        expect("wait states cost", slowAlone > fastAlone);
        check("its wait states as alone", slow - fast, slowAlone - fastAlone);
    }
    {
        // The operands of a bit field on the time line are those of its row in Table 10-16 (README): BFCHG of 5 bytes
        // (4/2) writes from row clock 4, of 4 bytes (2/1) from row clock 2, also with the caches on (writeField060()).
        // With ESB and 10 wait states each write is buffered and takes 2 + 10 of the bus; the NOP after waits for it
        const uint64_t five = clocksOf("BFCHG (A0){1:32}", {0xead0, 0x0040}, 1, EIC | EDC | ESB, 0, 10);
        const uint64_t four = clocksOf("BFCHG (A0){0:32}", {0xead0, 0x0000}, 1, EIC | EDC | ESB, 0, 10);
        title = "BFCHG (A0){1:32}, 10 wait states";
        check("one more write of 2 + 10 than BFCHG (A0){0:32}, 2 clocks later", five - four, 12 + 2);
    }
    // Each part of a bit field of 5 bytes is an operand of its own, also with the caches on (writeField060()): from a
    // copyback page into a writethrough page only its second part goes to the bus, at row clock 5 (Table 10-16: after
    // the 4 reads and the first write); the other way only its first, at row clock 4. With ESB and 10 wait states the
    // write is buffered (1 byte or 1 long word: one cycle of 2 + 10) and the NOP after waits for it: 1 clock more
    {
        struct Field {
            static void pages(uint32_t a0) {
                mmu(0x38); // A's page (0x3000) copyback (CM = 01), the others writethrough
                first.a[0] = a0;
            }
            static void forward() { pages(0x3fff); } // 1 byte at 0x3FFF (copyback), 4 at 0x4000 (writethrough)
            static void back() { pages(0x2fff); }    // 1 byte at 0x2FFF (writethrough), 4 at 0x3000 (copyback)
        };
        const uint64_t forward = clocksOf("BFCHG (A0){1:32}, copyback to writethrough", {0xead0, 0x0040}, 1,
                                          EIC | EDC | ESB, 0, 10, Field::forward);
        const uint64_t back = clocksOf("BFCHG (A0){1:32}, writethrough to copyback", {0xead0, 0x0040}, 1,
                                       EIC | EDC | ESB, 0, 10, Field::back);
        title = "BFCHG (A0){1:32} across two pages, 10 wait states";
        check("the second part 1 clock after the first", forward - back, 1);
    }
    // MOVE USP,A0 names A0 as its result also when A0 keeps its value (MOVE A0,USP before it): MOVE.L (A0),D1 after it
    // stalls 2 clocks (10.2, 3.), MOVE.L (A1),D1 does not
    {
        const uint64_t a0 = clocksOf("USP, MOVE.L (A0),D1", {0x4e60, 0x4e68, 0x2210}, 3, EIC | EDC);
        const uint64_t a1 = clocksOf("USP, MOVE.L (A1),D1", {0x4e60, 0x4e68, 0x2211}, 3, EIC | EDC);
        title = "MOVE.L (A0),D1 after MOVE USP,A0 of the same value";
        check("a stall of 2", a0 - a1, 2);
    }
}

int main() {
    cpu.set68060(&unit, &fpu);
    testTables();
    testMisses();
    testPairs();
    testState();
    testAllOpcodes();
    testBranches();
    testExceptions();
    testFpu();
    testReview();
    testReview3();
    testReview4();
    testStallInWait();
    testMove16InFill();
    testReview5();
    testReview6();
    if (failures) {
        printf("FAILED: %d\n", failures);
        return 1;
    }
    printf("OK\n");
    return 0;
}
