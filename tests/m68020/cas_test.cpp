// Tests of CAS, CAS2 and the bus lock (Bus::busLock()) of the MC68020 (M10.6).
//
// The expected values come from the M68000 Family Programmer's Reference Manual (PRM), 4-66 to 4-68 (CAS, CAS2), and
// the MC68020 User's Manual (UM), 5.3.3 on page 5-39 (the read-modify-write cycle: RMC is asserted from the first bus
// cycle of the operation to its last), and the bus lock as the header describes it (m68k.h, Bus::busLock()).
//
// A failing comparison writes nothing: UM 5-39 says "Depending on the compare results of the CAS and CAS2
// instructions, the write cycle(s) may not occur", and the timing table on UM 8-38 gives the unsuccessful CAS
// 12(1/0/0) and CAS2 19(2/0/0) (read/prefetch/write cycles), against 15(1/0/1) and 23(2/0/2) when successful. The
// PRM (4-68) names the write-back as a feature of the MC68040.
//
// Not compared, as the manuals leave them open: the order of the accesses inside the locked sequence; memory after a
// CAS2 whose operands overlap with different update values (PRM 4-68: undefined); clocks.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 300) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}
bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures <= 300) printf("  %s: %s\n", name, what);
    return false;
}

const uint32_t CODE = 0x1000, CODE_END = 0x1100, DATA = 0x8000, DATA2 = 0x9000, STACK = 0x20000;
const uint16_t NOP = 0x4e71;
const int BUS_ERROR = 2;
uint32_t handler(int vector) { return 0x6000 + (uint32_t)vector * 0x10; }

// ---- The bus: 1 MB mirrored, 32-bit ports. Logs every call; can end one access with a bus error ----

struct Call {
    char kind; // r read, w write, L busLock(true), U busLock(false), t / T tasRead / tasWrite
    int size;
    uint32_t addr;
    uint32_t value;
    int fc;
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    uint8_t m[0x100000];
    Call log[512];
    int count = 0;
    uint32_t failAddr = 0xffffffff; // a read or write whose bytes include this address ends with a bus error
    char failKind = 0;              // 'r' or 'w'

    uint8_t& at(uint32_t a) { return m[a & 0xfffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) at(a + (uint32_t)i) = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
    void note(char kind, int size, uint32_t a, uint32_t v, int fc) {
        if (count < 512) log[count++] = Call{kind, size, a, v, fc};
        if (kind == failKind && failAddr - a < (uint32_t)size) {
            failKind = 0; // once
            cpu->busError(a, kind == 'w', fc);
        }
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const uint32_t v = get(a, size);
        note('r', size, a, v, fc);
        return v;
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note('w', size, a, v, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    uint8_t tasRead(uint32_t a, int fc) override {
        note('t', 1, a, at(a), fc);
        return at(a);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        note('T', 1, a, v, fc);
        at(a) = v;
    }
    void busLock(bool locked) override {
        if (count < 512) log[count++] = Call{locked ? 'L' : 'U', 0, 0, 0, 0};
    }
};

Mem mem;
m68k::Cpu cpu(&mem);

// ---- Running one instruction ----

struct Regs {
    uint32_t d[8], a[7];
    uint16_t ccr;
};

Regs defaults() {
    Regs r;
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111111u * (uint32_t)(i + 1);
    for (int i = 0; i < 7; i++) r.a[i] = 0;
    r.a[0] = DATA;
    r.a[1] = DATA2;
    r.ccr = 0x10; // X set: CAS keeps it
    return r;
}

// Code at CODE (then NOPs), vectors at 0 with a handler of NOPs each; supervisor mode, mask 7
void run(const uint16_t* code, int words, const Regs& in) {
    mem.cpu = &cpu;
    mem.put(0, 4, STACK);
    mem.put(4, 4, CODE);
    for (int v = 2; v < 256; v++) {
        mem.put((uint32_t)v * 4, 4, handler(v));
        for (uint32_t a = 0; a < 16; a += 2) mem.put(handler(v) + a, 2, NOP);
    }
    for (uint32_t a = CODE; a < CODE_END; a += 2) mem.put(a, 2, NOP);
    for (int i = 0; i < words; i++) mem.put(CODE + 2 * (uint32_t)i, 2, code[i]);
    cpu.reset();
    m68k::Registers r;
    cpu.getRegisters(r);
    for (int i = 0; i < 8; i++) r.d[i] = in.d[i];
    for (int i = 0; i < 7; i++) r.a[i] = in.a[i];
    r.sr = (uint16_t)(0x2700 | in.ccr);
    r.pc = CODE;
    r.ssp = STACK;
    r.prefetch[0] = (uint16_t)mem.get(CODE, 2);
    r.prefetch[1] = (uint16_t)mem.get(CODE + 2, 2);
    cpu.setRegisters(r);
    mem.count = 0;
    cpu.step();
}

m68k::Registers regs() {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

uint32_t mask(int size) { return size == 1 ? 0xff : size == 2 ? 0xffff : 0xffffffff; }
uint32_t msb(int size) { return size == 1 ? 0x80 : size == 2 ? 0x8000 : 0x80000000; }

// The flags of a comparison: destination - source, as CMP (PRM 4-66), with X kept
uint16_t cmpFlags(uint32_t dst, uint32_t src, int size, uint16_t x) {
    dst &= mask(size);
    src &= mask(size);
    const uint32_t r = (dst - src) & mask(size);
    uint16_t f = (uint16_t)(x & 0x10);
    if (r & msb(size)) f |= 8;
    if (!r) f |= 4;
    if ((dst ^ src) & (dst ^ r) & msb(size)) f |= 2;
    if (src > dst) f |= 1;
    return f;
}

// The locked sequence (UM 5-39; m68k.h, Bus::busLock()): one busLock(true) and one busLock(false); every access to an
// operand byte inside them, nothing else inside them, each access with FC 5. operands: [addr, addr + size) pairs
struct Range {
    uint32_t addr;
    int size;
};
void checkLock(const char* name, std::initializer_list<Range> operands, bool all = true) {
    int lock = -1, unlock = -1, locks = 0, unlocks = 0;
    for (int i = 0; i < mem.count; i++) {
        if (mem.log[i].kind == 'L') {
            locks++;
            lock = i;
        }
        if (mem.log[i].kind == 'U') {
            unlocks++;
            unlock = i;
        }
    }
    check(name, "busLock(true) calls", (unsigned long)locks, 1);
    check(name, "busLock(false) calls", (unsigned long)unlocks, 1);
    if (locks != 1 || unlocks != 1) return;
    expect(name, "busLock(false) before busLock(true)", lock < unlock);
    bool touched[8] = {};
    for (int i = 0; i < mem.count; i++) {
        const Call& c = mem.log[i];
        if (c.kind != 'r' && c.kind != 'w') continue;
        bool operand = false;
        int k = 0;
        for (const Range& o : operands) {
            if (c.addr - o.addr < (uint32_t)o.size && c.addr + (uint32_t)c.size - o.addr <= (uint32_t)o.size) {
                operand = true;
                if (k < 8) touched[k] = true;
            }
            k++;
        }
        const bool inside = i > lock && i < unlock;
        char what[96];
        snprintf(what, sizeof what, "%c%d at $%lx %s the lock", c.kind, c.size, (unsigned long)c.addr,
                 inside ? "inside" : "outside");
        expect(name, what, operand == inside);
        if (operand) check(name, "FC of an operand access", (unsigned long)c.fc, 5);
    }
    if (!all) return;
    int k = 0;
    for (const Range& o : operands) {
        char what[64];
        snprintf(what, sizeof what, "operand at $%lx not read", (unsigned long)o.addr);
        expect(name, what, k >= 8 || touched[k]);
        k++;
    }
}

// The number of writes in the log
int writes() {
    int n = 0;
    for (int i = 0; i < mem.count; i++) n += mem.log[i].kind == 'w';
    return n;
}

// No busLock() call at all
void checkNoLock(const char* name) {
    for (int i = 0; i < mem.count; i++)
        expect(name, "busLock() called", mem.log[i].kind != 'L' && mem.log[i].kind != 'U');
}

// ---- CAS ----

struct CasCase {
    const char* name;
    int size;
    uint32_t addr;
    uint32_t memValue; // the operand in memory
    uint32_t dc;       // D1
    uint32_t du;       // D2
};

void testCas() {
    const CasCase cases[] = {
        // Equal: Du is written
        {"CAS.B equal", 1, DATA, 0x5a, 0x7777775a, 0xaaaaaaa5},
        {"CAS.W equal", 2, DATA, 0x1234, 0x77771234, 0xaaaa8765},
        {"CAS.L equal", 4, DATA, 0x89abcdef, 0x89abcdef, 0x13572468},
        // Not equal: the operand goes to the low part of Dc; flags as CMP
        {"CAS.B, V", 1, DATA, 0x80, 0x77777701, 0xaaaaaaa5},        // $80 - 1: V
        {"CAS.B, N C", 1, DATA, 0x00, 0x77777701, 0xaaaaaaa5},      // 0 - 1: N, C
        {"CAS.W, N V C", 2, DATA, 0x7fff, 0x7777ffff, 0xaaaa8765},  // $7FFF - $FFFF: N, V, C
        {"CAS.W", 2, DATA, 0x5678, 0x77771234, 0xaaaa8765},
        {"CAS.L, C", 4, DATA, 0x00000001, 0x80000000, 0x13572468}, // 1 - $80000000: N, V, C
        {"CAS.L", 4, DATA, 0x89abcdef, 0x89abcdee, 0x13572468},
        // Odd and misaligned addresses: no error (UM 5-14: data may be at any address)
        {"CAS.W at an odd address, equal", 2, DATA + 1, 0x1234, 0x1234, 0x8765},
        {"CAS.W at an odd address, not equal", 2, DATA + 3, 0x1234, 0x1233, 0x8765},
        {"CAS.L at 4n+1, equal", 4, DATA + 1, 0x89abcdef, 0x89abcdef, 0x13572468},
        {"CAS.L at 4n+2, not equal", 4, DATA + 2, 0x89abcdef, 0x0, 0x13572468},
        {"CAS.L at 4n+3, equal", 4, DATA + 3, 0x89abcdef, 0x89abcdef, 0x13572468},
        {"CAS.B at an odd address, equal", 1, DATA + 1, 0x5a, 0x5a, 0xa5},
    };
    for (const CasCase& c : cases) {
        const uint16_t op = (uint16_t)(c.size == 1 ? 0x0ad0 : c.size == 2 ? 0x0cd0 : 0x0ed0); // CAS Dc,Du,(A0)
        const uint16_t code[] = {op, 0x0081};                                                 // Du = D2, Dc = D1
        Regs in = defaults();
        in.a[0] = c.addr;
        in.d[1] = c.dc;
        in.d[2] = c.du;
        mem.put(c.addr - 4, 4, 0x01234567);
        mem.put(c.addr, c.size, c.memValue);
        mem.put(c.addr + (uint32_t)c.size, 4, 0x76543210);
        run(code, 2, in);
        const m68k::Registers r = regs();
        const bool equal = (c.memValue & mask(c.size)) == (c.dc & mask(c.size));
        check(c.name, "PC", r.pc, CODE + 4);
        check(c.name, "CCR", r.sr & 0x1f, cmpFlags(c.memValue, c.dc, c.size, 0x10));
        check(c.name, "memory", mem.get(c.addr, c.size), equal ? c.du & mask(c.size) : c.memValue);
        check(c.name, "memory before", mem.get(c.addr - 4, 4), 0x01234567);
        check(c.name, "memory after", mem.get(c.addr + (uint32_t)c.size, 4), 0x76543210);
        check(c.name, "Dc", r.d[1], equal ? c.dc : (c.dc & ~mask(c.size)) | c.memValue);
        check(c.name, "Du", r.d[2], c.du);
        check(c.name, "A0", r.a[0], c.addr);
        if (!equal) check(c.name, "writes after a failed comparison (UM 5-39, 8-38)", (unsigned long)writes(), 0);
        checkLock(c.name, {{c.addr, c.size}});
    }

    // Dc and Du the same register: equal writes it
    {
        const char* name = "CAS.L D1,D1,(A0), equal";
        const uint16_t code[] = {0x0ed0, 0x0041};
        Regs in = defaults();
        in.d[1] = 0xcafef00d;
        mem.put(DATA, 4, 0xcafef00d);
        run(code, 2, in);
        check(name, "memory", mem.get(DATA, 4), 0xcafef00d);
        check(name, "CCR", regs().sr & 0x1f, 0x14);
    }

    // Addressing modes: the effective address is computed once
    struct Mode {
        const char* name;
        uint16_t ea;
        uint16_t ext; // after the CAS extension word, if any
        int extWords;
        uint32_t addr;
        uint32_t a0After;
    };
    const Mode modes[] = {
        {"CAS.W D1,D2,(A0)+", 0x18, 0, 0, DATA, DATA + 2},
        {"CAS.W D1,D2,-(A0)", 0x20, 0, 0, DATA - 2, DATA - 2},
        {"CAS.W D1,D2,(6,A0)", 0x28, 6, 1, DATA + 6, DATA},
        {"CAS.W D1,D2,($7000).W", 0x38, 0x7000, 1, 0x7000, DATA},
    };
    for (const Mode& m : modes) {
        for (int equal = 0; equal < 2; equal++) {
            char name[80];
            snprintf(name, sizeof name, "%s, %s", m.name, equal ? "equal" : "not equal");
            const uint16_t code[] = {(uint16_t)(0x0cc0 | m.ea), 0x0081, m.ext};
            Regs in = defaults();
            in.d[1] = 0x00004321;
            in.d[2] = 0x0000beef;
            mem.put(m.addr, 2, equal ? 0x4321 : 0x4322);
            run(code, 2 + m.extWords, in);
            const m68k::Registers r = regs();
            check(name, "PC", r.pc, CODE + 4 + 2 * (uint32_t)m.extWords);
            check(name, "A0", r.a[0], m.a0After);
            check(name, "memory", mem.get(m.addr, 2), equal ? 0xbeef : 0x4322);
            check(name, "Dc", r.d[1], equal ? 0x4321 : 0x4322);
            if (!equal) check(name, "writes after a failed comparison (UM 5-39, 8-38)", (unsigned long)writes(), 0);
            checkLock(name, {{m.addr, 2}});
        }
    }

    // A bus error on the read or on the write ends the instruction and also releases the lock
    for (int onWrite = 0; onWrite < 2; onWrite++) {
        const char* name = onWrite ? "CAS.L, bus error on the write" : "CAS.L, bus error on the read";
        const uint16_t code[] = {0x0ed0, 0x0081};
        Regs in = defaults();
        in.d[1] = 0x12345678;
        mem.put(DATA, 4, 0x12345678); // equal: there is a write
        mem.failAddr = DATA;
        mem.failKind = onWrite ? 'w' : 'r';
        run(code, 2, in);
        mem.failKind = 0;
        checkLock(name, {{DATA, 4}}, false);
        // The failed access is the last one inside the lock
        int unlock = -1, last = -1;
        for (int i = 0; i < mem.count; i++) {
            if (mem.log[i].kind == 'U') unlock = i;
            if (mem.log[i].kind == (onWrite ? 'w' : 'r') && mem.log[i].addr == DATA && unlock < 0) last = i;
        }
        expect(name, "the failed access is not the last one before busLock(false)", last >= 0 && unlock == last + 1);
        check(name, "PC", regs().pc, handler(BUS_ERROR));
        check(name, "memory", mem.get(DATA, 4), 0x12345678);
    }
}

// ---- CAS2 ----

struct Cas2Case {
    const char* name;
    int size;
    uint32_t mem1, mem2; // at DATA (A0) and DATA2 (A1)
    uint32_t dc1, dc2;   // D1, D2
    uint32_t du1, du2;   // D3, D4
};

void testCas2() {
    const Cas2Case cases[] = {
        {"CAS2.W equal", 2, 0x1111, 0x2222, 0xaaaa1111, 0xbbbb2222, 0x33333333, 0x44444444},
        {"CAS2.L equal", 4, 0x11111111, 0x22222222, 0x11111111, 0x22222222, 0x33333333, 0x44444444},
        // The first comparison fails: flags of the first, both Dc loaded
        {"CAS2.W first differs", 2, 0x1111, 0x2222, 0xaaaa1112, 0xbbbb2222, 0x33333333, 0x44444444},
        {"CAS2.L first differs, N C", 4, 0x00000000, 0x22222222, 0x00000001, 0x22222222, 0x33333333, 0x44444444},
        // The first matches, the second fails: flags of the second
        {"CAS2.W second differs, V", 2, 0x1111, 0x8000, 0xaaaa1111, 0xbbbb0001, 0x33333333, 0x44444444},
        {"CAS2.L second differs", 4, 0x11111111, 0x22222222, 0x11111111, 0x22222223, 0x33333333, 0x44444444},
        // Both fail
        {"CAS2.L both differ", 4, 0x11111111, 0x22222222, 0x11111110, 0x22222220, 0x33333333, 0x44444444},
    };
    for (const Cas2Case& c : cases) {
        for (int dataRegs = 0; dataRegs < 2; dataRegs++) {
            char name[96];
            snprintf(name, sizeof name, "%s, Rn %s", c.name, dataRegs ? "D5:D6" : "A0:A1");
            const uint16_t op = c.size == 2 ? 0x0cfc : 0x0efc;
            // CAS2 D1:D2,D3:D4,(Rn1):(Rn2)
            const uint16_t r1 = dataRegs ? 0x5000 : 0x8000, r2 = dataRegs ? 0x6000 : 0x9000;
            const uint16_t code[] = {op, (uint16_t)(r1 | 3 << 6 | 1), (uint16_t)(r2 | 4 << 6 | 2)};
            Regs in = defaults();
            in.d[5] = DATA;
            in.d[6] = DATA2;
            in.d[1] = c.dc1;
            in.d[2] = c.dc2;
            in.d[3] = c.du1;
            in.d[4] = c.du2;
            mem.put(DATA, c.size, c.mem1);
            mem.put(DATA2, c.size, c.mem2);
            run(code, 3, in);
            const m68k::Registers r = regs();
            const uint32_t m = mask(c.size);
            const bool eq1 = (c.mem1 & m) == (c.dc1 & m), eq2 = (c.mem2 & m) == (c.dc2 & m);
            const uint16_t flags = eq1 ? cmpFlags(c.mem2, c.dc2, c.size, 0x10) : cmpFlags(c.mem1, c.dc1, c.size, 0x10);
            check(name, "PC", r.pc, CODE + 6);
            check(name, "CCR", r.sr & 0x1f, flags);
            if (eq1 && eq2) {
                check(name, "memory 1", mem.get(DATA, c.size), c.du1 & m);
                check(name, "memory 2", mem.get(DATA2, c.size), c.du2 & m);
                check(name, "Dc1", r.d[1], c.dc1);
                check(name, "Dc2", r.d[2], c.dc2);
            } else {
                check(name, "memory 1", mem.get(DATA, c.size), c.mem1);
                check(name, "memory 2", mem.get(DATA2, c.size), c.mem2);
                check(name, "Dc1", r.d[1], (c.dc1 & ~m) | c.mem1);
                check(name, "Dc2", r.d[2], (c.dc2 & ~m) | c.mem2);
                check(name, "writes after a failed comparison (UM 5-39, 8-38)", (unsigned long)writes(), 0);
            }
            check(name, "Du1", r.d[3], c.du1);
            check(name, "Du2", r.d[4], c.du2);
            check(name, "A0", r.a[0], DATA);
            check(name, "D5", r.d[5], DATA);
            checkLock(name, {{DATA, c.size}, {DATA2, c.size}});
        }
    }

    // Dc1 = Dc2 and a comparison fails: the register gets memory operand 1 (PRM 4-68)
    for (int which = 0; which < 2; which++) {
        const char* name = which ? "CAS2.L D1:D1, second differs" : "CAS2.L D1:D1, first differs";
        const uint16_t code[] = {0x0efc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x9000 | 4 << 6 | 1)};
        Regs in = defaults();
        in.d[1] = 0x11111111;
        mem.put(DATA, 4, which ? 0x11111111 : 0x11111112);
        mem.put(DATA2, 4, 0x22222222);
        run(code, 3, in);
        check(name, "D1", regs().d[1], which ? 0x11111111 : 0x11111112);
        check(name, "memory 1", mem.get(DATA, 4), which ? 0x11111111 : 0x11111112);
        check(name, "memory 2", mem.get(DATA2, 4), 0x22222222);
        check(name, "writes after a failed comparison", (unsigned long)writes(), 0);
        checkLock(name, {{DATA, 4}, {DATA2, 4}});
    }

    // Both operands at the same address (Rn1 = Rn2): defined when the update values agree, or when a comparison fails
    {
        const char* name = "CAS2.L (A0):(A0), equal, same update";
        const uint16_t code[] = {0x0efc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x8000 | 4 << 6 | 2)};
        Regs in = defaults();
        in.d[1] = in.d[2] = 0x5555aaaa;
        in.d[3] = in.d[4] = 0x0f0f0f0f;
        mem.put(DATA, 4, 0x5555aaaa);
        run(code, 3, in);
        check(name, "memory", mem.get(DATA, 4), 0x0f0f0f0f);
        check(name, "CCR", regs().sr & 0x1f, 0x14);
        check(name, "D1", regs().d[1], 0x5555aaaa);
        checkLock(name, {{DATA, 4}});
    }
    {
        const char* name = "CAS2.W (A0):(A0), different compare values";
        const uint16_t code[] = {0x0cfc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x8000 | 4 << 6 | 2)};
        Regs in = defaults();
        in.d[1] = 0xffff1234; // matches
        in.d[2] = 0xffff1235; // does not
        mem.put(DATA, 2, 0x1234);
        run(code, 3, in);
        check(name, "memory", mem.get(DATA, 2), 0x1234);
        check(name, "CCR", regs().sr & 0x1f, cmpFlags(0x1234, 0x1235, 2, 0x10));
        check(name, "D1", regs().d[1], 0xffff1234);
        check(name, "D2", regs().d[2], 0xffff1234);
        check(name, "writes after a failed comparison", (unsigned long)writes(), 0);
        checkLock(name, {{DATA, 2}});
    }

    // Odd and misaligned operands
    for (uint32_t off : {1u, 2u, 3u}) {
        char name[64];
        snprintf(name, sizeof name, "CAS2.L at +%lu, equal", (unsigned long)off);
        const uint16_t code[] = {0x0efc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x9000 | 4 << 6 | 2)};
        Regs in = defaults();
        in.a[0] = DATA + off;
        in.a[1] = DATA2 + 4 - off;
        in.d[1] = 0x01020304;
        in.d[2] = 0x05060708;
        mem.put(DATA + off, 4, 0x01020304);
        mem.put(DATA2 + 4 - off, 4, 0x05060708);
        run(code, 3, in);
        check(name, "PC", regs().pc, CODE + 6);
        check(name, "memory 1", mem.get(DATA + off, 4), in.d[3]);
        check(name, "memory 2", mem.get(DATA2 + 4 - off, 4), in.d[4]);
        checkLock(name, {{DATA + off, 4}, {DATA2 + 4 - off, 4}});
    }
    {
        const char* name = "CAS2.W at odd addresses, second differs";
        const uint16_t code[] = {0x0cfc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x9000 | 4 << 6 | 2)};
        Regs in = defaults();
        in.a[0] = DATA + 1;
        in.a[1] = DATA2 + 3;
        in.d[1] = 0x0000abcd;
        in.d[2] = 0x00000000;
        mem.put(DATA + 1, 2, 0xabcd);
        mem.put(DATA2 + 3, 2, 0x8001);
        run(code, 3, in);
        check(name, "D2", regs().d[2], 0x8001);
        check(name, "CCR", regs().sr & 0x1f, cmpFlags(0x8001, 0, 2, 0x10));
        check(name, "memory 1", mem.get(DATA + 1, 2), 0xabcd);
        check(name, "writes after a failed comparison", (unsigned long)writes(), 0);
        checkLock(name, {{DATA + 1, 2}, {DATA2 + 3, 2}});
    }

    // A bus error on either read releases the lock; nothing is written before both comparisons are done
    for (int second = 0; second < 2; second++) {
        const char* name = second ? "CAS2.L, bus error on operand 2" : "CAS2.L, bus error on operand 1";
        const uint16_t code[] = {0x0efc, (uint16_t)(0x8000 | 3 << 6 | 1), (uint16_t)(0x9000 | 4 << 6 | 2)};
        Regs in = defaults();
        in.d[1] = 0x11111111;
        in.d[2] = 0x22222222;
        mem.put(DATA, 4, 0x11111111);
        mem.put(DATA2, 4, 0x22222222);
        mem.failAddr = second ? DATA2 : DATA;
        mem.failKind = 'r';
        run(code, 3, in);
        mem.failKind = 0;
        checkLock(name, {{DATA, 4}, {DATA2, 4}}, false);
        int unlock = -1, failed = -1;
        for (int i = 0; i < mem.count; i++) {
            const Call& c = mem.log[i];
            if (c.kind == 'U') unlock = i;
            if (c.kind == 'r' && c.addr == (second ? DATA2 : DATA) && unlock < 0) failed = i;
            expect(name, "a write of an operand", !(c.kind == 'w' && (c.addr == DATA || c.addr == DATA2)));
        }
        expect(name, "the failed read is not the last access before busLock(false)",
               failed >= 0 && unlock == failed + 1);
        check(name, "PC", regs().pc, handler(BUS_ERROR));
        check(name, "memory 1", mem.get(DATA, 4), 0x11111111);
        check(name, "memory 2", mem.get(DATA2, 4), 0x22222222);
    }
}

// ---- Other instructions do not lock ----

void testNoLock() {
    struct Other {
        const char* name;
        uint16_t code[2];
        int words;
    };
    const Other others[] = {
        {"TAS (A0)", {0x4ad0}, 1},      // keeps tasRead / tasWrite
        {"MOVE.L (A0),D1", {0x2210}, 1},
        {"ADDQ.L #1,(A0)", {0x5290}, 1}, // read and write, not locked
        {"NOP", {NOP}, 1},
    };
    for (const Other& o : others) {
        run(o.code, o.words, defaults());
        checkNoLock(o.name);
    }
    // After a CAS, the next instruction is not locked
    const uint16_t code[] = {0x0ed0, 0x0081, 0x5290};
    Regs in = defaults();
    run(code, 3, in);
    mem.count = 0;
    cpu.step();
    checkNoLock("ADDQ after CAS");
}

} // namespace

int main() {
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: the library was built without the MC68020\n");
        return 1;
    }
    testCas();
    testCas2();
    testNoLock();
    if (failures) {
        printf("FAIL: m68020 CAS (%d failures)\n", failures);
        return 1;
    }
    printf("PASS: m68020 CAS\n");
    return 0;
}
