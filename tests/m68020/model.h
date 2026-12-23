// A simple model of the MC68020 for the tests: registers, memory, addressing modes and exception frames. Each test
// writes the instruction itself in a few lines, and compares the core with it.
//
// Written from the M68000 Family Programmer's Reference Manual (PRM), section 2 (addressing modes) and section 4
// (instructions), and from the MC68020 User's Manual (UM), 6.1.4, 6.1.5 and table 6-5 (frames). It is simple and slow
// on purpose, and not taken from the core.
//
// The Bus has ports of 8, 16 and 32 bits, chosen by the address.
//
// Compared: data and address registers, stack pointers, SR, PC, all of the memory, and which bytes the core reads and
// writes, with their function code, each exactly once. Not compared: the size and the order of the bus accesses, the
// instruction prefetch, clocks, and flags that the PRM calls undefined.
#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <utility>

#include "yac68k/m68k.h"

namespace m68020 {

// ---- The API of the 68020. Only this block and Bus's overrides name it ----

struct Cpu : m68k::Cpu {
    explicit Cpu(m68k::Bus* bus) : m68k::Cpu(bus) {
        if (setModel(m68k::Model::M68020)) return;
        printf("FAIL: the library was built without the MC68020\n");
        exit(1);
    }
    void setVbr(uint32_t vbr) {
        m68k::ControlRegisters c;
        getControlRegisters(c);
        c.vbr = vbr;
        if (setControlRegisters(c)) return;
        printf("FAIL: setControlRegisters() refused VBR %lx\n", (unsigned long)vbr);
        exit(1);
    }
};
// The interrupt stack pointer: A7 in supervisor mode with M clear. The tests don't set M
inline uint32_t& isp(m68k::Registers& r) { return r.ssp; }
// Traps that have a frame of format 2 (UM table 6-5) push one of format 0 until the core has the other formats (M10.7)
const bool FORMAT_2 = false;

// ---- Random numbers. Always the same: no expression takes two of them, as compilers differ in the order ----

struct Random {
    uint32_t x;
    explicit Random(uint32_t seed) : x(seed * 2654435761u + 1) {
        if (!x) x = 1;
    }
    uint32_t next() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x * 2654435769u;
    }
    uint32_t below(uint32_t n) { return (next() >> 8) % n; }
    bool chance(uint32_t n) { return below(n) == 0; }
    // A value for an operand: often one at a limit
    uint32_t value() {
        static const uint32_t limits[] = {0,      1,      2,          0x7f,       0x80,       0xff,       0x7fff,
                                          0x8000, 0xffff, 0x7fffffff, 0x80000000, 0x80000001, 0xffff8000, 0xffffff80,
                                          0xfffffffe, 0xffffffff};
        const uint32_t kind = below(8);
        if (kind < 3) return limits[below(16)];
        const uint32_t v = next();
        return kind == 3 ? v >> below(32) : v;
    }
};

// ---- Memory ----

// 4 GB. A byte that was not written has a value computed from its address
class Space {
public:
    uint32_t seed = 0;
    int count = 0;
    uint32_t addr[1024]; // the bytes written, in the order of the first write
    void clear(uint32_t s) {
        seed = s;
        count = 0;
    }
    uint8_t get(uint32_t a) const {
        for (int i = 0; i < count; i++)
            if (addr[i] == a) return data[i];
        uint32_t h = (a ^ seed) * 2654435761u;
        h = (h ^ (h >> 15)) * 2246822519u;
        return (uint8_t)(h >> 13);
    }
    void put(uint32_t a, uint8_t v) {
        int i = 0;
        while (i < count && addr[i] != a) i++;
        if (i == count) {
            if (count == 1024) return;
            addr[count++] = a;
        }
        data[i] = v;
    }
    uint32_t read(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | get(a + (uint32_t)i);
        return v;
    }
    void write(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) put(a + (uint32_t)i, (uint8_t)(v >> (8 * (size - 1 - i))));
    }

private:
    uint8_t data[1024];
};

const uint32_t CODE = 0x00410000, HANDLERS = 0x00420000, VECTORS = 0x00430000;
inline uint32_t handler(int vector) { return HANDLERS + (uint32_t)vector * 16; }
// Writes must stay out of here
inline bool reserved(uint32_t a) { return a >= CODE - 0x100 && a < VECTORS + 0x500; }

// A byte that an instruction reads or writes, with the function code: 1 data and 2 program in user mode, 5 and 6 in
// supervisor mode, any with MOVES. optional: the model's, if the instruction may leave the access out
struct Touch {
    uint32_t addr;
    bool write;
    int fc;
    bool optional;
    bool operator<(const Touch& o) const {
        if (write != o.write) return o.write;
        if (addr != o.addr) return addr < o.addr;
        return fc != o.fc ? fc < o.fc : optional < o.optional;
    }
};

class Bus : public m68k::Bus {
public:
    Space m;
    Touch log[1024];
    int count = 0;
    m68k::Cpu* cpu = nullptr;
    bool wrongPort = false;
    // Calls in CPU space, and what they answer: a value, false, or busError()
    enum Answer { VALUE, REFUSE, BUS_ERROR };
    struct Call {
        uint32_t addr;
        int size;
        bool write;
        uint32_t value;
        uint32_t watched; // bit i: the byte at watch + i was read before this call, and after `watchFrom` calls
    };
    Call calls[8] = {};
    int callCount = 0;
    Answer answer = REFUSE;
    uint32_t answerValue = 0;
    // The registers of the access level hardware (UM figure 9-13), if it is there: bytes on D31-D24, at any size of the
    // access. The call at failAt fails as `answer` says
    bool accessLevels = false;
    uint8_t currentLevel = 0, accessStatus = 0;
    uint32_t failAt = 0;
    uint32_t watch = 0;
    int watchFc = 0, watchFrom = 0;
    uint32_t watched = 0;
    bool wrongSize = false; // a size that is not 1, 2 or 4 in CPU space

    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    int portWidth(uint32_t a, int fc) override {
        portFc = fc;
        return 8 << ((a >> 16) * 2654435761u >> 20) % 3;
    }
    bool cpuSpaceRead(uint32_t a, int size, uint32_t& value) override {
        value = answerValue;
        if (accessLevels && (a == 0x10000 || a == 0x10004) && size >= 1 && size <= 4)
            value = (uint32_t)(a == 0x10000 ? currentLevel : accessStatus) << (8 * (size - 1));
        return call(a, size, false, 0);
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t value) override { return call(a, size, true, value); }

private:
    int portFc = 0;
    bool call(uint32_t a, int size, bool write, uint32_t value) {
        if (callCount < 8) calls[callCount++] = Call{a, size, write, value, watched};
        if (size != 1 && size != 2 && size != 4) wrongSize = true;
        if (accessLevels && a != failAt) return true;
        if (answer == BUS_ERROR) cpu->busError(a, write, 7);
        return answer == VALUE;
    }
    void note(uint32_t a, int size, bool write, int fc) {
        for (int i = 0; i < size && count < 1024; i++) {
            const Touch t = {a + (uint32_t)i, write, fc, false};
            log[count++] = t;
            if (!write && t.addr - watch < 32 && fc == watchFc && callCount >= watchFrom)
                watched |= 1u << (t.addr - watch);
        }
        if (fc != portFc) wrongPort = true; // the port was asked for with another function code
    }
    uint32_t in(uint32_t a, int size, int fc) {
        note(a, size, false, fc);
        return m.read(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        note(a, size, true, fc);
        m.write(a, size, v);
    }
};

// ---- The model ----

inline uint32_t mask(int size) { return size == 1 ? 0xff : size == 2 ? 0xffff : 0xffffffff; }
inline uint32_t sign(int size) { return size == 1 ? 0x80 : size == 2 ? 0x8000 : 0x80000000; }
inline uint32_t extend(uint32_t v, int size) { return ((v & mask(size)) ^ sign(size)) - sign(size); }

enum { C = 1, V = 2, Z = 4, N = 8, X = 16 };

struct Operand {
    enum Kind { DATA_REGISTER, ADDRESS_REGISTER, MEMORY, IMMEDIATE } kind;
    int reg;
    uint32_t addr; // MEMORY, or the value of IMMEDIATE
    int space;     // 1 data, 2 program
};

struct Model {
    uint32_t d[8], a[8]; // a[7] is the active stack pointer
    uint32_t otherSp;    // USP in supervisor mode, ISP in user mode
    uint32_t pc;
    uint16_t sr;
    Space m;
    Touch touched[1024];
    int count;
    uint32_t start;     // address of the instruction
    uint16_t undefined; // flags that the PRM calls undefined
    uint32_t stackedSr; // address of the SR in the frame, if there is one
    bool trapped;
    uint32_t anyValue[16]; // bytes whose value after the instruction the manuals leave open
    int anyCount;

    bool super() const { return sr & 0x2000; }

    int fc(int space) const { return space + (super() ? 4 : 0); }
    void touch(uint32_t addr, int size, bool write, int fc) {
        for (int i = 0; i < size; i++) {
            const Touch t = {addr + (uint32_t)i, write, fc, false};
            if (count < 1024) touched[count++] = t;
        }
    }
    uint32_t read(uint32_t addr, int size, int space = 1) {
        touch(addr, size, false, fc(space));
        return m.read(addr, size);
    }
    void write(uint32_t addr, int size, uint32_t v) {
        touch(addr, size, true, fc(1));
        m.write(addr, size, v);
    }
    // Reads and writes that the instruction may do or leave out
    void mayRead(uint32_t addr, int size, int space = 1) {
        touch(addr, size, false, fc(space));
        for (int i = 1; i <= size && i <= count; i++) touched[count - i].optional = true;
    }
    void writeAny(uint32_t addr, int size) {
        write(addr, size, 0);
        for (int i = 1; i <= size && i <= count; i++) touched[count - i].optional = true;
        for (int i = 0; i < size && anyCount < 16; i++) anyValue[anyCount++] = addr + (uint32_t)i;
    }
    // The next words of the instruction
    uint16_t word() {
        pc += 2;
        return (uint16_t)m.read(pc - 2, 2);
    }
    uint32_t longWord() {
        const uint32_t high = word();
        return high << 16 | word();
    }
    uint32_t displacement(int words) { return words == 0 ? 0 : words == 1 ? extend(word(), 2) : longWord(); }

    // Modes 6 and 7/3 (PRM 2.1, table 2-2). `base` is An or the address of the extension word
    uint32_t indexed(uint32_t base, int space) {
        const uint16_t e = word();
        const int r = e >> 12 & 7;
        uint32_t index = e & 0x8000 ? a[r] : d[r];
        if (!(e & 0x0800)) index = extend(index, 2);
        index <<= e >> 9 & 3;
        if (!(e & 0x0100)) return base + index + extend(e, 1);
        if (e & 0x0080) base = 0;
        if (e & 0x0040) index = 0;
        const uint32_t bd = displacement((e >> 4 & 3) - 1);
        const int select = e & 7;
        if (!select) return base + bd + index;
        const uint32_t od = displacement((select & 3) - 1);
        // The PRM calls the whole mode a program reference with the PC as base (2-21 ff.). It does not name the pointer
        // by itself: that it is read from program space too is a decision of yac68k (issue #35)
        if (select & 4) return read(base + bd, 4, space) + index + od;
        return read(base + bd + index, 4, space) + od;
    }
    Operand ea(int field, int size) {
        const int mode = field >> 3 & 7, r = field & 7;
        const uint32_t step = size == 1 && r == 7 ? 2 : (uint32_t)size;
        Operand o = {Operand::MEMORY, r, 0, 1};
        switch (mode) {
        case 0: o.kind = Operand::DATA_REGISTER; return o;
        case 1: o.kind = Operand::ADDRESS_REGISTER; return o;
        case 2: o.addr = a[r]; return o;
        case 3:
            o.addr = a[r];
            a[r] += step;
            return o;
        case 4:
            a[r] -= step;
            o.addr = a[r];
            return o;
        case 5: o.addr = a[r] + extend(word(), 2); return o;
        case 6: o.addr = indexed(a[r], 1); return o;
        }
        const uint32_t base = pc; // the address of the extension word
        switch (r) {
        case 0: o.addr = extend(word(), 2); return o;
        case 1: o.addr = longWord(); return o;
        case 2:
            o.space = 2;
            o.addr = base + extend(word(), 2);
            return o;
        case 3:
            o.space = 2;
            o.addr = indexed(base, 2);
            return o;
        }
        o.kind = Operand::IMMEDIATE;
        o.addr = size == 4 ? longWord() : word() & mask(size);
        return o;
    }
    uint32_t get(const Operand& o, int size) {
        switch (o.kind) {
        case Operand::DATA_REGISTER: return d[o.reg] & mask(size);
        case Operand::ADDRESS_REGISTER: return a[o.reg] & mask(size);
        case Operand::IMMEDIATE: return o.addr;
        default: return read(o.addr, size, o.space);
        }
    }
    void put(const Operand& o, int size, uint32_t v) {
        if (o.kind == Operand::DATA_REGISTER) setD(o.reg, size, v);
        else if (o.kind == Operand::ADDRESS_REGISTER) a[o.reg] = extend(v, size);
        else write(o.addr, size, v);
    }
    void setD(int r, int size, uint32_t v) { d[r] = (d[r] & ~mask(size)) | (v & mask(size)); }

    void setFlags(int which, int value) { sr = (uint16_t)((sr & ~which) | (value & which)); }
    // N and Z from a value, V and C clear
    void nz(uint32_t v, int size) { setFlags(N | Z | V | C, (v & sign(size) ? N : 0) | (v & mask(size) ? 0 : Z)); }
    void compare(uint32_t dst, uint32_t src, int size) {
        dst &= mask(size);
        src &= mask(size);
        const uint32_t r = (dst - src) & mask(size);
        nz(r, size);
        setFlags(V | C, ((dst ^ src) & (dst ^ r) & sign(size) ? V : 0) | (src > dst ? C : 0));
    }
    bool condition(int cc) const {
        const bool n = sr & N, z = sr & Z, v = sr & V, c = sr & C;
        const bool half[] = {true, !c && !z, !c, !z, !v, !n, n == v, n == v && !z};
        return half[cc >> 1] != ((cc & 1) != 0);
    }

    // UM table 6-5: format 2 has the PC of the next instruction and the address of this one; format 0 has only the
    // PC, that of this instruction for an illegal one
    void exception(int vector, int format) {
        const uint16_t old = sr;
        const uint32_t stacked = format == 2 ? pc : start;
        if (!FORMAT_2) format = 0;
        if (!super()) std::swap(a[7], otherSp);
        sr = (uint16_t)((sr & 0x3fff) | 0x2000);
        if (format == 2) {
            a[7] -= 4;
            write(a[7], 4, start);
        }
        a[7] -= 8;
        write(a[7], 2, old);
        write(a[7] + 2, 4, stacked);
        write(a[7] + 6, 2, (uint32_t)(format << 12 | vector * 4));
        stackedSr = a[7];
        pc = read(VECTORS + (uint32_t)vector * 4, 4);
        trapped = true;
    }
};

// ---- Instruction words ----

struct Code {
    uint16_t w[16];
    int n = 0;
    Code& add(uint32_t word) {
        w[n++] = (uint16_t)word;
        return *this;
    }
    Code& addLong(uint32_t v) { return add(v >> 16).add(v & 0xffff); }
};

// Is the full extension word one that the PRM defines? Not: a reserved size of the base displacement, bit 3, a
// reserved I/IS, and all four elements left out (PRM 2.5: "at least one element must be active")
inline bool definedExtension(uint32_t e) {
    if (!(e & 0x0100)) return true;
    const uint32_t is = e & 0x0040, select = e & 7, bd = e >> 4 & 3;
    if (!bd || (e & 8) || select == 4 || (is && select > 4)) return false;
    return !((e & 0x80) && is && bd == 1 && (select & 3) < 2);
}

// Does it have a reserved value? A decision of yac68k (issue #35): then the instruction is an illegal one. All four
// elements left out is neither defined nor in that list
inline bool reservedExtension(uint32_t e) {
    if (!(e & 0x0100)) return false;
    return !(e & 0x30) || (e & 8) || (e & 7) == 4 || ((e & 0x40) && (e & 7) > 4);
}

inline void extensionWords(Code& c, Random& rnd, uint32_t e) {
    c.add(e);
    if (!(e & 0x0100)) return;
    const int sizes[] = {(int)(e >> 4 & 3) - 1, (e & 7) ? (int)(e & 3) - 1 : 0};
    for (int words : sizes) {
        if (words == 1) c.add(rnd.next());
        if (words == 2) c.addLong(rnd.next());
    }
}

// The modes: 0 Dn, 1 An, 2 (An), 3 (An)+, 4 -(An), 5 (d16,An), 6 indexed (brief and full), 7 (xxx).W, 8 (xxx).L,
// 9 (d16,PC), 10 indexed PC, 11 #
enum { MODES = 12 };
const unsigned DATA_MODES = 0xffd, CONTROL = 0x7e4, CONTROL_ALTERABLE = 0x1e4, MEMORY_ALTERABLE = 0x1fc, ALL = 0xfff;

// Adds the extension words of a random mode among `modes`, and returns the 6-bit field. The register is
// any, or with `first` one of the four from there
inline int randomEa(Code& c, Random& rnd, unsigned modes, int size, int first = -1) {
    int mode;
    do mode = (int)rnd.below(MODES);
    while (!(modes >> mode & 1));
    const int any = (int)rnd.below(8), r = mode >= 7 ? mode - 7 : first < 0 ? any : first + any % 4;
    if (mode == 5 || mode == 7 || mode == 9) c.add(rnd.next());
    if (mode == 8) c.addLong(rnd.next());
    if (mode == 6 || mode == 10) {
        uint32_t e;
        do {
            e = rnd.next() & 0xffff;
            if (!rnd.chance(4)) e |= 0x0100;
        } while (!definedExtension(e));
        extensionWords(c, rnd, e);
    }
    if (mode == 11) {
        if (size == 4) c.addLong(rnd.value());
        else c.add(rnd.value() & mask(size));
    }
    return mode < 7 ? mode << 3 | r : 7 << 3 | r;
}

// ---- Comparing the core with the model ----

class Tester {
public:
    Tester() : cpu_(&bus_), rnd(1) { bus_.cpu = &cpu_; }

    Random& random() { return rnd; }
    Bus& bus() { return bus_; }
    Cpu& cpu() { return cpu_; }
    // Counts as one failure if `ok` is false
    void expect(bool ok, const char* name, const char* what) { check(name, what, ok, true); }
    int failures = 0, runs = 0, skipped = 0;
    Model m; // the state before the instruction; tests may change it between prepare() and run()

    void prepare(const Code& c, uint32_t seed) {
        rnd = Random(seed);
        rnd.next();
        m.m.clear(rnd.next());
        for (int i = 0; i < 8; i++) {
            m.d[i] = rnd.value();
            m.a[i] = rnd.chance(4) ? rnd.value() : rnd.next();
        }
        m.otherSp = rnd.next();
        m.sr = rnd.chance(2) ? 0x2000 : 0;
        m.sr = (uint16_t)(m.sr | rnd.below(8) << 8);
        m.sr = (uint16_t)(m.sr | rnd.below(32));
        m.pc = m.start = CODE;
        for (int i = 0; i < c.n; i++) m.m.write(CODE + 2 * (uint32_t)i, 2, c.w[i]);
        for (int v = 2; v < 12; v++) m.m.write(VECTORS + 4 * (uint32_t)v, 4, handler(v));
        m.m.write(VECTORS + 4 * 14, 4, handler(14)); // format error
        m.m.write(VECTORS + 4 * 35, 4, handler(35)); // TRAP #3
    }

    // Runs the instruction on the core, and `instruction(m)` on the model with the PC after the first word
    // Returns false if the case is left out: it would write to the code, or continue at an odd address
    template <class F> bool run(const char* name, F instruction) {
        m.count = 0;
        m.undefined = 0;
        m.trapped = false;
        m.anyCount = 0;
        m.stackedSr = 0;
        const Model before = m;
        m.pc += 2;
        instruction(m);
        for (int i = 0; i < m.count; i++) {
            if (m.touched[i].write && reserved(m.touched[i].addr)) {
                skipped++;
                return false;
            }
        }
        if (m.pc & 1) { // an address error, not tested here
            skipped++;
            return false;
        }
        runs++;

        load(before);
        m68k::Registers r;
        cpu_.step();
        cpu_.getRegisters(r);

        const int failed = failures;
        const uint32_t sp = r.sr & 0x2000 ? isp(r) : r.usp, other = r.sr & 0x2000 ? r.usp : isp(r);
        char what[8];
        for (int i = 0; i < 8; i++) {
            snprintf(what, sizeof what, "D%d", i);
            check(name, what, r.d[i], m.d[i]);
            snprintf(what, sizeof what, "A%d", i);
            check(name, what, i < 7 ? r.a[i] : sp, m.a[i]);
        }
        check(name, "the other stack pointer", other, m.otherSp);
        check(name, "PC", r.pc, m.pc);
        check(name, "SR", r.sr & ~m.undefined, m.sr & ~m.undefined);
        checkMemory(name);
        checkAccesses(name, before);
        if (failures > failed && failed < 40) {
            printf("    code:");
            for (int i = 0; i < 12; i++) printf(" %04x", (unsigned)before.m.read(CODE + 2 * (uint32_t)i, 2));
            printf(", SR %04x\n", before.sr);
        }
        return true;
    }

    // Runs the instruction on the core only. For exceptions whose frame the core doesn't have yet: the vector, and that
    // the handler runs in supervisor mode without trace
    void runToVector(const char* name, int vector) {
        load(m);
        runs++;
        cpu_.step();
        m68k::Registers r;
        cpu_.getRegisters(r);
        check(name, "PC", r.pc, handler(vector));
        check(name, "SR", r.sr & 0xf000, 0x2000);
    }

    int finish(const char* test) {
        // The addresses are random, so a few percent may hit the code or be odd
        if (skipped > runs / 10) {
            printf("  too many cases left out\n");
            failures++;
        }
        printf("%s: %s (%d cases, %d left out, %d failures)\n", failures ? "FAIL" : "PASS", test, runs, skipped,
               failures);
        return failures ? 1 : 0;
    }

private:
    Bus bus_;
    Cpu cpu_;
    Random rnd;

    void load(const Model& before) {
        bus_.m = before.m;
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        memcpy(r.d, before.d, sizeof r.d);
        memcpy(r.a, before.a, sizeof r.a);
        r.usp = before.super() ? before.otherSp : before.a[7];
        isp(r) = before.super() ? before.a[7] : before.otherSp;
        r.sr = before.sr;
        r.pc = before.pc;
        r.prefetch[0] = (uint16_t)bus_.m.read(CODE, 2);
        r.prefetch[1] = (uint16_t)bus_.m.read(CODE + 2, 2);
        cpu_.setIPL(0);
        cpu_.setRegisters(r);
        cpu_.setVbr(VECTORS);
        bus_.count = 0;
        bus_.wrongPort = false;
        bus_.callCount = 0;
        bus_.watched = 0;
        bus_.wrongSize = false;
    }
    void check(const char* name, const char* what, unsigned long got, unsigned long want) {
        if (got == want) return;
        if (++failures <= 40) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    }
    void checkMemory(const char* name) {
        const Space* const both[] = {&bus_.m, &m.m};
        for (const Space* s : both) {
            for (int i = 0; i < s->count; i++) {
                const uint32_t a = s->addr[i];
                if (std::find(m.anyValue, m.anyValue + m.anyCount, a) != m.anyValue + m.anyCount) continue;
                // The low byte of the stacked SR has the flags
                const unsigned ignore = m.trapped && a == m.stackedSr + 1 ? m.undefined : 0;
                if ((bus_.m.get(a) & ~ignore) == (m.m.get(a) & ~ignore)) continue;
                char what[32];
                snprintf(what, sizeof what, "memory at %08lx", (unsigned long)a);
                check(name, what, bus_.m.get(a) & ~ignore, m.m.get(a) & ~ignore);
                return;
            }
        }
    }
    // The bytes read and written are those of the model, each once, with the function code of the mode. The program
    // reads at the old and at the new PC are left out, as they can be fetches of instruction words: how far the core
    // reads ahead is not compared. That includes an operand there, whose value is still checked by its effect
    void checkAccesses(const char* name, const Model& before) {
        const auto fetch = [&](const Touch& t, bool& wrongMode) {
            if (t.write || (t.fc & 3) != 2) return false;
            const bool atOld = t.addr - (before.pc & ~3u) < 64, atNew = t.addr - (m.pc & ~3u) < 16;
            if ((atOld && t.fc == before.fc(2)) || (atNew && t.fc == m.fc(2))) return true;
            wrongMode = wrongMode || atOld || atNew;
            return atOld || atNew;
        };
        Touch* const got = bus_.log;
        int n = 0, wanted = 0;
        bool wrongMode = false, ignored = false;
        for (int i = 0; i < bus_.count; i++)
            if (!fetch(got[i], wrongMode)) got[n++] = got[i];
        for (int i = 0; i < m.count; i++)
            if (!fetch(m.touched[i], ignored)) m.touched[wanted++] = m.touched[i];
        m.count = wanted;
        std::sort(got, got + n);
        std::sort(m.touched, m.touched + m.count);
        check(name, "function code of a fetch in the other mode", wrongMode, 0);
        check(name, "function code of portWidth()", bus_.wrongPort, 0);
        check(name, "size in CPU space", bus_.wrongSize, 0);
        int i = 0, k = 0;
        while (i < n || k < m.count) {
            if (i < n && k < m.count && got[i].addr == m.touched[k].addr && got[i].write == m.touched[k].write) {
                if (got[i].fc != m.touched[k].fc) {
                    if (m.touched[k].optional) {
                        k++;
                        continue;
                    }
                    check(name, "function code", (unsigned long)got[i].fc, (unsigned long)m.touched[k].fc);
                    return;
                }
                i++, k++;
            } else if (k < m.count && m.touched[k].optional && (i == n || m.touched[k] < got[i])) {
                k++;
            } else {
                const bool extra = k == m.count || (i < n && got[i] < m.touched[k]);
                const Touch& t = extra ? got[i] : m.touched[k];
                if (++failures <= 40)
                    printf("  %s: byte at %08lx is %s %s\n", name, (unsigned long)t.addr, extra ? "also" : "not",
                           t.write ? "written" : "read");
                return;
            }
        }
    }
};

} // namespace m68020
