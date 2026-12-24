// The extension block of the MC68020 (M10.2b): bus classes (port width and wait states per 64 KB page), fast pages
// above 16 MB, and the detail blocks that they take.
//
// Sources: the interface on yac68k issue #34 ("M10.2b: extension block, bus classes, fast pages above 16 MB") and the
// public comments of include/yac68k/m68k.h and README ("MC68020"). Not taken from the core. Wait states are whole
// clocks (UM 5-24). The splitting of operands into bus cycles is that of M10.2a (UM Table 5-6, tests/m68020/
// bus_test.cpp on its own branch).
//
// The tests see the block only from outside: what the Bus gets, the cycles, and the results of the functions. That a
// detail block was or was not taken is seen from whether the next one is still free.
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK(cond, ...)                                                                                              \
    do {                                                                                                              \
        if (!(cond)) {                                                                                                \
            printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                               \
            printf(__VA_ARGS__);                                                                                      \
            printf("\n");                                                                                             \
            failures++;                                                                                               \
        }                                                                                                             \
    } while (0)

// ---- The Bus ----
// Memory of 256 KB, mirrored over the whole space. Bus::portWidth() answers by address bits 19-16: 32 bits, except
// $2xxxx: 16 and $3xxxx: 8 (as in bus_test.cpp).
const uint32_t CODE = 0x1000, CODE_END = 0x1100, HANDLER = 0x2000;

uint8_t pattern(uint32_t a) { return (uint8_t)(a * 7 + 0x35 + (a >> 8)); }

struct Call {
    char kind; // P portWidth, r read, w write, T tasRead, U tasWrite, I interruptAck
    int size;
    uint32_t addr;
    int fc;
};

class TestBus : public m68k::Bus {
public:
    uint8_t mem[0x40000];
    Call log[512];
    int n = 0;
    m68k::Cpu* cpu = nullptr;
    int addInRead = 0; // cycles that each read16 adds with addCycles()

    TestBus() { clear(); }
    void clear() {
        for (uint32_t a = 0; a < sizeof mem; a++) mem[a] = pattern(a);
        n = 0;
        addInRead = 0;
    }
    uint8_t& at(uint32_t a) { return mem[a % sizeof mem]; }
    void put16(uint32_t a, uint16_t v) {
        at(a) = (uint8_t)(v >> 8);
        at(a + 1) = (uint8_t)v;
    }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void add(char kind, int size, uint32_t addr, int fc) {
        if (n < 512) log[n++] = Call{kind, size, addr, fc};
    }
    uint8_t read8(uint32_t a, int fc) override {
        add('r', 1, a, fc);
        return at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        add('r', 2, a, fc);
        if (addInRead && cpu) cpu->addCycles(addInRead);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        add('r', 4, a, fc);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        add('w', 1, a, fc);
        at(a) = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        add('w', 2, a, fc);
        put16(a, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        add('w', 4, a, fc);
        put16(a, (uint16_t)(v >> 16));
        put16(a + 2, (uint16_t)v);
    }
    uint8_t tasRead(uint32_t a, int fc) override {
        add('T', 1, a, fc);
        return at(a);
    }
    void tasWrite(uint32_t a, uint8_t v, int fc) override {
        add('U', 1, a, fc);
        at(a) = v;
    }
    int interruptAck(int level) override {
        add('I', 0, (uint32_t)level, 7);
        return -1;
    }
    int portWidth(uint32_t a, int fc) override {
        add('P', 0, a, fc);
        const int region = (int)((a >> 16) & 15);
        return region == 2 ? 16 : region == 3 ? 8 : 32;
    }
};

// ---- Extension blocks ----

// Memory for an extension block with up to 8 detail blocks, aligned for a pointer
struct ExtMemory {
    alignas(void*) unsigned char bytes[m68k::Cpu::extensionSize(8) + 16];
};

// ---- Running one instruction ----

const uint16_t MOVE_L_READ = 0x2210;  // MOVE.L (A0),D1
const uint16_t MOVE_L_WRITE = 0x2081; // MOVE.L D1,(A0)
const uint16_t MOVE_W_READ = 0x3210;  // MOVE.W (A0),D1
const uint16_t MOVE_B_READ = 0x1210;  // MOVE.B (A0),D1
const uint16_t TAS_A0 = 0x4ad0;       // TAS (A0)
const uint32_t D1 = 0x8899aabb;

void setup(TestBus& bus, uint16_t op) {
    bus.clear();
    for (uint32_t i = 0; i < 0x400; i++) bus.at(i) = 0;
    bus.at(2) = 0x80; // SSP $8000
    bus.at(6) = 0x10; // PC $1000
    for (int v = 24; v < 32; v++) bus.put16((uint32_t)v * 4 + 2, (uint16_t)HANDLER); // spurious and autovectors
    for (uint32_t a = CODE; a < CODE_END; a += 2) bus.put16(a, 0x4e71);             // NOP
    bus.put16(CODE, op);
    for (uint32_t a = HANDLER; a < HANDLER + 0x40; a += 2) bus.put16(a, 0x4e71);
}

struct Result {
    int cycles;
    uint32_t d1;
    Call calls[512]; // outside the code: the data accesses
    int n;
    uint16_t sr; // the SR the instruction ran with
};

// Reset, set A0, D1 and SR, run one instruction
void runOne(m68k::Cpu& cpu, TestBus& bus, uint32_t a0, uint16_t sr, Result& res) {
    cpu.reset();
    m68k::Registers r;
    cpu.getRegisters(r);
    r.a[0] = a0;
    r.d[1] = D1;
    r.sr = sr;
    r.usp = 0x7000;
    cpu.setRegisters(r);
    bus.n = 0;
    res.sr = sr;
    res.cycles = cpu.step();
    cpu.getRegisters(r);
    res.d1 = r.d[1];
    res.n = 0;
    for (int i = 0; i < bus.n; i++)
        if (bus.log[i].addr < CODE || bus.log[i].addr >= CODE_END) res.calls[res.n++] = bus.log[i];
}

// Appends to out (of `size` bytes, holding k characters) without running past its end
void append(char* out, size_t size, size_t& k, const char* text) {
    while (*text && k + 1 < size) out[k++] = *text++;
    out[k] = 0;
}

// The calls as text: P<addr> portWidth, r<size>@<addr>, w<size>@<addr>, T / U tas, I interrupt acknowledge
void callsText(const Result& res, char* out, size_t size) {
    size_t k = 0;
    out[0] = 0;
    for (int i = 0; i < res.n; i++) {
        const Call& c = res.calls[i];
        char one[48];
        if (c.kind == 'P')
            snprintf(one, sizeof one, "%sP%lx", k ? " " : "", (unsigned long)c.addr);
        else
            snprintf(one, sizeof one, "%s%c%d@%lx", k ? " " : "", c.kind, c.size, (unsigned long)c.addr);
        append(out, size, k, one);
    }
}

// The calls, and their function code: every operand access and portWidth() has the data FC of the mode, 5 in
// supervisor mode, 1 in user mode (UM 5.1.1)
void expectCalls(const char* name, const Result& res, const char* want) {
    char got[2048];
    callsText(res, got, sizeof got);
    if (strcmp(got, want) != 0) {
        printf("FAIL %s: bus calls\n  want: %s\n  got:  %s\n", name, want, got);
        failures++;
    }
    const int fc = (res.sr & 0x2000) ? 5 : 1;
    for (int i = 0; i < res.n; i++) {
        if (res.calls[i].fc == fc) continue;
        printf("FAIL %s: call %d (%c at $%lx) with FC %d, want %d\n", name, i, res.calls[i].kind,
               (unsigned long)res.calls[i].addr, res.calls[i].fc, fc);
        failures++;
    }
}

bool make020(m68k::Cpu& cpu) {
    if (cpu.setModel(m68k::Model::M68020)) return true;
    printf("FAIL: no MC68020 in this build\n");
    failures++;
    return false;
}

// A 68020 with an extension block of n detail blocks; records a failure if either is refused
bool make020(m68k::Cpu& cpu, unsigned char* mem, int n) {
    if (!make020(cpu)) return false;
    if (cpu.setExtension(mem, m68k::Cpu::extensionSize(n))) return true;
    printf("FAIL: setExtension(extensionSize(%d)) refused\n", n);
    failures++;
    return false;
}

m68k::BusClass busClass(int width, int r8 = 0, int r16 = 0, int r32 = 0, int w8 = 0, int w16 = 0, int w32 = 0) {
    m68k::BusClass c;
    c.portWidth = (uint8_t)width;
    c.waits.read8 = (uint8_t)r8;
    c.waits.read16 = (uint8_t)r16;
    c.waits.read32 = (uint8_t)r32;
    c.waits.write8 = (uint8_t)w8;
    c.waits.write16 = (uint8_t)w16;
    c.waits.write32 = (uint8_t)w32;
    return c;
}

// Whether an access at addr asks Bus::portWidth() (its page is in a class with width 0, and not a fast page)
bool asksPortWidth(m68k::Cpu& cpu, TestBus& bus, uint32_t addr) {
    static Result res;
    setup(bus, MOVE_B_READ);
    runOne(cpu, bus, addr, 0x2700, res);
    bool found = false;
    for (int i = 0; i < res.n; i++) {
        if (res.calls[i].kind != 'P' || res.calls[i].addr != addr) continue;
        CHECK(res.calls[i].fc == 5, "portWidth($%lx) with FC %d, want 5", (unsigned long)addr, res.calls[i].fc);
        found = true;
    }
    return found;
}

// Whether an access at addr goes to the Bus at all (not a fast page)
bool onBus(m68k::Cpu& cpu, TestBus& bus, uint32_t addr, uint16_t sr = 0x2700) {
    static Result res;
    setup(bus, MOVE_B_READ);
    runOne(cpu, bus, addr, sr, res);
    const int fc = (sr & 0x2000) ? 5 : 1;
    bool found = false;
    for (int i = 0; i < res.n; i++) {
        if (res.calls[i].kind != 'r' || res.calls[i].addr != addr) continue;
        CHECK(res.calls[i].fc == fc, "read at $%lx with FC %d, want %d", (unsigned long)addr, res.calls[i].fc, fc);
        found = true;
    }
    return found;
}

// ---- extensionSize(), setExtension() ----

void testSizes() {
    const size_t s0 = m68k::Cpu::extensionSize(0), s1 = m68k::Cpu::extensionSize(1);
    CHECK(s0 > 0 && m68k::Cpu::extensionSize() == s0, "extensionSize(0) %zu", s0);
    // 512 class bytes (a class per page of the first 16 MB, a class per 16 MB area) and 16 classes at least: port
    // width, six wait states, and one byte for cacheInhibit and termination
    CHECK(s0 >= 512 + 16 * 8, "extensionSize(0) %zu is too small", s0);
    // A detail block: a class byte and four fast page pointers per page of its area
    CHECK(s1 - s0 >= 256 + 4 * 256 * sizeof(void*), "a detail block takes %zu bytes", s1 - s0);
    const size_t block = 256 + 4 * 256 * sizeof(void*);
    CHECK(m68k::Cpu::extensionSize(127) >= s0 + 127 * block &&
              m68k::Cpu::extensionSize(127) > m68k::Cpu::extensionSize(126),
          "extensionSize(127) %zu", m68k::Cpu::extensionSize(127));
    CHECK(m68k::Cpu::extensionSize(-1) == 0 && m68k::Cpu::extensionSize(128) == 0, "extensionSize() outside 0..127");
    static_assert(m68k::Cpu::extensionSize(1) > 0, "extensionSize() is constexpr");
}

void testSetExtension() {
    static TestBus bus;
    static ExtMemory mem;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu)) return;
    const size_t s0 = m68k::Cpu::extensionSize(0);

    // No block: the other functions return false; setFastPage32() below page 256 works as setFastPage()
    CHECK(!cpu.setBusClass(1, busClass(16)), "setBusClass() without a block");
    CHECK(!cpu.setPageClass(1, 1, 0), "setPageClass() without a block");
    CHECK(!cpu.setFastPage32(true, 0x100, mem.bytes, mem.bytes), "setFastPage32() above 16 MB without a block");
    CHECK(onBus(cpu, bus, 0x01000000), "a failed setFastPage32() mapped the page");
    CHECK(cpu.setFastPage32(true, 1, bus.mem + 0x10000, bus.mem + 0x10000), "setFastPage32(page 1) without a block");
    CHECK(!onBus(cpu, bus, 0x10100), "setFastPage32(page 1) did not map the page");
    cpu.clearFastPages();

    // Bad memory
    CHECK(!cpu.setExtension(mem.bytes + 1, s0), "setExtension() at an odd address");
    CHECK(!cpu.setExtension(mem.bytes, s0 - 1), "setExtension() below extensionSize(0)");
    CHECK(!cpu.setBusClass(1, busClass(16)), "a refused setExtension() set a block");

    // A good block, then a refused one: the first stays
    CHECK(cpu.setExtension(mem.bytes, s0), "setExtension(extensionSize(0))");
    CHECK(cpu.setBusClass(1, busClass(16)) && cpu.setPageClass(1, 1, 1), "setBusClass() / setPageClass()");
    CHECK(!asksPortWidth(cpu, bus, 0x10100), "page 1 in a class of 16 bits asks portWidth()");
    static ExtMemory other;
    CHECK(!cpu.setExtension(other.bytes + 2, s0), "setExtension() at a misaligned address");
    CHECK(!asksPortWidth(cpu, bus, 0x10100), "a refused setExtension() changed the block in use");

    // setExtension() again resets everything: classes, pages, fast pages above 16 MB, detail blocks
    CHECK(cpu.setBusClass(1, busClass(16, 7, 7, 7, 7, 7, 7)), "class 1 with waits");
    CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(1)), "setExtension(extensionSize(1))");
    CHECK(asksPortWidth(cpu, bus, 0x10100), "setExtension() kept the page class");
    // Class 1 is the default again (width 0, no waits): page 7 put into it asks portWidth() and costs what page 6
    // in class 0 costs
    CHECK(cpu.setPageClass(7, 1, 1), "setPageClass() after setExtension()");
    CHECK(asksPortWidth(cpu, bus, 0x70100), "setExtension() kept the width of class 1");
    {
        static Result in0, in1;
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x60100, 0x2700, in0);
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x70100, 0x2700, in1);
        expectCalls("class 1 after setExtension()", in1, "P70100 r4@70100");
        CHECK(in1.cycles == in0.cycles, "setExtension() kept the waits of class 1: %d cycles, %d in class 0",
              in1.cycles, in0.cycles);
    }
    // Page 1 is in class 0 again: giving class 1 a width changes page 7, not page 1
    CHECK(cpu.setBusClass(1, busClass(16)), "setBusClass(1) after setExtension()");
    CHECK(asksPortWidth(cpu, bus, 0x10100), "setExtension() kept page 1 in class 1");
    CHECK(!asksPortWidth(cpu, bus, 0x70100), "page 7 is not in class 1");
    CHECK(cpu.setFastPage32(true, 0x100, bus.mem, bus.mem), "setFastPage32() above 16 MB with a detail block");
    CHECK(!onBus(cpu, bus, 0x01000000), "the fast page at $01000000 is not used");
    CHECK(!cpu.setFastPage32(true, 0x200, bus.mem, bus.mem), "a second detail block from extensionSize(1)");
    CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(1)), "setExtension() again");
    CHECK(onBus(cpu, bus, 0x01000000), "setExtension() kept a fast page above 16 MB");
    CHECK(cpu.setFastPage32(true, 0x200, bus.mem, bus.mem), "setExtension() did not give the detail block back");

    // Removing the block
    CHECK(cpu.setExtension(nullptr, 0), "setExtension(nullptr, 0)");
    CHECK(onBus(cpu, bus, 0x02000000), "a fast page above 16 MB stayed after the block was removed");
    CHECK(!cpu.setBusClass(1, busClass(16)), "setBusClass() after the block was removed");
}

// ---- setBusClass(), setPageClass() ----

void testBusClassArguments() {
    static TestBus bus;
    static ExtMemory mem;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 0)) return;
    CHECK(cpu.setBusClass(1, busClass(8)), "setBusClass(1, 8 bits)");
    CHECK(cpu.setPageClass(1, 1, 1), "setPageClass(1, 1, 1)");
    const int badWidths[] = {1, 4, 7, 9, 15, 24, 31, 33, 64, 255};
    for (int w : badWidths) CHECK(!cpu.setBusClass(1, busClass(w)), "setBusClass() with port width %d", w);
    CHECK(!cpu.setBusClass(-1, busClass(16)) && !cpu.setBusClass(16, busClass(16)), "setBusClass() n outside 0..15");
    // Class 15, the last one, is usable
    CHECK(cpu.setBusClass(15, busClass(16)) && cpu.setPageClass(5, 1, 15), "class 15");
    {
        static Result res15;
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x50100, 0x2700, res15);
        expectCalls("page 5 in class 15", res15, "r2@50100 r2@50102");
    }
    CHECK(!cpu.setPageClass(1, 1, -1) && !cpu.setPageClass(1, 1, 16), "setPageClass() n outside 0..15");
    CHECK(!cpu.setPageClass(0xffff, 2, 0) && !cpu.setPageClass(0x10000, 1, 0), "setPageClass() above page 65535");
    CHECK(!cpu.setPageClass(0xfff0, 0xffffffffu, 0), "setPageClass() with a count that wraps");
    CHECK(!cpu.setFastPage32(true, 0x10000, bus.mem, bus.mem), "setFastPage32(page 65536)");
    // After all these, page 1 is still in class 1 with 8 bits: a long is four byte cycles without portWidth()
    static Result res;
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x10100, 0x2700, res);
    expectCalls("class 1 after refused calls", res, "r1@10100 r1@10101 r1@10102 r1@10103");
    CHECK(cpu.setPageClass(0, 65536, 0) && cpu.setPageClass(0xffff, 1, 0), "setPageClass() of the whole space");
}

// A class with a port width: every cycle uses it, Bus::portWidth() is not asked, also for a fast page. A fast page in
// a class of width 0 is a 32-bit port. The calls and the cycles are those of a Bus that answers that width.
void testClassPortWidth() {
    static TestBus bus;
    static ExtMemory mem;
    static Result res, ref;
    const int widths[] = {8, 16, 32};
    for (int w : widths) {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu)) return;
        // The reference: the same long at 4n+1, on the Bus's own port of that width (region 1: 32, 2: 16, 3: 8)
        const uint32_t refAddr = (w == 32 ? 0x10100u : w == 16 ? 0x20100u : 0x30100u) + 1;
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, refAddr, 0x2700, ref);

        CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(0)) && cpu.setBusClass(5, busClass(w)) &&
                  cpu.setPageClass(4, 1, 5), "class 5 of %d bits on page 4", w);
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x40101, 0x2700, res);
        char name[64];
        snprintf(name, sizeof name, "long at 4n+1 in a class of %d bits", w);
        // The reference's calls without portWidth(), moved to $40101
        char want[256];
        size_t k = 0;
        want[0] = 0;
        for (int i = 0; i < ref.n; i++) {
            if (ref.calls[i].kind == 'P') continue;
            char one[48];
            snprintf(one, sizeof one, "%sr%d@%lx", k ? " " : "", ref.calls[i].size,
                     (unsigned long)(ref.calls[i].addr - refAddr + 0x40101));
            append(want, sizeof want, k, one);
        }
        expectCalls(name, res, want);
        CHECK(res.cycles == ref.cycles, "%s: %d cycles, %d on a %d-bit port of the Bus", name, res.cycles, ref.cycles,
              w);
        CHECK(res.d1 == bus.get(0x40101, 4), "%s: d1 %lx", name, (unsigned long)res.d1);

        // A fast page in that class: no call, the same cycles
        cpu.setFastPage(true, 4, bus.mem + 0x00000, bus.mem + 0x00000);
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x40101, 0x2700, res);
        snprintf(name, sizeof name, "fast page in a class of %d bits", w);
        expectCalls(name, res, "");
        CHECK(res.cycles == ref.cycles, "%s: %d cycles, %d on a %d-bit port", name, res.cycles, ref.cycles, w);
        CHECK(res.d1 == bus.get(0x101, 4), "%s: d1 %lx", name, (unsigned long)res.d1);
        cpu.clearFastPages();
    }

    // Class 0 (the default) changes nothing: Bus::portWidth() is asked, a fast page is 32 bits
    m68k::Cpu cpu(&bus);
    if (!make020(cpu)) return;
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x20101, 0x2700, ref);
    CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(0)), "setExtension()");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x20101, 0x2700, res);
    expectCalls("class 0 asks portWidth()", res, "P20101 r1@20101 P20102 r2@20102 P20104 r1@20104");
    CHECK(res.cycles == ref.cycles, "class 0: %d cycles, %d without a block", res.cycles, ref.cycles);
    cpu.setFastPage(true, 2, bus.mem, bus.mem);
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x20101, 0x2700, res);
    m68k::Cpu plain(&bus);
    if (!make020(plain)) return;
    plain.setFastPage(true, 2, bus.mem, bus.mem);
    setup(bus, MOVE_L_READ);
    runOne(plain, bus, 0x20101, 0x2700, ref);
    expectCalls("fast page in class 0", res, "");
    CHECK(res.cycles == ref.cycles, "fast page in class 0: %d cycles, %d without a block", res.cycles, ref.cycles);
}

// ---- Wait states ----

// Distinct waits per cycle size, so that every sum tells which were added
// Not proportional to each other, and all sums used below differ
const int R8 = 1, R16 = 5, R32 = 25, W8 = 3, W16 = 13, W32 = 57;

struct WaitCase {
    const char* name;
    uint16_t op;
    uint32_t addr; // its page's class has `width` (0: Bus::portWidth(), by region: $2xxxx 16, $3xxxx 8, else 32)
    int width;
    int waits; // the sum of the waits of its bus cycles
};

void testWaitStates() {
    static TestBus bus;
    static ExtMemory mem;
    static Result res, ref;
    const WaitCase cases[] = {
        // long at 4n+1: 32 bits: a 3-byte cycle (read8 + read16, one cycle) and a 1-byte cycle
        {"long read at 4n+1, 32-bit class", MOVE_L_READ, 0x40101, 32, R32 + R8},
        {"long write at 4n+1, 32-bit class", MOVE_L_WRITE, 0x40101, 32, W32 + W8},
        // 16 bits: 1, 2, 1 bytes
        {"long read at 4n+1, 16-bit class", MOVE_L_READ, 0x40101, 16, R8 + R16 + R8},
        {"long write at 4n+1, 16-bit class", MOVE_L_WRITE, 0x40101, 16, W8 + W16 + W8},
        // 8 bits: four 1-byte cycles
        {"long read at 4n+1, 8-bit class", MOVE_L_READ, 0x40101, 8, 4 * R8},
        // aligned: one 4-byte cycle; 16 bits: two 2-byte cycles
        {"aligned long read, 32-bit class", MOVE_L_READ, 0x40100, 32, R32},
        {"aligned long write, 32-bit class", MOVE_L_WRITE, 0x40100, 32, W32},
        {"aligned long write, 16-bit class", MOVE_L_WRITE, 0x40100, 16, 2 * W16},
        // long at 4n+3, 32 bits: 1 byte, then 3 bytes (read16 + read8)
        {"long read at 4n+3, 32-bit class", MOVE_L_READ, 0x40103, 32, R8 + R32},
        // word at 4n+1, 32 bits: one 2-byte cycle of two read8 calls
        {"word read at 4n+1, 32-bit class", MOVE_W_READ, 0x40101, 32, R16},
        {"byte read, 32-bit class", MOVE_B_READ, 0x40102, 32, R8},
        // TAS: a 1-byte read and a 1-byte write
        {"TAS, 32-bit class", TAS_A0, 0x40102, 32, R8 + W8},
        // Width 0: the Bus's width decides the cycles, the waits still apply
        {"long read at 4n+1, class width 0, Bus 32 bits", MOVE_L_READ, 0x40101, 0, R32 + R8},
        {"long write at 4n+1, class width 0, Bus 16 bits", MOVE_L_WRITE, 0x20101, 0, W8 + W16 + W8},
        {"word read at 4n+3, class width 0, Bus 8 bits", MOVE_W_READ, 0x30103, 0, 2 * R8},
    };
    for (const WaitCase& c : cases) {
        for (int fast = 0; fast < 2; fast++) {
            if (fast && c.op == TAS_A0) continue; // TAS never uses the fast pages: below
            m68k::Cpu cpu(&bus);
            if (!make020(cpu, mem.bytes, 0)) return;
            const int page = (int)(c.addr >> 16);
            if (fast && c.width == 0 && page != 4) continue; // a fast page in class 0 is 32 bits: the page 4 case
            if (fast) cpu.setFastPage(true, page, bus.mem, bus.mem);
            CHECK(cpu.setBusClass(3, busClass(c.width)) && cpu.setPageClass((uint32_t)page, 1, 3),
                  "class without waits");
            setup(bus, c.op);
            runOne(cpu, bus, c.addr, 0x2700, ref);
            CHECK(cpu.setBusClass(3, busClass(c.width, R8, R16, R32, W8, W16, W32)), "class with waits");
            setup(bus, c.op);
            runOne(cpu, bus, c.addr, 0x2700, res);
            CHECK(res.cycles - ref.cycles == c.waits, "%s%s: %d wait cycles, want %d", c.name,
                  fast ? ", fast page" : "", res.cycles - ref.cycles, c.waits);
            for (int i = 0; i < res.n; i++)
                CHECK(res.calls[i].fc == 5, "%s: call %d with FC %d", c.name, i, res.calls[i].fc);
            if (fast) {
                // Still read and written directly, with and without waits
                expectCalls(c.name, ref, "");
                expectCalls(c.name, res, "");
            }
        }
    }

    // TAS on a fast page: TAS still calls the Bus, and the waits of its page's class apply
    {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        cpu.setFastPage(true, 4, bus.mem, bus.mem);
        CHECK(cpu.setBusClass(3, busClass(32)) && cpu.setPageClass(4, 1, 3), "class without waits");
        setup(bus, TAS_A0);
        runOne(cpu, bus, 0x40102, 0x2700, ref);
        expectCalls("TAS on a fast page", ref, "T1@40102 U1@40102");
        CHECK(cpu.setBusClass(3, busClass(32, R8, R16, R32, W8, W16, W32)), "class with waits");
        setup(bus, TAS_A0);
        runOne(cpu, bus, 0x40102, 0x2700, res);
        expectCalls("TAS on a fast page, with waits", res, "T1@40102 U1@40102");
        CHECK(res.cycles - ref.cycles == R8 + W8, "TAS on a fast page: %d wait cycles, want %d",
              res.cycles - ref.cycles, R8 + W8);
    }

    // TAS on the 68EC020 with address bits 31-24 set: the 68EC020 has 24 address lines (UM 1-1), so the page is that
    // of A23-A16 and its class's waits apply, as for the same address without the high byte
    for (int high = 0; high < 2; high++) {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        CHECK(cpu.setModel(m68k::Model::M68EC020), "setModel(68EC020)");
        const uint32_t a = high ? 0xff040102 : 0x00040102;
        CHECK(cpu.setBusClass(3, busClass(32)) && cpu.setPageClass(4, 1, 3), "class without waits");
        setup(bus, TAS_A0);
        runOne(cpu, bus, a, 0x2700, ref);
        CHECK(cpu.setBusClass(3, busClass(32, R8, R16, R32, W8, W16, W32)), "class with waits");
        setup(bus, TAS_A0);
        runOne(cpu, bus, a, 0x2700, res);
        CHECK(res.cycles - ref.cycles == R8 + W8, "TAS on the 68EC020 at $%08lx: %d wait cycles, want %d",
              (unsigned long)a, res.cycles - ref.cycles, R8 + W8);
    }

    // A long across two pages of different classes: each cycle takes the waits of its own page
    {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        CHECK(cpu.setBusClass(3, busClass(32)) && cpu.setBusClass(4, busClass(16)) && cpu.setPageClass(4, 1, 3) &&
                  cpu.setPageClass(5, 1, 4), "two classes");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x4fffd, 0x2700, ref);
        expectCalls("long across a 32- and a 16-bit class", ref, "r1@4fffd r2@4fffe r1@50000");
        CHECK(cpu.setBusClass(3, busClass(32, R8, R16, R32)) && cpu.setBusClass(4, busClass(16, W8, W16, W32)),
              "waits");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x4fffd, 0x2700, res);
        // 3 bytes on page 4 (32 bits), 1 byte on page 5 (16 bits; its class's read8 wait is W8 here)
        CHECK(res.cycles - ref.cycles == R32 + W8, "long across two classes: %d wait cycles, want %d",
              res.cycles - ref.cycles, R32 + W8);
        // 1 byte on page 4, then 3 bytes on page 5: with 16 bits there, a 2-byte and a 1-byte cycle. (With 32 bits it
        // would be one 3-byte cycle: the same calls, but other waits and one bus cycle fewer.)
        CHECK(cpu.setBusClass(3, busClass(32)) && cpu.setBusClass(4, busClass(16)), "no waits");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x4ffff, 0x2700, ref);
        expectCalls("long at $4FFFF across a 32- and a 16-bit class", ref, "r1@4ffff r2@50000 r1@50002");
        CHECK(cpu.setBusClass(3, busClass(32, R8, R16, R32)) && cpu.setBusClass(4, busClass(16, W8, W16, W32)),
              "waits");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x4ffff, 0x2700, res);
        CHECK(res.cycles - ref.cycles == R8 + W16 + W8, "long at $4FFFF across two classes: %d wait cycles, want %d",
              res.cycles - ref.cycles, R8 + W16 + W8);
        // The same operand with page 5 on the Bus's own 32-bit port: one bus cycle fewer than with the 16-bit class
        static Result wide;
        CHECK(cpu.setBusClass(3, busClass(32)) && cpu.setBusClass(4, busClass(32)), "page 5 32 bits, no waits");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x4ffff, 0x2700, wide);
        CHECK(ref.cycles - wide.cycles == 3, "long at $4FFFF: %d cycles with 16 bits on page 5, %d with 32", ref.cycles,
              wide.cycles);
    }

    // addCycles() in a callback adds on top of the waits
    {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        CHECK(cpu.setBusClass(3, busClass(16, 0, R16)) && cpu.setPageClass(4, 1, 3), "class");
        bus.cpu = &cpu;
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x40100, 0x2700, ref);
        const int withWaits = ref.cycles;
        setup(bus, MOVE_L_READ);
        bus.addInRead = 5; // per read16; code fetches are read16 too, so compare with the same Bus
        runOne(cpu, bus, 0x40100, 0x2700, res);
        // The code page (page 0, class 0) has no waits. Each read16 adds 5: the data's two and the fetches.
        int reads = 0;
        for (int i = 0; i < bus.n; i++) reads += bus.log[i].kind == 'r' && bus.log[i].size == 2;
        CHECK(res.cycles - withWaits == 5 * reads, "addCycles() with waits: %d more cycles, want %d",
              res.cycles - withWaits, 5 * reads);
        bus.addInRead = 0;
        bus.cpu = nullptr;
    }
}

// No waits for interrupt acknowledge: the whole CPU space ($FFxxxxxx area included) has waits, the interrupt takes no
// more cycles. The vector and the stack are in page 0, class 0.
void testNoWaitsForInterruptAck() {
    static TestBus bus;
    static ExtMemory mem;
    int cycles[2] = {0, 0};
    for (int waits = 0; waits < 2; waits++) {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        const int w = waits ? 9 : 0;
        CHECK(cpu.setBusClass(6, busClass(0, w, w, w, w, w, w)), "class 6");
        // Every page outside page 0 (vectors, code, stack) and the handler
        CHECK(cpu.setPageClass(1, 65535, 6), "setPageClass(1, 65535)");
        setup(bus, 0x4e71);
        cpu.reset();
        m68k::Registers r;
        cpu.getRegisters(r);
        r.sr = 0x2000;
        cpu.setRegisters(r);
        cpu.setIPL(3);
        bus.n = 0;
        cycles[waits] = cpu.step(); // the interrupt (with or without the NOP before it)
        cpu.getRegisters(r);
        bool acked = false;
        for (int i = 0; i < bus.n; i++) acked = acked || bus.log[i].kind == 'I';
        if (!acked) {
            cycles[waits] += cpu.step();
            for (int i = 0; i < bus.n; i++) acked = acked || bus.log[i].kind == 'I';
        }
        CHECK(acked, "the interrupt was not taken");
        cpu.setIPL(0);
    }
    CHECK(cycles[0] == cycles[1], "interrupt acknowledge with waits on all other pages: %d cycles, %d without",
          cycles[1], cycles[0]);
}

// ---- Fast pages above 16 MB, detail blocks ----

void testFastPagesAbove16MB() {
    static TestBus bus;
    static ExtMemory mem;
    static Result res;
    static uint8_t host[0x10000];
    for (uint32_t i = 0; i < sizeof host; i++) host[i] = (uint8_t)(i ^ 0x5a);
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 1)) return;

    // Supervisor only: a user access goes to the Bus
    CHECK(cpu.setFastPage32(true, 0x1234, host, host), "setFastPage32(supervisor, $1234)");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x12340101, 0x2700, res);
    expectCalls("fast page at $12340101", res, "");
    CHECK(res.d1 == (uint32_t)(host[0x101] << 24 | host[0x102] << 16 | host[0x103] << 8 | host[0x104]),
          "fast page at $12340101: d1 %lx", (unsigned long)res.d1);
    CHECK(onBus(cpu, bus, 0x12340100, 0x0000), "a supervisor fast page used for a user access");
    // The user table, in the same area: no further detail block
    CHECK(cpu.setFastPage32(false, 0x1235, host, host), "setFastPage32(user, $1235)");
    CHECK(!onBus(cpu, bus, 0x12350100, 0x0000), "the user fast page at $12350000 is not used");
    // A write
    setup(bus, MOVE_L_WRITE);
    runOne(cpu, bus, 0x12340102, 0x2700, res);
    expectCalls("write to a fast page at $12340102", res, "");
    CHECK(host[0x102] == 0x88 && host[0x105] == 0xbb, "the write did not reach the fast page");
    // A long across the end of the fast page into a page of the Bus: one cycle each side, the second on the Bus
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x1234fffe, 0x2700, res);
    expectCalls("long from a fast page above 16 MB into the Bus", res, "P12350000 r2@12350000");
    CHECK(res.d1 == ((uint32_t)host[0xfffe] << 24 | (uint32_t)host[0xffff] << 16 | bus.get(0x12350000, 2)),
          "long from a fast page into the Bus: d1 %lx", (unsigned long)res.d1);

    // A fast page above 16 MB in a 16-bit class with waits: no call, the data, and the waits of three cycles
    {
        static Result plain;
        CHECK(cpu.setFastPage32(true, 0x1239, host, host), "setFastPage32($1239)");
        CHECK(cpu.setBusClass(7, busClass(16)) && cpu.setPageClass(0x1239, 1, 7), "page $1239 in a 16-bit class");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x12390101, 0x2700, plain);
        CHECK(cpu.setBusClass(7, busClass(16, R8, R16, R32, W8, W16, W32)), "waits for class 7");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x12390101, 0x2700, res);
        expectCalls("16-bit fast page above 16 MB", res, "");
        CHECK(res.d1 == (uint32_t)(host[0x101] << 24 | host[0x102] << 16 | host[0x103] << 8 | host[0x104]),
              "16-bit fast page above 16 MB: d1 %lx", (unsigned long)res.d1);
        CHECK(res.cycles - plain.cycles == R8 + R16 + R8, "16-bit fast page above 16 MB: %d wait cycles, want %d",
              res.cycles - plain.cycles, R8 + R16 + R8);
        // 16 bits give 3 bus cycles, a 32-bit class 2: one more cycle (3 clocks)
        static Result wide;
        CHECK(cpu.setBusClass(7, busClass(32)), "class 7 32 bits");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x12390101, 0x2700, wide);
        CHECK(plain.cycles - wide.cycles == 3, "fast page above 16 MB: %d cycles in 16 bits, %d in 32", plain.cycles,
              wide.cycles);
        CHECK(cpu.setPageClass(0x1239, 1, 0) && cpu.setFastPage32(true, 0x1239, nullptr, nullptr), "page $1239 back");
    }

    // Separate read and write memory; a read-only and a write-only page
    static uint8_t rd[0x10000], wr[0x10000];
    for (uint32_t i = 0; i < sizeof rd; i++) {
        rd[i] = (uint8_t)(i * 3 + 1);
        wr[i] = 0;
    }
    CHECK(cpu.setFastPage32(true, 0x1236, rd, wr), "setFastPage32() with separate read and write memory");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x12360201, 0x2700, res);
    expectCalls("read of a page with separate memory", res, "");
    CHECK(res.d1 == (uint32_t)(rd[0x201] << 24 | rd[0x202] << 16 | rd[0x203] << 8 | rd[0x204]),
          "read of a page with separate memory: d1 %lx", (unsigned long)res.d1);
    setup(bus, MOVE_L_WRITE);
    runOne(cpu, bus, 0x12360301, 0x2700, res);
    expectCalls("write to a page with separate memory", res, "");
    CHECK(wr[0x301] == 0x88 && wr[0x302] == 0x99 && wr[0x303] == 0xaa && wr[0x304] == 0xbb && wr[0x300] == 0 &&
              wr[0x305] == 0 && rd[0x301] == (uint8_t)(0x301 * 3 + 1),
          "write to a page with separate memory: %02x %02x %02x %02x", wr[0x301], wr[0x302], wr[0x303], wr[0x304]);
    CHECK(cpu.setFastPage32(true, 0x1237, rd, nullptr) && cpu.setFastPage32(true, 0x1238, nullptr, wr),
          "a read-only and a write-only page");
    setup(bus, MOVE_L_WRITE);
    runOne(cpu, bus, 0x12370100, 0x2700, res);
    expectCalls("write to a read-only fast page", res, "P12370100 w4@12370100");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x12370100, 0x2700, res);
    expectCalls("read of a read-only fast page", res, "");
    CHECK(res.d1 == (uint32_t)(rd[0x100] << 24 | rd[0x101] << 16 | rd[0x102] << 8 | rd[0x103]),
          "read of a read-only fast page: d1 %lx", (unsigned long)res.d1);
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x12380100, 0x2700, res);
    expectCalls("read of a write-only fast page", res, "P12380100 r4@12380100");
    setup(bus, MOVE_L_WRITE);
    runOne(cpu, bus, 0x12380400, 0x2700, res);
    expectCalls("write to a write-only fast page", res, "");
    CHECK(wr[0x400] == 0x88 && wr[0x403] == 0xbb, "the write did not reach the write-only page");

    // The single detail block is in use: another area fails and changes nothing
    CHECK(!cpu.setFastPage32(true, 0x2000, host, host), "a second detail block from extensionSize(1)");
    CHECK(onBus(cpu, bus, 0x20000100), "a refused setFastPage32() mapped the page");
    // Unmapping in an area without a detail block takes none and is true
    CHECK(cpu.setFastPage32(true, 0x3000, nullptr, nullptr), "unmapping in an area without a detail block");
    // clearFastPages() clears the pages above 16 MB too
    cpu.clearFastPages();
    CHECK(onBus(cpu, bus, 0x12340100), "clearFastPages() kept a fast page above 16 MB");
    {
        const uint8_t before = host[0x500];
        setup(bus, MOVE_L_WRITE);
        runOne(cpu, bus, 0x12340500, 0x2700, res);
        expectCalls("write after clearFastPages()", res, "P12340500 w4@12340500");
        CHECK(host[0x500] == before, "a write after clearFastPages() reached the host memory");
    }
    // The 68EC020 has 24 address bits: $12340100 is $340100, not the fast page
    CHECK(cpu.setFastPage32(true, 0x1234, host, host) && cpu.setModel(m68k::Model::M68EC020), "68EC020");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x12340100, 0x2700, res);
    expectCalls("68EC020 at $12340100", res, "P340100 r4@340100");
}

void testUnmapTakesNoBlock() {
    static TestBus bus;
    static ExtMemory mem;
    static uint8_t host[0x10000];
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 1)) return;
    CHECK(cpu.setFastPage32(true, 0x0500, nullptr, nullptr) && cpu.setFastPage32(false, 0x0600, nullptr, nullptr),
          "unmapping above 16 MB");
    // The only detail block is still free
    CHECK(cpu.setFastPage32(true, 0x0700, host, host), "unmapping took the detail block");
    CHECK(!cpu.setFastPage32(true, 0x0800, host, host), "a second detail block");

    // Blocks are not given back until the next setExtension(): not by unmapping, not by clearFastPages(), not by
    // giving a whole area one class again
    CHECK(cpu.setFastPage32(true, 0x0700, nullptr, nullptr), "unmapping the page at $07000000");
    CHECK(onBus(cpu, bus, 0x07000100), "the page at $07000000 is still mapped");
    {
        static Result res;
        const uint8_t before = host[0x200];
        setup(bus, MOVE_L_WRITE);
        runOne(cpu, bus, 0x07000200, 0x2700, res);
        expectCalls("write after unmapping", res, "P7000200 w4@7000200");
        CHECK(host[0x200] == before, "a write after unmapping reached the host memory");
    }
    CHECK(!cpu.setFastPage32(true, 0x0800, host, host), "unmapping gave the detail block back");
    cpu.clearFastPages();
    CHECK(!cpu.setFastPage32(true, 0x0800, host, host), "clearFastPages() gave the detail block back");
    CHECK(cpu.setBusClass(2, busClass(16)) && !cpu.setPageClass(0x0810, 1, 2),
          "clearFastPages() gave the detail block back (setPageClass)");
    // The area that has the block can still be mapped again
    CHECK(cpu.setFastPage32(true, 0x0701, host, host), "mapping in the area that keeps its block");

    static ExtMemory mem2; // a block belongs to one Cpu
    m68k::Cpu cpu2(&bus);
    if (!make020(cpu2, mem2.bytes, 1)) return;
    CHECK(cpu2.setBusClass(2, busClass(16)) && cpu2.setPageClass(0x0110, 0x10, 2), "part of area 1");
    CHECK(cpu2.setPageClass(0x0100, 0x0100, 0), "the whole of area 1 back to class 0");
    CHECK(asksPortWidth(cpu2, bus, 0x01100100), "area 1 is not in class 0 again");
    CHECK(!cpu2.setPageClass(0x0210, 0x10, 2), "a uniform class again gave the detail block back");
}

// setPageClass(): a detail block only for an area above 16 MB that is given another class in part
void testPageClassBlocks() {
    static TestBus bus;
    static ExtMemory mem;
    // The first 16 MB never take a block, and whole areas above take none
    {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 0)) return;
        CHECK(cpu.setBusClass(2, busClass(16)), "class 2");
        CHECK(cpu.setPageClass(0x0001, 0x00ff, 2), "pages 1-255 with extensionSize(0)");
        CHECK(cpu.setPageClass(0x0100, 0x0100, 2), "a whole area above 16 MB with extensionSize(0)");
        CHECK(cpu.setPageClass(0x0300, 0x0300, 2), "three whole areas with extensionSize(0)");
        CHECK(!asksPortWidth(cpu, bus, 0x01000100) && !asksPortWidth(cpu, bus, 0x05ff0100),
              "whole areas in class 2 ask portWidth()");
        CHECK(asksPortWidth(cpu, bus, 0x02000100), "area 2 is not in class 2");
        // A part of an area needs a block: false, and nothing changes
        CHECK(!cpu.setPageClass(0x0210, 0x10, 2), "part of an area with extensionSize(0)");
        CHECK(asksPortWidth(cpu, bus, 0x02100100), "a refused setPageClass() changed a page");
        // Over the 16 MB border, ending in a part of area 2: false, and the low pages keep their class
        CHECK(cpu.setPageClass(0x00f0, 0x10, 0), "pages $F0-$FF back to class 0");
        CHECK(!cpu.setPageClass(0x00f0, 0x0120, 2), "over the 16 MB border into a part of an area");
        CHECK(asksPortWidth(cpu, bus, 0x00f00100), "a refused setPageClass() changed a page below 16 MB");
        CHECK(asksPortWidth(cpu, bus, 0x02000100), "a refused setPageClass() changed area 2");
        // Over the border, whole areas only: true without a block
        CHECK(cpu.setPageClass(0x00f0, 0x0210, 2), "pages $F0 to $2FF (whole areas 1 and 2)");
        CHECK(!asksPortWidth(cpu, bus, 0x00f00100) && !asksPortWidth(cpu, bus, 0x02ff0100), "$F0-$2FF not in class 2");
        CHECK(!asksPortWidth(cpu, bus, 0x00ef0100), "page $EF lost class 2");
    }
    // Over several areas, partly: area 1 in part, area 2 whole, area 3 in part: two blocks
    {
        m68k::Cpu cpu(&bus);
        if (!make020(cpu, mem.bytes, 3)) return;
        CHECK(cpu.setBusClass(2, busClass(16)), "class 2");
        CHECK(cpu.setPageClass(0x0180, 0x0200, 2), "pages $180-$37F");
        CHECK(!asksPortWidth(cpu, bus, 0x01800100) && !asksPortWidth(cpu, bus, 0x02800100) &&
                  !asksPortWidth(cpu, bus, 0x037f0100), "$180-$37F not in class 2");
        CHECK(asksPortWidth(cpu, bus, 0x017f0100) && asksPortWidth(cpu, bus, 0x03800100), "outside $180-$37F changed");
        // Area 2 (whole) took no block: one is left
        CHECK(cpu.setPageClass(0x0410, 1, 2), "the third detail block");
        CHECK(!cpu.setPageClass(0x0510, 1, 2), "a fourth detail block");
        // Areas that have a block take no further one
        CHECK(cpu.setPageClass(0x0100, 0x10, 2) && cpu.setPageClass(0x0300, 0x10, 2), "areas with a block");
        // setFastPage32() in an area with a block (from setPageClass()) takes none
        CHECK(cpu.setFastPage32(true, 0x0105, bus.mem, bus.mem), "setFastPage32() in an area with a block");
        CHECK(!cpu.setFastPage32(true, 0x0605, bus.mem, bus.mem), "setFastPage32() with no block left");
        // Part of an area given the class it already has is no other class: no block needed
        CHECK(cpu.setPageClass(0x0710, 0x10, 0), "part of area 7 to class 0, which it has");
        // A failed call over several areas changes none of them: area 4 (has a block), areas 5 and 6 (whole), then
        // a part of area 7 (would need a block)
        CHECK(!cpu.setPageClass(0x04f0, 0x0220, 2), "pages $4F0-$70F");
        CHECK(asksPortWidth(cpu, bus, 0x04f00100) && asksPortWidth(cpu, bus, 0x05000100) &&
                  asksPortWidth(cpu, bus, 0x06ff0100) && asksPortWidth(cpu, bus, 0x07000100),
              "a refused setPageClass() changed a page");
    }
}

// A whole area in one class takes no block; a fast page there later takes one (README: "a 16 MB area above the first
// takes one ... for its fast pages"). The other pages of the area keep the class of the area.
void testFastPageInClassedArea() {
    static TestBus bus;
    static ExtMemory mem;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 1)) return;
    CHECK(cpu.setBusClass(3, busClass(16)), "class 3");
    CHECK(cpu.setPageClass(0x0100, 0x0100, 3), "area 1 in class 3");
    CHECK(cpu.setFastPage32(true, 0x0110, bus.mem, bus.mem), "a fast page in area 1");
    CHECK(!cpu.setPageClass(0x0210, 1, 3), "the detail block was not taken by the fast page");
    CHECK(!asksPortWidth(cpu, bus, 0x01000100) && !asksPortWidth(cpu, bus, 0x010f0100) &&
              !asksPortWidth(cpu, bus, 0x01200100) && !asksPortWidth(cpu, bus, 0x01ff0100),
          "pages of area 1 lost class 3 when the fast page took the block");
    CHECK(!onBus(cpu, bus, 0x01100100), "the supervisor fast page is not used");
    // The fast page is for supervisor accesses: a user access there goes to the Bus, in class 3
    CHECK(onBus(cpu, bus, 0x01100100, 0x0000), "a user access to the supervisor fast page");
    {
        static Result res;
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x01100100, 0x0000, res);
        expectCalls("user long read on page $0110 (class 3, 16 bits)", res, "r2@1100100 r2@1100102");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x01200100, 0x2700, res);
        expectCalls("long read on page $0120 (class 3, 16 bits)", res, "r2@1200100 r2@1200102");
    }
}

// A refused setPageClass() over several areas takes no block: with one block, a call that needs two fails, and the
// block is still free afterwards
void testFailedCallKeepsBlocks() {
    static TestBus bus;
    static ExtMemory mem;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 1)) return;
    CHECK(cpu.setBusClass(2, busClass(16)), "class 2");
    // $180-$37F: a part of area 1, area 2 whole, a part of area 3: two blocks
    CHECK(!cpu.setPageClass(0x0180, 0x0200, 2), "pages $180-$37F with one detail block");
    CHECK(asksPortWidth(cpu, bus, 0x01800100) && asksPortWidth(cpu, bus, 0x02800100) &&
              asksPortWidth(cpu, bus, 0x03000100), "a refused setPageClass() changed a page");
    // The one block is still there: for area 9, and for area 1 or 3 too
    CHECK(cpu.setPageClass(0x0910, 1, 2), "a refused setPageClass() used up the detail block");
    // The same with setFastPage32() after a refused call
    static ExtMemory mem2; // a block belongs to one Cpu
    m68k::Cpu cpu2(&bus);
    if (!make020(cpu2, mem2.bytes, 1)) return;
    CHECK(cpu2.setBusClass(2, busClass(16)), "class 2");
    CHECK(!cpu2.setPageClass(0x01f0, 0x0120, 2), "pages $1F0-$30F with one detail block");
    CHECK(cpu2.setFastPage32(true, 0x0a00, bus.mem, bus.mem), "a refused setPageClass() used up the detail block");
}

// All 127 detail blocks can be used, one per 16 MB area; the 128th area finds none
void testAllDetailBlocks() {
    static TestBus bus;
    alignas(void*) static unsigned char mem[m68k::Cpu::extensionSize(127)];
    static uint8_t host[0x10000];
    m68k::Cpu cpu(&bus);
    if (!make020(cpu)) return;
    CHECK(cpu.setExtension(mem, sizeof mem), "setExtension(extensionSize(127))");
    int taken = 0;
    for (uint32_t area = 1; area <= 127; area++) taken += cpu.setFastPage32(true, area << 8, host, host) ? 1 : 0;
    CHECK(taken == 127, "%d of 127 detail blocks", taken);
    CHECK(!cpu.setFastPage32(true, 128u << 8, host, host), "a 128th detail block");
    CHECK(!onBus(cpu, bus, 0x7f000100) && onBus(cpu, bus, 0x80000100), "the fast pages of areas 127 and 128");
}

// Program accesses (FC 6 and 2) use the fast pages above 16 MB and the waits of the class, as data accesses do.
// The code runs from $01010000; on the Bus it is the mirror of $10000 (a 32-bit region).
void runCode(m68k::Cpu& cpu, TestBus& bus, uint16_t sr, Result& res) {
    setup(bus, MOVE_L_READ);
    for (uint32_t a = 0x10000; a < 0x10040; a += 2) bus.put16(a, 0x4e71);
    bus.put16(0x10000, MOVE_L_READ);
    cpu.reset();
    m68k::Registers r;
    cpu.getRegisters(r);
    r.pc = 0x01010000;
    r.a[0] = 0x40100;
    r.d[1] = D1;
    r.sr = sr;
    r.usp = 0x7000;
    cpu.setRegisters(r);
    bus.n = 0;
    res.sr = sr;
    res.cycles = cpu.step();
    cpu.getRegisters(r);
    res.d1 = r.d[1];
    res.n = 0;
    for (int i = 0; i < bus.n; i++) res.calls[res.n++] = bus.log[i];
}

// The waits of the program reads in res, for a 32-bit class with the waits R8, R16, R32
int fetchWaits(const Result& res, int& fetches) {
    int w = 0;
    fetches = 0;
    for (int i = 0; i < res.n; i++) {
        const Call& c = res.calls[i];
        if (c.kind != 'r' || c.addr < 0x01010000 || c.addr >= 0x01020000) continue;
        fetches++;
        w += c.size == 4 ? R32 : c.size == 2 ? R16 : R8;
    }
    return w;
}

void testProgramAccesses() {
    static TestBus bus;
    static ExtMemory mem;
    static uint8_t host[0x10000];
    static Result res, ref;
    for (uint32_t a = 0; a < sizeof host; a += 2) {
        host[a] = 0x4e;
        host[a + 1] = 0x71;
    }
    host[0] = (uint8_t)(MOVE_L_READ >> 8);
    host[1] = (uint8_t)MOVE_L_READ;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu, mem.bytes, 1)) return;
    CHECK(cpu.setFastPage32(true, 0x0101, host, nullptr), "supervisor fast page at $01010000, read only");

    // Supervisor: the code comes from the fast page, no program read on the Bus
    runCode(cpu, bus, 0x2700, res);
    expectCalls("code on a fast page above 16 MB", res, "P40100 r4@40100");
    CHECK(res.d1 == bus.get(0x40100, 4), "code on a fast page: d1 %lx", (unsigned long)res.d1);
    // User: no user fast page there, the code is read from the Bus with FC 2
    runCode(cpu, bus, 0x0000, res);
    bool userFetch = false;
    for (int i = 0; i < res.n; i++) {
        const Call& c = res.calls[i];
        const bool program = c.addr >= 0x01010000 && c.addr < 0x01020000;
        if (program && c.kind == 'r') userFetch = true;
        CHECK(c.fc == (program ? 2 : 1), "user mode: %c at $%lx with FC %d", c.kind, (unsigned long)c.addr, c.fc);
    }
    CHECK(userFetch, "user mode: the code was not read from the Bus");

    // Program reads on the Bus in a 32-bit class with waits: R16 or R32 per read, as the cycles show
    CHECK(cpu.setFastPage32(true, 0x0101, nullptr, nullptr), "unmapping $01010000");
    CHECK(cpu.setBusClass(4, busClass(32)) && cpu.setPageClass(0x0101, 1, 4), "page $0101 in class 4");
    runCode(cpu, bus, 0x2700, ref);
    CHECK(cpu.setBusClass(4, busClass(32, R8, R16, R32, W8, W16, W32)), "class 4 with waits");
    runCode(cpu, bus, 0x2700, res);
    int fetches = 0;
    const int waits = fetchWaits(res, fetches);
    CHECK(fetches > 0, "no program read on the Bus");
    for (int i = 0; i < res.n; i++) {
        const Call& c = res.calls[i];
        if (c.addr >= 0x01010000 && c.addr < 0x01020000)
            CHECK(c.fc == 6, "program read at $%lx with FC %d", (unsigned long)c.addr, c.fc);
    }
    CHECK(res.cycles - ref.cycles == waits, "program reads: %d wait cycles, want %d", res.cycles - ref.cycles, waits);
    CHECK(res.d1 == bus.get(0x40100, 4), "program reads with waits: d1 %lx", (unsigned long)res.d1);

    // The same code on a fast page in that class: no call, and the same waits (a fast page is a 32-bit port)
    static Result fastRef, fast;
    CHECK(cpu.setFastPage32(true, 0x0101, host, nullptr), "fast page at $01010000 again");
    CHECK(cpu.setBusClass(4, busClass(32)), "class 4 without waits");
    runCode(cpu, bus, 0x2700, fastRef);
    CHECK(cpu.setBusClass(4, busClass(32, R8, R16, R32, W8, W16, W32)), "class 4 with waits");
    runCode(cpu, bus, 0x2700, fast);
    expectCalls("code on a fast page with waits", fast, "P40100 r4@40100");
    CHECK(fast.cycles - fastRef.cycles == waits, "program reads from a fast page: %d wait cycles, want %d",
          fast.cycles - fastRef.cycles, waits);
}

// CLR.W and CLR.L at an odd data address: the 68020 has no address error for operands (UM 5.2), it writes the
// bytes, on every port width
void testClrOdd() {
    static TestBus bus;
    static Result res;
    const uint16_t ops[] = {0x4250, 0x4290}; // CLR.W (A0), CLR.L (A0)
    const int sizes[] = {2, 4};
    const uint32_t addrs[] = {0x50101, 0x50103, 0x20101, 0x20103, 0x30101}; // $5xxxx: 32 bits
    for (int k = 0; k < 2; k++) {
        for (uint32_t a : addrs) {
            m68k::Cpu cpu(&bus);
            if (!make020(cpu)) return;
            setup(bus, ops[k]);
            runOne(cpu, bus, a, 0x2700, res);
            m68k::Registers r;
            cpu.getRegisters(r);
            CHECK(r.pc == CODE + 2, "CLR.%c at $%lx: pc %lx (an exception?)", k ? 'L' : 'W', (unsigned long)a,
                  (unsigned long)r.pc);
            CHECK(bus.get(a, sizes[k]) == 0, "CLR.%c at $%lx: memory %lx", k ? 'L' : 'W', (unsigned long)a,
                  (unsigned long)bus.get(a, sizes[k]));
            CHECK(bus.at(a - 1) == pattern(a - 1) && bus.at(a + (uint32_t)sizes[k]) == pattern(a + (uint32_t)sizes[k]),
                  "CLR.%c at $%lx: a byte next to the operand changed", k ? 'L' : 'W', (unsigned long)a);
            for (int i = 0; i < res.n; i++)
                CHECK(res.calls[i].addr >= 0x400, "CLR.%c at $%lx: access to $%lx (a vector)", k ? 'L' : 'W',
                      (unsigned long)a, (unsigned long)res.calls[i].addr);
        }
    }
}

// The block of one Cpu does not affect another
void testTwoCpus() {
    static TestBus bus;
    static ExtMemory memA, memB;
    static Result a, b;
    m68k::Cpu cpuA(&bus), cpuB(&bus);
    if (!make020(cpuA) || !make020(cpuB)) return;
    CHECK(cpuA.setExtension(memA.bytes, m68k::Cpu::extensionSize(0)) &&
              cpuB.setExtension(memB.bytes, m68k::Cpu::extensionSize(0)), "two blocks");
    CHECK(cpuA.setBusClass(1, busClass(8)) && cpuA.setPageClass(1, 1, 1), "cpu A: page 1 8 bits");
    CHECK(cpuB.setBusClass(1, busClass(16)) && cpuB.setPageClass(1, 1, 1), "cpu B: page 1 16 bits");
    setup(bus, MOVE_L_READ);
    runOne(cpuA, bus, 0x10100, 0x2700, a);
    setup(bus, MOVE_L_READ);
    runOne(cpuB, bus, 0x10100, 0x2700, b);
    expectCalls("cpu A", a, "r1@10100 r1@10101 r1@10102 r1@10103");
    expectCalls("cpu B", b, "r2@10100 r2@10102");
    m68k::Cpu cpuC(&bus);
    if (!make020(cpuC)) return;
    setup(bus, MOVE_L_READ);
    runOne(cpuC, bus, 0x10100, 0x2700, a);
    expectCalls("cpu C without a block", a, "P10100 r4@10100");
}

// The 68000 and 68010 ignore the block. It can be set before setModel(), and stays across model changes.
void testModels() {
    static TestBus bus;
    static ExtMemory mem;
    static Result res, ref;
    const m68k::Model old[] = {m68k::Model::M68000, m68k::Model::M68010};
    for (m68k::Model model : old) {
        if (!m68k::Cpu::modelAvailable(model)) {
            printf("skipped: model %d is not in this build\n", (int)model);
            continue;
        }
        m68k::Cpu plain(&bus);
        if (!plain.setModel(model)) {
            CHECK(false, "setModel(%d) refused", (int)model);
            continue;
        }
        setup(bus, MOVE_L_READ);
        runOne(plain, bus, 0x10100, 0x2700, ref);

        m68k::Cpu cpu(&bus);
        if (!cpu.setModel(model)) {
            CHECK(false, "setModel(%d) refused", (int)model);
            continue;
        }
        CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(1)), "setExtension() on model %d", (int)model);
        CHECK(cpu.setBusClass(1, busClass(8, 3, 3, 3, 3, 3, 3)) && cpu.setPageClass(0, 0x10, 1),
              "classes on model %d", (int)model);
        CHECK(cpu.setFastPage32(true, 0x0100, bus.mem, bus.mem), "setFastPage32() on model %d", (int)model);
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x10100, 0x2700, res);
        char got[256], want[256];
        callsText(res, got, sizeof got);
        callsText(ref, want, sizeof want);
        CHECK(strcmp(got, want) == 0 && res.cycles == ref.cycles,
              "model %d with a block: calls %s, %d cycles; without: %s, %d", (int)model, got, res.cycles, want,
              ref.cycles);

        // Then the 68020: the block set before setModel() is used
        CHECK(cpu.setModel(m68k::Model::M68020), "setModel(68020)");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x10100, 0x2700, res);
        expectCalls("block set before setModel(68020)", res, "r1@10100 r1@10101 r1@10102 r1@10103");
        CHECK(!onBus(cpu, bus, 0x01000100), "the fast page above 16 MB set on model %d is not used", (int)model);
        // And back and forth: it stays
        CHECK(cpu.setModel(model) && cpu.setModel(m68k::Model::M68020), "setModel() back and forth");
        setup(bus, MOVE_L_READ);
        runOne(cpu, bus, 0x10100, 0x2700, res);
        expectCalls("block after a change of model", res, "r1@10100 r1@10101 r1@10102 r1@10103");
    }

    // Set after setModel(68020), then the 68EC020: it stays
    m68k::Cpu cpu(&bus);
    if (!make020(cpu)) return;
    CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(0)) && cpu.setBusClass(1, busClass(16)) &&
              cpu.setPageClass(1, 1, 1), "block after setModel()");
    CHECK(cpu.setModel(m68k::Model::M68EC020), "setModel(68EC020)");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x10100, 0x2700, res);
    expectCalls("68EC020 with the block", res, "r2@10100 r2@10102");
}

// The block is not part of CpuState: loadState() does not remove or change it
void testNotInState() {
    static TestBus bus;
    static ExtMemory mem;
    static Result res;
    m68k::Cpu cpu(&bus);
    if (!make020(cpu)) return;
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK(cpu.setExtension(mem.bytes, m68k::Cpu::extensionSize(0)) && cpu.setBusClass(1, busClass(16)) &&
              cpu.setPageClass(1, 1, 1), "block");
    CHECK(cpu.loadState(s), "loadState()");
    setup(bus, MOVE_L_READ);
    runOne(cpu, bus, 0x10100, 0x2700, res);
    expectCalls("block after loadState()", res, "r2@10100 r2@10102");

    // A state saved with one configuration of the block does not bring it back: the classes, page classes and fast
    // pages above 16 MB set after saveState() stay
    static ExtMemory mem1;
    static uint8_t host[0x10000];
    m68k::Cpu cpu2(&bus);
    if (!make020(cpu2, mem1.bytes, 1)) return;
    CHECK(cpu2.setBusClass(1, busClass(16)) && cpu2.setPageClass(1, 1, 1) && cpu2.setPageClass(2, 1, 1),
          "first configuration");
    CHECK(cpu2.setFastPage32(true, 0x0100, host, host), "fast page at $01000000");
    m68k::CpuState s2;
    cpu2.saveState(s2);
    CHECK(cpu2.setBusClass(1, busClass(8)) && cpu2.setPageClass(2, 1, 0), "second configuration");
    CHECK(cpu2.setFastPage32(true, 0x0100, nullptr, nullptr) && cpu2.setFastPage32(true, 0x0101, host, host),
          "fast pages of the second configuration");
    CHECK(cpu2.loadState(s2), "loadState() of the first configuration");
    setup(bus, MOVE_L_READ);
    runOne(cpu2, bus, 0x10100, 0x2700, res);
    expectCalls("class 1 after loadState()", res, "r1@10100 r1@10101 r1@10102 r1@10103");
    CHECK(asksPortWidth(cpu2, bus, 0x20100), "page 2 went back to class 1 with loadState()");
    CHECK(onBus(cpu2, bus, 0x01000100), "the fast page at $01000000 came back with loadState()");
    CHECK(!onBus(cpu2, bus, 0x01010100), "loadState() removed the fast page at $01010000");
}

} // namespace

int main() {
    testSizes();
    testSetExtension();
    testBusClassArguments();
    testClassPortWidth();
    testWaitStates();
    testNoWaitsForInterruptAck();
    testFastPagesAbove16MB();
    testUnmapTakesNoBlock();
    testPageClassBlocks();
    testFailedCallKeepsBlocks();
    testFastPageInClassedArea();
    testAllDetailBlocks();
    testProgramAccesses();
    testClrOdd();
    testTwoCpus();
    testModels();
    testNotInState();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("m68020 extension test: ok\n");
    return 0;
}
