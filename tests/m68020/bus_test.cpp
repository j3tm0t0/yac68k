// The bus of the MC68020 (M10.2a): how operands are split into bus cycles and calls of the Bus, by operand size,
// address and port width.
//
// Sources:
// - UM: MC68020/MC68EC020 Microprocessors User's Manual (M68020UM), section 5.1.2 (addresses), 5.2.1 (dynamic bus
//   sizing, 5-5 to 5-7), 5.2.2 (misaligned operands, 5-14 to 5-19), Table 5-6 (5-20: bus cycles per operand), 6.1.1
//   (reset, 6-4), 6.1.3 (address error, 6-6).
// - PRM: M68000 Family Programmer's Reference Manual, 2-1 and 2.2.11 (2-13: PC relative operands are program
//   references), MOVEM (4-128: the order of a predecrement transfer).
// - The interface of the Bus for the 68020 (yac68k issue #34, "M10.2: the interface"): read32 / write32 /
//   portWidth(), their defaults, and how the bytes of one bus cycle become calls:
//     4 bytes at 4n: read32          2 bytes at an even address: read16    2 bytes at 4n+1: read8, read8
//     3 bytes at 4n: read16, read8   3 bytes at 4n+1: read8, read16        1 byte: read8
//   portWidth() is asked once per bus cycle, and never for a fast page. Each bus cycle takes 4 clocks (a placeholder
//   until the 68020 timing). Instruction fetches are compared in testFetchPorts() only: each is the aligned long word
//   (UM Table 5-6, "Instruction" row and footnote, 5-20, 5-21), split by the port width; the cache itself is tested in
//   cache_test.cpp.
// - Assumed here, beyond the interface text: portWidth() comes before the calls of its cycle, with the cycle's first
//   address (unaligned; 24 bits on the 68EC020) and the cycle's function code; addresses wrap at 2^32 on the 68020.
//
// Not taken from the core: the expected calls are written out by hand for every row of UM Table 5-6, and the
// number of bus cycles in each is checked against the table.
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

// ---- Memory map of the tests ----
// Regions of 64 KB, chosen by address bits 19-16. The port width of each region can be changed.
//   region 0: vectors ($0), code ($1000), exception handler ($2000)
//   regions 1, 2, 3: data on a 32-, 16- and 8-bit port
const uint32_t CODE = 0x1000, CODE_END = 0x1100, HANDLER = 0x2000;
const uint32_t PORT32 = 0x10000, PORT16 = 0x20000, PORT8 = 0x30000;
const uint32_t OPERAND = 0x100; // offset of the 4-aligned operand base in a region

// The value of a byte of memory before a test writes it
uint8_t pattern(uint32_t a) { return (uint8_t)(a * 7 + 0x35 + (a >> 8)); }

struct Call {
    char kind;    // P portWidth, r read, w write
    int size;     // 1, 2, 4 (0 for P)
    uint32_t addr;
    int fc;
    uint32_t value; // data of a write
};

class TestBus : public m68k::Bus {
public:
    uint8_t mem[0x40000]; // regions 0-3; other addresses are mirrored
    int port[16];         // port width of each region
    Call log[512]; // room for an exception frame too
    int n = 0;

    TestBus() { clear(); }
    void clear() {
        for (uint32_t a = 0; a < sizeof mem; a++) mem[a] = pattern(a);
        for (int i = 0; i < 16; i++) port[i] = 32;
        port[1] = 32;
        port[2] = 16;
        port[3] = 8;
        n = 0;
    }
    uint8_t& at(uint32_t a) { return mem[a % sizeof mem]; }
    void put16(uint32_t a, uint16_t v) {
        at(a) = (uint8_t)(v >> 8);
        at(a + 1) = (uint8_t)v;
    }
    void put32(uint32_t a, uint32_t v) {
        put16(a, (uint16_t)(v >> 16));
        put16(a + 2, (uint16_t)v);
    }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void add(char kind, int size, uint32_t addr, int fc, uint32_t value) {
        if (n < 512) log[n++] = Call{kind, size, addr, fc, value};
    }

    uint8_t read8(uint32_t a, int fc) override {
        add('r', 1, a, fc, 0);
        return at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        add('r', 2, a, fc, 0);
        return (uint16_t)get(a, 2);
    }
    uint32_t read32(uint32_t a, int fc) override {
        add('r', 4, a, fc, 0);
        return get(a, 4);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        add('w', 1, a, fc, v);
        at(a) = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        add('w', 2, a, fc, v);
        put16(a, v);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        add('w', 4, a, fc, v);
        put32(a, v);
    }
    int portWidth(uint32_t a, int fc) override {
        add('P', 0, a, fc, 0);
        return port[(a >> 16) & 15];
    }
};

// A Bus written for the 68000: none of the 68020 functions overridden
class Bus68000 : public m68k::Bus {
public:
    uint8_t mem[0x40000];
    Call log[64];
    int n = 0;
    Bus68000() {
        for (uint32_t a = 0; a < sizeof mem; a++) mem[a] = pattern(a);
    }
    uint8_t& at(uint32_t a) { return mem[a % sizeof mem]; }
    void add(char kind, int size, uint32_t addr, int fc, uint32_t value) {
        if (n < 64) log[n++] = Call{kind, size, addr, fc, value};
    }
    uint8_t read8(uint32_t a, int fc) override {
        add('r', 1, a, fc, 0);
        return at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        add('r', 2, a, fc, 0);
        return (uint16_t)(at(a) << 8 | at(a + 1));
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        add('w', 1, a, fc, v);
        at(a) = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        add('w', 2, a, fc, v);
        at(a) = (uint8_t)(v >> 8);
        at(a + 1) = (uint8_t)v;
    }
};

// ---- Running one instruction ----

// Vectors: SSP $8000, PC $1000, address error -> HANDLER
template <class B> void setVectors(B& bus) {
    for (int i = 0; i < 8; i++) bus.at((uint32_t)i) = 0;
    bus.at(2) = 0x80;
    bus.at(6) = 0x10;
    bus.at(12) = 0;
    bus.at(13) = 0;
    bus.at(14) = (uint8_t)(HANDLER >> 8);
    bus.at(15) = (uint8_t)HANDLER;
}

template <class B> void putCode(B& bus, uint32_t a, const uint16_t* words, int count) {
    for (int i = 0; i < count; i++) {
        bus.at(a + (uint32_t)i * 2) = (uint8_t)(words[i] >> 8);
        bus.at(a + (uint32_t)i * 2 + 1) = (uint8_t)words[i];
    }
    for (uint32_t x = a + (uint32_t)count * 2; x < CODE_END; x += 2) {
        bus.at(x) = 0x4e; // NOP
        bus.at(x + 1) = 0x71;
    }
}

bool setModel(m68k::Cpu& cpu, m68k::Model model) {
    if (cpu.setModel(model)) return true;
    printf("FAIL: the library was built without model %d\n", (int)model);
    failures++;
    return false;
}

struct Setup {
    uint32_t a0 = 0, d1 = 0, d2 = 0;
    uint16_t sr = 0x2700;
    uint32_t usp = 0x7000;
};

// Resets the CPU, sets the registers, clears the log and runs one instruction. Returns the cycles of the instruction.
template <class B> int runOne(m68k::Cpu& cpu, B& bus, const Setup& s) {
    cpu.reset();
    m68k::Registers r;
    cpu.getRegisters(r);
    r.a[0] = s.a0;
    r.d[1] = s.d1;
    r.d[2] = s.d2;
    r.d[7] = 0;
    r.usp = s.usp;
    r.sr = s.sr;
    cpu.setRegisters(r);
    bus.n = 0;
    return cpu.step();
}

// The calls outside the code (instruction fetches are not compared, see the top of the file)
int dataCalls(const Call* log, int n, Call* out) {
    int k = 0;
    for (int i = 0; i < n; i++)
        if (log[i].addr < CODE || log[i].addr >= CODE_END) out[k++] = log[i];
    return k;
}

const char* callText(const Call& c, char* buf) {
    if (c.kind == 'P')
        snprintf(buf, 64, "portWidth(%lx, fc %d)", (unsigned long)c.addr, c.fc);
    else if (c.kind == 'r')
        snprintf(buf, 64, "read%d(%lx, fc %d)", c.size * 8, (unsigned long)c.addr, c.fc);
    else
        snprintf(buf, 64, "write%d(%lx, %lx, fc %d)", c.size * 8, (unsigned long)c.addr, (unsigned long)c.value, c.fc);
    return buf;
}

void printCalls(const Call* c, int n) {
    char buf[64];
    for (int i = 0; i < n; i++) printf("    %s\n", callText(c[i], buf));
}

// Expected calls as text: tokens P<offset> (portWidth), B<offset>, W<offset>, L<offset> (a call of 8, 16 or 32 bits
// at base + offset; read or write by `kind`). For writes, the data of each call is the bytes of `operand` (of
// `size` bytes, stored at base + opOffset) at that address.
int expand(const char* text, char kind, uint32_t base, int fc, uint32_t operand, int size, int opOffset,
           Call* out) {
    int k = 0;
    for (const char* p = text; *p;) {
        if (*p == ' ') {
            p++;
            continue;
        }
        char t = *p++;
        int off = 0;
        while (*p >= '0' && *p <= '9') off = off * 10 + (*p++ - '0');
        Call c{};
        c.addr = base + (uint32_t)off;
        c.fc = fc;
        if (t == 'P') {
            c.kind = 'P';
        } else {
            c.kind = kind;
            c.size = t == 'B' ? 1 : t == 'W' ? 2 : 4;
            if (kind == 'w') {
                for (int i = 0; i < c.size; i++) {
                    int byte = off - opOffset + i; // index into the operand, 0 = most significant
                    c.value = c.value << 8 | ((operand >> (8 * (size - 1 - byte))) & 0xff);
                }
            }
        }
        out[k++] = c;
    }
    return k;
}

bool sameCalls(const Call* a, int na, const Call* b, int nb) {
    if (na != nb) return false;
    for (int i = 0; i < na; i++) {
        if (a[i].kind != b[i].kind || a[i].size != b[i].size || a[i].addr != b[i].addr || a[i].fc != b[i].fc ||
            a[i].value != b[i].value)
            return false;
    }
    return true;
}

void compareCalls(const char* name, const Call* got, int ngot, const Call* want, int nwant) {
    if (sameCalls(got, ngot, want, nwant)) return;
    printf("FAIL %s: bus calls differ\n  want:\n", name);
    printCalls(want, nwant);
    printf("  got:\n");
    printCalls(got, ngot);
    failures++;
}

int countPorts(const char* text) {
    int k = 0;
    for (const char* p = text; *p; p++) k += *p == 'P';
    return k;
}

// ---- UM Table 5-6 ----

// Number of bus cycles, [size: byte, word, long][A1A0][port: 32, 16, 8] (UM Table 5-6, 5-20)
const int kTable56[3][4][3] = {
    {{1, 1, 1}, {1, 1, 1}, {1, 1, 1}, {1, 1, 1}},
    {{1, 1, 2}, {1, 2, 2}, {1, 1, 2}, {2, 2, 2}},
    {{1, 2, 4}, {2, 3, 4}, {2, 2, 4}, {2, 3, 4}},
};

// The calls of each row of Table 5-6 [size][A1A0][port: 32, 16, 8]. A bus cycle moves the bytes from its address up
// to the next boundary of the port width, at most the rest of the operand, in ascending order (UM 5.2.1, 5.2.2,
// Figures 5-5 to 5-17, Table 5-4).
const char* const kCalls[3][4][3] = {
    {
        {"P0 B0", "P0 B0", "P0 B0"},
        {"P1 B1", "P1 B1", "P1 B1"},
        {"P2 B2", "P2 B2", "P2 B2"},
        {"P3 B3", "P3 B3", "P3 B3"},
    },
    {
        {"P0 W0", "P0 W0", "P0 B0 P1 B1"},
        {"P1 B1 B2", "P1 B1 P2 B2", "P1 B1 P2 B2"},
        {"P2 W2", "P2 W2", "P2 B2 P3 B3"},
        {"P3 B3 P4 B4", "P3 B3 P4 B4", "P3 B3 P4 B4"},
    },
    {
        {"P0 L0", "P0 W0 P2 W2", "P0 B0 P1 B1 P2 B2 P3 B3"},
        {"P1 B1 W2 P4 B4", "P1 B1 P2 W2 P4 B4", "P1 B1 P2 B2 P3 B3 P4 B4"},
        {"P2 W2 P4 W4", "P2 W2 P4 W4", "P2 B2 P3 B3 P4 B4 P5 B5"},
        {"P3 B3 P4 W4 B6", "P3 B3 P4 W4 P6 B6", "P3 B3 P4 B4 P5 B5 P6 B6"},
    },
};

const int kSizes[3] = {1, 2, 4};
const uint32_t kRegions[3] = {PORT32, PORT16, PORT8};
const int kPorts[3] = {32, 16, 8};
// MOVE.<size> (A0),D1 and MOVE.<size> D1,(A0)
const uint16_t kMoveRead[3] = {0x1210, 0x3210, 0x2210};
const uint16_t kMoveWrite[3] = {0x1081, 0x3081, 0x2081};

const uint32_t D1 = 0x8899aabb, D1_BEFORE_READ = 0x11223344;

uint32_t sizeMask(int size) { return size == 4 ? 0xffffffffu : (1u << (8 * size)) - 1; }

void testTable56Consistent() {
    for (int s = 0; s < 3; s++)
        for (int o = 0; o < 4; o++)
            for (int p = 0; p < 3; p++)
                CHECK(countPorts(kCalls[s][o][p]) == kTable56[s][o][p], "kCalls[%d][%d][%d] has %d bus cycles, "
                      "Table 5-6 %d", s, o, p, countPorts(kCalls[s][o][p]), kTable56[s][o][p]);
}

// Every row of Table 5-6 with MOVE.B/W/L, reads and writes, in supervisor mode (data FC 5). Also: no address error
// for a word or long at an odd address (UM 5-14), and 3 clocks for each further bus cycle.
void testTable56() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    for (int write = 0; write < 2; write++) {
        for (int s = 0; s < 3; s++) {
            const int size = kSizes[s];
            int referenceCycles = 0;
            for (int p = 0; p < 3; p++) {
                for (int o = 0; o < 4; o++) {
                    char name[96];
                    snprintf(name, sizeof name, "Table 5-6 %s %s at 4n+%d, %d-bit port", write ? "write" : "read",
                            size == 1 ? "byte" : size == 2 ? "word" : "long", o, kPorts[p]);
                    bus.clear();
                    setVectors(bus);
                    const uint16_t code[] = {write ? kMoveWrite[s] : kMoveRead[s]};
                    putCode(bus, CODE, code, 1);
                    const uint32_t base = kRegions[p] + OPERAND + (uint32_t)o;
                    Setup su;
                    su.a0 = base;
                    su.d1 = write ? D1 : D1_BEFORE_READ;
                    const int cycles = runOne(cpu, bus, su);

                    Call got[512], want[64];
                    const int ngot = dataCalls(bus.log, bus.n, got);
                    const int nwant = expand(kCalls[s][o][p], write ? 'w' : 'r', base - (uint32_t)o,
                                             m68k::FC_SUPER_DATA, D1 & sizeMask(size), size, o, want);
                    compareCalls(name, got, ngot, want, nwant);

                    m68k::Registers r;
                    cpu.getRegisters(r);
                    CHECK(r.pc == CODE + 2 && !cpu.halted(), "%s: pc %lx (no exception expected)", name,
                          (unsigned long)r.pc);
                    if (write) {
                        CHECK(bus.get(base, size) == (D1 & sizeMask(size)), "%s: memory %lx", name,
                              (unsigned long)bus.get(base, size));
                        CHECK(bus.get(base - 1, 1) == pattern(base - 1) && bus.get(base + size, 1) ==
                              pattern(base + size), "%s: wrote outside the operand", name);
                    } else {
                        const uint32_t want1 = (D1_BEFORE_READ & ~sizeMask(size)) | bus.get(base, size);
                        CHECK(r.d[1] == want1, "%s: d1 %lx, want %lx", name, (unsigned long)r.d[1],
                              (unsigned long)want1);
                    }
                    // 3 clocks per bus cycle (UM 5-24, 8-9): the same instruction, compared with its 1-cycle form
                    // (aligned, 32-bit port), takes 3 clocks more for each further bus cycle
                    if (p == 0 && o == 0) referenceCycles = cycles;
                    CHECK(cycles - referenceCycles == 3 * (kTable56[s][o][p] - 1), "%s: %d cycles, %d for one bus "
                          "cycle", name, cycles, referenceCycles);
                }
            }
        }
    }
}

// User mode: the data function code is 1, for portWidth() too (UM 5.1.1, Table 2-1)
void testUserFc() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    for (int write = 0; write < 2; write++) {
        bus.clear();
        setVectors(bus);
        const uint16_t code[] = {write ? kMoveWrite[2] : kMoveRead[2]};
        putCode(bus, CODE, code, 1);
        Setup su;
        su.a0 = PORT16 + OPERAND + 1;
        su.d1 = D1;
        su.sr = 0x0000;
        runOne(cpu, bus, su);
        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        const int nwant = expand(kCalls[2][1][1], write ? 'w' : 'r', su.a0 - 1, m68k::FC_USER_DATA, D1, 4, 1,
                                 want);
        compareCalls(write ? "user mode, write" : "user mode, read", got, ngot, want, nwant);
    }
}

// A port width other than 8, 16 or 32 counts as 32 (interface of portWidth())
void testOtherPortWidths() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    const int widths[] = {0, 1, 7, 24, 64, -8};
    for (int w : widths) {
        bus.clear();
        bus.port[2] = w;
        setVectors(bus);
        const uint16_t code[] = {kMoveRead[2]};
        putCode(bus, CODE, code, 1);
        Setup su;
        su.a0 = PORT16 + OPERAND + 1;
        runOne(cpu, bus, su);
        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        const int nwant = expand(kCalls[2][1][0], 'r', su.a0 - 1, m68k::FC_SUPER_DATA, 0, 4, 1, want);
        char name[64];
        snprintf(name, sizeof name, "portWidth() %d counts as 32", w);
        compareCalls(name, got, ngot, want, nwant);
        // A long word at 4n is one bus cycle then
        for (int write = 0; write < 2; write++) {
            const uint16_t aligned[] = {write ? kMoveWrite[2] : kMoveRead[2]};
            putCode(bus, CODE, aligned, 1);
            su.a0 = PORT16 + OPERAND;
            su.d1 = D1;
            runOne(cpu, bus, su);
            const int n = dataCalls(bus.log, bus.n, got);
            const int m = expand(kCalls[2][0][0], write ? 'w' : 'r', su.a0, m68k::FC_SUPER_DATA, write ? D1 : 0, 4,
                                 0, want);
            snprintf(name, sizeof name, "portWidth() %d, aligned long %s", w, write ? "write" : "read");
            compareCalls(name, got, n, want, m);
        }
    }
}

// A long operand whose bytes lie on two ports: each bus cycle asks the port width at its own address
// (UM 5.2.1: the port size is interpreted during each bus cycle)
void testOperandAcrossPorts() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    struct Case {
        uint32_t addr;
        const char* calls; // offsets from addr
    };
    // $1FFFE-$1FFFF on the 32-bit port, $20000-$20001 on the 16-bit port; $2FFFF on the 16-bit port, then 8-bit
    const Case cases[] = {
        {0x1fffe, "P0 W0 P2 W2"},
        {0x1fffd, "P0 B0 W1 P3 B3"},
        {0x2ffff, "P0 B0 P1 B1 P2 B2 P3 B3"},
        {0x2fffe, "P0 W0 P2 B2 P3 B3"},
    };
    for (const Case& c : cases) {
        for (int write = 0; write < 2; write++) {
            bus.clear();
            setVectors(bus);
            const uint16_t code[] = {write ? kMoveWrite[2] : kMoveRead[2]};
            putCode(bus, CODE, code, 1);
            Setup su;
            su.a0 = c.addr;
            su.d1 = D1;
            runOne(cpu, bus, su);
            Call got[512], want[64];
            const int ngot = dataCalls(bus.log, bus.n, got);
            const int nwant = expand(c.calls, write ? 'w' : 'r', c.addr, m68k::FC_SUPER_DATA, D1, 4, 0, want);
            char name[64];
            snprintf(name, sizeof name, "long %s at %lx across two ports", write ? "write" : "read",
                     (unsigned long)c.addr);
            compareCalls(name, got, ngot, want, nwant);
            m68k::Registers r;
            cpu.getRegisters(r);
            if (write)
                CHECK(bus.get(c.addr, 4) == D1, "%s: memory %lx", name, (unsigned long)bus.get(c.addr, 4));
            else
                CHECK(r.d[1] == bus.get(c.addr, 4), "%s: d1 %lx, memory %lx", name, (unsigned long)r.d[1],
                      (unsigned long)bus.get(c.addr, 4));
        }
    }
}

// Long writes go in ascending address order also where the 68000 writes the low word first: MOVE.L to -(An), MOVEM.L
// to -(An) (registers from D7 down to D0, PRM 4-128), and read-modify-write (interface; UM Figures 5-5, 5-9).
void testWriteOrder() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    const uint32_t base = PORT16 + OPERAND;
    const uint32_t D2 = 0x01020304;
    struct Case {
        const char* name;
        uint16_t code[2];
        int words;
        uint32_t a0;
        const char* reads;
        const char* writes; // offsets from the 4-aligned base, like reads
    };
    const Case cases[] = {
        {"MOVE.L D1,-(A0)", {0x2101}, 1, base + 4, "", "P0 W0 P2 W2"},
        {"MOVE.L D1,-(A0), odd", {0x2101}, 1, base + 5, "", "P1 B1 P2 W2 P4 B4"},
        {"ADD.L D1,(A0)", {0xd390}, 1, base, "P0 W0 P2 W2", "P0 W0 P2 W2"},
        {"ADD.L D1,(A0), odd", {0xd390}, 1, base + 1, "P1 B1 P2 W2 P4 B4", "P1 B1 P2 W2 P4 B4"},
    };
    for (const Case& c : cases) {
        bus.clear();
        setVectors(bus);
        putCode(bus, CODE, c.code, c.words);
        const uint32_t at = c.reads[0] ? c.a0 : c.a0 - 4; // the operand's address
        const uint32_t before = bus.get(at, 4);
        Setup su;
        su.a0 = c.a0;
        su.d1 = D1;
        runOne(cpu, bus, su);
        const uint32_t result = c.reads[0] ? before + D1 : D1;
        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        // Offsets from the 4-aligned base, the operand being at base + (at & 3)
        int nwant = expand(c.reads, 'r', at & ~3u, m68k::FC_SUPER_DATA, 0, 4, (int)(at & 3), want);
        nwant += expand(c.writes, 'w', at & ~3u, m68k::FC_SUPER_DATA, result, 4, (int)(at & 3), want + nwant);
        compareCalls(c.name, got, ngot, want, nwant);
        CHECK(bus.get(at, 4) == result, "%s: memory %lx, want %lx", c.name, (unsigned long)bus.get(at, 4),
              (unsigned long)result);
    }

    // MOVEM.L D1-D2,-(A0): D2 at A0 - 4 first, then D1 at A0 - 8; each long high word first
    bus.clear();
    setVectors(bus);
    const uint16_t movem[] = {0x48e0, 0x6000};
    putCode(bus, CODE, movem, 2);
    Setup su;
    su.a0 = base + 8;
    su.d1 = D1;
    su.d2 = D2;
    runOne(cpu, bus, su);
    Call got[512];
    const int ngot = dataCalls(bus.log, bus.n, got);
    const Call want[] = {
        {'P', 0, base + 4, 5, 0},      {'w', 2, base + 4, 5, D2 >> 16}, {'P', 0, base + 6, 5, 0},
        {'w', 2, base + 6, 5, D2 & 0xffff}, {'P', 0, base, 5, 0},   {'w', 2, base, 5, D1 >> 16},
        {'P', 0, base + 2, 5, 0},      {'w', 2, base + 2, 5, D1 & 0xffff},
    };
    compareCalls("MOVEM.L D1-D2,-(A0)", got, ngot, want, 8);
}

// ADDX.L -(A0),-(A1): the source long at A0 - 4 and the destination long at A1 - 4 are each read as one operand,
// split by the port and in ascending order, and the result is written back the same way (UM 5.2.1, 5.2.2; the
// interface of #34: all longs in ascending order). The source is read before the destination (PRM ADDX: the
// operation reads -(Ay) and -(Ax), source first, as on the 68000).
void testAddxPredecrement() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    struct Case {
        const char* name;
        uint32_t src, dst; // the operands' addresses (A0 - 4, A1 - 4)
        const char* calls; // of one operand, offsets from its address rounded down to 4
    };
    const Case cases[] = {
        {"ADDX.L -(A0),-(A1), 16-bit port", PORT16 + OPERAND, PORT16 + OPERAND + 0x100, "P0 W0 P2 W2"},
        {"ADDX.L -(A0),-(A1), 8-bit port", PORT8 + OPERAND, PORT8 + OPERAND + 0x100, "P0 B0 P1 B1 P2 B2 P3 B3"},
        {"ADDX.L -(A0),-(A1), 32-bit port, 4n+1", PORT32 + OPERAND + 1, PORT32 + OPERAND + 0x101, "P1 B1 W2 P4 B4"},
        {"ADDX.L -(A0),-(A1), 16-bit port, 4n+3", PORT16 + OPERAND + 3, PORT16 + OPERAND + 0x103, "P3 B3 P4 W4 P6 B6"},
    };
    for (const Case& c : cases) {
        bus.clear();
        setVectors(bus);
        const uint16_t code[] = {0xd388}; // ADDX.L -(A0),-(A1)
        putCode(bus, CODE, code, 1);
        const uint32_t src = bus.get(c.src, 4), dst = bus.get(c.dst, 4), result = src + dst; // X is clear
        cpu.reset();
        m68k::Registers r;
        cpu.getRegisters(r);
        r.a[0] = c.src + 4;
        r.a[1] = c.dst + 4;
        r.sr = 0x2700;
        cpu.setRegisters(r);
        bus.n = 0;
        cpu.step();
        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        int nwant = expand(c.calls, 'r', c.src & ~3u, m68k::FC_SUPER_DATA, 0, 4, (int)(c.src & 3), want);
        nwant += expand(c.calls, 'r', c.dst & ~3u, m68k::FC_SUPER_DATA, 0, 4, (int)(c.dst & 3), want + nwant);
        nwant += expand(c.calls, 'w', c.dst & ~3u, m68k::FC_SUPER_DATA, result, 4, (int)(c.dst & 3), want + nwant);
        compareCalls(c.name, got, ngot, want, nwant);
        cpu.getRegisters(r);
        CHECK(bus.get(c.dst, 4) == result && r.a[0] == c.src && r.a[1] == c.dst && r.pc == CODE + 2,
              "%s: memory %lx (want %lx), a0 %lx, a1 %lx", c.name, (unsigned long)bus.get(c.dst, 4),
              (unsigned long)result, (unsigned long)r.a[0], (unsigned long)r.a[1]);
    }
}

// A PC relative operand at an odd address: no address error (UM 5-14), and a program reference (PRM 2-1, 2-13)
void testPcRelative() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    bus.clear();
    setVectors(bus);
    // MOVE.W (d16,PC),D1: the operand at $1002 + $0103 = $1105 (4n+1, 32-bit port)
    const uint16_t code[] = {0x323a, 0x0103};
    putCode(bus, CODE, code, 2);
    Setup su;
    runOne(cpu, bus, su);
    Call got[512], want[64];
    const int ngot = dataCalls(bus.log, bus.n, got);
    const int nwant = expand("P1 B1 B2", 'r', 0x1104, m68k::FC_SUPER_PROG, 0, 2, 1, want);
    compareCalls("MOVE.W (d16,PC),D1 at an odd address", got, ngot, want, nwant);
    m68k::Registers r;
    cpu.getRegisters(r);
    CHECK((r.d[1] & 0xffff) == bus.get(0x1105, 2) && r.pc == CODE + 4, "PC relative: d1 %lx pc %lx",
          (unsigned long)r.d[1], (unsigned long)r.pc);
}

// An instruction at an odd address is an address error (UM 5-14, 6.1.3): JMP (A0) with A0 odd. The CPU makes no bus
// cycle at the odd address (6-6: "A bus cycle is not executed").
void testOddInstruction() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    bus.clear();
    setVectors(bus);
    const uint16_t code[] = {0x4ed0}; // JMP (A0)
    putCode(bus, CODE, code, 1);
    bus.put16(HANDLER, 0x7e01); // MOVEQ #1,D7, then NOPs
    for (uint32_t a = HANDLER + 2; a < HANDLER + 0x40; a += 2) bus.put16(a, 0x4e71);
    Setup su;
    su.a0 = 0x1041;
    runOne(cpu, bus, su);
    for (int i = 0; i < 4; i++) cpu.step();
    m68k::Registers r;
    cpu.getRegisters(r);
    CHECK(r.d[7] == 1 && !cpu.halted(), "JMP to an odd address: the address error handler did not run (d7 %lx, pc %lx)",
          (unsigned long)r.d[7], (unsigned long)r.pc);
    bool vector = false;
    for (int i = 0; i < bus.n; i++) {
        const Call& c = bus.log[i];
        CHECK(c.addr != 0x1041 && c.addr != 0x1040, "JMP to an odd address: a bus cycle at %lx", (unsigned long)c.addr);
        if (c.kind == 'r' && c.size == 4 && c.addr == 12 && c.fc == m68k::FC_SUPER_DATA) vector = true;
    }
    CHECK(vector, "JMP to an odd address: vector 3 was not read as a long from $C");
}

// Instruction fetches: the aligned long word that holds the word, whatever the port width (UM 5-21 and Table 5-6,
// "Instruction" row), split by the port width as any long operand at 4n (UM 5.2.1), with FC 6. With the cache off
// (after reset, UM 4-3), a straight run of code reads each of its long words once: the second word comes from the cache
// holding register (UM 1-12, 1-13). How far ahead the CPU fetches is not compared.
void testFetchPorts() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    const int widths[] = {8, 16, 32};
    for (int width : widths) {
        bus.clear();
        bus.port[0] = width;
        setVectors(bus);
        // MOVEQ #5,D1; ADDQ.L #1,D1 (x 4): five words, three long words from CODE
        const uint16_t code[] = {0x7205, 0x5281, 0x5281, 0x5281, 0x5281};
        putCode(bus, CODE, code, 5);
        cpu.reset();
        for (int i = 0; i < 5; i++) cpu.step();
        m68k::Registers r;
        cpu.getRegisters(r);
        CHECK(r.d[1] == 9 && r.pc == CODE + 10, "code on a %d-bit port: d1 %lx pc %lx", width, (unsigned long)r.d[1],
              (unsigned long)r.pc);
        Call fetch[512];
        int n = 0;
        for (int i = 0; i < bus.n; i++)
            if (bus.log[i].addr >= CODE && bus.log[i].addr < CODE_END) fetch[n++] = bus.log[i];
        // The calls of one long word at a = 4n: portWidth() and the reads of each bus cycle
        char want[64];
        const int cycles = 32 / width, bytes = width / 8;
        uint32_t seen[64];
        int longs = 0;
        char buf[64];
        for (int i = 0; i < n;) {
            const Call& c = fetch[i];
            const uint32_t a = c.addr;
            bool ok = c.kind == 'P' && (a & 3) == 0 && i + 2 * cycles <= n;
            for (int k = 0; ok && k < cycles; k++) {
                const Call& p = fetch[i + 2 * k];
                const Call& rd = fetch[i + 2 * k + 1];
                const uint32_t at = a + (uint32_t)(k * bytes);
                ok = p.kind == 'P' && p.addr == at && p.fc == m68k::FC_SUPER_PROG && rd.kind == 'r' &&
                     rd.size == bytes && rd.addr == at && rd.fc == m68k::FC_SUPER_PROG;
            }
            if (!ok) {
                snprintf(want, sizeof want, "%d x (portWidth, read%d)", cycles, width);
                CHECK(false, "code on a %d-bit port: not an aligned long fetch (%s) at %s", width, want,
                      callText(c, buf));
                break;
            }
            for (int k = 0; k < longs; k++)
                CHECK(seen[k] != a, "code on a %d-bit port: the long word at %lx read twice", width,
                      (unsigned long)a);
            if (longs < 64) seen[longs++] = a;
            i += 2 * cycles;
        }
        // The three long words that hold the five words were all read
        for (uint32_t a = CODE; a < CODE + 12; a += 4) {
            bool found = false;
            for (int k = 0; k < longs; k++) found = found || seen[k] == a;
            CHECK(found, "code on a %d-bit port: the long word at %lx not read", width, (unsigned long)a);
        }
    }
}

// Reset: the two vectors are read as longs at 0 and 4 in supervisor program space (UM 6.1.1, 2.3.1), split by the
// port width like any operand
void testReset() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    const struct {
        int width;
        const char* calls;
    } cases[] = {
        {32, "P0 L0 P4 L4"},
        {16, "P0 W0 P2 W2 P4 W4 P6 W6"},
        {8, "P0 B0 P1 B1 P2 B2 P3 B3 P4 B4 P5 B5 P6 B6 P7 B7"},
    };
    for (const auto& c : cases) {
        bus.clear();
        bus.port[0] = c.width;
        setVectors(bus);
        const uint16_t code[] = {0x4e71};
        putCode(bus, CODE, code, 1);
        bus.n = 0;
        cpu.reset();
        Call got[512], want[64];
        int ngot = 0;
        for (int i = 0; i < bus.n; i++)
            if (bus.log[i].addr < 8) got[ngot++] = bus.log[i];
        const int nwant = expand(c.calls, 'r', 0, m68k::FC_SUPER_PROG, 0, 4, 0, want);
        char name[48];
        snprintf(name, sizeof name, "reset vectors on a %d-bit port", c.width);
        compareCalls(name, got, ngot, want, nwant);
        m68k::Registers r;
        cpu.getRegisters(r);
        CHECK(r.ssp == 0x8000 && r.pc == CODE, "%s: ssp %lx pc %lx", name, (unsigned long)r.ssp, (unsigned long)r.pc);
    }
}

// Fast pages count as 32-bit ports and are read and written without any call, portWidth() included. A bus cycle
// does not cross a 64 KB page. Until M10.2b, fast pages cover only the first 16 MB: on the 68020 a higher address
// goes to the Bus (interface).
void testFastPages() {
    static TestBus bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    struct Case {
        const char* name;
        uint16_t op;
        uint32_t a0;
        const char* calls; // offsets from a0
    };
    // Page 1 ($10000-$1FFFF) is fast. Page 0 and page 2 are on the Bus with a 32- and a 16-bit port.
    const Case cases[] = {
        {"aligned long read in a fast page", kMoveRead[2], 0x10100, ""},
        {"aligned long write in a fast page", kMoveWrite[2], 0x10100, ""},
        {"long read at 4n+1 in a fast page", kMoveRead[2], 0x10101, ""},
        {"long write at 4n+1 in a fast page", kMoveWrite[2], 0x10101, ""},
        {"long read at 4n+3 in a fast page", kMoveRead[2], 0x10103, ""},
        {"word read at 4n+3 in a fast page", kMoveRead[1], 0x10103, ""},
        // 2 bytes in the fast page up to $20000, then 2 on the Bus's 16-bit port
        {"long read from a fast page into page 2", kMoveRead[2], 0x1fffe, "P2 W2"},
        // 3 bytes in the fast page, then 1
        {"long write from a fast page into page 2", kMoveWrite[2], 0x1fffd, "P3 B3"},
        // 2 bytes on the Bus's 32-bit port up to $10000, then 2 in the fast page
        {"long read from page 0 into a fast page", kMoveRead[2], 0xfffe, "P0 W0"},
        // Changes with M10.2b, which brings fast pages above 16 MB: page 1 must then not stand for $1010000
        {"long read at $1010100 (above 16 MB)", kMoveRead[2], 0x1010100, "P0 L0"},
    };
    for (const Case& c : cases) {
        const bool write = c.op == kMoveWrite[2];
        const int size = c.op == kMoveRead[1] ? 2 : 4;
        // The same access on the Bus only (no fast page), for the cycles
        bus.clear();
        setVectors(bus);
        putCode(bus, CODE, &c.op, 1);
        cpu.clearFastPages();
        Setup su;
        su.a0 = c.a0;
        su.d1 = D1;
        const int busOnly = runOne(cpu, bus, su);

        bus.clear();
        setVectors(bus);
        putCode(bus, CODE, &c.op, 1);
        cpu.setFastPage(true, 1, bus.mem + 0x10000, bus.mem + 0x10000);
        cpu.setFastPage(false, 1, bus.mem + 0x10000, bus.mem + 0x10000);
        const int cycles = runOne(cpu, bus, su);
        cpu.clearFastPages();

        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        const int nwant = expand(c.calls, write ? 'w' : 'r', c.a0, m68k::FC_SUPER_DATA, D1, size, 0, want);
        compareCalls(c.name, got, ngot, want, nwant);
        m68k::Registers r;
        cpu.getRegisters(r);
        if (write)
            CHECK(bus.get(c.a0, 4) == D1, "%s: memory %lx", c.name, (unsigned long)bus.get(c.a0, 4));
        else
            CHECK((r.d[1] & sizeMask(size)) == bus.get(c.a0, size), "%s: d1 %lx", c.name, (unsigned long)r.d[1]);
        // A fast page is a 32-bit port: the bus cycles are those of a 32-bit port, at 3 clocks each. In the Bus-only
        // run, page 1 is on a 32-bit port too, so the number of bus cycles and the clocks are the same, also for the
        // operands that cross into or out of the fast page.
        CHECK(cycles == busOnly, "%s: %d cycles, %d with page 1 on a 32-bit port of the Bus", c.name, cycles,
              busOnly);
    }
}

// A Bus written for the 68000 works unchanged on the 68020: read32 / write32 default to two 16-bit calls, high word
// first, and the port width defaults to 32 (interface)
void testDefaults() {
    static Bus68000 bus;
    m68k::Cpu cpu(&bus);
    if (!setModel(cpu, m68k::Model::M68020)) return;
    struct Case {
        const char* name;
        uint16_t op;
        uint32_t a0;
        const char* calls; // offsets from a0 & ~3; no P: the default portWidth() makes no call
        int size;
    };
    const Case cases[] = {
        {"default read32", kMoveRead[2], PORT32 + OPERAND, "W0 W2", 4},
        {"default write32", kMoveWrite[2], PORT32 + OPERAND, "W0 W2", 4},
        {"word at 4n+1, default port width", kMoveRead[1], PORT32 + OPERAND + 1, "B1 B2", 2},
        {"long at 4n+3, default port width", kMoveRead[2], PORT32 + OPERAND + 3, "B3 W4 B6", 4},
        {"long write at 4n+1, default port width", kMoveWrite[2], PORT32 + OPERAND + 1, "B1 W2 B4", 4},
    };
    for (const Case& c : cases) {
        memset(bus.mem, 0, 16);
        for (uint32_t a = 16; a < sizeof bus.mem; a++) bus.mem[a] = pattern(a);
        setVectors(bus);
        putCode(bus, CODE, &c.op, 1);
        Setup su;
        su.a0 = c.a0;
        su.d1 = D1;
        const int cycles = runOne(cpu, bus, su);
        const bool write = c.op == kMoveWrite[2];
        const uint32_t base = c.a0 & ~3u;
        Call got[512], want[64];
        const int ngot = dataCalls(bus.log, bus.n, got);
        const int nwant = expand(c.calls, write ? 'w' : 'r', base, m68k::FC_SUPER_DATA, D1 & sizeMask(c.size), c.size,
                                 (int)(c.a0 - base), want);
        compareCalls(c.name, got, ngot, want, nwant);
        // The default port width is 32 bits: the same access on a Bus that answers 32 takes the same cycles
        {
            m68k::Bus& plain = bus;
            CHECK(plain.portWidth(c.a0, m68k::FC_SUPER_DATA) == 32, "default portWidth() %d",
                  plain.portWidth(c.a0, m68k::FC_SUPER_DATA));
            static TestBus bus32;
            m68k::Cpu cpu32(&bus32);
            if (setModel(cpu32, m68k::Model::M68020)) {
                bus32.clear();
                bus32.port[1] = 32;
                setVectors(bus32);
                putCode(bus32, CODE, &c.op, 1);
                CHECK(runOne(cpu32, bus32, su) == cycles, "%s: %d cycles, %d on a Bus with a 32-bit port", c.name,
                      cycles, runOne(cpu32, bus32, su));
            }
        }
        if (!write) {
            m68k::Registers r;
            cpu.getRegisters(r);
            const uint32_t value = (uint32_t)bus.at(c.a0) << 24 | (uint32_t)bus.at(c.a0 + 1) << 16 |
                                   (uint32_t)bus.at(c.a0 + 2) << 8 | bus.at(c.a0 + 3);
            const uint32_t want1 = c.size == 4 ? value : (D1 & 0xffff0000u) | value >> 16;
            CHECK(r.d[1] == want1, "%s: d1 %lx, want %lx", c.name, (unsigned long)r.d[1], (unsigned long)want1);
        }
    }

    // Reset with the default read32: read16 at 0, 2, 4, 6
    bus.n = 0;
    cpu.reset();
    Call got[512], want[64];
    int ngot = 0;
    for (int i = 0; i < bus.n; i++)
        if (bus.log[i].addr < 8) got[ngot++] = bus.log[i];
    const int nwant = expand("W0 W2 W4 W6", 'r', 0, m68k::FC_SUPER_PROG, 0, 4, 0, want);
    compareCalls("reset with the default read32", got, ngot, want, nwant);
}

// The 68000 and the 68010 never call read32, write32 or portWidth()
class NewFunctionsBus : public TestBus {
public:
    int newCalls = 0;
    uint32_t read32(uint32_t a, int fc) override {
        newCalls++;
        return TestBus::read32(a, fc);
    }
    void write32(uint32_t a, uint32_t v, int fc) override {
        newCalls++;
        TestBus::write32(a, v, fc);
    }
    int portWidth(uint32_t a, int fc) override {
        newCalls++;
        return TestBus::portWidth(a, fc);
    }
};

void testOldModels() {
    static NewFunctionsBus bus;
    const m68k::Model models[] = {m68k::Model::M68000, m68k::Model::M68010};
    for (m68k::Model model : models) {
        if (!m68k::Cpu::modelAvailable(model)) { // the 68010 needs YAC68K_WITH_68010
            printf("skipped: model %d is not in this build\n", (int)model);
            continue;
        }
        m68k::Cpu cpu(&bus);
        if (!setModel(cpu, model)) continue;
        for (int write = 0; write < 2; write++) {
            for (int s = 0; s < 3; s++) {
                bus.clear();
                bus.newCalls = 0;
                setVectors(bus);
                const uint16_t code[] = {write ? kMoveWrite[s] : kMoveRead[s]};
                putCode(bus, CODE, code, 1);
                Setup su;
                su.a0 = PORT8 + OPERAND; // even, so no address error on the 68000
                su.d1 = D1;
                runOne(cpu, bus, su);
                CHECK(bus.newCalls == 0, "model %d, MOVE size %d %s: %d calls of read32 / write32 / portWidth",
                      (int)model, kSizes[s], write ? "write" : "read", bus.newCalls);
                // and the long is still two words
                if (s == 2) {
                    Call got[512], want[64];
                    const int ngot = dataCalls(bus.log, bus.n, got);
                    const int nwant = expand("W0 W2", 'r', su.a0, m68k::FC_SUPER_DATA, D1, 4, 0, want);
                    char name[64];
                    snprintf(name, sizeof name, "model %d: long %s", (int)model, write ? "write" : "read");
                    // The 68000's order of the two words of a write is not this test's subject
                    if (!write) compareCalls(name, got, ngot, want, nwant);
                }
            }
        }
    }
}

// The 68EC020 puts out 24-bit addresses (UM 5.1.2), to portWidth() too; the 68020 all 32 bits
void testAddressWidth() {
    static TestBus bus;
    const struct {
        m68k::Model model;
        uint32_t a0;
        uint32_t base; // the address of the operand on the bus
        const char* calls;
    } cases[] = {
        {m68k::Model::M68EC020, 0xab010100, 0x010100, "P0 L0"},
        {m68k::Model::M68020, 0xab010100, 0xab010100, "P0 L0"},
        // 24-bit wrap within one operand: $FFFFFE-$FFFFFF, then $000000-$000001
        {m68k::Model::M68EC020, 0x00fffffe, 0, ""},
        {m68k::Model::M68020, 0xfffffffe, 0, ""},
    };
    for (const auto& c : cases) {
        for (int write = 0; write < 2; write++) {
            m68k::Cpu cpu(&bus);
            if (!setModel(cpu, c.model)) continue;
            bus.clear();
            setVectors(bus);
            const uint16_t code[] = {write ? kMoveWrite[2] : kMoveRead[2]};
            putCode(bus, CODE, code, 1);
            Setup su;
            su.a0 = c.a0;
            su.d1 = D1;
            runOne(cpu, bus, su);
            Call got[512], want[64];
            int ngot = 0;
            for (int i = 0; i < bus.n; i++)
                if (bus.log[i].addr < CODE || bus.log[i].addr >= CODE_END) got[ngot++] = bus.log[i];
            const char kind = write ? 'w' : 'r';
            int nwant;
            uint32_t value; // the long as the bus holds it
            if (c.calls[0]) {
                nwant = expand(c.calls, kind, c.base, m68k::FC_SUPER_DATA, D1, 4, 0, want);
                value = bus.get(c.base, 4);
            } else {
                const uint32_t hi = c.model == m68k::Model::M68EC020 ? 0xfffffe : 0xfffffffe;
                nwant = 0;
                want[nwant++] = Call{'P', 0, hi, 5, 0};
                want[nwant++] = Call{kind, 2, hi, 5, write ? D1 >> 16 : 0};
                want[nwant++] = Call{'P', 0, 0, 5, 0};
                want[nwant++] = Call{kind, 2, 0, 5, write ? D1 & 0xffff : 0};
                value = bus.get(hi, 2) << 16 | bus.get(0, 2);
            }
            char name[64];
            snprintf(name, sizeof name, "%s, %s at A0 %lx", c.model == m68k::Model::M68EC020 ? "68EC020" : "68020",
                     write ? "write" : "read", (unsigned long)c.a0);
            compareCalls(name, got, ngot, want, nwant);
            m68k::Registers r;
            cpu.getRegisters(r);
            if (write)
                CHECK(value == D1, "%s: memory %lx", name, (unsigned long)value);
            else
                CHECK(r.d[1] == value, "%s: d1 %lx, want %lx", name, (unsigned long)r.d[1], (unsigned long)value);
        }
    }
}

// MOVEP on the 68020: its bytes go to the 32-bit addresses (A0 with the high byte set), one bus cycle each
void testMovepAddress() {
    static TestBus bus;
    for (int write = 0; write < 2; write++) {
        m68k::Cpu cpu(&bus);
        if (!setModel(cpu, m68k::Model::M68020)) return;
        bus.clear();
        setVectors(bus);
        const uint16_t code[] = {(uint16_t)(write ? 0x0388 : 0x0308), 0x0000}; // MOVEP.W D1,0(A0) / 0(A0),D1
        putCode(bus, CODE, code, 2);
        Setup su;
        su.a0 = 0xab010100;
        su.d1 = 0x1234;
        runOne(cpu, bus, su);
        int n = 0;
        for (int i = 0; i < bus.n; i++) {
            const Call& c = bus.log[i];
            if (c.kind == 'P' || (c.addr >= CODE && c.addr < CODE_END)) continue;
            CHECK(c.kind == (write ? 'w' : 'r') && c.size == 1 && c.addr == 0xab010100u + 2 * (uint32_t)n,
                  "MOVEP %s: call %d at %lx", write ? "write" : "read", n, (unsigned long)c.addr);
            n++;
        }
        CHECK(n == 2, "MOVEP %s: %d byte cycles", write ? "write" : "read", n);
    }
}

} // namespace

int main() {
    testTable56Consistent();
    testTable56();
    testUserFc();
    testOtherPortWidths();
    testOperandAcrossPorts();
    testWriteOrder();
    testAddxPredecrement();
    testPcRelative();
    testOddInstruction();
    testFetchPorts();
    testReset();
    testFastPages();
    testDefaults();
    testOldModels();
    testAddressWidth();
    testMovepAddress();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("m68020 bus test: ok\n");
    return 0;
}
