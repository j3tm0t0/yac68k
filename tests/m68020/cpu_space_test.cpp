// MC68020: CPU space cycles (function code 7) get no wait states from the bus classes of the extension block.
//
// The classes (Cpu::setBusClass(), Cpu::setPageClass()) give wait states to the pages of the memory, that is the
// program and data spaces. CPU space is not memory (MC68020 User's Manual, 5.4, page 5-44, and figure 5-31 on page
// 5-45: the address bus then carries a CPU space type and its fields), so MOVES with SFC / DFC = 7
// (Bus::cpuSpaceRead() / cpuSpaceWrite()) and the breakpoint acknowledge cycle of BKPT (UM 5.4.2, page 5-50) cost the
// same with or without waits in the class of the page that their address would fall into.
//
// Code and stack are on page 1 (class 0, no waits); every other page is in class 1, whose waits are switched on and
// off. A MOVE from page 2 shows that the waits of class 1 do apply to memory.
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

const uint32_t CODE = 0x10000, STACK = 0x18000, DATA = 0x20100;
const uint32_t SPACE_VALUE = 0x11223344; // what cpuSpaceRead() answers to MOVES
const uint16_t NOP = 0x4e71;

struct Call {
    char kind; // r / w memory, R / W CPU space
    int size;  // bytes
    uint32_t addr;
    int fc; // memory only
};

// 256 KB, mirrored over the whole space; 32-bit ports. CPU space answers every address.
class TestBus : public m68k::Bus {
public:
    uint8_t mem[0x40000];
    Call log[256];
    int n = 0;

    void clear() {
        memset(mem, 0, sizeof mem);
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
    void add(char kind, int size, uint32_t addr, int fc) {
        if (n < 256) log[n++] = Call{kind, size, addr, fc};
    }
    uint8_t read8(uint32_t a, int fc) override {
        add('r', 1, a, fc);
        return at(a);
    }
    uint16_t read16(uint32_t a, int fc) override {
        add('r', 2, a, fc);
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
        put32(a, v);
    }
    int portWidth(uint32_t, int) override { return 32; }
    bool cpuSpaceRead(uint32_t addr, int size, uint32_t& value) override {
        add('R', size, addr, 7);
        // BKPT's acknowledge (size 2 at n << 2, n 0..7): answer with a NOP to run in its place
        value = size == 2 && addr < 0x20 && (addr & 3) == 0 ? NOP : SPACE_VALUE;
        return true;
    }
    bool cpuSpaceWrite(uint32_t addr, int size, uint32_t value) override {
        (void)value;
        add('W', size, addr, 7);
        return true;
    }
};

struct Case {
    const char* name;
    uint16_t op[2];
    int words;
    uint32_t a0;
    char kind; // the CPU space call expected: R or W ('r' for the memory check)
    int size;
    uint32_t addr;
};

struct Result {
    int cycles;
    int spaceCalls; // calls to cpuSpaceRead() / cpuSpaceWrite() with the expected size and address
    int otherAt;    // memory calls at the CPU space address (none expected)
    uint32_t d1;
};

alignas(void*) unsigned char extMem[m68k::Cpu::extensionSize(0)];

// One instruction at CODE, with all pages but page 1 in class 1 (with or without waits)
void runCase(TestBus& bus, const Case& c, bool waits, Result& res) {
    m68k::Cpu cpu(&bus);
    if (!cpu.setModel(m68k::Model::M68020)) {
        printf("FAIL: no MC68020 in this build\n");
        failures++;
        res = Result{0, 0, 0, 0};
        return;
    }
    bus.clear();
    bus.put32(0, STACK);
    bus.put32(4, CODE);
    for (uint32_t a = CODE; a < CODE + 0x100; a += 2) bus.put16(a, NOP);
    for (int i = 0; i < c.words; i++) bus.put16(CODE + 2 * (uint32_t)i, c.op[i]);
    bus.put32(DATA, 0xa1b2c3d4);
    cpu.reset();

    CHECK(cpu.setExtension(extMem, sizeof extMem), "setExtension()");
    m68k::BusClass cls;
    if (waits) {
        cls.waits.read8 = 3;
        cls.waits.read16 = 5;
        cls.waits.read32 = 7;
        cls.waits.write8 = 11;
        cls.waits.write16 = 13;
        cls.waits.write32 = 17;
    }
    CHECK(cpu.setBusClass(1, cls) && cpu.setPageClass(0, 1, 1) && cpu.setPageClass(2, 65534, 1), "class 1");

    m68k::Registers r;
    cpu.getRegisters(r);
    r.a[0] = c.a0;
    r.d[1] = 0x55667788;
    r.sr = 0x2700;
    cpu.setRegisters(r);
    m68k::ControlRegisters cr;
    cpu.getControlRegisters(cr);
    cr.sfc = 7;
    cr.dfc = 7;
    CHECK(cpu.setControlRegisters(cr), "SFC / DFC = 7");

    bus.n = 0;
    res.cycles = cpu.step();
    cpu.getRegisters(r);
    res.d1 = r.d[1];
    res.spaceCalls = 0;
    res.otherAt = 0;
    for (int i = 0; i < bus.n; i++) {
        const Call& k = bus.log[i];
        if (k.kind == c.kind && k.size == c.size && k.addr == c.addr) res.spaceCalls++;
        if ((k.kind == 'r' || k.kind == 'w') && k.addr == c.addr && c.kind != 'r') res.otherAt++;
    }
}

void testNoWaits() {
    static TestBus bus;
    // MOVES <ea>,Rn: 0000 1110 ss 010 000 (A0), then the register word (PRM 6-24, 6-25): bit 11 = 1 writes <ea>
    const Case cases[] = {
        {"MOVES.B (A0),D1", {0x0e10, 0x1000}, 2, DATA, 'R', 1, DATA},
        {"MOVES.W (A0),D1", {0x0e50, 0x1000}, 2, DATA, 'R', 2, DATA},
        {"MOVES.L (A0),D1", {0x0e90, 0x1000}, 2, DATA, 'R', 4, DATA},
        {"MOVES.B D1,(A0)", {0x0e10, 0x1800}, 2, DATA, 'W', 1, DATA},
        {"MOVES.W D1,(A0)", {0x0e50, 0x1800}, 2, DATA, 'W', 2, DATA},
        {"MOVES.L D1,(A0)", {0x0e90, 0x1800}, 2, DATA, 'W', 4, DATA},
        // An odd address and one on page 0
        {"MOVES.L (A0),D1 at an odd address", {0x0e90, 0x1000}, 2, DATA + 1, 'R', 4, DATA + 1},
        {"MOVES.W D1,(A0) on page 0", {0x0e50, 0x1800}, 2, 0x100, 'W', 2, 0x100},
        // BKPT #n: the acknowledge reads CPU space at n << 2 (UM 5.4.2, figure 5-31), on page 0
        {"BKPT #3", {0x484b, 0}, 1, 0, 'R', 2, 3 << 2},
        {"BKPT #7", {0x484f, 0}, 1, 0, 'R', 2, 7 << 2},
    };
    for (const Case& c : cases) {
        static Result plain, slow;
        runCase(bus, c, false, plain);
        runCase(bus, c, true, slow);
        CHECK(plain.spaceCalls == 1 && slow.spaceCalls == 1, "%s: %d and %d CPU space calls of size %d at $%lx",
              c.name, plain.spaceCalls, slow.spaceCalls, c.size, (unsigned long)c.addr);
        CHECK(plain.otherAt == 0 && slow.otherAt == 0, "%s: a memory access at the CPU space address", c.name);
        CHECK(slow.cycles == plain.cycles, "%s: %d cycles with waits in the class of the page, %d without", c.name,
              slow.cycles, plain.cycles);
    }
    // The MOVES reads put the value in D1
    {
        static Result res;
        runCase(bus, cases[2], true, res);
        CHECK(res.d1 == SPACE_VALUE, "MOVES.L (A0),D1: d1 %lx", (unsigned long)res.d1);
        runCase(bus, cases[1], true, res);
        CHECK(res.d1 == (0x55660000 | (SPACE_VALUE & 0xffff)), "MOVES.W (A0),D1: d1 %lx", (unsigned long)res.d1);
    }
}

// The classes do apply to memory: MOVE.L (A0),D1 from page 2 costs the read32 wait of class 1
void testMemoryHasWaits() {
    static TestBus bus;
    static Result plain, slow;
    const Case c = {"MOVE.L (A0),D1", {0x2210, 0}, 1, DATA, 'r', 4, DATA};
    runCase(bus, c, false, plain);
    runCase(bus, c, true, slow);
    CHECK(plain.spaceCalls == 1 && slow.spaceCalls == 1, "MOVE.L (A0),D1: not one read32 at $%lx",
          (unsigned long)DATA);
    CHECK(slow.cycles - plain.cycles == 7, "MOVE.L (A0),D1: %d wait cycles, want 7 (read32 of class 1)",
          slow.cycles - plain.cycles);
    CHECK(slow.d1 == 0xa1b2c3d4, "MOVE.L (A0),D1: d1 %lx", (unsigned long)slow.d1);
}

} // namespace

int main() {
    testNoWaits();
    testMemoryHasWaits();
    if (failures) {
        printf("%d failures\n", failures);
        return 1;
    }
    printf("m68020 CPU space test: ok\n");
    return 0;
}
