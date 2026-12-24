// Random programs on two MC68060s: one with the caches off, the other with random bits in the CACR and random cache
// modes, which change while it runs, and with bus errors at random bus cycles. After each instruction the registers
// have to be the same, and at the end, after CPUSHA, the memory. Between them a device uses the memory, with
// cacheSnoopRead() and cacheSnoopWrite(). So the reference for the caches and the write buffers is the core without
// them. It says nothing about the result of an instruction, nor about which bus cycles there are: that is in
// cache_test.cpp, with literal values.
//
// After an access error the frame tells what to do (M68060 User's Manual 8-25 to 8-28): with SBE or PBE the test
// writes what was lost, and the program goes on; otherwise the instruction starts again. Two cases end a program: a
// misaligned read-modify-write whose write failed in a later bus cycle, and lost data that may have been read again.
//
// Arguments: the number of programs, and the first one
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

uint32_t seed = 1;
uint32_t rnd() {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}
uint32_t rnd(uint32_t n) { return (rnd() >> 8) % n; }

const uint32_t kStack = 0x30000, kCode = 0x1000, kHandler = 0x800, kPush = 0x700, kInvalidate = 0x710;
const uint32_t kData = 0x20000, kDataEnd = 0x25000, kSecond = 0x01000000; // the data is also at kSecond + kData
const uint32_t kHalf = 0x100000;
// Two pages with their own cache modes, next to each other only in the logical addresses. The MMU of the CPU with the
// caches translates them, with tables in memory that nothing else uses; for the other CPU, without an MMU, the Bus does
const uint32_t kPaged = 0x02000000, kPage = 0x1000, kTables = 0x10000, kTablesEnd = 0x10800;
const uint32_t kPhysical[2] = {kSecond + kData + 0x1000, kData + 0x3000};
const uint32_t kMa = 1u << 27, kWrite = 1u << 23, kPbe = 1u << 14, kSbe = 1u << 13, kRe = 1u << 5, kWe = 1u << 4;

struct Bus : public m68k::Bus {
    uint8_t ram[2 * kHalf];
    m68k::Cpu* cpu = nullptr;
    uint32_t countdown = 0; // to the bus cycle that fails, if not 0
    bool failed = false, failedWrite = false;
    uint32_t failedAddr = 0;
    int failedSize = 0;

    static uint32_t index(uint32_t a) {
        if (a >= kPaged && a < kPaged + 2 * kPage) a = kPhysical[(a - kPaged) / kPage] + a % kPage;
        return (a & (kHalf - 1)) | ((a >> 24 & 1) ? kHalf : 0);
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[index(a + (uint32_t)i)];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[index(a + (uint32_t)i)] = (uint8_t)v;
    }
    // A long word that is written fails only as the last one of a line: of a line whose write ends early, the test
    // could not know the rest
    void cycle(uint32_t a, int size, int fc, bool write) {
        if (!countdown || (fc & 3) == 2 || (a >= kTables && a < kTablesEnd)) return;
        if ((write && size == 4 && (a & 12) != 12) || --countdown) return;
        failed = true;
        failedWrite = write;
        failedAddr = a;
        failedSize = size;
        cpu->busError(a, write, fc);
    }
    uint32_t in(uint32_t a, int size, int fc) {
        cycle(a, size, fc, false);
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        cycle(a, size, fc, true);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

struct Machine {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;

    Machine() : cpu(&bus) { bus.cpu = &cpu; }
    bool start() { return cpu.set68060(&unit, &fpu) && cpu.setModel(m68k::Model::M68060); }
    m68k::Registers registers() const {
        m68k::Registers r;
        cpu.getRegisters(r);
        return r;
    }
    // One instruction at pc, then back to the registers of before
    void call(uint32_t pc) {
        const m68k::Registers old = registers();
        jump(old, pc);
        cpu.step();
        jump(old, old.pc);
    }
    void jump(m68k::Registers r, uint32_t pc) {
        r.pc = pc;
        r.prefetch[0] = (uint16_t)bus.get(pc, 2);
        r.prefetch[1] = (uint16_t)bus.get(pc + 2, 2);
        cpu.setRegisters(r);
    }
};

Machine plain, cached;

struct Counts {
    unsigned long complete = 0, push = 0, store = 0, restart = 0, unnoticed = 0, ended = 0, device = 0, refused = 0;
} n;

uint32_t codeEnd;
void word(uint32_t v) {
    plain.bus.put(codeEnd, 2, v);
    codeEnd += 2;
}
void lea(uint32_t an, uint32_t address) {
    word(0x41f9 | an << 9);
    word(address >> 16);
    word(address);
}
// Few lines of the same sets, in two pages with their own cache modes
uint32_t address() { return (rnd(2) ? kSecond : 0) + kData + rnd(8) * 0x800 + 0x100 + rnd(64); }

// The same for operands: some of them on both of the two pages, or near their border
uint32_t operand() { return rnd(4) ? address() : kPaged + kPage - 12 + rnd(16); }

void instruction() {
    static const uint32_t kMove[3] = {0x1000, 0x3000, 0x2000}; // .B, .W, .L
    const uint32_t an = 1 + rnd(3), am = 1 + rnd(3), d = rnd(8), size = rnd(3);
    lea(an, operand());
    switch (rnd(16)) {
    case 0: word(kMove[size] | 0x0080 | an << 9 | d); break; // MOVE Dd,(An)
    case 1: word(kMove[size] | 0x0010 | d << 9 | an); break; // MOVE (An),Dd
    case 2: word(0xd110 | size << 6 | d << 9 | an); break;   // ADD Dd,(An)
    case 3: word(0x48d0 | rnd(2) << 6 | an), word(rnd() & 0xff); break; // MOVEM Dn,(An)
    case 4: word(0x4c90 | rnd(2) << 6 | an), word(rnd() & 0xff); break; // MOVEM (An),Dn
    case 5: word(0xefd0 | an), word(d << 12 | rnd(0x800)); break;       // BFINS Dd,(An){o:w}
    case 6: word(0x4ad0 | an); break;                                   // TAS (An)
    case 7: // CAS.L Dx,Dd,(An), aligned
        lea(an, kData + 0x100 + rnd(8) * 0x800 + rnd(16) * 4);
        word(0x0ed0 | an), word(d << 6 | rnd(8));
        break;
    case 8: // MOVE16 (An)+,(Am)+. An aligned destination, as a line that is written in part is not possible
        lea(am, address() & ~15u);
        word(0xf620 | an), word(0x8000 | am << 12);
        break;
    case 9: // MOVE (An)+,(Am)+
        if (am != an) lea(am, operand());
        word(kMove[size] | 0x00d8 | am << 9 | an);
        break;
    case 10: word(0xf478); break;                                    // CPUSHA DC
    case 11: word(0xf468 | an); break;                               // CPUSHL DC,(An)
    case 12: word(0xf470 | an); break;                               // CPUSHP DC,(An)
    case 13: word(0x2f10 | an), word(0x201f | d << 9); break;        // MOVE.L (An),-(SP); MOVE.L (SP)+,Dd
    case 14: word(0xe9d0 | an), word(d << 12 | rnd(0x800)); break;   // BFEXTU (An){o:w},Dd
    default: word(0x4298 | an); break;                               // CLR.L (An)+
    }
}

// The table search for the two pages, with their cache modes. U and M are set, so that it writes nothing
bool map(uint32_t mode0, uint32_t mode1) {
    Bus& bus = cached.bus;
    bus.put(kTables + 4 * (kPaged >> 25), 4, (kTables + 0x200) | 0xb);
    bus.put(kTables + 0x200, 4, (kTables + 0x400) | 0xb);
    bus.put(kTables + 0x400, 4, kPhysical[0] | mode0 << 5 | 0x19);
    bus.put(kTables + 0x404, 4, kPhysical[1] | mode1 << 5 | 0x19);
    m68k::Mmu060Registers m;
    cached.cpu.getMmu060Registers(m);
    m.tc = 0x8000;
    m.urp = m.srp = kTables;
    m.itt0 = m.dtt0 = 0x0000c000;
    m.dtt1 = 0x0100c000;
    return cached.cpu.setMmu060Registers(m); // flushes the ATCs
}

// NAD, ESB, DPI and NAI, and the cache modes of the two halves and the two pages. The fixed bits need CPUSHA before a
// change
bool changeModes(uint32_t fixed) {
    m68k::ControlRegisters c;
    cached.cpu.getControlRegisters(c);
    c.cacr = fixed | (rnd() & 0x70004000);
    const bool ok = cached.cpu.setControlRegisters(c);
    if (!map(rnd(4), rnd(4))) return false;
    m68k::Mmu060Registers m;
    cached.cpu.getMmu060Registers(m);
    m.dtt0 = 0x0000c000 | rnd(4) << 5;
    m.dtt1 = 0x0100c000 | rnd(4) << 5;
    return cached.cpu.setMmu060Registers(m) && ok;
}

// The handler of the access error: true if the program can go on. why is set for a wrong frame
bool handle(uint32_t instr, uint32_t next, const char*& why) {
    Bus& bus = cached.bus;
    // The frame may be in the data cache, and with DPI its line stays valid: then the line has no part of the lost data
    cached.call(kPush);
    cached.call(kInvalidate);
    const uint32_t sp = cached.registers().ssp, pc = bus.get(sp + 2, 4), fslw = bus.get(sp + 12, 4);
    const uint32_t op = bus.get(instr, 2);
    const bool late = (fslw & (kSbe | kPbe)) != 0;
    if (bus.get(sp + 6, 2) != 0x4008) why = "format and vector";
    else if (!bus.failed) why = "an access error without a bus error";
    else if (late && !bus.failedWrite) why = "SBE or PBE for a read";
    else if (pc != (late ? next : instr)) why = "PC in the frame";
    else if (!late && (fslw & (kRe | kWe)) != (bus.failedWrite ? kWe : kRe)) why = "RE, WE";
    if (why) return false;
    (fslw & kPbe ? n.push : late ? n.store : n.restart)++;
    if (!late) {
        if ((fslw & kMa) && (fslw & kWrite) && (fslw & kWe)) return false; // not recoverable
        cached.cpu.step(); // RTE
        cached.cpu.step(); // the instruction again
        return true;
    }
    // The line of a push that failed is not dirty any more. An access of the same instruction that does not use the
    // cache can have read the old data from memory: on a cache-inhibited page, and TAS and CAS
    m68k::Mmu060Registers m;
    cached.cpu.getMmu060Registers(m);
    const uint32_t modes = m.dtt0 | m.dtt1 | bus.get(kTables + 0x400, 4) | bus.get(kTables + 0x404, 4);
    const bool bypass = (modes & 0x40) || (op & 0xfff8) == 0x4ad0 || (op & 0xfff8) == 0x0ed0;
    if ((fslw & kPbe) && (op & 0xff00) != 0xf400 && bypass) return false;
    // Not the value of the failed bus cycle: after a push, the instruction itself can have written there
    bus.put(bus.failedAddr, bus.failedSize, plain.bus.get(bus.failedAddr, bus.failedSize));
    cached.cpu.step(); // RTE
    return true;
}

const char* compare(const m68k::Registers& a, const m68k::Registers& b) {
    for (int i = 0; i < 8; i++)
        if (a.d[i] != b.d[i]) return "Dn";
    for (int i = 0; i < 7; i++)
        if (a.a[i] != b.a[i]) return "An";
    return a.pc != b.pc ? "PC" : a.sr != b.sr ? "SR" : a.ssp != b.ssp ? "SSP" : nullptr;
}

// A device reads or writes some of the data between two instructions. After a bus error it does nothing
const char* device(bool errors) {
    const uint32_t a = address(), length = rnd(3) ? 1 + rnd(64) : 1 + rnd(0x1000); // often all 64 set numbers
    const bool write = rnd(2) != 0;
    Bus& bus = cached.bus;
    bus.failed = false;
    bus.countdown = errors && rnd(2) == 0 ? 1 : 0;
    const bool ok = write ? cached.cpu.cacheSnoopWrite(a, length) : cached.cpu.cacheSnoopRead(a, length);
    bus.countdown = 0;
    if (ok == bus.failed) return "the result of a snoop function";
    if (!ok) {
        n.refused++;
        return nullptr;
    }
    n.device++;
    for (uint32_t i = 0; i < length; i++) {
        if (write) {
            const uint32_t v = rnd();
            plain.bus.put(a + i, 1, v);
            bus.put(a + i, 1, v);
        } else if (bus.get(a + i, 1) != plain.bus.get(a + i, 1)) {
            return "what a device reads after cacheSnoopRead()";
        }
    }
    return nullptr;
}

// Null, or what is wrong
const char* program(uint32_t number, uint32_t& instr) {
    Bus& bus = plain.bus;
    seed = number * 2654435761u + 1;
    if (!seed) seed = 1;
    memset(bus.ram, 0, sizeof bus.ram);
    for (uint32_t a = kData; a < kDataEnd; a += 4) bus.put(a, 4, rnd()), bus.put(kSecond + a, 4, rnd());
    bus.put(0, 4, kStack);
    bus.put(4, 4, kCode);
    bus.put(8, 4, kHandler);
    bus.put(kHandler, 2, 0x4e73);
    bus.put(kPush, 4, 0xf4f84e71);       // CPUSHA BC
    bus.put(kInvalidate, 4, 0xf4d84e71); // CINVA BC
    codeEnd = kCode;
    for (int i = 0; i < 120; i++) instruction();
    const uint32_t end = codeEnd;
    for (int i = 0; i < 3; i++) word(0x4e71);
    memcpy(cached.bus.ram, bus.ram, sizeof bus.ram);

    plain.cpu.reset();
    cached.cpu.reset();
    static m68k::CpuState state; // a reset leaves the lines, loadState() does not
    cached.cpu.saveState(state);
    if (!cached.cpu.loadState(state)) return "loadState()";
    cached.cpu.setRegisters(plain.registers());
    // EDC (mostly), FOC, EIC and FIC
    const uint32_t fixed = (rnd(8) ? 0x80000000 : 0) | (rnd() & 0x0800a000);
    const bool errors = rnd(3) != 0;
    if (!changeModes(fixed)) return "changeModes()";
    while ((instr = plain.registers().pc) < end) {
        if (rnd(6) == 0 && !changeModes(fixed)) return "changeModes()";
        if (rnd(8) == 0)
            if (const char* why = device(errors)) return why;
        plain.cpu.step();
        const m68k::Registers want = plain.registers();
        cached.bus.failed = false;
        cached.bus.countdown = errors && rnd(3) == 0 ? 1 + rnd(8) : 0;
        cached.cpu.step();
        cached.bus.countdown = 0;
        if (cached.cpu.halted()) return "halted";
        if (cached.registers().pc == kHandler) {
            const char* why = nullptr;
            if (!handle(instr, want.pc, why)) {
                n.ended += !why;
                return why;
            }
        } else if (cached.bus.failed) { // a long word of a line that the operand does not need
            if (cached.bus.failedWrite) return "a bus error of a write without an access error";
            n.unnoticed++;
        }
        if (const char* why = compare(want, cached.registers())) return why;
    }
    cached.call(kPush);
    if (cached.cpu.hasDirtyCacheLines()) return "dirty lines after CPUSHA";
    for (uint32_t a = kData; a < kDataEnd; a++) {
        if (bus.ram[a] != cached.bus.ram[a] || bus.ram[kHalf + a] != cached.bus.ram[kHalf + a]) return "memory";
    }
    n.complete++;
    return nullptr;
}

} // namespace

int main(int argc, char** argv) {
    const uint32_t programs = argc > 1 ? (uint32_t)atol(argv[1]) : 1500, first = argc > 2 ? (uint32_t)atol(argv[2]) : 1;
    int failures = 0;
    if (!plain.start() || !cached.start()) return printf("no 68060\n"), 1;
    for (uint32_t i = first; i < first + programs && failures < 8; i++) {
        uint32_t instr = 0;
        if (const char* why = program(i, instr)) {
            printf("  program %lu, instruction at %lx: %s\n", (unsigned long)i, (unsigned long)instr, why);
            failures++;
        }
    }
    printf("  %lu programs to the end, %lu ended early; access errors: %lu PBE, %lu SBE, %lu restarts; %lu bus errors "
           "that no operand needed; a device: %lu accesses, %lu refused\n",
           n.complete, n.ended, n.push, n.store, n.restart, n.unnoticed, n.device, n.refused);
    if (argc == 1 && (n.complete < 500 || n.push < 100 || n.store < 500 || n.restart < 3000 || n.refused < 50)) {
        printf("  too few of a kind\n");
        failures++;
    }
    printf("m68060 cache_random_test: %s\n", failures ? "FAIL" : "OK");
    return failures != 0;
}
