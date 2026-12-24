// The machine of the MC68030's bus fault tests (fault_test.cpp, continuation_test.cpp): a Bus that logs every call and
// can fail one, address translation where no logical address is its physical one, and the fields of the frames.
//
// Sources: the MC68030 User's Manual (UM30), 8-7 to 8-9, 8-25 to 8-34 (frames $A and $B, the special status word),
// 7-6 and 7-83 (sizes, bus errors), 9-14 to 9-19 (MMU faults), and the public interface in yac68k/m68k.h.
#pragma once

#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <vector>

#include "yac68k/m68k.h"

namespace fault030 {

inline int& failures() {
    static int n = 0;
    return n;
}
inline bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures() <= 200) printf("  %s: %s: got %lx, want %lx\n", name, what, got, want);
    return false;
}
inline bool expect(const char* name, const char* what, bool ok) {
    if (ok) return true;
    if (++failures() <= 200) printf("  %s: %s\n", name, what);
    return false;
}

// Physical memory is 1 MB at PHY. With the MMU on, the program sees it at LOG, in pages of 4 KB; an access anywhere
// else is a stray one. All other constants are offsets in that megabyte
const uint32_t PHY = 0x00200000, LOG = 0x40800000, SIZE = 0x100000, PAGE = 0x1000;
const uint32_t PRIME = 0x1f00, CODE = 0x4000;
const uint32_t D32 = 0x10000, D16 = 0x20000, D8 = 0x30000; // data at a 32-, 16- and 8-bit port
const uint32_t SUPER_STACK = 0x40800, USER_STACK = 0x44800, MASTER_STACK = 0x48800;
const uint32_t TABLES = 0xf0000, PTES = 0xf1000; // root table and page descriptors
const uint16_t NOP = 0x4e71, RTE = 0x4e73;
enum { BUS_ERROR = 2, ADDRESS_ERROR = 3, TRACE = 9, FORMAT_ERROR = 14, TRAP0 = 32 };
inline uint32_t handler(int vector) { return 0x2000 + 0x10 * (uint32_t)vector; }

// The frames (UM30 8-34) and the special status word (8-28)
const uint32_t FORMAT = 6, SSW = 0xa, STAGE_C = 0xc, STAGE_B = 0xe, FAULT = 0x10, DOB = 0x18, STAGE_B_ADDRESS = 0x24,
               DIB = 0x2c, VERSION = 0x36;
const uint16_t FC = 0x8000, FB = 0x4000, RC = 0x2000, RB = 0x1000, DF = 0x0100, RM = 0x0080, RW = 0x0040;
// SIZE: 01 a byte, 10 a word, 11 three bytes, 00 a long word (UM30 table 7-2)
inline int sizeField(int bytes) { return (bytes & 3) << 4; }
inline int sizeOf(uint16_t ssw) { return ssw >> 4 & 3 ? ssw >> 4 & 3 : 4; }

struct Call {
    uint32_t addr; // offset in the megabyte
    int size;
    bool write;
    int fc;
    uint32_t value;
    bool lock, failed;
    bool table() const { return addr >= TABLES; }
    bool fetch() const { return !write && (fc & 3) == 2; }
    bool operator==(const Call& o) const {
        return addr == o.addr && size == o.size && write == o.write && fc == o.fc && value == o.value && lock == o.lock;
    }
};

class Mem : public m68k::Bus {
public:
    m68k::Cpu* cpu = nullptr;
    std::vector<uint8_t> m, image;
    std::vector<uint32_t> changed; // the bytes changed since restore(), in m
    std::vector<Call> log;
    int failAt = -1; // this call fails, once
    // The calls that touch one of these bytes fail while failTimes is not 0. failKind: 'r', 'w' or 0 for both
    uint32_t failFrom = 0, failBytes = 0;
    int failTimes = 0;
    char failKind = 0;
    uint32_t failFetch = 0; // the next instruction fetch that has this byte fails, once. 0: none
    bool locked = false, wide = false; // wide: every port has 32 bits
    int stray = 0;
    uint32_t cpuSpace = 0;

    Mem() : m(SIZE), image(SIZE) {}
    void restore() {
        for (uint32_t a : changed) m[a] = image[a];
        changed.clear();
        log.clear();
        failAt = -1;
        failTimes = 0;
        failKind = 0;
        failFetch = 0;
        locked = false;
        stray = 0;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) {
            const uint32_t b = (a + (uint32_t)i) & (SIZE - 1);
            m[b] = (uint8_t)(v >> (8 * (size - 1 - i)));
            changed.push_back(b);
        }
    }
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & (SIZE - 1)];
        return v;
    }
    int count() const { return (int)log.size(); }
    bool fails(uint32_t a, int size, bool write, int fc) {
        if (count() == failAt) {
            failAt = -1;
            return true;
        }
        if (failFetch && !write && (fc & 3) == 2 && failFetch - a < (uint32_t)size) {
            failFetch = 0;
            return true;
        }
        if (!failTimes || (failKind && failKind != (write ? 'w' : 'r'))) return false;
        if (a + (uint32_t)size <= failFrom || a >= failFrom + failBytes) return false;
        if (failTimes > 0) failTimes--;
        return true;
    }
    uint32_t cycle(uint32_t address, int size, bool write, uint32_t value, int fc) {
        const uint32_t a = address - PHY;
        if (a >= SIZE) {
            stray++;
            return 0;
        }
        const bool failed = fails(a, size, write, fc);
        if (!write) value = get(a, size);
        log.push_back(Call{a, size, write, fc, value, locked, failed});
        if (failed) cpu->busError(address, write, fc);
        if (write) put(a, size, value);
        return value;
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)cycle(a, 1, false, 0, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)cycle(a, 2, false, 0, fc); }
    uint32_t read32(uint32_t a, int fc) override { return cycle(a, 4, false, 0, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { cycle(a, 1, true, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { cycle(a, 2, true, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { cycle(a, 4, true, v, fc); }
    int portWidth(uint32_t a, int) override {
        a -= PHY;
        if (wide) return 32;
        return a >= D16 && a < D16 + 0x10000 ? 16 : a >= D8 && a < D8 + 0x10000 ? 8 : 32;
    }
    void busLock(bool on) override { locked = on; }
    bool cpuSpaceRead(uint32_t a, int, uint32_t&) override {
        cpuSpace = a;
        return false;
    }
};

struct Config {
    const char* name;
    m68k::Model model;
    bool mmu, cold, caches, burst;
};

struct Machine {
    Mem mem;
    m68k::Cpu cpu;
    alignas(void*) unsigned char ext[m68k::Cpu::extensionSize(0)];
    Config config;
    size_t lastStep = 0; // the calls before the last step of run()
    bool ok;

    Machine() : cpu(&mem), config(), ok(cpu.setModel(m68k::Model::M68030)) { mem.cpu = &cpu; }

    uint32_t base() const { return config.mmu ? LOG : PHY; }
    uint32_t offset(uint32_t logical) const { return logical - base(); }

    // Everything that does not change from run to run: vectors, handlers that are an RTE, NOPs, data, tables
    void setup(const Config& c) {
        config = c;
        ok = cpu.setModel(c.model);
        if (!ok) return;
        mem.changed.clear();
        for (uint32_t a = 0; a < SIZE; a += 2) mem.put(a, 2, NOP);
        for (int v = 0; v < 256; v++) mem.put((uint32_t)v * 4, 4, base() + handler(v));
        for (int v = 2; v < 256; v++) mem.put(handler(v), 2, RTE);
        for (uint32_t area = D32; area <= D8; area += 0x10000)
            for (uint32_t i = 0; i < 0x2000; i++) mem.put(area + i, 1, (i * 7 + (i >> 8) + 0x13) & 0xff);
        for (uint32_t i = 0; i < 0x2000; i += 4) mem.put(TABLES + i, 4, 0);
        mem.put(TABLES + (LOG >> 22) * 4, 4, (PHY + PTES) | 2); // a table of short descriptors
        for (uint32_t i = 0; i < SIZE / PAGE; i++) mem.put(PTES + i * 4, 4, (PHY + i * PAGE) | 1);
        mem.image = mem.m;
        mem.changed.clear();
        cpu.setExtension(ext, sizeof ext);
        m68k::BusClass b;
        b.portWidth = 32;
        b.termination = 2;
        cpu.setBusClass(1, b);
        if (c.burst) { // the pages of CODE and D32
            cpu.setPageClass(PHY >> 16, 2, 1);
        }
    }
    void setDescriptor(uint32_t offset, uint32_t bits) {
        mem.put(PTES + offset / PAGE * 4, 4, (PHY + offset / PAGE * PAGE) | bits);
    }
    // Loads the MMU's registers, which flushes the ATC
    void flush() {
        if (config.model == m68k::Model::M68EC030) return;
        m68k::MmuRegisters r;
        cpu.getMmuRegisters(r);
        r.crp = (uint64_t)0x7fff0002 << 32 | (PHY + TABLES);
        r.srp = r.crp;
        r.tc = config.mmu ? 0x80c0aa00u : 0; // pages of 4 KB, two levels of 10 bits
        r.tt0 = r.tt1 = 0;
        expect("setMmuRegisters()", "refused", cpu.setMmuRegisters(r));
    }
    void setControl(uint32_t clear = 0x808) { // CD and CI
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.vbr = base();
        c.sfc = c.dfc = 1;
        c.caar = 0;
        c.cacr = clear | (config.caches ? 0x2101u : 0) | (config.burst ? 0x1010u : 0); // WA, ED, EI; DBE, IBE
        expect("setControlRegisters()", "refused", cpu.setControlRegisters(c));
    }
    // PLOADW of a page, for one function code
    void load(uint32_t offset, int fc) {
        mem.put(PRIME, 2, 0xf010);
        mem.put(PRIME + 2, 2, 0x2010 | (uint32_t)fc);
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        r.a[0] = base() + offset;
        r.ssp = base() + SUPER_STACK;
        r.usp = base() + USER_STACK;
        r.sr = 0x2700;
        r.pc = base() + PRIME;
        cpu.setRegisters(r);
        cpu.step();
    }
    void setRegisters(m68k::Registers r) {
        r.prefetch[0] = (uint16_t)mem.get(offset(r.pc), 2);
        r.prefetch[1] = (uint16_t)mem.get(offset(r.pc) + 2, 2);
        cpu.setRegisters(r);
    }
    m68k::Registers registers() const {
        m68k::Registers r;
        cpu.getRegisters(r);
        return r;
    }
    uint32_t pc() const { return offset(registers().pc); }
    uint32_t ssp() const { return offset(registers().ssp); }
    // The state before a program: caches empty; the ATC empty (cold) or with every page that the program and the
    // exception use. The registers are r
    void start(const m68k::Registers& r) {
        setControl();
        flush();
        if (config.mmu && !config.cold) {
            const uint32_t data = r.a[0] - base(), code = r.pc - base();
            const uint32_t super[] = {0, data & ~0xffffu, SUPER_STACK - PAGE, SUPER_STACK, MASTER_STACK};
            for (uint32_t a : super) load(a, 5);
            const uint32_t user[] = {data & ~0xffffu, USER_STACK};
            for (uint32_t a : user) load(a, 1);
            load(handler(2), 6);
            load(code, 6);
            load(code + PAGE, 6);
            load(code, 2);
            load(code + PAGE, 2);
        }
        setControl();
        setRegisters(r);
        mem.log.clear();
    }

    enum Stop { END, FAULTED, HALTED, OTHER, LOST };
    // Runs until PC is at offset end, in a handler, or halted
    Stop run(uint32_t end) {
        for (int i = 0; i < 400; i++) {
            if (cpu.halted()) return HALTED;
            const uint32_t at = pc();
            if (at == end) return END;
            if (at == handler(BUS_ERROR)) return FAULTED;
            if (at >= handler(0) && at < handler(256)) return OTHER;
            lastStep = mem.log.size();
            cpu.step();
        }
        return LOST;
    }
    uint32_t word(uint32_t a) const { return mem.get(a, 2); }
    uint32_t longWord(uint32_t a) const { return mem.get(a, 4); }
    // The offset of the word in stage B or C, as a handler finds it (UM30 8-27)
    uint32_t stageAddress(uint32_t frame, bool stageB) const {
        const uint32_t b = word(frame + FORMAT) >> 12 == 0xb ? longWord(frame + STAGE_B_ADDRESS)
                                                             : longWord(frame + 2) + 4;
        return offset(stageB ? b : b - 2);
    }
};

inline int frameSize(uint32_t formatWord) { return formatWord >> 12 == 0xb ? 92 : 32; }

// What any frame of a bus error has: vector 2, format $A or $B, a rerun flag with each fault flag
inline bool checkFormat(const char* name, const Machine& m, uint32_t frame) {
    const uint32_t format = m.word(frame + FORMAT);
    if (!expect(name, "the frame is neither $A nor $B", format >> 12 == 0xa || format >> 12 == 0xb)) return false;
    check(name, "vector offset", format & 0xfff, BUS_ERROR * 4);
    const uint32_t ssw = m.word(frame + SSW);
    expect(name, "FC without RC, or FB without RB", !((ssw & FC) && !(ssw & RC)) && !((ssw & FB) && !(ssw & RB)));
    check(name, "S and T in the handler", m.registers().sr & 0xe000, 0x2000);
    return true;
}

// A frame for a data cycle: size bytes are left of the operand, from offset address on. Reads only have $B (8-30)
inline bool checkDataFrame(const char* name, const Machine& m, uint32_t frame, uint32_t address, int size, bool write,
                           int fc, bool rmw) {
    if (!checkFormat(name, m, frame)) return false;
    const uint16_t ssw = (uint16_t)m.word(frame + SSW);
    if (!write) check(name, "format of a read fault", m.word(frame + FORMAT) >> 12, 0xb);
    check(name, "DF, RM, SIZE and function code", ssw & (DF | RM | 0x30 | 7),
          (unsigned long)(DF | (rmw ? RM : 0) | sizeField(size) | fc));
    check(name, "RW", ssw & RW, write ? 0 : RW);
    return check(name, "data fault address", m.longWord(frame + FAULT), m.base() + address);
}

// A frame for an instruction fetch that failed at offset address (size bytes): FC or FB is set, and the frame leads the
// handler to a word of that fetch
inline bool checkFetchFrame(const char* name, const Machine& m, uint32_t frame, uint32_t address, int size) {
    if (!checkFormat(name, m, frame)) return false;
    const uint32_t ssw = m.word(frame + SSW);
    if (!expect(name, "neither FC nor FB is set for a fetch", (ssw & (FC | FB)) != 0)) return false;
    bool good = check(name, "DF for a fetch", ssw & DF, 0);
    for (int b = 0; b < 2; b++) {
        if (!(ssw & (b ? FB : FC))) continue;
        const uint32_t a = m.stageAddress(frame, b != 0);
        if (a >= address && a < address + (uint32_t)size) continue;
        good = check(name, b ? "address of the stage B word" : "address of the stage C word", a, address);
    }
    return good;
}

// The handler fills the stages whose words failed and clears their rerun flags (UM30 8-29)
inline void repairStages(Machine& m, uint32_t frame) {
    uint32_t ssw = m.word(frame + SSW);
    if (ssw & FC) m.mem.put(frame + STAGE_C, 2, m.word(m.stageAddress(frame, false))), ssw &= ~(uint32_t)RC;
    if (ssw & FB) m.mem.put(frame + STAGE_B, 2, m.word(m.stageAddress(frame, true))), ssw &= ~(uint32_t)RB;
    m.mem.put(frame + SSW, 2, ssw);
}
// The handler does the data cycle: the bytes that SIZE gives, right-justified in the buffers (8-30)
inline void repairData(Machine& m, uint32_t frame) {
    const uint16_t ssw = (uint16_t)m.word(frame + SSW);
    const uint32_t a = m.offset(m.longWord(frame + FAULT));
    const int size = sizeOf(ssw);
    if (ssw & RW) m.mem.put(frame + DIB, 4, m.mem.get(a, size));
    else m.mem.put(a, size, m.longWord(frame + DOB));
    m.mem.put(frame + SSW, 2, ssw & ~(uint32_t)DF);
}

} // namespace fault030
