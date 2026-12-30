// Access errors of the MC68060: bus errors (M68060 User's Manual, "UM", 8-21 to 8-28). Page faults, and the bits of the
// fault status long word that come from the MMU, are in mmu_test.cpp.
//
// testEveryAccess() fails each bus access of the opcodes below line F once, returns with RTE, and compares with a run
// without the error: after the restart everything has to be the same, but for the writes that the manual calls
// non-recoverable (8-25). It does so with precise writes, and with the store buffer (ESB), where the error comes after
// the instruction and the write is lost. The other tests have literal values.
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

#include <set>
#include <vector>

#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

int failures = 0;
char test[160];
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)
bool check(const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %lx, want %lx\n", test, what, got, want);
    return false;
}

const uint32_t kSize = 0x10000, kStack = 0x3000, kCode = 0x1000, kHandler = 0x2000, kData = 0x8000;
// Bits of the FSLW (UM Figure 8-6)
const uint32_t kMa = 1u << 27, kLk = 1u << 25, kRead = 1u << 24, kWrite = 1u << 23, kLong = 1u << 22, kWord = 1u << 21,
               kIo = 1u << 15, kSbe = 1u << 13, kRe = 1u << 5, kWe = 1u << 4, kTtr = 1u << 3;
uint32_t tm(int fc) { return (uint32_t)fc << 16; }

const uint32_t kNone = 0x7ffffff1; // no access goes there

struct Access {
    uint32_t address, value;
    int size, fc;
    bool write, locked;
};

struct Bus : public m68k::Bus {
    uint8_t ram[kSize];
    m68k::Cpu* cpu = nullptr;
    std::vector<Access> log;
    int fail = -1;           // the number of the access that fails
    uint32_t device[2] = {kNone, kNone}; // or every access to these addresses
    bool writesOnly = false;             // of those, only the writes
    uint32_t leave = kNone;              // an access to this address leaves step()
    jmp_buf out_;
    bool locked = false;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) % kSize];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) % kSize] = (uint8_t)v;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        const bool bad = (int)log.size() == fail || (!writesOnly && (a == device[0] || a == device[1]));
        log.push_back(Access{a, get(a, size), size, fc, false, locked});
        if (a == leave) longjmp(out_, 1);
        if (bad) cpu->busError(a, false, fc);
        return get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        const bool bad = (int)log.size() == fail || a == device[0] || a == device[1];
        log.push_back(Access{a, v, size, fc, true, locked});
        if (a == leave) longjmp(out_, 1);
        if (bad) cpu->busError(a, true, fc);
        put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool on) override {
        check("busLock(): no lock in a lock", locked, !on);
        locked = on;
    }
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    m68k::Registers r;

    Tester() : cpu(&bus) {
        bus.cpu = &cpu;
        NAME("start");
        check("set68060()", cpu.set68060(&unit, &fpu), 1);
        check("setModel()", cpu.setModel(m68k::Model::M68060), 1);
        cpu.reset();
        clear();
    }
    static uint32_t handler(int vector) { return kHandler + 8 * (uint32_t)vector; }
    void clear() {
        // Made once and copied: clear() runs before every instruction of testEveryAccess()
        static uint8_t image[kSize];
        static bool made = false;
        if (!made) {
            memset(bus.ram, 0, kSize);
            bus.put(0, 4, kStack);
            for (int v = 1; v < 64; v++) bus.put(4 * (uint32_t)v, 4, handler(v));
            for (uint32_t a = kCode; a < kHandler; a += 2) bus.put(a, 2, 0x4e71);
            bus.put(handler(2), 2, 0x4e73);
            memcpy(image, bus.ram, kSize);
            made = true;
        }
        memcpy(bus.ram, image, kSize);
        memset(&r, 0, sizeof r);
        r.ssp = kStack;
        r.pc = kCode;
        r.sr = 0x2700;
        bus.fail = -1;
        bus.device[0] = bus.device[1] = bus.leave = kNone;
        bus.writesOnly = false;
    }
    void control(uint32_t cacr, uint32_t tc = 0, uint32_t dtt0 = 0, int fc = 0) {
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.cacr = cacr;
        c.sfc = c.dfc = (uint32_t)fc;
        check("setControlRegisters()", cpu.setControlRegisters(c), 1);
        m68k::Mmu060Registers m;
        memset(&m, 0, sizeof m);
        m.tc = tc;
        m.dtt0 = dtt0;
        check("setMmu060Registers()", cpu.setMmu060Registers(m), 1);
    }
    void code(std::vector<uint32_t> words) {
        uint32_t at = kCode;
        for (uint32_t w : words) bus.put(at, 2, w), at += 2;
    }
    void start() {
        r.prefetch[0] = (uint16_t)bus.get(r.pc, 2);
        r.prefetch[1] = (uint16_t)bus.get(r.pc + 2, 2);
        cpu.setRegisters(r);
        bus.log.clear();
    }
    m68k::Registers step() {
        cpu.step();
        m68k::Registers now;
        cpu.getRegisters(now);
        return now;
    }
    void frame(const m68k::Registers& now, uint32_t sr, uint32_t pc, uint32_t address, uint32_t fslw) {
        check("in the handler", now.pc, handler(2));
        check("SR in the frame", bus.get(now.ssp, 2), sr);
        check("PC in the frame", bus.get(now.ssp + 2, 4), pc);
        check("format and vector", bus.get(now.ssp + 6, 2), 0x4008);
        check("fault address", bus.get(now.ssp + 8, 4), address);
        check("FSLW", bus.get(now.ssp + 12, 4), fslw);
    }
    void same(const m68k::Registers& now, const m68k::Registers& want) {
        for (int i = 0; i < 8; i++) check("Dn", now.d[i], want.d[i]);
        for (int i = 0; i < 7; i++) check("An", now.a[i], want.a[i]);
        check("USP", now.usp, want.usp);
    }
};

Tester t;

struct Counts {
    unsigned long precise = 0, lost = 0, partly = 0, fetches = 0, frames = 0, discarded = 0, halts = 0;
};

// From kData on. The first difference is reported
void sameMemory(const char* what, const uint8_t* want) {
    if (!memcmp(t.bus.ram + kData, want + kData, kSize - kData)) return;
    uint32_t i = kData;
    while (t.bus.ram[i] == want[i]) i++;
    check(what, t.bus.ram[i], want[i]);
}

// The opcode with other words behind it, in user mode. kind 1: an index and misaligned operands; kind 2: the same with
// a memory indirect mode
void setup(uint32_t op, int kind, bool supervisor) {
    t.clear();
    static uint8_t fill[0x6000]; // made once: with MSVC the loop is up to 90 times slower on some CPUs
    static bool filled = false;
    for (uint32_t i = 0; !filled && i < sizeof fill; i++) fill[i] = (uint8_t)(i * 7 + (i >> 8));
    filled = true;
    memcpy(t.bus.ram + kData, fill, sizeof fill);
    std::vector<uint32_t> words = {op};
    // The first word is also a register list, a bit field or the registers of CAS; then d16, or an index word with D0
    for (int i = 0; i < 5; i++) words.push_back(kind == 0 ? 0x0010 : i == 0 ? 0x2013 : kind == 1 ? 0x0021 : 0x0161);
    t.code(words);
    for (uint32_t i = 0; i < 8; i++) t.r.d[i] = i == 3 ? 0x12 : i == 0 ? 0x20 : 0x01010101 * (i + 1);
    for (uint32_t i = 0; i < 7; i++) t.r.a[i] = kData + 0x600 * (i + 1) + (kind ? 1 : 0);
    t.r.usp = kData + 0x5000;
    t.r.sr = supervisor ? 0x2015 : 0x0015;
    if (kind == 2) // the pointers of ([An])
        for (uint32_t i = 0; i < 7; i++) t.bus.put(t.r.a[i], 4, kData + 0x600 * (i + 1) + 0x101);
}

// caches: both caches on, but NAD and NAI, so that every operand has its own bus cycles: no line fills and no pushes.
// In supervisor mode only instructions that take no exception, so that every data access is one of the instruction
void testEveryAccess(bool buffered, bool supervisor, bool caches) {
    Counts n;
    static uint8_t after[kSize];
    const uint32_t cacr = (buffered ? 0x20000000 : 0) | (caches ? 0xc000c000 : 0);
    t.control(cacr);
    for (uint32_t opcode = 0; opcode < 0xf000 && failures < 40; opcode++) {
        // Of the registers in bits 2-0, 0, 1, 6 and 7 are enough, but for MOVEM, which may load its own base register.
        // $4E40-$4E7F has other instructions there
        const uint32_t reg = opcode & 7;
        const bool movem = (opcode & 0xfb80) == 0x4880;
        if (reg > 1 && reg < 6 && (opcode & 0x38) != 0x38 && (opcode & 0xffc0) != 0x4e40 && !movem) continue;
        if (supervisor && (opcode & 0xfffe) == 0x4e7a) continue; // MOVEC would change the next instructions
        for (int kind = 0; kind < 3; kind++) {
            setup(opcode, kind, supervisor);
            t.start();
            const m68k::Registers want = t.step();
            const std::vector<Access> log = t.bus.log;
            memcpy(after, t.bus.ram, kSize);
            if (want.pc == Tester::handler(2)) continue;
            if (supervisor && want.pc >= Tester::handler(0) && want.pc < Tester::handler(64)) continue;
            bool frameRead = false; // the frame of the access error is where the instruction reads
            bool vectorWritten = false; // MOVEM with an indirect address of 0 writes the vector of the access error
            for (const Access& a : log) {
                frameRead = frameRead || (supervisor && !a.write && a.address < kStack && a.address + 32 > kStack);
                vectorWritten = vectorWritten || (supervisor && a.write && a.address < 0x100);
            }
            if (vectorWritten) continue;
            for (int k = 0; k < (int)log.size() && failures < 40; k++) {
                NAME("%s, %s%s, opcode %04lx, words %d, access %d", buffered ? "buffered" : "precise",
                     supervisor ? "supervisor" : "user", caches ? ", caches" : "", (unsigned long)opcode, kind, k);
                const Access& a = log[(size_t)k];
                setup(opcode, kind, supervisor);
                t.start();
                t.bus.fail = k;
                m68k::Registers now = t.step();
                t.bus.fail = -1;
                // In the processing of an address error, the fetches of its handler included: a double fault
                const bool halt = want.pc == Tester::handler(3) && (a.fc & 4);
                check("halted", t.cpu.halted(), halt);
                if (halt) {
                    n.halts++;
                    t.cpu.reset();
                    t.control(cacr);
                    continue;
                }
                check("the bus is locked", t.bus.locked, 0);
                // In user mode the accesses of exception processing have another function code
                const bool operand = supervisor || a.fc == 1;
                bool partly = false;
                if ((a.fc & 3) == 2 && now.pc != Tester::handler(2)) { // a word that the instruction does not need
                    n.fetches++;
                    t.same(now, want);
                    check("PC", now.pc, want.pc);
                    continue;
                }
                const uint32_t sp = now.ssp, pc = t.bus.get(sp + 2, 4), fslw = t.bus.get(sp + 12, 4);
                const uint32_t address = t.bus.get(sp + 8, 4), size = fslw >> 21 & 3;
                bool locked = a.locked;
                if ((opcode & 0xffc0) == 0x4ac0) { // TAS has no busLock(): the accesses of the byte that it writes
                    for (const Access& x : log) locked = locked || (operand && x.write && x.address == a.address);
                }
                check("vector 2", now.pc, Tester::handler(2));
                check("format", t.bus.get(sp + 6, 2), 0x4008);
                const bool after1 = (fslw & kSbe) && want.pc != Tester::handler(3); // the instruction is complete
                check("SR in the frame: S", t.bus.get(sp, 2) & 0x2000, (after1 ? want.sr : t.r.sr) & 0x2000);
                check("SSP", sp, (after1 ? want.ssp : kStack) - 16);
                if ((a.fc & 3) == 2) {
                    n.fetches++;
                    check("fault address of an instruction", address, pc);
                    check("FSLW of an instruction", fslw & ~kMa, kRead | kLong | tm(a.fc) | kIo | kRe);
                } else {
                    // MA: not the first bus cycle of the operand
                    check("MA", (fslw & kMa) != 0, address != a.address);
                    const uint32_t bytes = size == 0 ? 1 : size == 1 ? 2 : 5; // 5: a bit field
                    check("the access is in the operand", a.address - address < bytes, 1);
                    check("RE, WE", fslw & 0x7ff0, a.write ? (fslw & kSbe) | kWe : kRe);
                    // MOVES has function code 0 here: TT = 10 (UM 8-22)
                    check("TT, TM", fslw & 0x1f0000, tm(a.fc) | (a.fc & 3 ? 0 : 2u << 19));
                    check("LK", (fslw & kLk) != 0, locked);
                    check("RW", (fslw & (a.write ? kWrite : kRead)) != 0, 1);
                }
                if (fslw & kSbe) {
                    n.lost++;
                    check("SBE only for buffered writes of the instruction", buffered && operand && a.write && !locked, 1);
                    if (want.pc == Tester::handler(3)) { // an odd target after a push
                        n.discarded++;
                    } else {
                        check("PC of the next instruction", pc, want.pc);
                        check("SR of the next instruction", t.bus.get(sp, 2), want.sr);
                        t.same(now, want);
                        // The other writes are done
                        for (int b = 0; b < a.size; b++) {
                            const uint32_t i = (a.address + (uint32_t)b) % kSize;
                            t.bus.ram[i] = after[i];
                        }
                        sameMemory("memory after a lost write", after);
                        continue;
                    }
                } else {
                    check("a buffered write has SBE", buffered && operand && a.write && !(fslw & kLk), 0);
                    n.precise++;
                    if (!operand && (a.fc & 3) == 1) n.frames++;
                }
                check("PC of the instruction", pc, kCode);
                check("SR of before", t.bus.get(sp, 2), t.r.sr);
                t.same(now, t.r);
                // Non-recoverable: the bytes that were written are read again (UM 8-25)
                std::set<uint32_t> written;
                for (int i = 0; i < k; i++) {
                    for (int b = 0; b < log[(size_t)i].size && log[(size_t)i].write; b++)
                        written.insert((log[(size_t)i].address + (uint32_t)b) % kSize);
                }
                for (const Access& x : log) {
                    for (int b = 0; b < x.size && !x.write; b++)
                        partly = partly || written.count((x.address + (uint32_t)b) % kSize);
                }
                if (partly) n.partly++;
                if (partly || frameRead) continue;
                now = t.step();
                check("PC after RTE", now.pc, kCode);
                check("SR after RTE", now.sr, t.r.sr);
                now = t.step();
                t.same(now, want);
                check("PC after the restart", now.pc, want.pc);
                check("SR after the restart", now.sr, want.sr);
                check("SSP after the restart", now.ssp, want.ssp);
                std::set<uint32_t> pushed; // the frame of an exception, or what the instruction writes there itself
                for (const Access& x : log) {
                    for (int b = 0; b < x.size && x.write; b++) pushed.insert(x.address + (uint32_t)b);
                }
                for (uint32_t i = want.ssp; i < kStack; i++) {
                    if (!supervisor || pushed.count(i)) check("the stack", t.bus.ram[i], after[i]);
                }
                sameMemory("memory after the restart", after);
            }
        }
    }
    NAME("%s, %s%s", buffered ? "buffered" : "precise", supervisor ? "supervisor" : "user", caches ? ", caches" : "");
    printf("  %s: %lu restarts (%lu in exception processing), %lu lost writes (%lu with an odd target), "
           "%lu non-recoverable, %lu fetches, %lu double faults\n",
           test, n.precise, n.frames, n.lost, n.discarded, n.partly, n.fetches, n.halts);
    check("restarts", n.precise > 50000, 1);
    check("restarts in exception processing", n.frames > 5000, !supervisor);
    check("lost writes", n.lost > 5000, buffered);
    check("non-recoverable writes", n.partly > 500, !buffered);
}

// One instruction with one failing address
void once(const char* name, std::vector<uint32_t> words, uint32_t device, uint32_t a0, bool done, uint32_t address,
          uint32_t fslw, bool writesOnly = false) {
    NAME("%s", name);
    t.clear();
    t.code(words);
    t.r.a[0] = a0;
    t.r.a[1] = kData + 0x100;
    t.r.d[1] = 0x11223344;
    t.bus.device[0] = device;
    t.bus.writesOnly = writesOnly;
    t.start();
    const m68k::Registers now = t.step();
    t.frame(now, done ? now.sr : 0x2700u, done ? kCode + 2 * (uint32_t)words.size() : kCode, address, fslw);
    if (!done) t.same(now, t.r);
}

void testStatus() {
    const uint32_t d = kData, esb = 0x20000000;
    t.control(0);
    once("MOVE.B (A0),D2", {0x1410}, d, d, false, d, kRead | tm(5) | kRe);
    once("MOVE.W (A0),D2", {0x3410}, d, d, false, d, kRead | kWord | tm(5) | kRe);
    once("MOVE.L (A0),D2", {0x2410}, d, d, false, d, kRead | kLong | tm(5) | kRe);
    once("MOVE.L (A0),D2, misaligned", {0x2410}, d + 4, d + 2, false, d + 2, kMa | kRead | kLong | tm(5) | kRe);
    once("MOVE.L D1,(A0)", {0x2081}, d, d, false, d, kWrite | kLong | tm(5) | kWe);
    once("ADD.W D1,(A0), read", {0xd350}, d, d, false, d, kRead | kWrite | kWord | tm(5) | kRe);
    once("NOT.B (A0), read", {0x4610}, d, d, false, d, kRead | kWrite | tm(5) | kRe);
    once("CLR.L (A0)", {0x4290}, d, d, false, d, kWrite | kLong | tm(5) | kWe);
    once("TAS (A0)", {0x4ad0}, d, d, false, d, kLk | kRead | kWrite | tm(5) | kRe);
    once("CAS.L D0,D1,(A0)", {0x0ed0, 0x0040}, d, d, false, d, kLk | kRead | kWrite | kLong | tm(5) | kRe);
    once("BFTST (A0){4:32}", {0xe8d0, 0x0100}, d + 4, d, false, d, kMa | kRead | kLong | tm(5) | kRe);
    once("MOVEM.L (A0),D0-D3", {0x4cd0, 0x000f}, d + 8, d, false, d + 8, kRead | kLong | tm(5) | kRe);
    once("a word on another long word", {0x2039, 0x0000, 0x8000}, kCode + 4, d, false, kCode,
         kMa | kRead | kLong | tm(6) | kIo | kRe);
    t.control(0, 0, 0, 3); // MOVES in the spaces that have no data
    once("MOVES.L (A0),D2, FC 3", {0x0e90, 0x2000}, d, d, false, d, kRead | kLong | 1u << 20 | tm(3) | kRe);
    once("MOVES.L D1,(A0), FC 3", {0x0e90, 0x1800}, d, d, false, d, kWrite | kLong | 1u << 20 | tm(3) | kWe);
    t.control(esb, 0, 0, 3); // not through the store buffer
    once("MOVES.L D1,(A0), FC 3, ESB", {0x0e90, 0x1800}, d, d, false, d, kWrite | kLong | 1u << 20 | tm(3) | kWe);
    t.control(0, 0, 0x0000c000); // DTT0
    once("MOVE.L D1,(A0), TTR", {0x2081}, d, d, false, d, kWrite | kLong | tm(5) | kWe | kTtr);

    // The store buffer. The cache modes: by the default attributes and by a TTR (UM 4-4, 4-5; 5-14)
    const uint32_t w = kWrite | kLong | tm(5) | kWe;
    for (uint32_t mode = 0; mode < 4; mode++) {
        const bool lost = mode != 2; // all but the precise one (UM 8-27; copyback without a cache: a choice)
        t.control(esb, mode << 8);
        once("MOVE.L D1,(A0), ESB, default attributes", {0x2081}, d, d, lost, d, lost ? w | kSbe : w);
        t.control(esb, 0, 0x0000c000 | mode << 5);
        once("MOVE.L D1,(A0), ESB, TTR", {0x2081}, d, d, lost, d, lost ? w | kSbe | kTtr : w | kTtr);
        t.control(0, mode << 8);
        once("MOVE.L D1,(A0), no ESB", {0x2081}, d, d, false, d, w);
    }
    // An operand on two pages, one with precise writes: each part is as its own page (UM 5-14)
    for (int precise = 0; precise < 2; precise++) {
        for (int part = 0; part < 2; part++) {
            t.control(esb);
            m68k::Mmu060Registers m;
            memset(&m, 0, sizeof m);
            m.dtt0 = 0x0000c000 | (precise == 0 ? 0x40 : 0); // $00xxxxxx
            m.dtt1 = 0x0100c000 | (precise == 1 ? 0x40 : 0); // $01xxxxxx
            check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
            const bool lost = part != precise;
            once("MOVE.L D1,(A0) on two pages", {0x2081}, part ? 0x01000000 : 0x00fffffe, 0x00fffffe, lost, 0x00fffffe,
                 w | kTtr | (part ? kMa : 0) | (lost ? kSbe : 0));
            NAME("BFCHG (A0){4:32} on two pages, part %d, precise %d", part, precise);
            t.clear();
            t.code({0xead0, 0x0100});
            t.r.a[0] = 0x00fffffe;
            t.bus.device[0] = part ? 0x01000000 : 0x00fffffe;
            t.bus.writesOnly = true;
            t.start();
            const m68k::Registers now = t.step();
            t.frame(now, lost ? now.sr : 0x2700u, lost ? kCode + 4 : kCode, 0x00fffffe,
                    w | kRead | kTtr | (part ? kMa : 0) | (lost ? kSbe : 0));
        }
    }
    t.control(esb);
    once("TAS (A0), ESB", {0x4ad0}, d, d, false, d, kLk | kRead | kWrite | tm(5) | kRe);
    // Locked writes do not use the store buffer (UM 5-5). CAS writes, as D0 and the operand are 0
    const uint32_t locked = kLk | kRead | kWrite | tm(5) | kWe;
    once("TAS (A0), ESB, the write", {0x4ad0}, d, d, false, d, locked, true);
    once("CAS.B D0,D1,(A0), ESB, the write", {0x0ad0, 0x0040}, d, d, false, d, locked, true);
    once("CAS.W D0,D1,(A0), ESB, the write", {0x0cd0, 0x0040}, d, d, false, d, locked | kWord, true);
    once("CAS.L D0,D1,(A0), ESB, the write", {0x0ed0, 0x0040}, d, d, false, d, locked | kLong, true);
}

// Operands of the FPU. A double precision operand is one access with SIZE = 11 (UM 8-23) and the address of its first
// byte (8-22). MA: beyond the next multiple of 8, so never if it is aligned. Each other long word is an access
void testFpOperands() {
    const uint32_t d = kData, two = kLong | kWord | tm(5);
    const uint32_t r = kRead | two | kRe, w = kWrite | two | kWe;
    m68k::M68060FpuRegisters f;
    memset(&f, 0, sizeof f);
    f.fp[0].signExp = 0x3fff;
    f.fp[0].mant = 0x8000000000000000ull;
    check("setRegisters() of the FPU", t.fpu.setRegisters(f), 1);
    static const struct {
        uint32_t offset, device;
        bool ma;
    } doubles[] = {{0, 0, false}, {0, 4, false}, {4, 4, false}, {4, 8, true},  {2, 2, false},
                   {2, 4, false}, {2, 6, false}, {2, 8, true},  {1, 1, false}, {7, 7, false},
                   {7, 8, true},  {7, 14, true}};
    for (const auto& c : doubles) {
        const uint32_t ma = c.ma ? kMa : 0, at = d + c.offset;
        t.control(0);
        once("FMOVE.D (A0),FP1", {0xf210, 0x5480}, d + c.device, at, false, at, r | ma);
        once("FMOVE.D FP0,(A0)", {0xf210, 0x7400}, d + c.device, at, false, at, w | ma);
        t.control(0x20000000);
        once("FMOVE.D FP0,(A0), ESB", {0xf210, 0x7400}, d + c.device, at, true, at, w | ma | kSbe);
        t.control(0, 0, 0x0000c040); // the same with a TTR
        once("FMOVE.D (A0),FP1, TTR", {0xf210, 0x5480}, d + c.device, at, false, at, r | ma | kTtr);
    }
    t.control(0);
    const uint32_t rl = kRead | kLong | tm(5) | kRe, wl = kWrite | kLong | tm(5) | kWe;
    once("FMOVE.D ([A0]),FP1, the pointer", {0xf230, 0x5480, 0x0151}, d, d, false, d, rl);
    once("FMOVE.X (A0),FP1", {0xf210, 0x4880}, d + 8, d, false, d + 8, rl);
    once("FMOVE.X FP0,(A0)", {0xf210, 0x6800}, d + 4, d, false, d + 4, wl);
    once("FMOVEM.X (A0),FP1", {0xf210, 0xd040}, d + 4, d, false, d + 4, rl);
    once("FMOVEM.L (A0),FPCR/FPSR", {0xf210, 0x9800}, d + 4, d, false, d + 4, rl);
    once("FMOVEM.L FPCR/FPSR,(A0)", {0xf210, 0xb800}, d + 4, d, false, d + 4, wl);

    // The same with the data cache on: the bus cycles are those of line reads, of a whole long word each. An error counts
    // in a long word that the operand needs. offset: of the operand; device: the long word that is not there
    static const struct {
        uint32_t offset, device;
        bool ma;
    } lines[] = {{0, 0, false},   {0, 4, false},   {4, 4, false},   {4, 8, true},    {2, 0, false},  {2, 4, false},
                 {2, 8, true},    {5, 12, true},   {7, 4, false},   {7, 8, true},    {7, 12, true},  {8, 8, false},
                 {8, 12, false},  {12, 12, false}, {12, 16, true},  {15, 12, false}, {15, 16, true}, {15, 20, true}};
    const auto invalidate = [] { // CINVA DC
        t.clear();
        t.code({0xf458});
        t.start();
        check("CINVA", t.step().pc, kCode + 2);
    };
    for (uint32_t mode = 0; mode < 2; mode++) { // writethrough, copyback
        t.control(0x80000000, mode << 8);
        for (const auto& c : lines) {
            const uint32_t ma = c.ma ? kMa : 0, at = d + c.offset;
            NAME("the data cache is empty");
            invalidate();
            once(mode ? "FMOVE.D (A0),FP1, copyback" : "FMOVE.D (A0),FP1, writethrough", {0xf210, 0x5480}, d + c.device,
                 at, false, at, r | ma);
            if (!mode) continue;
            NAME("the data cache is empty");
            invalidate();
            once("FMOVE.D FP0,(A0), copyback, the line read", {0xf210, 0x7400}, d + c.device, at, false, at,
                 kWrite | two | kRe | ma); // RW = write is a choice (README)
        }
    }

    // On two pages, which are not next to each other in memory: the second one missing, then a bus error on each
    for (int cache = 0; cache < 2; cache++) {
        for (int what = 0; what < 3; what++) {
            static const char* const names[] = {"the second page is missing", "a bus error on the first page",
                                                "a bus error on the second page"};
            for (int first = 2; first < 8; first += 2) { // bytes on the first page
                NAME("FMOVE.D (A0),FP1, cache %d, %d bytes on the first page: %s", cache, first, names[what]);
                t.control(cache ? 0x80000000 : 0);
                invalidate();
                t.clear();
                t.bus.put(0x4000, 4, 0x4203);
                t.bus.put(0x4004, 4, 0x4203);
                t.bus.put(0x4200, 4, 0x4403);
                t.bus.put(0x4400, 4, 0xb019);
                if (what) t.bus.put(0x4404, 4, 0x9019);
                m68k::Mmu060Registers m;
                memset(&m, 0, sizeof m);
                m.tc = 0x8000;
                m.srp = 0x4000;
                m.itt0 = 0x00ffc000;
                m.dtt0 = 0x0000c000;
                check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
                t.code({0xf210, 0x5480});
                t.r.a[0] = 0x02001000 - (uint32_t)first;
                const uint32_t start = 0xc000 - (uint32_t)first;
                if (what == 1) t.bus.device[0] = cache ? start & ~3u : start;
                if (what == 2) t.bus.device[0] = 0x9000;
                t.start();
                const m68k::Registers now = t.step();
                t.frame(now, 0x2700, kCode, t.r.a[0],
                        what == 0 ? kMa | kRead | two | 1u << 9 : what == 1 ? r : r | kMa);
            }
        }
    }
    t.control(0);
    NAME("the data cache is empty");
    invalidate();

    // The exception of a store comes in the same instruction: a bus error on its vector is not one of the operand
    NAME("the vector after FMOVE.D FP0,(A0) with an overflow");
    t.control(0);
    f.fpcr = 0x1000;
    f.fp[0].signExp = 0x7000;
    check("setRegisters() of the FPU", t.fpu.setRegisters(f), 1);
    t.clear();
    t.code({0xf210, 0x7400});
    t.r.a[0] = kData;
    t.bus.device[0] = 4 * 53;
    t.start();
    const m68k::Registers now = t.step();
    t.frame(now, 0x2700, kCode, 4 * 53, rl);
    memset(&f, 0, sizeof f);
    check("setRegisters() of the FPU", t.fpu.setRegisters(f), 1);
}

// An instruction fetch that fails in a sequence locked by BUSCR.L: "a bit in the fault status long word (FSLW) [...] is
// used to signify that a locked sequence was being executed" (UM 7-5; LK, 8-22). An operand is read before it, as LOCK
// starts with that access
void testLockedFetch() {
    for (int lock = 0; lock < 2; lock++) {
        for (int extension = 0; extension < 2; extension++) {
            NAME("a fetch of an %s fails, BUSCR.L = %d", extension ? "extension word" : "opword", lock);
            t.control(0);
            t.clear();
            if (extension) t.code({0x2010, 0x2039, 0x0000, 0x8000}); // MOVE.L (A0),D0; MOVE.L $8000,D0
            else t.code({0x2010, 0x4e71, 0x4e71});
            t.r.a[0] = kData;
            t.bus.device[0] = kCode + 4;
            t.start();
            m68k::Control060Registers c;
            t.cpu.getControl060Registers(c);
            c.buscr = lock ? 0x80000000 : 0;
            check("setControl060Registers()", t.cpu.setControl060Registers(c), 1);
            check("the operand", t.step().pc, kCode + 2);
            if (!extension) t.step();
            const m68k::Registers now = t.step();
            const uint32_t pc = extension ? kCode + 2 : kCode + 4;
            t.frame(now, 0x2704, pc, pc,
                    (extension ? kMa : 0) | (lock ? kLk : 0) | kRead | kLong | tm(6) | kIo | kRe);
            t.cpu.getControl060Registers(c);
            c.buscr = 0;
            check("setControl060Registers()", t.cpu.setControl060Registers(c), 1);
        }
    }
}

// NOP, a write to a device that is not there, NOP: the test for a device that the manual proposes (UM 8-21)
void testDevice() {
    for (int buffered = 0; buffered < 2; buffered++) {
        NAME("device, %s", buffered ? "imprecise" : "precise");
        t.clear();
        t.control(0x20000000, buffered ? 0x300 : 0x200);
        t.code({0x4e71, 0x3081, 0x4e71});
        t.r.a[0] = kData;
        t.r.d[1] = 0x8000;
        t.bus.device[0] = kData;
        t.start();
        t.step();
        const m68k::Registers now = t.step();
        check("in the handler", now.pc, Tester::handler(2));
        check("PC in the frame", t.bus.get(now.ssp + 2, 4), buffered ? kCode + 4 : kCode + 2);
    }
}

// Several lost writes, a lost write and another access error, and a trace
void testStoreBuffer() {
    const uint32_t esb = 0x20000000, w = kWrite | kLong | tm(5) | kWe;
    t.control(esb);
    NAME("MOVEM.L D0-D3,(A0): the first error, and the writes after it");
    t.clear();
    t.code({0x48d0, 0x000f});
    t.r.a[0] = kData + 2;
    for (uint32_t i = 0; i < 4; i++) t.r.d[i] = 0x01020304 * (i + 1);
    t.bus.device[0] = kData + 8;
    t.start();
    m68k::Registers now = t.step();
    t.frame(now, 0x2700, kCode + 4, kData + 6, w | kSbe | kMa);
    check("the first part", t.bus.get(kData + 6, 2), 0x0204);
    check("the lost part", t.bus.get(kData + 8, 2), 0); // a word: the operand ends there
    check("D2", t.bus.get(kData + 10, 4), 0x0306090c);
    check("D3", t.bus.get(kData + 14, 4), 0x04080c10);

    NAME("BFCHG (A0){4:32}, the write of the last byte: the address is that of the field");
    t.clear();
    t.code({0xead0, 0x0100});
    t.r.a[0] = kData;
    t.bus.device[0] = kData + 4;
    t.bus.writesOnly = true;
    t.start();
    now = t.step();
    t.frame(now, now.sr, kCode + 4, kData, w | kRead | kMa | kSbe);

    NAME("two lost writes: the first one counts");
    t.clear();
    t.code({0x48d0, 0x0003});
    t.r.a[0] = 0x9000;
    t.bus.device[0] = 0x9000;
    t.bus.device[1] = 0x9004;
    t.start();
    now = t.step();
    t.frame(now, 0x2700, kCode + 4, 0x9000, w | kSbe);

    NAME("a lost write, then a page fault: the instruction starts again");
    t.clear();
    m68k::Mmu060Registers m;
    memset(&m, 0, sizeof m);
    m.tc = 0x8000;
    m.srp = 0x4000;
    m.itt0 = 0x00ffc000;
    m.dtt0 = 0x0000c000;
    t.bus.put(0x4000, 4, 0x4203);  // root, pointer and page tables for $02000000: one page
    t.bus.put(0x4000 + 4, 4, 0x4203);
    t.bus.put(0x4200, 4, 0x4403);
    t.bus.put(0x4400, 4, 0x9019);
    check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
    t.code({0x48d0, 0x0003});
    t.r.a[0] = 0x02000ffc;
    t.r.d[0] = 1;
    t.bus.device[0] = 0x9ffc;
    t.start();
    now = t.step();
    t.frame(now, 0x2700, kCode, 0x02000ffc, w | kSbe);
    t.bus.device[0] = kNone;
    t.step();
    now = t.step(); // now the page fault itself
    t.frame(now, 0x2700, kCode, 0x02001000, kWrite | kLong | tm(5) | 1u << 9);
    check("the first write", t.bus.get(0x9ffc, 4), 1);

    for (int buffered = 0; buffered < 2; buffered++) {
        NAME("trace, %s", buffered ? "buffered" : "precise");
        t.control(buffered ? esb : 0);
        t.clear();
        t.code({0x2081});
        t.r.a[0] = kData;
        t.r.sr = 0xa700;
        t.bus.device[0] = kData;
        t.start();
        now = t.step();
        t.frame(now, buffered ? 0xa704 : 0xa700, buffered ? kCode + 2 : kCode, kData, buffered ? w | kSbe : w);
        check("no trace frame", now.ssp, kStack - 16);
    }

    // The address error of the odd target is dropped, not stacked in addition: it comes after the restart (UM 8-28)
    NAME("a lost push of BSR to an odd address");
    t.control(esb);
    t.clear();
    t.code({0x6100, 0x003f});
    t.r.sr = 0;
    t.r.usp = kData + 0x100;
    t.bus.device[0] = kData + 0xfc;
    t.start();
    now = t.step();
    t.frame(now, 0, kCode, kData + 0xfc, kWrite | kLong | tm(1) | kWe | kSbe);
    check("one frame", now.ssp, kStack - 16);
    check("USP", now.usp, kData + 0x100);
    t.bus.device[0] = kNone;
    t.step();
    now = t.step();
    check("then the address error", now.pc, Tester::handler(3));
    check("its frame", now.ssp, kStack - 12);
    check("the push", t.bus.get(kData + 0xfc, 4), kCode + 4);

    // The callback of the fetch after the push leaves step(), as with a C++ exception. The lost push goes with the
    // instruction: no access error after a reset or in another program
    static m68k::CpuState state;
    for (int how = 0; how < 3; how++) {
        static const char* const names[] = {"reset()", "setRegisters()", "loadState()"};
        NAME("a lost push, then %s", names[how]);
        t.clear();
        t.control(esb);
        t.bus.put(4, 4, kCode);
        t.code({0x4e71, 0x4e71});
        t.start();
        t.cpu.saveState(state);
        t.code({0x6100, 0x003e}); // BSR to kCode + $40
        t.bus.device[0] = kStack - 4;
        t.bus.leave = kCode + 0x40;
        t.start();
        if (!setjmp(t.bus.out_)) {
            t.step();
            check("step() is left", 0, 1);
        }
        check("the push was tried", t.bus.log.size() >= 2 && t.bus.log[t.bus.log.size() - 2].address == kStack - 4, 1);
        t.bus.leave = t.bus.device[0] = kNone;
        t.code({0x4e71, 0x4e71});
        if (how == 0) t.cpu.reset();
        if (how == 1) t.start();
        if (how == 2) check("loadState()", t.cpu.loadState(state), 1);
        now = t.step();
        check("PC after the NOP", now.pc, kCode + 2);
        check("SSP", now.ssp, kStack);
    }

    // The same from the callback of a write. A bus error after that does not belong to the write: tried before the first
    // fetch, as each fetch ends the write's part anyway
    for (int how = 0; how < 4; how++) {
        static const char* const names[] = {"reset()", "setRegisters()", "loadState()", "setModel()"};
        NAME("a write that leaves step(), then %s", names[how]);
        t.clear();
        t.control(esb);
        t.bus.put(4, 4, kCode);
        t.code({0x2010, 0x4e71}); // MOVE.L (A0),D0
        t.r.a[0] = kData;
        t.start();
        t.cpu.saveState(state);
        t.code({0x2081, 0x4e71});
        t.bus.leave = kData;
        t.start();
        if (!setjmp(t.bus.out_)) {
            t.step();
            check("step() is left", 0, 1);
        }
        t.bus.leave = kNone;
        t.bus.device[0] = how == 0 ? 0 : kData;
        t.code({0x2010, 0x4e71});
        if (how == 0) { // the vector of the SSP
            t.cpu.reset();
            check("halted", t.cpu.halted(), 1);
            t.bus.device[0] = kNone;
            t.cpu.reset();
            continue;
        }
        if (how == 3) { // it keeps the registers: the write comes again, on the 68000
            check("setModel()", t.cpu.setModel(m68k::Model::M68000), 1);
            now = t.step();
            check("bus error of the 68000", now.pc, Tester::handler(2));
            check("its frame", now.ssp, kStack - 14);
            check("setModel()", t.cpu.setModel(m68k::Model::M68060), 1);
            continue;
        }
        if (how == 1) t.start();
        if (how == 2) check("loadState()", t.cpu.loadState(state), 1);
        now = t.step();
        t.frame(now, 0x2700, kCode, kData, kRead | kLong | tm(5) | kRe);
    }

    NAME("half of a write is lost, the other half leaves step(), then setModel()");
    t.clear();
    t.control(esb);
    t.code({0x2081, 0x4e71});
    t.r.a[0] = kData + 2;
    t.bus.device[0] = kData + 2;
    t.bus.leave = kData + 4;
    t.start();
    if (!setjmp(t.bus.out_)) {
        t.step();
        check("step() is left", 0, 1);
    }
    t.bus.device[0] = t.bus.leave = kNone;
    check("setModel()", t.cpu.setModel(m68k::Model::M68000), 1);
    check("setModel()", t.cpu.setModel(m68k::Model::M68060), 1);
    now = t.step(); // the write comes again
    check("PC", now.pc, kCode + 2);
    check("SSP", now.ssp, kStack);

    // The state is saved, reset() called, and the state loaded again between all steps: the lost write is reported at
    // the end of its own step, so the access error is the same. Only DTT0 makes the page imprecise
    m68k::Registers plain[5];
    for (int saved = 0; saved < 2; saved++) {
        NAME("a lost write, %s", saved ? "the state saved and loaded between the steps" : "without a saved state");
        t.clear();
        t.control(esb, 0x200, 0x0000c060);
        t.bus.put(4, 4, kCode);
        t.code({0x4e71, 0x2081, 0x5280, 0x4e71}); // NOP; MOVE.L D1,(A0); ADDQ.L #1,D0; NOP
        t.r.a[0] = t.bus.device[0] = kData;
        t.r.d[1] = 0x12345678;
        t.start();
        for (int i = 0; i < 5; i++) {
            if (saved) {
                m68k::Mmu060State mmu;
                t.cpu.saveState(state);
                check("saveMmu060State()", t.cpu.saveMmu060State(mmu), 1);
                t.control(0);
                t.cpu.reset();
                check("loadState()", t.cpu.loadState(state), 1);
                check("loadMmu060State()", t.cpu.loadMmu060State(mmu), 1);
            }
            now = t.step(); // NOP, the write, RTE, ADDQ, NOP
            if (i == 1) t.frame(now, 0x2700, kCode + 4, kData, w | kSbe | kTtr);
            if (!saved) plain[i] = now;
            t.same(now, plain[i]);
            check("PC", now.pc, plain[i].pc);
            check("SR", now.sr, plain[i].sr);
            check("SSP", now.ssp, plain[i].ssp);
        }
        check("the end", now.pc, kCode + 8);
        check("D0", now.d[0], 1);
        check("the write is lost", t.bus.get(kData, 4), 0);
    }

    NAME("a bus error on the frame of the access error of a lost write");
    t.control(esb);
    t.clear();
    t.code({0x2081});
    t.r.a[0] = kData;
    t.r.ssp = kData + 16;
    t.bus.device[0] = kData;
    t.start();
    t.step();
    check("halted", t.cpu.halted(), 1);
    // Nothing of the lost write is left: after setRegisters() the CPU runs on, without an access error
    t.clear();
    t.start();
    t.step();
    now = t.step();
    check("PC after setRegisters()", now.pc, kCode + 4);
    check("SSP after setRegisters()", now.ssp, kStack);
    check("no longer halted", t.cpu.halted(), 0);
    t.cpu.reset();
}

} // namespace

int main() {
    testStatus();
    testFpOperands();
    testLockedFetch();
    testDevice();
    testStoreBuffer();
    for (int i = 0; i < 6; i++) testEveryAccess(i & 1, i & 2, i & 4); // with caches only in user mode
    if (failures) printf("m68060 access_error_test: %d failures\n", failures);
    else printf("m68060 access_error_test: OK\n");
    return failures != 0;
}
