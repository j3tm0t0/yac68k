// The address translation, PFLUSH and PLPA of the MC68060 in the core against the reference model of its MMU
// (tests/m68040/mmu_model.h with k68060, written from section 4 of the M68060 User's Manual by another author).
//
// One Cpu and the model run side by side on random tables, registers and addresses. After each instruction these are
// compared: the accesses of the table searches in their order, with values and locks; the bytes that the instruction
// read and wrote, with their physical addresses; PLPA's result; the MMU registers; and after a fault the frame $4 with
// the whole fault status long word, and that the registers are those of before the instruction. The replacement in
// the ATCs is compared too: the counter of both starts with 0 and counts each translation (a choice of both).
//
// The model decides about one access. Which accesses an instruction makes, and whether they count as a write, is from
// the M14 design (issue #18) and UM60 4-13, 4-28: an instruction that writes its operand back translates it for the
// read and again for the write; TAS and CAS translate once, as a write.
//
// testPrograms() runs random user programs in pages that come and go; the handler only repairs the page and returns.
// At the end everything has to be as on a Cpu without translation: each instruction that met an access error has to
// start again with the registers and the condition codes of before.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <initializer_list>
#include <set>
#include <vector>

#include "../m68040/mmu_check.h"
#include "../m68040/mmu_tables.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

namespace {

// 256 KB that repeat, so that all 32 bits of the physical addresses are in the logs
const uint32_t kSize = 0x40000, kMask = kSize - 1;
const uint32_t kStack = 0x8000, kCode = 0x1000, kHandler = 0x2000;
const uint32_t kTables = 0x10000, kFrames = 0x20000; // descriptors, pages
const uint32_t kRoots = kTables, kPointers = kTables + 0x400, kPages = kTables + 0xc00;

uint32_t get(const uint8_t* ram, uint32_t a, int size) {
    uint32_t v = 0;
    for (int i = 0; i < size; i++) v = v << 8 | ram[(a + (uint32_t)i) & kMask];
    return v;
}
void put(uint8_t* ram, uint32_t a, int size, uint32_t v) {
    for (int i = size - 1; i >= 0; i--, v >>= 8) ram[(a + (uint32_t)i) & kMask] = (uint8_t)v;
}
bool isTable(uint32_t a) { return (a & kMask) >= kTables && (a & kMask) < kFrames; }

struct Byte {
    uint32_t address;
    bool write;
    int fc;
    bool operator<(const Byte& o) const {
        return address != o.address ? address < o.address : write != o.write ? o.write : fc < o.fc;
    }
    bool operator==(const Byte& o) const { return address == o.address && write == o.write && fc == o.fc; }
};
typedef std::multiset<Byte> Bytes;

struct Bus : public m68k::Bus {
    uint8_t ram[kSize];
    m68k::Cpu* cpu = nullptr;
    Walk walk;
    Bytes bytes; // of pages
    std::vector<uint32_t> fetches; // long words of pages
    bool locked = false;
    int failWalk = -1;
    uint32_t failAddress = 1; // each access to it fails; 1: none
    int data = 0, failData = -1; // the data accesses so far, those of table searches too; the one that fails

    uint32_t in(uint32_t a, int size, int fc) {
        if (a == failAddress || ((fc & 3) != 2 && data++ == failData)) cpu->busError(a, false, fc);
        if (isTable(a)) {
            const bool fail = (int)walk.size() == failWalk;
            walk.push_back(WalkAccess{a, false, locked, fail ? 0 : get(ram, a, size)});
            if (fail) cpu->busError(a, false, fc);
        } else if ((fc & 3) == 2) {
            if ((a & kMask) >= kFrames) fetches.push_back(a);
        } else if ((a & kMask) >= kFrames) {
            for (int i = 0; i < size; i++) bytes.insert(Byte{a + (uint32_t)i, false, fc});
        }
        return get(ram, a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        if (a == failAddress || ((fc & 3) != 2 && data++ == failData)) cpu->busError(a, true, fc);
        if (isTable(a)) {
            walk.push_back(WalkAccess{a, true, locked, v});
            if ((int)walk.size() - 1 == failWalk) cpu->busError(a, true, fc);
        } else if ((a & kMask) >= kFrames) {
            for (int i = 0; i < size; i++) bytes.insert(Byte{a + (uint32_t)i, true, fc});
        }
        put(ram, a, size, v);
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

struct ModelMemory : public Memory {
    uint8_t ram[kSize];
    int failAt = -1, accesses = 0;
    bool read(uint32_t a, uint32_t& v) override {
        v = get(ram, a, 4);
        return accesses++ != failAt;
    }
    bool write(uint32_t a, uint32_t v) override {
        if (accesses++ == failAt) return false;
        put(ram, a, 4, v);
        return true;
    }
};

// Bits of the FSLW (UM60 Figure 8-6)
const uint32_t kMa = 1u << 27, kLk = 1u << 25, kIo = 1u << 15, kRe = 1u << 5;
const uint32_t kW1 = 1u << 23, kR1 = 1u << 24; // RW

enum Op {
    kLoad, kStore, kLoadPost, kStorePre, kMove, kAdd, kNot, kAddq, kBset, kShift, kAddx, kPointer, kTas, kCas,
    kMovesLoad, kMovesStore, kMovemLoad, kMovemStore, kFieldSet, kFieldGet, kJump, kPlpa, kPflush, kMovec, kOps
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    ModelMemory memory;
    Mmu mmu;
    m68k::Registers r;
    uint32_t sfc = 0, dfc = 0;
    // What the instruction does
    Walk walk;
    Bytes bytes;
    uint32_t fault = 0, faultAddress = 0; // FSLW, 0: none
    unsigned long faults = 0, walks = 0, hits = 0, second = 0, kinds[32] = {};

    Tester() : cpu(&bus), mmu(memory, k68060) {
        bus.cpu = &cpu;
        NAME("start");
        check("set68060()", cpu.set68060(&unit, &fpu), 1);
        check("setModel()", cpu.setModel(m68k::Model::M68060), 1);
        memset(bus.ram, 0, kSize);
        for (uint32_t v = 0; v < 256; v++) put(bus.ram, 4 * v, 4, v ? kHandler : kStack);
        for (uint32_t a = kCode; a < kStack; a += 2) put(bus.ram, a, 2, 0x4e71);
        cpu.reset();
    }
    void sync() { memcpy(memory.ram, bus.ram, kSize); }

    void registers(m68k::Mmu060Registers m) {
        check("setMmu060Registers()", cpu.setMmu060Registers(m), 1);
        mmu.setTc(m.tc);
        mmu.setUrp(m.urp);
        mmu.setSrp(m.srp);
        mmu.setTt(Mmu::kInstruction, 0, m.itt0);
        mmu.setTt(Mmu::kInstruction, 1, m.itt1);
        mmu.setTt(Mmu::kData, 0, m.dtt0);
        mmu.setTt(Mmu::kData, 1, m.dtt1);
        mmu.pflusha();
    }
    void flush() { // both ATCs of the Cpu
        m68k::Mmu060Registers m;
        cpu.getMmu060Registers(m);
        check("setMmu060Registers()", cpu.setMmu060Registers(m), 1);
    }
    void compareRegisters() {
        m68k::Mmu060Registers m;
        cpu.getMmu060Registers(m);
        check("TC", m.tc, mmu.tc());
        check("URP", m.urp, mmu.urp());
        check("SRP", m.srp, mmu.srp());
        check("ITT0", m.itt0, mmu.tt(Mmu::kInstruction, 0));
        check("ITT1", m.itt1, mmu.tt(Mmu::kInstruction, 1));
        check("DTT0", m.dtt0, mmu.tt(Mmu::kData, 0));
        check("DTT1", m.dtt1, mmu.tt(Mmu::kData, 1));
    }

    int dataFc() const { return r.sr & 0x2000 ? 5 : 1; }
    static uint32_t size060(int size) { return size == 1 ? 0u : size == 2 ? 1u << 21 : 2u << 21; }

    // Translates an operand; false: a fault. `physical`: the address of each byte
    struct Operand {
        uint32_t at;
        int size, fc;
        Kind kind;
        uint32_t rw;
        bool moves;
        uint32_t physical[5];
    };
    // LK for a search that ended with a bus error in its locked accesses
    static uint32_t lockedWalk(const Result& t) { return t.fslw & kTwe && t.walk.back().locked ? kLk : 0; }
    bool translate(Operand& o) {
        const uint32_t page = mmu.tc() & kTcP ? 0x2000 : 0x1000;
        const int first = std::min(o.size, (int)(page - (o.at & (page - 1))));
        for (int part = 0; part < 2; part++) {
            const int begin = part ? first : 0, end = part ? o.size : first;
            if (begin == end) break;
            const uint32_t at = o.at + (uint32_t)begin;
            const Result t = o.moves ? mmu.moves(at, o.fc, o.kind) : mmu.access(at, o.fc, o.kind);
            walk.insert(walk.end(), t.walk.begin(), t.walk.end());
            if (t.fault != kNone) {
                const bool alternate = (o.fc & 3) == 0 || (o.fc & 3) == 3;
                check("an alternate access does not fault", alternate, 0);
                fault = t.fslw | o.rw | size060(o.size) | (uint32_t)t.fc << 16 | (part ? kMa : 0) |
                        lockedWalk(t);
                faultAddress = o.at;
                return false;
            }
            if (part) second++;
            if (t.walk.empty() && t.physical != at) hits++;
            for (int i = begin; i < end; i++) o.physical[i] = t.physical + (uint32_t)(i - begin);
            o.fc = t.fc;
        }
        return true;
    }
    void log(const Operand& o, bool write) {
        for (int i = 0; i < o.size; i++) {
            if ((o.physical[i] & kMask) >= kFrames) bytes.insert(Byte{o.physical[i], write, o.fc});
        }
    }
    bool read(uint32_t at, int size) {
        Operand o = {at, size, dataFc(), kRead, kR1, false, {}};
        if (!translate(o)) return false;
        log(o, false);
        return true;
    }
    bool write(uint32_t at, int size) {
        Operand o = {at, size, dataFc(), kWrite, kW1, false, {}};
        if (!translate(o)) return false;
        log(o, true);
        return true;
    }
    bool modify(uint32_t at, int size) {
        Operand o = {at, size, dataFc(), kRead, kR1 | kW1, false, {}};
        if (!translate(o)) return false;
        log(o, false);
        o.kind = kWrite;
        if (!translate(o)) return false;
        log(o, true);
        return true;
    }
    bool locked(uint32_t at, int size) {
        Operand o = {at, size, dataFc(), kReadModifyWrite, kR1 | kW1, false, {}};
        if (!translate(o)) return false; // before the lock
        log(o, false);
        log(o, true);
        return true;
    }
    bool moves(uint32_t at, int size, bool store) {
        Operand o = {at, size, (int)(store ? dfc : sfc), store ? kWrite : kRead, store ? kW1 : kR1, true, {}};
        if (!translate(o)) return false;
        log(o, store);
        return true;
    }

    // The instruction at kCode on both. variant: PLPA, PFLUSH: which one; MOVEC: the register
    void step(Op op, int size, int variant, int failWalk) {
        NAME("op %d size %d variant %x sr %x A0 %08lx A1 %08lx SFC %lu DFC %lu TC %04lx fail %d", (int)op, size,
             (unsigned)variant, (unsigned)r.sr, (unsigned long)r.a[0], (unsigned long)r.a[1], (unsigned long)sfc,
             (unsigned long)dfc, (unsigned long)mmu.tc(), failWalk);
        walk.clear();
        bytes.clear();
        fault = 0;
        memory.accesses = 0;
        memory.failAt = failWalk;
        const uint32_t move = size == 1 ? 0x1000 : size == 2 ? 0x3000 : 0x2000, a0 = r.a[0], a1 = r.a[1];
        const uint32_t field = (size == 1 ? 0u : size == 2 ? 1u : 2u) << 6;
        uint32_t words = 0;
        uint32_t newA0 = a0, target = 0, jumpFault = 0, value[4] = {};
        bool secondFetch = false;
        std::vector<uint32_t> fetches;
        switch (op) {
        case kLoad: words = (move | 0x0210) << 16; read(a0, size); break;
        case kStore: words = (move | 0x0080) << 16; write(a0, size); break;
        case kLoadPost: words = (move | 0x0218) << 16; read(a0, size), newA0 += (uint32_t)size; break;
        case kStorePre: words = (move | 0x0100) << 16; newA0 -= (uint32_t)size, write(newA0, size); break;
        case kMove: words = (move | 0x0290) << 16; read(a0, size) && write(a1, size); break;
        case kAdd: words = (0xd110 | field) << 16; modify(a0, size); break;
        case kNot: words = (0x4610 | field) << 16; modify(a0, size); break;
        case kAddq: words = (0x5290u - 0x80 + field) << 16; modify(a0, size); break;
        case kBset: words = 0x08d00003; modify(a0, 1); break;
        case kShift: words = 0xe3d0u << 16; modify(a0, 2); break; // LSL.W (A0)
        case kAddx: // ADDX -(A1),-(A0)
            words = (0xd109 | field) << 16;
            newA0 -= (uint32_t)size;
            read(a1 - (uint32_t)size, size) && modify(newA0, size);
            break;
        case kPointer: // ADD.B D0,([A0])
            words = 0xd1300000 | 0x0151;
            read(a0, 4) && modify(a1, 1); // the pointer is A1 (testRandom())
            break;
        case kTas: words = 0x4ad0u << 16; locked(a0, 1); break;
        case kCas: words = (0x08d0u + 8 * (field + 0x40)) << 16 | 0x0081; locked(a0, size); break;
        case kMovesLoad: words = (0x0e10 | field) << 16 | 0x3000; moves(a0, size, false); break;
        case kMovesStore: words = (0x0e10 | field) << 16 | 0x0800; moves(a0, size, true); break;
        case kMovemLoad: // MOVEM.L (A0),D0/D1/A0/A1: the base register too
            words = 0x4cd00303;
            for (uint32_t i = 0; i < 4 && !fault; i++) {
                Operand o = {a0 + 4 * i, 4, dataFc(), kRead, kR1, false, {}};
                if (!translate(o)) break;
                log(o, false);
                value[i] = 0;
                for (uint32_t p : {o.physical[0], o.physical[1], o.physical[2], o.physical[3]})
                    value[i] = value[i] << 8 | get(bus.ram, p, 1);
            }
            break;
        case kMovemStore:
            words = 0x48d00303;
            for (uint32_t i = 0; i < 4 && !fault; i++) write(a0 + 4 * i, 4);
            break;
        case kFieldSet: // BFSET (A0){4:32}: two operands to read, split at the long word, and one to write
        case kFieldGet: { // BFEXTU (A0){4:32},D3
            const bool set = op == kFieldSet;
            words = set ? 0xeed00100 : 0xe9d03100;
            const int first = 4 - (int)(a0 & 3);
            for (int part = 0; part < 2 && !fault; part++) {
                Operand o = {part ? a0 + (uint32_t)first : a0, part ? 5 - first : first, dataFc(), kRead,
                             set ? kR1 | kW1 : kR1, false, {}};
                if (translate(o)) {
                    log(o, false);
                } else { // one operand for the frame
                    fault = (fault & ~(3u << 21)) | 2u << 21 | (part ? kMa : 0);
                    faultAddress = a0;
                }
            }
            Operand o = {a0, 5, dataFc(), kWrite, kR1 | kW1, false, {}};
            if (set && !fault && translate(o)) log(o, true);
            break;
        }
        case kJump: { // JMP (A0): the long words of the first two words there
            words = 0x4ed0u << 16;
            target = a0;
            const int fc = dataFc() + 1;
            for (uint32_t at = a0 & ~3u; at <= ((a0 + 2) & ~3u) && !jumpFault; at += 4) {
                const Result t = mmu.access(at, fc, kRead);
                walk.insert(walk.end(), t.walk.begin(), t.walk.end());
                if (t.fault == kNone) {
                    if ((t.physical & kMask) >= kFrames) fetches.push_back(t.physical);
                } else {
                    secondFetch = at != (a0 & ~3u);
                    jumpFault = t.fslw | kR1 | 2u << 21 | (uint32_t)fc << 16 | kIo | lockedWalk(t);
                }
            }
            break;
        }
        case kPlpa: {
            words = (variant ? 0xf588u : 0xf5c8u) << 16;
            const Result t = mmu.plpa(a0, (int)dfc, variant != 0);
            walk = t.walk;
            if (t.fault == kNone) {
                newA0 = t.physical;
            } else {
                fault = t.fslw | (variant ? kW1 : kR1) | (uint32_t)t.fc << 16 | lockedWalk(t);
                faultAddress = a0;
            }
            break;
        }
        case kPflush:
            words = (0xf500u | (uint32_t)variant << 3) << 16;
            if (variant == 0) mmu.pflushn(a0, (int)dfc);
            else if (variant == 1) mmu.pflush(a0, (int)dfc);
            else if (variant == 2) mmu.pflushan();
            else mmu.pflusha();
            break;
        case kMovec: // MOVEC D0,Rc
            words = 0x4e7b0000 | (uint32_t)variant;
            switch (variant) {
            case 0x003: mmu.setTc(r.d[0]); break;
            case 0x004: mmu.setTt(Mmu::kInstruction, 0, r.d[0]); break;
            case 0x006: mmu.setTt(Mmu::kData, 0, r.d[0]); break;
            case 0x806: mmu.setUrp(r.d[0]); break;
            case 0x807: mmu.setSrp(r.d[0]); break;
            }
            break;
        case kOps: return;
        }
        put(bus.ram, kCode, 4, words & 0xffff ? words : words | 0x4e71);
        r.pc = kCode;
        r.prefetch[0] = (uint16_t)(words >> 16);
        r.prefetch[1] = (uint16_t)get(bus.ram, kCode + 2, 2);
        cpu.setRegisters(r);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = sfc;
        c.dfc = dfc;
        check("setControlRegisters()", cpu.setControlRegisters(c), 1);
        bus.walk.clear();
        bus.bytes.clear();
        bus.fetches.clear();
        bus.failWalk = failWalk;
        cpu.step();
        bus.failWalk = memory.failAt = -1;

        checkWalk(bus.walk, walk);
        check("bus lock after the instruction", bus.locked, 0);
        if (!(bus.bytes == bytes)) check("the bytes read and written: number, or their addresses", 0, 1);
        if (bus.fetches != fetches) check("the long words fetched", 0, 1);
        check("halted", cpu.halted(), 0);
        compareRegisters();
        walks += !walk.empty();
        m68k::Registers now;
        cpu.getRegisters(now);
        if (fault) return frame(now, kCode, fault, faultAddress);
        if (op == kMovemLoad) {
            const uint32_t loaded[4] = {now.d[0], now.d[1], now.a[0], now.a[1]};
            for (int i = 0; i < 4; i++) check("MOVEM's registers", loaded[i], value[i]);
        } else {
            check("A0", now.a[0], newA0);
        }
        check("PC", now.pc, op == kJump ? target : kCode + (words & 0xffff ? 4u : 2u));
        if (jumpFault && !secondFetch) { // when the first word is to be executed
            cpu.step();
            cpu.getRegisters(now);
            frame(now, target, jumpFault, target);
        }
    }

    void frame(const m68k::Registers& now, uint32_t pc, uint32_t fslw, uint32_t address) {
        faults++;
        for (int i = 0; i < 32; i++) kinds[i] += fslw >> i & 1;
        const uint32_t sp = now.ssp;
        for (int i = 0; i < 8; i++) check("Dn as before", now.d[i], r.d[i]);
        for (int i = 0; i < 7; i++) check("An as before", now.a[i], r.a[i]);
        check("USP as before", now.usp, r.usp);
        check("SSP", sp, r.ssp - 16);
        check("SR in the frame", get(bus.ram, sp, 2), r.sr);
        check("PC in the frame", get(bus.ram, sp + 2, 4), pc);
        check("format and vector", get(bus.ram, sp + 6, 2), 0x4008);
        check("fault address", get(bus.ram, sp + 8, 4), address);
        check("FSLW", get(bus.ram, sp + 12, 4), fslw);
        check("PC", now.pc, kHandler);
    }
};

Tester t;

// A tree with every kind of descriptor. Physical addresses have random bits above the 256 KB
void fillTables(Random& g) {
    for (uint32_t a = kTables; a < kPages; a += 4) {
        const bool root = a < kPointers;
        const uint32_t table = root ? kPointers + 0x200 * (uint32_t)g.below(4) : kPages + 0x100 * (uint32_t)g.below(8);
        put(t.bus.ram, a, 4, (g.next() & ~kMask) | table | (g.chance(94) ? 2 : 0) | (g.next() & 1) |
                                 (g.chance(5) ? kW : 0) | (g.chance(70) ? kU : 0));
    }
    for (uint32_t a = kPages; a < kPages + 0x900; a += 4) { // the last 0x100 are targets of indirect descriptors
        const int kind = g.below(20);
        uint32_t d = (g.next() & ~kMask) | kFrames | (g.next() & 0x1f7fc);
        if (!g.chance(25)) d &= ~kW;
        d = (d & ~kS) | (g.chance(15) ? kS : 0);
        d |= kind == 0 ? 0 : kind < 3 ? 2 : g.chance(50) ? 1 : 3;
        if (kind == 1 || kind == 2) d = (g.next() & ~kMask) | (kPages + 0x800 + 4 * (uint32_t)g.below(64)) | 2;
        put(t.bus.ram, a, 4, d);
    }
    t.sync();
}

uint32_t randomTt(Random& g) {
    uint32_t v = g.next() & 0x070fe364;
    if (g.chance(60)) v &= ~kTtE;
    return v | 0x10000000; // with a mask that keeps it away from the stack
}

void testRandom(long steps, uint64_t seed) {
    Random g(seed);
    uint32_t pool[8] = {}, page = 0x1000;
    unsigned long before = t.faults;
    for (long n = 0; n < steps && failures < 40; n++) {
        if (n % 64 == 0) {
            if (n % 512 == 0) fillTables(g);
            // Bits 17-16 = 10: an address that is not translated is that of a page too
            for (uint32_t& p : pool) p = (g.next() & 0x1ffcffff) | 0x10020000;
            for (int i = 4; i < 8; i++) pool[i] = pool[i - 4] ^ 1u << (12 + g.below(4)); // often in the same tables
            m68k::Mmu060Registers m;
            m.tc = (g.next() & 0x3ffe) | (g.chance(85) ? kTcE : 0) | (g.chance(50) ? kTcP : 0);
            if (g.chance(60)) m.tc &= ~(kTcNad | kTcNai);
            m.urp = (g.next() & ~kMask) | kRoots;
            m.srp = (g.next() & ~kMask) | kRoots | 0x200;
            m.itt0 = randomTt(g);
            m.itt1 = 0x0000c000; // the code
            m.dtt0 = randomTt(g);
            m.dtt1 = 0x0000a000; // vectors and stack, supervisor only
            t.registers(m);
            page = m.tc & kTcP ? 0x2000 : 0x1000;
        }
        memset(&t.r, 0, sizeof t.r);
        for (uint32_t& d : t.r.d) d = g.next();
        for (uint32_t& a : t.r.a) a = g.next();
        t.r.ssp = kStack;
        t.r.usp = g.next();
        t.r.sr = (uint16_t)((g.next() & 0x071f) | (g.chance(50) ? 0x2000 : 0));
        for (int i = 0; i < 2; i++) {
            const uint32_t base = pool[g.below(8)];
            t.r.a[i] = g.chance(25) ? (base & ~(page - 1)) + page - 8 + (uint32_t)g.below(8)
                                    : (base & ~0xffu) + 8 + (uint32_t)g.below(0xf8); // -(An) stays there
        }
        t.sfc = (uint32_t)g.below(8);
        t.dfc = (uint32_t)g.below(8);
        const Op op = (Op)g.below(kOps);
        int size = 1 << g.below(3), variant = 0;
        if (op == kTas || op == kBset) size = 1;
        if (op == kCas) t.r.a[0] &= ~(uint32_t)(size - 1);
        if (op == kJump) t.r.a[0] &= ~1u;
        if (op == kPlpa) variant = g.below(2);
        if (op == kPflush) variant = g.chance(80) ? g.below(2) : g.below(4);
        if (op >= kPlpa || op == kMovesLoad || op == kMovesStore) t.r.sr |= 0x2000;
        if (op == kMovec) {
            static const int kControls[] = {0x003, 0x003, 0x004, 0x006, 0x806, 0x807};
            variant = kControls[g.below(6)];
            uint32_t v = randomTt(g) | (g.next() & 0x1c9b); // bits that do not exist
            if (variant == 0x003) v = (g.next() & 0xffffbfff) | (t.mmu.tc() & kTcP) | (g.chance(85) ? kTcE : 0);
            if (variant == 0x806) v = (g.next() & ~kMask) | kRoots | (g.next() & 0x1ff);
            if (variant == 0x807) v = (g.next() & ~kMask) | kRoots | 0x200 | (g.next() & 0x1ff);
            t.r.d[0] = v;
        }
        if (op == kPointer) { // the pointer is A1. Put it where the model finds A0
            t.r.a[0] &= ~3u;
            t.sync();
            Mmu copy = t.mmu;
            const Result p = copy.access(t.r.a[0], t.dataFc(), kRead);
            if (p.fault == kNone) put(t.bus.ram, p.physical, 4, t.r.a[1]);
        }
        t.sync(); // the data of the instructions before: the model has no values
        t.step(op, size, variant, g.chance(5) ? g.below(8) : -1);
        // The tables of both are the same
        if (memcmp(t.bus.ram + kTables, t.memory.ram + kTables, kFrames - kTables)) check("the tables", 0, 1);
    }
    check("faults: enough", t.faults - before > (unsigned long)steps / 20, 1);
}

// The registers after a reset (UM60 4-4, 4-6)
void testReset() {
    NAME("reset");
    m68k::Mmu060Registers m;
    m.tc = 0xfffe;
    m.urp = m.srp = kRoots;
    m.itt0 = m.itt1 = m.dtt0 = m.dtt1 = 0x12ffe364;
    t.registers(m);
    t.cpu.reset();
    t.cpu.getMmu060Registers(m);
    check("TC", m.tc, 0); // UM60 4-4
    check("the TTRs without E", (m.itt0 ^ 0x12ff6364) | (m.itt1 ^ 0x12ff6364) | (m.dtt0 ^ 0x12ff6364) |
                                    (m.dtt1 ^ 0x12ff6364), 0);
    check("the reset vector is not translated", t.cpu.halted(), 0);
    t.mmu.reset();
}

// Runs `count` instructions of the words at kCode without tables; the access to `fail` has a bus error
m68k::Registers runWords(std::initializer_list<uint32_t> words, uint32_t fail, int count) {
    m68k::Mmu060Registers m;
    memset(&m, 0, sizeof m);
    t.registers(m);
    uint32_t at = kCode;
    for (uint32_t w : words) put(t.bus.ram, at, 2, w), at += 2;
    memset(&t.r, 0, sizeof t.r);
    t.r.sr = 0x2700;
    t.r.ssp = kStack;
    t.r.pc = kCode;
    t.r.a[0] = 0x21001;
    t.r.a[1] = 0x21000;
    t.r.prefetch[0] = (uint16_t)get(t.bus.ram, kCode, 2);
    t.r.prefetch[1] = (uint16_t)get(t.bus.ram, kCode + 2, 2);
    t.cpu.setRegisters(t.r);
    t.bus.failAddress = fail;
    while (count--) t.cpu.step();
    t.bus.failAddress = 1;
    m68k::Registers now;
    t.cpu.getRegisters(now);
    return now;
}

// The address, RW and MA of frame $4, and when a failed fetch counts, with literal values from the manual
void testFrame() {
    const uint32_t kFc5 = 5u << 16, kFc6 = 6u << 16, kLong = 2u << 21, kWordSize = 1u << 21, kWe = 1u << 4;
    // UM60 8-22: "the fault address points to the initial logical address calculated by the integer unit regardless of
    // which bus cycle actually faulted"; MA: "the second or later access of a misaligned transfer"
    NAME("a long word at $21001, a bus error at $21002");
    t.frame(runWords({0x2410, 0x4e71}, 0x21002, 1), kCode, kMa | kR1 | kLong | kFc5 | kRe, 0x21001);
    NAME("the same for a write");
    t.frame(runWords({0x2081, 0x4e71}, 0x21002, 1), kCode, kMa | kW1 | kLong | kFc5 | kWe, 0x21001);
    // UM60 8-22: "for instruction extension word faults, this field points to the logical address of the instruction
    // opword and not the extension word"; IO, MA = 1, 1
    NAME("the third word of MOVE.L #n,D0, on another long word");
    t.frame(runWords({0x203c, 0x1234, 0x5678, 0x4e71}, kCode + 4, 1), kCode, kMa | kIo | kR1 | kLong | kFc6 | kRe,
            kCode);
    // UM60 8-23: read-modify-write "does not imply a locked sequence", with ADD D0,<ea> as the example
    NAME("ADD.W D0,(A1), the read");
    t.frame(runWords({0xd151, 0x4e71}, 0x21000, 1), kCode, kR1 | kW1 | kWordSize | kFc5 | kRe, 0x21000);
    // A word that could not be fetched counts when it is used (UM60 5-12, 8-21)
    const uint32_t kOpword = kIo | kR1 | kLong | kFc6 | kRe;
    NAME("NOP, RTS before words that cannot be read");
    put(t.bus.ram, kStack, 4, kCode + 0x100);
    m68k::Registers now = runWords({0x4e71, 0x4e75}, kCode + 4, 2);
    check("RTS", now.pc, kCode + 0x100);
    NAME("JMP to a word that cannot be read");
    now = runWords({0x4ef9, 0x0000, 0x3000}, 0x3000, 2);
    check("PC in the frame", get(t.bus.ram, now.ssp + 2, 4), 0x3000);
    check("fault address", get(t.bus.ram, now.ssp + 8, 4), 0x3000);
    check("FSLW", get(t.bus.ram, now.ssp + 12, 4), kOpword);
    NAME("TRAP #0, whose handler cannot be read");
    put(t.bus.ram, 4 * 32, 4, 0x3000);
    now = runWords({0x4e40, 0x4e71}, 0x3000, 2);
    check("PC in the frame", get(t.bus.ram, now.ssp + 2, 4), 0x3000);
    check("PC in the frame of the TRAP", get(t.bus.ram, now.ssp + 16 + 2, 4), kCode + 2);
    put(t.bus.ram, 4 * 32, 4, kHandler);
}

// A tree that maps the first 64 pages to themselves, for both root pointers, with U and M set. Page `invalid` is not
// there; `bits` are those of the page at $20000
void mapPages(uint32_t invalid, uint32_t bits = 0x19) {
    memset(t.bus.ram + kTables, 0, kFrames - kTables);
    put(t.bus.ram, kRoots, 4, kPointers | 0xb);
    put(t.bus.ram, kPointers, 4, kPages | 0xb);
    for (uint32_t i = 0; i < 64; i++)
        put(t.bus.ram, kPages + 4 * i, 4, i << 12 | (i == invalid ? 0 : i == 32 ? bits : 0x19));
    m68k::Mmu060Registers m;
    memset(&m, 0, sizeof m);
    m.tc = kTcE;
    m.srp = m.urp = kRoots;
    check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
}

// The words after the first one of a handler, on a page that is not there or with a bus error: they count when they are
// used (UM60 8-5), the long word with the first one is a double fault (Figure 8-1)
void testHandlerFetch() {
    m68k::Registers now;
    for (int kind = 0; kind < 6; kind++) { // 0, 1: an access error; 2, 3: an address error; 4, 5: reset
        for (int paged = 0; paged < (kind < 4 ? 2 : 1); paged++) {
            const bool first = kind & 1;
            NAME("handler of kind %d, %s", kind, paged ? "invalid page" : "bus error");
            const uint32_t handler = first ? 0x3000 : 0x2ffe;
            put(t.bus.ram, 0x2ffe, 2, 0x60fe); // BRA.S to itself
            for (uint32_t v : {1u, 2u, 3u}) put(t.bus.ram, 4 * v, 4, handler);
            // MOVE.L ($3000).L,D0 or JMP ($3001).L
            runWords({kind < 2 ? 0x2039u : 0x4ef9u, 0x0000, kind < 2 ? 0x3000u : 0x3001u, 0x4e71}, 1, 0);
            if (paged) mapPages(3);
            else t.bus.failAddress = 0x3000;
            if (kind < 4) t.cpu.step();
            else t.cpu.reset();
            check("halted", t.cpu.halted(), first);
            if (!first) {
                for (int i = 0; i < 3; i++) {
                    t.cpu.getRegisters(now);
                    check("PC", now.pc, handler);
                    t.cpu.step();
                }
                check("halted later", t.cpu.halted(), 0);
            }
            t.bus.failAddress = 1;
            for (uint32_t v : {1u, 2u, 3u}) put(t.bus.ram, 4 * v, 4, kHandler);
            put(t.bus.ram, 0x2ffe, 2, 0x4e71);
            t.cpu.reset();
        }
    }
}

// M and LK, with literal values
void testHistory() {
    const uint32_t descriptor = kPages + 4 * 32, kTw = 1u << 6;
    NAME("ADD.W D0,(A1): a bus error on the read leaves M clear (UM60 4-13: only a locked read counts as a write)");
    runWords({0xd151, 0x4e71}, 1, 0);
    mapPages(64, 0x09);
    t.cpu.setRegisters([] { t.r.a[1] = 0x20000; return t.r; }());
    t.bus.failAddress = 0x20000;
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    t.frame(now, kCode, kR1 | kW1 | 1u << 21 | 5u << 16 | kRe, 0x20000);
    check("the descriptor", get(t.bus.ram, descriptor, 4), 0x20009);
    t.bus.failAddress = 1;
    t.cpu.setRegisters(t.r);
    t.cpu.step();
    check("the descriptor after the write", get(t.bus.ram, descriptor, 4), 0x20019);

    // MOVE.L (A1),D2 with U clear in the page descriptor: three reads, then the locked read and write (Figure 4-9)
    for (int fail = 0; fail < 5; fail++) {
        NAME("a bus error at access %d of a table search", fail);
        runWords({0x2411, 0x4e71}, 1, 0);
        mapPages(64, 0x01);
        t.r.a[1] = 0x20000;
        m68k::Mmu060Registers m;
        t.cpu.getMmu060Registers(m);
        m.itt0 = 0x0000c000; // no search for the instructions
        check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
        t.cpu.setRegisters(t.r);
        t.bus.walk.clear();
        t.bus.failWalk = fail;
        t.cpu.step();
        t.bus.failWalk = -1;
        t.cpu.getRegisters(now);
        t.frame(now, kCode, (fail >= 3 ? kLk : 0) | kR1 | 2u << 21 | 5u << 16 | kTw, 0x20000);
    }
    NAME("BFSET ($20FFC){4:32}, whose second page cannot be written: nothing is written");
    runWords({0xeed1, 0x0100}, 1, 0);
    mapPages(33);
    put(t.bus.ram, kPages + 4 * 33, 4, 0x21000 | 0x1d);
    put(t.bus.ram, 0x20ffc, 4, 0);
    t.r.a[1] = 0x20ffc;
    t.cpu.setRegisters(t.r);
    t.cpu.step();
    t.cpu.getRegisters(now);
    t.frame(now, kCode, kMa | kR1 | kW1 | 2u << 21 | 5u << 16 | 0x80, 0x20ffc);
    check("the first long word", get(t.bus.ram, 0x20ffc, 4), 0);

    NAME("BFSET ($20FFC){4:32} without translation");
    put(t.bus.ram, 0x21000, 4, 0);
    runWords({0xeed1, 0x0100}, 1, 0);
    t.r.a[1] = 0x20ffc;
    t.cpu.setRegisters(t.r);
    t.cpu.step();
    check("the first long word", get(t.bus.ram, 0x20ffc, 4), 0x0fffffff);
    check("the second long word", get(t.bus.ram, 0x21000, 4), 0xf0000000);
}

// MOVEC to TC: the next instruction comes through the new translation, although its words had been read before
void testNewTranslation() {
    NAME("MOVEC D0,TC turns the translation on: the next instruction is that of the new page");
    put(t.bus.ram, 0x22004, 4, 0x74024e71); // MOVEQ #2,D2 in the page that the table has for kCode
    runWords({0x4e7b, 0x0003, 0x7401, 0x4e71}, 1, 0); // MOVEC D0,TC; MOVEQ #1,D2
    mapPages(64);
    put(t.bus.ram, kPages + 4 * 1, 4, 0x22019);
    m68k::Mmu060Registers m;
    t.cpu.getMmu060Registers(m);
    m.tc = 0;
    check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
    t.r.d[0] = kTcE;
    t.cpu.setRegisters(t.r);
    t.cpu.step();
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("D2", now.d[2], 2);
    check("PC", now.pc, kCode + 6);
    put(t.bus.ram, 0x22004, 4, 0);
}

// The table searches go past the data cache (UM60 5-9): they read a descriptor from memory although a dirty line has
// another one, and their write of M does not change the line
void testSearchPastCache() {
    const uint32_t descriptor = kPages + 4 * 33;
    m68k::ControlRegisters c;
    t.cpu.getControlRegisters(c);
    for (int write = 0; write < 2; write++) {
        NAME("a search for a %s, the descriptor in a line of the data cache", write ? "write" : "read");
        runWords({0xf4d8, 0x4e71}, 1, 1); // CINVA BC
        put(t.bus.ram, 0x21000, 4, 0x11111111);
        put(t.bus.ram, 0x22000, 4, 0x22222222);
        // MOVE.L D1,(A0) or MOVE.L (A0),D3; MOVE.L (A1),D2 or MOVE.L D1,(A1); MOVE.L (A0),D4
        runWords({write ? 0x2610u : 0x2081u, write ? 0x2281u : 0x2411u, 0x2810, 0x4e71}, 1, 0);
        mapPages(64);
        put(t.bus.ram, kPages + 4 * (kPages >> 12), 4, (kPages & ~0xfffu) | 0x39); // its own page: copyback
        put(t.bus.ram, descriptor, 4, write ? 0x21009 : 0x21019); // M clear for the write
        t.flush();
        c.cacr = 0x80000000; // EDC
        check("setControlRegisters()", t.cpu.setControlRegisters(c), 1);
        t.r.a[0] = descriptor;
        t.r.d[1] = 0x22019;
        t.cpu.setRegisters(t.r);
        for (int i = 0; i < 3; i++) t.cpu.step();
        m68k::Registers now;
        t.cpu.getRegisters(now);
        check("PC", now.pc, kCode + 6);
        if (write) {
            check("the descriptor in memory", get(t.bus.ram, descriptor, 4), 0x21019);
            check("the descriptor in the line", now.d[4], 0x21009);
        } else {
            check("the page of the descriptor in memory", now.d[2], 0x11111111);
            check("the descriptor in the line", now.d[4], 0x22019);
        }
        c.cacr = 0;
        check("setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    }
    runWords({0xf4d8, 0x4e71}, 1, 1);
}

// Sets the registers for the instruction of runWords() at A1 on mapPages(), U and M of its pages clear, `tc` in TC
void onPages(uint32_t a1, uint32_t tc) {
    mapPages(64, 0x01);
    put(t.bus.ram, kPages + 4 * 33, 4, 0x21001);
    m68k::Mmu060Registers m;
    t.cpu.getMmu060Registers(m);
    m.tc |= tc;
    m.itt0 = 0x0000c000; // no search for the instructions
    check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
    t.r.a[1] = a1;
    t.cpu.setRegisters(t.r);
    t.bus.data = 0;
}

// A bus error at each data access of an instruction in turn, those of its table searches too
void testEachAccess() {
    const uint32_t kTw = 1u << 6, kWe = 1u << 4;
    m68k::Registers now;
    put(t.bus.ram, kHandler, 2, 0x4e73); // RTE
    for (int k = 0;; k++) {
        NAME("TAS (A1), a bus error at access %d", k);
        runWords({0x4ad1, 0x4e71}, 1, 0);
        onPages(0x20000, 0);
        t.bus.failData = k;
        t.cpu.step();
        t.bus.failData = -1;
        t.cpu.getRegisters(now);
        if (now.pc != kHandler) {
            check("accesses: 3 of the search, 1 write of U and M, 2 of the operand", (unsigned long)k, 6);
            break;
        }
        // The translation comes before the lock of TAS, and a write that sets U and M is a plain one (UM60 Table 4-1)
        t.frame(now, kCode, (k >= 4 ? kLk : 0) | kR1 | kW1 | 5u << 16 | (k < 4 ? kTw : k == 4 ? kRe : kWe), 0x20000);
    }
    // CAS.L D1,D2,(A1), equal or not: it always writes, and the bus errors are those of TAS
    for (int equal = 0; equal < 2; equal++) {
        for (int k = 0;; k++) {
            NAME("CAS.L D1,D2,(A1), %s, a bus error at access %d", equal ? "equal" : "not equal", k);
            runWords({0x0ed1, 0x0081, 0x4e71}, 1, 0);
            t.r.d[1] = equal ? 0x12345678 : 0x12345679;
            t.r.d[2] = 0x9abcdef0;
            onPages(0x20000, 0);
            put(t.bus.ram, 0x20000, 4, 0x12345678);
            t.bus.failData = k;
            t.cpu.step();
            t.bus.failData = -1;
            t.cpu.getRegisters(now);
            check("the lock is released", t.bus.locked, 0);
            const bool done = now.pc != kHandler;
            check("the operand", get(t.bus.ram, 0x20000, 4), done && equal ? 0x9abcdef0 : 0x12345678);
            if (done) {
                check("accesses: 3 of the search, 1 write of U and M, 2 of the operand", (unsigned long)k, 6);
                check("D1", now.d[1], 0x12345678);
                break;
            }
            t.frame(now, kCode, (k >= 4 ? kLk : 0) | kR1 | kW1 | 2u << 21 | 5u << 16 |
                                    (k < 4 ? kTw : k == 4 ? kRe : kWe), 0x20000);
        }
    }
    // BFCHG (A1){4:32} on two pages, and on one. After RTE it has to change the field once
    for (int i = 0; i < 4; i++) {
        const uint32_t at = i & 1 ? 0x20100 : 0x20ffc, tc = i & 2 ? kTcNad : 0;
        int lost = 0;
        for (int k = 0;; k++) {
            NAME("BFCHG ($%lx){4:32}, NAD %d, a bus error at access %d", (unsigned long)at, i >> 1, k);
            runWords({0xead1, 0x0100, 0x4e71}, 1, 0);
            put(t.bus.ram, at, 4, 0x12345678);
            put(t.bus.ram, at + 4, 4, 0x9abcdef0);
            onPages(at, tc);
            t.bus.failData = k;
            t.cpu.step();
            t.bus.failData = -1;
            t.cpu.getRegisters(now);
            const bool failed = now.pc == kHandler;
            const uint32_t fslw = get(t.bus.ram, now.ssp + 12, 4);
            if (failed) {
                t.cpu.step();
                t.cpu.step();
                t.cpu.getRegisters(now);
            }
            check("PC", now.pc, kCode + 4);
            // Only the write of the last byte itself comes after a write: not recoverable (UM60 8-25)
            const bool half = failed && (fslw & (kWe | kMa)) == (kWe | kMa);
            lost += half;
            check("the first long word", get(t.bus.ram, at, 4), half ? 0x12345678 : 0x1dcba987);
            check("the last byte", get(t.bus.ram, at + 4, 4), 0x6abcdef0);
            check("the first descriptor", get(t.bus.ram, kPages + 4 * 32, 4), 0x20019);
            check("the second descriptor", get(t.bus.ram, kPages + 4 * 33, 4), i & 1 ? 0x21001 : 0x21019);
            if (!failed) {
                check("accesses", k > 8, 1);
                break;
            }
        }
        check("bus errors after the first write", (unsigned long)lost, 1);
    }
    put(t.bus.ram, kHandler, 2, 0x4e71);
    t.cpu.reset();
}

// An operand on two pages of which only one is in a fast page of the host: each half goes to its own memory, and only
// the other one to the Bus. The pages at $20000 and $21000 are physical $20000 and $30000, as a fast page has 64 KB
void testHalfFastPage() {
    static uint8_t host[0x10000];
    m68k::Registers now;
    for (int fast = 0; fast < 2; fast++) { // the half in the fast page
        const uint32_t base = fast ? 0x30000 : 0x20000;
        for (int split = 1; split < 4; split++) {
            for (int write = 0; write < 2; write++) {
                NAME("MOVE.L %s, %d bytes on the first page, the %s half in a fast page", write ? "D1,(A1)" : "(A1),D1",
                     split, fast ? "second" : "first");
                runWords({write ? 0x2281u : 0x2211u, 0x4e71}, 1, 0);
                onPages(0x21000 - (uint32_t)split, 0);
                put(t.bus.ram, kPages + 4 * 33, 4, 0x30001);
                uint32_t at[4]; // the physical address of each byte
                for (int i = 0; i < 4; i++) {
                    at[i] = i < split ? 0x21000 - (uint32_t)split + (uint32_t)i : 0x30000 + (uint32_t)(i - split);
                    t.bus.ram[at[i]] = (uint8_t)(0xb0 + i);
                    host[at[i] & 0xffff] = (uint8_t)(0xf0 + i);
                }
                t.r.d[1] = 0x12345678;
                t.cpu.setRegisters(t.r);
                t.cpu.setFastPage(true, (int)(base >> 16), host, host);
                t.bus.bytes.clear();
                t.cpu.step();
                t.cpu.clearFastPages();
                t.cpu.getRegisters(now);
                check("PC", now.pc, kCode + 2);
                Bytes want;
                uint32_t value = 0;
                for (int i = 0; i < 4; i++) {
                    const bool here = (at[i] & ~0xffffu) == base;
                    const uint32_t part = 0x12345678u >> (24 - 8 * i) & 0xff;
                    if (!here) want.insert(Byte{at[i], write != 0, 5});
                    value = value << 8 | (uint32_t)((here ? 0xf0 : 0xb0) + i);
                    check("the byte on the Bus", t.bus.ram[at[i]], write && !here ? part : 0xb0u + (uint32_t)i);
                    check("the byte in the fast page", host[at[i] & 0xffff],
                          write && here ? part : 0xf0u + (uint32_t)i);
                }
                if (!write) check("D1", now.d[1], value);
                check("the bytes on the Bus", t.bus.bytes == want, 1);
            }
        }
    }
    t.cpu.reset();
}

// Bus errors of the access itself: TTR of the part that failed, TT for MOVES, and exception processing
void testBusErrors() {
    const uint32_t kLong = 2u << 21, kWe = 1u << 4, kFc5 = 5u << 16;
    m68k::Registers now;
    m68k::Mmu060Registers m;

    for (int ttr = 0; ttr < 2; ttr++) {
        NAME("the fetch of an opcode, translation on, %s", ttr ? "ITT0" : "DTT0");
        runWords({0x4e71, 0x4e71, 0x4e71, 0x4e71, 0x4e71}, 1, 0);
        memset(&m, 0, sizeof m);
        (ttr ? m.itt0 : m.dtt0) = 0x0000c000;
        check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
        t.bus.failAddress = kCode + 8;
        for (int i = 0; i < 5; i++) t.cpu.step();
        t.cpu.getRegisters(now);
        t.frame(now, kCode + 8, kIo | kR1 | kLong | 6u << 16 | kRe | (ttr ? kTtr : 0), kCode + 8);
    }

    NAME("MOVES.L (A1),D0 with SFC = 3: TT = 2 (UM60 8-22)");
    runWords({0x0e91, 0x0000}, 1, 0);
    m68k::ControlRegisters c;
    t.cpu.getControlRegisters(c);
    c.sfc = 3;
    check("setControlRegisters()", t.cpu.setControlRegisters(c), 1);
    t.bus.failAddress = 0x21000;
    t.cpu.step();
    t.cpu.getRegisters(now);
    t.frame(now, kCode, kR1 | kLong | 2u << 19 | 3u << 16 | kRe, 0x21000);

    for (int part = 0; part < 2; part++) {
        NAME("MOVE.L D1,($00FFFFFE), part %d fails, only the second one matches a TTR", part);
        runWords({0x2281, 0x4e71}, 1, 0);
        memset(&m, 0, sizeof m);
        m.dtt1 = 0x0100c000;
        check("setMmu060Registers()", t.cpu.setMmu060Registers(m), 1);
        t.r.a[1] = 0x00fffffe;
        t.cpu.setRegisters(t.r);
        t.bus.failAddress = part ? 0x01000000 : 0x00fffffe;
        t.cpu.step();
        t.cpu.getRegisters(now);
        t.frame(now, kCode, kW1 | kLong | kFc5 | kWe | (part ? kMa | kTtr : 0), 0x00fffffe);
    }

    for (int i = 0; i < 3; i++) {
        const int level = i ? 7 : 3, mask = i == 2 ? 7 : 0; // level 7 comes again also with mask 7
        NAME("an interrupt of level %d, mask %d, whose vector cannot be read comes again after RTE", level, mask);
        const uint32_t vector = 4 * (24 + (uint32_t)level), other = 0x3000;
        runWords({0x4e71, 0x4e71, 0x4e71}, 1, 0);
        t.r.sr = 0x2000u | (uint32_t)mask << 8;
        t.cpu.setRegisters(t.r);
        put(t.bus.ram, vector, 4, other);
        put(t.bus.ram, kHandler, 2, 0x4e73); // RTE
        t.cpu.step(); // the first instruction after an exception: no interrupt before it
        t.bus.failAddress = vector;
        t.cpu.setIPL(level);
        t.cpu.step();
        t.bus.failAddress = 1;
        t.cpu.getRegisters(now);
        t.frame(now, kCode + 2, kR1 | kLong | kFc5 | kRe, vector);
        check("SR in the handler", now.sr, 0x2000u | (uint32_t)level << 8);
        t.cpu.step();
        t.cpu.getRegisters(now);
        for (int k = 0; k < 2 && now.pc != other; k++) {
            t.cpu.step();
            t.cpu.getRegisters(now);
        }
        check("PC in the interrupt", now.pc, other);
        check("PC of the interrupt", get(t.bus.ram, now.ssp + 2, 4), kCode + 2);
        t.cpu.setIPL(0);
        put(t.bus.ram, vector, 4, kHandler);
        put(t.bus.ram, kHandler, 2, 0x4e71);
    }
    t.cpu.reset();
}

// What the 68060 leaves to software takes vector 61 without a search for the operand (UM60 8-8); LPSTOP uses its words
void testUnimplemented() {
    m68k::Registers now;
    for (int i = 0; i < 2; i++) {
        NAME(i ? "CAS2.L on pages that are not there" : "CAS.L D1,D0,(A1)+ from one page to one that is not there");
        if (i) runWords({0x0efc, 0x9080, 0xa0c1}, 1, 0);
        else runWords({0x0ed9, 0x0040, 0x4e71}, 1, 0);
        mapPages(33);
        t.r.a[1] = i ? 0x21000 : 0x20ffe;
        t.r.a[2] = 0x21004;
        t.cpu.setRegisters(t.r);
        t.cpu.step();
        t.cpu.getRegisters(now);
        check("PC", now.pc, kHandler);
        check("A1", now.a[1], t.r.a[1]);
        check("PC in the frame", get(t.bus.ram, now.ssp + 2, 4), kCode);
        check("format and vector", get(t.bus.ram, now.ssp + 6, 2), 4 * 61);
    }
    for (int word = 1; word <= 2; word++) {
        NAME("LPSTOP, word %d cannot be fetched", word);
        const uint32_t nops = 2 - (uint32_t)word % 2, at = kCode + 2 * nops; // the word is the first one of a long word
        if (word == 1) runWords({0x4e71, 0xf800, 0x01c0, 0x2000}, 1, 0);
        else runWords({0x4e71, 0x4e71, 0xf800, 0x01c0, 0x2000}, 1, 0);
        t.bus.failAddress = kCode + (word == 1 ? 4 : 8);
        for (uint32_t i = 0; i <= nops; i++) t.cpu.step();
        t.bus.failAddress = 1;
        t.cpu.getRegisters(now);
        t.frame(now, at, kIo | kMa | kR1 | 2u << 21 | 6u << 16 | kRe, at);
    }
}

// The same program on a Cpu without translation (plain) and on t.cpu. Its 16 pages are at kBase
struct Programs {
    static const uint32_t kBase = 0x12360000, kUser = 0x20000, kCounter = 0x3000;
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68060Unit unit;
    m68k::M68060Fpu fpu;
    uint32_t frame[16];
    unsigned long errors[4] = {0, 0, 0, 0}, traces = 0; // instructions, read, write, read and write

    Programs() : cpu(&bus) {
        bus.cpu = &cpu;
        if (!cpu.set68060(&unit, &fpu) || !cpu.setModel(m68k::Model::M68060)) check("no MC68060", 0, 1);
    }
    uint32_t physical(uint32_t logical) const { return frame[logical >> 12 & 15] | (logical & 0xfff); }
    void both(uint32_t a, int size, uint32_t v) {
        put(bus.ram, a, size, v);
        put(t.bus.ram, a, size, v);
    }
    void word(uint32_t& at, uint32_t v) {
        for (uint32_t i = 0; i < 2; i++) {
            const uint32_t b = v >> (8 - 8 * i) & 0xff;
            put(bus.ram, kUser + ((at + i) & 0xffff), 1, b);
            put(t.bus.ram, physical(at + i), 1, b);
        }
        at += 2;
    }
    void words(uint32_t& at, std::initializer_list<uint32_t> list) {
        for (uint32_t v : list) word(at, v);
    }

    void instruction(Random& g, uint32_t& at) {
        const uint32_t n = (uint32_t)g.below(6), size = (uint32_t)g.below(3), d = g.next() & 0x3f;
        const uint32_t move = size == 0 ? 0x1000 : size == 1 ? 0x3000 : 0x2000, s = size << 6;
        switch (g.below(31)) {
        case 0: return words(at, {move | 0x0140 | n, d});                // MOVE Dn,(d16,A0)
        case 1: return words(at, {move | n << 9 | 0x28, d});             // MOVE (d16,A0),Dn
        case 2: return words(at, {move | n << 9 | 0x19});                // MOVE (A1)+,Dn
        case 3: return words(at, {move | 0x0300 | n});                   // MOVE Dn,-(A1)
        case 4: return words(at, {move | 0x0568, d, g.next() & 0x3f});   // MOVE (d16,A0),(d16,A2)
        case 5: return words(at, {move | 0x0321});                       // MOVE -(A1),-(A1)
        case 6: return words(at, {0x0680 | n, g.next(), g.next()});      // ADDI.L #,Dn
        case 7: return words(at, {0xd128 | s | n << 9, d});              // ADD Dn,(d16,A0)
        case 8: return words(at, {0x4028 | s, d});                       // NEGX (d16,A0)
        case 9: return words(at, {0x5528 | s | n << 9 | 0x200, d});      // SUBQ
        case 10: return words(at, {0xd30a | s, 0xd509 | s});             // ADDX -(A2),-(A1), ADDX -(A1),-(A2)
        case 11: return words(at, {0x9309 | s});                         // SUBX -(A1),-(A1)
        case 12: return words(at, {0xc30a, 0x8509});                     // ABCD, SBCD
        case 13: return words(at, {0x4828, d});                          // NBCD
        case 14: return words(at, {0x0868, n, d});                       // BCHG
        case 15: return words(at, {0xe5e8, d});                          // ROXL.W
        case 16: return words(at, {0x48e7, 0xff00, 0x4cdf, 0x00ff});     // MOVEM.L D0-D7,-(A7) and back
        case 17: return words(at, {0x48e8, 0x0107, d, 0x4ce8, 0x0107, d}); // MOVEM.L D0-D2/A0,(d16,A0) and back
        case 18: return words(at, {0x4868, d, 0x201f | n << 9});         // PEA (d16,A0), MOVE.L (A7)+,Dn
        case 19: return words(at, {0xefe8, n << 12 | (g.next() & 0x7df), d}); // BFINS Dn,(d16,A0){o:w}
        case 20: return words(at, {0xebe8, n << 12 | (g.next() & 0x7df), d}); // BFEXTS
        case 21: return words(at, {0xede8, n << 12 | (g.next() & 0x7df), d}); // BFFFO
        case 22: return words(at, {0x0ee8, 0x0081, d & 0x3c, 0x4ae8, d}); // CAS.L D1,D2,(d16,A0), TAS
        case 23: return words(at, {0x6100, 0x0002, 0x588f});             // BSR.W, ADDQ.L #4,A7
        case 24: return words(at, {0x4e53, 0xffe0, 0x4e5b});             // LINK A3,#-32, UNLK A3
        case 25: return words(at, {0x4e41});                             // TRAP #1
        case 26: return words(at, {0xb308 | s, 0xb509 | s});             // CMPM (A0)+,(A1)+, CMPM (A1)+,(A2)+
        case 27: return words(at, {0x8549, g.next()});                   // PACK -(A1),-(A2),#
        case 28: return words(at, {0x838a, g.next()});                   // UNPK -(A2),-(A1),#
        case 29: return words(at, {0x214a, d, 0xd130 | n << 9, 0x0161, d}); // MOVE.L A2,(d16,A0), ADD.B Dn,([d16,A0])
        default: return words(at, {0x42e8, d, 0x44e8, d});               // MOVE CCR,(d16,A0), MOVE (d16,A0),CCR
        }
    }

    static uint32_t descriptor(int page) { return kPages + 4 * (kBase >> 12 & 0x3f) + 4 * (uint32_t)page; }
    void pageBits(int page, uint32_t bits) { put(t.bus.ram, descriptor(page), 4, frame[page] | bits); }
    void set(m68k::Cpu& c, uint32_t at, bool traced) {
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01234567 * (i + 1);
        r.a[0] = kBase + 0x9000 - 0x20;
        r.a[1] = kBase + 0xb000;
        r.a[2] = kBase + 0xd000 - 0x30;
        r.usp = kBase + 0xf000 + 8;
        r.ssp = kStack;
        r.sr = traced ? 0x8000 : 0;
        r.pc = at;
        r.prefetch[0] = (uint16_t)get(bus.ram, kUser + (at & 0xffff), 2);
        r.prefetch[1] = (uint16_t)get(bus.ram, kUser + ((at + 2) & 0xffff), 2);
        c.setRegisters(r);
    }

    void handle() {
        const uint8_t* ram = t.bus.ram;
        m68k::Registers r;
        t.cpu.getRegisters(r);
        const uint32_t address = get(ram, r.ssp + 8, 4), v = get(ram, r.ssp + 12, 4), rw = v >> 23 & 3;
        check("the fault is in a page of the program", address & 0xffff0000, kBase);
        const uint32_t why = v & 0x380; // PF, SP, WP
        check("a fault of the MMU, and one of them", why == 0x80 || why == 0x100 || why == 0x200, 1);
        errors[v & kIo ? 0 : rw == 2 ? 1 : rw == 1 ? 2 : 3]++;
        // The page that the FSLW names: a handler can find it (UM60 8-25)
        const uint32_t size = (v >> 21 & 3) == 0 ? 1 : (v >> 21 & 3) == 1 ? 2 : 4;
        const uint32_t next = (address & ~0xfffu) + 0x1000;
        const bool here = !(v & kMa) || (address & 0xfff) == 0 || (!(v & kIo) && next - address > size);
        const uint32_t failed = here ? address : next;
        const int page = (int)(failed >> 12 & 15);
        const uint32_t before = get(ram, descriptor(page), 4);
        const bool good = (before & 1) && !(before & (rw & 1 ? kW | kS : kS));
        if (v & kIo) { // the fetch may have failed before the page changed, and be of the page of the first word
            for (int i = page; i < 16 && i < page + 2; i++) pageBits(i, 1);
            if (page) pageBits((int)(address >> 12 & 15), 1);
        } else {
            check("the page is invalid or protected", good, 0);
            pageBits(page, 1);
        }
        // UM60 8-26: a protected page has an entry only if it had one before
        t.flush();
    }

    void run(Random& g) {
        NAME("programs");
        const bool traced = g.chance(30), fast = g.chance(50);
        memset(t.bus.ram + kTables, 0, kFrames - kTables);
        for (uint32_t i = 0; i < 16; i++) frame[i] = kFrames | i << 12 | (fast ? 0 : g.next() & ~kMask);
        for (int i = 15; i > 0; i--) std::swap(frame[i], frame[g.below(i + 1)]);
        put(t.bus.ram, kRoots + 4 * (kBase >> 25), 4, kPointers | 3);
        put(t.bus.ram, kPointers + 4 * (kBase >> 18 & 0x7f), 4, kPages | 3);
        for (int i = 0; i < 16; i++) pageBits(i, 1);
        for (uint32_t v = 2; v < 64; v++) both(4 * v, 4, kHandler + 16 * v);
        put(t.bus.ram, kHandler + 16 * 2, 2, 0x4e73);
        both(kHandler + 16 * 33, 2, 0x4e73);
        both(kHandler + 16 * 9, 4, 0x52b80000 | kCounter); // ADDQ.L #1,(kCounter).W
        both(kHandler + 16 * 9 + 4, 2, 0x4e73);
        both(kHandler + 16 * 61, 4, 0x5caf0002); // CAS.L at an odd address: ADDQ.L #6,(2,A7), RTE
        both(kHandler + 16 * 61 + 4, 2, 0x4e73);
        both(kCounter, 4, 0);
        for (uint32_t a = kBase; a < kBase + 0x10000;) word(a, g.next());
        uint32_t at = kBase + 0x1000 - 2 * (uint32_t)g.below(20);
        const uint32_t start = at;
        for (uint32_t block = 1; block < 8; block++) {
            while (at < kBase + block * 0x1000 + 0x20) instruction(g, at);
            const uint32_t next = kBase + (block + 1) * 0x1000 - 2 * (uint32_t)g.below(20) - 8;
            words(at, {0x6000, next - at - 2}); // BRA.W
            at = next;
        }
        word(at, 0x4e42); // TRAP #2: the end

        m68k::Mmu060Registers m;
        memset(&m, 0, sizeof m);
        m.tc = kTcE | (g.chance(30) ? kTcNad : 0) | (g.chance(30) ? kTcNai : 0) | (g.chance(30) ? kTcFotc : 0) |
               (g.chance(30) ? kTcFitc : 0);
        m.urp = kRoots;
        m.itt1 = m.dtt1 = 0x0000a000;
        t.registers(m);
        // The plain Cpu has the program at the same addresses, by a TTR; Bus::in() and out() take their low 18 bits
        m.tc = 0;
        check("setMmu060Registers()", cpu.setMmu060Registers(m), 1);
        set(cpu, start, traced);
        set(t.cpu, start, traced);
        for (int page = 1; page < 4 && fast; page++) {
            t.cpu.setFastPage(false, page, t.bus.ram + 0x10000 * page, t.bus.ram + 0x10000 * page);
            t.cpu.setFastPage(true, page, t.bus.ram + 0x10000 * page, t.bus.ram + 0x10000 * page);
        }
        m68k::Registers x, y;
        finish(g, cpu, x, false);
        finish(g, t.cpu, y, true);
        t.cpu.clearFastPages();
        if (failures) return;
        for (int i = 0; i < 8; i++) check("Dn", y.d[i], x.d[i]);
        for (int i = 0; i < 7; i++) check("An", y.a[i], x.a[i]);
        check("USP", y.usp, x.usp);
        check("SSP", y.ssp, x.ssp);
        check("stacked SR", get(t.bus.ram, y.ssp, 2), get(bus.ram, x.ssp, 2));
        check("stacked PC", get(t.bus.ram, y.ssp + 2, 4), get(bus.ram, x.ssp + 2, 4));
        check("trace exceptions", get(t.bus.ram, kCounter, 4), get(bus.ram, kCounter, 4));
        traces += get(bus.ram, kCounter, 4);
        for (uint32_t i = 0; i < 0x10000; i += 4) {
            if (!check("memory", get(t.bus.ram, physical(kBase + i), 4), get(bus.ram, kUser + i, 4))) {
                check("  at the logical address", kBase + i, 0);
                break;
            }
        }
    }

    void finish(Random& g, m68k::Cpu& c, m68k::Registers& now, bool translated) {
        for (int steps = 0; steps < 20000; steps++) {
            if (translated && g.chance(25)) {
                static const uint32_t kBits[] = {0, 0, 1 | kW, 1 | kS, 1};
                pageBits(g.below(16), kBits[g.below(5)]);
                t.flush();
            }
            c.step();
            if (translated && g.chance(20)) { // with a fetch that failed and is not taken yet
                m68k::CpuState s;
                c.saveState(s);
                m68k::Registers other;
                c.getRegisters(other);
                other.pc = kCode;
                c.setRegisters(other);
                check("loadState()", c.loadState(s), 1);
            }
            c.getRegisters(now);
            if (now.pc == kHandler + 16 * 34) return;
            if (now.pc == kHandler + 16 * 2) {
                if (!translated) break;
                handle();
                if (failures) return;
            }
        }
        check(translated ? "end of the program" : "end of the program without translation", now.pc,
              kHandler + 16 * 34);
    }
};

void testPrograms(int count, uint64_t seed) {
    static Programs p;
    Random g(seed);
    for (int i = 0; i < count && !failures; i++) {
        p.run(g);
        if (failures) printf("    program %d\n", i);
    }
    if (failures) return;
    for (unsigned long e : p.errors) check("programs: access errors of a kind: at least 300", e >= 300, 1);
    check("programs: trace exceptions", p.traces >= 300, 1);
    printf("  %d programs: access errors %lu instruction, %lu read, %lu write, %lu read and write\n", count,
           p.errors[0], p.errors[1], p.errors[2], p.errors[3]);
}

// Every opcode, once in pages that can be written and once in pages with W. What the instruction has read and written
// in the first run says what the fault in the second one has to be: no fault if it writes nothing; RW = 11 if it has
// read the operand that it writes; RW = 01 otherwise. In both cases before any write
void testReadModifyWrite() {
    const uint32_t kBase = 0x12360000;
    unsigned long both = 0, writes = 0, reads = 0;
    memset(t.bus.ram + kTables, 0, kSize - kTables);
    put(t.bus.ram, kRoots + 4 * (kBase >> 25), 4, kPointers | 0xb);
    put(t.bus.ram, kPointers + 4 * (kBase >> 18 & 0x7f), 4, kPages | 0xb);
    m68k::Mmu060Registers m;
    memset(&m, 0, sizeof m);
    m.tc = kTcE;
    m.urp = m.srp = kRoots;
    m.itt0 = 0x00008000;
    m.itt1 = m.dtt1 = 0x0000a000;
    for (uint32_t op = 0; op < 0xf000 && failures < 40; op++) {
        if ((op >> 12) >= 1 && (op >> 12) <= 3) continue; // MOVE (An)+,-(An) reads and writes at one address
        if (op == 0x0cfc || op == 0x0efc) continue;       // CAS2 has two operands
        NAME("opcode %04x", (unsigned)op);
        std::set<uint32_t> written; // addresses
        bool read = false;
        for (int run = 0; run < 2; run++) {
            for (uint32_t i = 0; i < 16; i++)
                put(t.bus.ram, kPages + 4 * (kBase >> 12 & 0x3f) + 4 * i, 4, kFrames | i << 12 | 0x19 | (run ? kW : 0));
            memset(t.bus.ram + kFrames, 0, 0x10000);
            t.registers(m);
            m68k::Registers x;
            memset(&x, 0, sizeof x);
            for (uint32_t i = 0; i < 7; i++) x.a[i] = kBase + 0x1000 * (i + 1) + 0x800;
            x.usp = kBase + 0x8800;
            x.ssp = kStack;
            x.pc = kCode;
            put(t.bus.ram, kCode, 2, op);
            for (uint32_t i = 2; i < 12; i += 2) put(t.bus.ram, kCode + i, 2, 0x0010);
            x.prefetch[0] = (uint16_t)op;
            x.prefetch[1] = 0x0010;
            t.cpu.setRegisters(x);
            t.bus.walk.clear();
            t.bus.bytes.clear();
            t.cpu.step();
            m68k::Registers now;
            t.cpu.getRegisters(now);
            const bool fault = now.ssp == kStack - 16 && get(t.bus.ram, now.ssp + 6, 2) == 0x4008;
            if (run == 0) {
                if (fault) break; // an absolute address or a jump into nothing
                for (const Byte& b : t.bus.bytes) {
                    if (!b.write) continue;
                    written.insert(b.address);
                    read = read || t.bus.bytes.count(Byte{b.address, false, b.fc});
                }
            } else {
                check("access error", fault, !written.empty());
                if (!fault || written.empty()) {
                    reads += written.empty();
                    continue;
                }
                const uint32_t fslw = get(t.bus.ram, now.ssp + 12, 4);
                check("RW", fslw >> 23 & 3, read ? 3 : 1);
                check("WP", fslw & 0xffff, 0x80);
                (read ? both : writes)++;
                for (const Byte& b : t.bus.bytes) check("a write", b.write, 0);
            }
        }
    }
    check("instructions of each kind", both > 4000 && writes > 1000 && reads > 10000, 1);
    printf("  opcodes: %lu read and write, %lu write, %lu neither\n", both, writes, reads);
}

} // namespace

int main(int argc, char** argv) {
    long steps = 200000;
    uint64_t seed = 192;
    if (argc > 1) sscanf(argv[1], "%ld", &steps);
    if (argc > 2) seed = (uint64_t)strtoull(argv[2], nullptr, 0);
    testReset();
    testFrame();
    testRandom(steps, seed); // before the tests with translation without the model: the counters of both start at 0
    printf("  %ld instructions, %lu with a table search, %lu ATC hits, %lu on two pages, %lu faults\n", steps, t.walks,
           t.hits, t.second, t.faults);
    NAME("counts");
    for (int bit : {3, 6, 7, 8, 9, 10, 11, 12, 15, 25, 27}) {
        if (!check("a bit of the FSLW: seen at least 20 times", t.kinds[bit] >= 20, 1)) printf("    bit %d\n", bit);
    }
    check("instructions with a search", t.walks > 1000, 1);
    check("ATC hits", t.hits > 1000, 1);
    testUnimplemented();
    testHandlerFetch();
    testHistory();
    testNewTranslation();
    testSearchPastCache();
    testEachAccess();
    testHalfFastPage();
    testBusErrors();
    testReadModifyWrite();
    testPrograms(1500, seed);
    if (failures) printf("m68060 mmu_test: %d failures\n", failures);
    else printf("m68060 mmu_test: OK\n");
    return failures != 0;
}
