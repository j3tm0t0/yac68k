// Tests of the address translation, PFLUSH and PTEST of the MC68040 in the core (yac68k issues #163, #164), written
// without looking at the code.
// Sources: M68040 User's Manual (UM) section 3 and 8-24 to 8-31, the PRM's pages of PTEST (6-70, 6-71), PFLUSH
// (6-35, 6-36) and MOVEC (6-22), and for what the manuals leave open the design on issue #17, sections 3, 4 and 6.
// "Choice" marks that.
//
// - testLiteral and the functions after it: single cases with values from the manual
// - testRandom: one Cpu and the reference model (mmu_model.h) side by side, for many instructions on random tables.
//   Compared after each instruction: the list of table accesses in its order, the bytes read and written with their
//   physical addresses, registers, MMUSR, all of memory, and the access error frame. After an access error the test
//   does what a handler does: it repairs the tables, flushes the ATCs, does the write-back of the frame with MOVES and
//   goes back with RTE. All of these run on the Cpu, too.
// - testPrograms: user programs in pages that become invalid between two instructions, compared with a Cpu that does
//   not translate
//
// Each byte of an operand of up to a long word is accessed exactly once, and none if one of its pages gives an access
// error (choice; on the chip the access to the first page happens twice, UM 4-3). A bit field of five bytes is two
// operands.
//
// Not compared: which entry of a full set of an ATC is replaced (UM 3-29: "pseudo-random"), the undefined bits of the
// MMUSR, cache modes and user attributes, clocks, the order of the bytes of an instruction's operands, and what RTE
// reads of its frame.
#include <stdio.h>
#include <string.h>

#include <algorithm>
#include <set>

#include "mmu_check.h" // also has functions for the test of the model alone
#include "mmu_tables.h"
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

namespace {

unsigned long cases = 0;

// ---- Physical memory: 256 KB, which repeat, so that all 32 bits of a physical address are in the logs

const uint32_t kSize = 0x40000, kMask = kSize - 1;
const uint32_t kStack = 0x8000;                   // supervisor stack
const uint32_t kCode = 0x1000;                    // code of testRandom
const uint32_t kTables = 0x10000, kFrames = 0x20000; // descriptors are from kTables to kFrames - 1, pages above
const uint32_t kRootU = 0x10000, kRootS = 0x10200, kPointers = 0x10400, kPages = 0x10c00, kIndirects = 0x11000;
const int kPointerTables = 4, kPageTables = 4, kIndirectCount = 16;
const int kWalkFc = 5; // of a table search (UM Table 5-3 has only transfer modifiers; design, section 3)

struct Ram {
    uint8_t b[kSize];
    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | b[(a + (uint32_t)i) & kMask];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = size - 1; i >= 0; i--, v >>= 8) b[(a + (uint32_t)i) & kMask] = (uint8_t)v;
    }
};

bool isTable(uint32_t a) { return (a & kMask) >= kTables && (a & kMask) < kFrames; }

struct ByteAccess {
    uint32_t address;
    bool write;
    int fc;
    bool operator<(const ByteAccess& o) const {
        return address != o.address ? address < o.address : write != o.write ? o.write : fc < o.fc;
    }
};
typedef std::multiset<ByteAccess> Bytes;

struct Bus : public m68k::Bus {
    Ram ram;
    m68k::Cpu* cpu = nullptr;
    Walk walk;    // accesses to descriptors
    Bytes bytes;  // data accesses
    std::vector<uint32_t> fetches; // physical addresses of instruction words
    unsigned long unlocked = 0;    // data accesses to page frames, but for those of TAS and CAS (Bus::busLock())
    unsigned long locks = 0;       // calls of busLock(true)
    bool locked = false;
    int failWalk = -1; // the access of a search with this number ends with a bus error
    bool fail = false; // so does an access to this physical address
    bool failWrites = false; // the same for writes only
    uint32_t failAt = 0;

    void clear() {
        walk.clear();
        bytes.clear();
        fetches.clear();
        unlocked = locks = 0;
        failWalk = -1;
    }
    uint32_t in(uint32_t a, int size, int fc) {
        if (isTable(a)) {
            check("function code of a table search", (unsigned long)fc, kWalkFc);
            check("size of an access of a table search", (unsigned long)size, 4);
            const bool fail = (int)walk.size() == failWalk;
            walk.push_back(WalkAccess{a, false, locked, fail ? 0 : ram.get(a, size)});
            if (fail) cpu->busError(a, false, fc);
        } else if (fail && failAt - a < (uint32_t)size) {
            cpu->busError(a, false, fc);
        } else if ((fc & 3) == 2) {
            fetches.push_back(a);
        } else {
            unlocked += !locked && (a & kMask) >= kFrames;
            for (int i = 0; i < size; i++) bytes.insert(ByteAccess{a + (uint32_t)i, false, fc});
        }
        return ram.get(a, size);
    }
    void out(uint32_t a, int size, uint32_t v, int fc) {
        if (isTable(a)) {
            check("function code of a table search", (unsigned long)fc, kWalkFc);
            check("size of an access of a table search", (unsigned long)size, 4);
            walk.push_back(WalkAccess{a, true, locked, v});
            if ((int)walk.size() - 1 == failWalk) cpu->busError(a, true, fc);
        } else {
            if ((fail || failWrites) && failAt - a < (uint32_t)size) cpu->busError(a, true, fc);
            unlocked += !locked && (a & kMask) >= kFrames;
            for (int i = 0; i < size; i++) bytes.insert(ByteAccess{a + (uint32_t)i, true, fc});
        }
        ram.put(a, size, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
    void busLock(bool on) override {
        check("busLock(): the lock before", locked, !on); // no lock in a lock
        locks += on;
        locked = on;
    }
};

struct ModelMemory : public Memory { // of the reference model
    Ram ram;
    int failAt = -1, accesses = 0;
    bool read(uint32_t a, uint32_t& v) override {
        v = ram.get(a, 4);
        return accesses++ != failAt;
    }
    bool write(uint32_t a, uint32_t v) override {
        if (accesses++ == failAt) return false;
        ram.put(a, 4, v);
        return true;
    }
};

uint32_t handler(int vector) { return 0x2000 + 16 * (uint32_t)vector; }

const uint16_t kX = 0x10, kN = 8, kZ = 4, kV = 2, kC = 1;

uint32_t sized(uint32_t v, int size) { return size == 4 ? v : v & ((1u << (8 * size)) - 1); }
bool negative(uint32_t v, int size) { return (v >> (8 * size - 1) & 1) != 0; }

// SSW and write-back status (UM 8-24 to 8-26)
const uint16_t kSswCm = 0x1000, kSswMa = 0x0800, kSswAtc = 0x0400, kSswLk = 0x0200, kSswRw = 0x0100;
uint16_t transfer(int size, int fc) { return (uint16_t)((size == 4 ? 0 : size == 2 ? 2 : 1) << 5 | fc); }

// Of the frame at sp, without bit 7, which is undefined (UM 8-24)
uint16_t sswAt(const Ram& ram, uint32_t sp) { return (uint16_t)(ram.get(sp + 0xc, 2) & 0xff7f); }

struct AccessError {
    bool taken;
    uint32_t pc, address, ea; // ea with CM only
    uint16_t sr, ssw;
    bool writeBack; // write-back 2 (UM 8-29, 5)
    uint32_t data;
};

struct Tester {
    Bus bus;
    m68k::Cpu cpu;
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
    ModelMemory memory;
    Mmu mmu;
    uint32_t mmusr = 0;
    // The registers of the model
    uint32_t d[8], a[7], usp, isp, pc, dfc = 5, sfc = 5;
    uint16_t sr;
    // What the instruction does
    Walk walk;
    Bytes bytes;
    AccessError error;
    bool twoPages = false; // an operand lies on two pages
    unsigned long atcHits = 0; // translations by an entry, to another address

    Tester() : cpu(&bus), mmu(memory) {
        bus.cpu = &cpu;
        snprintf(test, sizeof test, "start");
        if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) check("no MC68040", 0, 1);
        restart();
    }
    void both(uint32_t at, int size, uint32_t v) {
        bus.ram.put(at, size, v);
        memory.ram.put(at, size, v);
    }
    // Everything as after power-on, with empty ATCs: a change of the model
    void restart() {
        for (uint32_t i = 0; i < kSize; i++) bus.ram.b[i] = memory.ram.b[i] = (uint8_t)((i + 77) * 2654435761u >> 23);
        for (int v = 0; v < 256; v++) both(4 * (uint32_t)v, 4, v ? handler(v) : kStack);
        both(4, 4, kCode);
        for (uint32_t i = kCode; i < 0x3000; i += 2) both(i, 2, 0x4e71);
        for (uint32_t i = kTables; i < kFrames; i += 4) both(i, 4, 0);
        if (!cpu.setModel(m68k::Model::M68000) || !cpu.setModel(m68k::Model::M68040)) check("setModel()", 0, 1);
        cpu.reset();
        mmu.~Mmu();
        new (&mmu) Mmu(memory);
        mmusr = 0;
        for (uint32_t& x : d) x = 0x01020304;
        for (uint32_t& x : a) x = kFrames;
        usp = 0x7000;
        isp = kStack;
        sr = 0x2700;
        pc = kCode;
        clear();
        m68k::Mmu040Registers r;
        // The core and the model begin with the same registers. Code, vectors and the supervisor stack are at the same
        // physical address, so that their accesses are in no list of searches
        r.itt1 = 0x00ffc000;
        r.dtt1 = 0x0000a000;
        set(r);
    }
    void set(const m68k::Mmu040Registers& r) {
        check("setMmu040Registers()", cpu.setMmu040Registers(r), 1);
        mmu.setTc(r.tc);
        mmu.setUrp(r.urp);
        mmu.setSrp(r.srp);
        mmu.setTt(Mmu::kInstruction, 0, r.itt0);
        mmu.setTt(Mmu::kInstruction, 1, r.itt1);
        mmu.setTt(Mmu::kData, 0, r.dtt0);
        mmu.setTt(Mmu::kData, 1, r.dtt1);
        mmusr = r.mmusr;
        mmu.pflusha(); // it flushes both ATCs (choice)
    }
    void flush() { step(make(kPflush, 0, 3)); }
    m68k::Mmu040Registers registers() const { // of the model
        m68k::Mmu040Registers r;
        r.tc = mmu.tc();
        r.urp = mmu.urp();
        r.srp = mmu.srp();
        r.itt0 = mmu.tt(Mmu::kInstruction, 0);
        r.itt1 = mmu.tt(Mmu::kInstruction, 1);
        r.dtt0 = mmu.tt(Mmu::kData, 0);
        r.dtt1 = mmu.tt(Mmu::kData, 1);
        r.mmusr = mmusr;
        return r;
    }
    void clear() {
        walk.clear();
        bytes.clear();
        memset(&error, 0, sizeof error);
        twoPages = false;
        memory.accesses = 0;
        memory.failAt = -1;
        bus.clear();
    }
    void load() {
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        memcpy(r.d, d, sizeof d);
        memcpy(r.a, a, sizeof a);
        r.usp = usp;
        r.ssp = isp;
        r.sr = sr;
        r.pc = pc;
        r.prefetch[0] = (uint16_t)bus.ram.get(pc, 2);
        r.prefetch[1] = (uint16_t)bus.ram.get(pc + 2, 2);
        cpu.setRegisters(r);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        c.sfc = sfc;
        c.dfc = dfc;
        c.isp = isp;
        check("setControlRegisters()", cpu.setControlRegisters(c), 1);
    }

    // ---- The model of an operand. False: access error

    struct Operand {
        uint32_t logical;
        int size, fc; // the function code of the instruction. MOVES: any
        Kind kind;
        bool moves;
        uint32_t physical[4]; // of each byte
    };
    Result translate(const Operand& o, uint32_t at) {
        Result r = o.moves ? mmu.moves(at, o.fc, o.kind) : mmu.access(at, o.fc, o.kind);
        walk.insert(walk.end(), r.walk.begin(), r.walk.end());
        return r;
    }
    bool access(Operand& o, bool write, uint32_t data = 0) {
        const uint32_t page = mmu.tc() & kTcP ? 0x2000 : 0x1000;
        // Bytes of the second page. Without a table there are pages too, but nothing shows them
        const int first = std::min(o.size, (int)(page - (o.logical & (page - 1))));
        int fc = o.fc;
        for (int part = 0; part < 2; part++) { // the first page comes first (choice)
            const int begin = part ? first : 0, end = part ? o.size : first;
            if (begin == end) break;
            const Result r = translate(o, o.logical + (uint32_t)begin);
            fc = r.fc;
            if (r.fault != kNone) {
                error.taken = true;
                error.address = o.logical; // the first byte of the operand (UM 8-26)
                error.ssw = (uint16_t)(kSswAtc | transfer(o.size, r.fc) | (part ? kSswMa : 0));
                if (o.kind == kReadModifyWrite) error.ssw |= kSswLk;
                if (o.kind != kWrite) error.ssw |= kSswRw; // of TAS and CAS a choice: the read fails
                error.writeBack = o.kind == kWrite;
                error.data = sized(data, o.size);
                return false;
            }
            if (part) twoPages = true;
            if (r.walk.empty() && r.physical != o.logical + (uint32_t)begin) atcHits++;
            for (int i = begin; i < end; i++) o.physical[i] = r.physical + (uint32_t)(i - begin);
        }
        for (int i = 0; i < o.size; i++) {
            if (write) memory.ram.put(o.physical[i], 1, data >> (8 * (o.size - 1 - i)));
            bytes.insert(ByteAccess{o.physical[i], write, fc});
        }
        return true;
    }
    static uint32_t value(const Ram& ram, const Operand& o) {
        uint32_t v = 0;
        for (int i = 0; i < o.size; i++) v = v << 8 | ram.get(o.physical[i], 1);
        return v;
    }
    int dataFc() const { return sr & 0x2000 ? 5 : 1; }
    Operand operand(uint32_t at, int size, Kind kind) const { return Operand{at, size, dataFc(), kind, false, {}}; }

    void ccr(uint32_t v, int size) { // of MOVE and TAS
        sr = (uint16_t)((sr & ~(kN | kZ | kV | kC)) | (negative(v, size) ? kN : 0) | (sized(v, size) ? 0 : kZ));
    }
    void merge(uint32_t& r, uint32_t v, int size) const { r = size == 4 ? v : (r & ~((1u << (8 * size)) - 1)) | v; }

    // The frame $7 (UM 8-24). after: the instruction is complete, and the PC that of the next one
    void takeAccessError(uint32_t stacked) {
        error.pc = stacked;
        error.sr = sr;
        isp -= 60;
        sr = (uint16_t)((sr & 0x1fff) | 0x2000);
        pc = handler(2);
    }

    // ---- Instructions. Each is at pc, with (A0) and (A1), and the model executes it

    enum Op {
        kLoad, kStore, kLoadPost, kStorePre, kMoveMemory, kAdd, kTas, kCas, kMovesLoad, kMovesStore, kMovemStore,
        kMovemLoad, kPtest, kPflush, kMovecTo, kMovecFrom, kRte, kOps
    };
    struct Instruction {
        Op op;
        int size;      // of the operand
        int variant;   // PTEST: 1 for a write; PFLUSH: opmode; MOVEC: control register
        uint16_t words[2];
        int length;
    };
    static Instruction make(Op op, int size, int variant = 0) {
        const uint16_t move = size == 1 ? 0x1000 : size == 2 ? 0x3000 : 0x2000;
        const uint16_t field = (uint16_t)((size == 1 ? 0 : size == 2 ? 1 : 2) << 6);
        Instruction i = {op, size, variant, {0, 0}, 1};
        switch (op) {
        case kLoad: i.words[0] = move | 0x0010; break;       // MOVE (A0),D0
        case kStore: i.words[0] = move | 0x0080; break;      // MOVE D0,(A0)
        case kLoadPost: i.words[0] = move | 0x0218; break;   // MOVE (A0)+,D1
        case kStorePre: i.words[0] = move | 0x0100; break;   // MOVE D0,-(A0)
        case kMoveMemory: i.words[0] = move | 0x0290; break; // MOVE (A0),(A1)
        case kAdd: i.words[0] = 0xd110 | field; break;       // ADD D0,(A0)
        case kTas: i.words[0] = 0x4ad0; break;               // TAS (A0)
        case kCas: i = {op, size, 0, {(uint16_t)(0x08d0 + 8 * (field + 0x40)), 0x0081}, 2}; break; // CAS D1,D2,(A0)
        case kMovesLoad: i = {op, size, 0, {(uint16_t)(0x0e10 | field), 0x3000}, 2}; break;  // MOVES (A0),D3
        case kMovesStore: i = {op, size, 0, {(uint16_t)(0x0e10 | field), 0x0800}, 2}; break; // MOVES D0,(A0)
        case kMovemStore: i = {op, 4, 0, {0x48d0, 0x000f}, 2}; break; // MOVEM.L D0-D3,(A0)
        case kMovemLoad: i = {op, 4, 0, {0x4cd0, 0x00f0}, 2}; break;  // MOVEM.L (A0),D4-D7
        case kPtest: i.words[0] = variant ? 0xf548 : 0xf568; break;   // PRM 6-71
        case kPflush: i.words[0] = (uint16_t)(0xf500 | variant << 3); break; // PRM 6-36
        case kMovecTo: i = {op, 4, variant, {0x4e7b, (uint16_t)variant}, 2}; break;   // MOVEC D0,Rc
        case kMovecFrom: i = {op, 4, variant, {0x4e7a, (uint16_t)variant}, 2}; break; // MOVEC Rc,D0
        case kRte: i.words[0] = 0x4e73; break;
        case kOps: break;
        }
        return i;
    }

    // MOVEM of four long words at `at`. False: access error, with CM (UM 8-25)
    bool movem(bool store, uint32_t at) {
        for (int i = 0; i < 4; i++) {
            Operand o = operand(at + 4 * (uint32_t)i, 4, store ? kWrite : kRead);
            if (!access(o, store, d[i])) {
                error.ssw |= kSswCm;
                error.ea = at;
                return false;
            }
            if (!store) d[4 + i] = value(memory.ram, o);
        }
        return true;
    }

    void execute(const Instruction& i) {
        const uint32_t start = pc, next = pc + 2 * (uint32_t)i.length;
        const int size = i.size;
        const uint32_t d0 = sized(d[0], size);
        switch (i.op) {
        case kLoad:
        case kLoadPost: {
            Operand o = operand(a[0], size, kRead);
            if (!access(o, false)) return takeAccessError(start);
            const uint32_t v = value(memory.ram, o);
            merge(d[i.op == kLoad ? 0 : 1], v, size);
            if (i.op == kLoadPost) a[0] += (uint32_t)size;
            ccr(v, size);
            break;
        }
        case kStore:
        case kStorePre: { // a write is the end of the instruction (design, section 6, rule 2)
            const uint32_t at = i.op == kStore ? a[0] : a[0] - (uint32_t)size;
            Operand o = operand(at, size, kWrite);
            const bool good = access(o, true, d0);
            a[0] = at;
            ccr(d0, size);
            if (!good) return takeAccessError(next);
            break;
        }
        case kMoveMemory:
        case kAdd: {
            Operand from = operand(a[0], size, kRead), to = operand(i.op == kAdd ? a[0] : a[1], size, kWrite);
            if (!access(from, false)) return takeAccessError(start);
            uint32_t v = value(memory.ram, from);
            uint16_t flags = 0;
            if (i.op == kAdd) {
                const uint32_t old = v;
                v = sized(old + d0, size);
                flags = (uint16_t)((v < old ? kX | kC : 0) | (negative(~(old ^ d0) & (old ^ v), size) ? kV : 0));
                sr = (uint16_t)(sr & ~kX);
            }
            ccr(v, size);
            sr |= flags;
            if (!access(to, true, v)) return takeAccessError(next);
            break;
        }
        case kTas: // the read is a write for the MMU (UM 3-14, 8-28)
        case kCas: {
            Operand o = operand(a[0], size, kReadModifyWrite);
            if (!access(o, false)) return takeAccessError(start);
            const uint32_t v = value(memory.ram, o);
            if (i.op == kTas) {
                ccr(v, 1);
                access(o, true, v | 0x80);
            } else { // CMP D1 with the operand (PRM 4-67). Without a match the operand is written again (UM 7-26)
                const uint32_t with = sized(d[1], size), result = sized(v - with, size);
                ccr(result, size);
                sr |= (uint16_t)((with > v ? kC : 0) | (negative((v ^ with) & (v ^ result), size) ? kV : 0));
                if (result) merge(d[1], v, size);
                access(o, true, result ? v : sized(d[2], size));
            }
            break;
        }
        case kMovesLoad:
        case kMovesStore: {
            const bool store = i.op == kMovesStore;
            Operand o = {a[0], size, (int)(store ? dfc : sfc), store ? kWrite : kRead, true, {}};
            if (!access(o, store, d0)) return takeAccessError(store ? next : start);
            if (!store) merge(d[3], value(memory.ram, o), size);
            break;
        }
        case kMovemStore:
        case kMovemLoad:
            if (!movem(i.op == kMovemStore, a[0])) return takeAccessError(start);
            break;
        case kPtest: {
            const TestResult r = mmu.ptest(a[0], (int)dfc, i.variant != 0);
            walk = r.walk;
            pendingStatus = r;
            status = true;
            break;
        }
        case kPflush:
            switch (i.variant) {
            case 0: mmu.pflushn(a[0], (int)dfc); break;
            case 1: mmu.pflush(a[0], (int)dfc); break;
            case 2: mmu.pflushan(); break;
            default: mmu.pflusha();
            }
            break;
        case kMovecTo:
            switch (i.variant) {
            case 0x003: mmu.setTc(d[0]); break;
            case 0x004: mmu.setTt(Mmu::kInstruction, 0, d[0]); break;
            case 0x005: mmu.setTt(Mmu::kInstruction, 1, d[0]); break;
            case 0x006: mmu.setTt(Mmu::kData, 0, d[0]); break;
            case 0x007: mmu.setTt(Mmu::kData, 1, d[0]); break;
            case 0x805: mmusr = d[0] & ~8u; break;
            case 0x806: mmu.setUrp(d[0]); break;
            case 0x807: mmu.setSrp(d[0]); break;
            }
            break;
        case kMovecFrom: d[0] = control(i.variant); break;
        case kRte: { // of a frame $7 (UM 8-27, 8-30)
            const uint32_t sp = isp;
            const Ram& ram = memory.ram;
            const uint16_t ssw = sswAt(ram, sp);
            sr = (uint16_t)ram.get(sp, 2);
            pc = ram.get(sp + 2, 4);
            isp += 60;
            for (uint32_t k = 0; k < 14; k++) bytes.insert(ByteAccess{sp + k, false, 5});
            if (ssw & kSswCm) { // the MOVEM goes on in the same step (choice)
                const uint32_t at = ram.get(sp + 8, 4), movemPc = pc;
                if (!movem((ram.get(pc, 2) & 0x0400) == 0, at)) return takeAccessError(movemPc);
                pc += 4;
            }
            return;
        }
        case kOps: break;
        }
        pc = next;
    }
    TestResult pendingStatus;
    bool status = false;
    uint32_t control(int code) const {
        switch (code) {
        case 0x003: return mmu.tc();
        case 0x004: return mmu.tt(Mmu::kInstruction, 0);
        case 0x005: return mmu.tt(Mmu::kInstruction, 1);
        case 0x006: return mmu.tt(Mmu::kData, 0);
        case 0x007: return mmu.tt(Mmu::kData, 1);
        case 0x805: return mmusr;
        case 0x806: return mmu.urp();
        default: return mmu.srp();
        }
    }

    // ---- Both

    // The instruction at pc on the Cpu and the model, and the comparison. fail: number of the table access that ends
    // with a bus error
    void step(const Instruction& i, int fail = -1) {
        cases++;
        clear();
        status = false;
        for (int k = 0; k < i.length; k++) both(pc + 2 * (uint32_t)k, 2, i.words[k]);
        load();
        clear();
        bus.failWalk = memory.failAt = fail;
        const uint32_t from = pc;
        execute(i);
        cpu.step();
        bus.failWalk = memory.failAt = -1;
        const int before = failures;
        compare(i);
        // The code of an instruction that runs again has to stay: RTE looks for the MOVEM
        for (int k = 0; k < i.length && !error.taken; k++) both(from + 2 * (uint32_t)k, 2, 0x4e71);
        if (failures != before) {
            printf("    op %d size %d variant %x, A0 %08lx A1 %08lx, DFC %lu SFC %lu, TC %lx, fail %d\n", (int)i.op,
                   i.size, (unsigned)i.variant, (unsigned long)a[0], (unsigned long)a[1], (unsigned long)dfc,
                   (unsigned long)sfc, (unsigned long)mmu.tc(), fail);
        }
    }

    void compare(const Instruction& i) {
        // Also for TAS and CAS, whose pages are looked at before the operand is read (UM 8-28), a search has a lock
        // only for the read-modify-write that sets U alone in a page descriptor (UM 3-21, 3-22)
        checkWalk(bus.walk, walk);
        check("bus lock after the instruction", bus.locked, 0);
        m68k::Registers r;
        cpu.getRegisters(r);
        if (error.taken && (i.op == kMovemLoad || i.op == kRte)) {
            for (int n = 4; n < 8; n++) d[n] = r.d[n]; // which registers are loaded already is not defined
        }
        for (int n = 0; n < 8; n++) check("Dn", r.d[n], d[n]);
        for (int n = 0; n < 7; n++) check("An", r.a[n], a[n]);
        check("USP", r.usp, usp);
        check("SSP", r.ssp, isp);
        check("SR", r.sr, sr);
        check("PC", r.pc, pc);
        check("halted", cpu.halted(), 0);
        if (status) { // of PTEST. The undefined bits are taken over
            m68k::Mmu040Registers now;
            cpu.getMmu040Registers(now);
            const uint32_t defined = pendingStatus.defined;
            check("MMUSR, defined bits", now.mmusr & defined, pendingStatus.status & defined);
            check("MMUSR, bit 3", now.mmusr & 8, 0);
            mmusr = now.mmusr;
        }
        m68k::Mmu040Registers now;
        cpu.getMmu040Registers(now);
        const m68k::Mmu040Registers want = registers();
        check("TC", now.tc, want.tc);
        check("URP", now.urp, want.urp);
        check("SRP", now.srp, want.srp);
        check("ITT0", now.itt0, want.itt0);
        check("ITT1", now.itt1, want.itt1);
        check("DTT0", now.dtt0, want.dtt0);
        check("DTT1", now.dtt1, want.dtt1);
        check("MMUSR", now.mmusr, want.mmusr);
        if (error.taken) compareFrame();
        compareBytes(i);
        if (memcmp(bus.ram.b, memory.ram.b, kSize)) {
            uint32_t n = 0;
            while (bus.ram.b[n] == memory.ram.b[n]) n++;
            check("first address in memory that differs", n, kSize);
            check("the long word there", bus.ram.get(n & ~3u, 4), memory.ram.get(n & ~3u, 4));
            memcpy(bus.ram.b, memory.ram.b, kSize);
        }
    }
    void compareFrame() {
        const Ram& ram = bus.ram;
        const uint32_t sp = isp;
        check("frame: SR", ram.get(sp, 2), error.sr);
        check("frame: PC", ram.get(sp + 2, 4), error.pc);
        check("frame: format", ram.get(sp + 6, 2), 0x7008);
        check("frame: SSW", sswAt(ram, sp), error.ssw);
        if (error.ssw & kSswCm) check("frame: effective address", ram.get(sp + 8, 4), error.ea);
        check("frame: write-back 3", ram.get(sp + 0xe, 2), 0);
        check("frame: write-back 1", ram.get(sp + 0x12, 2), 0);
        check("frame: fault address", ram.get(sp + 0x14, 4), error.address);
        const uint32_t second = error.writeBack ? 0x80u | (error.ssw & 0x7fu) : 0;
        check("frame: write-back 2", ram.get(sp + 0x10, 2), second);
        if (error.writeBack) {
            check("frame: address of write-back 2", ram.get(sp + 0x20, 4), error.address);
            const int size = error.ssw >> 5 & 3;
            check("frame: data of write-back 2", sized(ram.get(sp + 0x24, 4), size ? size : 4), error.data);
        }
        for (uint32_t n = 0; n < 60; n++) memory.ram.put(sp + n, 1, ram.get(sp + n, 1));
        for (uint32_t n = 0; n < 60; n++) bytes.insert(ByteAccess{sp + n, true, 5});
        for (uint32_t n = 0; n < 4; n++) bytes.insert(ByteAccess{8 + n, false, 5});
    }
    void compareBytes(const Instruction& i) {
        for (const ByteAccess& x : bus.bytes) {
            if (bytes.count(x) >= bus.bytes.count(x)) continue;
            if (i.op == kRte && x.address - isp + 60 < 60 && !x.write) continue;
            check(x.write ? "physical address also written" : "physical address also read", x.address, ~x.address);
            break;
        }
        for (const ByteAccess& x : bytes) {
            if (bus.bytes.count(x) >= bytes.count(x)) continue;
            if (i.op == kRte && !x.write && x.address - isp + 60 < 60) continue; // what RTE reads is not looked at
            check(x.write ? "physical address not written" : "physical address not read", x.address, ~x.address);
            break;
        }
    }

    // ---- What an operating system does

    // Makes the page of the address resident and free for everybody
    void repair(uint32_t logical, int fc) {
        const bool large = (mmu.tc() & kTcP) != 0;
        uint32_t at = (fc & 4 ? mmu.srp() : mmu.urp()) | logical >> 25 << 2;
        both(at, 4, (bus.ram.get(at, 4) & ~kW) | 3);
        at = (bus.ram.get(at, 4) & 0xfffffe00) | (logical >> 18 & 0x7f) << 2;
        both(at, 4, (bus.ram.get(at, 4) & ~kW) | 3);
        at = (bus.ram.get(at, 4) & (large ? 0xffffff80 : 0xffffff00)) |
             (large ? logical >> 13 & 0x1f : logical >> 12 & 0x3f) << 2;
        if ((bus.ram.get(at, 4) & 3) == 2) at = bus.ram.get(at, 4) & ~3u;
        uint32_t page = (bus.ram.get(at, 4) & ~(kW | kS | 3)) | 1;
        if (!(page & kU)) page &= ~kM;
        // It may have been anything before
        page = (page & ~(3u << 16)) | kFrames;
        both(at, 4, page);
    }
    // With the frame at the stack pointer: repairs the tables, does the write-back and returns
    void handle() {
        const uint32_t sp = isp, address = memory.ram.get(sp + 0x14, 4);
        const uint16_t ssw = sswAt(memory.ram, sp), wb2 = (uint16_t)memory.ram.get(sp + 0x10, 2);
        const int fc = ssw & 7, field = ssw >> 5 & 3, size = field ? field : 4;
        const uint32_t saved[3] = {d[0], a[0], dfc};
        if (mmu.tt(Mmu::kData, 0) & kW) {
            d[0] = 0;
            step(make(kMovecTo, 4, 0x006));
        }
        if (mmu.tc() & kTcE) {
            repair(address, fc);
            repair(address + (uint32_t)size - 1, fc);
        }
        flush();
        if (wb2 & 0x80) {
            d[0] = memory.ram.get(sp + 0x24, 4);
            a[0] = memory.ram.get(sp + 0x20, 4);
            dfc = wb2 & 7;
            step(make(kMovesStore, size));
            check("the write-back is done", error.taken, 0);
        }
        d[0] = saved[0];
        a[0] = saved[1];
        dfc = saved[2];
        step(make(kRte, 0));
    }
};

Tester t;

// ---- Tables

uint32_t rootTable(int fc) { return fc & 4 ? kRootS : kRootU; }

// Literal tables: root entry r -> pointer table 0, its entry p -> page table 0
void map(uint32_t logical, int fc, uint32_t page, uint32_t rootBits = 3, uint32_t pointerBits = 3) {
    const bool large = (t.mmu.tc() & kTcP) != 0;
    t.both(rootTable(fc) + (logical >> 25) * 4, 4, kPointers | rootBits);
    t.both(kPointers + (logical >> 18 & 0x7f) * 4, 4, kPages | pointerBits);
    t.both(kPages + (large ? logical >> 13 & 0x1f : logical >> 12 & 0x3f) * 4, 4, page);
}

void begin(const char* name, uint32_t tc = kTcE) {
    NAME("%s", name);
    t.restart();
    m68k::Mmu040Registers r = t.registers();
    r.tc = tc;
    r.urp = kRootU;
    r.srp = kRootS;
    t.set(r);
}

typedef Tester::Op Op;

uint32_t rootOf(uint32_t logical, int fc) { return rootTable(fc) + (logical >> 25) * 4; }
uint32_t pointerOf(uint32_t logical) { return kPointers + (logical >> 18 & 0x7f) * 4; }

// The lists and addresses are those of the manual, written out, so that an error in the model shows
void testLiteral() {
    const uint32_t at = 0x12345678; // root 9, pointer $D, page 5 (4 KB) or 2 (8 KB)
    // UM Figure 3-13 has another example: $76543210 with 8 KB: offsets $EC, $54 and $04
    begin("UM Figure 3-13", kTcE | kTcP);
    t.both(kRootS + 0xec, 4, 0x00010401 | 2);
    t.both(kPointers + 0x54, 4, kPages | 2);
    t.both(kPages + 4, 4, 0xabc24001);
    t.a[0] = 0x76543210;
    t.step(Tester::make(Tester::kLoad, 4));
    checkWalk(t.bus.walk, {rd(kRootS + 0xec, 0x10403), rd(kPointers + 0x54, kPages | 2), wr(kRootS + 0xec, 0x1040b),
                           rd(kPages + 4, 0xabc24001), wr(kPointers + 0x54, kPages | 0xa),
                           lockedRd(kPages + 4, 0xabc24001), lockedWr(kPages + 4, 0xabc24009)});
    check("physical address", t.bus.bytes.count(ByteAccess{0xabc25210, false, 5}), 1); // bit 12 is of the offset

    // The page tables of 8 KB pages have 32 entries, so bit 7 is a part of their address (UM 3-16, 3-17)
    for (int large = 0; large < 2; large++) {
        begin(large ? "page table at $80, 8 KB" : "bit 7 in the descriptor, 4 KB", kTcE | (large ? kTcP : 0));
        t.both(rootOf(at, 5), 4, kPointers | 0xb);
        t.both(pointerOf(at), 4, kPages | 0x80 | 0xb);
        const uint32_t offset = large ? 2 * 4 : 5 * 4;
        t.both(kPages + offset, 4, 0x55a24009);
        t.both(kPages + 0x80 + offset, 4, 0x66628009);
        t.a[0] = at;
        t.step(Tester::make(Tester::kLoad, 4));
        check("physical address", t.bus.bytes.count(ByteAccess{large ? 0x66629678u : 0x55a24678u, false, 5}), 1);
    }

    // Both transparent translation registers match: the first one is used, with its W bit (UM 3-30)
    // They work with E = 0 in TC, too (UM 3-5)
    for (int number = 0; number < 4; number++) {
        const bool first = number & 1;
        begin(first ? "DTT0 is write-protected, DTT1 is not" : "DTT1 is write-protected, DTT0 is not",
              number & 2 ? 0 : kTcE);
        m68k::Mmu040Registers r = t.registers();
        r.dtt0 = 0x1200c000 | (first ? kW : 0);
        r.dtt1 = 0x1200c000 | (first ? 0 : kW);
        t.set(r);
        // The exception's own accesses are not transparent then
        map(0, 5, 0x00000019, 0xb, 0xb);
        map(kStack - 0x1000, 5, (kStack - 0x1000) | 0x19, 0xb, 0xb);
        t.both(kCode, 2, 0x2080); // MOVE.L D0,(A0)
        t.a[0] = 0x12365678;
        t.load();
        t.clear();
        cases++;
        t.cpu.step();
        m68k::Registers now;
        t.cpu.getRegisters(now);
        check("PC", now.pc, first ? handler(2) : kCode + 2);
        if (first) check("SSW", sswAt(t.bus.ram, kStack - 60), 0x0405);
        check("written", t.bus.bytes.count(ByteAccess{0x12365678, true, 5}), first ? 0 : 1);
    }

    // 4 KB, and the write that sets M with U. The next access finds the entry (UM 3-26)
    for (int user = 0; user < 2; user++) {
        const int fc = user ? 1 : 5;
        begin(user ? "user write, 4 KB" : "supervisor write, 4 KB");
        map(at, fc, 0x55a27001);
        t.sr = user ? 0 : 0x2000;
        t.a[0] = at;
        t.step(Tester::make(Tester::kStore, 4));
        const uint32_t page = kPages + 0x14;
        checkWalk(t.bus.walk, {rd(rootOf(at, fc), kPointers | 3), rd(pointerOf(at), kPages | 3),
                               wr(rootOf(at, fc), kPointers | 0xb), rd(page, 0x55a27001),
                               wr(pointerOf(at), kPages | 0xb), wr(page, 0x55a27019)});
        check("written", t.bus.ram.get(0x55a27678, 4), 0x01020304);
        check("physical address", t.bus.bytes.count(ByteAccess{0x55a27678, true, fc}), 1);
        t.step(Tester::make(Tester::kLoad, 4));
        checkWalk(t.bus.walk, {});
        // The other privilege mode has its own entries and its own root (UM 3-27)
        map(at, fc ^ 4, 0x55a27001);
        t.sr ^= 0x2000;
        t.step(Tester::make(Tester::kLoad, 4));
        check("accesses in the other mode", t.bus.walk.empty(), 0);
    }

    // A read makes an entry with M = 0; the first write searches again (UM 3-27)
    begin("write after read");
    map(at, 5, 0x55a27009, 0xb, 0xb);
    t.a[0] = at;
    t.step(Tester::make(Tester::kLoad, 1));
    checkWalk(t.bus.walk, {rd(rootOf(at, 5), kPointers | 0xb), rd(pointerOf(at), kPages | 0xb),
                           rd(kPages + 0x14, 0x55a27009)});
    t.step(Tester::make(Tester::kStore, 1));
    checkWalk(t.bus.walk, {rd(rootOf(at, 5), kPointers | 0xb), rd(pointerOf(at), kPages | 0xb),
                           rd(kPages + 0x14, 0x55a27009), wr(kPages + 0x14, 0x55a27019)});

    // An entry of a failed search stays until it is flushed (UM 3-14, 3-30), so PFLUSH is needed after the repair
    begin("invalid page descriptor");
    map(at, 5, 0x55a27000, 0xb, 0xb);
    t.a[0] = at;
    t.step(Tester::make(Tester::kLoad, 2));
    check("SSW", sswAt(t.bus.ram, kStack - 60), 0x0545); // ATC, RW, word, supervisor data
    check("PC", t.bus.ram.get(kStack - 60 + 2, 4), kCode);
    check("fault address", t.bus.ram.get(kStack - 60 + 0x14, 4), at);
    t.both(kPages + 0x14, 4, 0x55a27009);
    t.isp = kStack;
    t.pc = kCode;
    t.step(Tester::make(Tester::kLoad, 2));
    check("access error without a flush", t.pc, handler(2));
    checkWalk(t.bus.walk, {});
    t.isp = kStack;
    t.pc = kCode;
    t.dfc = 5;
    t.step(Tester::make(Tester::kPflush, 0, 1));
    t.step(Tester::make(Tester::kLoad, 2));
    check("no access error after PFLUSH", t.error.taken, 0);

    // A write on a protected page (UM 8-29, 5)
    begin("write-protected by the root descriptor");
    map(at, 1, 0x55a27009, 0xf, 0xb);
    t.sr = 0;
    t.a[0] = at + 4;
    t.step(Tester::make(Tester::kStorePre, 4));
    const uint32_t sp = kStack - 60;
    check("SSW", sswAt(t.bus.ram, sp), 0x0401);
    check("PC", t.bus.ram.get(sp + 2, 4), kCode + 2);
    check("write-backs", t.bus.ram.get(sp + 0xe, 4), 0x00000081);
    check("write-back 1", t.bus.ram.get(sp + 0x12, 2), 0);
    check("address", t.bus.ram.get(sp + 0x20, 4), at);
    check("data", t.bus.ram.get(sp + 0x24, 4), 0x01020304);

    // PTEST (UM 3-6, 3-7): all bits of the page descriptor, W of the pointer descriptor
    begin("PTESTR");
    map(at, 5, 0x55a27781 | kG, 0xb, 0xf);
    t.a[0] = at;
    t.step(Tester::make(Tester::kPtest, 0, 0));
    check("MMUSR", t.mmusr, 0x55a27785 | kG);
    t.a[0] = 0x00000100; // DTT1
    t.step(Tester::make(Tester::kPtest, 0, 0));
    check("MMUSR of a transparent address", t.mmusr, 3);
    t.a[0] = at + 0x40000; // the next pointer descriptor, which is 0
    t.step(Tester::make(Tester::kPtest, 0, 0));
    check("MMUSR of an invalid descriptor", t.mmusr & 0x81f, 0);
    t.a[0] = at;
    t.step(Tester::make(Tester::kPtest, 0, 0), 1);
    check("MMUSR after a bus error", t.mmusr, 0x800);
}

// Each bus cycle of a table search adds 2 clocks to the time of the access (README; the manual has no time for it), also if the access then fails and the instruction's own bus cycles no longer count
void testTime() {
    const uint32_t at = 0x12345678;
    // The normal time of the access: without translation, and before the first search of this program
    begin("time of an access without translation", 0);
    t.both(kCode, 2, 0x2010); // MOVE.L (A0),D0
    t.a[0] = at;
    t.load();
    t.clear();
    t.cpu.addCycles(100);
    const uint64_t start = t.cpu.cycles();
    t.cpu.step();
    const unsigned long normal = (unsigned long)(t.cpu.cycles() - start);
    check("bus cycles of a search", t.bus.walk.size(), 0);
    for (int missing = 0; missing < 2; missing++) {
        begin(missing ? "time of a table search, no page" : "time of a table search");
        map(at, 5, missing ? 0 : 0x55a27019, 0xb, 0xb); // U and M are set: three reads
        t.both(kCode, 2, 0x2010);                       // MOVE.L (A0),D0
        t.a[0] = at;
        unsigned long clocks[2];
        for (unsigned long& n : clocks) { // the second time the ATC has the entry
            t.load();
            t.clear();
            t.cpu.addCycles(100); // the bus is idle: writes of a frame could be left
            const uint64_t before = t.cpu.cycles();
            t.cpu.step();
            n = (unsigned long)(t.cpu.cycles() - before);
            check("bus cycles of a search", t.bus.walk.size(), &n == clocks ? 3 : 0);
            m68k::Registers now;
            t.cpu.getRegisters(now);
            check("PC", now.pc, missing ? handler(2) : kCode + 2);
        }
        check("clocks", clocks[0] - clocks[1], 6);
        if (!missing) check("clocks of the access itself", clocks[1], normal);
        cases++;
    }
}

// The entries of a set: the fifth page takes the place of one of four (UM 3-29)
void testReplacement() {
    begin("five pages of a set");
    for (uint32_t i = 0; i < 6; i++) map(0x12005000 + i * 0x10000, 5, 0x00020009 + (i << 12));
    // Page indexes 5, $15, $25, $35, and 5 and $15 of the next pointer descriptor, which has the same page table
    t.both(pointerOf(0x12045000), 4, kPages | 0xb);
    t.both(pointerOf(0x12005000), 4, kPages | 0xb);
    t.both(rootOf(0x12005000, 5), 4, kPointers | 0xb);
    const auto touch = [](uint32_t i) {
        t.a[0] = 0x12005000 + i * 0x10000;
        t.step(Tester::make(Tester::kLoad, 4));
        return !t.bus.walk.empty();
    };
    // In the model the fifth access could replace another one, so only the first five are compared with it
    for (uint32_t i = 0; i < 4; i++) check("search for a new page", touch(i), 1);
    for (uint32_t i = 0; i < 4; i++) check("search for a page in the ATC", touch(i), 0);
    check("search for the fifth page", touch(4), 1);
    check("search for the fifth page again", touch(4), 0);
    // PTEST does not tell what is in the ATC, so look at the four with an access of the Cpu alone. Its search would
    // replace another one, so each of them is looked at after the same five accesses from the start
    int missing = 0;
    for (uint32_t i = 0; i < 4; i++) {
        begin("five pages of a set");
        for (uint32_t k = 0; k < 6; k++) map(0x12005000 + k * 0x10000, 5, 0x00020009 + (k << 12), 0xb, 0xb);
        t.both(pointerOf(0x12005000), 4, kPages | 0xb);
        for (uint32_t k = 0; k < 5; k++) check("search for a new page", touch(k), 1);
        t.clear();
        t.a[0] = 0x12005000 + i * 0x10000;
        const Tester::Instruction load = Tester::make(Tester::kLoad, 4);
        t.both(t.pc, 2, load.words[0]);
        t.load();
        t.clear();
        t.cpu.step();
        missing += !t.bus.walk.empty();
    }
    check("one of the four was replaced", (unsigned long)missing, 1);

    // The search for the first write writes over the old entry (UM 3-27), so a full set stays as it is
    begin("writes to four pages of a set");
    for (uint32_t i = 0; i < 4; i++) map(0x12005000 + i * 0x10000, 5, 0x00020009 + (i << 12), 0xb, 0xb);
    for (uint32_t i = 0; i < 4; i++) check("search for a new page", touch(i), 1);
    for (uint32_t i = 0; i < 4; i++) {
        t.a[0] = 0x12005000 + i * 0x10000;
        t.step(Tester::make(Tester::kStore, 4));
        check("search for the first write", t.bus.walk.size(), 4);
    }
    for (uint32_t i = 0; i < 4; i++) check("search for a page in the ATC", touch(i), 0);

    // Each access steps the counter that selects the entry (UM 3-29). PTEST does not (choice): the same page goes
    enum { kNothing, kPtestR, kPtestW, kAccess };
    int replaced[4] = {-1, -1, -1, -1};
    for (int before = kNothing; before <= kAccess; before++) {
        for (uint32_t i = 0; i < 4; i++) {
            begin("the counter for the replacement");
            for (uint32_t k = 0; k < 5; k++) map(0x12005000 + k * 0x10000, 5, 0x00020009 + (k << 12), 0xb, 0xb);
            map(0x12006000, 5, 0x00026019, 0xb, 0xb); // of another set
            t.both(pointerOf(0x12005000), 4, kPages | 0xb);
            t.a[0] = 0x12006000;
            t.step(Tester::make(Tester::kLoad, 4));
            for (uint32_t k = 0; k < 4; k++) check("search for a new page", touch(k), 1);
            if (before != kNothing) {
                t.a[0] = 0x12006000;
                t.step(before == kAccess ? Tester::make(Tester::kLoad, 4)
                                         : Tester::make(Tester::kPtest, 0, before == kPtestW));
            }
            check("search for the fifth page", touch(4), 1);
            t.a[0] = 0x12005000 + i * 0x10000;
            t.both(t.pc, 2, Tester::make(Tester::kLoad, 4).words[0]);
            t.load();
            t.clear();
            t.cpu.step(); // of the Cpu alone, as above
            if (!t.bus.walk.empty()) replaced[before] = (int)i;
        }
        cases++;
    }
    check("a page was replaced", replaced[kNothing] >= 0, 1);
    check("the same page after PTESTR", replaced[kPtestR] == replaced[kNothing], 1);
    check("the same page after PTESTW", replaced[kPtestW] == replaced[kNothing], 1);
    check("another page after an access", replaced[kAccess] != replaced[kNothing], 1);

    // An invalid entry comes first (UM 3-29)
    begin("the flushed entry is replaced");
    for (uint32_t i = 0; i < 4; i++) map(0x12005000 + i * 0x10000, 5, 0x00020009 + (i << 12));
    t.both(pointerOf(0x12045000), 4, kPages | 0xb);
    for (uint32_t i = 0; i < 4; i++) touch(i);
    t.a[0] = 0x12025000;
    t.step(Tester::make(Tester::kPflush, 0, 1));
    check("search for the fifth page", touch(4), 1);
    for (uint32_t i = 0; i < 5; i++) {
        if (i != 2) check("search for a page that was not flushed", touch(i), 0);
    }
}

// MOVEC and reset change no entry (UM 3-31, 3-34). The manual wants a PFLUSH after a reset for that reason; here it is
// left out, to see the entries
void testKeptEntries(uint32_t p) {
    begin(p ? "entries after MOVEC and reset, 8 KB" : "entries after MOVEC and reset", kTcE | p);
    const uint32_t at = 0x12345678;
    map(at, 5, 0x00027009, 0xb, 0xb);
    t.a[0] = at;
    t.step(Tester::make(Tester::kLoad, 4));
    t.d[0] = 0x3c000000 | kTables;
    t.step(Tester::make(Tester::kMovecTo, 4, 0x807));
    t.step(Tester::make(Tester::kLoad, 4));
    check("no search with another SRP", t.bus.walk.empty(), 1);
    t.cpu.reset();
    t.mmu.reset();
    m68k::Mmu040Registers r;
    t.cpu.getMmu040Registers(r);
    check("TC after reset", r.tc, p); // only E is cleared
    check("ITT1 after reset", r.itt1, 0x00ff4000);
    t.pc = kCode;
    t.isp = kStack;
    t.sr = 0x2700;
    t.d[0] = 0x00ffc000;
    t.step(Tester::make(Tester::kMovecTo, 4, 0x005));
    t.d[0] = 0x0000a000;
    t.step(Tester::make(Tester::kMovecTo, 4, 0x007));
    t.d[0] = kTcE | p;
    t.step(Tester::make(Tester::kMovecTo, 4, 0x003));
    t.a[0] = at;
    t.step(Tester::make(Tester::kLoad, 4));
    check("no search after reset", t.bus.walk.empty(), 1);
}

// ---- Instruction fetches. How far ahead the core reads is not known, so the accesses are only looked at for the page

void testFetch() {
    // Logical $12344000 -> $55A26000, $12345000 -> $55A28000. Supervisor code at kCode jumps there with RTE
    const uint32_t first = 0x12344000, second = 0x12345000;
    static const struct {
        const char* name;
        uint32_t secondBits; // of the descriptor of the second page
        uint16_t words[2];   // the last two of the first page
        uint32_t faultPc;    // in the frame
        int vector;
        int steps;           // after the RTE
        uint32_t pc;         // without an exception
        bool busError;       // of the first long word of the second page
    } kCases[] = {
        {"NOP, NOP, then the next page", 0x9, {0x4e71, 0x4e71}, 0, 0, 3, 0x12345002, false},
        {"NOP, NOP, next page invalid", 0, {0x4e71, 0x4e71}, 0x12345000, 2, 3, 0, false},
        {"extension word on the invalid page", 0, {0x4e71, 0x0640}, 0x12344ffe, 2, 3, 0, false}, // ADDI.W #,D0
        {"extension word on the next page", 0x9, {0x4e71, 0x0640}, 0, 0, 2, 0x12345002, false},
        // A word that is not used is no access error (UM 8-6)
        {"BRA before the invalid page", 0, {0x4e71, 0x60f0}, 0, 0, 2, 0x12344ff0, false},
        {"supervisor page and user code", 0x89, {0x4e71, 0x4e71}, 0x12345000, 2, 3, 0, false},
        {"a protected page can be executed", 0xd, {0x4e71, 0x4e71}, 0, 0, 3, 0x12345002, false},
        {"NOP, NOP, bus error on the next page", 0x9, {0x4e71, 0x4e71}, 0x12345000, 2, 3, 0, true},
        {"extension word with a bus error", 0x9, {0x4e71, 0x0640}, 0x12344ffe, 2, 3, 0, true},
        {"BRA before a bus error", 0x9, {0x4e71, 0x60f0}, 0, 0, 2, 0x12344ff0, true},
    };
    for (const auto& c : kCases) {
        cases++;
        begin(c.name);
        map(first, 1, 0x55a26009, 0xb, 0xb);
        map(second, 1, 0x55a28000 | c.secondBits, 0xb, 0xb);
        // Between the two physical pages is one that must not be used: ILLEGAL
        for (uint32_t i = 0; i < 0x3000; i += 2) t.both(0x55a26000 + i, 2, i >> 12 == 1 ? 0x4afc : 0x4e71);
        t.both(0x55a28000, 2, 0x5680); // ADDQ.L #3,D0, or the extension word
        t.both(0x55a26ffc, 2, c.words[0]);
        t.both(0x55a26ffe, 2, c.words[1]);
        m68k::Mmu040Registers r = t.registers();
        r.itt1 = 0x0000a000; // only supervisor code at $00xxxxxx is transparent
        t.set(r);
        // RTE with a frame $0
        t.both(kStack - 8, 2, 0);
        t.both(kStack - 6, 4, first + 0xffc);
        t.both(kStack - 2, 2, 0);
        t.both(kCode, 2, 0x4e73);
        t.pc = kCode;
        t.sr = 0x2700;
        t.isp = kStack - 8;
        t.load();
        t.clear();
        t.bus.fail = c.busError;
        t.bus.failAt = 0x55a28000;
        int v = 0;
        m68k::Registers now;
        for (int i = 0; i <= c.steps && !v; i++) {
            t.cpu.step();
            t.cpu.getRegisters(now);
            if (now.pc >= handler(2) && now.pc < handler(256)) v = (int)((now.pc - handler(0)) / 16);
            if (!v && c.vector == 0 && now.pc == c.pc) break;
        }
        t.bus.fail = false;
        const uint32_t added = c.words[1] == 0x0640 ? 0x01025984 : 0x01020307;
        const bool crossed = c.pc == second + 2;
        if (!v) check("D0", now.d[0], crossed ? added : 0x01020304);
        bool there = false;
        for (uint32_t x : t.bus.fetches) there = there || x == 0x55a28000;
        if (crossed) check("the first word of the second page is fetched", there, 1);
        if (v) check("no word of the second page is fetched", there, 0);
        check("vector", (unsigned long)v, (unsigned long)c.vector);
        if (!v) check("PC", now.pc, c.pc);
        bool outside = false;
        for (uint32_t x : t.bus.fetches) {
            const bool untranslated = x >= kCode && x < handler(256); // RTE and the handler
            const bool second = x - 0x55a28000 < 0x1000 && (c.secondBits & 1) && !(c.secondBits & kS);
            if (!untranslated && x - 0x55a26000 >= 0x1000 && !second) outside = true;
        }
        check("instruction words from other physical addresses", outside, 0);
        const Walk head(t.bus.walk.begin(), t.bus.walk.begin() + std::min<long>(3, (long)t.bus.walk.size()));
        checkWalk(head, {rd(rootOf(first, 1), kPointers | 0xb), rd(pointerOf(first), kPages | 0xb),
                         rd(kPages + 0x10, 0x55a26009)});
        check("at most one search for each page", t.bus.walk.size() <= 6, 1);
        if (v == 2) {
            const uint32_t sp = now.ssp;
            check("SSP", sp, kStack - 60);
            check("frame: SR", t.bus.ram.get(sp, 2), 0);
            check("frame: PC", t.bus.ram.get(sp + 2, 4), c.faultPc);
            check("frame: SSW without the size", sswAt(t.bus.ram, sp) & ~0x60u, c.busError ? 0x0102 : 0x0502);
            check("frame: write-backs", t.bus.ram.get(sp + 0xe, 4), 0);
            check("frame: write-back 1", t.bus.ram.get(sp + 0x12, 2), 0);
            check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), second);
            // The handler loads the page and returns
            t.both(kPages + 0x14, 4, 0x55a28009);
            t.both(now.pc, 2, 0xf518); // PFLUSHA
            t.both(now.pc + 2, 2, 0x4e73);
            t.isp = sp;
            t.pc = now.pc;
            t.sr = 0x2700;
            t.load();
            for (int i = 0; i < 3; i++) t.cpu.step();
            t.cpu.getRegisters(now);
            check("PC after the return", now.pc, 0x12345002);
            check("D0 after the return", now.d[0], added);
            check("SSP after the return", now.ssp, kStack);
        }
    }

    // Instructions and data have their own entries (UM 3-1) and TTRs. A PC-relative operand is data (UM 3-30, 8-28)
    begin("PC-relative operand");
    map(first, 5, 0x55a26009, 0xb, 0xb);
    t.both(0x55a26100, 4, 0x203a00fe); // MOVE.L ($100,PC),D0
    t.both(0x55a26200, 4, 0xcafe0000);
    t.both(0x55a26104, 4, 0x4e714e71);
    t.both(kCode, 2, 0x4ef9); // JMP
    t.both(kCode + 2, 4, first + 0x100);
    m68k::Mmu040Registers r = t.registers();
    r.itt1 = 0x0000a000;
    t.set(r);
    cases++;
    t.load();
    t.clear();
    t.cpu.step();
    check("one search for the code", t.bus.walk.size(), 3);
    t.bus.clear();
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("D0", now.d[0], 0xcafe0000);
    check("one search for the operand", t.bus.walk.size(), 3);
    check("function code of the operand", t.bus.bytes.count(ByteAccess{0x55a26200, false, 5}), 1);
}

// Runs user code from the logical address pc: RTE at kCode, with a frame $0. True after its step if it is there
bool startUser(uint32_t pc) {
    t.both(kStack - 8, 2, 0);
    t.both(kStack - 6, 4, pc);
    t.both(kStack - 2, 2, 0);
    t.both(kCode, 2, 0x4e73);
    t.pc = kCode;
    t.sr = 0x2700;
    t.isp = kStack - 8;
    t.load();
    t.clear();
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    return check("PC after RTE", now.pc, pc);
}

// "An ATC access error is not reported immediately, if the last 16 bits of a page is either an A-line, illegal, CHK, or
// unimplemented instruction and the next page is non-resident": then the access error comes instead of the exception of
// the instruction, with the PC of the instruction and the first long word of the missing page (UM 3-30, 3-31)
void testLastWord() {
    const uint32_t first = 0x12344000, second = 0x12345000, sp = kStack - 60;
    static const struct {
        const char* name;
        int length; // words
        uint16_t words[2];
        int vector;     // of the instruction, 0: none
        bool replaced;  // by the access error
    } kCases[] = {
        {"line A", 1, {0xa123, 0}, 10, true},
        {"line F", 1, {0xfe00, 0}, 11, true},
        {"ILLEGAL", 1, {0x4afc, 0}, 4, true},
        {"BKPT", 1, {0x4848, 0}, 4, true}, // an illegal instruction after its cycle (UM 8-12)
        {"FSIN.X FP0,FP0", 2, {0xf200, 0x000e}, 11, true},
        {"CHK.W D1,D0", 1, {0x4181, 0}, 6, true},
        {"CHK.L D1,D0", 1, {0x4101, 0}, 6, true},
        {"CHK.W D2,D2 without a trap", 1, {0x4582, 0}, 0, false},
        // The manual names no others
        {"TRAP #1", 1, {0x4e41, 0}, 33, false},
        {"DIVU.W D3,D0, D3 = 0", 1, {0x80c3, 0}, 5, false},
        {"MOVE D0,SR in user mode", 1, {0x46c0, 0}, 8, false},
        {"TRAPV", 1, {0x4e76, 0}, 7, false},
    };
    enum { kInvalid, kSupervisor, kBusError, kResident, kEarlier, kWays };
    for (const auto& c : kCases) {
        for (int way = 0; way < kWays; way++) {
            cases++;
            begin(c.name);
            // kEarlier: the instruction has a word of its page behind it
            const uint32_t at = second - 2 * (uint32_t)c.length - (way == kEarlier ? 2 : 0);
            const uint32_t bits = way == kInvalid || way == kEarlier ? 0 : way == kSupervisor ? 0x89 : 9;
            map(first, 1, 0x55a26009, 0xb, 0xb);
            map(second, 1, 0x55a28000 | bits, 0xb, 0xb);
            for (uint32_t i = 0; i < 0x1000; i += 2) t.both(0x55a26000 + i, 2, 0x4e71);
            for (uint32_t i = 0; i < 0x1000; i += 2) t.both(0x55a28000 + i, 2, 0x4e71);
            for (int k = 0; k < c.length; k++) t.both(0x55a26000 + (at & 0xfff) + 2 * (uint32_t)k, 2, c.words[k]);
            m68k::Mmu040Registers r = t.registers();
            r.itt1 = 0x0000a000;
            t.set(r);
            t.d[0] = 0x7000; // above D1
            t.d[1] = 0x10;
            t.d[2] = 1;
            t.d[3] = 0;
            if (!startUser(at)) continue;
            if (c.vector == 7) { // V, which RTE has not set
                m68k::Registers v;
                t.cpu.getRegisters(v);
                v.sr |= kV;
                t.cpu.setRegisters(v);
            }
            t.bus.fail = way == kBusError;
            t.bus.failAt = 0x55a28000;
            m68k::Registers now;
            const auto vector = [&] {
                t.cpu.step();
                t.cpu.getRegisters(now);
                return now.pc >= handler(2) && now.pc < handler(256) ? (int)(now.pc - handler(0)) / 16 : 0;
            };
            int v = vector();
            t.bus.fail = false;
            // A supervisor page counts as a missing one, a bus error does not (choice)
            const bool missing = way == kInvalid || way == kSupervisor;
            check("vector", (unsigned long)v, (unsigned long)(missing && c.replaced ? 2 : c.vector));
            if (v != 2) continue;
            check("SSP", now.ssp, sp);
            check("frame: PC", t.bus.ram.get(sp + 2, 4), at);
            check("frame: SR", t.bus.ram.get(sp, 2) & 0xfff0, 0);
            check("frame: SSW without the size", sswAt(t.bus.ram, sp) & ~0x60u, 0x0502);
            check("frame: write-backs 3 and 2", t.bus.ram.get(sp + 0xe, 4), 0);
            check("frame: write-back 1", t.bus.ram.get(sp + 0x12, 2), 0);
            check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), second);
            check("D0", now.d[0], 0x7000);
            // With the page there, the instruction runs again and takes its own exception
            t.both(kPages + 0x14, 4, 0x55a28009);
            t.both(now.pc, 2, 0x4e73);
            t.set(t.registers());
            now.prefetch[0] = 0x4e73;
            t.cpu.setRegisters(now);
            check("RTE of the handler", (unsigned long)vector(), 0);
            check("vector after it", (unsigned long)vector(), (unsigned long)c.vector);
        }
    }

    // BSR as the last word of a page, before a missing one, whose push fails: the access error is that of the push, and
    // the fetch that the jump makes useless is none (UM 8-6)
    for (int invalid = 0; invalid < 2; invalid++) {
        cases++;
        begin(invalid ? "BSR before an invalid page, stack page invalid"
                      : "BSR before an invalid page, stack page protected");
        map(first, 1, 0x55a26009, 0xb, 0xb);
        map(second, 1, 0, 0xb, 0xb);
        map(0x12346000, 1, invalid ? 0 : 0x55a2a00d, 0xb, 0xb);
        for (uint32_t i = 0; i < 0x1000; i += 2) t.both(0x55a26000 + i, 2, 0x4e71);
        t.both(0x55a26ffe, 2, 0x61f0); // BSR.B to $12344FF0
        m68k::Mmu040Registers r = t.registers();
        r.itt1 = 0x0000a000;
        t.set(r);
        t.usp = 0x12346100;
        if (!startUser(second - 2)) continue;
        m68k::Registers now;
        t.cpu.step();
        t.cpu.getRegisters(now);
        check("PC", now.pc, handler(2));
        check("SSP", now.ssp, sp);
        check("USP", now.usp, 0x123460fc);
        check("frame: PC", t.bus.ram.get(sp + 2, 4), 0x12344ff0);
        check("frame: SSW", sswAt(t.bus.ram, sp), 0x0401);
        check("frame: write-back 3", t.bus.ram.get(sp + 0xe, 2), 0);
        check("frame: write-back 2 status", t.bus.ram.get(sp + 0x10, 2), 0x81);
        check("frame: write-back 1", t.bus.ram.get(sp + 0x12, 2), 0);
        check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), 0x123460fc);
        check("frame: write-back 2 address", t.bus.ram.get(sp + 0x20, 4), 0x123460fc);
        check("frame: write-back 2 data", t.bus.ram.get(sp + 0x24, 4), second);
        // The program goes on at the target, still without the next page
        t.both(now.pc, 2, 0x4e73);
        now.prefetch[0] = 0x4e73;
        t.cpu.setRegisters(now);
        t.cpu.step();
        t.cpu.step();
        t.cpu.getRegisters(now);
        check("PC after the return and a NOP", now.pc, 0x12344ff2);
    }

    // setRegisters() with another PC drops a fetch that has failed, and that it was an ATC fault (choice): ILLEGAL
    // there is no access error
    cases++;
    begin("setRegisters() after a failed fetch");
    map(first, 1, 0x55a26009, 0xb, 0xb);
    map(second, 1, 0, 0xb, 0xb);
    t.both(0x55a26ffe, 2, 0x4e71);
    m68k::Mmu040Registers low = t.registers();
    low.itt1 = 0x0000a000;
    t.set(low);
    if (startUser(second - 2)) {
        m68k::CpuState s;
        t.cpu.saveState(s);
        check("the fetch has failed", s.failedFetch != 0 && s.failedFetchAtc, 1);
        t.both(kCode + 0x10, 2, 0x4afc);
        t.pc = kCode + 0x10;
        t.sr = 0x2700;
        t.isp = kStack;
        t.load();
        t.cpu.saveState(s);
        check("no failed fetch", s.failedFetch != 0 || s.failedFetchAtc, 0);
        t.cpu.step();
        m68k::Registers there;
        t.cpu.getRegisters(there);
        check("PC", there.pc, handler(4));
    }

    // STOP on the end of a page: the next word is not needed before the interrupt has been taken
    cases++;
    begin("STOP before an invalid page");
    map(first, 6, 0x55a26009, 0xb, 0xb);
    t.both(0x55a26ffc, 4, 0x4e722000); // STOP #$2000
    m68k::Mmu040Registers r = t.registers();
    r.itt1 = 0x0000a000;
    t.set(r);
    t.both(kCode, 2, 0x4ef9); // JMP
    t.both(kCode + 2, 4, first + 0xffc);
    t.load();
    for (int i = 0; i < 4; i++) t.cpu.step();
    check("stopped", t.cpu.waitingInStop(), 1);
    t.cpu.setIPL(3);
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("the interrupt", now.pc, handler(27));
    check("stacked PC", t.bus.ram.get(now.ssp + 2, 4), second);
    t.cpu.setIPL(0);
}

// The words after a MOVEC to TC are fetched with the new translation (choice)
void testMovecFetch() {
    cases++;
    begin("MOVEC to TC, then the next instruction", 0);
    map(kCode, 6, 0x55a26009, 0xb, 0xb);
    m68k::Mmu040Registers r = t.registers();
    r.itt1 = 0;
    t.set(r);
    t.both(kCode, 4, 0x4e7b0003);     // MOVEC D0,TC
    t.both(kCode + 4, 2, 0x7201);     // MOVEQ #1,D1
    t.both(0x55a26004, 2, 0x7202);    // MOVEQ #2,D1
    t.d[0] = kTcE;
    t.load();
    t.cpu.step();
    t.cpu.step();
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("D1", now.d[1], 2);
    check("PC", now.pc, kCode + 6);
}

// A PC relative operand is data: the data TTRs and the data ATC translate it, not those of its
// instruction (UM 3-30)
void testPcRelative() {
    for (int kind = 0; kind < 2; kind++) {
        cases++;
        begin(kind ? "PC relative operand through a data TTR" : "PC relative operand through the tables");
        map(kCode + 0x102, 5, 0x55a26009, 0xb, 0xb);
        t.bus.ram.put(0x55a26102, 4, 0x11223344);
        t.bus.ram.put(kCode + 0x102, 4, 0x55667788);
        m68k::Mmu040Registers r = t.registers();
        r.dtt0 = kind ? 0x0000a000 : 0; // logical addresses $00xxxxxx, supervisor
        r.dtt1 = 0;
        t.set(r);
        t.both(kCode, 4, 0x223a0100); // MOVE.L ($100,PC),D1
        t.load();
        t.clear();
        t.cpu.step();
        m68k::Registers now;
        t.cpu.getRegisters(now);
        check("D1", now.d[1], kind ? 0x55667788 : 0x11223344);
        check("table accesses", t.bus.walk.size(), kind ? 0 : 3);
        check("function code", t.bus.bytes.count(ByteAccess{kind ? kCode + 0x102 : 0x55a26102, false, 5}), 1);
    }
}

// The words after a MOVEC to one of the seven registers that control the translation (TC, the TTRs and the root
// pointers, not MMUSR) are fetched again (choice). The word behind the MOVEC is in the processor already when the
// memory changes
void testMovecRefetch() {
    for (uint32_t control : {0x003u, 0x004u, 0x005u, 0x006u, 0x007u, 0x806u, 0x807u}) {
        cases++;
        char name[40];
        snprintf(name, sizeof name, "fetch after MOVEC to $%03X", (unsigned)control);
        begin(name);
        const m68k::Mmu040Registers r = t.registers();
        t.d[0] = control == 0x003 ? r.tc : control == 0x005 ? r.itt1 : control == 0x007 ? r.dtt1
                 : control >= 0x806 ? kRootS : 0;
        t.both(kCode, 2, 0x4e71);
        t.both(kCode + 2, 4, 0x4e7b0000 | control); // MOVEC D0,Rc
        t.both(kCode + 6, 2, 0x7201);               // MOVEQ #1,D1
        t.load();
        t.cpu.step();
        t.both(kCode + 6, 2, 0x7202); // MOVEQ #2,D1
        t.cpu.step();
        t.cpu.step();
        m68k::Registers now;
        t.cpu.getRegisters(now);
        check("D1", now.d[1], 2);
        check("PC", now.pc, kCode + 8);
    }
}

// Exception processing goes through the data MMU: a frame that cannot be written gives an access error, and one of the
// access error itself stops the processor (UM 8-7)
void testStack() {
    const uint32_t stack = 0x12345000; // its page is invalid below, resident above
    begin("access error during the access error");
    map(stack - 0x1000, 5, 0, 0xb, 0xb);
    map(stack, 5, 0x55a28019, 0xb, 0xb);
    t.isp = stack + 16;
    t.a[0] = stack - 0x100; // the frame of the error goes there, too
    t.both(kCode, 2, 0x2010); // MOVE.L (A0),D0
    t.load();
    cases++;
    t.cpu.step();
    check("halted", t.cpu.halted(), 1);

    begin("the handler of an access error is on an invalid page"); // (UM 8-7: halted)
    map(0, 6, 0x00000009, 0xb, 0xb);
    t.both(kPages + 4, 4, kCode | 9);
    m68k::Mmu040Registers tt = t.registers();
    tt.itt1 = 0;
    t.set(tt);
    t.a[0] = stack;
    t.both(kCode, 2, 0x2010);
    t.load();
    cases++;
    t.cpu.step();
    t.cpu.step();
    check("halted", t.cpu.halted(), 1);

    begin("TRAP on a translated stack");
    map(stack, 5, 0x55a28009, 0xb, 0xb);
    t.isp = stack + 0x100;
    t.both(kCode, 2, 0x4e41);
    t.load();
    t.clear();
    cases++;
    t.cpu.step();
    m68k::Registers r;
    t.cpu.getRegisters(r);
    check("PC", r.pc, handler(33));
    check("frame", t.bus.ram.get(0x55a280fe, 2), 33 * 4);
    checkWalk(t.bus.walk, {rd(rootOf(stack, 5), kPointers | 0xb), rd(pointerOf(stack), kPages | 0xb),
                           rd(kPages + 0x14, 0x55a28009), wr(kPages + 0x14, 0x55a28019)});
}

// A bus error of an operand that is translated: the frame has logical addresses, write-back 1 (UM 8-29, 3), and neither
// ATC nor MA, also if the failed cycle is on the second page (UM 8-25, 8-26)
void testBusError() {
    const uint32_t at = 0x12345ffe, sp = kStack - 60;
    for (int part = 0; part < 2; part++) {
        cases++;
        begin(part ? "bus error on the second page" : "bus error on the first page");
        map(at, 1, 0x55a26019, 0xb, 0xb);
        map(at + 2, 1, 0x66628019, 0xb, 0xb);
        t.a[0] = at;
        t.sr = 0;
        t.both(kCode, 2, 0x2080); // MOVE.L D0,(A0)
        t.load();
        t.clear();
        t.bus.fail = true;
        t.bus.failAt = part ? 0x66628001 : 0x55a26ffe;
        t.cpu.step();
        t.bus.fail = false;
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("PC", r.pc, handler(2));
        check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode + 2);
        check("frame: SSW", sswAt(t.bus.ram, sp), 0x0001);
        check("frame: write-backs 3 and 2", t.bus.ram.get(sp + 0xe, 4), 0);
        check("frame: write-back 1 status", t.bus.ram.get(sp + 0x12, 2), 0x81);
        check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), at);
        check("frame: write-back 1 address", t.bus.ram.get(sp + 0x28, 4), at);
        check("frame: write-back 1 data", t.bus.ram.get(sp + 0x2c, 4), 0x03040102); // UM Table 8-5
        check("written on the first page", t.bus.bytes.count(ByteAccess{0x55a26ffe, true, 1}), (unsigned long)part);
    }
}

// The same for a read: the instruction starts again, and there is no write-back (UM 8-24 to 8-28)
void testReadBusError() {
    const uint32_t at = 0x12345ffe, sp = kStack - 60;
    for (int part = 0; part < 2; part++) {
        cases++;
        begin(part ? "bus error of a read on the second page" : "bus error of a read on the first page");
        map(at, 1, 0x55a26019, 0xb, 0xb);
        map(at + 2, 1, 0x66628019, 0xb, 0xb);
        t.a[0] = at;
        t.sr = 0;
        t.both(kCode, 2, 0x2018); // MOVE.L (A0)+,D0
        t.load();
        t.clear();
        t.bus.fail = true;
        t.bus.failAt = part ? 0x66628000 : 0x55a26fff;
        t.cpu.step();
        t.bus.fail = false;
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("PC", r.pc, handler(2));
        check("D0", r.d[0], 0x01020304);
        check("A0", r.a[0], at);
        check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode);
        check("frame: SSW", sswAt(t.bus.ram, sp), 0x0101);
        check("frame: write-backs 3 and 2", t.bus.ram.get(sp + 0xe, 4), 0);
        check("frame: write-back 1 status", t.bus.ram.get(sp + 0x12, 2), 0);
        check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), at);
    }
}

// Operands of more than one long word: which writes the frame lists, and that nothing is written before
void testLongOperands() {
    const uint32_t at = 0x12345000;
    const uint32_t sp = kStack - 60;
    const auto run = [&](uint16_t w0, uint16_t w1, int length) {
        cases++;
        t.both(kCode, 2, w0);
        t.both(kCode + 2, 2, length > 1 ? w1 : 0x4e71);
        t.pc = kCode;
        t.isp = kStack;
        t.sr = 0x2700;
        t.load();
        t.clear();
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        return r.pc;
    };
    const auto written = [&] { // in the pages of the operand
        int n = 0;
        for (const ByteAccess& x : t.bus.bytes) n += x.write && (x.address & kMask) >= kFrames;
        return (unsigned long)n;
    };
    // FSAVE looks at both pages before it writes (UM 7-38), and starts again: no write-back
    for (int part = 0; part < 2; part++) {
        begin(part ? "FSAVE, second page invalid" : "FSAVE, first page protected");
        map(at, 5, part ? 0x55a26019 : 0x55a2601d, 0xb, 0xb);
        map(at + 0x1000, 5, part ? 0 : 0x55a28019, 0xb, 0xb);
        // FSIN is not in the hardware, so the frame has 52 bytes (UM 9-39). Its exception is not looked at
        check("vector of FSIN", (run(0xf200, 0x000e, 2) - handler(0)) / 16, 11);
        t.a[0] = at + 0x1000 - 16;
        check("vector", (run(0xf310, 0, 1) - handler(0)) / 16, 2);
        check("bytes written", written(), 0);
        check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode);
        check("frame: SSW without MA and the size", sswAt(t.bus.ram, sp) & ~0x0860u, 0x0405);
        check("frame: write-backs 3 and 2", t.bus.ram.get(sp + 0xe, 4), 0);
        check("frame: write-back 1", t.bus.ram.get(sp + 0x12, 2), 0);
        // The state is still in the FPU
        t.a[0] = kFrames;
        m68k::Mmu040Registers r = t.registers();
        r.tc = 0;
        t.set(r);
        check("PC after FSAVE", run(0xf310, 0, 1), kCode + 2);
        check("the frame of FSIN", t.bus.ram.get(kFrames, 4) >> 16, 0x4130);
    }

    // A bit field of five bytes on a protected page: a long word in write-back 2 and a byte in write-back 3 (UM
    // Table 8-6; that the parts are these is a choice of #165)
    begin("BFINS of five bytes, write-protected");
    map(at, 5, 0x55a2600d, 0xb, 0xb);
    for (uint32_t i = 0; i < 8; i++) t.both(0x55a26100 + i, 1, 0x11 * (i + 1));
    t.a[0] = at + 0x100;
    t.d[0] = 0xabcdef98;
    check("vector", (run(0xefd0, 0x0100, 2) - handler(0)) / 16, 2); // BFINS D0,(A0){4:32}
    check("bytes written", written(), 0);
    check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode + 4);
    check("frame: SSW", sswAt(t.bus.ram, sp), 0x0405);
    check("frame: write-back 3 status", t.bus.ram.get(sp + 0xe, 2), 0xa5);
    check("frame: write-back 2 status", t.bus.ram.get(sp + 0x10, 2), 0x85);
    check("frame: write-back 1 status", t.bus.ram.get(sp + 0x12, 2), 0);
    check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), at + 0x100);
    check("frame: write-back 2 address", t.bus.ram.get(sp + 0x20, 4), at + 0x100);
    check("frame: write-back 2 data", t.bus.ram.get(sp + 0x24, 4), 0x1abcdef9);
    check("frame: write-back 3 address", t.bus.ram.get(sp + 0x18, 4), at + 0x104);
    check("frame: write-back 3 data", t.bus.ram.get(sp + 0x1c, 4) & 0xff, 0x85);

    // The field on two pages, of which the second is protected, so that the reads are good
    for (int kind = 0; kind < 3; kind++) {
        begin(kind == 0 ? "BFINS, long word on two pages" : kind == 1 ? "BFINS, byte on the second page"
                                                                      : "BFINS, bus error and protected page");
        map(at, 5, 0x55a26019, 0xb, 0xb);
        map(at + 0x1000, 5, 0x55a2801d, 0xb, 0xb);
        const uint32_t room = kind ? 4 : 2, field = at + 0x1000 - room;
        for (uint32_t i = 0; i < 5; i++) {
            t.both(i < room ? 0x55a27000 - room + i : 0x55a28000 + i - room, 1, 0x11 * (i + 1));
        }
        t.a[0] = field;
        t.d[0] = 0xabcdef98;
        t.both(kCode, 4, 0xefd00100);
        t.pc = kCode;
        t.isp = kStack;
        t.sr = 0x2700;
        t.load();
        t.clear();
        cases++;
        t.bus.failWrites = kind == 2; // the reads of the field are good
        t.bus.failAt = 0x55a26ffc;
        t.cpu.step();
        t.bus.failWrites = false;
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("PC", r.pc, handler(2));
        check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode + 4);
        const auto at32 = [&](uint32_t offset) { return t.bus.ram.get(sp + offset, 4); };
        const auto at16 = [&](uint32_t offset) { return t.bus.ram.get(sp + offset, 2); };
        if (kind == 1) { // only the byte fails: write-back 2
            check("bytes written", written(), 4);
            check("the long word", t.bus.ram.get(0x55a26ffc, 4), 0x1abcdef9);
            check("frame: SSW", sswAt(t.bus.ram, sp), 0x0425);
            check("frame: write-back 3 status", at16(0xe), 0);
            check("frame: write-back 2 status", at16(0x10), 0xa5);
            check("frame: write-back 1 status", at16(0x12), 0);
            check("frame: fault address", at32(0x14), at + 0x1000);
            check("frame: write-back 2 address", at32(0x20), at + 0x1000);
            check("frame: write-back 2 data", at32(0x24) & 0xff, 0x85);
            continue;
        }
        check("bytes written", written(), 0);
        // An ATC fault on the second page, or the bus error: write-back 2 or 1 (UM 8-29). The byte is in write-back 3
        check("frame: SSW", sswAt(t.bus.ram, sp), kind ? 0x0005 : 0x0c05);
        check("frame: write-back 3 status", at16(0xe), 0xa5);
        check("frame: write-back 2 status", at16(0x10), kind ? 0 : 0x85);
        check("frame: write-back 1 status", at16(0x12), kind ? 0x85 : 0);
        check("frame: fault address", at32(0x14), field);
        check("frame: address of the long word", at32(kind ? 0x28 : 0x20), field);
        check("frame: the long word", at32(kind ? 0x2c : 0x24), 0x1abcdef9);
        check("frame: write-back 3 address", at32(0x18), field + 4);
        check("frame: write-back 3 data", at32(0x1c) & 0xff, 0x85);
    }

    // The pages of both operands are looked at before the lock, the first operand first (choice), and in a search only
    // the read-modify-write that sets U is locked (UM 3-21)
    begin("CAS2, both operands with a search");
    map(at, 5, 0x55a26019, 0xb, 0xb);
    map(at + 0x1000, 5, 0x55a28019, 0xb, 0xb);
    t.a[0] = at + 0x10;
    t.a[1] = at + 0x1020;
    t.d[0] = t.bus.ram.get(0x55a26010, 4);
    t.d[1] = t.bus.ram.get(0x55a28020, 4);
    t.both(kCode + 4, 2, 0x9081);
    check("PC", run(0x0efc, 0x8080, 2), kCode + 6);
    checkWalk(t.bus.walk, {rd(rootOf(at, 5), kPointers | 0xb), rd(pointerOf(at), kPages | 0xb),
                           rd(kPages + 0x14, 0x55a26019), rd(rootOf(at, 5), kPointers | 0xb),
                           rd(pointerOf(at), kPages | 0xb), rd(kPages + 0x18, 0x55a28019)});
    check("locks", t.bus.locks, 1);
    check("accesses to the operands without a lock", t.bus.unlocked, 0);

    // CAS2 whose second operand takes the place of the first in a full set of the ATC: a search while the bus is
    // locked. The lock is one from the first read to the last write (UM 7-26). Which entry is replaced is not known, so
    // there are four phases, and one of them has it. In memory U of the first page is 0 again
    int inside = 0;
    for (uint32_t phase = 0; phase < 4; phase++) {
        begin("CAS2, two pages of a full set");
        for (uint32_t i = 0; i < 4; i++) map(0x12005000 + i * 0x10000, 5, 0x00020019 + (i << 12), 0xb, 0xb);
        // The fifth is behind the next pointer descriptor, with a page table of its own
        t.both(pointerOf(0x12045000), 4, (kPages + 0x100) | 0xb);
        t.both(kPages + 0x114, 4, 0x00024019);
        for (uint32_t i = 0; i < 4 + phase; i++) {
            t.a[0] = 0x12005000 + (i & 3) * 0x10000;
            t.step(Tester::make(Tester::kLoad, 4));
        }
        t.both(kPages + 0x14, 4, 0x00020011);
        t.a[0] = 0x12005010;
        t.a[1] = 0x12045020;
        t.d[0] = t.bus.ram.get(0x20010, 4);
        t.d[1] = t.bus.ram.get(0x24020, 4);
        t.d[2] = 0x5a5a1234;
        t.both(kCode + 4, 2, 0x9081);
        check("PC", run(0x0efc, 0x8080, 2), kCode + 6);
        check("first operand", t.bus.ram.get(0x20010, 4), 0x5a5a1234);
        check("second operand", t.bus.ram.get(0x24020, 4), 0x5a5a1234);
        check("bus lock after it", t.bus.locked, 0);
        const bool again = t.bus.walk.size() > 3; // the search for the second page has three
        inside += again;
        for (size_t i = 3; i < t.bus.walk.size(); i++) check("lock of the search", t.bus.walk[i].locked, 1);
        check("locks", t.bus.locks, 1);
        check("accesses to the operands without a lock", t.bus.unlocked, 0);
        check("U of the first page", t.bus.ram.get(kPages + 0x14, 4), again ? 0x00020019 : 0x00020011);
    }
    check("searches in the lock of CAS2", inside >= 1, 1);

    // CAS2: the read of a protected operand is the access that fails (UM 8-28). Nothing is read or written
    // "unless all pages touched by the instruction" can be written
    for (int kind = 0; kind < 3; kind++) {
        begin(kind == 0 ? "CAS2, first operand protected" : kind == 1 ? "CAS2, second operand protected"
                                                                      : "CAS2, second page of the second operand");
        map(at, 5, kind ? 0x55a26019 : 0x55a2601d, 0xb, 0xb);
        map(at + 0x1000, 5, kind == 1 ? 0x55a2801d : 0x55a28019, 0xb, 0xb);
        map(at + 0x2000, 5, 0, 0xb, 0xb);
        t.a[0] = at + 0x10;
        t.a[1] = kind == 2 ? at + 0x1ffe : at + 0x1020;
        t.d[0] = t.bus.ram.get(0x55a26010, 4);
        t.d[1] = t.bus.ram.get(0x55a28020, 4);
        t.both(kCode + 4, 2, 0x9081); // CAS2.L D0:D1,D2:D2,(A0):(A1)
        check("vector", (run(0x0efc, 0x8080, 2) - handler(0)) / 16, 2);
        check("bytes written", written(), 0);
        unsigned long touched = 0;
        for (const ByteAccess& x : t.bus.bytes) touched += (x.address & kMask) >= kFrames;
        check("bytes read or written", touched, 0);
        check("frame: PC", t.bus.ram.get(sp + 2, 4), kCode);
        check("frame: SSW", sswAt(t.bus.ram, sp), kind == 2 ? 0x0f05 : 0x0705);
        check("frame: write-backs 3 and 2", t.bus.ram.get(sp + 0xe, 4), 0);
        check("frame: fault address", t.bus.ram.get(sp + 0x14, 4), t.a[kind != 0]);
        check("bus lock after it", t.bus.locked, 0);
    }
}

// ---- PFLUSH and PTEST

// Table accesses for a fetch from the logical address, for supervisor code. $00xxxxxx is transparent
unsigned long fetchSearch(uint32_t logical) {
    m68k::Mmu040Registers r;
    t.cpu.getMmu040Registers(r);
    check("ITT1 for fetchSearch()", r.itt1, 0x0000c000);
    t.both(kCode, 2, 0x4ef9); // JMP
    t.both(kCode + 2, 4, logical);
    t.pc = kCode;
    t.sr = 0x2700;
    t.isp = kStack;
    t.load();
    t.clear();
    t.cpu.step();
    return (unsigned long)t.bus.walk.size();
}
void onlyLowCode() { // for both privileges. It flushes too
    m68k::Mmu040Registers r = t.registers();
    r.itt1 = 0x0000c000;
    t.set(r);
}
unsigned long userFetchSearch(uint32_t logical) {
    startUser(logical);
    return (unsigned long)t.bus.walk.size();
}
unsigned long loadSearch(uint32_t logical, bool user = false) {
    t.sr = user ? 0 : 0x2700;
    t.a[0] = logical;
    t.step(Tester::make(Tester::kLoad, 4));
    return (unsigned long)t.bus.walk.size();
}
// The status of PTEST for the address
uint32_t ptest(uint32_t logical, uint32_t dfc, bool write, int fail = -1) {
    t.sr = 0x2700;
    t.dfc = dfc;
    t.a[0] = logical;
    t.step(Tester::make(Tester::kPtest, 0, write), fail);
    m68k::Mmu040Registers now;
    t.cpu.getMmu040Registers(now);
    return now.mmusr;
}
void pflush(uint32_t logical, uint32_t dfc, int mode) {
    t.sr = 0x2700;
    t.dfc = dfc;
    t.a[0] = logical;
    t.step(Tester::make(Tester::kPflush, 0, mode));
}
enum { kFlushN, kFlush, kFlushAllN, kFlushAll }; // PRM 6-36

void testPtest() {
    const uint32_t at = 0x12345678, descriptor = kPages + 0x14;

    // PTESTW sets M, PTESTR does not (PRM 6-70; UM 3-7, 3-21), and the ATC has the entry afterwards (UM 3-33)
    for (int write = 0; write < 2; write++) {
        begin(write ? "PTESTW" : "PTESTR of a page with M = 0");
        map(at, 5, 0x55a27001, 0xb, 0xb);
        check("MMUSR", ptest(at, 5, write), write ? 0x55a27011 : 0x55a27001);
        check("page descriptor", t.bus.ram.get(descriptor, 4), write ? 0x55a27019 : 0x55a27009);
        check("search of a load", loadSearch(at), 0);
        t.a[0] = at;
        t.step(Tester::make(Tester::kStore, 4));
        check("search of a store", t.bus.walk.empty(), write);
    }

    // The old entry of the address goes first (UM 3-33): a changed descriptor counts
    begin("PTEST flushes the entry");
    map(at, 5, 0x55a27009, 0xb, 0xb);
    loadSearch(at);
    t.both(descriptor, 4, 0x66628009);
    check("search of a load", loadSearch(at), 0);
    check("MMUSR", ptest(at, 5, false), 0x66628001);
    check("search of a load after PTEST", loadSearch(at), 0);
    check("physical address", t.bus.bytes.count(ByteAccess{0x66628678, false, 5}), 1);

    // W and S are only reported, not a violation (UM 3-7). Choice: M stays as it is for a write that
    // is not allowed
    begin("PTESTW, W in the root descriptor");
    map(at, 5, 0x55a27009, 0xf, 0xb);
    check("MMUSR", ptest(at, 5, true), 0x55a27005);
    check("page descriptor", t.bus.ram.get(descriptor, 4), 0x55a27009);
    begin("PTESTW for the user, supervisor page");
    map(at, 1, 0x55a27089, 0xb, 0xb);
    check("MMUSR", ptest(at, 1, true), 0x55a27081);
    check("page descriptor", t.bus.ram.get(descriptor, 4), 0x55a27089);

    // A failed search: W of the descriptors that it has read (UM 3-7), all else 0 (choice). Its entry stays (choice)
    begin("PTESTR, invalid page descriptor");
    map(at, 5, 0x55a277f0, 0xf, 0xb);
    check("MMUSR", ptest(at, 5, false), 0x00000004);
    t.both(descriptor, 4, 0x55a27009);
    t.a[0] = at;
    t.step(Tester::make(Tester::kLoad, 4));
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("access error", now.pc, handler(2));
    check("search", t.bus.walk.size(), 0);
    begin("PTESTR, invalid pointer table descriptor");
    map(at, 5, 0x55a27009, 0xf, 0);
    check("MMUSR", ptest(at, 5, false), 0x00000004);
    check("search", t.bus.walk.size(), 2);
    // A bus error of the search is B alone, and no exception (UM 3-6)
    for (int fail = 0; fail < 3; fail++) {
        begin("PTESTW with a bus error");
        map(at, 5, 0x55a277e5, 0xf, 0xf);
        check("MMUSR", ptest(at, 5, true, fail), 0x800);
        t.cpu.getRegisters(now);
        check("PC", now.pc, kCode + 2);
    }

    // DFC selects the root pointer and the ATC (UM 3-33)
    for (uint32_t dfc : {1u, 2u, 5u, 6u}) {
        char name[40];
        snprintf(name, sizeof name, "PTESTR, DFC = %d", (int)dfc);
        begin(name);
        onlyLowCode();
        map(at, 1, 0x00026009, 0xb, 0xb);
        map(at, 5, 0x00026009, 0xb, 0xb);
        for (uint32_t i = 0; i < 0x1000; i += 2) t.both(0x26000 + i, 2, 0x4e71);
        ptest(at, dfc, false);
        if (check("search", t.bus.walk.size(), 3)) {
            check("root descriptor", t.bus.walk[0].address, rootOf(at, (int)dfc));
        }
        // A look at one ATC does not change the other. Both are looked at for the privilege of DFC
        const bool data = (dfc & 3) == 1;
        check("entry for data", loadSearch(at, !(dfc & 4)) == 0, data);
        check("entry for instructions", (dfc & 4 ? fetchSearch(at) : userFetchSearch(at)) == 0, !data);
    }

    // PTEST flushes only the entry in the ATC of DFC (PRM 6-70): the other three of the address stay, with the old page
    for (uint32_t dfc : {1u, 2u, 5u, 6u}) {
        char name[40];
        snprintf(name, sizeof name, "other entries, DFC = %d", (int)dfc);
        begin(name);
        onlyLowCode();
        map(at, 1, 0x00026009, 0xb, 0xb);
        map(at, 5, 0x00026009, 0xb, 0xb);
        for (uint32_t i = 0; i < 0x4000; i += 2) t.both(0x26000 + i, 2, 0x4e71);
        loadSearch(at);
        loadSearch(at, true);
        fetchSearch(at);
        userFetchSearch(at);
        t.both(descriptor, 4, 0x00028009);
        check("MMUSR", ptest(at, dfc, false), 0x00028001);
        const auto page = [&](uint32_t want) { return want ? 0x28678u : 0x26678u; };
        check("supervisor data", loadSearch(at), 0);
        check("its page", t.bus.bytes.count(ByteAccess{page(dfc == 5), false, 5}), 1);
        check("user data", loadSearch(at, true), 0);
        check("its page", t.bus.bytes.count(ByteAccess{page(dfc == 1), false, 1}), 1);
        const auto fetched = [&](uint32_t a) { return std::count(t.bus.fetches.begin(), t.bus.fetches.end(), a) > 0; };
        check("supervisor code", fetchSearch(at), 0);
        check("its page", fetched(page(dfc == 6)), 1);
        check("user code", userFetchSearch(at), 0);
        check("its page", fetched(page(dfc == 2)), 1);
    }

    // A TTR matches: T and R alone (UM 3-7), without a search, and W is no matter. Choice: only the TTRs of the ATC
    // that DFC selects count. With E = 0 in TC the result is the same (choice, as UM 3-4 has it undefined)
    for (uint32_t tc : {kTcE, 0u}) {
        begin("PTESTW, transparent address", tc);
        onlyLowCode();
        map(at, 5, 0x55a27009, 0xb, 0xb);
        m68k::Mmu040Registers r = t.registers();
        r.dtt0 = 0x1200a000 | kW;
        t.set(r);
        check("MMUSR", ptest(at, 5, true), 3);
        check("search", t.bus.walk.size(), 0);
        if (tc) check("MMUSR for instructions", ptest(at, 6, true), 0x55a27011);
    }
    // The entry of the address is flushed all the same (choice)
    const auto movec = [&](int control, uint32_t value) { // does not flush
        t.sr = 0x2700;
        t.d[0] = value;
        t.step(Tester::make(Tester::kMovecTo, 4, control));
    };
    for (int e = 0; e < 2; e++) {
        begin(e ? "PTEST of a transparent address flushes" : "PTEST of a transparent address flushes, E = 0");
        map(at, 5, 0x55a27009, 0xb, 0xb);
        loadSearch(at);
        movec(0x006, 0x1200a000);
        if (!e) movec(0x003, 0);
        check("MMUSR", ptest(at, 5, false), 3);
        movec(0x006, 0);
        movec(0x003, kTcE);
        check("search of a load", loadSearch(at), 3);
    }

    // Without translation and TTR the result is undefined (UM 3-4): 0, no search, all entries stay (choice)
    begin("PTEST with E = 0 in TC");
    map(at, 5, 0x55a27009, 0xb, 0xb);
    loadSearch(at);
    movec(0x805, 0x12345005);
    movec(0x003, 0);
    t.dfc = 5;
    t.both(kCode, 2, 0xf568); // PTESTR (A0). Not in the model
    t.a[0] = at;
    t.pc = kCode;
    t.load();
    t.clear();
    cases++;
    t.cpu.step();
    m68k::Mmu040Registers r;
    t.cpu.getMmu040Registers(r);
    check("MMUSR", r.mmusr, 0);
    check("search", t.bus.walk.size(), 0);
    t.mmusr = r.mmusr;
    movec(0x003, kTcE);
    check("search of a load", loadSearch(at), 0);

    // Every address register (the register field, PRM 6-36, 6-71)
    for (uint32_t n = 0; n < 8; n++) {
        begin("PTESTR (An) and PFLUSH (An)");
        map(at, 5, 0x55a27009, 0xb, 0xb);
        t.dfc = 5;
        t.load();
        for (int step = 0; step < 2; step++) {
            cases++;
            m68k::Registers x;
            memset(&x, 0, sizeof x);
            for (uint32_t k = 0; k < 7; k++) x.a[k] = 0x00300000 * (k + 1); // others
            x.ssp = kStack;
            (n < 7 ? x.a[n] : x.ssp) = at;
            x.sr = 0x2700;
            x.pc = kCode;
            t.both(kCode, 2, (step ? 0xf508 : 0xf568) | n);
            x.prefetch[0] = (uint16_t)t.bus.ram.get(kCode, 2);
            x.prefetch[1] = 0x4e71;
            t.cpu.setRegisters(x);
            t.clear();
            t.cpu.step();
            check("table accesses", t.bus.walk.size(), step ? 0 : 3);
            t.cpu.getMmu040Registers(r);
            check("MMUSR", r.mmusr, 0x55a27001);
        }
        t.mmusr = r.mmusr;
        t.isp = kStack;
        check("search of a load", loadSearch(at), 3);
    }

    // The other forms with every register: PTESTW (An) gives what PTESTW (A0) gives. The PFLUSH forms, with the entry
    // that PTESTR has loaded global or not, and the entries of two other pages, one of them global (PRM 6-36, 6-71):
    // PFLUSHN (An) flushes the entry if it is not global, PFLUSH (An) flushes it, and neither the other pages; PFLUSHAN
    // flushes the entries that are not global, PFLUSHA all (testPflush() has the modes with A0 in detail)
    uint32_t written = 0;
    size_t accesses = 0;
    static const uint32_t kVariants[] = {0xf548, 0xf500, 0xf508, 0xf510, 0xf518, 0x1f500, 0x1f508, 0x1f510, 0x1f518};
    for (const uint32_t variant : kVariants) {
        const uint16_t form = (uint16_t)variant;
        const uint32_t g = variant >> 16; // the entry is global
        for (uint32_t n = 0; n < 8; n++) {
            begin(form == 0xf548 ? "PTESTW (An)" : "PFLUSH, PFLUSHN, PFLUSHAN, PFLUSHA with each register field");
            map(at, 5, 0x55a27009 | (g ? kG : 0), 0xb, 0xb);
            const uint32_t plain = at ^ 0x1000, global = at ^ 0x2000;
            t.dfc = 5;
            t.load();
            if (form != 0xf548) {
                map(plain, 5, 0x00026009, 0xb, 0xb);
                map(global, 5, 0x00028009 | kG, 0xb, 0xb);
                loadSearch(plain);
                loadSearch(global);
            }
            for (int step = form == 0xf548 ? 1 : 0; step < 2; step++) {
                cases++;
                m68k::Registers x;
                memset(&x, 0, sizeof x);
                for (uint32_t k = 0; k < 7; k++) x.a[k] = 0x00300000 * (k + 1); // others
                x.ssp = kStack;
                (n < 7 ? x.a[n] : x.ssp) = at;
                x.sr = 0x2700;
                x.pc = kCode;
                t.both(kCode, 2, step ? form | n : 0xf568 | n); // PTESTR (An) first, to load the entry
                x.prefetch[0] = (uint16_t)t.bus.ram.get(kCode, 2);
                x.prefetch[1] = 0x4e71;
                t.cpu.setRegisters(x);
                t.clear();
                t.cpu.step();
                t.cpu.getRegisters(x);
                check("the next instruction", x.pc, kCode + 2);
                t.cpu.getMmu040Registers(r);
                if (form == 0xf548) { // the three reads of the search and the update of the page descriptor
                    if (n == 0) written = r.mmusr, accesses = t.bus.walk.size();
                    check("table accesses as with A0", t.bus.walk.size(), accesses);
                    check("MMUSR as with A0", r.mmusr, written);
                    check("MMUSR has the page", r.mmusr >> 12, 0x55a27);
                }
            }
            t.mmusr = r.mmusr;
            t.isp = kStack;
            if (form != 0xf548) {
                // The reference model did not see the two steps: it loads the entry and flushes as the PRM says
                t.mmu.ptest(at, 5, false);
                if (form == 0xf500) t.mmu.pflushn(at, 5);
                else if (form == 0xf508) t.mmu.pflush(at, 5);
                else if (form == 0xf510) t.mmu.pflushan();
                else t.mmu.pflusha();
                const bool spares = form == 0xf500 || form == 0xf510; // the global entries
                check("the page flushed", loadSearch(at) != 0, !(g && spares));
                check("another page flushed", loadSearch(plain) != 0, form >= 0xf510);
                check("a global page flushed", loadSearch(global) != 0, form == 0xf518);
            }
        }
    }

    // Undefined function codes (PRM 6-35, 6-70): PTEST, PFLUSH (An) and PFLUSHN (An) do nothing (choice)
    static const uint16_t kWords[] = {0xf548, 0xf568, 0xf500, 0xf508};
    for (uint32_t dfc : {0u, 3u, 4u, 7u}) {
        for (uint16_t word : kWords) {
            begin("undefined DFC");
            map(at, 1, 0x55a27009, 0xb, 0xb);
            map(at, 5, 0x55a27009, 0xb, 0xb);
            m68k::Mmu040Registers m = t.registers();
            m.mmusr = 0x12345005;
            t.set(m);
            loadSearch(at);
            loadSearch(at, true);
            t.both(kCode, 2, word);
            t.pc = kCode;
            t.sr = 0x2700;
            t.isp = kStack;
            t.dfc = dfc;
            t.a[0] = at;
            t.load();
            t.clear();
            cases++;
            t.cpu.step();
            t.cpu.getRegisters(now);
            check("PC", now.pc, kCode + 2);
            t.cpu.getMmu040Registers(r);
            check("MMUSR", r.mmusr, 0x12345005);
            check("table accesses", t.bus.walk.size(), 0);
            check("search for the supervisor", loadSearch(at), 0);
            check("search for the user", loadSearch(at, true), 0);
        }
    }
}

// Which entries go: the address and the privilege have to match, in both ATCs, also if DFC names only one of them; the
// variants with N leave global entries (PRM 6-35, 6-36; UM 3-33)
void testPflush() {
    const uint32_t at = 0x12345678, other = 0x12346678;
    for (uint32_t p : {0u, kTcP}) {
        for (int e = 1; e >= 0; e--) { // also with E = 0 in TC (UM 3-4)
            for (int global = 0; global < 2; global++) {
                for (int mode = kFlushN; mode <= kFlushAll; mode++) {
                    for (uint32_t dfc : {1u, 2u, 5u, 6u}) {
                        char name[80];
                        snprintf(name, sizeof name, "PFLUSH mode %d, DFC %d%s%s%s", mode, (int)dfc,
                                 global ? ", global" : "", p ? ", 8 KB" : "", e ? "" : ", E = 0");
                        const auto prepare = [&] {
                            begin(name, kTcE | p);
                            onlyLowCode();
                            const uint32_t g = global ? kG : 0;
                            for (int fc : {1, 5}) {
                                map(at, fc, 0x00026009 | g, 0xb, 0xb);
                                map(other, fc, 0x00028009 | g, 0xb, 0xb);
                            }
                            for (uint32_t i = 0; i < 0x4000; i += 2) t.both(0x26000 + i, 2, 0x4e71);
                            fetchSearch(at);
                            fetchSearch(other);
                            userFetchSearch(at);
                            loadSearch(at);
                            loadSearch(other);
                            loadSearch(at, true);
                            const auto tc = [&](uint32_t value) {
                                t.sr = 0x2700;
                                t.d[0] = value;
                                t.step(Tester::make(Tester::kMovecTo, 4, 0x003));
                            };
                            if (!e) tc(p);
                            // Another address in the page. With 8 KB that is also one with another bit 12
                            pflush(at ^ (p ? 0x1ff0 : 0xff0), dfc, mode);
                            if (!e) tc(kTcE | p);
                        };
                        const bool all = mode >= kFlushAllN, spared = global && (mode == kFlushN || mode == kFlushAllN);
                        const bool supervisor = (all || (dfc & 4)) && !spared, user = (all || !(dfc & 4)) && !spared;
                        prepare();
                        check("supervisor data", loadSearch(at) != 0, supervisor);
                        check("user data", loadSearch(at, true) != 0, user);
                        check("another page", loadSearch(other) != 0, all && !spared);
                        // The ATC for instructions is another one, so that these looks have changed nothing there
                        check("supervisor code", fetchSearch(at) != 0, supervisor);
                        check("user code", userFetchSearch(at) != 0, user);
                        check("another page of code", fetchSearch(other) != 0, all && !spared);
                    }
                }
            }
        }
    }

    // The entry of a failed search is not global, whatever the descriptor says (choice)
    begin("PFLUSHN of the entry of a failed search");
    map(at, 5, 0x55a27008 | kG, 0xb, 0xb);
    check("MMUSR", ptest(at, 5, false), 0);
    pflush(at, 5, kFlushN);
    t.both(kPages + 0x14, 4, 0x55a27009);
    const uint32_t next = t.pc;
    check("search of a load", loadSearch(at), 3);
    m68k::Registers now;
    t.cpu.getRegisters(now);
    check("PC after the load", now.pc, next + 2);

    // PFLUSHA and PFLUSHAN do not look at DFC
    for (uint32_t dfc : {0u, 3u, 4u, 7u}) {
        for (int mode : {kFlushAllN, kFlushAll}) {
            begin("PFLUSHA with any DFC");
            map(at, 5, 0x55a27009, 0xb, 0xb);
            loadSearch(at);
            pflush(at, dfc, mode);
            check("search of a load", loadSearch(at), 3);
        }
    }
}

// Both are traced with T1 T0 = 01 (UM 8-10). The words after them are fetched through the ATCs as they are then
// (choice)
void testAfterFlush() {
    static const uint16_t kWords[] = {0xf500, 0xf508, 0xf510, 0xf518, 0xf548, 0xf568};
    for (uint16_t word : kWords) {
        cases++;
        begin("PFLUSH and PTEST with T0");
        map(0x12345678, 5, 0x55a27009, 0xb, 0xb);
        t.both(kCode, 2, word);
        t.a[0] = 0x12345678;
        t.dfc = 5;
        t.sr = 0x601f;
        t.load();
        t.clear();
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("PC", r.pc, handler(9));
        check("stacked SR", t.bus.ram.get(r.ssp, 2), 0x601f);
        check("stacked PC", t.bus.ram.get(r.ssp + 2, 4), kCode + 2);
    }

    // The code page gets another physical page, and each of them makes that count for the next instruction
    const uint32_t first = 0x12344000;
    for (uint16_t word : kWords) {
        cases++;
        begin("the instruction after PFLUSH or PTEST of its page");
        onlyLowCode();
        map(first, 5, 0x55a26009, 0xb, 0xb);
        for (uint32_t i = 0; i < 0x1000; i += 2) {
            t.both(0x55a26000 + i, 2, 0x7001); // MOVEQ #1,D0
            t.both(0x66628000 + i, 2, 0x7002); // MOVEQ #2,D0
        }
        t.both(0x55a26100, 2, word);
        t.dfc = 6;
        t.a[0] = first;
        check("search for the code", fetchSearch(first + 0x100), 3);
        t.both(kPages + 0x10, 4, 0x66628009);
        t.bus.clear();
        t.cpu.step();
        check("search", t.bus.walk.size(), word == 0xf548 ? 4 : 3); // PTESTW sets M
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("D0", r.d[0], 2);
        check("PC", r.pc, first + 0x104);
    }
}

// PFLUSH and PTEST in user mode (PRM 6-35, 6-70): vector 8, and the ATC stays as it is
void testPrivilege() {
    static const uint16_t kWords[] = {0xf500, 0xf508, 0xf510, 0xf518, 0xf548, 0xf568};
    for (uint16_t word : kWords) {
        cases++;
        begin("user mode");
        map(0x12345678, 1, 0x55a27009, 0xb, 0xb);
        t.sr = 0;
        t.a[0] = 0x12345678;
        t.step(Tester::make(Tester::kLoad, 4));
        const uint32_t pc = t.pc;
        t.both(pc, 2, word);
        t.load();
        t.clear();
        t.cpu.step();
        m68k::Registers r;
        t.cpu.getRegisters(r);
        check("PC", r.pc, handler(8));
        check("stacked PC", t.bus.ram.get(r.ssp + 2, 4), pc);
        check("table accesses", t.bus.walk.size(), 0);
        for (uint32_t i = 0; i < 8; i++) t.both(kStack - 8 + i, 1, t.bus.ram.get(kStack - 8 + i, 1));
        t.step(Tester::make(Tester::kLoad, 4));
        check("the entry is there", t.bus.walk.empty(), 1);
    }
}

// ---- Random

struct Pool { // logical addresses that are used until the next PFLUSHA
    uint32_t page[6];
};

uint32_t high(Random& g) { return g.next() & ~kMask; } // the bits of a physical address that the memory ignores

// One draw for each statement: the order of the operands of | is up to the compiler
void fillTables(Random& g) {
    const auto table = [&](uint32_t next, uint32_t unused) { // a table descriptor
        uint32_t v = high(g) | next;
        v |= g.next() & unused;
        if (g.chance(50)) v |= kU;
        if (g.chance(6)) v |= kW;
        const uint32_t resident = g.chance(4) ? 0 : 2;
        return v | resident | (uint32_t)g.below(2);
    };
    for (uint32_t root : {kRootU, kRootS}) {
        for (uint32_t i = 0; i < 128; i++) {
            t.both(root + 4 * i, 4, table(kPointers + 0x200 * (uint32_t)g.below(kPointerTables), 0x1f0));
        }
    }
    for (uint32_t i = 0; i < 128 * (uint32_t)kPointerTables; i++) {
        // Bit 7 selects a table of 8 KB pages, and has no function for 4 KB pages
        t.both(kPointers + 4 * i, 4, table(kPages + 0x100 * (uint32_t)g.below(kPageTables), 0xf0));
    }
    const auto page = [&](bool indirect) -> uint32_t {
        uint32_t v = high(g);
        if (indirect && g.chance(15)) return v | (kIndirects + 4 * (uint32_t)g.below(kIndirectCount)) | kIndirect;
        v |= kFrames | (g.next() & 0x1ff60);
        if (g.chance(12)) v |= kS;
        if (g.chance(10)) v |= kW;
        if (g.chance(50)) v |= g.chance(50) ? kU | kM : kU;
        return v | (g.chance(6) ? 0u : g.chance(4) && !indirect ? 2u : 1 + 2 * (uint32_t)g.below(2));
    };
    for (uint32_t i = 0; i < 64 * (uint32_t)kPageTables; i++) t.both(kPages + 4 * i, 4, page(true));
    for (uint32_t i = 0; i < (uint32_t)kIndirectCount; i++) t.both(kIndirects + 4 * i, 4, page(false));
}

// Bit 17 is set, as physical addresses are the same without translation. The highest byte is never 0 (DTT1)
uint32_t randomPage(Random& g) {
    static const uint32_t kIndexes[] = {32, 33, 34, 35, 48, 49, 50, 60};
    const uint32_t root = (uint32_t)g.below(6) * 19 + 5, pointer = (uint32_t)g.below(4) * 37;
    return root << 25 | pointer << 18 | kIndexes[g.below(8)] << 12;
}

uint32_t randomTt(Random& g, bool instruction) {
    uint32_t v = g.next();
    if (g.chance(60)) v &= ~kTtE;
    if (g.chance(60)) v &= ~kW;
    // Not the area of the stack and the vectors, and not all of memory
    v &= 0xff08ffff;
    v |= g.next() & 0x000f0000;
    if (!instruction && !((v >> 24) & 0xf0)) v |= 0x40000000;
    return v;
}

void testRandom(long steps, bool translation) {
    Random g(163);
    begin(translation ? "random" : "random, translation off", translation ? kTcE : 0);
    fillTables(g);
    Pool pool = {};
    unsigned long errors[3] = {0, 0, 0}, searches = 0, busErrors = 0, second = 0, hits = 0, ops[Tester::kOps] = {};
    t.atcHits = 0;
    for (long n = 0; n < steps && failures < 40;) {
        if (n % 40 == 0) {
            for (uint32_t& p : pool.page) p = randomPage(g);
            if (n % 400 == 0) fillTables(g);
            t.sr = 0x2700;
            if (translation) t.flush();
            if (translation) { // a change of the page size needs a flush (UM 3-29)
                t.d[0] = g.next() & 0x3fff0000;
                if (g.chance(90)) t.d[0] |= kTcE;
                if (g.chance(50)) t.d[0] |= kTcP;
                t.step(Tester::make(Tester::kMovecTo, 4, 0x003));
            }
        }
        // Registers
        t.pc = kCode;
        t.isp = kStack;
        t.sr = (uint16_t)(g.next() & 0x071f);
        if (g.chance(50)) t.sr |= 0x2000;
        for (uint32_t& x : t.d) x = g.chance(20) ? 0 : g.next();
        const uint32_t page = t.mmu.tc() & kTcP ? 0x2000 : 0x1000;
        const auto address = [&](int size) {
            const uint32_t base = pool.page[g.below(6)];
            if (g.chance(20)) return (base & ~(page - 1)) + page - 16 + (uint32_t)g.below(16); // near the end
            const int line = g.below(0x1000 / 16 - 2) * 16, align = g.chance(50) ? 1 : size;
            return base + (uint32_t)(line + g.below(16) / align * align);
        };
        const Op op = (Op)g.below(translation ? Tester::kRte : Tester::kPtest);
        const int size = op == Tester::kTas ? 1 : 1 << g.below(3);
        t.a[0] = address(size);
        t.a[1] = address(size);
        const uint32_t set = page == 0x2000 ? 13 : 12;
        // Two different pages in one set could replace each other's entries: then both operands are on the same page
        for (uint32_t last = 0; last < 4; last += 3) {
            if (((t.a[0] + last) >> set & 15) == (t.a[1] >> set & 15)) t.a[1] = t.a[0] ^ 0x100;
        }
        if (op == Tester::kCas) t.a[0] &= ~(uint32_t)(size - 1);
        if (op == Tester::kStorePre) t.a[0] += (uint32_t)size;
        t.sfc = (uint32_t)g.below(8); // MOVES with 0, 3, 4 and 7 is not translated (UM Table 3-2)
        t.dfc = (uint32_t)g.below(8);
        int variant = 0;
        if (op >= Tester::kPtest || op == Tester::kMovesLoad || op == Tester::kMovesStore) t.sr |= 0x2000;
        if (op == Tester::kPtest || op == Tester::kPflush) {
            static const uint32_t kDefined[] = {1, 2, 5, 6};
            t.dfc = kDefined[g.below(4)];
            variant = op == Tester::kPtest ? g.below(2) : g.chance(80) ? g.below(2) : g.below(4);
            if (op == Tester::kPtest && !(t.mmu.tc() & kTcE)) continue; // undefined (UM 3-4)
        }
        if (op == Tester::kMovecTo || op == Tester::kMovecFrom) {
            static const int kControls[] = {0x003, 0x004, 0x005, 0x006, 0x007, 0x805, 0x806, 0x807};
            variant = kControls[g.below(8)];
            if (op == Tester::kMovecTo) {
                switch (variant) {
                case 0x003: t.d[0] = t.mmu.tc() | (g.next() & 0xffff3fff); break; // bits that do not exist
                case 0x004: t.d[0] = randomTt(g, true); break;
                case 0x005: t.d[0] = t.mmu.tt(Mmu::kInstruction, 1); break;
                case 0x006: t.d[0] = randomTt(g, false); break;
                case 0x007: t.d[0] = t.mmu.tt(Mmu::kData, 1); break;
                case 0x806:
                case 0x807:
                    t.d[0] = g.next() & ~(kMask ^ 0x1ff);
                    t.d[0] |= g.chance(50) ? kRootU : kRootS;
                    break;
                }
                if (!translation && t.d[0] & kTtE && (variant == 0x004 || variant == 0x006)) t.d[0] &= ~kTtE;
            }
        }
        if (op == Tester::kCas && g.chance(70)) { // D1 = operand
            Mmu copy = t.mmu;
            const Ram ram = t.memory.ram;
            const Result r = copy.access(t.a[0], t.sr & 0x2000 ? 5 : 1, kReadModifyWrite);
            t.memory.ram = ram;
            t.d[1] = t.memory.ram.get(r.physical, size);
        }
        const int fail = translation && g.chance(4) ? g.below(8) : -1;
        t.step(Tester::make(op, size, variant), fail);
        n++;
        ops[op]++;
        if (fail >= 0 && (int)t.bus.walk.size() > fail) busErrors++;
        if (t.bus.walk.empty()) hits++;
        else searches++;
        if (t.twoPages) second++;
        if (t.error.taken) errors[t.error.ssw & kSswMa ? 2 : t.error.writeBack ? 1 : 0]++;
        for (int k = 0; t.error.taken && k < 4 && failures < 40; k++) {
            if (g.chance(30)) break; // the next instruction meets the ATC as it is
            const bool movem = (t.error.ssw & kSswCm) != 0;
            const uint32_t back = t.error.pc;
            t.handle();
            if (t.error.taken) continue; // MOVEM on the next page
            if (back == kCode && !movem) t.step(Tester::make(op, size, variant));
        }
        for (int which = 1; which < 7; which++) { // a full set: which entry was replaced is not known
            if (which == 3 || which == 4) continue;
            bool replaced = false;
            for (uint32_t k = 0; k < 16; k++) replaced = replaced || t.mmu.replaced(k << set, which);
            if (!replaced) continue;
            t.sr = 0x2700;
            t.isp = kStack;
            t.pc = kCode;
            t.flush();
        }
    }
    if (failures) return;
    if (translation) {
        for (unsigned long e : errors) check("access errors of a kind: at least 300", e >= 300, 1);
        check("bus errors in searches: at least 300", busErrors >= 300, 1);
        check("instructions with a search: at least 5000", searches >= 5000, 1);
        check("translations by an entry of an ATC: at least 5000", t.atcHits >= 5000, 1);
    }
    check("operands on two pages: at least 300", second >= 300, 1);
    printf("  %s: %lu with a search, %lu without, %lu ATC hits, access errors %lu read %lu write %lu "
           "second page, %lu bus errors, %lu on two pages\n",
           test, searches, hits, t.atcHits, errors[0], errors[1], errors[2], busErrors, second);
}

// ---- Programs in pages that come and go

// One Cpu with translation and one without run the same user program. Its 16 pages are at shuffled physical addresses,
// and between two instructions some become invalid or protected. For each access error the test does what a handler
// does: it repairs the page, does write-backs 2 and 3, and returns. At the end registers, memory, the FPU and the
// number of trace exceptions must be the same
struct Programs {
    static const uint32_t kBase = 0x12360000; // logical. The Cpu without translation finds it at kFrames
    static const uint32_t kCounter = 0x3f00;  // of trace exceptions, for both in the untranslated area
    Bus bus;                                  // of the Cpu without translation
    m68k::Cpu cpu;
    m68k::M68040Unit unit;
    m68k::M68040Fpu fpu;
    uint32_t frame[16];
    unsigned long errors[4] = {0, 0, 0, 0}; // instruction, read, write, second page
    int failedPage = -1;                    // of an instruction fetch that has failed, but is not taken yet
    unsigned long thirds = 0;               // with a write-back 3
    unsigned long savedFetches = 0;         // states with a failed fetch

    Programs() : cpu(&bus) {
        bus.cpu = &cpu;
        if (!cpu.set68040(&unit, &fpu) || !cpu.setModel(m68k::Model::M68040)) check("no MC68040", 0, 1);
    }
    static uint32_t descriptor(int page) { return kPages + 4 * (kBase >> 12 & 0x3f) + 4 * (uint32_t)page; }
    uint32_t physical(uint32_t logical) const { return frame[logical >> 12 & 15] | (logical & 0xfff); }
    void put(uint32_t logical, int size, uint32_t v) {
        for (int i = 0; i < size; i++) {
            const uint32_t a = logical + (uint32_t)i;
            const uint8_t b = (uint8_t)(v >> (8 * (size - 1 - i)));
            bus.ram.put(a, 1, b);
            t.bus.ram.put(physical(a), 1, b);
        }
    }
    void word(uint32_t& at, uint32_t v) {
        put(at, 2, v);
        at += 2;
    }

    void instruction(Random& g, uint32_t& at) {
        const uint32_t n = (uint32_t)g.below(6), size = (uint32_t)g.below(3); // D0-D5
        const uint32_t move = size == 0 ? 0x1000 : size == 1 ? 0x3000 : 0x2000, d16 = g.next() & 0x3f;
        switch (g.below(19)) {
        case 0: return word(at, 0x5280 | n); // ADDQ.L #1,Dn
        case 1: // MOVE Dn,(d16,A0)
            word(at, move | 0x0140 | n);
            return word(at, d16);
        case 2: // MOVE (d16,A0),Dn
            word(at, move | n << 9 | 0x28);
            return word(at, d16);
        case 3: return word(at, move | n << 9 | 0x19);  // MOVE (A1)+,Dn
        case 4: return word(at, move | 0x0300 | n);     // MOVE Dn,-(A1)
        case 5: // MOVE (d16,A0),(d16,A2)
            word(at, move | 0x0568);
            word(at, d16);
            return word(at, g.next() & 0x3f);
        case 6: // ADDI.L #,Dn
            word(at, 0x0680 | n);
            word(at, g.next() & 0xffff);
            return word(at, g.next() & 0xffff);
        case 7: // ADD.L Dn,(d16,A0)
            word(at, 0xd1a8 | n << 9);
            return word(at, d16);
        case 8: // MOVEM.L D0-D7,-(A7) and back, with other registers
            word(at, 0x48e7);
            word(at, 0xff00);
            word(at, 0x4cdf);
            return word(at, 0x00ff);
        case 9: // PEA (d16,A0), MOVE.L (A7)+,Dn
            word(at, 0x4868);
            word(at, d16);
            return word(at, 0x201f | n << 9);
        case 10: // BFINS Dn,(d16,A0){o:w}
            word(at, 0xefe8);
            word(at, n << 12 | (g.next() & 0x7df));
            return word(at, d16);
        case 11: // BFEXTU (d16,A0){o:w},Dn
            word(at, 0xe9e8);
            word(at, n << 12 | (g.next() & 0x7df));
            return word(at, d16);
        case 12: // CAS.L D1,D2,(d16,A0)
            word(at, 0x0ee8);
            word(at, 0x0081);
            return word(at, d16);
        case 13: // TAS (d16,A0)
            word(at, 0x4ae8);
            return word(at, d16);
        case 14: // MOVEP.L Dn,(d16,A0)
            word(at, 0x01c8 | n << 9);
            return word(at, d16);
        case 15: // BSR.W to the next instruction, ADDQ.L #4,A7
            word(at, 0x6100);
            word(at, 0x0002);
            return word(at, 0x588f);
        case 16: return word(at, 0x4e41); // TRAP #1
        case 17: // FMOVE.L Dn,FP0, FMOVE.X FP0,(d16,A0)
            word(at, 0xf200 | n);
            word(at, 0x4000);
            word(at, 0xf228);
            word(at, 0x6800);
            return word(at, d16);
        default: // FMOVEM.X FP0-FP1,-(A7), FMOVEM.X (A7)+,FP1-FP2
            word(at, 0xf227);
            word(at, 0xe003);
            word(at, 0xf21f);
            return word(at, 0xd060);
        }
    }

    void set(m68k::Cpu& c, const Ram& ram, bool traced) {
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01234567 * (i + 1);
        r.a[0] = kBase + 0x9000 - 0x20;
        r.a[1] = kBase + 0xb000;
        r.a[2] = kBase + 0xd000 - 0x30;
        r.usp = kBase + 0xf000 + 8;
        r.ssp = kStack;
        r.sr = traced ? 0x8000 : 0;
        r.pc = kCode; // in the untranslated area: a jump to the program
        r.prefetch[0] = (uint16_t)ram.get(r.pc, 2);
        r.prefetch[1] = (uint16_t)ram.get(r.pc + 2, 2);
        c.setRegisters(r);
    }

    // The page at the logical address, as the descriptor says it
    void pageBits(int page, uint32_t bits) { t.both(descriptor(page), 4, frame[page] | bits); }
    bool executable(int page) const { return (t.bus.ram.get(descriptor(page), 4) & (1 | kS)) == 1; }

    // After each step: a fetch that has failed in it was on a page that is not for user code
    void lookAtFetch(const m68k::CpuState& s) {
        const int page = s.failedFetch && s.failedFetchAtc ? (int)(s.failedFetch >> 12 & 15) : -1;
        if (page >= 0 && page != failedPage) check("the page of a failed fetch", executable(page), 0);
        failedPage = page;
    }

    void handle() {
        const Ram& ram = t.bus.ram;
        m68k::Registers r;
        t.cpu.getRegisters(r);
        const uint32_t sp = r.ssp, address = ram.get(sp + 0x14, 4), ssw = sswAt(ram, sp);
        const int field = (int)(ssw >> 5 & 3), size = field ? field : 4;
        check("ATC in the SSW", ssw & kSswAtc, kSswAtc);
        check("the fault is in a page of the program", (address & 0xffff0000) == kBase, 1);
        check("write-back 1 is not valid", ram.get(sp + 0x12, 2), 0);
        const uint32_t failed = ssw & kSswMa ? address + (uint32_t)size - 1 : address;
        errors[(ssw & 7) == 2 ? 0 : ssw & kSswMa ? 3 : ssw & kSswRw ? 1 : 2]++;
        const int page = (int)(failed >> 12 & 15);
        const uint32_t before = ram.get(descriptor(page), 4);
        // A protected page is an error only for writes, and reads of TAS and CAS. An instruction fetch may have failed
        // some instructions ago (UM 8-6)
        const bool reads = (ssw & (kSswRw | kSswLk)) == kSswRw;
        const bool good = (before & 1) != 0 && !(before & (reads ? kS : kW | kS));
        if ((ssw & 7) != 2) check("the page is invalid or protected", good, 0);
        else if (page != failedPage) check("the page of the failed fetch", executable(page), 0);
        failedPage = -1;
        pageBits(page, 1);
        // A failed write is in write-back 2 (UM 8-29, 5). A second one, the bytes just behind it, only comes together
        // with that (choice of #165: the core does no write of an earlier instruction later, as in UM 8-29, 1)
        const bool writes = !(ssw & kSswRw);
        check("write-back 2", ram.get(sp + 0x10, 2), writes ? 0x80u | (ssw & 0x7fu) : 0);
        if (writes) check("address of write-back 2", ram.get(sp + 0x20, 4), address);
        if (ram.get(sp + 0xe, 2)) {
            check("write-back 3 after another one", writes, 1);
            check("function code of write-back 3", ram.get(sp + 0xe, 2) & 0x9f, 0x81);
            check("write-back 3 has the bytes behind it", ram.get(sp + 0x18, 4), address + (uint32_t)size);
            check("write-back 3 is not a line", (ram.get(sp + 0xe, 2) >> 5 & 3) != 3, 1);
        }
        t.set(t.registers());
        // Write-back 2, then 3 (UM 8-29). Not through the MMU: their pages may be invalid
        for (int k = 0; k < 2; k++) {
            const uint32_t status = ram.get(sp + (k ? 0xe : 0x10), 2), at = ram.get(sp + (k ? 0x18 : 0x20), 4);
            if (!(status & 0x80)) continue;
            thirds += k;
            const int f = (int)(status >> 5 & 3), n = f ? f : 4;
            const uint32_t data = ram.get(sp + (k ? 0x1c : 0x24), 4);
            for (int i = 0; i < n; i++) t.bus.ram.put(physical(at + (uint32_t)i), 1, data >> (8 * (n - 1 - i)));
        }
    }

    void run(Random& g) {
        begin("programs");
        const bool traced = g.chance(30), fast = g.chance(50);
        for (uint32_t i = 0; i < 16; i++) frame[i] = kFrames | i << 12 | (fast ? 0 : g.next() & ~kMask);
        for (int i = 15; i > 0; i--) std::swap(frame[i], frame[g.below(i + 1)]);
        t.both(rootOf(kBase, 1), 4, kPointers | 3);
        t.both(pointerOf(kBase), 4, kPages | 3);
        for (int i = 0; i < 16; i++) pageBits(i, 1);
        failedPage = -1;
        t.bus.ram.put(handler(2), 2, 0x4e73);
        t.both(handler(33), 2, 0x4e73);
        t.both(handler(9), 4, 0x52b80000 | kCounter); // ADDQ.L #1,(kCounter).W
        t.both(handler(9) + 4, 2, 0x4e73);
        t.both(kCounter, 4, 0);
        t.both(kCode, 2, 0x4ef9);
        memcpy(bus.ram.b, t.bus.ram.b, kSize);
        for (uint32_t i = 0; i < 0x10000; i += 4) put(kBase + i, 4, g.next());
        // Code around the borders of eight pages
        uint32_t at = kBase + 0x1000 - 2 * (uint32_t)g.below(20);
        t.bus.ram.put(kCode + 2, 4, at);
        bus.ram.put(kCode + 2, 4, at);
        for (uint32_t block = 1; block < 8; block++) {
            while (at < kBase + block * 0x1000 + 0x20) instruction(g, at);
            const uint32_t next = kBase + (block + 1) * 0x1000 - 2 * (uint32_t)g.below(20) - 8;
            word(at, 0x6000); // BRA.W
            word(at, next - at);
            at = next;
        }
        word(at, 0x4e42); // TRAP #2: the end

        m68k::Mmu040Registers r = t.registers();
        r.itt1 = 0x0000a000; // the handlers. User mode at kCode as well, for the jump
        r.itt0 = 0x00008000;
        t.set(r);
        if (!cpu.setModel(m68k::Model::M68000) || !cpu.setModel(m68k::Model::M68040)) check("setModel()", 0, 1);
        cpu.reset();
        set(cpu, bus.ram, traced);
        set(t.cpu, t.bus.ram, traced);
        m68k::Registers x, y;
        const auto finish = [&](m68k::Cpu& c, m68k::Registers& now, bool translated) {
            for (int steps = 0; steps < 20000; steps++) {
                if (translated && g.chance(25)) {
                    static const uint32_t kBits[] = {0, 0, 1 | kW, 1 | kS, 1};
                    const int page = g.below(16);
                    pageBits(page, kBits[g.below(5)]);
                    t.set(t.registers());
                }
                c.step();
                m68k::CpuState s;
                c.saveState(s);
                m68k::Registers there;
                c.getRegisters(there);
                if (translated && there.pc != handler(2)) lookAtFetch(s);
                if (translated && g.chance(20)) { // the state has a fetch that failed and is not taken yet
                    if (s.failedFetch && s.failedFetchAtc) savedFetches++;
                    m68k::Registers other; // which drops the fetch, so that loadState() has to bring it back
                    c.getRegisters(other);
                    other.pc = kCode;
                    c.setRegisters(other);
                    check("loadState()", c.loadState(s), 1);
                }
                c.getRegisters(now);
                if (now.pc == handler(34)) return;
                if (now.pc == handler(2)) {
                    if (!translated) break;
                    handle();
                    if (failures) return;
                }
            }
            check(translated ? "end of the program" : "end of the program without translation", 0, 1);
        };
        // Half of the programs have their pages and the tables in fast pages: the physical address selects them
        for (int page = 1; page < 3 && fast; page++) {
            uint8_t* const p = t.bus.ram.b + 0x10000 * page;
            t.cpu.setFastPage(false, page, p, p);
            t.cpu.setFastPage(true, page, p, p);
        }
        finish(cpu, x, false);
        finish(t.cpu, y, true);
        t.cpu.clearFastPages();
        // TAS and CAS always call the Bus (yac68k/m68k.h)
        unsigned long calls = (unsigned long)t.bus.walk.size() + t.bus.unlocked;
        for (uint32_t a : t.bus.fetches) calls += (a & kMask) >= kFrames;
        if (fast) check("calls of the Bus for fast pages", calls, 0);
        cases++;
        if (failures) return;
        for (int i = 0; i < 8; i++) check("Dn", y.d[i], x.d[i]);
        for (int i = 0; i < 7; i++) check("An", y.a[i], x.a[i]);
        check("USP", y.usp, x.usp);
        check("SSP", y.ssp, x.ssp);
        check("stacked SR", t.bus.ram.get(y.ssp, 2), bus.ram.get(x.ssp, 2));
        check("stacked PC", t.bus.ram.get(y.ssp + 2, 4), bus.ram.get(x.ssp + 2, 4));
        check("trace exceptions", t.bus.ram.get(kCounter, 4), bus.ram.get(kCounter, 4));
        for (uint32_t i = 0; i < 0x10000; i += 4) {
            if (!check("memory", t.bus.ram.get(physical(kBase + i), 4), bus.ram.get(kBase + i, 4))) {
                check("  at the logical address", kBase + i, 0);
                break;
            }
        }
        m68k::M68040FpuRegisters f, e;
        t.fpu.getRegisters(f);
        fpu.getRegisters(e);
        for (int i = 0; i < 8; i++) {
            check("FPn", f.fp[i].mant, e.fp[i].mant);
            check("FPn, sign and exponent", f.fp[i].signExp, e.fp[i].signExp);
        }
        check("FPSR", f.fpsr, e.fpsr);
        check("FPIAR", f.fpiar, e.fpiar);
    }
};

void testPrograms() {
    static Programs p;
    Random g(1630);
    for (int i = 0; i < 1500 && !failures; i++) {
        p.run(g);
        if (failures) printf("    program %d\n", i);
    }
    if (failures) return;
    for (unsigned long e : p.errors) check("programs: access errors of a kind: at least 300", e >= 300, 1);
    check("programs: write-back 3: at least 30", p.thirds >= 30, 1);
    check("programs: states with a failed fetch: at least 100", p.savedFetches >= 100, 1);
    printf("  programs: access errors %lu instruction, %lu read, %lu write, %lu second page; %lu with write-back 3\n",
           p.errors[0], p.errors[1], p.errors[2], p.errors[3], p.thirds);
}

} // namespace

int main(int argc, char** argv) {
    const bool off = argc > 1 && !strcmp(argv[1], "--off"); // only what a core without translation can do
    if (!off) {
        testTime(); // before the first table search
        testLiteral();
        testReplacement();
        testKeptEntries(0);
        testKeptEntries(kTcP);
        testFetch();
        testMovecFetch();
        testMovecRefetch();
        testLastWord();
        testPcRelative();
        testStack();
        testPrivilege();
        testPtest();
        testPflush();
        testAfterFlush();
        testLongOperands();
        testBusError();
        testReadBusError();
    }
    if (!failures) testRandom(20000, false);
    if (!failures && !off) testRandom(300000, true);
    if (!failures && !off) testPrograms();
    printf("%s: %lu cases, %d failures\n", failures ? "FAIL" : "PASS", cases, failures);
    return failures != 0;
}
