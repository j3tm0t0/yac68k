// Tests of the MC68060 with the state of another model: a fetch that failed on a 68040 and is used on the 68060,
// through setModel() and loadState(); the fields of CpuState that the 68060 does not have; the frame $4 of a
// write and of a locked access that fail. Needs the 68040 in the build as well.
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68060.h"
#include "yac68k/m68060_fpu.h"
#include "yac68k/m68k.h"

using namespace m68k;

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

const uint32_t kCode = 0x1000, kFault = 0x1008, kSsp = 0x8000, kHandler = 0x3000;

// Memory with a bus error on every access from kFault on, while faulting is set
struct FaultBus : Bus {
    uint8_t mem[0x10000];
    Cpu* cpu = nullptr;
    bool faulting = true;
    int locks = 0, unlocks = 0;
    void busLock(bool locked) override { (locked ? locks : unlocks)++; }
    void check(uint32_t a, int fc) {
        if (faulting && cpu && (a & 0xffff) >= kFault && (a & 0xffff) < kFault + 0x100) cpu->busError(a, false, fc);
    }
    uint8_t read8(uint32_t a, int fc) override {
        check(a, fc);
        return mem[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int fc) override {
        check(a, fc);
        return (uint16_t)(mem[a & 0xffff] << 8 | mem[(a + 1) & 0xffff]);
    }
    uint32_t read32(uint32_t a, int fc) override {
        check(a, fc);
        check(a + 2, fc);
        return (uint32_t)read16(a, fc) << 16 | read16(a + 2, fc);
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        if (faulting && cpu && (a & 0xffff) >= kFault && (a & 0xffff) < kFault + 0x100) cpu->busError(a, true, fc);
        mem[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        if (faulting && cpu && (a & 0xffff) >= kFault && (a & 0xffff) < kFault + 0x100) cpu->busError(a, true, fc);
        mem[a & 0xffff] = (uint8_t)(v >> 8);
        mem[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void put16(uint32_t a, uint16_t v) {
        mem[a & 0xffff] = (uint8_t)(v >> 8);
        mem[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void put32(uint32_t a, uint32_t v) {
        put16(a, (uint16_t)(v >> 16));
        put16(a + 2, (uint16_t)v);
    }
    uint32_t get32(uint32_t a) const {
        return (uint32_t)mem[a] << 24 | (uint32_t)mem[a + 1] << 16 | (uint32_t)mem[a + 2] << 8 | mem[a + 3];
    }
    void setup() {
        memset(mem, 0, sizeof mem);
        put32(0, kSsp);
        put32(4, kCode);
        for (int v = 2; v < 64; v++) put32(4 * (uint32_t)v, kHandler);
        for (uint32_t a = kCode; a < kFault; a += 2) put16(a, 0x4e71); // NOPs up to the faulting words
        for (uint32_t a = kHandler; a < kHandler + 16; a += 2) put16(a, 0x4e71);
    }
};

FaultBus bus;
Cpu cpu(&bus);
M68040Unit unit40;
M68040Fpu fpu40;
M68060Unit unit60;
M68060Fpu fpu60;

// A 68040 that has run NOPs up to the faulting words: a fetch failed and waits (CpuState::failedFetch), the PC is that
// of the last NOP before kFault
bool pendingFetch040(bool ext = false) {
    bus.setup();
    if (ext) bus.put16(kFault - 2, 0x303c); // MOVE.W #<data>,D0, its extension word at kFault
    if (!cpu.set68040(&unit40, &fpu40) || !cpu.setModel(Model::M68040)) return false;
    cpu.reset();
    for (int i = 0; i < 8 && cpu.pc() < kFault - 2; i++) cpu.step();
    static CpuState s;
    cpu.saveState(s);
    return s.failedFetch != 0 && cpu.pc() == kFault - 2;
}

// The 68060 runs the last good word. The one that failed is an access error when it is to run, with its PC (UM60 5-12)
void checkFrame(const char* name) {
    printf("%s\n", name);
    cpu.step();
    CHECK_EQ(cpu.pc(), kFault);
    cpu.step();
    CHECK_EQ(cpu.pc(), kHandler);
    Registers r;
    cpu.getRegisters(r);
    CHECK_EQ(r.ssp, kSsp - 16);
    CHECK_EQ(bus.get32(kSsp - 16) & 0xffff, kFault >> 16);
    CHECK_EQ(bus.get32(kSsp - 14), kFault);
    CHECK_EQ(bus.get32(kSsp - 8), kFault);
    CHECK_EQ(bus.get32(kSsp - 4), 0x01468020); // IO, RE; long word, FC 6
    CHECK_EQ(bus.get32(kSsp - 12) & 0xffff, 0x4008); // frame $4, vector 2
}

void testRetry() {
    bus.cpu = &cpu;
    if (!cpu.set68060(&unit60, &fpu60)) failures++;
    if (!pendingFetch040()) {
        printf("  no pending fetch on the 68040\n");
        failures++;
        return;
    }
    CHECK_EQ(cpu.setModel(Model::M68060), 1);
    checkFrame("setModel(68060) with a failed fetch of the 68040");

    if (!pendingFetch040()) {
        failures++;
        return;
    }
    static CpuState s;
    cpu.saveState(s);
    CHECK_EQ(cpu.setModel(Model::M68060), 1);
    cpu.reset(); // frameInstr_ of another instruction
    s.model = Model::M68060;
    CHECK_EQ(cpu.loadState(s), 1);
    checkFrame("loadState() of a 68040's state with a failed fetch, as a 68060");
}

// The same with memory that answers again after the change of model: the fetch is still the one that failed (an access
// error when its word is used), and RTE of its frame fetches the word: as an opcode, and as an extension word
void testRecovered() {
    for (int i = 0; i < 4; i++) {
        const bool load = i & 1, ext = i >= 2;
        printf("%s, memory answers again, the word is %s\n", load ? "loadState()" : "setModel(68060)",
               ext ? "an extension word" : "an opcode");
        bus.faulting = true;
        if (!pendingFetch040(ext)) {
            printf("  no pending fetch on the 68040\n");
            failures++;
            continue;
        }
        static CpuState s;
        cpu.saveState(s);
        CHECK_EQ(cpu.setModel(Model::M68060), 1);
        if (load) {
            cpu.reset();
            s.model = Model::M68060;
            CHECK_EQ(cpu.loadState(s), 1);
        }
        bus.faulting = false;
        bus.put16(kFault, ext ? 0x1234 : 0x7005); // MOVEQ #5,D0
        bus.put16(kHandler, 0x4e73);              // RTE
        if (!ext) cpu.step();                     // the NOP before it
        cpu.step();
        CHECK_EQ(cpu.pc(), kHandler);
        Registers r;
        cpu.getRegisters(r);
        CHECK_EQ(bus.get32(r.ssp + 2), ext ? kFault - 2 : kFault);
        CHECK_EQ(bus.get32(r.ssp + 8), ext ? kFault - 2 : kFault); // the first word of the instruction (UM60 8-22)
        cpu.step(); // RTE
        cpu.step();
        cpu.getRegisters(r);
        CHECK_EQ(cpu.pc(), kFault + 2);
        CHECK_EQ(r.d[0], ext ? 0x1234 : 5);
        CHECK_EQ(r.ssp, kSsp);
    }
    bus.faulting = true;
}

// CpuState::cacheDisabled: a state that was saved while CDIS is on can be loaded, on the 68040 and on the 68060. The
// 68000 has no CDIS: refused, and nothing changes
void testCacheDisabled() {
    printf("cacheDisabled\n");
    bus.cpu = nullptr;
    static CpuState s, before, after;
    for (Model model : {Model::M68040, Model::M68060}) {
        bus.setup();
        CHECK_EQ(cpu.setModel(model), 1);
        cpu.reset();
        CHECK_EQ(cpu.setCacheDisabled(true), 1);
        cpu.saveState(s);
        CHECK_EQ(s.cacheDisabled, 1);
        CHECK_EQ(cpu.setCacheDisabled(false), 1);
        CHECK_EQ(cpu.loadState(s), 1);
        cpu.saveState(after);
        CHECK_EQ(after.cacheDisabled, 1);
        CHECK_EQ(cpu.setCacheDisabled(false), 1);
    }
    CHECK_EQ(cpu.setModel(Model::M68000), 1);
    cpu.reset();
    CHECK_EQ(cpu.setCacheDisabled(true), 0);
    cpu.saveState(before);
    s = before;
    s.cacheDisabled = true;
    s.d[0] = 0x12345678;
    CHECK_EQ(cpu.loadState(s), 0);
    cpu.saveState(after);
    CHECK_EQ(memcmp(&before, &after, sizeof before), 0);
}

// A state of the 68060 with a coprocessor instruction that waits, T0 or a second stack: refused
void testOtherFields() {
    printf("fields of other models\n");
    bus.cpu = nullptr;
    bus.setup();
    CHECK_EQ(cpu.setModel(Model::M68060), 1);
    cpu.reset();
    static CpuState good, s;
    cpu.saveState(good);
    s = good;
    s.copState = 1; // a cpGEN that waits for its next primitive: right in all but the model
    s.copOp = s.ird = 0xf200;
    CHECK_EQ(cpu.loadState(s), 0);
    if (Cpu::modelAvailable(Model::M68020)) {
        s.model = Model::M68020;
        s.interruptHeld = false; // the 68060's, after reset
        CHECK_EQ(cpu.loadState(s), 1);
    }
    // Stopped, with the first word of the 68060's LPSTOP as IRD: on another model that is no LPSTOP, so 4 bytes back
    s = good;
    s.model = Model::M68000;
    s.interruptHeld = false;
    s.vbr = s.sfc = s.dfc = s.cacr = s.holdAddr = s.holdData = 0;
    s.holdValid = false;
    s.overlap = 0;
    s.stopped = true;
    s.ird = 0xf800;
    s.pc = 0x2006;
    CHECK_EQ(cpu.loadState(s), 1);
    CHECK_EQ(cpu.pc(), 0x2002);
    s.model = Model::M68060;
    CHECK_EQ(cpu.loadState(s), 1);
    CHECK_EQ(cpu.pc(), 0x2000);
    s = good;
    s.t0flag = true;
    CHECK_EQ(cpu.loadState(s), 0);
    s = good;
    s.otherSsp = 0x100;
    CHECK_EQ(cpu.loadState(s), 0);
    CHECK_EQ(cpu.loadState(good), 1);
}

// Frame $4 of a failed write, and of a failed TAS, whose lock ends before the frame (UM60 8-21 to 8-24)
void testFrames() {
    static const struct {
        const char* name;
        uint16_t op;
        uint32_t fslw;
    } kCases[] = {
        {"MOVE.W D0,(A0) at a faulting address", 0x3080, 1u << 23 | 1u << 21 | 5u << 16 | 0x10}, // RW 01, size word
        {"TAS (A0) at a faulting address", 0x4ad0, 1u << 25 | 3u << 23 | 5u << 16 | 0x20}, // LK, RW 11
    };
    bus.cpu = &cpu;
    for (const auto& k : kCases) {
        printf("%s\n", k.name);
        bus.setup();
        CHECK_EQ(cpu.setModel(Model::M68060), 1);
        cpu.reset();
        bus.put16(kCode, k.op);
        Registers r;
        cpu.getRegisters(r);
        r.a[0] = kFault + 0x10;
        r.prefetch[0] = k.op;
        r.prefetch[1] = 0x4e71;
        cpu.setRegisters(r);
        bus.locks = bus.unlocks = 0;
        cpu.step();
        CHECK_EQ(cpu.pc(), kHandler);
        CHECK_EQ(bus.get32(kSsp - 14), kCode);
        CHECK_EQ(bus.get32(kSsp - 8), kFault + 0x10);
        CHECK_EQ(bus.get32(kSsp - 4), k.fslw);
        CHECK_EQ(bus.locks, k.op == 0x4ad0 ? 1 : 0);
        CHECK_EQ(bus.unlocks, bus.locks);
    }
}

// Frame $4 of a fetch that fails in user mode: IO, RE and function code 2 (UM60 8-22 to 8-24)
void testUserFetch() {
    printf("a failed fetch in user mode\n");
    bus.cpu = &cpu;
    bus.setup();
    CHECK_EQ(cpu.setModel(Model::M68060), 1);
    cpu.reset();
    bus.put16(kCode, 0x4ed0); // JMP (A0)
    Registers r;
    cpu.getRegisters(r);
    r.sr = 0;
    r.a[0] = kFault;
    r.prefetch[0] = 0x4ed0;
    r.prefetch[1] = 0x4e71;
    cpu.setRegisters(r);
    for (int i = 0; i < 2 && cpu.pc() != kHandler; i++) cpu.step();
    CHECK_EQ(cpu.pc(), kHandler);
    CHECK_EQ(bus.get32(kSsp - 16) >> 16, 0); // the user's SR
    CHECK_EQ(bus.get32(kSsp - 8), kFault);
    CHECK_EQ(bus.get32(kSsp - 4) & ~(3u << 21), 2u << 23 | 2u << 16 | 0x8020);
}

} // namespace

int main() {
    testRetry();
    testRecovered();
    testCacheDisabled();
    testOtherFields();
    testFrames();
    testUserFetch();
    if (failures) {
        printf("FAILED (%d failures)\n", failures);
        return 1;
    }
    printf("PASSED\n");
    return 0;
}
