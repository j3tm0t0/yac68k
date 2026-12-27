// endRun(), and when interrupts are sampled: changes of the interrupt request level and of the mask made in Bus
// callbacks, by instructions and by exception processing, and through loadState().
//
// Expected values: the API descriptions in include/yac68k/m68k.h (endRun(), setIPL(), step(), run()) and chapter 6 of
// the MC68000 User's Manual (an interrupt is taken between instructions when its level is above the mask, level 7 on
// a rising edge; an autovectored interrupt takes 48 cycles here, README "Differences from the manual").
#include <stdio.h>
#include <string.h>

#include <functional>
#include <initializer_list>

#include "yac68k/m68k.h"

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

const uint32_t CODE = 0x1000;  // the program
const uint32_t HOOK = 0x3000;  // accesses to 0x3000 / 0x3001 call the hooks
const uint32_t SSP = 0x8000;

// Address of the handler of vector v (each handler is NOPs, or what a test puts there)
uint32_t handler(int v) { return 0x4000 + (uint32_t)v * 0x10; }
// Autovectored interrupt of level l: vector 24 + l
uint32_t autovector(int l) { return handler(24 + l); }

// 64 KB mirrored through the 24-bit space. The hooks run inside the bus access, as a device's code would
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    std::function<void()> onHook;  // a read or write of 0x3000 / 0x3001, a TAS of 0x3001
    std::function<void()> onIack;  // interruptAck()
    std::function<void()> onReset; // resetDevices() (RESET instruction)
    int resets = 0;

    Mem() {
        for (uint32_t a = 0; a < sizeof m; a += 2) w16(a, 0x4e71); // NOP everywhere
        w32(0, SSP);
        w32(4, CODE);
        for (int v = 2; v < 256; v++) w32((uint32_t)v * 4, handler(v));
    }
    void hook(uint32_t a) {
        if ((a & 0xfffffe) == HOOK && onHook) onHook();
    }
    uint8_t read8(uint32_t a, int) override {
        hook(a);
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int) override {
        hook(a);
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int) override {
        hook(a);
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int) override {
        hook(a);
        w16(a, v);
    }
    int interruptAck(int level) override {
        if (onIack) onIack();
        return Bus::interruptAck(level);
    }
    void resetDevices() override {
        resets++;
        if (onReset) onReset();
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    // Words from address a on
    void code(uint32_t a, std::initializer_list<uint16_t> words) {
        for (uint16_t w : words) {
            w16(a, w);
            a += 2;
        }
    }
};

m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}
uint32_t pc(const m68k::Cpu& cpu) { return regs(cpu).pc; }
int mask(const m68k::Cpu& cpu) { return (regs(cpu).sr >> 8) & 7; }

// Starts at CODE with SR = sr (supervisor)
void start(m68k::Cpu& cpu, const Mem& mem, uint16_t sr) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = 0x5a;
    r.usp = 0x7000;
    r.ssp = SSP;
    r.sr = sr;
    r.pc = CODE;
    r.prefetch[0] = mem.r16(CODE);
    r.prefetch[1] = mem.r16(CODE + 2);
    cpu.setRegisters(r);
    cpu.setIPL(0);
}

// ---------------------------------------------------------------- endRun()

// The program: 3 NOPs, the instruction `insn` (which makes the hooked access), then NOPs. endRun() is called in the
// hook. run() must return after `insn` with the cycles of the NOPs and of `insn`, and the next run() must go on from
// there: compared with a second Cpu that runs the same program with step() and no endRun()
void checkEndRunIn(const char* what, std::initializer_list<uint16_t> insn, uint16_t sr, int insnCycles) {
    static Mem mem, ref;
    static m68k::Cpu cpu(&mem), refCpu(&ref);
    mem = Mem();
    ref = Mem();
    for (Mem* m : {&mem, &ref}) m->code(CODE + 6, insn);
    start(cpu, mem, sr);
    start(refCpu, ref, sr);
    int hooks = 0;
    mem.onHook = [&] {
        hooks++;
        cpu.endRun();
    };
    int64_t used = cpu.run(100000);
    // The reference: the 3 NOPs and the instruction, step by step
    int64_t want = 0;
    for (int i = 0; i < 4; i++) want += refCpu.step();
    if (want != 3 * 4 + insnCycles) printf("  %s:\n", what);
    CHECK_EQ(want, 3 * 4 + insnCycles);
    CHECK_EQ(hooks > 0, true);
    CHECK_EQ(used, want);
    CHECK_EQ(pc(cpu), pc(refCpu));
    // The next run() is not ended (the request ended with the last run()) and executes the same instructions
    mem.onHook = nullptr;
    int64_t more = cpu.run(40);
    int64_t refMore = 0;
    while (refMore < 40) refMore += refCpu.step();
    CHECK_EQ(more, refMore);
    CHECK_EQ(pc(cpu), pc(refCpu));
    CHECK_EQ(cpu.cycles(), refCpu.cycles());
}

void testEndRunFromAccesses() {
    checkEndRunIn("read16", {0x3238, HOOK}, 0x2700, 12);         // MOVE.W $3000.W,D1
    checkEndRunIn("write16", {0x31c0, HOOK}, 0x2700, 12);        // MOVE.W D0,$3000.W
    checkEndRunIn("read8", {0x1238, HOOK + 1}, 0x2700, 12);      // MOVE.B $3001.W,D1
    checkEndRunIn("write8", {0x11c0, HOOK + 1}, 0x2700, 12);     // MOVE.B D0,$3001.W
    checkEndRunIn("tas", {0x4af8, HOOK + 1}, 0x2700, 18);        // TAS $3001.W (tasRead / tasWrite)
    checkEndRunIn("read, user", {0x3238, HOOK}, 0x0000, 12);     // the same in user mode
}

// endRun() when the cycle counter is about to wrap (run() then compares the elapsed cycles instead of an end value)
void testEndRunNearWrap() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE + 6, {0x3238, HOOK}); // 3 NOPs, MOVE.W $3000.W,D1
    start(cpu, mem, 0x2700);
    mem.onHook = [&] { cpu.endRun(); };
    cpu.setCycles(~(uint64_t)0 - 20);
    CHECK_EQ(cpu.run(100000), 3 * 4 + 12);
    CHECK_EQ(cpu.cycles(), (uint64_t)3); // wrapped: 2^64 - 21 + 24
    CHECK_EQ(pc(cpu), CODE + 10); // the instruction after the MOVE
}

// endRun() in the instruction that a trace exception follows: run() returns after the trace exception
void testEndRunWithTrace() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x3238, HOOK});
    start(cpu, mem, 0xa700); // T = 1
    mem.onHook = [&] { cpu.endRun(); };
    int64_t used = cpu.run(100000);
    CHECK_EQ(used, 12 + 34);
    CHECK_EQ(pc(cpu), handler(9));
}

// endRun() in interruptAck(): run() returns after the interrupt's exception processing, before the handler
void testEndRunFromInterruptAck() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    start(cpu, mem, 0x2000);
    mem.onIack = [&] { cpu.endRun(); };
    cpu.setIPL(3);
    int64_t used = cpu.run(100000);
    CHECK_EQ(used, 48);
    CHECK_EQ(pc(cpu), autovector(3));
    CHECK_EQ(mask(cpu), 3);
    cpu.setIPL(0);
    mem.onIack = nullptr;
    CHECK_EQ(cpu.run(8), 8); // the handler's NOPs
    CHECK_EQ(pc(cpu), autovector(3) + 4);
}

// endRun() in resetDevices() (RESET instruction): run() returns after RESET
void testEndRunFromResetDevices() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x4e70});
    start(cpu, mem, 0x2700);
    mem.onReset = [&] { cpu.endRun(); };
    int64_t used = cpu.run(100000);
    CHECK_EQ(mem.resets, 1);
    CHECK_EQ(used, 132);
    CHECK_EQ(pc(cpu), CODE + 2);
}

// endRun() and then busError() in the same callback: run() returns after the bus error's exception processing
void testEndRunThenBusError() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x3238, HOOK}); // MOVE.W $3000.W,D1
    start(cpu, mem, 0x2700);
    mem.onHook = [&] {
        cpu.endRun();
        cpu.busError(HOOK, false, m68k::FC_SUPER_DATA);
    };
    uint64_t atStart = cpu.cycles();
    int64_t used = cpu.run(100000);
    CHECK_EQ((uint64_t)used, cpu.cycles() - atStart);
    CHECK_EQ(pc(cpu), handler(2));
    CHECK_EQ(cpu.halted(), false);
    // The run ended right after the exception processing: the next step() executes the handler's first NOP
    mem.onHook = nullptr;
    uint64_t before = cpu.cycles();
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(pc(cpu), handler(2) + 2);
    CHECK_EQ(cpu.cycles(), before + 4);
}

// Outside run(), endRun() does nothing: before run(), between runs, and from a callback in step() or reset()
void testEndRunOutsideRun() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x3238, HOOK});
    mem.onHook = [&] { cpu.endRun(); };
    start(cpu, mem, 0x2700);
    cpu.endRun();
    CHECK_EQ(cpu.step(), 12); // the hook calls endRun() inside step()
    CHECK_EQ(cpu.run(40), 40); // ten NOPs: not ended
    // In reset(): the vectors are read through the Bus
    mem.w32(4, HOOK); // the initial PC is 0x3000 (NOPs): the prefetch reads it, and the hook runs
    cpu.reset();
    mem.onHook = nullptr;
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(cpu.run(40), 40);
}

// ---------------------------------------------------------------- interrupt sampling

// The level is raised in a callback in the middle of an instruction: the interrupt is taken right after it
void testIplRaisedInCallback() {
    for (int useRun = 0; useRun < 2; useRun++) {
        static Mem mem;
        static m68k::Cpu cpu(&mem);
        mem = Mem();
        mem.code(CODE, {0x3238, HOOK}); // MOVE.W $3000.W,D1
        start(cpu, mem, 0x2000);
        mem.onHook = [&] { cpu.setIPL(4); };
        if (useRun) {
            mem.onIack = [&] { cpu.endRun(); };
            CHECK_EQ(cpu.run(100000), 12 + 48);
        } else {
            CHECK_EQ(cpu.step(), 12);
            CHECK_EQ(cpu.step(), 48);
        }
        CHECK_EQ(pc(cpu), autovector(4));
        CHECK_EQ(mask(cpu), 4);
    }
}

// The level is raised and lowered within one instruction: nothing is taken
void testIplPulseWithinInstruction() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x3238, HOOK});
    start(cpu, mem, 0x2000);
    mem.onHook = [&] {
        cpu.setIPL(4);
        cpu.setIPL(0);
    };
    CHECK_EQ(cpu.step(), 12);
    CHECK_EQ(cpu.step(), 4); // NOP
    CHECK_EQ(pc(cpu), CODE + 6);
}

// Level 7 is taken on the rising edge only, also when the mask is 7
void testLevel7Edges() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    start(cpu, mem, 0x2700);
    cpu.setIPL(7);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(7));
    CHECK_EQ(cpu.step(), 4); // still 7: no second interrupt
    CHECK_EQ(cpu.step(), 4);
    cpu.setIPL(0);
    CHECK_EQ(cpu.step(), 4);
    cpu.setIPL(7); // a new edge
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(7));
}

// An edge to level 7 raised in a callback, with the mask at 7
void testLevel7EdgeInCallback() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x3238, HOOK}); // MOVE.W $3000.W,D1
    start(cpu, mem, 0x2700);
    mem.onHook = [&] { cpu.setIPL(7); };
    CHECK_EQ(cpu.step(), 12);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(7));
}

// A level that the mask held back is taken right after the instruction that lowers the mask
void testMaskLoweredByInstructions() {
    struct Case {
        uint16_t op, imm;
        int cycles;
    } cases[] = {{0x46fc, 0x2000, 16},  // MOVE #$2000,SR (12 + 4 for the immediate)
                 {0x027c, 0xf8ff, 20},  // ANDI #$F8FF,SR
                 {0x0a7c, 0x0700, 20}}; // EORI #$0700,SR
    for (const Case& c : cases) {
        static Mem mem;
        static m68k::Cpu cpu(&mem);
        mem = Mem();
        mem.code(CODE, {c.op, c.imm});
        start(cpu, mem, 0x2700);
        cpu.setIPL(3);
        CHECK_EQ(cpu.step(), c.cycles);
        CHECK_EQ(mask(cpu), 0);
        CHECK_EQ(cpu.step(), 48);
        CHECK_EQ(pc(cpu), autovector(3));
    }
}

// ORI to SR raises the mask: a level raised afterwards (in a callback) is held back
void testMaskRaisedByOri() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x007c, 0x0700, 0x3238, HOOK}); // ORI #$0700,SR; MOVE.W $3000.W,D1
    start(cpu, mem, 0x2000);
    mem.onHook = [&] { cpu.setIPL(3); };
    CHECK_EQ(cpu.step(), 20);
    CHECK_EQ(mask(cpu), 7);
    CHECK_EQ(cpu.step(), 12);
    CHECK_EQ(cpu.step(), 4); // NOP, no interrupt
    CHECK_EQ(pc(cpu), CODE + 10);
}

// RTE restores a lower mask with the level still requested: the interrupt is taken again right after RTE
void testRteLowersMask() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(autovector(3), {0x4e73}); // RTE
    start(cpu, mem, 0x2000);
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(3));
    CHECK_EQ(cpu.step(), 20); // RTE
    CHECK_EQ(pc(cpu), CODE);
    CHECK_EQ(mask(cpu), 0);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(3));
}

// Exception processing of an interrupt sets the mask to its level. A higher level raised during it (here in
// interruptAck()) is taken before the first instruction of the handler; an equal or lower one is not
void testLevelRaisedDuringInterrupt() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    start(cpu, mem, 0x2000);
    int acks = 0;
    mem.onIack = [&] {
        if (acks++ == 0) cpu.setIPL(5);
    };
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(3));
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(5));
    CHECK_EQ(mask(cpu), 5);
    CHECK_EQ(cpu.step(), 4); // the level 5 handler runs
    CHECK_EQ(pc(cpu), autovector(5) + 2);
}

// STOP: waits until a level above the new mask is requested
void testStop() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x4e72, 0x2200}); // STOP #$2200
    start(cpu, mem, 0x2700);
    cpu.setIPL(2);
    cpu.step();
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(cpu.waitingInStop(), true); // level 2 is not above the mask 2
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(pc(cpu), CODE); // still at the STOP: nothing after it was executed (a NOP would also take 4)
    CHECK_EQ(cpu.run(20) >= 20, true);
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(pc(cpu), CODE);
    cpu.setIPL(3);
    CHECK_EQ(cpu.waitingInStop(), false);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(pc(cpu), autovector(3));
}

// run() passes the time of a stopped or halted CPU at once: the clocks are those of step() after step()
void testIdleRun() {
    static Mem mem;
    static m68k::Cpu a(&mem), b(&mem);
    mem.code(CODE, {0x4e72, 0x2200});              // STOP #$2200
    mem.code(autovector(3), {0x4e73});             // RTE: to the NOPs after the STOP
    for (int halt = 0; halt < 2; halt++)
        for (int wrap = 0; wrap < 2; wrap++)
            for (int64_t n = 1; n < 40; n++) {
                for (m68k::Cpu* c : {&a, &b}) {
                    start(*c, mem, 0x2700);
                    if (halt) { // an address error with an odd SSP
                        m68k::Registers r = regs(*c);
                        r.ssp = 0x7001;
                        r.pc = CODE + 1;
                        c->setRegisters(r);
                    }
                    if (wrap) c->setCycles(~(uint64_t)0 - 60);
                }
                for (int level : {0, 2, 0, 7, 0, 3}) {
                    a.setIPL(level);
                    b.setIPL(level);
                    const uint64_t from = b.cycles();
                    const int64_t used = a.run(n);
                    while (b.cycles() - from < (uint64_t)n) b.step();
                    CHECK_EQ(used, b.cycles() - from);
                    CHECK_EQ(a.cycles(), b.cycles());
                    CHECK_EQ(a.stopped(), b.stopped());
                    CHECK_EQ(a.halted(), b.halted());
                    CHECK_EQ(pc(a), pc(b));
                }
                CHECK_EQ(a.halted(), halt != 0 && n > 0);
            }
    start(a, mem, 0x2700);
    CHECK_EQ(a.run((int64_t)1 << 40) >= (int64_t)1 << 40, true); // (it would take an hour)
    CHECK_EQ(a.stopped(), true);
}

// setRegisters() that lowers the mask below a level already requested: the next step() takes the interrupt
void testSetRegistersPendingIpl() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.code(CODE, {0x4e71, 0x4e71}); // NOP, NOP
    start(cpu, mem, 0x2700);
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 4); // masked: the NOP
    m68k::Registers r = regs(cpu);
    r.sr = 0x2000;
    cpu.setRegisters(r);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(3));
    CHECK_EQ(mask(cpu), 3);
}

// loadState() with an interrupt to take, a level 7 edge (unsampled or pending), or the halted state: the next
// step() acts on it
void testLoadStatePending() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    start(cpu, mem, 0x2700);
    m68k::CpuState s;
    cpu.saveState(s);
    s.imask = 0;
    s.ipl = s.lastIpl = 3;
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(3));

    cpu.setIPL(0);
    cpu.step();
    cpu.saveState(s);
    s.imask = 7;
    s.ipl = 7;
    s.lastIpl = 0; // an edge not sampled yet
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(7));

    // A level 7 edge sampled but not yet taken (nmiPending), which only a saved state can hold
    cpu.setIPL(0);
    cpu.step();
    cpu.saveState(s);
    s.imask = 7;
    s.ipl = s.lastIpl = 7;
    s.nmiPending = true;
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(cpu.step(), 48);
    CHECK_EQ(pc(cpu), autovector(7));

    cpu.saveState(s);
    s.halted = true;
    CHECK_EQ(cpu.loadState(s), true);
    uint32_t haltedAt = pc(cpu);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.halted(), true);
    CHECK_EQ(pc(cpu), haltedAt); // nothing executed
    s.halted = false;
    CHECK_EQ(cpu.loadState(s), true);
    CHECK_EQ(cpu.step(), 4); // a NOP of the handler
    CHECK_EQ(cpu.halted(), false);
}

} // namespace

int main() {
    testEndRunFromAccesses();
    testEndRunNearWrap();
    testEndRunWithTrace();
    testEndRunFromInterruptAck();
    testEndRunFromResetDevices();
    testEndRunThenBusError();
    testEndRunOutsideRun();
    testIplRaisedInCallback();
    testIplPulseWithinInstruction();
    testLevel7Edges();
    testLevel7EdgeInCallback();
    testMaskLoweredByInstructions();
    testMaskRaisedByOri();
    testRteLowersMask();
    testLevelRaisedDuringInterrupt();
    testStop();
    testIdleRun();
    testSetRegistersPendingIpl();
    testLoadStatePending();
    printf(failures ? "FAILED (%d failures)\n" : "PASSED (%d failures)\n", failures);
    return failures ? 1 : 0;
}
