// A change of model while a coprocessor instruction waits gives the instruction up, whatever the two models are: it
// runs again from its first word, so the command word goes to the coprocessor again (README, the coprocessor
// interface: "a change of model runs it again from its start"). setModel() to the model that is set changes nothing.
// loadState() is not a change of model in this sense: the state it loads says whether an instruction waits, whatever
// model the Cpu had before.
#include <stdio.h>

#include "coprocessor_bus.h"

namespace {

using namespace coprocessor;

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

const uint32_t CODE = 0x1000, STACK = 0x20000;
const uint16_t GEN = 0xf200, COMMAND = 0x1234; // cpGEN of coprocessor 1
const uint32_t BUSY = 0x8900, DONE = 0x0802;  // null with CA = 1 (come again), null without

ScriptedBus bus;

// cpGEN at CODE on `from`, waiting after its first response (busy)
void waiting(m68k::Cpu& cpu, m68k::Model from) {
    bus.clear();
    bus.cpu = &cpu;
    CHECK(cpu.setModel(from), "setModel(%d)", (int)from);
    bus.poke(0, 4, STACK);
    bus.poke(4, 4, CODE);
    bus.poke(CODE, 2, GEN);
    bus.poke(CODE + 2, 2, COMMAND);
    for (uint32_t a = CODE + 4; a < CODE + 0x40; a += 2) bus.poke(a, 2, 0x4e71);
    cpu.reset();
    bus.answer(kResponse, {BUSY});
    cpu.step();
    m68k::CpuState s;
    cpu.saveState(s);
    CHECK(s.copState != 0, "model %d: the instruction waits", (int)from);
}

int commandWrites() {
    int n = 0;
    for (const Access& a : bus.dialog()) n += a.write && (a.address & 0x1f) == kCommand;
    return n;
}

} // namespace

int main() {
    const m68k::Model withInterface[] = {m68k::Model::M68020, m68k::Model::M68EC020, m68k::Model::M68030};
    const m68k::Model all[] = {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020, m68k::Model::M68EC020,
                               m68k::Model::M68030};
    bool ran = false;
    for (m68k::Model from : withInterface) {
        if (!m68k::Cpu::modelAvailable(from)) continue;
        for (m68k::Model to : all) {
            if (!m68k::Cpu::modelAvailable(to)) continue;
            ran = true;
            m68k::Cpu cpu(&bus);
            waiting(cpu, from);
            CHECK(commandWrites() == 1, "%d to %d: one command word before", (int)from, (int)to);
            CHECK(cpu.setModel(to), "setModel(%d)", (int)to);
            m68k::CpuState s;
            cpu.saveState(s);
            if (to == from) {
                // No change: the dialog goes on with the next read of the response register
                CHECK(s.copState != 0, "%d to itself: still waiting", (int)from);
                bus.answer(kResponse, {DONE});
                cpu.step();
                CHECK(commandWrites() == 1 && cpu.pc() == CODE + 4, "%d to itself: goes on (pc %08x)", (int)from,
                      cpu.pc());
                continue;
            }
            CHECK(s.copState == 0, "%d to %d: given up", (int)from, (int)to);
            CHECK(cpu.pc() == CODE, "%d to %d: pc %08x", (int)from, (int)to, cpu.pc());
            if (to == m68k::Model::M68000 || to == m68k::Model::M68010) continue; // line F there
            bus.answer(kResponse, {DONE});
            cpu.step();
            CHECK(commandWrites() == 2, "%d to %d: the command word again (%d writes)", (int)from, (int)to,
                  commandWrites());
            CHECK(cpu.pc() == CODE + 4, "%d to %d: done, pc %08x", (int)from, (int)to, cpu.pc());
        }
    }
    // loadState() of a waiting state into a Cpu of any model: the dialog goes on. And of a state without one into a Cpu
    // that waits on another model: nothing waits
    for (m68k::Model from : withInterface) {
        if (!m68k::Cpu::modelAvailable(from)) continue;
        for (m68k::Model to : all) {
            if (!m68k::Cpu::modelAvailable(to)) continue;
            m68k::Cpu a(&bus);
            waiting(a, from);
            m68k::CpuState s;
            a.saveState(s);
            m68k::Cpu b(&bus);
            CHECK(b.setModel(to), "setModel(%d)", (int)to);
            CHECK(b.loadState(s), "loadState() of a waiting %d state into %d", (int)from, (int)to);
            bus.cpu = &b;
            m68k::CpuState t;
            b.saveState(t);
            CHECK(t.model == from && t.copState == s.copState, "%d state into %d: still waiting", (int)from, (int)to);
            bus.answer(kResponse, {DONE});
            b.step();
            CHECK(bus.finished() && commandWrites() == 1 && b.pc() == CODE + 4, "%d state into %d: goes on (pc %08x)",
                  (int)from, (int)to, b.pc());
            if (to == from) continue;
            // b is idle now; a still waits on `from`. A state of `to` without a dialog
            m68k::CpuState idle;
            CHECK(b.setModel(to), "setModel(%d)", (int)to);
            b.saveState(idle);
            bus.cpu = &a;
            CHECK(a.loadState(idle), "loadState() of a %d state into a waiting %d", (int)to, (int)from);
            a.saveState(t);
            CHECK(t.model == to && t.copState == 0 && !t.copInterrupts, "%d state into a waiting %d: nothing waits",
                  (int)to, (int)from);
        }
    }
    if (!ran) {
        printf("SKIP: no MC68020 or MC68030 in this build\n");
        return 0;
    }
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
