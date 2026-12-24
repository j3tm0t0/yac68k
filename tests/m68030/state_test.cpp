// Rules of the saved state and the MMU registers of the MC68030 that the other tests do not reach (M12.1):
// - loadState() refuses a 68030 state in which an instruction of coprocessor 0 waits: coprocessor ID 0 is the MMU,
//   never a coprocessor (UM30 1-13, 10-4; README, the 68030). The operation word and IRD are both changed, as
//   loadState() also checks that they are the same;
// - loadState() accepts CDIS on the 68EC020, which has the 68020's cache (UM 4-1);
// - setMmuRegisters() takes a TC whose four index fields are all used, PS + IS + TIA + TIB + TIC + TID = 32, and
//   refuses one that adds up to 33 (UM30 9-54, 9-56);
// - the 68030 does not use the 68020's instruction cache: with EI set in CACR a loop is fetched from the Bus on every
//   pass (its own caches are not there yet; README, the 68030).
#include <stdio.h>

#include "../m68020/coprocessor_bus.h"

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

ScriptedBus bus;

// A 68030 state with cpGEN of coprocessor 1 waiting at CODE (after its first response, busy)
void waitingState(m68k::CpuState& s) {
    const uint32_t CODE = 0x1000, STACK = 0x20000;
    m68k::Cpu cpu(&bus);
    bus.clear();
    bus.cpu = &cpu;
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel(M68030)");
    bus.poke(0, 4, STACK);
    bus.poke(4, 4, CODE);
    bus.poke(CODE, 2, 0xf200); // cpGEN, coprocessor 1
    bus.poke(CODE + 2, 2, 0x1234);
    cpu.reset();
    bus.answer(kResponse, {0x8900}); // null, come again
    cpu.step();
    cpu.saveState(s);
    CHECK(s.copState != 0 && s.ird == 0xf200 && s.copOp == 0xf200, "waiting: copState %d ird %04x copOp %04x",
          s.copState, s.ird, s.copOp);
}

void testCoprocessor0() {
    static m68k::CpuState s;
    waitingState(s);
    m68k::Cpu other(&bus);
    CHECK(other.loadState(s), "coprocessor 1: accepted");
    s.ird = s.copOp = 0xf000; // the same instruction for coprocessor 0
    CHECK(!other.loadState(s), "coprocessor 0: refused");
    CHECK(other.model() == m68k::Model::M68030 && other.pc() == 0x1000, "refused: nothing changed");
}

void testCdisEc020() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68EC020)) return;
    m68k::Cpu cpu(&bus);
    CHECK(cpu.setModel(m68k::Model::M68EC020), "setModel(M68EC020)");
    CHECK(cpu.setCacheDisabled(true), "setCacheDisabled()");
    static m68k::CpuState s;
    cpu.saveState(s);
    CHECK(s.cacheDisabled, "cacheDisabled saved");
    m68k::Cpu other(&bus);
    CHECK(other.loadState(s), "68EC020 with CDIS: accepted");
}

void testFourFields() {
    m68k::Cpu cpu(&bus);
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel(M68030)");
    m68k::MmuRegisters r;
    cpu.getMmuRegisters(r);
    r.tc = 0x80806666; // E, PS 8, IS 0, TIA to TID 6: 32
    CHECK(cpu.setMmuRegisters(r), "TC with four fields that add up to 32: accepted");
    r.tc = 0x80816666; // IS 1: 33
    CHECK(!cpu.setMmuRegisters(r), "TC that adds up to 33: refused");
}

void testNoCache() {
    const uint32_t CODE = 0x1000, STACK = 0x20000;
    m68k::Cpu cpu(&bus);
    bus.clear();
    bus.cpu = &cpu;
    bus.logProgram = true;
    CHECK(cpu.setModel(m68k::Model::M68030), "setModel(M68030)");
    bus.poke(0, 4, STACK);
    bus.poke(4, 4, CODE);
    for (uint32_t a = CODE; a < CODE + 12; a += 2) bus.poke(a, 2, 0x4e71); // NOP x 6
    bus.poke(CODE + 12, 2, 0x60f2);                                        // BRA.S CODE
    cpu.reset();
    m68k::ControlRegisters c;
    cpu.getControlRegisters(c);
    c.cacr = 1; // EI: on the 68020 the second pass would come from its cache
    CHECK(cpu.setControlRegisters(c), "setControlRegisters()");
    for (int i = 0; i < 7; i++) cpu.step(); // the first pass
    bus.log.clear();
    for (int i = 0; i < 7; i++) cpu.step(); // the second
    int reads = 0;
    for (const Access& a : bus.log) reads += !a.write && a.fc == 6 && a.address >= CODE && a.address < CODE + 16;
    CHECK(reads >= 4, "68030 with EI: the loop is read from the Bus again (%d reads)", reads);
    bus.logProgram = false;
}

} // namespace

int main() {
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68030)) {
        printf("SKIP: no MC68030 in this build\n");
        return 0;
    }
    testCoprocessor0();
    testCdisEc020();
    testFourFields();
    testNoCache();
    if (failures) {
        printf("%d FAILED\n", failures);
        return 1;
    }
    printf("all passed\n");
    return 0;
}
