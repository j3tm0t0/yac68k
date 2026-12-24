// Every coprocessor instruction word of the MC68020 and MC68030 (IDs 1 to 7; the 68030's ID 0 is its MMU), run to its
// end with a coprocessor that answers as the M68000 coprocessor interface allows (#233): every effective address and
// register of each form, which the other tests of the interface leave out (they look at the dialogs).
//
// The answers and what they mean, from the MC68030 User's Manual (UM30) section 10, which describes the same interface
// as the MC68020's section 7, and the instruction pages of the M68000 Family Programmer's Reference Manual (PRM):
// - cpGEN: the null primitive with CA = 0 and PF = 1 ($0802) ends it (UM30 10-37, 10-38, Table 10-3). The main
//   processor computes no effective address that the coprocessor does not ask for, so the next instruction is after
//   the command word (scan PC).
// - The conditional ones: the null primitive with CA = 0 and the condition in TF ($0800, $0801), both of them.
//   cpScc (PRM 4-87) sets the byte at its effective address as ST and SF do, and cpDBcc (4-85) counts and branches as
//   DBT and DBF do from the address of its displacement word: those, run on a 68000 in place of the condition word
//   so that the extension words are at the same addresses, give the registers, memory and PC. cpBcc (4-84) branches
//   from the address of its first displacement word; cpTRAPcc (4-89) takes the TRAPcc exception (vector 7) when the
//   condition is true and otherwise goes on after its operand.
// - cpSAVE (PRM 6-7): the empty/reset format word $0000 from the save CIR; the processor stores it at the effective
//   address and goes on (UM30 10-22). Its state frame is the format word and a reserved word (UM30 10-23, Figure
//   10-14), so -(An) moves An by 4. cpRESTORE (PRM 6-5): the format word $0000 in memory goes to the restore CIR,
//   which answers $0000, and the instruction ends (UM30 10-22); (An)+ moves An by 4. The effective address is LEA's,
//   run on a 68000.
// Supervisor mode, as cpSAVE and cpRESTORE are privileged.
#include <stdio.h>
#include <string.h>

#include "coprocessor_bus.h"

using namespace coprocessor;

namespace {

int failures = 0;

const uint32_t kCode = 0x1000, kStack = 0x20000, kHandlers = 0x6000; // the handler of vector n at kHandlers + 16n
const uint16_t kWords[] = {0x0010, 0x2040, 0x0846, 0x0002, 0x4810, 0x0006}; // after the operation word; bits 10-8 0

bool check(const char* model, uint16_t word, int tf, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 40)
        printf("  %s $%04x (%s) TF %d: %s: got %lx, want %lx\n", model, word, form(word).name, tf, what, got, want);
    return false;
}

uint8_t pattern(uint32_t a) { return (uint8_t)((a * 0x9e3779b1u) >> 24 & 0xfe) | 0x02; }

// The memory before each run: a pattern, the vectors, the operation word, and kWords from `at` on
void fill(ScriptedBus& b, uint16_t first, uint32_t at) {
    static uint8_t image[sizeof b.memory];
    static bool made = false;
    if (!made) {
        for (uint32_t a = 0; a < sizeof image; a++) image[a] = pattern(a);
        for (uint32_t v = 0; v < 256; v++)
            for (int i = 0; i < 4; i++) image[4 * v + (uint32_t)i] = (uint8_t)((kHandlers + 16 * v) >> (24 - 8 * i));
        made = true;
    }
    b.clear();
    memcpy(b.memory, image, sizeof image);
    b.poke(kCode, 2, first);
    for (size_t i = 0; i < sizeof kWords / sizeof kWords[0]; i++) b.poke(at + 2 * (uint32_t)i, 2, kWords[i]);
}

m68k::Registers start() {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    static const uint32_t d[8] = {0x0004, 0x0000, 0x0010, 0xfffe, 0x0001, 0x8000, 0x0100, 0x12340000};
    for (int i = 0; i < 8; i++) r.d[i] = d[i];
    for (int i = 0; i < 7; i++) r.a[i] = 0x40000 + 0x1000 * (uint32_t)i;
    r.ssp = kStack;
    r.usp = 0x30000;
    r.sr = 0x2700;
    r.pc = kCode;
    return r;
}

void run(m68k::Cpu& cpu, ScriptedBus& b, uint32_t pc) {
    m68k::Registers r = start();
    r.pc = pc;
    r.prefetch[0] = (uint16_t)b.peek(pc, 2);
    r.prefetch[1] = (uint16_t)b.peek(pc + 2, 2);
    cpu.setRegisters(r);
    b.log.clear();
    cpu.step();
}

// The memory writes (not to CPU space) of a run, as address, size and value
std::vector<Access> writes(const ScriptedBus& b) {
    std::vector<Access> w;
    for (const Access& a : b.log)
        if (a.write && a.fc != 7) w.push_back(Access{a.address, a.size, true, 0, a.value});
    return w;
}


ScriptedBus bus, reference;

// Every access to CPU space goes to the coprocessor of the word's ID (A15-A13 of the address, UM30 10-6), the only
// one present; the others would end with a bus error
void checkId(const char* model, uint16_t word, int tf) {
    const unsigned id = word >> 9 & 7;
    for (const Access& a : bus.log)
        if (a.fc == 7) check(model, word, tf, "the ID of a CPU space access", a.address >> 13 & 7, id);
}

m68k::Cpu m68000(&reference);

// The 68000 runs `op` at kCode + 2 (for cpScc and cpDBcc, whose condition word is at kCode + 2), or at kCode
m68k::Registers onTheM68000(uint16_t op, bool afterConditionWord, std::vector<Access>* w) {
    const uint32_t at = afterConditionWord ? kCode + 2 : kCode;
    fill(reference, 0x4e71, kCode + 2);
    reference.poke(at, 2, op);
    for (size_t i = 0; i < sizeof kWords / sizeof kWords[0]; i++)
        reference.poke(kCode + 2 + (afterConditionWord ? 2 : 0) + 2 * (uint32_t)i, 2, kWords[i]);
    run(m68000, reference, at);
    m68k::Registers r;
    m68000.getRegisters(r);
    if (w) *w = writes(reference);
    return r;
}

void compareRegisters(const char* model, uint16_t word, int tf, const m68k::Registers& got,
                      const m68k::Registers& want) {
    for (int i = 0; i < 8; i++) check(model, word, tf, "a data register", got.d[i], want.d[i]);
    for (int i = 0; i < 7; i++) check(model, word, tf, "an address register", got.a[i], want.a[i]);
    check(model, word, tf, "SSP", got.ssp, want.ssp);
    check(model, word, tf, "SR", got.sr, want.sr);
    check(model, word, tf, "PC", got.pc, want.pc);
}

void testWord(m68k::Cpu& cpu, const char* model, uint16_t word, int tf) {
    const Form& f = form(word);
    const int ea = word & 0x3f, mode = ea >> 3, reg = ea & 7;
    // The command or condition word, then the extension words; cpBcc, cpSAVE and cpRESTORE have no such word
    const bool second = f.kind == kGeneral || f.kind == kSet || f.kind == kDecrement || f.kind == kTrap;
    fill(bus, word, second ? kCode + 4 : kCode + 2);
    if (second) bus.poke(kCode + 2, 2, 0x0010);
    bus.present = (uint8_t)(1 << (word >> 9 & 7));
    bus.logProgram = true; // the operand of cpRESTORE by the PC
    m68k::Registers want = start();
    std::vector<Access> wantWrites;
    uint32_t next = 0; // cpTRAPcc: the next instruction
    switch (f.kind) {
    case kGeneral:
        bus.answer(kResponse, {0x0802});
        want.pc = kCode + 4;
        break;
    case kSet:
        bus.answer(kResponse, {0x0800u | (uint32_t)tf});
        want = onTheM68000((uint16_t)((tf ? 0x50c0 : 0x51c0) | ea), true, &wantWrites);
        break;
    case kDecrement:
        bus.answer(kResponse, {0x0800u | (uint32_t)tf});
        want = onTheM68000((uint16_t)((tf ? 0x50c8 : 0x51c8) | reg), true, &wantWrites);
        break;
    case kTrap:
        bus.answer(kResponse, {0x0800u | (uint32_t)tf});
        next = kCode + 4 + ((word & 7) == 2 ? 2 : (word & 7) == 3 ? 4 : 0);
        want.pc = tf ? kHandlers + 16 * 7 : next;
        break;
    case kBranchWord:
        bus.answer(kResponse, {0x0800u | (uint32_t)tf});
        want.pc = tf ? kCode + 2 + (uint32_t)(int16_t)kWords[0] : kCode + 4;
        break;
    case kBranchLong:
        bus.answer(kResponse, {0x0800u | (uint32_t)tf});
        want.pc = tf ? kCode + 2 + ((uint32_t)kWords[0] << 16 | kWords[1]) : kCode + 6;
        break;
    case kSaveState:
    case kRestoreState: {
        if (tf) return; // no condition
        const bool save = f.kind == kSaveState;
        m68k::Registers lea = onTheM68000((uint16_t)(0x41c0 | ea), false, nullptr); // LEA <ea>,A0
        uint32_t at = lea.a[0];
        want.pc = lea.pc;
        uint32_t& an = reg == 7 ? want.ssp : want.a[reg];
        if (mode == 4) { // -(An): LEA has no such mode
            an -= 4;
            at = an;
            want.pc = kCode + 2;
        } else if (mode == 3) {
            at = an;
            an += 4;
            want.pc = kCode + 2;
        }
        if (save) {
            bus.answer(kSave, {0x0000});
        } else {
            bus.poke(at, 2, 0x0000);
            bus.answer(kRestore, {0x0000});
        }
        run(cpu, bus, kCode);
        m68k::Registers got;
        cpu.getRegisters(got);
        compareRegisters(model, word, tf, got, want);
        check(model, word, tf, "every answer taken", bus.finished(), 1);
        checkId(model, word, tf);
        // cpSAVE writes the frame, the format word first, at the effective address and nothing else; cpRESTORE reads
        // the format word there (a program space reference by the PC, UM30 2-16) and writes no memory
        const bool byPc = mode == 7 && (reg == 2 || reg == 3);
        bool wrote = false, read = false, restored = false;
        for (const Access& a : bus.log) {
            if (a.fc == 7) {
                if (a.write && a.address == address(word, kRestore) && a.value == 0) restored = true;
                continue;
            }
            if (a.size != 2 && a.size != 4) continue; // not the format word
            if (a.address == at && a.value >> (8 * (a.size - 2)) == 0) {
                if (a.write) wrote = true;
                else if (a.fc == (byPc ? 6 : 5)) read = true;
            }
        }
        const std::vector<Access> w = writes(bus);
        if (!save) check(model, word, tf, "memory writes", w.size(), 0);
        unsigned covered = 0; // cpSAVE: the bytes of the 4-byte frame written
        for (const Access& a : w) {
            if (!save) break;
            const uint32_t offset = a.address - at; // a write below the frame wraps to a large one
            if (offset >= 4 || offset + (uint32_t)a.size > 4)
                check(model, word, tf, "a write outside the frame", a.address, at);
            else
                for (int i = 0; i < a.size; i++) covered |= 1u << (offset + (uint32_t)i);
        }
        if (save) { // the whole frame of 4 bytes (UM30 10-23), with the format word last in memory
            check(model, word, tf, "the bytes of the frame written", covered, 0xf);
            check(model, word, tf, "the format word in memory", bus.peek(at, 2), 0x0000);
            check(model, word, tf, "the format word at the effective address", wrote, 1);
        } else {
            check(model, word, tf, "the format word read at the effective address", read, 1);
            check(model, word, tf, "the format word to the restore CIR", restored, 1);
        }
        return;
    }
    case kLineF:
        return;
    }
    run(cpu, bus, kCode);
    m68k::Registers got;
    cpu.getRegisters(got);
    if (f.kind == kTrap && tf) {
        // The TRAPcc exception with frame $2 (UM30 Table 8-6, 8-33): SR, the PC of the next instruction, the format
        // and vector offset, and the address of the cpTRAPcc. Nothing else changes
        want.ssp = kStack - 12;
        compareRegisters(model, word, tf, got, want);
        check(model, word, tf, "the stacked SR", bus.peek(kStack - 12, 2), 0x2700);
        check(model, word, tf, "the stacked PC", bus.peek(kStack - 10, 4), next);
        check(model, word, tf, "the format and vector", bus.peek(kStack - 6, 2), 0x2000 | 7 * 4);
        check(model, word, tf, "the instruction address", bus.peek(kStack - 4, 4), kCode);
        for (const Access& a : writes(bus))
            if (a.address < kStack - 12 || (uint64_t)a.address + (uint64_t)a.size > kStack)
                check(model, word, tf, "a write outside the frame", a.address, kStack - 12);
    } else {
        compareRegisters(model, word, tf, got, want);
    }
    check(model, word, tf, "every answer taken", bus.finished(), 1);
    checkId(model, word, tf);
    const std::vector<Access> w = writes(bus);
    if (!(f.kind == kTrap && tf)) {
        check(model, word, tf, "memory writes", w.size(), wantWrites.size());
        for (size_t i = 0; i < w.size() && i < wantWrites.size(); i++) {
            check(model, word, tf, "address written", w[i].address, wantWrites[i].address);
            check(model, word, tf, "size written", (unsigned long)w[i].size, (unsigned long)wantWrites[i].size);
            check(model, word, tf, "value written", w[i].value, wantWrites[i].value);
        }
    }
}

} // namespace

int main() {
    const struct {
        const char* name;
        m68k::Model model;
    } kModels[] = {{"68020", m68k::Model::M68020}, {"68030", m68k::Model::M68030}};
    int models = 0;
    for (const auto& k : kModels) {
        if (!m68k::Cpu::modelAvailable(k.model)) continue;
        models++;
        int runs = 0;
        m68k::Cpu cpu(&bus);
        if (!cpu.setModel(k.model)) return 1;
        bus.cpu = &cpu;
        for (uint32_t w = 0xf200; w < 0x10000; w++) {
            if (form((uint16_t)w).kind == kLineF) continue;
            for (int tf = 0; tf < 2; tf++) testWord(cpu, k.name, (uint16_t)w, tf);
            runs++;
        }
        bus.cpu = nullptr;
        // 323 instruction words for each of the 7 IDs (opcode_test counts them in the map)
        printf("%s: %d words\n", k.name, runs);
        if (runs != 7 * 323) printf("  not %d\n", 7 * 323), failures++;
    }
    // The build has the 68020, the 68030 or both (CMakeLists.txt)
    int built = 0;
#ifdef YAC68K_WITH_68020
    built++;
#endif
#ifdef YAC68K_WITH_68030
    built++;
#endif
    if (models != built) printf("%d of the %d models of the build available\n", models, built), failures++;
    printf(failures ? "%d failures\n" : "OK\n", failures);
    return failures ? 1 : 0;
}
