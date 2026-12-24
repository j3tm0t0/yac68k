// cacheSnoopRead(), cacheSnoopWrite() and setCacheDisabled() of the MC68040. Sources: UM, the M68040 User's Manual,
// Rev. 1, 4-5 (CDIS), 4-8 to 4-10 (snooping) and the rows for alternate masters in Tables 4-3 and 4-4, and the
// description of the functions in m68k.h and issue #168. Written without reading the core.
//
// The functions are a simple form of the snooping of the chip. Choices of yac68k:
// - cacheSnoopRead() writes the dirty data to memory, and the line is clean afterwards (UM: it supplies the data, and
//   stays dirty or becomes invalid). cacheSnoopWrite() is the "invalidate" of Table 4-1, but writes a dirty line first
//   if the device overwrites only a part of it.
// - A range ends at $FFFFFFFF. A write that fails gives false and no exception; then no line becomes invalid, and
//   the other dirty lines are written all the same. That is so inside a Bus callback too: the access that is running
//   goes on.
// - A change of the model keeps CDIS if both models have it.
#include <stdio.h>
#include <string.h>

#include "cache_bus.h"

#ifndef YAC68K_TEST_HAS_68010 // a build without CMake: as YAC68K_WITH_68010 says
#ifdef YAC68K_WITH_68010
#define YAC68K_TEST_HAS_68010 1
#else
#define YAC68K_TEST_HAS_68010 0
#endif
#endif
#ifndef YAC68K_TEST_HAS_68020 // a build without CMake: as YAC68K_WITH_68020 says
#ifdef YAC68K_WITH_68020
#define YAC68K_TEST_HAS_68020 1
#else
#define YAC68K_TEST_HAS_68020 0
#endif
#endif

namespace {

using namespace model040;

// Three lines in a row, a line of the last set, and one with the same set and another tag
const uint32_t kLine[5] = {0x0100a020, 0x0100a030, 0x0100a040, 0x0100a3f0, 0x0100b030};
const int LINES = 5;
uint32_t before[LINES][4], data[LINES][4]; // memory, and the line
int dirty[LINES];                          // bits 0 to 3: long words

uint32_t dirtyWord(int line, uint32_t w) { return 0x72507250 + 0x01000100 * (uint32_t)line + w; }
void setUp(uint32_t masks) { // 4 bits for each line; the lines are in both caches
    start();
    setCacr(DE | IE);
    for (int i = 0; i < LINES; i++) {
        startCode(kLine[i]);
        jump(kLine[i]);
        load(kLine[i]);
        dirty[i] = (int)(masks >> (4 * i) & 15);
        for (uint32_t w = 0; w < 4; w++) {
            before[i][w] = data[i][w] = in(kLine[i] + 4 * w);
            if (dirty[i] >> w & 1) store(kLine[i] + 4 * w, data[i][w] = dirtyWord(i, w));
        }
    }
    mem.clear();
    mem.locks = 0;
}
// 0: no byte of the line is in the range, 1: some, 2: all. len up to the end of the address space
int touched(uint32_t line, uint32_t a, uint32_t len) {
    const uint64_t end = (uint64_t)a + len, first = line, last = (uint64_t)line + 16;
    if (len == 0 || a >= last || end <= first) return 0;
    return a <= first && end >= last ? 2 : 1;
}
// The calls are one write of each of these long words (bits of 4 for each line), in any order
void writes(uint32_t want) {
    uint32_t seen = 0;
    for (int k = 0; k < mem.logged(); k++) {
        bool known = false;
        for (int i = 0; i < LINES; i++)
            for (uint32_t w = 0; w < 4; w++)
                if (mem.log[k] == Call{'w', 4, kLine[i] + 4 * w, data[i][w], 5, false}) {
                    const uint32_t bit = 1u << (4 * i + (int)w);
                    known = !(seen & bit);
                    seen |= bit;
                }
        expect("a call that is not the write of a dirty long word", known);
    }
    check("long words written", seen, want);
}
// The lines afterwards: valid: in both caches; clean: not dirty any more
void lines(uint32_t valid, uint32_t clean) {
    setCacr(DE | IE);
    for (int i = 0; i < LINES; i++) {
        jump(kLine[i]);
        check("the line of instructions is there", mem.fetches == 0, valid >> i & 1);
        uint32_t inMemory[4];
        for (uint32_t w = 0; w < 4; w++) inMemory[w] = in(kLine[i] + 4 * w);
        const uint32_t v = load(kLine[i]);
        check("the line of data is there", mem.count == 0, valid >> i & 1);
        if (valid >> i & 1) check("the data", v, data[i][0]);
        // Dirty or not: a noncachable read pushes a dirty line
        setModes(NONCACHABLE, NONCACHABLE);
        load(kLine[i]);
        const bool isDirty = dirty[i] && (valid >> i & 1) && !(clean >> i & 1);
        check("the line is dirty", mem.count > 1, isDirty);
        if (isDirty)
            for (uint32_t w = 0; w < 4; w++) check("the pushed line", in(kLine[i] + 4 * w), data[i][w]);
        else
            for (uint32_t w = 0; w < 4; w++) check("memory", in(kLine[i] + 4 * w), inMemory[w]);
        setModes(COPYBACK, NONCACHABLE);
    }
}

void testRanges() {
    Random r;
    for (int n = 0; n < 6000; n++) {
        const bool write = n & 1;
        title = write ? "cacheSnoopWrite()" : "cacheSnoopRead()";
        uint32_t masks = r.next() & r.next() & 0xfffff;
        if (n % 5 == 0) masks = 0xfffff;
        setUp(masks);
        uint32_t a = 0x0100a010 + r.below(0x50), len = r.below(0x44);
        if (n % 7 == 0) a &= ~15u, len &= ~15u;
        if (n % 50 == 8) a = 0, len = 0xffffffff;
        if (n % 50 == 9) a = 0x0100a025, len = 0xffffffff; // past the end of the address space
        const int mode = (int)r.below(4); // UM 4-9: caches that are off are snooped too
        if (mode == 1) setCacr(0);
        if (mode == 2) expect("setCacheDisabled()", cpu.setCacheDisabled(true));
        mem.clear();
        const uint64_t cycles = cpu.cycles();
        m68k::Registers was, now;
        memset(&was, 0, sizeof was);
        memset(&now, 0, sizeof now);
        cpu.getRegisters(was);
        const bool ok = write ? cpu.cacheSnoopWrite(a, len) : cpu.cacheSnoopRead(a, len);
        cpu.getRegisters(now);
        cases++;
        expect("false", ok);
        expect("it costs cycles", cpu.cycles() == cycles);
        expect("registers changed", !memcmp(&was, &now, sizeof was));
        check("calls of busLock()", (unsigned)mem.locks, 0);
        uint32_t want = 0, valid = 31, clean = 0;
        for (int i = 0; i < LINES; i++) {
            const int t = touched(kLine[i], a, len);
            if (t == 1 || (t && !write)) want |= (uint32_t)dirty[i] << (4 * i);
            if (t && !write) clean |= 1u << i;
            if (t && write) valid &= ~(1u << i);
        }
        writes(want);
        for (int i = 0; i < LINES; i++)
            for (uint32_t w = 0; w < 4; w++)
                check("memory", in(kLine[i] + 4 * w), want >> (4 * i + (int)w) & 1 ? data[i][w] : before[i][w]);
        expect("setCacheDisabled()", cpu.setCacheDisabled(false));
        lines(valid, clean);
    }

    title = "the end of the address space"; // (choice)
    for (int write = 0; write < 2; write++) {
        start();
        m68k::Mmu040Registers m;
        cpu.getMmu040Registers(m);
        m.dtt0 = 0xff00c000 | (uint32_t)COPYBACK << 5;
        expect("setMmu040Registers() refused", cpu.setMmu040Registers(m));
        load(0); // write-through, and not in the range
        store(0xfffffff4, 0x01020304);
        mem.clear();
        expect("false", write ? cpu.cacheSnoopWrite(0xfffffff8, 0x1000) : cpu.cacheSnoopRead(0xfffffff8, 0x1000));
        calls("the last line", {{'w', 4, 0xfffffff4, 0x01020304, 5, false}});
        expect("the first line is gone", present(0));
        check("the last line is there", present(0xfffffff4), !write);
    }
}

void testBusErrors() {
    for (int write = 0; write < 2; write++) {
        title = write ? "cacheSnoopWrite() and a bus error" : "cacheSnoopRead() and a bus error";
        for (int bad = 0; bad < 11; bad++) {
            // The range covers a part of the first, all of the second, a part of the third
            setUp(0xf3f6f);
            const uint32_t a = kLine[0] + 8, len = 0x20;
            const int words = write ? 4 + 4 : 4 + 2 + 4; // dirty long words that are to be written
            m68k::Registers was;
            cpu.getRegisters(was);
            mem.failAt = bad;
            const bool ok = write ? cpu.cacheSnoopWrite(a, len) : cpu.cacheSnoopRead(a, len);
            const bool failed = mem.failAt < 0;
            mem.failAt = -1;
            cases++;
            check("a write that fails", failed, bad < words);
            check("the result", ok, !failed);
            m68k::Registers now;
            cpu.getRegisters(now);
            check("PC: an exception", now.pc, was.pc);
            check("SSP", now.ssp, was.ssp);
            if (!failed) continue;
            const uint32_t at = mem.log[bad].addr & ~15u; // the line that failed
            int which = -1;
            for (int i = 0; i < 3; i++)
                if (kLine[i] == at) which = i;
            if (!expect("the failed write is of no line in the range", which >= 0)) continue;
            // The other lines of the range that are written: all their dirty data is in memory
            for (int i = 0; i < 3; i++) {
                if (i == which || (write && i == 1)) continue;
                for (uint32_t w = 0; w < 4; w++) check("another line in memory", in(kLine[i] + 4 * w), data[i][w]);
            }
            // No line is invalid, so nothing is lost
            for (int i = 0; i < LINES; i++) {
                for (uint32_t w = 0; w < 4; w++) {
                    check("the data", load(kLine[i] + 4 * w), data[i][w]);
                    none("a line became invalid");
                }
                jump(kLine[i]);
                check("fetches: a line of instructions became invalid", (unsigned)mem.fetches, 0);
            }
            // The line that failed is still dirty: its data gets to memory with a push
            setModes(NONCACHABLE, NONCACHABLE);
            for (int i = 0; i < LINES; i++) {
                load(kLine[i]);
                if (i == which) expect("the line that failed is clean", mem.count > 1);
                for (uint32_t w = 0; w < 4; w++) check("memory after a push", in(kLine[i] + 4 * w), data[i][w]);
            }
        }
    }
}

// ---- In a callback of the Bus ----

enum { NOT_CALLED, CALLED, RETURNED_FALSE, RETURNED_TRUE };
const uint32_t ANY = 1; // no address of an access here
struct Device { // it snoops the first long words of kLine[0], once, in the call of this kind and address
    char kind;
    uint32_t at;
    bool writes, fails, ownError; // cacheSnoopWrite(); the write of the dirty line fails; then busError()
    int state;                    // of the function; CALLED if it did not return
    int call;                     // the place of the write of the dirty line in the log
    uint32_t memory;              // that the device sees then
} device;

void callback(char kind, uint32_t a) {
    if (device.state != NOT_CALLED || kind != device.kind) return;
    if (device.at != ANY && a != device.at) return;
    device.state = CALLED;
    device.call = mem.count;
    if (device.fails) mem.failAt = mem.count;
    const bool ok = device.writes ? cpu.cacheSnoopWrite(kLine[0], 8) : cpu.cacheSnoopRead(kLine[0], 8);
    device.state = ok ? RETURNED_TRUE : RETURNED_FALSE;
    device.memory = in(kLine[0] + 4);
    if (!ok && device.ownError) cpu.busError(a, kind == 'w', 5);
}

// Each runs one instruction, or takes one interrupt, with the call of the device in it
const uint32_t OTHER = CB + 0x100, CODE2 = 0x0100d100; // lines of other sets than those of kLine
struct Access {
    const char* name;
    char kind;
    uint32_t at;
    void (*run)();
};
void interrupt() {
    regs.sr = 0x2000;
    regs.pc = CODE;
    regs.prefetch[0] = regs.prefetch[1] = NOP;
    mem.memory.put(CODE, 4, 0x4e714e71);
    cpu.setRegisters(regs);
    mem.clear();
    cpu.setIPL(4);
    cpu.step();
    cpu.setIPL(0);
    cpu.getRegisters(regs);
}
void trap() { // its frame goes to a noncachable page
    regs.ssp = NC + 0x40;
    exec({0x4e40});
}
void replace() { // a line fill that pushes one of four dirty lines, of another set than those of kLine
    for (int i = 0; i < 5; i++) store(tagged(OTHER, i), 0x11 * (uint32_t)(i + 1));
}
// A read or write in bank 3 by the tables at ROOT, which have U clear in the page descriptor: three reads, and a locked
// read and write of the last one. Then the MMU is off again
const uint32_t SEARCHED = 0x03000000, SEARCHED_PAGE = PAGES + 4 * (SEARCHED >> 12 & 63);
void search(bool write) {
    page(SEARCHED, NC, NONCACHABLE, 0);
    m68k::Mmu040Registers was, m;
    cpu.getMmu040Registers(was);
    m = was;
    m.itt0 = 0x00ffc000; // instructions, and data in bank 0, are not translated
    m.dtt1 = 0x0000c000;
    m.srp = ROOT;
    m.tc = 0x8000;
    expect("setMmu040Registers()", cpu.setMmu040Registers(m));
    if (write)
        store(SEARCHED, 0x12345678);
    else
        load(SEARCHED);
    expect("setMmu040Registers()", cpu.setMmu040Registers(was));
}
const Access kAccesses[] = {
    {"read8()", 'r', NC, [] { load(NC, B); }},
    {"read16()", 'r', NC, [] { load(NC, W); }},
    {"read32()", 'r', NC, [] { load(NC, L); }},
    {"write8()", 'w', NC, [] { store(NC, 0x12345678, B); }},
    {"write16()", 'w', NC, [] { store(NC, 0x12345678, W); }},
    {"write32()", 'w', NC, [] { store(NC, 0x12345678, L); }},
    {"the first read of MOVEM", 'r', NC, [] { regs.a[0] = NC; exec({0x4cd0, 0x000e}); }},
    {"the second write of MOVEM", 'w', NC + 4, [] { regs.a[0] = NC; exec({0x48d0, 0x000e}); }},
    {"the read of TAS", 'r', NC, [] { regs.a[0] = NC; exec({0x4ad0}); }},
    {"the write of TAS", 'w', NC, [] { regs.a[0] = NC; exec({0x4ad0}); }},
    {"the frame of TRAP", 'w', NC + 0x38, trap},
    {"interruptAck()", 'i', 4, interrupt},
    {"a line fill, 1", 'r', OTHER, [] { load(OTHER); }},
    {"a line fill, 2", 'r', OTHER + 4, [] { load(OTHER); }},
    {"a line fill, 3", 'r', OTHER + 8, [] { load(OTHER); }},
    {"a line fill, 4", 'r', OTHER + 12, [] { load(OTHER); }},
    {"a line fill for a write", 'r', OTHER, [] { store(OTHER, 7); }},
    {"a line fill of instructions", 'r', CODE2 + 4, [] { startCode(CODE2); jump(CODE2); }},
    {"a push", 'w', ANY, replace},
    {"a table search, the root descriptor", 'r', ROOT + 4 * (SEARCHED >> 25), [] { search(false); }},
    {"a table search, the pointer descriptor", 'r', POINTERS + 4 * (SEARCHED >> 18 & 127), [] { search(false); }},
    {"a table search, the page descriptor", 'r', SEARCHED_PAGE, [] { search(false); }},
    {"a table search, the write of U", 'w', SEARCHED_PAGE, [] { search(false); }},
    {"a table search, the write of M", 'w', SEARCHED_PAGE, [] { search(true); }},
};

// The function always returns, and the access that was running goes on (README, issue #168)
void testCallbacks() {
    static Memory memory[2];
    static char name[80];
    for (const Access& access : kAccesses) {
        for (int write = 0; write < 2; write++) {
            snprintf(name, sizeof name, "%s in %s", write ? "cacheSnoopWrite()" : "cacheSnoopRead()", access.name);
            title = name;
            m68k::Registers end[2];
            static Call log[2][Mem::CALLS];
            int count[2] = {0, 0};
            for (int bad = 0; bad < 2; bad++) { // 0: only the access, for comparison
                setUp(0x00002);
                device = Device{access.kind, access.at, write != 0, true, false, bad ? NOT_CALLED : CALLED, -1, 0};
                mem.device = callback;
                access.run();
                mem.device = nullptr;
                mem.failAt = -1;
                end[bad] = regs;
                memcpy(&memory[bad], &mem.memory, sizeof mem.memory);
                for (int i = 0; i < mem.logged(); i++)
                    if (!bad || i != device.call) log[bad][count[bad]++] = mem.log[i];
            }
            check("the function", (unsigned)device.state, RETURNED_FALSE);
            const Call& failed = mem.log[device.call < 0 ? 0 : device.call];
            expect("the write of the dirty long word",
                   failed.kind == 'w' && failed.addr == kLine[0] + 4 && failed.value == data[0][1]);
            check("PC", end[1].pc, end[0].pc);
            check("SR", end[1].sr, end[0].sr);
            check("SSP", end[1].ssp, end[0].ssp);
            for (int i = 0; i < 8; i++) check("a data register", end[1].d[i], end[0].d[i]);
            for (int i = 0; i < 7; i++) check("an address register", end[1].a[i], end[0].a[i]);
            expect("memory", !memcmp(&memory[1], &memory[0], sizeof memory[0]));
            bool same = count[1] == count[0];
            for (int i = 0; same && i < count[0]; i++) same = log[1][i] == log[0][i];
            expect("the other calls", same);
            expect("the bus is locked", !mem.locked);
            regs.ssp = SSP;
            regs.sr = 0x2700;
            lines(0x1f, 0); // nothing is lost: all are valid, and the first is dirty

            // Without a bus error
            setUp(0x00002);
            device = Device{access.kind, access.at, write != 0, false, false, NOT_CALLED, -1, 0};
            mem.device = callback;
            access.run();
            mem.device = nullptr;
            check("the function without a bus error", (unsigned)device.state, RETURNED_TRUE);
            check("PC", regs.pc, end[0].pc);
            check("the memory that the device reads", device.memory, data[0][1]);
            regs.ssp = SSP;
            regs.sr = 0x2700;
            lines(write ? 0x1e : 0x1f, 1);
            cases += 2;
        }
    }

    title = "a snoop in the write of another one"; // the inner one fails, the outer one goes on
    for (int write = 0; write < 2; write++) {
        setUp(0x00032); // long words 0 and 1 of kLine[1], 1 of kLine[0]
        device = Device{'w', kLine[1], write != 0, true, false, NOT_CALLED, -1, 0};
        mem.device = callback;
        expect("the outer one", cpu.cacheSnoopRead(kLine[1], 16));
        mem.device = nullptr;
        mem.failAt = -1;
        check("the inner one", (unsigned)device.state, RETURNED_FALSE);
        check("memory, long word 0", in(kLine[1]), data[1][0]);
        check("memory, long word 1", in(kLine[1] + 4), data[1][1]);
        check("memory, the line that failed", in(kLine[0] + 4), before[0][1]);
        lines(0x1f, 2); // the outer one's line is clean
        cases++;
    }

    title = "the device calls busError() after a snoop that failed"; // the access that was running fails
    for (int write = 0; write < 2; write++) {
        for (int store32 = 0; store32 < 2; store32++) {
            setUp(0x00002);
            device = Device{store32 ? 'w' : 'r', NC, write != 0, true, true, NOT_CALLED, -1, 0};
            mem.device = callback;
            if (store32)
                store(NC, 1);
            else
                load(NC);
            mem.device = nullptr;
            check("the function", (unsigned)device.state, RETURNED_FALSE);
            Frame f;
            if (faulted("the access", f)) {
                check("SSW", f.ssw, store32 ? 0x0005 : 0x0105); // RW, TM
                check("fault address", f.fa, NC);
            }
            regs.ssp = SSP;
            lines(0x1f, 0);
            cases++;
        }
    }
}

void testOther() {
    title = "fast pages";
    alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(2)];
    for (int write = 0; write < 2; write++) {
        setUp(0xfffff);
        expect("setExtension()", cpu.setExtension(ext, sizeof ext));
        expect("setFastPage32()", cpu.setFastPage32(true, CB >> 16, mem.memory.m[1], mem.memory.m[1]));
        mem.clear();
        expect("false", write ? cpu.cacheSnoopWrite(kLine[0] + 4, 4) : cpu.cacheSnoopRead(kLine[0] + 4, 4));
        none("a fast page");
        for (uint32_t w = 0; w < 4; w++) check("memory", in(kLine[0] + 4 * w), data[0][w]);
        expect("setExtension(nullptr)", cpu.setExtension(nullptr, 0));
    }

    title = "a physical address"; // no translation
    for (int write = 0; write < 2; write++) {
        const uint32_t one = 0x01000000, real = 0x0200a000;
        startMmu();
        page(one, real, COPYBACK);
        store(one, 0x01020304);
        mem.clear();
        expect("false", write ? cpu.cacheSnoopWrite(one, 8) : cpu.cacheSnoopRead(one, 8));
        none("the logical address");
        expect("the line went by its logical address", cpu.hasDirtyCacheLines());
        expect("false", write ? cpu.cacheSnoopWrite(real, 8) : cpu.cacheSnoopRead(real, 8));
        calls("the physical address", {{'w', 4, real, 0x01020304, 5, false}});
        expect("the line is dirty", !cpu.hasDirtyCacheLines());
    }

    title = "the replacement counter"; // the same line is replaced with and without a snoop
    for (int moves = 0; moves < 4; moves++) {
        unsigned stay[2] = {0, 0};
        for (int snoop = 0; snoop < 2; snoop++) {
            for (uint32_t i = 0; i < 4; i++) {
                start();
                for (int k = 0; k < 4; k++) store(tagged(CB, k), 1);
                for (int k = 0; k < moves; k++) load(tagged(CB, 0));
                if (snoop) {
                    expect("false", cpu.cacheSnoopRead(CB, 0x1000));
                    expect("false", cpu.cacheSnoopWrite(CB + 0x100, 0x100));
                }
                load(tagged(CB, 4));
                stay[snoop] |= (unsigned)present(tagged(CB, (int)i)) << i;
            }
        }
        check("lines that stay", stay[1], stay[0]);
    }

    title = "instruction words that are fetched already";
    start();
    setCacr(DE | IE);
    const uint32_t code = 0x0100d000;
    startCode(code);
    startCode(code + 16);
    jump(code, false); // the first words are in the pipe
    for (uint32_t i = 0; i < 32; i += 2) mem.memory.put(code + i, 2, 0x7255);
    cpu.getRegisters(regs);
    const uint32_t first = regs.prefetch[0];
    expect("false", cpu.cacheSnoopWrite(code, 32));
    cpu.step();
    cpu.getRegisters(regs);
    check("the instruction in the pipe", regs.d[1], first & 0xff);
    for (int i = 0; i < 4; i++) cpu.step();
    cpu.getRegisters(regs);
    check("a later one", regs.d[1], 0x55);

    title = "other models"; // nothing to do
    const m68k::Model kModels[] = {m68k::Model::M68000, m68k::Model::M68010, m68k::Model::M68020};
    for (m68k::Model model : kModels) {
        if (model == m68k::Model::M68010 && !YAC68K_TEST_HAS_68010) continue;
        if (model == m68k::Model::M68020 && !YAC68K_TEST_HAS_68020) continue;
        fresh();
        expect("setModel()", cpu.setModel(model));
        mem.clear();
        expect("cacheSnoopRead()", cpu.cacheSnoopRead(0, 0xffffffff));
        expect("cacheSnoopWrite()", cpu.cacheSnoopWrite(0, 0xffffffff));
        check("calls", (unsigned)(mem.count + mem.fetches), 0);
        expect("hasDirtyCacheLines()", !cpu.hasDirtyCacheLines());
        check("setCacheDisabled()", cpu.setCacheDisabled(true), model == m68k::Model::M68020);
        cpu.setCacheDisabled(false);
    }
    expect("setModel()", cpu.setModel(m68k::Model::M68040));
}

bool saved() { // CDIS as the state has it
    static m68k::CpuState s;
    cpu.saveState(s);
    return s.cacheDisabled;
}

void testDisabled() {
    title = "setCacheDisabled()"; // UM 4-5: accesses pass the caches and don't change them
    for (int way = 0; way < 2; way++) { // by the function, or by a state: loadState() also empties the caches
        setUp(0x0000f);
        startCode(LINE);
        jump(LINE);
        const auto disable = [&](bool on) {
            static m68k::CpuState s;
            if (!way) {
                expect("setCacheDisabled()", cpu.setCacheDisabled(on));
                return;
            }
            cpu.saveState(s);
            s.cacheDisabled = on;
            expect("loadState()", cpu.loadState(s));
        };
        disable(true);
        check("CpuState::cacheDisabled", saved(), 1);
        m68k::ControlRegisters c;
        cpu.getControlRegisters(c);
        check("CACR", c.cacr, DE | IE);
        check("dirty lines", cpu.hasDirtyCacheLines(), !way);
        check("a read", load(kLine[0]), before[0][0]);
        calls("a read", {{'r', 4, kLine[0], before[0][0], 5, false}});
        store(kLine[0] + 4, 7);
        calls("a write", {{'w', 4, kLine[0] + 4, 7, 5, false}});
        load(CB + 0x200);
        check("calls of a miss", (unsigned)mem.count, 1);
        regs.a[0] = kLine[1];
        exec({0x4ad0}); // TAS
        check("calls of TAS", (unsigned)mem.count, 2);
        mem.memory.put(LINE, 2, 0x7255);
        check("an instruction", jump(LINE), 0x55);
        expect("an instruction from the cache", mem.fetches > 0);
        for (uint32_t v : {0u, DE | IE}) { // CACR changes under CDIS as it does without
            regs.d[0] = v;
            exec({0x4e7b, 0x0002}); // MOVEC D0,CACR
            cpu.getControlRegisters(c);
            check("CACR after MOVEC", c.cacr, v);
        }
        check("a read after MOVEC", load(kLine[0]), before[0][0]);
        disable(false);
        check("CpuState::cacheDisabled", saved(), 0);
        expect("a read made a line with CDIS", !present(CB + 0x200));
        if (way) {
            check("a read after the state", load(kLine[0]), before[0][0]);
            check("calls of a line fill", (unsigned)mem.count, 4);
            check("its second long word", load(kLine[0] + 4), 7);
            none("the new line");
            check("an instruction after the state", jump(LINE), 0x55);
            continue;
        }
        check("the line", load(kLine[0]), data[0][0]);
        none("the line");
        check("its second long word", load(kLine[0] + 4), data[0][1]);
        expect("TAS changed a line with CDIS", present(kLine[1]));
        check("the line of instructions", jump(LINE), 1);
    }
    title = "CDIS with the MMU and all transparent translation registers off"; // the caches are the only difference
    start();
    m68k::Mmu040Registers off;
    expect("setMmu040Registers()", cpu.setMmu040Registers(off));
    load(WT);
    for (int n = 0; n < 2; n++) {
        expect("setCacheDisabled()", cpu.setCacheDisabled(true));
        regs.a[0] = WT;
        exec({0x2210, 0x2210, 0x2210}); // MOVE.L (A0),D1
        check("calls with CDIS", (unsigned)mem.count, 1);
        // The next ones without setRegisters() between them, so that nothing else tells the core of the change
        expect("setCacheDisabled()", cpu.setCacheDisabled(false));
        next();
        none("a line that is there");
        expect("setCacheDisabled()", cpu.setCacheDisabled(true));
        next();
        check("calls with CDIS again", (unsigned)mem.count, 1);
        expect("setCacheDisabled()", cpu.setCacheDisabled(false));
    }

    title = "CPUSH with CDIS";
    setUp(0x0000f);
    expect("setCacheDisabled()", cpu.setCacheDisabled(true));
    exec({0xf478, NOP}); // CPUSHA DC
    check("calls", (unsigned)mem.count, 4);
    expect("dirty lines", !cpu.hasDirtyCacheLines());

    title = "CDIS and a change of the model"; // (choice)
    if (YAC68K_TEST_HAS_68020) {
        expect("setModel()", cpu.setModel(m68k::Model::M68020));
        check("68040 to 68020", saved(), 1);
        expect("setModel()", cpu.setModel(m68k::Model::M68040));
        check("68020 to 68040", saved(), 1);
    }
    expect("setModel()", cpu.setModel(m68k::Model::M68000));
    check("68040 to 68000", saved(), 0);
    static m68k::CpuState s;
    cpu.saveState(s);
    s.cacheDisabled = true;
    expect("a state of the 68000 with cacheDisabled", !cpu.loadState(s));
    expect("setModel()", cpu.setModel(m68k::Model::M68040));
    check("68000 to 68040", saved(), 0);
}

// A device that reads and writes memory between the instructions, with the two functions: the program and the device
// have to see the same as with a memory without caches
void testRandom(uint32_t seed) {
    title = "a program and a device";
    static Memory plain;
    Random r;
    r.s = seed;
    start(COPYBACK, COPYBACK);
    plain = mem.memory;
    const int bad = failures;
    for (int n = 0; n < 6000 && failures < bad + 5; n++) {
        const uint32_t bank = 1 + r.below(2), tag = r.below(6), at = r.below(0x40);
        const uint32_t a = bank << 24 | (0xa000 + tag * 0x400 + at), v = r.next();
        const int op = (int)r.below(12), size = 1 << r.below(3);
        const uint32_t len = r.below(0x50);
        cases++;
        if (op < 4) {
            check("a read", load(a, size), plain.get(a, size));
        } else if (op < 8) {
            store(a, v, size);
            plain.put(a, size, low(v, size));
        } else if (op < 10) {
            expect("false", cpu.cacheSnoopRead(a, len));
            for (uint32_t i = 0; i < len; i++) check("the device reads", in(a + i, B), plain.get(a + i, 1));
        } else if (op == 10) {
            expect("false", cpu.cacheSnoopWrite(a, len));
            for (uint32_t i = 0; i < len; i++) {
                mem.memory.put(a + i, 1, (v + i) & 0xff);
                plain.put(a + i, 1, (v + i) & 0xff);
            }
        } else {
            const bool off = r.below(2) != 0;
            // CDIS with dirty lines would show old data: the caches are pushed first
            expect("false", cpu.cacheSnoopRead(0, 0xffffffff));
            expect("false", cpu.cacheSnoopWrite(0, 0xffffffff));
            expect("setCacheDisabled()", cpu.setCacheDisabled(off));
        }
    }
    expect("setCacheDisabled()", cpu.setCacheDisabled(false));
}

} // namespace

int main() {
    mem.cpu = &cpu;
    cpu.set68040(&unit, &fpu);
    testRanges();
    testBusErrors();
    testCallbacks();
    testOther();
    testDisabled();
    for (uint32_t seed = 1; seed <= 8; seed++) testRandom(seed * 7919);
    return summary("m68040 snooping and CDIS");
}
