// MC68030 and MC68EC030: recovery from bus errors (#140). A program runs once without a fault, and again with a cause
// of faults that the bus error handler repairs with nothing but what its frame names; both runs have to end alike.
// - Causes: a page whose descriptor is invalid, a page with WP, a page beyond the limit of the root pointer, and a
//   bus error on the n-th bus call (data, prefetches, table searches, cache fills and bursts).
// - Handlers: one that repairs the page or the memory and leaves it to RTE to make the access again (UM30 8.2.3), and
//   one that leaves the page as it is and does the access itself (UM30 8.2.2), again and again.
// - Compared: registers, memory, the other exceptions taken (trace, TRAP), and without the caches the data cycles, each
//   made once (but those of TAS, CAS and CAS2, which run again whole).
// - In half of the runs a new Cpu takes over the saved state after every step.
// After that the fields of single frames, the format error for a 68020's frame, and which faults halt.
// Source: MC68030 User's Manual, third edition (UM30), 7.5.4, 8.1.2, 8.2, 8.4, 9.5, 12-22.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <memory>
#include <vector>
#include "yac68k/m68k.h"
using namespace m68k;

static int fails = 0;
static long runs = 0, faults = 0, emulated = 0;

// Physical memory: vectors 0, supervisor stack $2000-$2FFF, handlers $3000, tables $8000-$BFFF, code $10000, data
// $20000. Logical with the MMU: the first 16 MB as they are (TT0), code at $1000000, data at $2000000
enum : uint32_t { STACK = 0x3000, HANDLER = 0x3000, PCODE = 0x10000, PDATA = 0x20000 };
enum : uint32_t { LCODE = 0x1000000, LDATA = 0x2000000 };
enum : uint32_t { ROOT = 0x8000, TABLE_CODE = 0xa000, TABLE_DATA = 0xb000, TC_ON = 0x80c0aa00 };
enum : uint32_t { SAFE_END = 0x4000 }; // no bus error in the vectors, the stack and the handlers
static const uint32_t DESC = 0x01, DESC_WP = 0x05; // page descriptors

struct Mem : Bus {
    struct Call {
        uint32_t a, v;
        int size, fc;
        bool w;
        bool operator==(const Call& o) const {
            return a == o.a && v == o.v && size == o.size && fc == o.fc && w == o.w;
        }
    };
    std::vector<uint8_t> m;
    std::vector<Call> data; // the data cycles of the program
    Cpu* cpu = nullptr;
    long calls = 0, failAt = -1;
    long budget = 0; // the calls that a step may still make, failed ones too (0: any number)
    const char* what = "";
    uint32_t failAddr = 0; // every cycle at this long word fails (0: none), or with failOnce the first one
    bool failOnce = false;
    uint32_t failed = 0; // the long word of the failAt-th call
    int width = 32;
    Mem() : m(1 << 18) {}
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | m[(a + (uint32_t)i) & 0x3ffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) m[(a + (uint32_t)i) & 0x3ffff] = (uint8_t)(v >> (8 * (n - 1 - i)));
    }
    void check(uint32_t a, bool w, int fc) {
        if (budget && --budget == 0) { // step() does not come to an end
            printf("%s: endless loop at %x\n", what, (unsigned)a);
            exit(1);
        }
        if (failAddr && (a & ~3u) == failAddr) {
            if (failOnce) failAddr = 0;
            cpu->busError(a, w, fc);
        }
        if (a < SAFE_END) return;
        if (++calls == failAt) {
            failed = a & ~3u;
            cpu->busError(a, w, fc);
        }
    }
    uint32_t rd(uint32_t a, int n, int fc) {
        check(a, false, fc);
        const uint32_t v = get(a, n);
        if (a >= PDATA) data.push_back({a, v, n, fc, false});
        return v;
    }
    void wr(uint32_t a, int n, uint32_t v, int fc) {
        check(a, true, fc);
        if (a >= PDATA) data.push_back({a, v, n, fc, true});
        put(a, n, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)rd(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)rd(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return rd(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { wr(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { wr(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { wr(a, 4, v, fc); }
    int portWidth(uint32_t, int) override { return width; }
    uint32_t response = 0; // of a coprocessor (0: there is none)
    bool cpuSpaceRead(uint32_t, int, uint32_t& v) override {
        v = response;
        return response != 0;
    }
    bool cpuSpaceWrite(uint32_t, int, uint32_t) override { return response != 0; }
    bool cacheInhibit(uint32_t a, int) override { return a < PCODE; } // the frames, which the test reads and changes
};

enum Cause { NONE, INVALID, WRITE_PROTECT, LIMIT, BERR };
struct Program {
    const char* name;
    std::vector<uint16_t> code;
    int start;     // of the first instruction, in words
    bool super;    // only in supervisor mode
    bool locked;   // has a read-modify-write sequence
};
struct Setup {
    Model model;
    int codeOff, dataOff;
    uint16_t sr;
    uint32_t cacr;
    int width;
    bool newCpu, emulate;
    bool mmu() const { return model == Model::M68030; }
    uint32_t code() const { return (mmu() ? LCODE : PCODE) + 0x1000u - (uint32_t)codeOff; }
    uint32_t data() const { return mmu() ? LDATA : PDATA; }
};
struct Result {
    Registers r;
    MmuRegisters mmu;
    std::vector<uint8_t> mem;
    std::vector<uint32_t> exceptions;
    std::vector<Mem::Call> data;
    long calls = 0, faults = 0;
    uint32_t failed = 0; // Mem::failed
    bool ended = false;
};

static uint32_t descAddr(uint32_t la) { return (la < LDATA ? TABLE_CODE : TABLE_DATA) + ((la >> 12) & 0x3ff) * 4; }
static uint32_t physical(const Setup& s, uint32_t la) {
    if (!s.mmu() || la < 0x10000) return la;
    return la - LDATA < 0x10000 ? la - LDATA + PDATA : la - LCODE + PCODE;
}
// With both caches on and a 32-bit port: the code and the data answer with bursts (STERM and CBACK)
static bool bursts(Cpu& cpu, void* ext, size_t size, const Setup& s) {
    if (!cpu.setExtension(ext, size)) return false;
    BusClass b;
    b.portWidth = 32;
    b.termination = s.width == 32 && (s.cacr & 0x1010) ? 2 : 0;
    if (!cpu.setBusClass(1, b)) return false;
    cpu.setPageClass(PCODE >> 16, 1, b.termination ? 1 : 0);
    cpu.setPageClass(PDATA >> 16, 1, b.termination ? 1 : 0);
    return true;
}
struct alignas(void*) Extension {
    unsigned char bytes[Cpu::extensionSize(0)];
};
static bool takeOver(std::unique_ptr<Cpu>& cpu, Mem& mem, Extension& ext, const Setup& setup) {
    CpuState s;
    MmuState u;
    Cache030State c;
    cpu->saveState(s);
    if (!cpu->saveMmuState(u) || !cpu->saveCache030State(c)) return false;
    std::unique_ptr<Cpu> n(new Cpu(&mem));
    if (!n->setModel(setup.model) || !bursts(*n, &ext, sizeof ext, setup)) return false;
    if (!n->loadState(s) || !n->loadMmuState(u) || !n->loadCache030State(c)) return false;
    cpu.swap(n);
    mem.cpu = cpu.get();
    return true;
}

// The handler of the bus error, but its RTE: the frame is all it knows. False: the frame names nothing to repair
// lastPc: the stacked PC of the run's last fault on an instruction's words (1: none)
static bool handle(Cpu& cpu, Mem& mem, const Setup& s, Cause cause, uint32_t broken, uint32_t& lastPc,
                   const char* what) {
    Registers r;
    cpu.getRegisters(r);
    const uint32_t f = r.ssp;
    const int format = (int)(mem.get(f + 6, 2) >> 12);
    const uint32_t ssw = mem.get(f + 0xa, 2), pc = mem.get(f + 2, 4);
    if ((format != 0xa && format != 0xb) || (mem.get(f + 6, 2) & 0xfff) != 8) {
        printf("%s: format word %04x\n", what, mem.get(f + 6, 2));
        return false;
    }
    if (format == 0xb && (mem.get(f + 0x36, 2) >> 12) != 2) {
        printf("%s: the version of the frame is %x\n", what, mem.get(f + 0x36, 2) >> 12);
        return false;
    }
    const uint32_t stageB = format == 0xa ? pc + 4 : mem.get(f + 0x24, 4), stageC = stageB - 2;
    const uint32_t fault = mem.get(f + 0x10, 4);
    const bool df = (ssw & 0x100) != 0, fc = (ssw & 0x8000) != 0, fb = (ssw & 0x4000) != 0, rm = (ssw & 0x80) != 0;
    if (!df && !fc && !fb) {
        printf("%s: SSW %04x names no fault\n", what, ssw);
        return false;
    }
    if ((fc && !(ssw & 0x2000)) || (fb && !(ssw & 0x1000))) {
        printf("%s: SSW %04x, a fault bit without its rerun bit\n", what, ssw);
        return false;
    }
    // Every address that a fault bit names is in the page that failed, or in the long word of the call that failed (not
    // for a table search)
    const bool call = cause == BERR && mem.failed >= PCODE;
    if (call || (cause != BERR && broken != 0xffffffffu)) {
        auto wrong = [&](uint32_t la) {
            return call ? (physical(s, la) & ~3u) != mem.failed : (la & ~0xfffu) != broken;
        };
        if ((df && wrong(fault)) || (fc && wrong(stageC)) || (fb && wrong(stageB))) {
            printf("%s: SSW %04x, fault %x, stage C %x, format %x; failed: %x\n", what, ssw, fault, stageC, format,
                   call ? mem.failed : broken);
            return false;
        }
    }
    if (df && rm && cause == WRITE_PROTECT && (ssw & 0x40) == 0) printf("%s: RM, but not the read\n", what), fails++;
    // $A has no image of the opcode, and $B only two words of the instruction: when an instruction faults again on its
    // words, the page is repaired
    const bool again = !df && pc == lastPc;
    lastPc = df ? 1 : pc;
    if (s.emulate && !(df && rm) && format == 0xb && !again) {
        emulated++;
        uint32_t w = ssw;
        if (fc) mem.put(f + 0xc, 2, mem.get(physical(s, stageC), 2)), w &= ~0x2000u;
        if (fb) mem.put(f + 0xe, 2, mem.get(physical(s, stageB), 2)), w &= ~0x1000u;
        if (df) {
            const int n = ((ssw >> 4) & 3) ? (int)((ssw >> 4) & 3) : 4;
            for (int i = 0; i < n; i++) { // byte by byte: an operand can go on in the next page
                const uint32_t p = physical(s, fault + (uint32_t)i);
                if (ssw & 0x40) mem.put(f + 0x2c + 4 - (uint32_t)n + (uint32_t)i, 1, mem.get(p, 1));
                else mem.put(p, 1, mem.get(f + 0x18 + 4 - (uint32_t)n + (uint32_t)i, 1));
            }
            w &= ~0x100u;
        }
        mem.put(f + 0xa, 2, w);
    } else {
        const uint32_t la = df ? fault : fc ? stageC : stageB;
        if (cause == INVALID || cause == WRITE_PROTECT) {
            const uint32_t d = descAddr(la);
            mem.put(d, 4, (physical(s, la) & ~0xfffu) | DESC);
        } else if (cause == LIMIT) {
            MmuRegisters u;
            cpu.getMmuRegisters(u);
            u.crp |= (uint64_t)0x7fff << 48;
            if (!cpu.setMmuRegisters(u)) return false;
        }
    }
    // It leaves SFC and DFC changed: the frame has the space of the access (UM30 8-29). (An instruction that faulted on
    // its own words has not read them yet)
    ControlRegisters c;
    cpu.getControlRegisters(c);
    if (df) c.sfc = c.dfc = 5;
    if (s.emulate) c.cacr |= 0x800; // the writes of a handler would go through the data cache, which has the frame (WA)
    return cpu.setControlRegisters(c);
}

static Result run(const Program& p, const Setup& s, Cause cause, uint32_t broken, long failAt, const char* what) {
    static Mem mem;
    static Extension ext[2]; // for each Cpu its own
    std::unique_ptr<Cpu> cpu(new Cpu(&mem));
    Result res;
    runs++;
    mem.cpu = cpu.get();
    mem.width = s.width;
    mem.failAt = -1;
    mem.failAddr = 0;
    std::fill(mem.m.begin(), mem.m.end(), 0);
    for (uint32_t i = 0; i < 0x4000; i++) mem.m[PDATA + i] = (uint8_t)(i * 7 + (i >> 8) + 3);
    for (uint32_t v = 2; v < 64; v++) mem.put(v * 4, 4, HANDLER + v * 16), mem.put(HANDLER + v * 16, 2, 0x4e73);
    if (s.mmu()) mem.put(HANDLER + 32, 4, 0xf0002400), mem.put(HANDLER + 36, 2, 0x4e73); // PFLUSHA; RTE
    for (uint32_t i = 0; i < 8; i++) mem.put(TABLE_CODE + 4 * i, 4, (PCODE + (i << 12)) | DESC);
    for (uint32_t i = 0; i < 8; i++) mem.put(TABLE_DATA + 4 * i, 4, (PDATA + (i << 12)) | DESC);
    mem.put(ROOT + 4 * (LCODE >> 22), 4, TABLE_CODE | 2);
    mem.put(ROOT + 4 * (LDATA >> 22), 4, TABLE_DATA | 2);
    MmuRegisters u;
    u.crp = (uint64_t)((cause == LIMIT ? LCODE >> 22 : 0x7fffu) << 16 | 2) << 32 | ROOT;
    u.tc = TC_ON;
    u.tt0 = 0x00008107; // every function code, reads and writes
    mem.put(PDATA + 0x3800, 4, 0x7fff0002); // the CRP
    mem.put(PDATA + 0x3804, 4, ROOT);
    mem.put(PDATA + 0x3900, 4, TC_ON);
    mem.put(PDATA + 0x3910, 4, 0x7f000350); // for TT1, without E
    if (cause == INVALID) mem.put(descAddr(broken), 4, 0);
    if (cause == WRITE_PROTECT) mem.put(descAddr(broken), 4, (physical(s, broken) & ~0xfffu) | DESC_WP);
    const uint32_t code = s.code(), end = code + 2 * (uint32_t)p.code.size();
    for (size_t i = 0; i < p.code.size(); i++) mem.put(physical(s, code + 2 * (uint32_t)i), 2, p.code[i]);
    for (uint32_t i = 0; i < 8; i++) mem.put(physical(s, end + 2 * i), 2, 0x4e71);
    if (!cpu->setModel(s.model) || !bursts(*cpu, &ext[0], sizeof ext[0], s)) return res;
    if (s.mmu() && !cpu->setMmuRegisters(u)) return res;
    ControlRegisters c;
    cpu->getControlRegisters(c);
    c.vbr = 0;
    c.sfc = c.dfc = 1;
    c.isp = STACK;
    c.cacr = s.cacr;
    if (!cpu->setControlRegisters(c)) return res;
    Registers r;
    cpu->getRegisters(r);
    for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x11111111u * (i + 1) ^ 0x80402010u;
    const uint32_t data = s.data();
    r.a[0] = data + 0xff8 + (uint32_t)s.dataOff;
    r.a[1] = data + 0x1ff8 + (uint32_t)s.dataOff;
    r.a[2] = data + 0x3800; // (page 3 has no fault but by the n-th call)
    r.a[3] = data + 0x3c00;
    r.a[4] = data + 0x3d00;
    r.a[5] = code;
    r.a[6] = data + 0x1ffc;
    mem.put(PDATA + 0x3c00, 4, data + 0xffe); // a pointer for memory indirect
    r.usp = data + 0x1004 + (uint32_t)s.dataOff;
    r.ssp = STACK;
    r.sr = s.sr;
    r.pc = code + 2 * (uint32_t)p.start;
    // The pipe as after a jump there, which the run makes: RTE of a $0 frame
    const uint32_t f = STACK - 8;
    mem.put(f, 2, s.sr);
    mem.put(f + 2, 4, r.pc);
    mem.put(f + 6, 2, 0);
    r.ssp = f;
    r.sr = 0x2700;
    r.pc = HANDLER + 16 * 63;
    r.prefetch[0] = 0x4e73;
    r.prefetch[1] = 0;
    cpu->setRegisters(r);
    mem.calls = 0;
    mem.failed = 0;
    mem.failAt = failAt;
    mem.data.clear();
    uint32_t lastPc = 1;
    for (int step = 0; step < 3000; step++) {
        cpu->step();
        cpu->getRegisters(r);
        if (cpu->halted()) {
            printf("%s: halted\n", what);
            return res;
        }
        if (s.newCpu && !takeOver(cpu, mem, ext[(step + 1) & 1], s)) {
            printf("%s: the state is not taken over\n", what);
            return res;
        }
        if (res.faults && (r.pc < HANDLER || r.pc >= SAFE_END)) { // the instruction is over: SFC, DFC as it had them
            cpu->getControlRegisters(c);
            c.sfc = c.dfc = 1;
            if (!cpu->setControlRegisters(c)) return res;
        }
        if (r.pc == end) {
            res.ended = true;
            break;
        }
        if (r.pc == HANDLER + 32) {
            res.faults++;
            faults++;
            if (!handle(*cpu, mem, s, cause, broken, lastPc, what)) return res;
        } else if (r.pc >= HANDLER && r.pc < SAFE_END && (r.pc & 15) == 0) {
            for (uint32_t i = 0; i < 8; i += 2) res.exceptions.push_back(mem.get(r.ssp + i, 2));
        }
    }
    if (!res.ended) printf("%s: did not end, pc %x, %ld faults\n", what, r.pc, res.faults);
    res.r = r;
    cpu->getMmuRegisters(res.mmu);
    res.mem.assign(mem.m.begin() + PDATA, mem.m.end());
    res.data = mem.data;
    res.calls = mem.calls;
    res.failed = mem.failed;
    return res;
}

static bool same(const Result& x, const Result& y, const Setup& s, const Program& p, Cause cause, const char* what) {
    if (!y.ended) return false;
    // A6 and MMUSR: PTEST reports a bus error of its table search
    const bool probe = cause == BERR && p.code[0] == 0x2014 && y.failed && y.failed < PCODE;
    bool ok = x.r.sr == y.r.sr && x.r.usp == y.r.usp && x.r.ssp == y.r.ssp;
    for (int i = 0; i < 8; i++) ok = ok && x.r.d[i] == y.r.d[i];
    for (int i = 0; i < (probe ? 6 : 7); i++) ok = ok && x.r.a[i] == y.r.a[i];
    if (!ok) {
        printf("%s: registers: sr %04x/%04x usp %x/%x ssp %x/%x\n", what, y.r.sr, x.r.sr, y.r.usp, x.r.usp, y.r.ssp,
               x.r.ssp);
        for (int i = 0; i < 7; i++) printf("  d%d %x/%x a%d %x/%x\n", i, y.r.d[i], x.r.d[i], i, y.r.a[i], x.r.a[i]);
        return false;
    }
    for (size_t i = 0; i < x.mem.size(); i++) {
        if (x.mem[i] == y.mem[i]) continue;
        printf("%s: data +%zx: %02x, want %02x\n", what, i, y.mem[i], x.mem[i]);
        return false;
    }
    // (The handler for a limit loads another CRP; PTEST reports a bus error of its search in MMUSR)
    if (x.mmu.tc != y.mmu.tc || x.mmu.tt0 != y.mmu.tt0 || x.mmu.tt1 != y.mmu.tt1 || x.mmu.srp != y.mmu.srp ||
        (x.mmu.crp != y.mmu.crp && cause != LIMIT) || (x.mmu.mmusr != y.mmu.mmusr && !probe)) {
        printf("%s: MMU registers: tc %x tt1 %x mmusr %x\n", what, y.mmu.tc, y.mmu.tt1, y.mmu.mmusr);
        return false;
    }
    if (x.exceptions != y.exceptions) {
        printf("%s: other exceptions: %zu words, want %zu\n", what, y.exceptions.size(), x.exceptions.size());
        return false;
    }
    std::vector<Mem::Call> d = y.data;
    // A bus cycle of three bytes, or of a word at 4n + 1, is two bus calls: both are made again if the second fails
    for (size_t i = 1; cause == BERR && d.size() > x.data.size() && i < d.size(); i++) {
        if (d[i] == d[i - 1] && d[i].size < 4 && (d[i].a & ~3u) == y.failed &&
            !(i < x.data.size() && d[i] == x.data[i]))
            d.erase(d.begin() + (long)i);
    }
    // The handler for a limit loads another CRP. PMOVE CRP to memory, the first write of its program, is made again
    // with the data output buffer of the frame, so with the old limit (the first two bytes)
    std::vector<Mem::Call> want = x.data;
    if (cause == LIMIT && p.code[0] == 0xf011) {
        int bytes = 0;
        for (Mem::Call& c : want) {
            for (int i = c.size - 1; c.w && i >= 0; i--, bytes++) {
                if (bytes > 1) break;
                c.v = (c.v & ~(0xffu << (8 * i))) | ((LCODE >> 22) >> (8 * (1 - bytes)) & 0xff) << (8 * i);
            }
        }
    }
    if (!s.cacr && !s.emulate && !p.locked && !(want == d)) {
        printf("%s: data cycles: %zu, want %zu\n", what, y.data.size(), x.data.size());
        for (size_t i = 0; i < want.size() && i < d.size(); i++) {
            if (want[i] == d[i]) continue;
            printf("  cycle %zu: %x at %x, want %x at %x\n", i, d[i].v, d[i].a, want[i].v, want[i].a);
            break;
        }
        return false;
    }
    return true;
}

static void sweep(const Program& p, Setup s) {
    char what[200];
    snprintf(what, sizeof what, "%s, reference", p.name);
    const bool newCpu = s.newCpu, emulate = s.emulate;
    s.newCpu = s.emulate = false;
    const Result ref = run(p, s, NONE, 0xffffffffu, -1, what);
    s.newCpu = newCpu;
    s.emulate = emulate;
    if (!ref.ended || ref.faults) {
        printf("%s: ended %d, %ld faults\n", what, ref.ended, ref.faults);
        fails++;
        return;
    }
    char run1[160];
    snprintf(run1, sizeof run1, "%s, %s code -%d data +%d sr %04x cacr %x port %d%s%s",
             p.name, s.mmu() ? "030" : "EC030",
             s.codeOff, s.dataOff, s.sr, s.cacr, s.width, newCpu ? ", new Cpu" : "", emulate ? ", emulating" : "");
    for (int cause = INVALID; s.mmu() && cause <= LIMIT; cause++) {
        for (uint32_t page = 0; page < (cause == LIMIT ? 1 : 5); page++) {
            uint32_t la = page < 2 ? LCODE + (page << 12) : LDATA + ((page - 2) << 12);
            if (cause == LIMIT) la = 0xffffffffu;
            snprintf(what, sizeof what, "%s: cause %d page %x", run1, cause, la);
            Setup t = s;
            if (cause == LIMIT) t.emulate = false;
            if (!same(ref, run(p, t, (Cause)cause, la, -1, what), t, p, (Cause)cause, what)) fails++;
        }
    }
    for (long k = 1; k <= ref.calls; k++) {
        snprintf(what, sizeof what, "%s: call %ld", run1, k);
        if (!same(ref, run(p, s, BERR, 0xffffffffu, k, what), s, p, BERR, what)) fails++;
    }
}

static const Program PROGRAMS[] = {
    {"MOVE, ADD", {0x2018, 0xd199, 0x3301, 0x2410}, 0, false, false},
    {"absolute, immediate", {0x2439, 0, 0, 0x22bc, 0x1234, 0x5678, 0x5282}, 0, false, false}, // address: main()
    {"MOVEM", {0x48d1, 0x00ff, 0x4cd0, 0x003c, 0x48e7, 0xff00, 0x4c98, 0x00c0}, 0, false, false},
    {"TAS, CAS", {0x4ad0, 0x0ed1, 0x0081, 0x5282, 0x4ae9, 0x0008}, 0, false, true},
    {"CAS2", {0x0efc, 0x8080, 0x90c1, 0x2003}, 0, false, true},
    {"BRA", {0x6004, 0x5280, 0x5280, 0x5281, 0x6002, 0x5280, 0x2010}, 0, false, false},
    {"DBRA, JSR", {0x7002, 0x5281, 0x51c8, 0xfffc, 0x6104, 0x2610, 0x6004, 0x5284, 0x4e75, 0x4e71}, 0, false, false},
    {"MOVE, DBRA", {0x7001, 0x32d8, 0x51c8, 0xfffc, 0x5282}, 0, false, false},
    {"MOVES", {0x0e90, 0x3000, 0x0e51, 0x3800, 0x0e18, 0x4000}, 0, true, false},
    {"memory indirect", {0x2833, 0x0151, 0x2a33, 0x0162, 0x0000, 0x0002, 0x27b3, 0x0151, 0x0151}, 0, false, false},
    {"bit fields", {0xe9d0, 0x5164, 0xefd1, 0x1164, 0xebd0, 0x6164}, 0, false, false},
    {"PEA, LINK, UNLK", {0x4850, 0x4e56, 0xfff0, 0x2d40, 0xfffc, 0x4e5e, 0x201f}, 0, false, false},
    {"TRAP", {0x4e41, 0x5280, 0x2290}, 0, false, false},
    {"MULS.L, CMP2, MOVEP", {0x4c10, 0x1c02, 0x02d0, 0x3000, 0x0149, 0x0001}, 0, false, false},
};
// Only on the 68030. PMOVE from memory gives the registers the values they have, the TT registers one without E
static const Program MMU_PROGRAMS[] = {
    {"PMOVE to memory", {0xf011, 0x4e00, 0xf029, 0x4200, 0x0010, 0xf011, 0x6200}, 0, true, false},
    {"PMOVE CRP, TC, TT1", {0xf012, 0x4c00, 0xf02a, 0x4000, 0x0100, 0xf02a, 0x0c00, 0x0110, 0x2010}, 0, true, false},
    {"PMOVE TC absolute", {0xf039, 0x4000, 0, 0, 0x2010}, 0, true, false}, // address: main()
    {"PTEST, PLOAD, PFLUSH", {0x2014, 0xf014, 0x9fd5, 0xf014, 0x2215, 0xf014, 0x38f5, 0xf000, 0x2400, 0xf02c, 0x9e15,
                              0x0004, 0x2210}, 0, true, false},
};

// ---- single cases: a machine with the same memory, tables and handlers, and the program at one address
struct Machine {
    Mem mem;
    Cpu cpu;
    Registers r;
    explicit Machine(Model model = Model::M68030, uint16_t sr = 0x2700) : cpu(&mem) {
        mem.cpu = &cpu;
        mem.put(0, 4, STACK);
        mem.put(4, 4, HANDLER);
        for (uint32_t v = 2; v < 64; v++) mem.put(v * 4, 4, HANDLER + v * 16), mem.put(HANDLER + v * 16, 2, 0x4e73);
        for (uint32_t i = 0; i < 0x10000; i += 2) mem.put(PCODE + i, 2, 0x4e71);
        for (uint32_t i = 0; i < 8; i++) mem.put(TABLE_CODE + 4 * i, 4, (PCODE + (i << 12)) | DESC);
        for (uint32_t i = 0; i < 8; i++) mem.put(TABLE_DATA + 4 * i, 4, (PDATA + (i << 12)) | DESC);
        mem.put(ROOT + 4 * (LCODE >> 22), 4, TABLE_CODE | 2);
        mem.put(ROOT + 4 * (LDATA >> 22), 4, TABLE_DATA | 2);
        if (!cpu.setModel(model)) printf("setModel()\n"), fails++;
        if (model == Model::M68030) {
            MmuRegisters u;
            u.crp = (uint64_t)(0x7fffu << 16 | 2) << 32 | ROOT;
            u.tc = TC_ON;
            u.tt0 = 0x00008107;
            u.mmusr = 0x0245;
            if (!cpu.setMmuRegisters(u)) printf("setMmuRegisters()\n"), fails++;
        }
        cpu.getRegisters(r);
        for (uint32_t i = 0; i < 8; i++) r.d[i] = 0x01010101 * (i + 1);
        r.sr = sr;
        r.ssp = STACK;
        r.usp = LDATA + 0x3000;
    }
    void go(uint32_t pc) { // with the pipe loaded
        r.pc = pc;
        const uint32_t p = pc >= LCODE ? pc - LCODE + PCODE : pc;
        r.prefetch[0] = (uint16_t)mem.get(p, 2);
        r.prefetch[1] = (uint16_t)mem.get(p + 2, 2);
        cpu.setRegisters(r);
    }
    void step() {
        cpu.step();
        cpu.getRegisters(r);
    }
    uint32_t frame(uint32_t offset, int n) const { return mem.get(r.ssp + offset, n); }
};
static void check(const char* name, const char* what, uint32_t got, uint32_t want) {
    if (got == want) return;
    printf("%s: %s %x, want %x\n", name, what, got, want);
    fails++;
}

static void testFrames() {
    {
        const char* n = "the logical address, not the one of the Bus";
        Machine m;
        m.mem.put(PCODE, 2, 0x2010); // MOVE.L (A0),D0
        m.r.a[0] = LDATA + 0x234;
        m.mem.failAddr = PDATA + 0x234;
        m.go(LCODE);
        m.step();
        check(n, "PC", m.r.pc, HANDLER + 32);
        check(n, "format word", m.frame(6, 2), 0xb008);
        check(n, "stacked PC", m.frame(2, 4), LCODE);
        check(n, "fault address", m.frame(0x10, 4), LDATA + 0x234);
        check(n, "SSW", m.frame(0xa, 2) & 0xe1ff, 0x0145); // DF, RW, SIZE 00 (long), FC 5
        MmuRegisters u;
        m.cpu.getMmuRegisters(u);
        check(n, "MMUSR, which a fault leaves", u.mmusr, 0x0245);
    }
    {
        const char* n = "the second page of a misaligned write";
        Machine m;
        m.mem.put(PCODE, 2, 0x2080); // MOVE.L D0,(A0)
        m.r.d[0] = 0x12345678;
        m.r.a[0] = LDATA + 0xfff;
        m.mem.put(TABLE_DATA + 4, 4, 0);
        m.go(LCODE);
        m.step();
        check(n, "fault address", m.frame(0x10, 4), LDATA + 0x1000);
        check(n, "SSW", m.frame(0xa, 2) & 0xe1ff, 0x0135); // SIZE 11: three bytes
        check(n, "data output buffer", m.frame(0x18, 4), 0x345678);
        check(n, "the first byte", m.mem.get(PDATA + 0xfff, 1), 0x12);
    }
    {
        const char* n = "TAS of a page with WP"; // UM30 8-31: every cycle of the sequence counts as a write
        Machine m;
        m.mem.put(PCODE, 2, 0x4ad0);
        m.r.a[0] = LDATA + 5;
        m.mem.put(TABLE_DATA, 4, PDATA | DESC_WP);
        m.go(LCODE);
        m.step();
        check(n, "SSW", m.frame(0xa, 2) & 0xe1ff, 0x01d5); // DF, RM, RW = 1 (the read), byte
        check(n, "fault address", m.frame(0x10, 4), LDATA + 5);
        check(n, "data cycles", (uint32_t)m.mem.data.size(), 0);
    }
    for (int low = 0; low < 2; low++) { // the opcode at 4n and at 4n + 2, the last word of its page
        const char* n = low ? "an opcode at the end of its page" : "an opcode at 4n";
        const uint32_t target = LCODE + (low ? 0x1ffe : 0x1000);
        Machine m;
        m.mem.put(PCODE, 2, 0x4ed0); // JMP (A0)
        m.r.a[0] = target;
        m.mem.put(TABLE_CODE + 4, 4, 0);
        m.go(LCODE);
        m.step();
        check(n, "PC", m.r.pc, HANDLER + 32);
        check(n, "format word", m.frame(6, 2), low ? 0xb008 : 0xa008);
        check(n, "stacked PC", m.frame(2, 4), target);
        check(n, "SSW", m.frame(0xa, 2), 0xb000);
        if (low) check(n, "stage B address", m.frame(0x24, 4), target + 2);
    }
    for (int trace = 0; trace < 3; trace++) { // PTEST done, its last prefetch fails: not run again
        // T0 traces only a change of flow (UM30 8-12), and PTEST is none
        static const uint16_t SRS[] = {0x2700, 0xa700, 0x6700};
        const bool traced = trace == 1;
        const char* n = traced      ? "PTEST before a page's last word, traced"
                        : trace > 1 ? "PTEST before a page's last word, T0"
                                    : "PTEST before a page's last word";
        Machine m(Model::M68030, SRS[trace]);
        m.mem.put(PCODE + 0xffa, 4, 0xf0109e15); // PTESTR #5,(A0),#7; then a NOP at $FFE
        m.r.a[0] = LDATA;
        m.mem.put(TABLE_CODE + 4, 4, 0);
        m.go(LCODE + 0xffa);
        m.step();
        // PTEST reads two descriptors. The prefetches: the search for this page (two reads, two writes of U) and the
        // long word at $FFC, then the search for the next page (two reads, the second descriptor invalid)
        check(n, "bus calls", (uint32_t)m.mem.calls, 9);
        check(n, "PC", m.r.pc, traced ? HANDLER + 9 * 16 : LCODE + 0xffe);
        if (traced) {
            check(n, "format word", m.frame(6, 2), 0x2024);
            check(n, "stacked PC", m.frame(2, 4), LCODE + 0xffe);
            check(n, "address of the traced instruction", m.frame(8, 4), LCODE + 0xffa);
        } else {
            m.step(); // the NOP, then the next opcode's fault
            check(n, "format word", m.frame(6, 2), 0xa008);
            check(n, "stacked PC", m.frame(2, 4), LCODE + 0x1000);
        }
        MmuRegisters u;
        m.cpu.getMmuRegisters(u);
        check(n, "MMUSR", u.mmusr, 0x0002);
    }
}

// Three fetches fail before a word of them is used: behind a JMP, at its target, and, as T0 traces the JMP, at the
// trace handler. Two can wait; the third is taken at once, in the processing of the trace exception. RTE takes the
// trace again
static void testThirdFetch() {
    const char* n = "a third failed fetch, that of the trace handler";
    const uint32_t target = LCODE + 0x1100, handler = LCODE + 0x1200;
    Machine m(Model::M68030, 0x6700);
    m.mem.put(PCODE + 0xffe, 2, 0x4ed0);  // JMP (A0), the last word of its page; a NOP before it
    m.mem.put(PCODE + 0x1100, 2, 0x7011); // MOVEQ #$11,D0
    m.mem.put(PCODE + 0x1200, 2, 0x4e73); // RTE
    m.mem.put(9 * 4, 4, handler);
    m.mem.put(TABLE_CODE + 4, 4, 0);
    m.r.a[0] = target;
    m.go(LCODE + 0xffc);
    m.step(); // the NOP: its prefetch fails
    check(n, "PC after the NOP", m.r.pc, LCODE + 0xffe);
    m.step();
    check(n, "PC", m.r.pc, HANDLER + 32);
    check(n, "format word", m.frame(6, 2), 0xb008);
    check(n, "stacked PC", m.frame(2, 4), target);
    check(n, "DF, FC and FB", m.frame(0xa, 2) & 0xc100, 0); // no data, and no word of the program was used
    check(n, "stage B address", m.frame(0x24, 4), target + 4); // the stages of the program, not of the handler
    const uint32_t trace = m.r.ssp + 92; // the frame of the trace, which the bus error came after
    check(n, "SSP", trace, STACK - 12);
    check(n, "format word of the trace", m.mem.get(trace + 6, 2), 0x2024);
    m.mem.put(TABLE_CODE + 4, 4, (PCODE + 0x1000) | DESC);
    MmuRegisters u;
    m.cpu.getMmuRegisters(u);
    if (!m.cpu.setMmuRegisters(u)) check(n, "setMmuRegisters()", 0, 1); // it empties the ATC
    m.step();                                                           // RTE of $B
    check(n, "PC after RTE", m.r.pc, handler);
    check(n, "format word after RTE", m.frame(6, 2), 0x2024);
    check(n, "stacked PC after RTE", m.frame(2, 4), target);
    check(n, "address of the traced instruction", m.frame(8, 4), LCODE + 0xffe);
    m.step(); // RTE of the trace
    check(n, "PC after the RTE of the trace", m.r.pc, target);
    check(n, "SSP at the end", m.r.ssp, STACK);
    m.step();
    check(n, "D0", m.r.d[0], 0x11);
}

// RTE of the $B frame of an opcode at 4n + 2: a stage comes from the frame if its rerun bit is clear, else from memory
static void testOpcodeStages() {
    for (int clear = 0; clear < 4; clear++) { // bit 0: RC, bit 1: RB
        char n[80];
        snprintf(n, sizeof n, "stages of a failed opcode, RC %d, RB %d", !(clear & 1), !(clear & 2));
        const uint32_t target = LCODE + 0x1002;
        Machine m;
        m.mem.put(PCODE, 2, 0x4ed0); // JMP (A0)
        m.mem.put(PCODE + 0x1002, 4, 0x70117222); // MOVEQ #$11,D0; MOVEQ #$22,D1
        m.r.a[0] = target;
        m.mem.failAddr = PCODE + 0x1000;
        m.mem.failOnce = true;
        m.go(LCODE);
        m.step();
        check(n, "format word", m.frame(6, 2), 0xb008);
        const uint32_t f = m.r.ssp;
        m.mem.put(f + 0xc, 4, 0x70337244); // MOVEQ #$33,D0; MOVEQ #$44,D1
        m.mem.put(f + 0xa, 2, 0xb000u & ~((clear & 1) ? 0x2000u : 0u) & ~((clear & 2) ? 0x1000u : 0u));
        m.step();
        check(n, "PC after RTE", m.r.pc, target);
        check(n, "SSP after RTE", m.r.ssp, STACK);
        m.step();
        m.step();
        check(n, "D0", m.r.d[0], (clear & 1) ? 0x33 : 0x11);
        check(n, "D1", m.r.d[1], (clear & 2) ? 0x44 : 0x22);
    }
}

// A data fault while the next long word, on a page that is not there either, waits for its use: RC without FC and no
// image of stage C (UM30 8-28). RTE makes the read again, and then that long word is fetched again: it is the opcode
// at 4n that follows, so $A
static void testDataBehindPrefetch() {
    const char* n = "a data fault behind a failed prefetch";
    Machine m;
    m.mem.put(PCODE + 0xffc, 4, 0x4e712010); // NOP; MOVE.L (A0),D0
    m.mem.put(PDATA + 0x10, 4, 0x12345678);
    m.mem.put(TABLE_CODE + 4, 4, 0);
    m.mem.put(TABLE_DATA, 4, 0);
    m.r.a[0] = LDATA + 0x10;
    m.go(LCODE + 0xffc);
    m.step();
    check(n, "PC after NOP", m.r.pc, LCODE + 0xffe);
    m.step();
    check(n, "PC", m.r.pc, HANDLER + 32);
    check(n, "format word", m.frame(6, 2), 0xb008);
    check(n, "stacked PC", m.frame(2, 4), LCODE + 0xffe);
    check(n, "SSW", m.frame(0xa, 2) & 0xf17f, 0x3145);
    check(n, "stage C", m.frame(0xc, 2), 0);
    check(n, "stage B address", m.frame(0x24, 4), LCODE + 0x1002);
    m.mem.put(TABLE_DATA, 4, PDATA | DESC);
    MmuRegisters u;
    m.cpu.getMmuRegisters(u);
    if (!m.cpu.setMmuRegisters(u)) printf("%s: setMmuRegisters()\n", n), fails++; // empties the ATC
    m.step();
    check(n, "D0 after RTE", m.r.d[0], 0x12345678);
    if (m.r.pc != HANDLER + 32) m.step();
    check(n, "PC of the next fault", m.r.pc, HANDLER + 32);
    check(n, "its format word", m.frame(6, 2), 0xa008);
    check(n, "its stacked PC", m.frame(2, 4), LCODE + 0x1000);
    check(n, "its SSW", m.frame(0xa, 2) & 0xf100, 0xb000);
}

// A fetch fault in the dialog of a coprocessor instruction is taken at once: the frame names the long word that failed
// The same frame, with FC and FB set or not, which RTE does not look at, while a long word cannot be read: that of the
// opcode (1) or the next one (2). A word that the handler gave needs no fetch, also when the other word of its long
// word has none; a word without an image faults when it is reached
static void testOpcodeImages() {
    for (int i = 0; i < 4 * 4 * 3; i++) {
        const bool c = i & 1, b = i & 2;
        const int faultBits = i >> 2 & 3, bad = i / 16;
        char n[120];
        snprintf(n, sizeof n, "images of a failed opcode, RC %d, RB %d, FC FB %d, unreadable %d", !c, !b, faultBits,
                 bad);
        const uint32_t target = PCODE + 0x1002;
        Machine m(Model::M68EC030);
        m.mem.put(PCODE, 2, 0x4ed0); // JMP (A0)
        m.mem.put(target, 4, 0x70117222); // MOVEQ #$11,D0; MOVEQ #$22,D1
        m.mem.put(target + 4, 2, 0x7433); // MOVEQ #$33,D2
        m.r.a[0] = target;
        m.mem.failAddr = target & ~3u;
        m.go(PCODE);
        m.step();
        check(n, "format word", m.frame(6, 2), 0xb008);
        const uint32_t f = m.r.ssp;
        m.mem.put(f + 0xc, 4, 0x70337244); // MOVEQ #$33,D0; MOVEQ #$44,D1
        m.mem.put(f + 0xa, 2, (uint32_t)faultBits << 14 | (c ? 0 : 0x2000u) | (b ? 0 : 0x1000u));
        m.mem.failAddr = bad == 0 ? 0 : bad == 1 ? target & ~3u : target + 2;
        // The first word that is neither in memory nor in the frame
        const int missing = bad == 1 && !c ? 0 : bad == 2 ? (b ? 2 : 1) : 3;
        m.r.pc = 0;
        for (int k = 0; k < 6 && m.r.pc != HANDLER + 32 && m.r.pc != target + 6; k++) m.step();
        check(n, "PC", m.r.pc, missing < 3 ? HANDLER + 32 : target + 6);
        if (missing < 3) check(n, "stacked PC", m.frame(2, 4), target + 2 * (uint32_t)missing);
        if (missing > 0) check(n, "D0", m.r.d[0], c ? 0x33 : 0x11);
        if (missing > 1) check(n, "D1", m.r.d[1], b ? 0x44 : 0x22);
        if (missing > 2) check(n, "D2", m.r.d[2], 0x33);
    }
}

// The images are for one use: a branch back to the opcode reads it from memory, where it is another one by then
static void testOpcodeImageOnce() {
    const char* n = "image of a failed opcode, used once";
    const uint32_t target = PCODE + 0x1002;
    Machine m(Model::M68EC030);
    m.mem.put(PCODE, 2, 0x4ed0);  // JMP (A0)
    m.mem.put(target, 2, 0x60fe); // BRA.S to itself
    m.r.a[0] = target;
    m.mem.failAddr = target & ~3u;
    m.mem.failOnce = true;
    m.go(PCODE);
    m.step();
    check(n, "format word", m.frame(6, 2), 0xb008);
    m.mem.put(m.r.ssp + 0xc, 4, 0x60fe4e71);
    m.mem.put(m.r.ssp + 0xa, 2, 0xc000);
    m.step(); // RTE
    m.mem.put(target, 2, 0x7011); // MOVEQ #$11,D0
    m.step(); // BRA.S, from the image
    check(n, "PC after the branch", m.r.pc, target);
    m.step();
    check(n, "PC", m.r.pc, target + 2);
    check(n, "D0", m.r.d[0], 0x11);
}

static void testDialogFetch() {
    const char* n = "a fetch fault in a coprocessor's dialog";
    Machine m;
    m.mem.put(PCODE + 0xffa, 4, 0xf2391234); // cpGEN (xxx).L, coprocessor 1, its last word on the next page
    m.mem.put(PCODE + 0xffe, 2, LDATA >> 16);
    m.mem.response = 0x1604; // evaluate the effective address and transfer four bytes to the coprocessor
    m.mem.put(TABLE_CODE + 4, 4, 0);
    m.go(LCODE + 0xffa);
    m.step();
    check(n, "PC", m.r.pc, HANDLER + 32);
    check(n, "format word", m.frame(6, 2), 0xb008);
    check(n, "SSW", m.frame(0xa, 2) & 0xf100, 0xf000);
    check(n, "stage B address", m.frame(0x24, 4), LCODE + 0x1002);
    check(n, "stage C", m.frame(0xc, 2), 0);
}

// A long word of the code that cannot be read, for good, and a handler that repairs nothing: every step() returns, with
// some bus cycles, and the stack does not grow. The handler of the first two faults clears RC and RB or not (images:
// NOP). Among the instructions: those that read the word in the pipe again (SR), or change the translation
static void testLastingFetchFaults() {
    static const uint16_t OPS[][3] = {{0x46c0}, {0x46fc, 0x2700}, {0x027c, 0xf7ff}, {0x007c, 0x0010}, {0x0a7c, 0x0004},
                                      {0x4e7b, 0x0002}, {0x4e40}, {0x4e73}, {0x4e75}, {0x51c8, 0x0004}, {0x2210},
                                      {0x223c, 1, 2}, {0x4cd0, 0x00ff}, {0x4ad0}, {0xf010, 0x6000}, {0xf010, 0x0c00},
                                      {0xf000, 0x2400}, {0xf010, 0x2211}, {0xf010, 0x9e11}};
    const int count = (int)(sizeof OPS / sizeof *OPS);
    for (int i = 0; i < count * 8 * 3 * 16; i++) {
        const int op = i % count, rest = i / count;
        const bool mmu = rest & 1, odd = rest & 2, trace = rest & 4;
        const int bad = rest / 8 % 3, images = rest / 24;
        char n[120];
        snprintf(n, sizeof n, "$%04x at 4n+%d, %s, trace %d, long word %d unreadable, images %x", OPS[op][0], 2 * odd,
                 mmu ? "68030" : "68EC030", trace, bad, images);
        Machine m(mmu ? Model::M68030 : Model::M68EC030, trace ? 0xa700 : 0x2700);
        const uint32_t at = 0x200 + 2 * odd;
        for (int k = 0; k < 3; k++) m.mem.put(PCODE + at + 2 * k, 2, OPS[op][k] || k == 0 ? OPS[op][k] : 0x4e71);
        m.r.a[0] = (mmu ? LDATA : PDATA) + 0x100;
        m.mem.failAddr = PCODE + 0x200 + 4 * (uint32_t)bad;
        m.mem.what = n;
        m.go((mmu ? LCODE : PCODE) + at);
        int seen = 0;
        for (int k = 0; k < 24 && !m.cpu.halted(); k++) {
            m.mem.budget = 1000;
            m.step();
            if (m.r.ssp < STACK - 400) {
                check(n, "the stack grows, SSP", m.r.ssp, STACK);
                break;
            }
            if (m.r.pc != HANDLER + 32) continue;
            const int clear = seen < 2 ? images >> (2 * seen) & 3 : 0; // bit 0: RC, bit 1: RB
            seen++;
            const uint32_t ssw = m.frame(0xa, 2);
            m.mem.put(m.r.ssp + 0xa, 2, ssw & ~((clear & 1) ? 0x2000u : 0u) & ~((clear & 2) ? 0x1000u : 0u));
            if (clear) m.mem.put(m.r.ssp + 0xc, 4, 0x4e714e71);
        }
    }
}

// RTE of the frame of the other model is a format error (vector 14); its own is taken
static void testVersions() {
    for (int from = 0; from < 2; from++) {
        for (int to = 0; to < 2; to++) {
            char n[80];
            snprintf(n, sizeof n, "$B of the 680%d0 on the 680%d0", from + 2, to + 2);
            const Model models[] = {Model::M68020, Model::M68EC030};
            if (!Cpu::modelAvailable(Model::M68020)) return;
            Machine m(models[from]);
            m.mem.put(PCODE, 2, 0x2010);
            m.r.a[0] = PDATA;
            m.mem.failAddr = PDATA;
            m.mem.failOnce = true;
            m.go(PCODE);
            m.step();
            check(n, "handler", m.r.pc, HANDLER + 32);
            const Registers r = m.r;
            if (!m.cpu.setModel(models[to])) printf("%s: setModel()\n", n), fails++;
            m.r = r;
            m.go(HANDLER + 32);
            m.step();
            check(n, "PC after RTE", m.r.pc, from == to ? PCODE + 2 : HANDLER + 14 * 16);
        }
    }
}

// Which faults halt (UM30 7-94, 8-8, 12-22)
static void testHalts() {
    static const struct {
        const char* name;
        int what;
        bool halts;
    } CASES[] = {
        {"the stack page invalid in a bus error's processing", 0, true},
        {"a bus error in the table search for that stack page", 1, true},
        {"a bus error on the frame", 2, true},
        {"a bus error on the vector", 3, true},
        {"the handler's first word", 4, true},
        {"the word after the handler's first word, on the next page", 5, false},
        {"the last long word of the frame, in RTE", 6, false},
        {"another long word of the frame, in RTE", 7, true},
        {"the frame of TRAP", 8, false},
        {"the vector of TRAP", 9, false},
        {"the handler's first word of TRAP", 10, false},
    };
    for (const auto& c : CASES) {
        Machine m;
        const bool trap = c.what >= 8;
        m.mem.put(PCODE, 2, trap ? 0x4e41 : 0x2010); // TRAP #1; MOVE.L (A0),D0
        m.r.a[0] = LDATA + 0x4000;
        if (!trap) m.mem.put(TABLE_DATA + 16, 4, 0);
        m.mem.failOnce = true;
        const uint32_t frame = STACK - 92;
        if (c.what <= 1) m.r.ssp = LDATA + 0x6000;
        if (c.what == 0) m.mem.put(TABLE_DATA + 20, 4, 0);
        if (c.what == 1) m.mem.failAddr = TABLE_DATA + 20;
        if (c.what == 2) m.mem.failAddr = frame + 0x20;
        if (c.what == 3) m.mem.failAddr = 8;
        if (c.what == 4) m.mem.failAddr = HANDLER + 32;
        if (c.what == 5) {
            m.mem.put(8, 4, LCODE + 0x1ffe); // NOP, and the next page is invalid
            m.mem.put(TABLE_CODE + 8, 4, 0);
        }
        if (c.what == 8) m.mem.failAddr = STACK - 8;
        if (c.what == 9) m.mem.failAddr = 33 * 4;
        if (c.what == 10) m.mem.failAddr = HANDLER + 33 * 16;
        m.go(LCODE);
        m.step();
        if (c.what == 6 || c.what == 7) {
            check(c.name, "in the handler", m.r.pc, HANDLER + 32);
            m.mem.failAddr = frame + (c.what == 6 ? 0x58 : 0x20);
            m.step();
        }
        check(c.name, "halted", m.cpu.halted(), c.halts);
        if (c.halts) continue;
        if (c.what == 5) {
            check(c.name, "PC", m.r.pc, LCODE + 0x1ffe);
            check(c.name, "SSP", m.r.ssp, frame);
            m.step(); // the NOP; the next opcode is on the invalid page: an ordinary $A
            check(c.name, "PC of the second fault", m.frame(2, 4), LCODE + 0x2000);
            check(c.name, "format word of the second fault", m.frame(6, 2), 0xa008);
        } else {
            check(c.name, "PC", m.r.pc, HANDLER + 32);
            if (trap) { // RTE completes TRAP, whose handler returns
                m.step();
                check(c.name, "PC in the handler of TRAP", m.r.pc, HANDLER + 33 * 16);
                m.step();
                check(c.name, "PC after TRAP", m.r.pc, LCODE + 2);
                check(c.name, "SSP after TRAP", m.r.ssp, STACK);
            }
        }
    }
    for (int part = 0; part < 2; part++) { // RTE of $A: its last long word is checked, then it is loaded
        const char* n = part ? "another long word of a $A frame, in RTE" : "the last long word of a $A frame, in RTE";
        Machine m;
        m.mem.put(PCODE, 2, 0x4ed0); // JMP (A0)
        m.r.a[0] = LCODE + 0x1000;
        m.mem.put(TABLE_CODE + 4, 4, 0);
        m.go(LCODE);
        m.step();
        check(n, "format word", m.frame(6, 2), 0xa008);
        m.mem.failOnce = true;
        m.mem.failAddr = STACK - 32 + (part ? 8 : 28);
        m.step();
        check(n, "halted", m.cpu.halted(), part);
        if (!part) check(n, "SSP, below the frame", m.r.ssp, STACK - 32 - 92);
    }
    for (int low = 0; low < 2; low++) { // $A, and $B of an opcode at 4n + 2
        const char* n = low ? "a bus error on the frame, opcode at 4n + 2" : "a bus error on the frame, opcode at 4n";
        Machine m;
        m.mem.put(PCODE, 2, 0x4ed0); // JMP (A0)
        m.r.a[0] = LCODE + 0x1000 + (low ? 2 : 0);
        m.mem.put(TABLE_CODE + 4, 4, 0);
        m.mem.failAddr = STACK - 8;
        m.mem.failOnce = true;
        m.go(LCODE);
        m.step();
        check(n, "halted", m.cpu.halted(), true);
    }
    for (int second = 0; second < 2; second++) { // reset: the prefetch for the first instruction, both long words
        Machine m;
        m.mem.put(4, 4, PCODE + 2);
        m.mem.failAddr = PCODE + (second ? 4 : 0);
        m.cpu.reset();
        check(second ? "reset, the second long word" : "reset, the first long word", "halted", m.cpu.halted(), true);
    }
}

int main(int argc, char** argv) {
    const bool full = argc > 1 && !strcmp(argv[1], "--full");
    std::vector<Program> programs(PROGRAMS, PROGRAMS + sizeof PROGRAMS / sizeof *PROGRAMS);
    const size_t common = programs.size();
    programs.insert(programs.end(), MMU_PROGRAMS, MMU_PROGRAMS + sizeof MMU_PROGRAMS / sizeof *MMU_PROGRAMS);
    testFrames();
    testThirdFetch();
    testOpcodeStages();
    testOpcodeImages();
    testOpcodeImageOnce();
    testDialogFetch();
    testLastingFetchFaults();
    testDataBehindPrefetch();
    testVersions();
    testHalts();
    int variant = 0;
    for (size_t i = 0; i < programs.size(); i++) {
        for (int m = 0; m < (i < common ? 2 : 1); m++) {
            const int length = 2 * (int)programs[i].code.size();
            for (int codeOff = 0; codeOff <= length; codeOff += 2) {
                for (uint32_t cacr : {0u, 0x3111u}) {
                    for (int v = 0; v < (full ? 8 : 1); v++) {
                        static const uint16_t SRS[] = {0x0000, 0x2700, 0x8000, 0xa700};
                        Setup s;
                        s.model = m ? Model::M68EC030 : Model::M68030;
                        variant++;
                        s.codeOff = codeOff + (m ? 4 : 0);
                        s.dataOff = (variant * 3 + v) & 7;
                        s.sr = SRS[(variant >> 1) & 3];
                        if (programs[i].super) s.sr |= 0x2700;
                        s.cacr = cacr;
                        static const int WIDTHS[] = {32, 16, 32, 8, 32};
                        s.width = WIDTHS[variant % 5];
                        s.newCpu = (variant % 3) == 0;
                        s.emulate = (variant % 7) < 3;
                        Program p = programs[i];
                        const uint32_t a = s.data() + (p.code[0] == 0x2439 ? 0xffe : 0x3900);
                        const size_t at = p.code[0] == 0x2439 ? 1 : p.code[0] == 0xf039 ? 2 : 0; // the address
                        if (at) p.code[at] = (uint16_t)(a >> 16), p.code[at + 1] = (uint16_t)a;
                        sweep(p, s);
                    }
                }
            }
        }
    }
    printf("%ld runs, %ld faults, %ld repaired by the handler itself, %d failures\n", runs, faults, emulated, fails);
    return fails != 0;
}
