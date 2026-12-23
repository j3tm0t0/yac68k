// Runs the tests of SingleStepTests/m68000 (https://github.com/SingleStepTests/m68000) and counts the passes per file.
// The data is not part of the repository. tests/sst/fetch.sh fetches it at the pinned commit (docs/testing.md,
// SingleStepTests/m68000).
//
// Reads v1/*.json.bin directly (the format of decode.py in the data repository; no conversion to JSON).
// Compared in each test: D0-D7, A0-A6, USP, SSP, SR, PC, the two prefetch words, the final RAM and the total cycle
// count (length). A test fails if the CPU writes to an address that is not in the final RAM.
// The bus accesses are counted at two levels, apart from the pass or fail above (compareBus()):
//   order   the same accesses in the same order: direction, address, size, FC and data
//   timing  also the same start cycle of each access and the same total cycle count
// A test that starts with the T bit set runs twice, because the data does not include the trace exception after the
// instruction:
//   1. With T cleared; the result of the instruction alone is compared with the data's final state (withoutT()).
//      This decides pass or fail above
//   2. With T set; compared with the data's final state plus the trace exception (traceExpected()). Counted separately
// A test that takes no trace exception (an address error, an instruction that is not executed) runs once, with T set.
//
// Usage:
//   yac68k_sst_runner [options] <v1 directory | .json.bin file>...
//   --baseline FILE        compare the passes of each file with FILE; fail (exit code 1) if fewer pass or a different
//                          number is compared
//   --write-baseline FILE  write FILE from this run (use it when running the whole directory)
//   --order-baseline FILE, --timing-baseline FILE, --write-order-baseline FILE, --write-timing-baseline FILE
//                          the same for the order / timing pass counts of the bus accesses
//   --fails N              print the differences of the first N failed tests of each file (default 0)
//   --bus-fails N          print the first N runs of each file whose bus accesses differ (default 0);
//                          of the tests with an address error, only those that differ in the order
//   --quiet                print only the totals and the differences from the baseline, not a line per file
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <map>
#include <string>
#include <vector>

#include "yac68k/m68k.h"

namespace {

// The number of files in v1. Keep it equal to SST_FILES in tests/sst/fetch.sh
const size_t SST_FILES = 127;

// ---- Reading .json.bin ----

struct RamWord {
    uint32_t addr;
    uint16_t data;
};

struct State {
    uint32_t d[8];
    uint32_t a[7];
    uint32_t usp, ssp, sr, pc;
    uint32_t prefetch[2];
    std::vector<RamWord> ram;
};

// One bus access. For a byte access in the data, the address comes from UDS / LDS and the value from the half of the
// data bus that is used
struct BusAccess {
    bool write;
    uint8_t size; // 1 or 2
    uint8_t fc;
    uint32_t addr;
    uint16_t data;
    uint32_t start; // cycles since the start of the instruction
};

bool sameAccess(const BusAccess& a, const BusAccess& b) {
    return a.write == b.write && a.size == b.size && a.fc == b.fc && a.addr == b.addr && a.data == b.data;
}

struct Test {
    std::string name;
    State initial, final;
    uint32_t length; // total cycles
    bool addressError; // has "re" / "we" bus cycles (an address error)
    // Without "re" / "we": AS is not asserted (the core does not call the Bus), so they count as 4 idle cycles
    std::vector<BusAccess> bus;
};

class Reader {
public:
    explicit Reader(const std::vector<uint8_t>& b) : buf_(b) {}
    bool ok() const { return ok_; }
    size_t pos() const { return pos_; }
    uint32_t u32() {
        if (!need(4)) return 0;
        uint32_t v = (uint32_t)buf_[pos_] | ((uint32_t)buf_[pos_ + 1] << 8) | ((uint32_t)buf_[pos_ + 2] << 16) |
                     ((uint32_t)buf_[pos_ + 3] << 24);
        pos_ += 4;
        return v;
    }
    uint16_t u16() {
        if (!need(2)) return 0;
        uint16_t v = (uint16_t)(buf_[pos_] | (buf_[pos_ + 1] << 8));
        pos_ += 2;
        return v;
    }
    uint8_t u8() {
        if (!need(1)) return 0;
        return buf_[pos_++];
    }
    std::string str(uint32_t n) {
        if (!need(n)) return std::string();
        std::string s((const char*)&buf_[pos_], n);
        pos_ += n;
        return s;
    }
    void skip(uint32_t n) {
        if (need(n)) pos_ += n;
    }
    void magic(uint32_t want) {
        if (u32() != want) ok_ = false;
    }
    void fail() { ok_ = false; }
    // the byte count, header included, at the start of each record. end() compares it with the length read
    size_t begin() {
        size_t start = pos_;
        len_ = u32();
        return start;
    }
    void end(size_t start, uint32_t len) {
        if (pos_ - start != len) ok_ = false;
    }
    uint32_t len() const { return len_; }

private:
    bool need(size_t n) {
        if (!ok_ || buf_.size() - pos_ < n) {
            ok_ = false;
            return false;
        }
        return true;
    }
    const std::vector<uint8_t>& buf_;
    size_t pos_ = 0;
    uint32_t len_ = 0;
    bool ok_ = true;
};

void readState(Reader& r, State& s) {
    size_t start = r.begin();
    uint32_t len = r.len();
    r.magic(0x01234567);
    for (int i = 0; i < 8; i++) s.d[i] = r.u32();
    for (int i = 0; i < 7; i++) s.a[i] = r.u32();
    s.usp = r.u32();
    s.ssp = r.u32();
    s.sr = r.u32();
    s.pc = r.u32();
    s.prefetch[0] = r.u32();
    s.prefetch[1] = r.u32();
    uint32_t n = r.u32();
    s.ram.clear();
    for (uint32_t i = 0; i < n && r.ok(); i++) {
        RamWord w;
        w.addr = r.u32();
        w.data = r.u16();
        s.ram.push_back(w);
    }
    r.end(start, len);
}

void readTest(Reader& r, Test& t) {
    size_t testStart = r.begin();
    uint32_t testLen = r.len();
    r.magic(0xABC12367);
    size_t start = r.begin();
    uint32_t len = r.len();
    r.magic(0x89ABCDEF);
    t.name = r.str(r.u32());
    r.end(start, len);
    readState(r, t.initial);
    readState(r, t.final);
    start = r.begin();
    len = r.len();
    r.magic(0x456789AB);
    t.length = r.u32();
    uint32_t n = r.u32();
    t.addressError = false;
    t.bus.clear();
    uint32_t cycle = 0;
    for (uint32_t i = 0; i < n && r.ok(); i++) {
        uint8_t kind = r.u8();
        const uint32_t busStart = cycle;
        cycle += r.u32();
        if (kind == 0) continue; // idle
        uint32_t fc = r.u32(), addr = r.u32(), data = r.u32(), uds = r.u32(), lds = r.u32();
        // 1 = write, 2 = read, 4 / 5 = address error read / write.
        // 3 (TAS) is in the format but not in the data (TAS is also split into a read and a write)
        if (kind == 4 || kind == 5) {
            t.addressError = true;
            continue;
        }
        if ((kind != 1 && kind != 2) || cycle - busStart != 4 || fc > 7 || (addr & 1) || addr > 0xffffff || data > 0xffff || uds > 1 ||
            lds > 1 || uds + lds == 0) {
            r.fail(); // an unknown kind or a value out of range
            break;
        }
        BusAccess b;
        b.write = kind == 1;
        b.size = (uint8_t)(uds + lds);
        b.fc = (uint8_t)fc;
        b.addr = uds ? addr : addr + 1;
        b.data = (uint16_t)(b.size == 2 ? data : uds ? data >> 8 : data & 0xff);
        b.start = busStart;
        t.bus.push_back(b);
    }
    if (cycle != t.length) r.fail();
    r.end(start, len);
    r.end(testStart, testLen);
}

bool readFile(const std::string& path, std::vector<uint8_t>& out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    out.clear();
    uint8_t chunk[1 << 16];
    size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) out.insert(out.end(), chunk, chunk + n);
    bool ok = !ferror(f);
    fclose(f);
    return ok;
}

// ---- Memory ----

// 16 MB of flat memory. Clearing all of it for each test is slow, so it remembers the addresses written and sets only
// those back to 0. cpuWrites() gives the addresses the CPU wrote (to fail writes to addresses not in the final RAM).
// The CPU's accesses after startLog() are kept in bus(), in order
class Mem : public m68k::Bus {
public:
    Mem() : m_(new uint8_t[1 << 24]()) {}
    ~Mem() { delete[] m_; }
    uint8_t read8(uint32_t a, int fc) override {
        uint8_t v = m_[a & 0xffffff];
        log(false, 1, a, v, fc);
        return v;
    }
    uint16_t read16(uint32_t a, int fc) override {
        uint32_t i = a & 0xffffff;
        uint16_t v = (uint16_t)((m_[i] << 8) | m_[(i + 1) & 0xffffff]);
        log(false, 2, a, v, fc);
        return v;
    }
    void write8(uint32_t a, uint8_t v, int fc) override {
        log(true, 1, a, v, fc);
        poke(a, v);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        log(true, 2, a, v, fc);
        poke(a, (uint8_t)(v >> 8));
        poke(a + 1, (uint8_t)v);
    }
    // Record the accesses that cpu makes from now on, with the present cpu.cycles() as cycle 0
    void startLog(const m68k::Cpu& cpu) {
        cpu_ = &cpu;
        base_ = cpu.cycles();
        bus_.clear();
    }
    const std::vector<BusAccess>& bus() const { return bus_; }
    // the writes so far are the initial state; later ones count as writes by the CPU
    void markInitial() { initial_ = touched_.size(); }
    size_t cpuWrites() const { return touched_.size() - initial_; }
    uint32_t cpuWrite(size_t i) const { return touched_[initial_ + i]; }
    uint8_t peek(uint32_t a) const { return m_[a & 0xffffff]; }
    void poke(uint32_t a, uint8_t v) {
        a &= 0xffffff;
        m_[a] = v;
        touched_.push_back(a);
    }
    void clear() {
        for (uint32_t a : touched_) m_[a] = 0;
        touched_.clear();
        initial_ = 0;
    }

private:
    void log(bool write, uint8_t size, uint32_t addr, uint16_t data, int fc) {
        // In a callback, cycles() already includes the 4 cycles of this access
        uint32_t start = (uint32_t)(cpu_->cycles() - base_ - 4);
        bus_.push_back(BusAccess{write, size, (uint8_t)fc, addr, data, start});
    }
    const m68k::Cpu* cpu_ = nullptr;
    uint64_t base_ = 0;
    std::vector<BusAccess> bus_;
    uint8_t* m_;
    std::vector<uint32_t> touched_;
    size_t initial_ = 0;
};

// ---- Running and comparing one test ----

struct Diff {
    char text[2048];
    size_t len = 0;
    void add(const char* what, uint32_t got, uint32_t want) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    %s: got %08x, want %08x\n", what, got, want);
    }
    void addCycles(uint32_t got, uint32_t want) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    cycles: got %u, want %u\n", got, want);
    }
    void addHalted(bool got) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    halted: got %d, want %d\n", got, !got);
    }
    void addWrite(uint32_t addr, uint8_t v) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    wrote %02x to %06x (not in the final RAM)\n", v,
                                addr);
    }
};

// The vector number if the instruction ends in exception processing (group 1 / 2), else -1.
// Decided by whether the last 7 bus accesses are those of exception processing: the 3-word frame (PC low, SR, PC
// high) pushed at the final SSP, the 2 vector words read, and the 2 words at the address in the vector
// prefetched
int exceptionVector(const Test& t) {
    if (t.addressError || t.bus.size() < 7) return -1;
    const BusAccess* b = &t.bus[t.bus.size() - 7];
    const uint32_t handler = t.final.pc - 4, vectorAddr = b[3].addr;
    const uint32_t addr[7] = {t.final.ssp + 4, t.final.ssp, t.final.ssp + 2, vectorAddr, vectorAddr + 2,
                              handler, handler + 2};
    for (int i = 0; i < 7; i++)
        if (b[i].write != (i < 3) || b[i].size != 2 || b[i].fc != (i < 5 ? m68k::FC_SUPER_DATA : m68k::FC_SUPER_PROG) ||
            b[i].addr != (addr[i] & 0xffffff))
            return -1;
    if (vectorAddr >= 0x400 || (vectorAddr & 3) || (((uint32_t)b[3].data << 16) | b[4].data) != handler) return -1;
    return (int)(vectorAddr >> 2);
}

// Whether a trace exception follows the instruction (manual 6.3.8).
// Even with T set, there is no trace after an address error (group 0) or an instruction that is not executed (illegal
// instruction 4, privilege violation 8, line A 10, line F 11). There is one after the TRAP, TRAPV, CHK and divide by
// zero exceptions
bool traceFollows(const Test& t) {
    if (!(t.initial.sr & 0x8000) || t.addressError) return false;
    int v = exceptionVector(t);
    return v != 4 && v != 8 && v != 10 && v != 11;
}

void clearBit15(std::vector<RamWord>& ram, uint32_t addr) {
    for (RamWord& w : ram)
        if ((w.addr & 0xfffffe) == (addr & 0xfffffe)) w.data &= 0x7fff;
}

// From a test t that takes a trace exception, makes a test that runs only the instruction, with T cleared.
// The expected values stay the data's final state, except where the T bit of the SR goes:
//   - the SR after the instruction. For ORI / EORI to SR it follows from the immediate. MOVE to SR, RTE and STOP
//     replace the whole SR, so it is not changed for them
//   - the SR stacked by an exception that the instruction takes (TRAP and so on)
//   - the result of MOVE from SR
// The bus accesses that write the last two are adjusted, too
void withoutT(const Test& t, Test& out) {
    out = t;
    out.initial.sr &= 0x7fff;
    const uint32_t op = t.initial.prefetch[0], imm = t.initial.prefetch[1];
    if (op == 0x007c) // ORI to SR
        out.final.sr = (t.final.sr & 0x7fff) | (imm & 0x8000);
    else if (op == 0x0a7c) // EORI to SR
        out.final.sr ^= 0x8000;
    else if ((op & 0xffc0) != 0x46c0 && op != 0x4e73 && op != 0x4e72) // other than MOVE to SR, RTE, STOP
        out.final.sr &= 0x7fff;
    if (exceptionVector(t) >= 0) {
        clearBit15(out.final.ram, t.final.ssp);
        out.bus[out.bus.size() - 6].data &= 0x7fff;
    }
    if ((op & 0xffc0) == 0x40c0) { // MOVE from SR
        if ((op & 0x38) == 0)
            out.final.d[op & 7] &= ~0x8000u;
        else
            for (BusAccess& b : out.bus)
                if (b.write) {
                    clearBit15(out.final.ram, b.addr);
                    b.data &= 0x7fff;
                }
    }
}

// The expected values of a test that takes a trace exception, run with T set: the data's final state plus the trace
// exception (34 cycles).
//   - The stacked SR is the SR after the instruction, the stacked PC the next instruction (the data's PC - 4; for
//     STOP the data's PC is the next instruction). If the instruction took an exception, the SR and PC after that
//     processing (the start of the handler)
//   - The frame goes on the supervisor stack, then the CPU jumps through vector 9 (0x24) and prefetches 2 words
//   - If the SSP after the instruction is odd, pushing the frame takes an address error. Pushing the address error
//     frame to the same odd SSP also fails: a double fault, and the CPU halts. Only checks that the CPU halted and
//     that D0-D7, A0-A6, USP and memory are unchanged since the instruction (HALT)
//   - The bus accesses of the trace exception have the order of the other exceptions in the data (TRAP etc.). In a
//     double fault, the accesses to odd addresses do not reach the Bus, so only those of the instruction remain
// Writes the expected values to want / length / bus
enum class Expect { FULL, HALT };
Expect traceExpected(const Test& t, State& want, uint32_t& length, std::vector<BusAccess>& bus) {
    want = t.final;
    length = t.length;
    bus = t.bus;
    if (t.final.ssp & 1) return Expect::HALT;
    // memory after the instruction: final over initial (0 at addresses in neither, as in Mem)
    std::map<uint32_t, uint16_t> words;
    for (const RamWord& w : t.initial.ram) words[w.addr & 0xfffffe] = w.data;
    for (const RamWord& w : t.final.ram) words[w.addr & 0xfffffe] = w.data;
    auto word = [&](uint32_t a) -> uint32_t {
        auto it = words.find(a & 0xfffffe);
        return it == words.end() ? 0 : it->second;
    };
    bool stop = t.initial.prefetch[0] == 0x4e72;
    uint32_t pc = stop ? t.final.pc : t.final.pc - 4;
    uint32_t sp = t.final.ssp - 6;
    uint16_t frame[3] = {(uint16_t)t.final.sr, (uint16_t)(pc >> 16), (uint16_t)pc};
    for (int k = 0; k < 3; k++) {
        uint32_t a = (sp + 2 * k) & 0xfffffe;
        words[a] = frame[k];
        bool found = false;
        for (RamWord& w : want.ram)
            if ((w.addr & 0xfffffe) == a) {
                w.data = frame[k];
                found = true;
            }
        if (!found) want.ram.push_back(RamWord{a, frame[k]});
    }
    want.ssp = sp;
    want.sr = (t.final.sr | 0x2000) & 0x7fff;
    uint32_t handler = (word(9 * 4) << 16) | word(9 * 4 + 2);
    want.pc = handler + 4;
    want.prefetch[0] = word(handler);
    want.prefetch[1] = word(handler + 2);
    // idle 4, PC low, SR, PC high, two vector words, first word of the handler, idle 2, second word
    auto access = [&](bool write, int fc, uint32_t addr, uint32_t data, uint32_t at) {
        bus.push_back(BusAccess{write, 2, (uint8_t)fc, addr & 0xffffff, (uint16_t)data, t.length + at});
    };
    access(true, m68k::FC_SUPER_DATA, sp + 4, pc, 4);
    access(true, m68k::FC_SUPER_DATA, sp, t.final.sr, 8);
    access(true, m68k::FC_SUPER_DATA, sp + 2, pc >> 16, 12);
    access(false, m68k::FC_SUPER_DATA, 9 * 4, handler >> 16, 16);
    access(false, m68k::FC_SUPER_DATA, 9 * 4 + 2, handler, 20);
    access(false, m68k::FC_SUPER_PROG, handler, word(handler), 24);
    access(false, m68k::FC_SUPER_PROG, handler + 2, word(handler + 2), 30);
    length += 34;
    return Expect::FULL;
}

// Result of comparing the bus accesses. TIMING passes both levels, ORDER only the order
enum class BusMatch {
    TIMING,    // same order, start cycles and total cycle count (the total is not compared after a double fault)
    ORDER,     // same order, different cycles
    REORDERED, // the same accesses in a different order
    DIFFERENT, // different accesses
};

BusMatch compareBus(const std::vector<BusAccess>& got, uint32_t gotLength, const std::vector<BusAccess>& want,
                    uint32_t wantLength, Expect expect) {
    if (got.size() != want.size()) return BusMatch::DIFFERENT;
    bool order = true, timing = gotLength == wantLength || expect == Expect::HALT;
    for (size_t i = 0; i < got.size(); i++) {
        if (!sameAccess(got[i], want[i])) order = false;
        if (got[i].start != want[i].start) timing = false;
    }
    if (order) return timing ? BusMatch::TIMING : BusMatch::ORDER;
    // Compare without the order (each element of want is used once)
    std::vector<bool> used(want.size(), false);
    for (const BusAccess& g : got) {
        size_t i = 0;
        while (i < want.size() && (used[i] || !sameAccess(g, want[i]))) i++;
        if (i == want.size()) return BusMatch::DIFFERENT;
        used[i] = true;
    }
    return BusMatch::REORDERED;
}

// One line of "start cycle:direction.size[FC address]=data", ending with the total cycle count
void printBus(const char* label, const std::vector<BusAccess>& bus, uint32_t length) {
    printf("    %s", label);
    for (const BusAccess& b : bus)
        printf(" %u:%s[%d %06x]=%0*x", b.start, b.write ? (b.size == 2 ? "w.w" : "w.b") : (b.size == 2 ? "r.w" : "r.b"),
               b.fc, b.addr, b.size * 2, b.data);
    printf(" %u:end\n", length);
}

// Runs one step() from t.initial and compares with want / length. true if it passes. Writes the differences to
// diff, if given.
// The result does not include the bus accesses (the caller passes cycles and mem.bus() to compareBus())
bool runTest(m68k::Cpu& cpu, Mem& mem, const Test& t, const State& want, uint32_t length, Expect expect, uint32_t& cycles,
             Diff* diff) {
    mem.clear();
    for (const RamWord& w : t.initial.ram) {
        mem.poke(w.addr, (uint8_t)(w.data >> 8));
        mem.poke(w.addr | 1, (uint8_t)w.data);
    }
    mem.markInitial();
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = t.initial.d[i];
    for (int i = 0; i < 7; i++) r.a[i] = t.initial.a[i];
    r.usp = t.initial.usp;
    r.ssp = t.initial.ssp;
    r.sr = (uint16_t)t.initial.sr;
    // the data's PC is the next prefetch address (MAME's m_au), 4 bytes after the instruction to execute
    r.pc = t.initial.pc - 4;
    r.prefetch[0] = (uint16_t)t.initial.prefetch[0];
    r.prefetch[1] = (uint16_t)t.initial.prefetch[1];
    cpu.setRegisters(r);
    cpu.setIPL(0);
    mem.startLog(cpu);
    cycles = (uint32_t)cpu.step();
    cpu.getRegisters(r);

    bool pass = true;
    auto cmp = [&](const char* what, uint32_t got, uint32_t want) {
        if (got == want) return;
        pass = false;
        if (diff) diff->add(what, got, want);
    };
    static const char* const dn[8] = {"d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"};
    static const char* const an[7] = {"a0", "a1", "a2", "a3", "a4", "a5", "a6"};
    for (int i = 0; i < 8; i++) cmp(dn[i], r.d[i], want.d[i]);
    for (int i = 0; i < 7; i++) cmp(an[i], r.a[i], want.a[i]);
    cmp("usp", r.usp, want.usp);
    const bool halt = expect == Expect::HALT;
    if (cpu.halted() != halt) {
        pass = false;
        if (diff) diff->addHalted(cpu.halted());
    }
    if (!halt) {
        cmp("ssp", r.ssp, want.ssp);
        cmp("sr", r.sr, want.sr);
        cmp("pc", r.pc + 4, want.pc);
        cmp("prefetch[0]", r.prefetch[0], want.prefetch[0]);
        cmp("prefetch[1]", r.prefetch[1], want.prefetch[1]);
        if (cycles != length) {
            pass = false;
            if (diff) diff->addCycles(cycles, length);
        }
    }
    for (const RamWord& w : want.ram) {
        uint32_t got = (uint32_t)((mem.peek(w.addr) << 8) | mem.peek(w.addr | 1));
        char what[32];
        snprintf(what, sizeof what, "ram[%06x]", w.addr & 0xffffff);
        cmp(what, got, w.data);
    }
    // writes to addresses not in the final RAM (not written in the data)
    for (size_t i = 0; i < mem.cpuWrites(); i++) {
        uint32_t a = mem.cpuWrite(i);
        bool listed = false;
        for (const RamWord& w : want.ram)
            if ((w.addr & 0xfffffe) == (a & 0xfffffe)) listed = true;
        if (!listed) {
            pass = false;
            if (diff) diff->addWrite(a, mem.peek(a));
        }
    }
    return pass;
}

// ---- Totals per file ----

// The three levels with their own pass counts and baselines
enum Level { STATE, ORDER, TIMING, LEVELS };
struct LevelInfo {
    const char* name; // for messages
    const char* baselineOption;
    const char* writeOption;
};
const LevelInfo LEVEL_INFO[LEVELS] = {
    {"state", "--baseline", "--write-baseline"},
    {"bus order", "--order-baseline", "--write-order-baseline"},
    {"bus timing", "--timing-baseline", "--write-timing-baseline"},
};

// The levels that one run passed
struct Passed {
    bool at[LEVELS];
};

struct FileResult {
    std::string name; // "ABCD" and so on (without .json.bin)
    // the instruction alone (the data's final state). All tests
    uint32_t compared = 0, pass[LEVELS] = {}; // pass includes addrErrPass
    uint32_t addrErr = 0, addrErrPass[LEVELS] = {};
    uint32_t reordered = 0, different = 0; // tests without an address error that differ in the order
    // with the trace exception added. traceHalt: those of them that halt in a double fault
    uint32_t trace = 0, tracePass[LEVELS] = {}, traceHalt = 0, traceHaltPass = 0;
    bool error = false;
};

std::string baseName(const std::string& path) {
    size_t slash = path.find_last_of('/');
    std::string n = slash == std::string::npos ? path : path.substr(slash + 1);
    const std::string suffix = ".json.bin";
    if (n.size() > suffix.size() && n.compare(n.size() - suffix.size(), suffix.size(), suffix) == 0)
        n.resize(n.size() - suffix.size());
    return n;
}

FileResult runFile(m68k::Cpu& cpu, Mem& mem, const std::string& path, int showFails, int showBusFails) {
    FileResult res;
    res.name = baseName(path);
    std::vector<uint8_t> buf;
    if (!readFile(path, buf)) {
        fprintf(stderr, "%s: cannot read\n", path.c_str());
        res.error = true;
        return res;
    }
    Reader r(buf);
    r.magic(0x1A3F5D71);
    uint32_t n = r.u32();
    if (!r.ok() || n == 0) {
        fprintf(stderr, "%s: not a SingleStepTests .json.bin file\n", path.c_str());
        res.error = true;
        return res;
    }
    Test t, noT;
    int shown = 0, busShown = 0;
    for (uint32_t i = 0; i < n; i++) {
        readTest(r, t);
        if (!r.ok()) {
            fprintf(stderr, "%s: bad data in test %u\n", path.c_str(), i);
            res.error = true;
            return res;
        }
        BusMatch match = BusMatch::DIFFERENT;
        auto run = [&](const Test& test, const State& want, uint32_t length, const std::vector<BusAccess>& bus,
                       Expect expect, const char* note) {
            Diff d;
            uint32_t cycles;
            Passed p;
            p.at[STATE] = runTest(cpu, mem, test, want, length, expect, cycles, shown < showFails ? &d : nullptr);
            if (!p.at[STATE] && shown < showFails) {
                shown++;
                printf("  FAIL %s: %s%s%s\n%.*s", res.name.c_str(), t.name.c_str(),
                       t.addressError ? " (address error)" : "", note, (int)d.len, d.text);
            }
            match = compareBus(mem.bus(), cycles, bus, length, expect);
            p.at[TIMING] = match == BusMatch::TIMING;
            p.at[ORDER] = p.at[TIMING] || match == BusMatch::ORDER;
            if (!(t.addressError ? p.at[ORDER] : p.at[TIMING]) && busShown < showBusFails) {
                busShown++;
                printf("  BUS %s %s: %s%s%s\n", p.at[ORDER] ? "TIMING" : "ORDER", res.name.c_str(), t.name.c_str(),
                       t.addressError ? " (address error)" : "", note);
                printBus("got ", mem.bus(), cycles);
                printBus("want", bus, length);
            }
            return p;
        };
        const bool trace = traceFollows(t);
        res.compared++;
        if (t.addressError) res.addrErr++;
        Passed p;
        if (trace) {
            withoutT(t, noT);
            p = run(noT, noT.final, noT.length, noT.bus, Expect::FULL, " (T bit cleared)");
        } else {
            p = run(t, t.final, t.length, t.bus, Expect::FULL, "");
        }
        for (int l = 0; l < LEVELS; l++) {
            res.pass[l] += p.at[l];
            if (t.addressError) res.addrErrPass[l] += p.at[l];
        }
        if (!t.addressError) {
            if (match == BusMatch::REORDERED) res.reordered++;
            if (match == BusMatch::DIFFERENT) res.different++;
        }
        if (trace) {
            State want;
            uint32_t length;
            std::vector<BusAccess> bus;
            Expect expect = traceExpected(t, want, length, bus);
            p = run(t, want, length, bus, expect, " (with the trace exception)");
            res.trace++;
            for (int l = 0; l < LEVELS; l++) res.tracePass[l] += p.at[l];
            if (expect == Expect::HALT) {
                res.traceHalt++;
                res.traceHaltPass += p.at[STATE];
            }
        }
    }
    if (r.pos() != buf.size()) {
        fprintf(stderr, "%s: %zu bytes after the last test\n", path.c_str(), buf.size() - r.pos());
        res.error = true;
    }
    return res;
}

// ---- Baselines ----

// One line per file: <file> <pass> <compared> <addr-err pass> <addr-err compared> <trace pass> <trace compared>
// The passes of the tests with and without an address error, and of the runs with the trace exception, are compared
// separately (so that a rise in one does not hide a drop in another)
struct BaselineEntry {
    std::string name;
    uint32_t pass, compared, aePass, aeCompared, tracePass, traceCompared;
    bool seen;
};

// Reads a decimal number (up to 9 digits) after blanks, and advances p
bool parseCount(char*& p, uint32_t& v) {
    if (*p != ' ' && *p != '\t') return false;
    while (*p == ' ' || *p == '\t') p++;
    int digits = 0;
    v = 0;
    while (*p >= '0' && *p <= '9' && digits < 10) v = v * 10 + (uint32_t)(*p++ - '0'), digits++;
    return digits > 0 && digits <= 9;
}

bool readBaseline(const std::string& path, std::vector<BaselineEntry>& out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        fprintf(stderr, "%s: cannot read\n", path.c_str());
        return false;
    }
    char line[512];
    int lineNo = 0;
    bool ok = true;
    while (fgets(line, sizeof line, f)) {
        lineNo++;
        if (!strchr(line, '\n') && !feof(f)) {
            fprintf(stderr, "%s:%d: line too long\n", path.c_str(), lineNo);
            ok = false;
            break;
        }
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '#' || *p == '\n' || *p == '\r' || *p == 0) continue;
        char name[256];
        uint32_t v[6] = {0, 0, 0, 0, 0, 0};
        int nameLen = 0;
        bool good = sscanf(p, "%255s%n", name, &nameLen) == 1;
        p += nameLen;
        for (int i = 0; i < 6 && good; i++) good = parseCount(p, v[i]);
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        const uint32_t pass = v[0], compared = v[1], aePass = v[2], aeCompared = v[3];
        const uint32_t tracePass = v[4], traceCompared = v[5];
        if (!good || *p != 0 || pass > compared || aePass > aeCompared || aePass > pass || aeCompared > compared ||
            pass - aePass > compared - aeCompared || tracePass > traceCompared) {
            fprintf(stderr,
                    "%s:%d: expected \"<file> <pass> <compared> <addr-err pass> <addr-err compared> <trace pass> "
                    "<trace compared>\"\n",
                    path.c_str(), lineNo);
            ok = false;
            continue;
        }
        for (const BaselineEntry& e : out)
            if (e.name == name) {
                fprintf(stderr, "%s:%d: %s appears twice\n", path.c_str(), lineNo, name);
                ok = false;
            }
        out.push_back(BaselineEntry{name, pass, compared, aePass, aeCompared, tracePass, traceCompared, false});
    }
    if (ferror(f)) {
        fprintf(stderr, "%s: read error\n", path.c_str());
        ok = false;
    }
    fclose(f);
    return ok;
}

// Writes a temporary file, then renames it (the old baseline stays if something fails)
bool writeBaseline(const std::string& path, const std::vector<FileResult>& results, Level level) {
    std::string tmp = path + ".XXXXXX";
    int fd = mkstemp(&tmp[0]);
    if (fd >= 0) fchmod(fd, 0644); // mkstemp creates it with 0600
    FILE* f = fd < 0 ? nullptr : fdopen(fd, "w");
    if (!f) {
        if (fd >= 0) close(fd);
        fprintf(stderr, "%s: cannot write\n", tmp.c_str());
        if (fd >= 0) remove(tmp.c_str());
        return false;
    }
    static const char* const what[LEVELS] = {
        "", "Bus accesses in the same order (kind, address, size, function code, data).\n# ",
        "Bus accesses in the same order and at the same cycles.\n# "};
    fprintf(f,
            "# %sPass counts of yac68k against SingleStepTests/m68000 (commit in tests/sst/fetch.sh), one line per file:\n"
            "# <file> <pass> <compared> <pass with an address error> <compared with an address error>\n"
            "# <pass with the trace exception> <compared with the trace exception>.\n"
            "# The sst test fails when the pass count of the tests with or without an address error, or with the trace\n"
            "# exception, drops below this, or a compared count differs. Regenerate it with yac68k_sst_runner\n"
            "# %s (README, Tests).\n",
            what[level], LEVEL_INFO[level].writeOption);
    for (const FileResult& r : results)
        fprintf(f, "%s %u %u %u %u %u %u\n", r.name.c_str(), r.pass[level], r.compared, r.addrErrPass[level], r.addrErr,
                r.tracePass[level], r.trace);
    bool ok = !ferror(f);
    ok = fclose(f) == 0 && ok;
    if (ok && rename(tmp.c_str(), path.c_str()) != 0) ok = false;
    if (!ok) {
        fprintf(stderr, "%s: write failed\n", path.c_str());
        remove(tmp.c_str());
    }
    return ok;
}

bool isDir(const std::string& path) {
    DIR* d = opendir(path.c_str());
    if (!d) return false;
    closedir(d);
    return true;
}

bool listDir(const std::string& dir, std::vector<std::string>& out) {
    DIR* d = opendir(dir.c_str());
    if (!d) return false;
    std::vector<std::string> names;
    while (struct dirent* e = readdir(d)) {
        std::string n = e->d_name;
        if (n.size() > 9 && n.compare(n.size() - 9, 9, ".json.bin") == 0) names.push_back(n);
    }
    closedir(d);
    std::sort(names.begin(), names.end());
    for (const std::string& n : names) out.push_back(dir + "/" + n);
    return true;
}

double percent(uint32_t a, uint32_t b) { return b ? 100.0 * a / b : 0.0; }

// Compare the pass counts of r with the baseline and print the differences. False if one is lower or a compared count
// differs
bool checkBaseline(const FileResult& r, Level level, BaselineEntry* b) {
    const char* what = LEVEL_INFO[level].name;
    if (!b) {
        printf("REGRESSION %s (%s): not in the baseline\n", r.name.c_str(), what);
        return false;
    }
    b->seen = true;
    const uint32_t aePass = r.addrErrPass[level], tracePass = r.tracePass[level];
    const uint32_t noAePass = r.pass[level] - aePass, bNoAePass = b->pass - b->aePass;
    if (r.compared != b->compared || r.addrErr != b->aeCompared || r.trace != b->traceCompared) {
        printf("REGRESSION %s (%s): compared %u tests (%u with an address error) and %u with the trace exception, "
               "the baseline has %u (%u) and %u\n",
               r.name.c_str(), what, r.compared, r.addrErr, r.trace, b->compared, b->aeCompared, b->traceCompared);
        return false;
    }
    const bool below = noAePass < bNoAePass || aePass < b->aePass || tracePass < b->tracePass;
    const bool above = noAePass > bNoAePass || aePass > b->aePass || tracePass > b->tracePass;
    if (below || above)
        printf("%s %s (%s): %u pass without and %u with an address error, %u with the trace exception, "
               "the baseline has %u, %u and %u%s\n",
               below ? "REGRESSION" : "IMPROVED", r.name.c_str(), what, noAePass, aePass, tracePass, bNoAePass,
               b->aePass, b->tracePass, below ? "" : " (update the baseline)");
    return !below;
}

// If a baseline exists, writes only if it lists the same set of files (so that other data does not overwrite it).
// After changing the commit of the data, delete the baselines first
bool canReplaceBaseline(const std::string& path, const std::vector<std::string>& files) {
    FILE* exists = fopen(path.c_str(), "rb");
    if (!exists) return true;
    fclose(exists);
    std::vector<BaselineEntry> old;
    if (!readBaseline(path, old)) return false;
    bool same = old.size() == files.size();
    for (const std::string& file : files) {
        bool found = false;
        for (const BaselineEntry& e : old)
            if (e.name == baseName(file)) found = true;
        same = same && found;
    }
    if (!same)
        fprintf(stderr, "%s: the files differ from the existing baseline; remove it first to start a new one\n",
                path.c_str());
    return same;
}

// The table of the bus accesses: order / timing pass counts of the tests without and with an address error and of the
// runs with the trace exception
void printBusTable(const std::vector<FileResult>& results, const FileResult& total, bool quiet) {
    auto row = [](const FileResult& r) {
        uint32_t noAe = r.compared - r.addrErr;
        uint32_t order = r.pass[ORDER] - r.addrErrPass[ORDER], timing = r.pass[TIMING] - r.addrErrPass[TIMING];
        printf("%-13s %8u %7u %5.1f%% %7u %5.1f%% %9u %9u | %7u %7u %7u | %7u %7u %7u\n", r.name.c_str(), noAe, order,
               percent(order, noAe), timing, percent(timing, noAe), r.reordered, r.different, r.addrErr,
               r.addrErrPass[ORDER], r.addrErrPass[TIMING], r.trace, r.tracePass[ORDER], r.tracePass[TIMING]);
    };
    printf("\nbus accesses (order: the same accesses in the same order; timing: also at the same cycles)\n");
    printf("%-13s %58s | %-23s | %s\n", "", "", "with an address error", "with the trace exception");
    printf("%-13s %8s %14s %14s %9s %9s | %7s %7s %7s | %7s %7s %7s\n", "file", "compared", "order", "timing",
           "reordered", "different", "tests", "order", "timing", "runs", "order", "timing");
    if (!quiet)
        for (const FileResult& r : results) row(r);
    row(total);
}

int usage() {
    fprintf(stderr,
            "usage: yac68k_sst_runner [--baseline FILE] [--order-baseline FILE] [--timing-baseline FILE]\n"
            "                         [--write-baseline FILE] [--write-order-baseline FILE]\n"
            "                         [--write-timing-baseline FILE] [--fails N] [--bus-fails N] [--quiet]\n"
            "                         <v1 directory | file.json.bin>...\n");
    return 2;
}

} // namespace

int main(int argc, char** argv) {
    std::string baselinePath[LEVELS], writePath[LEVELS];
    int showFails = 0, showBusFails = 0;
    bool quiet = false;
    int dirs = 0, plainFiles = 0;
    std::vector<std::string> files;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        std::string* pathOption = nullptr;
        for (int l = 0; l < LEVELS; l++) {
            if (a == LEVEL_INFO[l].baselineOption) pathOption = &baselinePath[l];
            if (a == LEVEL_INFO[l].writeOption) pathOption = &writePath[l];
        }
        if (pathOption && i + 1 < argc) *pathOption = argv[++i];
        else if (a == "--fails" && i + 1 < argc) showFails = atoi(argv[++i]);
        else if (a == "--bus-fails" && i + 1 < argc) showBusFails = atoi(argv[++i]);
        else if (a == "--quiet") quiet = true;
        else if (!a.empty() && a[0] == '-') return usage();
        else if (isDir(a)) {
            dirs++;
            size_t before = files.size();
            listDir(a, files);
            if (files.size() == before) {
                fprintf(stderr, "%s: no .json.bin files\n", a.c_str());
                return 2;
            }
        } else {
            plainFiles++;
            files.push_back(a);
        }
    }
    if (files.empty()) return usage();
    for (size_t i = 0; i < files.size(); i++)
        for (size_t j = i + 1; j < files.size(); j++)
            if (baseName(files[i]) == baseName(files[j])) {
                fprintf(stderr, "%s and %s: the same test file twice\n", files[i].c_str(), files[j].c_str());
                return 2;
            }
    // when run on exactly one directory (the whole v1, whose file count fetch.sh checked)
    const bool wholeDir = dirs == 1 && plainFiles == 0;
    for (int l = 0; l < LEVELS; l++)
        for (int m = l + 1; m < LEVELS; m++)
            if (!writePath[l].empty() && writePath[l] == writePath[m]) {
                fprintf(stderr, "%s and %s: the same file\n", LEVEL_INFO[l].writeOption, LEVEL_INFO[m].writeOption);
                return 2;
            }
    std::vector<BaselineEntry> baseline[LEVELS];
    for (int l = 0; l < LEVELS; l++) {
        if (!writePath[l].empty() && (!wholeDir || files.size() != SST_FILES)) {
            // writing from some files only would drop the lines of the others
            fprintf(stderr, "%s needs exactly one argument, the whole v1 directory (%zu files, found %zu)\n",
                    LEVEL_INFO[l].writeOption, SST_FILES, files.size());
            return 2;
        }
        if (!baselinePath[l].empty() && !readBaseline(baselinePath[l], baseline[l])) return 2;
        if (!writePath[l].empty() && !canReplaceBaseline(writePath[l], files)) return 2;
    }

    static Mem mem;
    m68k::Cpu cpu(&mem);
    std::vector<FileResult> results;
    bool error = false;
    FileResult total;
    total.name = "total";
    if (!quiet) printf("%-13s %8s %7s %8s %8s %7s %8s\n", "file", "compared", "pass", "addr-err", "baseline",
                       "trace", "pass");
    bool regress[LEVELS] = {};
    for (const std::string& path : files) {
        FileResult r = runFile(cpu, mem, path, showFails, showBusFails);
        error |= r.error;
        results.push_back(r);
        total.trace += r.trace;
        total.traceHalt += r.traceHalt;
        total.traceHaltPass += r.traceHaltPass;
        total.compared += r.compared;
        total.addrErr += r.addrErr;
        total.reordered += r.reordered;
        total.different += r.different;

        char base[32] = "-";
        for (int l = 0; l < LEVELS; l++) {
            total.pass[l] += r.pass[l];
            total.addrErrPass[l] += r.addrErrPass[l];
            total.tracePass[l] += r.tracePass[l];
            if (baselinePath[l].empty()) continue;
            BaselineEntry* b = nullptr;
            for (BaselineEntry& e : baseline[l])
                if (e.name == r.name) b = &e;
            if (b && l == STATE) snprintf(base, sizeof base, "%u", b->pass);
            if (!checkBaseline(r, (Level)l, b)) regress[l] = true;
        }
        if (!quiet)
            printf("%-13s %8u %7u %8u %8s %7u %8u\n", r.name.c_str(), r.compared, r.pass[STATE], r.addrErr, base,
                   r.trace, r.tracePass[STATE]);
    }
    // for the whole directory, a file in the baseline that did not run is also a failure
    if (wholeDir)
        for (int l = 0; l < LEVELS; l++)
            for (const BaselineEntry& e : baseline[l])
                if (!e.seen) {
                    printf("REGRESSION %s (%s): in the baseline but not run\n", e.name.c_str(), LEVEL_INFO[l].name);
                    regress[l] = true;
                }

    uint32_t pass = total.pass[STATE], addrErrPass = total.addrErrPass[STATE];
    uint32_t noAe = total.compared - total.addrErr, noAePass = pass - addrErrPass;
    printf("\nfiles: %zu\ncompared: %u, pass: %u (%.1f%%)\n", results.size(), total.compared, pass, percent(pass, total.compared));
    printf("  with an address error: %u, pass: %u (%.1f%%)\n", total.addrErr, addrErrPass,
           percent(addrErrPass, total.addrErr));
    printf("  without an address error: %u, pass: %u (%.1f%%)\n", noAe, noAePass, percent(noAePass, noAe));
    printf("run again with the trace exception (T bit set): %u, pass: %u (%.1f%%)\n", total.trace, total.tracePass[STATE],
           percent(total.tracePass[STATE], total.trace));
    printf("  odd SSP, only the double fault checked: %u, pass: %u (%.1f%%)\n", total.traceHalt, total.traceHaltPass,
           percent(total.traceHaltPass, total.traceHalt));
    printBusTable(results, total, quiet);
    // The last line: whether every state comparison above passed (the bus table is not included; the odd SSP cases are
    // part of the trace run)
    uint32_t stateFailed = (total.compared - pass) + (total.trace - total.tracePass[STATE]);
    char last[128];
    if (stateFailed == 0)
        snprintf(last, sizeof last,
                 "ALL PASS (final state): every test, also with the trace exception; bus accesses: see the table");
    else
        snprintf(last, sizeof last, "NOT ALL PASS (final state): wrong in tests or trace runs: %u", stateFailed);

    for (int l = 0; l < LEVELS; l++)
        if (!writePath[l].empty() && !error && !writeBaseline(writePath[l], results, (Level)l)) error = true;
    if (error) return 2;
    bool failed = false, checked = false;
    for (int l = 0; l < LEVELS; l++) {
        if (baselinePath[l].empty()) continue;
        checked = true;
        if (!regress[l]) continue;
        printf("FAILED: %s below the baseline (%s)\n", LEVEL_INFO[l].name, baselinePath[l].c_str());
        failed = true;
    }
    if (!failed && checked) printf("OK: no file below the baseline\n");
    printf("%s\n", last);
    return failed ? 1 : 0;
}
