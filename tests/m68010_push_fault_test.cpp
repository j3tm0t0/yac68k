// A push to -(A7) on the MC68010 that the bus error handler finishes, and then a second fault in the
// same instruction. The first fault is on a write of the push (each in turn); the handler does that write itself and
// sets RR (68010 UM 6.3.9.2: RR = 1, the software has done the cycle) or clears DF (MC68020 UM 6-25: the remaining
// bytes from the data output buffer, +$18, at the fault address), then RTE. A later bus cycle of the same instruction
// (the rest of the push, a fetch at a JSR / BSR target, ...) faults again; that handler is a plain RTE. The frame of
// the second fault must not go over what the instruction pushes (#125: the frame goes below the start SSP minus the
// bytes pushed by the instruction, modulo 2^32), so the instruction ends as without the faults: the registers and the
// pushed bytes. SSP at $8000, $00000000 (the push wraps to $FFFFFFFC), $01000000 and $00000004.
// It runs the 68010 only. The code for the 68EC020 (clearing DF) is kept for when its bus fault frames come (M10.8).
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <utility>
#include <vector>

#include "yac68k/m68k.h"

namespace {

int failures = 0;
const uint32_t CODE = 0x1000, HANDLER = 0x2000, VBR = 0x4000, TARGET = 0x1040;

class Bus24 : public m68k::Bus {
public:
    std::vector<uint8_t> m = std::vector<uint8_t>(1u << 24);
    m68k::Cpu* cpu = nullptr;
    struct Call {
        bool write;
        uint32_t addr;
        int size, fc;
        uint32_t value;
    };
    std::vector<Call> log;
    std::vector<std::pair<uint32_t, uint8_t> > journal; // (A23-A0, old byte) of each byte written
    long failAt = -1;                                     // the call with this index in log fails
    uint32_t get(uint32_t a, int n) const {
        uint32_t v = 0;
        for (int i = 0; i < n; i++) v = v << 8 | m[(a + (uint32_t)i) & 0xffffff];
        return v;
    }
    void put(uint32_t a, int n, uint32_t v) {
        for (int i = 0; i < n; i++) m[(a + (uint32_t)i) & 0xffffff] = (uint8_t)(v >> (8 * (n - 1 - i)));
    }
    void note(bool write, uint32_t a, int n, int fc, uint32_t v) {
        log.push_back(Call{write, a, n, fc, v});
        if ((long)log.size() - 1 == failAt) {
            failAt = -1;
            cpu->busError(a, write, fc);
        }
    }
    uint32_t in(uint32_t a, int n, int fc) {
        const uint32_t v = get(a, n);
        note(false, a, n, fc, v);
        return v;
    }
    void out(uint32_t a, int n, uint32_t v, int fc) {
        note(true, a, n, fc, v);
        for (int i = 0; i < n; i++) journal.push_back(std::make_pair((a + (uint32_t)i) & 0xffffff,
                                                                     m[(a + (uint32_t)i) & 0xffffff]));
        put(a, n, v);
    }
    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)in(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)in(a, 2, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { out(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { out(a, 2, v, fc); }
    uint32_t read32(uint32_t a, int fc) override { return in(a, 4, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { out(a, 4, v, fc); }
};

Bus24 bus;
m68k::Cpu cpu(&bus);

struct Case {
    const char* name;
    uint16_t code[2];
    int pushed; // bytes
};

bool check(const char* name, const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got $%lx, want $%lx\n", name, what, got, want);
    return false;
}

void setup(const Case& c, uint32_t ssp) {
    for (size_t i = bus.journal.size(); i-- > 0;) bus.m[bus.journal[i].first] = bus.journal[i].second;
    bus.journal.clear();
    bus.log.clear();
    for (uint32_t a = CODE; a < CODE + 0x80; a += 2) bus.put(a, 2, 0x4e71);
    bus.put(CODE, 2, c.code[0]);
    bus.put(CODE + 2, 2, c.code[1]);
    bus.put(HANDLER, 2, 0x4e73);
    for (int v = 2; v < 4; v++) bus.put(VBR + 4 * (uint32_t)v, 4, HANDLER);
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = 0x10203040u * (uint32_t)(i + 1);
    for (int i = 0; i < 7; i++) r.a[i] = 0x00005000 + 0x100 * (uint32_t)i;
    r.a[0] = TARGET;
    r.usp = 0x6000;
    r.ssp = ssp;
    r.sr = 0x2700;
    r.pc = CODE;
    r.prefetch[0] = c.code[0];
    r.prefetch[1] = c.code[1];
    cpu.setRegisters(r);
    m68k::ControlRegisters cr;
    cpu.getControlRegisters(cr);
    cr.vbr = VBR;
    if (cpu.model() != m68k::Model::M68010) cr.isp = ssp;
    if (!cpu.setControlRegisters(cr)) check(c.name, "setControlRegisters()", 0, 1);
}

bool sameRegs(const m68k::Registers& a, const m68k::Registers& b) {
    for (int i = 0; i < 8; i++)
        if (a.d[i] != b.d[i] || (i < 7 && a.a[i] != b.a[i])) return false; // Registers::a is A0-A6
    return a.usp == b.usp && a.ssp == b.ssp && a.sr == b.sr && a.pc == b.pc;
}

} // namespace

int main() {
    bus.cpu = &cpu;
    const Case cases[] = {
        {"MOVE.L D1,-(A7)", {0x2f01, 0x4e71}, 4},
        {"MOVE.W D1,-(A7)", {0x3f01, 0x4e71}, 2},
        {"PEA (A0)", {0x4850, 0x4e71}, 4},
        {"JSR (A0)", {0x4e90, 0x4e71}, 4},
        {"BSR.W", {0x6100, (uint16_t)(TARGET - CODE - 2)}, 4},
        {"LINK A6,#-8", {0x4e56, 0xfff8}, 4},
    };
    const uint32_t ssps[] = {0x00008000, 0x00000000, 0x01000000, 0x00000004};
    long runs = 0, seconds = 0;
    const m68k::Model models[] = {m68k::Model::M68010};
    for (m68k::Model model : models) {
    if (!m68k::Cpu::modelAvailable(model) || !cpu.setModel(model)) continue;
    const bool ec = model == m68k::Model::M68EC020;
    const uint32_t frameSize = ec ? 92 : 58;
    for (const Case& c : cases) {
        for (uint32_t ssp : ssps) {
            char name[96];
            snprintf(name, sizeof name, "%s, %s, SSP $%08lx", ec ? "68EC020" : "68010", c.name, (unsigned long)ssp);
            // The run without a fault
            setup(c, ssp);
            cpu.step();
            m68k::Registers want;
            cpu.getRegisters(want);
            std::vector<Bus24::Call> clean = bus.log;
            uint32_t pushed[8];
            for (int i = 0; i < c.pushed; i++) pushed[i] = bus.m[(ssp - (uint32_t)c.pushed + (uint32_t)i) & 0xffffff];
            // w: the write of the run without a fault that fails first (each in turn); j: the call after the first
            // RTE (not a read of the frame or of a vector) that fails as well, -1 none
            int writes = 0;
            for (const Bus24::Call& x : clean) writes += x.write ? 1 : 0;
            if (!check(name, "a write in the run without a fault", writes > 0, 1)) continue;
            for (int w = 0; w < writes; w++)
            for (int j = -1; j < 8; j++) {
                int firstWrite = -1;
                for (size_t i = 0, k = 0; i < clean.size() && firstWrite < 0; i++)
                    if (clean[i].write && k++ == (size_t)w) firstWrite = (int)i;
                setup(c, ssp);
                bus.failAt = firstWrite;
                cpu.step();
                m68k::Registers r;
                cpu.getRegisters(r);
                if (!check(name, "PC in the handler (the first fault)", r.pc, HANDLER)) break;
                const uint32_t f = r.ssp;
                check(name, "format", bus.get(f + 6, 2) >> 12, ec ? 0xb : 8);
                if (ec) {
                    // SIZE: the bytes still to do (SIZ1 SIZ0, 0 = 4), the data output buffer right-justified
                    const uint16_t ssw = (uint16_t)bus.get(f + 0x0a, 2);
                    const int size = (ssw >> 4 & 3) ? (ssw >> 4 & 3) : 4;
                    bus.put(bus.get(f + 0x10, 4), size, bus.get(f + 0x18, 4));
                    bus.put(f + 0x0a, 2, ssw & ~0x0100);
                } else {
                    // The data output buffer (+$10) at the fault address (+$0A), then RR
                    const uint16_t ssw = (uint16_t)bus.get(f + 8, 2);
                    const uint32_t fa = bus.get(f + 0x0a, 4);
                    if (ssw & 0x0200) bus.put(fa, 1, bus.get(f + 0x10, 2));
                    else bus.put(fa, 2, bus.get(f + 0x10, 2));
                    bus.put(f + 8, 2, ssw | 0x8000);
                }
                // The second fault: the j-th call of the steps from here that is not a read of the frame or of a
                // vector; found by a run without it first, from the saved state
                const size_t base = bus.log.size();
                m68k::CpuState st;
                cpu.saveState(st);
                const size_t journalAt = bus.journal.size();
                long target = -1;
                if (j >= 0) {
                    cpu.step();
                    int seen = 0;
                    for (size_t i = base; i < bus.log.size(); i++) {
                        const Bus24::Call& x = bus.log[i];
                        const bool frame = !x.write && x.fc == 5 && ((x.addr - f) & 0xffffff) < frameSize;
                        const bool vector = !x.write && x.addr >= VBR && x.addr < VBR + 0x400;
                        if (frame || vector) continue;
                        if (seen++ == j) {
                            target = (long)i;
                            break;
                        }
                    }
                    for (size_t i = bus.journal.size(); i-- > journalAt;)
                        bus.m[bus.journal[i].first] = bus.journal[i].second;
                    bus.journal.resize(journalAt);
                    bus.log.resize(base);
                    if (!cpu.loadState(st)) check(name, "loadState()", 0, 1);
                    if (target < 0) break; // fewer calls
                    bus.failAt = target;
                    seconds++;
                }
                for (int i = 0; i < 6; i++) {
                    cpu.step();
                    cpu.getRegisters(r);
                    if (r.pc == want.pc && r.ssp == want.ssp) break;
                }
                bus.failAt = -1;
                runs++;
                char nm[128];
                snprintf(nm, sizeof nm, "%s, handler finished write %d%s", name, w, j >= 0 ? ", second fault" : "");
                if (j >= 0) snprintf(nm + strlen(nm), sizeof nm - strlen(nm), " at call %d", j);
                check(nm, "halted", cpu.halted(), 0);
                if (!sameRegs(r, want)) {
                    check(nm, "PC", r.pc, want.pc);
                    check(nm, "SSP", r.ssp, want.ssp);
                    check(nm, "SR", r.sr, want.sr);
                    check(nm, "USP", r.usp, want.usp);
                    for (int i = 0; i < 8; i++) check(nm, "Dn", r.d[i], want.d[i]);
                    for (int i = 0; i < 7; i++) check(nm, "An", r.a[i], want.a[i]);
                }
                for (int i = 0; i < c.pushed; i++)
                    check(nm, "a pushed byte", bus.m[(ssp - (uint32_t)c.pushed + (uint32_t)i) & 0xffffff], pushed[i]);
            }
        }
    }
    }
    printf("%ld runs, %ld with a second fault\n", runs, seconds);
    printf(failures ? "FAIL: 68010 push faults (%d failures)\n" : "PASS: 68010 push faults (%d failures)\n", failures);
    return failures ? 1 : 0;
}
