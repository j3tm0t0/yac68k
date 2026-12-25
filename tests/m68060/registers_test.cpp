// The programming model of the MC68060 (M14.1): MOVEC, the SR, the one supervisor stack pointer, reset, the storage
// objects, setModel(), the get and set functions and the saved state.
//
// Sources:
// - UM: M68060 User's Manual (M68060UM/AD, Rev. 1): 3-3 to 3-6 (SSP, SR, VBR, SFC, DFC, PCR), 4-3 to 4-7 (root
//   pointers, TCR, TTRs), 5-5, 5-6 (CACR), 7-4, 7-5 (BUSCR), 8-9 (privileged instructions), 8-13 (reset), 8-17
//   (priorities), 11-1 (M, one stack), 11-4 (MMUSR), D-21, D-22 (MOVEC)
// - PRM: M68000 Family Programmer's Reference Manual, for the instructions that write the SR
// - The design on yac68k issue #18, sections 1, 7 and 10, and yac68k/m68k.h, for the interface
//
// Choices, where the manual is silent or says two things:
// - Bit 14 of the SR reads 0 (design; UM Figure 3-4 has a 0 there, but 11-5 speaks of a "change of flow trace
//   encoding").
// - Bits 8-0 of URP and SRP read 0 (UM 4-3: "must be zero"; D-21: "unimplemented bits are read as zeros").
// - SL and SLE of BUSCR can be written (UM 7-4 names no bit that cannot), and its reserved bits 27-0 read 0 (D-21).
// - An undefined MOVEC code in user mode is an illegal instruction, by Table 8-3 (2.2 before 2.3).
// - Reset clears M. It keeps what the manual does not name: SFC, DFC, USP, URP, SRP and the other bits of the TTRs.
//
// BUSCR and PCR are tested as registers only: the lock of L and LE and their copy to SL and SLE on an exception (UM
// 7-5) are in lock_test.cpp, and what DFP does is in fpu_core_test.cpp (software has to run FNOP before it sets DFP,
// UM 3-6).
//
// Written without reading the core.
#include "model_bus.h"

#ifdef YAC68K_WITH_68040
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#endif

namespace {

using namespace m68060_test;

Mem mem;
m68k::Cpu cpu(&mem);
Storage storage;

bool attach(m68k::Cpu& c, Storage& s) { return c.set68060(&s.unit, &s.fpu); }

// The bits of each register; the others read 0
const uint32_t CACR = 0xf880e000;  // EDC NAD ESB DPI FOC, EBC, EIC NAI FIC (UM Figure 5-5)
const uint32_t CLEARS = 0x00600000; // CABC, CUBC: "always read as zero" (UM 5-6)
const uint32_t TC = 0x0000fffe;    // UM Figure 4-4
const uint32_t TTR = 0xffffe364;   // UM Figure 4-5
const uint32_t ROOT = 0xfffffe00;  // UM Figure 4-3
const uint32_t BUSCR = 0xf0000000; // UM Figure 7-5
const uint32_t PCR = 0x00000083;   // EDEBUG, DFP, ESS (UM Figure 3-5); the identification and revision are not written
const uint32_t PCR_ID = 0x04300000, ID_BITS = 0xffffff00;

// ---- All registers that MOVEC reaches (UM D-22), with a value for "before" ----

struct ControlRegister {
    const char* name;
    uint16_t code;
    uint32_t bits, before;
};
const ControlRegister kRegisters[] = {
    {"SFC", 0x000, 7, 3},
    {"DFC", 0x001, 7, 6},
    {"CACR", 0x002, CACR, 0x20008000},
    {"TC", 0x003, TC, 0x00004010},
    {"ITT0", 0x004, TTR, 0x11000204},
    {"ITT1", 0x005, TTR, 0x22000100},
    {"DTT0", 0x006, TTR, 0x33000040},
    {"DTT1", 0x007, TTR, 0x44000020},
    {"BUSCR", 0x008, BUSCR, 0x40000000},
    {"USP", 0x800, 0xffffffff, 0x00045670},
    {"VBR", 0x801, 0xffffffff, 0x00012340},
    {"URP", 0x806, ROOT, 0x00077600},
    {"SRP", 0x807, ROOT, 0x00088800},
    {"PCR", 0x808, PCR, PCR_ID | 0x00000001},
};
const int kRegisterCount = (int)(sizeof kRegisters / sizeof kRegisters[0]);
enum { iTC = 3, iBUSCR = 8, iUSP = 9, iVBR = 10, iPCR = 13 };

int findRegister(uint16_t code) {
    for (int i = 0; i < kRegisterCount; i++)
        if (kRegisters[i].code == code) return i;
    return -1;
}

void readAll(const m68k::Cpu& c, uint32_t* v) {
    ControlRegisters k;
    c.getControlRegisters(k);
    Registers r;
    c.getRegisters(r);
    Mmu060Registers u;
    c.getMmu060Registers(u);
    Control060Registers x;
    c.getControl060Registers(x);
    const uint32_t now[] = {k.sfc,  k.dfc,   k.cacr, u.tc,  u.itt0, u.itt1, u.dtt0,
                            u.dtt1, x.buscr, r.usp,  k.vbr, u.urp,  u.srp,  x.pcr};
    memcpy(v, now, sizeof now);
}

void setAll(const char* name, m68k::Cpu& c, const uint32_t* v) {
    ControlRegisters k;
    c.getControlRegisters(k);
    k.sfc = v[0], k.dfc = v[1], k.cacr = v[2], k.vbr = v[iVBR];
    expect(name, "setControlRegisters() refused", c.setControlRegisters(k));
    Mmu060Registers u;
    u.tc = v[3], u.itt0 = v[4], u.itt1 = v[5], u.dtt0 = v[6], u.dtt1 = v[7], u.urp = v[11], u.srp = v[12];
    expect(name, "setMmu060Registers() refused", c.setMmu060Registers(u));
    Control060Registers x;
    x.buscr = v[iBUSCR], x.pcr = v[iPCR];
    expect(name, "setControl060Registers() refused", c.setControl060Registers(x));
    Registers r;
    c.getRegisters(r);
    r.usp = v[iUSP];
    c.setRegisters(r);
}

// MMU registers 0, BUSCR 0, PCR its identification
void clearAll(m68k::Cpu& c) {
    expect("clear", "setMmu060Registers() refused", c.setMmu060Registers(Mmu060Registers()));
    Control060Registers x;
    c.getControl060Registers(x);
    x.buscr = 0;
    x.pcr &= ID_BITS;
    expect("clear", "setControl060Registers() refused", c.setControl060Registers(x));
}

bool same(const Mmu060Registers& a, const Mmu060Registers& b) {
    return a.tc == b.tc && a.urp == b.urp && a.srp == b.srp && a.itt0 == b.itt0 && a.itt1 == b.itt1 &&
           a.dtt0 == b.dtt0 && a.dtt1 == b.dtt1;
}
bool sameGeneral(const Registers& a, const Registers& b) {
    return memcmp(a.d, b.d, sizeof a.d) == 0 && memcmp(a.a, b.a, sizeof a.a) == 0;
}

// ---- MOVEC ----

// Every code, both directions, a data and an address register, both modes
void testMovecCodes() {
    fill(mem);
    uint32_t before[kRegisterCount], now[kRegisterCount];
    for (int i = 0; i < kRegisterCount; i++) before[i] = kRegisters[i].before;
    for (int user = 0; user < 2; user++)
        for (int address = 0; address < 2; address++) // D1, A1
            for (int dir = 0; dir < 2; dir++)
                for (uint16_t code = 0; code < 0x1000; code++) {
                    char name[80];
                    snprintf(name, sizeof name, "MOVEC %s, register %s, code %03x%s", dir ? "to Rc" : "from Rc",
                             address ? "A1" : "D1", code, user ? ", user" : "");
                    const int k = findRegister(code);
                    const uint16_t sr = user ? 0x0715 : 0x2715;
                    program(mem, dir ? 0x4e7b : 0x4e7a, (uint16_t)((address ? 0x9000 : 0x1000) | code));
                    start(cpu, mem, sr);
                    if (k < 0 || user) { // MSP ($803), ISP ($804), MMUSR ($805) and CAAR ($802) among the codes
                        uint32_t old[kRegisterCount];
                        Registers general, after;
                        readAll(cpu, old);
                        cpu.getRegisters(general);
                        cpu.step();
                        checkFrame(name, cpu, mem, SSP - 8, 0, k < 0 ? 4 : 8, sr, CODE);
                        readAll(cpu, now);
                        cpu.getRegisters(after);
                        expect(name, "a register changed",
                               memcmp(old, now, sizeof now) == 0 && sameGeneral(general, after));
                        mem.undo();
                        continue;
                    }
                    setAll(name, cpu, before);
                    // Every bit set but E of TC and of the TTRs, so that nothing is translated
                    uint32_t value = 0xffffffff;
                    if (code >= 0x003 && code <= 0x007) value = 0xffff7fff;
                    Registers r;
                    cpu.getRegisters(r);
                    uint32_t& general = address ? r.a[1] : r.d[1];
                    general = dir ? value : 0x5a5a5a5a;
                    cpu.setRegisters(r);
                    Registers old = r;
                    cpu.step();
                    cpu.getRegisters(r);
                    check(name, "PC (the next instruction)", r.pc, CODE + 4);
                    check(name, "general register", general, dir ? value : before[k]);
                    general = address ? old.a[1] : old.d[1];
                    expect(name, "another general register or the SR changed", sameGeneral(r, old) && r.sr == old.sr);
                    check(name, "SSP", r.ssp, SSP);
                    readAll(cpu, now);
                    for (int i = 0; i < kRegisterCount; i++) {
                        uint32_t want = before[i];
                        if (dir && i == k) want = (value & kRegisters[i].bits) | (i == iPCR ? PCR_ID : 0);
                        check(name, kRegisters[i].name, now[i], want);
                    }
                    check(name, "accesses in data space", (unsigned long long)mem.count, 0);
                    clearAll(cpu);
                    mem.undo();
                }
}

// Each bit on its own, written with MOVEC over all ones and over zeros, and read back with MOVEC
void testMovecBits() {
    fill(mem);
    const uint16_t code[] = {0x4e7b, 0, 0x4e7a, 0};
    for (int i = 0; i < kRegisterCount; i++)
        for (int b = 0; b < 32; b++)
            for (int inverted = 0; inverted < 2; inverted++) {
                char name[64];
                snprintf(name, sizeof name, "MOVEC %s, bit %d %s", kRegisters[i].name, b,
                         inverted ? "alone clear" : "alone set");
                program(mem, code, 4);
                mem.put(CODE + 2, 2, 0x1000u | kRegisters[i].code);
                mem.put(CODE + 6, 2, 0x2000u | kRegisters[i].code);
                start(cpu, mem, 0x2700);
                // The TTRs that are not tested cover every address, so that nothing is translated by tables (UM 4-6:
                // the base ignored, S field 1x, E)
                Mmu060Registers m;
                if (kRegisters[i].code != 0x004) m.itt0 = 0x00ffc000;
                if (kRegisters[i].code != 0x006) m.dtt0 = 0x00ffc000;
                expect(name, "setting the TTRs refused", cpu.setMmu060Registers(m));
                uint32_t value = 1u << b;
                if (inverted) value = ~value;
                Registers r;
                cpu.getRegisters(r);
                r.d[1] = value;
                r.d[2] = 0x5555aaaa;
                cpu.setRegisters(r);
                cpu.step();
                cpu.step();
                cpu.getRegisters(r);
                check(name, "PC", r.pc, CODE + 8);
                check(name, "read back", r.d[2], (value & kRegisters[i].bits) | (i == iPCR ? PCR_ID : 0));
                clearAll(cpu);
                mem.undo();
            }
    // CABC and CUBC next to the other bits (UM 5-6)
    {
        const char* name = "MOVEC to CACR with CABC and CUBC";
        program(mem, code, 4);
        mem.put(CODE + 2, 2, 0x1002);
        mem.put(CODE + 6, 2, 0x2002);
        start(cpu, mem, 0x2700);
        Registers r;
        cpu.getRegisters(r);
        r.d[1] = 0x00800000 | CLEARS; // EBC
        cpu.setRegisters(r);
        cpu.step();
        cpu.step();
        cpu.getRegisters(r);
        check(name, "read back", r.d[2], 0x00800000);
        mem.undo();
    }
}

// Rn = A7 is the SSP, whatever M is (UM 3-4, 11-1), and the USP can be moved to and from it
void testMovecA7() {
    fill(mem);
    const uint16_t kSr[] = {0x2700, 0x3700};
    for (uint16_t sr : kSr) {
        const uint16_t from[] = {0x4e7a, 0xf800}; // MOVEC USP,A7
        program(mem, from, 2);
        start(cpu, mem, sr);
        cpu.step();
        Registers r;
        cpu.getRegisters(r);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        check("MOVEC USP,A7", "SSP", r.ssp, USP);
        check("MOVEC USP,A7", "USP", r.usp, USP);
        check("MOVEC USP,A7", "ControlRegisters::isp", c.isp, USP);
        check("MOVEC USP,A7", "ControlRegisters::msp", c.msp, 0);
        mem.undo();
        const uint16_t to[] = {0x4e7b, 0xf800}; // MOVEC A7,USP
        program(mem, to, 2);
        start(cpu, mem, sr);
        cpu.step();
        cpu.getRegisters(r);
        check("MOVEC A7,USP", "SSP", r.ssp, SSP);
        check("MOVEC A7,USP", "USP", r.usp, SSP);
        mem.undo();
    }
}

// The PCR's identification and revision (UM 3-5, 3-6)
void testRevision() {
    fill(mem);
    static Storage own;
    static m68k::Cpu c(&mem);
    const char* name = "PCR, revision";
    check(name, "revision() at first", own.unit.revision(), 0);
    own.unit.setRevision(6);
    expect(name, "set68060() and setModel()", attach(c, own) && c.setModel(Model::M68060));
    const uint8_t kRevisions[] = {6, 0xff, 0x80, 0, 1};
    for (uint8_t rev : kRevisions) {
        own.unit.setRevision(rev);
        const uint32_t id = PCR_ID | (uint32_t)rev << 8;
        check(name, "revision()", own.unit.revision(), rev);
        // MOVEC D1,PCR writes neither, MOVEC PCR,D2 reads both
        const uint16_t w[] = {0x4e7b, 0x1808, 0x4e7a, 0x2808};
        const uint32_t kValues[] = {0xffffffff, 0, 0xfbcfff02, 0x04310081};
        for (uint32_t v : kValues) {
            program(mem, w, 4);
            start(c, mem, 0x2700);
            Registers r;
            c.getRegisters(r);
            r.d[1] = v;
            c.setRegisters(r);
            c.step();
            c.step();
            c.getRegisters(r);
            check(name, "MOVEC PCR,D2", r.d[2], id | (v & PCR));
            Control060Registers x;
            c.getControl060Registers(x);
            check(name, "getControl060Registers()", x.pcr, id | (v & PCR));
            mem.undo();
        }
        // The set function wants the identification and revision that get gives (m68k.h)
        for (int b = 8; b < 32; b++) {
            Control060Registers x, now;
            x.buscr = 0x20000000;
            x.pcr = id ^ 1u << b;
            expect(name, "setControl060Registers() accepted another identification", !c.setControl060Registers(x));
            c.getControl060Registers(now);
            expect(name, "the refusal changed a register", now.buscr == 0 && now.pcr == (id | 0x81));
        }
    }
    own.unit.setRevision(3);
    c.reset();
    Control060Registers x;
    c.getControl060Registers(x);
    check(name, "PCR after reset", x.pcr, PCR_ID | 0x300);
}

// ---- The get and set functions (m68k.h) ----

void testSetFunctions() {
    fill(mem);
    start(cpu, mem, 0x2700);
    static uint32_t Mmu060Registers::*const kFields[] = {
        &Mmu060Registers::tc,   &Mmu060Registers::itt0, &Mmu060Registers::itt1, &Mmu060Registers::dtt0,
        &Mmu060Registers::dtt1, &Mmu060Registers::urp,  &Mmu060Registers::srp};
    const uint32_t kBits[] = {TC, TTR, TTR, TTR, TTR, ROOT, ROOT};
    Mmu060Registers old;
    old.tc = 0x4000, old.urp = 0x1200, old.srp = 0x5600;
    old.itt0 = 0x01000000, old.itt1 = 0x02000000, old.dtt0 = 0x03000000, old.dtt1 = 0x04000000;
    expect("MMU registers", "refused", cpu.setMmu060Registers(old));
    for (int f = 0; f < 7; f++)
        for (int b = 0; b < 32; b++) {
            char name[64];
            snprintf(name, sizeof name, "MMU registers, field %d, bit %d", f, b);
            Mmu060Registers m, now;
            m.srp = 0x3400;
            m.*kFields[f] = 1u << b;
            const bool ok = cpu.setMmu060Registers(m), exists = kBits[f] >> b & 1;
            expect(name, exists ? "refused" : "accepted", ok == exists);
            cpu.getMmu060Registers(now);
            expect(name, exists ? "other values" : "a register changed", same(now, exists ? m : old));
            expect(name, "refused", cpu.setMmu060Registers(old));
        }
    clearAll(cpu);
    for (int field = 0; field < 2; field++)
        for (int b = 0; b < (field ? 8 : 32); b++) { // the PCR's bits 31-8: testRevision()
            char name[64];
            snprintf(name, sizeof name, "%s, bit %d", field ? "PCR" : "BUSCR", b);
            Control060Registers x, now;
            x.buscr = field ? 0x80000000 : 1u << b;
            x.pcr = PCR_ID | (field ? 1u << b : 2);
            const bool ok = cpu.setControl060Registers(x), exists = (field ? PCR : BUSCR) >> b & 1;
            expect(name, exists ? "refused" : "accepted", ok == exists);
            cpu.getControl060Registers(now);
            check(name, "BUSCR", now.buscr, exists ? x.buscr : 0);
            check(name, "PCR", now.pcr, exists ? x.pcr : PCR_ID);
            clearAll(cpu);
        }
    // setControlRegisters(): no MSP and no CAAR, SFC and DFC up to 7. It changes nothing when it refuses
    for (int i = 0; i < 4; i++) {
        static const char* const kNames[] = {"setControlRegisters(), CAAR", "setControlRegisters(), MSP",
                                             "setControlRegisters(), SFC 8", "setControlRegisters(), DFC 8"};
        const char* const name = kNames[i];
        start(cpu, mem, 0x2700);
        uint32_t before[kRegisterCount], now[kRegisterCount];
        readAll(cpu, before);
        ControlRegisters c; // every field another value than the register has
        c.vbr = 0x12340000;
        c.sfc = i == 2 ? 8 : 2;
        c.dfc = i == 3 ? 8 : 3;
        c.cacr = CACR;
        c.caar = i == 0 ? 4 : 0;
        c.msp = i == 1 ? 0x6600 : 0;
        c.isp = 0x6700;
        expect(name, "accepted", !cpu.setControlRegisters(c));
        readAll(cpu, now);
        expect(name, "a register changed", memcmp(before, now, sizeof now) == 0);
        cpu.getControlRegisters(c);
        check(name, "CAAR", c.caar, 0);
        check(name, "MSP", c.msp, 0);
        check(name, "ISP (the SSP)", c.isp, SSP);
    }
    // isp is the SSP, with M clear and set, in supervisor and in user mode
    const uint16_t kSr[] = {0x2700, 0x3700, 0x0700, 0x1700};
    for (uint16_t sr : kSr) {
        const char* name = "ControlRegisters::isp";
        start(cpu, mem, sr);
        ControlRegisters c;
        cpu.getControlRegisters(c);
        check(name, "isp is Registers::ssp", c.isp, SSP);
        c.isp = 0x6700;
        expect(name, "refused", cpu.setControlRegisters(c));
        Registers r;
        cpu.getRegisters(r);
        check(name, "ssp after setControlRegisters()", r.ssp, 0x6700);
        check(name, "usp after setControlRegisters()", r.usp, USP);
        check(name, "SR", r.sr, sr);
    }
}

// ---- The SR (UM Figure 3-4, 11-1): bit 14 and the other unused bits read 0; M selects no stack ----

void testSr() {
    fill(mem);
    const struct {
        const char* name;
        int n;
        uint16_t words[2]; // D1 or the immediate has the value
        int kind;          // 0: moved, 1: ORI, 2: ANDI, 3: EORI, from before
    } kWays[] = {{"MOVE D1,SR", 1, {0x46c1, 0}, 0},
                 {"MOVE #,SR", 2, {0x46fc, 0}, 0},
                 {"ORI #,SR", 2, {0x007c, 0}, 1},
                 {"ANDI #,SR", 2, {0x027c, 0}, 2},
                 {"EORI #,SR", 2, {0x0a7c, 0}, 3}};
    for (const auto& w : kWays)
        for (unsigned v = 0; v <= 0xffff; v++) {
            const uint16_t before = (uint16_t)(w.kind == 2 ? 0x371f : w.kind == 3 ? 0x3515 : 0x2000);
            char name[64];
            snprintf(name, sizeof name, "%s, value %04x", w.name, v);
            uint16_t words[] = {w.words[0], (uint16_t)v};
            program(mem, words, w.n);
            start(cpu, mem, before);
            Registers r;
            cpu.getRegisters(r);
            r.d[1] = 0xffff0000u | v;
            cpu.setRegisters(r);
            cpu.step();
            cpu.getRegisters(r);
            uint32_t want = v;
            if (w.kind == 1) want = before | v;
            if (w.kind == 2) want = before & v;
            if (w.kind == 3) want = before ^ v;
            check(name, "SR", r.sr, want & SR_BITS);
            check(name, "PC", r.pc, CODE + 2 * (uint32_t)w.n);
            check(name, "SSP", r.ssp, SSP);
            check(name, "USP", r.usp, USP);
            mem.undo();
        }
    // setRegisters() and RTE take the same bits; MOVE from SR reads them
    for (unsigned v = 0; v <= 0xffff; v++) {
        char name[64];
        snprintf(name, sizeof name, "SR value %04x", v);
        program(mem, 0x40c2, NOP); // MOVE SR,D2
        start(cpu, mem, (uint16_t)v);
        Registers r;
        cpu.getRegisters(r);
        check(name, "SR after setRegisters()", r.sr, v & SR_BITS);
        if (v & S) {
            cpu.step();
            cpu.getRegisters(r);
            check(name, "MOVE SR,D2", r.d[2] & 0xffff, v & SR_BITS);
        }
        mem.undo();
        program(mem, RTE, NOP);
        mem.put(SSP, 2, v);
        start(cpu, mem, 0x2000);
        cpu.step();
        cpu.getRegisters(r);
        check(name, "SR after RTE", r.sr, v & SR_BITS);
        check(name, "SSP after RTE", r.ssp, SSP + 8);
        check(name, "PC after RTE", r.pc, 0x2000);
        mem.undo();
    }
    // A7 while M changes: the same register, which a push shows. MOVE #$3700,SR; PEA (A0); MOVE #$2700,SR; PEA (A1)
    {
        const char* name = "A7 while M changes";
        const uint16_t w[] = {0x46fc, 0x3700, 0x4850, 0x46fc, 0x2700, 0x4851};
        program(mem, w, 6);
        start(cpu, mem, 0x2700);
        for (int i = 0; i < 4; i++) cpu.step();
        Registers r;
        cpu.getRegisters(r);
        check(name, "SSP", r.ssp, SSP - 8);
        check(name, "pushed with M set", mem.get(SSP - 4, 4), 0x3000);
        check(name, "pushed with M clear", mem.get(SSP - 8, 4), 0x3100);
        mem.undo();
    }
}

// ---- Reset (UM 8-13, Figure 8-5) ----

void testReset() {
    const char* name = "reset";
    fill(mem);
    for (int user = 0; user < 2; user++) {
        start(cpu, mem, 0x2700);
        Registers r;
        cpu.getRegisters(r);
        r.pc = 0x5550;
        r.sr = user ? 0x921f : 0xb21f; // T, M, mask 2
        cpu.setRegisters(r);
        uint32_t v[kRegisterCount], now[kRegisterCount];
        for (int i = 0; i < kRegisterCount; i++) v[i] = kRegisters[i].bits;
        v[0] = 3, v[1] = 6, v[iUSP] = 0x1234, v[iVBR] = 0x5000, v[iPCR] |= PCR_ID;
        setAll(name, cpu, v);
        mem.count = 0;
        cpu.reset();
        cpu.getRegisters(r);
        readAll(cpu, now);
        check(name, "SR: T clear, S set, mask 7, M clear (choice)", r.sr & 0xff00, 0x2700);
        check(name, "PC (vector 1)", r.pc, CODE);
        check(name, "SSP (vector 0)", r.ssp, SSP);
        for (int i = 0; i < kRegisterCount; i++) {
            uint32_t want = v[i];
            const uint16_t code = kRegisters[i].code;
            if (code == 0x002 || code == 0x003 || code == 0x008 || code == 0x801) want = 0; // CACR, TC, BUSCR, VBR
            if (code >= 0x004 && code <= 0x007) want &= ~0x8000u;                            // E only
            if (code == 0x808) want = PCR_ID;
            check(name, kRegisters[i].name, now[i], want);
        }
        // Two long-word reads of data, at 0 and then at 4, and no frame (UM 8-3, 8-13)
        if (check(name, "accesses in data space", (unsigned long long)mem.count, 2))
            for (int i = 0; i < 2; i++)
                expect(name, "not the read of a vector", mem.log[i].kind == 'r' && mem.log[i].size == 4 &&
                                                             mem.log[i].addr == 4 * (uint32_t)i && mem.log[i].fc == 5);
        clearAll(cpu);
    }
}

// ---- The storage objects and setModel() (m68k.h, m68060.h) ----

void testStorage() {
    static Mem other;
    fill(other);
    {
        const char* name = "without the storage objects";
        m68k::Cpu c(&other);
        c.reset();
        expect(name, "setModel() accepted", !c.setModel(Model::M68060));
        check(name, "model()", (unsigned long long)c.model(), (unsigned long long)Model::M68000);
        Registers r;
        c.getRegisters(r);
        check(name, "PC", r.pc, CODE);
        Mmu060Registers m;
        m.tc = 0x5a5a;
        c.getMmu060Registers(m);
        expect(name, "MMU registers not 0", same(m, Mmu060Registers()));
        expect(name, "MMU registers set on a 68000", !c.setMmu060Registers(m));
        Control060Registers x;
        x.buscr = 1, x.pcr = 1;
        c.getControl060Registers(x);
        expect(name, "BUSCR or PCR not 0", x.buscr == 0 && x.pcr == 0);
        expect(name, "BUSCR and PCR set on a 68000", !c.setControl060Registers(x));
    }
    {
        // Both objects are needed, and a Cpu that is a 68060 keeps them
        const char* name = "set68060()";
        static Storage a, b;
        m68k::Cpu c(&other);
        expect(name, "refused with the unit alone", c.set68060(&a.unit, nullptr));
        expect(name, "setModel() without the FPU accepted", !c.setModel(Model::M68060));
        expect(name, "refused with the FPU alone", c.set68060(nullptr, &a.fpu));
        expect(name, "setModel() without the unit accepted", !c.setModel(Model::M68060));
        expect(name, "refused with both", attach(c, a));
        expect(name, "setModel() refused", c.setModel(Model::M68060));
        Mmu060Registers m, now;
        m.urp = 0x1200;
        expect(name, "MMU registers refused", c.setMmu060Registers(m));
        expect(name, "accepted on a 68060", !attach(c, b) && !c.set68060(nullptr, nullptr));
        c.getMmu060Registers(now);
        check(name, "URP after the refusal", now.urp, 0x1200);
        expect(name, "setModel(68000)", c.setModel(Model::M68000));
        expect(name, "not detached", c.set68060(nullptr, nullptr));
        expect(name, "setModel() after detaching accepted", !c.setModel(Model::M68060));
    }
}

// The storage of the 68040, in builds that have it
void attach040(m68k::Cpu& c, int n) {
#ifdef YAC68K_WITH_68040
    static m68k::M68040Unit units[2];
    static m68k::M68040Fpu fpus[2];
    expect("setModel()", "set68040()", c.set68040(&units[n], &fpus[n]));
#else
    (void)c;
    (void)n;
#endif
}

void testSetModel() {
    static Mem other;
    fill(other);
    const struct {
        const char* name;
        Model model;
        int rank; // 0: 68000, 1: 68010, 2: with M, MSP, CACR, 3: the 68060
        uint32_t cacr;
        uint16_t srBits;
    } kModels[] = {{"68000", Model::M68000, 0, 0, 0xa71f},      {"68010", Model::M68010, 1, 0, 0xa71f},
                   {"68020", Model::M68020, 2, 3, 0xf71f},      {"68EC020", Model::M68EC020, 2, 3, 0xf71f},
                   {"68030", Model::M68030, 2, 0x3313, 0xf71f}, {"68040", Model::M68040, 2, 0x80008000, 0xf71f},
                   {"68060", Model::M68060, 3, CACR, SR_BITS}};
    for (const auto& from : kModels)
        for (const auto& to : kModels)
            for (int master = 0; master < 2; master++) {
                if (from.rank != 3 && to.rank != 3) continue; // the tests of the other models have these
                if (!has(from.model) || !has(to.model)) continue;
                char name[80];
                snprintf(name, sizeof name, "setModel() %s to %s, M %s", from.name, to.name, master ? "set" : "clear");
                static Storage storages[2];
                m68k::Cpu c(&other);
                expect(name, "set68060()", attach(c, storages[0]));
                attach040(c, 0);
                if (!expect(name, "setModel(from)", c.setModel(from.model))) continue;
                Registers r;
                c.getRegisters(r);
                for (int n = 0; n < 8; n++) r.d[n] = 0x11111111u * (uint32_t)n;
                for (int n = 0; n < 7; n++) r.a[n] = 0x01000100u * (uint32_t)n;
                r.usp = 0x7700;
                r.ssp = 0x8800;
                r.pc = 0x123456;
                r.sr = (uint16_t)((master ? 0x7713 : 0x6713) & from.srBits);
                c.setRegisters(r);
                ControlRegisters k;
                if (from.rank >= 1) {
                    k.vbr = 0x4400;
                    k.sfc = 2;
                    k.dfc = 5;
                    if (from.rank == 2) {
                        k.cacr = from.cacr;
                        k.caar = from.model == Model::M68040 ? 0 : 0x5500;
                        k.msp = master ? 0x8800 : 0x6600; // the active SSP stays $8800
                        k.isp = master ? 0x6600 : 0x8800;
                    }
                    if (from.rank == 3) {
                        k.cacr = from.cacr;
                        k.isp = 0x8800;
                    }
                    expect(name, "setControlRegisters()", c.setControlRegisters(k));
                }
                Mmu060Registers m;
                Control060Registers x;
                if (from.rank == 3) {
                    m.tc = 0x4000, m.urp = 0x1200, m.srp = 0x3400, m.itt0 = 0x01000000, m.itt1 = 0x02000000;
                    m.dtt0 = 0x03000000, m.dtt1 = 0x04000000;
                    x.buscr = 0x50000000, x.pcr = PCR_ID | 0x83;
                    expect(name, "setting the MMU registers", c.setMmu060Registers(m));
                    expect(name, "setting BUSCR and PCR", c.setControl060Registers(x));
                }
                c.setCycles(12345);
                if (!expect(name, "setModel(to) refused", c.setModel(to.model))) continue;
                check(name, "model()", (unsigned long long)c.model(), (unsigned long long)to.model);
                Registers t;
                c.getRegisters(t);
                expect(name, "D0-D7, A0-A6 not kept", sameGeneral(r, t));
                check(name, "USP kept", t.usp, r.usp);
                check(name, "A7 (the active SSP) kept", t.ssp, r.ssp);
                check(name, "PC kept", t.pc, r.pc);
                check(name, "cycle counter kept", c.cycles(), 12345);
                check(name, "SR: the bits that both models have", t.sr, r.sr & from.srBits & to.srBits);
                ControlRegisters u;
                c.getControlRegisters(u);
                const bool vbr = from.rank >= 1 && to.rank >= 1;
                check(name, "VBR", u.vbr, vbr ? 0x4400 : 0);
                check(name, "SFC", u.sfc, vbr ? 2 : 0);
                check(name, "DFC", u.dfc, vbr ? 5 : 0);
                check(name, "CACR (the bits that both have)", u.cacr, from.cacr & to.cacr);
                check(name, "CAAR", u.caar, 0);
                if (to.rank == 3) {
                    check(name, "isp (the SSP)", u.isp, 0x8800);
                    check(name, "msp", u.msp, 0);
                } else if (to.rank == 2) { // one SSP becomes the one that M selects; the other one is 0
                    check(name, "the SSP that M selects", master ? u.msp : u.isp, 0x8800);
                    check(name, "the SSP that M does not select", master ? u.isp : u.msp, 0);
                }
                Mmu060Registers now;
                Control060Registers y;
                c.getMmu060Registers(now);
                c.getControl060Registers(y);
                if (from.model == to.model) { // no change
                    expect(name, "MMU registers, BUSCR or PCR changed",
                           same(now, m) && y.buscr == x.buscr && y.pcr == x.pcr);
                } else {
                    expect(name, "MMU registers not 0", same(now, Mmu060Registers()));
                    check(name, "BUSCR", y.buscr, 0);
                    check(name, "PCR", y.pcr, to.rank == 3 ? PCR_ID : 0);
                }
                if (from.rank == 3 && to.rank != 3) {
                    expect(name, "MMU registers set on another model", !c.setMmu060Registers(Mmu060Registers()));
                    expect(name, "BUSCR and PCR set on another model",
                           !c.setControl060Registers(Control060Registers()));
                    expect(name, "setModel() back", c.setModel(Model::M68060));
                    c.getMmu060Registers(now);
                    c.getControl060Registers(y);
                    expect(name, "registers not 0 back on the 68060",
                           same(now, Mmu060Registers()) && y.buscr == 0 && y.pcr == PCR_ID);
                    expect(name, "setModel() again", c.setModel(to.model));
                }
                static CpuState st;
                c.saveState(st);
                expect(name, "saved: otherSsp or t0flag on a 68060", to.rank != 3 || (st.otherSsp == 0 && !st.t0flag));
                static Mem mem2;
                m68k::Cpu another(&mem2);
                expect(name, "set68060()", attach(another, storages[1]));
                attach040(another, 1);
                expect(name, "loadState() of the state saved after setModel()", another.loadState(st));
                check(name, "model after loadState()", (unsigned long long)another.model(),
                      (unsigned long long)to.model);
            }
}

// ---- The saved state (CpuState, m68k.h) ----

void testState() {
    const char* name = "loadState() of a 68060";
    static Mem other;
    fill(other);
    fill(mem);
    program(mem, NOP, NOP);
    start(cpu, mem, 0x3700);
    static CpuState st;
    cpu.saveState(st);
    check(name, "version", st.version, CpuState::VERSION);
    expect(name, "M not saved, or a field that the 68060 lacks not 0",
           st.mflag && !st.t0flag && st.otherSsp == 0 && st.caar == 0 && !st.interruptHeld);
    m68k::Cpu bare(&other);
    expect(name, "accepted without the storage objects", !bare.loadState(st));
    check(name, "model after the refusal", (unsigned long long)bare.model(), (unsigned long long)Model::M68000);
    static Storage own;
    m68k::Cpu c(&other);
    expect(name, "set68060()", attach(c, own));
    st.cacr = CACR;
    st.interruptHeld = true;
    expect(name, "refused with every bit of CACR and interruptHeld", c.loadState(st));
    expect(name, "interruptHeld not kept", held(c));
    // A refusal changes nothing
    static CpuState good, now;
    c.saveState(good);
    const auto refused = [&](const char* what, const CpuState& bad) {
        CpuState b = bad;
        b.d[3] ^= 0x55555555, b.pc ^= 0x5554, b.vbr ^= 0x4400;
        expect(what, "accepted", !c.loadState(b));
        c.saveState(now);
        expect(what, "the Cpu changed",
               now.d[3] == good.d[3] && now.pc == good.pc && now.vbr == good.vbr && now.cacr == good.cacr &&
                   now.mflag == good.mflag && now.interruptHeld == good.interruptHeld && c.model() == Model::M68060);
    };
    for (int b = 0; b < 32; b++) {
        if (CACR >> b & 1) continue;
        CpuState bad = good;
        bad.cacr = 1u << b;
        refused("loadState(), a bit that CACR lacks", bad);
    }
    {
        CpuState bad = good;
        bad.caar = 4;
        refused("loadState(), CAAR", bad);
        bad = good;
        bad.otherSsp = 0x6600;
        refused("loadState(), a second supervisor stack pointer", bad);
        bad = good;
        bad.t0flag = true;
        refused("loadState(), T0", bad);
        bad = good;
        bad.copState = 1; // a cpGEN that waits for its next primitive: right in all but the model
        bad.copOp = bad.ird = 0xf200;
        refused("loadState(), a coprocessor instruction that waits", bad);
        bad = good;
        bad.sfc = 8;
        refused("loadState(), SFC 8", bad);
        bad = good;
        bad.version = 5; // 1.1.0, which had no 68060
        refused("loadState(), version 5", bad);
    }
    expect(name, "refused after all that", c.loadState(good));
    // interruptHeld on another model
    const Model kOthers[] = {Model::M68000, Model::M68010, Model::M68020, Model::M68030};
    for (Model m : kOthers) {
        if (!has(m)) continue;
        m68k::Cpu another(&other);
        expect(name, "setModel()", another.setModel(m));
        another.saveState(now);
        expect(name, "interruptHeld saved on another model", !now.interruptHeld);
        now.interruptHeld = true;
        expect(name, "interruptHeld accepted on another model", !another.loadState(now));
    }
    mem.undo();
}

} // namespace

int main() {
    if (!has(Model::M68060)) {
        printf("FAILED: this build has no 68060\n");
        return 1;
    }
    if (!attach(cpu, storage) || !cpu.setModel(Model::M68060)) {
        printf("FAILED: set68060() or setModel()\n");
        return 1;
    }
    cpu.reset();
    testMovecCodes();
    testMovecBits();
    testMovecA7();
    testRevision();
    testSetFunctions();
    testSr();
    testReset();
    testStorage();
    testSetModel();
    testState();
    return summary();
}
