// Tests of the MC68020's bit field instructions (PRM, BFCHG to BFTST and figure 1-18): every offset 0 to 31 with every
// width, given as numbers and in registers, in a data register and in memory; offsets of the whole range of a register;
// all addressing modes.
//
// The bytes read and written are only those that hold a part of the field (PRM, note at each instruction). BFINS has no
// need to read a byte that the field covers completely, so such a read is accepted but not required.
//
// The PRM doesn't say this clearly, so here is what the test expects:
// - A field in a data register: the offset in a register counts modulo 32 (figure 1-18 has 0 <= offset < 32)
// - BFFFO gives the offset of the instruction, all 32 bits of it if it is in a register, plus the position in the field
#include "model.h"

using namespace m68020;

namespace {

Tester t;

enum Op { TST, EXTU, CHG, EXTS, CLR, FFO, SET, INS };
const char* const names[] = {"BFTST", "BFEXTU", "BFCHG", "BFEXTS", "BFCLR", "BFFFO", "BFSET", "BFINS"};

// The field is a row of single bits here. `ext` is the extension word
void bitField(Model& m, int op, uint32_t ext, int field) {
    m.word();
    const int32_t offset = (int32_t)(ext & 0x800 ? m.d[ext >> 6 & 7] : ext >> 6 & 31);
    int width = (int)((ext & 0x20 ? m.d[ext & 7] : ext) & 31);
    if (!width) width = 32;
    const int dn = (int)(ext >> 12 & 7);
    const Operand o = m.ea(field, 1);
    const bool memory = o.kind == Operand::MEMORY, writes = op == CHG || op == CLR || op == SET || op == INS;

    // Memory: the byte of the first bit, rounding the offset down, also for a negative one
    const int start = offset & (memory ? 7 : 31);
    const uint32_t base = o.addr + (uint32_t)((offset - (offset & 7)) / 8);
    uint8_t bytes[5] = {0, 0, 0, 0, 0};
    const int count = memory ? (start + width + 7) / 8 : 0;
    for (int i = 0; i < count; i++) {
        bytes[i] = (uint8_t)m.read(base + (uint32_t)i, 1, o.space);
        // BFINS replaces this byte completely?
        if (op == INS && start <= 8 * i && start + width >= 8 * i + 8) m.touched[m.count - 1].optional = true;
    }

    uint32_t value = 0, reg = memory ? 0 : m.d[o.reg];
    const uint32_t insert = m.d[dn];
    for (int i = 0; i < width; i++) {
        const int at = start + i;
        const uint32_t regBit = 0x80000000u >> (at & 31);
        const int byteBit = 0x80 >> (at & 7);
        const bool old = memory ? bytes[at >> 3] & byteBit : reg & regBit;
        const bool now = op == CHG ? !old : op == SET ? true : op == CLR ? false : insert >> (width - 1 - i) & 1;
        value = value << 1 | (uint32_t)(op == INS ? now : old);
        if (!writes) continue;
        if (memory) bytes[at >> 3] = (uint8_t)(now ? bytes[at >> 3] | byteBit : bytes[at >> 3] & ~byteBit);
        else reg = now ? reg | regBit : reg & ~regBit;
    }
    if (writes) {
        for (int i = 0; i < count; i++) m.write(base + (uint32_t)i, 1, bytes[i]);
        if (!memory) m.d[o.reg] = reg;
    }

    const uint32_t top = 1u << (width - 1);
    m.setFlags(N | Z | V | C, (value & top ? N : 0) | (value ? 0 : Z));
    int first = 0;
    while (first < width && !(value & (top >> first))) first++;
    if (op == EXTU) m.d[dn] = value;
    if (op == EXTS) m.d[dn] = value & top ? value | ~(top | (top - 1)) : value;
    if (op == FFO) m.d[dn] = (uint32_t)offset + (uint32_t)first;
}

bool run(int op, uint32_t ext, int field, Code& c) {
    c.w[0] = (uint16_t)(0xe8c0 | op << 8 | field);
    c.w[1] = (uint16_t)ext;
    return t.run(names[op], [&](Model& m) { bitField(m, op, ext, field); });
}

// Bits 14 to 12 are zero in the instructions without a data register
uint32_t dataRegister(int op, Random& rnd) { return op & 1 ? rnd.below(8) << 12 : 0; }

// D0 or (A0). The field is often all zeros, so that BFFFO finds nothing
void testAllFields() {
    for (int op = 0; op < 8; op++) {
        for (uint32_t offset = 0; offset < 32; offset++) {
            for (uint32_t width = 0; width < 32; width++) {
                for (uint32_t kind = 0; kind < 8; kind++) {
                    const bool memory = kind & 1, inRegisters = kind & 2, zero = kind & 4;
                    const uint32_t seed = (((uint32_t)op * 32 + offset) * 32 + width) * 8 + kind + 1;
                    Random rnd(seed);
                    uint32_t ext = dataRegister(op, rnd);
                    if (inRegisters) ext |= 0x800 | 1 << 6 | 0x20 | 2; // D1 and D2
                    else ext |= offset << 6 | width;
                    const int field = memory ? 0x10 : 0;
                    Code c;
                    c.add(0).add(0);
                    c.w[0] = (uint16_t)(0xe8c0 | op << 8 | field);
                    c.w[1] = (uint16_t)ext;
                    t.prepare(c, seed);
                    if (inRegisters) {
                        t.m.d[1] = offset;
                        t.m.d[2] = width | (rnd.next() & ~31u);
                    }
                    if (zero) {
                        // Single ones left and right of the field, or at its end
                        uint32_t v = 0x80000000u >> rnd.below(32);
                        if (memory) t.m.a[0] = 0x00100000 + rnd.below(8);
                        else t.m.d[0] = v;
                        if (memory) t.m.m.write(t.m.a[0], 4, v), t.m.m.write(t.m.a[0] + 4, 4, 0);
                        if (op == INS && !inRegisters && (ext >> 12 & 7) > 2) t.m.d[ext >> 12 & 7] = rnd.below(2);
                    }
                    t.expect(run(op, ext, field, c), names[op], "every case has run");
                }
            }
        }
    }
}

// Any registers, offsets and addressing modes. Registers may be used twice
void testRandom() {
    for (uint32_t seed = 1; seed <= 60000; seed++) {
        Random rnd(seed);
        const int op = (int)rnd.below(8);
        uint32_t ext = dataRegister(op, rnd);
        const bool offsetInRegister = rnd.chance(2);
        ext |= offsetInRegister ? 0x800 | rnd.below(8) << 6 : rnd.below(32) << 6;
        ext |= rnd.chance(2) ? 0x20 | rnd.below(8) : rnd.below(32);
        const bool writes = op == CHG || op == CLR || op == SET || op == INS;
        Code c;
        c.add(0).add(0);
        const int field = randomEa(c, rnd, (writes ? CONTROL_ALTERABLE : CONTROL) | 1, 1);
        c.w[0] = (uint16_t)(0xe8c0 | op << 8 | field);
        c.w[1] = (uint16_t)ext;
        t.prepare(c, seed);
        run(op, ext, field, c);
    }
}

// A 32-bit port that counts the bus cycles for data
class CycleBus : public Bus {
public:
    int cycles = 0;
    int portWidth(uint32_t a, int fc) override {
        Bus::portWidth(a, fc);
        if ((fc & 3) == 1) cycles++;
        return 32;
    }
};

// Decisions of yac68k (issue #37), as the manuals don't give the bus cycles: the bytes of the field are read with as
// few cycles as a 32-bit port allows, that is one per long word, and all reads come before the writes
void testBusCycles() {
    for (uint32_t k = 0; k < 4 * 5 * 2; k++) {
        const uint32_t start = k & 3, bytes = k / 4 % 5 + 1;
        const bool writes = k >= 20;
        CycleBus bus;
        Cpu cpu(&bus);
        bus.cpu = &cpu;
        bus.m.clear(k);
        // BFSET or BFTST (A0){4:width}: up to 5 bytes, as the field begins inside the first one
        const uint32_t op = writes ? 0xeed0 : 0xe8d0, width = bytes == 5 ? 32 : bytes * 8 - 4;
        const uint32_t ext = 4 << 6 | (width & 31);
        bus.m.write(CODE, 2, op);
        bus.m.write(CODE + 2, 2, ext);
        m68k::Registers r;
        memset(&r, 0, sizeof r);
        r.sr = 0x2000;
        r.ssp = 0x00500000;
        r.pc = CODE;
        r.a[0] = 0x00600000 + start;
        r.prefetch[0] = (uint16_t)op;
        r.prefetch[1] = (uint16_t)ext;
        cpu.setRegisters(r);
        cpu.step();
        const int longs = start + bytes > 4 ? 2 : 1;
        t.expect(bus.cycles == longs * (writes ? 2 : 1), writes ? "BFSET" : "BFTST", "number of bus cycles");
        bool wrote = false, order = true;
        int data = 0;
        for (int i = 0; i < bus.count; i++) {
            if ((bus.log[i].fc & 3) != 1) continue;
            data++;
            if (bus.log[i].write) wrote = true;
            else order = order && !wrote;
        }
        t.expect(order, "BFSET", "a read after a write");
        t.expect(data == (int)bytes * (writes ? 2 : 1), writes ? "BFSET" : "BFTST", "number of bytes");
    }
}

// README (bit fields): "BFINS, BFCHG, BFCLR and BFSET also read bytes that they replace completely". A field of whole
// bytes, (A0){8m:8n} with m = 0 to 3: each of its bytes is read once, then written once, and no other byte is touched
void testWholeBytes() {
    const uint32_t ops[] = {0xead0, 0xecd0, 0xeed0, 0xefd0}; // BFCHG, BFCLR, BFSET, BFINS (D1)
    const char* names[] = {"BFCHG", "BFCLR", "BFSET", "BFINS"};
    for (int o = 0; o < 4; o++) {
        for (uint32_t bytes = 1; bytes <= 4; bytes++) {
            for (uint32_t start = 0; start < 4; start++) {
                for (uint32_t skip = 0; skip < 4; skip++) { // the offset in bytes
                    CycleBus bus;
                    Cpu cpu(&bus);
                    bus.cpu = &cpu;
                    bus.m.clear(bytes * 16 + start * 4 + skip);
                    const uint32_t ext = (o == 3 ? 0x1000 : 0) | skip * 8 << 6 | ((bytes * 8) & 31);
                    bus.m.write(CODE, 2, ops[o]);
                    bus.m.write(CODE + 2, 2, ext);
                    m68k::Registers r;
                    memset(&r, 0, sizeof r);
                    r.sr = 0x2000;
                    r.ssp = 0x00500000;
                    r.pc = CODE;
                    r.d[1] = 0x5a3c96e1;
                    r.a[0] = 0x00600000 + start;
                    r.prefetch[0] = (uint16_t)ops[o];
                    r.prefetch[1] = (uint16_t)ext;
                    cpu.setRegisters(r);
                    cpu.step();
                    int reads[4] = {0}, writes[4] = {0};
                    bool other = false, order = true, wrote = false;
                    for (int i = 0; i < bus.count; i++) {
                        const Touch& x = bus.log[i];
                        if ((x.fc & 3) != 1) continue;
                        const uint32_t k = x.addr - r.a[0] - skip;
                        if (k >= bytes) {
                            other = true;
                            continue;
                        }
                        if (x.write) {
                            writes[k]++;
                            wrote = true;
                        } else {
                            reads[k]++;
                            order = order && !wrote;
                        }
                    }
                    bool once = true;
                    for (uint32_t k = 0; k < bytes; k++) once = once && reads[k] == 1 && writes[k] == 1;
                    t.expect(once, names[o], "a byte of a whole-byte field not read once and written once");
                    t.expect(!other, names[o], "a byte outside the field touched");
                    t.expect(order, names[o], "a read after a write");
                }
            }
        }
    }
}

} // namespace

int main() {
    testAllFields();
    testRandom();
    testBusCycles();
    testWholeBytes();
    return t.finish("m68020 bitfield_test");
}
