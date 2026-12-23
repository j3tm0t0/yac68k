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
    for (int i = 0; i < count; i++) bytes[i] = (uint8_t)m.read(base + (uint32_t)i, 1, o.space);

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
    m.optionalReads = op == INS;

    const uint32_t top = 1u << (width - 1);
    m.setFlags(N | Z | V | C, (value & top ? N : 0) | (value ? 0 : Z));
    int first = 0;
    while (first < width && !(value & (top >> first))) first++;
    if (op == EXTU) m.d[dn] = value;
    if (op == EXTS) m.d[dn] = value & top ? value | ~(top | (top - 1)) : value;
    if (op == FFO) m.d[dn] = (uint32_t)offset + (uint32_t)first;
}

void run(int op, uint32_t ext, int field, Code& c) {
    c.w[0] = (uint16_t)(0xe8c0 | op << 8 | field);
    c.w[1] = (uint16_t)ext;
    t.run(names[op], [&](Model& m) { bitField(m, op, ext, field); });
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
                    run(op, ext, field, c);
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

} // namespace

int main() {
    testAllFields();
    testRandom();
    return t.finish("m68020 bitfield_test");
}
