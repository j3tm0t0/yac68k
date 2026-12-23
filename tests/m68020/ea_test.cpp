// Tests of the MC68020's addressing modes: the scale of the brief extension word, and the full extension word with base
// displacement, memory indirection and outer displacement (PRM 2.1 to 2.5).
//
// - Every defined extension word, with An and with the PC as base, in LEA
// - All modes at random as source and destination of MOVE, and in instructions that have other words between the opcode
//   and those of the address
//
// Two points that the manuals leave open follow the decisions of yac68k (issue #35): a reserved value in the full
// extension word gives an illegal instruction exception, and with the PC as base the pointer is read from program
// space.
// Left out: an extension word with all four elements left out, which the PRM does not define.
#include "model.h"

using namespace m68020;

namespace {

Tester t;

void testExtensionWords() {
    int defined = 0;
    for (uint32_t e = 0; e < 0x10000; e++) {
        if (!definedExtension(e)) continue;
        defined++;
        for (int pc = 0; pc < 2; pc++) {
            const int field = pc ? 0x3b : 0x31;
            Code c;
            c.add(0x45c0u | (unsigned)field); // LEA <ea>,A2
            Random words(e * 2 + (uint32_t)pc);
            extensionWords(c, words, e);
            t.prepare(c, e + 0x10000 * (uint32_t)pc);
            // It writes nothing, so that no case can be left out
            if (!t.run("LEA", [&](Model& m) { m.a[2] = m.ea(field, 4).addr; })) t.failures++;
        }
    }
    // 32768 brief ones; full: 128 with other D/A, register, W/L and scale, for each defined BS, IS, BD size, I/IS
    if (defined != 32768 + 128 * (2 * 3 * (7 + 4) - 2)) {
        printf("  %d defined extension words\n", defined);
        t.failures++;
    }
}

// A reserved value in the extension word: vector 4 with the address of the instruction, and no access to an operand.
// The frame has the format word of a format 0 frame (UM table 6-5)
void testReservedWords() {
    int reserved = 0;
    for (uint32_t e = 0; e < 0x10000; e++) {
        if (!reservedExtension(e)) continue;
        reserved++;
        for (int k = 0; k < 3; k++) {
            Code c;
            if (k < 2) c.add(k ? 0x45fb : 0x45f1); // LEA with the PC or A1 as base
            else c.add(0x33bc).add(0x4321);        // MOVE.W #,<ea>: another word before the reserved one
            c.add(e).add(0x1234).add(0x5678);
            // Another seed if the frame would hit the code
            bool ran = false;
            for (uint32_t seed = e + 0x10000 * (uint32_t)k; !ran; seed += 0x40000) {
                t.prepare(c, seed);
                ran = t.run("a reserved extension word", [](Model& m) { m.exception(4, 0); });
            }
        }
    }
    const int allowed = 2 * 3 * (7 + 4); // as in testExtensionWords(), with the 2 that leave everything out
    if (reserved != 128 * (256 - allowed)) {
        printf("  %d reserved extension words\n", reserved);
        t.failures++;
    }
}

void testMove() {
    const uint32_t line[] = {0, 0x1000, 0x3000, 0, 0x2000};
    for (uint32_t seed = 1; seed <= 60000; seed++) {
        Random rnd(seed);
        const int size = 1 << rnd.below(3);
        // Source registers 0 to 3 and destination registers 4 to 7, so that the order of their changes doesn't matter
        // for the base registers; index registers are any
        Code c;
        c.add(0);
        const int src = randomEa(c, rnd, size == 1 ? ALL & ~2u : ALL, size, 0);
        const int dst = randomEa(c, rnd, 0x1fd, size, 4);
        c.w[0] = (uint16_t)(line[size] | (unsigned)(dst & 7) << 9 | (unsigned)(dst >> 3) << 6 | (unsigned)src);
        t.prepare(c, seed);
        t.run("MOVE", [&](Model& m) {
            const uint32_t v = m.get(m.ea(src, size), size);
            const Operand o = m.ea(dst, size);
            m.put(o, size, v);
            m.nz(v, size);
        });
    }
}

// Instructions of the MC68000 with the new modes. The words of the address come after an immediate operand or a mask
void testOthers() {
    for (uint32_t seed = 1; seed <= 8000; seed++) {
        Random rnd(seed);
        for (int kind = 0; kind < 10; kind++) {
            static const char* const names[] = {"PEA", "JMP", "JSR", "CLR.L", "ADD.L <ea>,D5", "ADD.L D5,<ea>",
                                                "ADDI.W", "MOVEM.L to memory", "MOVEM.W to registers", "BTST #"};
            static const uint32_t op[] = {0x4840, 0x4ec0, 0x4e80, 0x4280, 0xda80,
                                          0xdb80, 0x0640, 0x48c0, 0x4c80, 0x0800};
            static const unsigned modes[] = {CONTROL, CONTROL, CONTROL, 0x1fd, ALL, MEMORY_ALTERABLE, 0x1fd,
                                             CONTROL_ALTERABLE, CONTROL, 0x7fc};
            static const int sizes[] = {4, 4, 4, 4, 4, 4, 2, 4, 2, 1};
            const int size = sizes[kind];
            Code c;
            c.add(0);
            const uint32_t extra = kind == 9 ? rnd.below(8) : rnd.next() & 0xffff;
            if (kind >= 6) c.add(extra);
            const int field = randomEa(c, rnd, modes[kind], size);
            c.w[0] = (uint16_t)(op[kind] | (unsigned)field);
            t.prepare(c, seed * 16 + (uint32_t)kind);
            t.run(names[kind], [&](Model& m) {
                if (kind >= 6) m.word();
                const Operand o = m.ea(field, size);
                uint32_t src, dst;
                switch (kind) {
                case 0:
                    m.a[7] -= 4;
                    m.write(m.a[7], 4, o.addr);
                    break;
                case 1: m.pc = o.addr; break;
                case 2:
                    m.a[7] -= 4;
                    m.write(m.a[7], 4, m.pc);
                    m.pc = o.addr;
                    break;
                case 3:
                    m.put(o, 4, 0);
                    m.nz(0, 4);
                    break;
                case 4:
                case 5:
                case 6: {
                    src = kind == 4 ? m.get(o, 4) : kind == 5 ? m.d[5] : extra;
                    dst = kind == 4 ? m.d[5] : m.get(o, size);
                    const uint32_t r = (src + dst) & mask(size);
                    if (kind == 4) m.d[5] = r;
                    else m.put(o, size, r);
                    m.nz(r, size);
                    const int carry = r < dst ? C | X : 0;
                    m.setFlags(V | C | X, ((src ^ r) & (dst ^ r) & sign(size) ? V : 0) | carry);
                    break;
                }
                case 7:
                case 8: {
                    uint32_t at = o.addr;
                    for (int i = 0; i < 16; i++) {
                        if (!(extra >> i & 1)) continue;
                        uint32_t& reg = i < 8 ? m.d[i] : m.a[i - 8];
                        if (kind == 7) m.write(at, 4, reg);
                        else reg = extend(m.read(at, 2, o.space), 2);
                        at += (uint32_t)size;
                    }
                    break;
                }
                case 9: m.setFlags(Z, m.get(o, 1) >> extra & 1 ? 0 : Z); break;
                }
            });
        }
    }
}

} // namespace

int main() {
    testExtensionWords();
    testReservedWords();
    testMove();
    testOthers();
    return t.finish("m68020 ea_test");
}
