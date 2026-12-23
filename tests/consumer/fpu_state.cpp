// A program that uses the MC68881 without the CPU: includes only yac68k/mc68881.h and links only its library. It writes
// a saved state field by field, as docs/compatibility.md describes, and reads it back.
#include <stdio.h>

#include "yac68k/mc68881.h"

static_assert(m68k::Mc68881State::VERSION == 1, "a field was added: write it too");

namespace {

uint64_t file[128];
int length;

struct Writer {
    template <typename T> void operator()(T& field) { file[length++] = (uint64_t)field; }
};
struct Reader {
    int at;
    template <typename T> void operator()(T& field) { field = (T)file[at++]; }
};

template <typename F> void number(F& f, m68k::FpuExtended& x) {
    f(x.signExp);
    f(x.mant);
}

template <typename F> void fields(F& f, m68k::Mc68881State& s) {
    f(s.version);
    m68k::FpuState& fpu = s.fpu;
    f(fpu.version);
    for (m68k::FpuExtended& x : fpu.fp) number(f, x);
    f(fpu.fpcr);
    f(fpu.fpsr);
    f(fpu.fpiar);
    number(f, fpu.exceptional);
    f(fpu.pending);
    f(fpu.used);
    f(s.model);
    f(s.phase);
    f(s.longs);
    f(s.registers);
    f(s.vector);
    f(s.address);
    f(s.word);
    f(s.primitive);
    f(s.restore);
    f(s.dn);
    for (uint32_t& x : s.data) f(x);
    f(s.fpsr);
    f(s.frameLongs);
    for (uint32_t& x : s.frame) f(x);
    f(s.clocks);
    f(s.waitClocks);
    f(s.written);
    f(s.moved);
}

void wait(m68k::Mc68881& d) {
    while (d.read16(0x00) == 0x8900) {
    }
}

// Needs a definition of VERSION before C++17
const uint32_t* volatile versions[2] = {&m68k::Mc68881State::VERSION, &m68k::FpuState::VERSION};

} // namespace

int main() {
    m68k::Mc68881 a;
    a.write16(0x0a, 0x4000); // FMOVE.L <ea>,FP0
    wait(a);
    a.write16(0x10, 0x0001); // the first half of the operand $00012345

    m68k::Mc68881State saved{};
    a.saveState(saved);
    Writer writer;
    fields(writer, saved);

    m68k::Mc68881State loaded{};
    Reader reader = {0};
    fields(reader, loaded);
    m68k::Mc68881 b;
    if (reader.at != length || loaded.version != *versions[0] || loaded.fpu.version != *versions[1]) return 1;
    if (!b.loadState(loaded)) return 2;

    b.write16(0x12, 0x2345); // the second half
    wait(b);
    b.write16(0x0a, 0x6000); // FMOVE.L FP0,<ea>
    wait(b);
    const uint32_t high = b.read16(0x10);
    const uint32_t value = high << 16 | b.read16(0x12);
    printf("%lx\n", (unsigned long)value);
    if (value != 0x12345) return 3;

    // The time that an instruction still needs is part of the state too
    m68k::Mc68881 c(m68k::FpuModel::MC68882);
    c.setTiming(true);
    c.write16(0x0a, 0x0023); // FMUL.X FP0,FP0
    c.read16(0x00);
    c.saveState(saved);
    length = 0;
    fields(writer, saved);
    reader.at = 0;
    loaded = m68k::Mc68881State{};
    fields(reader, loaded);
    if (!saved.clocks || !saved.waitClocks || !saved.written) return 4;
    return loaded.clocks == saved.clocks && loaded.waitClocks == saved.waitClocks && loaded.written == saved.written
               ? 0
               : 5;
}
