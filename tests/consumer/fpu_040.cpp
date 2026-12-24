// A program with the FPU of the MC68040, which is in a library of its own. Without YAC68K_WITH_68040 the Cpu takes the
// objects, but cannot become a 68040.
#include "yac68k/m68040.h"
#include "yac68k/m68040_fpu.h"
#include "yac68k/m68k.h"

namespace {

class Ram : public m68k::Bus {
public:
    uint8_t read8(uint32_t addr, int) override { return memory_[addr & 0xff]; }
    uint16_t read16(uint32_t addr, int fc) override { return (uint16_t)(read8(addr, fc) << 8 | read8(addr + 1, fc)); }
    void write8(uint32_t addr, uint8_t value, int) override { memory_[addr & 0xff] = value; }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        write8(addr, (uint8_t)(value >> 8), fc);
        write8(addr + 1, (uint8_t)value, fc);
    }

private:
    uint8_t memory_[0x100] = {
        0, 0, 1, 0, 0, 0, 0, 8,             // stack pointer and PC
        0xf2, 0x3c, 0x44, 0x00, 0x3f, 0xc0, 0, 0, // FMOVE.S #1.5,FP0
        0xf2, 0x00, 0x00, 0x23,             // FMUL.X FP0,FP0
    };
};

} // namespace

int main() {
    static m68k::M68040Unit unit;
    static m68k::M68040Fpu fpu;
    Ram ram;
    m68k::Cpu cpu(&ram);
    if (!cpu.set68040(&unit, &fpu)) return 1;
    if (cpu.setModel(m68k::Model::M68040) != m68k::Cpu::modelAvailable(m68k::Model::M68040)) return 2;
    m68k::M68040FpuRegisters r;
    fpu.getRegisters(r);
    if (r.fp[0].signExp != 0x7fff || r.fpcr) return 3;
    if (!m68k::Cpu::modelAvailable(m68k::Model::M68040)) return 0;
    cpu.reset();
    cpu.step();
    cpu.step();
    fpu.getRegisters(r); // 2.25
    return r.fp[0].signExp == 0x4000 && r.fp[0].mant == 0x9000000000000000 ? 0 : 4;
}
