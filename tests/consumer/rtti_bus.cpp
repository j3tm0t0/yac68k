// A program built with RTTI that uses typeid and dynamic_cast on a Bus, linked with a core built without RTTI
// (tests/consumer/run.sh). It links only while every virtual function of m68k::Bus is defined in the header: one
// defined in the library would make it the key function of Bus, so that the vtable and type info of Bus would be
// emitted only in the library, which has no type info.
#include "yac68k/m68k.h"

#include <cstdio>
#include <typeinfo>

namespace {
struct Ram : m68k::Bus {
    uint8_t mem[0x10000] = {};
    uint8_t read8(uint32_t addr, int) override { return mem[addr & 0xffff]; }
    uint16_t read16(uint32_t addr, int) override { return (uint16_t)(mem[addr & 0xffff] << 8 | mem[(addr + 1) & 0xffff]); }
    void write8(uint32_t addr, uint8_t v, int) override { mem[addr & 0xffff] = v; }
    void write16(uint32_t addr, uint16_t v, int) override {
        mem[addr & 0xffff] = (uint8_t)(v >> 8);
        mem[(addr + 1) & 0xffff] = (uint8_t)v;
    }
};
} // namespace

int main() {
    static Ram ram;
    m68k::Bus* bus = &ram;
    bool ok = typeid(*bus) == typeid(Ram) && dynamic_cast<Ram*>(bus) == &ram &&
              typeid(m68k::Bus).name() != nullptr;
    // and the core runs with it: reset reads SSP and PC
    ram.mem[2] = 0x10; // SSP 0x1000
    ram.mem[7] = 0x08; // PC 0x0008
    ram.mem[8] = 0x4e; // NOP
    ram.mem[9] = 0x71;
    static m68k::Cpu cpu(&ram);
    cpu.reset();
    cpu.step();
    m68k::Registers r;
    cpu.getRegisters(r);
    ok = ok && r.pc == 0x0a && r.ssp == 0x1000;
    std::printf("rtti %s\n", ok ? "ok" : "FAILED");
    return ok ? 0 : 1;
}
