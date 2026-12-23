// Pseudorandom accesses to the registers of the MC68881 as a peripheral, for mc68881_test and the bare metal test: a
// driver that serves what the response register asks for, with a wrong access now and then. The checksum over
// everything that was read must be the same on all platforms.
#pragma once
#include "yac68k/mc68881.h"
#include "fpu_sequence.h"

namespace mc68881_sequence {

// The accesses that a driver makes for one instruction. Returns the last response, which is the null primitive or an
// exception. `wrong` is a bit pattern: for each set bit, the access at that position goes to another register.
class Driver {
public:
    explicit Driver(m68k::Mc68881& device) : device_(device) {}

    uint64_t sum = 0;
    uint32_t out[24]; // what an instruction stored
    int outLongs = 0;
    uint32_t accesses = 0;
    uint64_t wrong = 0;
    uint32_t clocks = 0; // that pass before each access
    int waits = 0;       // responses that told the CPU to wait
    bool coprocessor = false; // the accesses of a 68020 on a 32-bit bus

    uint16_t read(uint32_t address) {
        device_.addCycles(clocks);
        address = misplace(address);
        uint32_t wide = 0;
        if (coprocessor && !device_.cpuSpaceRead(0x22000 | address, 2, wide)) return 0;
        const uint16_t value = coprocessor ? (uint16_t)wide : device_.read16(address);
        sum = fpu_sequence::add(sum, value);
        return value;
    }
    void write(uint32_t address, uint16_t value) {
        device_.addCycles(clocks);
        address = misplace(address);
        if (!coprocessor) {
            device_.write16(address, value);
        } else if (!device_.cpuSpaceWrite(0x22000 | address, 2, value)) {
            sum++;
        }
    }
    uint32_t readLong() {
        uint32_t value = 0;
        if (coprocessor) {
            device_.addCycles(clocks);
            if (!device_.cpuSpaceRead(0x22010, 4, value)) return 0;
            sum = fpu_sequence::add(fpu_sequence::add(sum, value >> 16), value & 0xffff);
            return value;
        }
        const uint32_t upper = read(0x10); // a statement of its own: the order matters
        return upper << 16 | read(0x12);
    }
    void writeLong(uint32_t address, uint32_t value) {
        if (coprocessor) {
            device_.addCycles(clocks);
            if (!device_.cpuSpaceWrite(0x22000 | address, 4, value)) sum++;
            return;
        }
        write(address, (uint16_t)(value >> 16));
        write(address + 2, (uint16_t)value);
    }

    uint16_t run(bool conditional, uint16_t word, uint32_t address, uint32_t dn, const uint32_t in[24]) {
        in_ = in;
        used_ = 0;
        accesses = 0;
        outLongs = 0;
        write(conditional ? 0x0e : 0x0a, word);
        for (int guard = 0; guard < (clocks ? 5000 : 16); guard++) {
            const uint16_t r = read(0x00);
            if (r & 0x4000) writeLong(0x18, address);
            if ((r & 0x1c00) == 0x1c00) return r;      // take an exception
            if ((r & 0x1e00) == 0x0800) {              // null
                if (r & 0x8000) {                      // come again
                    waits++;
                    continue;
                }
                return r;
            }
            const bool toCpu = (r & 0x2000) != 0;
            const int length = r & 0xff;
            if ((r & 0x1c00) == 0x0c00) { // transfer a data register
                writeLong(0x10, dn);
            } else if ((r & 0x1f00) == 0x0100) { // transfer FP registers
                for (int list = read(0x14); list; list &= list - 1) transfer(toCpu, length);
            } else {
                transfer(toCpu, length);
                if (!(r & 0x8000)) return 0x0802; // the MC68882 does not want another read
            }
        }
        return 0xffff;
    }

    // FSAVE and FRESTORE of the same frame, or of one without the pending exception
    void saveAndRestore(bool clear) {
        uint32_t frame[53];
        uint16_t format = read(0x04);
        for (int guard = 0; clocks && format == 0x0100 && guard < 5000; guard++) format = read(0x04);
        const int longs = format >> 8 ? (format & 0xff) / 4 : 0;
        if (longs > 53) return;
        for (int i = longs - 1; i >= 0; i--) frame[i] = readLong();
        if (clear && longs) frame[longs - 1] |= 0x08000000;
        write(0x06, format);
        if (read(0x06) != format) return;
        for (int i = 0; i < longs; i++) writeLong(0x10, frame[i]);
    }

private:
    m68k::Mc68881& device_;
    const uint32_t* in_ = nullptr; // operands, the first ones used first
    int used_ = 0;

    uint32_t misplace(uint32_t address) {
        const bool hit = accesses < 64 && (wrong >> accesses & 1);
        accesses++;
        return hit ? address ^ (2u << (accesses & 3)) : address;
    }

    void transfer(bool toCpu, int length) {
        for (; length > 0; length -= 4) {
            if (toCpu) {
                const uint32_t value = length > 2 ? readLong() : (uint32_t)read(0x10) << 16;
                if (outLongs < 24) out[outLongs++] = value;
            } else if (length > 2) {
                writeLong(0x10, in_[used_++ % 24]);
            } else {
                write(0x10, (uint16_t)(in_[used_++ % 24] >> 16));
            }
        }
    }
};

const uint32_t kSteps = 5000;
const uint64_t kChecksum = 0x2f2595acef3d33b3ULL, kChecksum82 = 0xc82ea43a7698b3b6ULL;

inline uint64_t checksum(uint32_t steps, m68k::FpuModel model) {
    m68k::Mc68881 device(model);
    Driver driver(device);
    fpu_sequence::Generator g(7);
    uint32_t in[24];
    for (uint32_t& v : in) v = 0;
    for (uint32_t i = 0; i < steps; i++) {
        const fpu_sequence::Step s = g.next();
        for (int j = 23; j >= 3; j--) in[j] = in[j - 3];
        for (int j = 0; j < 3; j++) in[j] = s.data[j];
        driver.wrong = i % 8 == 0 ? (uint64_t)1 << (s.dn & 31) : 0;
        const uint16_t r = driver.run(s.conditional, s.word, s.address, s.dn, in);
        const bool exception = (r & 0x1c00) == 0x1c00;
        if (i % 5 == 0) driver.saveAndRestore(false);
        if (exception || i % 8 == 0) driver.write(0x02, 1);
        if (exception && model == m68k::FpuModel::MC68882) driver.saveAndRestore(true);
    }
    return driver.sum;
}

} // namespace mc68881_sequence
