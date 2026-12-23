// A generated sequence of commands for src/fpu.cpp, used by fpu_test.cpp and on bare metal: every command word, enabled
// exceptions, conditions, FMOVEM. The checksum over everything that the FPU returns must be the same on all platforms.
#pragma once
#include "yac68k/detail/fpu.h"
#include "fpu_arith_cases.h"

namespace fpu_sequence {

const uint32_t kSteps = 20000;
const uint64_t kChecksum = 0x314fa0291138d6c9ULL;

struct Step {
    uint16_t word;       // command word, or predicate
    bool conditional;
    uint32_t address, dn;
    uint32_t data[3];
};

struct Result {
    int vector;
    uint32_t data[3];
    bool condition;
    uint64_t registers; // checksum of what FMOVEM stored
};

inline uint64_t add(uint64_t sum, uint64_t v) {
    sum = (sum ^ v) * 0x100000001b3ULL;
    return sum ^ sum >> 29;
}

class Generator {
public:
    explicit Generator(uint64_t seed) : cases_(seed), state_(seed * 2 + 1) {}

    Step next() {
        Step s;
        const uint64_t r = random();
        s.word = (uint16_t)r;
        s.conditional = (r >> 16 & 7) == 0;
        s.address = (uint32_t)(r >> 32);
        s.dn = (uint32_t)random();
        // An operand in the format of the command: extended precision in most cases, else any bits
        const fpu_cases::Case c = cases_.next();
        const uint64_t bits = random();
        s.data[0] = (uint32_t)c.src.signExp << 16 | (uint32_t)(bits & 0xffff);
        s.data[1] = (uint32_t)(c.src.mant >> 32);
        s.data[2] = (uint32_t)c.src.mant;
        if ((r >> 19 & 3) == 0) s.data[0] = (uint32_t)(bits >> 32);
        // Most commands do arithmetic
        if ((r >> 21 & 7) < 5) s.word &= 0x5fbf;
        return s;
    }

private:
    fpu_cases::Generator cases_;
    uint64_t state_;

    uint64_t random() {
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return state_ * 0x2545f4914f6cdd1dULL;
    }
};

inline Result run(m68k::fpu::Fpu& fpu, const Step& s) {
    using namespace m68k::fpu;
    Result r = {0, {s.data[0], s.data[1], s.data[2]}, false, 0};
    if (s.conditional) {
        r.vector = fpu.condition(s.word, s.address, r.condition);
    } else {
        const Command c = fpu.decode(s.word);
        if (c.transfer == kRegistersIn || c.transfer == kRegistersOut) {
            uint8_t list[8];
            const int count = fpu.registerList(c, s.dn, list);
            for (int i = 0; i < count; i++) {
                if (c.transfer == kRegistersOut) {
                    fpu.readRegister(list[i], r.data);
                    for (int j = 0; j < 3; j++) r.registers = add(r.registers, r.data[j]);
                } else {
                    r.data[0] += (uint32_t)i << 16;
                    fpu.writeRegister(list[i], r.data);
                }
            }
        } else {
            r.vector = fpu.execute(c, s.address, s.dn, r.data);
        }
    }
    if (r.vector) fpu.acknowledgeException();
    return r;
}

inline uint64_t add(uint64_t sum, const Result& r) {
    sum = add(sum, r.registers);
    sum = add(sum, (uint64_t)(uint32_t)r.vector << 1 | (r.condition ? 1 : 0));
    for (int i = 0; i < 3; i++) sum = add(sum, r.data[i]);
    return sum;
}

inline uint64_t add(uint64_t sum, const m68k::fpu::Fpu& fpu) {
    m68k::fpu::FpuState s;
    fpu.saveState(s);
    for (int i = 0; i < 8; i++) {
        sum = add(sum, s.fp[i].signExp);
        sum = add(sum, s.fp[i].mant);
    }
    sum = add(sum, (uint64_t)s.fpcr << 32 | s.fpsr);
    sum = add(sum, s.exceptional.signExp);
    sum = add(sum, s.exceptional.mant);
    return add(sum, (uint64_t)s.fpiar << 8 | (uint32_t)fpu.pendingException() << 2 | (uint32_t)s.pending << 1 | s.used);
}

inline uint64_t checksum(uint32_t steps) {
    m68k::fpu::Fpu fpu;
    Generator g(1);
    uint64_t sum = 0;
    for (uint32_t i = 0; i < steps; i++) {
        sum = add(sum, run(fpu, g.next()));
        if (i % 16 == 0) sum = add(sum, fpu);
    }
    return add(sum, fpu);
}

} // namespace fpu_sequence
