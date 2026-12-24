// Memory with translation tables for the tests of the MC68040's MMU.
#pragma once

#include <stdint.h>

#include <map>

#include "mmu_model.h"

namespace mmu040 {

// The same numbers on every machine
class Random {
public:
    explicit Random(uint64_t seed) : state_(seed * 2 + 1) {}
    uint32_t next() { // xorshift64*
        state_ ^= state_ >> 12;
        state_ ^= state_ << 25;
        state_ ^= state_ >> 27;
        return (uint32_t)(state_ * 0x2545f4914f6cdd1dull >> 32);
    }
    int below(int n) { return (int)(next() % (uint32_t)n); }
    bool chance(int percent) { return below(100) < percent; }

private:
    uint64_t state_;
};

// The long words that were never written read as `fill`, or, with a seed, as a value that depends only on the seed and
// the address. So every address has a descriptor, and two memories with the same seed are equal: a test can run a core
// on one and the model on the other with any address, and compare results, accesses and the words that were written.
class TableMemory : public Memory {
public:
    std::map<uint32_t, uint32_t> words;
    uint32_t fill = 0;
    uint64_t seed = 0;
    int failAt = -1; // the access with this number (from 0) ends with a bus error. -1: none
    int accesses = 0;

    uint32_t peek(uint32_t address) const {
        const std::map<uint32_t, uint32_t>::const_iterator it = words.find(address);
        if (it != words.end()) return it->second;
        if (!seed) return fill;
        Random r(seed ^ (uint64_t)address << 20 ^ address);
        r.next();
        // Type 3 is resident as a table and as a page descriptor. Few W and S, so that searches differ
        const int type = r.below(16);
        uint32_t v = r.next() & ~3u;
        if (r.chance(75)) v &= ~kW;
        if (r.chance(75)) v &= ~kS;
        if (!(v & kU)) v &= ~kM; // no page descriptor may have M without U (UM 3-12)
        return v | (type == 0 ? 0u : type == 1 ? 1u : type < 5 ? 2u : 3u);
    }

    bool read(uint32_t address, uint32_t& value) override {
        value = peek(address); // also with a bus error, where nobody may use it
        return accesses++ != failAt;
    }
    bool write(uint32_t address, uint32_t value) override {
        if (accesses++ == failAt) return false;
        words[address] = value;
        return true;
    }
};

} // namespace mmu040
