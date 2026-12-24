// Memory with translation tables, and random MMU registers, for the tests of the MC68030's MMU.
#pragma once

#include <stdint.h>

#include <map>

#include "mmu_model.h"

namespace mmu_model {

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
        // 1 of 16 is invalid, 3 page descriptors, 12 tables. Few descriptors with WP or S, so that searches differ
        const int type = r.below(16);
        uint32_t v = r.next() & ~3u;
        if (r.chance(75)) v &= ~kWp;
        if (r.chance(75)) v &= ~kS;
        return v | (type == 0 ? kInvalid : type < 4 ? kPage : type < 10 ? kShort : kLong);
    }

    bool read(uint32_t address, uint32_t& value) override {
        value = peek(address); // also with a bus error, where nobody may use it
        if (accesses++ == failAt) return false;
        return true;
    }
    bool write(uint32_t address, uint32_t value) override {
        if (accesses++ == failAt) return false;
        words[address] = value;
        return true;
    }
};

// A TC that PMOVE accepts, with E = 1, and any values after a TIx of zero
inline uint32_t randomTc(Random& r) {
    for (;;) {
        const uint32_t tc = kTcE | (r.next() & (kTcSre | kTcFcl | 0x007fffff)) | 0x00800000;
        // The first TIx fields from the rest of the sum, so that this does not take long
        int rest = 32 - (int)(tc >> 20 & 15) - (int)(tc >> 16 & 15);
        uint32_t fields = tc & 0xffff;
        const int levels = 1 + r.below(4);
        for (int i = 0; i < levels; i++) {
            const int shift = 12 - 4 * i, left = levels - 1 - i;
            int bits = left ? 1 + r.below(15) : rest;
            if (bits > rest - left || bits > 15 || bits < 1) bits = 0;
            fields = (fields & ~(15u << shift)) | (uint32_t)bits << shift;
            rest -= bits;
            if (!bits) break;
        }
        if (levels < 4) fields &= ~(15u << (12 - 4 * levels));
        const uint32_t result = (tc & 0xffff0000) | fields;
        if (Mmu::validTc(result)) return result;
    }
}

} // namespace mmu_model
