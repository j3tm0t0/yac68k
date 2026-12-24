// A model of the data cache of the MC68040, for cache_test.cpp: what each access does to the lines, and which calls of
// the Bus it makes. Written from the M68040 User's Manual, Rev. 1 (UM), section 4, without reading the core.
//
// Choices of yac68k (issue #166), where the manual is open:
// - The replacement counter starts at 0 in an empty cache. An access uses the value before its own increment, and a
//   replacement adds no second one. Accesses that pass the cache, or are noncachable or locked, don't count.
// - A line push writes long words 0 to 3 in this order; pushes have function code 5; the addresses of fills and pushes
//   are multiples of 4.
// - A dirty line that a noncachable access hits is invalid after the push (UM 4-7 "pushed from the cache"; UM 3-21 says
//   it for the locked accesses of table searches).
#pragma once
#include <stdint.h>
#include <string.h>

namespace model040 {

struct Call {
    char kind; // 'r' or 'w'
    int size;
    uint32_t addr, value;
    int fc;
    bool lock;
    bool operator==(const Call& o) const {
        return kind == o.kind && size == o.size && addr == o.addr && value == o.value && fc == o.fc && lock == o.lock;
    }
};

// Four banks of 64 KB, chosen by address bits 25 and 24, so that each transparent translation register has its own.
// The address runs on from the end of 16 MB of one bank to the start of the next one
struct Memory {
    uint8_t m[4][0x10000];
    uint8_t& at(uint32_t a) { return m[a >> 24 & 3][a & 0xffff]; }
    uint32_t get(uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | at(a + (uint32_t)i);
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) at(a + (uint32_t)i) = (uint8_t)(v >> (8 * (size - 1 - i)));
    }
};

enum Mode { WRITE_THROUGH = 0, COPYBACK = 1, SERIALIZED = 2, NONCACHABLE = 3, PAST = 4 }; // 0 to 3: CM (UM 3-6)

class DataCache {
public:
    struct Line {
        uint32_t tag; // address bits 31-10
        bool valid;
        uint8_t dirty; // bit n: long word n
        uint32_t lw[4];
    };
    Line lines[64][4];
    int counter;
    Memory memory;
    bool on;                          // DE of the CACR
    bool (*inhibited)(uint32_t line); // the device answers with TCI
    static const int CALLS = 256;
    Call log[CALLS];
    int count;
    int fills; // that the CPU has to ask Bus::cacheInhibit() for

    void empty() {
        memset(lines, 0, sizeof lines);
        counter = 0;
        count = fills = 0;
    }

    uint32_t read(uint32_t addr, int size, int fc, Mode mode, bool lock = false) {
        uint32_t v = 0;
        while (size > 0) { // an operand that crosses a line is two accesses (UM 4-3)
            const int n = part(addr, size);
            v = (n == 4 ? 0 : v << (8 * n)) | readPart(addr, n, fc, mode, lock);
            addr += (uint32_t)n;
            size -= n;
        }
        return v;
    }
    void write(uint32_t addr, int size, uint32_t v, int fc, Mode mode, bool lock = false) {
        while (size > 0) {
            const int n = part(addr, size);
            const uint32_t x = v >> (8 * (size - n));
            writePart(addr, n, n == 4 ? x : x & ((1u << (8 * n)) - 1), fc, mode, lock);
            addr += (uint32_t)n;
            size -= n;
        }
    }
    Line* find(uint32_t addr) {
        for (Line& l : lines[addr >> 4 & 63])
            if (l.valid && l.tag == addr >> 10) return &l;
        return nullptr;
    }

private:
    static int part(uint32_t addr, int size) {
        const int room = 16 - (int)(addr & 15);
        return size < room ? size : room;
    }
    void note(char kind, int size, uint32_t addr, uint32_t v, int fc, bool lock) {
        if (count < CALLS) log[count] = Call{kind, size, addr, v, fc, lock};
        count++;
    }
    // On the bus: aligned pieces (UM Table 7-3). Returns their number
    template <class F> static int pieces(uint32_t addr, int size, F f) {
        int n = 0;
        while (size > 0) {
            const int k = (addr & 1) || size == 1 ? 1 : (addr & 2) || size < 4 ? 2 : 4;
            f(addr, k, size -= k);
            addr += (uint32_t)k;
            n++;
        }
        return n;
    }
    uint32_t busRead(uint32_t addr, int size, int fc, bool lock) {
        pieces(addr, size, [&](uint32_t a, int k, int) { note('r', k, a, memory.get(a, k), fc, lock); });
        return memory.get(addr, size);
    }
    int busWrite(uint32_t addr, int size, uint32_t v, int fc, bool lock) {
        return pieces(addr, size, [&](uint32_t a, int k, int after) {
            const uint32_t x = v >> (8 * after), y = k == 4 ? x : x & ((1u << (8 * k)) - 1);
            note('w', k, a, y, fc, lock);
            memory.put(a, k, y);
        });
    }
    static uint8_t byteOf(const Line& l, uint32_t a) { return (uint8_t)(l.lw[a >> 2 & 3] >> (24 - 8 * (a & 3))); }
    static uint32_t take(const Line& l, uint32_t a, int size) {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | byteOf(l, a + (uint32_t)i);
        return v;
    }
    static void store(Line& l, uint32_t a, int size, uint32_t v, bool dirty) {
        for (int i = 0; i < size; i++) {
            const uint32_t b = a + (uint32_t)i, shift = 24 - 8 * (b & 3);
            uint32_t& w = l.lw[b >> 2 & 3];
            w = (w & ~(0xffu << shift)) | (v >> (8 * (size - 1 - i)) & 0xff) << shift;
            if (dirty) l.dirty |= (uint8_t)(1 << (b >> 2 & 3));
        }
    }
    // UM 4-13: one dirty long word alone, or the whole line
    void push(const Line& l, uint32_t set, bool lock) {
        const uint32_t base = l.tag << 10 | set << 4;
        const bool one = (l.dirty & (l.dirty - 1)) == 0;
        for (uint32_t i = 0; i < 4; i++) {
            if (one && l.dirty != 1 << i) continue;
            note('w', 4, base + 4 * i, l.lw[i], 5, lock);
            memory.put(base + 4 * i, 4, l.lw[i]);
        }
    }
    // The line of addr from memory, the long word of addr first (UM 4-11). The line, or nullptr if TCI came (UM 4-12)
    Line* fill(uint32_t addr, int fc, Line& buffer) {
        const uint32_t base = addr & ~15u, set = addr >> 4 & 63;
        fills++;
        buffer = Line{addr >> 10, true, 0, {0, 0, 0, 0}};
        for (uint32_t i = 0; i < 4; i++) {
            const uint32_t k = ((addr >> 2) + i) & 3;
            buffer.lw[k] = memory.get(base + 4 * k, 4);
            note('r', 4, base + 4 * k, buffer.lw[k], fc, false);
        }
        Line* victim = &lines[set][counter];
        for (int i = 3; i >= 0; i--)
            if (!lines[set][i].valid) victim = &lines[set][i];
        if (inhibited && inhibited(base)) {
            if (!victim->dirty) victim->valid = false; // UM 4-12, 7-37: only a dirty line is restored
            return nullptr;
        }
        const Line old = *victim;
        *victim = buffer;
        if (old.valid && old.dirty) push(old, set, false); // after the fill (UM 4-13)
        return victim;
    }
    // UM 4-7: a matching line leaves the cache before the access
    void leave(uint32_t addr, bool lock) {
        Line* l = find(addr);
        if (!l) return;
        if (l->dirty) push(*l, addr >> 4 & 63, lock);
        l->valid = false;
        l->dirty = 0;
    }
    void add(int n) { counter = (counter + n) & 3; }

    uint32_t readPart(uint32_t addr, int size, int fc, Mode mode, bool lock) {
        if (!on || mode == PAST) return busRead(addr, size, fc, lock);
        if (lock || mode == NONCACHABLE || mode == SERIALIZED) {
            leave(addr, lock);
            return busRead(addr, size, fc, lock);
        }
        const int halves = (addr & 7) + (uint32_t)size > 8 ? 2 : 1; // UM 4-4, 4-8
        uint32_t v;
        if (const Line* l = find(addr)) {
            v = take(*l, addr, size);
        } else {
            Line buffer;
            fill(addr, fc, buffer);
            v = take(buffer, addr, size);
        }
        add(halves);
        return v;
    }
    void writePart(uint32_t addr, int size, uint32_t v, int fc, Mode mode, bool lock) {
        if (!on || mode == PAST) {
            busWrite(addr, size, v, fc, lock);
        } else if (lock || mode == NONCACHABLE || mode == SERIALIZED) {
            leave(addr, lock);
            busWrite(addr, size, v, fc, lock);
        } else if (mode == WRITE_THROUGH) { // a hit changes no D bit (Table 4-4, V6 and D6), a miss loads nothing
            if (Line* l = find(addr)) store(*l, addr, size, v, false);
            add(busWrite(addr, size, v, fc, lock));
        } else {
            Line buffer;
            Line* l = find(addr);
            if (!l) l = fill(addr, fc, buffer);
            if (l) store(*l, addr, size, v, true);
            else busWrite(addr, size, v, fc, lock); // UM 4-13
            add(1);
        }
    }
};

} // namespace model040
