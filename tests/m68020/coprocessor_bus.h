// A Bus with 1 MB of memory and a coprocessor that follows a script, for the tests of the MC68020's coprocessor
// interface. The coprocessor computes nothing and checks nothing: for each register it returns the values that the test
// has queued. All accesses go to one log, so a test can compare the whole dialog.
#pragma once

#include <stdint.h>
#include <string.h>

#include <deque>
#include <initializer_list>
#include <vector>

#include "coprocessor_opcodes.h"
#include "yac68k/m68k.h"

namespace coprocessor {

struct Access {
    uint32_t address;
    int size;
    bool write;
    int fc; // 7: CPU space
    uint32_t value;

    bool operator==(const Access& o) const {
        return address == o.address && size == o.size && write == o.write && fc == o.fc && value == o.value;
    }
};

class ScriptedBus : public m68k::Bus {
public:
    uint8_t memory[0x100000];
    std::vector<Access> log;
    // Accesses to the program are not in the log unless this is set: prefetching is not the subject here
    bool logProgram = false;

    // The coprocessors that exist, a bit for each ID. The others end their cycles with a bus error.
    uint8_t present = 1 << 1;
    // What the reads of each register return, in this order, in the low bits. A read without a value left is an error
    // of the core or of the script: it returns ones and counts in `unexpected`.
    std::deque<uint32_t> reads[0x20];
    int unexpected = 0;

    // The access with this number (from 0, memory and CPU space together, as logged) ends with a bus error. -1: none.
    // It is logged, but has no effect and takes no value from the script. Set cpu for memory: Cpu::busError().
    int failAt = -1;
    // The CPU space accesses fail with Cpu::busError() instead of the result false
    bool failByCall = false;
    m68k::Cpu* cpu = nullptr;

    // The operation word that a breakpoint acknowledge cycle (BKPT, CPU space type 0) returns; -1: none, a bus error
    int breakpoint = -1;

    int acknowledged = 0;                    // interrupts
    int interruptAfter = -1, interruptLevel = 0; // raises IPL when the log has this number of accesses. Needs cpu

    ScriptedBus() { memset(memory, 0, sizeof memory); }

    void clear() {
        log.clear();
        for (std::deque<uint32_t>& r : reads) r.clear();
        unexpected = acknowledged = 0;
        failAt = interruptAfter = -1;
        failByCall = false;
        breakpoint = -1;
    }
    void answer(Register reg, std::initializer_list<uint32_t> values) {
        reads[reg].insert(reads[reg].end(), values.begin(), values.end());
    }
    // Whether the core has read everything that the script has, and nothing else
    bool finished() const {
        for (const std::deque<uint32_t>& r : reads) {
            if (!r.empty()) return false;
        }
        return unexpected == 0;
    }
    // The accesses to coprocessors only
    std::vector<Access> dialog() const {
        std::vector<Access> d;
        for (const Access& a : log) {
            if (a.fc == 7) d.push_back(a);
        }
        return d;
    }

    uint32_t peek(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | memory[(a + (uint32_t)i) & 0xfffff];
        return v;
    }
    void poke(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size; i++) memory[(a + (uint32_t)i) & 0xfffff] = (uint8_t)(v >> 8 * (size - 1 - i));
    }

    uint8_t read8(uint32_t a, int fc) override { return (uint8_t)read(a, 1, fc); }
    uint16_t read16(uint32_t a, int fc) override { return (uint16_t)read(a, 2, fc); }
    uint32_t read32(uint32_t a, int fc) override { return read(a, 4, fc); }
    void write8(uint32_t a, uint8_t v, int fc) override { write(a, 1, v, fc); }
    void write16(uint32_t a, uint16_t v, int fc) override { write(a, 2, v, fc); }
    void write32(uint32_t a, uint32_t v, int fc) override { write(a, 4, v, fc); }
    int interruptAck(int) override {
        acknowledged++;
        if (cpu) cpu->setIPL(0);
        return -1; // autovector
    }

    bool cpuSpaceRead(uint32_t a, int size, uint32_t& value) override {
        if (a < 0x20 && breakpoint >= 0) { // a breakpoint acknowledge cycle
            note(a, size, false, 7, 0);
            value = (uint32_t)breakpoint;
            log.back().value = value;
            interrupt();
            return true;
        }
        const bool fails = note(a, size, false, 7, 0) || !answers(a);
        if (fails) return fail(a, false);
        std::deque<uint32_t>& script = reads[a & 0x1f];
        if (script.empty()) {
            unexpected++;
            value = 0xffffffff;
        } else {
            value = script.front();
            script.pop_front();
        }
        log.back().value = value;
        interrupt();
        return true;
    }
    bool cpuSpaceWrite(uint32_t a, int size, uint32_t value) override {
        const bool fails = note(a, size, true, 7, value) || !answers(a);
        if (fails) return fail(a, true);
        interrupt();
        return true;
    }

private:
    bool answers(uint32_t a) const { return a >> 16 == 2 && (present >> (a >> 13 & 7) & 1) && !(a & 0x1fe0); }
    bool fail(uint32_t a, bool write) {
        if (failByCall && cpu) cpu->busError(a, write, 7);
        return false;
    }
    // Whether the access has to fail
    bool note(uint32_t a, int size, bool write, int fc, uint32_t value) {
        if (!logProgram && (fc == 2 || fc == 6)) return false;
        log.push_back(Access{a, size, write, fc, value});
        return (int)log.size() - 1 == failAt;
    }
    void interrupt() {
        if (cpu && interruptAfter >= 0 && (int)log.size() == interruptAfter) cpu->setIPL(interruptLevel);
    }
    uint32_t read(uint32_t a, int size, int fc) {
        const uint32_t value = peek(a, size);
        if (note(a, size, false, fc, value) && cpu) cpu->busError(a, false, fc);
        interrupt();
        return value;
    }
    void write(uint32_t a, int size, uint32_t v, int fc) {
        if (note(a, size, true, fc, v)) {
            if (cpu) cpu->busError(a, true, fc);
            return;
        }
        poke(a, size, v);
        interrupt();
    }
};

} // namespace coprocessor
