// A model of the FP instructions of the MC68040 as a CPU executes them: operation words, addressing modes, the order of
// the steps, exceptions and their stack frames, trace, RTE. What the FPU does with the operands is in
// tests/fpu_040_model.h.
//
// Sources:
// - UM: M68040 User's Manual, Rev. 1: 8-8 (odd branches), 8-9, 8-10 (privilege, trace), 8-11 (format error),
//   8-19 to 8-23 (priorities, frames), 9-20 to 9-22 (line F), 9-25, 9-26 (BSUN), 9-39 (FSAVE)
// - PRM: M68000 Family Programmer's Reference Manual, section 5 and 6-11 to 6-16 (instructions and their addressing
//   modes), 2-2 to 2-21 (addressing modes)
// - The rules published in yac68k issue #161, for the choices, which are marked here
//
// Written without reading the core.
#pragma once

#include <stdint.h>
#include <string.h>

#include "../fpu_040_model.h"

namespace fpucore {

using m68k::fpu::Extended;

const uint32_t kMask = 0xfffff; // 1 MB of memory, mirrored
const uint16_t kT1 = 0x8000, kT0 = 0x4000, kS = 0x2000, kM = 0x1000;

// Memory that can go back to an earlier state
class Memory {
public:
    uint8_t m[kMask + 1];
    static const int kJournal = 4096;
    uint32_t addr[kJournal];
    uint8_t old[kJournal];
    int count = 0;

    uint32_t get(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = v << 8 | m[(a + (uint32_t)i) & kMask];
        return v;
    }
    void put(uint32_t a, int size, uint32_t v) {
        for (int i = 0; i < size && count < kJournal; i++) {
            const uint32_t at = (a + (uint32_t)i) & kMask;
            addr[count] = at;
            old[count++] = m[at];
            m[at] = (uint8_t)(v >> (8 * (size - 1 - i)));
        }
    }
    void undo() {
        while (count > 0) {
            count--;
            m[addr[count]] = old[count];
        }
    }
};

struct Access { // one byte
    uint32_t addr;
    bool write;
    int fc;
    uint8_t value; // of a write, otherwise 0
    bool operator<(const Access& o) const {
        return addr != o.addr ? addr < o.addr : write != o.write ? o.write : fc != o.fc ? fc < o.fc : value < o.value;
    }
    bool operator==(const Access& o) const { return !(*this < o) && !(o < *this); }
};

struct Operand {
    enum Kind { kData, kAddress, kMemory, kImmediate } kind;
    int reg;
    uint32_t addr;
    int step; // of (An)+ and -(An): how An changes after the last access
};

// Columns of the addressing mode tables in the PRM
enum { kDn, kAn, kIndirect, kPostincrement, kPredecrement, kDisplacement, kIndexed, kShort, kLong, kPcDisplacement,
       kPcIndexed, kNumber, kNoMode };
inline int column(uint16_t op) {
    const int mode = op >> 3 & 7, reg = op & 7;
    return mode < 7 ? mode : reg < 5 ? kShort + reg : (int)kNoMode;
}
const unsigned kControlModes = 0x7e4, kControlAlterable = 0x1e4, kMemoryModes = 0xffc, kMemoryAlterable = 0x1fc;

struct Machine {
    Memory* mem;
    uint32_t d[8], a[7], usp, isp, msp;
    uint16_t sr;
    uint32_t pc;
    model040::State fpu;

    // What step() did
    uint32_t start;
    int vector;             // of the exception, or 0
    bool looseAccesses;     // not compared: RTE (what it reads of the frame)
    bool program;           // the operand and its pointers are in program space: relative to the PC (PRM 2-21 ff.; for the
                            // pointers a choice)
    uint32_t flowPc;        // the PC after the instruction itself, where it may have fetched already
    bool undocumented;      // the manuals don't say what this instruction does
    uint32_t savedAt;       // where FSAVE has written
    bool savedPacked;       // a frame with undefined fields
    int savedLength;
    static const int kTouched = 1024;
    Access touched[kTouched];
    int touches, body;      // body: how many belong to the instruction itself, not to the exception

    uint32_t& sp() { return !(sr & kS) ? usp : sr & kM ? msp : isp; }
    uint32_t& an(int r) { return r == 7 ? sp() : a[r]; }

    void touch(uint32_t addr, int size, bool write, uint32_t v) {
        const int fc = (sr & kS ? 5 : 1) + (program && !write ? 1 : 0);
        for (int i = 0; i < size && touches < kTouched; i++) {
            touched[touches++] = Access{addr + (uint32_t)i, write, fc, (uint8_t)(v >> (8 * (size - 1 - i)))};
        }
    }
    uint32_t read(uint32_t addr, int size) {
        touch(addr, size, false, 0);
        return mem->get(addr, size);
    }
    void write(uint32_t addr, int size, uint32_t v) {
        touch(addr, size, true, v);
        mem->put(addr, size, v);
    }
    uint16_t word() {
        pc += 2;
        return (uint16_t)mem->get(pc - 2, 2);
    }
    uint32_t longWord() {
        const uint32_t high = word();
        return high << 16 | word();
    }
    static uint32_t extend(uint32_t v) { return (v & 0xffff) | (v & 0x8000 ? 0xffff0000 : 0); }
    uint32_t displacement(uint32_t size) { return size < 2 ? 0 : size == 2 ? extend(word()) : longWord(); }

    // PRM Figure 2-9 and Table 2-2
    uint32_t indexed(uint32_t base) {
        const uint16_t e = word();
        const int r = e >> 12 & 7;
        uint32_t index = e & 0x8000 ? an(r) : d[r];
        if (!(e & 0x0800)) index = extend(index);
        index <<= e >> 9 & 3;
        if (!(e & 0x0100)) return base + index + (e & 0xff) - (e & 0x80 ? 0x100 : 0);
        const uint32_t select = e & 7;
        if (!(e & 0x30) || (e & 8) || select == 4 || ((e & 0x40) && select > 4)) undocumented = true; // reserved
        if (e & 0x0080) base = 0;
        if (e & 0x0040) index = 0;
        base += displacement(e >> 4 & 3);
        if (!(e & 7)) return base + index;
        const uint32_t outer = displacement(e & 3);
        return e & 4 ? read(base, 4) + index + outer : read(base + index, 4) + outer;
    }
    Operand ea(uint16_t op, int size) {
        const int r = op & 7;
        Operand o = {Operand::kMemory, r, 0, 0};
        const uint32_t base = pc;
        const int step = size == 1 && r == 7 ? 2 : size;
        switch (column(op)) {
        case kDn: o.kind = Operand::kData; break;
        case kAn: o.kind = Operand::kAddress; break;
        case kIndirect: o.addr = an(r); break;
        case kPostincrement:
            o.addr = an(r);
            o.step = step;
            break;
        case kPredecrement:
            o.addr = an(r) - (uint32_t)step;
            o.step = -step;
            break;
        case kDisplacement: o.addr = an(r) + extend(word()); break;
        case kIndexed: o.addr = indexed(an(r)); break;
        case kShort: o.addr = extend(word()); break;
        case kLong: o.addr = longWord(); break;
        case kPcDisplacement:
            o.addr = base + extend(word());
            program = true;
            break;
        case kPcIndexed:
            program = true;
            o.addr = indexed(base);
            break;
        default: // #<data>: a byte is the lower half of a word
            o.kind = Operand::kImmediate;
            o.addr = pc;
            pc += (uint32_t)(size + 1) & ~1u;
            break;
        }
        return o;
    }
    // Up to three long words, the first bytes in the upper bits
    void load(const Operand& o, int size, uint32_t data[3]) {
        data[0] = data[1] = data[2] = 0;
        if (o.kind == Operand::kData || o.kind == Operand::kAddress) {
            data[0] = (o.kind == Operand::kData ? d[o.reg] : an(o.reg)) << (32 - 8 * size);
            return;
        }
        const bool immediate = o.kind == Operand::kImmediate;
        const uint32_t from = o.addr + (immediate && size == 1 ? 1 : 0);
        for (int i = 0; i < size; i++) {
            const uint32_t b = immediate ? mem->get(from + (uint32_t)i, 1) : read(from + (uint32_t)i, 1);
            data[i / 4] |= b << (24 - 8 * (i & 3));
        }
    }
    void store(const Operand& o, int size, const uint32_t data[3]) {
        if (o.kind == Operand::kData) {
            const uint32_t keep = size == 4 ? 0 : ~(uint32_t)0 << (8 * size);
            d[o.reg] = (d[o.reg] & keep) | data[0] >> (32 - 8 * size);
        } else if (o.kind == Operand::kAddress) {
            an(o.reg) = data[0];
        } else {
            for (int i = 0; i < size; i++) write(o.addr + (uint32_t)i, 1, data[i / 4] >> (24 - 8 * (i & 3)) & 0xff);
        }
    }
    void finish(const Operand& o) {
        if (o.step) an(o.reg) += (uint32_t)o.step;
    }

    // UM 8-21 to 8-23. format 2 and 3 have an address after the format word
    void exception(int v, int format, uint32_t stacked, uint32_t address = 0) {
        body = touches;
        flowPc = pc;
        program = false;
        const uint16_t old = sr;
        sr = (uint16_t)((sr & ~(kT1 | kT0)) | kS);
        uint32_t& stack = sp();
        stack -= format ? 12 : 8;
        write(stack, 2, old);
        write(stack + 2, 4, stacked);
        write(stack + 6, 2, (uint32_t)(format << 12 | v * 4));
        if (format) write(stack + 8, 4, address);
        pc = read((uint32_t)v * 4, 4);
        vector = v;
    }
    // The address in the frame. Choices: 0 without an operand in memory; that of the first extension word for #<data>
    static uint32_t addressOf(const Operand& o) {
        return o.kind == Operand::kMemory || o.kind == Operand::kImmediate ? o.addr : 0;
    }

    void branch(uint32_t target, bool taken) {
        // UM 8-8, 8-22. Choice for FDBcc: as FBcc, also if it does not branch
        if (target & 1) exception(3, 2, start, target - 1);
        else if (taken) pc = target;
    }

    void lineF() {
        pc = start;
        exception(11, 0, start);
    }

    void step() {
        start = pc;
        vector = 0;
        looseAccesses = program = undocumented = savedPacked = false;
        savedLength = touches = 0;
        body = -1;
        const uint16_t traceBits = sr & (kT1 | kT0);
        const uint16_t op = word();
        const bool flow = op == 0x4e73 ? returnFromException() : instruction(op);
        if (body < 0) {
            body = touches;
            flowPc = pc;
        }
        // UM 8-10; 8-20: not after another exception. T1 T0 = 11 is reserved; as T1 (choice)
        if (!vector && ((traceBits & kT1) || (traceBits && flow))) {
            const int own = body;
            exception(9, 2, pc, start);
            body = own;
        }
    }

    // Returns whether trace on change of flow counts it (UM 8-10)
    bool instruction(uint16_t op) {
        const int type = op >> 6 & 7, col = column(op);
        const unsigned mode = 1u << col;
        if (op >> 9 != 0x79 || type > 5) return lineF(), false; // coprocessor ID 1
        if (type == 4) { // FSAVE (PRM 6-16)
            if (!(mode & (kControlAlterable | 1u << kPredecrement))) return lineF(), false;
            if (!(sr & kS)) return exception(8, 0, start), false;
            const model040::Frame f = model040::frameOf(fpu);
            const Operand o = ea(op, 4 * f.length);
            for (int i = 0; i < f.length; i++) write(o.addr + 4 * (uint32_t)i, 4, f.w[i]);
            savedAt = o.addr;
            savedLength = f.length;
            savedPacked = fpu.frame != m68k::fpu::kFrameNull && fpu.packed;
            finish(o);
            fpu.frameSaved();
            return true;
        }
        if (type == 5) { // FRESTORE (PRM 6-13)
            if (!(mode & (kControlModes | 1u << kPostincrement))) return lineF(), false;
            if (!(sr & kS)) return exception(8, 0, start), false;
            Operand o = ea(op, 0);
            uint32_t w[25] = {read(o.addr, 4)};
            const int length = model040::lengthOf(w[0] >> 16);
            if (!length) return exception(14, 0, start), false; // UM 8-11
            for (int i = 1; i < length; i++) w[i] = read(o.addr + 4 * (uint32_t)i, 4);
            model040::restore(fpu, w);
            if (col == kPostincrement) an(op & 7) += 4 * (uint32_t)length;
            return true;
        }
        if (type) return conditional(op, type, col);
        return general(op, col);
    }

    bool conditional(uint16_t op, int type, int col) {
        const bool counts = type == 1 && col == kAn;                       // FDBcc
        const bool traps = type == 1 && (op & 0x3f) >= 0x3a && (op & 0x3f) <= 0x3c; // FTRAPcc
        if (type == 1 && !counts && !traps && !(1u << col & (kMemoryAlterable | 1u << kDn))) return lineF(), false;
        if (fpu.pending) return exception(fpu.pending, 0, start), false;
        // Choice: the bits above the 32 conditions are ignored
        const uint16_t predicate = type == 1 ? word() : op;
        // FScc: the pointer of a memory indirect mode is read before BSUN is looked for (choice). UM 9-26 only has the
        // order of BSUN and "the conditional instruction"; an access error has the higher priority (UM 8-19)
        Operand o = {Operand::kData, 0, 0, 0};
        if (type == 1 && !counts && !traps) o = ea(op, 1);
        bool result = false;
        const int bsun = model040::conditional(fpu, predicate & 31, result);
        if (bsun) return exception(bsun, 0, start), false;
        if (type > 1) { // FBcc (PRM 5-22)
            const uint32_t base = pc;
            const uint32_t target = base + (type == 2 ? extend(word()) : longWord());
            branch(target, result);
            return result;
        }
        if (counts) { // PRM 5-34: from the address of the displacement word
            const uint32_t base = pc;
            const uint32_t target = base + extend(word());
            bool taken = false;
            if (!result) {
                const uint32_t left = (d[op & 7] - 1) & 0xffff;
                d[op & 7] = (d[op & 7] & 0xffff0000) | left;
                taken = left != 0xffff;
            }
            branch(target, taken);
            return true;
        }
        if (traps) { // PRM 5-146
            pc += (op & 7) == 2 ? 2 : (op & 7) == 3 ? 4 : 0;
            if (result) exception(7, 2, pc, start);
            return false;
        }
        const uint32_t data[3] = {result ? 0xff000000 : 0, 0, 0};
        store(o, 1, data);
        finish(o);
        return false;
    }

    bool general(uint16_t op, int col) {
        static const int kLengths[8] = {4, 4, 12, 12, 2, 8, 1, 12}; // L S X P W D B P
        const uint16_t cmd = word();
        const unsigned mode = 1u << col;
        const int opclass = cmd >> 13, format = cmd >> 10 & 7;
        const bool constant = opclass == 2 && format == 7;
        const uint32_t none[3] = {0, 0, 0};
        uint32_t data[3] = {0, 0, 0};
        switch (opclass) {
        case 0:
        case 2: { // PRM 5-73 to 5-75
            const bool known = constant || model040::opmode(cmd & 0x7f).where != model040::kIllegalCode;
            if (!known) return lineF(), false;
            const int size = kLengths[format];
            Operand o = {Operand::kData, 0, 0, 0};
            const bool operand = opclass == 2 && !constant; // otherwise the mode is not looked at (choice)
            if (operand && !(mode & (kMemoryModes | (size <= 4 ? 1u : 0u)))) return lineF(), false;
            if (fpu.pending) return exception(fpu.pending, 0, start), false;
            if (operand) {
                o = ea(op, size);
                load(o, size, data);
            }
            const int v = model040::operate(fpu, cmd, start, operand ? data : none);
            finish(o);
            if (v) exception(v, 2, pc, addressOf(o)); // UM 9-21
            return false;
        }
        case 3: { // PRM 5-76 to 5-79
            const int size = kLengths[format];
            if (!(mode & (kMemoryAlterable | (size <= 4 ? 1u : 0u)))) return lineF(), false;
            if (fpu.pending) return exception(fpu.pending, 0, start), false;
            const Operand o = ea(op, size);
            const model040::Outcome out = model040::store(fpu, cmd, start);
            if (out.stores) store(o, size, out.data);
            finish(o);
            if (out.vector) exception(out.vector, 3, pc, addressOf(o)); // UM 8-23
            return false;
        }
        case 4:
        case 5: { // PRM 5-81, 5-92, 5-93
            const bool out = opclass == 5;
            const int list = format ? format : 1; // choice: an empty list is FPIAR
            const int count = (list & 1) + (list >> 1 & 1) + (list >> 2);
            unsigned modes = out ? kMemoryAlterable : kMemoryModes;
            if (count == 1) modes |= 1u << kDn;
            if (list == 1) modes |= 1u << kAn;
            if (!(mode & modes)) return lineF(), false;
            if (fpu.pending) return exception(fpu.pending, 0, start), false;
            const Operand o = ea(op, 4 * count);
            if (!out) load(o, 4 * count, data);
            model040::moveControl(fpu, cmd, data);
            if (out) store(o, 4 * count, data);
            finish(o);
            return count > 1; // choice: FMOVEM is two or three registers
        }
        case 6:
        case 7: { // PRM 5-85 to 5-88
            const bool out = opclass == 7, down = col == kPredecrement;
            const unsigned modes = out ? kControlAlterable | 1u << kPredecrement : kControlModes | 1u << kPostincrement;
            if (!(mode & modes)) return lineF(), false;
            if (fpu.pending) return exception(fpu.pending, 0, start), false;
            if (down == ((cmd & 0x1000) != 0)) undocumented = true;
            const uint32_t list = cmd & 0x0800 ? d[cmd >> 4 & 7] : cmd;
            Operand o = ea(op, 0);
            fpu.used = true;
            for (int i = 0; i < 8; i++) {
                if (!(list >> (7 - i) & 1)) continue;
                Extended& x = fpu.fp[down ? 7 - i : i];
                if (down) o.addr -= 12;
                if (out) {
                    write(o.addr, 4, (uint32_t)x.signExp << 16);
                    write(o.addr + 4, 4, (uint32_t)(x.mant >> 32));
                    write(o.addr + 8, 4, (uint32_t)x.mant);
                } else {
                    x.signExp = (uint16_t)(read(o.addr, 4) >> 16);
                    const uint64_t upper = read(o.addr + 4, 4);
                    x.mant = upper << 32 | read(o.addr + 8, 4);
                }
                if (!down) o.addr += 12;
            }
            if (down || col == kPostincrement) an(op & 7) = o.addr;
            return true;
        }
        default: lineF(); return false; // opclass 1
        }
    }

    // RTE in supervisor mode from a frame of format 0, 2 or 3 (UM 8-21 to 8-23)
    bool returnFromException() {
        looseAccesses = true;
        uint32_t& stack = sp();
        const uint32_t at = stack;
        const uint16_t newSr = (uint16_t)read(at, 2);
        const uint32_t newPc = read(at + 2, 4);
        const int format = (int)(read(at + 6, 2) >> 12);
        const uint32_t address = format ? mem->get(at + 8, 4) : 0;
        stack += format ? 12 : 8;
        sr = newSr & 0xf71f;
        pc = newPc;
        // Choice: the address field is that of the old frame
        if (format == 3 && fpu.pending && fpu.trap.t) exception(fpu.pending, 3, pc, address);
        return true;
    }
};

} // namespace fpucore
