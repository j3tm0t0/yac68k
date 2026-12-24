// A model of the FP instructions of the MC68060 as a CPU executes them: operation words, addressing modes, the order of
// the checks, exceptions and their stack frames, trace, RTE, and the FPU disabled by PCR. What the FPU does with the
// operands is in tests/fpu_060_model.h. The addressing modes are those of the MC68040 (tests/m68040/fpu_core_model.h).
//
// Sources:
// - UM: M68060 User's Manual (M68060UM/AD, Rev. 1): 3-5 (PCR), 6-19 to 6-25 and 6-35 to 6-37 (FP exceptions, state
//   frames), 8-8 to 8-11 (line F, privilege, trace, format error), 8-17 (priorities), 8-19 to 8-21 (RTE, frames), D-14
//   to D-17 (FRESTORE, FSAVE)
// - PRM: M68000 Family Programmer's Reference Manual, section 5 and 6-11 to 6-16
// - The design on yac68k issue #18, section 3, for the choices, which are marked here
//
// Written without reading the core.
#pragma once

#include "../fpu_060_model.h"
#include "../m68040/fpu_core_model.h"

namespace fpucore060 {

using fpucore::kPostincrement;
using fpucore::kPredecrement;
using fpucore::Operand;

const uint16_t kT = 0x8000, kS = 0x2000, kM = 0x1000;
const uint16_t kSrBits = 0xb71f; // UM Figure 3-4: no bit 14

struct Machine : fpucore::Machine {
    model060::State state; // `fpu` of the base is not used
    bool disabled;         // PCR.DFP

    // What step() did
    bool returned; // RTE

    void step() {
        start = pc;
        vector = 0;
        looseAccesses = relative = undocumented = savedPacked = returned = false;
        savedLength = touches = 0;
        body = -1;
        const bool trace = (sr & kT) != 0;
        const uint16_t op = word();
        if (op == 0x4e73) returnFromException();
        else instruction(op);
        if (body < 0) {
            body = touches;
            flowPc = pc;
        }
        // UM 8-11: not after another exception
        if (!vector && trace) {
            const int own = body;
            exception(9, 2, pc, start);
            body = own;
        }
    }

private:
    void ownException(int v, int format, uint32_t address) { exception(v, format, pc, address); }
    void before(int v) { exception(v, 0, start); }

    // UM 8-9, 8-21: the PC of the next instruction, the address of the operand and the PC of the instruction
    void disabledException(uint32_t address) {
        body = touches;
        flowPc = pc;
        const uint16_t old = sr;
        sr = (uint16_t)((sr & ~kT) | kS);
        uint32_t& stack = sp();
        stack -= 16;
        write(stack, 2, old);
        write(stack + 2, 4, pc);
        write(stack + 6, 2, 0x4000 | 11 * 4);
        write(stack + 8, 4, address);
        write(stack + 12, 4, start);
        pc = read(11 * 4, 4);
        vector = 11;
    }
    // The operand of an instruction while the FPU is disabled: An stays (UM 8-9)
    void disabledOperand(uint16_t op, int size, bool extended) {
        const Operand o = ea(op, size);
        uint32_t address = o.kind == Operand::kMemory ? o.addr : 0; // choice: 0 also for #<data>
        if (extended && fpucore::column(op) == kPredecrement) address = an(op & 7) - 4; // UM 8-9: not An - 12
        disabledException(address);
    }

    void instruction(uint16_t op) {
        const int type = op >> 6 & 7, col = fpucore::column(op);
        if (op >> 9 != 0x79 || type > 5) return lineF(); // coprocessor ID 1
        if (type >= 4) return stateFrame(op, col, type == 4);
        if (type) return conditional(op, type, col);
        general(op, col);
    }

    void stateFrame(uint16_t op, int col, bool save) {
        const unsigned modes = save ? fpucore::kControlAlterable | 1u << kPredecrement
                                    : fpucore::kControlModes | 1u << kPostincrement; // UM D-15, D-18
        if (!(modes >> col & 1)) return lineF();
        // Choice for user mode: before the privilege violation. UM 3-5 has "any attempt to execute a floating-point
        // instruction", 8-10 the privilege violation without a condition, and Table 8-3 no FPU disabled
        if (disabled) return disabledOperand(op, 12, false);
        if (!(sr & kS)) return before(8); // UM 8-10
        const Operand o = ea(op, 12);
        if (save) {
            const model060::Frame f = model060::frameOf(state);
            for (int i = 0; i < 3; i++) write(o.addr + 4 * (uint32_t)i, 4, f.w[i]);
            savedAt = o.addr;
            savedLength = 3;
            finish(o);
            state.frameSaved(); // UM 6-36
            return;
        }
        uint32_t w[3] = {read(o.addr, 4), 0, 0};
        if (!model060::isFrame(w[0])) return before(14); // UM 8-11
        w[1] = read(o.addr + 4, 4);
        w[2] = read(o.addr + 8, 4);
        model060::restore(state, w);
        finish(o);
    }

    void conditional(uint16_t op, int type, int col) {
        const bool counts = type == 1 && col == fpucore::kAn;                       // FDBcc
        const bool traps = type == 1 && (op & 0x3f) >= 0x3a && (op & 0x3f) <= 0x3c; // FTRAPcc
        const unsigned modes = fpucore::kMemoryAlterable | 1u << fpucore::kDn;
        if (type == 1 && !counts && !traps && !(modes >> col & 1)) return lineF();
        if (state.pending && !disabled) return before(state.pending); // UM 6-20, 6-24
        const uint16_t predicate = type == 1 ? word() : op;
        if (type > 1) { // FBcc
            bool result = false;
            // Choice: BSUN also comes before the address error of an odd target
            const int bsun = disabled ? 0 : model060::conditional(state, predicate & 31, result);
            if (bsun) return before(bsun); // UM 6-24
            const uint32_t base = pc;
            const uint32_t target = base + (type == 2 ? extend(word()) : longWord());
            if (disabled) return disabledException(0);
            return branch(target, result);
        }
        // UM Table 6-11: software. BSUN is its business too (6-24)
        if (counts || traps) {
            pc += counts || (op & 7) == 2 ? 2 : (op & 7) == 3 ? 4 : 0;
            if (disabled) return disabledException(0);
            model060::unimplementedConditional(state, start);
            return ownException(11, 2, 0); // choice: there is no operand
        }
        if (disabled) return disabledOperand(op, 1, false);
        const Operand o = ea(op, 1);
        model060::unimplementedConditional(state, start);
        ownException(11, 2, addressOf(o)); // An does not change (choice)
    }

    void general(uint16_t op, int col) {
        static const int kLengths[8] = {4, 4, 12, 12, 2, 8, 1, 12}; // L S X P W D B P
        const uint16_t cmd = word();
        const int opclass = cmd >> 13, format = cmd >> 10 & 7;
        const bool constant = opclass == 2 && format == 7; // FMOVECR
        const bool immediate = col == fpucore::kNumber;
        const int size = kLengths[format];
        const bool extended = format == 2;
        uint32_t data[3] = {0, 0, 0};
        // A word or a mode that does not exist is no FP instruction (UM 8-9)
        const int list = format ? format : 1; // of control registers. Choice: an empty list is FPIAR
        const int count = (list & 1) + (list >> 1 & 1) + (list >> 2);
        unsigned modes = 0xfff;
        switch (opclass) {
        case 0: break; // choice: the mode is not looked at
        case 1: modes = 0; break;
        case 2:
            if (!constant) modes = fpucore::kMemoryModes | (size <= 4 ? 1u : 0u);
            break;
        case 3: modes = fpucore::kMemoryAlterable | (size <= 4 ? 1u : 0u); break;
        case 4:
        case 5:
            modes = opclass == 5 ? fpucore::kMemoryAlterable : fpucore::kMemoryModes;
            if (count == 1) modes |= 1u << fpucore::kDn;
            if (list == 1) modes |= 1u << fpucore::kAn;
            break;
        case 6: modes = fpucore::kControlModes | 1u << kPostincrement; break;
        default: modes = fpucore::kControlAlterable | 1u << kPredecrement; break;
        }
        const bool operand = opclass > 1 && !constant;
        if (operand || opclass == 1) {
            if (!(modes >> col & 1)) return lineF();
        }
        if ((opclass == 0 || opclass == 2) && !constant && model060::kindOf(cmd & 0x7f) == model060::kIllegalWord) {
            return lineF();
        }
        const bool down = col == kPredecrement, registers = opclass >= 6;
        if (registers && down == ((cmd & 0x1000) != 0)) undocumented = true;

        if (disabled) { // UM 8-9
            if (!operand) return disabledException(0);
            return disabledOperand(op, registers ? 12 : opclass >= 4 ? 4 * count : size, registers || extended);
        }
        if (state.pending) return before(state.pending); // UM 6-20
        // UM 6-22, 8-8; Table 8-3: before an unimplemented instruction
        const bool dynamic = registers && (cmd & 0x0800);
        if (dynamic || (immediate && ((opclass == 2 && !constant && size == 12) || (opclass == 4 && count > 1)))) {
            pc = start;
            return before(60);
        }
        if (opclass <= 2) {
            const bool software = constant || model060::kindOf(cmd & 0x7f) == model060::kSoftware;
            Operand o = {Operand::kData, 0, 0, 0};
            if (operand) {
                o = ea(op, size);
                if (!software && format != 3) { // the operand is not read (UM 6-21)
                    load(o, size, data);
                    finish(o);
                }
            }
            const model060::Outcome out = model060::operate(state, cmd, start, data);
            if (out.vector) ownException(out.vector, out.frame, addressOf(o));
            return;
        }
        if (opclass == 3) {
            const Operand o = ea(op, size);
            const model060::Outcome out = model060::store(state, cmd, start);
            if (out.stores) store(o, size, out.data);
            // Choices: with frame $2 An stays, with frame $3 it has changed
            if (!out.vector || out.frame == 3) finish(o);
            if (out.vector) ownException(out.vector, out.frame, addressOf(o)); // UM 8-20
            return;
        }
        if (opclass <= 5) {
            const Operand o = ea(op, 4 * count);
            if (opclass == 4) load(o, 4 * count, data);
            model060::moveControl(state, cmd, data);
            if (opclass == 5) store(o, 4 * count, data);
            finish(o);
            return;
        }
        moveRegisters(op, cmd, down, opclass == 7);
    }

    void moveRegisters(uint16_t op, uint16_t cmd, bool down, bool out) { // PRM 5-85 to 5-88
        Operand o = ea(op, 0);
        state.used = true;
        for (int i = 0; i < 8; i++) {
            if (!(cmd >> (7 - i) & 1)) continue;
            m68k::fpu::Extended& x = state.fp[down ? 7 - i : i];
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
        if (down || fpucore::column(op) == kPostincrement) an(op & 7) = o.addr;
    }

    // In supervisor mode from a frame of format 0, 2, 3 or 4 to an even address (UM 8-19 to 8-21)
    void returnFromException() {
        looseAccesses = returned = true;
        const uint32_t at = sp();
        const uint16_t newSr = (uint16_t)read(at, 2);
        const uint32_t newPc = read(at + 2, 4);
        const int format = (int)(read(at + 6, 2) >> 12);
        const uint32_t address = format ? mem->get(at + 8, 4) : 0;
        sp() += format == 0 ? 8u : format == 4 ? 16u : 12u;
        sr = newSr & kSrBits;
        pc = newPc;
        // UM 8-20: a post-instruction exception. By Table 6-10 vectors 48 and 50 never are one. Choices: any other
        // counts; the address field is that of the old frame; not while the FPU is disabled
        const bool after = state.pending && state.pending != 48 && state.pending != 50;
        if (format == 3 && after && !disabled) exception(state.pending, 3, pc, address);
    }
};

} // namespace fpucore060
