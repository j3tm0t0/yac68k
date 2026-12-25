// MC68040: the floating-point instructions, Core<MODEL> with MODEL == 4 (included from m68k_ops.inc). The core finds
// the operands and takes the exceptions; everything else is in the M68040Fpu that the program supplies
// (yac68k/m68040_fpu.h).
//
// The FPU is called through the pointers in it, and no function here has "fpu" in its name or a type of the FPU among
// its parameters, so that a program without the FPU has none of its symbols (tests/baremetal, check-without-fpu).
//
// Sources: M68040 User's Manual (UM40) section 9 and 8.4.4, and the PRM, section 5 and 6. The choices are in
// docs/fpu.md, "In the CPU".
//
// - An addressing mode that the instruction does not have, as an unknown command word: line F, frame $0, with nothing
//   before it (UM40 9-20).
// - An exception of an earlier instruction comes next: frame $0 with the address of this one (UM40 9-24 ff).
//   Then the extension words and the accesses to memory, and only after the last one An, so that a bus error in them
//   leaves the FPU and An unchanged. The fetch of the words after the instruction is not among them: as in the integer
//   instructions, it comes last, when the instruction is complete.
// - An exception of the instruction itself comes at its end, with the address of the next one: frame $2 for an
//   instruction that the chip does not have (UM40 9-21), $3 for FMOVE to memory or Dn (UM40 8-23).
// - The MC68LC040 and MC68EC040 have no FPU, and fpu040_ can be nullptr: fpMissing040().

namespace m68k {
namespace detail {

// ---------------------------------------------------------------- exceptions

// The frames with an effective address: $2 (vector 11) and $3 (vectors 49 to 55), and without the FPU $4 (vector 11),
// which has the address of the instruction, faulted, too. As exception020(), without a trace
template <int MODEL>
void Core<MODEL>::fpException040(int format, int vector, uint32_t pc, uint32_t address, uint32_t faulted) {
    t020_.exc = (int16_t)vector; // the unit's time (src/m68040_timing.inc)
    t020_.special = true;
    noTrace_ = true;
    setFaultPc(pc_);
    rememberSystem040(frameInstr_); // for a bus error on the frame (src/m68040_fault.inc)
    const uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = t0flag_ = false;
    idle(4);
    const uint32_t sp = a_[7] -= format == 4 ? 16 : 12;
    writeRestart<4>(sp, (uint32_t)old << 16 | pc >> 16);
    writeRestart<4>(sp + 4, pc << 16 | formatWord(format, vector));
    writeRestart<4>(sp + 8, address);
    if (format == 4) writeRestart<4>(sp + 12, faulted);
    jumpVector(readVector(vector));
}

// RTE from a frame $3 with another post-instruction exception pending, after FRESTORE of a frame with T set (UM40
// 8-23): it is taken at once, as if the instruction before the one returned to had caused it, with the address of the
// old frame (a choice). False if there is none; then RTE goes on as usual
template <int MODEL> bool Core<MODEL>::fpRte040(uint32_t sp, uint16_t sr, uint32_t pc) {
    if (!hasFp040()) return false;
    const int vector = fpu040_->calls_->pendingPostInstruction(*fpu040_);
    if (!vector) return false;
    const uint32_t address = read<4>(sp + 8);
    a_[7] = sp + 12;
    setSR(sr);
    fpException040(3, vector, pc, address);
    return true;
}

// A bus error (group0()) or an addressing mode that does not exist (reservedEa()) in an instruction that has begun in
// the FPU
template <int MODEL> void Core<MODEL>::undoFp040() { fpu040_->calls_->undoStore(*fpu040_); }

// ---------------------------------------------------------------- operands

// What An changes by for an operand of len bytes: a byte keeps A7 even
template <int MODEL> uint32_t Core<MODEL>::fpStep040(uint16_t op, int len) {
    return len == 1 && REG == 7 ? 2 : (uint32_t)len;
}

// The address of an operand of len bytes in memory. (An)+ and -(An) do not change An yet: fpFinishAn040()
template <int MODEL> uint32_t Core<MODEL>::fpAddress040(uint16_t op, int len) {
    if (MODE == 3) return a_[REG];
    if (MODE == 4) return a_[REG] - fpStep040(op, len);
    return ea<4>(MODE, REG);
}
template <int MODEL> void Core<MODEL>::fpFinishAn040(uint16_t op, int len) {
    if (MODE != 3 && MODE != 4) return;
    remember040(REG); // for a bus error on the frame of an exception
    a_[REG] += MODE == 3 ? fpStep040(op, len) : 0u - fpStep040(op, len);
}

// Reads the operand of len bytes to data, the first byte in the highest bits. Returns its address for the exception
// frame: that of the first extension word if it is immediate, 0 for a register (choices). isDouble, control (control
// registers, long words each): only for the 68060
template <int MODEL>
uint32_t Core<MODEL>::fpRead040(uint16_t op, int len, uint32_t* data, bool isDouble, bool control) {
    if (MODE <= 1) {
        data[0] = (MODE ? a_[REG] : d_[REG]) << (32 - 8 * len);
        return 0;
    }
    if (MODE == 7 && REG == 4) {
        const uint32_t addr = pc_ + 2;
        if (len <= 2) data[0] = (uint32_t)readExt() << (32 - 8 * len); // a byte is the low half of the word
        for (int i = 0; i < len / 4; i++) data[i] = readExtLong();
        return addr;
    }
    const uint32_t addr = fpAddress040(op, len); // a data reference also if it is relative to the PC (UM40 8-28)
    if (len == 1) data[0] = read<1>(addr) << 24;
    if (len == 2) data[0] = read<2>(addr) << 16;
    if (MODEL == 6 && isDouble) beginDouble060(addr); // src/m68060_fault.inc
    if (MODEL == 6 && !control) fpOperand060(addr, len); // src/m68060_timing.inc
    for (int i = 0; i < len / 4; i++) data[i] = read<4>(addr + 4 * (uint32_t)i);
    if (MODEL == 6) fpOperand060(0, 0);
    if (MODEL == 6) undo040_ &= ~UNDO_DOUBLE;
    fpFinishAn040(op, len);
    return addr;
}

// Writes the operand, to addr if it is not a register. control: as in fpRead040(); on the 68060 also one operand for LE
// for each register, not for all
template <int MODEL>
void Core<MODEL>::fpWrite040(uint16_t op, int len, uint32_t addr, const uint32_t* data, bool control) {
    const uint32_t v = data[0] >> (len < 4 ? 32 - 8 * len : 0);
    if (MODE == 1) {
        a_[REG] = v;
    } else if (MODE == 0) {
        if (len == 1)
            setD<1>(REG, v);
        else if (len == 2)
            setD<2>(REG, v);
        else
            d_[REG] = v;
    } else if (len == 1) {
        writeRestart<1>(addr, v);
    } else if (len == 2) {
        writeRestart<2>(addr, v);
    } else {
        if (MODEL == 6 && !control) fpOperand060(addr, len); // src/m68060_timing.inc
        const bool held = MODEL == 6 && !control && holdLock060(); // one operand for LE (src/m68k_core.h)
        for (int i = 0; i < len / 4; i++) writeRestart<4>(addr + 4 * (uint32_t)i, data[i]);
        if (MODEL == 6) fpOperand060(0, 0);
        if (MODEL == 6 && !control) endOperand060(held);
    }
}

// ---------------------------------------------------------------- the MC68LC040 and MC68EC040

// The operand of an instruction of the general type by its second word: its bytes, 0 if there is none, and the
// addressing modes that it has, as bits (copEaBit()). -1: no instruction of the MC68040 or the MC68881 and MC68882 (PRM
// 5-1, Table 5-1 and the instruction pages; UM40 Table 9-10). FMOVEM of FP registers: 12
template <int MODEL> int Core<MODEL>::fpOperand040(uint16_t word, int& modes) {
    static const uint8_t kBytes[8] = {4, 4, 12, 12, 2, 8, 1, 12}; // L, S, X, P, W, D, B, P with a k-factor in Dn
    // The codes of the operations in bits 6-0, a bit for each. From $40 on, those that round to single or double
    static const uint32_t kOperations[4] = {0xf777f75f, 0x05ff01ff, 0x55000033, 0x000011dd};
    const int list = (word >> 10) & 7, code = word & 0x7f;
    const bool out = (word & 0x2000) != 0;
    int bytes = kBytes[list];
    modes = 0;
    switch (word >> 13) {
    case 2:
        if (list == 7) return 0; // FMOVECR
        modes = bytes > 4 ? CEA_MEM : CEA_DATA;
        break;
    case 0: bytes = 0; break;
    case 1: return -1;
    case 3: modes = bytes > 4 ? CEA_MALT : CEA_DALT; return bytes; // FMOVE to <ea>
    case 4:
    case 5: // FMOVE and FMOVEM of control registers. An empty list is FPIAR, the only one that can be in An
        bytes = 4 * ((list >> 2) + (list >> 1 & 1) + (list & 1));
        if (bytes > 4)
            modes = out ? CEA_MALT : CEA_MEM;
        else if (list <= 1)
            modes = out ? CEA_ALT : CEA_ALL;
        else
            modes = out ? CEA_DALT : CEA_DATA;
        return bytes ? bytes : 4;
    default: modes = out ? CEA_CALT | CEA_PD : CEA_CTRL | CEA_PI; return 12;
    }
    return kOperations[code >> 5] >> (code & 31) & 1 ? bytes : -1;
}

// Every FP instruction without an FPU (UM40 A-5 to A-7, B-10, B-11): vector 11 with frame $4, which has the address of
// the operand and of the instruction, so that software can do it. A word that is no FP instruction takes frame $0, as
// on the MC68040. The operand is not read, only the pointer of a memory indirect mode, for the address. Choices:
// - The address is 0 for a register, an immediate operand (UM40 A-6) and an instruction without an operand
// - An does not change for (An)+ and -(An). The address for -(An) is that of the first byte: An less the length of the
//   operand, for FMOVEM of all its registers, and for FSAVE of a null frame, 4 bytes
// - FSAVE and FRESTORE in user mode are a privilege violation, as on the MC68040
template <int MODEL> void Core<MODEL>::fpMissing040(uint16_t op) {
    const int type = (op >> 6) & 7;
    uint32_t addr = 0;
    int words = 0; // that follow the operation word and are skipped
    if (type == 0) {
        useWord(pc_ + 2);
        const uint16_t word = irc_;
        int modes;
        int len = fpOperand040(word, modes);
        if (len < 0 || (len && !(copEaBit(op) & modes))) return opLineF(op);
        readExt();
        if (word >= 0xc000) { // FMOVEM of FP registers: a bit for each, in the word or in Dn
            uint32_t list = (word & 0x800 ? d_[(word >> 4) & 7] : word) & 0xff;
            for (len = 0; list; list &= list - 1) len += 12;
            addr = fpAddress040(op, len);
        } else if (len && MODE == 7 && REG == 4) {
            words = len <= 2 ? 1 : len / 2;
        } else if (len && MODE > 1) {
            addr = fpAddress040(op, len);
        }
    } else if (type == 2 || type == 3) { // FBcc.W, FBcc.L
        words = type - 1;
    } else if (type == 1) {
        readExt();
        if (MODE == 1) // FDBcc
            words = 1;
        else if (MODE == 7 && REG >= 2) // FTRAPcc with a word, a long word or nothing
            words = REG == 4 ? 0 : REG - 1;
        else if (MODE != 0) // FScc
            addr = fpAddress040(op, 1);
    } else { // FSAVE, FRESTORE
        if (!sflag_) return privilegeViolation();
        addr = fpAddress040(op, 4);
    }
    for (; words > 0; words--) readExt();
    pageEnd040();
    fpException040(4, 11, pc_ + 2, addr, frameInstr_);
}

// ---------------------------------------------------------------- instructions

// Takes the exception of an earlier instruction, before this one has done anything. False if there is none
template <int MODEL> bool Core<MODEL>::fpPending040() {
    const int vector = fpu040_->calls_->pendingException(*fpu040_);
    if (vector) exception(vector, frameInstr_, 4);
    return vector != 0;
}

// The table of UM40 10.7 for an instruction of the general type, with 0x80 if it has no effective address. Of an
// exception that comes before it, only the calculate time counts
template <int MODEL> uint8_t Core<MODEL>::fpGroup040(int transfer, int format, bool operand) {
    static const uint8_t in[8] = {G_FP_LS, G_FP_LS, G_FP_X, G_FP_X, G_FP_BW, G_FP_D, G_FP_BW, G_FP_X};
    static const uint8_t out[8] = {G_FOUT_INT, G_FOUT_SD, G_FOUT_X,   G_FOUT_X,
                                   G_FOUT_INT, G_FOUT_SD, G_FOUT_INT, G_FOUT_X};
    if (!operand) return 0x80 | G_FP_X;
    switch (transfer) {
    case fpu::kOperandOut: return out[format];
    case fpu::kControlIn:
    case fpu::kControlOut: return G_FCONTROL;
    case fpu::kRegistersIn:
    case fpu::kRegistersOut: return G_FMOVEM;
    default: return in[format];
    }
}

// The general type (PRM 5-1): arithmetic, FMOVE, and FMOVE and FMOVEM of control registers
template <int MODEL> void Core<MODEL>::opFpGeneral040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    M68040Fpu& f = *fpu040_;
    useWord(pc_ + 2);
    const uint16_t word = irc_;
    const fpu::Command c = f.calls_->decode(f, word);
    if (c.transfer == fpu::kIllegal) return opLineF(op);
    const bool list = c.transfer == fpu::kRegistersIn || c.transfer == fpu::kRegistersOut;
    if (c.length) { // without an operand the bits of the addressing mode are ignored (a choice)
        const int extra = !list ? 0 : c.transfer == fpu::kRegistersIn ? CEA_PI : CEA_PD;
        if (!(copEaBit(op) & (copEaClass(c.ea) | extra))) return opLineF(op);
    }
    t020_.var = fpGroup040(c.transfer, word >> 10 & 7, c.length != 0); // the timing's case
    t020_.n = 0;
    if (fpPending040()) return;
    readExt();
    if (list) return fpMovem040(op, word);
    uint32_t data[3] = {0, 0, 0}, addr = 0;
    const bool out = c.transfer == fpu::kOperandOut || c.transfer == fpu::kControlOut;
    if (out && MODE > 1) addr = fpAddress040(op, c.length);
    if (!out && c.length) addr = fpRead040(op, c.length, data);
    const int vector = f.calls_->execute(f, c, frameInstr_, data);
    if (c.transfer == fpu::kOperandIn || c.transfer == fpu::kNoTransfer)
        t020_.n = (uint16_t)f.calls_->clocks(f, c);
    else if (c.length > 4 && c.transfer != fpu::kOperandOut)
        t020_.n = (uint16_t)(c.length / 4 - 1); // the control registers beyond the first
    if (out) {
        if (c.transfer == fpu::kControlOut || f.calls_->storesData(f)) {
            f.undo_ = true;
            fpWrite040(op, c.length, addr, data);
            f.undo_ = false;
        }
        fpFinishAn040(op, c.length);
    }
    if (vector) {
        f.undo_ = true; // a bus error on the frame: the instruction starts again, and so does its exception
        if (c.transfer == fpu::kUnimplemented) pageEnd040();
        fpException040(c.transfer == fpu::kUnimplemented ? 2 : 3, vector, pc_ + 2, addr);
        f.undo_ = false;
        return;
    }
    // T1 T0 = 01 traces FMOVEM (UM40 8-10): here two or three control registers, not a single one (a choice)
    if ((c.transfer == fpu::kControlIn || c.transfer == fpu::kControlOut) && c.length > 4) flow_ = true;
    prefetch();
}

// FMOVEM of FP registers (PRM 5-83). All of memory is read before a register changes
template <int MODEL> void Core<MODEL>::fpMovem040(uint16_t op, uint16_t word) {
    M68040Fpu& f = *fpu040_;
    const fpu::Command c = f.calls_->decode(f, word);
    const uint32_t addr = fpAddress040(op, 0);
    uint8_t list[8];
    const uint32_t dn = c.dataRegister == fpu::kNoRegister ? 0 : d_[c.dataRegister];
    const int n = f.calls_->registerList(f, c, dn, list);
    t020_.n = (uint16_t)((n > 1 ? 3 * (n - 1) : 0) + (c.dataRegister != fpu::kNoRegister)); // UM40 10-32
    f.undo_ = true;
    if (c.transfer == fpu::kRegistersIn) {
        uint32_t data[24];
        for (int i = 0; i < 3 * n; i++) data[i] = read<4>(addr + 4 * (uint32_t)i);
        for (int i = 0; i < n; i++) f.calls_->writeRegister(f, list[i], data + 3 * i);
    } else {
        for (int i = 0; i < n; i++) { // to -(An) the registers go down, the long words of each one up
            uint32_t data[3];
            f.calls_->readRegister(f, list[i], data);
            const uint32_t a = MODE == 4 ? addr - 12 * (uint32_t)(i + 1) : addr + 12 * (uint32_t)i;
            for (int k = 0; k < 3; k++) writeRestart<4>(a + 4 * (uint32_t)k, data[k]);
        }
    }
    f.undo_ = false;
    fpFinishAn040(op, 12 * n);
    flow_ = true; // T1 T0 = 01 traces it (UM40 8-10)
    prefetch();
}

// The condition of the next four instructions, which call fpPending040() first. False if BSUN was taken instead, with
// the address of this instruction (UM40 9-26). It changes the FPU, so extension words are read before it,
// except those of the addressing mode of FScc
template <int MODEL> bool Core<MODEL>::fpCondition040(uint16_t predicate, bool& result) {
    const int vector = fpu040_->calls_->condition(*fpu040_, predicate, result);
    if (vector) {
        fpu040_->undo_ = true; // a bus error on the frame: the instruction starts again
        exception(vector, frameInstr_, 4);
        fpu040_->undo_ = false;
    }
    return !vector;
}

// FBcc.W and FBcc.L (PRM 5-20); FNOP is FBF.W with a displacement of 0. An odd target is an address error also if the
// branch is not taken, as for Bcc (UM40 8-8)
template <int MODEL> void Core<MODEL>::opFpBcc040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    if (fpPending040()) return;
    const bool isLong = (op & 0x40) != 0;
    uint32_t target = pc_ + 2;
    uint16_t low = 0;
    useWord(pc_ + 2);
    if (isLong) {
        low = fetch(pc_ + 4);
        useWord(pc_ + 4);
        target += (uint32_t)irc_ << 16 | low;
    } else {
        target += sext16(irc_);
    }
    bool result = false;
    if (!fpCondition040(op, result)) return;
    if (target & 1) addressError(target, false, true);
    if (result) return jump(target);
    if (isLong) { // as bccLong(): past the high word, with the low word in IRC, so that it is fetched once
        pc_ += 2;
        irc_ = low;
    }
    readExt();
    prefetch();
}

// FDBcc (PRM 5-55), as dbcc040()
template <int MODEL> void Core<MODEL>::opFpDbcc040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    t020_.var = 0; // the timing's case: the condition. Not true if there is an exception instead
    if (fpPending040()) return;
    const uint16_t predicate = readExt();
    useWord(pc_ + 2);
    bool result = false;
    if (!fpCondition040(predicate, result)) return;
    t020_.var = result;
    const uint32_t target = pc_ + 2 + sext16(irc_);
    bool taken = false;
    if (!result) {
        const uint16_t count = (uint16_t)(d_[REG] - 1);
        setD<2>(REG, count);
        taken = count != 0xffff;
    }
    if (target & 1) addressError(target, false, true);
    if (taken) return jump(target);
    flow_ = true; // T1 T0 = 01 traces it always (UM40 8-10)
    readExt();
    prefetch();
}

// FScc (PRM 5-123)
template <int MODEL> void Core<MODEL>::opFpScc040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    if (fpPending040()) return;
    const uint16_t predicate = readExt();
    bool result = false;
    if (!fpCondition040(predicate, result)) return;
    const uint32_t v = result ? 0xff : 0;
    if (MODE == 0) {
        setD<1>(REG, v);
    } else {
        // BSUN comes before a memory indirect mode reads its pointer, so that access can fail too, and so can the mode
        // itself (reservedEa())
        fpu040_->undo_ = true;
        const uint32_t addr = fpAddress040(op, 1);
        writeRestart<1>(addr, v);
        fpu040_->undo_ = false;
        fpFinishAn040(op, 1);
    }
    prefetch();
}

// FTRAPcc (PRM 5-147): the operand words, 1, 2 or none for registers 2, 3 and 4, are only skipped
template <int MODEL> void Core<MODEL>::opFpTrapcc040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    if (fpPending040()) return;
    const uint16_t predicate = readExt();
    for (int i = REG == 4 ? 0 : REG - 1; i > 0; i--) readExt();
    bool result = false;
    if (!fpCondition040(predicate, result)) return;
    if (result) return exception(7, pc_ + 2, 0);
    prefetch();
}

// FSAVE (PRM 6-11), from the lowest address up (a choice). The FPU keeps its state until the last write is done
template <int MODEL> void Core<MODEL>::opFsave040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    if (!sflag_) return privilegeViolation();
    M68040Fpu& f = *fpu040_;
    uint32_t frame[fpu::Fpu040::kLongestFrame];
    const int n = f.calls_->saveFrame(f, frame);
    t020_.var = n == 1 ? 0 : n == 13 ? 1 : 2; // the timing's case
    const uint32_t addr = fpAddress040(op, 4 * n);
    checkFrame040(addr, n); // src/m68040_mmu.inc
    for (int i = 0; i < n; i++) writeRestart<4>(addr + 4 * (uint32_t)i, frame[i]);
    f.calls_->frameSaved(f);
    fpFinishAn040(op, 4 * n);
    flow_ = true; // T1 T0 = 01 traces it, and FRESTORE (UM40 8-10)
    prefetch();
}

// FRESTORE (PRM 6-14). An unknown format word is a format error, which changes nothing
template <int MODEL> void Core<MODEL>::opFrestore040(uint16_t op) {
    if (!hasFp040()) return fpMissing040(op);
    if (!sflag_) return privilegeViolation();
    M68040Fpu& f = *fpu040_;
    const uint32_t addr = fpAddress040(op, 0);
    uint32_t frame[fpu::Fpu040::kLongestFrame];
    t020_.var = 0;
    frame[0] = read<4>(addr);
    const int n = f.calls_->frameLength((uint16_t)(frame[0] >> 16));
    if (!n) return exception(14, frameInstr_, 4);
    t020_.var = n == 1 ? 0 : n == 13 ? 1 : 2;
    for (int i = 1; i < n; i++) frame[i] = read<4>(addr + 4 * (uint32_t)i);
    f.calls_->restoreFrame(f, frame);
    fpFinishAn040(op, 4 * n);
    flow_ = true;
    prefetch();
}

} // namespace detail
} // namespace m68k
