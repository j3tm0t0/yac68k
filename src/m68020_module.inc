// CALLM and RTM, the MC68020's module call and return (M10.11; UM 9.7 to 9.8.2 on 9-15 to 9-20, 6.1.8; PRM 4-64,
// 4-167). Included by src/m68k_ops.inc after src/m68020_ops.inc, with its macros.
//
// Module descriptor (Figure 9-10): opt (bits 31-29), type (28-24) and access level (23-16) in its first long word, the
// entry word pointer at +4, the data area pointer at +8 and, for a change of stack, the stack pointer at +$0C.
// Module frame (Figure 9-12), 24 bytes and below them the arguments:
//   +0     opt, type and saved access level in the high word, the CCR in the low byte
//   +4     the argument count in the high word; the low word is reserved and written as 0
//   +8     the descriptor address
//   +$0C   the PC of the next instruction
//   +$10   the saved module data area register
//   +$14   the SP when CALLM started
// Only opt 000 (arguments on the stack below the frame) and 100 (reached through the saved SP), and only types $00
// and $01 are valid; anything else is a format error (UM 9-16, 9-17), as is a type $01 access refused by the access
// control hardware (status 0, a bus error or a Bus that does not answer, UM 9-18, 9-19). A format error changes no
// register: everything is read and checked before the frame is written or a register is loaded.
//
// Type $01 talks to the access control hardware in CPU space type 1 (A19-A16 = 0001, Figure 9-13): CAL at $10000,
// the access status at $10004, IAL at $10008, DAL at $1000C and the descriptor address registers at $10040 + 4 x FC,
// through Bus::cpuSpaceRead() / cpuSpaceWrite(). The registers are in the high byte of their long word (Figure 9-13)
// and are accessed with size 1; the descriptor address with size 4.
//
// UM 9.8.1 gives the order of the steps of a type $01 call (CAL, a read at SP, the descriptor address and IAL, the
// status); the entry word is read after them, before the frame. Choices where the manuals say nothing: the order of
// the other accesses; the high byte of the CALLM extension word and the low 12 bits of the module entry word are not
// checked; the entry word is read with the program space function code; for type $00 the saved access level is 0 (no
// CAL is read). UM 9-19 says the SP is not saved for type $00 with opt 000, but UM 8.2.16 counts 6 writes for type
// $00: the saved SP is written in every case; the frame is written from its highest long word down; a change of stack
// copies the arguments one byte at a time, from the lowest address. The time: UM 8-38 (src/m68020_timing.inc).

namespace m68k {
namespace detail {

// One access to the access control registers. False if the Bus did not answer or called Cpu::busError()
template <int MODEL> YAC68K_NOINLINE bool Core<MODEL>::moduleAccess(uint32_t reg, int size, bool write, uint32_t& v) {
    plainCycle(write);
    // volatile: the values live across setjmp (a longjmp back may leave other locals with stale values)
    volatile const uint32_t a = 0x10000u | reg;
    volatile const int n = size;
    volatile const bool w = write;
    uint32_t* volatile out = &v;
    volatile uint32_t value = write ? v : 0;
    volatile bool answered = false;
    if (YAC68K_SETJMP(iackAbort_)) {
        inIack_ = false; // Cpu::busError() in the access: the same as no answer
    } else {
        inIack_ = true;
        uint32_t x = n == 4 ? value : value & 0xffu;
        answered = w ? bus_->cpuSpaceWrite(a, n, x) : bus_->cpuSpaceRead(a, n, x);
        value = x;
        inIack_ = false;
    }
    if (!answered) return false;
    if (!w) *out = value & 0xffu; // every read is of size 1 (the only access of size 4 writes the descriptor address)
    return true;
}

// The format error of CALLM and RTM: the stacked PC is the address of the instruction (UM 6.1.8). It is traced, as
// that of RTE (UM Table 6-4 puts it in group 2 with the trace)
template <int MODEL> void Core<MODEL>::moduleFormatError() {
    exception(14, instrPc_, 4);
}

static inline bool moduleKindValid(uint32_t head) {
    const uint32_t opt = head >> 29, type = (head >> 24) & 0x1f;
    return (opt == 0 || opt == 4) && type <= 1;
}

template <int MODEL> void Core<MODEL>::opCallm(uint16_t op) {
    t020_.var = 0; // type $00 for the timing, until a type $01 call sets more
    const uint32_t count = readExt() & 0xff;
    const int mode = MODE, reg = REG;
    const uint32_t desc = ea<4>(mode, reg);
    const bool prog = mode == 7 && (reg == 2 || reg == 3);
    const uint32_t next = pc_ + 2;
    const uint32_t head = read<4>(desc, prog);
    if (!moduleKindValid(head)) {
        moduleFormatError();
        return;
    }
    const uint32_t entry = read<4>(desc + 4, prog);
    const uint32_t data = read<4>(desc + 8, prog);
    const uint32_t oldSp = a_[7];
    uint32_t sp = oldSp;
    uint32_t level = 0;
    if ((head >> 24 & 0x1f) == 1) {
        // UM 9.8.1: the current access level, a read at SP (the caller may read its stack), the descriptor address,
        // the requested level, then the status
        uint32_t cal = 0, status = 0, da = desc;
        uint32_t ial = (head >> 16) & 0xff;
        if (!moduleAccess(0x00, 1, false, cal)) return moduleFormatError();
        (void)read<1>(oldSp);
        if (!moduleAccess(0x40 + 4 * (uint32_t)(prog ? fcProg() : fcData()), 4, true, da)) return moduleFormatError();
        if (!moduleAccess(0x08, 1, true, ial)) return moduleFormatError();
        if (!moduleAccess(0x04, 1, false, status)) return moduleFormatError();
        if (status == 0 || status > 7) return moduleFormatError(); // Table 9-6: invalid or undefined
        level = cal;
        t020_.var = 1; // the timing's case (src/m68020_timing.inc)
        if (status >= 4) { // a change of stack: the new SP from the descriptor, and the arguments (opt 000) copied
            sp = read<4>(desc + 12, prog);
            t020_.var = 2;
            if ((head >> 29) == 0) {
                t020_.var = 3;
                t020_.n = (uint16_t)count;
                sp -= count;
                for (uint32_t i = 0; i < count; i++) {
                    write<1>(sp + i, read<1>(oldSp + i));
                    // The 8-bit counters of the instruction's operands must not overflow. The log holds 32 reads: with
                    // 64 of them left it does not fit, as with all
                    if (readNo() >= 96) istate_ -= 32 * IS_READ + 64 * IS_CYCLE;
                }
            }
        }
    }
    // The entry word only after a type $01 change of access rights was granted: the called module's code may be
    // readable only with the new rights (UM 9.8.1)
    const uint16_t entryWord = (uint16_t)read<2>(entry, true);
    const int rn = entryWord >> 12; // D/A and the register (Figure 9-11)
    const uint32_t saved = (rn & 8) ? a_[rn & 7] : d_[rn & 7];
    sp -= 24;
    write<4>(sp + 20, oldSp);
    write<4>(sp + 16, saved);
    write<4>(sp + 12, next);
    write<4>(sp + 8, desc);
    write<4>(sp + 4, count << 16);
    write<4>(sp, (head & 0xff000000u) | level << 16 | (getSR() & 0xffu));
    a_[7] = sp;
    if (rn & 8) {
        if ((rn & 7) != 7) a_[rn & 7] = data; // A7 keeps the new SP (UM 9-17)
    } else {
        d_[rn & 7] = data;
    }
    jump(entry + 2);
}

template <int MODEL> void Core<MODEL>::opRtm(uint16_t op) {
    t020_.var = 0;
    const int rn = op & 15;
    const uint32_t sp = a_[7];
    const uint32_t head = read<4>(sp);
    if (!moduleKindValid(head)) {
        moduleFormatError();
        return;
    }
    const uint32_t count = (read<4>(sp + 4) >> 16) & 0xff; // bits 31-24 are zero in Figure 9-12, not checked
    const uint32_t pc = read<4>(sp + 12);
    const uint32_t data = read<4>(sp + 16);
    uint32_t newSp = sp + 24;
    if ((head >> 24 & 0x1f) == 1) {
        // UM 9.8.2: the saved SP, then the saved access level to DAL and the status
        newSp = read<4>(sp + 20);
        t020_.var = 1;
        uint32_t dal = (head >> 16) & 0xff, status = 0;
        if (!moduleAccess(0x0c, 1, true, dal)) return moduleFormatError();
        if (!moduleAccess(0x04, 1, false, status)) return moduleFormatError();
        if (status == 0 || status > 7) return moduleFormatError();
    }
    if (rn & 8)
        a_[rn & 7] = data;
    else
        d_[rn & 7] = data;
    a_[7] = newSp + count; // A7 as Rn: the stack pointer wins (PRM 4-167)
    setCCR((uint8_t)head);
    jump(pc);
}

} // namespace detail
} // namespace m68k
