// MC68020 addressing modes: the indexed modes of Core<MODEL> with MODEL >= 2 (included from m68k_core.inc).
// PRM 2.2 and 2.5, UM 2-12 ff. Mode 6 and mode 7 register 3 take an extension word whose bit 8 selects the format:
// - Brief (bit 8 = 0): base + scaled index + 8-bit displacement. The 68000 and 68010 ignore the scale (bits 10-9).
// - Full (bit 8 = 1): BS (bit 7) suppresses the base, IS (bit 6) the index; bits 5-4 give the size of the base
//   displacement (01 none, 10 word, 11 long); bits 2-0 (I/IS) choose memory indirect, pre- or post-indexed, and the
//   size of the outer displacement. The words follow in the order: extension word, base displacement, outer
//   displacement.
// Reserved full formats (bit 3 set, base displacement size 00, I/IS 100, or with IS set I/IS 101 to 111) are not
// defined by the manuals. Here they are an illegal instruction exception, which stacks the address of the
// instruction; registers that the instruction already changed (an (An)+ source, for example) keep the change.

namespace m68k {
namespace detail {

// base: An, or the address of the extension word for the PC. pc: the PC is the base (suppressed or not), so the
// pointer of a memory indirect mode is read from program space, as the operand is (PRM 2-1 makes PC-relative
// references program references; the space of the pointer read itself is not named, so this is a choice)
template <int MODEL> uint32_t Core<MODEL>::indexed020(uint32_t base, bool pc) {
    uint16_t ext = readExt();
    int r = (ext >> 12) & 7;
    uint32_t x = (ext & 0x8000) ? a_[r] : d_[r];
    if (!(ext & 0x0800)) x = sext16(x);
    x <<= (ext >> 9) & 3;
    if (!(ext & 0x0100)) {
        noteIndexed020(ext, pc);
        return base + x + (uint32_t)(int32_t)(int8_t)(ext & 0xff);
    }
    int iis = ext & 7;
    bool indexSuppressed = (ext & 0x0040) != 0;
    if ((ext & 0x0008) || (ext & 0x0030) == 0 || iis == 4 || (indexSuppressed && iis > 4)) reservedEa();
    noteIndexed020(ext, pc);
    if (ext & 0x0080) base = 0;
    if (indexSuppressed) x = 0;
    uint32_t bd = 0;
    if ((ext & 0x0030) == 0x0020) bd = sext16(readExt());
    if ((ext & 0x0030) == 0x0030) bd = readExtLong();
    if (iis == 0) return base + bd + x;
    uint32_t od = 0;
    if ((iis & 3) == 2) od = sext16(readExt());
    if ((iis & 3) == 3) od = readExtLong();
    if (MODEL == 6) undo040_ |= UNDO_POINTER; // not the operand of the instruction (modified060())
    const uint32_t pointer = read<4>(iis & 4 ? base + bd : base + bd + x, pc);
    if (MODEL == 6) undo040_ &= ~UNDO_POINTER;
    return pointer + od + (iis & 4 ? x : 0); // postindexed; otherwise preindexed, or no index
}

template <int MODEL> void Core<MODEL>::reservedEa() {
    if (MODEL == 4 && hasFp040() && fpu040_->undo_) undoFp040(); // FScc (src/m68040_fp.inc)
    noTrace_ = true;
    if (FAULT020) dropRerun020(); // src/m68020_fault.inc
    exception(4, instrPc_, 4);
    YAC68K_LONGJMP(abort_, 1);
}

} // namespace detail
} // namespace m68k
