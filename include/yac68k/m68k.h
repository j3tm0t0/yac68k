// yac68k: MC68000 CPU core
//
// The core builds both on hosted systems and on bare metal without a libc, so it does not use C++ exceptions,
// RTTI, iostream or heap allocation. An address or bus error in the middle of an instruction aborts the
// instruction with setjmp/longjmp.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "detail/nodiscard.h"

#ifdef YAC68K_SETJMP_HEADER
// Without a libc: name a header that declares jmp_buf, setjmp and longjmp (e.g. -DYAC68K_SETJMP_HEADER='"my_setjmp.h"')
#include YAC68K_SETJMP_HEADER
#else
#include <setjmp.h>
#endif

// The setjmp/longjmp pair the core uses. To use other functions, define both YAC68K_SETJMP(buf) and
// YAC68K_LONGJMP(buf, value) before including this header. With YAC68K_SETJMP_HEADER, setjmp/longjmp from that
// header are used. Otherwise _setjmp/_longjmp on Unix systems (POSIX setjmp may save the signal mask with a
// system call), and setjmp/longjmp elsewhere.
// jmp_buf is a member of the CPU state (detail::CpuCore, which sets the size of Cpu), so the library and every file
// that includes this header must see the same definitions. If the sizes differ, the program does not link
// (detail::LibraryBuiltWithOtherSettings).
#if defined(YAC68K_SETJMP) && defined(YAC68K_LONGJMP)
#elif defined(YAC68K_SETJMP) || defined(YAC68K_LONGJMP)
#error "define both YAC68K_SETJMP and YAC68K_LONGJMP"
#elif defined(YAC68K_SETJMP_HEADER)
#define YAC68K_SETJMP(b) setjmp(b)
#define YAC68K_LONGJMP(b, v) longjmp(b, v)
#elif defined(__APPLE__) || defined(__unix__)
#define YAC68K_SETJMP(b) _setjmp(b)
#define YAC68K_LONGJMP(b, v) _longjmp(b, v)
#else
#define YAC68K_SETJMP(b) setjmp(b)
#define YAC68K_LONGJMP(b, v) longjmp(b, v)
#endif

namespace m68k {

class M68040Unit;       // yac68k/m68040.h: the parts of the MC68040 that the program supplies
class M68040Fpu;        // yac68k/m68040_fpu.h
struct Mmu040Registers; // yac68k/m68040.h
struct Mmu040State;
struct Cache040State;
struct Cache060State;
class M68060Unit;       // yac68k/m68060.h: the parts of the MC68060 that the program supplies
class M68060Fpu;        // yac68k/m68060_fpu.h
struct Mmu060Registers; // yac68k/m68060.h
struct Control060Registers;
struct Mmu060State;

// Function codes (FC2..FC0)
enum : int {
    FC_USER_DATA = 1,
    FC_USER_PROG = 2,
    FC_SUPER_DATA = 5,
    FC_SUPER_PROG = 6,
    FC_IACK = 7,
};

// The bus as the CPU sees it. Addresses are masked to 24 bits (32 on the MC68020 and MC68030).
// The 68000 and 68010 add 4 cycles per access; the 68020 and 68030 time each instruction from the tables of the
// 68020's manual (see "Time of the 68020" in the README). To add wait states, call Cpu::addCycles(). To signal a bus
// error, call Cpu::busError() (it does not return).
// Notes:
// - Call busError() only inside a bus access made from Cpu::step() / run() / reset() / cacheSnoopRead() /
//   cacheSnoopWrite()
//   (calling it from outside, e.g. from a debugger reading memory, longjmps into a function that has returned)
// - busError() leaves the Bus function with longjmp. Do not call it while holding locks or local variables
//   with destructors
// - Do not call step() / run() / reset() from a Bus callback while the CPU is running
// - A callback can leave step() / run() / reset() / cacheSnoopRead() / cacheSnoopWrite() for good with a longjmp of your
//   own. The instruction is then done in part, but step(), run() and reset() can be called again. A C++ exception needs
//   unwind tables in the library (README, "Leaving a callback")
// Every virtual function of Bus is defined here in the header. Keep it so: one defined in the library would be the key
// function of Bus, and the compiler would emit the vtable and type info of Bus only in the library, which is built
// without RTTI; a program built with RTTI would then fail to link (tests/consumer/rtti_bus.cpp checks this).
class Bus {
public:
    virtual ~Bus() {}
    virtual uint8_t read8(uint32_t addr, int fc) = 0;
    virtual uint16_t read16(uint32_t addr, int fc) = 0;
    virtual void write8(uint32_t addr, uint8_t value, int fc) = 0;
    virtual void write16(uint32_t addr, uint16_t value, int fc) = 0;
    // The read-modify-write cycle of TAS. By default read8 then write8.
    virtual uint8_t tasRead(uint32_t addr, int fc) { return read8(addr, fc); }
    virtual void tasWrite(uint32_t addr, uint8_t value, int fc) { write8(addr, value, fc); }
    // Interrupt acknowledge. Return the vector number (0..255), -1 for an autovector or -2 for a spurious
    // interrupt (vector 24). Calling Cpu::busError() here also gives a spurious interrupt.
    virtual int interruptAck(int level) { (void)level; return -1; }
    // The RESET instruction asserted the RESET line
    virtual void resetDevices() {}
    // CPU space (function code 7), on the 68010 and 68020: the cycles of MOVES with SFC / DFC = 7, with the value in
    // the low bits. 68010: one call per bus cycle, size 1 or 2 (bytes); a long word is two calls of size 2, in the
    // order of MOVE.L. 68020: one call per operand, size 1, 2 or 4. Return false to end the cycle with a bus error, as
    // the default does (nothing answers in CPU space). Calling Cpu::busError() here works as well.
    // BKPT #n calls cpuSpaceRead() once with size 2 for its breakpoint acknowledge cycle. 68010: at address 0 (n is
    // not on its address bus); the value and result are ignored and the illegal instruction exception follows.
    // 68020: at address n << 2; if it returns true, the low word of value is executed in place of BKPT, otherwise
    // the illegal instruction exception follows.
    // CALLM and RTM with type $01 (68020) access the access control registers at $10000 | register (CPU space type
    // 1): size 1 for CAL, the status, IAL and DAL, size 4 for the descriptor address. Returning false or calling
    // Cpu::busError() there gives the format error exception.
    // LPSTOP (68060) makes one cpuSpaceWrite(0xfffffffe, 2, immediate), its broadcast cycle, before it stops; its
    // result is ignored, and so is Cpu::busError() there.
    virtual bool cpuSpaceRead(uint32_t addr, int size, uint32_t& value) {
        (void)addr;
        (void)size;
        (void)value;
        return false;
    }
    virtual bool cpuSpaceWrite(uint32_t addr, int size, uint32_t value) {
        (void)addr;
        (void)size;
        (void)value;
        return false;
    }

    // MC68020 and later only (the 68000 and 68010 never call these; README, "MC68020"). The 68020 splits each
    // operand into bus cycles by the port width and the address, and passes each cycle as one call or, if no single
    // call fits, two: read16 / write16 get even addresses, read32 / write32 multiples of 4.
    // One 32-bit bus cycle. By default two 16-bit calls, high word first: in ascending address order, so a device
    // with side effects on each half sees them in the order of a 16-bit port. A wait added with Cpu::addCycles() in
    // read16 / write16 then counts twice for one cycle: to avoid that, override these, or give the area a 16-bit port.
    virtual uint32_t read32(uint32_t addr, int fc) { return readTwo16(addr, fc); }
    virtual void write32(uint32_t addr, uint32_t value, int fc) { writeTwo16(addr, value, fc); }
    // The port width in bits (8, 16 or 32) of what is at addr, as the device signals it in each bus cycle
    // (DSACK1/DSACK0). Asked once per bus cycle, before its calls, unless the page's bus class gives a width
    // (Cpu::setBusClass()) or it is a fast page (then 32 bits): addr is the
    // address of the cycle's first byte (not rounded down to a multiple of 4; 24 bits on the 68EC020), fc the
    // function code of the cycle. Other values count as 32.
    virtual int portWidth(uint32_t addr, int fc) {
        (void)addr;
        (void)fc;
        return 32;
    }
    // The RMC signal (bus lock) of the 68020's read-modify-write cycles (UM 5-39): busLock(true) before the first read,
    // busLock(false) after the last access, also when a bus error ends the instruction. CAS and CAS2 make ordinary
    // calls in between; TAS on memory calls tasRead / tasWrite in between (TAS Dn makes no bus cycle). The 68030, 68040
    // and 68060 also lock some accesses of a table search. On the 68060, L in the BUSCR locks the bus from an operand
    // access to the end of a later write (README, "Bus lock of the 68060"): over several instructions, whose fetches
    // come in between. The 68000 and 68010 never call it. By default nothing.
    virtual void busLock(bool locked) { (void)locked; }
    // The cache inhibit input of the 68030 (CIIN; UM30 6-3, 6-10) and the 68040 and 68060 (TCI): true if the data at
    // addr is not to be cached. Asked once before the first bus cycle of what would go into a cache, with the address
    // and function code of that cycle: on the 68040 and 68060 the first read32() of a line (a write with copyback reads
    // such a line too); on the 68030 the first byte that the read of an entry needs (its A1-A0 on the bus; the address
    // of the read call if the answer is true), and before each further read32() of a burst (BusClass::termination). Not
    // for other writes, for accesses that the MMU makes noncachable, for an access through a fast page, or if the
    // page's bus class decides (BusClass::cacheInhibit). By default everything is cachable
    virtual bool cacheInhibit(uint32_t addr, int fc) {
        (void)addr;
        (void)fc;
        return false;
    }
    // For Cpu::translate() only: the long word in memory at addr, a multiple of 4, without any side effect. It is a
    // descriptor of the MMU's translation tables; addr is physical and fc is the function code with which the model's
    // table search reads (5, supervisor data, on the 68030 and 68040). Return false if it cannot be read so
    // (translate() then says TranslationFault::Unreadable), as the default does. Not asked for a fast page. This is not
    // a bus cycle: do not call Cpu::busError() or Cpu::addCycles() here
    virtual bool peek32(uint32_t addr, int fc, uint32_t& value) {
        (void)addr;
        (void)fc;
        (void)value;
        return false;
    }

protected:
    // The defaults of read32 / write32: two 16-bit calls, high word first. In the library, so that the compiler does not
    // see these calls of read16 / write16 when it builds your Bus (Bus has no virtual function defined out of line:
    // its vtable and type info are emitted where it is used, with or without RTTI)
    uint32_t readTwo16(uint32_t addr, int fc);
    void writeTwo16(uint32_t addr, uint32_t value, int fc);
};

// MC68020 bus classes (Cpu::setBusClass(), README "MC68020"). Wait states in clocks, added to each bus cycle by its
// size: a 1-byte cycle uses read8 / write8, a 2-byte cycle read16 / write16, a 3- or 4-byte cycle read32 / write32.
struct WaitStates {
    uint8_t read8 = 0, read16 = 0, read32 = 0, write8 = 0, write16 = 0, write32 = 0;
};
// A class of 64 KB pages. portWidth: 8, 16 or 32 bits, or 0 (the default) to ask Bus::portWidth() for each bus cycle.
// cacheInhibit (68030, 68040, 68060): 1 cachable, 2 inhibited, or 0 (the default) to ask Bus::cacheInhibit(); an access
// through a fast page is cachable then.
// termination: how the devices end a bus cycle. 0 (the default): asynchronous, as on the 68020 (68030: DSACKx);
// 1: synchronous (68030: STERM); 2: synchronous, and the device can burst (68030: STERM and CBACK; 68040: TBI negated).
// 1 and 2 need portWidth 32. The 68030 bursts cache fills with 2 (README), and times an asynchronous cycle 1 clock
// longer than a synchronous one (README, "MC68030"); the 68020 and 68040 ignore it for now (the 68040's Bus sees four
// read32() calls for a line either way)
// burstRead, burstWrite: the wait states of each further cycle of a burst: the second to fourth long word of a line that
// the 68040 or 68060 reads or writes (also MOVE16), and of a burst of the 68030, which only reads. The first cycle has
// waits.read32 or waits.write32. 0 to 254, or SAME_WAITS (the default): the same as the first cycle
struct BusClass {
    static constexpr uint8_t SAME_WAITS = 255;
    uint8_t portWidth = 0;
    WaitStates waits;
    uint8_t cacheInhibit = 0;
    uint8_t termination = 0;
    uint8_t burstRead = 255, burstWrite = 255; // SAME_WAITS
};

struct Registers {
    uint32_t d[8];
    uint32_t a[7];
    uint32_t usp, ssp;
    uint16_t sr;
    uint32_t pc;          // address of the next instruction
    uint16_t prefetch[2]; // [0] = IRD (the word at pc), [1] = IRC (the word at pc + 2)
};

// Control registers of the 68010 and later models (those that MOVEC reaches). The 68000 has none. Separate from
// Registers, so that code that fills a Registers without clearing it never sets them by accident.
// A model has only some of them; setControlRegisters() refuses a nonzero value for a register the model lacks. On the
// 68020 every field is a register, so a struct with only some fields set would clear the others (the stack pointers
// too): read, change, write:
//   m68k::ControlRegisters c;
//   cpu.getControlRegisters(c);
//   c.vbr = 0x10000;
//   bool ok = cpu.setControlRegisters(c);
struct ControlRegisters {
    uint32_t vbr = 0;  // vector base register (68010 and later)
    uint32_t sfc = 0;  // source function code, 0..7 (68010 and later)
    uint32_t dfc = 0;  // destination function code, 0..7 (68010 and later)
    // Cache control register (68020 and later). 68040: bit 31 DE (data cache), bit 15 IE (instruction cache). 68060:
    // EDC 31, NAD 30, ESB 29, DPI 28, FOC 27, EBC 23, EIC 15, NAI 14 and FIC 13 (CABC 22 and CUBC 21 read 0). 68020:
    // bit 0 E (enable), bit 1 F (freeze); setControlRegisters() also acts on bit 2 CE (clear the entry that caar
    // selects, after caar is written) and bit 3 C (clear all entries), as MOVEC does. 68030: E, F, CE and C act on its
    // instruction cache (EI, FI, CEI, CI, IBE in bit 4); its data cache has bit 8 ED, 9 FD, 10 CED, 11 CD, 12 DBE and
    // 13 WA. The other bits, the clear bits among them, read 0
    uint32_t cacr = 0;
    uint32_t caar = 0; // cache address register (68020 and 68030)
    uint32_t msp = 0;  // master stack pointer (68020 to 68040)
    uint32_t isp = 0;  // interrupt stack pointer (68020 to 68040); on the 68060 its only supervisor stack pointer
};

// CPU models. Cpu(Bus*) gives an MC68000; Cpu::setModel() chooses another one if the build has it
// (Cpu::modelAvailable()). The values are stored in CpuState and do not change.
enum class Model : uint8_t {
    M68000 = 0,
    M68010 = 1,   // in builds with YAC68K_WITH_68010 (docs/m68010.md)
    M68020 = 2,   // in builds with YAC68K_WITH_68020. 32-bit addresses
    M68EC020 = 3, // in builds with YAC68K_WITH_68020; as the 68020 with 24-bit addresses
    M68030 = 4,   // in builds with YAC68K_WITH_68030
    M68EC030 = 5, // in builds with YAC68K_WITH_68030: the 68030 with access control, without paged translation
    M68040 = 6,   // in builds with YAC68K_WITH_68040. Needs Cpu::set68040()
    M68LC040 = 7, // in builds with YAC68K_WITH_68040: the 68040 without its FPU. Needs Cpu::set68040(), no M68040Fpu
    M68EC040 = 8, // the same without paged translation too, with access control registers
    M68060 = 9,   // in builds with YAC68K_WITH_68060. Needs Cpu::set68060()
    M68LC060 = 10, // in builds with YAC68K_WITH_68060: the 68060 without its FPU. Needs Cpu::set68060(), no M68060Fpu
    M68EC060 = 11, // the same without paged translation too
};

// The registers of the MC68030's paged memory management unit (Cpu::getMmuRegisters(), setMmuRegisters()), in the
// layouts of the MC68030 User's Manual 9.7 (Figures 9-35 to 9-38). Bits that the manual shows as 0 are 0.
// On the MC68EC030 tt0, tt1 and mmusr are its access control registers AC0 and AC1 and its ACUSR (6: a match), and tc,
// crp and srp are 0.
struct MmuRegisters {
    uint32_t tc = 0;   // translation control: E 31, SRE 25, FCL 24, PS 23-20, IS 19-16, TIA 15-12 ... TID 3-0
    uint64_t crp = 0;  // CPU root pointer: L/U 63, LIMIT 62-48, DT 33-32, table address 31-4 (bits 3-0 unused, 0)
    uint64_t srp = 0;  // supervisor root pointer, as crp
    uint32_t tt0 = 0;  // transparent translation: base 31-24, mask 23-16, E 15, CI 10, R/W 9, RWM 8, FC base 6-4,
    uint32_t tt1 = 0;  // FC mask 2-0
    uint16_t mmusr = 0; // status of PTEST: B 15, L 14, S 13, W 11, I 10, M 9, T 6, N 2-0
};

// The result of Cpu::translate()
enum class TranslationFault : uint8_t {
    None = 0,           // the access works
    WriteProtected = 1, // a write to a write-protected address
    Supervisor = 2,     // a user access to a supervisor address
    Invalid = 3,        // an invalid descriptor (or root pointer) in the tables
    Limit = 4,          // 68030: an index outside the limit of a table
    FailedBefore = 5,   // the ATC has an entry of a search that failed, whatever the tables say now: the processor keeps
                        // it until it is flushed or replaced. The entry does not say why the search failed
    Unreadable = 6,     // a descriptor is neither in a fast page nor given by Bus::peek32(), or (68040) a
                        // push comes first and may change it (README, "Translating addresses for a debugger")
};
enum class TranslationSource : uint8_t {
    None = 0,        // not translated: a model without an MMU, the MMU off, or CPU space (function code 7)
    Transparent = 1, // a transparent translation register
    Atc = 2,         // an entry of the address translation cache
    Tables = 3,      // a search of the tables
};
enum class CacheMode : uint8_t {
    WriteThrough = 0,          // cachable. The 68030's caches have no other mode, and it is that without translation
    Copyback = 1,              // cachable (68040)
    NoncachableSerialized = 2, // (68040)
    Noncachable = 3,           // 68030: CI is set
};
struct Translation {
    uint32_t physical; // 0 after a fault other than WriteProtected and Supervisor
    TranslationFault fault;
    TranslationSource source;
    // Of the address, whatever the access is. After a fault other than WriteProtected and Supervisor: WriteThrough, false
    CacheMode cacheMode;
    bool writeProtected;
    bool supervisorOnly; // the 68030's ATC does not have it: false there
};

// The whole CPU state (Cpu::saveState() / loadState()): the registers, the model and the internal state needed to
// continue exactly; but the caches and the MMU have structs of their own (README, "Saving and restoring state"). Use it
// outside step() / run() / reset(). The fast page tables and the Bus are not included.
// The byte layout in a file is up to the user (writing the struct as raw memory depends on the compiler).
// VERSION changes when fields are added or their meaning changes. loadState() accepts 4 (1.0.0), 5 (1.1.0) and
// VERSION; to load an older state, convert it to 4 first:
// - Version 1 to 2: version 1 had, while stopped (by STOP), the two words at pc in ird and irc. Version 2 has the
//   STOP opcode (0x4E72) and its immediate, the two words at pc - 4. If stopped, load ird and irc from the words at
//   pc - 4 and pc - 2; otherwise nothing changes.
// - Version 2 to 3: version 3 adds model. Set model to Model::M68000 (the only model before version 3).
// - Version 3 to 4: version 4 adds vbr, sfc and dfc. Set them to 0.
// Then set version to 4. A version 4 state is a 68000 or 68010 one, a version 5 state one of these, a 68020 or a
// 68EC020; the fields that later versions add are taken as 0.
struct CpuState {
    static constexpr uint32_t VERSION = 6;
    uint32_t version; // saveState() writes VERSION; loadState() accepts 4, 5 and 6
    Model model;      // loadState() switches the Cpu to this model, or returns false if the build does not have it
    uint32_t d[8];
    uint32_t a[8];       // a[7] is the active SP (SSP if sflag, else USP)
    uint32_t inactiveSp; // USP if sflag, else SSP (on the 68020 the SSP is the one that mflag selects: MSP or ISP)
    uint32_t pc;
    uint16_t ird, irc;
    uint32_t flagX, flagN, flagZ, flagV, flagC; // 0 or 1 (flagZ = 1 means zero)
    bool sflag, tflag;
    int imask; // 0..7
    uint64_t cycles;
    int ipl, lastIpl; // 0..7
    bool nmiPending;
    bool halted, stopped;
    bool inGroup0; // always false outside step() / run() / reset(); loadState() ignores the value and clears it
    // PC that a bus or address error would stack, as set by the last instruction or exception processing; cleared
    // when the next instruction starts and by reset() / setRegisters(). 0xffffffff = none set (the default rule)
    uint32_t faultPc;
    bool faultNotInstr;
    bool noTrace;
    bool inIack; // always false outside step() / run() / reset(); loadState() ignores the value and clears it
    uint16_t curOp;
    // Control registers (ControlRegisters). loadState() rejects sfc or dfc above 7, and any nonzero value for a model
    // without them (the 68000)
    uint32_t vbr, sfc, dfc;
    // Since version 5: the 68020 and later models. Value-initialized (0 / false) for the others, and loadState()
    // rejects other values for them: SR bits T0 and M, the supervisor SP that mflag does not select (ISP if mflag, else
    // MSP), CACR (the bits that the model keeps: ControlRegisters::cacr) and CAAR. The 68060 has no T0, no second
    // supervisor SP and no CAAR: t0flag, otherSsp and caar are 0 there
    bool t0flag, mflag;
    uint32_t otherSsp;
    uint32_t cacr, caar;
    // The cache holding register of the 68020 and 68030 (the last long word of instructions fetched: its address with
    // FC2 in bit 0, bit 1 clear, and its value) and the CDIS input (Cpu::setCacheDisabled()). The cache entries:
    // CacheState (68020), Cache030State (68030)
    uint32_t holdAddr, holdData;
    bool holdValid;
    bool cacheDisabled;
    // The 68020's overlap: clocks that the last instruction left to the next (README, "MC68020"). On the 68040 also the
    // last instruction's execute time
    uint8_t overlap;
    // Version 5, the 68020: a coprocessor instruction that waits between two steps (README, "MC68020"). copState 0:
    // none (then the other fields are 0); 1: it reads the response CIR again in the next step; 2: FRESTORE reads the
    // restore CIR again. copInterrupts: interrupts may be taken before that (frame $9). copOp, copPc: the operation
    // word and its address (pc, ird and irc are then those inside the instruction: pc is the scanPC - 2), copIrc: the
    // word after the operation word, copEa: the effective address evaluated last, copInternal: the internal word of
    // frame $9, copFormat: the format word that FRESTORE read from memory
    uint8_t copState;
    bool copInterrupts;
    uint16_t copOp, copIrc, copInternal, copFormat;
    uint32_t copPc, copEa;
    // Also version 5, the 68010's loop mode. Value-initialized for the other models and when not in loop mode:
    // loopActive, in loop mode, with loopOp the looped instruction and loopStart the cycle count at the start of the
    // pass. loadState() refuses a loopOp that is not loopable, and ird other than a DBcc or loopOp with a DBcc in irc
    bool loopActive;
    uint16_t loopOp;
    uint64_t loopStart;
    // Version 6: a long word of the instruction stream whose fetch had a bus error that has not been taken yet (README,
    // "MC68020", "MC68040"): the address (a multiple of 4) | 1 | FC2 << 1, or 0. The 68040 has one; the 68020 and 68030 up to
    // two, the second in failedFetchNext (only after failedFetch; 0 for the other models). loadState() takes
    // failedFetch for every model: on the 68000 and 68010 the next instruction is fetched again, and that clears it.
    // For the 68040, the 68000 and the 68010 it refuses a value that is not the long word of the word at pc or at
    // pc + 2, unless halted is set. Cpu::setRegisters() drops such a value
    uint32_t failedFetch;
    uint32_t failedFetchNext;
    bool failedFetchAtc; // 68040: it was an ATC fault, not a bus error; false if failedFetch is 0, and on the 68020/030
    // Also version 6, the 68060: an exception has started a handler whose first instruction has not run yet, so that
    // no interrupt is taken before it (UM60 8-3). loadState() refuses true for another model
    bool interruptHeld;
    // Also version 6, the 68020 and 68030: bit 0 (failedFetch) and bit 1 (failedFetchNext): only the second word of the
    // long word is missing: the first is in the pipe, or the handler of an earlier fault has given it. 0 for the others
    uint8_t failedFetchLow;
};

// The contents of the 68020's instruction cache (Cpu::saveCacheState() / loadCacheState()), apart from CpuState:
// restore with loadState() first (it selects the model), then loadCacheState(). Entry n holds the long word whose
// address has bits 7-2 = n.
struct CacheState {
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveCacheState() writes VERSION; loadCacheState() accepts only it
    Model model;      // loadCacheState() returns false for another model than the Cpu's
    uint32_t instTag[64];  // address bits 31-8 of each entry, with FC2 in bit 0 (bits 7-1 are 0)
    uint32_t instData[64]; // the long word, the word at the lower address in bits 31-16
    uint64_t instValid;    // bit n: entry n is valid
};

// The state of the 68030's MMU (Cpu::saveMmuState() / loadMmuState()), apart from CpuState: the registers and the
// address translation cache, with what decides which entry is replaced next. Entries that are not valid are saved as 0,
// and loadMmuState() ignores what they hold.
struct MmuState {
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveMmuState() writes VERSION; loadMmuState() accepts only it
    Model model;      // loadMmuState() returns false for another model than the Cpu's
    MmuRegisters registers;
    uint32_t atcTag[22];  // logical address bits 31-8; the function code in bits 3-1; bit 0: the entry is valid
    uint32_t atcData[22]; // physical address bits 31-8; B in bit 3, CI in bit 2, WP in bit 1, M in bit 0; only B if B is set
    uint32_t atcUsed;     // the history bits: bit n is that of entry n
    uint8_t atcNext;      // the entry, 0 to 21, at which the search for one to replace starts
};

// The contents of the 68030's caches (Cpu::saveCache030State() / loadCache030State()), apart from CpuState. Long word n
// is in line n / 4 and has the address bits 7-2 = n. What is not valid is saved as 0, and loadCache030State() ignores
// what is there.
struct Cache030State {
    static constexpr uint32_t VERSION = 1;
    uint32_t version; // saveCache030State() writes VERSION; loadCache030State() accepts only it
    Model model;      // loadCache030State() returns false for another model than the Cpu's
    struct Lines {
        uint32_t tag[16];  // logical address bits 31-8; instructions: FC2 in bit 0; data: the function code in bits 2-0
        uint32_t data[64]; // the long word, the byte at the lowest address in bits 31-24
        uint64_t valid;    // bit n: long word n is valid
    };
    Lines inst, data;
};

namespace detail {

// The extension block (Cpu::setExtension()), in memory that the user gives. Internal layout: a header, then the detail
// blocks, each at a byte offset. setExtension() constructs the header there and takeDetail() each block when it is
// taken (placement new: their lifetime begins there); they are reached through YAC68K_LAUNDER
struct ExtDetail { // one 16 MB area above the first
    static void* operator new(size_t, void* p) noexcept { return p; }
    static void operator delete(void*, void*) noexcept {}
    uint8_t pageClass[256];
    const uint8_t* fastRead[2][256]; // [0] user, [1] supervisor, as CpuCore::fastRead_
    uint8_t* fastWrite[2][256];
};
struct ExtHeader {
    static void* operator new(size_t, void* p) noexcept { return p; }
    static void operator delete(void*, void*) noexcept {}
    static constexpr int CLASSES = 16;
    static constexpr uint8_t AREA_DETAIL = 0x80; // area[]: AREA_DETAIL + the number of its detail block
    uint8_t classWidth[CLASSES];                 // BusClass::portWidth
    // WaitStates: read8, read16, read32, write8, write16, write32; and those of the further cycles of a burst, read, write
    uint8_t classWaits[CLASSES][8];
    uint8_t lowClass[256];                       // the class of each page of the first 16 MB
    uint8_t area[256];                           // per 16 MB area ([0] unused): its class, or AREA_DETAIL + block
    uint8_t blocks, used;                        // detail blocks in the memory, and taken
    uint8_t classCache[CLASSES];                 // BusClass::cacheInhibit in bits 1-0, termination in bits 3-2
};
constexpr size_t EXT_HEADER_SIZE = (sizeof(ExtHeader) + alignof(ExtDetail) - 1) / alignof(ExtDetail) * alignof(ExtDetail);
constexpr int EXT_MAX_BLOCKS = 127;

// A direct-mapped cache of 64 long words in LINES lines of LONGS long words, with a tag per line and a valid bit per
// long word; long word n holds the address with bits 7-2 = n. The 68020's instruction cache is <64, 1> (UM 4-1); the
// 68030's caches are <16, 4> (UM30 6-4). The tag is address bits 31-8 and the function code bits that the cache
// compares.
template <int LINES, int LONGS> struct DirectCache {
    static constexpr int SLOTS = 64;
    static_assert(LINES > 0 && LONGS > 0 && LONGS < 64 && LINES * LONGS == SLOTS, "64 long words in whole lines");
    // Placement form only: CpuCore starts the union member's lifetime with it (no <new>, and no memset call)
    static void* operator new(size_t, void* p) noexcept { return p; }
    static void operator delete(void*, void*) noexcept {}
    void clear() {
        for (int i = 0; i < LINES; i++) tag[i] = 0;
        for (int i = 0; i < SLOTS; i++) data[i] = 0;
        valid = 0;
    }
    uint32_t tag[LINES];
    uint32_t data[SLOTS];
    uint64_t valid;
    static int slot(uint32_t addr) { return (int)((addr >> 2) & (SLOTS - 1)); }
    bool hit(uint32_t addr, uint32_t t) const {
        const int s = slot(addr);
        return ((valid >> s) & 1) && tag[s / LONGS] == t;
    }
    // Store a long word; a new tag invalidates the other long words of the line
    void store(uint32_t addr, uint32_t t, uint32_t v) {
        const int s = slot(addr), line = s / LONGS;
        if (tag[line] != t) {
            valid &= ~((((uint64_t)1 << LONGS) - 1) << (line * LONGS));
            tag[line] = t;
        }
        data[s] = v;
        valid |= (uint64_t)1 << s;
    }
};

// The state of the CPU, shared by all models, and the functions that only read or write the state. The instruction
// code is in the class template Core<MODEL> (src/m68k_core.h), derived from this class without data members of its
// own. Internal: use Cpu.
class CpuCore {
public:
    explicit CpuCore(Bus* bus);
    // Placement form only: Cpu constructs a model's core in its own storage (no heap, and no need for <new>)
    static void* operator new(size_t, void* p) noexcept { return p; }
    static void operator delete(void*, void*) noexcept {}

    void saveState(CpuState& s) const;
    static bool validState(const CpuState& s); // except the version and the model (Cpu::loadState())
    // 68010 loop mode (UM appendix A): the instructions of table A-1 in their one-word forms
    static bool loopable(uint16_t op);
    void assignState(const CpuState& s);
    void getRegisters(Registers& r) const;
    void setRegisters(const Registers& r);
    // Registers::pc of getRegisters(). While stopped by STOP, pc_ points at the next instruction and IRD / IRC still
    // hold STOP and its immediate: give the address of the STOP, so that PC and the two prefetch words agree
    // (setRegisters() with them runs STOP again)
    // 68020: while a coprocessor instruction waits between two steps, pc_ is its scanPC - 2: give the instruction's address
    // While stopped: the address of the STOP, or of the 68060's LPSTOP ($F800, 6 bytes)
    uint32_t pc() const { return stopped_ ? pc_ - (oneSsp() && ird_ == 0xf800 ? 6 : 4) : copState_ ? copPc_ : pc_; }
    void getControlRegisters(ControlRegisters& r) const;
    bool setControlRegisters(const ControlRegisters& r);
    bool waitingInStop() const {
        return stopped_ && !halted_ && !(ipl_ > imask_ || (ipl_ == 7 && (nmiPending_ || lastIpl_ != 7)));
    }
    static constexpr int FAST_PAGES = 256;
    void setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write);
    void clearFastPages();
    bool setExtension(void* memory, size_t size);
    bool setBusClass(int n, const BusClass& c);
    bool setPageClass(uint32_t firstPage, uint32_t count, int n);
    bool setFastPage32(bool supervisor, uint32_t page, const uint8_t* read, uint8_t* write);
    ExtDetail* takeDetail(int area);
    ExtHeader* ext() const; // the header of the extension block (only when extMem_ is set)
    ExtDetail* extDetail(int block) const;

    uint32_t d_[8];
    uint32_t a_[8];       // a_[7] is the active SP
    uint32_t inactiveSp_; // USP if S = 1, else SSP
    uint32_t pc_;
    uint16_t ird_, irc_;
    // SR, split into fields
    uint32_t flagX_, flagN_, flagZ_, flagV_, flagC_; // 0 or 1 (flagZ_ = 1 means zero)
    bool sflag_, tflag_;
    bool t0flag_ = false, mflag_ = false; // 68020: SR bits T0 and M
    int imask_;

    Bus* bus_;
    uint64_t cycles_ = 0;
    int ipl_ = 0;
    int lastIpl_ = 0;
    bool nmiPending_ = false;
    bool halted_ = false;
    bool stopped_ = false;
    // Something to do before the next instruction: halted, stopped, an interrupt to sample or take, or endRun().
    // One flag, so that the instruction loop tests one value. Every change of its inputs calls updateAttention()
    // (YAC68K_CHECK_ATTENTION checks this before each instruction).
    bool attention_ = false;
    bool running_ = false;    // inside run()
    bool endRequest_ = false; // endRun() was called in this run()
    uint8_t copState_ = 0;    // 68020: a coprocessor instruction waits between two steps (src/m68020_cop.inc)
    bool computeAttention() const {
        return halted_ || stopped_ || otherAttention();
    }
    bool otherAttention() const {
        return nmiPending_ || ipl_ != lastIpl_ || ipl_ > imask_ || endRequest_ || pipeFault_ ||
               copState_ || failedFetch_ || interruptHeld_;
    }
    void updateAttention() { attention_ = computeAttention(); }
    bool busLocked_ = false; // between Bus::busLock(true) and busLock(false) (CAS, CAS2)
    static constexpr uint32_t NO_FAULT_PC = 0xffffffff;
    uint32_t faultPc_ = 0;     // PC pushed by a group 0 exception if faultPcSet_ (else pc_ + 2)
    // inSnoop_ to inIack_, and inFill_ below, are set only inside a call. The next one clears them, as a Bus callback may
    // have left the last one for good (Core::enter(); README, "Leaving a callback"): beside each other, for one store.
    // inGroup0_ to noTrace_ are one too, that of the 68000 for each instruction
    bool inSnoop_ = false; // 68040, 68060: a snoop function writes a line; a bus error goes to Unit040::snoopAbort_
    bool inWalk_ = false;  // in a table search; on the 68030 Cpu::busError() then ends it (src/m68030_mmu.inc)
    bool inGroup0_ = false; // in the exception processing of a bus or address error, or in reset(): another one halts
    // In an acknowledge cycle: interrupt (a bus error gives a spurious interrupt) or BKPT. 68040: also in a write or an
    // instruction fetch whose bus error does not end the instruction (src/m68040_fault.inc)
    bool inIack_ = false;
    // Reset per instruction: faultPcSet_, noTrace_, flow_ and copDialog_, together for one store. flow_: 68020, the
    // instruction changed the flow of control (jump()). copDialog_: 68020, in the dialog of a coprocessor instruction
    // now (a bus fault there: src/m68020_fault.inc)
    bool faultPcSet_ = false, noTrace_ = false, flow_ = false, copDialog_ = false;
    void setFaultPc(uint32_t pc) {
        faultPc_ = pc;
        faultPcSet_ = true;
    }
    bool faultNotInstr_ = false;
    bool inFill_ = false; // 68030: in the bus cycles that only complete a cache entry: Cpu::busError() ends them
    // 68060: L in the BUSCR is set and LOCK waits for an operand or is asserted; operands go the slow way
    bool lock060_ = false;
    bool lockHeld060_ = false; // the first part of a bit field in 5 bytes: LE ends the lock only after the last one
    jmp_buf iackAbort_{}; // value-initialized: a change of model copies the whole state
    uint16_t curOp_ = 0; // opcode being executed (pushed in a group 0 exception frame)
    Model model_ = Model::M68000;
    uint32_t vbr_ = 0, sfc_ = 0, dfc_ = 0; // control registers (68010 and later)
    // The timing of the 68020 and 68030 (src/m68020_timing.inc), and of the 68040, which gives some of the members
    // another meaning (src/m68040_timing.inc). A unit is an instruction, or exception processing
    // outside one (an interrupt, a trace); while one runs, its bus cycles are counted here and only their wait states
    // go to cycles_. Near the start of the object, as flow_ below: every instruction reads and writes them, and a small
    // offset is a shorter access on some hosts (AArch64: one instruction up to 4 KB for a byte)
    struct Timing020 {
        // Set by the start of a unit (beginTiming020()): together, so that it takes few stores
        uint16_t data = 0;                        // data cycles (reads and writes)
        uint16_t fetchLongs = 0, fetchCycles = 0; // long words prefetched from the Bus, and their bus cycles
        int16_t exc = -1;                         // the vector of the exception that the unit took, or -1
        int16_t row = -1;                         // the row of an interrupt or trace unit, or -1, or COP_PASSED
        uint8_t ixCount = 0;   // the indexed modes used (ixKind)
        uint8_t carryNext = 0; // the overlap that the unit leaves: 1 + the wait states if its last data cycle is a write
        bool special = false;  // exc, row or bkpt is set: whoever sets one sets this too, or endInstr020() takes
                               // the quick path (quickTime020()) and the unit loses that time
        bool bkpt = false;     // BKPT runs the instruction that its acknowledge cycle gave
        bool fetching = false; // a prefetch is on the Bus
        bool counting = false; // a unit is running
        uint8_t carry = 0;           // the overlap that the last unit left to this one (clocks)
        uint8_t ixKind[2] = {0, 0}; // the kinds of the indexed modes used, in their order
        // Set by the handlers that have several rows, whenever they run (not cleared by a unit's start): the case of
        // the instruction (CHK2, DIVS.L, MOVES to memory, a bit field of 5 bytes, CALLM / RTM type, RTE format), and
        // MOVEM's registers or CALLM's copied bytes
        uint8_t var = 0;
        uint16_t n = 0;
        uint16_t op = 0; // the opcode whose row the unit takes (not curOp_: MOVE.B/W to -(An) sets that to the next)
        // 68030 (src/m68030_timing.inc), set by the start of a unit: its data reads (bus cycles, and data cache hits,
        // which make none), and of these the hits (hitBits030: bit i for read i < 8), the wait states of reads 0 to 3
        // (with the clock of an asynchronous cycle), the sum over all reads of their wait states up to 2 (MOVEM), the
        // data writes and the wait states of the last. walkClocks030: the clocks of the bus cycles of a table search
        // since its last descriptor, walkFirst030 those of the first long word of a long one. tasByte030: the byte of
        // TAS's operand while its fill reads the rest of the long word (src/m68030_cache.inc), 0xff otherwise
        uint8_t reads030 = 0, hits030 = 0, hitBits030 = 0, writes030 = 0, writeWait030 = 0;
        uint8_t readWait030[4] = {0, 0, 0, 0};
        uint8_t tasByte030 = 0xff;
        uint16_t capped030 = 0;
        uint16_t walkClocks030 = 0, walkFirst030 = 0;
        // 68030: the long words of code from the Bus since Blocks030 last cleared this. fetchLongs is only for the time,
        // and the dialog with a coprocessor begins it again inside an instruction (copPass()). 32 bits: a coprocessor can ask for words without end
        uint32_t busLongs030 = 0;
    } t020_;
    // 68020 bus faults, what every operand, fetch or instruction uses (the others, and what these are, further down).
    // Here for the small offset, as t020_. The constants that start an operand are together: one store
    uint8_t opSize_ = 0, opDone_ = 0;
    bool opWrite_ = false, opActive_ = false;
    uint8_t opFc_ = 0;
    bool pipeFault_ = false, fetchHook_ = false;
    // and other bytes that they test
    bool cacheDisabled_ = false; // the CDIS input
    uint32_t opAddr_ = 0, opPart_ = 0, opValue_ = 0;
    uint32_t fetchLa_ = 0;
    uint32_t snapOtherSsp_ = 0; // the SSP that M did not select at the start (the snapshot has the two others)
    // 68020 exceptions (src/m68020_exc.inc), set and used within one instruction: its address for the format $2
    // frame (kept apart from instrPc_, which other code may move), traceFlow_ when T1 T0 was 01 at its start (trace only a change of flow)
    uint32_t frameInstr_ = 0;
    bool traceFlow_ = false;
    // The bus cycle in progress, for the special status word and the data output buffer of the 68010's format $8
    // frame. Set by the 68010 only; not part of the saved state (it is used only inside a bus cycle)
    enum : uint8_t { CYCLE_DATA = 1, CYCLE_RMW = 2, CYCLE_HB = 4, CYCLE_BYTE = 8, CYCLE_PROG = 16 }; // PROG: program space
    uint8_t cycleKind_ = 0;   // CYCLE_DATA: a data read (else, for a read, an instruction fetch)
    uint16_t cycleValue_ = 0; // the word or byte being written
    // 68010: continuing an instruction after RTE of a format $8 frame. The instruction is run again from its start,
    // and the bus cycles it had completed before the fault are replayed from a log kept in the frame. Nothing of this
    // outlives a step(): the frame holds it in between. snapD_ to snapFlags_ are in the order of what they copy (d_ to
    // flagC_), so that a compiler can copy them in large pieces
    static constexpr int FRAME8_LOG = 7; // words of read data in the frame
    uint32_t snapD_[8] = {}, snapA_[8] = {}, snapInactiveSp_ = 0; // registers at the start of the instruction
    uint32_t instrPc_ = 0; // address of the instruction being executed (68010, 68020 and 68030)
    uint16_t instrOp_ = 0, snapIrc_ = 0; // instrOp_: its first word (curOp_ may change in MOVE)
    uint32_t snapFlags_[5] = {};         // X N Z V C at the start (getSR() costs more)
    uint32_t snapSys_ = 0; // T1, T0, S, M and the mask at the start, kept when they first change (ISTATE_SYS)
    // The state of the instruction, reset with one store: bits 7-0 the bus cycles completed, 15-8 the reads among them
    // (their data in readLog_), 23-16 1 an instruction handler is running, 0 exception processing between
    // instructions, 2 the trace exception; bit 24 restart (nothing changed yet that a run from the start would not
    // redo: RTE reading its frame); bit 25 MOVEM to registers; bit 26 snapSys_ holds T, S and the mask at the start;
    // bit 27 an interrupt taken out of STOP (IRD and IRC are STOP's, not those of the instruction at the PC); bit 28 a
    // level 7 interrupt (taken on the edge: with the mask at 7, its request is gone once it is taken); bit 29 refetch()
    // reads the word in IRC again (68020 and 68030)
    uint32_t istate_ = 0;
    static constexpr uint32_t ISTATE_SYS = 1u << 26;
    uint16_t readLog_[64] = {};
    // T1, T0, S, M and the mask (T0 and M are 0 on the 68000 and 68010)
    uint32_t sysBits() const {
        return (tflag_ ? 0x8000u : 0) | (t0flag_ ? 0x4000u : 0) | (sflag_ ? 0x2000u : 0) | (mflag_ ? 0x1000u : 0) |
               (uint32_t)imask_ << 8;
    }
    // The SR at the start of the instruction (68010 and 68020): the system byte as saved, the flags of the snapshot
    uint16_t startSR() const {
        const uint32_t sys = istate_ & ISTATE_SYS ? snapSys_ : sysBits();
        return (uint16_t)(sys | snapFlags_[0] << 4 | snapFlags_[1] << 3 | snapFlags_[2] << 2 | snapFlags_[3] << 1 |
                          snapFlags_[4]);
    }
    void saveSys() { // 68010, 68020: before T, S, M or the mask change in an instruction (the 68000 runs it, unused)
        if (!(istate_ & ISTATE_SYS)) {
            snapSys_ = sysBits();
            istate_ |= ISTATE_SYS;
        }
    }
    bool rteUnitDone_ = false; // the step's unit, the outermost RTE's, has ended (endRteUnit020())
    // 68020: RTE of $B's whole timing record but its counts (src/m68020_timing.inc), kept while it runs the
    // instruction again: that instruction's handler (MOVES, MOVEM, BKPT, an exception) sets its own. One for each
    // depth of RTE in RTE (rerunDepth_ < 8); the outermost is the step's unit
    struct TimeCase020 {
        uint16_t op = 0, n = 0;
        int16_t exc = -1, row = -1;
        uint8_t var = 0;
        bool bkpt = false, special = false;
    } rteCase_[8];
    // rerunDepth_ to movemResume_ beside each other: one store clears them (clearRerun())
    uint8_t rerunDepth_ = 0; // RTEs running an instruction again, one in the other (the instruction was an RTE)
    enum : uint8_t { FAULT_NONE, FAULT_RERUN, FAULT_DONE, FAULT_SKIP_WRITE };
    uint8_t replayLeft_ = 0; // completed cycles still to replay
    uint8_t faultMode_ = FAULT_NONE; // the faulted cycle, after the replayed ones (beside replayLeft_: replaying())
    bool movemResume_ = false; // MOVEM to registers goes on after those it has loaded
    uint8_t replayN_ = 0;
    static constexpr int REPLAY_LOG = 64; // words: FRAME8_LOG for the 68010, up to 32 long words for the 68020
    uint16_t replayLog_[REPLAY_LOG] = {};
    // 68010 loop mode (CpuState::loopActive and the others)
    bool loopActive_ = false;
    bool loopEnding_ = false; // the DBcc that ends loop mode reads the words after it (a fault: it was in loop mode)
    uint16_t loopOp_ = 0; // the looped instruction (any value when not in loop mode)
    uint64_t loopStart_ = 0; // the cycle count at the start of the pass, moved on by addCycles() (any value otherwise)
    bool rmwDone_ = false;           // FAULT_DONE on the read of TAS: its write is done too
    uint32_t faultAddr_ = 0;
    uint16_t faultValue_ = 0;
    // MOVEM to registers keeps the registers it has loaded and the frame its progress, not their data
    uint8_t replayPos_ = 0;
    uint8_t movemDone_ = 0, movemSkip_ = 0;
    bool movemA7_ = false; // MOVEM to registers has loaded A7
    uint8_t movemFirst_ = 0, movemReg_ = 0; // reads of the transfers before the current one: not in the frame's log
    uint32_t movemBase_ = 0;
    jmp_buf abort_{};

    // ---- SR ----
    // Core<MODEL> has its own getSR() and setSR(), without T0 and M for the 68000 and 68010
    uint16_t getSR68000() const {
        return (uint16_t)((tflag_ ? 0x8000 : 0) | (sflag_ ? 0x2000 : 0) | (imask_ << 8) | (flagX_ << 4) |
                          (flagN_ << 3) | (flagZ_ << 2) | (flagV_ << 1) | flagC_);
    }
    uint16_t getSR() const { return (uint16_t)(getSR68000() | (t0flag_ ? 0x4000 : 0) | (mflag_ ? 0x1000 : 0)); }
    void setCCR(uint8_t ccr) {
        flagX_ = (ccr >> 4) & 1;
        flagN_ = (ccr >> 3) & 1;
        flagZ_ = (ccr >> 2) & 1;
        flagV_ = (ccr >> 1) & 1;
        flagC_ = ccr & 1;
    }
    void setSupervisor(bool s) {
        if (s != sflag_) {
            uint32_t t = a_[7];
            a_[7] = inactiveSp_;
            inactiveSp_ = t;
            sflag_ = s;
        }
    }
    // 68020: switch between ISP and MSP (the SSP that M selects is in a_[7] if S = 1, else in inactiveSp_)
    void setMaster(bool m) {
        if (m != mflag_) {
            uint32_t& selected = sflag_ ? a_[7] : inactiveSp_;
            uint32_t t = selected;
            selected = otherSsp_;
            otherSsp_ = t;
            mflag_ = m;
        }
    }
    // The 68020 and later models: SR bits T0 and M, ISP and MSP, CACR and CAAR. The 68060 has the M bit and CACR, but
    // one supervisor stack and no T0 (oneSsp())
    bool hasMaster() const { return model_ >= Model::M68020; }
    bool oneSsp() const { return is060(model_); }
    // The 68030 and 68EC030 are one core. The 68EC030's AC0, AC1 and ACUSR are tt0_, tt1_ and mmusr_; its tc_ stays 0
    static bool is030(Model m) { return m == Model::M68030 || m == Model::M68EC030; }
    bool hasMmu() const { return is030(model_); }
    // The cores with the 68020's bus error frames ($A, $B) and marks of failed fetches (Core<2>, Core<3>)
    static bool hasMarks(Model m) { return m == Model::M68020 || m == Model::M68EC020 || is030(m); }
    // The 68040, 68LC040 and 68EC040 are one core. Only the 68040 has the FPU: on the others fpu040_ can be nullptr
    static bool is040(Model m) { return m == Model::M68040 || m == Model::M68LC040 || m == Model::M68EC040; }
    bool hasFp040() const { return model_ == Model::M68040; }
    // The same for the 68060, 68LC060 and 68EC060, and fpu060_
    static bool is060(Model m) { return m == Model::M68060 || m == Model::M68LC060 || m == Model::M68EC060; }
    bool hasFp060() const { return model_ == Model::M68060; }
    // The bits of CACR that are stored: E and F on the 68020; on the 68030 also IBE, ED, FD, DBE and WA (UM 6-20)
    // 68040: DE and IE, the enable bits of its two caches. 68060: EDC, NAD, ESB, DPI, FOC, EBC, EIC, NAI and FIC (UM60
    // 5-5, 5-6)
    static uint32_t cacrBits(Model m) {
        return is060(m)             ? 0xf880e000u
               : is040(m)           ? 0x80008000u
               : is030(m)           ? 0x3313u
                                    : 3u;
    }
    void setSR68020(uint16_t sr) {
        t0flag_ = (sr & 0x4000) != 0;
        setMaster((sr & 0x1000) != 0);
    }
    void setSR68000(uint16_t sr) {
        saveSys();
        tflag_ = (sr & 0x8000) != 0;
        setSupervisor((sr & 0x2000) != 0);
        imask_ = (sr >> 8) & 7;
        updateAttention();
        setCCR((uint8_t)sr);
    }
    // From sflag_ without a choice, so that the page tables are indexed with sflag_ itself (src/m68k_core.inc)
    int fcData() const { return FC_USER_DATA | (int)sflag_ << 2; }
    int fcProg() const { return FC_USER_PROG | (int)sflag_ << 2; }
    const uint8_t* fastRead_[2][FAST_PAGES]; // [0] user, [1] supervisor
    uint8_t* fastWrite_[2][FAST_PAGES];
    // 68020. 0 / false on the other models. After the fast page tables, so that the members that the 68000 uses in
    // every instruction keep their offsets (an offset above 4 KB takes an extra instruction on some targets)
    uint32_t otherSsp_ = 0;               // the supervisor SP that M does not select (ISP if M = 1, else MSP)
    uint32_t cacr_ = 0, caar_ = 0;
    uint32_t addrMask_ = 0xffffff; // address bits on the bus: 32 on the 68020 and 68030 (Core<2>, Core<3>; others 24)
    // The instruction cache and its holding register (src/m68020_cache.inc). cache_ is a union, as a core is one model
    // at a time: startCache() begins the lifetime of the member of the model (constructor, change of model)
    struct Caches030 {
        static void* operator new(size_t, void* p) noexcept { return p; }
        static void operator delete(void*, void*) noexcept {}
        DirectCache<16, 4> inst; // the instruction cache, 16 lines of 4 long words, tag A31-A8 and FC2 (UM30 6-4)
        DirectCache<16, 4> data; // the data cache, the same with FC2-FC0 in the tag (UM30 6-6)
    };
    union CacheStore {
        DirectCache<64, 1> inst020; // 68020: 64 entries of one long word (also the member of the 68000 and 68010)
        Caches030 c030;             // 68030: both caches
    } cache_;
    uint32_t holdKey_ = 0;  // the holding register: long word address | HOLD_VALID | FC2 (bit 0); 0 = empty
    uint32_t holdData_ = 0;
    static constexpr uint32_t HOLD_VALID = 2;
    bool hasCacheDisable() const { return cacheDisableOf(model_); }
    // The models with CDIS: setCacheDisabled() and CpuState::cacheDisabled
    static bool cacheDisableOf(Model m) {
        return m == Model::M68020 || m == Model::M68EC020 || is030(m) || is040(m) || is060(m);
    }
    // The 68020's instruction cache (68020 and 68EC020); the 68030's caches
    bool has020Cache() const { return model_ == Model::M68020 || model_ == Model::M68EC020; }
    // MOVEC to CACR (UM 4-3, 4-4; UM30 6-22): C (68030: CI) clears all entries of the instruction cache, CE (CEI) the
    // entry of CAAR bits 7-2 (no tag compare), whatever E and F are; both read 0. The 68030's CD and CED do the same
    // for its data cache. The bits of cacrBits() are kept
    void writeCacr(uint32_t v) {
        if (has020Cache()) {
            if (v & 8) cache_.inst020.valid = 0;
            if (v & 4) cache_.inst020.valid &= ~((uint64_t)1 << ((caar_ >> 2) & 63));
        } else if (is030(model_)) { // not the 68040 (setControlRegisters())
            clear030(v);
        }
        cacr_ = v & cacrBits(model_);
    }
    void invalidateCache() { // all entries and the holding register
        if (is030(model_)) clear030(CACR_CI | CACR_CD);
        else cache_.inst020.valid = 0;
        holdKey_ = holdData_ = 0;
    }
    enum : uint32_t { CACR_CEI = 4, CACR_CI = 8, CACR_IBE = 0x10, CACR_ED = 0x100, CACR_FD = 0x200, CACR_CED = 0x400,
                      CACR_CD = 0x800, CACR_DBE = 0x1000, CACR_WA = 0x2000 };
    // The 68030's part of the three (src/m68k_state.cpp, where builds without the 68030 leave it out)
    void clear030(uint32_t cacr);
    void startCache(); // the member of cache_ for model_, cleared, and the holding register empty
    void saveCacheState(CacheState& s) const;
    static bool validCacheState(const CacheState& s);
    void assignCacheState(const CacheState& s);
    // The 68030's (src/m68k_state.cpp, only in builds with it)
    void saveMmuState(MmuState& s) const;
    static bool validMmuState(const MmuState& s); // except the model
    void assignMmuState(const MmuState& s);
    void saveCache030State(Cache030State& s) const;
    static bool validCache030State(const Cache030State& s); // except the model
    void assignCache030State(const Cache030State& s);
    unsigned char* extMem_ = nullptr; // the memory of the extension block, or nullptr (used by the 68020 and later)
    // 68020 bus faults (src/m68020_fault.inc). The data operand in progress: where it starts, its size, the bytes
    // done (opPart_ holds those read), the value written and its function code. opActive_ is clear for an
    // instruction fetch. opLock_: the state when a locked (read-modify-write) sequence began, else 0xffff
    // (opAddr_ to opFc_, which every operand sets, are near the start of the object: see there)
    uint16_t opLock_ = 0xffff; // bits 7-0 the operands completed, 15-8 the reads among them
    // RTE of a $B frame: the faulted operand had faultSkip_ bytes done, those read in faultPart_; faultData_ is the
    // data input buffer (DF clear on a read)
    uint32_t faultPart_ = 0, faultData_ = 0;
    // and its SSW bits 8-0 (DF RM RW SIZE FC), data output buffer (what a write made again sends) and size, also for a
    // later frame before it is reached
    uint32_t faultOut_ = 0;
    uint16_t faultSsw_ = 0;
    uint8_t faultSize_ = 0;
    uint8_t faultSkip_ = 0;
    // An odd branch target (pipeOdd_): the address error is taken at the instruction boundary, as a $A frame. Marked
    // long words of the instruction stream whose fetch had a bus error (pfMark_, src/m68020_fault.inc). pipeFault_:
    // either, for attend(). prefetchRerun_: the instruction is to run again after a fetch fault was deferred
    bool pipeOdd_ = false, pfUsed_ = false, prefetchRerun_ = false;
    bool mmuDone_ = false; // 68030: an MMU instruction has done all but its last prefetch (src/m68030_fault.inc)
    uint32_t pfMark_[2] = {}, pfWord_ = 0;
    // The logical address of the long word being fetched from the Bus (the 68030's Bus sees the physical one), for its
    // mark if the fetch fails: fetchLa_, near the start of the object
    // RTE of a $B frame: the stage C and B images (+$0C, +$0E) that the frame gives in place of a fetch (RC, RB clear):
    // imgKey_ the word's address | 1, or 0. fetchHook_: a mark or an image is there (the fetch path looks)
    uint32_t imgKey_[2] = {};
    uint16_t imgVal_[2] = {};
    // pfLow_, bit n: pfMark_[n] is for the second word of its long word only: the first came from an image, or was
    // in the pipe already
    uint8_t pfLow_ = 0;
    // No bus fault in progress or pending (setRegisters(), loadState(), reset())
    void clearFaults020() {
        pipeFault_ = pipeOdd_ = pfUsed_ = prefetchRerun_ = mmuDone_ = opActive_ = fetchHook_ = false;
        pfMark_[0] = pfMark_[1] = imgKey_[0] = imgKey_[1] = 0;
        pfLow_ = 0;
        opLock_ = 0xffff;
        rerunDepth_ = 0;
        copDialog_ = copTraceTake_ = false;
        if (blocks_) blocks_->fault = nullptr, blocks_->slow = nullptr; // (loadState() can change the model)
    }
    // No instruction is being run again by RTE of $8 or $B. That is so between two steps, but not after a Bus callback
    // that left step() in the middle of one (Core::enter(), loadState(), setModel(); reset(): endContinuation()). Apart
    // from clearFaults020(), as fault020() needs these for the frame of a second fault
    void clearRerun() {
        rerunDepth_ = replayLeft_ = 0;
        faultMode_ = FAULT_NONE;
        movemResume_ = false;
    }
    // 68020 coprocessor interface (src/m68020_cop.inc). The fields of the instruction in progress; copState_ is set
    // only while it waits between two steps (CpuState::copState), and then the other fields are in the saved state
    // (copState_ is with the other inputs of attention_, in the padding before faultPc_)
    enum : uint8_t { COP_NONE = 0, COP_RESPONSE = 1, COP_RESTORE = 2 };
    // copInternal_, the internal word of frame $9: the trace bits T1 and T0 when the instruction started, whether
    // copEa_ holds an evaluated address, and whether a transfer status register and scanPC primitive with DR = 1 made
    // the instruction a change of flow (for T0). Other bits are 0
    enum : uint16_t { COP_T1 = 1, COP_T0 = 2, COP_EA = 4, COP_FLOW = 8, COP_INTERNAL_BITS = 15 };
    // Whether a dialog can go on with this operation word: cpGEN or a conditional instruction (for RTE of frame $9 and
    // loadState()), or FRESTORE with its addressing modes
    static bool copResumable(uint16_t op, uint16_t internal);
    static bool copRestoreOp(uint16_t op);
    // What validState() demands of a dialog that waits (state COP_RESPONSE or COP_RESTORE), besides IRD = op and not
    // halted or stopped; also checked where a dialog starts to wait (copSuspend()), so that no frame leads elsewhere
    static bool copWaitValid(Model model, int state, uint16_t op, uint16_t internal, uint16_t format, bool interrupts);
    bool copInterrupts_ = false;
    uint8_t writeFaults_ = 0; // 68040, below
    bool failedFetchAtc_ = false, translate040_ = false, slow040_ = false;
    // 68060: exception processing has ended and the first instruction of the handler has not run yet; no interrupt
    // before it (UM60 8-3, 8-14; src/m68060_core.inc)
    bool interruptHeld_ = false;
    uint16_t copOp_ = 0, copIrc_ = 0, copInternal_ = 0, copFormat_ = 0;
    uint32_t copPc_ = 0, copEa_ = 0;
    // The position in the dialog, for a bus error there ($B kind 7, src/m68020_fault.inc; #222): the dialog is a row of
    // steps, each with at most one access, whose effects count only when it is complete. copPhase_: what runs (the
    // response read, a primitive, the end of the instruction, the frame of FSAVE, the rest of FRESTORE); copResp_: the
    // primitive in service; copStep_: the steps complete in the phase; copSel_: the value that the phase read from the
    // register select, operand address or restore CIR (or the condition); copHeld_: the value on its way between two
    // steps; copStepPc_: the PC at the start of the step. A bus error puts back the registers as at the start of the
    // step (beginSnap020()'s snapshot, taken again after each step), and RTE skips the complete steps (copSkip_). These
    // are dead when step() returns: the waits begin at the response read, which needs none of them
    enum : uint8_t { COPP_RESPONSE = 0, COPP_PRIMITIVE = 1, COPP_END = 2, COPP_SAVE = 3, COPP_RESTORE = 4 };
    uint8_t copPhase_ = 0;
    bool copResuming_ = false;
    // RTE of $B kind 7 with DF clear for a failed access to an interface register: the handler made it; a read gives
    // copHandlerValue_ (the frame's data input buffer)
    bool copHandlerDid_ = false;
    // RTE of $B kind 7 for a failed write to an interface register, DF set: it is made again with the frame's data
    // output buffer (the handler may have changed it, or the register that the value came from)
    bool copResend_ = false, copPendingWrite_ = false;
    uint8_t copPendingCir_ = 0, copPendingSize_ = 0; // the failed access, from the frame's internal words (not +$10)
    uint32_t copResendValue_ = 0;
    bool copExc_ = false; // exception processing in the dialog (copTake(), a trap): its frame is written again
    bool copTraceTake_ = false; // copTake() of a post-instruction exception that is traced, while it fetches the handler
    uint16_t copStepIrd_ = 0;
    uint32_t copHandlerValue_ = 0;
    uint16_t copResp_ = 0, copStep_ = 0, copSkip_ = 0;
    uint32_t copSel_ = 0, copHeld_ = 0, copStepPc_ = 0;
    // 68040 bus errors (src/m68040_fault.inc). failedFetch_: a long word of the instruction stream whose fetch failed
    // and that has not been used yet: address | 1 | FC2 << 1, or 0. undo040_: what the instruction has changed.
    // Above, with the other small members: writeFaults_, its writes that did not happen; failedFetchAtc_, failedFetch_
    // is an ATC fault; translate040_, TC or a TTR is enabled (updateTranslate040()); slow040_, set when writeFaults_,
    // failedFetch_ or translate040_ is, or a cache is on: one test for an access. The slow paths look at each of them
    uint32_t failedFetch_ = 0, undo040_ = 0;
    // Give up an instruction that waits: the pipe as at its start, so that it runs again from the beginning
    void copGiveUp() {
        if (!copState_) return;
        pc_ = copPc_;
        ird_ = copOp_;
        irc_ = copIrc_;
        copState_ = COP_NONE;
        updateAttention();
    }
    // 68030 PMMU registers (MmuRegisters; src/m68k_state.cpp). 0 on the other models
    uint32_t tc_ = 0, tt0_ = 0, tt1_ = 0;
    uint64_t crp_ = 0, srp_ = 0;
    uint16_t mmusr_ = 0;
    enum : uint32_t {
        TC_BITS = 0x83ffffffu,
        TC_E = 0x80000000u,
        TC_SRE = 0x02000000u,
        TC_FCL = 0x01000000u,
        TT_BITS = 0xffff8777u,
        TT_E = 0x8000u,
        TT_CI = 0x400u,
        TT_RW = 0x200u,
        TT_RWM = 0x100u
    };
    static constexpr uint64_t RP_BITS = 0xffff0003fffffff0ull; // CRP / SRP: bits 3-0 are not used
    enum : uint16_t { MMUSR_BITS = 0xee47 };
    static bool tcValid(uint32_t tc); // the consistency check of a TC with E = 1 (UM 9-54)
    void getMmuRegisters(MmuRegisters& r) const;
    bool setMmuRegisters(const MmuRegisters& r);
    // The 68060: nothing of the instructions before is left for the timing of the next (src/m68060_timing.inc)
    void clearTiming060();
    void moveTiming060(uint64_t by); // before cycles_ moves by (modulo 2^64): the times in M68060Unit too
    void clearMmu() {
        tc_ = tt0_ = tt1_ = 0, crp_ = srp_ = 0, mmusr_ = 0;
        flushAtc();
    }
    // The 68030's address translation cache (UM 9-17 to 9-20; src/m68030_mmu.inc): 22 entries, fully associative.
    // atcTag_: logical address bits 31-8, FC in bits 3-1, V in bit 0 (0: the entry is invalid). atcData_: physical
    // address bits 31-8, B in bit 3, CI 2, WP 1, M 0. Replacement: an invalid entry first, otherwise the first entry
    // from atcNext_ on whose bit in atcUsed_ is clear; the bits are cleared as atcNext_ passes them (one history bit
    // per entry, UM 9-18). Not part of CpuState, but of MmuState
    static constexpr int ATC_ENTRIES = 22;
    enum : uint32_t { ATC_V = 1, ATC_M = 1, ATC_WP = 2, ATC_CI = 4, ATC_B = 8 };
    uint32_t atcTag_[ATC_ENTRIES] = {};
    uint32_t atcData_[ATC_ENTRIES] = {};
    uint32_t atcUsed_ = 0;
    uint8_t atcNext_ = 0;
    bool walkLocked_ = false; // the table search took the bus lock (at its first access)
    bool xlatCi_ = false;     // CI of the TTx or ATC entry that translated the last address (CIOUT)
    uint32_t atcBad_ = 0;     // bit n: entry n was loaded with B (it may be invalid since)
    void flushAtc() {
        for (int i = 0; i < ATC_ENTRIES; i++) atcTag_[i] = 0;
        atcUsed_ = atcBad_ = 0;
        atcNext_ = 0;
        forgetXlat();
    }
    void dropAtc(int i) { // PFLUSH and PLOAD: one entry
        atcTag_[i] = 0;
        atcUsed_ &= ~((uint32_t)1 << i);
        forgetEntries((uint32_t)1 << i);
    }
    // 68040: the objects of Cpu::set68040() (yac68k/m68040.h). They stay set on the other models, which don't use them
    M68040Unit* unit040_ = nullptr;
    M68040Fpu* fpu040_ = nullptr;
    // The bits that the 68040's MMU registers have (UM40 Figures 3-3 to 3-6)
    enum : uint32_t { TC040_BITS = 0xc000u, TC040_E = 0x8000u, RP040_BITS = 0xfffffe00u, TT040_BITS = 0xffffe364u,
                      TT040_E = 0x8000u, MMUSR040_BITS = 0xfffffff7u };
    bool set68040(M68040Unit* unit, M68040Fpu* fpu) {
        if (is040(model_)) return false;
        unit040_ = unit;
        fpu040_ = fpu;
        return true;
    }
    enum : uint32_t { BUS_AHEAD040 = 6 }; // the most clocks that the bus works on after an instruction
    void moveBusy040(uint64_t cycles); // before cycles_ is replaced: what M68040Unit has as a time
    void updateTranslate040();
    // 68040: DE and IE of CACR (src/m68040_cache.inc)
    enum : uint32_t { CACR040_DE = 0x80000000u, CACR040_IE = 0x8000u };
    // 68060: EDC and EIC are the same bits. NAD, ESB, DPI, FOC, NAI and FIC (UM60 5-5, 5-6)
    enum : uint32_t { CACR060_NAD = 0x40000000u, CACR060_ESB = 0x20000000u, CACR060_DPI = 0x10000000u,
                      CACR060_FOC = 0x08000000u, CACR060_EBC = 0x00800000u, CACR060_CABC = 0x00400000u,
                      CACR060_CUBC = 0x00200000u, CACR060_NAI = 0x4000u,
                      CACR060_FIC = 0x2000u };
    bool dataCache040() const { return (cacr_ & CACR040_DE) && !cacheDisabled_; }
    bool instCache040() const { return (cacr_ & CACR040_IE) && !cacheDisabled_; }
    void updateSlow040() {
        slow040_ = writeFaults_ || failedFetch_ || translate040_ || dataCache040() || instCache040() || lock060_;
    }
    bool dirtyLines040() const;
    void getMmu040Registers(Mmu040Registers& r) const;
    static bool validMmu040Registers(const Mmu040Registers& r); // only bits that exist
    bool setMmu040Registers(const Mmu040Registers& r);
    // src/m68k_state.cpp, only in builds with the 68040
    void saveMmu040State(Mmu040State& s) const;
    static bool validMmu040State(const Mmu040State& s); // except the model
    void assignMmu040State(const Mmu040State& s);
    void saveCache040State(Cache040State& s) const;
    static bool validCache040State(const Cache040State& s); // except the model
    void assignCache040State(const Cache040State& s);
    // 68060: the objects of Cpu::set68060() (yac68k/m68060.h), as those of the 68040
    M68060Unit* unit060_ = nullptr;
    M68060Fpu* fpu060_ = nullptr;
    // The bits of the 68060's registers (UM60 Figures 4-3 to 4-5, 7-5 and 3-5). PCR060_ID: identification and revision,
    // which no write changes; the MC68060's identification is $0430, that of the MC68LC060 and MC68EC060 $0431 (UM60
    // A-1, B-1)
    enum : uint32_t { TC060_BITS = 0xfffeu, BUSCR_BITS = 0xf0000000u, BUSCR_L = 0x80000000u, BUSCR_LE = 0x20000000u,
                      PCR060_BITS = 0x83u, PCR060_ID = 0xffffff00u,
                      PCR060_MC68060 = 0x04300000u, PCR060_MC68LC060 = 0x04310000u };
    bool set68060(M68060Unit* unit, M68060Fpu* fpu) {
        if (is060(model_)) return false;
        unit060_ = unit;
        fpu060_ = fpu;
        return true;
    }
    void updateTranslate060();
    uint32_t pcr060() const; // the PCR as MOVEC reads it
    void getMmu060Registers(Mmu060Registers& r) const;
    bool setMmu060Registers(const Mmu060Registers& r);
    void getControl060Registers(Control060Registers& r) const;
    // LOCK of BUSCR (UM60 7-4, 7-5; src/m68k_state.cpp): the state of the pin, a write of the register, and the copy
    // of L and LE to SL and SLE at an exception
    enum : uint8_t { LOCK_NONE, LOCK_ARMED, LOCK_ON, LOCK_ENDED };
    void setLock060(uint8_t state);
    void writeBuscr060(uint32_t v);
    void exceptionBuscr060();
    void endBusLock(); // every model: also the lock of TAS, CAS, CAS2 and a table search
    bool setControl060Registers(const Control060Registers& r);
    static bool validMmu060Registers(const Mmu060Registers& r);
    bool validControl060Registers(const Control060Registers& r) const;
    void saveMmu060State(Mmu060State& s) const;
    bool validMmu060State(const Mmu060State& s) const;
    void assignMmu060State(const Mmu060State& s);
    void saveCache060State(Cache060State& s) const;
    static bool validCache060State(const Cache060State& s); // except the model
    void assignCache060State(const Cache060State& s);

    // The fast path of translated accesses (src/m68030_mmu.inc, "The fast path"): what is known of the entries of the
    // 68030's ATC, one bit per entry. xlatRead_ / xlatWrite_: an ordinary read / write that finds the entry needs no
    // more checks (no TTx, no B; for a write M and not WP); hostRead_ / hostWrite_: and its page is host memory at
    // atcHost_, with the bus class atcClass_. atcHint_: the entry that last translated a page, by a hash of the page
    // number and the function code; the entry's tag decides. Not part of CpuState. Last, so that the other members keep
    // their offsets
    uint32_t xlatRead_ = 0, xlatWrite_ = 0, hostRead_ = 0, hostWrite_ = 0;
    uint8_t* atcHost_[ATC_ENTRIES] = {};
    uint8_t atcClass_[ATC_ENTRIES] = {};
    static constexpr int ATC_HINTS = 64;
    uint8_t atcHint_[ATC_HINTS] = {};
    // 68030: the memory of Cpu::setBlockMemory(), nullptr without. This is at its start; the rest is in
    // src/m68030_blocks.inc
    struct BlockHead {
        // run() to the clock end: called only through this, so that a program without setBlockMemory() can be linked
        // without the code (--gc-sections). Set in m68k_state.cpp, as faultPc is: a function that m68k.cpp itself sets can
        // be called there directly too (GCC 16, -fspeculatively-call-stored-functions), and is linked then
        void (*run)(CpuCore* c, uint64_t end);
        size_t size;
        bool cacheChanged; // entries of the instruction cache were cleared or set since the last look, not by a fetch
        bool made;
        // What has changed in the map of the fast pages and bus classes since the last look: pages, with S in bit 8, or ALL
        enum : uint8_t { MOST = 8, ALL = 9 };
        uint8_t changes;
        uint16_t changed[MOST];
        // Set while the Bus is called for an operand with only the state that a callback may see (Blocks030::Call):
        // Core<3>::busError() needs the rest
        void (*fault)(CpuCore* c);
        // The last instruction whose operand went through the core from a block, if the core has done none since
        const void* slow;
        uint32_t (*faultPc)(const CpuCore* c); // CpuState::faultPc while leftOperand()
    };
    void mapChanged(int page = -1) {
        if (!blocks_) return;
        if (page < 0 || blocks_->changes >= BlockHead::MOST) blocks_->changes = BlockHead::ALL;
        else blocks_->changed[blocks_->changes++] = (uint16_t)page;
    }
    // The blocks see by the clock that step() was called since the last run(): not if it is set back
    void clockSet() {
        if (blocks_) blocks_->cacheChanged = true;
    }
    BlockHead* blocks_ = nullptr;
    void noteFaultPc(uint32_t pc) {
        faultPc_ = pc;
        faultPcSet_ = pc != NO_FAULT_PC;
    }
    // A callback has left the last run() in an operand of a block
    bool leftOperand() const { return blocks_ && (blocks_->fault || (blocks_->slow && opActive_)); }
    // Then the state is made as read() and write() leave it
    void endCall() {
        if (!blocks_) return;
        if (leftOperand()) {
            const uint32_t pc = blocks_->faultPc(this);
            if (blocks_->fault) blocks_->fault(this);
            noteFaultPc(pc);
        }
        blocks_->slow = nullptr;
    }
    bool setBlockMemory(void* memory, size_t size, size_t least);
    static void goBlocks030(CpuCore* c, uint64_t end); // Core<3>::runBlocks030()
    static uint32_t faultPc030(const CpuCore* c);      // Core<3>::Blocks030::faultPcOf()
    static void goBlocks060(CpuCore* c, uint64_t end); // Core<6>::runBlocks(): M68060Unit::goBlocks_
    bool xlatOff_ = false; // nothing is noted, so every access goes the long way: for the test that compares the two
    // Everything that can change a translation or what is behind a physical page calls this: a change of TC or TTx, of
    // an ATC entry, of the fast pages, the bus classes and the extension block. The next access to a page finds it out
    // again. On the 68040 and 68060 what is known is in their unit (src/m68k_state.cpp)
    void forgetXlat();
    void forgetEntries(uint32_t entries) { // of the 68030's ATC
        xlatRead_ &= ~entries;
        xlatWrite_ &= ~entries;
        hostRead_ &= ~entries;
        hostWrite_ &= ~entries;
    }
};

} // namespace detail

// std::launder without <new> (not available without a C++ library): Cpu reaches the core that it constructed in its
// storage through a pointer to the storage. For a compiler that claims GCC 7 or later without __builtin_launder,
// define YAC68K_LAUNDER(p) (e.g. as p) for the library and every file that includes this header. MSVC (cl), which has
// __builtin_launder only in C++17 mode, uses p as it is.
#ifndef YAC68K_LAUNDER
#if defined(__has_builtin)
#if __has_builtin(__builtin_launder)
#define YAC68K_LAUNDER(p) __builtin_launder(p)
#endif
#elif defined(__GNUC__) && __GNUC__ >= 7
#define YAC68K_LAUNDER(p) __builtin_launder(p)
#endif
#endif
#ifndef YAC68K_LAUNDER
#define YAC68K_LAUNDER(p) (p)
#endif

namespace detail {
inline ExtHeader* CpuCore::ext() const { return YAC68K_LAUNDER(reinterpret_cast<ExtHeader*>(extMem_)); }
inline ExtDetail* CpuCore::extDetail(int block) const {
    return YAC68K_LAUNDER(reinterpret_cast<ExtDetail*>(extMem_ + EXT_HEADER_SIZE + (size_t)block * sizeof(ExtDetail)));
}
} // namespace detail

namespace detail {
// The constructor of Cpu passes this, with the sizes that the program sees. The library defines the constructor only
// for its own sizes. So a program and a library that were compiled with different settings (another jmp_buf, for
// example) do not link: the linker reports an undefined symbol with this name. Nothing is compared at run time.
template <size_t SIZE_OF_CPU, size_t ALIGN_OF_CPU, size_t SIZE_OF_CPU_STATE> struct LibraryBuiltWithOtherSettings {};
typedef LibraryBuiltWithOtherSettings<sizeof(CpuCore), alignof(CpuCore), sizeof(CpuState)> SameSettings;
} // namespace detail

// A Cpu cannot be copied or moved. To snapshot or duplicate a CPU, use saveState() into a CpuState and loadState()
// from it, into the same Cpu or another one.
class Cpu {
public:
    // Save and restore the state. loadState() returns false and changes nothing if the version differs, the build
    // does not have the model, or a value is out of range (flags other than 0 / 1, imask / ipl / lastIpl outside
    // 0..7, sfc / dfc above 7, a control register other than 0 on the 68000). Otherwise it also switches to the
    // state's model.
    // Not in the state: the MMU, the caches and the FPU. They have functions of their own, below (the FPU: M68040Fpu),
    // for after loadState(). Data of the 68040 or 68060 that is only in dirty lines is lost without its Cache040State or
    // Cache060State: save that too, or call cacheSnoopRead(0, 0xffffffff) before you save the CPU and the memory, and go
    // on only if it returns true.
    // loadState() empties the caches of the 68030, 68040 and 68060, without a write of dirty lines; the 68020's keeps
    // its entries, and the MMU and the FPU stay as they are if the model does not change (README, "Saving and
    // restoring state").
    void saveState(CpuState& s) const { core()->saveState(s); }
    YAC68K_NODISCARD bool loadState(const CpuState& s);
    // An MC68000. Choose another model with setModel().
    explicit Cpu(Bus* bus) : Cpu(bus, detail::SameSettings()) {}
    Cpu(const Cpu&) = delete;
    Cpu& operator=(const Cpu&) = delete;

    // Whether the build has the model
    static bool modelAvailable(Model model);
    // Change the model, keeping the registers and the rest of the state (also the cycle counter, the interrupt level
    // and the fast pages). Returns false, and changes nothing, if the build does not have the model: check the
    // result. Call it outside step() / run() / reset(), normally before reset(). Changing the model copies the
    // CPU's state on the stack (about 4 KB with 32-bit pointers, 8 KB with 64-bit ones). A change to a model clears
    // the registers it does not have: VBR, SFC and DFC for the 68000; SR bits T0 and M, CACR, CAAR and the SSP that M
    // did not select for the 68000 and 68010 (A7 keeps its value).
    // The 68010 needs the core built with YAC68K_WITH_68010, the 68020 and 68EC020 with YAC68K_WITH_68020, the 68030
    // with YAC68K_WITH_68030, the 68040 with YAC68K_WITH_68040, the 68060 with YAC68K_WITH_68060 (all off by default;
    // README, "CPU model"). A change of model also clears the MMU registers (MmuRegisters, Mmu040Registers,
    // Mmu060Registers), empties the instruction cache and ends the overlap (CpuState::overlap). The 68060 has one
    // supervisor stack: a change to it keeps the SSP that M selected and drops the other one.
    // A failed instruction fetch that is not taken yet (CpuState::failedFetch): from the 68020 or 68030 to another
    // model, it is dropped (the words in the prefetch queue stay as they are, 0: reset() after it); from the 68040, the
    // 68020 and 68030 take it when its word is used, the 68000 and 68010 fetch again.
    // The 68040 also needs its two objects: without a call of set68040() with both, setModel(Model::M68040) returns
    // false, and so does loadState() of a 68040's state. The 68LC040 and 68EC040, in the same builds, need only the
    // M68040Unit. The same for the 68060 and set68060(). modelAvailable() tells about the build only.
    YAC68K_NODISCARD bool setModel(Model model);
    Model model() const { return core()->model_; }

    // Power-on / reset: read SSP and PC from vectors 0 and 1
    void reset();
    // Execute one instruction (or one exception) and return the cycles used (correct while that is below 2^31)
    int step();
    // Run until at least `cycles` cycles have passed and return the cycles used (usually a little more than asked).
    // Returns 0 without running for cycles <= 0. The cycle counter may wrap around. Ends earlier after endRun().
    int64_t run(int64_t cycles);
    // From a Bus callback inside run(): end run() after the current instruction, with its exception processing (a
    // following trace exception included). run() then returns the cycles used so far, which may be fewer than asked;
    // the next run() continues from there. Also works when busError() follows in the same callback. Outside run()
    // (in step(), reset() or between calls) it does nothing. Not for use from another thread. run() must return
    // normally: if a callback leaves it with longjmp or a C++ exception, the CPU still counts as inside run(), and an
    // endRun() after that makes step() execute nothing. The next run() with cycles > 0, or reset(), ends both.
    void endRun() {
        detail::CpuCore* c = core();
        if (c->running_) c->endRequest_ = c->attention_ = true;
    }

    // Interrupt request level (0..7). Set it whenever it changes.
    // The rising edge to level 7 (NMI) is sampled only between instructions; going 7 -> 0 within one instruction
    // loses it.
    void setIPL(int level) {
        core()->ipl_ = level & 7;
        core()->updateAttention();
    }

    void getRegisters(Registers& r) const { core()->getRegisters(r); }
    void setRegisters(const Registers& r) { core()->setRegisters(r); }
    // The program counter alone, without copying the other registers: always the same value as Registers::pc after
    // getRegisters(), on every model. Between instructions, the address of the next instruction (while stopped, of
    // the STOP instruction). Inside a Bus callback it is also what getRegisters() gives there: a value that moves
    // as the instruction reads its extension words and prefetches, and during exception processing. It is not the
    // address of the instruction being executed.
    uint32_t pc() const { return core()->pc(); }
    // Control registers (68010 and later; see ControlRegisters). getControlRegisters() gives 0 for those the model does
    // not have. setControlRegisters() returns false, and changes nothing: always on the 68000, for a nonzero value of a
    // register the model does not have, and for sfc or dfc above 7. On the 68020 it writes all of them: ISP and MSP
    // too (Registers::ssp is the one that the M bit selects; of setRegisters() and this, the later call wins). On the
    // 68060, isp is its one SSP and msp is 0.
    void getControlRegisters(ControlRegisters& r) const { core()->getControlRegisters(r); }
    YAC68K_NODISCARD bool setControlRegisters(const ControlRegisters& r);
    // The CDIS input from the 68020 on (README, the chapters of the models): while true the caches
    // are not used and keep their entries, those of the 68040 also data that is not in memory yet. Returns false, and
    // changes nothing, on another model. Not in a Bus callback
    bool setCacheDisabled(bool disabled);
    // The 68020's instruction cache. Save and restore the entries; restore them after loadState(). Both return false,
    // and change nothing, on a model without this cache; loadCacheState() also for another VERSION or model, or a tag
    // with bits 7-1 set.
    bool saveCacheState(CacheState& s) const;
    YAC68K_NODISCARD bool loadCacheState(const CacheState& s);
    // The MMU registers of the 68030 and 68EC030 (see MmuRegisters), for debuggers, monitors and boot code.
    // getMmuRegisters() gives 0 on the other models. setMmuRegisters() writes all of them; it returns false, and
    // changes nothing, on a model without them, for a tc, crp or srp that is not 0 on the 68EC030, for a bit that the
    // manual shows as 0 (bits 3-0 of crp and srp are ignored, as PMOVE ignores them), and for a changed register that
    // PMOVE would load with the MMU configuration exception: a TC with E = 1 that fails the consistency check (UM
    // 9-54: PS of 8 or more, and PS, IS and the TIx fields up to the first 0 add up to 32), or a CRP or SRP with DT =
    // 0. A register equal to its current value is not checked, so that the reset values (DT = 0) can be read, changed
    // and written. Read, change, write, as for ControlRegisters.
    void getMmuRegisters(MmuRegisters& r) const { core()->getMmuRegisters(r); }
    YAC68K_NODISCARD bool setMmuRegisters(const MmuRegisters& r) { return core()->setMmuRegisters(r); }
    // The state of the 68030's MMU and caches, which CpuState does not have. With them the CPU continues exactly as
    // it would have. Call them outside step() / run() / reset(), and the two load functions after loadState(), in any
    // order: loadState() selects the model and empties the caches. Nothing after them may flush the ATC, as
    // setMmuRegisters() does. The 68EC030 has them too, with AC0, AC1 and ACUSR as in MmuRegisters: loadMmuState()
    // refuses a tc, crp or srp that is not 0 there, and any valid ATC entry. All four return false, and change
    // nothing, on another model; the load functions also for another VERSION or model in the state, and for contents
    // that the CPU cannot have: a bit that does not exist, a TC with E = 1 that fails the consistency check, atcNext
    // above 21, an entry with B and other bits, a full ATC without any history bit, or data of CPU space in the data
    // cache. (A CRP or SRP with DT = 0 is accepted: PMOVE can load it.) The history bits and atcNext are not checked
    // further: other combinations that this CPU never reaches are accepted, and only change which entry is replaced
    // next.
    bool saveMmuState(MmuState& s) const;
    YAC68K_NODISCARD bool loadMmuState(const MmuState& s);
    bool saveCache030State(Cache030State& s) const;
    YAC68K_NODISCARD bool loadCache030State(const Cache030State& s);
    // For debuggers: where a read or a write of the logical address with this function code (FC_USER_DATA and so on; only
    // bits 2-0 count) would go now, as the MMU registers, the ATC and the tables are. Returns whether it would work,
    // which is result.fault == TranslationFault::None. Nothing changes: not the ATC with its history bits, not U and M in
    // the tables, not the clocks. There is no bus cycle; descriptors come from fast pages (supervisor, read) and
    // otherwise from Bus::peek32(), which you have to override if your tables can be elsewhere. It also works while the
    // CPU is stopped or halted, and in a callback of the Bus; for an instruction in progress the ATC is as it is at that
    // moment.
    // Any model: one without an MMU gives the address with the bits that the bus has. 68040 and 68060:
    // function codes 2 and 6 are instruction fetches, as MOVES uses 1 and 5 instead. 68040: a descriptor in the
    // data cache is read there, but in memory again (Bus::peek32()) for the locked access that sets U, if the line has no
    // data to push.
    // Not covered: read-modify-write accesses (TAS, CAS, CAS2), which are as writes, except that a TTx of the 68030
    // matches them only with RWM = 1; a cache hit of the 68030, which needs no translation; and what the writes of U
    // and M do in a real search: one can end with a bus error, or change a descriptor that the same search reads later,
    // if tables overlap.
    bool translate(uint32_t logical, int fc, bool write, Translation& result) const;
    // The MMU and caches, and the FPU, of the MC68040 (yac68k/m68040.h, yac68k/m68040_fpu.h). They are large, the
    // first about 12,600 bytes: better not on the stack of a small system. So the program supplies them; they must
    // exist while they are set. Call it before setModel(Model::M68040), in any build and on any other model; nullptr
    // takes an object away. Returns false, and changes nothing, while the model is the 68040. A change to the 68040
    // sets them to their state after power-on. A change to another model leaves them set.
    // The same for the 68LC040 and 68EC040, which do not use fpu: set68040(&unit, nullptr). A program with only these
    // models does not need the library of the FPU.
    bool set68040(M68040Unit* unit, M68040Fpu* fpu) { return core()->set68040(unit, fpu); }
    // The MMU registers of the 68040 and 68LC040, and the access control registers of the 68EC040 (Mmu040Registers),
    // which are not part of CpuState. getMmu040Registers() gives 0 on the other models. setMmu040Registers() writes
    // all of them; it returns false, and changes nothing, on another model or for a bit that the register does not
    // have. It also flushes both ATCs, which MOVEC does not.
    void getMmu040Registers(Mmu040Registers& r) const { core()->getMmu040Registers(r); }
    YAC68K_NODISCARD bool setMmu040Registers(const Mmu040Registers& r) { return core()->setMmu040Registers(r); }
    // The state of the MMUs and caches of the 68040, 68LC040 and 68EC040 (Mmu040State, Cache040State), with the rules
    // of saveMmuState() and the functions beside it: after loadState(), in any order, and nothing that flushes after
    // them (setMmu040Registers()). The FPU has M68040Fpu::saveState() and loadState(), also for after Cpu::loadState().
    // loadCache040State() writes no dirty line that was there before. The load functions refuse another VERSION or
    // model, and contents that the CPU cannot have: a bit that does not exist, a counter above 3, an ATC entry in a set
    // that is not the one of its address, two entries or lines for one address in a set, a dirty line that is not valid
    // or of instructions, an ATC entry or a counter on the 68EC040, and a bus or FPU that is busy for too long.
    bool saveMmu040State(Mmu040State& s) const;
    YAC68K_NODISCARD bool loadMmu040State(const Mmu040State& s);
    bool saveCache040State(Cache040State& s) const;
    YAC68K_NODISCARD bool loadCache040State(const Cache040State& s);
    // The MMU and caches, and the FPU, of the MC68060 (yac68k/m68060.h, yac68k/m68060_fpu.h), as set68040(): call it
    // before setModel(Model::M68060). The 68LC060 and 68EC060 need no FPU: fpu may be nullptr for them. Returns false,
    // and changes nothing, while the model is one of the three.
    bool set68060(M68060Unit* unit, M68060Fpu* fpu) { return core()->set68060(unit, fpu); }
    // Memory for decoded instructions, which make the 68030 and 68EC030 several times as fast (README, "Speed of the
    // 68030"); what they do is the same with it, to the clock. size: at least MIN_BLOCK_MEMORY bytes, better 1 Mbyte
    // for a small program and 4 Mbytes for a large one (7 to 15 times the size of the code that runs often); any
    // address. The memory is this CPU's until this is called again, with nullptr to go on without. That call still reads
    // and writes the old memory: free it after the call, not before. In any build and on
    // any model, but only the two use it (the 68060 has its own: M68060Unit::setBlockMemory()); it stays set across
    // setModel(), loadState() and reset(). Not from a Bus callback. False if size is too small: then it has none.
    // run() can take more stack with it, at most about 64 KB in 64-bit builds and 8 KB in 32-bit ones; about 1 KB in
    // optimized builds with Clang on x86-64 and 64-bit ARM
    static constexpr size_t MIN_BLOCK_MEMORY = 256 * 1024;
    bool setBlockMemory(void* memory, size_t size) { return core()->setBlockMemory(memory, size, MIN_BLOCK_MEMORY); }
    // The MMU registers of the 68060 (Mmu060Registers) and its BUSCR and PCR (Control060Registers), which are not part
    // of CpuState. The get functions give 0 on the other models. The set functions write all of them; they return
    // false, and change nothing, on another model or for a bit that the register does not have. The identification and
    // revision of the PCR (bits 31-8) must be those that get gives. setMmu060Registers() also flushes both ATCs, which
    // MOVEC does not.
    void getMmu060Registers(Mmu060Registers& r) const { core()->getMmu060Registers(r); }
    YAC68K_NODISCARD bool setMmu060Registers(const Mmu060Registers& r) { return core()->setMmu060Registers(r); }
    void getControl060Registers(Control060Registers& r) const { core()->getControl060Registers(r); }
    YAC68K_NODISCARD bool setControl060Registers(const Control060Registers& r) {
        return core()->setControl060Registers(r);
    }
    // The state of the MMUs, BUSCR and PCR of the 68060 (Mmu060State), with the rules of saveMmuState(): after
    // loadState(), and no setMmu060Registers() after it. The FPU has M68060Fpu::saveState() and loadState(), also for
    // after Cpu::loadState(). loadMmu060State() refuses another VERSION, model or revision, and contents that the CPU
    // cannot have: a bit that does not exist, a counter above 3, an ATC entry in a set that is not one of its address,
    // two entries for one address in a set, and a fetchFault that does not fit CpuState::failedFetch.
    bool saveMmu060State(Mmu060State& s) const;
    YAC68K_NODISCARD bool loadMmu060State(const Mmu060State& s);
    // The caches of the 68060, 68LC060 and 68EC060 (Cache060State): the rules of saveCache040State()
    bool saveCache060State(Cache060State& s) const;
    YAC68K_NODISCARD bool loadCache060State(const Cache060State& s);
    // Whether the data cache of the 68040 or 68060 holds data that is not in memory yet; false on the other models. Ask
    // before saveState() without saveCache040State() or saveCache060State(), or before your program reads the emulated
    // memory directly. It looks at all lines, and costs nothing while the CPU runs
    bool hasDirtyCacheLines() const { return core()->dirtyLines040(); }
    // For a device, or your program, that uses the emulated memory directly while the 68040 or 68060 has its data cache
    // on: call cacheSnoopRead() before it reads length bytes from the physical address, cacheSnoopWrite() before it
    // writes them. The first writes data that is only in the cache to memory; the second makes the lines there invalid
    // in both caches, and first writes the data of a line that the range covers only in part. Also in a Bus callback,
    // but not in one for a line that the CPU is just reading or writing. False: a write gave a bus error; no data is
    // lost, but the device must not go on, as the data is still only in the cache. Both work on caches that are off
    // too; a range that goes past $FFFFFFFF ends there. Up to three words at the PC are already fetched and run as they
    // were (README, "MC68040"). On the other models true, without effect
    YAC68K_NODISCARD bool cacheSnoopRead(uint32_t physical, uint32_t length);
    YAC68K_NODISCARD bool cacheSnoopWrite(uint32_t physical, uint32_t length);

    uint64_t cycles() const { return core()->cycles_; }
    // Add wait states (n >= 0). run() stops correctly as long as one instruction, with its exception processing and
    // all waits, takes less than 2^62 cycles.
    void addCycles(int n) {
        core()->cycles_ += n;
        core()->loopStart_ += n; // 68010 loop mode: a wait comes on top of the pass's clocks
    }
    // Replace the cycle counter (e.g. to convert to the host's time base when the CPU clock changes)
    void setCycles(uint64_t c) {
        if (core()->is040(core()->model_)) core()->moveBusy040(c);
        core()->loopStart_ += c - core()->cycles_; // 68010 loop mode: the pass keeps its clocks
        if (core()->is060(core()->model_)) core()->moveTiming060(c - core()->cycles_);
        core()->cycles_ = c;
        core()->clockSet();
    }
    bool halted() const { return core()->halted_; }
    bool stopped() const { return core()->stopped_; }
    // Stopped by STOP and the current interrupt request does not wake it (the next step() only waits 4 cycles).
    // Same condition as interrupt acceptance: a level above the mask, or a rising edge to level 7 (NMI), wakes it.
    bool waitingInStop() const { return core()->waitingInStop(); }

    // From a Bus callback: abort the access (README, "Bus errors"). addr is the access's address as the Bus got it: on
    // the 68010 RTE runs the cycle again at the address in the frame
    [[noreturn]] void busError(uint32_t addr, bool write, int fc);

    // Fast memory pages. The 24-bit space is split into 64 KB pages. For a page that points to host memory (the
    // byte at the page's first address; big-endian like the 68000), the CPU reads and writes it directly without
    // calling the Bus. nullptr pages (the default) go through the Bus.
    // Use it only for memory without side effects that never gives a bus error (RAM, ROM reads).
    // read and write are the same memory, or memories that do not overlap (ROM below, RAM for the writes).
    // TAS and MOVES (68010, 68020) never use the pages and always call the Bus.
    // These pages cover the first 16 MB; above it the 68020, 68030 and 68040 call the Bus unless setFastPage32() maps one.
    // supervisor: separate tables for supervisor (FC 5, 6) and user (FC 1, 2) accesses.
    // The tables may be changed inside a Bus callback (in the middle of an instruction).
    static constexpr int FAST_PAGES = detail::CpuCore::FAST_PAGES;
    void setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write) {
        core()->setFastPage(supervisor, page, read, write);
    }
    void clearFastPages() { core()->clearFastPages(); }

    // The extension block of the MC68020, MC68EC020, MC68030 and MC68040 (README, "MC68020"): bus classes (port width and wait
    // states per 64 KB page) and fast pages above the first 16 MB. Optional: without it the CPU asks Bus::portWidth()
    // for each bus cycle (but a fast page, a 32-bit port), adds no wait states, and has fast pages only below 16 MB.
    // The 68000 and 68010 ignore it.
    // The memory comes from the user and must stay valid while it is set: at least extensionSize(n) bytes, aligned
    // for a pointer, with n detail blocks (0 to 127) for 16 MB areas above the first. The CPU never allocates or frees
    // it. The block is configuration, not part of CpuState, and stays set across setModel().
    // A detail block, once taken by an area, stays with it until the next setExtension(): unmapping its fast pages,
    // clearFastPages() or giving the whole area one class again does not give it back.
    //   alignas(void*) static unsigned char ext[m68k::Cpu::extensionSize(1)];
    //   cpu.setExtension(ext, sizeof ext);
    static constexpr size_t extensionSize(int detailBlocks = 0) {
        return detailBlocks < 0 || detailBlocks > detail::EXT_MAX_BLOCKS
                   ? 0
                   : detail::EXT_HEADER_SIZE + (size_t)detailBlocks * sizeof(detail::ExtDetail);
    }
    // Sets the block: every class to the default (BusClass{}), every page to class 0, no fast pages above 16 MB.
    // False if memory is not aligned for a pointer or size is below extensionSize(0). setExtension(nullptr, 0) removes it.
    // memory: an array of unsigned char (as in the example above) that is not used otherwise while it is set; the Cpu
    // creates its objects in it.
    bool setExtension(void* memory, size_t size) { return core()->setExtension(memory, size); }
    // Class n (0 to 15). False without an extension block, for another n, or a port width other than 0, 8, 16, 32
    bool setBusClass(int n, const BusClass& c) { return core()->setBusClass(n, c); }
    // Pages firstPage to firstPage + count - 1 (64 KB pages, 0 to 65535) get class n. False, and nothing changes, without
    // an extension block, for a bad range or n, or if a 16 MB area above the first needs a detail block and none is left
    bool setPageClass(uint32_t firstPage, uint32_t count, int n) { return core()->setPageClass(firstPage, count, n); }
    // A fast page, page 0 to 65535: below 256 as setFastPage() (true, also without an extension block); above, it takes
    // the detail block of its 16 MB area. Unmapping (read and write nullptr) in an area without a detail block takes no
    // block. False for page 65536 and above, or above 255 without an extension block or with no detail block left.
    // Fast pages above 16 MB are used by the 68020, 68030, 68040 and 68060 only. (A Cpu is not copied; saveState() and
    // loadState() do not carry the block, which belongs to the Cpu it was given to.)
    bool setFastPage32(bool supervisor, uint32_t page, const uint8_t* read, uint8_t* write) {
        return core()->setFastPage32(supervisor, page, read, write);
    }

private:
    Cpu(Bus* bus, detail::SameSettings);
    int stepOther(); // step() of the models other than the 68000 (src/m68k.cpp)

    // The core (Core<MODEL>, src/m68k_core.h), constructed here with placement new. It is reached at a fixed offset
    // from this, without a pointer to load, which matters when step() is called per instruction.
    alignas(detail::CpuCore) unsigned char storage_[sizeof(detail::CpuCore)];
    detail::CpuCore* core() { return YAC68K_LAUNDER(reinterpret_cast<detail::CpuCore*>(storage_)); }
    const detail::CpuCore* core() const { return YAC68K_LAUNDER(reinterpret_cast<const detail::CpuCore*>(storage_)); }
};

} // namespace m68k
