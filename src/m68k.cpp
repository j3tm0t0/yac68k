// MC68000 CPU コア: レジスタ、バスアクセス、例外、実効アドレス、実行ループ
#include "yac68k/m68k.h"

#include "yac68k/m68k_internal.h"

// Compiler-specific function attributes. MSVC (cl) has no __attribute__; clang-cl defines _MSC_VER too, but
// understands the GCC form.
#if defined(_MSC_VER) && !defined(__clang__)
#define YAC68K_ALWAYS_INLINE __forceinline
#define YAC68K_NOINLINE __declspec(noinline)
#else
#define YAC68K_ALWAYS_INLINE inline __attribute__((always_inline))
#define YAC68K_NOINLINE __attribute__((noinline))
#endif

// Small functions used by every instruction are always inlined into the instruction handlers (the call overhead is
// a large part of an instruction's run time otherwise)
#define YAC68K_HOT YAC68K_ALWAYS_INLINE

namespace m68k {

uint16_t Cpu::index_[65536];
Cpu::Handler Cpu::handlers_[Cpu::MAX_HANDLERS];
int Cpu::handlerCount_ = 0;
bool Cpu::tableReady_ = false;

Cpu::Cpu(Bus* bus) : bus_(bus) {
    clearFastPages();
    if (!tableReady_) {
        buildTable();
        tableReady_ = true;
    }
    for (int i = 0; i < 8; i++) d_[i] = a_[i] = 0;
    inactiveSp_ = 0;
    pc_ = 0;
    ird_ = irc_ = 0;
    flagX_ = flagN_ = flagZ_ = flagV_ = flagC_ = 0;
    sflag_ = true;
    tflag_ = false;
    imask_ = 7;
}

// ---------------------------------------------------------------- SR

uint16_t Cpu::getSR() const {
    return (uint16_t)((tflag_ ? 0x8000 : 0) | (sflag_ ? 0x2000 : 0) | (imask_ << 8) | (flagX_ << 4) |
                      (flagN_ << 3) | (flagZ_ << 2) | (flagV_ << 1) | flagC_);
}

void Cpu::setCCR(uint8_t ccr) {
    flagX_ = (ccr >> 4) & 1;
    flagN_ = (ccr >> 3) & 1;
    flagZ_ = (ccr >> 2) & 1;
    flagV_ = (ccr >> 1) & 1;
    flagC_ = ccr & 1;
}

void Cpu::setSR(uint16_t sr) {
    tflag_ = (sr & 0x8000) != 0;
    setSupervisor((sr & 0x2000) != 0);
    imask_ = (sr >> 8) & 7;
    setCCR((uint8_t)sr);
}

void Cpu::setSupervisor(bool s) {
    if (s != sflag_) {
        uint32_t t = a_[7];
        a_[7] = inactiveSp_;
        inactiveSp_ = t;
        sflag_ = s;
    }
}

void Cpu::getRegisters(Registers& r) const {
    for (int i = 0; i < 8; i++) r.d[i] = d_[i];
    for (int i = 0; i < 7; i++) r.a[i] = a_[i];
    if (sflag_) {
        r.ssp = a_[7];
        r.usp = inactiveSp_;
    } else {
        r.usp = a_[7];
        r.ssp = inactiveSp_;
    }
    r.sr = getSR();
    // STOP で停止中は pc_ が次の命令を指し、IRD / IRC は STOP とその即値のまま。PC は STOP の番地を返し、
    // PC とプリフェッチの 2 語を合わせる (setRegisters() に戻すと STOP をもう一度実行する)
    r.pc = stopped_ ? pc_ - 4 : pc_;
    r.prefetch[0] = ird_;
    r.prefetch[1] = irc_;
}

void Cpu::setRegisters(const Registers& r) {
    for (int i = 0; i < 8; i++) d_[i] = r.d[i];
    for (int i = 0; i < 7; i++) a_[i] = r.a[i];
    tflag_ = (r.sr & 0x8000) != 0;
    sflag_ = (r.sr & 0x2000) != 0;
    imask_ = (r.sr >> 8) & 7;
    setCCR((uint8_t)r.sr);
    if (sflag_) {
        a_[7] = r.ssp;
        inactiveSp_ = r.usp;
    } else {
        a_[7] = r.usp;
        inactiveSp_ = r.ssp;
    }
    pc_ = r.pc;
    ird_ = r.prefetch[0];
    irc_ = r.prefetch[1];
    halted_ = stopped_ = false;
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
}

// ---------------------------------------------------------------- バスアクセス

// 表 (setFastPage) にあるページは Bus を呼ばずにホストのメモリを直接読み書きする。
// fc の bit2 がスーパーバイザ (5, 6) かユーザ (1, 2) かを表す
YAC68K_HOT uint16_t Cpu::readWordRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        return (uint16_t)((p[0] << 8) | p[1]);
    }
    return bus_->read16(addr, fc);
}

YAC68K_HOT void Cpu::writeWordRaw(uint32_t addr, uint16_t v, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p += addr & 0xffff;
        p[0] = (uint8_t)(v >> 8);
        p[1] = (uint8_t)v;
        return;
    }
    bus_->write16(addr, v, fc);
}

YAC68K_HOT uint8_t Cpu::readByteRaw(uint32_t addr, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (const uint8_t* p = fastRead_[(fc >> 2) & 1][addr >> 16]) return p[addr & 0xffff];
    return bus_->read8(addr, fc);
}

YAC68K_HOT void Cpu::writeByteRaw(uint32_t addr, uint8_t v, int fc) {
    cycles_ += 4;
    addr &= 0xffffff;
    if (uint8_t* p = fastWrite_[(fc >> 2) & 1][addr >> 16]) {
        p[addr & 0xffff] = v;
        return;
    }
    bus_->write8(addr, v, fc);
}

void Cpu::setFastPage(bool supervisor, int page, const uint8_t* read, uint8_t* write) {
    page &= FAST_PAGES - 1;
    fastRead_[supervisor ? 1 : 0][page] = read;
    fastWrite_[supervisor ? 1 : 0][page] = write;
}

void Cpu::clearFastPages() {
    for (int s = 0; s < 2; s++) {
        for (int i = 0; i < FAST_PAGES; i++) {
            fastRead_[s][i] = nullptr;
            fastWrite_[s][i] = nullptr;
        }
    }
}

// prog=true は PC 相対のオペランド読み出し (プログラム空間の FC を出す)
template <int S> YAC68K_HOT uint32_t Cpu::read(uint32_t addr, bool prog) {
    int fc = prog ? fcProg() : fcData();
    if (S == 1) return readByteRaw(addr, fc);
    if (addr & 1) addressError(addr, false, prog);
    if (S == 2) return readWordRaw(addr, fc);
    uint32_t hi = readWordRaw(addr, fc);
    return (hi << 16) | readWordRaw(addr + 2, fc);
}

template <int S> YAC68K_HOT void Cpu::write(uint32_t addr, uint32_t v) {
    if (S == 1) {
        writeByteRaw(addr, (uint8_t)v, fcData());
        return;
    }
    if (addr & 1) addressError(addr, true, false);
    if (S == 2) {
        writeWordRaw(addr, (uint16_t)v, fcData());
        return;
    }
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
}

template <int S> void Cpu::writeLongLowFirst(uint32_t addr, uint32_t v) {
    if (addr & 1) addressError(addr + 2, true, false); // 先に書く下位語のアドレスで報告する
    writeWordRaw(addr + 2, (uint16_t)v, fcData());
    writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
}

// Write a modified value back to the address it was read from, a long word low word first.
// That read has already checked that the address is even
template <int S> YAC68K_HOT void Cpu::writeBack(uint32_t addr, uint32_t v) {
    if (S == 4) {
        writeWordRaw(addr + 2, (uint16_t)v, fcData());
        writeWordRaw(addr, (uint16_t)(v >> 16), fcData());
    } else {
        write<S>(addr, v);
    }
}

YAC68K_HOT uint16_t Cpu::fetch(uint32_t addr) {
    if (addr & 1) addressError(addr, false, true);
    return readWordRaw(addr, fcProg());
}

// IRC にある拡張語を取り出し、次の語を IRC に読み込む
YAC68K_HOT uint16_t Cpu::readExt() {
    uint16_t v = irc_;
    pc_ += 2;
    irc_ = fetch(pc_ + 2);
    return v;
}

uint32_t Cpu::readExtLong() {
    uint32_t hi = readExt();
    return (hi << 16) | readExt();
}

// 命令の最後のプリフェッチ: 次の命令を IRD に、その次の語を IRC に置く
YAC68K_HOT void Cpu::prefetch() {
    pc_ += 2;
    ird_ = irc_;
    irc_ = fetch(pc_ + 2);
}

// SR を変えた命令などで、次の命令から読み直す
void Cpu::refetch() {
    pc_ += 2;
    ird_ = fetch(pc_);
    irc_ = fetch(pc_ + 2);
}

// 分岐先が奇数ならアドレスエラー。積む PC は faultPc_ (命令ごとに決める。既定は分岐前の pc_ + 2)、I/N ビットは 0。
// 分岐先の読み出しでのバスエラーも、pc_ を変えたあとだが同じ PC を積む
void Cpu::jump(uint32_t addr, int gap) {
    if (!faultPcSet_) setFaultPc(pc_ + 2);
    if (addr & 1) addressError(addr, false, true);
    pc_ = addr;
    ird_ = fetch(addr);
    idle(gap);
    irc_ = fetch(addr + 2);
}

// 例外処理でベクタの番地へ分岐する。奇数ならアドレスエラーで、積む PC は分岐先 - 4、I/N ビットは 1 (命令外)
// 偶数で、処理ルーチンの先頭の読み出しがバスエラーなら、積む PC は分岐先 (例外処理中に置いた PC を使わない)
void Cpu::jumpVector(uint32_t addr) {
    if (addr & 1) {
        setFaultPc(addr - 4);
        faultNotInstr_ = true;
        addressError(addr, false, true);
    }
    setFaultPc(addr);
    jump(addr, 2);
}

// High word (lower address) first, unlike the frame of an exception
void Cpu::push32(uint32_t v) {
    a_[7] -= 4;
    write<4>(a_[7], v);
}

uint32_t Cpu::readPredecLong(int reg) {
    if (a_[reg] & 1) addressError(a_[reg] - 2, false, false); // An は元のまま
    a_[reg] -= 2;
    uint32_t lo = read<2>(a_[reg]);
    a_[reg] -= 2;
    uint32_t hi = read<2>(a_[reg]);
    return (hi << 16) | lo;
}

uint32_t Cpu::pop32() {
    uint32_t v = read<4>(a_[7]);
    a_[7] += 4;
    return v;
}

// ---------------------------------------------------------------- 例外

// グループ 1/2 の例外 (トラップ、不当命令、割り込み以外)
void Cpu::exception(int vector, uint32_t pushPc, int idleBefore) {
    stopped_ = false; // STOP 中のトレースなど、例外処理に入ったら停止状態から抜ける
    setFaultPc(pc_);   // スタックへの書き込みでのアドレスエラー・バスエラーで積む PC (命令が残した値を使わない)
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    idle(idleBefore);
    a_[7] -= 6;
    write<2>(a_[7] + 4, pushPc & 0xffff);
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pushPc >> 16);
    uint32_t v = read<4>(vector * 4);
    jumpVector(v);
}

void Cpu::privilegeViolation() {
    noTrace_ = true;
    exception(8, pc_, 4);
}
void Cpu::illegal(uint16_t) { exception(4, pc_, 4); }

void Cpu::interrupt(int level) {
    setFaultPc(pc_);
    uint16_t old = getSR();
    setSupervisor(true);
    tflag_ = false;
    imask_ = level;
    idle(6);
    a_[7] -= 6;
    write<2>(a_[7] + 4, pc_ & 0xffff);
    cycles_ += 4; // IACK サイクル
    int vec;
    if (YAC68K_SETJMP(iackAbort_)) {
        vec = 24; // IACK 中のバスエラー: スプリアス割り込み
    } else {
        inIack_ = true;
        vec = bus_->interruptAck(level);
    }
    inIack_ = false;
    idle(4); // マニュアルの 44 サイクル (IACK を 4 サイクルとして) に合わせる
    if (vec == -1) {
        vec = 24 + level;
        idle(4); // VPA 同期 (概算)
    } else if (vec < 0) {
        vec = 24;
    }
    write<2>(a_[7], old);
    write<2>(a_[7] + 2, pc_ >> 16);
    uint32_t v = read<4>(vec * 4);
    jumpVector(v);
}

// グループ 0 (バスエラー、アドレスエラー)。命令を打ち切って longjmp する
void Cpu::group0(int vector, uint32_t addr, bool write, int fc) {
    if (inGroup0_) {
        // 例外処理中の再発生はダブルフォルト: CPU は停止する
        halted_ = true;
        faultPcSet_ = false;
        faultNotInstr_ = false;
        YAC68K_LONGJMP(abort_, 1);
    }
    inGroup0_ = true;
    uint16_t old = getSR();
    uint16_t status = (uint16_t)((curOp_ & 0xffe0) | (write ? 0 : 0x10) | (faultNotInstr_ ? 0x08 : 0) | fc);
    // 積む PC は既定で pc_ + 2 (命令の先頭 + 2 + 読んだ拡張語)。実効アドレスの計算などで変わるところは faultPc_ に置く
    uint32_t pushPc = faultPcSet_ ? faultPc_ : pc_ + 2;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    setSupervisor(true);
    tflag_ = false;
    idle(8);
    a_[7] -= 14;
    this->write<2>(a_[7] + 12, pushPc & 0xffff);
    this->write<2>(a_[7] + 8, old);
    this->write<2>(a_[7] + 10, pushPc >> 16);
    this->write<2>(a_[7] + 6, curOp_);
    this->write<2>(a_[7] + 4, addr & 0xffff);
    this->write<2>(a_[7] + 0, status);
    this->write<2>(a_[7] + 2, addr >> 16);
    uint32_t v = read<4>(vector * 4);
    jumpVector(v);
    inGroup0_ = false;
    YAC68K_LONGJMP(abort_, 1);
}

void Cpu::addressError(uint32_t addr, bool write, bool prog) {
    cycles_ += 4; // 奇数アドレスのバスサイクルも AS を出さずに 4 サイクルかかる
    group0(3, addr, write, prog ? fcProg() : fcData());
}

void Cpu::busError(uint32_t addr, bool write, int fc) {
    if (inIack_) YAC68K_LONGJMP(iackAbort_, 1);
    group0(2, addr, write, fc);
}

// ---------------------------------------------------------------- 実行

void Cpu::reset() {
    halted_ = stopped_ = false;
    inGroup0_ = false;
    faultPcSet_ = false;
    faultNotInstr_ = false;
    tflag_ = false;
    setSupervisor(true);
    imask_ = 7;
    if (YAC68K_SETJMP(abort_)) {
        inGroup0_ = false;
        halted_ = true;
        return;
    }
    // リセット中のバスエラー・アドレスエラーはスタックを積まずに停止する (ダブルフォルトと同じ扱い)
    inGroup0_ = true;
    idle(16);
    uint32_t hi = readWordRaw(0, FC_SUPER_PROG);
    uint32_t sp = (hi << 16) | readWordRaw(2, FC_SUPER_PROG);
    hi = readWordRaw(4, FC_SUPER_PROG);
    uint32_t pc = (hi << 16) | readWordRaw(6, FC_SUPER_PROG);
    a_[7] = sp;
    jump(pc, 0);
    inGroup0_ = false;
    faultPcSet_ = false; // jump() が置いた値を残さない (状態保存の値をリセット前の PC によらないようにする)
}

// 1 命令 (または例外処理 1 回) を実行する。setjmp は呼び出し側で済ませておく
inline void Cpu::execOne() {
    if (halted_) {
        cycles_ += 4;
        return;
    }
    // 割り込み: レベル 7 はエッジで受け付ける (NMI)
    if (ipl_ != lastIpl_) {
        if (ipl_ == 7) nmiPending_ = true;
        lastIpl_ = ipl_;
    }
    if (ipl_ > imask_ || nmiPending_) {
        if (ipl_ == 7) nmiPending_ = false;
        if (ipl_ > imask_ || ipl_ == 7) {
            stopped_ = false;
            interrupt(ipl_);
            return;
        }
    }
    if (stopped_) {
        idle(4);
        return;
    }
    bool trace = tflag_;
    uint16_t op = ird_;
    curOp_ = op;
    noTrace_ = false;
    faultPcSet_ = false;
    handlers_[index_[op]](this, op);
    if (trace && !noTrace_) exception(9, pc_, 4); // トレース例外は 34 サイクル
}

int Cpu::step() {
    uint64_t start = cycles_;
    if (YAC68K_SETJMP(abort_)) {
        inGroup0_ = false;
        return (int)(cycles_ - start);
    }
    execOne();
    return (int)(cycles_ - start);
}

int64_t Cpu::run(int64_t cycles) {
    if (cycles <= 0) return 0;
    const uint64_t start = cycles_;
    const uint64_t n = (uint64_t)cycles;
    // 命令がグループ 0 例外で打ち切られたら、ここに戻ってきて続きを実行する
    if (YAC68K_SETJMP(abort_)) inGroup0_ = false;
    // 最後の命令で越える分 (addCycles() の分を含めて RUN_SLACK より小さい) を足してもカウンタが一周しないなら、
    // 終わりの値と比べる速いループ。一周しうるときは経過したサイクル数で比べる
    if (start <= ~(uint64_t)0 - RUN_SLACK - n)
        runUntil(start + n);
    else
        runElapsed(start, n);
    return (int64_t)(cycles_ - start);
}

// run() の命令のループ。setjmp と同じ関数に置くと、this などをレジスタに置けず毎回メモリから読み直すので分ける
YAC68K_NOINLINE void Cpu::runUntil(uint64_t end) {
    while (cycles_ < end) execOne();
}

// カウンタが一周しうるときのループ。経過したサイクル数で比べる
YAC68K_NOINLINE void Cpu::runElapsed(uint64_t start, uint64_t n) {
    while (cycles_ - start < n) execOne();
}

// ---------------------------------------------------------------- 実効アドレス

uint32_t Cpu::indexValue(uint16_t ext) {
    int r = (ext >> 12) & 7;
    uint32_t x = (ext & 0x8000) ? a_[r] : d_[r];
    if (!(ext & 0x0800)) x = (uint32_t)(int32_t)(int16_t)x;
    return x + (uint32_t)(int32_t)(int8_t)(ext & 0xff);
}

// pdIdle: idle cycles of -(An). idxIdle: idle cycles after the extension word of the indexed modes (LEA / PEA only)
// モードとレジスタは、デコードの表が命令ごとに許したものだけが来る。モード 0、1 と即値は呼び出し側で処理する
template <int S> uint32_t Cpu::ea(int mode, int reg, int pdIdle, int idxIdle) {
    switch (mode) {
    case 2:
        return a_[reg];
    case 3: {
        uint32_t a = a_[reg];
        // ロングの (An)+ は読み終えてから進める。奇数ならこのあとの読み出しでアドレスエラーになり、An は元のまま
        if (S == 4 && (a & 1)) return a;
        a_[reg] += (S == 1 && reg == 7) ? 2 : S;
        return a;
    }
    case 4:
        idle(pdIdle);
        a_[reg] -= (S == 1 && reg == 7) ? 2 : S;
        if (S != 4) setFaultPc(pc_ + 4); // バイト・ワードの -(An) は減らす間に PC も進む (バイトはバスエラーのときだけ)
        return a_[reg];
    case 5: {
        uint32_t base = a_[reg];
        uint32_t a = base + (uint32_t)(int32_t)(int16_t)readExt();
        setFaultPc(pc_); // 変位のあるモードでは PC がまだ進んでいない
        return a;
    }
    case 6: {
        idle(2);
        uint32_t base = a_[reg];
        uint32_t a = base + indexValue(readExt());
        setFaultPc(pc_);
        idle(idxIdle);
        return a;
    }
    default: // 7
        switch (reg) {
        case 0:
            return (uint32_t)(int32_t)(int16_t)readExt();
        case 1:
            return readExtLong();
        case 2: {
            uint32_t base = pc_ + 2;
            uint32_t a = base + (uint32_t)(int32_t)(int16_t)readExt();
            setFaultPc(pc_);
            return a;
        }
        default: { // 3
            idle(2);
            uint32_t base = pc_ + 2;
            uint32_t a = base + indexValue(readExt());
            setFaultPc(pc_);
            idle(idxIdle);
            return a;
        }
        }
    }
}

// JMP/JSR: 拡張語は IRC から読み、詰め直しの読み込みをしない
uint32_t Cpu::eaControlJump(int mode, int reg) {
    switch (mode) {
    case 2:
        return a_[reg];
    case 5:
        idle(2);
        return a_[reg] + (uint32_t)(int32_t)(int16_t)irc_;
    case 6:
        idle(6);
        return a_[reg] + indexValue(irc_);
    default: // 7
        switch (reg) {
        case 0:
            idle(2);
            return (uint32_t)(int32_t)(int16_t)irc_;
        case 1: {
            uint32_t hi = irc_;
            return (hi << 16) | fetch(pc_ + 4);
        }
        case 2:
            idle(2);
            return pc_ + 2 + (uint32_t)(int32_t)(int16_t)irc_;
        default: // 3
            idle(6);
            return pc_ + 2 + indexValue(irc_);
        }
    }
}

template <int S> uint32_t Cpu::readImm() {
    if (S == 1) return readExt() & 0xff;
    if (S == 2) return readExt();
    return readExtLong();
}

template <int S> uint32_t Cpu::readOperand(int mode, int reg, uint32_t& addr) {
    if (mode == 0) return d_[reg] & Mask<S>::v;
    if (mode == 1) return a_[reg] & Mask<S>::v;
    if (mode == 7 && reg == 4) return readImm<S>();
    addr = ea<S>(mode, reg);
    return read<S>(addr, mode == 7 && (reg == 2 || reg == 3));
}

template <int S> void Cpu::writeOperand(int mode, int reg, uint32_t addr, uint32_t v) {
    if (mode == 0)
        setD<S>(reg, v);
    else if (mode == 1)
        a_[reg] = v;
    else
        write<S>(addr, v);
}

template <int S> void Cpu::setD(int r, uint32_t v) {
    d_[r] = (d_[r] & ~Mask<S>::v) | (v & Mask<S>::v);
}

// 条件 cc が成り立つか。cc ごとに、NZVC の 16 通りのどれで成り立つかを 16 ビットの表にしてある
bool Cpu::cond(int cc) const {
    static const uint16_t kTable[16] = {
        0xffff, 0x0000, // T, F
        0x0505, 0xfafa, // HI (!C && !Z), LS (C || Z)
        0x5555, 0xaaaa, // CC, CS
        0x0f0f, 0xf0f0, // NE, EQ
        0x3333, 0xcccc, // VC, VS
        0x00ff, 0xff00, // PL, MI
        0xcc33, 0x33cc, // GE (N == V), LT
        0x0c03, 0xf3fc, // GT (!Z && N == V), LE
    };
    uint32_t nzvc = (flagN_ << 3) | (flagZ_ << 2) | (flagV_ << 1) | flagC_;
    return (kTable[cc & 15] >> nzvc) & 1;
}

template <int S> void Cpu::setNZ(uint32_t v) {
    flagN_ = (v & Msb<S>::v) ? 1 : 0;
    flagZ_ = (v & Mask<S>::v) ? 0 : 1;
}

// ---------------------------------------------------------------- 演算

template <int S> uint32_t Cpu::add(uint32_t s, uint32_t d, uint32_t x, bool addx) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint64_t wide = (uint64_t)s + d + x;
    uint32_t r = (uint32_t)wide & m;
    flagC_ = flagX_ = (uint32_t)((wide >> (S * 8)) & 1);
    flagV_ = ((s ^ r) & (d ^ r) & Msb<S>::v) ? 1 : 0;
    flagN_ = (r & Msb<S>::v) ? 1 : 0;
    if (addx) {
        if (r) flagZ_ = 0;
    } else {
        flagZ_ = r ? 0 : 1;
    }
    return r;
}

template <int S> uint32_t Cpu::sub(uint32_t s, uint32_t d, uint32_t x, bool subx) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint32_t r = (d - s - x) & m;
    flagC_ = flagX_ = ((uint64_t)s + x > d) ? 1 : 0;
    flagV_ = ((s ^ d) & (r ^ d) & Msb<S>::v) ? 1 : 0;
    flagN_ = (r & Msb<S>::v) ? 1 : 0;
    if (subx) {
        if (r) flagZ_ = 0;
    } else {
        flagZ_ = r ? 0 : 1;
    }
    return r;
}

template <int S> void Cpu::cmp(uint32_t s, uint32_t d) {
    const uint32_t m = Mask<S>::v;
    s &= m;
    d &= m;
    uint32_t r = (d - s) & m;
    flagC_ = (s > d) ? 1 : 0;
    flagV_ = ((s ^ d) & (r ^ d) & Msb<S>::v) ? 1 : 0;
    setNZ<S>(r);
}

template <int S> uint32_t Cpu::logic(uint32_t v) {
    setNZ<S>(v);
    flagV_ = flagC_ = 0;
    return v & Mask<S>::v;
}

// ABCD / SBCD / NBCD の本体。s がソース、d がデスティネーション。
// 規則は PRM の各命令の頁 (X=C、Z は結果が 0 でなければ消す、N と V は未定義) と、
// 68000 のレジスタ直接の試験データから決めた。SingleStepTests/m68000 のレジスタ直接の件と合う。
// 未定義の N は結果のビット 7、V は 10 進の補正で結果のビット 7 が変わった向きで決まる。
uint8_t Cpu::abcd(uint8_t s, uint8_t d) {
    unsigned x = flagX_;
    unsigned sum = s + d + x;                    // 2 進の和
    unsigned fixed = sum;
    if ((s & 15u) + (d & 15u) + x > 9) fixed += 6; // 下の桁が 10 進で繰り上がる
    // 上の桁が 10 進で繰り上がる。8 ビットの入力では「下の桁を補正したあとが 0x9f を超える」と同じ条件
    bool carry = sum > 0x99;
    if (carry) fixed += 0x60;
    uint8_t r = (uint8_t)fixed;
    flagX_ = flagC_ = carry ? 1 : 0;
    flagN_ = r >> 7;
    flagV_ = (r & ~sum & 0x80) ? 1 : 0; // 補正でビット 7 が 0 から 1 になった
    if (r) flagZ_ = 0;
    return r;
}

uint8_t Cpu::sbcd(uint8_t s, uint8_t d) {
    int x = (int)flagX_;
    int diff = d - s - x; // 2 進の差
    int fixed = diff;
    if ((d & 15) - (s & 15) - x < 0) fixed -= 6; // 下の桁が 10 進で借りる
    bool borrow = fixed < 0;                     // C は下の桁を補正したあとの符号で決まる
    if (diff < 0) fixed -= 0x60;                 // 上の桁の補正は 2 進の差が負のときだけ
    uint8_t r = (uint8_t)fixed;
    flagX_ = flagC_ = borrow ? 1 : 0;
    flagN_ = r >> 7;
    flagV_ = (diff & ~r & 0x80) ? 1 : 0; // 補正でビット 7 が 1 から 0 になった
    if (r) flagZ_ = 0;
    return r;
}

} // namespace m68k

#include "m68k_ops.inc"
#include "m68k_decode.inc"
