// ほかのテストが通らない API と実行の状態のテスト: setFastPage()、waitingInStop()、停止 (ダブルフォルト) 後の step()、
// バスエラーをまたぐ run()、スプリアス割り込み (interruptAck() = -2)、Bus の既定の interruptAck() と resetDevices()、
// loadState() の範囲の検査。
// 期待値は README と include/yac68k/m68k.h の API の説明、MC68000 User's Manual の 6 章 (例外処理) による。
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

#define CHECK_EQ(a, b)                                                                                 \
    do {                                                                                               \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);              \
        if (va_ != vb_) {                                                                              \
            printf("  %s:%d: %s == %s: got %llx, want %llx\n", __FILE__, __LINE__, #a, #b, va_, vb_); \
            failures++;                                                                                \
        }                                                                                              \
    } while (0)

// 24 ビットのアドレスを 64 KB で折り返すメモリ。アクセスの回数を数える。interruptAck() は既定のまま
class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    int reads = 0, writes = 0;
    uint8_t read8(uint32_t a, int) override {
        reads++;
        return m[a & 0xffff];
    }
    uint16_t read16(uint32_t a, int) override {
        reads++;
        return r16(a);
    }
    void write8(uint32_t a, uint8_t v, int) override {
        writes++;
        m[a & 0xffff] = v;
    }
    void write16(uint32_t a, uint16_t v, int) override {
        writes++;
        w16(a, v);
    }
    uint16_t r16(uint32_t a) const { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    uint32_t r32(uint32_t a) const { return ((uint32_t)r16(a) << 16) | r16(a + 2); }
    void w16(uint32_t a, uint16_t v) {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        w16(a, (uint16_t)(v >> 16));
        w16(a + 2, (uint16_t)v);
    }
    // ベクタ v を 0x4000 + v * 0x10 に向け、全体を NOP で埋める
    void init() {
        for (uint32_t a = 0; a < sizeof m; a += 2) w16(a, 0x4e71);
        w32(0, 0x8000);
        w32(4, 0x1000);
        for (uint32_t v = 2; v < 256; v++) w32(v * 4, 0x4000 + v * 0x10);
        reads = writes = 0;
    }
};

// interruptAck() がスプリアス割り込みを返す
class SpuriousMem : public Mem {
public:
    int level = 0;
    int interruptAck(int l) override {
        level = l;
        return -2;
    }
};

// 0x3000 のワードの読み書きでバスエラーになる
class BusErrorMem : public Mem {
public:
    m68k::Cpu* cpu = nullptr;
    uint16_t read16(uint32_t a, int fc) override {
        if (a == 0x3000) cpu->busError(a, false, fc);
        return Mem::read16(a, fc);
    }
    void write16(uint32_t a, uint16_t v, int fc) override {
        if (a == 0x3000) cpu->busError(a, true, fc);
        Mem::write16(a, v, fc);
    }
};

m68k::Registers regs(const m68k::Cpu& cpu) {
    m68k::Registers r;
    cpu.getRegisters(r);
    return r;
}

// 0x1000 から SR = sr で始める。A0 = 0x012340、A1 = 0x022340、D0 = 0x11223344
void start(m68k::Cpu& cpu, const Mem& mem, uint16_t sr) {
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    r.d[0] = 0x11223344;
    r.a[0] = 0x012340;
    r.a[1] = 0x022340;
    r.usp = 0x7000;
    r.ssp = 0x8000;
    r.sr = sr;
    r.pc = 0x1000;
    r.prefetch[0] = mem.r16(0x1000);
    r.prefetch[1] = mem.r16(0x1002);
    cpu.setRegisters(r);
}

uint8_t page[0x10000];

// ページ 1 だけを直接アクセスにする。読み書きの値とサイクル数は Bus を通すときと同じで、Bus は呼ばれない
void testFastPages() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    struct {
        uint16_t op;
        int cycles, reads, writes; // reads と writes はプリフェッチのほかに Bus を通るはずのもの (ページ 2)
    } const kCases[] = {
        {0x1010, 8, 1, 0},  // MOVE.B (A0),D0
        {0x3010, 8, 1, 0},  // MOVE.W (A0),D0
        {0x2010, 12, 2, 0}, // MOVE.L (A0),D0
        {0x1080, 8, 0, 1},  // MOVE.B D0,(A0)
        {0x3080, 8, 0, 1},  // MOVE.W D0,(A0)
        {0x2080, 12, 0, 2}, // MOVE.L D0,(A0)
    };
    for (int super = 0; super < 2; super++) {
        const uint16_t sr = super ? 0x2700 : 0x0700;
        for (const auto& c : kCases) {
            for (int mapped = 0; mapped < 2; mapped++) {
                mem.init();
                mem.w16(0x1000, c.op);
                mem.w32(0x2340, 0x99aabbcc); // Bus の側の値
                memset(page, 0, sizeof page);
                page[0x2340] = 0x55;
                page[0x2341] = 0x66;
                page[0x2342] = 0x77;
                page[0x2343] = 0x88;
                cpu.clearFastPages();
                // 番号は下位 8 ビットを使う。反対側 (ユーザ / スーパーバイザ) の表は使われない
                cpu.setFastPage(super != 0, mapped ? 0x101 : 0x103, page, page);
                cpu.setFastPage(super == 0, 1, page + 1, page + 1);
                start(cpu, mem, sr);
                mem.reads = mem.writes = 0;
                CHECK_EQ(cpu.step(), c.cycles);
                CHECK_EQ(mem.reads, 1 + (mapped ? 0 : c.reads)); // 1 はプリフェッチ
                CHECK_EQ(mem.writes, mapped ? 0 : c.writes);
                const uint32_t hostBefore = mapped ? 0x55667788u : 0x99aabbccu;
                const uint32_t after = mapped ? ((uint32_t)page[0x2340] << 24) | ((uint32_t)page[0x2341] << 16) |
                                                    ((uint32_t)page[0x2342] << 8) | page[0x2343]
                                              : mem.r32(0x2340);
                const uint32_t d0 = regs(cpu).d[0];
                switch (c.op) {
                case 0x1010: CHECK_EQ(d0, 0x11223300u | (hostBefore >> 24)); break;
                case 0x3010: CHECK_EQ(d0, 0x11220000u | (hostBefore >> 16)); break;
                case 0x2010: CHECK_EQ(d0, hostBefore); break;
                case 0x1080: CHECK_EQ(after, 0x44000000u | (hostBefore & 0xffffff)); break;
                case 0x3080: CHECK_EQ(after, 0x33440000u | (hostBefore & 0xffff)); break;
                case 0x2080: CHECK_EQ(after, 0x11223344); break;
                }
                if (c.writes == 0) CHECK_EQ(after, hostBefore);
            }
        }
    }
    // 読み出しだけのページ (ROM): 書き込みは Bus に行く
    mem.init();
    mem.w16(0x1000, 0x3080); // MOVE.W D0,(A0)
    cpu.clearFastPages();
    cpu.setFastPage(true, 1, page, nullptr);
    memset(page, 0, sizeof page);
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(mem.writes, 1);
    CHECK_EQ(mem.r16(0x2340), 0x3344);
    CHECK_EQ(page[0x2340], 0);
    // TAS は表を使わない
    mem.init();
    mem.w16(0x1000, 0x4ad0); // TAS (A0)
    mem.w16(0x2340, 0x0100);
    cpu.setFastPage(true, 1, page, page);
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(mem.m[0x2340], 0x81);
    CHECK_EQ(page[0x2340], 0);
}

// STOP で停止していて、いまの割り込みレベルでは再開しないときだけ true。再開する条件は割り込みの受け付けと同じ
void testWaitingInStop() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w16(0x1000, 0x4e72); // STOP #$2300
    mem.w16(0x1002, 0x2300);
    start(cpu, mem, 0x2700);
    CHECK_EQ(cpu.waitingInStop(), false); // まだ実行していない
    cpu.step();
    for (int level = 0; level < 8; level++) {
        cpu.setIPL(level);
        CHECK_EQ(cpu.waitingInStop(), level <= 3);
    }
    cpu.setIPL(3);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.waitingInStop(), true); // 3 はマスク以下なので待ち続ける
    cpu.setIPL(4);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.step();
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(cpu.waitingInStop(), false);

    // マスクが 7 のとき: レベル 7 は立ち上がりだけで再開する
    mem.init();
    mem.w16(0x1000, 0x4e72); // STOP #$2700
    mem.w16(0x1002, 0x2700);
    cpu.setIPL(0);
    start(cpu, mem, 0x2700);
    cpu.step();
    cpu.setIPL(6);
    CHECK_EQ(cpu.waitingInStop(), true);
    cpu.setIPL(7);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.step(); // NMI
    CHECK_EQ(cpu.stopped(), false);
    CHECK_EQ(regs(cpu).pc, 0x4000 + 31 * 0x10);
    // レベル 7 のまま、もう一度 STOP すると、立ち上がりがないので待つ
    start(cpu, mem, 0x2700);
    cpu.step();
    CHECK_EQ(cpu.stopped(), true);
    CHECK_EQ(cpu.waitingInStop(), true);
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.stopped(), true);
}

// UM 6 章: ダブルフォルトで停止した CPU を動かせるのは RESET だけ。step() は時間だけを進める
void testHalted() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w32(4, 0x1001); // リセットの PC が奇数: リセット中のアドレスエラー
    cpu.reset();
    CHECK_EQ(cpu.halted(), true);
    cpu.setIPL(7); // NMI でも動かない
    mem.reads = mem.writes = 0;
    const uint64_t before = cpu.cycles();
    CHECK_EQ(cpu.step(), 4);
    CHECK_EQ(cpu.run(100), 100);
    CHECK_EQ(cpu.cycles() - before, 104);
    CHECK_EQ(mem.reads + mem.writes, 0);
    CHECK_EQ(cpu.halted(), true);
    CHECK_EQ(cpu.waitingInStop(), false);
    cpu.setIPL(0);
    mem.w32(4, 0x1000);
    cpu.reset();
    CHECK_EQ(cpu.halted(), false);
    CHECK_EQ(regs(cpu).pc, 0x1000);
}

// 割り込みのフレーム、SR、ベクタ
void checkInterrupt(m68k::Cpu& cpu, const Mem& mem, int level, uint32_t vector) {
    const m68k::Registers r = regs(cpu);
    CHECK_EQ(r.pc, 0x4000 + vector * 0x10);
    CHECK_EQ(r.sr, 0x2015 | (level << 8)); // CCR は変わらない
    CHECK_EQ(r.ssp, 0x8000 - 6);
    CHECK_EQ(mem.r16(r.ssp), 0x0015); // 割り込み前の SR
    CHECK_EQ(mem.r32(r.ssp + 2), 0x1000);
}

void testInterruptAck() {
    static Mem mem; // 既定の interruptAck(): オートベクタ (24 + レベル)
    static m68k::Cpu cpu(&mem);
    static SpuriousMem spurious; // スプリアス割り込みは、レベルに関係なくベクタ 24
    static m68k::Cpu cpu2(&spurious);
    for (int level = 1; level < 8; level++) {
        mem.init();
        start(cpu, mem, 0x0015);
        cpu.setIPL(level);
        CHECK_EQ(cpu.step(), 48); // README: オートベクタは VPA の同期で 4 サイクル多い
        checkInterrupt(cpu, mem, level, 24u + (uint32_t)level);
        cpu.setIPL(0);
        cpu.step();

        spurious.init();
        start(cpu2, spurious, 0x0015);
        cpu2.setIPL(level);
        CHECK_EQ(cpu2.step(), 44); // UM の表 8-14 (IACK は 4 サイクル)
        CHECK_EQ(spurious.level, level);
        checkInterrupt(cpu2, spurious, level, 24);
        cpu2.setIPL(0);
        cpu2.step();
    }
}

// run() はバスエラーで打ち切られた命令のあとも、例外ハンドラから続けて、指定のサイクル数まで実行する。
// 結果は step() を繰り返したときと同じ
void testRunThroughBusError() {
    static BusErrorMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    m68k::Registers result[2];
    int64_t cycles[2] = {0, 0};
    for (int stepping = 0; stepping < 2; stepping++) {
        mem.init();
        mem.w16(0x1000, 0x3038); // MOVE.W $3000.W,D0
        mem.w16(0x1002, 0x3000);
        mem.w16(0x4020, 0x7207); // バスエラーのハンドラ (ベクタ 2): MOVEQ #7,D1
        start(cpu, mem, 0x2700);
        if (stepping) {
            cycles[1] = 0;
            while (cycles[1] < 100) cycles[1] += cpu.step();
        } else {
            cycles[0] = cpu.run(100);
        }
        result[stepping] = regs(cpu);
        CHECK_EQ(result[stepping].d[0], 0x11223344); // MOVE は実行されていない
        CHECK_EQ(result[stepping].d[1], 7);
        CHECK_EQ(result[stepping].ssp, 0x8000 - 14); // 7 ワードのフレーム
        CHECK_EQ(cpu.halted(), false);
    }
    CHECK_EQ(cycles[0], cycles[1]);
    CHECK_EQ(cycles[0] >= 100, true);
    CHECK_EQ(result[0].pc, result[1].pc);
}

// UM 6 章のグループ 0 のフレーム: 状態の語 (ビット 4 = 読み出し、ビット 3 = 命令の外、ビット 2-0 = FC)、
// アクセスしたアドレス、命令、SR、PC の順。状態の語の残りのビットと PC の値、
// 打ち切られた命令が CCR をもう変えたかどうかは決まっていないので、確かめない
void testBusErrorFrame() {
    static BusErrorMem mem;
    static m68k::Cpu cpu(&mem);
    mem.cpu = &cpu;
    for (int write = 0; write < 2; write++) {
        for (int super = 0; super < 2; super++) {
            const uint16_t op = write ? 0x31c0 : 0x3038; // MOVE.W D0,$3000.W / MOVE.W $3000.W,D0
            const uint16_t sr = super ? 0x2715 : 0x0715;
            mem.init();
            mem.w16(0x1000, op);
            mem.w16(0x1002, 0x3000);
            start(cpu, mem, sr);
            cpu.step();
            const m68k::Registers r = regs(cpu);
            CHECK_EQ(r.pc, 0x4020); // ベクタ 2
            CHECK_EQ(r.ssp, 0x8000 - 14);
            CHECK_EQ(mem.r16(r.ssp) & 0x1f, (write ? 0 : 0x10) | (super ? 5 : 1));
            CHECK_EQ(mem.r32(r.ssp + 2), 0x3000);
            CHECK_EQ(mem.r16(r.ssp + 6), op);
            CHECK_EQ(mem.r16(r.ssp + 8) & 0xff00, sr & 0xff00);
            CHECK_EQ(mem.r16(0x3000), 0x4e71); // 書かれていない
            CHECK_EQ(r.d[0], 0x11223344);
        }
    }
}

// RESET 命令: 既定の resetDevices() は何もしない。表 8-12 の 132 サイクルで次の命令へ進む
void testDefaultReset() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    mem.w16(0x1000, 0x4e70);
    start(cpu, mem, 0x2700);
    CHECK_EQ(cpu.step(), 132);
    CHECK_EQ(regs(cpu).pc, 0x1002);
    CHECK_EQ(mem.writes, 0);
}

bool sameState(const m68k::CpuState& a, const m68k::CpuState& b) {
    for (int i = 0; i < 8; i++) {
        if (a.d[i] != b.d[i] || a.a[i] != b.a[i]) return false;
    }
    return a.version == b.version && a.inactiveSp == b.inactiveSp && a.pc == b.pc && a.ird == b.ird &&
           a.irc == b.irc && a.flagX == b.flagX && a.flagN == b.flagN && a.flagZ == b.flagZ && a.flagV == b.flagV &&
           a.flagC == b.flagC && a.sflag == b.sflag && a.tflag == b.tflag && a.imask == b.imask &&
           a.cycles == b.cycles && a.ipl == b.ipl && a.lastIpl == b.lastIpl && a.nmiPending == b.nmiPending &&
           a.halted == b.halted && a.stopped == b.stopped && a.inGroup0 == b.inGroup0 && a.faultPc == b.faultPc &&
           a.faultNotInstr == b.faultNotInstr && a.noTrace == b.noTrace && a.inIack == b.inIack && a.curOp == b.curOp;
}

// loadState() が ok のとおりに受け付けるか断り、断ったときは現在の状態がどこも変わらないこと。
// s は現在の状態とすべての項目が違うものにして渡す
void checkLoad(m68k::Cpu& cpu, const m68k::CpuState& s, bool ok) {
    m68k::CpuState before, after;
    cpu.saveState(before);
    CHECK_EQ(cpu.loadState(s), ok);
    cpu.saveState(after);
    CHECK_EQ(sameState(after, ok ? s : before), true);
    CHECK_EQ(cpu.loadState(before), true);
}

// loadState(): 範囲外の値を 1 つずつ。断ったときは何も変えない
void testLoadStateRanges() {
    static Mem mem;
    static m68k::Cpu cpu(&mem);
    mem.init();
    start(cpu, mem, 0x2700);
    // 現在の状態とすべての項目が違う状態 (inGroup0 と inIack は step() の外では false だけ)
    m68k::CpuState now, other;
    cpu.saveState(now);
    other = now;
    for (int i = 0; i < 8; i++) {
        other.d[i] = ~now.d[i];
        other.a[i] = ~now.a[i];
    }
    other.inactiveSp = ~now.inactiveSp;
    other.pc = now.pc + 0x100;
    other.ird = (uint16_t)~now.ird;
    other.irc = (uint16_t)~now.irc;
    other.flagX = now.flagX ^ 1;
    other.flagN = now.flagN ^ 1;
    other.flagZ = now.flagZ ^ 1;
    other.flagV = now.flagV ^ 1;
    other.flagC = now.flagC ^ 1;
    other.sflag = !now.sflag;
    other.tflag = !now.tflag;
    other.imask = now.imask ^ 1;
    other.cycles = now.cycles + 1000;
    other.ipl = now.ipl ^ 1;
    other.lastIpl = now.lastIpl ^ 1;
    other.nmiPending = !now.nmiPending;
    other.halted = !now.halted;
    other.stopped = !now.stopped;
    other.faultPc = now.faultPc ^ 2;
    other.faultNotInstr = !now.faultNotInstr;
    other.noTrace = !now.noTrace;
    other.curOp = (uint16_t)~now.curOp;
    checkLoad(cpu, other, true);
    m68k::CpuState s = other;
    s.version = m68k::CpuState::VERSION - 1;
    checkLoad(cpu, s, false);
    int m68k::CpuState::*const kLevels[] = {&m68k::CpuState::imask, &m68k::CpuState::ipl, &m68k::CpuState::lastIpl};
    for (auto field : kLevels) {
        for (int value = -1; value <= 8; value++) {
            s = other;
            s.*field = value;
            checkLoad(cpu, s, value >= 0 && value <= 7);
        }
    }
    uint32_t m68k::CpuState::*const kFlags[] = {&m68k::CpuState::flagX, &m68k::CpuState::flagN, &m68k::CpuState::flagZ,
                                                &m68k::CpuState::flagV, &m68k::CpuState::flagC};
    for (auto field : kFlags) {
        for (uint32_t value = 0; value <= 2; value++) {
            s = other;
            s.*field = value;
            checkLoad(cpu, s, value <= 1);
        }
    }
}

} // namespace

int main() {
    testFastPages();
    testWaitingInStop();
    testHalted();
    testInterruptAck();
    testRunThroughBusError();
    testBusErrorFrame();
    testDefaultReset();
    testLoadStateRanges();
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
