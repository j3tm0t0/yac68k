// 68000 の全命令を、オペコードごとに実行して結果を確かめるテスト。
//
// opcode_map.h の命令のオペコードを 1 個ずつ、乱数のレジスタ、メモリ、CCR、拡張語で何通りか実行し、レジスタ、SR、PC、
// プリフェッチ、書き込まれたメモリ、サイクル数を、このファイルの Model が計算した期待値と比べる。
//
// Model の根拠:
// - 動作とフラグ: M68000 Family Programmer's Reference Manual (M68000PM/AD) の 4 章。未定義のフラグは比べない。
// - サイクル数: MC68000 User's Manual (MC68000UM) の表 8-1 から 8-14。
// - マニュアルと違う、またはマニュアルにないところは SingleStepTests/m68000 の値で、その箇所に [SST] と書いた。
// 計算の仕方はコアと別にしてある (シフトはループでなく式、フラグは符号付きの範囲で判定するなど)。
//
// ここで確かめないもの: アドレスエラー、バスアクセスの順序とタイミングとファンクションコード、T = 1 での実行 (トレース)、
// DIVU / DIVS の正確なサイクル数 (cpu_divbcd_test)、BCD でない値の ABCD / SBCD / NBCD
// (レジスタの形は cpu_divbcd_test)。
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "opcode_map.h"
#include "yac68k/m68k.h"

namespace {

const uint32_t ADDR = 0xffffff; // 24 ビットのアドレスバス
const int VARIANTS = 8;         // オペコードごとに確かめる回数

enum { C = 1, V = 2, Z = 4, N = 8, X = 16 };

// 再現できる乱数 (xorshift32)
uint32_t rngState = 0x2545f491;
uint32_t rnd() {
    rngState ^= rngState << 13;
    rngState ^= rngState >> 17;
    rngState ^= rngState << 5;
    return rngState;
}
// 境界の値を多めに混ぜる
uint32_t rndValue() {
    static const uint32_t kEdge[] = {0, 1, 0x7f, 0x80, 0xff, 0x7fff, 0x8000, 0xffff, 0x7fffffff, 0x80000000, 0xffffffff};
    uint32_t r = rnd();
    switch (r & 7) {
    case 0: return kEdge[(r >> 8) % (sizeof kEdge / sizeof kEdge[0])];
    case 1: return (rnd() & 0xffff0000) | (kEdge[(r >> 8) % (sizeof kEdge / sizeof kEdge[0])] & 0xffff);
    case 2: return rnd() & 0xff;
    default: return rnd();
    }
}

// ---- メモリ ----

class Mem : public m68k::Bus {
public:
    uint8_t m[1 << 24];
    uint32_t written[256]; // CPU が書いたバイトのアドレスと、書く前の値
    uint8_t before[256];
    int count = 0;
    int resets = 0;
    bool bad = false; // 奇数アドレスのワードアクセス、書き込みが多すぎる

    void fill() {
        for (uint32_t a = 0; a < sizeof m; a += 4) poke32(a, rnd());
        // 例外ベクタは偶数の番地に向ける
        for (uint32_t v = 0; v < 256; v++) poke32(v * 4, 0x4000 + v * 0x10);
    }
    void poke(uint32_t a, uint8_t v) {
        if (count == 256) {
            bad = true;
            return;
        }
        written[count] = a & ADDR;
        before[count++] = m[a & ADDR];
        m[a & ADDR] = v;
    }
    void undo() {
        while (count > 0) {
            count--;
            m[written[count]] = before[count];
        }
    }
    uint32_t peek(uint32_t a, int size) const {
        uint32_t v = 0;
        for (int i = 0; i < size; i++) v = (v << 8) | m[(a + (uint32_t)i) & ADDR];
        return v;
    }

    uint8_t read8(uint32_t a, int) override { return m[a]; }
    uint16_t read16(uint32_t a, int) override {
        if (a & 1) bad = true;
        return (uint16_t)peek(a, 2);
    }
    void write8(uint32_t a, uint8_t v, int) override { poke(a, v); }
    void write16(uint32_t a, uint16_t v, int) override {
        if (a & 1) bad = true;
        poke(a, (uint8_t)(v >> 8));
        poke(a + 1, (uint8_t)v);
    }
    void resetDevices() override { resets++; }

private:
    void poke32(uint32_t a, uint32_t v) {
        for (int i = 0; i < 4; i++) m[a + (uint32_t)i] = (uint8_t)(v >> (24 - 8 * i));
    }
};

Mem mem;

// ---- マニュアルから書いたモデル ----

uint32_t maskOf(int size) { return size == 4 ? 0xffffffff : (1u << (8 * size)) - 1; }
int64_t signedOf(uint32_t v, int size) {
    v &= maskOf(size);
    int64_t half = (int64_t)1 << (8 * size - 1);
    return (int64_t)v >= half ? (int64_t)v - 2 * half : (int64_t)v;
}
uint32_t extend(uint32_t v, int size) { return (uint32_t)signedOf(v, size); }

class Model {
public:
    // 実行前の状態を入れておき、run() のあとは実行後の期待値になる
    uint32_t d[8], a[8]; // a[7] は使用中の SP
    uint32_t otherSp;    // S = 1 なら USP、S = 0 なら SSP
    uint32_t pc;
    uint16_t sr;

    uint16_t undefined = 0; // 未定義で、比べない CCR のビット
    int cycles = 0;
    int cyclesMin = 0; // 0 でなければ、cyclesMin から cycles までのどれでもよい (DIVU、DIVS)
    bool stopped = false;
    int resets = 0;
    // 期待する書き込み (バイト単位)
    uint32_t wAddr[128];
    uint8_t wValue[128], wIgnore[128];
    int wCount = 0;
    // この状態では確かめられない (アドレスエラーになるなど)。別の乱数でやり直す
    bool retry = false;

    void run(uint16_t opcode, const Form& f) {
        op = opcode;
        start = pc;
        pc += 2;
        ea = op & 63;
        rx = (op >> 9) & 7;
        ry = op & 7;
        parseName(f.name);
        execute();
        // 命令の語、次に実行する語、ベクタへの書き込みは、プリフェッチやベクタの読み込みとの順序で結果が変わる
        for (int i = 0; i < wCount; i++) {
            if (near(wAddr[i], start) || near(wAddr[i], pc) || wAddr[i] < 0x400) retry = true;
        }
    }

private:
    uint16_t op;
    uint32_t start;
    int ea, rx, ry;
    // 命令名を "ADD" ".B" "to Dn" のように分けたもの
    char mnemonic[16];
    const char* rest;
    int size; // 0: 名前にサイズがない

    static bool near(uint32_t addr, uint32_t at) { return ((addr - at) & ADDR) < 12; }

    void parseName(const char* name) {
        size_t n = strcspn(name, ". ");
        memcpy(mnemonic, name, n);
        mnemonic[n] = 0;
        size = 0;
        rest = name + n;
        if (*rest == '.') {
            size = rest[1] == 'B' ? 1 : rest[1] == 'W' ? 2 : 4;
            rest += 2;
        }
        if (*rest == ' ') rest++;
    }
    bool is(const char* s) const { return strcmp(mnemonic, s) == 0; }
    bool restIs(const char* s) const { return strcmp(rest, s) == 0; }

    // -- フラグ --
    bool flag(int f) const { return (sr & f) != 0; }
    void setFlag(int f, bool on) { sr = (uint16_t)(on ? sr | f : sr & ~f); }
    void setNZ(uint32_t v, int sz) {
        setFlag(N, signedOf(v, sz) < 0);
        setFlag(Z, (v & maskOf(sz)) == 0);
    }
    void logicFlags(uint32_t v, int sz) {
        setNZ(v, sz);
        setFlag(V, false);
        setFlag(C, false);
    }
    void setSr(uint32_t v) {
        v &= 0xa71f; // 68000 の SR にあるビット
        if ((v ^ sr) & 0x2000) {
            uint32_t t = a[7];
            a[7] = otherSp;
            otherSp = t;
        }
        sr = (uint16_t)v;
    }
    bool supervisor() const { return (sr & 0x2000) != 0; }

    // -- メモリ --
    uint32_t load(uint32_t addr, int sz) {
        if (sz > 1 && (addr & 1)) retry = true;
        return mem.peek(addr, sz);
    }
    void store(uint32_t addr, int sz, uint32_t v, uint8_t ignore = 0) {
        if (sz > 1 && (addr & 1)) retry = true;
        for (int i = sz - 1; i >= 0; i--) {
            // 同じ番地への 2 度目の書き込みはない
            wAddr[wCount] = (addr + (uint32_t)i) & ADDR;
            wIgnore[wCount] = i == sz - 1 ? ignore : 0;
            wValue[wCount++] = (uint8_t)v;
            v >>= 8;
        }
    }
    uint32_t fetch16() {
        uint32_t v = mem.peek(pc, 2);
        pc += 2;
        return v;
    }
    uint32_t fetchImm(int sz) {
        if (sz == 4) {
            uint32_t hi = fetch16();
            return (hi << 16) | fetch16();
        }
        return fetch16() & maskOf(sz);
    }
    void push32(uint32_t v) {
        a[7] -= 4;
        store(a[7], 4, v);
    }
    void jump(uint32_t target) {
        if (target & 1) retry = true;
        pc = target;
    }

    // -- 実効アドレス --
    struct Operand {
        enum { DN, AN, MEMORY, IMMEDIATE } kind;
        int reg;
        uint32_t addr, value;
        bool isMemory() const { return kind == MEMORY; }
        bool isDirectOrImmediate() const { return kind != MEMORY; }
    };
    static int column(int mode, int reg) { return mode < 7 ? mode : 7 + reg; }

    // d8(An,Xn) / d8(PC,Xn) の拡張語
    uint32_t index(uint32_t base) {
        uint32_t ext = fetch16();
        if (ext & 0x0700) retry = true; // 68000 の拡張語の形式ではビット 10 から 8 は 0
        int r = (ext >> 12) & 7;
        uint32_t xn = (ext & 0x8000) ? a[r] : d[r];
        if (!(ext & 0x0800)) xn = extend(xn, 2);
        return base + xn + extend(ext, 1);
    }
    // メモリのアドレスを計算し、(An)+ と -(An) は An を変える
    uint32_t address(int mode, int reg, int sz) {
        const uint32_t step = sz == 1 && reg == 7 ? 2 : (uint32_t)sz; // SP はいつも偶数
        uint32_t base;
        switch (column(mode, reg)) {
        case 2: return a[reg];
        case 3: a[reg] += step; return a[reg] - step;
        case 4: a[reg] -= step; return a[reg];
        case 5: return a[reg] + extend(fetch16(), 2);
        case 6: return index(a[reg]);
        case 7: return extend(fetch16(), 2);
        case 8: return fetchImm(4);
        case 9: base = pc; return base + extend(fetch16(), 2); // PC は拡張語の番地
        case 10: return index(pc);
        }
        abort();
    }
    // 表 8-1 の時間
    static int eaTime(int mode, int reg, int sz) {
        static const int kTime[12][2] = {{0, 0}, {0, 0},  {4, 8},   {4, 8},  {6, 10},  {8, 12},
                                         {10, 14}, {8, 12}, {12, 16}, {8, 12}, {10, 14}, {4, 8}};
        return kTime[column(mode, reg)][sz == 4];
    }
    // オペランドを読み、表 8-1 の時間を足す
    Operand operand(int mode, int reg, int sz) {
        Operand o;
        o.reg = reg;
        o.addr = 0;
        cycles += eaTime(mode, reg, sz);
        if (mode == 0) {
            o.kind = Operand::DN;
            o.value = d[reg] & maskOf(sz);
        } else if (mode == 1) {
            o.kind = Operand::AN;
            o.value = a[reg] & maskOf(sz);
        } else if (mode == 7 && reg == 4) {
            o.kind = Operand::IMMEDIATE;
            o.value = fetchImm(sz);
        } else {
            o.kind = Operand::MEMORY;
            o.addr = address(mode, reg, sz);
            o.value = load(o.addr, sz);
        }
        return o;
    }
    Operand operand(int sz) { return operand(ea >> 3, ea & 7, sz); }
    void setD(int reg, int sz, uint32_t v) { d[reg] = (d[reg] & ~maskOf(sz)) | (v & maskOf(sz)); }
    void put(const Operand& o, int sz, uint32_t v) {
        if (o.kind == Operand::DN) setD(o.reg, sz, v);
        else store(o.addr, sz, v);
    }

    // -- 例外 (UM の 6 章) --
    void exception(int vector, uint32_t returnPc, int time) {
        uint16_t old = sr;
        setSr((sr | 0x2000) & 0x7fff);
        push32(returnPc);
        a[7] -= 2;
        store(a[7], 2, old, (uint8_t)undefined);
        jump(mem.peek((uint32_t)vector * 4, 4));
        cycles += time;
    }
    bool privileged() {
        if (supervisor()) return true;
        cycles = 0;
        exception(8, start, 34);
        return false;
    }

    // -- 演算 --
    uint32_t addSub(bool sub, uint32_t s, uint32_t dst, int sz, bool extended) {
        int x = extended && flag(X);
        int64_t us = (int64_t)(s & maskOf(sz)) + x, ud = dst & maskOf(sz);
        int64_t ss = signedOf(s, sz) + x, sd = signedOf(dst, sz);
        int64_t u = sub ? ud - us : ud + us, r = sub ? sd - ss : sd + ss;
        int64_t limit = (int64_t)1 << (8 * sz - 1);
        setFlag(C, u < 0 || u > (int64_t)maskOf(sz));
        setFlag(X, flag(C));
        setFlag(V, r < -limit || r >= limit);
        bool z = ((uint32_t)u & maskOf(sz)) == 0;
        setFlag(N, signedOf((uint32_t)u, sz) < 0);
        setFlag(Z, extended ? flag(Z) && z : z); // ADDX、SUBX、NEGX は 0 でなければ消すだけ
        return (uint32_t)u & maskOf(sz);
    }
    void compare(uint32_t s, uint32_t dst, int sz) {
        bool x = flag(X);
        addSub(true, s, dst, sz, false);
        setFlag(X, x); // CMP は X を変えない
    }
    uint32_t decimal(bool sub, uint32_t s, uint32_t dst) {
        // PRM が決めているのは BCD の値の結果だけなので、BCD でない入力は使わない (cpu_divbcd_test にある)
        if ((s & 15) > 9 || (s >> 4) > 9 || (dst & 15) > 9 || (dst >> 4) > 9) retry = true;
        int vs = (int)((s >> 4) * 10 + (s & 15)) + flag(X), vd = (int)((dst >> 4) * 10 + (dst & 15));
        int r = sub ? vd - vs : vd + vs;
        setFlag(C, r < 0 || r > 99);
        setFlag(X, flag(C));
        r = (r + 100) % 100;
        if (r) setFlag(Z, false);
        undefined |= N | V;
        return (uint32_t)(r / 10 * 16 + r % 10);
    }
    uint32_t alu(uint32_t s, uint32_t dst, int sz) {
        uint32_t r = 0;
        if (is("ADD") || is("ADDI") || is("ADDQ")) return addSub(false, s, dst, sz, false);
        if (is("SUB") || is("SUBI") || is("SUBQ")) return addSub(true, s, dst, sz, false);
        if (is("AND") || is("ANDI")) r = s & dst;
        else if (is("OR") || is("ORI")) r = s | dst;
        else if (is("EOR") || is("EORI")) r = s ^ dst;
        else abort();
        logicFlags(r, sz);
        return r;
    }
    bool condition(int cc) const {
        bool c = flag(C), v = flag(V), z = flag(Z), n = flag(N);
        switch (cc) {
        case 0: return true;
        case 1: return false;
        case 2: return !c && !z;           // HI
        case 3: return c || z;             // LS
        case 4: return !c;                 // CC
        case 5: return c;                  // CS
        case 6: return !z;                 // NE
        case 7: return z;                  // EQ
        case 8: return !v;                 // VC
        case 9: return v;                  // VS
        case 10: return !n;                // PL
        case 11: return n;                 // MI
        case 12: return n == v;            // GE
        case 13: return n != v;            // LT
        case 14: return !z && n == v;      // GT
        default: return z || n != v;       // LE
        }
    }
    // シフトとローテート。V は ASL だけが使う (符号ビットが途中で変わったら 1)
    uint32_t shift(uint32_t value, int count, int sz) {
        const int bits = 8 * sz;
        const uint64_t mask = maskOf(sz);
        const uint64_t v = value & mask;
        const bool left = mnemonic[strlen(mnemonic) - 1] == 'L';
        uint64_t r = v;
        bool carry = false, overflow = false;
        if (mnemonic[0] == 'R' && mnemonic[2] == 'X') { // ROXL、ROXR: X を含めた bits + 1 ビットの回転
            const int width = bits + 1;
            const uint64_t all = (v | ((uint64_t)flag(X) << bits));
            int k = count % width;
            if (!left) k = (width - k) % width;
            const uint64_t w = k ? ((all << k) | (all >> (width - k))) & (((uint64_t)1 << width) - 1) : all;
            r = w & mask;
            carry = (w >> bits) & 1; // 回数 0 なら C = X
            setFlag(X, carry);
        } else if (mnemonic[0] == 'R') { // ROL、ROR: X は変わらない
            int k = count % bits;
            if (!left) k = (bits - k) % bits;
            if (k) r = ((v << k) | (v >> (bits - k))) & mask;
            if (count) carry = left ? r & 1 : (r >> (bits - 1)) & 1;
        } else if (left) { // ASL、LSL
            r = count < bits ? (v << count) & mask : 0;
            if (count) carry = count <= bits && ((v >> (bits - count)) & 1);
            if (mnemonic[0] == 'A') {
                // 上位 count + 1 ビットがそろっていなければ、途中で符号が変わる
                int64_t s = signedOf(value, sz);
                overflow = count < bits ? (s >> (bits - 1 - count)) != 0 && (s >> (bits - 1 - count)) != -1 : v != 0;
            }
            if (count) setFlag(X, carry);
        } else { // ASR、LSR
            const int64_t s = mnemonic[0] == 'A' ? signedOf(value, sz) : (int64_t)v;
            r = (uint64_t)(s >> count) & mask;
            if (count) {
                carry = (s >> (count - 1)) & 1;
                setFlag(X, carry);
            }
        }
        setNZ((uint32_t)r, sz);
        setFlag(V, overflow);
        setFlag(C, carry);
        return (uint32_t)r;
    }

    // -- 命令 --
    void execute() {
        const bool wide = size == 4;
        if (is("MOVE") && size) return move();
        if (is("ADD") || is("SUB") || is("AND") || is("OR") || is("EOR")) {
            Operand o = operand(size);
            if (restIs("to Dn")) {
                setD(rx, size, alu(o.value, d[rx], size));
                cycles += !wide ? 4 : o.isDirectOrImmediate() ? 8 : 6;
            } else {
                uint32_t r = alu(d[rx], o.value, size);
                put(o, size, r);
                if (o.isMemory()) cycles += wide ? 12 : 8;
                else cycles += wide ? 8 : 4; // EOR Dn,Dn
            }
            return;
        }
        if (is("CMP")) {
            Operand o = operand(size);
            compare(o.value, d[rx], size);
            cycles += wide ? 6 : 4;
            return;
        }
        if (is("ADDA") || is("SUBA")) {
            Operand o = operand(size);
            uint32_t s = extend(o.value, size);
            a[rx] = is("ADDA") ? a[rx] + s : a[rx] - s;
            cycles += !wide || o.isDirectOrImmediate() ? 8 : 6;
            return;
        }
        if (is("CMPA")) {
            Operand o = operand(size);
            compare(extend(o.value, size), a[rx], 4);
            cycles += 6;
            return;
        }
        if (is("MOVEA")) {
            Operand o = operand(size);
            a[rx] = extend(o.value, size);
            cycles += 4;
            return;
        }
        if (is("ADDI") || is("SUBI") || is("ANDI") || is("ORI") || is("EORI") || is("CMPI")) {
            if (!size) return immediateToSr();
            uint32_t imm = fetchImm(size);
            Operand o = operand(size);
            if (is("CMPI")) {
                compare(imm, o.value, size);
                cycles += o.isMemory() ? (wide ? 12 : 8) : (wide ? 14 : 8);
                return;
            }
            put(o, size, alu(imm, o.value, size));
            // [SST] ANDI.L #,Dn は 16 (表 8-5 では 14)
            cycles += o.isMemory() ? (wide ? 20 : 12) : (wide ? 16 : 8);
            return;
        }
        if (is("ADDQ") || is("SUBQ")) {
            uint32_t q = rx ? (uint32_t)rx : 8;
            if ((ea >> 3) == 1) { // An: サイズに関係なく 32 ビット全体、フラグは変わらない
                a[ry] = is("ADDQ") ? a[ry] + q : a[ry] - q;
                cycles += 8; // [SST] ADDQ.W #,An も 8 (表 8-5 では 4、SUBQ.W は 8)
                return;
            }
            Operand o = operand(size);
            put(o, size, alu(q, o.value, size));
            cycles += o.isMemory() ? (wide ? 12 : 8) : (wide ? 8 : 4);
            return;
        }
        if (is("ADDX") || is("SUBX") || is("ABCD") || is("SBCD")) return multiprecision();
        if (is("CMPM")) {
            uint32_t s = operand(3, ry, size).value, dst = operand(3, rx, size).value;
            compare(s, dst, size);
            cycles = wide ? 20 : 12;
            return;
        }
        if (is("NEG") || is("NEGX") || is("NOT") || is("CLR") || is("NBCD")) {
            int sz = is("NBCD") ? 1 : size;
            Operand o = operand(sz);
            uint32_t r = 0;
            if (is("NEG")) r = addSub(true, o.value, 0, sz, false);
            else if (is("NEGX")) r = addSub(true, o.value, 0, sz, true);
            else if (is("NBCD")) r = decimal(true, o.value, 0);
            else {
                r = is("NOT") ? ~o.value : 0;
                logicFlags(r, sz);
            }
            put(o, sz, r);
            cycles += o.isMemory() ? (wide ? 12 : 8) : (wide || is("NBCD") ? 6 : 4);
            return;
        }
        if (is("TST")) {
            logicFlags(operand(size).value, size);
            cycles += 4;
            return;
        }
        if (is("TAS")) {
            Operand o = operand(1);
            logicFlags(o.value, 1);
            put(o, 1, o.value | 0x80);
            // [SST] メモリは EA の時間 + 10 (表 8-6 の 14+ は、オペランドを読む 4 サイクルを EA の時間と 2 度数えた値)
            cycles += o.isMemory() ? 10 : 4;
            return;
        }
        if (is("Scc")) {
            Operand o = operand(1);
            bool t = condition((op >> 8) & 15);
            put(o, 1, t ? 0xff : 0);
            cycles += o.isMemory() ? 8 : t ? 6 : 4;
            return;
        }
        if (is("BTST") || is("BCHG") || is("BCLR") || is("BSET")) return bit();
        if (is("MULU") || is("MULS")) return multiply();
        if (is("DIVU") || is("DIVS")) return divide();
        if (is("CHK")) return chk();
        if (is("MOVEQ")) {
            d[rx] = extend(op, 1);
            logicFlags(d[rx], 4);
            cycles = 4;
            return;
        }
        if (is("EXT")) {
            setD(ry, size, extend(d[ry], size / 2));
            logicFlags(d[ry], size);
            cycles = 4;
            return;
        }
        if (is("SWAP")) {
            d[ry] = (d[ry] << 16) | (d[ry] >> 16);
            logicFlags(d[ry], 4);
            cycles = 4;
            return;
        }
        if (is("EXG")) {
            uint32_t& p = restIs("Ax,Ay") ? a[rx] : d[rx];
            uint32_t& q = restIs("Dx,Dy") ? d[ry] : a[ry];
            uint32_t t = p;
            p = q;
            q = t;
            cycles = 6;
            return;
        }
        if (is("MOVEM")) return moveMultiple();
        if (is("MOVEP")) {
            uint32_t addr = a[ry] + extend(fetch16(), 2);
            if (restIs("to Dn")) {
                uint32_t v = 0;
                for (int i = 0; i < size; i++) v = (v << 8) | load(addr + 2 * (uint32_t)i, 1);
                setD(rx, size, v);
            } else {
                for (int i = 0; i < size; i++) store(addr + 2 * (uint32_t)i, 1, d[rx] >> (8 * (size - 1 - i)));
            }
            cycles = wide ? 24 : 16;
            return;
        }
        if (is("LEA") || is("PEA") || is("JMP") || is("JSR")) return addressOnly();
        if (is("BRA/BSR/Bcc")) return branch();
        if (is("DBcc")) return decrementAndBranch();
        // 残りはシフトとローテート、または MOVE と制御の命令
        const size_t n = strlen(mnemonic);
        if ((mnemonic[n - 1] == 'L' || mnemonic[n - 1] == 'R') && (mnemonic[1] == 'S' || mnemonic[1] == 'O') &&
            (mnemonic[0] == 'A' || mnemonic[0] == 'L' || mnemonic[0] == 'R')) {
            if (!size) {
                Operand o = operand(2);
                put(o, 2, shift(o.value, 1, 2));
                cycles += 8;
                return;
            }
            int count = (op & 0x20) ? (int)(d[rx] & 63) : rx ? rx : 8;
            setD(ry, size, shift(d[ry], count, size));
            cycles = (wide ? 8 : 6) + 2 * count;
            return;
        }
        control();
    }

    void move() {
        Operand o = operand(size);
        int mode = (op >> 6) & 7;
        logicFlags(o.value, size);
        // 表 8-2 と 8-3 は「4 + 転送元の EA の時間 + 転送先の時間」になっている。転送先の -(An) は (An) と同じ
        static const int kDest[9][2] = {{0, 0}, {0, 0}, {4, 8}, {4, 8}, {4, 8}, {8, 12}, {10, 14}, {8, 12}, {12, 16}};
        cycles += 4 + kDest[column(mode, rx)][size == 4];
        if (mode == 0) setD(rx, size, o.value);
        else store(address(mode, rx, size), size, o.value);
    }

    void immediateToSr() {
        const bool toSr = restIs("to SR");
        if (toSr && !privileged()) return;
        uint32_t imm = fetchImm(toSr ? 2 : 1);
        uint32_t v = is("ORI") ? sr | imm : is("EORI") ? sr ^ imm : toSr ? sr & imm : sr & (0xff00 | imm);
        setSr(v);
        cycles = 20;
    }

    void multiprecision() {
        const bool bcd = is("ABCD") || is("SBCD");
        const bool sub = is("SUBX") || is("SBCD");
        const int sz = bcd ? 1 : size;
        const int mode = (op & 8) ? 4 : 0;
        Operand s = operand(mode, ry, sz), t = operand(mode, rx, sz);
        put(t, sz, bcd ? decimal(sub, s.value, t.value) : addSub(sub, s.value, t.value, sz, true));
        cycles = mode ? (sz == 4 ? 30 : 18) : bcd ? 6 : sz == 4 ? 8 : 4;
    }

    void bit() {
        const bool isStatic = restIs("#");
        uint32_t number = isStatic ? fetch16() & 0xff : d[rx];
        const bool reg = (ea >> 3) == 0;
        Operand o = operand(reg ? 4 : 1);
        number &= reg ? 31 : 7;
        const uint32_t m = 1u << number;
        setFlag(Z, !(o.value & m));
        const bool test = is("BTST");
        if (!test) put(o, reg ? 4 : 1, is("BCHG") ? o.value ^ m : is("BCLR") ? o.value & ~m : o.value | m);
        if (reg) {
            // [SST] 表 8-8 は最大値。ビット 0 から 15 では 2 少ない
            cycles += test ? 6 : (is("BCLR") ? 10 : 8) - (number < 16 ? 2 : 0);
        } else {
            cycles += test ? 4 : 8;
            if (o.kind == Operand::IMMEDIATE) cycles += 2; // [SST] BTST Dn,#<data> は 10 (表 8-1 と 8-8 では 8)
        }
        if (isStatic) cycles += 4;
    }

    void multiply() {
        const bool isSigned = is("MULS");
        uint32_t s = operand(2).value;
        int64_t r = isSigned ? signedOf(s, 2) * signedOf(d[rx], 2) : (int64_t)s * (d[rx] & 0xffff);
        d[rx] = (uint32_t)r;
        logicFlags(d[rx], 4);
        // MULU は 1 の数、MULS は下に 0 を付けた 17 ビットの中の 01 と 10 の数
        int n = 0;
        for (int i = 0; i < 16; i++) n += isSigned ? ((s << 1) >> i & 1) != ((s << 1) >> (i + 1) & 1) : (s >> i) & 1;
        cycles += 38 + 2 * n;
    }

    void divide() {
        const bool isSigned = is("DIVS");
        uint32_t s = operand(2).value;
        setFlag(C, false);
        if (s == 0) {
            undefined |= N | Z | V;
            exception(5, pc, 38);
            return;
        }
        int64_t dividend = isSigned ? signedOf(d[rx], 4) : (int64_t)d[rx];
        int64_t divisor = isSigned ? signedOf(s, 2) : (int64_t)s;
        int64_t q = dividend / divisor, r = dividend % divisor; // 余りの符号は被除数と同じ
        if (isSigned ? q < -32768 || q > 32767 : q > 65535) {
            setFlag(V, true);
            undefined |= N | Z;
        } else {
            d[rx] = ((uint32_t)r << 16) | ((uint32_t)q & 0xffff);
            setNZ((uint32_t)q, 2);
            setFlag(V, false);
        }
        // 表 8-4 は最大値だけを決めている。下限の 10 は DIVU があふれたとき [SST] で、ここでは大まかな範囲だけを見る
        cyclesMin = cycles + 10;
        cycles += isSigned ? 158 : 140;
    }

    void chk() {
        int64_t bound = signedOf(operand(2).value, 2), v = signedOf(d[rx], 2);
        undefined |= Z | V | C;
        if (v >= 0 && v <= bound) {
            undefined |= N;
            cycles += 10;
            return;
        }
        setFlag(N, v < 0);
        // [SST] 40 cycles as in Table 8-14 only if Dn - bound, as a signed word, is not positive because Dn < 0;
        // 38 if Dn > bound, or if that subtraction overflows to a positive value
        const bool full = v <= bound && v - bound >= -32768;
        exception(6, pc, full ? 40 : 38);
    }

    void moveMultiple() {
        uint32_t list = fetch16();
        const int mode = ea >> 3, reg = ea & 7;
        const uint32_t step = (uint32_t)size;
        const int perRegister = size == 4 ? 8 : 4;
        int count = 0;
        uint32_t addr = mode == 3 || mode == 4 ? a[reg] : address(mode, reg, size);
        if (addr & 1) retry = true;
        uint32_t initial[16];
        for (int i = 0; i < 16; i++) initial[i] = i < 8 ? d[i] : a[i - 8];
        for (int i = 0; i < 16; i++) {
            if (!(list >> i & 1)) continue;
            count++;
            if (mode == 4) { // 並びは A7 から D0。An 自身は元の値を書く
                addr -= step;
                store(addr, size, initial[15 - i]);
            } else if (restIs("to memory")) {
                store(addr, size, initial[i]);
                addr += step;
            } else {
                uint32_t v = extend(load(addr, size), size); // ワードは 32 ビットに符号拡張
                if (i < 8) d[i] = v;
                else a[i - 8] = v;
                addr += step;
            }
        }
        if (mode == 3 || mode == 4) a[reg] = addr; // (An)+ で An を読み込んでも、最後のアドレスになる
        // 表 8-10。(An)、(An)+、-(An) からの増分は表 8-1 と同じ (-(An) は増えない)
        cycles = (restIs("to memory") ? 8 : 12) + perRegister * count;
        if (mode > 4) cycles += eaTime(mode, reg, 2) - 4;
    }

    void addressOnly() {
        const int col = column(ea >> 3, ea & 7);
        uint32_t target = address(ea >> 3, ea & 7, 4);
        // 表 8-10: (An) から順に。使わない (An)+ と -(An) は 0
        static const int kLea[] = {4, 0, 0, 8, 12, 8, 12, 8, 12};
        static const int kPea[] = {12, 0, 0, 16, 20, 16, 20, 16, 20};
        static const int kJmp[] = {8, 0, 0, 10, 14, 10, 12, 10, 14};
        static const int kJsr[] = {16, 0, 0, 18, 22, 18, 20, 18, 22};
        cycles = (is("LEA") ? kLea : is("PEA") ? kPea : is("JMP") ? kJmp : kJsr)[col - 2];
        if (is("LEA")) {
            a[rx] = target;
        } else if (is("PEA")) {
            push32(target);
        } else {
            if (is("JSR")) push32(pc);
            jump(target);
        }
    }

    void branch() {
        const int cc = (op >> 8) & 15;
        const bool word = (op & 0xff) == 0;
        const uint32_t base = pc;
        const uint32_t target = base + (word ? extend(fetch16(), 2) : extend(op, 1));
        if (cc == 1) { // BSR
            push32(pc);
            jump(target);
            cycles = 18;
        } else if (condition(cc)) {
            jump(target);
            cycles = 10;
        } else {
            cycles = word ? 12 : 8;
        }
    }

    void decrementAndBranch() {
        const uint32_t base = pc;
        const uint32_t target = base + extend(fetch16(), 2);
        if (condition((op >> 8) & 15)) {
            cycles = 12;
            return;
        }
        if (target & 1) retry = true; // カウンタが尽きたときも、分岐先を読む
        setD(ry, 2, d[ry] - 1);
        if ((d[ry] & 0xffff) == 0xffff) {
            cycles = 14;
            return;
        }
        jump(target);
        cycles = 10;
    }

    void control() {
        if (is("MOVE")) {
            if (restIs("from SR")) {
                uint16_t v = sr;
                Operand o = operand(2);
                put(o, 2, v);
                cycles += o.isMemory() ? 8 : 6;
            } else if (restIs("to CCR")) {
                setSr((sr & 0xff00) | (operand(2).value & 0xff));
                cycles += 12;
            } else if (restIs("to SR")) {
                if (!privileged()) return;
                setSr(operand(2).value);
                cycles += 12;
            } else { // USP
                if (!privileged()) return;
                if (restIs("to USP")) otherSp = a[ry];
                else a[ry] = otherSp;
                cycles = 4;
            }
        } else if (is("TRAP")) {
            exception(32 + (op & 15), pc, 34);
        } else if (is("TRAPV")) {
            if (flag(V)) exception(7, pc, 34);
            else cycles = 4;
        } else if (is("LINK")) {
            push32(a[ry]); // [SST] LINK A7 pushes A7 as it was before the decrement
            a[ry] = a[7];
            a[7] += extend(fetch16(), 2);
            cycles = 16;
        } else if (is("UNLK")) {
            uint32_t frame = a[ry];
            a[7] = frame + 4;
            a[ry] = load(frame, 4); // [SST] UNLK A7 では、読んだ値が A7 になる
            cycles = 12;
        } else if (is("NOP")) {
            cycles = 4;
        } else if (is("RESET")) {
            if (!privileged()) return;
            resets = 1;
            cycles = 132;
        } else if (is("STOP")) {
            if (!privileged()) return;
            setSr(fetch16());
            stopped = true;
            pc = start; // getRegisters() は、停止中は STOP の番地を返す (README)
            cycles = 4;
        } else if (is("RTS")) {
            jump(load(a[7], 4));
            a[7] += 4;
            cycles = 16;
        } else if (is("RTR") || is("RTE")) {
            if (is("RTE") && !privileged()) return;
            uint32_t v = load(a[7], 2);
            uint32_t target = load(a[7] + 2, 4);
            a[7] += 6;
            setSr(is("RTE") ? v : (sr & 0xff00) | (v & 0xff));
            jump(target);
            cycles = 20;
        } else {
            printf("  no model for %s\n", mnemonic);
            abort();
        }
    }
};

// ---- 実行と比較 ----

int failures = 0, tests = 0;

void report(uint16_t op, const char* name, const char* what, uint32_t got, uint32_t want) {
    if (failures++ < 50) printf("  %04x %s: %s: got %x, want %x\n", op, name, what, got, want);
}

void reportCycles(uint16_t op, const char* name, int got, int low, const char* sep, int high) {
    if (failures++ < 50) printf("  %04x %s: cycles: got %d, want %d %s %d\n", op, name, got, low, sep, high);
}

// 1 通りを確かめる。やり直しが要るなら false
bool runOne(m68k::Cpu& cpu, uint16_t op, const Form& f, int variant) {
    Model m;
    for (int i = 0; i < 8; i++) m.d[i] = rndValue();
    for (int i = 0; i < 7; i++) m.a[i] = rndValue(); // 奇数でアドレスエラーになるときは、Model がやり直しにする
    const uint32_t ssp = rnd(), usp = rnd();
    m.sr = (uint16_t)((variant & 1 ? 0x2000 : 0) | (rnd() & 0x071f));
    m.a[7] = (m.sr & 0x2000) ? ssp : usp;
    m.otherSp = (m.sr & 0x2000) ? usp : ssp;
    m.pc = rnd() & 0x00fffffe; // 乱数の順番を決めるため、2 つの文に分ける
    m.pc |= rnd() & 0xff000000;
    if ((m.pc & ADDR) < 0x500 || (m.pc & ADDR) > 0xffffe0) return false;
    const uint32_t pc = m.pc;

    // 命令と、乱数の拡張語。半分は、インデックスの拡張語として使えるようにビット 10 から 8 を 0 にする
    const uint32_t extMask = (rnd() & 1) ? 0xf8 : 0xff;
    mem.poke(pc, (uint8_t)(op >> 8));
    mem.poke(pc + 1, (uint8_t)op);
    for (uint32_t i = 2; i < 12; i += 2) {
        uint32_t w = rndValue();
        mem.poke(pc + i, (uint8_t)((w >> 8) & extMask));
        mem.poke(pc + i + 1, (uint8_t)w);
    }
    // スタックから読む SR や PC、BCD のオペランドは乱数のままで、使えない値ならやり直す
    m68k::Registers r;
    for (int i = 0; i < 8; i++) r.d[i] = m.d[i];
    for (int i = 0; i < 7; i++) r.a[i] = m.a[i];
    r.usp = usp;
    r.ssp = ssp;
    r.sr = m.sr;
    r.pc = pc;
    r.prefetch[0] = op;
    r.prefetch[1] = (uint16_t)mem.peek(pc + 2, 2);
    m.run(op, f);
    if (m.retry) {
        mem.undo();
        return false;
    }

    cpu.setRegisters(r);
    const int firstWrite = mem.count;
    mem.resets = 0;
    const int cycles = cpu.step();
    cpu.getRegisters(r);
    tests++;

    static const char* const kD[] = {"d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"};
    static const char* const kA[] = {"a0", "a1", "a2", "a3", "a4", "a5", "a6"};
    auto check = [&](const char* what, uint32_t got, uint32_t want) {
        if (got != want) report(op, f.name, what, got, want);
    };
    for (int i = 0; i < 8; i++) check(kD[i], r.d[i], m.d[i]);
    for (int i = 0; i < 7; i++) check(kA[i], r.a[i], m.a[i]);
    const bool s = (m.sr & 0x2000) != 0;
    check("ssp", r.ssp, s ? m.a[7] : m.otherSp);
    check("usp", r.usp, s ? m.otherSp : m.a[7]);
    check("sr", r.sr & ~m.undefined, m.sr & ~m.undefined);
    check("pc", r.pc, m.pc);
    check("prefetch[0]", r.prefetch[0], mem.peek(m.pc, 2));
    check("prefetch[1]", r.prefetch[1], mem.peek(m.pc + 2, 2));
    check("stopped", cpu.stopped(), m.stopped);
    check("halted", cpu.halted(), false);
    check("resets", (uint32_t)mem.resets, (uint32_t)m.resets);
    check("bad bus access", mem.bad, false);
    mem.bad = false;
    const bool inRange = m.cyclesMin && cycles >= m.cyclesMin && cycles <= m.cycles;
    if (cycles != m.cycles && !inRange)
        reportCycles(op, f.name, cycles, m.cyclesMin ? m.cyclesMin : m.cycles, "to", m.cycles);
    for (int i = 0; i < m.wCount; i++) {
        if ((mem.peek(m.wAddr[i], 1) ^ m.wValue[i]) & ~m.wIgnore[i])
            report(op, f.name, "memory", mem.peek(m.wAddr[i], 1), m.wValue[i]);
    }
    for (int i = firstWrite; i < mem.count; i++) {
        bool expected = false;
        for (int j = 0; j < m.wCount; j++) expected = expected || m.wAddr[j] == mem.written[i];
        if (!expected) report(op, f.name, "unexpected write to", mem.written[i], 0);
        for (int j = firstWrite; j < i; j++) {
            if (mem.written[j] == mem.written[i]) report(op, f.name, "written twice", mem.written[i], 0);
        }
    }
    // 期待する番地はすべて違うので、上の 2 つと数が合えば、期待するバイトがちょうど 1 回ずつ書かれている
    check("bytes written", (uint32_t)(mem.count - firstWrite), (uint32_t)m.wCount);
    mem.undo();
    return true;
}

// 確かめないオペコード
bool skipped(int op) {
    // BRA と BSR の奇数の 8 ビット変位: 必ずアドレスエラーになる
    return (op & 0xfe00) == 0x6000 && (op & 1);
}

} // namespace

int main() {
    static m68k::Cpu cpu(&mem);
    mem.fill();
    int opcodes = 0;
    for (int op = 0; op < 65536; op++) {
        const Form* f = findForm(op);
        if (!f || skipped(op)) continue;
        opcodes++;
        // An instruction with a single opcode (ORI to SR, RTE, STOP ...) gets more cases, because no other opcode tests it
        const int variants = f->mask == 0xffff ? 32 * VARIANTS : VARIANTS;
        for (int v = 0; v < variants; v++) {
            int tries = 0;
            while (!runOne(cpu, (uint16_t)op, *f, v)) {
                mem.undo();
                if (++tries == 100000) {
                    report((uint16_t)op, f->name, "no usable state", 0, 0);
                    break;
                }
            }
        }
    }
    printf("%d opcodes, %d tests\n", opcodes, tests);
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
