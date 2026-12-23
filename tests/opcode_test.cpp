// 65,536 個のオペコードすべてについて、68000 の命令かどうかの判定を確かめるテスト。
//
// - 期待値の表 (kForms) は M68000 Family Programmer's Reference Manual (M68000PM/AD) の 8.2 節の命令形式と、
//   4 章の各命令のアドレッシングモードの表 (68000 に適用されるもの) から書いた。コアの decode とは独立に作る。
// - 命令でないオペコードは 1 個ずつ実行し、不当命令 / ライン A / ライン F の例外の結果 (ベクタ、フレーム、SR、
//   レジスタ、サイクル数) を確かめる。
// - 命令であるオペコードは、不当命令などの処理に割り当てられていないことだけを確かめ、実行はしない
//   (tests/coverage で「実行された」と数えるのを、結果を確かめるテストと SingleStepTests に限るため)。
//
// 使い方: yac68k_opcode_test [--list]    --list は「オペコード 命令名」を全部の命令について出力する
#include <stdio.h>
#include <string.h>

#include "yac68k/m68k.h"

namespace {

int failures = 0;

// 命令のオペコードの数 (不当命令の例外を起こすための命令 ILLEGAL、4AFC は含めない)。tests/coverage/report.py と README にもある
const int kInstructions = 45815;

#define CHECK_OP(op, a, b)                                                                                \
    do {                                                                                                  \
        unsigned long long va_ = (unsigned long long)(a), vb_ = (unsigned long long)(b);                 \
        if (va_ != vb_) {                                                                                 \
            if (failures < 50)                                                                            \
                printf("  %s:%d: opcode %04x: %s: got %llx, want %llx\n", __FILE__, __LINE__, op, #a, va_, vb_); \
            failures++;                                                                                   \
        }                                                                                                 \
    } while (0)

// 使えるアドレッシングモード。左から
//   Dn, An, (An), (An)+, -(An), (d16,An), (d8,An,Xn), (xxx).W, (xxx).L, (d16,PC), (d8,PC,Xn), #<data>
#define EA_ANY "111111111111"        // すべて
#define EA_DATA "1-1111111111"       // An 以外
#define EA_DATA_NOIMM "1-111111111-" // An と #<data> 以外
#define EA_ALT "111111111---"        // 書き換えられるもの
#define EA_DATA_ALT "1-1111111---"   // An 以外で書き換えられるもの
#define EA_MEM_ALT "--1111111---"    // メモリで書き換えられるもの
#define EA_CTRL "--1--111111-"       // 制御
#define EA_TO_MEM "--1-11111---"     // MOVEM レジスタ → メモリ
#define EA_TO_REG "--11-111111-"     // MOVEM メモリ → レジスタ

struct Form {
    const char* name;
    uint16_t mask, value;
    const char* ea; // 下位 6 ビットが実効アドレスのときに使えるモード。nullptr なら実効アドレスなし
};

const Form kForms[] = {
    // 0000: ビット操作、MOVEP、イミディエイト
    {"ORI to CCR", 0xffff, 0x003c, nullptr},
    {"ORI to SR", 0xffff, 0x007c, nullptr},
    {"ORI.B", 0xffc0, 0x0000, EA_DATA_ALT},
    {"ORI.W", 0xffc0, 0x0040, EA_DATA_ALT},
    {"ORI.L", 0xffc0, 0x0080, EA_DATA_ALT},
    {"ANDI to CCR", 0xffff, 0x023c, nullptr},
    {"ANDI to SR", 0xffff, 0x027c, nullptr},
    {"ANDI.B", 0xffc0, 0x0200, EA_DATA_ALT},
    {"ANDI.W", 0xffc0, 0x0240, EA_DATA_ALT},
    {"ANDI.L", 0xffc0, 0x0280, EA_DATA_ALT},
    {"SUBI.B", 0xffc0, 0x0400, EA_DATA_ALT},
    {"SUBI.W", 0xffc0, 0x0440, EA_DATA_ALT},
    {"SUBI.L", 0xffc0, 0x0480, EA_DATA_ALT},
    {"ADDI.B", 0xffc0, 0x0600, EA_DATA_ALT},
    {"ADDI.W", 0xffc0, 0x0640, EA_DATA_ALT},
    {"ADDI.L", 0xffc0, 0x0680, EA_DATA_ALT},
    {"EORI to CCR", 0xffff, 0x0a3c, nullptr},
    {"EORI to SR", 0xffff, 0x0a7c, nullptr},
    {"EORI.B", 0xffc0, 0x0a00, EA_DATA_ALT},
    {"EORI.W", 0xffc0, 0x0a40, EA_DATA_ALT},
    {"EORI.L", 0xffc0, 0x0a80, EA_DATA_ALT},
    {"CMPI.B", 0xffc0, 0x0c00, EA_DATA_ALT}, // PC 相対は 68020 から
    {"CMPI.W", 0xffc0, 0x0c40, EA_DATA_ALT},
    {"CMPI.L", 0xffc0, 0x0c80, EA_DATA_ALT},
    {"BTST #", 0xffc0, 0x0800, EA_DATA_NOIMM},
    {"BCHG #", 0xffc0, 0x0840, EA_DATA_ALT},
    {"BCLR #", 0xffc0, 0x0880, EA_DATA_ALT},
    {"BSET #", 0xffc0, 0x08c0, EA_DATA_ALT},
    {"BTST Dn", 0xf1c0, 0x0100, EA_DATA},
    {"BCHG Dn", 0xf1c0, 0x0140, EA_DATA_ALT},
    {"BCLR Dn", 0xf1c0, 0x0180, EA_DATA_ALT},
    {"BSET Dn", 0xf1c0, 0x01c0, EA_DATA_ALT},
    {"MOVEP.W to Dn", 0xf1f8, 0x0108, nullptr},
    {"MOVEP.L to Dn", 0xf1f8, 0x0148, nullptr},
    {"MOVEP.W to memory", 0xf1f8, 0x0188, nullptr},
    {"MOVEP.L to memory", 0xf1f8, 0x01c8, nullptr},
    // 0001、0010、0011: MOVE (転送先のモードごとに 1 行)
#define MOVE_FORMS(size, line, src)                                       \
    {"MOVE." size " to Dn", 0xf1c0, (line) | 0x000, src},                 \
        {"MOVE." size " to (An)", 0xf1c0, (line) | 0x080, src},           \
        {"MOVE." size " to (An)+", 0xf1c0, (line) | 0x0c0, src},          \
        {"MOVE." size " to -(An)", 0xf1c0, (line) | 0x100, src},          \
        {"MOVE." size " to (d16,An)", 0xf1c0, (line) | 0x140, src},       \
        {"MOVE." size " to (d8,An,Xn)", 0xf1c0, (line) | 0x180, src},     \
        {"MOVE." size " to (xxx).W", 0xffc0, (line) | 0x1c0, src},        \
        {"MOVE." size " to (xxx).L", 0xffc0, (line) | 0x3c0, src}
    MOVE_FORMS("B", 0x1000, EA_DATA), // バイトでは An を転送元にできない
    MOVE_FORMS("L", 0x2000, EA_ANY),
    MOVE_FORMS("W", 0x3000, EA_ANY),
    {"MOVEA.L", 0xf1c0, 0x2040, EA_ANY},
    {"MOVEA.W", 0xf1c0, 0x3040, EA_ANY},
    // 0100: その他
    {"NEGX.B", 0xffc0, 0x4000, EA_DATA_ALT},
    {"NEGX.W", 0xffc0, 0x4040, EA_DATA_ALT},
    {"NEGX.L", 0xffc0, 0x4080, EA_DATA_ALT},
    {"MOVE from SR", 0xffc0, 0x40c0, EA_DATA_ALT},
    {"CLR.B", 0xffc0, 0x4200, EA_DATA_ALT},
    {"CLR.W", 0xffc0, 0x4240, EA_DATA_ALT},
    {"CLR.L", 0xffc0, 0x4280, EA_DATA_ALT},
    {"NEG.B", 0xffc0, 0x4400, EA_DATA_ALT},
    {"NEG.W", 0xffc0, 0x4440, EA_DATA_ALT},
    {"NEG.L", 0xffc0, 0x4480, EA_DATA_ALT},
    {"MOVE to CCR", 0xffc0, 0x44c0, EA_DATA},
    {"NOT.B", 0xffc0, 0x4600, EA_DATA_ALT},
    {"NOT.W", 0xffc0, 0x4640, EA_DATA_ALT},
    {"NOT.L", 0xffc0, 0x4680, EA_DATA_ALT},
    {"MOVE to SR", 0xffc0, 0x46c0, EA_DATA},
    {"NBCD", 0xffc0, 0x4800, EA_DATA_ALT},
    {"SWAP", 0xfff8, 0x4840, nullptr},
    {"PEA", 0xffc0, 0x4840, EA_CTRL},
    {"EXT.W", 0xfff8, 0x4880, nullptr},
    {"EXT.L", 0xfff8, 0x48c0, nullptr},
    {"MOVEM.W to memory", 0xffc0, 0x4880, EA_TO_MEM},
    {"MOVEM.L to memory", 0xffc0, 0x48c0, EA_TO_MEM},
    {"MOVEM.W to registers", 0xffc0, 0x4c80, EA_TO_REG},
    {"MOVEM.L to registers", 0xffc0, 0x4cc0, EA_TO_REG},
    {"TST.B", 0xffc0, 0x4a00, EA_DATA_ALT}, // An、PC 相対、#<data> は 68020 から
    {"TST.W", 0xffc0, 0x4a40, EA_DATA_ALT},
    {"TST.L", 0xffc0, 0x4a80, EA_DATA_ALT},
    {"TAS", 0xffc0, 0x4ac0, EA_DATA_ALT},
    {"LEA", 0xf1c0, 0x41c0, EA_CTRL},
    {"CHK.W", 0xf1c0, 0x4180, EA_DATA},
    {"TRAP", 0xfff0, 0x4e40, nullptr},
    {"LINK", 0xfff8, 0x4e50, nullptr},
    {"UNLK", 0xfff8, 0x4e58, nullptr},
    {"MOVE to USP", 0xfff8, 0x4e60, nullptr},
    {"MOVE from USP", 0xfff8, 0x4e68, nullptr},
    {"RESET", 0xffff, 0x4e70, nullptr},
    {"NOP", 0xffff, 0x4e71, nullptr},
    {"STOP", 0xffff, 0x4e72, nullptr},
    {"RTE", 0xffff, 0x4e73, nullptr},
    {"RTS", 0xffff, 0x4e75, nullptr},
    {"TRAPV", 0xffff, 0x4e76, nullptr},
    {"RTR", 0xffff, 0x4e77, nullptr},
    {"JSR", 0xffc0, 0x4e80, EA_CTRL},
    {"JMP", 0xffc0, 0x4ec0, EA_CTRL},
    // 0101: ADDQ、SUBQ、Scc、DBcc
    {"ADDQ.B", 0xf1c0, 0x5000, EA_DATA_ALT}, // An はワードとロングだけ
    {"ADDQ.W", 0xf1c0, 0x5040, EA_ALT},
    {"ADDQ.L", 0xf1c0, 0x5080, EA_ALT},
    {"SUBQ.B", 0xf1c0, 0x5100, EA_DATA_ALT},
    {"SUBQ.W", 0xf1c0, 0x5140, EA_ALT},
    {"SUBQ.L", 0xf1c0, 0x5180, EA_ALT},
    {"Scc", 0xf0c0, 0x50c0, EA_DATA_ALT},
    {"DBcc", 0xf0f8, 0x50c8, nullptr},
    // 0110、0111
    {"BRA/BSR/Bcc", 0xf000, 0x6000, nullptr},
    {"MOVEQ", 0xf100, 0x7000, nullptr},
    // 1000: OR、DIV、SBCD
    {"OR.B to Dn", 0xf1c0, 0x8000, EA_DATA},
    {"OR.W to Dn", 0xf1c0, 0x8040, EA_DATA},
    {"OR.L to Dn", 0xf1c0, 0x8080, EA_DATA},
    {"OR.B to <ea>", 0xf1c0, 0x8100, EA_MEM_ALT},
    {"OR.W to <ea>", 0xf1c0, 0x8140, EA_MEM_ALT},
    {"OR.L to <ea>", 0xf1c0, 0x8180, EA_MEM_ALT},
    {"DIVU.W", 0xf1c0, 0x80c0, EA_DATA},
    {"DIVS.W", 0xf1c0, 0x81c0, EA_DATA},
    {"SBCD", 0xf1f0, 0x8100, nullptr},
    // 1001: SUB、SUBX
    {"SUB.B to Dn", 0xf1c0, 0x9000, EA_DATA},
    {"SUB.W to Dn", 0xf1c0, 0x9040, EA_ANY},
    {"SUB.L to Dn", 0xf1c0, 0x9080, EA_ANY},
    {"SUB.B to <ea>", 0xf1c0, 0x9100, EA_MEM_ALT},
    {"SUB.W to <ea>", 0xf1c0, 0x9140, EA_MEM_ALT},
    {"SUB.L to <ea>", 0xf1c0, 0x9180, EA_MEM_ALT},
    {"SUBA.W", 0xf1c0, 0x90c0, EA_ANY},
    {"SUBA.L", 0xf1c0, 0x91c0, EA_ANY},
    {"SUBX.B", 0xf1f0, 0x9100, nullptr},
    {"SUBX.W", 0xf1f0, 0x9140, nullptr},
    {"SUBX.L", 0xf1f0, 0x9180, nullptr},
    // 1011: CMP、EOR
    {"CMP.B", 0xf1c0, 0xb000, EA_DATA},
    {"CMP.W", 0xf1c0, 0xb040, EA_ANY},
    {"CMP.L", 0xf1c0, 0xb080, EA_ANY},
    {"CMPA.W", 0xf1c0, 0xb0c0, EA_ANY},
    {"CMPA.L", 0xf1c0, 0xb1c0, EA_ANY},
    {"EOR.B", 0xf1c0, 0xb100, EA_DATA_ALT},
    {"EOR.W", 0xf1c0, 0xb140, EA_DATA_ALT},
    {"EOR.L", 0xf1c0, 0xb180, EA_DATA_ALT},
    {"CMPM.B", 0xf1f8, 0xb108, nullptr},
    {"CMPM.W", 0xf1f8, 0xb148, nullptr},
    {"CMPM.L", 0xf1f8, 0xb188, nullptr},
    // 1100: AND、MUL、ABCD、EXG
    {"AND.B to Dn", 0xf1c0, 0xc000, EA_DATA},
    {"AND.W to Dn", 0xf1c0, 0xc040, EA_DATA},
    {"AND.L to Dn", 0xf1c0, 0xc080, EA_DATA},
    {"AND.B to <ea>", 0xf1c0, 0xc100, EA_MEM_ALT},
    {"AND.W to <ea>", 0xf1c0, 0xc140, EA_MEM_ALT},
    {"AND.L to <ea>", 0xf1c0, 0xc180, EA_MEM_ALT},
    {"MULU.W", 0xf1c0, 0xc0c0, EA_DATA},
    {"MULS.W", 0xf1c0, 0xc1c0, EA_DATA},
    {"ABCD", 0xf1f0, 0xc100, nullptr},
    {"EXG Dx,Dy", 0xf1f8, 0xc140, nullptr},
    {"EXG Ax,Ay", 0xf1f8, 0xc148, nullptr},
    {"EXG Dx,Ay", 0xf1f8, 0xc188, nullptr},
    // 1101: ADD、ADDX
    {"ADD.B to Dn", 0xf1c0, 0xd000, EA_DATA},
    {"ADD.W to Dn", 0xf1c0, 0xd040, EA_ANY},
    {"ADD.L to Dn", 0xf1c0, 0xd080, EA_ANY},
    {"ADD.B to <ea>", 0xf1c0, 0xd100, EA_MEM_ALT},
    {"ADD.W to <ea>", 0xf1c0, 0xd140, EA_MEM_ALT},
    {"ADD.L to <ea>", 0xf1c0, 0xd180, EA_MEM_ALT},
    {"ADDA.W", 0xf1c0, 0xd0c0, EA_ANY},
    {"ADDA.L", 0xf1c0, 0xd1c0, EA_ANY},
    {"ADDX.B", 0xf1f0, 0xd100, nullptr},
    {"ADDX.W", 0xf1f0, 0xd140, nullptr},
    {"ADDX.L", 0xf1f0, 0xd180, nullptr},
    // 1110: シフト、ローテート (メモリは 1 ビット、ワードだけ)
    {"ASR <ea>", 0xffc0, 0xe0c0, EA_MEM_ALT},
    {"ASL <ea>", 0xffc0, 0xe1c0, EA_MEM_ALT},
    {"LSR <ea>", 0xffc0, 0xe2c0, EA_MEM_ALT},
    {"LSL <ea>", 0xffc0, 0xe3c0, EA_MEM_ALT},
    {"ROXR <ea>", 0xffc0, 0xe4c0, EA_MEM_ALT},
    {"ROXL <ea>", 0xffc0, 0xe5c0, EA_MEM_ALT},
    {"ROR <ea>", 0xffc0, 0xe6c0, EA_MEM_ALT},
    {"ROL <ea>", 0xffc0, 0xe7c0, EA_MEM_ALT},
#define SHIFT_FORMS(size, bits)                            \
    {"ASR." size, 0xf1d8, 0xe000 | (bits), nullptr},       \
        {"LSR." size, 0xf1d8, 0xe008 | (bits), nullptr},   \
        {"ROXR." size, 0xf1d8, 0xe010 | (bits), nullptr},  \
        {"ROR." size, 0xf1d8, 0xe018 | (bits), nullptr},   \
        {"ASL." size, 0xf1d8, 0xe100 | (bits), nullptr},   \
        {"LSL." size, 0xf1d8, 0xe108 | (bits), nullptr},   \
        {"ROXL." size, 0xf1d8, 0xe110 | (bits), nullptr},  \
        {"ROL." size, 0xf1d8, 0xe118 | (bits), nullptr}
    SHIFT_FORMS("B", 0x00),
    SHIFT_FORMS("W", 0x40),
    SHIFT_FORMS("L", 0x80),
};

bool eaAllowed(const char* ea, int op) {
    int mode = (op >> 3) & 7, reg = op & 7;
    if (mode == 7 && reg > 4) return false; // 未定義
    return ea[mode < 7 ? mode : 7 + reg] == '1';
}

// op に当てはまる命令形式。なければ nullptr。2 つ以上あれば表の誤り
const Form* findForm(int op) {
    const Form* found = nullptr;
    for (const Form& f : kForms) {
        if ((op & f.mask) != f.value || (f.ea && !eaAllowed(f.ea, op))) continue;
        if (found) {
            printf("  opcode %04x: both %s and %s\n", op, found->name, f.name);
            failures++;
        }
        found = &f;
    }
    return found;
}

class Mem : public m68k::Bus {
public:
    uint8_t m[0x10000];
    uint8_t read8(uint32_t a, int) override { return m[a & 0xffff]; }
    uint16_t read16(uint32_t a, int) override { return (uint16_t)((m[a & 0xffff] << 8) | m[(a + 1) & 0xffff]); }
    void write8(uint32_t a, uint8_t v, int) override { m[a & 0xffff] = v; }
    void write16(uint32_t a, uint16_t v, int) override {
        m[a & 0xffff] = (uint8_t)(v >> 8);
        m[(a + 1) & 0xffff] = (uint8_t)v;
    }
    void w32(uint32_t a, uint32_t v) {
        write16(a, (uint16_t)(v >> 16), 0);
        write16(a + 2, (uint16_t)v, 0);
    }
};

Mem mem;

// 命令でないオペコードを実行する。MC68000 User's Manual の 6 章 (例外処理) と表 8-14 (不当命令は 34 サイクル):
// フレームは SR と、その命令自身の PC の 3 ワード。S = 1、T = 0。命令は実行されないので、T = 1 でもトレース例外は
// 起きない (起きればサイクル数と SSP が変わる)
void checkTrap(m68k::Cpu& cpu, int op, int vector, uint16_t sr) {
    const uint32_t kPc = 0x1000, kSsp = 0x8000, kUsp = 0x7000;
    mem.write16(kPc, (uint16_t)op, 0);
    mem.write16(kPc + 2, 0x1234, 0);
    mem.w32(kSsp - 6, 0xffffffff);
    mem.write16(kSsp - 2, 0xffff, 0);
    m68k::Registers r;
    for (int i = 0; i < 8; i++) r.d[i] = 0x11111110u + (uint32_t)i;
    for (int i = 0; i < 7; i++) r.a[i] = 0x6000u + 0x10u * (uint32_t)i;
    r.usp = kUsp;
    r.ssp = kSsp;
    r.sr = sr;
    r.pc = kPc;
    r.prefetch[0] = (uint16_t)op;
    r.prefetch[1] = 0x1234;
    cpu.setRegisters(r);
    int cycles = cpu.step();
    m68k::Registers a;
    cpu.getRegisters(a);
    CHECK_OP(op, a.pc, 0x4000u + 0x10u * (uint32_t)vector);
    CHECK_OP(op, a.ssp, kSsp - 6);
    CHECK_OP(op, a.usp, kUsp);
    CHECK_OP(op, a.sr, (sr & 0x5fff) | 0x2000);
    CHECK_OP(op, mem.read16(kSsp - 6, 0), sr);
    CHECK_OP(op, mem.read16(kSsp - 4, 0), 0);
    CHECK_OP(op, mem.read16(kSsp - 2, 0), kPc);
    CHECK_OP(op, cycles, 34);
    CHECK_OP(op, memcmp(a.d, r.d, sizeof r.d), 0);
    CHECK_OP(op, memcmp(a.a, r.a, sizeof r.a), 0);
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && strcmp(argv[1], "--list") == 0) {
        int listed = 0;
        for (int op = 0; op < 65536; op++) {
            const Form* f = findForm(op);
            if (!f) continue;
            printf("%04x %s\n", op, f->name);
            listed++;
        }
        return failures || listed != kInstructions ? 1 : 0;
    }

    static m68k::Cpu cpu(&mem);
    for (int v = 2; v < 64; v++) {
        mem.w32((uint32_t)v * 4, 0x4000u + 0x10u * (uint32_t)v);
        mem.write16(0x4000u + 0x10u * (uint32_t)v, 0x4e71, 0);
    }
    const m68k::Cpu::Handler illegal = &m68k::Cpu::thunk<&m68k::Cpu::opIllegal>;
    const m68k::Cpu::Handler lineA = &m68k::Cpu::thunk<&m68k::Cpu::opLineA>;
    const m68k::Cpu::Handler lineF = &m68k::Cpu::thunk<&m68k::Cpu::opLineF>;
    int valid = 0, invalid[3] = {0, 0, 0};
    for (int op = 0; op < 65536; op++) {
        const Form* f = findForm(op);
        m68k::Cpu::Handler h = cpu.table_[op];
        if (f) {
            valid++;
            if (h == illegal || h == lineA || h == lineF) {
                printf("  opcode %04x: %s is not implemented\n", op, f->name);
                failures++;
            }
            continue;
        }
        // ILLEGAL (4AFC) もここに入る (ベクタ 4)
        int line = op >> 12;
        int vector = line == 10 ? 10 : line == 15 ? 11 : 4;
        invalid[line == 10 ? 1 : line == 15 ? 2 : 0]++;
        static const uint16_t kSr[4] = {0x2700, 0x0000, 0xa71f, 0x8015};
        for (uint16_t sr : kSr) checkTrap(cpu, op, vector, sr);
    }
    // README とカバレッジの分母にある数。ライン A とライン F は 4,096 個ずつ
    CHECK_OP(0, valid, kInstructions);
    CHECK_OP(0xa000, invalid[1], 4096);
    CHECK_OP(0xf000, invalid[2], 4096);
    printf("instructions: %d, illegal: %d, line A: %d, line F: %d\n", valid, invalid[0], invalid[1], invalid[2]);
    printf("%s (%d failures)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
