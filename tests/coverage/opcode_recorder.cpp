// どのオペコードが実行されたかを記録する (カバレッジ用のビルドだけでテストにリンクする。YAC68K_COVERAGE)。
// コアもテストも変更せずに、オペコードの表 (Cpu::handlers_) の全項目を記録用の関数に置き換える。
// 終了時に環境変数 YAC68K_OPCODE_DIR のディレクトリへ <pid>.ops を書く。中身は 65,536 文字で、
//   0: 実行されていない
//   1: 始まったが、バスエラー、アドレスエラー、特権違反で実行されなかった
//   2: 最後まで実行された。8 ビットの変位が奇数の BRA と BSR は必ずアドレスエラーで終わるので、A7 が偶数で始まったら
//      (BSR のスタックへの書き込みがアドレスエラーにならず、分岐まで進むなら) 2 とする
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "yac68k/m68k.h"

namespace {

m68k::Cpu::Handler original[65536];
char seen[65536];

void record(m68k::Cpu* cpu, uint16_t op) {
    if (seen[op] == '0') seen[op] = '1';
    if ((op & 0xfe01) == 0x6001 && !(cpu->a_[7] & 1)) seen[op] = '2';
    original[op](cpu, op); // グループ 0 の例外では longjmp で抜けて、ここに戻らない
    if (!cpu->noTrace_) seen[op] = '2'; // 特権違反 (と不当命令) はトレースを止める印を付けて戻る
}

void dump() {
    const char* dir = getenv("YAC68K_OPCODE_DIR");
    if (!dir) return;
    char path[1024];
    snprintf(path, sizeof path, "%s/%ld.ops", dir, (long)getpid());
    FILE* f = fopen(path, "wb");
    if (!f || fwrite(seen, 1, sizeof seen, f) != sizeof seen || fclose(f) != 0) {
        fprintf(stderr, "%s: cannot write\n", path);
        _exit(1);
    }
}

class NoBus : public m68k::Bus {
    uint8_t read8(uint32_t, int) override { return 0; }
    uint16_t read16(uint32_t, int) override { return 0; }
    void write8(uint32_t, uint8_t, int) override {}
    void write16(uint32_t, uint16_t, int) override {}
};

struct Recorder {
    Recorder() {
        static NoBus bus;
        static m68k::Cpu cpu(&bus); // 表は最初の Cpu が作る
        for (int op = 0; op < 65536; op++) {
            original[op] = m68k::Cpu::handlers_[m68k::Cpu::index_[op]];
            seen[op] = '0';
        }
        // record() gets the opcode, so every handler of the table can be replaced by it
        for (int i = 0; i < m68k::Cpu::handlerCount_; i++) m68k::Cpu::handlers_[i] = record;
        atexit(dump);
    }
} recorder;

} // namespace
