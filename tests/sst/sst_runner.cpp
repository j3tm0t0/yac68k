// SingleStepTests/m68000 (https://github.com/SingleStepTests/m68000) のテストを実行して、ファイルごとの合格数を数える。
// データはリポジトリに含めない。tests/sst/fetch.sh で固定したコミットを取ってくる (README の Tests)。
//
// 入力は v1/*.json.bin をそのまま読む (形式はデータのリポジトリの decode.py と同じ。JSON への変換は要らない)。
// 各テストで比べるもの: D0-D7、A0-A6、USP、SSP、SR、PC、プリフェッチの 2 語、final の RAM、全体のサイクル数 (length)。
// final の RAM にないアドレスに CPU が書いたら不合格にする。
// 個々のバスアクセスの順序とタイミングは比べない。
// 初期状態で T ビットが立っているテストは除く (データは命令のあとのトレース例外を含まないが、step() は含める)。
//
// 使い方:
//   yac68k_sst_runner [options] <v1 ディレクトリ | .json.bin ファイル>...
//   --baseline FILE        ファイルごとの合格数を FILE と比べ、下回るか、比べた件数が違えば失敗 (終了コード 1)
//   --write-baseline FILE  今回の結果で FILE を書く (ディレクトリ全体を実行したときに使う)
//   --fails N              ファイルごとに最初の N 件の不合格の差分を表示する (既定 0)
//   --quiet                ファイルごとの行を出さず、合計とベースラインとの差だけ出す
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <string>
#include <vector>

#include "yac68k/m68k.h"

namespace {

// v1 のファイル数。tests/sst/fetch.sh の SST_FILES と同じにする
const size_t SST_FILES = 127;

// ---- .json.bin の読み込み ----

struct RamWord {
    uint32_t addr;
    uint16_t data;
};

struct State {
    uint32_t d[8];
    uint32_t a[7];
    uint32_t usp, ssp, sr, pc;
    uint32_t prefetch[2];
    std::vector<RamWord> ram;
};

struct Test {
    std::string name;
    State initial, final;
    uint32_t length; // 全体のサイクル数
    bool addressError; // "re" / "we" のバスサイクル (アドレスエラー) を含む
};

class Reader {
public:
    explicit Reader(const std::vector<uint8_t>& b) : buf_(b) {}
    bool ok() const { return ok_; }
    size_t pos() const { return pos_; }
    uint32_t u32() {
        if (!need(4)) return 0;
        uint32_t v = (uint32_t)buf_[pos_] | ((uint32_t)buf_[pos_ + 1] << 8) | ((uint32_t)buf_[pos_ + 2] << 16) |
                     ((uint32_t)buf_[pos_ + 3] << 24);
        pos_ += 4;
        return v;
    }
    uint16_t u16() {
        if (!need(2)) return 0;
        uint16_t v = (uint16_t)(buf_[pos_] | (buf_[pos_ + 1] << 8));
        pos_ += 2;
        return v;
    }
    uint8_t u8() {
        if (!need(1)) return 0;
        return buf_[pos_++];
    }
    std::string str(uint32_t n) {
        if (!need(n)) return std::string();
        std::string s((const char*)&buf_[pos_], n);
        pos_ += n;
        return s;
    }
    void skip(uint32_t n) {
        if (need(n)) pos_ += n;
    }
    void magic(uint32_t want) {
        if (u32() != want) ok_ = false;
    }
    void fail() { ok_ = false; }
    // 各レコードの先頭にある、ヘッダを含むバイト数。end() で実際に読んだ長さと比べる
    size_t begin() {
        size_t start = pos_;
        len_ = u32();
        return start;
    }
    void end(size_t start, uint32_t len) {
        if (pos_ - start != len) ok_ = false;
    }
    uint32_t len() const { return len_; }

private:
    bool need(size_t n) {
        if (!ok_ || buf_.size() - pos_ < n) {
            ok_ = false;
            return false;
        }
        return true;
    }
    const std::vector<uint8_t>& buf_;
    size_t pos_ = 0;
    uint32_t len_ = 0;
    bool ok_ = true;
};

void readState(Reader& r, State& s) {
    size_t start = r.begin();
    uint32_t len = r.len();
    r.magic(0x01234567);
    for (int i = 0; i < 8; i++) s.d[i] = r.u32();
    for (int i = 0; i < 7; i++) s.a[i] = r.u32();
    s.usp = r.u32();
    s.ssp = r.u32();
    s.sr = r.u32();
    s.pc = r.u32();
    s.prefetch[0] = r.u32();
    s.prefetch[1] = r.u32();
    uint32_t n = r.u32();
    s.ram.clear();
    for (uint32_t i = 0; i < n && r.ok(); i++) {
        RamWord w;
        w.addr = r.u32();
        w.data = r.u16();
        s.ram.push_back(w);
    }
    r.end(start, len);
}

void readTest(Reader& r, Test& t) {
    size_t testStart = r.begin();
    uint32_t testLen = r.len();
    r.magic(0xABC12367);
    size_t start = r.begin();
    uint32_t len = r.len();
    r.magic(0x89ABCDEF);
    t.name = r.str(r.u32());
    r.end(start, len);
    readState(r, t.initial);
    readState(r, t.final);
    start = r.begin();
    len = r.len();
    r.magic(0x456789AB);
    t.length = r.u32();
    uint32_t n = r.u32();
    t.addressError = false;
    for (uint32_t i = 0; i < n && r.ok(); i++) {
        uint8_t kind = r.u8();
        r.u32(); // サイクル数
        if (kind == 0) continue; // idle
        r.skip(20); // fc、アドレス、データ、UDS、LDS
        if (kind == 4 || kind == 5) t.addressError = true;
        else if (kind > 3) r.fail(); // 知らない種類
    }
    r.end(start, len);
    r.end(testStart, testLen);
}

bool readFile(const std::string& path, std::vector<uint8_t>& out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    out.clear();
    uint8_t chunk[1 << 16];
    size_t n;
    while ((n = fread(chunk, 1, sizeof chunk, f)) > 0) out.insert(out.end(), chunk, chunk + n);
    bool ok = !ferror(f);
    fclose(f);
    return ok;
}

// ---- メモリ ----

// 16 MB の平らなメモリ。テストごとに全体を消すと遅いので、書いたアドレスを覚えておいて、そこだけ 0 に戻す。
// CPU が書いたアドレスは cpuWrites() で返す (final の RAM にないアドレスへの書き込みを不合格にするため)
class Mem : public m68k::Bus {
public:
    Mem() : m_(new uint8_t[1 << 24]()) {}
    ~Mem() { delete[] m_; }
    uint8_t read8(uint32_t a, int) override { return m_[a & 0xffffff]; }
    uint16_t read16(uint32_t a, int) override {
        a &= 0xffffff;
        return (uint16_t)((m_[a] << 8) | m_[(a + 1) & 0xffffff]);
    }
    void write8(uint32_t a, uint8_t v, int) override { poke(a, v); }
    void write16(uint32_t a, uint16_t v, int) override {
        poke(a, (uint8_t)(v >> 8));
        poke(a + 1, (uint8_t)v);
    }
    // ここまでの書き込みを初期状態とし、以降を CPU の書き込みとして数える
    void markInitial() { initial_ = touched_.size(); }
    size_t cpuWrites() const { return touched_.size() - initial_; }
    uint32_t cpuWrite(size_t i) const { return touched_[initial_ + i]; }
    uint8_t peek(uint32_t a) const { return m_[a & 0xffffff]; }
    void poke(uint32_t a, uint8_t v) {
        a &= 0xffffff;
        m_[a] = v;
        touched_.push_back(a);
    }
    void clear() {
        for (uint32_t a : touched_) m_[a] = 0;
        touched_.clear();
        initial_ = 0;
    }

private:
    uint8_t* m_;
    std::vector<uint32_t> touched_;
    size_t initial_ = 0;
};

// ---- 1 件の実行と比較 ----

struct Diff {
    char text[2048];
    size_t len = 0;
    void add(const char* what, uint32_t got, uint32_t want) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    %s: got %08x, want %08x\n", what, got, want);
    }
    void addCycles(uint32_t got, uint32_t want) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    cycles: got %u, want %u\n", got, want);
    }
    void addWrite(uint32_t addr, uint8_t v) {
        if (len >= sizeof text - 96) return;
        len += (size_t)snprintf(text + len, sizeof text - len, "    wrote %02x to %06x (not in the final RAM)\n", v,
                                addr);
    }
};

// 合格なら true。diff があれば違いを書く
bool runTest(m68k::Cpu& cpu, Mem& mem, const Test& t, Diff* diff) {
    mem.clear();
    for (const RamWord& w : t.initial.ram) {
        mem.poke(w.addr, (uint8_t)(w.data >> 8));
        mem.poke(w.addr | 1, (uint8_t)w.data);
    }
    mem.markInitial();
    m68k::Registers r;
    memset(&r, 0, sizeof r);
    for (int i = 0; i < 8; i++) r.d[i] = t.initial.d[i];
    for (int i = 0; i < 7; i++) r.a[i] = t.initial.a[i];
    r.usp = t.initial.usp;
    r.ssp = t.initial.ssp;
    r.sr = (uint16_t)t.initial.sr;
    // データの PC は次にプリフェッチするアドレス (MAME の m_au) で、実行する命令の 4 バイト先
    r.pc = t.initial.pc - 4;
    r.prefetch[0] = (uint16_t)t.initial.prefetch[0];
    r.prefetch[1] = (uint16_t)t.initial.prefetch[1];
    cpu.setRegisters(r);
    cpu.setIPL(0);
    uint32_t cycles = (uint32_t)cpu.step();
    cpu.getRegisters(r);

    bool pass = true;
    auto cmp = [&](const char* what, uint32_t got, uint32_t want) {
        if (got == want) return;
        pass = false;
        if (diff) diff->add(what, got, want);
    };
    static const char* const dn[8] = {"d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"};
    static const char* const an[7] = {"a0", "a1", "a2", "a3", "a4", "a5", "a6"};
    for (int i = 0; i < 8; i++) cmp(dn[i], r.d[i], t.final.d[i]);
    for (int i = 0; i < 7; i++) cmp(an[i], r.a[i], t.final.a[i]);
    cmp("usp", r.usp, t.final.usp);
    cmp("ssp", r.ssp, t.final.ssp);
    cmp("sr", r.sr, t.final.sr);
    cmp("pc", r.pc + 4, t.final.pc);
    cmp("prefetch[0]", r.prefetch[0], t.final.prefetch[0]);
    cmp("prefetch[1]", r.prefetch[1], t.final.prefetch[1]);
    for (const RamWord& w : t.final.ram) {
        uint32_t got = (uint32_t)((mem.peek(w.addr) << 8) | mem.peek(w.addr | 1));
        char what[32];
        snprintf(what, sizeof what, "ram[%06x]", w.addr & 0xffffff);
        cmp(what, got, w.data);
    }
    // final の RAM にないアドレスへの書き込み (データでは書かれていない)
    for (size_t i = 0; i < mem.cpuWrites(); i++) {
        uint32_t a = mem.cpuWrite(i);
        bool listed = false;
        for (const RamWord& w : t.final.ram)
            if ((w.addr & 0xfffffe) == (a & 0xfffffe)) listed = true;
        if (!listed) {
            pass = false;
            if (diff) diff->addWrite(a, mem.peek(a));
        }
    }
    if (cycles != t.length) {
        pass = false;
        if (diff) diff->addCycles(cycles, t.length);
    }
    return pass;
}

// ---- ファイルごとの集計 ----

struct FileResult {
    std::string name; // "ABCD" など (.json.bin を除いたもの)
    uint32_t tests = 0, traced = 0, compared = 0, pass = 0;
    uint32_t addrErr = 0, addrErrPass = 0;
    bool error = false;
};

std::string baseName(const std::string& path) {
    size_t slash = path.find_last_of('/');
    std::string n = slash == std::string::npos ? path : path.substr(slash + 1);
    const std::string suffix = ".json.bin";
    if (n.size() > suffix.size() && n.compare(n.size() - suffix.size(), suffix.size(), suffix) == 0)
        n.resize(n.size() - suffix.size());
    return n;
}

FileResult runFile(m68k::Cpu& cpu, Mem& mem, const std::string& path, int showFails) {
    FileResult res;
    res.name = baseName(path);
    std::vector<uint8_t> buf;
    if (!readFile(path, buf)) {
        fprintf(stderr, "%s: cannot read\n", path.c_str());
        res.error = true;
        return res;
    }
    Reader r(buf);
    r.magic(0x1A3F5D71);
    uint32_t n = r.u32();
    if (!r.ok() || n == 0) {
        fprintf(stderr, "%s: not a SingleStepTests .json.bin file\n", path.c_str());
        res.error = true;
        return res;
    }
    Test t;
    int shown = 0;
    for (uint32_t i = 0; i < n; i++) {
        readTest(r, t);
        if (!r.ok()) {
            fprintf(stderr, "%s: bad data in test %u\n", path.c_str(), i);
            res.error = true;
            return res;
        }
        res.tests++;
        if (t.initial.sr & 0x8000) {
            res.traced++;
            continue;
        }
        res.compared++;
        if (t.addressError) res.addrErr++;
        Diff d;
        bool pass = runTest(cpu, mem, t, shown < showFails ? &d : nullptr);
        if (pass) {
            res.pass++;
            if (t.addressError) res.addrErrPass++;
        } else if (shown < showFails) {
            shown++;
            printf("  FAIL %s: %s%s\n%.*s", res.name.c_str(), t.name.c_str(),
                   t.addressError ? " (address error)" : "", (int)d.len, d.text);
        }
    }
    if (r.pos() != buf.size()) {
        fprintf(stderr, "%s: %zu bytes after the last test\n", path.c_str(), buf.size() - r.pos());
        res.error = true;
    }
    return res;
}

// ---- ベースライン ----

// 1 行 = 1 ファイル: <file> <pass> <compared> <addr-err pass> <addr-err compared>
// アドレスエラーのあるテストとないテストの合格数を別々に比べる (片方が増えて片方が減ったのを見逃さないため)
struct BaselineEntry {
    std::string name;
    uint32_t pass, compared, aePass, aeCompared;
    bool seen;
};

// 空白に続く 10 進の数 (9 桁まで) を読み、p を進める
bool parseCount(char*& p, uint32_t& v) {
    if (*p != ' ' && *p != '\t') return false;
    while (*p == ' ' || *p == '\t') p++;
    int digits = 0;
    v = 0;
    while (*p >= '0' && *p <= '9' && digits < 10) v = v * 10 + (uint32_t)(*p++ - '0'), digits++;
    return digits > 0 && digits <= 9;
}

bool readBaseline(const std::string& path, std::vector<BaselineEntry>& out) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) {
        fprintf(stderr, "%s: cannot read\n", path.c_str());
        return false;
    }
    char line[512];
    int lineNo = 0;
    bool ok = true;
    while (fgets(line, sizeof line, f)) {
        lineNo++;
        if (!strchr(line, '\n') && !feof(f)) {
            fprintf(stderr, "%s:%d: line too long\n", path.c_str(), lineNo);
            ok = false;
            break;
        }
        char* p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '#' || *p == '\n' || *p == '\r' || *p == 0) continue;
        char name[256];
        uint32_t v[4] = {0, 0, 0, 0};
        int nameLen = 0;
        bool good = sscanf(p, "%255s%n", name, &nameLen) == 1;
        p += nameLen;
        for (int i = 0; i < 4 && good; i++) good = parseCount(p, v[i]);
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        const uint32_t pass = v[0], compared = v[1], aePass = v[2], aeCompared = v[3];
        if (!good || *p != 0 || pass > compared || aePass > aeCompared || aePass > pass || aeCompared > compared ||
            pass - aePass > compared - aeCompared) {
            fprintf(stderr, "%s:%d: expected \"<file> <pass> <compared> <addr-err pass> <addr-err compared>\"\n",
                    path.c_str(), lineNo);
            ok = false;
            continue;
        }
        for (const BaselineEntry& e : out)
            if (e.name == name) {
                fprintf(stderr, "%s:%d: %s appears twice\n", path.c_str(), lineNo, name);
                ok = false;
            }
        out.push_back(BaselineEntry{name, pass, compared, aePass, aeCompared, false});
    }
    if (ferror(f)) {
        fprintf(stderr, "%s: read error\n", path.c_str());
        ok = false;
    }
    fclose(f);
    return ok;
}

// 一時ファイルに書いてから置き換える (途中で失敗しても元のベースラインは残る)
bool writeBaseline(const std::string& path, const std::vector<FileResult>& results) {
    std::string tmp = path + ".XXXXXX";
    int fd = mkstemp(&tmp[0]);
    if (fd >= 0) fchmod(fd, 0644); // mkstemp は 0600 で作る
    FILE* f = fd < 0 ? nullptr : fdopen(fd, "w");
    if (!f) {
        if (fd >= 0) close(fd);
        fprintf(stderr, "%s: cannot write\n", tmp.c_str());
        if (fd >= 0) remove(tmp.c_str());
        return false;
    }
    fprintf(f,
            "# Pass counts of yac68k against SingleStepTests/m68000 (commit in tests/sst/fetch.sh), one line per file:\n"
            "# <file> <pass> <compared> <pass with an address error> <compared with an address error>.\n"
            "# The sst test fails when the pass count of the tests with or without an address error drops below\n"
            "# this, or a compared count differs. Regenerate it with yac68k_sst_runner --write-baseline (README, Tests).\n");
    for (const FileResult& r : results)
        fprintf(f, "%s %u %u %u %u\n", r.name.c_str(), r.pass, r.compared, r.addrErrPass, r.addrErr);
    bool ok = !ferror(f);
    ok = fclose(f) == 0 && ok;
    if (ok && rename(tmp.c_str(), path.c_str()) != 0) ok = false;
    if (!ok) {
        fprintf(stderr, "%s: write failed\n", path.c_str());
        remove(tmp.c_str());
    }
    return ok;
}

bool isDir(const std::string& path) {
    DIR* d = opendir(path.c_str());
    if (!d) return false;
    closedir(d);
    return true;
}

bool listDir(const std::string& dir, std::vector<std::string>& out) {
    DIR* d = opendir(dir.c_str());
    if (!d) return false;
    std::vector<std::string> names;
    while (struct dirent* e = readdir(d)) {
        std::string n = e->d_name;
        if (n.size() > 9 && n.compare(n.size() - 9, 9, ".json.bin") == 0) names.push_back(n);
    }
    closedir(d);
    std::sort(names.begin(), names.end());
    for (const std::string& n : names) out.push_back(dir + "/" + n);
    return true;
}

double percent(uint32_t a, uint32_t b) { return b ? 100.0 * a / b : 0.0; }

int usage() {
    fprintf(stderr,
            "usage: yac68k_sst_runner [--baseline FILE] [--write-baseline FILE] [--fails N] [--quiet]\n"
            "                         <v1 directory | file.json.bin>...\n");
    return 2;
}

} // namespace

int main(int argc, char** argv) {
    std::string baselinePath, writePath;
    int showFails = 0;
    bool quiet = false;
    int dirs = 0, plainFiles = 0;
    std::vector<std::string> files;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--baseline" && i + 1 < argc) baselinePath = argv[++i];
        else if (a == "--write-baseline" && i + 1 < argc) writePath = argv[++i];
        else if (a == "--fails" && i + 1 < argc) showFails = atoi(argv[++i]);
        else if (a == "--quiet") quiet = true;
        else if (!a.empty() && a[0] == '-') return usage();
        else if (isDir(a)) {
            dirs++;
            size_t before = files.size();
            listDir(a, files);
            if (files.size() == before) {
                fprintf(stderr, "%s: no .json.bin files\n", a.c_str());
                return 2;
            }
        } else {
            plainFiles++;
            files.push_back(a);
        }
    }
    if (files.empty()) return usage();
    for (size_t i = 0; i < files.size(); i++)
        for (size_t j = i + 1; j < files.size(); j++)
            if (baseName(files[i]) == baseName(files[j])) {
                fprintf(stderr, "%s and %s: the same test file twice\n", files[i].c_str(), files[j].c_str());
                return 2;
            }
    // ディレクトリ 1 つだけを実行したとき (fetch.sh がファイル数を確かめた v1 全体)
    const bool wholeDir = dirs == 1 && plainFiles == 0;
    if (!writePath.empty() && (!wholeDir || files.size() != SST_FILES)) {
        // 一部のファイルだけで書くと、ほかのファイルの行が消える
        fprintf(stderr, "--write-baseline needs exactly one argument, the whole v1 directory (%zu files, found %zu)\n",
                SST_FILES, files.size());
        return 2;
    }

    std::vector<BaselineEntry> baseline;
    if (!baselinePath.empty() && !readBaseline(baselinePath, baseline)) return 2;
    if (!writePath.empty()) {
        // 既存のベースラインがあれば、同じファイル名の組でなければ書かない (別のデータで上書きしないため)。
        // データのコミットを変えたときは、先にベースラインを消す
        FILE* exists = fopen(writePath.c_str(), "rb");
        if (exists) {
            fclose(exists);
            std::vector<BaselineEntry> old;
            if (!readBaseline(writePath, old)) return 2;
            bool same = old.size() == files.size();
            for (const std::string& path : files) {
                bool found = false;
                for (const BaselineEntry& e : old)
                    if (e.name == baseName(path)) found = true;
                same = same && found;
            }
            if (!same) {
                fprintf(stderr, "%s: the files differ from the existing baseline; remove it first to start a new one\n",
                        writePath.c_str());
                return 2;
            }
        }
    }

    static Mem mem;
    m68k::Cpu cpu(&mem);
    std::vector<FileResult> results;
    bool error = false;
    FileResult total;
    if (!quiet) printf("%-13s %7s %7s %8s %7s %8s %8s\n", "file", "tests", "T-bit", "compared", "pass", "addr-err",
                       "baseline");
    bool regress = false;
    for (const std::string& path : files) {
        FileResult r = runFile(cpu, mem, path, showFails);
        error |= r.error;
        results.push_back(r);
        total.tests += r.tests;
        total.traced += r.traced;
        total.compared += r.compared;
        total.pass += r.pass;
        total.addrErr += r.addrErr;
        total.addrErrPass += r.addrErrPass;

        char base[32] = "-";
        if (!baselinePath.empty()) {
            BaselineEntry* b = nullptr;
            for (BaselineEntry& e : baseline)
                if (e.name == r.name) b = &e;
            if (!b) {
                printf("REGRESSION %s: not in the baseline\n", r.name.c_str());
                regress = true;
            } else {
                b->seen = true;
                snprintf(base, sizeof base, "%u", b->pass);
                uint32_t noAePass = r.pass - r.addrErrPass, bNoAePass = b->pass - b->aePass;
                if (r.compared != b->compared || r.addrErr != b->aeCompared) {
                    printf("REGRESSION %s: compared %u tests (%u with an address error), the baseline has %u (%u)\n",
                           r.name.c_str(), r.compared, r.addrErr, b->compared, b->aeCompared);
                    regress = true;
                } else if (noAePass < bNoAePass || r.addrErrPass < b->aePass) {
                    printf("REGRESSION %s: %u pass without and %u with an address error, the baseline has %u and %u\n",
                           r.name.c_str(), noAePass, r.addrErrPass, bNoAePass, b->aePass);
                    regress = true;
                } else if (noAePass > bNoAePass || r.addrErrPass > b->aePass) {
                    printf("IMPROVED %s: %u pass without and %u with an address error, the baseline has %u and %u "
                           "(update the baseline)\n",
                           r.name.c_str(), noAePass, r.addrErrPass, bNoAePass, b->aePass);
                }
            }
        }
        if (!quiet)
            printf("%-13s %7u %7u %8u %7u %8u %8s\n", r.name.c_str(), r.tests, r.traced, r.compared, r.pass,
                   r.addrErr, base);
    }
    if (!baselinePath.empty()) {
        // ディレクトリ全体を実行したときは、ベースラインにあって実行しなかったファイルも失敗にする
        if (wholeDir)
            for (const BaselineEntry& e : baseline)
                if (!e.seen) {
                    printf("REGRESSION %s: in the baseline but not run\n", e.name.c_str());
                    regress = true;
                }
    }

    uint32_t noAe = total.compared - total.addrErr, noAePass = total.pass - total.addrErrPass;
    printf("\nfiles: %zu, tests: %u, excluded (T bit set): %u\n", results.size(), total.tests, total.traced);
    printf("compared: %u, pass: %u (%.1f%%)\n", total.compared, total.pass, percent(total.pass, total.compared));
    printf("  with an address error: %u, pass: %u (%.1f%%)\n", total.addrErr, total.addrErrPass,
           percent(total.addrErrPass, total.addrErr));
    printf("  without an address error: %u, pass: %u (%.1f%%)\n", noAe, noAePass, percent(noAePass, noAe));

    if (!writePath.empty() && !error && !writeBaseline(writePath, results)) error = true;
    if (error) return 2;
    if (regress) {
        printf("FAILED: below the baseline (%s)\n", baselinePath.c_str());
        return 1;
    }
    if (!baselinePath.empty()) printf("OK: no file below the baseline\n");
    return 0;
}
