// Checks of timing_tables.h, the copy of the timing tables of the MC68030 User's Manual, without the core:
//
// - what neighbouring rows must have in common. The exceptions are listed here: each looks like a misprint of the
//   manual or is a special case. All were read again on the pages, and the tables have them as printed
// - the worked examples of 11-12 to 11-23 with these rows: overlap, data cache hits, wait states
// - the times of table searches on 11-57 against the rules of 11-54 to 11-56
//
// Not found by these rules, as printed, and unclear:
// - "ADD.W EA,An" is ADDA.W (11-40); "PMOVE (from TC)" and MMUSR have a head of 2, the other PMOVEs have none (11-60)
// - "MOVE EA,CCR" has the mark for the calculate table, "MOVE EA,SR" that for the fetch table (11-39). Both read the
//   operand, and neither row counts the read
// - there is no row for MOVE EA,([d16,An]) (11-37), and in the MMU table none for ([d16,B],I,d32) (11-58)
// - "DBcc (cc = True)" has 8(0/1/0) without the cache, the other branches of 8 clocks have two prefetches (11-48)
// - the example on 11-12 calls 4 clocks SUBA.L Rn,An, which is the row of SUBA.W (11-40)
// - the example on 11-22 writes ([A1]) for the ([A2]) of 11-21, and one read for the two of the row ([B]) (11-27)
#include <stdio.h>
#include <string.h>

#include <string>

#include "timing_tables.h"

namespace {

using namespace m68030;

int failures = 0, checks = 0;

void check(const char* name, const char* what, int got, int want) {
    checks++;
    if (got == want) return;
    if (++failures <= 60) printf("  %s: %s: got %d, want %d\n", name, what, got, want);
}

struct Table {
    const char* name;
    const Row* rows;
    int count;
};
#define TABLE(t) {#t, t, (int)(sizeof t / sizeof t[0])}
const Table kTables[] = {TABLE(FETCH), TABLE(FETCH_IMM), TABLE(CALC), TABLE(CALC_IMM), TABLE(JUMP), TABLE(CALC_MMU),
                         TABLE(ROWS)};
#undef TABLE
enum { kFetch, kFetchImm, kCalc, kCalcImm, kJump, kMmu, kRows };

const Row* find(int table, const std::string& name) {
    const Table& t = kTables[table];
    for (int i = 0; i < t.count; i++) {
        if (name == t.rows[i].name) return &t.rows[i];
    }
    return nullptr;
}

// --- Rules between rows

struct Exception {
    const char* rule;
    int table;
    const char* row;
};
const Exception kExceptions[] = {
    // Probably misprints
    {"reads and writes", kCalc, "([B],I,d32)"},               // 11-31: CC (2/0/0), no-cache case (1/2/0)
    {"index", kCalc, "([B],I,d32)"},
    {"fetch and calculate", kCalc, "([B],I,d32)"},
    {"reads and writes", kCalcImm, "#<data>.L,([B],I,d16)"},  // 11-34: CC (2/0/0), no-cache case (1/2/0)
    {"index", kCalcImm, "#<data>.L,([B],I,d16)"},
    {"long immediate", kCalcImm, "#<data>.L,([B],I,d16)"},
    {"long immediate", kCalcImm, "#<data>.L,([d16,An]) or ([d16,PC])"}, // 11-33: one prefetch, two for .W
    {"long immediate", kCalcImm, "#<data>.L,([d16,An],Xn) or ([d16,PC],Xn)"},
    {"index", kCalcImm, "#<data>.W,([d16,An],Xn,d32) or ([d16,PC],Xn,d32)"}, // 11-33: 15, without Xn 16
    {"long immediate", kCalcImm, "#<data>.L,([d16,An],d32) or ([d16,PC],d32)"},
    {"index", kMmu, "([d16,An],Xn,d16)"},                     // 11-58: head 4, without Xn 2
    {"unique", kJump, "([B],d32)"},                           // 11-36: twice, with the same times
    {"faster without the cache", kRows, "RTE (Short Fault)"}, // 11-51: 36(10/0/0) and 26(10/2/0)
    {"write", kRows, "ROXd Mem by 1"},                        // 11-45: (0/0/0)
    // 11-29: a head of 10 and 12, although (d32,B) without an immediate operand has 4
    {"word immediate", kFetchImm, "#<data>.W,(d32,B)"},
    // Special cases: the operand is read while the immediate one is still on its way
    {"long immediate", kFetchImm, "#<data>.L,(An)"},
    {"long immediate", kFetchImm, "#<data>.L,-(An)"},
    {"long immediate", kFetchImm, "#<data>.L,(d16,An)"},
    {"long immediate", kCalcImm, "#<data>.L,(d16,An)"}, // 11-33: 7 clocks without the cache, the word operand has 4
};
bool used[sizeof kExceptions / sizeof kExceptions[0]];

// holds: the row obeys the rule. It must, unless it is an exception, and then it must not
void rule(const char* name, int table, const Row& r, bool holds) {
    bool exception = false;
    for (size_t i = 0; i < sizeof used; i++) {
        const Exception& e = kExceptions[i];
        if (e.table != table || strcmp(e.rule, name) || strcmp(e.row, r.name)) continue;
        used[i] = exception = true;
    }
    char what[120];
    snprintf(what, sizeof what, "%s, %s", kTables[table].name, name);
    check(r.name, what, holds, !exception);
}

bool same(const Time& a, const Time& b) {
    return a.clocks == b.clocks && a.reads == b.reads && a.prefetches == b.prefetches && a.writes == b.writes;
}

std::string without(std::string s, const char* what) {
    for (size_t at; (at = s.find(what)) != std::string::npos;) s.erase(at, strlen(what));
    return s;
}

void testRules() {
    for (int t = 0; t <= kRows; t++) {
        for (int i = 0; i < kTables[t].count; i++) {
            const Row& r = kTables[t].rows[i];
            const Time &c = r.cache, &n = r.noCache;
            rule("no prefetch with the cache", t, r, c.prefetches == 0);
            rule("reads and writes", t, r, c.reads == n.reads && c.writes == n.writes);
            rule("faster without the cache", t, r, c.clocks <= n.clocks);
            rule("head and tail", t, r, r.head <= c.clocks && r.tail <= c.clocks);
            if (find(t, r.name) != &r) rule("unique", t, r, false);

            // An index after the indirection costs nothing
            const std::string name = r.name;
            const std::string plain = without(name, name.find("],Xn") != std::string::npos ? ",Xn" : ",I");
            const Row* p = plain != name ? find(t, plain) : nullptr;
            if (p) {
                rule("index", t, r, r.head == p->head && r.opHead == p->opHead && r.tail == p->tail &&
                     same(c, p->cache) && same(n, p->noCache));
            } else if (plain != name && t != kRows) { // MOVE EA,([d16,An]) is missing
                rule("index has a row without", t, r, false);
            }

            // An immediate operand of two words takes 2 clocks and at most one prefetch more than one of a word
            const size_t at = name.find("#<data>.L,");
            if (at != std::string::npos && (t == kFetchImm || t == kCalcImm)) {
                std::string word = name;
                word[at + 8] = 'W';
                const Row* w = find(t, word);
                const int more = w ? n.prefetches - w->noCache.prefetches : 0;
                rule("long immediate", t, r, w && r.head == w->head + 2 && r.opHead == w->opHead && r.tail == w->tail &&
                     c.clocks == w->cache.clocks + 2 && c.reads == w->cache.reads &&
                     n.clocks == w->noCache.clocks + 2 && more >= 0 && more <= 1);
            }
            // One of a word: 2 clocks more than none, in the full formats
            if ((t == kFetchImm || t == kCalcImm) && name.find("#<data>.W,") != std::string::npos) {
                const Row* e = find(t == kFetchImm ? kFetch : kCalc, without(name, "#<data>.W,"));
                const bool full = name.find('B') != std::string::npos || name.find('[') != std::string::npos ||
                                  name.find("full") == 0;
                if (full) {
                    rule("word immediate", t, r, e && r.head == e->head + 2 && r.opHead == e->opHead &&
                         r.tail == e->tail && c.clocks == e->cache.clocks + 2);
                }
            }
            if (t == kCalc && name.find('(') != std::string::npos) {
                const Row* f = find(kFetch, name);
                rule("fetch and calculate", t, r, f && c.reads + 1 == f->cache.reads &&
                     n.prefetches == f->noCache.prefetches && c.clocks <= f->cache.clocks);
            }
            if (t == kRows && name.find("Mem by 1") != std::string::npos) rule("write", t, r, c.writes == 1);
        }
    }
    for (size_t i = 0; i < sizeof used; i++) check(kExceptions[i].row, "the exception came up", used[i], 1);
}

// --- The worked examples

// The time of a part of an instruction with data cache hits and wait states
struct Adjusted {
    int head, tail, clocks;
};
enum How { TABLE_TIME = 0, DATA_HIT = 1, ADDRESS_MISS = 2, LOCKED = 4 };

struct Part {
    int table;
    const char* row;
    int how;
    Adjusted want; // as in the example, with the head of the operation in that of the effective address
};
const int kRegisters = 4; // of the MOVEM in the example

Adjusted adjust(const Part& p, const Row& r, int opHead, int waits) {
    Adjusted a = {r.head + (r.opHead ? opHead : 0), r.tail, r.cache.clocks};
    const bool operation = p.table == kRows;
    const bool operand = p.table == kFetch || p.table == kFetchImm;
    if (r.flags & ITEM_READS) a.clocks += 4 * kRegisters; // 11-39: up to 2 wait states are in the 4 clocks
    if (p.how & DATA_HIT) {                               // 11-16
        if (operand && r.cache.reads && a.tail > 0) {
            const int less = a.tail > 1 ? a.tail - 1 : 1;
            a.tail -= less;
            a.clocks -= less;
        }
        if (p.how & ADDRESS_MISS) a.clocks += waits;
    } else if (operation) {
        a.clocks += waits * r.cache.reads; // 11-18: 2a, 2b
    } else {
        a.clocks += waits * r.cache.reads; // 1a to 1c
        if (operand && r.cache.reads) a.tail += waits;
    }
    a.clocks += waits * r.cache.writes; // 11-19: 3a, 3b
    if (r.cache.writes && !(p.how & LOCKED)) a.tail += waits;
    return a;
}

void example(const char* name, const Part* parts, int count, int waits, int want) {
    int total = 0, tail = 0;
    for (int i = 0; i < count; i++) {
        const Part& p = parts[i];
        const Row* r = find(p.table, p.row);
        const Row* next = i + 1 < count ? find(parts[i + 1].table, parts[i + 1].row) : nullptr;
        check(name, p.row, r != nullptr, 1);
        if (!r) return;
        const Adjusted a = adjust(p, *r, next ? next->head : 0, waits);
        char what[100];
        snprintf(what, sizeof what, "%s, %s", name, p.row);
        check(what, "head", a.head, p.want.head);
        check(what, "tail", a.tail, p.want.tail);
        check(what, "clocks", a.clocks, p.want.clocks);
        const int overlap = a.head < tail ? a.head : tail; // Equation 11-2 (11-11)
        total += a.clocks - overlap;
        tail = a.tail;
    }
    check(name, "execution time", total, want);
}
#define EXAMPLE(name, parts, waits, want) example(name, parts, (int)(sizeof parts / sizeof parts[0]), waits, want)

void testExamples() {
    const Part simple[] = { // 11-12: ADD.L A1,D1; SUBA.L D1,A2
        {kRows, "ADD Rn,Dn", 0, {2, 0, 2}},
        {kRows, "SUBA.W Rn,An", 0, {4, 0, 4}},
    };
    EXAMPLE("11-12", simple, 0, 6);
    const Part memory[] = { // 11-13: ADD.L -(A1),D1; AND.L D1,([A2]); MOVE.L (A6),(8,A1); TAS (A3)+; NEG D3
        {kFetch, "-(An)", 0, {2, 2, 4}},          {kRows, "ADD EA,Dn", 0, {0, 0, 2}},
        {kFetch, "([B])", 0, {4, 0, 10}},         {kRows, "AND Dn,EA", 0, {0, 1, 3}},
        {kFetch, "(An)", 0, {1, 1, 3}},           {kRows, "MOVE EA,(d16,An)", 0, {2, 0, 4}},
        {kCalc, "(An)+", 0, {0, 0, 2}},           {kRows, "TAS Mem", 0, {3, 0, 12}},
        {kRows, "NEG Dn", 0, {2, 0, 2}},
    };
    EXAMPLE("11-13", memory, 0, 40);
    const Part immediate[] = { // 11-14: EORI.W #$400,-(A1); ADDI.L #$6000FF,D1
        {kFetchImm, "#<data>.W,-(An)", 0, {2, 2, 4}}, {kRows, "EORI #<data>,Mem", 0, {0, 1, 3}},
        {kFetchImm, "#<data>.L,Dn", 0, {6, 0, 4}},    {kRows, "ADDI #<data>,Dn", 0, {2, 0, 2}},
    };
    EXAMPLE("11-14", immediate, 0, 12);
    // 11-15: MULU.L D7,D1:D2; BFCLR $6000{0:8}; DIVS.L #$10000,D3:D4. The example takes the time of BFCLR's address
    // from the fetch table, although its row refers to the other one; the sum is the same
    const Part twoWords[] = {
        {kFetchImm, "#<data>.W,Dn", 0, {4, 0, 2}},        {kRows, "MULU.L EA,Dn", 0, {2, 0, 44}},
        {kFetchImm, "#<data>.W,$XXX.W", 0, {4, 2, 6}},    {kRows, "BFCLR Mem (<5 Bytes)", 0, {6, 0, 14}},
        {kFetchImm, "#<data>.W,#<data>.L", 0, {6, 0, 6}}, {kRows, "DIVS.L EA,Dn", 0, {0, 0, 90}},
    };
    EXAMPLE("11-15", twoWords, 0, 160);
    Part calculated[6];
    memcpy(calculated, twoWords, sizeof calculated);
    calculated[2] = Part{kCalcImm, "#<data>.W,$XXX.W", 0, {10, 0, 4}};
    EXAMPLE("11-15 with the table of the row", calculated, 0, 160);
    const Part hits[] = { // 11-17: the first four of 11-13 with data cache hits. The read of TAS always misses (11-16)
        {kFetch, "-(An)", DATA_HIT, {2, 1, 3}},   {kRows, "ADD EA,Dn", DATA_HIT, {0, 0, 2}},
        {kFetch, "([B])", DATA_HIT, {4, 0, 10}},  {kRows, "AND Dn,EA", DATA_HIT, {0, 1, 3}},
        {kFetch, "(An)", DATA_HIT, {1, 0, 2}},    {kRows, "MOVE EA,(d16,An)", DATA_HIT, {2, 0, 4}},
        {kCalc, "(An)+", DATA_HIT, {0, 0, 2}},    {kRows, "TAS Mem", DATA_HIT, {3, 0, 12}},
    };
    EXAMPLE("11-17", hits, 0, 37);
    // 11-19: MOVE.L ($800,A2,D3),(A5,D2); ADD.L D1,([$30,A4]); BFCLR ($20,A5){1:5}; BFTST ($10,A3,D3){31:31};
    // MOVEM.L ([A1,D1]),A1-A4
    const Part waits[] = {
        {kFetch, "full (d16,An,Xn) or (d16,PC,Xn)", 0, {4, 2, 8}},
        {kRows, "MOVE EA,(B)", 0, {4, 2, 10}},
        {kFetch, "([d16,B])", 0, {4, 2, 16}},
        {kRows, "ADD Dn,EA", 0, {0, 3, 5}},
        {kCalcImm, "#<data>.W,(d16,An)", 0, {10, 0, 4}},
        {kRows, "BFCLR Mem (<5 Bytes)", 0, {6, 2, 18}},
        {kCalcImm, "full #<data>.W,(d16,An,Xn) or (d16,PC,Xn)", 0, {14, 0, 8}},
        {kRows, "BFTST Mem (5 Bytes)", 0, {6, 0, 18}},
        {kCalcImm, "#<data>.W,([B])", 0, {6, 0, 14}},
        {kRows, "MOVEM EA,RL", 0, {2, 0, 24}},
    };
    EXAMPLE("11-20", waits, 2, 116);
    const Part both[] = { // 11-22: 11-17 with two wait states; the address of ([A2]) is not in the data cache
        {kFetch, "-(An)", DATA_HIT, {2, 1, 3}},                  {kRows, "ADD EA,Dn", DATA_HIT, {0, 0, 2}},
        {kFetch, "([B])", DATA_HIT | ADDRESS_MISS, {4, 0, 12}},  {kRows, "AND Dn,EA", DATA_HIT, {0, 3, 5}},
        {kFetch, "(An)", DATA_HIT, {1, 0, 2}},                   {kRows, "MOVE EA,(d16,An)", DATA_HIT, {2, 2, 6}},
        {kCalc, "(An)+", DATA_HIT, {0, 0, 2}},
        {kRows, "TAS Mem", DATA_HIT | LOCKED, {3, 0, 14}}, // the tail stays 0 there
    };
    EXAMPLE("11-22", both, 2, 45);
}

// --- Table searches

// The clocks by 11-54 to 11-56, with bus cycles of two clocks. updates: 2 all bits, 1 those of the page, 0 none
int search(const char* tables, int updates) {
    const bool lookup = tables[0] != 'x';
    int clocks = 7 + 8 + 8, pointers = -1; // overhead: 11-54
    if (lookup) clocks -= 2;
    char last = 'x';
    for (const char* t = tables; *t; t++) {
        if (*t == 'x') continue;
        clocks += *t == 'L' ? 6 + 2 : 3 + 2;
        pointers++;
        last = *t;
    }
    if (last == 'L') clocks -= 2;
    if (updates == 2) clocks += 4 * pointers;
    if (updates) clocks += 2;
    return clocks;
}

void testSearches() {
    for (const Search& s : SEARCHES) {
        const Search::Count* const columns[] = {&s.none, &s.page, &s.all};
        int reads = 0, levels = 0;
        for (const char* t = s.tables; *t; t++) {
            reads += *t == 'L' ? 2 : *t == 'S' ? 1 : 0;
            levels += *t != 'x';
        }
        for (int updates = 0; updates < 3; updates++) {
            const Search::Count& c = *columns[updates];
            char what[60];
            snprintf(what, sizeof what, "search, updates %d", updates);
            // 11-57: xSLLx without updates is printed as 44, like the column before it. The rules give 42
            const bool misprint = !strcmp(s.tables, "xSLLx") && updates == 0;
            check(s.tables, what, c.clocks, search(s.tables, updates) + (misprint ? 2 : 0));
            check(s.tables, "reads", c.reads, reads);
            check(s.tables, "writes", c.writes, updates == 2 ? levels : updates);
        }
    }
}

} // namespace

int main() {
    testRules();
    testExamples();
    testSearches();
    printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
