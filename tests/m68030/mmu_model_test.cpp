// Tests of the MMU reference model (mmu_model.h) itself, so that a test that compares a core with it can rely on it.
//
// The expected values of the first part come from the MC68030 User's Manual (UM, third edition): the example trees of
// UM 9-8 to 9-39, the branches of the flowcharts of UM 9-41 to 9-44, and the counts of the table of UM 11-57. The last
// part builds trees along the path of one address, and lays down the expected accesses and results at the same time.
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "mmu_model.h"
#include "mmu_tables.h"

using namespace mmu_model;

namespace {

int failures = 0;
char test[128]; // the name of the running test

bool check(const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %lx, want %lx\n", test, what, got, want);
    return false;
}
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)

void checkWalk(const Walk& got, const Walk& want) {
    if (got == want || ++failures > 60) return;
    printf("  %s: the accesses differ\n", test);
    for (size_t i = 0; i < got.size() || i < want.size(); i++) {
        for (const Walk* w : {&want, &got}) {
            printf(w == &want ? "    want " : "  got ");
            if (i < w->size()) {
                const WalkAccess& a = (*w)[i];
                printf("%s %08lx %08lx", a.write ? "write" : "read ", (unsigned long)a.address, (unsigned long)a.value);
            } else {
                printf("%-23s", "-");
            }
        }
        printf("\n");
    }
}

WalkAccess rd(uint32_t address, uint32_t value) { return WalkAccess{address, false, value}; }
WalkAccess wr(uint32_t address, uint32_t value) { return WalkAccess{address, true, value}; }

uint64_t root(uint32_t address, int type, uint32_t limit = 0x7fff) {
    return (uint64_t)(limit << 16 | (uint32_t)type) << 32 | address;
}

void checkHit(const Result& r, uint32_t physical, const Walk& walk) {
    check("fault", r.fault, false);
    check("physical address", r.physical, physical);
    checkWalk(r.walk, walk);
}
void checkFault(const Result& r, const Walk& walk) {
    check("fault", r.fault, true);
    checkWalk(r.walk, walk);
}
// N is a part of status. mask: the bits that the manual defines
void checkTest(const TestResult& t, uint16_t status, uint16_t mask, uint32_t last) {
    check("MMUSR", t.status & mask, status);
    check("defined bits of the MMUSR", t.defined, mask);
    check("last descriptor", t.last, last);
}
const uint16_t kAll = 0xffff, kIfInvalid = 0xffff & ~(kStatusS | kStatusW | kStatusM);

// ---- The example trees ----

// Two levels, 4,096 and 1,024 entries, pages of 1 KB. All the examples translate $00A01A00
const uint32_t kExampleTc = 0x80a0ca00, kExample = 0x00a01a00;

void testExamples() {
    {
        NAME("Figure 9-5");
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10028, 0x37000 | kU | kShort}, {0x37018, 0x00765400 | kU | kPage}};
        check("TC accepted", mmu.setTc(kExampleTc), false);
        check("CRP accepted", mmu.setCrp(root(0x10000, kShort)), false);
        const Walk walk = {rd(0x10028, 0x3700a), rd(0x37018, 0x00765409)};
        checkHit(mmu.access(kExample, 1, kRead), 0x00765600, walk);
        checkHit(mmu.access(kExample + 0x1ff, 1, kRead), 0x007657ff, {});
        checkTest(mmu.ptest(kExample, 1, false, 7), 2, kAll, 0x37018);
        checkTest(mmu.ptest(kExample, 1, false, 1), 1, kAll, 0x10028);
    }
    {
        NAME("Figure 9-7"); // long descriptors in table $00A, short ones in the others
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10000, 0x14000 | kU | kShort}, {0x10004, 0},
                   {0x10028, 0x37000 | kU | kLong},  {0x13ffc, 0x18000 | kU | kShort},
                   {0x37030, 0xfc00 | kU | kPage},   {0x37034, 0x00765400},
                   {0x14018, 0x00111000 | kU | kPage}, {0x18018, 0x00222000 | kU | kPage}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort));
        checkHit(mmu.access(kExample, 5, kRead), 0x00765600,
                 {rd(0x10028, 0x3700b), rd(0x37030, 0xfc09), rd(0x37034, 0x00765400)});
        checkHit(mmu.access(0x00001a00, 5, kRead), 0x00111200, {rd(0x10000, 0x1400a), rd(0x14018, 0x00111009)});
        checkHit(mmu.access(0xfff01a00, 5, kRead), 0x00222200, {rd(0x13ffc, 0x1800a), rd(0x18018, 0x00222009)});
        checkFault(mmu.access(0x00101a00, 5, kRead), {rd(0x10004, 0)});
        checkTest(mmu.ptest(0x00101a00, 5, false, 7), 1 | kStatusI, kIfInvalid, 0x10004);
    }
    {
        NAME("Figure 9-20"); // five levels: FC = 2, entries $1, $5, $4 and $8. IS and PS = 8
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x1000 + 2 * 4, 0x2000 | kShort}, {0x2000 + 1 * 4, 0x3000 | kShort},
                   {0x3000 + 5 * 4, 0x4000 | kShort}, {0x4000 + 4 * 4, 0x5000 | kShort},
                   {0x5000 + 8 * 4, 0xabcdef00 | kPage}};
        check("TC accepted", mmu.setTc(0x81884444), false);
        mmu.setCrp(root(0x1000, kShort));
        checkHit(mmu.access(0xff154877, 2, kRead), 0xabcdef77,
                 {rd(0x1008, 0x2002), wr(0x1008, 0x200a), rd(0x2004, 0x3002), wr(0x2004, 0x300a),
                  rd(0x3014, 0x4002), wr(0x3014, 0x400a), rd(0x4010, 0x5002), wr(0x4010, 0x500a),
                  rd(0x5020, 0xabcdef01), wr(0x5020, 0xabcdef09)});
        checkTest(mmu.ptest(0x00154877, 2, true, 7), 5, kAll, 0x5020);
        // Another function code is another tree, and another entry
        checkFault(mmu.access(0xff154877, 1, kRead), {rd(0x1004, 0)});
        // The bits of IS are not in the search, but in the tag (UM 9-56)
        check("accesses", mmu.access(0x00154877, 2, kRead).walk.size(), 5);
    }
    {
        NAME("Figure 9-21"); // $00A00000-$00AFFFFF to $80000000-$800FFFFF by a page descriptor in the first table
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10028, 0x80000000 | kPage}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort));
        checkHit(mmu.access(kExample, 1, kRead), 0x80001a00, {rd(0x10028, 0x80000001), wr(0x10028, 0x80000009)});
        // An entry for each page
        checkHit(mmu.access(0x00a01c00, 1, kRead), 0x80001c00, {rd(0x10028, 0x80000009)});
        checkHit(mmu.access(0x00afffff, 1, kRead), 0x800fffff, {rd(0x10028, 0x80000009)});
        checkHit(mmu.access(kExample, 1, kRead), 0x80001a00, {});
        checkTest(mmu.ptest(kExample, 1, false, 7), 1, kAll, 0x10028);
        // The page address does not have to be a multiple of the size of the region
        m.words[0x10028] = 0x800ffc00 | kU | kPage;
        mmu.flushAll();
        checkHit(mmu.access(kExample, 1, kRead), 0x80101600, {rd(0x10028, 0x800ffc09)});
    }
    {
        NAME("Figure 9-22"); // two tasks with one page descriptor. That of task A is indirect, with DT = 3
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10028, 0x37000 | kU | kShort}, {0x37018, 0x40100 | kLong},
                   {0x20028, 0x38000 | kU | kShort}, {0x38018, 0x40100 | kLong},
                   {0x40100, 0xfc00 | kPage},        {0x40104, 0x00765400}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort));
        // Neither U nor anything else is written to the indirect descriptor
        checkHit(mmu.access(kExample, 1, kWrite), 0x00765600,
                 {rd(0x10028, 0x3700a), rd(0x37018, 0x40103), rd(0x40100, 0xfc01), rd(0x40104, 0x00765400),
                  wr(0x40100, 0xfc19)});
        checkTest(mmu.ptest(kExample, 1, false, 7), 3 | kStatusM, kAll, 0x40100);
        checkTest(mmu.ptest(kExample, 1, false, 2), 2, kAll, 0x37018);
        mmu.setCrp(root(0x20000, kShort));
        checkHit(mmu.access(kExample, 1, kWrite), 0x00765600,
                 {rd(0x20028, 0x3800a), rd(0x38018, 0x40103), rd(0x40100, 0xfc19), rd(0x40104, 0x00765400)});
        // Bits 3 and 2 of a short indirect descriptor belong to the address: they are neither U nor WP
        m.words[0x38018] = 0x4010c | kShort;
        m.words[0x4010c] = 0x00333000 | kPage;
        mmu.flushAll();
        checkHit(mmu.access(kExample, 1, kWrite), 0x00333200,
                 {rd(0x20028, 0x3800a), rd(0x38018, 0x4010e), rd(0x4010c, 0x00333001), wr(0x4010c, 0x00333019)});
        // The target must be a page descriptor (UM 9-37)
        for (int type : {(int)kInvalid, (int)kShort, (int)kLong}) {
            m.words[0x4010c] = 0x00333000 | (uint32_t)type;
            mmu.flushAll();
            checkFault(mmu.access(kExample, 1, kRead),
                       {rd(0x20028, 0x3800a), rd(0x38018, 0x4010e), rd(0x4010c, 0x00333000 | (uint32_t)type)});
            checkTest(mmu.ptest(kExample, 1, false, 7), 3 | kStatusI, kIfInvalid, 0x4010c);
        }
    }
    {
        NAME("Figure 9-23"); // a shared table, write-protected for task A only
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10028, 0x37000 | kU | kWp | kShort}, {0x20028, 0x37000 | kU | kShort},
                   {0x37018, 0x00765400 | kU | kPage}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort));
        checkHit(mmu.access(kExample, 1, kRead), 0x00765600, {rd(0x10028, 0x3700e), rd(0x37018, 0x00765409)});
        checkFault(mmu.access(kExample, 1, kWrite), {});
        checkFault(mmu.access(kExample, 1, kReadModifyWrite), {});
        checkTest(mmu.ptest(kExample, 1, true, 7), 2 | kStatusW, kAll, 0x37018);
        checkTest(mmu.ptest(kExample, 1, true, 0), kStatusW, kAll, 0);
        mmu.flushAll();
        checkFault(mmu.access(kExample, 1, kWrite), {rd(0x10028, 0x3700e), rd(0x37018, 0x00765409)}); // M stays clear
        mmu.setCrp(root(0x20000, kShort));
        checkHit(mmu.access(kExample, 1, kWrite), 0x00765600,
                 {rd(0x20028, 0x3700a), rd(0x37018, 0x00765409), wr(0x37018, 0x00765419)});
    }
    {
        NAME("Figure 9-24"); // only page table n is there
        TableMemory m;
        Mmu mmu(m);
        m.fill = 0xdeadbeec; // DT = 0, the rest belongs to the system
        m.words = {{0x10028, 0x37000 | kShort}, {0x37018, 0x00765400 | kPage}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort));
        checkFault(mmu.access(kExample + 0x100000, 1, kWrite), {rd(0x1002c, 0xdeadbeec)});
        checkFault(mmu.access(kExample + 0x100000, 1, kRead), {}); // the entry stays, until a flush
        mmu.access(kExample, 1, kRead);
        check("words written", m.words.size(), 2);
    }
}

// ---- The number of accesses, UM 11-57: "clocks/reads/writes" for the tables FC, A, B, C and D ----

void testCounts() {
    const struct {
        const char* tables;
        int reads, levels;
    } kRows[] = {{"LLxxx", 4, 2}, {"LLLxx", 6, 3}, {"LLLLx", 8, 4}, {"LLLLL", 10, 5}, {"SSxxx", 2, 2},
                 {"SSSxx", 3, 3}, {"SSSSx", 4, 4}, {"SSSSS", 5, 5}, {"xSSxx", 2, 2},  {"xSLxx", 3, 2},
                 {"xLSxx", 3, 2}, {"xLLxx", 4, 2}, {"xSSSx", 3, 3}, {"xSSLx", 4, 3},  {"xSLSx", 4, 3},
                 {"xSLLx", 5, 3}, {"xLSSx", 4, 3}, {"xLSLx", 5, 3}, {"xLLSx", 5, 3},  {"xLLLx", 6, 3}};
    for (const auto& row : kRows) {
        const int levels = (int)(strchr(row.tables + 1, 'x') ? strchr(row.tables + 1, 'x') - row.tables : 5) - 1;
        // 24 bits for the indexes
        const uint32_t tc = kTcE | (row.tables[0] != 'x' ? kTcFcl : 0) | 8u << 20 |
                            (levels == 1 ? 9u << 16 | 0xf000 : levels == 2 ? 0xcc00 : levels == 3 ? 0x8880 : 0x6666);
        // Which bits have to be set: all U and M; those of the page; none
        for (int column = 0; column < 3; column++) {
            NAME("%s, column %d", row.tables, column);
            TableMemory m;
            Mmu mmu(m);
            check("TC accepted", mmu.setTc(tc), false);
            std::string order;
            for (const char* p = row.tables; *p; p++) {
                if (*p != 'x') order += *p;
            }
            // Address 0, so entry 0 of each table
            const int count = (int)order.size();
            for (int i = 0; i < count; i++) {
                const bool last = i + 1 == count;
                const uint32_t at = 0x1000u * (uint32_t)(i + 1), next = last ? 0x00765400 : at + 0x1000;
                uint32_t word = last ? kPage : order[(size_t)i + 1] == 'L' ? kLong : kShort;
                if (last ? column == 2 : column > 0) word |= kU | (last ? kM : 0);
                m.words[at] = order[(size_t)i] == 'L' ? 0x7fff0000 | word : next | word;
                if (order[(size_t)i] == 'L') m.words[at + 4] = next;
            }
            mmu.setCrp(root(0x1000, order[0] == 'L' ? kLong : kShort));
            const Result r = mmu.access(row.tables[0] == 'x' ? 0x44 : 0, row.tables[0] == 'x' ? 1 : 0, kWrite);
            check("fault", r.fault, false);
            check("physical address", r.physical, row.tables[0] == 'x' ? 0x00765444 : 0x00765400);
            int reads = 0, writes = 0;
            for (const WalkAccess& a : r.walk) (a.write ? writes : reads)++;
            check("reads", (unsigned long)reads, (unsigned long)row.reads);
            check("writes", (unsigned long)writes, (unsigned long)(column == 0 ? row.levels : column == 1 ? 1 : 0));
            check("N", mmu.ptest(0, 0, false, 7).status & 7, (unsigned long)row.levels);
        }
    }
}

// ---- Limits (UM Figure 9-28, 9-22, 9-32, 9-33) ----

void testLimits() {
    // Index 6 at the level after the descriptor with the limit
    const struct {
        uint32_t limit;
        bool inside;
    } kCases[] = {{0x7fff, true}, {0x0007, true},  {0x0006, true}, {0x0005, false}, {0x0000, false},
                  {0x8000, true}, {0x8005, true},  {0x8006, true}, {0x8007, false}, {0xffff, false}};
    for (const auto& c : kCases) {
        const uint32_t high = c.limit << 16, address = 0x00600000 | (6 << 10); // A = 6, B = 6
        NAME("limit %04lx of the root pointer", (unsigned long)c.limit);
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10018, 0x37000 | kU | kShort}, {0x37018, 0x00765400 | kU | kPage}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kShort, c.limit));
        if (c.inside) {
            checkHit(mmu.access(address, 1, kRead), 0x00765400, {rd(0x10018, 0x3700a), rd(0x37018, 0x00765409)});
        } else {
            checkFault(mmu.access(address, 1, kRead), {});
            const TestResult t = mmu.ptest(address, 1, false, 7);
            checkTest(t, kStatusL | kStatusI, kIfInvalid, 0);
            check("a last descriptor", t.hasLast, false);
        }

        NAME("limit %04lx of a long table descriptor", (unsigned long)c.limit);
        m.words = {{0x10030, high | kU | kShort}, {0x10034, 0x3700f}, {0x37018, 0x00765400 | kU | kPage}};
        mmu.setCrp(root(0x10000, kLong));
        Walk walk = {rd(0x10030, high | kU | kShort), rd(0x10034, 0x3700f)};
        if (c.inside) {
            walk.push_back(rd(0x37018, 0x00765409));
            checkHit(mmu.access(address, 1, kRead), 0x00765400, walk);
        } else {
            checkFault(mmu.access(address, 1, kRead), walk);
            checkTest(mmu.ptest(address, 1, false, 7), 1 | kStatusL | kStatusI, kIfInvalid, 0x10030);
            checkTest(mmu.ptest(address, 1, false, 1), 1, kAll, 0x10030); // ends before the check
        }

        NAME("limit %04lx of a long early termination page descriptor", (unsigned long)c.limit);
        m.words = {{0x10030, high | kU | kPage}, {0x10034, 0x80000000}};
        mmu.flushAll();
        walk = {rd(0x10030, high | kU | kPage), rd(0x10034, 0x80000000)};
        if (c.inside) checkHit(mmu.access(address, 1, kRead), 0x80001800, walk);
        else checkFault(mmu.access(address, 1, kRead), walk);
        checkTest(mmu.ptest(address, 1, false, 1), c.inside ? 1 : 1 | kStatusL | kStatusI, c.inside ? kAll : kIfInvalid,
                  0x10030);

        NAME("limit %04lx of a long page descriptor", (unsigned long)c.limit); // not used (UM Figure 9-14)
        m.words = {{0x10018, 0x37000 | kU | kLong}, {0x37030, high | kU | kPage}, {0x37034, 0x00765400}};
        mmu.setCrp(root(0x10000, kShort));
        check("fault", mmu.access(address, 1, kRead).fault, false);

        // With FCL = 1 the limit of the root pointer is not used (UM 9-23, 9-55), and that of the descriptors in the
        // function code table is for TIA
        NAME("limit %04lx with FCL", (unsigned long)c.limit);
        m.words = {{0x20008, high | kU | kShort}, {0x2000c, 0x10000}, {0x10018, 0x37000 | kU | kShort},
                   {0x37018, 0x00765400 | kU | kPage}};
        mmu.setTc(kExampleTc | kTcFcl);
        mmu.setCrp(root(0x20000, kLong, 0)); // the function code 1 is above the limit
        check("fault", mmu.access(address, 1, kRead).fault, !c.inside);

        // A root pointer that is a page descriptor: always (UM 9-53), or not with FCL = 1 (Figures 9-27, 9-28)
        for (int fcl = 0; fcl < 2; fcl++) {
            for (int option = 0; option < 2; option++) {
                NAME("limit %04lx, root page, FCL %d, option %d", (unsigned long)c.limit, fcl, option);
                mmu.options.rootPageLimitWithFcl = option;
                mmu.setTc(kExampleTc | (fcl ? kTcFcl : 0));
                mmu.setCrp(root(0x7fff8000, kPage, c.limit));
                const Result r = mmu.access(address, 1, kRead);
                if (c.inside || (fcl && !option)) checkHit(r, 0x805f9800, {});
                else checkFault(r, {});
                const TestResult t = mmu.ptest(address, 1, false, 7);
                check("last descriptor", t.last, 0);
                check("defined", t.hasLast, true); // PRM 6-64
            }
        }
    }
}

// ---- Root pointers ----

void testRoots() {
    TableMemory m;
    Mmu mmu(m);
    for (int fc = 0; fc < 7; fc++) {
        for (int sre = 0; sre < 2; sre++) {
            NAME("root pointer, FC %d, SRE %d", fc, sre); // UM Table 9-2
            mmu.setCrp(root(0x10000000, kPage));
            mmu.setSrp(root(0x20000000, kPage));
            mmu.setTc(kExampleTc | (sre ? kTcSre : 0));
            const uint32_t offset = sre && fc >= 4 ? 0x20000000 : 0x10000000;
            checkHit(mmu.access(0x00123456, fc, kRead), offset + 0x00123456, {});
            // Without a descriptor there is no M bit in memory: the entry gets it from the first write
            check("M", mmu.ptest(0x00123456, fc, false, 0).status, 0);
            checkHit(mmu.access(0x00123456, fc, kWrite), offset + 0x00123456, {});
            check("M", mmu.ptest(0x00123456, fc, false, 0).status, kStatusM);
            checkTest(mmu.ptest(0x00123456, fc, true, 7), 0, kAll, 0);
        }
    }
    NAME("root pointer with DT = 0");
    check("exception", mmu.setCrp(root(0x10000000, kInvalid)), true);
    check("CRP", (unsigned long)mmu.crp(), (unsigned long)root(0x10000000, kInvalid)); // loaded (UM 9-62)
    checkFault(mmu.access(0, 1, kRead), {});
    NAME("offset of the root pointer with IS"); // the whole logical address (UM 9-53)
    mmu.setTc(0x80a88600);
    mmu.setCrp(root(0x01000400, kPage));
    checkHit(mmu.access(0xff123456, 1, kRead), 0x00123856, {});

    NAME("offset of an early termination page with IS");
    m.words = {{0x10000 + 0x12 * 4, 0x80000000 | kU | kPage}};
    mmu.setCrp(root(0x10000, kShort));
    checkHit(mmu.access(0xff123456, 1, kRead), 0x80003456, {rd(0x10048, 0x80000009)});
    mmu.options.initialShiftInOffset = true;
    mmu.flushAll();
    checkHit(mmu.access(0xff123456, 1, kRead), 0x7f003456, {rd(0x10048, 0x80000009)});
}

// ---- Protection and history ----

void testBits() {
    // A long table descriptor, then a long page descriptor. S, WP, U and M of both, FC and the kind of access
    for (int bits = 0; bits < 1 << 11; bits++) {
        const bool s1 = bits & 1, wp1 = bits & 2, u1 = bits & 4, s2 = bits & 8, wp2 = bits & 16, u2 = bits & 32;
        const bool m2 = bits & 64, ci = bits & 128, user = bits & 256, option = bits & 1024;
        const Kind kind = bits & 512 ? kWrite : kRead;
        NAME("bits %03x", bits);
        TableMemory m;
        Mmu mmu(m);
        mmu.options.usedInViolatingDescriptor = option;
        const uint32_t first = 0x7fff0000 | (s1 ? 0x100 : 0) | (wp1 ? 4 : 0) | (u1 ? 8 : 0) | 3;
        const uint32_t second = (s2 ? 0x100 : 0) | (wp2 ? 4 : 0) | (u2 ? 8 : 0) | (m2 ? 0x10 : 0) | (ci ? 0x40 : 0) | 1;
        m.words = {{0x10050, first}, {0x10054, 0x37000}, {0x37030, second}, {0x37034, 0x00765400}};
        mmu.setTc(kExampleTc);
        mmu.setCrp(root(0x10000, kLong));
        const int fc = user ? 1 : 5;
        const bool violation = user && (s1 || s2), protects = wp1 || wp2;
        const uint16_t want = (uint16_t)(2 | (violation ? 0x2000 : 0) | (protects ? 0x0800 : 0) | (m2 ? 0x0200 : 0));
        checkTest(mmu.ptest(kExample, fc, kind == kWrite, 7), want, kAll, 0x37030);
        check("words written by PTEST", m.words[0x10050] == first && m.words[0x37030] == second, true);

        Walk walk = {rd(0x10050, first), rd(0x10054, 0x37000)};
        if (!u1 && (option || !(user && s1))) walk.push_back(wr(0x10050, first | 8));
        walk.push_back(rd(0x37030, second));
        walk.push_back(rd(0x37034, 0x00765400));
        uint32_t changed = second;
        if (!(user && s1) && (option || !violation)) changed |= 8;
        if (kind == kWrite && !protects && !violation) changed |= 0x10;
        if (changed != second) walk.push_back(wr(0x37030, changed));
        const Result r = mmu.access(kExample, fc, kind);
        if (violation || (kind == kWrite && protects)) {
            checkFault(r, walk);
        } else {
            checkHit(r, 0x00765600, walk);
            check("CIOUT", r.cacheInhibit, ci);
        }
        const TestResult t = mmu.ptest(kExample, fc, false, 0);
        check("B and I of the entry", t.status & 0x8400, violation ? 0x8400 : 0);
        if (!violation) check("W and M", t.status & 0x0a00, (protects ? 0x0800 : 0) | (changed & 0x10 ? 0x0200 : 0));
    }
}

// ---- The ATC ----

void testAtc() {
    TableMemory m;
    Mmu mmu(m);
    const auto map = [&](uint32_t page) { m.words[0x10000 + (page >> 20) * 4] = 0x80000000 | page | kU | kPage; };
    for (uint32_t i = 0; i < 64; i++) map(i << 20);
    mmu.setTc(kExampleTc);
    mmu.setCrp(root(0x10000, kShort));

    NAME("22 entries");
    for (uint32_t i = 0; i < 22; i++) check("search", mmu.access(i << 20, 1, kRead).walk.size(), 1);
    for (uint32_t i = 0; i < 22; i++) check("hit", mmu.access(i << 20 | 0x3ff, 1, kRead).walk.size(), 0);
    check("next page", mmu.access(0x400, 1, kRead).walk.size(), 1);
    int lost = 0;
    for (uint32_t i = 0; i < 22; i++) lost += mmu.ptest(i << 20, 1, false, 0).status & kStatusI ? 1 : 0;
    check("entries replaced", (unsigned long)lost, 1);

    NAME("an invalid entry is replaced first");
    mmu.flushAll();
    for (uint32_t i = 0; i < 22; i++) mmu.access(i << 20, 1, kRead);
    mmu.flush(1, 7, 7 << 20 | 0x123);
    check("flushed", mmu.ptest(7 << 20, 1, false, 0).status, kStatusI);
    mmu.access(30 << 20, 1, kRead);
    for (uint32_t i = 0; i < 22; i++) check("entry", mmu.ptest(i << 20, 1, false, 0).status, i == 7 ? kStatusI : 0);

    // Choice (#16), not a statement of the manual: a history bit for each entry, and a pointer that goes round
    NAME("the choice of the entry to replace");
    {
        Mmu fresh(m);
        fresh.setTc(kExampleTc);
        fresh.setCrp(root(0x10000, kShort));
        const auto resident = [&](uint32_t i) { return !(fresh.ptest(i << 20, 1, false, 0).status & kStatusI); };
        for (uint32_t i = 0; i < 22; i++) fresh.access(i << 20, 1, kRead);
        fresh.access(22 << 20, 1, kRead); // all bits were set: the pointer clears them, and comes back to entry 0
        check("page 0", resident(0), false);
        fresh.access(2 << 20, 1, kRead); // used again
        for (uint32_t i = 23; i < 25; i++) fresh.access(i << 20, 1, kRead);
        for (uint32_t i = 1; i < 25; i++) check("resident", resident(i), i != 1 && i != 3);
    }

    NAME("the first write");
    mmu.flushAll();
    mmu.access(0, 1, kRead);
    checkHit(mmu.access(4, 1, kWrite), 0x80000004, {rd(0x10000, 0x80000009), wr(0x10000, 0x80000019)});
    checkHit(mmu.access(4, 1, kReadModifyWrite), 0x80000004, {});
    int valid = 0;
    for (const Entry& e : mmu.atc) valid += e.valid;
    check("entries", (unsigned long)valid, 1); // the old one is invalid (UM 9-19)
    mmu.access(1 << 20, 1, kRead);
    check("read-modify-write sets M", mmu.access(1 << 20, 1, kReadModifyWrite).walk.size(), 2);
    checkHit(mmu.access(2 << 20, 1, kReadModifyWrite), 0x80200000, // a miss searches as for any access (UM 8-7, 9-4)
             {rd(0x10008, 0x80200009), wr(0x10008, 0x80200019)});

    NAME("an entry with B");
    m.words[0x10000 + 40 * 4] = 0;
    checkFault(mmu.access(40 << 20, 1, kRead), {rd(0x100a0, 0)});
    map(40 << 20);
    checkFault(mmu.access(40 << 20, 1, kRead), {});
    checkFault(mmu.access(40 << 20, 1, kWrite), {});
    checkTest(mmu.ptest(40 << 20, 1, false, 0), kStatusB | kStatusI, 0xffff & ~(kStatusW | kStatusM), 0);
    checkWalk(mmu.pload(40 << 20, 1, false), {rd(0x100a0, 0x82800009)});
    checkHit(mmu.access(40 << 20, 1, kRead), 0x82800000, {});

    NAME("PLOADW");
    checkWalk(mmu.pload(41 << 20, 1, true), {rd(0x100a4, 0x82900009), wr(0x100a4, 0x82900019)});
    checkHit(mmu.access(41 << 20, 1, kWrite), 0x82900000, {});
    mmu.setTc(0x00a0ca00, false); // works with E = 0 as well
    checkWalk(mmu.pload(42 << 20, 1, false), {rd(0x100a8, 0x82a00009)});
    check("an address without translation", mmu.access(42 << 20, 1, kRead).physical, 42 << 20);
    mmu.setTc(kExampleTc, false);
    checkHit(mmu.access(42 << 20, 1, kRead), 0x82a00000, {});

    NAME("flush");
    for (int fc = 0; fc < 8; fc++) {
        for (int mask = 0; mask < 8; mask++) {
            mmu.flushAll();
            for (int e = 0; e < 7; e++) {
                mmu.access(0, e, kRead);
                mmu.access(0x400, e, kRead);
            }
            Mmu all = mmu;
            all.flush(fc, mask);
            mmu.flush(fc, mask, 0x7ff);
            for (int e = 0; e < 7; e++) {
                bool same = true;
                for (int bit = 1; bit < 8; bit *= 2) same = same && (!(mask & bit) || (e & bit) == (fc & bit));
                check("page 0", all.ptest(0, e, false, 0).status & kStatusI, same ? kStatusI : 0);
                check("page 1", all.ptest(0x400, e, false, 0).status & kStatusI, same ? kStatusI : 0);
                check("page 0 with an address", mmu.ptest(0, e, false, 0).status & kStatusI, 0);
                check("page 1 with an address", mmu.ptest(0x400, e, false, 0).status & kStatusI, same ? kStatusI : 0);
            }
        }
    }

    NAME("PMOVE");
    for (int fd = 0; fd < 2; fd++) {
        const auto kept = [&]() {
            const bool hit = !(mmu.ptest(0, 1, false, 0).status & kStatusI);
            mmu.access(0, 1, kRead);
            return hit;
        };
        mmu.access(0, 1, kRead);
        if (fd) mmu.setTc(kExampleTc, false);
        else mmu.setTc(kExampleTc);
        check("TC", kept(), fd);
        mmu.setCrp(mmu.crp(), !fd);
        check("CRP", kept(), fd);
        if (fd) mmu.setSrp(mmu.srp(), false);
        else mmu.setSrp(mmu.srp());
        check("SRP", kept(), fd);
        mmu.setTt(0, 0, !fd);
        check("TT0", kept(), fd);
        if (fd) mmu.setTt(1, 0, false);
        else mmu.setTt(1, 0);
        check("TT1", kept(), fd);
    }
    NAME("reset");
    mmu.setTt(0, 0xff00ffff);
    mmu.setTc(kExampleTc);
    mmu.pload(0, 1, false);
    mmu.reset();
    check("TC", mmu.tc(), kExampleTc & 0x7fffffff);
    check("TT0", mmu.tt(0), 0xff000777);
    check("the ATC stays", mmu.ptest(0, 1, false, 0).status & kStatusI, 0); // UM 9-15
    check("no translation", mmu.access(0x123, 1, kRead).physical, 0x123);

    NAME("CPU space");
    mmu.setTc(kExampleTc);
    mmu.setTt(0, 0x00ff8507); // everything, with CI
    checkHit(mmu.access(0x22000, 7, kWrite), 0x22000, {});
    check("CIOUT", mmu.access(0x22000, 7, kWrite).cacheInhibit, false); // UM Figure 9-8
}

// ---- Transparent translation (UM 9-16, 9-17, 9-57 to 9-59) ----

void testTransparent() {
    TableMemory m; // all descriptors are invalid, so without a match every access is a fault
    Mmu mmu(m);
    mmu.setTc(kExampleTc);
    mmu.setCrp(root(0x10000, kShort));
    const auto kinds = [&](uint32_t address, int fc) { // which kinds of access match, a bit for each
        int result = 0;
        for (Kind kind : {kRead, kWrite, kReadModifyWrite}) {
            const Result r = mmu.access(address, fc, kind);
            check("fault", r.fault, !r.transparent);
            if (r.transparent) checkHit(r, address, {});
            result |= r.transparent ? 1 << kind : 0;
        }
        return (unsigned long)result;
    };
    NAME("user program space"); // the examples of UM 9-17
    mmu.setTt(0, 0x00ff8120);
    for (int fc = 0; fc < 7; fc++) check("kinds", kinds(0x12345678, fc), fc == 2 ? 7 : 0);
    NAME("supervisor data reads of $00000000-$0FFFFFFF");
    mmu.setTt(0, 0x000f8250);
    for (int fc = 0; fc < 7; fc++) check("kinds", kinds(0x0fffffff, fc), fc == 5 ? 1 : 0);
    check("above", kinds(0x10000000, 5), 0);
    NAME("writes");
    mmu.setTt(0, 0x12008050);
    check("kinds", kinds(0x12000000, 5), 2);
    check("below", kinds(0x11ffffff, 5), 0);
    check("above", kinds(0x13000000, 5), 0);
    check("PTESTR", mmu.ptest(0x12000000, 5, false, 0).status, kStatusB | kStatusI);
    checkTest(mmu.ptest(0x12000000, 5, true, 0), kStatusT, kStatusT, 0);
    check("a last descriptor with level 0", mmu.ptest(0x12000000, 5, true, 0).hasLast, false);
    checkTest(mmu.ptest(0x12000000, 5, true, 7), 1 | kStatusI, kIfInvalid, 0x10000 + 0x120 * 4); // T = 0
    NAME("disabled");
    mmu.setTt(0, 0x00ff0107);
    check("kinds", kinds(0, 5), 0);

    // Every bit of a mask on its own
    for (int bit = 0; bit < 8; bit++) {
        NAME("mask bit %d", bit);
        mmu.setTt(0, 0x5a008100 | 1u << (16 + bit) | 7);
        for (int other = 0; other < 8; other++) {
            check("kinds", kinds((0x5au ^ 1u << other) << 24, 1), other == bit ? 7 : 0);
        }
        if (bit >= 3) continue;
        mmu.setTt(0, 0x00ff8120 | 1u << bit);
        for (int fc = 0; fc < 7; fc++) check("kinds", kinds(0, fc), (fc | 1 << bit) == (2 | 1 << bit) ? 7 : 0);
    }

    NAME("both registers"); // CI of the ones that match (UM 9-17)
    for (int bits = 0; bits < 16; bits++) {
        mmu.setTt(0, 0x00ff0107 | (bits & 1 ? 0x8000 : 0) | (bits & 2 ? 0x0400 : 0));
        mmu.setTt(1, 0x00ff0107 | (bits & 4 ? 0x8000 : 0) | (bits & 8 ? 0x0400 : 0));
        const Result r = mmu.access(0x1234, 1, kRead);
        check("transparent", r.transparent, (bits & 5) != 0);
        check("CIOUT", r.cacheInhibit, (bits & 3) == 3 || (bits & 12) == 12);
    }
    NAME("with E = 0 in TC");
    mmu.setTt(0, 0x00ff8507);
    mmu.setTc(0);
    check("CIOUT", mmu.access(0x1234, 1, kRead).cacheInhibit, true);
}

// ---- TC (UM 9-10, 9-54, 9-62) ----

void testTc() {
    const struct {
        uint32_t tc;
        bool valid;
    } kCases[] = {
        {0x80a0ca00, true}, {0x81884444, true},
        {0x80a0ca0f, true},  // a field after a zero is not in the sum
        {0x80a0c0a0, false}, // so TIB = 0 ends it
        {0x80a0cb00, false}, {0x80a0c900, false}, {0x80a1ca00, false}, {0x80b0ca00, false},
        {0x80ff2000, true},  {0x80ff1100, true},  {0x80ff1000, false}, {0x80ff0200, false},
        {0x8080ff00, false}, {0x80d0559f, false}, {0x80d05590, true},
        {0x8070ca30, false}, // the sum is right, but PS = 7 is reserved
        {0x8000ff20, false}, {0x80000000, false},
    };
    TableMemory m;
    Mmu mmu(m);
    for (const auto& c : kCases) {
        NAME("TC %08lx", (unsigned long)c.tc);
        check("exception", mmu.setTc(c.tc), !c.valid);
        check("TC", mmu.tc(), c.valid ? c.tc : c.tc & 0x7fffffff);
        check("exception with E = 0", mmu.setTc(c.tc & 0x7fffffff), false);
    }
    NAME("unused bits");
    mmu.setTc(0x7fffffff);
    check("TC", mmu.tc(), 0x03ffffff);
    mmu.setCrp(~0ull);
    check("CRP", mmu.crp() == 0xffff0003fffffff0ull, true);
    mmu.setTt(1, 0xffffffff);
    check("TT1", mmu.tt(1), 0xffff8777);
    Random r(1);
    int levels[5] = {0};
    for (int i = 0; i < 20000; i++) {
        const uint32_t tc = randomTc(r);
        NAME("TC %08lx", (unsigned long)tc);
        check("exception", mmu.setTc(tc), false);
        int n = 0;
        while (n < 4 && (tc >> (12 - 4 * n) & 15)) n++;
        levels[n]++;
    }
    for (int n = 1; n <= 4; n++) check("a number of levels", levels[n] > 500, true);
}

// ---- Trees along the path of one address ----

struct Tree {
    // What PTEST with a level gives, after each descriptor, and the state at the end
    struct Point {
        uint32_t address;
        bool s, wp;
        size_t reads; // so far
    };
    std::vector<Point> points;
    Walk walk; // of an access that has no bus error
    bool limit = false, invalid = false, s = false, wp = false, m = false, ci = false, rootPage = false;
    uint32_t page = 0;
    int types = 0; // which cases it has, for the statistics
};

// The upper half of a long descriptor or root pointer, for this index
uint32_t limitFor(Random& r, uint32_t index, bool violate) {
    if (violate && index > 0 && r.chance(50)) return r.chance(50) ? index - 1 : (uint32_t)r.below((int)index);
    // A lower limit; an index has at most 15 bits, and the largest one can only be over an upper limit
    if (violate && index == 0x7fff) return index - 1;
    if (violate) return 0x8000 | (index + 1 + (uint32_t)r.below((int)(0x7fff - index)));
    if (r.chance(50)) return index + (r.chance(50) ? 0 : (uint32_t)r.below((int)(0x8000 - index)));
    return 0x8000 | (r.chance(50) ? index : (uint32_t)r.below((int)index + 1));
}

Tree build(Random& r, TableMemory& m, Mmu& mmu, uint32_t address, int fc, bool write) {
    Tree t;
    const uint32_t tc = randomTc(r);
    mmu.setTc(tc);
    const int pageBits = (int)(tc >> 20 & 15);
    const uint32_t inPage = (1u << pageBits) - 1;
    // The indexes: cut off the top of the address one after the other
    std::vector<uint32_t> indexes;
    std::vector<int> rest; // how many bits are left before each index
    const bool fcl = tc >> 24 & 1;
    int left = 32 - (int)(tc >> 16 & 15);
    if (fcl) {
        indexes.push_back((uint32_t)fc);
        rest.push_back(left);
    }
    for (int field = 12; field >= 0; field -= 4) {
        const int bits = (int)(tc >> field & 15);
        if (!bits) break;
        rest.push_back(left);
        indexes.push_back((uint32_t)((uint64_t)address << (32 - left) & 0xffffffff) >> (32 - bits));
        left -= bits;
    }
    uint32_t region = 0;
    const auto place = [&](uint32_t align) { return ++region << 24 | (r.next() & 0x7fffff & ~(align - 1)); };
    const bool user = fc < 4;
    const size_t count = indexes.size();

    bool isLong = r.chance(50);
    uint32_t table = place(16);
    const bool rootViolates = r.chance(4);
    uint64_t pointer;
    if (r.chance(5)) {
        t.rootPage = true;
        t.types |= 1;
        const uint32_t offset = r.next() & ~15u;
        pointer = (uint64_t)(limitFor(r, indexes[fcl ? 1 : 0], rootViolates) << 16 | 1) << 32 | offset;
        t.limit = rootViolates;
        t.m = write;
        t.page = ((address & ~inPage) + offset) & ~inPage;
    } else {
        const uint32_t limit = fcl ? r.next() & 0xffff : limitFor(r, indexes[0], rootViolates);
        t.limit = rootViolates && !fcl;
        pointer = (uint64_t)(limit << 16 | (isLong ? 3 : 2)) << 32 | table | (r.next() & 15);
    }
    // The other root pointer leads to nothing
    const uint64_t other = (uint64_t)(0x7fff0000 | (uint32_t)(1 + r.below(3))) << 32 | 0xff000000;
    const bool supervisorRoot = (tc >> 25 & 1) && !user;
    mmu.setCrp(supervisorRoot ? other : pointer);
    mmu.setSrp(supervisorRoot ? pointer : other);
    if (t.rootPage || t.limit) return t;

    size_t reads = 0;
    // Puts a descriptor into memory. plain: it has no bits but DT
    const auto put = [&](uint32_t at, bool lng, uint32_t type, uint32_t field, uint32_t limit, bool plain) {
        uint32_t bits = 0;
        bool s = false;
        const bool isPage = type == 1;
        if (!plain) {
            if (r.chance(50)) bits |= 8;
            if (r.chance(10)) bits |= 4;
            if (isPage && r.chance(50)) bits |= 0x10;
            if (isPage && r.chance(50)) bits |= 0x40;
            if (lng && r.chance(10)) s = true;
        }
        // Reserved and unused bits are not looked at (UM 9-23)
        uint32_t word;
        if (lng) {
            word = limit << 16 | (r.next() & 0xfe00) | (s ? 0x100 : 0) | bits | type;
            word |= r.next() & (isPage ? 0x00a0 : 0x00f0);
            if (plain) word |= r.next() & 0xfffffffc;
            m.words[at + 4] = field | (r.next() & (isPage ? 0xff : plain ? 3 : 15));
        } else {
            word = field | bits | type | (isPage ? r.next() & 0xa0 : 0);
        }
        m.words[at] = word;
        t.walk.push_back(rd(at, word));
        if (lng) t.walk.push_back(rd(at + 4, m.words[at + 4]));
        reads += lng ? 2 : 1;
        if (!plain) {
            uint32_t now = word;
            if (!(user && t.s)) now |= 8;
            t.s = t.s || s;
            t.wp = t.wp || (word & 4);
            if (isPage && write && !t.wp && !(user && t.s)) now |= 0x10;
            if (isPage) t.m = now & 0x10;
            if (isPage) t.ci = now & 0x40;
            if (now != word) t.walk.push_back(wr(at, now));
        }
        t.points.push_back(Tree::Point{at, t.s, t.wp, reads});
    };

    for (size_t i = 0; i < count; i++) {
        const bool last = i + 1 == count;
        uint32_t at = table + indexes[i] * (isLong ? 8 : 4);
        if (r.chance(4)) {
            put(at, isLong, 0, isLong ? r.next() : r.next() & ~3u, r.next() & 0xffff, true);
            t.invalid = true;
            t.types |= 2;
            return t;
        }
        const uint32_t frame = r.next() & 0xffffff00;
        if (last) {
            if (r.chance(25)) { // indirect
                const uint32_t target = place(4);
                const bool targetIsLong = r.chance(50);
                put(at, isLong, targetIsLong ? 3 : 2, target, 0, true);
                t.types |= targetIsLong ? 8 : 4;
                at = target;
                isLong = targetIsLong;
                if (r.chance(15)) {
                    const uint32_t type = (uint32_t)(r.below(3) * 3 % 4); // 0, 3 or 2
                    put(at, isLong, type, isLong ? r.next() : r.next() & ~3u, r.next() & 0xffff, true);
                    t.invalid = true;
                    t.types |= 16;
                    return t;
                }
            }
            put(at, isLong, 1, frame, r.next() & 0xffff, false);
            t.page = frame & ~inPage;
            t.types |= 32;
            return t;
        }
        const bool violates = isLong && r.chance(8);
        const uint32_t limit = limitFor(r, indexes[i + 1], violates);
        if (r.chance(8)) { // early termination: what is left of the address goes on top
            put(at, isLong, 1, frame, limit, false);
            t.limit = violates;
            t.page = ((frame & ~inPage) + ((uint32_t)(address & (((uint64_t)1 << rest[i + 1]) - 1)) & ~inPage));
            t.types |= violates ? 64 : 128;
            return t;
        }
        const bool nextIsLong = r.chance(50);
        table = place(16);
        put(at, isLong, nextIsLong ? 3 : 2, table, limit, false);
        if (violates) {
            t.limit = true;
            t.types |= 256;
            return t;
        }
        isLong = nextIsLong;
    }
    return t;
}

void testTrees() {
    int seen = 0, hits = 0, errors = 0;
    for (int n = 0; n < 40000; n++) {
        NAME("tree %d", n);
        Random r((uint64_t)n + 1000);
        TableMemory m;
        m.fill = 1; // an access in the wrong place finds a page descriptor
        Mmu mmu(m);
        const uint32_t address = r.next();
        const int fc = r.below(7);
        const Kind kind = (Kind)r.below(3);
        const Tree t = build(r, m, mmu, address, fc, kind != kRead);
        seen |= t.types;
        const std::map<uint32_t, uint32_t> before = m.words;
        const bool user = fc < 4;

        // PTEST first, at each level
        for (int level = 1; level <= 7; level++) {
            const TestResult got = mmu.ptest(address, fc, r.chance(50), level);
            const size_t count = t.points.size();
            size_t reads = count ? t.points[count - 1].reads : 0;
            if ((size_t)level < count) {
                const Tree::Point& p = t.points[(size_t)level - 1];
                checkTest(got, (uint16_t)(level | (user && p.s ? 0x2000 : 0) | (p.wp ? 0x0800 : 0)), kAll, p.address);
                reads = p.reads;
            } else if (t.invalid || (t.limit && !((size_t)level == count && count && !(t.types & 64)))) {
                checkTest(got, (uint16_t)(count | 0x0400 | (t.limit ? 0x4000 : 0)), kIfInvalid,
                          count ? t.points[count - 1].address : 0);
            } else {
                const bool isPage = !t.limit && !t.rootPage;
                const uint32_t last = count ? m.words[t.points[count - 1].address] : 0;
                checkTest(got, (uint16_t)(count | (user && t.s ? 0x2000 : 0) | (t.wp ? 0x0800 : 0) |
                                          (isPage && last & 0x10 ? 0x0200 : 0)),
                          kAll, count ? t.points[count - 1].address : 0);
            }
            Walk want;
            for (const WalkAccess& a : t.walk) {
                if (!a.write && want.size() < reads) want.push_back(a);
            }
            checkWalk(got.walk, want);
        }
        check("PTEST changes nothing", m.words == before, true);

        const bool fault = t.limit || t.invalid || (user && t.s) || (kind != kRead && t.wp);
        const Result got = mmu.access(address, fc, kind);
        if (fault) {
            checkFault(got, t.walk);
        } else {
            hits++;
            checkHit(got, t.page | (address & ((1u << (mmu.tc() >> 20 & 15)) - 1)), t.walk);
            check("CIOUT", got.cacheInhibit, t.ci);
        }
        std::map<uint32_t, uint32_t> after = before;
        for (const WalkAccess& a : t.walk) {
            if (a.write) after[a.address] = a.value;
        }
        check("memory", m.words == after, true);
        // The entry is there now
        const Result again = mmu.access(address, fc, kind);
        check("the same result", again.fault == got.fault && again.physical == got.physical, true);
        checkWalk(again.walk, {});

        // A bus error at each access
        for (size_t i = 0; i < t.walk.size(); i++) {
            NAME("tree %d, bus error at access %d", n, (int)i);
            m.words = before;
            m.accesses = 0;
            m.failAt = (int)i;
            mmu.flushAll();
            Walk want(t.walk.begin(), t.walk.begin() + (long)i + 1);
            if (!want.back().write) want.back().value = 0;
            checkFault(mmu.access(address, fc, kind), want);
            check("B", mmu.ptest(address, fc, false, 0).status, kStatusB | kStatusI);
            errors++;
        }
        // The same for PTEST
        size_t readsBefore = 0;
        for (size_t i = 0; i < t.points.size(); i++) {
            for (size_t j = readsBefore; j < t.points[i].reads; j++) {
                NAME("tree %d, bus error at read %d of PTEST", n, (int)j);
                m.words = before;
                m.accesses = 0;
                m.failAt = (int)j;
                mmu.options.countFailedTable = j & 1;
                const TestResult b = mmu.ptest(address, fc, false, 7);
                checkTest(b, (uint16_t)(0x8400 | (i + (j & 1))), kIfInvalid, i ? t.points[i - 1].address : 0);
                check("a last descriptor", b.hasLast, i > 0);
                check("accesses", b.walk.size(), j + 1);
            }
            readsBefore = t.points[i].reads;
        }
    }
    NAME("trees");
    check("cases", (unsigned long)seen, 511);
    check("successful searches", hits > 10000, true);
    check("bus errors", errors > 10000, true);
}

// ---- Memory with a seed: any address leads somewhere ----

void testSeed() {
    NAME("seeded memory");
    int faults = 0, longest = 0;
    for (int n = 1; n <= 200; n++) {
        Random r((uint64_t)n);
        TableMemory a, b;
        a.seed = b.seed = (uint64_t)n;
        Mmu x(a), y(b);
        const uint32_t tc = randomTc(r);
        const uint64_t crp = root(r.next(), 2 + r.below(2));
        for (Mmu* mmu : {&x, &y}) {
            mmu->setTc(tc);
            mmu->setCrp(crp);
            mmu->setSrp(crp ^ 0x1000000);
        }
        for (int i = 0; i < 100; i++) {
            const uint32_t address = r.next();
            const int fc = r.below(7);
            const Kind kind = (Kind)r.below(3);
            const Result p = x.access(address, fc, kind), q = y.access(address, fc, kind);
            check("the same result", p.fault == q.fault && p.physical == q.physical && p.walk == q.walk, true);
            faults += p.fault;
            if ((int)p.walk.size() > longest) longest = (int)p.walk.size();
        }
        check("the same memory", a.words == b.words, true);
        // PLOAD and PTEST work with E = 0. What they find with a TC that is not valid is undefined, but they end
        x.setTc(0x0080ffff);
        x.pload(r.next(), 1, true);
        check("levels", (x.ptest(r.next(), 1, false, 7).status & 7) <= 5, true);
    }
    check("faults and hits", faults > 2000 && faults < 18000, true);
    check("long searches", longest >= 12, true);
}

} // namespace

int main() {
    const struct {
        const char* name;
        void (*run)();
    } kTests[] = {{"example trees", testExamples},  {"number of accesses", testCounts},
                  {"limits", testLimits},           {"root pointers", testRoots},
                  {"protection and history", testBits}, {"ATC", testAtc},
                  {"transparent translation", testTransparent}, {"TC", testTc},
                  {"trees", testTrees},             {"seeded memory", testSeed}};
    int total = 0;
    for (const auto& t : kTests) {
        failures = 0;
        t.run();
        if (failures) printf("%-28s %d failures\n", t.name, failures);
        total += failures;
    }
    printf(total ? "%d failures\n" : "OK\n", total);
    return total ? 1 : 0;
}
