// Tests of the MMU reference model (mmu_model.h) itself, so that a test that compares a core with it can rely on it.
//
// The expected values come from the M68040 User's Manual (UM, Rev. 1): the example trees of UM 3-16 to 3-25, Table 3-1,
// and the branches of Figures 3-9, 3-10 and 3-22. The last part builds random trees along the path of one address, and
// lays down the expected accesses at the same time, with a bus error at each of them.
#include <stdio.h>
#include <string.h>

#include <vector>

#include "mmu_model.h"
#include "mmu_tables.h"

using namespace mmu040;

namespace {

int failures = 0;
char test[160]; // the name of the running test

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
                printf("%s%s %08lx %08lx", a.locked ? "L" : " ", a.write ? "write" : "read ", (unsigned long)a.address,
                       (unsigned long)a.value);
            } else {
                printf("%-24s", "-");
            }
        }
        printf("\n");
    }
}

WalkAccess rd(uint32_t address, uint32_t value) { return WalkAccess{address, false, false, value}; }
WalkAccess wr(uint32_t address, uint32_t value) { return WalkAccess{address, true, false, value}; }
WalkAccess lockedRd(uint32_t address, uint32_t value) { return WalkAccess{address, false, true, value}; }
WalkAccess lockedWr(uint32_t address, uint32_t value) { return WalkAccess{address, true, true, value}; }

void checkHit(const Result& r, uint32_t physical, const Walk& walk) {
    check("fault", r.fault, kNone);
    check("physical address", r.physical, physical);
    checkWalk(r.walk, walk);
}
void checkFault(const Result& r, Fault fault, const Walk& walk) {
    check("fault", r.fault, fault);
    checkWalk(r.walk, walk);
}
void checkTest(const TestResult& t, uint32_t status, uint32_t defined, const Walk& walk) {
    check("defined bits of the MMUSR", t.defined, defined);
    check("MMUSR", t.status & defined, status);
    checkWalk(t.walk, walk);
}
const uint32_t kAll = 0xffffffff, kNoBit12 = 0xffffefff, kIfInvalid = 0x0000080f;

// ---- The example trees. All translate $76543210 with pages of 8 KB: entries $3B, $15 and $01 ----

const uint32_t kExample = 0x76543210;

void testExamples() {
    {
        NAME("Figure 3-13"); // the text on 3-16 and the figure: supervisor mode. The page frame is ours
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x100ec, 0x00001800 | kTable}, {0x1854, 0x00003000 | kTable}, {0x3004, 0xabcde000 | kPage}};
        mmu.setTc(0xc000);
        mmu.setSrp(0x10000);
        mmu.setUrp(0x20000);
        const Walk walk = {rd(0x100ec, 0x1802), rd(0x1854, 0x3002),         wr(0x100ec, 0x180a),
                           rd(0x3004, 0xabcde001), wr(0x1854, 0x300a), lockedRd(0x3004, 0xabcde001),
                           lockedWr(0x3004, 0xabcde009)};
        checkHit(mmu.access(kExample, 5, kRead), 0xabcdf210, walk);
        checkHit(mmu.access(kExample, 5, kRead), 0xabcdf210, {});
        checkHit(mmu.access(0x76542000, 5, kRead), 0xabcde000, {});
        checkHit(mmu.access(0x76543fff, 5, kRead), 0xabcdffff, {});
        // The user's tree is another one
        checkFault(mmu.access(kExample, 1, kRead), kNotResident, {rd(0x200ec, 0)});
        // The first and the last entry of each table
        m.words[0x10000] = 0x2000 | kU | kTable;
        m.words[0x2000] = 0x4000 | kU | kTable;
        m.words[0x4000] = 0x00010000 | kU | kPage;
        m.words[0x101fc] = 0x2200 | kU | kTable;
        m.words[0x23fc] = 0x4080 | kU | kTable;
        m.words[0x40fc] = 0x00020000 | kU | kPage;
        checkHit(mmu.access(0, 5, kRead), 0x00010000,
                 {rd(0x10000, 0x200a), rd(0x2000, 0x400a), rd(0x4000, 0x00010009)});
        checkHit(mmu.access(0xffffffff, 5, kRead), 0x00021fff,
                 {rd(0x101fc, 0x220a), rd(0x23fc, 0x408a), rd(0x40fc, 0x00020009)});
    }
    {
        NAME("4 KB pages"); // entries $3B, $15 and $03 for the same address (UM 3-9)
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x100ec, 0x1800 | kU | kTable}, {0x1854, 0x3100 | kU | kTable}, {0x310c, 0xabcdf000 | kU | kPage},
                   {0x101fc, 0x2200 | kU | kTable}, {0x23fc, 0x4100 | kU | kTable}, {0x41fc, 0x00021000 | kU | kPage}};
        mmu.setTc(0x8000);
        mmu.setUrp(0x10000);
        checkHit(mmu.access(kExample, 1, kRead), 0xabcdf210,
                 {rd(0x100ec, 0x180a), rd(0x1854, 0x310a), rd(0x310c, 0xabcdf009)});
        checkHit(mmu.access(0xffffffff, 1, kRead), 0x00021fff,
                 {rd(0x101fc, 0x220a), rd(0x23fc, 0x410a), rd(0x41fc, 0x00021009)});
        checkFault(mmu.access(0x76542000, 1, kRead), kNotResident,
                   {rd(0x100ec, 0x180a), rd(0x1854, 0x310a), rd(0x3108, 0)});
    }
    {
        NAME("Reserved bits"); // X in table descriptors, UR in page descriptors: not used, and written back as they are
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x100ec, 0x000019f0 | 3}, {0x1854, 0x00003070 | 3}, {0x3004, 0xabcdf800 | 3}};
        mmu.setTc(0xc000);
        mmu.setUrp(0x101ff); // bits 8-0 are not there
        checkHit(mmu.access(kExample, 1, kWrite), 0xabcdf210,
                 {rd(0x100ec, 0x19f3), rd(0x1854, 0x3073), wr(0x100ec, 0x19fb), rd(0x3004, 0xabcdf803),
                  wr(0x1854, 0x307b), wr(0x3004, 0xabcdf81b)});
        // Bit 7 is in the address with pages of 8 KB, and not with pages of 4 KB
        m.words = {{0x100ec, 0x1800 | kU | kTable}, {0x1854, 0x3080 | kU | kTable}, {0x3084, 0xabcde000 | kU | kPage},
                   {0x300c, 0x00055000 | kU | kPage}};
        mmu.pflusha();
        checkHit(mmu.access(kExample, 1, kRead), 0xabcdf210,
                 {rd(0x100ec, 0x180a), rd(0x1854, 0x308a), rd(0x3084, 0xabcde009)});
        mmu.setTc(0x8000);
        mmu.pflusha();
        checkHit(mmu.access(kExample, 1, kRead), 0x00055210,
                 {rd(0x100ec, 0x180a), rd(0x1854, 0x308a), rd(0x300c, 0x00055009)});
    }
    {
        NAME("Figure 3-14"); // the page descriptor of two tasks at $80000010
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x100ec, 0x1800 | kU | kTable}, {0x1854, 0x3000 | kU | kTable}, {0x3004, 0x80000010 | kIndirect},
                   {0x200ec, 0x5800 | kU | kTable}, {0x5854, 0x6000 | kU | kTable}, {0x6004, 0x80000010 | kIndirect},
                   {0x80000010, 0xabcde000 | kPage}};
        mmu.setTc(0xc000);
        mmu.setUrp(0x10000);
        checkHit(mmu.access(kExample, 1, kRead), 0xabcdf210,
                 {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x3004, 0x80000012), rd(0x80000010, 0xabcde001),
                  lockedRd(0x80000010, 0xabcde001), lockedWr(0x80000010, 0xabcde009)});
        mmu.setUrp(0x20000);
        mmu.pflusha();
        checkHit(mmu.access(kExample, 1, kWrite), 0xabcdf210,
                 {rd(0x200ec, 0x580a), rd(0x5854, 0x600a), rd(0x6004, 0x80000012), rd(0x80000010, 0xabcde009),
                  wr(0x80000010, 0xabcde019)});
        // An indirect descriptor that points to another one is invalid (UM 3-17), and so is one to an invalid one
        for (uint32_t type : {0u, 2u}) {
            m.words[0x80000010] = 0xabcde000 | type;
            mmu.pflusha();
            const Walk walk = {rd(0x200ec, 0x580a), rd(0x5854, 0x600a), rd(0x6004, 0x80000012),
                               rd(0x80000010, 0xabcde000 | type)};
            checkFault(mmu.access(kExample, 1, kRead), kNotResident, walk);
            checkTest(mmu.ptest(kExample, 1, false), 0, kIfInvalid, walk);
        }
        // Bits 3 and 2 of an indirect descriptor are in the address, and not U and W
        m.words[0x6004] = 0x80000010 | kW | kIndirect;
        m.words[0x80000014] = 0x00066000 | kU | kM | kPage;
        mmu.pflusha();
        checkHit(mmu.access(kExample, 1, kWrite), 0x00067210,
                 {rd(0x200ec, 0x580a), rd(0x5854, 0x600a), rd(0x6004, 0x80000016), rd(0x80000014, 0x00066019)});
    }
    {
        NAME("Figure 3-15"); // a pointer table of two tasks, write protected for task A
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x100ec, 0x1800 | kU | kW | kTable}, {0x200ec, 0x1800 | kU | kTable},
                   {0x1854, 0x3000 | kU | kTable},       {0x3004, 0xabcde000 | kU | kPage}};
        mmu.setTc(0xc000);
        mmu.setUrp(0x10000);
        const Walk a = {rd(0x100ec, 0x180e), rd(0x1854, 0x300a), rd(0x3004, 0xabcde009)};
        checkFault(mmu.access(kExample, 1, kWrite), kWriteProtected, a);
        checkHit(mmu.access(kExample, 1, kRead), 0xabcdf210, {});
        mmu.setUrp(0x20000);
        mmu.pflusha();
        checkHit(mmu.access(kExample, 1, kWrite), 0xabcdf210,
                 {rd(0x200ec, 0x180a), rd(0x1854, 0x300a), rd(0x3004, 0xabcde009), wr(0x3004, 0xabcde019)});
    }
    {
        NAME("Figure 3-16"); // invalid table descriptors: UDT is 0 or 1. The other bits are not used, and stay
        for (uint32_t type : {0u, 1u}) {
            TableMemory m;
            Mmu mmu(m);
            m.words = {{0x100e8, 0xfffffffc | type}, {0x100ec, 0x1800 | kTable}, {0x1850, 0xfffffffc | type}};
            mmu.setTc(0xc000);
            mmu.setUrp(0x10000);
            const Walk root = {rd(0x100e8, 0xfffffffc | type)}; // its W does not count
            checkFault(mmu.access(0x74543210, 1, kWrite), kNotResident, root);
            checkTest(mmu.ptest(0x74543210, 1, true), 0, kIfInvalid, root);
            checkFault(mmu.access(0x76503210, 1, kWrite), kNotResident,
                       {rd(0x100ec, 0x1802), rd(0x1850, 0xfffffffc | type), wr(0x100ec, 0x180a)});
        }
    }
    {
        NAME("Figure 3-19"); // W in the root table and S in the pages: four kinds of pages with one tree
        TableMemory m;
        Mmu mmu(m);
        m.words = {{0x10000, 0x1000 | kU | kW | kTable}, {0x10004, 0x1200 | kU | kTable},
                   {0x10008, 0x1400 | kU | kW | kTable}, {0x1000c, 0x1600 | kU | kTable},
                   {0x1000, 0x3000 | kU | kTable},       {0x1200, 0x3000 | kU | kTable},
                   {0x1400, 0x3100 | kU | kTable},       {0x1600, 0x3100 | kU | kTable},
                   {0x3000, 0x00050000 | kU | kS | kPage}, {0x3100, 0x00060000 | kU | kPage}};
        mmu.setTc(0x8000);
        mmu.setUrp(0x10000);
        mmu.setSrp(0x10000);
        static const struct {
            uint32_t logical;
            Fault userRead, userWrite, read, write;
        } pages[] = {{0x00000000, kSupervisorOnly, kSupervisorOnly, kNone, kWriteProtected},
                     {0x02000000, kSupervisorOnly, kSupervisorOnly, kNone, kNone},
                     {0x04000000, kNone, kWriteProtected, kNone, kWriteProtected},
                     {0x06000000, kNone, kNone, kNone, kNone}};
        for (const auto& p : pages) {
            check("user read", mmu.access(p.logical, 1, kRead).fault, p.userRead);
            check("user write", mmu.access(p.logical, 1, kWrite).fault, p.userWrite);
            if (p.userWrite == kSupervisorOnly && p.logical == 0) check("M", m.words[0x3000], 0x00050089);
            check("supervisor read", mmu.access(p.logical, 5, kRead).fault, p.read);
            check("supervisor write", mmu.access(p.logical, 5, kWrite).fault, p.write);
        }
        check("M is set by the supervisor, in the second page", m.words[0x3000], 0x00050099);
    }
}

// ---- Table 3-1, all rows as printed ----

// Those with U = 0 and M = 1 are for descriptors that software must not have (UM 3-12)

void testTable31() {
    enum Operation { LOCKED, WRITE, NONE };
    static const struct {
        int u, m, wp; // wp = -1: X
        bool write;
        Operation operation;
        int newU, newM;
    } rows[] = {
        {0, 0, -1, false, LOCKED, 1, 0}, {0, 1, -1, false, LOCKED, 1, 1}, {1, 0, -1, false, NONE, 1, 0},
        {1, 1, -1, false, NONE, 1, 1},   {0, 0, 0, true, WRITE, 1, 1},    {0, 1, 0, true, LOCKED, 1, 1},
        {1, 0, 0, true, WRITE, 1, 1},    {1, 1, 0, true, NONE, 1, 1},     {0, 0, 1, true, LOCKED, 1, 0},
        {0, 1, 1, true, LOCKED, 1, 1},   {1, 0, 1, true, NONE, 1, 0},     {1, 1, 1, true, NONE, 1, 1},
    };
    int number = 0;
    for (const auto& row : rows) {
        number++;
        for (int protect = 0; protect < 8; protect++) { // W of the root, pointer and page descriptor
            if (row.wp >= 0 && row.wp != (protect ? 1 : 0)) continue;
            for (int variant = 0; variant < 16; variant++) {
                const bool indirect = variant & 1, large = variant & 2;
                const bool instruction = variant & 4, supervisor = variant & 8;
                for (int kind = row.write ? 1 : 0; kind <= (row.write ? 3 : 1); kind++) { // the last one: PTEST
                    const bool ptest = kind == (row.write ? 3 : 1);
                    NAME("Table 3-1, row %d, W %d, variant %d, kind %d", number, protect, variant, kind);
                    TableMemory m;
                    Mmu mmu(m);
                    const uint32_t at = indirect ? 0x7ffc : large ? 0x3004 : 0x300c;
                    const uint32_t root = 0x1800u | (protect & 1 ? kW : 0) | kU | kTable;
                    const uint32_t pointer = 0x3000u | (protect & 2 ? kW : 0) | kU | kTable;
                    const uint32_t rest = 0xabcde000u | (protect & 4 ? 4u : 0u) | kPage;
                    const uint32_t before = rest | (row.u ? 8u : 0u) | (row.m ? 0x10u : 0u);
                    const uint32_t after = rest | (row.newU ? 8u : 0u) | (row.newM ? 0x10u : 0u);
                    m.words[0x100ec] = root;
                    m.words[0x1854] = pointer;
                    m.words[large ? 0x3004 : 0x300c] = 0x7ffc | kIndirect;
                    m.words[at] = before;
                    mmu.setTc(large ? 0xc000 : 0x8000);
                    mmu.setUrp(supervisor ? 0 : 0x10000);
                    mmu.setSrp(supervisor ? 0x10000 : 0);
                    Walk walk = {rd(0x100ec, root), rd(0x1854, pointer)};
                    if (indirect) walk.push_back(rd(large ? 0x3004 : 0x300c, 0x7ffe));
                    walk.push_back(rd(at, before));
                    if (row.operation == LOCKED) {
                        walk.push_back(lockedRd(at, before));
                        walk.push_back(lockedWr(at, after));
                    }
                    if (row.operation == WRITE) walk.push_back(wr(at, after));
                    const int fc = (supervisor ? 4 : 0) + (instruction ? 2 : 1);
                    if (ptest) {
                        checkTest(mmu.ptest(kExample, fc, row.write),
                                  0xabcde000u | (row.newM ? 0x10u : 0u) | (protect ? 4u : 0u) | 1u,
                                  large ? kNoBit12 : kAll, walk);
                    } else {
                        const Result r = mmu.access(kExample, fc, (Kind)kind);
                        if (row.write && protect) {
                            checkFault(r, kWriteProtected, walk);
                        } else {
                            checkHit(r, large ? 0xabcdf210 : 0xabcde210, walk);
                        }
                    }
                    check("the descriptor", m.words[at], after);
                    // The entry is there after all of them
                    check("accesses of a read", mmu.access(kExample, fc, kRead).walk.size(), 0);
                }
            }
        }
    }
}

// A tree for the addresses $00000000-$0003FFFF: page n is at $01000000 + n x the page size, with `bits`
void smallTree(TableMemory& m, Mmu& mmu, bool large, uint32_t bits) {
    m.words[0x10000] = 0x2000 | kU | kTable;
    m.words[0x2000] = 0x3000 | kU | kTable;
    const uint32_t size = large ? 0x2000 : 0x1000;
    for (uint32_t i = 0; i < 0x40000 / size; i++) m.words[0x3000 + 4 * i] = (0x01000000 + i * size) | bits;
    mmu.setTc(large ? 0xc000 : 0x8000);
    mmu.setUrp(0x10000);
    mmu.setSrp(0x10000);
}

// ---- The S bit, which Figure 3-10 and Table 3-1 leave out ----

void testSupervisorOnly() {
    for (int bits = 0; bits < 8; bits++) { // U, M and W
        for (int write = 0; write < 2; write++) {
            for (int option = 0; option < 2; option++) {
                NAME("S = 1, UMW %d, write %d, option %d", bits, write, option);
                TableMemory m;
                Mmu mmu(m);
                mmu.options.usedInViolatingPage = option;
                const uint32_t page = kS | kPage | (bits & 4 ? kU : 0) | (bits & 2 ? kM : 0) | (bits & 1 ? kW : 0);
                smallTree(m, mmu, false, page);
                const uint32_t before = 0x01000000 | page;
                Walk walk = {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, before)};
                const bool update = !(bits & 4) && option;
                if (update) {
                    walk.push_back(lockedRd(0x3000, before));
                    walk.push_back(lockedWr(0x3000, before | kU));
                }
                checkFault(mmu.access(0, 1, write ? kWrite : kRead), kSupervisorOnly, walk);
                check("the descriptor: M is not set", m.words[0x3000], before | (update ? kU : 0));
                checkFault(mmu.access(0, 1, write ? kWrite : kRead), kSupervisorOnly, {});
                // "Setting this bit does not indicate that a violation has occurred" (UM 3-7)
                const uint32_t status = 0x01000000u | kS | (page & (kM | kW)) | kStatusR;
                const TestResult t = mmu.ptest(0, 1, write != 0);
                check("MMUSR", t.status, status);
                check("defined bits", t.defined, kAll);
                check("the descriptor after PTEST", m.words[0x3000], before | (update ? kU : 0));
                // The supervisor may
                check("supervisor", mmu.access(0, 5, kRead).fault, kNone);
                check("supervisor write", mmu.access(0, 5, kWrite).fault, bits & 1 ? kWriteProtected : kNone);
            }
        }
    }
}

// ---- The ATCs ----

int entries(const Mmu& mmu) {
    int n = 0;
    for (const auto& cache : mmu.atc) {
        for (const auto& ways : cache) {
            for (const Entry& e : ways) n += e.valid;
        }
    }
    return n;
}

void testAtc() {
    {
        NAME("Attributes");
        for (uint32_t i = 0; i < 16; i++) {
            TableMemory m;
            Mmu mmu(m);
            smallTree(m, mmu, false, kU | kPage);
            m.words[0x3000] = 0x01000000 | (i & 3) << 5 | (i >> 2) << 8 | kU | kPage;
            for (int again = 0; again < 2; again++) {
                const Result r = mmu.access(0x123, 1, kRead);
                check("cache mode", (unsigned long)r.cacheMode, i & 3);
                check("user attributes", (unsigned long)r.userAttributes, i >> 2);
                check("physical address", r.physical, 0x01000123);
                check("function code", (unsigned long)r.fc, 1);
                check("transparent", r.transparent, false);
            }
            checkTest(mmu.ptest(0x123, 1, false), 0x01000001 | (i & 3) << 5 | (i >> 2) << 8, kAll,
                      {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, m.words[0x3000])});
        }
    }
    {
        NAME("The write to a page with M = 0"); // UM 3-27
        for (Kind kind : {kWrite, kReadModifyWrite}) {
            TableMemory m;
            Mmu mmu(m);
            smallTree(m, mmu, false, kU | kPage);
            check("fault", mmu.access(0, 1, kRead).fault, kNone);
            const Walk walk = {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0x01000009), wr(0x3000, 0x01000019)};
            checkHit(mmu.access(0, 1, kind), 0x01000000, walk);
            check("one entry, written over", (unsigned long)entries(mmu), 1);
            checkHit(mmu.access(0, 1, kind), 0x01000000, {});
            // "with the current page descriptor information"
            mmu.pflusha();
            m.words[0x3000] = 0x01000000 | kU | kPage;
            mmu.access(0, 1, kRead);
            m.words[0x3000] = 0x05000000 | kU | kW | kPage;
            checkFault(mmu.access(0, 1, kind), kWriteProtected,
                       {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0x0500000d)});
            checkHit(mmu.access(0, 1, kRead), 0x05000000, {});
            mmu.pflusha();
            m.words[0x3000] = 0x01000000 | kU | kPage;
            mmu.access(0, 1, kRead);
            m.words[0x3000] = 0;
            checkFault(mmu.access(0, 1, kind), kNotResident,
                       {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0)});
            checkFault(mmu.access(0, 1, kRead), kNotResident, {});
            check("one entry", (unsigned long)entries(mmu), 1);
        }
    }
    {
        NAME("An entry of an unsuccessful search stays"); // UM 3-30
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, 0);
        check("fault", mmu.access(0, 1, kRead).fault, kNotResident);
        m.words[0x3000] = 0x01000000 | kU | kPage;
        checkFault(mmu.access(0, 1, kRead), kNotResident, {});
        checkFault(mmu.access(0, 1, kWrite), kNotResident, {});
        mmu.pflushn(0, 1); // it is not global
        checkHit(mmu.access(0, 1, kRead), 0x01000000,
                 {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0x01000009)});
        // G of an invalid descriptor does not count (UM 3-14)
        m.words[0x3004] = kG;
        check("fault", mmu.access(0x1000, 1, kRead).fault, kNotResident);
        mmu.pflushan();
        check("no entry", (unsigned long)entries(mmu), 0);
    }
    {
        NAME("The tag"); // instruction and data, FC2, address
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kU | kPage);
        for (int fc : {1, 2, 5, 6}) {
            check("a search for each", mmu.access(0x5000, fc, kRead).walk.size(), 3);
            check("a hit", mmu.access(0x5fff, fc, kRead).walk.size(), 0);
        }
        check("entries", (unsigned long)entries(mmu), 4);
        m.words[0x10000 + 4 * 0x40] = 0x2000 | kU | kTable;
        check("another address with the same set", mmu.access(0x80005000, 1, kRead).walk.size(), 3);
    }
    for (int large = 0; large < 2; large++) {
        NAME("The sets, page size %d", large); // UM 3-28
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, large, kU | kPage);
        const uint32_t size = large ? 0x2000 : 0x1000;
        // 32 pages take two ways of each of the 16 sets, 4 trees of 8 MB take the others
        for (uint32_t i = 0; i < 32; i++) check("a search", mmu.access(i * size, 1, kRead).walk.size(), 3);
        m.words[0x10004] = 0x2000 | kU | kTable;
        for (uint32_t i = 0; i < 32; i++) check("a search", mmu.access(0x02000000 + i * size, 1, kRead).walk.size(), 3);
        check("entries", (unsigned long)entries(mmu), 64);
        for (uint32_t i = 0; i < 64; i++) {
            const uint32_t logical = (i & 32 ? 0x02000000 : 0) + (i & 31) * size;
            checkHit(mmu.access(logical + 4, 1, kRead), 0x01000000 + (i & 31) * size + 4, {});
            check("replaced", mmu.replaced(logical, 1), false);
        }
        // One more: one of the four entries of the set goes, whatever the counter is
        for (int start = 0; start < 4; start++) {
            Mmu copy = mmu;
            copy.counter[Mmu::kData] = start;
            m.words[0x10008] = 0x2000 | kU | kTable;
            check("a search", copy.access(0x04000000 + 3 * size, 1, kRead).walk.size(), 3);
            check("a hit", copy.access(0x04000000 + 3 * size, 1, kRead).walk.size(), 0);
            check("entries", (unsigned long)entries(copy), 64);
            int gone = 0;
            for (uint32_t i = 0; i < 64; i++) {
                const uint32_t logical = (i & 32 ? 0x02000000 : 0) + (i & 31) * size;
                if (!copy.lookup(logical, 1)) {
                    gone++;
                    check("the set", i & 15, 3);
                }
                check("replaced", copy.replaced(logical, 1), (i & 15) == 3);
                check("replaced, the other ATC", copy.replaced(logical, 2), false);
            }
            check("one is gone", (unsigned long)gone, 1);
            copy.pflushan();
            check("still open", copy.replaced(3 * size, 1), true);
            copy.pflusha();
            check("known again", copy.replaced(3 * size, 1), false);
        }
        // An entry that is not valid is taken first
        for (uint32_t i = 0; i < 4; i++) {
            Mmu copy = mmu;
            const uint32_t flushed = (i & 2 ? 0x02000000 : 0) + (i & 1 ? 19 : 3) * size;
            copy.pflush(flushed, 1);
            check("entries", (unsigned long)entries(copy), 63);
            copy.access(0x04000000 + 3 * size, 1, kRead);
            check("entries", (unsigned long)entries(copy), 64);
            check("replaced", copy.replaced(3 * size, 1), false);
        }
    }
    {
        NAME("The bits of the registers"); // UM Figures 3-3 to 3-5. Software must write zeros to the others
        TableMemory m;
        Mmu mmu(m);
        mmu.setTc(0xffffffff);
        mmu.setUrp(0xffffffff);
        mmu.setSrp(0xffffffff);
        check("TC", mmu.tc(), 0xc000);
        check("URP", mmu.urp(), 0xfffffe00);
        check("SRP", mmu.srp(), 0xfffffe00);
        for (int i = 0; i < 4; i++) {
            mmu.setTt(i >> 1, i & 1, 0xffffffff);
            check("TTR", mmu.tt(i >> 1, i & 1), 0xffffe364);
        }
    }
    {
        NAME("Registers do not flush"); // UM 3-34
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kU | kPage);
        mmu.access(0, 1, kRead);
        mmu.setUrp(0x50000);
        mmu.setSrp(0x50000);
        mmu.setTc(0);
        mmu.setTt(0, 0, 0xffffffff);
        mmu.setTt(0, 0, 0);
        mmu.setTc(0x8000);
        checkHit(mmu.access(0, 1, kRead), 0x01000000, {});
        // Nor does a reset (UM 3-31), although software has to flush before it sets E again
        mmu.setTt(0, 0, 0xffffffff);
        mmu.setTt(1, 1, 0xffffffff);
        mmu.setTc(0xffffffff);
        check("TC", mmu.tc(), 0xc000);
        mmu.reset();
        check("TC", mmu.tc(), 0x4000);
        check("DTT0", mmu.tt(0, 0), 0xffff6364);
        check("ITT1", mmu.tt(1, 1), 0xffff6364);
        check("URP", mmu.urp(), 0x50000);
        check("SRP", mmu.srp(), 0x50000);
        checkHit(mmu.access(0x123, 1, kWrite), 0x123, {});
        mmu.setTc(0x8000);
        checkHit(mmu.access(0, 1, kRead), 0x01000000, {});
    }
}

void testFlush() {
    // Pages 0 and 1, page 1 is global. Each for the four function codes
    static const int codes[] = {1, 2, 5, 6};
    enum { PFLUSHA, PFLUSHAN, PFLUSH, PFLUSHN };
    for (int large = 0; large < 2; large++) {
        for (int operation = 0; operation < 4; operation++) {
            for (int fc = 0; fc < 8; fc++) {
                for (uint32_t page = 0; page < 2; page++) {
                    NAME("PFLUSH, operation %d, page size %d, DFC %d, page %lu", operation, large, fc,
                         (unsigned long)page);
                    TableMemory m;
                    Mmu mmu(m);
                    smallTree(m, mmu, large, kU | kPage);
                    m.words[0x3004] |= kG;
                    const uint32_t size = large ? 0x2000 : 0x1000;
                    for (int c : codes) {
                        for (uint32_t p = 0; p < 2; p++) mmu.access(p * size, c, kRead);
                    }
                    if (operation == 3) mmu.setTc(mmu.tc() & ~kTcE); // it works whatever E is (UM 3-4)
                    const uint32_t address = page * size + size - 1;
                    if (operation == PFLUSHA) mmu.pflusha();
                    if (operation == PFLUSHAN) mmu.pflushan();
                    if (operation == PFLUSH) mmu.pflush(address, fc);
                    if (operation == PFLUSHN) mmu.pflushn(address, fc);
                    if (operation >= PFLUSH && (fc & 3) % 3 == 0) continue; // not defined
                    for (int c : codes) {
                        for (uint32_t p = 0; p < 2; p++) {
                            bool stays = false;
                            if (operation == PFLUSHAN) stays = p == 1;
                            if (operation == PFLUSH) stays = p != page || (c & 4) != (fc & 4);
                            if (operation == PFLUSHN) stays = p != page || (c & 4) != (fc & 4) || p == 1;
                            check("the entry is there", mmu.lookup(p * size, c) != nullptr, stays);
                        }
                    }
                }
            }
        }
    }
}

// ---- Transparent translation ----

void testTransparent() {
    static const struct {
        const char* name;
        uint32_t tt, logical;
        int fc;
        bool match;
    } cases[] = {
        // The two examples on UM 3-30. The first one: the user address space
        {"user space", 0x00ff8000, 0x00000000, 1, true},
        {"user space", 0x00ff8000, 0xffffffff, 1, true},
        {"user space", 0x00ff8000, 0x12345678, 5, false},
        // Supervisor accesses of $00000000-$0FFFFFFF, write protected
        {"supervisor space", 0x000fa004, 0x00000000, 5, true},
        {"supervisor space", 0x000fa004, 0x0fffffff, 5, true},
        {"supervisor space", 0x000fa004, 0x10000000, 5, false},
        {"supervisor space", 0x000fa004, 0x80000000, 5, false},
        {"supervisor space", 0x000fa004, 0x00000000, 1, false},
        {"16 MB", 0x5a00c000, 0x5a000000, 1, true},
        {"16 MB", 0x5a00c000, 0x5affffff, 5, true},
        {"16 MB", 0x5a00c000, 0x5b000000, 5, false},
        {"16 MB", 0x5a00c000, 0x59ffffff, 5, false},
        {"S = 3", 0x5a00e000, 0x5a000000, 1, true},
        {"S = 3", 0x5a00e000, 0x5a000000, 5, true},
        {"E = 0", 0x5a004000, 0x5a000000, 5, false},
    };
    for (const auto& c : cases) {
        for (int instruction = 0; instruction < 2; instruction++) {
            for (int index = 0; index < 2; index++) {
                for (int enabled = 0; enabled < 2; enabled++) { // TC.E has nothing to do with it (UM 3-5)
                    NAME("TTR %d, %s, %08lx, FC2 %d, TC.E %d", index, c.name, (unsigned long)c.logical, c.fc >> 2,
                         enabled);
                    TableMemory m;
                    Mmu mmu(m);
                    mmu.setTc(enabled ? 0x8000 : 0);
                    mmu.setTt(instruction, index, c.tt | 0x260); // U1, CM = 3
                    const int fc = instruction ? c.fc + 1 : c.fc;
                    const bool wp = c.match && c.tt & 4;
                    const Fault otherwise = enabled ? kNotResident : kNone; // the tables are empty
                    const Result r = mmu.access(c.logical, fc, kRead);
                    check("read", r.fault, c.match ? kNone : otherwise);
                    check("transparent", r.transparent, c.match);
                    check("accesses", r.walk.size(), !c.match && enabled);
                    if (!r.fault) {
                        check("address", r.physical, c.logical);
                        check("cache mode", (unsigned long)r.cacheMode, c.match ? 3 : 0);
                        check("user attributes", (unsigned long)r.userAttributes, c.match ? 2 : 0);
                    }
                    for (Kind kind : {kWrite, kReadModifyWrite})
                        check("write", mmu.access(c.logical, fc, kind).fault,
                              wp ? kTransparentProtected : c.match ? kNone : otherwise);
                    // The registers of the other unit
                    check("the other unit", mmu.access(c.logical, fc ^ 3, kRead).transparent, false);
                }
            }
        }
    }
    {
        NAME("Every bit of base and mask");
        TableMemory m;
        Mmu mmu(m);
        for (int bit = 0; bit < 8; bit++) {
            for (int masked = 0; masked < 2; masked++) {
                for (int address = 0; address < 2; address++) {
                    for (int base = 0; base < 2; base++) {
                        mmu.setTt(0, 0, (uint32_t)base << (24 + bit) | (uint32_t)masked << (16 + bit) | 0xc000);
                        check("match", mmu.access((uint32_t)address << (24 + bit), 1, kRead).transparent,
                              masked || address == base);
                    }
                }
            }
        }
    }
    {
        NAME("Both match"); // the first one counts (UM 3-30)
        TableMemory m;
        Mmu mmu(m);
        mmu.setTt(0, 0, 0x00ffc120);
        mmu.setTt(0, 1, 0x00ffc244);
        Result r = mmu.access(0x1234, 1, kWrite);
        check("fault", r.fault, kNone);
        check("cache mode", (unsigned long)r.cacheMode, 1);
        check("user attributes", (unsigned long)r.userAttributes, 1);
        mmu.setTt(0, 0, 0x00ffc244);
        mmu.setTt(0, 1, 0x00ffc120);
        check("fault", mmu.access(0x1234, 1, kWrite).fault, kTransparentProtected);
        check("cache mode", (unsigned long)mmu.access(0x1234, 1, kRead).cacheMode, 2);
    }
    {
        NAME("A TTR comes before the ATC");
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kU | kPage);
        checkHit(mmu.access(0, 1, kRead), 0x01000000,
                 {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0x01000009)});
        mmu.setTt(0, 0, 0x0000c000);
        checkHit(mmu.access(0, 1, kRead), 0, {});
        mmu.setTt(0, 0, 0);
        checkHit(mmu.access(0, 1, kRead), 0x01000000, {});
    }
    {
        NAME("Translation off"); // UM 3-4
        TableMemory m;
        Mmu mmu(m);
        mmu.setTc(0x4000);
        for (int fc : {1, 2, 5, 6}) {
            for (Kind kind : {kRead, kWrite, kReadModifyWrite}) {
                const Result r = mmu.access(0x89abcdef, fc, kind);
                checkHit(r, 0x89abcdef, {});
                check("cache mode", (unsigned long)r.cacheMode, 0);
                check("user attributes", (unsigned long)r.userAttributes, 0);
            }
        }
        check("no entry", (unsigned long)entries(mmu), 0);
    }
}

// ---- MOVES, Table 3-2 ----

void testMoves() {
    static const struct {
        bool alternate;
        int tm;
    } rows[] = {{true, 0}, {false, 1}, {false, 1}, {true, 3}, {true, 4}, {false, 5}, {false, 5}, {true, 7}};
    for (int fc = 0; fc < 8; fc++) {
        NAME("MOVES, function code %d", fc);
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kU | kM | kPage);
        mmu.setTt(1, 0, 0x00ffc000); // of the instruction unit: not used
        const Result r = mmu.moves(0x2345, fc, kWrite);
        check("alternate", r.alternate, rows[fc].alternate);
        check("function code", (unsigned long)r.fc, (unsigned long)rows[fc].tm);
        check("fault", r.fault, kNone);
        check("address", r.physical, rows[fc].alternate ? 0x2345 : 0x01002345);
        check("accesses", r.walk.size(), rows[fc].alternate ? 0 : 3);
        if (rows[fc].alternate) continue;
        check("in the data ATC", mmu.lookup(0x2345, rows[fc].tm) != nullptr, true);
        check("not in the other one", mmu.lookup(0x2345, rows[fc].tm + 1) != nullptr, false);
        check("a read", mmu.moves(0x2346, fc, kRead).physical, 0x01002346);
        // The faults, which have the converted function code (UM 3-22)
        for (int i = 0; i < 4; i++) {
            mmu.pflusha();
            mmu.setTt(0, 0, i == 3 ? 0x00ffc004 : 0);
            m.words[0x3008] = i == 0 ? 0 : 0x01002000 | kU | kPage | (i == 1 ? kS : i == 2 ? kW : 0);
            const Fault want = i == 0   ? kNotResident
                               : i == 1 ? (fc & 4 ? kNone : kSupervisorOnly)
                               : i == 2 ? kWriteProtected
                                        : kTransparentProtected;
            const Result f = mmu.moves(0x2345, fc, kWrite);
            check("fault", f.fault, want);
            check("function code of a fault", (unsigned long)f.fc, (unsigned long)rows[fc].tm);
        }
        const Result t = mmu.moves(0x2345, fc, kRead);
        check("through DTT0", t.transparent, true);
        check("through DTT0: address", t.physical, 0x2345);
    }
}

// ---- PTEST. Its searches are also in the tests above ----

void testPtest() {
    const Walk walk = {rd(0x10000, 0x200a), rd(0x2000, 0x300a), rd(0x3000, 0x01000409)};
    for (int fc : {1, 2, 5, 6}) {
        NAME("PTEST, DFC %d", fc);
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kG | kU | kPage);
        mmu.access(0, fc, kRead);
        // The entry is flushed first, and there is a new one afterwards (PRM 6-70)
        checkTest(mmu.ptest(0x123, fc, false), 0x01000401, kAll, walk);
        checkHit(mmu.access(0, fc, kRead), 0x01000000, {});
        m.words[0x3000] = 0x07000000 | kU | kPage;
        mmu.ptest(0, fc, false);
        checkHit(mmu.access(0, fc, kRead), 0x07000000, {});
        check("one entry", (unsigned long)entries(mmu), 1);
        for (int other : {1, 2, 5, 6}) check("where it is", mmu.lookup(0, other) != nullptr, other == fc);
        // PTESTW sets M in all three places
        check("MMUSR", mmu.ptest(0, fc, true).status, 0x07000011);
        check("the descriptor", m.words[0x3000], 0x07000019);
        checkHit(mmu.access(0, fc, kWrite), 0x07000000, {});
    }
    for (int option = 0; option < 2; option++) {
        for (int instruction = 0; instruction < 2; instruction++) {
            NAME("PTEST and a TTR, option %d, unit %d", option, instruction);
            TableMemory m;
            Mmu mmu(m);
            mmu.options.ptestFlushesIfTransparent = option;
            smallTree(m, mmu, false, kG | kU | kPage);
            const int fc = 1 + instruction;
            mmu.access(0, fc, kRead);
            mmu.setTt(instruction, 1, 0x0000c364);
            checkTest(mmu.ptest(0, fc, true), 3, kAll, {}); // also with W = 1
            check("the entry", mmu.lookup(0, fc) != nullptr, !option);
            check("the other unit", mmu.ptest(0, 3 - fc, false).status, 0x01000401);
            mmu.setTc(0);
            check("translation off: not defined", mmu.ptest(0, fc, false).defined, 0);
            const TestResult t = mmu.ptest(0, 3 - fc, false);
            check("translation off: not defined", t.defined, 0);
            check("translation off: no search", t.walk.size(), 0);
        }
    }
    for (int fail = 0; fail < 2; fail++) {
        NAME("A failed PTEST replaces the entry, bus error %d", fail);
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kU | kPage);
        check("resident", mmu.access(0, 1, kRead).fault, kNone);
        if (!fail) m.words[0x3000] = 0;
        m.failAt = fail ? m.accesses + 2 : -1;
        const TestResult t = mmu.ptest(0, 1, false);
        check("MMUSR", t.status & t.defined, fail ? kStatusB : 0);
        m.failAt = -1;
        checkFault(mmu.access(0, 1, kRead), kNotResident, {});
        check("one entry", (unsigned long)entries(mmu), 1);
        check("not in the other ATC", mmu.lookup(0, 2) != nullptr, false);
    }
    for (int fc : {0, 3, 4, 7}) {
        NAME("PTEST, DFC %d", fc);
        TableMemory m;
        Mmu mmu(m);
        smallTree(m, mmu, false, kPage);
        checkTest(mmu.ptest(0, fc, true), 0, 0, {});
    }
}

// ---- Random trees ----

uint32_t randomTable(Random& r, int n, uint32_t mask) {
    return ((uint32_t)(n + 1) << 28 | (r.next() & 0x0fffffff)) & mask;
}

void testRandom() {
    static const int kRuns = 40000;
    int errors = 0, ends[8] = {0};
    for (int run = 0; run < kRuns; run++) {
        Random r((uint64_t)run + 1);
        const bool large = r.chance(50);
        const bool write = r.chance(50);
        const int space = r.chance(50) ? 4 : 0;
        const int fc = space + (r.chance(50) ? 1 : 2);
        const uint32_t logical = r.next();
        // The path: where each descriptor is, and what is in it
        const uint32_t rootTable = randomTable(r, 0, 0xfffffe00), pointerTable = randomTable(r, 1, 0xfffffe00);
        const uint32_t pageTable = randomTable(r, 2, large ? 0xffffff80 : 0xffffff00);
        const uint32_t target = randomTable(r, 3, 0xfffffffc);
        const uint32_t at[3] = {rootTable + (logical >> 25) * 4, pointerTable + (logical >> 18) % 128 * 4,
                                pageTable + (large ? (logical >> 13) % 32 : (logical >> 12) % 64) * 4};
        // Each draw in its own statement: the order within an expression is not the same with every compiler
        // 0, 1: the table descriptor is invalid. 2: the page descriptor. 3: the target of an indirect one, 4: which is
        // indirect as well. 5: resident, 6: with an indirect one
        const int end = r.chance(40) ? r.below(5) : 5 + r.below(2);
        ends[end]++;
        const bool indirect = end == 3 || end == 4 || end == 6;
        const uint32_t noise0 = r.next() & 0x1f8, noise1 = r.next() & (large ? 0x78 : 0xf8);
        uint32_t d0 = pointerTable | noise0 | (end == 0 ? 0 : 2);
        if (r.chance(20)) d0 |= kW;
        d0 |= r.next() & 1;
        uint32_t d1 = pageTable | noise1 | (end == 1 ? 0 : 2);
        if (r.chance(20)) d1 |= kW;
        d1 |= r.next() & 1;
        uint32_t page = r.next() & ~7u;
        if (r.chance(20)) page |= kW;
        if (r.chance(60)) page &= ~kS;
        if (!(page & kU)) page &= ~kM; // UM 3-12
        page |= end == 2 || end == 3 ? 0 : end == 4 ? 2 : r.chance(50) ? 1 : 3;
        const uint32_t pageAt = indirect ? target : at[2];

        TableMemory start;
        start.words[at[0]] = d0;
        start.words[at[1]] = d1;
        if (indirect) start.words[at[2]] = target | 2;
        start.words[pageAt] = page;

        // The accesses without a bus error
        const bool wp = (d0 | d1 | page) & kW, violation = page & kS && !(fc & 4);
        uint32_t after = page;
        Walk all;
        all.push_back(rd(at[0], d0));
        if (end >= 1) {
            all.push_back(rd(at[1], d1));
            if (!(d0 & kU)) all.push_back(wr(at[0], d0 | kU));
        }
        if (end >= 2) {
            all.push_back(rd(at[2], indirect ? target | 2 : page));
            if (!(d1 & kU)) all.push_back(wr(at[1], d1 | kU));
            if (indirect) all.push_back(rd(target, page));
        }
        if (end >= 5) {
            if (write && !wp && !violation && !(page & kM)) {
                after = page | kU | kM;
                all.push_back(wr(pageAt, after));
            } else if (!(page & kU)) {
                after = page | kU;
                all.push_back(lockedRd(pageAt, page));
                all.push_back(lockedWr(pageAt, after));
            }
        }

        for (int failAt = -1; failAt < (int)all.size(); failAt++) {
            for (int option = 0; option < 2; option++) {
                NAME("random tree %d, end %d, bus error at %d, option %d", run, end, failAt, option);
                TableMemory m = start;
                m.failAt = failAt;
                Mmu mmu(m);
                mmu.options.scheduledWriteAfterBusError = option;
                mmu.setTc(large ? 0xc000 : 0x8000);
                (fc & 4 ? mmu.setSrp(rootTable) : mmu.setUrp(rootTable));
                (fc & 4 ? mmu.setUrp(0xf0000000) : mmu.setSrp(0xf0000000));

                Walk want = all;
                std::map<uint32_t, uint32_t> words = start.words;
                if (failAt >= 0) {
                    errors++;
                    size_t n = (size_t)failAt + 1;
                    const bool scheduled = !all[n - 1].write && n < all.size() && all[n].write && !all[n].locked &&
                                           all[n].address != all[n - 1].address;
                    // The write to a page descriptor is not scheduled: it depends on what was read
                    if (scheduled && option) n++;
                    want.resize(n);
                    if (!want[(size_t)failAt].write) want[(size_t)failAt].value = 0;
                }
                for (size_t i = 0; i < want.size(); i++) {
                    if (want[i].write && (int)i != failAt) words[want[i].address] = want[i].value;
                }

                Mmu tested = mmu;
                TableMemory testMemory = m;
                const Result got = mmu.access(logical, fc, write ? kWrite : kRead);
                const uint32_t mask = large ? 0x1fff : 0xfff;
                if (failAt >= 0 || end < 5) {
                    checkFault(got, kNotResident, want);
                } else if (violation || (write && wp)) {
                    checkFault(got, violation ? kSupervisorOnly : kWriteProtected, want);
                } else {
                    checkHit(got, (page & ~mask) | (logical & mask), want);
                    check("cache mode", (unsigned long)got.cacheMode, page >> 5 & 3);
                    check("user attributes", (unsigned long)got.userAttributes, page >> 8 & 3);
                }
                check("the memory", m.words == words, true);
                // The entry has all of it: the same again, without a search
                m.failAt = -1;
                const Result again = mmu.access(logical, fc, write ? kWrite : kRead);
                check("again", again.fault, got.fault);
                check("again: address", again.physical, got.physical);
                check("again: accesses", again.walk.size(), 0);

                // PTEST has the same search. `tested` uses m, which is as before again
                m = testMemory;
                const TestResult t = tested.ptest(logical, fc, write);
                if (failAt >= 0) {
                    checkTest(t, kStatusB, kAll, want);
                } else if (end < 5) {
                    // W of the resident descriptors, not of the invalid one
                    const bool before = (end >= 1 && d0 & kW) || (end >= 2 && d1 & kW);
                    checkTest(t, before ? 4 : 0, kIfInvalid, want);
                } else {
                    const uint32_t defined = large ? kNoBit12 : kAll;
                    checkTest(t, ((after & ~mask) | (after & 0x7f0) | (wp ? 4 : 0) | 1) & defined, defined, want);
                }
                check("the memory after PTEST", m.words == words, true);
                // Its entry: also after a failure, and instead of the one that was there
                m.failAt = -1;
                const Result after2 = tested.access(logical, fc, write ? kWrite : kRead);
                check("after PTEST", after2.fault, got.fault);
                check("after PTEST: address", after2.physical, got.physical);
                check("after PTEST: accesses", after2.walk.size(), 0);
            }
        }
    }
    NAME("random trees");
    check("enough bus errors", errors > 5 * kRuns, true);
    for (int end = 0; end < 7; end++) check("enough of each end", ends[end] > kRuns / 50, true);
}

} // namespace

int main() {
    testExamples();
    testTable31();
    testSupervisorOnly();
    testAtc();
    testFlush();
    testTransparent();
    testMoves();
    testPtest();
    testRandom();
    printf("%s: m68040 mmu_model_test (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
