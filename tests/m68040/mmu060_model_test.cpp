// Tests of the MC68060 mode of the MMU reference model (mmu_model.h). What both models have in common, such as the sets
// of the ATCs, the TTRs and the variants of PFLUSH, is tested in mmu_model_test.cpp; here is what differs, and once
// more the table search. Some tests also write through the instruction unit, which the chip never does: they check that
// the model treats both units alike, and are no expectation for a core.
//
// The expected values come from section 4 of the M68060 User's Manual (UM), Figure 8-6 and the page of PLPA (D-23).
#include <stdio.h>

#include <map>
#include <vector>

#include "mmu_check.h"
#include "mmu_model.h"
#include "mmu_tables.h"

using namespace mmu040;

namespace {

void checkFail(const Result& r, Fault fault, uint32_t fslw, const Walk& walk) {
    checkFault(r, fault, walk);
    check("FSLW", r.fslw, fslw);
}

// ---- One path for the address $76543210: root entry $3B, pointer entry $15, page entry $01 or $03 ----

const uint32_t kAddress = 0x76543210;

struct Path {
    TableMemory m;
    Mmu mmu;
    const uint32_t pageAt;
    Path(bool large, uint32_t root, uint32_t pointer, uint32_t page, uint32_t tc = 0)
        : mmu(m, k68060), pageAt(large ? 0x3004 : 0x300c) {
        m.words = {{0x100ec, 0x1800 | root}, {0x1854, 0x3000 | pointer}, {pageAt, page}};
        mmu.setTc((large ? 0xc000 : 0x8000) | tc);
        mmu.setUrp(0x10000);
        mmu.setSrp(0x10000);
    }
};
const uint32_t kUsedTable = kU | kTable, kUsedPage = kU | kPage;

void testRegisters() {
    NAME("Registers"); // UM 4-3 to 4-6
    Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage);
    p.mmu.setTc(0xffffffff);
    check("TC", p.mmu.tc(), 0x0000fffe);
    p.mmu.setUrp(0xffffffff);
    p.mmu.setSrp(0xffffffff);
    check("URP", p.mmu.urp(), 0xfffffe00);
    check("SRP", p.mmu.srp(), 0xfffffe00);
    for (int i = 0; i < 4; i++) {
        p.mmu.setTt(i >> 1, i & 1, 0xffffffff);
        check("TTR", p.mmu.tt(i >> 1, i & 1), 0xffffe364);
    }
    p.mmu.reset(); // "All bits are cleared by reset" (UM 4-4), also P
    check("TC after a reset", p.mmu.tc(), 0);
    for (int i = 0; i < 4; i++) check("TTR after a reset", p.mmu.tt(i >> 1, i & 1), 0xffff6364);
    Path q(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage);
    check("no fault", q.mmu.access(kAddress, 1, kRead).fault, kNone);
    // The 68060 has no PTEST
    const TestResult t = q.mmu.ptest(kAddress, 1, false);
    check("PTEST", t.defined, 0);
    check("PTEST: the entry", q.mmu.lookup(kAddress, 1) != nullptr, true);
    // The entries stay (UM 4-28), although software has to flush them before it sets E again
    q.mmu.reset();
    check("the entry after a reset", q.mmu.lookup(kAddress, 1) != nullptr, true);
}

// ---- Table 4-1, all rows as printed. U = 0 and M = 1 must not be in a descriptor (UM 4-9) ----

void testTable41() {
    enum Operation { LOCKED, WRITE, NONE };
    static const struct {
        int u, m, wp; // wp = -1: X
        bool write;
        Operation operation;
        int newU, newM;
    } rows[] = {
        {0, 0, -1, false, LOCKED, 1, 0}, {0, 1, -1, false, LOCKED, 1, 1}, {1, 0, -1, false, NONE, 1, 0},
        {1, 1, -1, false, NONE, 1, 1},   {0, 0, 0, true, WRITE, 1, 1},    {0, 1, 0, true, WRITE, 1, 1},
        {1, 0, 0, true, WRITE, 1, 1},    {1, 1, 0, true, NONE, 1, 1},     {0, 0, 1, true, NONE, 0, 0},
        {0, 1, 1, true, NONE, 0, 1},     {1, 0, 1, true, NONE, 1, 0},     {1, 1, 1, true, NONE, 1, 1},
    };
    int number = 0;
    for (const auto& row : rows) {
        number++;
        for (uint32_t protect = 0; protect < 8; protect++) { // W of the root, pointer and page descriptor
            if (row.wp >= 0 && row.wp != (protect ? 1 : 0)) continue;
            for (int variant = 0; variant < 32; variant++) {
                const bool indirect = variant & 1, large = variant & 2;
                const bool instruction = variant & 4, supervisor = variant & 8, stop = variant & 16;
                for (Kind kind : {kRead, kWrite, kReadModifyWrite}) {
                    if ((kind != kRead) != row.write) continue;
                    NAME("Table 4-1, row %d, W %d, variant %d, kind %d", number, (int)protect, variant, kind);
                    const uint32_t root = kUsedTable | (protect & 1 ? kW : 0);
                    const uint32_t pointer = kUsedTable | (protect & 2 ? kW : 0);
                    const uint32_t rest = 0xabcde000u | (protect & 4 ? 4u : 0u) | kPage;
                    const uint32_t before = rest | (row.u ? 8u : 0u) | (row.m ? 0x10u : 0u);
                    const uint32_t after = rest | (row.newU ? 8u : 0u) | (row.newM ? 0x10u : 0u);
                    Path p(large, root, pointer, indirect ? 0x7ffc | kIndirect : before);
                    p.mmu.options.stopAtWriteProtect = stop;
                    const uint32_t at = indirect ? 0x7ffc : p.pageAt;
                    p.m.words[at] = before;
                    Walk walk = {rd(0x100ec, 0x1800 | root), rd(0x1854, 0x3000 | pointer)};
                    if (indirect) walk.push_back(rd(p.pageAt, 0x7ffe));
                    walk.push_back(rd(at, before));
                    if (row.operation == LOCKED) {
                        walk.push_back(lockedRd(at, before));
                        walk.push_back(lockedWr(at, after));
                    }
                    if (row.operation == WRITE) walk.push_back(wr(at, after));
                    // "If a W-bit is found set in any table descriptor, the table search will terminate immediately"
                    if (row.write && stop && protect & 1) {
                        walk.resize(1);
                    } else if (row.write && stop && protect & 2) {
                        walk.resize(2);
                    }
                    const int fc = (supervisor ? 4 : 0) + (instruction ? 2 : 1);
                    const Result r = p.mmu.access(kAddress, fc, kind);
                    if (row.write && protect) {
                        checkFail(r, kWriteProtected, 0x80, walk);
                        check("no entry", (unsigned long)entries(p.mmu), 0); // UM 4-22
                    } else {
                        checkHit(r, large ? 0xabcdf210 : 0xabcde210, walk);
                        check("one entry", (unsigned long)entries(p.mmu), 1);
                        checkHit(p.mmu.access(kAddress, fc, kind), large ? 0xabcdf210 : 0xabcde210, {});
                    }
                    check("the descriptor", p.m.words[at], after);
                }
            }
        }
    }
}

// U of the table descriptors (UM Figure 4-9), and W of one with U = 0
void testTables() {
    {
        NAME("U of the tables");
        Path p(false, kTable, kTable, 0xabcdf000 | kPage);
        checkHit(p.mmu.access(kAddress, 1, kRead), 0xabcdf210,
                 {rd(0x100ec, 0x1802), rd(0x1854, 0x3002), wr(0x100ec, 0x180a), rd(0x300c, 0xabcdf001),
                  wr(0x1854, 0x300a), lockedRd(0x300c, 0xabcdf001), lockedWr(0x300c, 0xabcdf009)});
    }
    for (int stop = 0; stop < 2; stop++) {
        NAME("W and U = 0, option %d", stop);
        {
            Path p(false, kTable | kW, kTable, 0xabcdf000 | kPage);
            p.mmu.options.stopAtWriteProtect = stop;
            Walk walk = {rd(0x100ec, 0x1806), rd(0x1854, 0x3002), wr(0x100ec, 0x180e), rd(0x300c, 0xabcdf001),
                         wr(0x1854, 0x300a)};
            if (stop) walk.resize(1);
            checkFail(p.mmu.access(kAddress, 5, kWrite), kWriteProtected, 0x80, walk);
        }
        {
            Path p(false, kTable, kTable | kW, 0); // the page is invalid: not seen, if the search ends before it
            p.mmu.options.stopAtWriteProtect = stop;
            Walk walk = {rd(0x100ec, 0x1802), rd(0x1854, 0x3006), wr(0x100ec, 0x180a), rd(0x300c, 0),
                         wr(0x1854, 0x300e)};
            if (stop) walk.resize(3); // the write for the root descriptor was scheduled before
            checkFail(p.mmu.access(kAddress, 5, kWrite), stop ? kWriteProtected : kNotResident, stop ? 0x80 : 0x200,
                      walk);
        }
        {
            Path p(false, kTable, kTable | kW, 0); // a read goes on
            p.mmu.options.stopAtWriteProtect = stop;
            checkFail(p.mmu.access(kAddress, 5, kRead), kNotResident, 0x200,
                      {rd(0x100ec, 0x1802), rd(0x1854, 0x3006), wr(0x100ec, 0x180a), rd(0x300c, 0),
                       wr(0x1854, 0x300e)});
        }
    }
}

// ---- Failed searches: the bits of the FSLW (UM 8-23), and no entry (UM 4-26, 11-4) ----

void testFailedSearches() {
    static const struct {
        const char* name;
        uint32_t at, value, fslw;
        size_t accesses;
    } cases[] = {
        {"invalid root descriptor", 0x100ec, 0x1800, 0x1000, 1},
        {"the same, UDT = 1", 0x100ec, 0x1801, 0x1000, 1},
        {"invalid pointer descriptor", 0x1854, 0x3000, 0x0800, 2},
        {"the same, UDT = 1", 0x1854, 0x3001, 0x0800, 2},
        {"invalid page descriptor", 0x300c, 0xabcdf0fc, 0x0200, 3},
        {"indirect to an invalid one", 0x7000, 0, 0x0200, 4},
        {"second indirect descriptor", 0x7000, 0x7102, 0x0400, 4},
    };
    for (const auto& c : cases) {
        for (int fc : {1, 2, 5, 6}) {
            for (Kind kind : {kRead, kWrite}) {
                NAME("%s, function code %d, kind %d", c.name, fc, kind);
                Path p(false, kUsedTable, kUsedTable, c.accesses == 4 ? 0x7000 | kIndirect : 0xabcdf000 | kUsedPage);
                p.m.words[0x7000] = 0xabcdf000 | kUsedPage;
                const uint32_t good = p.m.words[c.at];
                p.m.words[c.at] = c.value;
                for (int again = 0; again < 2; again++) { // a search each time
                    const Result r = p.mmu.access(kAddress, fc, kind);
                    check("fault", r.fault, kNotResident);
                    check("FSLW", r.fslw, c.fslw);
                    check("accesses", r.walk.size(), c.accesses);
                    check("no entry", (unsigned long)entries(p.mmu), 0);
                }
                p.m.words[c.at] = good; // no PFLUSH is necessary
                const Result r = p.mmu.access(kAddress, fc, kind);
                check("repaired", r.fault, kNone);
                check("repaired: address", r.physical, 0xabcdf210);
            }
        }
    }
}

// A failed search changes no entry (UM 4-26), also in a full set
void testFullSet() {
    for (int kind = 0; kind < 4; kind++) { // invalid, bus error, W, S
        NAME("A failed search with a full set, kind %d", kind);
        TableMemory m;
        Mmu mmu(m, k68060);
        m.words[0x10000] = 0x2000 | kUsedTable;
        m.words[0x2000] = 0x3000 | kUsedTable;
        for (uint32_t i = 0; i < 64; i++) m.words[0x3000 + 4 * i] = (0x01000000 + i * 0x1000) | kUsedPage;
        m.words[0x2004] = 0x3100 | kUsedTable; // for $00040000: page 0 of this table has the same set
        m.words[0x3100] = kind == 0 ? 0 : 0x02000000 | kUsedPage | (kind == 2 ? kW : kind == 3 ? kS : 0);
        mmu.setTc(0x8000);
        mmu.setUrp(0x10000);
        for (uint32_t i = 0; i < 64; i++) mmu.access(i * 0x1000, 1, kRead);
        m.failAt = kind == 1 ? m.accesses + 2 : -1;
        static const uint32_t fslw[] = {0x200, 0x40, 0x80, 0x100};
        const Result r = mmu.access(0x00040000, 1, kWrite);
        check("fault", r.fault != kNone, true);
        check("FSLW", r.fslw, fslw[kind]);
        m.failAt = -1;
        check("replaced", mmu.replaced(0, 1), false);
        for (uint32_t i = 0; i < 64; i++) checkHit(mmu.access(i * 0x1000, 1, kRead), 0x01000000 + i * 0x1000, {});
    }
}

// ---- Protection ----

void testProtection() {
    for (uint32_t bits = 0; bits < 8; bits++) { // U, M and W of a page with S = 1
        for (int write = 0; write < 2; write++) {
            for (int option = 0; option < 2; option++) {
                NAME("S = 1, UMW %d, write %d, option %d", (int)bits, write, option);
                const uint32_t before =
                    0xabcdf000 | kS | kPage | (bits & 4 ? kU : 0) | (bits & 2 ? kM : 0) | (bits & 1 ? kW : 0);
                Path p(false, kUsedTable, kUsedTable, before);
                p.mmu.options.usedInViolatingPage = option;
                Walk walk = {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, before)};
                const bool update = !(bits & 4) && option && !(write && bits & 1);
                if (update) {
                    walk.push_back(lockedRd(0x300c, before));
                    walk.push_back(lockedWr(0x300c, before | kU));
                }
                checkFail(p.mmu.access(kAddress, 1, write ? kWrite : kRead), kSupervisorOnly, 0x100, walk);
                check("the descriptor: M is not set", p.m.words[0x300c], before | (update ? kU : 0));
                check("no entry", (unsigned long)entries(p.mmu), 0);
                // An entry of the user from before S was set is used until it is flushed
                p.m.words[0x300c] = 0xabcdf000 | kUsedPage;
                check("fault", p.mmu.access(kAddress, 1, kRead).fault, kNone);
                p.m.words[0x300c] = before;
                checkHit(p.mmu.access(kAddress, 1, kRead), 0xabcdf210, {});
            }
        }
    }
    {
        NAME("W and an entry"); // UM 4-22
        Path p(false, kUsedTable | kW, kUsedTable, 0xabcdf000 | kUsedPage);
        const Walk search = {rd(0x100ec, 0x180e), rd(0x1854, 0x300a), rd(0x300c, 0xabcdf009)};
        checkHit(p.mmu.access(kAddress, 5, kRead), 0xabcdf210, search);
        for (Kind kind : {kWrite, kReadModifyWrite}) {
            checkFail(p.mmu.access(kAddress, 5, kind), kWriteProtected, 0x80, {});
            checkHit(p.mmu.access(kAddress, 5, kRead), 0xabcdf210, {}); // the entry is unchanged
        }
        check("the descriptor", p.m.words[0x300c], 0xabcdf009);
    }
    {
        NAME("The write to a page with M = 0"); // UM 4-25
        Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage);
        check("fault", p.mmu.access(kAddress, 1, kRead).fault, kNone);
        // If the search fails, the entry stays as it is
        p.m.words[0x300c] = 0;
        checkFail(p.mmu.access(kAddress, 1, kWrite), kNotResident, 0x200,
                  {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0)});
        checkHit(p.mmu.access(kAddress, 1, kRead), 0xabcdf210, {});
        p.m.words[0x300c] = 0xabcdf000 | kUsedPage | kW;
        checkFail(p.mmu.access(kAddress, 1, kWrite), kWriteProtected, 0x80,
                  {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0xabcdf00d)});
        checkHit(p.mmu.access(kAddress, 1, kRead), 0xabcdf210, {});
        // "With the current page descriptor information"
        p.m.words[0x300c] = 0x55555000 | kUsedPage;
        checkHit(p.mmu.access(kAddress, 1, kWrite), 0x55555210,
                 {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0x55555009), wr(0x300c, 0x55555019)});
        checkHit(p.mmu.access(kAddress, 1, kWrite), 0x55555210, {});
        check("one entry", (unsigned long)entries(p.mmu), 1);
    }
}

// ---- NAD, NAI, FOTC and FITC (UM 4-4, 4-5) ----

void testNoAllocate() {
    for (int instruction = 0; instruction < 2; instruction++) {
        for (int frozen = 0; frozen < 2; frozen++) { // the bit of this ATC, or that of the other one
            NAME("No allocation, unit %d, frozen %d", instruction, frozen);
            Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage | kCm | kU1);
            const int fc = 1 + instruction;
            const uint32_t bit = instruction == frozen ? 0x1000 : 0x2000;
            const Walk search = {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0xabcdf269)};
            p.mmu.setTc(0x8000 | bit);
            for (int again = 0; again < 2; again++) {
                const Result r = p.mmu.access(kAddress, fc, kRead);
                checkHit(r, 0xabcdf210, again && !frozen ? Walk() : search);
                check("cache mode", (unsigned long)r.cacheMode, 3);
                check("user attributes", (unsigned long)r.userAttributes, 2);
            }
            check("entries", (unsigned long)entries(p.mmu), !frozen);
            // An entry from before can still hit, and a write updates its M
            p.mmu.setTc(0x8000);
            p.mmu.access(kAddress, fc, kRead);
            p.mmu.setTc(0x8000 | bit);
            checkHit(p.mmu.access(kAddress, fc, kRead), 0xabcdf210, {});
            Walk update = search;
            update.push_back(wr(0x300c, 0xabcdf279));
            checkHit(p.mmu.access(kAddress, fc, kWrite), 0xabcdf210, update);
            checkHit(p.mmu.access(kAddress, fc, kWrite), 0xabcdf210, {});
            // PLPA does not allocate either
            p.mmu.pflusha();
            check("PLPA", p.mmu.plpa(kAddress, 1, false).physical, 0xabcdf210);
            check("PLPA: entries", (unsigned long)entries(p.mmu), bit == 0x1000);
        }
    }
}

void testHalfSize() {
    for (int large = 0; large < 2; large++) {
        for (int instruction = 0; instruction < 2; instruction++) {
            for (int half = 0; half < 2; half++) { // the bit of this ATC, or that of the other one
                NAME("Half size, page size %d, unit %d, half %d", large, instruction, half);
                TableMemory m;
                Mmu mmu(m, k68060);
                m.fill = 0x3000 | kU | kM | kTable | kPage; // every descriptor is valid
                mmu.setTc((large ? 0xc000 : 0x8000) | (instruction == half ? 0x400 : 0x800));
                const uint32_t size = large ? 0x2000 : 0x1000, capacity = half ? 32 : 64;
                const int fc = 1 + instruction;
                for (uint32_t i = 0; i < capacity; i++) mmu.access(i * size, fc, kRead);
                check("entries", (unsigned long)entries(mmu), capacity);
                for (uint32_t i = 0; i < capacity; i++) {
                    check("a hit", mmu.access(i * size, fc, kRead).walk.size(), 0);
                    check("replaced", mmu.replaced(i * size, fc), false);
                }
                mmu.access(capacity * size, fc, kRead); // one more is too much for its set
                check("entries", (unsigned long)entries(mmu), capacity);
                for (uint32_t i = 0; i < 16; i++)
                    check("replaced", mmu.replaced(i * size, fc), i % (capacity / 4) == 0);
                mmu.pflush(5 * size, fc);
                check("flushed", mmu.lookup(5 * size, fc) != nullptr, false);
                check("entries", (unsigned long)entries(mmu), capacity - 1);
            }
        }
    }
}

// ---- Transparent and default translation ----

void testTransparent() {
    for (uint32_t bits = 0; bits < 512; bits++) { // DCO, DUO, DWO, DCI and DUI: bits 9 to 1 of TC
        TableMemory m;
        Mmu mmu(m, k68060);
        mmu.setTc(bits << 1 | 0x7c01); // all other bits but E
        for (int fc : {1, 2, 5, 6}) {
            const bool data = (fc & 3) == 1;
            for (Kind kind : {kRead, kWrite, kReadModifyWrite}) {
                NAME("Default translation, TC %04x, function code %d, kind %d", (unsigned)mmu.tc(), fc, kind);
                const Result r = mmu.access(0x89abcdef, fc, kind);
                check("transparent", r.transparent, false);
                if (data && kind != kRead && bits & 0x10) {
                    checkFail(r, kDefaultProtected, 0x80, {}); // WP without TTR (UM 8-27)
                    continue;
                }
                checkHit(r, 0x89abcdef, {});
                check("cache mode", (unsigned long)r.cacheMode, data ? bits >> 7 : bits >> 2 & 3);
                check("user attributes", (unsigned long)r.userAttributes, data ? bits >> 5 & 3 : bits & 3);
            }
        }
        check("no entry", (unsigned long)entries(mmu), 0);
    }
    for (int enabled = 0; enabled < 2; enabled++) {
        NAME("TTR, TC.E %d", enabled); // it comes before the default, and before the ATC
        Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage);
        p.mmu.setTc(enabled ? 0x83fe : 0x03fe);
        p.mmu.setTt(0, 1, 0x7600c144); // W, CM = 2, U0
        const Result r = p.mmu.access(kAddress, 1, kRead);
        checkHit(r, kAddress, {});
        check("transparent", r.transparent, true);
        check("cache mode", (unsigned long)r.cacheMode, 2);
        check("user attributes", (unsigned long)r.userAttributes, 1);
        checkFail(p.mmu.access(kAddress, 1, kWrite), kTransparentProtected, 0x88, {});
        p.mmu.setTt(0, 1, 0x7600c140);
        checkHit(p.mmu.access(kAddress, 1, kWrite), kAddress, {});
    }
}

// ---- PLPA and MOVES (UM 4-20, 4-30, D-23) ----

void testPlpa() {
    for (int fc : {1, 2, 5, 6}) {
        for (int write = 0; write < 2; write++) {
            NAME("PLPA, DFC %d, write %d", fc, write);
            const int other = fc ^ 4; // the other privilege
            {
                Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kPage);
                Walk walk = {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0xabcdf001)};
                if (write) {
                    walk.push_back(wr(0x300c, 0xabcdf019));
                } else {
                    walk.push_back(lockedRd(0x300c, 0xabcdf001));
                    walk.push_back(lockedWr(0x300c, 0xabcdf009));
                }
                checkHit(p.mmu.plpa(kAddress, fc, write), 0xabcdf210, walk);
                checkHit(p.mmu.plpa(kAddress, fc, write), 0xabcdf210, {});
                // The entry is in the data ATC
                checkHit(p.mmu.access(kAddress, (fc & 4) | 1, write ? kWrite : kRead), 0xabcdf210, {});
                check("not in the other ATC", p.mmu.lookup(kAddress, (fc & 4) | 2) != nullptr, false);
                check("not for the other privilege", p.mmu.lookup(kAddress, (other & 4) | 1) != nullptr, false);
            }
            {
                Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage | kS);
                const Result r = p.mmu.plpa(kAddress, fc, write);
                check("S", r.fault, fc & 4 ? kNone : kSupervisorOnly);
                check("S: FSLW", r.fslw, fc & 4 ? 0 : 0x100);
            }
            {
                Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage | kW);
                const Result r = p.mmu.plpa(kAddress, fc, write);
                check("W", r.fault, write ? kWriteProtected : kNone);
                check("W: FSLW", r.fslw, write ? 0x80 : 0);
            }
            {
                Path p(false, kUsedTable, kUsedTable, 0);
                checkFail(p.mmu.plpa(kAddress, fc, write), kNotResident, 0x200,
                          {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0)});
                // A TTR of the data unit, not one of the instruction unit
                p.mmu.setTt(1, 0, 0x00ffc000);
                check("ITT0", p.mmu.plpa(kAddress, fc, write).fault, kNotResident);
                p.mmu.setTt(0, 0, 0x00ffc000);
                checkHit(p.mmu.plpa(kAddress, fc, write), kAddress, {});
                p.mmu.setTt(0, 0, 0);
                p.mmu.setTc(kTcDwo);
                const Result r = p.mmu.plpa(kAddress, fc, write);
                check("default translation", r.fault, write ? kDefaultProtected : kNone);
                if (!write) check("default translation: address", r.physical, kAddress);
            }
        }
    }
    {
        NAME("PLPAR, then PLPAW");
        Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage);
        const Walk search = {rd(0x100ec, 0x180a), rd(0x1854, 0x300a), rd(0x300c, 0xabcdf009)};
        Walk update = search;
        update.push_back(wr(0x300c, 0xabcdf019));
        checkHit(p.mmu.plpa(kAddress, 1, false), 0xabcdf210, search);
        p.m.failAt = p.m.accesses + 3; // the write of M
        checkFail(p.mmu.plpa(kAddress, 1, true), kNotResident, 0x40, update);
        p.m.failAt = -1;
        check("the descriptor", p.m.words[0x300c], 0xabcdf009);
        checkHit(p.mmu.plpa(kAddress, 1, false), 0xabcdf210, {});
        checkHit(p.mmu.plpa(kAddress, 1, true), 0xabcdf210, update);
        checkHit(p.mmu.plpa(kAddress, 1, true), 0xabcdf210, {});
        check("one entry", (unsigned long)entries(p.mmu), 1);
    }
    static const struct {
        bool alternate;
        int tm;
    } rows[] = {{true, 0}, {false, 1}, {false, 1}, {true, 3}, {true, 4}, {false, 5}, {false, 5}, {true, 7}};
    for (int fc = 0; fc < 8; fc++) {
        NAME("MOVES, function code %d", fc); // Table 4-2
        Path p(false, kUsedTable, kUsedTable, 0xabcdf000 | kUsedPage | kW);
        const Result r = p.mmu.moves(kAddress, fc, kRead);
        check("alternate", r.alternate, rows[fc].alternate);
        check("function code", (unsigned long)r.fc, (unsigned long)rows[fc].tm);
        check("address", r.physical, rows[fc].alternate ? kAddress : 0xabcdf210);
        const Result w = p.mmu.moves(kAddress, fc, kWrite);
        check("a write", w.fault, rows[fc].alternate ? kNone : kWriteProtected);
        check("a write: function code", (unsigned long)w.fc, (unsigned long)rows[fc].tm);
    }
}

// ---- Random trees, with a bus error at each access ----

uint32_t randomTable(Random& r, int n, uint32_t mask) {
    return ((uint32_t)(n + 1) << 28 | (r.next() & 0x0fffffff)) & mask;
}

void testRandom() {
    static const int kRuns = 40000;
    int errors = 0, ends[8] = {0};
    for (int run = 0; run < kRuns; run++) {
        // Each draw in its own statement: the order within an expression is not the same with every compiler
        Random r((uint64_t)run + 1);
        const bool large = r.chance(50);
        const bool write = r.chance(50);
        const int space = r.chance(50) ? 4 : 0;
        const int fc = space + (r.chance(50) ? 1 : 2);
        const uint32_t logical = r.next();
        const uint32_t rootTable = randomTable(r, 0, 0xfffffe00), pointerTable = randomTable(r, 1, 0xfffffe00);
        const uint32_t pageTable = randomTable(r, 2, large ? 0xffffff80 : 0xffffff00);
        const uint32_t target = randomTable(r, 3, 0xfffffffc);
        const uint32_t at[3] = {rootTable + (logical >> 25) * 4, pointerTable + (logical >> 18) % 128 * 4,
                                pageTable + (large ? (logical >> 13) % 32 : (logical >> 12) % 64) * 4};
        // 0, 1: the table descriptor is invalid. 2: the page descriptor. 3: the target of an indirect one, 4: which is
        // indirect as well. 5: resident, 6: with an indirect one
        const int end = r.chance(40) ? r.below(5) : 5 + r.below(2);
        ends[end]++;
        const bool indirect = end == 3 || end == 4 || end == 6;
        uint32_t d0 = pointerTable | (r.next() & 0x1f8) | (end == 0 ? 0 : 2);
        if (r.chance(20)) d0 |= kW;
        d0 |= r.next() & 1;
        uint32_t d1 = pageTable | (r.next() & (large ? 0x78 : 0xf8)) | (end == 1 ? 0 : 2);
        if (r.chance(20)) d1 |= kW;
        d1 |= r.next() & 1;
        uint32_t page = r.next() & ~7u;
        if (r.chance(20)) page |= kW;
        if (r.chance(60)) page &= ~kS;
        if (!(page & kU)) page &= ~kM; // UM 4-9
        page |= end == 2 || end == 3 ? 0 : end == 4 ? 2 : r.chance(50) ? 1 : 3;
        const uint32_t pageAt = indirect ? target : at[2];
        TableMemory start;
        start.words[at[0]] = d0;
        start.words[at[1]] = d1;
        if (indirect) start.words[at[2]] = target | 2;
        start.words[pageAt] = page;

        // The accesses without a bus error, up to the reason to stop
        Walk all;
        Fault fault = kNone;
        uint32_t fslw = 0;
        const bool violation = page & kS && !(fc & 4);
        const auto stop = [&](Fault f, uint32_t bits) {
            fault = f;
            fslw = bits;
        };
        do {
            all.push_back(rd(at[0], d0));
            if (end == 0) {
                stop(kNotResident, 1 << 12);
                break;
            }
            if (write && d0 & kW) {
                stop(kWriteProtected, 1 << 7);
                break;
            }
            all.push_back(rd(at[1], d1));
            if (!(d0 & kU)) all.push_back(wr(at[0], d0 | kU));
            if (end == 1) {
                stop(kNotResident, 1 << 11);
                break;
            }
            if (write && d1 & kW) {
                stop(kWriteProtected, 1 << 7);
                break;
            }
            all.push_back(rd(at[2], indirect ? target | 2 : page));
            if (!(d1 & kU)) all.push_back(wr(at[1], d1 | kU));
            if (indirect) all.push_back(rd(target, page));
            if (end < 5) {
                stop(kNotResident, end == 4 ? 1 << 10 : 1 << 9);
                break;
            }
            if (violation) {
                stop(kSupervisorOnly, 1 << 8);
                if (write && page & kW) break;
            } else if (write && page & kW) {
                stop(kWriteProtected, 1 << 7);
                break;
            } else if (write) {
                if (!(page & kM)) all.push_back(wr(pageAt, page | kU | kM));
                break;
            }
            if (!(page & kU)) {
                all.push_back(lockedRd(pageAt, page));
                all.push_back(lockedWr(pageAt, page | kU));
            }
        } while (false);

        for (int failAt = -1; failAt < (int)all.size(); failAt++) {
            NAME("random tree %d, end %d, bus error at %d", run, end, failAt);
            TableMemory m = start;
            m.failAt = failAt;
            Mmu mmu(m, k68060);
            mmu.setTc(large ? 0xc000 : 0x8000);
            (fc & 4 ? mmu.setSrp(rootTable) : mmu.setUrp(rootTable));
            (fc & 4 ? mmu.setUrp(0xf0000000) : mmu.setSrp(0xf0000000));
            Walk want = all;
            std::map<uint32_t, uint32_t> words = start.words;
            if (failAt >= 0) {
                errors++;
                size_t n = (size_t)failAt + 1;
                // The scheduled write of U for the descriptor before still comes (Figure 4-9)
                if (!all[n - 1].write && n < all.size() && all[n].write && !all[n].locked &&
                    all[n].address != all[n - 1].address)
                    n++;
                want.resize(n);
                if (!want[(size_t)failAt].write) want[(size_t)failAt].value = 0;
            }
            for (size_t i = 0; i < want.size(); i++) {
                if (want[i].write && (int)i != failAt) words[want[i].address] = want[i].value;
            }
            const Result got = mmu.access(logical, fc, write ? kWrite : kRead);
            check("the memory", m.words == words, true);
            const uint32_t mask = large ? 0x1fff : 0xfff;
            if (failAt >= 0) {
                checkFail(got, kNotResident, 1 << 6, want);
            } else if (fault) {
                checkFail(got, fault, fslw, want);
            } else {
                checkHit(got, (page & ~mask) | (logical & mask), want);
                check("cache mode", (unsigned long)got.cacheMode, page >> 5 & 3);
                check("user attributes", (unsigned long)got.userAttributes, page >> 8 & 3);
                checkHit(mmu.access(logical, fc, write ? kWrite : kRead), (page & ~mask) | (logical & mask), {});
            }
            check("entries", (unsigned long)entries(mmu), failAt < 0 && !fault);
        }
    }
    NAME("random trees");
    check("enough bus errors", errors > 4 * kRuns, true);
    for (int end = 0; end < 7; end++) check("enough of each end", ends[end] > kRuns / 50, true);
}

} // namespace

int main() {
    testRegisters();
    testTable41();
    testTables();
    testFailedSearches();
    testFullSet();
    testProtection();
    testNoAllocate();
    testHalfSize();
    testTransparent();
    testPlpa();
    testRandom();
    printf("%s: m68060 mmu_model_test (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
