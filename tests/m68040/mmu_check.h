// Checks for the tests of the MMU reference model. For one file of each program: everything here is static.
#pragma once

#include <stdint.h>
#include <stdio.h>

#include "mmu_model.h"

using namespace mmu040;

static int failures = 0;
static char test[160]; // the name of the running test

static inline bool check(const char* what, unsigned long got, unsigned long want) {
    if (got == want) return true;
    if (++failures <= 60) printf("  %s: %s: got %lx, want %lx\n", test, what, got, want);
    return false;
}
#define NAME(...) snprintf(test, sizeof test, __VA_ARGS__)

static inline void checkWalk(const Walk& got, const Walk& want) {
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

static inline WalkAccess rd(uint32_t address, uint32_t value) { return WalkAccess{address, false, false, value}; }
static inline WalkAccess wr(uint32_t address, uint32_t value) { return WalkAccess{address, true, false, value}; }
static inline WalkAccess lockedRd(uint32_t address, uint32_t value) { return WalkAccess{address, false, true, value}; }
static inline WalkAccess lockedWr(uint32_t address, uint32_t value) { return WalkAccess{address, true, true, value}; }

static inline void checkHit(const Result& r, uint32_t physical, const Walk& walk) {
    check("fault", r.fault, kNone);
    check("physical address", r.physical, physical);
    checkWalk(r.walk, walk);
}
static inline void checkFault(const Result& r, Fault fault, const Walk& walk) {
    check("fault", r.fault, fault);
    checkWalk(r.walk, walk);
}
static inline int entries(const Mmu& mmu) {
    int n = 0;
    for (const auto& cache : mmu.atc) {
        for (const auto& ways : cache) {
            for (const Entry& e : ways) n += e.valid;
        }
    }
    return n;
}
