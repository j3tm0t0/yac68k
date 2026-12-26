// eq <model letters> <loop 0|1> <slice> <M cycles>: the bench's loops, a hash of all states after each slice
#define main bench_main
#include "bench.cpp"
#undef main
static uint64_t H = 1469598103934665603ull;
static void add(const void* p, size_t n) { const uint8_t* b = (const uint8_t*)p; for (size_t i = 0; i < n; i++) H = (H ^ b[i]) * 1099511628211ull; }
int main(int argc, char** argv) {
    m68k::Model model; parseModel(argv[1], model, gCache, gMmu);
    int loop = atoi(argv[2]); int slice = atoi(argv[3]); uint64_t total = (uint64_t)(atof(argv[4]) * 1e6);
    int verbose = argc > 5 ? atoi(argv[5]) : 0;
    m68k::Cpu cpu(&board); board.cpu = &cpu; selectModel(cpu, model);
    if (loop) load(kLongs, sizeof kLongs / 2); else load(kWork, sizeof kWork / 2);
    for (uint32_t i = 0; i < 1024; i++) board.ram[0x2000 + i] = (uint8_t)(i * 7);
    cpu.setFastPage(false, 0, board.ram, board.ram); cpu.setFastPage(true, 0, board.ram, board.ram);
    cpu.reset(); startCacheAndMmu(cpu);
    static m68k::CpuState s; static m68k::Cache060State cs; static m68k::Mmu060State ms;
    unsigned rnd = 1; int n = 0;
    while (cpu.cycles() < total) {
        rnd = rnd * 1103515245 + 12345;
        int64_t r = cpu.run(slice > 0 ? slice : 1 + (rnd >> 16) % (unsigned)-slice);
        add(&r, 8);
        memset(&s, 0, sizeof s); memset(&cs, 0, sizeof cs); memset(&ms, 0, sizeof ms);
        cpu.saveState(s); cpu.saveCache060State(cs); cpu.saveMmu060State(ms);
        add(&s, sizeof s); add(&cs, sizeof cs); add(&ms, sizeof ms); add(board.ram + 0x2000, 0x1200);
        if (verbose && n < verbose) { auto d=[](const char*k,const void*p,size_t n){uint64_t h=7;for(size_t i=0;i<n;i++)h=(h^((const uint8_t*)p)[i])*1099511628211ull;printf("%s %08x ",k,(unsigned)(h>>20));}; d("S",&s,sizeof s);d("I",&cs.inst,sizeof cs.inst);d("D",&cs.data,sizeof cs.data);d("T",&cs.timing,sizeof cs.timing);d("M",&ms,sizeof ms);d("R",board.ram+0x2000,0x1200); m68k::Registers r1; cpu.getRegisters(r1); printf("%d ret %lld cyc %llu pc %x d %x %x %x %x a %x sr %x ic %d dc %d ai %d ad %d bus %d st %d pair %d carry %d ls %d chg %x\n", n, (long long)r, (unsigned long long)cpu.cycles(), r1.pc, r1.d[0], r1.d[1], r1.d[2], r1.d[3], r1.a[0], r1.sr, cs.inst.counter, cs.data.counter, ms.inst.counter, ms.data.counter, cs.timing.busBusy, cs.timing.lineBusy, cs.timing.pairable, s.overlap, cs.timing.lastStall, cs.timing.changed); }
        n++;
    }
    printf("%016llx %d slices\n", (unsigned long long)H, n);
}
