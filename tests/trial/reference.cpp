// Reference emulator of the TB-1 board for the README trial (board.md, docs/release.md). Its output is what a trial
// program must print.
//
//   reference rom.bin                  run the ROM, print its output and cycles=<n>
//   reference rom.bin --state-check N  also save the state when cycles() first reaches N, load it into a new Cpu and
//                                      board, run both to the end and print "state ok" if they agree
#include "yac68k/m68k.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>

namespace {

const uint32_t ROM_SIZE = 0x10000;
const uint32_t RAM_BASE = 0x100000, RAM_SIZE = 0x40000;

struct Timer {
    uint32_t period = 0;
    uint8_t vector = 15; // the 68000's uninitialized interrupt vector until the ROM sets one
    bool starting = false; // period written; the first deadline is set after the instruction
    bool running = false;
    uint64_t deadline = 0;
    bool request = false;
};

class Board : public m68k::Bus {
public:
    uint8_t rom[ROM_SIZE] = {};
    uint8_t ram[RAM_SIZE] = {};
    Timer timer;
    std::string out;
    bool done = false;
    m68k::Cpu* cpu = nullptr;

    void map() {
        for (int s = 0; s < 2; s++) {
            cpu->setFastPage(s != 0, 0x00, rom, nullptr);
            for (uint32_t p = 0; p < RAM_SIZE >> 16; p++)
                cpu->setFastPage(s != 0, (int)((RAM_BASE >> 16) + p), ram + (p << 16), ram + (p << 16));
        }
    }

    uint8_t read8(uint32_t addr, int fc) override {
        if (addr < ROM_SIZE) return rom[addr];
        if (addr - RAM_BASE < RAM_SIZE) return ram[addr - RAM_BASE];
        if (addr == 0xE00003) return 0x01;
        cpu->busError(addr, false, fc);
    }
    uint16_t read16(uint32_t addr, int fc) override {
        if (addr < ROM_SIZE || addr - RAM_BASE < RAM_SIZE)
            return (uint16_t)(read8(addr, fc) << 8 | read8(addr + 1, fc));
        cpu->busError(addr, false, fc);
    }
    void write8(uint32_t addr, uint8_t value, int fc) override {
        if (addr - RAM_BASE < RAM_SIZE) {
            ram[addr - RAM_BASE] = value;
            return;
        }
        switch (addr) {
        case 0xE00001: out += (char)value; return;
        case 0xE00013: timer.vector = value; return;
        case 0xE00020: done = true; return;
        }
        cpu->busError(addr, true, fc);
    }
    void write16(uint32_t addr, uint16_t value, int fc) override {
        if (addr - RAM_BASE < RAM_SIZE) {
            write8(addr, (uint8_t)(value >> 8), fc);
            write8(addr + 1, (uint8_t)value, fc);
            return;
        }
        if (addr == 0xE00010) {
            timer.period = value;
            timer.starting = true;
            return;
        }
        if (addr == 0xE00020) {
            done = true;
            return;
        }
        cpu->busError(addr, true, fc);
    }
    int interruptAck(int level) override {
        if (level == 4 && timer.request) {
            timer.request = false;
            cpu->setIPL(0);
            return timer.vector;
        }
        return -2; // spurious
    }

    // After each instruction: the timer
    void tick() {
        uint64_t now = cpu->cycles();
        if (timer.starting) {
            timer.starting = false;
            timer.running = timer.period != 0;
            timer.deadline = now + timer.period;
        }
        if (timer.running && now >= timer.deadline) {
            timer.request = true;
            cpu->setIPL(4);
            timer.deadline += timer.period;
        }
    }
};

struct Result {
    std::string out;
    uint64_t cycles;
};

// Runs to the end. With save != nullptr, stops when cycles() first reaches at, saves into *save and *saveBoard, and
// goes on. Returns the output from the start (or from the save point) and the final cycle count.
Result run(Board& b, m68k::Cpu& cpu, uint64_t at, m68k::CpuState* save, Board* saveBoard, size_t* saveOut) {
    bool saved = save == nullptr;
    for (;;) {
        // Every instruction boundary, also the one after the write that ends the run, can be the save point; if the
        // run ends before N, the end is.
        if (!saved && (cpu.cycles() >= at || b.done)) {
            cpu.saveState(*save);
            memcpy(saveBoard->ram, b.ram, RAM_SIZE);
            saveBoard->timer = b.timer;
            saveBoard->done = b.done;
            saveBoard->out = b.out;
            *saveOut = b.out.size();
            saved = true;
            fprintf(stderr, "saved at cycles=%llu%s\n", (unsigned long long)cpu.cycles(),
                    cpu.stopped() ? ", stopped" : "");
        }
        if (b.done) break;
        if (cpu.halted()) {
            fprintf(stderr, "halted\n");
            exit(1);
        }
        cpu.step();
        b.tick();
    }
    return Result{b.out, cpu.cycles()};
}

} // namespace

int main(int argc, char** argv) {
    if (argc != 2 && !(argc == 4 && strcmp(argv[2], "--state-check") == 0)) {
        fprintf(stderr, "usage: %s rom.bin [--state-check N]\n", argv[0]);
        return 2;
    }
    static Board board;
    FILE* f = fopen(argv[1], "rb");
    if (!f || fread(board.rom, 1, ROM_SIZE, f) != ROM_SIZE) {
        fprintf(stderr, "cannot read %s\n", argv[1]);
        return 2;
    }
    fclose(f);

    m68k::Cpu cpu(&board);
    board.cpu = &cpu;
    board.map();
    cpu.reset();

    if (argc == 2) {
        Result r = run(board, cpu, 0, nullptr, nullptr, nullptr);
        printf("%scycles=%llu\n", r.out.c_str(), (unsigned long long)r.cycles);
        return 0;
    }

    uint64_t at = strtoull(argv[3], nullptr, 10);
    static Board saved;
    memcpy(saved.rom, board.rom, ROM_SIZE);
    m68k::CpuState state;
    size_t outAt = 0;
    Result first = run(board, cpu, at, &state, &saved, &outAt);

    m68k::Cpu cpu2(&saved);
    saved.cpu = &cpu2;
    saved.map();
    if (!cpu2.loadState(state)) {
        fprintf(stderr, "loadState failed\n");
        return 1;
    }
    Result second = run(saved, cpu2, 0, nullptr, nullptr, nullptr);
    bool ok = first.out.substr(outAt) == second.out.substr(outAt) && first.cycles == second.cycles;
    printf("%scycles=%llu\n%s\n", first.out.c_str(), (unsigned long long)first.cycles,
           ok ? "state ok" : "state differs");
    return ok ? 0 : 1;
}
