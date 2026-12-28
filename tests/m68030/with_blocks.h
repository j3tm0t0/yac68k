#pragma once
// Included before the first line of a test by the compiler's command line (CMakeLists.txt): every Cpu of the test has
// memory for decoded instructions (Cpu::setBlockMemory()), and step() is a run() of one instruction, as step() does not
// use it. The 68030 does the same with it, so the test has to pass as without.
#include <stddef.h>

#include <memory>

#include "yac68k/m68k.h"

namespace m68k {

class BlockMemory {
protected:
    static constexpr size_t kSize = 1 << 20;
    std::unique_ptr<unsigned char[]> blockMemory_{new unsigned char[kSize]};
};

class CpuWithBlocks : private BlockMemory, public Cpu {
public:
    explicit CpuWithBlocks(Bus* bus) : Cpu(bus) { (void)Cpu::setBlockMemory(blockMemory_.get(), kSize); }
    int step() { return (int)run(1); }
};

} // namespace m68k

#define Cpu CpuWithBlocks
