// A program with only the FPU of the MC68060, for "make check-without-fpu": the map file must not have the parts of the
// MC68881 that this chip leaves to software. Linked, not run.
#include "yac68k/detail/fpu_060.h"

int testMain() {
    static m68k::fpu::Fpu060 fpu;
    uint32_t data[3] = {0x3f800000, 0, 0};
    int vectors = 0;
    for (int word = 0; word < 0x10000; word++) {
        bool result;
        vectors += fpu.pendingException();
        vectors += fpu.execute(fpu.decode((uint16_t)word), 0, data);
        vectors += fpu.condition((uint16_t)word, 0, result);
        vectors += fpu.unimplementedCondition(0);
        uint32_t frame[m68k::fpu::Fpu060::kFrameLength];
        fpu.saveFrame(frame);
        fpu.frameSaved();
        if (m68k::fpu::Fpu060::frameLength(frame[0])) fpu.restoreFrame(frame);
        fpu.undoStore();
    }
    return vectors;
}
