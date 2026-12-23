// MC68020 bus cycles: Core<MODEL> with MODEL >= 2 (included from m68k_core.inc).
// UM 5-5 to 5-21 and Table 5-6. Each operand is split into bus cycles. A cycle moves the bytes from its address up to
// the next boundary of the port width (the device's, from Bus::portWidth(); 32 bits for a fast page), at most the rest
// of the operand, in ascending address order. A cycle is one call, or two if no single call can make it (3 bytes, or
// 2 bytes at 4n+1); it costs one bus cycle (4 clocks, until the 68020 timing). The Bus never gets a misaligned read16,
// read32, write16 or write32.

namespace m68k {
namespace detail {

// Bytes that a bus cycle at addr moves at most: up to the next boundary of the port
template <int MODEL> int Core<MODEL>::cycleBytes(uint32_t addr, int fc, bool fast) {
    int port = 4;
    if (!fast) {
        int width = bus_->portWidth(addr, fc);
        port = width == 8 ? 1 : width == 16 ? 2 : 4;
    }
    return port - (int)(addr & (uint32_t)(port - 1));
}

// One bus cycle of n bytes (1 to 4, inside one long word) through the Bus
template <int MODEL> uint32_t Core<MODEL>::busReadCycle(uint32_t addr, int n, int fc) {
    switch (n) {
    case 1:
        return bus_->read8(addr, fc);
    case 2:
        if (!(addr & 1)) return bus_->read16(addr, fc);
        {
            uint32_t hi = bus_->read8(addr, fc); // 4n+1: two bytes on the middle lanes
            return (hi << 8) | bus_->read8((addr + 1) & busMask(), fc);
        }
    case 3:
        if (addr & 1) {
            uint32_t hi = bus_->read8(addr, fc);
            return (hi << 16) | bus_->read16((addr + 1) & busMask(), fc);
        } else {
            uint32_t hi = bus_->read16(addr, fc);
            return (hi << 8) | bus_->read8((addr + 2) & busMask(), fc);
        }
    default:
        return bus_->read32(addr, fc);
    }
}

template <int MODEL> void Core<MODEL>::busWriteCycle(uint32_t addr, int n, uint32_t v, int fc) {
    switch (n) {
    case 1:
        bus_->write8(addr, (uint8_t)v, fc);
        return;
    case 2:
        if (!(addr & 1)) {
            bus_->write16(addr, (uint16_t)v, fc);
        } else {
            bus_->write8(addr, (uint8_t)(v >> 8), fc);
            bus_->write8((addr + 1) & busMask(), (uint8_t)v, fc);
        }
        return;
    case 3:
        if (addr & 1) {
            bus_->write8(addr, (uint8_t)(v >> 16), fc);
            bus_->write16((addr + 1) & busMask(), (uint16_t)v, fc);
        } else {
            bus_->write16(addr, (uint16_t)(v >> 8), fc);
            bus_->write8((addr + 2) & busMask(), (uint8_t)v, fc);
        }
        return;
    default:
        bus_->write32(addr, v, fc);
    }
}

// An operand of S bytes at any address
template <int MODEL> template <int S> uint32_t Core<MODEL>::readCycles(uint32_t addr, int fc) {
    uint32_t v = 0;
    for (int left = S; left > 0;) {
        uint32_t a = addr & busMask();
        const uint8_t* p = fastPageRead(a, fc);
        int n = cycleBytes(a, fc, p != nullptr);
        if (n > left) n = left;
        cycles_ += 4;
        uint32_t part;
        if (p) {
            p += a & 0xffff; // a cycle stays inside its long word, so inside the page
            part = p[0];
            for (int i = 1; i < n; i++) part = (part << 8) | p[i];
        } else {
            part = busReadCycle(a, n, fc);
        }
        v = n == 4 ? part : (v << (8 * n)) | part; // n = 4 only for a whole long, when v is still 0
        addr += (uint32_t)n;
        left -= n;
    }
    return v;
}

template <int MODEL> template <int S> void Core<MODEL>::writeCycles(uint32_t addr, uint32_t v, int fc) {
    for (int left = S; left > 0;) {
        uint32_t a = addr & busMask();
        uint8_t* p = fastPageWrite(a, fc);
        int n = cycleBytes(a, fc, p != nullptr);
        if (n > left) n = left;
        cycles_ += 4;
        uint32_t part = v >> (8 * (left - n));
        if (n < 4) part &= (1u << (8 * n)) - 1;
        if (p) {
            p += a & 0xffff;
            for (int i = n - 1; i >= 0; i--, part >>= 8) p[i] = (uint8_t)part;
        } else {
            busWriteCycle(a, n, part, fc);
        }
        addr += (uint32_t)n;
        left -= n;
    }
}

} // namespace detail
} // namespace m68k
