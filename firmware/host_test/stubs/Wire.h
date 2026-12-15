#pragma once
// Fake I2C bus with a register-file "MPU6050" (for host tests).
#include <cstdint>
#include <cstddef>
struct FakeWire
{
    uint8_t regs[256] = {};
    uint8_t ptr = 0; bool first = true;
    bool failReads = false;
    uint8_t rxPtr = 0;
    FakeWire() { regs[0x75] = 0x68; }
    bool begin(int, int) { return true; }
    void setClock(uint32_t) {}
    void setTimeOut(uint16_t) {}
    void beginTransmission(uint8_t) { first = true; }
    size_t write(uint8_t b) { if (first) { ptr = b; first = false; } else regs[ptr++] = b; return 1; }
    uint8_t endTransmission(bool = true) { return failReads ? 2 : 0; }
    size_t requestFrom(uint16_t, size_t n, bool) { if (failReads) return 0; rxPtr = ptr; return n; }
    int read() { return regs[rxPtr++]; }
};
inline FakeWire Wire;
