#pragma once
// Minimal Arduino stub with a SIMULATED clock (for host tests).
#include <cstdint>
#include <cstddef>
inline uint32_t g_nowUs = 0;
inline uint32_t micros() { return g_nowUs; }
inline uint32_t millis() { return g_nowUs / 1000; }
inline void delay(uint32_t ms) { g_nowUs += ms * 1000; }
