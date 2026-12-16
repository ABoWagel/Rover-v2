#pragma once
// Minimal Arduino stub with a SIMULATED clock (for host tests).
#include <cstdint>
#include <cstddef>
#include <cstdlib>
#include <driver/gpio.h>
inline uint32_t g_nowUs = 0;
inline int g_gpioOutputs[64] = {};
inline uint32_t micros() { return g_nowUs; }
inline uint32_t millis() { return g_nowUs / 1000; }
inline void delay(uint32_t ms) { g_nowUs += ms * 1000; }
inline void delayMicroseconds(uint32_t us) { g_nowUs += us; }
inline constexpr int INPUT = 0;
inline constexpr int INPUT_PULLUP = 1;
inline constexpr int OUTPUT = 2;
inline constexpr int LOW = 0;
inline constexpr int HIGH = 1;
inline constexpr int CHANGE = 3;
inline void pinMode(uint8_t, int) {}
inline void digitalWrite(uint8_t pin, int value) { g_gpioOutputs[pin] = value; }
inline int digitalPinToInterrupt(uint8_t pin) { return pin; }
inline void attachInterruptArg(int, void (*)(void*), void*, int) {}
#define F(value) value
#define PROGMEM
struct HostSerial
{
    void begin(uint32_t) {}
    template <typename... Args> int printf(const char*, Args...) { return 0; }
    template <typename T> void println(const T&) {}
};
inline HostSerial Serial;
inline constexpr uint32_t SERIAL_8N1 = 0x800001c;
struct HardwareSerial
{
    void begin(uint32_t, uint32_t = SERIAL_8N1, int = -1, int = -1) {}
    int available() { return 0; }
    int read() { return -1; }
};
inline HardwareSerial Serial1;
inline HardwareSerial Serial2;
