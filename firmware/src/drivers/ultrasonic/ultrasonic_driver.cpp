#include "ultrasonic_driver.hpp"
#include <Arduino.h>
#include <esp_attr.h>

namespace
{
    // Speed of sound ~343 m/s -> round-trip conversion 0.343 / 2 = 0.1715 mm/us
    constexpr float    MM_PER_US       = 0.1715f;
    constexpr uint32_t MIN_ECHO_US     = 115;     // ~20 mm
    constexpr uint32_t MAX_ECHO_US     = 23500;   // ~4030 mm
}

UltrasonicDriver::UltrasonicDriver(uint8_t trigPin, uint8_t echoPin, uint16_t sampleIntervalMs)
    : trigPin(trigPin), echoPin(echoPin), sampleIntervalMs(sampleIntervalMs)
{
}

void IRAM_ATTR UltrasonicDriver::echoISR(void* arg)
{
    UltrasonicDriver* self = static_cast<UltrasonicDriver*>(arg);
    const uint32_t nowUs = micros();

    if (!self->echoCapturing)
    {
        self->echoStartUs = nowUs;
        self->echoCapturing = true;
    }
    else
    {
        self->echoDurationUs = nowUs - self->echoStartUs;
        self->echoCapturing = false;
        self->echoReady = true;
    }
}

void UltrasonicDriver::init()
{
    pinMode(trigPin, OUTPUT);
    digitalWrite(trigPin, LOW);
    pinMode(echoPin, INPUT);

    echoCapturing = false;
    echoReady = false;
    validReading = false;
    lastDistanceMm = 0.0f;
    lastTrigMs = millis();

    attachInterruptArg(digitalPinToInterrupt(echoPin), echoISR, this, CHANGE);
    initialized = true;
}

void UltrasonicDriver::update(uint32_t nowMs)
{
    if (!initialized) return;

    if (echoReady)
    {
        const uint32_t us = echoDurationUs;
        echoReady = false;
        if (us >= MIN_ECHO_US && us <= MAX_ECHO_US)
        {
            lastDistanceMm = static_cast<float>(us) * MM_PER_US;
            lastSampleMs = nowMs;
            validReading = true;
        }
    }

    if (nowMs - lastTrigMs >= sampleIntervalMs)
    {
        lastTrigMs = nowMs;
        echoCapturing = false;
        digitalWrite(trigPin, LOW);
        delayMicroseconds(2);
        digitalWrite(trigPin, HIGH);
        delayMicroseconds(10);
        digitalWrite(trigPin, LOW);
    }
}

bool UltrasonicDriver::hasReading(uint32_t nowMs, uint32_t maxAgeMs) const
{
    return initialized && validReading && (nowMs - lastSampleMs <= maxAgeMs);
}
