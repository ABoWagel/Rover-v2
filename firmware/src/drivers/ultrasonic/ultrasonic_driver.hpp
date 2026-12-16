#pragma once
#include <cstdint>

// Non-blocking HC-SR04 ultrasonic driver using echo edge interrupts.
// Never calls pulseIn(), so it will not stall PID, IMU, or WebServer loops.
class UltrasonicDriver
{
    public:
        UltrasonicDriver(uint8_t trigPin, uint8_t echoPin, uint16_t sampleIntervalMs = 60);

        void init();
        void update(uint32_t nowMs);

        bool     isInitialized() const { return initialized; }
        bool     hasReading(uint32_t nowMs, uint32_t maxAgeMs = 300) const;
        float    distanceMm() const { return lastDistanceMm; }
        uint32_t lastUpdateMs() const { return lastSampleMs; }

    private:
        uint8_t  trigPin;
        uint8_t  echoPin;
        uint16_t sampleIntervalMs;
        bool     initialized = false;

        uint32_t lastTrigMs = 0;
        uint32_t lastSampleMs = 0;
        float    lastDistanceMm = 0.0f;
        bool     validReading = false;

        volatile uint32_t echoStartUs = 0;
        volatile uint32_t echoDurationUs = 0;
        volatile bool     echoCapturing = false;
        volatile bool     echoReady = false;

        static void echoISR(void* arg);
};
