#pragma once
#include <cstdint>
#include <driver/ledc.h>

// Per-servo configuration. Only `pin` is required; everything else has a sane default
// for a standard 180-degree micro servo (SG90 / MG90S).
struct ServoConfig
{
    uint8_t pin = 0;

    // Pulse range (us) that maps onto [minAngleDeg, maxAngleDeg].
    // SG90/MG90S ~ 500-2400, MG996R ~ 500-2500. Calibrate per servo.
    uint16_t minPulseUs = 500;
    uint16_t maxPulseUs = 2400;

    // Angle span the servo covers over that pulse range (180 for most, 270 for some).
    float minAngleDeg = 0.0f;
    float maxAngleDeg = 180.0f;

    // Software safety limits in the logical angle space (e.g. keep an arm joint inside its
    // mechanical range). Default = no extra limit (full angle span is used).
    float limitMinDeg = -1.0e9f;
    float limitMaxDeg =  1.0e9f;

    bool  inverted = false;   // flips direction: logical 0 -> physical max
    float trimDeg  = 0.0f;    // mechanical zero offset added to the physical angle

    // LEDC resources. channel = -1 -> auto-assigned at init() from the TOP (7, 6, 5, ...),
    // leaving the low channels to MotorDriver. Set explicitly for deterministic wiring.
    int8_t       channel = -1;
    ledc_timer_t timer   = LEDC_TIMER_1;   // 50 Hz timer shared by all servos; keep it
                                           // different from the DC motor timer.
};

// Hardware-only layer: the ONLY place that talks directly to hobby servos (via LEDC).
// Generic: one instance per servo. Knows degrees and microseconds, nothing else.
//
// NOTE: hobby servos have no position feedback. getAngle()/getPulseUs() return the last
// COMMANDED value, not a measured one.
class ServoMotorDriver
{
    private:
        static constexpr ledc_mode_t      LEDC_MODE     = LEDC_LOW_SPEED_MODE;
        static constexpr ledc_timer_bit_t DUTY_RES      = LEDC_TIMER_14_BIT;
        static constexpr uint32_t         SERVO_FREQ_HZ = 50;

        static bool   timerInitialized[LEDC_TIMER_MAX];
        static int8_t nextAutoChannel;

        ServoConfig    cfg;
        ledc_channel_t ledcChannel = LEDC_CHANNEL_0;
        bool           initialized = false;
        bool           enabled     = false;
        bool           hasCommand  = false;
        float          angleDeg    = 0.0f;   // last commanded logical angle
        uint16_t       pulseUs     = 0;      // last commanded pulse

        void sanitizeConfig();
        void commandPulse(uint16_t us);      // clamp, store, output
        void reapply();                      // re-send last angle after a calibration change

    public:
        explicit ServoMotorDriver(uint8_t pin);              // all defaults
        explicit ServoMotorDriver(const ServoConfig& config);

        // Allocates a channel, configures LEDC timer/channel. Does NOT move the servo
        // (no pulse is sent until the first setAngle/setPulseUs -> no startup jerk).
        // Returns false if no channel is free or LEDC setup failed.
        bool init();

        // ---- Commands ----
        void setAngle(float degrees);        // logical degrees, clamped to the angle limits
        void setPulseUs(uint16_t pulseUs);   // raw pulse, clamped to the pulse range only
                                             // (bypasses angle limits; for calibration)
        void disable();                      // stop pulses: servo goes limp, pin held low
        void enable();                       // resume holding the last commanded position

        // ---- Read-back (last commanded values) ----
        float    getAngle()   const;         // NAN until the first command
        uint16_t getPulseUs() const;         // 0 until the first command
        bool     hasPosition() const { return hasCommand; }
        bool     isEnabled()   const { return enabled; }
        bool     isInitialized() const { return initialized; }

        // ---- Conversion helpers (pure math, no hardware) ----
        uint16_t angleToPulseUs(float degrees) const;
        float    pulseUsToAngle(uint16_t pulseUs) const;

        // ---- Limits / calibration (can be changed at runtime) ----
        float minLimitDeg() const;
        float maxLimitDeg() const;
        void  setAngleLimits(float minDeg, float maxDeg);
        void  setPulseRange(uint16_t minPulseUs, uint16_t maxPulseUs);
        void  setTrim(float trimDeg);
};
