#pragma once
// ================================================================================================
//  IMU driver (MPU6050 / MPU6500 / MPU9250 family, I2C).
//
//  Sections of this file:   1. WHAT YOU GET   (channels + ImuData)
//                           2. WHAT YOU TUNE  (ImuConfig  <- the one place to edit settings)
//                           3. THE DRIVER     (ImuDriver class)
//
//  Typical use:
//      ImuDriver imu;                                   // or ImuDriver imu(myConfig);
//      setup():  if (!imu.init()) Serial.println(imu.lastError());   // keep the robot still ~2 s
//      loop():   if (imu.update()) { float heading = imu.data().yawDeg; }
//
//  Giving the feedback to other parts of the robot (pick one style per consumer):
//      pull :  ImuData d = imu.snapshot();
//      push :  imu.addListener([](const ImuData& d){ chassis.onHeading(d.yawDeg); });
//      text :  imuToJson(buf, sizeof(buf), imu.data());
//
//  COORDINATES (right-hand rule, like ROS):  X forward, Y left, Z up.
//      yaw is POSITIVE when the robot turns COUNTER-CLOCKWISE seen from above (turn left = +yaw).
//      No magnetometer: yaw is RELATIVE to boot / zeroYaw() and drifts slowly.
// ================================================================================================
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include "pin_definitions.hpp"

// ================================================================================================
//  1. WHAT YOU GET
// ================================================================================================

// The list of feedbacks. Pick them with a bitmask: imu.setChannels(IMU_ORIENTATION | IMU_GYRO);
// A channel you did not ask for is not computed; ImuData::has() tells you what is filled.
enum ImuChannel : uint32_t
{
    IMU_NONE         = 0,
    IMU_ACCEL        = 1u << 0,   // accel[]             m/s^2, includes gravity (at rest Z reads +9.81)
    IMU_GYRO         = 1u << 1,   // gyro[]              deg/s, bias-corrected
    IMU_TEMPERATURE  = 1u << 2,   // temperatureC
    IMU_ORIENTATION  = 1u << 3,   // rollDeg pitchDeg yawDeg yawRateDps    <-- heading in the XY plane = yawDeg
    IMU_QUATERNION   = 1u << 4,   // q                   same orientation as a quaternion
    IMU_LINEAR_ACCEL = 1u << 5,   // linearAccel[]       m/s^2, gravity removed (real acceleration)
    IMU_YAW_TRACKING = 1u << 6,   // yawContinuousDeg yawFromMarkDeg       <-- "how many degrees did I turn?"
    IMU_MOTION       = 1u << 7,   // stationary tiltDeg accelMagnitudeG
    IMU_ALL          = 0xFFu
};

// Name <-> channel, for serial commands / web requests:  imuChannelFromName("orient") == IMU_ORIENTATION
struct ImuChannelName { uint32_t channel; const char* name; };
constexpr ImuChannelName IMU_CHANNEL_NAMES[] = {
    { IMU_ACCEL, "accel" }, { IMU_GYRO, "gyro" }, { IMU_TEMPERATURE, "temp" }, { IMU_ORIENTATION, "orient" },
    { IMU_QUATERNION, "quat" }, { IMU_LINEAR_ACCEL, "linear" }, { IMU_YAW_TRACKING, "yaw" }, { IMU_MOTION, "motion" },
};
inline uint32_t imuChannelFromName(const char* name)
{
    if (!name) return IMU_NONE;
    for (const auto& e : IMU_CHANNEL_NAMES) if (std::strcmp(e.name, name) == 0) return e.channel;
    return IMU_NONE;
}

struct Vec3       { float x = 0, y = 0, z = 0; };
struct Quaternion { float w = 1, x = 0, y = 0, z = 0; };

// One complete reading. A plain struct: copy it, queue it, hand it to any service.
struct ImuData
{
    uint32_t available   = 0;     // which IMU_* channels are valid in this struct
    uint32_t timestampMs = 0;     // millis() of the sample
    uint32_t sampleCount = 0;     // increments on every new sample

    // IMU_ACCEL / IMU_GYRO / IMU_TEMPERATURE
    Vec3  accel;                  // m/s^2
    Vec3  gyro;                   // deg/s about X, Y, Z
    float temperatureC = 0;

    // IMU_ORIENTATION
    float rollDeg = 0;            // -180..180
    float pitchDeg = 0;           //  -90..90
    float yawDeg = 0;             // -180..180, 0 = heading at boot (or after zeroYaw())
    float yawRateDps = 0;         // turn speed, + = counter-clockwise

    // IMU_QUATERNION
    Quaternion q;

    // IMU_LINEAR_ACCEL
    Vec3  linearAccel;            // m/s^2, gravity removed, body frame

    // IMU_YAW_TRACKING
    float yawContinuousDeg = 0;   // total rotation since zeroYaw(); does NOT jump at +-180 (370 stays 370)
    float yawFromMarkDeg   = 0;   // degrees turned since markYaw(): the "did it rotate 90?" number

    // IMU_MOTION
    bool  stationary = false;     // robot has been still for a while
    float tiltDeg = 0;            // angle between robot Z and vertical (0 = level)
    float accelMagnitudeG = 0;    // about 1.0 at rest

    bool has(uint32_t channels) const { return (available & channels) == channels; }
};

// Driver health (separate from the data so services can check it cheaply).
struct ImuStatus
{
    bool     initialized    = false;
    bool     healthy        = false;   // fresh samples arriving
    bool     gyroCalibrated = false;
    uint8_t  chipId         = 0;       // WHO_AM_I (0x68 = MPU6050)
    uint32_t errorCount     = 0;       // failed reads since init
    uint32_t sampleAgeMs    = 0;       // time since the last good sample
    Vec3     gyroBiasDps;              // bias currently subtracted
};

// JSON for the web UI / telemetry / logs. Writes only the channels present in d.available.
// Returns the length, or -1 if the buffer is too small.
int imuToJson(char* buf, size_t size, const ImuData& d);

// ================================================================================================
//  2. WHAT YOU TUNE  - every setting has a default, change only what you need:
//         ImuConfig c;  c.channels = IMU_ORIENTATION;  c.mount.axis[0] = 1;  ImuDriver imu(c);
// ================================================================================================

// Maps the chip's axes to the robot's axes:   body[i] = sign[i] * chip[axis[i]]   (0 = X, 1 = Y, 2 = Z)
// Default = chip flat, chip X pointing forward, component side up.
// Example: chip X pointing to the robot's LEFT:  axis = {1,0,2}, sign = {-1,1,1}
struct ImuMount
{
    uint8_t axis[3] = { 0, 1, 2 };
    int8_t  sign[3] = { 1, 1, 1 };
};

struct ImuConfig
{
    // ---- wiring ----
    uint8_t  sdaPin       = Pins::PIN_IMU_SDA;
    uint8_t  sclPin       = Pins::PIN_IMU_SCL;
    uint8_t  i2cAddress   = 0x68;       // 0x69 if AD0 is tied high
    uint32_t i2cFreqHz    = 400000;
    uint16_t i2cTimeoutMs = 20;

    // ---- which feedbacks to produce ----
    uint32_t channels = IMU_ORIENTATION | IMU_YAW_TRACKING | IMU_GYRO | IMU_ACCEL | IMU_MOTION;

    // ---- sensor ----
    uint16_t sampleRateHz = 100;        // 1..1000
    uint8_t  accelRangeG  = 4;          // 2, 4, 8, 16
    uint16_t gyroRangeDps = 500;        // 250, 500, 1000, 2000
    uint16_t dlpfHz       = 44;         // on-chip low-pass: 260, 184, 94, 44, 21, 10, 5 (lower = smoother, slower)
    bool     skipWhoAmICheck = false;   // true only for clones reporting an unknown ID

    // ---- mounting ----
    ImuMount mount;

    // ---- calibration ----
    // Accel (body frame, in g): corrected = (raw - offset) * scale. Measure with the robot level.
    Vec3     accelOffsetG;
    Vec3     accelScale = { 1.0f, 1.0f, 1.0f };
    // Gyro: measured at boot while the robot is still; rejected if it moves (fallback = gyroBiasDps).
    bool     calibrateGyroOnInit = true;
    uint16_t gyroCalSamples      = 200;     // ~2 s at 100 Hz
    float    gyroCalMaxNoiseDps  = 1.5f;
    Vec3     gyroBiasDps;                   // body frame

    // ---- orientation filter ----
    float    tiltTimeConstantS = 0.5f;      // how fast gravity corrects roll/pitch drift (s)
    float    accelRejectG      = 0.25f;     // ignore gravity correction when |accel| is this far from 1 g (bumps)

    // ---- yaw drift control ----
    float    stationaryGyroDps       = 1.0f;    // below this rate (and quiet accel) the robot counts as "still"
    float    stationaryAccelG        = 0.05f;
    uint16_t stationaryTimeMs        = 300;
    bool     adaptiveGyroBias        = true;    // while still, keep re-learning the gyro bias
    float    gyroBiasTimeConstantS   = 2.0f;
    bool     freezeYawWhenStationary = true;    // no yaw creep while parked

    // ---- health ----
    uint16_t staleTimeoutMs    = 200;       // no good sample for this long -> healthy = false
    uint8_t  reinitAfterErrors = 10;        // consecutive failed reads before the chip is re-configured
};

// ================================================================================================
//  3. THE DRIVER
// ================================================================================================
class ImuDriver
{
    public:
        using Listener = std::function<void(const ImuData&)>;
        static constexpr size_t MAX_LISTENERS = 4;

        explicit ImuDriver(const ImuConfig& config = ImuConfig{});

        // Starts I2C, identifies/configures the chip, calibrates the gyro (KEEP THE ROBOT STILL ~2 s).
        bool init();
        // Call from loop() as often as possible. Takes a sample when due, updates data(), calls listeners.
        // Returns true when a NEW sample was produced.
        bool update();

        // ---- feedback ----
        const ImuData& data() const     { return latest; }
        ImuData        snapshot() const { return latest; }
        ImuStatus      status() const;
        const char*    lastError() const { return errorText; }

        // ---- choose the feedbacks (any time, applies from the next sample) ----
        void     setChannels(uint32_t mask)     { cfg.channels = mask; }
        void     enableChannels(uint32_t mask)  { cfg.channels |= mask; }
        void     disableChannels(uint32_t mask) { cfg.channels &= ~mask; }
        uint32_t channels() const               { return cfg.channels; }

        // ---- push feedback to other services ----
        bool addListener(Listener fn);          // false when MAX_LISTENERS is reached
        void clearListeners() { listenerCount = 0; }

        // ---- heading helpers ----
        void  zeroYaw();                        // current heading becomes 0 (also clears the mark)
        void  markYaw();                        // yawFromMarkDeg counts from here
        float yawFromMarkDeg() const;           // works even if IMU_YAW_TRACKING is off

        // ---- calibration ----
        bool recalibrateGyro();                 // blocks ~2 s, robot must be still; keeps the old bias if it moved

        const ImuConfig& config() const { return cfg; }

    private:
        struct Sample { Vec3 accelG; Vec3 gyroDps; float tempC; };

        ImuConfig cfg;
        ImuData   latest;

        bool        initialized = false, gyroCalibrated = false;
        uint8_t     chipId = 0;
        const char* errorText = "not initialised";

        float accelLsbPerG = 8192.0f, gyroLsbPerDps = 65.5f;
        Vec3  gyroBias;                          // body frame, deg/s

        uint32_t samplePeriodUs = 10000, lastSampleUs = 0, lastGoodMs = 0, lastReinitMs = 0;
        uint32_t errorCount = 0, sampleCount = 0;
        uint8_t  consecutiveErrors = 0;

        // stationary detection
        bool     stillTracking = false, stationary = false;
        uint32_t stillSinceMs = 0;

        // orientation state (radians). yawRad is continuous (never wrapped).
        float rollRad = 0, pitchRad = 0, yawRad = 0, yawRateRad = 0, yawMarkDeg = 0;
        bool  orientationReady = false;

        Listener listeners[MAX_LISTENERS];
        size_t   listenerCount = 0;

        // chip layer: the only functions that know the MPU6050 registers (change these to swap the chip)
        bool writeReg(uint8_t reg, uint8_t value);
        bool readRegs(uint8_t reg, uint8_t* buf, size_t len);
        bool configureChip();
        bool readSample(Sample& out);            // scaled, mounted, accel-calibrated; gyro NOT bias-corrected

        // processing
        void applyDerivedSettings();
        void updateStationary(const Vec3& gyroRaw, float accelNormG, float dt);
        void updateOrientation(const Vec3& accelG, const Vec3& gyroRadS, float dt, bool integrateYaw);
        void fillData(const Sample& s, const Vec3& gyro, float accelNormG, uint32_t nowMs);
};
