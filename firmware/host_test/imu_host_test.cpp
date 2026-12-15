// Level 0: runs on your PC, no ESP32 needed. Tests the REAL ImuDriver (orientation, calibration, JSON) with a
// fake I2C MPU6050 and a simulated clock.
//
//   cd firmware
//   g++ -std=c++17 -Wall -Isrc -Iinclude -Ihost_test/stubs host_test/imu_host_test.cpp src/drivers/imu/imu_driver.cpp -o host_test/imu_run
//   ./host_test/imu_run
#include <cstdio>
#include <cmath>
#include <cstring>
#include "Arduino.h"
#include "Wire.h"
#include "drivers/imu/imu_driver.hpp"

static int passed = 0, failed = 0;
#define CHECK(cond, ...) do { if (cond) { ++passed; } else { ++failed; \
    std::printf("  FAIL (line %d): ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

// Write what the "sensor" currently measures (default ranges: 4 g -> 8192 LSB/g, 500 dps -> 65.5 LSB/dps)
static void setSensor(float axg, float ayg, float azg, float gxDps, float gyDps, float gzDps, float tempC = 25.0f)
{
    auto put = [](int reg, float v, float lsb) {
        int16_t r = (int16_t)std::lround(v * lsb);
        Wire.regs[reg] = (uint8_t)((uint16_t)r >> 8); Wire.regs[reg + 1] = (uint8_t)(r & 0xFF);
    };
    put(0x3B, axg, 8192.f); put(0x3D, ayg, 8192.f); put(0x3F, azg, 8192.f);
    put(0x41, (tempC - 36.53f), 340.f);
    put(0x43, gxDps, 65.5f); put(0x45, gyDps, 65.5f); put(0x47, gzDps, 65.5f);
}

// advance simulated time, calling update() like loop() would
static void run(ImuDriver& imu, float seconds)
{
    const uint32_t end = g_nowUs + (uint32_t)(seconds * 1e6f);
    while (g_nowUs < end) { g_nowUs += 1000; imu.update(); }
}

static ImuConfig baseCfg()
{
    ImuConfig c;
    c.gyroCalSamples = 50;
    return c;
}

int main()
{
    std::printf("[init] chip detection, register setup, gyro calibration\n");
    {
        setSensor(0, 0, 1.0f, 0.8f, -0.4f, 0.3f);          // level, with a constant gyro bias
        ImuDriver imu(baseCfg());
        CHECK(imu.init(), "init failed: %s", imu.lastError());
        CHECK(Wire.regs[0x1B] == (1 << 3), "gyro range register = %02X", Wire.regs[0x1B]);   // 500 dps
        CHECK(Wire.regs[0x1C] == (1 << 3), "accel range register = %02X", Wire.regs[0x1C]);  // 4 g
        CHECK(Wire.regs[0x1A] == 3, "DLPF register = %02X", Wire.regs[0x1A]);                // 44 Hz
        CHECK(Wire.regs[0x19] == 9, "sample divider = %u (100 Hz)", Wire.regs[0x19]);
        ImuStatus s = imu.status();
        CHECK(s.gyroCalibrated, "gyro calibration should succeed");
        CHECK(near(s.gyroBiasDps.x, 0.8f, 0.05f) && near(s.gyroBiasDps.z, 0.3f, 0.05f), "bias %.2f %.2f %.2f", s.gyroBiasDps.x, s.gyroBiasDps.y, s.gyroBiasDps.z);
    }
    {
        Wire.regs[0x75] = 0x12; ImuDriver imu(baseCfg());
        CHECK(!imu.init(), "unknown chip ID must fail"); Wire.regs[0x75] = 0x68;
        Wire.failReads = true; ImuDriver imu2(baseCfg());
        CHECK(!imu2.init(), "no answer on I2C must fail"); Wire.failReads = false;
    }

    std::printf("[level robot] orientation, linear accel, motion\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(baseCfg()); imu.init();
        run(imu, 1.0f);
        const ImuData& d = imu.data();
        CHECK(d.has(IMU_ORIENTATION | IMU_ACCEL | IMU_GYRO | IMU_MOTION), "default channels missing");
        CHECK(near(d.rollDeg, 0, 0.5f) && near(d.pitchDeg, 0, 0.5f) && near(d.yawDeg, 0, 0.5f), "roll %.2f pitch %.2f yaw %.2f", d.rollDeg, d.pitchDeg, d.yawDeg);
        CHECK(near(d.accel.z, 9.80665f, 0.05f), "accel z = %.3f", d.accel.z);
        CHECK(d.stationary, "should be stationary");
        CHECK(near(d.tiltDeg, 0, 0.5f), "tilt %.2f", d.tiltDeg);
        CHECK(!d.has(IMU_QUATERNION), "quaternion was not requested");
    }

    std::printf("[tilt] static roll / pitch from gravity\n");
    {
        const float a = 30.0f * 3.14159265f / 180.0f;
        setSensor(0, std::sin(a), std::cos(a), 0, 0, 0);            // rolled +30 deg
        ImuDriver imu(baseCfg()); imu.init(); run(imu, 1.0f);
        CHECK(near(imu.data().rollDeg, 30.0f, 0.7f), "roll %.2f", imu.data().rollDeg);
        CHECK(near(imu.data().tiltDeg, 30.0f, 0.7f), "tilt %.2f", imu.data().tiltDeg);

        setSensor(-std::sin(a), 0, std::cos(a), 0, 0, 0);           // pitched +30 deg
        ImuDriver imu2(baseCfg()); imu2.init(); run(imu2, 1.0f);
        CHECK(near(imu2.data().pitchDeg, 30.0f, 0.7f), "pitch %.2f", imu2.data().pitchDeg);

        ImuConfig c = baseCfg(); c.channels = IMU_ALL;
        ImuDriver imu3(c); imu3.init(); run(imu3, 1.0f);
        CHECK(near(imu3.data().linearAccel.x, 0, 0.2f) && near(imu3.data().linearAccel.z, 0, 0.2f),
              "linear accel at rest should be ~0: %.2f %.2f %.2f", imu3.data().linearAccel.x, imu3.data().linearAccel.y, imu3.data().linearAccel.z);
        const Quaternion q = imu3.data().q;
        CHECK(near(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z, 1.0f, 0.001f), "quaternion not unit");
    }

    std::printf("[turn] yaw from gyro Z: rotate left 90 deg, then past 180\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(baseCfg()); imu.init(); run(imu, 0.5f);
        imu.markYaw();
        setSensor(0, 0, 1.0f, 0, 0, 90.0f);                         // turning left at 90 deg/s
        run(imu, 1.0f);
        setSensor(0, 0, 1.0f, 0, 0, 0);
        run(imu, 0.3f);
        const ImuData& d = imu.data();
        CHECK(near(d.yawDeg, 90.0f, 2.0f), "yaw %.2f (expected 90)", d.yawDeg);
        CHECK(near(d.yawFromMarkDeg, 90.0f, 2.0f), "turned %.2f", d.yawFromMarkDeg);
        CHECK(near(imu.yawFromMarkDeg(), 90.0f, 2.0f), "helper %.2f", imu.yawFromMarkDeg());

        setSensor(0, 0, 1.0f, 0, 0, 90.0f);                         // another 180 deg -> 270 total
        run(imu, 2.0f);
        setSensor(0, 0, 1.0f, 0, 0, 0); run(imu, 0.3f);
        CHECK(near(imu.data().yawContinuousDeg, 270.0f, 4.0f), "continuous %.2f", imu.data().yawContinuousDeg);
        CHECK(near(imu.data().yawDeg, -90.0f, 4.0f), "wrapped yaw %.2f (expected -90)", imu.data().yawDeg);

        imu.zeroYaw(); run(imu, 0.2f);
        CHECK(near(imu.data().yawDeg, 0, 0.5f), "after zeroYaw: %.2f", imu.data().yawDeg);

        setSensor(0, 0, 1.0f, 0, 0, -90.0f); run(imu, 0.5f);         // clockwise = negative
        CHECK(imu.data().yawDeg < -40.0f, "clockwise should be negative: %.2f", imu.data().yawDeg);
    }

    std::printf("[drift] parked robot: no yaw creep from a small gyro offset\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(baseCfg()); imu.init();
        setSensor(0, 0, 1.0f, 0, 0, 0.5f);                          // bias appears after calibration (thermal drift)
        run(imu, 20.0f);
        CHECK(std::fabs(imu.data().yawDeg) < 1.0f, "yaw crept to %.2f while parked", imu.data().yawDeg);
    }

    std::printf("[mount] axis remap\n");
    {
        ImuConfig c = baseCfg();
        c.mount.axis[0] = 1; c.mount.axis[1] = 0; c.mount.axis[2] = 2;   // body X = chip Y, body Y = -chip X
        c.mount.sign[0] = 1; c.mount.sign[1] = -1; c.mount.sign[2] = 1;
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(c); imu.init(); run(imu, 0.3f);
        setSensor(0, 0, 1.0f, 0, 0, 0); 
        setSensor(0, 0, 1.0f, 30.0f, 0, 0);                         // chip X rate -> body Y rate (negated)
        run(imu, 0.1f);
        CHECK(near(imu.data().gyro.y, -30.0f, 1.0f) && near(imu.data().gyro.x, 0, 1.0f),
              "remapped gyro: %.1f %.1f %.1f", imu.data().gyro.x, imu.data().gyro.y, imu.data().gyro.z);
    }

    std::printf("[channels] choose what you get, change at runtime\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuConfig c = baseCfg(); c.channels = IMU_ORIENTATION;
        ImuDriver imu(c); imu.init(); run(imu, 0.3f);
        CHECK(imu.data().available == IMU_ORIENTATION, "available = %02X", imu.data().available);
        CHECK(imu.data().accel.z == 0.0f, "unrequested accel must stay 0");
        imu.enableChannels(IMU_QUATERNION | IMU_TEMPERATURE); run(imu, 0.1f);
        CHECK(imu.data().has(IMU_QUATERNION | IMU_TEMPERATURE | IMU_ORIENTATION), "enable failed");
        CHECK(near(imu.data().temperatureC, 25.0f, 0.5f), "temp %.2f", imu.data().temperatureC);
        imu.disableChannels(IMU_ORIENTATION); run(imu, 0.1f);
        CHECK(!imu.data().has(IMU_ORIENTATION), "disable failed");
        CHECK(imuChannelFromName("orient") == IMU_ORIENTATION && imuChannelFromName("nope") == IMU_NONE, "name lookup");
    }

    std::printf("[listeners] push feedback to services\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(baseCfg()); imu.init();
        int calls = 0; float lastYaw = 99;
        CHECK(imu.addListener([&](const ImuData& d) { ++calls; lastYaw = d.yawDeg; }), "addListener");
        imu.addListener([&](const ImuData&) { ++calls; });
        run(imu, 1.0f);
        CHECK(calls >= 180 && calls <= 210, "2 listeners x ~100 samples, got %d", calls);
        CHECK(near(lastYaw, 0, 1.0f), "listener yaw %.2f", lastYaw);
        for (int i = 0; i < 10; ++i) imu.addListener([](const ImuData&) {});
        CHECK(!imu.addListener([](const ImuData&) {}), "must refuse beyond MAX_LISTENERS");
    }

    std::printf("[health] I2C failure and recovery\n");
    {
        setSensor(0, 0, 1.0f, 0, 0, 0);
        ImuDriver imu(baseCfg()); imu.init(); run(imu, 0.5f);
        CHECK(imu.status().healthy, "should be healthy");
        Wire.failReads = true; run(imu, 1.0f);
        CHECK(!imu.status().healthy && imu.status().errorCount > 50, "should be unhealthy, errors=%lu", (unsigned long)imu.status().errorCount);
        Wire.failReads = false; run(imu, 0.5f);
        CHECK(imu.status().healthy, "should recover");
    }

    std::printf("[json] only enabled channels are written\n");
    {
        ImuData d; d.available = IMU_ORIENTATION | IMU_MOTION; d.yawDeg = 12.345f; d.stationary = true; d.timestampMs = 1000;
        char buf[256];
        int n = imuToJson(buf, sizeof(buf), d);
        std::printf("   %s\n", buf);
        CHECK(n > 0 && std::strstr(buf, "\"yaw\":12.35") && std::strstr(buf, "\"still\":true") && !std::strstr(buf, "\"acc\":"), "json content");
        char tiny[10];
        CHECK(imuToJson(tiny, sizeof(tiny), d) == -1, "too small buffer must return -1");
        d.yawDeg = NAN; n = imuToJson(buf, sizeof(buf), d);
        CHECK(std::strstr(buf, "\"yaw\":null"), "NaN -> null");
    }

    std::printf("\n%d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
