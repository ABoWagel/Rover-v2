#include "imu_driver.hpp"
#include <Arduino.h>
#include <Wire.h>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <utility>

// ================================================================================================
//  Helpers
// ================================================================================================
namespace
{
    // MPU6050-family registers
    constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
    constexpr uint8_t REG_CONFIG       = 0x1A;
    constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
    constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;   // 14 bytes: accel XYZ, temp, gyro XYZ (big endian)
    constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
    constexpr uint8_t REG_WHO_AM_I     = 0x75;

    constexpr float G_TO_MS2 = 9.80665f;
    constexpr float PI_F     = 3.14159265f;
    constexpr float DEG2RAD  = PI_F / 180.0f;
    constexpr float RAD2DEG  = 180.0f / PI_F;

    bool    knownChip(uint8_t id) { return id == 0x68 || id == 0x70 || id == 0x71 || id == 0x72; }
    int16_t be16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
    float   clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
    float   norm3(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
    float   axisOf(const Vec3& v, uint8_t i) { return i == 0 ? v.x : (i == 1 ? v.y : v.z); }

    float wrapPi(float a)
    {
        while (a >  PI_F) a -= 2.0f * PI_F;
        while (a < -PI_F) a += 2.0f * PI_F;
        return a;
    }

    Vec3 remap(const Vec3& in, const ImuMount& m)
    {
        return { m.sign[0] * axisOf(in, m.axis[0]), m.sign[1] * axisOf(in, m.axis[1]), m.sign[2] * axisOf(in, m.axis[2]) };
    }

    // DLPF value for the CONFIG register (0 = 260 Hz ... 6 = 5 Hz)
    uint8_t dlpfRegister(uint16_t hz)
    {
        if (hz >= 260) return 0;
        if (hz >= 184) return 1;
        if (hz >= 94)  return 2;
        if (hz >= 44)  return 3;
        if (hz >= 21)  return 4;
        if (hz >= 10)  return 5;
        return 6;
    }
}

// ================================================================================================
//  Construction / settings
// ================================================================================================
ImuDriver::ImuDriver(const ImuConfig& config) : cfg(config)
{
    applyDerivedSettings();
    gyroBias = cfg.gyroBiasDps;
}

void ImuDriver::applyDerivedSettings()
{
    // fall back to supported values
    if (cfg.accelRangeG != 2 && cfg.accelRangeG != 4 && cfg.accelRangeG != 8 && cfg.accelRangeG != 16) cfg.accelRangeG = 4;
    if (cfg.gyroRangeDps != 250 && cfg.gyroRangeDps != 500 && cfg.gyroRangeDps != 1000 && cfg.gyroRangeDps != 2000) cfg.gyroRangeDps = 500;
    if (cfg.sampleRateHz < 1)    cfg.sampleRateHz = 1;
    if (cfg.sampleRateHz > 1000) cfg.sampleRateHz = 1000;

    switch (cfg.accelRangeG)  { case 2: accelLsbPerG = 16384.0f; break; case 4: accelLsbPerG = 8192.0f; break;
                                case 8: accelLsbPerG = 4096.0f;  break; default: accelLsbPerG = 2048.0f; }
    switch (cfg.gyroRangeDps) { case 250: gyroLsbPerDps = 131.0f; break; case 500: gyroLsbPerDps = 65.5f; break;
                                case 1000: gyroLsbPerDps = 32.8f; break; default: gyroLsbPerDps = 16.4f; }
    samplePeriodUs = 1000000UL / cfg.sampleRateHz;
}

// ================================================================================================
//  CHIP LAYER (MPU6050 registers). Swap the IMU chip by changing only this section.
// ================================================================================================
bool ImuDriver::writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(cfg.i2cAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool ImuDriver::readRegs(uint8_t reg, uint8_t* buf, size_t len)
{
    Wire.beginTransmission(cfg.i2cAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint16_t)cfg.i2cAddress, (size_t)len, true) != len) return false;
    for (size_t i = 0; i < len; ++i) buf[i] = (uint8_t)Wire.read();
    return true;
}

bool ImuDriver::configureChip()
{
    writeReg(REG_PWR_MGMT_1, 0x80);                        // reset (ignore result: some clones NACK)
    delay(100);
    if (!writeReg(REG_PWR_MGMT_1, 0x01)) return false;     // wake up, clock = gyro X PLL
    delay(10);

    const uint8_t  dlpf = dlpfRegister(cfg.dlpfHz);
    uint16_t       div  = ((dlpf == 0) ? 8000 : 1000) / cfg.sampleRateHz;
    div = (div == 0) ? 0 : (uint16_t)(div - 1);
    if (div > 255) div = 255;

    const uint8_t gyroSel = (cfg.gyroRangeDps == 250) ? 0 : (cfg.gyroRangeDps == 500) ? 1 : (cfg.gyroRangeDps == 1000) ? 2 : 3;
    const uint8_t accSel  = (cfg.accelRangeG == 2) ? 0 : (cfg.accelRangeG == 4) ? 1 : (cfg.accelRangeG == 8) ? 2 : 3;

    const bool ok = writeReg(REG_SMPLRT_DIV, (uint8_t)div)
                 && writeReg(REG_CONFIG, dlpf)
                 && writeReg(REG_GYRO_CONFIG, (uint8_t)(gyroSel << 3))
                 && writeReg(REG_ACCEL_CONFIG, (uint8_t)(accSel << 3));
    delay(50);                                             // let the filters settle
    return ok;
}

bool ImuDriver::readSample(Sample& out)
{
    uint8_t b[14];
    if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;

    const Vec3 acc = { be16(&b[0]) / accelLsbPerG,  be16(&b[2]) / accelLsbPerG,  be16(&b[4]) / accelLsbPerG };
    const Vec3 gyr = { be16(&b[8]) / gyroLsbPerDps, be16(&b[10]) / gyroLsbPerDps, be16(&b[12]) / gyroLsbPerDps };
    const int16_t t = be16(&b[6]);
    out.tempC = (chipId == 0x68) ? (t / 340.0f + 36.53f)   // MPU6050
                                 : (t / 333.87f + 21.0f);  // MPU6500 / 9250

    out.accelG  = remap(acc, cfg.mount);
    out.gyroDps = remap(gyr, cfg.mount);
    out.accelG.x = (out.accelG.x - cfg.accelOffsetG.x) * cfg.accelScale.x;
    out.accelG.y = (out.accelG.y - cfg.accelOffsetG.y) * cfg.accelScale.y;
    out.accelG.z = (out.accelG.z - cfg.accelOffsetG.z) * cfg.accelScale.z;
    return true;
}

// ================================================================================================
//  INIT / CALIBRATION
// ================================================================================================
bool ImuDriver::init()
{
    initialized = false;
    applyDerivedSettings();

    Wire.begin(cfg.sdaPin, cfg.sclPin);
    Wire.setClock(cfg.i2cFreqHz);
    Wire.setTimeOut(cfg.i2cTimeoutMs);

    uint8_t id = 0;
    if (!readRegs(REG_WHO_AM_I, &id, 1)) { errorText = "IMU does not answer on I2C (check wiring, power, address)"; return false; }
    chipId = id;
    if (!knownChip(id) && !cfg.skipWhoAmICheck) { errorText = "unknown chip ID (set skipWhoAmICheck for clones)"; return false; }
    if (!configureChip()) { errorText = "could not configure the IMU"; return false; }

    orientationReady = false; rollRad = pitchRad = yawRad = yawRateRad = 0; yawMarkDeg = 0;
    gyroBias = cfg.gyroBiasDps;
    initialized = true;
    errorText = "ok";
    lastSampleUs = micros();
    lastGoodMs = millis();
    consecutiveErrors = 0;

    if (cfg.calibrateGyroOnInit && !recalibrateGyro())
        errorText = "gyro calibration rejected (robot moved?) - using fallback bias";
    return true;
}

bool ImuDriver::recalibrateGyro()
{
    if (!initialized) return false;

    const uint16_t n = cfg.gyroCalSamples < 10 ? 10 : cfg.gyroCalSamples;
    double sum[3] = {0, 0, 0}, sumSq[3] = {0, 0, 0};
    uint16_t got = 0;

    for (uint16_t i = 0; i < n; ++i)
    {
        Sample s;
        if (readSample(s))
        {
            const double v[3] = { s.gyroDps.x, s.gyroDps.y, s.gyroDps.z };
            for (int a = 0; a < 3; ++a) { sum[a] += v[a]; sumSq[a] += v[a] * v[a]; }
            ++got;
        }
        delay(1000UL / cfg.sampleRateHz);
    }
    if (got < n / 2) { gyroCalibrated = false; return false; }

    double mean[3], sd[3];
    for (int a = 0; a < 3; ++a)
    {
        mean[a] = sum[a] / got;
        const double var = sumSq[a] / got - mean[a] * mean[a];
        sd[a] = var > 0 ? std::sqrt(var) : 0;
    }
    if (sd[0] > cfg.gyroCalMaxNoiseDps || sd[1] > cfg.gyroCalMaxNoiseDps || sd[2] > cfg.gyroCalMaxNoiseDps)
    {
        gyroCalibrated = false;                 // robot was moving: keep the previous bias
        return false;
    }

    gyroBias = { (float)mean[0], (float)mean[1], (float)mean[2] };
    gyroCalibrated = true;
    stillTracking = false; stationary = false;
    orientationReady = false; yawRad = 0; yawMarkDeg = 0;   // restart the filter from gravity
    lastSampleUs = micros();
    return true;
}

// ================================================================================================
//  UPDATE LOOP
// ================================================================================================
bool ImuDriver::update()
{
    if (!initialized) return false;

    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - lastSampleUs;
    if (elapsedUs < samplePeriodUs) return false;
    lastSampleUs = nowUs;

    const uint32_t nowMs = millis();
    Sample s;
    if (!readSample(s))
    {
        ++errorCount;
        if (consecutiveErrors < 255) ++consecutiveErrors;
        if (consecutiveErrors >= cfg.reinitAfterErrors && nowMs - lastReinitMs > 1000)
        {
            lastReinitMs = nowMs;               // bus glitch / chip brown-out: try to bring it back
            Wire.begin(cfg.sdaPin, cfg.sclPin);
            Wire.setClock(cfg.i2cFreqHz);
            configureChip();
        }
        return false;
    }
    consecutiveErrors = 0;
    lastGoodMs = nowMs;

    float dt = elapsedUs * 1e-6f;
    if (dt > 0.1f) dt = 0.1f;                   // after a long pause do not integrate a huge step

    const float accelNorm = norm3(s.accelG);
    updateStationary(s.gyroDps, accelNorm, dt);

    const Vec3 gyro = { s.gyroDps.x - gyroBias.x, s.gyroDps.y - gyroBias.y, s.gyroDps.z - gyroBias.z };

    const uint32_t needsFusion = IMU_ORIENTATION | IMU_QUATERNION | IMU_LINEAR_ACCEL | IMU_YAW_TRACKING;
    if (cfg.channels & needsFusion)
    {
        const Vec3 gRad = { gyro.x * DEG2RAD, gyro.y * DEG2RAD, gyro.z * DEG2RAD };
        updateOrientation(s.accelG, gRad, dt, !(cfg.freezeYawWhenStationary && stationary));
    }

    ++sampleCount;
    fillData(s, gyro, accelNorm, nowMs);
    for (size_t i = 0; i < listenerCount; ++i) listeners[i](latest);
    return true;
}

// "Is the robot still?" + keep re-learning the gyro bias while it is.
void ImuDriver::updateStationary(const Vec3& gyroRaw, float accelNormG, float dt)
{
    const Vec3 g = { gyroRaw.x - gyroBias.x, gyroRaw.y - gyroBias.y, gyroRaw.z - gyroBias.z };
    const bool quiet = norm3(g) < cfg.stationaryGyroDps && std::fabs(accelNormG - 1.0f) < cfg.stationaryAccelG;
    const uint32_t nowMs = millis();

    if (quiet)
    {
        if (!stillTracking) { stillTracking = true; stillSinceMs = nowMs; }
        stationary = (nowMs - stillSinceMs) >= cfg.stationaryTimeMs;
    }
    else { stillTracking = false; stationary = false; }

    if (stationary && cfg.adaptiveGyroBias)
    {
        const float k = dt / (cfg.gyroBiasTimeConstantS + dt);
        gyroBias.x += k * (gyroRaw.x - gyroBias.x);
        gyroBias.y += k * (gyroRaw.y - gyroBias.y);
        gyroBias.z += k * (gyroRaw.z - gyroBias.z);
    }
}

// Orientation filter: roll/pitch = gyro integration corrected by gravity (complementary filter).
// Yaw = gyro integration only (gyro + accel cannot know absolute heading).
void ImuDriver::updateOrientation(const Vec3& a, const Vec3& w, float dt, bool integrateYaw)
{
    const float norm = norm3(a);
    const float accRoll  = std::atan2(a.y, a.z);
    const float accPitch = std::atan2(-a.x, std::sqrt(a.y * a.y + a.z * a.z));

    if (!orientationReady)                      // first sample: roll/pitch straight from gravity
    {
        if (norm < 0.5f) return;
        rollRad = accRoll; pitchRad = accPitch; orientationReady = true;
        return;
    }

    // 1) predict: integrate the gyro through the Euler kinematics (valid while tilted too)
    const float limit = 89.0f * DEG2RAD;
    const float p  = clampf(pitchRad, -limit, limit);
    const float sr = std::sin(rollRad), cr = std::cos(rollRad), tp = std::tan(p), cp = std::cos(p);
    rollRad    += (w.x + sr * tp * w.y + cr * tp * w.z) * dt;
    pitchRad   += (cr * w.y - sr * w.z) * dt;
    yawRateRad  = (sr * w.y + cr * w.z) / cp;
    if (integrateYaw) yawRad += yawRateRad * dt;
    rollRad  = wrapPi(rollRad);
    pitchRad = clampf(pitchRad, -limit, limit);

    // 2) correct: pull roll/pitch toward gravity, only when the accelerometer is trustworthy
    if (std::fabs(norm - 1.0f) <= cfg.accelRejectG)
    {
        const float k = dt / (cfg.tiltTimeConstantS + dt);
        rollRad  = wrapPi(rollRad + k * wrapPi(accRoll - rollRad));
        pitchRad = pitchRad + k * (accPitch - pitchRad);
    }
}

// Builds the output struct. Only the channels you asked for are filled; the rest stay 0.
void ImuDriver::fillData(const Sample& s, const Vec3& gyro, float accelNormG, uint32_t nowMs)
{
    ImuData d;
    d.timestampMs = nowMs;
    d.sampleCount = sampleCount;
    const uint32_t want = cfg.channels;

    if (want & IMU_ACCEL)       { d.accel = { s.accelG.x * G_TO_MS2, s.accelG.y * G_TO_MS2, s.accelG.z * G_TO_MS2 }; d.available |= IMU_ACCEL; }
    if (want & IMU_GYRO)        { d.gyro = gyro;                  d.available |= IMU_GYRO; }
    if (want & IMU_TEMPERATURE) { d.temperatureC = s.tempC;       d.available |= IMU_TEMPERATURE; }

    if (orientationReady)
    {
        if (want & IMU_ORIENTATION)
        {
            d.rollDeg = rollRad * RAD2DEG;  d.pitchDeg = pitchRad * RAD2DEG;
            d.yawDeg = wrapPi(yawRad) * RAD2DEG;  d.yawRateDps = yawRateRad * RAD2DEG;
            d.available |= IMU_ORIENTATION;
        }
        if (want & IMU_QUATERNION)
        {
            const float cr = std::cos(rollRad * 0.5f),  sr = std::sin(rollRad * 0.5f);
            const float cp = std::cos(pitchRad * 0.5f), sp = std::sin(pitchRad * 0.5f);
            const float cy = std::cos(yawRad * 0.5f),   sy = std::sin(yawRad * 0.5f);
            d.q = { cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                    cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy };
            d.available |= IMU_QUATERNION;
        }
        if (want & IMU_LINEAR_ACCEL)
        {   // gravity as the sensor feels it at rest in this orientation, subtracted from the reading
            const Vec3 g = { -std::sin(pitchRad), std::sin(rollRad) * std::cos(pitchRad), std::cos(rollRad) * std::cos(pitchRad) };
            d.linearAccel = { (s.accelG.x - g.x) * G_TO_MS2, (s.accelG.y - g.y) * G_TO_MS2, (s.accelG.z - g.z) * G_TO_MS2 };
            d.available |= IMU_LINEAR_ACCEL;
        }
        if (want & IMU_YAW_TRACKING)
        {
            d.yawContinuousDeg = yawRad * RAD2DEG;
            d.yawFromMarkDeg   = d.yawContinuousDeg - yawMarkDeg;
            d.available |= IMU_YAW_TRACKING;
        }
    }
    if (want & IMU_MOTION)
    {
        d.stationary = stationary;
        d.accelMagnitudeG = accelNormG;
        const float c = clampf(s.accelG.z / (accelNormG > 1e-3f ? accelNormG : 1.0f), -1.0f, 1.0f);
        d.tiltDeg = std::acos(c) * RAD2DEG;
        d.available |= IMU_MOTION;
    }
    latest = d;
}

// ================================================================================================
//  PUBLIC HELPERS
// ================================================================================================
bool ImuDriver::addListener(Listener fn)
{
    if (!fn || listenerCount >= MAX_LISTENERS) return false;
    listeners[listenerCount++] = std::move(fn);
    return true;
}

void  ImuDriver::zeroYaw()               { yawRad = 0; yawMarkDeg = 0; }
void  ImuDriver::markYaw()               { yawMarkDeg = yawRad * RAD2DEG; }
float ImuDriver::yawFromMarkDeg() const  { return yawRad * RAD2DEG - yawMarkDeg; }

ImuStatus ImuDriver::status() const
{
    ImuStatus st;
    st.initialized    = initialized;
    st.gyroCalibrated = gyroCalibrated;
    st.chipId         = chipId;
    st.errorCount     = errorCount;
    st.gyroBiasDps    = gyroBias;
    st.sampleAgeMs    = initialized ? (uint32_t)(millis() - lastGoodMs) : 0;
    st.healthy        = initialized && st.sampleAgeMs <= cfg.staleTimeoutMs;
    return st;
}

// ================================================================================================
//  JSON (only the channels present in d.available)
// ================================================================================================
namespace
{
    struct Out
    {
        char* buf; size_t size; size_t len = 0; bool ok = true;
        void put(const char* fmt, ...)
        {
            if (!ok) return;
            va_list ap; va_start(ap, fmt);
            const int n = std::vsnprintf(buf + len, size - len, fmt, ap);
            va_end(ap);
            if (n < 0 || (size_t)n >= size - len) { ok = false; return; }
            len += (size_t)n;
        }
        void num(float v, int decimals = 2) { if (!std::isfinite(v)) put("null"); else put("%.*f", decimals, (double)v); }  // JSON has no NaN
        void vec(const Vec3& v) { put("["); num(v.x); put(","); num(v.y); put(","); num(v.z); put("]"); }
    };
}

int imuToJson(char* buf, size_t size, const ImuData& d)
{
    if (size == 0) return -1;
    Out o{buf, size};
    o.put("{\"t\":%lu,\"n\":%lu", (unsigned long)d.timestampMs, (unsigned long)d.sampleCount);

    if (d.has(IMU_ACCEL))       { o.put(",\"acc\":"); o.vec(d.accel); }
    if (d.has(IMU_GYRO))        { o.put(",\"gyr\":"); o.vec(d.gyro); }
    if (d.has(IMU_TEMPERATURE)) { o.put(",\"temp\":"); o.num(d.temperatureC); }
    if (d.has(IMU_ORIENTATION))
    {
        o.put(",\"roll\":"); o.num(d.rollDeg);  o.put(",\"pitch\":");   o.num(d.pitchDeg);
        o.put(",\"yaw\":");  o.num(d.yawDeg);   o.put(",\"yawRate\":"); o.num(d.yawRateDps);
    }
    if (d.has(IMU_QUATERNION))
    {
        o.put(",\"q\":["); o.num(d.q.w, 4); o.put(","); o.num(d.q.x, 4); o.put(","); o.num(d.q.y, 4); o.put(","); o.num(d.q.z, 4); o.put("]");
    }
    if (d.has(IMU_LINEAR_ACCEL)) { o.put(",\"lin\":"); o.vec(d.linearAccel); }
    if (d.has(IMU_YAW_TRACKING)) { o.put(",\"yawCont\":"); o.num(d.yawContinuousDeg); o.put(",\"turned\":"); o.num(d.yawFromMarkDeg); }
    if (d.has(IMU_MOTION))
    {
        o.put(",\"still\":%s,\"tilt\":", d.stationary ? "true" : "false"); o.num(d.tiltDeg);
        o.put(",\"accG\":"); o.num(d.accelMagnitudeG, 3);
    }
    o.put("}");
    return o.ok ? (int)o.len : -1;
}
