#include "servo_motor_driver.hpp"
#include <algorithm>
#include <cmath>

bool   ServoMotorDriver::timerInitialized[LEDC_TIMER_MAX] = {};
int8_t ServoMotorDriver::nextAutoChannel = LEDC_CHANNEL_MAX - 1;

ServoMotorDriver::ServoMotorDriver(uint8_t pin)
{
    cfg.pin = pin;
    sanitizeConfig();
}

ServoMotorDriver::ServoMotorDriver(const ServoConfig& config) : cfg(config)
{
    sanitizeConfig();
}

void ServoMotorDriver::sanitizeConfig()
{
    if (cfg.maxPulseUs <= cfg.minPulseUs) { cfg.minPulseUs = 500; cfg.maxPulseUs = 2400; }
    if (cfg.maxAngleDeg <= cfg.minAngleDeg) { cfg.minAngleDeg = 0.0f; cfg.maxAngleDeg = 180.0f; }
    if (cfg.limitMinDeg > cfg.limitMaxDeg) std::swap(cfg.limitMinDeg, cfg.limitMaxDeg);
    // limits entirely outside the angle span would be unusable -> fall back to full span
    if (minLimitDeg() > maxLimitDeg()) { cfg.limitMinDeg = -1.0e9f; cfg.limitMaxDeg = 1.0e9f; }
}

bool ServoMotorDriver::init()
{
    if (initialized) return true;

    if (cfg.channel >= 0 && cfg.channel < LEDC_CHANNEL_MAX)
    {
        ledcChannel = (ledc_channel_t)cfg.channel;
    }
    else
    {
        if (nextAutoChannel < 0) return false;   // out of channels
        ledcChannel = (ledc_channel_t)nextAutoChannel--;
    }

    if (!timerInitialized[cfg.timer])
    {
        ledc_timer_config_t timerCfg = {};
        timerCfg.speed_mode      = LEDC_MODE;
        timerCfg.timer_num       = cfg.timer;
        timerCfg.duty_resolution = DUTY_RES;
        timerCfg.freq_hz         = SERVO_FREQ_HZ;
        timerCfg.clk_cfg         = LEDC_AUTO_CLK;
        if (ledc_timer_config(&timerCfg) != ESP_OK) return false;
        timerInitialized[cfg.timer] = true;
    }

    ledc_channel_config_t chCfg = {};
    chCfg.gpio_num   = cfg.pin;
    chCfg.speed_mode = LEDC_MODE;
    chCfg.channel    = ledcChannel;
    chCfg.timer_sel  = cfg.timer;
    chCfg.duty       = 0;
    chCfg.hpoint     = 0;
    if (ledc_channel_config(&chCfg) != ESP_OK) return false;

    initialized = true;
    return true;
}

// ---------- Conversion ----------
// logical angle -> (invert) -> (+trim) -> clamp to angle span -> pulse
uint16_t ServoMotorDriver::angleToPulseUs(float degrees) const
{
    float physical = cfg.inverted ? (cfg.minAngleDeg + cfg.maxAngleDeg - degrees) : degrees;
    physical += cfg.trimDeg;
    physical = std::clamp(physical, cfg.minAngleDeg, cfg.maxAngleDeg);

    const float t = (physical - cfg.minAngleDeg) / (cfg.maxAngleDeg - cfg.minAngleDeg);
    return (uint16_t)lroundf(cfg.minPulseUs + t * (cfg.maxPulseUs - cfg.minPulseUs));
}

float ServoMotorDriver::pulseUsToAngle(uint16_t us) const
{
    us = std::clamp(us, cfg.minPulseUs, cfg.maxPulseUs);

    const float t = (float)(us - cfg.minPulseUs) / (float)(cfg.maxPulseUs - cfg.minPulseUs);
    float physical = cfg.minAngleDeg + t * (cfg.maxAngleDeg - cfg.minAngleDeg);
    physical -= cfg.trimDeg;
    return cfg.inverted ? (cfg.minAngleDeg + cfg.maxAngleDeg - physical) : physical;
}

// ---------- Output ----------
void ServoMotorDriver::commandPulse(uint16_t us)
{
    us = std::clamp(us, cfg.minPulseUs, cfg.maxPulseUs);
    pulseUs    = us;
    hasCommand = true;
    enabled    = true;

    const uint32_t periodUs = 1000000UL / SERVO_FREQ_HZ;
    const uint32_t maxDuty  = (1UL << DUTY_RES) - 1;
    const uint32_t duty     = (uint32_t)((uint64_t)us * maxDuty / periodUs);

    ledc_set_duty(LEDC_MODE, ledcChannel, duty);
    ledc_update_duty(LEDC_MODE, ledcChannel);
}

void ServoMotorDriver::setAngle(float degrees)
{
    if (!initialized) return;
    degrees  = std::clamp(degrees, minLimitDeg(), maxLimitDeg());
    angleDeg = degrees;
    commandPulse(angleToPulseUs(degrees));
}

void ServoMotorDriver::setPulseUs(uint16_t us)
{
    if (!initialized) return;
    commandPulse(us);
    angleDeg = pulseUsToAngle(pulseUs);
}

void ServoMotorDriver::disable()
{
    if (!initialized) return;
    ledc_stop(LEDC_MODE, ledcChannel, 0);   // no pulses, pin low
    enabled = false;
}

void ServoMotorDriver::enable()
{
    if (!initialized || !hasCommand || enabled) return;
    commandPulse(pulseUs);                   // resume at the last commanded position
}

// ---------- Read-back ----------
float ServoMotorDriver::getAngle() const    { return hasCommand ? angleDeg : NAN; }
uint16_t ServoMotorDriver::getPulseUs() const { return hasCommand ? pulseUs : 0; }

// ---------- Limits / calibration ----------
float ServoMotorDriver::minLimitDeg() const { return std::max(cfg.minAngleDeg, cfg.limitMinDeg); }
float ServoMotorDriver::maxLimitDeg() const { return std::min(cfg.maxAngleDeg, cfg.limitMaxDeg); }

void ServoMotorDriver::reapply()
{
    if (!hasCommand) return;
    const bool wasEnabled = enabled;
    setAngle(angleDeg);                      // re-map / re-clamp with the new settings
    if (!wasEnabled) disable();              // a calibration change must not wake a disabled servo
}

void ServoMotorDriver::setAngleLimits(float minDeg, float maxDeg)
{
    if (minDeg > maxDeg) return;
    cfg.limitMinDeg = minDeg;
    cfg.limitMaxDeg = maxDeg;
    sanitizeConfig();
    reapply();
}

void ServoMotorDriver::setPulseRange(uint16_t minUs, uint16_t maxUs)
{
    if (maxUs <= minUs) return;
    cfg.minPulseUs = minUs;
    cfg.maxPulseUs = maxUs;
    reapply();
}

void ServoMotorDriver::setTrim(float trim)
{
    cfg.trimDeg = trim;
    reapply();
}
