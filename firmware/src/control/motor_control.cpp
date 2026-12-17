#include "drivers/dc_motor/dc_motor_driver.hpp"
#include "control/motor_control.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace
{
    constexpr float TWO_PI = 6.2831853071795864769f;
    constexpr float MAX_DUTY_PERCENT = 100.0f;
}

MotorController::MotorController(MotorDriver& driver, float ticksPerWheelRev, float wheelRadiusMeters)
    : driver(driver), ticksPerWheelRev(ticksPerWheelRev), wheelRadiusMeters(wheelRadiusMeters),
      kp(0.0f), ki(0.0f), kd(0.0f), maxIntegral(0.0f), maxDutyPercent(MAX_DUTY_PERCENT),
      targetVelocityRadPerSec(0.0f), targetPositionRad(0.0f),
      integralError(0.0f), previousError(0.0f), positionRad(0.0f),
      velocityRadPerSec(0.0f), previousTicks(driver.getTicks()),
      positionMode(false), pidInitialized(false), hardStopped(false)
{
}

void MotorController::setMaxDutyCycle(float maxDuty)
{
    if (!std::isfinite(maxDuty)) return;
    maxDutyPercent = std::clamp(maxDuty, 0.0f, MAX_DUTY_PERCENT);
}

void MotorController::setPIDGains(float kp, float ki, float kd, float maxIntegral)
{
    if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
        !std::isfinite(maxIntegral) || kp < 0.0f || ki < 0.0f ||
        kd < 0.0f || maxIntegral < 0.0f)
    {
        this->kp = this->ki = this->kd = this->maxIntegral = 0.0f;
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    this->maxIntegral = maxIntegral;
    if (maxIntegral == 0.0f) integralError = 0.0f;
    else integralError = std::clamp(integralError, -maxIntegral, maxIntegral);
}

void MotorController::setTargetVelocity(float targetVelRadPerSec)
{
    if (!std::isfinite(targetVelRadPerSec))
    {
        driver.brake();
        return;
    }

    hardStopped = false;
    if (positionMode)
    {
        positionMode = false;
        integralError = 0.0f;
    }
    if (targetVelRadPerSec == 0.0f)
    {
        stop();
        return;
    }
    this->targetVelocityRadPerSec = targetVelRadPerSec;
    previousError = targetVelocityRadPerSec - velocityRadPerSec;
    pidInitialized = true;
}

void MotorController::setTargetPosition(float targetPosRad)
{
    if (!std::isfinite(targetPosRad))
    {
        driver.brake();
        return;
    }

    hardStopped = false;
    if (!positionMode)
    {
        positionMode = true;
        integralError = 0.0f;
    }
    targetPositionRad = targetPosRad;
    previousError = targetPosRad - positionRad;
    pidInitialized = true;
}

void MotorController::update(float dt)
{
    const int32_t ticks = driver.getTicks();
    int64_t tickDelta = static_cast<int64_t>(ticks) - static_cast<int64_t>(previousTicks);
    if (tickDelta > INT32_MAX) tickDelta -= (int64_t{1} << 32);
    else if (tickDelta < INT32_MIN) tickDelta += (int64_t{1} << 32);
    previousTicks = ticks;

    if (!std::isfinite(ticksPerWheelRev) || ticksPerWheelRev <= 0.0f ||
        !std::isfinite(wheelRadiusMeters) || wheelRadiusMeters <= 0.0f)
    {
        velocityRadPerSec = 0.0f;
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    const float positionDelta = static_cast<float>(tickDelta) * (TWO_PI / ticksPerWheelRev);
    positionRad += positionDelta;
    if (!std::isfinite(positionRad) || !std::isfinite(dt) || dt <= 0.0f)
    {
        velocityRadPerSec = 0.0f;
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    velocityRadPerSec = positionDelta / dt;
    if (!std::isfinite(velocityRadPerSec))
    {
        velocityRadPerSec = 0.0f;
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    if (hardStopped)
    {
        driver.brake();
        return;
    }

    const float measurement = positionMode ? positionRad : velocityRadPerSec;
    const float target = positionMode ? targetPositionRad : targetVelocityRadPerSec;
    const float error = target - measurement;
    if (!std::isfinite(error))
    {
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    if (!pidInitialized)
    {
        previousError = error;
        pidInitialized = true;
    }

    const float derivative = (error - previousError) / dt;
    const float candidateIntegral = maxIntegral > 0.0f
        ? std::clamp(integralError + error * dt, -maxIntegral, maxIntegral)
        : 0.0f;

    float output = kp * error + ki * candidateIntegral + kd * derivative;
    if (!std::isfinite(output))
    {
        integralError = 0.0f;
        pidInitialized = false;
        driver.brake();
        return;
    }

    if ((output > maxDutyPercent && error > 0.0f) ||
        (output < -maxDutyPercent && error < 0.0f))
    {
        output = kp * error + ki * integralError + kd * derivative;
    }
    else
    {
        integralError = candidateIntegral;
    }

    previousError = error;
    driver.setDutyCycle(std::clamp(output, -maxDutyPercent, maxDutyPercent));
}

float MotorController::getVelocity() const
{
    return velocityRadPerSec;
}

float MotorController::getPosition() const
{
    return positionRad;
}

void MotorController::reset()
{
    driver.brake();
    driver.resetTicks();
    previousTicks = 0;
    targetVelocityRadPerSec = 0.0f;
    targetPositionRad = 0.0f;
    integralError = 0.0f;
    previousError = 0.0f;
    positionRad = 0.0f;
    velocityRadPerSec = 0.0f;
    positionMode = false;
    pidInitialized = false;
    hardStopped = true;
}

void MotorController::stop()
{
    targetVelocityRadPerSec = 0.0f;
    targetPositionRad = 0.0f;
    integralError = 0.0f;
    previousError = 0.0f;
    positionMode = false;
    pidInitialized = false;
    hardStopped = true;
    driver.brake();
}