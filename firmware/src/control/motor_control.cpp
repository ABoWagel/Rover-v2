#pragma once
#include "drivers/dc_motor/dc_motor_driver.hpp"
#include "control/motor_control.hpp"

MotorController::MotorController(MotorDriver &driver, float ticksPerRev, float wheelRadiusMeters)
    : driver(driver), ticksPerRev(ticksPerRev), wheelRadiusMeters(wheelRadiusMeters),
      kp(0.0f), ki(0.0f), kd(0.0f), maxIntegral(0.0f),
      targetVelocityRadPerSec(0.0f), targetPositionRad(0.0f),
      integralError(0.0f), previousError(0.0f)
{
}

void MotorController::setPIDGains(float kp, float ki, float kd, float maxIntegral)
{
    this->kp = kp;
    this->ki = ki;
    this->kd = kd;
    this->maxIntegral = maxIntegral;
}

void MotorController::setTargetVelocity(float targetVelRadPerSec)
{
}

void MotorController::setTargetPosition(float targetPosRad)
{
}

void MotorController::update(float dt)
{
}

float MotorController::getVelocity() const
{
    return 0;
}

float MotorController::getPosition() const
{
    return 0;
}

void MotorController::reset()
{
}