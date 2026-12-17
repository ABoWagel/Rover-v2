#include "chassis_control.hpp"
#include <cmath>
#include <algorithm>

Chassis::Chassis(MotorController& left, MotorController& right,
                 float wheelRadiusMeters, float trackWidthMeters,
                 float maxWheelRadPerSec, float commandTimeoutSec)
    : left(left), right(right),
      wheelRadiusMeters(wheelRadiusMeters),
      trackWidthMeters(trackWidthMeters),
      maxWheelRadPerSec(maxWheelRadPerSec),
      commandTimeoutSec(commandTimeoutSec),
      invertLeft(false), invertRight(false),
      timeSinceCommand(0.0f),
      x(0.0f), y(0.0f), heading(0.0f),
      prevLeftPosRad(0.0f), prevRightPosRad(0.0f)
{
}

void Chassis::setInversion(bool invL, bool invR)
{
    invertLeft = invL;
    invertRight = invR;
}

void Chassis::setMaxDutyCycle(float maxDutyPercent)
{
    left.setMaxDutyCycle(maxDutyPercent);
    right.setMaxDutyCycle(maxDutyPercent);
}

void Chassis::setVelocity(float linearMps, float angularRadPerSec)
{
    if (linearMps == 0.0f && angularRadPerSec == 0.0f)
    {
        stop();
        timeSinceCommand = 0.0f;
        return;
    }

    // Differential drive inverse kinematics (wheel linear speeds, m/s)
    const float halfTrack = trackWidthMeters * 0.5f;
    float vLeft  = linearMps - angularRadPerSec * halfTrack;
    float vRight = linearMps + angularRadPerSec * halfTrack;

    // Convert to wheel angular speeds (rad/s)
    float wLeft  = vLeft  / wheelRadiusMeters;
    float wRight = vRight / wheelRadiusMeters;

    // Desaturate: scale both wheels by the same factor so the turn ratio is preserved
    float peak = std::max(std::fabs(wLeft), std::fabs(wRight));
    if (peak > maxWheelRadPerSec)
    {
        float scale = maxWheelRadPerSec / peak;
        wLeft  *= scale;
        wRight *= scale;
    }

    left.setTargetVelocity(invertLeft ? -wLeft : wLeft);
    right.setTargetVelocity(invertRight ? -wRight : wRight);

    timeSinceCommand = 0.0f;
}

void Chassis::stopWheels()
{
    stop();
}

void Chassis::stop()
{
    left.stop();
    right.stop();
}

void Chassis::update(float dt)
{
    // Command timeout: stop if no new command arrives in time
    timeSinceCommand += dt;
    if (timeSinceCommand > commandTimeoutSec)
    {
        stopWheels();
        timeSinceCommand = commandTimeoutSec;  // prevent unbounded growth
    }

    left.update(dt);
    right.update(dt);

    // Odometry from wheel position deltas (undo inversion so +ve means forward)
    float leftPos  = invertLeft  ? -left.getPosition()  : left.getPosition();
    float rightPos = invertRight ? -right.getPosition() : right.getPosition();

    float dLeft  = (leftPos  - prevLeftPosRad)  * wheelRadiusMeters;
    float dRight = (rightPos - prevRightPosRad) * wheelRadiusMeters;
    prevLeftPosRad  = leftPos;
    prevRightPosRad = rightPos;

    float dCenter  = (dLeft + dRight) * 0.5f;
    float dHeading = (dRight - dLeft) / trackWidthMeters;

    // Midpoint integration
    float midHeading = heading + dHeading * 0.5f;
    x += dCenter * std::cos(midHeading);
    y += dCenter * std::sin(midHeading);
    heading += dHeading;

    // Keep heading in [-pi, pi]
    heading = std::atan2(std::sin(heading), std::cos(heading));
}

void Chassis::resetOdometry()
{
    x = y = heading = 0.0f;
    prevLeftPosRad  = invertLeft  ? -left.getPosition()  : left.getPosition();
    prevRightPosRad = invertRight ? -right.getPosition() : right.getPosition();
}