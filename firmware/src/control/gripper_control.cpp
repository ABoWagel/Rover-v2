#include "gripper_control.hpp"
#include <algorithm>
#include <cmath>

GripperControl::GripperControl(ServoMotorDriver& servo,
                               int openAngle, float openWidthMm,
                               int closedAngle, float closedWidthMm,
                               uint16_t stepDelayMs)
    : servo(servo),
      openAngle(openAngle), closedAngle(closedAngle),
      openWidthMm(openWidthMm), closedWidthMm(closedWidthMm),
      stepDelayMs(stepDelayMs),
      currentAngle(openAngle), targetAngle(openAngle) {}

void GripperControl::init()
{
    servo.init();
    servo.setAngle(currentAngle); // start at a known position
    idleDisablePending = (currentAngle == openAngle);
    idleTimerArmed     = false;
}

// ---------- Conversion (straight line between the two calibration points) ----------
int GripperControl::angleForWidth(float mm) const
{
    if (openWidthMm == closedWidthMm) return openAngle; // avoid divide by zero

    const float lo = std::min(openWidthMm, closedWidthMm);
    const float hi = std::max(openWidthMm, closedWidthMm);
    mm = std::clamp(mm, lo, hi);

    const float t = (openWidthMm - mm) / (openWidthMm - closedWidthMm);
    return (int)lroundf(openAngle + t * (closedAngle - openAngle));
}

float GripperControl::widthForAngle(int angle) const
{
    if (openAngle == closedAngle) return openWidthMm; // avoid divide by zero

    const float t = (float)(angle - openAngle) / (closedAngle - openAngle);
    return openWidthMm + t * (closedWidthMm - openWidthMm);
}

// ---------- Commands ----------
void GripperControl::open()   { moveToWidth(openWidthMm); }
void GripperControl::close()  { moveToWidth(closedWidthMm); }
void GripperControl::toggle() { isOpen() ? close() : open(); }

void GripperControl::moveToWidth(float mm)
{
    targetAngle = angleForWidth(mm);
    if (targetAngle != currentAngle) { idleDisablePending = false; idleTimerArmed = false; }
}
// Raw angle in the servo's own (signed) angle space; the driver's limits decide what is allowed.
void GripperControl::moveToAngle(int angle)
{
    const int lo = (int)std::ceil(servo.minLimitDeg());
    const int hi = (int)std::floor(servo.maxLimitDeg());
    targetAngle = std::clamp(angle, lo, hi);
    if (targetAngle != currentAngle) { idleDisablePending = false; idleTimerArmed = false; }
}

float GripperControl::width() const       { return widthForAngle(currentAngle); }
float GripperControl::targetWidth() const { return widthForAngle(targetAngle); }

// ---------- Smooth stepping ----------
void GripperControl::update(uint32_t nowMs)
{
    if (currentAngle == targetAngle)
    {
        // When jaws rest open (holding nothing), drop PWM after settling so coil current goes to 0.
        if (idleDisablePending)
        {
            if (!idleTimerArmed)
            {
                idleDisableAtMs = nowMs + 200;
                idleTimerArmed  = true;
            }
            else if (static_cast<int32_t>(nowMs - idleDisableAtMs) >= 0)
            {
                servo.disable();
                idleDisablePending = false;
                idleTimerArmed     = false;
            }
        }
        return;
    }
    idleDisablePending = false;
    idleTimerArmed     = false;
    if (nowMs - lastStepMs < stepDelayMs) return;     // not time yet

    lastStepMs = nowMs;
    currentAngle += (targetAngle > currentAngle) ? 1 : -1; // one small step
    servo.setAngle(currentAngle);
    if (currentAngle == targetAngle && targetAngle == openAngle)
    {
        idleDisablePending = true;
        idleTimerArmed     = true;
        idleDisableAtMs    = nowMs + 200;
    }
}
