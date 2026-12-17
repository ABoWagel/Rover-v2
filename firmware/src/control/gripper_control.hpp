#pragma once
#include <cstdint>
#include "drivers/servo_motor/servo_motor_driver.hpp"

// Gripper logic only: width (mm) <-> angle conversion, smooth non-blocking stepping,
// open/close/toggle. Never touches LEDC/GPIO itself; it only calls ServoMotorDriver.
// Time is passed in (no hardware timer calls) so this can be unit-tested on the host.
class GripperControl
{
    private:
        ServoMotorDriver& servo;
        int      openAngle, closedAngle;
        float    openWidthMm, closedWidthMm;
        uint16_t stepDelayMs;
        int      currentAngle, targetAngle;
        uint32_t lastStepMs = 0;
        bool     idleDisablePending = false;
        bool     idleTimerArmed     = false;
        uint32_t idleDisableAtMs    = 0;

        int   angleForWidth(float mm) const;
        float widthForAngle(int angle) const;

    public:
        // Two calibration points: (openAngle -> openWidthMm) and (closedAngle -> closedWidthMm)
        GripperControl(ServoMotorDriver& servo,
                       int openAngle,   float openWidthMm,
                       int closedAngle, float closedWidthMm,
                       uint16_t stepDelayMs = 15);

        void init();                       // init servo driver, go to open position
        void open();
        void close();
        void toggle();
        void moveToWidth(float mm);        // any width between closed and open
        void moveToAngle(int angle);       // raw signed servo angle (e.g. -90..+90), for calibration
        void update(uint32_t nowMs);       // call every loop with current time in ms

        float width()       const;
        float targetWidth() const;
        int   angle()       const { return currentAngle; }
        bool  isMoving()    const { return currentAngle != targetAngle; }
        bool  isOpen()      const { return targetAngle == openAngle; }
};
