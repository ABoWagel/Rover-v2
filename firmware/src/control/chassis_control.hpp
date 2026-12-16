#pragma once
#include "motor_control.hpp"

class Chassis
{
    private:
        MotorController& left;
        MotorController& right;

        float wheelRadiusMeters;
        float trackWidthMeters;      // distance between left and right wheel contact patches
        float maxWheelRadPerSec;     // achievable wheel speed limit
        float commandTimeoutSec;

        bool invertLeft;
        bool invertRight;

        float timeSinceCommand;

        // Odometry state
        float x, y, heading;
        float prevLeftPosRad, prevRightPosRad;

        void stopWheels();

    public:
        Chassis(MotorController& left, MotorController& right,
                float wheelRadiusMeters, float trackWidthMeters,
                float maxWheelRadPerSec, float commandTimeoutSec = 0.5f);

        // Set if a side's motor is mounted mirrored so "forward" spins it the opposite way.
        void setInversion(bool invertLeft, bool invertRight);

        // Caps absolute DC motor PWM duty in percent [0, 100] to limit current draw.
        void setMaxDutyCycle(float maxDutyPercent);
        float getMaxDutyCycle() const { return left.getMaxDutyCycle(); }

        // Body command: linear velocity (m/s, +forward) and angular velocity (rad/s, +counter-clockwise).
        void setVelocity(float linearMps, float angularRadPerSec);

        // Call at fixed dt: handles timeout, runs both wheel loops, updates odometry.
        void update(float dt);

        void stop();

        float getX() const { return x; }
        float getY() const { return y; }
        float getHeading() const { return heading; }
        void resetOdometry();
};