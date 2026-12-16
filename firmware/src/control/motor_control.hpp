#pragma once
#include "../drivers/dc_motor/dc_motor_driver.hpp"
#include <cstdint>

class MotorController 
{
    private:
        MotorDriver& driver;
        float ticksPerWheelRev;
        float wheelRadiusMeters;

        // PID controller state variables
        float kp;
        float ki;
        float kd;
        float maxIntegral;
        float maxDutyPercent;

        float targetVelocityRadPerSec;
        float targetPositionRad;

        float integralError;
        float previousError;
        float positionRad;
        float velocityRadPerSec;
        int32_t previousTicks;
        bool positionMode;
        bool pidInitialized;
        bool hardStopped;
    public:
        // ticksPerWheelRev is the signed count delta reported by getTicks() for one wheel revolution.
        MotorController(MotorDriver& driver, float ticksPerWheelRev, float wheelRadiusMeters);

        // Sets the PID controller gains and clamps the maximum integral windup limit.
        void setPIDGains(float kp, float ki, float kd, float maxIntegral);

        // Caps absolute PWM output duty in percent [0, 100] to limit motor current draw.
        void setMaxDutyCycle(float maxDutyPercent);
        float getMaxDutyCycle() const { return maxDutyPercent; }

        // Sets the desired closed-loop angular velocity (e.g., rad/s) and switches to velocity control mode.
        void setTargetVelocity(float targetVelRadPerSec);

        // Sets the desired closed-loop angular position (e.g., radians) and switches to position control mode.
        void setTargetPosition(float targetPosRad);

        // Immediately brakes and holds zero output until another target is supplied.
        void stop();

        // Executes one iteration of the control loop at fixed timestep dt (in seconds), updating PWM via the driver.
        void update(float dt);

        // Returns the current measured angular velocity in rad/s based on recent encoder tick deltas.
        float getVelocity() const;

        // Returns the current cumulative angular position in radians.
        float getPosition() const;

        // Resets accumulated PID integral error, previous error states, and target setpoints to zero.
        void reset();
};