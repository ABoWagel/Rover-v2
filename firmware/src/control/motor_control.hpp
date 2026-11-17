#pragma once
#include "drivers/dc_motor/dc_motor_driver.hpp"
#include <cstdint>

class MotorController 
{
    private:
        MotorDriver& driver;
        float ticksPerRev;
        float wheelRadiusMeters;

        // PID controller state variables
        float kp;
        float ki;
        float kd;
        float maxIntegral;

        float targetVelocityRadPerSec;
        float targetPositionRad;

        float integralError;
        float previousError;
    public:
        // Binds the controller to a specific hardware driver and sets physical constants (gear ratio, encoder CPR, wheel radius).
        MotorController(MotorDriver& driver, float ticksPerRev, float wheelRadiusMeters);

        // Sets the PID controller gains and clamps the maximum integral windup limit.
        void setPIDGains(float kp, float ki, float kd, float maxIntegral);

        // Sets the desired closed-loop angular velocity (e.g., rad/s) and switches to velocity control mode.
        void setTargetVelocity(float targetVelRadPerSec);

        // Sets the desired closed-loop angular position (e.g., radians) and switches to position control mode.
        void setTargetPosition(float targetPosRad);

        // Executes one iteration of the control loop at fixed timestep dt (in seconds), updating PWM via the driver.
        void update(float dt);

        // Returns the current measured angular velocity in rad/s based on recent encoder tick deltas.
        float getVelocity() const;

        // Returns the current cumulative angular position in radians.
        float getPosition() const;

        // Resets accumulated PID integral error, previous error states, and target setpoints to zero.
        void reset();
};