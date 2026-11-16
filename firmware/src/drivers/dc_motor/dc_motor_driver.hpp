#pragma once
#include <cstdint>

class MotorDriver 
{
    private:
        uint8_t pwmPin;
        uint8_t dirPinA;
        uint8_t dirPinB;
        uint8_t encPinA;
        uint8_t encPinB;

        volatile long motorPosition;
    public:
        // Initializes GPIO pins for motor direction, configures PWM channel/frequency, and attaches encoder pins/interrupts.
        MotorDriver(uint8_t pwmPin, uint8_t dirPinA, uint8_t dirPinB, uint8_t encPinA, uint8_t encPinB);
        
        // Configures hardware peripherals (call inside setup/initialization phase rather than static constructor).
        void init();

        // Sets motor power and direction using a signed value (e.g., -255 to 255 or -100.0f to 100.0f).
        void setDutyCycle(float dutyCycle);

        // Actively brakes the motor by shorting the H-bridge terminals.
        void brake();

        // Disconnects motor power, allowing the rotor to spin freely (high-impedance state).
        void coast();

        // Returns the cumulative signed quadrature encoder tick count since initialization or last reset.
        int64_t getTicks() const;

        // Resets the internal hardware/software encoder tick counter to zero.
        void resetTicks();
};

