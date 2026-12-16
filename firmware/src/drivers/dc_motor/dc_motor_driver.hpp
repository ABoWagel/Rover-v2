#pragma once
#include <cstdint>
#include <driver/ledc.h>
#include <esp_attr.h>

class MotorDriver 
{
    private:
        uint8_t pwmPin;
        uint8_t dirPinA;
        uint8_t dirPinB;
        uint8_t encPinA;
        uint8_t encPinB;

        ledc_channel_t ledcChannel;
        static uint8_t nextChannelIndex;
        static bool timerInitialized;

        volatile int32_t motorPosition = 0;
        volatile uint8_t prevEncState = 0;

        static void IRAM_ATTR encoderISR(void* arg);
        inline __attribute__((always_inline)) uint8_t readEncoderState() const;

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
        int32_t getTicks() const;

        // Resets the internal hardware/software encoder tick counter to zero.
        void resetTicks();
};

