#pragma once
#include <cstdint>

namespace Pins {
    struct MotorPins {
        uint8_t pwm;
        uint8_t dirA;
        uint8_t dirB;
        uint8_t encA;
        uint8_t encB;
    };

    constexpr MotorPins FRONT_LEFT  = {.pwm = 0, .dirA = 0, .dirB = 0, .encA = 0, .encB = 0};
    constexpr MotorPins FRONT_RIGHT = {.pwm = 0, .dirA = 0, .dirB = 0, .encA = 0, .encB = 0};
    constexpr MotorPins REAR_LEFT   = {.pwm = 0, .dirA = 0, .dirB = 0, .encA = 0, .encB = 0};
    constexpr MotorPins REAR_RIGHT  = {.pwm = 0, .dirA = 0, .dirB = 0, .encA = 0, .encB = 0};

    constexpr uint8_t PIN_GRIPPER_SERVO = 5;
    // IMU (MPU6050) on the ESP32's default I2C pins
    constexpr uint8_t PIN_IMU_SDA = 21;
    constexpr uint8_t PIN_IMU_SCL = 22;
    // Add additional pin definitions for other peripherals (sensors, LEDs, etc.) as needed.

}