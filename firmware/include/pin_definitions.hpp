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

    // MDD10A uses PWM + DIR; set dirB=255 (unused) for each side.
    constexpr MotorPins LEFT_SIDE  = {.pwm = 25, .dirA = 26, .dirB = 255, .encA = 36, .encB = 39};
    constexpr MotorPins RIGHT_SIDE = {.pwm = 27, .dirA = 32, .dirB = 255, .encA = 17, .encB = 16};
    // Each MDD10A channel drives the front and rear motor on one side together.
    // Set true only after LEFT_SIDE and RIGHT_SIDE are configured.
    constexpr bool CHASSIS_PINS_CONFIGURED = true;
    constexpr bool INVERT_LEFT_SIDE = false;
    constexpr bool INVERT_RIGHT_SIDE = false;

    constexpr uint8_t PIN_GRIPPER_SERVO = 5;
    // IMU (MPU6050) on the ESP32's default I2C pins
    constexpr uint8_t PIN_IMU_SDA = 21;
    constexpr uint8_t PIN_IMU_SCL = 22;

    // Front-mounted HC-SR04 ultrasonic sensor (use a 5V->3.3V divider on ECHO).
    constexpr uint8_t PIN_US_TRIG = 13;
    constexpr uint8_t PIN_US_ECHO = 34;

    // ESP32-CAM UART link (connect ESP32-CAM TX GPIO14 -> PIN_CAM_UART_RX + common GND).
    constexpr uint8_t  PIN_CAM_UART_RX = 35;
    constexpr uint32_t CAM_UART_BAUD   = 115200;
    // Add additional pin definitions for other peripherals (sensors, LEDs, etc.) as needed.

}