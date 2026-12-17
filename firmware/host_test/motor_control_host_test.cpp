//   g++ -std=c++17 -Wall -Wextra -Isrc -Iinclude -Ihost_test/stubs host_test/motor_control_host_test.cpp src/control/motor_control.cpp src/drivers/dc_motor/dc_motor_driver.cpp -o host_test/motor_control_run
//   host_test/motor_control_run
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <driver/gpio.h>
#include "Arduino.h"
#define private public
#include "drivers/dc_motor/dc_motor_driver.hpp"
#undef private
#include "control/motor_control.hpp"

static int passed = 0;
static int failed = 0;

#define CHECK(condition, message) do { \
    if (condition) { ++passed; } \
    else { ++failed; std::printf("FAIL: %s\n", message); } \
} while (0)

static const uint8_t PWM_PIN = 1;
static const uint8_t DIR_A_PIN = 2;
static const uint8_t DIR_B_PIN = 3;
static const uint8_t ENC_A_PIN = 4;
static const uint8_t ENC_B_PIN = 5;

static void setEncoderState(MotorDriver& driver, uint8_t state)
{
    g_gpioLevels[ENC_A_PIN] = (state >> 1) & 1;
    g_gpioLevels[ENC_B_PIN] = state & 1;
    MotorDriver::encoderISR(&driver);
}

static void addForwardTicks(MotorDriver& driver, int ticks)
{
    static const uint8_t states[] = {1, 3, 2, 0};
    static int nextState = 0;
    for (int i = 0; i < ticks; ++i)
    {
        setEncoderState(driver, states[nextState]);
        nextState = (nextState + 1) % 4;
    }
}

int main()
{
    MotorDriver driver(PWM_PIN, DIR_A_PIN, DIR_B_PIN, ENC_A_PIN, ENC_B_PIN);
    driver.init();
    MotorController motor(driver, 400.0f, 0.030f);

    addForwardTicks(driver, 10);
    motor.update(0.1f);
    CHECK(std::fabs(motor.getPosition() - 10.0f * 6.28318530718f / 400.0f) < 1e-5f,
          "encoder delta converts to wheel angle");
    CHECK(std::fabs(motor.getVelocity() - 10.0f * 6.28318530718f / 400.0f / 0.1f) < 1e-4f,
          "encoder delta and dt convert to angular velocity");

    motor.setPIDGains(20.0f, 0.0f, 0.0f, 0.0f);
    motor.setTargetVelocity(2.0f);
    motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] > 0 && g_gpioOutputs[DIR_A_PIN] == HIGH,
          "positive velocity error drives the positive direction");

    motor.setPIDGains(1000.0f, 0.0f, 0.0f, 0.0f);
    motor.setTargetVelocity(10.0f);
    motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 1023,
          "PID output is clamped to maximum PWM duty");

    motor.setMaxDutyCycle(25.0f);
    motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 255,
          "setMaxDutyCycle caps PWM duty to limit current draw");
    motor.setMaxDutyCycle(100.0f);

    motor.setPIDGains(10.0f, 0.0f, 0.0f, 0.0f);
    motor.setTargetPosition(1.0f);
    motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] > 0,
          "position mode drives toward a higher target angle");

    motor.stop();
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 0,
          "stop immediately brakes the motor");
    motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 0,
          "stop remains latched until a new target");

    // Integral windup must be cleared immediately when releasing velocity target to 0
    motor.setPIDGains(5.0f, 2.0f, 0.0f, 25.0f);
    motor.setTargetVelocity(10.0f);
    for (int i = 0; i < 10; ++i) motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] > 0,
          "motor drives while target velocity is non-zero");
    motor.setTargetVelocity(0.0f);
    for (int i = 0; i < 5; ++i) motor.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 0,
          "zero velocity command clears integral error and brakes immediately");

    motor.update(0.0f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 0,
          "invalid timestep brakes the motor");

    MotorController unconfigured(driver, 0.0f, 0.030f);
    unconfigured.setTargetVelocity(1.0f);
    unconfigured.update(0.1f);
    CHECK(g_ledcDuty[LEDC_CHANNEL_0] == 0,
          "missing encoder calibration keeps the motor braked");

    std::printf("%d passed, %d failed\n", passed, failed);
    return failed == 0 ? 0 : 1;
}
