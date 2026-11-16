#include "dc_motor_driver.hpp"
#include <Arduino.h>

#define LEDC_TIMER        LEDC_TIMER_0
#define LEDC_MODE         LEDC_LOW_SPEED_MODE
#define LEDC_OUTPUT_IO    (25)               // Output GPIO pin
#define LEDC_CHANNEL      LEDC_CHANNEL_0
#define LEDC_DUTY_RES     LEDC_TIMER_13_BIT // 13-bit resolution
#define LEDC_FS           (1 << LEDC_DUTY_RES) // Full scale 2^13
#define LEDC_DUTY         ((LEDC_FS * 75) / 100) // 75% duty cycle
#define LEDC_FREQUENCY    (4000)            // 4 kHz

MotorDriver::MotorDriver(uint8_t pwmPin, uint8_t dirPinA, uint8_t dirPinB, uint8_t encPinA, uint8_t encPinB)
    : pwmPin(pwmPin), dirPinA(dirPinA), dirPinB(dirPinB), encPinA(encPinA), encPinB(encPinB) 
{}

void MotorDriver::init()
{
    pinMode(pwmPin, OUTPUT);
    pinMode(dirPinA, OUTPUT);
    pinMode(dirPinB, OUTPUT);

    // Configure the LEDC timer
    ledc_timer_config_t ledc_timer = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = LEDC_DUTY_RES,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = LEDC_FREQUENCY,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&ledc_timer);

    // Configure the LEDC channel
    ledc_channel_config_t ledc_channel = {
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CHANNEL,
        .timer_sel  = LEDC_TIMER,
        .gpio_num   = LEDC_OUTPUT_IO,
        .duty       = LEDC_DUTY,
        .hpoint     = 0,
    };
    ledc_channel_config(&ledc_channel);


    pinMode(encPinA, INPUT_PULLUP);
    pinMode(encPinB, INPUT_PULLUP);


    brake(); // Ensure motor is stopped on initialization.
}

void MotorDriver::setDutyCycle(float dutyCycle)
{
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, (int) (dutyCycle*LEDC_FS));
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
}

void MotorDriver::brake()
{}

void MotorDriver::coast()
{}

int64_t MotorDriver::getTicks() const
{}

void MotorDriver::resetTicks()
{}

