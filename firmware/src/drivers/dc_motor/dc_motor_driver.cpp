#include "dc_motor_driver.hpp"
#include <Arduino.h>
#include <driver/ledc.h>

#define LEDC_TIMER        LEDC_TIMER_0
#define LEDC_MODE         LEDC_LOW_SPEED_MODE
#define LEDC_DUTY_RES     LEDC_TIMER_10_BIT // 10-bit resolution
#define LEDC_MAX_DUTY     ((1 << LEDC_DUTY_RES) - 1)
#define LEDC_FREQUENCY    (20000)            // 20 kHz

uint8_t MotorDriver::nextChannelIndex = 0;
bool MotorDriver::timerInitialized = false;

MotorDriver::MotorDriver(uint8_t pwmPin, uint8_t dirPinA, uint8_t dirPinB, uint8_t encPinA, uint8_t encPinB)
    : pwmPin(pwmPin), dirPinA(dirPinA), dirPinB(dirPinB), encPinA(encPinA), encPinB(encPinB) 
{
    ledcChannel = static_cast<ledc_channel_t>(nextChannelIndex++);
}

void MotorDriver::init()
{
    pinMode(dirPinA, OUTPUT);
    pinMode(dirPinB, OUTPUT);

    digitalWrite(dirPinA, LOW);
    digitalWrite(dirPinB, LOW);

    if(!timerInitialized) {
        ledc_timer_config_t ledc_timer = {
            .speed_mode      = LEDC_MODE,
            .duty_resolution = LEDC_DUTY_RES,
            .timer_num       = LEDC_TIMER,
            .freq_hz         = LEDC_FREQUENCY,
            .clk_cfg         = LEDC_AUTO_CLK,
        };
        ledc_timer_config(&ledc_timer);
        timerInitialized = true;
    }

    // Configure the LEDC channel
    ledc_channel_config_t ledc_channel = {
        .gpio_num   = pwmPin,
        .speed_mode = LEDC_MODE,
        .channel    = ledcChannel,
        .timer_sel  = LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&ledc_channel);

    setDutyCycle(0.0f); // Start with motor stopped


    pinMode(encPinA, INPUT_PULLUP);
    pinMode(encPinB, INPUT_PULLUP);

    prevEncState = readEncoderState();
    motorPosition = 0;

    attachInterruptArg(digitalPinToInterrupt(encPinA), encoderISR, this, CHANGE);
    attachInterruptArg(digitalPinToInterrupt(encPinB), encoderISR, this, CHANGE);

    brake(); // Ensure motor is stopped on initialization.
}

void MotorDriver::setDutyCycle(float dutyCycle)
{
    if(dutyCycle > 100.0f) dutyCycle = 100.0f;
    if(dutyCycle < -100.0f) dutyCycle = -100.0f;

    if(dutyCycle > 0) {
        digitalWrite(dirPinA, HIGH);
        digitalWrite(dirPinB, LOW);
    } else if(dutyCycle < 0) {
        digitalWrite(dirPinA, LOW);
        digitalWrite(dirPinB, HIGH);
    } else {
        brake();
        return;
    }
    uint32_t rawDuty = static_cast<uint32_t>(abs(dutyCycle) / 100.0f * LEDC_MAX_DUTY);
    ledc_set_duty(LEDC_MODE, ledcChannel, rawDuty);
    ledc_update_duty(LEDC_MODE, ledcChannel);
}

void MotorDriver::brake()
{
    digitalWrite(dirPinA, HIGH);
    digitalWrite(dirPinB, HIGH);
    ledc_set_duty(LEDC_MODE, ledcChannel, 0);
    ledc_update_duty(LEDC_MODE, ledcChannel);
}

void MotorDriver::coast()
{
    digitalWrite(dirPinA, LOW);
    digitalWrite(dirPinB, LOW);
    ledc_set_duty(LEDC_MODE, ledcChannel, 0);
    ledc_update_duty(LEDC_MODE, ledcChannel);
}

int32_t MotorDriver::getTicks() const
{

    return motorPosition;
}

void MotorDriver::resetTicks()
{
    motorPosition = 0;
}

inline uint8_t IRAM_ATTR MotorDriver::readEncoderState() const {}
void IRAM_ATTR MotorDriver::encoderISR(void* arg) {}
