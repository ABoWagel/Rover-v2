

#include <Arduino.h>
#include "../drivers/dc_motor/dc_motor_driver.hpp"

// ---- WIRING (MDD10A, channel 1) ----
// PWM_PIN   -> PWM1
// DIR_A_PIN -> DIR1
// DIR_B_PIN -> NOT CONNECTED (the MDD10A has one direction input; the driver ignores it)
// ENC_A/B   -> encoder channels A and B (3.3V and GND from the ESP32)
constexpr uint8_t PWM_PIN   = 25;
constexpr uint8_t DIR_A_PIN = 26;
constexpr uint8_t DIR_B_PIN = 255;   // unused: the MDD10A channel has only DIR1
constexpr uint8_t ENC_A_PIN = 36;   // input-only, no internal pull-up
constexpr uint8_t ENC_B_PIN = 39;   // input-only, no internal pull-up
// ------------------------------------

MotorDriver motor(PWM_PIN, DIR_A_PIN, DIR_B_PIN, ENC_A_PIN, ENC_B_PIN);

// Send any character over serial to stop the test.
static void haltIfRequested()
{
    if (Serial.available())
    {
        motor.brake();
        Serial.println("\nSTOPPED by serial input. Reset the board to restart.");
        while (true) { delay(1000); }
    }
}

// Hold a duty cycle for holdMs, printing ticks and tick rate every 100 ms.
static void runStep(const char *label, float duty, uint32_t holdMs)
{
    Serial.printf("\n--- %s (duty %.0f%%) ---\n", label, duty);
    motor.setDutyCycle(duty);

    int32_t lastTicks = motor.getTicks();
    uint32_t start = millis();
    uint32_t lastPrint = start;

    while (millis() - start < holdMs)
    {
        haltIfRequested();
        if (millis() - lastPrint >= 100)
        {
            int32_t now = motor.getTicks();
            float ticksPerSec = (now - lastTicks) / ((millis() - lastPrint) / 1000.0f);
            Serial.printf("ticks: %ld  rate: %.0f ticks/s\n", (long)now, ticksPerSec);
            lastTicks = now;
            lastPrint = millis();
        }
    }
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("Single motor test (MDD10A)");

    motor.init();

    // Test 0: encoder only. DISCONNECT THE MOTOR BATTERY so the shaft turns freely.
    // Turn the shaft by hand: ticks should change. Note which direction counts positive.
    Serial.println("\nTest 0: battery OFF, rotate the shaft by hand for 8 s...");
    motor.coast();
    uint32_t start = millis();
    while (millis() - start < 800)
    {
        Serial.printf("ticks: %ld\n", (long)motor.getTicks());
        delay(200);
    }
    motor.resetTicks();

    Serial.println("\nConnect the motor battery now. Test starts in 10 s.");
    Serial.println("Wheel OFF the ground. Send any character to stop.");
    for (int i = 0; i < 100; i++) { haltIfRequested(); delay(100); }
}

void loop()
{
    motor.resetTicks();

    runStep("Forward 100%", 100.0f, 100000);

    Serial.println("\n--- Brake ---");
    motor.brake();
    delay(1500);

    motor.resetTicks();
    runStep("Reverse 30%", -30.0f, 2000);
    runStep("Reverse 60%", -60.0f, 2000);

    Serial.println("\n--- Stop ---");
    motor.brake();
    delay(2000);

    Serial.println("\nCycle done. Repeating in 3 s...");
    for (int i = 0; i < 30; i++) { haltIfRequested(); delay(100); }
}