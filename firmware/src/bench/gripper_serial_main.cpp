// GRIPPER BENCH TOOL (serial console). Build/upload with:  pio run -e gripper_serial -t upload
// Open the monitor (115200) and type commands. Type "help" for the list.
//
// Purpose: prove the servo + GripperControl work on real hardware, and measure the numbers that
// go into include/rover_params.hpp (open/closed angle, jaw widths, pulse range).
#include <Arduino.h>
#include <cmath>
#include <algorithm>
#include "pin_definitions.hpp"
#include "rover_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/gripper_control.hpp"
#include "bench_common.hpp"

namespace
{
    ServoConfig makeServoConfig()
    {
        ServoConfig c;
        c.pin        = Pins::PIN_GRIPPER_SERVO;
        c.minPulseUs = RoverParams::GRIPPER_MIN_PULSE_US;
        c.maxPulseUs = RoverParams::GRIPPER_MAX_PULSE_US;
        c.minAngleDeg = RoverParams::GRIPPER_SERVO_MIN_DEG;   // signed span: 0 = centre pulse
        c.maxAngleDeg = RoverParams::GRIPPER_SERVO_MAX_DEG;
        return c;
    }

    ServoMotorDriver servo(makeServoConfig());
    GripperControl   gripper(servo,
                             RoverParams::GRIPPER_OPEN_ANGLE,   RoverParams::GRIPPER_OPEN_WIDTH_MM,
                             RoverParams::GRIPPER_CLOSED_ANGLE, RoverParams::GRIPPER_CLOSED_WIDTH_MM,
                             RoverParams::GRIPPER_STEP_DELAY_MS);

    String lineBuf;
    bool   wasMoving = false;

    void printStatus()
    {
        Serial.printf("angle=%d deg | width=%.1f mm | target=%.1f mm | pulse=%u us | %s\n",
                      gripper.angle(), gripper.width(), gripper.targetWidth(),
                      (unsigned)servo.getPulseUs(), gripper.isMoving() ? "moving" : "idle");
    }

    void printHelp()
    {
        Serial.println(F("\n--- gripper bench commands ---"));
        Serial.println(F("o / c / t     open / close / toggle (smooth)"));
        Serial.println(F("w <mm>        go to a jaw width, e.g.  w 30"));
        Serial.println(F("a <deg>       go to a raw SIGNED servo angle, e.g.  a -6  or  a 54 (smooth) - 0 = centre, + opens, - closes"));
        Serial.println(F("p <us>        send a raw pulse in us (no smoothing), e.g. p 1500. Limited to the current pulse range"));
        Serial.println(F("r <min> <max> change the pulse range at runtime (400-2700 us), e.g. r 500 2500, then probe the ends with p"));
        Serial.println(F("off / on      stop pulses (servo goes limp) / resume"));
        Serial.println(F("s             print status"));
        Serial.println(F("test          run the automatic self-test (gripper must be free to move)"));
        Serial.println(F("soak <n>      n open/close cycles (endurance test); send any character to stop"));
        Serial.println(F("help          this list\n"));
    }

    // Runs update() until the gripper stops moving. Returns false on timeout.
    bool settle(uint32_t timeoutMs)
    {
        const uint32_t t0 = millis();
        while (gripper.isMoving())
        {
            gripper.update(millis());
            if (millis() - t0 > timeoutMs) return false;
            delay(1);
        }
        return true;
    }

    int  testsPassed = 0, testsFailed = 0;
    void report(bool ok, const char* name, const String& detail)
    {
        Serial.printf("  [%s] %s  %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
        ok ? ++testsPassed : ++testsFailed;
    }

    void runSelfTest()
    {
        using namespace RoverParams;
        testsPassed = testsFailed = 0;
        const float span      = (float)std::abs(GRIPPER_CLOSED_ANGLE - GRIPPER_OPEN_ANGLE);
        const float mmPerStep = std::fabs(GRIPPER_OPEN_WIDTH_MM - GRIPPER_CLOSED_WIDTH_MM) / span;
        const float tol       = mmPerStep * 0.6f;      // rounding to a whole degree = at most half a step off
        Serial.println(F("\n== SELF-TEST: keep hands and objects out of the jaws =="));

        // 1. travel time open -> closed should match span * stepDelay
        gripper.open();   settle(3000);
        const uint32_t t0 = millis();
        gripper.close();
        const bool done = settle(span * GRIPPER_STEP_DELAY_MS + 1500);
        const uint32_t took = millis() - t0, expect = (uint32_t)(span * GRIPPER_STEP_DELAY_MS);
        report(done && took >= expect * 0.9f && took <= expect * 1.3f, "travel time",
               String("took ") + took + " ms, expected about " + expect + " ms");

        // 2. a list of target widths, each must be reached within one angle step
        const float targets[] = { GRIPPER_OPEN_WIDTH_MM, (GRIPPER_OPEN_WIDTH_MM + GRIPPER_CLOSED_WIDTH_MM) / 2.0f,
                                  GRIPPER_OPEN_WIDTH_MM * 0.25f, GRIPPER_CLOSED_WIDTH_MM, GRIPPER_OPEN_WIDTH_MM * 0.75f };
        for (float mm : targets)
        {
            gripper.moveToWidth(mm);
            const bool ok = settle(span * GRIPPER_STEP_DELAY_MS + 1500);
            report(ok && std::fabs(gripper.width() - mm) <= tol, "reach width",
                   String("asked ") + String(mm, 1) + " mm, got " + String(gripper.width(), 1) + " mm");
        }

        // 3. out of range requests must be clamped, never exceed the calibrated limits
        gripper.moveToWidth(GRIPPER_OPEN_WIDTH_MM + 500.0f);  settle(3000);
        report(std::fabs(gripper.width() - GRIPPER_OPEN_WIDTH_MM) <= tol, "clamp too wide",
               String("got ") + String(gripper.width(), 1) + " mm");
        gripper.moveToWidth(GRIPPER_CLOSED_WIDTH_MM - 500.0f); settle(3000);
        report(std::fabs(gripper.width() - GRIPPER_CLOSED_WIDTH_MM) <= tol, "clamp too narrow",
               String("got ") + String(gripper.width(), 1) + " mm");

        gripper.open(); settle(3000);
        Serial.printf("== RESULT: %d passed, %d failed ==\n\n", testsPassed, testsFailed);
        Serial.println(F("(PASS only proves the commands were executed. Whether the jaws really measure X mm needs a ruler/caliper.)\n"));
    }

    void runSoak(int cycles)
    {
        using namespace RoverParams;
        cycles = std::clamp(cycles, 1, 5000);
        const uint32_t travelMs = (uint32_t)(std::abs(GRIPPER_CLOSED_ANGLE - GRIPPER_OPEN_ANGLE) * GRIPPER_STEP_DELAY_MS + 1500);
        Serial.printf("== SOAK: %d open/close cycles. Send any character to stop ==\n", cycles);
        for (int i = 1; i <= cycles; ++i)
        {
            gripper.close(); const bool a = settle(travelMs); delay(300);
            gripper.open();  const bool b = settle(travelMs); delay(300);
            if (!a || !b) { Serial.println(F("FAIL: a move timed out")); break; }
            if (i % 10 == 0 || i == cycles) Serial.printf("cycle %d/%d ok\n", i, cycles);
            if (Serial.available()) { while (Serial.available()) Serial.read(); Serial.println(F("stopped by user")); break; }
        }
        gripper.open(); settle(3000);
        printStatus();
    }

    void handleCommand(String line)
    {
        line.trim();
        if (line.length() == 0) return;

        if      (line == "o")    gripper.open();
        else if (line == "c")    gripper.close();
        else if (line == "t")    gripper.toggle();
        else if (line == "s")    printStatus();
        else if (line == "off")  { servo.disable(); Serial.println(F("pulses stopped (servo limp)")); }
        else if (line == "on")   { servo.enable();  Serial.println(F("pulses resumed")); }
        else if (line == "test") runSelfTest();
        else if (line.startsWith("soak")) runSoak(line.length() > 5 ? (int)line.substring(5).toInt() : 50);
        else if (line == "help") printHelp();
        else if (line.startsWith("w "))
        {
            const float mm = line.substring(2).toFloat();
            gripper.moveToWidth(mm);
            Serial.printf("-> width %.1f mm (target after clamping: %.1f mm)\n", mm, gripper.targetWidth());
        }
        else if (line.startsWith("a "))
        {
            const int asked = (int)line.substring(2).toInt();
            const int deg   = std::clamp(asked, Bench::SAFE_MIN_ANGLE, Bench::SAFE_MAX_ANGLE);
            gripper.moveToAngle(deg);
            Serial.printf("-> angle %d deg%s\n", deg, deg != asked ? "  (limited to the safe window)" : "");
        }
        else if (line.startsWith("p "))
        {
            const int us = line.substring(2).toInt();
            const int loUs = RoverParams::GRIPPER_CALIBRATED ? (int)servo.angleToPulseUs((float)Bench::SAFE_MIN_ANGLE) : 400;
            const int hiUs = RoverParams::GRIPPER_CALIBRATED ? (int)servo.angleToPulseUs((float)Bench::SAFE_MAX_ANGLE) : 2700;
            servo.setPulseUs((uint16_t)std::clamp(us, loUs, hiUs));
            Serial.printf("-> raw pulse %d us, actually sent %u us (gripper bookkeeping is now out of sync: press EN/reset before using o/c/w/a)\n",
                          us, (unsigned)servo.getPulseUs());
        }
        else if (line.startsWith("r "))
        {
            if (RoverParams::GRIPPER_CALIBRATED) { Serial.println(F("locked: the gripper is calibrated; change GRIPPER_MIN/MAX_PULSE_US in rover_params.hpp and recalibrate")); return; }
            const String rest = line.substring(2);
            const int sp = rest.indexOf(' ');
            if (sp < 0) { Serial.println(F("usage: r <min> <max>")); return; }
            const int lo = std::clamp((int)rest.substring(0, sp).toInt(), 400, 2700);
            const int hi = std::clamp((int)rest.substring(sp + 1).toInt(), 400, 2700);
            if (hi <= lo) { Serial.println(F("max must be larger than min")); return; }
            servo.setPulseRange((uint16_t)lo, (uint16_t)hi);
            Serial.printf("-> pulse range %d..%d us (-90 deg = %d us, +90 deg = %d us)\n", lo, hi, lo, hi);
        }
        else Serial.println(F("unknown command, type: help"));
    }
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\nGripper bench tool"));

    gripper.init();   // NOTE: the servo jumps to the OPEN angle now (hobby servos have no feedback)
    if (!servo.isInitialized())
    {
        Serial.println(F("ERROR: servo driver failed to initialise (no free LEDC channel / bad pin)"));
        return;
    }
    if (RoverParams::GRIPPER_CALIBRATED)   // backstop inside the driver: nothing can push the servo outside the window
        servo.setAngleLimits((float)Bench::SAFE_MIN_ANGLE, (float)Bench::SAFE_MAX_ANGLE);
    Bench::printBanner();
    printHelp();
}

void loop()
{
    while (Serial.available())
    {
        const char ch = (char)Serial.read();
        if (ch == '\n') { handleCommand(lineBuf); lineBuf = ""; }
        else if (ch != '\r' && lineBuf.length() < 40) lineBuf += ch;
    }

    gripper.update(millis());

    const bool moving = gripper.isMoving();
    if (wasMoving && !moving) printStatus();     // print once when a move finishes
    wasMoving = moving;
}
