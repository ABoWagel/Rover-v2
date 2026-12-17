// Level 0: runs on your PC, no ESP32 needed. Tests the REAL ServoMotorDriver + GripperControl
// code with a fake LEDC and a simulated clock.
//
//   cd firmware
//   g++ -std=c++17 -Wall -Isrc -Iinclude -Ihost_test/stubs host_test/gripper_host_test.cpp src/drivers/servo_motor/servo_motor_driver.cpp src/control/gripper_control.cpp -o host_test/run
//   ./host_test/run
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include "rover_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/gripper_control.hpp"

static int passed = 0, failed = 0;
#define CHECK(cond, ...) do { if (cond) { ++passed; } else { ++failed; \
    std::printf("  FAIL (line %d): ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

// Pulse (us) the fake LEDC channel is emitting. Channel 7 = first auto-assigned servo channel.
static float pulseNow() { return g_ledcDuty[7] * 20000.0f / 16383.0f; }

int main()
{
    using namespace RoverParams;
    ServoConfig c;
    c.pin = 18;
    c.minPulseUs = GRIPPER_MIN_PULSE_US;
    c.maxPulseUs = GRIPPER_MAX_PULSE_US;
    c.minAngleDeg = GRIPPER_SERVO_MIN_DEG;     // signed span, 0 = centre
    c.maxAngleDeg = GRIPPER_SERVO_MAX_DEG;
    ServoMotorDriver servo(c);
    GripperControl g(servo, GRIPPER_OPEN_ANGLE, GRIPPER_OPEN_WIDTH_MM,
                     GRIPPER_CLOSED_ANGLE, GRIPPER_CLOSED_WIDTH_MM, GRIPPER_STEP_DELAY_MS);

    std::printf("[servo driver] angle <-> pulse\n");
    const int centreUs = (GRIPPER_MIN_PULSE_US + GRIPPER_MAX_PULSE_US) / 2;
    CHECK(servo.angleToPulseUs(GRIPPER_SERVO_MIN_DEG) == GRIPPER_MIN_PULSE_US, "-90 deg -> min pulse");
    CHECK(servo.angleToPulseUs(GRIPPER_SERVO_MAX_DEG) == GRIPPER_MAX_PULSE_US, "+90 deg -> max pulse");
    CHECK(std::abs((int)servo.angleToPulseUs(0) - centreUs) <= 1, "0 deg -> centre pulse (%u us)", (unsigned)servo.angleToPulseUs(0));
    CHECK(servo.angleToPulseUs(-500) == GRIPPER_MIN_PULSE_US, "below range is clamped");
    CHECK(servo.angleToPulseUs(500)  == GRIPPER_MAX_PULSE_US, "above range is clamped");
    CHECK(servo.angleToPulseUs(-30) < servo.angleToPulseUs(0) && servo.angleToPulseUs(0) < servo.angleToPulseUs(30),
          "negative angles give shorter pulses, positive longer (both directions from centre)");
    CHECK(near(servo.pulseUsToAngle(servo.angleToPulseUs(-45)), -45, 0.2f), "-45 deg round trip");
    CHECK(near(servo.pulseUsToAngle(servo.angleToPulseUs(54)),   54, 0.2f), "+54 deg round trip");

    std::printf("[gripper] init\n");
    CHECK(!servo.hasPosition(), "no pulse is sent before init()");
    g.init();
    CHECK(servo.isInitialized(), "servo initialised");
    CHECK(servo.getPulseUs() == servo.angleToPulseUs(GRIPPER_OPEN_ANGLE), "starts at the OPEN pulse");
    CHECK(near(g.width(), GRIPPER_OPEN_WIDTH_MM, 0.01f), "width() = open width at start");
    CHECK(g.isOpen() && !g.isMoving(), "open and idle at start");

    std::printf("[gripper] width <-> angle\n");
    const float midMm = (GRIPPER_OPEN_WIDTH_MM + GRIPPER_CLOSED_WIDTH_MM) / 2.0f;
    g.moveToWidth(midMm);
    CHECK(near(g.targetWidth(), midMm, 0.7f), "mid width target maps back to ~%.1f mm (got %.2f)", midMm, g.targetWidth());
    g.moveToWidth(1000);
    CHECK(near(g.targetWidth(), GRIPPER_OPEN_WIDTH_MM, 0.01f), "too wide is clamped to open");
    g.moveToWidth(-20);
    CHECK(near(g.targetWidth(), GRIPPER_CLOSED_WIDTH_MM, 0.01f), "negative is clamped to closed");
    g.moveToWidth(GRIPPER_OPEN_WIDTH_MM);

    std::printf("[gripper] smooth stepping with a simulated clock\n");
    uint32_t t = 1000;
    g.update(t);
    CHECK(!g.isMoving(), "no motion without a target change");
    g.close();
    CHECK(g.isMoving(), "close() starts motion");

    int stepsSeen = 0, lastAngle = g.angle();
    bool oneDegreeSteps = true;
    const uint32_t startT = t;
    for (int ms = 0; ms < 5000 && g.isMoving(); ++ms) {
        ++t;
        g.update(t);
        if (g.angle() != lastAngle) {
            ++stepsSeen;
            if (std::abs(g.angle() - lastAngle) != 1) oneDegreeSteps = false;
            lastAngle = g.angle();
        }
    }
    const int span = std::abs(GRIPPER_CLOSED_ANGLE - GRIPPER_OPEN_ANGLE);
    const uint32_t took = t - startT;
    CHECK(!g.isMoving(), "reaches the target");
    CHECK(stepsSeen == span, "%d steps expected, saw %d", span, stepsSeen);
    CHECK(oneDegreeSteps, "moves exactly 1 degree per step");
    CHECK(near((float)took, (float)(span * GRIPPER_STEP_DELAY_MS), span * GRIPPER_STEP_DELAY_MS * 0.1f + 20),
          "travel time %u ms", (unsigned)took);
    CHECK(near(g.width(), GRIPPER_CLOSED_WIDTH_MM, 0.01f), "ends at closed width");
    CHECK(near(pulseNow(), (float)servo.angleToPulseUs(GRIPPER_CLOSED_ANGLE), 3.0f),
          "fake LEDC shows the CLOSED pulse (%.0f us)", pulseNow());
    CHECK(!g.isOpen(), "isOpen() is false when closed");

    std::printf("[gripper] stepping is rate limited\n");
    g.open();
    const int a0 = g.angle();
    g.update(t + 1);
    CHECK(g.angle() == a0, "no step if less than stepDelay has passed");
    g.update(t + GRIPPER_STEP_DELAY_MS + 1);
    CHECK(std::abs(g.angle() - a0) == 1, "one step once stepDelay has passed");
    g.toggle();
    CHECK(!g.isOpen(), "toggle() while opening reverses toward closed");

    std::printf("[servo driver] angle limits are a hard backstop\n");
    servo.setAngleLimits(-10, 60);
    servo.setAngle(170);
    CHECK(near(servo.getAngle(), 60, 0.01f), "setAngle(170) is limited to 60 (got %.1f)", servo.getAngle());
    servo.setAngle(-30);
    CHECK(near(servo.getAngle(), -10, 0.01f), "setAngle(-30) is limited to -10 (got %.1f)", servo.getAngle());
    g.moveToAngle(-80); // clamp must follow the driver limits, not a fixed 0..180
    {
        // run to the clamped target and make sure it stopped at -10, not -80
        uint32_t tt = t + 100000;
        for (int i = 0; i < 5000 && g.isMoving(); ++i) { tt += GRIPPER_STEP_DELAY_MS + 1; g.update(tt); }
        CHECK(g.angle() == -10, "gripper stops at the driver's -10 limit (got %d)", g.angle());
        t = tt;
    }
    servo.disable();
    CHECK(!servo.isEnabled() && pulseNow() == 0.0f, "disable() stops the pulses");
    servo.enable();
    CHECK(servo.isEnabled() && pulseNow() > 400.0f, "enable() resumes holding the last position");

    std::printf("[gripper] bidirectional: crossing zero both ways\n");
    {
        servo.setAngleLimits(GRIPPER_SERVO_MIN_DEG, GRIPPER_SERVO_MAX_DEG);
        g.open();
        uint32_t tt = t + 100000;
        for (int i = 0; i < 5000 && g.isMoving(); ++i) { tt += GRIPPER_STEP_DELAY_MS + 1; g.update(tt); }
        CHECK(g.angle() == GRIPPER_OPEN_ANGLE && g.angle() > 0, "open = positive angle (%d)", g.angle());
        CHECK(near(pulseNow(), (float)servo.angleToPulseUs(GRIPPER_OPEN_ANGLE), 3.0f), "open pulse is above centre");

        bool crossedZero = false, mono = true; int prev = g.angle();
        g.close();
        for (int i = 0; i < 5000 && g.isMoving(); ++i) {
            tt += GRIPPER_STEP_DELAY_MS + 1; g.update(tt);
            if (g.angle() == 0) crossedZero = true;
            if (g.angle() > prev) mono = false;
            prev = g.angle();
        }
        CHECK(g.angle() == GRIPPER_CLOSED_ANGLE && g.angle() < 0, "close = negative angle (%d)", g.angle());
        CHECK(crossedZero && mono, "closing passes through 0 deg and only moves one way");
        CHECK(near(pulseNow(), (float)servo.angleToPulseUs(GRIPPER_CLOSED_ANGLE), 3.0f), "closed pulse is below centre");
        CHECK(pulseNow() < (GRIPPER_MIN_PULSE_US + GRIPPER_MAX_PULSE_US) / 2.0f, "closed pulse < centre pulse");

        g.open();
        for (int i = 0; i < 5000 && g.isMoving(); ++i) { tt += GRIPPER_STEP_DELAY_MS + 1; g.update(tt); }
        CHECK(g.angle() == GRIPPER_OPEN_ANGLE, "and back to open again (%d)", g.angle());
        CHECK(near(g.width(), GRIPPER_OPEN_WIDTH_MM, 0.01f), "open width %.1f mm", g.width());

        // Open gripper drops PWM after 200 ms settle to save current; closing keeps holding torque ON.
        for (int i = 0; i < 30; ++i) { tt += 10; g.update(tt); }
        CHECK(!servo.isEnabled() && pulseNow() == 0.0f, "open idle gripper disables PWM (0 holding current)");
        g.close();
        for (int i = 0; i < 5000 && g.isMoving(); ++i) { tt += GRIPPER_STEP_DELAY_MS + 1; g.update(tt); }
        for (int i = 0; i < 30; ++i) { tt += 10; g.update(tt); }
        CHECK(servo.isEnabled() && pulseNow() > 400.0f, "closed gripper keeps PWM enabled to hold block");
    }

    std::printf("\n%d checks passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
