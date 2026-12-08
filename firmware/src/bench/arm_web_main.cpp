// ARM + GRIPPER WEB BENCH.   Build/upload:  pio run -e arm_web -t upload
// The ESP32 creates a Wi-Fi network; join it and open http://192.168.4.1 for the rover controller page.
// Only the arm and the gripper are wired here. The chassis endpoints answer 501 until it exists.
//
// BEFORE POWERING UP: park the arm in its STOW pose by hand. Servos have no position feedback, so the
// firmware assumes the arm is in stow at boot and the first command starts from there.
#include <Arduino.h>
#include <WiFi.h>
#include <algorithm>
#include "pin_definitions.hpp"
#include "rover_params.hpp"
#include "arm_params.hpp"
#include "wifi_secrets.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/arm_control.hpp"
#include "control/arm_api.hpp"
#include "control/gripper_control.hpp"
#include "communication/wifi_server.hpp"
#include "bench_common.hpp"

namespace
{
    // ---- arm ----
    const ArmParams::ArmConfig armCfg = ArmParams::defaultConfig();
    ServoMotorDriver baseServo    (makeArmServoConfig(armCfg.joints[0]));
    ServoMotorDriver shoulderServo(makeArmServoConfig(armCfg.joints[1]));
    ServoMotorDriver elbowServo   (makeArmServoConfig(armCfg.joints[2]));
    ArmControl       arm(baseServo, shoulderServo, elbowServo, armCfg);

    // ---- gripper ----
    ServoConfig makeGripperServoConfig()
    {
        ServoConfig c;
        c.pin         = Pins::PIN_GRIPPER_SERVO;
        c.minPulseUs  = RoverParams::GRIPPER_MIN_PULSE_US;
        c.maxPulseUs  = RoverParams::GRIPPER_MAX_PULSE_US;
        c.minAngleDeg = RoverParams::GRIPPER_SERVO_MIN_DEG;
        c.maxAngleDeg = RoverParams::GRIPPER_SERVO_MAX_DEG;
        return c;
    }
    ServoMotorDriver gripperServo(makeGripperServoConfig());
    GripperControl   gripper(gripperServo,
                             RoverParams::GRIPPER_OPEN_ANGLE,   RoverParams::GRIPPER_OPEN_WIDTH_MM,
                             RoverParams::GRIPPER_CLOSED_ANGLE, RoverParams::GRIPPER_CLOSED_WIDTH_MM,
                             RoverParams::GRIPPER_STEP_DELAY_MS);

    constexpr float MIN_WIDTH_MM = std::min(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);
    constexpr float MAX_WIDTH_MM = std::max(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);

    WifiServer web;
    bool       webReady = false;
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\nArm + gripper web bench"));
    Serial.printf("Reset reason : %s\n", Bench::resetReasonName());

    // Staggered start: initialising all four servos in the same instant is the classic brown-out.
    if (!arm.init())
    {
        if (arm.configError()) Serial.printf("CONFIG ERROR - no pulse sent: %s\n", arm.configError());
        else                   Serial.println(F("ERROR: arm servo driver failed to initialise"));
        return;
    }

#ifdef ARM_BENCH_PROFILE
    Serial.println(F("PROFILE      : BENCH - every joint limited to +-30 servo deg around centre; stow = carry = rotate = boot"));
#else
    Serial.println(F("PROFILE      : FULL (calibrated limits) - only use after the bench calibration"));
#endif
    // SOFT START: init() sent no pulse. The first pulses go out one joint at a time (shoulder, elbow, base,
    // ArmParams::BOOT_STAGGER_MS apart) at the ASSUMED boot pose; the slow move to stow then runs in loop().
    Serial.printf("Soft start   : assuming boot pose sh %.0f / el %.0f deg, then moving to stow at %.0f deg/s\n",
                  armCfg.bootAngles.shoulderDeg, armCfg.bootAngles.elbowDeg, armCfg.bootSpeedDegPerSec);
    while (!arm.bootPulsesSent()) { arm.update(millis()); delay(5); }
    delay(300);
    gripper.init();
    if (!gripperServo.isInitialized()) { Serial.println(F("ERROR: gripper servo failed to initialise")); return; }
    if (RoverParams::GRIPPER_CALIBRATED)
        gripperServo.setAngleLimits((float)Bench::SAFE_MIN_ANGLE, (float)Bench::SAFE_MAX_ANGLE);

    Serial.printf("Arm pins     : base GPIO%u, shoulder GPIO%u, elbow GPIO%u   gripper GPIO%u\n",
                  armCfg.joints[0].pin, armCfg.joints[1].pin, armCfg.joints[2].pin, Pins::PIN_GRIPPER_SERVO);
    if (!arm.geometryConfirmed())
        Serial.println(F("Arm geometry : NOT CONFIRMED. Angle moves and base rotation work; presets, X/Z moves and limits\n"
                         "               answer 409 GEOMETRY_NOT_CONFIGURED until ArmParams::GEOMETRY_CONFIRMED is true."));

    web.onGripperSet([](float mm) { gripper.moveToWidth(mm); });
    web.onGripperStatus([]() -> GripperStatus {
        return { gripper.width(), gripper.targetWidth(), MIN_WIDTH_MM, MAX_WIDTH_MM, gripper.angle(), gripper.isMoving() };
    });
    web.onArmJoint     ([](bool hs, float sh, bool he, float el) { return ArmApi::joint(arm, hs, sh, he, el); });
    web.onArmBase      ([](float deg) { return ArmApi::base(arm, deg); });
    web.onArmHorizontal([](float x)   { return ArmApi::horizontal(arm, x); });
    web.onArmVertical  ([](float z)   { return ArmApi::vertical(arm, z); });
    web.onArmPreset    ([](int i)     { return ArmApi::preset(arm, i); });
    web.onArmStatus    ([](bool lim)  { return ArmApi::telemetry(arm, lim); });
    web.onEstop([](bool latched) {
        if (!latched) return;            // reset never resumes anything
        arm.stop();                      // hold position (cutting power would drop the arm)
        gripper.moveToAngle(gripper.angle());
    });

    if (!web.beginAccessPoint(WIFI_AP_SSID, WIFI_AP_PASSWORD))
    {
        Serial.println(F("ERROR: could not start the access point (password must be 8+ characters)"));
        return;
    }
    webReady = true;
    Serial.printf("Join Wi-Fi \"%s\", then open http://%s\n", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop()
{
    if (webReady) web.handleClient();
    const uint32_t now = millis();
    arm.update(now);          // never use delay() here: it would freeze both the web server and the servo stepping
    gripper.update(now);
}
