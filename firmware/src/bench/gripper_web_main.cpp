// GRIPPER WEB BENCH. Build/upload with:  pio run -e gripper_web -t upload
// The ESP32 creates a Wi-Fi network; the phone joins it and opens http://192.168.4.1
// A slider (limited to [closed width, open width]) moves the gripper and shows its current width.
#include <Arduino.h>
#include <WiFi.h>
#include <algorithm>
#include "pin_definitions.hpp"
#include "rover_params.hpp"
#include "wifi_secrets.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/gripper_control.hpp"
#include "communication/wifi_server.hpp"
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
    WifiServer       web;
    bool             webReady = false;

    constexpr float MIN_WIDTH_MM = std::min(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);
    constexpr float MAX_WIDTH_MM = std::max(RoverParams::GRIPPER_OPEN_WIDTH_MM, RoverParams::GRIPPER_CLOSED_WIDTH_MM);
}

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\nGripper web bench"));

    gripper.init();   // NOTE: the servo jumps to the OPEN angle now
    if (!servo.isInitialized())
    {
        Serial.println(F("ERROR: servo driver failed to initialise"));
        return;
    }

    if (RoverParams::GRIPPER_CALIBRATED)
        servo.setAngleLimits((float)Bench::SAFE_MIN_ANGLE, (float)Bench::SAFE_MAX_ANGLE);
    Bench::printBanner();

    // The web layer only knows these two callbacks, not GripperControl itself.
    web.onGripperSet([](float mm) { gripper.moveToWidth(mm); });
    web.onGripperStatus([]() -> GripperStatus {
        return { gripper.width(), gripper.targetWidth(), MIN_WIDTH_MM, MAX_WIDTH_MM, gripper.angle(), gripper.isMoving() };
    });

    if (!web.beginAccessPoint(WIFI_AP_SSID, WIFI_AP_PASSWORD))
    {
        Serial.println(F("ERROR: could not start the access point (password must be 8+ characters)"));
        return;
    }
    webReady = true;
    Serial.printf("Join Wi-Fi \"%s\" (password \"%s\"), then open http://%s\n",
                  WIFI_AP_SSID, WIFI_AP_PASSWORD, WiFi.softAPIP().toString().c_str());
}

void loop()
{
    if (webReady) web.handleClient();
    gripper.update(millis());   // never use delay() here: it would freeze both the web server and the servo stepping
}
