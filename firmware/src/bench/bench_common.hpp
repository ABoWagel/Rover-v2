#pragma once
// Shared helpers for the gripper bench tools (not used by the real rover firmware).
#include <Arduino.h>
#include <esp_system.h>
#include <algorithm>
#include "pin_definitions.hpp"
#include "rover_params.hpp"

namespace Bench
{
    // Servo-angle window the bench tools may command.
    constexpr int SAFE_MIN_ANGLE = RoverParams::GRIPPER_CALIBRATED
        ? std::min(RoverParams::GRIPPER_OPEN_ANGLE, RoverParams::GRIPPER_CLOSED_ANGLE)
        : (int)RoverParams::GRIPPER_SERVO_MIN_DEG;
    constexpr int SAFE_MAX_ANGLE = RoverParams::GRIPPER_CALIBRATED
        ? std::max(RoverParams::GRIPPER_OPEN_ANGLE, RoverParams::GRIPPER_CLOSED_ANGLE)
        : (int)RoverParams::GRIPPER_SERVO_MAX_DEG;

    inline const char* resetReasonName()
    {
        switch (esp_reset_reason())
        {
            case ESP_RST_POWERON:  return "power-on";
            case ESP_RST_EXT:      return "EN/reset button";
            case ESP_RST_SW:       return "software reset";
            case ESP_RST_PANIC:    return "CRASH (panic)";
            case ESP_RST_INT_WDT:
            case ESP_RST_TASK_WDT:
            case ESP_RST_WDT:      return "WATCHDOG";
            case ESP_RST_BROWNOUT: return "BROWNOUT - supply voltage dipped, fix the power before testing further";
            default:               return "other";
        }
    }

    inline void printBanner()
    {
        Serial.printf("Reset reason : %s\n", resetReasonName());
        Serial.printf("Servo pin    : GPIO%d\n", Pins::PIN_GRIPPER_SERVO);
        Serial.printf("Open  = %d deg / %.1f mm,  Closed = %d deg / %.1f mm,  step delay = %u ms\n",
                      RoverParams::GRIPPER_OPEN_ANGLE, RoverParams::GRIPPER_OPEN_WIDTH_MM,
                      RoverParams::GRIPPER_CLOSED_ANGLE, RoverParams::GRIPPER_CLOSED_WIDTH_MM,
                      (unsigned)RoverParams::GRIPPER_STEP_DELAY_MS);
        if (RoverParams::GRIPPER_CALIBRATED)
            Serial.printf("Calibrated   : YES - servo locked to %d..%d deg\n", SAFE_MIN_ANGLE, SAFE_MAX_ANGLE);
        else
            Serial.println(F("Calibrated   : NO - widths are placeholders and the full -90..+90 deg is allowed.\n"
                             "               Do NOT mount the gripper's linkage hard against its stops until you calibrate."));
    }
}
