#pragma once
#include <cstdint>

namespace RoverParams
{
    constexpr float WHEEL_RADIUS_M = 0.0f;

    constexpr float TRACK_WIDTH_M = 0.0f;
    constexpr float WHEELBASE_M = 0.0f;

    // --- Default Velocity PID Gains ---
    constexpr float DEFAULT_KP = 0.0f;
    constexpr float DEFAULT_KI = 0.0f;
    constexpr float DEFAULT_KD = 0.0f;
    constexpr float MAX_INTEGRAL = 0.0f;


    // Gripper calibration (measure the real jaw width at each angle)
    constexpr int GRIPPER_OPEN_ANGLE = 0;
    constexpr float GRIPPER_OPEN_WIDTH_MM = 60.0f;
    constexpr int GRIPPER_CLOSED_ANGLE = 90;
    constexpr float GRIPPER_CLOSED_WIDTH_MM = 0.0f;
    constexpr uint16_t GRIPPER_STEP_DELAY_MS = 15;
}

