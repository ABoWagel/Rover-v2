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


    // Gripper servo angle convention (BIDIRECTIONAL): 0 deg = horn centred (about 1450 us, the
    // CAD zero pose). Positive angles OPEN the jaws, negative angles CLOSE them.
    // The servo is configured to span -90..+90 deg around that centre.
    constexpr float GRIPPER_SERVO_MIN_DEG = -90.0f;
    constexpr float GRIPPER_SERVO_MAX_DEG =  90.0f;

    // Gripper calibration (measure the real jaw width at each angle).
    // Starting values come from the CAD (crank -5.97 deg = 48.5 mm, +53.88 deg = 82.5 mm).
    // TODO(calibrate): re-measure on the real gripper with the bench tool ('a <deg>' + caliper).
constexpr int   GRIPPER_OPEN_ANGLE       = -54;   
constexpr float GRIPPER_OPEN_WIDTH_MM    = 79.0f;   // CONFIRMED (CAD), pad to pad
constexpr int   GRIPPER_CLOSED_ANGLE     = 6;    
constexpr float GRIPPER_CLOSED_WIDTH_MM  = 48.0f;   // CONFIRMED (CAD), pad to pad
    constexpr uint16_t GRIPPER_STEP_DELAY_MS = 15;

    // Gripper servo pulse range (us). SG90/MG90S ~ 500-2400. Calibrate with the 'p' command of the bench tool.
    constexpr uint16_t GRIPPER_MIN_PULSE_US = 500;
    constexpr uint16_t GRIPPER_MAX_PULSE_US = 2400;

    // Safety switch. Leave false while you measure the numbers above (bench tool allows the full 0-180 deg).
    // Set true ONLY after calibrating on the assembled gripper: the servo is then locked to
    // [open angle, closed angle] and can never be driven past the jaws' mechanical stops.
    constexpr bool GRIPPER_CALIBRATED = false;
}

