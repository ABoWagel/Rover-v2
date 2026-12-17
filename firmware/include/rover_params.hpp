#pragma once
#include <cstdint>

namespace RoverParams
{
    constexpr float WHEEL_RADIUS_M = 0.030f;

    constexpr float TRACK_WIDTH_M = 0.204f;
    constexpr float WHEELBASE_M = 0.0f;
    // Set to the count measured by MotorDriver::getTicks() per wheel revolution, then pass to MotorController.
    constexpr float ENCODER_TICKS_PER_WHEEL_REV = 1500;

    // --- Default Velocity PID Gains ---
    constexpr float DEFAULT_KP = 5.0f;
    constexpr float DEFAULT_KI = 2.0f;
    constexpr float DEFAULT_KD = 0.0f;
    constexpr float MAX_INTEGRAL = 25.0f;
    constexpr float DEFAULT_MAX_DUTY_PERCENT = 10.0f;
    constexpr float MAX_WHEEL_RAD_PER_SEC = 19.89f;
    constexpr float CHASSIS_HEADING_KP = 4.0f;
    constexpr float CHASSIS_HEADING_TOLERANCE_DEG = 2.0f;


    // Gripper servo angle convention (BIDIRECTIONAL): 0 deg = horn centred (about 1450 us, the
    // CAD zero pose). Positive angles OPEN the jaws, negative angles CLOSE them.
    // The servo is configured to span -90..+90 deg around that centre.
    constexpr float GRIPPER_SERVO_MIN_DEG = -90.0f;
    constexpr float GRIPPER_SERVO_MAX_DEG =  90.0f;

    // Gripper calibration (measure the real jaw width at each angle).
    // Starting values come from the CAD (crank -5.97 deg = 48.5 mm, +53.88 deg = 82.5 mm).
    // TODO(calibrate): re-measure on the real gripper with the bench tool ('a <deg>' + caliper).
constexpr int   GRIPPER_OPEN_ANGLE       = 61;   
constexpr float GRIPPER_OPEN_WIDTH_MM    = 72.0f;   // CONFIRMED (CAD), pad to pad
constexpr int   GRIPPER_CLOSED_ANGLE     = -9;    
constexpr float GRIPPER_CLOSED_WIDTH_MM  = 46.0f;   // CONFIRMED (CAD), pad to pad (-8.6 deg crank)
    constexpr uint16_t GRIPPER_STEP_DELAY_MS = 15;

    // Gripper servo pulse range (us). SG90/MG90S ~ 500-2400. Calibrate with the 'p' command of the bench tool.
    constexpr uint16_t GRIPPER_MIN_PULSE_US = 500;
    constexpr uint16_t GRIPPER_MAX_PULSE_US = 2400;

    // Safety switch. Leave false while you measure the numbers above (bench tool allows the full 0-180 deg).
    // Set true ONLY after calibrating on the assembled gripper: the servo is then locked to
    // [open angle, closed angle] and can never be driven past the jaws' mechanical stops.
    constexpr bool GRIPPER_CALIBRATED = false;

    // --- Stage 2 Autonomous & Sensor Calibration ---
    // Camera-to-block distance model: distMm = VISION_DIST_SCALE_MM / sqrt(areaPx)
    // TODO(calibrate): measure pixel area at 250 mm from a 5x5x5 cm block and set scale = 250 * sqrt(area).
    constexpr float VISION_DIST_SCALE_MM           = 6650.0f;
    // Camera mounting on the right face of the chassis:
    //   along-rover offset relative to the arm base axis = 0 mm (confirmed)
    //   radial offset from arm base axis to camera lens (TODO(mech): measure on chassis)
    constexpr float CAM_BASE_OFFSET_X_MM           = 0.0f;
    constexpr float CAM_TO_BASE_RADIAL_MM          = 110.0f;

    // Stage 2 field geometry (ASME Rulebook 5.5, 5.6, 6.13, 6.17)
    constexpr float STAGE2_START_TO_ROW_MM         = 400.0f;
    constexpr float STAGE2_ROVER_FRONT_TO_BASE_MM  = 165.0f;
    constexpr float STAGE2_TARGET_BASE_DIST_MM     = 250.0f;   // desired arm-base distance to block row
    constexpr float STAGE2_SPOT_SPACING_MM         = 250.0f;   // 25 cm center-to-center between spots
    constexpr float STAGE2_PLATFORM_FROM_SPOT1_MM  = 1100.0f;  // 110 cm right of spot 1
    // After 90 deg CCW left turn from start line, spots 2, 3, and the red platform lie behind (-X) the rover.
    constexpr float STAGE2_ROW_TRAVEL_SIGN         = -1.0f;
    constexpr uint32_t STAGE2_HOLD_LIFT_MS         = 10000;    // 10 s lift hold after picking RED
    constexpr uint32_t STAGE2_HOLD_PLACE_MS        = 3000;     // Rule 6.17: 3 s untouched on platform
}

