#pragma once
#include <cstddef>
#include <cstdint>

// =====================================================================================
//  ARM PARAMETERS - everything that depends on the mechanical design lives here.
//  Values marked TODO(mech) are placeholders: measure them on the real arm.
//
//  UNITS: lengths = mm, angles = degrees, speeds = deg/s
//
//  JOINT ANGLES (joint space, independent of servo wiring):
//      BASE     (z-rotation): 0 = straight ahead, + = counter-clockwise. Fully independent.
//      SHOULDER elevation   : 0 = upper arm horizontal forward, + = up, 90 = vertical
//      ELBOW    bend        : 0 = forearm in line with upper arm, + = forearm folds down
//
//  REACH / HEIGHT (used by presets and moveToReachHeight):
//      reach  = horizontal distance from the BASE axis to the grasp point
//      height = grasp-point height above the reference ground (z = 0)
//
//  servo angle = servoZeroDeg + direction * jointAngle        (one calibration layer only)
// =====================================================================================

namespace ArmParams
{
    struct ArmAngles    { float shoulderDeg; float elbowDeg; };           // shoulder + elbow only
    struct ArmPreset    { const char* name; float reachMm; float heightMm; };

    struct ArmGeometry
    {
        float shoulderHeightMm;         // shoulder axis height above z = 0
        float shoulderRadialOffsetMm;   // horizontal distance base axis -> shoulder axis (0 if on-axis)
        float upperArmLengthMm;         // shoulder axis -> elbow axis
        float forearmLengthMm;          // elbow axis -> grasp point (include the gripper!)
        bool  preferElbowUp;            // preferred IK solution (the other one is the fallback)
        bool  confirmed;                // false = reach/height commands are REFUSED
    };

    struct ArmJointParams
    {
        uint8_t  pin;                   // servo signal GPIO
        uint16_t minPulseUs;            // pulse at servoMinAngleDeg
        uint16_t maxPulseUs;            // pulse at servoMaxAngleDeg
        float    servoMinAngleDeg;      // servo span (180 for most, 270 for some)
        float    servoMaxAngleDeg;
        float    minDeg;                // joint-space limit (low)
        float    maxDeg;                // joint-space limit (high)
        float    servoZeroDeg;          // servo angle that corresponds to joint angle 0
        int8_t   direction;             // +1 or -1
        float    maxSpeedDegPerSec;     // speed limit for this joint
    };

    struct ArmConfig
    {
        ArmGeometry     geometry;
        ArmJointParams  joints[3];      // [0]=base, [1]=shoulder, [2]=elbow
        float           baseStartDeg;   // base angle commanded at power-up
        ArmAngles       stowAngles;     // shoulder/elbow at power-up and for stow()
        ArmAngles       carryAngles;    // shoulder/elbow for carry() (safe to drive)
        const ArmPreset* presets;  size_t presetCount;
    };

    // =================================================================================
    //  GEOMETRY                 TODO(mech)
    // =================================================================================
    constexpr float SHOULDER_HEIGHT_MM         = 150.0f;   // TODO(mech)
    constexpr float SHOULDER_RADIAL_OFFSET_MM  = 0.0f;     // TODO(mech)
    constexpr float UPPER_ARM_LENGTH_MM        = 250.0f;   // TODO(mech)
    constexpr float FOREARM_LENGTH_MM          = 250.0f;   // TODO(mech) incl. gripper
    constexpr bool  PREFER_ELBOW_UP            = true;

    // Set to true ONLY after the four lengths above are real. While false, reach/height
    // moves and presets return GEOMETRY_NOT_CONFIGURED (angle moves still work, so you can
    // calibrate with them).
    constexpr bool  GEOMETRY_CONFIRMED         = false;    // TODO(mech)

    // =================================================================================
    //  JOINTS                   TODO(mech): pins, servo calibration, limits, zero offsets
    // =================================================================================
    //                                   pin  minUs maxUs sMin  sMax  jMin   jMax  sZero dir speed
    constexpr ArmJointParams BASE_JOINT     = { 19,  500, 2400, 0.0f, 180.0f, -90.0f,  90.0f,  90.0f,  +1, 60.0f };
    constexpr ArmJointParams SHOULDER_JOINT = { 21,  500, 2400, 0.0f, 180.0f, -20.0f, 110.0f,  30.0f,  +1, 40.0f };
    constexpr ArmJointParams ELBOW_JOINT    = { 22,  500, 2400, 0.0f, 180.0f,   0.0f, 140.0f,  10.0f,  +1, 50.0f };

    constexpr float     BASE_START_DEG = 0.0f;
    constexpr ArmAngles STOW_ANGLES    = { 100.0f, 130.0f };   // folded, parked   TODO(mech)
    constexpr ArmAngles CARRY_ANGLES   = {  60.0f,  90.0f };   // compact, safe to drive   TODO(mech)

    // =================================================================================
    //  PRESETS (reach + height -> shoulder/elbow angles by inverse kinematics)
    //  Pick   height = block grasp height above the ground
    //  Place  height = platform height + grasp height + release margin
    //  Add entries freely; keep the PresetId enum in the same order.
    // =================================================================================
    constexpr float GRASP_HEIGHT_MM   = 25.0f;     // TODO(mech) grasp point above the block's bottom face
    constexpr float RELEASE_MARGIN_MM = 3.0f;      // release this far above the platform

    constexpr float PICK_REACH_MM     = 220.0f;    // TODO(mech)
    constexpr float PLATFORM_1_HEIGHT_MM = 100.0f, PLATFORM_1_REACH_MM = 220.0f;   // TODO(mech) reach
    constexpr float PLATFORM_2_HEIGHT_MM = 200.0f, PLATFORM_2_REACH_MM = 220.0f;   // TODO(mech) reach
    constexpr float PLATFORM_3_HEIGHT_MM = 300.0f, PLATFORM_3_REACH_MM = 220.0f;   // TODO(mech) reach

    constexpr ArmPreset PRESETS[] =
    {
        { "pick_ground",      PICK_REACH_MM,       GRASP_HEIGHT_MM },
        { "place_platform_1", PLATFORM_1_REACH_MM, PLATFORM_1_HEIGHT_MM + GRASP_HEIGHT_MM + RELEASE_MARGIN_MM },
        { "place_platform_2", PLATFORM_2_REACH_MM, PLATFORM_2_HEIGHT_MM + GRASP_HEIGHT_MM + RELEASE_MARGIN_MM },
        { "place_platform_3", PLATFORM_3_REACH_MM, PLATFORM_3_HEIGHT_MM + GRASP_HEIGHT_MM + RELEASE_MARGIN_MM },
    };
    constexpr size_t PRESET_COUNT = sizeof(PRESETS) / sizeof(PRESETS[0]);

    enum PresetId : size_t { PICK_GROUND = 0, PLACE_PLATFORM_1, PLACE_PLATFORM_2, PLACE_PLATFORM_3 };

    // =================================================================================
    inline ArmConfig defaultConfig()
    {
        ArmConfig c{};
        c.geometry.shoulderHeightMm       = SHOULDER_HEIGHT_MM;
        c.geometry.shoulderRadialOffsetMm = SHOULDER_RADIAL_OFFSET_MM;
        c.geometry.upperArmLengthMm       = UPPER_ARM_LENGTH_MM;
        c.geometry.forearmLengthMm        = FOREARM_LENGTH_MM;
        c.geometry.preferElbowUp          = PREFER_ELBOW_UP;
        c.geometry.confirmed              = GEOMETRY_CONFIRMED;

        c.joints[0] = BASE_JOINT;
        c.joints[1] = SHOULDER_JOINT;
        c.joints[2] = ELBOW_JOINT;

        c.baseStartDeg = BASE_START_DEG;
        c.stowAngles   = STOW_ANGLES;
        c.carryAngles  = CARRY_ANGLES;
        c.presets      = PRESETS;
        c.presetCount  = PRESET_COUNT;
        return c;
    }
}
