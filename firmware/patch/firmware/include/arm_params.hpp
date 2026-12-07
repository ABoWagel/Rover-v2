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
        float minReachMm;               // grasp point may not come closer than this to the base axis (chassis/base clearance)
        float minHeightMm;              // grasp point AND elbow may not go below this height (ground clearance)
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
        ArmAngles       bootAngles;     // pose the firmware ASSUMES the arm is in at power-up (its resting pose)
        float           bootSpeedDegPerSec;   // speed of the soft move from bootAngles to stowAngles
        uint16_t        bootStaggerMs;        // delay between the first pulse of each joint (limits the inrush current)
        ArmAngles       stowAngles;     // shoulder/elbow target after power-up and for stow()
        ArmAngles       carryAngles;    // shoulder/elbow for carry() (safe to drive)
        ArmAngles       rotateAngles;   // shoulder/elbow for rotatePos(): the ONLY pose the base may rotate in
        float           cartesianSpeedMmPerSec;   // default tip speed for vertical / horizontal / linear moves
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

    // Workspace bounds used by the vertical/horizontal moves and the limit feedback.
    constexpr float MIN_REACH_MM               = 50.0f;    // TODO(mech) closest the grasp point may get to the base axis
    constexpr float MIN_HEIGHT_MM              = 0.0f;     // TODO(mech) ground (z = 0); raise it for extra clearance

    // Set to true ONLY after the four lengths above are real. While false, reach/height
    // moves and presets return GEOMETRY_NOT_CONFIGURED (angle moves still work, so you can
    // calibrate with them).
    constexpr bool  GEOMETRY_CONFIRMED         = false;    // TODO(mech)

    // =================================================================================
    //  JOINTS                   TODO(mech): pins, servo calibration, limits, zero offsets
    // =================================================================================
    //                                   pin  minUs maxUs sMin  sMax  jMin   jMax  sZero dir speed
    // ---- SERVO PROFILE ----------------------------------------------------------------------
    // ARM_SERVO_SPAN_DEG = real mechanical span of the arm servos: 120 now (+-60 around 1500 us), 180 later.
    // Change ONLY this number (or build with -DARM_SERVO_SPAN_DEG=180) when the 180 deg servos arrive.
    // The joint ranges / zero offsets below are derived so that every joint command maps INSIDE the
    // servo span with a 5 deg margin at each end. ArmControl::init() REFUSES to start (and says why)
    // if any joint limit, zero offset or pose would map outside the servo's span or pulse range.
#ifndef ARM_SERVO_SPAN_DEG
#define ARM_SERVO_SPAN_DEG 120
#endif
    constexpr bool  SERVO_IS_120   = (ARM_SERVO_SPAN_DEG < 150);
    constexpr float SERVO_SPAN_DEG = SERVO_IS_120 ? 120.0f : 180.0f;

    // Pulse range that covers exactly SERVO_SPAN_DEG. TODO(verify in the datasheet BEFORE the first power-up):
    // a pulse beyond the servo's rated range drives it into its internal stop. 1000-2000 us is the usual
    // value for 120 deg servos (centre 1500 us = +-60 deg); 500-2400 us is the usual value for 180 deg servos.
    constexpr uint16_t SERVO_MIN_PULSE_US = SERVO_IS_120 ? 1000 : 500;
    constexpr uint16_t SERVO_MAX_PULSE_US = SERVO_IS_120 ? 2000 : 2400;

    // Joint ranges (deg). With 1:1 transmission the joint range cannot exceed the servo span, so the 120 deg
    // profile is narrower (usable 110 deg per joint). servoZeroDeg is a PLACEHOLDER that centres the range
    // in the servo span:  zero = span/2 - direction * (minDeg+maxDeg)/2.   Calibrate on the real arm.
    constexpr float BASE_MIN     = SERVO_IS_120 ? -55.0f : -90.0f,  BASE_MAX     = SERVO_IS_120 ?  55.0f :  90.0f, BASE_ZERO     = SERVO_IS_120 ? 60.0f : 90.0f;
    constexpr float SHOULDER_MIN = SERVO_IS_120 ? -10.0f : -20.0f,  SHOULDER_MAX = SERVO_IS_120 ? 100.0f : 110.0f, SHOULDER_ZERO = SERVO_IS_120 ? 15.0f : 30.0f;
    constexpr float ELBOW_MIN    = SERVO_IS_120 ?  10.0f :   0.0f,  ELBOW_MAX    = SERVO_IS_120 ? 120.0f : 140.0f, ELBOW_ZERO    = SERVO_IS_120 ? -5.0f : 10.0f;

    constexpr ArmJointParams BASE_JOINT     = { 19, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 0.0f, SERVO_SPAN_DEG, BASE_MIN,     BASE_MAX,     BASE_ZERO,     +1, 60.0f };
    constexpr ArmJointParams SHOULDER_JOINT = { 21, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 0.0f, SERVO_SPAN_DEG, SHOULDER_MIN, SHOULDER_MAX, SHOULDER_ZERO, +1, 40.0f };
    constexpr ArmJointParams ELBOW_JOINT    = { 22, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US, 0.0f, SERVO_SPAN_DEG, ELBOW_MIN,    ELBOW_MAX,    ELBOW_ZERO,    +1, 50.0f };

    constexpr float     BASE_START_DEG = 0.0f;
    constexpr ArmAngles STOW_ANGLES    = { 100.0f, SERVO_IS_120 ? 120.0f : 130.0f };   // folded, parked   TODO(mech)

    // ---- SOFT START -------------------------------------------------------------------------
    // Hobby servos have no position feedback, so the firmware cannot know where the arm really is
    // at power-up. It ASSUMES BOOT_ANGLES, sends the first pulses there (staggered, one joint at a
    // time: shoulder, elbow, base) and then moves SLOWLY from there to STOW_ANGLES.
    //   * Arm really is at BOOT_ANGLES  -> no jump at all, just a gentle move to stow.
    //   * Arm is anywhere else          -> ONE unavoidable jump (|real pose - BOOT_ANGLES|), then gentle.
    // So BOOT_ANGLES must be a pose the arm ALWAYS returns to when switched off: the pose it rests
    // in on its cradle / hard stop with the servos limp. Equal to STOW_ANGLES = no soft move.
    constexpr ArmAngles BOOT_ANGLES        = { 100.0f, SERVO_IS_120 ? 120.0f : 130.0f };   // TODO(mech) resting pose when powered off
    constexpr float     BOOT_SPEED_DEG_S   = 12.0f;                // slow, gentle
    constexpr uint16_t  BOOT_STAGGER_MS    = 400;                  // pause between joints' first pulses
    constexpr ArmAngles CARRY_ANGLES   = {  60.0f,  90.0f };   // compact, safe to drive   TODO(mech)

    // rotatePos: upper arm vertical, forearm folded back. Compact so the swept circle is small and
    // nothing hangs low. The base is ONLY allowed to rotate while the arm is in this pose.
    constexpr ArmAngles ROTATE_ANGLES  = {  90.0f, 120.0f };   // TODO(mech) check clearance on the real arm

    constexpr float CARTESIAN_SPEED_MM_PER_SEC = 50.0f;        // TODO(mech) tip speed for straight-line moves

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
        c.geometry.minReachMm             = MIN_REACH_MM;
        c.geometry.minHeightMm            = MIN_HEIGHT_MM;
        c.geometry.preferElbowUp          = PREFER_ELBOW_UP;
        c.geometry.confirmed              = GEOMETRY_CONFIRMED;

        c.joints[0] = BASE_JOINT;
        c.joints[1] = SHOULDER_JOINT;
        c.joints[2] = ELBOW_JOINT;

        c.baseStartDeg = BASE_START_DEG;
        c.bootAngles   = BOOT_ANGLES;
        c.bootSpeedDegPerSec = BOOT_SPEED_DEG_S;
        c.bootStaggerMs      = BOOT_STAGGER_MS;
        c.stowAngles   = STOW_ANGLES;
        c.carryAngles  = CARRY_ANGLES;
        c.rotateAngles = ROTATE_ANGLES;
        c.cartesianSpeedMmPerSec = CARTESIAN_SPEED_MM_PER_SEC;
        c.presets      = PRESETS;
        c.presetCount  = PRESET_COUNT;
        return c;
    }
}
