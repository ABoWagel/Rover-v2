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
//  servo angle = servoZeroDeg + direction * gearRatio * jointAngle   (gearRatio = servo degrees per joint degree)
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
        float forearmLengthMm;          // elbow axis -> TRACKED point (wrist pivot); the grasp point is this + the tool offset
        float minReachMm;               // grasp point may not come closer than this to the base axis (chassis/base clearance)
        float minHeightMm;              // grasp point AND elbow may not go below this height (ground clearance)
        bool  preferElbowUp;            // preferred IK solution (the other one is the fallback)
        bool  confirmed;                // false = reach/height commands are REFUSED
        bool  elbowAbsolute;            // true : the ELBOW joint value is the forearm's angle from HORIZONTAL (+ up), set only by the
                                        //        elbow servo (parallel linkage: moving the shoulder does not turn the forearm).
                                        // false: the elbow value is the bend relative to the upper arm (forearm = shoulder - bend).
        float toolOffsetReachMm;        // grasp point minus tracked point (wrist pivot), horizontal, forward +. The gripper stays
        float toolOffsetHeightMm;       // horizontal, so this offset is fixed in the world frame. vertical, up +.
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
        float    maxSpeedDegPerSec;     // speed limit for this joint (JOINT degrees/s; the servo moves gearRatio x faster)
        float    gearRatio = 1.0f;      // servo degrees per joint degree: 1 = direct drive, 2 = 20T servo gear -> 40T joint gear.
                                        // A ratio > 1 divides the joint travel: joint travel <= servo span / gearRatio.
    };

    struct ArmConfig
    {
        ArmGeometry     geometry;
        ArmJointParams  joints[3];      // [0]=base, [1]=shoulder, [2]=elbow
        float           baseStartDeg;   // base angle commanded at power-up
        ArmAngles       bootAngles;     // pose the firmware ASSUMES the arm is in at power-up (its resting pose)
        float           bootSpeedDegPerSec;   // speed of the soft move from bootAngles to stowAngles
        uint16_t        bootStaggerMs;        // delay between the first pulse of each joint (limits the inrush current)
        float           bootServoMarginDeg;   // the first pulse must stay at least this far from either servo end
        uint16_t        phaseGapMs = 180;     // settle pause between one servo finishing and the next servo starting (3A limit)
        ArmAngles       stowAngles;     // shoulder/elbow target after power-up and for stow()
        ArmAngles       carryAngles;    // shoulder/elbow for carry() (safe to drive)
        ArmAngles       rotateAngles;   // shoulder/elbow for rotatePos(): the ONLY pose the base may rotate in
        float           cartesianSpeedMmPerSec;   // default tip speed for vertical / horizontal / linear moves
        const ArmPreset* presets;  size_t presetCount;
    };

    // =================================================================================
    //  GEOMETRY                 TODO(mech)
    // =================================================================================
    constexpr float SHOULDER_HEIGHT_MM         = 153.0f;   // CONFIRMED (CAD): floor to shoulder axis
    constexpr float SHOULDER_RADIAL_OFFSET_MM  = 10.0f;    // CONFIRMED (CAD): base axis to shoulder axis
    constexpr float UPPER_ARM_LENGTH_MM        = 150.0f;   // CONFIRMED (CAD): shoulder axis to elbow axis
    constexpr float FOREARM_LENGTH_MM          = 130.0f;   // CONFIRMED (CAD): elbow axis -> wrist pivot (the point the firmware tracks)
    constexpr bool  ELBOW_ABSOLUTE             = true;     // CONFIRMED: elbow servo sets the forearm angle from horizontal; the gripper stays horizontal
    constexpr float TOOL_OFFSET_REACH_MM       = 66.0f;    // CONFIRMED (CAD): wrist pivot -> pad centre, horizontal
    constexpr float TOOL_OFFSET_HEIGHT_MM      = 0.0f;     // wrist pivot -> pad centre, vertical (48 mm pad height = 24 mm half-height to bottom)
    constexpr bool  PREFER_ELBOW_UP            = true;

    // Workspace bounds used by the vertical/horizontal moves and the limit feedback.
    constexpr float MIN_REACH_MM               = 100.0f;   // minimum safe reach from base axis
    constexpr float MIN_HEIGHT_MM              = 0.0f;     // ground (z = 0); raise to 24 mm for gripper bottom clearance

    // Set to true ONLY after the four lengths above are real. While false, reach/height
    // moves and presets return GEOMETRY_NOT_CONFIGURED (angle moves still work, so you can
    // calibrate with them).
    constexpr bool  GEOMETRY_CONFIRMED         = true;

    // =================================================================================
    //  JOINTS                   TODO(mech): pins, servo calibration, limits, zero offsets
    // =================================================================================
    //                                   pin  minUs maxUs sMin  sMax  jMin   jMax  sZero dir speed
    // ---- JOINT SERVOS (all four are 180 deg servos) -----------------------------------------
    // SERVO ANGLES ARE SIGNED: 0 = servo centre (1450 us), -90..+90 = full travel (500..2400 us), like the gripper.
    // Field order: pin, minPulseUs, maxPulseUs, servoMinDeg, servoMaxDeg, minDeg, maxDeg, servoZeroDeg, direction,
    //              maxSpeedDegPerSec (joint deg/s), gearRatio
    // servo angle = servoZeroDeg + direction * gearRatio * jointAngle
    //
    // SHOULDER: 2:1 reduction (20T on the servo -> 40T on the joint). The servo's 180 deg become only 90 deg of
    //   joint travel (minus end margins), so the placeholder window below is 85 deg (joint 20..105 -> servo 5..175).
    //   TODO(mech): choose the real window from CAD (it must cover stow, carry, rotate, the ground pick and the
    //   300 mm platform) and recompute servoZeroDeg = - direction * gearRatio * (minDeg+maxDeg)/2   (servo angles are SIGNED: 0 = servo centre).
    // BASE: 1:1 direct drive.
    // ELBOW: its joint value is now the FOREARM ANGLE FROM HORIZONTAL (+ up), independent of the shoulder (placeholder
    //   limits -85..85, zero 90 = servo centre when the forearm is horizontal). Crank linkage still modelled as 1:1
    //   (TODO: lookup table, nonlinear).
    // TODO(verify on the bench): the pulse range 500..2400 us is only the usual 180 deg value - find the real
    //   end pulses with gripper_serial's 'p' command (no horn, no load) before the first power-up of the arm.
    // TODO(mech): joint limits, servoZeroDeg and direction are placeholders (angles not measured yet).
    // ArmControl::init() REFUSES to start (and says why) if any joint limit, zero offset, ratio or pose would map
    // outside the servo's span or pulse range, or if the boot pose is too close to a servo end.
    // BENCH PROFILE (build flag -DARM_BENCH_PROFILE, used by the arm_web and arm_serial environments): for the FIRST power-up
    // with the real servos. Every joint stays within +-30 servo degrees of the servo CENTRE (pulses about 1130..1770 us),
    // so nothing can reach a servo end stop whatever the real travel is, and stow = carry = rotate = boot (nothing moves after
    // the first pulse). Build arm_web_full / remove the flag once zeros, directions and real travel are calibrated.
#ifdef ARM_BENCH_PROFILE
    constexpr bool BENCH = true;
#else
    constexpr bool BENCH = false;
#endif
    constexpr ArmJointParams BASE_JOINT_RAW     = BENCH ? ArmJointParams{ 19, 500, 2400, -90.0f, 90.0f, -30.0f,  30.0f,    0.0f, +1, 20.0f, 1.0f } : ArmJointParams{ 19, 500, 2400, -90.0f, 90.0f, -90.0f,  90.0f,    0.0f, +1, 45.0f, 1.0f };
    constexpr ArmJointParams SHOULDER_JOINT_RAW = BENCH ? ArmJointParams{ 18, 500, 2400, -90.0f, 90.0f,  25.0f,  55.0f,  -80.0f, +1, 15.0f, 2.0f } : ArmJointParams{ 18, 500, 2400, -90.0f, 90.0f,  -5.0f,  85.0f,  -80.0f, +1, 25.0f, 2.0f };
    constexpr ArmJointParams ELBOW_JOINT_RAW    = BENCH ? ArmJointParams{  4, 500, 2400, -90.0f, 90.0f, -30.0f,  30.0f,    0.0f, +1, 20.0f, 1.0f } : ArmJointParams{  4, 500, 2400, -90.0f, 90.0f, -90.0f,  90.0f,    0.0f, +1, 35.0f, 1.0f };

    // ---- REVERSE ALL SERVO DIRECTIONS (one switch) ------------------------------------------
    // true  : every joint turns the opposite way for the same joint angle. The servo angle is mirrored around the servo
    //         centre (direction -> -direction, servoZeroDeg -> servoMin + servoMax - servoZeroDeg), so the SAME servo
    //         window is used and no limit is ever reached; the boot pose (servo centre) does not move.
    // false : original directions.   For ONE joint only, flip that joint's direction and zero by hand in the *_RAW line.
    constexpr bool REVERSE_SERVOS = true;
    constexpr ArmJointParams reverseDirection(ArmJointParams j)
    {
        j.direction    = static_cast<decltype(j.direction)>(-j.direction);
        j.servoZeroDeg = (j.servoMinAngleDeg + j.servoMaxAngleDeg) - j.servoZeroDeg;
        return j;
    }
    constexpr ArmJointParams BASE_JOINT     = REVERSE_SERVOS ? reverseDirection(BASE_JOINT_RAW)     : BASE_JOINT_RAW;
    constexpr ArmJointParams SHOULDER_JOINT = REVERSE_SERVOS ? reverseDirection(SHOULDER_JOINT_RAW) : SHOULDER_JOINT_RAW;
    constexpr ArmJointParams ELBOW_JOINT    = REVERSE_SERVOS ? reverseDirection(ELBOW_JOINT_RAW)    : ELBOW_JOINT_RAW;

    constexpr float     BASE_START_DEG = 0.0f;
    constexpr ArmAngles STOW_ANGLES    = BENCH ? ArmAngles{ 40.0f, 0.0f } : ArmAngles{ 85.0f, -30.0f };   // folded, parked   TODO(mech)  (elbow = forearm angle from horizontal, + up)

    // ---- SOFT START -------------------------------------------------------------------------
    // Hobby servos have no position feedback, so the firmware cannot know where the arm really is
    // at power-up. It ASSUMES BOOT_ANGLES, sends the first pulses there (staggered, one joint at a
    // time: ELBOW, shoulder, base) and then moves SLOWLY from there to STOW_ANGLES (elbow first, then the shoulder).
    //   * Arm really is at BOOT_ANGLES  -> no jump at all, just a gentle move to stow.
    //   * Arm is anywhere else          -> ONE unavoidable jump (|real pose - BOOT_ANGLES|), then gentle.
    // So BOOT_ANGLES must be a pose the arm ALWAYS returns to when switched off: the pose it rests
    // in on its cradle / hard stop with the servos limp. Equal to STOW_ANGLES = no soft move.
    constexpr ArmAngles BOOT_ANGLES        = BENCH ? ArmAngles{ 40.0f, 0.0f } : ArmAngles{ 40.0f, 0.0f };     // PLACEHOLDER = servo CENTRE (servo 0 deg) of shoulder and elbow,
                                                                   // the safest first pulse. TODO(mech): replace with the real resting pose.
    constexpr float     BOOT_SERVO_MARGIN_DEG = 10.0f;             // guard: the first pulse must be >= 10 deg from a servo end
    constexpr float     BOOT_SPEED_DEG_S   = 10.0f;                // slow, gentle soft-start speed
    constexpr uint16_t  BOOT_STAGGER_MS    = 650;                  // wide stagger between joints' first pulses to limit inrush current
    constexpr uint16_t  PHASE_GAP_MS       = 180;                  // idle settle gap between servo phases (stays under 3 A supply limit)
    constexpr ArmAngles CARRY_ANGLES   = BENCH ? ArmAngles{ 40.0f, 0.0f } : ArmAngles{ 60.0f, -30.0f };   // compact, safe to drive   TODO(mech)  (elbow = forearm angle from horizontal)

    // rotatePos: upper arm vertical, forearm folded back. Compact so the swept circle is small and
    // nothing hangs low. The base is ONLY allowed to rotate while the arm is in this pose.
    constexpr ArmAngles ROTATE_ANGLES  = BENCH ? ArmAngles{ 40.0f, 0.0f } : ArmAngles{ 85.0f, -30.0f };   // TODO(mech) check clearance on the real arm  (elbow = forearm angle from horizontal)

    constexpr float CARTESIAN_SPEED_MM_PER_SEC = 28.0f;        // gentle tip speed to keep dual-axis current draw low

    // =================================================================================
    //  PRESETS (reach + height -> shoulder/elbow angles by inverse kinematics)
    //  Pick   height = block grasp height above the ground
    //  Place  height = platform height + grasp height + release margin
    //  Add entries freely; keep the PresetId enum in the same order.
    // =================================================================================
    constexpr float GRASP_HEIGHT_MM   = 25.0f;     // TODO(mech) grasp point above the block's bottom face
    constexpr float RELEASE_MARGIN_MM = 3.0f;      // release this far above the platform

    constexpr float PICK_REACH_MM     = 250.0f;    // reachable inside [-5..85] shoulder, [-90..90] elbow
    constexpr float PLATFORM_1_HEIGHT_MM = 100.0f, PLATFORM_1_REACH_MM = 250.0f;   // height CONFIRMED
    constexpr float PLATFORM_2_HEIGHT_MM = 200.0f, PLATFORM_2_REACH_MM = 250.0f;   // height CONFIRMED
    constexpr float PLATFORM_3_HEIGHT_MM = 300.0f, PLATFORM_3_REACH_MM = 250.0f;   // height CONFIRMED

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
        c.geometry.elbowAbsolute          = ELBOW_ABSOLUTE;
        c.geometry.toolOffsetReachMm      = TOOL_OFFSET_REACH_MM;
        c.geometry.toolOffsetHeightMm     = TOOL_OFFSET_HEIGHT_MM;

        c.joints[0] = BASE_JOINT;
        c.joints[1] = SHOULDER_JOINT;
        c.joints[2] = ELBOW_JOINT;

        c.baseStartDeg = BASE_START_DEG;
        c.bootAngles   = BOOT_ANGLES;
        c.bootSpeedDegPerSec = BOOT_SPEED_DEG_S;
        c.bootStaggerMs      = BOOT_STAGGER_MS;
        c.bootServoMarginDeg = BOOT_SERVO_MARGIN_DEG;
        c.phaseGapMs         = PHASE_GAP_MS;
        c.stowAngles   = STOW_ANGLES;
        c.carryAngles  = CARRY_ANGLES;
        c.rotateAngles = ROTATE_ANGLES;
        c.cartesianSpeedMmPerSec = CARTESIAN_SPEED_MM_PER_SEC;
        c.presets      = PRESETS;
        c.presetCount  = PRESET_COUNT;
        return c;
    }
}
