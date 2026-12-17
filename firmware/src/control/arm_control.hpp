#pragma once
#include <cstddef>
#include <cstdint>
#include "../include/arm_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"

// Arm logic only. Three INDEPENDENT joints, each with its own target and its own speed limit:
//   BASE (z-rotation)  - never touched by presets, stow() or carry()
//   SHOULDER, ELBOW    - run in sequential 1-servo-at-a-time phases for presets / reach-height / joint moves
// Setting a new target never restarts or cancels the other joints, so phone sliders can
// re-send values every few ms.
//
// SAFE BASE ROTATION: the base only ever turns while shoulder+elbow are parked in rotatePos.
// moveBaseTo() first drives the arm to rotatePos, waits until it has arrived, then turns the
// base. While the base is turning, shoulder/elbow commands are refused (BASE_ROTATING).
//
// STRAIGHT-LINE MOTION: moveVertical / moveHorizontal / moveLinearTo move the grasp point on a
// true straight line in the (reach, height) plane by solving the inverse kinematics every tick
// (not by interpolating joint angles, which would curve the path). Every command is checked
// against the arm's real limits first and REFUSED if it cannot be done, and the allowed range is
// reported back so the UI can show it.
//
// Never touches LEDC/GPIO itself; it only calls ServoMotorDriver. Time is passed in, so it
// can be tested on a PC.

enum class ArmJoint : uint8_t { BASE = 0, SHOULDER = 1, ELBOW = 2 };

enum class ArmStatus : uint8_t
{
    OK = 0,
    NOT_INITIALIZED,
    GEOMETRY_NOT_CONFIGURED,   // ArmParams::GEOMETRY_CONFIRMED is still false
    OUT_OF_REACH,              // farther than the arm can stretch
    TOO_CLOSE,                 // closer than the arm can fold
    JOINT_LIMIT,               // the needed angles violate a joint limit
    BAD_INDEX,                 // preset index out of range
    HEIGHT_OUT_OF_RANGE,       // requested height is outside what the arm can do at this reach (or below ground)
    REACH_OUT_OF_RANGE,        // requested reach is outside what the arm can do at this height (or too close to the base)
    PATH_BLOCKED,              // the straight line between start and target leaves the workspace
    BASE_ROTATING              // shoulder/elbow are locked while the base is turning
};

// Allowed range on one axis, in mm. valid == false means "no range could be computed".
struct AxisRange
{
    float minMm = 0.0f;
    float maxMm = 0.0f;
    bool  valid = false;
};

// Feedback for the CURRENT pose: where the grasp point is, and how far it can still go
// without changing the other coordinate.
struct ArmEnvelope
{
    ArmStatus status        = ArmStatus::NOT_INITIALIZED;
    float     reachMm       = 0.0f;
    float     heightMm      = 0.0f;
    AxisRange heightAtThisReach;     // vertical limits while keeping the current horizontal position
    AxisRange reachAtThisHeight;     // horizontal limits while keeping the current height
};
const char* armStatusName(ArmStatus s);

// Builds the ServoConfig for one joint from ArmParams:  ServoMotorDriver base(makeArmServoConfig(cfg.joints[0]));
inline ServoConfig makeArmServoConfig(const ArmParams::ArmJointParams& j)
{
    ServoConfig c;
    c.pin         = j.pin;
    c.minPulseUs  = j.minPulseUs;
    c.maxPulseUs  = j.maxPulseUs;
    c.minAngleDeg = j.servoMinAngleDeg;
    c.maxAngleDeg = j.servoMaxAngleDeg;
    return c;
}

class ArmControl
{
    private:
        ServoMotorDriver*     servo[3];
        ArmParams::ArmConfig  cfg;
        float    current[3] = {0, 0, 0};   // last commanded joint angle (joint space)
        float    target[3]  = {0, 0, 0};
        float    speed[3]   = {0, 0, 0};   // deg/s used on the way to target
        uint32_t lastUpdateMs = 0;
        bool     firstUpdate  = true;
        bool     initialized  = false;
        char     cfgErr[128]  = {0};

        // ---- soft start: first pulses are sent one joint at a time, from update() ------------
        bool     started[3]   = {false, false, false};
        bool     bootClockSet = false;
        // Boot move to stow is SEQUENTIAL: the elbow moves first; the shoulder starts only when the elbow has arrived.
        bool     bootShoulderPending = false;
        float    bootShoulderGoal    = 0.0f;
        float    bootShoulderSpeed   = 0.0f;
        uint32_t bootStartMs  = 0;
        static constexpr size_t BOOT_ORDER[3] = {2, 1, 0};   // ELBOW first, then shoulder, then base

        // ---- phased single-servo scheduling (never run two joint servos simultaneously on joint moves) ----
        int8_t   activeJoint         = -1;      // -1 = idle, 0 = BASE, 1 = SHOULDER, 2 = ELBOW
        bool     phaseWaitActive     = false;
        uint32_t phaseWaitUntilMs    = 0;
        bool     baseDisablePending  = false;   // power down Base PWM after settling (0 gravity load)
        uint32_t baseDisableAtMs     = 0;

        // ---- safe base rotation ----------------------------------------------------------
        enum class RotationPhase : uint8_t { IDLE, WAIT_ARM, ROTATING };
        RotationPhase        rotation  = RotationPhase::IDLE;
        float                baseGoal  = 0.0f;
        ArmParams::ArmAngles rotatePose{};            // rotateAngles clamped to the joint limits

        // ---- straight-line (Cartesian) move, runs on shoulder + elbow -----------------------
        struct CartesianMove
        {
            bool  active   = false;
            bool  elbowUp  = true;     // IK branch is fixed for the whole move (no flipping mid-path)
            float r0 = 0, h0 = 0, r1 = 0, h1 = 0;
            float length   = 1.0f;     // mm
            float progress = 0.0f;     // 0..1
            float speed    = 0.0f;     // mm/s
        };
        CartesianMove cart;

        static constexpr size_t idx(ArmJoint j) { return static_cast<size_t>(j); }

        float servoAngleFor(size_t i, float jointDeg) const;
        float clampJoint(size_t i, float deg) const;
        float maxSpeed(size_t i) const;
        void  setTarget(size_t i, float deg, float degPerSec);

        // shoulder/elbow motion bookkeeping
        ArmStatus armMotionAllowed() const;        // NOT_INITIALIZED / BASE_ROTATING / OK (changes nothing)
        void      beginArmMotion();                // call when a new shoulder/elbow command is accepted
        void      cancelCartesian();               // hold shoulder/elbow where they are
        void      moveShoulderElbowRaw(float shoulderDeg, float elbowDeg);
        bool      armAtRotatePose() const;

        // kinematics for ONE elbow branch (used by all straight-line moves and the limit search)
        ArmStatus ikBranch(float reachMm, float heightMm, bool elbowUp, ArmParams::ArmAngles& out) const;
        bool      currentBranchUp() const;
        ArmStatus checkLine(float r0, float h0, float r1, float h1, bool elbowUp, ArmParams::ArmAngles& endAngles) const;
        ArmStatus startCartesian(float r1, float h1, float speedMmPerSec);
        ArmStatus cartesianReady() const;          // + geometry confirmed
        void      cartesianStep(float dt);

    public:
        ArmControl(ServoMotorDriver& base, ServoMotorDriver& shoulder, ServoMotorDriver& elbow,
                   const ArmParams::ArmConfig& config = ArmParams::defaultConfig());

        // Inits the servo drivers. NO pulse is sent here. The joints are assumed to be at
        // bootAngles; update() sends their first pulses one after the other (bootStaggerMs apart)
        // and then moves shoulder+elbow slowly (bootSpeedDegPerSec) to stowAngles.
        // Hobby servos have no feedback: if the arm is not at bootAngles at power-up, the first
        // pulse makes it jump there once. Returns false if any servo failed to init.
        bool init();

        // Call every loop with the current time in ms.
        void update(uint32_t nowMs);
        // Keeps the dt clock synced when an external coordinator (e.g. Gripper active) holds arm stepping.
        void syncClock(uint32_t nowMs) { lastUpdateMs = nowMs; firstUpdate = false; }

        // ---- Angles (work without confirmed geometry) ------------------------------------
        // Returns OK, NOT_INITIALIZED or BASE_ROTATING (shoulder/elbow refused while the base turns).
        ArmStatus moveJointTo(ArmJoint joint, float angleDeg);              // BASE goes through moveBaseTo()
        ArmStatus moveShoulderElbowTo(float shoulderDeg, float elbowDeg);   // both, arriving together
        ArmStatus stow();                                                   // shoulder + elbow only
        ArmStatus carry();                                                  // shoulder + elbow only
        ArmStatus rotatePos();                                              // shoulder + elbow only

        // ---- Safe base rotation ----------------------------------------------------------
        // Drives shoulder+elbow to rotatePos first (if they are not already there), waits until
        // they have arrived, THEN turns the base. Re-sending a new angle while turning retargets it.
        // A new shoulder/elbow command while still waiting cancels the pending rotation.
        ArmStatus moveBaseTo(float angleDeg);

        // ---- Reach / height (needs confirmed geometry) -------------------------------------
        // Inverse kinematics: preferred elbow solution first, then the other.
        // Nothing moves unless the status is OK. Base is not affected.
        ArmStatus solveIK(float reachMm, float heightMm, ArmParams::ArmAngles& out) const;
        void      forwardKinematics(float shoulderDeg, float elbowDeg, float& reachMm, float& heightMm) const;
        ArmStatus moveToReachHeight(float reachMm, float heightMm);
        ArmStatus moveToPreset(size_t presetIndex);

        // ---- Straight-line moves (need confirmed geometry) ---------------------------------
        // moveVertical : height changes, horizontal position (reach) is held.
        // moveHorizontal: reach changes, height is held.
        // moveLinearTo : any straight line to (reach, height).
        // On refusal nothing moves. 'allowed' (optional) always receives the range that WOULD be
        // accepted on the commanded axis, so the UI can show it. speed 0 = default tip speed.
        ArmStatus moveVertical  (float heightMm, AxisRange* allowed = nullptr, float speedMmPerSec = 0.0f);
        ArmStatus moveHorizontal(float reachMm,  AxisRange* allowed = nullptr, float speedMmPerSec = 0.0f);
        ArmStatus moveLinearTo  (float reachMm, float heightMm, float speedMmPerSec = 0.0f);

        // ---- Limit feedback --------------------------------------------------------------
        // Vertical range available at a given reach / horizontal range available at a given
        // height, for the arm's current elbow configuration, around the current pose.
        // Includes joint limits, link lengths, ground clearance and minimum reach.
        AxisRange heightLimitsAtReach(float reachMm) const;
        AxisRange reachLimitsAtHeight(float heightMm) const;
        ArmEnvelope envelope() const;       // both ranges for where the arm is right now

        size_t      presetCount() const { return cfg.presetCount; }
        const char* presetName(size_t i) const { return i < cfg.presetCount ? cfg.presets[i].name : nullptr; }

        // ---- Stop / power --------------------------------------------------------------
        void stop();        // all joints hold where they are
        void disable();     // servos go limp (arm will drop under gravity!)
        void enable();      // resume holding the last commanded pose

        // ---- State -----------------------------------------------------------------------
        bool  isMoving() const { return isMoving(ArmJoint::BASE) || isMoving(ArmJoint::SHOULDER) || isMoving(ArmJoint::ELBOW); }
        bool  isMoving(ArmJoint j) const { return current[idx(j)] != target[idx(j)]; }
        bool  isRotating()         const { return rotation == RotationPhase::ROTATING; }   // base is turning
        bool  isRotationPending()  const { return rotation == RotationPhase::WAIT_ARM; }   // arm moving to rotatePos first
        bool  isCartesianMoving()  const { return cart.active; }
        bool  armArrived() const { return !isMoving(ArmJoint::SHOULDER) && !isMoving(ArmJoint::ELBOW); }  // preset done

        float jointAngle(ArmJoint j)  const { return current[idx(j)]; }
        float targetAngle(ArmJoint j) const { return target[idx(j)]; }
        float reachMm()  const;
        float heightMm() const;

        bool  isInitialized()     const { return initialized; }
        // Checks that every joint limit, zero offset and pose maps INSIDE the servo's span and pulse range.
        // init() calls it first and refuses to start on error. Returns false and fills configError().
        bool        validateConfig();
        const char* configError() const { return cfgErr[0] ? cfgErr : nullptr; }
        bool  bootPulsesSent()    const { return started[0] && started[1] && started[2]; }   // all first pulses are out
        bool  bootMoveDone()      const { return bootPulsesSent() && !bootShoulderPending && armArrived(); }
        bool  geometryConfirmed() const { return cfg.geometry.confirmed; }
        const ArmParams::ArmConfig& config() const { return cfg; }
};
