#pragma once
#include <cstddef>
#include <cstdint>
#include "../include/arm_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"

// Arm logic only. Three INDEPENDENT joints, each with its own target and its own speed limit:
//   BASE (z-rotation)  - never touched by presets, stow() or carry()
//   SHOULDER, ELBOW    - move together (arrive at the same time) for presets / reach-height moves
// Setting a new target never restarts or cancels the other joints, so phone sliders can
// re-send values every few ms and a base rotation can run during a preset.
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
    BAD_INDEX                  // preset index out of range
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

        static constexpr size_t idx(ArmJoint j) { return static_cast<size_t>(j); }

        float servoAngleFor(size_t i, float jointDeg) const;
        float clampJoint(size_t i, float deg) const;
        float maxSpeed(size_t i) const;
        void  setTarget(size_t i, float deg, float degPerSec);

    public:
        ArmControl(ServoMotorDriver& base, ServoMotorDriver& shoulder, ServoMotorDriver& elbow,
                   const ArmParams::ArmConfig& config = ArmParams::defaultConfig());

        // Inits the servo drivers and commands base start angle + STOW shoulder/elbow.
        // Hobby servos have no feedback: park the arm in the stow pose before power-up,
        // otherwise it snaps there. Returns false if any servo failed to init.
        bool init();

        // Call every loop with the current time in ms.
        void update(uint32_t nowMs);

        // ---- Angles (work without confirmed geometry) ------------------------------------
        void moveJointTo(ArmJoint joint, float angleDeg);              // one joint (slider / z-rotation)
        void moveShoulderElbowTo(float shoulderDeg, float elbowDeg);   // both, arriving together
        void stow();                                                   // shoulder + elbow only
        void carry();                                                  // shoulder + elbow only

        // ---- Reach / height (needs confirmed geometry) -------------------------------------
        // Inverse kinematics: preferred elbow solution first, then the other.
        // Nothing moves unless the status is OK. Base is not affected.
        ArmStatus solveIK(float reachMm, float heightMm, ArmParams::ArmAngles& out) const;
        void      forwardKinematics(float shoulderDeg, float elbowDeg, float& reachMm, float& heightMm) const;
        ArmStatus moveToReachHeight(float reachMm, float heightMm);
        ArmStatus moveToPreset(size_t presetIndex);

        size_t      presetCount() const { return cfg.presetCount; }
        const char* presetName(size_t i) const { return i < cfg.presetCount ? cfg.presets[i].name : nullptr; }

        // ---- Stop / power --------------------------------------------------------------
        void stop();        // all joints hold where they are
        void disable();     // servos go limp (arm will drop under gravity!)
        void enable();      // resume holding the last commanded pose

        // ---- State -----------------------------------------------------------------------
        bool  isMoving() const { return isMoving(ArmJoint::BASE) || isMoving(ArmJoint::SHOULDER) || isMoving(ArmJoint::ELBOW); }
        bool  isMoving(ArmJoint j) const { return current[idx(j)] != target[idx(j)]; }
        bool  armArrived() const { return !isMoving(ArmJoint::SHOULDER) && !isMoving(ArmJoint::ELBOW); }  // preset done

        float jointAngle(ArmJoint j)  const { return current[idx(j)]; }
        float targetAngle(ArmJoint j) const { return target[idx(j)]; }
        float reachMm()  const;
        float heightMm() const;

        bool  isInitialized()     const { return initialized; }
        bool  geometryConfirmed() const { return cfg.geometry.confirmed; }
        const ArmParams::ArmConfig& config() const { return cfg; }
};
