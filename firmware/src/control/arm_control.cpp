#include "arm_control.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr float PI_F          = 3.14159265358979f;
    constexpr float DEG2RAD       = PI_F / 180.0f;
    constexpr float RAD2DEG       = 180.0f / PI_F;
    constexpr float JOINT_EPS_DEG = 0.05f;   // tolerance when checking joint limits
    constexpr float MOVE_EPS      = 0.01f;   // "already there" threshold (deg)
    constexpr float MIN_SPEED     = 1.0f;    // guards against divide-by-zero from bad params
    constexpr float MAX_DT_SEC    = 0.1f;    // a stalled loop must never become one big jump
}

const char* armStatusName(ArmStatus s)
{
    switch (s)
    {
        case ArmStatus::OK:                      return "OK";
        case ArmStatus::NOT_INITIALIZED:         return "NOT_INITIALIZED";
        case ArmStatus::GEOMETRY_NOT_CONFIGURED: return "GEOMETRY_NOT_CONFIGURED";
        case ArmStatus::OUT_OF_REACH:            return "OUT_OF_REACH";
        case ArmStatus::TOO_CLOSE:               return "TOO_CLOSE";
        case ArmStatus::JOINT_LIMIT:             return "JOINT_LIMIT";
        case ArmStatus::BAD_INDEX:               return "BAD_INDEX";
    }
    return "?";
}

// ====================================================================================
//  Construction / init
// ====================================================================================
ArmControl::ArmControl(ServoMotorDriver& base, ServoMotorDriver& shoulder, ServoMotorDriver& elbow,
                       const ArmParams::ArmConfig& config)
    : cfg(config)
{
    servo[0] = &base;
    servo[1] = &shoulder;
    servo[2] = &elbow;
}

bool ArmControl::init()
{
    bool ok = true;
    for (size_t i = 0; i < 3; ++i)
    {
        ok = servo[i]->init() && ok;

        // Backstop: also enforce the joint limits inside the servo driver (in servo space).
        const float a = servoAngleFor(i, cfg.joints[i].minDeg);
        const float b = servoAngleFor(i, cfg.joints[i].maxDeg);
        servo[i]->setAngleLimits(std::min(a, b), std::max(a, b));
    }
    if (!ok) return false;

    current[0] = clampJoint(0, cfg.baseStartDeg);
    current[1] = clampJoint(1, cfg.stowAngles.shoulderDeg);
    current[2] = clampJoint(2, cfg.stowAngles.elbowDeg);
    for (size_t i = 0; i < 3; ++i)
    {
        target[i] = current[i];
        speed[i]  = maxSpeed(i);
        servo[i]->setAngle(servoAngleFor(i, current[i]));
    }

    firstUpdate = true;
    initialized = true;
    return true;
}

// ====================================================================================
//  Helpers
// ====================================================================================
float ArmControl::servoAngleFor(size_t i, float jointDeg) const
{
    return cfg.joints[i].servoZeroDeg + static_cast<float>(cfg.joints[i].direction) * jointDeg;
}

float ArmControl::clampJoint(size_t i, float deg) const
{
    return std::clamp(deg, cfg.joints[i].minDeg, cfg.joints[i].maxDeg);
}

float ArmControl::maxSpeed(size_t i) const
{
    return std::max(cfg.joints[i].maxSpeedDegPerSec, MIN_SPEED);
}

void ArmControl::setTarget(size_t i, float deg, float degPerSec)
{
    target[i] = clampJoint(i, deg);
    speed[i]  = std::clamp(degPerSec, MIN_SPEED, maxSpeed(i));
}

// ====================================================================================
//  update(): every joint steps toward its own target at its own speed
// ====================================================================================
void ArmControl::update(uint32_t nowMs)
{
    const float dt = firstUpdate ? 0.0f
                                 : std::min(static_cast<float>(nowMs - lastUpdateMs) / 1000.0f, MAX_DT_SEC);
    firstUpdate  = false;
    lastUpdateMs = nowMs;

    if (!initialized) return;

    for (size_t i = 0; i < 3; ++i)
    {
        const float diff = target[i] - current[i];
        if (diff == 0.0f) continue;

        const float step = speed[i] * dt;
        current[i] = (std::fabs(diff) <= step) ? target[i] : current[i] + std::copysign(step, diff);
        servo[i]->setAngle(servoAngleFor(i, current[i]));
    }
}

// ====================================================================================
//  Angle commands
// ====================================================================================
void ArmControl::moveJointTo(ArmJoint joint, float angleDeg)
{
    if (!initialized) return;
    const size_t i = idx(joint);
    setTarget(i, angleDeg, maxSpeed(i));            // only this joint is touched
}

void ArmControl::moveShoulderElbowTo(float shoulderDeg, float elbowDeg)
{
    if (!initialized) return;

    const float to[2] = { clampJoint(1, shoulderDeg), clampJoint(2, elbowDeg) };

    // Slowest joint decides the duration; the other is slowed so both arrive together.
    float T = 0.0f;
    for (size_t k = 0; k < 2; ++k)
        T = std::max(T, std::fabs(to[k] - current[k + 1]) / maxSpeed(k + 1));

    for (size_t k = 0; k < 2; ++k)
    {
        const size_t i = k + 1;
        const float  v = (T > MOVE_EPS) ? std::fabs(to[k] - current[i]) / T : maxSpeed(i);
        setTarget(i, to[k], v);
    }
}

void ArmControl::stow()  { moveShoulderElbowTo(cfg.stowAngles.shoulderDeg,  cfg.stowAngles.elbowDeg);  }
void ArmControl::carry() { moveShoulderElbowTo(cfg.carryAngles.shoulderDeg, cfg.carryAngles.elbowDeg); }

// ====================================================================================
//  Kinematics: planar 2-link arm in the vertical plane (base yaw is separate)
//    th1 = shoulder elevation,  th2 = elbow angle relative to the upper arm (CCW +)
//    elbow "bend" (our joint angle) = -th2, so elbow-up has a positive bend.
// ====================================================================================
void ArmControl::forwardKinematics(float shoulderDeg, float elbowDeg, float& reach, float& height) const
{
    const auto& g = cfg.geometry;
    const float th1 = shoulderDeg * DEG2RAD;
    const float th2 = -elbowDeg   * DEG2RAD;

    reach  = g.shoulderRadialOffsetMm + g.upperArmLengthMm * std::cos(th1) + g.forearmLengthMm * std::cos(th1 + th2);
    height = g.shoulderHeightMm       + g.upperArmLengthMm * std::sin(th1) + g.forearmLengthMm * std::sin(th1 + th2);
}

float ArmControl::reachMm()  const { float r, h; forwardKinematics(current[1], current[2], r, h); return r; }
float ArmControl::heightMm() const { float r, h; forwardKinematics(current[1], current[2], r, h); return h; }

ArmStatus ArmControl::solveIK(float reachMm, float heightMm, ArmParams::ArmAngles& out) const
{
    const auto& g = cfg.geometry;
    if (!g.confirmed || g.upperArmLengthMm <= 0.0f || g.forearmLengthMm <= 0.0f)
        return ArmStatus::GEOMETRY_NOT_CONFIGURED;

    const float L1 = g.upperArmLengthMm;
    const float L2 = g.forearmLengthMm;
    const float pr = reachMm  - g.shoulderRadialOffsetMm;    // relative to the shoulder axis
    const float pz = heightMm - g.shoulderHeightMm;

    float c = (pr * pr + pz * pz - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    if (c >  1.0f + 1e-4f) return ArmStatus::OUT_OF_REACH;
    if (c < -1.0f - 1e-4f) return ArmStatus::TOO_CLOSE;
    c = std::clamp(c, -1.0f, 1.0f);

    // Try the preferred elbow configuration first, then the other one.
    const bool order[2] = { g.preferElbowUp, !g.preferElbowUp };
    ArmStatus firstFailure = ArmStatus::OK;

    for (int k = 0; k < 2; ++k)
    {
        const float th2 = std::acos(c) * (order[k] ? -1.0f : 1.0f);
        const float th1 = std::atan2(pz, pr) - std::atan2(L2 * std::sin(th2), L1 + L2 * std::cos(th2));
        const float sh  =  th1 * RAD2DEG;
        const float el  = -th2 * RAD2DEG;

        const auto& js = cfg.joints[1];
        const auto& je = cfg.joints[2];
        if (sh >= js.minDeg - JOINT_EPS_DEG && sh <= js.maxDeg + JOINT_EPS_DEG &&
            el >= je.minDeg - JOINT_EPS_DEG && el <= je.maxDeg + JOINT_EPS_DEG)
        {
            out = { sh, el };
            return ArmStatus::OK;
        }
        if (k == 0) firstFailure = ArmStatus::JOINT_LIMIT;
    }
    return firstFailure;
}

ArmStatus ArmControl::moveToReachHeight(float reachMm, float heightMm)
{
    if (!initialized) return ArmStatus::NOT_INITIALIZED;

    ArmParams::ArmAngles a;
    const ArmStatus st = solveIK(reachMm, heightMm, a);
    if (st != ArmStatus::OK) return st;             // nothing changes on failure

    moveShoulderElbowTo(a.shoulderDeg, a.elbowDeg);
    return ArmStatus::OK;
}

ArmStatus ArmControl::moveToPreset(size_t presetIndex)
{
    if (presetIndex >= cfg.presetCount) return ArmStatus::BAD_INDEX;
    return moveToReachHeight(cfg.presets[presetIndex].reachMm, cfg.presets[presetIndex].heightMm);
}

// ====================================================================================
//  Stop / power
// ====================================================================================
void ArmControl::stop()
{
    for (size_t i = 0; i < 3; ++i) target[i] = current[i];
}

void ArmControl::disable()
{
    stop();
    for (size_t i = 0; i < 3; ++i) servo[i]->disable();
}

void ArmControl::enable()
{
    for (size_t i = 0; i < 3; ++i) servo[i]->enable();
}
