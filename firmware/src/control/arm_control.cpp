#include "arm_control.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr float PI_F          = 3.14159265358979f;
    constexpr float DEG2RAD       = PI_F / 180.0f;
    constexpr float RAD2DEG       = 180.0f / PI_F;
    constexpr float JOINT_EPS_DEG = 0.05f;   // tolerance when checking joint limits
    constexpr float MOVE_EPS      = 0.01f;   // "already there" threshold (deg)
    constexpr float MIN_SPEED     = 1.0f;    // guards against divide-by-zero from bad params
    constexpr float MAX_DT_SEC    = 0.1f;    // a stalled loop must never become one big jump

    constexpr float ROTATE_POSE_TOL_DEG = 1.0f;   // "arm is in rotatePos" tolerance
    constexpr float LIMIT_MARGIN_MM     = 2.0f;   // stay this far inside a limit (full extension is a singularity)
    constexpr float SCAN_STEP_MM        = 4.0f;   // coarse step of the limit search, edges are then refined by bisection
    constexpr int   BISECT_ITERATIONS   = 24;
    constexpr float PATH_SAMPLE_MM      = 3.0f;   // spacing of the pre-flight check along a straight line
    constexpr int   PATH_MAX_SAMPLES    = 400;
    constexpr float PATH_MAX_JUMP_DEG   = 20.0f;  // bigger joint jump between samples = path crosses a singularity
    constexpr float RANGE_EPS_MM        = 0.01f;
    constexpr float CART_MIN_LENGTH_MM  = 0.05f;
    constexpr float DEFAULT_CART_SPEED  = 50.0f;  // used only if the config value is <= 0

    // Finds the contiguous interval [outLo, outHi] around 'ref' where ok(x) is true, searching within [lo, hi].
    // The seed is the feasible sample nearest to ref, the edges are refined by bisection.
    template <typename F>
    bool findInterval(F ok, float lo, float hi, float ref, float& outLo, float& outHi)
    {
        if (hi < lo) return false;
        ref = std::clamp(ref, lo, hi);

        float seed = 0.0f;
        bool  found = false;
        if (ok(ref)) { seed = ref; found = true; }
        for (float d = SCAN_STEP_MM; !found && d <= (hi - lo) + SCAN_STEP_MM; d += SCAN_STEP_MM)
        {
            if (ref + d <= hi && ok(ref + d)) { seed = ref + d; found = true; }
            else if (ref - d >= lo && ok(ref - d)) { seed = ref - d; found = true; }
        }
        if (!found) return false;

        // upward edge
        float good = seed;
        outHi = hi;
        while (good < hi)
        {
            const float x = std::min(good + SCAN_STEP_MM, hi);
            if (ok(x)) { good = x; if (good >= hi) outHi = hi; continue; }
            float g = good, b = x;
            for (int i = 0; i < BISECT_ITERATIONS; ++i) { const float m = 0.5f * (g + b); if (ok(m)) g = m; else b = m; }
            outHi = g;
            break;
        }

        // downward edge
        good  = seed;
        outLo = lo;
        while (good > lo)
        {
            const float x = std::max(good - SCAN_STEP_MM, lo);
            if (ok(x)) { good = x; if (good <= lo) outLo = lo; continue; }
            float g = good, b = x;
            for (int i = 0; i < BISECT_ITERATIONS; ++i) { const float m = 0.5f * (g + b); if (ok(m)) g = m; else b = m; }
            outLo = g;
            break;
        }
        return true;
    }

    // findInterval + safety margin (never reported/used right at the mathematical edge).
    template <typename F>
    AxisRange computeRange(F ok, float lo, float hi, float ref)
    {
        AxisRange r;
        float a, b;
        if (!findInterval(ok, lo, hi, ref, a, b)) return r;
        const float margin = std::min(LIMIT_MARGIN_MM, 0.5f * (b - a));
        r.minMm = a + margin;
        r.maxMm = b - margin;
        r.valid = true;
        return r;
    }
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
        case ArmStatus::HEIGHT_OUT_OF_RANGE:     return "HEIGHT_OUT_OF_RANGE";
        case ArmStatus::REACH_OUT_OF_RANGE:      return "REACH_OUT_OF_RANGE";
        case ArmStatus::PATH_BLOCKED:            return "PATH_BLOCKED";
        case ArmStatus::BASE_ROTATING:           return "BASE_ROTATING";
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

    rotatePose.shoulderDeg = clampJoint(1, cfg.rotateAngles.shoulderDeg);
    rotatePose.elbowDeg    = clampJoint(2, cfg.rotateAngles.elbowDeg);
}

bool ArmControl::validateConfig()
{
    static const char* const NAME[3] = { "BASE", "SHOULDER", "ELBOW" };
    cfgErr[0] = 0;
    auto fail = [&](const char* fmt, const char* n, float a, float b, float c) { std::snprintf(cfgErr, sizeof cfgErr, fmt, n, a, b, c); return false; };

    for (size_t i = 0; i < 3; ++i)
    {
        const ArmParams::ArmJointParams& j = cfg.joints[i];
        const char* n = NAME[i];
        if (j.direction != 1 && j.direction != -1)                      return fail("%s: direction must be +1 or -1 (%.0f %.0f %.0f)", n, j.direction, 0, 0);
        if (!(j.servoMaxAngleDeg > j.servoMinAngleDeg))                 return fail("%s: servo span is empty (%.0f..%.0f)%.0s", n, j.servoMinAngleDeg, j.servoMaxAngleDeg, 0);
        if (!(j.minPulseUs < j.maxPulseUs) || j.minPulseUs < 400 || j.maxPulseUs > 2600)
                                                                        return fail("%s: pulse range %.0f..%.0f us is invalid (allowed 400..2600)%.0s", n, j.minPulseUs, j.maxPulseUs, 0);
        if (!(j.gearRatio > 0.0f))                                      return fail("%s: gear ratio must be > 0 (%.2f)%.0s%.0s", n, j.gearRatio, 0, 0);
        if (!(j.maxDeg > j.minDeg))                                     return fail("%s: joint range is empty (%.0f..%.0f)%.0s", n, j.minDeg, j.maxDeg, 0);
        const float travel = (j.servoMaxAngleDeg - j.servoMinAngleDeg) / j.gearRatio;
        if ((j.maxDeg - j.minDeg) > travel + 0.001f)
                                                                        return fail("%s: gear ratio %.1f allows only %.0f deg of joint travel, the range is %.0f deg", n, j.gearRatio, travel, j.maxDeg - j.minDeg);
        const float a = servoAngleFor(i, j.minDeg), b = servoAngleFor(i, j.maxDeg);
        const float lo = std::min(a, b), hi = std::max(a, b);
        if (lo < j.servoMinAngleDeg || hi > j.servoMaxAngleDeg)
                                                                        return fail("%s: joint range maps to servo %.1f..%.1f deg, outside the servo span %.0f..", n, lo, hi, j.servoMinAngleDeg);
    }
    auto poseOk = [&](const char* what, float sh, float el)
    {
        if (sh < cfg.joints[1].minDeg || sh > cfg.joints[1].maxDeg) { std::snprintf(cfgErr, sizeof cfgErr, "%s: shoulder %.0f is outside the joint limits %.0f..%.0f", what, sh, cfg.joints[1].minDeg, cfg.joints[1].maxDeg); return false; }
        if (el < cfg.joints[2].minDeg || el > cfg.joints[2].maxDeg) { std::snprintf(cfgErr, sizeof cfgErr, "%s: elbow %.0f is outside the joint limits %.0f..%.0f",    what, el, cfg.joints[2].minDeg, cfg.joints[2].maxDeg); return false; }
        return true;
    };
    if (!poseOk("BOOT pose",   cfg.bootAngles.shoulderDeg,   cfg.bootAngles.elbowDeg))   return false;
    if (!poseOk("STOW pose",   cfg.stowAngles.shoulderDeg,   cfg.stowAngles.elbowDeg))   return false;
    if (!poseOk("CARRY pose",  cfg.carryAngles.shoulderDeg,  cfg.carryAngles.elbowDeg))  return false;
    if (!poseOk("ROTATE pose", cfg.rotateAngles.shoulderDeg, cfg.rotateAngles.elbowDeg)) return false;
    // Safe boot zone: the very first pulse of every joint must keep a margin from the servo's ends.
    {
        const float jointAtBoot[3] = { cfg.baseStartDeg, cfg.bootAngles.shoulderDeg, cfg.bootAngles.elbowDeg };
        for (size_t i = 0; i < 3; ++i)
        {
            const float sv = servoAngleFor(i, jointAtBoot[i]);
            const float lo = cfg.joints[i].servoMinAngleDeg + cfg.bootServoMarginDeg;
            const float hi = cfg.joints[i].servoMaxAngleDeg - cfg.bootServoMarginDeg;
            if (sv < lo || sv > hi)
            { std::snprintf(cfgErr, sizeof cfgErr, "%s: BOOT pose maps to servo %.0f deg, inside the %.0f deg end margin (allowed %.0f..%.0f)", NAME[i], sv, cfg.bootServoMarginDeg, lo, hi); return false; }
        }
    }
    if (cfg.baseStartDeg < cfg.joints[0].minDeg || cfg.baseStartDeg > cfg.joints[0].maxDeg)
    { std::snprintf(cfgErr, sizeof cfgErr, "BASE start %.0f is outside the joint limits %.0f..%.0f", cfg.baseStartDeg, cfg.joints[0].minDeg, cfg.joints[0].maxDeg); return false; }
    return true;
}

bool ArmControl::init()
{
    if (!validateConfig()) return false;      // never send a pulse with an impossible configuration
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

    // Assumed pose at power-up (where the arm rests when switched off) ...
    current[0] = clampJoint(0, cfg.baseStartDeg);
    current[1] = clampJoint(1, cfg.bootAngles.shoulderDeg);
    current[2] = clampJoint(2, cfg.bootAngles.elbowDeg);
    for (size_t i = 0; i < 3; ++i) { target[i] = current[i]; speed[i] = maxSpeed(i); started[i] = false; }
    bootClockSet = false;

    // ... and a slow SEQUENTIAL move from there to stow: the elbow first, the shoulder only after the elbow has arrived.
    const float stow[2] = { clampJoint(1, cfg.stowAngles.shoulderDeg), clampJoint(2, cfg.stowAngles.elbowDeg) };
    const float vBoot   = std::clamp(cfg.bootSpeedDegPerSec, MIN_SPEED, std::min(maxSpeed(1), maxSpeed(2)));
    target[2] = stow[1];  speed[2] = vBoot;                     // elbow starts moving as soon as its first pulse is out
    bootShoulderPending = std::fabs(stow[0] - current[1]) > MOVE_EPS;
    bootShoulderGoal    = stow[0];
    bootShoulderSpeed   = vBoot;                                // shoulder holds still (target = current) until released in update()

    rotation    = RotationPhase::IDLE;
    cart        = CartesianMove{};
    activeJoint = -1;
    phaseWaitActive = false;
    phaseWaitUntilMs = 0;
    baseDisablePending = false;
    baseDisableAtMs = 0;
    firstUpdate = true;
    initialized = true;
    return true;
}

// ====================================================================================
//  Helpers
// ====================================================================================
float ArmControl::servoAngleFor(size_t i, float jointDeg) const
{
    return cfg.joints[i].servoZeroDeg + static_cast<float>(cfg.joints[i].direction) * cfg.joints[i].gearRatio * jointDeg;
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
    bootShoulderPending = false;        // any command cancels the rest of the boot move
    target[i] = clampJoint(i, deg);
    speed[i]  = std::clamp(degPerSec, MIN_SPEED, maxSpeed(i));
}

// ---- shoulder/elbow motion bookkeeping ----------------------------------------------
ArmStatus ArmControl::armMotionAllowed() const
{
    if (!initialized) return ArmStatus::NOT_INITIALIZED;
    if (rotation == RotationPhase::ROTATING) return ArmStatus::BASE_ROTATING;   // arm is locked in rotatePos
    return ArmStatus::OK;
}

void ArmControl::beginArmMotion()
{
    // The operator gave a new shoulder/elbow command before the base started turning: that
    // overrides the pending rotation (the base has not moved yet, so there is nothing to undo).
    if (rotation == RotationPhase::WAIT_ARM) rotation = RotationPhase::IDLE;
}

void ArmControl::cancelCartesian()
{
    if (!cart.active) return;
    cart.active = false;
    target[1] = current[1];      // hold where the straight line had got to
    target[2] = current[2];
}

bool ArmControl::armAtRotatePose() const
{
    if (cart.active) return false;
    if (current[1] != target[1] || current[2] != target[2]) return false;
    return std::fabs(current[1] - rotatePose.shoulderDeg) <= ROTATE_POSE_TOL_DEG &&
           std::fabs(current[2] - rotatePose.elbowDeg)    <= ROTATE_POSE_TOL_DEG;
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

    if (!bootClockSet) { bootStartMs = nowMs; bootClockSet = true; }

    // Soft start: send each joint's FIRST pulse (at its assumed boot pose) one after the other.
    // A joint that has not started yet does not move and receives no pulses.
    for (size_t k = 0; k < 3; ++k)
    {
        const size_t i = BOOT_ORDER[k];
        if (started[i]) continue;
        if (nowMs - bootStartMs < static_cast<uint32_t>(k) * cfg.bootStaggerMs) break;   // later joints wait too
        servo[i]->setAngle(servoAngleFor(i, current[i]));
        started[i] = true;
        if (i == 0)
        {
            baseDisablePending = true;
            baseDisableAtMs    = nowMs + std::max<uint16_t>(cfg.phaseGapMs, 150);
        }
        if (cfg.bootStaggerMs > 0 && cfg.phaseGapMs > 0)
        {
            phaseWaitActive  = true;
            phaseWaitUntilMs = nowMs + cfg.phaseGapMs;
        }
    }

    // Power down non-gravity BASE PWM after settling so idle holding current drops to zero.
    if (baseDisablePending && rotation == RotationPhase::IDLE && activeJoint != 0 &&
        static_cast<int32_t>(nowMs - baseDisableAtMs) >= 0)
    {
        servo[0]->disable();
        baseDisablePending = false;
    }

    if (!bootPulsesSent()) return;   // wait until all boot pulses are staggered out before moving any servo

    if (phaseWaitActive)
    {
        if (static_cast<int32_t>(nowMs - phaseWaitUntilMs) < 0) return;
        phaseWaitActive = false;
    }

    // Sequential boot move: release the shoulder once the elbow has arrived (after phase settle).
    if (bootShoulderPending && started[1] && started[2] && !isMoving(ArmJoint::ELBOW))
    {
        bootShoulderPending = false;
        setTarget(1, bootShoulderGoal, bootShoulderSpeed);
    }

    // Safe rotation: the base is released ONLY once shoulder+elbow sit in rotatePos.
    if (rotation == RotationPhase::WAIT_ARM && armAtRotatePose())
    {
        baseDisablePending = false;
        setTarget(0, baseGoal, maxSpeed(0));
        rotation = RotationPhase::ROTATING;
    }

    if (!cart.active)
    {
        // Strict single-servo phasing: only ONE joint moves at a time, with phaseGapMs settle between joints.
        if (activeJoint >= 0 && current[activeJoint] == target[activeJoint])
        {
            activeJoint = -1;
            if (cfg.phaseGapMs > 0)
            {
                phaseWaitActive  = true;
                phaseWaitUntilMs = nowMs + cfg.phaseGapMs;
                return;
            }
        }

        if (activeJoint < 0)
        {
            if (rotation == RotationPhase::ROTATING && current[0] != target[0])
            {
                activeJoint = 0;
            }
            else if (current[1] != target[1] && current[2] != target[2])
            {
                // Boot stow moves elbow first; normal moves raise shoulder first when going up, else elbow first.
                activeJoint = (!bootShoulderPending && target[1] > current[1]) ? 1 : 2;
            }
            else if (current[2] != target[2])
            {
                activeJoint = 2;
            }
            else if (current[1] != target[1])
            {
                activeJoint = 1;
            }
        }

        if (activeJoint >= 0 && started[activeJoint])
        {
            const size_t i = static_cast<size_t>(activeJoint);
            const float diff = target[i] - current[i];
            const float step = speed[i] * dt;
            current[i] = (std::fabs(diff) <= step) ? target[i] : current[i] + std::copysign(step, diff);
            servo[i]->setAngle(servoAngleFor(i, current[i]));
            if (current[i] == target[i])
            {
                activeJoint = -1;
                const bool morePending = bootShoulderPending ||
                                         (rotation == RotationPhase::WAIT_ARM && armAtRotatePose()) ||
                                         (current[0] != target[0]) || (current[1] != target[1]) || (current[2] != target[2]);
                if (morePending && cfg.phaseGapMs > 0)
                {
                    phaseWaitActive  = true;
                    phaseWaitUntilMs = nowMs + cfg.phaseGapMs;
                }
            }
        }
    }
    else
    {
        cartesianStep(dt);
        if (!cart.active && cfg.phaseGapMs > 0)
        {
            phaseWaitActive  = true;
            phaseWaitUntilMs = nowMs + cfg.phaseGapMs;
        }
    }

    if (rotation == RotationPhase::ROTATING && current[0] == target[0])
    {
        rotation = RotationPhase::IDLE;
        baseDisablePending = true;
        baseDisableAtMs    = nowMs + std::max<uint16_t>(cfg.phaseGapMs, 150);
    }
}

// ====================================================================================
//  Angle commands
// ====================================================================================
ArmStatus ArmControl::moveJointTo(ArmJoint joint, float angleDeg)
{
    if (joint == ArmJoint::BASE) return moveBaseTo(angleDeg);       // never rotate outside rotatePos

    const ArmStatus st = armMotionAllowed();
    if (st != ArmStatus::OK) return st;

    beginArmMotion();
    cancelCartesian();
    const size_t i = idx(joint);
    setTarget(i, angleDeg, maxSpeed(i));            // only this joint is touched
    return ArmStatus::OK;
}

void ArmControl::moveShoulderElbowRaw(float shoulderDeg, float elbowDeg)
{
    cancelCartesian();
    setTarget(1, clampJoint(1, shoulderDeg), maxSpeed(1));
    setTarget(2, clampJoint(2, elbowDeg),    maxSpeed(2));
}

ArmStatus ArmControl::moveShoulderElbowTo(float shoulderDeg, float elbowDeg)
{
    const ArmStatus st = armMotionAllowed();
    if (st != ArmStatus::OK) return st;

    beginArmMotion();
    moveShoulderElbowRaw(shoulderDeg, elbowDeg);
    return ArmStatus::OK;
}

ArmStatus ArmControl::stow()  { return moveShoulderElbowTo(cfg.stowAngles.shoulderDeg,  cfg.stowAngles.elbowDeg);  }
ArmStatus ArmControl::carry() { return moveShoulderElbowTo(cfg.carryAngles.shoulderDeg, cfg.carryAngles.elbowDeg); }

ArmStatus ArmControl::rotatePos()
{
    const ArmStatus st = armMotionAllowed();
    if (st != ArmStatus::OK) return st;

    // Does not cancel a pending base rotation: going to rotatePos is exactly what it is waiting for.
    moveShoulderElbowRaw(rotatePose.shoulderDeg, rotatePose.elbowDeg);
    return ArmStatus::OK;
}

// ====================================================================================
//  Safe base rotation
// ====================================================================================
ArmStatus ArmControl::moveBaseTo(float angleDeg)
{
    if (!initialized) return ArmStatus::NOT_INITIALIZED;

    const float goal = clampJoint(0, angleDeg);

    // Already turning: the arm is locked in rotatePos, so simply retarget.
    if (rotation == RotationPhase::ROTATING)
    {
        baseDisablePending = false;
        setTarget(0, goal, maxSpeed(0));
        return ArmStatus::OK;
    }

    // Nothing to turn: do not drag the arm into rotatePos for nothing.
    if (std::fabs(goal - current[0]) < MOVE_EPS)
    {
        rotation = RotationPhase::IDLE;
        return ArmStatus::OK;
    }

    baseDisablePending = false;
    baseGoal = goal;

    if (armAtRotatePose())
    {
        setTarget(0, goal, maxSpeed(0));
        rotation = RotationPhase::ROTATING;
    }
    else
    {
        moveShoulderElbowRaw(rotatePose.shoulderDeg, rotatePose.elbowDeg);   // base stays put until it arrives
        rotation = RotationPhase::WAIT_ARM;
    }
    return ArmStatus::OK;
}

// ====================================================================================
//  Kinematics: planar 2-link arm in the vertical plane (base yaw is separate)
//    th1 = shoulder elevation (upper arm from horizontal, + up),  phi = forearm angle from horizontal (+ up).
//    elbowAbsolute = true : the elbow joint value IS phi (set only by the elbow servo).
//    elbowAbsolute = false: the elbow joint value is the bend relative to the upper arm, phi = th1 - bend.
//    The tracked point is the wrist pivot; the grasp point = wrist + tool offset (fixed in the world frame,
//    because the gripper always stays horizontal).
// ====================================================================================
void ArmControl::forwardKinematics(float shoulderDeg, float elbowDeg, float& reach, float& height) const
{
    const auto& g = cfg.geometry;
    const float th1 = shoulderDeg * DEG2RAD;
    const float phi = g.elbowAbsolute ? elbowDeg * DEG2RAD : th1 - elbowDeg * DEG2RAD;   // forearm angle from horizontal

    reach  = g.shoulderRadialOffsetMm + g.upperArmLengthMm * std::cos(th1) + g.forearmLengthMm * std::cos(phi) + g.toolOffsetReachMm;
    height = g.shoulderHeightMm       + g.upperArmLengthMm * std::sin(th1) + g.forearmLengthMm * std::sin(phi) + g.toolOffsetHeightMm;
}

float ArmControl::reachMm()  const { float r, h; forwardKinematics(current[1], current[2], r, h); return r; }
float ArmControl::heightMm() const { float r, h; forwardKinematics(current[1], current[2], r, h); return h; }

// One elbow branch only. Also enforces the workspace: minimum reach, ground clearance for the
// grasp point AND for the elbow joint, and the shoulder/elbow joint limits.
ArmStatus ArmControl::ikBranch(float reachMm, float heightMm, bool elbowUp, ArmParams::ArmAngles& out) const
{
    const auto& g = cfg.geometry;
    const float L1 = g.upperArmLengthMm;
    const float L2 = g.forearmLengthMm;
    if (L1 <= 0.0f || L2 <= 0.0f) return ArmStatus::GEOMETRY_NOT_CONFIGURED;

    if (reachMm  < g.minReachMm)  return ArmStatus::REACH_OUT_OF_RANGE;
    if (heightMm < g.minHeightMm) return ArmStatus::HEIGHT_OUT_OF_RANGE;

    const float pr = reachMm  - g.toolOffsetReachMm  - g.shoulderRadialOffsetMm;    // wrist pivot relative to the shoulder axis
    const float pz = heightMm - g.toolOffsetHeightMm - g.shoulderHeightMm;

    float c = (pr * pr + pz * pz - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
    if (c >  1.0f + 1e-4f) return ArmStatus::OUT_OF_REACH;
    if (c < -1.0f - 1e-4f) return ArmStatus::TOO_CLOSE;
    c = std::clamp(c, -1.0f, 1.0f);

    const float th2 = std::acos(c) * (elbowUp ? -1.0f : 1.0f);
    const float th1 = std::atan2(pz, pr) - std::atan2(L2 * std::sin(th2), L1 + L2 * std::cos(th2));
    const float sh  =  th1 * RAD2DEG;
    const float el  = g.elbowAbsolute ? (th1 + th2) * RAD2DEG : -th2 * RAD2DEG;   // forearm angle from horizontal, or bend

    const auto& js = cfg.joints[1];
    const auto& je = cfg.joints[2];
    if (sh < js.minDeg - JOINT_EPS_DEG || sh > js.maxDeg + JOINT_EPS_DEG ||
        el < je.minDeg - JOINT_EPS_DEG || el > je.maxDeg + JOINT_EPS_DEG)
        return ArmStatus::JOINT_LIMIT;

    // the elbow joint must not dig into the ground either
    if (g.shoulderHeightMm + L1 * std::sin(th1) < g.minHeightMm) return ArmStatus::HEIGHT_OUT_OF_RANGE;

    out = { std::clamp(sh, js.minDeg, js.maxDeg), std::clamp(el, je.minDeg, je.maxDeg) };
    return ArmStatus::OK;
}

ArmStatus ArmControl::solveIK(float reachMm, float heightMm, ArmParams::ArmAngles& out) const
{
    const auto& g = cfg.geometry;
    if (!g.confirmed || g.upperArmLengthMm <= 0.0f || g.forearmLengthMm <= 0.0f)
        return ArmStatus::GEOMETRY_NOT_CONFIGURED;

    // Try the preferred elbow configuration first, then the other one.
    const bool order[2] = { g.preferElbowUp, !g.preferElbowUp };
    ArmStatus firstFailure = ArmStatus::OK;

    for (int k = 0; k < 2; ++k)
    {
        const ArmStatus st = ikBranch(reachMm, heightMm, order[k], out);
        if (st == ArmStatus::OK) return ArmStatus::OK;
        if (st == ArmStatus::OUT_OF_REACH || st == ArmStatus::TOO_CLOSE ||
            st == ArmStatus::REACH_OUT_OF_RANGE) return st;      // same for both branches
        if (k == 0) firstFailure = st;
    }
    return firstFailure;
}

ArmStatus ArmControl::moveToReachHeight(float reachMm, float heightMm)
{
    if (!initialized) return ArmStatus::NOT_INITIALIZED;

    ArmParams::ArmAngles a;
    ArmStatus st = solveIK(reachMm, heightMm, a);
    if (st != ArmStatus::OK) return st;             // nothing changes on failure

    st = armMotionAllowed();
    if (st != ArmStatus::OK) return st;

    beginArmMotion();
    moveShoulderElbowRaw(a.shoulderDeg, a.elbowDeg);
    return ArmStatus::OK;
}

ArmStatus ArmControl::moveToPreset(size_t presetIndex)
{
    if (presetIndex >= cfg.presetCount) return ArmStatus::BAD_INDEX;
    return moveToReachHeight(cfg.presets[presetIndex].reachMm, cfg.presets[presetIndex].heightMm);
}

// ====================================================================================
//  Limit feedback
//  Everything is evaluated for ONE elbow branch (the arm's current one), because a straight
//  line must never flip the elbow. The limits are found numerically with the very same IK that
//  executes the move, so the reported range is exactly what a command will be checked against.
// ====================================================================================
bool ArmControl::currentBranchUp() const
{
    const float bend = cfg.geometry.elbowAbsolute ? current[1] - current[2] : current[2];   // + = elbow up
    if (bend >  0.5f) return true;
    if (bend < -0.5f) return false;
    return cfg.geometry.preferElbowUp;               // almost straight: no preference from the pose
}

AxisRange ArmControl::heightLimitsAtReach(float reachMm) const
{
    if (!initialized || !cfg.geometry.confirmed) return AxisRange{};

    const auto& g  = cfg.geometry;
    const bool  up = currentBranchUp();
    float rNow, hNow;
    forwardKinematics(current[1], current[2], rNow, hNow);

    const float span = g.upperArmLengthMm + g.forearmLengthMm;
    const float lo   = std::max(g.minHeightMm, g.shoulderHeightMm - span);
    const float hi   = g.shoulderHeightMm + span;

    auto ok = [&](float z) { ArmParams::ArmAngles a; return ikBranch(reachMm, z, up, a) == ArmStatus::OK; };
    return computeRange(ok, lo, hi, hNow);
}

AxisRange ArmControl::reachLimitsAtHeight(float heightMm) const
{
    if (!initialized || !cfg.geometry.confirmed) return AxisRange{};

    const auto& g  = cfg.geometry;
    const bool  up = currentBranchUp();
    float rNow, hNow;
    forwardKinematics(current[1], current[2], rNow, hNow);

    const float span = g.upperArmLengthMm + g.forearmLengthMm;
    const float lo   = std::max(g.minReachMm, g.shoulderRadialOffsetMm - span);
    const float hi   = g.shoulderRadialOffsetMm + span;

    auto ok = [&](float r) { ArmParams::ArmAngles a; return ikBranch(r, heightMm, up, a) == ArmStatus::OK; };
    return computeRange(ok, lo, hi, rNow);
}

ArmEnvelope ArmControl::envelope() const
{
    ArmEnvelope e;
    if (!initialized)               { e.status = ArmStatus::NOT_INITIALIZED;         return e; }
    forwardKinematics(current[1], current[2], e.reachMm, e.heightMm);
    if (!cfg.geometry.confirmed)    { e.status = ArmStatus::GEOMETRY_NOT_CONFIGURED; return e; }

    e.heightAtThisReach = heightLimitsAtReach(e.reachMm);
    e.reachAtThisHeight = reachLimitsAtHeight(e.heightMm);
    // invalid = the current pose itself is outside the computed workspace (e.g. angle-commanded below ground)
    e.status = (e.heightAtThisReach.valid && e.reachAtThisHeight.valid) ? ArmStatus::OK : ArmStatus::OUT_OF_REACH;
    return e;
}

// ====================================================================================
//  Straight-line (Cartesian) moves
// ====================================================================================
ArmStatus ArmControl::cartesianReady() const
{
    const ArmStatus st = armMotionAllowed();
    if (st != ArmStatus::OK) return st;
    if (!cfg.geometry.confirmed) return ArmStatus::GEOMETRY_NOT_CONFIGURED;
    return ArmStatus::OK;
}

// Checks a straight line with the fixed elbow branch:
//   1. the END point first, so a refusal names the real reason (OUT_OF_REACH, HEIGHT_/REACH_OUT_OF_RANGE, JOINT_LIMIT)
//   2. the START point (the arm must be inside the workspace to begin with)
//   3. every sample in between: any failure there = PATH_BLOCKED, and so is a joint jump (a singularity)
ArmStatus ArmControl::checkLine(float r0, float h0, float r1, float h1, bool elbowUp,
                                ArmParams::ArmAngles& endAngles) const
{
    ArmParams::ArmAngles end;
    ArmStatus st = ikBranch(r1, h1, elbowUp, end);
    if (st != ArmStatus::OK) return st;

    const float len = std::hypot(r1 - r0, h1 - h0);
    const int   n   = std::clamp(static_cast<int>(std::ceil(len / PATH_SAMPLE_MM)), 2, PATH_MAX_SAMPLES);

    ArmParams::ArmAngles prev{};
    for (int i = 0; i <= n; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(n);
        ArmParams::ArmAngles a;
        st = ikBranch(r0 + (r1 - r0) * t, h0 + (h1 - h0) * t, elbowUp, a);
        if (st != ArmStatus::OK) return (i == 0) ? st : ArmStatus::PATH_BLOCKED;

        if (i > 0 && (std::fabs(a.shoulderDeg - prev.shoulderDeg) > PATH_MAX_JUMP_DEG ||
                      std::fabs(a.elbowDeg    - prev.elbowDeg)    > PATH_MAX_JUMP_DEG))
            return ArmStatus::PATH_BLOCKED;
        prev = a;
    }
    endAngles = end;
    return ArmStatus::OK;
}

ArmStatus ArmControl::startCartesian(float r1, float h1, float speedMmPerSec)
{
    float r0, h0;
    forwardKinematics(current[1], current[2], r0, h0);          // always start from where the arm really is
    const bool up = currentBranchUp();

    ArmParams::ArmAngles end;
    const ArmStatus st = checkLine(r0, h0, r1, h1, up, end);
    if (st != ArmStatus::OK) return st;                         // nothing changes on failure

    beginArmMotion();
    cancelCartesian();

    const float len = std::hypot(r1 - r0, h1 - h0);
    if (len < CART_MIN_LENGTH_MM) return ArmStatus::OK;         // already there

    float v = speedMmPerSec > 0.0f ? speedMmPerSec : cfg.cartesianSpeedMmPerSec;
    if (v <= 0.0f) v = DEFAULT_CART_SPEED;

    cart.active   = true;
    cart.elbowUp  = up;
    cart.r0 = r0; cart.h0 = h0; cart.r1 = r1; cart.h1 = h1;
    cart.length   = len;
    cart.progress = 0.0f;
    cart.speed    = v;

    if (activeJoint >= 0)
    {
        activeJoint = -1;
        if (cfg.phaseGapMs > 0)
        {
            phaseWaitActive  = true;
            phaseWaitUntilMs = lastUpdateMs + cfg.phaseGapMs;
        }
    }
    bootShoulderPending = false;
    target[1] = end.shoulderDeg;        // so isMoving()/armArrived() are true until the line is finished
    target[2] = end.elbowDeg;
    return ArmStatus::OK;
}

void ArmControl::cartesianStep(float dt)
{
    if (!cart.active || dt <= 0.0f) return;

    auto pointAt = [&](float s, ArmParams::ArmAngles& a)
    {
        return ikBranch(cart.r0 + (cart.r1 - cart.r0) * s, cart.h0 + (cart.h1 - cart.h0) * s, cart.elbowUp, a);
    };

    float s = std::min(1.0f, cart.progress + cart.speed * dt / cart.length);
    ArmParams::ArmAngles a;
    if (pointAt(s, a) != ArmStatus::OK) { stop(); return; }

    // No joint may exceed its own speed limit: if the line asks for more (near full extension the
    // joints move fast for little tip motion), the tip slows down along the SAME line.
    const float ratio = std::max(std::fabs(a.shoulderDeg - current[1]) / (maxSpeed(1) * dt),
                                 std::fabs(a.elbowDeg    - current[2]) / (maxSpeed(2) * dt));
    if (ratio > 1.0f)
    {
        s = cart.progress + (s - cart.progress) / ratio;
        if (pointAt(s, a) != ArmStatus::OK) { stop(); return; }
    }

    cart.progress = s;
    current[1] = a.shoulderDeg;
    current[2] = a.elbowDeg;

    if (s >= 1.0f - 1e-6f)
    {
        current[1] = target[1];
        current[2] = target[2];
        cart.active = false;
    }
    servo[1]->setAngle(servoAngleFor(1, current[1]));
    servo[2]->setAngle(servoAngleFor(2, current[2]));
}

ArmStatus ArmControl::moveVertical(float heightMm, AxisRange* allowed, float speedMmPerSec)
{
    if (allowed) *allowed = AxisRange{};
    ArmStatus st = cartesianReady();
    if (st != ArmStatus::OK) return st;

    float r, h;
    forwardKinematics(current[1], current[2], r, h);
    const float holdReach = cart.active ? cart.r1 : r;           // no drift while re-commanded mid-move

    const AxisRange range = heightLimitsAtReach(holdReach);
    if (allowed) *allowed = range;
    if (!range.valid) return ArmStatus::OUT_OF_REACH;
    if (heightMm < range.minMm - RANGE_EPS_MM || heightMm > range.maxMm + RANGE_EPS_MM)
        return ArmStatus::HEIGHT_OUT_OF_RANGE;

    return startCartesian(holdReach, heightMm, speedMmPerSec);
}

ArmStatus ArmControl::moveHorizontal(float reachMm, AxisRange* allowed, float speedMmPerSec)
{
    if (allowed) *allowed = AxisRange{};
    ArmStatus st = cartesianReady();
    if (st != ArmStatus::OK) return st;

    float r, h;
    forwardKinematics(current[1], current[2], r, h);
    const float holdHeight = cart.active ? cart.h1 : h;

    const AxisRange range = reachLimitsAtHeight(holdHeight);
    if (allowed) *allowed = range;
    if (!range.valid) return ArmStatus::OUT_OF_REACH;
    if (reachMm < range.minMm - RANGE_EPS_MM || reachMm > range.maxMm + RANGE_EPS_MM)
        return ArmStatus::REACH_OUT_OF_RANGE;

    return startCartesian(reachMm, holdHeight, speedMmPerSec);
}

ArmStatus ArmControl::moveLinearTo(float reachMm, float heightMm, float speedMmPerSec)
{
    const ArmStatus st = cartesianReady();
    if (st != ArmStatus::OK) return st;
    return startCartesian(reachMm, heightMm, speedMmPerSec);     // endpoint + whole path are checked inside
}

// ====================================================================================
//  Stop / power
// ====================================================================================
void ArmControl::stop()
{
    bootShoulderPending = false;
    cart.active = false;
    rotation    = RotationPhase::IDLE;
    activeJoint = -1;
    phaseWaitActive = false;
    phaseWaitUntilMs = 0;
    if (started[0] && servo[0]->isEnabled())
    {
        baseDisablePending = true;
        baseDisableAtMs    = lastUpdateMs + std::max<uint16_t>(cfg.phaseGapMs, 150);
    }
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
