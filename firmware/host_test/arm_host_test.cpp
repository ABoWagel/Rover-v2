// Runs on your PC, no ESP32 needed. Tests the REAL ArmControl + ServoMotorDriver with a fake LEDC
// and a simulated clock: safe base rotation, straight-line vertical/horizontal motion, limit feedback.
//
//   cd firmware
//   g++ -std=c++17 -Wall -Isrc -Iinclude -Ihost_test/stubs host_test/arm_host_test.cpp src/drivers/servo_motor/servo_motor_driver.cpp src/control/arm_control.cpp -o host_test/arm_run
//   ./host_test/arm_run
#include <cstdio>
#include <cmath>
#include <functional>
#include "arm_params.hpp"
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/arm_control.hpp"

static int passed = 0, failed = 0;
#define CHECK(cond, ...) do { if (cond) { ++passed; } else { ++failed; \
    std::printf("  FAIL (line %d): ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

using namespace ArmParams;

static ArmConfig makeCfg(bool confirmed)
{
    ArmConfig c = defaultConfig();
    c.geometry.confirmed = confirmed;
    c.bootStaggerMs = 0;                 // legacy tests: joints start together, from stow
    c.geometry.elbowAbsolute = false; c.geometry.forearmLengthMm = 250.0f;                     // legacy tests: relative elbow, 250 mm forearm,
    c.geometry.toolOffsetReachMm = 0.0f; c.geometry.toolOffsetHeightMm = 0.0f;                // no tool offset
    c.joints[1] = ArmParams::ArmJointParams{ 21, 500, 2400, 0.0f, 180.0f, -20.0f, 110.0f, 30.0f, +1, 40.0f, 1.0f };   // 1:1 shoulder
    c.joints[2] = ArmParams::ArmJointParams{ 22, 500, 2400, 0.0f, 180.0f,   0.0f, 140.0f, 10.0f, +1, 50.0f, 1.0f };   // elbow = bend 0..140
    c.stowAngles = { 100.0f, 130.0f }; c.carryAngles = { 60.0f, 90.0f }; c.rotateAngles = { 90.0f, 120.0f };
    c.bootAngles = c.stowAngles;
    return c;
}

struct Rig
{
    ArmConfig        cfg;
    ServoMotorDriver b, s, e;
    ArmControl       arm;
    uint32_t         now = 0;

    static ServoConfig mk(const ArmJointParams& j, int ch) { ServoConfig c = makeArmServoConfig(j); c.channel = (int8_t)ch; return c; }

    explicit Rig(bool confirmed = true)
        : cfg(makeCfg(confirmed)),
          b(mk(cfg.joints[0], 5)), s(mk(cfg.joints[1], 6)), e(mk(cfg.joints[2], 7)),
          arm(b, s, e, cfg)
    {
        arm.init();
        arm.update(now);
    }

    void tick() { now += 10; arm.update(now); }

    // Runs until nothing moves (or timeout). Calls 'each' after every tick.
    void run(float maxSec, const std::function<void()>& each = {})
    {
        for (int i = 0; i < (int)(maxSec * 100); ++i)
        {
            tick();
            if (each) each();
            if (!arm.isMoving() && !arm.isRotationPending() && !arm.isRotating()) break;
        }
    }

    bool atRotatePose(float tol = 0.01f) const
    {
        return near(arm.jointAngle(ArmJoint::SHOULDER), cfg.rotateAngles.shoulderDeg, tol) &&
               near(arm.jointAngle(ArmJoint::ELBOW),    cfg.rotateAngles.elbowDeg,    tol);
    }
};

static float reachOf(const Rig& r)  { return r.arm.reachMm();  }
static float heightOf(const Rig& r) { return r.arm.heightMm(); }

// =====================================================================================
static void test_rotation_is_gated()
{
    std::printf("[1] base rotation only in rotatePos\n");
    Rig r;                                     // starts in STOW, base at 0
    CHECK(!r.atRotatePose(), "stow must differ from rotatePos for this test to mean something");

    CHECK(r.arm.moveBaseTo(45.0f) == ArmStatus::OK, "moveBaseTo accepted");
    CHECK(r.arm.isRotationPending() && !r.arm.isRotating(), "must be WAITING for the arm first");

    bool baseMovedBeforeArm = false, baseMovedOutsidePose = false;
    float tArm = -1, tBase = -1;
    r.run(30, [&]{
        const float base = r.arm.jointAngle(ArmJoint::BASE);
        if (tArm  < 0 && r.atRotatePose() && r.arm.armArrived()) tArm  = r.now / 1000.0f;
        if (tBase < 0 && base != 0.0f)                           tBase = r.now / 1000.0f;
        if (base != 0.0f && !(r.atRotatePose() && r.arm.armArrived())) baseMovedOutsidePose = true;
        if (base != 0.0f && tArm < 0) baseMovedBeforeArm = true;
    });
    CHECK(!baseMovedBeforeArm,   "base moved before the arm reached rotatePos");
    CHECK(!baseMovedOutsidePose, "base moved while arm was NOT in rotatePos");
    CHECK(tArm >= 0 && tBase >= tArm, "arm arrives (%.2fs) before base starts (%.2fs)", tArm, tBase);
    CHECK(near(r.arm.jointAngle(ArmJoint::BASE), 45.0f, 0.01f), "base reached 45 (got %.2f)", r.arm.jointAngle(ArmJoint::BASE));
    CHECK(r.atRotatePose(), "arm still in rotatePos at the end");
    CHECK(!r.arm.isRotating() && !r.arm.isRotationPending(), "rotation finished");
}

static void test_arm_locked_while_turning()
{
    std::printf("[2] shoulder/elbow refused while the base is turning\n");
    Rig r;
    r.arm.rotatePos(); r.run(10);
    CHECK(r.atRotatePose(), "in rotatePos");

    CHECK(r.arm.moveBaseTo(60.0f) == ArmStatus::OK, "accepted");
    CHECK(r.arm.isRotating() && !r.arm.isRotationPending(), "already in pose -> rotates immediately, no waiting");
    for (int i = 0; i < 20; ++i) r.tick();
    CHECK(r.arm.isRotating(), "still turning");

    const float sh = r.arm.targetAngle(ArmJoint::SHOULDER), el = r.arm.targetAngle(ArmJoint::ELBOW);
    CHECK(r.arm.moveShoulderElbowTo(10, 10)            == ArmStatus::BASE_ROTATING, "moveShoulderElbowTo refused");
    CHECK(r.arm.moveJointTo(ArmJoint::SHOULDER, 20)    == ArmStatus::BASE_ROTATING, "moveJointTo(shoulder) refused");
    CHECK(r.arm.stow()                                 == ArmStatus::BASE_ROTATING, "stow refused");
    CHECK(r.arm.moveToReachHeight(220, 100)            == ArmStatus::BASE_ROTATING, "reach/height refused");
    CHECK(r.arm.moveVertical(200)                      == ArmStatus::BASE_ROTATING, "moveVertical refused");
    CHECK(r.arm.moveHorizontal(250)                    == ArmStatus::BASE_ROTATING, "moveHorizontal refused");
    CHECK(r.arm.targetAngle(ArmJoint::SHOULDER) == sh && r.arm.targetAngle(ArmJoint::ELBOW) == el, "targets untouched by refused commands");

    CHECK(r.arm.moveBaseTo(-30.0f) == ArmStatus::OK, "retarget while turning is fine");
    r.run(20);
    CHECK(near(r.arm.jointAngle(ArmJoint::BASE), -30.0f, 0.01f), "base reached -30");
    CHECK(r.atRotatePose(), "arm never left rotatePos");
    CHECK(r.arm.carry() == ArmStatus::OK, "arm commands work again after the turn");
}

static void test_no_pointless_arm_motion_and_cancel()
{
    std::printf("[3] no pointless detour / cancel while waiting / stop\n");
    {   // base already at the requested angle: arm must not be dragged to rotatePos
        Rig r;
        const float sh = r.arm.targetAngle(ArmJoint::SHOULDER);
        r.arm.moveBaseTo(0.0f);
        CHECK(!r.arm.isRotationPending() && r.arm.targetAngle(ArmJoint::SHOULDER) == sh, "no detour when base is already there");
    }
    {   // a new arm command while waiting cancels the rotation; base never moves
        Rig r;
        r.arm.moveBaseTo(45.0f);
        for (int i = 0; i < 10; ++i) r.tick();
        CHECK(r.arm.isRotationPending(), "waiting");
        CHECK(r.arm.carry() == ArmStatus::OK, "carry accepted while waiting");
        CHECK(!r.arm.isRotationPending(), "pending rotation cancelled");
        r.run(20);
        CHECK(r.arm.jointAngle(ArmJoint::BASE) == 0.0f, "base never moved");
    }
    {   // stop() during the turn holds the base, then arm commands are accepted
        Rig r;
        r.arm.moveBaseTo(80.0f);
        for (int i = 0; i < 600 && r.arm.jointAngle(ArmJoint::BASE) < 10.0f; ++i) r.tick();
        CHECK(r.arm.isRotating(), "turning");
        r.arm.stop();
        const float b = r.arm.jointAngle(ArmJoint::BASE);
        for (int i = 0; i < 50; ++i) r.tick();
        CHECK(r.arm.jointAngle(ArmJoint::BASE) == b, "base held after stop()");
        CHECK(r.arm.carry() == ArmStatus::OK, "arm commands allowed after stop()");
    }
    {   // moveJointTo(BASE) is safe too
        Rig r;
        r.arm.moveJointTo(ArmJoint::BASE, 30.0f);
        bool bad = false;
        r.run(30, [&]{ if (r.arm.jointAngle(ArmJoint::BASE) != 0.0f && !r.atRotatePose()) bad = true; });
        CHECK(!bad, "moveJointTo(BASE) respects rotatePos");
        CHECK(near(r.arm.jointAngle(ArmJoint::BASE), 30.0f, 0.01f), "reached 30");
    }
    {   // a straight-line move in progress is stopped when a rotation is requested
        Rig r;
        r.arm.moveToReachHeight(220, 100); r.run(10);
        r.arm.moveVertical(250);
        for (int i = 0; i < 20; ++i) r.tick();
        CHECK(r.arm.isCartesianMoving(), "line in progress");
        r.arm.moveBaseTo(40.0f);
        bool bad = false;
        r.run(30, [&]{ if (r.arm.jointAngle(ArmJoint::BASE) != 0.0f && !r.atRotatePose()) bad = true; });
        CHECK(!bad && near(r.arm.jointAngle(ArmJoint::BASE), 40.0f, 0.01f), "line cancelled, rotated safely");
    }
}

// =====================================================================================
static void test_vertical_keeps_reach()
{
    std::printf("[4] moveVertical: height changes, reach stays\n");
    Rig r;
    CHECK(r.arm.moveToReachHeight(220, 100) == ArmStatus::OK, "go to (220,100)");
    r.run(10);
    CHECK(near(reachOf(r), 220, 0.1f) && near(heightOf(r), 100, 0.1f), "start pose (%.2f, %.2f)", reachOf(r), heightOf(r));

    for (float target : { 250.0f, 120.0f, 180.0f })
    {
        float maxDev = 0.0f, maxStep = 0.0f, prev[2] = { r.arm.jointAngle(ArmJoint::SHOULDER), r.arm.jointAngle(ArmJoint::ELBOW) };
        AxisRange rg;
        CHECK(r.arm.moveVertical(target, &rg) == ArmStatus::OK, "moveVertical(%.0f) accepted (range %.1f..%.1f)", target, rg.minMm, rg.maxMm);
        bool inLimits = true; float worstRatio = 0;
        r.run(30, [&]{
            maxDev = std::fmax(maxDev, std::fabs(reachOf(r) - 220.0f));
            const float s = r.arm.jointAngle(ArmJoint::SHOULDER), e = r.arm.jointAngle(ArmJoint::ELBOW);
            worstRatio = std::fmax(worstRatio, std::fmax(std::fabs(s - prev[0]) / (r.cfg.joints[1].maxSpeedDegPerSec * 0.01f),
                                                          std::fabs(e - prev[1]) / (r.cfg.joints[2].maxSpeedDegPerSec * 0.01f)));
            prev[0] = s; prev[1] = e;
            if (s < r.cfg.joints[1].minDeg || s > r.cfg.joints[1].maxDeg || e < r.cfg.joints[2].minDeg || e > r.cfg.joints[2].maxDeg) inLimits = false;
        });
        CHECK(maxDev < 0.3f, "target %.0f: reach drift %.3f mm", target, maxDev);
        CHECK(near(heightOf(r), target, 0.3f), "target %.0f: final height %.2f", target, heightOf(r));
        CHECK(worstRatio <= 1.06f, "target %.0f: joint speed ratio %.3f (<=1 is the limit)", target, worstRatio);
        CHECK(inLimits, "joint limits respected");
        (void)maxStep;
    }

    // re-commanded mid-move: reach must still not drift
    r.arm.moveVertical(250);
    for (int i = 0; i < 30; ++i) r.tick();
    float dev = 0;
    r.arm.moveVertical(150);
    r.run(30, [&]{ dev = std::fmax(dev, std::fabs(reachOf(r) - 220.0f)); });
    CHECK(dev < 0.3f && near(heightOf(r), 150, 0.3f), "mid-move retarget: drift %.3f, final %.2f", dev, heightOf(r));
}

static void test_horizontal_keeps_height()
{
    std::printf("[5] moveHorizontal: reach changes, height stays; moveLinearTo is straight\n");
    Rig r;
    r.arm.moveToReachHeight(220, 100); r.run(10);

    for (float target : { 300.0f, 200.0f })
    {
        float dev = 0;
        AxisRange rg;
        CHECK(r.arm.moveHorizontal(target, &rg) == ArmStatus::OK, "moveHorizontal(%.0f) accepted (range %.1f..%.1f)", target, rg.minMm, rg.maxMm);
        r.run(30, [&]{ dev = std::fmax(dev, std::fabs(heightOf(r) - 100.0f)); });
        CHECK(dev < 0.3f, "target %.0f: height drift %.3f mm", target, dev);
        CHECK(near(reachOf(r), target, 0.3f), "target %.0f: final reach %.2f", target, reachOf(r));
    }

    // too close at this height: refused, and the reported minimum is what the arm can really fold to
    {
        AxisRange rg;
        CHECK(r.arm.moveHorizontal(150, &rg) == ArmStatus::REACH_OUT_OF_RANGE && rg.valid && rg.minMm > 150.0f, "reach 150 refused (min %.1f)", rg.minMm);
    }

    // diagonal: every tick must lie on the straight line (200,100) -> (300,200)
    float maxOff = 0;
    CHECK(r.arm.moveLinearTo(300, 200) == ArmStatus::OK, "linear move accepted");
    const float dx = 100, dy = 100, L = std::sqrt(dx * dx + dy * dy);
    r.run(30, [&]{ maxOff = std::fmax(maxOff, std::fabs(dy * (reachOf(r) - 200) - dx * (heightOf(r) - 100)) / L); });
    CHECK(maxOff < 0.3f, "max distance from the straight line %.3f mm", maxOff);
    CHECK(near(reachOf(r), 300, 0.3f) && near(heightOf(r), 200, 0.3f), "end (%.2f, %.2f)", reachOf(r), heightOf(r));
}

// =====================================================================================
// Independent cross-check: sweep the JOINT space (forward kinematics only, no IK) and find the
// min/max height reachable at a fixed reach.
static void bruteHeightRange(const ArmConfig& c, float reach, float& lo, float& hi)
{
    const auto& g = c.geometry;
    lo = 1e9f; hi = -1e9f;
    for (float sh = c.joints[1].minDeg; sh <= c.joints[1].maxDeg; sh += 0.05f)
        for (float el = c.joints[2].minDeg; el <= c.joints[2].maxDeg; el += 0.05f)
        {
            const float th1 = sh * 3.14159265f / 180.0f, th2 = -el * 3.14159265f / 180.0f;
            const float r = g.shoulderRadialOffsetMm + g.upperArmLengthMm * std::cos(th1) + g.forearmLengthMm * std::cos(th1 + th2);
            if (std::fabs(r - reach) > 0.15f) continue;
            const float z = g.shoulderHeightMm + g.upperArmLengthMm * std::sin(th1) + g.forearmLengthMm * std::sin(th1 + th2);
            const float zElbow = g.shoulderHeightMm + g.upperArmLengthMm * std::sin(th1);
            if (z < g.minHeightMm || zElbow < g.minHeightMm) continue;
            lo = std::fmin(lo, z); hi = std::fmax(hi, z);
        }
}
static void bruteReachRange(const ArmConfig& c, float height, float& lo, float& hi)
{
    const auto& g = c.geometry;
    lo = 1e9f; hi = -1e9f;
    for (float sh = c.joints[1].minDeg; sh <= c.joints[1].maxDeg; sh += 0.05f)
        for (float el = c.joints[2].minDeg; el <= c.joints[2].maxDeg; el += 0.05f)
        {
            const float th1 = sh * 3.14159265f / 180.0f, th2 = -el * 3.14159265f / 180.0f;
            const float z = g.shoulderHeightMm + g.upperArmLengthMm * std::sin(th1) + g.forearmLengthMm * std::sin(th1 + th2);
            if (std::fabs(z - height) > 0.15f) continue;
            const float r = g.shoulderRadialOffsetMm + g.upperArmLengthMm * std::cos(th1) + g.forearmLengthMm * std::cos(th1 + th2);
            const float zElbow = g.shoulderHeightMm + g.upperArmLengthMm * std::sin(th1);
            if (r < g.minReachMm || zElbow < g.minHeightMm) continue;
            lo = std::fmin(lo, r); hi = std::fmax(hi, r);
        }
}

static void test_limit_feedback()
{
    std::printf("[6] limit feedback + refusal of impossible commands\n");
    Rig r;
    r.arm.moveToReachHeight(220, 100); r.run(10);

    const ArmEnvelope env = r.arm.envelope();
    CHECK(env.status == ArmStatus::OK, "envelope OK (%s)", armStatusName(env.status));
    CHECK(near(env.reachMm, 220, 0.1f) && near(env.heightMm, 100, 0.1f), "envelope pose (%.1f, %.1f)", env.reachMm, env.heightMm);
    CHECK(env.heightAtThisReach.valid && env.heightAtThisReach.minMm <= 100 && env.heightAtThisReach.maxMm >= 100, "current height inside vertical range");
    CHECK(env.reachAtThisHeight.valid && env.reachAtThisHeight.minMm <= 220 && env.reachAtThisHeight.maxMm >= 220, "current reach inside horizontal range");
    std::printf("      at (220,100): height %.1f..%.1f mm, reach %.1f..%.1f mm\n",
                env.heightAtThisReach.minMm, env.heightAtThisReach.maxMm, env.reachAtThisHeight.minMm, env.reachAtThisHeight.maxMm);

    // compare with the joint-space sweep (+/- the 2 mm safety margin and sweep resolution)
    float lo, hi;
    bruteHeightRange(r.cfg, 220, lo, hi);
    CHECK(near(env.heightAtThisReach.minMm, lo + 2.0f, 2.5f) && near(env.heightAtThisReach.maxMm, hi - 2.0f, 2.5f),
          "vertical limits vs brute force: got %.1f..%.1f, brute %.1f..%.1f (+-2 margin)", env.heightAtThisReach.minMm, env.heightAtThisReach.maxMm, lo, hi);
    bruteReachRange(r.cfg, 100, lo, hi);
    CHECK(near(env.reachAtThisHeight.minMm, lo + 2.0f, 2.5f) && near(env.reachAtThisHeight.maxMm, hi - 2.0f, 2.5f),
          "horizontal limits vs brute force: got %.1f..%.1f, brute %.1f..%.1f (+-2 margin)", env.reachAtThisHeight.minMm, env.reachAtThisHeight.maxMm, lo, hi);

    // limits also correct for another reach / another height
    const AxisRange v300 = r.arm.heightLimitsAtReach(300);
    bruteHeightRange(r.cfg, 300, lo, hi);
    CHECK(v300.valid && near(v300.minMm, lo + 2.0f, 2.5f) && near(v300.maxMm, hi - 2.0f, 2.5f), "heights at reach 300: got %.1f..%.1f, brute %.1f..%.1f", v300.minMm, v300.maxMm, lo, hi);
    const AxisRange h250 = r.arm.reachLimitsAtHeight(250);
    bruteReachRange(r.cfg, 250, lo, hi);
    CHECK(h250.valid && near(h250.minMm, lo + 2.0f, 2.5f) && near(h250.maxMm, hi - 2.0f, 2.5f), "reaches at height 250: got %.1f..%.1f, brute %.1f..%.1f", h250.minMm, h250.maxMm, lo, hi);

    // impossible vertical command: refused, nothing moves, range reported
    {
        const float sh = r.arm.targetAngle(ArmJoint::SHOULDER), el = r.arm.targetAngle(ArmJoint::ELBOW);
        AxisRange rg;
        CHECK(r.arm.moveVertical(env.heightAtThisReach.maxMm + 5, &rg) == ArmStatus::HEIGHT_OUT_OF_RANGE, "above max refused");
        CHECK(near(rg.maxMm, env.heightAtThisReach.maxMm, 0.01f) && rg.valid, "refusal reports the allowed range");
        CHECK(r.arm.moveVertical(env.heightAtThisReach.minMm - 5) == ArmStatus::HEIGHT_OUT_OF_RANGE, "below min refused");
        CHECK(r.arm.moveVertical(-50) == ArmStatus::HEIGHT_OUT_OF_RANGE, "below ground refused");
        CHECK(r.arm.moveVertical(5000) == ArmStatus::HEIGHT_OUT_OF_RANGE, "absurd height refused");
        CHECK(r.arm.targetAngle(ArmJoint::SHOULDER) == sh && r.arm.targetAngle(ArmJoint::ELBOW) == el && !r.arm.isCartesianMoving(), "nothing moved");
    }
    // impossible horizontal command
    {
        AxisRange rg;
        CHECK(r.arm.moveHorizontal(env.reachAtThisHeight.maxMm + 5, &rg) == ArmStatus::REACH_OUT_OF_RANGE, "beyond max reach refused");
        CHECK(r.arm.moveHorizontal(env.reachAtThisHeight.minMm - 5) == ArmStatus::REACH_OUT_OF_RANGE, "closer than min refused");
        CHECK(r.arm.moveHorizontal(10) == ArmStatus::REACH_OUT_OF_RANGE, "inside the base refused");
        CHECK(!r.arm.isCartesianMoving(), "nothing moved");
    }
    // impossible diagonal
    CHECK(r.arm.moveLinearTo(900, 100) == ArmStatus::OUT_OF_REACH,       "far away refused");
    CHECK(r.arm.moveLinearTo(220, -10) == ArmStatus::HEIGHT_OUT_OF_RANGE, "underground refused");
    CHECK(r.arm.moveLinearTo(10, 200)  == ArmStatus::REACH_OUT_OF_RANGE,  "into the base refused");
    CHECK(!r.arm.isCartesianMoving(), "nothing moved");

    // everything the feedback says is allowed IS accepted and executed within limits, at both ends
    for (float target : { env.heightAtThisReach.maxMm, env.heightAtThisReach.minMm })
    {
        r.arm.moveToReachHeight(220, 100); r.run(20);
        bool inLimits = true; float dev = 0;
        CHECK(r.arm.moveVertical(target) == ArmStatus::OK, "exact limit %.1f accepted", target);
        r.run(60, [&]{
            dev = std::fmax(dev, std::fabs(reachOf(r) - 220.0f));
            const float s = r.arm.jointAngle(ArmJoint::SHOULDER), e = r.arm.jointAngle(ArmJoint::ELBOW);
            if (s < r.cfg.joints[1].minDeg - 0.01f || s > r.cfg.joints[1].maxDeg + 0.01f || e < r.cfg.joints[2].minDeg - 0.01f || e > r.cfg.joints[2].maxDeg + 0.01f) inLimits = false;
        });
        CHECK(near(heightOf(r), target, 0.4f) && dev < 0.4f && inLimits, "limit move: end %.2f (want %.2f), drift %.3f, limits %s", heightOf(r), target, dev, inLimits ? "ok" : "VIOLATED");
    }
    for (float target : { env.reachAtThisHeight.maxMm, env.reachAtThisHeight.minMm })
    {
        r.arm.moveToReachHeight(220, 100); r.run(20);
        bool inLimits = true; float dev = 0;
        CHECK(r.arm.moveHorizontal(target) == ArmStatus::OK, "exact limit %.1f accepted", target);
        r.run(60, [&]{
            dev = std::fmax(dev, std::fabs(heightOf(r) - 100.0f));
            const float s = r.arm.jointAngle(ArmJoint::SHOULDER), e = r.arm.jointAngle(ArmJoint::ELBOW);
            if (s < r.cfg.joints[1].minDeg - 0.01f || s > r.cfg.joints[1].maxDeg + 0.01f || e < r.cfg.joints[2].minDeg - 0.01f || e > r.cfg.joints[2].maxDeg + 0.01f) inLimits = false;
        });
        CHECK(near(reachOf(r), target, 0.4f) && dev < 0.4f && inLimits, "limit move: end %.2f (want %.2f), drift %.3f, limits %s", reachOf(r), target, dev, inLimits ? "ok" : "VIOLATED");
    }
}

static void test_guards()
{
    std::printf("[7] geometry not confirmed / not initialised\n");
    Rig r(false);
    AxisRange rg;
    CHECK(r.arm.moveVertical(100, &rg)   == ArmStatus::GEOMETRY_NOT_CONFIGURED && !rg.valid, "moveVertical refused");
    CHECK(r.arm.moveHorizontal(100)      == ArmStatus::GEOMETRY_NOT_CONFIGURED, "moveHorizontal refused");
    CHECK(r.arm.moveLinearTo(200, 100)   == ArmStatus::GEOMETRY_NOT_CONFIGURED, "moveLinearTo refused");
    CHECK(r.arm.envelope().status        == ArmStatus::GEOMETRY_NOT_CONFIGURED, "envelope reports it");
    CHECK(!r.arm.heightLimitsAtReach(200).valid && !r.arm.reachLimitsAtHeight(100).valid, "no limits without geometry");
    CHECK(r.arm.moveBaseTo(20) == ArmStatus::OK, "base rotation works without geometry (angles only)");
    CHECK(r.arm.rotatePos()    == ArmStatus::OK, "rotatePos works without geometry");

    ServoMotorDriver b(Rig::mk(defaultConfig().joints[0], 5)), s(Rig::mk(defaultConfig().joints[1], 6)), e(Rig::mk(defaultConfig().joints[2], 7));
    ArmControl raw(b, s, e, makeCfg(true));          // init() never called
    CHECK(raw.moveBaseTo(10)  == ArmStatus::NOT_INITIALIZED, "moveBaseTo before init");
    CHECK(raw.moveVertical(100) == ArmStatus::NOT_INITIALIZED, "moveVertical before init");
    CHECK(raw.envelope().status == ArmStatus::NOT_INITIALIZED, "envelope before init");
}

static void test_presets_still_work()
{
    std::printf("[8] existing presets unchanged\n");
    Rig r;
    for (size_t i = 0; i < r.arm.presetCount(); ++i)
    {
        const ArmStatus st = r.arm.moveToPreset(i);
        CHECK(st == ArmStatus::OK, "preset %s -> %s", r.arm.presetName(i), armStatusName(st));
        r.run(20);
        CHECK(near(reachOf(r), r.cfg.presets[i].reachMm, 0.3f) && near(heightOf(r), r.cfg.presets[i].heightMm, 0.3f),
              "preset %s reached (%.1f, %.1f)", r.arm.presetName(i), reachOf(r), heightOf(r));
    }
    CHECK(r.arm.moveToPreset(99) == ArmStatus::BAD_INDEX, "bad index");
}

// =====================================================================================
static void test_soft_start()
{
    std::printf("[9] soft start: staggered first pulses, slow move boot -> stow\n");
    ArmConfig c = defaultConfig();
    c.bootAngles = { 60.0f, 0.0f };           // arm rests folded differently from stow
    c.bootSpeedDegPerSec = 10.0f;
    c.bootStaggerMs = 400;

    ServoMotorDriver b(Rig::mk(c.joints[0], 5)), s(Rig::mk(c.joints[1], 6)), e(Rig::mk(c.joints[2], 7));
    ArmControl arm(b, s, e, c);
    CHECK(arm.init(), "init ok");
    CHECK(!b.hasPosition() && !s.hasPosition() && !e.hasPosition(), "init() itself sends NO pulse");
    CHECK(near(arm.jointAngle(ArmJoint::SHOULDER), 60.0f, 0.01f), "assumed pose = boot pose");

    uint32_t now = 0;
    arm.update(now);
    CHECK(e.hasPosition() && !s.hasPosition() && !b.hasPosition(), "first update: ELBOW only");
    CHECK(near(e.getAngle(), c.joints[2].servoZeroDeg + c.joints[2].direction * c.joints[2].gearRatio * c.bootAngles.elbowDeg, 0.01f), "first elbow pulse is at the BOOT pose, not stow");

    float maxStep = 0, last = s.getAngle(); bool elbowStartedLate = false, baseLast = false, overlap = false;
    for (int i = 0; i < 6000 && !arm.bootMoveDone(); ++i)
    {
        now += 10; arm.update(now);
        if (s.hasPosition() && !elbowStartedLate) { elbowStartedLate = (now >= 400); }
        if (std::fabs(arm.jointAngle(ArmJoint::SHOULDER) - c.bootAngles.shoulderDeg) > 0.05f && std::fabs(arm.jointAngle(ArmJoint::ELBOW) - c.stowAngles.elbowDeg) > 0.05f) overlap = true;
        if (b.hasPosition() && !baseLast)         { baseLast = (now >= 800 && e.hasPosition()); }
        maxStep = std::max(maxStep, std::fabs(s.getAngle() - last)); last = s.getAngle();
    }
    CHECK(elbowStartedLate, "shoulder started 400 ms after the elbow");
    CHECK(!overlap, "elbow finishes before the shoulder starts (never both moving)");
    CHECK(baseLast, "base started 800 ms after the shoulder");
    CHECK(arm.bootMoveDone(), "boot move finished");
    CHECK(near(arm.jointAngle(ArmJoint::SHOULDER), c.stowAngles.shoulderDeg, 0.01f) &&
          near(arm.jointAngle(ArmJoint::ELBOW),    c.stowAngles.elbowDeg,    0.01f), "ended in stow");
    CHECK(maxStep <= 0.11f * c.joints[1].gearRatio, "shoulder joint never faster than ~10 deg/s (max servo step per 10 ms = %.3f deg)", maxStep);
    CHECK(now < 8000, "reasonable duration (%u ms)", (unsigned)now);

    // a command during the boot move is accepted and still ramped
    ServoMotorDriver b2(Rig::mk(c.joints[0], 5)), s2(Rig::mk(c.joints[1], 6)), e2(Rig::mk(c.joints[2], 7));
    ArmControl arm2(b2, s2, e2, c);
    arm2.init(); now = 0; arm2.update(now);
    for (int i = 0; i < 100; ++i) { now += 10; arm2.update(now); }
    CHECK(arm2.moveShoulderElbowTo(50.0f, 50.0f) == ArmStatus::OK, "command accepted during boot move");
    CHECK(arm2.stow() == ArmStatus::OK, "stow() still works");
}

// =====================================================================================
static void test_config_guard()
{
    std::printf("[10] config guard: nothing beyond the servo's span can ever be configured\n");
    auto tryInit = [](const ArmConfig& c, const char** err = nullptr)
    {
        ServoMotorDriver b(Rig::mk(c.joints[0], 5)), s(Rig::mk(c.joints[1], 6)), e(Rig::mk(c.joints[2], 7));
        ArmControl arm(b, s, e, c);
        const bool ok = arm.init();
        static char msg[160]; msg[0] = 0; if (arm.configError()) std::snprintf(msg, sizeof msg, "%s", arm.configError());
        if (err) *err = msg;
        return ok && b.hasPosition() == false;       // init() never sends a pulse
    };
    const char* err = nullptr;
    CHECK(tryInit(defaultConfig()), "the default configuration (shoulder 2:1, boot at servo centre) is valid");

    // 120 deg servos with the joint ranges of a 180 deg arm: must be refused, no pulse
    ArmConfig bad = defaultConfig();
    for (auto& j : bad.joints) { j.servoMinAngleDeg = 0.0f; j.servoMaxAngleDeg = 120.0f; j.minPulseUs = 1000; j.maxPulseUs = 2000; }
    CHECK(!tryInit(bad, &err) && err[0], "120 deg servo + 180 deg joint ranges is refused (%s)", err);

    // the 120 deg profile from arm_params.hpp is accepted
    ArmConfig ok120 = defaultConfig();
    const float mn[3] = {-55, -10, 10}, mx[3] = {55, 100, 120}, zr[3] = {60, 15, -5};
    for (int i = 0; i < 3; ++i) { auto& j = ok120.joints[i]; j.servoMinAngleDeg = 0; j.servoMaxAngleDeg = 120; j.minPulseUs = 1000; j.maxPulseUs = 2000; j.minDeg = mn[i]; j.maxDeg = mx[i]; j.servoZeroDeg = zr[i]; j.gearRatio = 1.0f; j.direction = 1; }
    ok120.stowAngles = { 100.0f, 120.0f }; ok120.bootAngles = { 90.0f, 100.0f }; ok120.carryAngles = { 60.0f, 90.0f }; ok120.rotateAngles = { 90.0f, 120.0f };
    CHECK(tryInit(ok120, &err), "120 deg profile is accepted (%s)", err ? err : "");

    // every kind of mistake is caught
    ArmConfig c = ok120; c.joints[1].servoZeroDeg = 30;            CHECK(!tryInit(c, &err), "zero offset pushes shoulder past 120: %s", err);
    c = ok120; c.joints[2].direction = -1;                          CHECK(!tryInit(c, &err), "flipped direction without new zero: %s", err);
    c = ok120; c.stowAngles = { 100.0f, 130.0f };                   CHECK(!tryInit(c, &err), "stow elbow outside joint limit: %s", err);
    c = ok120; c.bootAngles = { 120.0f, 60.0f };                    CHECK(!tryInit(c, &err), "boot shoulder outside joint limit: %s", err);
    c = ok120; c.joints[0].maxPulseUs = 2400;                       CHECK(tryInit(c, &err),  "pulse > rated is NOT detectable (datasheet check is yours)");
    c = ok120; c.joints[0].maxPulseUs = 2700;                       CHECK(!tryInit(c, &err), "absurd pulse refused: %s", err);
    c = ok120; c.joints[1].direction = 0;                           CHECK(!tryInit(c, &err), "direction 0 refused: %s", err);
    c = ok120; c.rotateAngles = { 90.0f, 150.0f };                  CHECK(!tryInit(c, &err), "rotate pose outside limits: %s", err);

    // the driver clamps even if something slips through: command far beyond -> pulse stays within the span
    ServoMotorDriver b(Rig::mk(ok120.joints[0], 5)), s(Rig::mk(ok120.joints[1], 6)), e(Rig::mk(ok120.joints[2], 7));
    ArmControl arm(b, s, e, ok120);
    arm.init(); arm.update(0);
    arm.moveShoulderElbowTo(500.0f, -500.0f);
    CHECK(near(arm.targetAngle(ArmJoint::SHOULDER), 100.0f, 0.01f) || arm.jointAngle(ArmJoint::SHOULDER) <= 100.01f, "absurd joint command is clamped (or refused)");
    uint32_t now = 0; float maxS = 0, minS = 1e9;
    for (int i = 0; i < 3000; ++i) { now += 10; arm.update(now); maxS = std::max(maxS, s.getAngle()); minS = std::min(minS, s.getAngle()); }
    CHECK(minS >= 0.0f && maxS <= 120.0f, "servo command stayed in 0..120 (%.1f..%.1f)", minS, maxS);
}

// =====================================================================================
static void test_gear_ratio_and_boot_zone()
{
    std::printf("[11] shoulder gear ratio 2:1 and safe boot zone\n");
    ArmConfig c = defaultConfig();
    c.bootStaggerMs = 0;
    const float R = c.joints[1].gearRatio, Z = c.joints[1].servoZeroDeg, D = (float)c.joints[1].direction;
    CHECK(near(R, 2.0f, 0.001f), "default shoulder ratio is 2");

    ServoMotorDriver b(Rig::mk(c.joints[0], 5)), s(Rig::mk(c.joints[1], 6)), e(Rig::mk(c.joints[2], 7));
    ArmControl arm(b, s, e, c);
    CHECK(arm.init(), "init ok");
    uint32_t now = 0; arm.update(now);
    CHECK(near(s.getAngle(), 0.0f, 0.01f) && near(e.getAngle(), 0.0f, 0.01f) && near(b.getAngle(), 0.0f, 0.01f),
          "first pulses sit at servo CENTRE (%.1f / %.1f / %.1f)", s.getAngle(), e.getAngle(), b.getAngle());

    float worst = 0;
    for (int i = 0; i < 4000 && !arm.bootMoveDone(); ++i)
    { now += 10; arm.update(now); worst = std::max(worst, std::fabs(s.getAngle() - (Z + D * R * arm.jointAngle(ArmJoint::SHOULDER)))); }
    CHECK(arm.bootMoveDone() && near(s.getAngle(), Z + D * R * c.stowAngles.shoulderDeg, 0.01f), "soft move ends in stow (servo %.1f)", s.getAngle());
    CHECK(worst < 0.001f, "servo = zero + 2 x joint at every step");

    CHECK(arm.moveShoulderElbowTo(60.0f, 90.0f) == ArmStatus::OK, "move accepted");
    for (int i = 0; i < 4000 && arm.isMoving(); ++i) { now += 10; arm.update(now); }
    CHECK(near(s.getAngle(), Z + D * R * 60.0f, 0.01f), "joint 60 -> servo %.1f (1 joint deg = 2 servo deg)", s.getAngle());

    // joint speed is a JOINT speed: the shoulder servo moves twice as fast
    arm.moveShoulderElbowTo(c.joints[1].minDeg + 5.0f, 90.0f);
    float maxStep = 0, last = s.getAngle();
    for (int i = 0; i < 4000 && arm.isMoving(); ++i) { now += 10; arm.update(now); maxStep = std::max(maxStep, std::fabs(s.getAngle() - last)); last = s.getAngle(); }
    CHECK(maxStep <= R * c.joints[1].maxSpeedDegPerSec * 0.01f + 0.01f, "servo step per 10 ms <= 2 x joint speed (%.3f)", maxStep);

    // far beyond the window: never a servo angle outside 0..180
    float lo = 1e9f, hi = -1e9f;
    arm.moveShoulderElbowTo(500.0f, 90.0f);
    for (int i = 0; i < 4000; ++i) { now += 10; arm.update(now); lo = std::min(lo, s.getAngle()); hi = std::max(hi, s.getAngle()); }
    CHECK(lo >= -90.0f && hi <= 90.0f, "servo stays within -90..+90 (%.1f..%.1f)", lo, hi);

    // the guard
    auto tryInit = [](const ArmConfig& cc, const char** err)
    {
        ServoMotorDriver b2(Rig::mk(cc.joints[0], 5)), s2(Rig::mk(cc.joints[1], 6)), e2(Rig::mk(cc.joints[2], 7));
        ArmControl a2(b2, s2, e2, cc);
        const bool ok = a2.init();
        static char msg[160]; msg[0] = 0; if (a2.configError()) std::snprintf(msg, sizeof msg, "%s", a2.configError());
        *err = msg; return ok;
    };
    const char* err = nullptr;
    ArmConfig g = defaultConfig(); g.joints[1].minDeg = -20.0f; g.joints[1].maxDeg = 110.0f;
    CHECK(!tryInit(g, &err), "2:1 with a 130 deg joint range is refused: %s", err);
    g = defaultConfig(); g.joints[1].gearRatio = 0.0f;
    CHECK(!tryInit(g, &err), "ratio 0 is refused: %s", err);
    g = defaultConfig(); g.bootAngles = { 104.0f, 80.0f };
    CHECK(!tryInit(g, &err), "boot pose near a servo end (shoulder servo 173) is refused: %s", err);
    g = defaultConfig(); g.bootAngles = { 62.5f, 75.0f };
    CHECK(tryInit(g, &err), "boot elbow 75 (servo 165, inside the margin) is accepted");
    g = defaultConfig(); g.baseStartDeg = 85.0f;
    CHECK(!tryInit(g, &err), "base start at servo 175 is refused: %s", err);
}

// =====================================================================================
static void test_absolute_elbow_and_tool_offset()
{
    std::printf("[12] absolute elbow (forearm angle from horizontal) + tool offset\n");
    ArmConfig c = defaultConfig(); c.bootStaggerMs = 0; c.geometry.confirmed = true;
    c.geometry.toolOffsetReachMm = 64.0f; c.geometry.toolOffsetHeightMm = -20.0f;
    CHECK(c.geometry.elbowAbsolute, "default is the absolute elbow");
    ServoMotorDriver b(Rig::mk(c.joints[0], 5)), s(Rig::mk(c.joints[1], 6)), e(Rig::mk(c.joints[2], 7));
    ArmControl arm(b, s, e, c);
    CHECK(arm.init(), "init ok");
    uint32_t now = 0; arm.update(now);
    for (int i = 0; i < 6000 && !arm.bootMoveDone(); ++i) { now += 10; arm.update(now); }
    CHECK(near(e.getAngle(), c.joints[2].servoZeroDeg + c.joints[2].direction * c.stowAngles.elbowDeg, 0.01f), "elbow servo = zero + forearm angle (%.1f)", e.getAngle());

    // shoulder alone: the forearm keeps its angle, so the elbow servo must not move
    const float e0 = e.getAngle(), s0 = s.getAngle();
    arm.moveShoulderElbowTo(60.0f, arm.jointAngle(ArmJoint::ELBOW));
    for (int i = 0; i < 4000 && arm.isMoving(); ++i) { now += 10; arm.update(now); }
    CHECK(std::fabs(s.getAngle() - s0) > 10.0f && near(e.getAngle(), e0, 0.001f), "shoulder moved (%.0f -> %.0f), elbow servo unchanged (%.1f)", s0, s.getAngle(), e.getAngle());

    // IK -> FK round trip, tool offset included
    float maxErr = 0; int n = 0;
    for (float r = 150; r <= 330; r += 30) for (float z = 60; z <= 300; z += 30)
    {
        ArmParams::ArmAngles q; if (arm.solveIK(r, z, q) != ArmStatus::OK) continue;
        float rr, hh; arm.forwardKinematics(q.shoulderDeg, q.elbowDeg, rr, hh);
        maxErr = std::max(maxErr, std::max(std::fabs(rr - r), std::fabs(hh - z))); ++n;
    }
    CHECK(n > 20 && maxErr < 0.01f, "IK->FK matches on %d points (max error %.4f mm)", n, maxErr);

    // straight vertical line keeps the reach
    float r0, h0; arm.forwardKinematics(arm.jointAngle(ArmJoint::SHOULDER), arm.jointAngle(ArmJoint::ELBOW), r0, h0);
    ArmStatus st = arm.moveVertical(h0 + 20.0f);
    float worst = 0;
    for (int i = 0; i < 4000 && arm.isMoving(); ++i)
    { now += 10; arm.update(now); float r, h; arm.forwardKinematics(arm.jointAngle(ArmJoint::SHOULDER), arm.jointAngle(ArmJoint::ELBOW), r, h); worst = std::max(worst, std::fabs(r - r0)); }
    CHECK(st == ArmStatus::OK && worst < 1.0f, "vertical move holds the reach (%.2f mm drift, status %d)", worst, (int)st);
}

static void test_phased_single_servo_scheduling()
{
    std::printf("[13] strict single-servo phasing (3 A current limit)\n");
    Rig r;
    // Joint move changing BOTH shoulder and elbow must move only one servo at a time with a settle gap.
    CHECK(r.arm.moveShoulderElbowTo(40.0f, 60.0f) == ArmStatus::OK, "dual joint move accepted");
    float prevSh = r.arm.jointAngle(ArmJoint::SHOULDER);
    float prevEl = r.arm.jointAngle(ArmJoint::ELBOW);
    bool overlap = false, pausedBetween = false;
    int lastActive = -1, idleGapMs = 0;
    r.run(20, [&]{
        const float sh = r.arm.jointAngle(ArmJoint::SHOULDER);
        const float el = r.arm.jointAngle(ArmJoint::ELBOW);
        const bool dSh = std::fabs(sh - prevSh) > 1e-4f;
        const bool dEl = std::fabs(el - prevEl) > 1e-4f;
        if (dSh && dEl) overlap = true;
        if (dSh || dEl)
        {
            const int cur = dSh ? 1 : 2;
            if (lastActive != -1 && cur != lastActive && idleGapMs >= (int)r.cfg.phaseGapMs - 10)
                pausedBetween = true;
            lastActive = cur;
            idleGapMs = 0;
        }
        else if (r.arm.isMoving())
        {
            idleGapMs += 10;
        }
        prevSh = sh; prevEl = el;
    });
    CHECK(!overlap, "shoulder and elbow never move on the same tick during joint/preset moves");
    CHECK(pausedBetween, "phase settle gap (%u ms) observed between servos", (unsigned)r.cfg.phaseGapMs);
    CHECK(near(r.arm.jointAngle(ArmJoint::SHOULDER), 40.0f, 0.01f) &&
          near(r.arm.jointAngle(ArmJoint::ELBOW),    60.0f, 0.01f), "arrived at both joint targets");

    // Non-gravity BASE servo must power down PWM after settling to cut idle holding current.
    for (int i = 0; i < 40; ++i) r.tick();
    CHECK(!r.b.isEnabled(), "idle base servo PWM is disabled when not turning");
    CHECK(r.arm.moveBaseTo(30.0f) == ArmStatus::OK, "base move wakes base servo cleanly");
    r.run(20);
    CHECK(near(r.arm.jointAngle(ArmJoint::BASE), 30.0f, 0.01f), "base reached 30");
    for (int i = 0; i < 40; ++i) r.tick();
    CHECK(!r.b.isEnabled(), "base servo PWM disables again after arriving");
}

int main()
{
    test_rotation_is_gated();
    test_arm_locked_while_turning();
    test_no_pointless_arm_motion_and_cancel();
    test_vertical_keeps_reach();
    test_horizontal_keeps_height();
    test_limit_feedback();
    test_guards();
    test_presets_still_work();
    test_soft_start();
    test_config_guard();
    test_gear_ratio_and_boot_zone();
    test_absolute_elbow_and_tool_offset();
    test_phased_single_servo_scheduling();
    std::printf("\n%d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
