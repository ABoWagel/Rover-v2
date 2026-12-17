// Tests VisionPacketParser, UltrasonicDriver, and Stage 2 AutonomousMode end-to-end on PC.
//   g++ -std=c++17 -Wall -Wextra -Isrc -Iinclude -Ihost_test/stubs host_test/autonomous_host_test.cpp src/modes/autonomous_mode.cpp src/drivers/camera/camera_uart_driver.cpp src/drivers/ultrasonic/ultrasonic_driver.cpp src/control/chassis_control.cpp src/control/motor_control.cpp src/drivers/dc_motor/dc_motor_driver.cpp src/control/arm_control.cpp src/control/gripper_control.cpp src/drivers/servo_motor/servo_motor_driver.cpp -o host_test/autonomous_run
#include <cmath>
#include <cstdio>
#include <cstring>
#include "arm_params.hpp"
#include "rover_params.hpp"
#include "drivers/camera/camera_uart_driver.hpp"
#include "drivers/ultrasonic/ultrasonic_driver.hpp"
#include "drivers/dc_motor/dc_motor_driver.hpp"
#define private public
#include "control/motor_control.hpp"
#include "control/chassis_control.hpp"
#undef private
#include "drivers/servo_motor/servo_motor_driver.hpp"
#include "control/arm_control.hpp"
#include "control/gripper_control.hpp"
#include "modes/autonomous_mode.hpp"

static int passed = 0, failed = 0;
#define CHECK(cond, ...) do { if (cond) { ++passed; } else { ++failed; \
    std::printf("  FAIL (line %d): ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static void makePacket(uint8_t out[8], bool det, VisionColor col, int16_t offX, uint16_t area)
{
    out[0] = 0xAA;
    out[1] = det ? 1 : 0;
    out[2] = static_cast<uint8_t>(col);
    out[3] = static_cast<uint8_t>(offX & 0xFF);
    out[4] = static_cast<uint8_t>((offX >> 8) & 0xFF);
    out[5] = static_cast<uint8_t>(area & 0xFF);
    out[6] = static_cast<uint8_t>((area >> 8) & 0xFF);
    uint8_t cs = 0;
    for (int i = 1; i <= 6; ++i) cs ^= out[i];
    out[7] = cs;
}

static void test_vision_parser()
{
    std::printf("[1] VisionPacketParser\n");
    VisionPacketParser p(6650.0f);
    uint8_t pkt[8];
    makePacket(pkt, true, VisionColor::RED, -250, 100);
    VisionReading r;
    // Feed garbage before header
    CHECK(!p.feed(0x55, 10, r) && !p.feed(0x12, 11, r), "ignores garbage before 0xAA");
    bool done = false;
    for (int i = 0; i < 8; ++i) done = p.feed(pkt[i], 20, r);
    CHECK(done && r.detected && r.color == VisionColor::RED, "parses valid RED packet");
    CHECK(std::fabs(r.offsetX + 0.25f) < 0.002f && r.areaPx == 100, "offsetX/area match");
    CHECK(std::fabs(r.distanceMm - 665.0f) < 0.5f, "distance = 6650 / sqrt(100) = 665 mm");

    // Bad checksum ignored
    pkt[7] ^= 0xFF;
    done = false;
    for (int i = 0; i < 8; ++i) done = p.feed(pkt[i], 30, r);
    CHECK(!done, "corrupted checksum rejected");
}

struct AutoRig
{
    ArmParams::ArmConfig cfg = ArmParams::defaultConfig();
    ServoMotorDriver b, s, e, gServo;
    ArmControl arm;
    GripperControl gripper;
    MotorDriver leftDrv, rightDrv;
    MotorController leftCtrl, rightCtrl;
    Chassis chassis;
    AutonomousMode autoMode;
    uint32_t nowMs = 0;

    static ServoConfig mk(const ArmParams::ArmJointParams& j, int ch)
    {
        ServoConfig c = makeArmServoConfig(j); c.channel = static_cast<int8_t>(ch); return c;
    }

    AutoRig()
        : b(mk(cfg.joints[0], 5)), s(mk(cfg.joints[1], 6)), e(mk(cfg.joints[2], 7)),
          gServo([&]{ ServoConfig c; c.pin = 5; c.channel = 4; c.minAngleDeg = -90; c.maxAngleDeg = 90; return c; }()),
          arm(b, s, e, cfg),
          gripper(gServo, RoverParams::GRIPPER_OPEN_ANGLE, RoverParams::GRIPPER_OPEN_WIDTH_MM,
                  RoverParams::GRIPPER_CLOSED_ANGLE, RoverParams::GRIPPER_CLOSED_WIDTH_MM, 5),
          leftDrv(25, 26, 255, 36, 39), rightDrv(27, 32, 255, 17, 16),
          leftCtrl(leftDrv, 1500.0f, 0.030f), rightCtrl(rightDrv, 1500.0f, 0.030f),
          chassis(leftCtrl, rightCtrl, 0.030f, 0.204f, 19.89f),
          autoMode(chassis, arm, gripper)
    {
        cfg.bootStaggerMs = 0;
        arm.init();
        gripper.init();
        leftDrv.init(); rightDrv.init();
        for (int i = 0; i < 1000 && !arm.bootMoveDone(); ++i) { nowMs += 10; arm.update(nowMs); gripper.update(nowMs); }
    }

    // Idealized kinematics integration for host test (moves chassis directly by commanded velocities via ticks/yaw).
    float simYawDeg = 0.0f;
    void step(const AutonomousSensors& sensIn, VisionColor spotColors[3], bool bareMinimumMode = false)
    {
        nowMs += 10;
        const float dt = 0.01f;
        arm.update(nowMs);
        gripper.update(nowMs);

        // Read commanded velocities from leftCtrl/rightCtrl targets directly into chassis position/yaw
        const float wL = leftCtrl.targetVelocityRadPerSec;
        const float wR = rightCtrl.targetVelocityRadPerSec;
        const float vMps = (wL + wR) * 0.5f * 0.030f;
        const float wRps = (wR - wL) * 0.030f / 0.204f;
        chassis.heading += wRps * dt;
        chassis.x += vMps * std::cos(chassis.heading) * dt;
        chassis.y += vMps * std::sin(chassis.heading) * dt;
        simYawDeg += wRps * (180.0f / 3.14159265f) * dt;

        AutonomousSensors s = sensIn;
        if (!bareMinimumMode)
        {
            s.imuValid = true;
            s.yawContinuousDeg = simYawDeg;
        }
        else
        {
            s.imuValid = false;
            s.usValid = false;
            s.camOffsetX = 0.0f;
            s.camDistanceMm = 0.0f;
        }
        const int idx = autoMode.currentSpot() - 1;
        if (autoMode.currentState() == AutoState::SPOT_SETTLE || autoMode.currentState() == AutoState::SPOT_CENTER)
        {
            s.camValid = true;
            s.camColor = spotColors[idx];
            if (!bareMinimumMode)
            {
                s.camOffsetX = 0.0f;
                s.camDistanceMm = 140.0f;
            }
        }
        else if (!bareMinimumMode && autoMode.currentState() == AutoState::PLATFORM_CENTER)
        {
            s.camValid = true;
            s.camColor = VisionColor::RED;
            s.camOffsetX = 0.0f;
            s.camDistanceMm = 140.0f;
        }
        autoMode.update(nowMs, s);
    }
};

static void test_stage2_spot1_red()
{
    std::printf("[2] Stage 2: Spot 1 RED -> scan all 3, return to Spot 1, pick + 10s lift + platform + 3s hold\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::RED, VisionColor::GREEN, VisionColor::BLUE };
    AutonomousSensors s0; s0.imuValid = true;
    CHECK(r.autoMode.start(r.nowMs, s0), "start accepted");

    bool sawRed = false, sawGreen = false, sawBlue = false, sawReturn = false, sawHold3s = false;
    bool servoOverlap = false;
    uint32_t holdLiftMs = 0;
    uint8_t maxSpotVisited = 1;
    float prevB = r.arm.jointAngle(ArmJoint::BASE);
    float prevS = r.arm.jointAngle(ArmJoint::SHOULDER);
    float prevE = r.arm.jointAngle(ArmJoint::ELBOW);
    int prevG = r.gripper.angle();
    for (int i = 0; i < 10000 && r.autoMode.isActive(); ++i)
    {
        const bool wasCart = r.arm.isCartesianMoving();
        r.step(s0, spots);
        const bool dB = std::fabs(r.arm.jointAngle(ArmJoint::BASE) - prevB) > 1e-4f;
        const bool dS = std::fabs(r.arm.jointAngle(ArmJoint::SHOULDER) - prevS) > 1e-4f;
        const bool dE = std::fabs(r.arm.jointAngle(ArmJoint::ELBOW) - prevE) > 1e-4f;
        const bool dG = (r.gripper.angle() != prevG);
        prevB = r.arm.jointAngle(ArmJoint::BASE);
        prevS = r.arm.jointAngle(ArmJoint::SHOULDER);
        prevE = r.arm.jointAngle(ArmJoint::ELBOW);
        prevG = r.gripper.angle();
        // Gripper/base never overlap any arm servo; outside Cartesian vertical lift/descend, at most 1 servo moves.
        if (dG && (dB || dS || dE)) servoOverlap = true;
        if (dB && (dS || dE || dG)) servoOverlap = true;
        if (!wasCart && !r.arm.isCartesianMoving() && (int)dB + (int)dS + (int)dE + (int)dG > 1) servoOverlap = true;

        if (r.autoMode.shouldShowColorModal())
        {
            if (r.autoMode.detectedColor() == VisionColor::RED)   sawRed   = true;
            if (r.autoMode.detectedColor() == VisionColor::GREEN) sawGreen = true;
            if (r.autoMode.detectedColor() == VisionColor::BLUE)  sawBlue  = true;
        }
        if (r.autoMode.currentState() == AutoState::PLANB_RETURN_RED) sawReturn = true;
        if (r.autoMode.currentState() == AutoState::HOLD_LIFT_2S)     holdLiftMs += 10;
        if (r.autoMode.currentState() == AutoState::HOLD_PLACE_3S)    sawHold3s = true;
        if (r.autoMode.currentSpot() > maxSpotVisited) maxSpotVisited = r.autoMode.currentSpot();
    }
    CHECK(!servoOverlap, "never ran two joint/base/gripper servos on the same tick");
    CHECK(r.autoMode.isComplete(), "completed cleanly (state=%s)", r.autoMode.stateName());
    CHECK(maxSpotVisited == 3, "scanned all 3 spots even when Spot 1 was RED (visited=%u)", maxSpotVisited);
    CHECK(sawRed && sawGreen && sawBlue && sawReturn, "displayed RED, GREEN, BLUE and returned to Spot 1");
    CHECK(r.autoMode.spotColor(0) == VisionColor::RED && r.autoMode.spotColor(1) == VisionColor::GREEN && r.autoMode.spotColor(2) == VisionColor::BLUE,
          "recorded all 3 spot colors persistently");
    CHECK(holdLiftMs >= 10000 && sawHold3s, "10s lift hold (%lu ms) + 3s place hold executed", static_cast<unsigned long>(holdLiftMs));
    CHECK(r.autoMode.currentSpot() == 1, "picked from Spot 1");
    CHECK(std::fabs(r.arm.jointAngle(ArmJoint::BASE) + 90.0f) < 0.5f, "arm base turned to -90 right side");
}

static void test_stage2_spot3_red()
{
    std::printf("[3] Stage 2: Spot 1 GREEN -> Spot 2 BLUE -> Spot 3 RED\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::GREEN, VisionColor::BLUE, VisionColor::RED };
    AutonomousSensors s0; s0.imuValid = true;
    r.autoMode.start(r.nowMs, s0);

    bool sawGreen = false, sawBlue = false, sawRed = false;
    for (int i = 0; i < 8000 && r.autoMode.isActive(); ++i)
    {
        r.step(s0, spots);
        if (r.autoMode.shouldShowColorModal())
        {
            if (r.autoMode.detectedColor() == VisionColor::GREEN) sawGreen = true;
            if (r.autoMode.detectedColor() == VisionColor::BLUE)  sawBlue  = true;
            if (r.autoMode.detectedColor() == VisionColor::RED)   sawRed   = true;
        }
    }
    CHECK(r.autoMode.isComplete(), "completed Spot 3 RED cleanly (state=%s)", r.autoMode.stateName());
    CHECK(sawGreen && sawBlue && sawRed, "displayed GREEN, BLUE, and RED modals in sequence");
    CHECK(r.autoMode.spotColor(0) == VisionColor::GREEN && r.autoMode.spotColor(1) == VisionColor::BLUE && r.autoMode.spotColor(2) == VisionColor::RED,
          "recorded all 3 spot colors persistently");
    CHECK(r.autoMode.currentSpot() == 3, "picked from Spot 3");
}

static void test_planb_scans_all_3_even_if_spot1_red()
{
    std::printf("[4] Plan B (bare minimum): Spot 1 RED, Spot 2 GREEN, Spot 3 BLUE -> scans all 3 then grips Spot 1\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::RED, VisionColor::GREEN, VisionColor::BLUE };
    AutonomousSensors s0; // bare-minimum: imuValid=false, usValid=false, camDistanceMm=0
    CHECK(r.autoMode.start(r.nowMs, s0, AutoRunMode::COLOR_PLAN_B), "Plan B start accepted");

    bool sawRed = false, sawGreen = false, sawBlue = false, sawReturn = false, sawHold2s = false, sawHold3s = false;
    for (int i = 0; i < 10000 && r.autoMode.isActive(); ++i)
    {
        r.step(s0, spots, true);
        if (r.autoMode.shouldShowColorModal())
        {
            if (r.autoMode.detectedColor() == VisionColor::RED)   sawRed   = true;
            if (r.autoMode.detectedColor() == VisionColor::GREEN) sawGreen = true;
            if (r.autoMode.detectedColor() == VisionColor::BLUE)  sawBlue  = true;
        }
        if (r.autoMode.currentState() == AutoState::PLANB_RETURN_RED) sawReturn = true;
        if (r.autoMode.currentState() == AutoState::HOLD_LIFT_2S)    sawHold2s = true;
        if (r.autoMode.currentState() == AutoState::HOLD_PLACE_3S)   sawHold3s = true;
    }
    CHECK(r.autoMode.isComplete(), "Plan B completed Spot 1 RED cleanly (state=%s)", r.autoMode.stateName());
    CHECK(sawRed && sawGreen && sawBlue, "Plan B displayed RED, GREEN, and BLUE even when Spot 1 was RED");
    CHECK(r.autoMode.spotColor(0) == VisionColor::RED && r.autoMode.spotColor(1) == VisionColor::GREEN && r.autoMode.spotColor(2) == VisionColor::BLUE,
          "Plan B kept all 3 spot colors (%s,%s,%s)",
          r.autoMode.spotColorName(0) ? r.autoMode.spotColorName(0) : "null",
          r.autoMode.spotColorName(1) ? r.autoMode.spotColorName(1) : "null",
          r.autoMode.spotColorName(2) ? r.autoMode.spotColorName(2) : "null");
    CHECK(sawReturn && sawHold2s && sawHold3s, "Plan B drove back from Spot 3 to Spot 1, gripped (10s lift) and placed (3s hold)");
    CHECK(r.autoMode.currentSpot() == 1, "Plan B selected Spot 1 for grip/place");
    CHECK(std::fabs(r.autoMode.computedPickReachMm() - ArmParams::PICK_REACH_MM) < 0.1f, "Plan B used hardcoded PICK_REACH_MM");
}

static void test_planb_spot2_red()
{
    std::printf("[5] Plan B: Spot 1 GREEN, Spot 2 RED, Spot 3 BLUE -> scans all 3 then grips Spot 2\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::GREEN, VisionColor::RED, VisionColor::BLUE };
    AutonomousSensors s0;
    r.autoMode.start(r.nowMs, s0, AutoRunMode::COLOR_PLAN_B);
    for (int i = 0; i < 10000 && r.autoMode.isActive(); ++i) r.step(s0, spots, true);
    CHECK(r.autoMode.isComplete(), "Plan B completed Spot 2 RED cleanly (state=%s)", r.autoMode.stateName());
    CHECK(r.autoMode.spotColor(0) == VisionColor::GREEN && r.autoMode.spotColor(1) == VisionColor::RED && r.autoMode.spotColor(2) == VisionColor::BLUE,
          "Plan B printed all 3 spot colors when Spot 2 was RED");
    CHECK(r.autoMode.currentSpot() == 2, "Plan B gripped Spot 2");
}

static void test_full_auto_without_imu_completes_or_stops_safely()
{
    std::printf("[6] Full Auto without IMU (no encoders/IMU) completes via timed fallback\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::GREEN, VisionColor::RED, VisionColor::BLUE };
    AutonomousSensors s0;
    r.autoMode.start(r.nowMs, s0, AutoRunMode::FULL_AUTO);
    for (int i = 0; i < 10000 && r.autoMode.isActive(); ++i) r.step(s0, spots, true);
    CHECK(r.autoMode.isComplete(), "Full Auto without IMU/distance finished safely (state=%s)", r.autoMode.stateName());
    CHECK(r.autoMode.spotColor(0) == VisionColor::GREEN && r.autoMode.spotColor(1) == VisionColor::RED && r.autoMode.spotColor(2) == VisionColor::BLUE,
          "Recorded all 3 scanned spots without IMU");
}

int main()
{
    test_vision_parser();
    test_stage2_spot1_red();
    test_stage2_spot3_red();
    test_planb_scans_all_3_even_if_spot1_red();
    test_planb_spot2_red();
    test_full_auto_without_imu_completes_or_stops_safely();
    std::printf("\n%d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
