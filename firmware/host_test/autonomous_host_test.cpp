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
    void step(const AutonomousSensors& sensIn, VisionColor spotColors[3])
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
        s.imuValid = true;
        s.yawContinuousDeg = simYawDeg;
        const int idx = autoMode.currentSpot() - 1;
        if (autoMode.currentState() == AutoState::SPOT_SETTLE || autoMode.currentState() == AutoState::SPOT_CENTER)
        {
            s.camValid = true;
            s.camColor = spotColors[idx];
            s.camOffsetX = 0.0f;
            s.camDistanceMm = 140.0f;
        }
        else if (autoMode.currentState() == AutoState::PLATFORM_CENTER)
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
    std::printf("[2] Stage 2: Spot 1 RED -> immediate pick + 2s lift + platform + 3s hold\n");
    AutoRig r;
    VisionColor spots[3] = { VisionColor::RED, VisionColor::GREEN, VisionColor::BLUE };
    AutonomousSensors s0; s0.imuValid = true;
    CHECK(r.autoMode.start(r.nowMs, s0), "start accepted");

    bool sawModalRed = false, sawHold2s = false, sawHold3s = false;
    uint8_t maxSpotVisited = 1;
    for (int i = 0; i < 6000 && r.autoMode.isActive(); ++i)
    {
        r.step(s0, spots);
        if (r.autoMode.shouldShowColorModal() && r.autoMode.detectedColor() == VisionColor::RED) sawModalRed = true;
        if (r.autoMode.currentState() == AutoState::HOLD_LIFT_2S) sawHold2s = true;
        if (r.autoMode.currentState() == AutoState::HOLD_PLACE_3S) sawHold3s = true;
        if (r.autoMode.currentSpot() > maxSpotVisited) maxSpotVisited = r.autoMode.currentSpot();
    }
    CHECK(r.autoMode.isComplete(), "completed cleanly (state=%s)", r.autoMode.stateName());
    CHECK(maxSpotVisited == 1, "did NOT scan past Spot 1 when Spot 1 was RED (visited=%u)", maxSpotVisited);
    CHECK(sawModalRed && sawHold2s && sawHold3s, "modal RED + 2s lift hold + 3s place hold executed");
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
    CHECK(r.autoMode.currentSpot() == 3, "picked from Spot 3");
}

int main()
{
    test_vision_parser();
    test_stage2_spot1_red();
    test_stage2_spot3_red();
    std::printf("\n%d passed, %d failed\n", passed, failed);
    return failed ? 1 : 0;
}
