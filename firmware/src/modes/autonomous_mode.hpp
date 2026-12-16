#pragma once
#include <cstdint>
#include "control/arm_control.hpp"
#include "control/chassis_control.hpp"
#include "control/gripper_control.hpp"
#include "drivers/camera/camera_uart_driver.hpp"

struct AutonomousSensors
{
    bool        imuValid          = false;
    float       yawContinuousDeg  = 0.0f;

    bool        camValid          = false;
    VisionColor camColor          = VisionColor::NONE;
    float       camOffsetX        = 0.0f;
    float       camDistanceMm     = 0.0f;

    bool        usValid           = false;
    float       usDistanceMm      = 0.0f;
};

enum class AutoState : uint8_t
{
    IDLE = 0,
    PREP_ARM,
    APPROACH_ROW,
    TURN_LEFT_90,
    SPOT_SETTLE,
    SPOT_CENTER,
    SPOT_SHOW_NONRED,
    DRIVE_NEXT_SPOT,
    BASE_TO_RIGHT,
    PICK_PRE_HEIGHT,
    PICK_DESCEND,
    PICK_GRASP,
    PICK_LIFT,
    HOLD_LIFT_2S,
    CARRY_POSE,
    DRIVE_TO_PLATFORM,
    PLATFORM_CENTER,
    PLACE_PRE_HEIGHT,
    PLACE_DESCEND,
    PLACE_RELEASE,
    PLACE_CLEAR,
    HOLD_PLACE_3S,
    COMPLETE,
    FAILED
};

const char* autoStateName(AutoState st);

// Non-blocking Stage 2 autonomous state machine (ASME Rover Competition Rules 6.13-6.20).
// Pure C++ (time & sensors injected) so it compiles and unit-tests on PC.
class AutonomousMode
{
    public:
        AutonomousMode(Chassis& chassis, ArmControl& arm, GripperControl& gripper);

        bool start(uint32_t nowMs, const AutonomousSensors& sensors);
        void stop();
        void update(uint32_t nowMs, const AutonomousSensors& sensors);

        bool        isActive() const;
        bool        isComplete() const { return state == AutoState::COMPLETE; }
        bool        isFailed() const { return state == AutoState::FAILED; }
        AutoState   currentState() const { return state; }
        const char* stateName() const { return autoStateName(state); }

        uint8_t     currentSpot() const { return spotIndex + 1; }   // 1..3
        VisionColor detectedColor() const { return latchedColor; }
        const char* detectedColorName() const;
        bool        shouldShowColorModal() const { return showModal; }
        float       measuredBlockDistMm() const { return latchedCamDistMm; }
        float       computedPickReachMm() const { return pickReachMm; }

    private:
        Chassis&        chassis;
        ArmControl&     arm;
        GripperControl& gripper;

        AutoState   state = AutoState::IDLE;
        uint32_t    stateStartMs = 0;
        uint8_t     spotIndex = 0;          // 0=Spot 1, 1=Spot 2, 2=Spot 3

        float       refYawDeg = 0.0f;       // straight-driving heading target
        float       turnStartYawDeg = 0.0f; // yaw at start of 90 deg turn
        float       odomTurnAccumDeg = 0.0f;
        float       prevOdomHeadingRad = 0.0f;

        float       driveStartX = 0.0f;
        float       driveStartY = 0.0f;
        float       driveTargetM = 0.0f;
        float       driveDirSign = 1.0f;

        VisionColor latchedColor = VisionColor::NONE;
        float       latchedCamDistMm = 0.0f;
        float       pickReachMm = 250.0f;
        bool        showModal = false;
        uint32_t    centeredSinceMs = 0;
        bool        centerHolding = false;

        void enter(AutoState next, uint32_t nowMs);
        void beginStraightDrive(float distanceM, float dirSign, const AutonomousSensors& s);
        bool driveStraightStep(const AutonomousSensors& s, float speedMps);
        float yawNowDeg(const AutonomousSensors& s);
};
